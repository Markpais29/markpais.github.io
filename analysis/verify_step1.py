#!/usr/bin/env python3
"""Step 1 verification: independent checks of docs/specs.json.

1. Monte Carlo mass properties: sample every part's volume and recompute CG and
   inertia without the closed-form formulas used in docs/derive_specs.py.
2. Webots R2025a test bench (headless): a rigid body with the spec's mass, CG,
   inertia and four Propeller nodes with the spec's kT, kQ, signs and positions.
   Measures hover balance, full-throttle acceleration, roll/pitch/yaw response to
   mixer-allocated torques, and the InertialUnit angle convention.
3. Plots: analysis/step1_layout.png, step1_thrust_model.png, step1_rolling.png.

Writes analysis/step1_verification.json. Then re-run docs/derive_specs.py so
docs/specs.md shows the results.

Needs: numpy, matplotlib, Webots (WEBOTS_HOME or /opt/webots, /usr/local/webots,
/Applications/Webots.app). On a Linux box without a display, xvfb-run is used.
"""
from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from datetime import date
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SPECS = json.loads((ROOT / "docs" / "specs.json").read_text())
OUT = ROOT / "analysis"
RNG = np.random.default_rng(20261215)


# ----------------------------------------------------------------------------- 1. Monte Carlo
def sample_part(part, n):
    s, pos = part["shape"], np.array(part["position_m"])
    t = s["type"]
    if t == "point":
        pts = np.zeros((1, 3))
    elif t == "box":
        pts = (RNG.random((n, 3)) - 0.5) * np.array(s["size"])
        if "R" in s:
            pts = pts @ np.array(s["R"]).T
    elif t == "revolved":  # polygon (rho, w) revolved about the given body axis; sample density ~ rho
        from matplotlib.path import Path as MPath
        poly = np.array(s["poly"])
        r2 = (poly[:, 0].min() ** 2, poly[:, 0].max() ** 2)
        w_lim = (poly[:, 1].min(), poly[:, 1].max())
        path, got = MPath(poly), []
        while sum(len(g_) for g_ in got) < n:
            rho = np.sqrt(r2[0] + RNG.random(n) * (r2[1] - r2[0]))
            w = w_lim[0] + RNG.random(n) * (w_lim[1] - w_lim[0])
            keep = path.contains_points(np.c_[rho, w])
            got.append(np.c_[rho[keep], w[keep]])
        rw = np.vstack(got)[:n]
        th = RNG.random(len(rw)) * 2 * math.pi
        a, b = rw[:, 0] * np.cos(th), rw[:, 0] * np.sin(th)
        pts = {"y": np.c_[a, rw[:, 1], b], "z": np.c_[a, b, rw[:, 1]], "x": np.c_[rw[:, 1], a, b]}[s["axis"]]
    elif t == "cylinder":
        r = np.sqrt(s["r_in"] ** 2 + RNG.random(n) * (s["r_out"] ** 2 - s["r_in"] ** 2))
        th = RNG.random(n) * 2 * math.pi
        h = (RNG.random(n) - 0.5) * s["h"]
        a, b = r * np.cos(th), r * np.sin(th)
        pts = {"z": np.c_[a, b, h], "y": np.c_[a, h, b], "x": np.c_[h, a, b]}[s["axis"]]
    elif t == "inertia":  # CAD-measured tensor: equivalent 6-point set with the same mass, CoM and inertia
        I = np.array(part["inertia_own_kg_m2"])
        w_, V = np.linalg.eigh(I)
        S = w_.sum() / 2 - w_  # second moments along principal axes
        a = np.sqrt(np.maximum(3 * S / part["mass_kg"], 0))
        pts = np.array([sg * a[k] * V[:, k] for k in range(3) for sg in (1, -1)])
    elif t == "radial":
        r = s["r1"] + RNG.random(n) * (s["r2"] - s["r1"])
        th = RNG.random(n) * 2 * math.pi
        pts = np.c_[r * np.cos(th), r * np.sin(th), np.zeros(n)]
    else:
        raise ValueError(t)
    return pts + pos


def monte_carlo(n=200_000):
    parts = SPECS["mass_budget"]["parts"]
    clouds = [(p["mass_kg"], sample_part(p, n)) for p in parts]
    m = sum(mass for mass, _ in clouds)
    cg = sum(mass * pts.mean(axis=0) for mass, pts in clouds) / m
    inertia = np.zeros((3, 3))
    for mass, pts in clouds:
        d = pts - cg
        w = mass / len(pts)
        inertia += w * (np.sum(d * d) * np.eye(3) - d.T @ d)
    return m, cg, inertia


# ----------------------------------------------------------------------------- 2. Webots bench
CONTROLLER = r'''
import json, math, sys
from controller import Supervisor

sup = Supervisor()
cfg = json.loads(open(sup.getCustomData()).read())
dt_ms = int(sup.getBasicTimeStep()); dt = dt_ms / 1000.0
node = sup.getSelf()
tr, rot = node.getField("translation"), node.getField("rotation")
motors = [sup.getDevice(n) for n in cfg["motor_names"]]
for m in motors:
    m.setPosition(float("inf")); m.setVelocity(0.0)
imu = sup.getDevice("imu"); imu.enable(dt_ms)
gyro = sup.getDevice("gyro"); gyro.enable(dt_ms)

def steps(n):
    for _ in range(n):
        if sup.step(dt_ms) == -1:
            sys.exit(0)

def axis_angle(R):
    c = max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)); a = math.acos(c)
    if a < 1e-9:
        return [0, 0, 1, 0]
    k = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]]; s = 2 * math.sin(a)
    return [k[0] / s, k[1] / s, k[2] / s, a]

def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp, cp*sr, cp*cr]]

def place(R=None):
    tr.setSFVec3f([0, 0, 1.0])
    rot.setSFRotation(axis_angle(R) if R else [0, 0, 1, 0])
    node.resetPhysics()

results = {"tests": []}
for t in cfg["dynamic_tests"]:
    for m, w in zip(motors, t["omega"]):
        m.setVelocity(w)
    steps(int(0.3 / dt))                      # spin-up at the commanded speeds
    place(); steps(1)
    v0 = node.getVelocity()
    n = int(t["window_s"] / dt); steps(n)
    v1 = node.getVelocity()
    T = (n) * dt
    acc = [(v1[i] - v0[i]) / T for i in range(6)]
    results["tests"].append({"name": t["name"], "linear_accel": acc[:3], "angular_accel": acc[3:],
                             "gyro_end": list(gyro.getValues())})

for m in motors:
    m.setVelocity(0.0)
steps(int(0.3 / dt))
imu_res = []
for r, p, y in cfg["imu_cases_deg"]:
    R = rpy_matrix(math.radians(r), math.radians(p), math.radians(y))
    place(R); steps(1)
    o = node.getOrientation()
    imu_res.append({"set_rpy_deg": [r, p, y], "imu_rpy_deg": [math.degrees(a) for a in imu.getRollPitchYaw()],
                    "body_x_axis_world": [o[0], o[3], o[6]], "body_y_axis_world": [o[1], o[4], o[7]]})
results["imu"] = imu_res
open(cfg["result_path"], "w").write(json.dumps(results))
sup.simulationQuit(0)
'''


def find_webots():
    cands = [os.environ.get("WEBOTS_HOME", ""), "/opt/webots", "/usr/local/webots", "/Applications/Webots.app",
             r"C:\Program Files\Webots"]
    for c in cands:
        if not c:
            continue
        for exe in ("webots", "Contents/MacOS/webots", r"msys64\mingw64\bin\webots.exe"):
            p = Path(c) / exe
            if p.exists():
                return p
    w = shutil.which("webots")
    return Path(w) if w else None


def webots_world(tmp):
    pr = SPECS["webots"]["propellers"]
    mp = SPECS["mass_properties"]
    m = SPECS["mass_budget"]["auw_kg"]
    cg = mp["cg_body_m"]
    I = np.array(mp["inertia_rigid_kg_m2"])
    props = []
    for p in pr:
        d = p["device"]
        props.append(f"""    Propeller {{
      shaftAxis 0 0 1
      centerOfThrust {p['translation_m'][0]} {p['translation_m'][1]} {p['translation_m'][2]}
      thrustConstants {p['thrustConstants'][0]:.9e} 0
      torqueConstants {p['torqueConstants'][0]:.9e} 0
      device RotationalMotor {{ name "{d['name']}" maxVelocity {d['maxVelocity']} maxTorque {d['maxTorque']} acceleration {d['acceleration']} sound "" }}
    }}""")
    world = f"""#VRML_SIM R2025a utf8
WorldInfo {{
  coordinateSystem "ENU"
  gravity {SPECS['webots']['worldinfo']['gravity']}
  basicTimeStep 1
  physicsDisableTime 1000
}}
Viewpoint {{ position -2 -2 1.5 }}
Robot {{
  translation 0 0 1
  name "step1_bench"
  controller "bench"
  customData "{(tmp / 'cfg.json').as_posix()}"
  supervisor TRUE
  children [
    InertialUnit {{ name "imu" }}
    Gyro {{ name "gyro" }}
{chr(10).join(props)}
  ]
  physics Physics {{
    density -1
    mass {m}
    centerOfMass [ {cg[0]} {cg[1]} {cg[2]} ]
    inertiaMatrix [ {I[0,0]:.9e} {I[1,1]:.9e} {I[2,2]:.9e}, {I[0,1]:.9e} {I[0,2]:.9e} {I[1,2]:.9e} ]
  }}
}}
"""
    (tmp / "worlds").mkdir(parents=True)
    (tmp / "controllers" / "bench").mkdir(parents=True)
    (tmp / "worlds" / "bench.wbt").write_text(world)
    (tmp / "controllers" / "bench" / "bench.py").write_text(CONTROLLER)
    return tmp / "worlds" / "bench.wbt"


def omegas_for_wrench(wrench):
    kT = SPECS["propulsion"]["kT_N_per_rad_s2"]
    a_inv = np.array(SPECS["mixer"]["allocation_inverse"])
    thrusts = a_inv @ np.array(wrench)
    spins = [p["spin_sign"] for p in SPECS["webots"]["propellers"]]
    return [s * math.sqrt(t / kT) for s, t in zip(spins, thrusts)], thrusts


def run_webots():
    exe = find_webots()
    if exe is None:
        return None, "Webots not found"
    tmp = Path(tempfile.mkdtemp(prefix="step1_bench_"))
    world = webots_world(tmp)
    m = SPECS["mass_budget"]["auw_kg"]
    g = SPECS["webots"]["worldinfo"]["gravity"]
    W = m * g
    w_max = SPECS["propulsion"]["maxVelocity_rad_s"]
    spins = [p["spin_sign"] for p in SPECS["webots"]["propellers"]]
    tau = {"roll": [W, 0.01, 0, 0], "pitch": [W, 0, 0.01, 0], "yaw": [W, 0, 0, 0.002]}
    tests = [{"name": "hover", "omega": omegas_for_wrench([W, 0, 0, 0])[0], "window_s": 0.2},
             {"name": "full_throttle", "omega": [s * w_max for s in spins], "window_s": 0.1}]
    for k, wr in tau.items():
        tests.append({"name": k, "omega": omegas_for_wrench(wr)[0], "window_s": 0.1, "wrench": wr})
    cfg = {"motor_names": [p["device"]["name"] for p in SPECS["webots"]["propellers"]],
           "dynamic_tests": tests, "imu_cases_deg": [[10, 0, 0], [0, 10, 0], [0, 0, 30], [5, 10, 30]],
           "result_path": (tmp / "result.json").as_posix()}
    (tmp / "cfg.json").write_text(json.dumps(cfg))
    cmd = [str(exe), "--batch", "--mode=fast", "--no-rendering", "--stdout", "--stderr", "--minimize", str(world)]
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY") and shutil.which("xvfb-run"):
        cmd = ["xvfb-run", "-a"] + cmd
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    res_file = tmp / "result.json"
    if not res_file.exists():
        return None, proc.stdout[-2000:] + proc.stderr[-2000:]
    version = (Path(exe).resolve().parent / "resources" / "version.txt")
    ver = version.read_text().strip() if version.exists() else "unknown"
    return {"raw": json.loads(res_file.read_text()), "tests": tests, "version": ver}, None


# ----------------------------------------------------------------------------- 3. Plots
def plots():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle, Polygon

    geo, pr, gr = SPECS["geometry"], SPECS["propulsion"], SPECS["ground"]
    X, Y = geo["wheelbase"]["x_m"], geo["wheelbase"]["y_m"]
    rp, R, Rin = geo["prop"]["radius_m"], geo["hoop"]["outer_radius_m"], geo["hoop"]["rim_inner_radius_m"]
    w = geo["hoop"]["rim_width_m"]
    mm = 1000
    th = math.radians(geo["rest_pose"]["pitch_deg"])
    h0 = geo["rest_pose"]["origin_height_m"]
    Ry = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])

    def world(p):
        return Ry @ np.asarray(p, float) + np.array([0, 0, h0])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
    for p in SPECS["conventions"]["motors"]:
        x, y = p["x_m"] * mm, p["y_m"] * mm
        ax1.add_patch(Circle((y, x), rp * mm, fill=False, ls="--", color="tab:blue"))
        ax1.add_patch(Rectangle((y - w / 2 * mm, x - R * mm), w * mm, 2 * R * mm, color="tab:orange", alpha=0.6))
        ax1.annotate(f"{p['motor']} {p['spin']}\nz {p['z_m'] * mm:+.1f}", (y, x), ha="center", va="center", fontsize=8)
        ax1.plot([0, y], [0, x], color="0.3", lw=4, alpha=0.5)
    cp = geo["center_plate_m"]
    ax1.add_patch(Rectangle((-cp[1] / 2 * mm, -cp[0] / 2 * mm), cp[1] * mm, cp[0] * mm, color="0.2", alpha=0.7))
    bs = geo["battery_size_m"]
    ax1.add_patch(Rectangle((-bs[1] / 2 * mm, -bs[0] / 2 * mm), bs[1] * mm, bs[0] * mm, color="tab:red", alpha=0.5))
    ax1.set_xlim(170, -170); ax1.set_ylim(-170, 170)
    ax1.set_aspect("equal"); ax1.grid(alpha=0.3)
    ax1.set_xlabel("y (mm, +left)"); ax1.set_ylabel("x (mm, +forward)")
    ax1.set_title("Top view: props (dashed), hoops edge-on (orange), battery (red)")

    # side view in the 8 deg stance (world frame), left side rotors
    for p in SPECS["conventions"]["motors"]:
        if p["y_m"] < 0:
            continue
        c = world([p["x_m"], p["y_m"], p["z_m"]])
        ax2.add_patch(Circle((c[0] * mm, c[2] * mm), R * mm, fill=False, color="tab:orange", lw=3))
        ax2.add_patch(Circle((c[0] * mm, c[2] * mm), Rin * mm, fill=False, color="tab:orange", lw=1))
        a, b = world([p["x_m"] - rp, p["y_m"], p["z_m"]]), world([p["x_m"] + rp, p["y_m"], p["z_m"]])
        ax2.plot([a[0] * mm, b[0] * mm], [a[2] * mm, b[2] * mm], color="tab:blue", lw=2)
        cr = geo["cradle"]
        g_ = math.radians(cr["station_angle_deg"])
        for sx in (-1, 1):
            for rr, col in ((cr["support_roller_radius_from_hub_m"], "tab:green"), (cr["keeper_roller_radius_from_hub_m"], "tab:purple")):
                q = world([p["x_m"] + sx * rr * math.sin(g_), p["y_m"], p["z_m"] - rr * math.cos(g_)])
                ax2.add_patch(Circle((q[0] * mm, q[2] * mm), cr["roller"]["radius_m"] * mm, color=col))
    zl = geo["z_levels_body_m"]
    box = [world([sx * cp[0] / 2, 0, z]) for sx, z in ((-1, zl["centre_plate_bottom"]), (1, zl["centre_plate_bottom"]),
                                                       (1, zl["top_plate_centre"]), (-1, zl["top_plate_centre"]))]
    ax2.add_patch(Polygon([(q[0] * mm, q[2] * mm) for q in box], color="0.2", alpha=0.7))
    bz0, bz1 = zl["battery_centre"] - bs[2] / 2, zl["battery_centre"] + bs[2] / 2
    bat = [world([sx * bs[0] / 2, 0, z]) for sx, z in ((-1, bz0), (1, bz0), (1, bz1), (-1, bz1))]
    ax2.add_patch(Polygon([(q[0] * mm, q[2] * mm) for q in bat], color="tab:red", alpha=0.5))
    cam = geo["camera"]
    lens = world([cam["position_m"][0], 0, cam["lens_z_m"]])
    half = math.radians(cam["clear_cone_half_angle_deg"])
    axis = Ry @ np.array([0, 0, -1.0])
    for sgn in (-1, 1):
        ang = math.atan2(axis[0], -axis[2]) + sgn * half
        L_ = lens[2] / math.cos(ang) if abs(math.cos(ang)) > 1e-6 else 0
        ax2.plot([lens[0] * mm, (lens[0] + L_ * math.sin(ang)) * mm], [lens[2] * mm, 0], color="tab:green", lw=1)
    ax2.axhline(0, color="k")
    cg = world(SPECS["mass_properties"]["cg_body_m"])
    ax2.plot(cg[0] * mm, cg[2] * mm, "k+", ms=14, mew=2)
    ax2.annotate(f"stance {geo['rest_pose']['pitch_deg']:.0f} deg nose-down\nfuselage clearance {geo['rest_pose']['fuselage_ground_clearance_m'] * mm:.1f} mm",
                 (-160, 150), fontsize=9)
    ax2.set_aspect("equal"); ax2.grid(alpha=0.3)
    ax2.set_xlim(-170, 170); ax2.set_ylim(-10, 170)
    ax2.set_xlabel("x (mm, +forward, world)"); ax2.set_ylabel("height above ground (mm)")
    ax2.set_title("Left side in the stance: hoops, props, support (green) and keeper (purple) rollers")
    fig.tight_layout(); fig.savefig(OUT / "step1_layout.png", dpi=130); plt.close(fig)

    kT = pr["kT_N_per_rad_s2"]
    wv = np.linspace(0, pr["natural_full_throttle"]["omega_rad_s"], 300)
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(wv, 4 * kT * wv**2 / SPECS["mass_budget"]["weight_n"], label="total thrust / weight")
    for val, lab, col in ((pr["hover_omega_rad_s"], "hover", "tab:green"), (pr["maxVelocity_rad_s"], "maxVelocity (TWR 2.6)", "tab:red"),
                          (gr["locked_operating_point"]["omega_rad_s"], "rolling, 27.5% lift", "tab:orange")):
        ax.axvline(val, color=col, ls="--", label=f"{lab}: {val:.0f} rad/s")
    ax.axhline(1, color="k", lw=0.8)
    ax.axvspan(pr["maxVelocity_rad_s"], wv[-1], color="0.85")
    ax.set_xlabel("rotor speed ω (rad/s)"); ax.set_ylabel("thrust-to-weight")
    ax.set_title("Toroidal 5-inch prop on 2207 1950KV: T = kT·ω² (grey = above the cap)")
    ax.legend(); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(OUT / "step1_thrust_model.png", dpi=130); plt.close(fig)

    st = gr["stance_table"]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5))
    a1.plot([r["lift_fraction"] * 100 for r in st], [r["accel_m_s2"] for r in st], "o-", label="accel from rest (m/s²)")
    a1.plot([r["lift_fraction"] * 100 for r in st], [r["top_speed_m_s"] for r in st], "s-", label="top speed (m/s)")
    a1.axvspan(25, 30, color="tab:orange", alpha=0.15, label="target 25-30% lift")
    a1.set_xlabel("lift fraction λ (%)"); a1.set_title("8° stance: acceleration and top speed vs lift")
    a1.legend(); a1.grid(alpha=0.3)
    ct = gr["cruise_table"]
    a2.plot([r["speed_m_s"] for r in ct], [r["lift_fraction"] * 100 for r in ct], "o-", label="λ needed (%)")
    a2.plot([r["speed_m_s"] for r in ct], [r["throttle_thrust_normalized"] * 100 for r in ct], "s-", label="throttle (%)")
    a2.set_xlabel("steady speed (m/s)"); a2.set_title("8° stance: steady cruise"); a2.legend(); a2.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(OUT / "step1_rolling.png", dpi=130); plt.close(fig)


# ----------------------------------------------------------------------------- main
def main():
    tests = []

    def add(name, expected, measured, err, ok):
        tests.append({"name": name, "expected": expected, "measured": measured, "error": err, "pass": bool(ok)})

    # 1. Monte Carlo
    m, cg, inertia = monte_carlo()
    mp = SPECS["mass_properties"]
    cg_a = np.array(mp["cg_body_m"]); i_a = np.array(mp["inertia_rigid_kg_m2"])
    add("mass sum (MC)", f"{SPECS['mass_budget']['auw_kg']:.6f} kg", f"{m:.6f} kg", f"{abs(m - SPECS['mass_budget']['auw_kg']):.1e} kg",
        abs(m - SPECS["mass_budget"]["auw_kg"]) < 1e-6)
    dcg = np.abs(cg - cg_a).max()
    add("CG (MC)", str(np.round(cg_a * 1000, 3).tolist()) + " mm", str(np.round(cg * 1000, 3).tolist()) + " mm",
        f"{dcg * 1000:.3f} mm", dcg < 2e-4)
    for i, ax in enumerate("xyz"):
        e = (inertia[i, i] - i_a[i, i]) / i_a[i, i]
        add(f"I{ax}{ax} (MC)", f"{i_a[i, i]:.5e}", f"{inertia[i, i]:.5e}", f"{e * 100:+.2f}%", abs(e) < 0.01)

    # 2. Webots
    bench, err = run_webots()
    webots_version = "not run"
    if bench is None:
        print("Webots bench did not run:", err[:500] if err else "")
    else:
        webots_version = bench["version"]
        g = SPECS["webots"]["worldinfo"]["gravity"]
        twr = SPECS["propulsion"]["twr_at_100pct"]
        raw = {t["name"]: t for t in bench["raw"]["tests"]}
        az = raw["hover"]["linear_accel"][2]
        add("Webots hover: vertical accel", "0 m/s²", f"{az:+.4f} m/s²", f"{az:+.4f}", abs(az) < 0.02 * g)
        aa = raw["hover"]["angular_accel"]
        add("Webots hover: angular accel", "0 rad/s²", str([round(x, 4) for x in aa]), f"max {max(map(abs, aa)):.4f}",
            max(map(abs, aa)) < 0.05)
        exp = (twr - 1) * g
        az = raw["full_throttle"]["linear_accel"][2]
        add("Webots 100% throttle: vertical accel", f"{exp:.4f} m/s² (TWR {twr})", f"{az:.4f} m/s²",
            f"{(az - exp) / exp * 100:+.2f}%", abs(az - exp) / exp < 0.01)
        i_mat = np.array(mp["inertia_rigid_kg_m2"])
        for k, idx in (("roll", 0), ("pitch", 1), ("yaw", 2)):
            t = next(tt for tt in bench["tests"] if tt["name"] == k)
            expected = np.linalg.solve(i_mat, np.array(t["wrench"][1:]))
            meas = np.array(raw[k]["angular_accel"])
            e = np.linalg.norm(meas - expected) / np.linalg.norm(expected)  # full vector, incl. product-of-inertia coupling
            add(f"Webots {k} torque → α = I⁻¹τ (3 axes)", str([round(float(x), 4) for x in expected]) + " rad/s²",
                str([round(float(x), 4) for x in meas]) + " rad/s²", f"{e * 100:.2f}% (vector)",
                e < 0.02 and np.sign(meas[idx]) == np.sign(expected[idx]))
            gy = raw[k]["gyro_end"][idx]
            add(f"Webots Gyro sign on {k}", "same sign as α", f"{gy:+.4f} rad/s", "", np.sign(gy) == np.sign(expected[idx]))
        for c in bench["raw"]["imu"]:
            d = max(abs(a - b) for a, b in zip(c["set_rpy_deg"], c["imu_rpy_deg"]))
            add(f"InertialUnit Z-Y-X convention {c['set_rpy_deg']}", str(c["set_rpy_deg"]),
                str([round(x, 3) for x in c["imu_rpy_deg"]]), f"{d:.3f}°", d < 0.05)
        pitch_case = next(c for c in bench["raw"]["imu"] if c["set_rpy_deg"] == [0, 10, 0])
        add("+pitch is nose down", "body x-axis z-component < 0", f"{pitch_case['body_x_axis_world'][2]:+.4f}", "",
            pitch_case["body_x_axis_world"][2] < 0)
        roll_case = next(c for c in bench["raw"]["imu"] if c["set_rpy_deg"] == [10, 0, 0])
        add("+roll is left side up", "body y-axis z-component > 0", f"{roll_case['body_y_axis_world'][2]:+.4f}", "",
            roll_case["body_y_axis_world"][2] > 0)

    plots()
    out = {"date": str(date.today()), "webots_version": webots_version, "generator": "analysis/verify_step1.py",
           "monte_carlo_samples_per_part": 200_000, "tests": tests,
           "plots": ["analysis/step1_layout.png", "analysis/step1_thrust_model.png", "analysis/step1_rolling.png"]}
    (OUT / "step1_verification.json").write_text(json.dumps(out, indent=2) + "\n")
    for t in tests:
        print(f"{'PASS' if t['pass'] else 'FAIL'}  {t['name']}: expected {t['expected']}, measured {t['measured']} ({t['error']})")
    print(f"{sum(t['pass'] for t in tests)}/{len(tests)} pass")


if __name__ == "__main__":
    main()
