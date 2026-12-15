#!/usr/bin/env python3
"""Step 3 verification: headless Webots bench on webots/worlds/test_arena.wbt.

Runs the real arena world; hybrid_controller.py switches to analysis/step3_bench.py
(HYBRID_BENCH set). Every expectation comes from docs/specs.json.

Writes analysis/step3_verification.json, analysis/step3_bench.png and
analysis/step3_down_camera.png. Run after webots/generate_webots.py.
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
OUT = ROOT / "analysis"
S = json.loads((ROOT / "docs" / "specs.json").read_text())
G, MP, PR, WB, GR = S["geometry"], S["mass_properties"], S["propulsion"], S["webots"], S["ground"]
INP = {k: d["value"] for k, d in S["inputs"].items()}
WORLD = ROOT / "webots" / "worlds" / "test_arena.wbt"
HOP_FACTOR, HOP_PULSE = 1.15, 0.25


def find_webots():
    for c in (os.environ.get("WEBOTS_HOME", ""), "/opt/webots", "/usr/local/webots", "/Applications/Webots.app"):
        for exe in ("webots", "Contents/MacOS/webots"):
            if c and (Path(c) / exe).exists():
                return Path(c) / exe
    w = shutil.which("webots")
    return Path(w) if w else None


def expectations():
    th = math.radians(G["rest_pose"]["pitch_deg"])
    g = WB["worldinfo"]["gravity"]
    m = S["mass_budget"]["auw_kg"]
    W = m * g
    kT = PR["kT_N_per_rad_s2"]
    a_inv = np.array(S["mixer"]["allocation_inverse"])
    T = a_inv @ np.array([HOP_FACTOR * W / math.cos(th), 0, 0, 0])
    spins = [p["spin_sign"] for p in WB["propellers"]]
    omega = [s * math.sqrt(t / kT) for s, t in zip(spins, T)]
    r = G["hoop"]["outer_radius_m"]
    i_axis = MP["webots_hoop_rotating_part"]["inertiaMatrix"][1]
    return {"theta": th, "g": g, "m": m, "W": W, "hop_omega": omega, "r_hoop": r,
            "m_eff": m + 4 * i_axis / r**2, "k_bearing": WB["hoop_joint"]["equivalent_drag_n_per_m_s"],
            "crr": GR["crr"], "cda": G["frontal_cda_m2"], "rho": INP["rho_air"],
            "accel_body": [-g * math.sin(th), 0.0, g * math.cos(th)],
            "mu": WB["contact"]["tread_on_asphalt"]["coulombFriction"][0]}


def run_bench(E, tmp):
    cfg = {"r_hoop": E["r_hoop"], "settle_s": 2.0, "hop_omega": E["hop_omega"], "hop_pulse_s": HOP_PULSE, "hop_settle_s": 3.0,
           "push_n": 1.0, "push_s": 0.6, "coast_s": 1.0, "weight_n": E["W"], "lat_ramp_s": 3.0, "lat_max_fraction": 0.8,
           "result_path": str(tmp / "bench.json"), "camera_png": str(tmp / "down_camera.png"),
           "screenshot_png": str(tmp / "arena_view.png")}
    (tmp / "cfg.json").write_text(json.dumps(cfg))
    exe = find_webots()
    if exe is None:
        sys.exit("Webots not found (set WEBOTS_HOME)")
    # hide the camera overlay in the 3D view (per-user .wbproj, gitignored) so the screenshot shows the arena
    proj = WORLD.parent / f".{WORLD.stem}.wbproj"
    lines = proj.read_text().splitlines() if proj.exists() else [f"Webots Project File version R2025a"]
    lines = [ln for ln in lines if not ln.startswith("renderingDevicePerspectives:")]
    lines.append(f"renderingDevicePerspectives: hybrid_drone:{WB['camera']['name']};0;0.5;0;0")
    proj.write_text("\n".join(lines) + "\n")
    cmd = [str(exe), "--batch", "--mode=fast", "--stdout", "--stderr", str(WORLD)]
    if "--no-rendering" in sys.argv:
        cmd.insert(3, "--no-rendering")
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY") and shutil.which("xvfb-run"):
        cmd = ["xvfb-run", "-a"] + cmd
    env = dict(os.environ, HYBRID_BENCH=str(tmp / "cfg.json"))
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=900, env=env)
    log = proc.stdout + proc.stderr
    warnings = [ln for ln in log.splitlines() if ("WARNING" in ln or "ERROR" in ln)
                and not any(k in ln for k in ("minimal requirements", "USER or USERNAME", "run Webots as root", "GPU vendor"))]
    if not (tmp / "bench.json").exists():
        sys.exit("bench produced no result:\n" + log[-3000:])
    return json.loads((tmp / "bench.json").read_text()), warnings


def coast_prediction(E, v0, duration):
    v, dt = v0, 1e-3
    for _ in range(int(duration / dt)):
        f = E["crr"] * E["W"] + E["k_bearing"] * v + 0.5 * E["rho"] * E["cda"] * v * v
        v = max(v - f / E["m_eff"] * dt, 0.0)
    return v


def main():
    E = expectations()
    tmp = Path(tempfile.mkdtemp(prefix="step3_"))
    B, warnings = run_bench(E, tmp)
    tests = []

    def add(name, expected, measured, ok, err=""):
        tests.append({"name": name, "expected": expected, "measured": measured, "error": err, "pass": bool(ok)})

    th_deg = G["rest_pose"]["pitch_deg"]
    sp = B["phases"]["spawn"]
    add("spawn pitch (8 deg stance)", f"{th_deg:.3f} deg", f"{sp['pitch_deg']:.4f} deg", abs(sp["pitch_deg"] - th_deg) < 0.05)
    hb = sp["hoop_bottom_mm"]
    add("spawn: all 4 hoop bottoms on z = 0 (0.05 mm preload)", "|z| < 0.5 mm", str({k: round(v, 4) for k, v in hb.items()}),
        max(abs(v) for v in hb.values()) < 0.5)
    st = B["phases"]["settle"]
    e = st["end"]
    add("settle: no explosion (max speed)", "< 0.02 m/s", f"{st['max_speed']:.5f} m/s", st["max_speed"] < 0.02)
    add("settle: no explosion (max angular speed)", "< 0.05 rad/s", f"{st['max_ang_speed']:.5f} rad/s", st["max_ang_speed"] < 0.05)
    add("settle: no NaN", "none", str(st["nan"]), not st["nan"])
    add("settle: hoop penetration", "> -1.0 mm", f"{st['min_hoop_bottom_mm']:.4f} mm", st["min_hoop_bottom_mm"] > -1.0)
    add("settle: all 4 hoops in contact with the track", "4 hoops", str(e["hoop_contacts"]), all(c > 0 for c in e["hoop_contacts"].values()))
    add("settle: fuselage never touches the ground", "no body contacts", str(st["any_body_contact"]), not st["any_body_contact"])
    drift = math.hypot(e["pos"][0] - sp["pos"][0], e["pos"][1] - sp["pos"][1]) * 1000
    add("settle: horizontal drift", "< 2 mm", f"{drift:.4f} mm", drift < 2)
    add("settle: stance pitch held", f"{th_deg} ± 0.2 deg", f"{e['pitch_deg']:.4f} deg", abs(e["pitch_deg"] - th_deg) < 0.2)
    imu = st["imu_rpy_deg"]
    add("InertialUnit (roll, pitch, yaw)", f"[0, {th_deg}, 0] deg", str([round(x, 4) for x in imu]),
        abs(imu[0]) < 0.2 and abs(imu[1] - th_deg) < 0.2 and abs(imu[2]) < 0.2)
    add("Gyro at rest", "|w| < 0.01 rad/s", str([round(x, 5) for x in st["gyro"]]), max(map(abs, st["gyro"])) < 0.01)
    da = max(abs(a - b) for a, b in zip(st["accelerometer"], E["accel_body"]))
    add("Accelerometer = gravity in the pitched body frame", str([round(x, 3) for x in E["accel_body"]]) + " m/s²",
        str([round(x, 3) for x in st["accelerometer"]]), da < 0.15, f"{da:.3f}")
    th = E["theta"]
    Ry = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])
    gps_exp = np.array(e["pos"]) + Ry @ np.array(WB["sensors_translation_m"])
    dg = np.abs(np.array(st["gps"]) - gps_exp).max() * 1000
    add("GPS at the CG", str([round(float(x), 4) for x in gps_exp]), str([round(x, 4) for x in st["gps"]]), dg < 3, f"{dg:.3f} mm")
    cam = B["devices"]["camera"]
    camst = st.get("camera")
    add("Camera 640x480 delivers a non-blank image", f"{WB['camera']['width']}x{WB['camera']['height']}, std > 3",
        f"{cam['width']}x{cam['height']}, " + (f"mean {camst['mean']:.1f}, std {camst['std']:.1f}" if camst else "no image"),
        cam["width"] == WB["camera"]["width"] and cam["height"] == WB["camera"]["height"] and camst and camst["std"] > 3)
    mv = [mm["maxVelocity"] for mm in B["devices"]["motors"]]
    add("4 propeller motors at spec maxVelocity", f"{PR['maxVelocity_rad_s']:.2f} rad/s", str([round(x, 2) for x in mv]),
        all(abs(x - PR["maxVelocity_rad_s"]) / PR["maxVelocity_rad_s"] < 1e-3 for x in mv))
    add("Hoop position sensors initialised", "finite", str([round(x, 5) for x in st["hoop_position_sensors"]]),
        all(math.isfinite(x) for x in st["hoop_position_sensors"]))
    hp = B["phases"]["hop"]
    add("Prop hop: all 4 hoops leave the track", "airborne > 0.1 s", f"{hp['airborne_s']:.3f} s, max hoop height {hp['max_hoop_bottom_mm']:.1f} mm",
        hp["airborne_s"] > 0.1 and hp["max_hoop_bottom_mm"] > 5)
    add("Prop hop: balanced thrust keeps attitude", f"pitch {th_deg}±3, roll ±2 deg, yaw rate < 0.5 rad/s",
        f"pitch {hp['pitch_range_deg'][0]:.2f}..{hp['pitch_range_deg'][1]:.2f}, roll {hp['roll_range_deg'][0]:.2f}..{hp['roll_range_deg'][1]:.2f}, "
        f"yaw rate {hp['max_yaw_rate']:.3f}",
        abs(hp["pitch_range_deg"][0] - th_deg) < 3 and abs(hp["pitch_range_deg"][1] - th_deg) < 3
        and max(map(abs, hp["roll_range_deg"])) < 2 and hp["max_yaw_rate"] < 0.5)
    he = hp["end"]
    add("Landing: back on all 4 hoops at the stance, at rest", f"4 contacts, pitch {th_deg}±0.3, speed < 0.02",
        f"{he['hoop_contacts']}, pitch {he['pitch_deg']:.3f}, speed {math.sqrt(sum(x * x for x in he['vel'][:3])):.4f}",
        all(c > 0 for c in he["hoop_contacts"].values()) and abs(he["pitch_deg"] - th_deg) < 0.3
        and math.sqrt(sum(x * x for x in he["vel"][:3])) < 0.02)
    add("Landing: no bounce after touchdown", "rebound < 5 mm",
        f"touchdown vz {hp['touchdown_vz']:.3f} m/s, rebound {hp['rebound_mm_after_touchdown']:.2f} mm, "
        f"airborne after touchdown {hp['rebound_airborne_steps']} steps",
        hp["rebound_mm_after_touchdown"] is not None and hp["rebound_mm_after_touchdown"] < 5)
    add("Prop hop: fuselage never touches the ground", "no body contacts", str(hp["any_body_contact"]), not hp["any_body_contact"])
    co = B["phases"]["coast"]
    v_pred = coast_prediction(E, co["v_start"], co["duration"])
    err = (co["v_end"] - v_pred) / max(v_pred, 1e-6)
    add("Passive coast matches Crr + hoop bearing drag", f"v {co['v_start']:.3f} -> {v_pred:.3f} m/s",
        f"v {co['v_start']:.3f} -> {co['v_end']:.3f} m/s", abs(err) < 0.15, f"{err * 100:+.1f}%")
    la = B["phases"]["lateral"]
    add("Lateral friction breakaway", f"mu = {E['mu']}", f"mu = {la['breakaway_mu']:.3f}" if la["breakaway_mu"] else "no slide",
        la["breakaway_mu"] is not None and abs(la["breakaway_mu"] - E["mu"]) < 0.1)
    add("Webots console: no warnings or errors", "none", "; ".join(warnings[:5]) if warnings else "none", not warnings)

    if (tmp / "down_camera.png").exists():
        shutil.copy(tmp / "down_camera.png", OUT / "step3_down_camera.png")
    if (tmp / "arena_view.png").exists():
        shutil.copy(tmp / "arena_view.png", OUT / "step3_arena_view.png")
    plot(B, E, co, v_pred)
    ver = (find_webots().resolve().parent / "resources" / "version.txt")
    out = {"date": str(date.today()), "generator": "analysis/verify_step3.py", "world": "webots/worlds/test_arena.wbt",
           "webots_version": ver.read_text().strip() if ver.exists() else "?", "spec_version": S["meta"]["spec_version"],
           "tests": tests, "phases": {k: v for k, v in B["phases"].items()}, "warnings": warnings,
           "plots": ["analysis/step3_bench.png", "analysis/step3_down_camera.png", "analysis/step3_arena_view.png"]}
    (OUT / "step3_verification.json").write_text(json.dumps(out, indent=2, default=float) + "\n")
    for t in tests:
        print(f"{'PASS' if t['pass'] else 'FAIL'}  {t['name']}: expected {t['expected']}, measured {t['measured']} {t['error']}")
    print(f"{sum(t['pass'] for t in tests)}/{len(tests)} pass")


def plot(B, E, co, v_pred):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    L = B["log"]
    t = np.array([r["t"] for r in L])
    fig, ax = plt.subplots(2, 2, figsize=(14, 9))
    for n in ("M1", "M2", "M3", "M4"):
        ax[0, 0].plot(t, [r["hoop_bottom_mm"][n] for r in L], label=n, lw=1)
    ax[0, 0].set_ylabel("hoop bottom height (mm)"); ax[0, 0].set_title("Hoops: spawn, settle, prop hop, landing, coast, lateral")
    ax[0, 0].legend(); ax[0, 0].grid(alpha=0.3)
    ax[0, 1].plot(t, [r["pitch_deg"] for r in L], label="pitch"); ax[0, 1].plot(t, [r["roll_deg"] for r in L], label="roll")
    ax[0, 1].axhline(G["rest_pose"]["pitch_deg"], color="k", ls="--", lw=0.8)
    ax[0, 1].set_ylabel("deg"); ax[0, 1].set_title("Attitude (8° stance dashed)"); ax[0, 1].legend(); ax[0, 1].grid(alpha=0.3)
    sel = [r for r in L if r["phase"] in ("push", "coast", "coast_stop")]
    ax[1, 0].plot([r["t"] for r in sel], [r["vel"][0] for r in sel], label="Webots")
    tc = np.linspace(0, co["duration"], 50)
    ax[1, 0].plot([sel[0]["t"]], [0])
    t0 = next(r["t"] for r in sel if r["phase"] == "coast")
    vv, v = [], co["v_start"]
    for i in range(len(tc)):
        vv.append(coast_prediction(E, co["v_start"], tc[i]))
    ax[1, 0].plot(t0 + 0.1 + tc, vv, "--", label="spec prediction")
    ax[1, 0].set_xlabel("t (s)"); ax[1, 0].set_ylabel("vx (m/s)"); ax[1, 0].set_title("1 N push, then passive coast")
    ax[1, 0].legend(); ax[1, 0].grid(alpha=0.3)
    sel = [r for r in L if r["phase"] == "lateral"]
    ax[1, 1].plot([r["t"] for r in sel], [r["vel"][1] for r in sel])
    ax[1, 1].set_xlabel("t (s)"); ax[1, 1].set_ylabel("vy (m/s)")
    mu = B["phases"]["lateral"]["breakaway_mu"]
    ax[1, 1].set_title(f"Lateral force ramp: breakaway μ = {mu:.3f}" if mu else "Lateral force ramp")
    ax[1, 1].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(OUT / "step3_bench.png", dpi=120); plt.close(fig)


if __name__ == "__main__":
    main()
