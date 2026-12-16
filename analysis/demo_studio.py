"""Studio "product ad" footage for the demo video. Runs INSIDE Webots on webots/worlds/demo_studio.wbt.

Started by analysis/make_demo_video.py (HYBRID_DEMO config with "scene": "studio"); the
studio's supervisor "director" robot runs hybrid_controller.py, which hands control here.

The footage is clean (no Webots labels): this script writes the shot list, with the
caption text for each shot, to the telemetry JSON, and make_demo_video.py sets the type
in post. Every number in a caption is read from docs/specs.json.

Shots (hard camera cuts between them):
  macro_prop -> macro_hoop -> macro_motor -> hero -> explode -> 6 part spotlights -> assemble -> finale
"""
import json
import math
import os

import numpy as np

from demo_showcase import axis_angle_look, finish_movie


def ease(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def rotz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def run(sup, cfg):
    root = os.path.normpath(os.path.join(sup.getProjectPath(), ".."))
    S = json.load(open(os.path.join(root, "docs", "specs.json")))
    G, MB, PR, INP = S["geometry"], S["mass_budget"], S["propulsion"], S["inputs"]
    dt_ms = int(sup.getBasicTimeStep())
    asm = sup.getFromDef("ASSEMBLY")
    asm_tr = asm.getField("translation")
    asm_z = asm_tr.getSFVec3f()[2]
    children = sup.getRoot().getField("children")
    vp = next(children.getMFNode(i) for i in range(children.getCount()) if children.getMFNode(i).getTypeName() == "Viewpoint")
    motors = S["conventions"]["motors"]

    # ---------------------------------------------------------------- parts, exploded offsets (assembly frame), fade handles
    parts = {}

    def appearances(node, out):
        if node.getTypeName() == "Shape":
            app = node.getField("appearance").getSFNode()
            if app is not None and app.getField("transparency") is not None:  # fade handles + original values
                out.append((app.getField("transparency"), app.getField("metalness"), app.getField("metalness").getSFFloat(),
                            app.getField("IBLStrength"), app.getField("baseColor"), app.getField("baseColor").getSFColor()))
            return out
        ch = node.getField("children")
        if ch is not None:
            for i in range(ch.getCount()):
                appearances(ch.getMFNode(i), out)
        return out

    def add(name, group, expl):
        node = sup.getFromDef(f"P_{name}")
        parts[name] = {"tr": node.getField("translation"), "rot": node.getField("rotation"),
                       "base": np.array(node.getField("translation").getSFVec3f()), "expl": np.array(expl, float),
                       "group": group, "transp": appearances(node, []), "t": 0.0}

    add("FRAME", "frame", [0, 0, 0])
    add("STACK", "battery", [0, 0, 0.04])
    add("CAM", "battery", [0.02, 0, -0.045])
    add("BATT", "battery", [0, 0, 0.085])
    spin = {}
    for mo in motors:
        n = mo["motor"]
        side = math.copysign(1.0, mo["y_m"])
        spin[n] = mo["spin_sign"]
        add(f"PROP_{n}", "props", [0, 0, 0.10])
        add(f"MOTOR_{n}", "motors", [0, 0, 0.055])
        add(f"CRADLE_{n}", "cradles", [0, 0, -0.07])
        add(f"ROLL_{n}", "cradles", [0, 0, -0.07])
        add(f"RIM_{n}", "hoops", [0, 0.055 * side, 0])
        add(f"TREAD_{n}", "hoops", [0, 0.085 * side, 0])

    # ---------------------------------------------------------------- captions (all numbers from specs.json)
    hoop_g = S["mass_properties"]["webots_hoop_rotating_part"]["mass_kg"] * 1000
    cells, cap_mah = INP["batt_cells"]["value"], S["electrical"]["battery_capacity_ah"] * 1000
    spots = [  # group, names framed, distance, azimuth (deg, assembly frame), elevation (deg), kicker, title, sub
        ("props", ["PROP_M1", "PROP_M2", "PROP_M3", "PROP_M4"], 0.62, -62, 38, "PROPULSION", "Toroidal propellers",
         f"Ø{G['prop']['diameter_m'] * 1000:.0f} mm · {G['prop']['blades']} closed loops · {MB['prop_each']['total_kg'] * 1000:.1f} g each"),
        ("hoops", ["RIM_M4", "TREAD_M4"], 0.36, 78, 10, "DRIVE", "Spokeless rolling hoops",
         f"Ø{G['hoop']['outer_radius_m'] * 2000:.0f} mm carbon rim · TPU tread · {hoop_g:.1f} g · "
         f"{G['hoop']['prop_tip_clearance_m'] * 1000:.0f} mm tip clearance"),
        ("cradles", ["CRADLE_M4", "ROLL_M4"], 0.25, 62, 6, "SUSPENSION", "Pinch-roller cradles",
         f"Four rollers at ±{G['cradle']['station_angle_deg']:.0f}° hold each hoop · all below the prop plane"),
        ("motors", ["MOTOR_M4"], 0.17, 30, 32, "POWER", f"{INP['motor_kv']['value']:.0f} KV brushless",
         f"Thrust-to-weight {PR['twr_at_100pct']} · {PR['thrust_max_per_motor_n']:.2f} N per motor · {PR['maxVelocity_rpm']:.0f} rpm"),
        ("frame", ["FRAME"], 0.52, -38, 52, "STRUCTURE", "Staggered carbon frame",
         f"±{G['wheelbase']['stagger_z_m'] * 1000:.1f} mm arm drops · {G['rest_pose']['pitch_deg']:.0f}° rolling stance · "
         f"{G['wheelbase']['motor_to_motor_diagonal_m'] * 1000:.0f} mm diagonal"),
        ("battery", ["BATT", "STACK"], 0.42, -32, 28, "ENDURANCE", f"{cells:.0f}S {cap_mah:.0f} mAh",
         f"{S['electrical']['hover']['endurance_min_estimate']:.1f} min hover (model) · downward camera, "
         f"±{G['camera']['clear_cone_half_angle_deg']:.0f}° clear view"),
    ]
    T_SPOT = 2.5
    plan = [("macro_prop", 4.0), ("macro_hoop", 4.0), ("macro_motor", 2.5), ("hero", 6.0), ("explode", 6.0)]
    plan += [(f"spot_{sp[0]}", T_SPOT) for sp in spots]
    plan += [("assemble", 4.0), ("finale", 5.0)]
    shots, t0 = [], 0.0
    for name, d in plan:
        shots.append({"name": name, "t0": round(t0, 3), "t1": round(t0 + d, 3)})
        t0 += d
    t_total = t0
    for sh in shots:
        if sh["name"].startswith("spot_"):
            k = [sp[0] for sp in spots].index(sh["name"][5:])
            sh.update({"kicker": spots[k][5], "title": spots[k][6], "sub": spots[k][7], "index": k + 1, "count": len(spots)})
    by_name = {sh["name"]: sh for sh in shots}
    by_name["hero"].update({"title": "HYBRID TOROIDAL DRONE", "sub": "Flies. Rolls. Hops."})
    by_name["explode"].update({"title": "Engineered from one spec", "sub": "Every dimension, mass and inertia generated from a single source"})
    by_name["assemble"].update({"title": f"{MB['auw_g']:.1f} g", "sub": "all-up weight"})

    # ---------------------------------------------------------------- scene helpers
    def bob(t):
        return asm_z + 0.004 * math.sin(2 * math.pi * 0.25 * t)  # slow hover bob

    def place(e, theta, t, spin_rate, hoop_rate):
        asm.getField("rotation").setSFRotation([0, 0, 1, theta])
        asm_tr.setSFVec3f([0, 0, bob(t)])
        for name, p in parts.items():
            p["tr"].setSFVec3f((p["base"] + e * p["expl"]).tolist())
            if name.startswith("PROP_"):
                p["rot"].setSFRotation([0, 0, 1, (spin[name[5:]] * spin_rate * t) % (2 * math.pi)])
            elif name.startswith(("RIM_", "TREAD_")):
                p["rot"].setSFRotation([0, 1, 0, (hoop_rate * t) % (2 * math.pi)])

    def world_of(names, e, theta, t):
        return np.mean([rotz(theta) @ (parts[n]["base"] + e * parts[n]["expl"]) + [0, 0, bob(t)] for n in names], axis=0)

    def highlight(group, k):
        for p in parts.values():
            target = 0.0 if group is None or p["group"] == group else 0.9
            if p["t"] != target:
                p["t"] += k * (target - p["t"])
                if abs(target - p["t"]) < 0.01:  # snap: a tiny leftover transparency breaks Webots' depth order
                    p["t"] = target
                for tr_f, me_f, me0, ibl_f, col_f, col0 in p["transp"]:
                    # transparency alone leaves lit colour and reflections visible on the black stage: darken as well
                    fade = p["t"]
                    tr_f.setSFFloat(0.85 * fade)
                    me_f.setSFFloat(me0 * (1 - fade))
                    ibl_f.setSFFloat(1 - 0.95 * fade)
                    col_f.setSFColor([c * (1 - 0.94 * fade) for c in col0])

    def orbit(target, dist, az_deg, el_deg, theta=0.0):
        a, e = math.radians(az_deg) + theta, math.radians(el_deg)
        return np.asarray(target) + dist * np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])

    def camera(pos, look):
        vp.getField("position").setSFVec3f([float(x) for x in pos])
        vp.getField("orientation").setSFRotation(axis_angle_look(pos, look))

    if cfg.get("record"):
        sup.movieStartRecording(cfg["movie"], cfg["width"], cfg["height"], 0, 95, 1, False)
    t_stop = min(t_total, cfg.get("max_time", t_total))
    hoop_angle = 0.0
    while sup.step(dt_ms) != -1:
        t = sup.getTime() + cfg.get("t_offset", 0.0)  # t_offset: look-dev renders of a later section
        if t > t_stop:
            break
        sh = next((s for s in shots if s["t0"] <= t < s["t1"]), shots[-1])
        u = (t - sh["t0"]) / (sh["t1"] - sh["t0"])
        name = sh["name"]
        theta = math.radians(-35 + 6.0 * t)  # slow turntable, continuous across cuts
        e, spin_rate, hoop_rate = 0.0, 2 * math.pi * 0.9, 0.0
        if name == "macro_prop":  # tight on the front-left prop, slow lateral dolly
            tgt = world_of(["PROP_M4"], 0, theta, t)
            camera(orbit(tgt, 0.17 - 0.02 * u, 15 + 25 * u, 28, theta), tgt + [0, 0, -0.005])
        elif name == "macro_hoop":  # outside the left-front hoop, low, on the lower front of the tread while it turns
            hoop_rate = -2 * math.pi * 0.3
            tgt = world_of(["TREAD_M4"], 0, theta, t) + rotz(theta) @ [0.035, 0.01, -0.045]
            camera(orbit(tgt, 0.2 - 0.03 * u, 55 + 20 * u, 6 + 4 * u, theta), tgt)
        elif name == "macro_motor":
            tgt = world_of(["MOTOR_M1"], 0, theta, t)
            camera(orbit(tgt, 0.13, -40 + 30 * u, 30 - 8 * u, theta), tgt)
        elif name == "hero":  # wide reveal, rising
            tgt = np.array([0, 0, asm_z - 0.01])
            camera(orbit(tgt, 1.05 - 0.15 * ease(u), -95 + 20 * u, 6 + 10 * ease(u)), tgt)
        elif name == "explode":
            e = ease((u - 0.12) / 0.6)
            tgt = np.array([0, 0, asm_z + 0.01])
            camera(orbit(tgt, 0.95 + 0.15 * e, -70 + 15 * u, 20 + 10 * e), tgt)
        elif name.startswith("spot_"):
            e = 1.0
            group, names, dist, az, el = spots[sh["index"] - 1][:5]
            tgt = world_of(names, e, theta, t)
            camera(orbit(tgt, dist * (1.05 - 0.08 * u), az + 10 * u, el, theta), tgt)
        elif name == "assemble":
            e = 1 - ease((u - 0.05) / 0.65)
            tgt = np.array([0, 0, asm_z])
            camera(orbit(tgt, 1.0 - 0.1 * u, -50 - 15 * u, 22 - 6 * u), tgt)
        elif name == "finale":  # low front three-quarter, push in, props faster
            spin_rate = 2 * math.pi * 1.4
            tgt = np.array([0, 0, asm_z - 0.02])
            camera(orbit(tgt, 0.95 - 0.25 * ease(u), -20 - 10 * u, 4 + 3 * u), tgt)
        spot = name.startswith("spot_")
        highlight(spots[sh["index"] - 1][0] if spot else None, 0.35 if spot else 1.0)
        hoop_angle += hoop_rate * dt_ms / 1000
        place(e, theta, t, spin_rate, 0.0)
        if hoop_rate:
            for n in ("RIM_M4", "TREAD_M4"):
                parts[n]["rot"].setSFRotation([0, 1, 0, hoop_angle % (2 * math.pi)])
    movie_ok = finish_movie(sup, dt_ms, cfg["movie"]) if cfg.get("record") else None
    json.dump({"duration_s": t_total, "shots": shots, "movie_ok": movie_ok}, open(cfg["telemetry"], "w"), indent=1)
    for _ in range(10):
        sup.step(dt_ms)
    sup.simulationQuit(0)
