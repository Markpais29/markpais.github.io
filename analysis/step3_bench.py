"""Step 3 spawn/physics bench, run INSIDE Webots by hybrid_controller.py (bench mode).

Phases (raw measurements only; analysis/verify_step3.py judges them):
  A  spawn + 2 s settle with motors off: pose, hoop contacts, penetration, sensors
  B  propeller hop: mixer-balanced thrust for a short pulse, then motors off and a 3 s settle
  C  passive coast: 1 N forward push, then free rolling (rolling resistance + hoop bearing drag)
  D  lateral friction: lateral force ramp until the hoops slide
"""
import json
import math

INF = float("inf")


def run(sup, cfg_path):
    cfg = json.load(open(cfg_path))
    dt_ms = int(sup.getBasicTimeStep())
    dt = dt_ms / 1000.0
    me = sup.getSelf()
    names = ["M1", "M2", "M3", "M4"]
    motors = [sup.getDevice(f"m{i}") for i in range(1, 5)]
    for m in motors:
        m.setPosition(INF)
        m.setVelocity(0.0)
    imu, gyro, gps, acc = (sup.getDevice(n) for n in ("imu", "gyro", "gps", "accelerometer"))
    cam = sup.getDevice("down_camera")
    hoop_ps = [sup.getDevice(f"hoop_m{i}") for i in range(1, 5)]
    for d in (imu, gyro, gps, acc, *hoop_ps):
        d.enable(dt_ms)  # the camera is enabled only when an image is captured (software GL is slow)
    hoops = {n: me.getFromProtoDef(f"HOOP_{n}") for n in names}
    for h in hoops.values():
        h.enableContactPointsTracking(dt_ms, False)
    me.enableContactPointsTracking(dt_ms, False)
    R = cfg["r_hoop"]
    out = {"devices": {}, "phases": {}, "log": []}

    def state(phase):
        p, v, o = me.getPosition(), me.getVelocity(), me.getOrientation()
        rec = {"t": round(sup.getTime(), 4), "phase": phase, "pos": p, "vel": v,
               "roll_deg": math.degrees(math.atan2(o[7], o[8])), "pitch_deg": math.degrees(math.asin(max(-1, min(1, -o[6])))),
               "yaw_deg": math.degrees(math.atan2(o[3], o[0])),
               "hoop_bottom_mm": {n: (hoops[n].getPosition()[2] - R) * 1000 for n in names},
               "hoop_contacts": {n: len(hoops[n].getContactPoints(False)) for n in names},
               "body_contacts": len(me.getContactPoints(False))}
        out["log"].append(rec)
        return rec

    def step(phase, n=1):
        rec = None
        for _ in range(n):
            if sup.step(dt_ms) == -1:
                raise SystemExit
            rec = state(phase)
        return rec

    # devices
    out["devices"]["motors"] = [{"name": f"m{i + 1}", "maxVelocity": m.getMaxVelocity()} for i, m in enumerate(motors)]
    out["devices"]["camera"] = {"width": cam.getWidth(), "height": cam.getHeight(), "fov": cam.getFov()}

    # A: spawn + settle
    first = step("spawn")
    out["phases"]["spawn"] = first
    step("settle", int(cfg["settle_s"] / dt))
    seg = [r for r in out["log"] if r["phase"] == "settle"]
    end = seg[-1]
    out["phases"]["settle"] = {
        "end": end,
        "max_speed": max(math.sqrt(sum(x * x for x in r["vel"][:3])) for r in seg),
        "max_ang_speed": max(math.sqrt(sum(x * x for x in r["vel"][3:])) for r in seg),
        "min_hoop_bottom_mm": min(min(r["hoop_bottom_mm"].values()) for r in seg),
        "any_body_contact": any(r["body_contacts"] > 0 for r in seg),
        "nan": any(any(x != x for x in r["pos"] + r["vel"]) for r in seg),
        "imu_rpy_deg": [math.degrees(a) for a in imu.getRollPitchYaw()],
        "gyro": list(gyro.getValues()), "accelerometer": list(acc.getValues()), "gps": list(gps.getValues()),
        "hoop_position_sensors": [ps.getValue() for ps in hoop_ps],
    }
    if cfg.get("screenshot_png"):  # before the camera is enabled, so its overlay is not in the picture
        sup.exportImage(cfg["screenshot_png"], 90)  # main 3D view (chase Viewpoint); needs rendering
        for _ in range(3):
            sup.step(dt_ms)
    cam.enable(dt_ms)
    for _ in range(3):
        sup.step(dt_ms)
    img = cam.getImage()
    if img:
        w, h = cam.getWidth(), cam.getHeight()
        lum = [sum(img[i:i + 3]) / 3 for i in range(0, len(img), 4 * 97)]
        mean = sum(lum) / len(lum)
        out["phases"]["settle"]["camera"] = {"bytes": len(img), "mean": mean,
                                             "std": math.sqrt(sum((x - mean) ** 2 for x in lum) / len(lum))}
        if cfg.get("camera_png"):
            cam.saveImage(cfg["camera_png"], 90)
    else:
        out["phases"]["settle"]["camera"] = None
    cam.disable()

    # B: propeller hop
    x0 = me.getPosition()
    for m, w in zip(motors, cfg["hop_omega"]):
        m.setVelocity(w)
    step("hop_pulse", int(cfg["hop_pulse_s"] / dt))
    for m in motors:
        m.setVelocity(0.0)
    step("hop_settle", int(cfg["hop_settle_s"] / dt))
    seg = [r for r in out["log"] if r["phase"] in ("hop_pulse", "hop_settle")]
    airborne = [r for r in seg if all(c == 0 for c in r["hoop_contacts"].values())]
    first_td = next((i for i, r in enumerate(seg) if airborne and r["t"] > airborne[0]["t"] and all(c > 0 for c in r["hoop_contacts"].values())), None)
    after = seg[first_td:] if first_td is not None else []
    out["phases"]["hop"] = {
        "max_hoop_bottom_mm": max(min(r["hoop_bottom_mm"].values()) for r in seg),
        "airborne_steps": len(airborne), "airborne_s": len(airborne) * dt,
        "pitch_range_deg": [min(r["pitch_deg"] for r in seg), max(r["pitch_deg"] for r in seg)],
        "roll_range_deg": [min(r["roll_deg"] for r in seg), max(r["roll_deg"] for r in seg)],
        "max_yaw_rate": max(abs(r["vel"][5]) for r in seg),
        "forward_travel_m": seg[-1]["pos"][0] - x0[0],
        "touchdown_t": seg[first_td]["t"] if first_td is not None else None,
        "touchdown_vz": min(r["vel"][2] for r in seg),
        "rebound_mm_after_touchdown": max((min(r["hoop_bottom_mm"].values()) for r in after), default=None),
        "rebound_airborne_steps": sum(1 for r in after if all(c == 0 for c in r["hoop_contacts"].values())),
        "end": seg[-1], "any_body_contact": any(r["body_contacts"] > 0 for r in seg),
    }

    # C: passive coast
    for _ in range(int(cfg["push_s"] / dt)):
        me.addForce([cfg["push_n"], 0, 0], False)
        step("push")
    v_a = step("coast", int(0.1 / dt))["vel"][0]
    t_a = sup.getTime()
    rec = step("coast", int(cfg["coast_s"] / dt))
    v_b, t_b = rec["vel"][0], sup.getTime()
    out["phases"]["coast"] = {"v_start": v_a, "v_end": v_b, "duration": t_b - t_a, "decel": (v_a - v_b) / (t_b - t_a),
                              "hoop_rates": [ps.getValue() for ps in hoop_ps]}
    step("coast_stop", int(2.0 / dt))

    # D: lateral friction ramp
    W = cfg["weight_n"]
    fb, t0 = None, sup.getTime()
    for i in range(int(cfg["lat_ramp_s"] / dt)):
        f_lat = cfg["lat_max_fraction"] * W * (i + 1) / (cfg["lat_ramp_s"] / dt)
        me.addForce([0, f_lat, 0], False)
        rec = step("lateral")
        if fb is None and abs(rec["vel"][1]) > 0.02:
            fb = f_lat
    out["phases"]["lateral"] = {"breakaway_force_n": fb, "breakaway_mu": fb / W if fb else None,
                                "max_roll_deg": max(abs(r["roll_deg"]) for r in out["log"] if r["phase"] == "lateral")}

    out["log"] = out["log"][::5]
    json.dump(out, open(cfg["result_path"], "w"))
    for _ in range(30):
        sup.step(dt_ms)
    sup.simulationQuit(0)
