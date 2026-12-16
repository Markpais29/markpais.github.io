"""Scripted demo choreography for the demo video. Runs INSIDE Webots.

Started by analysis/make_demo_video.py, which opens webots/worlds/demo_showcase.wbt with
HYBRID_DEMO=<config.json>; hybrid_controller.py then hands control to run() below.

This is NOT the Step 4 flight controller. It is a compact cascaded controller
(position/velocity -> thrust vector -> attitude -> torque -> spec mixer) that uses
the verified model numbers from docs/specs.json, enough to fly the demo:

  parked stance -> thrust-driven rolling -> pop-up over the barrier -> anti-bounce
  landing -> passive rolling stop -> two micro-hop yaw turns (U-turn) -> hover and
  360 deg yaw -> fly back over the barrier -> landing back on the stance

It also drives the camera, writes captions and a live readout (Webots labels), and
records the movie plus a telemetry log.
"""
import json
import math
import os

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def axis_angle_look(pos, target):
    d = np.asarray(target, float) - np.asarray(pos, float)
    yaw = math.atan2(d[1], d[0])
    pitch = math.atan2(-d[2], math.hypot(d[0], d[1]))
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    R = np.array([[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]])
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return [0, 0, 1, 0]
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(a))
    return [*ax.tolist(), a]


def finish_movie(sup, dt_ms, path, timeout_s=900):
    """Stop the recording and wait (wall clock) until Webots has written the encoded file.
    movieIsReady() alone is not enough: it can read True before encoding has started."""
    import time
    sup.movieStopRecording()
    t0, last, stable = time.time(), -1, 0
    while time.time() - t0 < timeout_s:
        if sup.step(dt_ms) == -1:
            return False
        size = os.path.getsize(path) if os.path.exists(path) else -1
        stable = stable + 1 if (size > 0 and size == last) else 0
        last = size
        if sup.movieFailed():
            return False
        if sup.movieIsReady() and stable >= 10 and time.time() - t0 > 2:
            return True
        time.sleep(0.1)
    return False


def run(sup, cfg_path):
    cfg = json.load(open(cfg_path))
    if cfg.get("scene") == "studio":
        import demo_studio  # noqa: E402  (same folder; on sys.path via hybrid_controller.py)
        return demo_studio.run(sup, cfg)
    root = os.path.normpath(os.path.join(sup.getProjectPath(), ".."))
    S = json.load(open(os.path.join(root, "docs", "specs.json")))
    dt_ms = int(sup.getBasicTimeStep())
    dt = dt_ms / 1000.0
    me = sup.getSelf()

    # ---------------------------------------------------------------- model (all from specs.json)
    m = S["mass_budget"]["auw_kg"]
    g = S["webots"]["worldinfo"]["gravity"]
    W = m * g
    I = np.array(S["mass_properties"]["inertia_flight_effective_kg_m2"])
    A_inv = np.array(S["mixer"]["allocation_inverse"])
    kT = S["propulsion"]["kT_N_per_rad_s2"]
    T_max = S["propulsion"]["thrust_max_per_motor_n"]
    spins = [p["spin_sign"] for p in S["webots"]["propellers"]]
    th_st = math.radians(S["ground"]["stance_pitch_deg"])
    cg_rest = S["geometry"]["rest_pose"]["cg_height_m"]
    barrier_x = S["webots"]["arena"]["barrier_x_m"]
    barrier_h = S["webots"]["arena"]["barrier_size_m"][2]
    lam_roll = S["ground"]["lift_fraction_range"][1]  # 30% (top of the user's 25-30% range)

    # ---------------------------------------------------------------- devices
    motors = [sup.getDevice(f"m{i}") for i in range(1, 5)]
    for mo in motors:
        mo.setPosition(float("inf"))
        mo.setVelocity(0.0)
    imu, gyro, gps = (sup.getDevice(n) for n in ("imu", "gyro", "gps"))
    for d in (imu, gyro, gps):
        d.enable(dt_ms)
    cam = sup.getDevice("down_camera")
    if cfg.get("record"):
        cam.enable(40)
    hoops = [me.getFromProtoDef(f"HOOP_M{i}") for i in range(1, 5)]
    for h in hoops:
        h.enableContactPointsTracking(dt_ms, False)
    me.enableContactPointsTracking(dt_ms, False)
    children = sup.getRoot().getField("children")
    vp = barrier = None
    for i in range(children.getCount()):
        n = children.getMFNode(i)
        if n.getTypeName() == "Viewpoint":
            vp = n
        if n.getTypeName() == "Solid" and n.getField("name").getSFString() == "barrier":
            barrier = n
    barrier_id = barrier.getId() if barrier else -1

    # ---------------------------------------------------------------- control
    KP_ATT, KD_ATT = np.array([150.0, 150.0, 30.0]), np.array([22.0, 22.0, 10.0])
    KP_POS, KD_POS = np.array([3.0, 3.0, 8.0]), np.array([3.5, 3.5, 5.5])
    TILT_MAX = math.radians(30)
    st = {"iz": 0.0, "cmd": np.zeros(4), "F": 0.0}

    def sense():
        return (np.array(gps.getValues()), np.array(gps.getSpeedVector()), np.array(imu.getRollPitchYaw()),
                np.array(gyro.getValues()))

    def apply(F, tau):
        T = np.clip(A_inv @ np.array([F, *tau]), 0.0, T_max)
        for mo, s, t in zip(motors, spins, T):
            mo.setVelocity(s * math.sqrt(t / kT))
        st["cmd"], st["F"] = T, float(T.sum())

    def att_torque(rpy, w, des):
        e = np.array([des[0] - rpy[0], des[1] - rpy[1], wrap(des[2] - rpy[2])])
        return I @ (KP_ATT * e - KD_ATT * w)

    def fly(p, v, rpy, w, p_ref, v_ref, yaw_ref, vel_mode_xy=False, att_override=None, az_extra=0.0):
        a = KP_POS * (p_ref - p) + KD_POS * (v_ref - v)
        if vel_mode_xy:
            a[:2] = 2.0 * (v_ref[:2] - v[:2])
        st["iz"] = float(np.clip(st["iz"] + (p_ref[2] - p[2]) * dt, -0.5, 0.5))
        a[2] += 2.0 * st["iz"] + az_extra
        a[:2] = np.clip(a[:2], -4.0, 4.0)
        a[2] = float(np.clip(a[2], -4.0, 6.0))
        f = m * (a + np.array([0, 0, g]))
        cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
        fx, fy, fz = cy * f[0] + sy * f[1], -sy * f[0] + cy * f[1], f[2]
        pitch_d = float(np.clip(math.atan2(fx, fz), -TILT_MAX, TILT_MAX))
        roll_d = float(np.clip(math.atan2(-fy, math.hypot(fx, fz)), -TILT_MAX, TILT_MAX))
        if att_override is not None:
            roll_d, pitch_d = att_override
        F = float(np.clip(fz / max(0.5, math.cos(rpy[0]) * math.cos(rpy[1])), 0.1 * W, 4 * T_max))
        apply(F, att_torque(rpy, w, (roll_d, pitch_d, yaw_ref)))

    def contacts():
        return sum(1 for h in hoops if h.getContactPoints(False))

    def barrier_hits():
        n = 0
        for h in hoops + [me]:
            n += sum(1 for c in h.getContactPoints(False) if c.node_id == barrier_id)
        return n

    # ---------------------------------------------------------------- presentation
    rec = bool(cfg.get("record"))
    labels = rec and bool(cfg.get("labels"))  # default: clean footage, type is set in post (make_demo_video.py)

    def caption(text):
        if labels:
            sup.setLabel(1, text, 0.031, 0.873, 0.085, 0x000000, 0.35, "Arial")  # drop shadow
            sup.setLabel(0, text, 0.028, 0.868, 0.085, 0xFFFFFF, 0.0, "Arial")

    def hud(mode, p, v, lift, thr):
        if labels:
            sup.setLabel(2, f"{mode:<13} speed {math.hypot(v[0], v[1]):4.2f} m/s  alt {max(p[2] - cg_rest, 0):4.2f} m  "
                            f"lift {lift:4.0f}%  throttle {thr:4.0f}%", 0.30, 0.025, 0.058, 0xFFE066, 0.0, "Lucida Console")

    if labels:
        sup.setLabel(3, "down camera", 0.012, 0.31, 0.05, 0xFFFFFF, 0.0, "Arial")
    cam_state = {"pos": None, "look": None, "shot": None}
    shots = []

    fov_default = vp.getField("fieldOfView").getSFFloat() if vp is not None else 0.85

    def camera(pos, look, k=0.05, shot=None, fov=None):
        """Smoothed viewpoint; a new shot name makes a hard cut (no smoothing on its first frame) and sets the lens."""
        if vp is None:
            return
        if shot is not None and shot != cam_state["shot"]:
            cam_state.update(pos=None, shot=shot)
            shots.append({"t": round(sup.getTime(), 3), "shot": shot})
            vp.getField("fieldOfView").setSFFloat(fov or fov_default)
        pos, look = np.asarray(pos, float), np.asarray(look, float)
        if cam_state["pos"] is None:
            cam_state["pos"], cam_state["look"] = pos, look
        cam_state["pos"] = cam_state["pos"] + k * (pos - cam_state["pos"])
        cam_state["look"] = cam_state["look"] + k * (look - cam_state["look"])
        vp.getField("position").setSFVec3f(cam_state["pos"].tolist())
        vp.getField("orientation").setSFRotation(axis_angle_look(cam_state["pos"], cam_state["look"]))

    log, events = [], []
    if vp is not None:
        vp.getField("follow").setSFString("")
    t_rec0 = None
    cam_dir = cfg.get("cam_dir") if rec else None
    if cam_dir:
        os.makedirs(cam_dir, exist_ok=True)
    if rec:
        sup.movieStartRecording(cfg["movie"], cfg["width"], cfg["height"], 0, 95, 1, False)
        t_rec0 = sup.getTime()
    frame_steps = max(1, int(round(40 / dt_ms)))  # one down-camera image per 25 fps movie frame

    # ---------------------------------------------------------------- choreography (state machine)
    stage, t_stage = "parked", 0.0
    yaw_ref = 0.0
    hop_count, airborne_seen, yaw_base, hop_origin = 0, False, 0.0, None
    x_hold = None
    t_end = None

    def go(s):
        nonlocal stage, t_stage
        events.append({"t": round(sup.getTime(), 3), "stage": s})
        stage, t_stage = s, sup.getTime()

    while sup.step(dt_ms) != -1:
        t = sup.getTime()
        ts = t - t_stage
        p, v, rpy, w = sense()
        nc = contacts()
        lift = st["F"] * math.cos(rpy[0]) * math.cos(rpy[1]) / W * 100
        thr = st["F"] / (4 * T_max) * 100
        mode = "ground" if nc else "air"

        if stage == "parked":
            apply(0.0, (0, 0, 0))
            a = math.radians(-165 + 55 * min(ts / 3.0, 1.0))  # low slow orbit at hoop height
            camera([p[0] + 0.8 * math.cos(a), p[1] + 0.8 * math.sin(a), 0.1 + 0.03 * ts], p + [0.03, 0, -0.01], 0.08, "parked_orbit")
            caption("Parked: 8° nose-down stance on four free-spinning hoops")
            if ts > 3.0:
                go("rolling")
        elif stage == "rolling":
            lam = lam_roll * min(ts / 0.8, 1.0)
            apply(lam * W / math.cos(th_st), (0, 0, 0))
            if ts < 3.6:  # low tracking shot beside the hoops
                camera(p + [0.15 + 0.25 * ts / 3.6, -0.78, 0.085], p + [0.12, 0, -0.005], 0.25, "roll_track")
            else:  # road-level camera ahead: the drone rolls toward the lens, then pops up
                camera([cfg["x_popup"] + 1.4, -0.42, 0.06], p + [0, 0, 0.02], 0.2, "roll_ahead", fov=0.16)  # telephoto
            caption("Thrust-driven rolling: 30% lift, the 8° stance tilts the thrust forward" if ts < 4
                    else "Toroidal props push, the hoops roll freely (watch the white marks)")
            if p[0] >= cfg["x_popup"]:
                go("popup")
        elif stage == "popup":
            fly(p, v, rpy, w, np.array([0, 0, cg_rest + cfg["popup_alt"]]), np.array([cfg["popup_speed"], 0, 0]), yaw_ref,
                vel_mode_xy=True)
            camera([barrier_x - 0.2, -2.3, 0.22], p, 0.12, "barrier_low", fov=0.42)
            caption(f"Pop-up flight over the {barrier_h:.2f} m barrier")
            if p[0] > barrier_x + cfg["x_after_barrier"]:
                go("descend")
        elif stage == "descend":
            z_ref = max(cg_rest + cfg["popup_alt"] - 0.45 * ts, cg_rest - 0.05)
            near = p[2] < cg_rest + 0.10
            fly(p, v, rpy, w, np.array([0, 0, z_ref]), np.array([cfg["landing_speed"], 0, -0.45]), yaw_ref,
                vel_mode_xy=True, att_override=(0.0, th_st) if near else None)
            camera([barrier_x - 0.2, -2.3, 0.22], p, 0.12, "barrier_low", fov=0.42)
            caption("Anti-bounce landing")
            if nc >= 2:
                go("touchdown")
        elif stage == "touchdown":
            F = W * (0.35 * max(0.0, 1 - ts / 0.35) + 0.0)
            apply(F, (0, 0, 0))
            camera(p + [-0.75, -0.65, 0.16], p + [0.45, 0, 0], 0.15, "chase_low")
            caption("Anti-bounce landing, then a passive rolling stop")
            if ts > 0.35:
                go("coast")
        elif stage == "coast":
            apply(0.0, (0, 0, 0))
            camera(p + [-0.75, -0.65, 0.16], p + [0.45, 0, 0], 0.15, "chase_low")
            if math.hypot(v[0], v[1]) < 0.02 and ts > 1.0:
                hop_origin = p.copy()
                yaw_base = rpy[2]
                yaw_ref = wrap(yaw_base + math.pi / 2)  # absolute targets: +90 deg, then +180 deg
                go("hop_pulse")
        elif stage == "hop_pulse":
            apply(cfg["hop_throttle"] * 4 * T_max, att_torque(rpy, w, (0.0, th_st, yaw_ref)))
            airborne_seen = False
            camera(hop_origin + [0.35, -0.8, 0.1], p + [0, 0, 0.02], 0.1, "hops_low")
            caption("Micro-hop yaw turns: a 70% throttle pulse unweights the hoops")
            if ts >= cfg["hop_pulse_s"]:
                go("hop_air")
        elif stage == "hop_air":
            F = cfg["hop_coast_lift"] * W / max(0.5, math.cos(rpy[0]) * math.cos(rpy[1]))
            apply(F, att_torque(rpy, w, (0.0, th_st, yaw_ref)))
            airborne_seen = airborne_seen or nc == 0
            camera(hop_origin + [0.35, -0.8, 0.1], p + [0, 0, 0.02], 0.1, "hops_low")
            caption("... and the drone yaws while it is in the air: two hops make a U-turn")
            if airborne_seen and nc >= 2:
                go("hop_land")
        elif stage == "hop_land":
            apply(0.0, (0, 0, 0))
            camera(hop_origin + [0.35, -0.8, 0.1], p + [0, 0, 0.02], 0.1, "hops_low")
            if ts > 0.6:
                hop_count += 1
                if hop_count < 2:
                    yaw_ref = wrap(yaw_base + math.pi)
                    go("hop_pulse")
                else:
                    x_hold = p.copy()
                    yaw_ref = rpy[2]
                    go("takeoff")
        elif stage == "takeoff":
            fly(p, v, rpy, w, np.array([x_hold[0], x_hold[1], cg_rest + cfg["hover_alt"]]), np.zeros(3), yaw_ref)
            a = math.radians(-120 + 12 * ts)  # crane up with the drone
            camera([x_hold[0] + 1.3 * math.cos(a), x_hold[1] + 1.3 * math.sin(a), 0.12 + 0.45 * ts], p, 0.08, "crane")
            caption("Flight: hover at 38.5% throttle (thrust-to-weight 2.6)")
            if ts > 3.0:
                go("spin")
        elif stage == "spin":
            yaw = yaw_ref + 2 * math.pi * min(ts / cfg["spin_s"], 1.0)
            fly(p, v, rpy, w, np.array([x_hold[0], x_hold[1], cg_rest + cfg["hover_alt"]]), np.zeros(3), wrap(yaw))
            a = math.radians(-84 + 14 * ts)  # orbit against the sky, slightly below the drone
            camera([x_hold[0] + 1.25 * math.cos(a), x_hold[1] + 1.25 * math.sin(a), cg_rest + cfg["hover_alt"] - 0.25], p, 0.1, "sky_orbit", fov=0.6)
            caption("Slow 360° yaw: toroidal props and the down-camera view (top left)")
            if ts > cfg["spin_s"] + 0.6:
                x_from = x_hold.copy()
                go("flyback")
        elif stage == "flyback":
            x_target = x_from[0] - cfg["flyback_dist"] * min(ts / cfg["flyback_s"], 1.0)
            fly(p, v, rpy, w, np.array([x_target, 0.0, cg_rest + cfg["hover_alt"]]), np.zeros(3), yaw_ref)
            camera([barrier_x - 1.6, -0.75, 0.12], p, 0.12, "flyover", fov=0.6)  # low on the road: the drone comes over the barrier and overhead
            caption("Fly back over the barrier")
            if ts > cfg["flyback_s"] + 1.0:
                x_hold = p.copy()
                go("land")
        elif stage == "land":
            z_ref = max(cg_rest + cfg["hover_alt"] - 0.5 * ts, cg_rest - 0.05)
            near = p[2] < cg_rest + 0.10
            fly(p, v, rpy, w, np.array([x_hold[0], x_hold[1], z_ref]), np.array([0, 0, -0.5]), yaw_ref,
                att_override=(0.0, th_st) if near else None)
            camera([x_hold[0] - 1.1, x_hold[1] - 0.6, 0.1], p, 0.1, "land_low")
            caption("Landing straight back into the rolling stance")
            if nc >= 2 and ts > 0.5:
                go("landed")
        elif stage == "landed":
            apply(W * 0.35 * max(0.0, 1 - ts / 0.35), (0, 0, 0))
            a = math.radians(-150 + 12 * ts)
            camera([p[0] + 0.85 * math.cos(a), p[1] + 0.85 * math.sin(a), 0.11], p + [0, 0, -0.01], 0.1, "final_orbit")
            caption("Parked again: all four hoops on the track, 8° stance")
            if t_end is None and ts > 3.0:
                t_end = t
        hud(stage, p, v, lift, thr)
        if cam_dir and int(round((t - t_rec0) / dt)) % frame_steps == 0:
            cam.saveImage(os.path.join(cam_dir, f"{int(round((t - t_rec0) / 0.04)):05d}.jpg"), 85)
        if int(round(t / dt)) % 5 == 0:
            log.append({"t": round(t, 3), "stage": stage, "p": p.tolist(), "v": v.tolist(), "rpy": rpy.tolist(), "contacts": nc,
                        "lift_pct": lift, "throttle_pct": thr, "barrier_hits": barrier_hits(),
                        "hoop_bottoms": [h.getPosition()[2] - S["geometry"]["hoop"]["outer_radius_m"] for h in hoops]})
        if t_end is not None or t > cfg["max_time"]:
            break

    movie_ok = finish_movie(sup, dt_ms, cfg["movie"]) if rec else None
    json.dump({"events": events, "shots": shots, "t_rec0": t_rec0, "log": log, "completed": t_end is not None, "movie_ok": movie_ok},
              open(cfg["telemetry"], "w"))
    for _ in range(10):
        sup.step(dt_ms)
    sup.simulationQuit(0)
