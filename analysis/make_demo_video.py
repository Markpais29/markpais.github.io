#!/usr/bin/env python3
"""Render and cut the product-ad demo video of the hybrid toroidal drone.

  python3 analysis/make_demo_video.py            # render both scenes in Webots, then compose
  python3 analysis/make_demo_video.py --compose  # re-cut from the existing raw renders

1. Render (Webots, headless under Xvfb, 1920x1080 @ 25 fps, clean footage, no labels):
     webots/worlds/demo_studio.wbt    -> analysis/demo/raw/studio.mp4 + studio.json (shot list)
     webots/worlds/demo_showcase.wbt  -> analysis/demo/raw/arena.mp4  + arena.json  (events, shots, telemetry)
                                         + analysis/demo/raw/downcam/*.jpg (downward camera, one per frame)
   Render quality (shadows, anti-aliasing, ambient occlusion) is switched on in the Webots
   preferences for the render only and restored afterwards.
2. Compose (Python + ffmpeg): edit list from the shot lists, colour grade, letterbox, animated
   type, telemetry HUD and downward-camera picture-in-picture, a synthesized 120 BPM score cut
   to the edit, H.264/AAC encode -> analysis/demo/hybrid_drone_ad.mp4 + contact sheet.

Every number shown on screen comes from docs/specs.json or from the Webots telemetry of this
render. The arena choreography values below (pop-up height, hop pulse, ...) are presentation
choices for the scripted demo, not spec inputs.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import wave
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy import signal

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "demo"
RAW = OUT / "raw"
S = json.loads((ROOT / "docs" / "specs.json").read_text())
W, H, FPS, SR = 1920, 1080, 25, 44100
BEAT = 0.5  # 120 BPM: every cut lands on a beat
ORANGE, WHITE, GREY = (245, 106, 20), (255, 255, 255), (200, 205, 212)

ARENA_CHOREO = {"x_popup": 7.8, "popup_alt": 0.85, "popup_speed": 1.8, "x_after_barrier": 0.9, "landing_speed": 0.7,
                "hop_throttle": 0.70, "hop_pulse_s": 0.10, "hop_coast_lift": 0.85, "hover_alt": 1.3, "spin_s": 6.0,
                "flyback_dist": 8.0, "flyback_s": 5.0, "max_time": 80}


# ============================================================================ render
def webots_conf():
    confs = sorted(Path.home().glob(".config/Cyberbotics/Webots-*.conf"))
    return confs[-1] if confs else None


def render(scene):
    world = {"studio": "demo_studio.wbt", "arena": "demo_showcase.wbt"}[scene]
    RAW.mkdir(parents=True, exist_ok=True)
    cfg = {"scene": scene, "record": True, "movie": str(RAW / f"{scene}.mp4"), "width": W, "height": H,
           "telemetry": str(RAW / f"{scene}.json")}
    if scene == "arena":
        cfg.update(ARENA_CHOREO, cam_dir=str(RAW / "downcam"))
        shutil.rmtree(RAW / "downcam", ignore_errors=True)
        # hide the Webots camera overlay: the picture-in-picture is composited in post
        proj = ROOT / "webots" / "worlds" / ".demo_showcase.wbproj"
        if proj.exists():
            proj.write_text(re.sub(r"renderingDevicePerspectives: .*", "renderingDevicePerspectives: hybrid_drone:down_camera;0;1;0;0",
                                   proj.read_text()))
    cfg_path = RAW / f"{scene}_cfg.json"
    cfg_path.write_text(json.dumps(cfg, indent=1))
    for f in (cfg["movie"], cfg["telemetry"]):
        Path(f).unlink(missing_ok=True)
    cmd = ["xvfb-run", "-a", "-s", "-screen 0 2560x1440x24", "/opt/webots/webots", "--batch", "--mode=fast",
           "--stdout", "--stderr", str(ROOT / "webots" / "worlds" / world)]
    print(f"[render] {scene}: {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, env={**os.environ, "HYBRID_DEMO": str(cfg_path)}, check=False, timeout=3600,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    tel = json.loads(Path(cfg["telemetry"]).read_text())
    if not tel.get("movie_ok"):
        sys.exit(f"[render] {scene}: Webots did not produce the movie")
    if scene == "arena" and not tel.get("completed"):
        sys.exit("[render] arena: choreography did not complete")
    print(f"[render] {scene}: ok", flush=True)


def render_all():
    subprocess.run([sys.executable, str(ROOT / "webots" / "generate_webots.py")], check=True)
    conf = webots_conf()
    backup = conf.read_text() if conf else None
    try:
        if conf:  # shadows, anti-aliasing and ambient occlusion for the render only
            s = re.sub(r"GTAO=\d+", "GTAO=2", backup)
            s = s.replace("disableAntiAliasing=true", "disableAntiAliasing=false").replace("disableShadows=true", "disableShadows=false")
            conf.write_text(s)
        render("studio")
        render("arena")
    finally:
        if conf:
            conf.write_text(backup)


# ============================================================================ footage
def clip_frames(path, t0, dur):
    """Decode [t0, t0+dur) of a movie as RGB uint8 frames (exactly round(dur*FPS) frames, last one repeated if short)."""
    n = int(round(dur * FPS))
    p = subprocess.Popen(["ffmpeg", "-v", "error", "-ss", f"{t0:.3f}", "-i", str(path), "-frames:v", str(n), "-f", "rawvideo",
                          "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-"], stdout=subprocess.PIPE)
    last = None
    for _ in range(n):
        buf = p.stdout.read(W * H * 3)
        if len(buf) == W * H * 3:
            last = np.frombuffer(buf, np.uint8).reshape(H, W, 3)
        yield last if last is not None else np.zeros((H, W, 3), np.uint8)
    p.stdout.close()
    p.wait()


# ============================================================================ grade, type, overlays
def build_grade():
    x = np.arange(256) / 255.0
    s = x + 0.10 * np.sin(2 * np.pi * x) * (0.5 - np.abs(x - 0.5)) * 2 * -0.5  # gentle S-curve
    s = np.clip(0.5 + (s - 0.5) * 1.07, 0, 1)
    lut = np.stack([np.clip(s * 1.02 + 0.004, 0, 1),  # warm highlights
                    s,
                    np.clip(s * 0.98 + 0.012 * (1 - x), 0, 1)], axis=1)  # cool shadows
    lut = (lut * 255).astype(np.uint8)
    yy, xx = np.mgrid[0:H, 0:W]
    r = np.hypot((xx - W / 2) / (W / 2), (yy - H / 2) / (H / 2)) / math.sqrt(2)
    vig = (1 - 0.42 * r ** 2.4).astype(np.float32)[..., None]
    return lut, vig


LUT, VIG = None, None
BAR = 96  # letterbox bar height (2.2:1 picture)


def grade(fr):
    g = np.stack([LUT[fr[..., c], c] for c in range(3)], axis=-1).astype(np.float32)
    luma = (g @ np.array([0.2126, 0.7152, 0.0722], np.float32))[..., None]
    g = np.clip((luma + 0.86 * (g - luma)) * VIG, 0, 255).astype(np.uint8)  # slightly muted colour, vignette
    g[:BAR] = 0
    g[H - BAR:] = 0
    return g


def font(name, size):
    inter = Path("/usr/share/fonts/opentype/inter")
    webots = Path("/opt/webots/resources/fonts")
    fallback = {"black": "Arial Black.ttf", "bold": "Arial Black.ttf", "semibold": "Arial.ttf", "medium": "Arial.ttf",
                "light": "Raleway-Light.ttf", "thin": "Raleway-Light.ttf"}
    files = {"black": "InterDisplay-Black.otf", "bold": "InterDisplay-Bold.otf", "semibold": "Inter-SemiBold.otf",
             "medium": "Inter-Medium.otf", "light": "Inter-Light.otf", "thin": "InterDisplay-Thin.otf"}
    p = inter / files[name]
    return ImageFont.truetype(str(p if p.exists() else webots / fallback[name]), size)


_TEXT_CACHE = {}


def text_img(text, weight, size, color, tracking=0.0):
    """RGBA image of a line of text with letter spacing (tracking in em)."""
    key = (text, weight, size, color, round(tracking, 3))
    if key in _TEXT_CACHE:
        return _TEXT_CACHE[key]
    f = font(weight, size)
    asc, desc = f.getmetrics()
    adv = [f.getlength(c) for c in text]
    width = int(sum(adv) + tracking * size * max(len(text) - 1, 0)) + 4
    im = Image.new("RGBA", (max(width, 1), asc + desc + 4), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    x = 2
    for c, a in zip(text, adv):
        d.text((x, 2), c, font=f, fill=color + (255,))
        x += a + tracking * size
    if len(_TEXT_CACHE) > 400:
        _TEXT_CACHE.clear()
    _TEXT_CACHE[key] = im
    return im


def ease(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def put(canvas, im, x, y, alpha, anchor="lt"):
    if alpha <= 0.003:
        return
    if anchor[0] == "m":
        x -= im.width // 2
    if anchor[1] == "m":
        y -= im.height // 2
    if alpha < 0.999:
        im = im.copy()
        im.putalpha(im.getchannel("A").point(lambda a: int(a * alpha)))
    canvas.alpha_composite(im, (int(x), int(y)))


_GRAD = {}


def shade(canvas, alpha, height=430):
    """Soft black gradient behind lower captions so type stays legible over busy footage."""
    if height not in _GRAD:
        a = (np.linspace(0, 1, height) ** 1.6 * 175).astype(np.uint8)
        g = np.zeros((height, W, 4), np.uint8)
        g[..., 3] = a[:, None]
        _GRAD[height] = Image.fromarray(g, "RGBA")
    put(canvas, _GRAD[height], 0, H - BAR - height, alpha)


def caption_alpha(t, t_in, t_out, fade_in=0.45, fade_out=0.3):
    return ease((t - t_in) / fade_in) * (1 - ease((t - (t_out - fade_out)) / fade_out))


def lower_third(canvas, cap, t, dur):
    """Kicker (orange, tracked caps), title (bold), sub (light), bottom-left above the letterbox bar."""
    t_in, t_out = cap.get("t_in", 0.25), cap.get("t_out", dur)
    a = caption_alpha(t, t_in, t_out)
    if a <= 0:
        return
    rise = 14 * (1 - ease((t - t_in) / 0.6))
    shade(canvas, a)
    x0, y = 110, H - BAR - 70
    if cap.get("sub"):
        im = text_img(cap["sub"], "light", 32, GREY, 0.01)
        put(canvas, im, x0, y - im.height + rise, a * ease((t - t_in - 0.15) / 0.45))
        y -= im.height + 6
    if cap.get("title"):
        im = text_img(cap["title"], "bold", 66, WHITE, -0.005)
        put(canvas, im, x0 - 3, y - im.height + rise, a)
        y -= im.height + 4
    if cap.get("kicker"):
        im = text_img(cap["kicker"], "semibold", 24, ORANGE, 0.32)
        put(canvas, im, x0, y - im.height + rise, a)
        bar = Image.new("RGBA", (int(46 * ease((t - t_in) / 0.5)) + 1, 3), ORANGE + (255,))
        put(canvas, bar, x0, y - im.height - 14 + rise, a)


def centre_title(canvas, cap, t, dur):
    a = caption_alpha(t, cap.get("t_in", 0.4), cap.get("t_out", dur), 0.7, 0.5)
    if a <= 0:
        return
    trk = 0.04 + 0.06 * ease((t - cap.get("t_in", 0.4)) / (dur * 0.9))  # slow tracking-out
    big = text_img(cap["title"], cap.get("weight", "black"), cap.get("size", 118), WHITE, trk + cap.get("tracking", 0.0))
    y = cap.get("y", H // 2)
    if y > H // 2:
        shade(canvas, a, 520)
    put(canvas, big, W // 2, y, a, "mm")
    if cap.get("sub"):
        sub = text_img(cap["sub"], "light", 40, ORANGE if cap.get("orange_sub") else GREY, 0.34)
        put(canvas, sub, W // 2, y + big.height // 2 + 24, a * ease((t - cap.get("t_in", 0.4) - 0.5) / 0.7), "mm")


def hud(canvas, tel, t_sim):
    """Telemetry readout in the bottom letterbox bar (interpolated from the Webots log)."""
    log = tel["_log_arrays"]
    i = int(np.clip(np.searchsorted(log["t"], t_sim), 1, len(log["t"]) - 1))
    w = (t_sim - log["t"][i - 1]) / max(log["t"][i] - log["t"][i - 1], 1e-6)
    speed = (1 - w) * log["speed"][i - 1] + w * log["speed"][i]
    alt = (1 - w) * log["alt"][i - 1] + w * log["alt"][i]
    mode = "GROUND" if log["contacts"][i] > 0 else "AIR"
    items = [("MODE", mode), ("SPEED", f"{speed:4.2f} m/s"), ("ALTITUDE", f"{max(alt, 0):4.2f} m"),
             ("LIFT", f"{log['lift'][i]:3.0f} %")]
    x = W - 110
    y = H - BAR // 2
    for label, val in reversed(items):
        v = text_img(val, "medium", 24, WHITE, 0.06)
        lb = text_img(label, "semibold", 16, ORANGE, 0.3)
        x -= v.width
        put(canvas, v, x, y - v.height // 2, 0.92)
        x -= lb.width + 10
        put(canvas, lb, x, y - lb.height // 2 + 2, 0.92)
        x -= 46
    dot = Image.new("RGBA", (8, 8), (0, 0, 0, 0))
    ImageDraw.Draw(dot).ellipse((0, 0, 7, 7), fill=(255, 60, 40, 255))
    put(canvas, dot, 110, y - 4, 0.9 if int(t_sim * 2) % 2 == 0 else 0.35)
    put(canvas, text_img("SIMULATION TELEMETRY · WEBOTS", "semibold", 16, GREY, 0.3), 128, y - 9, 0.85)


def pip(canvas, frame_idx, alpha):
    p = RAW / "downcam" / f"{frame_idx:05d}.jpg"
    if alpha <= 0 or not p.exists():
        return
    im = Image.open(p).convert("RGB").resize((448, 336), Image.LANCZOS).convert("RGBA")
    box = Image.new("RGBA", (im.width + 4, im.height + 4), (255, 255, 255, 90))
    box.alpha_composite(im, (2, 2))
    x, y = W - 110 - box.width, BAR + 40
    put(canvas, box, x, y, alpha)
    put(canvas, text_img("DOWNWARD CAMERA · LIVE", "semibold", 18, WHITE, 0.3), x, y - 30, alpha)


# ============================================================================ edit list
def snap(d):
    """Shorten to a whole number of beats (never longer: that would show the start of the next shot)."""
    return max(BEAT, math.floor(d / BEAT + 1e-6) * BEAT)


def build_edit(st, ar):
    E = []  # segments: src, t0 (movie time), dur, caps, flags
    sh = {s["name"]: s for s in st["shots"]}

    def studio(name, t_from=0.0, dur=None, **kw):
        s = sh[name]
        d = dur if dur is not None else s["t1"] - s["t0"] - t_from
        E.append({"src": "studio", "t0": s["t0"] + t_from, "dur": d, **kw})

    E.append({"src": "black", "dur": 2.0, "caps": [{"style": "centre", "title": "INTRODUCING", "size": 40, "weight": "light", "tracking": 0.5,
                                                          "t_in": 0.3, "t_out": 1.8}]})
    studio("macro_prop", 0.3, 3.5, xfade=0.5)
    studio("macro_hoop", 0.3, 3.5)
    studio("macro_motor", 0.3, 2.0)
    studio("hero", 0.0, 6.0, flash=True, caps=[{"style": "centre", "title": sh["hero"]["title"], "sub": sh["hero"]["sub"],
                                                 "t_in": 0.5, "t_out": 5.6, "orange_sub": True,
                                                 "y": H - BAR - 200}])
    studio("explode", 0.0, 6.0, caps=[{"title": sh["explode"]["title"], "sub": sh["explode"]["sub"], "kicker": "DESIGN",
                                       "t_in": 1.2, "t_out": 5.8}])
    for s in st["shots"]:
        if s["name"].startswith("spot_"):
            studio(s["name"], 0.0, 2.5, caps=[{"title": s["title"], "sub": s["sub"],
                                                "kicker": f"{s['index']:02d} / {s['count']:02d}   {s['kicker']}", "t_in": 0.2, "t_out": 2.45}])
    studio("assemble", 0.0, 4.0, caps=[{"title": sh["assemble"]["title"], "sub": sh["assemble"]["sub"], "kicker": "ALL-UP",
                                        "t_in": 2.4, "t_out": 4.0}])
    studio("finale", 0.5, 4.0, caps=[{"style": "centre", "title": "ON THE ROAD.  IN THE AIR.", "size": 84, "t_in": 0.6, "t_out": 4.0,
                                     "y": H - BAR - 150}],
           dip_white_out=0.5)

    # ---------------- arena: shot boundaries from the Webots telemetry (sim time -> movie time)
    r0 = ar["t_rec0"]
    shots = ar["shots"]  # each shot name appears once (the camera logs a shot only when it changes)
    start = {s["shot"]: s["t"] for s in shots}
    end = {s["shot"]: (shots[i + 1]["t"] if i + 1 < len(shots) else ar["log"][-1]["t"]) for i, s in enumerate(shots)}

    def arena(shot, a=0.0, dmax=None, **kw):
        d = end[shot] - start[shot] - a
        if dmax:
            d = min(d, dmax)
        E.append({"src": "arena", "t0": start[shot] + a - r0, "dur": snap(d), "hud": True, **kw})

    num = arena_numbers(ar)
    arena("parked_orbit", 0.2, dmax=3.0, flash_white_in=0.6,
          caps=[{"kicker": "GROUND MODE", "title": "Parks on four hoops", "sub": f"{num['stance']:.0f}° nose-down rolling stance",
                 "t_in": 0.5}])
    arena("roll_track", 0.0, caps=[{"kicker": "DRIVE", "title": "Rolls on thrust alone",
                                    "sub": f"{num['lift']:.0f}% lift · the stance tilts thrust forward · {num['v_roll']:.1f} m/s",
                                    "t_in": 0.3}])
    arena("roll_ahead", max(0.0, (end["roll_ahead"] - start["roll_ahead"]) - 3.5))
    arena("barrier_low", 0.0, caps=[{"kicker": "FLIGHT", "title": "Pops up over obstacles",
                                     "sub": f"clears the {num['barrier_h']:.2f} m wall by {num['clearance']:.2f} m", "t_in": 0.4}])
    arena("chase_low", 0.0, dmax=3.5, caps=[{"kicker": "LANDING", "title": "Touches down rolling",
                                             "sub": "anti-bounce thrust ramp · passive rolling stop", "t_in": 0.3}])
    arena("hops_low", 0.0, caps=[{"kicker": "STEERING", "title": "Turns with micro-hops",
                                  "sub": f"two hops · {num['uturn']:.0f}° U-turn", "t_in": 0.3}])
    arena("crane", 0.0, dmax=3.0, caps=[{"kicker": "TAKEOFF", "title": "Lifts straight off the road",
                                         "sub": f"thrust-to-weight {num['twr']} · hover at {num['hover_thr']:.0f}% throttle", "t_in": 0.3}])
    arena("sky_orbit", 0.0, dmax=5.5, pip=True, caps=[{"kicker": "AIR MODE", "title": "A true 5-inch quad",
                                                       "sub": f"{num['hover_min']:.1f} min hover (model) · 360° yaw", "t_in": 0.4}])
    arena("flyover", 2.5, dmax=3.5)  # the drone comes over the wall and passes overhead
    arena("land_low", 0.0, caps=[{"kicker": "BACK ON THE ROAD", "title": "Lands in its rolling stance", "t_in": 0.3}])
    arena("final_orbit", 0.3, dmax=2.5, dip_black_out=0.5)
    E.append({"src": "outro", "dur": 7.5, "num": num})
    t = 0.0
    for e in E:  # a crossfade overlaps the previous segment, so it starts xfade earlier (keeps the score in sync)
        e["at"] = t - e.get("xfade", 0.0)
        t = e["at"] + e["dur"]
    return E, num


def arena_numbers(ar):
    lg = ar["log"]
    bx = S["webots"]["arena"]["barrier_x_m"]
    bsz = S["webots"]["arena"]["barrier_size_m"]
    reach = bsz[0] / 2 + abs(S["conventions"]["motors"][0]["x_m"]) + S["geometry"]["hoop"]["outer_radius_m"]
    over = [min(r["hoop_bottoms"]) for r in lg if abs(r["p"][0] - bx) < reach and r["stage"] in ("popup", "descend")]
    t_hop = next(r for r in lg if r["stage"] == "hop_pulse")
    t_to = next(r for r in lg if r["stage"] == "takeoff")
    uturn = abs(math.degrees(math.atan2(math.sin(t_to["rpy"][2] - t_hop["rpy"][2]), math.cos(t_to["rpy"][2] - t_hop["rpy"][2]))))
    return {"stance": S["ground"]["stance_pitch_deg"], "lift": S["ground"]["lift_fraction_range"][1] * 100,
            "v_roll": max(math.hypot(*r["v"][:2]) for r in lg if r["stage"] == "rolling"),
            "barrier_h": bsz[2], "clearance": min(over) - bsz[2], "uturn": uturn,
            "twr": S["propulsion"]["twr_at_100pct"], "hover_thr": S["propulsion"]["hover_throttle_thrust_normalized"] * 100,
            "hover_min": S["electrical"]["hover"]["endurance_min_estimate"], "auw": S["mass_budget"]["auw_g"],
            "prop_d": S["geometry"]["prop"]["diameter_m"] * 1000, "hoop_d": S["geometry"]["hoop"]["outer_radius_m"] * 2000,
            "damp_demo": S["inputs"]["hoop_bearing_damping_realistic"]["value"],
            "damp_spec": S["inputs"]["hoop_bearing_damping"]["value"]}


def outro(canvas, t, num):
    a = ease((t - 0.2) / 0.8)
    put(canvas, text_img("HYBRID TOROIDAL DRONE", "black", 92, WHITE, 0.05 + 0.03 * ease(t / 7)), W // 2, 250, a, "mm")
    put(canvas, text_img("FLIES.  ROLLS.  HOPS.", "light", 34, ORANGE, 0.4), W // 2, 330, a * ease((t - 0.6) / 0.8), "mm")
    grid = [(f"{num['twr']}", "thrust-to-weight"), (f"{num['hover_min']:.1f} min", "hover (model)"),
            (f"{num['v_roll']:.1f} m/s", "rolling (sim, 30% lift)"), (f"{num['auw']:.1f} g", "all-up weight"),
            (f"Ø{num['prop_d']:.0f} mm", "toroidal props"), (f"Ø{num['hoop_d']:.0f} mm", "rolling hoops")]
    for k, (v, lb) in enumerate(grid):
        cx = W // 2 + (k % 3 - 1) * 440
        cy = 520 + (k // 3) * 170
        b = a * ease((t - 1.0 - 0.12 * k) / 0.6)
        put(canvas, text_img(v, "bold", 62, WHITE, 0.0), cx, cy, b, "mm")
        put(canvas, text_img(lb.upper(), "semibold", 18, GREY, 0.3), cx, cy + 52, b, "mm")
    fine = (f"Rendered in Webots from docs/specs.json. Demo world uses hoop bearing damping {num['damp_demo']:g} N·m·s/rad "
            f"(spec input {num['damp_spec']:g} under review). Demo choreography, not the Step 4 flight controller.")
    put(canvas, text_img(fine, "light", 18, (150, 155, 162), 0.02), W // 2, H - BAR - 40, a * ease((t - 2.0) / 1.0), "mm")


# ============================================================================ compose video
def compose(E, st, ar, out_path):
    global LUT, VIG
    LUT, VIG = build_grade()
    lg = ar["log"]
    cg = S["geometry"]["rest_pose"]["cg_height_m"]
    ar["_log_arrays"] = {"t": np.array([r["t"] for r in lg]), "speed": np.array([math.hypot(*r["v"][:2]) for r in lg]),
                         "alt": np.array([r["p"][2] - cg for r in lg]), "contacts": np.array([r["contacts"] for r in lg]),
                         "lift": np.array([r["lift_pct"] for r in lg])}
    enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
                            "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "19", "-pix_fmt", "yuv420p", str(out_path)],
                           stdin=subprocess.PIPE)
    held = []  # frames withheld for a crossfade into the next segment
    for k, e in enumerate(E):
        held_next = []
        nxt = E[k + 1] if k + 1 < len(E) else {}
        f0, f1 = int(round(e["at"] * FPS)), int(round((e["at"] + e["dur"]) * FPS))  # frame-exact boundaries
        n = f1 - f0
        n_hold = f1 - int(round(nxt["at"] * FPS)) if nxt.get("xfade") else 0
        if e["src"] in ("studio", "arena"):
            src = clip_frames(RAW / f"{e['src']}.mp4", e["t0"], n / FPS)
        else:
            src = (np.zeros((H, W, 3), np.uint8) for _ in range(n))
        print(f"[compose] {k:2d} {e['src']:6s} at {e['at']:6.2f} s  dur {e['dur']:4.1f} s", flush=True)
        for i, fr in enumerate(src):
            t = i / FPS
            g = grade(fr) if e["src"] in ("studio", "arena") else fr.copy()
            canvas = Image.fromarray(g).convert("RGBA")
            for cap in e.get("caps", []):
                (centre_title if cap.get("style") == "centre" else lower_third)(canvas, cap, t, e["dur"])
            if e.get("hud"):
                hud(canvas, ar, e["t0"] + ar["t_rec0"] + t)
            if e.get("pip"):
                pip(canvas, int(round((e["t0"] + t) / 0.04)), ease(t / 0.5) * (1 - ease((t - e["dur"] + 0.4) / 0.4)))
            if e["src"] == "outro":
                outro(canvas, t, e["num"])
            out = np.asarray(canvas.convert("RGB")).astype(np.float32)
            if e.get("flash") and t < 0.24:
                out = out + (255 - out) * (1 - t / 0.24) ** 2
            if e.get("flash_white_in") and t < e["flash_white_in"]:
                out = out + (255 - out) * (1 - t / e["flash_white_in"]) ** 1.5
            if e.get("dip_white_out") and t > e["dur"] - e["dip_white_out"]:
                out = out + (255 - out) * ease((t - e["dur"] + e["dip_white_out"]) / e["dip_white_out"])
            if e.get("dip_black_out") and t > e["dur"] - e["dip_black_out"]:
                out = out * (1 - ease((t - e["dur"] + e["dip_black_out"]) / e["dip_black_out"]))
            if e["src"] == "outro" and t > e["dur"] - 1.0:
                out = out * (1 - ease((t - e["dur"] + 1.0) / 1.0))
            if e.get("xfade") and i < len(held):
                w = (i + 1) / (len(held) + 1)
                out = held[i] * (1 - w) + out * w
            out = np.clip(out, 0, 255).astype(np.uint8)
            if n_hold and i >= n - n_hold:
                held_next.append(out.astype(np.float32))
                continue
            enc.stdin.write(out.tobytes())
        held = held_next
    enc.stdin.close()
    enc.wait()


# ============================================================================ score (synthesized, 120 BPM, A minor)
def adsr(n, a, d, s, r, sr=SR):
    a, d, r = min(int(a * sr), n), min(int(d * sr), n), min(int(r * sr), n)
    env = np.full(n, s, np.float32)
    env[:a] = np.linspace(0, 1, a, endpoint=False)
    env[a:a + d] = np.linspace(1, s, len(env[a:a + d]))
    if r:
        env[-r:] *= np.linspace(1, 0, r)
    return env


def saw(freq, n, harmonics=24, detune=0.0):
    t = np.arange(n) / SR
    out = np.zeros(n, np.float32)
    for k in range(1, harmonics + 1):
        if k * freq > SR / 2.2:
            break
        out += np.sin(2 * np.pi * k * freq * (1 + detune) * t) / k
    return out * 0.55


def lowpass(x, fc, order=2):
    return signal.sosfilt(signal.butter(order, min(fc, SR / 2.1), "low", fs=SR, output="sos"), x).astype(np.float32)


def highpass(x, fc, order=2):
    return signal.sosfilt(signal.butter(order, fc, "high", fs=SR, output="sos"), x).astype(np.float32)


def bandpass(x, f1, f2, order=2):
    return signal.sosfilt(signal.butter(order, [f1, f2], "band", fs=SR, output="sos"), x).astype(np.float32)


def midi(m):
    return 440.0 * 2 ** ((m - 69) / 12)


def score(E, path):
    T = E[-1]["at"] + E[-1]["dur"] + 0.5
    N = int(T * SR)
    L, R = np.zeros(N, np.float32), np.zeros(N, np.float32)
    rng = np.random.default_rng(7)
    t_title = next(e["at"] for e in E if e.get("flash"))
    t_arena = next(e["at"] for e in E if e["src"] == "arena")
    t_outro = next(e["at"] for e in E if e["src"] == "outro")

    def add(sig, t0, gain=1.0, pan=0.0):
        i0 = int(t0 * SR)
        if i0 >= N:
            return
        sig = sig[:N - i0] * gain
        L[i0:i0 + len(sig)] += sig * math.sqrt(0.5 * (1 - pan))
        R[i0:i0 + len(sig)] += sig * math.sqrt(0.5 * (1 + pan))

    def kick(level=1.0):
        n = int(0.45 * SR)
        t = np.arange(n) / SR
        f = 45 + 95 * np.exp(-t * 28)
        body = np.sin(2 * np.pi * np.cumsum(f) / SR) * np.exp(-t * 7.5)
        click = highpass(rng.standard_normal(n).astype(np.float32), 2500) * np.exp(-t * 300) * 0.25
        return (body + click) * level

    def hat(open_=False):
        n = int((0.22 if open_ else 0.05) * SR)
        t = np.arange(n) / SR
        return highpass(rng.standard_normal(n).astype(np.float32), 7000) * np.exp(-t * (18 if open_ else 90)) * 0.35

    def clap():
        n = int(0.35 * SR)
        t = np.arange(n) / SR
        env = sum(np.exp(-np.clip(t - d, 0, None) * 60) * (t >= d) for d in (0, 0.011, 0.023)) + 0.4 * np.exp(-t * 12)
        return bandpass(rng.standard_normal(n).astype(np.float32), 900, 4500) * env * 0.5

    def impact(length=3.0):
        n = int(length * SR)
        t = np.arange(n) / SR
        boom = np.sin(2 * np.pi * np.cumsum(30 + 60 * np.exp(-t * 9)) / SR) * np.exp(-t * 1.6)
        noise = lowpass(rng.standard_normal(n).astype(np.float32), 1800) * np.exp(-t * 5) * 0.5
        return (boom + noise) * 1.1

    def riser(length=2.0):
        n = int(length * SR)
        t = np.arange(n) / SR
        x = rng.standard_normal(n).astype(np.float32)
        out = np.zeros(n, np.float32)
        seg = n // 16
        for k in range(16):  # stepped band-pass sweep
            fc = 300 * (8000 / 300) ** (k / 15)
            out[k * seg:(k + 1) * seg] = bandpass(x[k * seg:(k + 1) * seg + 0], fc * 0.7, min(fc * 1.4, 20000))
        tone = np.sin(2 * np.pi * np.cumsum(110 * 4 ** (t / length)) / SR) * 0.15
        return (out * 0.6 + tone) * (t / length) ** 2

    def whoosh(length=0.8):
        n = int(length * SR)
        t = np.arange(n) / SR
        return bandpass(rng.standard_normal(n).astype(np.float32), 400, 3000) * np.sin(np.pi * t / length) ** 2 * 0.5

    def pad(notes, t0, dur, gain=0.12, cutoff=1400, attack=0.6):
        n = int(dur * SR)
        x = sum(saw(midi(m), n, 16, d) for m in notes for d in (-0.003, 0.003))
        x = lowpass(x, cutoff, 4) * adsr(n, attack, 0.3, 0.85, 0.8)
        add(x, t0, gain, -0.25)
        add(x, t0 + 0.012, gain, 0.25)

    def bass(m, t0, dur, gain=0.32):
        n = int(dur * SR)
        x = lowpass(saw(midi(m), n, 12), 380) + 0.6 * np.sin(2 * np.pi * midi(m) * np.arange(n) / SR)
        add(x * adsr(n, 0.005, 0.15, 0.7, 0.05), t0, gain)

    def pluck(m, t0, gain=0.1, pan=0.0):
        n = int(0.3 * SR)
        x = lowpass(saw(midi(m), n, 20), 2600) * adsr(n, 0.002, 0.12, 0.0, 0.0)
        add(x, t0, gain, pan)

    prog = [(57, [57, 60, 64]), (53, [53, 57, 60]), (48, [48, 52, 55]), (55, [55, 59, 62])]  # Am F C G
    bar = 4 * BEAT
    # intro: dark pad + heartbeat sub, riser into the title hit
    pad([45, 52, 57], 0.0, t_title + 0.5, 0.06, 520, attack=3.0)
    for k in range(int(2.0 / BEAT), int(t_title / BEAT)):
        add(kick(0.35 if k % 2 == 0 else 0.18), k * BEAT, 0.8)
        if k * BEAT >= 5.5:
            add(hat(), k * BEAT + BEAT / 2, 0.3, 0.3)
    add(riser(2.0), t_title - 2.0, 0.55)
    add(impact(), t_title, 0.9)
    # main groove up to the arena
    tb = t_title
    while tb < t_arena - 1e-6:
        chord = prog[int(round((tb - t_title) / (2 * bar))) % 4]
        dur = min(2 * bar, t_arena - tb)
        pad(chord[1], tb, dur, 0.06, 1800)
        for b in range(int(round(dur / BEAT))):
            tt = tb + b * BEAT
            add(kick(), tt, 0.75)
            add(hat(), tt + BEAT / 2, 0.45, 0.35)
            bass(chord[0] - 12, tt, BEAT * 0.9)
            if tt > t_title + 6 * BEAT:  # arpeggio after the title
                for q in range(2):
                    pluck(chord[1][(b * 2 + q) % 3] + 12, tt + q * BEAT / 2, 0.07, -0.4 + 0.8 * ((b + q) % 2))
        tb += 2 * bar
    for e in E:
        if e["src"] == "studio" and e is not E[1]:
            add(whoosh(0.6), e["at"] - 0.3, 0.25, 0.0)
    add(riser(2.0), t_arena - 2.0, 0.6)
    add(impact(), t_arena, 1.0)
    # arena drop: claps, open hats, octave bass, faster arps
    tb = t_arena
    while tb < t_outro - 1e-6:
        chord = prog[int(round((tb - t_arena) / (2 * bar))) % 4]
        dur = min(2 * bar, t_outro - tb)
        pad(chord[1], tb, dur, 0.07, 2600)
        for b in range(int(round(dur / BEAT))):
            tt = tb + b * BEAT
            add(kick(), tt, 0.85)
            add(hat(open_=True), tt + BEAT / 2, 0.35, 0.3)
            add(hat(), tt + BEAT / 4, 0.25, -0.3)
            add(hat(), tt + 3 * BEAT / 4, 0.25, -0.3)
            if b % 2 == 1:
                add(clap(), tt, 0.55)
            bass(chord[0] - 12 + (12 if b % 2 else 0), tt, BEAT * 0.45)
            bass(chord[0] - 12, tt + BEAT / 2, BEAT * 0.45)
            for q in range(4):
                pluck(chord[1][(b * 4 + q) % 3] + 12 + (12 if q == 3 else 0), tt + q * BEAT / 4, 0.06, -0.5 + (q % 2))
        tb += 2 * bar
    add(impact(4.0), t_outro, 0.9)
    pad([45, 52, 57, 64], t_outro, T - t_outro, 0.12, 1200)
    # reverb, master
    n_ir = int(1.8 * SR)
    t = np.arange(n_ir) / SR
    irl = lowpass(rng.standard_normal(n_ir).astype(np.float32), 5000) * np.exp(-t * 3.2)
    irr = lowpass(rng.standard_normal(n_ir).astype(np.float32), 5000) * np.exp(-t * 3.2)
    irl /= np.sqrt((irl ** 2).sum())  # unit-energy impulse responses, then a modest send
    irr /= np.sqrt((irr ** 2).sum())
    wetl = signal.fftconvolve(L, irl)[:N] * 0.22
    wetr = signal.fftconvolve(R, irr)[:N] * 0.22
    mix = np.stack([L + wetl, R + wetr], axis=1)
    mix = highpass(mix.T, 28).T
    mix = np.tanh(mix * 1.1) / np.tanh(1.1)
    mix /= max(1e-6, np.abs(mix).max()) / 0.89
    fade = np.ones(N, np.float32)
    fade[-int(1.5 * SR):] = np.linspace(1, 0, int(1.5 * SR)) ** 2
    mix *= fade[:, None]
    pcm = (mix * 32767).astype(np.int16)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes(pcm.tobytes())
    rms = 20 * math.log10(float(np.sqrt((mix ** 2).mean())) + 1e-9)
    print(f"[score] {T:.1f} s, RMS {rms:.1f} dBFS", flush=True)


def contact_sheet(video, out_png, n=24):
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(video)],
                               capture_output=True, text=True).stdout)
    tiles = []
    for k in range(n):
        t = (k + 0.5) * dur / n
        raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", f"{t:.2f}", "-i", str(video), "-frames:v", "1", "-f", "rawvideo",
                              "-pix_fmt", "rgb24", "-s", "480x270", "-"], capture_output=True).stdout
        tiles.append(Image.frombytes("RGB", (480, 270), raw))
    sheet = Image.new("RGB", (480 * 4, 270 * (n // 4)))
    for k, im in enumerate(tiles):
        sheet.paste(im, ((k % 4) * 480, (k // 4) * 270))
    sheet.save(out_png)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--compose", action="store_true", help="skip rendering; re-cut from analysis/demo/raw")
    args = ap.parse_args()
    if not args.compose:
        render_all()
    st = json.loads((RAW / "studio.json").read_text())
    ar = json.loads((RAW / "arena.json").read_text())
    E, num = build_edit(st, ar)
    OUT.mkdir(parents=True, exist_ok=True)
    silent, wav, final = RAW / "picture.mp4", RAW / "score.wav", OUT / "hybrid_drone_ad.mp4"
    score(E, wav)
    compose(E, st, ar, silent)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(silent), "-i", str(wav), "-c:v", "copy", "-c:a", "aac", "-b:a", "192k",
                    "-shortest", "-movflags", "+faststart", str(final)], check=True)
    contact_sheet(final, OUT / "hybrid_drone_ad_contact_sheet.png")
    (OUT / "edit_decision_list.json").write_text(json.dumps({"segments": [{k: v for k, v in e.items() if k != "num"} for e in E],
                                                             "on_screen_numbers": num}, indent=1))
    print(f"[done] {final.relative_to(ROOT)}  ({E[-1]['at'] + E[-1]['dur']:.1f} s)")


if __name__ == "__main__":
    main()
