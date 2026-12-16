#!/usr/bin/env python3
"""Step 3: generate the Webots PROTO and the test arena from docs/specs.json.

Writes
  webots/protos/HybridToroidalDrone.proto   (R2023b+ syntax; meshes from ../../cad/*.stl)
  webots/worlds/test_arena.wbt

Every number comes from docs/specs.json (and cad/cad_properties.json for the
helix tensors). Do not edit the generated files by hand: change an input in
docs/derive_specs.py and regenerate (see PROJECT_STATE.md section 1).

Run: python3 webots/generate_webots.py
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "webots"
S = json.loads((ROOT / "docs" / "specs.json").read_text())
C = json.loads((ROOT / "cad" / "cad_properties.json").read_text())
G, MP, WB, INP = S["geometry"], S["mass_properties"], S["webots"], {k: d["value"] for k, d in S["inputs"].items()}
MESH = "../../cad/"  # PROTO-relative path to the CAD meshes (webots/protos -> cad)


def f(x, nd=6):
    return f"{float(x):.{nd}g}"


def vec(v, nd=6):
    return " ".join(f(x, nd) for x in v)


def axis_angle(R):
    R = np.asarray(R, float)
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return [0.0, 0.0, 1.0, 0.0]
    if abs(a - math.pi) < 1e-6:  # 180 deg: axis from the largest diagonal term
        k = int(np.argmax(np.diag(R)))
        ax = np.sqrt(max((R[k, k] + 1) / 2, 0.0)) * np.eye(3)[k]
        for j in range(3):
            if j != k:
                ax[j] = R[k, j] / (2 * ax[k])
        ax /= np.linalg.norm(ax)
        return [*ax, a]
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(a))
    return [*ax, a]


def physics(mass, com, inertia6):
    return (f"Physics {{ density -1 mass {f(mass)} centerOfMass [ {vec(com)} ] "
            f"inertiaMatrix [ {vec(inertia6[:3])}, {vec(inertia6[3:])} ] }}")


def inertia6(I):
    I = np.asarray(I, float)
    return [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]


def appearance(rgb, rough=0.6, metal=0.0, transp=0.0, emissive=None):
    t = f" transparency {f(transp)}" if transp else ""
    e = f" emissiveColor {vec(emissive[0])} emissiveIntensity {f(emissive[1])}" if emissive else ""
    return f"PBRAppearance {{ baseColor {vec(rgb)} roughness {f(rough)} metalness {f(metal)}{t}{e} }}"


# Visual colourway shared by the PROTO and the studio (appearance only: no physics, no verified numbers).
LOOK = {
    "frame": ((0.06, 0.06, 0.065), 0.35, 0.25),      # carbon plates
    "batt": ((0.09, 0.09, 0.1), 0.55, 0.1),          # LiPo shrink wrap
    "accent": ((0.96, 0.42, 0.08), 0.5, 0.0),        # orange accent (battery band, TPU tread, motor caps)
    "stack": ((0.05, 0.1, 0.07), 0.5, 0.3),          # FC/ESC boards
    "cam": ((0.03, 0.03, 0.035), 0.35, 0.3),
    "lens": ((0.05, 0.08, 0.16), 0.05, 0.9),
    "prop": ((0.86, 0.87, 0.89), 0.4, 0.1),
    "motor": ((0.2, 0.2, 0.22), 0.3, 1.0),
    "cradle": ((0.62, 0.64, 0.68), 0.35, 0.8),
    "rim": ((0.04, 0.04, 0.045), 0.22, 0.35),
    "tread": ((0.96, 0.42, 0.08), 0.75, 0.0),
    "roller": ((0.85, 0.86, 0.88), 0.2, 1.0),
    "mark": ((0.97, 0.97, 0.97), 0.6, 0.0),
}
DEMO_SKY = "mountains"  # TexturedBackground texture for the demo arena
R2025 = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"  # Webots asset library (demo worlds only)


def look(key, cast=None):
    rgb, rough, metal = LOOK[key]
    c = f"castShadows {cast} " if cast else ""
    return f"{c}appearance {appearance(rgb, rough, metal)}"


def electronics_shapes(cast=None):
    """Battery (with accent band), FC/ESC stack and downward camera (with lens) as Pose/Shape strings, body frame."""
    zb = G["z_levels_body_m"]
    bs = G["battery_size_m"]
    stack_h = zb["fc_centre"] - zb["esc_centre"] + 0.006
    cs = G["camera"]["size_m"]
    batt = (f'Pose {{ translation 0 0 {f(zb["battery_centre"])} children [ Shape {{ {look("batt", cast)} geometry Box {{ size {vec(bs)} }} }} '
            f'Shape {{ {look("accent", cast)} geometry Box {{ size {f(0.35 * bs[0])} {f(bs[1] + 0.001)} {f(bs[2] + 0.001)} }} }} ] }}')
    stack = (f'Pose {{ translation 0 0 {f((zb["fc_centre"] + zb["esc_centre"]) / 2)} children [ Shape {{ {look("stack", cast)} '
             f'geometry Box {{ size 0.036 0.036 {f(stack_h)} }} }} ] }}')
    cam = (f'Pose {{ translation {vec(G["camera"]["position_m"])} children [ Shape {{ {look("cam", cast)} geometry Box {{ size {f(cs)} {f(cs)} {f(cs)} }} }} '
           f'Pose {{ translation 0 0 {f(-cs / 2 - 0.0015)} children [ Shape {{ {look("lens", cast)} geometry Cylinder {{ radius {f(0.32 * cs)} height 0.003 subdivision 24 }} }} ] }} ] }}')
    return batt, stack, cam


def tread_marks(cast=None):
    """Four visual-only white marks on the tread, 90 deg apart, so hoop rotation reads on camera (hoop frame, axis y)."""
    r, w = G["hoop"]["outer_radius_m"], 2 * max(abs(y) for _, y in G["hoop"]["profile_tread_m"])
    out = []
    for k in range(4):
        a_ = k * math.pi / 2
        out.append(f"Pose {{ translation {f(r * math.sin(a_))} 0 {f(r * math.cos(a_))} rotation 0 1 0 {f(a_)} "
                   f"children [ Shape {{ {look('mark', cast)} geometry Box {{ size 0.014 {f(w + 0.0006)} 0.0012 }} }} ] }}")
    return out


def motor_shapes(r_bell, motor_h, cast=None):
    """Motor bell plus an accent cap, centred on the bell (Cylinder axis = z)."""
    return (f'Shape {{ {look("motor", cast)} geometry Cylinder {{ radius {f(r_bell)} height {f(motor_h)} subdivision 32 }} }} '
            f'Pose {{ translation 0 0 {f(motor_h / 2 + 0.00075)} children [ Shape {{ {look("accent", cast)} '
            f'geometry Cylinder {{ radius {f(0.9 * r_bell)} height 0.0015 subdivision 32 }} }} ] }}')


def proto():
    motors = S["conventions"]["motors"]
    props = {p["motor"]: p for p in WB["propellers"]}
    zr, zb = G["z_levels_rel_hub_m"], G["z_levels_body_m"]
    hoop_mass = MP["webots_hoop_rotating_part"]
    r_hoop = G["hoop"]["outer_radius_m"]
    tread_w = 2 * max(abs(w) for _, w in G["hoop"]["profile_tread_m"])
    r_bell, motor_h = INP["motor_bell_diameter"] / 2, INP["motor_height"]
    cr = G["cradle"]
    gam = math.radians(cr["station_angle_deg"])
    leg_x = cr["support_roller_radius_from_hub_m"] * math.sin(gam)
    web_y0 = G["hoop"]["rim_width_m"] / 2 + cr["web_gap_m"]
    leg_y, leg_z = cr["leg_section_m"]
    body = MP["webots_body"]
    cam = WB["camera"]
    rest = WB["rest_pose"]
    hx = C["for_spec"]

    L = []
    L.append("#VRML_SIM R2023b utf8")
    L.append("# license: Copyright 2026 the project authors")
    L.append("# tags: nonDeterministic")
    L.append(f"# Hybrid toroidal air-ground drone. GENERATED by webots/generate_webots.py from docs/specs.json "
             f"(spec v{S['meta']['spec_version']}, inputs {S['meta']['inputs_hash']}). Do not edit by hand.")
    L.append("# Body frame FLU (x forward, y left, z up); origin = centroid of the 4 rotor hub centres.")
    L.append("# Motors: M1 front-right CCW, M2 rear-right CW, M3 rear-left CCW, M4 front-left CW (devices m1..m4).")
    L.append("")
    L.append("PROTO HybridToroidalDrone [")
    L.append(f"  field SFVec3f    translation     {vec(rest['translation_m'])}")
    L.append(f"  field SFRotation rotation        {vec(rest['rotation_axis_angle'])}")
    L.append('  field SFString   name            "hybrid_drone"')
    L.append('  field SFString   controller      "hybrid_controller"')
    L.append("  field MFString   controllerArgs  []")
    L.append('  field SFString   customData      ""')
    L.append("  field SFBool     supervisor      TRUE")
    L.append("  field SFBool     synchronization TRUE")
    L.append(f"  field SFFloat    hoopDamping     {f(WB['hoop_joint']['dampingConstant'])}   # N*m*s/rad, passive hoop bearings")
    L.append("  field SFBool     castShadows     FALSE   # visual only; TRUE in the demo worlds")
    L.append("  field MFNode     extensionSlot   []")
    L.append("]")
    L.append("{")
    L.append("  Robot {")
    for k in ("translation", "rotation", "name", "controller", "controllerArgs", "customData", "supervisor", "synchronization"):
        L.append(f"    {k} IS {k}")
    L.append('    model "HybridToroidalDrone"')
    L.append('    contactMaterial "drone_body"')
    L.append("    children [")
    # ---- visuals: frame, cradles, motors, electronics (colourway LOOK; visual only)
    CS = "IS castShadows"
    L.append(f'      Shape {{ {look("frame", CS)} geometry Mesh {{ url [ "{MESH}central_frame.stl" ] }} }}')
    bs = G["battery_size_m"]
    L += ["      " + x for x in electronics_shapes(CS)]
    for m in motors:
        hub = [m["x_m"], m["y_m"], m["z_m"]]
        rot = "0 0 1 0" if m["y_m"] > 0 else "0 0 1 3.14159265"
        L.append(f'      Pose {{ translation {vec(hub)} rotation {rot} children [ Shape {{ {look("cradle", CS)} '
                 f'geometry Mesh {{ url [ "{MESH}rotor_cradle.stl" ] }} }} ] }}')
        mc = [m["x_m"], m["y_m"], m["z_m"] + (zr["arm_top"] + zr["bell_top"]) / 2]
        L.append(f'      Pose {{ translation {vec(mc)} children [ {motor_shapes(r_bell, motor_h, CS)} ] }}')
    # ---- sensors at the CG
    cg = WB["sensors_translation_m"]
    L.append(f'      InertialUnit {{ translation {vec(cg)} name "imu" }}')
    L.append(f'      Gyro {{ translation {vec(cg)} name "gyro" }}')
    L.append(f'      GPS {{ translation {vec(cg)} name "gps" }}')
    L.append(f'      Accelerometer {{ translation {vec(cg)} name "accelerometer" }}')
    L.append(f'      Camera {{ translation {vec(cam["translation_m"])} rotation {vec(cam["rotation_axis_angle"])} name "{cam["name"]}" '
             f'fieldOfView {f(cam["fieldOfView_rad"])} width {cam["width"]} height {cam["height"]} near 0.01 }}')
    # ---- passive hoops
    for m in motors:
        n = m["motor"]
        hub = [m["x_m"], m["y_m"], m["z_m"]]
        L.append("      HingeJoint {")
        L.append(f"        jointParameters HingeJointParameters {{ axis 0 1 0 anchor {vec(hub)} dampingConstant IS hoopDamping }}")
        L.append(f'        device [ PositionSensor {{ name "hoop_{n.lower()}" }} ]')
        L.append(f"        endPoint DEF HOOP_{n} Solid {{")
        L.append(f"          translation {vec(hub)}")
        L.append(f'          name "hoop_{n}"')
        L.append('          contactMaterial "tpu_tread"')
        marks = tread_marks(CS)  # visual-only white tread marks (no physics) so hoop rotation is visible on camera
        L.append(f'          children [ Shape {{ {look("rim", CS)} geometry Mesh {{ url [ "{MESH}rolling_hoop_rim_cf.stl" ] }} }} '
                 f'Shape {{ {look("tread", CS)} geometry Mesh {{ url [ "{MESH}rolling_hoop_tread_tpu.stl" ] }} }} '
                 + " ".join(marks) + " ]")
        L.append(f"          boundingObject Pose {{ rotation 1 0 0 1.5707963 children [ Cylinder {{ radius {f(r_hoop)} height {f(tread_w)} subdivision 48 }} ] }}")
        L.append(f"          physics {physics(hoop_mass['mass_kg'], hoop_mass['centerOfMass_m'], hoop_mass['inertiaMatrix'])}")
        L.append("        }")
        L.append("      }")
    # ---- propellers
    for m in motors:
        n = m["motor"]
        p = props[n]
        hub = p["translation_m"]
        d = p["device"]
        key = "prop_ccw" if p["spin_sign"] > 0 else "prop_cw"
        mesh = "toroidal_prop_ccw.stl" if p["spin_sign"] > 0 else "toroidal_prop_cw.stl"
        hp = physics(hx[key]["mass_kg"], hx[key]["com_m"], inertia6(hx[key]["inertia_kg_m2"]))
        L.append(f"      Propeller {{  # {n} {p['position_label']} {p['spin']}")
        L.append(f"        shaftAxis {vec(p['shaftAxis'])}")
        L.append(f"        centerOfThrust {vec(p['centerOfThrust'])}")
        L.append(f"        thrustConstants {vec(p['thrustConstants'])}")
        L.append(f"        torqueConstants {vec(p['torqueConstants'])}")
        L.append("        fastHelixThreshold 75.4")
        L.append(f'        device RotationalMotor {{ name "{d["name"]}" maxVelocity {f(d["maxVelocity"])} maxTorque {f(d["maxTorque"])} '
                 f'acceleration {f(d["acceleration"])} sound "" }}')
        L.append(f"        fastHelix Solid {{ translation {vec(hub)} name \"fast_helix_{n}\" children [ Shape {{ castShadows FALSE appearance "
                 f"{appearance((0.8, 0.8, 0.82), 0.5, 0, 0.84)} geometry Cylinder {{ radius {f(G['prop']['radius_m'])} height 0.002 subdivision 32 }} }} ] "
                 f"physics {hp} }}")
        L.append(f"        slowHelix Solid {{ translation {vec(hub)} name \"slow_helix_{n}\" children [ Shape {{ {look('prop', CS)} "
                 f"geometry Mesh {{ url [ \"{MESH}{mesh}\" ] }} }} ] physics {hp} }}")
        L.append("      }")
    L.append("      Group { children IS extensionSlot }")
    L.append("    ]")
    # ---- collision: light primitives
    bo = []
    cp = G["center_plate_m"]
    z0, z1 = zb["centre_plate_bottom"], zb["top_plate_centre"] + G["top_plate_m"][2] / 2
    bo.append(f"Pose {{ translation 0 0 {f((z0 + z1) / 2)} children [ Box {{ size {f(cp[0])} {f(cp[1])} {f(z1 - z0)} }} ] }}")
    bo.append(f"Pose {{ translation 0 0 {f(zb['battery_centre'])} children [ Box {{ size {vec(bs)} }} ] }}")
    aw, at = G["arm_section_m"]
    for n, a in G["arms"].items():
        aa = axis_angle(a["inclined_R"])
        bo.append(f"Pose {{ translation {vec(a['inclined_centre_m'])} rotation {vec(aa)} children [ Box {{ size {f(a['inclined_length_m'])} {f(aw)} {f(at)} }} ] }}")
        bo.append(f"Pose {{ translation {vec(a['pad_centre_m'])} children [ Box {{ size {vec(a['pad_size_m'])} }} ] }}")
    for m in motors:
        side = 1 if m["y_m"] > 0 else -1
        cz = zr["arm_bottom"] - leg_z / 2
        c = [m["x_m"], m["y_m"] + side * (web_y0 + leg_y / 2), m["z_m"] + cz]
        bo.append(f"Pose {{ translation {vec(c)} children [ Box {{ size {f(2 * leg_x)} {f(leg_y)} {f(leg_z)} }} ] }}")
    L.append("    boundingObject Group {")
    L.append("      children [")
    for b in bo:
        L.append("        " + b)
    L.append("      ]")
    L.append("    }")
    L.append(f"    physics {physics(body['mass_kg'], body['centerOfMass_m'], body['inertiaMatrix'])}")
    L.append("  }")
    L.append("}")
    return "\n".join(L) + "\n"


def world(demo=False):
    A, ct = WB["arena"], WB["contact"]
    tr, bd = ct["tread_on_asphalt"], ct["body_on_ground"]
    length, width = A["track_length_m"], A["track_width_m"]
    x0 = A["start_x_m"] - 2.5
    xc = x0 + length / 2
    snd = 'bumpSound "" rollSound "" slideSound ""'

    def cprop(m1, m2, mu, rolling=None, bounce=0.05):
        rf = f" rollingFriction {vec(rolling)}" if rolling else ""
        return (f'    ContactProperties {{ material1 "{m1}" material2 "{m2}" coulombFriction [ {f(mu)} ]{rf} '
                f'bounce {f(bounce)} bounceVelocity 0.01 softCFM {f(tr["softCFM"])} {snd} }}')

    grass_rf = [x * 4 for x in tr["rollingFriction"]]  # Crr 0.08 on grass
    rest = WB["rest_pose"]
    L = ["#VRML_SIM R2023b utf8", "", 'EXTERNPROTO "../protos/HybridToroidalDrone.proto"']
    if demo:  # presentation dressing from the Webots asset library (downloaded once from GitHub, then cached)
        L += [f'EXTERNPROTO "{R2025}{u}"' for u in ("objects/backgrounds/protos/TexturedBackground.proto",
                                                   "objects/backgrounds/protos/TexturedBackgroundLight.proto",
                                                   "appearances/protos/Asphalt.proto", "appearances/protos/Grass.proto")]
    L.append("")
    L.append("WorldInfo {")
    L.append(f'  info [ "Hybrid toroidal drone test arena. GENERATED by webots/generate_webots.py from docs/specs.json '
             f'(spec v{S["meta"]["spec_version"]}). Do not edit by hand." ]')
    L.append('  title "Hybrid toroidal drone - test arena"')
    L.append(f"  basicTimeStep {WB['basicTimeStep_ms']}")
    L.append(f"  gravity {f(WB['worldinfo']['gravity'])}")
    L.append('  coordinateSystem "ENU"')
    L.append("  physicsDisableTime 1000")
    L.append("  contactProperties [")
    L.append(cprop("asphalt", "tpu_tread", tr["coulombFriction"][0], tr["rollingFriction"], tr["bounce"]))
    L.append(cprop("asphalt", "drone_body", bd["coulombFriction"][0], None, bd["bounce"]))
    L.append(cprop("concrete", "tpu_tread", tr["coulombFriction"][0], tr["rollingFriction"], tr["bounce"]))
    L.append(cprop("concrete", "drone_body", bd["coulombFriction"][0], None, bd["bounce"]))
    L.append(cprop("grass", "tpu_tread", tr["coulombFriction"][0], grass_rf, tr["bounce"]))
    L.append(cprop("grass", "drone_body", bd["coulombFriction"][0], None, bd["bounce"]))
    L.append("  ]")
    L.append("}")
    # chase camera: behind-left, looking at the drone, follows it
    pos = np.array([-1.5, -1.1, 0.75])
    look = np.array([0.4, 0.0, 0.08]) - pos
    yaw = math.atan2(look[1], look[0])
    pitch = math.atan2(-look[2], math.hypot(look[0], look[1]))
    Rv = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]) @ \
        np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    if demo:  # the demo script moves the camera itself
        L.append(f'Viewpoint {{ orientation {vec(axis_angle(Rv))} position {vec(pos)} fieldOfView 0.85 }}')
    else:
        L.append(f'Viewpoint {{ orientation {vec(axis_angle(Rv))} position {vec(pos)} follow "hybrid_drone" followType "Tracking Shot" }}')
    if demo:
        L.append(f'TexturedBackground {{ texture "{DEMO_SKY}" }}')
        L.append(f'TexturedBackgroundLight {{ texture "{DEMO_SKY}" castShadows TRUE }}')
        grass_app = f"Grass {{ type \"maintained\" colorOverride 0.78 0.84 0.72 textureTransform TextureTransform {{ scale {f((length + 60) / 3)} {f(40 / 3)} }} }}"
        track_app = f"Asphalt {{ textureTransform TextureTransform {{ scale {f(length / 2)} {f(width / 2)} }} }}"
    else:
        L.append("Background { skyColor [ 0.62 0.76 0.92 ] luminosity 1.2 }")
        L.append("DirectionalLight { direction -0.4 0.3 -1 intensity 2.4 castShadows FALSE }")
        grass_app, track_app = appearance((0.36, 0.52, 0.29), 1.0), appearance((0.17, 0.17, 0.18), 0.95)
    L.append(f'Solid {{ translation {f(xc)} 0 {f(-0.02)} name "grass" contactMaterial "grass" locked TRUE '
             f'children [ Shape {{ castShadows FALSE appearance {grass_app} geometry Plane {{ size {f(length + 60)} 40 }} }} ] '
             f'boundingObject Plane {{ size {f(length + 60)} 40 }} }}')
    L.append(f'Solid {{ translation {f(xc)} 0 -0.01 name "track" contactMaterial "asphalt" locked TRUE '
             f'children [ Shape {{ castShadows FALSE appearance {track_app} geometry Box {{ size {f(length)} {f(width)} 0.02 }} }} ] '
             f'boundingObject Box {{ size {f(length)} {f(width)} 0.02 }} }}')
    marks = []
    x = A["start_x_m"]
    while not demo and x <= x0 + length - 0.5 + 1e-9:
        major = abs((x - A["start_x_m"]) % 10) < 1e-9
        col, w = ((1.0, 0.85, 0.1), 0.08) if major else ((0.95, 0.95, 0.95), 0.04)
        marks.append(f"Pose {{ translation {f(x)} 0 0.0006 children [ Shape {{ castShadows FALSE appearance {appearance(col, 0.8)} "
                     f"geometry Box {{ size {f(w)} {f(width - 0.1)} 0.001 }} }} ] }}")
        x += A["marker_spacing_m"]
    if demo:  # road look: dashed centre line (1 m dash, 1 m gap) instead of the distance markers
        xd = x0 + 0.5
        while xd <= x0 + length - 0.5 + 1e-9:
            marks.append(f"Pose {{ translation {f(xd)} 0 0.0006 children [ Shape {{ castShadows FALSE appearance "
                         f"{appearance((0.95, 0.95, 0.95), 0.8)} geometry Box {{ size 1 0.05 0.001 }} }} ] }}")
            xd += 2.0
    for sy in (-1, 1):
        marks.append(f"Pose {{ translation {f(xc)} {f(sy * (width / 2 - 0.04))} 0.0006 children [ Shape {{ castShadows FALSE appearance "
                     f"{appearance((0.95, 0.95, 0.95), 0.8)} geometry Box {{ size {f(length)} 0.03 0.001 }} }} ] }}")
    L.append("Pose {")
    L.append(f"  # distance markers every {A['marker_spacing_m']} m from x = {A['start_x_m']} (yellow every 10 m) and edge lines; visual only")
    L.append("  children [")
    L += ["    " + mm for mm in marks]
    L.append("  ]")
    L.append("}")
    bx = A["barrier_size_m"]
    L.append(f'Solid {{ translation {f(A["barrier_x_m"])} 0 {f(bx[2] / 2)} name "barrier" contactMaterial "concrete" locked TRUE '
             f'children [ Shape {{ castShadows FALSE appearance {appearance((0.85, 0.35, 0.1), 0.8)} geometry Box {{ size {vec(bx)} }} }} ] '
             f'boundingObject Box {{ size {vec(bx)} }} }}')
    extra = f" hoopDamping {f(INP['hoop_bearing_damping_realistic'])} castShadows TRUE" if demo else ""
    L.append(f"HybridToroidalDrone {{ translation {f(A['start_x_m'])} 0 {f(rest['translation_m'][2])} "
             f"rotation {vec(rest['rotation_axis_angle'])}{extra} }}")
    if demo:
        i = next(k for k, ln in enumerate(L) if ln.startswith("  info ["))
        L[i] = L[i].replace("test arena.", "DEMO arena (scripted camera, realistic hoop bearing damping, asset-library dressing).")
    return "\n".join(L) + "\n"


def studio():
    """Dark product stage: every part as its own movable Pose (DEF P_*), placed at its assembly position.
    A supervisor 'director' robot (analysis/demo_studio.py) animates the turntable, exploded view and camera."""
    motors = S["conventions"]["motors"]
    zr, zb = G["z_levels_rel_hub_m"], G["z_levels_body_m"]
    cr = G["cradle"]
    gam = math.radians(cr["station_angle_deg"])
    r_bell, motor_h = INP["motor_bell_diameter"] / 2, INP["motor_height"]
    roll = cr["roller"]
    L = ["#VRML_SIM R2023b utf8", "", f'EXTERNPROTO "{R2025}objects/backgrounds/protos/TexturedBackground.proto"', ""]
    L.append("WorldInfo {")
    L.append('  info [ "Product studio for the demo video. GENERATED by webots/generate_webots.py from docs/specs.json. '
             'Parts are visual only (no physics)." ]')
    L.append('  title "Hybrid toroidal drone - studio"')
    L.append("  basicTimeStep 8")
    L.append('  coordinateSystem "ENU"')
    L.append("}")
    L.append("Viewpoint { orientation -0.12 0.12 0.985 1.6 position 0.2 -1.3 0.55 fieldOfView 0.65 }")
    # black backdrop, but HDR image-based lighting so metal and carbon pick up reflections
    L.append('TexturedBackground { texture "empty_office" skybox FALSE skyColor [ 0 0 0 ] luminosity 0.5 }')
    L.append('Fog { color 0 0 0 fogType "EXPONENTIAL2" visibilityRange 5 }')
    # spot pools only (no directional light), so the floor falls off to black away from the drone
    tgt = np.array([0.0, 0.0, 0.26])

    def spot(loc, rgb, at_drone, beam, cut, shadows):
        d = tgt - np.asarray(loc, float)
        return (f"SpotLight {{ location {vec(loc)} direction {vec(d / np.linalg.norm(d))} color {vec(rgb)} attenuation 0 0 1 "
                f"intensity {f(at_drone * float(d @ d))} beamWidth {f(beam)} cutOffAngle {f(cut)} castShadows {shadows} }}")
    L.append(spot([0.9, -1.3, 1.5], (1, 0.95, 0.88), 2.2, 0.3, 0.55, "TRUE"))     # warm key, front-left high
    L.append(spot([-0.3, 1.5, 0.9], (0.75, 0.85, 1), 2.6, 0.3, 0.5, "FALSE"))     # cool rim from behind
    L.append(spot([0, 0, 2.2], (1, 1, 1), 1.6, 0.22, 0.4, "FALSE"))               # top pool on the pedestal
    L.append(spot([-1.2, -0.6, 0.5], (0.9, 0.92, 1), 0.5, 0.35, 0.6, "FALSE"))    # soft fill
    L.append(f"Solid {{ name \"stage floor\" children [ Shape {{ castShadows FALSE appearance "
             f"PBRAppearance {{ baseColor 0.012 0.012 0.014 roughness 0.85 metalness 0 IBLStrength 0.05 }} "
             f"geometry Plane {{ size 30 30 }} }} ] }}")
    L.append(f"Pose {{ translation 0 0 0.004 children [ Shape {{ castShadows FALSE appearance {appearance((0.035, 0.035, 0.04), 0.22, 0.6)} "
             f"geometry Cylinder {{ radius 0.42 height 0.008 subdivision 128 }} }} "
             f"Shape {{ castShadows FALSE appearance {appearance((0.96, 0.42, 0.08), 0.4, 0.0, 0.0, ((1, 0.45, 0.1), 3))} "
             f"geometry Cylinder {{ radius 0.426 height 0.0045 subdivision 128 }} }} ] }}")
    parts = []

    def part(defn, pos, shapes, rot="0 0 1 0"):
        parts.append(f"DEF P_{defn} Pose {{ translation {vec(pos)} rotation {rot} children [ {shapes} ] }}")

    def mesh(key, stl):
        return f'Shape {{ {look(key)} geometry Mesh {{ url [ "{MESH}{stl}" ] }} }}'

    batt, stack, cam = electronics_shapes()
    part("FRAME", [0, 0, 0], mesh("frame", "central_frame.stl"))
    part("BATT", [0, 0, 0], batt)  # electronics shapes carry their own body-frame offsets
    part("STACK", [0, 0, 0], stack)
    part("CAM", [0, 0, 0], cam)
    for m in motors:
        n = m["motor"]
        hub = [m["x_m"], m["y_m"], m["z_m"]]
        part(f"PROP_{n}", hub, mesh("prop", "toroidal_prop_ccw.stl" if m["spin_sign"] > 0 else "toroidal_prop_cw.stl"))
        part(f"MOTOR_{n}", [hub[0], hub[1], hub[2] + (zr["arm_top"] + zr["bell_top"]) / 2], motor_shapes(r_bell, motor_h))
        part(f"CRADLE_{n}", hub, mesh("cradle", "rotor_cradle.stl"), "0 0 1 0" if m["y_m"] > 0 else "0 0 1 3.14159265")
        part(f"RIM_{n}", hub, mesh("rim", "rolling_hoop_rim_cf.stl"))
        part(f"TREAD_{n}", hub, mesh("tread", "rolling_hoop_tread_tpu.stl") + " " + " ".join(tread_marks()))
        rl = []
        for sx in (-1, 1):
            for rho in (cr["support_roller_radius_from_hub_m"], cr["keeper_roller_radius_from_hub_m"]):
                rl.append(f"Pose {{ translation {f(sx * rho * math.sin(gam))} 0 {f(-rho * math.cos(gam))} rotation 1 0 0 1.5707963 "
                          f"children [ Shape {{ {look('roller')} geometry Cylinder {{ radius {f(roll['radius_m'])} height {f(roll['width_m'])} subdivision 16 }} }} ] }}")
        part(f"ROLL_{n}", hub, " ".join(rl))
    L.append(f"DEF ASSEMBLY Pose {{ translation 0 0 0.26 children [")
    L += ["  " + x for x in parts]
    L.append("] }")
    L.append('Robot { name "director" controller "hybrid_controller" supervisor TRUE }')
    return "\n".join(L) + "\n"


def main():
    (WEB / "protos").mkdir(exist_ok=True)
    (WEB / "worlds").mkdir(exist_ok=True)
    (WEB / "protos" / "HybridToroidalDrone.proto").write_text(proto())
    (WEB / "worlds" / "test_arena.wbt").write_text(world())
    (WEB / "worlds" / "demo_showcase.wbt").write_text(world(demo=True))
    (WEB / "worlds" / "demo_studio.wbt").write_text(studio())
    print("wrote webots/protos/HybridToroidalDrone.proto, webots/worlds/test_arena.wbt, demo_showcase.wbt, demo_studio.wbt "
          f"(spec v{S['meta']['spec_version']}, inputs {S['meta']['inputs_hash']})")


if __name__ == "__main__":
    main()
