#!/usr/bin/env python3
"""Step 2: parametric CAD for the hybrid toroidal drone.

Reads docs/specs.json (single source of truth) and writes, in cad/:
  rolling_hoop.stl          spokeless CF channel rim + crowned TPU tread (2 closed shells)
  rotor_cradle.stl          non-rotating roller-guide mount under each motor (left-hand; rotate 180 deg about z for right rotors)
  toroidal_prop_ccw.stl     3-loop toroidal prop, counter-clockwise from above (M1, M3)
  toroidal_prop_cw.stl      mirror image, clockwise (M2, M4)
  central_frame.stl         CF X-frame with the +/-stagger built into the arm drops
  cad_properties.json       volumes, bounding boxes, mass properties, clearances, interference results
  assembly_preview.png      multi-view assembly in the 8 deg ground stance

All solids are built with manifold3d (guaranteed manifold booleans) in millimetres,
checked with trimesh, and exported in METRES (PROJECT_STATE section 4).
Part frames: hoop/cradle/prop origin = rotor hub centre; frame origin = body origin.

Run: python3 cad/generate_parts.py   (then python3 docs/derive_specs.py to pull results into specs.md)
"""
from __future__ import annotations

import itertools
import json
import math
import sys
from datetime import date
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold, Mesh, OpType

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "cad"
S = json.loads((ROOT / "docs" / "specs.json").read_text())
G, MB, MP, PR = S["geometry"], S["mass_budget"], S["mass_properties"], S["propulsion"]
INP = {k: d["value"] for k, d in S["inputs"].items()}
MM = 1000.0  # specs are SI; geometry is built in mm


def mm(x):
    return float(x) * MM


# ----------------------------------------------------------------------------- manifold helpers
def cyl(r, h, axis="z", center=(0, 0, 0), q=64):
    m = Manifold.cylinder(h, r, -1.0, q, True)
    if axis == "y":
        m = m.rotate((90, 0, 0))
    elif axis == "x":
        m = m.rotate((0, 90, 0))
    return m.translate(tuple(center))


def box(size, center=(0, 0, 0)):
    return Manifold.cube(tuple(size), True).translate(tuple(center))


def placed(m, R, t):
    M = np.zeros((3, 4))
    M[:, :3], M[:, 3] = np.asarray(R), np.asarray(t)
    return m.transform(M.tolist())


def union(ms):
    return Manifold.batch_boolean(list(ms), OpType.Add)


def to_trimesh(m):
    msh = m.to_mesh64() if hasattr(m, "to_mesh64") else m.to_mesh()
    return trimesh.Trimesh(np.asarray(msh.vert_properties)[:, :3], np.asarray(msh.tri_verts), process=False)


def from_arrays(verts, faces):
    t = trimesh.Trimesh(verts, faces, process=False)
    if t.volume < 0:
        t.invert()
    return Manifold(Mesh(vert_properties=np.ascontiguousarray(t.vertices, np.float32),
                         tri_verts=np.ascontiguousarray(t.faces, np.uint32)))


def revolve_y(poly_mm, q):
    """Revolve (rho, w) polygon about the body-y axis: revolve() spins about z, then z -> y."""
    return Manifold.revolve(CrossSection([[tuple(p) for p in poly_mm]]), q).rotate((-90, 0, 0))


# ----------------------------------------------------------------------------- 1. rolling hoop
def build_hoop(q=180, simplify_crown=False):  # 180 segments: <21,845 triangles (Webots shadow limit), chord error 0.011 mm
    rim = [[mm(r), mm(w)] for r, w in G["hoop"]["profile_rim_m"]]
    tread = [[mm(r), mm(w)] for r, w in G["hoop"]["profile_tread_m"]]
    if simplify_crown:
        tread = tread[:3] + tread[3:-1][::4] + tread[-1:]
    return revolve_y(rim, q), revolve_y(tread, q)


# ----------------------------------------------------------------------------- 2. toroidal prop
def build_prop_ccw(n_leg=80, n_arc=30, m_sec=12, fine=True):  # sized for Webots (<100k vertices)
    P = G["prop"]
    rp, W, t, H = mm(P["radius_m"]), mm(P["loop_width_m"]), mm(P["thickness_m"]), mm(P["loop_leg_stagger_m"])
    r_hub, pitch = mm(P["hub_r_out_m"]), mm(P["pitch_m"])
    c_root, c_main, r_taper = mm(P["chord_root_m"]), mm(P["chord_main_m"]), mm(P["chord_taper_radius_m"])
    sweep = math.radians(P["sweep_deg"])
    u1 = 1.0
    u_exit = math.sqrt(max(r_hub**2 - (W / 2) ** 2, 0.0))

    def loop(u2, phi_b):
        # stadium centreline in blade-local (u along blade axis, v along rotation direction)
        pts = []
        for s in np.linspace(0, 1, n_leg, endpoint=False):  # leading leg, outward
            pts.append((u1 + s * (u2 - u1), W / 2))
        for a in np.linspace(math.pi / 2, -math.pi / 2, n_arc, endpoint=False):  # tip arc
            pts.append((u2 + W / 2 * math.cos(a), W / 2 * math.sin(a)))
        for s in np.linspace(0, 1, n_leg, endpoint=False):  # trailing leg, inward
            pts.append((u2 - s * (u2 - u1), -W / 2))
        for a in np.linspace(-math.pi / 2, -3 * math.pi / 2, n_arc, endpoint=False):  # root arc (inside the hub)
            pts.append((u1 + W / 2 * math.cos(a), W / 2 * math.sin(a)))
        pts = np.array(pts)
        u_end = u2 + W / 2
        f = np.clip((pts[:, 0] - u_exit) / (u_end - u_exit), 0, 1) ** 2
        ang = phi_b - sweep * f  # sweep back against the rotation
        z = (H / 2) * pts[:, 1] / (W / 2)  # leading leg higher
        C = np.c_[pts[:, 0] * np.cos(ang) - pts[:, 1] * np.sin(ang), pts[:, 0] * np.sin(ang) + pts[:, 1] * np.cos(ang), z]
        T = np.roll(C, -1, 0) - np.roll(C, 1, 0)
        T /= np.linalg.norm(T, axis=1)[:, None]
        r = np.maximum(np.hypot(C[:, 0], C[:, 1]), 1.0)
        phi = np.arctan2(C[:, 1], C[:, 0])
        e_phi = np.c_[-np.sin(phi), np.cos(phi), np.zeros(len(C))]
        beta = np.arctan(pitch / (2 * math.pi * r))
        chord = np.clip(c_root + (c_main - c_root) * (r - r_hub) / (r_taper - r_hub), c_root, c_main)
        d = np.cos(beta)[:, None] * e_phi + np.sin(beta)[:, None] * np.array([0, 0, 1.0])
        cdir = d - np.sum(d * T, axis=1)[:, None] * T
        cdir /= np.linalg.norm(cdir, axis=1)[:, None]
        ndir = np.cross(T, cdir)
        ndir /= np.linalg.norm(ndir, axis=1)[:, None]
        th = np.linspace(0, 2 * math.pi, m_sec, endpoint=False)
        V = (C[:, None, :] + (chord / 2)[:, None, None] * np.cos(th)[None, :, None] * cdir[:, None, :]
             + (t / 2) * np.sin(th)[None, :, None] * ndir[:, None, :]).reshape(-1, 3)
        N = len(C)
        F = []
        for i in range(N):
            j = (i + 1) % N
            for k in range(m_sec):
                k2 = (k + 1) % m_sec
                a, b, c, e = i * m_sec + k, i * m_sec + k2, j * m_sec + k, j * m_sec + k2
                F += [(a, c, b), (b, c, e)]
        return V, np.array(F)

    def assemble(u2):
        loops = [from_arrays(*loop(u2, b * 2 * math.pi / P["blades"])) for b in range(P["blades"])]
        hz = mm(P["hub_center_z_m"])
        hub = cyl(r_hub, mm(P["hub_height_m"]), center=(0, 0, hz), q=96 if fine else 32)
        bore = cyl(mm(P["hub_r_in_m"]), mm(P["hub_height_m"]) + 4, center=(0, 0, hz), q=48 if fine else 16)
        return union(loops + [hub]) - bore

    # the chord leans outward around the tip turn, so iterate the tip-centre position until the swept radius = spec radius
    u2 = rp - W / 2 - t / 2
    for _ in range(6):
        prop = assemble(u2)
        v = np.asarray(to_trimesh(prop).vertices)
        excess = np.hypot(v[:, 0], v[:, 1]).max() - rp
        if abs(excess) < 0.005:
            break
        u2 -= excess
    return prop


# ----------------------------------------------------------------------------- 3. rotor cradle (left-hand)
def build_cradle(q=48):
    C = G["cradle"]
    hp = G["hoop"]
    y_in = mm(hp["rim_width_m"]) / 2 + mm(C["web_gap_m"])
    tw = mm(C["web_thickness_m"])
    y_mid = y_in + tw / 2
    z_top = mm(C["plate_top_rel_hub_m"])
    tp = mm(C["plate_thickness_m"])
    ps = mm(C["plate_size_m"])
    hs = mm(C["motor_hole_spacing_m"]) / 2
    gam = math.radians(C["station_angle_deg"])
    rho_i, rho_o = mm(C["support_roller_radius_from_hub_m"]), mm(C["keeper_roller_radius_from_hub_m"])
    pin_r = mm(C["roller"]["bore_m"]) / 2
    web_r = mm(C["web_width_m"]) / 2
    leg_y, leg_z = (mm(x) for x in C["leg_section_m"])
    plate = box((ps, ps, tp), (0, 0, z_top - tp / 2))
    parts, holes = [plate], []
    for sx in (-1, 1):
        pi_ = np.array([sx * rho_i * math.sin(gam), y_mid, -rho_i * math.cos(gam)])
        po_ = np.array([sx * rho_o * math.sin(gam), y_mid, -rho_o * math.cos(gam)])
        web = Manifold.batch_hull([cyl(web_r, tw, "y", pi_, q), cyl(web_r, tw, "y", po_, q)])
        leg = Manifold.batch_hull([box((4.0, leg_y, leg_z), (sx * (ps / 2 - 2.0), y_mid, z_top - leg_z / 2)),  # flush with plate top
                                   box((leg_y, leg_y, leg_z), (pi_[0] - sx * 1.0, y_mid, min(pi_[2], z_top - leg_z / 2)))])  # never above the plate top
        parts += [web, leg]
        holes += [cyl(pin_r, tw + 2, "y", pi_, 24), cyl(pin_r, tw + 2, "y", po_, 24)]
    for hx, hy in itertools.product((-hs, hs), (-hs, hs)):
        holes.append(cyl(1.6, tp + 2, "z", (hx, hy, z_top - tp / 2), 24))
    holes.append(cyl(5.0, tp + 2, "z", (0, 0, z_top - tp / 2), 48))
    return union(parts) - union(holes)


def cradle_hardware(q=32):
    """Rollers (MR52ZZ) and M2 pins in the cradle (left-hand) frame: purchased parts, used for checks only."""
    C = G["cradle"]
    y_in = mm(G["hoop"]["rim_width_m"]) / 2 + mm(C["web_gap_m"])
    tw = mm(C["web_thickness_m"])
    gam = math.radians(C["station_angle_deg"])
    ro, w, rb = mm(C["roller"]["radius_m"]), mm(C["roller"]["width_m"]), mm(C["roller"]["bore_m"]) / 2
    out = []
    for sx in (-1, 1):
        for rho, lab in ((mm(C["support_roller_radius_from_hub_m"]), "support"), (mm(C["keeper_roller_radius_from_hub_m"]), "keeper")):
            c = (sx * rho * math.sin(gam), 0.0, -rho * math.cos(gam))
            out.append((f"{lab} roller {'front' if sx > 0 else 'rear'}", cyl(ro, w, "y", c, q) - cyl(rb, w + 1, "y", c, 16)))
            y0, y1 = -w / 2 - 0.35, y_in + tw
            out.append((f"{lab} pin {'front' if sx > 0 else 'rear'}", cyl(rb - 0.02, y1 - y0, "y", (c[0], (y0 + y1) / 2, c[2]), 16)))
    return out


# ----------------------------------------------------------------------------- 4. central frame (body frame)
def build_frame(q=32, standoffs=True):
    zb = G["z_levels_body_m"]
    cp, tp = [mm(x) for x in G["center_plate_m"]], [mm(x) for x in G["top_plate_m"]]
    cam = G["camera"]
    parts = [box(cp, (0, 0, mm(zb["centre_plate"]))), box(tp, (0, 0, mm(zb["top_plate_centre"])))]
    holes = [box((mm(cam["size_m"]) + 1.0, mm(cam["size_m"]) + 1.0, cp[2] + 2), (mm(cam["position_m"][0]), 0, mm(zb["centre_plate"])))]
    s = mm(G["stack_hole_spacing_m"]) / 2
    z0, z1 = mm(zb["centre_plate_top"]), mm(zb["top_plate_bottom"])
    for sx, sy in itertools.product((-s, s), (-s, s)):
        if standoffs:
            parts.append(cyl(mm(G["standoff_radius_m"]), z1 - z0, "z", (sx, sy, (z0 + z1) / 2), q))
        holes.append(cyl(1.6, mm(zb["top_plate_centre"]) - mm(zb["centre_plate"]) + 10, "z",
                         (sx, sy, (mm(zb["top_plate_centre"]) + mm(zb["centre_plate"])) / 2), 16))
    aw, at = (mm(x) for x in G["arm_section_m"])
    hs = mm(G["cradle"]["motor_hole_spacing_m"]) / 2
    for mot in S["conventions"]["motors"]:
        a = G["arms"][mot["motor"]]
        inc = box((mm(a["inclined_length_m"]), aw, at))
        parts.append(placed(inc, a["inclined_R"], [mm(x) for x in a["inclined_centre_m"]]))
        pc = [mm(x) for x in a["pad_centre_m"]]
        parts.append(box([mm(x) for x in a["pad_size_m"]], pc))
        for hx, hy in itertools.product((-hs, hs), (-hs, hs)):
            holes.append(cyl(1.6, at + 2, "z", (pc[0] + hx, pc[1] + hy, pc[2]), 16))
        holes.append(cyl(4.0, at + 2, "z", tuple(pc), 32))
        ps_ = mm(a["pad_size_m"][0])
        pad_bot, pad_top = pc[2] - at / 2, pc[2] + at / 2
        holes.append(box((ps_ + 1.0, ps_ + 1.0, 12.0), (pc[0], pc[1], pad_bot - 6.0)))  # cradle keep-out below the pad
        holes.append(cyl(mm(INP["motor_bell_diameter"]) / 2 + 0.5, 20.0, "z", (pc[0], pc[1], pad_top + 10.0), 48))  # motor keep-out
    return union(parts) - union(holes)


def electronics(q=32):
    zb = G["z_levels_body_m"]
    s = mm(G["stack_hole_spacing_m"]) / 2
    so = [cyl(mm(G["standoff_radius_m"]) + 0.1, 60, "z", (sx, sy, 0), 24) for sx, sy in itertools.product((-s, s), (-s, s))]
    esc = box([mm(x) for x in INP["esc_size"]], (0, 0, mm(zb["esc_centre"]))) - union(so)
    fc = box([mm(x) for x in INP["fc_size"]], (0, 0, mm(zb["fc_centre"]))) - union(so)
    bs = [mm(x) for x in G["battery_size_m"]]
    bat = box(bs, (0, 0, mm(zb["battery_centre"])))
    c = mm(G["camera"]["size_m"])
    cam = box((c, c, c), (mm(G["camera"]["position_m"][0]), 0, mm(G["camera"]["lens_z_m"]) + c / 2))
    return [("4-in-1 ESC", esc), ("flight controller", fc), ("battery", bat), ("downward camera", cam)]


def motor_body(q=64):
    zr = G["z_levels_rel_hub_m"]
    r = mm(INP["motor_bell_diameter"]) / 2
    z0, z1 = mm(zr["arm_top"]), mm(zr["bell_top"])
    return cyl(r, z1 - z0, "z", (0, 0, (z0 + z1) / 2), q)


# ----------------------------------------------------------------------------- mass properties
def mass_props(tm, spec_mass, density=None):
    vol_mm3 = tm.volume
    out = {"watertight": bool(tm.is_watertight), "winding_consistent": bool(tm.is_winding_consistent),
           "faces": int(len(tm.faces)), "volume_m3": vol_mm3 * 1e-9,
           "bbox_min_m": (tm.bounds[0] / MM).tolist(), "bbox_max_m": (tm.bounds[1] / MM).tolist(),
           "bbox_size_m": (tm.extents / MM).tolist(), "material_density": density,
           "material_mass_kg": vol_mm3 * 1e-9 * density if density else None, "spec_mass_kg": spec_mass}
    m_used = (vol_mm3 * 1e-9 * density) if density else spec_mass  # Step 3: CAD material mass is the spec mass
    tm2 = tm.copy()
    tm2.density = 1.0
    I_unit = np.asarray(tm2.moment_inertia)  # mm^5 about the mesh centroid, density 1
    I = I_unit / vol_mm3 * m_used * 1e-6  # -> kg*m^2 scaled to the spec mass
    out.update({"mass_used_kg": m_used, "com_m": (np.asarray(tm2.center_mass) / MM).tolist(),
                "inertia_kg_m2": I.tolist(), "principal_inertia_kg_m2": sorted(np.linalg.eigvalsh(I).tolist()),
                "spec_vs_material_mass_pct": ((vol_mm3 * 1e-9 * density / spec_mass - 1) * 100) if density and spec_mass else None})
    return out


def export_stl(tm, name):
    t = tm.copy()
    t.apply_scale(1.0 / MM)  # metres
    t.export(CAD / name)
    return name


# ----------------------------------------------------------------------------- assembly + checks
def main():
    hb = MB["hoop_each"]
    print("building parts ...")
    rim, tread = build_hoop()
    prop_ccw = build_prop_ccw()
    prop_cw = prop_ccw.mirror((0, 1, 0))
    cradle = build_cradle()
    frame = build_frame()
    t_rim, t_tread = to_trimesh(rim), to_trimesh(tread)
    t_hoop = to_trimesh(rim + tread)  # one fused watertight solid; material shells exported separately
    t_ccw, t_cw, t_cradle, t_frame = (to_trimesh(m) for m in (prop_ccw, prop_cw, cradle, frame))

    prop_mass = MB["prop_each"]["total_kg"]
    t_frame_cf = to_trimesh(build_frame(standoffs=False))
    props = {
        "rolling_hoop (rim + tread)": mass_props(t_hoop, hb["rim_kg"] + hb["tread_kg"]),
        "rolling_hoop: CF rim": mass_props(t_rim, hb["rim_kg"], INP["cf_density"]),
        "rolling_hoop: TPU tread": mass_props(t_tread, hb["tread_kg"], INP["tpu_density"]),
        "rotor_cradle": mass_props(t_cradle, hb["cradle_kg"], INP["cradle_density"]),
        "toroidal_prop_ccw": mass_props(t_ccw, prop_mass, INP["prop_density"]),
        "toroidal_prop_cw": mass_props(t_cw, prop_mass, INP["prop_density"]),
        "central_frame": mass_props(t_frame, MB["groups_kg"]["frame"] - INP["frame_hardware_mass"], INP["cf_density"]),
        "central_frame CF solid (no standoffs)": mass_props(t_frame_cf, None, INP["cf_density"]),
    }
    # fused hoop: inertia = sum of the two material shells, each scaled to its own spec mass
    hoop_I = np.array(props["rolling_hoop: CF rim"]["inertia_kg_m2"]) + np.array(props["rolling_hoop: TPU tread"]["inertia_kg_m2"])
    props["rolling_hoop (rim + tread)"].update({"inertia_kg_m2": hoop_I.tolist(),
                                                "principal_inertia_kg_m2": sorted(np.linalg.eigvalsh(hoop_I).tolist()),
                                                "note": "inertia = CF rim + TPU tread, each at its own spec mass"})
    props["central_frame"]["note"] = "includes the 4 standoffs at CF density (visual/collision solid); the spec uses the no-standoff CF solid"
    for_spec = {k: {"mass_kg": props[src]["mass_used_kg"], "com_m": props[src]["com_m"], "inertia_kg_m2": props[src]["inertia_kg_m2"]}
                for k, src in (("prop_ccw", "toroidal_prop_ccw"), ("prop_cw", "toroidal_prop_cw"), ("cradle", "rotor_cradle"),
                               ("frame_cf", "central_frame CF solid (no standoffs)"))}
    files = [export_stl(t_hoop, "rolling_hoop.stl"), export_stl(t_cradle, "rotor_cradle.stl"),
             export_stl(t_ccw, "toroidal_prop_ccw.stl"), export_stl(t_cw, "toroidal_prop_cw.stl"),
             export_stl(t_frame, "central_frame.stl"), export_stl(t_rim, "rolling_hoop_rim_cf.stl"),
             export_stl(t_tread, "rolling_hoop_tread_tpu.stl")]
    reloaded = {f: bool(trimesh.load(CAD / f).is_watertight) for f in files}

    # prop geometry checks
    v = np.asarray(t_ccw.vertices)
    r = np.hypot(v[:, 0], v[:, 1])
    bell_r = mm(INP["motor_bell_diameter"]) / 2
    bell_top = mm(G["z_levels_rel_hub_m"]["bell_top"])
    over_bell = (r > mm(G["prop"]["hub_r_out_m"]) + 0.3) & (r < bell_r + 0.5)  # loop material above the bell, hub excluded
    sel = (r > 30) & (r < 50)
    phi = np.arctan2(v[sel, 1], v[sel, 0])
    blade = np.round(phi / (2 * math.pi / 3)) % 3
    dphi = np.zeros(sel.sum())
    for b in range(3):
        k = blade == b
        ref = np.angle(np.mean(np.exp(1j * phi[k])))
        dphi[k] = np.angle(np.exp(1j * (phi[k] - ref)))
    corr_ccw = float(np.corrcoef(dphi * r[sel], v[sel, 2])[0, 1])
    vw = np.asarray(t_cw.vertices)
    sel_w = (np.hypot(vw[:, 0], vw[:, 1]) > 30) & (np.hypot(vw[:, 0], vw[:, 1]) < 50)
    phw = np.arctan2(vw[sel_w, 1], vw[sel_w, 0])
    bw = np.round(phw / (2 * math.pi / 3)) % 3
    dpw = np.zeros(sel_w.sum())
    for b in range(3):
        k = bw == b
        ref = np.angle(np.mean(np.exp(1j * phw[k])))
        dpw[k] = np.angle(np.exp(1j * (phw[k] - ref)))
    corr_cw = float(np.corrcoef(dpw, vw[sel_w, 2])[0, 1])
    prop_checks = {
        "max_radius_m": float(r.max() / MM), "spec_radius_m": G["prop"]["radius_m"],
        "z_range_m": [float(v[:, 2].min() / MM), float(v[:, 2].max() / MM)],
        "loops_min_z_over_bell_m": float(v[over_bell, 2].min() / MM), "bell_top_m": bell_top / MM,
        "loops_clear_bell_m": float((v[over_bell, 2].min() - bell_top) / MM),
        "pitch_sense_ccw_corr": corr_ccw, "pitch_sense_cw_corr": corr_cw,
        "pitch_sense_ok": corr_ccw > 0.3 and corr_cw < -0.3,
        "note": "corr(azimuth offset, z) > 0 means points further along +phi are higher: leading edge up for CCW rotation -> thrust +z",
    }

    # rotor-helix inertia for Webots spin-up (prop from CAD scaled to the spec mass + motor bell)
    j_prop_cad = props["toroidal_prop_ccw"]["inertia_kg_m2"][2][2]
    j_bell = INP["motor_bell_mass"] * (INP["motor_bell_diameter"] / 2) ** 2
    j_rotor = j_prop_cad + j_bell
    kt_m = PR["motor_model"]["kt_nm_per_a"]
    accel = (kt_m * INP["motor_i_peak"] - PR["kQ_Nm_per_rad_s2"] * PR["hover_omega_rad_s"] ** 2) / j_rotor
    helix = {"prop_inertia_about_spin_axis_kg_m2": j_prop_cad, "prop_inertia_tensor_kg_m2": props["toroidal_prop_ccw"]["inertia_kg_m2"],
             "bell_inertia_kg_m2": j_bell, "rotor_inertia_kg_m2": j_rotor,
             "analytic_rotor_inertia_kg_m2": PR["motor_model"]["rotor_inertia_kg_m2"],
             "implied_spinup_accel_rad_s2": accel, "spec_webots_acceleration_rad_s2": S["webots"]["propellers"][0]["device"]["acceleration"],
             "webots_note": "Webots spin-up = min(acceleration, maxTorque / 1 kg*m^2) when the helix has no Physics node; in a scratch "
                            "test a helix with a Physics node gave no thrust (R2025a), so the inertia is used through 'acceleration'."}

    # ---------------------------------------------------------------- assembly in the body frame
    hard = cradle_hardware()
    motor = motor_body()
    asm = [("central_frame", "frame", frame)]
    for nm, ms in electronics():
        asm.append((nm, "fuselage", ms))
    Rz180 = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]
    I3 = np.eye(3).tolist()
    for mot in S["conventions"]["motors"]:
        hub = [mm(mot["x_m"]), mm(mot["y_m"]), mm(mot["z_m"])]
        Rm = I3 if mot["y_m"] > 0 else Rz180
        n = mot["motor"]
        asm.append((f"{n} prop", f"prop:{n}", (prop_ccw if mot["spin_sign"] > 0 else prop_cw).translate(tuple(hub))))
        asm.append((f"{n} hoop rim", f"hoop:{n}", rim.translate(tuple(hub))))
        asm.append((f"{n} hoop tread", f"hoop:{n}", tread.translate(tuple(hub))))
        asm.append((f"{n} cradle", f"cradle:{n}", placed(cradle, Rm, hub)))
        asm.append((f"{n} motor", f"motor:{n}", motor.translate(tuple(hub))))
        for lab, ms in hard:
            asm.append((f"{n} {lab}", f"hw:{n}", placed(ms, Rm, hub)))

    # interference: intersection volume of every pair whose bounding boxes overlap
    def bb(m):
        b = m.bounding_box()
        return np.array(b[:3]), np.array(b[3:])

    boxes = [bb(m) for _, _, m in asm]
    interferences, touching, tested = [], [], 0
    for i, j in itertools.combinations(range(len(asm)), 2):
        (a0, a1), (b0, b1) = boxes[i], boxes[j]
        if np.any(a1 < b0 - 0.01) or np.any(b1 < a0 - 0.01):
            continue
        tested += 1
        vol = (asm[i][2] ^ asm[j][2]).volume()
        if vol > 1e-3:
            interferences.append({"a": asm[i][0], "b": asm[j][0], "volume_mm3": vol})
        elif asm[i][2].min_gap(asm[j][2], 0.05) < 0.01:
            touching.append(f"{asm[i][0]} / {asm[j][0]}")

    # rotor sweep envelopes (revolved z-range of each prop) vs everything else
    edges = np.r_[np.arange(0, r.max(), 0.5), r.max()]  # last edge = true tip radius (no radial margin)
    top, bot = [], []
    for r0, r1 in zip(edges[:-1], edges[1:]):
        k = (r >= r0) & (r <= r1 + 1e-9)
        if k.any():
            top.append((r1, v[k, 2].max() + 0.05))
            bot.append((r1, v[k, 2].min() - 0.05))
    env = [(0.0, bot[0][1])] + bot + top[::-1] + [(0.0, top[0][1])]
    sweep_ccw = Manifold.revolve(CrossSection([env]), 360)
    sweep_hits, clear = [], {}
    for mot in S["conventions"]["motors"]:
        n = mot["motor"]
        hub = (mm(mot["x_m"]), mm(mot["y_m"]), mm(mot["z_m"]))
        sw = sweep_ccw.translate(hub)
        for name, tag, ms in asm:
            if tag in (f"prop:{n}", f"motor:{n}"):
                continue
            if (sw ^ ms).volume() > 1e-3:
                sweep_hits.append({"rotor": n, "part": name, "volume_mm3": (sw ^ ms).volume()})
        get = {name: ms for name, _, ms in asm}
        clear[n] = {
            "sweep_to_own_rim_mm": sw.min_gap(get[f"{n} hoop rim"], 30),
            "sweep_to_own_tread_mm": sw.min_gap(get[f"{n} hoop tread"], 30),
            "sweep_to_own_cradle_mm": sw.min_gap(get[f"{n} cradle"], 40),
            "sweep_to_frame_mm": sw.min_gap(frame, 40),
            "prop_to_motor_bell_mm": get[f"{n} prop"].min_gap(get[f"{n} motor"], 10),
            "support_roller_to_rim_mm": min(get[f"{n} support roller {s}"].min_gap(get[f"{n} hoop rim"], 5) for s in ("front", "rear")),
            "keeper_roller_to_tread_mm": min(get[f"{n} keeper roller {s}"].min_gap(get[f"{n} hoop tread"], 5) for s in ("front", "rear")),
            "cradle_to_rim_mm": get[f"{n} cradle"].min_gap(get[f"{n} hoop rim"], 10),
            "cradle_to_tread_mm": get[f"{n} cradle"].min_gap(get[f"{n} hoop tread"], 10),
        }
    get = {name: ms for name, _, ms in asm}
    hoop_pair = {"M4 front-left / M3 rear-left": get["M4 hoop tread"].min_gap(get["M3 hoop tread"], 30),
                 "M1 front-right / M2 rear-right": get["M1 hoop tread"].min_gap(get["M2 hoop tread"], 30)}

    # stance: pitch 8 deg nose-down, origin at R_hoop
    th = math.radians(G["rest_pose"]["pitch_deg"])
    Ry = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])
    h0 = mm(G["rest_pose"]["origin_height_m"])
    world = {name: placed(ms, Ry, (0, 0, h0)) for name, _, ms in asm}
    zmin = {name: m.bounding_box()[2] for name, m in world.items()}
    hoop_floor = {n: min(zmin[f"{n} hoop tread"], zmin[f"{n} hoop rim"]) for n in ("M1", "M2", "M3", "M4")}
    fus = min(zmin[k] for k in zmin if k in ("central_frame", "4-in-1 ESC", "flight controller", "battery", "downward camera"))
    cradle_min = min(zmin[k] for k in zmin if k.endswith("cradle"))
    hw_min = min(zmin[k] for k in zmin if "roller" in k or "pin" in k)
    motor_min = min(zmin[k] for k in zmin if k.endswith("motor"))

    # camera cone from the meshes (body frame)
    cam = G["camera"]
    lens = np.array([mm(cam["position_m"][0]), 0.0, mm(cam["lens_z_m"])])
    worst, worst_what = 90.0, ""
    for name, tag, ms in asm:
        if tag in ("frame", "fuselage"):
            continue
        vv = np.asarray(to_trimesh(ms).vertices)
        vv = vv[vv[:, 2] < lens[2]]
        if len(vv):
            ang = np.degrees(np.arctan2(np.hypot(vv[:, 0] - lens[0], vv[:, 1] - lens[1]), lens[2] - vv[:, 2]))
            if ang.min() < worst:
                worst, worst_what = float(ang.min()), name

    out = {
        "date": str(date.today()), "generator": "cad/generate_parts.py", "units": "metres in STL; mm in *_mm fields",
        "spec_version": S["meta"]["spec_version"], "spec_inputs_hash": S["meta"].get("inputs_hash"),
        "files": files, "reloaded_stl_watertight": reloaded,
        "for_spec": for_spec,
        "part_frames": {
            "rolling_hoop.stl": "origin = hoop centre = rotor hub; hoop axis +y; free to spin about y (rim and tread fused)",
            "rolling_hoop_rim_cf.stl / rolling_hoop_tread_tpu.stl": "same frame, one material each (for two-material manufacturing)",
            "rotor_cradle.stl": "origin = rotor hub; webs on +y (outboard for left rotors M3, M4); right rotors M1, M2 use it rotated 180 deg about z",
            "toroidal_prop_ccw.stl": "origin = hub centre; spin axis +z; CCW seen from above (M1, M3)",
            "toroidal_prop_cw.stl": "mirror image (M2, M4)",
            "central_frame.stl": "body frame (origin = centroid of the 4 hub centres)",
        },
        "parts": props,
        "prop_checks": prop_checks,
        "helix": helix,
        "assembly": {"parts": len(asm), "pairs_tested": tested, "interferences": interferences, "touching_pairs": touching,
                     "rotor_sweep_hits": sweep_hits, "clearances_mm": clear, "coplanar_hoop_gaps_mm": hoop_pair},
        "stance": {"pitch_deg": G["rest_pose"]["pitch_deg"], "origin_height_mm": h0,
                   "hoop_lowest_point_mm": hoop_floor, "fuselage_lowest_mm": fus, "cradle_lowest_mm": cradle_min,
                   "rollers_pins_lowest_mm": hw_min, "motor_lowest_mm": motor_min},
        "camera_cone": {"lens_body_mm": lens.tolist(), "clear_half_angle_deg": worst, "first_obstruction": worst_what},
    }
    (CAD / "cad_properties.json").write_text(json.dumps(out, indent=2) + "\n")

    # ---------------------------------------------------------------- preview
    if "--no-preview" not in sys.argv:
        preview(world, Ry, h0, lens)

    print(json.dumps({k: {kk: (round(vv, 4) if isinstance(vv, float) else vv) for kk, vv in p.items()
                          if kk in ("watertight", "volume_m3", "material_mass_kg", "spec_mass_kg", "spec_vs_material_mass_pct")}
                      for k, p in props.items()}, indent=1))
    print("prop checks:", {k: (round(x, 5) if isinstance(x, float) else x) for k, x in prop_checks.items() if k != "note"})
    print("helix:", {k: helix[k] for k in ("rotor_inertia_kg_m2", "analytic_rotor_inertia_kg_m2", "implied_spinup_accel_rad_s2")})
    print(f"assembly: {len(asm)} parts, {tested} pairs tested, interferences {len(interferences)}, sweep hits {len(sweep_hits)}")
    for x in interferences + sweep_hits:
        print("  !!", x)
    print("clearances (mm):", json.dumps({k: {kk: round(vv, 3) for kk, vv in d.items()} for k, d in clear.items()}))
    print("coplanar hoop gaps (mm):", {k: round(x, 2) for k, x in hoop_pair.items()})
    print("stance:", json.dumps({k: (round(x, 3) if isinstance(x, float) else ({kk: round(vv, 4) for kk, vv in x.items()} if isinstance(x, dict) else x))
                                 for k, x in out["stance"].items()}))
    print("camera cone:", round(worst, 2), worst_what, "| STL reload watertight:", reloaded)


def preview(world, Ry, h0, lens_body):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    # coarse copies for drawing
    rim, tread = build_hoop(q=96, simplify_crown=True)
    p_ccw = build_prop_ccw(n_leg=40, n_arc=16, m_sec=8, fine=False)
    p_cw = p_ccw.mirror((0, 1, 0))
    cradle, frame = build_cradle(q=16), build_frame(q=12)
    motor = motor_body(q=24)
    elec = electronics()
    Rz180 = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]
    items = [(placed(frame, Ry, (0, 0, h0)), "#3a3a3a", 0.9)]
    for nm, ms in elec:
        col = {"battery": "#d62728", "downward camera": "#2ca02c"}.get(nm, "#1f3d7a")
        items.append((placed(ms, Ry, (0, 0, h0)), col, 0.9))
    circles = []
    for mot in S["conventions"]["motors"]:
        hub = np.array([mm(mot["x_m"]), mm(mot["y_m"]), mm(mot["z_m"])])
        Rm = np.eye(3) if mot["y_m"] > 0 else np.array(Rz180)
        T = lambda m, R=np.eye(3): placed(placed(m, R, hub), Ry, (0, 0, h0))  # noqa: E731
        items += [(T(rim), "#111111", 0.95), (T(tread), "#ff7f0e", 0.9),
                  (T(p_ccw if mot["spin_sign"] > 0 else p_cw), "#7f7f7f", 0.9),
                  (T(cradle, Rm), "#9467bd", 0.9), (T(motor), "#555555", 0.9)]
        th = np.linspace(0, 2 * np.pi, 120)
        for rad, col in ((mm(G["prop"]["radius_m"]), "tab:blue"), (mm(G["hoop"]["rim_inner_radius_m"]), "tab:cyan")):
            c = np.c_[hub[0] + rad * np.cos(th), hub[1] + rad * np.sin(th), np.full_like(th, hub[2])]
            circles.append(((Ry @ c.T).T + [0, 0, h0], col))
    lens = Ry @ lens_body + [0, 0, h0]
    axis = Ry @ np.array([0, 0, -1.0])
    half = math.radians(json.loads((CAD / "cad_properties.json").read_text())["camera_cone"]["clear_half_angle_deg"])
    u = np.cross(axis, [0, 1, 0]); u /= np.linalg.norm(u)
    w_ = np.cross(axis, u)
    cone = []
    for a in np.linspace(0, 2 * np.pi, 24, endpoint=False):
        d = math.cos(half) * axis + math.sin(half) * (math.cos(a) * u + math.sin(a) * w_)
        t_ = -lens[2] / d[2]
        cone.append(lens + t_ * d)
    cone = np.array(cone)

    views = [("Isometric", 22, -58), ("Side (left), 8° stance on Z = 0", 0, -90), ("Front", 0, 0), ("Top", 90, -90)]
    fig = plt.figure(figsize=(16, 13))
    for idx, (title, el, az) in enumerate(views):
        ax = fig.add_subplot(2, 2, idx + 1, projection="3d")
        gx, gy = np.meshgrid([-190, 190], [-190, 190])
        ax.plot_surface(gx, gy, np.zeros_like(gx), color="#cfe3c8", alpha=0.35)
        for m, col, alpha in items:
            t = to_trimesh(m)
            pc = Poly3DCollection(t.vertices[t.faces], facecolor=col, edgecolor="none", alpha=alpha)
            pc.set_sort_zpos(float(t.vertices[:, 2].mean()))
            ax.add_collection3d(pc)
        for c, col in circles:
            ax.plot(c[:, 0], c[:, 1], c[:, 2], color=col, lw=1, ls="--")
        for p_ in cone[::3]:
            ax.plot([lens[0], p_[0]], [lens[1], p_[1]], [lens[2], p_[2]], color="tab:green", lw=0.8)
        ax.plot(np.r_[cone[:, 0], cone[0, 0]], np.r_[cone[:, 1], cone[0, 1]], np.r_[cone[:, 2], cone[0, 2]], color="tab:green", lw=0.8)
        ax.set_xlim(-170, 170); ax.set_ylim(-170, 170); ax.set_zlim(0, 170)
        ax.set_box_aspect((340, 340, 170))
        ax.view_init(elev=el, azim=az)
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
        ax.set_title(title)
    fig.suptitle("Hybrid toroidal drone, Step 2 assembly: spokeless rims (black/orange), toroidal props (grey), rotor cradles (purple),\n"
                 "prop sweep circles (blue dashed), rim inner circles (cyan dashed), downward camera clear cone (green)", fontsize=11)
    fig.tight_layout()
    fig.savefig(CAD / "assembly_preview.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
