#!/usr/bin/env python3
"""Step 1: engineering baseline and physics derivations.

Hybrid air-ground drone: 5-inch quad, 3-blade closed-loop toroidal props,
4 passive free-spinning rolling hoops (Option A: thrust-driven rolling).

This script is the single source of truth for physical parameters. It writes
  docs/specs.json  (machine-readable, imported by CAD and Webots scripts)
  docs/specs.md    (human-readable, same numbers)

Every input below is an assumption with a stated source. Every other number is
computed from them. Re-run after changing an input:

  python3 docs/derive_specs.py      # derive + write specs
  python3 analysis/verify_step1.py  # independent checks + Webots tests
  python3 docs/derive_specs.py      # re-render specs.md with verification results

Conventions (PROJECT_STATE.md section 4): world ENU, body FLU (x fwd, y left,
z up), SI units, body origin = centre of the 4 rotor hubs in the prop plane.
"""
from __future__ import annotations

import json
import math
from datetime import date
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
VERIFICATION_FILE = ROOT / "analysis" / "step1_verification.json"
SPEC_VERSION = "1.0.0"


# ----------------------------------------------------------------------------
# Inputs. Each: (value, unit, source). "user" = given in the Step 1 brief.
# ----------------------------------------------------------------------------
INPUTS = {
    # environment
    "g": (9.81, "m/s^2", "Webots WorldInfo default; used in every test world"),
    "rho_air": (1.225, "kg/m^3", "ISA sea level, 15 C"),
    # propeller (toroidal, closed-loop, 3 blades)
    "prop_radius": (0.0635, "m", "user (2.5 in)"),
    "prop_blades": (3, "-", "user"),
    "prop_density": (1150.0, "kg/m^3", "PA12-CF printed, typical datasheet 1.10-1.20 g/cm^3"),
    "prop_hub_r_out": (0.009, "m", "assumed hub, M5 shaft"),
    "prop_hub_r_in": (0.0025, "m", "M5 shaft bore"),
    "prop_hub_height": (0.007, "m", "assumed hub height"),
    "prop_loop_chord": (0.010, "m", "assumed toroidal loop chord (to be replaced by CAD volume)"),
    "prop_loop_thickness": (0.0012, "m", "assumed mean loop thickness for printed PA12-CF"),
    "prop_loop_path_factor": (1.05, "-", "assumed curvature allowance on each loop leg"),
    "prop_loop_tip_arc": (0.012, "m", "assumed arc length joining the two legs at the tip"),
    # open-prop baseline (anchor) used to derive Ct, Cp
    "anchor_thrust_g": (1359.0, "g", "Skystars KOKO 2207 1950KV + Gemfan 51433-3, 100% throttle (6S); "
                                      "firstquadcopter.com review as summarised by web search, page itself not reachable from this environment"),
    "anchor_rpm": (31268.0, "rpm", "same source"),
    "anchor_prop_diameter": (0.12954, "m", "Gemfan 51433-3 = 5.1 in"),
    "open_prop_figure_of_merit": (0.60, "-", "typical static FM of 5-inch tri-blades (0.55-0.65); sets Cp"),
    "toroidal_thrust_penalty": (0.12, "-", "user: ~12% lower static thrust efficiency than open props; "
                                           "modelled as Ct x 0.88 at equal rpm with Cp unchanged"),
    # motor 2207 1950KV
    "motor_kv": (1950.0, "rpm/V", "user"),
    "motor_mass": (0.0335, "kg", "typical 2207 1950KV incl. leads, 31-35 g"),
    "motor_rm": (0.055, "ohm", "typical 2207 1950KV datasheets, 45-65 mOhm"),
    "motor_i0": (1.5, "A", "typical no-load current at 10 V"),
    "motor_i_peak": (40.0, "A", "typical 2207 peak current (10 s)"),
    "motor_bell_diameter": (0.0279, "m", "typical 2207 bell OD"),
    "motor_height": (0.0195, "m", "base to bell top, typical 2207"),
    "motor_bell_mass": (0.013, "kg", "rotating bell + magnets, typical"),
    "esc_efficiency": (0.95, "-", "BLHeli_32-class ESC"),
    "esc_voltage_factor": (0.97, "-", "max duty / FET drop"),
    # battery 4S 1500 mAh LiPo
    "batt_cells": (4, "-", "user"),
    "batt_capacity_ah": (1.5, "Ah", "user"),
    "batt_cell_nominal_v": (3.7, "V", "LiPo nominal"),
    "batt_mass": (0.185, "kg", "typical 4S 1500 mAh 100C, 175-195 g"),
    "batt_r_pack": (0.016, "ohm", "typical 4S 1500 100C pack (4 mOhm/cell)"),
    "batt_size": ((0.073, 0.035, 0.034), "m", "typical 4S 1500 L x W x H"),
    "batt_usable_fraction": (0.80, "-", "land at ~3.5 V/cell resting"),
    # electronics stack
    "fc_mass": (0.0075, "kg", "30.5 mm F7 flight controller"),
    "fc_size": ((0.036, 0.036, 0.005), "m", "30.5 mm board"),
    "esc_mass": (0.014, "kg", "30.5 mm 4-in-1 45 A ESC"),
    "esc_size": ((0.036, 0.036, 0.007), "m", "30.5 mm board"),
    "rx_mass": (0.0025, "kg", "ELRS nano receiver + antenna"),
    "camera_mass": (0.0045, "kg", "19 mm micro camera, downward (needed for the visibility requirement; not in the user's list)"),
    "camera_size": (0.019, "m", "19 mm cube"),
    "camera_lens_protrusion": (0.0025, "m", "lens below the bottom plate"),
    "wiring_mass": (0.014, "kg", "XT60, capacitor, leads, battery strap"),
    "avionics_power_w": (3.0, "W", "FC 1.0 + RX 0.3 + camera 1.0 + ESC idle 0.7"),
    # frame (carbon fibre, unibody bottom + top plate)
    "cf_density": (1550.0, "kg/m^3", "carbon-fibre/epoxy laminate"),
    "arm_width": (0.014, "m", "typical 5-inch arm"),
    "arm_thickness": (0.005, "m", "typical 5-inch arm"),
    "arm_r_inner": (0.020, "m", "arm starts inside centre plate"),
    "arm_overhang": (0.009, "m", "motor pad beyond motor axis"),
    "center_plate": ((0.095, 0.046, 0.005), "m", "unibody centre section"),
    "top_plate": ((0.095, 0.040, 0.002), "m", "top plate"),
    "standoff_height": (0.025, "m", "arm top to top-plate bottom"),
    "frame_hardware_mass": (0.012, "kg", "standoffs, screws, nuts"),
    "stack_gap": (0.004, "m", "grommet gap between boards"),
    # hoops (Option A: passive, free-spinning)
    "prop_tip_clearance_min": (0.008, "m", "user: hoop must clear prop tips by >= 8 mm"),
    "rim_radial_thickness": (0.0015, "m", "assumed thin CF rim"),
    "rim_width": (0.008, "m", "assumed rim width (along body y)"),
    "tread_thickness": (0.002, "m", "user: 2 mm TPU tread"),
    "tread_width": (0.006, "m", "assumed crowned tread, narrower than rim"),
    "tpu_density": (1210.0, "kg/m^3", "TPU 95A"),
    "hoop_fork_mass": (0.003, "kg", "printed PA12-CF fork from motor mount"),
    "hoop_roller_set_mass": (0.0015, "kg", "4x MR63ZZ bearings + 2 pins"),
    "hoop_roller_angle_deg": (35.0, "deg", "roller pairs at +/-35 deg from bottom dead centre"),
    "hoop_roller_radius": (0.003, "m", "MR63 OD 6 mm"),
    "hoop_mass_fraction_max": (0.15, "-", "user: hoop assemblies < 15% of AUW"),
    # layout requirements
    "hoop_gap_min": (0.010, "m", "assumed gap between coplanar front/rear hoops"),
    "prop_gap_min": (0.010, "m", "assumed gap between adjacent prop discs"),
    "ground_clearance_min": (0.025, "m", "user"),
    "camera_half_fov_required_deg": (60.0, "deg", "assumed 120 deg downward FOV"),
    # thrust targets
    "twr_target": (2.6, "-", "user: max thrust-to-weight at 100% throttle"),
    "hover_throttle_target": ((0.45, 0.50), "-", "user"),
    # ground physics
    "crr": (0.02, "-", "user: flat asphalt"),
    "lift_fraction_range": ((0.25, 0.30), "-", "user: hover-assist lift while rolling"),
    "lift_fraction_locked": (0.275, "-", "midpoint of user range"),
    "mu_lateral_tread": (0.8, "-", "TPU on dry asphalt, typical"),
    "cd_body": (1.05, "-", "bluff box"),
    "cd_hoop_edge": (1.2, "-", "thin flat band edge-on"),
    "cd_motor": (1.0, "-", "short cylinder"),
    "rear_hoop_shielding": (0.5, "-", "rear hoops in the front hoops' wake"),
    "accel_margin": (0.5, "m/s^2", "assumed target acceleration for the tilt table"),
    "bump_height": (0.005, "m", "example road bump"),
    "bump_speed": (2.0, "m/s", "example speed over the bump"),
}


def v(key):
    return INPUTS[key][0]


# ----------------------------------------------------------------------------
# Rigid-body primitives (inertia about own centroid, in body axes)
# ----------------------------------------------------------------------------
def box_inertia(m, size):
    lx, ly, lz = size
    return np.diag([m * (ly**2 + lz**2) / 12, m * (lx**2 + lz**2) / 12, m * (lx**2 + ly**2) / 12])


def tube_inertia(m, r_in, r_out, h, axis):
    """Thick-walled tube (solid cylinder if r_in = 0) with symmetry axis 'x', 'y' or 'z'."""
    i_ax = m * (r_in**2 + r_out**2) / 2
    i_tr = m * (3 * (r_in**2 + r_out**2) + h**2) / 12
    d = {"x": [i_ax, i_tr, i_tr], "y": [i_tr, i_ax, i_tr], "z": [i_tr, i_tr, i_ax]}[axis]
    return np.diag(d)


def radial_blades_inertia(m, r1, r2):
    """Mass spread uniformly along radius r1..r2 in the z=0 plane, >=3-fold symmetric."""
    iz = m * (r2**3 - r1**3) / (3 * (r2 - r1))
    return np.diag([iz / 2, iz / 2, iz])


def rotz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


class Part:
    def __init__(self, name, group, mass, pos, inertia, shape, rotates_with_hoop=False, fuselage=False):
        self.name, self.group, self.mass = name, group, float(mass)
        self.pos = np.array(pos, dtype=float)
        self.inertia = np.array(inertia, dtype=float)  # about own centroid, body axes
        self.shape = shape  # dict used by the Monte Carlo check in analysis/verify_step1.py
        self.rotates_with_hoop = rotates_with_hoop
        self.fuselage = fuselage


def composite(parts):
    m = sum(p.mass for p in parts)
    cg = sum(p.mass * p.pos for p in parts) / m
    inertia = np.zeros((3, 3))
    for p in parts:
        d = p.pos - cg
        inertia += p.inertia + p.mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, cg, inertia


def webots_inertia(inertia):
    """Webots order [Ixx Iyy Izz, Ixy Ixz Iyz]; products are the tensor off-diagonals."""
    return [inertia[0, 0], inertia[1, 1], inertia[2, 2], inertia[0, 1], inertia[0, 2], inertia[1, 2]]


# ----------------------------------------------------------------------------
# Motor / propeller model
# ----------------------------------------------------------------------------
def omega_at_voltage(v_motor, kq, kv_rad, rm, i0):
    """Steady rotor speed of a DC brushless motor driving a prop with torque kq*w^2."""
    kt = 1.0 / kv_rad
    b = kt / (rm * kv_rad)
    c = kt * (v_motor / rm - i0)
    return (-b + math.sqrt(b * b + 4 * kq * c)) / (2 * kq)


def motor_electrical(omega, kq, kv_rad, rm, i0):
    kt = 1.0 / kv_rad
    torque = kq * omega**2
    current = torque / kt + i0
    v_motor = omega / kv_rad + current * rm
    return {"torque_nm": torque, "current_a": current, "voltage_v": v_motor,
            "p_shaft_w": torque * omega, "p_elec_w": v_motor * current}


def derive():
    g, rho = v("g"), v("rho_air")
    r_p = v("prop_radius")
    D = 2 * r_p
    checks = []

    def check(name, ok, detail):
        checks.append({"check": name, "pass": bool(ok), "detail": detail})

    # ------------------------------------------------------------------ prop mass
    leg = (r_p - v("prop_hub_r_out")) * v("prop_loop_path_factor")
    loop_len = 2 * leg + v("prop_loop_tip_arc")
    vol_blades = v("prop_blades") * loop_len * v("prop_loop_chord") * v("prop_loop_thickness")
    vol_hub = math.pi * (v("prop_hub_r_out") ** 2 - v("prop_hub_r_in") ** 2) * v("prop_hub_height")
    m_blades = vol_blades * v("prop_density")
    m_hub = vol_hub * v("prop_density")
    m_prop = m_blades + m_hub

    # ------------------------------------------------------------------ hoop geometry + mass
    r_rim_in = r_p + v("prop_tip_clearance_min")
    r_rim_out = r_rim_in + v("rim_radial_thickness")
    r_hoop = r_rim_out + v("tread_thickness")
    m_rim = math.pi * (r_rim_out**2 - r_rim_in**2) * v("rim_width") * v("cf_density")
    m_tread = math.pi * (r_hoop**2 - r_rim_out**2) * v("tread_width") * v("tpu_density")
    m_hoop_mount = v("hoop_fork_mass") + v("hoop_roller_set_mass")
    m_hoop_assembly = m_rim + m_tread + m_hoop_mount

    # ------------------------------------------------------------------ wheelbase
    x_req_hoops = r_hoop + v("hoop_gap_min") / 2          # coplanar front/rear hoops
    x_req_props = r_p + v("prop_gap_min") / 2              # adjacent prop discs
    x_req_cross = (r_hoop + r_p + 0.005) / 2               # rear prop vs front hoop in the same plane
    arm_xy = math.ceil(round(max(x_req_hoops, x_req_props, x_req_cross) / 0.0005, 6)) * 0.0005  # round up to 0.5 mm
    X = Y = arm_xy
    motor_radius_from_center = math.hypot(X, Y)

    # ------------------------------------------------------------------ vertical stack (body z)
    z_bell_top = -v("prop_hub_height") / 2
    z_arm_top = z_bell_top - v("motor_height")
    z_arm_center = z_arm_top - v("arm_thickness") / 2
    z_arm_bottom = z_arm_top - v("arm_thickness")
    z_motor_center = (z_arm_top + z_bell_top) / 2
    esc_h, fc_h = v("esc_size")[2], v("fc_size")[2]
    z_esc = z_arm_top + v("stack_gap") + esc_h / 2
    z_fc = z_esc + esc_h / 2 + v("stack_gap") + fc_h / 2
    z_top_plate_bottom = z_arm_top + v("standoff_height")
    z_top_plate = z_top_plate_bottom + v("top_plate")[2] / 2
    z_batt = z_top_plate_bottom + v("top_plate")[2] + v("batt_size")[2] / 2
    cam = v("camera_size")
    z_cam_lens = z_arm_bottom - v("camera_lens_protrusion")
    cam_x = v("esc_size")[0] / 2 + 0.002 + cam / 2
    z_cam = z_cam_lens + cam / 2
    check("stack fits under top plate", z_fc + fc_h / 2 < z_top_plate_bottom,
          f"FC top {z_fc + fc_h / 2:.4f} m < top plate bottom {z_top_plate_bottom:.4f} m")

    # ------------------------------------------------------------------ parts list
    motors = [  # user numbering and spin (+1 = CCW seen from above = +z)
        ("M1", "front-right", +X, -Y, +1),
        ("M2", "rear-right", -X, -Y, -1),
        ("M3", "rear-left", -X, +Y, +1),
        ("M4", "front-left", +X, +Y, -1),
    ]
    parts = []
    # frame
    arm_len = motor_radius_from_center + v("arm_overhang") - v("arm_r_inner")
    arm_mid_r = v("arm_r_inner") + arm_len / 2
    arm_mass = arm_len * v("arm_width") * v("arm_thickness") * v("cf_density")
    for name, _, mx, my, _ in motors:
        ang = math.degrees(math.atan2(my, mx))
        rot = rotz(ang)
        local = box_inertia(arm_mass, (arm_len, v("arm_width"), v("arm_thickness")))
        pos = (arm_mid_r * math.cos(math.radians(ang)), arm_mid_r * math.sin(math.radians(ang)), z_arm_center)
        parts.append(Part(f"arm {name}", "frame", arm_mass, pos, rot @ local @ rot.T,
                          {"type": "box", "size": [arm_len, v("arm_width"), v("arm_thickness")], "yaw_deg": ang},
                          fuselage=True))
    cp = v("center_plate")
    m_cp = cp[0] * cp[1] * cp[2] * v("cf_density")
    parts.append(Part("centre plate", "frame", m_cp, (0, 0, z_arm_center), box_inertia(m_cp, cp),
                      {"type": "box", "size": list(cp)}, fuselage=True))
    tp = v("top_plate")
    m_tp = tp[0] * tp[1] * tp[2] * v("cf_density")
    parts.append(Part("top plate", "frame", m_tp, (0, 0, z_top_plate), box_inertia(m_tp, tp),
                      {"type": "box", "size": list(tp)}, fuselage=True))
    z_hw = (z_arm_top + z_top_plate_bottom) / 2
    parts.append(Part("standoffs + hardware", "frame", v("frame_hardware_mass"), (0, 0, z_hw), np.zeros((3, 3)),
                      {"type": "point"}, fuselage=True))
    # electronics
    parts.append(Part("4-in-1 ESC", "electronics", v("esc_mass"), (0, 0, z_esc),
                      box_inertia(v("esc_mass"), v("esc_size")), {"type": "box", "size": list(v("esc_size"))}, fuselage=True))
    parts.append(Part("flight controller", "electronics", v("fc_mass"), (0, 0, z_fc),
                      box_inertia(v("fc_mass"), v("fc_size")), {"type": "box", "size": list(v("fc_size"))}, fuselage=True))
    parts.append(Part("receiver", "electronics", v("rx_mass"), (-cam_x, 0, z_esc), np.zeros((3, 3)),
                      {"type": "point"}, fuselage=True))
    parts.append(Part("downward camera", "electronics", v("camera_mass"), (cam_x, 0, z_cam),
                      box_inertia(v("camera_mass"), (cam, cam, cam)), {"type": "box", "size": [cam, cam, cam]}, fuselage=True))
    parts.append(Part("wiring, XT60, cap, strap", "electronics", v("wiring_mass"), (0, 0, z_esc), np.zeros((3, 3)),
                      {"type": "point"}, fuselage=True))
    bs = v("batt_size")
    parts.append(Part("battery 4S 1500 mAh", "battery", v("batt_mass"), (0, 0, z_batt), box_inertia(v("batt_mass"), bs),
                      {"type": "box", "size": list(bs)}, fuselage=True))
    # per-rotor parts
    r_bell = v("motor_bell_diameter") / 2
    r_roll = r_rim_in - v("hoop_roller_radius")
    a_roll = math.radians(v("hoop_roller_angle_deg"))
    z_roll = -r_roll * math.cos(a_roll)
    x_roll = r_roll * math.sin(a_roll)
    for name, label, mx, my, _ in motors:
        parts.append(Part(f"motor {name}", "motors", v("motor_mass"), (mx, my, z_motor_center),
                          tube_inertia(v("motor_mass"), 0, r_bell, v("motor_height"), "z"),
                          {"type": "cylinder", "r_in": 0, "r_out": r_bell, "h": v("motor_height"), "axis": "z"}))
        parts.append(Part(f"prop {name} blades", "props", m_blades, (mx, my, 0),
                          radial_blades_inertia(m_blades, v("prop_hub_r_out"), r_p),
                          {"type": "radial", "r1": v("prop_hub_r_out"), "r2": r_p}))
        parts.append(Part(f"prop {name} hub", "props", m_hub, (mx, my, 0),
                          tube_inertia(m_hub, v("prop_hub_r_in"), v("prop_hub_r_out"), v("prop_hub_height"), "z"),
                          {"type": "cylinder", "r_in": v("prop_hub_r_in"), "r_out": v("prop_hub_r_out"),
                           "h": v("prop_hub_height"), "axis": "z"}))
        parts.append(Part(f"hoop {name} CF rim", "hoops", m_rim, (mx, my, 0),
                          tube_inertia(m_rim, r_rim_in, r_rim_out, v("rim_width"), "y"),
                          {"type": "cylinder", "r_in": r_rim_in, "r_out": r_rim_out, "h": v("rim_width"), "axis": "y"},
                          rotates_with_hoop=True))
        parts.append(Part(f"hoop {name} TPU tread", "hoops", m_tread, (mx, my, 0),
                          tube_inertia(m_tread, r_rim_out, r_hoop, v("tread_width"), "y"),
                          {"type": "cylinder", "r_in": r_rim_out, "r_out": r_hoop, "h": v("tread_width"), "axis": "y"},
                          rotates_with_hoop=True))
        parts.append(Part(f"hoop {name} fork", "hoops", v("hoop_fork_mass"), (mx, my, (z_arm_bottom + z_roll) / 2),
                          np.zeros((3, 3)), {"type": "point"}))
        for k, sx in enumerate((-1, 1)):
            parts.append(Part(f"hoop {name} rollers {k + 1}", "hoops", v("hoop_roller_set_mass") / 2,
                              (mx + sx * x_roll, my, z_roll), np.zeros((3, 3)), {"type": "point"}))

    # ------------------------------------------------------------------ mass budget
    groups = {}
    for p in parts:
        groups[p.group] = groups.get(p.group, 0.0) + p.mass
    auw = sum(p.mass for p in parts)
    weight = auw * g
    hoop_fraction = groups["hoops"] / auw
    check("hoop assemblies < 15% of AUW", hoop_fraction < v("hoop_mass_fraction_max"),
          f"{hoop_fraction * 100:.2f}% of AUW")

    # ------------------------------------------------------------------ mass properties
    m_all, cg, i_rigid = composite(parts)
    hoop_own_spin = sum(p.inertia[1, 1] for p in parts if p.rotates_with_hoop)
    i_flight = i_rigid.copy()
    i_flight[1, 1] -= hoop_own_spin  # hoops spin freely about body y: their own-axis inertia does not couple to pitch
    body_parts = [p for p in parts if not p.rotates_with_hoop]
    m_body, cg_body, i_body = composite(body_parts)
    hoop_rot_parts = [p for p in parts if p.rotates_with_hoop and p.name.startswith("hoop M1")]
    m_hoop_rot = sum(p.mass for p in hoop_rot_parts)
    i_hoop_rot = sum(p.inertia for p in hoop_rot_parts)

    # ------------------------------------------------------------------ geometry checks
    tip_clearance = r_rim_in - r_p
    check("hoop clears prop tips >= 8 mm", tip_clearance >= v("prop_tip_clearance_min") - 1e-12,
          f"{tip_clearance * 1000:.2f} mm radial (rim inner radius - prop radius)")
    gap_hoops = 2 * X - 2 * r_hoop
    check("front/rear hoops do not touch", gap_hoops >= v("hoop_gap_min") - 1e-9, f"gap {gap_hoops * 1000:.1f} mm")
    gap_props = 2 * X - 2 * r_p
    check("adjacent props do not touch", gap_props >= v("prop_gap_min") - 1e-9, f"gap {gap_props * 1000:.1f} mm")
    gap_prop_hoop = 2 * X - r_hoop - r_p
    check("prop disc clears the neighbouring coplanar hoop", gap_prop_hoop > 0.004,
          f"gap {gap_prop_hoop * 1000:.1f} mm")
    prop_reach_center = motor_radius_from_center - r_p
    batt_half_diag = math.hypot(bs[0] / 2, bs[1] / 2)
    check("prop discs clear the battery footprint", prop_reach_center > batt_half_diag,
          f"prop inner reach {prop_reach_center * 1000:.1f} mm from centre vs battery half-diagonal {batt_half_diag * 1000:.1f} mm")

    rest_height_origin = r_hoop  # hoop centres are in the prop plane; hoops touch z=0
    fuselage_lowest = min(z_cam_lens, z_arm_bottom)
    ground_clearance = rest_height_origin + fuselage_lowest
    check("fuselage ground clearance >= 25 mm", ground_clearance >= v("ground_clearance_min"),
          f"{ground_clearance * 1000:.1f} mm (lowest fuselage point = camera lens)")
    roller_clearance = rest_height_origin + z_roll - v("hoop_roller_radius")

    # camera clear cone: sample every obstruction below the lens
    cam_pos = np.array([cam_x, 0.0, z_cam_lens])
    worst = 90.0
    worst_what = ""
    for name, _, mx, my, _ in motors:
        for th in np.linspace(0, 2 * math.pi, 721):
            for rr in (r_rim_in, r_hoop):
                for dy in (-v("rim_width") / 2, v("rim_width") / 2):
                    p = np.array([mx + rr * math.sin(th), my + dy, -rr * math.cos(th)])
                    if p[2] < cam_pos[2]:
                        ang = math.degrees(math.atan2(math.hypot(p[0] - cam_pos[0], p[1] - cam_pos[1]), cam_pos[2] - p[2]))
                        if ang < worst:
                            worst, worst_what = ang, f"hoop {name}"
        for sx in (-1, 1):
            p = np.array([mx + sx * x_roll, my, z_roll - v("hoop_roller_radius")])
            ang = math.degrees(math.atan2(math.hypot(p[0] - cam_pos[0], p[1] - cam_pos[1]), cam_pos[2] - p[2]))
            if ang < worst:
                worst, worst_what = ang, f"hoop rollers {name}"
    check("downward camera unobstructed (half-FOV)", worst >= v("camera_half_fov_required_deg"),
          f"clear cone half-angle {worst:.1f} deg (first obstruction: {worst_what})")

    # ------------------------------------------------------------------ propulsion
    n_a = v("anchor_rpm") / 60
    ct_open = (v("anchor_thrust_g") / 1000 * g) / (rho * n_a**2 * v("anchor_prop_diameter") ** 4)
    cp_open = ct_open**1.5 / (math.sqrt(math.pi / 2) * v("open_prop_figure_of_merit"))
    ct_tor = ct_open * (1 - v("toroidal_thrust_penalty"))
    cp_tor = cp_open
    fm_tor = ct_tor**1.5 / (math.sqrt(math.pi / 2) * cp_tor)
    kT = ct_tor * rho * D**4 / (4 * math.pi**2)
    kQ = cp_tor * rho * D**5 / (8 * math.pi**3)
    k_yaw = kQ / kT

    twr = v("twr_target")
    t_hover = weight / 4
    t_max = twr * weight / 4
    w_hover = math.sqrt(t_hover / kT)
    w_max = math.sqrt(t_max / kT)
    u_t_hover = 1 / twr
    u_w_hover = 1 / math.sqrt(twr)
    hv_lo, hv_hi = v("hover_throttle_target")
    hv_mid = (hv_lo + hv_hi) / 2
    alternatives = {
        "A_locked_twr_2.6": {"twr": twr, "maxVelocity_rad_s": w_max,
                             "hover_throttle_thrust_normalized": u_t_hover,
                             "hover_throttle_speed_normalized": u_w_hover},
        "B_hover_47.5pct_thrust_normalized": {"twr": 1 / hv_mid, "maxVelocity_rad_s": w_hover / math.sqrt(hv_mid),
                                              "hover_throttle_thrust_normalized": hv_mid,
                                              "hover_throttle_speed_normalized": math.sqrt(hv_mid)},
        "C_hover_47.5pct_speed_normalized": {"twr": 1 / hv_mid**2, "maxVelocity_rad_s": w_hover / hv_mid,
                                             "hover_throttle_thrust_normalized": hv_mid**2,
                                             "hover_throttle_speed_normalized": hv_mid},
    }

    kv_rad = v("motor_kv") * 2 * math.pi / 60
    kt_motor = 1 / kv_rad
    rm, i0 = v("motor_rm"), v("motor_i0")
    v_nom = v("batt_cells") * v("batt_cell_nominal_v")
    # natural full throttle (no output limit), with battery sag iteration
    i_bat = 0.0
    for _ in range(50):
        v_bat = v_nom - i_bat * v("batt_r_pack")
        w_nat = omega_at_voltage(v_bat * v("esc_voltage_factor"), kQ, kv_rad, rm, i0)
        e_nat = motor_electrical(w_nat, kQ, kv_rad, rm, i0)
        i_bat = (4 * e_nat["p_elec_w"] / v("esc_efficiency") + v("avionics_power_w")) / v_bat
    twr_natural = 4 * kT * w_nat**2 / weight
    check("motors can reach maxVelocity on 4S", w_nat >= w_max,
          f"natural full-throttle {w_nat:.0f} rad/s >= cap {w_max:.0f} rad/s")

    def power_point(omega):
        e = motor_electrical(omega, kQ, kv_rad, rm, i0)
        p_batt = 4 * e["p_elec_w"] / v("esc_efficiency") + v("avionics_power_w")
        return e, p_batt, p_batt / v_nom

    e_hover, p_hover, i_hover = power_point(w_hover)
    e_max, p_max, i_max = power_point(w_max)
    energy_usable_wh = v_nom * v("batt_capacity_ah") * v("batt_usable_fraction")
    hover_minutes = energy_usable_wh / p_hover * 60
    c_rate_max = i_max / v("batt_capacity_ah")
    check("motor current at maxVelocity within peak rating", e_max["current_a"] <= v("motor_i_peak"),
          f"{e_max['current_a']:.1f} A per motor")

    j_rotor = v("motor_bell_mass") * r_bell**2 + radial_blades_inertia(m_blades, v("prop_hub_r_out"), r_p)[2, 2] \
        + tube_inertia(m_hub, v("prop_hub_r_in"), v("prop_hub_r_out"), v("prop_hub_height"), "z")[2, 2]
    accel_hover = (kt_motor * v("motor_i_peak") - kQ * w_hover**2) / j_rotor
    motor_accel = math.floor(accel_hover / 500) * 500
    max_torque_motor = kt_motor * v("motor_i_peak")  # physical peak motor torque (documentation only)
    # Webots spins a Propeller motor up at min(acceleration, maxTorque / 1 kg*m^2) when the helix has no
    # Physics node (measured, PROJECT_STATE 5.4), so maxTorque must not be the physical value.
    webots_max_torque = 1.0e5

    # ------------------------------------------------------------------ Webots parameters
    webots_props = []
    for name, label, mx, my, spin in motors:
        webots_props.append({
            "motor": name, "position_label": label, "spin": "CCW" if spin > 0 else "CW", "spin_sign": spin,
            "translation_m": [mx, my, 0.0], "shaftAxis": [0, 0, 1], "centerOfThrust": [0, 0, 0],
            "thrustConstants": [spin * kT, 0.0], "torqueConstants": [kQ, 0.0],
            "device": {"type": "RotationalMotor", "name": name.lower(), "maxVelocity": w_max,
                       "maxTorque": webots_max_torque, "acceleration": motor_accel},
            "hover_velocity_command_rad_s": spin * w_hover,
        })

    # ------------------------------------------------------------------ mixer (allocation) about the CG
    alloc = np.array([
        [1.0, 1.0, 1.0, 1.0],
        [my - cg[1] for _, _, mx, my, _ in motors],
        [-(mx - cg[0]) for _, _, mx, my, _ in motors],
        [-s * k_yaw for _, _, _, _, s in motors],
    ])
    alloc_inv = np.linalg.inv(alloc)

    # ------------------------------------------------------------------ ground (Option A rolling)
    crr = v("crr")
    lam = v("lift_fraction_locked")
    lam_lo, lam_hi = v("lift_fraction_range")
    cda = (v("cd_body") * (cp[1] * (z_batt + bs[2] / 2 - z_cam_lens))
           + v("cd_hoop_edge") * (2 + 2 * v("rear_hoop_shielding")) * v("rim_width") * 2 * r_hoop
           + v("cd_motor") * 4 * 0.75 * v("motor_bell_diameter") * v("motor_height"))

    def drag(speed):
        return 0.5 * rho * cda * speed**2

    def rolling_point(lmb, speed=0.0, accel=0.0):
        """Thrust tilt theta and thrust needed for lift fraction lmb, at speed, with acceleration."""
        theta = math.atan((crr * (1 - lmb) * weight + drag(speed) + auw * accel) / (lmb * weight))
        t_total = lmb * weight / math.cos(theta)
        u_t = t_total / (4 * t_max)
        w = math.sqrt(t_total / 4 / kT)
        return {"lift_fraction": lmb, "speed_m_s": speed, "accel_m_s2": accel,
                "tilt_deg": math.degrees(theta), "thrust_total_n": t_total, "thrust_per_motor_n": t_total / 4,
                "omega_rad_s": w, "throttle_thrust_normalized": u_t, "throttle_speed_normalized": w / w_max,
                "normal_force_n": weight - t_total * math.cos(theta),
                "rolling_resistance_n": crr * (weight - t_total * math.cos(theta))}

    # numeric root check of the closed form (bisection on the force balance)
    def residual(theta, lmb):
        t_total = lmb * weight / math.cos(theta)
        return t_total * math.sin(theta) - crr * (weight - t_total * math.cos(theta))

    lo_t, hi_t = 0.0, math.radians(45)
    for _ in range(200):
        mid = (lo_t + hi_t) / 2
        if residual(mid, lam) > 0:
            hi_t = mid
        else:
            lo_t = mid
    theta_bisect = math.degrees((lo_t + hi_t) / 2)
    locked = rolling_point(lam)
    check("rolling tilt: closed form = numeric root", abs(theta_bisect - locked["tilt_deg"]) < 1e-9,
          f"{locked['tilt_deg']:.6f} deg vs {theta_bisect:.6f} deg")

    h_cg = rest_height_origin + cg[2]

    def normal_loads(lmb, theta_deg, accel=0.0):
        th = math.radians(theta_deg)
        t_total = lmb * weight / math.cos(th)
        # unknowns Nf, Nr: vertical balance and pitch-moment balance about the CG (see specs.md)
        a = np.array([[1.0, 1.0],
                      [-(X - cg[0]) + (rest_height_origin + cg[2]) * crr,
                       (X + cg[0]) + (rest_height_origin + cg[2]) * crr]])
        b = np.array([weight - t_total * math.cos(th),
                      cg[2] * t_total * math.sin(th) - cg[0] * t_total * math.cos(th)])
        nf, nr = np.linalg.solve(a, b)
        return nf, nr

    nf, nr = normal_loads(lam, locked["tilt_deg"])
    check("no wheelie / lift-off at the locked rolling point", min(nf, nr) > 0,
          f"front {nf:.3f} N, rear {nr:.3f} N")

    g_eff = g * (1 - lam)
    alpha_b = math.acos(1 - v("bump_height") / r_hoop)
    vz_bump = v("bump_speed") * math.sin(alpha_b)
    hop_locked = vz_bump**2 / (2 * g_eff)
    hop_unassisted = vz_bump**2 / (2 * g)

    lam_turn = v("mu_lateral_tread") * X / (k_yaw + v("mu_lateral_tread") * X)

    tilt_table = []
    for lmb in (lam_lo, lam, lam_hi):
        for spd in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0):
            tilt_table.append(rolling_point(lmb, spd))
        tilt_table.append(rolling_point(lmb, 0.0, v("accel_margin")))

    def design_tilt_row(theta_deg):
        th = math.radians(theta_deg)
        row = {"ground_pitch_deg": theta_deg, "hoop_centre_offset_m": X * math.tan(th),
               "rim_inner_radius_needed_m": math.hypot(r_rim_in, X * math.tan(th))}
        for lmb in (lam_lo, lam_hi):
            f_net = lmb * weight * math.tan(th) - crr * (1 - lmb) * weight
            row[f"accel_from_rest_m_s2_at_lift_{lmb:.2f}"] = f_net / auw
            row[f"top_speed_m_s_at_lift_{lmb:.2f}"] = math.sqrt(2 * f_net / (rho * cda)) if f_net > 0 else 0.0
        return row

    design_tilts = [design_tilt_row(t) for t in (3.0, 6.0, 8.0, 10.0, 12.0)]

    # ------------------------------------------------------------------ assemble
    def r6(x):
        if isinstance(x, (list, tuple, np.ndarray)):
            return [r6(i) for i in x]
        if isinstance(x, (float, np.floating)):
            return float(f"{float(x):.6g}")
        return x

    rel_cg = {name: {"dx_m": r6(mx - cg[0]), "dy_m": r6(my - cg[1]), "dz_m": r6(0 - cg[2]),
                     "horizontal_m": r6(math.hypot(mx - cg[0], my - cg[1]))}
              for name, _, mx, my, _ in motors}

    specs = {
        "meta": {"spec_version": SPEC_VERSION, "step": 1, "generated": str(date.today()),
                 "generator": "docs/derive_specs.py", "units": "SI (m, kg, s, N, N*m, rad, rad/s, V, A, W)"},
        "conventions": {
            "world_frame": "Webots ENU: +x East, +y North, +z Up; gravity -z",
            "body_frame": "FLU: +x forward, +y left, +z up",
            "body_origin": "centre of the 4 rotor hubs, in the prop (thrust) plane",
            "cad_frame": "identical to body frame; meshes in metres, z-up",
            "attitude": "roll about +x, pitch about +y, yaw about +z; R = Rz(yaw) Ry(pitch) Rx(roll); +pitch = nose down",
            "spin_sign": "+1 = CCW seen from above (rotation about +z)",
            "inertia": "about the centre of mass, body axes, kg*m^2; Webots order [Ixx Iyy Izz, Ixy Ixz Iyz]",
            "throttle": "thrust-normalized u = T / T_max (PX4 convention); speed-normalized u_w = w / maxVelocity = sqrt(u)",
            "motors": [{"motor": n, "position": lab, "x_m": r6(mx), "y_m": r6(my), "z_m": 0.0,
                        "spin": "CCW" if s > 0 else "CW", "spin_sign": s} for n, lab, mx, my, s in motors],
        },
        "mass_budget": {
            "parts": [{"name": p.name, "group": p.group, "mass_kg": r6(p.mass), "mass_g": r6(p.mass * 1000),
                       "position_m": r6(p.pos), "rotates_with_hoop": p.rotates_with_hoop, "shape": p.shape,
                       "inertia_own_kg_m2": r6(p.inertia.diagonal())} for p in parts],
            "groups_kg": {k: r6(val) for k, val in groups.items()},
            "groups_g": {k: r6(val * 1000) for k, val in groups.items()},
            "prop_each": {"blades_kg": r6(m_blades), "hub_kg": r6(m_hub), "total_kg": r6(m_prop)},
            "hoop_each": {"rim_kg": r6(m_rim), "tread_kg": r6(m_tread), "mount_kg": r6(m_hoop_mount),
                          "total_kg": r6(m_hoop_assembly)},
            "frame_kg": r6(groups["frame"]),
            "auw_kg": r6(auw), "auw_g": r6(auw * 1000), "weight_n": r6(weight),
            "hoop_fraction_of_auw": r6(hoop_fraction),
        },
        "geometry": {
            "prop": {"radius_m": r_p, "diameter_m": D, "blades": v("prop_blades"), "plane_z_m": 0.0},
            "hoop": {"axis": "body +y (hoop plane = body x-z plane through each motor hub)",
                     "centre": "motor hub, in the prop plane", "rim_inner_radius_m": r6(r_rim_in),
                     "rim_outer_radius_m": r6(r_rim_out), "outer_radius_m": r6(r_hoop),
                     "rim_width_m": v("rim_width"), "tread_width_m": v("tread_width"),
                     "tread_thickness_m": v("tread_thickness"), "prop_tip_clearance_m": r6(tip_clearance),
                     "support": "hubless rim captured by 2 ball-bearing roller pairs below the prop plane (see conflicts)",
                     "roller_centres_rel_hub_m": [[r6(-x_roll), 0.0, r6(z_roll)], [r6(x_roll), 0.0, r6(z_roll)]]},
            "wheelbase": {"x_m": r6(X), "y_m": r6(Y), "motor_radius_from_centre_m": r6(motor_radius_from_center),
                          "motor_to_motor_diagonal_m": r6(2 * motor_radius_from_center),
                          "from_cg": rel_cg,
                          "limits_m": {"coplanar_hoops": r6(x_req_hoops), "props": r6(x_req_props),
                                       "prop_vs_hoop": r6(x_req_cross)}},
            "z_levels_m": {"prop_plane": 0.0, "bell_top": r6(z_bell_top), "arm_top": r6(z_arm_top),
                           "arm_bottom": r6(z_arm_bottom), "esc_centre": r6(z_esc), "fc_centre": r6(z_fc),
                           "top_plate_centre": r6(z_top_plate), "battery_centre": r6(z_batt),
                           "camera_lens": r6(z_cam_lens), "hoop_rollers": r6(z_roll)},
            "arms": {"length_m": r6(arm_len), "width_m": v("arm_width"), "thickness_m": v("arm_thickness"),
                     "mid_radius_m": r6(arm_mid_r), "mass_each_kg": r6(arm_mass)},
            "camera": {"position_m": r6([cam_x, 0, z_cam]), "lens_z_m": r6(z_cam_lens),
                       "clear_cone_half_angle_deg": r6(worst), "first_obstruction": worst_what},
            "rest_pose": {"origin_height_m": r6(rest_height_origin), "pitch_deg": 0.0,
                          "fuselage_ground_clearance_m": r6(ground_clearance),
                          "hoop_roller_ground_clearance_m": r6(roller_clearance),
                          "cg_height_m": r6(h_cg)},
            "frontal_cda_m2": r6(cda),
        },
        "mass_properties": {
            "cg_body_m": r6(cg),
            "inertia_rigid_kg_m2": r6(i_rigid),
            "inertia_flight_effective_kg_m2": r6(i_flight),
            "note_effective": "Iyy minus each hoop's own spin inertia: hoops spin freely about body y, so in pitch they add only their mass.",
            "webots_body": {"mass_kg": r6(m_body), "centerOfMass_m": r6(cg_body),
                            "inertiaMatrix": r6(webots_inertia(i_body)),
                            "contains": "everything except the 4 rotating hoop parts (rim + tread)"},
            "webots_hoop_rotating_part": {"mass_kg": r6(m_hoop_rot), "centerOfMass_m": [0.0, 0.0, 0.0],
                                          "inertiaMatrix": r6(webots_inertia(i_hoop_rot)),
                                          "joint": "HingeJoint, axis 0 1 0, anchor at the motor hub (prop plane)"},
        },
        "propulsion": {
            "open_baseline": {"ct": r6(ct_open), "cp": r6(cp_open), "figure_of_merit": v("open_prop_figure_of_merit")},
            "toroidal": {"ct": r6(ct_tor), "cp": r6(cp_tor), "figure_of_merit": r6(fm_tor)},
            "kT_N_per_rad_s2": r6(kT), "kQ_Nm_per_rad_s2": r6(kQ), "kQ_over_kT_m": r6(k_yaw),
            "twr_at_100pct": twr, "thrust_max_per_motor_n": r6(t_max), "thrust_hover_per_motor_n": r6(t_hover),
            "maxVelocity_rad_s": r6(w_max), "maxVelocity_rpm": r6(w_max * 60 / (2 * math.pi)),
            "hover_omega_rad_s": r6(w_hover), "hover_rpm": r6(w_hover * 60 / (2 * math.pi)),
            "hover_throttle_thrust_normalized": r6(u_t_hover), "hover_throttle_speed_normalized": r6(u_w_hover),
            "throttle_alternatives": {k: {kk: r6(vv) for kk, vv in d.items()} for k, d in alternatives.items()},
            "natural_full_throttle": {"omega_rad_s": r6(w_nat), "twr": r6(twr_natural),
                                      "motor_current_a": r6(e_nat["current_a"]),
                                      "output_limit_equivalent": r6(w_max / w_nat)},
            "motor_model": {"kv_rad_s_per_v": r6(kv_rad), "kt_nm_per_a": r6(kt_motor), "rm_ohm": rm, "i0_a": i0,
                            "rotor_inertia_kg_m2": r6(j_rotor), "spinup_accel_at_hover_rad_s2": r6(accel_hover)},
        },
        "electrical": {
            "battery_nominal_v": v_nom, "battery_capacity_ah": v("batt_capacity_ah"),
            "energy_usable_wh": r6(energy_usable_wh),
            "hover": {"motor_current_a": r6(e_hover["current_a"]), "motor_voltage_v": r6(e_hover["voltage_v"]),
                      "battery_power_w": r6(p_hover), "battery_current_a": r6(i_hover),
                      "endurance_min_estimate": r6(hover_minutes)},
            "max_throttle": {"motor_current_a": r6(e_max["current_a"]), "battery_power_w": r6(p_max),
                             "battery_current_a": r6(i_max), "battery_c_rate": r6(c_rate_max)},
        },
        "webots": {
            "worldinfo": {"coordinateSystem": "ENU", "gravity": g, "basicTimeStep_ms_suggested": 2},
            "propellers": [{k: r6(val) if not isinstance(val, (str, dict)) else val for k, val in p.items()}
                           for p in webots_props],
            "note": "CW props (M2, M4) spin at negative velocity and need thrustConstants[0] < 0; "
                    "torqueConstants[0] > 0 for all (verified sign convention, PROJECT_STATE 5.1). "
                    "Spin-up rate = min(acceleration, maxTorque / 1 kg*m^2) when the helix has no Physics node "
                    "(measured), so maxTorque is set large and acceleration carries the rotor dynamics.",
            "physical_peak_motor_torque_nm": max_torque_motor,
        },
        "mixer": {
            "order": ["M1", "M2", "M3", "M4"],
            "allocation_rows": ["F_total (N)", "tau_x roll (N*m)", "tau_y pitch (N*m)", "tau_z yaw (N*m)"],
            "allocation": r6(alloc), "allocation_inverse": r6(alloc_inv),
            "meaning": "[F, tau_x, tau_y, tau_z] = A @ [T1..T4]; T = A_inv @ wrench; omega_i = spin_i * sqrt(T_i / kT)",
        },
        "ground": {
            "crr": crr, "lift_fraction_range": [lam_lo, lam_hi],
            "locked_operating_point": {k: r6(val) for k, val in locked.items()},
            "locked_numeric_root_tilt_deg": r6(theta_bisect),
            "normal_loads_locked_n": {"front_pair": r6(nf), "rear_pair": r6(nr)},
            "bounce": {"effective_gravity_m_s2": r6(g_eff),
                       "example": {"bump_height_m": v("bump_height"), "speed_m_s": v("bump_speed"),
                                   "vertical_velocity_m_s": r6(vz_bump), "hop_height_m": r6(hop_locked),
                                   "hop_height_unassisted_m": r6(hop_unassisted)}},
            "tilt_table": [{k: r6(val) for k, val in row.items()} for row in tilt_table],
            "design_ground_pitch_options": [{k: r6(val) for k, val in row.items()} for row in design_tilts],
            "yaw_on_ground": {"lift_fraction_needed_to_skid_turn": r6(lam_turn),
                              "mu_lateral": v("mu_lateral_tread"),
                              "max_yaw_torque_at_locked_lift_nm": r6(k_yaw * lam * weight),
                              "lateral_scrub_moment_at_locked_lift_nm": r6(v("mu_lateral_tread") * (1 - lam) * weight * X)},
        },
        "conflicts_and_decisions": [
            {"id": "C1", "topic": "throttle targets",
             "finding": f"TWR {twr} at 100% and hover at 45-50% cannot both hold. Thrust-normalized hover = 1/TWR = "
                        f"{u_t_hover * 100:.1f}%; speed-normalized hover = 1/sqrt(TWR) = {u_w_hover * 100:.1f}%.",
             "locked": "TWR 2.6 (option A); hover 38.5% thrust-normalized",
             "alternatives": "B: hover 47.5% thrust-normalized -> TWR 2.11; C: hover 47.5% speed-normalized -> TWR 4.43"},
            {"id": "C2", "topic": "hoop hub",
             "finding": "A hoop centred on the motor hub and rotating about body y cannot have a central hub with spokes: "
                        "the hub point is inside the motor/prop, and any rotating spoke sweeps through the prop disc.",
             "locked": "hubless rim captured by 2 ball-bearing roller pairs on a fixed fork below the prop plane "
                       "(mass allowance 4.5 g/hoop); simulation treats it as a HingeJoint about body y at the hub",
             "alternatives": "user to confirm, or choose another support concept"},
            {"id": "C3", "topic": "how the thrust vector tilts on the ground",
             "finding": "With 4 rigid corner hoops on flat ground the airframe cannot pitch, so thrust stays vertical "
                        "and gives no forward force. A forward tilt must be built in.",
             "locked": "not locked; the steady-state tilt angle is derived regardless of mechanism",
             "alternatives": "a) staggered hoop centres (front lower, rear higher) so the frame rests nose-down "
                             "and flight stays level; b) motors canted forward (hover becomes nose-up); "
                             "c) front-hoop wheelie (needs >= 50% lift, outside the 25-30% target)"},
            {"id": "C4", "topic": "steering on the ground",
             "finding": f"Prop reaction torque at {lam * 100:.1f}% lift is {k_yaw * lam * weight * 1000:.1f} mN*m, "
                        f"far below the ~{v('mu_lateral_tread') * (1 - lam) * weight * X * 1000:.0f} mN*m needed "
                        f"to scrub the hoops sideways. Turning in place needs ~{lam_turn * 100:.0f}% lift.",
             "locked": "not locked", "alternatives": "hop-turns near lift-off, low-friction tread, or a steering mechanism"},
        ],
        "checks": checks,
        "inputs": {k: {"value": list(val[0]) if isinstance(val[0], tuple) else val[0], "unit": val[1], "source": val[2]}
                   for k, val in INPUTS.items()},
    }
    if VERIFICATION_FILE.exists():
        specs["verification"] = json.loads(VERIFICATION_FILE.read_text())
    return specs


# ----------------------------------------------------------------------------
# Markdown rendering
# ----------------------------------------------------------------------------
def fmt(x, nd=4):
    if isinstance(x, bool):
        return "yes" if x else "no"
    if isinstance(x, (int,)) and not isinstance(x, bool):
        return str(x)
    if isinstance(x, float):
        if x == 0:
            return "0"
        if abs(x) < 1e-3 or abs(x) >= 1e5:
            return f"{x:.4e}"
        return f"{x:.{nd}g}"
    return str(x)


def table(headers, rows):
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        out.append("| " + " | ".join(fmt(c) if not isinstance(c, str) else c for c in r) + " |")
    return "\n".join(out)


def render_md(s):
    mb, geo, mp, pr, el, gr, wb = (s["mass_budget"], s["geometry"], s["mass_properties"], s["propulsion"],
                                   s["electrical"], s["ground"], s["webots"])
    lock = gr["locked_operating_point"]
    L = []
    L.append("# Engineering specs: Step 1 baseline\n")
    L.append(f"Generated by `docs/derive_specs.py` on {s['meta']['generated']} (spec v{s['meta']['spec_version']}). "
             "Do not edit numbers by hand: change an input in the script and re-run. "
             "Machine-readable copy: `docs/specs.json`.\n")
    L.append("## 1. Key numbers\n")
    L.append(table(["Quantity", "Value"], [
        ["All-up weight", f"{mb['auw_g']:.1f} g ({mb['auw_kg']:.4f} kg)"],
        ["Hoop assemblies", f"{mb['groups_g']['hoops']:.1f} g = {mb['hoop_fraction_of_auw'] * 100:.2f}% of AUW (limit 15%)"],
        ["Wheelbase from CG", f"x = ±{geo['wheelbase']['x_m'] * 1000:.1f} mm, y = ±{geo['wheelbase']['y_m'] * 1000:.1f} mm "
                              f"(diagonal {geo['wheelbase']['motor_to_motor_diagonal_m'] * 1000:.1f} mm)"],
        ["Hoop outer radius R_hoop", f"{geo['hoop']['outer_radius_m'] * 1000:.1f} mm (prop tip clearance {geo['hoop']['prop_tip_clearance_m'] * 1000:.1f} mm)"],
        ["Fuselage ground clearance", f"{geo['rest_pose']['fuselage_ground_clearance_m'] * 1000:.1f} mm (min 25)"],
        ["Downward camera clear cone", f"±{geo['camera']['clear_cone_half_angle_deg']:.1f}° from nadir"],
        ["kT (thrustConstants[0])", f"{pr['kT_N_per_rad_s2']:.4e} N/(rad/s)²"],
        ["kQ (torqueConstants[0])", f"{pr['kQ_Nm_per_rad_s2']:.4e} N·m/(rad/s)²"],
        ["maxVelocity", f"{pr['maxVelocity_rad_s']:.1f} rad/s ({pr['maxVelocity_rpm']:.0f} rpm), TWR {pr['twr_at_100pct']}"],
        ["Hover", f"{pr['hover_omega_rad_s']:.1f} rad/s; throttle {pr['hover_throttle_thrust_normalized'] * 100:.1f}% (thrust-normalized) "
                  f"/ {pr['hover_throttle_speed_normalized'] * 100:.1f}% (speed-normalized)"],
        ["Rolling (λ = 27.5% lift, Crr 0.02)", f"thrust tilt {lock['tilt_deg']:.3f}°, throttle {lock['throttle_thrust_normalized'] * 100:.2f}% "
                                              f"(thrust-normalized) / {lock['throttle_speed_normalized'] * 100:.1f}% (speed-normalized)"],
        ["Hover endurance (estimate)", f"{el['hover']['endurance_min_estimate']:.1f} min at {el['hover']['battery_power_w']:.0f} W"],
    ]))
    L.append("\n**Read section 9 first:** four items in the brief conflict with each other or with the geometry.\n")

    L.append("## 2. Coordinate convention and motor layout (locked)\n")
    c = s["conventions"]
    L.append(table(["Item", "Convention"], [[k.replace("_", " "), c[k]] for k in
                                            ("world_frame", "body_frame", "body_origin", "cad_frame", "attitude",
                                             "spin_sign", "inertia", "throttle")]))
    L.append("\n```\n            +x (forward)\n               ^\n   M4 (CW)     |     M1 (CCW)\n   front-left  |     front-right\n"
             "               |\n  +y <---------+---------  (top view, z out of page)\n               |\n"
             "   M3 (CCW)    |     M2 (CW)\n   rear-left   |     rear-right\n```\n")
    L.append(table(["Motor", "Position", "x (m)", "y (m)", "Spin", "Webots thrustConstants", "Webots torqueConstants", "Hover command (rad/s)"],
                   [[p["motor"], p["position_label"], p["translation_m"][0], p["translation_m"][1], p["spin"],
                     f"[{p['thrustConstants'][0]:.4e}, 0]", f"[{p['torqueConstants'][0]:.4e}, 0]",
                     f"{p['hover_velocity_command_rad_s']:+.1f}"] for p in wb["propellers"]]))

    L.append("\n## 3. Component mass budget\n")
    L.append(table(["Group", "Mass (g)", "Mass (kg)", "Share of AUW"],
                   [[k, f"{val:.2f}", f"{val / 1000:.5f}", f"{val / mb['auw_g'] * 100:.1f}%"] for k, val in mb["groups_g"].items()]
                   + [["**All-up weight**", f"**{mb['auw_g']:.2f}**", f"**{mb['auw_kg']:.5f}**", "100%"]]))
    L.append("\nPer item (positions in the body frame, metres):\n")
    L.append(table(["Item", "Group", "Mass (g)", "x", "y", "z"],
                   [[p["name"], p["group"], f"{p['mass_g']:.2f}", f"{p['position_m'][0]:+.4f}", f"{p['position_m'][1]:+.4f}",
                     f"{p['position_m'][2]:+.4f}"] for p in mb["parts"]]))
    pe, he = mb["prop_each"], mb["hoop_each"]
    L.append(f"\n- Toroidal prop (each): {pe['total_kg'] * 1000:.2f} g = loops {pe['blades_kg'] * 1000:.2f} g + hub {pe['hub_kg'] * 1000:.2f} g "
             "(PA12-CF volume estimate; replace with the CAD volume in Step 2).")
    L.append(f"- Hoop assembly (each): {he['total_kg'] * 1000:.2f} g = CF rim {he['rim_kg'] * 1000:.2f} g + TPU tread "
             f"{he['tread_kg'] * 1000:.2f} g + bearing mount {he['mount_kg'] * 1000:.2f} g.")
    L.append(f"- Frame: {mb['frame_kg'] * 1000:.1f} g from CF plate/arm volumes plus hardware.\n")

    L.append("## 4. Geometry and clearances\n")
    h = geo["hoop"]
    L.append(table(["Quantity", "Value"], [
        ["Prop radius", f"{geo['prop']['radius_m'] * 1000:.1f} mm, plane z = 0"],
        ["Hoop", f"{h['axis']}; centre at the {h['centre']}"],
        ["Rim inner / outer radius", f"{h['rim_inner_radius_m'] * 1000:.2f} / {h['rim_outer_radius_m'] * 1000:.2f} mm, width {h['rim_width_m'] * 1000:.0f} mm"],
        ["R_hoop (outer, with tread)", f"{h['outer_radius_m'] * 1000:.2f} mm, tread {h['tread_thickness_m'] * 1000:.0f} × {h['tread_width_m'] * 1000:.0f} mm"],
        ["Hoop support", h["support"]],
        ["Wheelbase x / y", f"±{geo['wheelbase']['x_m'] * 1000:.1f} / ±{geo['wheelbase']['y_m'] * 1000:.1f} mm from the body origin"],
        ["Binding limit", f"coplanar front/rear hoops need x ≥ {geo['wheelbase']['limits_m']['coplanar_hoops'] * 1000:.1f} mm"],
        ["Rest pose", f"origin {geo['rest_pose']['origin_height_m'] * 1000:.1f} mm above ground, level; CG {geo['rest_pose']['cg_height_m'] * 1000:.1f} mm above ground"],
        ["Fuselage ground clearance", f"{geo['rest_pose']['fuselage_ground_clearance_m'] * 1000:.1f} mm (lowest point: camera lens)"],
        ["Hoop roller ground clearance", f"{geo['rest_pose']['hoop_roller_ground_clearance_m'] * 1000:.1f} mm (inside the hoop, near its bottom)"],
        ["Downward camera", f"at {geo['camera']['position_m']}, clear ±{geo['camera']['clear_cone_half_angle_deg']:.1f}° (first obstruction: {geo['camera']['first_obstruction']})"],
        ["Frontal CdA (estimate)", f"{geo['frontal_cda_m2']:.4f} m²"],
    ]))
    L.append("\nCG-relative motor positions (the wheelbase as asked, metres):\n")
    L.append(table(["Motor", "dx", "dy", "dz", "horizontal"],
                   [[k, f"{d['dx_m']:+.5f}", f"{d['dy_m']:+.5f}", f"{d['dz_m']:+.5f}", f"{d['horizontal_m']:.5f}"]
                    for k, d in geo["wheelbase"]["from_cg"].items()]))
    L.append("\nVertical stack (body z, metres): " + ", ".join(f"{k} {val:+.4f}" for k, val in geo["z_levels_m"].items()) + "\n")

    L.append("## 5. Mass properties\n")
    L.append(f"CG in the body frame: ({mp['cg_body_m'][0]:+.5f}, {mp['cg_body_m'][1]:+.5f}, {mp['cg_body_m'][2]:+.5f}) m.\n")
    for key, label in (("inertia_rigid_kg_m2", "Rigid composite inertia about the CG (kg·m²)"),
                       ("inertia_flight_effective_kg_m2", "Effective flight inertia (hoops spin freely about y)")):
        L.append(f"{label}:\n")
        L.append("```\n" + "\n".join("  [" + "  ".join(f"{x:+.4e}" for x in row) + "]" for row in mp[key]) + "\n```\n")
    wbody, whoop = mp["webots_body"], mp["webots_hoop_rotating_part"]
    L.append(table(["Webots Solid", "mass (kg)", "centerOfMass (m)", "inertiaMatrix [Ixx Iyy Izz, Ixy Ixz Iyz]"], [
        ["Robot body (all but rotating hoops)", f"{wbody['mass_kg']:.5f}", str([round(x, 5) for x in wbody["centerOfMass_m"]]),
         ", ".join(f"{x:.4e}" for x in wbody["inertiaMatrix"])],
        ["Each rotating hoop (rim + tread)", f"{whoop['mass_kg']:.5f}", "[0, 0, 0]", ", ".join(f"{x:.4e}" for x in whoop["inertiaMatrix"])],
    ]))
    L.append(f"\nHoop joint: {whoop['joint']}.\n")

    L.append("## 6. Propulsion and Webots `Propeller` parameters\n")
    ob, to = pr["open_baseline"], pr["toroidal"]
    L.append("Static model: T = kT·ω², Q = kQ·ω², with kT = Ct·ρ·D⁴/(4π²) and kQ = Cp·ρ·D⁵/(8π³) (ω in rad/s).\n")
    L.append(table(["", "Ct", "Cp", "Figure of merit"], [
        ["Open 5-inch tri-blade baseline", ob["ct"], ob["cp"], ob["figure_of_merit"]],
        ["Toroidal (Ct × 0.88, Cp unchanged)", to["ct"], to["cp"], to["figure_of_merit"]],
    ]))
    L.append("")
    nat = pr["natural_full_throttle"]
    L.append(table(["Parameter", "Value"], [
        ["kT", f"{pr['kT_N_per_rad_s2']:.5e} N/(rad/s)²"],
        ["kQ", f"{pr['kQ_Nm_per_rad_s2']:.5e} N·m/(rad/s)²"],
        ["kQ/kT (yaw moment arm)", f"{pr['kQ_over_kT_m']:.5f} m"],
        ["Max thrust per motor (TWR 2.6)", f"{pr['thrust_max_per_motor_n']:.4f} N"],
        ["**maxVelocity**", f"**{pr['maxVelocity_rad_s']:.2f} rad/s** ({pr['maxVelocity_rpm']:.0f} rpm)"],
        ["Hover thrust per motor", f"{pr['thrust_hover_per_motor_n']:.4f} N"],
        ["Hover speed", f"{pr['hover_omega_rad_s']:.2f} rad/s ({pr['hover_rpm']:.0f} rpm)"],
        ["Hover throttle", f"{pr['hover_throttle_thrust_normalized'] * 100:.2f}% thrust-normalized, {pr['hover_throttle_speed_normalized'] * 100:.2f}% speed-normalized"],
        ["Natural full throttle on 4S (no cap)", f"{nat['omega_rad_s']:.0f} rad/s, TWR {nat['twr']:.2f}, {nat['motor_current_a']:.1f} A/motor"],
        ["Cap as an ESC output limit", f"{nat['output_limit_equivalent'] * 100:.0f}% of natural top speed"],
        ["Webots RotationalMotor maxTorque", f"{wb['propellers'][0]['device']['maxTorque']:.0e} (non-physical on purpose: Webots spin-up = min(acceleration, maxTorque / 1 kg·m²) with no helix Physics; physical peak torque {wb['physical_peak_motor_torque_nm']:.4f} N·m)"],
        ["Webots RotationalMotor acceleration", f"{wb['propellers'][0]['device']['acceleration']:.0f} rad/s² (from rotor inertia {pr['motor_model']['rotor_inertia_kg_m2']:.3e} kg·m²)"],
    ]))
    L.append("\nThrottle options (see conflict C1):\n")
    L.append(table(["Option", "TWR", "maxVelocity (rad/s)", "Hover, thrust-normalized", "Hover, speed-normalized"],
                   [[k, d["twr"], d["maxVelocity_rad_s"], f"{d['hover_throttle_thrust_normalized'] * 100:.1f}%",
                     f"{d['hover_throttle_speed_normalized'] * 100:.1f}%"] for k, d in pr["throttle_alternatives"].items()]))
    L.append("\nMixer about the CG ([F, τx, τy, τz] = A·[T1, T2, T3, T4]):\n")
    L.append("```\nA =\n" + "\n".join("  [" + "  ".join(f"{x:+.5f}" for x in row) + "]" for row in s["mixer"]["allocation"])
             + "\nA⁻¹ =\n" + "\n".join("  [" + "  ".join(f"{x:+.4f}" for x in row) + "]" for row in s["mixer"]["allocation_inverse"]) + "\n```\n")

    L.append("## 7. Electrical and endurance (model estimates)\n")
    L.append(table(["Point", "Motor current (A)", "Battery power (W)", "Battery current (A)", "Note"], [
        ["Hover", el["hover"]["motor_current_a"], el["hover"]["battery_power_w"], el["hover"]["battery_current_a"],
         f"{el['hover']['endurance_min_estimate']:.1f} min on {el['energy_usable_wh']:.1f} Wh usable"],
        ["100% (maxVelocity)", el["max_throttle"]["motor_current_a"], el["max_throttle"]["battery_power_w"],
         el["max_throttle"]["battery_current_a"], f"{el['max_throttle']['battery_c_rate']:.1f} C"],
    ]))
    L.append("")

    L.append("## 8. Ground physics (Option A, thrust-driven rolling)\n")
    L.append("Force balance at constant speed, with thrust T tilted forward by θ and lift fraction λ = T·cosθ / W:\n")
    L.append("```\nhorizontal:  T·sinθ = Crr·N + D(v) + m·a\nvertical:    N = W − T·cosθ = (1 − λ)·W\n"
             "=> tanθ = [Crr·(1 − λ)·W + D(v) + m·a] / (λ·W)\n"
             "steady, low speed:  θ = atan(Crr·(1 − λ) / λ)\n```\n")
    L.append(f"**Locked operating point** (λ = {lock['lift_fraction'] * 100:.1f}%, Crr = {gr['crr']}): thrust tilt **θ = {lock['tilt_deg']:.4f}°**, "
             f"total thrust {lock['thrust_total_n']:.4f} N ({lock['thrust_per_motor_n']:.4f} N/motor, ω = {lock['omega_rad_s']:.1f} rad/s), "
             f"**throttle {lock['throttle_thrust_normalized'] * 100:.2f}% thrust-normalized / {lock['throttle_speed_normalized'] * 100:.2f}% speed-normalized**, "
             f"normal force {lock['normal_force_n']:.4f} N, rolling resistance {lock['rolling_resistance_n']:.4f} N. "
             f"A bisection root of the force balance gives {gr['locked_numeric_root_tilt_deg']:.6f}°.\n")
    L.append(f"This tilt only balances rolling resistance. Any drag, slope or acceleration needs more:\n")
    L.append(table(["λ", "speed (m/s)", "accel (m/s²)", "tilt θ (°)", "throttle (thrust-norm.)", "throttle (speed-norm.)", "N (N)"],
                   [[r["lift_fraction"], r["speed_m_s"], r["accel_m_s2"], f"{r['tilt_deg']:.3f}",
                     f"{r['throttle_thrust_normalized'] * 100:.2f}%", f"{r['throttle_speed_normalized'] * 100:.1f}%",
                     f"{r['normal_force_n']:.3f}"] for r in gr["tilt_table"]]))
    b = gr["bounce"]
    L.append(f"\n**No bouncing:** with λ = {lock['lift_fraction']}, both hoop pairs stay loaded (front {gr['normal_loads_locked_n']['front_pair']:.3f} N, "
             f"rear {gr['normal_loads_locked_n']['rear_pair']:.3f} N). Gravity holding the hoops down drops to {b['effective_gravity_m_s2']:.3f} m/s². "
             f"Example: a {b['example']['bump_height_m'] * 1000:.0f} mm bump at {b['example']['speed_m_s']} m/s launches a rigid hoop at "
             f"{b['example']['vertical_velocity_m_s']:.3f} m/s, giving a {b['example']['hop_height_m'] * 1000:.1f} mm hop "
             f"(vs {b['example']['hop_height_unassisted_m'] * 1000:.1f} mm with no lift assist). The TPU tread absorbs part of this.\n")
    L.append("Built-in ground pitch options for conflict C3 (staggered hoop centres; all four hoops touch, frame rests nose-down):\n")
    keys = list(gr["design_ground_pitch_options"][0].keys())
    L.append(table(["ground pitch (°)", "hoop centre offset (mm)", "rim inner radius needed (mm)",
                    "accel from rest, λ 0.25", "top speed, λ 0.25 (m/s)", "accel from rest, λ 0.30", "top speed, λ 0.30 (m/s)"],
                   [[r[keys[0]], f"±{r[keys[1]] * 1000:.1f}", f"{r[keys[2]] * 1000:.2f}", f"{r[keys[3]]:.3f}", f"{r[keys[4]]:.2f}",
                     f"{r[keys[5]]:.3f}", f"{r[keys[6]]:.2f}"] for r in gr["design_ground_pitch_options"]]))
    y = gr["yaw_on_ground"]
    L.append(f"\n**Steering on the ground:** max prop yaw torque at λ = {lock['lift_fraction']} is {y['max_yaw_torque_at_locked_lift_nm'] * 1000:.1f} mN·m, "
             f"but scrubbing the hoops sideways takes about {y['lateral_scrub_moment_at_locked_lift_nm'] * 1000:.0f} mN·m (μ = {y['mu_lateral']}). "
             f"Turning in place needs λ ≈ {y['lift_fraction_needed_to_skid_turn'] * 100:.0f}%.\n")

    L.append("## 9. Conflicts and decisions\n")
    for cf in s["conflicts_and_decisions"]:
        L.append(f"- **{cf['id']}: {cf['topic']}.** {cf['finding']} *Locked:* {cf['locked']}. *Options:* {cf['alternatives']}.")
    L.append("")

    L.append("## 10. Checks\n")
    L.append(table(["Check", "Result", "Detail"], [[c["check"], "PASS" if c["pass"] else "FAIL", c["detail"]] for c in s["checks"]]))
    L.append("")

    L.append("## 11. Verification\n")
    ver = s.get("verification")
    if not ver:
        L.append("Not run yet. Run `python3 analysis/verify_step1.py`, then re-run this script.\n")
    else:
        L.append(f"From `analysis/step1_verification.json` ({ver.get('date', '')}, Webots {ver.get('webots_version', '?')}):\n")
        L.append(table(["Test", "Expected", "Measured", "Error", "Result"],
                       [[t["name"], t["expected"], t["measured"], t.get("error", ""), "PASS" if t["pass"] else "FAIL"]
                        for t in ver["tests"]]))
        L.append("")

    L.append("## 12. Inputs (assumptions and sources)\n")
    L.append(table(["Input", "Value", "Unit", "Source"],
                   [[k, str(d["value"]), d["unit"], d["source"]] for k, d in s["inputs"].items()]))
    L.append("\n## 13. Regenerate\n")
    L.append("```\npython3 docs/derive_specs.py\npython3 analysis/verify_step1.py\npython3 docs/derive_specs.py\n```\n")
    return "\n".join(L)


def main():
    specs = derive()
    (DOCS / "specs.json").write_text(json.dumps(specs, indent=2) + "\n")
    (DOCS / "specs.md").write_text(render_md(specs))
    failed = [c for c in specs["checks"] if not c["pass"]]
    print(f"AUW {specs['mass_budget']['auw_g']:.2f} g | kT {specs['propulsion']['kT_N_per_rad_s2']:.4e} | "
          f"kQ {specs['propulsion']['kQ_Nm_per_rad_s2']:.4e} | maxVelocity {specs['propulsion']['maxVelocity_rad_s']:.1f} rad/s | "
          f"hover {specs['propulsion']['hover_omega_rad_s']:.1f} rad/s | rolling tilt "
          f"{specs['ground']['locked_operating_point']['tilt_deg']:.4f} deg")
    print(f"checks: {len(specs['checks']) - len(failed)}/{len(specs['checks'])} pass" + (f"; FAILED: {[c['check'] for c in failed]}" if failed else ""))


if __name__ == "__main__":
    main()
