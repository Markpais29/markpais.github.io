#!/usr/bin/env python3
"""Engineering baseline and physics derivations (Step 1, revised at Step 2).

Hybrid air-ground drone: 5-inch quad, 3-blade closed-loop toroidal props,
4 passive free-spinning spokeless rolling hoops (Option A: thrust-driven rolling).

Single source of truth for physical parameters. Writes
  docs/specs.json  (machine-readable, imported by cad/generate_parts.py and Webots scripts)
  docs/specs.md    (human-readable, same numbers)

Every input below is an assumption or a user decision with a stated source.
Every other number is computed from them. Regenerate:

  python3 docs/derive_specs.py      # derive + write specs
  python3 analysis/verify_step1.py  # independent checks + Webots tests
  python3 cad/generate_parts.py     # CAD meshes + CAD cross-checks
  python3 docs/derive_specs.py      # re-render specs.md with verification + CAD results

Conventions (PROJECT_STATE.md section 4): world ENU, body FLU (x fwd, y left,
z up), SI units, body origin = centroid of the 4 rotor hub centres.
"""
from __future__ import annotations

import hashlib
import json
import math
from datetime import date
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
VERIFICATION_FILE = ROOT / "analysis" / "step1_verification.json"
CAD_FILE = ROOT / "cad" / "cad_properties.json"
SPEC_VERSION = "1.2.0"


# ----------------------------------------------------------------------------
# Inputs: (value, unit, source). "user" = given by the user.
# ----------------------------------------------------------------------------
INPUTS = {
    # environment
    "g": (9.81, "m/s^2", "Webots WorldInfo default; used in every test world"),
    "rho_air": (1.225, "kg/m^3", "ISA sea level, 15 C"),
    # user decisions (Step 1 sign-off)
    "twr_target": (2.6, "-", "user decision D1: TWR 2.6 at 100% throttle (hover 38.5% thrust-normalized)"),
    "ground_pitch_deg": (8.0, "deg", "user decision D3: staggered rotor modules, frame rests 8 deg nose-down on all 4 hoops"),
    # propeller (toroidal, closed-loop, 3 blades)
    "prop_radius": (0.0635, "m", "user (2.5 in)"),
    "prop_blades": (3, "-", "user"),
    "prop_density": (1150.0, "kg/m^3", "PA12-CF printed, typical datasheet 1.10-1.20 g/cm^3"),
    "prop_hub_r_out": (0.009, "m", "hub outer radius"),
    "prop_hub_r_in": (0.0025, "m", "M5 shaft bore"),
    "prop_hub_height": (0.0105, "m", "user (Step 3 prep): hub extended 1.5 mm downward (9 -> 10.5 mm) so the loops clear the bell by ~1.9 mm"),
    "prop_hub_center_z": (-0.00075, "m", "hub centre below the blade plane (top stays at +4.5 mm, bottom moves to -6.0 mm)"),
    "prop_pitch": (0.1092, "m", "4.3 in, typical 5-inch tri-blade pitch; assumed for the toroidal loop"),
    "prop_loop_width": (0.016, "m", "Step 2 CAD: tangential spacing between the loop's two legs"),
    "prop_loop_leg_stagger": (0.003, "m", "Step 2 CAD: leading leg this much higher than trailing leg"),
    "prop_chord_root": (0.005, "m", "Step 2 CAD: chord where the loop leaves the hub (bell clearance)"),
    "prop_chord_main": (0.009, "m", "Step 2 CAD: chord outboard of the taper radius"),
    "prop_chord_taper_radius": (0.025, "m", "Step 2 CAD: chord reaches its main value here"),
    "prop_loop_thickness": (0.0012, "m", "mean section thickness for printed PA12-CF"),
    "prop_sweep_deg": (12.0, "deg", "Step 2 CAD: loop sweep-back at the tip"),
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
    "motor_hole_spacing": (0.016, "m", "2207 mount pattern 16 x 16 mm, M3"),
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
    "stack_hole_spacing": (0.0305, "m", "30.5 x 30.5 mm M3 stack"),
    "rx_mass": (0.0025, "kg", "ELRS nano receiver + antenna"),
    "camera_mass": (0.0045, "kg", "19 mm micro camera, downward (needed for the visibility requirement; not in the user's list)"),
    "camera_size": (0.019, "m", "19 mm cube"),
    "camera_lens_protrusion": (0.0025, "m", "lens below the bottom plate"),
    "wiring_mass": (0.014, "kg", "XT60, capacitor, leads, battery strap"),
    "avionics_power_w": (3.0, "W", "FC 1.0 + RX 0.3 + camera 1.0 + ESC idle 0.7"),
    # frame (carbon fibre)
    "cf_density": (1550.0, "kg/m^3", "carbon-fibre/epoxy laminate"),
    "arm_width": (0.014, "m", "typical 5-inch arm"),
    "arm_thickness": (0.005, "m", "typical 5-inch arm"),
    "arm_r_inner": (0.020, "m", "arm starts inside the centre plate"),
    "arm_pad_inboard": (0.012, "m", "inclined arm segment ends this far inboard of the motor axis"),
    "arm_pad_size": (0.024, "m", "Step 2 CAD: level square motor pad, body-axis aligned, carries the 16 x 16 mm pattern"),
    "center_plate": ((0.095, 0.046, 0.005), "m", "centre plate (arms bonded to it)"),
    "top_plate": ((0.095, 0.040, 0.002), "m", "top plate"),
    "standoff_height": (0.025, "m", "centre-plate top to top-plate bottom"),
    "standoff_radius": (0.0025, "m", "M3 aluminium standoff, 5 mm hex approximated as round"),
    "frame_hardware_mass": (0.012, "kg", "standoffs, screws, nuts"),
    "stack_gap": (0.004, "m", "grommet gap between boards"),
    # hoop (spokeless channel rim + crowned tread), user decision D2
    "prop_tip_clearance_min": (0.008, "m", "user: hoop must clear prop tips by >= 8 mm"),
    "rim_radial_thickness": (0.0015, "m", "CF channel base (rim inner face to tread seat)"),
    "rim_width": (0.008, "m", "rim width along body y"),
    "rim_wall_thickness": (0.0008, "m", "Step 2 CAD: channel side walls"),
    "rim_wall_height": (0.0008, "m", "Step 2 CAD: channel walls stand this far above the tread seat"),
    "race_groove_width": (0.0036, "m", "Step 2 CAD: inner race track width at the surface (45 deg flanks; 2.6 mm floor fits the 2.5 mm roller)"),
    "race_groove_depth": (0.0005, "m", "Step 2 CAD: inner race track depth"),
    "tread_thickness": (0.002, "m", "user: 2 mm TPU tread (seat to crown)"),
    "tread_crown": (0.0008, "m", "Step 2 CAD: crown drop from centre to edge (low lateral scrub, user decision D4)"),
    "tpu_density": (1210.0, "kg/m^3", "TPU 95A"),
    # rotor cradle (non-rotating roller-guide mount) and rollers
    "cradle_density": (1150.0, "kg/m^3", "PA12-CF printed"),
    "cradle_mass": (0.003, "kg", "allowance; the CAD volume is reported as a cross-check"),
    "cradle_plate_size": (0.022, "m", "square plate under the arm, carries the 16 x 16 motor screws"),
    "cradle_plate_thickness": (0.003, "m", "Step 2 CAD"),
    "cradle_leg_size": ((0.003, 0.005), "m", "Step 2 CAD: leg section (along y, along z)"),
    "cradle_web_gap": (0.001, "m", "Step 2 CAD: gap between rim side face and cradle web"),
    "cradle_web_width": (0.006, "m", "Step 2 CAD: web width (tangential)"),
    "cradle_web_margin": (0.0015, "m", "Step 2 CAD: web material beyond the outer pin"),
    "roller_station_angle_deg": (62.0, "deg", "Step 2 CAD: pinch-roller stations at +/-62 deg from bottom dead centre "
                                               "(keeps the keepers >= 25 mm above ground in the 8 deg stance)"),
    "roller_radius": (0.0025, "m", "MR52ZZ bearing, OD 5 mm"),
    "roller_width": (0.0025, "m", "MR52ZZ bearing width"),
    "roller_bore": (0.002, "m", "MR52ZZ bore = M2 pin"),
    "roller_clearance": (0.0001, "m", "running clearance roller-to-race and roller-to-tread"),
    "roller_set_mass": (0.0016, "kg", "4x MR52ZZ (0.2 g) + 4x M2 steel pins (0.2 g) per hoop"),
    "hoop_mass_fraction_max": (0.15, "-", "user: hoop assemblies < 15% of AUW"),
    # layout requirements
    "hoop_gap_min": (0.010, "m", "gap between coplanar front/rear hoops"),
    "prop_gap_min": (0.010, "m", "gap between adjacent prop discs"),
    "ground_clearance_min": (0.025, "m", "user"),
    "camera_half_fov_required_deg": (60.0, "deg", "assumed 120 deg downward FOV"),
    # ground physics
    "crr": (0.02, "-", "user: flat asphalt"),
    "lift_fraction_range": ((0.25, 0.30), "-", "user: hover-assist lift while rolling"),
    "lift_fraction_locked": (0.275, "-", "midpoint of user range"),
    "mu_lateral_tread": (0.5, "-", "user decision D4: low-friction crowned TPU tread; typical hard TPU on asphalt 0.4-0.6"),
    "cornering_stiffness_per_n": (7.0, "1/rad", "assumed lateral force per unit load per rad of slip for the crowned TPU tread"),
    "hop_throttle_range": ((0.65, 0.75), "-", "user decision D4: micro-hop pulse, thrust-normalized throttle"),
    "hop_pulse_s": (0.10, "s", "assumed micro-hop pulse length"),
    "hop_coast_lift_fraction": (0.80, "-", "assumed thrust (fraction of weight) held after the pulse while yawing"),
    "hoop_bearing_damping": (0.0008, "N*m*s/rad", "user (Step 3): passive hoop HingeJoint dampingConstant"),
    "hoop_bearing_damping_realistic": (2.0e-6, "N*m*s/rad", "estimate for a low-friction roller-supported rim (keeps bearing drag < 5% of push at 4.9 m/s)"),
    # Webots contact and world (Step 3)
    "webots_basic_time_step_ms": (4, "ms", "user (Step 3): 250 Hz physics"),
    "webots_spawn_preload": (0.00005, "m", "Webots test: an exactly tangent spawn picks up front and rear contacts one step apart "
                                          "(0.07 deg kick); spawning 0.05 mm low makes all 4 contacts start together"),
    "tread_bounce": (0.02, "-", "user (Step 3)"),
    "tread_soft_cfm": (0.0001, "-", "user (Step 3)"),
    "body_ground_friction": (0.6, "-", "CF/PA12 on asphalt, typical"),
    "camera_resolution": ((640, 480), "px", "user (Step 3)"),
    "camera_fov_deg": (120.0, "deg", "horizontal FOV, matches the 120 deg clear-cone requirement"),
    "arena_track_length": (35.0, "m", "user (Step 3)"),
    "arena_track_width": (1.5, "m", "assumed: equals the barrier length so the barrier spans the track"),
    "arena_marker_spacing": (2.0, "m", "user (Step 3)"),
    "arena_start_x": (0.0, "m", "drone spawn x (track runs from x = -2.5 to +32.5)"),
    "arena_barrier_x": (10.0, "m", "user (Step 3)"),
    "arena_barrier_size": ((0.20, 1.5, 0.45), "m", "user (Step 3): 0.45 m tall x 1.5 m long (across the track); 0.20 m thick assumed"),
    "cd_body": (1.05, "-", "bluff box"),
    "cd_hoop_edge": (1.2, "-", "thin flat band edge-on"),
    "cd_motor": (1.0, "-", "short cylinder"),
    "rear_hoop_shielding": (0.5, "-", "rear hoops in the front hoops' wake"),
    "bump_height": (0.005, "m", "example road bump"),
    "bump_speed": (2.0, "m/s", "example speed over the bump"),
}


def v(key):
    return INPUTS[key][0]


# ----------------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------------
def rotz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def roty(a):
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def box_inertia(m, size):
    lx, ly, lz = size
    return np.diag([m * (ly**2 + lz**2) / 12, m * (lx**2 + lz**2) / 12, m * (lx**2 + ly**2) / 12])


def tube_inertia(m, r_in, r_out, h, axis):
    i_ax = m * (r_in**2 + r_out**2) / 2
    i_tr = m * (3 * (r_in**2 + r_out**2) + h**2) / 12
    return np.diag({"x": [i_ax, i_tr, i_tr], "y": [i_tr, i_ax, i_tr], "z": [i_tr, i_tr, i_ax]}[axis])


def radial_blades_inertia(m, r1, r2):
    iz = m * (r2**3 - r1**3) / (3 * (r2 - r1))
    return np.diag([iz / 2, iz / 2, iz])


def poly_moment(poly, m, n):
    """Integral of x^m y^n over a simple polygon (Green's theorem, exact Gauss-Legendre)."""
    t, w = np.polynomial.legendre.leggauss(8)
    t, w = (t + 1) / 2, w / 2
    total = 0.0
    p = np.asarray(poly, float)
    for (x0, y0), (x1, y1) in zip(p, np.roll(p, -1, axis=0)):
        x, y = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        total += np.sum(w * x ** (m + 1) / (m + 1) * y**n) * (y1 - y0)
    return total


def ccw(poly):
    return poly if poly_moment(poly, 0, 0) > 0 else poly[::-1]


def revolved_properties(poly, density):
    """Solid of revolution of polygon (rho, w) about the w axis: mass, inertias, centroid."""
    vol = 2 * math.pi * poly_moment(poly, 1, 0)
    mass = density * vol
    i_axis = 2 * math.pi * density * poly_moment(poly, 3, 0)
    w2 = 2 * math.pi * density * poly_moment(poly, 1, 2)
    w_c = 2 * math.pi * density * poly_moment(poly, 1, 1) / mass
    return {"volume_m3": vol, "mass_kg": mass, "i_axis": i_axis, "i_diam": i_axis / 2 + w2 - mass * w_c**2,
            "area_m2": poly_moment(poly, 0, 0), "w_centroid_m": w_c}


class Part:
    def __init__(self, name, group, mass, pos, inertia, shape, rotates_with_hoop=False, fuselage=False, rotor=None):
        self.name, self.group, self.mass = name, group, float(mass)
        self.pos = np.array(pos, dtype=float)
        self.inertia = np.array(inertia, dtype=float)
        self.shape = shape
        self.rotates_with_hoop = rotates_with_hoop
        self.fuselage = fuselage
        self.rotor = rotor


def composite(parts):
    m = sum(p.mass for p in parts)
    cg = sum(p.mass * p.pos for p in parts) / m
    inertia = np.zeros((3, 3))
    for p in parts:
        d = p.pos - cg
        inertia += p.inertia + p.mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, cg, inertia


def webots_inertia(i):
    return [i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]]


def box_corners(center, size, R=None):
    c = np.array([[sx, sy, sz] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)]) * np.array(size)
    if R is not None:
        c = c @ np.asarray(R).T
    return c + np.asarray(center)


# ----------------------------------------------------------------------------
# Motor / propeller model
# ----------------------------------------------------------------------------
def omega_at_voltage(v_motor, kq, kv_rad, rm, i0):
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


def hoop_profiles():
    """Cross-sections (rho = radius from the hoop axis, w = along the hoop axis), metres."""
    r_in = v("prop_radius") + v("prop_tip_clearance_min")
    r_seat = r_in + v("rim_radial_thickness")
    r_wall = r_seat + v("rim_wall_height")
    r_out = r_seat + v("tread_thickness")
    b2, tw = v("rim_width") / 2, v("rim_wall_thickness")
    gw2, gd = v("race_groove_width") / 2, v("race_groove_depth")
    rim = [(r_in, -b2), (r_in, -gw2), (r_in + gd, -gw2 + gd), (r_in + gd, gw2 - gd), (r_in, gw2), (r_in, b2),
           (r_wall, b2), (r_wall, b2 - tw), (r_seat, b2 - tw), (r_seat, -b2 + tw), (r_wall, -b2 + tw), (r_wall, -b2)]
    hw = b2 - tw
    edge = r_out - v("tread_crown")
    crown = [(r_out - v("tread_crown") * (w / hw) ** 2, w) for w in np.linspace(hw, -hw, 33)]
    tread = [(r_seat, -hw), (r_seat, hw), (edge, hw)] + crown[1:-1] + [(edge, -hw)]
    return {"r_rim_inner": r_in, "r_groove_floor": r_in + gd, "r_seat": r_seat, "r_wall_top": r_wall,
            "r_tread_edge": edge, "r_hoop": r_out, "rim": ccw(rim), "tread": ccw(tread)}


def derive():
    g, rho = v("g"), v("rho_air")
    r_p = v("prop_radius")
    D = 2 * r_p
    th_g = math.radians(v("ground_pitch_deg"))
    checks = []

    def check(name, ok, detail):
        checks.append({"check": name, "pass": bool(ok), "detail": detail})

    # ------------------------------------------------------------------ prop mass (analytic estimate; CAD cross-checks)
    W_loop, t_sec = v("prop_loop_width"), v("prop_loop_thickness")
    r_hub = v("prop_hub_r_out")
    u_tip = r_p - W_loop / 2 - t_sec / 2
    u_exit = math.sqrt(max(r_hub**2 - (W_loop / 2) ** 2, 0.0))
    us = np.linspace(u_exit, u_tip, 400)
    rr = np.hypot(us, W_loop / 2)
    chord = np.clip(v("prop_chord_root") + (v("prop_chord_main") - v("prop_chord_root"))
                    * (rr - r_hub) / (v("prop_chord_taper_radius") - r_hub), v("prop_chord_root"), v("prop_chord_main"))
    leg_vol = np.trapezoid(math.pi / 4 * chord * t_sec, us)
    tip_vol = math.pi / 4 * v("prop_chord_main") * t_sec * math.pi * W_loop / 2
    vol_blades = v("prop_blades") * (2 * leg_vol + tip_vol)
    vol_hub = math.pi * (r_hub**2 - v("prop_hub_r_in") ** 2) * v("prop_hub_height")
    m_blades = vol_blades * v("prop_density")
    m_hub = vol_hub * v("prop_density")
    m_prop = m_blades + m_hub

    # ------------------------------------------------------------------ hoop profiles and exact revolved masses
    hp = hoop_profiles()
    rim_props = revolved_properties(hp["rim"], v("cf_density"))
    tread_props = revolved_properties(hp["tread"], v("tpu_density"))
    r_rim_in, r_hoop = hp["r_rim_inner"], hp["r_hoop"]
    m_rim, m_tread = rim_props["mass_kg"], tread_props["mass_kg"]
    m_hoop_mount = v("cradle_mass") + v("roller_set_mass")
    m_hoop_assembly = m_rim + m_tread + m_hoop_mount

    # ------------------------------------------------------------------ wheelbase and stagger
    x_req_hoops = r_hoop + v("hoop_gap_min") / 2
    x_req_props = r_p + v("prop_gap_min") / 2
    x_req_cross = (r_hoop + r_p + 0.005) / 2
    X = Y = math.ceil(round(max(x_req_hoops, x_req_props, x_req_cross) / 0.0005, 6)) * 0.0005
    delta = X * math.tan(th_g)  # front rotor modules +delta, rear -delta (body z)
    motor_radius_from_center = math.hypot(X, Y)

    # ------------------------------------------------------------------ vertical stack (relative to each hub)
    rel_bell_top = v("prop_hub_center_z") - v("prop_hub_height") / 2
    rel_arm_top = rel_bell_top - v("motor_height")
    rel_arm_center = rel_arm_top - v("arm_thickness") / 2
    rel_arm_bottom = rel_arm_top - v("arm_thickness")
    rel_motor_center = (rel_arm_top + rel_bell_top) / 2
    rel_cradle_bottom = rel_arm_bottom - v("cradle_plate_thickness")
    # centre section sits at the mean pad level
    z_cp = rel_arm_center
    z_cp_top, z_cp_bottom = z_cp + v("center_plate")[2] / 2, z_cp - v("center_plate")[2] / 2
    esc_h, fc_h = v("esc_size")[2], v("fc_size")[2]
    z_esc = z_cp_top + v("stack_gap") + esc_h / 2
    z_fc = z_esc + esc_h / 2 + v("stack_gap") + fc_h / 2
    z_top_plate_bottom = z_cp_top + v("standoff_height")
    z_top_plate = z_top_plate_bottom + v("top_plate")[2] / 2
    z_batt = z_top_plate_bottom + v("top_plate")[2] + v("batt_size")[2] / 2
    cam = v("camera_size")
    z_cam_lens = z_cp_bottom - v("camera_lens_protrusion")
    cam_x = v("esc_size")[0] / 2 + 0.002 + cam / 2
    z_cam = z_cam_lens + cam / 2
    check("stack fits under top plate", z_fc + fc_h / 2 < z_top_plate_bottom,
          f"FC top {z_fc + fc_h / 2:.4f} m < top plate bottom {z_top_plate_bottom:.4f} m")

    # roller stations (relative to each hub, in the hoop plane; +x = forward)
    gam = math.radians(v("roller_station_angle_deg"))
    rho_in_roll = hp["r_groove_floor"] - v("roller_clearance") - v("roller_radius")
    rho_out_roll = r_hoop + v("roller_clearance") + v("roller_radius")

    # ------------------------------------------------------------------ parts list
    motors = [  # user numbering and spin (+1 = CCW seen from above = +z); z = module stagger
        ("M1", "front-right", +X, -Y, +delta, +1),
        ("M2", "rear-right", -X, -Y, -delta, -1),
        ("M3", "rear-left", -X, +Y, -delta, +1),
        ("M4", "front-left", +X, +Y, +delta, -1),
    ]
    parts = []
    cf = v("cf_density")
    aw, at = v("arm_width"), v("arm_thickness")
    pad = v("arm_pad_size")
    arm_geom = {}
    for name, _, mx, my, mz, _ in motors:
        psi = math.atan2(my, mx)
        rz = rotz(psi)
        r0, r1 = v("arm_r_inner"), motor_radius_from_center - v("arm_pad_inboard")
        rise = mz  # pad level relative to the centre section
        inc_len = math.hypot(r1 - r0, rise)
        alpha = math.atan2(rise, r1 - r0)
        R_inc = rz @ roty(-alpha)
        c_inc = np.array([(r0 + r1) / 2 * math.cos(psi), (r0 + r1) / 2 * math.sin(psi), z_cp + rise / 2])
        m_inc = inc_len * aw * at * cf
        parts.append(Part(f"arm {name} (inclined)", "frame", m_inc, c_inc,
                          R_inc @ box_inertia(m_inc, (inc_len, aw, at)) @ R_inc.T,
                          {"type": "box", "size": [inc_len, aw, at], "R": R_inc.tolist()}, fuselage=True))
        c_pad = np.array([mx, my, mz + rel_arm_center])
        m_pad = pad * pad * at * cf
        parts.append(Part(f"arm {name} (motor pad)", "frame", m_pad, c_pad, box_inertia(m_pad, (pad, pad, at)),
                          {"type": "box", "size": [pad, pad, at]}, fuselage=True))
        arm_geom[name] = {"yaw_rad": psi, "incline_rad": alpha, "inclined_length_m": inc_len, "inclined_centre_m": c_inc.tolist(),
                          "inclined_R": R_inc.tolist(), "pad_size_m": [pad, pad, at], "pad_centre_m": c_pad.tolist()}
    cp = v("center_plate")
    m_cp = cp[0] * cp[1] * cp[2] * cf
    parts.append(Part("centre plate", "frame", m_cp, (0, 0, z_cp), box_inertia(m_cp, cp),
                      {"type": "box", "size": list(cp)}, fuselage=True))
    tp = v("top_plate")
    m_tp = tp[0] * tp[1] * tp[2] * cf
    parts.append(Part("top plate", "frame", m_tp, (0, 0, z_top_plate), box_inertia(m_tp, tp),
                      {"type": "box", "size": list(tp)}, fuselage=True))
    parts.append(Part("standoffs + hardware", "frame", v("frame_hardware_mass"), (0, 0, (z_cp_top + z_top_plate_bottom) / 2),
                      np.zeros((3, 3)), {"type": "point"}, fuselage=True))
    parts.append(Part("4-in-1 ESC", "electronics", v("esc_mass"), (0, 0, z_esc), box_inertia(v("esc_mass"), v("esc_size")),
                      {"type": "box", "size": list(v("esc_size"))}, fuselage=True))
    parts.append(Part("flight controller", "electronics", v("fc_mass"), (0, 0, z_fc), box_inertia(v("fc_mass"), v("fc_size")),
                      {"type": "box", "size": list(v("fc_size"))}, fuselage=True))
    parts.append(Part("receiver", "electronics", v("rx_mass"), (-cam_x, 0, z_esc), np.zeros((3, 3)), {"type": "point"}, fuselage=True))
    parts.append(Part("downward camera", "electronics", v("camera_mass"), (cam_x, 0, z_cam),
                      box_inertia(v("camera_mass"), (cam, cam, cam)), {"type": "box", "size": [cam, cam, cam]}, fuselage=True))
    parts.append(Part("wiring, XT60, cap, strap", "electronics", v("wiring_mass"), (0, 0, z_esc), np.zeros((3, 3)),
                      {"type": "point"}, fuselage=True))
    bs = v("batt_size")
    parts.append(Part("battery 4S 1500 mAh", "battery", v("batt_mass"), (0, 0, z_batt), box_inertia(v("batt_mass"), bs),
                      {"type": "box", "size": list(bs)}, fuselage=True))
    r_bell = v("motor_bell_diameter") / 2
    for name, _, mx, my, mz, _ in motors:
        hub = np.array([mx, my, mz])
        out = 1.0 if my > 0 else -1.0
        parts.append(Part(f"motor {name}", "motors", v("motor_mass"), hub + [0, 0, rel_motor_center],
                          tube_inertia(v("motor_mass"), 0, r_bell, v("motor_height"), "z"),
                          {"type": "cylinder", "r_in": 0, "r_out": r_bell, "h": v("motor_height"), "axis": "z"}, rotor=name))
        parts.append(Part(f"prop {name} loops", "props", m_blades, hub, radial_blades_inertia(m_blades, r_hub, r_p),
                          {"type": "radial", "r1": r_hub, "r2": r_p}, rotor=name))
        parts.append(Part(f"prop {name} hub", "props", m_hub, hub + [0, 0, v("prop_hub_center_z")],
                          tube_inertia(m_hub, v("prop_hub_r_in"), r_hub, v("prop_hub_height"), "z"),
                          {"type": "cylinder", "r_in": v("prop_hub_r_in"), "r_out": r_hub, "h": v("prop_hub_height"), "axis": "z"},
                          rotor=name))
        parts.append(Part(f"hoop {name} CF channel rim", "hoops", m_rim, hub,
                          np.diag([rim_props["i_diam"], rim_props["i_axis"], rim_props["i_diam"]]),
                          {"type": "revolved", "poly": [list(p) for p in hp["rim"]], "axis": "y"}, rotates_with_hoop=True, rotor=name))
        parts.append(Part(f"hoop {name} TPU tread", "hoops", m_tread, hub,
                          np.diag([tread_props["i_diam"], tread_props["i_axis"], tread_props["i_diam"]]),
                          {"type": "revolved", "poly": [list(p) for p in hp["tread"]], "axis": "y"}, rotates_with_hoop=True, rotor=name))
        parts.append(Part(f"hoop {name} rotor cradle", "hoops", v("cradle_mass"),
                          hub + [0, out * 0.0045, (rel_arm_bottom + rel_cradle_bottom) / 2 - 0.006], np.zeros((3, 3)),
                          {"type": "point"}, rotor=name))
        for sx in (-1, 1):
            for rho_r, lab in ((rho_in_roll, "support"), (rho_out_roll, "keeper")):
                parts.append(Part(f"hoop {name} {lab} roller {'front' if sx > 0 else 'rear'}", "hoops", v("roller_set_mass") / 4,
                                  hub + [sx * rho_r * math.sin(gam), 0, -rho_r * math.cos(gam)], np.zeros((3, 3)),
                                  {"type": "point"}, rotor=name))

    # ------------------------------------------------------------------ adopt CAD-measured masses and tensors (Step 3 prep)
    inputs_hash = hashlib.sha256(json.dumps({k: val[0] for k, val in INPUTS.items()}, sort_keys=True).encode()).hexdigest()[:16]
    cad_in = json.loads(CAD_FILE.read_text()) if CAD_FILE.exists() else None
    cad_ok = bool(cad_in and cad_in.get("spec_inputs_hash") == inputs_hash and "for_spec" in cad_in)
    mass_parts = list(parts)
    fs = cad_in["for_spec"] if cad_ok else None
    if cad_ok:
        def cad_part(name, group, rec, hub, Rm=np.eye(3), rotor=None):
            com = np.asarray(hub, float) + Rm @ np.array(rec["com_m"])
            return Part(name, group, rec["mass_kg"], com, Rm @ np.array(rec["inertia_kg_m2"]) @ Rm.T, {"type": "inertia"}, rotor=rotor)

        def replaced(p):
            return (p.group == "frame" and p.name != "standoffs + hardware") or p.name.startswith("prop ") or p.name.endswith("rotor cradle")
        mass_parts = [p for p in parts if not replaced(p)]
        mass_parts.append(cad_part("frame CF solid (CAD)", "frame", fs["frame_cf"], np.zeros(3)))
        for name, _, mx, my, mz, spin in motors:
            hub = np.array([mx, my, mz])
            mass_parts.append(cad_part(f"prop {name} (CAD)", "props", fs["prop_ccw" if spin > 0 else "prop_cw"], hub, rotor=name))
            mass_parts.append(cad_part(f"hoop {name} rotor cradle (CAD)", "hoops", fs["cradle"], hub,
                                       np.eye(3) if my > 0 else np.diag([-1.0, -1.0, 1.0]), rotor=name))
    check("CAD-measured masses and inertia tensors adopted (CAD built from the current inputs)", cad_ok,
          f"inputs hash {inputs_hash}; CAD hash {cad_in.get('spec_inputs_hash') if cad_in else None}")

    # ------------------------------------------------------------------ mass budget
    groups = {}
    for p in mass_parts:
        groups[p.group] = groups.get(p.group, 0.0) + p.mass
    auw = sum(p.mass for p in mass_parts)
    weight = auw * g
    hoop_fraction = groups["hoops"] / auw
    check("hoop assemblies < 15% of AUW", hoop_fraction < v("hoop_mass_fraction_max"), f"{hoop_fraction * 100:.2f}% of AUW")

    # ------------------------------------------------------------------ mass properties
    m_all, cg, i_rigid = composite(mass_parts)
    hoop_own_spin = sum(p.inertia[1, 1] for p in mass_parts if p.rotates_with_hoop)
    i_flight = i_rigid.copy()
    i_flight[1, 1] -= hoop_own_spin
    m_body, cg_body, i_body = composite([p for p in mass_parts if not p.rotates_with_hoop])
    m_hoop_rot = m_rim + m_tread
    i_hoop_rot = np.diag([rim_props["i_diam"] + tread_props["i_diam"], rim_props["i_axis"] + tread_props["i_axis"],
                          rim_props["i_diam"] + tread_props["i_diam"]])

    # ------------------------------------------------------------------ geometry checks
    tip_clearance = r_rim_in - r_p
    check("hoop clears prop tips >= 8 mm (hoop concentric with its prop)", tip_clearance >= v("prop_tip_clearance_min") - 1e-12,
          f"{tip_clearance * 1000:.2f} mm radial")
    centre_dist = math.hypot(2 * X, 2 * delta)
    gap_hoops = centre_dist - 2 * r_hoop
    check("front/rear hoops do not touch (staggered)", gap_hoops >= v("hoop_gap_min") - 1e-9, f"gap {gap_hoops * 1000:.1f} mm")
    gap_props = 2 * X - 2 * r_p
    check("adjacent props do not touch", gap_props >= v("prop_gap_min") - 1e-9, f"gap {gap_props * 1000:.1f} mm")
    gap_prop_hoop = math.hypot(2 * X - r_p, 2 * delta) - r_hoop
    check("prop disc clears the neighbouring coplanar hoop", gap_prop_hoop > 0.004, f"gap {gap_prop_hoop * 1000:.1f} mm")
    prop_reach_center = motor_radius_from_center - r_p
    batt_half_diag = math.hypot(bs[0] / 2, bs[1] / 2)
    check("prop discs clear the battery footprint", prop_reach_center > batt_half_diag,
          f"prop inner reach {prop_reach_center * 1000:.1f} mm vs battery half-diagonal {batt_half_diag * 1000:.1f} mm")

    # stance: body pitched th_g nose-down, all 4 hoops on z = 0
    R_st = roty(th_g)
    h0 = r_hoop

    def world(p):
        return R_st @ np.asarray(p, float) + np.array([0, 0, h0])

    hoop_bottoms = [world([mx, my, mz])[2] - r_hoop for _, _, mx, my, mz, _ in motors]
    check("all 4 hoops touch z = 0 in the 8 deg stance", max(abs(z) for z in hoop_bottoms) < 1e-9,
          f"hoop bottom heights {[round(z * 1000, 6) for z in hoop_bottoms]} mm")
    fus_pts = []
    for p in parts:
        if p.fuselage and p.shape["type"] == "box":
            fus_pts.append(box_corners(p.pos, p.shape["size"], p.shape.get("R")))
    fus_pts.append(box_corners((cam_x, 0, z_cam_lens), (cam, cam, 0.0)))
    fus_pts = np.vstack(fus_pts)
    fus_world_min = min(world(q)[2] for q in fus_pts)
    check("fuselage ground clearance >= 25 mm in the 8 deg stance", fus_world_min >= v("ground_clearance_min"),
          f"{fus_world_min * 1000:.1f} mm (level-pose equivalent {(h0 + fus_pts[:, 2].min()) * 1000:.1f} mm)")
    # rotor-module parts below the arms: cradle plate corners, web outer corners, rollers
    cr_pts, kp_pts, sp_pts = [], [], []
    for _, _, mx, my, mz, _ in motors:
        hub = np.array([mx, my, mz])
        s = v("cradle_plate_size") / 2
        for dx in (-s, s):
            cr_pts.append(hub + [dx, 0, rel_cradle_bottom])
        for sx in (-1, 1):
            rho_w = rho_out_roll + v("roller_bore") / 2 + v("cradle_web_margin")
            for dt in (-v("cradle_web_width") / 2, v("cradle_web_width") / 2):
                ang = gam
                cr_pts.append(hub + [sx * (rho_w * math.sin(ang) + dt * math.cos(ang)), 0,
                                     -rho_w * math.cos(ang) + dt * math.sin(ang)])
            kp_pts.append(hub + [sx * rho_out_roll * math.sin(gam), 0, -rho_out_roll * math.cos(gam) - v("roller_radius")])
            sp_pts.append(hub + [sx * rho_in_roll * math.sin(gam), 0, -rho_in_roll * math.cos(gam) - v("roller_radius")])
    cradle_world_min = min(world(q)[2] for q in cr_pts)
    keeper_world_min = min(world(q)[2] for q in kp_pts)
    check("cradles and keeper rollers >= 25 mm above ground", min(cradle_world_min, keeper_world_min) >= v("ground_clearance_min"),
          f"cradle {cradle_world_min * 1000:.1f} mm, keeper rollers {keeper_world_min * 1000:.1f} mm")
    check("roller stations below the prop plane",
          max(-rho_out_roll * math.cos(gam) + v("roller_radius"), -rho_in_roll * math.cos(gam) + v("roller_radius")) < -0.02,
          f"highest roller top {(-rho_in_roll * math.cos(gam) + v('roller_radius')) * 1000:.1f} mm relative to its hub")

    # downward camera clear cone (body frame; the camera is fixed to the body)
    cam_pos = np.array([cam_x, 0.0, z_cam_lens])
    worst, worst_what = 90.0, ""
    obst = []
    for name, _, mx, my, mz, _ in motors:
        for th in np.linspace(0, 2 * math.pi, 721):
            for rr_ in (r_rim_in, r_hoop):
                for dy in (-v("rim_width") / 2, v("rim_width") / 2):
                    obst.append((np.array([mx + rr_ * math.sin(th), my + dy, mz - rr_ * math.cos(th)]), f"hoop {name}"))
    for q in cr_pts + kp_pts + sp_pts:
        obst.append((np.asarray(q), "cradle/rollers"))
    for p_, what in obst:
        if p_[2] < cam_pos[2]:
            ang = math.degrees(math.atan2(math.hypot(p_[0] - cam_pos[0], p_[1] - cam_pos[1]), cam_pos[2] - p_[2]))
            if ang < worst:
                worst, worst_what = ang, what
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

    kv_rad = v("motor_kv") * 2 * math.pi / 60
    kt_motor = 1 / kv_rad
    rm, i0 = v("motor_rm"), v("motor_i0")
    v_nom = v("batt_cells") * v("batt_cell_nominal_v")
    i_bat = 0.0
    for _ in range(50):
        v_bat = v_nom - i_bat * v("batt_r_pack")
        w_nat = omega_at_voltage(v_bat * v("esc_voltage_factor"), kQ, kv_rad, rm, i0)
        e_nat = motor_electrical(w_nat, kQ, kv_rad, rm, i0)
        i_bat = (4 * e_nat["p_elec_w"] / v("esc_efficiency") + v("avionics_power_w")) / v_bat
    twr_natural = 4 * kT * w_nat**2 / weight
    check("motors can reach maxVelocity on 4S", w_nat >= w_max, f"natural full-throttle {w_nat:.0f} rad/s >= cap {w_max:.0f} rad/s")

    def power_point(omega):
        e = motor_electrical(omega, kQ, kv_rad, rm, i0)
        p_batt = 4 * e["p_elec_w"] / v("esc_efficiency") + v("avionics_power_w")
        return e, p_batt, p_batt / v_nom

    e_hover, p_hover, i_hover = power_point(w_hover)
    e_max, p_max, i_max = power_point(w_max)
    energy_usable_wh = v_nom * v("batt_capacity_ah") * v("batt_usable_fraction")
    hover_minutes = energy_usable_wh / p_hover * 60
    check("motor current at maxVelocity within peak rating", e_max["current_a"] <= v("motor_i_peak"),
          f"{e_max['current_a']:.1f} A per motor")
    j_prop = (fs["prop_ccw"]["inertia_kg_m2"][2][2] if cad_ok else
              radial_blades_inertia(m_blades, r_hub, r_p)[2, 2] + tube_inertia(m_hub, v("prop_hub_r_in"), r_hub, v("prop_hub_height"), "z")[2, 2])
    j_rotor = v("motor_bell_mass") * r_bell**2 + j_prop
    accel_hover = (kt_motor * v("motor_i_peak") - kQ * w_hover**2) / j_rotor
    motor_accel = math.floor(accel_hover / 500) * 500
    max_torque_motor = kt_motor * v("motor_i_peak")
    webots_max_torque = 1.0e5  # spin-up = min(acceleration, maxTorque / 1 kg*m^2) without helix Physics (PROJECT_STATE 5.4)

    webots_props = []
    for name, label, mx, my, mz, spin in motors:
        webots_props.append({
            "motor": name, "position_label": label, "spin": "CCW" if spin > 0 else "CW", "spin_sign": spin,
            "translation_m": [mx, my, mz], "shaftAxis": [0, 0, 1], "centerOfThrust": [mx, my, mz],
            "thrustConstants": [spin * kT, 0.0], "torqueConstants": [kQ, 0.0],
            "device": {"type": "RotationalMotor", "name": name.lower(), "maxVelocity": w_max,
                       "maxTorque": webots_max_torque, "acceleration": motor_accel},
            "hover_velocity_command_rad_s": spin * w_hover,
            "hoop_joint": {"type": "HingeJoint", "axis": [0, 1, 0], "anchor_m": [mx, my, mz]},
        })

    alloc = np.array([
        [1.0, 1.0, 1.0, 1.0],
        [my - cg[1] for _, _, mx, my, _, _ in motors],
        [-(mx - cg[0]) for _, _, mx, my, _, _ in motors],
        [-s * k_yaw for _, _, _, _, _, s in motors],
    ])
    alloc_inv = np.linalg.inv(alloc)

    # ------------------------------------------------------------------ ground (Option A, 8 deg stance)
    crr = v("crr")
    lam = v("lift_fraction_locked")
    lam_lo, lam_hi = v("lift_fraction_range")
    cda = (v("cd_body") * (cp[1] * (z_batt + bs[2] / 2 - z_cam_lens))
           + v("cd_hoop_edge") * (2 + 2 * v("rear_hoop_shielding")) * v("rim_width") * 2 * r_hoop
           + v("cd_motor") * 4 * 0.75 * v("motor_bell_diameter") * v("motor_height"))

    def drag(speed):
        return 0.5 * rho * cda * speed**2

    k_bearing = 4 * v("hoop_bearing_damping") / r_hoop**2  # N per (m/s): viscous hoop-bearing drag of all 4 hoops

    def top_speed(f_rest, kb):
        a2, a1 = 0.5 * rho * cda, kb
        return (-a1 + math.sqrt(a1 * a1 + 4 * a2 * f_rest)) / (2 * a2) if f_rest > 0 else 0.0

    cg_w = world(cg)
    prop_w = [world([mx, my, mz]) for _, _, mx, my, mz, _ in motors]
    x_front = world([X, 0, delta])[0]
    x_rear = world([-X, 0, -delta])[0]
    tdir = R_st @ np.array([0, 0, 1.0])

    def stance_state(lmb, speed=0.0):
        """lmb = vertical thrust / weight; thrust tilted th_g forward by the stance."""
        t_total = lmb * weight / math.cos(th_g)
        m_thrust = sum((p[2] - cg_w[2]) * (t_total / 4 * tdir[0]) - (p[0] - cg_w[0]) * (t_total / 4 * tdir[2]) for p in prop_w)
        a = np.array([[1.0, 1.0],
                      [-(x_front - cg_w[0]) + cg_w[2] * crr, -(x_rear - cg_w[0]) + cg_w[2] * crr]])
        b = np.array([weight - t_total * tdir[2], -m_thrust])
        nf, nr = np.linalg.solve(a, b)
        f_net = t_total * tdir[0] - crr * (nf + nr) - drag(speed) - k_bearing * speed
        u_t = t_total / (4 * t_max)
        f_rest = t_total * tdir[0] - crr * (nf + nr)
        return {"lift_fraction": lmb, "speed_m_s": speed, "thrust_total_n": t_total, "thrust_per_motor_n": t_total / 4,
                "omega_rad_s": math.sqrt(t_total / 4 / kT), "throttle_thrust_normalized": u_t,
                "throttle_speed_normalized": math.sqrt(u_t), "normal_front_pair_n": nf, "normal_rear_pair_n": nr,
                "forward_thrust_n": t_total * tdir[0], "rolling_resistance_n": crr * (nf + nr),
                "accel_m_s2": f_net / auw,
                "top_speed_m_s": top_speed(f_rest, k_bearing),
                "top_speed_no_bearing_drag_m_s": top_speed(f_rest, 0.0),
                "top_speed_realistic_bearing_m_s": top_speed(f_rest, 4 * v("hoop_bearing_damping_realistic") / r_hoop**2)}

    lam_start = crr / (math.tan(th_g) + crr)
    stance_table = [stance_state(l_) for l_ in (lam_start, 0.15, 0.20, lam_lo, lam, lam_hi)]
    locked = stance_state(lam)
    check("no wheelie / lift-off at the locked rolling point", min(locked["normal_front_pair_n"], locked["normal_rear_pair_n"]) > 0,
          f"front {locked['normal_front_pair_n']:.3f} N, rear {locked['normal_rear_pair_n']:.3f} N")
    cruise_table = []
    for spd in (1.0, 2.0, 3.0, 4.0, 5.0):
        l_ = (crr * weight + drag(spd) + k_bearing * spd) / (weight * (math.tan(th_g) + crr))
        cruise_table.append({**stance_state(l_, spd), "note": "steady cruise (accel 0)"})

    # reference: minimum thrust tilt for a lift fraction (independent of mechanism)
    def tilt_needed(lmb, speed=0.0, accel=0.0):
        return math.degrees(math.atan((crr * (1 - lmb) * weight + drag(speed) + auw * accel) / (lmb * weight)))

    lo_t, hi_t = 0.0, math.radians(45)
    for _ in range(200):
        mid = (lo_t + hi_t) / 2
        t_ = lam * weight / math.cos(mid)
        if t_ * math.sin(mid) - crr * (weight - t_ * math.cos(mid)) > 0:
            hi_t = mid
        else:
            lo_t = mid
    theta_bisect = math.degrees((lo_t + hi_t) / 2)
    check("minimum rolling tilt: closed form = numeric root", abs(theta_bisect - tilt_needed(lam)) < 1e-9,
          f"{tilt_needed(lam):.6f} deg vs {theta_bisect:.6f} deg")
    reference = [{"lift_fraction": l_, "speed_m_s": s_, "accel_m_s2": a_, "tilt_needed_deg": tilt_needed(l_, s_, a_)}
                 for l_ in (lam_lo, lam, lam_hi) for s_, a_ in ((0, 0), (2, 0), (4, 0), (5, 0), (0, 0.5))]

    g_eff = g * (1 - lam)
    alpha_b = math.acos(1 - v("bump_height") / r_hoop)
    vz_bump = v("bump_speed") * math.sin(alpha_b)

    # steering: micro-hops and gentle curves (user decision D4)
    izz = i_flight[2, 2]
    mu = v("mu_lateral_tread")
    lam_turn = mu * X / (k_yaw + mu * X)
    grounded_turns = []
    for l_ in (0.80, 0.85, 0.90, 0.95):
        tau = k_yaw * min(l_ * weight, 2 * t_max)
        net = tau - mu * (1 - l_) * weight * X
        acc = net / izz
        grounded_turns.append({"lift_fraction": l_, "throttle_thrust_normalized": l_ / (twr * math.cos(th_g)),
                               "yaw_torque_nm": tau, "scrub_moment_nm": mu * (1 - l_) * weight * X,
                               "yaw_accel_rad_s2": acc,
                               "time_90deg_s": 2 * math.sqrt((math.pi / 2) / acc) if acc > 0 else None})
    hops = []
    lc = v("hop_coast_lift_fraction")
    tp_ = v("hop_pulse_s")
    a_c = (lc - 1) * g
    for u_p in (v("hop_throttle_range")[0], 0.70, v("hop_throttle_range")[1]):
        lp = u_p * twr * math.cos(th_g)
        a_up = (lp - 1) * g
        v_up = a_up * tp_
        h_p = 0.5 * a_up * tp_**2
        t_apex = v_up / -a_c
        apex = h_p + v_up**2 / (2 * -a_c)
        t_fall = math.sqrt(2 * apex / -a_c)
        t_air = tp_ + t_apex + t_fall
        tau = k_yaw * min(lc * weight, 2 * t_max)
        alpha_y = tau / izz
        hops.append({"pulse_throttle_thrust_normalized": u_p, "pulse_lift_fraction": lp, "pulse_s": tp_,
                     "coast_lift_fraction": lc, "apex_m": apex, "airtime_s": t_air,
                     "touchdown_speed_m_s": math.sqrt(2 * -a_c * apex), "yaw_accel_rad_s2": alpha_y,
                     "max_turn_deg": math.degrees(alpha_y * t_air**2 / 4)})
    c_alpha = v("cornering_stiffness_per_n")
    m_yaw_curve = lam * weight * (Y * math.sin(th_g) + k_yaw)
    wheelbase_len = 2 * X
    r_min_curve = c_alpha * weight * (1 - lam) / 4 * wheelbase_len**2 / m_yaw_curve
    lateral_per_hoop = c_alpha * weight * (1 - lam) / 4 * (wheelbase_len / 2) / r_min_curve

    # ------------------------------------------------------------------ assemble
    def r6(x):
        if isinstance(x, (list, tuple, np.ndarray)):
            return [r6(i) for i in x]
        if isinstance(x, dict):
            return {k: r6(val) for k, val in x.items()}
        if isinstance(x, (float, np.floating)):
            return float(f"{float(x):.6g}")
        return x

    rel_cg = {name: {"dx_m": r6(mx - cg[0]), "dy_m": r6(my - cg[1]), "dz_m": r6(mz - cg[2]),
                     "horizontal_m": r6(math.hypot(mx - cg[0], my - cg[1]))}
              for name, _, mx, my, mz, _ in motors}

    specs = {
        "meta": {"spec_version": SPEC_VERSION, "step": 3, "generated": str(date.today()), "inputs_hash": inputs_hash,
                 "generator": "docs/derive_specs.py", "units": "SI (m, kg, s, N, N*m, rad, rad/s, V, A, W)"},
        "conventions": {
            "world_frame": "Webots ENU: +x East, +y North, +z Up; gravity -z",
            "body_frame": "FLU: +x forward, +y left, +z up",
            "body_origin": "centroid of the 4 rotor hub centres (front hubs at +stagger, rear hubs at -stagger in z)",
            "cad_frame": "identical to body frame; meshes in metres, z-up; each STL is in its own part frame (see cad/cad_properties.json)",
            "attitude": "roll about +x, pitch about +y, yaw about +z; R = Rz(yaw) Ry(pitch) Rx(roll); +pitch = nose down",
            "spin_sign": "+1 = CCW seen from above (rotation about +z)",
            "inertia": "about the centre of mass, body axes, kg*m^2; Webots order [Ixx Iyy Izz, Ixy Ixz Iyz]",
            "throttle": "thrust-normalized u = T / T_max (PX4 convention); speed-normalized u_w = w / maxVelocity = sqrt(u)",
            "stance": "on the ground the body is pitched +8 deg (nose down) with all 4 hoops on z = 0; in flight it is level",
            "motors": [{"motor": n, "position": lab, "x_m": r6(mx), "y_m": r6(my), "z_m": r6(mz),
                        "spin": "CCW" if s > 0 else "CW", "spin_sign": s} for n, lab, mx, my, mz, s in motors],
        },
        "mass_budget": {
            "parts": [{"name": p.name, "group": p.group, "mass_kg": r6(p.mass), "mass_g": r6(p.mass * 1000),
                       "position_m": r6(p.pos), "rotates_with_hoop": p.rotates_with_hoop, "shape": p.shape,
                       "inertia_own_kg_m2": r6(p.inertia)} for p in mass_parts],
            "cad_masses_adopted": cad_ok,
            "groups_kg": {k: r6(val) for k, val in groups.items()},
            "groups_g": {k: r6(val * 1000) for k, val in groups.items()},
            "prop_each": {"loops_kg": r6(m_blades), "hub_kg": r6(m_hub), "analytic_total_kg": r6(m_prop),
                          "total_kg": r6(fs["prop_ccw"]["mass_kg"] if cad_ok else m_prop),
                          "method": "CAD volume x PA12-CF density" if cad_ok else "analytic estimate (CAD not yet adopted)"},
            "hoop_each": {"rim_kg": r6(m_rim), "tread_kg": r6(m_tread),
                          "cradle_kg": r6(fs["cradle"]["mass_kg"] if cad_ok else v("cradle_mass")),
                          "rollers_pins_kg": v("roller_set_mass"),
                          "total_kg": r6(m_rim + m_tread + v("roller_set_mass") + (fs["cradle"]["mass_kg"] if cad_ok else v("cradle_mass"))),
                          "method": "rim and tread exact (revolved profiles); cradle " + ("CAD volume x density" if cad_ok else "allowance")},
            "frame_kg": r6(groups["frame"]),
            "auw_kg": r6(auw), "auw_g": r6(auw * 1000), "weight_n": r6(weight),
            "hoop_fraction_of_auw": r6(hoop_fraction),
        },
        "geometry": {
            "prop": {"radius_m": r_p, "diameter_m": D, "blades": v("prop_blades"), "hub_r_out_m": r_hub,
                     "hub_r_in_m": v("prop_hub_r_in"), "hub_height_m": v("prop_hub_height"),
                     "hub_center_z_m": v("prop_hub_center_z"), "pitch_m": v("prop_pitch"),
                     "loop_width_m": W_loop, "loop_leg_stagger_m": v("prop_loop_leg_stagger"),
                     "chord_root_m": v("prop_chord_root"), "chord_main_m": v("prop_chord_main"),
                     "chord_taper_radius_m": v("prop_chord_taper_radius"), "thickness_m": t_sec,
                     "sweep_deg": v("prop_sweep_deg"), "plane": "each prop's mean plane passes through its hub centre"},
            "hoop": {"axis": "body +y (hoop plane = body x-z plane through each motor hub)",
                     "centre": "motor hub (concentric with the prop)",
                     "rim_inner_radius_m": r6(r_rim_in), "race_groove_floor_radius_m": r6(hp["r_groove_floor"]),
                     "tread_seat_radius_m": r6(hp["r_seat"]), "wall_top_radius_m": r6(hp["r_wall_top"]),
                     "outer_radius_m": r6(r_hoop), "rim_width_m": v("rim_width"),
                     "prop_tip_clearance_m": r6(tip_clearance),
                     "profile_rim_m": r6([list(p) for p in hp["rim"]]),
                     "profile_tread_m": r6([list(p) for p in hp["tread"]]),
                     "profile_note": "(rho, w): rho = radius from the hoop axis, w = along the hoop axis (body y)",
                     "rim_area_m2": r6(rim_props["area_m2"]), "tread_area_m2": r6(tread_props["area_m2"]),
                     "support": "spokeless rim; 2 pinch-roller stations per hoop on a fixed rotor cradle below the prop plane"},
            "cradle": {"plate_size_m": v("cradle_plate_size"), "plate_thickness_m": v("cradle_plate_thickness"),
                       "plate_top_rel_hub_m": r6(rel_arm_bottom), "leg_section_m": list(v("cradle_leg_size")),
                       "web_gap_m": v("cradle_web_gap"), "web_thickness_m": v("cradle_leg_size")[0],
                       "web_width_m": v("cradle_web_width"), "web_margin_m": v("cradle_web_margin"),
                       "station_angle_deg": v("roller_station_angle_deg"),
                       "support_roller_radius_from_hub_m": r6(rho_in_roll), "keeper_roller_radius_from_hub_m": r6(rho_out_roll),
                       "roller": {"radius_m": v("roller_radius"), "width_m": v("roller_width"), "bore_m": v("roller_bore"),
                                  "type": "MR52ZZ 2x5x2.5 mm"},
                       "motor_hole_spacing_m": v("motor_hole_spacing"),
                       "outboard": "webs and legs sit on the outboard side of the rim (+y for left rotors, -y for right)"},
            "wheelbase": {"x_m": r6(X), "y_m": r6(Y), "stagger_z_m": r6(delta),
                          "motor_radius_from_centre_m": r6(motor_radius_from_center),
                          "motor_to_motor_diagonal_m": r6(2 * motor_radius_from_center), "from_cg": rel_cg,
                          "coplanar_hoop_centre_distance_m": r6(centre_dist)},
            "z_levels_rel_hub_m": {"hub": 0.0, "bell_top": r6(rel_bell_top), "arm_top": r6(rel_arm_top),
                                   "arm_bottom": r6(rel_arm_bottom), "cradle_bottom": r6(rel_cradle_bottom)},
            "z_levels_body_m": {"centre_plate": r6(z_cp), "centre_plate_top": r6(z_cp_top), "centre_plate_bottom": r6(z_cp_bottom),
                                "esc_centre": r6(z_esc), "fc_centre": r6(z_fc), "top_plate_centre": r6(z_top_plate),
                                "top_plate_bottom": r6(z_top_plate_bottom), "battery_centre": r6(z_batt),
                                "camera_lens": r6(z_cam_lens)},
            "arms": {k: r6(val) for k, val in arm_geom.items()},
            "arm_section_m": [aw, at],
            "center_plate_m": list(cp), "top_plate_m": list(tp), "standoff_radius_m": v("standoff_radius"),
            "stack_hole_spacing_m": v("stack_hole_spacing"), "battery_size_m": list(bs),
            "camera": {"position_m": r6([cam_x, 0, z_cam]), "size_m": cam, "lens_z_m": r6(z_cam_lens),
                       "clear_cone_half_angle_deg": r6(worst), "first_obstruction": worst_what},
            "rest_pose": {"pitch_deg": v("ground_pitch_deg"), "origin_height_m": r6(h0),
                          "world_from_body": "p_world = Ry(pitch) p_body + [0, 0, origin_height]",
                          "fuselage_ground_clearance_m": r6(fus_world_min),
                          "cradle_ground_clearance_m": r6(cradle_world_min),
                          "keeper_roller_ground_clearance_m": r6(keeper_world_min),
                          "cg_height_m": r6(cg_w[2]), "hoop_bottom_heights_m": r6(hoop_bottoms)},
            "frontal_cda_m2": r6(cda),
        },
        "mass_properties": {
            "cg_body_m": r6(cg),
            "inertia_rigid_kg_m2": r6(i_rigid),
            "inertia_flight_effective_kg_m2": r6(i_flight),
            "note_effective": "Iyy minus each hoop's own spin inertia: hoops spin freely about body y, so in pitch they add only their mass.",
            "webots_body": {"mass_kg": r6(m_body), "centerOfMass_m": r6(cg_body), "inertiaMatrix": r6(webots_inertia(i_body)),
                            "contains": "everything except the 4 rotating hoop parts (rim + tread)"},
            "webots_hoop_rotating_part": {"mass_kg": r6(m_hoop_rot), "centerOfMass_m": [0.0, 0.0, 0.0],
                                          "inertiaMatrix": r6(webots_inertia(i_hoop_rot)),
                                          "joint": "HingeJoint, axis 0 1 0, anchor at the motor hub"},
        },
        "propulsion": {
            "open_baseline": {"ct": r6(ct_open), "cp": r6(cp_open), "figure_of_merit": v("open_prop_figure_of_merit")},
            "toroidal": {"ct": r6(ct_tor), "cp": r6(cp_tor), "figure_of_merit": r6(fm_tor)},
            "kT_N_per_rad_s2": r6(kT), "kQ_Nm_per_rad_s2": r6(kQ), "kQ_over_kT_m": r6(k_yaw),
            "twr_at_100pct": twr, "thrust_max_per_motor_n": r6(t_max), "thrust_hover_per_motor_n": r6(t_hover),
            "maxVelocity_rad_s": r6(w_max), "maxVelocity_rpm": r6(w_max * 60 / (2 * math.pi)),
            "hover_omega_rad_s": r6(w_hover), "hover_rpm": r6(w_hover * 60 / (2 * math.pi)),
            "hover_throttle_thrust_normalized": r6(u_t_hover), "hover_throttle_speed_normalized": r6(u_w_hover),
            "natural_full_throttle": {"omega_rad_s": r6(w_nat), "twr": r6(twr_natural), "motor_current_a": r6(e_nat["current_a"]),
                                      "output_limit_equivalent": r6(w_max / w_nat)},
            "motor_model": {"kv_rad_s_per_v": r6(kv_rad), "kt_nm_per_a": r6(kt_motor), "rm_ohm": rm, "i0_a": i0,
                            "prop_inertia_kg_m2": r6(j_prop), "rotor_inertia_kg_m2": r6(j_rotor),
                            "spinup_accel_at_hover_rad_s2": r6(accel_hover)},
        },
        "electrical": {
            "battery_nominal_v": v_nom, "battery_capacity_ah": v("batt_capacity_ah"), "energy_usable_wh": r6(energy_usable_wh),
            "hover": {"motor_current_a": r6(e_hover["current_a"]), "motor_voltage_v": r6(e_hover["voltage_v"]),
                      "battery_power_w": r6(p_hover), "battery_current_a": r6(i_hover), "endurance_min_estimate": r6(hover_minutes)},
            "max_throttle": {"motor_current_a": r6(e_max["current_a"]), "battery_power_w": r6(p_max),
                             "battery_current_a": r6(i_max), "battery_c_rate": r6(i_max / v("batt_capacity_ah"))},
        },
        "webots": {
            "worldinfo": {"coordinateSystem": "ENU", "gravity": g, "basicTimeStep_ms_suggested": 2},
            "propellers": [r6(p) for p in webots_props],
            "note": "CW props (M2, M4) spin at negative velocity and need thrustConstants[0] < 0; torqueConstants[0] > 0 for all "
                    "(PROJECT_STATE 5.1). Spin-up rate = min(acceleration, maxTorque / 1 kg*m^2) when the helix has no Physics "
                    "node (PROJECT_STATE 5.4), so maxTorque is large and acceleration carries the rotor dynamics.",
            "physical_peak_motor_torque_nm": r6(max_torque_motor),
            "rest_pose": {"translation_m": [0.0, 0.0, r6(h0 - v("webots_spawn_preload"))], "rotation_axis_angle": [0.0, 1.0, 0.0, r6(th_g)],
                          "note": "origin height = R_hoop minus a 0.05 mm contact preload"},
            "basicTimeStep_ms": v("webots_basic_time_step_ms"),
            "hoop_joint": {"dampingConstant": v("hoop_bearing_damping"), "axis": [0, 1, 0],
                           "equivalent_drag_n_per_m_s": r6(k_bearing),
                           "note": "passive (no motor); PositionSensor only"},
            "contact": {
                "tread_on_asphalt": {"coulombFriction": [mu], "rollingFriction": [r6(crr * r_hoop), r6(crr * r_hoop), 0.0],
                                     "bounce": v("tread_bounce"), "softCFM": v("tread_soft_cfm"),
                                     "note": "isotropic mu (two-value friction locked lateral sliding on Cylinder hoops in a "
                                             "Webots test); rollingFriction = Crr * R_hoop gave Crr 0.0200 in a Webots test"},
                "body_on_ground": {"coulombFriction": [v("body_ground_friction")], "bounce": 0.05, "softCFM": v("tread_soft_cfm")},
            },
            "sensors_translation_m": r6(cg),
            "camera": {"name": "down_camera", "translation_m": r6([cam_x, 0.0, z_cam_lens]),
                       "rotation_axis_angle": [0.0, 1.0, 0.0, r6(math.pi / 2)], "width": v("camera_resolution")[0],
                       "height": v("camera_resolution")[1], "fieldOfView_rad": r6(math.radians(v("camera_fov_deg"))),
                       "note": "looks along body -z (down); in the 8 deg stance that is 8 deg forward of nadir"},
            "arena": {"track_length_m": v("arena_track_length"), "track_width_m": v("arena_track_width"),
                      "marker_spacing_m": v("arena_marker_spacing"), "start_x_m": v("arena_start_x"),
                      "barrier_x_m": v("arena_barrier_x"), "barrier_size_m": list(v("arena_barrier_size"))},
        },
        "mixer": {
            "order": ["M1", "M2", "M3", "M4"],
            "allocation_rows": ["F_total (N)", "tau_x roll (N*m)", "tau_y pitch (N*m)", "tau_z yaw (N*m)"],
            "allocation": r6(alloc), "allocation_inverse": r6(alloc_inv),
            "meaning": "[F, tau_x, tau_y, tau_z] = A @ [T1..T4] about the CG (vertical thrust, so the stagger adds no moment); "
                       "omega_i = spin_i * sqrt(T_i / kT)",
        },
        "ground": {
            "crr": crr, "stance_pitch_deg": v("ground_pitch_deg"), "lift_fraction_range": [lam_lo, lam_hi],
            "lift_fraction_to_start_rolling": r6(lam_start),
            "locked_operating_point": r6(locked),
            "stance_table": [r6(s) for s in stance_table],
            "cruise_table": [r6(s) for s in cruise_table],
            "reference_minimum_tilt": {"locked_lift_tilt_deg": r6(tilt_needed(lam)), "numeric_root_deg": r6(theta_bisect),
                                       "table": [r6(rw) for rw in reference]},
            "bounce": {"effective_gravity_m_s2": r6(g_eff),
                       "example": {"bump_height_m": v("bump_height"), "speed_m_s": v("bump_speed"),
                                   "vertical_velocity_m_s": r6(vz_bump), "hop_height_m": r6(vz_bump**2 / (2 * g_eff)),
                                   "hop_height_unassisted_m": r6(vz_bump**2 / (2 * g))}},
            "parked_roll_away_slope_deg": r6(math.degrees(math.atan(crr))),
            "steering": {
                "mu_lateral": mu, "lift_fraction_to_skid_turn": r6(lam_turn),
                "throttle_to_skid_turn_thrust_normalized": r6(lam_turn / (twr * math.cos(th_g))),
                "grounded_turns": [r6(t) for t in grounded_turns],
                "micro_hops": [r6(h) for h in hops],
                "gentle_curve": {"cornering_stiffness_per_n": c_alpha, "max_yaw_moment_nm": r6(m_yaw_curve),
                                 "min_radius_m": r6(r_min_curve), "lateral_force_per_hoop_n": r6(lateral_per_hoop),
                                 "sliding_limit_per_hoop_n": r6(mu * weight * (1 - lam) / 4),
                                 "method": "differential forward thrust + prop reaction yaw at the locked lift, "
                                           "linear tread slip M = C_alpha*N*L^2/R"},
            },
        },
        "decisions": [
            {"id": "D1", "topic": "throttle / TWR", "decision": "TWR 2.6 locked; hover at 38.5% thrust-normalized (user sign-off)"},
            {"id": "D2", "topic": "hoop support", "decision": "spokeless rim on miniature bearing rollers below the prop plane (user sign-off)",
             "step2_detail": "each station pinches the rim: a support roller in the inner race groove plus a keeper roller on the "
                             "tread, so the hoop is held both when the ground pushes it up and when it hangs in flight"},
            {"id": "D3", "topic": "ground tilt", "decision": f"staggered rotor modules, 8 deg stance (user sign-off)",
             "step2_detail": f"front modules +{delta * 1000:.2f} mm, rear -{delta * 1000:.2f} mm in body z (front HIGHER, so the "
                             "frame's nose sits lower); whole modules move, so each hoop stays concentric with its prop "
                             "(R_hoop 75.0 mm, tip clearance 8.0 mm unchanged)"},
            {"id": "D4", "topic": "ground steering", "decision": "low-friction crowned TPU tread + micro-hop yaw turns + "
                                                                  "differential forward-thrust pulsing for wide curves (user sign-off)",
             "step2_detail": "65-75% thrust-normalized throttle is 1.69-1.95x weight, so the pulse is a real hop off the ground; "
                             "grounded unweighting starts at the skid-turn lift fraction listed under ground.steering"},
        ],
        "checks": checks,
        "inputs": {k: {"value": list(val[0]) if isinstance(val[0], tuple) else val[0], "unit": val[1], "source": val[2]}
                   for k, val in INPUTS.items()},
    }
    if VERIFICATION_FILE.exists():
        specs["verification"] = json.loads(VERIFICATION_FILE.read_text())
    if CAD_FILE.exists():
        specs["cad"] = json.loads(CAD_FILE.read_text())
    return specs


# ----------------------------------------------------------------------------
# Markdown rendering
# ----------------------------------------------------------------------------
def fmt(x, nd=4):
    if isinstance(x, bool):
        return "yes" if x else "no"
    if isinstance(x, int):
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


def mat(m, f="{:+.4e}"):
    return "```\n" + "\n".join("  [" + "  ".join(f.format(x) for x in row) + "]" for row in m) + "\n```\n"


def render_md(s):
    mb, geo, mp, pr, el, gr, wb = (s["mass_budget"], s["geometry"], s["mass_properties"], s["propulsion"],
                                   s["electrical"], s["ground"], s["webots"])
    lock, st = gr["locked_operating_point"], gr["steering"]
    rp = geo["rest_pose"]
    L = []
    L.append("# Engineering specs\n")
    L.append(f"Generated by `docs/derive_specs.py` on {s['meta']['generated']} (spec v{s['meta']['spec_version']}, Step {s['meta']['step']}). "
             "Do not edit numbers by hand: change an input in the script and re-run it. "
             "Machine-readable copy: `docs/specs.json`.\n")
    L.append("## 1. Key numbers\n")
    L.append(table(["Quantity", "Value"], [
        ["All-up weight", f"{mb['auw_g']:.1f} g ({mb['auw_kg']:.4f} kg)"],
        ["Hoop assemblies", f"{mb['groups_g']['hoops']:.1f} g = {mb['hoop_fraction_of_auw'] * 100:.2f}% of AUW (limit 15%)"],
        ["Wheelbase from body origin", f"x = ±{geo['wheelbase']['x_m'] * 1000:.1f} mm, y = ±{geo['wheelbase']['y_m'] * 1000:.1f} mm; "
                                       f"rotor modules staggered z = ±{geo['wheelbase']['stagger_z_m'] * 1000:.2f} mm (front up)"],
        ["Hoop outer radius R_hoop", f"{geo['hoop']['outer_radius_m'] * 1000:.2f} mm, concentric with the prop "
                                     f"(tip clearance {geo['hoop']['prop_tip_clearance_m'] * 1000:.2f} mm)"],
        ["Ground stance", f"{rp['pitch_deg']}° nose-down on all 4 hoops; fuselage clearance {rp['fuselage_ground_clearance_m'] * 1000:.1f} mm"],
        ["Downward camera clear cone", f"±{geo['camera']['clear_cone_half_angle_deg']:.1f}° (body frame)"],
        ["kT / kQ", f"{pr['kT_N_per_rad_s2']:.4e} N/(rad/s)² / {pr['kQ_Nm_per_rad_s2']:.4e} N·m/(rad/s)²"],
        ["maxVelocity", f"{pr['maxVelocity_rad_s']:.1f} rad/s ({pr['maxVelocity_rpm']:.0f} rpm), TWR {pr['twr_at_100pct']}"],
        ["Hover", f"{pr['hover_omega_rad_s']:.1f} rad/s; throttle {pr['hover_throttle_thrust_normalized'] * 100:.1f}% thrust-normalized"],
        ["Rolling at 27.5% lift", f"throttle {lock['throttle_thrust_normalized'] * 100:.2f}%, accel from rest {lock['accel_m_s2']:.3f} m/s², "
                                  f"top speed {lock['top_speed_m_s']:.2f} m/s"],
        ["Hover endurance (estimate)", f"{el['hover']['endurance_min_estimate']:.1f} min at {el['hover']['battery_power_w']:.0f} W"],
    ]))
    L.append("")

    L.append("## 2. Coordinate convention and motor layout (locked)\n")
    c = s["conventions"]
    L.append(table(["Item", "Convention"], [[k.replace("_", " "), c[k]] for k in
                                            ("world_frame", "body_frame", "body_origin", "cad_frame", "attitude", "spin_sign",
                                             "inertia", "throttle", "stance")]))
    L.append("\n```\n            +x (forward)\n               ^\n   M4 (CW)     |     M1 (CCW)\n   front-left  |     front-right\n"
             "               |\n  +y <---------+---------  (top view, z out of page)\n               |\n"
             "   M3 (CCW)    |     M2 (CW)\n   rear-left   |     rear-right\n```\n")
    L.append(table(["Motor", "Position", "x (m)", "y (m)", "z (m)", "Spin", "thrustConstants", "torqueConstants", "Hover cmd (rad/s)"],
                   [[p["motor"], p["position_label"], p["translation_m"][0], p["translation_m"][1], f"{p['translation_m'][2]:+.6f}", p["spin"],
                     f"[{p['thrustConstants'][0]:.4e}, 0]", f"[{p['torqueConstants'][0]:.4e}, 0]",
                     f"{p['hover_velocity_command_rad_s']:+.1f}"] for p in wb["propellers"]]))

    L.append("\n## 3. Component mass budget\n")
    L.append(table(["Group", "Mass (g)", "Mass (kg)", "Share of AUW"],
                   [[k, f"{val:.2f}", f"{val / 1000:.5f}", f"{val / mb['auw_g'] * 100:.1f}%"] for k, val in mb["groups_g"].items()]
                   + [["**All-up weight**", f"**{mb['auw_g']:.2f}**", f"**{mb['auw_kg']:.5f}**", "100%"]]))
    L.append("\nPer item (positions in the body frame, metres):\n")
    L.append(table(["Item", "Group", "Mass (g)", "x", "y", "z"],
                   [[p["name"], p["group"], f"{p['mass_g']:.3f}", f"{p['position_m'][0]:+.4f}", f"{p['position_m'][1]:+.4f}",
                     f"{p['position_m'][2]:+.4f}"] for p in mb["parts"]]))
    pe, he = mb["prop_each"], mb["hoop_each"]
    L.append(f"\n- Toroidal prop (each): {pe['total_kg'] * 1000:.2f} g = loops {pe['loops_kg'] * 1000:.2f} g + hub {pe['hub_kg'] * 1000:.2f} g "
             "(analytic estimate; CAD volume in section 11).")
    L.append(f"- Hoop assembly (each): {he['total_kg'] * 1000:.2f} g = CF channel rim {he['rim_kg'] * 1000:.3f} g + TPU tread "
             f"{he['tread_kg'] * 1000:.3f} g (both exact, from the revolved profiles) + rotor cradle {he['cradle_kg'] * 1000:.1f} g "
             f"+ rollers and pins {he['rollers_pins_kg'] * 1000:.1f} g.\n")

    L.append("## 4. Geometry and clearances\n")
    h, cr, wbase = geo["hoop"], geo["cradle"], geo["wheelbase"]
    L.append(table(["Quantity", "Value"], [
        ["Prop", f"radius {geo['prop']['radius_m'] * 1000:.1f} mm, 3 closed loops, pitch {geo['prop']['pitch_m'] * 1000:.1f} mm, "
                 f"hub Ø{geo['prop']['hub_r_out_m'] * 2000:.0f} × {geo['prop']['hub_height_m'] * 1000:.0f} mm, M5 bore"],
        ["Hoop", f"{h['axis']}; centre at the {h['centre']}"],
        ["Hoop radii", f"rim inner {h['rim_inner_radius_m'] * 1000:.2f}, race floor {h['race_groove_floor_radius_m'] * 1000:.2f}, "
                       f"tread seat {h['tread_seat_radius_m'] * 1000:.2f}, wall top {h['wall_top_radius_m'] * 1000:.2f}, "
                       f"crown **{h['outer_radius_m'] * 1000:.2f} mm**"],
        ["Hoop support", h["support"]],
        ["Roller stations", f"±{cr['station_angle_deg']:.0f}° from bottom dead centre; support roller centre {cr['support_roller_radius_from_hub_m'] * 1000:.2f} mm, "
                            f"keeper roller centre {cr['keeper_roller_radius_from_hub_m'] * 1000:.2f} mm from the hub ({cr['roller']['type']})"],
        ["Wheelbase", f"x = ±{wbase['x_m'] * 1000:.1f}, y = ±{wbase['y_m'] * 1000:.1f} mm; diagonal {wbase['motor_to_motor_diagonal_m'] * 1000:.1f} mm"],
        ["Stagger", f"front hubs z = +{wbase['stagger_z_m'] * 1000:.3f} mm, rear hubs z = −{wbase['stagger_z_m'] * 1000:.3f} mm (= x·tan 8°)"],
        ["Coplanar hoop centre distance", f"{wbase['coplanar_hoop_centre_distance_m'] * 1000:.2f} mm"],
        ["Stance", f"pitch {rp['pitch_deg']}°, body origin {rp['origin_height_m'] * 1000:.1f} mm above ground, CG {rp['cg_height_m'] * 1000:.1f} mm; "
                   f"hoop bottoms at {[round(z * 1000, 6) for z in rp['hoop_bottom_heights_m']]} mm"],
        ["Fuselage ground clearance", f"{rp['fuselage_ground_clearance_m'] * 1000:.1f} mm in the stance"],
        ["Cradle / keeper roller clearance", f"{rp['cradle_ground_clearance_m'] * 1000:.1f} / {rp['keeper_roller_ground_clearance_m'] * 1000:.1f} mm"],
        ["Downward camera", f"clear ±{geo['camera']['clear_cone_half_angle_deg']:.1f}° from the body −z axis (first obstruction: {geo['camera']['first_obstruction']})"],
        ["Frontal CdA (estimate)", f"{geo['frontal_cda_m2']:.4f} m²"],
    ]))
    L.append("\nCG-relative motor hub positions (metres):\n")
    L.append(table(["Motor", "dx", "dy", "dz", "horizontal"],
                   [[k, f"{d['dx_m']:+.5f}", f"{d['dy_m']:+.5f}", f"{d['dz_m']:+.5f}", f"{d['horizontal_m']:.5f}"]
                    for k, d in wbase["from_cg"].items()]))
    L.append("")

    L.append("## 5. Mass properties\n")
    L.append(f"CG in the body frame: ({mp['cg_body_m'][0] * 1000:+.4f}, {mp['cg_body_m'][1] * 1000:+.4f}, {mp['cg_body_m'][2] * 1000:+.4f}) mm.\n")
    L.append("Rigid composite inertia about the CG (kg·m²):\n")
    L.append(mat(mp["inertia_rigid_kg_m2"]))
    L.append("Effective flight inertia (hoops spin freely about y):\n")
    L.append(mat(mp["inertia_flight_effective_kg_m2"]))
    wbody, whoop = mp["webots_body"], mp["webots_hoop_rotating_part"]
    L.append(table(["Webots Solid", "mass (kg)", "centerOfMass (m)", "inertiaMatrix [Ixx Iyy Izz, Ixy Ixz Iyz]"], [
        ["Robot body (all but rotating hoops)", f"{wbody['mass_kg']:.6f}", str([round(x, 6) for x in wbody["centerOfMass_m"]]),
         ", ".join(f"{x:.4e}" for x in wbody["inertiaMatrix"])],
        ["Each rotating hoop (rim + tread)", f"{whoop['mass_kg']:.6f}", "[0, 0, 0]", ", ".join(f"{x:.4e}" for x in whoop["inertiaMatrix"])],
    ]))
    L.append(f"\nHoop joint: {whoop['joint']}.\n")

    L.append("## 6. Propulsion and Webots `Propeller` parameters\n")
    ob, to, nat = pr["open_baseline"], pr["toroidal"], pr["natural_full_throttle"]
    L.append("T = kT·ω², Q = kQ·ω², kT = Ct·ρ·D⁴/(4π²), kQ = Cp·ρ·D⁵/(8π³).\n")
    L.append(table(["", "Ct", "Cp", "Figure of merit"], [["Open 5-inch tri-blade", ob["ct"], ob["cp"], ob["figure_of_merit"]],
                                                         ["Toroidal (Ct × 0.88)", to["ct"], to["cp"], to["figure_of_merit"]]]))
    L.append("")
    L.append(table(["Parameter", "Value"], [
        ["kT", f"{pr['kT_N_per_rad_s2']:.5e} N/(rad/s)²"], ["kQ", f"{pr['kQ_Nm_per_rad_s2']:.5e} N·m/(rad/s)²"],
        ["kQ/kT", f"{pr['kQ_over_kT_m']:.5f} m"], ["Max thrust per motor", f"{pr['thrust_max_per_motor_n']:.4f} N"],
        ["**maxVelocity**", f"**{pr['maxVelocity_rad_s']:.2f} rad/s** ({pr['maxVelocity_rpm']:.0f} rpm)"],
        ["Hover", f"{pr['hover_omega_rad_s']:.2f} rad/s, {pr['thrust_hover_per_motor_n']:.4f} N/motor, "
                  f"{pr['hover_throttle_thrust_normalized'] * 100:.2f}% thrust-norm. / {pr['hover_throttle_speed_normalized'] * 100:.2f}% speed-norm."],
        ["Natural full throttle (no cap)", f"{nat['omega_rad_s']:.0f} rad/s, TWR {nat['twr']:.2f}; cap = {nat['output_limit_equivalent'] * 100:.0f}% speed limit"],
        ["Webots motor", f"maxVelocity {wb['propellers'][0]['device']['maxVelocity']:.2f}, acceleration {wb['propellers'][0]['device']['acceleration']:.0f} rad/s², "
                         f"maxTorque {wb['propellers'][0]['device']['maxTorque']:.0e} (non-physical on purpose; physical peak {wb['physical_peak_motor_torque_nm']:.4f} N·m)"],
        ["Rotor inertia (analytic)", f"prop {pr['motor_model']['prop_inertia_kg_m2']:.4e} + bell → {pr['motor_model']['rotor_inertia_kg_m2']:.4e} kg·m²"],
    ]))
    L.append("\nMixer about the CG ([F, τx, τy, τz] = A·[T1, T2, T3, T4]):\n")
    L.append(mat(s["mixer"]["allocation"], "{:+.5f}") + "A⁻¹:\n" + mat(s["mixer"]["allocation_inverse"], "{:+.4f}"))

    L.append("## 7. Electrical and endurance (model estimates)\n")
    L.append(table(["Point", "Motor current (A)", "Battery power (W)", "Battery current (A)", "Note"], [
        ["Hover", el["hover"]["motor_current_a"], el["hover"]["battery_power_w"], el["hover"]["battery_current_a"],
         f"{el['hover']['endurance_min_estimate']:.1f} min on {el['energy_usable_wh']:.1f} Wh usable"],
        ["100% (maxVelocity)", el["max_throttle"]["motor_current_a"], el["max_throttle"]["battery_power_w"],
         el["max_throttle"]["battery_current_a"], f"{el['max_throttle']['battery_c_rate']:.1f} C"]]))
    L.append("")

    L.append("## 8. Ground physics (Option A, 8° stance)\n")
    L.append("The stance tilts the thrust 8° forward. With λ = vertical thrust / weight:\n")
    L.append("```\nT = λ·W / cos8°,   forward push = T·sin8° = λ·W·tan8°\nN_front + N_rear = W − λ·W,   rolling resistance = Crr·(N_front + N_rear)\n"
             "a = [λ·W·tan8° − Crr·(1 − λ)·W − ½ρ·CdA·v²] / m\nstarts rolling at λ = Crr / (tan8° + Crr)\n```\n")
    L.append(f"Rolling starts at λ = **{gr['lift_fraction_to_start_rolling'] * 100:.2f}%**. Locked point λ = {lock['lift_fraction'] * 100:.1f}%: "
             f"throttle **{lock['throttle_thrust_normalized'] * 100:.2f}%** thrust-normalized ({lock['throttle_speed_normalized'] * 100:.1f}% speed-normalized), "
             f"ω = {lock['omega_rad_s']:.1f} rad/s, forward push {lock['forward_thrust_n']:.4f} N vs rolling resistance {lock['rolling_resistance_n']:.4f} N, "
             f"acceleration from rest **{lock['accel_m_s2']:.3f} m/s²**, top speed **{lock['top_speed_m_s']:.2f} m/s**, "
             f"hoop loads front {lock['normal_front_pair_n']:.3f} N / rear {lock['normal_rear_pair_n']:.3f} N (both > 0: no wheelie, no lift-off).\n")
    L.append(table(["λ", "throttle (thrust-norm.)", "ω (rad/s)", "accel from rest (m/s²)", "top speed (m/s)", "N front (N)", "N rear (N)"],
                   [[f"{r_['lift_fraction']:.4f}", f"{r_['throttle_thrust_normalized'] * 100:.2f}%", f"{r_['omega_rad_s']:.1f}",
                     f"{r_['accel_m_s2']:.4f}", f"{r_['top_speed_m_s']:.2f}", f"{r_['normal_front_pair_n']:.3f}",
                     f"{r_['normal_rear_pair_n']:.3f}"] for r_ in gr["stance_table"]]))
    L.append("\nSteady cruise (the speed settles where drag balances the push):\n")
    L.append(table(["speed (m/s)", "λ needed", "throttle (thrust-norm.)", "ω (rad/s)"],
                   [[r_["speed_m_s"], f"{r_['lift_fraction'] * 100:.2f}%", f"{r_['throttle_thrust_normalized'] * 100:.2f}%",
                     f"{r_['omega_rad_s']:.1f}"] for r_ in gr["cruise_table"]]))
    ref = gr["reference_minimum_tilt"]
    L.append(f"\nReference (Step 1): the minimum thrust tilt that just balances rolling resistance at λ = 27.5% is "
             f"{ref['locked_lift_tilt_deg']:.4f}° (numeric root {ref['numeric_root_deg']:.6f}°). The 8° stance adds the margin for drag and acceleration.\n")
    b = gr["bounce"]
    L.append(f"**Bounce:** at λ = 27.5% gravity holding the hoops down drops to {b['effective_gravity_m_s2']:.3f} m/s². A "
             f"{b['example']['bump_height_m'] * 1000:.0f} mm bump at {b['example']['speed_m_s']} m/s gives a rigid-hoop hop of "
             f"{b['example']['hop_height_m'] * 1000:.1f} mm (vs {b['example']['hop_height_unassisted_m'] * 1000:.1f} mm unassisted); the TPU tread absorbs part. "
             f"**Parking:** the hoops are free, so with motors off the vehicle rolls on slopes steeper than {gr['parked_roll_away_slope_deg']:.2f}°.\n")
    L.append(f"**Steering (D4).** With the crowned low-friction tread (μ = {st['mu_lateral']}), turning on the ground needs "
             f"λ ≥ {st['lift_fraction_to_skid_turn'] * 100:.1f}% (throttle {st['throttle_to_skid_turn_thrust_normalized'] * 100:.1f}%).\n")
    L.append(table(["Grounded turn λ", "throttle", "yaw torque (mN·m)", "scrub (mN·m)", "yaw accel (rad/s²)", "90° turn (s)"],
                   [[t["lift_fraction"], f"{t['throttle_thrust_normalized'] * 100:.1f}%", f"{t['yaw_torque_nm'] * 1000:.1f}",
                     f"{t['scrub_moment_nm'] * 1000:.1f}", f"{t['yaw_accel_rad_s2']:.2f}",
                     f"{t['time_90deg_s']:.2f}" if t["time_90deg_s"] else "—"] for t in st["grounded_turns"]]))
    L.append("\nMicro-hops (pulse, then hold 80% of weight while yawing):\n")
    L.append(table(["pulse throttle", "pulse λ", "apex (mm)", "airtime (s)", "touchdown (m/s)", "max turn per hop"],
                   [[f"{hh['pulse_throttle_thrust_normalized'] * 100:.0f}%", f"{hh['pulse_lift_fraction']:.2f}", f"{hh['apex_m'] * 1000:.1f}",
                     f"{hh['airtime_s']:.3f}", f"{hh['touchdown_speed_m_s']:.3f}", f"{hh['max_turn_deg']:.0f}°"] for hh in st["micro_hops"]]))
    gc = st["gentle_curve"]
    L.append(f"\nGentle curves: differential forward thrust plus prop reaction yaw gives up to {gc['max_yaw_moment_nm'] * 1000:.1f} mN·m at λ = 27.5%. "
             f"With an assumed tread cornering stiffness of {gc['cornering_stiffness_per_n']}/rad, that holds a curve of radius ≈ {gc['min_radius_m']:.1f} m "
             f"({gc['lateral_force_per_hoop_n']:.3f} N lateral per hoop, below the {gc['sliding_limit_per_hoop_n']:.3f} N sliding limit).\n")

    L.append("## 9. Decisions (locked)\n")
    for d in s["decisions"]:
        L.append(f"- **{d['id']}: {d['topic']}.** {d['decision']}." + (f" *Step 2 detail:* {d['step2_detail']}." if d.get("step2_detail") else ""))
    L.append("")

    L.append("## 10. Checks\n")
    L.append(table(["Check", "Result", "Detail"], [[c_["check"], "PASS" if c_["pass"] else "FAIL", c_["detail"]] for c_ in s["checks"]]))
    L.append("")

    L.append("## 11. Verification\n")
    ver = s.get("verification")
    if not ver:
        L.append("Not run yet. Run `python3 analysis/verify_step1.py`, then re-run this script.\n")
    else:
        L.append(f"From `analysis/step1_verification.json` ({ver.get('date', '')}, Webots {ver.get('webots_version', '?')}): "
                 f"{sum(t['pass'] for t in ver['tests'])}/{len(ver['tests'])} pass.\n")
        L.append(table(["Test", "Expected", "Measured", "Error", "Result"],
                       [[t["name"], t["expected"], t["measured"], t.get("error", ""), "PASS" if t["pass"] else "FAIL"] for t in ver["tests"]]))
        L.append("")
    cad = s.get("cad")
    if cad:
        L.append(f"CAD cross-check from `cad/cad_properties.json` ({cad.get('date', '')}):\n")
        L.append(table(["Part", "Watertight", "Volume (cm³)", "CAD mass at material density (g)", "Spec mass (g)", "Principal I (kg·m², spec mass)"],
                       [[k, "yes" if p["watertight"] else "NO", f"{p['volume_m3'] * 1e6:.3f}",
                         f"{p['material_mass_kg'] * 1000:.3f}" if p.get("material_mass_kg") is not None else "—",
                         f"{p['spec_mass_kg'] * 1000:.3f}" if p.get("spec_mass_kg") is not None else "—",
                         ", ".join(f"{x:.3e}" for x in p["principal_inertia_kg_m2"])] for k, p in cad["parts"].items()]))
        L.append("")

    L.append("## 12. Inputs (assumptions, user decisions and sources)\n")
    L.append(table(["Input", "Value", "Unit", "Source"], [[k, str(d["value"]), d["unit"], d["source"]] for k, d in s["inputs"].items()]))
    L.append("\n## 13. Regenerate\n")
    L.append("```\npython3 docs/derive_specs.py\npython3 analysis/verify_step1.py\npython3 cad/generate_parts.py\npython3 docs/derive_specs.py\n```\n")
    return "\n".join(L)


def main():
    specs = derive()
    (DOCS / "specs.json").write_text(json.dumps(specs, indent=2) + "\n")
    (DOCS / "specs.md").write_text(render_md(specs))
    failed = [c for c in specs["checks"] if not c["pass"]]
    p = specs["propulsion"]
    print(f"AUW {specs['mass_budget']['auw_g']:.2f} g | kT {p['kT_N_per_rad_s2']:.4e} | kQ {p['kQ_Nm_per_rad_s2']:.4e} | "
          f"maxVelocity {p['maxVelocity_rad_s']:.1f} | hover {p['hover_omega_rad_s']:.1f} rad/s | stagger "
          f"{specs['geometry']['wheelbase']['stagger_z_m'] * 1000:.3f} mm")
    print(f"checks: {len(specs['checks']) - len(failed)}/{len(specs['checks'])} pass" + (f"; FAILED: {[c['check'] for c in failed]}" if failed else ""))


if __name__ == "__main__":
    main()
