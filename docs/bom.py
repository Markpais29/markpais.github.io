#!/usr/bin/env python3
"""Bill of materials and cost estimate for building the hybrid toroidal drone (first test-flight build).

Quantities, sizes and the mass budget come from docs/specs.json. Part choices and prices
are ASSUMPTIONS: retailer listings seen on PRICE_DATE (source URLs per line), or labelled
estimates where no listing exists (custom carbon, printing services). Prices change; get
live quotes before ordering.

Writes docs/bom.md (readable) and docs/bom.csv (spreadsheet).
Run: python3 docs/bom.py
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
S = json.loads((ROOT / "docs" / "specs.json").read_text())
INP = {k: d["value"] for k, d in S["inputs"].items()}
G, MB, PR, EL = S["geometry"], S["mass_budget"], S["propulsion"], S["electrical"]
PRICE_DATE = "2026-12-16"
CONTINGENCY = 0.15  # shipping, sales tax, small breakage (assumption)
INCH = 0.0254

# ---------------------------------------------------------------- quantities from the spec
N_ROTORS = len(S["conventions"]["motors"])
PROPS_PER_SET = N_ROTORS  # one prop per rotor: 2 CW + 2 CCW
ROLLERS_PER_HOOP = sum(1 for p in MB["parts"] if p["name"].startswith("hoop M1 ") and "roller" in p["name"])
N_ROLLERS = N_ROTORS * ROLLERS_PER_HOOP
MOTOR_SCREWS = 4 * N_ROTORS  # 16 x 16 mm four-hole pattern per motor
ENGAGE_M3 = 0.0035  # thread engagement into the motor base (typical safe depth; check the motor datasheet)
SCREW_LEN = next(L for L in (8, 10, 12, 14, 16, 18, 20)
                 if L / 1000 >= INP["arm_thickness"] + INP["cradle_plate_thickness"] + ENGAGE_M3)
STANDOFF_MM = round(INP["standoff_height"] * 1000)
SPEC_MASS = {  # spec mass per item, g (docs/specs.json mass_budget)
    "motor": INP["motor_mass"] * 1000, "esc": INP["esc_mass"] * 1000, "fc": INP["fc_mass"] * 1000,
    "rx": INP["rx_mass"] * 1000, "camera": INP["camera_mass"] * 1000, "battery": INP["batt_mass"] * 1000,
    "prop": MB["prop_each"]["total_kg"] * 1000, "rim": MB["hoop_each"]["rim_kg"] * 1000,
    "tread": MB["hoop_each"]["tread_kg"] * 1000, "cradle": MB["hoop_each"]["cradle_kg"] * 1000,
}

U = {  # source URLs (retailer listings seen on PRICE_DATE)
    "f60_tm": "https://shop.tmotor.com/products/brushless-motor-for-fpv-drones-60pro-v-2207-5",
    "f60_pyro": "https://pyrodrone.com/products/t-motor-f60-pro-v-1950kv-fpv-drone-motor-grey",
    "f60_spec": "https://www.getfpv.com/t-motor-f60-pro-v-motor-1750kv-1950kv-2020kv-2550kv.html",
    "e55": "https://shop.iflight.com/BLITZ-E55-4-IN-1-2-6S-ESC-Pro1694",
    "e55_rdq": "https://www.racedayquads.com/products/iflight-blitz-e55-55a-2-6s-30x30-4in1-esc",
    "mico55": "https://pyrodrone.com/products/micoair-55a-am32-2-6s-4in1-esc-20x20mm-30x30mm",
    "h743_v3": "https://defiancerc.com/products/matek-h743-slim-h7-30x30-flight-controller-v1-5",
    "h743_eol": "https://www.mateksys.com/?p=7837",
    "h743_v4": "https://pyrodrone.com/products/matek-h743-slim-flight-controller-30x30",
    "rp4tdm": "https://radiomasterrc.com/collections/popular-products/products/rp4td-m-expresslrs-2-4ghz-mini-true-diversity-receiver",
    "rp4tdm_pyro": "https://pyrodrone.com/collections/in-stock-items-only/products/radiomaster-rp4td-m-expresslrs-2-4ghz-mini-true-diversity-receiver",
    "o4": "https://dji.com/o4-air-unit/specs",
    "o4_price": "https://dji.com/media-center/announcements/dji-o4-air-unit",
    "m10q": "https://www.racedayquads.com/products/matek-m10q-5883-gnss-compass?aff=2",
    "m10q_spec": "https://www.rotorama.com/ridici-jednotky/matek-m10-5883-gps-s-kompasem",
    "dri": "https://dronedj.com/2024/03/07/dronetag-remote-id-module-price/?extended-comments=1",
    "rid_rule": "https://ama10.wildapricot.org/resources/REMOTE%20ID%20MODULES%20REPORT%202024.pdf",
    "cnhl": "https://racedayquads.com/products/cnhl-1500mah-120c-4s-ministar-li-po-battery",
    "cnhl_pyro": "https://pyrodrone.com/products/cnhl-ministar-1500mah-14-8v-4s-120c-lipo-battery",
    "hq5043": "https://www.racedayquads.com/products/hq-v1s-5x4-3x3-5-prop-choose-your-color",
    "hq5043_gf": "https://www.getfpv.com/propellers/hqprop-dp-5x4-3x3-pc-v1s-black-propeller-3-blade-2cw-2ccw-bag.html",
    "donut": "https://www.getfpv.com/dalprop-donut-5145-toroidal-propellers-set-of-4.html",
    "mr52": "https://www.elecrow.com/mr52zz-bearing.html",
    "mr52_3r": "https://www.rcjaz.ca/3racing-double-metal-shield-bearing-25-mm-10pcs-3rbmr52zz10-p-90002065.html",
    "boxer": "https://radiomasterrc.com/collections/boxer-radio/products/boxer-radio-transparent-version",
    "boxer_pyro": "https://pyrodrone.com/collections/radios/products/radiomaster-boxer-edgetx-rc-radio-transmitter-choose-version",
    "n3": "https://store.dji.com/product/dji-goggles-n3",
    "isdt": "https://store.flitetest.com/isdt-608ac-charger",
    "isdt_gf": "https://www.getfpv.com/isdt-608ac-smart-battery-charger-ac-50w-dc-200w-8a-w-detachable-power-supply.html",
    "lipobag": "https://betafpv.com/collections/bfcm2023/products/lipo-battery-drone-safety-handbag",
    "smoke": "https://shop.iflight.com/smart-smoke-stopper-xt60-xt30-pro1407",
    "pinecil": "https://pine64.com/?p=158078",
    "pinecil_am": "https://ameridroid.com/collections/kits/brand_pine",
    "tpu": "https://store.sunlu.com/products/moq-3kg-tpu-3d-printer-filament-1kg",
    "pa12cf": "https://shop.polymaker.com/products/fiberon-pa12-cf10",
    "cf_sheet": "https://core-electronics.com.au/carbon-fibre-sheet-3mm-200mm-250mm-html.html.plain.md",
    "cf_cnc": "https://dragonplate.com/cnc-cutting-service",
    "jlc3dp": "https://jlc3dp.com/",
    "protolabs_cf": "https://www.protolabs.com/en-gb/services/3d-printing/plastic/nylon/",
    "tyto": "https://www.tytorobotics.com/pages/series-1580-1585",
}

# ---------------------------------------------------------------- BOM lines
# qty: units bought; lo/hi: price per unit bought (USD); mass: g per unit ON THE DRONE (None = not on the drone)
# spec: key of SPEC_MASS it replaces (None = not in the spec budget); opt: excluded from totals; est: estimate, not a listing
L = []


def line(sec, item, choice, qty, lo, hi, src=(), note="", mass=None, spec=None, opt=False, est=False, on_drone=0):
    L.append(dict(sec=sec, item=item, choice=choice, qty=qty, lo=lo, hi=hi, src=list(src), note=note, mass=mass, spec=spec,
                  opt=opt, est=est, on_drone=on_drone))


A, B, C, D, E, F, Gc = ("A. On the drone (one flight-ready airframe)", "B. Shakedown props (staged first flights)",
                         "C. Spares for the test campaign", "D. Ground equipment", "E. Tools and consumables",
                         "F. Test and safety equipment", "G. Compliance (US example)")
kv = INP["motor_kv"]
line(A, f"Motor, 2207-class {kv:.0f} KV, 16x16 mm M3 mount, M5 prop mount (verify)", "T-Motor F60 Pro V 1950KV", N_ROTORS, 26.90, 32.99,
     [U["f60_tm"], U["f60_pyro"], U["f60_spec"]], "33.9 g incl. cable per listing; rated 6S, run here on 4S per the spec",
     mass=33.9, spec="motor", on_drone=N_ROTORS)
line(A, "4-in-1 ESC, 30.5 x 30.5 mm, 55 A, BLHeli_32, current sensor", "iFlight BLITZ E55 (30x30)", 1, 49.99, 73.99,
     [U["e55"], U["e55_rdq"], U["mico55"]], "low price = MicoAir 55A AM32 alternative; 15.3 g per listing", mass=15.3, spec="esc", on_drone=1)
line(A, "Flight controller, H7, 30.5 x 30.5 mm, microSD logging, dual IMU, barometer", "Matek H743-SLIM V4 (V3 is end-of-life)", 1,
     95.99, 128.99, [U["h743_v4"], U["h743_v3"], U["h743_eol"]],
     "runs ArduPilot, INAV or Betaflight; 7 g (V3 figure); buy from authorised dealers (counterfeit V3 boards reported)",
     mass=7.0, spec="fc", on_drone=1)
line(A, "Receiver, ExpressLRS 2.4 GHz, true diversity", "RadioMaster RP4TD-M", 1, 19.99, 25.99, [U["rp4tdm"], U["rp4tdm_pyro"]],
     "3.3 g with antennas", mass=3.3, spec="rx", on_drone=1)
line(A, "Camera + digital video transmitter", "DJI O4 Air Unit", 1, 109.0, 109.0, [U["o4_price"], U["o4"]],
     "9.2 g with lens mount + 0.75 g antenna; replaces the spec's 4.5 g micro camera, which had no video transmitter",
     mass=9.95, spec="camera", on_drone=1)
line(A, "GNSS + compass (position hold, return-to-home failsafe, speed logging)", "Matek M10Q-5883", 1, 39.99, 51.99,
     [U["m10q"], U["m10q_spec"]], "8 g, 20 x 20 mm; listed end-of-life by Matek, equivalents exist", mass=8.0, on_drone=1)
line(A, "Broadcast Remote ID module (US: required for > 250 g)", "Dronetag DRI", 1, 52.0, 59.0, [U["dri"], U["rid_rule"]],
     "1.5 g; not needed at an FAA-recognised flying site (FRIA); other countries have their own rules", mass=1.5, on_drone=1)
line(A, f"LiPo battery {INP['batt_cells']:.0f}S {INP['batt_capacity_ah'] * 1000:.0f} mAh, XT60 (one on the drone; more in C)",
     "CNHL MiniStar 1500 mAh 4S 120C", 1, 26.49, 30.99, [U["cnhl"], U["cnhl_pyro"]], "189 g incl. lead per listing, 75 x 39.5 x 34.5 mm",
     mass=189.0, spec="battery", on_drone=1)
line(A, "Power wiring: XT60 pigtail 12 AWG, 35 V low-ESR capacitor, 20/26 AWG silicone wire", "any FPV brand", 1, 8.0, 15.0,
     note="inside the spec's 14 g wiring allowance", est=True)
line(A, "Battery straps 20 x 250 mm (x2) + anti-slip pad", "any FPV brand", 1, 5.0, 10.0, note="inside the spec's 14 g wiring allowance",
     est=True)
line(A, "Frame: CNC-cut 3K carbon plates (centre, top, 4 arms), design-for-manufacture version (see flags)",
     "custom: CNC carbon service", 1, 60.0, 160.0, [U["cf_cnc"], U["cf_sheet"]],
     f"spec CF frame {G['center_plate_m'][2] * 1000:.0f} mm centre plate, {INP['arm_thickness'] * 1000:.0f} mm arms; quote needed",
     est=True)
line(A, f"Frame hardware: M3 x {STANDOFF_MM} mm aluminium standoffs, M3 screws, M3 nylon-insert nuts, stack grommets", "M3 kit", 1,
     10.0, 20.0, note=f"spec allowance {INP['frame_hardware_mass'] * 1000:.0f} g", est=True)
line(A, f"Motor screws M3 x {SCREW_LEN} mm, 12.9 steel (pack of 50; {MOTOR_SCREWS} used)", "any", 1, 6.0, 12.0,
     note=f"through {INP['cradle_plate_thickness'] * 1000:.0f} mm cradle plate + {INP['arm_thickness'] * 1000:.0f} mm arm", est=True)
line(A, "Hoop rim: carbon U-channel ring, Ø150 mm, 8 mm wide, with roller race groove", "custom: machined carbon", N_ROTORS,
     40.0, 120.0, [U["cf_cnc"]], f"{SPEC_MASS['rim']:.2f} g each (spec); quote needed", est=True, on_drone=N_ROTORS)
line(A, f"Hoop tread: crowned {INP['tread_thickness'] * 1000:.0f} mm TPU 95A ring", "3D print (service or own printer)", N_ROTORS,
     3.0, 8.0, [U["jlc3dp"], U["tpu"]], f"{SPEC_MASS['tread']:.2f} g each (spec)", est=True, on_drone=N_ROTORS)
line(A, "Rotor cradle (pinch-roller carrier), PA12-CF", "3D print: MJF/SLS service", N_ROTORS, 4.0, 12.0,
     [U["jlc3dp"], U["protolabs_cf"]], f"{SPEC_MASS['cradle']:.2f} g each (spec); STL in cad/", est=True, on_drone=N_ROTORS)
line(A, f"Rollers: {G['cradle']['roller']['type']} bearings (pack of 16; {N_ROLLERS} used)", "MR52ZZ 16-pack", 1, 6.0, 10.0,
     [U["mr52"], U["mr52_3r"]], f"{ROLLERS_PER_HOOP} per hoop: support + keeper at ±{G['cradle']['station_angle_deg']:.0f}°")
line(A, f"Roller pins: M2 x 8 stainless screws + M2 nylon-insert nuts ({N_ROLLERS} used)", "M2 kit", 1, 8.0, 15.0, est=True)
line(A, "Toroidal props, 3 closed loops, Ø127 mm, PA12-CF (one set: 2 CW + 2 CCW)", "3D print: MJF/SLS service", PROPS_PER_SET,
     8.0, 25.0, [U["jlc3dp"], U["protolabs_cf"]], f"{SPEC_MASS['prop']:.2f} g each (spec); STLs in cad/; quote needed",
     est=True, on_drone=PROPS_PER_SET)
line(A, "Fit-check prints in MJF PA12 (frame, rim, cradle) before ordering carbon", "3D print service", 1, 30.0, 80.0, [U["jlc3dp"]],
     "catches fit errors before the expensive parts", est=True)
line(A, "Printed TPU mounts (camera, GPS, antennas)", "3D print", 1, 5.0, 15.0, est=True)

line(B, f"Conventional tri-blade 5 x 4.3 in props (same Ø{G['prop']['diameter_m'] * 1000:.0f} mm, pitch {INP['prop_pitch'] / INCH:.1f} in), 4-packs",
     "HQProp 5x4.3x3 V1S", 4, 3.69, 5.49, [U["hq5043"], U["hq5043_gf"]],
     "3.81 g each; known thrust, molded and balanced: use for tuning and the first hovers, then switch to the toroidal props")

line(C, "Extra LiPo batteries (4 in total)", "CNHL MiniStar 1500 mAh 4S 120C", 3, 26.49, 30.99, [U["cnhl"], U["cnhl_pyro"]])
line(C, "Extra toroidal props (16 in total = 4 sets)", "3D print: MJF/SLS service", 12, 8.0, 25.0, est=True)
line(C, "Spare motors", "T-Motor F60 Pro V 1950KV", 2, 26.90, 32.99, [U["f60_tm"], U["f60_pyro"]])
line(C, "Spare hoop rims", "custom: machined carbon", 2, 40.0, 120.0, est=True)
line(C, "Spare treads", "3D print", 4, 3.0, 8.0, est=True)
line(C, "Spare cradles", "3D print: MJF/SLS service", 4, 4.0, 12.0, est=True)
line(C, "Spare MR52ZZ bearings (16-pack)", "MR52ZZ 16-pack", 1, 6.0, 10.0, [U["mr52"]])
line(C, "Spare arm/plate set", "custom: CNC carbon service", 1, 25.0, 60.0, est=True)
line(C, "Spare M5 nylon-insert prop nuts (10)", "any", 1, 4.0, 8.0, est=True)

line(D, "Radio transmitter, ExpressLRS 2.4 GHz, EdgeTX", "RadioMaster Boxer ELRS", 1, 159.99, 207.99, [U["boxer"], U["boxer_pyro"]])
line(D, "18650 cells for the radio (x2)", "any protected 18650", 1, 10.0, 20.0, est=True)
line(D, "FPV goggles for the O4 link", "DJI Goggles N3", 1, 229.0, 229.0, [U["n3"]], "optional for the line-of-sight first hovers")
line(D, "LiPo charger, AC/DC, balance charging", "ISDT 608AC", 1, 59.99, 64.99, [U["isdt"], U["isdt_gf"]])
line(D, "LiPo safety bag", "any", 1, 6.99, 7.95, [U["lipobag"]])
line(D, "Smoke stopper, XT60 (first power-up of every new build)", "iFlight Smart Smoke Stopper", 1, 7.99, 10.99, [U["smoke"]])
line(D, "LiPo cell checker", "any", 1, 4.0, 8.0, est=True)

line(E, "Soldering iron (USB-C)", "Pinecil V2", 1, 25.99, 37.95, [U["pinecil"], U["pinecil_am"]])
line(E, "USB-C PD power supply, 65 W, for the iron", "any", 1, 15.0, 25.0, est=True)
line(E, "Solder 63/37 + flux", "any", 1, 12.0, 20.0, est=True)
line(E, "Hex drivers 1.5 / 2.0 / 2.5 mm", "any", 1, 15.0, 25.0, est=True)
line(E, "8 mm nut driver (M5 prop nuts)", "any", 1, 6.0, 10.0, est=True)
line(E, "Multimeter", "any", 1, 20.0, 40.0, est=True)
line(E, "Digital calipers", "any", 1, 15.0, 25.0, est=True)
line(E, "0.01 g scale (weigh every part against the spec)", "any", 1, 12.0, 20.0, est=True)
line(E, "Prop balancer", "any magnetic balancer", 1, 8.0, 15.0, est=True)
line(E, "Wire strippers + flush cutters", "any", 1, 12.0, 20.0, est=True)
line(E, "Consumables: heat-shrink, zip ties, Loctite 243, Kapton, foam tape", "any", 1, 25.0, 40.0, est=True)
line(E, "TPU 95A filament 1 kg (only if you print treads and mounts yourself)", "SUNLU / Overture TPU 95A", 1, 20.69, 25.99,
     [U["tpu"]], opt=True)
line(E, "PA12-CF filament 500 g (only with a hardened-nozzle printer; services are better for props)", "Polymaker Fiberon PA12-CF10",
     1, 67.35, 88.35, [U["pa12cf"]], opt=True)

line(F, "Thrust and spin stand (DIY): 5 kg load cell + HX711, microcontroller, optical tachometer, printed rig, polycarbonate shield",
     "DIY", 1, 60.0, 110.0, note="measures the real toroidal-prop thrust (the spec's Ct is an assumption) and spin-tests printed props",
     est=True)
line(F, "Professional thrust stand", "Tyto Robotics Series 1585", 1, 0.0, 0.0, [U["tyto"]], "price by quote only", opt=True)
line(F, "Safety glasses", "any", 1, 8.0, 15.0, est=True)
line(F, "Tether for the first hover (braided line + ground anchor)", "any", 1, 10.0, 20.0, est=True)
line(F, "LiPo storage: metal ammo can or sand bucket", "any", 1, 15.0, 30.0, est=True)

line(Gc, "FAA recreational registration (3 years) + TRUST test (free)", "FAA DroneZone", 1, 5.0, 5.0, est=True)


# ---------------------------------------------------------------- checks and performance of the recommended build
def checks():
    r_in = G["hoop"]["rim_inner_radius_m"]
    need = INP["prop_tip_clearance_min"]
    props = {"printed toroidal (CAD)": G["prop"]["diameter_m"], "HQProp 5x4.3x3": 5 * INCH, "DALProp/Foxeer Donut 5145": 5.1 * INCH}
    out = []
    for name, d in props.items():
        c = r_in - d / 2
        out.append((f"Prop tip to rim clearance, {name}", f"{c * 1000:.2f} mm", f">= {need * 1000:.0f} mm", c >= need - 1e-9))
    mx, nat = EL["max_throttle"], PR["natural_full_throttle"]
    out.append(("ESC current per motor at the spec throttle cap / at uncapped full throttle",
                f"{mx['motor_current_a']:.1f} A / {nat['motor_current_a']:.1f} A", "<= 55 A", nat["motor_current_a"] <= 55))
    out.append(("Battery discharge at the spec throttle cap", f"{mx['battery_current_a']:.1f} A = {mx['battery_c_rate']:.1f} C",
                "<= 120 C rating", mx["battery_c_rate"] <= 120))
    v_full = 4.2 * INP["batt_cells"]
    p1c = v_full * INP["batt_capacity_ah"]
    out.append(("Charger power for a 1C charge", f"{p1c:.1f} W", "<= 50 W (ISDT 608AC on AC)", p1c <= 50))
    eng = SCREW_LEN / 1000 - INP["arm_thickness"] - INP["cradle_plate_thickness"]
    out.append(("Motor screw thread into the motor base", f"{eng * 1000:.1f} mm (M3 x {SCREW_LEN})",
                "check the motor's max screw depth", None))
    out.append(("Prop bore vs motor shaft", f"{2 * INP['prop_hub_r_in'] * 1000:.1f} mm bore (M5)",
                "F60 Pro V listing gives a 4 mm shaft diameter: confirm the prop mount is M5", None))
    out.append(("Prop hub length on the shaft", f"{INP['prop_hub_height'] * 1000:.1f} mm hub + M5 nut",
                "measure the threaded shaft above the bell", None))
    return out


def performance():
    by_spec = {}
    for ln in L:
        if ln["on_drone"] and ln["mass"] is not None:
            by_spec[ln["item"]] = (ln["mass"] * ln["on_drone"], (SPEC_MASS[ln["spec"]] * ln["on_drone"]) if ln["spec"] else 0.0)
    delta = sum(m - s for m, s in by_spec.values())
    auw_spec = MB["auw_g"]
    auw = auw_spec + delta
    w = auw / 1000 * INP["g"]
    t_max = PR["thrust_max_per_motor_n"]
    twr = N_ROTORS * t_max / w
    hover = w / (N_ROTORS * t_max)
    t_need = PR["twr_at_100pct"] * w / N_ROTORS
    limit = math.sqrt(t_need / PR["kT_N_per_rad_s2"]) / PR["natural_full_throttle"]["omega_rad_s"]
    endurance = EL["hover"]["endurance_min_estimate"] * (auw_spec / auw) ** 1.5
    return dict(rows=by_spec, delta=delta, auw=auw, auw_spec=auw_spec, twr=twr, hover=hover, limit=limit,
                limit_spec=PR["natural_full_throttle"]["output_limit_equivalent"], endurance=endurance)


# ---------------------------------------------------------------- output
def money(x):
    return f"${x:,.0f}" if x >= 100 else f"${x:,.2f}"


def main():
    secs = []
    for ln in L:
        if ln["sec"] not in secs:
            secs.append(ln["sec"])
    tot = {s: [0.0, 0.0] for s in secs}
    for ln in L:
        if not ln["opt"]:
            tot[ln["sec"]][0] += ln["qty"] * ln["lo"]
            tot[ln["sec"]][1] += ln["qty"] * ln["hi"]
    sub = [sum(v[0] for v in tot.values()), sum(v[1] for v in tot.values())]
    cont = [x * CONTINGENCY for x in sub]
    grand = [a + b for a, b in zip(sub, cont)]
    perf = performance()
    chk = checks()

    with open(ROOT / "docs" / "bom.csv", "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["section", "item", "choice", "qty", "unit_usd_low", "unit_usd_high", "total_usd_low", "total_usd_high",
                     "estimate", "optional", "mass_g_each_on_drone", "notes", "sources"])
        for ln in L:
            wr.writerow([ln["sec"], ln["item"], ln["choice"], ln["qty"], f"{ln['lo']:.2f}", f"{ln['hi']:.2f}",
                         f"{ln['qty'] * ln['lo']:.2f}", f"{ln['qty'] * ln['hi']:.2f}", ln["est"], ln["opt"],
                         "" if ln["mass"] is None else ln["mass"], ln["note"], " ".join(ln["src"])])

    md = [f"# Bill of materials: hybrid toroidal drone, first test-flight build",
          "",
          f"Generated by `docs/bom.py` from `docs/specs.json` (spec v{S['meta']['spec_version']}). Prices in USD, seen on "
          f"{PRICE_DATE}. **Prices are assumptions**: a retailer listing (linked), or marked *est.* where no listing exists "
          "(custom carbon, print services, generic tools). Get live quotes before ordering.",
          "",
          "## Totals",
          "",
          "| Section | Low | High |", "|---|---:|---:|"]
    md += [f"| {s} | {money(v[0])} | {money(v[1])} |" for s, v in tot.items()]
    md += [f"| Subtotal | {money(sub[0])} | {money(sub[1])} |",
           f"| Contingency {CONTINGENCY:.0%} (shipping, tax, breakage) | {money(cont[0])} | {money(cont[1])} |",
           f"| **Total** | **{money(grand[0])}** | **{money(grand[1])}** |", "",
           f"The drone itself (section A) is {money(tot[A][0])}–{money(tot[A][1])}. Sections D–F are one-time equipment you keep "
           "for later builds.", ""]
    for s in secs:
        md += [f"## {s}", "", "| Item | Choice | Qty | Unit | Line | Notes |", "|---|---|---:|---:|---:|---|"]
        for ln in (x for x in L if x["sec"] == s):
            unit = money(ln["lo"]) if ln["lo"] == ln["hi"] else f"{money(ln['lo'])}–{money(ln['hi'])}"
            tl, th = ln["qty"] * ln["lo"], ln["qty"] * ln["hi"]
            tline = money(tl) if tl == th else f"{money(tl)}–{money(th)}"
            if ln["lo"] == 0 and ln["hi"] == 0:
                unit = tline = "quote"
            tags = (" *est.*" if ln["est"] else "") + (" *optional, not in total*" if ln["opt"] else "")
            links = " ".join(f"[{k + 1}]({u})" for k, u in enumerate(ln["src"]))
            note = "; ".join(x for x in (ln["note"], links) if x)
            md.append(f"| {ln['item']}{tags} | {ln['choice']} | {ln['qty']} | {unit} | {tline} | {note} |")
        md.append("")
    md += ["## Mass and performance of this build (computed from the spec model)", "",
           "Parts whose real mass differs from the spec budget:", "",
           "| Item | This build | Spec | Change |", "|---|---:|---:|---:|"]
    for item, (m, sp) in perf["rows"].items():
        md.append(f"| {item} | {m:.1f} g | {sp:.1f} g | {m - sp:+.1f} g |")
    md += ["",
           f"- All-up weight: **{perf['auw']:.1f} g** (spec {perf['auw_spec']:.1f} g, {perf['delta']:+.1f} g).",
           f"- With the spec motor output limit ({perf['limit_spec']:.1%}): thrust-to-weight **{perf['twr']:.2f}** (spec "
           f"{PR['twr_at_100pct']}), hover at **{perf['hover']:.1%}** throttle (spec {PR['hover_throttle_thrust_normalized']:.1%}).",
           f"- To keep thrust-to-weight {PR['twr_at_100pct']}, raise the output limit to **{perf['limit']:.1%}** (the motors "
           f"reach {PR['natural_full_throttle']['twr']:.2f} uncapped).",
           f"- Hover endurance scales to about **{perf['endurance']:.1f} min** (spec {EL['hover']['endurance_min_estimate']:.1f} "
           "min; mass scaling only, the extra avionics power is not included).",
           "- To keep the simulation honest, weigh every part and put the measured masses into `docs/derive_specs.py`, then "
           "re-run the pipeline (CLAUDE.md).", "",
           "## Fit and sizing checks (computed)", "", "| Check | Value | Requirement | Result |", "|---|---|---|---|"]
    for name, val, req, ok in chk:
        md.append(f"| {name} | {val} | {req} | {'pass' if ok else ('FAIL' if ok is False else 'measure')} |")
    md += ["",
           "## Design-for-manufacture flags (resolve before ordering carbon)", "",
           f"1. **Frame arms.** The CAD arms are inclined {math.degrees(G['arms']['M1']['incline_rad']):.1f}° with level motor "
           "pads. That shape cannot be cut from flat carbon plate. A buildable version keeps the ±"
           f"{G['wheelbase']['stagger_z_m'] * 1000:.1f} mm hub stagger with flat parts: rear arms on the bottom deck, front arms on a "
           f"deck {2 * G['wheelbase']['stagger_z_m'] * 1000:.1f} mm higher, joined by standoffs. That is a spec and CAD change, "
           "so it needs its own step and a re-verification.",
           "2. **Carbon channel rims.** The rim is a custom U-section ring with a roller race groove. Likely routes: lathe-turned "
           "from rings cut out of 8 mm carbon plate, or from a large carbon tube. Neither is stock; get quotes. Print PA12 "
           "copies first to check the fit.",
           f"3. **Printed toroidal props.** They spin up to {PR['maxVelocity_rpm']:.0f} rpm at the spec cap. Print them by MJF or "
           f"SLS, balance them, and spin-test them at 120% ({1.2 * PR['maxVelocity_rpm']:.0f} rpm) behind a shield before they fly.",
           "4. **Camera.** The spec's 4.5 g downward micro camera has no video transmitter. This BOM uses a DJI O4 Air Unit "
           "instead, which adds mass (see above).",
           "5. **Rolling mode.** Ground driving needs the Step 4 controller. The first test flight is air-only.",
           "6. **Commercial toroidal props** (DALProp/Foxeer Donut 5145) are 2-loop, 5.1 in props. They fail the 8 mm tip "
           "clearance in this hoop (see the checks), so they are not in this BOM.", "",
           "## Recommended first-flight setup", "",
           "1. Weigh every part; update the spec masses and re-run the pipeline.",
           "2. Thrust-stand one conventional 5x4.3x3 prop and one printed toroidal prop. Put the measured toroidal thrust "
           "penalty into the spec (it is assumed at 12% today).",
           "3. Spin-test and balance the toroidal props.",
           "4. First power-up through the smoke stopper. Bench-check motor order and spin directions against the spec "
           "(M1 front-right CCW, M2 rear-right CW, M3 rear-left CCW, M4 front-left CW).",
           f"5. Set the motor output limit to about {perf['limit']:.0%} (Betaflight `motor_output_limit`, or the equivalent "
           "output cap in ArduPilot). ArduPilot on the H743 gives microSD logs, ESC telemetry, GPS failsafe and Lua scripting "
           "for a later rolling mode. Betaflight is the quickest to tune.",
           "6. Tethered hover with the conventional props, tune, review the logs. Then repeat with the toroidal props, then fly "
           "line-of-sight, then FPV.", ""]
    (ROOT / "docs" / "bom.md").write_text("\n".join(md))
    print(f"wrote docs/bom.md, docs/bom.csv: {len(L)} lines; total {money(grand[0])}-{money(grand[1])} "
          f"(drone {money(tot[A][0])}-{money(tot[A][1])}); AUW {perf['auw']:.1f} g, TWR {perf['twr']:.2f} at the spec limit")
    for name, val, req, ok in chk:
        print(f"  {'pass ' if ok else ('FAIL ' if ok is False else 'check')}  {name}: {val} ({req})")


if __name__ == "__main__":
    main()
