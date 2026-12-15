# PROJECT_STATE: Hybrid air-ground drone with toroidal props

| | |
|---|---|
| Last updated | 2026-12-15 |
| Current step | **Step 2: parametric CAD (done).** Step 1 decisions D1–D4 are locked. Waiting for Step 3. |
| Branch | `claude/nifty-galileo-s4ewl9` |
| Source of truth | `docs/specs.json` (from `docs/derive_specs.py`, spec v1.1.0). CAD in `cad/` is generated from it. |

---

## 1. Workspace rules

1. **After every prompt**, update this file with:
   - the exact file paths created or modified (section 9, newest first);
   - verified numerical parameters (section 5);
   - assumptions and coordinate conventions (sections 4 and 6).
2. **One coordinate convention everywhere** (section 4). Any exception is written into section 4 before it is used.
3. **"Verified" means checked.** A number goes in section 5 only after a script computed it or Webots measured it, and its source is cited.
4. **One step at a time.** Nothing for step N+1 is written until the user gives that step.
5. **No magic numbers.** CAD and Webots scripts read `docs/specs.json`. To change a number, change an input in `docs/derive_specs.py`, then regenerate:

   ```
   python3 docs/derive_specs.py
   python3 analysis/verify_step1.py
   python3 cad/generate_parts.py
   python3 docs/derive_specs.py
   ```

## 2. Vehicle concept and locked decisions

- **Airframe:** 5-inch quad with 3-blade closed-loop **toroidal props** (radius 63.5 mm, PA12-CF), 2207 1950KV motors and a 4S 1500 mAh LiPo.
- **Hoops:** each rotor sits inside a **passive free-spinning spokeless hoop**: a CF channel rim with a crowned 2 mm TPU tread.
- **Option A:** on the ground the vehicle rolls on the hoops, driven by thrust; in the air it uses standard vertical lift.

| ID | Decision (user sign-off, Step 1) | How it is implemented (Step 2) |
|---|---|---|
| D1 | TWR 2.6; hover at 38.5% throttle (thrust-normalized) | `maxVelocity` 1900.17 rad/s |
| D2 | Spokeless rim on miniature bearing rollers below the prop plane | 2 pinch-roller stations per hoop at ±62° from bottom dead centre. Each station has a **support roller** in the inner race groove plus a **keeper roller** on the tread, so the hoop is held both on the ground and hanging in flight. |
| D3 | Staggered hoops, 8° nose-down stance | Whole rotor modules (motor + prop + hoop + cradle) are staggered **front +11.243 mm, rear −11.243 mm** in body z by the arm drops. Each hoop stays concentric with its prop, so R_hoop stays 75.0 mm and tip clearance 8.0 mm. All 4 hoops touch z = 0 at 8°. |
| D4 | Low-friction crowned TPU tread + micro-hop yaw turns + differential forward-thrust pulsing for wide curves | Tread crown 0.8 mm, μ_lateral 0.5. Hop and turn numbers are in 5.3. |

**Correction:** the Step 1 note "front lower, rear higher" was wrong in body-frame terms. For a nose-down stance the **front** modules sit **higher** in the body frame.

Tests requested earlier (not yet run): road driving, hover and stability, payload, wind and gusts, flight time.

## 3. Directory layout

| Path | Contents |
|---|---|
| `docs/` | `derive_specs.py`, `specs.json`, `specs.md` |
| `cad/` | `generate_parts.py`, `cad_properties.json`, `assembly_preview.png`, and 7 STLs in metres: `rolling_hoop.stl` (rim and tread fused), `rolling_hoop_rim_cf.stl`, `rolling_hoop_tread_tpu.stl`, `rotor_cradle.stl`, `toroidal_prop_ccw.stl`, `toroidal_prop_cw.stl`, `central_frame.stl` |
| `webots/protos/` | `HybridToroidalDrone.proto` (not yet written) |
| `webots/worlds/` | `test_arena.wbt` (not yet written) |
| `webots/controllers/hybrid_controller/` | `hybrid_controller.py`, `pid.py`, `mixer.py` (not yet written) |
| `analysis/` | `verify_step1.py`, `step1_verification.json`, `step1_layout.png`, `step1_thrust_model.png`, `step1_rolling.png` |
| `requirements.txt` | numpy, matplotlib, scipy, trimesh, manifold3d |
| `.mcp.json` | `webots` MCP server (webotMCP) |
| `PROJECT_STATE.md`, `CLAUDE.md` | Rules and state |

## 4. Coordinate conventions (locked)

| Item | Convention |
|---|---|
| World frame | Webots **ENU**: +x East, +y North, +z Up; g = 9.81 m/s² along −z. |
| Body frame | **FLU**: +x forward, +y left, +z up. |
| Body origin | **Centroid of the 4 rotor hub centres.** Front hubs are at z = +11.243 mm, rear hubs at z = −11.243 mm. The CG is at (+0.103, 0, −3.401) mm. |
| Ground stance | Body pitched **+8° (nose down)**; origin 75.0 mm above ground. p_world = Ry(8°)·p_body + (0, 0, 0.075). Webots `rotation 0 1 0 0.139626`, `translation 0 0 0.075`. In flight the body is level. |
| CAD frame | Same axes as the body frame. Meshes are in **metres**, z-up. Each STL is in its own part frame (below). |
| STL part frames | Hoop, cradle and props: origin at the **rotor hub centre**; the hoop axis is +y and the prop spin axis +z. The cradle is left-handed (webs on +y): left rotors M3/M4 use it as-is, right rotors M1/M2 rotate it 180° about z. Frame: body frame. Details in `cad/cad_properties.json → part_frames`. |
| Units | SI everywhere (CAD is built in mm and exported in m). |
| Attitude | Roll φ about +x, pitch θ about +y, yaw ψ about +z; R = Rz(ψ)·Ry(θ)·Rx(φ). +roll = left side up, +pitch = nose down. Matches Webots `InertialUnit` exactly (verified). |
| Body rates | p, q, r = Webots `Gyro` x, y, z (signs verified). |
| Spin sign | +1 = CCW seen from above. |
| Motors | **M1 front-right CCW (+x, −y, +δ); M2 rear-right CW (−x, −y, −δ); M3 rear-left CCW (−x, +y, −δ); M4 front-left CW (+x, +y, +δ)**, with δ = 11.243 mm. Webots devices `m1`…`m4`. Props: M1 and M3 use `toroidal_prop_ccw.stl`; M2 and M4 use `toroidal_prop_cw.stl`. |
| Webots Propeller | `shaftAxis 0 0 1`; `thrustConstants [+kT, 0]` for CCW and `[−kT, 0]` for CW; `torqueConstants [+kQ, 0]` for all; `centerOfThrust` at the hub (x, y, ±δ). |
| Hoops | Vertical rings in the body x-z plane through each hub, rotating about +y. Webots: a `HingeJoint` with axis 0 1 0 and its anchor at the hub. |
| Throttle | **Thrust-normalized** u = T/T_max (PX4); speed-normalized u_ω = √u. |
| Inertia | About the CG, body axes, kg·m². Webots `[Ixx Iyy Izz, Ixy Ixz Iyz]`, always with `centerOfMass`. |
| Mixer | [F, τx, τy, τz] = A·[T1…T4] about the CG (vertical thrust: the stagger adds no moment). |

## 5. Verified parameters and facts

Sources:

- **"computed"**: produced by `docs/derive_specs.py`.
- **"MC"**: Monte Carlo re-computation in `analysis/verify_step1.py`.
- **"Webots"**: Webots R2025a headless bench. `analysis/step1_verification.json` has **20/20 pass**.
- **"CAD"**: measured on the meshes by `cad/generate_parts.py` → `cad/cad_properties.json`.

`specs.json → checks` are **16/16 pass**.

### 5.1 Webots behaviour (Webots)

- **Propeller thrust and torque:** thrust = t1·|ω|·ω along `shaftAxis`; reaction torque on the body = −q1·|ω|·ω (Step 0).
- **Physics node:** `inertiaMatrix` without `centerOfMass` falls back to identity inertia (Step 0).
- **Propeller spin-up:** with no helix `Physics`, the spin-up rate is min(`acceleration`, `maxTorque` / 1 kg·m²). So the spec uses `acceleration` for rotor dynamics and a large `maxTorque` (Step 1). In one scratch test, a helix *with* a `Physics` node produced no thrust.
- **InertialUnit:** follows the Z-Y-X convention exactly; **Gyro** signs match (Step 1).
- **Product of inertia:** with the staggered layout, a pure roll torque produces 0.301 rad/s² of yaw acceleration through Ixz. Webots reproduces the full α = I⁻¹τ vector to within 0.09% (Step 2).

### 5.2 Mass, geometry and mass properties (computed; MC and CAD cross-checks)

| Parameter | Value | Check |
|---|---|---|
| **All-up weight** | **572.422 g** (5.61546 N) | MC sum within 1e-7 kg |
| Mass groups | frame 111.053 g (incl. 12 g hardware), electronics 42.5, battery 185.0, motors 134.0, props 23.449, hoops 76.420 | — |
| Hoop assemblies | 19.105 g each = CF rim 8.276 + TPU tread 6.229 + cradle 3.0 + rollers/pins 1.6 → **13.35% of AUW** (limit 15%) | Rim and tread exact (revolved-profile integrals); CAD volume × density matches to 0.0% |
| Prop (spec) | 5.862 g each (analytic) | CAD 5.670 g (−3.3%) |
| Hoop radii | rim inner 71.5, race floor 72.0, tread seat 73.0, wall top 73.8, **crown 75.0 mm**; rim 8 mm wide; race groove 3.6 mm wide (2.6 mm floor) × 0.5 mm deep | CAD |
| Prop tip clearance | 8.0 mm design. CAD measures 7.95 mm from the sweep envelope, which includes a 0.05 mm vertical margin. | CAD |
| Wheelbase | x = ±80.0 mm, y = ±80.0 mm; diagonal 226.3 mm. From the CG: dx +79.897 / −80.103, dy ±80.0 | — |
| Stagger | front hubs +11.243 mm, rear −11.243 mm (= 80·tan 8°); coplanar hoop centres 161.572 mm apart | CAD hoop gap 11.57 mm |
| Stance | All hoop bottoms at 0.000 mm. Fuselage clearance **38.38 mm** (was 44.5 mm level). Cradle **26.39 mm**, rollers/pins 26.89 mm, motors 49.29 mm. | CAD (meshes), spec (points) |
| Downward camera | Clear cone **±66.4°** (CAD) / ±66.1° (spec points). First obstruction: M2 hoop tread. | CAD |
| CG (body) | (+0.103071, 0, −3.40051) mm | MC within 0.01 mm |
| Rigid inertia about CG | Ixx 2.14534e-3, Iyy 2.41424e-3, Izz 3.75422e-3, **Ixz −2.35377e-4** kg·m² | MC within 0.02%; Webots α vector within 0.09% |
| Effective flight inertia | Iyy 2.10445e-3 (hoops spin freely about y) | — |
| Webots body Solid | mass 0.514402 kg; CoM (0.000114696, 0, −0.00378406) m; inertia [1.61074e-3 1.72504e-3 2.85637e-3, 0 −1.83213e-4 0] | — |
| Webots hoop Solid (×4) | mass 0.0145051 kg; inertia [3.87982e-5 7.74471e-5 3.87982e-5, 0 0 0]; HingeJoint axis 0 1 0 at the hub | CAD mesh agrees to 5 significant figures |

### 5.3 Propulsion, electrical and ground (computed; Webots where noted)

| Parameter | Value | Check |
|---|---|---|
| Toroidal Ct / Cp | 0.125234 / 0.0713917 (FM 0.495) | — |
| **kT** | **1.01091e-6 N/(rad/s)²** | Webots: hover 0.0000 m/s², full throttle 15.6960 m/s² |
| **kQ** | **1.16483e-8 N·m/(rad/s)²**; kQ/kT = 0.0115226 m | Webots: yaw α vector within 0.02% |
| **maxVelocity** | **1900.17 rad/s** (18,145 rpm); max thrust 3.65005 N per motor | Webots |
| Hover | 1178.44 rad/s, 1.40387 N per motor, throttle 38.46% (62.02% speed-normalized) | Webots |
| Natural full throttle | 2527 rad/s, TWR 4.60. The cap is a 75% speed limit. | — |
| Rotor inertia / spin-up | Analytic 7.99464e-6 kg·m² → Webots `acceleration` **22000** rad/s². CAD prop (scaled to spec mass) 5.58362e-6 + bell 2.52983e-6 = 8.11345e-6 kg·m² → implied 22,149 rad/s² (+0.7%). | CAD |
| Webots motor | `maxVelocity 1900.17`, `acceleration 22000`, `maxTorque 1e5` (physical peak 0.1959 N·m) | Webots |
| Mixer A⁻¹ (rows M1–M4; F, τx, τy, τz) | M1 [0.250322, −3.125, −3.125, −21.6965]; M2 [0.249678, −3.125, 3.125, 21.6965]; M3 [0.249678, 3.125, 3.125, −21.6965]; M4 [0.250322, 3.125, −3.125, 21.6965] | Webots signs |
| Electrical (model) | Hover 125.05 W → **8.5 min**. 100% capped: 421.8 W, 28.5 A, 19.0 C. | — |
| Rolling start (8° stance) | λ = 12.46% (throttle 4.84%) | — |
| **Locked rolling point λ = 27.5%** | Throttle **10.68%** (32.7% speed-normalized), ω 621.0 rad/s, forward push 0.2170 N vs rolling resistance 0.0814 N. **Accel from rest 0.237 m/s², top speed 4.89 m/s.** Loads front 2.063 N / rear 2.008 N. | — |
| Stance table (λ → throttle, accel, top speed) | 15% → 5.83%, 0.040 m/s², 2.01 m/s; 20% → 7.77%, 0.119, 3.46; 25% → 9.71%, 0.198, 4.47; 30% → 11.65%, 0.276, 5.28 | — |
| Steady cruise (speed → λ, throttle) | 1 m/s → 13.1%, 5.08%; 2 → 15.0%, 5.82%; 3 → 18.1%, 7.04%; 4 → 22.5%, 8.75%; 5 → 28.2%, 10.95% | — |
| Reference minimum tilt | 3.0183° at λ = 27.5% (Step 1); a numeric root agrees to 1e-9° | — |
| Bounce / parking | Effective gravity 7.11 m/s². 5 mm bump at 2 m/s → 36.2 mm rigid hop. Rolls away on slopes > 1.15° with motors off. | — |
| Ground steering | Skid-turn threshold **λ = 77.6% (throttle 30.2%)**. Grounded turns at λ 0.85/0.90/0.95 make a 90° turn in 1.05/0.81/0.69 s. **Micro-hops** at 65/70/75% throttle (0.1 s pulse, then 80% lift): apex 144/197/258 mm, airtime 0.82/0.95/1.08 s, up to 133/178/230° of turn per hop, touchdown 0.75/0.88/1.01 m/s. Gentle curves: radius ≥ 5.2 m (tread cornering stiffness 7/rad assumed). | — |
| PID gains | None yet. | — |

### 5.4 CAD results (CAD)

| Part | Watertight | Volume (cm³) | CAD mass (material) | Spec mass | Bounding box (mm) | Principal I at spec mass (kg·m²) |
|---|---|---|---|---|---|---|
| `rolling_hoop.stl` (fused) | yes | 10.4873 | — | 14.505 g | 150.0 × 8.0 × 150.0 | 3.8798e-5, 3.8798e-5, 7.7446e-5 |
| CF rim | yes | 5.3391 | 8.276 g | 8.276 g | 147.6 × 8.0 × 147.6 | 2.1775e-5, 2.1775e-5, 4.3438e-5 |
| TPU tread | yes | 5.1482 | 6.229 g | 6.229 g | 150.0 × 6.4 × 150.0 | 1.7023e-5, 1.7023e-5, 3.4009e-5 |
| `rotor_cradle.stl` | yes | 3.0424 | 3.499 g | 3.0 g (+16.6%) | 143.0 × 22.0 × 10.4 | 9.2548e-8, 3.8499e-6, 3.9222e-6 |
| `toroidal_prop_ccw/cw.stl` | yes | 4.9303 | 5.670 g | 5.862 g (−3.3%) | 108.6 × 112.4 × 9.0 | 2.8198e-6, 2.8198e-6, 5.5836e-6 |
| `central_frame.stl` | yes | 57.8606 | 89.684 g (CF) | 99.053 g CF (−9.5%) | 184.0 × 184.0 × 43.2 | 2.0512e-4, 2.3461e-4, 4.1976e-4 |

**Assembly checks:**

- **Interference:** 57 bodies (frame, electronics, props, hoops, cradles, motors, 16 rollers, 16 pins), 174 bounding-box pairs tested, **0 interferences**. Every touching pair is an intended contact.
- **Rotor sweep:** 0 hits on any part. Clearance from sweep to own rim 7.95 mm, to tread 9.43 mm, to frame 7.18 mm, to cradle 24.45 mm.
- **Roller fits:** support roller to race 0.11 mm; keeper roller to tread 0.11 mm; cradle web to rim side 1.0 mm.
- **Prop pitch sense:** the CCW mesh's correlation between azimuth offset and z is +0.904, and the CW mirror's is −0.899 (CCW: leading edge up, thrust +z).
- **Prop size:** max radius 63.502 mm. The loops clear the motor bell by **0.42 mm**.

## 6. Assumptions (unverified inputs)

The full list is in `docs/specs.md` section 12. Main ones:

- **Ct anchor:** 1359 g at 31,268 rpm (web-search summary; page not read). Cp comes from FM 0.60. The toroidal penalty is Ct × 0.88 at equal rpm.
- **Component masses (typical values):** motors 33.5 g; battery 185 g; FC/ESC/RX/camera/wiring 42.5 g; hardware 12 g.
- **Motor electrics:** Rm 0.055 Ω, I0 1.5 A, peak 40 A, bell 13 g.
- **Densities:** PA12-CF 1150, CF 1550, TPU 1210 kg/m³.
- **Prop geometry (Step 2 CAD):** pitch 109.2 mm; loop width 16 mm; leg stagger 3 mm; chord 5 → 9 mm by r = 25 mm; thickness 1.2 mm; sweep 12°; hub 18 × 9 mm.
- **Cradle and rollers:** MR52ZZ rollers (2×5×2.5 mm) on M2 pins; stations at ±62°; running clearance 0.1 mm; cradle allowance 3.0 g.
- **Ground and drag:** μ_lateral 0.5 (crowned TPU, user decision D4); cornering stiffness 7/rad; CdA ≈ 0.0093 m² estimate; micro-hop pulse 0.1 s with 80% hold.
- **Manufacturing:** the arms are modelled as inclined bars bonded to the centre plate with level 24 × 24 mm motor pads (or a molded part); flat CF sheet cannot make the drops directly.

## 7. Open items

1. **Adopt CAD masses?** The CAD-measured masses differ from the spec values: props 5.670 g (−3.3%), cradles 3.499 g (+16.6%), CF frame 89.7 g (−9.5%). The spec values are still in use, so inertias are scaled to spec masses as asked. Adopting the CAD masses would change AUW by about −8 g.
2. **Loop-to-bell clearance** is only 0.42 mm; a printed prop could rub. Raising the hub 1 mm (input `prop_hub_height`) would fix it.
3. **Hard landings:** the micro-hops touch down at 0.75–1.0 m/s. The landing loads on the rollers and pins are not yet checked.
4. **Thrust data:** real Ct and Cp for the printed toroidal prop need a thrust-stand test or CFD.
5. **Requested test suite:** road, hover, payload, wind and endurance are still to be run.

## 8. Tooling and environment

- **Cloud environment `markpais.github.io`** (personal; this session uses it). Its setup script installs:
  - Webots R2025a at `/opt/webots`;
  - `libglu1-mesa` and `xvfb`;
  - numpy and matplotlib, plus `requirements.txt` (adds trimesh, manifold3d, scipy; added Step 2);
  - webotMCP at `/opt/webotMCP` with its own virtualenv (mcp 1.30).

  Each line was run here. The updated script is unproven until a fresh session starts.
- **Headless Webots:** `xvfb-run -a /opt/webots/webots --batch --mode=fast --no-rendering --stdout --stderr --minimize <world.wbt>`
- **Webots MCP:** [MHasaan/webotMCP](https://github.com/MHasaan/webotMCP), pinned at `0975fa5f7ec35116920708a17554ca0615290ac0`, 155 tools, registered in `.mcp.json` as `webots`.
  - It has no license file and can run code inside Webots (local only).
  - Its tools load only in a new session. In cloud sessions, start `Xvfb :99 -screen 0 1280x720x24 &` first.
  - On your computer, set `WEBOTS_MCP_DIR` and `WEBOTS_MCP_PYTHON`.
- **Python:** 3.13, numpy 2.5, matplotlib, scipy 1.18, trimesh 5.2, manifold3d.
- **Run time:** CAD generation takes about 2 min here, mostly the 3D preview and the interference checks.

## 9. Change log (newest first)

### Step 2: Step 1 sign-off and parametric CAD (2026-12-15)

Modified:

- `docs/derive_specs.py` (spec v1.1.0):
  - D1–D4 locked;
  - staggered rotor modules and 8° stance;
  - exact hoop channel and tread profiles;
  - pinch-roller cradle geometry;
  - 9 mm prop hub;
  - square 24 mm motor pads;
  - stance, cruise, steering and micro-hop physics;
  - CAD cross-check embedded in the specs.
- `docs/specs.json`, `docs/specs.md`: regenerated.
- `analysis/verify_step1.py`:
  - samples tilted boxes and revolved profiles;
  - full-vector α = I⁻¹τ test;
  - stance plots.
- `analysis/step1_verification.json`: 20/20.
- `analysis/step1_layout.png`, `analysis/step1_thrust_model.png`, `analysis/step1_rolling.png`: regenerated.
- `PROJECT_STATE.md`

Created:

- `cad/generate_parts.py`
- `cad/rolling_hoop.stl`
- `cad/rolling_hoop_rim_cf.stl`
- `cad/rolling_hoop_tread_tpu.stl`
- `cad/rotor_cradle.stl`
- `cad/toroidal_prop_ccw.stl`
- `cad/toroidal_prop_cw.stl`
- `cad/central_frame.stl`
- `cad/cad_properties.json`
- `cad/assembly_preview.png`
- `requirements.txt`

Removed: `cad/.gitkeep`.

Outside the repo:

- Installed trimesh, manifold3d and scipy.
- Updated the `markpais.github.io` environment setup script.

### Step 1: engineering baseline (2026-12-15)

Created:

- `docs/derive_specs.py`, `docs/specs.json`, `docs/specs.md`
- `analysis/verify_step1.py`, `analysis/step1_verification.json`, 3 plots
- `.mcp.json`

Modified: `PROJECT_STATE.md`, `CLAUDE.md`.

Removed: `docs/.gitkeep`, `analysis/.gitkeep`.

Outside the repo:

- Installed webotMCP.
- Created the `markpais.github.io` environment.

### Step 0: workspace setup (2026-12-15)

Created:

- `PROJECT_STATE.md`, `CLAUDE.md`, `.gitignore`
- `.gitkeep` files in the empty folders
