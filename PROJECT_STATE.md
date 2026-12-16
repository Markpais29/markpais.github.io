# PROJECT_STATE: Hybrid air-ground drone with toroidal props

| | |
|---|---|
| Last updated | 2026-12-16 |
| Current step | **Step 3 done; demo video made; build BOM and cost estimate made** (`docs/bom.md`). Waiting for Step 4. **Open decision:** hoop bearing damping (section 7). |
| Branch | `claude/nifty-galileo-s4ewl9` |
| Source of truth | `docs/specs.json` (from `docs/derive_specs.py`, spec v1.2.0, inputs hash `73c6cc8e2ab07765`). CAD (`cad/`) and Webots files (`webots/`) are generated from it. |

---

## 1. Workspace rules

1. **After every prompt**, update this file with:
   - the exact file paths created or modified (section 9);
   - verified numerical parameters (section 5);
   - assumptions and coordinate conventions (sections 4 and 6).
2. **One coordinate convention everywhere** (section 4).
3. **"Verified" means checked.** A number goes in section 5 only after a script computed it or Webots measured it, with its source cited.
4. **One step at a time.** Wait for the user's next step before starting it.
5. **No magic numbers.** CAD and Webots files are generated from `docs/specs.json`; never edit them by hand. Regenerate in this order:

   ```
   python3 docs/derive_specs.py
   python3 cad/generate_parts.py
   python3 docs/derive_specs.py
   python3 analysis/verify_step1.py
   python3 docs/derive_specs.py
   python3 webots/generate_webots.py
   python3 analysis/verify_step3.py
   ```

   - The first `derive_specs.py` run falls back to analytic masses whenever the inputs changed. Its "CAD masses adopted" check fails until `generate_parts.py` has re-run on the same inputs (inputs-hash guard).
   - `generate_parts.py --no-preview` skips the 3D preview.

## 2. Vehicle concept and locked decisions

5-inch quad with 3-blade closed-loop toroidal props (PA12-CF), 2207 1950KV motors and a 4S 1500 mAh LiPo. Each rotor sits inside a passive, free-spinning spokeless hoop (CF channel rim + crowned 2 mm TPU tread). Option A: the drone rolls on the hoops driven by thrust, and flies with normal vertical lift.

| ID | Decision | Implementation |
|---|---|---|
| D1 | TWR 2.6 | `maxVelocity` 1885.55 rad/s; hover at 38.5% throttle (thrust-normalized) |
| D2 | Spokeless rim on miniature rollers below the prop plane | Pinch-roller stations at ±62°: a support roller in the inner race and a keeper roller on the tread |
| D3 | Staggered hoops, 8° stance | Whole rotor modules sit at front +11.243 mm and rear −11.243 mm; hoops stay concentric with their props |
| D4 | Crowned tread + micro-hop turns + differential-thrust curves | μ_lateral 0.5; hop numbers in `specs.md` section 8 |
| Step 3 prep (user) | Prop hub +1.5 mm; CAD masses adopted | Hub 10.5 mm long, extending 1.5 mm further below the blades. Spec masses and inertia tensors now come from the CAD meshes. |

## 3. Directory layout

| Path | Contents |
|---|---|
| `docs/` | `derive_specs.py`, `specs.json`, `specs.md`; `bom.py` → `bom.md`, `bom.csv` (build bill of materials and cost) |
| `cad/` | `generate_parts.py`, `cad_properties.json`, `assembly_preview.png`, and 7 watertight STLs in metres (`rolling_hoop`, `rolling_hoop_rim_cf`, `rolling_hoop_tread_tpu`, `rotor_cradle`, `toroidal_prop_ccw`, `toroidal_prop_cw`, `central_frame`) |
| `webots/generate_webots.py` | Writes the PROTO and the world from the specs (added in Step 3; not in the original layout) |
| `webots/protos/HybridToroidalDrone.proto` | Generated robot (R2023b+ syntax) |
| `webots/worlds/test_arena.wbt` | Generated 35 m arena |
| `webots/worlds/demo_showcase.wbt`, `webots/worlds/demo_studio.wbt` | Generated demo worlds for the video (see section 8, "Demo video") |
| `webots/controllers/hybrid_controller/hybrid_controller.py` | **Step 3 bring-up only**: enables devices and holds the motors at 0. Runs `analysis/step3_bench.py` when `HYBRID_BENCH` is set, `analysis/demo_showcase.py` when `HYBRID_DEMO` is set, and idles for any robot that is not a `HybridToroidalDrone` (the studio's "director" supervisor). `pid.py` and `mixer.py` come in Step 4. |
| `analysis/` | Step 1: `verify_step1.py`, `step1_verification.json`, plots. Step 3: `verify_step3.py`, `step3_bench.py`, `step3_verification.json`, `step3_bench.png`, `step3_down_camera.png`, `step3_arena_view.png`. Demo: `make_demo_video.py`, `demo_studio.py`, `demo_showcase.py` |
| `analysis/demo/` | `hybrid_drone_ad.mp4`, `hybrid_drone_ad_contact_sheet.png`, `edit_decision_list.json`. `raw/` (renders, telemetry, down-camera frames) is gitignored. |
| `requirements.txt`, `.mcp.json`, `PROJECT_STATE.md`, `CLAUDE.md` | Tooling and state |

## 4. Coordinate conventions (locked)

| Item | Convention |
|---|---|
| World | Webots **ENU**; g = 9.81 m/s² along −z. |
| Body | **FLU**; origin = centroid of the 4 hub centres. Front hubs at z = +11.243 mm, rear at −11.243 mm. CG at (−0.059, 0, −4.208) mm. |
| Stance | Pitch **+8° (nose down)**; p_world = Ry(8°)·p_body + (0, 0, 0.075). Webots spawn: `translation 0 0 0.07495` (0.05 mm contact preload, see 5.1), `rotation 0 1 0 0.139626`. |
| CAD | Body axes, metres; each STL in its own part frame (`cad/cad_properties.json → part_frames`). Cradle: as-is on left rotors (M3, M4); rotated 180° about z on right rotors (M1, M2). |
| PROTO paths | Meshes are referenced as `../../cad/<name>.stl` relative to `webots/protos/`, so the PROTO must stay at that location. |
| Attitude | Roll about +x, pitch about +y, yaw about +z; R = Rz·Ry·Rx; +pitch = nose down (matches `InertialUnit`). |
| Motors | M1 front-right CCW, M2 rear-right CW, M3 rear-left CCW, M4 front-left CW; devices `m1`…`m4`. CCW props: `toroidal_prop_ccw.stl` with `thrustConstants [+kT, 0]`. CW props: `toroidal_prop_cw.stl` with `[−kT, 0]`. `torqueConstants [+kQ, 0]` for all. |
| Hoops | `HingeJoint` axis 0 1 0, anchor at the hub. Passive (no motor), `dampingConstant IS hoopDamping` (PROTO field). `PositionSensor` `hoop_m1`…`hoop_m4`. Solid DEFs `HOOP_M1`…`HOOP_M4`. Visual: CF rim + TPU tread meshes and 4 white tread marks at 90° (visual only, no physics). |
| PROTO visuals | Colourway `LOOK` in `generate_webots.py` (appearance only). PROTO field `castShadows` (default FALSE; TRUE in the demo arena). |
| Sensors | `imu`, `gyro`, `gps`, `accelerometer` at the CG. `down_camera`: 640×480, 120° FOV, looking along body −z (8° forward of nadir in the stance). |
| Throttle | Thrust-normalized u = T/T_max. |
| Inertia | About the CG, body axes, Webots `[Ixx Iyy Izz, Ixy Ixz Iyz]` with `centerOfMass`. |

## 5. Verified parameters and facts

Sources:

- **"computed"**: produced by `docs/derive_specs.py`. Spec checks are **17/17 pass**.
- **"CAD"**: measured on the meshes by `cad/generate_parts.py`.
- **"Webots-S1"**: `analysis/step1_verification.json`, **20/20 pass**.
- **"Webots-S3"**: `analysis/step3_verification.json`, **25/25 pass**, on the real `test_arena.wbt` in Webots R2025a.

### 5.1 Webots behaviour (measured)

- **Propeller signs:** thrust = t1·|ω|·ω; reaction torque = −q1·|ω|·ω.
- **Physics node:** `inertiaMatrix` needs `centerOfMass`.
- **InertialUnit and Gyro** follow the section 4 convention.
- **Product of inertia:** Ixz coupling is reproduced to within 0.09% (Step 2).
- **Propeller spin-up** = min(`acceleration`, `maxTorque` / 1 kg·m²).
- **Helix `Physics` is ignored.** Thrust response was 0.2702 m/s with and without it, and the helix mass is not added. The PROTO carries the CAD helix tensors anyway (as requested), and `acceleration` carries the rotor dynamics.
- **`rollingFriction`** of (Crr·R_hoop, Crr·R_hoop, 0) = (0.0015, 0.0015, 0) m gives Crr = **0.0200** exactly.
- **Two-value (anisotropic) `coulombFriction`** on Cylinder hoops locked lateral sliding completely: no breakaway even at 1.0 W. **Isotropic μ = 0.5** breaks away at μ = 0.533 (bench ramp lag). Hence isotropic μ = 0.5, which matches the D4 steering math.
- **Hoop `dampingConstant` 0.0008** measured as Crr_equivalent 0.055 at ~0.55 m/s (viscous: 4c·v/R² = 0.569 N per m/s).
- **Spawn:** exactly tangent hoops picked up front and rear contacts one step apart (0.07° kick, 0.31 rad/s). A **0.05 mm preload** removes it (max |Δpitch| 0.0000°, max ω 0.00002 rad/s).
- **Bench timing:** Webots drops a controller's last console output if it quits in the same step, so the bench writes its results to a file. Meshes must stay < 100k vertices and < 21,845 triangles to avoid warnings; the CAD is tessellated for that.

### 5.2 Mass and geometry (computed from CAD-measured masses)

| Parameter | Value |
|---|---|
| **All-up weight** | **563.645 g** (5.52936 N). Groups: frame 99.884, electronics 42.5, battery 185.0, motors 134.0, props 23.942, hoops 78.320 g. |
| CAD-measured parts | Prop 5.985 g (CAD volume 5.2048 cm³ × 1.15); cradle 3.475 g (3.0216 cm³); CF frame without standoffs 87.884 g (56.6992 cm³) + 12 g hardware; rim 8.276 g and tread 6.229 g (exact; CAD within 0.03%) |
| Hoop assemblies | 19.580 g each → **13.90% of AUW** |
| Prop hub | Hub height 10.5 mm, centre at z = −0.75 mm (top +4.5, bottom −6.0). **Loops clear the motor bell by 1.92 mm** (CAD). Max radius 63.504 mm. |
| Clearances (CAD) | Sweep to own rim **7.94 mm** (≥ 7.5 required), to tread 9.42, to frame 8.27, to cradle 24.45. Support roller 0.107 mm, keeper roller 0.112 mm, cradle web 1.0 mm. **0 interferences** across 57 bodies, **0 sweep hits**. |
| Stance (CAD) | All 4 hoop bottoms at 0.000 mm. Fuselage **36.89 mm** above ground. Cradle 26.39, rollers 26.89, motors 47.81 mm. Camera clear cone ±67.06°. |
| CG (body) | (−0.059477, 0, −4.20802) mm |
| Rigid inertia about CG | Ixx 2.13137e-3, Iyy 2.41426e-3, Izz 3.75644e-3, **Ixz −2.36784e-4** kg·m² (MC check within 0.02%). Effective flight Iyy 2.10448e-3. |
| **Webots body Physics** | mass **0.505625 kg**; centerOfMass (−6.63019e-5, 0, −4.69089e-3) m; inertiaMatrix [1.59637e-3, 1.72467e-3, 2.85859e-3, 0, **−1.84581e-4**, 0] |
| **Webots hoop Physics (×4)** | mass 0.0145051 kg; CoM (0, 0, 0); inertia [3.87982e-5, 7.74471e-5, 3.87982e-5, 0, 0, 0] |
| Helix Physics (CAD, ignored by Webots) | Prop mass 5.985 g; rotor inertia (prop + bell) 7.8268e-6 kg·m² → spin-up 22,992 rad/s² → Webots `acceleration` **22500** |

### 5.3 Propulsion and ground (computed; Webots-S1 and S3 where noted)

| Parameter | Value |
|---|---|
| kT / kQ | 1.01091e-6 N/(rad/s)² / 1.16483e-8 N·m/(rad/s)² (Webots-S1) |
| maxVelocity | **1885.55 rad/s** (18,006 rpm); max thrust 3.59408 N per motor |
| Hover | 1169.37 rad/s, 1.38234 N per motor; 122.8 W → about 8.7 min |
| Rolling start (8° stance) | λ = 12.46% |
| Locked point λ = 27.5% | Throttle 10.68%, accel from rest 0.237 m/s². Top speed **0.234 m/s with the user's hoop damping 0.0008**; 4.85 m/s with no bearing drag; 4.73 m/s with a realistic 2e-6. |
| Steady cruise with damping 0.0008 | 1 m/s needs λ 77%; 2 m/s needs λ 143% (impossible on the ground). See section 7. |
| Passive coast (Webots-S3) | v 0.587 → 0.118 m/s over 1 s; prediction 0.116 (+1.0%) |
| Lateral breakaway (Webots-S3) | μ = 0.533 (spec 0.5) |
| Spawn and settle (Webots-S3) | Pitch 8.0000°; hoops at −0.040 mm; max speed 0.0019 m/s; max ω 0.00002 rad/s; drift 0.0000 mm; 4/4 hoops in contact, 0 body contacts |
| Sensors at rest (Webots-S3) | IMU (0.0, 8.0, 0.0)°; gyro 0; accelerometer (−1.365, 0, 9.715) m/s² as expected; GPS at the CG within 0.000 mm; camera 640×480 (mean 154.8, std 44.8); motors at spec maxVelocity; hoop sensors 0 |
| Prop hop (Webots-S3) | 0.25 s pulse at 1.15× weight (mixer-balanced). Airborne 0.328 s, 36.9 mm. Pitch 8.00–8.39°, roll 0.00°, yaw rate 0.000. Touchdown −0.858 m/s, **rebound 0.00 mm**, back to 8.000° at rest. |
| PID gains | None yet (Step 4). The demo choreography gains in `analysis/demo_showcase.py` are presentation-only, not Step 4 gains. |

## 6. Assumptions (unverified inputs)

The full list is in `docs/specs.md` section 12. Main ones:

- **Ct anchor:** web-search summary, page not read; FM 0.60; toroidal penalty Ct × 0.88.
- **Component masses:** motors 33.5 g; battery 185 g; electronics 42.5 g; hardware 12 g; rollers and pins 1.6 g per hoop.
- **Motor electrics:** Rm 0.055 Ω, I0 1.5 A.
- **Densities:** PA12-CF 1150, CF 1550, TPU 1210 kg/m³.
- **Ground:** μ_lateral 0.5; cornering stiffness 7/rad; CdA 0.0093 m².
- **Arena:**
  - track width 1.5 m (so the 1.5 m barrier spans it);
  - barrier 0.20 m thick;
  - grass Crr 0.08 off the track;
  - body-on-ground μ 0.6;
  - camera FOV 120°.
- **Realistic hoop-bearing damping:** 2e-6 N·m·s/rad (estimate). The demo arena uses it as an instance override (`hoopDamping 2e-06`); the outro of the video says so.
- **Demo choreography values** (`ARENA_CHOREO` in `analysis/make_demo_video.py`: pop-up at x 7.8 m, 0.85 m pop-up height, 70% hop pulse for 0.10 s, 1.3 m hover, 6 s spin, 8 m fly-back) are presentation choices, not spec inputs.
- **Build BOM prices** (`docs/bom.py`, seen 2026-12-16): retailer listings with source URLs, or estimates (custom carbon frame and rims, print-service parts, generic tools). Component weights there come from retailer listings, not measurements. All are assumptions until quoted and weighed.
- **Motor caption "2207-class"** is the product class from the spec input sources; KV, thrust, rpm and TWR on screen come from `specs.json`.

## 7. Open items

1. **Decision needed: hoop bearing damping.** The user's `dampingConstant` 0.0008 is implemented as specified. It adds 0.569 N of drag per m/s, so ground top speed at 27.5% lift is 0.23 m/s, and holding 1 m/s needs 77% lift. A realistic low-friction value (2e-6) keeps 4.73 m/s. It is one input (`hoop_bearing_damping`) and also a PROTO field (`hoopDamping`), so any world can override it.
2. **Barrier interpretation:** 0.45 m tall, 1.5 m across the track, 0.20 m thick at x = 10 m (centre).
3. **Two-value friction:** anisotropic friction was not usable on Cylinder bounding objects (it locks lateral sliding), so the sim uses isotropic μ 0.5.
4. **Not tested:** R2023b compatibility. The PROTO uses R2023b syntax (`EXTERNPROTO`, `Pose`) but was tested only on R2025a. The bench's contact-tracking API may need R2023b or later.
5. Carried over: real toroidal-prop Ct/Cp data; landing loads on rollers; the requested drive/hover/payload/wind/endurance tests (Step 4+).
6. **Design for manufacture (from the BOM):**
   - The CAD frame arms are inclined 7.9° with level pads and cannot be cut from flat carbon plate. Proposed fix: a split-deck frame, with rear arms on the bottom deck and front arms on a deck 22.5 mm higher. This keeps the ±11.24 mm hub stagger but is a spec and CAD change.
   - The carbon U-channel rim is a custom part that needs quotes.
   - The spec has no video transmitter. The BOM's DJI O4 Air Unit adds 5.4 g.

## 8. Tooling and environment

- **Cloud environment `markpais.github.io`:** the setup script installs Webots R2025a, xvfb, `requirements.txt` and webotMCP. **Proven** in a fresh session on 2026-12-16 (Webots, webotMCP and the Python packages were all present). The `webots` MCP tools load in cloud sessions.
- **Run the arena:**
  - Headless bench: `python3 analysis/verify_step3.py` (~10 s).
  - In the GUI: open `webots/worlds/test_arena.wbt`. The bring-up controller keeps the motors off.
- **Webots MCP** (`webots`, webotMCP): available in new sessions. In cloud sessions, start `Xvfb :99 &` first.
- **Python:** 3.13, numpy, matplotlib, scipy, trimesh, manifold3d, Pillow; ffmpeg (libx264, AAC).
- **Demo video:** `python3 analysis/make_demo_video.py` (renders both demo worlds headless at 1920×1080, 25 fps, then composes; about 35 min). `--compose` re-cuts from `analysis/demo/raw/` in a few minutes.
  - Webots render quality (shadows, anti-aliasing, GTAO 2) is switched on in `~/.config/Cyberbotics/Webots-R2025a.conf` for the render only and restored afterwards.
  - Movie recording works headless (Xvfb, no `--no-rendering`, no `--minimize`). `movieIsReady()` can read true before encoding starts, so `finish_movie()` waits on the file itself.
  - The demo worlds use Webots asset-library PROTOs (`TexturedBackground`, `TexturedBackgroundLight`, `Asphalt`, `Grass`; R2025a URLs on raw.githubusercontent.com, downloaded once and cached). Non-HDR backgrounds such as `dawn_cloudy_empty` are rejected in R2025a.
  - Fonts: Inter (`fonts-inter`) when installed, else Webots' bundled fonts.

## 9. Change log (newest first)

### Build bill of materials and cost (2026-12-16)

User request: the cost of every part needed to build this drone for real, at its best capability for the first test flight.

Created:

- `docs/bom.py`: quantities, sizes and masses from `specs.json`; part choices and prices with sources; fit checks; mass and thrust-to-weight impact.
- `docs/bom.md`, `docs/bom.csv`: generated.

Computed by `docs/bom.py` (prices are assumptions; see section 6):

| Quantity | Value |
|---|---|
| Total, all sections + 15% contingency | $2,286–$4,019 |
| The drone itself (section A) | $859–$1,609 |
| BOM-build all-up weight (listed component weights) | 585.8 g (+22.1 g vs spec) |
| Thrust-to-weight at the spec 74.6% output limit / limit needed to keep 2.6 | 2.50 / 76.1% |
| Hover throttle; endurance (mass scaling only) | 40.0%; about 8.2 min |
| Prop tip to rim clearance | printed toroidal 8.00 mm and HQ 5x4.3x3 8.00 mm pass; Donut 5145 6.73 mm fails the 8 mm minimum |
| ESC and battery margins | 16.7 A per motor uncapped vs 55 A ESC; 18.6C at the spec cap vs 120C pack |

Modified: `PROJECT_STATE.md`.

### Demo video: product ad (2026-12-16)

User request: "a demonstration video of all the cool features ... like a professional ad" (reference: a DJI ad on YouTube, which this session could not open).

Output: `analysis/demo/hybrid_drone_ad.mp4` (1920×1080, 25 fps, H.264 + AAC, 88.5 s, 2212 frames, 63 MB; picture and score cut to the same beat grid, measured within half a frame).
- Studio part: macro shots of the prop, hoop and motor; hero reveal; exploded view; 6 part spotlights with spec captions; reassembly; finale.
- Arena part: parked stance, thrust-driven rolling, pop-up over the barrier, rolling touchdown, two micro-hop turns, takeoff, 360° yaw with the downward camera as picture-in-picture, fly-back over the barrier, landing in the stance.
- Outro: spec grid and fine print.
- Score synthesized in Python (120 BPM, every cut on a beat).

Numbers shown on screen, from `specs.json` or produced by this Webots render (`analysis/demo/raw/arena.json`):

| Quantity | Value | Source |
|---|---|---|
| Rolling top speed at 30% lift (demo damping 2e-6) | 1.967 m/s | Webots demo run |
| Barrier clearance (lowest hoop over the barrier footprint minus 0.45 m) | 0.231 m, 0 barrier contacts | Webots demo run |
| Two-hop U-turn | 174.0° | Webots demo run |
| Max tilt in flight | 13.8° | Webots demo run |
| Final pose | x 8.335 m, pitch 8.00°, 4 hoop contacts | Webots demo run |
| TWR 2.6, hover 38.5% throttle, 8.7 min hover, AUW 563.6 g, Ø127 mm props, Ø150 mm hoops | | `specs.json` |

`analysis/verify_step3.py` re-run after the PROTO visual changes: **25/25 pass**.

Created:

- `analysis/make_demo_video.py`: render (both worlds) + compose (edit list, grade, letterbox, type, HUD, picture-in-picture, score, encode).
- `analysis/demo_showcase.py`: in-Webots arena choreography. A compact cascaded controller using the spec mixer; a shot-based camera with hard cuts; down-camera frames; telemetry JSON.
- `analysis/demo_studio.py`: in-Webots studio choreography (turntable, exploded view, part fades, shot list with captions).
- `webots/worlds/demo_showcase.wbt` (generated): arena with sky, asphalt, grass, road lines, shadows, `hoopDamping 2e-06`.
- `webots/worlds/demo_studio.wbt` (generated): black HDR-lit stage with spot pools; every part is a movable `DEF P_*` Pose.
- `analysis/demo/hybrid_drone_ad.mp4`, `analysis/demo/hybrid_drone_ad_contact_sheet.png`, `analysis/demo/edit_decision_list.json`

Modified:

- `webots/generate_webots.py`:
  - `LOOK` colourway and shared shape helpers (battery band, camera lens, motor cap, tread marks);
  - PROTO `castShadows` field;
  - PROTO hoop visual now uses the rim + tread meshes;
  - prop disc more transparent;
  - `world(demo=True)`;
  - `studio()`.
- `webots/protos/HybridToroidalDrone.proto`, `webots/worlds/test_arena.wbt`: regenerated (visual changes only; physics unchanged).
- `webots/controllers/hybrid_controller/hybrid_controller.py`: `HYBRID_DEMO` hook; idles for non-drone robots.
- `.gitignore`: `analysis/demo/raw/`.
- `PROJECT_STATE.md`

### Step 3: Webots PROTO and test arena (2026-12-15)

Pre-Step 3 changes (user):

- Prop hub raised 1.5 mm: loops-to-bell clearance 0.42 → 1.92 mm; rim clearance 7.94 mm.
- CAD-measured masses and full inertia tensors (with Ixz) adopted into the spec, with an inputs-hash guard.

Modified:

- `docs/derive_specs.py` (spec v1.2.0):
  - hub centre offset;
  - CAD-mass adoption;
  - hoop bearing drag in the ground physics;
  - Webots contact, camera, arena and spawn-preload inputs.
- `docs/specs.json`, `docs/specs.md`: regenerated.
- `cad/generate_parts.py`:
  - hub offset;
  - material-density mass properties;
  - `for_spec` tensors;
  - no-standoff CF mass;
  - leg cap;
  - lighter tessellation for Webots;
  - `--no-preview` flag.
- `cad/*.stl`, `cad/cad_properties.json`, `cad/assembly_preview.png`: regenerated.
- `analysis/verify_step1.py`: equivalent point sets for CAD tensors.
- `analysis/step1_*`: regenerated.
- `PROJECT_STATE.md`
- `CLAUDE.md`

Created:

- `webots/generate_webots.py`
- `webots/protos/HybridToroidalDrone.proto`
- `webots/worlds/test_arena.wbt`
- `webots/controllers/hybrid_controller/hybrid_controller.py` (bring-up)
- `analysis/step3_bench.py`
- `analysis/verify_step3.py`
- `analysis/step3_verification.json`
- `analysis/step3_bench.png`
- `analysis/step3_down_camera.png`
- `analysis/step3_arena_view.png`

Removed: `.gitkeep` files in `webots/protos/`, `webots/worlds/` and `webots/controllers/hybrid_controller/`.

### Step 2: Step 1 sign-off and parametric CAD (2026-12-15)

Created:

- `cad/generate_parts.py`, 7 STLs, `cad/cad_properties.json`, `cad/assembly_preview.png`
- `requirements.txt`

Modified: the specs, `verify_step1.py`, `PROJECT_STATE.md`, `CLAUDE.md`.

Outside the repo: the environment setup script now installs `requirements.txt`.

### Step 1: engineering baseline (2026-12-15)

Created:

- `docs/derive_specs.py`, `docs/specs.json`, `docs/specs.md`
- `analysis/verify_step1.py` + outputs
- `.mcp.json`

Outside the repo: installed webotMCP; created the `markpais.github.io` environment.

### Step 0: workspace setup (2026-12-15)

Created `PROJECT_STATE.md`, `CLAUDE.md`, `.gitignore` and the folder layout.
