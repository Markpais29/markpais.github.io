# PROJECT_STATE: Hybrid air-ground drone with toroidal props

| | |
|---|---|
| Last updated | 2026-12-15 |
| Current step | **Step 0: workspace setup (done).** Waiting for Step 1. |
| Branch | `claude/nifty-galileo-s4ewl9` |

---

## 1. Workspace rules

1. **After every prompt**, update this file with:
   - the exact file paths created or modified (section 8, newest first);
   - verified numerical parameters (section 5);
   - assumptions and coordinate conventions (sections 4 and 6).
2. **One coordinate convention everywhere.** CAD, PROTO, controller and analysis all use the conventions in section 4. Any exception is written into section 4 before it is used.
3. **"Verified" means checked.** A number goes in section 5 only after a script computed it or Webots measured it, and its source is cited. Anything else goes in section 6 as an assumption, with where it came from.
4. **One step at a time.** Nothing for step N+1 is written until the user gives that step.

## 2. Vehicle concept (as specified by the user)

- 5-inch quadcopter.
- 3-bladed, closed-loop **toroidal propellers**.
- Each of the 4 rotors sits inside its own **passive, free-spinning outer rolling hoop**.
- **Option A:** on roads, the vehicle rolls on the hoops and rotor thrust drives it (no hoop drive motors). In the air, it uses standard vertical lift.
- Verification tests the user asked for earlier: road driving, hover and stability, payload capacity, wind and gusts, flight time.
- Simulation runs headless in the cloud session first. Worlds must also open unchanged in Webots on the user's computer.

## 3. Directory layout

| Path | Contents |
|---|---|
| `docs/` | Engineering specs, physics derivations, BOM |
| `cad/` | Parametric Python CAD scripts and exported `.stl` / `.dae` meshes |
| `webots/protos/` | `HybridToroidalDrone.proto` |
| `webots/worlds/` | `test_arena.wbt` |
| `webots/controllers/hybrid_controller/` | `hybrid_controller.py`, `pid.py`, `mixer.py` |
| `analysis/` | Telemetry logs and matplotlib verification plots |
| `PROJECT_STATE.md` | This file |
| `CLAUDE.md` | Short pointer that makes every Claude Code session follow these rules |

Webots resolves controllers relative to the world file. `webots/` is the Webots project root (its `worlds/` sits next to `controllers/` and `protos/`).

## 4. Coordinate conventions (enforced)

| Item | Convention |
|---|---|
| World frame | Webots **ENU** (`WorldInfo.coordinateSystem "ENU"`): +x East, +y North, +z Up. Gravity along −z. |
| Body frame | **FLU**: +x forward, +y left, +z up. |
| Body origin | Geometric centre of the four rotor hub centres, in the propeller (thrust) plane. The centre of mass is computed separately and given relative to this origin. |
| CAD frame | Identical to the body frame (FLU, z-up, metres, same origin). Meshes need no transform when a Webots `Mesh` node loads them. |
| Mesh export | STL and DAE coordinates in **metres**. DAE uses `<unit meter="1"/>` and `<up_axis>Z_UP</up_axis>`. |
| Units | SI throughout: m, kg, s, N, N·m, rad, rad/s, V, A, W. Degrees appear only in human-readable docs, always labelled. |
| Attitude | Roll φ about +x, pitch θ about +y, yaw ψ about +z. R = Rz(ψ)·Ry(θ)·Rx(φ) (intrinsic Z-Y-X). By the right-hand rule, positive roll = left side up and positive pitch = nose down. *Matching Webots `InertialUnit` output against this is still to be checked (section 7).* |
| Body rates | p, q, r about body x, y, z (Webots `Gyro` output order). |
| Rotor spin sign | Positive ω = counter-clockwise seen from above (rotation about body +z). |
| Inertia tensors | About the centre of mass, in body FLU axes, kg·m². Written in Webots order `[Ixx Iyy Izz, Ixy Ixz Iyz]`, always together with `centerOfMass` (see 5.2). |

## 5. Verified parameters and facts

### 5.1 Webots R2025a `Propeller` sign convention (measured)

Measured in a headless calibration world (scratch only, not in the repo): a 1 kg body, zero gravity, `shaftAxis 0 0 1`, `thrustConstants 1e-4 0`, `torqueConstants 1e-5 0`, motor driven at ω = ±100 rad/s for 0.2 s.

| ω (rad/s) | Body vz (m/s) | Body wz (rad/s) |
|---|---|---|
| +100 | +0.1354 | −0.0135 |
| −100 | −0.1354 | +0.0135 |

Result:

- Thrust = t1·|ω|·ω along `shaftAxis`.
- Reaction torque on the parent body = −q1·|ω|·ω about `shaftAxis`.
- So a clockwise prop (ω < 0) needs t1 < 0 to push upward. With q1 > 0 the reaction torque has the physically correct sign for both spin directions.

### 5.2 Webots `Physics` node (observed)

If `inertiaMatrix` is given without `centerOfMass`, Webots warns ("'centerOfmass' must also be specified when using an inertia matrix") and falls back to an identity inertia matrix. Always give both.

### 5.3 Vehicle parameters

None verified yet: no masses, dimensions, inertia tensors, thrust/torque constants or PID gains.

## 6. Assumptions (unverified)

No numeric assumptions yet.

## 7. Open questions for upcoming steps

1. **Ground drive in Option A.** Passive hoops with vertical-axis rotors give a horizontal push only when the thrust vector tilts, which means the body has to pitch. With four corner hoops on the ground, pitching lifts one pair. So the rolling mode is either partly carried by thrust or needs body-to-hoop pitch freedom. This decides the hoop axle orientation and the CAD layout.
2. **Hoop geometry.** Each hoop must enclose a horizontal 5-inch prop disc. A likely layout is a vertical hoop on a lateral (body y) axle through the motor mount. Diameter, width, mass, bearing friction and clearances are to be defined.
3. **Toroidal prop aerodynamics.** Little published Ct/Cp data exists for closed-loop toroidal props. The thrust and torque constants need a stated source, derivation or correction factor against a conventional 5-inch tri-blade.
4. **Frame and electronics.** X versus H layout, arm length (prop and hoop clearance), motor, ESC and battery selection.
5. **InertialUnit check.** Confirm in Webots that `InertialUnit` roll, pitch and yaw follow the section 4 convention.

## 8. Tooling and environment

- **Webots R2025a** is installed at `/opt/webots` in this cloud container. The container is not persistent, so reinstall it each new session:
  - Download `https://github.com/cyberbotics/webots/releases/download/R2025a/webots-R2025a-x86-64.tar.bz2` and extract it to `/opt`.
  - Install `libglu1-mesa` with apt.
- **Headless run:** `xvfb-run -a /opt/webots/webots --batch --mode=fast --no-rendering --stdout --stderr --minimize <world.wbt>`
- **Python:** 3.13, with numpy 2.5.3 and matplotlib installed.
- **MCP:** the claude.ai connector directory has no Webots connector. Community Webots MCP servers exist but are not yet evaluated or installed. The local Python `mcp` package is 2.3.0, where `FastMCP` was renamed `MCPServer` (`from mcp.server.mcpserver import MCPServer`).

## 9. Change log (newest first)

### Step 0: workspace setup (2026-12-15)

Created:

- `PROJECT_STATE.md`
- `CLAUDE.md`
- `.gitignore`
- `docs/.gitkeep`
- `cad/.gitkeep`
- `webots/protos/.gitkeep`
- `webots/worlds/.gitkeep`
- `webots/controllers/hybrid_controller/.gitkeep`
- `analysis/.gitkeep`

The `.gitkeep` files only make git track the empty folders. Delete each one once its folder has real files.

Modified: none. Removed: none (the repository was empty before this step).
