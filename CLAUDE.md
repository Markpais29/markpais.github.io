# Workspace rules

This repository holds the hybrid air-ground drone project: a 5-inch quad with toroidal props and passive rolling hoops.

- `PROJECT_STATE.md` is the source of truth. Read it at the start of every session.
- After every user prompt, update `PROJECT_STATE.md` with:
  - the exact file paths created or modified;
  - verified numerical parameters;
  - assumptions and coordinate conventions.
- Use the conventions in `PROJECT_STATE.md` section 4 everywhere: Webots ENU world, FLU body frame, SI units, metres in meshes, motor numbering M1 FR CCW, M2 RR CW, M3 RL CCW, M4 FL CW.
- No magic numbers. CAD and Webots files are generated from `docs/specs.json`; never edit them by hand. To change a number, change an input in `docs/derive_specs.py`, then run, in order:
  1. `python3 docs/derive_specs.py`
  2. `python3 cad/generate_parts.py`
  3. `python3 docs/derive_specs.py` again
  4. `python3 analysis/verify_step1.py`
  5. `python3 docs/derive_specs.py` a third time
  6. `python3 webots/generate_webots.py`
  7. `python3 analysis/verify_step3.py`
- After an input change, the first `derive_specs.py` run uses analytic masses until the CAD is rebuilt from the same inputs (inputs-hash guard).
- STLs are in metres. Each STL has its own part frame, listed in `cad/cad_properties.json → part_frames`.
- A number counts as verified only when a script or Webots produced it. Otherwise list it as an assumption.
- Work one step at a time. Wait for the user's next step before starting it.

## Tools

- In cloud sessions on the `markpais.github.io` environment, the setup script installs Webots at `/opt/webots` and the webotMCP server at `/opt/webotMCP`.
- Before using the `webots` MCP server (registered in `.mcp.json`), start a virtual display: `Xvfb :99 -screen 0 1280x720x24 &`.
- Headless runs: `xvfb-run -a /opt/webots/webots --batch --mode=fast --no-rendering --stdout --stderr --minimize <world>`.
- Demo video: `python3 analysis/make_demo_video.py` renders `webots/worlds/demo_studio.wbt` and `demo_showcase.wbt` (generated; never edit by hand) and composes `analysis/demo/hybrid_drone_ad.mp4`. Use `--compose` to re-cut from `analysis/demo/raw/` without re-rendering.
