# Workspace rules

This repository holds the hybrid air-ground drone project: a 5-inch quad with toroidal props and passive rolling hoops.

- `PROJECT_STATE.md` is the source of truth. Read it at the start of every session.
- After every user prompt, update `PROJECT_STATE.md` with:
  - the exact file paths created or modified;
  - verified numerical parameters;
  - assumptions and coordinate conventions.
- Use the conventions in `PROJECT_STATE.md` section 4 everywhere: Webots ENU world, FLU body frame, SI units, metres in meshes.
- A number counts as verified only when a script or Webots produced it. Otherwise list it as an assumption.
- Work one step at a time. Wait for the user's next step before starting it.
