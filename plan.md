# Plan: Isaac Sim + SOFA Cosserat Cable

## Objective

Build a high-fidelity cable model in Isaac Sim by driving a SOFA Cosserat rod through an out-of-process bridge. The first milestone is a stable hard-pin demo where one cable endpoint follows an Isaac-side target without using a rigid-body chain approximation.

## Architecture

1. SOFA owns the cable mechanics through the SofaDefrost Cosserat plugin.
2. `sofa_bridge_backend` exposes a small C ABI for scene loading, stepping, curve samples, pin writes, and BVP solve commands.
3. `tools/sofa_bridge_server.py` wraps the backend in a JSON-line process boundary so Isaac does not directly load SOFA DLLs.
4. `extensions/omni.sofa.bridge` subscribes to Isaac physics updates, drives SOFA inputs, and writes curve samples to USD.
5. `tools/run_cosserat_cable_demo_preset.py` packages the main verification and demo modes.

## Completed

- Build path for SOFA minimal on the local Windows toolchain.
- Build path for the Cosserat plugin under `external/Cosserat/Cosserat-master`.
- Minimal Cosserat scene smoke test: `verify_sofa_cosserat_plugin.scn`.
- Cable curve scenes:
  - `verify_sofa_cosserat_cable.scn`
  - `verify_sofa_cosserat_cable_driver.scn`
  - `verify_sofa_cosserat_cable_tip_driver.scn`
  - `verify_sofa_cosserat_cable_tip_constraint.scn`
  - `verify_sofa_cosserat_cable_bvp.scn`
- Backend/server curve output support.
- Isaac USD `BasisCurves` output mode at `/SOFA/CableCurve`.
- BVP hard-pin driver mode for endpoint-position inverse solve.
- Factory Franka finger-midpoint pin target.
- Cable-only BVP demo mode with a larger smooth trajectory and visible target marker.

## Current Demo Commands

Recommended clean cable demo:

```powershell
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:OMNI_KIT_ACCEPT_EULA = "YES"
.\.venv-isaacsim\Scripts\python.exe tools\run_cosserat_cable_demo_preset.py --cable-only --frames 120 --keep-log
```

Factory Franka driven BVP demo:

```powershell
.\.venv-isaacsim\Scripts\python.exe tools\run_cosserat_cable_demo_preset.py --bvp-driver --frames 120 --keep-log
```

## Near-Term Tasks

1. Improve exported cable visualization from a centerline `BasisCurves` into a smoother inspectable tube mesh.
2. Add full endpoint pose control to the BVP solve instead of endpoint position only.
3. Add stronger logging for BVP convergence, residuals, and fallback behavior.
4. Reduce or bypass Factory Franka exported articulation flicker.
5. Add a fixture/contact scene only after the hard-pin cable path is stable.

## Risks

- Standard SOFA constraints did not reliably pin the Cosserat endpoint through the current mapping stack, so the project uses a BVP inverse solve instead.
- Isaac and SOFA remain two simulators. The current bridge is one-way for cable visualization and target driving, not a fully coupled contact solver.
- The local SOFA and Cosserat source trees are large; build outputs must stay ignored.
