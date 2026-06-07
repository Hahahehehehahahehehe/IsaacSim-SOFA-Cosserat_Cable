# IsaacSim SOFA Cosserat Cable

This repository is an Isaac Sim and SOFA bridge focused on high-fidelity cable simulation with the SOFA Cosserat plugin.

The goal is to replace a traditional rigid-body chain cable approximation with a continuous Cosserat rod model. Isaac Sim provides the robot scene, USD stage, animation export, and visual inspection. SOFA owns the cable mechanics, and the bridge synchronizes SOFA curve samples back into Isaac as USD `BasisCurves`.

## Current Status

- SOFA can load the Cosserat plugin and run minimal cable scenes in batch mode.
- The bridge backend exposes curve-point output in addition to the older mesh output path.
- The Isaac extension can export `/SOFA/CableCurve` as a time-sampled USD curve.
- Factory Franka can drive a cable endpoint from the gripper area.
- A BVP-style inverse solve path can solve Cosserat strain states so the cable tip follows a target position.
- The cleanest demo is currently `--cable-only`, which hides the robot and drives a visible hard-pin target on a larger trajectory.

This is still a research prototype. It is suitable for validating the Isaac/SOFA data path and hard-pin driven Cosserat cable behavior, not yet for fully bidirectional contact or friction with Isaac rigid bodies.

## Repository Layout

| Path | Purpose |
| --- | --- |
| `extensions/omni.sofa.bridge/` | Isaac Sim extension that launches the SOFA bridge server and writes SOFA output into USD. |
| `sofa_bridge_backend/` | C ABI backend DLL wrapping the SOFA scene operations used by the Python bridge server. |
| `minimal_sofa_host/` | Small standalone SOFA host used for low-level build and loading checks. |
| `tools/sofa_bridge_server.py` | Out-of-process JSON bridge around the backend DLL. |
| `tools/verify_omni_sofa_bridge_extension.py` | Isaac headless verifier and USD exporter. |
| `tools/run_cosserat_cable_demo_preset.py` | Main Cosserat cable demo preset. |
| `tools/factory_franka_paths.py` | Factory Franka USD/link/joint path constants used by the demo preset. |
| `tools/generate_tetra_*.py` | Reusable tetrahedral mesh/scene generators kept for future soft-body or fixture work. |
| `verify_sofa_cosserat_*.scn` | SOFA Cosserat plugin and cable verification scenes. |
| `external/Cosserat/Cosserat-master/` | Local copy of the SofaDefrost Cosserat plugin source. |
| `sofa-master/` | Local SOFA source tree used by the current Windows build flow. |
| `generated_scenes/` | Generated USDA exports and logs. Only `.gitkeep` is tracked. |

## Prerequisites

The current local setup was developed on Windows with:

- Python 3.11
- NVIDIA Isaac Sim 5.x installed in `.venv-isaacsim`
- Visual Studio C++ toolchain
- SOFA built from `sofa-master`
- Cosserat plugin built from `external/Cosserat/Cosserat-master`

Large local environments and build outputs are intentionally ignored:

- `.venv-isaacsim/`
- `sofa-master/.pixi/`
- `minimal_sofa_host/build/`
- `sofa_bridge_backend/build/`
- `external/Cosserat/build*/`
- `generated_scenes/*.usda`

## Build

From a PowerShell terminal at the repository root:

```powershell
cd D:\Labworks\Project_Issac
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
```

Build or rebuild SOFA minimal:

```powershell
.\build_sofa_minimal_vs2026.bat
```

Build the minimal SOFA host:

```powershell
.\build_minimal_sofa_host_vs2026.bat
```

Build the bridge backend DLL:

```powershell
.\build_sofa_bridge_backend_vs2026.bat
```

Build the Cosserat plugin:

```powershell
.\build_cosserat_plugin_vs2026.bat
```

The PowerShell variants in `tools/` are also available for the backend and Cosserat plugin:

```powershell
.\tools\build_sofa_bridge_backend.ps1
.\tools\build_cosserat_plugin_vs2026.ps1
```

## Quick Checks

Check the Isaac Python environment:

```powershell
.\.venv-isaacsim\Scripts\python.exe tools\diagnose_isaacsim_env.py
```

Check the SOFA bridge server with the minimal SOFA scene:

```powershell
.\.venv-isaacsim\Scripts\python.exe tools\verify_sofa_bridge_server.py
```

Check Cosserat curve output through the bridge server:

```powershell
$env:SOFA_BRIDGE_VERIFY_SERVER_SCENE = "D:\Labworks\Project_Issac\verify_sofa_cosserat_cable.scn"
$env:SOFA_BRIDGE_VERIFY_CURVE = "1"
.\.venv-isaacsim\Scripts\python.exe tools\verify_sofa_bridge_server.py
Remove-Item Env:\SOFA_BRIDGE_VERIFY_SERVER_SCENE
Remove-Item Env:\SOFA_BRIDGE_VERIFY_CURVE
```

## Run Demos

Cable-only BVP demo. This is the recommended visual demo because it avoids distracting Franka articulation flicker and shows a larger cable deformation:

```powershell
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:OMNI_KIT_ACCEPT_EULA = "YES"
.\.venv-isaacsim\Scripts\python.exe tools\run_cosserat_cable_demo_preset.py --cable-only --frames 120 --keep-log
```

Default output:

```text
generated_scenes\cosserat_cable_bvp_cable_only.usda
```

Factory Franka BVP demo. The pin target is the midpoint between `panda_leftfinger` and `panda_rightfinger`:

```powershell
.\.venv-isaacsim\Scripts\python.exe tools\run_cosserat_cable_demo_preset.py --bvp-driver --frames 120 --keep-log
```

Default output:

```text
generated_scenes\cosserat_cable_factory_franka_bvp.usda
```

Basic cable curve export without Franka:

```powershell
.\.venv-isaacsim\Scripts\python.exe tools\run_cosserat_cable_demo_preset.py --frames 60 --keep-log
```

## How The Hard Pin Works

The most useful hard-pin path is the BVP inverse solve mode:

1. Isaac provides a target position, either from a visible `/World/CablePinDriver` marker or from the midpoint between the Franka fingers.
2. The extension sends that target to `tools/sofa_bridge_server.py`.
3. The server solves for Cosserat strain variables so the sampled cable tip approaches the target.
4. The solved SOFA curve points are written back to Isaac as `/SOFA/CableCurve`.

This is different from a normal SOFA `BilateralLagrangianConstraint`. The standard constraint path did not reliably propagate the desired endpoint lock through the Cosserat mapping in this prototype, so the current hard-pin implementation solves the Cosserat boundary condition directly.

## Known Limitations

- The BVP solve currently targets endpoint position, not full endpoint pose or contact wrench.
- The visible cable is a USD `BasisCurves` centerline with width, not a physically generated tube mesh.
- The Factory Franka stage can flicker during exported articulation playback on some frames. Use `--cable-only` for the cleanest cable-focused demo.
- Contact, friction, and bidirectional Isaac/SOFA coupling are not part of the cleaned Cosserat cable demo path yet.
- `sofa-master/` and `external/Cosserat/Cosserat-master/` are local source copies; check their upstream licenses before redistributing derived binaries.

## License

Project glue code is under the repository `LICENSE`. SOFA and SofaDefrost Cosserat keep their own upstream licenses inside their source trees.
