# omni.sofa.bridge

Prototype Isaac Sim extension for synchronizing an out-of-process SOFA simulation into USD.

The current repository focus is Cosserat cable simulation:

- launch `tools/sofa_bridge_server.py` when the Isaac timeline plays;
- load a SOFA `.scn` file through `sofa_bridge_backend.dll`;
- advance SOFA on Isaac physics callbacks;
- read either mesh points or Cosserat curve samples from SOFA;
- write mesh output to `/SOFA/BridgeMesh` or curve output to `/SOFA/CableCurve`;
- export USD time samples for offline inspection;
- drive SOFA pins from Isaac prim poses, Factory Franka links, or a visible target marker;
- run a BVP-style Cosserat endpoint inverse solve for the hard-pin demo.

Important environment variables:

| Variable | Purpose |
| --- | --- |
| `SOFA_BRIDGE_SCENE` | SOFA scene path. |
| `SOFA_BRIDGE_OUTPUT_MODE` | `mesh` or `curve`. Cosserat demos use `curve`. |
| `SOFA_BRIDGE_CURVE_PATH` | USD path for the cable curve, usually `/SOFA/CableCurve`. |
| `SOFA_BRIDGE_PIN_DRIVER_PATH` | Isaac prim used as a pin target. |
| `SOFA_BRIDGE_PIN_DRIVER_MIDPOINT_PATHS` | Two prims whose midpoint drives the target, used for Franka fingers. |
| `SOFA_BRIDGE_PIN_DRIVER_BVP` | Enable Cosserat BVP inverse solve. |
| `SOFA_BRIDGE_EXPORT_STAGE` | Export the final USD stage to a `.usda` file. |
| `SOFA_BRIDGE_EXPORT_ANIMATION` | Write curve or mesh time samples. |

Use `tools/run_cosserat_cable_demo_preset.py` from the repository root for the supported demo entry points.
