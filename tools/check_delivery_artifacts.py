import argparse
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FINAL_DEMO_EXPORT = ROOT / "generated_scenes" / "final_demo_ur10e_attachment.usda"
CONTACT_DEMO_EXPORT = ROOT / "generated_scenes" / "contact_demo_ur10e_proxy.usda"


REQUIRED_PATHS = (
    ("isaacsim_python", ROOT / ".venv-isaacsim" / "Scripts" / "python.exe"),
    ("isaacsim_smoke_script", ROOT / "verify_isaacsim_headless.py"),
    ("sofa_runsofa", ROOT / "sofa-master" / ".pixi" / "envs" / "minimal" / "bin" / "runSofa.exe"),
    ("minimal_sofa_host", ROOT / "minimal_sofa_host" / "build" / "minimal_sofa_host.exe"),
    ("sofa_bridge_backend", ROOT / "sofa_bridge_backend" / "build" / "sofa_bridge_backend.dll"),
    ("sofa_bridge_server", ROOT / "tools" / "sofa_bridge_server.py"),
    ("backend_verifier", ROOT / "tools" / "verify_sofa_bridge_backend.py"),
    ("server_verifier", ROOT / "tools" / "verify_sofa_bridge_server.py"),
    ("extension_verifier", ROOT / "tools" / "verify_omni_sofa_bridge_extension.py"),
    ("extension_benchmark", ROOT / "tools" / "benchmark_omni_sofa_bridge_extension.py"),
    ("final_demo_preset", ROOT / "tools" / "run_final_demo_preset.py"),
    ("contact_demo_preset", ROOT / "tools" / "run_contact_demo_preset.py"),
    ("extension_toml", ROOT / "extensions" / "omni.sofa.bridge" / "config" / "extension.toml"),
    ("extension_impl", ROOT / "extensions" / "omni.sofa.bridge" / "omni" / "sofa" / "bridge" / "extension.py"),
    ("minimal_scene", ROOT / "verify_sofa_minimal.scn"),
    ("tetra_grid_scene", ROOT / "verify_sofa_tetra_grid.scn"),
    ("imported_vtk_scene", ROOT / "verify_sofa_imported_soft_block_vtk.scn"),
    ("imported_vtk_contact_scene", ROOT / "verify_sofa_imported_soft_block_vtk_contact.scn"),
    ("imported_gmsh_scene", ROOT / "verify_sofa_imported_soft_block_gmsh.scn"),
    ("imported_vtk_asset", ROOT / "assets" / "soft_meshes" / "imported_soft_block.vtk"),
    ("imported_gmsh_asset", ROOT / "assets" / "soft_meshes" / "imported_soft_block.msh"),
)


FINAL_DEMO_MARKERS = (
    'def Mesh "BridgeMesh"',
    "point3f[] points",
    "point3f[] points.timeSamples",
    "int[] faceVertexIndices",
    "custom int sofa:pointCount = 45",
    "custom bool sofa:pinActive",
    "custom int sofa:pinCount = 4",
    "custom int[] sofa:pinIndices = [24, 9, 19, 29]",
    "custom float sofa:maxDisplacement",
    "custom float sofa:meanDisplacement",
    'def Camera "DemoCamera"',
    'def DistantLight "DemoKeyLight"',
    "startTimeCode = 0",
    "endTimeCode = 19",
)

CONTACT_DEMO_MARKERS = (
    'def Mesh "BridgeMesh"',
    "point3f[] points.timeSamples",
    "custom bool sofa:contactActive",
    "custom bool sofa:contactClamped = 0",
    "custom int sofa:contactCount",
    "custom float sofa:contactForceNorm",
    "custom float sofa:maxPenetration",
    "custom int sofa:pinCount = 0",
    "custom float sofa:maxDisplacement",
    'def Xform "ContactDebug"',
    'def Sphere "ProxySphere"',
    "double radius = 0.06",
    'def Sphere "ContactPoint"',
    'def BasisCurves "ForceVector"',
    'def Camera "DemoCamera"',
    'def DistantLight "DemoKeyLight"',
    "startTimeCode = 0",
    "endTimeCode = 19",
)


def main():
    parser = argparse.ArgumentParser(description="Check required delivery artifacts without running heavy demos.")
    parser.add_argument(
        "--skip-demo-export",
        action="store_true",
        help="Do not require generated_scenes/final_demo_ur10e_attachment.usda.",
    )
    args = parser.parse_args()

    failures = []
    for label, path in REQUIRED_PATHS:
        check_path(label, path, failures)

    if not args.skip_demo_export:
        check_path("final_demo_export", FINAL_DEMO_EXPORT, failures)
        if FINAL_DEMO_EXPORT.exists():
            check_final_demo_export(FINAL_DEMO_EXPORT, failures)
        check_path("contact_demo_export", CONTACT_DEMO_EXPORT, failures)
        if CONTACT_DEMO_EXPORT.exists():
            check_markers("contact demo export", CONTACT_DEMO_EXPORT, CONTACT_DEMO_MARKERS, failures)

    if failures:
        print("delivery_check_status=failed")
        for failure in failures:
            print(f"delivery_check_error={failure}")
        return 1

    print("delivery_check_status=ok")
    print(f"delivery_check_root={ROOT}")
    if FINAL_DEMO_EXPORT.exists():
        print(f"delivery_check_final_demo_export={FINAL_DEMO_EXPORT}")
    if CONTACT_DEMO_EXPORT.exists():
        print(f"delivery_check_contact_demo_export={CONTACT_DEMO_EXPORT}")
    return 0


def check_path(label: str, path: Path, failures: list[str]):
    if path.exists():
        print(f"delivery_check_{label}=ok:{path}")
    else:
        failures.append(f"missing {label}: {path}")


def check_final_demo_export(path: Path, failures: list[str]):
    check_markers("final demo export", path, FINAL_DEMO_MARKERS, failures)


def check_markers(label: str, path: Path, markers: tuple[str, ...], failures: list[str]):
    text = path.read_text(encoding="utf-8")
    missing = [marker for marker in markers if marker not in text]
    if missing:
        failures.append(f"{label} missing markers: {missing}")
        return
    normalized = label.replace(" ", "_")
    print(f"delivery_check_{normalized}_content=ok")


if __name__ == "__main__":
    sys.exit(main())
