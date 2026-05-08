import argparse
import os
import subprocess
import sys
from pathlib import Path


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
VERIFY_SCRIPT = ROOT / "tools" / "verify_omni_sofa_bridge_extension.py"
DEFAULT_EXPORT = ROOT / "generated_scenes" / "contact_demo_ur10e_proxy.usda"

# Sphere centers in each link's local frame (meters). Derived from Isaac's ur10e.urdf
# (Universal Robots ur_description): upper_arm–forearm span 0.6127 m along parent -X;
# forearm–wrist_1 span 0.57155 m along -X; wrist collision meshes stack along local -Z
# (wrist_1/2/3 visual origins 0.135 / 0.12 / 0.1168 m on Z).
UR10E_CONTACT_PROXY_LOCALS = (
    ("upper_arm_link", (0.0, 0.0, 0.0)),
    ("upper_arm_link", (-0.153, 0.0, 0.0)),
    ("upper_arm_link", (-0.306, 0.0, 0.0)),
    ("upper_arm_link", (-0.460, 0.0, 0.0)),
    ("upper_arm_link", (-0.580, 0.0, 0.0)),
    ("forearm_link", (0.0, 0.0, 0.035)),
    ("forearm_link", (-0.12, 0.0, 0.035)),
    ("forearm_link", (-0.24, 0.0, 0.035)),
    ("forearm_link", (-0.36, 0.0, 0.035)),
    ("forearm_link", (-0.48, 0.0, 0.035)),
    ("wrist_1_link", (0.0, 0.0, 0.0)),
    ("wrist_1_link", (0.0, 0.0, -0.045)),
    ("wrist_1_link", (0.0, 0.0, -0.09)),
    ("wrist_1_link", (0.0, 0.0, -0.135)),
    ("wrist_2_link", (0.0, 0.0, 0.0)),
    ("wrist_2_link", (0.0, 0.0, -0.06)),
    ("wrist_2_link", (0.0, 0.0, -0.12)),
    ("wrist_3_link", (0.0, 0.0, 0.0)),
    ("wrist_3_link", (0.0, 0.0, -0.039)),
    ("wrist_3_link", (0.0, 0.0, -0.078)),
    ("wrist_3_link", (0.0, 0.0, -0.1168)),
)


def ur10e_contact_proxy_chain_env(robot_prim: str) -> str:
    robot = robot_prim.rstrip("/")
    parts = []
    for link, offset in UR10E_CONTACT_PROXY_LOCALS:
        ox, oy, oz = offset
        parts.append(f"{robot}/{link}|{ox} {oy} {oz}")
    return ";".join(parts)


def main():
    parser = argparse.ArgumentParser(
        description="Run the SOFA proxy-contact feedback demo preset."
    )
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--export-stage", type=Path, default=DEFAULT_EXPORT)
    parser.add_argument("--keep-log", action="store_true")
    args = parser.parse_args()
    if args.frames <= 8:
        raise ValueError("--frames must be greater than 8 so the UR10e joint update is exercised")

    export_path = args.export_stage if args.export_stage.is_absolute() else ROOT / args.export_stage
    export_path.parent.mkdir(parents=True, exist_ok=True)
    log_path = export_path.with_suffix(".log")
    env = make_env(args.frames, export_path)

    print(f"contact_demo_frames={args.frames}")
    print(f"contact_demo_export_stage={export_path}")
    completed = subprocess.run(
        [sys.executable, str(VERIFY_SCRIPT)],
        cwd=str(ROOT),
        env=env,
        text=True,
        encoding="utf-8",
        errors="replace",
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=args.timeout,
        check=False,
    )
    if args.keep_log or completed.returncode != 0:
        log_path.write_text(completed.stdout, encoding="utf-8")
        print(f"contact_demo_log={log_path}")
    if completed.returncode != 0:
        excerpt = "\n".join(completed.stdout.splitlines()[-80:])
        raise RuntimeError(f"Contact demo verifier failed with {completed.returncode}:\n{excerpt}")

    validate_export(export_path, args.frames)
    if not args.keep_log and log_path.exists():
        log_path.unlink()
    print("contact_demo_status=ok")


def make_env(frames: int, export_path: Path):
    env = clean_env(os.environ.copy())
    env.update(
        {
            "OMNI_KIT_ACCEPT_EULA": "YES",
            "PROJECT_ISSAC_ROOT": str(ROOT),
            "SOFA_BRIDGE_SCENE": str(ROOT / "verify_sofa_imported_soft_block_vtk_contact.scn"),
            "SOFA_BRIDGE_EXPECTED_POINTS": "45",
            "SOFA_BRIDGE_EXPECTED_TRIANGLES": "80",
            "SOFA_BRIDGE_VERIFY_FRAMES": str(frames),
            "SOFA_BRIDGE_GRAVITY": "0 0 0",
            "SOFA_BRIDGE_WRITE_METRICS": "1",
            "SOFA_BRIDGE_METRICS_PROFILE": "full",
            "SOFA_BRIDGE_EXPORT_STAGE": str(export_path),
            "SOFA_BRIDGE_EXPORT_ANIMATION": "1",
            "SOFA_BRIDGE_EXPORT_ANIMATION_XFORMS": "1",
            "SOFA_BRIDGE_CREATE_DEMO_VIEW": "1",
            "SOFA_BRIDGE_ROBOT_USD": "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd",
            "SOFA_BRIDGE_ROBOT_PRIM_PATH": "/World/UR10e",
            "SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH": "/World/UR10e/wrist_3_link",
            "SOFA_BRIDGE_ROBOT_DRIVER_KINEMATIC": "1",
            "SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES": "1000",
            "SOFA_BRIDGE_PIN_ACTIVE_START_STEP": str(frames + 10),
            "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS": (
                "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;"
                "wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
            ),
            "SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME": "8",
            "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER": (
                "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;"
                "wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
            ),
            "SOFA_BRIDGE_CONTACT_ENABLE": "1",
            "SOFA_BRIDGE_CONTACT_PROXY_CHAIN": ur10e_contact_proxy_chain_env("/World/UR10e"),
            "SOFA_BRIDGE_CONTACT_PROXY_RADIUS": "0.058",
            "SOFA_BRIDGE_CONTACT_PROXY_VISUAL_RADIUS": "0.06",
            "SOFA_BRIDGE_CONTACT_PROXY_STIFFNESS": "3500",
            "SOFA_BRIDGE_CONTACT_CONTROL_CLAMP": "1",
            "SOFA_BRIDGE_CONTACT_CONTROL_MODE": "hold",
            "SOFA_BRIDGE_CONTACT_FORCE_THRESHOLD": "20",
            "SOFA_BRIDGE_CONTACT_CLAMP_SCALE": "0",
            "SOFA_BRIDGE_CONTACT_VISUALIZE": "1",
            "SOFA_BRIDGE_CONTACT_FORCE_VECTOR_SCALE": "0.005",
            "SOFA_BRIDGE_CONTACT_FORCE_VECTOR_MAX_LENGTH": "0.35",
            "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
            "SOFA_BRIDGE_EXPECTED_METRIC_STEP": str(frames),
            "SOFA_BRIDGE_EXPECTED_MIN_MAX_DISPLACEMENT": "0.001",
            "SOFA_BRIDGE_EXPECTED_PIN_ACTIVE": "0",
            "SOFA_BRIDGE_EXPECTED_PIN_COUNT": "0",
            "SOFA_BRIDGE_EXPECTED_CONTACT_CLAMPED": "0",
        }
    )
    return env


def clean_env(env: dict):
    prefixes = (
        "SOFA_BRIDGE_CONTACT_",
        "SOFA_BRIDGE_CREATE_DEMO_VIEW",
        "SOFA_BRIDGE_CREATE_TEST_ROBOT",
        "SOFA_BRIDGE_DEMO_",
        "SOFA_BRIDGE_EXPECTED_",
        "SOFA_BRIDGE_EXPORT_",
        "SOFA_BRIDGE_GRAVITY",
        "SOFA_BRIDGE_METRICS_",
        "SOFA_BRIDGE_PIN_",
        "SOFA_BRIDGE_ROBOT_",
        "SOFA_BRIDGE_WRITE_",
    )
    for name in list(env):
        if any(name == prefix or name.startswith(prefix) for prefix in prefixes):
            env.pop(name, None)
    return env


def validate_export(export_path: Path, frames: int):
    if not export_path.exists():
        raise RuntimeError(f"Expected exported USD stage to exist: {export_path}")
    text = export_path.read_text(encoding="utf-8")
    required = [
        'def Mesh "BridgeMesh"',
        "point3f[] points.timeSamples",
        "custom bool sofa:contactActive",
        "custom float sofa:contactForceNorm",
        "custom float sofa:maxPenetration",
        "custom bool sofa:contactClamped = 0",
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
        f"endTimeCode = {frames - 1}",
    ]
    missing = [item for item in required if item not in text]
    if missing:
        raise RuntimeError(f"Exported contact demo is missing expected content: {missing}")
    print(f"contact_demo_export_validated={export_path}")


if __name__ == "__main__":
    main()
