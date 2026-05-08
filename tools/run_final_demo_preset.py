import argparse
import os
import subprocess
import sys
from pathlib import Path


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
VERIFY_SCRIPT = ROOT / "tools" / "verify_omni_sofa_bridge_extension.py"
DEFAULT_EXPORT = ROOT / "generated_scenes" / "final_demo_ur10e_attachment.usda"
SOFA_ENV_PREFIXES_TO_CLEAR = (
    "SOFA_BRIDGE_PIN_",
    "SOFA_BRIDGE_ROBOT_",
    "SOFA_BRIDGE_CREATE_DEMO_VIEW",
    "SOFA_BRIDGE_CREATE_TEST_ROBOT",
    "SOFA_BRIDGE_DEMO_",
    "SOFA_BRIDGE_EXPECTED_METRIC_",
    "SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT",
    "SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT",
    "SOFA_BRIDGE_EXPECTED_MIN_",
    "SOFA_BRIDGE_EXPECTED_PIN_",
    "SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM",
    "SOFA_BRIDGE_EXPORT_ANIMATION",
    "SOFA_BRIDGE_EXPORT_ANIMATION_XFORMS",
    "SOFA_BRIDGE_EXPORT_STAGE",
    "SOFA_BRIDGE_METRICS_INTERVAL",
    "SOFA_BRIDGE_METRICS_PROFILE",
    "SOFA_BRIDGE_WRITE_DRIVER_POSE",
    "SOFA_BRIDGE_WRITE_METRICS",
)


def main():
    parser = argparse.ArgumentParser(
        description="Run the final Isaac/SOFA UR10e soft-body attachment demo preset."
    )
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--metrics-profile", choices=("state", "full"), default="full")
    parser.add_argument("--export-stage", type=Path, default=DEFAULT_EXPORT)
    parser.add_argument("--keep-log", action="store_true")
    args = parser.parse_args()
    if args.frames <= 8:
        raise ValueError("--frames must be greater than 8 so the UR10e joint update is exercised")

    export_path = resolve_export_path(args.export_stage)
    log_path = export_path.with_suffix(".log")
    env = make_env(args.frames, args.metrics_profile, export_path)

    print(f"final_demo_frames={args.frames}")
    print(f"final_demo_metrics_profile={args.metrics_profile}")
    print(f"final_demo_export_stage={export_path}")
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
        log_path.parent.mkdir(parents=True, exist_ok=True)
        log_path.write_text(completed.stdout, encoding="utf-8")
        print(f"final_demo_log={log_path}")
    if completed.returncode != 0:
        excerpt = "\n".join(completed.stdout.splitlines()[-80:])
        raise RuntimeError(f"Final demo verifier failed with {completed.returncode}:\n{excerpt}")

    validate_export(export_path, args.metrics_profile, args.frames)
    if not args.keep_log and log_path.exists():
        log_path.unlink()
    print("final_demo_status=ok")


def resolve_export_path(path: Path):
    export_path = path if path.is_absolute() else ROOT / path
    export_path.parent.mkdir(parents=True, exist_ok=True)
    return export_path


def make_env(frames: int, metrics_profile: str, export_path: Path):
    env = clean_env(os.environ.copy())
    env.update(
        {
            "OMNI_KIT_ACCEPT_EULA": "YES",
            "PROJECT_ISSAC_ROOT": str(ROOT),
            "SOFA_BRIDGE_SCENE": str(ROOT / "verify_sofa_imported_soft_block_vtk.scn"),
            "SOFA_BRIDGE_EXPECTED_POINTS": "45",
            "SOFA_BRIDGE_EXPECTED_TRIANGLES": "80",
            "SOFA_BRIDGE_VERIFY_FRAMES": str(frames),
            "SOFA_BRIDGE_WRITE_METRICS": "1",
            "SOFA_BRIDGE_METRICS_PROFILE": metrics_profile,
            "SOFA_BRIDGE_EXPORT_STAGE": str(export_path),
            "SOFA_BRIDGE_EXPORT_ANIMATION": "1",
            "SOFA_BRIDGE_EXPORT_ANIMATION_XFORMS": "1",
            "SOFA_BRIDGE_CREATE_DEMO_VIEW": "1",
            "SOFA_BRIDGE_ROBOT_USD": "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd",
            "SOFA_BRIDGE_ROBOT_PRIM_PATH": "/World/UR10e",
            "SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH": "/World/UR10e/wrist_3_link",
            "SOFA_BRIDGE_ROBOT_DRIVER_KINEMATIC": "1",
            "SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES": "1000",
            "SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME": "world",
            "SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER": "1 0.2 0.2",
            "SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS": "0.26",
            "SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS": "4",
            "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS": (
                "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;"
                "wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
            ),
            "SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME": "8",
            "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER": (
                "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;"
                "wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
            ),
            "SOFA_BRIDGE_EXPECTED_PIN_POINTS": (
                "24:0.6663976 0.64014196 0.23007783;"
                "9:0.64453167 0.64641416 0.031375684;"
                "19:0.7190158 0.4475532 0.2182083;"
                "29:0.61377937 0.83273077 0.24194737"
            ),
            "SOFA_BRIDGE_EXPECTED_PIN_TOLERANCE": "0.0005",
            "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
            "SOFA_BRIDGE_EXPECTED_METRIC_STEP": str(frames),
            "SOFA_BRIDGE_EXPECTED_PIN_ACTIVE": "1",
            "SOFA_BRIDGE_EXPECTED_PIN_COUNT": "4",
            "SOFA_BRIDGE_EXPECTED_PIN_INDICES": "24 9 19 29",
        }
    )
    if metrics_profile == "full":
        env["SOFA_BRIDGE_EXPECTED_MIN_MAX_DISPLACEMENT"] = "0.05"
        env["SOFA_BRIDGE_EXPECTED_MIN_MEAN_DISPLACEMENT"] = "0.01"
    return env


def clean_env(env: dict):
    for name in list(env):
        if any(name == prefix or name.startswith(prefix) for prefix in SOFA_ENV_PREFIXES_TO_CLEAR):
            env.pop(name, None)
    return env


def validate_export(export_path: Path, metrics_profile: str, frames: int):
    if not export_path.exists():
        raise RuntimeError(f"Expected exported USD stage to exist: {export_path}")
    text = export_path.read_text(encoding="utf-8")
    required = [
        'def Mesh "BridgeMesh"',
        "point3f[] points",
        "point3f[] points.timeSamples",
        "int[] faceVertexIndices",
        "custom int sofa:pointCount = 45",
        "custom int sofa:pinCount = 4",
        "custom int[] sofa:pinIndices = [24, 9, 19, 29]",
        'def Camera "DemoCamera"',
        'def DistantLight "DemoKeyLight"',
        "startTimeCode = 0",
        f"endTimeCode = {frames - 1}",
    ]
    if metrics_profile == "full":
        required.extend(
            (
                "custom float sofa:maxDisplacement",
                "custom float sofa:meanDisplacement",
            )
        )
    missing = [item for item in required if item not in text]
    if "custom bool sofa:pinActive = 1" not in text and "custom bool sofa:pinActive = true" not in text:
        missing.append("custom bool sofa:pinActive")
    if missing:
        raise RuntimeError(f"Exported USD stage is missing expected content: {missing}")
    print(f"final_demo_export_validated={export_path}")


if __name__ == "__main__":
    main()
