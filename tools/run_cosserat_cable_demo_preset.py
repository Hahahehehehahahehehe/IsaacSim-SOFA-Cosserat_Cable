import argparse
import os
import subprocess
import sys
from pathlib import Path


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
VERIFY_SCRIPT = ROOT / "tools" / "verify_omni_sofa_bridge_extension.py"
DEFAULT_EXPORT = ROOT / "generated_scenes" / "cosserat_cable_curve.usda"
DEFAULT_FACTORY_EXPORT = ROOT / "generated_scenes" / "cosserat_cable_factory_franka.usda"
DEFAULT_FACTORY_TIP_EXPORT = ROOT / "generated_scenes" / "cosserat_cable_factory_franka_tip.usda"
DEFAULT_FACTORY_BVP_EXPORT = ROOT / "generated_scenes" / "cosserat_cable_factory_franka_bvp.usda"
DEFAULT_CABLE_ONLY_BVP_EXPORT = ROOT / "generated_scenes" / "cosserat_cable_bvp_cable_only.usda"
SOFA_ENV_PREFIXES_TO_CLEAR = (
    "SOFA_BRIDGE_OUTPUT_MODE",
    "SOFA_BRIDGE_CURVE_",
    "SOFA_BRIDGE_MESH_PATH",
    "SOFA_BRIDGE_SCENE",
    "SOFA_BRIDGE_EXPECTED_",
    "SOFA_BRIDGE_EXPORT_",
    "SOFA_BRIDGE_METRICS_",
    "SOFA_BRIDGE_PIN_",
    "SOFA_BRIDGE_ROBOT_",
    "SOFA_BRIDGE_STAGE_LOAD_",
    "SOFA_BRIDGE_WRITE_METRICS",
)


def main():
    parser = argparse.ArgumentParser(description="Run the Isaac/SOFA Cosserat cable curve demo preset.")
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--export-stage", type=Path, default=DEFAULT_EXPORT)
    parser.add_argument("--factory-driver", action="store_true")
    parser.add_argument("--tip-driver", action="store_true")
    parser.add_argument("--bvp-driver", action="store_true")
    parser.add_argument("--cable-only", action="store_true", help="Hide the robot and drive the BVP cable with a visible target marker.")
    parser.add_argument("--keep-log", action="store_true")
    args = parser.parse_args()
    if args.frames <= 0:
        raise ValueError("--frames must be positive")

    if args.cable_only:
        args.bvp_driver = True
        args.factory_driver = False
        args.tip_driver = False
    elif args.bvp_driver:
        args.tip_driver = False
        args.factory_driver = True
    if args.tip_driver:
        args.factory_driver = True
    if args.export_stage == DEFAULT_EXPORT:
        if args.cable_only:
            args.export_stage = DEFAULT_CABLE_ONLY_BVP_EXPORT
        elif args.bvp_driver:
            args.export_stage = DEFAULT_FACTORY_BVP_EXPORT
        elif args.tip_driver:
            args.export_stage = DEFAULT_FACTORY_TIP_EXPORT
        elif args.factory_driver:
            args.export_stage = DEFAULT_FACTORY_EXPORT
    export_path = resolve_export_path(args.export_stage)
    log_path = export_path.with_suffix(".log")
    env = make_env(args.frames, export_path, args.factory_driver, args.tip_driver, args.bvp_driver, args.cable_only)

    print(f"cosserat_cable_frames={args.frames}")
    print(f"cosserat_cable_export_stage={export_path}")
    returncode, output = run_verifier_streaming(env, log_path, args.timeout)
    if args.keep_log or returncode != 0:
        print(f"cosserat_cable_log={log_path}")
    if returncode != 0:
        excerpt = "\n".join(output.splitlines()[-80:])
        raise RuntimeError(f"Cosserat cable verifier failed with {returncode}:\n{excerpt}")

    validate_export(export_path, args.frames, int(env["SOFA_BRIDGE_EXPECTED_POINTS"]))
    if not args.keep_log and log_path.exists():
        log_path.unlink()
    print("cosserat_cable_status=ok")


def run_verifier_streaming(env: dict, log_path: Path, timeout: float):
    log_path.parent.mkdir(parents=True, exist_ok=True)
    lines = []
    with log_path.open("w", encoding="utf-8", errors="replace") as log:
        proc = subprocess.Popen(
            [sys.executable, str(VERIFY_SCRIPT)],
            cwd=str(ROOT),
            env=env,
            text=True,
            encoding="utf-8",
            errors="replace",
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=1,
        )
        try:
            assert proc.stdout is not None
            for line in proc.stdout:
                lines.append(line)
                log.write(line)
                log.flush()
            return proc.wait(timeout=timeout), "".join(lines)
        except subprocess.TimeoutExpired:
            proc.kill()
            try:
                remaining, _ = proc.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                remaining = ""
            if remaining:
                lines.append(remaining)
                log.write(remaining)
            timeout_line = f"\nCosserat cable verifier timed out after {timeout} seconds\n"
            lines.append(timeout_line)
            log.write(timeout_line)
            log.flush()
            return 124, "".join(lines)


def resolve_export_path(path: Path):
    export_path = path if path.is_absolute() else ROOT / path
    export_path.parent.mkdir(parents=True, exist_ok=True)
    return export_path


def make_env(
    frames: int,
    export_path: Path,
    factory_driver: bool,
    tip_driver: bool = False,
    bvp_driver: bool = False,
    cable_only: bool = False,
):
    env = clean_env(os.environ.copy())
    env.update(
        {
            "OMNI_KIT_ACCEPT_EULA": "YES",
            "PROJECT_ISSAC_ROOT": str(ROOT),
            "SOFA_BRIDGE_SCENE": str(ROOT / "verify_sofa_cosserat_cable.scn"),
            "SOFA_BRIDGE_OUTPUT_MODE": "curve",
            "SOFA_BRIDGE_CURVE_PATH": "/SOFA/CableCurve",
            "SOFA_BRIDGE_CURVE_WIDTH": "0.02",
            "SOFA_BRIDGE_EXPECTED_POINTS": "11",
            "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "11",
            "SOFA_BRIDGE_EXPECTED_MIN_CABLE_LENGTH": "0.9",
            "SOFA_BRIDGE_VERIFY_FRAMES": str(frames),
            "SOFA_BRIDGE_WRITE_METRICS": "1",
            "SOFA_BRIDGE_METRICS_PROFILE": "state",
            "SOFA_BRIDGE_EXPORT_STAGE": str(export_path),
            "SOFA_BRIDGE_EXPORT_ANIMATION": "1",
        }
    )
    if cable_only:
        env.update(make_bvp_env())
        env.update(make_cable_only_driver_schedule(frames))
    elif factory_driver:
        from factory_franka_paths import (
            GRIPPER_OPEN_M,
            HAND_LINK,
            LEFT_FINGER_LINK,
            RIGHT_FINGER_LINK,
            USD as FRANKA_USD,
            WORLD_ROOT,
            arm_and_gripper_command,
        )

        env.update(
            {
                "SOFA_BRIDGE_SCENE": str(ROOT / "verify_sofa_cosserat_cable_driver.scn"),
                "SOFA_BRIDGE_ROBOT_USD": FRANKA_USD,
                "SOFA_BRIDGE_ROBOT_PRIM_PATH": WORLD_ROOT,
                "SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH": HAND_LINK,
                "SOFA_BRIDGE_ROBOT_DRIVER_KINEMATIC": "1",
                "SOFA_BRIDGE_ROBOT_JOINT_STATE_EACH_UPDATE": "0",
                "SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES": "1000",
                "SOFA_BRIDGE_PIN_INDEX": "0",
                "SOFA_BRIDGE_PIN_DRIVER_PATH": HAND_LINK,
                "SOFA_BRIDGE_PIN_DRIVER_POSE": "1",
                "SOFA_BRIDGE_PIN_DRIVER_OFFSETS": "0:0 0 0",
                "SOFA_BRIDGE_EXPORT_ANIMATION_XFORMS": "1",
                "SOFA_BRIDGE_EXPORT_ANIMATION_XFORM_ROOT": WORLD_ROOT,
            }
        )
        start_arm = (0, -30, 0, -100, 0, 55, 45)
        end_arm = (15, -38, -10, -98, 8, 58, 35)
        env["SOFA_BRIDGE_ROBOT_JOINT_POSITIONS"] = arm_and_gripper_command(start_arm, GRIPPER_OPEN_M)
        env["SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER"] = arm_and_gripper_command(end_arm, GRIPPER_OPEN_M)
        env["SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME"] = str(max(1, frames // 2))
        env.update(make_smooth_joint_schedule(frames, start_arm, end_arm, GRIPPER_OPEN_M, arm_and_gripper_command))
        if bvp_driver:
            env.update(
                {
                    **make_bvp_env(),
                    "SOFA_BRIDGE_PIN_DRIVER_PATH": HAND_LINK,
                    "SOFA_BRIDGE_PIN_DRIVER_OFFSETS": "0:0 0 0",
                    "SOFA_BRIDGE_PIN_DRIVER_MIDPOINT_PATHS": f"{LEFT_FINGER_LINK};{RIGHT_FINGER_LINK}",
                }
            )
        elif tip_driver:
            env.update(
                {
                    "SOFA_BRIDGE_SCENE": str(ROOT / "verify_sofa_cosserat_cable_tip_driver.scn"),
                    "SOFA_BRIDGE_PIN_DRIVER_TARGET_STATE": "tip_target_mo",
                    "SOFA_BRIDGE_EXPECTED_MIN_CABLE_LENGTH": "0.75",
                    "SOFA_BRIDGE_EXPECTED_START_ANCHOR_MAX_DISTANCE": "0.02",
                    "SOFA_BRIDGE_EXPECTED_MIN_MID_BEND": "0.02",
                    "SOFA_BRIDGE_EXPECTED_MAX_TIP_DRIVER_DISTANCE": "0.25",
                }
            )
    return env


def make_bvp_env():
    return {
        "SOFA_BRIDGE_SCENE": str(ROOT / "verify_sofa_cosserat_cable_bvp.scn"),
        "SOFA_BRIDGE_EXPECTED_POINTS": "41",
        "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "41",
        "SOFA_BRIDGE_PIN_INDEX": "0",
        "SOFA_BRIDGE_PIN_DRIVER_PATH": "/World/CablePinDriver",
        "SOFA_BRIDGE_PIN_DRIVER_POSE": "1",
        "SOFA_BRIDGE_PIN_DRIVER_OFFSETS": "0:0 0 0",
        "SOFA_BRIDGE_PIN_DRIVER_BVP": "1",
        "SOFA_BRIDGE_PIN_TARGET_VISUALIZE": "1",
        "SOFA_BRIDGE_PIN_DRIVER_BVP_STATE_COUNT": "4",
        "SOFA_BRIDGE_PIN_DRIVER_BVP_AXES": "0 1 2",
        "SOFA_BRIDGE_PIN_DRIVER_BVP_TOLERANCE": "0.005",
        "SOFA_BRIDGE_PIN_DRIVER_BVP_ITERATIONS": "30",
        "SOFA_BRIDGE_PIN_DRIVER_BVP_DAMPING": "1e-4",
        "SOFA_BRIDGE_EXPECTED_MIN_CABLE_LENGTH": "0.75",
        "SOFA_BRIDGE_EXPECTED_START_ANCHOR_MAX_DISTANCE": "0.02",
        "SOFA_BRIDGE_EXPECTED_MIN_MID_BEND": "0.08",
        "SOFA_BRIDGE_EXPECTED_MAX_TIP_DRIVER_DISTANCE": "0.05",
    }


def make_cable_only_driver_schedule(frames: int):
    keys = [
        (0.62, 0.08, 0.18),
        (0.35, 0.58, 0.58),
        (0.78, 0.22, 0.42),
    ]
    env = {
        "SOFA_BRIDGE_WRITE_DRIVER_POSE": "1",
        "SOFA_BRIDGE_PIN_DRIVER_TRANSLATION": f"{keys[0][0]} {keys[0][1]} {keys[0][2]}",
        "SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG": "0 0 0",
    }
    if frames <= 1:
        return env
    schedule = []
    for frame in range(frames):
        u = frame / float(frames - 1)
        if u <= 0.5:
            t = u / 0.5
            start, end = keys[0], keys[1]
        else:
            t = (u - 0.5) / 0.5
            start, end = keys[1], keys[2]
        s = t * t * (3.0 - 2.0 * t)
        point = tuple(a + (b - a) * s for a, b in zip(start, end))
        name = f"SOFA_BRIDGE_PIN_DRIVER_POSE_{frame:04d}"
        env[name] = f"{point[0]} {point[1]} {point[2]} 0 0 0"
        schedule.append(f"{frame}:{name}")
    env["SOFA_BRIDGE_PIN_DRIVER_POSE_SCHEDULE"] = ";".join(schedule)
    return env


def make_smooth_joint_schedule(frames: int, start_arm, end_arm, gripper_open_m: float, command_fn):
    if frames <= 1:
        return {}
    env = {}
    schedule = []
    for frame in range(frames):
        t = frame / float(frames - 1)
        s = t * t * (3.0 - 2.0 * t)
        arm = tuple(start + (end - start) * s for start, end in zip(start_arm, end_arm))
        name = f"SOFA_BRIDGE_ROBOT_JOINT_SCHEDULE_{frame:04d}"
        env[name] = command_fn(arm, gripper_open_m)
        schedule.append(f"{frame}:{name}")
    env["SOFA_BRIDGE_ROBOT_JOINT_SCHEDULE"] = ";".join(schedule)
    return env


def clean_env(env: dict):
    for name in list(env):
        if any(name == prefix or name.startswith(prefix) for prefix in SOFA_ENV_PREFIXES_TO_CLEAR):
            env.pop(name, None)
    return env


def validate_export(export_path: Path, frames: int, expected_points: int = 11):
    if not export_path.exists():
        raise RuntimeError(f"Expected exported USD stage to exist: {export_path}")
    text = export_path.read_text(encoding="utf-8")
    required = [
        'def BasisCurves "CableCurve"',
        "point3f[] points",
        "point3f[] points.timeSamples",
        f"int[] curveVertexCounts = [{expected_points}]",
        "float[] widths",
        f"custom int sofa:cablePointCount = {expected_points}",
        "custom float sofa:cableLength",
        "custom float3 sofa:cableEndpoint",
        "startTimeCode = 0",
        f"endTimeCode = {frames - 1}",
    ]
    if "factory_franka" in export_path.name:
        required.append('def Xform "FactoryFranka"')
    missing = [item for item in required if item not in text]
    if missing:
        raise RuntimeError(f"Exported Cosserat cable stage is missing expected content: {missing}")


if __name__ == "__main__":
    main()
