import argparse
import os
import re
import statistics
import subprocess
import sys
import time
from pathlib import Path

from generate_tetra_grid_scene import write_scene


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
VERIFY_SCRIPT = ROOT / "tools" / "verify_omni_sofa_bridge_extension.py"
PERF_PATTERN = re.compile(r"\[omni\.sofa\.bridge\] perf (?P<body>.+)")
METRIC_KEYS = (
    "step_ms_avg",
    "step_server_ms_avg",
    "step_ipc_ms_avg",
    "pin_ms_avg",
    "pin_server_ms_avg",
    "positions_ipc_ms_avg",
    "positions_server_ms_avg",
    "points_prepare_ms_avg",
    "points_write_ms_avg",
    "usd_write_ms_avg",
    "metrics_write_ms_avg",
    "app_elapsed_ms",
)
SOFA_ENV_PREFIXES_TO_CLEAR = (
    "SOFA_BRIDGE_PIN_",
    "SOFA_BRIDGE_ROBOT_",
    "SOFA_BRIDGE_CREATE_TEST_ROBOT",
    "SOFA_BRIDGE_EXPECTED_METRIC_",
    "SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT",
    "SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT",
    "SOFA_BRIDGE_EXPECTED_MIN_",
    "SOFA_BRIDGE_EXPECTED_PIN_",
    "SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM",
    "SOFA_BRIDGE_METRICS_INTERVAL",
    "SOFA_BRIDGE_METRICS_PROFILE",
    "SOFA_BRIDGE_WRITE_DRIVER_POSE",
    "SOFA_BRIDGE_WRITE_METRICS",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--cases",
        nargs="+",
        default=["generated_grid_4", "imported_vtk", "imported_gmsh"],
        choices=(
            "generated_grid_4",
            "imported_vtk",
            "imported_vtk_metrics_basic",
            "imported_vtk_metrics_state",
            "imported_vtk_metrics",
            "imported_vtk_metrics_interval",
            "imported_vtk_pin_metrics",
            "imported_gmsh",
            "imported_vtk_ur10e",
            "imported_vtk_ur10e_release",
        ),
    )
    parser.add_argument("--repeat", type=int, default=2)
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument("--perf-log-interval", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=180.0)
    args = parser.parse_args()
    if args.repeat <= 0:
        raise ValueError("repeat must be positive")
    if args.frames <= 0:
        raise ValueError("frames must be positive")

    cases = make_cases()
    print_header()
    for case_name in args.cases:
        case = cases[case_name]
        results = [
            run_case(case, args.frames, args.perf_log_interval, args.timeout)
            for _ in range(args.repeat)
        ]
        print_summary_row(case, results, args.repeat, args.frames)


def make_cases():
    generated_scene = ROOT / "generated_scenes" / "benchmark_tetra_grid_4.scn"
    if not generated_scene.exists():
        generated_scene.parent.mkdir(parents=True, exist_ok=True)
        write_scene(generated_scene, 4, 4, 4, 0.5, 0.5, 0.5, 1.0, 1000.0, 0.3, "x0")

    return {
        "generated_grid_4": {
            "asset": "generated_grid_4",
            "source": "inline_scn",
            "scene": generated_scene,
            "points": 125,
            "triangles": 192,
        },
        "imported_vtk": {
            "asset": "imported_soft_block_vtk",
            "source": "vtk_loader",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
        },
        "imported_vtk_metrics": {
            "asset": "imported_soft_block_vtk_metrics",
            "source": "vtk_loader_metrics",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_GRAVITY": "0 0 0",
                "SOFA_BRIDGE_WRITE_METRICS": "1",
                "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
                "SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT": "0",
                "SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT": "0",
            },
        },
        "imported_vtk_metrics_basic": {
            "asset": "imported_soft_block_vtk_metrics_basic",
            "source": "vtk_loader_metrics_basic",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_GRAVITY": "0 0 0",
                "SOFA_BRIDGE_WRITE_METRICS": "1",
                "SOFA_BRIDGE_METRICS_PROFILE": "basic",
                "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
                "SOFA_BRIDGE_EXPECTED_BBOX_MIN": "0 0 0",
                "SOFA_BRIDGE_EXPECTED_BBOX_MAX": "1 0.4 0.4",
            },
        },
        "imported_vtk_metrics_state": {
            "asset": "imported_soft_block_vtk_metrics_state",
            "source": "vtk_loader_metrics_state",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_GRAVITY": "0 0 0",
                "SOFA_BRIDGE_WRITE_METRICS": "1",
                "SOFA_BRIDGE_METRICS_PROFILE": "state",
                "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
                "SOFA_BRIDGE_EXPECTED_BBOX_MIN": "0 0 0",
                "SOFA_BRIDGE_EXPECTED_BBOX_MAX": "1 0.4 0.4",
                "SOFA_BRIDGE_EXPECTED_METRIC_STEP": "20",
                "SOFA_BRIDGE_EXPECTED_PIN_ACTIVE": "0",
                "SOFA_BRIDGE_EXPECTED_PIN_COUNT": "0",
            },
        },
        "imported_vtk_metrics_interval": {
            "asset": "imported_soft_block_vtk_metrics_interval",
            "source": "vtk_loader_metrics_interval",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_GRAVITY": "0 0 0",
                "SOFA_BRIDGE_WRITE_METRICS": "1",
                "SOFA_BRIDGE_METRICS_INTERVAL": "5",
                "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
                "SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT": "0",
                "SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT": "0",
            },
        },
        "imported_vtk_pin_metrics": {
            "asset": "imported_soft_block_vtk_pin_metrics",
            "source": "vtk_loader_pin_metrics",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_GRAVITY": "0 0 0",
                "SOFA_BRIDGE_WRITE_METRICS": "1",
                "SOFA_BRIDGE_PIN_POINTS": "1:0.25 0.1 0",
                "SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT": "45",
                "SOFA_BRIDGE_EXPECTED_PIN_ACTIVE": "1",
                "SOFA_BRIDGE_EXPECTED_PIN_COUNT": "1",
                "SOFA_BRIDGE_EXPECTED_PIN_INDICES": "1",
                "SOFA_BRIDGE_EXPECTED_MIN_MAX_DISPLACEMENT": "0.09",
                "SOFA_BRIDGE_EXPECTED_MIN_MEAN_DISPLACEMENT": "0.001",
            },
        },
        "imported_vtk_ur10e": {
            "asset": "imported_soft_block_vtk_ur10e",
            "source": "vtk_loader_ur10e_attachment",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_ROBOT_USD": "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd",
                "SOFA_BRIDGE_ROBOT_PRIM_PATH": "/World/UR10e",
                "SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH": "/World/UR10e/wrist_3_link",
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
            },
        },
        "imported_vtk_ur10e_release": {
            "asset": "imported_soft_block_vtk_ur10e_release",
            "source": "vtk_loader_ur10e_attachment_release",
            "scene": ROOT / "verify_sofa_imported_soft_block_vtk.scn",
            "points": 45,
            "triangles": 80,
            "env": {
                "SOFA_BRIDGE_ROBOT_USD": "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd",
                "SOFA_BRIDGE_ROBOT_PRIM_PATH": "/World/UR10e",
                "SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH": "/World/UR10e/wrist_3_link",
                "SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES": "1000",
                "SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME": "world",
                "SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER": "1 0.2 0.2",
                "SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS": "0.26",
                "SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS": "4",
                "SOFA_BRIDGE_PIN_ACTIVE_END_STEP": "30",
                "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS": (
                    "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;"
                    "wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
                ),
                "SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME": "8",
                "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER": (
                    "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;"
                    "wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
                ),
                "SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM": (
                    "24:1 0.2 0.2:0.05;"
                    "9:1 0.2 0:0.05;"
                    "19:1 0 0.2:0.05;"
                    "29:1 0.4 0.2:0.05"
                ),
            },
        },
        "imported_gmsh": {
            "asset": "imported_soft_block_gmsh",
            "source": "gmsh_loader",
            "scene": ROOT / "verify_sofa_imported_soft_block_gmsh.scn",
            "points": 45,
            "triangles": 80,
        },
    }


def print_header():
    metric_columns = []
    for key in METRIC_KEYS:
        metric_columns.extend((f"{key}_mean", f"{key}_std"))
    print(
        "asset,source,repeat,frames,points,triangles,perf_samples,"
        + ",".join(metric_columns)
    )


def print_summary_row(case: dict, results: list[dict], repeat: int, frames: int):
    values = []
    for key in METRIC_KEYS:
        samples = [result[key] for result in results]
        values.append(f"{statistics.mean(samples):.3f}")
        values.append(f"{statistics.pstdev(samples):.3f}")
    perf_samples = min(result["perf_samples"] for result in results)
    print(
        f"{case['asset']},{case['source']},{repeat},{frames},{case['points']},{case['triangles']},{perf_samples},"
        + ",".join(values)
    )


def run_case(case: dict, frames: int, perf_log_interval: int, timeout: float):
    env = clean_env(os.environ.copy())
    env["OMNI_KIT_ACCEPT_EULA"] = "YES"
    env["PROJECT_ISSAC_ROOT"] = str(ROOT)
    env["SOFA_BRIDGE_SCENE"] = str(case["scene"])
    env["SOFA_BRIDGE_EXPECTED_POINTS"] = str(case["points"])
    env["SOFA_BRIDGE_EXPECTED_TRIANGLES"] = str(case["triangles"])
    env["SOFA_BRIDGE_VERIFY_FRAMES"] = str(frames)
    env["SOFA_BRIDGE_PERF_LOG_INTERVAL"] = str(perf_log_interval)
    env["SOFA_BRIDGE_PRINT_PERF"] = "1"
    env.update(case.get("env", {}))

    start = time.perf_counter()
    completed = subprocess.run(
        [sys.executable, str(VERIFY_SCRIPT)],
        cwd=str(ROOT),
        env=env,
        text=True,
        encoding="utf-8",
        errors="replace",
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout,
        check=False,
    )
    elapsed_ms = (time.perf_counter() - start) * 1000.0
    if completed.returncode != 0:
        excerpt = "\n".join(completed.stdout.splitlines()[-40:])
        raise RuntimeError(f"Verifier failed for {case['asset']} with {completed.returncode}:\n{excerpt}")

    summaries = parse_perf_summaries(completed.stdout)
    if not summaries:
        raise RuntimeError(f"No perf summaries found for {case['asset']}")

    result = average_summaries(summaries)
    result["app_elapsed_ms"] = elapsed_ms
    result["perf_samples"] = len(summaries)
    return result


def clean_env(env: dict):
    for name in list(env):
        if any(name == prefix or name.startswith(prefix) for prefix in SOFA_ENV_PREFIXES_TO_CLEAR):
            env.pop(name, None)
    return env


def parse_perf_summaries(output: str):
    summaries = []
    for line in output.splitlines():
        match = PERF_PATTERN.search(line)
        if not match:
            continue
        summary = {}
        for item in match.group("body").split(","):
            if "=" not in item:
                continue
            key, value = item.strip().split("=", 1)
            try:
                summary[key] = float(value)
            except ValueError:
                continue
        if summary:
            summaries.append(summary)
    return summaries


def average_summaries(summaries: list[dict]):
    return {
        key: statistics.mean(summary.get(key, 0.0) for summary in summaries)
        for key in METRIC_KEYS
        if key != "app_elapsed_ms"
    }


if __name__ == "__main__":
    main()
