import json
import math
import os
import subprocess
import sys
from pathlib import Path


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
SERVER = ROOT / "tools" / "sofa_bridge_server.py"


def _resolve_scene(raw: str | None, default: Path) -> Path:
    scene = Path(raw) if raw else default
    return scene if scene.is_absolute() else (ROOT / scene)


def main():
    env = os.environ.copy()
    env["PROJECT_ISSAC_ROOT"] = str(ROOT)
    # Avoid inheriting SOFA_BRIDGE_SCENE from a parent Isaac preset shell.
    env.pop("SOFA_BRIDGE_SCENE", None)
    default_minimal = ROOT / "verify_sofa_minimal.scn"
    scene = _resolve_scene(os.environ.get("SOFA_BRIDGE_VERIFY_SERVER_SCENE"), default_minimal)
    verify_curve = os.environ.get("SOFA_BRIDGE_VERIFY_CURVE") == "1"
    verify_curve_tip_driver = os.environ.get("SOFA_BRIDGE_VERIFY_CURVE_TIP_DRIVER") == "1"
    proc = subprocess.Popen(
        [sys.executable, str(SERVER), "--root", str(ROOT)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
        env=env,
    )
    try:
        ready = read_json(proc)
        print(f"ready={ready}")

        print("load=", request(proc, {"cmd": "load_scene", "scene": str(scene)}))
        print("dt=", request(proc, {"cmd": "dt"}))
        if os.environ.get("SOFA_BRIDGE_TEST_DT"):
            print("set_dt=", request(proc, {"cmd": "set_dt", "dt": float(os.environ["SOFA_BRIDGE_TEST_DT"])}))
        print("gravity=", request(proc, {"cmd": "gravity"}))
        if os.environ.get("SOFA_BRIDGE_TEST_ZERO_GRAVITY") == "1":
            print("set_gravity=", request(proc, {"cmd": "set_gravity", "gravity": [0.0, 0.0, 0.0]}))
        print("size=", request(proc, {"cmd": "size"}))
        probe_index = 0 if verify_curve else 1
        print("before=", request(proc, {"cmd": "position", "index": probe_index}))
        if os.environ.get("SOFA_BRIDGE_TEST_PIN") == "1":
            print("set_position=", request(proc, {"cmd": "set_position", "index": 1, "position": [0.5, 0.25, 0.0]}))
        print("positions=", request(proc, {"cmd": "positions"}))
        if verify_curve:
            curve = request(proc, {"cmd": "curve_points"})
            print("curve_points=", curve)
            if not curve.get("ok") or len(curve.get("points", [])) < 2:
                raise RuntimeError(f"Expected Cosserat curve points, got {curve}")
            if verify_curve_tip_driver:
                verify_tip_driver(proc, curve["points"])
                print("shutdown=", request(proc, {"cmd": "shutdown"}))
                return
            print("step=", request(proc, {"cmd": "step", "steps": 10}))
            print("curve_points_after=", request(proc, {"cmd": "curve_points"}))
            print("shutdown=", request(proc, {"cmd": "shutdown"}))
            return
        print("surface_triangles=", request(proc, {"cmd": "surface_triangles"}))
        if os.environ.get("SOFA_BRIDGE_VERIFY_CONTACT") == "1":
            contact = request(
                proc,
                {
                    "cmd": "set_contact_proxy",
                    "position": [1.0, 0.2, 0.2],
                    "radius": 0.35,
                    "stiffness": 1000.0,
                },
            )
            print("set_contact_proxy=", contact)
            if not contact.get("ok"):
                raise RuntimeError(contact.get("error", contact))
            if not contact["feedback"]["active"] or contact["feedback"]["force_norm"] <= 0.0:
                raise RuntimeError(f"Expected active contact feedback, got {contact}")
            print("contact_feedback=", request(proc, {"cmd": "contact_feedback"}))
        print("step=", request(proc, {"cmd": "step", "steps": 10}))
        print("after=", request(proc, {"cmd": "position", "index": 1}))
        print("shutdown=", request(proc, {"cmd": "shutdown"}))
    finally:
        try:
            proc.terminate()
        except OSError:
            pass


def request(proc, payload):
    proc.stdin.write(json.dumps(payload) + "\n")
    proc.stdin.flush()
    return read_json(proc)


def verify_tip_driver(proc, before_points):
    target = [0.7, 0.35, 0.15]
    response = request(
        proc,
        {
            "cmd": "set_pose",
            "state": "tip_target_mo",
            "index": 0,
            "pose": [*target, 1.0, 0.0, 0.0, 0.0],
        },
    )
    print("set_tip_pose=", response)
    if not response.get("ok"):
        raise RuntimeError(f"Expected named tip pose write to succeed, got {response}")

    print("step=", request(proc, {"cmd": "step", "steps": 50}))
    after = request(proc, {"cmd": "curve_points"})
    print("curve_points_after_tip=", after)
    if not after.get("ok") or len(after.get("points", [])) != len(before_points):
        raise RuntimeError(f"Expected matching curve points after tip drive, got {after}")

    mid_index = len(after["points"]) // 2
    before_mid = before_points[mid_index]
    after_mid = after["points"][mid_index]
    after_last = after["points"][-1]
    mid_lateral_delta = abs(float(after_mid[1]) - float(before_mid[1]))
    last_lateral_delta = abs(float(after_last[1]) - float(before_points[-1][1]))
    tip_target_distance = math.dist([float(v) for v in after_last], target)
    print(
        "tip_driver_metrics=",
        {
            "mid_lateral_delta": mid_lateral_delta,
            "last_lateral_delta": last_lateral_delta,
            "tip_target_distance": tip_target_distance,
            "after_mid": after_mid,
            "after_last": after_last,
            "target": target,
        },
    )
    if mid_lateral_delta < 0.01 or last_lateral_delta < 0.05:
        raise RuntimeError("Expected tip driver to bend the Cosserat curve laterally.")
    expected_max_tip_distance = os.environ.get("SOFA_BRIDGE_EXPECTED_MAX_TIP_DRIVER_DISTANCE")
    if expected_max_tip_distance and tip_target_distance > float(expected_max_tip_distance):
        raise RuntimeError(
            f"Expected tip-target distance <= {expected_max_tip_distance}, got {tip_target_distance}"
        )


def read_json(proc):
    while True:
        line = proc.stdout.readline()
        if line == "":
            raise RuntimeError(f"server exited with code {proc.poll()}")
        line = line.strip()
        if not line:
            continue
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            print(f"server-log: {line}")


if __name__ == "__main__":
    main()
