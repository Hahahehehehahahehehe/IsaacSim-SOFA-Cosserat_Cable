import json
import os
import subprocess
import sys
from pathlib import Path


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
SERVER = ROOT / "tools" / "sofa_bridge_server.py"
SCENE = Path(os.environ.get("SOFA_BRIDGE_SCENE", ROOT / "verify_sofa_minimal.scn"))
if not SCENE.is_absolute():
    SCENE = ROOT / SCENE


def main():
    env = os.environ.copy()
    env["PROJECT_ISSAC_ROOT"] = str(ROOT)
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

        print("load=", request(proc, {"cmd": "load_scene", "scene": str(SCENE)}))
        print("dt=", request(proc, {"cmd": "dt"}))
        if os.environ.get("SOFA_BRIDGE_TEST_DT"):
            print("set_dt=", request(proc, {"cmd": "set_dt", "dt": float(os.environ["SOFA_BRIDGE_TEST_DT"])}))
        print("gravity=", request(proc, {"cmd": "gravity"}))
        if os.environ.get("SOFA_BRIDGE_TEST_ZERO_GRAVITY") == "1":
            print("set_gravity=", request(proc, {"cmd": "set_gravity", "gravity": [0.0, 0.0, 0.0]}))
        print("size=", request(proc, {"cmd": "size"}))
        print("before=", request(proc, {"cmd": "position", "index": 1}))
        if os.environ.get("SOFA_BRIDGE_TEST_PIN") == "1":
            print("set_position=", request(proc, {"cmd": "set_position", "index": 1, "position": [0.5, 0.25, 0.0]}))
        print("positions=", request(proc, {"cmd": "positions"}))
        print("surface_triangles=", request(proc, {"cmd": "surface_triangles"}))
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
