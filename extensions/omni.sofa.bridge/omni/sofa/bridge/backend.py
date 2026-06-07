import json
import mmap
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np


class SofaProcessBackend:
    def __init__(self, project_root: Path, scene_path: Path | None = None):
        self.project_root = project_root
        self.server_script = project_root / "tools" / "sofa_bridge_server.py"
        self.scene_path = scene_path or project_root / "verify_sofa_minimal.scn"
        self._proc = None
        self._positions_transport = os.environ.get("SOFA_BRIDGE_POSITIONS_TRANSPORT", "mmap").lower()
        self._positions_mmap = None
        self._positions_mmap_name = None
        self._positions_mmap_size = 0
        self.last_ipc_elapsed_ms = 0.0
        self.last_server_elapsed_ms = 0.0

    def create(self):
        if self._proc:
            return
        env = os.environ.copy()
        env["PROJECT_ISSAC_ROOT"] = str(self.project_root)
        self._proc = subprocess.Popen(
            [sys.executable, str(self.server_script), "--root", str(self.project_root)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            env=env,
        )
        ready = self._read_response()
        if not ready.get("ok"):
            raise RuntimeError(ready.get("error", "SOFA bridge server failed to start"))

    def destroy(self):
        if not self._proc:
            return
        try:
            self._request({"cmd": "shutdown"})
        except Exception:
            pass
        try:
            self._proc.terminate()
        except OSError:
            pass
        self._proc = None
        self._close_positions_mmap()

    def load_scene(self):
        self.create()
        self._request({"cmd": "load_scene", "scene": str(self.scene_path)})

    def step(self, steps: int = 1):
        self._request({"cmd": "step", "steps": steps})

    def time(self) -> float:
        return float(self._request({"cmd": "time"}).get("time", 0.0))

    def set_dt(self, dt: float) -> float:
        return float(self._request({"cmd": "set_dt", "dt": float(dt)})["dt"])

    def dt(self) -> float:
        return float(self._request({"cmd": "dt"})["dt"])

    def set_gravity(self, gravity):
        return tuple(self._request({"cmd": "set_gravity", "gravity": list(gravity)})["gravity"])

    def gravity(self):
        return tuple(self._request({"cmd": "gravity"})["gravity"])

    def mechanical_size(self) -> int:
        return int(self._request({"cmd": "size"}).get("size", 0))

    def mechanical_position(self, index: int):
        return tuple(self._request({"cmd": "position", "index": index})["position"])

    def set_mechanical_position(self, index: int, position):
        return tuple(self._request({"cmd": "set_position", "index": index, "position": list(position)})["position"])

    def set_mechanical_pose(self, index: int, pose):
        return tuple(self._request({"cmd": "set_pose", "index": index, "pose": list(pose)})["position"])

    def set_named_mechanical_pose(self, state: str, index: int, pose):
        return self._request({"cmd": "set_pose", "state": state, "index": index, "pose": list(pose)})

    def solve_cosserat_tip(self, target, **options):
        payload = {"cmd": "solve_cosserat_tip", "target": list(target)}
        payload.update(options)
        return self._request(payload)

    def set_mechanical_positions(self, pins):
        payload = [
            {"index": int(index), "position": list(position)}
            for index, position in pins
        ]
        return int(self._request({"cmd": "set_positions", "pins": payload})["count"])

    def mechanical_positions(self):
        if self._positions_transport == "mmap":
            return self._mechanical_positions_mmap()
        return [tuple(position) for position in self._request({"cmd": "positions"})["positions"]]

    def mechanical_positions_array(self):
        if self._positions_transport == "mmap":
            return self._mechanical_positions_mmap_array()
        return np.asarray(self.mechanical_positions(), dtype=np.float32)

    def curve_points(self):
        return [tuple(point) for point in self._request({"cmd": "curve_points"})["points"]]

    def curve_points_array(self):
        return np.asarray(self.curve_points(), dtype=np.float32)

    def surface_triangles(self):
        return [tuple(triangle) for triangle in self._request({"cmd": "surface_triangles"})["triangles"]]

    def set_contact_proxy(self, position, radius: float, stiffness: float):
        response = self._request(
            {
                "cmd": "set_contact_proxy",
                "position": list(position),
                "radius": float(radius),
                "stiffness": float(stiffness),
            }
        )
        return response["proxy"], response["feedback"]

    def set_contact_proxies(self, positions, radius: float, stiffness: float):
        response = self._request(
            {
                "cmd": "set_contact_proxies",
                "positions": [list(position) for position in positions],
                "radius": float(radius),
                "stiffness": float(stiffness),
            }
        )
        return response["proxy"], response["feedback"]

    def set_contact_proxy_poses(self, poses, probe_radius: float, stiffness: float):
        """poses: two entries, each [x,y,z,qw,qx,qy,qz] in world frame (USD/PhysX convention)."""
        response = self._request(
            {
                "cmd": "set_contact_proxy_poses",
                "poses": [list(p) for p in poses],
                "probe_radius": float(probe_radius),
                "stiffness": float(stiffness),
            }
        )
        return response["proxy"], response["feedback"]

    def contact_proxy(self):
        return self._request({"cmd": "contact_proxy"})["proxy"]

    def contact_feedback(self):
        return self._request({"cmd": "contact_feedback"})["feedback"]

    def last_error(self) -> str:
        return "SOFA bridge server error"

    def _mechanical_positions_mmap(self):
        return [tuple(position) for position in self._mechanical_positions_mmap_array()]

    def _mechanical_positions_mmap_array(self):
        response = self._request({"cmd": "positions_mmap"})
        point_count = int(response.get("point_count", 0))
        byte_size = int(response.get("byte_size", 0))
        if point_count <= 0 or byte_size <= 0:
            return np.empty((0, 3), dtype=np.float32)

        mmap_name = response["mmap_name"]
        self._ensure_positions_mmap(mmap_name, byte_size)
        self._positions_mmap.seek(0)
        data = self._positions_mmap.read(byte_size)
        return np.frombuffer(data, dtype=np.float64, count=point_count * 3).reshape(point_count, 3).astype(np.float32)

    def _ensure_positions_mmap(self, mmap_name: str, byte_size: int):
        if (
            self._positions_mmap
            and self._positions_mmap_name == mmap_name
            and self._positions_mmap_size >= byte_size
        ):
            return
        self._close_positions_mmap()
        self._positions_mmap = mmap.mmap(-1, byte_size, tagname=mmap_name, access=mmap.ACCESS_READ)
        self._positions_mmap_name = mmap_name
        self._positions_mmap_size = byte_size

    def _close_positions_mmap(self):
        if self._positions_mmap:
            self._positions_mmap.close()
            self._positions_mmap = None
        self._positions_mmap_name = None
        self._positions_mmap_size = 0

    def _request(self, payload: dict) -> dict:
        if not self._proc or not self._proc.stdin:
            raise RuntimeError("SOFA bridge server is not running")
        start = time.perf_counter()
        self._proc.stdin.write(json.dumps(payload) + "\n")
        self._proc.stdin.flush()
        response = self._read_response()
        self.last_ipc_elapsed_ms = (time.perf_counter() - start) * 1000.0
        self.last_server_elapsed_ms = float(response.get("server_elapsed_ms", 0.0))
        if not response.get("ok"):
            raise RuntimeError(response.get("error", "SOFA bridge server request failed"))
        return response

    def _read_response(self) -> dict:
        if not self._proc or not self._proc.stdout:
            raise RuntimeError("SOFA bridge server is not running")
        while True:
            line = self._proc.stdout.readline()
            if line == "":
                raise RuntimeError(f"SOFA bridge server exited with code {self._proc.poll()}")
            line = line.strip()
            if not line:
                continue
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                # Native SOFA logs share stdout; ignore non-protocol lines.
                continue
