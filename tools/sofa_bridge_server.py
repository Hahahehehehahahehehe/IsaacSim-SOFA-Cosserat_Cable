import argparse
import ctypes
import json
import mmap
import os
import sys
import time
from pathlib import Path

import numpy as np


def encode(path: Path) -> bytes:
    return str(path).encode("utf-8")


class SofaBridgeServer:
    def __init__(self, project_root: Path):
        self.project_root = project_root
        self.sofa_prefix = project_root / "sofa-master" / ".pixi" / "envs" / "minimal"
        self.backend_dll = project_root / "sofa_bridge_backend" / "build" / "sofa_bridge_backend.dll"
        self.handle = None
        self._positions_mmap = None
        self._positions_mmap_sequence = 0
        self._positions_mmap_name = self._make_positions_mmap_name()
        self._positions_mmap_capacity = 0
        self._cosserat_inverse_state = None

        os.add_dll_directory(str(self.sofa_prefix / "bin"))
        os.add_dll_directory(str(self.sofa_prefix / "Library" / "bin"))
        os.add_dll_directory(str(self.backend_dll.parent))

        self.lib = ctypes.CDLL(str(self.backend_dll))
        self._bind_api()
        self.handle = self.lib.sofa_bridge_create(encode(self.sofa_prefix))
        if not self.handle:
            raise RuntimeError("sofa_bridge_create returned null")

    def close(self):
        if self._positions_mmap:
            self._positions_mmap.close()
            self._positions_mmap = None
        if self.handle:
            self.lib.sofa_bridge_destroy(self.handle)
            self.handle = None

    def dispatch(self, request: dict) -> dict:
        cmd = request.get("cmd")
        if cmd == "load_scene":
            scene = request.get("scene") or str(self.project_root / "verify_sofa_minimal.scn")
            ok = self.lib.sofa_bridge_load_scene(self.handle, scene.encode("utf-8"))
            return self._ok_or_error(bool(ok))
        if cmd == "step":
            steps = int(request.get("steps", 1))
            ok = self.lib.sofa_bridge_step(self.handle, steps)
            return self._ok_or_error(bool(ok), time=self.time())
        if cmd == "time":
            return {"ok": True, "time": self.time()}
        if cmd == "set_dt":
            dt = float(request.get("dt", 0.01))
            ok = self.lib.sofa_bridge_set_dt(self.handle, dt)
            return self._ok_or_error(bool(ok), dt=self.dt())
        if cmd == "dt":
            return {"ok": True, "dt": self.dt()}
        if cmd == "set_gravity":
            gravity = request.get("gravity", [0.0, -9.81, 0.0])
            ok = self.lib.sofa_bridge_set_gravity(
                self.handle,
                float(gravity[0]),
                float(gravity[1]),
                float(gravity[2]),
            )
            return self._ok_or_error(bool(ok), gravity=self.gravity())
        if cmd == "gravity":
            return {"ok": True, "gravity": self.gravity()}
        if cmd == "size":
            return {"ok": True, "size": int(self.lib.sofa_bridge_get_mechanical_size(self.handle))}
        if cmd == "position":
            index = int(request.get("index", 0))
            return {"ok": True, "position": self.position(index)}
        if cmd == "set_position":
            index = int(request.get("index", 0))
            position = request.get("position", [0.0, 0.0, 0.0])
            ok = self.lib.sofa_bridge_set_mechanical_position(
                self.handle,
                index,
                float(position[0]),
                float(position[1]),
                float(position[2]),
            )
            return self._ok_or_error(bool(ok), position=self.position(index))
        if cmd == "set_pose":
            index = int(request.get("index", 0))
            pose = request.get("pose", [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
            state = request.get("state")
            if state:
                ok = self.lib.sofa_bridge_set_named_mechanical_pose(
                    self.handle,
                    str(state).encode("utf-8"),
                    index,
                    float(pose[0]),
                    float(pose[1]),
                    float(pose[2]),
                    float(pose[3]),
                    float(pose[4]),
                    float(pose[5]),
                    float(pose[6]),
                )
                return self._ok_or_error(bool(ok), state=state, index=index, position=list(pose[:3]))
            ok = self.lib.sofa_bridge_set_mechanical_pose(
                self.handle,
                index,
                float(pose[0]),
                float(pose[1]),
                float(pose[2]),
                float(pose[3]),
                float(pose[4]),
                float(pose[5]),
                float(pose[6]),
            )
            return self._ok_or_error(bool(ok), position=self.position(index))
        if cmd == "set_positions":
            pins = request.get("pins", [])
            ok = self.set_positions(pins)
            return self._ok_or_error(bool(ok), count=len(pins))
        if cmd == "positions":
            return {"ok": True, "positions": self.positions()}
        if cmd == "positions_mmap":
            return {"ok": True, **self.positions_mmap()}
        if cmd == "curve_points":
            return {"ok": True, "points": self.curve_points()}
        if cmd == "solve_cosserat_tip":
            return self.solve_cosserat_tip(request)
        if cmd == "surface_triangles":
            return {"ok": True, "triangles": self.surface_triangles()}
        if cmd == "set_contact_proxy":
            return self.set_contact_proxy(request)
        if cmd == "set_contact_proxies":
            return self.set_contact_proxies(request)
        if cmd == "set_contact_proxy_poses":
            return self.set_contact_proxy_poses(request)
        if cmd == "contact_proxy":
            return {"ok": True, "proxy": self.contact_proxy()}
        if cmd == "contact_feedback":
            return {"ok": True, "feedback": self.contact_feedback()}
        if cmd == "shutdown":
            return {"ok": True, "shutdown": True}
        return {"ok": False, "error": f"Unknown command: {cmd}"}

    def time(self) -> float:
        return float(self.lib.sofa_bridge_get_time(self.handle))

    def dt(self) -> float:
        return float(self.lib.sofa_bridge_get_dt(self.handle))

    def gravity(self):
        x = ctypes.c_double()
        y = ctypes.c_double()
        z = ctypes.c_double()
        ok = self.lib.sofa_bridge_get_gravity(self.handle, x, y, z)
        if not ok:
            raise RuntimeError(self.last_error())
        return [x.value, y.value, z.value]

    def position(self, index: int):
        x = ctypes.c_double()
        y = ctypes.c_double()
        z = ctypes.c_double()
        ok = self.lib.sofa_bridge_get_mechanical_position(self.handle, index, x, y, z)
        if not ok:
            raise RuntimeError(self.last_error())
        return [x.value, y.value, z.value]

    def set_positions(self, pins):
        count = len(pins)
        indices = (ctypes.c_int * count)()
        values = (ctypes.c_double * (count * 3))()
        for item, pin in enumerate(pins):
            indices[item] = int(pin["index"])
            position = pin["position"]
            offset = item * 3
            values[offset] = float(position[0])
            values[offset + 1] = float(position[1])
            values[offset + 2] = float(position[2])
        return self.lib.sofa_bridge_set_mechanical_positions(self.handle, indices, values, count)

    def positions(self):
        size = int(self.lib.sofa_bridge_get_mechanical_size(self.handle))
        if size <= 0:
            return []
        values = (ctypes.c_double * (size * 3))()
        written = self.lib.sofa_bridge_get_mechanical_positions(self.handle, values, size * 3)
        if written <= 0:
            raise RuntimeError(self.last_error())
        flat = list(values[:written])
        return [flat[index : index + 3] for index in range(0, written, 3)]

    def positions_mmap(self):
        size = int(self.lib.sofa_bridge_get_mechanical_size(self.handle))
        if size <= 0:
            return {"mmap_name": self._positions_mmap_name, "point_count": 0, "byte_size": 0}

        value_count = size * 3
        byte_size = value_count * ctypes.sizeof(ctypes.c_double)
        values = (ctypes.c_double * value_count)()
        written = self.lib.sofa_bridge_get_mechanical_positions(self.handle, values, value_count)
        if written <= 0:
            raise RuntimeError(self.last_error())

        byte_size = written * ctypes.sizeof(ctypes.c_double)
        self._ensure_positions_mmap(byte_size)
        self._positions_mmap.seek(0)
        self._positions_mmap.write(ctypes.string_at(values, byte_size))
        self._positions_mmap.flush()
        return {
            "mmap_name": self._positions_mmap_name,
            "point_count": written // 3,
            "byte_size": byte_size,
        }

    def curve_points(self):
        size = int(self.lib.sofa_bridge_get_curve_point_count(self.handle))
        if size <= 0:
            return []
        values = (ctypes.c_double * (size * 3))()
        written = self.lib.sofa_bridge_get_curve_points(self.handle, values, size * 3)
        if written <= 0:
            raise RuntimeError(self.last_error())
        flat = list(values[:written])
        return [flat[index : index + 3] for index in range(0, written, 3)]

    def solve_cosserat_tip(self, request: dict):
        target = np.asarray(request.get("target", request.get("position", [0.0, 0.0, 0.0])), dtype=np.float64)
        if target.shape != (3,):
            return {"ok": False, "error": "solve_cosserat_tip target must be a 3-vector."}

        state_name = str(request.get("state", "cosserat_state"))
        state_count = int(request.get("state_count", 4))
        axes = [int(axis) for axis in request.get("axes", [0, 1, 2])]
        max_iterations = int(request.get("max_iterations", 30))
        tolerance = float(request.get("tolerance", 0.005))
        eps = float(request.get("finite_difference_eps", 1.0e-3))
        damping = float(request.get("damping", 1.0e-4))
        max_update_norm = float(request.get("max_update_norm", 0.5))

        if state_count <= 0:
            return {"ok": False, "error": "state_count must be positive."}
        if any(axis < 0 or axis > 2 for axis in axes):
            return {"ok": False, "error": "axes must contain Vec3 component indices in [0, 2]."}

        if self._cosserat_inverse_state is None or self._cosserat_inverse_state.shape != (state_count, 3):
            initial = np.asarray(request.get("initial_state", [[0.0, 0.2, 0.0]] * state_count), dtype=np.float64)
            if initial.shape != (state_count, 3):
                return {"ok": False, "error": "initial_state must be state_count x 3."}
            self._cosserat_inverse_state = initial.copy()

        state = self._cosserat_inverse_state.copy()
        variables = [(section, axis) for section in range(state_count) for axis in axes]

        def evaluate(candidate):
            self._write_named_vec3_state(state_name, candidate)
            if not self.lib.sofa_bridge_step(self.handle, 1):
                raise RuntimeError(self.last_error())
            points = self.curve_points()
            if not points:
                raise RuntimeError("Cosserat curve has no points.")
            return np.asarray(points[-1], dtype=np.float64)

        try:
            tip = evaluate(state)
            iterations = 0
            for iteration in range(max_iterations):
                residual = target - tip
                distance = float(np.linalg.norm(residual))
                iterations = iteration
                if distance <= tolerance:
                    break

                jacobian = np.zeros((3, len(variables)), dtype=np.float64)
                for column, (section, axis) in enumerate(variables):
                    trial = state.copy()
                    trial[section, axis] += eps
                    trial_tip = evaluate(trial)
                    jacobian[:, column] = (trial_tip - tip) / eps

                lhs = jacobian @ jacobian.T + damping * np.eye(3)
                step = jacobian.T @ np.linalg.solve(lhs, residual)
                step_norm = float(np.linalg.norm(step))
                if step_norm > max_update_norm:
                    step *= max_update_norm / step_norm

                for value, (section, axis) in zip(step, variables):
                    state[section, axis] += value
                tip = evaluate(state)
                iterations = iteration + 1

            final_tip = evaluate(state)
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

        self._cosserat_inverse_state = state.copy()
        distance = float(np.linalg.norm(target - final_tip))
        return {
            "ok": True,
            "target": target.tolist(),
            "tip": final_tip.tolist(),
            "distance": distance,
            "iterations": iterations,
            "state": state.tolist(),
        }

    def _write_named_vec3_state(self, state_name: str, values):
        for index, vec in enumerate(values):
            ok = self.lib.sofa_bridge_set_named_mechanical_pose(
                self.handle,
                state_name.encode("utf-8"),
                int(index),
                float(vec[0]),
                float(vec[1]),
                float(vec[2]),
                1.0,
                0.0,
                0.0,
                0.0,
            )
            if not ok:
                raise RuntimeError(self.last_error())

    def surface_triangles(self):
        count = int(self.lib.sofa_bridge_get_surface_triangle_count(self.handle))
        if count <= 0:
            return []
        indices = (ctypes.c_int * (count * 3))()
        written = self.lib.sofa_bridge_get_surface_triangles(self.handle, indices, count * 3)
        if written <= 0:
            raise RuntimeError(self.last_error())
        values = list(indices[:written])
        return [values[index : index + 3] for index in range(0, written, 3)]

    def set_contact_proxy(self, request: dict):
        position = request.get("position", [0.0, 0.0, 0.0])
        radius = float(request.get("radius", 0.1))
        stiffness = float(request.get("stiffness", 1000.0))
        ok = self.lib.sofa_bridge_set_contact_proxy(
            self.handle,
            float(position[0]),
            float(position[1]),
            float(position[2]),
            radius,
            stiffness,
        )
        return self._ok_or_error(bool(ok), proxy=self.contact_proxy(), feedback=self.contact_feedback())

    def set_contact_proxies(self, request: dict):
        positions = request.get("positions", [])
        radius = float(request.get("radius", 0.1))
        stiffness = float(request.get("stiffness", 1000.0))
        count = len(positions)
        values = (ctypes.c_double * (count * 3))()
        for item, position in enumerate(positions):
            offset = item * 3
            values[offset] = float(position[0])
            values[offset + 1] = float(position[1])
            values[offset + 2] = float(position[2])
        ok = self.lib.sofa_bridge_set_contact_proxies(
            self.handle,
            values,
            count,
            radius,
            stiffness,
        )
        return self._ok_or_error(bool(ok), proxy=self.contact_proxy(), feedback=self.contact_feedback())

    def set_contact_proxy_poses(self, request: dict):
        poses = request.get("poses", [])
        if len(poses) != 2:
            return {"ok": False, "error": "set_contact_proxy_poses requires exactly two 7-tuples (x,y,z,qw,qx,qy,qz)."}
        probe_radius = float(request.get("probe_radius", request.get("radius", 0.1)))
        stiffness = float(request.get("stiffness", 1000.0))
        values = (ctypes.c_double * 14)()
        for i, pose in enumerate(poses):
            if len(pose) != 7:
                return {"ok": False, "error": "Each pose must be [x,y,z,qw,qx,qy,qz]."}
            base = i * 7
            for j in range(7):
                values[base + j] = float(pose[j])
        ok = self.lib.sofa_bridge_set_contact_proxy_poses(
            self.handle,
            values,
            2,
            probe_radius,
            stiffness,
        )
        return self._ok_or_error(bool(ok), proxy=self.contact_proxy(), feedback=self.contact_feedback())

    def contact_proxy(self):
        x = ctypes.c_double()
        y = ctypes.c_double()
        z = ctypes.c_double()
        radius = ctypes.c_double()
        stiffness = ctypes.c_double()
        ok = self.lib.sofa_bridge_get_contact_proxy(self.handle, x, y, z, radius, stiffness)
        if not ok:
            raise RuntimeError(self.last_error())
        return {
            "position": [x.value, y.value, z.value],
            "radius": radius.value,
            "stiffness": stiffness.value,
        }

    def contact_feedback(self):
        active = ctypes.c_int()
        count = ctypes.c_int()
        force_norm = ctypes.c_double()
        max_penetration = ctypes.c_double()
        closest_x = ctypes.c_double()
        closest_y = ctypes.c_double()
        closest_z = ctypes.c_double()
        ok = self.lib.sofa_bridge_get_contact_feedback(
            self.handle,
            active,
            count,
            force_norm,
            max_penetration,
            closest_x,
            closest_y,
            closest_z,
        )
        if not ok:
            raise RuntimeError(self.last_error())
        return {
            "active": bool(active.value),
            "count": int(count.value),
            "force_norm": force_norm.value,
            "max_penetration": max_penetration.value,
            "closest_point": [closest_x.value, closest_y.value, closest_z.value],
        }

    def last_error(self) -> str:
        raw = self.lib.sofa_bridge_get_last_error(self.handle)
        return raw.decode("utf-8", errors="replace") if raw else ""

    def _ok_or_error(self, ok: bool, **extra) -> dict:
        if ok:
            response = {"ok": True}
            response.update(extra)
            return response
        return {"ok": False, "error": self.last_error()}

    def _ensure_positions_mmap(self, byte_size: int):
        if self._positions_mmap and self._positions_mmap_capacity >= byte_size:
            return
        if self._positions_mmap:
            self._positions_mmap.close()
            self._positions_mmap_sequence += 1
            self._positions_mmap_name = self._make_positions_mmap_name()
        self._positions_mmap = mmap.mmap(-1, byte_size, tagname=self._positions_mmap_name)
        self._positions_mmap_capacity = byte_size

    def _make_positions_mmap_name(self) -> str:
        return f"Local\\SofaBridgePositions_{os.getpid()}_{self._positions_mmap_sequence}"

    def _bind_api(self):
        self.lib.sofa_bridge_create.argtypes = [ctypes.c_char_p]
        self.lib.sofa_bridge_create.restype = ctypes.c_void_p
        self.lib.sofa_bridge_destroy.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_load_scene.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self.lib.sofa_bridge_load_scene.restype = ctypes.c_int
        self.lib.sofa_bridge_step.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.sofa_bridge_step.restype = ctypes.c_int
        self.lib.sofa_bridge_get_time.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_get_time.restype = ctypes.c_double
        self.lib.sofa_bridge_set_dt.argtypes = [ctypes.c_void_p, ctypes.c_double]
        self.lib.sofa_bridge_set_dt.restype = ctypes.c_int
        self.lib.sofa_bridge_get_dt.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_get_dt.restype = ctypes.c_double
        self.lib.sofa_bridge_set_gravity.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_gravity.restype = ctypes.c_int
        self.lib.sofa_bridge_get_gravity.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
        ]
        self.lib.sofa_bridge_get_gravity.restype = ctypes.c_int
        self.lib.sofa_bridge_get_mechanical_size.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_get_mechanical_size.restype = ctypes.c_int
        self.lib.sofa_bridge_get_mechanical_position.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
        ]
        self.lib.sofa_bridge_get_mechanical_position.restype = ctypes.c_int
        self.lib.sofa_bridge_set_mechanical_position.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_mechanical_position.restype = ctypes.c_int
        self.lib.sofa_bridge_set_mechanical_pose.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_mechanical_pose.restype = ctypes.c_int
        self.lib.sofa_bridge_set_named_mechanical_pose.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_named_mechanical_pose.restype = ctypes.c_int
        self.lib.sofa_bridge_set_mechanical_positions.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int,
        ]
        self.lib.sofa_bridge_set_mechanical_positions.restype = ctypes.c_int
        self.lib.sofa_bridge_get_mechanical_positions.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int,
        ]
        self.lib.sofa_bridge_get_mechanical_positions.restype = ctypes.c_int
        self.lib.sofa_bridge_get_curve_point_count.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_get_curve_point_count.restype = ctypes.c_int
        self.lib.sofa_bridge_get_curve_points.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int,
        ]
        self.lib.sofa_bridge_get_curve_points.restype = ctypes.c_int
        self.lib.sofa_bridge_get_surface_triangle_count.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_get_surface_triangle_count.restype = ctypes.c_int
        self.lib.sofa_bridge_get_surface_triangles.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_int),
            ctypes.c_int,
        ]
        self.lib.sofa_bridge_get_surface_triangles.restype = ctypes.c_int
        self.lib.sofa_bridge_set_contact_proxy.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_contact_proxy.restype = ctypes.c_int
        self.lib.sofa_bridge_set_contact_proxies.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_contact_proxies.restype = ctypes.c_int
        self.lib.sofa_bridge_set_contact_proxy_poses.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
        ]
        self.lib.sofa_bridge_set_contact_proxy_poses.restype = ctypes.c_int
        self.lib.sofa_bridge_get_contact_proxy.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
        ]
        self.lib.sofa_bridge_get_contact_proxy.restype = ctypes.c_int
        self.lib.sofa_bridge_get_contact_feedback.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
        ]
        self.lib.sofa_bridge_get_contact_feedback.restype = ctypes.c_int
        self.lib.sofa_bridge_get_last_error.argtypes = [ctypes.c_void_p]
        self.lib.sofa_bridge_get_last_error.restype = ctypes.c_char_p


def main():
    parser = argparse.ArgumentParser()
    _root_fallback = Path(__file__).resolve().parent.parent
    parser.add_argument(
        "--root",
        default=os.environ.get("PROJECT_ISSAC_ROOT", str(_root_fallback)),
    )
    args = parser.parse_args()

    server = SofaBridgeServer(Path(args.root))
    print(json.dumps({"ok": True, "event": "ready"}), flush=True)
    try:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            start = time.perf_counter()
            try:
                response = server.dispatch(json.loads(line))
            except Exception as exc:
                response = {"ok": False, "error": str(exc)}
            response["server_elapsed_ms"] = (time.perf_counter() - start) * 1000.0
            print(json.dumps(response), flush=True)
            if response.get("shutdown"):
                break
    finally:
        server.close()


if __name__ == "__main__":
    main()
