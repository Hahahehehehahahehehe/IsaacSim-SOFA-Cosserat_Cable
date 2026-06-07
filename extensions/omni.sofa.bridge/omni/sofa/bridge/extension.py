import os
import time
from pathlib import Path

import carb
import omni.ext
import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

from .backend import SofaProcessBackend
from .physx_contact import (
    acquire_contact_sensor_interface,
    aggregate_sensor_readings,
    ensure_contact_sensors_under_parents,
    parse_parent_path_list,
)


def _resolve_project_root() -> Path:
    env = os.environ.get("PROJECT_ISSAC_ROOT", "").strip()
    if env:
        return Path(env).expanduser().resolve()
    here = Path(__file__).resolve()
    for candidate in here.parents:
        if (candidate / "tools" / "sofa_bridge_server.py").is_file():
            return candidate
    return Path.cwd()


class SofaBridgeExtension(omni.ext.IExt):
    """Minimal Isaac Sim extension shell for a future native SOFA backend."""

    def on_startup(self, ext_id: str):
        self._ext_id = ext_id
        self._physx = omni.physx.get_physx_interface()
        self._usd_context = omni.usd.get_context()
        self._timeline = omni.timeline.get_timeline_interface()
        self._timeline_sub = self._timeline.get_timeline_event_stream().create_subscription_to_pop(
            self._on_timeline_event
        )
        self._physics_sub = None
        self._step_count = 0

        self._project_root = _resolve_project_root()
        self._sofa_prefix = self._project_root / "sofa-master" / ".pixi" / "envs" / "minimal"
        self._scene_path = self._resolve_project_path(
            os.environ.get("SOFA_BRIDGE_SCENE"),
            self._project_root / "verify_sofa_minimal.scn",
        )
        self._gravity = self._parse_vec3_env("SOFA_BRIDGE_GRAVITY")
        self._pin_index = self._parse_int_env("SOFA_BRIDGE_PIN_INDEX")
        self._pin_position = self._parse_vec3_env("SOFA_BRIDGE_PIN_POSITION")
        self._pin_points = self._parse_pin_points_env()
        self._pin_driver_path = self._parse_sdf_path_env("SOFA_BRIDGE_PIN_DRIVER_PATH")
        self._pin_driver_midpoint_paths = self._parse_sdf_path_list_env("SOFA_BRIDGE_PIN_DRIVER_MIDPOINT_PATHS")
        self._pin_driver_pose = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_POSE", "0").lower() in ("1", "true", "yes", "on")
        self._pin_driver_target_state = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_TARGET_STATE", "").strip()
        self._pin_driver_bvp = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_BVP", "0").lower() in ("1", "true", "yes", "on")
        self._pin_driver_bvp_state_count = max(1, int(os.environ.get("SOFA_BRIDGE_PIN_DRIVER_BVP_STATE_COUNT", "4")))
        self._pin_driver_bvp_tolerance = float(os.environ.get("SOFA_BRIDGE_PIN_DRIVER_BVP_TOLERANCE", "0.005"))
        self._pin_driver_bvp_iterations = max(1, int(os.environ.get("SOFA_BRIDGE_PIN_DRIVER_BVP_ITERATIONS", "30")))
        self._pin_driver_bvp_damping = float(os.environ.get("SOFA_BRIDGE_PIN_DRIVER_BVP_DAMPING", "1e-4"))
        self._pin_driver_bvp_axes = [
            int(part)
            for part in os.environ.get("SOFA_BRIDGE_PIN_DRIVER_BVP_AXES", "0 1 2").replace(",", " ").split()
        ]
        self._pin_driver_offsets = self._parse_index_vec3_env("SOFA_BRIDGE_PIN_DRIVER_OFFSETS")
        self._pin_driver_local_offsets = self._parse_index_vec3_env("SOFA_BRIDGE_PIN_DRIVER_LOCAL_OFFSETS")
        self._pin_driver_region_radius = self._parse_float_env("SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS")
        self._pin_driver_region_center = self._parse_vec3_env("SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER") or (0.0, 0.0, 0.0)
        self._pin_driver_region_frame = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME", "local").lower()
        if self._pin_driver_region_frame not in ("local", "world"):
            raise ValueError("SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME must be 'local' or 'world'")
        self._pin_driver_region_max_points = max(0, int(os.environ.get("SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS", "0")))
        self._pin_active_start_step = max(1, int(os.environ.get("SOFA_BRIDGE_PIN_ACTIVE_START_STEP", "1")))
        self._pin_active_end_step = self._parse_int_env("SOFA_BRIDGE_PIN_ACTIVE_END_STEP")
        if self._pin_active_end_step is not None and self._pin_active_end_step < self._pin_active_start_step:
            raise ValueError("SOFA_BRIDGE_PIN_ACTIVE_END_STEP must be >= SOFA_BRIDGE_PIN_ACTIVE_START_STEP")
        self._host_path = self._project_root / "minimal_sofa_host" / "build" / "minimal_sofa_host.exe"
        self._backend_path = self._project_root / "sofa_bridge_backend" / "build" / "sofa_bridge_backend.dll"
        self._backend = None
        self._scene_loaded = False
        self._output_mode = os.environ.get("SOFA_BRIDGE_OUTPUT_MODE", "mesh").lower()
        if self._output_mode not in ("mesh", "curve"):
            raise ValueError("SOFA_BRIDGE_OUTPUT_MODE must be 'mesh' or 'curve'")
        self._mesh_path = Sdf.Path(os.environ.get("SOFA_BRIDGE_MESH_PATH", "/SOFA/BridgeMesh"))
        self._curve_path = Sdf.Path(os.environ.get("SOFA_BRIDGE_CURVE_PATH", "/SOFA/CableCurve"))
        self._curve_width = float(os.environ.get("SOFA_BRIDGE_CURVE_WIDTH", "0.025"))
        self._mesh = None
        self._curve = None
        self._pin_target_debug = None
        self._pin_target_debug_path = Sdf.Path(os.environ.get("SOFA_BRIDGE_PIN_TARGET_DEBUG_PATH", "/SOFA/PinTarget"))
        self._pin_target_visualize = os.environ.get("SOFA_BRIDGE_PIN_TARGET_VISUALIZE", "0").lower() in (
            "1",
            "true",
            "yes",
            "on",
        )
        self._points_attr = None
        self._curve_vertex_counts_attr = None
        self._widths_attr = None
        self._metric_attrs = {}
        self._rest_positions = None
        self._perf_log_interval = max(1, int(os.environ.get("SOFA_BRIDGE_PERF_LOG_INTERVAL", "20")))
        self._print_perf = os.environ.get("SOFA_BRIDGE_PRINT_PERF", "0").lower() in ("1", "true", "yes", "on")
        self._write_metrics = os.environ.get("SOFA_BRIDGE_WRITE_METRICS", "0").lower() in ("1", "true", "yes", "on")
        self._metrics_interval = max(1, int(os.environ.get("SOFA_BRIDGE_METRICS_INTERVAL", "1")))
        self._metrics_profile = os.environ.get("SOFA_BRIDGE_METRICS_PROFILE", "full").lower()
        if self._metrics_profile not in ("basic", "state", "full"):
            raise ValueError("SOFA_BRIDGE_METRICS_PROFILE must be 'basic', 'state', or 'full'")
        self._sofa_substeps = max(1, int(os.environ.get("SOFA_BRIDGE_SUBSTEPS", "1")))
        self._sync_dt = os.environ.get("SOFA_BRIDGE_SYNC_DT", "0").lower() in ("1", "true", "yes", "on")
        self._contact_enabled = os.environ.get("SOFA_BRIDGE_CONTACT_ENABLE", "0").lower() in ("1", "true", "yes", "on")
        self._contact_proxy_radius = float(os.environ.get("SOFA_BRIDGE_CONTACT_PROXY_RADIUS", "0.22"))
        self._contact_proxy_visual_radius = float(
            os.environ.get("SOFA_BRIDGE_CONTACT_PROXY_VISUAL_RADIUS", str(self._contact_proxy_radius))
        )
        self._contact_proxy_stiffness = float(os.environ.get("SOFA_BRIDGE_CONTACT_PROXY_STIFFNESS", "1000"))
        self._contact_proxy_position = self._parse_vec3_env("SOFA_BRIDGE_CONTACT_PROXY_POSITION") or (1.0, 0.2, 0.2)
        self._contact_proxy_driver_path = self._parse_sdf_path_env("SOFA_BRIDGE_CONTACT_PROXY_DRIVER_PATH")
        self._contact_proxy_driver_local_offset = self._parse_vec3_env("SOFA_BRIDGE_CONTACT_PROXY_DRIVER_LOCAL_OFFSET")
        self._contact_proxy_driver_local_offsets = self._parse_vec3_list_env("SOFA_BRIDGE_CONTACT_PROXY_DRIVER_LOCAL_OFFSETS")
        self._contact_proxy_chain = self._parse_contact_proxy_chain_env()
        raw_mesh = os.environ.get("SOFA_BRIDGE_CONTACT_PROXY_GRIPPER_MESH")
        if raw_mesh is None or raw_mesh.strip() == "":
            self._contact_proxy_gripper_mesh = len(self._contact_proxy_chain) == 2
        else:
            self._contact_proxy_gripper_mesh = raw_mesh.lower() in ("1", "true", "yes", "on")
        self._contact_force_threshold = float(os.environ.get("SOFA_BRIDGE_CONTACT_FORCE_THRESHOLD", "40"))
        self._contact_control_clamp = os.environ.get("SOFA_BRIDGE_CONTACT_CONTROL_CLAMP", "0").lower() in ("1", "true", "yes", "on")
        self._contact_clamp_scale = max(0.0, min(1.0, float(os.environ.get("SOFA_BRIDGE_CONTACT_CLAMP_SCALE", "0.25"))))
        self._contact_control_mode = os.environ.get("SOFA_BRIDGE_CONTACT_CONTROL_MODE", "blend").lower()
        if self._contact_control_mode not in ("blend", "hold"):
            raise ValueError("SOFA_BRIDGE_CONTACT_CONTROL_MODE must be 'blend' or 'hold'")
        self._contact_visualize = os.environ.get("SOFA_BRIDGE_CONTACT_VISUALIZE", "0").lower() in ("1", "true", "yes", "on")
        self._contact_debug_path = Sdf.Path(os.environ.get("SOFA_BRIDGE_CONTACT_DEBUG_PATH", "/SOFA/ContactDebug"))
        self._contact_force_vector_scale = float(os.environ.get("SOFA_BRIDGE_CONTACT_FORCE_VECTOR_SCALE", "0.005"))
        self._contact_force_vector_max_length = float(os.environ.get("SOFA_BRIDGE_CONTACT_FORCE_VECTOR_MAX_LENGTH", "0.35"))
        self._physx_contact_enabled = os.environ.get("SOFA_BRIDGE_PHYSX_CONTACT_ENABLE", "0").lower() in (
            "1",
            "true",
            "yes",
            "on",
        )
        self._physx_contact_sensor_name = os.environ.get(
            "SOFA_BRIDGE_PHYSX_CONTACT_SENSOR_NAME", "SofaBridgePhysXContact"
        ).strip() or "SofaBridgePhysXContact"
        self._physx_contact_parent_paths = self._parse_physx_contact_parent_paths_env()
        self._physx_contact_iface = None
        self._physx_contact_sensor_paths: list[str] = []
        self._physx_contact_initialized = False
        self._last_physx_contact = self._empty_physx_contact()
        self._last_pin_targets = {}
        self._last_contact_feedback = self._empty_contact_feedback()
        self._contact_proxy_current_position = self._contact_proxy_position
        self._contact_clamped = False
        self._contact_debug_attrs = {}
        self._perf_samples = []
        self._last_pin_active = None

        carb.log_info(
            f"[omni.sofa.bridge] startup: sofa_prefix={self._sofa_prefix}, scene={self._scene_path}, "
            f"substeps={self._sofa_substeps}, sync_dt={self._sync_dt}, "
            f"write_metrics={self._write_metrics}, metrics_interval={self._metrics_interval}, "
            f"metrics_profile={self._metrics_profile}, "
            f"output_mode={self._output_mode}, "
            f"pin_points={self._pin_points}, pin_driver_path={self._pin_driver_path}, "
            f"pin_driver_midpoint_paths={self._pin_driver_midpoint_paths}, "
            f"pin_driver_offsets={self._pin_driver_offsets}, "
            f"pin_driver_local_offsets={self._pin_driver_local_offsets}, "
            f"pin_driver_bvp={self._pin_driver_bvp}, "
            f"pin_driver_region_radius={self._pin_driver_region_radius}, "
            f"pin_driver_region_center={self._pin_driver_region_center}, "
            f"pin_driver_region_frame={self._pin_driver_region_frame}, "
            f"pin_driver_region_max_points={self._pin_driver_region_max_points}, "
            f"pin_active_start_step={self._pin_active_start_step}, "
            f"pin_active_end_step={self._pin_active_end_step}, "
            f"contact_enabled={self._contact_enabled}, "
            f"contact_proxy_radius={self._contact_proxy_radius}, "
            f"contact_proxy_visual_radius={self._contact_proxy_visual_radius}, "
            f"contact_proxy_driver_local_offsets={self._contact_proxy_driver_local_offsets}, "
            f"contact_proxy_chain_len={len(self._contact_proxy_chain)}, "
            f"contact_proxy_gripper_mesh={self._contact_proxy_gripper_mesh}, "
            f"contact_force_threshold={self._contact_force_threshold}, "
            f"contact_control_mode={self._contact_control_mode}, "
            f"contact_visualize={self._contact_visualize}, "
            f"physx_contact_enabled={self._physx_contact_enabled}, "
            f"physx_contact_parents={len(self._physx_contact_parent_paths)}"
        )
        self._log_backend_status()

    def on_shutdown(self):
        self._physics_sub = None
        self._timeline_sub = None
        self._physx_contact_iface = None
        self._physx_contact_sensor_paths = []
        self._physx_contact_initialized = False
        if self._backend:
            self._backend.destroy()
            self._backend = None
        self._mesh = None
        self._curve = None
        self._pin_target_debug = None
        self._points_attr = None
        self._curve_vertex_counts_attr = None
        self._widths_attr = None
        self._metric_attrs = {}
        self._contact_debug_attrs = {}
        self._rest_positions = None
        self._log_perf_summary(force=True)
        carb.log_info(f"[omni.sofa.bridge] shutdown after {self._step_count} physics callbacks")

    def _log_backend_status(self):
        missing = [
            str(path)
            for path in (self._sofa_prefix, self._scene_path, self._host_path, self._backend_path)
            if not path.exists()
        ]
        if missing:
            carb.log_warn("[omni.sofa.bridge] backend prerequisites missing: " + "; ".join(missing))
        else:
            carb.log_info("[omni.sofa.bridge] native SOFA host artifacts are present")

    def _resolve_project_path(self, value: str | None, default: Path) -> Path:
        if not value:
            return default
        path = Path(value)
        return path if path.is_absolute() else self._project_root / path

    def _parse_vec3_env(self, name: str):
        value = os.environ.get(name)
        if not value:
            return None
        parts = value.replace(",", " ").split()
        if len(parts) != 3:
            raise ValueError(f"{name} must contain three numeric values")
        return tuple(float(part) for part in parts)

    def _parse_int_env(self, name: str):
        value = os.environ.get(name)
        return int(value) if value else None

    def _parse_float_env(self, name: str):
        value = os.environ.get(name)
        return float(value) if value else None

    def _parse_sdf_path_env(self, name: str):
        value = os.environ.get(name)
        return Sdf.Path(value) if value else None

    def _parse_sdf_path_list_env(self, name: str):
        value = os.environ.get(name, "").strip()
        if not value:
            return []
        return [Sdf.Path(part.strip()) for part in value.split(";") if part.strip()]

    def _parse_index_vec3_env(self, name: str):
        entries = {}
        value = os.environ.get(name)
        if not value:
            return []
        for item in value.split(";"):
            item = item.strip()
            if not item:
                continue
            index_text, position_text = item.split(":", 1)
            parts = position_text.replace(",", " ").split()
            if len(parts) != 3:
                raise ValueError(f"{name} entries must be 'index:x y z'")
            entries[int(index_text)] = tuple(float(part) for part in parts)
        return list(entries.items())

    def _parse_vec3_list_env(self, name: str):
        value = os.environ.get(name)
        if not value:
            return []
        result = []
        for item in value.split(";"):
            item = item.strip()
            if not item:
                continue
            parts = item.replace(",", " ").split()
            if len(parts) != 3:
                raise ValueError(f"{name} entries must contain three numeric values")
            result.append(tuple(float(part) for part in parts))
        return result

    def _parse_contact_proxy_chain_env(self):
        """Each entry: '/World/.../link|ox oy oz' or 'link_name|ox oy oz' (relative to robot prim)."""
        value = os.environ.get("SOFA_BRIDGE_CONTACT_PROXY_CHAIN")
        if not value:
            return []
        robot = (os.environ.get("SOFA_BRIDGE_ROBOT_PRIM_PATH", "/World/UR10e") or "/World/UR10e").rstrip("/")
        result = []
        for item in value.split(";"):
            item = item.strip()
            if not item:
                continue
            if "|" not in item:
                raise ValueError(
                    "SOFA_BRIDGE_CONTACT_PROXY_CHAIN entries must be 'prim_path|ox oy oz' "
                    "(semicolon-separated spheres)."
                )
            path_text, offset_text = item.split("|", 1)
            path = path_text.strip()
            if not path.startswith("/"):
                path = f"{robot}/{path.lstrip('/')}"
            parts = offset_text.replace(",", " ").split()
            if len(parts) != 3:
                raise ValueError(
                    "SOFA_BRIDGE_CONTACT_PROXY_CHAIN offsets must be three numbers "
                    f"after '|' in entry {path_text!r}"
                )
            offset = tuple(float(part) for part in parts)
            result.append((Sdf.Path(path), offset))
        return result

    def _parse_physx_contact_parent_paths_env(self):
        raw = os.environ.get("SOFA_BRIDGE_PHYSX_CONTACT_PARENT_PATHS", "").strip()
        if raw:
            return parse_parent_path_list(raw)
        if not self._physx_contact_enabled:
            return []
        robot = (os.environ.get("SOFA_BRIDGE_ROBOT_PRIM_PATH", "/World/UR10e") or "/World/UR10e").rstrip("/")
        return parse_parent_path_list(f"{robot}/panda_leftfinger;{robot}/panda_rightfinger")

    def _empty_physx_contact(self):
        return {
            "active": False,
            "force_norm_sum": 0.0,
            "force_norm_max": 0.0,
            "pair_count": 0,
            "sensor_count": 0,
        }

    def _ensure_physx_contact_sensors(self):
        if not self._physx_contact_enabled or self._physx_contact_initialized:
            return
        self._physx_contact_initialized = True
        stage = self._usd_context.get_stage()
        if stage is None:
            carb.log_warn("[omni.sofa.bridge] PhysX contact: no USD stage")
            return
        if not self._physx_contact_parent_paths:
            carb.log_warn(
                "[omni.sofa.bridge] PhysX contact enabled but SOFA_BRIDGE_PHYSX_CONTACT_PARENT_PATHS is empty "
                "and gripper default could not be applied"
            )
            return
        self._physx_contact_iface = acquire_contact_sensor_interface()
        if self._physx_contact_iface is None:
            carb.log_warn("[omni.sofa.bridge] PhysX contact: sensor interface missing; skipping")
            return
        self._physx_contact_sensor_paths = ensure_contact_sensors_under_parents(
            stage, self._physx_contact_parent_paths, self._physx_contact_sensor_name
        )
        carb.log_info(
            f"[omni.sofa.bridge] PhysX contact sensors ready: parents={len(self._physx_contact_parent_paths)}, "
            f"sensors={len(self._physx_contact_sensor_paths)}"
        )

    def _poll_physx_contact_sensors(self):
        if not self._physx_contact_enabled or not self._physx_contact_iface:
            self._last_physx_contact = self._empty_physx_contact()
            return
        self._last_physx_contact = aggregate_sensor_readings(
            self._physx_contact_iface, self._physx_contact_sensor_paths
        )
        self._physx_contact_placeholder_hook()

    def _physx_contact_placeholder_hook(self):
        """Future: map PhysX impulses to SOFA nodal forces / alternate proxies (requires sync + calibration)."""

    def _parse_pin_points_env(self):
        pins_by_index = dict(self._parse_index_vec3_env("SOFA_BRIDGE_PIN_POINTS"))
        if self._pin_index is not None and self._pin_position is not None:
            pins_by_index[self._pin_index] = self._pin_position
        return list(pins_by_index.items())

    def _current_pin_points(self):
        pins_by_index = dict(self._pin_points)
        if self._pin_driver_midpoint_paths:
            midpoint = self._driver_midpoint(self._pin_driver_midpoint_paths)
            if midpoint is not None:
                pins_by_index[self._pin_index or 0] = midpoint
                return list(pins_by_index.items())

        if self._pin_driver_path is None:
            return list(pins_by_index.items())

        stage = self._usd_context.get_stage()
        prim = stage.GetPrimAtPath(self._pin_driver_path) if stage else None
        if prim is None or not prim.IsValid():
            carb.log_warn(f"[omni.sofa.bridge] pin driver prim not found: {self._pin_driver_path}")
            return list(pins_by_index.items())

        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        translation = transform.ExtractTranslation()
        for index, offset in self._pin_driver_offsets:
            pins_by_index[index] = (
                float(translation[0] + offset[0]),
                float(translation[1] + offset[1]),
                float(translation[2] + offset[2]),
            )
        for index, offset in self._pin_driver_local_offsets:
            position = transform.Transform(Gf.Vec3d(*offset))
            pins_by_index[index] = (
                float(position[0]),
                float(position[1]),
                float(position[2]),
            )
        return list(pins_by_index.items())

    def _driver_midpoint(self, paths):
        if len(paths) < 2:
            return None
        points = []
        for path in paths:
            position = self._driver_world_position(path, None)
            if position is None:
                carb.log_warn(f"[omni.sofa.bridge] midpoint pin prim not found: {path}")
                return None
            points.append(position)
        inv_count = 1.0 / len(points)
        return tuple(sum(point[axis] for point in points) * inv_count for axis in range(3))

    def _pins_active(self):
        if self._step_count < self._pin_active_start_step:
            return False
        if self._pin_active_end_step is not None and self._step_count > self._pin_active_end_step:
            return False
        return True

    def _select_pin_driver_region(self):
        if self._pin_driver_region_radius is None or self._pin_driver_path is None:
            return

        stage = self._usd_context.get_stage()
        prim = stage.GetPrimAtPath(self._pin_driver_path) if stage else None
        if prim is None or not prim.IsValid():
            carb.log_warn(f"[omni.sofa.bridge] cannot select pin region; driver prim not found: {self._pin_driver_path}")
            return

        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        inverse_transform = transform.GetInverse()
        center = Gf.Vec3d(*self._pin_driver_region_center)
        radius_sq = self._pin_driver_region_radius * self._pin_driver_region_radius
        selected = []
        positions = self._backend.mechanical_positions_array()
        for index, position in enumerate(positions):
            world_position = Gf.Vec3d(float(position[0]), float(position[1]), float(position[2]))
            local_position = inverse_transform.Transform(world_position)
            compare_position = world_position if self._pin_driver_region_frame == "world" else local_position
            delta = compare_position - center
            distance_sq = delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]
            if distance_sq <= radius_sq:
                selected.append((distance_sq, index, (float(local_position[0]), float(local_position[1]), float(local_position[2]))))

        selected.sort(key=lambda item: item[0])
        if self._pin_driver_region_max_points:
            selected = selected[: self._pin_driver_region_max_points]

        pins_by_index = dict(self._pin_driver_local_offsets)
        for _, index, local_position in selected:
            pins_by_index[index] = local_position
        self._pin_driver_local_offsets = list(pins_by_index.items())
        carb.log_info(
            f"[omni.sofa.bridge] selected driver pin region points={len(selected)}, "
            f"frame={self._pin_driver_region_frame}, "
            f"indices={[index for _, index, _ in selected]}"
        )

    def _on_timeline_event(self, event):
        event_type = int(event.type)
        play_type = int(omni.timeline.TimelineEventType.PLAY)
        stop_type = int(omni.timeline.TimelineEventType.STOP)

        if event_type == play_type and self._physics_sub is None:
            self._ensure_backend_loaded()
            self._ensure_physx_contact_sensors()
            self._physics_sub = self._physx.subscribe_physics_step_events(self._on_physics_step)
            carb.log_info("[omni.sofa.bridge] subscribed to PhysX step events")
        elif event_type == stop_type:
            self._physics_sub = None
            self._physx_contact_iface = None
            self._physx_contact_sensor_paths = []
            self._physx_contact_initialized = False
            if self._backend:
                self._backend.destroy()
                self._backend = None
            self._scene_loaded = False
            self._mesh = None
            self._curve = None
            self._points_attr = None
            self._curve_vertex_counts_attr = None
            self._widths_attr = None
            self._metric_attrs = {}
            self._contact_debug_attrs = {}
            self._rest_positions = None
            carb.log_info("[omni.sofa.bridge] unsubscribed from PhysX step events")

    def _on_physics_step(self, dt: float):
        self._step_count += 1
        if not self._backend or not self._scene_loaded:
            return

        try:
            step_start = time.perf_counter()
            if self._sync_dt:
                self._backend.set_dt(dt / self._sofa_substeps)
            pin_ms = 0.0
            pin_server_ms = 0.0
            pins_active = self._pins_active()
            if pins_active != self._last_pin_active:
                carb.log_info(f"[omni.sofa.bridge] pins_active={pins_active}, step={self._step_count}")
                self._last_pin_active = pins_active
            pin_points = self._current_pin_points() if pins_active else []
            pin_points = self._apply_contact_feedback_control(pin_points)
            driver_pose = self._current_pin_driver_pose() if pins_active else None
            bvp_solved = False
            if self._output_mode == "curve" and pin_points:
                pin_start = time.perf_counter()
                if driver_pose is not None:
                    if self._pin_driver_bvp:
                        bvp_target = pin_points[0][1] if pin_points else driver_pose[:3]
                        self._backend.solve_cosserat_tip(
                            bvp_target,
                            state_count=self._pin_driver_bvp_state_count,
                            axes=self._pin_driver_bvp_axes,
                            tolerance=self._pin_driver_bvp_tolerance,
                            max_iterations=self._pin_driver_bvp_iterations,
                            damping=self._pin_driver_bvp_damping,
                        )
                        bvp_solved = True
                    elif self._pin_driver_target_state:
                        self._backend.set_named_mechanical_pose(
                            self._pin_driver_target_state, self._pin_index or 0, driver_pose
                        )
                    else:
                        self._backend.set_mechanical_pose(self._pin_index or 0, driver_pose)
                else:
                    self._backend.set_mechanical_positions(pin_points)
                pin_ms = (time.perf_counter() - pin_start) * 1000.0
                pin_server_ms = self._backend.last_server_elapsed_ms
            self._update_contact_proxy()
            if bvp_solved:
                step_server_ms = 0.0
                step_ipc_ms = 0.0
            else:
                self._backend.step(self._sofa_substeps)
                step_server_ms = self._backend.last_server_elapsed_ms
                step_ipc_ms = self._backend.last_ipc_elapsed_ms
            self._last_contact_feedback = self._read_contact_feedback()
            self._poll_physx_contact_sensors()
            if self._output_mode != "curve" and pin_points:
                pin_start = time.perf_counter()
                self._backend.set_mechanical_positions(pin_points)
                pin_ms = (time.perf_counter() - pin_start) * 1000.0
                pin_server_ms = self._backend.last_server_elapsed_ms
            step_ms = (time.perf_counter() - step_start) * 1000.0
            sofa_dt = self._backend.dt() if self._step_count <= 3 else 0.0

            update_metrics = self._update_usd_output(
                pins_active=pins_active,
                pin_points=pin_points,
                contact_feedback=self._last_contact_feedback,
            )
            self._perf_samples.append(
                {
                    "step_ms": step_ms,
                    "step_server_ms": step_server_ms,
                    "step_ipc_ms": step_ipc_ms,
                    "pin_ms": pin_ms,
                    "pin_server_ms": pin_server_ms,
                    "substeps": self._sofa_substeps,
                    **update_metrics,
                }
            )
            self._log_perf_summary()
            if self._step_count <= 3:
                if self._output_mode == "curve":
                    points = self._backend.curve_points()
                    position = points[-1] if points else (0.0, 0.0, 0.0)
                else:
                    position = self._backend.mechanical_position(1)
                carb.log_info(
                    f"[omni.sofa.bridge] physics step {self._step_count}, physx_dt={dt}, "
                    f"sofa_dt={sofa_dt:.6f}, sofa_time={self._backend.time():.6f}, sample1={position}"
                )
        except Exception as exc:
            carb.log_error(f"[omni.sofa.bridge] SOFA step failed: {exc}")
            self._physics_sub = None

    def _ensure_backend_loaded(self):
        if self._scene_loaded:
            return
        try:
            if self._backend is None:
                self._backend = SofaProcessBackend(self._project_root, self._scene_path)
            self._backend.load_scene()
            if self._gravity is not None:
                gravity = self._backend.set_gravity(self._gravity)
                carb.log_info(f"[omni.sofa.bridge] applied SOFA gravity={gravity}")
            self._select_pin_driver_region()
            self._rest_positions = self._output_points_array().copy()
            self._scene_loaded = True
            self._create_usd_output()
            carb.log_info(
                f"[omni.sofa.bridge] loaded SOFA scene, mechanical_size={self._backend.mechanical_size()}"
            )
        except Exception as exc:
            carb.log_error(f"[omni.sofa.bridge] failed to initialize SOFA backend: {exc}")

    def _create_usd_output(self):
        if self._output_mode == "curve":
            self._create_usd_curve()
            return
        self._create_usd_mesh()

    def _update_usd_output(self, pins_active: bool = False, pin_points=None, contact_feedback=None):
        if self._output_mode == "curve":
            return self._update_usd_curve(pins_active, pin_points, contact_feedback)
        return self._update_usd_mesh(pins_active, pin_points, contact_feedback)

    def _output_points_array(self):
        if self._output_mode == "curve":
            return self._backend.curve_points_array()
        return self._backend.mechanical_positions_array()

    def _create_usd_mesh(self):
        stage = self._usd_context.get_stage()
        if stage is None:
            carb.log_warn("[omni.sofa.bridge] no USD stage available; skipping mesh creation")
            return

        UsdGeom.Xform.Define(stage, Sdf.Path("/SOFA"))
        self._mesh = UsdGeom.Mesh.Define(stage, self._mesh_path)
        self._points_attr = self._mesh.GetPointsAttr()
        self._metric_attrs = {}
        if self._write_metrics:
            self._ensure_metric_attrs()
        if self._contact_enabled and self._contact_visualize:
            self._ensure_contact_debug_prims()
        triangles = self._backend.surface_triangles()
        self._mesh.CreateFaceVertexCountsAttr([3] * len(triangles))
        self._mesh.CreateFaceVertexIndicesAttr([index for triangle in triangles for index in triangle])
        self._update_usd_mesh()
        carb.log_info(f"[omni.sofa.bridge] created USD mesh at {self._mesh_path}, triangles={len(triangles)}")

    def _create_usd_curve(self):
        stage = self._usd_context.get_stage()
        if stage is None:
            carb.log_warn("[omni.sofa.bridge] no USD stage available; skipping curve creation")
            return

        UsdGeom.Xform.Define(stage, Sdf.Path("/SOFA"))
        self._curve = UsdGeom.BasisCurves.Define(stage, self._curve_path)
        self._curve.CreateTypeAttr(UsdGeom.Tokens.linear)
        self._curve.CreateWrapAttr(UsdGeom.Tokens.nonperiodic)
        self._curve.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.55, 1.0)])
        self._points_attr = self._curve.GetPointsAttr()
        self._curve_vertex_counts_attr = self._curve.GetCurveVertexCountsAttr()
        self._widths_attr = self._curve.GetWidthsAttr()
        self._metric_attrs = {}
        if self._write_metrics:
            self._ensure_metric_attrs()
        if self._contact_enabled and self._contact_visualize:
            self._ensure_contact_debug_prims()
        self._update_usd_curve()
        carb.log_info(f"[omni.sofa.bridge] created USD curve at {self._curve_path}")

    def _update_usd_mesh(self, pins_active: bool = False, pin_points=None, contact_feedback=None):
        if self._mesh is None or self._backend is None:
            return {
                "positions_ipc_ms": 0.0,
                "positions_server_ms": 0.0,
                "points_prepare_ms": 0.0,
                "points_write_ms": 0.0,
                "usd_write_ms": 0.0,
                "metrics_write_ms": 0.0,
                "point_count": 0,
            }

        positions = self._backend.mechanical_positions_array()
        positions_ipc_ms = self._backend.last_ipc_elapsed_ms
        positions_server_ms = self._backend.last_server_elapsed_ms
        if len(positions) == 0:
            return {
                "positions_ipc_ms": positions_ipc_ms,
                "positions_server_ms": positions_server_ms,
                "points_prepare_ms": 0.0,
                "points_write_ms": 0.0,
                "usd_write_ms": 0.0,
                "metrics_write_ms": 0.0,
                "point_count": 0,
            }

        points_start = time.perf_counter()
        points = Vt.Vec3fArray.FromNumpy(positions)
        points_prepare_ms = (time.perf_counter() - points_start) * 1000.0
        usd_start = time.perf_counter()
        points_write_start = time.perf_counter()
        self._points_attr.Set(points)
        points_write_ms = (time.perf_counter() - points_write_start) * 1000.0
        metrics_write_ms = 0.0
        if self._should_write_metrics():
            metrics_start = time.perf_counter()
            self._write_usd_metrics(positions, pins_active, pin_points or [], contact_feedback or self._empty_contact_feedback())
            metrics_write_ms = (time.perf_counter() - metrics_start) * 1000.0
        if self._contact_enabled and self._contact_visualize:
            self._update_contact_debug_prims(contact_feedback or self._empty_contact_feedback())
        self._update_pin_target_debug(pin_points or [])
        usd_write_ms = (time.perf_counter() - usd_start) * 1000.0
        return {
            "positions_ipc_ms": positions_ipc_ms,
            "positions_server_ms": positions_server_ms,
            "points_prepare_ms": points_prepare_ms,
            "points_write_ms": points_write_ms,
            "usd_write_ms": usd_write_ms,
            "metrics_write_ms": metrics_write_ms,
            "point_count": len(points),
        }

    def _update_usd_curve(self, pins_active: bool = False, pin_points=None, contact_feedback=None):
        if self._curve is None or self._backend is None:
            return {
                "positions_ipc_ms": 0.0,
                "positions_server_ms": 0.0,
                "points_prepare_ms": 0.0,
                "points_write_ms": 0.0,
                "usd_write_ms": 0.0,
                "metrics_write_ms": 0.0,
                "point_count": 0,
            }

        positions = self._backend.curve_points_array()
        positions_ipc_ms = self._backend.last_ipc_elapsed_ms
        positions_server_ms = self._backend.last_server_elapsed_ms
        if len(positions) == 0:
            return {
                "positions_ipc_ms": positions_ipc_ms,
                "positions_server_ms": positions_server_ms,
                "points_prepare_ms": 0.0,
                "points_write_ms": 0.0,
                "usd_write_ms": 0.0,
                "metrics_write_ms": 0.0,
                "point_count": 0,
            }

        points_start = time.perf_counter()
        points = Vt.Vec3fArray.FromNumpy(positions)
        widths = Vt.FloatArray([float(self._curve_width)] * len(positions))
        points_prepare_ms = (time.perf_counter() - points_start) * 1000.0
        usd_start = time.perf_counter()
        points_write_start = time.perf_counter()
        self._points_attr.Set(points)
        self._curve_vertex_counts_attr.Set([len(positions)])
        self._widths_attr.Set(widths)
        points_write_ms = (time.perf_counter() - points_write_start) * 1000.0
        metrics_write_ms = 0.0
        if self._should_write_metrics():
            metrics_start = time.perf_counter()
            self._write_usd_metrics(positions, pins_active, pin_points or [], contact_feedback or self._empty_contact_feedback())
            metrics_write_ms = (time.perf_counter() - metrics_start) * 1000.0
        if self._contact_enabled and self._contact_visualize:
            self._update_contact_debug_prims(contact_feedback or self._empty_contact_feedback())
        self._update_pin_target_debug(pin_points or [])
        usd_write_ms = (time.perf_counter() - usd_start) * 1000.0
        return {
            "positions_ipc_ms": positions_ipc_ms,
            "positions_server_ms": positions_server_ms,
            "points_prepare_ms": points_prepare_ms,
            "points_write_ms": points_write_ms,
            "usd_write_ms": usd_write_ms,
            "metrics_write_ms": metrics_write_ms,
            "point_count": len(points),
        }

    def _should_write_metrics(self):
        if not self._write_metrics:
            return False
        if self._step_count == 0:
            return True
        return self._step_count % self._metrics_interval == 0

    def _update_pin_target_debug(self, pin_points):
        if not self._pin_target_visualize or not pin_points:
            return
        attrs = self._ensure_pin_target_debug()
        if not attrs:
            return
        position = tuple(float(axis) for axis in pin_points[0][1])
        time_code = Usd.TimeCode(max(0, self._step_count - 1)) if self._step_count > 0 else Usd.TimeCode.Default()
        attrs["translate"].Set(Gf.Vec3d(*position))
        attrs["translate"].Set(Gf.Vec3d(*position), time_code)

    def _ensure_pin_target_debug(self):
        if self._pin_target_debug:
            return self._pin_target_debug
        stage = self._usd_context.get_stage()
        if stage is None:
            return {}
        sphere = UsdGeom.Sphere.Define(stage, self._pin_target_debug_path)
        prim = sphere.GetPrim()
        sphere.CreateRadiusAttr(0.025)
        sphere.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.15, 0.1)])
        translate = prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3)
        prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray).Set(["xformOp:translate"])
        self._pin_target_debug = {"translate": translate}
        return self._pin_target_debug

    def _empty_contact_feedback(self):
        return {
            "active": False,
            "count": 0,
            "force_norm": 0.0,
            "max_penetration": 0.0,
            "closest_point": [0.0, 0.0, 0.0],
        }

    def _update_contact_proxy(self):
        if not self._contact_enabled or not self._backend:
            return
        position = self._contact_proxy_position
        positions = None
        if self._contact_proxy_chain:
            if self._contact_proxy_gripper_mesh and len(self._contact_proxy_chain) == 2:
                poses = []
                for path, _offset in self._contact_proxy_chain:
                    pose = self._driver_world_pose(path)
                    if pose is None:
                        carb.log_warn(f"[omni.sofa.bridge] contact proxy mesh: missing prim {path}")
                        return
                    poses.append(pose)
                self._contact_proxy_current_position = tuple(float(axis) for axis in poses[0][:3])
                self._backend.set_contact_proxy_poses(
                    poses,
                    self._contact_proxy_radius,
                    self._contact_proxy_stiffness,
                )
                return

            positions = [
                self._driver_world_position(path, offset) for path, offset in self._contact_proxy_chain
            ]
            positions = [value for value in positions if value is not None]
            if positions:
                position = positions[0]
        elif self._contact_proxy_driver_path:
            if self._contact_proxy_driver_local_offsets:
                positions = [
                    self._driver_world_position(self._contact_proxy_driver_path, offset)
                    for offset in self._contact_proxy_driver_local_offsets
                ]
                positions = [value for value in positions if value is not None]
                if positions:
                    position = positions[0]
            else:
                driver_position = self._driver_world_position(
                    self._contact_proxy_driver_path,
                    self._contact_proxy_driver_local_offset,
                )
                if driver_position is not None:
                    position = driver_position
        self._contact_proxy_current_position = tuple(float(axis) for axis in position)
        if positions:
            self._backend.set_contact_proxies(positions, self._contact_proxy_radius, self._contact_proxy_stiffness)
        else:
            self._backend.set_contact_proxy(position, self._contact_proxy_radius, self._contact_proxy_stiffness)

    def _current_pin_driver_pose(self):
        if not self._pin_driver_pose or not self._pin_driver_path:
            return None
        pose = self._driver_world_pose(self._pin_driver_path)
        if pose is None:
            carb.log_warn(f"[omni.sofa.bridge] pin pose driver prim not found: {self._pin_driver_path}")
            return None
        return pose

    def _read_contact_feedback(self):
        if not self._contact_enabled or not self._backend:
            return self._empty_contact_feedback()
        try:
            return self._backend.contact_feedback()
        except Exception as exc:
            carb.log_warn(f"[omni.sofa.bridge] contact feedback unavailable: {exc}")
            return self._empty_contact_feedback()

    def _apply_contact_feedback_control(self, pin_points):
        self._contact_clamped = False
        if not self._contact_enabled or not self._contact_control_clamp or not pin_points:
            self._last_pin_targets = {int(index): tuple(position) for index, position in pin_points}
            return pin_points
        if float(self._last_contact_feedback.get("force_norm", 0.0)) <= self._contact_force_threshold:
            self._last_pin_targets = {int(index): tuple(position) for index, position in pin_points}
            return pin_points

        adjusted = []
        for index, position in pin_points:
            index = int(index)
            previous = self._last_pin_targets.get(index)
            if previous is None:
                adjusted.append((index, position))
                continue
            if self._contact_control_mode == "hold":
                adjusted.append((index, previous))
                continue
            blended = tuple(
                float(previous[axis]) + (float(position[axis]) - float(previous[axis])) * self._contact_clamp_scale
                for axis in range(3)
            )
            adjusted.append((index, blended))
        self._contact_clamped = True
        self._last_pin_targets = {int(index): tuple(position) for index, position in adjusted}
        carb.log_info(
            f"[omni.sofa.bridge] contact clamp active, force_norm={self._last_contact_feedback.get('force_norm', 0.0):.3f}, "
            f"threshold={self._contact_force_threshold:.3f}"
        )
        return adjusted

    def _driver_world_translation(self, path):
        return self._driver_world_position(path, None)

    def _driver_world_position(self, path, local_offset=None):
        stage = self._usd_context.get_stage()
        if stage is None:
            return None
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            return None
        matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        if local_offset is not None:
            position = matrix.Transform(Gf.Vec3d(*local_offset))
            return (float(position[0]), float(position[1]), float(position[2]))
        translation = matrix.ExtractTranslation()
        return (float(translation[0]), float(translation[1]), float(translation[2]))

    def _driver_world_pose(self, path):
        """World-frame translation + quaternion (w,x,y,z) for link prim ``path`` (no local offset)."""
        stage = self._usd_context.get_stage()
        if stage is None:
            return None
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            return None
        matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        translation = matrix.ExtractTranslation()
        quat = matrix.ExtractRotation().GetQuat()
        w = float(quat.GetReal())
        imag = quat.GetImaginary()
        return (
            float(translation[0]),
            float(translation[1]),
            float(translation[2]),
            w,
            float(imag[0]),
            float(imag[1]),
            float(imag[2]),
        )

    def _ensure_contact_debug_prims(self):
        if self._contact_debug_attrs:
            return self._contact_debug_attrs

        stage = self._usd_context.get_stage()
        if stage is None:
            return {}

        UsdGeom.Xform.Define(stage, self._contact_debug_path)
        proxy_prim = UsdGeom.Sphere.Define(stage, self._contact_debug_path.AppendChild("ProxySphere")).GetPrim()
        contact_prim = UsdGeom.Sphere.Define(stage, self._contact_debug_path.AppendChild("ContactPoint")).GetPrim()
        force_curve = UsdGeom.BasisCurves.Define(stage, self._contact_debug_path.AppendChild("ForceVector"))

        self._setup_debug_sphere(proxy_prim, self._contact_proxy_visual_radius, Gf.Vec3f(1.0, 0.55, 0.0))
        self._setup_debug_sphere(contact_prim, 0.035, Gf.Vec3f(1.0, 0.0, 0.0))
        force_curve.CreateTypeAttr("linear")
        force_curve.CreateCurveVertexCountsAttr([2])
        force_curve.CreateWidthsAttr([0.025, 0.025])
        force_curve.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.0, 0.0)])

        self._contact_debug_attrs = {
            "proxy_translate": proxy_prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3),
            "contact_translate": contact_prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3),
            "force_points": force_curve.GetPointsAttr(),
        }
        proxy_prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray).Set(["xformOp:translate"])
        contact_prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray).Set(["xformOp:translate"])
        return self._contact_debug_attrs

    def _setup_debug_sphere(self, prim, radius: float, color):
        sphere = UsdGeom.Sphere(prim)
        sphere.CreateRadiusAttr(float(radius))
        sphere.CreateDisplayColorAttr([color])

    def _update_contact_debug_prims(self, contact_feedback):
        attrs = self._ensure_contact_debug_prims()
        if not attrs:
            return

        proxy = tuple(float(axis) for axis in self._contact_proxy_current_position)
        closest = tuple(float(axis) for axis in contact_feedback.get("closest_point", [0.0, 0.0, 0.0]))
        force_norm = float(contact_feedback.get("force_norm", 0.0))
        active = bool(contact_feedback.get("active", False))
        direction = self._contact_force_direction(proxy, closest)
        length = min(
            self._contact_force_vector_max_length,
            max(0.0, force_norm * self._contact_force_vector_scale),
        ) if active else 0.0
        force_end = tuple(closest[axis] + direction[axis] * length for axis in range(3))
        force_points = Vt.Vec3fArray([
            Gf.Vec3f(float(closest[0]), float(closest[1]), float(closest[2])),
            Gf.Vec3f(float(force_end[0]), float(force_end[1]), float(force_end[2])),
        ])
        # The verifier records robot xform samples at frame 0..N-1 after app.update().
        # Physics callbacks count from 1, so write contact debug samples one frame earlier.
        time_code = Usd.TimeCode(max(0, self._step_count - 1)) if self._step_count > 0 else Usd.TimeCode.Default()

        attrs["proxy_translate"].Set(Gf.Vec3d(*proxy))
        attrs["contact_translate"].Set(Gf.Vec3d(*closest))
        attrs["force_points"].Set(force_points)
        attrs["proxy_translate"].Set(Gf.Vec3d(*proxy), time_code)
        attrs["contact_translate"].Set(Gf.Vec3d(*closest), time_code)
        attrs["force_points"].Set(force_points, time_code)

    def _contact_force_direction(self, proxy, closest):
        delta = tuple(float(closest[axis]) - float(proxy[axis]) for axis in range(3))
        length_sq = sum(axis * axis for axis in delta)
        if length_sq <= 1e-12:
            return (0.0, 0.0, 1.0)
        length = length_sq ** 0.5
        return tuple(axis / length for axis in delta)

    def _write_usd_metrics(self, positions, pins_active: bool, pin_points, contact_feedback):
        bbox_min = positions.min(axis=0)
        bbox_max = positions.max(axis=0)
        bbox_min_vec = Gf.Vec3f(float(bbox_min[0]), float(bbox_min[1]), float(bbox_min[2]))
        bbox_max_vec = Gf.Vec3f(float(bbox_max[0]), float(bbox_max[1]), float(bbox_max[2]))
        pin_indices = [int(index) for index, _ in pin_points]
        attrs = self._ensure_metric_attrs()
        attrs["point_count"].Set(int(len(positions)))
        attrs["bbox_min"].Set(bbox_min_vec)
        attrs["bbox_max"].Set(bbox_max_vec)
        attrs["extent"].Set([bbox_min_vec, bbox_max_vec])
        if self._output_mode == "curve":
            attrs["cable_point_count"].Set(int(len(positions)))
            attrs["cable_length"].Set(self._compute_polyline_length(positions))
            endpoint = positions[-1] if len(positions) else (0.0, 0.0, 0.0)
            attrs["cable_endpoint"].Set(Gf.Vec3f(float(endpoint[0]), float(endpoint[1]), float(endpoint[2])))
        if self._metrics_includes_state():
            attrs["step"].Set(int(self._step_count))
            attrs["pin_active"].Set(bool(pins_active))
            attrs["pin_count"].Set(len(pin_indices))
            attrs["pin_indices"].Set(Vt.IntArray(pin_indices))
        if self._metrics_includes_deformation():
            max_displacement, mean_displacement = self._compute_displacement_metrics(positions)
            attrs["max_displacement"].Set(max_displacement)
            attrs["mean_displacement"].Set(mean_displacement)
        if self._contact_enabled:
            attrs["contact_active"].Set(bool(contact_feedback.get("active", False)))
            attrs["contact_count"].Set(int(contact_feedback.get("count", 0)))
            attrs["contact_force_norm"].Set(float(contact_feedback.get("force_norm", 0.0)))
            attrs["contact_max_penetration"].Set(float(contact_feedback.get("max_penetration", 0.0)))
            attrs["contact_clamped"].Set(bool(self._contact_clamped))
        if self._physx_contact_enabled and "physx_contact_active" in attrs:
            px = self._last_physx_contact
            attrs["physx_contact_active"].Set(bool(px.get("active", False)))
            attrs["physx_contact_force_max"].Set(float(px.get("force_norm_max", 0.0)))
            attrs["physx_contact_force_sum"].Set(float(px.get("force_norm_sum", 0.0)))
            attrs["physx_contact_pair_count"].Set(int(px.get("pair_count", 0)))
            attrs["physx_contact_sensor_count"].Set(int(px.get("sensor_count", 0)))

    def _ensure_metric_attrs(self):
        if self._metric_attrs:
            return self._metric_attrs
        output = self._curve if self._output_mode == "curve" else self._mesh
        if output is None:
            return {}
        prim = output.GetPrim()
        self._metric_attrs = {
            "point_count": prim.CreateAttribute("sofa:pointCount", Sdf.ValueTypeNames.Int),
            "bbox_min": prim.CreateAttribute("sofa:bboxMin", Sdf.ValueTypeNames.Float3),
            "bbox_max": prim.CreateAttribute("sofa:bboxMax", Sdf.ValueTypeNames.Float3),
            "extent": output.CreateExtentAttr(),
        }
        if self._output_mode == "curve":
            self._metric_attrs.update(
                {
                    "cable_point_count": prim.CreateAttribute("sofa:cablePointCount", Sdf.ValueTypeNames.Int),
                    "cable_length": prim.CreateAttribute("sofa:cableLength", Sdf.ValueTypeNames.Float),
                    "cable_endpoint": prim.CreateAttribute("sofa:cableEndpoint", Sdf.ValueTypeNames.Float3),
                }
            )
        if self._metrics_includes_state():
            self._metric_attrs.update(
                {
                    "step": prim.CreateAttribute("sofa:step", Sdf.ValueTypeNames.Int),
                    "pin_active": prim.CreateAttribute("sofa:pinActive", Sdf.ValueTypeNames.Bool),
                    "pin_count": prim.CreateAttribute("sofa:pinCount", Sdf.ValueTypeNames.Int),
                    "pin_indices": prim.CreateAttribute("sofa:pinIndices", Sdf.ValueTypeNames.IntArray),
                }
            )
        if self._metrics_includes_deformation():
            self._metric_attrs.update(
                {
                    "max_displacement": prim.CreateAttribute("sofa:maxDisplacement", Sdf.ValueTypeNames.Float),
                    "mean_displacement": prim.CreateAttribute("sofa:meanDisplacement", Sdf.ValueTypeNames.Float),
                }
            )
        if self._contact_enabled:
            self._metric_attrs.update(
                {
                    "contact_active": prim.CreateAttribute("sofa:contactActive", Sdf.ValueTypeNames.Bool),
                    "contact_count": prim.CreateAttribute("sofa:contactCount", Sdf.ValueTypeNames.Int),
                    "contact_force_norm": prim.CreateAttribute("sofa:contactForceNorm", Sdf.ValueTypeNames.Float),
                    "contact_max_penetration": prim.CreateAttribute("sofa:maxPenetration", Sdf.ValueTypeNames.Float),
                    "contact_clamped": prim.CreateAttribute("sofa:contactClamped", Sdf.ValueTypeNames.Bool),
                }
            )
        if self._physx_contact_enabled:
            self._metric_attrs.update(
                {
                    "physx_contact_active": prim.CreateAttribute("physx:contactActive", Sdf.ValueTypeNames.Bool),
                    "physx_contact_force_max": prim.CreateAttribute(
                        "physx:contactForceNormMax", Sdf.ValueTypeNames.Float
                    ),
                    "physx_contact_force_sum": prim.CreateAttribute(
                        "physx:contactForceNormSum", Sdf.ValueTypeNames.Float
                    ),
                    "physx_contact_pair_count": prim.CreateAttribute("physx:contactPairCount", Sdf.ValueTypeNames.Int),
                    "physx_contact_sensor_count": prim.CreateAttribute(
                        "physx:contactSensorCount", Sdf.ValueTypeNames.Int
                    ),
                }
            )
        return self._metric_attrs

    def _metrics_includes_state(self):
        return self._metrics_profile in ("state", "full")

    def _metrics_includes_deformation(self):
        return self._metrics_profile == "full"

    def _compute_displacement_metrics(self, positions):
        if self._rest_positions is None or self._rest_positions.shape != positions.shape:
            return 0.0, 0.0
        deltas = positions - self._rest_positions
        distances = (deltas * deltas).sum(axis=1) ** 0.5
        return float(distances.max()), float(distances.mean())

    def _compute_polyline_length(self, positions):
        if len(positions) < 2:
            return 0.0
        deltas = positions[1:] - positions[:-1]
        distances = (deltas * deltas).sum(axis=1) ** 0.5
        return float(distances.sum())

    def _log_perf_summary(self, force: bool = False):
        if not self._perf_samples:
            return
        if not force and self._step_count % self._perf_log_interval != 0:
            return

        count = len(self._perf_samples)

        def average(key: str) -> float:
            return sum(sample[key] for sample in self._perf_samples) / count

        point_count = self._perf_samples[-1]["point_count"]
        substeps = self._perf_samples[-1]["substeps"]
        message = (
            "[omni.sofa.bridge] perf "
            f"samples={count}, points={point_count}, substeps={substeps}, "
            f"step_ms_avg={average('step_ms'):.3f}, "
            f"step_server_ms_avg={average('step_server_ms'):.3f}, "
            f"step_ipc_ms_avg={average('step_ipc_ms'):.3f}, "
            f"pin_ms_avg={average('pin_ms'):.3f}, "
            f"pin_server_ms_avg={average('pin_server_ms'):.3f}, "
            f"positions_ipc_ms_avg={average('positions_ipc_ms'):.3f}, "
            f"positions_server_ms_avg={average('positions_server_ms'):.3f}, "
            f"points_prepare_ms_avg={average('points_prepare_ms'):.3f}, "
            f"points_write_ms_avg={average('points_write_ms'):.3f}, "
            f"usd_write_ms_avg={average('usd_write_ms'):.3f}, "
            f"metrics_write_ms_avg={average('metrics_write_ms'):.3f}"
        )
        carb.log_info(message)
        if self._print_perf:
            print(message, flush=True)
        self._perf_samples.clear()
