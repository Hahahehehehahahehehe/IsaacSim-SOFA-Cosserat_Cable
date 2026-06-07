import os
from pathlib import Path

from isaacsim import SimulationApp


_PROJECT_FALLBACK = Path(__file__).resolve().parent.parent
PROJECT_ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_PROJECT_FALLBACK))).expanduser().resolve()
EXT_PATH = PROJECT_ROOT / "extensions" / "omni.sofa.bridge"
MESH_PATH = os.environ.get("SOFA_BRIDGE_MESH_PATH", "/SOFA/BridgeMesh")
OUTPUT_MODE = os.environ.get("SOFA_BRIDGE_OUTPUT_MODE", "mesh").lower()
CURVE_PATH = os.environ.get("SOFA_BRIDGE_CURVE_PATH", "/SOFA/CableCurve")
OUTPUT_PATH = CURVE_PATH if OUTPUT_MODE == "curve" else MESH_PATH
EXPECTED_POINTS = int(os.environ.get("SOFA_BRIDGE_EXPECTED_POINTS", "4"))
EXPECTED_TRIANGLES = int(os.environ.get("SOFA_BRIDGE_EXPECTED_TRIANGLES", "4"))


def parse_robot_joint_schedule():
    """Optional multi-keyframe PhysX drives.

    Env ``SOFA_BRIDGE_ROBOT_JOINT_SCHEDULE``: ``frame:ENV_NAME`` pairs separated
    by ``;`` (semicolon). At each listed frame, ``set_robot_joint_positions`` is
    called with the **value** of environment variable ``ENV_NAME``, which must
    contain the same joint command string format as ``SOFA_BRIDGE_ROBOT_JOINT_POSITIONS``.

    When this env is non-empty, the single ``SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME`` /
    ``SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER`` path is skipped for duplicates at
    the same frame (schedule wins).
    """
    raw = os.environ.get("SOFA_BRIDGE_ROBOT_JOINT_SCHEDULE", "").strip()
    if not raw:
        return []
    schedule = []
    for part in raw.split(";"):
        part = part.strip()
        if not part:
            continue
        if ":" not in part:
            raise ValueError(
                "SOFA_BRIDGE_ROBOT_JOINT_SCHEDULE entries must be 'frame:ENV_NAME', "
                f"got {part!r}"
            )
        frame_text, env_name = part.split(":", 1)
        schedule.append((int(frame_text.strip()), env_name.strip()))
    return sorted(schedule, key=lambda item: item[0])


def parse_pin_driver_pose_schedule():
    raw = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_POSE_SCHEDULE", "").strip()
    if not raw:
        return []
    schedule = []
    for part in raw.split(";"):
        part = part.strip()
        if not part:
            continue
        if ":" not in part:
            raise ValueError(
                "SOFA_BRIDGE_PIN_DRIVER_POSE_SCHEDULE entries must be 'frame:ENV_NAME', "
                f"got {part!r}"
            )
        frame_text, env_name = part.split(":", 1)
        schedule.append((int(frame_text.strip()), env_name.strip()))
    return sorted(schedule, key=lambda item: item[0])


def main():
    app = SimulationApp({"headless": True})

    import omni.ext
    import omni.kit.app
    import omni.timeline
    import omni.usd

    manager = omni.kit.app.get_app().get_extension_manager()
    stage = omni.usd.get_context().get_stage()
    load_robot_usd_driver(stage, omni.usd.get_context(), app)
    set_robot_joint_positions(stage, "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS", "robot_joint_positions")
    create_test_robot_driver(stage)
    create_driver_prim(stage)
    create_demo_view(stage)
    create_demo_table(stage)
    manager.add_path(str(EXT_PATH), omni.ext.ExtensionPathType.DIRECT_PATH)

    enabled = manager.set_extension_enabled_immediate("omni.sofa.bridge", True)
    print(f"enabled={enabled}")

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    update_frame = int(os.environ.get("SOFA_BRIDGE_PIN_DRIVER_UPDATE_FRAME", "-1"))
    joint_update_frame = int(os.environ.get("SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME", str(update_frame)))
    verify_frames = int(os.environ.get("SOFA_BRIDGE_VERIFY_FRAMES", "20"))
    if verify_frames <= 0:
        raise ValueError("SOFA_BRIDGE_VERIFY_FRAMES must be positive")
    configure_animation_export(stage, verify_frames)
    joint_schedule = parse_robot_joint_schedule()
    schedule_frames = {f for f, _ in joint_schedule}
    pin_driver_pose_schedule = parse_pin_driver_pose_schedule()
    for frame in range(verify_frames):
        for sched_frame, env_name in joint_schedule:
            if frame == sched_frame:
                set_robot_joint_positions(stage, env_name, f"robot_joint_schedule_{env_name}_{frame}")
        for sched_frame, env_name in pin_driver_pose_schedule:
            if frame == sched_frame:
                set_pin_driver_pose_from_env(stage, env_name, f"pin_driver_pose_schedule_{env_name}_{frame}")
        if not joint_schedule and frame == joint_update_frame:
            set_robot_joint_positions(stage, "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER", "robot_joint_positions_updated")
        elif (
            joint_schedule
            and frame == joint_update_frame
            and frame not in schedule_frames
            and os.environ.get("SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER")
        ):
            set_robot_joint_positions(stage, "SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER", "robot_joint_positions_updated")
        if frame == update_frame:
            update_driver_prim(stage)
        app.update()
        record_animation_sample(stage, frame)

    if OUTPUT_MODE == "curve":
        verify_curve_output(stage)
        export_stage(stage)
        timeline.stop()
        post_stop_updates = int(os.environ.get("SOFA_BRIDGE_POST_STOP_UPDATES", "5"))
        for _ in range(max(0, post_stop_updates)):
            app.update()

        disabled = manager.set_extension_enabled_immediate("omni.sofa.bridge", False)
        print(f"disabled={disabled}")

        app.close()
        return

    prim = stage.GetPrimAtPath(MESH_PATH)
    points = prim.GetAttribute("points").Get() if prim.IsValid() else None
    face_counts = prim.GetAttribute("faceVertexCounts").Get() if prim.IsValid() else None
    face_indices = prim.GetAttribute("faceVertexIndices").Get() if prim.IsValid() else None
    metric_point_count = prim.GetAttribute("sofa:pointCount").Get() if prim.IsValid() else None
    metric_bbox_min = prim.GetAttribute("sofa:bboxMin").Get() if prim.IsValid() else None
    metric_bbox_max = prim.GetAttribute("sofa:bboxMax").Get() if prim.IsValid() else None
    metric_step = prim.GetAttribute("sofa:step").Get() if prim.IsValid() else None
    metric_max_displacement = prim.GetAttribute("sofa:maxDisplacement").Get() if prim.IsValid() else None
    metric_mean_displacement = prim.GetAttribute("sofa:meanDisplacement").Get() if prim.IsValid() else None
    metric_pin_active = prim.GetAttribute("sofa:pinActive").Get() if prim.IsValid() else None
    metric_pin_count = prim.GetAttribute("sofa:pinCount").Get() if prim.IsValid() else None
    metric_pin_indices = prim.GetAttribute("sofa:pinIndices").Get() if prim.IsValid() else None
    metric_contact_active = prim.GetAttribute("sofa:contactActive").Get() if prim.IsValid() else None
    metric_contact_count = prim.GetAttribute("sofa:contactCount").Get() if prim.IsValid() else None
    metric_contact_force_norm = prim.GetAttribute("sofa:contactForceNorm").Get() if prim.IsValid() else None
    metric_max_penetration = prim.GetAttribute("sofa:maxPenetration").Get() if prim.IsValid() else None
    metric_contact_clamped = prim.GetAttribute("sofa:contactClamped").Get() if prim.IsValid() else None
    metric_physx_contact_active = prim.GetAttribute("physx:contactActive").Get() if prim.IsValid() else None
    metric_physx_force_max = prim.GetAttribute("physx:contactForceNormMax").Get() if prim.IsValid() else None
    metric_physx_pair_count = prim.GetAttribute("physx:contactPairCount").Get() if prim.IsValid() else None
    print(f"mesh_valid={prim.IsValid()}")
    print(f"mesh_points_count={len(points) if points else 0}")
    print(f"mesh_points_sample={list(points[: min(3, len(points))]) if points else []}")
    print(f"mesh_face_counts_count={len(face_counts) if face_counts else 0}")
    print(f"mesh_face_indices_count={len(face_indices) if face_indices else 0}")
    print(f"mesh_face_indices_sample={list(face_indices[: min(12, len(face_indices))]) if face_indices else []}")
    print(f"mesh_sofa_point_count={metric_point_count}")
    print(f"mesh_sofa_bbox_min={metric_bbox_min}")
    print(f"mesh_sofa_bbox_max={metric_bbox_max}")
    print(f"mesh_sofa_step={metric_step}")
    print(f"mesh_sofa_max_displacement={metric_max_displacement}")
    print(f"mesh_sofa_mean_displacement={metric_mean_displacement}")
    print(f"mesh_sofa_pin_active={metric_pin_active}")
    print(f"mesh_sofa_pin_count={metric_pin_count}")
    print(f"mesh_sofa_pin_indices={list(metric_pin_indices) if metric_pin_indices else []}")
    print(f"mesh_sofa_contact_active={metric_contact_active}")
    print(f"mesh_sofa_contact_count={metric_contact_count}")
    print(f"mesh_sofa_contact_force_norm={metric_contact_force_norm}")
    print(f"mesh_sofa_max_penetration={metric_max_penetration}")
    print(f"mesh_sofa_contact_clamped={metric_contact_clamped}")
    print(f"mesh_physx_contact_active={metric_physx_contact_active}")
    print(f"mesh_physx_contact_force_norm_max={metric_physx_force_max}")
    print(f"mesh_physx_contact_pair_count={metric_physx_pair_count}")

    if not prim.IsValid():
        raise RuntimeError(f"Expected {MESH_PATH} to exist")
    if not points or len(points) != EXPECTED_POINTS:
        raise RuntimeError(f"Expected {MESH_PATH}.points to contain {EXPECTED_POINTS} points")
    if not face_counts or len(face_counts) != EXPECTED_TRIANGLES:
        raise RuntimeError(f"Expected {MESH_PATH}.faceVertexCounts to contain {EXPECTED_TRIANGLES} triangles")
    if not face_indices or len(face_indices) != EXPECTED_TRIANGLES * 3:
        raise RuntimeError(f"Expected {MESH_PATH}.faceVertexIndices to contain {EXPECTED_TRIANGLES * 3} indices")
    assert_expected_pin_points(points)
    assert_expected_point_distances(points)
    assert_expected_usd_metrics(
        metric_point_count,
        metric_bbox_min,
        metric_bbox_max,
        metric_step,
        metric_max_displacement,
        metric_mean_displacement,
        metric_pin_active,
        metric_pin_count,
        metric_pin_indices,
        metric_contact_active,
        metric_contact_count,
        metric_contact_force_norm,
        metric_max_penetration,
        metric_contact_clamped,
    )
    export_stage(stage)

    timeline.stop()
    post_stop_updates = int(os.environ.get("SOFA_BRIDGE_POST_STOP_UPDATES", "5"))
    for _ in range(max(0, post_stop_updates)):
        app.update()

    disabled = manager.set_extension_enabled_immediate("omni.sofa.bridge", False)
    print(f"disabled={disabled}")

    app.close()


def export_stage(stage):
    value = os.environ.get("SOFA_BRIDGE_EXPORT_STAGE")
    if not value:
        return

    export_path = Path(value)
    if not export_path.is_absolute():
        export_path = PROJECT_ROOT / export_path
    export_path.parent.mkdir(parents=True, exist_ok=True)
    if not stage.GetRootLayer().Export(str(export_path)):
        raise RuntimeError(f"Failed to export USD stage to {export_path}")
    print(f"exported_stage={export_path}")


def should_export_animation():
    return os.environ.get("SOFA_BRIDGE_EXPORT_ANIMATION", "0").lower() in ("1", "true", "yes", "on")


def configure_animation_export(stage, verify_frames):
    if not should_export_animation():
        return

    fps = float(os.environ.get("SOFA_BRIDGE_EXPORT_ANIMATION_FPS", "24"))
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(verify_frames - 1)
    stage.SetTimeCodesPerSecond(fps)
    stage.SetFramesPerSecond(fps)
    print(f"animation_export=start=0,end={verify_frames - 1},fps={fps}")


def record_animation_sample(stage, frame):
    if not should_export_animation():
        return

    prim = stage.GetPrimAtPath(OUTPUT_PATH)
    if not prim.IsValid():
        return
    points_attr = prim.GetAttribute("points")
    points = points_attr.Get() if points_attr else None
    if points:
        points_attr.Set(points, frame)
    record_xform_animation_samples(stage, frame)


def verify_curve_output(stage):
    from pxr import Gf, Usd, UsdGeom

    prim = stage.GetPrimAtPath(CURVE_PATH)
    points = prim.GetAttribute("points").Get() if prim.IsValid() else None
    vertex_counts = prim.GetAttribute("curveVertexCounts").Get() if prim.IsValid() else None
    widths = prim.GetAttribute("widths").Get() if prim.IsValid() else None
    cable_point_count = prim.GetAttribute("sofa:cablePointCount").Get() if prim.IsValid() else None
    cable_length = prim.GetAttribute("sofa:cableLength").Get() if prim.IsValid() else None
    cable_endpoint = prim.GetAttribute("sofa:cableEndpoint").Get() if prim.IsValid() else None
    metric_step = prim.GetAttribute("sofa:step").Get() if prim.IsValid() else None

    print(f"curve_valid={prim.IsValid()}")
    print(f"curve_points_count={len(points) if points else 0}")
    print(f"curve_points_sample={list(points[: min(3, len(points))]) if points else []}")
    print(f"curve_vertex_counts={list(vertex_counts) if vertex_counts else []}")
    print(f"curve_widths_count={len(widths) if widths else 0}")
    print(f"curve_sofa_cable_point_count={cable_point_count}")
    print(f"curve_sofa_cable_length={cable_length}")
    print(f"curve_sofa_cable_endpoint={cable_endpoint}")
    print(f"curve_sofa_step={metric_step}")

    curve_metrics = {}
    if points and len(points) >= 3:
        first = Gf.Vec3d(points[0])
        mid = Gf.Vec3d(points[len(points) // 2])
        last = Gf.Vec3d(points[-1])
        chord = last - first
        chord_length = chord.GetLength()
        start_anchor_distance = first.GetLength()
        if chord_length > 1e-9:
            offset = mid - first
            cross = Gf.Vec3d(
                offset[1] * chord[2] - offset[2] * chord[1],
                offset[2] * chord[0] - offset[0] * chord[2],
                offset[0] * chord[1] - offset[1] * chord[0],
            )
            mid_bend = cross.GetLength() / chord_length
        else:
            mid_bend = 0.0
        curve_metrics.update(
            {
                "start_anchor_distance": start_anchor_distance,
                "mid_bend": mid_bend,
                "chord_length": chord_length,
            }
        )
        print(f"curve_start_anchor_distance={start_anchor_distance}")
        print(f"curve_mid_bend={mid_bend}")
        print(f"curve_chord_length={chord_length}")

        midpoint_paths = [part.strip() for part in os.environ.get("SOFA_BRIDGE_PIN_DRIVER_MIDPOINT_PATHS", "").split(";") if part.strip()]
        if len(midpoint_paths) >= 2:
            midpoint = Gf.Vec3d(0.0)
            valid_midpoint = True
            for path in midpoint_paths:
                prim = stage.GetPrimAtPath(path)
                if not prim.IsValid():
                    valid_midpoint = False
                    break
                midpoint += UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            if valid_midpoint:
                midpoint /= len(midpoint_paths)
                tip_driver_distance = (last - midpoint).GetLength()
                curve_metrics["tip_driver_distance"] = tip_driver_distance
                print(f"curve_tip_driver_distance={tip_driver_distance}")
        driver_path = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_PATH")
        if "tip_driver_distance" not in curve_metrics and driver_path:
            driver_prim = stage.GetPrimAtPath(driver_path)
            if driver_prim.IsValid():
                driver_world = UsdGeom.Xformable(driver_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                driver_translation = driver_world.ExtractTranslation()
                tip_driver_distance = (last - Gf.Vec3d(driver_translation)).GetLength()
                curve_metrics["tip_driver_distance"] = tip_driver_distance
                print(f"curve_tip_driver_distance={tip_driver_distance}")

    if not prim.IsValid():
        raise RuntimeError(f"Expected {CURVE_PATH} to exist")
    if not points or len(points) != EXPECTED_POINTS:
        raise RuntimeError(f"Expected {CURVE_PATH}.points to contain {EXPECTED_POINTS} points")
    if not vertex_counts or list(vertex_counts) != [EXPECTED_POINTS]:
        raise RuntimeError(f"Expected {CURVE_PATH}.curveVertexCounts to be [{EXPECTED_POINTS}], got {vertex_counts}")
    if not widths or len(widths) != EXPECTED_POINTS:
        raise RuntimeError(f"Expected {CURVE_PATH}.widths to contain {EXPECTED_POINTS} widths")
    expected_metric_count = os.environ.get("SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT")
    if expected_metric_count and cable_point_count != int(expected_metric_count):
        raise RuntimeError(f"Expected sofa:cablePointCount={expected_metric_count}, got {cable_point_count}")
    expected_min_length = os.environ.get("SOFA_BRIDGE_EXPECTED_MIN_CABLE_LENGTH")
    if expected_min_length and (cable_length is None or float(cable_length) < float(expected_min_length)):
        raise RuntimeError(f"Expected sofa:cableLength>={expected_min_length}, got {cable_length}")
    expected_anchor_max = os.environ.get("SOFA_BRIDGE_EXPECTED_START_ANCHOR_MAX_DISTANCE")
    if expected_anchor_max and curve_metrics.get("start_anchor_distance", 0.0) > float(expected_anchor_max):
        raise RuntimeError(
            "Expected anchored curve start distance <= "
            f"{expected_anchor_max}, got {curve_metrics.get('start_anchor_distance')}"
        )
    expected_min_mid_bend = os.environ.get("SOFA_BRIDGE_EXPECTED_MIN_MID_BEND")
    if expected_min_mid_bend and curve_metrics.get("mid_bend", 0.0) < float(expected_min_mid_bend):
        raise RuntimeError(f"Expected curve mid bend >= {expected_min_mid_bend}, got {curve_metrics.get('mid_bend')}")
    expected_max_tip_driver_distance = os.environ.get("SOFA_BRIDGE_EXPECTED_MAX_TIP_DRIVER_DISTANCE")
    if expected_max_tip_driver_distance and curve_metrics.get("tip_driver_distance", float("inf")) > float(
        expected_max_tip_driver_distance
    ):
        raise RuntimeError(
            "Expected curve tip driver distance <= "
            f"{expected_max_tip_driver_distance}, got {curve_metrics.get('tip_driver_distance')}"
        )


def record_xform_animation_samples(stage, frame):
    if os.environ.get("SOFA_BRIDGE_EXPORT_ANIMATION_XFORMS", "0").lower() not in ("1", "true", "yes", "on"):
        return

    from pxr import Sdf, Usd, UsdGeom

    root_path = os.environ.get("SOFA_BRIDGE_EXPORT_ANIMATION_XFORM_ROOT", "/World/FactoryFranka")
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        return

    for prim in Usd.PrimRange(root):
        xformable = UsdGeom.Xformable(prim)
        if not xformable:
            continue
        for op in xformable.GetOrderedXformOps():
            attr = prim.GetAttribute(op.GetOpName())
            if not attr or attr.GetTypeName() == Sdf.ValueTypeNames.TokenArray:
                continue
            value = op.Get()
            if value is not None:
                op.Set(value, frame)


def create_demo_view(stage):
    if os.environ.get("SOFA_BRIDGE_CREATE_DEMO_VIEW", "0").lower() not in ("1", "true", "yes", "on"):
        return

    from pxr import Gf, Sdf, UsdGeom, UsdLux

    camera_path = os.environ.get("SOFA_BRIDGE_DEMO_CAMERA_PATH", "/World/DemoCamera")
    light_path = os.environ.get("SOFA_BRIDGE_DEMO_LIGHT_PATH", "/World/DemoKeyLight")

    camera = UsdGeom.Camera.Define(stage, Sdf.Path(camera_path))
    camera.CreateFocalLengthAttr(float(os.environ.get("SOFA_BRIDGE_DEMO_CAMERA_FOCAL_LENGTH", "28")))
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 1000.0))
    camera_xform = UsdGeom.Xformable(camera.GetPrim())
    camera_xform.ClearXformOpOrder()
    camera_xform.AddTranslateOp().Set(
        Gf.Vec3d(*parse_vec3_env("SOFA_BRIDGE_DEMO_CAMERA_TRANSLATION", "2.2 -2.4 1.4"))
    )
    camera_xform.AddRotateXYZOp().Set(
        Gf.Vec3f(*parse_vec3_env("SOFA_BRIDGE_DEMO_CAMERA_ROTATION_DEG", "60 0 42"))
    )

    light = UsdLux.DistantLight.Define(stage, Sdf.Path(light_path))
    light.CreateIntensityAttr(float(os.environ.get("SOFA_BRIDGE_DEMO_LIGHT_INTENSITY", "600")))
    light.CreateAngleAttr(float(os.environ.get("SOFA_BRIDGE_DEMO_LIGHT_ANGLE", "0.35")))
    light_xform = UsdGeom.Xformable(light.GetPrim())
    light_xform.ClearXformOpOrder()
    light_xform.AddRotateXYZOp().Set(
        Gf.Vec3f(*parse_vec3_env("SOFA_BRIDGE_DEMO_LIGHT_ROTATION_DEG", "-45 0 35"))
    )
    print(f"demo_view_camera={camera_path}, demo_view_light={light_path}")


def create_demo_table(stage):
    """Optional PhysX kinematic slab under the soft block (visual + collider)."""
    if os.environ.get("SOFA_BRIDGE_DEMO_TABLE_ENABLE", "0").lower() not in ("1", "true", "yes", "on"):
        return

    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    root_path = Sdf.Path(os.environ.get("SOFA_BRIDGE_DEMO_TABLE_XFORM_PATH", "/World/DemoTable"))
    tx, ty, tz = parse_vec3_env(
        "SOFA_BRIDGE_DEMO_TABLE_TRANSLATION",
        "0.72 0.38 0.155",
    )
    sx, sy, sz = parse_vec3_env(
        "SOFA_BRIDGE_DEMO_TABLE_SCALE",
        "1.5 1.0 0.05",
    )
    UsdGeom.Xform.Define(stage, root_path)
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(root_path))
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(tx, ty, tz))
    xf.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))

    cube_path = root_path.AppendChild("CollisionCube")
    cube = UsdGeom.Cube.Define(stage, cube_path)
    cube.CreateSizeAttr(1.0)
    prim = cube.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)

    rb = UsdPhysics.RigidBodyAPI.Apply(stage.GetPrimAtPath(root_path))
    rb.CreateRigidBodyEnabledAttr(True)
    rb.CreateKinematicEnabledAttr(True)

    print(f"demo_table={root_path}, translation=({tx},{ty},{tz}), scale=({sx},{sy},{sz})")


def create_driver_prim(stage):
    path = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_PATH")
    if not path or not should_write_driver_pose():
        return

    set_driver_prim_pose(
        stage,
        path,
        parse_vec3_env("SOFA_BRIDGE_PIN_DRIVER_TRANSLATION", "0 0 0"),
        parse_vec3_env("SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG", "0 0 0"),
        "pin_driver_prim",
    )


def load_robot_usd_driver(stage, usd_context, app):
    from pxr import Sdf, UsdGeom

    robot_usd = resolve_robot_usd_path()
    if not robot_usd:
        return

    robot_prim_path = os.environ.get("SOFA_BRIDGE_ROBOT_PRIM_PATH", "/World/Robot")
    driver_link_path = os.environ.get("SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH")
    if not driver_link_path:
        raise ValueError("SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH must be set when SOFA_BRIDGE_ROBOT_USD is set")

    robot_prim = UsdGeom.Xform.Define(stage, Sdf.Path(robot_prim_path)).GetPrim()
    robot_prim.GetReferences().AddReference(robot_usd)
    driver_prim = wait_for_robot_driver_prim(stage, usd_context, app, driver_link_path)
    if not driver_prim.IsValid():
        raise RuntimeError(f"Robot driver link prim not found: {driver_link_path}")

    if os.environ.get("SOFA_BRIDGE_ROBOT_DRIVER_KINEMATIC", "0").lower() in ("1", "true", "yes", "on"):
        from pxr import UsdPhysics

        rigid_body = UsdPhysics.RigidBodyAPI.Apply(driver_prim)
        rigid_body.CreateKinematicEnabledAttr(True)

    apply_gripper_physx_friction_materials(stage, usd_context, app)

    os.environ.setdefault("SOFA_BRIDGE_PIN_DRIVER_PATH", driver_link_path)
    print(f"robot_usd_reference={robot_usd}, robot_prim={robot_prim_path}, driver_link={driver_link_path}")


def apply_gripper_physx_friction_materials(stage, usd_context, app):
    """Bind a USD Physics material (static/dynamic friction) to gripper mesh colliders.

    Isaac / PhysX uses ``physics:material`` on collider prims (see Isaac Sim physics fundamentals).

    Environment:
      SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_ENABLE: 1/true/on to apply (default off).
      SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_PARENT_PATHS: semicolon list of link roots to traverse
        (default: Factory Franka left/right finger links under SOFA_BRIDGE_ROBOT_PRIM_PATH).
      SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_MATERIAL_PATH: prim path for the Material (default /World/GripperFrictionMaterial).
      SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_STATIC / _DYNAMIC / _RESTITUTION: float coefficients.
    """
    flag = os.environ.get("SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_ENABLE", "0").lower()
    if flag not in ("1", "true", "yes", "on"):
        return

    from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    wait_for_stage_loading(usd_context, app)

    robot_root = os.environ.get("SOFA_BRIDGE_ROBOT_PRIM_PATH", "/World/Robot").rstrip("/")
    default_fingers = f"{robot_root}/panda_leftfinger;{robot_root}/panda_rightfinger"
    parent_paths = [
        p.strip()
        for p in os.environ.get("SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_PARENT_PATHS", default_fingers).split(";")
        if p.strip()
    ]
    material_path = Sdf.Path(
        os.environ.get("SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_MATERIAL_PATH", "/World/GripperFrictionMaterial")
    )
    static_mu = float(os.environ.get("SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_STATIC", "0.5"))
    dynamic_mu = float(os.environ.get("SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_DYNAMIC", "0.5"))
    restitution = float(os.environ.get("SOFA_BRIDGE_PHYSX_GRIPPER_FRICTION_RESTITUTION", "0.0"))

    parent_prim_path = material_path.GetParentPath()
    ps = str(parent_prim_path)
    if ps not in ("", "/") and not stage.GetPrimAtPath(parent_prim_path).IsValid():
        UsdGeom.Xform.Define(stage, parent_prim_path)

    mat_prim = stage.DefinePrim(material_path, "Material")
    mat_api = UsdPhysics.MaterialAPI.Apply(mat_prim)
    PhysxSchema.PhysxMaterialAPI.Apply(mat_prim)
    sf = mat_api.GetStaticFrictionAttr()
    if not sf:
        sf = mat_api.CreateStaticFrictionAttr(static_mu)
    sf.Set(static_mu)
    df = mat_api.GetDynamicFrictionAttr()
    if not df:
        df = mat_api.CreateDynamicFrictionAttr(dynamic_mu)
    df.Set(dynamic_mu)
    ra = mat_api.GetRestitutionAttr()
    if not ra:
        ra = mat_api.CreateRestitutionAttr(restitution)
    ra.Set(restitution)

    bound = 0
    for root_str in parent_paths:
        root = stage.GetPrimAtPath(Sdf.Path(root_str))
        if not root.IsValid():
            print(f"gripper_friction_skip_missing_root={root_str}")
            continue
        for prim in Usd.PrimRange(root):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            rel = prim.GetRelationship("physics:material")
            if not rel:
                rel = prim.CreateRelationship("physics:material")
            rel.SetTargets([material_path])
            bound += 1

    print(
        f"gripper_physx_friction_material={material_path}, "
        f"static={static_mu}, dynamic={dynamic_mu}, restitution={restitution}, colliders_bound={bound}"
    )


def resolve_robot_usd_path():
    robot_usd = os.environ.get("SOFA_BRIDGE_ROBOT_USD")
    if not robot_usd:
        return None
    if robot_usd.startswith("/Isaac/"):
        from isaacsim.storage.native import get_assets_root_path

        return get_assets_root_path() + robot_usd
    return robot_usd


def wait_for_stage_loading(usd_context, app):
    max_updates = int(os.environ.get("SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES", "120"))
    for _ in range(max_updates):
        status = usd_context.get_stage_loading_status()
        if status[2] <= 0:
            return
        app.update()
    raise TimeoutError("Timed out waiting for USD stage loading to finish")


def wait_for_robot_driver_prim(stage, usd_context, app, driver_link_path):
    max_updates = int(os.environ.get("SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES", "120"))
    driver_prim = stage.GetPrimAtPath(driver_link_path)
    for _ in range(max_updates):
        if driver_prim.IsValid():
            return driver_prim
        app.update()
        driver_prim = stage.GetPrimAtPath(driver_link_path)

    status = usd_context.get_stage_loading_status()
    raise TimeoutError(
        f"Timed out waiting for robot driver link prim {driver_link_path}; stage_loading_status={status}"
    )


def create_test_robot_driver(stage):
    if os.environ.get("SOFA_BRIDGE_CREATE_TEST_ROBOT", "0").lower() not in ("1", "true", "yes", "on"):
        return

    from pxr import Sdf, UsdGeom, UsdPhysics

    robot_path = os.environ.get("SOFA_BRIDGE_TEST_ROBOT_PATH", "/World/TestRobot")
    base_link_path = os.environ.get("SOFA_BRIDGE_TEST_ROBOT_BASE_LINK_PATH", f"{robot_path}/base_link")
    ee_link_path = os.environ.get("SOFA_BRIDGE_TEST_ROBOT_EE_LINK_PATH", f"{robot_path}/ee_link")
    os.environ.setdefault("SOFA_BRIDGE_PIN_DRIVER_PATH", ee_link_path)

    robot = UsdGeom.Xform.Define(stage, Sdf.Path(robot_path))
    base_link = UsdGeom.Xform.Define(stage, Sdf.Path(base_link_path))
    ee_link = UsdGeom.Xform.Define(stage, Sdf.Path(ee_link_path))
    UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())
    base_rigid_body = UsdPhysics.RigidBodyAPI.Apply(base_link.GetPrim())
    ee_rigid_body = UsdPhysics.RigidBodyAPI.Apply(ee_link.GetPrim())
    base_rigid_body.CreateKinematicEnabledAttr(True)
    ee_rigid_body.CreateKinematicEnabledAttr(True)
    print(f"test_robot_prim={robot_path}, base_link={base_link_path}, ee_link={ee_link_path}")


def set_robot_joint_positions(stage, env_name, label):
    value = os.environ.get(env_name)
    if not value:
        return

    from pxr import PhysxSchema, UsdPhysics

    state_each_update = os.environ.get("SOFA_BRIDGE_ROBOT_JOINT_STATE_EACH_UPDATE", "1").lower() in (
        "1",
        "true",
        "yes",
        "on",
    )
    write_joint_state = state_each_update or label == "robot_joint_positions"
    resolved = []
    for item in value.split(";"):
        item = item.strip()
        if not item:
            continue
        joint_text, position_text = item.split(":", 1)
        joint_path = resolve_robot_joint_path(joint_text.strip())
        joint_prim = stage.GetPrimAtPath(joint_path)
        if not joint_prim.IsValid():
            raise RuntimeError(f"Robot joint prim not found: {joint_path}")

        if joint_prim.IsA(UsdPhysics.RevoluteJoint):
            drive_type = "angular"
        elif joint_prim.IsA(UsdPhysics.PrismaticJoint):
            drive_type = "linear"
        else:
            raise RuntimeError(f"Robot joint prim is not revolute/prismatic: {joint_path}")

        position = float(position_text)
        if write_joint_state:
            state_api = PhysxSchema.JointStateAPI.Get(joint_prim, drive_type)
            if not state_api:
                state_api = PhysxSchema.JointStateAPI.Apply(joint_prim, drive_type)
            state_api.CreatePositionAttr(position).Set(position)
            state_api.CreateVelocityAttr(0.0).Set(0.0)

        target_attr = joint_prim.GetAttribute(f"drive:{drive_type}:physics:targetPosition")
        if target_attr:
            target_attr.Set(position)

        resolved.append((str(joint_path), position))

    print(f"{label}={resolved}")


def resolve_robot_joint_path(joint_text):
    if joint_text.startswith("/"):
        return joint_text
    robot_prim_path = os.environ.get("SOFA_BRIDGE_ROBOT_PRIM_PATH", "/World/Robot")
    return f"{robot_prim_path}/joints/{joint_text}"


def update_driver_prim(stage):
    path = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_PATH")
    if not path or not should_write_driver_pose():
        return

    translation = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER")
    rotation_deg = os.environ.get("SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER")
    if not translation and not rotation_deg:
        return

    set_driver_prim_pose(
        stage,
        path,
        parse_vec3_env("SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER", os.environ.get("SOFA_BRIDGE_PIN_DRIVER_TRANSLATION", "0 0 0")),
        parse_vec3_env("SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER", os.environ.get("SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG", "0 0 0")),
        "pin_driver_prim_updated",
    )


def set_pin_driver_pose_from_env(stage, env_name, label):
    value = os.environ.get(env_name)
    if not value:
        return
    parts = value.replace(",", " ").split()
    if len(parts) not in (3, 6):
        raise ValueError(f"{env_name} must contain 'x y z' or 'x y z rx ry rz'")
    translation = tuple(float(part) for part in parts[:3])
    rotation = tuple(float(part) for part in parts[3:6]) if len(parts) == 6 else (0.0, 0.0, 0.0)
    set_driver_prim_pose(stage, os.environ["SOFA_BRIDGE_PIN_DRIVER_PATH"], translation, rotation, label)


def should_write_driver_pose():
    if os.environ.get("SOFA_BRIDGE_WRITE_DRIVER_POSE", "0").lower() in ("1", "true", "yes", "on"):
        return True
    return (
        "SOFA_BRIDGE_PIN_DRIVER_TRANSLATION" in os.environ
        or "SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG" in os.environ
        or "SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER" in os.environ
        or "SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER" in os.environ
    )


def set_driver_prim_pose(stage, path, translation, rotation_deg, label):
    from pxr import Gf, Sdf, UsdGeom

    xform = UsdGeom.Xform.Define(stage, Sdf.Path(path))
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*translation))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*rotation_deg))
    print(f"{label}={path}, translation={translation}, rotation_deg={rotation_deg}")


def parse_vec3_env(name, default):
    value = os.environ.get(name, default)
    parts = value.replace(",", " ").split()
    if len(parts) != 3:
        raise ValueError(f"{name} must contain three numeric values")
    return tuple(float(part) for part in parts)


def assert_expected_pin_points(points):
    value = os.environ.get("SOFA_BRIDGE_EXPECTED_PIN_POINTS")
    if not value:
        return

    tolerance = float(os.environ.get("SOFA_BRIDGE_EXPECTED_PIN_TOLERANCE", "0.0001"))
    mismatches = []
    for item in value.split(";"):
        item = item.strip()
        if not item:
            continue
        index_text, position_text = item.split(":", 1)
        index = int(index_text)
        expected = tuple(float(part) for part in position_text.replace(",", " ").split())
        if len(expected) != 3:
            raise ValueError("SOFA_BRIDGE_EXPECTED_PIN_POINTS entries must be 'index:x y z'")
        actual = points[index]
        deltas = [abs(float(actual[axis]) - expected[axis]) for axis in range(3)]
        if any(delta > tolerance for delta in deltas):
            mismatches.append(f"point {index}: expected {expected}, got {actual}")
            continue
        print(f"expected_pin_point_{index}={actual}")

    if mismatches:
        raise RuntimeError("Expected pin point mismatches: " + "; ".join(mismatches))


def assert_expected_point_distances(points):
    value = os.environ.get("SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM")
    if not value:
        return

    mismatches = []
    for item in value.split(";"):
        item = item.strip()
        if not item:
            continue
        index_text, reference_text, min_distance_text = item.split(":", 2)
        index = int(index_text)
        reference = tuple(float(part) for part in reference_text.replace(",", " ").split())
        if len(reference) != 3:
            raise ValueError("SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM entries must be 'index:x y z:min_distance'")

        actual = points[index]
        deltas = [float(actual[axis]) - reference[axis] for axis in range(3)]
        distance = sum(delta * delta for delta in deltas) ** 0.5
        min_distance = float(min_distance_text)
        if distance < min_distance:
            mismatches.append(f"point {index}: expected distance >= {min_distance} from {reference}, got {distance}")
            continue
        print(f"expected_point_distance_{index}={distance}")

    if mismatches:
        raise RuntimeError("Expected point distance mismatches: " + "; ".join(mismatches))


def assert_expected_usd_metrics(
    point_count,
    bbox_min,
    bbox_max,
    step,
    max_displacement,
    mean_displacement,
    pin_active,
    pin_count,
    pin_indices,
    contact_active,
    contact_count,
    contact_force_norm,
    max_penetration,
    contact_clamped,
):
    expected_count = os.environ.get("SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT")
    if expected_count and point_count != int(expected_count):
        raise RuntimeError(f"Expected sofa:pointCount={expected_count}, got {point_count}")

    tolerance = float(os.environ.get("SOFA_BRIDGE_EXPECTED_METRIC_TOLERANCE", "0.0001"))
    assert_expected_vec3_metric("SOFA_BRIDGE_EXPECTED_BBOX_MIN", "sofa:bboxMin", bbox_min, tolerance)
    assert_expected_vec3_metric("SOFA_BRIDGE_EXPECTED_BBOX_MAX", "sofa:bboxMax", bbox_max, tolerance)
    assert_expected_int_metric("SOFA_BRIDGE_EXPECTED_METRIC_STEP", "sofa:step", step)
    assert_expected_float_metric("SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT", "sofa:maxDisplacement", max_displacement, tolerance)
    assert_expected_float_metric("SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT", "sofa:meanDisplacement", mean_displacement, tolerance)
    assert_expected_float_lower_bound(
        "SOFA_BRIDGE_EXPECTED_MIN_MAX_DISPLACEMENT",
        "sofa:maxDisplacement",
        max_displacement,
    )
    assert_expected_float_lower_bound(
        "SOFA_BRIDGE_EXPECTED_MIN_MEAN_DISPLACEMENT",
        "sofa:meanDisplacement",
        mean_displacement,
    )
    assert_expected_bool_metric("SOFA_BRIDGE_EXPECTED_PIN_ACTIVE", "sofa:pinActive", pin_active)
    assert_expected_int_metric("SOFA_BRIDGE_EXPECTED_PIN_COUNT", "sofa:pinCount", pin_count)
    assert_expected_int_array_metric("SOFA_BRIDGE_EXPECTED_PIN_INDICES", "sofa:pinIndices", pin_indices)
    assert_expected_bool_metric("SOFA_BRIDGE_EXPECTED_CONTACT_ACTIVE", "sofa:contactActive", contact_active)
    assert_expected_int_metric("SOFA_BRIDGE_EXPECTED_CONTACT_COUNT", "sofa:contactCount", contact_count)
    assert_expected_float_lower_bound(
        "SOFA_BRIDGE_EXPECTED_MIN_CONTACT_FORCE_NORM",
        "sofa:contactForceNorm",
        contact_force_norm,
    )
    assert_expected_float_lower_bound(
        "SOFA_BRIDGE_EXPECTED_MIN_MAX_PENETRATION",
        "sofa:maxPenetration",
        max_penetration,
    )
    assert_expected_bool_metric("SOFA_BRIDGE_EXPECTED_CONTACT_CLAMPED", "sofa:contactClamped", contact_clamped)


def assert_expected_vec3_metric(env_name, metric_name, actual, tolerance):
    value = os.environ.get(env_name)
    if not value:
        return
    if actual is None:
        raise RuntimeError(f"Expected {metric_name} to exist")

    expected = tuple(float(part) for part in value.replace(",", " ").split())
    if len(expected) != 3:
        raise ValueError(f"{env_name} must contain three numeric values")
    deltas = [abs(float(actual[axis]) - expected[axis]) for axis in range(3)]
    if any(delta > tolerance for delta in deltas):
        raise RuntimeError(f"Expected {metric_name}={expected}, got {actual}")
    print(f"expected_{metric_name.replace(':', '_')}={actual}")


def assert_expected_float_metric(env_name, metric_name, actual, tolerance):
    value = os.environ.get(env_name)
    if not value:
        return
    if actual is None:
        raise RuntimeError(f"Expected {metric_name} to exist")
    expected = float(value)
    if abs(float(actual) - expected) > tolerance:
        raise RuntimeError(f"Expected {metric_name}={expected}, got {actual}")
    print(f"expected_{metric_name.replace(':', '_')}={actual}")


def assert_expected_float_lower_bound(env_name, metric_name, actual):
    value = os.environ.get(env_name)
    if not value:
        return
    if actual is None:
        raise RuntimeError(f"Expected {metric_name} to exist")
    expected_min = float(value)
    if float(actual) < expected_min:
        raise RuntimeError(f"Expected {metric_name}>={expected_min}, got {actual}")
    print(f"expected_min_{metric_name.replace(':', '_')}={actual}")


def assert_expected_int_metric(env_name, metric_name, actual):
    value = os.environ.get(env_name)
    if not value:
        return
    if actual is None:
        raise RuntimeError(f"Expected {metric_name} to exist")
    expected = int(value)
    if int(actual) != expected:
        raise RuntimeError(f"Expected {metric_name}={expected}, got {actual}")
    print(f"expected_{metric_name.replace(':', '_')}={actual}")


def assert_expected_bool_metric(env_name, metric_name, actual):
    value = os.environ.get(env_name)
    if not value:
        return
    if actual is None:
        raise RuntimeError(f"Expected {metric_name} to exist")
    expected = value.lower() in ("1", "true", "yes", "on")
    if bool(actual) != expected:
        raise RuntimeError(f"Expected {metric_name}={expected}, got {actual}")
    print(f"expected_{metric_name.replace(':', '_')}={actual}")


def assert_expected_int_array_metric(env_name, metric_name, actual):
    value = os.environ.get(env_name)
    if not value:
        return
    if actual is None:
        raise RuntimeError(f"Expected {metric_name} to exist")
    expected = [int(part) for part in value.replace(",", " ").split()]
    actual_list = [int(item) for item in actual]
    if actual_list != expected:
        raise RuntimeError(f"Expected {metric_name}={expected}, got {actual_list}")
    print(f"expected_{metric_name.replace(':', '_')}={actual_list}")


if __name__ == "__main__":
    main()
