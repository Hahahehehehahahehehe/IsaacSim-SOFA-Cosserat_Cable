"""Isaac PhysX gripper contact via Contact Sensor prims (optional, lazy-imported)."""

from __future__ import annotations

import carb
from pxr import Gf, PhysxSchema, Usd


def acquire_contact_sensor_interface():
    try:
        from isaacsim.sensors.physics import _sensor

        return _sensor.acquire_contact_sensor_interface()
    except Exception as exc:
        carb.log_warn(f"[omni.sofa.bridge] PhysX contact sensor interface unavailable: {exc}")
        return None


def parse_parent_path_list(value: str | None) -> list[str]:
    if not value:
        return []
    return [part.strip() for part in value.split(";") if part.strip()]


def ensure_contact_report_api(stage: Usd.Stage, parent_path: str) -> bool:
    prim = stage.GetPrimAtPath(parent_path)
    if not prim.IsValid():
        return False
    api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
    if not api.GetThresholdAttr().IsValid():
        api.CreateThresholdAttr(0.0)
    else:
        api.GetThresholdAttr().Set(0.0)
    return True


def ensure_contact_sensors_under_parents(
    stage: Usd.Stage, parent_paths: list[str], sensor_basename: str
) -> list[str]:
    """Create Isaac Contact Sensor children; returns sensor prim paths to poll each physics step."""
    try:
        import omni.kit.commands
    except Exception as exc:
        carb.log_warn(f"[omni.sofa.bridge] omni.kit.commands unavailable for PhysX sensors: {exc}")
        return []

    sensor_paths: list[str] = []
    for parent in parent_paths:
        parent = parent.rstrip("/")
        if not ensure_contact_report_api(stage, parent):
            carb.log_warn(f"[omni.sofa.bridge] PhysX contact parent missing: {parent}")
            continue
        expected_path = f"{parent}/{sensor_basename.lstrip('/')}"
        if stage.GetPrimAtPath(expected_path).IsValid():
            sensor_paths.append(expected_path)
            continue
        try:
            result = omni.kit.commands.execute(
                "IsaacSensorCreateContactSensor",
                path=f"/{sensor_basename.lstrip('/')}",
                parent=parent,
                min_threshold=0.0001,
                max_threshold=1_000_000.0,
                color=Gf.Vec4f(1.0, 1.0, 1.0, 1.0),
                radius=-1.0,
                sensor_period=-1.0,
                translation=Gf.Vec3d(0.0, 0.0, 0.0),
            )
        except Exception as exc:
            carb.log_warn(
                f"[omni.sofa.bridge] IsaacSensorCreateContactSensor failed for {parent}: {exc}"
            )
            continue
        prim_wrap = None
        if isinstance(result, tuple):
            if len(result) >= 2 and not result[0]:
                carb.log_warn(f"[omni.sofa.bridge] Contact sensor command failed under {parent}")
                continue
            prim_wrap = result[-1] if result else None
        else:
            prim_wrap = result
        if prim_wrap is None:
            carb.log_warn(f"[omni.sofa.bridge] Contact sensor not created under {parent}")
            continue
        prim = prim_wrap.GetPrim() if hasattr(prim_wrap, "GetPrim") else prim_wrap
        if not prim.IsValid():
            carb.log_warn(f"[omni.sofa.bridge] Contact sensor prim invalid under {parent}")
            continue
        sensor_paths.append(str(prim.GetPath()))

    return sensor_paths


def _force_scalar_from_reading_value(val) -> float:
    if val is None:
        return 0.0
    if isinstance(val, (int, float)):
        return float(val)
    if hasattr(val, "__iter__") and not isinstance(val, (str, bytes)):
        try:
            arr = [float(x) for x in val]
        except (TypeError, ValueError):
            return 0.0
        if not arr:
            return 0.0
        return float(sum(x * x for x in arr) ** 0.5)
    try:
        return float(val)
    except (TypeError, ValueError):
        return 0.0


def aggregate_sensor_readings(iface, sensor_paths: list[str]) -> dict:
    """Fold per-finger readings into one struct for USD metrics / future SOFA mapping."""
    empty = {
        "active": False,
        "force_norm_sum": 0.0,
        "force_norm_max": 0.0,
        "pair_count": 0,
        "sensor_count": 0,
    }
    if iface is None or not sensor_paths:
        return empty

    active = False
    force_sum = 0.0
    force_max = 0.0
    pairs = 0
    used = 0
    for path in sensor_paths:
        reading_ok = False
        try:
            reading = iface.get_sensor_reading(path, use_latest_data=True)
        except Exception:
            reading = None
        if reading is not None and (not hasattr(reading, "is_valid") or reading.is_valid):
            reading_ok = True
            used += 1
            if getattr(reading, "in_contact", False):
                active = True
            fmag = _force_scalar_from_reading_value(getattr(reading, "value", None))
            force_sum += fmag
            force_max = max(force_max, fmag)
            n = getattr(reading, "number_of_contacts", None)
            if n is not None:
                pairs += int(n)
        if reading_ok:
            continue
        try:
            raw = iface.get_contact_sensor_raw_data(path)
        except Exception:
            raw = None
        if raw is None:
            continue
        used += 1
        try:
            nraw = len(raw)
        except TypeError:
            nraw = 0
        if nraw > 0:
            active = True
            pairs += int(nraw)

    return {
        "active": active,
        "force_norm_sum": force_sum,
        "force_norm_max": force_max,
        "pair_count": pairs,
        "sensor_count": used,
    }
