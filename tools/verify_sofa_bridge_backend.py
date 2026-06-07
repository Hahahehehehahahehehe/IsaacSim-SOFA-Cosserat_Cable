import ctypes
import os
from pathlib import Path


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
SOFA_PREFIX = ROOT / "sofa-master" / ".pixi" / "envs" / "minimal"
BACKEND_DLL = ROOT / "sofa_bridge_backend" / "build" / "sofa_bridge_backend.dll"
SCENE = ROOT / "verify_sofa_minimal.scn"


def _bytes(path: Path) -> bytes:
    return str(path).encode("utf-8")


def main():
    os.add_dll_directory(str(SOFA_PREFIX / "bin"))
    os.add_dll_directory(str(SOFA_PREFIX / "Library" / "bin"))
    os.add_dll_directory(str(BACKEND_DLL.parent))

    lib = ctypes.CDLL(str(BACKEND_DLL))

    lib.sofa_bridge_create.argtypes = [ctypes.c_char_p]
    lib.sofa_bridge_create.restype = ctypes.c_void_p
    lib.sofa_bridge_destroy.argtypes = [ctypes.c_void_p]
    lib.sofa_bridge_load_scene.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.sofa_bridge_load_scene.restype = ctypes.c_int
    lib.sofa_bridge_step.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.sofa_bridge_step.restype = ctypes.c_int
    lib.sofa_bridge_get_time.argtypes = [ctypes.c_void_p]
    lib.sofa_bridge_get_time.restype = ctypes.c_double
    lib.sofa_bridge_get_mechanical_size.argtypes = [ctypes.c_void_p]
    lib.sofa_bridge_get_mechanical_size.restype = ctypes.c_int
    lib.sofa_bridge_get_mechanical_position.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.sofa_bridge_get_mechanical_position.restype = ctypes.c_int
    if os.environ.get("SOFA_BRIDGE_VERIFY_CONTACT") == "1":
        lib.sofa_bridge_set_contact_proxy.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        lib.sofa_bridge_set_contact_proxy.restype = ctypes.c_int
        lib.sofa_bridge_get_contact_feedback.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
        ]
        lib.sofa_bridge_get_contact_feedback.restype = ctypes.c_int
    lib.sofa_bridge_get_last_error.argtypes = [ctypes.c_void_p]
    lib.sofa_bridge_get_last_error.restype = ctypes.c_char_p

    handle = lib.sofa_bridge_create(_bytes(SOFA_PREFIX))
    if not handle:
        raise RuntimeError("sofa_bridge_create returned null")

    try:
        if not lib.sofa_bridge_load_scene(handle, _bytes(SCENE)):
            raise RuntimeError(lib.sofa_bridge_get_last_error(handle).decode("utf-8", errors="replace"))

        size = lib.sofa_bridge_get_mechanical_size(handle)
        before = _position(lib, handle, 1)
        if not lib.sofa_bridge_step(handle, 10):
            raise RuntimeError(lib.sofa_bridge_get_last_error(handle).decode("utf-8", errors="replace"))

        after = _position(lib, handle, 1)
        time = lib.sofa_bridge_get_time(handle)

        print(f"size={size}")
        print(f"time={time:.6f}")
        print(f"sample_before={before}")
        print(f"sample_after={after}")
        if os.environ.get("SOFA_BRIDGE_VERIFY_CONTACT") == "1":
            if not lib.sofa_bridge_set_contact_proxy(handle, 1.0, 0.2, 0.2, 0.35, 1000.0):
                raise RuntimeError(lib.sofa_bridge_get_last_error(handle).decode("utf-8", errors="replace"))
            feedback = _contact_feedback(lib, handle)
            print(f"contact_feedback={feedback}")
            if feedback["count"] <= 0 or feedback["force_norm"] <= 0.0:
                raise RuntimeError(f"Expected positive contact feedback, got {feedback}")
    finally:
        lib.sofa_bridge_destroy(handle)


def _position(lib, handle, index: int):
    x = ctypes.c_double()
    y = ctypes.c_double()
    z = ctypes.c_double()
    if not lib.sofa_bridge_get_mechanical_position(handle, index, x, y, z):
        raise RuntimeError(lib.sofa_bridge_get_last_error(handle).decode("utf-8", errors="replace"))
    return (x.value, y.value, z.value)


def _contact_feedback(lib, handle):
    active = ctypes.c_int()
    count = ctypes.c_int()
    force_norm = ctypes.c_double()
    max_penetration = ctypes.c_double()
    closest_x = ctypes.c_double()
    closest_y = ctypes.c_double()
    closest_z = ctypes.c_double()
    if not lib.sofa_bridge_get_contact_feedback(
        handle,
        active,
        count,
        force_norm,
        max_penetration,
        closest_x,
        closest_y,
        closest_z,
    ):
        raise RuntimeError(lib.sofa_bridge_get_last_error(handle).decode("utf-8", errors="replace"))
    return {
        "active": bool(active.value),
        "count": count.value,
        "force_norm": force_norm.value,
        "max_penetration": max_penetration.value,
        "closest_point": (closest_x.value, closest_y.value, closest_z.value),
    }


if __name__ == "__main__":
    main()
