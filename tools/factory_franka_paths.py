"""Isaac 5.x Factory Franka paths used by the Cosserat cable demos."""

USD = "/Isaac/Robots/FrankaRobotics/FactoryFranka/factory_franka.usd"
WORLD_ROOT = "/World/FactoryFranka"

# Composed under SOFA_BRIDGE_ROBOT_PRIM_PATH.
HAND_LINK = f"{WORLD_ROOT}/panda_hand"
LEFT_FINGER_LINK = f"{WORLD_ROOT}/panda_leftfinger"
RIGHT_FINGER_LINK = f"{WORLD_ROOT}/panda_rightfinger"

# Panda parallel gripper prismatic joints (meters).
FINGER_JOINT1 = f"{HAND_LINK}/panda_finger_joint1"
FINGER_JOINT2 = f"{HAND_LINK}/panda_finger_joint2"
FINGER_TRAVEL_MIN_M = 0.0
FINGER_TRAVEL_MAX_M = 0.04

GRIPPER_OPEN_M = FINGER_TRAVEL_MIN_M
GRIPPER_PINCH_M = 0.032


def arm_joint_path(index: int) -> str:
    """Map 1..7 to the nested panda_joint prim path."""
    if index < 1 or index > 7:
        raise ValueError("arm joint index must be 1..7")
    return f"{WORLD_ROOT}/panda_link{index - 1}/panda_joint{index}"


def joint_targets_deg(angles_deg: tuple[float, ...]) -> str:
    if len(angles_deg) != 7:
        raise ValueError("expected 7 arm joint angles (degrees)")
    parts = [f"{arm_joint_path(i + 1)}:{angles_deg[i]:g}" for i in range(7)]
    return ";".join(parts)


def gripper_parallel_m(finger_travel_m: float) -> str:
    """Same stroke on both fingers, clamped to asset limits."""
    t = max(FINGER_TRAVEL_MIN_M, min(FINGER_TRAVEL_MAX_M, float(finger_travel_m)))
    return f"{FINGER_JOINT1}:{t};{FINGER_JOINT2}:{t}"


def arm_and_gripper_command(arm_deg: tuple[float, ...], finger_travel_m: float) -> str:
    """Full PhysX drive command: 7 revolute arm joints + 2 prismatic fingers."""
    return f"{joint_targets_deg(arm_deg)};{gripper_parallel_m(finger_travel_m)}"
