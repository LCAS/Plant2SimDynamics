"""Correct the Humble VX300S gripper MoveIt config in a local overlay."""

from pathlib import Path


OLD_GROUP = '''    <group name="interbotix_gripper">
        <link name="$(arg robot_name)/left_finger_link" />
        <link name="$(arg robot_name)/right_finger_link" />
    </group>'''
NEW_GROUP = '''    <group name="interbotix_gripper">
        <joint name="left_finger" />
        <joint name="right_finger" />
    </group>'''
OLD_CONTROLLER = '''/vx300s/gripper_controller:
  action_ns: follow_joint_trajectory
  type: FollowJointTrajectory
  default: true
  joints:
    - left_finger
'''
NEW_CONTROLLER = OLD_CONTROLLER + '    - right_finger\n'
OLD_GRASPING_STATE = '''    <group_state name="Grasping" group="interbotix_gripper">
        <joint name="left_finger" value="0.021" />
        <joint name="right_finger" value="-0.021" />
    </group_state>'''
NEW_GRASPING_STATE = '''    <group_state name="Grasping" group="interbotix_gripper">
        <joint name="left_finger" value="0.0165" />
        <joint name="right_finger" value="-0.0165" />
    </group_state>'''


def _replace_once(path: Path, old: str, new: str) -> bool:
    current = path.read_text(encoding="utf-8")
    if new in current:
        return False
    if current.count(old) != 1:
        raise RuntimeError(f"Unexpected upstream VX300S configuration in {path}")
    backup = path.with_name(path.name + ".plant2sim-original")
    if not backup.exists():
        backup.write_text(current, encoding="utf-8")
    path.write_text(current.replace(old, new, 1), encoding="utf-8")
    return True


def ensure_gripper_config(moveit_share: Path) -> bool:
    """Make the planning group and controller cover both independent fingers."""
    srdf = moveit_share / "config/srdf/vx300s.srdf.xacro"
    controller = moveit_share / "config/controllers/vx300s_controllers.yaml"
    if not srdf.is_file() or not controller.is_file():
        raise RuntimeError(f"Missing upstream VX300S MoveIt configuration in {moveit_share}")
    changed_srdf = _replace_once(srdf, OLD_GROUP, NEW_GROUP)
    # This package is only launched by the Gazebo demo. Keep its saved MoveIt
    # close state aligned with the simulation-only extra inward jaw travel.
    changed_srdf = _replace_once(srdf, OLD_GRASPING_STATE, NEW_GRASPING_STATE) or changed_srdf
    changed_controller = _replace_once(controller, OLD_CONTROLLER, NEW_CONTROLLER)
    return changed_srdf or changed_controller
