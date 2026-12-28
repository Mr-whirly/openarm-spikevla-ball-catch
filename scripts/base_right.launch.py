"""Right-arm-only ros2_control from the pinned OpenArm arm-only preset."""
import json
import math
import os
from xml.etree import ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node


def right_model(fake, ready):
    model = get_package_share_path("openarm_description") / "assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro"
    robot = ET.fromstring(xacro.process_file(str(model), mappings={
        "robot_preset": "policy_arms", "use_fake_hardware": str(fake).lower(),
        "left_can_interface": "can0", "right_can_interface": "can1", "can_fd": "true",
    }).toxml())
    hardware = robot.findall("ros2_control")
    right = [control for control in hardware if control.get("name") == "openarm_right_hardware_interface"]
    if len(right) != 1:
        raise ValueError("Cannot isolate the right hardware system")
    for control in hardware:
        if control is not right[0]:
            robot.remove(control)
    system = right[0]
    joints = system.findall("joint")
    names = [f"openarm_right_joint{i}" for i in range(1, 8)]
    for name, q in zip(names, ready, strict=True):
        limit = robot.find(f"joint[@name='{name}']/limit")
        if not math.isfinite(q) or not float(limit.get("lower")) <= q <= float(limit.get("upper")):
            raise ValueError(f"标定待命位超出 {name} 的 URDF 限位")
    params = {p.get("name"): p.text for p in system.findall("hardware/param")}
    plugin = system.findtext("hardware/plugin")
    if ([j.get("name") for j in joints] != names or params.get("can_interface") != "can1"
            or (fake and plugin != "mock_components/GenericSystem")
            or (not fake and (plugin != "openarm_hardware/OpenArmHW" or params.get("arm_prefix") != "right_"
                              or params.get("hand", "").lower() != "false" or params.get("can_fd", "").lower() != "true"))):
        raise ValueError("Unexpected right-arm hardware contract")
    if fake:
        for joint, q in zip(joints, ready, strict=True):
            joint.find("state_interface[@name='position']/param[@name='initial_value']").text = str(q)
    return ET.tostring(robot, encoding="unicode")


def generate_launch_description():
    mode = os.environ["OPENARM_BASE_ARM_MODE"]
    if mode not in ("mock", "hardware"):
        raise ValueError("Invalid Base mode")
    xml = right_model(mode == "mock", json.loads(os.environ["OPENARM_BASE_ARM_READY"]))
    cfg = str(get_package_share_path("openarm_bringup") / "config/controllers/openarm_bimanual_controllers.yaml")
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": xml}]),
        Node(package="controller_manager", executable="ros2_control_node", parameters=[cfg], output="screen"),
        *[Node(package="controller_manager", executable="spawner", arguments=[c, "--param-file", cfg], output="screen")
          for c in ("joint_state_broadcaster", "right_joint_trajectory_controller")],
    ])
