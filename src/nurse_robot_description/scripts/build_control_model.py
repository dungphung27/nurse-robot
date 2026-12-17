import xml.etree.ElementTree as ET
from pathlib import Path

pkg = Path(__file__).resolve().parents[1]
ws = pkg.parents[1]

source = pkg / "urdf/nurse_robot_gazebo.urdf"

robot = ET.parse(source).getroot()

# ========================================
# 1. CONTROLLED JOINTS
# ========================================

controlled_joints = {
    "upper_drawer_joint": 0.0,
    "lower_left_door_joint": 0.0,
    "lower_right_door_joint": 0.0,
    "arm_lift_joint": 0.0,
    "d435_tilt_joint": 0.349066,
}

joints = {
    j.get("name"): j
    for j in robot.findall("joint")
}

for name in controlled_joints:
    if name not in joints:
        raise RuntimeError(f"Missing joint: {name}")

    if joints[name].get("type") == "fixed":
        raise RuntimeError(f"Joint is fixed: {name}")

# ========================================
# 2. LOCK UNCONTROLLED JOINTS
# ========================================

for joint in robot.findall("joint"):

    name = joint.get("name")

    if name in controlled_joints:
        continue

    if joint.get("type") == "fixed":
        continue

    joint.set("type", "fixed")

    for tag in (
        "axis",
        "limit",
        "dynamics",
        "mimic",
        "safety_controller"
    ):
        for element in joint.findall(tag):
            joint.remove(element)

    print("Locked:", name)

# ========================================
# 3. TEMPORARILY DISABLE BASE PLUGINS
# ========================================

for gazebo in robot.findall("gazebo"):

    for plugin in gazebo.findall("plugin"):

        if plugin.get("filename") in (
            "libgazebo_ros_planar_move.so",
            "libmecanum_visual_animator.so",
            "libgazebo_ros2_control.so"
        ):
            gazebo.remove(plugin)

# Remove previous hardware control
for tag in ("ros2_control", "transmission"):
    for element in robot.findall(tag):
        robot.remove(element)

# ========================================
# 4. ROS2 CONTROL
# ========================================

control = ET.SubElement(
    robot,
    "ros2_control",
    name="NurseRobotGazeboSystem",
    type="system"
)

hardware = ET.SubElement(control, "hardware")

ET.SubElement(
    hardware,
    "plugin"
).text = "gazebo_ros2_control/GazeboSystem"

for name, initial in controlled_joints.items():

    joint = ET.SubElement(
        control,
        "joint",
        name=name
    )

    command = ET.SubElement(
        joint,
        "command_interface",
        name="position"
    )

    limit = joints[name].find("limit")

    if limit is not None:

        for param, attr in (
            ("min", "lower"),
            ("max", "upper")
        ):
            if attr in limit.attrib:
                ET.SubElement(
                    command,
                    "param",
                    name=param
                ).text = limit.get(attr)

    state = ET.SubElement(
        joint,
        "state_interface",
        name="position"
    )

    ET.SubElement(
        state,
        "param",
        name="initial_value"
    ).text = str(initial)

    ET.SubElement(
        joint,
        "state_interface",
        name="velocity"
    )

    ET.SubElement(
        joint,
        "state_interface",
        name="effort"
    )

    print("Controlled:", name)

# ========================================
# 5. GAZEBO CONTROL PLUGIN
# ========================================

gazebo = ET.SubElement(robot, "gazebo")

plugin = ET.SubElement(
    gazebo,
    "plugin",
    name="nurse_gazebo_ros2_control",
    filename="libgazebo_ros2_control.so"
)

ET.SubElement(
    plugin,
    "robot_param"
).text = "robot_description"

ET.SubElement(
    plugin,
    "robot_param_node"
).text = "robot_state_publisher"

ET.SubElement(
    plugin,
    "parameters"
).text = str(pkg / "config/body_controllers.yaml")

ET.SubElement(
    plugin,
    "hold_joints"
).text = "true"

# ========================================
# 6. RESOLVE MESH PATHS
# ========================================

packages = {
    "nurse_robot_description": pkg,
    "mecanum_robot_viz": ws / "src/mecanum_robot_viz"
}

for mesh in robot.iter("mesh"):

    filename = mesh.get("filename", "")

    if filename.startswith("package://"):

        package, relative = filename[10:].split("/", 1)

        if package in packages:

            path = packages[package] / relative

            if not path.exists():
                raise FileNotFoundError(path)

            mesh.set("filename", path.as_uri())

# ========================================
# 7. SAVE MODEL
# ========================================

ET.indent(robot, space="  ")

output = Path("/tmp/nurse_robot_control_test.urdf")

ET.ElementTree(robot).write(
    output,
    encoding="utf-8",
    xml_declaration=False
)

print("\nCreated:", output)
print("Controlled joints:", len(controlled_joints))
