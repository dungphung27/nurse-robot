import xml.etree.ElementTree as ET
from pathlib import Path

source = Path("/tmp/nurse_robot_gui_test.urdf")
output = Path("/tmp/nurse_robot_gui_stable.urdf")

robot = ET.parse(source).getroot()

wheels = ["Link001", "Link003", "Link004", "Link005"]

for name in wheels:

    gazebo = robot.find(
        f"./gazebo[@reference='{name}']"
    )

    if gazebo is None:
        gazebo = ET.SubElement(
            robot, "gazebo", reference=name
        )

    params = {
        "mu1": "0.01",
        "mu2": "0.01"
    }

    for key, value in params.items():

        element = gazebo.find(key)

        if element is None:
            element = ET.SubElement(gazebo, key)

        print(name, key, element.text, "->", value)
        element.text = value

ET.indent(robot, space="  ")

ET.ElementTree(robot).write(
    output,
    encoding="utf-8",
    xml_declaration=False
)

print("Created:", output)
