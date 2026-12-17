import struct
import subprocess
import xml.etree.ElementTree as ET

from copy import deepcopy
from pathlib import Path

pkg = Path(__file__).resolve().parents[1]
ws = pkg.parents[1]

# ========================================
# 1. INITIAL MASS CONFIGURATION
# ========================================

masses = {
    "body": 8.0,
    "upper_drawer": 1.5,
    "lower_left_door": 0.6,
    "lower_right_door": 0.6,
    "lift_column": 2.0,
    "lift_carriage": 0.8,
    "head": 1.0,
    "d435": 0.072,
    "c1001": 0.025,
    "dock_camera": 0.030,
}


# ========================================
# 2. READ BINARY STL BOUNDING BOX
# ========================================

def read_bbox(path):

    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]

    if len(data) != 84 + count * 50:
        raise ValueError(f"Invalid binary STL: {path}")

    lo = [float("inf")] * 3
    hi = [-float("inf")] * 3

    for tri in struct.iter_unpack("<12fH", data[84:]):

        for i in (3, 6, 9):

            for axis in range(3):

                v = tri[i + axis] * 0.001

                lo[axis] = min(lo[axis], v)
                hi[axis] = max(hi[axis], v)

    size = [hi[i] - lo[i] for i in range(3)]
    center = [(hi[i] + lo[i]) / 2 for i in range(3)]

    return size, center


def vec(values):
    return " ".join(f"{v:.9g}" for v in values)


# ========================================
# 3. COLLISION GEOMETRY
# ========================================

def add_box(link, name, size, center, rpy=(0, 0, 0)):

    collision = ET.SubElement(
        link, "collision", name=name
    )

    ET.SubElement(
        collision, "origin",
        xyz=vec(center),
        rpy=vec(rpy)
    )

    geometry = ET.SubElement(collision, "geometry")

    ET.SubElement(
        geometry, "box",
        size=vec(size)
    )


def add_collision(link, name, size, center):

    # Hollow robot body
    if name == "body":

        boxes = [
            # name, size, center
            ("left_wall",
             (0.440, 0.006, 0.770),
             (-0.035, 0.226, 0.615)),

            ("right_wall",
             (0.440, 0.006, 0.770),
             (-0.035, -0.177, 0.615)),

            ("rear_wall",
             (0.006, 0.409, 0.770),
             (-0.254, 0.0246, 0.615)),

            ("top_cover",
             (0.4385, 0.4087, 0.003),
             (-0.0345, 0.0246, 1.0015)),

            ("lower_floor",
             (0.390, 0.360, 0.005),
             (-0.035, 0.0246, 0.350)),

            ("drawer_support",
             (0.390, 0.360, 0.005),
             (-0.035, 0.0246, 0.765)),
        ]

        for n, s, c in boxes:
            add_box(link, n, s, c)

    # Hollow drawer
    elif name == "upper_drawer":

        boxes = [
            ("bottom",
             (0.360, 0.330, 0.005),
             (0.180, 0.165, 0.0025)),

            ("left",
             (0.360, 0.005, 0.200),
             (0.180, 0.3275, 0.100)),

            ("right",
             (0.360, 0.005, 0.200),
             (0.180, 0.0025, 0.100)),

            ("rear",
             (0.005, 0.330, 0.200),
             (0.0025, 0.165, 0.100)),

            ("front",
             (0.005, 0.330, 0.200),
             (0.3575, 0.165, 0.100)),

            ("fascia",
             (0.005, size[1], size[2]),
             (center[0] + size[0]/2 - 0.0025,
              center[1], center[2])),
        ]

        for n, s, c in boxes:
            add_box(link, n, s, c)

    # Head frame and display
    elif name == "head":

        add_box(link, "column_left",
                (0.020, 0.020, 0.350),
                (0, 0.065, 0.175))

        add_box(link, "column_right",
                (0.020, 0.020, 0.350),
                (0, -0.065, 0.175))

        add_box(link, "cross_lower",
                (0.020, 0.110, 0.020),
                (0, 0, 0.160))

        add_box(link, "cross_upper",
                (0.020, 0.110, 0.020),
                (0, 0, 0.340))

        add_box(link, "display",
                (0.026, 0.190, 0.120),
                (0.060, 0, 0.235),
                (0, -0.436332, 0))

    else:
        add_box(link, name + "_collision", size, center)


# ========================================
# 4. INERTIA
# ========================================

def add_inertial(link, mass, size, center):

    a, b, c = size

    ixx = mass * (b*b + c*c) / 12
    iyy = mass * (a*a + c*c) / 12
    izz = mass * (a*a + b*b) / 12

    inertial = ET.SubElement(link, "inertial")

    ET.SubElement(
        inertial, "origin",
        xyz=vec(center),
        rpy="0 0 0"
    )

    ET.SubElement(
        inertial, "mass",
        value=str(mass)
    )

    ET.SubElement(
        inertial, "inertia",
        ixx=str(ixx),
        iyy=str(iyy),
        izz=str(izz),
        ixy="0",
        ixz="0",
        iyz="0"
    )


# ========================================
# 5. LOAD ORIGINAL ROBOT MODELS
# ========================================

rviz = ET.fromstring(
    subprocess.check_output([
        "xacro",
        str(pkg / "urdf/nurse_robot.urdf.xacro")
    ])
)

base_path = (
    ws / "src/mecanum_robot_viz/urdf/"
    "mecanum_robot_gazebo_scan_measured_imu_data.urdf"
)

robot = ET.parse(base_path).getroot()
robot.set("name", "nurse_robot_v3")

existing = {
    (e.tag, e.get("name"))
    for e in robot
    if e.get("name")
}

for element in rviz:

    if element.tag not in ("link", "joint", "material"):
        continue

    key = (element.tag, element.get("name"))

    if key not in existing:
        robot.append(deepcopy(element))
        existing.add(key)


# ========================================
# 6. ADD PHYSICS TO NEW LINKS
# ========================================

links = {
    e.get("name"): e
    for e in robot.findall("link")
}

for name, mass in masses.items():

    link = links[name + "_link"]

    size, center = read_bbox(
        pkg / "meshes/visual" / (name + ".stl")
    )

    for tag in ("collision", "inertial"):
        for old in link.findall(tag):
            link.remove(old)

    add_collision(link, name, size, center)
    add_inertial(link, mass, size, center)

    print("=" * 50)
    print("Link:", name)
    print("Mass:", mass, "kg")
    print("Size:", vec(size))
    print("COM:", vec(center))


# ========================================
# 7. JOINT DAMPING
# ========================================

new_joints = [
    "upper_drawer_joint",
    "lower_left_door_joint",
    "lower_right_door_joint",
    "arm_lift_joint",
    "d435_tilt_joint"
]

for joint in robot.findall("joint"):

    if joint.get("name") not in new_joints:
        continue

    if joint.find("dynamics") is None:

        damping = (
            "1.0" if joint.get("type") == "prismatic"
            else "0.1"
        )

        ET.SubElement(
            joint, "dynamics",
            damping=damping,
            friction="0.01"
        )


# ========================================
# 8. ADD CAMERA SENSORS
# ========================================

sensors = ET.parse(
    pkg / "urdf/gazebo_sensors.xacro"
).getroot()

for element in sensors.findall("gazebo"):
    robot.append(deepcopy(element))


# ========================================
# 9. SAVE PHYSICAL MODEL
# ========================================

ET.indent(robot, space="  ")

output = pkg / "urdf/nurse_robot_gazebo.urdf"

ET.ElementTree(robot).write(
    output,
    encoding="utf-8",
    xml_declaration=True
)

print("\nPhysical model:", output)
print("Added mass:", sum(masses.values()), "kg")
print("Links:", len(robot.findall("link")))
print("Joints:", len(robot.findall("joint")))
