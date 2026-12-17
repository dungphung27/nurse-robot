import sys
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def fix_model(path):

    path = Path(path)
    robot = ET.parse(path).getroot()

    body = robot.find("./link[@name='body_link']")

    if body is None:
        raise RuntimeError("body_link not found")

    # ======================================
    # 1. FIX BODY WALL COLLISIONS
    # ======================================

    for name in ("left_wall", "right_wall", "rear_wall"):

        collision = body.find(
            f"./collision[@name='{name}']"
        )

        if collision is None:
            raise RuntimeError(f"Missing collision: {name}")

        origin = collision.find("origin")
        box = collision.find("geometry/box")

        xyz = list(map(float, origin.get("xyz").split()))
        size = list(map(float, box.get("size").split()))

        # Wall from Z = 330 mm to Z = 1000 mm
        xyz[2] = 0.665
        size[2] = 0.670

        origin.set("xyz", " ".join(map(str, xyz)))
        box.set("size", " ".join(map(str, size)))

        print("Updated wall:", name)

    # ======================================
    # 2. ADD FOUR 2020 COLUMN COLLISIONS
    # ======================================

    columns = {
        "column_fl": (0.174736, 0.215996),
        "column_fr": (0.174736, -0.166737),
        "column_rl": (-0.243780, 0.215996),
        "column_rr": (-0.243780, -0.166737),
    }

    z_bottom = 0.230203
    z_top = 1.0

    height = z_top - z_bottom
    center_z = (z_top + z_bottom) / 2

    for name, (x, y) in columns.items():

        old = body.find(
            f"./collision[@name='{name}']"
        )

        if old is not None:
            body.remove(old)

        collision = ET.SubElement(
            body, "collision", name=name
        )

        ET.SubElement(
            collision, "origin",
            xyz=f"{x} {y} {center_z}",
            rpy="0 0 0"
        )

        geometry = ET.SubElement(
            collision, "geometry"
        )

        ET.SubElement(
            geometry, "box",
            size=f"0.020 0.020 {height}"
        )

        print("Added collision:", name)

    # ======================================
    # 3. VERIFY 360-DEGREE LIDAR
    # ======================================

    for sensor in robot.iter("sensor"):

        if sensor.get("type") not in (
            "ray", "gpu_ray", "lidar", "gpu_lidar"
        ):
            continue

        horizontal = sensor.find(".//horizontal")

        if horizontal is None:
            continue

        lo = horizontal.find("min_angle")
        hi = horizontal.find("max_angle")

        if lo is None or hi is None:
            continue

        old_min = float(lo.text)
        old_max = float(hi.text)

        print("LiDAR:", sensor.get("name"))
        print("Old FOV:", math.degrees(old_max - old_min))

        if abs((old_max - old_min) - 2 * math.pi) > 0.001:
            lo.text = str(-math.pi)
            hi.text = str(math.pi)

        print("New min angle:", lo.text)
        print("New max angle:", hi.text)
        print("Samples:", horizontal.findtext("samples"))

    # ======================================
    # 4. SAVE URDF
    # ======================================

    ET.indent(robot, space="  ")

    ET.ElementTree(robot).write(
        path,
        encoding="utf-8",
        xml_declaration=False
    )

    print("Saved:", path)


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        fix_model(filename)
