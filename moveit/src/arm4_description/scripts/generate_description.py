#!/usr/bin/python3
"""Convert A1 MJCF geometry/joints and JSON PLA inertias; SI units.

Geometry, limits and inertias [FROM FILE]. Speed/effort limits [FROM FILE:
A2 evidence]. Initial home [FROM FILE: A2 trajectory]. No dynamics claim.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as E


def vector(values):
    return " ".join(format(float(v), ".17g") for v in values)


def generate(inputs, evidence, cycle, output, material="pla", payload_kg=0.0):
    if not math.isfinite(payload_kg) or payload_kg < 0:
        raise ValueError("payload must be finite and nonnegative")
    source = E.parse(inputs / "arm4.xml").getroot()
    masses = json.loads((inputs / "mass_properties.json").read_text())[material]["bodies"]
    limits = json.loads(evidence.read_text())[
        "limits [FROM FILE, acceleration policy ASSUMED]"]
    robot = E.Element("robot", name="arm4")
    robot.append(E.Comment(" Generated. SI. Physical inputs FROM FILE; inherited assumed geometry. "))
    E.SubElement(robot, "link", name="base_link")

    def geometry(link, geom):
        for tag in ("visual", "collision"):
            item = E.SubElement(link, tag)
            E.SubElement(item, "origin", xyz=geom.get("pos", "0 0 0"),
                         rpy=geom.get("euler", "0 0 0"))
            shape = E.SubElement(item, "geometry")
            size = [float(x) for x in geom.get("size").split()]
            if geom.get("type") == "box":
                E.SubElement(shape, "box", size=vector([2*x for x in size]))
            elif geom.get("type") == "cylinder":
                E.SubElement(shape, "cylinder", radius=str(size[0]), length=str(2*size[1]))
            else:
                raise ValueError("unsupported geometry")
            if tag == "visual":
                mat = E.SubElement(item, "material", name=geom.get("name", "arm"))
                E.SubElement(mat, "color", rgba=geom.get("rgba", ".5 .5 .5 1"))

    world = source.find("worldbody")
    geometry(robot.find("link"), world.find("geom"))
    joints = []

    def inertia(link, m):
        inertial = E.SubElement(link, "inertial")
        E.SubElement(inertial, "origin", xyz=vector(m["com_m"]), rpy="0 0 0")
        E.SubElement(inertial, "mass", value=str(m["mass_kg"]))
        a = m["inertia_kg_m2"]
        E.SubElement(inertial, "inertia", **{
            k: str(v) for k, v in zip(("ixx", "ixy", "ixz", "iyy", "iyz", "izz"),
                                      (a[0][0], a[0][1], a[0][2], a[1][1], a[1][2], a[2][2]))})

    def fixed(name, child, parent, xyz):
        joint = E.SubElement(robot, "joint", name=name, type="fixed")
        E.SubElement(joint, "parent", link=parent)
        E.SubElement(joint, "child", link=child)
        E.SubElement(joint, "origin", xyz=xyz, rpy="0 0 0")

    def body(node, parent):
        name = node.get("name")
        if name == "payload":
            if payload_kg:
                link = E.SubElement(robot, "link", name=name)
                inertia(link, dict(mass_kg=payload_kg, com_m=(0, 0, 0),
                                   inertia_kg_m2=((0, 0, 0),) * 3))
                fixed("payload_fixed", name, parent, node.get("pos"))
            return
        link = E.SubElement(robot, "link", name=name)
        inertia(link, masses[name])
        for g in node.findall("geom"):
            geometry(link, g)
        src = node.find("joint")
        i = len(joints)
        joints.append(src.get("name"))
        j = E.SubElement(robot, "joint", name=src.get("name"), type="revolute")
        E.SubElement(j, "parent", link=parent)
        E.SubElement(j, "child", link=name)
        E.SubElement(j, "origin", xyz=node.get("pos", "0 0 0"), rpy="0 0 0")
        E.SubElement(j, "axis", xyz=src.get("axis"))
        lower, upper = src.get("range").split()
        E.SubElement(j, "limit", lower=lower, upper=upper,
                     effort=str(limits["torque_Nm"][i]),
                     velocity=str(limits["velocity_rad_s"][i]))
        for child in node.findall("body"):
            body(child, name)
        for site in node.findall("site"):
            E.SubElement(robot, "link", name="tool0")
            fixed("tool_fixed", "tool0", name, site.get("pos"))

    body(world.find("body"), "base_link")
    control = E.SubElement(robot, "ros2_control", name="Arm4Mock", type="system")
    hardware = E.SubElement(control, "hardware")
    E.SubElement(hardware, "plugin").text = "mock_components/GenericSystem"
    with cycle.open(newline="") as stream:
        home = next(csv.DictReader(stream))
    for name, axis in zip(joints, ("yaw", "shoulder", "elbow", "wrist")):
        j = E.SubElement(control, "joint", name=name)
        E.SubElement(j, "command_interface", name="position")
        state = E.SubElement(j, "state_interface", name="position")
        E.SubElement(state, "param", name="initial_value").text = home[f"q_{axis}_rad [COMPUTED]"]
        E.SubElement(j, "state_interface", name="velocity")
    E.indent(robot)
    output.mkdir(parents=True, exist_ok=True)
    E.ElementTree(robot).write(output / "arm4.urdf", encoding="unicode", xml_declaration=True)
    E.ElementTree(robot).write(output / "arm4.urdf.xacro", encoding="unicode", xml_declaration=True)


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    p = argparse.ArgumentParser()
    p.add_argument("--inputs", type=Path, default=root / "inputs")
    p.add_argument("--evidence", type=Path,
                   default=root.parent / "arm4_bringup/inputs/evidence.json")
    p.add_argument("--cycle", type=Path, default=root.parent / "arm4_bringup/inputs/reference_cycle.csv")
    p.add_argument("--material", choices=("pla", "petg", "aluminium"), default="pla")
    p.add_argument("--payload-kg", type=float, default=0.0)
    p.add_argument("--output", type=Path, default=root / "urdf")
    a = p.parse_args()
    generate(a.inputs, a.evidence, a.cycle, a.output, a.material, a.payload_kg)
