"""Independent URDF transform product versus the unmodified A1 FK."""
from pathlib import Path
import xml.etree.ElementTree as E

import numpy as np
from arm4_description.reference import load_reference


def urdf_fk(root, q):
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain, child = [], "tool0"
    while child != "base_link":
        joint = joints[child]
        chain.insert(0, joint)
        child = joint.find("parent").get("link")
    transform = np.eye(4)
    index = 0
    for j in chain:
        origin = j.find("origin")
        offset = np.eye(4)
        offset[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        assert origin.get("rpy") == "0 0 0"
        transform = transform @ offset
        if j.get("type") == "revolute":
            axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
            axis /= np.linalg.norm(axis)
            x, y, z = axis
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            rotation = np.eye(4)
            rotation[:3, :3] += np.sin(q[index])*skew + (1-np.cos(q[index]))*(skew@skew)
            transform = transform @ rotation
            index += 1
    return transform


def test_fk_and_inertias():
    root = Path(__file__).resolve().parents[1]
    kin = load_reference(root / "inputs")
    robot = E.parse(root / "urdf/arm4.urdf").getroot()
    rng = np.random.default_rng(3001)  # [ASSUMED] reproducible sample seed
    limits = kin.LIMITS
    errors = []
    for q in rng.uniform(limits[:, 0], limits[:, 1], (20, 4)):
        errors.append(np.linalg.norm(urdf_fk(robot, q)[:3, 3] - kin.fk(q)[:3]))
    print(f"FK: {len(errors)} poses [COMPUTED], max {max(errors):.9g} m [COMPUTED]")
    assert max(errors) < 1e-6
    import json
    masses = json.loads((root / "inputs/mass_properties.json").read_text())["pla"]["bodies"]
    for link in robot.findall("link"):
        if link.get("name") in masses:
            m = masses[link.get("name")]
            inertial = link.find("inertial")
            assert float(inertial.find("mass").get("value")) == m["mass_kg"]
            np.testing.assert_array_equal(np.fromstring(inertial.find("origin").get("xyz"), sep=" "), m["com_m"])
            inertia = inertial.find("inertia")
            a = m["inertia_kg_m2"]
            for key, expected in zip(("ixx", "ixy", "ixz", "iyy", "iyz", "izz"),
                                     (a[0][0], a[0][1], a[0][2], a[1][1], a[1][2], a[2][2])):
                assert float(inertia.get(key)) == expected
            assert np.linalg.eigvalsh(a).min() > 0
