"""Parametric assumed mass model and self-contained MJCF generation (SI units).

Hollow beams and annular bosses follow ref/cad_model.py's volume/inertia
approach, extended to all three principal moments. No measured properties or
strength claims. Motor housings are separate lumped masses. The gripper's
fingers are fixed: opening is outside this four-DOF sizing model.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

LENGTHS = (0.190, 0.160, 0.080)
SHOULDER_HEIGHT = 0.100
JOINT_NAMES = ("base_yaw", "shoulder_pitch", "elbow_pitch", "wrist_pitch")
LIMITS = np.deg2rad([[-180, 180], [-90, 100], [-135, 135], [-120, 120]])
GRAVITY = 9.80665
ROTOR_INERTIA = 2.5e-5  # ASSUMED representative motor, kg m^2
GEAR_RATIO = 8.0  # ASSUMED baseline, not an actuator selection
ARMATURE = GEAR_RATIO**2 * ROTOR_INERTIA
ROOT = Path(__file__).resolve().parent


@dataclass(frozen=True)
class Design:
    """All dimensions/material properties below are ASSUMED inputs."""

    material: str = "pla"
    beam_width_m: float = 0.026  # Y
    beam_height_m: float = 0.034  # Z
    printed_wall_m: float = 0.0025
    aluminium_wall_m: float = 0.0015
    boss_outer_radius_m: float = 0.022
    boss_inner_radius_m: float = 0.008
    boss_depth_m: float = 0.032  # axis Y; printed for all variants
    elbow_housing_kg: float = 0.350
    wrist_housing_kg: float = 0.180
    shoulder_housing_and_turret_kg: float = 0.450
    gripper_drive_kg: float = 0.120
    palm_solid_fraction: float = 0.45

    def __post_init__(self):
        if self.material not in ("pla", "petg", "aluminium"):
            raise ValueError("material must be pla, petg, or aluminium")
        if not (0 < 2 * self.printed_wall_m < min(self.beam_width_m, self.beam_height_m)):
            raise ValueError("invalid printed beam wall")
        if not (0 < 2 * self.aluminium_wall_m < min(self.beam_width_m, self.beam_height_m)):
            raise ValueError("invalid aluminium beam wall")


@dataclass(frozen=True)
class Part:
    name: str
    mass_kg: float
    com_m: tuple[float, float, float]
    inertia_kg_m2: tuple[float, float, float]
    description: str


def box(name, dims, center, density=None, mass=None, description=""):
    x, y, z = dims
    mass = density * x * y * z if mass is None else mass
    inertia = (mass * (y*y + z*z)/12, mass * (x*x + z*z)/12,
               mass * (x*x + y*y)/12)
    return Part(name, mass, tuple(center), inertia, description)


def cylinder(name, radius, depth, center, mass, axis="y", inner=0.0, description=""):
    axial = mass * (radius**2 + inner**2)/2
    radial = mass * (3*(radius**2 + inner**2) + depth**2)/12
    inertia = [radial] * 3
    inertia[{"x": 0, "y": 1, "z": 2}[axis]] = axial
    return Part(name, mass, tuple(center), tuple(inertia), description)


def hollow_beam(length, d):
    """Uniform solid walls; no unspecified infill applied to beam walls."""
    width, height = d.beam_width_m, d.beam_height_m
    wall = d.aluminium_wall_m if d.material == "aluminium" else d.printed_wall_m
    rho = {"pla": 1240.0, "petg": 1270.0, "aluminium": 2700.0}[d.material]
    span = length - 2*d.boss_outer_radius_m
    outer = box("outer", (span, width, height), (length/2, 0, 0), density=rho)
    inner = box("inner", (span, width-2*wall, height-2*wall),
                (length/2, 0, 0), density=rho)
    return Part("hollow_beam", outer.mass_kg-inner.mass_kg, outer.com_m,
                tuple(a-b for a, b in zip(outer.inertia_kg_m2, inner.inertia_kg_m2)),
                f"{d.material} hollow beam between annular boss envelopes; rho={rho} kg/m^3")


def link_parts(length, housing_mass, d):
    # Aluminium option changes the tube only; bosses remain printed PLA.
    rho_print = 1270.0 if d.material == "petg" else 1240.0
    ro, ri, depth = d.boss_outer_radius_m, d.boss_inner_radius_m, d.boss_depth_m
    boss_mass = rho_print * math.pi * (ro*ro-ri*ri) * depth
    result = [hollow_beam(length, d)]
    for name, x in (("proximal_boss", 0.0), ("distal_boss", length)):
        result.append(cylinder(name, ro, depth, (x, 0, 0), boss_mass, inner=ri,
                               description="printed annular mount; assumed solid walls"))
    result.append(cylinder("distal_motor_housing", 0.030, 0.040,
                           (length, 0, 0), housing_mass,
                           description="ASSUMED housing assembly mass; includes translating motor mass"))
    return result


def components(d=Design()):
    rho_print = 1270.0 if d.material == "petg" else 1240.0
    return {
        "yaw_turret": [cylinder("shoulder_housing_and_turret", .045, .070,
                                (0, 0, 0), d.shoulder_housing_and_turret_kg,
                                axis="z", description="ASSUMED carried shoulder motor + turret assembly")],
        "upper_arm": link_parts(LENGTHS[0], d.elbow_housing_kg, d),
        "forearm": link_parts(LENGTHS[1], d.wrist_housing_kg, d),
        "gripper": [
            box("palm", (.040, .070, .024), (.020, 0, 0),
                density=rho_print*d.palm_solid_fraction,
                description="printed palm; ASSUMED effective 45% solid volume"),
            box("finger_left", (.040, .008, .018), (.060, .025, 0), density=rho_print,
                description="fixed solid printed finger"),
            box("finger_right", (.040, .008, .018), (.060, -.025, 0), density=rho_print,
                description="fixed solid printed finger"),
            box("gripper_drive", (.030, .040, .025), (.020, 0, 0),
                mass=d.gripper_drive_kg,
                description="ASSUMED gripper motor/mechanism lump; fingers are not actuated"),
        ],
    }


def combine(parts):
    """Centroid and full inertia tensor, including parallel-axis terms."""
    mass = sum(part.mass_kg for part in parts)
    center = sum(part.mass_kg*np.asarray(part.com_m) for part in parts)/mass
    inertia = np.zeros((3, 3))
    for part in parts:
        offset = np.asarray(part.com_m)-center
        inertia += np.diag(part.inertia_kg_m2) + part.mass_kg*(
            (offset@offset)*np.eye(3)-np.outer(offset, offset))
    return {"mass_kg": mass, "com_m": center.tolist(),
            "inertia_kg_m2": inertia.tolist()}


def mass_report(material="pla"):
    d = Design(material=material)
    parts = components(d)
    bodies = {name: {**combine(items), "components": [asdict(p) for p in items]}
              for name, items in parts.items()}
    return {"status": "COMPUTED from ASSUMED geometry/materials; no hardware identification",
            "units": "SI", "design_assumptions": asdict(d), "lengths_m": LENGTHS,
            "densities_kg_m3_ASSUMED": {"pla": 1240, "petg": 1270, "aluminium": 2700},
            "bodies": bodies,
            "moving_mass_excluding_payload_kg": sum(b["mass_kg"] for b in bodies.values()),
            "armature_kg_m2_ASSUMED": ARMATURE,
            "limitations": ["Diagonal N^2 Jm joint armature; carried rotor cross coupling omitted.",
                            "Housing shapes are inertial lumps, not collision-fitted CAD.",
                            "No stiffness, printed anisotropy, fastener or cable validation.",
                            "Aluminium variant replaces tubes only; bosses and gripper remain PLA."]}


def _numbers(values):
    return " ".join(f"{float(v):.17g}" for v in values)


def xml_text(material="pla", payload_kg=0.0, armature_scale=1.0):
    if not np.isfinite(payload_kg) or payload_kg < 0:
        raise ValueError("payload_kg must be finite and nonnegative")
    if not np.isfinite(armature_scale) or armature_scale < 0:
        raise ValueError("armature_scale must be finite and nonnegative")
    report = mass_report(material)
    root = ET.Element("mujoco", model="ARM_A1_4DOF")
    root.append(ET.Comment(" Simulation only. Regenerate: python -m arm4.model. All geometry/material/housing values ASSUMED. "))
    root.append(ET.Comment(" Ideal direct joint torques; diagonal geared rotor approximation N=8,Jm=2.5e-5. No carried-rotor coupling. "))
    ET.SubElement(root, "compiler", angle="radian", fusestatic="false", inertiafromgeom="false")
    option = ET.SubElement(root, "option", gravity=f"0 0 {-GRAVITY}", timestep="0.001", integrator="RK4")
    ET.SubElement(option, "flag", constraint="disable")
    default = ET.SubElement(root, "default")
    ET.SubElement(default, "joint", type="hinge", limited="true", damping="0",
                  frictionloss="0", armature=f"{ARMATURE*armature_scale:.17g}")
    ET.SubElement(default, "geom", contype="0", conaffinity="0", mass="0")
    ET.SubElement(default, "site", size="0.006", rgba="1 0 0 1")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 1.5", dir="0 1 -1")
    ET.SubElement(world, "geom", name="base", type="cylinder", pos="0 0 .035", size=".065 .035", rgba=".25 .25 .28 1")

    def body(parent, name, pos, joint_index):
        node = ET.SubElement(parent, "body", name=name, pos=_numbers(pos))
        ET.SubElement(node, "joint", name=JOINT_NAMES[joint_index],
                      axis="0 0 1" if joint_index == 0 else "0 -1 0",
                      range=_numbers(LIMITS[joint_index]))
        p = report["bodies"][name]
        inertia = np.asarray(p["inertia_kg_m2"])
        assert np.max(np.abs(inertia-np.diag(np.diag(inertia)))) < 1e-15
        ET.SubElement(node, "inertial", pos=_numbers(p["com_m"]),
                      mass=f"{p['mass_kg']:.17g}", diaginertia=_numbers(np.diag(inertia)))
        return node

    yaw = body(world, "yaw_turret", (0, 0, SHOULDER_HEIGHT), 0)
    ET.SubElement(yaw, "geom", type="cylinder", size=".045 .035", rgba=".35 .35 .4 1")
    upper = body(yaw, "upper_arm", (0, 0, 0), 1)
    ET.SubElement(upper, "geom", type="box", pos=f"{LENGTHS[0]/2} 0 0",
                  size=f"{(LENGTHS[0]-.044)/2} .013 .017", rgba=".15 .55 .8 1")
    ET.SubElement(upper, "geom", type="cylinder", pos=f"{LENGTHS[0]} 0 0",
                  size=".030 .020", euler="1.5707963267948966 0 0", rgba=".3 .3 .35 1")
    fore = body(upper, "forearm", (LENGTHS[0], 0, 0), 2)
    ET.SubElement(fore, "geom", type="box", pos=f"{LENGTHS[1]/2} 0 0",
                  size=f"{(LENGTHS[1]-.044)/2} .013 .017", rgba=".15 .7 .6 1")
    ET.SubElement(fore, "geom", type="cylinder", pos=f"{LENGTHS[1]} 0 0",
                  size=".030 .020", euler="1.5707963267948966 0 0", rgba=".3 .3 .35 1")
    gripper = body(fore, "gripper", (LENGTHS[1], 0, 0), 3)
    ET.SubElement(gripper, "geom", name="palm", type="box", pos=".020 0 0", size=".020 .035 .012", rgba=".8 .65 .2 1")
    for side, y in (("left", .025), ("right", -.025)):
        ET.SubElement(gripper, "geom", name=f"finger_{side}", type="box",
                      pos=f".060 {y} 0", size=".020 .004 .009", rgba=".85 .7 .25 1")
    ET.SubElement(gripper, "site", name="tool", pos=f"{LENGTHS[2]} 0 0")
    payload = ET.SubElement(gripper, "body", name="payload", pos=f"{LENGTHS[2]} 0 0")
    ET.SubElement(payload, "inertial", pos="0 0 0", mass=f"{payload_kg:.17g}", diaginertia="0 0 0")
    actuator = ET.SubElement(root, "actuator")
    for joint in JOINT_NAMES:
        ET.SubElement(actuator, "motor", name=f"torque_{joint}", joint=joint,
                      gear="1", ctrllimited="false", forcelimited="false")
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode") + "\n"


def load_model(payload_kg=0.0, material="pla", armature_scale=1.0):
    """Compile generated MJCF; 0 kg is a true fixed point body of zero inertia.

    Constraints are disabled, so joint ranges define the sampled workspace
    rather than contributing numerical limit forces to inverse dynamics.
    """
    return mujoco.MjModel.from_xml_string(xml_text(material, payload_kg, armature_scale))


def assert_xml_matches_generated(actual_xml):
    """Compare every XML element/attribute; permit decimal-format roundoff only."""
    def compare(actual, expected):
        if actual.tag != expected.tag or actual.attrib.keys() != expected.attrib.keys():
            raise AssertionError(f"XML element/attributes differ at {expected.tag}")
        for name, value in expected.attrib.items():
            candidate = actual.attrib[name]
            try:
                a = np.asarray([float(v) for v in candidate.split()])
                b = np.asarray([float(v) for v in value.split()])
            except ValueError:
                if candidate != value:
                    raise AssertionError(f"XML attribute {expected.tag}.{name} differs")
            else:
                np.testing.assert_allclose(a, b, rtol=1e-14, atol=1e-15,
                                           err_msg=f"XML attribute {expected.tag}.{name}")
        if len(actual) != len(expected):
            raise AssertionError(f"XML child count differs at {expected.tag}")
        for a, b in zip(actual, expected):
            compare(a, b)

    # ElementTree deliberately excludes comments; inertial/geometry/control
    # attributes and tree structure are all compared, including constraints.
    compare(ET.fromstring(actual_xml), ET.fromstring(xml_text()))


def assert_report_matches_generated(actual, expected):
    """Check all report fields with only floating-point roundoff tolerance."""
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys()
        for name in expected:
            assert_report_matches_generated(actual[name], expected[name])
    elif isinstance(expected, (list, tuple)):
        assert len(actual) == len(expected)
        for a, b in zip(actual, expected):
            assert_report_matches_generated(a, b)
    elif isinstance(expected, (float, int)):
        np.testing.assert_allclose(actual, expected, rtol=1e-14, atol=1e-15)
    else:
        assert actual == expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="check checked-in XML/report match generator")
    args = parser.parse_args()
    xml = xml_text()
    report = {material: mass_report(material) for material in ("pla", "petg", "aluminium")}
    report_text = json.dumps(report, indent=2) + "\n"
    if args.check:
        try:
            assert_xml_matches_generated((ROOT/"arm4.xml").read_text())
            assert_report_matches_generated(json.loads((ROOT/"mass_properties.json").read_text()), report)
        except AssertionError as exc:
            raise SystemExit(f"FAIL: generated XML or mass report is stale: {exc}") from exc
    else:
        (ROOT/"arm4.xml").write_text(xml)
        (ROOT/"mass_properties.json").write_text(report_text)
    model = load_model()
    print(f"Model OK: nq={model.nq}, reach={sum(LENGTHS):.3f} m, moving mass={report['pla']['moving_mass_excluding_payload_kg']:.6f} kg")


if __name__ == "__main__":
    main()
