#!/usr/bin/env python3
"""Resolve the passive linkage angles of quadruped_cad.urdf.

Commands are radians unless --degrees is supplied. The JSON positions are
always radians and can be used as the position field of a ROS JointState.
Gazebo uses the closure joints in the URDF to solve the same constraints.
"""

import argparse
import json
import math
from functools import cache
from pathlib import Path
import xml.etree.ElementTree as ET


LEGS = ("RF", "LF", "RB", "LB")
DEFAULT_URDF = Path(__file__).resolve().parents[1] / "URDF_1/urdf/quadruped_cad.urdf"


def vector(text):
    return tuple(map(float, text.split()))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b))


def normal(v):
    length = math.hypot(*v)
    return tuple(x / length for x in v)


def angle(a, b):
    return math.atan2(cross(a, b), dot(a, b))


def rotate(p, center, radians):
    x, z = sub(p, center)
    c, s = math.cos(radians), math.sin(radians)
    return add(center, (c * x - s * z, s * x + c * z))


def close_loop(pivot, input_pin, reference_input, reference_output, radius, rod_length):
    # Select the same circle intersection as the assembled CAD reference.
    branch = cross(sub(reference_input, pivot), sub(reference_output, pivot))
    dx, dz = sub(input_pin, pivot)
    distance = math.hypot(dx, dz)
    if abs(branch) <= 1e-12 or not abs(radius - rod_length) < distance < radius + rod_length:
        raise ValueError("The linkage cannot close away from a toggle point")
    along = (radius**2 - rod_length**2 + distance**2) / (2 * distance)
    across = math.copysign(math.sqrt(max(0, radius**2 - along**2)), branch)
    return add(pivot, ((along * dx - across * dz) / distance,
                       (along * dz + across * dx) / distance))


class Linkage:
    """Close both linkage loops in each leg’s plane at the CAD reference pose."""

    def __init__(self, urdf):
        robot = urdf if isinstance(urdf, ET.Element) else ET.parse(urdf).getroot()
        self.joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}
        closures = {j.attrib["name"]: j for j in robot.findall("gazebo/joint")}
        self.inputs = tuple(f"Joint{i}_{leg}" for leg in LEGS for i in (1, 2, 3))
        placements = {}
        for joint in self.joints.values():
            parent, child = (joint.find(t).attrib["link"] for t in ("parent", "child"))
            origin = joint.find("origin")
            if any(vector(origin.attrib["rpy"])):
                raise ValueError("The home joint frames must be aligned")
            placements[child] = (parent, vector(origin.attrib["xyz"]))

        @cache
        def position(link):
            if link == "base_link":
                return (0., 0., 0.)
            parent, delta = placements[link]
            return add(position(parent), delta)

        def attachment(closure):
            joint = closures[closure]
            return add(position(joint.findtext("child")), vector(joint.findtext("pose"))[:3])

        self.pins = {}
        self.servo_signs = {}
        for leg in LEGS:
            def axis(prefix):
                return normal(vector(self.joints[f"{prefix}_{leg}"].find("axis").attrib["xyz"]))

            pitch = axis("Joint2")
            servo_alignment = dot(pitch, axis("Joint3"))
            if abs(servo_alignment) < 1 - 1e-8:
                raise ValueError(f"Joint3_{leg} axis must be parallel to Joint2_{leg}")
            self.servo_signs[leg] = math.copysign(1, servo_alignment)
            for prefix in ("RockerJoint", "DriveRodJoint", "KneeRodJoint", "KneeJoint"):
                if math.dist(axis(prefix), pitch) > 1e-6:
                    raise ValueError(f"{prefix}_{leg} must share the leg’s pitch direction")

            # The assembled hip may be tilted. Project to the actual leg plane.
            reference = (1., 0., 0.) if abs(pitch[0]) < .9 else (0., 0., 1.)
            projection = dot(reference, pitch)
            u = normal(tuple(x - projection * a for x, a in zip(reference, pitch)))
            ax, ay, az = pitch
            ux, uy, uz = u
            v = (ay * uz - az * uy, az * ux - ax * uz, ax * uy - ay * ux)
            self.pins[leg] = tuple((dot(p, u), dot(p, v)) for p in (
                position(f"Thigh_{leg}"),
                position(f"KneeServo_{leg}"),
                position(f"DriveRod_{leg}"),
                attachment(f"DriveClosure_{leg}"),
                position(f"KneeRod_{leg}"),
                position(f"Calf_{leg}"),
                attachment(f"KneeClosure_{leg}"),
            ))

    def check_limit(self, joint_name, value):
        limits = self.joints[joint_name].find("limit")
        if not (float(limits.attrib["lower"]) - 1e-10 <= value
                <= float(limits.attrib["upper"]) + 1e-10):
            raise ValueError(f"{joint_name} is outside its URDF limits")
        return value

    def solve(self, commands):
        unknown = set(commands).difference(self.inputs)
        if unknown:
            raise ValueError(f"Unknown actuator(s): {', '.join(sorted(unknown))}")
        angles = {name: self.check_limit(name, commands.get(name, 0.)) for name in self.inputs}
        for leg in LEGS:
            p, h, b0, c0, d0, k0, e0 = self.pins[leg]
            q2 = angles[f"Joint2_{leg}"]
            q3 = self.servo_signs[leg] * angles[f"Joint3_{leg}"]

            b = rotate(b0, h, q3)
            c = close_loop(p, b, b0, c0, math.dist(p, c0), math.dist(b0, c0))
            rocker = angle(sub(c0, p), sub(c, p))
            d = rotate(d0, p, rocker)
            k = rotate(k0, p, q2)
            # Keep the reference branch while the thigh pivot moves.
            reference_d = add(k, sub(d0, k0))
            reference_e = add(k, sub(e0, k0))
            e = close_loop(k, d, reference_d, reference_e, math.dist(k0, e0), math.dist(d0, e0))

            values = {
                "RockerJoint": rocker,
                "DriveRodJoint": angle(sub(c0, b0), sub(c, b)) - q3,
                "KneeRodJoint": angle(sub(e0, d0), sub(e, d)) - rocker,
                "KneeJoint": angle(sub(e0, k0), sub(e, k)) - q2,
            }
            for prefix, value in values.items():
                name = f"{prefix}_{leg}"
                angles[name] = self.check_limit(name, math.atan2(math.sin(value), math.cos(value)))
        return angles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--degrees", action="store_true", help="Read input angles in degrees")
    parser.add_argument("commands", nargs="*", metavar="JOINT=ANGLE")
    args = parser.parse_args()
    try:
        commands = {}
        for command in args.commands:
            name, value = command.split("=", 1)
            if name in commands:
                raise ValueError(f"{name} is commanded more than once")
            value = float(value)
            commands[name] = math.radians(value) if args.degrees else value
        angles = Linkage(args.urdf).solve(commands)
    except (ValueError, OSError, ET.ParseError) as exc:
        parser.error(str(exc))
    print(json.dumps({"name": list(angles), "position": list(angles.values())}))


if __name__ == "__main__":
    main()
