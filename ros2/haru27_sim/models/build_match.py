"""Assemble a competition robot on the upstream field or the drawing-based variant."""
import argparse
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import build_field

HERE = Path(__file__).resolve().parent
ALUMINIUM = "0.69 0.75 0.80 1"
PRINT = "0.95 0.38 0.08 1"


def box(parent, name, center, dims, mass, color=PRINT):
    return ET.SubElement(parent, "geom", name=name, type="box",
                         pos=build_field.vector(*center),
                         size=build_field.vector(*(s / 2 for s in dims)),
                         rgba=color, mass=str(mass))


def tube(parent, name, center, edge, length, axis):
    # Square aluminium tube, 1 mm wall. Outer envelope for contact.
    width = edge / 1000
    dims = [width] * 3
    dims[axis] = length
    mass = 2700 * (width ** 2 - (width - 0.002) ** 2) * length
    box(parent, name, center, dims, mass, ALUMINIUM)
    return mass


def mount(parent, name, center, dims, color=PRINT):
    # Rigid fixings are represented by the mass of their parent assembly.
    geom = box(parent, name, center, dims, 0, color)
    geom.attrib.update(contype="0", conaffinity="0")


def rgbd_camera(base):
    # The rear of the left chassis rail carries a 15 mm square mast. The
    # oblique view looks past the loaded boom and sees both sides of the rim.
    post = tube(base, "rgbd_post", (-.273, .290, .2225), 15, .545, 2)
    box(base, "rgbd_bracket", (-.273, .290, .4992), (.028, .064, .0084), .015)
    yaw, down = math.radians(-10), math.radians(18)
    c, s, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(down), math.sin(down)
    # MuJoCo camera axes are right, up, back. The image plane is 1 mm
    # forward of the housing so its own surface cannot mask the RGB-D rays.
    axes = build_field.vector(s, -c, 0, sp * c, sp * s, cp)
    lens = (-.2575, .2875, .515)
    ET.SubElement(base, "camera", name="rgbd", pos=build_field.vector(*lens),
                  xyaxes=axes, fovy=str(math.degrees(2 * math.atan(180 / 465))))
    center = tuple(a - .0135 * b for a, b in zip(lens, (cp * c, cp * s, -sp)))
    housing = box(base, "rgbd_housing", center, (.090, .025, .025), .075,
                  ".13 .16 .20 1")
    housing.set("xyaxes", axes)
    return post + .015 + .075


def ball_gripper(slide, actuators):
    # The local origin is the intended centre of a 65 mm ball. The 450 mm
    # plunger extends above both bearings throughout the 403 mm travel.
    hand = ET.SubElement(slide, "body", name="ball_gripper", pos="0 0 -0.3175")
    ET.SubElement(hand, "joint", name="elevator", type="slide", axis="0 0 1",
                  range="-0.160 0.243", armature="0.06")
    tube(hand, "plunger", (0, 0, 0.054 + 0.450 / 2), 10, 0.450, 2)
    box(hand, "ball_cylinder", (0, 0, 0.0465), (0.040, 0.132, 0.015), 0.155, ALUMINIUM)
    box(hand, "ball_stop", (0, 0, 0.036), (0.032, 0.032, 0.006), 0.012)
    for s, side in ((1, "left"), (-1, "right")):
        name = "ball_" + side
        jaw = ET.SubElement(hand, "body", name=name + "_jaw")
        ET.SubElement(jaw, "joint", name=name, type="slide", axis=f"0 {-s} 0",
                      range="0 0.027", stiffness="200", damping="12", armature="0.015")
        box(jaw, name + "_bridge", (0, s * .059, .034), (.040, .010, .010), .014)
        for x, end in ((.016, "front"), (-.016, "rear")):
            box(jaw, name + "_" + end, (x, s * .059, .010), (.008, .008, .040), .006)
            # Two rounded toes per jaw bear against the lower hemisphere.
            ET.SubElement(jaw, "geom", name=name + "_" + end + "_toe", type="capsule",
                          fromto=build_field.vector(x, s * .059, -.009, x, s * .0525, -.016),
                          size=".004", mass=".003", rgba=PRINT, priority="1",
                          friction=".9 .002 .0001", solref=".006 1", solimp=".95 .99 .001")
        # Single-acting cylinder with a return spring. Command is the valve
        # duty fraction. The filtered pressure produces up to 8 N per jaw.
        ET.SubElement(actuators, "general", name=name + "_cmd", joint=name, ctrlrange="0 1",
                      dyntype="filterexact", dynprm=".025", gainprm="8", forcerange="0 8")


def chassis(robot, base):
    # Give the ball the true 25 mm tyre width, retaining the smooth floor contact.
    for body in base.findall("body/body"):
        for geom in body.findall("geom"):
            if geom.get("class") == "haru_wheel":
                geom.set("conaffinity", "2")
            else:
                geom.set("contype", "4")
    for geom in base.findall("geom"):
        base.remove(geom)
    base.remove(base.find("site[@name='front_marker']"))
    # Keep the wheel and manipulator datums at their original heights. Drop
    # the 20 mm frame to 100 mm above the floor around the four steering bays.
    frame_z = -.060
    # Redistribute the original 5.4 kg equipment allowance, including the
    # battery, tray, brackets, drivers, wiring and additional frame members.
    equipment_mass = 5.4 - 3.0 - rgbd_camera(base)
    for s, side in ((1, "left"), (-1, "right")):
        tube(base, side + "_rail", (0, s * 0.29, frame_z), 20, 0.640, 0)
        tube(base, side + "_cross", (s * 0.31, 0, frame_z), 20, 0.560, 1)
        equipment_mass -= tube(base, side + "_inner_rail", (.040, s * .145, frame_z),
                               20, .520, 0)
        # The truck spans two steering modules and carries the basket rails.
        tube(base, side + "_truck", (s * 0.21, 0, -0.021), 20, 0.560, 1)
        for sign in (-1, 1):
            # Leave the rear tank clear of the two risers under the truck.
            mount(base, f"{side}_riser_{sign}", (s * .208, sign * .145, -.0405),
                  (.016, .020, .019))
            mount(base, f"{side}_upright_{sign}", (s * .21, sign * .290, -.0305),
                  (.020, .020, .039))
        mast_mass = tube(base, side + "_mast", (.165, s * .075, .150), 20, .400, 2)
        equipment_mass -= mast_mass * .060 / .400
        tube(base, side + "_guide", (0.035, s * 0.036, 0.350), 15, 0.490, 0)
        box(base, side + "_bracket", (0.165, s * 0.075, 0.347), (0.045, 0.071, 0.04), 0.055)
        mount(base, side + "_tray_spacer", (-.025, s * .145, -.073), (.350, .020, .006))
    # The tray has 15 mm of clearance over a 65 mm ball. All hardware on
    # it sits inside the two longitudinal members, away from the tyre sweep.
    box(base, "equipment_tray", (-.025, 0, -.078), (.350, .310, .004), 0, ALUMINIUM)
    box(base, "battery_6s", (-.119, 0, -.048), (.156, .246, .056), 3.0, "0.12 0.18 0.24 1")
    box(base, "equipment", (.024, 0, -.051), (.116, .246, .050), equipment_mass,
        "0.18 0.31 0.35 1")
    box(base, "valve_block", (.120, 0, -.056), (.042, .072, .040), .18)
    ET.SubElement(base, "geom", name="air_tank", type="cylinder", size=".04 .140",
                  zaxis="0 1 0", pos="-.260 0 -.040", mass=".68", rgba=ALUMINIUM)
    for s in (-1, 1):
        box(base, f"tank_mount_{s}", (-.280, s * .095, -.082), (.080, .032, .004), 0)
        mount(base, f"tank_spacer_{s}", (-.310, s * .095, -.075), (.020, .032, .010))
    mount(base, "mast_cross", (.165, 0, frame_z), (.020, .270, .020), ALUMINIUM)
    for body in base.findall("body"):
        x, y, _ = map(float, body.get("pos").split())
        mount(base, body.get("name") + "_socket", (x, y, -0.038), (0.044, 0.044, 0.014))
    # The moving 15 mm boom passes through two 17 mm square bearing openings.
    for i, x in enumerate((0.232, 0.264)):
        for s in (-1, 1):
            mount(base, f"bearing_{i}_cap_{s}", (x, 0, 0.35 + s * 0.0125),
                  (0.022, 0.087, 0.008))
            mount(base, f"bearing_{i}_side_{s}", (x, s * 0.0185, 0.35),
                  (0.022, 0.020, 0.017))
    # Keep the guide and its moving carriage separated by the bearing clearance.
    slide = ET.SubElement(base, "body", name="boom", pos="0.30 0 0.35")
    ET.SubElement(slide, "joint", name="reach", type="slide", axis="1 0 0",
                  range="0 0.34", armature="0.16")
    tube(slide, "extension", (-0.222, 0, 0), 15, 0.400, 0)
    # The 10 mm square plunger passes through a 12 mm square opening.
    for s in (-1, 1):
        box(slide, f"rod_guide_x_{s}", (s * .014, 0, 0), (.016, .045, .034), .155)
        box(slide, f"rod_guide_y_{s}", (0, s * .01425, 0), (.012, .0165, .034), .035)
    # Close-range, registered RGB + depth on the right of the telescopic
    # carriage. Look down and inward past the ball cylinder and the open jaws.
    tilt = math.radians(27)
    c, s = math.cos(tilt), math.sin(tilt)
    axes = build_field.vector(1, 0, 0, 0, c, s)
    lens = (0, -.096, -.006)
    ET.SubElement(slide, "camera", name="drop_rgbd", pos=build_field.vector(*lens),
                  xyaxes=axes, fovy=str(math.degrees(2 * math.atan(40 / 52))))
    housing = box(slide, "drop_housing", (0, lens[1]-.008*s, lens[2]+.008*c),
                  (.032, .018, .014), .019, ".13 .16 .20 1")
    housing.set("xyaxes", axes)
    box(slide, "drop_mount", (0, -.055, .004), (.012, .065, .008), .008)
    actuators = robot.find("actuator")
    ET.SubElement(actuators, "position", name="reach_cmd", joint="reach",
                  kp="3500", kv="95", forcerange="-55 55")
    ET.SubElement(actuators, "position", name="elevator_cmd", joint="elevator",
                  kp="1600", kv="34", forcerange="-22 22")
    ball_gripper(slide, actuators)


def build(source, output, drawing=False):
    if source.resolve() == output.resolve():
        raise ValueError("Use a separate output file to preserve the upstream scene")
    if drawing:
        build_field.build(source, output)
        tree = ET.parse(output)
    else:
        tree = ET.parse(source)
        # Keep every upstream primitive, inertia, free joint and starting pose.
        # Give thin basket floors stiffer contacts, and distinguish the balls
        # for wheel-side collisions and rolling resistance.
        for body in tree.findall("./worldbody/body"):
            name = body.get("name", "")
            if name.startswith(("front_", "camp_", "object_")):
                for geom in body.findall("geom"):
                    geom.attrib.update(solref=".006 1", solimp=".95 .99 .001")
                    if name.startswith("object_"):
                        geom.attrib.update(contype="2", conaffinity="3", condim="6",
                                           friction=".85 .005 .003")
    root = tree.getroot()
    root.set("model", "haru27_match")
    # Surveyed map metadata, independent of any free joint's initial position.
    ET.SubElement(ET.SubElement(root, "custom"), "numeric", name="lane_step",
                  data="0.981" if drawing else "1.0")
    robot = ET.parse(HERE / "robot.xml").getroot()
    base = robot.find("worldbody/body")
    chassis(robot, base)
    gripper = ET.parse(HERE / "gripper.xml").getroot()
    for part in gripper:
        if part.tag == "body":
            base.append(part)
        else:
            root.append(part)
    root.extend(robot)
    ET.indent(tree, space="  ")
    tree.write(output, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--drawing", action="store_true", help="use estimated lane and rim dimensions")
    args = parser.parse_args()
    build(args.input, args.output, args.drawing)
