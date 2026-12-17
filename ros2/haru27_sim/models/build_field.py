"""Generate the 2027 competition field from robocon_field's standalone MJCF."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET


# Metres, drawing 1.00 p.3. Preserve upstream body names, not their old Y values.
LANES = (
    ("front_0", -2.943), ("front_2000", -0.981),
    ("front_4000", 0.981), ("front_6000", 2.943),
)
HALF_LANE = 0.481
HALF_WALL = 0.019
HEAD_INNER, HEAD_OUTER = 1.138, 1.538


def vector(*values):
    return " ".join(f"{v:.12g}" for v in values)


def add_layout(world):
    def wall(name, x, y, dx, dy):
        ET.SubElement(world, "geom", type="box", name=name,
                      material="timber_y_e1b67f" if dy > dx else "timber_e1b67f",
                      pos=vector(x, y, 0.0445), size=vector(dx, dy, 0.0445))

    ET.SubElement(world, "geom", type="box", name="box_0001", material="vinyl_438b52",
                  pos="0 0 -0.0325", size="3.5 3.462 0.0325")
    for sign in (-1, 1):
        wall(f"end_{sign}", sign * (3.5 - HALF_WALL), 0, HALF_WALL, 3.424)
        wall(f"side_{sign}", 0, sign * (3.462 - HALF_WALL), 3.5, HALF_WALL)

    # Each gap between two open lanes is enclosed by four rails.
    for i, ((_, lower), (_, upper)) in enumerate(zip(LANES, LANES[1:])):
        y = (lower + upper) / 2
        half_gap = (upper - lower) / 2 - HALF_LANE
        for sign in (-1, 1):
            wall(f"rail_{i}_{sign}", 0, y + sign * (half_gap - HALF_WALL),
                 HEAD_OUTER, HALF_WALL)
            wall(f"divider_{i}_{sign}", sign * (HEAD_OUTER - HALF_WALL), y,
                 HALF_WALL, half_gap - 2 * HALF_WALL)

    # The 400 mm dimension runs between the outside edges of the two 38 mm lines.
    inner, outer = HEAD_INNER + HALF_WALL, HEAD_OUTER - HALF_WALL
    for name, y in LANES:
        for i, x in enumerate((-outer, -inner, 0, inner, outer)):
            ET.SubElement(world, "geom", {"class": "mark"}, type="box",
                          name=f"{name}_line_{i}", material="tape_f9faf5",
                          pos=vector(x, y, 0.000825), size=vector(0.019, HALF_LANE, 0.000175))


def geom_mass(geom):
    """Recover the upstream mass from explicit MuJoCo primitive dimensions."""
    if "mass" in geom.attrib:
        return float(geom.attrib["mass"])
    size = list(map(float, geom.attrib["size"].split()))
    if geom.get("type") == "box":
        volume = 8 * math.prod(size)
    elif geom.get("type") == "cylinder":
        if "fromto" in geom.attrib:
            ends = list(map(float, geom.attrib["fromto"].split()))
            length = math.dist(ends[:3], ends[3:])
        else:
            length = 2 * size[1]
        volume = math.pi * size[0] ** 2 * length
    else:
        raise ValueError(f"Unsupported upstream basket geometry: {geom.get('type')}")
    return volume * float(geom.attrib["density"])


def refine_basket(body):
    """Retain the upstream body, free joint and mass, refining the grasp surfaces."""
    # The 16-sided upstream rim has little overhang and protruding corners.
    # Model a 32-sided rolled lip with room for the fingers underneath.
    geoms = body.findall("geom")
    total = math.fsum(geom_mass(geom) for geom in geoms)
    for geom in geoms:
        body.remove(geom)
    # Estimated mass fractions for the plate, ribs, wire ends and rim are 25:34:1:15.
    unit = total / 75
    ET.SubElement(body, "geom", type="cylinder", material="steel_8996a2", group="1",
                  size="0.110 0.005", pos="0 0 0.005", mass=vector(25 * unit),
                  solref="0.006 1", solimp="0.95 0.99 0.001")
    count = 32
    # Tangential boxes meet at the vertices of an inscribed regular polygon.
    # The clear aperture is 271 mm, the maximum outside diameter is 295 mm.
    outer = 0.1475 * math.cos(math.pi / count)
    inner = 0.1355
    radius = (outer + inner) / 2
    half_length = 0.1475 * math.sin(math.pi / count)
    for i in range(count):
        angle = math.tau * i / count
        c, s = math.cos(angle), math.sin(angle)
        ET.SubElement(body, "geom", type="capsule", material="steel_becbd1", group="1",
                      fromto=vector(0.107 * c, 0.107 * s, 0.010, 0.131 * c, 0.131 * s, 0.338),
                      size="0.003", mass=vector(34 * unit / count))
        # A small turned-over wire joins each rib to the inside of the rim.
        ET.SubElement(body, "geom", type="capsule", material="steel_becbd1", group="1",
                      fromto=vector(0.131 * c, 0.131 * s, 0.3395, 0.136 * c, 0.136 * s, 0.3395),
                      size="0.0015", mass=vector(unit / count))
        ET.SubElement(body, "geom", type="box", material="steel_8996a2", group="1",
                      pos=vector(radius * c, radius * s, 0.344), euler=vector(0, 0, 360 * i / count),
                      size=vector((outer - inner) / 2, half_length, 0.006),
                      mass=vector(15 * unit / count), solref="0.006 1", solimp="0.95 0.99 0.001")


def build(source, output):
    if source.resolve() == output.resolve():
        raise ValueError("Use a separate output file to preserve the upstream scene")
    tree = ET.parse(source)
    root = tree.getroot()
    world = root.find("worldbody")
    if root.get("model") != "haru_2027_operation_of_handling" or world is None:
        raise ValueError("Expected the upstream haru/2027_operation_of_handling scene")
    root.set("model", "haru27_competition_field")
    # Keep the original materials, camera, lights, backdrop, plant markers, start
    # and base markings. Replace only the wooden frames, floor and trench lines.
    balls = world.findall("body/geom[@type='sphere']")
    if len(balls) != 30:
        raise ValueError("Expected 30 supplies")
    for geom in balls:
        # Bit 2 identifies supplies while still colliding with the field and each other.
        # Estimated 3 mm rolling resistance suppresses slow creep on the basket floor.
        geom.attrib.update(contype="2", conaffinity="3", condim="6",
                           friction="0.85 0.005 0.003", solref="0.006 1")
    for child in world.findall("geom"):
        if child.get("class") == "studio":
            continue
        if child.get("class") == "mark" and abs(float(child.attrib["pos"].split()[0])) > HEAD_OUTER:
            continue
        world.remove(child)
    add_layout(world)
    for name, y in (*LANES, ("camp_red", None), ("camp_blue", None)):
        body = world.find(f"body[@name='{name}']")
        if body is None or body.find("freejoint") is None:
            raise ValueError(f"Missing movable basket {name}. Check the submodule revision.")
        if y is not None:
            body.set("pos", vector(0, y, 0))
        refine_basket(body)
    ET.indent(tree, space="  ")
    tree.write(output, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    build(args.input, args.output)
