# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d==4.0.0", "trimesh==5.2.5"]
# ///
"""球用空圧グリッパの MJCF から、取付穴付きの左右爪と組立図を作る。単位は mm。"""

import argparse
import math
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import manifold3d as md
import trimesh

from gripper import HERE, MODEL, box, dimensions, mesh, tube

sys.path.insert(0, str(MODEL.parent))
from build_match import ball_gripper


def make_jaw(body, hole):
    solid = md.Manifold()
    for geom in body.findall("geom"):
        if geom.get("type") == "capsule":
            ends = [1000 * float(x) for x in geom.get("fromto").split()]
            tip = md.Manifold.sphere(1000 * float(geom.get("size")), quality=32)
            solid += md.Manifold.batch_hull([tip.translate(ends[:3]), tip.translate(ends[3:])])
        else:
            pos, dims = dimensions(geom)
            solid += box(dims, pos)
    # M2.5 を下から締める。頭が横桟の下面から出ないように座ぐる。
    (_, y, z), (_, _, height) = dimensions(body.find("geom[@name='ball_left_bridge']"))
    for x in (-7.5, 7.5):
        through = md.Manifold.cylinder(height + 2, hole / 2, quality=48, center=True)
        recess = md.Manifold.cylinder(3.8, 2.6, quality=48)
        solid -= through.translate((x, y, z))
        solid -= recess.translate((x, y, z - height / 2 - 1))
    return solid


def generate(out, hole, close):
    out.mkdir(parents=True, exist_ok=True)
    slide = ET.Element("body")
    ball_gripper(slide, ET.Element("actuator"))
    hand = slide.find("body")
    left = make_jaw(hand.find("body[@name='ball_left_jaw']"), hole)
    parts = {}
    for geom in hand.findall("geom"):
        pos, dims = dimensions(geom)
        solid = tube(dims, 1).translate(pos) if geom.get("name") == "plunger" else box(dims, pos)
        parts[geom.get("name")] = solid, (159, 172, 185)
    for side, sign, color in (("left", 1, (237, 132, 38)), ("right", -1, (18, 149, 143))):
        jaw = left if sign == 1 else left.mirror((0, 1, 0))
        parts[f"ball_jaw_{side}"] = jaw.translate((0, -sign * close, 0)), color
        part = mesh(jaw)
        part.apply_translation(-part.bounds[0])
        path = out / f"ball_jaw_{side}.stl"
        part.export(path)
        saved = trimesh.load_mesh(path)
        if not saved.is_volume or not math.isclose(saved.volume, left.volume(), rel_tol=1e-5):
            raise ValueError(f"{path.name} の書き出し検査に失敗しました")
        print(path.name, "mm", saved.extents.round(2), f"{saved.volume / 1000:.2f} cm³")

    scene = trimesh.Scene()
    for name, (solid, color) in parts.items():
        for other, (piece, _) in parts.items():
            if other < name and (solid ^ piece).volume() > 1e-5:
                raise ValueError(f"部品が干渉しています {name} / {other}")
        part = mesh(solid.rotate((-90, 0, 0)))
        part.apply_scale(0.001)
        part.visual.vertex_colors = [*color, 255]
        scene.add_geometry(part, geom_name=name, node_name=name)
    path = out / "ball_gripper.glb"
    scene.export(path)
    if len(trimesh.load_scene(path).geometry) != len(parts):
        raise ValueError("GLB の部品数が一致しません")
    print(path.name, len(parts), "parts")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--close", type=float, default=24.5, help="片側の閉じ量 [mm]")
    parser.add_argument("--hole", type=float, default=2.8, help="M2.5 通し穴径 [mm]")
    parser.add_argument("--out", type=Path, default=HERE, help="出力先")
    args = parser.parse_args()
    if not (0 <= args.close <= 27 and 2.5 <= args.hole <= 3.2):
        parser.error("閉じ量は0～27 mm、通し穴径は2.5～3.2 mmです")
    generate(args.out, args.hole, args.close)
