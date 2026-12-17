# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d==4.0.0", "trimesh==5.2.5"]
# ///
"""競技機の MJCF を基準に左右の爪 STL と組立 GLB を生成する。作図単位は mm。"""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import manifold3d as md
import trimesh


HERE = Path(__file__).resolve().parent
MODEL = HERE.parent / "ros2/haru27_sim/models/gripper.xml"
TUBE_COLORS = {20: "#b1bfc9", 15: "#526c87", 10: "#3480b5"}


def dimensions(geom):
    position = tuple(round(1000 * float(v), 6) for v in geom.get("pos").split())
    size = tuple(round(2000 * float(v), 6) for v in geom.get("size").split())
    return position, size


def box(dims, center):
    return md.Manifold.cube(dims, center=True).translate(center)


def tube(dims, wall):
    # 端面までくり抜く。断面は角 R を省いた正方形。
    axis = dims.index(max(dims))
    inner = [d + 2 if i == axis else d - 2 * wall for i, d in enumerate(dims)]
    return md.Manifold.cube(dims, center=True) - md.Manifold.cube(inner, center=True)


def make_jaw(root, wall, clearance, hole):
    jaw = root.find(".//body[@name='gripper_left_jaw']")
    pad_center, pad_dims = dimensions(jaw.find("geom[@name='gripper_left_pad']"))
    arm_center, arm_dims = dimensions(jaw.find("geom"))
    arm_start = arm_center[1] - arm_dims[1] / 2
    x, _, z = arm_center
    tab = arm_dims[0] - 2 * (wall + clearance)
    if tab <= hole + 3:
        raise ValueError("ピン穴の上下に各1.5 mmを超える肉厚が必要です")

    # 横桟に角パイプの端を逃がす切欠きを作り、中空部に差し込むほぞを一体成形。
    jaw_part = box(pad_dims, pad_center)
    slot = arm_dims[0] + 2 * clearance
    jaw_part -= box((slot, 12, slot), (x, arm_start + 6 - clearance, z))
    jaw_part += box((tab, 30, tab), (x, arm_start + 13, z))
    arm = tube(arm_dims, wall).translate(arm_center)
    for offset in (8, 21):
        drill = md.Manifold.cylinder(14, hole / 2, quality=48, center=True)
        drill = drill.rotate((0, 90, 0)).translate((x, arm_start + offset, z))
        jaw_part -= drill
        arm -= drill

    # 前後の把持面の中心・寸法・角度は、グリッパの接触形状から直接取得。
    for name in ("front", "rear"):
        geom = jaw.find(f"geom[@name='gripper_left_lip_{name}']")
        center, dims = dimensions(geom)
        w, _, _, qz = map(float, geom.get("quat").split())
        yaw = math.degrees(2 * math.atan2(qz, w))
        jaw_part += md.Manifold.cube(dims, center=True).rotate((0, 0, yaw)).translate(center)
        # 爪の背面と横桟をつなぐ補強リブ。かご側に張り出さない。
        jaw_part += box((13, 11, 10), (center[0], center[1] + 7, z))
    return jaw_part, arm


def mesh(solid):
    if solid.status() != md.Error.NoError or len(solid.decompose()) != 1:
        raise ValueError("単一の閉じた立体になっていません")
    raw = solid.to_mesh()
    result = trimesh.Trimesh(raw.vert_properties[:, :3], raw.tri_verts)
    if not result.is_volume:
        raise ValueError("メッシュが閉じていません")
    return result


def generate(args):
    root = ET.parse(MODEL).getroot()
    scene = trimesh.Scene()
    assembly = {}
    out = args.out
    out.mkdir(parents=True, exist_ok=True)

    def add(name, solid, color, shift=(0, 0, 0)):
        solid = solid.translate(shift)
        for other_name, other in assembly.items():
            if (solid ^ other).volume() > 1e-5:
                raise ValueError(f"部品が干渉しています {other_name} / {name}")
        assembly[name] = solid
        # GLB は m、上方向 +Y。MJCF の (x,y,z) を (x,z,-y) に変換。
        part = mesh(solid.rotate((-90, 0, 0)))
        part.apply_scale(0.001)
        part.visual.vertex_colors = list(bytes.fromhex(color[1:])) + [255]
        scene.add_geometry(part, geom_name=name, node_name=name)

    jaw, arm = make_jaw(root, args.wall, args.clearance, args.hole)
    for side, sign, color in (("left", 1, "#ed8426"), ("right", -1, "#12958f")):
        def mirror(part):
            return part if sign == 1 else part.mirror((0, 1, 0))

        shift = (args.reach, -sign * args.close, args.lift)
        add(side + "_jaw", mirror(jaw), color, shift)
        add(side + "_arm", mirror(arm), TUBE_COLORS[10], shift)
        part = mesh(mirror(jaw))
        part.apply_translation(-part.bounds[0])
        path = out / f"jaw_{side}.stl"
        part.export(path)
        saved = trimesh.load_mesh(path)
        if not saved.is_volume or not math.isclose(saved.volume, jaw.volume(), rel_tol=1e-5):
            raise ValueError(f"{path.name} の書き出し検査に失敗しました")
        print(path.name, "mm", saved.extents.round(2), f"{saved.volume / 1000:.2f} cm³")

    for stage in ("frame", "carriage", "elevator"):
        body = root.find(f".//body[@name='gripper_{stage}']")
        shift = (args.reach if stage != "frame" else 0, 0, args.lift if stage == "elevator" else 0)
        for i, geom in enumerate(body.findall("geom")):
            pos, dims = dimensions(geom)
            if stage == "elevator":
                # MJCF で省略した案内溝。スライダと角パイプの取り合いを示す。
                s = 1 if pos[1] > 0 else -1
                solid = box(dims, pos)
                solid -= box((15.5, 15.5, 24), (230, s * 235, 150))
                solid -= box((10.5, 60, 10.5), (205, s * 215, 150))
                # 全開時の横桟が案内ブロックに入り込む3 mmと、奥行き1 mmの逃げ。
                solid -= box((62, 10, 10.5), (230, s * 189, 150))
                color = "#43576a"
            else:
                solid = tube(dims, args.wall).translate(pos)
                color = TUBE_COLORS[min(dims)]
            add(f"{stage}_{i}", solid, color, shift)
    path = out / "gripper.glb"
    scene.export(path)
    saved = trimesh.load_scene(path)
    if len(saved.geometry) != len(scene.geometry):
        raise ValueError("GLB の部品数が一致しません")
    print(path.name, len(saved.geometry), "parts")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wall", type=float, default=1.0, help="角パイプ肉厚 [mm]")
    parser.add_argument("--clearance", type=float, default=0.2, help="ほぞ片側の隙間 [mm]")
    parser.add_argument("--hole", type=float, default=3.2, help="横ピン穴径 [mm]")
    parser.add_argument("--reach", type=float, default=300, help="伸長量 [mm]")
    parser.add_argument("--lift", type=float, default=0, help="上昇量 [mm]")
    parser.add_argument("--close", type=float, default=45.7, help="片側の閉じ量 [mm]")
    parser.add_argument("--out", type=Path, default=HERE, help="出力先")
    args = parser.parse_args()
    if not (0 <= args.reach <= 300 and 0 <= args.lift <= 35 and 0 <= args.close <= 50):
        parser.error("可動範囲は伸長0～300、上昇0～35、閉じ量0～50 mmです")
    if not (0 < args.wall < 5 and 0 < args.clearance < 2 and 0 < args.hole < 10):
        parser.error("肉厚、隙間、穴径を確認してください")
    generate(args)
