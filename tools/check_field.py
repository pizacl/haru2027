"""上流の春ロボコン2027フィールドを無操作で1秒進め、初期配置と数値の健全性を確認する。

図面との差は参考表示にとどめる。ロボットの動作や競技の成否は判定しない。
"""

from math import dist, isclose, isfinite
from pathlib import Path

import mujoco


ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "external/robocon_field/haru/2027_operation_of_handling/scene.xml"
# 公式図面の上側（+Y）から順に、上流の body 名、初期 Y、図面から推定した Y [m]。
LANES = (
    ("front_6000", 3.0, 2.943),
    ("front_4000", 1.0, 0.981),
    ("front_2000", -1.0, -0.981),
    ("front_0", -3.0, -2.943),
)


def check_layout(model: mujoco.MjModel) -> None:
    plants = [(x, y) for x in (3312, 3012, 2712) for y in (-600, 600)]
    plants += [(2412, y) for y in range(-600, 601, 150)]
    expected = {name: (0.0, y, 0.0) for name, y, _ in LANES}
    expected.update(camp_red=(-1.713, 0.0, 0.0), camp_blue=(1.713, 0.0, 0.0))
    for first, sign, material in ((80, -1, "rubber_e04442"), (183, 1, "rubber_2866c4")):
        for i, (x, y) in enumerate(plants):
            name = f"object_{first + 2 * i:04d}"
            expected[name] = (sign * x / 1000, y / 1000, 0.0325)
            geom = model.body_geomadr[model.body(name).id]
            if (
                model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_SPHERE
                or model.geom_matid[geom] != model.mat(material).id
            ):
                raise ValueError(f"{name}: 球の形状またはチーム色が不一致")

    actual = {
        model.body(model.jnt_bodyid[j]).name
        for j in range(model.njnt)
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
    }
    if actual != expected.keys():
        raise ValueError(f"自由剛体名の差分: {sorted(actual ^ expected.keys())}")
    for name, pos in expected.items():
        mass = 0.030 if name.startswith("object_") else 0.750
        if not isclose(model.body(name).mass[0], mass, abs_tol=1e-6):
            raise ValueError(f"{name}: 質量が {mass} kg から変化")
        if not isclose(dist(model.body(name).pos, pos), 0.0, abs_tol=1e-6):
            raise ValueError(f"{name}: 初期位置 {model.body(name).pos} != {pos}")


def main() -> None:
    if not SCENE.is_file():
        raise SystemExit("scene.xml がありません。git submodule update --init --recursive を実行してください。")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    check_layout(model)
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    steps = round(1.0 / dt)
    mujoco.mj_step(model, data, nstep=steps)
    if not isclose(data.time, 1.0) or any(data.warning.number):
        raise RuntimeError(f"1秒の進行に失敗: t={data.time}, warnings={data.warning.number}")
    if not all(isfinite(v) for state in (data.qpos, data.qvel, data.qacc) for v in state):
        raise RuntimeError("状態に非有限値があります")

    print(f"MuJoCo {mujoco.__version__}  dt={dt:g} s  {steps} steps  t={data.time:.3f} s")
    for prefix, label in (("object_", "サプライ 赤15・青15"), ("front_", "フロント 4"),
                          ("camp_", "キャンプ 2")):
        masses = {
            model.body_mass[i]
            for i in range(model.nbody)
            if model.body(i).name.startswith(prefix)
        }
        print(f"{label}  質量 [g/個] = " + ", ".join(f"{m * 1000:.3f}" for m in sorted(masses)))
    print("トレンチ    body          上流Y [m]  図面推定Y [m]（参考）")
    for i, (name, _, estimate) in enumerate(LANES, 1):
        print(f"第{i}         {name:<12}  {model.body(name).pos[1]:+7.3f}    {estimate:+7.3f}")


if __name__ == "__main__":
    main()
