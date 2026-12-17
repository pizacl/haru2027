"""Replay static scans at recorded poses to locate self-occlusion.

For mount inspection only. Online range generation interpolates the chassis
motion during each scan. This tool freezes all bodies at the same instant.
"""
import argparse
from collections import Counter
import csv
from pathlib import Path

import mujoco as mj
import numpy as np


def check(run):
    model = mj.MjModel.from_xml_path(str(run / "match.xml"))
    data = mj.MjData(model)
    base = model.body("base_link").id
    robot = model.body_rootid[model.geom_bodyid] == base
    # Exclude invisible contact proxies and the background plane just as
    # PlanarLidar does. Only this offline copy uses geometry IDs for scoring.
    alpha = model.geom_rgba[:, 3].copy()
    material = model.geom_matid >= 0
    alpha[material] = model.mat_rgba[model.geom_matid[material], 3]
    model.geom_group[:] = (alpha == 0) | (model.geom_type == mj.mjtGeom.mjGEOM_PLANE)
    mask = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    angles = np.linspace(-135., 135., 1081)
    bearings = np.deg2rad(180. + angles)
    rays = np.column_stack((np.cos(bearings), np.sin(bearings), np.zeros_like(bearings)))
    ids = np.empty(len(rays), np.int32)
    distance = np.empty(len(rays))
    blocked = np.zeros(len(rays), bool)
    bodies = Counter()
    coverage = []
    with (run / "frames.csv").open() as stream:
        rows = csv.reader(stream)
        start = next(rows).index("q0")
        for row in rows:
            data.qpos[:] = np.asarray(row[start:], float)
            mj.mj_forward(model, data)
            rot = data.xmat[base].reshape(3, 3)
            pos = data.xpos[base] + rot @ [-.320, 0., .072-.160]
            mj.mj_multiRay(model, data, pos, (rays @ rot.T).ravel(), mask, True,
                           -1, ids, distance, None, len(ids), 30.)
            own = (ids >= 0) & robot[ids]
            near = (ids >= 0) & ~own & (distance < .100)
            blocked |= own
            bodies.update(model.geom_bodyid[ids[own]])
            coverage.append([own.mean(), near.mean()])
    if not coverage:
        raise ValueError("No replay frames")
    n = len(coverage) * len(ids)
    print(f"{len(coverage)} frames, {n} rays")
    for label, values in zip(("self", "other <100 mm"), np.asarray(coverage).T * 100):
        print(f"{label} (%) mean={values.mean():.3f} min={values.min():.3f} "
              f"max={values.max():.3f} initial={values[0]:.3f}")
    for body, count in bodies.most_common():
        print(f"{model.body(body).name} {100*count/n:.3f}%")
    for start, end in np.flatnonzero(np.diff(np.r_[False, blocked, False])).reshape(-1, 2):
        print(f"self at least once, degrees from rear: {angles[start]} to {angles[end-1]}")
    with (run / "scans.csv").open() as stream:
        scans = list(csv.DictReader(stream))
    if scans:
        accepted = sum(int(r["accepted"]) for r in scans)
        minimum = min(int(r["inliers"]) for r in scans)
        print(f"online scans accepted={accepted}/{len(scans)} min_inliers={minimum}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, default=Path("runs"), nargs="?")
    check(parser.parse_args().run)
