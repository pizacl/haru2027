"""Check the RGB-D assembly against the moving parts of a recorded match."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import mujoco as mj
import numpy as np


def rays(stride):
    # Same registered 320 x 180 pinhole image as the simulation sensor.
    v, u = np.mgrid[0:180:stride, 0:320:stride] + stride / 2
    local = np.column_stack((u.ravel() - 160, 90 - v.ravel(), np.full(u.size, -232.5)))
    return local / np.linalg.norm(local, axis=1)[:, None]


def views(data):
    # Compare optical poses on the exact same robot, including hand sensors.
    # The new mast is behind the previous optical centre.
    base = data.body("base_link")
    r = base.xmat.reshape(3, 3)
    yaw, down = np.deg2rad([-4.5, 25])
    s, c, sp, cp = np.sin(yaw), np.cos(yaw), np.sin(down), np.cos(down)
    axes = np.array([[s, -c, 0], [sp*c, sp*s, cp], [-cp*c, -cp*s, sp]])
    yield base.xpos + r @ [-.120, .080, .510], r @ axes.T
    cam = data.cam("rgbd")
    yield cam.xpos, cam.xmat.reshape(3, 3)


def trace(model, data, origin, dirs, mask=None):
    ids = np.empty(len(dirs), np.int32)
    distances = np.empty(len(dirs))
    mj.mj_multiRay(model, data, origin, dirs.ravel(), mask, True, -1, ids, distances,
                   None, len(dirs), 3.)
    return ids, distances


def compare(model, data, run, times):
    # Geometry IDs are used only for offline visibility scoring. The online
    # detector sees RGB and depth only. Count even returns inside min range.
    robot = model.body_rootid[model.geom_bodyid] == model.body("base_link").id
    model.geom_group[:] = robot  # this isolated check owns the loaded model
    without_robot = np.array([1, 0, 0, 0, 0, 0], np.uint8)
    events = {}
    with (run / "targets.csv").open() as stream:
        for row in csv.DictReader(stream):
            slot = int(row["slot"])
            ball = row["kind"] == "ball"
            if not ball and row["kind"] != "front":
                continue
            name = f"object_{slot:04d}" if ball else f"front_{(4-slot)*2000}"
            frame = int(np.argmin(abs(times - float(row["time_s"]))))
            events.setdefault(frame, []).append(model.body(name).id)
    coarse, full = rays(4), rays(1)
    stages = defaultdict(list)
    print("self-occlusion (%)    previous -> current")
    with (run / "frames.csv").open() as stream:
        rows = csv.reader(stream)
        start = next(rows).index("q0")
        for k, row in enumerate(rows):
            data.qpos[:] = np.asarray(row[start:], float)
            mj.mj_forward(model, data)
            coverage, visible = [], []
            for origin, rot in views(data):
                dirs = coarse @ rot.T
                ids, _ = trace(model, data, origin, dirs)
                coverage.append(100 * np.mean((ids >= 0) & robot[ids]))
                if k not in events:
                    continue
                # Re-render without self to measure the projected pixels lost
                # to self-occlusion, excluding targets outside the image.
                dirs = full @ rot.T
                ids, _ = trace(model, data, origin, dirs)
                ref, z = trace(model, data, origin, dirs, without_robot)
                counts = []
                for body in events[k]:
                    target = (ref >= 0) & (model.geom_bodyid[ref] == body)
                    if model.body(body).name.startswith("front_"):
                        height = origin[2] + z * dirs[:, 2]
                        target &= (height >= .3405) & (height <= .3485)
                    counts.append((np.count_nonzero(target & (ids == ref)), target.sum()))
                visible.append(counts)
            stages[row[1]].append(coverage)
            if visible:
                def summary(counts):
                    seen, possible = np.asarray(counts).sum(axis=0)
                    return f"{seen}/{possible} px, min {min(c[0] for c in counts)}"
                label = "balls" if len(events[k]) > 1 else model.body(events[k][0]).name
                print(f"{row[0]}s {label}  {coverage[0]:.2f} -> {coverage[1]:.2f}  "
                      f"visible: {summary(visible[0])} -> {summary(visible[1])}")
    stages["all"] = [v for frames in stages.values() for v in frames]
    for stage, values in stages.items():
        before, after = np.mean(values, axis=0)
        print(f"{stage:18} {len(values):4} frames  {before:5.2f} -> {after:5.2f}")


def inspection_pairs(model, root, mount):
    """Group the nearest neighbours by mount and by relative motion."""
    owners = model.geom_bodyid
    robot = model.body_rootid[owners] == root
    fixed = model.body_weldid[owners] == root
    moving = np.flatnonzero(robot & ~fixed)
    if not len(moving):
        raise ValueError("no moving robot geometry")
    yield "main", [(a, b) for a in mount for b in moving]

    # Earlier runs predate the hand camera. If present, both solids must be
    # rigidly attached to the boom, whose own brackets are intentional mates.
    hand = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, "drop_" + part)
            for part in ("mount", "housing")]
    if max(hand) < 0 and mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, "drop_rgbd") < 0:
        return
    boom = model.body_weldid[model.body("boom").id]
    for a in hand:
        if a < 0 or model.body_weldid[owners[a]] != boom:
            raise ValueError("expected drop_mount and drop_housing on the camera boom")
        for kind, mask in (("fixed", fixed), ("moving", robot & ~fixed), ("field", ~robot)):
            candidates = np.flatnonzero(mask & (model.body_weldid[owners] != boom))
            if len(candidates):
                yield f"{model.geom(a).name}/{kind}", [(a, b) for b in candidates]


def check(run, xml=None, compare_previous=False):
    model = mj.MjModel.from_xml_path(str(xml or run / "match.xml"))
    data = mj.MjData(model)
    root = model.body("base_link").id
    mount = [model.geom(name).id for name in ("rgbd_post", "rgbd_bracket", "rgbd_housing")]
    groups = dict(inspection_pairs(model, root, mount))
    mj.mj_forward(model, data)
    # All three camera solids are boxes. Project the half extents onto world Z.
    extents = np.abs(data.geom_xmat[mount].reshape(-1, 3, 3)) @ model.geom_size[mount, :, None]
    upper = (data.geom_xpos[mount] + extents[:, :, 0]).max(axis=0)
    top, left = upper[2], upper[1] - data.xpos[root, 1]
    print(f"mass={model.body_subtreemass[root]:.3f} kg  "
          f"initial_com={data.subtree_com[root, 2]*1000:.2f} mm  "
          f"mount_top={top*1000:.2f} mm  mount_left={left*1000:.2f} mm")
    nearest = {}
    contacts = {}
    times = []
    with (run / "frames.csv").open() as stream:
        rows = csv.reader(stream)
        header = next(rows)
        first = header.index("q0")
        if header[first:] != [f"q{i}" for i in range(model.nq)]:
            raise ValueError("model and recorded joint positions do not match")
        for count, row in enumerate(rows, 1):
            times.append(float(row[0]))
            data.qpos[:] = np.asarray(row[first:], dtype=float)
            if not np.isfinite(data.qpos).all():
                raise ValueError(f"invalid joint position at {row[0]} s")
            mj.mj_forward(model, data)
            for group, pairs in groups.items():
                for a, b in pairs:
                    distance = mj.mj_geomDistance(model, data, a, b, 12., None)
                    if group not in nearest or distance < nearest[group][0]:
                        nearest[group] = distance, row[0], row[1], a, b
                    if distance <= 0 and ((a, b) not in contacts or distance < contacts[a, b][0]):
                        contacts[a, b] = distance, row[0], row[1], a, b
    if not nearest:
        raise ValueError("no recorded frames")

    def describe(record):
        distance, time, stage, a, b = record
        body = model.body(model.geom_bodyid[b]).name or "world"
        part = model.geom(b).name or f"geom[{b}]"
        return (f"min_gap={distance*1000:.3f} mm  at={time} s ({stage})  "
                f"{model.geom(a).name} / {body}/{part}")

    print(f"frames={count}  {describe(nearest.pop('main'))}")
    for group, record in nearest.items():
        print(f"{group:20} {describe(record)}")
    for record in contacts.values():
        print(f"CONTACT {describe(record)}")
    if contacts or top > .700:
        raise SystemExit("camera assembly touches another part or exceeds starting height")
    if compare_previous:
        compare(model, data, run, np.asarray(times))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, default=Path("runs"), nargs="?")
    parser.add_argument("--model", type=Path, help="replay the log on an alternate match XML")
    parser.add_argument("--compare", action="store_true",
                        help="compare with the original guide-mounted camera using targets.csv")
    args = parser.parse_args()
    check(args.run, args.model, args.compare)
