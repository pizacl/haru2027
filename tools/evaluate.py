"""Summarize settled drive goals and final basket projections from a match log."""
import argparse
import csv
import math
from pathlib import Path
import statistics

import mujoco as mj
import numpy as np


def load_rows(path):
    with path.open(newline="") as file:
        yield from csv.DictReader(file)


def drive_summary(path):
    # Include the entire run, through the final stop. Currents are equivalent
    # motor values. Only the bus channels are suitable for estimating energy.
    log = np.genfromtxt(path, names=True, delimiter=",", dtype=None, encoding="utf-8")
    dt = np.diff(log["time_s"], prepend=0.0)
    if not np.allclose(dt, 0.002, rtol=0, atol=1e-8):
        raise ValueError("Incomplete 500 Hz drive log")
    currents = np.column_stack([log[name + "_A"] for name in ("fl", "fr", "rl", "rr")])
    rms = np.sqrt(np.mean(currents**2, axis=0))
    exposure = dt @ np.any(np.abs(currents) > 30, axis=1)
    energy = dt @ (log["bus_A"] * log["bus_V"]) / 3600
    print(f"Drive peaks  {log['speed_mps'].max():.3f} m/s  "
          f"{log['accel_20ms_mps2'].max():.3f} m/s² (20 ms)  "
          f"tilt={log['tilt_deg'].max():.3f}°  gap={log['max_tire_gap_mm'].max():.3f} mm")
    print(f"Motors  peak={np.abs(currents).max():.2f} A  "
          f"RMS FL/FR/RL/RR={np.round(rms, 2)} A  any >30 A for {exposure:.3f} s")
    print(f"Drive bus  min={log['bus_V'].min():.2f} V  "
          f"peak={log['bus_A'].max():.2f} A  energy={energy:.3f} Wh")


def basket_edges(model, data, body):
    """Project every rim, rib and disc onto the field X axis."""
    left, right = math.inf, -math.inf
    for g in range(body.geomadr[0], body.geomadr[0] + body.geomnum[0]):
        size = model.geom_size[g]
        axis = data.geom_xmat[g].reshape(3, 3)[0]
        kind = model.geom_type[g]
        if kind == mj.mjtGeom.mjGEOM_BOX:
            extent = np.abs(axis) @ size
        elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
            extent = np.linalg.norm(axis[:2]) * size[0] + abs(axis[2]) * size[1]
        elif kind == mj.mjtGeom.mjGEOM_CAPSULE:
            extent = size[0] + abs(axis[2]) * size[1]
        else:
            raise ValueError(f"Unknown basket primitive {kind}")
        center = data.geom_xpos[g, 0]
        left, right = min(left, center - extent), max(right, center + extent)
    return left, right


def evaluate(directory):
    events = list(load_rows(directory / "events.csv"))
    if not events or events[-1]["possession"] != "1":
        raise ValueError("Run ended without possession")
    win = next(float(e["time_s"]) for e in events if e["possession"] == "1")
    goals = list(load_rows(directory / "goals.csv"))
    print(f"Possession at {win:.3f} s, {len(goals)} goals")
    for key in ("reference_s", "actual_s", "error_mm", "yaw_rad"):
        values = sorted(abs(float(row[key])) for row in goals)
        p95 = values[math.ceil(0.95 * len(values)) - 1]
        print(f"{key:14} mean={statistics.mean(values):.6f}  "
              f"median={statistics.median(values):.6f}  p95={p95:.6f}  max={max(values):.6f}")
    if "plan_us" in goals[0]:
        costs = [float(row["plan_us"]) / 1000 for row in goals]
        print(f"Online planning [ms]  median={statistics.median(costs):.3f}  max={max(costs):.3f}")
    if (directory / "drive.csv").exists():
        drive_summary(directory / "drive.csv")

    model = mj.MjModel.from_xml_path(str(directory / "match.xml"))
    data = mj.MjData(model)
    with (directory / "frames.csv").open(newline="") as file:
        reader = csv.reader(file)
        next(reader)
        final = None
        for row in reader:
            final = row
    if not final or float(final[0]) < win or len(final) != model.nq + 5:
        raise ValueError("Incomplete or mismatched replay")
    data.qpos[:] = np.asarray(final[5:], dtype=float)
    mj.mj_forward(model, data)
    print(f"Front placement at {float(final[0]):.3f} s  [mm]")
    for i, name in enumerate(("front_6000", "front_4000", "front_2000", "front_0"), 1):
        body = model.body(name)
        left, right = basket_edges(model, data, body)
        x, y = data.body(name).xpos[:2]
        error = math.hypot(x - 1.338, y - body.pos[1])
        margin = min(left - 1.176, 1.500 - right)
        print(f"{i}  x={x*1000:.2f}  y={y*1000:+.2f}  "
              f"center_error={error*1000:.2f}  x_margin={margin*1000:.2f}")
        if margin < 0:
            raise ValueError(f"{name} no longer inside head")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=Path("runs"))
    evaluate(parser.parse_args().directory)
