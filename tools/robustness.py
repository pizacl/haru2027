"""Replayable, paired trials of the entire closed loop under combined deviations."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import os
from pathlib import Path
import random
import statistics
import subprocess
import tempfile
from xml.etree import ElementTree as ET

from sensitivity import variant

FACTORS = ("tire_friction", "jaw_friction", "ball_friction", "air_pressure", "valve_delay")
METRICS = ("time_s", "sensor_clear_s", "stop_s", "max_error_mm", "peak_mps",
           "peak_a20", "peak_motor_A", "max_tire_gap_mm")


def scenario(source, seed, ball_mm, front_mm, severity):
    rng = random.Random(seed)

    def vary(span):
        return round(1 + rng.uniform(-span, span) * severity, 6)

    factors = {key: vary(width) for key, width in zip(FACTORS, (.03, .04, .03, .04, .15))}
    for key, factor in factors.items():
        source = variant(source, key, factor)
    root = ET.fromstring(source)
    count = 0
    for body in root.findall("./worldbody/body"):
        name = body.get("name", "")
        if name.startswith("object_"):
            radius = ball_mm
        elif name.startswith("front_"):
            radius = front_mm
        else:
            continue
        # Move only the physical object. The estimator and planner still get
        # the nominal field layout. Each object's X and Y errors are independent.
        xyz = list(map(float, body.get("pos").split()))
        for axis in range(2):
            xyz[axis] += rng.uniform(-radius, radius) * .001 * severity
        body.set("pos", " ".join(map(str, xyz)))
        count += 1
    if count != 34:
        raise ValueError(f"expected 30 balls + 4 fronts, saw {count}")
    sensors = dict(sensor_seed=seed, sensor_noise=vary(.25),
                   lidar_bias_mm=round(rng.uniform(-3, 3) * severity, 4))
    return ET.tostring(root), factors, sensors


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("runner", "scene", "tree"):
        p.add_argument(name, type=Path)
    p.add_argument("--csv", type=Path, required=True)
    p.add_argument("--seed", type=int, default=101)
    p.add_argument("--trials", type=int, default=20)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--ball-mm", type=float, default=5)
    p.add_argument("--front-mm", type=float, default=6)
    p.add_argument("--severity", type=float, default=1.)
    p.add_argument("--paired", action="store_true", help="also run previous speed settings")
    p.add_argument("--require-all", action="store_true")
    args = p.parse_args()
    if (min(args.trials, args.jobs) < 1 or not 0 <= args.seed <= 2**32 - args.trials
            or not 0 <= args.severity <= 3 or not 0 <= args.ball_mm <= 30
            or not 0 <= args.front_mm <= 50):
        p.error("check trial count, seed and nonnegative physical deviations")
    source = args.scene.read_bytes()
    runner, tree = args.runner.resolve(strict=True), args.tree.resolve(strict=True)

    def trial(case):
        seed, profile = case
        xml, factors, sensors = scenario(source, seed, args.ball_mm, args.front_mm, args.severity)
        row = dict(profile=profile, **sensors, **factors, ball_mm=args.ball_mm,
                   front_mm=args.front_mm, severity=args.severity)
        # Do not inherit HARU_* overrides (especially oracle / ground truth).
        env = {k: v for k, v in os.environ.items() if not k.startswith('HARU_')}
        env.update({'HARU_' + k.upper(): str(v) for k, v in sensors.items()})
        env['HARU_PROFILE'] = profile
        with tempfile.TemporaryDirectory(prefix="haru27_trial_") as tmp:
            scene = Path(tmp) / "match.xml"
            scene.write_bytes(xml)
            try:
                run = subprocess.run([runner, scene, tree], text=True, capture_output=True,
                                     timeout=120, env=env)
            except subprocess.TimeoutExpired:
                return dict(row, result="timeout")
        summary = run.stdout.strip().splitlines()
        if run.returncode or not summary or not summary[-1].startswith("POSSESSION "):
            lines = run.stderr.strip().splitlines()
            return dict(row, result=lines[-1] if lines else f"exit {run.returncode}",
                        detail=lines[0] if len(lines) > 1 else "")
        result = dict(it.split("=", 1) for it in summary[-1].split()[1:])
        if any(result[k] != '4' for k in ('camp', 'fronts', 'lifts')):
            return dict(row, result="incomplete score")
        return dict(row, result="ok", **{k: result[k] for k in METRICS})

    profiles = ["previous", "race"] if args.paired else ["race"]
    cases = [(s, name) for s in range(args.seed, args.seed+args.trials) for name in profiles]
    times = {name: [] for name in profiles}
    fields = ["profile", "sensor_seed", "sensor_noise", "lidar_bias_mm", *FACTORS,
              "ball_mm", "front_mm", "severity", "result", "detail", *METRICS]
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    with args.csv.open('w', newline='') as f, ThreadPoolExecutor(args.jobs) as pool:
        out = csv.DictWriter(f, fields, lineterminator='\n')
        out.writeheader()
        for row in pool.map(trial, cases):
            out.writerow(row)
            f.flush()
            if row['result'] == 'ok':
                times[row['profile']].append(float(row['time_s']))
            else:
                print(row['profile'], row['sensor_seed'], row['result'], flush=True)
    for profile, values in times.items():
        stats = f"median={statistics.median(values):.3f}s max={max(values):.3f}s" if values else ""
        print(f"{profile}: {len(values)}/{args.trials} {stats}")
    return int(not times["race"] or (args.require_all and len(times["race"]) != args.trials))


if __name__ == '__main__':
    raise SystemExit(main())
