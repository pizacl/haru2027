"""Sweep closed-loop match limits. Each case starts with a fresh world."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import itertools
import os
from pathlib import Path
import subprocess
import sys

PARAMS = ("speed", "accel", "jerk", "row_accel", "row_jerk", "carry_speed", "carry_accel", "carry_jerk",
          "voltage", "current", "resistance", "close_lead",
          "sensor_seed", "lidar_mask_deg", "lidar_bias_mm", "lanes", "supplies")
METRICS = ("time_s", "max_error_mm", "peak_mps", "peak_a20", "peak_motor_A",
           "peak_bus_A", "min_bus_V", "peak_tilt_deg", "max_tire_gap_mm")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runner", type=Path)
    parser.add_argument("scene", type=Path)
    parser.add_argument("tree", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--csv", type=Path)
    for param in PARAMS[:-2]:
        parser.add_argument("--" + param.replace("_", "-"), type=float, nargs="+")
    for name in ("lanes", "supplies"):
        parser.add_argument("--" + name, nargs="+", help="permutations of 1234, or all")
    args = parser.parse_args()
    for name in ("lanes", "supplies"):
        options = getattr(args, name)
        if options == ["all"]:
            setattr(args, name, ["".join(p) for p in itertools.permutations("1234")])
        elif options and any(sorted(p) != list("1234") for p in options):
            parser.error(f"--{name} expects permutations of 1234, or all")
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    command = [p.resolve(strict=True) for p in (args.runner, args.scene, args.tree)]

    def trial(values):
        env = os.environ.copy()
        for key, value in zip(PARAMS, values):
            name = "HARU_" + key.upper()
            if value is not None:
                env[name] = str(value)
            else:
                env.pop(name, None)
        result = subprocess.run(command, capture_output=True, text=True, env=env)
        summary = result.stdout.strip().splitlines()
        if result.returncode == 0 and summary and summary[-1].startswith("POSSESSION "):
            fields = dict(pair.split("=") for pair in summary[-1].split()[1:])
            return [*values, "ok", *(fields[k] for k in METRICS)]
        error = result.stderr.strip().splitlines()
        return [*values, error[-1] if error else "failed", *([""] * len(METRICS))]

    cases = itertools.product(*(getattr(args, p) or [None] for p in PARAMS))
    with ThreadPoolExecutor(args.jobs) as pool:
        out = args.csv.open("w", newline="") if args.csv else sys.stdout
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow((*PARAMS, "result", *METRICS))
        passed = 0
        for row in pool.map(trial, cases):
            writer.writerow(row)
            out.flush()
            passed += row[len(PARAMS)] == "ok"
        if args.csv:
            out.close()
        if not passed:
            raise SystemExit("No successful runs")


if __name__ == "__main__":
    main()
