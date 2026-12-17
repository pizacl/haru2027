"""Compare two successful 25 Hz run_match logs over start to first possession.

    python tools/compare_motion.py runs/baseline runs --plot runs/motion.png

All derivatives are local cubic fits to seven samples (240 ms span). Rates
are estimates from qpos, not the instantaneous peaks of the 500 Hz plant.
"""
import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np


DT = 0.04
LEGS = ("fl", "fr", "rl", "rr")


def derivatives(samples):
    """Savitzky-Golay derivatives with one-sided fits at the two boundaries."""
    n = len(samples)
    if n < 7:
        raise ValueError("Need at least seven frames")
    centers = np.clip(np.arange(n), 3, n - 4)
    windows = np.lib.stride_tricks.sliding_window_view(samples, 7, axis=0)
    design = np.vander(np.arange(-3, 4) * DT, 4, increasing=True)
    coeff = (windows @ np.linalg.pinv(design).T)[centers - 3]
    t = ((np.arange(n) - centers) * DT)[:, None]
    _, b, c, d = np.moveaxis(coeff, -1, 0)
    return b + 2*c*t + 3*d*t**2, 2*c + 6*d*t, 6*d


def stops(speed, yaw_rate, edges):
    """Contiguous holds of at least 200 ms, counted once per interval."""
    slow = (speed < 0.04) & (np.abs(yaw_rate) < 0.08)
    transitions = np.diff(slow.astype(int), prepend=0, append=0)
    starts, ends = edges[transitions == 1], edges[transitions == -1]
    return [(a, b) for a, b in zip(starts, ends) if b - a >= 0.2 - 1e-9]


@dataclass
class Run:
    metrics: dict
    time: np.ndarray
    xy: np.ndarray
    lanes: list
    signals: list
    holds: list


def rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def analyze(directory, model_path=None):
    events = rows(directory / "events.csv")
    if not events or events[-1]["possession"] != "1":
        raise ValueError(f"{directory}: no final possession")
    win = next(float(e["time_s"]) for e in events if e["possession"] == "1")
    model = mj.MjModel.from_xml_path(str(model_path or directory / "match.xml"))
    base = int(model.joint("base_free").qposadr[0])
    steering = [int(model.joint(f"{leg}_steer").qposadr[0]) for leg in LEGS]
    indices = [*range(base, base + 7), *steering]
    with (directory / "frames.csv").open(newline="") as file:
        reader = csv.reader(file)
        header = next(reader)
        if header[5:] != [f"q{i}" for i in range(model.nq)]:
            raise ValueError(f"{directory}: frame columns do not match model")
        values = np.array([[row[0], *(row[i + 5] for i in indices)] for row in reader], float)
    time = values[:, 0]
    if (not np.isfinite(values).all() or not 0 <= time[0] <= DT or time[-1] < win
            or not np.allclose(np.diff(time), DT, rtol=0, atol=1e-6)):
        raise ValueError(f"{directory}: incomplete or irregular 25 Hz replay")
    # Interpolate the path endpoint to the event. Keep all observations after
    # the event out of the derivative fits and use the exact win for time bins.
    endpoint = [np.interp(win, time, values[:, i]) for i in (1, 2)]
    values = values[time <= win]
    time, xy = values[:, 0], values[:, 1:3]
    edges = np.r_[0, (time[1:] + time[:-1]) / 2, win]
    w, x, y, z = values[:, 4:8].T
    yaw = np.unwrap(np.arctan2(2*(w*z + x*y), w*w + x*x - y*y - z*z))
    steer = np.unwrap(values[:, 8:], axis=0)
    v, a, j = derivatives(np.column_stack((xy, yaw, steer)))
    speed, accel, jerk = (np.linalg.norm(series[:, :2], axis=1) for series in (v, a, j))
    steering_rate = np.abs(v[:, 3:])
    path = np.vstack((xy, endpoint))
    moving = speed >= 0.20
    cross = np.abs(v[:, 0]*a[:, 1] - v[:, 1]*a[:, 0])
    curvature = cross[moving] / speed[moving]**3
    holds = stops(speed, v[:, 2], edges)
    # Settling checks use only goals completed by the win, not the final
    # retreat target if the robot had already cleared all eight head zones.
    goals = [g for g in rows(directory / "goals.csv")
             if float(g["start_s"]) + float(g["actual_s"]) <= win + 1e-6]
    metrics = {
        "possession_s": win,
        "distance_m": np.linalg.norm(np.diff(path, axis=0), axis=1).sum(),
        "stop_s": sum(b - a for a, b in holds),
        "stop_count": len(holds),
        "speed_p95_m_s": np.percentile(speed, 95),
        "speed_peak_m_s": speed.max(),
        "curvature_p95_1_m": np.percentile(curvature, 95) if curvature.size else np.nan,
        "steer_total_rad": np.dot(steering_rate.sum(axis=1), np.diff(edges)),
        "settled_goals": len(goals),
        "goal_max_mm": max((float(g["error_mm"]) for g in goals), default=np.nan),
        "goal_max_yaw_mrad": max((abs(float(g["yaw_rad"])) * 1e3 for g in goals), default=np.nan),
    }
    for key, signal in (("accel_m_s2", accel), ("jerk_m_s3", jerk), ("steer_rad_s", steering_rate)):
        metrics[f"{key}_rms"] = np.sqrt(np.mean(signal**2))
        metrics[f"{key}_p95"] = np.percentile(signal, 95)
    lanes = [model.body(f"front_{i}").pos[1] for i in (6000, 4000, 2000, 0)]
    return Run(metrics, time, path, lanes, [speed, accel, jerk, steering_rate.max(axis=1)], holds)


def change(old, new):
    return f"{(new/old - 1)*100:+.1f}%" if old and np.isfinite(old + new) else "n/a"


def plot(runs, output):
    from PIL import Image, ImageDraw, ImageFont

    width, height = 1680, 1490
    image = Image.new("RGB", (width, height), "#f3f6f8")
    draw = ImageDraw.Draw(image)
    ink, muted, grid = "#152f43", "#52697b", "#d7e1e8"
    colors = ("#3e678f", "#bc4f1d")
    japanese = Path("/usr/share/fonts/opentype/ipaexfont-gothic/ipaexg.ttf")
    jp = japanese.exists()
    fonts = {}

    def label(x, y, text, size=20, color=ink, anchor="lm", bold=False):
        face = str(japanese) if jp and not text.isascii() else (
            "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")
        if (face, size) not in fonts:
            try:
                fonts[face, size] = ImageFont.truetype(face, size)
            except OSError:
                fonts[face, size] = ImageFont.load_default(size=size)
        draw.text((x, y), text, fill=color, font=fonts[face, size], anchor=anchor)

    names = ("変更前", "変更後") if jp else ("Before", "After")
    draw.rectangle((0, 0, width, 86), fill=ink)
    label(45, 44, "独立4輪ステアリングの走行比較" if jp else "Swerve drive comparison",
          35, "white", bold=True)
    label(width-42, 44, "HARU 2027    /    RED    /    25 Hz", 20, "#d5e5ee", "rm", True)
    cards = (("possession_s", "ポゼッション", "Possession", "s"),
             ("stop_s", "停止時間", "Stopped", "s"),
             ("jerk_m_s3_rms", "並進ジャーク RMS", "Translation jerk RMS", "m/s³"),
             ("steer_rad_s_p95", "操舵角速度 p95", "Steering rate p95", "rad/s"))
    for i, (key, ja, en, unit) in enumerate(cards):
        left = 36 + i*406
        draw.rounded_rectangle((left, 108, left+390, 244), 14, fill="white")
        label(left+18, 137, ja if jp else en, 21, muted)
        values = [run.metrics[key] for run in runs]
        for k, value in enumerate(values):
            label(left+18+k*178, 183, f"{value:.3f}", 31, colors[k], bold=True)
        arrow = left + 152
        draw.line((arrow, 183, arrow+18, 183), fill=muted, width=2)
        draw.line((arrow+11, 177, arrow+18, 183, arrow+11, 189), fill=muted, width=2)
        label(left+18, 220, unit, 17, muted)
        label(left+367, 220, change(*values), 19, ink, "rm", True)

    # Two aligned traces per quantity. Each uses the same time and value
    # scales for both runs, with no time warping or post-finish zero padding.
    finish = max(r.metrics["possession_s"] for r in runs)
    end = 10 * np.ceil(finish / 10)
    xl, xr = 135, 1135
    xt = lambda t: xl + (xr - xl) * t / end
    titles = (("並進速度", "Speed", "m/s"), ("並進加速度", "Acceleration", "m/s²"),
              ("並進ジャーク", "Jerk", "m/s³"), ("4輪の最大操舵角速度", "Peak steering rate", "rad/s"))
    for i, (ja, en, unit) in enumerate(titles):
        top = 266 + i*278
        draw.rounded_rectangle((36, top, 1160, top+266), 14, fill="white")
        peak = max(1, np.ceil(max(r.signals[i].max() for r in runs)))
        label(56, top+29, ja if jp else en, 22, bold=True)
        label(xr, top+29, f"0 – {peak:.0f} {unit}", 18, muted, "rm")
        for k, run in enumerate(runs):
            y = top+129 + 92*k
            label(57, y-37, names[k], 18, colors[k], bold=True)
            if i == 0:
                for start, stop in run.holds:
                    draw.rectangle((xt(start), y-73, xt(stop), y), fill="#e6ecef")
            for t in range(0, int(end)+1, 10):
                draw.line((xt(t), y-74, xt(t), y), fill=grid)
                if k == 1:
                    label(xt(t), y+21, f"{t} s" if t == end else str(t), 15, muted, "mm")
            draw.line((xl, y, xr, y), fill=grid)
            # Supersample traces to preserve subpixel steps at the 25 Hz cadence.
            trace = Image.new("RGBA", (3*(xr-xl+4), 3*78))
            points = list(zip(3*(xt(run.time)-xl+2), 3*(75-73*run.signals[i]/peak)))
            ImageDraw.Draw(trace).line(points, fill=colors[k], width=5, joint="curve")
            trace = trace.resize((xr-xl+4, 78), Image.Resampling.LANCZOS)
            image.paste(trace, (xl-2, y-75), trace)

    for k, run in enumerate(runs):
        top = 266 + k*556
        draw.rounded_rectangle((1178, top, 1644, top+544), 14, fill="white")
        label(1200, top+32, names[k] + ("の軌跡" if jp else " path"), 22, colors[k], bold=True)
        label(1620, top+32, f"{run.metrics['distance_m']:.2f} m", 20, ink, "rm", True)
        scale = 65
        px = lambda x: 1474 + scale*x
        py = lambda y: top+290 - scale*y
        draw.rectangle((px(-3.5), py(3.5), px(1.6), py(-3.5)), fill="#f2f5f7", outline=grid)
        for index, lane in enumerate(run.lanes, 1):
            draw.rectangle((px(-1.54), py(lane+0.48), px(1.54), py(lane-0.48)),
                           fill="#d9e4ea")
            draw.rectangle((px(1.138), py(lane+0.48), px(1.538), py(lane-0.48)),
                           fill="#afd6c5")
            label(px(1.54)+13, py(lane), str(index), 16, muted)
        points = list(zip(px(run.xy[:, 0]), py(run.xy[:, 1])))
        draw.line(points, fill=colors[k], width=4, joint="curve")
        for i, color in ((0, "white"), (-1, ink)):
            x, y = points[i]
            draw.ellipse((x-6, y-6, x+6, y+6), fill=color, outline=ink, width=2)

    notes = (("シミュレーション時刻 [s]。速度グラフの灰色は0.20秒以上の停止。軌跡は白丸が開始、黒丸がポゼッション成立時。",
              "Simulation seconds. Shaded speed intervals show stops of at least 0.20 s. Open / filled circles mark start / possession."),
             ("25 Hzの記録を7点の局所3次式で微分。短いピークは平滑化される。操舵角速度のp95は全4輪・全時刻で集計。",
              "Seven-sample cubic derivatives at 25 Hz smooth brief peaks. Steering p95 pools all four modules across the run."))
    for i, (ja, en) in enumerate(notes):
        label(46, 1411 + i*34, ja if jp else en, 18, muted)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--baseline-model", type=Path, help="override baseline/match.xml")
    parser.add_argument("--candidate-model", type=Path, help="override candidate/match.xml")
    parser.add_argument("--plot", type=Path, help="save a PNG comparison")
    parser.add_argument("--csv", type=Path, help="save all scalar metrics")
    args = parser.parse_args()
    runs = [analyze(args.baseline, args.baseline_model), analyze(args.candidate, args.candidate_model)]
    table = [("metric", "before", "after", "change")]
    for key, before in runs[0].metrics.items():
        after = runs[1].metrics[key]
        table.append((key, f"{before:.5f}", f"{after:.5f}", change(before, after)))
    for row in table:
        print("{:23} {:>12} {:>12} {:>9}".format(*row))
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="") as file:
            csv.writer(file, lineterminator="\n").writerows(table)
    if args.plot:
        plot(runs, args.plot)


if __name__ == "__main__":
    main()
