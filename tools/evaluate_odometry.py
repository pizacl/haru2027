"""500 Hzの推定姿勢・速度を同時刻のシミュレーション真値と比較する。"""
import argparse
import csv
import math
from pathlib import Path
from typing import NamedTuple
from unicodedata import east_asian_width

DT = 0.002
INPUT = ("time_s x_m y_m yaw_rad odom_x_m odom_y_m odom_yaw_rad "
         "vx_mps vy_mps w_rad_s odom_vx_mps odom_vy_mps odom_w_rad_s residual_mps").split()
METRICS = ("position_error_mm", "yaw_error_deg", "velocity_error_mps",
           "angular_velocity_error_rad_s", "residual_mps")


class Sample(NamedTuple):
    time: float
    stage: str
    errors: tuple[float, ...]


def rows(path, label, columns):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        headers = reader.fieldnames or []
        missing = {label, *columns} - set(headers)
        if missing:
            raise ValueError(f"{path} に必要な列がありません {', '.join(sorted(missing))}")
        if len(headers) != len(set(headers)):
            raise ValueError(f"{path} に同名の列があります")
        for row in reader:
            where = f"{path} {reader.line_num}行目"
            if None in row or None in row.values() or not row[label].strip():
                raise ValueError(f"{where} の列数または {label} が不正です")
            try:
                values = [float(row[key]) for key in columns]
            except ValueError as e:
                raise ValueError(f"{where} に数値以外の値があります") from e
            if not all(map(math.isfinite, values)):
                raise ValueError(f"{where} に非有限値があります")
            yield where, row[label].strip(), values


def read_samples(path):
    samples = []
    for where, stage, values in rows(path, "stage", INPUT):
        t, x, y, yaw, ox, oy, oyaw, vx, vy, w, ovx, ovy, ow, residual = values
        if not samples and min(abs(t), abs(t - DT)) > 1e-7:
            raise ValueError(f"{where} の開始時刻が0秒または0.002秒ではありません")
        if samples and abs(t - samples[-1].time - DT) > 1e-7:
            raise ValueError(f"{where} で500 Hzの時系列が途切れています")
        # Both velocity vectors already use the body frame. A reversal with
        # identical speed must still count as an error.
        errors = (1000 * math.hypot(ox - x, oy - y),
                  abs(math.degrees(math.remainder(oyaw - yaw, math.tau))),
                  math.hypot(ovx - vx, ovy - vy), abs(ow - w), residual)
        if residual < 0 or not all(map(math.isfinite, errors)):
            raise ValueError(f"{where} の誤差または残差が不正です")
        samples.append(Sample(t, stage, errors))
    if not samples:
        raise ValueError(f"{path} にサンプルがありません")
    return samples


def stops(path, samples):
    result = []
    for where, goal, (start, duration) in rows(path, "goal", ["start_s", "actual_s"]):
        t = start + duration
        if start < 0 or duration <= 0 or t > samples[-1].time + 1e-6:
            raise ValueError(f"{where} の停止時刻が不正または記録範囲外です")
        i = round((t - samples[0].time) / DT)
        if not 0 <= i < len(samples) or abs(samples[i].time - t) > 1e-6:
            raise ValueError(f"{where} の停止時刻に対応するサンプルがありません")
        if samples[i].stage != goal or (result and start < result[-1].time - 1e-6):
            raise ValueError(f"{where} の目標名または走行区間が記録と一致しません")
        result.append(samples[i])
    if not result:
        raise ValueError(f"{path} に停止目標がありません")
    return result


def summary(samples):
    columns = list(zip(*(s.errors for s in samples)))
    rms = [math.hypot(*col) / math.sqrt(len(col)) for col in columns]
    return rms, [max(col) for col in columns]


def run_status(path, end):
    if not path.exists():
        return "ポゼッション判定の記録なし"
    for where, _, (time, won) in rows(path, "stage", ["time_s", "possession"]):
        if time < 0 or time > end + 1e-6 or won not in (0, 1):
            raise ValueError(f"{where} の時刻または判定が不正です")
        if won:
            return f"ポゼッション成立 {time:.3f} s"
    return "記録区間内にポゼッション成立なし"


def report(samples, goals, status):
    def width(text):
        return sum(2 if east_asian_width(c) in ("W", "F") else 1 for c in text)

    def heading():
        labels = ("位置[mm]", "ヨー角[°]", "並進速度[m/s]", "角速度[rad/s]", "車輪残差[m/s]")
        print(" " * 26 + "".join(" " * (15 - width(s)) + s for s in labels))

    def line(label, values):
        print(label + " " * max(1, 26 - width(label)) + "".join(f"{v:15.6f}" for v in values))

    print(f"500 Hz  {len(samples)}点  記録終了 {samples[-1].time:.3f} s  {status}")
    worst = max(samples, key=lambda s: s.errors[0])
    print(f"位置誤差の最大値は{worst.time:.3f} sの {worst.stage} で{worst.errors[0]:.3f} mm。")
    print("先頭4列は同時刻の真値との差。速度は車体座標で比較。末列は推定器の残差。")
    heading()
    rms, peak = summary(samples)
    line("記録全体 RMS", rms)
    line("記録全体 最大", peak)
    line("終了時", samples[-1].errors)
    stages = {}
    for sample in samples:
        stages.setdefault(sample.stage, []).append(sample)
    print("\n動作別（同じ動作を全区間で集計）")
    heading()
    for stage, group in stages.items():
        rms, peak = summary(group)
        line(f"{stage} RMS", rms)
        line(f"{stage} 最大", peak)
    if goals:
        print(f"\n停止目標{len(goals)}件の到着時刻と推定誤差（目標座標への追従誤差とは別）")
        heading()
        for i, goal in enumerate(goals, 1):
            line(f"{i:2} {goal.time:7.3f}s {goal.stage}", goal.errors)
        rms, peak = summary(goals)
        line("停止時 RMS", rms)
        line("停止時 最大", peak)
    else:
        print("\ngoals.csv がないため停止時の集計を省略しました。")


def plot(path, samples, goals, status):
    """縦線が停止時刻。各区間の極値を残しながらSVGの点数を抑える。"""
    end = max(DT, samples[-1].time)
    stride = max(1, math.ceil(len(samples) / 960))

    def x(t):
        return 180 + 960 * t / end

    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1180 660">',
           '<rect width="1180" height="660" fill="white"/>',
           '<g font-family="sans-serif" fill="#1c3443" font-size="15">',
           '<text x="24" y="32" font-size="21">推定姿勢・速度と真値の差</text>',
           f'<text x="430" y="32">{status}</text>']
    if goals:
        svg.append('<text x="1140" y="32" text-anchor="end">縦線は各目標での停止時刻</text>')
    for goal in goals:
        svg.append(f'<path d="M{x(goal.time):.2f} 52v550" stroke="#d2dce2"/>')
    labels = ("位置 [mm]", "ヨー角 [°]", "並進速度 [m/s]", "角速度 [rad/s]", "車輪残差 [m/s]")
    for k, label in enumerate(labels):
        y = 148 + 113 * k
        values = [s.errors[k] for s in samples]
        peak = max(values)
        pts = []
        for i in range(0, len(samples), stride):
            indices = range(i, min(i + stride, len(samples)))
            for j in sorted({min(indices, key=values.__getitem__), max(indices, key=values.__getitem__)}):
                pts.append(f"{x(samples[j].time):.2f},{y - 88 * values[j] / (peak or 1):.2f}")
        svg.extend([f'<text x="24" y="{y - 55}">{label}</text>',
                    f'<text x="24" y="{y - 28}">最大 {peak:.5g}</text>',
                    f'<path d="M180 {y}h960" stroke="#a4b7c3"/>',
                    f'<polyline points="{" ".join(pts)}" fill="none" stroke="#087d87" stroke-width="1.7"/>'])
    for k in range(7):
        t = end * k / 6
        svg.append(f'<text x="{x(t)}" y="635" text-anchor="middle">{t:.3f} s</text>')
    path.write_text("\n".join([*svg, "</g></svg>"]), encoding="utf-8")


def evaluate(directory, csv_path=None, svg_path=None, wheels=False):
    log = directory / ("wheels.csv" if wheels else "odometry.csv")
    targets = directory / "goals.csv"
    events = directory / "events.csv"
    paths = [p.resolve() for p in (log, targets, events, csv_path, svg_path) if p is not None]
    if len(paths) != len(set(paths)):
        raise ValueError("入力と出力にはそれぞれ別のファイルを指定してください")
    samples = read_samples(log)
    goals = stops(targets, samples) if targets.exists() else []
    status = run_status(events, samples[-1].time)
    if csv_path:
        if not goals:
            raise ValueError("--csv で停止時の結果を保存するには goals.csv が必要です")
        with csv_path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(("index", "goal", "time_s", *METRICS))
            for i, goal in enumerate(goals, 1):
                writer.writerow((i, goal.stage, goal.time, *goal.errors))
    if svg_path:
        plot(svg_path, samples, goals, status)
    report(samples, goals, status)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=Path("runs"))
    parser.add_argument("--wheels", action="store_true", help="同じ走行中の独ステ単体の推定を評価")
    parser.add_argument("--csv", type=Path, help="停止目標ごとの誤差を保存するCSVファイル")
    parser.add_argument("--svg", type=Path, help="誤差の時系列を描くSVGファイル")
    args = parser.parse_args()
    try:
        evaluate(args.directory, args.csv, args.svg, args.wheels)
    except (OSError, ValueError, csv.Error) as exc:
        parser.error(str(exc))
