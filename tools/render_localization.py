"""Replay actual iEKF correspondences, synchronized physics and pose errors at 40 Hz."""
import argparse
import csv
from functools import lru_cache
import math
from pathlib import Path
import struct
import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1920, 1080, 40
CAM_X, CAM_Y, CAM_W, CAM_H = 964, 107, 920, 514
CX, CY, SCALE = 485, 571, 116
BG, MAP, PANEL = "#08121d", "#0e1e2d", "#101f30"
GRID, WALL, MUTED, WHITE = "#1c3343", "#61798c", "#99afc0", "#f1f7fa"
MINT, AMBER, CORAL = "#50f7cb", "#ffbe65", "#ff7582"
HEADER = struct.Struct("<I6d")
POINT = np.dtype([("xy", "<f4", 2), ("origin", "<f4", 2), ("inlier", "u1")])
STAGES = {
    "initial": "スタート", "start": "回収位置へ", "pickup": "ボール把持",
    "cross_row": "キャンプへ搬送", "drop": "ボール投入", "return_row": "次のボールへ",
    "approach": "フロントに接近", "GraspFront": "フロント把持", "LiftFront": "持ち上げ",
    "carry": "フロント搬送", "LowerFront": "設置", "ReleaseFront": "グリッパ開放",
    "retreat": "退避",
}


@lru_cache(None)
def font(size, style):
    names = {"jp": ("ipaexg.ttf", "ipag.ttf", "NotoSansCJK-Regular.ttc", "DroidSansFallbackFull.ttf"),
             "bold": ("Lato-Bold.ttf", "DejaVuSans-Bold.ttf"),
             "regular": ("Lato-Regular.ttf", "DejaVuSans.ttf"),
             "mono": ("DejaVuSansMono.ttf", "LiberationMono-Regular.ttf")}
    for name in names[style]:
        try:
            return ImageFont.truetype(name, size, layout_engine=ImageFont.Layout.BASIC)
        except OSError:
            pass
    raise RuntimeError(f"Missing {style} font. Install fonts-ipaexfont-gothic, fonts-lato and fonts-dejavu.")


def label(d, x, y, text, size=22, color=WHITE, style="jp", anchor="lm", bold=False):
    d.text((x, y), text, font=font(size, style), fill=color, anchor=anchor,
           stroke_width=int(bold), stroke_fill=color)


def circle(d, x, y, r, fill, outline=None, width=1):
    d.ellipse((x-r, y-r, x+r, y+r), fill, outline=outline, width=width)


def read_csv(path):
    with path.open(newline="") as handle:
        reader = csv.reader(handle)
        next(reader)
        return list(reader)


def odometry(path):
    # time, truth (x,y,yaw), estimate (x,y,yaw), estimated body velocity
    return np.loadtxt(path, delimiter=",", skiprows=1, usecols=(0, 2, 3, 4, 5, 6, 7, 11, 12))


def read_scans(path, times, stats):
    # Endpoint and origin have already been deskewed to the same IMU epoch.
    with path.open("rb") as f:
        for index, (t, stat) in enumerate(zip(times, stats, strict=True)):
            header = f.read(HEADER.size)
            if len(header) != HEADER.size:
                raise ValueError(f"Missing scan header {index}")
            n, available, ref, x, y, yaw, bias = HEADER.unpack(header)
            if (n > 1081 or n != stat[2] or abs(stat[0] - index / FPS) > 1e-7
                    or abs(available-t) > 1e-7 or abs(ref-stat[1]) > 1e-7
                    or abs(bias-stat[7]) > 1e-8 or not -1e-9 <= available-ref < .00126):
                raise ValueError(f"Invalid scan or timestamp at {index}")
            raw = np.frombuffer(f.read(n * POINT.itemsize), dtype=POINT, count=n)
            used = raw["inlier"].astype(bool)
            if used.sum() != stat[3] or (raw["inlier"] > 1).any():
                raise ValueError(f"Correspondences disagree with scans.csv at {index}")
            c, s = math.cos(yaw), math.sin(yaw)
            rot = np.array([[c, s], [-s, c]])
            xy = raw["xy"] @ rot + (x, y)
            origin = raw["origin"] @ rot + (x, y)
            if not (np.isfinite(xy).all() and np.isfinite(origin).all()):
                raise ValueError(f"Invalid point in scan {index}")
            yield xy, origin, used
        if f.read(1):
            raise ValueError("Unpaired scans at end of log")


class Replay:
    def __init__(self, directory):
        self.model = mj.MjModel.from_xml_path(str(directory / "match.xml"))
        self.data = mj.MjData(self.model)
        config = read_csv(directory / "scan_config.csv")[0]
        self.mask = float(config[1])
        frames = read_csv(directory / "scan_frames.csv")
        self.times = np.array([float(r[0]) for r in frames])
        self.stages = [r[1] for r in frames]
        self.counts = np.array([r[2:5] for r in frames], dtype=int)
        self.qpos = np.array([r[5:] for r in frames], dtype=float)
        self.win = next(float(r[0]) for r in read_csv(directory / "events.csv") if int(r[-1]))
        self.stats = np.loadtxt(directory / "scans.csv", skiprows=1, delimiter=",")
        self.walls = np.loadtxt(directory / "field_map.csv", delimiter=",")
        self.scans = list(read_scans(directory / "points.bin", self.times, self.stats))
        self.odom = odometry(directory / "odometry.csv")
        self.wheels = odometry(directory / "wheels.csv")
        self.indices = np.rint(self.times * 500).astype(int) - 1
        base = self.model.joint("base_free").qposadr[0]
        if (self.times[-1] < self.win or self.qpos.shape[1] != self.model.nq
                or not np.array_equal(self.odom[:, :4], self.wheels[:, :4])
                or not np.allclose(self.odom[self.indices, 0], self.times, atol=1e-7, rtol=0)
                or not np.allclose(self.odom[self.indices, 1:3], self.qpos[:, base:base+2],
                                   atol=1e-7, rtol=0)):
            raise ValueError("Replay, field and estimator logs must come from one complete match")
        self.errors = np.stack([np.linalg.norm(a[:, 1:3]-a[:, 4:6], axis=1)*1000
                                for a in (self.odom, self.wheels)])
        self.rms = np.sqrt(np.mean(self.errors**2, axis=1))
        self.objects = [(i, self.model.body(i).name) for i in range(self.model.nbody)
                        if self.model.body(i).name.startswith(("front_", "camp_", "object_"))]
        self.model.vis.quality.shadowsize = 2048
        self.model.vis.quality.offsamples = 4
        self.camera = mj.MjvCamera()
        self.options = mj.MjvOption()
        self.options.geomgroup[5] = 1
        self.background = dashboard(self)

    def view(self, renderer, pose, xy, origins, used):
        camera = self.camera
        camera.lookat[:] = (pose[1]+.06, pose[2], .32)
        camera.distance, camera.elevation, camera.azimuth = 2.06, -34, 118
        renderer.update_scene(self.data, camera, scene_option=self.options)
        # Depth-test the recorded observations against the physical scene.
        scene = renderer.scene
        pale = np.array([.18, 1., .81, .40], np.float32)
        hot = np.array([1., .18, .26, 1.], np.float32)
        cool = np.array([.08, 1., .74, 1.], np.float32)
        origin = np.array([0., 0., .072])
        point = origin.copy()
        radius = np.full(3, .009)
        identity = np.eye(3).ravel()
        for j in range(len(xy)):
            # Keep all rejected endpoints and thin the very dense inliers in
            # this perspective view. The overhead map shows every return.
            if used[j] and j % 3:
                continue
            point[:2] = xy[j]
            geom = scene.geoms[scene.ngeom]
            mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_SPHERE, radius, point, identity,
                            cool if used[j] else hot)
            geom.emission = .85
            scene.ngeom += 1
            if j % 15 == 0:
                origin[:2] = origins[j]
                geom = scene.geoms[scene.ngeom]
                mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_LINE, radius, point, identity, pale)
                mj.mjv_connector(geom, mj.mjtGeom.mjGEOM_LINE, 1.4, origin, point)
                geom.emission = .65
                scene.ngeom += 1
        return Image.fromarray(renderer.render())

    def frame(self, renderer, index, summary=False):
        self.data.qpos[:] = self.qpos[index]
        mj.mj_forward(self.model, self.data)
        pos = self.indices[index]
        pose = self.odom[pos]
        xy, origins, used = self.scans[index]
        img = self.background.copy()
        img.paste(self.view(renderer, pose, xy, origins, used), (CAM_X, CAM_Y))
        draw = ImageDraw.Draw(img)
        draw_map(self, img, draw, index, pos, xy, origins, used)
        draw_status(self, draw, index, pos, summary)
        return img

def project(xy):
    return np.asarray(xy) * (SCALE, -SCALE) + (CX, CY)


def icon(d, x, y, color):
    d.polygon(((x-8, y-8), (x+11, y), (x-8, y+8), (x-4, y)), fill=color)


def dashboard(run):
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    # Header and chart labels don't change during playback.
    for r in (10, 21, 32):
        d.arc((53-r, 49-r, 53+r, 49+r), 214, 326, fill=MINT, width=3)
    circle(d, 53, 49, 4, MINT)
    label(d, 96, 43, "LiDAR 点群と自己位置推定", 35, bold=True)
    label(d, 574, 46, "HARU 2027", 22, MUTED, "bold")
    d.line((30, 87, 1890, 87), fill=GRID, width=4)
    d.rectangle((30, 107, 941, 1052), fill=MAP)
    # Field grid is tied to the metre coordinates of the control map.
    for i in range(-6, 7):
        u = i * SCALE / 2
        col = "#2b4555" if i == 0 else GRID if i % 2 == 0 else "#152938"
        d.line((CX+u, CY-401, CX+u, CY+401), fill=col)
        d.line((CX-401, CY+u, CX+401, CY+u), fill=col)
    for a, b, c, e in run.walls:
        d.line([tuple(v) for v in project([[a, b], [c, e]])], fill=WALL, width=4)
    for i in range(-3, 4):
        label(d, CX+i*SCALE, 989, str(i), 15, MUTED, "mono", "mm")
        label(d, 66, CY-i*SCALE, str(i), 15, MUTED, "mono", "rm")
    label(d, 897, 989, "X (m)", 15, MUTED, "bold", "rm")
    label(d, 41, 181, "Y (m)", 15, MUTED, "bold")
    label(d, 56, 138, "LiDAR", 23, MINT, "bold")
    label(d, 137, 139, "40 Hz", 19, MUTED, "regular")
    label(d, 217, 138, "IMU", 23, WHITE, "bold")
    label(d, 272, 139, "800 Hz", 19, MUTED, "regular")
    for u, col, title in ((74, MINT, "採用点"), (209, CORAL, "除外点")):
        circle(d, u, 1026, 5, col)
        label(d, u+16, 1026, title, 19)
    icon(d, 356, 1026, MINT)
    label(d, 377, 1026, "iEKF", 21, WHITE, "bold")
    d.line((460, 1026, 489, 1026), fill=AMBER, width=3)
    label(d, 501, 1026, "独ステ単体", 19)
    cross(d, 665, 1026)
    label(d, 683, 1026, "真値", 19)
    d.line((766, 1026, 793, 1026), fill=WALL, width=4)
    label(d, 805, 1026, "木枠地図", 19)
    d.rectangle((CAM_X, 641, 1884, 1052), fill=PANEL)
    for i, name in enumerate(("推定 X  (m)", "推定 Y  (m)", "ヨー角  (°)", "速度  (m/s)")):
        x = 995 + 226*i
        label(d, x, 672, name, 20, MUTED)
        if i:
            d.line((x-20, 667, x-20, 730), fill="#2c4050")
    d.line((993, 753, 1856, 753), fill="#344859")
    label(d, 993, 783, "位置誤差", 24, WHITE, bold=True)
    label(d, 1116, 784, "MuJoCo 真値との差", 18, MUTED)
    for j, (title, color) in enumerate((("iEKF", MINT), ("独ステ単体", AMBER))):
        y = 895 + 109*j
        label(d, 993, y-59, title, 21, color, "bold" if not j else "jp")
        for pct in (0, .5, 1):
            d.line((1226, y-78*pct, 1855, y-78*pct), fill="#2c4556")
        for sec in range(0, 40, 5):
            x = 1226 + sec/run.times[-1] * 629
            d.line((x, y-78, x, y), fill="#263c4d")
            if j:
                label(d, x, 1027, str(sec), 17, MUTED, "regular", "mm")
        label(d, 1213, y, "0", 16, MUTED, "regular", "rm")
    label(d, 1855, 1027, "s", 17, MUTED, "regular", "rm")
    return img


def cross(d, x, y):
    for color, width in ((BG, 5), (WHITE, 2)):
        d.line((x-8, y, x+8, y), fill=color, width=width)
        d.line((x, y-8, x, y+8), fill=color, width=width)


def draw_map(run, img, d, index, pos, xy, origins, used):
    pts, starts = project(xy), project(origins)
    # Shade contiguous measured fans only. Split at missing beams and range
    # jumps so an occluder doesn't produce a fictitious patch of visible floor.
    if len(pts):
        diff = xy-origins
        step = np.abs(np.diff(np.unwrap(np.arctan2(diff[:, 1], diff[:, 0]))))
        gaps = (step > .006) | (np.linalg.norm(np.diff(xy, axis=0), axis=1) > .12)
        overlay = ImageDraw.Draw(img, "RGBA")
        for group in np.split(np.arange(len(pts)), np.flatnonzero(gaps)+1):
            if len(group) >= 2:
                overlay.polygon([tuple(starts[group[0]]), *map(tuple, pts[group]),
                                 tuple(starts[group[-1]])], fill=(54, 237, 203, 22))
    # Draw the same objects shown by the camera as dim context, independently
    # of which objects actually returned a measurement.
    for i, name in run.objects:
        x, y = project(run.data.xpos[i, :2])
        if name.startswith("object_"):
            circle(d, x, y, 3, "#865e68" if name < "object_0150" else "#427396")
        else:
            r = 14 if name.startswith("front_") else 17
            circle(d, x, y, r, None, "#72889c", 2)
            circle(d, x, y, r-4, None, "#3c5569")
    # Thin the rays for legibility, never connecting across missing returns.
    for a, b in zip(starts[::9], pts[::9]):
        d.line((tuple(a), tuple(b)), fill="#31646b", width=1)
    for stream, col in ((run.wheels, AMBER), (run.odom, MINT)):
        tail = project(stream[max(0, pos-1250):pos+1:5, 4:6])
        d.line([tuple(v) for v in tail], fill=col, width=3)
    for (x, y), good in zip(pts, used):
        if good:
            circle(d, x, y, 2, MINT)
        else:
            circle(d, x, y, 3, CORAL)
    # Draw the wheel-only and fused footprints at their true scale.
    for stream, color in ((run.wheels, AMBER), (run.odom, MINT)):
        x, y, yaw = stream[pos, 4:7]
        c, s = math.cos(yaw), math.sin(yaw)
        rot = np.array([[c, s], [-s, c]])
        corners = np.array([[-.32,-.30], [.32,-.30], [.32,.30], [-.32,.30]]) @ rot
        poly = [tuple(v) for v in project(corners + (x, y))]
        if stream is run.odom:
            d.polygon(poly, fill="#11383f", outline=color, width=3)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    u, v = project(np.array([.21*sx, .21*sy]) @ rot + (x, y))
                    d.rounded_rectangle((u-6, v-3, u+6, v+3), 2, fill="#71abac")
            u, v = project(np.array([-.32, 0]) @ rot + (x, y))
            circle(d, u, v, 6, MINT, BG, 2)
            arrow = np.array([[.12, -.083], [.292, 0], [.12, .083], [.15, 0]]) @ rot
            d.polygon([tuple(v) for v in project(arrow + (x, y))], fill=MINT)
        else:
            d.line(poly + [poly[0]], fill=color, width=3)
    cross(d, *project(run.odom[pos, 1:3]))
    stat = run.stats[index]
    label(d, 915, 138, f"採用  {int(stat[3])} / {int(stat[2])} 点", 22, WHITE, "jp", "rm")
    if run.mask:
        label(d, 394, 138, f"追加遮蔽  {run.mask:g}°", 21, AMBER)

def draw_status(run, d, index, pos, summary):
    t = run.times[index]
    won = t >= run.win
    d.line((30, 87, 30+1860*t/run.times[-1], 87), fill=MINT, width=4)
    label(d, 840, 45, "ポゼッション成立" if won else STAGES[run.stages[index]],
          27, MINT if won else WHITE, "jp", "lm", True)
    label(d, 1209, 45, "キャンプ", 20, MUTED)
    label(d, 1317, 45, f"{run.counts[index, 0]} / 4", 26, WHITE, "bold")
    label(d, 1416, 45, "フロント", 20, MUTED)
    label(d, 1525, 45, f"{run.counts[index, 2]} / 4", 26, WHITE, "bold")
    label(d, 1885, 43, f"{run.win if won else t:06.3f} s", 39,
          MINT if won else WHITE, "mono", "rm")
    d.rounded_rectangle((984, 126, 1121, 165), 5, fill=BG)
    label(d, 1053, 145, "MuJoCo", 22, WHITE, "bold", "mm")
    pose = run.odom[pos]
    # At field scale the estimated centre and truth are less than a pixel
    # apart. Plot the signed map-frame error at a fixed physical scale.
    u, v, radius = 1783, 225, 59
    d.rounded_rectangle((u-82, v-99, u+82, v+93), 8, fill=BG)
    label(d, u, v-79, "推定位置のずれ", 17, WHITE, "jp", "mm")
    circle(d, u, v, radius, None, WALL, 2)
    circle(d, u, v, radius/2, None, GRID)
    d.line((u-radius, v, u+radius, v), fill=GRID)
    d.line((u, v-radius, u, v+radius), fill=GRID)
    limit = max(1, math.ceil(run.errors[0].max()))
    label(d, u, v+76, f"半径 {limit} mm", 17, MUTED, "jp", "mm")
    history = run.odom[max(0, pos-125):pos+1]
    trail = (history[:, 4:6]-history[:, 1:3]) * (1000*radius/limit, -1000*radius/limit)
    trail += (u, v)
    d.line(list(map(tuple, trail)), fill="#27776f", width=2)
    cross(d, u, v)
    circle(d, *trail[-1], 5, MINT, BG)
    for i, v in enumerate((pose[4], pose[5], math.degrees(pose[6]), np.hypot(*pose[7:9]))):
        label(d, 995+226*i, 716, f"{v: .3f}" if i < 3 else f"{v:.2f}", 35, WHITE, "mono")
    label(d, 1855, 783, "全区間の RMS" if summary else "現在値", 19,
          MINT if summary else MUTED, "jp", "rm")
    for j, color in enumerate((MINT, AMBER)):
        y = 895 + 109*j
        err = run.errors[j]
        value = run.rms[j] if summary else err[pos]
        unit = 50 if j else 1
        limit = max(unit, math.ceil(err.max()/unit)*unit)
        label(d, 1213, y-78, str(limit), 17, MUTED, "regular", "rm")
        label(d, 993, y-18, f"{value:.1f}" if j else f"{value:.3f}", 34, color, "bold")
        label(d, 1115, y-14, "mm", 20, MUTED, "regular")
        # A min/max envelope keeps the 500 Hz peaks visible at video resolution.
        step = 30
        end = len(err) if summary else pos+1
        samples = err[:end//step*step].reshape(-1, step)
        if len(samples):
            extrema = np.column_stack((samples.argmin(axis=1), samples.argmax(axis=1)))
            peaks = np.sort(extrema, axis=1) + np.arange(len(samples))[:, None]*step
            points = np.r_[0, peaks.ravel(), np.arange(len(samples)*step, end), end-1]
        else:
            points = np.arange(end)
        u = 1226 + points * (629 / (len(err)-1))
        v = y - 78 * err[points]/limit
        d.line(list(zip(u, v)), fill=color, width=2)
        d.line((u[-1], y-78, u[-1], y), fill="#8ba9ba")
        circle(d, u[-1], v[-1], 4, color)


def render(directory, still):
    run = Replay(directory)
    with mj.Renderer(run.model, CAM_H, CAM_W, max_geom=3000) as renderer:
        if still is not None:
            index = int(np.abs(run.times-still).argmin())
            run.frame(renderer, index).save(directory / "localization.png")
            return
        dest = directory / "localization.mp4"
        cmd = ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
               "-threads", "6", "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(dest)]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as video:
            for i in range(len(run.times)):
                image = run.frame(renderer, i)
                if i == int(14.4*FPS):
                    image.save(directory / "localization.png")
                if i % 200 == 0:
                    print(f"{i}/{len(run.times)}", flush=True)
                video.stdin.write(image.tobytes())
            summary = run.frame(renderer, -1, summary=True).tobytes()
            for _ in range(3*FPS):
                video.stdin.write(summary)
        if video.returncode:
            raise RuntimeError("ffmpeg encoding failed")
        print(f"{dest}: {len(run.times)} scans, {run.win:.3f} s to possession")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, default=Path("runs"), nargs="?")
    parser.add_argument("--still", type=float, metavar="SECONDS", help="render only one PNG")
    args = parser.parse_args()
    if not (args.directory / "points.bin").exists():
        parser.error("record an iEKF match with HARU_RECORD_SCANS=1 first")
    render(args.directory, args.still)
