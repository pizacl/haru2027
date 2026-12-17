"""Replay a run_match log in MuJoCo. The recorded states never drive the controller."""
import argparse
import csv
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont


WIDTH, HEIGHT = 1152, 648
FPS = 25
INK = "#112739"
PAPER = "#f7f9fa"
ACCENT = "#f8b667"
STAGES = {
    "initial": "Start", "start": "Extend boom", "return_row": "Return to supplies",
    "pickup": "Pneumatic pickup", "cross_row": "Carry to camp", "approach": "Approach front",
    "GraspFront": "Close jaws", "LiftFront": "Lift front", "carry": "Carry front",
    "drop": "Gravity drop", "LowerFront": "Lower front", "ReleaseFront": "Open jaws",
    "retreat": "Withdraw",
}


def font(size):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf", size)
    except OSError:
        return ImageFont.load_default(size=size)


def rows(path):
    with path.open(newline="") as f:
        reader = csv.reader(f)
        next(reader)
        return list(reader)


def map_inset(draw, model, data):
    # Physical object positions in the same frame as the navigation goal.
    left, top, side = WIDTH - 194, 20, 174
    cx, cy = left + side / 2, top + side / 2
    scale = side / 7.2
    draw.rounded_rectangle((left, top, left + side, top + side), 10, fill=INK)
    for name in ("front_6000", "front_4000", "front_2000", "front_0"):
        x, y, _ = data.body(name).xpos
        v = cy - scale * model.body(name).pos[1]
        draw.rectangle((cx - scale*1.54, v - 11, cx + scale*1.54, v + 11), "#345666")
        draw.rectangle((cx + scale*1.138, v - 11, cx + scale*1.54, v + 11), "#4e8378")
        u, v = cx + scale*x, cy - scale*y
        draw.ellipse((u-4, v-4, u+4, v+4), PAPER)
    for name in ("camp_red", "camp_blue"):
        x, y, _ = data.body(name).xpos
        u, v = cx + scale*x, cy - scale*y
        draw.ellipse((u-4, v-4, u+4, v+4), outline=PAPER, width=2)
    x, y, _ = data.body("base_link").xpos
    u, v = cx + scale*x, cy - scale*y
    draw.rectangle((u-7, v-7, u+7, v+7), "#fa6356")
    draw.line((u+7, v, u+14, v), fill=ACCENT, width=3)


def render_run(directory, speed, still_only):
    model = mj.MjModel.from_xml_path(str(directory / "match.xml"))
    data = mj.MjData(model)
    model.vis.quality.shadowsize = 2048
    model.vis.quality.offsamples = 2
    records = rows(directory / "frames.csv")
    events = rows(directory / "events.csv")
    win = next(float(e[0]) for e in events if int(e[-1]))
    if len(records[0]) != model.nq + 5 or float(records[-1][0]) < win:
        raise ValueError("Incomplete replay or wrong MJCF")
    camera = mj.MjvCamera()
    options = mj.MjvOption()
    options.geomgroup[5] = 1  # The upstream studio ground is hidden by default.
    title, small = font(25), font(19)
    with mj.Renderer(model, HEIGHT, WIDTH) as renderer:
        def frame(row, overview=False, focus=None):
            ts, stage, camp, lifts, fronts = row[:5]
            data.qpos[:] = np.asarray(row[5:], dtype=float)
            mj.mj_forward(model, data)
            x, y, _ = data.body("base_link").xpos
            camera.lookat[:] = (0, -0.4, 0.16) if overview else (x + 0.22, y, 0.39)
            camera.distance = 10.1 if overview else 1.72
            camera.elevation = -89.8 if overview else -27
            camera.azimuth = 90 if overview else 119
            if focus == "ball":
                gx, gy, gz = data.body("ball_gripper").xpos
                camera.lookat[:] = (gx, gy, gz + 0.01)
                camera.distance, camera.elevation, camera.azimuth = 0.37, -14, 152
            elif focus == "basket":
                camera.lookat[:] = (x + 0.53, y, 0.30)
                camera.distance, camera.elevation, camera.azimuth = 0.87, -21, 128
            renderer.update_scene(data, camera, scene_option=options)
            im = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(im)
            if not overview and not focus:
                map_inset(draw, model, data)
            draw.rectangle((0, HEIGHT - 62, WIDTH, HEIGHT), fill=INK)
            status = STAGES.get(stage, stage)
            if float(ts) >= win:
                status = f"POSSESSION   {win:.3f} s"
            draw.text((24, HEIGHT - 31), f"{float(ts):06.2f} s", font=title, fill=ACCENT, anchor="lm")
            draw.text((180, HEIGHT - 31), status, font=title, fill=PAPER, anchor="lm")
            for offset, label, value in ((688, "CAMP", camp), (844, "LIFTS", lifts), (991, "FRONTS", fronts)):
                draw.text((offset, HEIGHT - 31), f"{label}  {value}/4", font=small, fill=PAPER, anchor="lm")
            return im

        moving = [row for row in records if row[1] == "carry" and row[3] == "1"]
        pickup = [row for row in records if row[1] == "pickup" and row[2] == "0"]
        frame(pickup[int(len(pickup)*0.64)], focus="ball").save(directory / "pickup.jpg", quality=94)
        frame(moving[len(moving) // 2], focus="basket").save(directory / "grip.jpg", quality=94)
        frame(moving[len(moving) // 2]).save(directory / "transport.jpg", quality=94)
        frame(records[-1], True).save(directory / "finish.jpg", quality=94)
        if still_only:
            return
        command = ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                   "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
                   "-preset", "fast", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                   str(directory / "clear.mp4")]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as video:
            for row in records[::speed]:
                video.stdin.write(frame(row).tobytes())
            # Show the final placements in a single overhead view.
            final = frame(records[-1], True).tobytes()
            for _ in range(2 * FPS):
                video.stdin.write(final)
        if video.returncode:
            raise RuntimeError("ffmpeg failed")
        # Half-speed close-ups of the first pickup, camp drop and basket delivery.
        command[-1] = str(directory / "grip.mp4")
        # Include lead-in and follow-through. The lift, the valve strokes and
        # part of the gravity drop now take place in the adjoining drive stages.
        def first(stage):
            return next(i for i, row in enumerate(records) if row[1] == stage)

        clips = [(first("pickup") - 8, first("cross_row") + 7, "ball"),
                 (first("drop") - 5, first("return_row") + 7, "ball"),
                 (first("GraspFront") - 8, first("retreat") + 8, "basket")]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as video:
            for begin, end, focus in clips:
                for row in records[max(0, begin):end]:
                    shot = frame(row, focus=focus)
                    video.stdin.write(shot.tobytes() * 2)
        if video.returncode:
            raise RuntimeError("ffmpeg failed during close-up replay")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=Path("runs"))
    parser.add_argument("--speed", type=int, default=4, choices=range(1, 17))
    parser.add_argument("--stills", action="store_true")
    args = parser.parse_args()
    render_run(args.directory, args.speed, args.stills)
