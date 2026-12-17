"""The judge may score the robot, but must never drive it."""
import csv
import filecmp
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def run(runner, model, tree, dest, audited, error=None):
    env = {k: v for k, v in os.environ.items() if not k.startswith("HARU_")}
    env.update(HARU_AUDIT=str(int(audited)), HARU_RECORD_COMMANDS="1", HARU_ODOMETRY="iekf")
    p = subprocess.run([runner, model, tree, dest], text=True, env=env, timeout=70,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if error:
        if p.returncode == 0 or error not in p.stdout or "SENSOR_COMPLETE " in p.stdout:
            raise AssertionError(p.stdout)
    elif p.returncode or ("POSSESSION " if audited else "SENSOR_COMPLETE ") not in p.stdout:
        raise AssertionError(p.stdout)
    if not audited and (dest / "events.csv").exists():
        raise AssertionError("unaudited run started the referee")


def check(runner, model, tree, tmp):
    off, on = tmp / "off", tmp / "on"
    run(runner, model, tree, off, False)
    run(runner, model, tree, on, True)
    for name in ("commands.csv", "odometry.csv", "targets.csv", "drops.csv", "sensor_events.csv"):
        if not (off / name).stat().st_size or not filecmp.cmp(off / name, on / name, shallow=False):
            raise AssertionError(f"referee changed {name}")
    commands = rows(off / "commands.csv")
    if len(commands) < 10000 or len(commands[0]) < 17:
        raise AssertionError("incomplete actuator trace")
    events = rows(off / "sensor_events.csv")
    expected = (["camp_stored"]*4 + ["grasp", "lift", "front_stored", "land", "released"]*4 +
                ["clear", "stopped"])
    if [r["event"] for r in events] != expected:
        raise AssertionError(events)
    drops = rows(off / "drops.csv")
    accepted = [i for i, r in enumerate(drops) if int(r["accepted"])]
    if len(accepted) != 8:
        raise AssertionError("incorrect number of drops")
    for i in accepted:
        for r in drops[i-1:i+1]:
            if (int(r["rim_sectors"]) < 3 or int(r["red_pixels"]) < 18 or not int(r["jaws_open"])
                    or float(r["red_top_m"]) >= float(r["rim_m"]) - .0079):
                raise AssertionError(r)
    audit = rows(on / "events.csv")
    if audit[-1]["possession"] != "1" or any(audit[-1][k] != "4" for k in ("camp", "lifts", "completed")):
        raise AssertionError(audit[-1])
    if abs(float(audit[-1]["time_s"]) - float(events[-2]["time_s"])) > .10:
        raise AssertionError("estimated withdrawal disagrees with independent scoring")
    # Blind the close-range sensor without disturbing the hand or the main
    # camera. Even a ball that actually fell into camp must earn no credit.
    scene = ET.parse(model)
    camera = scene.find(".//camera[@name='drop_rgbd']")
    camera.set("xyaxes", "1 0 0 0 -1 0")
    scene.write(tmp / "blind.xml")
    run(runner, tmp / "blind.xml", tree, tmp / "blind", True, "storage unconfirmed")
    if (rows(tmp / "blind/sensor_events.csv") or
            not any(r["camp"] == "1" for r in rows(tmp / "blind/events.csv"))):
        raise AssertionError("blind camera must disagree with successful physical drop")
    # In the opposite failure case, the ball falls through the expected
    # location but the actual rim is absent.
    scene = ET.parse(model)
    scene.find("./worldbody/body[@name='camp_red']").set("pos", "-1.713 .40 0")
    scene.write(tmp / "missing.xml")
    run(runner, tmp / "missing.xml", tree, tmp / "missing", False, "storage unconfirmed")
    if rows(tmp / "missing/sensor_events.csv"):
        raise AssertionError("ball outside basket incorrectly counted")
    print(f"Identical actuator commands on {len(commands)} steps. Both missed observations stopped.")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        check(*sys.argv[1:], Path(tmp))
