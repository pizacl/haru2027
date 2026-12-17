"""Run a baseline and one-factor perturbations on a standalone match MJCF.

Usage: python3 tools/sensitivity.py RUN_MATCH MATCH_XML DELIVER_FRONT_XML [--jobs 4]
Exit status is nonzero if any case fails to achieve possession.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import tempfile
from xml.etree import ElementTree as ET


# At equal contact priority MuJoCo takes the larger sliding coefficient.
# Increasing the floor or supply value exercises their nominal 0.85 tie.
CASES = (
    ("baseline", 1.0),
    ("ball_mass", 0.98), ("ball_mass", 1.02),
    ("ball_friction", 1.02), ("floor_friction", 1.02),
    ("tire_friction", 0.98), ("tire_friction", 1.02),
    ("jaw_friction", 0.98),
    ("air_pressure", 0.95), ("air_pressure", 1.05), ("valve_delay", 1.20),
)


def variant(source, parameter, factor):
    if parameter == "baseline":
        return source
    root = ET.fromstring(source)
    if parameter in ("air_pressure", "valve_delay"):
        cylinders = [a for a in root.findall("./actuator/general")
                     if a.get("name") in ("gripper_left_cmd", "gripper_right_cmd",
                                          "ball_left_cmd", "ball_right_cmd")]
        if len(cylinders) != 4:
            raise ValueError("Expected four pneumatic valves")
        # Scale both chambers, including the opening force of the double
        # acting cylinders. The mechanical return springs stay unchanged.
        for valve in cylinders:
            fields = ("dynprm",) if parameter == "valve_delay" else ("gainprm", "biasprm", "forcerange")
            for field in fields:
                if field in valve.attrib:
                    valve.set(field, " ".join(f"{float(v) * factor:.12g}"
                                              for v in valve.get(field).split()))
        return ET.tostring(root, encoding="utf-8")
    if parameter.startswith("ball_"):
        targets = [geom for body in root.findall("./worldbody/body")
                   if body.get("name", "").startswith("object_")
                   for geom in body.findall("geom[@type='sphere']")]
        expected = 30
    elif parameter == "floor_friction":
        targets = root.findall("./worldbody/geom[@name='box_0001']")
        expected = 1
    elif parameter == "tire_friction":
        # Each of the four tires inherits this contact geom (priority 1).
        targets = root.findall(".//default[@class='haru_drive']/geom")
        expected = 1
    elif parameter == "jaw_friction":
        targets = [geom for geom in root.iter("geom")
                   if geom.get("name", "").startswith(("gripper_left_lip_", "gripper_right_lip_"))]
        expected = 4
    else:
        raise ValueError(parameter)
    if len(targets) != expected:
        raise ValueError(f"{parameter}: found {len(targets)} targets, expected {expected}")
    for geom in targets:
        if parameter == "ball_mass":
            geom.set("mass", f"{float(geom.attrib['mass']) * factor:.12g}")
        else:
            friction = geom.get("friction")
            if parameter == "floor_friction" and friction is None:
                friction = root.find("./default/geom").attrib["friction"]
            if friction is None:
                raise ValueError(f"{parameter}: missing friction")
            # Only sliding friction changes. Preserve torsional and rolling terms.
            values = friction.split()
            values[0] = f"{float(values[0]) * factor:.12g}"
            geom.set("friction", " ".join(values))
    return ET.tostring(root, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_match", type=Path)
    parser.add_argument("scene", type=Path)
    parser.add_argument("tree", type=Path)
    parser.add_argument("--jobs", type=int, default=2, help="concurrent simulations")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    source = args.scene.read_bytes()
    runner = args.run_match.resolve(strict=True)
    tree = args.tree.resolve(strict=True)

    def run(case):
        parameter, factor = case
        label = parameter if factor == 1 else f"{parameter} {factor-1:+.0%}"
        with tempfile.TemporaryDirectory(prefix="haru27_sensitivity_") as directory:
            scene = Path(directory) / "match.xml"
            scene.write_bytes(variant(source, parameter, factor))
            result = subprocess.run([runner, scene, tree], capture_output=True, text=True)
        lines = result.stdout.splitlines()
        summary = lines[-1] if lines else ""
        success = (result.returncode == 0 and summary.startswith("POSSESSION ")
                   and "fronts=4" in summary.split())
        if not success:
            summary = f"exit={result.returncode} " + (result.stderr.strip() or summary)
        return label, success, summary

    passed = 0
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for label, success, summary in pool.map(run, CASES):
            print(f"{label:22} {'PASS' if success else 'FAIL'} {summary}", flush=True)
            passed += success
    print(f"{passed}/{len(CASES)} cases reached possession")
    return int(passed != len(CASES))


if __name__ == "__main__":
    raise SystemExit(main())
