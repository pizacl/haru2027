"""Displace two physical objects without telling the controller. Check the targets."""
import csv
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET


def main(runner, scene, tree):
    model = ET.parse(scene)
    for body_name, dx, dy in [('object_0100', .004, -.004), ('front_0', -.005, .005)]:
        body = model.find(f'./worldbody/body[@name="{body_name}"]')
        x, y, z = map(float, body.get('pos').split())
        body.set('pos', f'{x+dx} {y+dy} {z}')
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder)
        model.write(out / 'shifted.xml')
        env = {k: v for k, v in os.environ.items() if not k.startswith('HARU_')}
        subprocess.run([runner, out / 'shifted.xml', tree, out], env=env, check=True, timeout=90)
        with (out / 'targets.csv').open() as f:
            detections = {(r['kind'], int(r['slot'])): r for r in csv.DictReader(f)}
        with (out / 'goals.csv').open() as f:
            goals = list(csv.DictReader(f))
        ball = detections['ball', 100]
        front = detections['front', 4]
        approach = next(r for r in goals if r['goal'] == 'approach')
        for observed, expected in [(ball['x_m'], -2.408), (ball['y_m'], -.004),
                                   (front['x_m'], -.005), (front['y_m'], -2.995),
                                   (goals[0]['target_y'], -.004),
                                   (approach['target_x'], -.535), (approach['target_y'], -2.995)]:
            if abs(float(observed) - expected) > .002:
                raise AssertionError(f"uncompensated RGB-D target: {observed} vs {expected}")


if __name__ == "__main__":
    main(*sys.argv[1:])
