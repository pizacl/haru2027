"""Drive the real match runner with timestamped opposing-lane observations."""

from collections import deque
import csv
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


SCENARIOS = Path(__file__).resolve().parent / 'opponents'
STOPS = {
    'blocked': 'opponent wait limit reached',
    'retaken': 'opponent retook a front',
}


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def rows(path):
    with path.open(newline='', encoding='utf-8') as stream:
        yield from csv.DictReader(stream)


def check_run(name, result, path):
    wins = [line for line in result.stdout.splitlines() if line.startswith('POSSESSION ')]
    events = list(rows(path / 'events.csv'))
    dispatch = [(float(t), lane) for t, lane in re.findall(
        r'dispatch_s=([\d.]+) lane=([1-4])', result.stdout)]
    if name in STOPS:
        require(result.returncode == 1 and result.stdout.rstrip().endswith(STOPS[name]),
                'runner did not stop for the expected reason')
        require(not wins and all(e['possession'] == '0' for e in events),
                'a failed run claimed possession')
    else:
        require(result.returncode == 0 and len(wins) == 1, 'expected one successful finish')
        stats = dict(re.findall(r'(\w+)=(\S+)', wins[0]))
        require(0 < float(stats['time_s']) <= 180 and events[-1]['possession'] == '1',
                'missing or late referee decision')
        require(all(stats[key] == '4' for key in ('camp', 'lifts', 'fronts')),
                'did not deliver four fronts using exactly four credits')
        require(stats['lanes'] == ('4321' if name == 'wait' else '3421'),
                'unexpected delivery order')
        require(int(stats['reroutes']) == int(name == 'withdraw'), 'unexpected retries')
        if name != 'wait':
            require(float(stats['wait_s']) == 0, 'waited despite an available alternative')

    # Check independent ground-truth positions. Dispatch counters alone cannot
    # distinguish a safe retreat from cutting straight across adjacent lanes.
    if name in ('wait', 'blocked'):
        wait = [r for r in rows(path / 'odometry.csv') if r['stage'] == 'wait_opponent']
        require(wait and max(float(r['x_m']) for r in wait) < -2.25,
                'did not wait outside the trenches')
        start, end = (float(r['time_s']) for r in (wait[0], wait[-1]))
        if name == 'blocked':
            require(4.98 <= end - start <= 5.06 and not dispatch, 'incorrect wait limit')
            require(events[-1]['camp'] == '4' and events[-1]['lifts'] == '0',
                    'spent a lift on an unavailable front')
        else:
            require(start < 12 and 12 <= end <= 12.06 and dispatch[0][1] == '4' and
                    abs(dispatch[0][0] - end) < 0.003,
                    'should resume on the first poll after clearance')
            require(abs(float(stats['wait_s']) - (end - start)) < 0.01,
                    'reported waiting duration disagrees with trace')
    elif name == 'reroute':
        require(dispatch[0][1] == '3' and dispatch[0][0] < 10.4 and dispatch[1][0] >= 16,
                'failed to avoid the tracked approach or returned before clearance')
    elif name == 'withdraw':
        retreat = [r for r in rows(path / 'odometry.csv') if r['stage'] == 'withdraw']
        require(retreat and 12.6 <= float(retreat[0]['time_s']) <= 12.62 and
                float(retreat[0]['x_m']) > -1.538, 'missed the in-trench interruption')
        end = float(retreat[-1]['time_s'])
        require(float(retreat[-1]['x_m']) < -2.25 and
                all(abs(float(r['y_m']) + 3) < 0.15 for r in retreat),
                'crossed lanes before the front mechanism was clear')
        require(''.join(lane for _, lane in dispatch) == '43421' and
                dispatch[1][0] >= end and dispatch[2][0] >= 17,
                'did not defer the contested lane until after withdrawal and clearance')
        require(all(e['lifts'] == '0' for e in events if float(e['time_s']) <= end),
                'aborted approach consumed a lift')
    else:
        last = deque(rows(path / 'odometry.csv'), maxlen=1)[0]
        require(events[-1]['completed'] == '1' and 20 <= float(last['time_s']) <= 20.01,
                'contact at 19 s must not invalidate delivery, removal at 20 s must')

    print(name, wins[0] if wins else STOPS[name], flush=True)


def main(executable, scene, tree):
    env = {k: v for k, v in os.environ.items() if not k.startswith('HARU_')}
    env.update(HARU_PROFILE='race', HARU_LANES='4321', HARU_ODOMETRY='iekf',
               HARU_SENSOR_SEED='27')
    for name in ('reroute', 'wait', 'withdraw', 'blocked', 'retaken'):
        env['HARU_OPPONENT_CSV'] = str(SCENARIOS / f'{name}.csv')
        with tempfile.TemporaryDirectory(prefix=f'haru27-{name}-') as directory:
            result = subprocess.run(
                [executable, scene, tree, directory], env=env, text=True,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120, check=False)
            try:
                check_run(name, result, Path(directory))
            except Exception:
                print(name, result.stdout, file=sys.stderr)
                raise


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit('usage: test_competition.py RUN_MATCH MATCH_XML TREE_XML')
    main(*sys.argv[1:])
