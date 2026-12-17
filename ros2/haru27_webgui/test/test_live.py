"""Two real WebSocket clients driving the ROS 2 live match over loopback."""
import asyncio
from dataclasses import dataclass, replace
import socket
import struct
import unittest

import aiohttp
import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest


HOLD, MANUAL, AUTO, RESET = range(4)


@pytest.mark.launch_test
def generate_test_description():
    host = '127.0.0.1'
    with socket.socket() as sock:
        sock.bind((host, 0))
        port = sock.getsockname()[1]
    namespace = f'web_test_{port}'
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='haru27_sim', executable='live_match',
                                namespace=namespace, output='screen'),
        launch_ros.actions.Node(package='haru27_webgui', executable='web_node',
                                namespace=namespace, output='screen',
                                parameters=[{'host': host, 'port': port}]),
        launch_testing.actions.ReadyToTest(),
    ]), {'origin': f'http://{host}:{port}'}


@dataclass(frozen=True)
class Frame:
    """Accumulate alternating 4-byte pose and status packets."""
    poses: int = 0
    statuses: int = 0
    mode: int = 0
    x: float = 0.
    y: float = 0.
    yaw_code: int = 0
    stage: int = 0
    camp: int = 0
    completed: int = 0
    lane: int = 0
    time: float = 0.

    def update(self, data):
        if len(data) != 4:
            raise AssertionError('invalid telemetry layout')
        word = int.from_bytes(data, 'little')
        mode = word & 7
        if mode == 7:
            return replace(self, statuses=self.statuses + 1, stage=(word >> 3) & 31,
                           camp=(word >> 8) & 7, completed=(word >> 11) & 7,
                           lane=(word >> 14) & 3, time=(word >> 16) * .01)
        if mode not in (HOLD, MANUAL, AUTO, 4):
            raise AssertionError(f'invalid or faulted mode {mode}, stage {self.stage}')
        return replace(self, poses=self.poses + 1, mode=mode,
                       x=(((word >> 3) & 2047) - 1024) * .004,
                       y=(((word >> 14) & 2047) - 1024) * .004, yaw_code=word >> 25)


class Client:
    def __init__(self, ws):
        self.ws = ws
        self.seq = 0
        self.frame = Frame()
        self.role = None
        self.disarmed = False

    async def send(self, mode, x=0):
        self.seq = (self.seq + 1) & 31
        flags = mode | (bool(x) << 2) | (self.seq << 3)
        await self.ws.send_bytes(struct.pack('<Bbbb', flags, x, 0, 0))

    async def until(self, predicate, label, heartbeat=None, timeout=5):
        async def read():
            while True:
                if heartbeat is not None:
                    await self.send(*heartbeat)
                msg = await self.ws.receive()
                if msg.type == aiohttp.WSMsgType.BINARY:
                    self.frame = self.frame.update(msg.data)
                elif msg.type == aiohttp.WSMsgType.TEXT:
                    if msg.data in ('O', 'V', 'F'):
                        self.role = msg.data
                    elif msg.data == 'D':
                        self.disarmed = True
                    else:
                        raise AssertionError(f'unexpected WebSocket text {msg.data!r}')
                else:
                    raise AssertionError(f'WebSocket closed while waiting for {label}: {msg}')
                if self.frame.poses and self.frame.statuses and predicate(self.frame):
                    return self.frame

        try:
            return await asyncio.wait_for(read(), timeout)
        except asyncio.TimeoutError as exc:
            raise AssertionError(f'timed out waiting for {label}, last frame {self.frame}') from exc


class TestLive(unittest.TestCase):
    def test_live(self, origin):
        asyncio.run(asyncio.wait_for(self.scenario(origin), 100))

    async def scenario(self, origin):
        url = origin + '/ws'
        async with aiohttp.ClientSession() as session:
            # The deliberately mismatched Origin is also a readiness probe.
            while True:
                try:
                    async with session.ws_connect(url, origin='http://example.invalid'):
                        self.fail('cross-origin controller accepted')
                except aiohttp.ClientConnectorError:
                    await asyncio.sleep(0.05)
                except aiohttp.WSServerHandshakeError as exc:
                    self.assertEqual(exc.status, 403)
                    break

            async with session.ws_connect(url, origin=origin) as ws, \
                    session.ws_connect(url, origin=origin) as other:
                pilot, viewer = Client(ws), Client(other)
                start = await pilot.until(lambda f: pilot.role == 'O', 'initial state and owner')
                self.assertEqual((start.mode, start.stage, start.camp, start.completed),
                                 (HOLD, 0, 0, 0))
                self.assertAlmostEqual(start.time, 0.02, places=5)
                self.assertAlmostEqual(start.x, -3.112, delta=.008)
                self.assertAlmostEqual(start.y, 0., delta=.008)
                await viewer.until(lambda f: viewer.role == 'V', 'viewer role')

                # The observer cannot arm the robot, even with valid packets.
                await viewer.send(HOLD)
                await viewer.send(MANUAL, 50)
                frozen = await pilot.until(lambda f: f.poses >= start.poses + 3
                                           and f.statuses > start.statuses, 'observer denial')
                self.assertEqual((frozen.mode, frozen.time), (HOLD, start.time))

                await pilot.send(HOLD)
                driven = await pilot.until(lambda f: f.mode == MANUAL and f.x > start.x + 0.02,
                                           'manual travel', (MANUAL, 16))
                # Stop heartbeats, observe the watchdog, and verify that AUTO
                # is ignored until a fresh neutral packet arms the connection.
                paused = await pilot.until(lambda f: pilot.disarmed and f.mode == HOLD
                                           and f.time > driven.time, 'watchdog')
                paused = await pilot.until(lambda f: f.statuses > paused.statuses, 'paused time')
                await pilot.send(AUTO)
                still = await pilot.until(lambda f: f.statuses > paused.statuses, 'neutral interlock')
                self.assertEqual((still.mode, still.time), (HOLD, paused.time))
                await pilot.send(HOLD)
                await pilot.until(lambda f: f.mode == AUTO and f.stage == 2,
                                  'MPC return', (AUTO,))
                await pilot.until(lambda f: f.mode == AUTO and f.stage == 3,
                                  'resume autonomous route', (AUTO,))
                stopped = await pilot.until(lambda f: f.mode == HOLD, 'pause', (HOLD,))
                stable = await pilot.until(lambda f: f.statuses > stopped.statuses,
                                           'paused status', (HOLD,))
                held = await pilot.until(lambda f: f.statuses > stable.statuses,
                                         'frozen time', (HOLD,))
                self.assertEqual(held.time, stable.time)

                await pilot.send(RESET)
                rewind = await pilot.until(lambda f: f.time < held.time and f.stage == 0, 'reset time')
                fresh = await pilot.until(lambda f: f.poses > rewind.poses, 'pose after reset')
                self.assertEqual(fresh.mode, HOLD)
                self.assertAlmostEqual(fresh.time, start.time)
                self.assertAlmostEqual(fresh.x, start.x)
                await pilot.send(HOLD)
                moving = await pilot.until(lambda f: f.mode == MANUAL and f.x > fresh.x + 0.005,
                                           'travel after reset', (MANUAL, 16))
                await ws.close()
                # Skip the viewer backlog from before the controlling client left.
                released = await viewer.until(lambda f: viewer.role == 'F', 'release on disconnect')
                await viewer.until(lambda f: f.poses > released.poses and f.mode == HOLD
                                   and f.time >= moving.time, 'stop after disconnect')
                await other.send_str('C')
                await viewer.until(lambda f: viewer.role == 'O', 'transfer of control')
                await other.send_str('R')
                await viewer.until(lambda f: viewer.role == 'F', 'explicit release')

                # Run from a clean start, then read another complete status
                # cycle after the BT has returned and the controller stops.
                await other.send_str('C')
                await viewer.until(lambda f: viewer.role == 'O', 'new pilot')
                await viewer.send(HOLD)
                await viewer.until(lambda f: f.mode == HOLD, 'arm for reset', (HOLD,))
                await viewer.send(RESET)
                await viewer.until(lambda f: f.stage == 0 and f.time == .02, 'new match', (HOLD,))
                await viewer.send(HOLD)
                won = await viewer.until(lambda f: f.mode == 4, 'possession', (AUTO,), timeout=75)
                final = await viewer.until(lambda f: f.statuses >= won.statuses + 2, 'final status')
                self.assertEqual((final.mode, final.stage, final.camp, final.completed), (4, 26, 4, 4))
                self.assertGreater(final.time, 0)
                self.assertLess(final.time, 37.54)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
