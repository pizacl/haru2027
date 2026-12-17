"""Measure the robot link on both sides of two independent live sessions."""
import asyncio
import socket
import struct
import time
import unittest

import aiohttp
import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest


# Linux does not expose SO_TIMESTAMPNS in every Python build. Use 64-bit
# timespecs, including the time64 option on a 32-bit userspace.
TIMESTAMPNS = getattr(socket, 'SO_TIMESTAMPNS', 35 if struct.calcsize('l') == 8 else 64)
TIMESPEC = struct.Struct('=qq')


class Probe:
    def __init__(self, namespace, local, peer):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.setsockopt(socket.SOL_SOCKET, TIMESTAMPNS, 1)
        self.sock.bind(f'\0haru27:{local}/{namespace}'.encode())
        self.peer = f'\0haru27:{peer}/{namespace}'.encode()
        self.times = []
        self.packets = []

    def drain(self):
        while True:
            try:
                data, info, _, peer = self.sock.recvmsg(5, socket.CMSG_SPACE(TIMESPEC.size))
            except BlockingIOError:
                return
            if len(data) != 4 or peer != self.peer:
                raise AssertionError(f'unexpected robot link packet {data!r} from {peer!r}')
            # Kernel timestamps distinguish an actual burst from a backlog
            # drained after the test process was preempted.
            sec, ns = next(TIMESPEC.unpack(v) for level, name, v in info
                           if (level, name) == (socket.SOL_SOCKET, TIMESTAMPNS))
            self.times.append(sec * 1_000_000_000 + ns)
            self.packets.append(data)


@pytest.mark.launch_test
def generate_test_description():
    host = '127.0.0.1'
    with socket.socket() as sock:
        sock.bind((host, 0))
        port = sock.getsockname()[1]
    up, down = f'up_{port}', f'down_{port}'
    # Bind before starting the processes to include any startup transmissions.
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='haru27_webgui', executable='web_node', namespace=up,
                                parameters=[{'host': host, 'port': port}]),
        launch_ros.actions.Node(package='haru27_sim', executable='live_match', namespace=down),
        launch_testing.actions.ReadyToTest(),
    ]), {'origin': f'http://{host}:{port}', 'uplink': Probe(up, 'robot', 'pilot'),
         'downlink': Probe(down, 'pilot', 'robot')}


class TestBandwidth(unittest.TestCase):
    def test_both_directions(self, origin, uplink, downlink):
        self.addCleanup(uplink.sock.close)
        self.addCleanup(downlink.sock.close)
        asyncio.run(asyncio.wait_for(self.exercise(origin, uplink, downlink), 15))
        for name, link in [('uplink', uplink), ('downlink', downlink)]:
            with self.subTest(link=name):
                self.assertGreaterEqual(len(link.times), 25)
                gaps = [b-a for a, b in zip(link.times, link.times[1:])]
                print(f'{name}: {len(link.times)} packets, minimum gap {min(gaps)/1e6:.3f} ms')
                self.assertGreaterEqual(min(gaps), 49_900_000)  # allow 0.1 ms clock slew
                # No half-open one-second window may contain a 21st datagram.
                for a, b in zip(link.times, link.times[20:]):
                    self.assertGreaterEqual(b-a, 1_000_000_000)
        seq = [p[0] >> 3 for p in uplink.packets]
        self.assertTrue(all((b-a) % 32 == 1 for a, b in zip(seq, seq[1:])))
        modes = [p[0] & 3 for p in uplink.packets]
        self.assertIn(1, modes)
        self.assertIn(2, modes)
        self.assertEqual(modes.count(3), 1)
        self.assertEqual(modes[-1], 0)
        for i, packet in enumerate(downlink.packets):
            self.assertEqual(packet[0] & 7, 7 if i % 4 == 0 else 0)

    async def exercise(self, origin, up, down):
        async def sample():
            next_pose = 0.
            while True:
                up.drain()
                down.drain()
                if time.monotonic() >= next_pose:
                    try:
                        up.sock.sendto(bytes(4), up.peer)
                    except ConnectionRefusedError:
                        pass  # The web node may still be starting.
                    next_pose = time.monotonic() + .05
                await asyncio.sleep(.01)

        async def role(ws, expected):
            async for msg in ws:
                if msg.type == aiohttp.WSMsgType.TEXT and msg.data == expected:
                    return
            self.fail(f'connection closed before role {expected}')

        async def burst(ws, flags, duration):
            await ws.send_bytes(bytes(4))  # neutral to arm
            seq = 0
            end = time.monotonic() + duration
            while time.monotonic() < end:
                for _ in range(8):
                    seq = (seq + 1) & 31
                    await ws.send_bytes(bytes([(seq << 3) | flags, 12, 0, 0]))
                await asyncio.sleep(.012)
            return seq

        async with asyncio.TaskGroup() as group, aiohttp.ClientSession() as session:
            sampler = group.create_task(sample())
            while True:
                try:
                    # A request without Origin cannot claim the controller.
                    async with session.get(origin + '/ws') as response:
                        self.assertEqual(response.status, 403)
                    break
                except aiohttp.ClientConnectorError:
                    await asyncio.sleep(.05)
            while not down.packets:
                await asyncio.sleep(.01)
            self.assertEqual(up.packets, [])
            # Restart the independent live match between slots. Neither the
            # packet budget nor the status cadence should restart with it.
            down.sock.sendto(bytes(4), down.peer)
            await asyncio.sleep(.065)
            down.sock.sendto(bytes([11, 0, 0, 0]), down.peer)  # sequence 1, reset
            a, b, c = [await session.ws_connect(origin + '/ws', origin=origin) for _ in range(3)]
            await role(a, 'O')
            await role(b, 'V')
            await role(c, 'V')
            await c.send_str('C')
            await burst(c, 2, .16)
            self.assertEqual(up.packets, [bytes(4)])  # one stop, no viewer commands
            seq = await burst(a, 5, 1.25)
            await a.send_bytes(bytes([(((seq+1) & 31) << 3) | 3, 0, 0, 0]))
            await a.send_bytes(bytes([((seq+2) & 31) << 3, 0, 0, 0]))
            await asyncio.sleep(.12)
            await a.send_str('R')
            await role(b, 'F')
            await b.send_str('C')
            await role(b, 'O')
            await burst(b, 2, .65)
            await b.close()
            await role(c, 'F')
            for _ in range(5):
                await c.send_str('C')
                await role(c, 'O')
                await c.send_str('R')
                await role(c, 'F')
            await a.close()
            await c.close()
            await asyncio.sleep(.15)
            sampler.cancel()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
