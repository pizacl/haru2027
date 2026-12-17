#!/usr/bin/env python3
"""Operator PC. All HTTP and WebSocket traffic stays on this side of the radio."""
import asyncio
from pathlib import Path
import signal
import time

from aiohttp import web, WSMsgType
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from radio import SerialRadio, SimRadio

STOP = bytes(4)
RESET = bytes([3, 0, 0, 0])
STATIC = Path(get_package_share_directory("haru27_webgui")) / "static"


class Bridge(Node):
    def __init__(self):
        super().__init__("haru27_webgui")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = self.declare_parameter("port", 8765).value
        device = self.declare_parameter("serial_device", "").value
        self.radio = SerialRadio(device) if device else SimRadio(self.get_namespace())
        self.physical = bool(device)
        self.latest = None
        self.browsers = {}
        self.owner = None
        self.last_command = self.last_frame = 0.
        self.armed = False
        self.priority = self.pending = None
        self.next_send = 0.
        self.sequence = 0

    def receive(self):
        try:
            data = self.radio.read()
        except BlockingIOError:
            return
        if len(data) != 4:
            return
        self.last_frame = time.monotonic()
        self.latest = data
        for ready in self.browsers.values():
            ready.set()

    def publish(self, data):
        try:
            self.radio.write(data)
        except (BlockingIOError, ConnectionRefusedError):
            pass  # Never replay a previous command after a dropout.

    def disarm(self):
        self.armed = False
        self.priority, self.pending = STOP, None

    def queue(self, packet):
        # A reset is a single event. The browser immediately returns to HOLD.
        mode = packet[0] & 3
        if mode == 3:
            self.priority, self.pending = STOP if self.physical else RESET, None
            self.armed = False
        elif mode == 0 or (mode == 1 and not packet[0] & 4):
            self.pending = None
            if self.priority != RESET and (mode == 0 or self.priority != STOP):
                self.priority = STOP if mode == 0 else packet
        else:
            self.pending = packet

    def flush(self, now):
        # Limit the shared robot link, including ownership changes and watchdog
        # stops. Never catch up missed periods with a burst of stale commands.
        if now < self.next_send:
            return
        if self.priority is not None:
            packet, self.priority = self.priority, None
        elif self.pending is not None:
            packet, self.pending = self.pending, None
        else:
            return
        self.publish(bytes([(self.sequence << 3) | (packet[0] & 7)]) + packet[1:])
        self.sequence = (self.sequence + 1) & 31
        self.next_send = time.monotonic() + .05

    async def pump(self):
        # All WebSockets and radio I/O run in one loop. A slow browser
        # skips old frames and cannot block the watchdog or another client.
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)
            self.receive()
            now = time.monotonic()
            if self.armed and (now-self.last_command > .25 or now-self.last_frame > .35):
                self.disarm()
                if self.owner is not None:
                    asyncio.create_task(self.owner.send_str("D"))
            self.flush(now)
            await asyncio.sleep(.004)

    async def stream(self, ws, ready):
        while not ws.closed:
            await ready.wait()
            ready.clear()
            if self.latest is not None and time.monotonic() - self.last_frame < .35:
                await ws.send_bytes(self.latest)

    async def roles(self):
        for ws in list(self.browsers):
            if not ws.closed:
                role = "O" if self.owner is ws else "V"
                if self.physical:
                    await ws.send_str("H")  # local UI only, no simulation reset
                await ws.send_str("F" if self.owner is None else role)

    async def socket(self, request):
        # Serve only same-origin browser controls. Docker exposes this node
        # on the loopback interface of the host.
        if request.headers.get("Origin") != f"{request.scheme}://{request.host}":
            raise web.HTTPForbidden()
        ws = web.WebSocketResponse(max_msg_size=64, heartbeat=5, compress=False)
        await ws.prepare(request)
        # Start with the next radio slot. Replaying the cached frame here
        # would count an extra sample in the monitor's first second.
        ready = self.browsers[ws] = asyncio.Event()
        if self.owner is None:
            self.owner = ws
            self.disarm()
        sender = asyncio.create_task(self.stream(ws, ready))
        previous = None
        try:
            await self.roles()
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    if msg.data == "C" and self.owner is None:
                        self.owner = ws
                        self.disarm()
                        previous = None
                        await self.roles()
                    elif msg.data == "R" and self.owner is ws:
                        self.disarm()
                        self.owner = None
                        await self.roles()
                    continue
                if ws is not self.owner or msg.type != WSMsgType.BINARY:
                    continue
                packet = msg.data
                if len(packet) != 4:
                    self.disarm()
                    await ws.close(code=1008, message=b"invalid control packet")
                    break
                seq = packet[0] >> 3
                if previous is not None and not 0 < (seq - previous) % 32 < 16:
                    continue
                previous = seq
                now = time.monotonic()
                if now-self.last_frame > .35:
                    continue
                # A fresh zero command is mandatory on every connection,
                # ownership transfer and watchdog timeout.
                if packet[0] & 3 == 0:
                    self.armed = True
                if self.armed:
                    self.last_command = now
                    self.queue(packet)
        finally:
            if ws is self.owner:
                self.disarm()
                self.owner = None
            self.browsers.pop(ws, None)
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)
            await self.roles()
        return ws


async def main():
    # Run shutdown on the same thread as spin_once. The default ROS signal
    # handler can invalidate its wait set between ok() and spin_once().
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, rclpy.try_shutdown)
    bridge = Bridge()
    app = web.Application()

    async def index(_request):
        return web.FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-store"})

    app.router.add_get("/", index)
    app.router.add_get("/ws", bridge.socket)
    app.router.add_static("/static/", STATIC)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, bridge.host, bridge.port).start()
    bridge.get_logger().info(f"WebGUI ready on {bridge.host}:{bridge.port}")
    try:
        await bridge.pump()
    finally:
        for ws in list(bridge.browsers):
            await ws.close()
        await runner.cleanup()
        bridge.radio.close()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
