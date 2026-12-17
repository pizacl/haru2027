"""One 4-byte packet per RF slot. No extra bytes or discovery on this link."""
import os
import socket
import termios
import time
import tty


class SimRadio:
    def __init__(self, namespace):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind(b"\0haru27:pilot" + namespace.encode())
        self.robot = b"\0haru27:robot" + namespace.encode()

    def read(self):
        data, peer = self.sock.recvfrom(5)
        return data if peer == self.robot else b""

    def write(self, data):
        self.sock.sendto(data, self.robot)

    def close(self):
        self.sock.close()


class SerialRadio:
    """USB-UART packet modem, 115200 8N1. The modem checks RF CRC and boundaries."""
    def __init__(self, path):
        self.fd = os.open(path, os.O_NONBLOCK | os.O_NOCTTY | os.O_RDWR)
        try:
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] &= ~(termios.CSTOPB | termios.CRTSCTS)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSAFLUSH, attrs)
        except BaseException:
            self.close()
            raise
        self.partial = b""
        self.first_byte = 0.

    def read(self):
        now = time.monotonic()
        if now - self.first_byte >= .010:
            self.partial = b""
        data = os.read(self.fd, 4096)
        if not data:
            raise ConnectionError("radio disconnected")
        if not self.partial:
            self.first_byte = now
        data = self.partial + data
        self.partial = data if len(data) < 4 else b""
        # A backlog, an overlong frame or a split write isn't a fresh state.
        return data if len(data) == 4 else b""

    def write(self, data):
        if len(data) != 4 or os.write(self.fd, data) != 4:
            raise OSError("incomplete radio packet")

    def close(self):
        os.close(self.fd)
