"""Exercise the station on a pseudoterminal only."""
import os
from pathlib import Path
import pty
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from radio import SerialRadio


class TestRadio(unittest.TestCase):
    def test_only_packets(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        radio = SerialRadio(os.ttyname(slave))
        self.addCleanup(radio.close)
        radio.write(bytes([0, 10, 13, 255]))
        self.assertEqual(os.read(master, 32), bytes([0, 10, 13, 255]))
        with self.assertRaises(OSError):
            radio.write(b"abcde")
        os.write(master, b"ab")
        self.assertEqual(radio.read(), b"")
        os.write(master, b"cd")
        self.assertEqual(radio.read(), b"abcd")
        os.write(master, b"e")
        self.assertEqual(radio.read(), b"")
        time.sleep(.02)
        os.write(master, b"wxyz")
        self.assertEqual(radio.read(), b"wxyz")
        os.write(master, b"12345678")
        self.assertEqual(radio.read(), b"")


if __name__ == "__main__":
    unittest.main()
