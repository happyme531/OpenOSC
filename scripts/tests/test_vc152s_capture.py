import sys
import unittest
from io import BytesIO
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import vc152s_capture as capture


class TimedPort:
    def __init__(self, first_byte, body_delay=0):
        self.time = 0
        self.first_byte = first_byte
        self.body_delay = body_delay
        self.stream = BytesIO()

    def write(self, command):
        assert command == b":WAV:FRAM?\n"
        body = b"1,1\nCHAN1,0,0,1,1,1,0,0,1,0,128\n\x81"
        self.stream = BytesIO(b"#2" + str(len(body)).encode() + body + b"\n")

    def read(self, count):
        # Four header bytes: '#', the digit count and the two length digits.
        ready = self.first_byte if self.stream.tell() < 4 else self.first_byte + self.body_delay
        if self.time < ready:
            self.time += 1
            return b""
        return self.stream.read(count)


class SlowCapture(unittest.TestCase):
    def capture_at(self, first_byte, body_delay=0):
        port = TimedPort(first_byte, body_delay)
        console = capture.Console.__new__(capture.Console)
        console.serial = port
        with patch.object(capture, "monotonic", lambda: port.time):
            return console.capture()

    def test_fresh_frame_at_firmware_deadline(self):
        sequence, channels = self.capture_at(251)
        self.assertEqual(sequence, 1)
        self.assertEqual(channels[0].volts, [1.0])

    def test_stalled_transfer_has_its_own_short_deadline(self):
        with self.assertRaises(TimeoutError):
            self.capture_at(251, body_delay=11)
