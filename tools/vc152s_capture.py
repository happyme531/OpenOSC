# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial==3.5"]
# ///
"""Read an OpenOSC ADC record from the VC152S CDC port and save it as CSV."""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path
from time import monotonic


@dataclass
class Channel:
    name: str
    count: int
    interval: float
    origin: float
    gain: float
    zero: float
    reference: float
    volts: list[float]

    @classmethod
    def preamble(cls, line):
        name, encoding, kind, count, _, interval, origin, _, gain, zero, reference = line.split(",")
        if encoding != "0" or kind != "0":
            raise ValueError("Expected one ADC byte per point")
        return cls(name, int(count), float(interval), float(origin), float(gain), float(zero),
                   float(reference), [])

    def decode(self, payload):
        self.volts = [(code - self.reference - self.zero) * self.gain for code in payload]


class Console:
    # The slowest fresh record permits 200 s acquisition + 50 s re-arm margin + 1 s.
    FRAME_TIMEOUT = 260

    def __init__(self, port):
        from serial import Serial

        self.serial = Serial(port, 115200, timeout=0.4, write_timeout=2)
        self.serial.reset_input_buffer()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.serial.close()

    def write(self, command):
        self.serial.write((command + "\n").encode("ascii"))

    def read(self, size, timeout=10):
        deadline = monotonic() + timeout
        result = bytearray()
        while len(result) < size:
            result.extend(self.serial.read(size - len(result)))
            if monotonic() >= deadline and len(result) < size:
                raise TimeoutError(f"Short SCPI reply, {len(result)}/{size} bytes")
        return bytes(result)

    def query(self, command):
        self.write(command)
        line = self.serial.readline()
        if not line.endswith(b"\n"):
            raise TimeoutError(f"No complete reply to {command}: {line!r}")
        return line.decode("ascii").strip()

    def capture(self):
        self.write(":WAV:FRAM?")
        first = self.read(1, timeout=self.FRAME_TIMEOUT)
        if first != b"#":
            error = first + self.serial.readline()
            raise ValueError(f"Waveform request failed: {error.decode('ascii').strip()}")
        digits = int(self.read(1))
        block = self.read(int(self.read(digits)))
        if self.read(1) != b"\n":
            raise ValueError("Missing SCPI block terminator")
        header, remainder = block.split(b"\n", 1)
        sequence, channel_count = map(int, header.split(b","))
        channels = []
        for _ in range(channel_count):
            line, remainder = remainder.split(b"\n", 1)
            channels.append(Channel.preamble(line.decode("ascii")))
        if sum(ch.count for ch in channels) != len(remainder):
            raise ValueError("Waveform length does not match its preamble")
        for ch in channels:
            ch.decode(remainder[:ch.count])
            remainder = remainder[ch.count:]
        return sequence, channels


def find_port():
    from serial.tools.list_ports import comports

    ports = [p.device for p in comports() if (p.vid, p.pid) == (0x0483, 0x572A)]
    if len(ports) != 1:
        raise ValueError(f"Expected one OpenOSC CDC port, found {ports}; use --port")
    return ports[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--port")
    args = parser.parse_args()
    with Console(args.port or find_port()) as console:
        print(console.query("*IDN?"))
        console.write(":WAV:POIN 0")
        sequence, channels = console.capture()
    with args.csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["channel", "time_s", "volts"])
        for ch in channels:
            writer.writerows((ch.name, ch.origin + index * ch.interval, value)
                             for index, value in enumerate(ch.volts))
    print(f"Frame {sequence}")
    for ch in channels:
        print(f"{ch.name}: {ch.count} points at {1 / ch.interval:g} Sa/s, "
              f"{min(ch.volts):g} to {max(ch.volts):g} V")


if __name__ == "__main__":
    main()
