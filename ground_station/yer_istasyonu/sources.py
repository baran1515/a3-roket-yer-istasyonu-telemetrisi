"""Byte sources for the ground station: serial radio, UDP, recorded file."""
from __future__ import annotations

import socket
import time


class SerialSource:
    """RF modem connected over USB-UART (e.g. /dev/ttyUSB0, COM5)."""

    def __init__(self, port: str, baud: int = 57600):
        import serial  # pyserial, only needed for real hardware
        self.ser = serial.Serial(port, baud, timeout=0)

    def read(self) -> bytes:
        return self.ser.read(4096)

    def close(self):
        self.ser.close()


class UdpSource:
    """Frames forwarded over UDP (simulator, or a remote receiver PC)."""

    def __init__(self, bind: str = "0.0.0.0:5600"):
        host, port = bind.rsplit(":", 1)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, int(port)))
        self.sock.setblocking(False)

    def read(self) -> bytes:
        chunks = []
        try:
            while True:
                chunks.append(self.sock.recv(65535))
        except (BlockingIOError, ConnectionResetError):
            pass
        return b"".join(chunks)

    def close(self):
        self.sock.close()


class ReplaySource:
    """Plays back a raw recording (.bin) at a selectable speed."""

    def __init__(self, path: str, speed: float = 1.0, chunk: int = 48, rate_hz: float = 10.0):
        with open(path, "rb") as fh:
            self.data = fh.read()
        self.pos = 0
        self.chunk = chunk
        self.period = 1.0 / (rate_hz * speed)
        self.next_t = time.time()

    def read(self) -> bytes:
        out = bytearray()
        now = time.time()
        while now >= self.next_t and self.pos < len(self.data):
            out += self.data[self.pos:self.pos + self.chunk]
            self.pos += self.chunk
            self.next_t += self.period
        return bytes(out)

    @property
    def finished(self) -> bool:
        return self.pos >= len(self.data)

    def close(self):
        pass


def open_source(args):
    if args.serial:
        return SerialSource(args.serial, args.baud)
    if args.udp:
        return UdpSource(args.udp)
    return ReplaySource(args.replay, args.speed)
