"""Rocket telemetry frame (mirror of firmware/Core/Inc/telemetry.h).

Frame: AA 55 | len=42 | msg_id=1 | payload(42) | crc16 (CCITT-FALSE over len..payload)
"""
from __future__ import annotations

import struct
from dataclasses import asdict, dataclass

SYNC = b"\xAA\x55"
MSG_FLIGHT = 0x01
PAYLOAD_LEN = 42
FRAME_LEN = 4 + PAYLOAD_LEN + 2  # 48

# seq t_ms lat lon gps_alt baro_alt pressure temp ax ay az vz state sats fix flags reserved
PAYLOAD = struct.Struct("<HIiiiiIhhhhhBBBBH")
assert PAYLOAD.size == PAYLOAD_LEN

STATE_NAMES = ["PAD", "BOOST", "COAST", "APOGEE", "DROGUE", "MAIN", "LANDED"]

F_BARO_OK, F_IMU_OK, F_GPS_OK, F_DROGUE, F_MAIN = (1 << i for i in range(5))


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class FlightData:
    seq: int
    t_ms: int
    lat_e7: int
    lon_e7: int
    gps_alt_dm: int
    baro_alt_dm: int
    pressure_pa: int
    temp_cdeg: int
    ax_mg: int
    ay_mg: int
    az_mg: int
    vz_dms: int
    state: int
    sats: int
    fix: int
    flags: int

    # -- engineering units -------------------------------------------------
    @property
    def t(self) -> float:
        return self.t_ms / 1000.0

    @property
    def lat(self) -> float:
        return self.lat_e7 / 1e7

    @property
    def lon(self) -> float:
        return self.lon_e7 / 1e7

    @property
    def baro_alt_m(self) -> float:
        return self.baro_alt_dm / 10.0

    @property
    def gps_alt_m(self) -> float:
        return self.gps_alt_dm / 10.0

    @property
    def vz(self) -> float:
        return self.vz_dms / 10.0

    @property
    def accel_g(self) -> tuple[float, float, float]:
        return self.ax_mg / 1000.0, self.ay_mg / 1000.0, self.az_mg / 1000.0

    @property
    def temp_c(self) -> float:
        return self.temp_cdeg / 100.0

    @property
    def state_name(self) -> str:
        return STATE_NAMES[self.state] if self.state < len(STATE_NAMES) else f"?{self.state}"

    def as_row(self) -> dict:
        row = asdict(self)
        row.update(t_s=self.t, lat=self.lat, lon=self.lon, baro_alt_m=self.baro_alt_m,
                   gps_alt_m=self.gps_alt_m, vz_ms=self.vz, state_name=self.state_name)
        return row


def pack(d: FlightData) -> bytes:
    payload = PAYLOAD.pack(d.seq & 0xFFFF, d.t_ms, d.lat_e7, d.lon_e7, d.gps_alt_dm, d.baro_alt_dm,
                           d.pressure_pa, d.temp_cdeg, d.ax_mg, d.ay_mg, d.az_mg, d.vz_dms,
                           d.state, d.sats, d.fix, d.flags, 0)
    body = bytes([PAYLOAD_LEN, MSG_FLIGHT]) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


def unpack(frame: bytes) -> FlightData:
    if len(frame) != FRAME_LEN or frame[:2] != SYNC or frame[2] != PAYLOAD_LEN or frame[3] != MSG_FLIGHT:
        raise ValueError("bad header")
    (crc,) = struct.unpack_from("<H", frame, FRAME_LEN - 2)
    if crc16(frame[2:FRAME_LEN - 2]) != crc:
        raise ValueError("bad crc")
    fields = PAYLOAD.unpack_from(frame, 4)[:-1]  # drop reserved
    return FlightData(*fields)


class StreamParser:
    """Recover frames from a raw byte stream (radio UART).

    * searches the 2-byte sync word
    * validates length, message id and CRC
    * on any error drops ONE byte and searches again, so a frame that starts
      inside a corrupted one is not lost
    * counts lost packets from the 16-bit sequence number
    """

    def __init__(self):
        self.buf = bytearray()
        self.frames = 0
        self.crc_errors = 0
        self.bytes_dropped = 0
        self.lost = 0
        self._last_seq: int | None = None

    def feed(self, data: bytes) -> list[FlightData]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                keep = 1 if self.buf[-1:] == SYNC[:1] else 0
                self.bytes_dropped += len(self.buf) - keep
                del self.buf[:len(self.buf) - keep]
                break
            if i:
                self.bytes_dropped += i
                del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                break
            frame = bytes(self.buf[:FRAME_LEN])
            try:
                d = unpack(frame)
            except ValueError as exc:
                if "crc" in str(exc):
                    self.crc_errors += 1
                self.bytes_dropped += 1
                del self.buf[:1]
                continue
            del self.buf[:FRAME_LEN]
            self._count_loss(d.seq)
            self.frames += 1
            out.append(d)
        return out

    def _count_loss(self, seq: int) -> None:
        if self._last_seq is not None:
            gap = (seq - self._last_seq - 1) & 0xFFFF
            if gap < 1000:  # larger jump = flight computer reboot
                self.lost += gap
        self._last_seq = seq

    @property
    def loss_pct(self) -> float:
        total = self.frames + self.lost
        return 100.0 * self.lost / total if total else 0.0
