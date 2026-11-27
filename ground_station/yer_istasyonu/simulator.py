#!/usr/bin/env python3
"""Synthetic A3-class flight for testing the ground station without hardware.

1-D vertical model: thrust phase, quadratic drag, ballistic coast, drogue and
main parachute descent. The drag constant is tuned automatically so that the
apogee matches --apogee-ft (default 15,000 ft). Frames are produced at 10 Hz
with the same packet format as the flight computer and sent to UDP or a file.
Channel errors (packet loss, bit flips) can be injected to test the parser.

    python -m yer_istasyonu.simulator --udp 127.0.0.1:5600 --speedup 4
    python -m yer_istasyonu.simulator --file flight.bin --loss 2 --bitflip 0.5

All values are synthetic; they do not represent measured flight data.
"""
from __future__ import annotations

import argparse
import math
import random
import socket
import time

from yer_istasyonu.protocol import F_BARO_OK, F_DROGUE, F_GPS_OK, F_IMU_OK, F_MAIN, FlightData, pack

G = 9.80665
P0 = 101325.0
PAD = (39.7210, 32.2760, 950.0)  # arbitrary launch site lat, lon, MSL [m]


def isa_pressure(h_m: float) -> float:
    return P0 * (1 - h_m / 44330.0) ** 5.255


class Rocket:
    def __init__(self, mass=22.0, thrust=1900.0, burn=4.2, drogue_v=25.0, main_v=6.0, main_alt=600.0):
        self.mass, self.thrust, self.burn = mass, thrust, burn
        self.drogue_v, self.main_v, self.main_alt = drogue_v, main_v, main_alt
        self.k = 0.0  # drag / mass [1/m]

    def accel(self, t, v, state):
        """Returns (vertical acceleration, axial specific force in g)."""
        if state in ("DROGUE", "MAIN"):
            vt = self.drogue_v if state == "DROGUE" else self.main_v
            a = -G - (G / (vt * vt)) * v * abs(v)        # drag balances gravity at vt
            return a, (a + G) / G
        thrust = self.thrust / self.mass if t < self.burn else 0.0
        drag = -self.k * v * abs(v)
        a = thrust + drag - G
        return a, (thrust + drag) / G                   # accelerometer: no gravity term

    def apogee(self, k, dt=0.01):
        self.k = k
        t = h = v = 0.0
        while True:
            a, _ = self.accel(t, v, "ASCENT")
            v += a * dt
            h += v * dt
            t += dt
            if t > self.burn and v <= 0:
                return h

    def tune(self, target_m):
        lo, hi = 0.0, 0.05
        for _ in range(60):
            mid = (lo + hi) / 2
            if self.apogee(mid) > target_m:
                lo = mid
            else:
                hi = mid
        self.k = (lo + hi) / 2
        return self.k


def flight(args):
    r = Rocket()
    target = args.apogee_ft * 0.3048
    r.tune(target)
    rng = random.Random(args.seed)
    dt, out_period = 0.01, 1.0 / args.rate
    t = h = v = 0.0
    x = y = 0.0
    state = "PAD"
    seq = 0
    next_out = 0.0
    pad_time = args.pad_s
    max_h = 0.0
    landed_t = None
    apogee_t = 0.0
    while True:
        if t >= pad_time:
            ft = t - pad_time
            if state == "PAD":
                state = "BOOST"
            a, f_g = r.accel(ft, v, {"BOOST": "ASCENT", "COAST": "ASCENT"}.get(state, state))
            if state == "BOOST" and ft >= r.burn:
                state = "COAST"
            if state == "COAST" and v <= 0:
                state, apogee_t = "APOGEE", t
            elif state == "APOGEE" and t - apogee_t >= 1.0:  # deployment delay
                state = "DROGUE"
            elif state == "DROGUE" and h <= r.main_alt:
                state = "MAIN"
            elif state in ("MAIN", "DROGUE") and h <= 0:
                state, h, v, a, f_g = "LANDED", 0.0, 0.0, 0.0, 1.0
            if state != "LANDED":
                v += a * dt
                h = max(0.0, h + v * dt)
                if state in ("DROGUE", "MAIN"):  # wind drift under canopy
                    x += args.wind * dt
                    y += 0.4 * args.wind * dt
        else:
            f_g = 1.0
        max_h = max(max_h, h)

        if t >= next_out:
            next_out += out_period
            st_idx = ["PAD", "BOOST", "COAST", "APOGEE", "DROGUE", "MAIN", "LANDED"].index(state)
            p = isa_pressure(h) + rng.gauss(0, 6)
            lat = PAD[0] + y / 111319.5
            lon = PAD[1] + x / (111319.5 * math.cos(math.radians(PAD[0])))
            flags = F_BARO_OK | F_IMU_OK | F_GPS_OK
            if st_idx >= 4:
                flags |= F_DROGUE
            if st_idx >= 5:
                flags |= F_MAIN
            d = FlightData(
                seq=seq & 0xFFFF, t_ms=int(t * 1000), lat_e7=int(lat * 1e7), lon_e7=int(lon * 1e7),
                gps_alt_dm=int((PAD[2] + h + rng.gauss(0, 3)) * 10), baro_alt_dm=int((h + rng.gauss(0, 0.5)) * 10),
                pressure_pa=int(p), temp_cdeg=int((15 - 0.0065 * h) * 100),
                ax_mg=max(-32768, min(32767, int((f_g + rng.gauss(0, 0.02)) * 1000))),
                ay_mg=int(rng.gauss(0, 30)), az_mg=int(rng.gauss(0, 30)),
                vz_dms=max(-32768, min(32767, int(v * 10))), state=st_idx,
                sats=10 if state in ("PAD", "LANDED", "MAIN", "DROGUE") else 7, fix=3, flags=flags)
            seq += 1
            yield d, t
        if state == "LANDED":
            landed_t = t if landed_t is None else landed_t
            if t - landed_t >= args.post_s:
                break
        t += dt


def corrupt(frame: bytes, rng: random.Random, bitflip_pct: float) -> bytes:
    if rng.random() * 100 >= bitflip_pct:
        return frame
    b = bytearray(frame)
    i = rng.randrange(len(b))
    b[i] ^= 1 << rng.randrange(8)
    return bytes(b)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    out = ap.add_mutually_exclusive_group(required=True)
    out.add_argument("--udp", help="host:port to send frames to")
    out.add_argument("--file", help="write raw byte stream to this file")
    ap.add_argument("--apogee-ft", type=float, default=15000)
    ap.add_argument("--rate", type=float, default=10.0, help="telemetry rate Hz")
    ap.add_argument("--speedup", type=float, default=1.0, help="real-time factor for --udp")
    ap.add_argument("--loss", type=float, default=0.0, help="packet loss %%")
    ap.add_argument("--bitflip", type=float, default=0.0, help="%% of frames with one flipped bit")
    ap.add_argument("--noise-bytes", type=float, default=0.0, help="%% chance of garbage between frames")
    ap.add_argument("--wind", type=float, default=5.0, help="m/s drift under canopy")
    ap.add_argument("--pad-s", type=float, default=3.0)
    ap.add_argument("--post-s", type=float, default=3.0)
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args(argv)

    rng = random.Random(args.seed + 1)
    sock = None
    fh = None
    if args.udp:
        host, port = args.udp.rsplit(":", 1)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        dest = (host, int(port))
    else:
        fh = open(args.file, "wb")

    start = time.time()
    sent = dropped = max_alt = 0
    for d, t in flight(args):
        max_alt = max(max_alt, d.baro_alt_m)
        frame = corrupt(pack(d), rng, args.bitflip)
        if rng.random() * 100 < args.noise_bytes:
            frame = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 6))) + frame
        if rng.random() * 100 < args.loss:
            dropped += 1
            continue
        sent += 1
        if sock:
            delay = start + t / args.speedup - time.time()
            if delay > 0:
                time.sleep(delay)
            sock.sendto(frame, dest)
        else:
            fh.write(frame)
    if fh:
        fh.close()
    print(f"simulated flight: {sent} frames sent, {dropped} dropped, "
          f"apogee {max_alt:.0f} m ({max_alt / 0.3048:.0f} ft)")


if __name__ == "__main__":
    main()
