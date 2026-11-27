#!/usr/bin/env python3
"""A3 rocket ground station: live telemetry parsing and visualisation.

    python -m yer_istasyonu.app --serial /dev/ttyUSB0 --baud 57600   # real RF modem
    python -m yer_istasyonu.app --udp 0.0.0.0:5600                    # simulator / network
    python -m yer_istasyonu.app --replay logs/flight_x.bin --speed 5  # post-flight replay
    python -m yer_istasyonu.app --udp 0.0.0.0:5600 --headless          # console only

Every received byte is stored to logs/*.bin (exact replay) and every decoded
frame to logs/*.csv.
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import deque

from yer_istasyonu.protocol import STATE_NAMES, FlightData, StreamParser
from yer_istasyonu.recorder import Recorder
from yer_istasyonu.sources import ReplaySource, open_source

HISTORY = 6000  # 10 minutes at 10 Hz


class Telemetry:
    """Parser + history + link statistics, independent of the GUI."""

    def __init__(self):
        self.parser = StreamParser()
        self.hist = {k: deque(maxlen=HISTORY) for k in
                     ("t", "baro", "gps", "vz", "ax", "p", "temp", "lat", "lon")}
        self.last: FlightData | None = None
        self.last_rx = 0.0
        self.max_alt = 0.0
        self.max_vz = 0.0
        self.max_g = 0.0
        self.events: list[str] = []
        self._rate_win: deque = deque(maxlen=50)

    def ingest(self, data: bytes) -> list[FlightData]:
        frames = self.parser.feed(data)
        now = time.time()
        for d in frames:
            if self.last is not None and d.state != self.last.state:
                self.events.append(f"T+{d.t:7.1f}s  {self.last.state_name} -> {d.state_name}"
                                   f"  (alt {d.baro_alt_m:.0f} m)")
            self.last = d
            self.last_rx = now
            self._rate_win.append(now)
            h = self.hist
            h["t"].append(d.t)
            h["baro"].append(d.baro_alt_m)
            h["gps"].append(d.gps_alt_m)
            h["vz"].append(d.vz)
            h["ax"].append(d.accel_g[0])
            h["p"].append(d.pressure_pa / 100.0)
            h["temp"].append(d.temp_c)
            if d.fix:
                h["lat"].append(d.lat)
                h["lon"].append(d.lon)
            self.max_alt = max(self.max_alt, d.baro_alt_m)
            self.max_vz = max(self.max_vz, d.vz)
            self.max_g = max(self.max_g, d.accel_g[0])
        return frames

    @property
    def rate_hz(self) -> float:
        w = self._rate_win
        if len(w) < 2 or w[-1] == w[0]:
            return 0.0
        return (len(w) - 1) / (w[-1] - w[0])

    def status_lines(self) -> list[str]:
        p, d = self.parser, self.last
        age = time.time() - self.last_rx if self.last_rx else float("inf")
        link = "OK" if age < 1.0 else ("WEAK" if age < 3.0 else "LOST")
        lines = [
            f"LINK {link}   rate {self.rate_hz:4.1f} Hz   last {age:5.1f} s ago",
            f"frames {p.frames}  lost {p.lost} ({p.loss_pct:.2f}%)  crc err {p.crc_errors}",
        ]
        if d:
            lines += [
                f"STATE  {d.state_name}",
                f"ALT    {d.baro_alt_m:8.1f} m  ({d.baro_alt_m / 0.3048:7.0f} ft)   max {self.max_alt:.0f} m",
                f"VZ     {d.vz:8.1f} m/s   max {self.max_vz:.0f} m/s",
                f"ACC    {d.accel_g[0]:8.2f} g     max {self.max_g:.1f} g",
                f"P/T    {d.pressure_pa / 100:8.1f} hPa  {d.temp_c:5.1f} C",
                f"GPS    {d.lat:.6f}, {d.lon:.6f}  sats {d.sats}",
            ]
        return lines


def run_headless(src, tlm: Telemetry, rec: Recorder | None):
    next_print = 0.0
    while True:
        data = src.read()
        if rec:
            rec.raw(data)
        for d in tlm.ingest(data):
            if rec:
                rec.frame(d)
        while tlm.events:
            print("EVENT", tlm.events.pop(0))
        if time.time() >= next_print:
            next_print = time.time() + 1.0
            print(" | ".join(tlm.status_lines()))
            if rec:
                rec.flush()
        if isinstance(src, ReplaySource) and src.finished:
            break
        time.sleep(0.02)


def run_gui(src, tlm: Telemetry, rec: Recorder | None):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig = plt.figure(figsize=(14, 8))
    fig.canvas.manager.set_window_title("A3 Roket Yer Istasyonu")
    gs = fig.add_gridspec(3, 3)
    ax_alt = fig.add_subplot(gs[0, :2])
    ax_vz = fig.add_subplot(gs[1, 0])
    ax_acc = fig.add_subplot(gs[1, 1])
    ax_p = fig.add_subplot(gs[2, 0])
    ax_map = fig.add_subplot(gs[2, 1])
    ax_txt = fig.add_subplot(gs[:, 2])
    ax_txt.axis("off")

    l_baro, = ax_alt.plot([], [], label="barometrik (AGL)")
    l_gps, = ax_alt.plot([], [], label="GPS (MSL)", alpha=0.6)
    ax_alt.set(title="İrtifa", ylabel="m")
    ax_alt.legend(loc="upper right")
    l_vz, = ax_vz.plot([], [], color="tab:green")
    ax_vz.set(title="Dikey hız", ylabel="m/s")
    l_acc, = ax_acc.plot([], [], color="tab:red")
    ax_acc.set(title="Eksenel ivme", ylabel="g")
    l_p, = ax_p.plot([], [], color="tab:purple")
    ax_p.set(title="Basınç", ylabel="hPa", xlabel="T+ [s]")
    l_map, = ax_map.plot([], [], ".-", markersize=2)
    ax_map.set(title="Yer izi", xlabel="boylam", ylabel="enlem")
    txt = ax_txt.text(0.0, 1.0, "", va="top", family="monospace", fontsize=9)
    for ax in (ax_alt, ax_vz, ax_acc, ax_p, ax_map):
        ax.grid(True)
    event_log: list[str] = []

    def update(_frame):
        data = src.read()
        if rec:
            rec.raw(data)
        for d in tlm.ingest(data):
            if rec:
                rec.frame(d)
        event_log.extend(tlm.events)
        tlm.events.clear()
        h = tlm.hist
        t = list(h["t"])
        if t:
            gps_agl = [g - h["gps"][0] + h["baro"][0] for g in h["gps"]]  # align to pad
            for line, ys in ((l_baro, h["baro"]), (l_gps, gps_agl), (l_vz, h["vz"]),
                             (l_acc, h["ax"]), (l_p, h["p"])):
                line.set_data(t, list(ys))
            l_map.set_data(list(h["lon"]), list(h["lat"]))
            for ax in (ax_alt, ax_vz, ax_acc, ax_p, ax_map):
                ax.relim()
                ax.autoscale_view()
        txt.set_text("\n".join(tlm.status_lines() + ["", "OLAYLAR"] + event_log[-12:]))
        if rec:
            rec.flush()
        return ()

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # 10 Hz refresh
    fig.tight_layout()
    plt.show()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--serial")
    src.add_argument("--udp")
    src.add_argument("--replay")
    ap.add_argument("--baud", type=int, default=57600)
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--log-dir", default="logs")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    source = open_source(args)
    rec = None if (args.no_log or args.replay) else Recorder(args.log_dir)
    tlm = Telemetry()
    try:
        (run_headless if args.headless else run_gui)(source, tlm, rec)
    except KeyboardInterrupt:
        pass
    finally:
        source.close()
        if rec:
            rec.close()
            print(f"saved {rec.raw_path} and {rec.csv_path}")
    print(f"summary: frames={tlm.parser.frames} lost={tlm.parser.lost} "
          f"({tlm.parser.loss_pct:.2f}%) crc_errors={tlm.parser.crc_errors} max_alt={tlm.max_alt:.0f} m")


if __name__ == "__main__":
    main()
