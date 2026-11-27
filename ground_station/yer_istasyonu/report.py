#!/usr/bin/env python3
"""Post-flight report from a raw .bin recording.

    python -m yer_istasyonu.report logs/flight_x.bin --out reports/

Outputs flight_summary.md and flight_plots.png: apogee, max vertical speed,
max acceleration, descent rates under drogue/main, landing distance, link
statistics and state transition times.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

from yer_istasyonu.protocol import StreamParser


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def mean_vz(frames, state_name):
    v = [f.vz for f in frames if f.state_name == state_name]
    return sum(v) / len(v) if v else math.nan


def analyse(frames, parser):
    apogee = max(frames, key=lambda f: f.baro_alt_m)
    transitions = []
    for a, b in zip(frames, frames[1:]):
        if a.state != b.state:
            transitions.append((b.t, a.state_name, b.state_name, b.baro_alt_m))
    gps = [f for f in frames if f.fix]
    landing = haversine_m(gps[0].lat, gps[0].lon, gps[-1].lat, gps[-1].lon) if len(gps) > 1 else math.nan
    return {
        "frames": parser.frames, "lost": parser.lost, "loss_pct": parser.loss_pct,
        "crc_errors": parser.crc_errors,
        "duration_s": frames[-1].t - frames[0].t,
        "rate_hz": (len(frames) - 1) / (frames[-1].t - frames[0].t) if len(frames) > 1 else math.nan,
        "apogee_m": apogee.baro_alt_m, "apogee_ft": apogee.baro_alt_m / 0.3048, "apogee_t": apogee.t,
        "max_vz": max(f.vz for f in frames), "max_g": max(f.accel_g[0] for f in frames),
        "drogue_vz": mean_vz(frames, "DROGUE"), "main_vz": mean_vz(frames, "MAIN"),
        "landing_dist_m": landing, "transitions": transitions,
    }


def write_markdown(s, path):
    L = ["# Uçuş Özeti", "",
         "| Büyüklük | Değer |", "|---|---|",
         f"| Tepe noktası (apogee) | **{s['apogee_m']:.0f} m ({s['apogee_ft']:.0f} ft)**, T+{s['apogee_t']:.1f} s |",
         f"| Maks. dikey hız | {s['max_vz']:.0f} m/s |",
         f"| Maks. eksenel ivme | {s['max_g']:.1f} g |",
         f"| Drogue iniş hızı (ort.) | {s['drogue_vz']:.1f} m/s |",
         f"| Ana paraşüt iniş hızı (ort.) | {s['main_vz']:.1f} m/s |",
         f"| Rampaya göre iniş mesafesi | {s['landing_dist_m']:.0f} m |",
         "", "## Haberleşme", "", "| | |", "|---|---|",
         f"| Alınan çerçeve | {s['frames']} |",
         f"| Kayıp (seq) | {s['lost']} (%{s['loss_pct']:.2f}) |",
         f"| CRC hatası | {s['crc_errors']} |",
         f"| Ortalama alım hızı | {s['rate_hz']:.2f} Hz |",
         "", "## Durum Geçişleri", "", "| T+ [s] | Geçiş | İrtifa [m] |", "|---|---|---|"]
    L += [f"| {t:.1f} | {a} → {b} | {h:.0f} |" for t, a, b, h in s["transitions"]]
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")
    return "\n".join(L)


def plot(frames, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    t = [f.t for f in frames]
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    ax[0, 0].plot(t, [f.baro_alt_m for f in frames])
    ax[0, 0].set(title="İrtifa (barometrik)", ylabel="m")
    ax[0, 1].plot(t, [f.vz for f in frames], color="tab:green")
    ax[0, 1].set(title="Dikey hız", ylabel="m/s")
    ax[1, 0].plot(t, [f.accel_g[0] for f in frames], color="tab:red")
    ax[1, 0].set(title="Eksenel ivme", ylabel="g", xlabel="T+ [s]")
    gps = [f for f in frames if f.fix]
    ax[1, 1].plot([f.lon for f in gps], [f.lat for f in gps], ".", markersize=2)
    ax[1, 1].set(title="Yer izi", xlabel="boylam", ylabel="enlem")
    for a in ax.flat:
        a.grid(True)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--out", default="reports")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    parser = StreamParser()
    with open(args.recording, "rb") as fh:
        frames = parser.feed(fh.read())
    if not frames:
        raise SystemExit("no valid frames in recording")
    os.makedirs(args.out, exist_ok=True)
    summary = analyse(frames, parser)
    print(write_markdown(summary, os.path.join(args.out, "flight_summary.md")))
    p = plot(frames, os.path.join(args.out, "flight_plots.png"))
    if p:
        print(f"\nsaved {p}")


if __name__ == "__main__":
    main()
