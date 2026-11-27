"""Flight logging: raw byte stream (for exact replay) + decoded CSV."""
from __future__ import annotations

import csv
import os
import time

from yer_istasyonu.protocol import FlightData

CSV_FIELDS = ["rx_time", "seq", "t_s", "state_name", "lat", "lon", "gps_alt_m", "baro_alt_m",
              "vz_ms", "pressure_pa", "temp_cdeg", "ax_mg", "ay_mg", "az_mg", "sats", "fix", "flags"]


class Recorder:
    def __init__(self, log_dir: str):
        os.makedirs(log_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.raw_path = os.path.join(log_dir, f"flight_{stamp}.bin")
        self.csv_path = os.path.join(log_dir, f"flight_{stamp}.csv")
        self._raw = open(self.raw_path, "wb")
        self._csv_fh = open(self.csv_path, "w", newline="")
        self._csv = csv.DictWriter(self._csv_fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
        self._csv.writeheader()

    def raw(self, data: bytes) -> None:
        if data:
            self._raw.write(data)

    def frame(self, d: FlightData) -> None:
        row = d.as_row()
        row["rx_time"] = f"{time.time():.3f}"
        self._csv.writerow(row)

    def flush(self) -> None:
        self._raw.flush()
        self._csv_fh.flush()

    def close(self) -> None:
        self._raw.close()
        self._csv_fh.close()
