"""Session log: every line in both directions with a host timestamp (HL-5)."""
import csv
import threading
import time
from datetime import datetime
from pathlib import Path


class SessionLog:
    """CSV with columns t_host_s (seconds since the log opened), wall (ISO time), dir (TX/RX/NOTE), line."""

    def __init__(self, folder, name="session"):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / f"{datetime.now():%Y-%m-%d_%H%M%S}_{name}.csv"
        self._f = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(["t_host_s", "wall", "dir", "line"])
        self._t0 = time.perf_counter()     # high resolution on Windows too (monotonic steps ~15.6 ms)
        self._lock = threading.Lock()

    def write(self, direction, line):
        with self._lock:
            if self._f.closed:
                return
            self._w.writerow([f"{time.perf_counter() - self._t0:.4f}", datetime.now().isoformat(timespec="milliseconds"),
                              direction, line])
            self._f.flush()

    def close(self):
        with self._lock:
            self._f.close()

    @staticmethod
    def read(path):
        with open(path, newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))
