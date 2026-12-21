"""rover/phone_fake.py - stand-in for rover.phone.Phone, no network and no phone.

PhoneFake(run_dir=None)  synthetic: a moving gradient picture at `fps`, heading 0, tilt 10 deg.
PhoneFake(run_dir="tests/data/run_XXXX")  replays frames/*.jpg with log.csv (frame, t_s, heading_deg) at real speed.
It publishes "frame" and "phone" on the bus exactly like rover.phone.Phone. Tilt is the log's tilt_deg column if there
is one, else 10 deg. Drive it with step(now) (tests, injected time) or start_thread() (real time).
Usage:  python -m rover.phone --fake [--run tests/data/run_XXXX]"""
from __future__ import annotations

import csv
import glob
import os
import threading
import time

import numpy as np

from .contracts import Frame, PhoneState, defaults
from .phone import resize_to_width


class PhoneFake:
    def __init__(self, bus=None, run_dir=None, loop=True, fps=10.0, tilt_deg=10.0):
        if bus is None:
            from .bus import bus as shared
            bus = shared
        self.bus, self.loop, self.fps, self.tilt = bus, loop, fps, tilt_deg
        self.frames_published = 0
        self._t0 = None
        self._next_frame = 0
        self._stop = threading.Event()
        self._thread = None
        self.files, self.rows = [], []
        if run_dir:
            self.files = sorted(glob.glob(os.path.join(run_dir, "frames", "*.jpg")))
            if not self.files:
                raise FileNotFoundError(f"no frames in {run_dir}/frames")
            with open(os.path.join(run_dir, "log.csv"), newline="") as fh:
                for row in csv.DictReader(fh):
                    self.rows.append((float(row["t_s"]), float(row["heading_deg"]),
                                      float(row["tilt_deg"]) if row.get("tilt_deg") not in (None, "") else tilt_deg))
            if not self.rows:
                raise ValueError(f"{run_dir}/log.csv is empty")

    # ----- data -----
    @property
    def duration(self):
        return self.rows[-1][0] if self.rows else None

    def _width(self):
        s = self.bus.latest("settings")
        return (s or {}).get("frame_width", defaults()["frame_width"]) if isinstance(s, dict) else defaults()["frame_width"]

    def _synthetic(self, n):
        h, w = 240, 320
        x = (np.arange(w, dtype=np.uint16)[None, :] + 4 * n) % 256
        y = np.arange(h, dtype=np.uint16)[:, None] * 255 // h
        img = np.empty((h, w, 3), np.uint8)
        img[..., 0] = x
        img[..., 1] = y
        img[..., 2] = 80
        return img

    def _image(self, n):
        if not self.files:
            return self._synthetic(n)
        import cv2
        img = cv2.imread(self.files[n % len(self.files)])
        return img if img is not None else self._synthetic(n)

    def _state_at(self, elapsed):
        """(heading, tilt) of the last log row at or before `elapsed` (synthetic: 0, tilt)."""
        if not self.rows:
            return 0.0, self.tilt
        best = self.rows[0]
        for row in self.rows:
            if row[0] <= elapsed:
                best = row
            else:
                break
        return best[1], best[2]

    # ----- stepping -----
    def step(self, now=None):
        """Publish whatever is due at time `now` (seconds, any epoch). Call at ~20 Hz."""
        now = time.time() if now is None else now
        if self._t0 is None:
            self._t0 = now
        elapsed = now - self._t0
        if self.rows and self.loop and self.duration and elapsed > self.duration + 1.0 / self.fps:
            self._t0, self._next_frame, elapsed = now, 0, 0.0
        while True:
            if self.rows:
                if self._next_frame >= len(self.files) or self._next_frame >= len(self.rows) \
                        or self.rows[self._next_frame][0] > elapsed:
                    break
            elif self._next_frame / self.fps > elapsed:
                break
            img = resize_to_width(self._image(self._next_frame), self._width())
            self.bus.publish("frame", Frame(t=now, image=img))
            self.frames_published += 1
            self._next_frame += 1
        heading, tilt = self._state_at(elapsed)
        self.bus.publish("phone", PhoneState(t=now, heading_deg=heading, tilt_deg=tilt))

    def start_thread(self):
        self._stop.clear()

        def loop():
            while not self._stop.is_set():
                self.step()
                self._stop.wait(0.05)
        self._thread = threading.Thread(target=loop, daemon=True, name="phone_fake")
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
