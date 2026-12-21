"""rover/recorder.py - M6a recorder: a bus subscriber that writes run folders in the SAME format as the old record.py,
so old and new runs are interchangeable (the tuner, vision demo and PhoneFake replay read them).

  run_YYYYMMDD_HHMMSS/
    frames/NNNNNN.jpg   NNNNNN = number of the frame among all frames seen since start (so saving fewer frames leaves gaps)
    log.csv             frame, t_s, heading_deg[, tilt_deg]    one row per saved frame; heading from the "phone" topic
    events.csv          t_s, event, detail                     what the car/GUI did: rec_start, tank/turn/servo/stop, mode, setting, rec_stop
    meta.json           frames_saved, frames_seen, seconds, capture_fps, width, height, gyro, routine, routine_error, options, write_errors
    ranges.csv          t_s, tof_cm, sonar_cm, servo_deg       (new, optional; old tools ignore it)
Additions over the old format: the tilt_deg column in log.csv, ranges.csv, and write_errors in meta.json. The old columns
are unchanged and in the same order. Files are flushed after every row, so a crash or cutoff loses nothing already written.

Use:   rec = Recorder(); path = rec.start(); ...; meta = rec.stop()      (subscribes to the bus only while recording)
Run:   python -m rover.recorder --demo [--seconds 3]        synthetic phone, writes tests/data/run_*
       python -m rover.recorder --ip 192.168.0.3 --seconds 60   record from the real phone (you drive the car yourself;
                                                                 stop other programs that use the phone first)
No hardware is moved by this module."""
from __future__ import annotations

import argparse
import csv
import json
import os
import threading
import time

from .contracts import Command, Frame, PhoneState, Ranges, defaults

OPTION_KEYS = ("pulse_ms", "stop_cm", "guard", "left_pct", "right_pct", "hold_deg", "settle_s", "speed", "fps")


def run_name(t=None):
    return time.strftime("run_%Y%m%d_%H%M%S", time.localtime(time.time() if t is None else t))


class Recorder:
    def __init__(self, bus=None, out_root="tests/data", clock=time.time, fps=None, quality=80, max_seconds=None,
                 log_tilt=True):
        """fps: save at most this many frames per second (None = save every frame that arrives; rover.phone already limits
        to settings fps). max_seconds: stop by itself after this long. log_tilt: add the tilt_deg column."""
        if bus is None:
            from .bus import bus as shared
            bus = shared
        self.bus, self.out_root, self.clock = bus, out_root, clock
        self.fps, self.quality, self.max_seconds, self.log_tilt = fps, int(quality), max_seconds, log_tilt
        self.path = None
        self._lock = threading.RLock()
        self._unsubs = []
        self._files = {}
        self._reset()

    def _reset(self):
        self.recording = False
        self._t0 = None
        self._seen = self._saved = self._errors = 0
        self._last_saved = -1e18
        self._size = None
        self._phone = None
        self._settings = {}
        self._options = {}

    # ----- control -----
    def start(self, name=None):
        """Create the run folder and start recording. Returns its path."""
        with self._lock:
            if self.recording:
                raise RuntimeError(f"already recording into {self.path}")
            self._reset()
            self.path = base = os.path.join(self.out_root, name or run_name(self.clock()))
            n = 1
            while not name and os.path.exists(self.path):       # two recordings within one second
                n += 1
                self.path = f"{base}_{n}"
            os.makedirs(os.path.join(self.path, "frames"), exist_ok=True)
            self._t0 = self.clock()
            self._phone = self.bus.latest("phone")
            settings = self.bus.latest("settings")
            self._settings = {**defaults(), **(settings if isinstance(settings, dict) else {})}
            self._options = {k: self._settings[k] for k in OPTION_KEYS if k in self._settings}
            self._options.update(width=self._settings.get("frame_width"), quality=self.quality)
            self._open("log", "log.csv", ["frame", "t_s", "heading_deg"] + (["tilt_deg"] if self.log_tilt else []))
            self._open("events", "events.csv", ["t_s", "event", "detail"])
            self._open("ranges", "ranges.csv", ["t_s", "tof_cm", "sonar_cm", "servo_deg"])
            self._open("vision", "vision.csv", ["t_s", "angles_deg", "dist_cm", "conf"])    # space-separated lists
            self.recording = True
            self._event("rec_start", "")
            if self.bus.latest("mode"):                 # started mid-drive: say which mode we are in
                self._event("mode", str(self.bus.latest("mode")))
            for topic, cb in (("frame", self._on_frame), ("phone", self._on_phone), ("command", self._on_command),
                              ("mode", self._on_mode), ("settings", self._on_settings), ("ranges", self._on_ranges),
                              ("vision", self._on_vision)):
                self._unsubs.append(self.bus.subscribe(topic, cb))
            return self.path

    def stop(self, reason=""):
        """Stop, close the files, write meta.json and return it (None if not recording)."""
        with self._lock:
            if not self.recording:
                return None
            for unsub in self._unsubs:
                unsub()
            self._unsubs = []
            self._event("rec_stop", reason)
            self.recording = False
            elapsed = max(self.clock() - self._t0, 1e-6)
            meta = {"frames_saved": self._saved, "frames_seen": self._seen, "seconds": round(elapsed, 1),
                    "capture_fps": round(self._seen / elapsed, 1),
                    "width": self._size[0] if self._size else None, "height": self._size[1] if self._size else None,
                    "gyro": self._phone is not None, "routine": False, "routine_error": None,
                    "options": self._options, "write_errors": self._errors}
            with open(os.path.join(self.path, "meta.json"), "w") as fh:
                json.dump(meta, fh, indent=2)
            for fh, _ in self._files.values():
                fh.close()
            self._files = {}
            return meta

    # ----- files -----
    def _open(self, key, name, header):
        fh = open(os.path.join(self.path, name), "w", newline="")
        w = csv.writer(fh)
        w.writerow(header)
        fh.flush()
        self._files[key] = (fh, w)

    def _row(self, key, values):
        fh, w = self._files[key]
        w.writerow(values)
        fh.flush()

    def _t(self, now=None):
        return (self.clock() if now is None else now) - self._t0

    def _event(self, kind, detail):
        self._row("events", [f"{self._t():.3f}", kind, detail])

    # ----- bus callbacks (publisher's thread: keep them cheap, never raise) -----
    def _on_phone(self, ps):
        if isinstance(ps, PhoneState):
            self._phone = ps

    def _on_frame(self, f):
        with self._lock:
            if not self.recording or not isinstance(f, Frame):
                return
            self._seen += 1
            t = max(0.0, self._t(f.t))          # a frame stamped just before start() must not give -0.000
            if self.fps and t - self._last_saved < 1.0 / self.fps - 0.005:
                return
            try:
                import cv2
                ok = cv2.imwrite(os.path.join(self.path, "frames", f"{self._seen:06d}.jpg"), f.image,
                                 [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                if not ok:
                    raise OSError("imwrite failed")
                h, w = f.image.shape[:2]
            except Exception:
                self._errors += 1
                return
            self._last_saved = t
            self._saved += 1
            self._size = self._size or (w, h)
            ps = self._phone
            row = [self._seen, f"{t:.3f}", f"{ps.heading_deg:.2f}" if ps else "0.00"]
            if self.log_tilt:
                row.append(f"{ps.tilt_deg:.2f}" if ps and ps.tilt_deg is not None else "")
            self._row("log", row)
            if self.max_seconds and t >= self.max_seconds:
                self.stop("time limit")

    def _on_command(self, c):
        with self._lock:
            if not self.recording or not isinstance(c, Command):
                return
            if c.kind == "tank":
                detail = f"l={c.left_pct} r={c.right_pct} ms={c.ms}"
            elif c.kind in ("turn", "servo"):
                detail = f"deg={c.deg}"
            else:
                detail = ""
            self._event(c.kind, detail)

    def _on_mode(self, mode):
        with self._lock:
            if self.recording:
                self._event("mode", str(mode))

    def _on_settings(self, settings):
        with self._lock:
            if not self.recording or not isinstance(settings, dict):
                return
            for k, v in settings.items():
                if k in self._settings and self._settings[k] != v:
                    self._event("setting", f"{k} {self._settings[k]}->{v}")
            self._settings.update(settings)

    def _on_vision(self, v):
        with self._lock:
            if not self.recording:
                return
            lists = (v.ray_angles_deg, v.ray_dist_cm, v.ray_conf)
            self._row("vision", [f"{self._t(v.t):.3f}"]
                      + [" ".join("-" if x is None else f"{x:.2f}" for x in values) for values in lists])

    def _on_ranges(self, r):
        with self._lock:
            if not self.recording or not isinstance(r, Ranges):
                return
            self._row("ranges", [f"{self._t(r.t):.3f}", "" if r.tof_cm is None else r.tof_cm,
                                 "" if r.sonar_cm is None else r.sonar_cm, r.servo_deg])


def wait_for_heading(bus, timeout=30.0):
    """Block until the phone has published a heading (it does so only after calibration)."""
    end = time.time() + timeout
    while bus.latest("phone") is None:
        if time.time() >= end:
            return False
        time.sleep(0.05)
    return True


# ---------- command line ----------
def main(argv=None):
    ap = argparse.ArgumentParser(description="Record frames + heading + events into a run_* folder (no driving).")
    ap.add_argument("--ip", help="the PHONE's address (IP Webcam)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--demo", action="store_true", help="synthetic phone, no network")
    ap.add_argument("--seconds", type=float, default=10.0, help="stop after this many seconds (default 10)")
    ap.add_argument("--out", default="tests/data", help="folder that gets the run_* folder (default tests/data)")
    ap.add_argument("--fps", type=float, default=None, help="save at most this many frames per second")
    args = ap.parse_args(argv)
    if not args.demo and not args.ip:
        ap.error("give --ip <phone address> or --demo")

    from .bus import bus
    if args.demo:
        from .phone_fake import PhoneFake
        src = PhoneFake(bus=bus)
        src.start_thread()
    else:
        from .phone import Phone, load_camera
        src = Phone(ip=args.ip, port=args.port, bus=bus, camera=load_camera())
        print("Keep the car STILL for ~3 s while the gyro is calibrated...")
        src.start_thread()
    rec = Recorder(bus=bus, out_root=args.out, fps=args.fps, max_seconds=args.seconds)
    if not wait_for_heading(bus):
        src.stop()
        ap.exit(1, "No heading from the phone after 30 s. Nothing recorded; check the address and keep the car still.\n")
    path = rec.start()
    print(f"Recording into {path}/ for {args.seconds:.0f} s (Ctrl+C to stop early)")
    try:
        while rec.recording:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        meta = rec.stop("key")
        src.stop()
    if meta:
        print(f"{meta['frames_saved']} frames saved ({meta['frames_seen']} seen) in {meta['seconds']} s. Saved in {path}/")


if __name__ == "__main__":
    main()
