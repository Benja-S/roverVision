"""rover/phone.py - M1b phone I/O: video frames + gyro heading + camera tilt from IP Webcam.

Publishes on the bus:
  "frame"  Frame(t, image)            BGR numpy array resized to settings["frame_width"], rate-limited to settings["fps"]
  "phone"  PhoneState(t, heading, tilt)   heading_deg: + = LEFT (counter-clockwise), 0 = where the car stood at calibration,
                                          wrapped to (-180, 180]; tilt_deg: downward pitch of the camera from gravity,
                                          averaged only while the car is still, otherwise None.
Nothing is published on "phone" while the gyro is calibrating (keep the car still ~3 s after start) or when the last
sensor read failed, so LINK (which refuses `turn` without a PhoneState newer than 2 s) fails safe.

Heading logic is ported from the old gyro.py: the phone stands upright on the car, so the car's yaw rate is the gyro
vector projected on the gravity "up" vector (not the phone's z axis). Integrate (rate - bias) * dt.

Run:  python -m rover.phone --ip 192.168.0.3            live heading + tilt (keep the car still for the first 3 s)
      python -m rover.phone --ip 192.168.0.3 --dump     list the phone's sensors and exit
      python -m rover.phone --fake                      synthetic phone, no network
      python -m rover.phone --fake --run tests/data/run_XXXX   replay a recorded run
Needs: opencv-python (video only), numpy.  Standard library for the sensors.
Assumption to verify on the real phone: Android axes (x right, y up the screen, z out of the screen); the camera looks
along -z, so tilt_deg = asin(up_z). If the phone is mounted differently, correct it with camera.json tilt_offset_deg."""
from __future__ import annotations

import argparse
import collections
import json
import logging
import math
import os
import sys
import threading
import time
import urllib.request
from pathlib import Path

from .contracts import Command, Frame, Imu, PhoneState, defaults

log = logging.getLogger("rover.phone")

STILL_S = 0.6            # no motion for this long = "still"
MOTION_VEC_RAD_S = 0.15  # any-axis gyro magnitude above this = the car is being moved / bumped
MOTION_YAW_RAD_S = 0.05  # yaw rate above this = turning
TILT_MIN_SAMPLES = 5


# ---------- helpers (pure) ----------
def find_key(data, needle):
    """Key of the sensor whose name matches `needle`: an exact match first, else the first that contains it."""
    if not isinstance(data, dict):
        return None
    for key in data:
        if key.lower() == needle:
            return key
    for key in data:
        if needle in key.lower() and "uncal" not in key.lower():
            return key
    return None


def parse(data, key):
    """([(timestamp_ms, [values...]), ...], unit) from a sensors.json entry; bad samples are skipped."""
    entry = data.get(key) if key else None
    if not isinstance(entry, dict):
        return [], ""
    unit = str(entry.get("unit", ""))
    samples = []
    for item in entry.get("data", []):
        try:
            samples.append((float(item[0]), [float(v) for v in item[1]]))
        except (TypeError, ValueError, IndexError, KeyError):
            continue
    return samples, unit


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _wrap180(deg):
    d = deg % 360.0
    return d - 360.0 if d > 180.0 else d


def resize_to_width(img, width):
    """Resize a BGR image to `width` pixels wide, keeping the aspect ratio."""
    import cv2
    h, w = img.shape[:2]
    width = int(width)
    if w == width:
        return img
    height = max(1, int(round(h * width / w)))
    return cv2.resize(img, (width, height), interpolation=cv2.INTER_AREA if width < w else cv2.INTER_LINEAR)


CAMERA_FILE = Path(__file__).resolve().parent.parent / "camera.json"


def load_camera(path=None):
    """camera.json as a dict, or None if the file is missing."""
    path = Path(path) if path else CAMERA_FILE
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else None


def upright(img, camera):
    """Rotate a decoded frame by camera.json's rotation_applied_deg (clockwise). A frame that already has the
    calibrated orientation is left alone, so setting IP Webcam to portrait cannot rotate it twice."""
    deg = int((camera or {}).get("rotation_applied_deg", 0)) % 360
    if not deg:
        return img
    import cv2
    if deg in (90, 270):
        h, w = img.shape[:2]
        if (w < h) == (camera.get("image_width", 0) < camera.get("image_height", 1)):
            return img
    codes = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}
    return cv2.rotate(img, codes[deg])


class HeadingTracker:
    """Gyro heading + gravity tilt. Feed it parsed samples; it never does I/O."""

    def __init__(self, calibrate_s=3.0, to_rad=1.0, still_s=STILL_S):
        self.calibrate_ms = calibrate_s * 1000.0
        self.to_rad = to_rad                  # 1.0 if the gyro is in rad/s
        self.still_ms = still_s * 1000.0
        self.up = None                        # unit "up" vector in the phone's axes (low-passed gravity)
        self.bias = 0.0                       # yaw rate at rest, rad/s
        self.heading = 0.0                    # radians, + = turned left
        self.rate = 0.0                       # last turning rate (bias removed), rad/s
        self.start_ts = None
        self.last_ts = None
        self.cal_rates = []
        self.calibrating = True
        self.last_motion_ts = -1e18
        self.tilt_samples = collections.deque(maxlen=30)

    def recalibrate(self):
        """Start over (car must be still): new bias, heading back to 0."""
        self.calibrating = True
        self.start_ts = None
        self.cal_rates = []
        self.heading = 0.0
        self.tilt_samples.clear()

    def feed_gravity(self, samples, collect_tilt=True):
        for _, v in samples:
            if len(v) < 3:
                continue
            norm = math.sqrt(_dot(v[:3], v[:3]))
            if norm < 1e-6:
                continue
            u = [c / norm for c in v[:3]]
            if self.up is None:
                self.up = u
            else:
                a = 0.05                      # slow low-pass: the car stays flat on the floor
                mixed = [(1 - a) * p + a * q for p, q in zip(self.up, u)]
                n = math.sqrt(_dot(mixed, mixed))
                self.up = [c / n for c in mixed]
            if collect_tilt and self.is_still():
                self.tilt_samples.append(math.degrees(math.asin(max(-1.0, min(1.0, self.up[2])))))

    def feed_gyro(self, samples):
        if self.up is None:
            return
        for ts, v in samples:
            if len(v) < 3:
                continue
            if self.last_ts is not None and ts <= self.last_ts:
                continue                      # already processed this sample
            w = [c * self.to_rad for c in v[:3]]
            rate = _dot(w, self.up)
            moving = math.sqrt(_dot(w, w)) > MOTION_VEC_RAD_S or abs(rate - self.bias) > MOTION_YAW_RAD_S
            if moving:
                self.last_motion_ts = ts
                self.tilt_samples.clear()
            self.rate = rate - self.bias
            if self.calibrating:
                if moving:                    # the car was moved: restart the rest period
                    self.cal_rates, self.start_ts = [], None
                else:
                    if self.start_ts is None:
                        self.start_ts = ts
                    self.cal_rates.append(rate)
                    if ts - self.start_ts >= self.calibrate_ms and self.cal_rates:
                        self.bias = sum(self.cal_rates) / len(self.cal_rates)
                        self.heading = 0.0
                        self.calibrating = False
            elif self.last_ts is not None:
                dt = min((ts - self.last_ts) / 1000.0, 0.5)
                self.heading += (rate - self.bias) * dt
            self.last_ts = ts

    def is_still(self):
        return self.last_ts is not None and self.last_ts - self.last_motion_ts >= self.still_ms

    @property
    def degrees(self):
        return _wrap180(math.degrees(self.heading))

    @property
    def tilt_deg(self):
        """Mean downward pitch of the camera while still, else None."""
        if not self.is_still() or len(self.tilt_samples) < TILT_MIN_SAMPLES:
            return None
        return sum(self.tilt_samples) / len(self.tilt_samples)


class Phone:
    """Reads IP Webcam. Use step_sensors()/video_step() directly (tests) or start_thread()."""

    def __init__(self, ip=None, port=8080, bus=None, clock=time.time, fetch=None, capture_factory=None,
                 hz=20.0, calibrate_s=3.0, camera=None):
        if bus is None:
            from .bus import bus as shared
            bus = shared
        self.bus, self.clock = bus, clock
        self.camera = camera                  # camera.json dict: frames are turned upright before publishing
        self.ip, self.port, self.hz = ip, port, hz
        self.fetch = fetch or self._http_fetch
        self.capture_factory = capture_factory or self._open_capture
        self.tracker = HeadingTracker(calibrate_s=calibrate_s)
        self._hold_until = 0.0                # a drive command hides tilt until it has settled
        self._last_frame_t = -1e18
        self._cap = None
        self._retry_at = 0.0
        self._sensor_ok = True
        self._stop = threading.Event()
        self._threads = []
        self.frames_published = 0
        bus.subscribe("command", self._on_command)
        bus.subscribe("torch", self._on_torch)

    # ----- settings / commands -----
    def _setting(self, key):
        s = self.bus.latest("settings")
        if isinstance(s, dict) and key in s:
            return s[key]
        return defaults()[key]

    def _on_command(self, cmd):
        if not isinstance(cmd, Command) or cmd.kind not in ("tank", "turn", "move"):
            return
        pulse_s = cmd.ms / 1000.0 if cmd.kind == "tank" else 1.0
        self._hold_until = max(self._hold_until, self.clock() + pulse_s + float(self._setting("settle_s")))
        self.tracker.tilt_samples.clear()

    def _on_torch(self, on):
        # own thread: the publisher (the GUI) must never wait for the phone
        threading.Thread(target=self.set_torch, args=(on,), daemon=True).start()

    def set_torch(self, on):
        url = f"http://{self.ip}:{self.port}/{'enabletorch' if on else 'disabletorch'}"
        try:
            with urllib.request.urlopen(url, timeout=1.5):
                return True
        except Exception as error:
            log.warning("flashlight request failed: %s", error)
            return False

    # ----- sensors -----
    def _http_fetch(self):
        if not self.ip:
            raise OSError("no phone ip")
        url = f"http://{self.ip}:{self.port}/sensors.json"
        with urllib.request.urlopen(url, timeout=1.5) as response:
            return json.load(response)

    def _publish_imu(self, data, now):
        def last(key):
            samples, unit = parse(data, key)
            if not samples or len(samples[-1][1]) < 3:
                return None, unit
            return samples[-1][1][:3], unit

        gyro, unit = last(find_key(data, "gyro"))
        if gyro and "deg" not in unit.lower():
            gyro = [math.degrees(v) for v in gyro]
        accel, _ = last(find_key(data, "lin_accel"))
        if accel is None:                     # no linear sensor: raw acceleration minus gravity
            raw, _ = last(find_key(data, "accel"))
            grav, _ = last(find_key(data, "grav"))
            if raw and grav:
                accel = [a - g for a, g in zip(raw, grav)]
        if accel or gyro:
            self.bus.publish("imu", Imu(t=now, accel=tuple(accel) if accel else None,
                                        gyro=tuple(gyro) if gyro else None))

    def feed(self, data, now=None):
        """Process one sensors.json dict. Returns True if a PhoneState was published."""
        now = self.clock() if now is None else now
        self._publish_imu(data, now)
        gk, vk = find_key(data, "gyro"), find_key(data, "grav")
        if not gk or not vk:
            return False
        gyro, unit = parse(data, gk)
        grav, _ = parse(data, vk)
        self.tracker.to_rad = math.pi / 180.0 if "deg" in unit.lower() else 1.0
        self.tracker.feed_gravity(grav, collect_tilt=now >= self._hold_until)
        self.tracker.feed_gyro(gyro)
        if self.tracker.calibrating or self.tracker.up is None:
            return False
        tilt = self.tracker.tilt_deg if now >= self._hold_until else None
        self.bus.publish("phone", PhoneState(t=now, heading_deg=self.tracker.degrees, tilt_deg=tilt))
        return True

    def step_sensors(self, now=None):
        """One poll. Publishes nothing (so PhoneState goes stale and `turn` is refused) if the phone can't be read."""
        try:
            data = self.fetch()
        except Exception as error:
            if self._sensor_ok:
                log.warning("phone sensors unreachable: %s", error)
            self._sensor_ok = False
            return False
        if not self._sensor_ok:
            log.info("phone sensors back")
        self._sensor_ok = True
        return self.feed(data, now)

    @property
    def calibrating(self):
        return self.tracker.calibrating

    def recalibrate(self):
        self.tracker.recalibrate()

    # ----- video -----
    def _open_capture(self):
        import cv2
        return cv2.VideoCapture(f"http://{self.ip}:{self.port}/video")

    def handle_image(self, img):
        """Rate-limit, resize and publish one decoded frame."""
        now = self.clock()
        if now - self._last_frame_t < 1.0 / max(0.5, float(self._setting("fps"))):
            return False
        self._last_frame_t = now
        self.bus.publish("frame", Frame(t=now, image=resize_to_width(upright(img, self.camera), self._setting("frame_width"))))
        self.frames_published += 1
        return True

    def _drop_capture(self):
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
        self._cap = None
        self._retry_at = self.clock() + 1.0

    def video_step(self):
        """One video iteration. Returns seconds the caller should wait before the next one (0 = call again now)."""
        now = self.clock()
        if self._cap is None:
            if now < self._retry_at:
                return min(0.2, self._retry_at - now)
            try:
                cap = self.capture_factory()
                opened = cap.isOpened()
            except Exception as error:
                log.warning("video open failed: %s", error)
                cap, opened = None, False
            if not opened:
                self._cap = cap
                self._drop_capture()
                return 0.2
            log.info("video stream open")
            self._cap = cap
        try:
            ok, img = self._cap.read()
        except Exception:
            ok, img = False, None
        if not ok or img is None:
            log.warning("video stream dropped, reconnecting")
            self._drop_capture()
            return 0.2
        self.handle_image(img)
        return 0.0

    # ----- threads -----
    def _sensor_loop(self):
        period = 1.0 / self.hz
        while not self._stop.is_set():
            t0 = time.time()
            self.step_sensors()
            self._stop.wait(max(0.0, period - (time.time() - t0)) if self._sensor_ok else 0.5)

    def _video_loop(self):
        while not self._stop.is_set():
            wait = self.video_step()
            if wait:
                self._stop.wait(wait)

    def start_thread(self, video=True):
        self._stop.clear()
        targets = [self._sensor_loop] + ([self._video_loop] if video else [])
        self._threads = [threading.Thread(target=t, daemon=True, name=t.__name__) for t in targets]
        for t in self._threads:
            t.start()

    def stop(self):
        self._stop.set()
        for t in self._threads:
            t.join(timeout=2.0)
        if self._cap is not None:
            self._drop_capture()


# ---------- command line ----------
def dump(data):
    print("Sensors found:")
    for key, entry in data.items():
        if isinstance(entry, dict):
            samples, unit = parse(data, key)
            last = samples[-1][1] if samples else None
            print(f"  {key:22s} unit={unit!r:10} samples={len(samples):3d}  last={last}")
        else:
            print(f"  {key:22s} (not a sensor entry)")


def main(argv=None):
    ap = argparse.ArgumentParser(description="IP Webcam phone I/O: prints heading and tilt (publishes on the bus).")
    ap.add_argument("--ip", default=os.environ.get("ROVER_PHONE_IP"), help="phone address shown in IP Webcam")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--dump", action="store_true", help="list the phone's sensors and exit")
    ap.add_argument("--fake", action="store_true", help="synthetic phone (no network)")
    ap.add_argument("--run", help="with --fake: replay this tests/data/run_* folder")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--snapshot", action="store_true", help="save one upright frame to preview.jpg and exit")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = Ctrl+C)")
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")

    from .bus import bus
    if args.fake:
        from .phone_fake import PhoneFake
        src = PhoneFake(bus=bus, run_dir=args.run)
        src.start_thread()
    else:
        if not args.ip:
            sys.exit("Give the phone address: --ip 192.168.0.3 (or set ROVER_PHONE_IP)")
        src = Phone(ip=args.ip, port=args.port, bus=bus, camera=load_camera())
        if args.dump:
            try:
                dump(src.fetch())
            except Exception as error:
                sys.exit(f"Could not read sensors.json from {args.ip}:{args.port} ({error})")
            return
        if args.snapshot:
            import cv2
            cap = src.capture_factory()
            ok, img = cap.read()
            cap.release()
            if not ok:
                sys.exit(f"Could not read video from {args.ip}:{args.port}")
            cv2.imwrite("preview.jpg", upright(img, src.camera))
            print("Saved preview.jpg: the floor must be at the BOTTOM. "
                  "If it is at the top, set rotation_applied_deg to 270 in camera.json.")
            return
        print("Keep the car STILL for ~3 s while the gyro is calibrated...")
        src.start_thread(video=not args.no_video)
    t_end = time.time() + args.seconds if args.seconds else None
    try:
        while t_end is None or time.time() < t_end:
            ps = bus.latest("phone")
            if ps is None:
                print("calibrating..." if not args.fake else "waiting...")
            else:
                tilt = "unknown" if ps.tilt_deg is None else f"{ps.tilt_deg:5.1f} deg"
                print(f"heading {ps.heading_deg:7.1f} deg   tilt {tilt}   frames {getattr(src, 'frames_published', '?')}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        src.stop()


if __name__ == "__main__":
    main()
