"""Tests for rover/phone.py and rover/phone_fake.py. No hardware, no sleeps, no network:
sensors come from a fake fetch() and the clock is injected."""
import math

import numpy as np

from rover.bus import Bus
from rover.contracts import Command, Frame, PhoneState
from rover.phone import HeadingTracker, Phone, find_key, parse
from rover.phone_fake import PhoneFake

UP = [0.0, 9.81, 0.0]          # phone upright: gravity "up" along the phone's y axis


def sensors(t0_ms, n, rate=0.0, up=UP, unit="rad/s", bias=0.0, extra=None, dt_ms=50):
    """sensors.json with n samples, 50 ms apart, constant yaw rate (about the 'up' axis, rad/s)."""
    unit_scale = 180.0 / math.pi if unit.startswith("deg") else 1.0
    g, w = [], []
    for i in range(n):
        ts = t0_ms + i * dt_ms
        g.append([ts, list(up)])
        v = [0.0, (rate + bias) * unit_scale, 0.0]
        if extra:
            v = [a + b for a, b in zip(v, extra)]
        w.append([ts, v])
    return {"gravity": {"unit": "m/s^2", "data": g}, "gyro": {"unit": unit, "data": w}}


def make_phone(**kw):
    clock = {"t": 1000.0}
    bus = Bus()
    p = Phone(bus=bus, clock=lambda: clock["t"], fetch=lambda: {}, calibrate_s=kw.pop("calibrate_s", 3.0), **kw)
    return p, bus, clock


def run(p, clock, t0_ms, seconds, **kw):
    """Feed `seconds` of sensor data in 1 s polls; returns the next phone timestamp (ms)."""
    t = t0_ms
    for _ in range(int(round(seconds))):
        p.feed(sensors(t, 20, **kw), clock["t"])
        t += 1000
        clock["t"] += 1.0
    return t


def calibrated(p, clock, **kw):
    t = run(p, clock, 0, 4, **kw)       # 4 s at rest
    return t


# ---------- parsing ----------
def test_find_key_prefers_exact_and_survives_junk():
    assert find_key({"gyro_uncalibrated": {}, "gyro": {}}, "gyro") == "gyro"
    assert find_key({"Gravity Sensor": {}}, "grav") == "Gravity Sensor"
    assert find_key({"accel": {}}, "gyro") is None
    samples, unit = parse({"gyro": {"unit": "rad/s", "data": [[1, [0, 0, 1]], "bad", [2, ["x"]], [3, [1, 2, 3]]]}}, "gyro")
    assert unit == "rad/s" and [s[0] for s in samples] == [1.0, 3.0]
    assert parse({}, "gyro") == ([], "") and parse({"gyro": 5}, "gyro") == ([], "")


# ---------- heading ----------
def test_nothing_published_until_calibrated():
    p, bus, clock = make_phone()
    run(p, clock, 0, 2)
    assert bus.latest("phone") is None and p.calibrating
    run(p, clock, 2000, 3)
    ps = bus.latest("phone")
    assert isinstance(ps, PhoneState) and not p.calibrating
    assert abs(ps.heading_deg) < 0.5 and ps.t == clock["t"] - 1.0   # run() ticks the clock after each poll


def test_left_turn_is_positive_and_bias_is_removed():
    p, bus, clock = make_phone()
    t = calibrated(p, clock, bias=0.02)                    # gyro reads 0.02 rad/s while still
    run(p, clock, t, 3, rate=0.5, bias=0.02)               # 3 s * 0.5 rad/s = 1.5 rad = 85.9 deg, LEFT
    assert abs(bus.latest("phone").heading_deg - 85.94) < 1.5
    # bias alone must not drift the heading
    p2, bus2, clock2 = make_phone()
    t = calibrated(p2, clock2, bias=0.02)
    run(p2, clock2, t, 20, bias=0.02)
    assert abs(bus2.latest("phone").heading_deg) < 1.0


def test_right_turn_is_negative():
    p, bus, clock = make_phone()
    t = calibrated(p, clock)
    run(p, clock, t, 2, rate=-0.5)
    assert abs(bus.latest("phone").heading_deg + 57.3) < 1.5


def test_degrees_per_second_unit():
    p, bus, clock = make_phone()
    t = calibrated(p, clock, unit="deg/s")
    run(p, clock, t, 1, rate=math.radians(60), unit="deg/s")
    assert abs(bus.latest("phone").heading_deg - 60.0) < 2.0


def test_heading_wraps_to_minus180_180():
    p, bus, clock = make_phone()
    t = calibrated(p, clock)
    run(p, clock, t, 4, rate=math.radians(50))             # 200 deg left == -160
    h = bus.latest("phone").heading_deg
    assert -180.0 < h <= 180.0 and abs(h + 160.0) < 3.0


def test_gyro_axis_is_projected_on_up_not_z():
    """Upright phone: car yaw is the phone's y axis; rotation about z (a roll) must not count."""
    p, bus, clock = make_phone()
    t = calibrated(p, clock)
    run(p, clock, t, 3, extra=[0.0, 0.0, 1.0])             # 1 rad/s about z only
    assert abs(bus.latest("phone").heading_deg) < 1.0


def test_motion_during_calibration_restarts_it():
    p, bus, clock = make_phone()
    run(p, clock, 0, 2)
    run(p, clock, 2000, 2, rate=1.0)                       # somebody carried the car
    assert p.calibrating and bus.latest("phone") is None
    run(p, clock, 4000, 4)                                 # still again for 4 s
    assert not p.calibrating and abs(bus.latest("phone").heading_deg) < 1.0


def test_duplicate_samples_are_not_integrated_twice():
    p, bus, clock = make_phone()
    t = calibrated(p, clock)
    data = sensors(t, 20, rate=0.5)
    for _ in range(5):                                     # same buffer polled 5 times
        p.feed(data, clock["t"])
        clock["t"] += 0.05
    assert abs(bus.latest("phone").heading_deg - math.degrees(0.5 * 0.95)) < 2.0


# ---------- tilt ----------
def test_tilt_from_gravity_only_while_still():
    th = math.radians(15.0)
    up = [0.0, 9.81 * math.cos(th), 9.81 * math.sin(th)]
    p, bus, clock = make_phone()
    t = run(p, clock, 0, 6, up=up)
    assert abs(bus.latest("phone").tilt_deg - 15.0) < 0.5
    run(p, clock, t, 1, up=up, rate=1.0)                   # turning: tilt unknown
    assert bus.latest("phone").tilt_deg is None
    run(p, clock, t + 1000, 3, up=up)
    assert abs(bus.latest("phone").tilt_deg - 15.0) < 0.5


def test_drive_command_hides_tilt_until_it_settles():
    p, bus, clock = make_phone()
    run(p, clock, 0, 6)
    assert bus.latest("phone").tilt_deg is not None
    bus.publish("command", Command(kind="tank", left_pct=60, right_pct=60, ms=1000))
    p.feed(sensors(6000, 20), clock["t"])
    assert bus.latest("phone").tilt_deg is None            # car is (or just was) moving
    clock["t"] += 3.0                                      # > 1 s pulse + settle_s
    run(p, clock, 7000, 3)
    assert bus.latest("phone").tilt_deg is not None


# ---------- outages ----------
def test_missing_sensors_never_publish_or_crash():
    p, bus, clock = make_phone()
    assert p.feed({}, clock["t"]) is False
    assert p.feed({"accel": {"unit": "m/s^2", "data": []}}, clock["t"]) is False
    assert bus.latest("phone") is None


def test_step_sensors_failure_publishes_nothing():
    p, bus, clock = make_phone()
    run(p, clock, 0, 5)
    n_before = bus.latest("phone").t

    def boom():
        raise OSError("phone gone")
    p.fetch = boom
    clock["t"] += 1.0
    assert p.step_sensors() is False
    assert bus.latest("phone").t == n_before               # stale -> LINK refuses turn


# ---------- frames ----------
class FakeCap:
    def __init__(self, frames, ok=True):
        self.frames, self.ok, self.released = list(frames), ok, False

    def isOpened(self):
        return self.ok

    def read(self):
        if self.frames:
            return True, self.frames.pop(0)
        return False, None

    def release(self):
        self.released = True


def test_frames_are_resized_and_rate_limited():
    bus = Bus()
    clock = {"t": 0.0}
    got = []
    bus.subscribe("frame", got.append)
    bus.publish("settings", {"frame_width": 320, "fps": 5.0})
    p = Phone(bus=bus, clock=lambda: clock["t"], fetch=lambda: {})
    img = np.zeros((720, 1280, 3), np.uint8)
    for i in range(10):                                    # 10 frames in 0.5 s = 20 fps offered
        clock["t"] = i * 0.05
        p.handle_image(img)
    assert 2 <= len(got) <= 3                              # ~5 fps
    f = got[0]
    assert isinstance(f, Frame) and f.image.shape == (180, 320, 3)


def test_video_reconnects_after_failures():
    bus = Bus()
    got = []
    bus.subscribe("frame", got.append)
    clock = {"t": 0.0}
    caps = [FakeCap([], ok=False), FakeCap([np.zeros((90, 160, 3), np.uint8)] * 2), FakeCap([np.ones((90, 160, 3), np.uint8)])]
    made = []

    def factory():
        c = caps.pop(0)
        made.append(c)
        return c
    p = Phone(bus=bus, clock=lambda: clock["t"], fetch=lambda: {}, capture_factory=factory)
    for _ in range(12):                                    # one video_step per tick
        clock["t"] += 0.5
        p.video_step()
    assert len(made) == 3 and len(got) >= 2
    assert made[0].released and made[1].released           # broken captures are released


# ---------- fake ----------
def test_fake_synthetic_publishes_frames_and_fresh_phone_state():
    bus = Bus()
    frames, states = [], []
    bus.subscribe("frame", frames.append)
    bus.subscribe("phone", states.append)
    f = PhoneFake(bus=bus)
    for i in range(1, 31):
        f.step(i * 0.1)
    assert len(frames) >= 10 and len(states) >= 5
    assert frames[0].image.ndim == 3 and states[-1].t == 3.0 and states[-1].tilt_deg is not None


def test_fake_replays_a_run_folder(tmp_path):
    import cv2
    run_dir = tmp_path / "run_20260101_000000"
    (run_dir / "frames").mkdir(parents=True)
    rows = ["frame,t_s,heading_deg"]
    for i in range(1, 6):
        cv2.imwrite(str(run_dir / "frames" / f"{i:06d}.jpg"), np.full((60, 80, 3), 40 * i, np.uint8))
        rows.append(f"{i},{(i - 1) * 0.5:.2f},{(i - 1) * 10.0:.1f}")
    (run_dir / "log.csv").write_text("\n".join(rows) + "\n")
    bus = Bus()
    frames, states = [], []
    bus.subscribe("frame", frames.append)
    bus.subscribe("phone", states.append)
    f = PhoneFake(bus=bus, run_dir=str(run_dir), loop=False)
    for i in range(0, 30):
        f.step(i * 0.1)
    assert len(frames) == 5
    assert abs(states[-1].heading_deg - 40.0) < 0.01       # last logged heading


# ---------- end to end: Phone -> bus -> Link (closed-loop turn) -> FakeBoard ----------
def test_link_turn_works_with_phone_heading():
    from rover.contracts import defaults
    from rover.link import Link
    from rover.link_fake import FakeBoard

    clock = {"t": 1000.0}

    def ck():
        return clock["t"]
    bus = Bus()
    board = FakeBoard(ck)
    link = Link(board, bus=bus, clock=ck)
    link.start()
    phone = Phone(bus=bus, clock=ck, fetch=lambda: {})
    prev = {"h": board.heading}

    def tick(dt=0.05):
        clock["t"] += dt
        board.step(clock["t"])
        rate = math.radians(board.heading - prev["h"]) / dt      # what the phone's gyro would report
        prev["h"] = board.heading
        ts = clock["t"] * 1000.0
        phone.feed({"gravity": {"unit": "m/s^2", "data": [[ts, UP]]},
                    "gyro": {"unit": "rad/s", "data": [[ts, [0.0, rate, 0.0]]]}}, clock["t"])
        link.step(clock["t"])

    for _ in range(100):                                         # 5 s at rest: gyro calibrates, heading 0
        tick()
    assert bus.latest("phone") is not None
    bus.publish("command", Command(kind="turn", deg=45))
    assert link.turn_state is not None                           # accepted: the phone heading is fresh
    for _ in range(400):                                         # 20 s
        tick()
    assert link.turn_state is None
    assert abs(bus.latest("phone").heading_deg - 45.0) <= defaults()["hold_deg"] + 3.0
    assert abs(math.degrees(phone.tracker.heading) - board.heading) < 3.0   # gyro integration tracks the "truth"


def test_imu_is_published_with_gravity_removed_and_gyro_in_degrees():
    from rover.bus import Bus
    from rover.phone import Phone
    bus = Bus()
    Phone(bus=bus).feed({"gyro": {"unit": "rad/s", "data": [[1, [0, 0, 3.14159265]]]},
                         "accel": {"data": [[1, [1.0, 0, 9.8]]]},
                         "gravity": {"data": [[1, [0, 0, 9.8]]]}}, now=5.0)
    m = bus.latest("imu")
    assert m.accel == (1.0, 0.0, 0.0) and round(m.gyro[2]) == 180
