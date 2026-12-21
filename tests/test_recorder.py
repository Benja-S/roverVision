"""Tests for rover/recorder.py. No hardware, no network, injected clock."""
import csv
import json
import os

import numpy as np

from rover.bus import Bus
from rover.contracts import Command, Frame, PhoneState, Ranges
from rover.phone_fake import PhoneFake
from rover.recorder import Recorder, run_name


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def rig(tmp_path, **kw):
    clock, bus = Clock(), Bus()
    rec = Recorder(bus=bus, out_root=str(tmp_path), clock=clock, **kw)
    return clock, bus, rec


def frame(clock, bus, shade=100, w=160, h=120):
    bus.publish("frame", Frame(t=clock.t, image=np.full((h, w, 3), shade, np.uint8)))


def rows(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def test_run_name_pattern():
    assert run_name(0).startswith("run_1970") and len(run_name(1_800_000_000.0)) == len("run_20260101_000000")


def test_start_creates_run_layout(tmp_path):
    clock, bus, rec = rig(tmp_path)
    out = rec.start()
    assert rec.recording and os.path.basename(out).startswith("run_")
    assert os.path.isdir(os.path.join(out, "frames"))
    with open(os.path.join(out, "log.csv")) as fh:
        assert fh.readline().strip().startswith("frame,t_s,heading_deg")
    with open(os.path.join(out, "events.csv")) as fh:
        assert fh.readline().strip() == "t_s,event,detail"
    rec.stop()


def test_frames_logged_with_heading_and_original_numbers(tmp_path):
    clock, bus, rec = rig(tmp_path)
    out = rec.start()
    frame(clock, bus)                                   # no phone yet: heading 0.0
    clock.t += 0.5
    bus.publish("phone", PhoneState(t=clock.t, heading_deg=12.346, tilt_deg=9.5))
    frame(clock, bus)
    clock.t += 0.5
    bus.publish("phone", PhoneState(t=clock.t, heading_deg=-30.0, tilt_deg=None))
    frame(clock, bus)
    meta = rec.stop()
    r = rows(os.path.join(out, "log.csv"))
    assert [x["frame"] for x in r] == ["1", "2", "3"]
    assert [x["t_s"] for x in r] == ["0.000", "0.500", "1.000"]
    assert [float(x["heading_deg"]) for x in r] == [0.0, 12.35, -30.0]
    assert [x["tilt_deg"] for x in r] == ["", "9.50", ""]
    assert sorted(os.listdir(os.path.join(out, "frames"))) == ["000001.jpg", "000002.jpg", "000003.jpg"]
    assert meta["frames_saved"] == 3 and meta["gyro"] is True


def test_fps_limit_keeps_original_frame_numbers(tmp_path):
    clock, bus, rec = rig(tmp_path, fps=2.0)
    out = rec.start()
    for _ in range(20):                                 # offered at 10 fps for 2 s
        frame(clock, bus)
        clock.t += 0.1
    meta = rec.stop()
    names = sorted(os.listdir(os.path.join(out, "frames")))
    assert 3 <= len(names) <= 5 and meta["frames_seen"] == 20 and meta["frames_saved"] == len(names)
    assert names[0] == "000001.jpg" and names[1] != "000002.jpg"      # numbers are the seen-counter, with gaps
    assert [f"{int(x['frame']):06d}.jpg" for x in rows(os.path.join(out, "log.csv"))] == names


def test_events_from_commands_mode_and_settings(tmp_path):
    clock, bus, rec = rig(tmp_path)
    out = rec.start()
    clock.t += 1.0
    bus.publish("command", Command(kind="tank", left_pct=60, right_pct=-60, ms=300))
    clock.t += 0.5
    bus.publish("command", Command(kind="turn", deg=45.0))
    bus.publish("command", Command(kind="stop"))
    bus.publish("mode", "estop")
    bus.publish("settings", {"left_pct": 100, "guard": 18})
    bus.publish("settings", {"left_pct": 90, "guard": 18})
    rec.stop()
    ev = rows(os.path.join(out, "events.csv"))
    kinds = [e["event"] for e in ev]
    assert kinds[0] == "rec_start" and kinds[-1] == "rec_stop"
    assert ("tank", "l=60 r=-60 ms=300") in [(e["event"], e["detail"]) for e in ev]
    assert ("turn", "deg=45.0") in [(e["event"], e["detail"]) for e in ev]
    assert ("mode", "estop") in [(e["event"], e["detail"]) for e in ev]
    assert ("setting", "left_pct 100->90") in [(e["event"], e["detail"]) for e in ev]
    tank = [e for e in ev if e["event"] == "tank"][0]
    assert tank["t_s"] == "1.000"


def test_ranges_csv_is_written(tmp_path):
    clock, bus, rec = rig(tmp_path)
    out = rec.start()
    bus.publish("ranges", Ranges(t=clock.t, tof_cm=33.0, sonar_cm=None, servo_deg=-15.0, battery_v=8.9))
    rec.stop()
    r = rows(os.path.join(out, "ranges.csv"))
    assert r[0]["tof_cm"] == "33.0" and r[0]["sonar_cm"] == "" and r[0]["servo_deg"] == "-15.0"


def test_stop_writes_meta_and_unsubscribes(tmp_path):
    clock, bus, rec = rig(tmp_path, quality=70)
    bus.publish("settings", {"guard": 20, "left_pct": 95})
    out = rec.start()
    frame(clock, bus, w=200, h=100)
    clock.t += 2.0
    frame(clock, bus, w=200, h=100)
    meta = rec.stop()
    assert not rec.recording
    frame(clock, bus)                                   # after stop: ignored
    assert len(os.listdir(os.path.join(out, "frames"))) == 2
    on_disk = json.load(open(os.path.join(out, "meta.json")))
    assert on_disk == meta
    for key in ("frames_saved", "frames_seen", "seconds", "capture_fps", "width", "height", "gyro", "routine", "routine_error", "options"):
        assert key in meta
    assert meta["width"] == 200 and meta["height"] == 100 and meta["seconds"] == 2.0
    assert meta["routine"] is False and meta["routine_error"] is None
    assert meta["options"]["guard"] == 20 and meta["options"]["quality"] == 70 and meta["options"]["left_pct"] == 95
    assert rec.stop() is None                           # second stop is harmless


def test_double_start_is_refused(tmp_path):
    clock, bus, rec = rig(tmp_path)
    out = rec.start()
    try:
        rec.start()
    except RuntimeError:
        pass
    else:
        raise AssertionError("second start should raise")
    assert rec.recording and rec.path == out
    rec.stop()


def test_frames_before_start_are_ignored(tmp_path):
    clock, bus, rec = rig(tmp_path)
    frame(clock, bus)
    out = rec.start()
    assert os.listdir(os.path.join(out, "frames")) == []
    rec.stop()


def test_max_seconds_stops_by_itself(tmp_path):
    clock, bus, rec = rig(tmp_path, max_seconds=1.0)
    out = rec.start()
    for _ in range(30):
        frame(clock, bus)
        clock.t += 0.1
    assert not rec.recording
    ev = rows(os.path.join(out, "events.csv"))
    assert ev[-1]["event"] == "rec_stop" and ev[-1]["detail"] == "time limit"
    assert os.path.exists(os.path.join(out, "meta.json"))


def test_files_are_on_disk_while_recording(tmp_path):
    """A crash or cutoff must not lose rows: logs are flushed after every row."""
    clock, bus, rec = rig(tmp_path)
    out = rec.start()
    frame(clock, bus)
    bus.publish("command", Command(kind="stop"))
    assert len(rows(os.path.join(out, "log.csv"))) == 1
    assert any(e["event"] == "stop" for e in rows(os.path.join(out, "events.csv")))
    rec.stop()


def test_bad_image_counts_an_error_and_does_not_raise(tmp_path):
    clock, bus, rec = rig(tmp_path)
    rec.start()
    bus.publish("frame", Frame(t=clock.t, image="not an image"))
    frame(clock, bus)
    meta = rec.stop()
    assert meta["frames_saved"] == 1 and meta["write_errors"] == 1


def test_round_trip_with_phone_fake(tmp_path):
    """What PhoneFake publishes, Recorder records, and PhoneFake can replay."""
    bus, clock = Bus(), Clock(0.0)
    rec = Recorder(bus=bus, out_root=str(tmp_path), clock=clock)
    src = PhoneFake(bus=bus)
    out = rec.start()
    for i in range(1, 21):
        clock.t = i * 0.1
        src.step(clock.t)
    rec.stop()
    bus2, got = Bus(), []
    bus2.subscribe("frame", got.append)
    replay = PhoneFake(bus=bus2, run_dir=out, loop=False)
    for i in range(0, 40):
        replay.step(i * 0.1)
    n = len(os.listdir(os.path.join(out, "frames")))
    assert n >= 10 and len(got) == n


def test_vision_rays_are_recorded(tmp_path):
    from rover.bus import Bus
    from rover.contracts import VisionResult
    bus = Bus()
    rec = Recorder(bus=bus, out_root=str(tmp_path))
    path = rec.start()
    bus.publish("vision", VisionResult(t=0, ray_angles_deg=[1.0], ray_dist_cm=[None], ray_conf=[0.9]))
    rec.stop()
    with open(os.path.join(path, "vision.csv")) as fh:
        assert fh.read().splitlines()[1].endswith("1.00,-,0.90")
