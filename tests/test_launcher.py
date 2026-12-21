"""Launcher, upright rotation, record-after-calibration. No hardware, no network."""
import csv
import json
import threading
import time

import numpy as np

from rover.__main__ import System, parse_args
from rover.bus import Bus
from rover.contracts import Command, PhoneState
from rover.phone import Phone, load_camera, upright
from rover.recorder import wait_for_heading

CAM = {"rotation_applied_deg": 90, "image_width": 720, "image_height": 1280}


def landscape():
    img = np.zeros((720, 1280, 3), np.uint8)
    img[-10:, :10] = 255                      # bottom-left marker
    return img


def test_upright_rotates_clockwise_once():
    out = upright(landscape(), CAM)
    assert out.shape[:2] == (1280, 720)
    assert out[0, 0, 0] == 255                # bottom-left lands top-left
    assert upright(out, CAM).shape[:2] == (1280, 720)     # already portrait: left alone


def test_upright_without_camera_is_unchanged():
    assert upright(landscape(), None).shape[:2] == (720, 1280)


def test_project_camera_file():
    cam = load_camera()
    assert cam["calibrated"] is True and cam["height_cm"] == 12.7 and cam["offset_right_cm"] == 6.0


def test_phone_publishes_upright_resized_frames():
    bus = Bus()
    Phone(bus=bus, camera=CAM).handle_image(landscape())
    assert bus.latest("frame").image.shape[:2] == (1138, 640)


def test_wait_for_heading():
    bus = Bus()
    assert wait_for_heading(bus, timeout=0.1) is False
    threading.Timer(0.1, lambda: bus.publish("phone", PhoneState(1.0, 0.0, None))).start()
    assert wait_for_heading(bus, timeout=2.0) is True


def test_one_process_records_frames_commands_and_ranges(tmp_path):
    bus = Bus()
    system = System(parse_args(["--fake", "--record", "--out", str(tmp_path)]), bus=bus)
    system.start()
    try:
        deadline = time.time() + 5
        while not system.recorder.recording and time.time() < deadline:
            time.sleep(0.05)
        bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=100))
        time.sleep(0.8)
    finally:
        system.stop()
    run = next(tmp_path.iterdir())
    rows = lambda name: list(csv.DictReader(open(run / name)))
    assert json.load(open(run / "meta.json"))["gyro"] is True
    assert rows("log.csv") and rows("ranges.csv")
    assert any(r["event"] == "tank" for r in rows("events.csv"))
