import csv
import math

from rover import mapping
from rover.bus import Bus
from rover.contracts import Command, PhoneState, VisionResult
from rover.gui.mapview import render
from rover.mapping import Mapper


def rig(heading=0.0):
    mapping.CM_PER_S, mapping.GYRO_DRIFT_DPS = 24.0, 0.0       # a mapping_cal.json on this PC must not change the tests
    bus, now = Bus(), [100.0]
    m = Mapper(bus, clock=lambda: now[0])

    def step(dt=0.1):
        now[0] += dt
        bus.publish("phone", PhoneState(t=now[0], heading_deg=heading, tilt_deg=None))
        m.step()
    return m, bus, now, step


def see(bus, now, dist):
    bus.publish("vision", VisionResult(t=now[0], ray_angles_deg=[0], ray_dist_cm=[dist], ray_conf=[0.9]))


def p(bus, x, y):
    g = bus.latest("grid")
    return g.data[round(g.origin_rc[0] - x / g.cell_cm), round(g.origin_rc[1] - y / g.cell_cm)]


def test_wall_ahead_is_drawn_with_free_floor_before_it():
    m, bus, now, step = rig()
    see(bus, now, 100)
    step()
    assert p(bus, 100, -6) > 0.65 and p(bus, 50, -6) < 0.45 and p(bus, 130, -6) == 0.5


def test_heading_is_positive_to_the_left():
    m, bus, now, step = rig(heading=90)
    see(bus, now, 100)
    step()
    assert p(bus, 6, 100) > 0.65


def test_position_follows_drive_commands_only_while_they_run():
    m, bus, now, step = rig()
    step()
    bus.publish("command", Command(kind="tank", left_pct=75, right_pct=75, ms=1000))
    for _ in range(30):
        step()
    assert 15 < m.x < 19 and abs(m.y) < 0.1
    bus.publish("command", Command(kind="turn", deg=30))
    before = m.x
    step()
    assert m.x == before


def test_renders_a_picture():
    m, bus, now, step = rig()
    see(bus, now, 100)
    step()
    assert render(bus.latest("grid"), bus.latest("pose")).shape == (480, 480, 3)


def test_reversing_in_auto_rewinds_the_phantom_distance():
    m, bus, now, step = rig()
    bus.publish("mode", "auto")
    step()
    for _ in range(50):                                     # "driving" for 5 s
        bus.publish("command", Command(kind="tank", left_pct=75, right_pct=75, ms=500))
        step()
    before = m.x
    bus.publish("command", Command(kind="tank", left_pct=-100, right_pct=-100, ms=600))
    assert 35 < before - m.x < 55


def square_run(folder, drift, speed=24.0, legs=4, leg_s=10):
    """A recorded run of a square (turning left at each corner) whose gyro reads true heading + drift * t."""
    folder.mkdir(exist_ok=True)
    rows, events, t = [], [], 0.0
    for leg in range(legs):
        for _ in range(leg_s):
            events.append([f"{t:.3f}", "tank", "l=100 r=100 ms=1000"])
            for k in range(10):
                rows.append((t, 90.0 * leg))
                t += 0.1
        for k in range(10):                                   # the corner: heading ramps 90 degrees in 1 s
            rows.append((t, 90.0 * leg + 9.0 * (k + 1)))
            t += 0.1
    with open(folder / "log.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["frame", "t_s", "heading_deg"])
        for i, (tt, h) in enumerate(rows):
            w.writerow([i, f"{tt:.3f}", f"{h + drift * tt:.3f}"])
    for name, head, body in (("events", ["t_s", "event", "detail"], events),
                             ("ranges", ["t_s", "tof_cm", "sonar_cm", "servo_deg"], []),
                             ("vision", ["t_s", "angles_deg", "dist_cm", "conf"], [])):
        with open(folder / f"{name}.csv", "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(head)
            w.writerows(body)
    return str(folder)


def test_calibration_file_is_read_and_a_broken_one_ignored(tmp_path):
    f = tmp_path / "cal.json"
    f.write_text('{"cm_per_s": 20.5, "gyro_drift_dps": -0.2}')
    try:
        assert mapping.load_calibration(str(f)) == (20.5, -0.2)
        f.write_text("not json")
        assert mapping.load_calibration(str(f)) == (20.5, -0.2)
        assert mapping.load_calibration(str(tmp_path / "missing.json")) == (20.5, -0.2)
    finally:
        mapping.CM_PER_S, mapping.GYRO_DRIFT_DPS = 24.0, 0.0


def test_drift_correction_turns_the_heading_back():
    m, bus, now, step = rig()
    mapping.GYRO_DRIFT_DPS = 0.5
    try:
        for _ in range(100):                                # 10 s of a gyro that still reads 0
            step()
        assert abs(bus.latest("pose").heading_deg + 5.0) < 0.1
    finally:
        mapping.GYRO_DRIFT_DPS = 0.0


def test_loop_fit_finds_the_gyro_drift(tmp_path):
    from rover.mapping import calibrate
    items = calibrate.load_items(square_run(tmp_path / "run_a", drift=0.3))
    drift, before, after = calibrate.fit_drift(items, 24.0)
    assert abs(drift - 0.3) < 0.05 and before > 30 and after < 5


def test_tape_fit_scales_the_speed(tmp_path):
    from rover.mapping import calibrate
    run = square_run(tmp_path / "run_b", drift=0.0, legs=1)           # one straight leg: 10 pulses of 1 s
    items = calibrate.load_items(run)
    speed, length = calibrate.fit_speed(items, 0.0, 180.0, 24.0)       # the car really moved 180 cm, the map says ~240
    assert abs(length - 240) < 10 and abs(speed - 18.0) < 1.0


def test_calibrate_writes_the_file_and_keeps_a_backup(tmp_path):
    from rover.mapping import calibrate
    f = str(tmp_path / "mapping_cal.json")
    calibrate.save(f, cm_per_s=20.0)
    calibrate.save(f, gyro_drift_dps=0.1)
    assert (tmp_path / "mapping_cal.json.bak").exists()
    assert __import__("json").load(open(f)) == {"cm_per_s": 20.0, "gyro_drift_dps": 0.1}


def test_map_reset_empties_the_map_and_points_the_car_up():
    from rover import mapping
    from rover.bus import Bus
    from rover.contracts import PhoneState
    bus, now = Bus(), [100.0]
    m = mapping.Mapper(bus, clock=lambda: now[0])
    bus.publish("phone", PhoneState(t=now[0], heading_deg=90.0, tilt_deg=None))
    m.x, m.logodds[3, 3] = 50.0, 2.0
    bus.publish("map_reset", True)
    assert m.x == 0 and not m.logodds.any() and bus.latest("grid") is not None
    now[0] += 0.1
    m.step()
    assert abs(bus.latest("pose").heading_deg) < 0.1
    m.stop()
