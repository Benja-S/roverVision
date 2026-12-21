from rover.behavior import Explorer
from rover.bus import Bus
from rover.contracts import PhoneState, Ranges, VisionResult

ANGLES = list(range(-30, 31, 4))


def rig(dist, mode="auto"):
    bus, sent = Bus(), []
    bus.subscribe("command", sent.append)
    bus.publish("mode", mode)
    bus.publish("ranges", Ranges(t=100, tof_cm=None, sonar_cm=None, servo_deg=0))
    bus.publish("phone", PhoneState(t=100, heading_deg=0, tilt_deg=None))
    bus.publish("vision", VisionResult(t=100, ray_angles_deg=ANGLES, ray_dist_cm=[dist(a) for a in ANGLES],
                                       ray_conf=[0.9] * len(ANGLES)))
    now = [100.0]
    return Explorer(bus, clock=lambda: now[0]), bus, sent, now


def test_keeps_rolling_while_clear():
    ex, bus, sent, now = rig(lambda a: 200)
    for dt in (0, 0.1, 0.2):
        now[0] = 100 + dt + (0.1 if dt == 0.2 else 0)
        ex.step()
    assert [c.kind for c in sent] == ["tank", "tank"]


def test_stuck_picture_makes_it_reverse():
    import numpy as np
    from rover.contracts import Frame
    ex, bus, sent, now = rig(lambda a: 200)
    bus.publish("frame", Frame(t=100, image=np.zeros((360, 640, 3), np.uint8)))
    for i in range(30):
        now[0] = 100 + i * 0.1
        bus.publish("ranges", Ranges(t=now[0], tof_cm=None, sonar_cm=None, servo_deg=0))
        bus.publish("phone", PhoneState(t=now[0], heading_deg=0, tilt_deg=None))
        bus.publish("vision", VisionResult(t=now[0], ray_angles_deg=ANGLES, ray_dist_cm=[200] * len(ANGLES),
                                           ray_conf=[0.9] * len(ANGLES)))
        ex.step()
    assert any(c.kind == "tank" and c.left_pct < 0 for c in sent)


def test_turns_towards_the_open_side():
    ex, bus, sent, now = rig(lambda a: 200 if a > 16 else 20)
    ex.step()
    assert sent[0].kind == "turn" and sent[0].deg > 0


def test_does_nothing_in_manual_and_stops_its_pulse_on_leaving_auto():
    ex, bus, sent, now = rig(lambda a: 200, mode="manual")
    ex.step()
    assert sent == []
    bus.publish("mode", "auto")
    ex.step()
    bus.publish("mode", "manual")
    ex.step()
    assert [c.kind for c in sent] == ["tank", "stop"]


def test_stale_vision_stops():
    ex, bus, sent, now = rig(lambda a: 200)
    now[0] += 5
    ex.step()
    assert sent == []


def test_steers_back_after_being_knocked_off_course():
    ex, bus, sent, now = rig(lambda a: 200)
    ex.step()
    bus.publish("phone", PhoneState(t=100.3, heading_deg=-10, tilt_deg=None))     # pushed to the right
    now[0] = 100.3
    ex.step()
    assert sent[-1].right_pct > sent[-1].left_pct


def test_trims_to_the_left_even_when_on_course():
    ex, bus, sent, now = rig(lambda a: 200)
    ex.step()
    assert sent[0].right_pct > sent[0].left_pct


def test_turns_away_when_vision_stays_unsure():
    ex, bus, sent, now = rig(lambda a: 200)
    for i in range(45):
        t = now[0] = 100 + i * 0.1
        bus.publish("ranges", Ranges(t=t, tof_cm=None, sonar_cm=None, servo_deg=0))
        bus.publish("phone", PhoneState(t=t, heading_deg=0, tilt_deg=None))
        bus.publish("vision", VisionResult(t=t, ray_angles_deg=ANGLES, ray_dist_cm=[200] * len(ANGLES),
                                           ray_conf=[0.1] * len(ANGLES)))
        ex.step()
        if i == 25:
            assert sent == []
    assert [c.kind for c in sent] == ["turn"]


def drive(seconds, image=lambda i: None, heading=lambda t: 0.0):
    """Cruise with a clear view; image(i) is the camera picture of step i (10 per second)."""
    from rover.contracts import Frame
    ex, bus, sent, now = rig(lambda a: 200)
    for i in range(int(seconds * 10)):
        t = now[0] = 100 + i * 0.1
        if image(i) is not None:
            bus.publish("frame", Frame(t=t, image=image(i)))
        bus.publish("ranges", Ranges(t=t, tof_cm=None, sonar_cm=None, servo_deg=0))
        bus.publish("phone", PhoneState(t=t, heading_deg=heading(i * 0.1), tilt_deg=None))
        bus.publish("vision", VisionResult(t=t, ray_angles_deg=ANGLES, ray_dist_cm=[200] * len(ANGLES),
                                           ray_conf=[0.9] * len(ANGLES)))
        ex.step()
    return sent


def backed_off(sent):
    return any(c.kind == "tank" and c.left_pct < 0 and c.right_pct < 0 for c in sent)


def scene(shift, seed):
    import numpy as np
    base = np.kron(np.random.default_rng(0).integers(40, 200, (12, 24)), np.ones((30, 30)))[:360, :640]
    noise = np.random.default_rng(seed + 1).normal(0, 7, (360, 640))      # about what a jammed run showed
    return np.repeat(np.clip(np.roll(base, shift, axis=1) + noise, 0, 255)[:, :, None], 3, axis=2).astype(np.uint8)


def test_noisy_but_motionless_picture_counts_as_stuck():
    assert backed_off(drive(3.5, image=lambda i: scene(0, i)))


def test_moving_picture_does_not_count_as_stuck():
    assert not backed_off(drive(6, image=lambda i: scene(3 * i, i)))


def test_jammed_with_steering_at_its_limit_backs_off_then_turns_away():
    sent = drive(9, heading=lambda t: 0.0 if t < 0.5 else -25.0)          # swung right and staying there
    assert backed_off(sent)
    after = sent[next(i for i, c in enumerate(sent) if c.kind == "tank" and c.left_pct < 0) + 1:]
    assert after[0].kind == "turn" and after[0].deg > 0


def test_steering_that_is_working_is_not_stuck():
    assert not backed_off(drive(6, heading=lambda t: 0.0 if t < 0.5 else -60.0 + 8 * t))


def test_wiggling_in_place_counts_as_stuck():
    # the picture jumps left and right with the heading, so second-to-second it "moves", but it gets nowhere
    wiggle = lambda i: 4 if (i // 10) % 2 else -4
    sent = drive(10, image=lambda i: scene(round(wiggle(i) * 160 / 61.9) * 4, i), heading=lambda t: wiggle(round(t * 10)))
    assert backed_off(sent)


def test_a_turn_that_does_nothing_backs_off():
    ex, bus, sent, now = rig(lambda a: 200 if a > 16 else 20)
    for i in range(60):
        t = now[0] = 100 + i * 0.1
        bus.publish("ranges", Ranges(t=t, tof_cm=None, sonar_cm=None, servo_deg=0))
        bus.publish("phone", PhoneState(t=t, heading_deg=0, tilt_deg=None))
        bus.publish("vision", VisionResult(t=t, ray_angles_deg=ANGLES, ray_dist_cm=[200 if a > 16 else 20 for a in ANGLES],
                                           ray_conf=[0.9] * len(ANGLES)))
        ex.step()
    assert sent[0].kind == "turn" and backed_off(sent)


def test_edge_bearing_points_at_the_unknown_side_and_not_through_walls():
    import numpy as np
    from rover.behavior import edge_bearing
    from rover.contracts import OccupancyGrid, Pose
    p = np.full((100, 100), 0.9)
    p[35:65, 35:65] = 0.1                   # closed room, 5 cm cells, car in the middle
    p[40:60, 25:35] = 0.1                   # corridor to the left...
    p[40:60, 20:25] = 0.5                   # ...ending in unknown space
    grid, pose = OccupancyGrid(0.0, p, 5.0, (50, 50)), Pose(0.0, 0.0, 0.0, 0.0)
    assert abs(edge_bearing(grid, pose) - 90) < 20
    p[35:65, 33] = 0.9                      # wall across the corridor
    assert edge_bearing(grid, pose) is None
