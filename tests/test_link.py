"""tests/test_link.py - M1 link + safety. Uses FakeBoard only; nothing moves."""
import json
import pytest

from rover.bus import Bus
from rover.contracts import Command, PhoneState, defaults
from rover.link import Link
from rover.link_fake import FakeBoard


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def run(link, board, clock, seconds, dt=0.02):
    """Advance fake time, stepping board and link like the real loops would."""
    end = clock.t + seconds
    while clock.t < end:
        clock.t += dt
        board.step(clock.t)
        link.step(clock.t)


@pytest.fixture
def rig():
    clock = Clock()
    bus = Bus()
    board = FakeBoard(clock)
    link = Link(board, bus=bus, clock=clock)
    link.start()
    seen = {"ranges": [], "metric": []}
    bus.subscribe("ranges", seen["ranges"].append)
    bus.subscribe("metric", seen["metric"].append)
    run(link, board, clock, 0.5)          # first sensor polls arrive
    return clock, bus, board, link, seen


def ops(board, op):
    return [m for m in board.received if m.get("op") == op]


# ---------- heartbeat / polling ----------
def test_heartbeat_period_and_watchdog_value(rig):
    clock, bus, board, link, _ = rig
    n0 = len(ops(board, "hb"))
    run(link, board, clock, 1.0)
    n = len(ops(board, "hb")) - n0
    assert 4 <= n <= 6                                   # 200 ms default
    assert ops(board, "hb")[-1]["wd"] == defaults()["watchdog_ms"]


def test_ranges_published_with_units_and_none(rig):
    clock, bus, board, link, seen = rig
    board.tof_mm, board.sonar_cm, board.volts, board.ma = 312, 47, 8.1, 230
    run(link, board, clock, 0.5)
    r = seen["ranges"][-1]
    assert r.tof_cm == pytest.approx(31.2) and r.sonar_cm == 47
    assert r.servo_deg == 0 and r.battery_v == pytest.approx(8.1) and r.current_ma == 230
    board.tof_mm, board.sonar_cm = -2, -1                # nothing in range / no echo
    run(link, board, clock, 0.5)
    r = seen["ranges"][-1]
    assert r.tof_cm is None and r.sonar_cm is None


def test_metrics_battery_and_rtt(rig):
    clock, bus, board, link, seen = rig
    names = {m.name for m in seen["metric"]}
    assert {"battery_v", "link_rtt_ms"} <= names


# ---------- hard guard ----------
def test_forward_tank_sent_when_clear(rig):
    clock, bus, board, link, _ = rig
    bus.publish("command", Command(kind="tank", left_pct=80, right_pct=80, ms=500))
    m = ops(board, "tank")[-1]
    assert (m["l"], m["r"], m["ms"]) == (80, 80, 500)


@pytest.mark.parametrize("sonar,tof_mm", [(10, -2), (-1, 120)])
def test_forward_tank_refused_below_guard(rig, sonar, tof_mm):
    clock, bus, board, link, _ = rig
    board.sonar_cm, board.tof_mm = sonar, tof_mm
    run(link, board, clock, 0.5)
    bus.publish("command", Command(kind="tank", left_pct=80, right_pct=60, ms=500))
    assert ops(board, "tank") == []
    bus.publish("command", Command(kind="tank", left_pct=-80, right_pct=80, ms=300))   # spin: allowed
    bus.publish("command", Command(kind="tank", left_pct=-80, right_pct=-80, ms=300))  # reverse: allowed
    run(link, board, clock, 1.0)
    assert len(ops(board, "tank")) == 2


def test_arc_forward_counts_as_forward(rig):
    clock, bus, board, link, _ = rig
    board.sonar_cm = 10
    run(link, board, clock, 0.5)
    bus.publish("command", Command(kind="tank", left_pct=100, right_pct=0, ms=300))
    assert ops(board, "tank") == []


def test_sideways_tof_does_not_block_forward(rig):
    clock, bus, board, link, seen = rig
    board.tof_by_angle = {150: 100}                      # 10 cm, but 60 deg to the left (board 90 = ahead)
    bus.publish("command", Command(kind="servo", deg=60))
    run(link, board, clock, 1.0)
    assert any(r.servo_deg == 60 and r.tof_cm == 10 for r in seen["ranges"])
    bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=200))
    assert len(ops(board, "tank")) == 1


def test_forward_refused_without_fresh_ranges(rig):
    clock, bus, board, link, _ = rig
    board.mute = True                                    # board stops answering
    run(link, board, clock, 1.5)
    bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=200))
    assert ops(board, "tank") == []


def test_pulse_clamped_to_pulse_ms(rig):
    clock, bus, board, link, _ = rig
    bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=9000))
    assert ops(board, "tank")[-1]["ms"] == defaults()["pulse_ms"]


# ---------- e-stop ----------
def test_estop_latches_until_clear(rig):
    clock, bus, board, link, _ = rig
    bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=1000))
    run(link, board, clock, 0.1)
    assert board.motors != (0, 0)
    bus.publish("mode", "estop")
    assert board.motors == (0, 0) and board.estop and link.estop_latched
    assert ops(board, "estop")
    bus.publish("command", Command(kind="tank", left_pct=-50, right_pct=-50, ms=200))
    bus.publish("mode", "auto")                          # anything but "manual" keeps the latch
    bus.publish("command", Command(kind="tank", left_pct=-50, right_pct=-50, ms=200))
    assert len(ops(board, "tank")) == 1 and link.estop_latched
    bus.publish("mode", "manual")                        # GUI "Clear"
    assert not link.estop_latched and ops(board, "clear") and not board.estop
    bus.publish("command", Command(kind="tank", left_pct=-50, right_pct=-50, ms=200))
    assert len(ops(board, "tank")) == 2


def test_stop_always_passes(rig):
    clock, bus, board, link, _ = rig
    bus.publish("mode", "estop")
    n = len(ops(board, "stop"))
    bus.publish("command", Command(kind="stop"))
    assert len(ops(board, "stop")) == n + 1


def test_estop_resent_after_board_reboot(rig):
    clock, bus, board, link, _ = rig
    bus.publish("mode", "estop")
    board.reboot()                                       # RAM latch lost, board says hello
    assert board.estop


# ---------- board-side behaviour (fake mirrors the firmware) ----------
def test_board_watchdog_stops_motors(rig):
    clock, bus, board, link, _ = rig
    bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=2000))
    run(link, board, clock, 0.2)
    assert board.motors != (0, 0)
    link.paused = True                                   # simulate the PC program hanging
    run(link, board, clock, 0.8)
    assert board.motors == (0, 0)
    assert any(e.get("evt") == "watchdog" for e in board.sent)


def test_board_refuses_motion_in_estop_and_caps_pulse():
    clock = Clock()
    board = FakeBoard(clock)
    out = []
    board.set_handler(lambda topic, payload: out.append(json.loads(payload)))
    board.publish("rover/cmd", json.dumps({"op": "estop", "id": 1}))
    board.publish("rover/cmd", json.dumps({"op": "tank", "l": 50, "r": 50, "ms": 500, "id": 2}))
    assert out[-1] == {"id": 2, "ok": False, "err": "estop"}
    board.publish("rover/cmd", json.dumps({"op": "clear", "id": 3}))
    board.publish("rover/cmd", json.dumps({"op": "tank", "l": 50, "r": 50, "ms": 9000, "id": 4}))
    assert board.drive_end - clock.t == pytest.approx(2.0)


# ---------- servo / turn / settings ----------
def test_servo_command_gives_ranges_at_angle(rig):
    clock, bus, board, link, seen = rig
    board.tof_mm = 250
    bus.publish("command", Command(kind="servo", deg=-30))
    assert ops(board, "scan")[-1]["from"] == 60 and ops(board, "scan")[-1]["to"] == 60
    run(link, board, clock, 1.0)
    assert any(r.servo_deg == -30 and r.tof_cm == 25 for r in seen["ranges"])


def test_turn_closed_loop_reaches_target(rig):
    clock, bus, board, link, seen = rig
    board.heading = 10.0
    board.on_heading = lambda h: bus.publish("phone", PhoneState(t=clock.t, heading_deg=h, tilt_deg=None))
    board.on_heading(board.heading)
    bus.publish("command", Command(kind="turn", deg=45))
    run(link, board, clock, 15)
    assert abs(board.heading - 55) <= defaults()["hold_deg"]
    assert link.turn_state is None
    spins = ops(board, "tank")
    assert spins and all(m["l"] == -m["r"] for m in spins)
    assert spins[0]["l"] < 0                             # positive deg = left = left wheel back
    assert any(m.name == "heading_err_deg" for m in seen["metric"])


def test_turn_refused_without_phone(rig):
    clock, bus, board, link, _ = rig
    bus.publish("command", Command(kind="turn", deg=30))
    run(link, board, clock, 1)
    assert ops(board, "tank") == [] and link.turn_state is None


def test_estop_cancels_turn(rig):
    clock, bus, board, link, _ = rig
    board.on_heading = lambda h: bus.publish("phone", PhoneState(t=clock.t, heading_deg=h, tilt_deg=None))
    board.on_heading(0.0)
    bus.publish("command", Command(kind="turn", deg=90))
    run(link, board, clock, 0.1)
    bus.publish("mode", "estop")
    assert link.turn_state is None


def test_settings_update_guard_on_board_and_clamp(rig):
    clock, bus, board, link, _ = rig
    s = defaults()
    s["guard"] = 30
    s["pulse_ms"] = 99999
    bus.publish("settings", s)
    assert board.guard_cm == 30
    bus.publish("command", Command(kind="tank", left_pct=50, right_pct=50, ms=5000))
    assert ops(board, "tank")[-1]["ms"] == 2000          # clamped to the pulse_ms maximum


def test_credentials_never_logged(caplog, tmp_path):
    from rover.link import load_secrets
    p = tmp_path / "secrets.json"
    p.write_text(json.dumps({"mqtt_host": "h", "mqtt_user": "u", "mqtt_pass": "SUPERSECRET"}))
    with caplog.at_level("DEBUG"):
        s = load_secrets(p)
    assert s["mqtt_pass"] == "SUPERSECRET"
    assert "SUPERSECRET" not in caplog.text


@pytest.mark.parametrize("text", [
    '#define WIFI_PASS "w"\n#define MQTT_HOST "abc.s1.eu.hivemq.cloud"\n#define MQTT_USER "rover"\n#define MQTT_PASS "SUPERSECRET"\n',
    'const char* MQTT_HOST = "abc.s1.eu.hivemq.cloud";\nconst char* MQTT_USER = "rover";\nconst char* MQTT_PASS = "SUPERSECRET";\n',
])
def test_secrets_read_from_firmware_header(caplog, tmp_path, text):
    from rover.link import load_secrets
    p = tmp_path / "secrets.h"
    p.write_text(text)
    with caplog.at_level("DEBUG"):
        s = load_secrets(p)
    assert s["mqtt_host"] == "abc.s1.eu.hivemq.cloud" and s["mqtt_user"] == "rover"
    assert s["mqtt_pass"] == "SUPERSECRET" and "SUPERSECRET" not in caplog.text
    assert s.get("mqtt_port", 8883) == 8883


def test_missing_secrets_message_lists_paths_not_values(tmp_path):
    from rover.link import load_secrets
    with pytest.raises(FileNotFoundError, match="nope.json"):
        load_secrets(tmp_path / "nope.json")


def test_says_when_the_board_stops_answering(caplog):
    from rover.bus import Bus
    from rover.link import Link

    class Mute:
        def publish(self, topic, payload):
            pass

    link = Link(Mute(), bus=Bus(), clock=lambda: 10.0)
    link._on_sensors({"cm": 50}, 10.0, None)
    link.step(11.0)
    assert "stopped answering" not in caplog.text
    link.step(12.0)
    link.step(13.0)
    assert caplog.text.count("stopped answering") == 1
    link._on_sensors({"cm": 50}, 14.0, None)
    assert "answering again" in caplog.text
