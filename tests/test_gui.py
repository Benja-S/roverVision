"""tests/test_gui.py - M5 GUI (rover/gui/). Real Link + FakeBoard on a private Bus with a fake
clock; nothing moves and nothing is slept on (the WebSocket tests use a 20 ms push period)."""
import ast
import json
import logging
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from rover.bus import Bus
from rover.contracts import Command, Metric, Ranges, defaults
from rover.gui.app import create_app
from rover.link import Link
from rover.link_fake import FakeBoard

GUI_DIR = Path(__file__).resolve().parent.parent / "rover" / "gui"
HDR = {"X-Rover-GUI": "1"}


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def run(link, board, clock, seconds, dt=0.02):
    end = clock.t + seconds
    while clock.t < end:
        clock.t += dt
        board.step(clock.t)
        link.step(clock.t)


@pytest.fixture
def rig():
    clock, bus = Clock(), Bus()
    board = FakeBoard(clock)
    link = Link(board, bus=bus, clock=clock)
    app = create_app(bus=bus, clock=clock, push_s=0.02)
    link.start()
    cmds = []
    bus.subscribe("command", cmds.append)
    run(link, board, clock, 0.5)                      # first sensor polls arrive
    client = TestClient(app, base_url="http://localhost")
    yield clock, bus, board, link, app, client, cmds
    app.state.gui.close()


def ops(board, op):
    return [m for m in board.received if m.get("op") == op]


def snap(app):
    return app.state.gui.state.snapshot()


def connect(client, **headers):
    """TestClient always sends Host: testserver on websockets, whatever base_url says."""
    return client.websocket_connect("/ws", headers={"Host": "localhost", **headers})


def recv_until(ws, kind, limit=60):
    for _ in range(limit):
        msg = ws.receive_json()
        if msg["type"] == kind:
            return msg
    raise AssertionError(f"no {kind!r} message within {limit} frames")


# ---------- live readings ----------
def test_snapshot_before_any_data():
    clock, bus = Clock(), Bus()
    app = create_app(bus=bus, clock=clock)
    s = snap(app)
    assert s["ranges"]["tof_cm"] is None and s["ranges"]["sonar_cm"] is None
    assert s["ranges"]["stale"] is True and s["battery"]["v"] is None and s["battery"]["stale"] is True
    assert s["link"]["ok"] is False and s["mode"] == "manual" and s["estop"] is False
    assert bus.latest("mode") == "manual"
    app.state.gui.close()


def test_live_tof_sonar_battery_from_the_link(rig):
    clock, bus, board, link, app, client, cmds = rig
    board.tof_mm, board.sonar_cm, board.volts, board.ma = 312, 47, 8.1, 230
    run(link, board, clock, 0.5)
    s = snap(app)
    assert s["ranges"]["tof_cm"] == pytest.approx(31.2) and s["ranges"]["sonar_cm"] == 47
    assert s["ranges"]["stale"] is False and s["ranges"]["servo_deg"] == 0
    assert s["battery"]["v"] == pytest.approx(8.1) and s["battery"]["ma"] == 230
    assert s["battery"]["stale"] is False
    assert s["link"]["ok"] is True and s["link"]["rtt_ms"] is not None
    assert client.get("/api/state").json()["ranges"]["sonar_cm"] == 47


def test_no_echo_is_none_not_zero(rig):
    clock, bus, board, link, app, client, cmds = rig
    board.tof_mm, board.sonar_cm = -2, -1
    run(link, board, clock, 0.5)
    r = snap(app)["ranges"]
    assert r["tof_cm"] is None and r["sonar_cm"] is None and r["stale"] is False


def test_readings_go_stale_and_link_not_ok_when_the_board_goes_quiet(rig):
    clock, bus, board, link, app, client, cmds = rig
    board.mute = True
    run(link, board, clock, 3.0)
    s = snap(app)
    assert s["ranges"]["stale"] is True and s["battery"]["stale"] is True and s["link"]["ok"] is False
    assert s["ranges"]["age_s"] > 2.5


def test_battery_comes_from_the_metric_when_ranges_have_none():
    clock, bus = Clock(), Bus()
    app = create_app(bus=bus, clock=clock)
    bus.publish("metric", Metric(t=clock(), name="battery_v", value=7.9))
    bus.publish("metric", Metric(t=clock(), name="link_rtt_ms", value=95.0))
    bus.publish("ranges", Ranges(t=clock(), tof_cm=None, sonar_cm=None, servo_deg=40.0))
    s = snap(app)
    assert s["battery"]["v"] == pytest.approx(7.9) and s["battery"]["stale"] is False
    assert s["link"]["rtt_ms"] == pytest.approx(95.0)
    app.state.gui.close()


def test_scan_point_reports_its_servo_angle_and_is_not_used_as_the_forward_hint():
    clock, bus = Clock(), Bus()
    app = create_app(bus=bus, clock=clock)
    bus.publish("ranges", Ranges(t=clock(), tof_cm=5.0, sonar_cm=90.0, servo_deg=40.0))
    s = snap(app)
    assert s["ranges"]["servo_deg"] == 40.0 and s["ranges"]["tof_cm"] == 5.0
    assert s["forward_hint"] is None                    # 5 cm is off to the side, sonar is clear
    app.state.gui.close()


def test_guard_value_and_forward_hint(rig):
    clock, bus, board, link, app, client, cmds = rig
    assert snap(app)["guard_cm"] == defaults()["guard"]
    board.sonar_cm = 10
    run(link, board, clock, 0.5)
    assert "sonar" in snap(app)["forward_hint"]
    board.sonar_cm = 90
    run(link, board, clock, 0.5)
    assert snap(app)["forward_hint"] is None
    bus.publish("settings", {"guard": 30})
    assert snap(app)["guard_cm"] == 30


# ---------- drive buttons ----------
def test_forward_reaches_the_board_when_clear(rig):
    clock, bus, board, link, app, client, cmds = rig
    board.sonar_cm, board.tof_mm = 90, -2
    run(link, board, clock, 0.5)
    r = app.state.gui.control.drive("forward", 60)
    assert r["ok"] is True
    c = cmds[-1]
    assert (c.kind, c.left_pct, c.right_pct) == ("tank", 60, 60) and 0 < c.ms <= defaults()["pulse_ms"]
    t = ops(board, "tank")[-1]
    assert (t["l"], t["r"], t["ms"]) == (60, 60, c.ms)


@pytest.mark.parametrize("name,sl,sr", [("forward", 1, 1), ("back", -1, -1), ("left", -1, 1), ("right", 1, -1)])
def test_directions_use_the_left_right_balance_and_power(rig, name, sl, sr):
    clock, bus, board, link, app, client, cmds = rig
    bus.publish("settings", {"left_pct": 100, "right_pct": 90})
    assert app.state.gui.control.drive(name, 50)["ok"] is True
    c = cmds[-1]
    assert (c.kind, c.left_pct, c.right_pct) == ("tank", sl * 50, sr * 45)    # left = counter-clockwise


def test_pulse_is_bounded_by_pulse_ms_setting(rig):
    clock, bus, board, link, app, client, cmds = rig
    bus.publish("settings", {"pulse_ms": 100})
    app.state.gui.control.drive("back", 60)
    assert cmds[-1].ms == 100


def test_power_is_clamped_and_bad_input_is_rejected(rig):
    clock, bus, board, link, app, client, cmds = rig
    ctl = app.state.gui.control
    assert ctl.drive("back", 5)["ok"] and cmds[-1].left_pct == -30            # floor 30 %
    run(link, board, clock, 1.0)
    assert ctl.drive("back", 500)["ok"] and cmds[-1].left_pct == -100         # ceiling 100 %
    n = len(cmds)
    for bad in ("fast", True, float("nan"), float("inf"), [60]):
        assert ctl.drive("forward", bad)["ok"] is False
    assert ctl.drive("sideways", 60)["ok"] is False and ctl.drive(None, 60)["ok"] is False
    assert len(cmds) == n


def test_default_power_when_none_given(rig):
    clock, bus, board, link, app, client, cmds = rig
    assert app.state.gui.control.drive("back")["ok"] is True
    assert cmds[-1].left_pct == -60


def test_rapid_repeats_are_throttled_not_queued(rig):
    clock, bus, board, link, app, client, cmds = rig
    ctl = app.state.gui.control
    n = len(cmds)
    ctl.drive("back", 60)
    r = ctl.drive("back", 60)
    assert r["ok"] is True and len(cmds) == n + 1
    run(link, board, clock, 0.2)
    ctl.drive("back", 60)
    assert len(cmds) == n + 2


def test_forward_refused_by_the_link_guard_and_the_reason_is_shown(rig):
    clock, bus, board, link, app, client, cmds = rig
    board.sonar_cm = 8                                       # below guard (18)
    run(link, board, clock, 0.5)
    ntank = len(ops(board, "tank"))
    app.state.gui.control.drive("forward", 60)
    assert len(ops(board, "tank")) == ntank                  # the link did not send it
    assert any("guard" in e["msg"] for e in snap(app)["events"])
    assert app.state.gui.control.drive("back", 60)["ok"] is True
    run(link, board, clock, 1.0)
    assert app.state.gui.control.drive("left", 60)["ok"] is True
    assert len(ops(board, "tank")) == ntank + 2              # reverse and spins still allowed


def test_soft_stop_always_publishes_stop(rig):
    clock, bus, board, link, app, client, cmds = rig
    ctl = app.state.gui.control
    n = len(ops(board, "stop"))
    assert ctl.stop()["ok"] is True
    assert cmds[-1].kind == "stop" and len(ops(board, "stop")) == n + 1
    ctl.estop()
    assert ctl.stop()["ok"] is True and cmds[-1].kind == "stop"
    bus.publish("mode", "auto")
    assert ctl.stop()["ok"] is True and cmds[-1].kind == "stop"


def test_drive_refused_in_auto_mode(rig):
    clock, bus, board, link, app, client, cmds = rig
    bus.publish("mode", "auto")
    n = len(cmds)
    r = app.state.gui.control.drive("back", 60)
    assert r["ok"] is False and "auto" in r["msg"].lower() and len(cmds) == n


# ---------- E-STOP and Clear ----------
def test_estop_latches_the_link_and_stops_the_board(rig):
    clock, bus, board, link, app, client, cmds = rig
    r = app.state.gui.control.estop()
    assert r["ok"] is True and bus.latest("mode") == "estop"
    assert ops(board, "stop") and ops(board, "estop") and board.estop is True and link.estop_latched
    s = snap(app)
    assert s["estop"] is True and s["mode"] == "estop"


def test_estop_works_in_auto_mode_and_twice(rig):
    clock, bus, board, link, app, client, cmds = rig
    bus.publish("mode", "auto")
    assert app.state.gui.control.estop()["ok"] is True and bus.latest("mode") == "estop"
    assert app.state.gui.control.estop()["ok"] is True and board.estop is True


def test_drive_is_refused_while_latched(rig):
    clock, bus, board, link, app, client, cmds = rig
    app.state.gui.control.estop()
    n, nt = len(cmds), len(ops(board, "tank"))
    r = app.state.gui.control.drive("back", 60)
    assert r["ok"] is False and "e-stop" in r["msg"].lower()
    assert len(cmds) == n and len(ops(board, "tank")) == nt


def test_clear_publishes_manual_and_unlatches(rig):
    clock, bus, board, link, app, client, cmds = rig
    ctl = app.state.gui.control
    ctl.estop()
    r = ctl.clear()
    assert r["ok"] is True and bus.latest("mode") == "manual"
    assert ops(board, "clear") and board.estop is False and link.estop_latched is False
    run(link, board, clock, 1.0)
    assert ctl.drive("back", 60)["ok"] is True
    assert ops(board, "tank")[-1]["l"] == -60


def test_clear_without_a_latch_does_nothing(rig):
    clock, bus, board, link, app, client, cmds = rig
    n = len(ops(board, "clear"))
    r = app.state.gui.control.clear()
    assert r["ok"] is False and len(ops(board, "clear")) == n and bus.latest("mode") == "manual"


def test_clear_does_not_leave_auto_mode_unless_latched(rig):
    clock, bus, board, link, app, client, cmds = rig
    bus.publish("mode", "auto")
    assert app.state.gui.control.clear()["ok"] is False and bus.latest("mode") == "auto"


# ---------- HTTP ----------
def test_frame_endpoint_serves_only_a_live_picture(rig):
    import numpy as np
    from rover.contracts import Frame
    client = rig[5]
    bus = client.app.state.gui.state.bus
    assert client.get("/frame.jpg").status_code == 503
    bus.publish("frame", Frame(t=0.0, image=np.zeros((4, 4, 3), np.uint8)))
    assert client.get("/frame.jpg").status_code == 503
def test_index_page_has_the_controls(rig):
    client = rig[5]
    r = client.get("/")
    assert r.status_code == 200 and "text/html" in r.headers["content-type"]
    for word in ("E-STOP", "Clear", "ToF", "Sonar", "Battery", "/api/estop", "Escape"):
        assert word in r.text


def test_estop_endpoint_needs_no_special_header(rig):
    clock, bus, board, link, app, client, cmds = rig
    r = client.post("/api/estop")
    assert r.status_code == 200 and r.json()["ok"] is True
    assert bus.latest("mode") == "estop" and board.estop is True


def test_clear_endpoint_needs_the_gui_header(rig):
    clock, bus, board, link, app, client, cmds = rig
    client.post("/api/estop")
    assert client.post("/api/clear").status_code == 403
    assert bus.latest("mode") == "estop"
    r = client.post("/api/clear", headers=HDR)
    assert r.status_code == 200 and r.json()["ok"] is True and bus.latest("mode") == "manual"


def test_cross_site_clear_is_refused(rig):
    clock, bus, board, link, app, client, cmds = rig
    client.post("/api/estop")
    r = client.post("/api/clear", headers={**HDR, "Origin": "http://evil.example"})
    assert r.status_code == 403 and bus.latest("mode") == "estop"


def test_unknown_host_header_is_refused(rig):
    clock, bus, board, link, app, client, cmds = rig
    assert client.get("/api/state", headers={"Host": "evil.example"}).status_code == 403


def test_stop_endpoint(rig):
    clock, bus, board, link, app, client, cmds = rig
    r = client.post("/api/stop", headers=HDR)
    assert r.status_code == 200 and cmds[-1].kind == "stop"


# ---------- WebSocket ----------
def test_ws_streams_state_and_drives(rig):
    clock, bus, board, link, app, client, cmds = rig
    board.sonar_cm, board.tof_mm = 77, 300
    run(link, board, clock, 0.5)
    with connect(client) as ws:
        s = recv_until(ws, "state")
        assert s["ranges"]["sonar_cm"] == 77 and s["mode"] == "manual"
        ws.send_json({"type": "drive", "dir": "back", "power": 40})
        recv_until(ws, "state")
        assert cmds[-1].kind == "tank" and cmds[-1].left_pct == -40


def test_ws_estop_clear_and_bad_messages(rig):
    clock, bus, board, link, app, client, cmds = rig
    with connect(client) as ws:
        ws.send_json({"type": "estop"})
        a = recv_until(ws, "ack")
        assert a["ok"] is True and a["action"] == "estop" and bus.latest("mode") == "estop"
        ws.send_json({"type": "drive", "dir": "back", "power": 40})
        a = recv_until(ws, "ack")
        assert a["ok"] is False
        ws.send_text("not json")
        assert recv_until(ws, "ack")["ok"] is False
        ws.send_json({"type": "launch"})
        assert recv_until(ws, "ack")["ok"] is False
        ws.send_json(["a", "list"])
        assert recv_until(ws, "ack")["ok"] is False
        ws.send_json({"type": "clear"})
        a = recv_until(ws, "ack")
        assert a["ok"] is True and bus.latest("mode") == "manual"          # still connected and working


def test_ws_disconnect_sends_stop(rig):
    clock, bus, board, link, app, client, cmds = rig
    with connect(client) as ws:
        recv_until(ws, "state")
    assert cmds and cmds[-1].kind == "stop"


def test_ws_refuses_an_unknown_host(rig):
    client = rig[5]
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect("/ws") as ws:          # Host: testserver is not an allowed host
            ws.receive_json()


def test_ws_refuses_a_cross_site_page(rig):
    clock, bus, board, link, app, client, cmds = rig
    with pytest.raises(WebSocketDisconnect):
        with connect(client, Origin="http://evil.example") as ws:
            ws.receive_json()
    with connect(client, Origin="http://localhost") as ws:
        assert recv_until(ws, "state")


# ---------- plumbing ----------
def test_events_capture_link_warnings_and_gui_actions(rig):
    clock, bus, board, link, app, client, cmds = rig
    logging.getLogger("rover.link").warning("something odd")
    app.state.gui.control.estop()
    msgs = " | ".join(e["msg"] for e in snap(app)["events"])
    assert "something odd" in msgs and "E-STOP" in msgs


def test_close_detaches_log_handler_and_subscriptions():
    clock, bus = Clock(), Bus()
    n = len(logging.getLogger("rover.link").handlers)
    app = create_app(bus=bus, clock=clock)
    assert len(logging.getLogger("rover.link").handlers) == n + 1
    app.state.gui.close()
    assert len(logging.getLogger("rover.link").handlers) == n
    before = snap(app)["ranges"]["tof_cm"]
    bus.publish("ranges", Ranges(t=clock(), tof_cm=12.0, sonar_cm=None, servo_deg=0.0))
    assert snap(app)["ranges"]["tof_cm"] == before          # no longer listening


def test_gui_logic_imports_only_contracts_and_bus():
    """Modules talk only through the bus: runtime/demo/__main__ may import the link to wire it; the rest may not."""
    for name in ("app.py", "state.py", "control.py"):
        tree = ast.parse((GUI_DIR / name).read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            mods = []
            if isinstance(node, ast.ImportFrom):
                mods = [("." * node.level) + (node.module or "")]
            elif isinstance(node, ast.Import):
                mods = [a.name for a in node.names]
            for m in mods:
                assert not any(x in m for x in ("link", "phone", "vision", "mapping", "behavior", "tuning")), \
                    f"{name} imports {m}"


def test_torch_message_toggles(rig):
    client = rig[5]
    bus = client.app.state.gui.state.bus
    control = client.app.state.gui.control
    control.torch()
    assert bus.latest("torch") is True
    control.torch()
    assert bus.latest("torch") is False


def test_curves_stop_only_the_inner_wheel():
    from rover.gui.control import DIRECTIONS
    l, r = DIRECTIONS["forward-left"]
    assert 0 < l < r == 1


def test_auto_toggles_and_is_refused_while_latched(rig):
    control = rig[5].app.state.gui.control
    assert control.auto()["ok"] and control.state.mode() == "auto"
    control.stop()
    assert control.state.mode() == "manual"
    control.estop()
    assert control.auto()["ok"] is False and control.state.mode() == "estop"


def test_record_button_starts_and_stops_without_touching_the_car(tmp_path):
    from rover.contracts import PhoneState
    from rover.recorder import Recorder
    bus, sent = Bus(), []
    bus.subscribe("command", sent.append)
    bus.publish("mode", "manual")
    rec = Recorder(bus=bus, out_root=str(tmp_path), clock=lambda: 100.0)
    app = create_app(bus=bus, recorder=rec)
    control = app.state.gui.control
    assert control.record()["ok"] is False and not rec.recording       # no phone heading yet
    bus.publish("phone", PhoneState(t=100, heading_deg=0, tilt_deg=None))
    first = control.record()
    assert first["ok"] and rec.recording
    assert control.record()["ok"] and not rec.recording
    second = control.record()                                          # same second: a new folder
    control.record()
    assert first["name"] != second["name"]
    assert "mode,manual" in (tmp_path / first["name"] / "events.csv").read_text()
    assert sent == [] and bus.latest("mode") == "manual"


def test_record_is_refused_without_a_recorder():
    app = create_app(bus=Bus())
    assert app.state.gui.control.record()["ok"] is False
