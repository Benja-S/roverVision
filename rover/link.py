"""rover/link.py - M1 link + safety: the only module that talks to the ESP8266.

bus "command" / "mode" / "settings"  ->  Link  ->  rover/cmd (JSON, see firmware/src/main.cpp)
rover/evt replies                    ->  Link  ->  bus "ranges" / "metric"

Safety done here:
  * heartbeat {"op":"hb","wd":watchdog_ms} every heartbeat_ms; the board stops if it goes quiet
  * hard guard: a forward tank (left+right > 0, arcs included) is refused when sonar or the
    straight-ahead ToF is below `guard`, or when there is no fresh sensor reading at all
  * e-stop latch: mode "estop" sends stop + estop and refuses every motion until mode "manual"
    ("Clear" in the GUI); re-sent if the board reboots while latched
  * pulses are clamped to pulse_ms (and the board caps at 2000 ms itself)

Run:  python -m rover.link --fake      demo with the fake board (prints ranges, moves nothing)
      python -m rover.link             real board via secrets.json; only heartbeats and sensor polls
"""
import argparse
import itertools
import json
import logging
import os
import re
import threading
import time
from pathlib import Path

from .bus import bus as shared_bus
from .contracts import Metric, Ranges, clamp, defaults

log = logging.getLogger("rover.link")

TOPIC_CMD, TOPIC_EVT, TOPIC_HB, TOPIC_STATUS = "rover/cmd", "rover/evt", "rover/hb", "rover/status"
POLL_S = 0.25            # "sensors" request period
SILENT_S = 1.5           # say so in the terminal when no sensor reply came for this long
POLL_RETRY_S = 1.0       # re-ask even if the last poll got no answer
FRESH_S = 1.0            # older readings do not count for the guard
FORWARD_TOF_DEG = 15     # ToF readings within this angle of straight ahead feed the guard
# closed-loop turn (needs the phone gyro on topic "phone")
TURN_MIN_MS, TURN_MAX_MS = 60, 400
TURN_RATE0 = 0.1         # initial guess, deg per ms at the set power; learned from each pulse
TURN_GAIN = 0.8          # aim short of the target to avoid oscillating around it
TURN_MAX_PULSES = 15
PHONE_STALE_S = 2.0


ROOT = Path(__file__).resolve().parent.parent       # project folder (holds rover/ and src/)
SECRETS_SEARCH = [ROOT / "secrets.json", ROOT / "src" / "secrets.h", ROOT / "firmware" / "src" / "secrets.h"]


def _parse_secrets_h(text):
    """Reads MQTT_HOST/USER/PASS (and MQTT_PORT if present) from the firmware's secrets.h.
    Accepts both `#define MQTT_HOST "x"` and `const char* MQTT_HOST = "x";`."""
    s = {}
    for name in ("MQTT_HOST", "MQTT_USER", "MQTT_PASS"):
        m = re.search(rf'\b{name}\b[^"\n]*"([^"]*)"', text)
        if m:
            s[name.lower()] = m.group(1)
    m = re.search(r'\bMQTT_PORT\b\D*?(\d+)', text)
    if m:
        s["mqtt_port"] = int(m.group(1))
    return s


def load_secrets(path=None):
    """MQTT credentials, never logged. Uses, in order: `path`, $ROVER_SECRETS, secrets.json in the
    project folder ({"mqtt_host","mqtt_user","mqtt_pass","mqtt_port"?}), then the firmware's src/secrets.h."""
    if path is None and os.environ.get("ROVER_SECRETS"):
        path = os.environ["ROVER_SECRETS"]
    candidates = [Path(path)] if path else SECRETS_SEARCH
    found = next((p for p in candidates if p.is_file()), None)
    if found is None:
        raise FileNotFoundError("no MQTT secrets found; looked for: " + ", ".join(str(p) for p in candidates))
    text = found.read_text(encoding="utf-8", errors="replace")
    s = json.loads(text) if found.suffix == ".json" else _parse_secrets_h(text)
    missing = [k for k in ("mqtt_host", "mqtt_user", "mqtt_pass") if not s.get(k)]
    if missing:
        raise ValueError(f"{found.name} is missing {missing}")
    log.info("loaded MQTT settings from %s", found.name)
    return s


def _wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


class MqttTransport:
    """paho-mqtt over TLS to HiveMQ Cloud, same interface as FakeBoard (publish / set_handler)."""

    def __init__(self, secrets):
        import paho.mqtt.client as mqtt
        try:
            self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="rover-pc-link")
        except AttributeError:                      # paho < 2
            self.c = mqtt.Client(client_id="rover-pc-link")
        self.c.username_pw_set(secrets["mqtt_user"], secrets["mqtt_pass"])
        self.c.tls_set()
        self.host, self.port = secrets["mqtt_host"], int(secrets.get("mqtt_port", 8883))
        self.handler = None
        self.c.on_connect = self._on_connect
        self.c.on_message = lambda c, u, m: self.handler and self.handler(m.topic, m.payload.decode(errors="replace"))
        self.c.on_disconnect = lambda *a: log.warning("MQTT disconnected")

    def _on_connect(self, c, userdata, flags, rc, *rest):
        log.info("MQTT connected (rc=%s)", rc)
        for t in (TOPIC_EVT, TOPIC_HB, TOPIC_STATUS):
            c.subscribe(t, qos=0)

    def set_handler(self, fn):
        self.handler = fn

    def connect(self):
        self.c.connect_async(self.host, self.port, keepalive=15)
        self.c.loop_start()

    def publish(self, topic, payload):
        self.c.publish(topic, payload, qos=0)

    def close(self):
        self.c.loop_stop()
        self.c.disconnect()


class Link:
    def __init__(self, transport, bus=None, clock=time.time):
        self.t = transport
        self.bus = bus or shared_bus
        self.clock = clock
        self.lock = threading.RLock()
        self.settings = defaults()
        self.estop_latched = False
        self.paused = False             # tests: simulate a hung PC program
        self.turn_state = None
        self._ids = itertools.count(1)
        self._pending = {}              # id -> (op, sent_time)
        self._next_hb = self._next_poll = 0.0
        self._poll_outstanding = None
        self._sonar = None              # (t, cm or None)
        self._reply_t, self._silent = None, False   # last sensors reply, and whether its absence was logged
        self._tof_fwd = None            # (t, cm or None), only straight-ahead readings
        self._servo_deg = {}            # scan id -> servo_deg asked for
        self._unsubs = []
        self._thread = None
        self._running = False

    # ---------- lifecycle ----------
    def start(self):
        latest = self.bus.latest("settings")
        if latest:
            self._on_settings(latest, send=False)
        self.t.set_handler(self._on_board)
        self._unsubs = [self.bus.subscribe("command", self._on_command),
                        self.bus.subscribe("mode", self._on_mode),
                        self.bus.subscribe("settings", self._on_settings)]
        self.t.connect()
        self._send("guard", cm=int(self.settings["guard"]))

    def start_thread(self, period_s=0.02):
        self._running = True
        def loop():
            while self._running:
                try:
                    self.step()
                except Exception:
                    log.exception("link step failed")
                time.sleep(period_s)
        self._thread = threading.Thread(target=loop, name="rover-link", daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        self._send("stop")
        for u in self._unsubs:
            u()
        if self._thread:
            self._thread.join(timeout=1)
        self.t.close()

    # ---------- sending ----------
    def _send(self, op, **fields):
        id_ = next(self._ids)
        msg = {"op": op, "id": id_, **fields}
        if op != "hb":
            self._pending[id_] = (op, self.clock())
            if len(self._pending) > 200:                    # replies lost: forget the oldest
                self._pending.pop(next(iter(self._pending)))
        self.t.publish(TOPIC_CMD, json.dumps(msg))
        return id_

    def _metric(self, name, value):
        self.bus.publish("metric", Metric(t=self.clock(), name=name, value=float(value)))

    # ---------- periodic work ----------
    def step(self, now=None):
        if self.paused:
            return
        now = self.clock() if now is None else now
        with self.lock:
            if now >= self._next_hb:
                self._next_hb = now + self.settings["heartbeat_ms"] / 1000
                self._send("hb", wd=int(self.settings["watchdog_ms"]))
            if now >= self._next_poll and (self._poll_outstanding is None
                                           or now - self._poll_outstanding >= POLL_RETRY_S):
                self._next_poll = now + POLL_S
                self._poll_outstanding = now
                self._send("sensors")
            if self._reply_t is not None and not self._silent and now - self._reply_t > SILENT_S:
                self._silent = True
                log.warning("board stopped answering sensor requests (%.1f s, connected=%s)",
                            now - self._reply_t, getattr(self.t, "connected", "?"))
            self._step_turn(now)

    # ---------- guard ----------
    def _fresh(self, reading, now):
        return reading is not None and now - reading[0] <= FRESH_S

    def guard_reason(self, now=None):
        """Why a forward move must be refused right now, or None if it is allowed."""
        now = self.clock() if now is None else now
        g = self.settings["guard"]
        if not self._fresh(self._sonar, now) and not self._fresh(self._tof_fwd, now):
            return "no fresh range readings"
        for name, r in (("sonar", self._sonar), ("tof", self._tof_fwd)):
            if self._fresh(r, now) and r[1] is not None and r[1] < g:
                return f"{name} {r[1]:.0f} cm < guard {g:.0f} cm"
        return None

    # ---------- bus callbacks ----------
    def _on_settings(self, s, send=True):
        with self.lock:
            old_guard = self.settings["guard"]
            for k, v in s.items():
                if k in self.settings:
                    try:
                        self.settings[k] = clamp(k, float(v))
                    except (TypeError, ValueError):
                        log.warning("ignoring bad setting %s", k)
            if send and self.settings["guard"] != old_guard:
                self._send("guard", cm=int(self.settings["guard"]))

    def _on_mode(self, mode):
        with self.lock:
            if mode == "estop":
                self.turn_state = None
                self.estop_latched = True
                self._send("stop")
                self._send("estop")
                log.warning("E-STOP latched")
            elif mode == "manual" and self.estop_latched:
                self.estop_latched = False
                self._send("clear")
                log.warning("E-STOP cleared")

    def _on_command(self, c):
        with self.lock:
            if c.kind == "stop":
                self.turn_state = None
                self._send("stop")
                return
            if self.estop_latched:
                log.warning("refused %s: e-stop latched", c.kind)
                return
            if c.kind == "tank":
                self.turn_state = None
                self._tank(int(c.left_pct), int(c.right_pct), int(c.ms))
            elif c.kind == "turn":
                self._start_turn(float(c.deg))
            elif c.kind == "servo":
                deg = max(-90.0, min(90.0, float(c.deg)))
                a = int(round(90 + deg))                    # board: 90 = ahead, >90 = left
                id_ = self._send("scan", **{"from": a, "to": a, "step": 5})
                self._servo_deg[id_] = a - 90
            else:
                log.warning("unknown command kind %r", c.kind)

    def _tank(self, l, r, ms):
        l, r = max(-100, min(100, l)), max(-100, min(100, r))
        ms = min(ms, int(self.settings["pulse_ms"]))
        if ms <= 0 or (l == 0 and r == 0):
            return None
        if l + r > 0:
            why = self.guard_reason()
            if why:
                log.warning("refused forward tank: %s", why)
                return None
        return self._send("tank", l=l, r=r, ms=ms)

    # ---------- closed-loop turn ----------
    def _phone(self, now):
        p = self.bus.latest("phone")
        if p is None or now - p.t > PHONE_STALE_S:
            return None
        return p

    def _start_turn(self, deg):
        now = self.clock()
        p = self._phone(now)
        if p is None:
            log.warning("refused turn: no recent phone heading")
            return
        self.turn_state = {"target": p.heading_deg + deg, "pulses": 0, "rate": TURN_RATE0,
                           "wait_id": None, "next": now, "last": None}

    def _step_turn(self, now):
        s = self.turn_state
        if s is None or s["wait_id"] is not None or now < s["next"]:
            return
        p = self._phone(now)
        if p is None or (s["last"] and p.t < s["last"]["end"]):
            if p is None:
                log.warning("turn aborted: phone heading lost")
                self.turn_state = None
            return                                          # wait for a reading taken after the pulse
        if s["last"]:                                       # learn deg per ms from the last pulse
            moved = abs(_wrap(p.heading_deg - s["last"]["h0"]))
            if moved > 1.0:
                s["rate"] = 0.5 * s["rate"] + 0.5 * moved / s["last"]["ms"]
        err = _wrap(s["target"] - p.heading_deg)
        if abs(err) <= self.settings["hold_deg"] or s["pulses"] >= TURN_MAX_PULSES:
            if abs(err) > self.settings["hold_deg"]:
                log.warning("turn gave up, error %.1f deg", err)
            self._metric("heading_err_deg", err)
            self.turn_state = None
            return
        hi = min(TURN_MAX_MS, int(self.settings["pulse_ms"]))
        ms = int(max(TURN_MIN_MS, min(hi, TURN_GAIN * abs(err) / s["rate"])))
        pl, pr = int(self.settings["left_pct"]), int(self.settings["right_pct"])
        l, r = (-pl, pr) if err > 0 else (pl, -pr)         # + = left: left wheel back
        id_ = self._send("tank", l=l, r=r, ms=ms)
        s.update(wait_id=id_, pulses=s["pulses"] + 1, last={"h0": p.heading_deg, "ms": ms, "end": None})

    def _turn_reply(self, msg):
        s = self.turn_state
        if s is None or msg.get("id") != s["wait_id"]:
            return
        if not msg.get("ok", False):
            log.warning("turn aborted: board said %s", msg.get("err"))
            self.turn_state = None
            return
        now = self.clock()
        s["wait_id"] = None
        s["last"]["end"] = now
        s["next"] = now + self.settings["settle_s"]

    # ---------- board messages ----------
    def _on_board(self, topic, payload):
        if topic == TOPIC_STATUS:
            log.info("board status: %s", payload)
            return
        if topic == TOPIC_HB:
            return
        try:
            msg = json.loads(payload)
        except ValueError:
            log.warning("bad JSON from board")
            return
        with self.lock:
            now = self.clock()
            evt = msg.get("evt")
            if evt == "hello":
                log.info("board online")
                self._send("guard", cm=int(self.settings["guard"]))
                if self.estop_latched:
                    self._send("estop")
                return
            if evt == "watchdog":
                log.warning("board watchdog fired: motors stopped")
                return
            id_ = msg.get("id")
            op, sent = self._pending.pop(id_, (None, None))
            if op == "sensors":
                self._on_sensors(msg, now, sent)
            elif "scan" in msg:
                self._on_scan(msg, now)
            if msg.get("done") == "obstacle":
                log.warning("board guard stopped a move at %s cm", msg.get("cm"))
            if not msg.get("ok", True) and msg.get("err") not in (None, "stopped"):
                log.warning("board refused %s: %s", op, msg.get("err"))
            self._turn_reply(msg)

    def _on_sensors(self, msg, now, sent):
        self._poll_outstanding = None
        if self._silent:
            log.warning("board answering again after %.1f s", now - self._reply_t)
        self._reply_t, self._silent = now, False
        if sent is not None:
            self._metric("link_rtt_ms", (now - sent) * 1000)
        cm = msg.get("cm", -1)
        sonar = float(cm) if isinstance(cm, (int, float)) and cm > 0 else None
        self._sonar = (now, sonar)
        tof = None
        if "tof" in msg:
            mm = msg["tof"]
            tof = mm / 10.0 if isinstance(mm, (int, float)) and mm >= 0 else None
            self._tof_fwd = (now, tof)
        volts = msg.get("v") if msg.get("ina") else None
        ma = msg.get("ma") if msg.get("ina") else None
        if volts is not None:
            self._metric("battery_v", volts)
        self.bus.publish("ranges", Ranges(t=now, tof_cm=tof, sonar_cm=sonar, servo_deg=0.0,
                                          battery_v=volts, current_ma=ma))

    def _on_scan(self, msg, now):
        self._servo_deg.pop(msg.get("id"), None)
        sonar = self._sonar[1] if self._fresh(self._sonar, now) else None
        for ang, mm in msg.get("scan", []):
            tof = mm / 10.0 if mm >= 0 else None
            if abs(ang) <= FORWARD_TOF_DEG:
                self._tof_fwd = (now, tof)
            self.bus.publish("ranges", Ranges(t=now, tof_cm=tof, sonar_cm=sonar, servo_deg=float(ang)))


def main():
    ap = argparse.ArgumentParser(description="rover link (never moves the rover by itself)")
    ap.add_argument("--fake", action="store_true", help="use the fake board")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    if a.fake:
        from .link_fake import FakeBoard
        board = FakeBoard(time.time)
        board.sonar_cm, board.tof_mm = 80, 350
        transport = board
    else:
        transport = MqttTransport(load_secrets())
    link = Link(transport)
    shared_bus.subscribe("ranges", lambda r: print(f"ranges tof={r.tof_cm} sonar={r.sonar_cm} "
                                                   f"servo={r.servo_deg} v={r.battery_v}"))
    link.start()
    link.start_thread()
    end = time.time() + a.seconds
    while time.time() < end:
        if a.fake:
            board.step(time.time())
        time.sleep(0.05)
    link.stop()


if __name__ == "__main__":
    main()
