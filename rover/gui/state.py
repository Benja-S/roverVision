"""rover/gui/state.py - what the page shows: latest readings from the bus, with ages and staleness.

Subscribes to ranges, metric, mode and settings. Ages use the GUI clock at the moment of receipt
(never the message's own t), so a different clock in the link cannot make readings look fresh.
None means "no echo / nothing in range"; stale=True means "nothing new has arrived recently"."""
import collections
import logging
import threading
import time

from ..contracts import defaults

FORWARD_TOF_DEG = 15   # mirrors rover/link.py: ToF within this angle of ahead counts for the guard
STALE_S = 1.5          # readings older than this are shown as stale
HINT_FRESH_S = 1.0     # the link refuses forward moves without a reading newer than this
LINK_OK_S = 2.0        # link counts as alive if ranges arrived within this time
MAX_EVENTS = 50


class _LogCapture(logging.Handler):
    """Copies WARNING+ records of rover.link into the event list (why a move was refused)."""

    def __init__(self, sink):
        super().__init__(level=logging.WARNING)
        self.sink = sink

    def emit(self, record):
        try:
            self.sink("warn", record.getMessage())
        except Exception:
            pass


class GuiState:
    def __init__(self, bus, clock=time.time):
        self.bus, self.clock = bus, clock
        self._lock = threading.Lock()
        self._ranges = None            # (recv_time, Ranges)
        self._battery = None           # dict v, ma, recv
        self._rtt = None
        self._imu = None               # (recv_time, Imu)
        self._events = collections.deque(maxlen=MAX_EVENTS)
        self._unsubs = [bus.subscribe("ranges", self._on_ranges),
                        bus.subscribe("metric", self._on_metric),
                        bus.subscribe("imu", self._on_imu)]
        self._log = _LogCapture(self.event)
        logging.getLogger("rover.link").addHandler(self._log)
        logging.getLogger("rover.explore").addHandler(self._log)

    def close(self):
        for u in self._unsubs:
            u()
        self._unsubs = []
        logging.getLogger("rover.link").removeHandler(self._log)
        logging.getLogger("rover.explore").removeHandler(self._log)

    # ---------- inputs ----------
    def event(self, level, msg):
        with self._lock:
            self._events.append({"t": self.clock(), "level": level, "msg": str(msg)})

    def _on_ranges(self, r):
        now = self.clock()
        with self._lock:
            self._ranges = (now, r)
            if r.battery_v is not None:
                b = self._battery or {"v": None, "ma": None, "recv": now}
                self._battery = {"v": r.battery_v, "ma": r.current_ma if r.current_ma is not None else b["ma"],
                                 "recv": now}

    def _on_imu(self, m):
        with self._lock:
            self._imu = (self.clock(), m)

    def _on_metric(self, m):
        now = self.clock()
        with self._lock:
            if m.name == "battery_v":
                b = self._battery or {"v": None, "ma": None, "recv": now}
                self._battery = {"v": m.value, "ma": b["ma"], "recv": now}
            elif m.name == "link_rtt_ms":
                self._rtt = m.value

    # ---------- output ----------
    def _guard(self):
        s = self.bus.latest("settings") or {}
        try:
            return float(s.get("guard", defaults()["guard"]))
        except (TypeError, ValueError):
            return float(defaults()["guard"])

    def mode(self):
        return self.bus.latest("mode") or "manual"

    def snapshot(self):
        now = self.clock()
        guard = self._guard()
        with self._lock:
            rng, bat, rtt = self._ranges, self._battery, self._rtt
            events = list(self._events)
            imu = self._imu
        fresh = imu is not None and now - imu[0] <= STALE_S
        motion = {"accel": imu[1].accel if fresh else None, "gyro": imu[1].gyro if fresh else None}
        ranges = {"tof_cm": None, "sonar_cm": None, "servo_deg": None, "age_s": None, "stale": True}
        hint = "no fresh range readings"
        link_ok = False
        if rng is not None:
            recv, r = rng
            age = now - recv
            ranges = {"tof_cm": r.tof_cm, "sonar_cm": r.sonar_cm, "servo_deg": r.servo_deg,
                      "age_s": round(age, 3), "stale": age > STALE_S}
            link_ok = age <= LINK_OK_S
            hint = None
            if age > HINT_FRESH_S:
                hint = "no fresh range readings"
            elif r.sonar_cm is not None and r.sonar_cm < guard:
                hint = f"sonar {r.sonar_cm:.0f} cm < guard {guard:.0f} cm"
            elif r.tof_cm is not None and abs(r.servo_deg) <= FORWARD_TOF_DEG and r.tof_cm < guard:
                hint = f"tof {r.tof_cm:.0f} cm < guard {guard:.0f} cm"
        battery = {"v": None, "ma": None, "age_s": None, "stale": True}
        if bat is not None:
            age = now - bat["recv"]
            battery = {"v": bat["v"], "ma": bat["ma"], "age_s": round(age, 3), "stale": age > STALE_S}
        mode = self.mode()
        return {"type": "state", "t": now, "mode": mode, "estop": mode == "estop",
                "ranges": ranges, "battery": battery, "imu": motion, "torch": bool(self.bus.latest("torch")),
                "link": {"ok": link_ok, "rtt_ms": rtt},
                "guard_cm": guard, "forward_hint": hint, "events": events[-20:]}
