"""rover/link_fake.py - fake ESP8266 board for link tests and demos (owner: M1).

It is also a transport: Link calls publish("rover/cmd", json) and receives replies through the
handler set with set_handler(fn(topic, payload_str)), exactly as with MQTT.
It mirrors firmware/src/main.cpp (v3 safety additions): watchdog on PC heartbeats, latched
"estop"/"clear", 2000 ms pulse cap, sonar guard on forward moves, ToF in the "sensors" reply.
Nothing here touches hardware. Time comes from the clock passed in; call step(now) to advance."""
import json

MAX_DRIVE_MS = 2000
SCAN_FIRST_MS = 500


class FakeBoard:
    def __init__(self, clock):
        self.clock = clock
        self.handler = None
        self.received = []          # every command dict received (for test asserts)
        self.sent = []              # every message dict sent back
        self.mute = False           # True: ignore everything (board / broker gone)
        # world the sensors see
        self.sonar_cm = -1          # -1 = no echo
        self.tof_mm = -2            # -1 timeout, -2 nothing in range
        self.tof_by_angle = {}      # board servo angle (90 = ahead) -> mm, overrides tof_mm
        self.volts, self.ma = 8.0, 0.0
        self.i2c_addrs = [41, 64]   # what the "i2c" scan finds (ToF, INA219)
        self.wiring = {"lf": "a1", "lb": "a2", "rf": "b1", "rb": "b2"}   # stored in EEPROM on the real board
        self.pin_log = []           # pins pulsed with the "pin" op
        self.heading = 0.0          # simulated gyro, + = left
        self.deg_per_ms = 0.15      # spin rate at 100 %
        self.on_heading = None      # callback(heading) called every step, like a phone stream
        self._boot()

    def _boot(self):
        self.guard_cm = 15
        self.estop = False
        self.armed, self.wd_ms, self.last_hb, self.wd_tripped = False, 600, 0.0, False
        self.motors = (0, 0)
        self.drive_end = 0.0
        self.move_id = None
        self.tank_id = None         # id of the last tank pulse: a new one may replace it
        self.moving_forward = False
        self.scan = None            # (id, angle, due_time)
        self._last_step = None

    # ---------- transport interface ----------
    def set_handler(self, fn):
        self.handler = fn

    def publish(self, topic, payload):
        if self.mute or topic != "rover/cmd":
            return
        msg = json.loads(payload)
        self.received.append(msg)
        self._on_cmd(msg)

    def connect(self):
        self._send({"evt": "hello"})

    def close(self):
        pass

    # ---------- test helpers ----------
    def reboot(self):
        self._boot()
        self._send({"evt": "hello"})

    # ---------- firmware behaviour ----------
    def _send(self, obj):
        if self.mute:
            return
        self.sent.append(obj)
        if self.handler:
            self.handler("rover/evt", json.dumps(obj))

    def _reply(self, id_, ok=True, **extra):
        msg = {"id": id_, "ok": ok}
        msg.update(extra)
        self._send(msg)

    def _busy(self):
        return self.move_id is not None or self.scan is not None

    def _hb_expired(self, now):
        return self.armed and (now - self.last_hb) * 1000 > self.wd_ms

    def _abort(self):
        self.motors = (0, 0)
        self.moving_forward = False
        self.move_id = None
        self.scan = None

    def _tof_at(self, angle):
        return self.tof_by_angle.get(angle, self.tof_mm)

    def _on_cmd(self, m):
        now = self.clock()
        op, id_ = m.get("op", ""), m.get("id", 0)
        if op == "hb":
            self.armed, self.last_hb, self.wd_tripped = True, now, False
            self.wd_ms = max(300, min(2000, int(m.get("wd", self.wd_ms))))
            return                                          # no reply: keeps traffic low
        if op == "stop":
            was = self.move_id
            self._abort()
            if was is not None:
                self._reply(was, False, err="stopped")
            self._reply(id_)
        elif op == "estop":
            was = self.move_id
            self._abort()
            self.estop = True
            if was is not None:
                self._reply(was, False, err="stopped")
            self._reply(id_, estop=True)
        elif op == "clear":
            self.estop = False
            self._reply(id_, estop=False)
        elif op == "wiring":
            if "lf" in m:
                new = [m.get(k) for k in ("lf", "lb", "rf", "rb")]
                if sorted(new) != ["a1", "a2", "b1", "b2"]:
                    return self._reply(id_, False, err="need 4 different pins from a1,a2,b1,b2")
                self.wiring = dict(zip(("lf", "lb", "rf", "rb"), new))
            self._reply(id_, **self.wiring)
        elif op in ("tank", "scan", "pin"):
            if self.estop:
                return self._reply(id_, False, err="estop")
            if self._hb_expired(now):
                return self._reply(id_, False, err="no hb")
            if op == "tank" and self.scan is None and self.move_id is not None and self.move_id == self.tank_id:
                self._reply(self.move_id, done="move")
                self.move_id = None
            if self._busy():
                return self._reply(id_, False, err="busy")
            if op == "pin":
                self.pin_log.append(m.get("pin"))
                self.drive_end = now + min(int(m.get("ms", 600)), MAX_DRIVE_MS) / 1000
                self.move_id = id_
            elif op == "tank":
                self.tank_id = id_
                l, r, ms = int(m.get("l", 0)), int(m.get("r", 0)), int(m.get("ms", 0))
                if ms <= 0 or (l == 0 and r == 0):
                    return self._reply(id_, done="move")
                self.motors = (l, r)
                self.moving_forward = l + r > 0
                self.drive_end = now + min(ms, MAX_DRIVE_MS) / 1000
                self.move_id = id_
            else:
                a = max(0, min(180, int(m.get("from", 90))))
                self.scan = (id_, a, now + SCAN_FIRST_MS / 1000)
        elif op == "sensors":
            extra = dict(cm=self.sonar_cm, ina=True, v=self.volts, ma=self.ma, guard=self.guard_cm)
            if self.scan is None:
                extra["tof"] = self._tof_at(90)
            self._reply(id_, **extra)
        elif op == "guard":
            self.guard_cm = max(0, min(200, int(m.get("cm", self.guard_cm))))
            self._reply(id_, guard=self.guard_cm)
        elif op == "ping":
            self._reply(id_, up=1, tof=41 in self.i2c_addrs)
        elif op == "i2c":
            self._reply(id_, i2c=list(self.i2c_addrs))
        else:
            self._reply(id_, False, err="unknown op")

    def step(self, now):
        dt = 0.0 if self._last_step is None else now - self._last_step
        self._last_step = now
        if self.mute:
            return
        if self._hb_expired(now) and not self.wd_tripped:
            self.wd_tripped = True
            if self._busy():
                self._abort()
            self._send({"evt": "watchdog"})
        l, r = self.motors
        if l == -r and l != 0:                              # spinning in place
            self.heading += (-l / 100) * self.deg_per_ms * dt * 1000
        if self.move_id is not None and self.moving_forward and self.guard_cm > 0 \
                and 0 < self.sonar_cm < self.guard_cm:
            id_ = self.move_id
            self._abort()
            self._reply(id_, done="obstacle", cm=self.sonar_cm)
        if self.move_id is not None and now >= self.drive_end:
            id_ = self.move_id
            self.motors, self.moving_forward, self.move_id = (0, 0), False, None
            self._reply(id_, done="move", ma_peak=0, ma_avg=0)
        if self.scan and now >= self.scan[2]:
            id_, a, _ = self.scan
            self.scan = None
            self._send({"id": id_, "scan": [[a - 90, self._tof_at(a)]]})
        if self.on_heading and self.motors == (0, 0):
            self.on_heading(self.heading)
