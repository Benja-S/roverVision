"""tests/bench_safety.py - hardware bench test for the rover board. WHEELS MUST BE OFF THE GROUND.

    python -m tests.bench_safety              # real board over MQTT (stop python -m rover.link first!)
    python -m tests.bench_safety --guard      # also test the sonar guard (you put a hand in front)
    python -m tests.bench_safety --fake       # dry run against the fake board, no hardware

Checks: 1 I2C devices  2 sensors  3 heartbeat watchdog  4 latched e-stop  5 (optional) sonar guard.
Only pivot pulses (left wheel back, right wheel forward) at low power are used, except in the guard test.
Always ends with stop."""
import argparse
import json
import sys
import time

from rover.link import MqttTransport, load_secrets

RESULTS = []


class Rig:
    def __init__(self, transport, board=None):
        self.t, self.board = transport, board
        self.msgs = []                  # (time, dict) from rover/evt
        self._id = 1000
        self.t.set_handler(self._on_msg)

    def _on_msg(self, topic, payload):
        if topic != "rover/evt":
            return
        try:
            self.msgs.append((time.time(), json.loads(payload)))
        except ValueError:
            pass

    def send(self, op, **kw):
        self._id += 1
        self.t.publish("rover/cmd", json.dumps({"op": op, "id": self._id, **kw}))
        return self._id

    def hb(self):
        self.t.publish("rover/cmd", json.dumps({"op": "hb", "wd": 600}))

    def pump(self, seconds, hb=True):
        end, next_hb = time.time() + seconds, 0.0
        while time.time() < end:
            now = time.time()
            if hb and now >= next_hb:
                self.hb()
                next_hb = now + 0.2
            if self.board:
                self.board.step(now)
            time.sleep(0.02)

    def replies(self, id_):
        return [m for _, m in self.msgs if m.get("id") == id_]

    def ask(self, op, timeout=3.0, **kw):
        id_ = self.send(op, **kw)
        end = time.time() + timeout
        while time.time() < end and not self.replies(id_):
            self.pump(0.05)
        r = self.replies(id_)
        return r[0] if r else None

    def wait_for(self, pred, timeout):
        start, seen = time.time(), len(self.msgs)
        while time.time() - start < timeout:
            self.pump(0.02, hb=False)
            for t, m in self.msgs[seen:]:
                if pred(m):
                    return t
            seen = len(self.msgs)
        return None


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


def run(rig, power, guard_test):
    print("Waiting for board...")
    rig.pump(3.0)
    ping = rig.ask("ping")
    print("ping:", ping)
    if ping is None:
        print("No reply from the board: is it online? Is python -m rover.link stopped?")
        return

    # 1 + 2: sensors
    r = rig.ask("i2c")
    addrs = (r or {}).get("i2c", [])
    check("I2C devices 41 (ToF) and 64 (INA219) present", 41 in addrs and 64 in addrs, f"found {addrs}")
    s = rig.ask("sensors")
    print("sensors:", s)
    if s:
        check("ToF answers", s.get("tof", -1) >= -2 and s.get("tof") != -1, f"tof={s.get('tof')} (-1 = sensor missing/timeout, -2 = nothing in range)")
        check("INA219 answers", bool(s.get("ina")), f"v={s.get('v')} ma={s.get('ma')}")
        check("sonar replies", "cm" in s, f"cm={s.get('cm')} (-1 = no echo, normal if nothing within ~4 m)")

    # 3: watchdog
    print(f"\nWATCHDOG: wheels will pivot at {power} % for up to 2 s, then heartbeats stop. WATCH THE WHEELS.")
    rig.pump(1.0)
    rig.send("tank", l=-power, r=power, ms=2000)
    rig.pump(0.5)
    t_last_hb = time.time()
    rig.hb()
    t_wd = rig.wait_for(lambda m: m.get("evt") == "watchdog", 2.5)
    dt = None if t_wd is None else t_wd - t_last_hb
    check("watchdog fired after heartbeats stopped", dt is not None and 0.4 <= dt <= 1.5,
          "no event" if dt is None else f"{dt:.2f} s after last heartbeat, set to 0.6 s")
    r = rig.ask("tank", l=-power, r=power, ms=200)
    check("motion refused without heartbeat", r is not None and r.get("err") == "no hb", f"reply {r}")
    rig.pump(1.0)                                       # heartbeats resume
    r = rig.ask("tank", l=-power, r=power, ms=200)
    check("motion allowed again after heartbeats resume", r is not None and r.get("ok") is not False, f"reply {r}")
    rig.pump(0.6)

    # 4: e-stop
    print("\nE-STOP")
    r = rig.ask("estop")
    check("estop accepted", r is not None and r.get("ok"), f"reply {r}")
    r = rig.ask("tank", l=-power, r=power, ms=200)
    check("motion refused while latched", r is not None and r.get("err") == "estop", f"reply {r}")
    rig.ask("clear")
    r = rig.ask("tank", l=-power, r=power, ms=200)
    check("motion allowed after clear", r is not None and r.get("ok") is not False, f"reply {r}")
    rig.pump(0.6)

    # 5: sonar guard
    if guard_test:
        if rig.board:
            rig.board.sonar_cm = 8
        else:
            input("\nGUARD: put your hand about 8 cm in front of the sonar and press Enter... ")
        rig.pump(1.0)
        id_ = rig.send("tank", l=power, r=power, ms=1500)
        rig.pump(2.0)
        done = [m for m in rig.replies(id_) if m.get("done") == "obstacle"]
        check("board guard stopped a forward move", bool(done), f"replies {rig.replies(id_)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--guard", action="store_true")
    ap.add_argument("--power", type=int, default=40)
    a = ap.parse_args()
    board = None
    if a.fake:
        from rover.link_fake import FakeBoard
        board = transport = FakeBoard(time.time)
    else:
        transport = MqttTransport(load_secrets())
    rig = Rig(transport, board)
    transport.connect()
    try:
        run(rig, a.power, a.guard)
    finally:
        rig.send("stop")
        rig.pump(0.3, hb=False)
        transport.close()
    print(f"\n{sum(RESULTS)}/{len(RESULTS)} checks passed")
    sys.exit(0 if all(RESULTS) else 1)


if __name__ == "__main__":
    main()
