"""tools/wiring.py - show or fix which L298N input drives which wheel direction (stored in the ESP's EEPROM).

    python -m tools.wiring                     show what is stored
    python -m tools.wiring --identify          WHEELS OFF THE GROUND: pulses each input, you say what moved, it stores the result
    python -m tools.wiring --flip-all          both wheels run backward -> swap forward/back on both
    python -m tools.wiring --swap-sides        left and right motors are swapped
    python -m tools.wiring --set a1 a2 b1 b2   set lf lb rf rb by hand (each one of a1 a2 b1 b2, all different)

lf/lb = left wheel forward/backward input, rf/rb = right wheel forward/backward input ("left" = left when
the rover faces the way the ToF/camera points). Stop python -m rover.link first (same MQTT client id).
 no phone or gyro needed."""
import argparse
import json
import sys
import time

from rover.link import MqttTransport, load_secrets

PINS = ("a1", "a2", "b1", "b2")
ROLES = ("lf", "lb", "rf", "rb")
PIN_WIRES = {"a1": "D1 -> L298N IN1", "a2": "D2 -> L298N IN2", "b1": "D5 -> L298N IN3", "b2": "D6 -> L298N IN4"}


def flip_all(cur):
    return {"lf": cur["lb"], "lb": cur["lf"], "rf": cur["rb"], "rb": cur["rf"]}


def swap_sides(cur):
    return {"lf": cur["rf"], "lb": cur["rb"], "rf": cur["lf"], "rb": cur["lb"]}


def from_answers(answers):
    """answers: {pin: role observed}. Returns {role: pin}, or None unless the four roles are all different."""
    if sorted(answers.values()) != sorted(ROLES):
        return None
    return {role: pin for pin, role in answers.items()}


class Conn:
    """Sends commands and keeps the PC heartbeat going while it waits (the board may be armed)."""

    def __init__(self, transport, board=None):
        self.t, self.board, self.msgs, self._id = transport, board, [], 0
        self.t.set_handler(self._on_msg)

    def _on_msg(self, topic, payload):
        if topic == "rover/evt":
            try:
                self.msgs.append(json.loads(payload))
            except ValueError:
                pass

    def pump(self, seconds):
        end, next_hb = time.time() + seconds, 0.0
        while time.time() < end:
            now = time.time()
            if now >= next_hb:
                self.t.publish("rover/cmd", json.dumps({"op": "hb", "wd": 600}))
                next_hb = now + 0.2
            if self.board:
                self.board.step(now)
            time.sleep(0.02)

    def ask(self, op, timeout=3.0, **kw):
        """Last reply for this command, waiting for 'done' / an error if the board is going to send one."""
        self._id += 1
        id_ = self._id
        # Fresh heartbeat first: the board may be armed by an earlier program, and no heartbeat is sent
        # while we wait for the user to press Enter, so it would refuse the command ("no hb").
        self.t.publish("rover/cmd", json.dumps({"op": "hb", "wd": 600}))
        self.t.publish("rover/cmd", json.dumps({"op": op, "id": id_, **kw}))
        end, r = time.time() + timeout, []
        while time.time() < end:
            self.pump(0.05)
            r = [m for m in self.msgs if m.get("id") == id_]
            if r and (r[-1].get("ok") is False or "done" in r[-1] or op != "pin"):
                break
        return r[-1] if r else None


def show(conn):
    r = conn.ask("wiring")
    if not r or not r.get("ok"):
        raise SystemExit(f"no wiring reply: {r}")
    cur = {k: r[k] for k in ROLES}
    print("stored in the ESP:", cur)
    print("lf/lb = left wheel forward/backward input, rf/rb = right wheel forward/backward input")
    return cur


def store(conn, new):
    r = conn.ask("wiring", **new)
    if not r or not r.get("ok"):
        raise SystemExit(f"board refused: {r}")
    print("stored:", {k: r[k] for k in ROLES})


def identify(conn, input_fn=input, power=60, ms=700):
    print("WHEELS OFF THE GROUND. Each input is pulsed alone; say which wheel moved and which way.")
    print("Answers: lf (left forward), lb (left backward), rf, rb, or n (nothing moved).")
    answers = {}
    for pin in PINS:
        input_fn(f"\nPress Enter to pulse {pin} ({PIN_WIRES[pin]})... ")
        r = conn.ask("pin", timeout=ms / 1000 + 3, pin=pin, pct=power, ms=ms)
        if r is None or r.get("ok") is False:
            raise SystemExit(f"board refused the pulse: {r}")
        while True:
            a = input_fn(f"  {pin}: which wheel/direction moved? [lf/lb/rf/rb/n] ").strip().lower()
            if a in ROLES + ("n",):
                break
        if a == "n":
            raise SystemExit(f"{pin} moved nothing: check that wire/solder joint, then run again. Nothing stored.")
        answers[pin] = a
    new = from_answers(answers)
    if new is None:
        raise SystemExit(f"two inputs gave the same wheel/direction {answers}: check the wiring. Nothing stored.")
    store(conn, new)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--identify", action="store_true")
    g.add_argument("--flip-all", action="store_true")
    g.add_argument("--swap-sides", action="store_true")
    g.add_argument("--set", nargs=4, metavar=("LF", "LB", "RF", "RB"), choices=PINS)
    ap.add_argument("--power", type=int, default=60)
    a = ap.parse_args()
    t = MqttTransport(load_secrets())
    conn = Conn(t)
    t.connect()
    conn.pump(2.0)
    try:
        if a.identify:
            identify(conn, power=a.power)
        elif a.flip_all:
            store(conn, flip_all(show(conn)))
        elif a.swap_sides:
            store(conn, swap_sides(show(conn)))
        elif a.set:
            store(conn, dict(zip(ROLES, a.set)))
        else:
            show(conn)
    finally:
        conn.ask("stop")
        t.close()


if __name__ == "__main__":
    main()
