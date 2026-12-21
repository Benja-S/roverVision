"""python -m tools.latency  -  where does the delay come from? Sends NO motion commands. Close the GUI first.
Times a "ping" round trip with more and more background traffic: none, +heartbeat, +sensor polls (as the GUI does)."""
import argparse
import json
import statistics
import time

from rover.lan import make_transport
from rover.link import TOPIC_CMD, TOPIC_EVT

ECHO_TOPIC = "rover/echo"


def broker_only(transport, count=15):
    """PC -> broker -> PC, the board not involved. Also returns the broker's region (not its full name)."""
    times, sent = [], {}
    def on_message(topic, payload):
        if topic == ECHO_TOPIC and payload in sent:
            times.append((time.time() - sent.pop(payload)) * 1000)
    transport.set_handler(on_message)
    transport.c.subscribe(ECHO_TOPIC, qos=0)
    time.sleep(1.5)
    for i in range(count):
        sent[str(i)] = time.time()
        transport.publish(ECHO_TOPIC, str(i))
        time.sleep(0.3)
    time.sleep(2)
    parts = transport.host.split(".")
    region = ".".join(parts[1:]) if len(parts) > 3 else "local/unknown"
    return count, times, region


STAGES = (("ping only", False, False), ("+ heartbeat 5/s", True, False), ("+ heartbeat + sensors", True, True))


class Probe:
    def __init__(self, transport):
        self.t, self.n, self.pending, self.times, self.health = transport, 0, {}, [], {}
        transport.set_handler(self.on_message)

    def send(self, op, **fields):
        self.n += 1
        if op != "hb":
            self.pending[self.n] = (op, time.time())
        self.t.publish(TOPIC_CMD, json.dumps({"op": op, "id": self.n, **fields}))

    def on_message(self, topic, payload):
        if topic != TOPIC_EVT:
            return
        msg = json.loads(payload)
        op, sent = self.pending.pop(msg.get("id"), (None, None))
        if op == "ping":
            self.times.append((time.time() - sent) * 1000)
            self.health = msg

    def waiting(self, op):
        return any(o == op and time.time() - t < 5 for o, t in list(self.pending.values()))

    def stage(self, seconds, heartbeat, sensors):
        self.pending.clear()
        self.times, sent, next_ = [], 0, {"ping": 0.0, "hb": 0.0, "sensors": 0.0}
        end = time.time() + seconds
        while time.time() < end:
            now = time.time()
            if heartbeat and now >= next_["hb"]:
                next_["hb"] = now + 0.2
                self.send("hb", wd=600)
            if sensors and now >= next_["sensors"] and not self.waiting("sensors"):
                next_["sensors"] = now + 0.25
                self.send("sensors")
            if now >= next_["ping"] and not self.waiting("ping"):
                next_["ping"] = now + 0.5
                sent += 1
                self.send("ping")
            time.sleep(0.01)
        time.sleep(min(3.0, seconds))          # let late replies arrive
        return sent, list(self.times)


def main(argv=None):
    ap = argparse.ArgumentParser(description="round-trip test, no motion")
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--seconds", type=float, default=10.0, help="per stage")
    ap.add_argument("--rover", help="rover address: test the direct LAN link instead of the cloud")
    args = ap.parse_args(argv)
    if args.fake:
        from rover.link_fake import FakeBoard
        transport = FakeBoard(time.time)
    else:
        transport = make_transport(args.rover)
    probe = Probe(transport)
    transport.connect()
    if not args.fake and hasattr(transport, "c"):     # cloud broker only
        time.sleep(3)
        sent, times, region = broker_only(transport)
        result = (f"median {statistics.median(times):6.0f} ms   max {max(times):6.0f} ms" if times else "NO REPLIES")
        print(f"{'PC <-> broker only':24s} {result}   replies {len(times)}/{sent}   broker: {region}")
        transport.set_handler(probe.on_message)
    for name, hb, sensors in STAGES:
        sent, times = probe.stage(args.seconds, hb, sensors)
        result = (f"median {statistics.median(times):6.0f} ms   max {max(times):6.0f} ms" if times else "NO REPLIES")
        print(f"{name:24s} {result}   replies {len(times)}/{sent}")
    h = probe.health
    print("board:", {k: h.get(k) for k in ("rssi", "up", "mq", "wf", "heap", "reset")})
    transport.close()


if __name__ == "__main__":
    main()
