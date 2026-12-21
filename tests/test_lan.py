"""Direct LAN transport against a tiny TCP server wrapping FakeBoard (mirrors the firmware's auth + lines)."""
import json
import socket
import threading
import time

from rover.lan import TcpTransport, load_key
from rover.link_fake import FakeBoard


class Server:
    def __init__(self, key="k3y-12345"):
        self.key, self.conns = key, []
        self.s = socket.create_server(("127.0.0.1", 0))
        self.port = self.s.getsockname()[1]
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                c, _ = self.s.accept()
            except OSError:
                return
            threading.Thread(target=self.serve, args=(c,), daemon=True).start()

    def serve(self, c):
        f = c.makefile("rb")
        if json.loads(f.readline() or b"{}").get("key") != self.key:
            c.close()
            return
        self.conns.append(c)
        board = FakeBoard(time.time)
        board.set_handler(lambda topic, p: topic.endswith("evt") and c.sendall(p.encode() + b"\n"))
        try:
            for line in f:
                board.publish("rover/cmd", line.decode())
        except OSError:
            pass


def wait(cond, s=4.0):
    end = time.time() + s
    while not cond() and time.time() < end:
        time.sleep(0.02)
    return cond()


def open_link(server, key):
    got = []
    t = TcpTransport("127.0.0.1", key, port=server.port, retry_s=0.1)
    t.set_handler(lambda topic, p: got.append(json.loads(p)))
    t.connect()
    return t, got


def test_round_trip_and_reconnect():
    server = Server()
    t, got = open_link(server, server.key)
    try:
        t.publish("rover/cmd", json.dumps({"op": "ping", "id": 7}))
        assert wait(lambda: any(m.get("id") == 7 for m in got))
        server.conns[0].shutdown(socket.SHUT_RDWR)
        assert wait(lambda: len(server.conns) == 2 and t.connected)
    finally:
        t.close()


def test_wrong_key_gets_nothing():
    server = Server()
    t, got = open_link(server, "wrong")
    time.sleep(0.4)
    t.publish("rover/cmd", json.dumps({"op": "ping", "id": 1}))
    time.sleep(0.2)
    t.close()
    assert not got and not server.conns


def test_key_comes_from_secrets_and_ignores_comments(tmp_path, monkeypatch):
    monkeypatch.delenv("ROVER_KEY", raising=False)
    f = tmp_path / "secrets.h"
    f.write_text('// #define SETUP_AP_PASS "commented"\n')
    assert load_key(f) == "rover1234"
    f.write_text('#define SETUP_AP_PASS "apapapap"\n#define LAN_KEY "lanlanlan"\n')
    assert load_key(f) == "lanlanlan"
