"""Direct PC <-> rover connection over the local network (TCP, one JSON message per line). No cloud broker, so the
round trip is the Wi-Fi's. Same interface as link.MqttTransport. The board stops the motors if this drops.
Not encrypted: the key only keeps others on the network from driving by accident."""
import json
import logging
import os
import re
import socket
import threading
import time

from .link import ROOT, TOPIC_EVT, MqttTransport, load_secrets

log = logging.getLogger("rover.lan")
LAN_PORT = 4210
SILENCE_S = 5.0


def load_key(path=None):
    """$ROVER_KEY, else LAN_KEY or SETUP_AP_PASS from src/secrets.h, else the firmware default."""
    if os.environ.get("ROVER_KEY"):
        return os.environ["ROVER_KEY"]
    path = path or ROOT / "src" / "secrets.h"
    text = path.read_text(encoding="utf-8", errors="replace") if path.is_file() else ""
    for name in ("LAN_KEY", "SETUP_AP_PASS"):
        m = re.search(rf'^\s*#define\s+{name}\s+"([^"]*)"', text, re.M)
        if m:
            return m.group(1)
    return "rover1234"


class TcpTransport:
    def __init__(self, host, key, port=LAN_PORT, retry_s=1.0):
        self.host, self.key, self.port, self.retry_s = host, key, port, retry_s
        self.handler = None
        self._sock = None
        self._lock = threading.Lock()
        self._quit = threading.Event()
        self._up = threading.Event()
        self._thread = None

    @property
    def connected(self):
        return self._sock is not None

    def set_handler(self, fn):
        self.handler = fn

    def connect(self):
        self._thread = threading.Thread(target=self._run, name="rover-lan", daemon=True)
        self._thread.start()
        self._up.wait(3.0)

    def publish(self, topic, payload):
        """Sends now or drops: a late motion command is worse than a lost one."""
        with self._lock:
            if self._sock is None:
                return
            try:
                self._sock.sendall(payload.encode() + b"\n")
            except OSError:
                self._shut(self._sock)

    def close(self):
        self._quit.set()
        with self._lock:
            if self._sock:
                self._shut(self._sock)
        if self._thread:
            self._thread.join(timeout=3)

    @staticmethod
    def _shut(sock):
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass

    def _run(self):
        warned = False
        while not self._quit.is_set():
            try:
                sock = socket.create_connection((socket.gethostbyname(self.host), self.port), timeout=3)
            except OSError as error:
                if not warned:
                    log.warning("cannot reach the rover at %s: %s", self.host, error)
                    warned = True
                self._quit.wait(self.retry_s)
                continue
            warned = False
            try:
                self._session(sock)
            except OSError as error:
                if not self._quit.is_set():
                    log.warning("rover connection lost: %s", error)
            finally:
                with self._lock:
                    self._sock = None
                sock.close()
            self._quit.wait(self.retry_s)

    def _session(self, sock):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.sendall(json.dumps({"op": "auth", "key": self.key}).encode() + b"\n")
        with self._lock:
            self._sock = sock
        self._up.set()
        log.info("connected to the rover over LAN (%s)", self.host)
        sock.settimeout(0.5)
        buf, last = b"", time.time()
        while not self._quit.is_set():
            try:
                data = sock.recv(4096)
            except socket.timeout:
                if time.time() - last > SILENCE_S:
                    raise OSError("no data from the rover")
                continue
            if not data:
                raise OSError("closed by the rover (wrong key?)")
            last = time.time()
            *lines, buf = (buf + data).split(b"\n")
            for line in lines:
                if line and self.handler:
                    try:
                        self.handler(TOPIC_EVT, line.decode(errors="replace"))
                    except Exception:
                        log.exception("handling a rover message failed")


def make_transport(rover=None):
    """Direct LAN if a rover address is given (or $ROVER_HOST), else the cloud broker."""
    rover = rover or os.environ.get("ROVER_HOST")
    return TcpTransport(rover, load_key()) if rover else MqttTransport(load_secrets())
