"""python -m rover.gui.demo  -  the GUI on rover.link_fake.FakeBoard. Nothing real moves.

A small simulated world makes the readings live: a wall 120 cm ahead. Driving forward brings it
closer (the link's guard then refuses forward moves), reversing moves it away. The battery drains
slowly. All FakeBoard access happens in ONE thread (commands are queued to it), because FakeBoard
has no locking."""
import queue
import threading
import time

from ..link import Link
from ..link_fake import FakeBoard
from .runtime import parse_args, serve, setup_logging

SPEED_CM_S = 40.0          # at 100 % power
WALL_START_CM = 120.0


class SimTransport:
    """Link-facing side of the fake board: publish() only queues; the sim thread delivers."""

    def __init__(self, board):
        self.board, self.q = board, queue.Queue()

    def set_handler(self, fn):
        self.board.set_handler(fn)

    def connect(self):
        self.board.connect()             # called from link.start(), before the sim thread exists

    def publish(self, topic, payload):
        self.q.put((topic, payload))

    def close(self):
        pass


def run_world(board, transport, link, stop, t0):
    wall, last = WALL_START_CM, time.time()
    while not stop.is_set():
        now = time.time()
        dt, last = now - last, now
        while True:
            try:
                board.publish(*transport.q.get_nowait())
            except queue.Empty:
                break
        l, r = board.motors
        wall = max(5.0, min(250.0, wall - ((l + r) / 200.0) * SPEED_CM_S * dt))
        board.sonar_cm = int(wall)
        board.tof_mm = int((wall + 12) * 10) if wall <= 60 else -2      # near-field only, reads ~12 cm far
        board.volts = max(6.8, 8.4 - 0.002 * (now - t0))
        board.ma = 500.0 if (l or r) else 120.0
        board.step(now)
        link.step(now)
        time.sleep(0.02)


def main():
    args = parse_args("rover GUI demo on the fake board")
    setup_logging()
    board = FakeBoard(time.time)
    transport = SimTransport(board)
    link = Link(transport)
    link.start()
    stop = threading.Event()
    sim = threading.Thread(target=run_world, args=(board, transport, link, stop, time.time()),
                           name="rover-sim", daemon=True)
    sim.start()
    try:
        serve(args)
    finally:
        stop.set()
        sim.join(timeout=1)
        link.stop()


if __name__ == "__main__":
    main()
