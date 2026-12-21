"""python -m rover --ip <phone> [--record]  -  Link + Phone + GUI + Recorder in ONE process.
python -m rover --fake [--record]          -  same thing with no hardware.

One process matters: the bus is in-process, so only this way does a recording contain the drive commands and
range readings. --record starts once the phone heading is calibrated; Ctrl+C ends it. Wheels up for first tries."""
import argparse
import logging
import os
import threading
import time

from .link import Link
from .recorder import Recorder, wait_for_heading

log = logging.getLogger("rover")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(prog="python -m rover", description="Rover GUI + phone + recorder")
    ap.add_argument("--ip", default=os.environ.get("ROVER_PHONE_IP"), help="phone address shown in IP Webcam")
    ap.add_argument("--phone-port", type=int, default=8080)
    ap.add_argument("--fake", action="store_true", help="fake board and fake phone")
    ap.add_argument("--record", action="store_true", help="start recording at once (the page also has a Record button)")
    ap.add_argument("--out", default="tests/data")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000, help="GUI port")
    ap.add_argument("--allow-host", action="append", default=[], metavar="NAME")
    ap.add_argument("--rover", default=os.environ.get("ROVER_HOST") or "rover.local",
                    help="rover address for the direct LAN link (default rover.local)")
    ap.add_argument("--cloud", action="store_true", help="use the slow cloud broker instead of the LAN")
    ap.add_argument("--no-vision", action="store_true", help="do not load the floor model")
    args = ap.parse_args(argv)
    if args.cloud:
        args.rover = None
    if not args.fake and not args.ip:
        ap.error("give --ip <phone address> (or set ROVER_PHONE_IP), or use --fake")
    return args


class System:
    def __init__(self, args, bus=None):
        if bus is None:
            from .bus import bus as shared
            bus = shared
        self.args, self.bus = args, bus
        self.recorder = Recorder(bus=bus, out_root=args.out)
        self._quit = threading.Event()
        self._sim = self._waiter = self.vision = self.explorer = self.mapper = None
        if args.fake:
            from .gui.demo import SimTransport, run_world
            from .link_fake import FakeBoard
            from .phone_fake import PhoneFake
            board = FakeBoard(time.time)
            transport = SimTransport(board)
            self.link = Link(transport, bus=bus)
            self.phone = PhoneFake(bus=bus)
            self._sim = threading.Thread(target=run_world, daemon=True,
                                         args=(board, transport, self.link, self._quit, time.time()))
        else:
            from .lan import make_transport
            from .phone import Phone, load_camera
            self.link = Link(make_transport(args.rover), bus=bus)
            self.phone = Phone(ip=args.ip, port=args.phone_port, bus=bus, camera=load_camera())
            if not args.no_vision:
                from .vision import Vision
                self.vision = Vision(bus, camera=load_camera())
                from .behavior import Explorer
                self.explorer = Explorer(bus)
                from .mapping import Mapper
                self.mapper = Mapper(bus)

    def start(self):
        self.link.start()
        if self._sim:
            self._sim.start()
        else:
            self.link.start_thread()
        self.phone.start_thread()
        if self.vision:
            self.vision.start_thread()
        if self.explorer:
            self.explorer.start_thread()
        if self.mapper:
            self.mapper.start_thread()
        if self.args.record:
            self._waiter = threading.Thread(target=self._record_when_ready, daemon=True)
            self._waiter.start()

    def _record_when_ready(self):
        log.info("recording waits for the phone heading: keep the car STILL")
        while not self._quit.is_set():
            if self.recorder.recording:         # already started from the page
                return
            if wait_for_heading(self.bus, timeout=0.2):
                log.info("RECORDING into %s", self.recorder.start())
                return

    def stop(self):
        self._quit.set()
        if self.explorer:
            self.explorer.stop()
        if self.mapper:
            self.mapper.stop()
        for thread in (self._waiter, self._sim):
            if thread:
                thread.join(timeout=1)
        self.link.stop()                      # motors first
        if self.vision:
            self.vision.stop()
        meta = self.recorder.stop("quit")
        if meta:
            log.info("saved %d frames in %s", meta["frames_saved"], self.recorder.path)
        self.phone.stop()


def main(argv=None):
    from .gui.runtime import serve, setup_logging
    args = parse_args(argv)
    setup_logging()
    system = System(args)
    system.start()
    try:
        serve(args, system.recorder)
    except KeyboardInterrupt:
        pass
    finally:
        system.stop()


if __name__ == "__main__":
    main()
