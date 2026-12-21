"""rover/vision - Frame -> floor mask -> VisionResult ("virtual lidar"). Talks only through the bus.
The model loads in the module's own thread, so a missing torch never stops the rest of the program."""
import logging
import threading
import time

from ..contracts import Metric, VisionResult, defaults
from .floor import FloorModel
from .rays import compute_rays, mask_body

log = logging.getLogger("rover.vision")


def process(prob, camera, settings, tilt_deg=None):
    """Floor probability map (H x W, 0..1) -> (ray fields dict, uint8 floor mask)."""
    ignore = mask_body(prob.shape, camera, settings["vision_mask_bottom_right"])
    rays = compute_rays(prob, ignore, camera, settings["vision_max_cm"], tilt_deg)
    return rays, ((prob >= 0.5) & ~ignore).astype("uint8")


class Vision:
    def __init__(self, bus, camera=None, model=None, clock=time.time):
        self.bus, self.camera, self.clock = bus, camera, clock
        self.model = model or FloorModel()
        self._last_t = None
        self._tilt = None              # last phone tilt: the phone hides it while driving
        self._quit = threading.Event()
        self._thread = None

    def _settings(self):
        return {**defaults(), **(self.bus.latest("settings") or {})}

    def step(self):
        """Process the newest frame once. Returns True if a result was published."""
        frame = self.bus.latest("frame")
        if frame is None or frame.t == self._last_t:
            return False
        self._last_t = frame.t
        start = self.clock()
        phone = self.bus.latest("phone")
        if phone is not None and phone.tilt_deg is not None and start - phone.t < 2.0:
            self._tilt = phone.tilt_deg
        rays, mask = process(self.model(frame.image), self.camera, self._settings(), self._tilt)
        now = self.clock()
        ms = (now - start) * 1000
        # t is the FRAME's time, so consumers can tell how old the picture behind the rays is
        self.bus.publish("vision", VisionResult(t=frame.t, floor_mask=mask, latency_ms=ms, **rays))
        conf = sum(rays["ray_conf"]) / len(rays["ray_conf"])
        for name, value in (("vision_latency_ms", ms), ("vision_fps", 1000 / max(ms, 1000 / self._settings()["fps"])),
                            ("vision_ray_conf_mean", conf)):
            self.bus.publish("metric", Metric(t=now, name=name, value=float(value)))
        return True

    def _run(self):
        try:
            self.model.load()
        except Exception as error:
            log.warning("vision is off (see requirements.txt): %s", error)
            return
        log.info("vision running on %s", self.model.device)
        while not self._quit.is_set():
            start = time.time()
            try:
                self.step()
            except Exception:
                log.exception("vision failed on a frame")
                self._quit.wait(1.0)
            self._quit.wait(max(0.01, 1 / self._settings()["fps"] - (time.time() - start)))

    def start_thread(self):
        self._thread = threading.Thread(target=self._run, name="rover-vision", daemon=True)
        self._thread.start()

    def stop(self):
        self._quit.set()
        if self._thread:
            self._thread.join(timeout=2)
