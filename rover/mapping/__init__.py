"""rover/mapping - rough occupancy map. Position is dead reckoning (no odometry): drive commands x an estimated
speed, direction from the phone gyro. Walls/obstacles come from vision rays plus the sonar. Publishes pose, grid
and map_coverage_pct. Never commands the car."""
import collections
import json
import logging
import math
import os
import threading
import time

import numpy as np

from ..contracts import Metric, OccupancyGrid, Pose, defaults

log = logging.getLogger("rover.mapping")

CM_PER_S = 24.0         # at 100 % power; ~18 cm/s at auto's 75 %, rough fit to sonar in runs 20261221
MAX_RAY_CM = 150        # farther vision distances are too coarse to draw
SONAR_MAX_CM = 80
CAM_RIGHT_CM = 6.0
FREE, HIT, LIMIT = -0.35, 0.85, 4.0
JAM_S = 2.5             # auto only reverses when stuck: the car had not really moved for about this long
GYRO_DRIFT_DPS = 0.0    # leftover gyro drift (deg/s) after the phone's own bias removal; heading used = gyro - this * time
CAL_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "mapping_cal.json")


def load_calibration(path=None):
    """Read mapping_cal.json ({"cm_per_s": .., "gyro_drift_dps": ..}) into the module values. Missing or broken = defaults."""
    global CM_PER_S, GYRO_DRIFT_DPS
    try:
        with open(path or CAL_FILE) as fh:
            cal = json.load(fh)
        CM_PER_S = float(cal.get("cm_per_s", CM_PER_S))
        GYRO_DRIFT_DPS = float(cal.get("gyro_drift_dps", GYRO_DRIFT_DPS))
    except (OSError, ValueError, TypeError):
        pass
    return CM_PER_S, GYRO_DRIFT_DPS


load_calibration()


class Mapper:
    def __init__(self, bus, clock=time.time):
        self.bus, self.clock = bus, clock
        s = {**defaults(), **(bus.latest("settings") or {})}
        self.cell = float(s["map_cell_cm"])
        n = int(max(16.0, float(s["map_size_m"])) * 100 / self.cell)      # smaller cut off long drives
        self.logodds = np.zeros((n, n), np.float32)
        self.origin = (n // 2, n // 2)
        self.x = self.y = 0.0
        self._move = (0.0, 0.0)             # (speed cm/s, until)
        self._h0 = 0.0                      # phone heading that is "up" on the map (changes on reset)
        self._lock = threading.RLock()      # reset comes from the GUI thread, step from ours
        self._past = collections.deque()    # (time, x, y) of the last JAM_S seconds
        self._last = clock()
        self._seen_t = self._sonar_t = None
        self._t0 = None                     # time of the first phone heading: the drift correction counts from here
        self._published = 0.0
        self._quit, self._thread = threading.Event(), None
        self._unsubs = [bus.subscribe("command", self._on_command), bus.subscribe("map_reset", self._on_reset)]

    def _on_reset(self, _):
        """Empty map, car at the start, its current direction is up."""
        with self._lock:
            now = self.clock()
            phone = self.bus.latest("phone")
            self._h0 = phone.heading_deg if phone is not None else 0.0
            self._t0 = None
            self.logodds[:] = 0
            self.x = self.y = 0.0
            self._past.clear()
            self._published = now
            self.bus.publish("pose", Pose(now, 0.0, 0.0, 0.0))
            self.bus.publish("grid", OccupancyGrid(now, np.full(self.logodds.shape, 0.5), self.cell, self.origin))

    def _on_command(self, c):
        speed, until = 0.0, 0.0
        if (c.kind == "tank" and c.left_pct < 0 and c.right_pct < 0 and self._past
                and self.bus.latest("mode") == "auto"):
            self.x, self.y = self._past[0][1:]
            self._past.clear()
        if c.kind == "tank" and c.left_pct * c.right_pct > 0:
            speed = CM_PER_S * (c.left_pct + c.right_pct) / 200
            until = self.clock() + c.ms / 1000
        self._move = (speed, until)

    def _cells(self, xs, ys):
        r = np.round(self.origin[0] - np.asarray(xs) / self.cell).astype(int)
        c = np.round(self.origin[1] - np.asarray(ys) / self.cell).astype(int)
        ok = (r >= 0) & (c >= 0) & (r < self.logodds.shape[0]) & (c < self.logodds.shape[1])
        return r[ok], c[ok]

    def _ray(self, start, angle, dist, hit):
        steps = np.arange(0, max(0.0, dist - self.cell), self.cell / 2)
        free = self._cells(start[0] + steps * math.cos(angle), start[1] + steps * math.sin(angle))
        self.logodds[free] += FREE          # fancy indexing: each cell once per ray
        if hit:
            self.logodds[self._cells([start[0] + dist * math.cos(angle)], [start[1] + dist * math.sin(angle)])] += HIT

    def step(self):
        with self._lock:
            self._step()

    def _step(self):
        now = self.clock()
        dt, self._last = min(now - self._last, 0.3), now
        phone = self.bus.latest("phone")
        if phone is None or now - phone.t > 2.0:
            return
        if self._t0 is None:
            self._t0 = now
        heading = phone.heading_deg - self._h0 - GYRO_DRIFT_DPS * (now - self._t0)
        h = math.radians(heading)
        s = {**defaults(), **(self.bus.latest("settings") or {})}
        ranges = self.bus.latest("ranges")
        sonar = ranges.sonar_cm if ranges is not None and now - ranges.t <= 1.0 else None
        speed, until = self._move
        blocked = speed > 0 and sonar is not None and sonar < s["guard"]      # the link refuses that move
        if speed and now <= until and not blocked:
            self.x += speed * dt * math.cos(h)
            self.y += speed * dt * math.sin(h)
        self._past.append((now, self.x, self.y))
        while now - self._past[0][0] > JAM_S:
            self._past.popleft()
        r, c = self._cells([self.x], [self.y])          # where the car is must be free
        self.logodds[r, c] = -LIMIT
        seen = self.bus.latest("vision")
        if seen is not None and seen.t != self._seen_t and now - seen.t <= 2.0:
            self._seen_t = seen.t
            cam = (self.x + CAM_RIGHT_CM * math.sin(h), self.y - CAM_RIGHT_CM * math.cos(h))
            for a, d, conf in zip(seen.ray_angles_deg, seen.ray_dist_cm, seen.ray_conf):
                if d is not None and conf >= s["vision_conf_min"]:
                    self._ray(cam, h + math.radians(a), min(d, MAX_RAY_CM), d < MAX_RAY_CM)
        if sonar is not None and ranges.t != self._sonar_t and sonar < SONAR_MAX_CM:
            self._sonar_t = ranges.t
            self._ray((self.x, self.y), h, sonar, True)
        np.clip(self.logodds, -LIMIT, LIMIT, out=self.logodds)
        self.bus.publish("pose", Pose(now, self.x, self.y, heading))
        if now - self._published >= 0.5:
            self._published = now
            p = 1 / (1 + np.exp(-self.logodds))
            self.bus.publish("grid", OccupancyGrid(now, p, self.cell, self.origin))
            self.bus.publish("metric", Metric(now, "map_coverage_pct", 100 * float((self.logodds != 0).mean())))

    def _run(self):
        while not self._quit.wait(0.1):
            try:
                self.step()
            except Exception:
                log.exception("mapping failed")

    def start_thread(self):
        self._thread = threading.Thread(target=self._run, name="rover-map", daemon=True)
        self._thread.start()

    def stop(self):
        self._quit.set()
        if self._thread:
            self._thread.join(timeout=1)
        for unsub in self._unsubs:
            unsub()
