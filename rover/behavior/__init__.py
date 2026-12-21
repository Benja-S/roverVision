"""rover/behavior - reactive auto-explore, no map. Acts only while mode is "auto": look, drive a short pulse if
the way ahead is clear, otherwise turn towards the most open direction, wait, look again.
Never publishes mode. The link's guard and watchdog stay the authority."""
import logging
import threading
import time

import cv2
import numpy as np

from ..contracts import Command, defaults

log = logging.getLogger("rover.explore")

PULSE_MS = 500
REPEAT_S = 0.25         # cruising: renew the pulse before it ends, so the car keeps rolling
POWER = 0.75
HOLD_GAIN = 1.5         # % of motor power moved across per degree off course
HOLD_MAX = 25
DRIFT_TRIM = 6          # % moved to the right wheel all the time: the car pulls right (run 20261221_022841)
STUCK_CHECK_S = 1.0     # while cruising, compare pictures this far apart
STUCK_DIFF = 5.0        # change below this (twice running) = not moving. Runs 043822/043940: jammed 0.5-3.7, driving mostly 8+
PINNED_S = 2.5          # steering at its limit this long while the heading moves less than PINNED_DEG = jammed
PINNED_DEG = 4.0
BACK_MS = 600           # reverse this long to get free (blind: there is no rear sensor)
ESCAPE_TURN_DEG = 60
LOOP_DIFF = 6.0         # view same as LOOP_MIN_S..LOOP_MAX_S ago (rotation cancelled) although we drove = going nowhere
LOOP_MIN_S, LOOP_MAX_S = 5.0, 12.0
LOOP_MOVED_S = 2.0      # ...counting only if this much driving or turning was commanded in between
DEAD_TURN_DEG = 8       # a turn of 30+ degrees that moved less than this = jammed
AGAIN_S = 20.0          # stuck again this soon: back further and turn more
PX_PER_DEG = 160 / 61.9
AHEAD_DEG = 15          # rays this close to straight ahead must be clear to drive
GO_MARGIN_CM = 15       # drive only if the free distance is this much beyond the guard
BLIND_TURN_DEG = 60     # nothing open in view: turn this far (always the same way, so it can't dither)
UNSURE_S = 3.0          # vision unsure this long: turn and look elsewhere instead of waiting forever
UNSURE_TURN_DEG = 30
TURN_WAIT_S = 3.0       # a 60 deg turn had only reached 45 when the next command arrived
SEEK_EDGES = True       # head for the edges of the mapped area; False = the old wandering
EDGE_MIN_CM = 60        # closer edges are ignored
EDGE_MIN_CELLS = 5      # smaller ones are noise


def edge_bearing(grid, pose):
    """Degrees (left +) from the car's nose to the best edge of the mapped area: free cells next to unknown ones,
    big, near, ahead, and with no obstacle on the straight line to them. None if there is no such edge."""
    p, cell = grid.data, grid.cell_cm
    free, unknown, wall = p < 0.4, (p >= 0.4) & (p <= 0.65), p > 0.65
    near = np.zeros_like(unknown)
    near[1:] |= unknown[:-1]
    near[:-1] |= unknown[1:]
    near[:, 1:] |= unknown[:, :-1]
    near[:, :-1] |= unknown[:, 1:]
    n, labels, stats, _ = cv2.connectedComponentsWithStats((free & near).astype(np.uint8), connectivity=8)
    car = np.array([grid.origin_rc[0] - pose.x_cm / cell, grid.origin_rc[1] - pose.y_cm / cell])
    best, found = 0.0, None
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < EDGE_MIN_CELLS:
            continue
        cells = np.argwhere(labels == i)
        target = cells[np.argmin(((cells - cells.mean(axis=0)) ** 2).sum(axis=1))]
        d = target - car
        dist = float(np.hypot(*d)) * cell
        if dist < EDGE_MIN_CM:
            continue
        line = np.round(car + d * np.linspace(0, 1, int(dist / cell) + 2)[:, None]).astype(int)
        line = line[((line >= 0) & (line < p.shape)).all(axis=1)]
        if wall[line[:, 0], line[:, 1]].any():
            continue
        # rows grow backwards and columns grow to the right (see mapping), hence the minus signs
        bearing = (float(np.degrees(np.arctan2(-d[1], -d[0]))) - pose.heading_deg + 180) % 360 - 180
        score = min(area, 40) / (dist + 2 * abs(bearing))
        if score > best:
            best, found = score, bearing
    return found


class Explorer:
    def __init__(self, bus, clock=time.time):
        self.bus, self.clock = bus, clock
        self._busy_until = 0.0          # our own pulse or turn is running
        self._look_after = 0.0          # only pictures newer than this count
        self._why = None
        self._cruising = False
        self._next_send = 0.0
        self._course = None             # heading to hold while cruising
        self._side = 0                  # +1 left, -1 right: kept until the way ahead is clear
        self._thumb, self._thumb_t, self._still, self._escape = None, 0.0, 0, []
        self._pinned = None             # (time, heading) since the steering has been at its limit
        self._unsure_since = None
        self._views, self._moved, self._view_t, self._same = [], 0.0, 0.0, 0
        self._turned = None             # (heading before our turn, degrees asked)
        self._escaped_t = -1e9
        self._quit = threading.Event()
        self._thread = None

    def _say(self, why):
        if why and why != self._why:
            log.warning("auto waiting: %s", why)
        self._why = why

    def _halt(self):
        self._cruising, self._escape, self._thumb, self._still = False, [], None, 0
        self._course = self._pinned = None
        if self.clock() < self._busy_until:
            self._busy_until = 0.0
            self.bus.publish("command", Command(kind="stop"))

    def _edge(self, now):
        grid, pose = self.bus.latest("grid"), self.bus.latest("pose")
        if not SEEK_EDGES or grid is None or pose is None or now - pose.t > 2.0:
            return None
        return edge_bearing(grid, pose)

    def _missing(self, now):
        ranges, phone, seen = (self.bus.latest(k) for k in ("ranges", "phone", "vision"))
        if ranges is None or now - ranges.t > 1.0:
            return "no fresh range readings"
        if phone is None or now - phone.t > 2.0:
            return "no phone heading"
        if seen is None or now - seen.t > 2.0:
            return "no fresh vision"
        return None

    def step(self):
        now = self.clock()
        if self.bus.latest("mode") != "auto":
            self._halt()
            self._why, self._side, self._unsure_since = None, 0, None
            self._views, self._same, self._turned = [], 0, None
            return
        missing = self._missing(now)
        if missing:
            self._unsure_since = None
            self._halt()
            self._say(missing)
            return
        seen = self.bus.latest("vision")
        s = {**defaults(), **(self.bus.latest("settings") or {})}
        if not self._cruising and (now < self._busy_until or seen.t < self._look_after):
            return
        if self._escape:                        # stuck: after backing off, turn away from what caught us
            self._act(self._escape.pop(0), TURN_WAIT_S, s)
            return
        if self._turned:
            before, asked = self._turned
            self._turned = None
            got = abs((self.bus.latest("phone").heading_deg - before + 180) % 360 - 180)
            if abs(asked) >= 30 and got < DEAD_TURN_DEG:
                self._break_free("the turn did nothing", -1 if asked > 0 else 1, s)
                return
        if self._going_nowhere(now):
            self._break_free("no progress", 1, s)
            return
        rays = [(a, d) for a, d, c in zip(seen.ray_angles_deg, seen.ray_dist_cm, seen.ray_conf)
                if d is not None and c >= s["vision_conf_min"]]
        ahead = [d for a, d in rays if abs(a) <= AHEAD_DEG]
        if len(ahead) < 4:
            if self._why is None:
                got = [round(c, 2) for a, c in zip(seen.ray_angles_deg, seen.ray_conf) if abs(a) <= AHEAD_DEG]
                log.warning("confidence of the rays ahead: %s (need %.2f)", got, s["vision_conf_min"])
            self._halt()
            self._say("vision is not confident about the floor ahead")
            if self._unsure_since is None:
                self._unsure_since = now
            elif now - self._unsure_since >= UNSURE_S:
                self._unsure_since, self._side = None, self._side or 1
                self._act(Command(kind="turn", deg=float(self._side * UNSURE_TURN_DEG)), TURN_WAIT_S, s)
            return
        self._unsure_since = None
        self._say(None)
        go = s["guard"] + GO_MARGIN_CM
        ranges = self.bus.latest("ranges")
        near = any(v is not None and v < go for v in (ranges.sonar_cm, ranges.tof_cm))
        if min(ahead) > go and not near:
            self._side = 0
            why = self._stuck(now)
            if why:
                # whatever caught one side swung the nose towards it: turn the other way (default left, the phone's
                # side of the car is the right)
                self._break_free(why, -1 if self._error() < -5 else 1, s)
            elif not self._cruising or now >= self._next_send:
                self._cruising, self._next_send = True, now + REPEAT_S
                edge = self._edge(now)          # lean towards an edge, only if the way there is open
                if edge is not None and 10 < abs(edge) <= 40 and any(abs(a - edge) <= 8 and d > go for a, d in rays) \
                        and all(d > go for a, d in rays if abs(a - edge) <= 8):
                    self._course = self.bus.latest("phone").heading_deg + max(-15, min(15, edge))
                steer = self._correction()
                if abs(steer) < HOLD_MAX:
                    self._pinned = None
                self._moved += REPEAT_S
                self._tank(POWER, PULSE_MS, s, wait=False, steer=steer)
                if abs(steer) >= HOLD_MAX:
                    heading = self.bus.latest("phone").heading_deg
                    if self._pinned is None or abs((heading - self._pinned[1] + 180) % 360 - 180) >= PINNED_DEG:
                        self._pinned = (now, heading)
            return
        if self._cruising:                      # something ahead: stop first, then look again
            self._halt()
            self.bus.publish("command", Command(kind="stop"))
            self._look_after = now + float(s["settle_s"])
            return
        # openness of a direction = the nearest thing within 8 degrees of it
        options = [(min(d for b, d in rays if abs(b - a) <= 8), a) for a, _ in rays]
        edge = None
        if not self._side:                      # a new obstacle: choose the side once
            edge = self._edge(now)
            if edge is not None and abs(edge) > AHEAD_DEG:
                self._side = -1 if edge < 0 else 1
            else:
                edge = None
                _, best = max(options)
                self._side = -1 if best < 0 else 1
        usable = [(d, a) for d, a in options if d > go and a * self._side > AHEAD_DEG]
        if edge is None:
            angle = abs(max(usable)[1]) if usable else BLIND_TURN_DEG
        else:
            angle = min(90.0, abs(edge))
        self._act(Command(kind="turn", deg=float(self._side * max(30, angle))), TURN_WAIT_S, s)

    def _break_free(self, why, side, s):
        again = self.clock() - self._escaped_t < AGAIN_S
        self._escaped_t = self.clock()
        deg = float(side * ESCAPE_TURN_DEG * (2 if again else 1))
        log.warning("stuck (%s): backing off, then turning %.0f deg", why, deg)
        self._halt()
        self._side, self._turned, self._views, self._same = side, None, [], 0
        self._escape = [Command(kind="turn", deg=deg)]
        self._tank(-1.0, BACK_MS * 3 // 2 if again else BACK_MS, s)

    def _going_nowhere(self, now):
        """Catches wiggling in place: driving and turning, yet the view stays what it was several seconds ago."""
        frame = self.bus.latest("frame")
        if frame is None or now - self._view_t < 1.0:
            return False
        self._view_t = now
        view, heading = self._small(frame.image), self.bus.latest("phone").heading_deg
        self._views = [v for v in self._views if now - v[0] <= LOOP_MAX_S and v[1].shape == view.shape]
        same = False
        for t, old, h, moved in self._views:
            turned = (heading - h + 180) % 360 - 180
            if now - t < LOOP_MIN_S or self._moved - moved < LOOP_MOVED_S or abs(turned) > 20:
                continue
            guess = round(turned * PX_PER_DEG)          # turning left slides the scene to the right
            for q in range(guess - 8, guess + 9):
                width = view.shape[1] - abs(q)
                if width < view.shape[1] // 2:
                    continue
                x, y = view[:, max(q, 0):][:, :width], old[:, max(-q, 0):][:, :width]
                if np.abs((x - x.mean()) - (y - y.mean())).mean() < LOOP_DIFF:
                    same = True
                    break
        self._views.append((now, view, heading, self._moved))
        self._same = self._same + 1 if same else 0
        return self._same >= 2

    def _stuck(self, now):
        """Why the car looks jammed while cruising, or None."""
        if not self._cruising:
            self._thumb, self._still = None, 0
            return None
        if self._pinned and now - self._pinned[0] >= PINNED_S:
            return "heading does not answer the steering"
        frame = self.bus.latest("frame")
        if frame is None:
            self._thumb, self._still = None, 0
            return None
        if self._thumb is None or now - self._thumb_t >= STUCK_CHECK_S:
            thumb = self._small(frame.image)
            if self._thumb is not None and thumb.shape == self._thumb.shape:
                self._still = self._still + 1 if abs(thumb - self._thumb).mean() < STUCK_DIFF else 0
            self._thumb, self._thumb_t = thumb, now
        return "picture is not changing" if self._still >= 2 else None

    @staticmethod
    def _small(image):
        """Top two thirds of the picture (not the car body), averaged in 4x4 blocks so sensor noise and motor
        vibration mostly cancel, with overall brightness removed (auto exposure)."""
        h, w = (image.shape[0] * 2 // 3) // 4, image.shape[1] // 4
        grey = image[:h * 4, :w * 4].mean(axis=2, dtype="float32")
        small = grey.reshape(h, 4, w, 4).mean(axis=(1, 3))
        return small - small.mean()

    def _error(self):
        """Degrees off course; positive = the nose has swung right of it (heading is positive to the LEFT)."""
        if self._course is None:
            return 0.0
        return (self._course - self.bus.latest("phone").heading_deg + 180) % 360 - 180

    def _correction(self):
        """Power to move from the left wheel to the right one (positive steers left) to stay on course."""
        if self._course is None:
            self._course = self.bus.latest("phone").heading_deg
        return max(-HOLD_MAX, min(HOLD_MAX, DRIFT_TRIM + HOLD_GAIN * self._error()))

    def _tank(self, power, ms, s, wait=True, steer=0):
        clip = lambda v: max(-100, min(100, round(v)))
        command = Command(kind="tank", left_pct=clip(s["left_pct"] * power - steer),
                          right_pct=clip(s["right_pct"] * power + steer), ms=ms)
        self._act(command, ms / 1000, s if wait else {**s, "settle_s": 0})

    def _act(self, command, seconds, s):
        if command.kind == "turn":
            self._turned = (self.bus.latest("phone").heading_deg, command.deg)
            self._moved += 1.0
        self._busy_until = self.clock() + seconds
        self._look_after = self._busy_until + float(s["settle_s"])
        self.bus.publish("command", command)

    def _run(self):
        while not self._quit.wait(0.1):
            try:
                self.step()
            except Exception:
                log.exception("auto-explore failed")
                self._halt()

    def start_thread(self):
        self._thread = threading.Thread(target=self._run, name="rover-explore", daemon=True)
        self._thread.start()

    def stop(self):
        self._quit.set()
        if self._thread:
            self._thread.join(timeout=1)
        self._halt()
