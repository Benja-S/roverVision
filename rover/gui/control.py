"""rover/gui/control.py - what the buttons do. Publishes only Command and mode on the bus.

Safety stays in the link (guard, latch, pulse cap, watchdog). The rules here are the GUI's own:
  * drive = ONE bounded pulse (DRIVE_MS, never above settings pulse_ms); holding a button repeats it
  * drive refused while mode is "estop" (until Clear) or "auto" (behaviour owns the wheels)
  * stop (soft) always passes; E-STOP works in every mode and may be pressed repeatedly
  * Clear publishes mode "manual" and only when the latch is set
  * the same direction repeated faster than half a pulse is dropped, never queued (the board says "busy")"""
import logging
import math
import os
import time

from ..contracts import Command, clamp, defaults

log = logging.getLogger("rover")

DRIVE_MS = 500
POWER_MIN, POWER_MAX, POWER_DEFAULT = 30, 100, 60
# direction -> (left sign, right sign); heading is positive to the LEFT, so a left spin runs the left wheel back
CURVE_INNER = 0.4   # inner wheel, as a share of the power slider
CURVE_BOOST = 1.5   # outer wheel gets extra power to pull through the curve
DIRECTIONS = {"forward": (1, 1), "back": (-1, -1), "left": (-1, 1), "right": (1, -1),
              # curves: BOTH wheels drive (one alone can't move the heavy car), the steering side slower
              "forward-left": (CURVE_INNER, 1), "forward-right": (1, CURVE_INNER),
              "back-left": (-CURVE_INNER, -1), "back-right": (-1, -CURVE_INNER)}


def _ok(msg="ok", **extra):
    return {"ok": True, "msg": msg, **extra}


def _no(msg):
    return {"ok": False, "msg": msg}


class Controller:
    def __init__(self, bus, state, clock=time.time, recorder=None):
        self.bus, self.state, self.clock = bus, state, clock
        self.recorder = recorder
        self._last_drive = None         # (direction, time) of the last published pulse
        if bus.latest("mode") is None:
            bus.publish("mode", "manual")

    def _setting(self, key):
        s = self.bus.latest("settings") or {}
        try:
            return clamp(key, float(s.get(key, defaults()[key])))
        except (TypeError, ValueError):
            return defaults()[key]

    def drive(self, direction, power=None):
        if not isinstance(direction, str) or direction not in DIRECTIONS:
            return _no("unknown direction")
        if power is None:
            power = POWER_DEFAULT
        if isinstance(power, bool) or not isinstance(power, (int, float)) or not math.isfinite(power):
            return _no("power must be a number")
        mode = self.state.mode()
        if mode == "estop":
            return _no("E-STOP is latched: press Clear first")
        if mode == "auto":
            return _no("auto mode is active: switch to manual to drive")
        ms = int(min(DRIVE_MS, self._setting("pulse_ms")))
        now = self.clock()
        last = self._last_drive
        if last is not None and last[0] == direction and now - last[1] < 0.25 * ms / 1000:
            return _ok("throttled", throttled=True)
        power = max(POWER_MIN, min(POWER_MAX, power)) / 100.0
        sl, sr = DIRECTIONS[direction]
        if "-" in direction:                                  # boost only the outer wheel
            boost = min(CURVE_BOOST, 1.0 / power)
            sl, sr = (v * boost if abs(v) == 1 else v for v in (sl, sr))
        left = max(-100, min(100, round(sl * self._setting("left_pct") * power)))
        right = max(-100, min(100, round(sr * self._setting("right_pct") * power)))
        self._last_drive = (direction, now)
        self.bus.publish("command", Command(kind="tank", left_pct=left, right_pct=right, ms=ms))
        return _ok(f"{direction} {left}/{right} for {ms} ms")

    def auto(self):
        mode = self.state.mode()
        if mode == "estop":                 # publishing anything else would count as Clear
            return _no("E-STOP is latched: press Clear first")
        self.bus.publish("command", Command(kind="stop"))
        self.bus.publish("mode", "manual" if mode == "auto" else "auto")
        return _ok("mode changed")

    def stop(self):
        if self.state.mode() == "auto":     # Stop / X takes over from auto
            self.bus.publish("mode", "manual")
        self._last_drive = None
        self.bus.publish("command", Command(kind="stop"))
        return _ok("stop")

    def torch(self):
        on = not self.bus.latest("torch")
        self.bus.publish("torch", on)
        return _ok("light on" if on else "light off")

    def map_reset(self):
        """Clear the map. Never touches the wheels or the mode."""
        if self.bus.latest("grid") is None:
            return _no("no map to reset")
        self.bus.publish("map_reset", True)
        return _ok("map reset")

    def record(self):
        """Start or stop a recording. Never touches the wheels or the mode."""
        rec = self.recorder
        if rec is None:
            return _no("recording is not available here: start with python -m rover")
        try:
            if rec.recording:
                meta = rec.stop("button")
                msg = f"saved {meta['frames_saved']} frames in {rec.path}"
            else:
                if self.bus.latest("phone") is None:
                    return _no("no phone heading yet: keep the car still")
                msg = f"RECORDING into {rec.start()}"
        except OSError as error:
            return _no(f"recording failed: {error}")
        log.info(msg)
        self.state.event("info", msg)
        return _ok(msg, name=os.path.basename(rec.path))

    def estop(self):
        self.bus.publish("mode", "estop")           # the link sends stop + estop and latches
        self.bus.publish("command", Command(kind="stop"))   # belt and braces: also stop an old pulse
        self.state.event("alert", "E-STOP button pressed")
        return _ok("E-STOP")

    def clear(self):
        if self.state.mode() != "estop":
            return _no("nothing to clear: E-STOP is not latched")
        self.bus.publish("mode", "manual")
        self.state.event("info", "Clear button pressed: manual mode")
        return _ok("cleared")
