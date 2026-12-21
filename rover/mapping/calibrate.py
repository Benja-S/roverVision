"""Calibrate the map's dead reckoning from a recorded run. No hardware, no camera model.

  python -m rover.mapping.calibrate tests/data/run_X --loop            fit the gyro drift (deg/s) of a loop run
  python -m rover.mapping.calibrate tests/data/run_X --tape 150        fit the speed from a straight run measured with a tape
  add --end S to ignore the run after S seconds (a jam), --write to save the result to mapping_cal.json (old file kept as .bak)

--loop: the car must have ended exactly where it started. The map's end-to-start gap is shrunk by correcting the heading
for a constant drift. This cannot find the speed: a path that is too long or too short is still a closed loop.
--tape: the run is ONE short drive (forward pulses only, no turns; it may veer a little). Give the straight-line distance
between where the car started and where it stopped, in cm. The map's start-to-end distance is compared, not the path length,
so veering on an uneven floor does not matter as long as the gyro saw it. Do it 3-5 times and use the median.
Run --tape first (speed), then --loop (drift): the drift fit uses the speed in mapping_cal.json."""
import argparse
import json
import math
import os
import shutil

from .. import mapping
from ..bus import Bus
from ..contracts import PhoneState, Ranges


def simulate(items, drift, speed):
    """Run the Mapper over recorded rows (no images, no vision). Returns (end x, end y, path length) in cm."""
    from ..replay import publish
    old = mapping.CM_PER_S, mapping.GYRO_DRIFT_DPS
    mapping.CM_PER_S, mapping.GYRO_DRIFT_DPS = speed, drift
    try:
        bus, now, i, length = Bus(), [0.0], 0, 0.0
        mapper = mapping.Mapper(bus, clock=lambda: now[0])
        last = (0.0, 0.0)
        end = items[-1][0] if items else 0.0
        while now[0] < end + 0.1:
            now[0] += 0.1
            while i < len(items) and items[i][0] <= now[0]:
                t, name, row = items[i]
                if name == "log":
                    bus.publish("phone", PhoneState(t, float(row["heading_deg"]), None))
                elif name == "ranges":
                    num = lambda v: float(v) if v else None
                    bus.publish("ranges", Ranges(t, num(row["tof_cm"]), num(row["sonar_cm"]), float(row["servo_deg"])))
                elif name == "events":
                    publish(bus, "", t, name, row)
                i += 1
            mapper.step()
            length += math.hypot(mapper.x - last[0], mapper.y - last[1])
            last = (mapper.x, mapper.y)
        return mapper.x, mapper.y, length
    finally:
        mapping.CM_PER_S, mapping.GYRO_DRIFT_DPS = old


def load_items(run, end=None):
    from ..replay import load
    items = [i for i in load(run, end) if i[1] != "vision"]
    if not any(i[1] == "log" for i in items):
        raise SystemExit("the run has no phone heading (log.csv is empty)")
    return items


def fit_drift(items, speed, span=2.0):
    """Drift in deg/s that brings the end of the path closest to the start, plus the gap before and after (cm)."""
    gap = lambda d: math.hypot(*simulate(items, d, speed)[:2])
    best = min((k * span / 20 for k in range(-20, 21)), key=gap)          # coarse: 0.1 deg/s steps
    step = span / 20
    best = min((best + k * step / 10 for k in range(-10, 11)), key=gap)   # fine: 0.01 deg/s steps
    return best, gap(0.0), gap(best)


def fit_speed(items, drift, tape_cm, speed):
    """Speed (cm/s at 100 % power) that makes the straight drive come out as long as the tape says."""
    x, y, _ = simulate(items, drift, speed)
    length = math.hypot(x, y)
    if length < 5:
        raise SystemExit("the run shows almost no movement: was it a manual run with forward pulses?")
    return speed * tape_cm / length, length


def save(path, **values):
    cal = {}
    if os.path.exists(path):
        shutil.copyfile(path, path + ".bak")
        with open(path) as fh:
            cal = json.load(fh)
    cal.update({k: round(v, 4) for k, v in values.items()})
    with open(path, "w") as fh:
        json.dump(cal, fh, indent=2)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m rover.mapping.calibrate", description=__doc__.split("\n")[0])
    ap.add_argument("run")
    ap.add_argument("--loop", action="store_true", help="fit gyro drift: the car ended where it started")
    ap.add_argument("--tape", type=float, metavar="CM", help="fit speed: real distance of the straight run")
    ap.add_argument("--end", type=float)
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    if a.loop == (a.tape is not None):
        ap.error("give exactly one of --loop or --tape")
    items = load_items(a.run, a.end)
    speed, drift = mapping.CM_PER_S, mapping.GYRO_DRIFT_DPS
    if a.tape is not None:
        new, length = fit_speed(items, drift, a.tape, speed)
        print(f"map start-to-end {length:.0f} cm, tape {a.tape:.0f} cm")
        print(f"cm_per_s: {speed:.1f} -> {new:.1f}")
        values = {"cm_per_s": new}
    else:
        new, before, after = fit_drift(items, speed)
        print(f"end-to-start gap: {before:.0f} cm -> {after:.0f} cm with gyro_drift_dps = {new:+.2f}")
        if abs(new) > 1.0:
            print("warning: more than 1 deg/s is not gyro drift; the run probably did not end at its start, or turns are mis-scaled")
        if after > 30:
            print("note: a gap this large left over means the speed or the turns are wrong, not just drift")
        values = {"gyro_drift_dps": new}
    if a.write:
        save(mapping.CAL_FILE, **values)
        print("saved", mapping.CAL_FILE)
    else:
        print("not saved (add --write)")


if __name__ == "__main__":
    main()
