"""Replay a recorded run with no hardware.
  python -m rover.replay tests/data/run_X            live in the GUI (http://localhost:8000)
  python -m rover.replay tests/data/run_X --export   writes mapa.png and demo.mp4 into the run folder
  --end 40   stop after 40 s (cut off a part where the car was jammed)
  --speed 20   car speed in cm/s at 100 % power, to correct the size of the map"""
import argparse
import csv
import logging
import threading
import time
import types

from . import mapping
from .bus import Bus
from .contracts import Command, Frame, PhoneState, Ranges, VisionResult, defaults
from .gui.mapview import render
from .mapping import Mapper
from .phone import load_camera
from .vision.floor import FloorModel


def load(run, end=None):
    items = []
    for name in ("log", "ranges", "vision", "events"):
        with open(f"{run}/{name}.csv", newline="") as fh:
            items += [(float(r["t_s"]), name, r) for r in csv.DictReader(fh)]
    return sorted((i for i in items if end is None or i[0] <= end), key=lambda i: i[0])


def publish(bus, run, t, name, row):
    """One recorded row back onto the bus, stamped with time t."""
    import cv2
    num = lambda v: float(v) if v else None
    lst = lambda v: [None if x == "-" else float(x) for x in v.split()]
    if name == "log":
        image = cv2.imread(f"{run}/frames/{int(row['frame']):06d}.jpg")
        bus.publish("phone", PhoneState(t, float(row["heading_deg"]), num(row.get("tilt_deg"))))
        if image is not None:
            bus.publish("frame", Frame(t, image))
    elif name == "ranges":
        bus.publish("ranges", Ranges(t, num(row["tof_cm"]), num(row["sonar_cm"]), float(row["servo_deg"])))
    elif name == "vision":
        bus.publish("vision", VisionResult(t, lst(row["angles_deg"]), lst(row["dist_cm"]), lst(row["conf"])))
    elif row["event"] == "mode":
        bus.publish("mode", row["detail"])
    elif row["event"] == "tank":
        d = dict(x.split("=") for x in row["detail"].split())
        bus.publish("command", Command("tank", int(d["l"]), int(d["r"]), int(d["ms"])))
    elif row["event"] in ("stop", "turn"):
        bus.publish("command", Command(row["event"]))


def overlay(model, camera, image, tilt):
    """The frame with the floor tinted green and the nearest obstacle ahead written on it (the camera's estimate)."""
    from .vision import process
    rays, mask = process(model(image), camera, defaults(), tilt)
    out = image.copy()
    floor = mask == 1
    out[floor] = out[floor] * 0.65 + (0, 90, 0)
    ahead = [d for a, d, c in zip(rays["ray_angles_deg"], rays["ray_dist_cm"], rays["ray_conf"])
             if d is not None and abs(a) <= 12 and c >= defaults()["vision_conf_min"]]
    return out, min(ahead) if ahead else None


def export(run, end=None, video=True, model=None):
    import cv2
    import numpy as np
    items = load(run, end)
    if not items:
        raise SystemExit("nothing to replay")
    bus, now, trail, i = Bus(), [0.0], [], 0
    mapper = Mapper(bus, clock=lambda: now[0])
    camera, done, view, ahead = load_camera(), None, None, None
    out = cv2.VideoWriter(f"{run}/demo.mp4", cv2.VideoWriter_fourcc(*"mp4v"), 10, (1120, 480)) if video else None
    while i < len(items):
        now[0] += 0.1
        while i < len(items) and items[i][0] <= now[0]:
            publish(bus, run, *items[i])
            i += 1
        mapper.step()
        pose, grid, frame = (bus.latest(k) for k in ("pose", "grid", "frame"))
        if pose:
            trail.append((pose.x_cm, pose.y_cm))
        if out and grid and frame:
            page = np.zeros((480, 1120, 3), np.uint8)
            if frame is not done:                       # the model runs once per new picture
                done, view = frame, frame.image
                if model is not None:
                    view, ahead = overlay(model, camera, frame.image, bus.latest("phone").tilt_deg)
            page[60:420, :640] = cv2.resize(view, (640, 360))
            if ahead is not None:
                cv2.putText(page, f"obstaculo al frente: ~{ahead:.0f} cm", (10, 455), 0, 0.8, (255, 255, 255), 2)
            page[:, 640:] = render(grid, pose, trail=trail)
            cv2.putText(page, f"t = {now[0]:4.1f} s", (10, 40), 0, 0.8, (255, 255, 255), 2)
            out.write(page)
    if out:
        out.release()
    if bus.latest("grid") is None:
        raise SystemExit("no map: the run has no phone heading")
    picture = render(bus.latest("grid"), bus.latest("pose"), size=900, trail=trail)
    foot = np.full((60, 900, 3), 255, np.uint8)
    cv2.putText(foot, "Negro: obstaculo   Blanco: libre   Gris: sin explorar   Azul: recorrido estimado",
                (15, 37), 0, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.imwrite(f"{run}/mapa.png", np.vstack([picture, foot]))
    mapper.stop()
    return f"{run}/mapa.png"


def live(run, end, args):
    from .bus import bus
    from .gui.runtime import serve, setup_logging
    setup_logging()
    mapper = Mapper(bus)
    mapper.start_thread()

    def play():
        time.sleep(3)                                   # time to open the page
        start = time.time()
        for t, name, row in load(run, end):
            time.sleep(max(0.0, start + t - time.time()))
            publish(bus, run, start + t, name, row)
        logging.getLogger("rover").info("replay finished")

    threading.Thread(target=play, daemon=True).start()
    try:
        serve(args, None)
    finally:
        mapper.stop()


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m rover.replay")
    ap.add_argument("run")
    ap.add_argument("--export", action="store_true")
    ap.add_argument("--end", type=float)
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--speed", type=float)
    a = ap.parse_args(argv)
    if a.speed:
        mapping.CM_PER_S = a.speed
    if a.export:
        model = FloorModel()
        try:
            model.load()
        except Exception as error:
            print("video without the floor overlay:", error)
            model = None
        print("wrote", export(a.run, a.end, model=model), "and demo.mp4")
    else:
        live(a.run, a.end, types.SimpleNamespace(host="127.0.0.1", port=a.port, allow_host=[], fake=False))


if __name__ == "__main__":
    main()
