"""rover/gui/app.py - FastAPI app: one HTML page, a WebSocket for state + drive, and plain HTTP
endpoints for E-STOP / stop / Clear that do not depend on the WebSocket.

    create_app(bus=None, clock=time.time, push_s=0.1, allowed_hosts=LOOPBACK_HOSTS) -> FastAPI
    app.state.gui.state / .control / .close()

Local-only protection (this page can drive a robot):
  * every request must carry a Host header from `allowed_hosts` (blocks DNS rebinding)
  * a browser Origin, when present, must equal the Host (blocks other web pages driving the rover
    through your browser); /api/clear additionally needs the header X-Rover-GUI: 1
  * E-STOP and stop need neither: they only ever make the rover safer
Handlers never block: bus.publish returns quickly and the link does its network work in its own thread."""
import asyncio
import json
import time
from contextlib import asynccontextmanager
from pathlib import Path
from urllib.parse import urlsplit

from fastapi import FastAPI, Request, WebSocket
from fastapi.responses import HTMLResponse, JSONResponse, Response
from starlette.websockets import WebSocketDisconnect

from ..bus import bus as shared_bus
from .control import Controller
from .state import GuiState

LOOPBACK_HOSTS = ("localhost", "127.0.0.1", "::1")
INDEX = Path(__file__).with_name("index.html")


class Gui:
    def __init__(self, bus, clock, recorder=None):
        self.state = GuiState(bus, clock)
        self.control = Controller(bus, self.state, clock, recorder)

    def close(self):
        self.state.close()


def _hostname(netloc):
    try:
        return (urlsplit("//" + netloc).hostname or "").lower()
    except ValueError:
        return ""


def create_app(bus=None, clock=time.time, push_s=0.1, allowed_hosts=LOOPBACK_HOSTS, recorder=None):
    gui = Gui(bus or shared_bus, clock, recorder)
    allowed = {h.lower() for h in allowed_hosts}

    @asynccontextmanager
    async def lifespan(app):
        yield
        gui.close()

    app = FastAPI(title="rover GUI", lifespan=lifespan)
    app.state.gui = gui
    trail = []                                  # path driven, for the map picture

    def on_pose(p):
        if not trail or abs(p.x_cm - trail[-1][0]) + abs(p.y_cm - trail[-1][1]) > 3:
            trail.append((p.x_cm, p.y_cm))
            del trail[:-2000]

    gui.state.bus.subscribe("pose", on_pose)
    gui.state.bus.subscribe("map_reset", lambda _: trail.clear())

    def host_ok(headers):
        return _hostname(headers.get("host", "")) in allowed

    def origin_ok(headers):
        origin = headers.get("origin")
        if origin is None:                      # not a browser page (curl, tests, same-origin GET)
            return True
        return urlsplit(origin).netloc.lower() == headers.get("host", "").lower()

    @app.middleware("http")
    async def check_host(request: Request, call_next):
        if not host_ok(request.headers):
            return JSONResponse({"ok": False, "msg": "bad host"}, status_code=403)
        return await call_next(request)

    @app.get("/", response_class=HTMLResponse)
    def index():
        return HTMLResponse(INDEX.read_text(encoding="utf-8"), headers={"Cache-Control": "no-store"})

    @app.get("/frame.jpg")
    def frame_jpg():
        frame = gui.state.bus.latest("frame")
        if frame is None or clock() - frame.t > 2.0:
            return Response(status_code=503)            # no live picture: never show an old one
        import cv2
        image = frame.image
        seen = gui.state.bus.latest("vision")
        if (seen is not None and seen.floor_mask is not None and clock() - seen.t < 2.0
                and seen.floor_mask.shape == image.shape[:2]):
            image = image.copy()                        # green tint = what vision calls floor
            floor = seen.floor_mask == 1
            image[floor] = image[floor] * 0.65 + (0, 90, 0)
        ok, jpg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return Response(status_code=503)
        return Response(jpg.tobytes(), media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/map.png")
    def map_png():
        grid = gui.state.bus.latest("grid")
        if grid is None:
            return Response(status_code=503)
        import cv2
        from .mapview import render
        ok, png = cv2.imencode(".png", render(grid, gui.state.bus.latest("pose"), trail=trail))
        if not ok:
            return Response(status_code=503)
        return Response(png.tobytes(), media_type="image/png", headers={"Cache-Control": "no-store"})

    def snapshot():
        on = None if recorder is None else recorder.recording
        return {**gui.state.snapshot(), "recording": on}       # None = no recorder here

    @app.get("/api/state")
    def api_state():
        return snapshot()

    # sync `def` handlers run in the thread pool: E-STOP does not wait for anything on the event loop
    @app.post("/api/estop")
    def api_estop():
        return gui.control.estop()

    @app.post("/api/stop")
    def api_stop():
        return gui.control.stop()

    @app.post("/api/clear")
    def api_clear(request: Request):
        if request.headers.get("x-rover-gui") != "1" or not origin_ok(request.headers):
            return JSONResponse({"ok": False, "msg": "forbidden"}, status_code=403)
        return gui.control.clear()

    def handle(text):
        try:
            msg = json.loads(text)
        except ValueError:
            return {"type": "ack", "action": "?", "ok": False, "msg": "bad JSON"}
        if not isinstance(msg, dict):
            return {"type": "ack", "action": "?", "ok": False, "msg": "message must be an object"}
        kind = msg.get("type")
        if kind == "drive":
            res = gui.control.drive(msg.get("dir"), msg.get("power"))
        elif kind == "stop":
            res = gui.control.stop()
        elif kind == "auto":
            res = gui.control.auto()
        elif kind == "record":
            res = gui.control.record()
        elif kind == "map_reset":
            res = gui.control.map_reset()
        elif kind == "torch":
            res = gui.control.torch()
        elif kind == "estop":
            res = gui.control.estop()
        elif kind == "clear":
            res = gui.control.clear()
        else:
            return {"type": "ack", "action": str(kind)[:20], "ok": False, "msg": "unknown message type"}
        return {"type": "ack", "action": kind, **res}

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        if not host_ok(ws.headers) or not origin_ok(ws.headers):
            await ws.close(code=1008)
            return
        await ws.accept()
        send_lock = asyncio.Lock()

        async def send(obj):
            async with send_lock:
                await ws.send_json(obj)

        async def push():
            try:
                while True:
                    await send(snapshot())
                    await asyncio.sleep(push_s)
            except Exception:                   # socket closed: the receive loop below ends too
                pass

        pusher = asyncio.create_task(push())
        try:
            while True:
                reply = handle(await ws.receive_text())
                if reply["type"] == "ack" and (not reply["ok"] or reply["action"] != "drive"):
                    await send(reply)
        except WebSocketDisconnect:
            pass
        finally:
            pusher.cancel()
            gui.control.stop()                  # browser gone: stop, and stop() also leaves auto

    return app
