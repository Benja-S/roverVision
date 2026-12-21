"""rover/gui/runtime.py - starts the web server around an already running Link.
Not imported by the tested logic (app/state/control), so those never see the link."""
import argparse
import logging

LOOPBACK = ("localhost", "127.0.0.1", "::1")


def parse_args(description, argv=None):
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("--host", default="127.0.0.1", help="interface to listen on (default: this PC only)")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--allow-host", action="append", default=[], metavar="NAME",
                    help="extra Host name accepted (needed when you listen on a LAN address); repeatable")
    a = ap.parse_args(argv)
    if a.host not in LOOPBACK and a.host != "localhost":
        print(f"WARNING: listening on {a.host}: anyone who can reach this port can drive the rover "
              "(there is no login). Add --allow-host <name> for the address you will type in the browser.")
    return a


def setup_logging():
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    logging.getLogger("uvicorn.access").setLevel(logging.WARNING)


def serve(args, recorder=None):
    import uvicorn
    from .app import create_app
    app = create_app(allowed_hosts=LOOPBACK + tuple(args.allow_host), recorder=recorder)
    shown = "localhost" if args.host in ("127.0.0.1", "0.0.0.0", "::") else args.host
    print(f"Rover GUI: http://{shown}:{args.port}   (Ctrl+C to quit)")
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
