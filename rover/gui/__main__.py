"""python -m rover.gui  -  GUI on the REAL board (wheels off the ground for the first try).

Only one program may talk to the board at a time (shared MQTT client id): stop `python -m rover.link`
and the tests/tools scripts first. Credentials come from load_secrets() and are never printed."""
from ..lan import make_transport
from ..link import Link
from .runtime import parse_args, serve, setup_logging


def main():
    args = parse_args("rover GUI on the real board")
    setup_logging()
    link = Link(make_transport())
    link.start()
    link.start_thread()
    try:
        serve(args)
    finally:
        link.stop()                  # sends a final stop


if __name__ == "__main__":
    main()
