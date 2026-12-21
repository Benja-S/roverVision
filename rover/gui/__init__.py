"""rover/gui - M5 GUI (FastAPI + WebSocket + one HTML page). Run: python -m rover.gui (real board)
or python -m rover.gui.demo (FakeBoard). Only state.py / control.py / app.py hold logic; they import
nothing but rover.contracts and rover.bus. runtime.py, demo.py and __main__.py wire a Link to them."""
