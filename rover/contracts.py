"""rover/contracts.py - SHARED CONTRACT.
Every module imports its data types and settings from here and nothing else
from other modules. Units: cm, degrees, seconds (time.time()). Heading 0 = start
direction, positive = LEFT turn (counter-clockwise), same as the gyro log."""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Optional

# ---------- data passed between modules ----------
@dataclass
class Frame:            # from camera
    t: float
    image: object       # numpy BGR array, already resized to settings["frame_width"]

@dataclass
class Ranges:           # from rover link (None = no echo)
    t: float
    tof_cm: Optional[float]
    sonar_cm: Optional[float]
    servo_deg: float    # direction the ToF is pointing, 0 = straight ahead
    battery_v: Optional[float] = None
    current_ma: Optional[float] = None

@dataclass
class Pose:             # dead-reckoned estimate, owned by mapping
    t: float
    x_cm: float
    y_cm: float
    heading_deg: float  # from gyro

@dataclass
class VisionResult:     # from vision; "virtual lidar"
    t: float
    ray_angles_deg: list      # relative to the car's forward axis, left positive
    ray_dist_cm: list         # distance to first non-floor along each ray; None = unknown
    ray_conf: list            # 0..1 per ray
    floor_mask: object = None # optional uint8 array (1 = floor), for the GUI overlay
    latency_ms: float = 0.0
    ray_cols_px: Optional[list] = None  # image column of each ray, so the GUI can overlay rays on the video
    

@dataclass
class Command:          # from behaviour or GUI to rover link
    kind: str           # "tank" | "turn" | "servo" | "stop"
    left_pct: int = 0
    right_pct: int = 0
    ms: int = 0
    deg: float = 0.0    # for "turn" (relative) and "servo" (absolute)

@dataclass
class PhoneState:       # from phone I/O: gyro heading and camera pitch (gravity), measured while still
    t: float
    heading_deg: float
    tilt_deg: Optional[float]   # downward pitch of the camera; None if unknown (then camera.json is used)

@dataclass
class Imu:              # from phone I/O: newest raw motion sample, phone axes (None = sensor not enabled)
    t: float
    accel: Optional[tuple]      # m/s^2, gravity removed
    gyro: Optional[tuple]       # deg/s

@dataclass
class Metric:           # anything the GUI should display
    t: float
    name: str           # see METRIC_NAMES
    value: float

@dataclass
class OccupancyGrid:    # from mapping, shown by the GUI
    t: float
    data: object        # 2-D numpy float array, P(occupied) 0..1, 0.5 = unknown
    cell_cm: float
    origin_rc: tuple    # (row, col) of the cell holding the start pose (x=0, y=0).
                        # Row decreases as x_cm grows (forward = up); col decreases as y_cm grows (left = left).

@dataclass
class Proposal:         # from the tuner; the user approves or rejects it in the GUI
    t: float
    setting: str        # a key of SETTINGS
    old: float
    new: float
    reason: str

METRIC_NAMES = [
    "vision_fps", "vision_latency_ms", "vision_ray_conf_mean",
    "tof_vs_vision_err_cm",      # |ToF - vision| when both valid (key quality metric)
    "drift_deg_per_pulse", "heading_err_deg",
    "obstacle_close_calls",      # ToF/sonar < guard while vision said clear
    "map_coverage_pct", "battery_v", "link_rtt_ms",
]

# ---------- bus topics (in-process pub/sub, see README.md) ----------
TOPICS = {"map_reset": bool, "imu": Imu, "torch": bool, 
    "frame": Frame, "phone": PhoneState, "ranges": Ranges, "pose": Pose, "vision": VisionResult,
    "command": Command, "metric": Metric,
    "mode": str,        # "manual" | "auto" | "estop"
    "settings": dict,   # full settings dict, published on every change
    "grid": OccupancyGrid,   # occupancy grid snapshot for the GUI
    "proposal": Proposal,    # tuner suggestion awaiting user approval
}

# ---------- settings: single source of truth (default, min, max, description) ----------
SETTINGS = {
    # driving (values taken from your last runs' meta.json)
    "pulse_ms":      (1000, 100, 2000, "max drive pulse"),
    "stop_cm":       (55, 20, 150, "stop distance ahead"),
    "guard":         (18, 5, 60, "hard minimum distance"),
    "left_pct":      (100, 50, 100, "left wheel power"),
    "right_pct":     (100, 50, 100, "right wheel power"),
    "hold_deg":      (6.0, 1.0, 20.0, "heading tolerance before a correction"),
    "settle_s":      (0.8, 0.2, 2.0, "wait after a pulse before reading heading"),
    "speed":         (0.035, 0.005, 0.2, "estimated speed units as in record.py"),
    # camera / vision
    "frame_width":   (640, 320, 1280, "processed frame width"),
    "fps":           (10.0, 2.0, 30.0, "target processing rate"),
    "vision_conf_min": (0.5, 0.0, 1.0, "ignore rays below this confidence"),
    "vision_max_cm": (250.0, 50.0, 600.0, "distances beyond this count as clear"),
    "vision_mask_bottom_right": (1, 0, 1, "mask the car's own body in the frame"),
    # fusion / map
    "tof_trust":     (0.7, 0.0, 1.0, "weight of ToF over vision when they disagree"),
    "tof_reliable_max_cm": (40, 10, 200, "ToF readings beyond this are ignored (from tof_cal.json)"),
    "map_cell_cm":   (5, 2, 20, "occupancy grid cell size"),
    "map_size_m":    (8, 2, 20, "occupancy grid side length"),
    # safety
    "heartbeat_ms":  (200, 100, 500, "PC to board heartbeat period"),
    "watchdog_ms":   (600, 300, 2000, "board stops motors if no heartbeat"),
}
def defaults() -> dict: return {k: v[0] for k, v in SETTINGS.items()}
def clamp(key: str, value: float) -> float:
    _, lo, hi, _ = SETTINGS[key]; return max(lo, min(hi, value))

