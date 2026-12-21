"""Picture of the occupancy grid: dark = obstacle, white = free, grey = unknown, red arrow = car. Forward is up."""
import math

import numpy as np


def render(grid, pose, size=480, trail=None):
    import cv2
    p = grid.data
    grey = np.where(p > 0.65, 30, np.where(p < 0.4, 235, 128)).astype(np.uint8)
    known = np.argwhere(grey != 128)
    origin = np.array(grid.origin_rc)
    seen = np.vstack([known, origin]) if len(known) else origin[None]       # always include the start
    lo, hi = seen.min(axis=0), seen.max(axis=0)
    centre = (lo + hi) // 2
    half = max(20, int((hi - lo).max()) // 2 + 8)          # cells; the view grows with what has been seen
    pad = np.pad(grey, half, constant_values=128)
    r, c = centre + half
    k = size / (2 * half)
    img = cv2.resize(pad[r - half:r + half, c - half:c + half], (size, size), interpolation=cv2.INTER_NEAREST)
    shift = origin - centre + half                           # the start cell inside the view
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    px = lambda x, y: (int((shift[1] - y / grid.cell_cm) * k), int((shift[0] - x / grid.cell_cm) * k))
    if trail and len(trail) > 1:
        cv2.polylines(img, [np.array([px(*p) for p in trail])], False, (200, 120, 0), 2, cv2.LINE_AA)
    cv2.drawMarker(img, px(0, 0), (0, 150, 0), cv2.MARKER_CROSS, 16, 2)            # start
    bar = int(100 / grid.cell_cm * k)                                              # 1 m
    cv2.line(img, (12, size - 14), (12 + bar, size - 14), (0, 0, 0), 4)
    cv2.putText(img, "1 m", (12, size - 24), 0, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    if pose is not None:
        at = px(pose.x_cm, pose.y_cm)
        h = math.radians(pose.heading_deg)
        tip = (int(at[0] - 18 * math.sin(h)), int(at[1] - 18 * math.cos(h)))
        cv2.circle(img, at, 6, (0, 0, 220), -1)
        cv2.arrowedLine(img, at, tip, (0, 0, 220), 3, tipLength=0.5)
    return img
