"""Flat-floor model: floor probability map -> distance and bearing per image column.
Bearings are from the car's centre line, left positive."""
import math

import numpy as np

N_RAYS = 32
PLACEHOLDER = {"height_cm": 8.0, "tilt_deg": 10.0, "hfov_deg": 60.0}
BODY_DEFAULT = (0.35, 0.25)     # width, height share of the bottom-right corner; camera.json body_mask_frac wins
GAP_PX = 4                      # this many non-floor pixels in a row end the floor (ignores specks)


def mask_body(shape, camera, enabled=True):
    h, w = shape[:2]
    ignore = np.zeros((h, w), bool)
    if enabled:
        fw, fh = (camera or {}).get("body_mask_frac") or BODY_DEFAULT
        ignore[int(h * (1 - fh)):, int(w * (1 - fw)):] = True
    return ignore


def intrinsics(camera, width, height):
    cam = camera or PLACEHOLDER
    if cam.get("fx"):
        k = width / cam.get("image_width", 1280)
        return cam["fx"] * k, cam["fy"] * k, cam["cx"] * k, cam["cy"] * k
    f = width / 2 / math.tan(math.radians(cam["hfov_deg"]) / 2)
    return f, f, width / 2, height / 2


def project(u, v, camera, width, height, tilt_deg=None):
    """Floor point seen at pixel (u, v) -> (distance_cm, bearing_deg), or None at/above the horizon."""
    cam = camera or PLACEHOLDER
    fx, fy, cx, cy = intrinsics(camera, width, height)
    t = math.radians(cam["tilt_deg"] if tilt_deg is None else tilt_deg)
    x, y = (u - cx) / fx, (v - cy) / fy
    down = math.sin(t) + y * math.cos(t)
    if down <= 1e-6:
        return None
    s = cam["height_cm"] / down
    forward = s * (math.cos(t) - y * math.sin(t)) + (cam.get("offset_forward_cm") or 0)
    right = s * x + (cam.get("offset_right_cm") or 0)
    return math.hypot(forward, right), math.degrees(math.atan2(-right, forward))


def compute_rays(prob, ignore, camera, max_cm, tilt_deg=None):
    h, w = prob.shape
    out = {"ray_angles_deg": [], "ray_dist_cm": [], "ray_conf": [], "ray_cols_px": []}
    for i in range(N_RAYS):
        u = int((i + 0.5) * w / N_RAYS)
        half = w // (2 * N_RAYS)
        # the whole sector, not just its middle: a narrow chair leg covering a fifth of it counts
        column = np.percentile(prob[:, u - half:u + half + 1], 20, axis=1)
        rows = np.flatnonzero(~ignore[:, u])
        bottom = int(rows[-1])
        edge, gap = None, 0                     # edge = lowest non-floor row
        for v in range(bottom, -1, -1):
            gap = gap + 1 if column[v] < 0.5 else 0
            if gap == GAP_PX:
                edge = v + GAP_PX - 1
                break
        point = None if edge is None else project(u, edge, camera, w, h, tilt_deg)
        if point is None:                       # floor up to the horizon: clear as far as we look
            fx, _, cx, _ = intrinsics(camera, w, h)
            point = (max_cm, -math.degrees(math.atan((u - cx) / fx)))
        at = bottom // 2 if edge is None else edge
        # judge the model on both sides of the edge, not on the edge itself: it is always unsure right there
        sides = np.concatenate([column[max(0, at - 30):max(0, at - 9)], column[at + 10:at + 31]])
        sure = float(np.mean(np.abs(2 * sides - 1)))
        out["ray_dist_cm"].append(float(min(point[0], max_cm)))
        out["ray_angles_deg"].append(float(point[1]))
        out["ray_conf"].append(sure if camera else 0.4 * sure)
        out["ray_cols_px"].append(u)
    return out
