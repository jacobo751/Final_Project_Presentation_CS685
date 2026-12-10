"""Find brass cabinet/drawer handles in a colour + depth image (no ROS imports).

The simulator's handles are brass boxes (material `metals/brass`) on dark-blue
cabinet fronts, so colour is a strong cue.  Pipeline:

    colour image -> HSV threshold -> blobs -> keep thin elongated blobs
    -> orientation (horizontal bar = drawer, vertical bar = door)
    -> median depth -> 3D point in the camera optical frame

Everything here is plain numpy/OpenCV so it can be unit-tested offline
(see test_handle_geometry.py).  handle_detector.py wraps it in a ROS 2 node.
"""

from dataclasses import dataclass, asdict
import math

import cv2
import numpy as np

# OpenCV HSV: H 0-179, S 0-255, V 0-255.  Brass is yellow-orange (~H 15-30).
# These are STARTING values; tune them with the debug image (see GUIDE.md).
DEFAULT_HSV_LOW = (12, 70, 70)
DEFAULT_HSV_HIGH = (35, 255, 255)


@dataclass
class HandleCandidate:
    u: float                 # blob centre, pixels
    v: float
    orientation: str         # 'horizontal' (drawer pull) or 'vertical' (door pull)
    angle_deg: float         # bar direction vs. image x axis, in (-90, 90]
    length_px: float
    thickness_px: float
    area_px: int
    depth_m: float
    length_m: float
    thickness_m: float
    xyz_cam: tuple           # optical frame: x right, y down, z forward (metres)
    bbox: tuple              # x, y, w, h

    @property
    def kind(self):
        return 'drawer' if self.orientation == 'horizontal' else 'door'

    def as_dict(self):
        return asdict(self)


def depth_to_meters(depth):
    """Accept 16UC1 millimetres or 32FC1 metres; return float32 metres, 0 = invalid."""
    d = np.asarray(depth)
    if np.issubdtype(d.dtype, np.integer):
        d = d.astype(np.float32) / 1000.0
    else:
        d = d.astype(np.float32, copy=True)
    d[~np.isfinite(d)] = 0.0
    d[d < 0] = 0.0
    return d


def brass_mask(image, hsv_low=DEFAULT_HSV_LOW, hsv_high=DEFAULT_HSV_HIGH, rgb=True,
               close_px=5):
    """Binary mask (uint8 0/255) of brass-coloured pixels."""
    code = cv2.COLOR_RGB2HSV if rgb else cv2.COLOR_BGR2HSV
    hsv = cv2.cvtColor(image, code)
    mask = cv2.inRange(hsv, np.array(hsv_low, np.uint8), np.array(hsv_high, np.uint8))
    # Close small gaps (bar + connectors), then drop single-pixel speckle.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((close_px, close_px), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    return mask


def _blob_shape(points_uv):
    """Principal-axis length, thickness (pixels) and bar angle of a blob."""
    pts = points_uv.astype(np.float64)
    centre = pts.mean(axis=0)
    centred = pts - centre
    if len(pts) < 3:
        return centre, 1.0, 1.0, 0.0
    evals, evecs = np.linalg.eigh(np.cov(centred.T))
    major = evecs[:, int(np.argmax(evals))]
    minor = np.array([-major[1], major[0]])
    length = np.ptp(centred @ major) + 1.0
    thickness = np.ptp(centred @ minor) + 1.0
    angle = math.degrees(math.atan2(major[1], major[0]))
    if angle <= -90.0:
        angle += 180.0
    elif angle > 90.0:
        angle -= 180.0
    return centre, float(length), float(thickness), float(angle)


def find_handles(image, depth_m, fx, fy, cx, cy, *, rgb=True,
                 hsv_low=DEFAULT_HSV_LOW, hsv_high=DEFAULT_HSV_HIGH,
                 min_area=25, min_elongation=2.5,
                 length_range=(0.05, 0.40), max_thickness=0.06,
                 depth_range=(0.25, 3.0), angle_tol_deg=25.0, mask=None):
    """Return a list of HandleCandidate found in the image.

    Rejection rules (each one removes a typical false positive):
      min_area / min_elongation : speckle and round brass-coloured things
      length_range (metres)     : counter tops and walls are too long, knobs too short
      max_thickness (metres)    : a handle bar is ~2 cm; big blobs are not handles
      angle_tol_deg             : only near-horizontal / near-vertical bars are kept
    """
    if mask is None:
        mask = brass_mask(image, hsv_low, hsv_high, rgb)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    found = []
    f_avg = 0.5 * (fx + fy)
    for label in range(1, n):
        x, y, w, h, area = stats[label]
        if area < min_area:
            continue
        sub = labels[y:y + h, x:x + w] == label
        rows, cols = np.nonzero(sub)
        pts = np.column_stack((cols + x, rows + y))          # (u, v)
        z_vals = depth_m[rows + y, cols + x]
        z_vals = z_vals[(z_vals > depth_range[0]) & (z_vals < depth_range[1])]
        if z_vals.size < max(5, 0.3 * len(pts)):
            continue                                          # no usable depth on this blob
        z = float(np.median(z_vals))

        centre, length_px, thick_px, angle = _blob_shape(pts)
        if length_px / thick_px < min_elongation:
            continue
        length_m = length_px * z / f_avg
        thick_m = thick_px * z / f_avg
        if not (length_range[0] <= length_m <= length_range[1]) or thick_m > max_thickness:
            continue

        if abs(angle) <= angle_tol_deg:
            orientation = 'horizontal'
        elif abs(angle) >= 90.0 - angle_tol_deg:
            orientation = 'vertical'
        else:
            continue

        u, v = float(centre[0]), float(centre[1])
        xyz = ((u - cx) * z / fx, (v - cy) * z / fy, z)
        found.append(HandleCandidate(u, v, orientation, angle, length_px, thick_px,
                                     int(area), z, length_m, thick_m, xyz,
                                     (int(x), int(y), int(w), int(h))))
    return found


def snap_to_axis(vec_xy):
    """Snap a 2D direction to the nearest map axis (+-x or +-y).

    Kitchen cabinet fronts are axis-aligned, so snapping removes the error of
    estimating a wall normal from one camera view.
    """
    x, y = vec_xy
    if abs(x) >= abs(y):
        return (math.copysign(1.0, x), 0.0)
    return (0.0, math.copysign(1.0, y))


def annotate(image_bgr, mask, candidates):
    """Debug overlay: mask in blue-ish tint plus boxes labelled drawer/door."""
    out = image_bgr.copy()
    out[mask > 0] = (0.5 * out[mask > 0] + 0.5 * np.array([255, 0, 255])).astype(np.uint8)
    for c in candidates:
        x, y, w, h = c.bbox
        colour = (0, 255, 0) if c.kind == 'drawer' else (0, 165, 255)
        cv2.rectangle(out, (x - 2, y - 2), (x + w + 2, y + h + 2), colour, 1)
        cv2.putText(out, f'{c.kind} {c.depth_m:.2f}m', (x, max(10, y - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, colour, 1, cv2.LINE_AA)
    return out
