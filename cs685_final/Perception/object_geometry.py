"""Find the water bottle / milk carton in a colour+depth image and keep a small registry.

No ROS imports.  Two detection backends share one interface, detect(image) -> [Detection]:
  * YoloWorldBackend : open-vocabulary YOLO-World (pip install ultralytics; downloads weights)
  * HsvBackend       : colour ranges you tune per object (works offline, needs tuning)
object_detector.py wraps this in a ROS node and publishes virtual ArUco markers.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from handle_geometry import depth_to_meters


@dataclass
class Detection:
    label: str
    box: tuple          # x0, y0, x1, y1 (pixels)
    score: float
    pixels: tuple = None   # (rows, cols) of the blob's pixels, when the backend has them (HSV)


class HsvBackend:
    """ranges = {label: {'low': (h,s,v), 'high': (h,s,v), 'min_area': px}}.  OpenCV HSV: H 0-179."""

    def __init__(self, ranges, rgb=True, max_blobs=1):
        # max_blobs > 1 returns the largest few blobs per label, so a size/height check can pick the right one
        # (in the simulator the faucet and the floor tiles are as dark as the water bottle).
        self.ranges, self.rgb, self.max_blobs = ranges, rgb, max_blobs

    def detect(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV if self.rgb else cv2.COLOR_BGR2HSV)
        out = []
        for label, rg in self.ranges.items():
            mask = cv2.inRange(hsv, np.array(rg['low'], np.uint8), np.array(rg['high'], np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
            n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
            if n <= 1:
                continue
            order = 1 + np.argsort(-stats[1:, cv2.CC_STAT_AREA])
            for i in order[:self.max_blobs]:
                x, y, w, h, area = stats[i]
                if area < rg.get('min_area', 300):
                    break
                out.append(Detection(label, (int(x), int(y), int(x + w), int(y + h)),
                                     float(min(1.0, area / (4.0 * rg.get('min_area', 300)))),
                                     np.nonzero(labels == i)))
        return out


class YoloWorldBackend:
    def __init__(self, labels, weights='yolov8s-worldv2.pt', conf=0.25, rgb=True):
        from ultralytics import YOLOWorld            # optional dependency
        self.model = YOLOWorld(weights)
        self.labels, self.conf, self.rgb = list(labels), conf, rgb
        self.model.set_classes(self.labels)

    def detect(self, image):
        bgr = image[:, :, ::-1] if self.rgb else image
        res = self.model.predict(np.ascontiguousarray(bgr), conf=self.conf, verbose=False)[0]
        out = []
        for b in res.boxes:
            x0, y0, x1, y1 = (float(v) for v in b.xyxy[0].tolist())
            out.append(Detection(self.labels[int(b.cls[0])], (int(x0), int(y0), int(x1), int(y1)),
                                 float(b.conf[0])))
        return out


def box_to_camera_xyz(box, depth_m, fx, fy, cx, cy, d_min=0.2, d_max=4.0, border=0.15):
    """3D top-centre of a detection in the camera optical frame.

    Depth = median of valid pixels in the middle of the box (the border is dropped so the
    background does not leak in).  The point is taken on the box's top edge: that is where
    the virtual marker goes, like the real marker on the jam-jar lid.
    Returns (x, y, z) or None when there is no usable depth.
    """
    x0, y0, x1, y1 = box
    bw, bh = x1 - x0, y1 - y0
    xa, xb = int(x0 + border * bw), int(x1 - border * bw)
    ya, yb = int(y0 + border * bh), int(y1 - border * bh)
    patch = depth_m[max(0, ya):max(1, yb), max(0, xa):max(1, xb)]
    vals = patch[(patch > d_min) & (patch < d_max)]
    if vals.size < 10:
        return None
    z = float(np.median(vals))
    u, v = 0.5 * (x0 + x1), float(y0)
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


class ObjectRegistry:
    """Confirmed object positions in the map frame, one entry per label."""

    def __init__(self, min_hits=4, merge_radius=0.30, window=15):
        self.min_hits, self.merge_radius, self.window = min_hits, merge_radius, window
        self.tracks = {}      # label -> {'samples': [[x,y,z],...], 'hits': n}

    def add(self, label, xyz):
        t = self.tracks.setdefault(label, {'samples': [], 'hits': 0})
        if t['samples']:
            cur = self.position(label)
            if math.hypot(xyz[0] - cur[0], xyz[1] - cur[1]) > self.merge_radius:
                # moved (someone picked it up) or a false hit: start over rather than average
                t['samples'], t['hits'] = [], 0
        t['samples'] = (t['samples'] + [list(xyz)])[-self.window:]
        t['hits'] += 1

    def position(self, label):
        t = self.tracks.get(label)
        if not t or not t['samples']:
            return None
        return tuple(float(v) for v in np.median(np.array(t['samples']), axis=0))

    def confirmed(self, label):
        t = self.tracks.get(label)
        return bool(t) and t['hits'] >= self.min_hits

    def reset(self, label=None):
        if label is None:
            self.tracks.clear()
        else:
            self.tracks.pop(label, None)

    def as_list(self):
        return [{'label': k, 'position': [round(c, 3) for c in self.position(k)], 'hits': t['hits'],
                 'confirmed': self.confirmed(k)} for k, t in self.tracks.items() if t['samples']]


def quat_to_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def blob_points(pixels, depth_m, fx, fy, cx, cy, d_min=0.2, d_max=4.0):
    """Camera-frame 3D points (N x 3) of a blob's pixels that have valid depth."""
    rows, cols = pixels
    z = depth_m[rows, cols]
    ok = (z > d_min) & (z < d_max)
    rows, cols, z = rows[ok], cols[ok], z[ok]
    return np.stack([(cols - cx) * z / fx, (rows - cy) * z / fy, z], axis=1)


def measure(points_map, camera_xy=None):
    """Size and place of an object from its points in the map frame (z up).
    Robust to stray pixels: 5th-95th percentiles. Returns None for too few points.
    With camera_xy, 'width' is measured across the line of sight only: depth noise along the line of
    sight made a 7 cm bottle measure 23 cm wide."""
    if len(points_map) < 15:
        return None
    lo, hi = np.percentile(points_map, 5, axis=0), np.percentile(points_map, 95, axis=0)
    centre = np.median(points_map, axis=0)
    if camera_xy is not None:
        d = centre[:2] - np.asarray(camera_xy, dtype=float)
        n = np.array([-d[1], d[0]]) / max(1e-6, float(np.hypot(*d)))
        across = points_map[:, :2] @ n
        width = float(np.percentile(across, 95) - np.percentile(across, 5))
    else:
        width = float(math.hypot(hi[0] - lo[0], hi[1] - lo[1]))
    return {'top': float(hi[2]), 'bottom': float(lo[2]), 'height': float(hi[2] - lo[2]),
            'width': width, 'xy': (float(centre[0]), float(centre[1]))}


def fits(m, spec):
    """spec = {'top': (min, max), 'height': (min, max), 'width': (min, max)}; a missing key means any."""
    return all(lo <= m[key] <= hi for key, (lo, hi) in spec.items())
