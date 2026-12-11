"""Offline tests for handle_geometry.py (no ROS, no simulator).

    python3 -m unittest test_handle_geometry -v        (run from this folder)

The images are synthetic: brass bars on a dark-blue cabinet front, like the
scene.  They check the logic (orientation, depth, 3D point, false-positive
rejection), NOT how brass looks in your simulator's renderer -- tune the HSV
range with the debug image for that (GUIDE.md, step 3).
"""

import unittest

import cv2
import numpy as np

import handle_geometry as hg

FX = FY = 600.0
CX, CY = 320.0, 240.0
BRASS_RGB = (181, 166, 66)
BLUE_RGB = (20, 30, 90)


def blank(depth=0.8):
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = BLUE_RGB
    return img, np.full((480, 640), depth, np.float32)


def rect(img, cx, cy, w, h, colour=BRASS_RGB):
    x0, y0 = int(cx - w / 2), int(cy - h / 2)
    img[y0:y0 + h, x0:x0 + w] = colour


class HandleGeometryTest(unittest.TestCase):
    def detect(self, img, depth, **kw):
        return hg.find_handles(img, depth, FX, FY, CX, CY, **kw)

    def test_horizontal_bar_is_a_drawer_with_correct_3d_point(self):
        img, depth = blank(0.8)
        rect(img, 200, 300, 95, 15)             # 0.127 m x 0.02 m at 0.8 m
        found = self.detect(img, depth)
        self.assertEqual(len(found), 1)
        h = found[0]
        self.assertEqual((h.orientation, h.kind), ('horizontal', 'drawer'))
        self.assertAlmostEqual(h.length_m, 0.127, delta=0.01)
        x, y, z = h.xyz_cam
        self.assertAlmostEqual(x, (200 - CX) * 0.8 / FX, delta=0.003)
        self.assertAlmostEqual(y, (300 - CY) * 0.8 / FY, delta=0.003)
        self.assertAlmostEqual(z, 0.8, delta=1e-3)

    def test_vertical_bar_is_a_door(self):
        img, depth = blank(0.8)
        rect(img, 450, 200, 15, 180)            # 0.24 m x 0.02 m
        found = self.detect(img, depth)
        self.assertEqual([f.kind for f in found], ['door'])

    def test_both_at_once_and_rgb_vs_bgr(self):
        img, depth = blank(1.0)
        rect(img, 150, 350, 75, 12)
        rect(img, 480, 250, 12, 150)
        self.assertEqual(sorted(f.kind for f in self.detect(img, depth)), ['door', 'drawer'])
        bgr = img[:, :, ::-1].copy()
        self.assertEqual(len(self.detect(bgr, depth, rgb=False)), 2)

    def test_false_positives_are_rejected(self):
        img, depth = blank(0.8)
        rect(img, 320, 100, 500, 30)            # counter-top strip: 0.67 m long
        rect(img, 100, 400, 40, 40)             # square brass blob: not elongated
        img[10:12, 10:12] = BRASS_RGB           # speckle
        self.assertEqual(self.detect(img, depth), [])

    def test_blob_without_depth_is_ignored(self):
        img, depth = blank(0.8)
        rect(img, 200, 300, 95, 15)
        depth[:] = 0.0                          # depth holes everywhere
        self.assertEqual(self.detect(img, depth), [])

    def test_depth_holes_do_not_break_the_median(self):
        img, depth = blank(0.8)
        rect(img, 200, 300, 95, 15)
        depth[295:305, 180:200] = 0.0
        depth[300, 210] = np.nan
        found = self.detect(img, depth)
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0].depth_m, 0.8, delta=1e-3)

    def test_diagonal_bar_is_skipped(self):
        img, depth = blank(0.8)
        cv2.line(img, (100, 100), (200, 200), BRASS_RGB, 12)   # 45 degrees
        self.assertEqual(self.detect(img, depth), [])

    def test_shaded_brass_still_found(self):
        img, depth = blank(0.8)
        rect(img, 200, 300, 95, 15, colour=(95, 87, 34))        # darker brass
        self.assertEqual(len(self.detect(img, depth)), 1)

    def test_blue_cabinet_front_alone_gives_nothing(self):
        img, depth = blank(0.8)
        self.assertEqual(self.detect(img, depth), [])

    def test_depth_unit_conversion(self):
        mm = np.array([[800, 0]], np.uint16)
        np.testing.assert_allclose(hg.depth_to_meters(mm), [[0.8, 0.0]])
        m = np.array([[0.8, np.nan, -1.0]], np.float32)
        np.testing.assert_allclose(hg.depth_to_meters(m), [[0.8, 0.0, 0.0]])

    def test_snap_to_axis(self):
        self.assertEqual(hg.snap_to_axis((0.2, -0.9)), (0.0, -1.0))
        self.assertEqual(hg.snap_to_axis((-0.8, 0.3)), (-1.0, 0.0))


if __name__ == '__main__':
    unittest.main()
