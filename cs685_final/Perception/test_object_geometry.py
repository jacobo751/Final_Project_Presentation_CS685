import unittest
import numpy as np
import object_geometry as og


def scene():
    img = np.full((240, 320, 3), (120, 120, 120), np.uint8)       # grey RGB background
    img[80:200, 140:170] = (30, 90, 220)                          # blue "bottle"
    img[100:180, 220:260] = (240, 240, 240)                       # white "milk carton"
    depth = np.full((240, 320), 3.0, np.float32)
    depth[80:200, 140:170] = 1.2
    return img, depth


RANGES = {'water bottle': {'low': (100, 120, 80), 'high': (125, 255, 255), 'min_area': 300},
          'milk carton': {'low': (0, 0, 220), 'high': (179, 30, 255), 'min_area': 300}}


class ObjectTest(unittest.TestCase):
    def test_hsv_finds_both_objects(self):
        img, _ = scene()
        found = {d.label: d for d in og.HsvBackend(RANGES).detect(img)}
        self.assertEqual(set(found), {'water bottle', 'milk carton'})
        x0, y0, x1, y1 = found['water bottle'].box
        self.assertTrue(138 <= x0 <= 142 and 78 <= y0 <= 82 and 168 <= x1 <= 172 and 198 <= y1 <= 202)

    def test_box_to_camera_xyz_top_centre(self):
        img, depth = scene()
        det = [d for d in og.HsvBackend(RANGES).detect(img) if d.label == 'water bottle'][0]
        x, y, z = og.box_to_camera_xyz(det.box, depth, 300.0, 300.0, 160.0, 120.0)
        self.assertAlmostEqual(z, 1.2, places=2)
        self.assertAlmostEqual(x, (155 - 160) * 1.2 / 300, delta=0.01)
        self.assertAlmostEqual(y, (80 - 120) * 1.2 / 300, delta=0.01)     # top edge, above the optical axis

    def test_no_depth_returns_none(self):
        self.assertIsNone(og.box_to_camera_xyz((10, 10, 50, 50), np.zeros((100, 100), np.float32),
                                               300, 300, 50, 50))

    def test_registry_confirms_and_resets_on_jump(self):
        r = og.ObjectRegistry(min_hits=3)
        for _ in range(2):
            r.add('milk carton', (1.0, 2.0, 1.0))
        self.assertFalse(r.confirmed('milk carton'))
        r.add('milk carton', (1.02, 2.01, 1.0))
        self.assertTrue(r.confirmed('milk carton'))
        r.add('milk carton', (4.0, 2.0, 1.0))                  # far away: new track, unconfirmed
        self.assertFalse(r.confirmed('milk carton'))
        self.assertEqual(r.position('milk carton'), (4.0, 2.0, 1.0))


if __name__ == '__main__':
    unittest.main()
