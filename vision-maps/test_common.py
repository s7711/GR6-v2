import math
import unittest

import cv2
import numpy as np

import common

# A lens like the grid1 map's: its distortion folds back at wide angles.
K = np.array([[629.0, 0, 320], [0, 634.0, 240], [0, 0, 1]])
D = np.array([0.067, -0.1235, 0.0003, 0.0, -0.2933])


class ViewConeTest(unittest.TestCase):
    def setUp(self):
        self.lim = common.view_limits(K, D)

    def test_folded_back_point_is_outside_the_cone(self):
        X = np.array([[1.0, 0.0, 1.0]])                # 45 deg off axis
        u = cv2.projectPoints(X, np.zeros(3), np.zeros(3), K, D)[0].ravel()[0]
        self.assertLess(u, 640 + 100)                  # projectPoints would put it near the image
        self.assertFalse(common.in_view_cone(X, self.lim)[0])

    def test_image_corners_and_centre_are_inside(self):
        corners = np.array([[0, 0], [639, 0], [0, 479], [639, 479], [320, 240]], np.float64)
        xn = cv2.undistortPoints(corners.reshape(-1, 1, 2), K, D).reshape(-1, 2)
        X = np.c_[xn * 5.0, np.full(len(xn), 5.0)]
        self.assertTrue(common.in_view_cone(X, self.lim).all())

    def test_behind_or_too_close_is_outside(self):
        self.assertFalse(common.in_view_cone(np.array([[0, 0, -2.0], [0, 0, 0.3]]), self.lim).any())


class GeodeticTest(unittest.TestCase):
    def test_ned_round_trip(self):
        lat0, lon0 = math.radians(52.0), math.radians(-1.5)
        p = np.array([12.3, -4.5, -100.0])
        lat, lon, alt = common.ned_to_geodetic(p, lat0, lon0)
        nav = {"Lat": lat, "Lon": lon, "Alt": alt, "Heading": 0.0, "Pitch": 0.0, "Roll": 0.0}
        p_cam, _ = common.camera_pose(nav, lat0, lon0)
        lever = common.coords.hpr_to_dcm(0.0, 0.0, 0.0) @ common.cfg_d_xc_b
        np.testing.assert_allclose(p_cam - lever, p, atol=1e-9)


def _frame(gps_s, acc=0.01, gnss=24, ins=4, exposure_us=3000, gain=4.0):
    return {"gps_s": gps_s, "file": f"frames/{gps_s}.jpg", "exposure_us": exposure_us, "gain": gain,
            "nav": {"Lat": 0.9, "Lon": -0.02, "Alt": 100.0, "Heading": 0.0, "Pitch": 0.0, "Roll": 0.0,
                    "Wx": 0.0, "Wy": 0.0, "Wz": 0.0, "InsNavMode": ins, "GnssPosMode": gnss,
                    "NorthAcc": acc, "EastAcc": acc}}


class FrameQualityTest(unittest.TestCase):
    def test_good_frame(self):
        self.assertTrue(common.good_frame(_frame(1)))

    def test_gnss_disabled_is_not_good(self):
        self.assertFalse(common.good_frame(_frame(1, gnss=0)))

    def test_poor_ins_accuracy_is_not_good(self):
        self.assertFalse(common.good_frame(_frame(1, acc=0.2)))

    def test_ins_not_locked_is_not_good(self):
        self.assertFalse(common.good_frame(_frame(1, ins=2)))

    def test_dark_frame_is_not_good(self):
        self.assertFalse(common.good_frame(_frame(1, exposure_us=30000, gain=4.0)))


class LoadRowsTest(unittest.TestCase):
    def setUp(self):
        import json
        import tempfile
        from pathlib import Path
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        for name, frames in (("rec_a", [_frame(10), _frame(20, gnss=0), _frame(30)]),
                             ("rec_b", [_frame(40), _frame(50, exposure_us=40000)])):
            (self.dir / name).mkdir()
            (self.dir / name / "frames.jsonl").write_text("".join(json.dumps(f) + "\n" for f in frames))

    def tearDown(self):
        self.tmp.cleanup()

    def test_window_keeps_only_frames_inside_it(self):
        rows = common.load_rows(self.dir, windows={"rec_a": [15, None]})
        self.assertEqual([r["gps_s"] for r in rows], [20, 30, 40, 50])

    def test_quality_drops_poor_frames(self):
        rows = common.load_rows(self.dir, quality=True)
        self.assertEqual([r["gps_s"] for r in rows], [10, 30, 40])

    def test_without_options_nothing_is_dropped(self):
        self.assertEqual(len(common.load_rows(self.dir)), 5)


class TestRbSwapped(unittest.TestCase):
    def test_phone_walk_frames_not_swapped(self):
        self.assertIs(common.rb_swapped("phone-walk-261231"), False)


if __name__ == "__main__":
    unittest.main()
