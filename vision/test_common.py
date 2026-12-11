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


if __name__ == "__main__":
    unittest.main()
