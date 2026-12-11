import unittest

from bg_camera import GAIN_STEP, next_gain


class NextGainTest(unittest.TestCase):
    def step(self, gain, exposure_ms):
        return next_gain(gain, exposure_ms, min_gain=4.0, max_gain=10.0, raise_above_ms=5.0, lower_below_ms=2.0)

    def test_long_exposure_raises_the_gain(self):
        self.assertAlmostEqual(self.step(4.0, 8.0), 4.0 * GAIN_STEP)

    def test_raise_stops_at_the_maximum(self):
        self.assertEqual(self.step(9.0, 8.0), 10.0)
        self.assertIsNone(self.step(10.0, 30.0))

    def test_short_exposure_lowers_it_but_not_below_the_configured_gain(self):
        self.assertAlmostEqual(self.step(9.0, 1.0), 9.0 / GAIN_STEP)
        self.assertEqual(self.step(5.0, 1.0), 4.0)
        self.assertIsNone(self.step(4.0, 0.5))

    def test_in_between_leaves_it(self):
        self.assertIsNone(self.step(6.0, 3.0))

    def test_one_step_cannot_cross_both_thresholds(self):
        # Raised at just over 5 ms: the exposure falls by GAIN_STEP to ~3.3 ms, not under 2.
        gain = self.step(4.0, 5.01)
        self.assertIsNone(self.step(gain, 5.01 / GAIN_STEP))


if __name__ == "__main__":
    unittest.main()
