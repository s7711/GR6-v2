import unittest

from lost_hold import CLEAR, HOLDING, WHEELS_STILL_S, LostHold


def make():
    return LostHold(accuracy_m=0.30, hold_s=10.0, max_cycles=3, zupt_hz=0.5)


class TestLostHold(unittest.TestCase):
    def test_good_accuracy_or_no_news_never_starts(self):
        h = make()
        for t, acc in enumerate([0.05, 0.30, None, 0.2]):
            self.assertIsNone(h.update(acc, float(t)))
        self.assertEqual(h.state, CLEAR)

    def test_fixed_hold_then_resume_when_recovered(self):
        h = make()
        self.assertEqual(h.update(0.35, 0.0), "started")
        self.assertIsNone(h.update(0.10, 5.0))       # recovered early, but the hold is a fixed length
        self.assertEqual(h.state, HOLDING)
        self.assertAlmostEqual(h.remaining_s(5.0), 5.0)
        self.assertEqual(h.update(0.10, 10.0), "ended")
        self.assertEqual(h.state, CLEAR)

    def test_still_lost_holds_again_then_gives_up(self):
        h = make()
        self.assertEqual(h.update(0.5, 0.0), "started")
        self.assertEqual(h.update(0.5, 10.0), "again")
        self.assertEqual(h.cycle, 2)
        self.assertEqual(h.update(0.5, 20.0), "again")
        self.assertEqual(h.update(0.5, 30.0), "gave_up")
        self.assertEqual(h.state, CLEAR)

    def test_no_news_at_the_end_of_a_hold_counts_as_still_lost(self):
        h = make()
        h.update(0.5, 0.0)
        self.assertEqual(h.update(None, 10.0), "again")

    def test_zupt_only_once_wheels_are_still_and_at_the_set_rate(self):
        h = make()
        self.assertFalse(h.zupt_due(0.0, 0.0, 0.0))  # not holding
        h.update(0.5, 0.0)
        self.assertFalse(h.zupt_due(0.2, 0.0, 0.1))  # still rolling
        self.assertFalse(h.zupt_due(0.0, 0.0, 0.5))  # stopped, but not for long enough yet
        self.assertTrue(h.zupt_due(0.0, 0.0, 0.5 + WHEELS_STILL_S))
        self.assertFalse(h.zupt_due(0.0, 0.0, 2.0 + WHEELS_STILL_S))   # 0.5 Hz: one per 2 s
        self.assertTrue(h.zupt_due(0.0, 0.0, 2.5 + WHEELS_STILL_S))
        self.assertEqual(h.zupts_sent, 2)

    def test_a_wheel_moving_restarts_the_still_timer(self):
        h = make()
        h.update(0.5, 0.0)
        h.zupt_due(0.0, 0.0, 0.0)
        self.assertFalse(h.zupt_due(0.0, 0.05, 0.9))   # a wheel turning (stall, push)
        self.assertFalse(h.zupt_due(0.0, 0.0, 1.5))    # still-timer restarted at 1.5
        self.assertTrue(h.zupt_due(0.0, 0.0, 1.5 + WHEELS_STILL_S))

    def test_missing_wheel_speeds_never_send(self):
        h = make()
        h.update(0.5, 0.0)
        for t in range(10):
            self.assertFalse(h.zupt_due(None, 0.0, float(t)))

    def test_reset_clears(self):
        h = make()
        h.update(0.5, 0.0)
        h.reset()
        self.assertEqual(h.state, CLEAR)
        self.assertEqual(h.update(0.5, 1.0), "started")


if __name__ == "__main__":
    unittest.main()
