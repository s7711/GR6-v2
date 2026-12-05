import unittest

from trigger import RecordingTrigger, navigate_active


class TestRecordingTrigger(unittest.TestCase):
    def setUp(self):
        self.t = RecordingTrigger(linger_s=10.0)

    def test_starts_on_the_first_active_tick(self):
        self.assertIsNone(self.t.update(False, 0.0))
        self.assertEqual(self.t.update(True, 1.0), "start")
        self.assertIsNone(self.t.update(True, 2.0))

    def test_stops_linger_s_after_the_last_active_tick(self):
        self.t.update(True, 0.0)
        self.assertIsNone(self.t.update(False, 5.0))
        self.assertIsNone(self.t.update(False, 9.9))
        self.assertEqual(self.t.update(False, 10.0), "stop")
        self.assertIsNone(self.t.update(False, 11.0))

    def test_a_pause_shorter_than_linger_stays_one_recording(self):
        """A job's pause between two paths mustn't split the recording."""
        self.assertEqual(self.t.update(True, 0.0), "start")
        self.assertIsNone(self.t.update(False, 3.0))
        self.assertIsNone(self.t.update(True, 8.0))
        self.assertIsNone(self.t.update(False, 17.0))
        self.assertEqual(self.t.update(False, 18.0), "stop")

    def test_disk_guard_stops_at_once_and_blocks_a_new_start(self):
        self.t.update(True, 0.0)
        self.assertEqual(self.t.update(True, 1.0, blocked=True), "stop")
        self.assertIsNone(self.t.update(True, 2.0, blocked=True))
        self.assertEqual(self.t.update(True, 3.0), "start")


class TestNavigateActive(unittest.TestCase):
    def test_running_is_active(self):
        self.assertTrue(navigate_active({"state": "running"}))

    def test_anything_else_is_not(self):
        for state in ("idle", "stopped_ok", "aborted", None):
            self.assertFalse(navigate_active({"state": state}))
        self.assertFalse(navigate_active({}))
        self.assertFalse(navigate_active(None))


if __name__ == "__main__":
    unittest.main()
