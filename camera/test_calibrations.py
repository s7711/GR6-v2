"""Tests for calibrations.py. Everything runs in a temporary folder:
camera/data and shared/camera-cal.yaml are the live robot's."""

import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

import calibrations


def make_session(data_dir, name, rms=None, images=2):
    d = Path(data_dir) / name
    d.mkdir()
    for i in range(images):
        (d / f"image{i}.jpg").write_bytes(b"jpeg")
    if rms is not None:
        fs = cv2.FileStorage(str(d / "calibration.yaml"), cv2.FILE_STORAGE_WRITE)
        fs.write("camera_matrix", np.eye(3) * rms)  # differs per session
        fs.write("rms_reprojection_error", rms)
        fs.release()
    return d


class CalibrationsTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        root = Path(self._tmp.name)
        self.data = root / "data"
        self.data.mkdir()
        self.active = root / "shared" / "active-cal.yaml"
        self.active.parent.mkdir()
        self.old = make_session(self.data, "cal_260719_100446", rms=0.18)
        self.new = make_session(self.data, "cal_261130_094315", rms=0.17)
        self.aborted = make_session(self.data, "cal_261130_093000", rms=None, images=5)

    def tearDown(self):
        self._tmp.cleanup()

    def test_lists_newest_first_with_details(self):
        sessions = calibrations.list_sessions(self.data, self.active)
        self.assertEqual([s["name"] for s in sessions], ["cal_261130_094315", "cal_261130_093000", "cal_260719_100446"])
        new = sessions[0]
        self.assertTrue(new["finished"])
        self.assertAlmostEqual(new["rms"], 0.17)
        self.assertEqual(new["image_count"], 2)
        self.assertFalse(sessions[1]["finished"])
        self.assertIsNone(sessions[1]["rms"])

    def test_other_folders_are_ignored(self):
        (self.data / "scratch").mkdir()
        (self.data / ".hidden").mkdir()
        names = [s["name"] for s in calibrations.list_sessions(self.data, self.active)]
        self.assertNotIn("scratch", names)
        self.assertNotIn(".hidden", names)

    def test_activate_copies_and_is_then_reported_active(self):
        self.assertIsNone(calibrations.active_name(self.data, self.active))
        calibrations.activate(self.data, "cal_260719_100446", self.active)
        self.assertEqual(self.active.read_bytes(), (self.old / "calibration.yaml").read_bytes())
        self.assertEqual(calibrations.active_name(self.data, self.active), "cal_260719_100446")
        calibrations.activate(self.data, "cal_261130_094315", self.active)
        self.assertEqual(calibrations.active_name(self.data, self.active), "cal_261130_094315")
        self.assertFalse((self.active.parent / ".active-cal.yaml.tmp").exists())

    def test_a_hand_made_active_file_matches_nothing(self):
        self.active.write_text("%YAML:1.0\n---\n")
        self.assertIsNone(calibrations.active_name(self.data, self.active))

    def test_activate_refuses_an_unfinished_session(self):
        with self.assertRaises(calibrations.NotFinished):
            calibrations.activate(self.data, "cal_261130_093000", self.active)
        self.assertFalse(self.active.exists())

    def test_notes_round_trip(self):
        calibrations.write_note(self.data, "cal_261130_094315", "  New ov5647 after the old module died \n")
        sessions = {s["name"]: s for s in calibrations.list_sessions(self.data, self.active)}
        self.assertEqual(sessions["cal_261130_094315"]["note"], "New ov5647 after the old module died")
        self.assertEqual(sessions["cal_260719_100446"]["note"], "")

    def test_delete_removes_the_folder(self):
        calibrations.delete(self.data, "cal_261130_093000", self.active)
        self.assertFalse(self.aborted.exists())

    def test_delete_refuses_the_active_one(self):
        calibrations.activate(self.data, "cal_261130_094315", self.active)
        with self.assertRaises(calibrations.ActiveCalibration):
            calibrations.delete(self.data, "cal_261130_094315", self.active)
        self.assertTrue(self.new.exists())

    def test_delete_refuses_the_session_being_captured(self):
        with self.assertRaises(calibrations.ActiveCalibration):
            calibrations.delete(self.data, "cal_261130_093000", self.active, busy_name="cal_261130_093000")
        self.assertTrue(self.aborted.exists())

    def test_bad_names_are_refused(self):
        for name in ("../shared", "cal_1/../x", "", "scratch"):
            with self.assertRaises(calibrations.InvalidName):
                calibrations.delete(self.data, name, self.active)
        with self.assertRaises(FileNotFoundError):
            calibrations.delete(self.data, "cal_111111_111111", self.active)


if __name__ == "__main__":
    unittest.main()
