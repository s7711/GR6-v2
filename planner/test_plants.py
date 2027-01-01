import math
import tempfile
import unittest
from pathlib import Path

import json

from plants import PlantStore, estimate_target, history

JPEG = b"\xff\xd8fake"
DEFAULTS = {"amount_l": 1.0}


class EstimateTargetTest(unittest.TestCase):
    def phone(self, **kw):
        d = {"lat": 52.0, "lon": -1.0, "accuracy_m": 4.0, "heading_deg": 90.0}
        d.update(kw)
        return d

    def test_east_two_metres(self):
        t = estimate_target(self.phone(), 2.0)
        self.assertAlmostEqual(t["lat"], 52.0, places=7)
        east_m = math.radians(t["lon"] + 1.0) * 6378137.0 * math.cos(math.radians(52.0))
        self.assertAlmostEqual(east_m, 2.0, places=3)
        self.assertEqual(t["sigma_m"], 5.0)

    def test_north(self):
        t = estimate_target(self.phone(heading_deg=0.0), 2.0)
        north_m = math.radians(t["lat"] - 52.0) * 6378137.0
        self.assertAlmostEqual(north_m, 2.0, places=3)
        self.assertAlmostEqual(t["lon"], -1.0, places=9)

    def test_no_heading_widens(self):
        t = estimate_target(self.phone(heading_deg=None), 2.0)
        self.assertEqual((t["lat"], t["lon"], t["sigma_m"]), (52.0, -1.0, 7.0))

    def test_no_position(self):
        self.assertIsNone(estimate_target(self.phone(lat=None), 2.0)["lat"])


class StoreTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = PlantStore(Path(self.tmp.name))

    def tearDown(self):
        self.tmp.cleanup()

    def test_create_update_delete(self):
        p = self.store.create(JPEG, b"", {"name": " Bucket ", "lat": "52", "lon": "-1", "heading_deg": "nan"}, DEFAULTS, 2.0)
        self.assertEqual(p["name"], "Bucket")
        self.assertTrue(p["on"])
        self.assertIsNone(p["phone"]["heading_deg"])          # NaN from the page is dropped
        self.assertEqual(self.store.photo_path(p["id"], "thumb").read_bytes(), JPEG)   # no thumb: the photo
        p = self.store.update(p["id"], {"on": False, "amount_l": 0.5})
        self.assertEqual((p["on"], p["amount_l"]), (False, 0.5))
        with self.assertRaises(ValueError):
            self.store.update(p["id"], {"amount_l": 0.7})
        self.store.delete(p["id"])
        self.assertEqual(self.store.list(), [])
        self.assertEqual(len(list((Path(self.tmp.name) / "deleted").iterdir())), 1)

    def test_bad_ids(self):
        for pid in ("../x", "", "abc", "261227_120000/../../etc"):
            with self.assertRaises(KeyError):
                self.store.get(pid)

    def _plant_with_visits(self):
        p = self.store.create(JPEG, b"", {"name": "Daisy", "lat": "52", "lon": "-1", "heading_deg": "90"}, DEFAULTS, 2.0)
        self.store.add_visit(p["id"], {"outcome": "watered", "litres": 1.0, "park": [52.0, -1.00001]}, photo=JPEG,
                             found={"lat": 52.00001, "lon": -1.0, "sigma_m": 0.05})
        p = self.store.add_visit(p["id"], {"outcome": "watered", "litres": 1.0},
                                 found={"lat": 52.00005, "lon": -1.0, "sigma_m": 0.04})
        return p

    def test_every_fix_is_kept_and_the_newest_is_the_best_guess(self):
        p = self._plant_with_visits()
        self.assertEqual(p["found"]["lat"], 52.00005)
        self.assertEqual([v["found"]["lat"] for v in p["visits"]], [52.00001, 52.00005])
        photo = p["visits"][0]["photo"]
        self.assertTrue(self.store.visit_photo_path(p["id"], photo).is_file())
        with self.assertRaises(KeyError):
            self.store.visit_photo_path(p["id"], "../plant.yaml")

    def test_wrong_plant_falls_back_to_the_previous_fix_then_the_phone(self):
        p = self._plant_with_visits()
        p = self.store.mark_visit(p["id"], 1, True)
        self.assertEqual(p["found"]["lat"], 52.00001)       # the older visit's fix
        p = self.store.mark_visit(p["id"], 0, True)
        self.assertNotIn("found", p)                         # back to the phone photo's estimate
        p = self.store.mark_visit(p["id"], 1, False)
        self.assertEqual(p["found"]["lat"], 52.00005)
        with self.assertRaises(KeyError):
            self.store.mark_visit(p["id"], 5, True)

    def test_a_survey_is_the_newest_fix_until_a_later_visit(self):
        p = self._plant_with_visits()
        p = self.store.add_survey(p["id"], {"lat": 52.0001, "lon": -1.0, "sigma_m": 0.05}, "orbit")
        self.assertEqual(p["found"]["lat"], 52.0001)
        p = self.store.mark_visit(p["id"], 0, True)          # recomputing keeps the survey (newest)
        self.assertEqual(p["found"]["lat"], 52.0001)
        self.assertIn("survey", [x["kind"] for x in history(p, Path(self.tmp.name) / "none")["positions"]])

    def test_history_gathers_visits_looks_and_positions(self):
        p = self._plant_with_visits()
        looks = Path(self.tmp.name) / "looks"
        looks.mkdir()
        for stamp, pid in (("261229_100000", p["id"]), ("261229_100100", "261229_000000")):
            (looks / f"{stamp}.json").write_text(json.dumps({
                "plant_id": pid, "find": {"in_view": True, "box": [1, 2, 3, 4], "frame_size": [640, 480], "note": "a daisy"},
                "ground": {"lat": 52.00002, "lon": -1.0, "sigma_m": 0.3, "range_m": 1.5},
                "nav": {"Lat": 0.9075712, "Lon": -0.0174533}}))
            (looks / f"{stamp}.jpg").write_bytes(JPEG)
        from plants import mark_look
        mark_look(looks, "261229_100000", True)
        h = history(self.store.get(p["id"]), looks)
        self.assertTrue(h["looks"][0]["wrong"])
        # a wrong look stays on the map, flagged, so it can be seen but not used
        self.assertEqual([q["wrong"] for q in h["positions"] if q["kind"] == "look"], [True])
        mark_look(looks, "261229_100000", False)
        p = self.store.mark_visit(p["id"], 1, True)
        h = history(self.store.get(p["id"]), looks)
        self.assertEqual([v["wrong"] for v in h["visits"]], [False, True])
        self.assertEqual([lk["stamp"] for lk in h["looks"]], ["261229_100000"])   # only this plant's
        self.assertTrue(h["looks"][0]["has_frame"])
        kinds = sorted(x["kind"] for x in h["positions"])
        self.assertEqual(kinds, ["estimate", "fix", "fix", "look", "park", "phone"])
        self.assertEqual(h["best"]["source"], "robot")
        self.assertEqual(h["best"]["lat"], 52.00001)


if __name__ == "__main__":
    unittest.main()


class AfterCheckAndNotesTest(unittest.TestCase):
    """2027-01-01: Haiku's after-photo check, plant notes."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = PlantStore(Path(self.tmp.name))
        self.p = self.store.create(JPEG, b"", {"name": "Daisy", "lat": "52", "lon": "-1", "heading_deg": "90"}, DEFAULTS, 2.0)

    def tearDown(self):
        self.tmp.cleanup()

    def test_verdicts(self):
        from robot_client import after_check
        self.assertEqual(after_check({"ok": True, "in_view": True, "confidence": 0.9})["verdict"], "same")
        self.assertEqual(after_check({"ok": True, "in_view": True, "confidence": 0.45})["verdict"], "unsure")
        self.assertEqual(after_check({"ok": True, "in_view": True, "confidence": 0.1})["verdict"], "not_same")
        self.assertEqual(after_check({"ok": True, "in_view": False, "confidence": 0.9})["verdict"], "not_same")
        self.assertEqual(after_check({"ok": False, "reason": "daily spend limit"})["verdict"], "unchecked")
        self.assertEqual(after_check(None)["verdict"], "unchecked")

    def test_wrong_fix_not_used_until_marked_not_wrong(self):
        pid = self.p["id"]
        good = {"lat": 52.0, "lon": -1.0, "sigma_m": 0.05}
        self.store.add_visit(pid, {"outcome": "watered"}, found=good)
        bad = {"lat": 52.0001, "lon": -1.0, "sigma_m": 0.03}
        p = self.store.add_visit(pid, {"outcome": "watered", "wrong_plant": True, "wrong_by": "Haiku after-photo check"},
                                 found=bad, use_found=False)
        self.assertEqual(p["found"]["lat"], 52.0)                 # the good fix is still the best guess
        self.assertEqual(p["visits"][-1]["found"]["lat"], 52.0001)  # but the wrong one is kept in the history
        p = self.store.mark_visit(pid, 1, False)                  # Ben: "Not wrong"
        self.assertEqual(p["found"]["lat"], 52.0001)

    def test_notes(self):
        p = self.store.update(self.p["id"], {"notes": "  next to the hose reel  "})
        self.assertEqual(p["notes"], "next to the hose reel")
        self.assertEqual(len(self.store.update(self.p["id"], {"notes": "x" * 999})["notes"]), 300)
