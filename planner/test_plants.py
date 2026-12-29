import math
import tempfile
import unittest
from pathlib import Path

from plants import PlantStore, estimate_target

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


if __name__ == "__main__":
    unittest.main()
