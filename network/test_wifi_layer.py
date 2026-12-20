"""wifi_layer.py: scan log records -> WiFi map layers (throwaway folder)."""
import json
import shutil
import tempfile
import unittest
from pathlib import Path

import wifi_layer


class WifiLayerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _lines(self, key):
        return [json.loads(x) for f in (self.tmp / "layers" / key).glob("*.jsonl") for x in f.read_text().splitlines()]

    def test_a_scan_with_a_position_goes_on_strongest_and_each_ap(self):
        w = wifi_layer.WifiLayers(self.tmp)
        w.add({"t": 100.0, "lat": 52.0, "lon": -1.4, "Front hall": -67, "Stables": -79, "connected_bssid": "Front hall"})
        self.assertEqual(self._lines("wifi-strongest")[0]["points"], [[52.0, -1.4, -67]])
        self.assertEqual(self._lines("wifi-stables")[0]["points"], [[52.0, -1.4, -79]])
        meta = json.loads((self.tmp / "layers" / "wifi-front-hall" / "layer.json").read_text())
        self.assertEqual((meta["title"], meta["kind"], meta["timeless"]), ("WiFi: Front hall", "cells", True))
        self.assertFalse((self.tmp / "layers" / "wifi-connected-bssid").exists())

    def test_no_position_no_layer(self):
        w = wifi_layer.WifiLayers(self.tmp)
        w.add({"t": 100.0, "Front hall": -67})
        self.assertFalse((self.tmp / "layers").exists())

    def test_backfill_from_logs(self):
        logs = self.tmp / "logs"
        logs.mkdir()
        (logs / "a.jsonl").write_text(json.dumps({"t": 100.0, "lat": 52.0, "lon": -1.4, "Stables": -80}) + "\n"
                                      + json.dumps({"t": 104.0, "Stables": -81}) + "\nnot json\n")
        wifi_layer.WifiLayers(self.tmp).backfill(logs)
        self.assertEqual(len(self._lines("wifi-stables")), 1)


if __name__ == "__main__":
    unittest.main()
