"""Tests for viewer's auto-discovery and generic log API — no real
service directories are touched, `app.REPO_ROOT` is redirected to a
throwaway tree of fake `<service>/data/logs/*.jsonl` files (same
"redirect the module-level dir constant" pattern as waterbutt's own
test_app.py)."""

import json
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import requests

import app


class ViewerAppTestCase(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        app.REPO_ROOT = self.tmp
        self.client = app.app.test_client()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _write_log(self, service, filename, lines):
        logs_dir = self.tmp / service / "data" / "logs"
        logs_dir.mkdir(parents=True, exist_ok=True)
        (logs_dir / filename).write_text("\n".join(json.dumps(line) for line in lines) + "\n")

    def test_discover_sources_finds_only_dirs_with_data_logs(self):
        self._write_log("navigate", "run.jsonl", [{"t": 1.0}])
        (self.tmp / "shared").mkdir()  # excluded even if it somehow had data/logs
        (self.tmp / "camera").mkdir()  # a real service dir, but no data/logs - not a source
        sources = app.discover_sources()
        self.assertEqual(set(sources.keys()), {"navigate"})

    def test_excluded_dirs_never_become_sources(self):
        for name in ("shared", "venv", "viewer"):
            self._write_log(name, "x.jsonl", [{"t": 1.0}])
        self.assertEqual(app.discover_sources(), {})

    def test_api_logs_lists_every_discovered_source(self):
        self._write_log("navigate", "260830_1.jsonl", [{"t": 10.0, "lat": 1.0}, {"t": 20.0, "lat": 1.1}])
        self._write_log("drive", "260830_2.jsonl", [{"t": 15.0}])
        resp = self.client.get("/api/logs")
        data = resp.get_json()
        self.assertEqual(set(data.keys()), {"navigate", "drive"})
        self.assertEqual(data["navigate"][0]["line_count"], 2)
        self.assertEqual(data["navigate"][0]["start_t"], 10.0)
        self.assertEqual(data["navigate"][0]["end_t"], 20.0)

    def test_api_log_file_serves_raw_contents(self):
        self._write_log("navigate", "260830_1.jsonl", [{"t": 10.0}])
        resp = self.client.get("/api/logs/navigate/260830_1.jsonl")
        self.assertEqual(resp.status_code, 200)
        self.assertIn(b'"t": 10.0', resp.data)

    def test_api_log_file_404s_for_unknown_source_or_file(self):
        self._write_log("navigate", "260830_1.jsonl", [{"t": 10.0}])
        self.assertEqual(self.client.get("/api/logs/no-such-service/x.jsonl").status_code, 404)
        self.assertEqual(self.client.get("/api/logs/navigate/no-such-file.jsonl").status_code, 404)

    def test_api_log_file_blocks_path_traversal(self):
        self._write_log("navigate", "260830_1.jsonl", [{"t": 10.0}])
        resp = self.client.get("/api/logs/navigate/..%2F..%2Fapp.py")
        self.assertEqual(resp.status_code, 404)

    def test_home_page_renders(self):
        resp = self.client.get("/")
        self.assertEqual(resp.status_code, 200)


class ScaleFactorMapPseudoFileTestCase(unittest.TestCase):
    """wheelspeed's scale-factor map (see app.py's own comment) shows up
    as a pseudo-file "map" inside wheelspeed's own folder, proxied live
    from wheelspeed rather than read off disk."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        app.REPO_ROOT = self.tmp
        self.client = app.app.test_client()
        (self.tmp / "wheelspeed" / "data" / "logs").mkdir(parents=True)
        (self.tmp / "wheelspeed" / "data" / "logs" / "260914_1.jsonl").write_text('{"t": 1.0}\n')

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_api_logs_lists_the_map_pseudo_entry_first(self):
        with patch.object(app, "_fetch_scale_factor_cells", return_value=[{"lat": 1.0, "lon": 2.0, "mean": 1.1}] * 3):
            data = self.client.get("/api/logs").get_json()
        entry = data["wheelspeed"][0]
        self.assertEqual(entry["filename"], "map")
        self.assertTrue(entry["is_map"])
        self.assertEqual(entry["line_count"], 3)
        self.assertIsNone(entry["start_t"])

    def test_api_logs_lists_the_map_entry_with_zero_count_when_wheelspeed_unreachable(self):
        with patch.object(app, "_fetch_scale_factor_cells", side_effect=requests.exceptions.ConnectionError()):
            data = self.client.get("/api/logs").get_json()
        entry = data["wheelspeed"][0]
        self.assertEqual(entry["filename"], "map")
        self.assertEqual(entry["line_count"], 0)

    def test_api_log_file_proxies_the_map_as_jsonl(self):
        cells = [{"lat": 1.0, "lon": 2.0, "mean": 1.1}, {"lat": 3.0, "lon": 4.0, "mean": 0.9}]
        with patch.object(app, "_fetch_scale_factor_cells", return_value=cells):
            resp = self.client.get("/api/logs/wheelspeed/map")
        self.assertEqual(resp.status_code, 200)
        lines = [json.loads(l) for l in resp.get_data(as_text=True).splitlines()]
        self.assertEqual(lines, cells)

    def test_api_log_file_502s_for_the_map_when_wheelspeed_unreachable(self):
        with patch.object(app, "_fetch_scale_factor_cells", side_effect=requests.exceptions.ConnectionError()):
            resp = self.client.get("/api/logs/wheelspeed/map")
        self.assertEqual(resp.status_code, 502)


class MapLayersTestCase(unittest.TestCase):
    """Layers written with shared/layers.py into a throwaway tree, read back
    through the viewer's API (see viewer-prd.md "Map layers")."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        app.REPO_ROOT = self.tmp
        self.client = app.app.test_client()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _layer(self, service, name, **meta):
        from shared.layers import Layer
        return Layer(self.tmp / service / "data", name, **meta)

    def test_layers_are_discovered_and_summarised(self):
        self._layer("gr6-ai", "incidents", title="Incidents", kind="features").append({"t": 100.0, "lat": 52.0, "lon": -1.4})
        self._layer("shared", "nope", kind="features")          # excluded dir
        (self.tmp / "camera" / "data" / "layers" / "bad").mkdir(parents=True)   # no layer.json
        data = self.client.get("/api/layers").get_json()
        self.assertEqual([l["id"] for l in data], ["gr6-ai/incidents"])
        self.assertEqual((data[0]["title"], data[0]["kind"], data[0]["files"]), ("Incidents", "features", 1))

    def test_features_since_and_thinning(self):
        lay = self._layer("recorder", "tracks", kind="features")
        lay.append({"t": 100.0, "line": [[52.0, -1.4], [52.0000001, -1.4], [52.00001, -1.4]], "rec": "a"})
        lay.append({"t": 200.0, "lat": 52.0, "lon": -1.4})
        all_ = self.client.get("/api/layers/recorder/tracks").get_json()
        self.assertEqual(len(all_), 2)
        self.assertEqual(len(all_[0]["line"]), 2)                # the 1 cm step is dropped, ends kept
        recent = self.client.get("/api/layers/recorder/tracks?since=150").get_json()
        self.assertEqual([f["t"] for f in recent], [200.0])

    def test_cells_merge_keeping_the_latest(self):
        lay = self._layer("obstacle-geometry", "obstacles", kind="cells", cell_m=0.05)
        lay.append({"t": 100.0, "points": [[52.0, -1.4, 0.1], [52.001, -1.4, 0.2]]})
        lay.append({"t": 200.0, "points": [[52.0000001, -1.4, 0.3]]})   # same 5 cm cell, seen again
        cells = self.client.get("/api/layers/obstacle-geometry/obstacles").get_json()
        self.assertEqual(len(cells), 2)
        newest = max(cells, key=lambda c: c["t"])
        self.assertEqual((newest["t"], newest["v"]), (200.0, 0.3))
        self.assertEqual(len(self.client.get("/api/layers/obstacle-geometry/obstacles?since=150").get_json()), 1)

    def test_timeless_layers_ignore_since(self):
        self._layer("gr6-ai", "boundary", kind="features", timeless=True).write_current(
            [{"t": 1.0, "polygon": [[52.0, -1.4], [52.001, -1.4], [52.001, -1.401]]}])
        self.assertEqual(len(self.client.get("/api/layers/gr6-ai/boundary?since=1e9").get_json()), 1)

    def test_a_changed_file_is_prepared_again(self):
        lay = self._layer("gr6-ai", "incidents", kind="features")
        lay.append({"t": 100.0, "lat": 52.0, "lon": -1.4})
        self.assertEqual(len(self.client.get("/api/layers/gr6-ai/incidents").get_json()), 1)
        lay.append({"t": 101.0, "lat": 52.0, "lon": -1.4})
        self.assertEqual(len(self.client.get("/api/layers/gr6-ai/incidents").get_json()), 2)

    def test_image_and_unknown_layers(self):
        lay = self._layer("vision-maps", "map-x", kind="image", image="map.png",
                          bounds={"north": 1, "south": 0, "east": 1, "west": 0})
        self.assertEqual(self.client.get("/api/layers/vision-maps/map-x/image").status_code, 404)  # not drawn yet
        (lay.dir / "map.png").write_bytes(b"\x89PNG fake")
        self.assertEqual(self.client.get("/api/layers/vision-maps/map-x/image").status_code, 200)
        self.assertEqual(self.client.get("/api/layers/vision-maps/nope").status_code, 404)
        self._layer("vision-maps", "evil", kind="image", image="../../../etc/passwd")
        self.assertEqual(self.client.get("/api/layers/vision-maps/evil/image").status_code, 404)


if __name__ == "__main__":
    unittest.main()
