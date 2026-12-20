"""WiFi signal as map layers (viewer's Map page - see viewer/viewer-prd.md
"Map layers"): from each scan that has a position, the strongest signal
heard ("WiFi: strongest") and each access point's own signal ("WiFi:
<name>"), in dBm on 1 m cells. Timeless: the latest reading per cell
shows, whatever the Map page's age filter says.

The scanner adds each scan as it's logged (scanner._scan_log_writer_loop).
To build the layers from the scan logs written before that, or rebuild:

    python3 network/wifi_layer.py
"""

import json
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from shared.layers import Layer  # noqa: E402

CELL_M = 1.0
SCALE = {"field": "signal", "unit": "dBm", "min": -80, "max": -35, "ramp": "sequential"}   # 261220 logs: -75 to -37
NOT_APS = {"t", "lat", "lon", "connected_bssid"}


def _slug(name):
    return re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-") or "ap"


class WifiLayers:
    def __init__(self, data_dir: Path):
        self.data_dir = Path(data_dir)
        self._layers = {}

    def _layer(self, key, title, order):
        lay = self._layers.get(key)
        if lay is None:
            lay = Layer(self.data_dir, key, title=title, kind="cells", timeless=True, default_on=False,
                        cell_m=CELL_M, order=order, value=SCALE)
            self._layers[key] = lay
        return lay

    def features(self, record):
        """{layer key: (title, order, feature)} for one scan log record, or {}
        without a position or any access point."""
        if record.get("lat") is None or record.get("lon") is None:
            return {}
        aps = {k: v for k, v in record.items() if k not in NOT_APS and isinstance(v, (int, float))}
        if not aps:
            return {}
        t = record.get("t") or time.time()
        lat, lon = round(record["lat"], 8), round(record["lon"], 8)
        out = {"wifi-strongest": ("WiFi: strongest", 3, {"t": t, "points": [[lat, lon, max(aps.values())]]})}
        for name, dbm in aps.items():
            out[f"wifi-{_slug(name)}"] = (f"WiFi: {name}", 2, {"t": t, "points": [[lat, lon, dbm]]})
        return out

    def add(self, record):
        for key, (title, order, feat) in self.features(record).items():
            self._layer(key, title, order).append(feat)

    def backfill(self, logs_dir: Path):
        days = {}
        for path in sorted(Path(logs_dir).glob("*.jsonl")):
            for raw in path.read_text().splitlines():
                try:
                    record = json.loads(raw)
                except ValueError:
                    continue
                for key, (title, order, feat) in self.features(record).items():
                    day = time.strftime("%y%m%d", time.localtime(feat["t"]))
                    days.setdefault((key, title, order), {}).setdefault(day, []).append(feat)
        for (key, title, order), by_day in days.items():
            lay = self._layer(key, title, order)
            for day, feats in sorted(by_day.items()):
                lay.write_day(day, feats)
            print(key, sum(len(f) for f in by_day.values()), "scans")


if __name__ == "__main__":
    WifiLayers(HERE / "data").backfill(HERE / "data" / "logs")
