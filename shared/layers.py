"""Map layers - the writer's side (see viewer/viewer-prd.md, "Map layers").

A service publishes what it knows about places as
`<service>/data/layers/<layer>/`: a `layer.json` saying how to show it,
and `*.jsonl` features (lat/lon degrees, `t` unix seconds). The viewer
discovers, prepares and draws them; writers only do the cheap part:

    lay = Layer(HERE / "data", "incidents", title="GR6-AI incidents", kind="features")
    lay.append({"t": time.time(), "lat": 52.2, "lon": -1.4, "outcome": "recovered"})
    lay.write_current([...])     # for current-state layers instead

Errors are logged, never raised - a layer is an extra, not something a
service's real work should ever fail on.
"""

import json
import logging
import os
import time
from pathlib import Path


class Layer:
    def __init__(self, data_dir, name, **meta):
        """data_dir: the service's own data/ folder. meta: layer.json's
        fields (title, kind, color, default_on, order, timeless, cell_m,
        value, image, bounds) - written now if different from what's there."""
        self.dir = Path(data_dir) / "layers" / name
        self.meta = meta
        try:
            self.dir.mkdir(parents=True, exist_ok=True)
            path = self.dir / "layer.json"
            old = json.loads(path.read_text()) if path.exists() else None
            if old != meta:
                _atomic_write(path, json.dumps(meta, indent=1) + "\n")
        except Exception:  # noqa: BLE001
            logging.exception("[layers] Couldn't set up layer %s", self.dir)

    def append(self, feature: dict):
        """Add one feature to its day's file (yymmdd.jsonl, local date of
        its "t", now if it has none)."""
        try:
            day = time.strftime("%y%m%d", time.localtime(feature.get("t") or time.time()))
            with open(self.dir / f"{day}.jsonl", "a") as f:
                f.write(json.dumps(feature, separators=(",", ":")) + "\n")
        except Exception:  # noqa: BLE001
            logging.exception("[layers] Couldn't append to %s", self.dir)

    def write_current(self, features):
        """Replace the layer's current state (current.jsonl), atomically."""
        try:
            _atomic_write(self.dir / "current.jsonl",
                          "".join(json.dumps(f, separators=(",", ":")) + "\n" for f in features))
        except Exception:  # noqa: BLE001
            logging.exception("[layers] Couldn't write %s", self.dir)

    def write_day(self, day: str, features):
        """Replace one day's file - for back-filling from old data."""
        try:
            _atomic_write(self.dir / f"{day}.jsonl",
                          "".join(json.dumps(f, separators=(",", ":")) + "\n" for f in features))
        except Exception:  # noqa: BLE001
            logging.exception("[layers] Couldn't write %s/%s", self.dir, day)


def _atomic_write(path: Path, text: str):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)
