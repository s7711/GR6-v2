"""Copy the raw 100 Hz NCOM for a recording's span out of oxts-nav's raw
logs, which are deleted after 2 days - see recorder-prd.md's "What a
recording holds".

oxts-nav writes `raw-logs/<YYMMDD_HHMMSS>.ncom` (local start time),
rotating hourly, as the bare 72-byte packets it received. A file covers
from its name's time to its last write (mtime), so only the files that
overlap the span are opened. Each packet is decoded with ncomrx just far
enough to know its GPS time, and kept if that falls inside the span.
About 46 us per packet on the Pi 4 - ~17 s per hour of file - so the
caller runs this in a low-priority thread.

Packets before the decoder has a GPS time (it needs a status packet
with the GPS minutes first, normally within the first few) are skipped.
"""

import datetime
import sys
import time
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent.parent / "oxts-nav"))  # appended: oxts-nav has its own app.py
from ncomrx import NcomRx  # noqa: E402

from timebase import gps_datetime_to_gps_s  # noqa: E402

PACKET_SIZE = 72
SYNC = 0xE7


def file_start_wall(path: Path):
    """The local wall-clock time in an oxts-nav raw log's name, or None."""
    try:
        return time.mktime(time.strptime(path.stem, "%y%m%d_%H%M%S"))
    except ValueError:
        return None


def overlapping_files(raw_dir: Path, start_wall: float, end_wall: float, slack_s: float = 120.0) -> list:
    """Raw logs whose [name time, mtime] overlaps [start_wall, end_wall],
    oldest first. `slack_s` allows for the file name and the recording
    using slightly different clocks' worth of rounding."""
    out = []
    for p in sorted(Path(raw_dir).glob("*.ncom")):
        started = file_start_wall(p)
        if started is None:
            continue
        if started <= end_wall + slack_s and p.stat().st_mtime >= start_wall - slack_s:
            out.append(p)
    return out


def copy_span(raw_files: list, out_path: Path, start_gps_s: float, end_gps_s: float) -> dict:
    """Writes the packets whose GPS time is within [start_gps_s,
    end_gps_s] to out_path, in file order. Returns counts for meta.json."""
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    kept = 0
    first_gps = last_gps = None
    with open(out_path, "wb") as out:
        for path in raw_files:
            decoder = NcomRx()  # fresh per file - each starts its own packet stream
            past_end = False
            with open(path, "rb") as f:
                while True:
                    packet = f.read(PACKET_SIZE)
                    if len(packet) < PACKET_SIZE:
                        break
                    if packet[0] != SYNC:
                        # Lost alignment (a torn write) - resynchronise on
                        # the next sync byte rather than give up the file.
                        idx = packet.find(bytes([SYNC]), 1)
                        if idx < 0:
                            continue
                        packet = packet[idx:] + f.read(idx)
                        if len(packet) < PACKET_SIZE:
                            break
                    decoder.decode(packet)
                    gps_s = gps_datetime_to_gps_s(decoder.nav.get("GpsTime"))
                    if gps_s is None or gps_s < start_gps_s:
                        continue
                    if gps_s > end_gps_s:
                        past_end = True
                        break
                    out.write(packet)
                    kept += 1
                    first_gps = gps_s if first_gps is None else first_gps
                    last_gps = gps_s
            if past_end:
                break
    if kept == 0:
        out_path.unlink(missing_ok=True)
    return {
        "packets": kept,
        "bytes": kept * PACKET_SIZE,
        "first_gps_s": first_gps,
        "last_gps_s": last_gps,
        "source_files": [p.name for p in raw_files],
        "copied_at": datetime.datetime.now().isoformat(timespec="seconds"),
    }
