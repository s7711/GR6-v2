"""Host-level system health (this Raspberry Pi itself, not any GR6-v2
service): brown-out/under-voltage, wifi signal, CPU load. Read once by the
manager (see manager-prd.md's header status badges) rather than by every
service separately — there's only one Pi, so one reader is enough, and
every service's shared header just watches the manager's `/ws/system`.
"""

import json
import subprocess
import time
from pathlib import Path

_WIRELESS_PROC = Path("/proc/net/wireless")
# network/scanner_state.py's own persisted file — read directly rather
# than over the network, since a plain boolean doesn't need its own
# feed/websocket and this is the only other process that needs it (the
# shared header's "Wifi"/"Wifi+" badge — see sysstatus.js).
_SCANNER_STATE_PATH = Path(__file__).resolve().parent.parent / "network" / "data" / "scanner.json"

_prev_cpu_total = None
_prev_cpu_idle = None

# vcgencmd's own "has happened since boot" bit is sticky forever once set —
# not useful for a status badge on its own, since it would stay "amber"
# indefinitely after a single brief dip. We track our own recency instead
# (age_seconds since the last observed event) and let the header decide
# red/amber/green from that age.
_last_brownout_monotonic = None
_prev_since_boot = False


def read_brownout() -> dict:
    """{"active": ..., "age_seconds": ...} — age_seconds is how long ago
    the last under-voltage event was observed (0 if active right now),
    or None if none has been seen since this process started. The
    since_boot bit is used only to catch a dip shorter than the poll
    interval (already cleared again by the time we poll) — detected as
    a false->true *transition*, not repeatedly re-triggered while it
    stays set."""
    global _last_brownout_monotonic, _prev_since_boot
    try:
        out = subprocess.run(
            ["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2
        ).stdout.strip()
        value = int(out.split("=")[1], 16)
        active = bool(value & 0x1)
        since_boot = bool(value & 0x10000)
    except (FileNotFoundError, IndexError, ValueError, subprocess.SubprocessError):
        active, since_boot = False, False

    now = time.monotonic()
    if active or (since_boot and not _prev_since_boot):
        _last_brownout_monotonic = now
    _prev_since_boot = since_boot

    age = None if _last_brownout_monotonic is None else now - _last_brownout_monotonic
    return {"active": active, "age_seconds": age}


def read_wifi_percent() -> float | None:
    """Signal quality as a 0-100 percentage (not dBm — this Pi's own wifi
    driver doesn't report a trustworthy signal-level column), from
    /proc/net/wireless's link-quality column (typically 0-70 raw). None
    if there's no wireless interface up (e.g. wired connection, or the
    wifi is down). Left as a plain percentage rather than pre-quantized
    into bars — see manager-prd.md's header status badges — so the
    header can pick its own red/amber/green transition points.

    TODO: takes the *first* interface listed in /proc/net/wireless, with
    no name-awareness — fine today (an AP/hotspot-mode device, e.g.
    wlan0 running AmundsenHotspot, doesn't appear in this file at all,
    so this always ends up reporting whichever device is actually a
    wifi client). But if wlan0 and wlan1 are ever both wifi clients at
    once (confirmed possible — see network/network-prd.md), this badge
    would arbitrarily show whichever the kernel lists first, with no
    way to tell which one that is. Revisit if/when comparing two
    simultaneous wifi clients' signal matters (2026-07-26, Ben)."""
    try:
        lines = _WIRELESS_PROC.read_text().splitlines()[2:]
    except FileNotFoundError:
        return None
    for line in lines:
        parts = line.split()
        if len(parts) < 3:
            continue
        quality = float(parts[2].rstrip("."))
        return max(0.0, min(100.0, quality / 70 * 100))
    return None


def _first_wireless_interface() -> str | None:
    """The interface read_wifi_percent() reports on - the first one in
    /proc/net/wireless (see its TODO) - so the access point shown beside
    the signal is always for the same device."""
    try:
        lines = _WIRELESS_PROC.read_text().splitlines()[2:]
    except FileNotFoundError:
        return None
    for line in lines:
        parts = line.split()
        if len(parts) >= 3:
            return parts[0].rstrip(":")
    return None


def read_wifi_ap(bssid_names: dict[str, str]) -> dict | None:
    """Which access point the wifi client is associated to (Ben,
    2026-12-10: the header's "Wifi(K)" badge, to see roaming between
    APs). {"name": ..., "letter": ...}: name is config.yaml's
    network.bssid_names entry for the BSSID, letter its first character;
    an unlisted BSSID gives name = the raw BSSID and letter "?". None if
    there's no wifi client or it isn't associated. Same `iw dev <dev>
    link` the network app reads its BSSID from (network/nm.py's
    _wifi_link_stats) - no sudo needed, answers at once."""
    device = _first_wireless_interface()
    if device is None:
        return None
    try:
        out = subprocess.run(["iw", "dev", device, "link"], capture_output=True, text=True, timeout=2).stdout
    except (FileNotFoundError, subprocess.SubprocessError):
        return None
    for line in out.splitlines():
        line = line.strip()
        if line.startswith("Connected to "):
            # e.g. "Connected to aa:bb:cc:00:00:01 (on wlan1)"
            bssid = line.split()[2].lower()
            names = {k.lower(): v for k, v in bssid_names.items()}
            if bssid in names and names[bssid]:
                return {"name": names[bssid], "letter": names[bssid][0]}
            return {"name": bssid, "letter": "?"}
    return None


def read_temp() -> dict:
    """{"temp_c": ..., "throttled": ...} — temp_c from `vcgencmd
    measure_temp`; throttled is vcgencmd's own bit 2 (0x4, "currently
    throttled") — true only while the SoC is actually running slower
    than normal right now, distinct from read_brownout's bit 0
    (under-voltage specifically). Either can cause the other, but a
    header badge for heat should key off this bit, not brownout's."""
    try:
        temp_out = subprocess.run(
            ["vcgencmd", "measure_temp"], capture_output=True, text=True, timeout=2
        ).stdout.strip()
        temp_c = float(temp_out.split("=")[1].split("'")[0])
    except (FileNotFoundError, IndexError, ValueError, subprocess.SubprocessError):
        temp_c = None

    try:
        throttled_out = subprocess.run(
            ["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2
        ).stdout.strip()
        value = int(throttled_out.split("=")[1], 16)
        throttled = bool(value & 0x4)
    except (FileNotFoundError, IndexError, ValueError, subprocess.SubprocessError):
        throttled = False

    return {"temp_c": temp_c, "throttled": throttled}


def read_cpu_percent() -> float | None:
    """CPU load %, averaged since the previous call. None on the very
    first call (no prior sample yet to diff against) — the manager's
    poll loop calls this every few seconds, so that's the averaging
    window, not a fixed instant."""
    global _prev_cpu_total, _prev_cpu_idle
    try:
        with open("/proc/stat") as f:
            fields = [int(x) for x in f.readline().split()[1:]]
    except (FileNotFoundError, ValueError):
        return None
    idle = fields[3]
    total = sum(fields)
    percent = None
    if _prev_cpu_total is not None and total > _prev_cpu_total:
        d_total = total - _prev_cpu_total
        d_idle = idle - _prev_cpu_idle
        percent = round((1 - d_idle / d_total) * 100, 1)
    _prev_cpu_total, _prev_cpu_idle = total, idle
    return percent


def read_wifi_scanning() -> bool:
    """Whether a wifi device is currently set to Scanner mode — see
    network/scanner_state.py. Drives the header's "Wifi"/"Wifi+" text."""
    try:
        return json.loads(_SCANNER_STATE_PATH.read_text()).get("device") is not None
    except (FileNotFoundError, json.JSONDecodeError):
        return False


def snapshot(bssid_names: dict[str, str] | None = None) -> dict:
    return {
        "brownout": read_brownout(),
        "wifi_percent": read_wifi_percent(),
        "wifi_ap": read_wifi_ap(bssid_names or {}),
        "wifi_scanning": read_wifi_scanning(),
        "cpu_percent": read_cpu_percent(),
        "temp": read_temp(),
    }
