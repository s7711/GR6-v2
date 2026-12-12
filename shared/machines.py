"""Which machine each service runs on, and how to reach it (2026-12-12,
when hassel - a Pi 5 - joined amundsen on the robot's switch).

config.yaml's `machines:` names each machine with two addresses:
    peer     how one service reaches another on a different machine
             (the wired address - the switch, not the wifi)
    browser  how a browser reaches it (a name the wifi side resolves)
and each service may say `machine: <name>` or `machine: [<name>, ...]`.
A service with no `machine:` runs on the first machine listed. A service
on several machines (oxts-nav, vision) runs a copy on each; the first
one named is its primary - the one other machines and browsers go to.

Server-to-server calls go to this machine's own copy (127.0.0.1) when
there is one, otherwise to the primary's peer address. 127.0.0.1 rather
than localhost because simple_websocket's raw client doesn't fall back
from IPv6 ::1 to IPv4 (see waterbutt/app.py's ARUCO_WS_URL).

With no `machines:` section at all everything is on this machine, as
before hassel.
"""

import os
import socket

from shared.config import load_config

LOCAL = "127.0.0.1"


def this_machine() -> str:
    """This machine's name: its hostname, or GR6_MACHINE (for tests)."""
    return os.environ.get("GR6_MACHINE") or socket.gethostname()


def machines(cfg: dict | None = None) -> dict:
    return (cfg or load_config()).get("machines") or {}


def service_machines(name: str, cfg: dict | None = None) -> list[str]:
    """The machines `name` runs on, primary first; [] without `machines:`."""
    cfg = cfg or load_config()
    m = cfg["services"][name].get("machine")
    if m is None:
        return list(machines(cfg))[:1]
    return [m] if isinstance(m, str) else list(m)


def runs_here(name: str, cfg: dict | None = None) -> bool:
    ms = service_machines(name, cfg)
    return not ms or this_machine() in ms


def peer_host(name: str, cfg: dict | None = None) -> str:
    """Where a service on this machine should send requests for `name`."""
    cfg = cfg or load_config()
    if runs_here(name, cfg):
        return LOCAL
    return machines(cfg)[service_machines(name, cfg)[0]]["peer"]


def peer_url(name: str, scheme: str = "http", cfg: dict | None = None) -> str:
    """e.g. peer_url("jobs") -> "http://127.0.0.1:8010" on amundsen,
    "http://<amundsen's wired address>:8010" on hassel."""
    cfg = cfg or load_config()
    return f"{scheme}://{peer_host(name, cfg)}:{cfg['services'][name]['port']}"


def browser_host_for(browser_host: str, name: str, cfg: dict | None = None) -> str:
    """The host a browser should use for `name`: the one it reached this
    page by if the service's primary is this machine, otherwise the
    primary machine's browser name."""
    cfg = cfg or load_config()
    ms = service_machines(name, cfg)
    if not ms or ms[0] == this_machine():
        return browser_host
    return machines(cfg)[ms[0]]["browser"]
