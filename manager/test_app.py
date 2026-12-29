"""Tests for manager/app.py — currently just /power-off, the one route
with real side effects worth pinning down (arming drive's power cutoff,
then shelling out to `sudo shutdown`). Everything else in this app is
either a thin systemctl wrapper or page rendering, untested so far.
"""

import unittest
from unittest.mock import patch

import requests

import app


class RecordingPost:
    """Stand-in for requests.post - records every call, returns a fake
    204 response. Same shape as navigate/test_app.py's own version."""

    def __init__(self):
        self.calls = []

    def __call__(self, url, **kwargs):
        self.calls.append((url, kwargs))
        resp = requests.Response()
        resp.status_code = 204
        return resp


SERVICES = {"drive": {"port": 8005}, "manager": {"port": 8000}}
MACHINES = {"amundsen": {"peer": "10.0.0.1", "browser": "amundsen"},
            "hassel": {"peer": "10.0.0.2", "browser": "hassel"}}


def fake_peer_url(name, scheme="http"):
    return f"{scheme}://127.0.0.1:{SERVICES[name]['port']}"


class PowerOffTestCase(unittest.TestCase):
    def setUp(self):
        self.client = app.app.test_client()

    def test_arms_drive_cutoff_then_shells_out_to_shutdown(self):
        post = RecordingPost()
        with patch.object(app, "services", return_value=SERVICES), \
             patch.object(app, "peer_url", fake_peer_url), \
             patch.object(app, "other_machines", return_value=[]), \
             patch.object(app.requests, "post", post), \
             patch.object(app.subprocess, "run") as run:
            run.return_value.returncode = 0
            run.return_value.stderr = ""
            resp = self.client.post("/power-off")

        self.assertEqual(resp.status_code, 200)
        self.assertTrue(resp.get_json()["ok"])
        self.assertEqual(len(post.calls), 1)
        url, kwargs = post.calls[0]
        self.assertEqual(url, "http://127.0.0.1:8005/power-off")
        self.assertEqual(kwargs["json"], {"delay_s": app.POWER_OFF_DELAY_S})
        run.assert_called_once_with(["sudo", "shutdown", "-h", "now"], capture_output=True, text=True)

    def test_asks_the_other_machines_to_shut_down_too(self):
        # 2026-12-12: the cut takes hassel with it - each other machine's
        # manager is asked to shut its own Pi down once the cut is armed.
        post = RecordingPost()
        with patch.object(app, "services", return_value=SERVICES), \
             patch.object(app, "peer_url", fake_peer_url), \
             patch.object(app, "machines", return_value=MACHINES), \
             patch.object(app, "other_machines", return_value=["hassel"]), \
             patch.object(app.requests, "post", post), \
             patch.object(app.subprocess, "run") as run:
            run.return_value.returncode = 0
            run.return_value.stderr = ""
            resp = self.client.post("/power-off")

        self.assertEqual(resp.status_code, 200)
        self.assertEqual([u for u, _ in post.calls],
                         ["http://127.0.0.1:8005/power-off", "http://10.0.0.2:8000/shutdown"])
        run.assert_called_once_with(["sudo", "shutdown", "-h", "now"], capture_output=True, text=True)

    def test_shuts_down_even_if_another_machine_does_not_answer(self):
        def post(url, **kwargs):
            if "/shutdown" in url:
                raise requests.exceptions.ConnectionError
            return RecordingPost()(url, **kwargs)
        with patch.object(app, "services", return_value=SERVICES), \
             patch.object(app, "peer_url", fake_peer_url), \
             patch.object(app, "machines", return_value=MACHINES), \
             patch.object(app, "other_machines", return_value=["hassel"]), \
             patch.object(app.requests, "post", post), \
             patch.object(app.subprocess, "run") as run:
            run.return_value.returncode = 0
            run.return_value.stderr = ""
            resp = self.client.post("/power-off")

        self.assertEqual(resp.status_code, 200)
        self.assertIn("hassel didn't answer", resp.get_json()["reason"])
        run.assert_called_once()

    def test_refuses_to_shut_down_if_drive_is_unreachable(self):
        # Changed 2026-11-28: shutting down anyway left the Pi halted
        # with the power still on - twice, silently.
        with patch.object(app, "services", return_value=SERVICES), \
             patch.object(app, "peer_url", fake_peer_url), \
             patch.object(app, "other_machines", return_value=[]), \
             patch.object(app.requests, "post", side_effect=requests.exceptions.ConnectionError), \
             patch.object(app.subprocess, "run") as run:
            resp = self.client.post("/power-off")

        self.assertEqual(resp.status_code, 503)
        self.assertFalse(resp.get_json()["ok"])
        self.assertIn("Start drive", resp.get_json()["reason"])
        run.assert_not_called()

    def test_refuses_to_shut_down_if_drive_refuses(self):
        def failing_post(url, **kwargs):
            r = requests.Response()
            r.status_code = 500
            return r
        with patch.object(app, "services", return_value=SERVICES), \
             patch.object(app, "peer_url", fake_peer_url), \
             patch.object(app, "other_machines", return_value=[]), \
             patch.object(app.requests, "post", failing_post), \
             patch.object(app.subprocess, "run") as run:
            resp = self.client.post("/power-off")

        self.assertEqual(resp.status_code, 503)
        run.assert_not_called()

    def test_reports_a_failed_shutdown_command(self):
        with patch.object(app, "services", return_value=SERVICES), \
             patch.object(app, "peer_url", fake_peer_url), \
             patch.object(app, "other_machines", return_value=[]), \
             patch.object(app.requests, "post", RecordingPost()), \
             patch.object(app.subprocess, "run") as run:
            run.return_value.returncode = 1
            run.return_value.stderr = "sudo: a password is required"
            resp = self.client.post("/power-off")

        self.assertEqual(resp.status_code, 500)
        self.assertFalse(resp.get_json()["ok"])
        self.assertIn("password is required", resp.get_json()["reason"])


class SysstatsSamplerTestCase(unittest.TestCase):
    # Regression coverage for the 2026-09-10 fix: sysstats_snapshot()
    # (specifically its CPU-percent diff) used to be called directly by
    # every open /ws/system connection - with several browser tabs open,
    # each tab's own polling thread raced the others over
    # shared/sysstats.py's module-level "previous sample" globals, so
    # tabs disagreed and jumped around. Now there's exactly one caller
    # (_sample_sysstats_once, from manager's own background thread) and
    # every ws connection just reads the cached result.
    def test_caches_the_snapshot_for_ws_system_to_read(self):
        app._latest_sysstats = None
        with patch.object(app, "sysstats_snapshot", return_value={"cpu_percent": 12.3}):
            app._sample_sysstats_once()
        self.assertEqual(app._latest_sysstats, {"cpu_percent": 12.3})

    def test_only_calls_sysstats_snapshot_once_per_sample(self):
        with patch.object(app, "sysstats_snapshot", return_value={"cpu_percent": 1.0}) as snap:
            app._sample_sysstats_once()
        snap.assert_called_once()


if __name__ == "__main__":
    unittest.main()


class EventsRouteTestCase(unittest.TestCase):
    def setUp(self):
        import tempfile
        from pathlib import Path
        import events as events_module
        from test_events import SyncWriter
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        log = events_module.EventLog(Path(self.tmp.name), SyncWriter())
        p = patch.object(app, "event_log", log)
        p.start()
        self.addCleanup(p.stop)
        self.client = app.app.test_client()

    def test_post_then_get(self):
        r = self.client.post("/api/events", json={"kind": "begin", "id": "a", "source": "jobs", "who": "User", "text": "job"})
        self.assertTrue(r.get_json()["ok"])
        self.client.post("/api/events", json={"kind": "note", "source": "jobs", "text": "n"})
        d = self.client.get("/api/events?after=1").get_json()
        self.assertEqual([e["kind"] for e in d["entries"]], ["note"])
        self.assertEqual(d["open"], ["a"])
        self.assertEqual(self.client.get("/api/events?day=bad").status_code, 400)
        self.assertEqual(self.client.post("/api/events", data="nope").status_code, 400)
        self.assertEqual(self.client.get("/events").status_code, 200)
