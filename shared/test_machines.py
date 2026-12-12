"""shared/machines.py against made-up configs - never reads config.yaml."""

import os
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared import machines as m  # noqa: E402

CFG = {
    "machines": {"alpha": {"peer": "10.0.0.1", "browser": "alpha"},
                 "beta": {"peer": "10.0.0.2", "browser": "beta"}},
    "services": {"plain": {"port": 1},
                 "both": {"port": 2, "machine": ["alpha", "beta"]},
                 "betafirst": {"port": 3, "machine": ["beta", "alpha"]},
                 "betaonly": {"port": 4, "machine": "beta"}},
}
NO_MACHINES = {"services": {"plain": {"port": 1}}}


def on(name):
    return mock.patch.dict(os.environ, {"GR6_MACHINE": name})


class TestMachines(unittest.TestCase):
    def test_default_is_first_machine(self):
        self.assertEqual(m.service_machines("plain", CFG), ["alpha"])
        with on("alpha"):
            self.assertEqual(m.peer_url("plain", cfg=CFG), "http://127.0.0.1:1")
        with on("beta"):
            self.assertEqual(m.peer_url("plain", cfg=CFG), "http://10.0.0.1:1")

    def test_service_on_both_is_local_everywhere(self):
        for name in ("alpha", "beta"):
            with on(name):
                self.assertEqual(m.peer_host("both", CFG), "127.0.0.1")

    def test_remote_goes_to_primary(self):
        with on("alpha"):
            self.assertEqual(m.peer_url("betaonly", "ws", CFG), "ws://10.0.0.2:4")
            self.assertFalse(m.runs_here("betaonly", CFG))

    def test_browser_host(self):
        with on("alpha"):
            self.assertEqual(m.browser_host_for("192.168.1.5", "plain", CFG), "192.168.1.5")
            self.assertEqual(m.browser_host_for("192.168.1.5", "betafirst", CFG), "beta")
        with on("beta"):
            self.assertEqual(m.browser_host_for("x", "both", CFG), "alpha")
            self.assertEqual(m.browser_host_for("x", "betafirst", CFG), "x")

    def test_no_machines_section_is_all_local(self):
        with on("anything"):
            self.assertTrue(m.runs_here("plain", NO_MACHINES))
            self.assertEqual(m.peer_url("plain", cfg=NO_MACHINES), "http://127.0.0.1:1")
            self.assertEqual(m.browser_host_for("h", "plain", NO_MACHINES), "h")


if __name__ == "__main__":
    unittest.main()
