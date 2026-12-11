import math
import unittest

import step_test

CPM = 261.0


def synthetic_record(tau=0.3, gain=0.8, ramp=100.0, dt=0.1):
    """A first-order wheel (time constant tau, steady state gain x the
    ramped setpoint) following STRAIGHT's steps, logged at 10 Hz."""
    seq = step_test.build_sequence(back=False, turns=False)
    steps, rows = [], []
    t, sv, v, pos = 1000.0, 0.0, 0.0, 0.0
    for left, _, secs in seq:
        steps.append({"t": t, "left": left, "right": left})
        target = left * CPM
        for _ in range(int(round(secs / dt))):
            sv += max(-ramp * dt, min(ramp * dt, target - sv))
            v += (gain * sv - v) * (1 - math.exp(-dt / tau))
            pos += v * dt
            t += dt
            rows.append({"t": t, "LM_position": pos, "RM_position": pos, "LM_setvel": sv, "RM_setvel": sv,
                         "LM_vel_filt": v, "RM_vel_filt": v, "LM_out": 0, "RM_out": 0})
    return {"label": "synthetic", "gains_text": "", "counts_per_metre": CPM,
            "steps": steps, "t_end": t, "rows": rows}


class TestBuildSequence(unittest.TestCase):
    def test_back_mirrors_the_straight(self):
        seq = step_test.build_sequence(turns=False)
        fwd = seq[1:1 + len(step_test.STRAIGHT)]
        back = seq[1 + len(step_test.STRAIGHT):]
        self.assertEqual([(-l, -r, s) for l, r, s in fwd], back)

    def test_dwell_scale_leaves_stops_alone(self):
        seq = step_test.build_sequence(back=False, turns=False, dwell_scale=2.0)
        self.assertEqual([s for _, _, s in seq], [1.0, 6.0, 6.0, 6.0, 2.0])

    def test_parse_set(self):
        self.assertEqual(step_test.parse_set(["Kf=2", "Kb=0.5,0.6"]), {"Kf": (2.0, 2.0), "Kb": (0.5, 0.6)})
        with self.assertRaises(ValueError):
            step_test.parse_set(["Kf"])


class TestAnalyse(unittest.TestCase):
    def setUp(self):
        self.figs = {(f["step"], f["wheel"]): f for f in step_test.analyse(synthetic_record())}

    def test_steady_state_error_is_the_gain_shortfall(self):
        f = self.figs[(2, "L")]  # 0.1 -> 0.2 m/s, 3 s
        self.assertAlmostEqual(f["ss"], 0.16, delta=0.003)
        self.assertAlmostEqual(f["err_pct"], -20, delta=1.5)

    def test_wheel_lags_the_ramp(self):
        f = self.figs[(1, "L")]  # 0 -> 0.1 m/s: ramp alone takes 0.26 s to 100%
        self.assertLess(f["ramp90"], 0.31)
        self.assertGreater(f["t50"], f["ramp50"])
        self.assertGreater(f["t90"], f["ramp90"])

    def test_shortfall_is_not_overshoot_on_a_down_step(self):
        f = self.figs[(3, "L")]  # 0.2 -> 0.1 m/s, but it was really doing 0.16
        self.assertLess(f["over_pct"], 5.0)  # tail-mean vs a curve still creeping up
        self.assertAlmostEqual(f["err_pct"], -20, delta=1.5)

    def test_no_overshoot_from_a_first_order_wheel(self):
        self.assertLess(self.figs[(2, "L")]["over_pct"], 5.0)

    def test_full_gain_reaches_the_command(self):
        figs = {(f["step"], f["wheel"]): f for f in step_test.analyse(synthetic_record(gain=1.0))}
        f = figs[(2, "R")]
        self.assertAlmostEqual(f["err_pct"], 0, delta=1.5)
        self.assertIsNotNone(f["t90"])

    def test_report_and_plot_run(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as d:
            step_test.report(dict(synthetic_record(), reason="done"), Path(d) / "x")
            self.assertTrue((Path(d) / "x.png").exists())


if __name__ == "__main__":
    unittest.main()
