"""Numerical regression tests for the educational models."""
import math
from pathlib import Path
import unittest
from aeris_lab import DEFAULTS, simulate


def run(mode, **changes):
    return simulate(mode, {**DEFAULTS[mode], **changes})


class TestAeris(unittest.TestCase):
    def test_hover_equilibrium(self):
        self.assertLess(max(abs(row[1]) for row in run("hover")), 1e-10)

    def test_tilt_reduces_vertical_acceleration(self):
        rows = run("hover", tilt=20)
        a = 9.81 * (math.cos(math.radians(20)) - 1)
        n = len(rows) - 1
        dt = 0.02
        # Semi-implicit Euler, z_n = a dt² n(n+1)/2.
        self.assertAlmostEqual(rows[-1][1], a*dt**2*n*(n+1)/2, places=7)

    def test_integral_feedback_reduces_mass_mismatch_error(self):
        pd = run("pid", ki=0)
        pid = run("pid")
        self.assertLess(abs(pid[-1][2]-pid[-1][1]),
                        abs(pd[-1][2]-pd[-1][1]) * 0.2)

    def test_pid_respects_thrust_bounds(self):
        self.assertTrue(all(0 <= row[4] <= 26 for row in run("pid")))

    def test_frequency_response(self):
        rows = run("bode")
        self.assertEqual(len(rows), 241)
        self.assertAlmostEqual(rows[0][0], 0.1)
        self.assertAlmostEqual(rows[-1][0], 100)
        self.assertGreater(rows[0][1], 0)
        self.assertLess(rows[-1][1], 0)

    def test_attitude_tracking_and_torque_limit(self):
        rows = run("attitude")
        self.assertAlmostEqual(rows[-1][1], 15, places=4)
        self.assertTrue(all(abs(row[4]) <= 0.3 for row in rows))

    def test_state_feedback_converges(self):
        rows = run("state")
        self.assertAlmostEqual(rows[-1][1], 2, places=4)

    def test_kalman_dropout_and_determinism(self):
        rows = run("kalman")
        self.assertEqual(rows, run("kalman"))
        self.assertTrue(all(row[3] is None for row in rows if 4 <= row[0] < 6))
        self.assertTrue(all(row[3] is not None for row in rows if row[0] < 4 or row[0] >= 6))
        measured = [row for row in rows if row[3] is not None]
        mse = lambda k: sum((row[k]-row[2])**2 for row in measured)/len(measured)
        self.assertLess(mse(1), mse(3))

    def test_fault_residual(self):
        rows = run("fault")
        self.assertTrue(all(abs(row[3]) < 1e-12 for row in rows if row[0] < 4))
        self.assertLess(rows[200][3], 0)

    def test_mission_modes(self):
        rows = run("mission")
        modes = list(dict.fromkeys(row[5] for row in rows))
        self.assertEqual(modes, ["TAKEOFF","HOLD","DESCEND","COMPLETE"])

    def test_finite_defaults(self):
        for mode in DEFAULTS:
            with self.subTest(mode=mode):
                self.assertTrue(all(math.isfinite(row[1]) for row in run(mode)))

    def test_web_python_copy_matches(self):
        root = Path(__file__).resolve().parents[1]
        self.assertEqual((root/"aeris_lab.py").read_bytes(),
                         (root/"web"/"aeris_lab.py").read_bytes())


if __name__ == "__main__":
    unittest.main()
