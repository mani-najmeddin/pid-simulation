import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pid_sim import PID, ThermalPlant, run, step_metrics, tuning


class ControllerTests(unittest.TestCase):
    def test_proportional_only(self):
        pid = PID(2.0, 0.0, 0.0, 0.1)
        self.assertAlmostEqual(pid.update(10.0, 4.0), 12.0)

    def test_integral_accumulates(self):
        pid = PID(0.0, 1.0, 0.0, 0.5)
        pid.update(1.0, 0.0)
        out = pid.update(1.0, 0.0)
        self.assertAlmostEqual(out, 1.0)

    def test_output_is_clamped(self):
        pid = PID(10.0, 0.0, 0.0, 0.1, out_min=0.0, out_max=5.0)
        self.assertEqual(pid.update(100.0, 0.0), 5.0)
        self.assertEqual(pid.update(-100.0, 0.0), 0.0)

    def test_anti_windup_limits_integral(self):
        with_aw = PID(1.0, 1.0, 0.0, 0.1, out_min=0.0, out_max=10.0, anti_windup=True)
        without = PID(1.0, 1.0, 0.0, 0.1, out_min=0.0, out_max=10.0, anti_windup=False)
        for _ in range(500):
            with_aw.update(100.0, 0.0)
            without.update(100.0, 0.0)
        self.assertLess(with_aw.integral, 1.0)
        self.assertGreater(without.integral, 1000.0)

    def test_anti_windup_recovers_faster(self):
        with_aw = PID(1.0, 1.0, 0.0, 0.1, out_min=0.0, out_max=10.0, anti_windup=True)
        without = PID(1.0, 1.0, 0.0, 0.1, out_min=0.0, out_max=10.0, anti_windup=False)
        for _ in range(500):
            with_aw.update(100.0, 0.0)
            without.update(100.0, 0.0)
        out_with = with_aw.update(0.0, 5.0)
        out_without = without.update(0.0, 5.0)
        self.assertEqual(out_with, 0.0)
        self.assertEqual(out_without, 10.0)

    def test_no_derivative_kick_on_setpoint_change(self):
        pid = PID(1.0, 0.0, 5.0, 0.1)
        first = pid.update(0.0, 1.0)
        second = pid.update(50.0, 1.0)
        self.assertAlmostEqual(second - first, 50.0, places=6)

    def test_derivative_reacts_to_measurement(self):
        pid = PID(0.0, 0.0, 1.0, 0.1, derivative_filter_n=1e9)
        pid.update(0.0, 0.0)
        out = pid.update(0.0, 1.0)
        self.assertLess(out, 0.0)

    def test_reset_clears_state(self):
        pid = PID(1.0, 1.0, 1.0, 0.1)
        for _ in range(10):
            pid.update(5.0, 0.0)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)
        self.assertEqual(pid.derivative, 0.0)
        self.assertIsNone(pid.previous_measurement)


class PlantTests(unittest.TestCase):
    def test_steady_state_matches_gain(self):
        plant = ThermalPlant(2.5, 60.0, 8.0, 0.5, 20.0)
        for _ in range(4000):
            plant.step(40.0)
        self.assertAlmostEqual(plant.output, 20.0 + 2.5 * 40.0, places=3)

    def test_time_constant(self):
        plant = ThermalPlant(1.0, 10.0, 0.0, 0.01, 0.0)
        for _ in range(1000):
            plant.step(1.0)
        self.assertAlmostEqual(plant.output, 1.0 - math.exp(-1.0), places=3)

    def test_delay_holds_output(self):
        plant = ThermalPlant(2.0, 30.0, 5.0, 0.5, 20.0)
        for _ in range(9):
            plant.step(100.0)
        self.assertEqual(plant.output, 20.0)
        plant.step(100.0)
        plant.step(100.0)
        self.assertGreater(plant.output, 20.0)


class MetricsTests(unittest.TestCase):
    def test_overshoot_and_settling(self):
        t = np.arange(0, 100, 1.0)
        y = np.ones_like(t)
        y[:10] = np.linspace(0, 1.2, 10)
        y[10:20] = 1.2
        m = step_metrics(t, y, 1.0, 0.0)
        self.assertAlmostEqual(m["overshoot_percent"], 20.0, places=6)
        self.assertEqual(m["settling_time_s"], 20.0)

    def test_no_overshoot(self):
        t = np.arange(0, 50, 1.0)
        y = 1.0 - np.exp(-t / 5.0)
        m = step_metrics(t, y, 1.0, 0.0)
        self.assertEqual(m["overshoot_percent"], 0.0)
        self.assertTrue(m["rise_time_s"] > 0)

    def test_never_settles_is_nan(self):
        t = np.arange(0, 20, 1.0)
        y = np.linspace(0, 0.5, 20)
        m = step_metrics(t, y, 1.0, 0.0)
        self.assertTrue(math.isnan(m["settling_time_s"]))


class TuningTests(unittest.TestCase):
    def test_ziegler_nichols_values(self):
        kp, ki, kd = tuning.ziegler_nichols_reaction_curve(2.5, 8.0, 60.0)
        self.assertAlmostEqual(kp, 3.6)
        self.assertAlmostEqual(ki, 3.6 / 16.0)
        self.assertAlmostEqual(kd, 3.6 * 4.0)

    def test_simc_values(self):
        kp, ki, kd = tuning.simc_pi(2.5, 8.0, 60.0)
        self.assertAlmostEqual(kp, 1.5)
        self.assertAlmostEqual(ki, 1.5 / 60.0)
        self.assertEqual(kd, 0.0)

    def test_pattern_search_finds_minimum(self):
        def cost(p):
            return (p[0] - 3.0) ** 2 + (p[1] - 0.5) ** 2

        best, value = tuning.pattern_search(cost, [1.0, 2.0], [0.01, 0.01], [10.0, 10.0])
        self.assertAlmostEqual(best[0], 3.0, places=1)
        self.assertAlmostEqual(best[1], 0.5, places=1)
        self.assertLess(value, 0.01)

    def test_pattern_search_respects_bounds(self):
        best, _ = tuning.pattern_search(lambda p: -p[0], [1.0], [0.1], [5.0])
        self.assertLessEqual(best[0], 5.0)


class ClosedLoopTests(unittest.TestCase):
    def closed_loop(self, gains, duration=600.0):
        kp, ki, kd = gains
        pid = PID(kp, ki, kd, 0.5, 0.0, 100.0)
        plant = ThermalPlant(2.5, 60.0, 8.0, 0.5, 20.0)
        return run(pid, plant, lambda t: 120.0, duration)

    def test_simc_reaches_setpoint(self):
        r = self.closed_loop(tuning.simc_pi(2.5, 8.0, 60.0))
        self.assertAlmostEqual(r["y"][-1], 120.0, delta=0.5)

    def test_zn_reaches_setpoint(self):
        r = self.closed_loop(tuning.ziegler_nichols_reaction_curve(2.5, 8.0, 60.0))
        self.assertAlmostEqual(r["y"][-1], 120.0, delta=0.5)

    def test_output_stays_within_limits(self):
        r = self.closed_loop(tuning.ziegler_nichols_reaction_curve(2.5, 8.0, 60.0))
        self.assertGreaterEqual(float(np.min(r["u"])), 0.0)
        self.assertLessEqual(float(np.max(r["u"])), 100.0)

    def test_steady_heater_value(self):
        r = self.closed_loop(tuning.simc_pi(2.5, 8.0, 60.0))
        self.assertAlmostEqual(r["u"][-1], 40.0, delta=0.5)

    def test_disturbance_is_rejected(self):
        kp, ki, kd = tuning.simc_pi(2.5, 8.0, 60.0)
        pid = PID(kp, ki, kd, 0.5, 0.0, 100.0)
        pid.integral = 40.0
        plant = ThermalPlant(2.5, 60.0, 8.0, 0.5, 20.0, 40.0, 120.0)
        r = run(pid, plant, lambda t: 120.0, 600.0,
                disturbance=lambda t: 20.0 if t < 50.0 else 5.0)
        self.assertAlmostEqual(r["y"][-1], 120.0, delta=0.5)
        self.assertAlmostEqual(r["u"][-1], 46.0, delta=0.5)


if __name__ == "__main__":
    unittest.main()
