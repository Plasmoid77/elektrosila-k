import time
import unittest

from elektrosila.design import design_motor
from elektrosila.domain import DesignChoices, MotorSpec, OverallStatus
from elektrosila.solver import DesignLimits


class DesignSolverTests(unittest.TestCase):
    def test_design_motor_finds_feasible_90kw_variant8_spec(self):
        spec = MotorSpec(
            p2_kw=90.0,
            speed_rpm=1000.0,
            speed_kind="synchronous",
            voltage_v=380.0,
            connection="delta",
        )
        t0 = time.monotonic()
        run = design_motor(spec, limits=DesignLimits(max_candidates=200, max_seconds=5.0))
        elapsed = time.monotonic() - t0
        self.assertLess(elapsed, 5.0)
        self.assertEqual(run.status, "FEASIBLE")
        self.assertIsNotNone(run.best)
        assert run.best is not None
        self.assertIn(run.best.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        assert run.best.operating and run.best.torque and run.best.thermal
        self.assertGreater(run.best.operating.nominal.eta_pct, 88.0)
        self.assertGreaterEqual(run.best.torque.m_max_ratio, 1.60)
        self.assertLessEqual(run.best.thermal.stator_temp_c, 155.0)
        self.assertLessEqual(run.best.thermal.rotor_temp_c, 155.0)

    def test_design_motor_backtracks_on_downstream_failure(self):
        # Conservative double-sided insulation factor (1.0) causes tighter thermal margin -> solver must backtrack across stator/rotor choices
        spec = MotorSpec(
            p2_kw=90.0,
            speed_rpm=1000.0,
            speed_kind="synchronous",
            voltage_v=380.0,
            connection="delta",
        )
        overrides = DesignChoices(insulation_one_sided_factor=1.0)
        run = design_motor(spec, overrides=overrides, limits=DesignLimits(max_candidates=250, max_seconds=8.0))
        self.assertGreater(run.candidates_evaluated, 1)
        self.assertEqual(run.status, "FEASIBLE")
        assert run.best is not None and run.best.thermal is not None
        self.assertLessEqual(max(run.best.thermal.stator_temp_c, run.best.thermal.rotor_temp_c), 155.0)

    def test_design_motor_unsupported_returns_clean_status(self):
        spec = MotorSpec(p2_kw=90.0, speed_rpm=3000.0, voltage_v=380.0, connection="delta")
        run = design_motor(spec)
        self.assertEqual(run.status, "UNSUPPORTED")
        self.assertIsNone(run.best)
        self.assertLessEqual(run.candidates_evaluated, 1)


if __name__ == "__main__":
    unittest.main()
