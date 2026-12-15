"""TDD tests for Stage 2.2: P2-03..P2-06, Steel 2013, radial ducts, and curve LV/HV rules."""

import unittest
from pathlib import Path

from elektrosila.design import design_motor, load_project, verify_motor
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec, OverallStatus
from elektrosila.reference import curves, steel
from elektrosila.solver import DesignLimits

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class Stage2AccuracyAndReferenceTests(unittest.TestCase):
    def test_steel_2013_interpolation_app14_and_loss_coeff(self):
        # Exact Goldberg App. 8 / App. 11 / App. 5 nodes for steel 2013
        self.assertAlmostEqual(steel.steel_tooth_h("2013", 1.50, 0.0), 7.09, places=2)
        self.assertAlmostEqual(steel.steel_yoke_h("2013", 1.50), 5.20, places=2)
        self.assertAlmostEqual(steel.steel_base_h("2013", 1.20), 1.41, places=2)
        # Saturated tooth (App. 14) above 1.80 T with slot flux correction (works smoothly across scan gap!)
        h_sat = steel.steel_tooth_h("2013", 1.95, 0.8)
        self.assertGreater(h_sat, 25.0)
        self.assertLess(h_sat, 40.0)
        # Cross-check against digitized app14_k0.8 at 2.25 T
        h_225 = steel.steel_tooth_h("2013", 2.25, 0.8)
        self.assertAlmostEqual(h_225, curves.evaluate_curve("app14_k0.8", 2.25).value, delta=2.0)
        # No extrapolation outside tabulated/digitized bounds
        with self.assertRaises(ValueError):
            steel.steel_tooth_h("2013", 0.30, 0.0)
        with self.assertRaises(ValueError):
            steel.steel_tooth_h("2013", 3.00, 0.0)
        # Unsupported steel 2411 raises ValueError cleanly
        with self.assertRaises(ValueError):
            steel.steel_yoke_h("2411", 1.50)
        self.assertAlmostEqual(steel.steel_iron_loss_coeff("2312"), 3.0)
        self.assertAlmostEqual(steel.steel_iron_loss_coeff("2013"), 4.4)

    def test_p2_06_trapezoidal_stator_uses_actual_wedge_height_with_steel_2013(self):
        # 55 kW / 1000 rpm -> h=250 mm (steel 2013, trapezoidal_semi_closed stator)
        spec = MotorSpec(p2_kw=55.0, speed_rpm=1000.0, voltage_v=380.0, connection="delta")
        res1 = verify_motor(spec, DesignChoices(shaft_height_mm=250, wedge_height_stator_mm=1.0))
        res2 = verify_motor(spec, DesignChoices(shaft_height_mm=250, wedge_height_stator_mm=2.5))
        self.assertIn(res1.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        self.assertIn(res2.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        assert res1.stator and res2.stator and res1.circuit and res2.circuit and res1.torque and res2.torque
        self.assertEqual(res1.stator.slot_kind, "trapezoidal_semi_closed")
        self.assertAlmostEqual(res1.stator.hk1_mm, 1.0)
        self.assertAlmostEqual(res2.stator.hk1_mm, 2.5)
        self.assertNotAlmostEqual(res1.circuit.lambda_p1, res2.circuit.lambda_p1, places=3)
        self.assertNotAlmostEqual(res1.torque.lambda_1_var, res2.torque.lambda_1_var, places=3)

    def test_p2_04_curve_lv_vs_hv_physical_switching_no_overlap(self):
        lv = curves.evaluate_cos_phi(400.0, 6, adfr_ip23=True, high_voltage=False)
        hv = curves.evaluate_cos_phi(400.0, 6, adfr_ip23=True, high_voltage=True)
        self.assertEqual(lv.curve_id, "9-3b_p6")
        self.assertEqual(hv.curve_id, "9-3b_p6_high")
        self.assertGreater(lv.value, hv.value)

        eta_lv = curves.evaluate_eta(420.0, 6, adfr_ip23=True, high_voltage=False)
        self.assertEqual(eta_lv.curve_id, "9-2b_p2-4-6-8_main")

    def test_p2_05_solver_preserves_error_and_unsupported_statuses(self):
        # 1) nominal_loaded without poles -> ERROR (not EXHAUSTED)
        bad_spec = MotorSpec(p2_kw=90.0, speed_rpm=960.0, speed_kind="nominal_loaded")
        run_err = design_motor(bad_spec)
        self.assertEqual(run_err.status, "ERROR")
        self.assertIsNone(run_err.best)

        # 2) h=400 (steel 2411, 6000 V star) -> UNSUPPORTED (not EXHAUSTED after 100+ redundant tries)
        hv_spec = MotorSpec(p2_kw=400.0, speed_rpm=1000.0, voltage_v=6000.0, connection="star")
        run_unsup = design_motor(hv_spec, overrides=DesignChoices(shaft_height_mm=400), limits=DesignLimits(max_candidates=100))
        self.assertEqual(run_unsup.status, "UNSUPPORTED")
        self.assertLessEqual(run_unsup.candidates_evaluated, 5)

    def test_p2_03_benchmark_160kw_im_and_temperatures(self):
        spec, choices = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        res = verify_motor(spec, choices)
        self.assertIn(res.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        assert res.stator and res.magnetic and res.thermal
        self.assertAlmostEqual(res.magnetic.i_m_a, 40.7, delta=1.5)
        self.assertAlmostEqual(res.thermal.stator_temp_c, 126.9, delta=5.0)
        self.assertAlmostEqual(res.thermal.rotor_temp_c, 119.8, delta=6.0)

    def test_radial_ventilation_ducts_carter_factor_and_steel_length(self):
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res_plain = verify_motor(spec, ch)
        ch_rad = DesignChoices(
            **{
                **ch.to_dict(),
                "l1_mm": 215.0,
                "l2_mm": 220.0,
                "radial_ducts_count": 3,
                "radial_duct_width_mm": 10.0,
                "k_mk_pair": (1.0, 13.0),
            }
        )
        res_rad = verify_motor(spec, ch_rad)
        self.assertNotIn(res_rad.status, (OverallStatus.ERROR, OverallStatus.UNSUPPORTED))
        assert res_plain.dimensions and res_rad.dimensions and res_plain.magnetic and res_rad.magnetic
        self.assertEqual(res_rad.dimensions.radial_ducts_count, 3)
        self.assertAlmostEqual(res_rad.dimensions.l1_steel_mm, 185.0)
        self.assertGreater(res_rad.magnetic.k_delta, res_plain.magnetic.k_delta)


if __name__ == "__main__":
    unittest.main()
