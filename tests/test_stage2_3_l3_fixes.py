"""Regression tests reproducing all 7 P1 findings (plus key P2 fixes) from Astra 6.3 L3 review of Stages 2-3."""

import math
import tempfile
import unittest
from pathlib import Path

from elektrosila.design import design_motor, load_project, verify_motor
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec, OverallStatus
from elektrosila.drawings.pdf import _compute_circle_diagram_geometry, export_pdf_sheets
from elektrosila.reference import curves, steel
from elektrosila.solver import DesignLimits

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class Stage23L3ReviewFixesTests(unittest.TestCase):
    def test_p1_01_radial_ducts_honestly_unsupported_until_full_branch_verified(self):
        # FAZA 250 kW with radial_ducts_count=4 must NOT claim PASS with incomplete radial ventilation equations
        spec, ch = load_project(EXAMPLES / "faza_250kw_1000rpm.json")
        ch_rad = DesignChoices(
            **{
                **ch.to_dict(),
                "l1_mm": 370.0,
                "l2_mm": 375.0,
                "radial_ducts_count": 4,
                "radial_duct_width_mm": 10.0,
                "thermal_alpha2_override": 12e-5,
                "k_mk_pair": (1.0, 13.0),
            }
        )
        res = verify_motor(spec, ch_rad)
        self.assertEqual(res.status, OverallStatus.UNSUPPORTED)
        self.assertTrue(any(c.severity == CheckSeverity.UNSUPPORTED for c in res.checks))

    def test_p1_02_adkz_rejects_impossible_slot_fill_even_with_explicit_wire(self):
        spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        ch_overfill = DesignChoices(
            **{
                **ch.to_dict(),
                "stator_wire_id": "PET155_d1.3",
                "stator_ca": 5,
                "stator_cb": 1,
                "k_mk_pair": (1.0, 13.0),
            }
        )
        res = verify_motor(spec, ch_overfill)
        self.assertEqual(res.status, OverallStatus.FAIL)
        self.assertTrue(any(c.id == "STATOR_FILL_FACTOR" and c.severity == CheckSeverity.FAIL for c in res.checks))
        run = design_motor(spec, overrides=ch_overfill, limits=DesignLimits(max_candidates=20))
        self.assertNotEqual(run.status, "FEASIBLE")

    def test_p1_03_adkz_invalid_zero_or_bad_winding_inputs_return_error_never_crash(self):
        spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        base = {**ch.to_dict(), "k_mk_pair": (1.0, 13.0)}
        for bad_kw in (
            {"z1": 0},
            {"z2": 0},
            {"coil_pitch_slots": 0},
            {"parallel_branches": 0},
            {"conductors_per_slot": 0},
            {"parallel_branches": 3},  # 3 does not divide 2p=4
        ):
            res = verify_motor(spec, DesignChoices(**{**base, **bad_kw}))
            self.assertEqual(res.status, OverallStatus.ERROR, f"Expected ERROR for {bad_kw}, got {res.status}")

    def test_p1_04_overrides_validated_for_type_finiteness_and_not_silently_ignored(self):
        spec_cage, ch_cage = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        base_cage = {**ch_cage.to_dict(), "k_mk_pair": (1.0, 13.0)}
        # stator_layers=2 on single-layer ADKZ -> UNSUPPORTED (not silently ignored)
        r_layers = verify_motor(spec_cage, DesignChoices(**{**base_cage, "stator_layers": 2}))
        self.assertEqual(r_layers.status, OverallStatus.UNSUPPORTED)
        # radial_ducts_count=20 on ADKZ -> UNSUPPORTED (not silently ignored)
        r_rad_cage = verify_motor(spec_cage, DesignChoices(**{**base_cage, "radial_ducts_count": 20}))
        self.assertEqual(r_rad_cage.status, OverallStatus.UNSUPPORTED)
        # rotor_slot_depth_mm=NaN -> ERROR
        r_nan = verify_motor(spec_cage, DesignChoices(**{**base_cage, "rotor_slot_depth_mm": float("nan")}))
        self.assertEqual(r_nan.status, OverallStatus.ERROR)
        # Non-integer float radial_ducts_count=1.9 on ADFR -> ERROR
        spec_adfr, ch_adfr = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        r_float = verify_motor(
            spec_adfr,
            DesignChoices(**{**ch_adfr.to_dict(), "radial_ducts_count": 1.9, "k_mk_pair": (1.0, 13.0)}),  # type: ignore[arg-type]
        )
        self.assertEqual(r_float.status, OverallStatus.ERROR)

    def test_p1_05_adkz_ring_intersecting_rotor_bore_rejected(self):
        spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        ch_big_bore = DesignChoices(**{**ch.to_dict(), "d2_mm": 90.0, "k_mk_pair": (1.0, 13.0)})
        res = verify_motor(spec, ch_big_bore)
        self.assertIn(res.status, (OverallStatus.ERROR, OverallStatus.FAIL))
        self.assertTrue(any(c.id == "CAGE_RING_INTERSECTS_BORE" for c in res.checks))
        run = design_motor(spec, overrides=ch_big_bore, limits=DesignLimits(max_candidates=20))
        self.assertNotEqual(run.status, "FEASIBLE")

    def test_p1_06_adkz_thermal_honest_not_evaluated_without_fake_rotor_or_vent_zeros(self):
        spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res = verify_motor(spec, ch)
        assert res.thermal is not None
        # Rotor temperature, air flows and head must be None (NOT copied from stator or faked as 0.0)
        self.assertIsNone(res.thermal.rotor_temp_c)
        self.assertIsNone(res.thermal.stator_temp_c)
        self.assertIsNone(res.thermal.air_flow_required_m3_s)
        self.assertIsNone(res.thermal.air_flow_actual_m3_s)
        self.assertIsNone(res.thermal.air_head_pa)
        # Must emit explicit NOT_EVALUATED check for unmodeled IP44 finned housing & ventilation
        self.assertTrue(
            any(c.id == "ADKZ_THERMAL_HOUSING_MODEL" and c.severity == CheckSeverity.NOT_EVALUATED for c in res.checks)
        )

    def test_p1_07_circle_diagram_tilted_diameter_exact_on_circle_and_true_print_scale(self):
        for fname in ("variant8_90kw_1000rpm.json", "book_adkz_7_5kw_1500rpm.json"):
            spec, ch = load_project(EXAMPLES / fname)
            res = verify_motor(spec, ch)
            cd = _compute_circle_diagram_geometry(res, max_width_mm=156.0, max_height_mm=86.0)
            mx, my = cd["center_mm"]
            radius = cd["radius_mm"]
            # P0, K, N, P_inf must ALL lie on the circle to < 1e-6 mm!
            for pt_name in ("p0_mm", "k_mm", "n_mm", "pinf_mm"):
                px, py = cd[pt_name]
                dist_err = abs(math.hypot(px - mx, py - my) - radius)
                self.assertLess(dist_err, 1e-6, f"{fname} {pt_name} off circle by {dist_err:.4g} mm")
            # Printed diameter must fit inside physical box so PDF scale is 1:1 true mm
            self.assertLessEqual(2.0 * radius, 156.0 + 1e-6)
            self.assertAlmostEqual(cd["diameter_mm"], 2.0 * radius, places=6)

        with tempfile.TemporaryDirectory() as td:
            spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
            res = verify_motor(spec, ch)
            pdfs = export_pdf_sheets(res, Path(td))
            self.assertTrue((Path(td) / "characteristics_A4.pdf").is_file())
            self.assertEqual(len(pdfs), 4)

    def test_p2_steel_2013_monotone_junction_curves_and_solver_fast_steel_check(self):
        # Steel 2013 tooth H(B) must be monotonically non-decreasing across 1.80 -> 1.8001 T
        h_180 = steel.steel_tooth_h("2013", 1.80, 0.0)
        h_18001 = steel.steel_tooth_h("2013", 1.8001, 0.0)
        self.assertGreaterEqual(h_18001, h_180)
        # LV 12-pole cos_phi must NOT silently return HV curve
        with self.assertRaises(ValueError):
            curves.evaluate_cos_phi(250.0, 12, adfr_ip23=True, high_voltage=False)
        # Solver on unsupported steel h=400 (6000 V star, manual eta/cos) must return UNSUPPORTED immediately
        hv_spec = MotorSpec(p2_kw=400.0, speed_rpm=1000.0, voltage_v=6000.0, connection="star")
        run = design_motor(
            hv_spec,
            overrides=DesignChoices(shaft_height_mm=400, eta_preliminary=0.94, cos_phi_preliminary=0.85),
            limits=DesignLimits(max_candidates=100),
        )
        self.assertEqual(run.status, "UNSUPPORTED")
        self.assertLessEqual(run.candidates_evaluated, 1)


if __name__ == "__main__":
    unittest.main()
