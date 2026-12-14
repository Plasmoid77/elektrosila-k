"""Regression tests reproducing all 12 P1 findings from Astra 6.3 L3 review."""

import json
import tempfile
import unittest
from pathlib import Path

from elektrosila.calculation.magnetic import calc_magnetic
from elektrosila.cli import main as cli_main
from elektrosila.design import design_motor, load_project, verify_motor
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec, OverallStatus
from elektrosila.reference import steel
from elektrosila.solver import DesignLimits
from elektrosila.tui.app import ElektrosilaApp

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class L3ReviewRegressionTests(unittest.IsolatedAsyncioTestCase):
    def test_p1_01_no_silent_thermal_velocity_clamping(self):
        # 250 kW / 1000 rpm has v2 ~ 24.92 m/s > 9-27_c_p6 max 23.961 m/s -> must NOT silently clamp!
        spec, choices = load_project(EXAMPLES / "faza_250kw_1000rpm.json")
        # Without explicit thermal_alpha2_override, thermal stage must report UNSUPPORTED
        no_override = DesignChoices(shaft_height_mm=choices.shaft_height_mm, winding_insertion=choices.winding_insertion)
        res = verify_motor(spec, no_override)
        self.assertEqual(res.status, OverallStatus.UNSUPPORTED)
        self.assertTrue(any(c.id == "THERMAL_CURVE_DOMAIN" and c.severity == CheckSeverity.UNSUPPORTED for c in res.checks))

    def test_p1_02_thermal_branch_and_k_air_for_10_12_poles(self):
        # 110 kW, 600 rpm (10 poles) with t_env_c=65 must select 9-24_e_3 and k_air=0.73 -> stator > 155 C (FAIL)
        spec = MotorSpec(p2_kw=110.0, speed_rpm=600.0, voltage_v=380.0, connection="delta")
        res = verify_motor(spec, DesignChoices(t_env_c=65.0))
        assert res.thermal is not None
        self.assertGreater(res.thermal.stator_temp_c, 155.0)
        self.assertTrue(any(c.id == "THERMAL_CLASS_LIMIT" and c.severity == CheckSeverity.FAIL for c in res.checks))

    def test_p1_03_steel_2312_no_bogus_extrapolation_or_base_substitution(self):
        # Below 1.00 T in App. 9 must raise ValueError (not silently substitute App. 6 base 1.90 A/cm)
        with self.assertRaises(ValueError):
            steel.steel_2312_tooth_h(0.90, 0.0)
        # Above 2.44 T (beyond digitized app15_k0) must raise ValueError (no unbounded linear extrapolation)
        with self.assertRaises(ValueError):
            steel.steel_2312_tooth_h(3.0, 0.0)
        # Inside digitized app15_k0 (1.89..2.44 T) works cleanly with digitized App. 15 curve
        h_210 = steel.steel_2312_tooth_h(2.10, 0.0)
        self.assertGreater(h_210, 100.0)
        self.assertLess(h_210, 125.0)
        # Out-of-range flux in magnetic stage (e.g. huge l1_mm=1200) must return UNSUPPORTED, never crash
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        ch_long = DesignChoices(**{**ch.to_dict(), "l1_mm": 1200.0, "l2_mm": 1205.0, "k_mk_pair": (1.0, 13.0)})
        res = verify_motor(spec, ch_long)
        self.assertEqual(res.status, OverallStatus.UNSUPPORTED)

    def test_p1_04_simpson_applies_local_kz_for_middle_section(self):
        # 110 kW / 1000 rpm has Bz1_cp > 1.80 T: middle section must apply local kz1_cp, not kz=0
        spec = MotorSpec(p2_kw=110.0, speed_rpm=1000.0, voltage_v=380.0, connection="delta")
        res = verify_motor(spec, DesignChoices())
        assert res.dimensions and res.stator and res.rotor and res.magnetic
        # Recompute middle section with local kz vs kz=0 and verify Fz1 matches local kz
        st, d = res.stator, res.dimensions
        t1_max = 3.141592653589793 * (d.d1_mm + 2.0 * st.hp1_mm) / d.z1
        bz1_max = t1_max - st.bp1_mm
        bz1_cp = 0.5 * (st.bz1_min_mm + bz1_max)
        t1_cp = 3.141592653589793 * (d.d1_mm + st.hp1_mm) / d.z1
        kz1_cp = t1_cp / (bz1_cp * d.kc) - 1.0
        b_cp = st.t1_mm * st.b_delta_t / (bz1_cp * d.kc)
        if b_cp > 1.80:
            kz1_max = st.t1_min_mm / (st.bz1_min_mm * d.kc) - 1.0
            kz1_min = t1_max / (bz1_max * d.kc) - 1.0
            b_min = st.t1_mm * st.b_delta_t / (bz1_max * d.kc)
            h_expected = (
                steel.steel_2312_tooth_h(st.b_z1_max_t, kz1_max)
                + 4.0 * steel.steel_2312_tooth_h(b_cp, kz1_cp)
                + steel.steel_2312_tooth_h(b_min, kz1_min if b_min > 1.80 else 0.0)
            ) / 6.0
            self.assertAlmostEqual(res.magnetic.f_z1_a, 0.1 * h_expected * st.hp1_mm, places=4)

    def test_p1_05_linear_stray_loss_on_working_points(self):
        # Goldberg (9-274) Table 9-24: P_d scales linearly with P2 (0.005 * P2_current / eta')
        spec, ch = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        res = verify_motor(spec, ch)
        assert res.operating
        pt25 = res.operating.working_points[0]
        pt100 = res.operating.working_points[3]
        self.assertAlmostEqual(pt25.p_d_w / pt100.p_d_w, 0.25, places=4)

    def test_p1_06_circle_diagram_cp_in_w_per_mm(self):
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res = verify_motor(spec, ch)
        assert res.operating
        # c_p_w_per_mm must be in W/mm (~1140), NOT kW/mm (1.14)
        self.assertGreater(res.operating.circle.c_p_w_per_mm, 500.0)

    def test_p1_07_no_catalog_bypass_and_clean_lookup_errors(self):
        # 100 kW / 1000 rpm is NOT in Table 9-1 even when shaft_height_mm=280 is supplied
        res100 = verify_motor(MotorSpec(p2_kw=100.0, speed_rpm=1000.0), DesignChoices(shaft_height_mm=280))
        self.assertEqual(res100.status, OverallStatus.UNSUPPORTED)

        # Missing Table 9-9 / 9-12 entry must return UNSUPPORTED, not raw ValueError
        res45 = verify_motor(MotorSpec(p2_kw=45.0, speed_rpm=600.0), DesignChoices(shaft_height_mm=250))
        self.assertEqual(res45.status, OverallStatus.UNSUPPORTED)

        # Unknown wire_id, mismatched round wire for rect slot, unknown rotor_bar_id -> ERROR (no crash)
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        for kw in (
            {"stator_wire_id": "DOES_NOT_EXIST"},
            {"stator_wire_id": "PET155_d0.06"},
            {"rotor_bar_id": "DOES_NOT_EXIST"},
        ):
            bad_ch = DesignChoices(**{**ch.to_dict(), **kw, "k_mk_pair": (1.0, 13.0)})
            r = verify_motor(spec, bad_ch)
            self.assertEqual(r.status, OverallStatus.ERROR)

    def test_p1_08_unknown_top_level_json_keys_and_cli_error(self):
        with tempfile.TemporaryDirectory() as td:
            bad = Path(td) / "typo.json"
            bad.write_text(
                json.dumps({"spec": {"p2_kw": 90.0, "speed_rpm": 1000.0}, "choises": {"shaft_height_mm": 280}}),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                load_project(bad)
            rc = cli_main(["verify", str(bad), "--out-dir", str(Path(td) / "out")])
            self.assertEqual(rc, 2)

    def test_p1_09_invalid_physical_overrides_rejected(self):
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        for kw in (
            {"thermal_alpha2_override": -0.0001},
            {"thermal_alpha2_override": 0.0},
            {"eta_preliminary": 0.0},
            {"delta_mm": 0.0},
            {"d2_mm": 290.0},
            {"axial_ducts_count": 30},
        ):
            bad_ch = DesignChoices(**{**ch.to_dict(), **kw, "k_mk_pair": (1.0, 13.0)})
            r = verify_motor(spec, bad_ch)
            self.assertIn(r.status, (OverallStatus.ERROR, OverallStatus.FAIL), f"Failed to reject {kw}")

    def test_p1_10_table_9_10_ducts_and_zero_ducts_zero_diameter(self):
        spec160, ch160 = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        ch_zero = DesignChoices(**{**ch160.to_dict(), "axial_ducts_count": 0, "k_mk_pair": (1.0, 13.0)})
        res_zero = verify_motor(spec160, ch_zero)
        assert res_zero.dimensions and res_zero.rotor
        self.assertEqual(res_zero.dimensions.axial_duct_diameter_mm, 0.0)
        self.assertGreater(res_zero.rotor.hc2_mm, 110.0)

        # Table 9-10 defaults for h=355, 2p=6 -> 12x50 mm
        spec250, _ = load_project(EXAMPLES / "faza_250kw_1000rpm.json")
        res250 = verify_motor(spec250, DesignChoices(shaft_height_mm=355))
        assert res250.dimensions
        self.assertEqual((res250.dimensions.axial_ducts_count, res250.dimensions.axial_duct_diameter_mm), (12, 50.0))

    def test_p1_11_solver_searches_all_branches_bars_and_honors_c2(self):
        spec = MotorSpec(p2_kw=90.0, speed_rpm=1000.0, voltage_v=380.0, connection="delta")
        # 1) Must reach parallel_branches=2 when wire is fixed
        run1 = design_motor(
            spec,
            overrides=DesignChoices(shaft_height_mm=280, stator_wire_id="PETP155_1.8x3", stator_ca=2, stator_cb=1),
            limits=DesignLimits(max_candidates=300, max_seconds=8.0),
        )
        self.assertEqual(run1.status, "FEASIBLE")

        # 2) Must find APP2_18.0x3.28 (or other bar) when insulation_one_sided_factor=1.0 on Variant 8 stator
        _, ch_v8 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        ov_v8 = DesignChoices(**{**ch_v8.to_dict(), "rotor_bar_id": None, "insulation_one_sided_factor": 1.0, "k_mk_pair": (1.0, 13.0)})
        run2 = design_motor(spec, overrides=ov_v8, limits=DesignLimits(max_candidates=200, max_seconds=8.0))
        self.assertEqual(run2.status, "FEASIBLE")

        # 3) Fixed rotor_elementary_count=2 must be honored even when rotor_bar_id is None
        run3 = design_motor(spec, overrides=DesignChoices(rotor_elementary_count=2), limits=DesignLimits(max_candidates=150, max_seconds=8.0))
        if run3.best is not None and run3.best.rotor is not None:
            self.assertEqual(run3.best.rotor.elementary_count, 2)

    async def test_p1_12_tui_preserves_uneditable_spec_fields(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "cage.json"
            p.write_text(
                json.dumps({"spec": {"p2_kw": 90.0, "speed_rpm": 1000.0, "rotor_type": "cage"}}),
                encoding="utf-8",
            )
            app = ElektrosilaApp(project_path=p)
            async with app.run_test() as pilot:
                await pilot.pause()
                await pilot.press("f5")
                await pilot.pause()
                assert app.last_result is not None
                self.assertEqual(app.last_result.spec.rotor_type, "cage")
                self.assertEqual(app.last_result.status, OverallStatus.UNSUPPORTED)


if __name__ == "__main__":
    unittest.main()
