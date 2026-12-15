"""Regression tests reproducing all 9 P1 findings (+ key P2 fixes) from Astra 6.3 L3 review of Stage 4."""

import math
import subprocess
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from elektrosila.calculation.construction import _select_bearing
from elektrosila.cli import main as cli_main
from elektrosila.design import design_motor, load_project, verify_motor
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec, OverallStatus
from elektrosila.drawings.pdf import export_construction_pdf_sheets
from elektrosila.drawings.shaft_and_assembly import build_longitudinal_assembly_drawing
from elektrosila.reference import catalog
from elektrosila.reports import render_bom_markdown, run_normcontrol
from elektrosila.solver import DesignLimits

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class Stage4L3ReviewFixesTests(unittest.TestCase):
    def test_p1_01_small_adkz_0_12kw_does_not_crash_zero_division(self):
        spec = MotorSpec(
            p2_kw=0.12,
            speed_rpm=1500.0,
            voltage_v=380.0,
            connection="delta",
            ip="IP44",
            cooling="IC0141",
            insulation_class="B",
            rotor_type="cage",
        )
        run = design_motor(spec, limits=DesignLimits(max_candidates=60, max_seconds=4.0))
        self.assertIn(run.status, ("FEASIBLE", "EXHAUSTED", "BUDGET_EXCEEDED"))

    def test_p1_02_adkz_4kw_h112_delta_remains_feasible_no_solver_regression(self):
        spec = MotorSpec(
            p2_kw=4.0,
            speed_rpm=1500.0,
            voltage_v=380.0,
            connection="delta",
            ip="IP44",
            cooling="IC0141",
            insulation_class="B",
            rotor_type="cage",
        )
        run = design_motor(
            spec,
            overrides=DesignChoices(shaft_height_mm=112),
            limits=DesignLimits(max_candidates=120, max_seconds=6.0),
        )
        self.assertEqual(run.status, "FEASIBLE")
        self.assertIsNotNone(run.best)

    def test_p1_03_shaft_step_diameters_strictly_increasing_never_equal(self):
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        ch_72 = DesignChoices(**{**ch.to_dict(), "d2_mm": 72.0, "k_mk_pair": (1.0, 13.0)})
        res = verify_motor(spec, ch_72)
        assert res.construction is not None
        sh = res.construction.shaft
        self.assertLess(sh.d_extension_mm, sh.d_bearing_mm)
        self.assertLess(sh.d_bearing_mm, sh.d_core_seat_mm)
        step_chk = next(c for c in res.checks if c.id == "SHAFT_SHOULDER_STEP")
        self.assertEqual(step_chk.severity, CheckSeverity.PASS)

    def test_p1_04_piecewise_stepped_shaft_deflection_and_critical_speed(self):
        spec = MotorSpec(
            p2_kw=3.0,
            speed_rpm=1500.0,
            voltage_v=380.0,
            connection="star",
            ip="IP44",
            cooling="IC0141",
            insulation_class="B",
            rotor_type="cage",
        )
        res = verify_motor(spec, DesignChoices(delta_mm=0.16))
        assert res.construction is not None and res.dimensions is not None
        sh = res.construction.shaft
        # Exact piecewise Euler-Bernoulli integration gives ~0.0192 mm > 0.016 mm (FAIL), not 0.01466 mm!
        self.assertGreater(sh.deflection_mm, sh.deflection_limit_mm)
        self.assertGreater(sh.deflection_mm, 0.018)
        self.assertLess(sh.critical_speed_rpm, 15000.0)
        defl_chk = next(c for c in res.checks if c.id == "SHAFT_DEFLECTION")
        self.assertEqual(defl_chk.severity, CheckSeverity.FAIL)

    def test_p1_05_key_length_strictly_from_gost_23360_standard_series(self):
        std_lengths = set(catalog.key_standard_lengths_gost_23360())
        self.assertNotIn(30.0, std_lengths)
        self.assertNotIn(130.0, std_lengths)
        for fname in ("book_160kw_1000rpm.json", "variant8_90kw_1000rpm.json", "book_adkz_7_5kw_1500rpm.json"):
            spec, ch = load_project(EXAMPLES / fname)
            res = verify_motor(spec, ch)
            assert res.construction is not None
            self.assertIn(res.construction.shaft.key_length_mm, std_lengths)
        spec_3 = MotorSpec(
            p2_kw=3.0,
            speed_rpm=1500.0,
            voltage_v=380.0,
            connection="star",
            ip="IP44",
            cooling="IC0141",
            insulation_class="B",
            rotor_type="cage",
        )
        r3 = verify_motor(spec_3, DesignChoices())
        assert r3.construction is not None
        self.assertIn(r3.construction.shaft.key_length_mm, std_lengths)

    def test_p1_06_bearing_315_gost_8338_c_dyn_112kn_and_monotone_catalog(self):
        brgs = catalog.bearings_gost_8338()
        b315 = next(b for b in brgs if b["gost"] == "315")
        self.assertAlmostEqual(float(b315["c_dyn_kn"]), 112.0, places=3)
        sel = _select_bearing(75.0, 3, 8900.0, 1000.0)
        self.assertEqual(sel.designation_gost, "315")
        self.assertLess(sel.life_l10h_hours, 20000.0)
        self.assertAlmostEqual(sel.life_l10h_hours, 19222.0, delta=20.0)
        # Strict monotonicity of C and C0 within each series
        for series in (2, 3):
            s_rows = sorted([b for b in brgs if int(b["series"]) == series], key=lambda x: float(x["d_mm"]))
            c_vals = [float(b["c_dyn_kn"]) for b in s_rows]
            c0_vals = [float(b["c0_stat_kn"]) for b in s_rows]
            self.assertEqual(c_vals, sorted(c_vals))
            self.assertEqual(c0_vals, sorted(c0_vals))

    def test_p1_07_longitudinal_assembly_valid_feet_clearance_and_bearing_housing_contact(self):
        for fname in ("book_160kw_1000rpm.json", "variant8_90kw_1000rpm.json", "book_adkz_7_5kw_1500rpm.json"):
            spec, ch = load_project(EXAMPLES / fname)
            res = verify_motor(spec, ch)
            assert res.construction is not None and res.dimensions is not None
            h_env = res.construction.housing
            r_frame = 0.5 * h_env.frame_outer_d_mm
            r_dn1 = 0.5 * res.dimensions.dn1_mm
            # Frame outer radius MUST be strictly smaller than shaft height h so mounting feet exist below frame
            self.assertLess(r_frame, h_env.shaft_height_mm - 3.0, f"{fname}: r_frame={r_frame} >= h={h_env.shaft_height_mm}")
            dwg = build_longitudinal_assembly_drawing(res)
            # Feet baseline at y = -h must be drawn and foot top strictly below -r_frame (never intersecting frame/core!)
            foot_axis = [l for l in dwg.lines if l.layer == "AXIS" and abs(l.y0 + h_env.shaft_height_mm) < 1e-6 and abs(l.y1 + h_env.shaft_height_mm) < 1e-6]
            self.assertTrue(foot_axis, f"{fname}: mounting feet missing at y=-{h_env.shaft_height_mm}")
            # Horizontal contour line along bearing outer ring y = +r_brg_out must have a boss rectangle above it
            brg = res.construction.bearing_de
            r_brg_out = 0.5 * brg.outer_d_mm
            boss_outer_lines = [
                l
                for l in dwg.lines
                if l.layer == "CONTOUR"
                and abs(l.y0 - l.y1) < 1e-6
                and r_brg_out + 1.0 < l.y0 < r_dn1
                and abs(abs(l.x1 - l.x0) - brg.width_mm) < 1e-3
            ]
            self.assertGreaterEqual(len(boss_outer_lines), 2, f"{fname}: end-shield bearing housing boss missing over width B={brg.width_mm}")

        # P2-5: ADKZ end-ring drawn height must equal exact ring_height_mm
        spec_k, ch_k = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res_k = verify_motor(spec_k, ch_k)
        assert res_k.rotor_cage is not None and res_k.dimensions is not None
        dwg_k = build_longitudinal_assembly_drawing(res_k)
        r_dn2 = 0.5 * res_k.dimensions.dn2_mm
        ring_top_lines = [
            l for l in dwg_k.lines if l.layer == "CONTOUR" and abs(l.y0 - r_dn2) < 1e-6 and abs(l.y1 - r_dn2) < 1e-6 and abs(abs(l.x1 - l.x0) - res_k.rotor_cage.ring_width_mm) < 1e-3
        ]
        self.assertGreaterEqual(len(ring_top_lines), 2)

    def test_p1_08_pdf_fits_consistent_with_bom_and_failed_calc_not_falsely_printed_le(self):
        # 90 kW has d_ext=60 > 50 -> m6 in con.fits -> PDF must print m6 (not hardcoded k6)
        spec_90, ch_90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res_90 = verify_motor(spec_90, ch_90)
        assert res_90.construction is not None
        ext_fit = next(f.fit for f in res_90.construction.fits if "Выходной конец вала" in f.joint)
        self.assertEqual(ext_fit, "m6")
        with tempfile.TemporaryDirectory() as td:
            p_shaft, _ = export_construction_pdf_sheets(res_90, Path(td))
            txt_90 = subprocess.check_output(["pdftotext", str(p_shaft), "-"], text=True)
            self.assertIn("60 m6", txt_90)
            self.assertNotIn("60 k6", txt_90)

        # Failed deflection on 7.5 kW with d2_mm=30 -> PDF must NOT print "≤" and must include FAIL warning banner
        spec_75, ch_75 = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res_fail = verify_motor(spec_75, DesignChoices(**{**ch_75.to_dict(), "d2_mm": 30.0, "k_mk_pair": (1.0, 13.0)}))
        self.assertEqual(res_fail.status, OverallStatus.FAIL)
        with tempfile.TemporaryDirectory() as td:
            p_shaft_f, p_long_f = export_construction_pdf_sheets(res_fail, Path(td))
            txt_f = subprocess.check_output(["pdftotext", str(p_shaft_f), "-"], text=True)
            txt_lf = subprocess.check_output(["pdftotext", str(p_long_f), "-"], text=True)
            self.assertNotIn("≤", txt_f)
            self.assertIn("НЕ ПРОШЁЛ ПОВЕРКУ", txt_f)
            self.assertIn("НЕ ПРОШЁЛ ПОВЕРКУ", txt_lf)

    def test_p1_09_normcontrol_catches_failed_key_missing_shaft_nde_bearing_and_cli_runs_it(self):
        # 160 kW with d2_mm=81 -> KEY_CRUSHING_STRESS FAIL -> normcontrol MUST FAIL
        spec_160, ch_160 = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        res_bad_key = verify_motor(spec_160, DesignChoices(**{**ch_160.to_dict(), "d2_mm": 81.0, "k_mk_pair": (1.0, 13.0)}))
        self.assertEqual(res_bad_key.status, OverallStatus.FAIL)
        norm_bad = run_normcontrol(res_bad_key)
        self.assertTrue(any(c.severity == CheckSeverity.FAIL for c in norm_bad))

        # Deleting shaft item from BOM MUST FAIL normcontrol
        spec_90, ch_90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res_90 = verify_motor(spec_90, ch_90)
        assert res_90.construction is not None
        bom_no_shaft = tuple(item for item in res_90.construction.bom if "вал" not in item.name.lower())
        res_no_shaft = replace(res_90, construction=replace(res_90.construction, bom=bom_no_shaft))
        norm_no_shaft = run_normcontrol(res_no_shaft)
        self.assertTrue(any(c.id == "NORM_BOM_COMPLETE" and c.severity == CheckSeverity.FAIL for c in norm_no_shaft))

        # Failing NDE bearing MUST FAIL normcontrol even if DE passes
        bad_nde = replace(res_90.construction.bearing_nde, life_l10h_hours=5000.0)
        res_bad_nde = replace(res_90, construction=replace(res_90.construction, bearing_nde=bad_nde))
        norm_bad_nde = run_normcontrol(res_bad_nde)
        self.assertTrue(any(c.id == "NORM_BEARING_LIFE" and c.severity == CheckSeverity.FAIL for c in norm_bad_nde))

        # P2-3: Active steel sum matches stator + rotor steel, and BOM markdown has GOST 2.106 sections
        assert res_90.mechanical is not None
        self.assertAlmostEqual(
            res_90.mechanical.active_steel_kg,
            res_90.mechanical.stator_steel_kg + res_90.mechanical.rotor_steel_kg,
            places=6,
        )
        bom_md = render_bom_markdown(res_90)
        self.assertIn("Сборочные единицы", bom_md)
        self.assertIn("Детали", bom_md)
        self.assertIn("Стандартные изделия", bom_md)

        # CLI automatically runs normcontrol and writes normcontrol.md
        with tempfile.TemporaryDirectory() as td:
            out = Path(td)
            rc = cli_main(["verify", str(EXAMPLES / "variant8_90kw_1000rpm.json"), "--out-dir", str(out), "--dxf"])
            self.assertEqual(rc, 0)
            self.assertTrue((out / "normcontrol.md").is_file())
            self.assertIn("NORM_DXF_AUDIT", (out / "normcontrol.md").read_text(encoding="utf-8"))

    def test_round2_p1_and_p2_keyway_shield_clearance_independent_bom_and_dxf_normcontrol(self):
        import ezdxf

        # 1. Keyway must lie strictly OUTSIDE DE end-shield (zero axial/radial collision)
        for fname in ("book_160kw_1000rpm.json", "variant8_90kw_1000rpm.json", "book_adkz_7_5kw_1500rpm.json"):
            spec, ch = load_project(EXAMPLES / fname)
            res = verify_motor(spec, ch)
            assert res.construction is not None
            dwg = build_longitudinal_assembly_drawing(res)
            brg = res.construction.bearing_de
            x_shield_l = -0.5 * res.construction.shaft.bearing_span_mm - 0.5 * brg.width_mm - res.construction.housing.shield_thickness_mm
            # All keyway arcs must have center.x + radius < x_shield_l (strictly outside shield!)
            self.assertEqual(len(dwg.arcs), 2)
            for arc in dwg.arcs:
                self.assertLess(arc.cx + arc.radius, x_shield_l - 1.0, f"{fname}: keyway collides with DE shield")

        # 2. Deleting bearing item (pos 8) MUST FAIL NORM_BOM_COMPLETE (not spoofed by "Щит подшипниковый")
        spec_90, ch_90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res_90 = verify_motor(spec_90, ch_90)
        assert res_90.construction is not None
        bom_no_brg = tuple(it for it in res_90.construction.bom if it.pos != 8)
        res_no_brg = replace(res_90, construction=replace(res_90.construction, bom=bom_no_brg))
        norm_no_brg = run_normcontrol(res_no_brg)
        self.assertTrue(any(c.id == "NORM_BOM_COMPLETE" and c.severity == CheckSeverity.FAIL for c in norm_no_brg))

        # 3. Replacing key length with out-of-range 250 mm MUST FAIL NORM_KEY_STANDARD
        sh_bad_k = replace(res_90.construction.shaft, key_length_mm=250.0)
        res_bad_k = replace(res_90, construction=replace(res_90.construction, shaft=sh_bad_k))
        self.assertTrue(any(c.id == "NORM_KEY_STANDARD" and c.severity == CheckSeverity.FAIL for c in run_normcontrol(res_bad_k)))

        # 4. Duplicate fit replacing shield-frame lock MUST FAIL NORM_FITS_COMPLETE
        fits_bad = tuple(f for f in res_90.construction.fits if "щит" not in f.joint.lower()) + (res_90.construction.fits[0],)
        res_bad_fits = replace(res_90, construction=replace(res_90.construction, fits=fits_bad))
        self.assertTrue(any(c.id == "NORM_FITS_COMPLETE" and c.severity == CheckSeverity.FAIL for c in run_normcontrol(res_bad_fits)))

        # 5. Stator length l1=135 > l2=55 must NOT cause stator end-windings to intersect DE/NDE shields
        spec_75, ch_75 = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res_l1 = verify_motor(spec_75, DesignChoices(**{**ch_75.to_dict(), "l1_mm": 135.0, "l2_mm": 55.0, "k_mk_pair": (1.0, 13.0)}))
        assert res_l1.construction is not None and res_l1.stator is not None
        x_brg_in = 0.5 * res_l1.construction.shaft.bearing_span_mm - 0.5 * res_l1.construction.bearing_de.width_mm
        self.assertGreater(x_brg_in, 0.5 * 135.0 + res_l1.stator.l_turn1_mm + 10.0)

        # 6. Corrupt empty DXF & AXIS linetype CONTINUOUS both fail NORM_DXF_AUDIT cleanly without crashing
        with tempfile.TemporaryDirectory() as td:
            p_empty = Path(td) / "empty.dxf"
            p_empty.write_text("", encoding="utf-8")
            nc_empty = run_normcontrol(res_90, dxf_paths=[p_empty])
            self.assertTrue(any(c.id == "NORM_DXF_AUDIT" and c.severity == CheckSeverity.FAIL for c in nc_empty))

            p_bad_lt = Path(td) / "bad_lt.dxf"
            doc = ezdxf.new("R2010", setup=True)
            doc.layers.add("CONTOUR")
            doc.layers.add("AXIS", linetype="CONTINUOUS")
            doc.saveas(p_bad_lt)
            nc_lt = run_normcontrol(res_90, dxf_paths=[p_bad_lt])
            self.assertTrue(any(c.id == "NORM_DXF_AUDIT" and c.severity == CheckSeverity.FAIL for c in nc_lt))

        # 7. P3: Adaptive precision distinguishes 0.019221 > 0.019200 in shaft_A3.pdf
        spec_3 = MotorSpec(p2_kw=3.0, speed_rpm=1500.0, voltage_v=380.0, connection="star", ip="IP44", cooling="IC0141", insulation_class="B", rotor_type="cage")
        r_prec = verify_motor(spec_3, DesignChoices(delta_mm=0.192))
        assert r_prec.construction is not None
        with tempfile.TemporaryDirectory() as td:
            p_sh, _ = export_construction_pdf_sheets(r_prec, Path(td))
            txt = subprocess.check_output(["pdftotext", str(p_sh), "-"], text=True)
            self.assertNotIn("0.0192 мм > (НЕ ПРОЙДЕНО!) 0.0192 мм", txt)
            self.assertIn("0.019200", txt)


if __name__ == "__main__":
    unittest.main()
