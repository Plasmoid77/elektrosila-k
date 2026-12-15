"""TDD tests for Stage 3: ADKZ (squirrel-cage) core, bug fixes, Example 1 (7.5 kW), solver, drawings, CLI."""

import tempfile
import unittest
from pathlib import Path

import ezdxf

from elektrosila.cli import main as cli_main
from elektrosila.design import design_motor, load_project, verify_motor
from elektrosila.domain import DesignChoices, MotorSpec, OverallStatus
from elektrosila.drawings.dxf import export_dxf_sheets
from elektrosila.drawings.pdf import export_pdf_sheets
from elektrosila.reference import catalog, curves
from elektrosila.reports import render_markdown
from elektrosila.solver import DesignLimits
from elektrosila.tui.app import ElektrosilaApp

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class Stage3AdkzTests(unittest.IsolatedAsyncioTestCase):
    def test_adkz_reference_catalog_and_curves_pchip(self):
        rows = catalog.adkz_catalog_candidates(7.5, 1500.0)
        self.assertTrue(rows)
        self.assertIn(132, [int(r["height_mm"]) for r in rows])

        # Fig. 9-12 approved linear segment
        hp2 = curves.evaluate_adkz_rotor_depth(233.0, form=1, poles=4)
        self.assertAlmostEqual(hp2, 27.29, delta=0.1)
        with self.assertRaises(ValueError):
            curves.evaluate_adkz_rotor_depth(50.0, form=1, poles=4)

        # Fig. 9-17 power law
        self.assertAlmostEqual(curves.evaluate_kd2_cage(1.0), 0.1, places=6)
        self.assertAlmostEqual(curves.evaluate_kd2_cage(8.0), 0.002, places=6)
        with self.assertRaises(ValueError):
            curves.evaluate_kd2_cage(0.9)
        with self.assertRaises(ValueError):
            curves.evaluate_kd2_cage(8.5)

        # Fig. 9-23 shape-preserving PCHIP (zero extrapolation)
        self.assertAlmostEqual(curves.evaluate_fig_9_23("phi", 0.0), 0.0, places=6)
        self.assertAlmostEqual(curves.evaluate_fig_9_23("psi", 0.0), 1.0, places=6)
        phi_mid = curves.evaluate_fig_9_23("phi", 2.0)
        psi_mid = curves.evaluate_fig_9_23("psi", 2.0)
        self.assertAlmostEqual(phi_mid, 0.80, delta=0.10)
        self.assertAlmostEqual(psi_mid, 0.71, delta=0.05)
        with self.assertRaises(ValueError):
            curves.evaluate_fig_9_23("phi", 5.0)

    def test_benchmark_goldberg_example1_adkz_7_5kw_and_bug_fixes(self):
        spec, choices = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res = verify_motor(spec, choices)
        self.assertIn(res.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        assert (
            res.dimensions
            and res.stator
            and res.rotor_cage
            and res.magnetic
            and res.circuit
            and res.operating
            and res.torque
            and res.starting
            and res.thermal
            and res.mechanical
            and res.geometry
        )
        self.assertIsNone(res.rotor)
        self.assertEqual(res.dimensions.height_mm, 132)
        self.assertEqual(res.dimensions.dn1_mm, 233.0)
        self.assertEqual(res.dimensions.d1_mm, 153.0)
        self.assertEqual((res.dimensions.z1, res.dimensions.z2), (36, 34))
        self.assertEqual(res.dimensions.steel_grade, "2013")

        # Nominal performance close to Goldberg Example 1 (~87.5% eta, ~0.87 cos phi, ~2.5% slip)
        self.assertGreater(res.operating.nominal.eta_pct, 83.0)
        self.assertLess(res.operating.nominal.eta_pct, 92.0)
        self.assertGreater(res.operating.nominal.cos_phi, 0.80)
        self.assertLess(res.operating.nominal.cos_phi, 0.94)
        self.assertGreater(res.torque.m_max_ratio, 1.8)
        self.assertGreater(res.starting.i_start_ratio, 4.0)
        self.assertLess(res.starting.i_start_ratio, 9.5)
        self.assertGreater(res.starting.m_start_ratio, 1.0)
        # IP44 finned housing & ventilation are honestly NOT_EVALUATED (no fabricated rotor temp or 0.0 air flows)
        self.assertIsNone(res.thermal.stator_temp_c)
        self.assertIsNone(res.thermal.rotor_temp_c)
        self.assertGreater(res.thermal.dt_stator_over_air_c, 5.0)
        self.assertGreater(res.mechanical.total_mass_kg, 45.0)
        self.assertLess(res.mechanical.total_mass_kg, 85.0)

        # Bug fix #1 (FAZA cage_start.py:93): r_k_start uses (1 + rho1^2), NOT (1 + rho1)^2
        cir = res.circuit
        st_res = res.starting
        mt = 1.0 + 0.004 * (75.0 - 20.0)  # Class B reference temperature (75 C)
        expected_rkp = cir.r1_circuit_ohm + st_res.r2_start_prime_20_ohm * mt * (1.0 + cir.tau1) ** 2 * (
            1.0 + cir.rho1 * cir.rho1
        )
        self.assertAlmostEqual(st_res.r_k_start_ohm, expected_rkp, places=5)

        # Bug fix #2 (FAZA cage_advanced.py:95): stator variable permeance uses (bp1 + 2*bsh1), NOT (bp1 + bsh1)
        kb1_p = 0.2 + 0.8 * res.stator.beta1
        expected_lp1_var = (
            3.0 * res.stator.hk1_mm / (res.stator.bp1_mm + 2.0 * res.stator.bsh1_mm)
            + res.stator.hsh1_mm / res.stator.bsh1_mm
        ) * kb1_p
        self.assertAlmostEqual(res.torque.lambda_1_var, expected_lp1_var + cir.lambda_d1, places=5)

        # Bug fix #3 (FAZA cage_start.py:83,88): x2 scales by (lambda_total2_start / lambda_total2) at starting
        l2_tot = cir.lambda_p2 + cir.lambda_d2 + cir.lambda_l2
        expected_x_sum = cir.x1_circuit_ohm + cir.x2_circuit_ohm * (st_res.lambda_total2_start / l2_tot)
        self.assertAlmostEqual(st_res.x_var_start_ohm + st_res.x_fixed_start_ohm, expected_x_sum, places=5)

    def test_adkz_design_solver_3kw_and_7_5kw(self):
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
        run = design_motor(spec, limits=DesignLimits(max_candidates=120, max_seconds=5.0))
        self.assertEqual(run.status, "FEASIBLE")
        assert run.best is not None and run.best.rotor_cage is not None and run.best.starting is not None
        self.assertIn(run.best.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))

    def test_adkz_drawings_dxf_pdf_report_and_cli(self):
        spec, choices = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res = verify_motor(spec, choices)
        md = render_markdown(res)
        self.assertIn("АДКЗ", md)
        self.assertIn("Iп/Iн", md)
        self.assertIn("Mп/Mн", md)

        with tempfile.TemporaryDirectory() as td:
            dxf_files = export_dxf_sheets(res, Path(td) / "dxf")
            self.assertEqual({p.name for p in dxf_files}, {"stator.dxf", "rotor.dxf", "assembly.dxf"})
            for p in dxf_files:
                doc = ezdxf.readfile(p)
                aud = doc.audit()
                self.assertEqual(len(aud.errors), 0)
                self.assertEqual(len(aud.fixes), 0)

            pdf_files = export_pdf_sheets(res, Path(td) / "pdf")
            self.assertEqual(
                {p.name for p in pdf_files},
                {"stator_A3.pdf", "rotor_A3.pdf", "assembly_A3.pdf", "characteristics_A4.pdf"},
            )

            cli_out = Path(td) / "cli"
            rc = cli_main(
                [
                    "design",
                    "--rotor-type",
                    "cage",
                    "--p2",
                    "7.5",
                    "--rpm",
                    "1500",
                    "--voltage",
                    "380",
                    "--connection",
                    "star",
                    "--insulation-class",
                    "B",
                    "--out-dir",
                    str(cli_out),
                ]
            )
            self.assertEqual(rc, 0)
            self.assertTrue((cli_out / "report.md").is_file())

    async def test_adkz_tui_pilot_verify(self):
        app = ElektrosilaApp(project_path=EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        async with app.run_test() as pilot:
            await pilot.pause()
            await pilot.press("f5")
            await pilot.pause()
            assert app.last_result is not None
            self.assertEqual(app.last_result.spec.rotor_type, "cage")
            self.assertIsNotNone(app.last_result.starting)
            self.assertIn(app.last_result.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))


if __name__ == "__main__":
    unittest.main()
