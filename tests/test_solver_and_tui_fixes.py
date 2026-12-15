import unittest

from elektrosila.design import design_motor
from elektrosila.domain import MotorSpec, OverallStatus
from elektrosila.solver import DesignLimits
from elektrosila.tui.app import ElektrosilaApp


class SolverAndTuiRegressionTests(unittest.IsolatedAsyncioTestCase):
    def test_h200_37kw_1500rpm_does_not_waste_budget_returns_unsupported_with_reason(self):
        spec = MotorSpec(p2_kw=37.0, speed_rpm=1500.0, voltage_v=380.0, connection="delta")
        run = design_motor(spec)
        self.assertEqual(run.status, "UNSUPPORTED")
        self.assertIsNone(run.best)
        self.assertLessEqual(run.candidates_evaluated, 10)
        # Trace must capture the real blocking checks (ROTOR_RECT_HEIGHT for h=200 and THERMAL_CURVE_DOMAIN for h=225)
        failed_all = {code for item in run.trace for code in item.get("failed", [])}
        self.assertIn("ROTOR_RECT_HEIGHT", failed_all)
        self.assertIn("THERMAL_CURVE_DOMAIN", failed_all)

    def test_h225_and_h280_adfr_catalog_ratings_now_solve_within_default_budget(self):
        cases = [
            (55.0, 1500.0),
            (75.0, 1500.0),
            (37.0, 1000.0),
            (45.0, 1000.0),
            (30.0, 750.0),
            (37.0, 750.0),
            (55.0, 600.0),
        ]
        for p2, rpm in cases:
            with self.subTest(p2=p2, rpm=rpm):
                spec = MotorSpec(p2_kw=p2, speed_rpm=rpm, voltage_v=380.0, connection="delta")
                run = design_motor(spec, limits=DesignLimits())
                self.assertEqual(run.status, "FEASIBLE", f"Expected FEASIBLE for {p2} kW / {rpm} rpm, trace={run.trace[:3]}")
                self.assertIsNotNone(run.best)
                assert run.best is not None
                self.assertIn(run.best.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))

    async def test_tui_shows_failure_reason_and_supports_cage_switching(self):
        from textual.widgets import Input, Static

        app = ElektrosilaApp()
        async with app.run_test() as pilot:
            await pilot.pause()
            # 1) 37 kW 1500 rpm ADFR should show clear UNSUPPORTED reason, not BUDGET_EXCEEDED
            app.query_one("#in_p2", Input).value = "37.0"
            app.query_one("#in_rpm", Input).value = "1500.0"
            await pilot.press("f6")
            await pilot.pause()
            status_text = str(app.query_one("#status_line", Static).render())
            self.assertIn("UNSUPPORTED", status_text)
            self.assertNotIn("BUDGET_EXCEEDED", status_text)
            self.assertIn("ROTOR_RECT_HEIGHT", status_text)

            # 2) Switching rotor_type to cage in TUI should design 7.5 kW 1500 rpm ADKZ
            app.query_one("#in_rotor_type", Input).value = "cage"
            app.query_one("#in_p2", Input).value = "7.5"
            app.query_one("#in_rpm", Input).value = "1500.0"
            await pilot.press("f6")
            await pilot.pause()
            self.assertIsNotNone(app.last_result)
            assert app.last_result is not None
            self.assertEqual(app.last_result.spec.rotor_type, "cage")
            self.assertIn(app.last_result.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))


if __name__ == "__main__":
    unittest.main()
