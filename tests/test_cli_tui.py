import tempfile
import unittest
from pathlib import Path

from elektrosila.cli import main as cli_main
from elektrosila.tui.app import ElektrosilaApp

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class CliAndTuiTests(unittest.IsolatedAsyncioTestCase):
    def test_cli_verify_variant8_generates_all_artifacts(self):
        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td) / "out"
            rc = cli_main([
                "verify",
                str(EXAMPLES / "variant8_90kw_1000rpm.json"),
                "--out-dir",
                str(out_dir),
                "--pdf",
                "--dxf",
            ])
            self.assertEqual(rc, 0)
            self.assertTrue((out_dir / "report.md").is_file())
            self.assertTrue((out_dir / "result.json").is_file())
            self.assertTrue((out_dir / "stator_A3.pdf").is_file())
            self.assertTrue((out_dir / "stator.dxf").is_file())

    def test_cli_design_90kw(self):
        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td) / "design_out"
            rc = cli_main([
                "design",
                "--p2",
                "90",
                "--rpm",
                "1000",
                "--voltage",
                "380",
                "--connection",
                "delta",
                "--out-dir",
                str(out_dir),
            ])
            self.assertEqual(rc, 0)
            self.assertTrue((out_dir / "report.md").is_file())
            self.assertTrue((out_dir / "result.json").is_file())

    async def test_tui_pilot_loads_and_runs_verification(self):
        app = ElektrosilaApp(project_path=EXAMPLES / "variant8_90kw_1000rpm.json")
        async with app.run_test() as pilot:
            await pilot.pause()
            # Trigger verify action via button/key binding
            await pilot.press("f5")
            await pilot.pause()
            self.assertIsNotNone(app.last_result)
            assert app.last_result is not None
            self.assertIsNotNone(app.last_result.operating)
            assert app.last_result.operating is not None
            self.assertAlmostEqual(app.last_result.operating.nominal.eta_pct, 89.6, delta=0.5)


if __name__ == "__main__":
    unittest.main()
