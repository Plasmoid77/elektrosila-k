import json
import tempfile
import unittest
from pathlib import Path

from elektrosila.design import load_project, verify_motor
from elektrosila.domain import DesignChoices, MotorSpec, OverallStatus
from elektrosila.reports import render_markdown, write_json

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class BenchmarksAndReportsTests(unittest.TestCase):
    def test_benchmark_variant8_90kw(self):
        spec, choices = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res = verify_motor(spec, choices)
        self.assertIn(res.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        assert res.operating and res.torque and res.thermal and res.mechanical and res.geometry
        self.assertAlmostEqual(res.operating.nominal.eta_pct, 89.6, delta=0.5)
        self.assertAlmostEqual(res.operating.nominal.cos_phi, 0.862, delta=0.015)
        self.assertAlmostEqual(res.torque.m_max_ratio, 1.74, delta=0.08)
        self.assertAlmostEqual(res.thermal.stator_temp_c, 120.1, delta=5.0)
        self.assertAlmostEqual(res.thermal.rotor_temp_c, 141.9, delta=6.0)
        self.assertAlmostEqual(res.mechanical.total_mass_kg, 627.0, delta=20.0)

    def test_benchmark_book_160kw(self):
        spec, choices = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        res = verify_motor(spec, choices)
        self.assertIn(res.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
        assert res.stator and res.magnetic and res.circuit and res.operating and res.torque and res.thermal
        self.assertEqual(res.stator.turns_per_phase, 68)
        # Note: printed Goldberg (9-56) omits hk1+hsh1 (38 vs 41.95 mm); we keep physically consistent (9-52) depth
        self.assertAlmostEqual(res.stator.hp1_mm, 41.95, delta=0.2)
        self.assertAlmostEqual(res.magnetic.i_m_a, 40.7, delta=1.5)
        self.assertAlmostEqual(res.circuit.r1_20_ohm, 0.0384, delta=0.004)
        self.assertGreater(res.operating.nominal.eta_pct, 90.0)
        self.assertGreater(res.operating.nominal.cos_phi, 0.85)
        self.assertGreater(res.torque.m_max_ratio, 1.8)
        self.assertAlmostEqual(res.thermal.stator_temp_c, 126.9, delta=5.0)
        self.assertAlmostEqual(res.thermal.rotor_temp_c, 119.8, delta=6.0)

    def test_benchmark_faza_250kw_and_loaded_speed_fail_propagation(self):
        spec, choices = load_project(EXAMPLES / "faza_250kw_1000rpm.json")
        res = verify_motor(spec, choices)
        # 250 kW / 1000 rpm has v2 ~ 24.9 m/s > digitized 9-27_c_p6 limit (23.96 m/s) -> honest UNSUPPORTED on thermal
        self.assertEqual(res.status, OverallStatus.UNSUPPORTED)
        assert res.operating
        self.assertAlmostEqual(res.operating.nominal.eta_pct, 92.8, delta=1.2)
        self.assertAlmostEqual(res.operating.nominal.cos_phi, 0.85, delta=0.04)

        # With explicit thermal_alpha2_override + nominal_loaded speed mismatch -> MUST propagate OverallStatus.FAIL
        bad_spec = MotorSpec(
            p2_kw=250.0,
            speed_rpm=900.0,
            speed_kind="nominal_loaded",
            poles=6,
            voltage_v=400.0,
            connection="delta",
        )
        ch_with_alpha = DesignChoices(shaft_height_mm=355, winding_insertion="manual", thermal_alpha2_override=12e-5)
        bad_res = verify_motor(bad_spec, ch_with_alpha)
        self.assertEqual(bad_res.status, OverallStatus.FAIL)

    def test_markdown_and_json_report_complete(self):
        spec, choices = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res = verify_motor(spec, choices)
        md = render_markdown(res)
        self.assertIn("90", md)
        self.assertIn("КПД", md)
        self.assertIn("Температура обмотки статора", md)
        self.assertIn("Поверки", md)
        with tempfile.TemporaryDirectory() as td:
            out_json = Path(td) / "res.json"
            write_json(res, out_json)
            loaded = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertEqual(loaded["spec"]["p2_kw"], 90.0)
            self.assertEqual(loaded["status"], res.status.value)


if __name__ == "__main__":
    unittest.main()
