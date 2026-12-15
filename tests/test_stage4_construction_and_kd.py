"""Tests for Stage 4 production KD: shaft, bearings, fits, balancing, housing, BOM, CAD/PDF, normcontrol & P2 polish."""

import csv
import math
import tempfile
import unittest
from pathlib import Path

import ezdxf

from elektrosila.cli import main as cli_main
from elektrosila.design import design_motor, load_project, verify_motor
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec, OverallStatus
from elektrosila.drawings.dxf import export_construction_dxf_sheets, export_dxf_sheets
from elektrosila.drawings.pdf import export_construction_pdf_sheets
from elektrosila.reports import render_bom_markdown, run_normcontrol, write_bom_csv, write_bom_markdown
from elektrosila.solver import DesignLimits

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class Stage4ConstructionAndKdTests(unittest.TestCase):
    def test_oval_slot_dxf_uses_true_cad_arcs_with_zero_contour_gap(self):
        spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        res = verify_motor(spec, ch)
        assert res.rotor_cage is not None and res.mechanical is not None
        self.assertGreater(res.mechanical.stator_steel_kg, 0.0)
        self.assertGreater(res.mechanical.rotor_steel_kg, 0.0)
        self.assertNotAlmostEqual(res.mechanical.stator_steel_kg, res.mechanical.rotor_steel_kg, delta=0.5)

        with tempfile.TemporaryDirectory() as td:
            export_dxf_sheets(res, Path(td))
            doc = ezdxf.readfile(Path(td) / "rotor.dxf")
            aud = doc.audit()
            self.assertEqual(len(aud.errors), 0)
            self.assertEqual(len(aud.fixes), 0)
            radii = sorted({round(a.dxf.radius, 2) for a in doc.modelspace().query("ARC")})
            # Must contain r2, r1, and outer rotor surface radius (3 distinct radii!)
            self.assertEqual(len(radii), 3)
            self.assertAlmostEqual(radii[0], round(res.rotor_cage.inner_radius_mm, 2), places=2)
            self.assertAlmostEqual(radii[1], round(res.rotor_cage.outer_radius_mm, 2), places=2)

            # Verify every CONTOUR endpoint joins another endpoint to < 1e-9 mm
            pts = []
            for e in doc.modelspace().query("LINE ARC"):
                if e.dxf.layer != "CONTOUR":
                    continue
                if e.dxftype() == "LINE":
                    pts.extend([(e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)])
                else:
                    cx, cy, r = e.dxf.center.x, e.dxf.center.y, e.dxf.radius
                    a0, a1 = math.radians(e.dxf.start_angle), math.radians(e.dxf.end_angle)
                    pts.extend([(cx + r * math.cos(a0), cy + r * math.sin(a0)), (cx + r * math.cos(a1), cy + r * math.sin(a1))])
            max_gap = max(
                min(math.hypot(x0 - x1, y0 - y1) for j, (x1, y1) in enumerate(pts) if i != j)
                for i, (x0, y0) in enumerate(pts)
            )
            self.assertLess(max_gap, 1e-9)

    def test_small_adkz_0_55kw_finds_feasible_design(self):
        spec = MotorSpec(
            p2_kw=0.55,
            speed_rpm=1500.0,
            voltage_v=380.0,
            connection="star",
            ip="IP44",
            cooling="IC0141",
            insulation_class="B",
            rotor_type="cage",
        )
        run = design_motor(spec, limits=DesignLimits(max_candidates=250, max_seconds=6.0))
        self.assertEqual(run.status, "FEASIBLE")
        assert run.best is not None and run.best.construction is not None
        self.assertLessEqual(run.best.construction.shaft.deflection_mm, run.best.construction.shaft.deflection_limit_mm)

    def test_construction_core_adfr_90kw_and_adkz_7_5kw(self):
        for fname, expected_grade in (("variant8_90kw_1000rpm.json", "G6.3"), ("book_adkz_7_5kw_1500rpm.json", "G2.5")):
            spec, ch = load_project(EXAMPLES / fname)
            res = verify_motor(spec, ch)
            self.assertIn(res.status, (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS))
            assert res.construction is not None and res.dimensions is not None
            sh = res.construction.shaft
            brg = res.construction.bearing_de
            self.assertLess(sh.d_extension_mm, sh.d_bearing_mm)
            self.assertLess(sh.d_bearing_mm, sh.d_core_seat_mm)
            self.assertLessEqual(sh.key_crushing_mpa, 100.0)
            self.assertGreaterEqual(sh.fatigue_safety_factor, 1.5)
            self.assertLessEqual(sh.deflection_mm, sh.deflection_limit_mm)
            self.assertGreaterEqual(sh.critical_speed_ratio, 1.3)
            self.assertGreaterEqual(brg.life_l10h_hours, 20000.0)
            self.assertLessEqual(res.dimensions.sync_rpm, brg.n_lim_rpm)
            self.assertEqual(res.construction.balancing.grade, expected_grade)
            self.assertGreaterEqual(len(res.construction.fits), 7)
            self.assertEqual(len(res.construction.bom), 10)

        # Unreasonably tiny shaft seat must fail cleanly without crashing
        spec, ch = load_project(EXAMPLES / "book_adkz_7_5kw_1500rpm.json")
        r_tiny = verify_motor(spec, DesignChoices(**{**ch.to_dict(), "d2_mm": 10.0, "k_mk_pair": (1.0, 13.0)}))
        self.assertEqual(r_tiny.status, OverallStatus.FAIL)

    def test_shaft_and_longitudinal_cad_pdf_bom_normcontrol_and_cli_full_pack(self):
        spec, ch = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res = verify_motor(spec, ch)
        with tempfile.TemporaryDirectory() as td:
            out = Path(td)
            dxf_active = export_dxf_sheets(res, out)
            dxf_con = export_construction_dxf_sheets(res, out)
            self.assertEqual({p.name for p in dxf_con}, {"shaft.dxf", "assembly_longitudinal.dxf"})

            pdf_con = export_construction_pdf_sheets(res, out)
            self.assertEqual({p.name for p in pdf_con}, {"shaft_A3.pdf", "assembly_longitudinal_A3.pdf"})
            for p in pdf_con:
                raw = p.read_bytes()
                self.assertTrue(raw.startswith(b"%PDF-"))
                self.assertIn(b"osifont", raw.lower())

            bom_md = out / "bom.md"
            bom_csv = out / "bom.csv"
            write_bom_markdown(res, bom_md)
            write_bom_csv(res, bom_csv)
            self.assertIn("ГОСТ 2.106", render_bom_markdown(res))
            self.assertIn("ГОСТ 25347", bom_md.read_text(encoding="utf-8"))
            with bom_csv.open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 10)

            norm = run_normcontrol(res, dxf_paths=[*dxf_active, *dxf_con])
            self.assertTrue(all(c.severity == CheckSeverity.PASS for c in norm), f"Normcontrol failures: {norm}")

            # End-to-end CLI generates full KD package
            cli_dir = out / "cli_full"
            rc = cli_main(["verify", str(EXAMPLES / "book_adkz_7_5kw_1500rpm.json"), "--out-dir", str(cli_dir), "--pdf", "--dxf"])
            self.assertEqual(rc, 0)
            expected_files = {
                "report.md",
                "result.json",
                "bom.md",
                "bom.csv",
                "stator.dxf",
                "rotor.dxf",
                "assembly.dxf",
                "shaft.dxf",
                "assembly_longitudinal.dxf",
                "stator_A3.pdf",
                "rotor_A3.pdf",
                "assembly_A3.pdf",
                "characteristics_A4.pdf",
                "shaft_A3.pdf",
                "assembly_longitudinal_A3.pdf",
            }
            self.assertTrue(expected_files.issubset({p.name for p in cli_dir.iterdir()}))


if __name__ == "__main__":
    unittest.main()
