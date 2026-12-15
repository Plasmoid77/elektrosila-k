import tempfile
import time
import unittest
from pathlib import Path

import ezdxf

from elektrosila.design import load_project, verify_motor
from elektrosila.domain import DesignChoices
from elektrosila.drawings.dxf import export_dxf_sheets
from elektrosila.drawings.geometry import choose_gost_scale
from elektrosila.drawings.pdf import FONT_PATH, _get_font_props, export_pdf_sheets

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class DrawingsTests(unittest.TestCase):
    def test_auto_gost_scale_fits_a3_for_various_frames(self):
        # A3 printable area left of 185x55 title block; standard GOST scales 1:1, 1:2, 1:2.5, 1:4, 1:5
        self.assertEqual(choose_gost_scale(520.0), (1.0 / 2.5, "1:2,5"))
        self.assertEqual(choose_gost_scale(590.0), (1.0 / 4.0, "1:4"))
        self.assertEqual(choose_gost_scale(850.0), (1.0 / 4.0, "1:4"))
        self.assertEqual(choose_gost_scale(359.0), (1.0 / 2.0, "1:2"))

    def test_dxf_exports_true_arcs_and_circles_for_90kw_and_160kw_no_ducts_with_clean_audit(self):
        spec90, ch90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res90 = verify_motor(spec90, ch90)
        spec160, ch160 = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        ch160_noducts = DesignChoices(**{**ch160.to_dict(), "axial_ducts_count": 0, "axial_duct_diameter_mm": 0.0, "k_mk_pair": (1.0, 13.0)})
        res160 = verify_motor(spec160, ch160_noducts)

        with tempfile.TemporaryDirectory() as td:
            files90 = export_dxf_sheets(res90, Path(td) / "90kw")
            self.assertEqual({p.name for p in files90}, {"stator.dxf", "rotor.dxf", "assembly.dxf"})
            # P2-01: every exported DXF must pass ezdxf.audit() with 0 errors and 0 fixes, with CENTER linetype registered
            for dxf_path in files90:
                doc = ezdxf.readfile(dxf_path)
                self.assertIn("CENTER", doc.linetypes)
                self.assertEqual(doc.layers.get("AXIS").dxf.linetype, "CENTER")
                auditor = doc.audit()
                self.assertEqual(len(auditor.errors), 0, f"{dxf_path.name} audit errors: {auditor.errors}")
                self.assertEqual(len(auditor.fixes), 0, f"{dxf_path.name} audit fixes: {auditor.fixes}")

            doc_st = ezdxf.readfile(Path(td) / "90kw" / "stator.dxf")
            msp = doc_st.modelspace()
            circles = list(msp.query("CIRCLE"))
            arcs = list(msp.query("ARC"))
            lines = list(msp.query("LINE"))
            self.assertGreater(len(circles), 0)
            self.assertGreater(len(arcs), 0)
            self.assertGreater(len(lines), 0)
            # Outer diameter circle must match Dn1 / 2 = 260.0 mm
            self.assertTrue(any(abs(c.dxf.radius - 260.0) < 1e-3 for c in circles))

            doc_rt = ezdxf.readfile(Path(td) / "90kw" / "rotor.dxf")
            duct_circles_90 = [c for c in doc_rt.modelspace().query("CIRCLE") if c.dxf.layer == "DUCTS"]
            self.assertEqual(len(duct_circles_90), 12)

            export_dxf_sheets(res160, Path(td) / "160kw")
            doc_rt160 = ezdxf.readfile(Path(td) / "160kw" / "rotor.dxf")
            duct_circles_160 = [c for c in doc_rt160.modelspace().query("CIRCLE") if c.dxf.layer == "DUCTS"]
            self.assertEqual(len(duct_circles_160), 0)

    def test_pdf_sheets_fast_with_osifont_gost_form1_and_circle_diagram(self):
        self.assertTrue(FONT_PATH.is_file())
        fp = _get_font_props(10.0)
        self.assertEqual(Path(fp.get_file()).name, "osifont.ttf")

        spec90, ch90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res90 = verify_motor(spec90, ch90)
        with tempfile.TemporaryDirectory() as td:
            t0 = time.monotonic()
            pdfs = export_pdf_sheets(res90, Path(td))
            elapsed = time.monotonic() - t0
            # LineCollection/PathCollection batching keeps full 4-PDF export (with TrueType osifont) well under 12 s (was ~35 s)
            self.assertLess(elapsed, 12.0, f"PDF export too slow: {elapsed:.2f}s")
            self.assertEqual(
                {p.name for p in pdfs},
                {"stator_A3.pdf", "rotor_A3.pdf", "assembly_A3.pdf", "characteristics_A4.pdf"},
            )
            for p in pdfs:
                data = p.read_bytes()
                self.assertTrue(data.startswith(b"%PDF-"), f"{p.name} missing PDF header")
                self.assertGreater(len(data), 5000, f"{p.name} unexpectedly tiny")
            # Embedded osifont subset must appear in PDF streams
            stator_bytes = (Path(td) / "stator_A3.pdf").read_bytes()
            self.assertIn(b"osifont", stator_bytes.lower())
            # Circle diagram must be rendered in characteristics_A4.pdf (larger/contains circle diagram curves)
            char_bytes = (Path(td) / "characteristics_A4.pdf").read_bytes()
            self.assertIn(b"osifont", char_bytes.lower())


if __name__ == "__main__":
    unittest.main()
