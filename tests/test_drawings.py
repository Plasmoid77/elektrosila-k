import tempfile
import unittest
from pathlib import Path

import ezdxf

from elektrosila.design import load_project, verify_motor
from elektrosila.domain import DesignChoices
from elektrosila.drawings.dxf import export_dxf_sheets
from elektrosila.drawings.geometry import choose_gost_scale
from elektrosila.drawings.pdf import export_pdf_sheets

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


class DrawingsTests(unittest.TestCase):
    def test_auto_gost_scale_fits_a3_for_various_frames(self):
        # A3 printable area left of 185x55 title block; standard GOST scales 1:1, 1:2, 1:2.5, 1:4, 1:5
        self.assertEqual(choose_gost_scale(520.0), (1.0 / 2.5, "1:2,5"))
        self.assertEqual(choose_gost_scale(590.0), (1.0 / 4.0, "1:4"))
        self.assertEqual(choose_gost_scale(850.0), (1.0 / 4.0, "1:4"))
        self.assertEqual(choose_gost_scale(359.0), (1.0 / 2.0, "1:2"))

    def test_dxf_exports_true_arcs_and_circles_for_90kw_and_160kw_no_ducts(self):
        spec90, ch90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res90 = verify_motor(spec90, ch90)
        spec160, ch160 = load_project(EXAMPLES / "book_160kw_1000rpm.json")
        ch160_noducts = DesignChoices(**{**ch160.to_dict(), "axial_ducts_count": 0, "axial_duct_diameter_mm": 0.0, "k_mk_pair": (1.0, 13.0)})
        res160 = verify_motor(spec160, ch160_noducts)

        with tempfile.TemporaryDirectory() as td:
            files90 = export_dxf_sheets(res90, Path(td) / "90kw")
            self.assertEqual({p.name for p in files90}, {"stator.dxf", "rotor.dxf", "assembly.dxf"})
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

    def test_pdf_sheets_created_and_nonempty(self):
        spec90, ch90 = load_project(EXAMPLES / "variant8_90kw_1000rpm.json")
        res90 = verify_motor(spec90, ch90)
        with tempfile.TemporaryDirectory() as td:
            pdfs = export_pdf_sheets(res90, Path(td))
            self.assertEqual(
                {p.name for p in pdfs},
                {"stator_A3.pdf", "rotor_A3.pdf", "assembly_A3.pdf", "characteristics_A4.pdf"},
            )
            for p in pdfs:
                data = p.read_bytes()
                self.assertTrue(data.startswith(b"%PDF-"), f"{p.name} missing PDF header")
                self.assertGreater(len(data), 5000, f"{p.name} unexpectedly tiny")


if __name__ == "__main__":
    unittest.main()
