"""True-entity 2D CAD DXF exporter (ezdxf: LINE, ARC, CIRCLE, layers, real mm)."""

from __future__ import annotations

from pathlib import Path

from ..domain import MotorCalculationResult
from .geometry import CoreDrawing2D, build_core_drawings
from .shaft_and_assembly import build_longitudinal_assembly_drawing, build_shaft_drawing


def _setup_doc():
    import ezdxf

    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM
    if "CENTER" not in doc.linetypes:
        doc.linetypes.add("CENTER", pattern=[2.0, 1.25, -0.25, 0.25, -0.25], description="Center ____ _ ____ _ ____")
    doc.layers.add("CONTOUR", color=7, lineweight=50)
    doc.layers.add("AXIS", color=1, linetype="CENTER", lineweight=18)
    doc.layers.add("DUCTS", color=3, lineweight=35)
    doc.layers.add("DIMENSIONS", color=5, lineweight=25)
    return doc


def _add_core(msp, dwg: CoreDrawing2D) -> None:
    for ln in dwg.lines:
        msp.add_line((ln.x0, ln.y0), (ln.x1, ln.y1), dxfattribs={"layer": ln.layer})
    for arc in dwg.arcs:
        msp.add_arc(
            center=(arc.cx, arc.cy),
            radius=arc.radius,
            start_angle=arc.start_deg,
            end_angle=arc.end_deg,
            dxfattribs={"layer": arc.layer},
        )
    for cir in dwg.circles:
        msp.add_circle((cir.cx, cir.cy), cir.radius, dxfattribs={"layer": cir.layer})


def export_dxf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]:
    """Export stator.dxf, rotor.dxf, and assembly.dxf with real CAD entities (mm)."""
    if result.geometry is None:
        raise ValueError("Cannot export DXF: calculation result has no geometry")
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stator_dwg, rotor_dwg = build_core_drawings(result.geometry)

    written: list[Path] = []
    for filename, parts in (
        ("stator.dxf", (stator_dwg,)),
        ("rotor.dxf", (rotor_dwg,)),
        ("assembly.dxf", (stator_dwg, rotor_dwg)),
    ):
        doc = _setup_doc()
        msp = doc.modelspace()
        for dwg in parts:
            _add_core(msp, dwg)
        path = out / filename
        doc.saveas(path)
        written.append(path)
    return written


def export_construction_dxf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]:
    """Export shaft.dxf and assembly_longitudinal.dxf with real CAD entities (mm)."""
    if result.construction is None:
        return []
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    shaft_dwg = build_shaft_drawing(result)
    long_dwg = build_longitudinal_assembly_drawing(result)

    written: list[Path] = []
    for filename, dwg in (
        ("shaft.dxf", shaft_dwg),
        ("assembly_longitudinal.dxf", long_dwg),
    ):
        doc = _setup_doc()
        _add_core(doc.modelspace(), dwg)
        path = out / filename
        doc.saveas(path)
        written.append(path)
    return written
