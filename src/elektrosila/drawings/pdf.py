"""ESKD/GOST A3 active-part PDF sheets and A4 operating-characteristics PDF (matplotlib)."""

from __future__ import annotations

import math
from pathlib import Path

from ..domain import MotorCalculationResult, MotorGeometry
from .geometry import CoreDrawing2D, build_core_drawings, choose_gost_scale, slot_profile_local

ASSETS_DIR = Path(__file__).parent / "assets"
FONT_PATH = ASSETS_DIR / "osifont.ttf"
A3_W, A3_H = 420.0, 297.0


def _mm_to_pt(mm: float) -> float:
    return mm * 72.0 / 25.4


def _draw_eskd_frame(ax, title: str, scale_label: str, subtitle: str) -> None:
    """GOST 2.104 Form 1 A3 border (20/5/5/5 mm) and 185x55 mm title block."""
    lw_t, lw_thin = _mm_to_pt(0.6), _mm_to_pt(0.25)
    # Outer trim + inner frame
    ax.plot([20, A3_W - 5, A3_W - 5, 20, 20], [5, 5, A3_H - 5, A3_H - 5, 5], color="black", lw=lw_t)
    # Title block box (185 x 55 mm at bottom right)
    x0, y0 = A3_W - 5 - 185, 5
    ax.plot([x0, x0 + 185, x0 + 185, x0, x0], [y0, y0, y0 + 55, y0 + 55, y0], color="black", lw=lw_t)
    ax.plot([x0, x0 + 185], [y0 + 15, y0 + 15], color="black", lw=lw_thin)
    ax.plot([x0 + 65, x0 + 65], [y0, y0 + 55], color="black", lw=lw_t)
    ax.plot([x0 + 135, x0 + 135], [y0, y0 + 40], color="black", lw=lw_t)
    ax.plot([x0 + 65, x0 + 185], [y0 + 40, y0 + 40], color="black", lw=lw_t)

    font_kw = {"family": "DejaVu Sans"}
    ax.text(x0 + 125, y0 + 47.5, subtitle, ha="center", va="center", fontsize=8, **font_kw)
    ax.text(x0 + 100, y0 + 27.5, title, ha="center", va="center", fontsize=10, weight="bold", **font_kw)
    ax.text(x0 + 160, y0 + 27.5, f"М {scale_label}", ha="center", va="center", fontsize=9, **font_kw)
    ax.text(x0 + 32.5, y0 + 7.5, "elektrosila-k", ha="center", va="center", fontsize=8, **font_kw)
    ax.text(x0 + 160, y0 + 7.5, "Лист 1", ha="center", va="center", fontsize=8, **font_kw)


def _render_core_to_ax(ax, dwg: CoreDrawing2D, center: tuple[float, float], scale: float) -> None:
    from matplotlib.patches import Arc, Circle

    cx, cy = center
    lw_contour = _mm_to_pt(0.55)
    lw_axis = _mm_to_pt(0.20)
    for ln in dwg.lines:
        is_axis = ln.layer == "AXIS"
        ax.plot(
            [cx + scale * ln.x0, cx + scale * ln.x1],
            [cy + scale * ln.y0, cy + scale * ln.y1],
            color="#555555" if is_axis else "black",
            lw=lw_axis if is_axis else lw_contour,
            ls="-." if is_axis else "-",
        )
    for arc in dwg.arcs:
        theta2 = arc.end_deg if arc.end_deg >= arc.start_deg else arc.end_deg + 360.0
        ax.add_patch(
            Arc(
                (cx + scale * arc.cx, cy + scale * arc.cy),
                width=2.0 * scale * arc.radius,
                height=2.0 * scale * arc.radius,
                angle=0.0,
                theta1=arc.start_deg,
                theta2=theta2,
                color="black",
                lw=lw_contour,
            )
        )
    for cir in dwg.circles:
        is_axis = cir.layer == "AXIS"
        ax.add_patch(
            Circle(
                (cx + scale * cir.cx, cy + scale * cir.cy),
                radius=scale * cir.radius,
                fill=False,
                edgecolor="#555555" if is_axis else "black",
                lw=lw_axis if is_axis else lw_contour,
                ls="-." if is_axis else "-",
            )
        )


def _render_slot_detail_1to1(ax, geom: MotorGeometry, origin: tuple[float, float], *, is_stator: bool) -> None:
    """Render slot callout А (1:1) in real mm on the right side of A3 sheet."""
    ox, oy = origin
    lw_contour = _mm_to_pt(0.6)
    lw_thin = _mm_to_pt(0.25)
    if is_stator:
        r_surf, slot, direction, label = geom.d1_mm / 2.0, geom.stator_slot, +1, "А (1:1) — Паз статора"
    else:
        r_surf, slot, direction, label = geom.dn2_mm / 2.0, geom.rotor_slot, -1, "А (1:1) — Паз ротора"

    pts = slot_profile_local(r_surf, slot, direction)
    xs = [ox + x for x, _ in pts]
    ys = [oy + (y - r_surf) for _, y in pts]
    ax.plot(xs, ys, color="black", lw=lw_contour)
    ax.plot([ox, ox], [oy - 5, oy + direction * (slot.depth_mm + 5)], color="#555555", lw=lw_thin, ls="-.")
    top_y = max(ys) + 8.0
    ax.text(ox, top_y, label, ha="center", va="bottom", fontsize=9, weight="bold")
    info = f"hп={slot.depth_mm:.1f}, bп={slot.width_mm:.2f}, bш={slot.opening_mm:.1f}, hк={slot.wedge_height_mm:.1f} мм"
    ax.text(ox, min(ys) - 8.0, info, ha="center", va="top", fontsize=7.5)


def _export_a3_sheet(
    path: Path,
    drawings: tuple[CoreDrawing2D, ...],
    geom: MotorGeometry,
    title: str,
    subtitle: str,
    detail_stator: bool | None,
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    scale, scale_label = choose_gost_scale(geom.dn1_mm)
    fig = plt.figure(figsize=(A3_W / 25.4, A3_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A3_W)
    ax.set_ylim(0, A3_H)
    ax.set_aspect("equal")
    ax.axis("off")

    _draw_eskd_frame(ax, title=title, scale_label=scale_label, subtitle=subtitle)
    center = (145.0, 160.0)
    for dwg in drawings:
        _render_core_to_ax(ax, dwg, center=center, scale=scale)

    if detail_stator is True:
        _render_slot_detail_1to1(ax, geom, origin=(340.0, 130.0), is_stator=True)
    elif detail_stator is False:
        _render_slot_detail_1to1(ax, geom, origin=(340.0, 200.0), is_stator=False)

    # Key dimension annotations in bottom-left of drawing field
    dims_txt = (
        f"Dн1 = {geom.dn1_mm:.1f} мм   D1 = {geom.d1_mm:.1f} мм   δ = {geom.delta_mm:.2f} мм\n"
        f"Dн2 = {geom.dn2_mm:.1f} мм   D2 = {geom.d2_mm:.1f} мм   l1 / l2 = {geom.l1_mm:.0f} / {geom.l2_mm:.0f} мм\n"
        f"z1 = {geom.z1}   z2 = {geom.z2}   Вент. каналы ротора: {geom.axial_ducts_count}×Ø{geom.axial_duct_diameter_mm:.0f} мм"
    )
    ax.text(28.0, 16.0, dims_txt, ha="left", va="bottom", fontsize=8)

    fig.savefig(path, format="pdf")
    plt.close(fig)


def _export_characteristics_a4(result: MotorCalculationResult, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    assert result.operating is not None
    pts = result.operating.working_points
    p2s = [pt.p2_kw for pt in pts]
    etas = [pt.eta_pct for pt in pts]
    coss = [pt.cos_phi for pt in pts]
    i1s = [pt.i1_a for pt in pts]
    slips = [pt.slip * 100.0 for pt in pts]
    p1s = [pt.p1_w / 1000.0 for pt in pts]

    fig, axes = plt.subplots(2, 2, figsize=(210 / 25.4, 297 / 25.4))
    fig.suptitle(
        f"Рабочие характеристики АДФР ({result.spec.p2_kw:g} кВт, {result.spec.voltage_v:g} В {result.spec.connection})",
        fontsize=12,
        weight="bold",
    )

    ax1 = axes[0, 0]
    ax1.plot(p2s, etas, "k-o", label="η, %")
    ax1.set_xlabel("P2, кВт")
    ax1.set_ylabel("КПД η, %")
    ax1.grid(True, linestyle=":")
    ax1_t = ax1.twinx()
    ax1_t.plot(p2s, coss, "k--s", label="cos φ")
    ax1_t.set_ylabel("cos φ")
    ax1.set_title("КПД η и коэффициент мощности cos φ")

    axes[0, 1].plot(p2s, i1s, "k-o")
    axes[0, 1].set_xlabel("P2, кВт")
    axes[0, 1].set_ylabel("Ток статора I1, А")
    axes[0, 1].set_title("Ток статора I1(P2)")
    axes[0, 1].grid(True, linestyle=":")

    axes[1, 0].plot(p2s, slips, "k-o")
    axes[1, 0].set_xlabel("P2, кВт")
    axes[1, 0].set_ylabel("Скольжение s, %")
    axes[1, 0].set_title("Скольжение s(P2)")
    axes[1, 0].grid(True, linestyle=":")

    axes[1, 1].plot(p2s, p1s, "k-o")
    axes[1, 1].set_xlabel("P2, кВт")
    axes[1, 1].set_ylabel("Потребляемая мощность P1, кВт")
    axes[1, 1].set_title("Мощность P1(P2)")
    axes[1, 1].grid(True, linestyle=":")

    fig.tight_layout(rect=[0, 0.03, 1, 0.95])
    fig.savefig(path, format="pdf")
    plt.close(fig)


def export_pdf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]:
    """Export ESKD A3 sheets (stator, rotor, assembly) and A4 operating characteristics PDF."""
    if result.geometry is None:
        raise ValueError("Cannot export PDF: calculation result has no geometry")
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    geom = result.geometry
    stator_dwg, rotor_dwg = build_core_drawings(geom)
    subtitle = f"АДФР {result.spec.p2_kw:g} кВт · {result.spec.voltage_v:g} В · 50 Гц"

    p_st = out / "stator_A3.pdf"
    p_rt = out / "rotor_A3.pdf"
    p_as = out / "assembly_A3.pdf"
    _export_a3_sheet(p_st, (stator_dwg,), geom, "Сердечник статора", subtitle, detail_stator=True)
    _export_a3_sheet(p_rt, (rotor_dwg,), geom, "Сердечник ротора", subtitle, detail_stator=False)
    _export_a3_sheet(p_as, (stator_dwg, rotor_dwg), geom, "Статор и ротор (совместный вид)", subtitle, detail_stator=None)

    written = [p_st, p_rt, p_as]
    if result.operating and result.operating.working_points:
        p_ch = out / "characteristics_A4.pdf"
        _export_characteristics_a4(result, p_ch)
        written.append(p_ch)
    return written
