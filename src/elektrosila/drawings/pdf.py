"""ESKD/GOST A3 active-part PDF sheets and A4 operating-characteristics + circle diagram PDF (matplotlib)."""

from __future__ import annotations

import math
from functools import lru_cache
from pathlib import Path

from ..domain import MotorCalculationResult, MotorGeometry
from .geometry import CoreDrawing2D, build_core_drawings, choose_gost_scale, slot_profile_local
from .shaft_and_assembly import build_longitudinal_assembly_drawing, build_shaft_drawing

ASSETS_DIR = Path(__file__).parent / "assets"
FONT_PATH = ASSETS_DIR / "osifont.ttf"
A3_W, A3_H = 420.0, 297.0


def _mm_to_pt(mm: float) -> float:
    return mm * 72.0 / 25.4


@lru_cache(maxsize=32)
def _get_font_props(size: float = 9.0, *, weight: str = "normal"):
    from matplotlib.font_manager import FontProperties

    if FONT_PATH.is_file():
        return FontProperties(fname=str(FONT_PATH), size=size, weight=weight)
    return FontProperties(family="DejaVu Sans", size=size, weight=weight)


def _draw_eskd_frame(
    ax,
    *,
    title: str,
    designation: str,
    material: str,
    scale_label: str,
    mass_label: str,
    sheet_no: int = 1,
    total_sheets: int = 1,
) -> None:
    """GOST 2.104 Form 1 A3 border (20/5/5/5 mm) and complete 185x55 mm title block."""
    from matplotlib.collections import LineCollection

    lw_t, lw_thin = _mm_to_pt(0.6), _mm_to_pt(0.25)
    x0, y0 = A3_W - 5.0 - 185.0, 5.0

    thick_segs: list[list[tuple[float, float]]] = [
        # Main A3 inner frame (20/5/5/5 mm)
        [(20, 5), (A3_W - 5, 5)],
        [(A3_W - 5, 5), (A3_W - 5, A3_H - 5)],
        [(A3_W - 5, A3_H - 5), (20, A3_H - 5)],
        [(20, A3_H - 5), (20, 5)],
        # Form 1 outer boundary (185 x 55 mm)
        [(x0, y0), (x0 + 185, y0)],
        [(x0 + 185, y0), (x0 + 185, y0 + 55)],
        [(x0 + 185, y0 + 55), (x0, y0 + 55)],
        [(x0, y0 + 55), (x0, y0)],
        # Form 1 main thick dividers
        [(x0, y0 + 30), (x0 + 65, y0 + 30)],
        [(x0 + 65, y0), (x0 + 65, y0 + 55)],
        [(x0 + 65, y0 + 40), (x0 + 185, y0 + 40)],
        [(x0 + 65, y0 + 15), (x0 + 185, y0 + 15)],
        [(x0 + 135, y0), (x0 + 135, y0 + 40)],
        [(x0 + 135, y0 + 35), (x0 + 185, y0 + 35)],
        [(x0 + 135, y0 + 20), (x0 + 185, y0 + 20)],
        # Vertical dividers in left 65 mm block: 7 + 10 + 23 + 15 + 10 = 65 mm
        [(x0 + 7, y0 + 30), (x0 + 7, y0 + 55)],
        [(x0 + 17, y0), (x0 + 17, y0 + 55)],
        [(x0 + 40, y0), (x0 + 40, y0 + 55)],
        [(x0 + 55, y0), (x0 + 55, y0 + 55)],
        # Vertical dividers in right 50 mm block: Lit(15) | Mass(17) | Scale(18)
        [(x0 + 150, y0 + 20), (x0 + 150, y0 + 40)],
        [(x0 + 167, y0 + 20), (x0 + 167, y0 + 40)],
        [(x0 + 155, y0 + 15), (x0 + 155, y0 + 20)],
    ]

    thin_segs: list[list[tuple[float, float]]] = []
    # 11 horizontal 5 mm rows in left 65 mm block
    for r in range(1, 11):
        if r == 6:  # y0 + 30 already drawn thick
            continue
        thin_segs.append([(x0, y0 + 5.0 * r), (x0 + 65, y0 + 5.0 * r)])
    # Litera 3 sub-cells (5 mm each)
    thin_segs.append([(x0 + 140, y0 + 20), (x0 + 140, y0 + 35)])
    thin_segs.append([(x0 + 145, y0 + 20), (x0 + 145, y0 + 35)])

    ax.add_collection(LineCollection(thick_segs, colors="black", linewidths=lw_t))
    ax.add_collection(LineCollection(thin_segs, colors="black", linewidths=lw_thin))

    fp_xs = _get_font_props(6.0)
    fp_sm = _get_font_props(7.5)
    fp_md = _get_font_props(9.0)
    fp_lg = _get_font_props(11.0, weight="bold")

    # Left block headers (y0 + 30..35)
    for cx, txt in (
        (x0 + 3.5, "Изм."),
        (x0 + 12.0, "Лист"),
        (x0 + 28.5, "№ докум."),
        (x0 + 47.5, "Подп."),
        (x0 + 60.0, "Дата"),
    ):
        ax.text(cx, y0 + 32.5, txt, ha="center", va="center", fontproperties=fp_xs)

    # Left block roles (y0..y0+30, 6 rows of 5 mm)
    for idx, role in enumerate(("Утв.", "Н.контр.", "", "Т.контр.", "Пров.", "Разраб.")):
        if role:
            ax.text(x0 + 1.5, y0 + 2.5 + 5.0 * idx, role, ha="left", va="center", fontproperties=fp_xs)
    ax.text(x0 + 18.5, y0 + 27.5, "elektrosila-k", ha="left", va="center", fontproperties=fp_xs)

    # Top designation (120 x 15 mm)
    ax.text(x0 + 125.0, y0 + 47.5, designation, ha="center", va="center", fontproperties=fp_md)
    # Main title (70 x 25 mm)
    ax.text(x0 + 100.0, y0 + 27.5, title, ha="center", va="center", fontproperties=fp_lg)
    # Material (70 x 15 mm)
    ax.text(x0 + 100.0, y0 + 7.5, material, ha="center", va="center", fontproperties=fp_sm)

    # Right block headers & values
    ax.text(x0 + 142.5, y0 + 37.5, "Лит.", ha="center", va="center", fontproperties=fp_xs)
    ax.text(x0 + 158.5, y0 + 37.5, "Масса", ha="center", va="center", fontproperties=fp_xs)
    ax.text(x0 + 176.0, y0 + 37.5, "Масштаб", ha="center", va="center", fontproperties=fp_xs)

    ax.text(x0 + 137.5, y0 + 27.5, "У", ha="center", va="center", fontproperties=fp_sm)
    ax.text(x0 + 158.5, y0 + 27.5, mass_label, ha="center", va="center", fontproperties=fp_sm)
    ax.text(x0 + 176.0, y0 + 27.5, scale_label, ha="center", va="center", fontproperties=fp_md)

    ax.text(x0 + 145.0, y0 + 17.5, f"Лист {sheet_no}", ha="center", va="center", fontproperties=fp_xs)
    ax.text(x0 + 170.0, y0 + 17.5, f"Листов {total_sheets}", ha="center", va="center", fontproperties=fp_xs)
    ax.text(x0 + 160.0, y0 + 7.5, "elektrosila-k", ha="center", va="center", fontproperties=fp_sm)


def _render_core_to_ax(ax, dwg: CoreDrawing2D, center: tuple[float, float], scale: float) -> None:
    from matplotlib.collections import LineCollection, PathCollection
    from matplotlib.path import Path as MplPath
    from matplotlib.transforms import Affine2D

    cx, cy = center
    lw_contour = _mm_to_pt(0.55)
    lw_axis = _mm_to_pt(0.20)

    contour_segs: list[list[tuple[float, float]]] = []
    axis_segs: list[list[tuple[float, float]]] = []
    for ln in dwg.lines:
        seg = [(cx + scale * ln.x0, cy + scale * ln.y0), (cx + scale * ln.x1, cy + scale * ln.y1)]
        if ln.layer == "AXIS":
            axis_segs.append(seg)
        else:
            contour_segs.append(seg)

    if contour_segs:
        ax.add_collection(LineCollection(contour_segs, colors="black", linewidths=lw_contour, linestyles="-"))
    if axis_segs:
        ax.add_collection(LineCollection(axis_segs, colors="#555555", linewidths=lw_axis, linestyles="-."))

    contour_paths: list[MplPath] = []
    axis_paths: list[MplPath] = []
    for arc in dwg.arcs:
        theta2 = arc.end_deg if arc.end_deg >= arc.start_deg else arc.end_deg + 360.0
        unit_arc = MplPath.arc(arc.start_deg, theta2)
        tr = Affine2D().scale(scale * arc.radius).translate(cx + scale * arc.cx, cy + scale * arc.cy)
        contour_paths.append(unit_arc.transformed(tr))

    unit_circle = MplPath.unit_circle()
    for cir in dwg.circles:
        tr = Affine2D().scale(scale * cir.radius).translate(cx + scale * cir.cx, cy + scale * cir.cy)
        p = unit_circle.transformed(tr)
        if cir.layer == "AXIS":
            axis_paths.append(p)
        else:
            contour_paths.append(p)

    if contour_paths:
        ax.add_collection(
            PathCollection(contour_paths, facecolors="none", edgecolors="black", linewidths=lw_contour, linestyles="-")
        )
    if axis_paths:
        ax.add_collection(
            PathCollection(axis_paths, facecolors="none", edgecolors="#555555", linewidths=lw_axis, linestyles="-.")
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
    ax.text(ox, top_y, label, ha="center", va="bottom", fontproperties=_get_font_props(9.0, weight="bold"))
    info = f"hп={slot.depth_mm:.1f}, bп={slot.width_mm:.2f}, bш={slot.opening_mm:.1f}, hк={slot.wedge_height_mm:.1f} мм"
    ax.text(ox, min(ys) - 8.0, info, ha="center", va="top", fontproperties=_get_font_props(7.5))


def _export_a3_sheet(
    path: Path,
    drawings: tuple[CoreDrawing2D, ...],
    geom: MotorGeometry,
    *,
    title: str,
    designation: str,
    material: str,
    mass_label: str,
    detail_stator: bool | None,
    sheet_no: int,
    total_sheets: int,
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    matplotlib.rcParams["pdf.fonttype"] = 42
    import matplotlib.pyplot as plt

    scale, scale_label = choose_gost_scale(geom.dn1_mm)
    fig = plt.figure(figsize=(A3_W / 25.4, A3_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A3_W)
    ax.set_ylim(0, A3_H)
    ax.set_aspect("equal")
    ax.axis("off")

    _draw_eskd_frame(
        ax,
        title=title,
        designation=designation,
        material=material,
        scale_label=scale_label,
        mass_label=mass_label,
        sheet_no=sheet_no,
        total_sheets=total_sheets,
    )
    center = (145.0, 160.0)
    for dwg in drawings:
        _render_core_to_ax(ax, dwg, center=center, scale=scale)

    if detail_stator is True:
        _render_slot_detail_1to1(ax, geom, origin=(340.0, 130.0), is_stator=True)
    elif detail_stator is False:
        _render_slot_detail_1to1(ax, geom, origin=(340.0, 200.0), is_stator=False)

    dims_txt = (
        f"Dн1 = {geom.dn1_mm:.1f} мм   D1 = {geom.d1_mm:.1f} мм   δ = {geom.delta_mm:.2f} мм\n"
        f"Dн2 = {geom.dn2_mm:.1f} мм   D2 = {geom.d2_mm:.1f} мм   l1 / l2 = {geom.l1_mm:.0f} / {geom.l2_mm:.0f} мм\n"
        f"z1 = {geom.z1}   z2 = {geom.z2}   Вент. каналы ротора: {geom.axial_ducts_count}×Ø{geom.axial_duct_diameter_mm:.0f} мм"
    )
    ax.text(28.0, 16.0, dims_txt, ha="left", va="bottom", fontproperties=_get_font_props(8.0))

    fig.savefig(path, format="pdf")
    plt.close(fig)


_PRINT_CI_STEPS: tuple[float, ...] = (
    0.05, 0.1, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0,
    1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0,
    12.5, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0,
)


def _compute_circle_diagram_geometry(
    result: MotorCalculationResult,
    *,
    max_width_mm: float = 156.0,
    max_height_mm: float = 86.0,
) -> dict:
    """Compute exact Goldberg §9-10 tilted-diameter circle diagram in 1:1 physical print mm."""
    assert result.operating is not None and result.circuit is not None and result.dimensions is not None
    op = result.operating
    cir_ref = op.circle
    circ = result.circuit
    u1 = result.dimensions.phase_voltage_v
    m1 = result.spec.phases

    rk = circ.r1_circuit_ohm + circ.r2_circuit_ohm
    xk = circ.x1_circuit_ohm + circ.x2_circuit_ohm
    zk = math.hypot(rk, xk)
    rho = circ.rho1

    # Raw Amperes from exact L-equivalent circuit (Goldberg (9-281)-(9-282), (9-301)-(9-303))
    i_cp = cir_ref.i_cp_mm * cir_ref.c_i_a_per_mm
    i_ca = cir_ref.i_ca_mm * cir_ref.c_i_a_per_mm
    d_base_a = u1 / xk
    dx_a = d_base_a
    dy_a = 2.0 * rho * d_base_a
    mx_a = i_cp + 0.5 * dx_a
    my_a = i_ca + 0.5 * dy_a
    r_a = 0.5 * math.hypot(dx_a, dy_a)

    # Short-circuit point K (s=1) — lies identically on the tilted circle
    i2k = u1 / zk
    k_p = i_cp + i2k * (xk / zk - 2.0 * rho * rk / zk)
    k_a = i_ca + i2k * (rk / zk + 2.0 * rho * xk / zk)

    # Nominal point N — lies identically on the tilted circle
    nom = op.nominal
    n_a = nom.i1_a * nom.cos_phi
    n_p = nom.i1_a * math.sqrt(max(0.0, 1.0 - nom.cos_phi * nom.cos_phi))

    # Choose clean preferred print scale c_i_print so the full circle fits 1:1 in mm inside the physical box
    x_need = mx_a + r_a
    y_need = my_a + r_a
    c_i_print = next(
        (c for c in _PRINT_CI_STEPS if x_need / c <= max_width_mm and y_need / c <= max_height_mm),
        max(x_need / max_width_mm, y_need / max_height_mm),
    )

    def to_mm(px_a: float, py_a: float) -> tuple[float, float]:
        return (px_a / c_i_print, py_a / c_i_print)

    r_mm = r_a / c_i_print
    return {
        "c_i_print": c_i_print,
        "c_p_print": m1 * u1 * c_i_print,
        "diameter_mm": 2.0 * r_mm,
        "radius_mm": r_mm,
        "tilt_rad": math.atan2(dy_a, dx_a),
        "center_mm": to_mm(mx_a, my_a),
        "p0_mm": to_mm(i_cp, i_ca),
        "pinf_mm": to_mm(i_cp + dx_a, i_ca + dy_a),
        "k_mm": to_mm(k_p, k_a),
        "n_mm": to_mm(n_p, n_a),
        "i1_nom_a": nom.i1_a,
    }


def _draw_circle_diagram(ax, result: MotorCalculationResult, *, box_w_mm: float = 166.0, box_h_mm: float = 94.0) -> None:
    """Plot exact Goldberg §9-10 tilted-diameter circle diagram at true 1:1 physical mm scale."""
    cd = _compute_circle_diagram_geometry(result, max_width_mm=box_w_mm - 12.0, max_height_mm=box_h_mm - 12.0)
    fp_sm = _get_font_props(8.0)
    fp_title = _get_font_props(9.0, weight="bold")

    mx, my = cd["center_mm"]
    r_mm = cd["radius_mm"]
    gamma = cd["tilt_rad"]
    p0_x, p0_y = cd["p0_mm"]
    pinf_x, pinf_y = cd["pinf_mm"]
    kx, ky = cd["k_mm"]
    nx, ny = cd["n_mm"]

    # Upper semicircle rotated by tilted diameter angle gamma = atan(2*rho1)
    angles = [gamma + math.radians(a) for a in range(0, 181, 1)]
    cx = [mx + r_mm * math.cos(a) for a in angles]
    cy = [my + r_mm * math.sin(a) for a in angles]
    ax.plot(cx, cy, color="black", lw=1.3, label="Окружность токов")

    # Tilted diameter P0 -> P_inf (Goldberg (9-303) line O'-C)
    ax.plot([p0_x, pinf_x], [p0_y, pinf_y], color="#555555", lw=0.8, ls="-.", label="Наклонный диаметр (O'–C)")
    # Output power line P0 -> K (s=1)
    ax.plot([p0_x, kx], [p0_y, ky], color="#222222", lw=0.9, ls="--", label="Линия полезной мощности (P0–K)")

    # No-load & nominal current vectors from origin O(0, 0)
    ax.plot([0.0, p0_x], [0.0, p0_y], color="#444444", lw=0.9)
    ax.plot([0.0, nx], [0.0, ny], color="#111111", lw=1.3, label=f"I1н = {cd['i1_nom_a']:.1f} А")
    ax.scatter([0.0, p0_x, nx, kx, pinf_x], [0.0, p0_y, ny, ky, pinf_y], color="black", s=16, zorder=5)

    ax.annotate("O", (0.0, 0.0), xytext=(2, 2), textcoords="offset points", fontproperties=fp_sm)
    ax.annotate("P0", (p0_x, p0_y), xytext=(-9, 3), textcoords="offset points", fontproperties=fp_sm)
    ax.annotate("N", (nx, ny), xytext=(4, 4), textcoords="offset points", fontproperties=fp_sm)
    ax.annotate("K", (kx, ky), xytext=(4, 2), textcoords="offset points", fontproperties=fp_sm)
    ax.annotate("P∞", (pinf_x, pinf_y), xytext=(2, 2), textcoords="offset points", fontproperties=fp_sm)

    # Exact 1:1 physical mm coordinates matching axes physical box (box_w_mm x box_h_mm on A4)
    ax.set_xlim(-4.0, box_w_mm - 4.0)
    ax.set_ylim(-4.0, box_h_mm - 4.0)
    ax.set_xlabel("Реактивная составляющая тока, мм (1:1 на листе)", fontproperties=fp_sm)
    ax.set_ylabel("Активная, мм", fontproperties=fp_sm)
    ax.set_title(
        f"Круговая диаграмма (§9-10, 1:1): C_I={cd['c_i_print']:g} А/мм, D={cd['diameter_mm']:.1f} мм, C_P={cd['c_p_print']:.0f} Вт/мм",
        fontproperties=fp_title,
    )
    ax.grid(True, linestyle=":")
    ax.legend(loc="upper right", prop=_get_font_props(7.0))


def _export_characteristics_a4(result: MotorCalculationResult, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    matplotlib.rcParams["pdf.fonttype"] = 42
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec

    assert result.operating is not None
    pts = result.operating.working_points
    p2s = [pt.p2_kw for pt in pts]
    etas = [pt.eta_pct for pt in pts]
    coss = [pt.cos_phi for pt in pts]
    i1s = [pt.i1_a for pt in pts]
    slips = [pt.slip * 100.0 for pt in pts]
    p1s = [pt.p1_w / 1000.0 for pt in pts]

    fp_sm = _get_font_props(8.5)
    fp_title = _get_font_props(9.5, weight="bold")
    fp_sup = _get_font_props(11.5, weight="bold")

    kind_ru = "АДКЗ" if result.spec.rotor_type == "cage" else "АДФР"
    a4_w, a4_h = 210.0, 297.0
    fig = plt.figure(figsize=(a4_w / 25.4, a4_h / 25.4))
    gs = GridSpec(2, 2, figure=fig, left=0.11, right=0.92, top=0.92, bottom=0.45, hspace=0.42, wspace=0.35)
    fig.suptitle(
        f"Рабочие характеристики и круговая диаграмма {kind_ru} ({result.spec.p2_kw:g} кВт, {result.spec.voltage_v:g} В {result.spec.connection})",
        fontproperties=fp_sup,
    )

    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(p2s, etas, "k-o", label="η, %")
    ax1.set_xlabel("P2, кВт", fontproperties=fp_sm)
    ax1.set_ylabel("КПД η, %", fontproperties=fp_sm)
    ax1.grid(True, linestyle=":")
    ax1_t = ax1.twinx()
    ax1_t.plot(p2s, coss, "k--s", label="cos φ")
    ax1_t.set_ylabel("cos φ", fontproperties=fp_sm)
    ax1.set_title("КПД η и коэффициент мощности cos φ", fontproperties=fp_title)

    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(p2s, i1s, "k-o")
    ax2.set_xlabel("P2, кВт", fontproperties=fp_sm)
    ax2.set_ylabel("Ток статора I1, А", fontproperties=fp_sm)
    ax2.set_title("Ток статора I1(P2)", fontproperties=fp_title)
    ax2.grid(True, linestyle=":")

    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(p2s, slips, "k-o")
    ax3.set_xlabel("P2, кВт", fontproperties=fp_sm)
    ax3.set_ylabel("Скольжение s, %", fontproperties=fp_sm)
    ax3.set_title("Скольжение s(P2)", fontproperties=fp_title)
    ax3.grid(True, linestyle=":")

    ax4 = fig.add_subplot(gs[1, 1])
    ax4.plot(p2s, p1s, "k-o")
    ax4.set_xlabel("P2, кВт", fontproperties=fp_sm)
    ax4.set_ylabel("Потребляемая мощность P1, кВт", fontproperties=fp_sm)
    ax4.set_title("Мощность P1(P2)", fontproperties=fp_title)
    ax4.grid(True, linestyle=":")

    # Exact physical mm box on A4 (166 x 94 mm) so circle diameter prints 1:1 in real mm
    box_w_mm, box_h_mm = 166.0, 94.0
    ax_cir = fig.add_axes([24.0 / a4_w, 18.0 / a4_h, box_w_mm / a4_w, box_h_mm / a4_h])
    _draw_circle_diagram(ax_cir, result, box_w_mm=box_w_mm, box_h_mm=box_h_mm)

    fig.savefig(path, format="pdf")
    plt.close(fig)


def export_pdf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]:
    """Export ESKD A3 sheets (stator, rotor, assembly) and A4 operating characteristics + circle diagram PDF."""
    if result.geometry is None:
        raise ValueError("Cannot export PDF: calculation result has no geometry")
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    geom = result.geometry
    stator_dwg, rotor_dwg = build_core_drawings(geom)

    kind_ru = "АДКЗ" if result.spec.rotor_type == "cage" else "АДФР"
    steel_grade = result.dimensions.steel_grade if result.dimensions else "2312"
    material = f"Сталь {steel_grade} ГОСТ 21427.2"
    mass_total = f"{result.mechanical.total_mass_kg:.1f} кг" if result.mechanical else "—"
    mass_stator = (
        f"{result.mechanical.stator_steel_kg:.1f} кг"
        if (result.mechanical and result.mechanical.stator_steel_kg > 0.0)
        else (f"{result.mechanical.active_steel_kg:.1f} кг" if result.mechanical else "—")
    )
    mass_rotor = (
        f"{result.mechanical.rotor_steel_kg:.1f} кг"
        if (result.mechanical and result.mechanical.rotor_steel_kg > 0.0)
        else (f"{result.mechanical.active_steel_kg:.1f} кг" if result.mechanical else "—")
    )
    base_des = f"ЭСК-{kind_ru}-{result.spec.p2_kw:g}-{result.spec.voltage_v:g}"

    p_st = out / "stator_A3.pdf"
    p_rt = out / "rotor_A3.pdf"
    p_as = out / "assembly_A3.pdf"
    _export_a3_sheet(
        p_st,
        (stator_dwg,),
        geom,
        title="Сердечник статора",
        designation=f"{base_des}.001",
        material=material,
        mass_label=mass_stator,
        detail_stator=True,
        sheet_no=1,
        total_sheets=3,
    )
    _export_a3_sheet(
        p_rt,
        (rotor_dwg,),
        geom,
        title="Сердечник ротора",
        designation=f"{base_des}.002",
        material=material,
        mass_label=mass_rotor,
        detail_stator=False,
        sheet_no=2,
        total_sheets=3,
    )
    _export_a3_sheet(
        p_as,
        (stator_dwg, rotor_dwg),
        geom,
        title="Статор и ротор (активная часть)",
        designation=f"{base_des}.000 СБ",
        material=material,
        mass_label=mass_total,
        detail_stator=None,
        sheet_no=3,
        total_sheets=3,
    )

    written = [p_st, p_rt, p_as]
    if result.operating and result.operating.working_points:
        p_ch = out / "characteristics_A4.pdf"
        _export_characteristics_a4(result, p_ch)
        written.append(p_ch)
    return written


def _drawing_bbox(dwg: CoreDrawing2D) -> tuple[float, float, float, float]:
    xs: list[float] = []
    ys: list[float] = []
    for ln in dwg.lines:
        xs.extend((ln.x0, ln.x1))
        ys.extend((ln.y0, ln.y1))
    for arc in dwg.arcs:
        xs.extend((arc.cx - arc.radius, arc.cx + arc.radius))
        ys.extend((arc.cy - arc.radius, arc.cy + arc.radius))
    for cir in dwg.circles:
        xs.extend((cir.cx - cir.radius, cir.cx + cir.radius))
        ys.extend((cir.cy - cir.radius, cir.cy + cir.radius))
    if not xs:
        return (0.0, 0.0, 1.0, 1.0)
    return (min(xs), min(ys), max(xs), max(ys))


def _export_generic_a3_sheet(
    path: Path,
    dwg: CoreDrawing2D,
    *,
    title: str,
    designation: str,
    material: str,
    mass_label: str,
    notes_text: str,
    sheet_no: int,
    total_sheets: int,
    warning_banner: str = "",
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    matplotlib.rcParams["pdf.fonttype"] = 42
    import matplotlib.pyplot as plt

    xmin, ymin, xmax, ymax = _drawing_bbox(dwg)
    w_mm = max(xmax - xmin, 1.0)
    h_mm = max(ymax - ymin, 1.0)
    # Fit inside A3 drawing field above title block (usable ~370 x 195 mm)
    scale_w, lbl_w = choose_gost_scale(w_mm, max_drawn_diameter_mm=360.0)
    scale_h, lbl_h = choose_gost_scale(h_mm, max_drawn_diameter_mm=185.0)
    scale, scale_label = (scale_w, lbl_w) if scale_w <= scale_h else (scale_h, lbl_h)

    fig = plt.figure(figsize=(A3_W / 25.4, A3_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A3_W)
    ax.set_ylim(0, A3_H)
    ax.set_aspect("equal")
    ax.axis("off")

    _draw_eskd_frame(
        ax,
        title=title,
        designation=designation,
        material=material,
        scale_label=scale_label,
        mass_label=mass_label,
        sheet_no=sheet_no,
        total_sheets=total_sheets,
    )
    mid_x, mid_y = 0.5 * (xmin + xmax), 0.5 * (ymin + ymax)
    center = (212.0 - scale * mid_x, 178.0 - scale * mid_y)
    _render_core_to_ax(ax, dwg, center=center, scale=scale)
    if warning_banner:
        ax.text(
            212.0,
            A3_H - 12.0,
            warning_banner,
            ha="center",
            va="top",
            color="#B00020",
            fontproperties=_get_font_props(10.5),
            bbox={"boxstyle": "round,pad=0.35", "facecolor": "#FFF0F0", "edgecolor": "#B00020", "linewidth": 1.0},
        )
    ax.text(28.0, 16.0, notes_text, ha="left", va="bottom", fontproperties=_get_font_props(8.0))
    fig.savefig(path, format="pdf")
    plt.close(fig)


def _lookup_fit(con, substr: str, default: str) -> str:
    for entry in con.fits:
        if substr.lower() in entry.joint.lower():
            return entry.fit
    return default


def export_construction_pdf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]:
    """Export ESKD A3 manufacturing sheet for shaft (shaft_A3.pdf) and longitudinal assembly (assembly_longitudinal_A3.pdf)."""
    if result.construction is None or result.dimensions is None:
        return []
    from ..domain import OverallStatus

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    con = result.construction
    sh = con.shaft
    brg = con.bearing_de
    kind_ru = "АДКЗ" if result.spec.rotor_type == "cage" else "АДФР"
    base_des = f"ЭСК-{kind_ru}-{result.spec.p2_kw:g}-{result.spec.voltage_v:g}"
    failed_banner = (
        ""
        if result.status in (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS)
        else f"ВНИМАНИЕ: РАСЧЁТ НЕ ПРОШЁЛ ПОВЕРКУ ({result.status.value}) — НЕ ДЛЯ ПРОИЗВОДСТВА"
    )

    shaft_dwg = build_shaft_drawing(result)
    long_dwg = build_longitudinal_assembly_drawing(result)

    fit_ext = _lookup_fit(con, "выходной конец вала", "k6")
    fit_brg = _lookup_fit(con, "внутреннее кольцо подшипника", "k6")
    fit_core_full = _lookup_fit(con, "сердечник ротора", "H7/k6")
    fit_core_shaft = fit_core_full.split("/")[-1]
    fit_key_full = _lookup_fit(con, "шпоночное соединение", "N9/h9")
    fit_key_groove = fit_key_full.split("/")[0]
    defl_cmp = "≤" if sh.deflection_mm <= sh.deflection_limit_mm else "> (НЕ ПРОЙДЕНО!)"
    defl_fmt = ".4f"
    if f"{sh.deflection_mm:.4f}" == f"{sh.deflection_limit_mm:.4f}" and abs(sh.deflection_mm - sh.deflection_limit_mm) > 1e-9:
        defl_fmt = ".6f"

    shaft_notes = (
        f"Вал ротора ({sh.material}):  dк = {sh.d_extension_mm:g} {fit_ext}   "
        f"dп = {sh.d_bearing_mm:g} {fit_brg}   D2 = {sh.d_core_seat_mm:.1f} {fit_core_shaft}\n"
        f"Lобщ = {sh.total_length_mm:.1f} мм   Пролёт опор Lп = {sh.bearing_span_mm:.1f} мм   "
        f"Шпонка {sh.key_b_mm:g}×{sh.key_h_mm:g}×{sh.key_length_mm:g} {fit_key_groove} ГОСТ 23360-78\n"
        f"Прогиб f = {sh.deflection_mm:{defl_fmt}} мм {defl_cmp} {sh.deflection_limit_mm:{defl_fmt}} мм   "
        f"nкр = {sh.critical_speed_rpm:.0f} об/мин   nσ = {sh.fatigue_safety_factor:.2f}"
    )
    shaft_mass = next((f"{item.total_mass_kg:.1f} кг" for item in con.bom if item.pos == 3), "—")
    p_shaft = out / "shaft_A3.pdf"
    _export_generic_a3_sheet(
        p_shaft,
        shaft_dwg,
        title="Вал ротора",
        designation=f"{base_des}.003",
        material=sh.material,
        mass_label=shaft_mass,
        notes_text=shaft_notes,
        sheet_no=1,
        total_sheets=2,
        warning_banner=failed_banner,
    )

    bom_total_mass = sum(item.total_mass_kg for item in con.bom)
    long_notes = (
        f"Общий продольный разрез {kind_ru}:  h = {result.dimensions.height_mm} мм   Dкорп = {con.housing.frame_outer_d_mm:.0f} мм   Lобщ = {con.housing.overall_length_mm:.0f} мм\n"
        f"Подшипники DE/NDE: ГОСТ {brg.designation_gost} (ISO {brg.designation_iso}), L10h = {brg.life_l10h_hours:.0f} ч\n"
        f"Балансировка ротора: класс {con.balancing.grade} (Uпер = {con.balancing.u_per_plane_g_mm:.1f} г·мм/плоскость, ГОСТ ИСО 1940-1)"
    )
    total_mass = f"{bom_total_mass:.1f} кг" if bom_total_mass > 0.0 else "—"
    p_long = out / "assembly_longitudinal_A3.pdf"
    _export_generic_a3_sheet(
        p_long,
        long_dwg,
        title=f"Электродвигатель {kind_ru} (разрез)",
        designation=f"{base_des}.000 ВО",
        material=con.housing.material,
        mass_label=total_mass,
        notes_text=long_notes,
        sheet_no=2,
        total_sheets=2,
        warning_banner=failed_banner,
    )
    return [p_shaft, p_long]
