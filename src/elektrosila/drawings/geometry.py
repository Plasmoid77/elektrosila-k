"""Pure-stdlib 2D CAD primitives (mm) built from MotorGeometry for both DXF and PDF."""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..domain import MotorGeometry, SlotGeometry

# Standard GOST 2.302-68 reduction scales (ratio, Russian label)
GOST_REDUCTION_SCALES: tuple[tuple[float, str], ...] = (
    (1.0, "1:1"),
    (1.0 / 2.0, "1:2"),
    (1.0 / 2.5, "1:2,5"),
    (1.0 / 4.0, "1:4"),
    (1.0 / 5.0, "1:5"),
    (1.0 / 10.0, "1:10"),
)


@dataclass(frozen=True)
class Line2D:
    x0: float
    y0: float
    x1: float
    y1: float
    layer: str = "CONTOUR"


@dataclass(frozen=True)
class Circle2D:
    cx: float
    cy: float
    radius: float
    layer: str = "CONTOUR"


@dataclass(frozen=True)
class Arc2D:
    cx: float
    cy: float
    radius: float
    start_deg: float
    end_deg: float
    layer: str = "CONTOUR"


@dataclass(frozen=True)
class CoreDrawing2D:
    name: str
    lines: tuple[Line2D, ...]
    arcs: tuple[Arc2D, ...]
    circles: tuple[Circle2D, ...]


def choose_gost_scale(outer_diameter_mm: float, max_drawn_diameter_mm: float = 215.0) -> tuple[float, str]:
    """Select largest standard GOST 2.302-68 scale fitting inside A3 frame left of title block."""
    for ratio, label in GOST_REDUCTION_SCALES:
        if outer_diameter_mm * ratio <= max_drawn_diameter_mm + 1e-9:
            return ratio, label
    return GOST_REDUCTION_SCALES[-1]


def slot_profile_local(radius_mm: float, slot: SlotGeometry, direction: int) -> list[tuple[float, float]]:
    """Slot contour in local coordinates (y along slot axis, direction=+1 outward stator / -1 inward rotor).

    Matches the double-sloped wedge groove profile approved for stator & rotor slots.
    """
    bsh = slot.opening_mm
    hsh = slot.opening_height_mm
    bp = slot.width_mm
    hp = slot.depth_mm
    hk = slot.wedge_height_mm
    ek = slot.wedge_overhang_mm if slot.kind != "rectangular_open" else 0.0
    y_edge = math.sqrt(max(radius_mm * radius_mm - (bsh / 2.0) ** 2, 0.0))

    if slot.kind == "rectangular_open":
        half = [
            (-bp / 2.0, math.sqrt(max(radius_mm * radius_mm - (bp / 2.0) ** 2, 0.0))),
            (-bp / 2.0, radius_mm + direction * hp),
        ]
    elif slot.kind == "trapezoidal_semi_closed":
        bp_out = slot.width_outer_mm or bp
        half = [
            (-bsh / 2.0, y_edge),
            (-bsh / 2.0, radius_mm + direction * hsh),
            (-bp / 2.0, radius_mm + direction * (hsh + max((bp - bsh) / 2.0, 0.5))),
            (-bp_out / 2.0, radius_mm + direction * hp),
        ]
    elif slot.kind == "oval_semi_closed":
        r1 = slot.outer_radius_mm or (bp / 2.0)
        r2 = slot.inner_radius_mm or max(0.5 * r1, 1.0)
        h1 = slot.arc_centers_mm or max(hp - hsh - r1 - r2, 1.0)
        yc1 = radius_mm + direction * (hsh + r1)
        yc2 = radius_mm + direction * (hsh + r1 + h1)
        sin_t = max(-0.999, min(0.999, (r1 - r2) / max(h1, 1e-6)))
        a_open = math.asin(min(max((bsh / 2.0) / r1, 0.0), 0.999))
        a_tan = math.pi / 2.0 + math.asin(sin_t)
        half = [(-bsh / 2.0, y_edge)]
        # Sample left upper arc from exact opening intersection to exact tangent point
        for k in range(0, 7):
            ang = a_open + (a_tan - a_open) * k / 6.0
            half.append((-r1 * math.sin(ang), yc1 - direction * r1 * math.cos(ang)))
        # Sample left lower arc from exact tangent point to bottom center
        for k in range(0, 7):
            ang = a_tan + (math.pi - a_tan) * k / 6.0
            half.append((-r2 * math.sin(ang), yc2 - direction * r2 * math.cos(ang)))
        return half + [(-x, y) for x, y in reversed(half[:-1])]
    else:
        half = [
            (-bsh / 2.0, y_edge),
            (-bsh / 2.0, radius_mm + direction * hsh),
            (-bp / 2.0 - ek, radius_mm + direction * (hsh + slot.groove_peak_mm * hk)),
            (-bp / 2.0, radius_mm + direction * (hsh + hk)),
            (-bp / 2.0, radius_mm + direction * hp),
        ]
    return half + [(-x, y) for x, y in reversed(half)]


def _rotate_local(pts: list[tuple[float, float]], phi_rad: float) -> list[tuple[float, float]]:
    c, s = math.cos(phi_rad), math.sin(phi_rad)
    return [(y * c + x * s, y * s - x * c) for x, y in pts]


def _add_oval_slot_primitives(
    lines: list[Line2D],
    arcs: list[Arc2D],
    radius_mm: float,
    slot: SlotGeometry,
    direction: int,
    phi_rad: float,
) -> None:
    """Emit true CAD LINE + ARC primitives for an oval_semi_closed slot (0 chord approximation error)."""
    bsh = slot.opening_mm
    hsh = slot.opening_height_mm
    r1 = slot.outer_radius_mm or (slot.width_mm / 2.0)
    r2 = slot.inner_radius_mm or max(0.5 * r1, 1.0)
    h1 = slot.arc_centers_mm or max(slot.depth_mm - hsh - r1 - r2, 1.0)
    y_edge = math.sqrt(max(radius_mm * radius_mm - (bsh / 2.0) ** 2, 0.0))
    yc1 = radius_mm + direction * (hsh + r1)
    yc2 = radius_mm + direction * (hsh + r1 + h1)
    dy1_open = math.sqrt(max(r1 * r1 - (bsh / 2.0) ** 2, 0.0))
    y_open_arc = yc1 - direction * dy1_open

    sin_t = max(-0.999, min(0.999, (r1 - r2) / max(h1, 1e-6)))
    cos_t = math.sqrt(max(0.0, 1.0 - sin_t * sin_t))
    y_tan1 = yc1 + direction * r1 * sin_t
    y_tan2 = yc2 + direction * r2 * sin_t

    def rot(pt: tuple[float, float]) -> tuple[float, float]:
        return _rotate_local([pt], phi_rad)[0]

    def ang_deg(center: tuple[float, float], pt: tuple[float, float]) -> float:
        return math.degrees(math.atan2(pt[1] - center[1], pt[0] - center[0])) % 360.0

    # Key points in world coordinates
    c1 = rot((0.0, yc1))
    c2 = rot((0.0, yc2))
    l_edge, r_edge = rot((-bsh / 2.0, y_edge)), rot((bsh / 2.0, y_edge))
    l_open, r_open = rot((-bsh / 2.0, y_open_arc)), rot((bsh / 2.0, y_open_arc))
    l_t1, r_t1 = rot((-r1 * cos_t, y_tan1)), rot((r1 * cos_t, y_tan1))
    l_t2, r_t2 = rot((-r2 * cos_t, y_tan2)), rot((r2 * cos_t, y_tan2))

    # 2 opening lips + 2 tapered tangent walls
    lines.append(Line2D(l_edge[0], l_edge[1], l_open[0], l_open[1], "CONTOUR"))
    lines.append(Line2D(r_edge[0], r_edge[1], r_open[0], r_open[1], "CONTOUR"))
    lines.append(Line2D(l_t1[0], l_t1[1], l_t2[0], l_t2[1], "CONTOUR"))
    lines.append(Line2D(r_t1[0], r_t1[1], r_t2[0], r_t2[1], "CONTOUR"))

    # True CAD arcs (CCW from start_deg to end_deg)
    # In _rotate_local(x, y): +x maps to clockwise (-90 deg from phi), -x maps to CCW (+90 deg from phi).
    # For inward rotor slot (direction = -1):
    # - upper left arc (-x): from l_open (near outer surface) CCW to l_t1 (further inward)
    # - upper right arc (+x): from r_t1 CCW to r_open
    # - lower arc (bottom): from l_t2 CCW around bottom to r_t2
    if direction < 0:
        arcs.append(Arc2D(c1[0], c1[1], r1, ang_deg(c1, l_open), ang_deg(c1, l_t1), "CONTOUR"))
        arcs.append(Arc2D(c1[0], c1[1], r1, ang_deg(c1, r_t1), ang_deg(c1, r_open), "CONTOUR"))
        arcs.append(Arc2D(c2[0], c2[1], r2, ang_deg(c2, l_t2), ang_deg(c2, r_t2), "CONTOUR"))
    else:
        arcs.append(Arc2D(c1[0], c1[1], r1, ang_deg(c1, l_t1), ang_deg(c1, l_open), "CONTOUR"))
        arcs.append(Arc2D(c1[0], c1[1], r1, ang_deg(c1, r_open), ang_deg(c1, r_t1), "CONTOUR"))
        arcs.append(Arc2D(c2[0], c2[1], r2, ang_deg(c2, r_t2), ang_deg(c2, l_t2), "CONTOUR"))


def _build_slotted_ring(
    radius_mm: float,
    z: int,
    slot: SlotGeometry,
    direction: int,
    phase_rad: float = math.pi / 2.0,
) -> tuple[list[Line2D], list[Arc2D]]:
    lines: list[Line2D] = []
    arcs: list[Arc2D] = []
    step = 2.0 * math.pi / z
    open_half = (slot.width_mm if slot.kind == "rectangular_open" else slot.opening_mm) / 2.0
    a_open = math.asin(min(max(open_half / radius_mm, 0.0), 0.9999))
    local_pts = None if slot.kind == "oval_semi_closed" else slot_profile_local(radius_mm, slot, direction)

    for i in range(z):
        phi = phase_rad + i * step
        if slot.kind == "oval_semi_closed":
            _add_oval_slot_primitives(lines, arcs, radius_mm, slot, direction, phi)
        else:
            assert local_pts is not None
            world = _rotate_local(local_pts, phi)
            for (x0, y0), (x1, y1) in zip(world, world[1:]):
                lines.append(Line2D(x0, y0, x1, y1, "CONTOUR"))
        a0_deg = math.degrees(phi + a_open) % 360.0
        a1_deg = math.degrees(phi + step - a_open) % 360.0
        arcs.append(Arc2D(0.0, 0.0, radius_mm, a0_deg, a1_deg, "CONTOUR"))

        # Slot axis line
        r_in = radius_mm - (6.0 if direction > 0 else slot.depth_mm + 4.0)
        r_out = radius_mm + (slot.depth_mm + 4.0 if direction > 0 else 4.0)
        lines.append(
            Line2D(
                r_in * math.cos(phi),
                r_in * math.sin(phi),
                r_out * math.cos(phi),
                r_out * math.sin(phi),
                "AXIS",
            )
        )
    return lines, arcs


def build_core_drawings(geom: MotorGeometry) -> tuple[CoreDrawing2D, CoreDrawing2D]:
    """Build true-entity 2D drawings (stator, rotor) in real millimetres centered at (0, 0)."""
    # Stator
    r1 = geom.d1_mm / 2.0
    r_outer = geom.dn1_mm / 2.0
    st_lines, st_arcs = _build_slotted_ring(r1, geom.z1, geom.stator_slot, direction=+1)
    st_lines.extend(
        [
            Line2D(-r_outer - 8.0, 0.0, r_outer + 8.0, 0.0, "AXIS"),
            Line2D(0.0, -r_outer - 8.0, 0.0, r_outer + 8.0, "AXIS"),
        ]
    )
    st_circles = [Circle2D(0.0, 0.0, r_outer, "CONTOUR")]
    stator_dwg = CoreDrawing2D("stator", tuple(st_lines), tuple(st_arcs), tuple(st_circles))

    # Rotor
    r2 = geom.dn2_mm / 2.0
    r_bore = geom.d2_mm / 2.0
    rt_lines, rt_arcs = _build_slotted_ring(r2, geom.z2, geom.rotor_slot, direction=-1)
    rt_lines.extend(
        [
            Line2D(-r2 - 8.0, 0.0, r2 + 8.0, 0.0, "AXIS"),
            Line2D(0.0, -r2 - 8.0, 0.0, r2 + 8.0, "AXIS"),
        ]
    )
    rt_circles = [Circle2D(0.0, 0.0, r_bore, "CONTOUR")]
    if geom.axial_ducts_count > 0 and geom.axial_duct_diameter_mm > 0:
        d_k_pitch = (geom.d2_mm + (geom.dn2_mm - 2.0 * geom.rotor_slot.depth_mm)) / 2.0
        r_pitch = d_k_pitch / 2.0
        r_duct = geom.axial_duct_diameter_mm / 2.0
        rt_circles.append(Circle2D(0.0, 0.0, r_pitch, "AXIS"))
        for i in range(geom.axial_ducts_count):
            ang = math.pi / 2.0 + (i + 0.5) * 2.0 * math.pi / geom.axial_ducts_count
            cx, cy = r_pitch * math.cos(ang), r_pitch * math.sin(ang)
            rt_circles.append(Circle2D(cx, cy, r_duct, "DUCTS"))
            rt_lines.append(Line2D(cx - r_duct - 2.0, cy, cx + r_duct + 2.0, cy, "AXIS"))
            rt_lines.append(Line2D(cx, cy - r_duct - 2.0, cx, cy + r_duct + 2.0, "AXIS"))

    rotor_dwg = CoreDrawing2D("rotor", tuple(rt_lines), tuple(rt_arcs), tuple(rt_circles))
    return stator_dwg, rotor_dwg
