"""Pure-stdlib 2D CAD primitives (mm) for stepped shaft and longitudinal motor assembly drawings."""

from __future__ import annotations

import math

from ..domain import MotorCalculationResult
from .geometry import Arc2D, Circle2D, CoreDrawing2D, Line2D


def _rect_lines(x0: float, y0: float, x1: float, y1: float, layer: str = "CONTOUR") -> list[Line2D]:
    return [
        Line2D(x0, y0, x1, y0, layer),
        Line2D(x1, y0, x1, y1, layer),
        Line2D(x1, y1, x0, y1, layer),
        Line2D(x0, y1, x0, y0, layer),
    ]


def _shaft_steps_coords(result: MotorCalculationResult) -> dict[str, float]:
    assert result.dimensions is not None and result.construction is not None
    d = result.dimensions
    sh = result.construction.shaft
    brg = result.construction.bearing_de
    h_env = result.construction.housing
    x_core_l = -0.5 * d.l2_mm
    x_core_r = 0.5 * d.l2_mm
    x_brg_l_center = -0.5 * sh.bearing_span_mm
    x_brg_r_center = 0.5 * sh.bearing_span_mm
    x_brg_l_out = x_brg_l_center - 0.5 * brg.width_mm
    x_brg_r_out = x_brg_r_center + 0.5 * brg.width_mm
    # Bearing journals extend through the DE/NDE end-shields; output extension & keyway sit strictly outside DE shield
    x_shield_l = x_brg_l_out - h_env.shield_thickness_mm
    x_shield_r = x_brg_r_out + h_env.shield_thickness_mm
    x_ext_l = x_shield_l - sh.l_extension_mm
    x_nde_r = x_ext_l + sh.total_length_mm
    if x_nde_r <= x_shield_r + 5.0:
        x_nde_r = x_shield_r + 20.0
    return {
        "x_ext_l": x_ext_l,
        "x_shield_l": x_shield_l,
        "x_brg_l_out": x_brg_l_out,
        "x_brg_l_center": x_brg_l_center,
        "x_core_l": x_core_l,
        "x_core_r": x_core_r,
        "x_brg_r_center": x_brg_r_center,
        "x_brg_r_out": x_brg_r_out,
        "x_shield_r": x_shield_r,
        "x_nde_r": x_nde_r,
        "r_ext": 0.5 * sh.d_extension_mm,
        "r_brg": 0.5 * sh.d_bearing_mm,
        "r_core": 0.5 * sh.d_core_seat_mm,
    }


def build_shaft_drawing(result: MotorCalculationResult) -> CoreDrawing2D:
    """Build true-entity 2D manufacturing drawing of the stepped rotor shaft (mm)."""
    if result.construction is None or result.dimensions is None:
        raise ValueError("Cannot build shaft drawing: missing construction or dimensions result")
    sh = result.construction.shaft
    c = _shaft_steps_coords(result)
    ch = min(2.0, 0.06 * sh.d_extension_mm)

    # Upper half profile (x_ext_l -> x_nde_r), mirrored cleanly across y=0 for a closed outer contour
    upper: list[tuple[float, float]] = [
        (c["x_ext_l"], c["r_ext"] - ch),
        (c["x_ext_l"] + ch, c["r_ext"]),
        (c["x_shield_l"], c["r_ext"]),
        (c["x_shield_l"], c["r_brg"]),
        (c["x_core_l"], c["r_brg"]),
        (c["x_core_l"], c["r_core"]),
        (c["x_core_r"], c["r_core"]),
        (c["x_core_r"], c["r_brg"]),
        (c["x_shield_r"], c["r_brg"]),
        (c["x_shield_r"], c["r_ext"]),
        (c["x_nde_r"] - ch, c["r_ext"]),
        (c["x_nde_r"], c["r_ext"] - ch),
    ]
    lower = [(x, -y) for x, y in reversed(upper)]
    poly = upper + lower + [upper[0]]

    lines: list[Line2D] = []
    arcs: list[Arc2D] = []
    for (x0, y0), (x1, y1) in zip(poly, poly[1:]):
        if math.hypot(x1 - x0, y1 - y0) > 1e-9:
            lines.append(Line2D(x0, y0, x1, y1, "CONTOUR"))

    # Internal shoulder step vertical lines (standard drafting projection lines)
    for x_step, r_lo in (
        (c["x_shield_l"], c["r_ext"]),
        (c["x_core_l"], c["r_brg"]),
        (c["x_core_r"], c["r_brg"]),
        (c["x_shield_r"], c["r_ext"]),
    ):
        lines.append(Line2D(x_step, -r_lo, x_step, r_lo, "CONTOUR"))

    # Keyway slot projected on output extension strictly outside DE end-shield (x <= x_shield_l - 5)
    kb = sh.key_b_mm
    rk = 0.5 * kb
    x_k0 = c["x_ext_l"] + 5.0 + rk
    x_k1 = min(c["x_shield_l"] - 5.0 - rk, x_k0 + max(sh.key_length_mm - kb, 2.0))
    if x_k1 > x_k0 + 1e-6:
        lines.append(Line2D(x_k0, rk, x_k1, rk, "CONTOUR"))
        lines.append(Line2D(x_k0, -rk, x_k1, -rk, "CONTOUR"))
        arcs.append(Arc2D(x_k0, 0.0, rk, 90.0, 270.0, "CONTOUR"))
        arcs.append(Arc2D(x_k1, 0.0, rk, 270.0, 90.0, "CONTOUR"))

    # Centerline axis
    lines.append(Line2D(c["x_ext_l"] - 15.0, 0.0, c["x_nde_r"] + 15.0, 0.0, "AXIS"))
    return CoreDrawing2D("shaft", tuple(lines), tuple(arcs), ())


def build_longitudinal_assembly_drawing(result: MotorCalculationResult) -> CoreDrawing2D:
    """Build true-entity 2D longitudinal general-assembly drawing (shaft, cores, bearings, shields, frame, feet)."""
    if result.construction is None or result.dimensions is None or result.stator is None or result.geometry is None:
        raise ValueError("Cannot build longitudinal assembly: missing construction/dimensions/stator/geometry")
    d = result.dimensions
    st = result.stator
    con = result.construction
    brg = con.bearing_de
    h_env = con.housing
    c = _shaft_steps_coords(result)

    shaft_dwg = build_shaft_drawing(result)
    lines: list[Line2D] = list(shaft_dwg.lines)
    arcs: list[Arc2D] = list(shaft_dwg.arcs)
    circles: list[Circle2D] = []

    r_d2 = 0.5 * d.d2_mm
    r_dn2 = 0.5 * d.dn2_mm
    r_d1 = 0.5 * d.d1_mm
    r_dn1 = 0.5 * d.dn1_mm
    r_frame = 0.5 * h_env.frame_outer_d_mm
    r_brg_in = 0.5 * brg.d_mm
    r_brg_out = 0.5 * brg.outer_d_mm
    half_b = 0.5 * brg.width_mm

    # 1. Rotor core (top & bottom halves) + slot root lines + end-windings / short-circuit rings
    for sgn in (+1.0, -1.0):
        y_in, y_out = sorted((sgn * r_d2, sgn * r_dn2))
        lines.extend(_rect_lines(-0.5 * d.l2_mm, y_in, 0.5 * d.l2_mm, y_out, "CONTOUR"))
        r_rt_root = r_dn2 - result.geometry.rotor_slot.depth_mm
        lines.append(Line2D(-0.5 * d.l2_mm, sgn * r_rt_root, 0.5 * d.l2_mm, sgn * r_rt_root, "DIMENSIONS"))

        # End-rings (ADKZ) or end-windings (ADFR)
        if result.rotor_cage is not None:
            rw = result.rotor_cage.ring_width_mm
            rh = result.rotor_cage.ring_height_mm
            for side in (-1.0, +1.0):
                rx0, rx1 = sorted((side * 0.5 * d.l2_mm, side * (0.5 * d.l2_mm + rw)))
                ry0, ry1 = sorted((sgn * (r_dn2 - rh), sgn * r_dn2))
                lines.extend(_rect_lines(rx0, ry0, rx1, ry1, "CONTOUR"))
        elif result.rotor is not None:
            ew = result.rotor.l_turn2_mm
            for side in (-1.0, +1.0):
                rx0, rx1 = sorted((side * 0.5 * d.l2_mm, side * (0.5 * d.l2_mm + ew)))
                ry0, ry1 = sorted((sgn * r_rt_root, sgn * (r_dn2 - 2.0)))
                lines.extend(_rect_lines(rx0, ry0, rx1, ry1, "CONTOUR"))

    # 2. Stator core (top & bottom halves) + slot root lines + stator end-windings
    for sgn in (+1.0, -1.0):
        y_in, y_out = sorted((sgn * r_d1, sgn * r_dn1))
        lines.extend(_rect_lines(-0.5 * d.l1_mm, y_in, 0.5 * d.l1_mm, y_out, "CONTOUR"))
        r_st_root = r_d1 + result.geometry.stator_slot.depth_mm
        lines.append(Line2D(-0.5 * d.l1_mm, sgn * r_st_root, 0.5 * d.l1_mm, sgn * r_st_root, "DIMENSIONS"))
        ew1 = st.l_turn1_mm
        for side in (-1.0, +1.0):
            sx0, sx1 = sorted((side * 0.5 * d.l1_mm, side * (0.5 * d.l1_mm + ew1)))
            sy0, sy1 = sorted((sgn * (r_d1 + 2.0), sgn * r_st_root))
            lines.extend(_rect_lines(sx0, sy0, sx1, sy1, "CONTOUR"))

    # 3. DE and NDE rolling bearings (GOST 2.420 simplified cross-box)
    for xb in (c["x_brg_l_center"], c["x_brg_r_center"]):
        for sgn in (+1.0, -1.0):
            y0, y1 = sorted((sgn * r_brg_in, sgn * r_brg_out))
            lines.extend(_rect_lines(xb - half_b, y0, xb + half_b, y1, "CONTOUR"))
            lines.append(Line2D(xb - half_b, y0, xb + half_b, y1, "DIMENSIONS"))
            lines.append(Line2D(xb - half_b, y1, xb + half_b, y0, "DIMENSIONS"))

    # 4. Frame cylinder & DE/NDE end-shields with full-width bearing housing seats (zero overlap)
    x_brg_l_out = c["x_brg_l_center"] - half_b
    x_brg_l_in = c["x_brg_l_center"] + half_b
    x_brg_r_in = c["x_brg_r_center"] - half_b
    x_brg_r_out = c["x_brg_r_center"] + half_b
    x_shield_l = x_brg_l_out - h_env.shield_thickness_mm
    x_shield_r = x_brg_r_out + h_env.shield_thickness_mm
    r_boss = min(r_brg_out + max(6.0, h_env.shield_thickness_mm), r_dn1 - 2.0)
    r_shaft_bore = r_brg_in + 2.0

    for sgn in (+1.0, -1.0):
        # Frame cylinder between outer bearing planes [x_brg_l_out, x_brg_r_out] x [r_dn1, r_frame]
        y0, y1 = sorted((sgn * r_dn1, sgn * r_frame))
        lines.extend(_rect_lines(x_brg_l_out, y0, x_brg_r_out, y1, "CONTOUR"))

        # Left & right end-shield outer walls capping the frame ends [r_shaft_bore, r_frame]
        sy0, sy1 = sorted((sgn * r_shaft_bore, sgn * r_frame))
        lines.extend(_rect_lines(x_shield_l, sy0, x_brg_l_out, sy1, "CONTOUR"))
        lines.extend(_rect_lines(x_brg_r_out, sy0, x_shield_r, sy1, "CONTOUR"))

        # Left & right bearing housing bosses wrapping the bearing outer ring over full axial width B
        if r_boss > r_brg_out + 1.0:
            by0, by1 = sorted((sgn * r_brg_out, sgn * r_boss))
            lines.extend(_rect_lines(x_brg_l_out, by0, x_brg_l_in, by1, "CONTOUR"))
            lines.extend(_rect_lines(x_brg_r_in, by0, x_brg_r_out, by1, "CONTOUR"))

    # 5. Mounting feet strictly below frame outer cylinder at exact shaft height y = -h
    y_foot_base = -h_env.shaft_height_mm
    avail_foot_h = h_env.shaft_height_mm - r_frame
    if avail_foot_h > 3.0:
        half_foot = 0.5 * h_env.foot_length_mm
        foot_t = min(max(6.0, h_env.wall_thickness_mm * 0.8), max(2.0, avail_foot_h - 2.0))
        y_foot_top = y_foot_base + foot_t
        lines.extend(_rect_lines(-half_foot, y_foot_base, half_foot, y_foot_top, "CONTOUR"))
        # Vertical foot webs connecting baseplate top cleanly up to -r_frame (0 intersection)
        web_inset = min(foot_t, 0.25 * half_foot)
        for sx in (-half_foot + web_inset, half_foot - web_inset):
            lines.append(Line2D(sx, y_foot_top, sx, -r_frame, "CONTOUR"))
        lines.append(Line2D(-half_foot - 15.0, y_foot_base, half_foot + 15.0, y_foot_base, "AXIS"))

    # Mid-plane vertical centerline
    lines.append(Line2D(0.0, min(y_foot_base, -r_frame) - 10.0, 0.0, r_frame + 15.0, "AXIS"))
    return CoreDrawing2D("assembly_longitudinal", tuple(lines), tuple(arcs), tuple(circles))
