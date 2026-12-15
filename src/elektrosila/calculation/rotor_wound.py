"""§9-6 Wound-rotor wave bar winding, slot geometry, and unified MotorGeometry builder."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    DesignChoices,
    DimensionsResult,
    MotorGeometry,
    MotorSpec,
    RotorWoundResult,
    SlotGeometry,
    StageOutcome,
    StatorResult,
)
from ..reference import catalog
from .stator import _yoke_slot_balance_check


def _table_9_20_hp2(dn1: float, poles: int) -> float:
    base = {4: 33.5, 6: 31.4, 8: 29.0, 10: 25.8, 12: 25.8}[poles]
    return base + 0.024 * dn1


def calc_rotor_wound(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    choices: DesignChoices,
) -> StageOutcome[RotorWoundResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def fail_out(cid: str, title: str, msg: str, severity: CheckSeverity = CheckSeverity.FAIL) -> StageOutcome[RotorWoundResult]:
        checks.append(CheckResult(id=cid, title=title, severity=severity, message=msg))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    h = dims.height_mm
    if h < 225:
        return fail_out("ROTOR_RECT_HEIGHT", "Высота оси для прямоугольного паза ротора", f"h={h} < 225 мм", CheckSeverity.UNSUPPORTED)

    p = dims.poles / 2.0
    q2 = dims.q2
    w2 = int(round(2.0 * p * q2))
    is_half_int = abs(2.0 * q2 - round(2.0 * q2)) < 1e-8 and abs(q2 - round(q2)) > 1e-8
    if is_half_int:
        y2 = int(round(3.0 * q2 - 0.5))
        y2_p = int(round(3.0 * q2 + 0.5))
        y2_pp = y2
        beta2 = 0.96
    elif abs(q2 - round(q2)) < 1e-8:
        y2 = y2_p = y2_pp = int(round(3.0 * q2))
        beta2 = 1.0
    else:
        return fail_out("ROTOR_Q2_WAVE", "Число пазов ротора q2", f"q2={q2} не целое и не полуцелое для 2-слойной волновой обмотки", CheckSeverity.UNSUPPORTED)

    k_p2 = 0.5 / (q2 * math.sin(math.radians(30.0 / q2)))
    k_y2 = math.sin(math.pi * beta2 / 2.0)
    k_ob2 = k_p2 * k_y2
    k_tr = stator.turns_per_phase * stator.k_ob1 / (w2 * k_ob2)
    e2 = dims.kn * dims.phase_voltage_v / k_tr
    u_k = math.sqrt(3.0) * e2

    checks.append(
        CheckResult(
            id="ROTOR_RING_VOLTAGE_MAX",
            title="Напряжение на контактных кольцах Uк ≤ 1200 В",
            severity=CheckSeverity.PASS if u_k <= 1200.0 + 1e-9 else CheckSeverity.FAIL,
            actual=round(u_k, 1),
            limit="<= 1200 В",
            source="(9-104), §9-6",
            return_to=("conductors_per_slot", "parallel_branches", "z2"),
        )
    )

    hp2_p = _table_9_20_hp2(dims.dn1_mm, dims.poles)
    dk2 = dims.axial_duct_diameter_mm
    hc2_p = 0.38 * dims.dn2_mm - hp2_p - (2.0 / 3.0) * dk2
    l2_steel = dims.l2_steel_mm if dims.l2_steel_mm > 0.0 else dims.l2_mm
    b_c2_p = stator.flux_wb * 1e6 / (2.0 * dims.kc * l2_steel * hc2_p) if hc2_p > 0 else float("inf")
    t2 = math.pi * dims.dn2_mm / dims.z2
    b_z2_max_lim = 2.35 if dims.poles == 4 else 2.10
    b_z2_target = float(choices.b_z2_max_t) if choices.b_z2_max_t is not None else (2.10 if dims.poles == 4 else 1.90)
    bz2_min_p = t2 * stator.b_delta_t * (dims.l2_mm / l2_steel) / (b_z2_target * dims.kc)
    bp2_p = math.pi * (dims.dn2_mm - 2.0 * hp2_p) / dims.z2 - bz2_min_p

    hi2, bi2, hk2_def = (4.3, 1.4, 2.0) if h <= 250 else ((4.5, 1.6, 2.5) if h <= 355 else (7.1, 3.0, 3.5))
    hk2 = float(choices.wedge_height_rotor_mm) if choices.wedge_height_rotor_mm is not None else hk2_def
    hsh2 = 1.0
    bsh2 = 1.5
    hc_asm = 0.30 if h <= 355 else 0.35
    bc_asm = hc_asm

    h_bar_p = (hp2_p - hi2 - hk2 - hsh2 - hc_asm) / 2.0
    b_bar_p = bp2_p - bi2 - bc_asm

    # Fixed vs FAZA v0.15: ALL catalog bars are eligible for c=1 (never silently drop area_mm2 > 100!)
    if choices.rotor_bar_id:
        try:
            chosen_bar = catalog.find_rotor_bar(choices.rotor_bar_id)
        except ValueError as exc:
            return fail_out("ROTOR_BAR_UNKNOWN", "Стержень фазного ротора", str(exc), CheckSeverity.ERROR)
        bar_list = [(chosen_bar, int(choices.rotor_elementary_count or 1))]
    else:
        all_bars = catalog.rotor_bars()
        if choices.rotor_elementary_count is not None:
            bar_list = [(b, int(choices.rotor_elementary_count)) for b in all_bars]
        else:
            bar_list = [(b, 1) for b in all_bars]
            bar_list.extend((b, 2) for b in all_bars if float(b["area_mm2"]) <= 100.0 and 2.0 * float(b["area_mm2"]) > 100.0)

    best: tuple | None = None
    for bar, c2 in bar_list:
        h_st = float(bar["height_mm"])
        b_st = float(bar["width_mm"])
        s_st = float(bar["area_mm2"]) * c2
        hp2 = 2.0 * h_st + hi2 + hk2 + hsh2 + hc_asm
        bp2 = c2 * b_st + bi2 + bc_asm
        hc2 = 0.38 * dims.dn2_mm - hp2 - (2.0 / 3.0) * dk2
        bz2_min = math.pi * (dims.dn2_mm - 2.0 * hp2) / dims.z2 - bp2
        if min(hc2, bz2_min) <= 0.0:
            continue
        b_c2 = stator.flux_wb * 1e6 / (2.0 * dims.kc * l2_steel * hc2)
        b_z2_max = t2 * stator.b_delta_t * (dims.l2_mm / l2_steel) / (bz2_min * dims.kc)
        if not choices.rotor_bar_id:
            if b_c2 > 1.60 + 1e-9 or b_z2_max > 1.10 * b_z2_max_lim + 1e-9:
                continue
        # Score by closeness to preliminary bar dimensions & good copper area
        score = (
            abs(h_st - h_bar_p) / max(h_bar_p, 1.0) + abs(c2 * b_st - b_bar_p) / max(b_bar_p, 1.0),
            abs(b_z2_max - b_z2_target),
            -s_st,
        )
        if best is None or score < best[0]:
            best = (score, bar, c2, h_st, b_st, s_st, hp2, bp2, hc2, b_c2, bz2_min, b_z2_max)

    if best is None:
        return fail_out("ROTOR_BAR_SELECTION", "Подбор стержня фазного ротора", "Не найден допустимый стержень в сортаменте (Bc2 ≤ 1,6 Тл, Bз2max ≤ 1,1·Bз2доп)")

    _, bar, c2, h_st, b_st, s_st, hp2, bp2, hc2, b_c2, bz2_min, b_z2_max = best
    # Geometric sanity: rotor bore must not intersect slots, and axial ducts must fit without overlapping
    slot_root_diam = dims.dn2_mm - 2.0 * hp2
    if dims.d2_mm >= slot_root_diam:
        return fail_out("ROTOR_BORE_INTERSECTS_SLOTS", "Геометрия вала и пазов ротора", f"D2={dims.d2_mm:.1f} мм >= Dн2-2hп2={slot_root_diam:.1f} мм", CheckSeverity.ERROR)
    if dims.axial_ducts_count > 0 and dims.axial_duct_diameter_mm > 0.0:
        radial_ring = 0.5 * (slot_root_diam - dims.d2_mm)
        r_pitch = 0.25 * (dims.d2_mm + slot_root_diam)
        chord_spacing = 2.0 * r_pitch * math.sin(math.pi / dims.axial_ducts_count) if dims.axial_ducts_count > 1 else 2.0 * r_pitch
        if dims.axial_duct_diameter_mm >= radial_ring or dims.axial_duct_diameter_mm >= chord_spacing:
            return fail_out(
                "ROTOR_DUCT_GEOMETRY",
                "Геометрия вентиляционных каналов ротора",
                f"Каналы {dims.axial_ducts_count}×Ø{dims.axial_duct_diameter_mm:.1f} мм пересекаются (шаг {chord_spacing:.1f} мм, кольцо {radial_ring:.1f} мм)",
                CheckSeverity.FAIL,
            )
    t_cp2 = math.pi * (dims.dn2_mm - hp2) / dims.z2
    y_cp2 = (y2 + y2_p) / 2.0
    b_cp2 = t_cp2 * y_cp2
    l_end2 = (1.2 * b_cp2 + hp2 + 50.0) if u_k <= 750.0 else (1.3 * b_cp2 + hp2 + 65.0)
    l_avg2 = 2.0 * (dims.l2_mm + l_end2)
    l_turn2 = (0.3 * b_cp2 + hp2 / 2.0 + 25.0) if u_k <= 750.0 else (0.4 * b_cp2 + hp2 / 2.0 + 35.0)
    b_z2_avg = math.pi * (dims.dn2_mm - hp2) / dims.z2 - bp2

    checks.extend(
        [
            CheckResult(
                id="BC2_LIMIT",
                title="Индукция в спинке ротора Bc2 ≤ 1,6 Тл",
                severity=CheckSeverity.PASS if b_c2 <= 1.60 + 1e-9 else CheckSeverity.FAIL,
                actual=round(b_c2, 3),
                limit="<= 1.60 Тл",
                source="(9-68)",
                return_to=("rotor_bar_id", "axial_duct_diameter_mm", "shaft_height_mm"),
            ),
            CheckResult(
                id="BZ2_MAX_LIMIT",
                title="Индукция в зубце ротора Bз2max ≤ 1,1·Bз2доп",
                severity=CheckSeverity.PASS if b_z2_max <= 1.10 * b_z2_max_lim + 1e-9 else CheckSeverity.FAIL,
                actual=round(b_z2_max, 3),
                limit=f"<= {1.10 * b_z2_max_lim:.2f} Тл",
                source="(9-91), табл. 9-19",
                return_to=("rotor_bar_id", "z2", "shaft_height_mm"),
            ),
            _yoke_slot_balance_check("YOKE_SLOT_BALANCE_ROTOR", "Соразмерность спинки и паза ротора", hc2, hp2),
        ]
    )

    steps.extend(
        [
            CalculationStep("w2", "Число витков фазы ротора", "w2 = 2p·q2", w2, "1", "(9-101)"),
            CalculationStep("k_tr", "Коэффициент трансформации", "kтр = (w1·kоб1)/(w2·kоб2)", k_tr, "1", "(9-102)"),
            CalculationStep("u_k", "Напряжение на кольцах", "Uк = √3·E2", u_k, "В", "(9-104)"),
            CalculationStep("hp2", "Высота паза ротора", "hп2 = 2hст+hи2+hк2+hш2+hc", hp2, "мм", "(9-107)"),
            CalculationStep("bp2", "Ширина паза ротора", "bп2 = c2·bст+2bи2+bc", bp2, "мм", "(9-108)"),
            CalculationStep("hc2", "Высота спинки ротора", "hc2 = 0,38·Dн2 - hп2 - 2/3·dк2", hc2, "мм", "(9-67)"),
            CalculationStep("b_c2", "Индукция в спинке ротора", "Bc2 = Φ·10^6/(2·kc·l2·hc2)", b_c2, "Тл", "(9-68)"),
            CalculationStep("b_z2_max", "Макс. индукция в зубце ротора", "Bз2max = t2·Bδ/(bз2min·kc)", b_z2_max, "Тл", "(9-91)"),
        ]
    )

    res = RotorWoundResult(
        turns_per_phase=w2,
        parallel_branches=1,
        conductors_per_slot=2,
        y_p2=y2,
        y_p2_prime=y2_p,
        y_p2_double_prime=y2_pp,
        beta2=beta2,
        k_p2=k_p2,
        k_y2=k_y2,
        k_ob2=k_ob2,
        k_tr=k_tr,
        e2_v=e2,
        ring_voltage_v=u_k,
        bar_id=str(bar["id"]),
        bar_height_mm=h_st,
        bar_width_mm=b_st,
        bar_area_mm2=s_st,
        elementary_count=c2,
        hp2_mm=hp2,
        bp2_mm=bp2,
        bsh2_mm=bsh2,
        hsh2_mm=hsh2,
        hk2_mm=hk2,
        hc2_mm=hc2,
        b_c2_t=b_c2,
        bz2_min_mm=bz2_min,
        b_z2_max_t=b_z2_max,
        t2_mm=t2,
        t2_avg_mm=t_cp2,
        b_z2_avg_mm=b_z2_avg,
        l_end2_mm=l_end2,
        l_avg2_mm=l_avg2,
        l_turn2_mm=l_turn2,
        hi2_mm=hi2,
        bi2_two_sides_mm=bi2,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def build_motor_geometry(dims: DimensionsResult, stator: StatorResult, rotor: RotorWoundResult) -> MotorGeometry:
    stator_slot = SlotGeometry(
        kind=stator.slot_kind,
        depth_mm=stator.hp1_mm,
        width_mm=stator.bp1_mm,
        width_outer_mm=stator.bp1_outer_mm,
        opening_mm=stator.bsh1_mm,
        opening_height_mm=stator.hsh1_mm,
        wedge_height_mm=stator.hk1_mm,
        wedge_overhang_mm=1.5,
        groove_peak_mm=0.4,
    )
    rotor_slot = SlotGeometry(
        kind="rectangular_semi_closed",
        depth_mm=rotor.hp2_mm,
        width_mm=rotor.bp2_mm,
        opening_mm=rotor.bsh2_mm,
        opening_height_mm=rotor.hsh2_mm,
        wedge_height_mm=rotor.hk2_mm,
        wedge_overhang_mm=1.0,
        groove_peak_mm=0.4,
    )
    return MotorGeometry(
        dn1_mm=dims.dn1_mm,
        d1_mm=dims.d1_mm,
        l1_mm=dims.l1_mm,
        dn2_mm=dims.dn2_mm,
        d2_mm=dims.d2_mm,
        l2_mm=dims.l2_mm,
        delta_mm=dims.delta_mm,
        z1=dims.z1,
        z2=dims.z2,
        stator_slot=stator_slot,
        rotor_slot=rotor_slot,
        axial_ducts_count=dims.axial_ducts_count,
        axial_duct_diameter_mm=dims.axial_duct_diameter_mm,
    )
