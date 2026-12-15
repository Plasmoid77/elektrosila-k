"""§9-7 Magnetic circuit (Carter factors, 5-section MMF, lazy Simpson with local kz per section)."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    DesignChoices,
    DimensionsResult,
    MagneticResult,
    MotorSpec,
    RotorWoundResult,
    StageOutcome,
    StatorResult,
)
from ..reference import steel


def trapezoidal_tooth_kz(d1_mm: float, hp1_mm: float, z1: int, bz_mm: float, kc: float) -> float:
    """Goldberg (9-123)/(9-124): k_z = t_{1(1/3)} / (b_z * k_c) - 1 (fixes FAZA missing '- 1')."""
    t_third = math.pi * (d1_mm + (2.0 / 3.0) * hp1_mm) / z1
    return t_third / (bz_mm * kc) - 1.0


def calc_magnetic(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorWoundResult,
    choices: DesignChoices,
) -> StageOutcome[MagneticResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    grade = dims.steel_grade
    if grade not in steel.SUPPORTED_STEELS:
        checks.append(
            CheckResult(
                id="STEEL_GRADE",
                title="Марка электротехнической стали",
                severity=CheckSeverity.UNSUPPORTED,
                message=f"Поддерживаются стали {', '.join(steel.SUPPORTED_STEELS)} (получено {grade})",
            )
        )
        return StageOutcome(value=None, steps=(), checks=tuple(checks))

    p = dims.poles / 2.0
    kc = dims.kc
    delta = dims.delta_mm
    bd = stator.b_delta_t

    # Air gap (9-116)–(9-121), including radial ventilation duct Carter factor k_k (9-119)
    t1, bsh1 = stator.t1_mm, stator.bsh1_mm
    t2, bsh2 = rotor.t2_mm, rotor.bsh2_mm
    kd1 = 1.0 + bsh1 / (t1 - bsh1 + 5.0 * delta * t1 / bsh1)
    kd2 = 1.0 + bsh2 / (t2 - bsh2 + 5.0 * delta * t2 / bsh2)
    if dims.radial_ducts_count > 0 and dims.radial_duct_width_mm > 0.0:
        bk = dims.radial_duct_width_mm
        gamma_k = bk / (bk + 5.0 * delta)
        k_k = dims.l1_mm / (dims.l1_mm - dims.radial_ducts_count * bk * gamma_k)
    else:
        k_k = 1.0
    k_delta = kd1 * kd2 * k_k
    f_delta = 0.8 * delta * k_delta * bd * 1e3

    l1_steel = dims.l1_steel_mm if dims.l1_steel_mm > 0.0 else dims.l1_mm
    l2_steel = dims.l2_steel_mm if dims.l2_steel_mm > 0.0 else dims.l2_mm
    r_l1 = dims.l1_mm / l1_steel
    r_l2 = dims.l2_mm / l2_steel

    try:
        # Stator teeth MMF (lazy 3-section Simpson ONLY when B_z1max > 1.80 T, local kz in every section)
        if stator.slot_kind == "trapezoidal_semi_closed":
            bz1 = stator.bz1_min_mm
            b_z1 = t1 * bd * r_l1 / (bz1 * kc)
            kz1 = trapezoidal_tooth_kz(dims.d1_mm, stator.hp1_mm, dims.z1, bz1, kc)
            h_z1 = steel.steel_tooth_h(grade, b_z1, kz1 if b_z1 > 1.80 else 0.0)
        elif stator.b_z1_max_t <= 1.80 + 1e-9:
            t1_3 = math.pi * (dims.d1_mm + (2.0 / 3.0) * stator.hp1_mm) / dims.z1
            bz1_3 = t1_3 - stator.bp1_mm
            b_z1_3 = t1 * bd * r_l1 / (bz1_3 * kc)
            h_z1 = steel.steel_tooth_h(grade, b_z1_3, 0.0)
        else:
            t1_max = math.pi * (dims.d1_mm + 2.0 * stator.hp1_mm) / dims.z1
            t1_cp = math.pi * (dims.d1_mm + stator.hp1_mm) / dims.z1
            bz1_max = t1_max - stator.bp1_mm
            bz1_min = stator.bz1_min_mm
            bz1_cp = 0.5 * (bz1_min + bz1_max)
            b_z1_min = t1 * bd * r_l1 / (bz1_max * kc)
            b_z1_cp = t1 * bd * r_l1 / (bz1_cp * kc)
            b_z1_max = stator.b_z1_max_t
            kz1_max = stator.t1_min_mm / (bz1_min * kc) - 1.0
            kz1_cp = t1_cp / (bz1_cp * kc) - 1.0
            kz1_min = t1_max / (bz1_max * kc) - 1.0
            h_max = steel.steel_tooth_h(grade, b_z1_max, kz1_max)
            h_cp = steel.steel_tooth_h(grade, b_z1_cp, kz1_cp if b_z1_cp > 1.80 else 0.0)
            h_min = steel.steel_tooth_h(grade, b_z1_min, kz1_min if b_z1_min > 1.80 else 0.0)
            h_z1 = (h_max + 4.0 * h_cp + h_min) / 6.0
        f_z1 = 0.1 * h_z1 * stator.hp1_mm

        # Rotor teeth MMF (rectangular semi-closed, lazy 3-section Simpson with local kz in every section)
        if rotor.b_z2_max_t <= 1.80 + 1e-9:
            t2_3 = math.pi * (dims.dn2_mm - (4.0 / 3.0) * rotor.hp2_mm) / dims.z2
            bz2_3 = t2_3 - rotor.bp2_mm
            b_z2_3 = t2 * bd * r_l2 / (bz2_3 * kc)
            h_z2 = steel.steel_tooth_h(grade, b_z2_3, 0.0)
        else:
            t2_min = math.pi * (dims.dn2_mm - 2.0 * rotor.hp2_mm) / dims.z2
            t2_cp = math.pi * (dims.dn2_mm - rotor.hp2_mm) / dims.z2
            bz2_min = rotor.bz2_min_mm
            bz2_max = t2 - rotor.bp2_mm
            bz2_cp = 0.5 * (bz2_min + bz2_max)
            b_z2_min = t2 * bd * r_l2 / (bz2_max * kc)
            b_z2_cp = t2 * bd * r_l2 / (bz2_cp * kc)
            b_z2_max = rotor.b_z2_max_t
            kz2_max = t2_min / (bz2_min * kc) - 1.0
            kz2_cp = t2_cp / (bz2_cp * kc) - 1.0
            kz2_min = t2 / (bz2_max * kc) - 1.0
            h2_max = steel.steel_tooth_h(grade, b_z2_max, kz2_max)
            h2_cp = steel.steel_tooth_h(grade, b_z2_cp, kz2_cp if b_z2_cp > 1.80 else 0.0)
            h2_min = steel.steel_tooth_h(grade, b_z2_min, kz2_min if b_z2_min > 1.80 else 0.0)
            h_z2 = (h2_max + 4.0 * h2_cp + h2_min) / 6.0
        f_z2 = 0.1 * h_z2 * rotor.hp2_mm

        # Stator & rotor yokes (9-166)–(9-170)
        h_c1 = steel.steel_yoke_h(grade, stator.b_c1_t)
        h_c2 = steel.steel_base_h(grade, rotor.b_c2_t)
    except ValueError as exc:
        checks.append(
            CheckResult(
                id="STEEL_CURVE_DOMAIN",
                title=f"Область кривой намагничивания стали {grade}",
                severity=CheckSeverity.UNSUPPORTED,
                message=str(exc),
                source="прил. 5–15",
            )
        )
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    l_c1 = math.pi * (dims.dn1_mm - stator.hc1_mm) / (4.0 * p)
    f_c1 = 0.1 * h_c1 * l_c1
    l_c2 = math.pi * (dims.d2_mm + rotor.hc2_mm + (4.0 / 3.0) * dims.axial_duct_diameter_mm) / (4.0 * p)
    f_c2 = 0.1 * h_c2 * l_c2

    f_total = f_delta + f_z1 + f_z2 + f_c1 + f_c2
    k_nas = f_total / f_delta
    i_m = 2.22 * f_total * p / (spec.phases * stator.turns_per_phase * stator.k_ob1)
    i_m_pu = i_m / dims.i1_preliminary_a
    e_v = dims.kn * dims.phase_voltage_v
    x_m = e_v / i_m
    x_m_pu = x_m * dims.i1_preliminary_a / dims.phase_voltage_v

    steps.extend(
        [
            CalculationStep("k_delta", "Коэффициент воздушного зазора", "kδ = kδ1·kδ2", k_delta, "1", "(9-120)"),
            CalculationStep("f_delta", "МДС воздушного зазора", "Fδ = 0,8·δ·kδ·Bδ·10^3", f_delta, "А", "(9-121)"),
            CalculationStep("f_z1", "МДС зубцов статора", "Fз1 = 0,1·Hз1·hп1", f_z1, "А", "(9-125)"),
            CalculationStep("f_z2", "МДС зубцов ротора", "Fз2 = 0,1·Hз2·hп2", f_z2, "А", "(9-165)"),
            CalculationStep("f_c1", "МДС спинки статора", "Fc1 = 0,1·Hc1·Lc1", f_c1, "А", "(9-167)"),
            CalculationStep("f_c2", "МДС спинки ротора", "Fc2 = 0,1·Hc2·Lc2", f_c2, "А", "(9-170)"),
            CalculationStep("f_total", "Суммарная МДС", "FΣ = Fδ+Fз1+Fз2+Fc1+Fc2", f_total, "А", "(9-171)"),
            CalculationStep("k_nas", "Коэффициент насыщения", "kнас = FΣ / Fδ", k_nas, "1", "(9-172)"),
            CalculationStep("i_m", "Намагничивающий ток", "Iм = 2,22·FΣ·p/(m1·w1·kоб1)", i_m, "А", "(9-173)"),
            CalculationStep("x_m", "Главное индуктивное сопротивление", "xм = E / Iм", x_m, "Ом", "(9-176)"),
        ]
    )

    res = MagneticResult(
        k_delta1=kd1,
        k_delta2=kd2,
        k_delta=k_delta,
        f_delta_a=f_delta,
        f_z1_a=f_z1,
        f_z2_a=f_z2,
        f_c1_a=f_c1,
        f_c2_a=f_c2,
        f_total_a=f_total,
        k_nas=k_nas,
        i_m_a=i_m,
        i_m_pu=i_m_pu,
        e_v=e_v,
        x_m_ohm=x_m,
        x_m_pu=x_m_pu,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
