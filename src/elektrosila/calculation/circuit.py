"""§9-8 Stator & wound-rotor resistances, leakage reactances, and L-equivalent circuit."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    CircuitResult,
    DesignChoices,
    DimensionsResult,
    MagneticResult,
    MotorSpec,
    RotorWoundResult,
    StageOutcome,
    StatorResult,
)
from ..reference import curves

# Table 9-23: differential leakage factor k_d1 for two-layer wound-rotor stator
_KD1_WOUND: dict[float, float] = {
    2.0: 0.0235,
    2.5: 0.0180,
    3.0: 0.0111,
    4.0: 0.0062,
    5.0: 0.0043,
    6.0: 0.0030,
    8.0: 0.0021,
}


def _kd1_table_9_23(q1: float) -> float:
    if q1 in _KD1_WOUND:
        return _KD1_WOUND[q1]
    keys = sorted(_KD1_WOUND)
    for lo, hi in zip(keys, keys[1:]):
        if lo < q1 < hi:
            return _KD1_WOUND[lo] + (q1 - lo) * (_KD1_WOUND[hi] - _KD1_WOUND[lo]) / (hi - lo)
    raise ValueError(f"Table 9-23 k_d1 unsupported for q1={q1}")


def calc_circuit(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorWoundResult,
    mag: MagneticResult,
    choices: DesignChoices,
) -> StageOutcome[CircuitResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    p = dims.poles / 2.0
    u1 = dims.phase_voltage_v
    i1_p = dims.i1_preliminary_a
    rho_cu_20 = 57.0  # S/m*mm2*1e-3

    # Stator resistance (9-178)–(9-179)
    r1 = stator.turns_per_phase * stator.l_avg1_mm / (rho_cu_20 * stator.parallel_branches * stator.elementary_wires * stator.wire_area_mm2 * 1e3)
    r1_pu = r1 * i1_p / u1

    # Stator leakage permeance (9-181)–(9-193) using ACTUAL wedge_height_mm (fixes FAZA hardcode)
    kb1 = 0.4 + 0.6 * stator.beta1
    kb1_p = 0.2 + 0.8 * stator.beta1
    h = dims.height_mm

    if stator.slot_kind == "trapezoidal_semi_closed":
        hk1 = 1.0 if h <= 250 else 3.0
        h2s, h4s, h3s = 0.6, 0.4, 0.0
        h1s = stator.hp1_mm - stator.hsh1_mm - hk1 - h2s - h4s
        b_avg = 0.5 * (stator.bp1_mm + (stator.bp1_outer_mm or stator.bp1_mm))
        lambda_p1 = (
            h1s / (3.0 * b_avg) * kb1
            + (3.0 * hk1 / (stator.bp1_mm + 2.0 * stator.bsh1_mm) + stator.hsh1_mm / stator.bsh1_mm + h2s / stator.bp1_mm) * kb1_p
        )
    else:
        hk1 = stator.hk1_mm
        h2s, h4s = (1.9, 1.0) if h <= 355 else (2.55, 5.0)
        h3s = h4s
        h1s = stator.hp1_mm - stator.hsh1_mm - hk1 - h2s - h4s
        if h1s <= 0:
            checks.append(CheckResult(id="STATOR_SLOT_H1", title="Высота активной части паза статора h1", severity=CheckSeverity.FAIL, message=f"h1={h1s:.2f} <= 0"))
            return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))
        if stator.slot_kind == "rectangular_open":
            lambda_p1 = h3s / (4.0 * stator.bp1_mm) + (h1s - h3s) / (3.0 * stator.bp1_mm) * kb1 + ((hk1 + stator.hsh1_mm + h2s) / stator.bp1_mm) * kb1_p
        else:
            lambda_p1 = (
                h3s / (4.0 * stator.bp1_mm)
                + (h1s - h3s) / (3.0 * stator.bp1_mm) * kb1
                + (3.0 * hk1 / (stator.bp1_mm + 2.0 * stator.bsh1_mm) + stator.hsh1_mm / stator.bsh1_mm + h2s / stator.bp1_mm) * kb1_p
            )

    kd1 = float(choices.k_d1) if choices.k_d1 is not None else _kd1_table_9_23(dims.q1)
    ksh1 = 1.0 - 0.033 * stator.bsh1_mm**2 / (stator.t1_min_mm * dims.delta_mm)
    lambda_d1 = 0.9 * (stator.t1_min_mm * stator.k_ob1) ** 2 * ksh1 * kd1 / (dims.delta_mm * mag.k_delta)
    tau1_mm = math.pi * dims.d1_mm / (2.0 * p)
    lambda_l1 = 0.34 * dims.q1 / dims.l1_mm * (stator.l_end1_mm - 0.64 * stator.beta1 * tau1_mm)
    lambda_1 = lambda_p1 + lambda_d1 + lambda_l1
    x1 = 1.58 * spec.frequency_hz * dims.l1_mm * stator.turns_per_phase**2 * lambda_1 / (p * dims.q1 * 1e8)
    x1_pu = x1 * i1_p / u1

    # Rotor resistance & leakage (9-233)–(9-243) using ACTUAL hk2_mm
    r2 = rotor.turns_per_phase * rotor.l_avg2_mm / (rho_cu_20 * rotor.bar_area_mm2 * rotor.parallel_branches * 1e3)
    k_pr = (stator.turns_per_phase * stator.k_ob1 / (rotor.turns_per_phase * rotor.k_ob2)) ** 2
    r2_prime = k_pr * r2
    r2_prime_pu = r2_prime * i1_p / u1

    kb2 = 0.4 + 0.6 * rotor.beta2
    kb2_p = 0.2 + 0.8 * rotor.beta2
    h2r, h3r, h4r = (1.1, 1.6, 1.6) if rotor.ring_voltage_v <= 750.0 else (1.5, 2.0, 2.0)
    h1r = rotor.hp2_mm - rotor.hsh2_mm - rotor.hk2_mm - h2r - h4r
    if h1r <= 0:
        checks.append(CheckResult(id="ROTOR_SLOT_H1", title="Высота активной части паза ротора h1", severity=CheckSeverity.FAIL, message=f"h1r={h1r:.2f} <= 0"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    lambda_p2 = (
        h3r / (4.0 * rotor.bp2_mm)
        + (h1r - h3r) / (3.0 * rotor.bp2_mm) * kb2
        + (h2r / rotor.bp2_mm + 3.0 * rotor.hk2_mm / (rotor.bp2_mm + 2.0 * rotor.bsh2_mm) + rotor.hsh2_mm / rotor.bsh2_mm) * kb2_p
    )
    ksh2 = 1.0 - 0.033 * rotor.bsh2_mm**2 / (rotor.t2_mm * dims.delta_mm)
    try:
        kd2 = float(choices.k_d2) if choices.k_d2 is not None else curves.evaluate_kd2(dims.q2).value
    except ValueError as exc:
        checks.append(CheckResult(id="KD2_DOMAIN", title="Коэффициент дифференциального рассеяния ротора kд2", severity=CheckSeverity.UNSUPPORTED, message=str(exc)))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    lambda_d2 = 0.9 * rotor.t2_mm * (dims.q2 * rotor.k_ob2) ** 2 * ksh2 * kd2 / (dims.delta_mm * mag.k_delta)
    tau2_mm = math.pi * dims.dn2_mm / (2.0 * p)
    lambda_l2 = 0.34 * dims.q2 / dims.l2_mm * (rotor.l_end2_mm - 0.64 * rotor.beta2 * tau2_mm)
    lambda_2 = lambda_p2 + lambda_d2 + lambda_l2
    x2 = 1.58 * spec.frequency_hz * dims.l2_mm * rotor.turns_per_phase**2 * lambda_2 / (p * dims.q2 * 1e8)
    x2_prime = k_pr * x2
    x2_prime_pu = x2_prime * i1_p / u1
    ratio_x = x1 / x2_prime

    checks.append(
        CheckResult(
            id="X1_X2_RECOMMENDED_RANGE",
            title="Соотношение индуктивных сопротивлений x1/x'2 ∈ [0,7; 1,0]",
            severity=CheckSeverity.PASS if 0.70 <= ratio_x <= 1.05 else CheckSeverity.WARNING,
            actual=round(ratio_x, 3),
            limit="0.70..1.00 (рекомендация)",
            source="(9-215)",
            return_to=("rotor_bar_id", "stator_wire_id"),
        )
    )

    # Transformed L-equivalent circuit (9-244)–(9-247)
    m_t = choices.m_t
    tau1 = x1 / mag.x_m_ohm
    rho1 = r1 * m_t / (x1 + mag.x_m_ohm)
    r1_c = m_t * r1
    x1_c = x1 * (1.0 + tau1)
    r2_c = m_t * r2_prime * (1.0 + tau1) ** 2 * (1.0 + rho1 * rho1)
    x2_c = x2_prime * (1.0 + tau1) ** 2

    if mag.k_nas >= 1.70 and tau1 >= 0.05:
        checks.append(
            CheckResult(
                id="MAGNETIC_RECALC_9_248",
                title="Условие пересчёта магнитной цепи (9-248)",
                severity=CheckSeverity.WARNING,
                actual=f"kнас={mag.k_nas:.2f}, τ1={tau1:.3f}",
                limit="kнас < 1.7 или τ1 < 0.05",
                message="Рекомендуется уточнить магнитную цепь по (9-248)",
                source="(9-248)",
            )
        )

    steps.extend(
        [
            CalculationStep("r1", "Активное сопротивление статора (20 °C)", "r1 = w1·lср1/(57·a1·c·S·10^3)", r1, "Ом", "(9-178)"),
            CalculationStep("x1", "Индуктивное сопротивление статора", "x1 = 1,58·f1·l1·w1^2·λ1/(p·q1·10^8)", x1, "Ом", "(9-193)"),
            CalculationStep("r2_prime", "Приведённое сопротивление ротора (20 °C)", "r'2 = kпр·r2", r2_prime, "Ом", "(9-235)"),
            CalculationStep("x2_prime", "Приведённое индуктивное сопротивление ротора", "x'2 = kпр·x2", x2_prime, "Ом", "(9-243)"),
            CalculationStep("tau1", "Коэффициент рассеяния статора τ1", "τ1 = x1 / xм", tau1, "1", "(9-244)"),
            CalculationStep("r1_circuit", "Сопротивление статора схемы замещения", "r'1 = mт·r1", r1_c, "Ом", "(9-247)"),
            CalculationStep("r2_circuit", "Сопротивление ротора схемы замещения", "r''2 = mт·r'2·(1+τ1)^2·(1+ρ1^2)", r2_c, "Ом", "(9-247)"),
        ]
    )

    res = CircuitResult(
        r1_20_ohm=r1,
        r1_pu=r1_pu,
        lambda_p1=lambda_p1,
        lambda_d1=lambda_d1,
        lambda_l1=lambda_l1,
        x1_ohm=x1,
        x1_pu=x1_pu,
        r2_20_ohm=r2,
        k_pr=k_pr,
        r2_prime_20_ohm=r2_prime,
        r2_prime_pu=r2_prime_pu,
        lambda_p2=lambda_p2,
        lambda_d2=lambda_d2,
        lambda_l2=lambda_l2,
        x2_ohm=x2,
        x2_prime_ohm=x2_prime,
        x2_prime_pu=x2_prime_pu,
        x1_to_x2_prime=ratio_x,
        tau1=tau1,
        rho1=rho1,
        r1_circuit_ohm=r1_c,
        x1_circuit_ohm=x1_c,
        r2_circuit_ohm=r2_c,
        x2_circuit_ohm=x2_c,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
