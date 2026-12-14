"""§9-11 Maximum torque Mmax/Mn and critical slip s_m (ported from coursework, Goldberg (9-305)–(9-327))."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    CircuitResult,
    DesignChoices,
    DimensionsResult,
    MotorSpec,
    OperatingResult,
    RotorWoundResult,
    StageOutcome,
    StatorResult,
    TorqueResult,
)


def calc_torque(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorWoundResult,
    circuit: CircuitResult,
    operating: OperatingResult,
    choices: DesignChoices,
) -> StageOutcome[TorqueResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    kb1_p = 0.2 + 0.8 * stator.beta1
    kb2_p = 0.2 + 0.8 * rotor.beta2

    # Variable (saturating) slot-tip permeances using ACTUAL wedge heights (fixes FAZA hardcode & b2+2*bsh)
    if stator.slot_kind == "rectangular_open":
        lp1_var = 0.0
    else:
        hk1 = (1.0 if dims.height_mm <= 250 else 3.0) if stator.slot_kind == "trapezoidal_semi_closed" else stator.hk1_mm
        lp1_var = (3.0 * hk1 / (stator.bp1_mm + 2.0 * stator.bsh1_mm) + stator.hsh1_mm / stator.bsh1_mm) * kb1_p
    l1_var = lp1_var + circuit.lambda_d1

    lp2_var = (3.0 * rotor.hk2_mm / (rotor.bp2_mm + 2.0 * rotor.bsh2_mm) + rotor.hsh2_mm / rotor.bsh2_mm) * kb2_p
    l2_var = lp2_var + circuit.lambda_d2

    lam1 = circuit.lambda_p1 + circuit.lambda_d1 + circuit.lambda_l1
    lam2 = circuit.lambda_p2 + circuit.lambda_d2 + circuit.lambda_l2
    x1_p = circuit.x1_circuit_ohm
    x2_pp = circuit.x2_circuit_ohm

    x_var = x1_p * l1_var / lam1 + x2_pp * l2_var / lam2
    x_fixed = x1_p * (lam1 - l1_var) / lam1 + x2_pp * (lam2 - l2_var) / lam2

    # Goldberg (9-321)–(9-327) for semi-closed rotor slots
    u1 = dims.phase_voltage_v
    r1_p = circuit.r1_circuit_ohm
    x_sat = x_fixed + 0.0825 * x_var
    bracket = r1_p * r1_p + x_sat * x_sat + r1_p * x_sat
    i_m2 = u1 / math.sqrt(2.0 * bracket) - (
        1.24e3 * dims.delta_mm * stator.parallel_branches * (r1_p + 2.0 * x_sat) * x_var
        / (2.0 * stator.conductors_per_slot * bracket)
    )
    if i_m2 <= 0.0:
        checks.append(CheckResult(id="MAX_TORQUE_CURRENT", title="Ток максимального момента I''м2", severity=CheckSeverity.FAIL, message="I''м2 <= 0"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    z_m = u1 / i_m2
    # Fixed textbook typo in (9-324): last term is '- r1_p', not '- r1_p**2'
    z_inf = 0.5 * (math.sqrt(r1_p * r1_p + 2.0 * z_m * z_m) - r1_p)
    r_m = z_inf + r1_p
    m_max_ratio = spec.phases * u1 * u1 * (1.0 - operating.nominal.slip) / (2.0 * r_m * spec.p2_kw * 1e3)
    s_crit = circuit.r2_circuit_ohm / z_inf

    checks.append(
        CheckResult(
            id="MAX_TORQUE_MULTIPLE",
            title="Кратность максимального момента Mmax/Mн ≥ 1,6",
            severity=CheckSeverity.PASS if m_max_ratio >= 1.60 else CheckSeverity.FAIL,
            actual=round(m_max_ratio, 2),
            limit=">= 1.60",
            source="(9-326), ГОСТ",
            return_to=("conductors_per_slot", "shaft_height_mm"),
        )
    )

    steps.extend(
        [
            CalculationStep("x_var", "Переменная составляющая рассеяния xпер", "x'1·λ1пер/λ1 + x''2·λ2пер/λ2", x_var, "Ом", "(9-315)"),
            CalculationStep("x_fixed", "Постоянная составляющая рассеяния xпост", "x'1·(1-λ1пер/λ1) + x''2·(1-λ2пер/λ2)", x_fixed, "Ом", "(9-316)"),
            CalculationStep("i_m2", "Ток при максимальном моменте I''м2", "(9-321)", i_m2, "А", "(9-321)"),
            CalculationStep("m_max_ratio", "Кратность максимального момента Mmax/Mн", "m1·U1^2·(1-sн)/(2·Rм·P2)", m_max_ratio, "о.е.", "(9-326)"),
            CalculationStep("s_critical", "Критическое скольжение sм", "r''2 / z∞", s_crit, "о.е.", "(9-327)"),
        ]
    )

    res = TorqueResult(
        lambda_1_var=l1_var,
        lambda_2_var=l2_var,
        x_var_ohm=x_var,
        x_fixed_ohm=x_fixed,
        i_m2_double_prime_a=i_m2,
        z_m_ohm=z_m,
        z_inf_ohm=z_inf,
        r_m_ohm=r_m,
        m_max_ratio=m_max_ratio,
        s_critical=s_crit,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
