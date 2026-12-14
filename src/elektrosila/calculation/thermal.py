"""§9-13 Stator & wound-rotor thermal and ventilation calculation (Goldberg (9-378)–(9-414), §5-6)."""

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
    ThermalResult,
)
from ..reference import curves

_CLASS_LIMIT_C = {"B": 130.0, "F": 155.0, "H": 180.0}

# Table 9-25: fraction of stator core/slot heat going into internal air for IP23/IC01
_TABLE_9_25_K_AIR = {4: 0.80, 6: 0.77, 8: 0.75, 10: 0.73, 12: 0.73}


def _select_heat_transfer(
    dims: DimensionsResult,
    v2: float,
    choices: DesignChoices,
) -> tuple[float, float, float, list[CheckResult]]:
    """Resolve (alpha1, alpha_v, alpha2) in W/(mm^2*K) without clamping/extrapolation."""
    dn1, poles = dims.dn1_mm, dims.poles
    extra_checks: list[CheckResult] = []

    if choices.thermal_alpha1_override is not None:
        a1 = float(choices.thermal_alpha1_override)
    else:
        # Fig. 9-24д: Dn1<=500 -> e_1; 500<Dn1<=700 & 2p<=8 -> e_2; 2p>=10 or Dn1>700 -> e_3
        if dn1 <= 500.0:
            cid1 = "9-24_e_1"
        elif dn1 <= 700.0 and poles in (4, 6, 8):
            cid1 = "9-24_e_2"
        else:
            cid1 = "9-24_e_3"
        a1 = curves.evaluate_curve(cid1, v2).value

    if choices.thermal_alphav_override is not None:
        av = float(choices.thermal_alphav_override)
    else:
        cidv = "9-25_e_1" if dn1 <= 500.0 else "9-25_e_2"
        av = curves.evaluate_curve(cidv, v2).value

    if choices.thermal_alpha2_override is not None:
        a2 = float(choices.thermal_alpha2_override)
    else:
        cid2 = (
            "9-27_c_p4"
            if poles == 4
            else ("9-27_c_p6" if poles == 6 else ("9-27_c_p8-10" if poles in (8, 10) else "9-27_c_p12"))
        )
        a2 = curves.evaluate_curve(cid2, v2, allow_branch_review=True).value
        extra_checks.append(
            CheckResult(
                id="THERMAL_ROTOR_CURVE_PROVISIONAL",
                title="Привязка тепловой кривой ротора (рис. 9-27в)",
                severity=CheckSeverity.WARNING,
                actual=cid2,
                limit="предварительная оцифровка ветви",
                message=f"Использована ветвь {cid2} со статусом предварительной привязки",
                source="рис. 9-27в",
            )
        )

    return a1, av, a2, extra_checks


def calc_thermal(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorWoundResult,
    circuit: CircuitResult,
    operating: OperatingResult,
    choices: DesignChoices,
) -> StageOutcome[ThermalResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    m1 = spec.phases
    m_tp = choices.m_t_prime
    k_air = float(choices.thermal_k_air) if choices.thermal_k_air is not None else _TABLE_9_25_K_AIR.get(dims.poles, 0.77)
    lam_eq = choices.thermal_lambda_eq
    iso_factor = choices.insulation_one_sided_factor

    i1 = operating.nominal.i1_a
    i2_pp = operating.nominal.i2_circuit_a
    p_m1_hot = m1 * i1 * i1 * m_tp * circuit.r1_20_ohm
    p_m2_hot = m1 * i2_pp * i2_pp * m_tp * circuit.r2_prime_20_ohm

    sp1 = math.pi * dims.d1_mm * dims.l1_mm
    pi1 = 2.0 * (stator.hp1_mm + stator.bp1_mm)
    sip1 = dims.z1 * pi1 * dims.l1_mm
    sl1 = 4.0 * math.pi * dims.d1_mm * stator.l_turn1_mm
    s_mash = math.pi * dims.dn1_mm * (dims.l1_mm + 2.0 * stator.l_turn1_mm)

    slot_share1 = 2.0 * dims.l1_mm / stator.l_avg1_mm
    end_share1 = 2.0 * stator.l_end1_mm / stator.l_avg1_mm
    pp1 = k_air * (p_m1_hot * slot_share1 + operating.p_steel_w) / sp1
    pip1 = (p_m1_hot * slot_share1) / sip1
    pl1 = (p_m1_hot * end_share1) / sl1

    v2 = math.pi * dims.dn2_mm * dims.sync_rpm / 60000.0
    try:
        a1, av, a2, curve_warnings = _select_heat_transfer(dims, v2, choices)
    except ValueError as exc:
        checks.append(
            CheckResult(
                id="THERMAL_CURVE_DOMAIN",
                title="Область оцифрованных тепловых кривых (рис. 9-24, 9-25, 9-27)",
                severity=CheckSeverity.UNSUPPORTED,
                actual=round(v2, 3),
                message=f"v2={v2:.3f} м/с вне подтверждённой области кривой: {exc}",
                source="рис. 9-24д, 9-25д, 9-27в",
            )
        )
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))
    checks.extend(curve_warnings)

    dtp1 = pp1 / a1
    bi1 = (
        max(0.2, (stator.bp1_mm - stator.width_conductors * stator.wire_b_mm) * iso_factor)
        if stator.slot_kind != "trapezoidal_semi_closed"
        else stator.bi1_two_sides_mm * iso_factor
    )
    dtip1 = pip1 * bi1 / lam_eq
    dtl1 = pl1 / a1
    bil1 = 0.6 * iso_factor
    dtil1 = pl1 * bil1 / lam_eq
    dt1_p = (dtp1 + dtip1) * slot_share1 + (dtl1 + dtil1) * end_share1

    p_sigma_hot = (
        k_air * (p_m1_hot * slot_share1 + operating.p_steel_w)
        + p_m1_hot * end_share1
        + p_m2_hot
        + operating.p_mech_w
        + operating.nominal.p_d_w
    )
    dt_air = p_sigma_hot / (s_mash * av)
    dt1 = dt1_p + dt_air
    t_stator = choices.t_env_c + dt1

    sp2 = math.pi * dims.dn2_mm * dims.l2_mm
    pi2 = 2.0 * (rotor.hp2_mm + rotor.bp2_mm)
    sip2 = dims.z2 * pi2 * dims.l2_mm
    sl2 = 4.0 * math.pi * dims.dn2_mm * rotor.l_turn2_mm

    slot_share2 = 2.0 * dims.l2_mm / rotor.l_avg2_mm
    end_share2 = 2.0 * rotor.l_end2_mm / rotor.l_avg2_mm
    pp2 = (p_m2_hot * slot_share2) / sp2
    pip2 = (p_m2_hot * slot_share2) / sip2
    pl2 = (p_m2_hot * end_share2) / sl2

    dtp2 = pp2 / a2
    bi2 = rotor.bi2_two_sides_mm * iso_factor
    dtip2 = pip2 * bi2 / lam_eq
    dtl2 = pl2 / a2
    bil2 = 1.0 * iso_factor
    dtil2 = pl2 * bil2 / lam_eq
    dt2_p = (dtp2 + dtip2) * slot_share2 + (dtl2 + dtil2) * end_share2
    dt2 = dt2_p + dt_air
    t_rotor = choices.t_env_c + dt2

    class_limit = _CLASS_LIMIT_C.get(spec.insulation_class, 155.0)
    t_max_actual = max(t_stator, t_rotor)
    checks.append(
        CheckResult(
            id="THERMAL_CLASS_LIMIT",
            title=f"Предельная температура обмоток класса {spec.insulation_class} ≤ {class_limit:.0f} °C",
            severity=CheckSeverity.PASS if t_max_actual <= class_limit else CheckSeverity.FAIL,
            actual={"stator_c": round(t_stator, 1), "rotor_c": round(t_rotor, 1)},
            limit=f"<= {class_limit:.0f} °C (Tокр={choices.t_env_c:.0f} °C)",
            message="" if t_max_actual <= class_limit else f"Перегрев: статор {t_stator:.1f} °C, ротор {t_rotor:.1f} °C > {class_limit:.0f} °C",
            source="(9-400), (9-414), §5-1",
            return_to=("stator_wire_id", "rotor_bar_id", "shaft_height_mm"),
        )
    )

    v_air_req = p_sigma_hot / (1100.0 * 2.0 * dt_air)
    k1_vent = 3.5 * (dims.sync_rpm / 1000.0) ** 0.75
    v_air_act = k1_vent * (dims.dn2_mm / 100.0) ** 2 * 1e-2
    h_vent = 7.85 * (dims.sync_rpm / 1000.0) ** 2 * (dims.dn2_mm / 100.0) ** 2

    checks.append(
        CheckResult(
            id="VENTILATION_FLOW",
            title="Расход охлаждающего воздуха V'в ≥ Vв",
            severity=CheckSeverity.PASS if v_air_act >= v_air_req else CheckSeverity.WARNING,
            actual=round(v_air_act, 3),
            limit=f">= {v_air_req:.3f} м³/с",
            source="(5-28), (5-39)",
        )
    )

    steps.extend(
        [
            CalculationStep("v2", "Окружная скорость ротора v2", "π·Dн2·n1/60000", v2, "м/с", "(9-389)"),
            CalculationStep("dt_air", "Подогрев внутреннего воздуха Δtв", "P'Σ/(Sмаш·αв)", dt_air, "°C", "(9-399)"),
            CalculationStep("stator_temp_c", "Температура обмотки статора", "Tокр + Δt1", t_stator, "°C", "(9-400)"),
            CalculationStep("rotor_temp_c", "Температура обмотки ротора", "Tокр + Δt2", t_rotor, "°C", "(9-414)"),
            CalculationStep("air_flow", "Расход воздуха Vв / V'в", "(5-28), (5-39)", f"{v_air_req:.2f} / {v_air_act:.2f}", "м³/с", "(5-28), (5-39)"),
        ]
    )

    res = ThermalResult(
        p_m1_hot_w=p_m1_hot,
        p_m2_hot_w=p_m2_hot,
        v2_m_s=v2,
        dt_air_c=dt_air,
        dt_stator_over_air_c=dt1_p,
        dt_stator_c=dt1,
        stator_temp_c=t_stator,
        dt_rotor_over_air_c=dt2_p,
        dt_rotor_c=dt2,
        rotor_temp_c=t_rotor,
        class_limit_c=class_limit,
        air_flow_required_m3_s=v_air_req,
        air_flow_actual_m3_s=v_air_act,
        air_head_pa=h_vent,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
