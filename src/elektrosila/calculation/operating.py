"""§9-9–9-10 No-load, rated mode, unified load-point solver, and circle diagram geometry."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    CircleDiagramGeometry,
    CircuitResult,
    DesignChoices,
    DimensionsResult,
    LoadPointResult,
    MagneticResult,
    MotorSpec,
    OperatingResult,
    RotorWoundResult,
    StageOutcome,
    StatorResult,
)
from ..reference import steel

_CI_PREFERRED = (
    0.001, 0.002, 0.0025, 0.004, 0.005, 0.008, 0.01, 0.015, 0.02, 0.025, 0.03, 0.04, 0.05, 0.06, 0.08,
    0.1, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.2, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 15.0, 20.0,
)


def _choose_c_i(u1_v: float, xk_ohm: float) -> float:
    if xk_ohm <= 0.0 or u1_v <= 0.0:
        raise ValueError(f"Invalid circle-diagram scale inputs: u1_v={u1_v}, xk_ohm={xk_ohm}")
    lo = u1_v / (300.0 * xk_ohm)
    hi = u1_v / (200.0 * xk_ohm)
    for c in _CI_PREFERRED:
        if lo <= c <= hi:
            return c
    mid = 0.5 * (lo + hi)
    return max(float(f"{mid:.3g}"), 1e-6)


def solve_load_point(
    *,
    load_fraction: float,
    p2_kw: float,
    p2_rated_kw: float,
    eta_preliminary: float,
    u1_v: float,
    phases: int,
    sync_rpm: float,
    circuit: CircuitResult,
    p_cm1_w: float,
    p_steel_w: float,
    p_mech_w: float,
    i_cp_a: float,
) -> LoadPointResult:
    """Single unified Goldberg (9-270а)–(9-298) equivalent-circuit load-point solver."""
    r1_c = circuit.r1_circuit_ohm
    r2_c = circuit.r2_circuit_ohm
    rk = r1_c + r2_c
    xk = circuit.x1_circuit_ohm + circuit.x2_circuit_ohm
    zk = math.hypot(rk, xk)

    # Stray load loss per Goldberg (9-274) and Table 9-24 scales linearly with current P2
    p_d = 0.005 * p2_kw * 1e3 / eta_preliminary
    p2_w = p2_kw * 1e3
    p2_prime = p2_w + p_mech_w + p_d

    a_term = phases * u1_v * u1_v / (2.0 * p2_prime) - rk
    disc = a_term * a_term - zk * zk
    if disc < 0.0:
        raise ValueError(f"Load P2={p2_kw:.2f} kW exceeds equivalent-circuit maximum power (disc={disc:.4g})")
    r_load = a_term + math.sqrt(disc)
    z_load = math.hypot(r_load + rk, xk)
    slip = 1.0 / (1.0 + r_load / r2_c)
    speed_rpm = sync_rpm * (1.0 - slip)

    i_ca = (p_cm1_w + p_steel_w) / (phases * u1_v)
    i2_c = u1_v / z_load
    two_rho1 = 2.0 * circuit.rho1
    i_a1 = i_ca + i2_c * ((r_load + rk) / z_load + (xk / z_load) * two_rho1)
    i_p1 = i_cp_a + i2_c * (xk / z_load - ((r_load + rk) / z_load) * two_rho1)
    i1 = math.hypot(i_a1, i_p1)
    cos_phi = i_a1 / i1

    p_m1 = phases * i1 * i1 * r1_c
    p_m2 = phases * i2_c * i2_c * r2_c
    p_loss = p_m1 + p_m2 + p_steel_w + p_mech_w + p_d
    p1_w = p2_w + p_loss
    eta_pct = (1.0 - p_loss / p1_w) * 100.0 if p1_w > 0 else 0.0

    return LoadPointResult(
        load_fraction=load_fraction,
        p2_kw=p2_kw,
        r_load_ohm=r_load,
        z_load_ohm=z_load,
        slip=slip,
        speed_rpm=speed_rpm,
        i2_circuit_a=i2_c,
        i1_a=i1,
        cos_phi=cos_phi,
        p_m1_w=p_m1,
        p_m2_w=p_m2,
        p_d_w=p_d,
        p_total_loss_w=p_loss,
        p1_w=p1_w,
        eta_pct=eta_pct,
    )


def calc_operating(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorWoundResult,
    mag: MagneticResult,
    circuit: CircuitResult,
    choices: DesignChoices,
) -> StageOutcome[OperatingResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    u1 = dims.phase_voltage_v
    m1 = spec.phases
    i_cp = u1 / (mag.x_m_ohm * (1.0 + circuit.tau1))
    p_cm1 = m1 * i_cp * i_cp * circuit.r1_circuit_ohm

    # Stator iron losses (9-250)/(9-251), (9-254)/(9-255), (9-260)–(9-262)
    p_spec = steel.steel_iron_loss_coeff(dims.steel_grade)
    l1_steel = dims.l1_steel_mm if dims.l1_steel_mm > 0.0 else dims.l1_mm
    if stator.slot_kind == "trapezoidal_semi_closed":
        bz1_cp = stator.bz1_min_mm
    else:
        t1_max = math.pi * (dims.d1_mm + 2.0 * stator.hp1_mm) / dims.z1
        bz1_max = t1_max - stator.bp1_mm
        bz1_cp = 0.5 * (stator.bz1_min_mm + bz1_max)
    b_z1_cp = stator.t1_mm * stator.b_delta_t * (dims.l1_mm / l1_steel) / (bz1_cp * dims.kc)
    m_z1 = 7.8 * dims.z1 * bz1_cp * stator.hp1_mm * l1_steel * dims.kc * 1e-6
    p_z1 = p_spec * b_z1_cp * b_z1_cp * m_z1
    m_c1 = 7.8 * math.pi * (dims.dn1_mm - stator.hc1_mm) * stator.hc1_mm * l1_steel * dims.kc * 1e-6
    p_c1 = p_spec * stator.b_c1_t * stator.b_c1_t * m_c1
    # Note: (9-262) uses sqrt(t1/10) * |k_delta - 1| == sqrt(t1/10 * (k_delta-1)^2) in Goldberg
    p_steel = p_z1 * (1.0 + 2.0 * math.sqrt(stator.t1_mm / 10.0) * abs(mag.k_delta - 1.0)) + p_c1

    # Mechanical & ventilation loss (9-263): IP23/IC01 without radial ducts
    k_mx = float(choices.k_mx) if choices.k_mx is not None else (6.5 if dims.poles >= 4 else 8.0)
    p_mech = k_mx * (dims.sync_rpm / 1000.0) ** 2 * (dims.d1_mm / 100.0) ** 3

    i_0a = (p_cm1 + p_steel + p_mech) / (m1 * u1)
    i_0 = math.hypot(i_0a, i_cp)
    cos_phi_0 = i_0a / i_0

    try:
        nominal = solve_load_point(
            load_fraction=1.0,
            p2_kw=spec.p2_kw,
            p2_rated_kw=spec.p2_kw,
            eta_preliminary=dims.eta_preliminary,
            u1_v=u1,
            phases=m1,
            sync_rpm=dims.sync_rpm,
            circuit=circuit,
            p_cm1_w=p_cm1,
            p_steel_w=p_steel,
            p_mech_w=p_mech,
            i_cp_a=i_cp,
        )
    except ValueError as exc:
        checks.append(
            CheckResult(
                id="NOMINAL_LOAD_SOLVABLE",
                title="Разрешимость номинального режима (9-270а)",
                severity=CheckSeverity.FAIL,
                message=str(exc),
                source="(9-270а)",
                return_to=("conductors_per_slot", "shaft_height_mm"),
            )
        )
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    # Loaded-speed check properly wired into checks (fixes FAZA nominal.py:157-159 / 192-197 bug!)
    if spec.speed_kind == "nominal_loaded":
        expected_slip = (dims.sync_rpm - spec.speed_rpm) / dims.sync_rpm
        rel_diff = abs(nominal.slip - expected_slip) / max(abs(expected_slip), 1e-9)
        checks.append(
            CheckResult(
                id="INPUT_NOMINAL_SPEED_VS_CALCULATED",
                title="Соответствие заданной номинальной скорости расчётному скольжению",
                severity=CheckSeverity.PASS if rel_diff <= 0.15 else CheckSeverity.FAIL,
                actual=round(nominal.speed_rpm, 1),
                limit=f"{spec.speed_rpm:.1f} об/мин (s={expected_slip:.4f}, допуск ±15% по s)",
                message="" if rel_diff <= 0.15 else f"Расчётная скорость {nominal.speed_rpm:.1f} об/мин не совпадает с заданной {spec.speed_rpm:.1f} об/мин",
                source="(9-278)",
                return_to=("rotor_bar_id", "conductors_per_slot", "shaft_height_mm"),
            )
        )

    # Refined currents, densities, and re-check of refined A1*J1 (fixes Astra finding #4)
    a1_act = 10.0 * nominal.i1_a * stator.conductors_per_slot / (stator.parallel_branches * stator.t1_mm)
    j1_act = nominal.i1_a / (stator.elementary_wires * stator.wire_area_mm2 * stator.parallel_branches)
    a1_j1_act = a1_act * j1_act
    a2_act = a1_act * nominal.i2_circuit_a * (1.0 + circuit.tau1) * stator.k_ob1 / (nominal.i1_a * rotor.k_ob2)
    i2_act = nominal.i2_circuit_a * stator.turns_per_phase * stator.k_ob1 * (1.0 + circuit.tau1) / (rotor.turns_per_phase * rotor.k_ob2)
    j2_act = i2_act / (rotor.bar_area_mm2 * rotor.parallel_branches)

    checks.append(
        CheckResult(
            id="A1J1_REFINED",
            title="Уточнённая тепловая нагрузка A1·J1 в номинальном режиме",
            severity=CheckSeverity.PASS if a1_j1_act <= 1.15 * stator.a1_j1_limit else CheckSeverity.WARNING,
            actual=round(a1_j1_act, 1),
            limit=f"<= {1.15 * stator.a1_j1_limit:.1f}",
            source="(9-285), (9-39), рис. 9-8",
            return_to=("stator_wire_id", "shaft_height_mm"),
        )
    )

    # Five working characteristic points (Table 9-24)
    working_pts: list[LoadPointResult] = []
    for frac in (0.25, 0.50, 0.75, 1.00, 1.25):
        try:
            working_pts.append(
                solve_load_point(
                    load_fraction=frac,
                    p2_kw=frac * spec.p2_kw,
                    p2_rated_kw=spec.p2_kw,
                    eta_preliminary=dims.eta_preliminary,
                    u1_v=u1,
                    phases=m1,
                    sync_rpm=dims.sync_rpm,
                    circuit=circuit,
                    p_cm1_w=p_cm1,
                    p_steel_w=p_steel,
                    p_mech_w=p_mech,
                    i_cp_a=i_cp,
                )
            )
        except ValueError:
            pass

    if len(working_pts) == 5:
        slips = [pt.slip for pt in working_pts]
        checks.append(
            CheckResult(
                id="WORKING_CURVE_SLIP_ORDER",
                title="Монотонность скольжения по рабочим характеристикам",
                severity=CheckSeverity.PASS if slips == sorted(slips) else CheckSeverity.FAIL,
                actual=[round(s, 4) for s in slips],
                limit="строго возрастает с нагрузкой",
                source="§9-10",
            )
        )

    # Circle diagram geometry (9-301)–(9-303)
    rk = circuit.r1_circuit_ohm + circuit.r2_circuit_ohm
    xk = circuit.x1_circuit_ohm + circuit.x2_circuit_ohm
    c_i = _choose_c_i(u1, xk)
    d_circle = u1 / (c_i * xk)
    c_p = m1 * u1 * c_i  # W/mm (matches CircleDiagramGeometry.c_p_w_per_mm contract)
    i_ca = (p_cm1 + p_steel) / (m1 * u1)
    circle = CircleDiagramGeometry(
        c_i_a_per_mm=c_i,
        d_circle_mm=d_circle,
        c_p_w_per_mm=c_p,
        i_cp_mm=i_cp / c_i,
        i_ca_mm=i_ca / c_i,
        bc_mm=2.0 * circuit.rho1 * 100.0,
        be_mm=circuit.r1_circuit_ohm * 100.0 / xk,
        bf_mm=rk * 100.0 / xk,
    )

    steps.extend(
        [
            CalculationStep("p_steel", "Потери в стали PсΣ", "Pз1[1+2√(t1/10)|kδ-1|]+Pc1", p_steel, "Вт", "(9-262)"),
            CalculationStep("p_mech", "Механические потери Pмх", "kмх·(n1/1000)^2·(D1/100)^3", p_mech, "Вт", "(9-263)"),
            CalculationStep("i_0", "Ток холостого хода I0", "√(I0a^2 + Iс.р^2)", i_0, "А", "(9-268)"),
            CalculationStep("s_n", "Номинальное скольжение sн", "1/(1 + Rн/r''2)", nominal.slip, "о.е.", "(9-278)"),
            CalculationStep("i1_nom", "Номинальный ток статора I1", "√(Ia1^2 + Ip1^2)", nominal.i1_a, "А", "(9-283)"),
            CalculationStep("cos_phi", "Номинальный cos φ", "Ia1 / I1", nominal.cos_phi, "1", "(9-284)"),
            CalculationStep("eta", "Номинальный КПД η", "(1 - PΣ/P1)·100", nominal.eta_pct, "%", "(9-298)"),
            CalculationStep("i2_act", "Номинальный ток ротора I2", "I''2·w1·kоб1·(1+τ1)/(w2·kоб2)", i2_act, "А", "(9-292)"),
        ]
    )

    res = OperatingResult(
        p_cm1_w=p_cm1,
        p_z1_w=p_z1,
        p_c1_w=p_c1,
        p_steel_w=p_steel,
        p_mech_w=p_mech,
        i_0a_a=i_0a,
        i_0_a=i_0,
        cos_phi_0=cos_phi_0,
        nominal=nominal,
        i2_actual_a=i2_act,
        a1_actual_a_cm=a1_act,
        j1_actual_a_mm2=j1_act,
        a1_j1_actual=a1_j1_act,
        a2_actual_a_cm=a2_act,
        j2_actual_a_mm2=j2_act,
        working_points=tuple(working_pts),
        circle=circle,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
