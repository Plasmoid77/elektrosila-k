"""ADKZ (squirrel-cage induction motor, IP44/IC0141, 4-pole, h=56..132 mm) stages (§9-2 – §9-14)."""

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
    MechanicalResult,
    MotorGeometry,
    MotorSpec,
    OperatingResult,
    RotorCageResult,
    SlotGeometry,
    StageOutcome,
    StartingResult,
    StatorResult,
    ThermalResult,
    TorqueResult,
)
from ..reference import catalog, curves, steel
from .dimensions import _round_core_length, _validate_physical_choices
from .magnetic import trapezoidal_tooth_kz
from .operating import _choose_c_i, solve_load_point
from .stator import _yoke_slot_balance_check

_CLASS_A_FACTOR = {"B": 0.86, "F": 1.0}
_CLASS_AJ_FACTOR = {"B": 0.75, "F": 1.0}
_CLASS_LIMIT_C = {"B": 130.0, "F": 155.0}
_KD1_SINGLE_LAYER = {2: 0.0285, 3: 0.0141, 4: 0.0082, 5: 0.0054}

# Table 9-22: damping factor k_p1 for skewed squirrel-cage slots
_TABLE_9_22_KP1: dict[int, tuple[tuple[float, float], ...]] = {
    2: ((10.0, 0.99), (15.0, 0.95), (20.0, 0.92)),
    3: ((10.0, 0.98), (15.0, 0.93), (20.0, 0.88), (25.0, 0.85)),
    4: ((10.0, 0.98), (15.0, 0.92), (20.0, 0.87), (25.0, 0.84)),
}


def _damping_kp1(q1: int, z2_per_p: float) -> float:
    nodes = _TABLE_9_22_KP1.get(q1)
    if not nodes:
        raise ValueError(f"Table 9-22 k_p1 unsupported for q1={q1}")
    for (x0, y0), (x1, y1) in zip(nodes, nodes[1:]):
        if x0 - 1e-9 <= z2_per_p <= x1 + 1e-9:
            return y0 + (y1 - y0) * (z2_per_p - x0) / (x1 - x0)
    raise ValueError(f"Table 9-22 k_p1: z2/p={z2_per_p:g} outside tabulated range for q1={q1}")


def _effective_cage_mt(spec: MotorSpec, choices: DesignChoices) -> float:
    """Reference temperature factor m_t: 1.22 (75 C) for class B, 1.38 (115 C) for class F."""
    if spec.insulation_class == "B" and abs(choices.m_t - 1.38) < 1e-9:
        return 1.22
    return choices.m_t


def calc_dimensions_cage(spec: MotorSpec, choices: DesignChoices) -> StageOutcome[DimensionsResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def fail_out(cid: str, title: str, msg: str, severity: CheckSeverity = CheckSeverity.UNSUPPORTED) -> StageOutcome[DimensionsResult]:
        checks.append(CheckResult(id=cid, title=title, severity=severity, message=msg))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    if not (math.isfinite(spec.p2_kw) and math.isfinite(spec.speed_rpm) and math.isfinite(spec.voltage_v)):
        return fail_out("INPUT_FINITE", "Конечные исходные данные", "P2, скорость и напряжение должны быть конечными числами", CheckSeverity.ERROR)
    if spec.p2_kw <= 0 or spec.speed_rpm <= 0 or spec.voltage_v <= 0:
        return fail_out("INPUT_POSITIVE", "Положительные исходные данные", "P2, скорость и напряжение должны быть > 0", CheckSeverity.ERROR)
    phys_err = _validate_physical_choices(choices)
    if phys_err is not None:
        return fail_out("CHOICE_PHYSICAL_VALIDITY", "Физическая допустимость переопределений", phys_err, CheckSeverity.ERROR)
    if spec.phases != 3:
        return fail_out("PHASES_3", "Число фаз", "Поддерживается только трёхфазная обмотка (m1 = 3)")
    if abs(spec.frequency_hz - 50.0) > 1e-9:
        return fail_out("FREQUENCY_50HZ", "Частота сети", f"Методика гл. 9 ограничена 50 Гц (задано {spec.frequency_hz} Гц)")
    if choices.stator_layers is not None and choices.stator_layers != 1:
        return fail_out("STATOR_LAYERS_ADKZ", "Число слоёв обмотки статора АДКЗ", f"Ветвь АДКЗ поддерживает только однослойную обмотку (задано {choices.stator_layers})")
    if choices.radial_ducts_count > 0:
        return fail_out("RADIAL_VENTILATION_NEEDED", "Радиальные вентиляционные каналы", f"Задано radial_ducts_count={choices.radial_ducts_count}: радиальные каналы для АДКЗ h≤132 мм не поддерживаются")
    if (spec.ip, spec.cooling) != ("IP44", "IC0141"):
        return fail_out("PROFILE_ADKZ", "Профиль АДКЗ", f"Ветвь АДКЗ поддерживает IP44 / IC0141 (получено {spec.ip}/{spec.cooling})")
    if spec.insulation_class not in _CLASS_A_FACTOR:
        return fail_out("INSULATION_CLASS_ADKZ", "Класс изоляции АДКЗ", f"Поддерживаются классы B и F (получено {spec.insulation_class})")
    if spec.connection not in ("delta", "star"):
        return fail_out("CONNECTION", "Схема соединения", "Допустимы только 'delta' или 'star'", CheckSeverity.ERROR)
    if spec.speed_kind not in ("synchronous", "nominal_loaded"):
        return fail_out("SPEED_KIND", "Тип скорости", "speed_kind должен быть 'synchronous' или 'nominal_loaded'", CheckSeverity.ERROR)

    poles = spec.poles
    if poles is None:
        if spec.speed_kind == "nominal_loaded":
            return fail_out("POLES_REQUIRED", "Число полюсов", "При задании номинальной скорости укажите poles (2p)", CheckSeverity.ERROR)
        p_raw = 120.0 * spec.frequency_hz / spec.speed_rpm
        if abs(p_raw - round(p_raw)) > 1e-9 or int(round(p_raw)) != 4:
            return fail_out("POLES_ADKZ", "Число полюсов АДКЗ", f"Реализована 4-полюсная ветвь АДКЗ (n_s=1500 об/мин), получено {spec.speed_rpm}")
        poles = 4
    if poles != 4:
        return fail_out("POLES_ADKZ", "Число полюсов АДКЗ", f"В текущей ветви АДКЗ поддержано 2p=4 (получено 2p={poles})")

    sync_rpm = 120.0 * spec.frequency_hz / poles
    steps.append(CalculationStep("sync_speed", "Синхронная частота вращения", "n_s = 120·f/(2p)", sync_rpm, "об/мин", "(9-1)"))

    if spec.speed_kind == "synchronous" and abs(sync_rpm - spec.speed_rpm) > 1e-6:
        return fail_out("SPEED_MISMATCH", "Соответствие скорости и полюсов", f"n_s={sync_rpm} != {spec.speed_rpm}", CheckSeverity.ERROR)
    if spec.speed_kind == "nominal_loaded" and not (0.0 < spec.speed_rpm < sync_rpm):
        return fail_out("LOADED_SPEED_RANGE", "Номинальная скорость", "Номинальная скорость должна быть в интервале (0, n_s)", CheckSeverity.ERROR)

    rows = catalog.adkz_catalog_candidates(spec.p2_kw, sync_rpm)
    if not rows:
        return fail_out("CATALOG_NOT_LISTED", "Применимость по табл. 9-1 (АДКЗ)", f"Нет сочетания P2={spec.p2_kw} кВт, n_s={sync_rpm} об/мин в табл. 9-1 (АДКЗ)")
    min_cat_h = min(int(r["height_mm"]) for r in rows)
    if choices.shaft_height_mm is not None:
        height_mm = int(choices.shaft_height_mm)
        if height_mm not in catalog.ADKZ_HEIGHTS:
            return fail_out("HEIGHT_ADKZ_RANGE", "Высота оси АДКЗ", f"h={height_mm} мм вне реализованного диапазона АДКЗ {catalog.ADKZ_HEIGHTS}")
        if height_mm < min_cat_h:
            return fail_out("HEIGHT_BELOW_CATALOG", "Высота оси вращения", f"h={height_mm} мм меньше каталожной {min_cat_h} мм")
    else:
        height_mm = min_cat_h
        if height_mm not in catalog.ADKZ_HEIGHTS:
            return fail_out("HEIGHT_ADKZ_RANGE", "Высота оси АДКЗ", f"Каталожная высота h={height_mm} мм > 132 мм пока не реализована для АДКЗ")

    if not catalog.is_valid_voltage(spec.voltage_v, height_mm) or spec.voltage_v > 660.0 + 1e-9:
        return fail_out("VOLTAGE_ROW", "Номинальное напряжение", f"U={spec.voltage_v} В недопустимо для АДКЗ h={height_mm} мм (допускается ≤ 660 В)")

    phase_v = spec.voltage_v if spec.connection == "delta" else spec.voltage_v / math.sqrt(3.0)
    frame = catalog.adkz_frame_geometry(height_mm)
    dn1 = float(choices.dn1_mm) if choices.dn1_mm is not None else float(frame["dn1_mm"])
    d1 = float(choices.d1_mm) if choices.d1_mm is not None else float(math.floor(0.68 * dn1 - 5.0 + 0.5))
    if d1 >= dn1:
        return fail_out("DIAMETER_ORDER", "Диаметры статора", f"D1={d1} >= Dн1={dn1}", CheckSeverity.ERROR)

    try:
        kn = float(choices.k_n) if choices.k_n is not None else curves.evaluate_kn(spec.p2_kw, poles).value
        eta_p = float(choices.eta_preliminary) if choices.eta_preliminary is not None else curves.evaluate_eta(spec.p2_kw, poles, adfr_ip23=False).value
        cos_p = float(choices.cos_phi_preliminary) if choices.cos_phi_preliminary is not None else curves.evaluate_cos_phi(spec.p2_kw, poles, adfr_ip23=False).value
        if choices.a1_preliminary_a_cm is not None and choices.b_delta_preliminary_t is not None:
            a1_p = float(choices.a1_preliminary_a_cm)
            bd_p = float(choices.b_delta_preliminary_t)
        else:
            a_ev, b_ev = curves.evaluate_load_curves(1, dn1)
            a1_p = float(choices.a1_preliminary_a_cm) if choices.a1_preliminary_a_cm is not None else a_ev.value * _CLASS_A_FACTOR[spec.insulation_class]
            bd_p = float(choices.b_delta_preliminary_t) if choices.b_delta_preliminary_t is not None else b_ev.value
    except ValueError as exc:
        return fail_out("PRELIMINARY_CURVE_DOMAIN", "Область оцифрованных кривых АДКЗ", str(exc))

    p_prime = kn * spec.p2_kw * 1e3 / (eta_p * cos_p)
    i1_p = spec.p2_kw * 1e3 / (3.0 * phase_v * eta_p * cos_p)
    lam_max = 1.46 - 0.00071 * dn1

    kob1_p = float(choices.k_ob1_preliminary) if choices.k_ob1_preliminary is not None else 0.94
    if not (0.91 <= kob1_p <= 0.96):
        return fail_out("KOB1_RANGE", "Предварительный обмоточный коэффициент", f"kоб1'={kob1_p} вне [0.91, 0.96]", CheckSeverity.ERROR)

    l1_eff = 8.62e7 * p_prime / (d1 * d1 * sync_rpm * a1_p * bd_p * kob1_p)
    l1 = float(choices.l1_mm) if choices.l1_mm is not None else _round_core_length(l1_eff)
    if l1 > 300.0 and choices.l1_mm is None:
        return fail_out("RADIAL_VENTILATION_NEEDED", "Радиальные каналы", f"l1={l1:.1f} мм > 300 мм")

    lam = l1 / d1
    checks.append(
        CheckResult(
            id="LAMBDA_LIMIT",
            title="Относительная длина сердечника λ ≤ λmax",
            severity=CheckSeverity.PASS if lam <= lam_max + 1e-9 else CheckSeverity.FAIL,
            actual=round(lam, 3),
            limit=f"<= {lam_max:.3f}",
            source="табл. 9-6",
            return_to=("k_ob1_preliminary", "shaft_height_mm"),
        )
    )

    delta = float(choices.delta_mm) if choices.delta_mm is not None else float(frame["delta_mm"])
    dn2 = d1 - 2.0 * delta
    d2 = float(choices.d2_mm) if choices.d2_mm is not None else round((0.19 if height_mm <= 63 else 0.23) * dn1, 1)
    if dn2 <= 0.0 or d2 >= dn2:
        return fail_out("ROTOR_DIAMETER_ORDER", "Диаметры ротора", f"Некорректные диаметры ротора D2={d2}, Dн2={dn2}", CheckSeverity.ERROR)
    l2 = float(choices.l2_mm) if choices.l2_mm is not None else l1
    z1 = int(choices.z1) if choices.z1 is not None else int(frame["z1"])
    z2 = int(choices.z2) if choices.z2 is not None else int(frame["z2"])
    q1 = z1 / (poles * 3.0)
    q2 = z2 / (poles * 3.0)

    steps.extend(
        [
            CalculationStep("height", "Высота оси вращения (АДКЗ)", "h ← табл. 9-1", height_mm, "мм", "табл. 9-1"),
            CalculationStep("dn1", "Наружный диаметр статора", "Dн1 ← табл. 9-2", dn1, "мм", "табл. 9-2"),
            CalculationStep("d1", "Диаметр расточки статора", "D1 ≈ 0,68·Dн1 - 5", d1, "мм", "табл. 9-3"),
            CalculationStep("l1", "Длина сердечника статора", "l1 ≈ l1'", l1, "мм", "§9-2"),
            CalculationStep("delta", "Воздушный зазор", "δ ← табл. 9-9", delta, "мм", "табл. 9-9"),
        ]
    )

    res = DimensionsResult(
        poles=poles,
        sync_rpm=sync_rpm,
        height_mm=height_mm,
        dn1_mm=dn1,
        d1_mm=d1,
        l1_effective_mm=l1_eff,
        l1_mm=l1,
        l2_mm=l2,
        lambda_ratio=lam,
        lambda_max=lam_max,
        delta_mm=delta,
        dn2_mm=dn2,
        d2_mm=d2,
        z1=z1,
        z2=z2,
        q1=q1,
        q2=q2,
        kc=0.97,
        steel_grade="2013",
        graph_branch=1,
        stator_slot_form="trapezoidal_semi_closed",
        stator_winding_kind="loose_single_layer",
        phase_voltage_v=phase_v,
        kn=kn,
        eta_preliminary=eta_p,
        cos_phi_preliminary=cos_p,
        p_prime_va=p_prime,
        i1_preliminary_a=i1_p,
        a1_preliminary_a_cm=a1_p,
        b_delta_preliminary_t=bd_p,
        k_ob1_preliminary=kob1_p,
        axial_ducts_count=0,
        axial_duct_diameter_mm=0.0,
        radial_ducts_count=0,
        radial_duct_width_mm=0.0,
        l1_steel_mm=l1,
        l2_steel_mm=l2,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def calc_stator_cage(spec: MotorSpec, dims: DimensionsResult, choices: DesignChoices) -> StageOutcome[StatorResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def fail_out(cid: str, title: str, msg: str, severity: CheckSeverity = CheckSeverity.FAIL) -> StageOutcome[StatorResult]:
        checks.append(CheckResult(id=cid, title=title, severity=severity, message=msg))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    p = dims.poles / 2.0
    q1 = dims.q1
    if abs(q1 - round(q1)) > 1e-9:
        return fail_out("FRACTIONAL_Q1", "Число пазов q1", f"Дробное q1={q1} не поддерживается", CheckSeverity.UNSUPPORTED)

    pitch = int(choices.coil_pitch_slots) if choices.coil_pitch_slots is not None else dims.z1 // dims.poles
    a1 = int(choices.parallel_branches) if choices.parallel_branches is not None else 1
    tau_slots = dims.z1 // dims.poles
    if not (0 < pitch <= tau_slots):
        return fail_out("COIL_PITCH_RANGE", "Шаг обмотки статора", f"Шаг y1={pitch} вне (0, {tau_slots}]", CheckSeverity.ERROR)
    if pitch != tau_slots:
        return fail_out("COIL_PITCH_SINGLE_LAYER", "Диаметральный шаг однослойной обмотки", f"Для однослойной обмотки АДКЗ требуется диаметральный шаг y1={tau_slots} (задано {pitch})", CheckSeverity.UNSUPPORTED)
    if dims.poles % a1 != 0 or (dims.z1 // 3) % a1 != 0:
        return fail_out("PARALLEL_BRANCHES_INVALID", "Число параллельных ветвей a1", f"a1={a1} не делит 2p={dims.poles} и z1/3={dims.z1 // 3}", CheckSeverity.ERROR)
    tau = dims.z1 / dims.poles
    beta1 = pitch / tau
    k_p1 = 0.5 / (q1 * math.sin(math.radians(30.0 / q1)))
    k_y1 = math.sin(math.pi * beta1 / 2.0)
    k_ob1 = k_p1 * k_y1

    phi_p = dims.b_delta_preliminary_t * dims.d1_mm * dims.l1_mm * 1e-6 / p
    w1_p = dims.kn * dims.phase_voltage_v / (222.0 * k_ob1 * (spec.frequency_hz / 50.0) * phi_p)

    # Single-layer winding allows any positive integer N_p1 matching w1 = N_p1 * p * q1 / a1
    k_a = 10.0 * dims.z1 * dims.i1_preliminary_a / (math.pi * dims.d1_mm * a1)
    if choices.conductors_per_slot is not None:
        n_candidates = [int(choices.conductors_per_slot)]
    else:
        lo = max(1, math.ceil(0.90 * dims.a1_preliminary_a_cm / k_a - 1e-10))
        hi = max(lo, math.floor(1.10 * dims.a1_preliminary_a_cm / k_a + 1e-10))
        n_candidates = sorted(range(lo, hi + 1), key=lambda n: abs(k_a * n / dims.a1_preliminary_a_cm - 1.0))

    try:
        aj_lim = curves.evaluate_aj_curve(1, dims.dn1_mm).value * _CLASS_AJ_FACTOR[spec.insulation_class]
    except ValueError as exc:
        return fail_out("AJ_CURVE_DOMAIN", "Допустимое A1·J1 (АДКЗ)", str(exc), CheckSeverity.UNSUPPORTED)

    h = dims.height_mm
    b_c1_target = float(choices.b_c1_t) if choices.b_c1_t is not None else 1.65
    b_z1_target = float(choices.b_z1_max_t) if choices.b_z1_max_t is not None else 1.80
    hsh1 = 0.5
    hk1 = float(choices.wedge_height_stator_mm) if choices.wedge_height_stator_mm is not None else 0.7
    b_iso = 0.2 if h <= 80 else 0.25
    t1 = math.pi * dims.d1_mm / dims.z1

    if choices.stator_wire_id:
        try:
            w_item = catalog.find_wire(choices.stator_wire_id)
        except ValueError as exc:
            return fail_out("STATOR_WIRE_UNKNOWN", "Провод статора", str(exc), CheckSeverity.ERROR)
        if "insulated_d_mm" not in w_item:
            return fail_out("STATOR_WIRE_TYPE_MISMATCH", "Тип провода статора", f"Для АДКЗ нужен круглый провод, получен {choices.stator_wire_id}", CheckSeverity.ERROR)
        wire_pool = [w_item]
    else:
        wire_pool = catalog.round_wires()

    kmin = 0.65
    kmax = 0.75 if choices.winding_insertion == "manual" else 0.72
    dmax = 1.71 if choices.winding_insertion == "manual" else 1.33

    best = None
    for n_p1 in n_candidates:
        w1_f = n_p1 * p * q1 / a1
        if abs(w1_f - round(w1_f)) > 1e-8:
            continue
        w1 = int(round(w1_f))
        phi = phi_p * w1_p / w1
        b_delta = dims.b_delta_preliminary_t * w1_p / w1
        a1_val = k_a * n_p1
        a1_dev_pct = 100.0 * (a1_val / dims.a1_preliminary_a_cm - 1.0)
        hc1 = phi * 1e6 / (2.0 * dims.kc * dims.l1_mm * b_c1_target)
        hp1 = (dims.dn1_mm - dims.d1_mm) / 2.0 - hc1
        bz1 = t1 * b_delta / (dims.kc * b_z1_target)
        b1 = math.pi * (dims.d1_mm + 2.0 * hp1) / dims.z1 - bz1
        if min(hc1, hp1, bz1, b1) <= 0.0:
            continue

        for wire in wire_pool:
            di = float(wire["insulated_d_mm"])
            if di > dmax + 1e-12 and not choices.stator_wire_id:
                continue
            bsh1 = max(0.3 * math.sqrt(h), di + 2.0 * b_iso + 0.4)
            b2 = (math.pi * (dims.d1_mm + 2.0 * hsh1 - bsh1) - dims.z1 * bz1) / (dims.z1 - math.pi)
            active_h = hp1 - hsh1 - (b2 - bsh1) / 2.0
            if min(b2 - bsh1, b1 - b2, active_h - 0.1) <= 0.0:
                continue
            clear = ((b1 + b2) / 2.0 - 0.1) * (active_h - 0.1)
            wind_area = clear - b_iso * (2.0 * hp1 + b1 + b2) - 0.5 * b1 - 0.75 * b2
            if wind_area <= 0.0:
                continue
            s_w = float(wire["area_mm2"])
            c_lo = max(1, math.ceil(kmin * wind_area / (n_p1 * di * di) - 1e-10))
            c_aj = math.ceil(a1_val * dims.i1_preliminary_a / (1.15 * aj_lim * a1 * s_w) - 1e-10)
            c_hi = math.floor(kmax * wind_area / (n_p1 * di * di) + 1e-10)
            c = int(choices.stator_ca * choices.stator_cb) if (choices.stator_ca and choices.stator_cb) else max(c_lo, c_aj)
            if not choices.stator_wire_id and c > c_hi:
                continue
            fill = n_p1 * c * di * di / wind_area
            j1 = dims.i1_preliminary_a / (a1 * c * s_w)
            aj = a1_val * j1
            score = (abs(a1_dev_pct), c, abs(fill - 0.72), -s_w)
            if best is None or score < best[0]:
                best = (score, n_p1, w1, phi, b_delta, a1_val, a1_dev_pct, hc1, hp1, bz1, b1, b2, bsh1, wire, c, fill, j1, aj)

    if best is None:
        return fail_out("STATOR_WIRE_ROUND", "Подбор круглого провода статора АДКЗ", "Не найден допустимый провод по заполнению и A1·J1")

    _, n_p1, w1, phi, b_delta, a1_val, a1_dev_pct, hc1, hp1, bz1, b1, b2, bsh1, wire, c, fill, j1, aj = best
    di_chosen = float(wire["insulated_d_mm"])
    t_cp1 = math.pi * (dims.d1_mm + hp1) / dims.z1
    b_cp1 = t_cp1 * pitch
    l_end1 = (1.16 + 0.14 * p) * b_cp1 + 15.0
    l_avg1 = 2.0 * (dims.l1_mm + l_end1)
    l_turn1 = 0.35 * b_cp1 + 15.0

    checks.extend(
        [
            CheckResult(
                id="A1_DEVIATION_10PCT",
                title="Отклонение линейной нагрузки |ΔA1| ≤ 10%",
                severity=CheckSeverity.PASS if abs(a1_dev_pct) <= 10.0 + 1e-9 else CheckSeverity.FAIL,
                actual=round(a1_dev_pct, 2),
                limit="±10%",
                source="§9-4",
            ),
            CheckResult(
                id="STATOR_FILL_FACTOR",
                title=f"Коэффициент заполнения паза kз ≤ {kmax:.2f}",
                severity=CheckSeverity.PASS if fill <= kmax + 1e-9 else CheckSeverity.FAIL,
                actual=round(fill, 4),
                limit=f"<= {kmax:.2f} ({choices.winding_insertion})",
                message="" if fill <= kmax + 1e-9 else f"Недопустимое заполнение паза kз={fill:.3f} > {kmax:.2f}",
                source="(9-37), §9-4",
            ),
            CheckResult(
                id="STATOR_WIRE_DIAMETER",
                title=f"Диаметр изолированного провода d' ≤ {dmax:.2f} мм",
                severity=CheckSeverity.PASS if di_chosen <= dmax + 1e-9 else CheckSeverity.FAIL,
                actual=round(di_chosen, 3),
                limit=f"<= {dmax:.2f} мм ({choices.winding_insertion})",
                source="§9-4",
            ),
            CheckResult(
                id="A1J1_PRELIMINARY",
                title="Тепловая нагрузка A1·J1 ≤ 1,15·(A1·J1)доп",
                severity=CheckSeverity.PASS if aj <= 1.15 * aj_lim + 1e-9 else CheckSeverity.FAIL,
                actual=round(aj, 1),
                limit=f"<= {1.15 * aj_lim:.1f}",
                source="рис. 9-8",
            ),
            _yoke_slot_balance_check("YOKE_SLOT_BALANCE_STATOR", "Соразмерность спинки и паза статора", hc1, hp1),
        ]
    )

    steps.extend(
        [
            CalculationStep("w1", "Число витков фазы статора", "w1 = Nп1·p·q1/a1", w1, "1", "(9-17)"),
            CalculationStep("b_delta", "Уточнённая индукция в зазоре", "Bδ = Bδ'·w1'/w1", b_delta, "Тл", "(9-19)"),
            CalculationStep("hp1", "Высота паза статора", "hп1 = (Dн1-D1)/2 - hc1", hp1, "мм", "(9-25)"),
            CalculationStep("fill_factor", "Коэффициент заполнения паза", "kз = Nп1·c·d'^2 / Sп", fill, "1", "(9-37)"),
        ]
    )

    res = StatorResult(
        pitch_slots=pitch,
        beta1=beta1,
        parallel_branches=a1,
        conductors_per_slot=n_p1,
        turns_per_phase=w1,
        k_p1=k_p1,
        k_y1=k_y1,
        k_ob1=k_ob1,
        flux_wb=phi,
        b_delta_t=b_delta,
        a1_a_cm=a1_val,
        wire_id=str(wire["id"]),
        wire_a_mm=float(wire["bare_d_mm"]),
        wire_b_mm=float(wire["bare_d_mm"]),
        wire_area_mm2=float(wire["area_mm2"]),
        wire_insulation_double_mm=float(wire["insulated_d_mm"]) - float(wire["bare_d_mm"]),
        elementary_wires=c,
        ca=c,
        cb=1,
        width_conductors=1,
        height_conductors=n_p1,
        j1_a_mm2=j1,
        a1_j1=aj,
        a1_j1_limit=aj_lim,
        slot_kind="trapezoidal_semi_closed",
        hp1_mm=hp1,
        bp1_mm=b2,
        bp1_outer_mm=b1,
        bsh1_mm=bsh1,
        hsh1_mm=hsh1,
        hk1_mm=hk1,
        hc1_mm=hc1,
        bz1_min_mm=bz1,
        b_c1_t=b_c1_target,
        b_z1_max_t=b_z1_target,
        t1_mm=t1,
        t1_min_mm=t1,
        l_end1_mm=l_end1,
        l_avg1_mm=l_avg1,
        l_turn1_mm=l_turn1,
        fill_factor=fill,
        hi1_mm=0.0,
        bi1_two_sides_mm=2.0 * b_iso,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def calc_rotor_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    choices: DesignChoices,
) -> StageOutcome[RotorCageResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def fail_out(cid: str, title: str, msg: str, severity: CheckSeverity = CheckSeverity.FAIL) -> StageOutcome[RotorCageResult]:
        checks.append(CheckResult(id=cid, title=title, severity=severity, message=msg))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    try:
        hp2_graph = curves.evaluate_adkz_rotor_depth(dims.dn1_mm, form=1, poles=dims.poles)
    except ValueError as exc:
        return fail_out("FIG_9_12_DOMAIN", "Высота паза ротора (рис. 9-12)", str(exc), CheckSeverity.UNSUPPORTED)

    h = dims.height_mm
    yoke_factor = 0.40 if h <= 63 else 0.38
    hc2_min_for_1_6 = stator.flux_wb * 1e6 / (2.0 * dims.kc * dims.l2_mm * 1.60)
    hp2_max = yoke_factor * dims.dn2_mm - hc2_min_for_1_6
    if choices.rotor_slot_depth_mm is not None:
        hp2 = float(choices.rotor_slot_depth_mm)
    else:
        hp2 = math.floor(10.0 * hp2_max) / 10.0 if hp2_graph > hp2_max else hp2_graph

    hc2 = yoke_factor * dims.dn2_mm - hp2
    if hp2 <= 0.0 or hc2 <= 0.0:
        return fail_out("CAGE_YOKE_GEOM", "Геометрия спинки и паза ротора", f"hp2={hp2:.2f}, hc2={hc2:.2f} <= 0")
    if dims.d2_mm >= dims.dn2_mm - 2.0 * hp2:
        return fail_out("ROTOR_BORE_INTERSECTS_SLOTS", "Геометрия вала и пазов ротора", "D2 пересекает дно пазов ротора", CheckSeverity.ERROR)

    b_c2 = stator.flux_wb * 1e6 / (2.0 * dims.kc * dims.l2_mm * hc2)
    b_z2_target = float(choices.b_z2_max_t) if choices.b_z2_max_t is not None else 1.75
    t2 = math.pi * dims.dn2_mm / dims.z2
    bz2 = t2 * stator.b_delta_t / (dims.kc * b_z2_target)
    lip = 0.75
    opening = 1.5
    r2 = (math.pi * (dims.dn2_mm - 2.0 * hp2) - dims.z2 * bz2) / (2.0 * (dims.z2 - math.pi))
    r1 = (math.pi * (dims.dn2_mm - 2.0 * lip) - dims.z2 * bz2) / (2.0 * (dims.z2 + math.pi))
    h1 = hp2 - lip - r1 - r2
    if r2 < 1.0 - 1e-9 or r1 < r2 or h1 <= 0.0 or opening >= 2.0 * r1:
        return fail_out("CAGE_OVAL_GEOM", "Геометрия овального паза ротора", f"Некорректный овал: r1={r1:.2f}, r2={r2:.2f}, h1={h1:.2f}")

    bar_area = 0.5 * math.pi * (r1 * r1 + r2 * r2) + (r1 + r2) * h1
    ring_area = 0.40 * dims.z2 * bar_area / dims.poles
    ring_height = 1.2 * hp2
    ring_mean_d = dims.dn2_mm - ring_height
    ring_inner_d = dims.dn2_mm - 2.0 * ring_height
    if ring_mean_d <= 0.0 or ring_inner_d <= 0.0:
        return fail_out("CAGE_RING_GEOM", "Геометрия короткозамыкающего кольца", "Некорректный диаметр кольца")
    if dims.d2_mm >= ring_inner_d:
        return fail_out(
            "CAGE_RING_INTERSECTS_BORE",
            "Короткозамыкающее кольцо пересекает отверстие вала",
            f"D2={dims.d2_mm:.1f} мм >= Dн2-2hкл={ring_inner_d:.1f} мм",
            CheckSeverity.ERROR,
        )
    ring_width = ring_area / ring_height

    # Cast aluminium A5 resistance & skew factor (§9-5, §9-8)
    sigma_al_20 = 27.0
    p = dims.poles / 2.0
    k_ring = 2.0 * math.sin(math.pi * p / dims.z2)
    r_bar = dims.l2_mm / (sigma_al_20 * bar_area * 1e3)
    r_rings = 2.0 * math.pi * ring_mean_d / (sigma_al_20 * dims.z2 * ring_area * k_ring * k_ring * 1e3)
    skew_mm = math.pi * dims.d1_mm / dims.z1
    alpha = dims.poles * skew_mm / dims.d1_mm
    k_skew = math.sin(0.5 * alpha) / (0.5 * alpha)
    k_pr = (4.0 * spec.phases / dims.z2) * (stator.turns_per_phase * stator.k_ob1 / k_skew) ** 2
    r2_prime = k_pr * (r_bar + r_rings)

    i_bar = (
        2.0
        * stator.turns_per_phase
        * stator.k_ob1
        * spec.p2_kw
        * 1e3
        * (0.2 + 0.8 * dims.cos_phi_preliminary)
        / (dims.phase_voltage_v * dims.z2 * dims.eta_preliminary * dims.cos_phi_preliminary)
    )
    i_ring = i_bar / k_ring

    checks.extend(
        [
            CheckResult(
                id="BC2_LIMIT",
                title="Индукция в спинке ротора Bc2 ≤ 1,6 Тл",
                severity=CheckSeverity.PASS if b_c2 <= 1.60 + 1e-9 else CheckSeverity.FAIL,
                actual=round(b_c2, 3),
                limit="<= 1.60 Тл",
                source="(9-68)",
            ),
            _yoke_slot_balance_check("YOKE_SLOT_BALANCE_ROTOR", "Соразмерность спинки и паза ротора", hc2, hp2),
        ]
    )

    steps.extend(
        [
            CalculationStep("hp2", "Высота овального паза ротора", "hп2 ← рис. 9-12", hp2, "мм", "рис. 9-12"),
            CalculationStep("bar_area", "Сечение стержня беличьей клетки", "Sст = π(r1^2+r2^2)/2 + (r1+r2)h1", bar_area, "мм²", "(9-79)"),
            CalculationStep("r2_prime", "Приведённое сопротивление ротора (20 °C)", "r'2 = kпр(rст + rкл)", r2_prime, "Ом", "(9-202)"),
        ]
    )

    res = RotorCageResult(
        material="А5 литой",
        slot_kind="oval_semi_closed",
        hp2_mm=hp2,
        bp2_mm=2.0 * r1,
        bsh2_mm=opening,
        hsh2_mm=lip,
        outer_radius_mm=r1,
        inner_radius_mm=r2,
        arc_centers_mm=h1,
        bar_area_mm2=bar_area,
        ring_area_mm2=ring_area,
        ring_height_mm=ring_height,
        ring_width_mm=ring_width,
        ring_mean_diameter_mm=ring_mean_d,
        hc2_mm=hc2,
        b_c2_t=b_c2,
        bz2_min_mm=bz2,
        b_z2_max_t=b_z2_target,
        t2_mm=t2,
        k_ring=k_ring,
        skew_mm=skew_mm,
        k_skew=k_skew,
        k_pr=k_pr,
        r_bar_20_ohm=r_bar,
        r_rings_20_ohm=r_rings,
        r2_prime_20_ohm=r2_prime,
        i_bar_preliminary_a=i_bar,
        i_ring_preliminary_a=i_ring,
        j_bar_preliminary_a_mm2=i_bar / bar_area,
        j_ring_preliminary_a_mm2=i_ring / ring_area,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def build_cage_motor_geometry(dims: DimensionsResult, stator: StatorResult, rotor: RotorCageResult) -> MotorGeometry:
    stator_slot = SlotGeometry(
        kind=stator.slot_kind,
        depth_mm=stator.hp1_mm,
        width_mm=stator.bp1_mm,
        width_outer_mm=stator.bp1_outer_mm,
        opening_mm=stator.bsh1_mm,
        opening_height_mm=stator.hsh1_mm,
        wedge_height_mm=stator.hk1_mm,
    )
    rotor_slot = SlotGeometry(
        kind="oval_semi_closed",
        depth_mm=rotor.hp2_mm,
        width_mm=rotor.bp2_mm,
        opening_mm=rotor.bsh2_mm,
        opening_height_mm=rotor.hsh2_mm,
        wedge_height_mm=0.0,
        outer_radius_mm=rotor.outer_radius_mm,
        inner_radius_mm=rotor.inner_radius_mm,
        arc_centers_mm=rotor.arc_centers_mm,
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
        axial_ducts_count=0,
        axial_duct_diameter_mm=0.0,
    )


def calc_magnetic_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    choices: DesignChoices,
) -> StageOutcome[MagneticResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    p = dims.poles / 2.0
    kc = dims.kc
    delta = dims.delta_mm
    bd = stator.b_delta_t
    t1, bsh1 = stator.t1_mm, stator.bsh1_mm
    t2, bsh2 = rotor.t2_mm, rotor.bsh2_mm

    kd1 = 1.0 + bsh1 / (t1 - bsh1 + 5.0 * delta * t1 / bsh1)
    kd2 = 1.0 + bsh2 / (t2 - bsh2 + 5.0 * delta * t2 / bsh2)
    k_delta = kd1 * kd2
    f_delta = 0.8 * delta * k_delta * bd * 1e3

    try:
        # Stator trapezoidal tooth (FIXED: includes '- 1' via trapezoidal_tooth_kz!)
        b_z1 = t1 * bd / (stator.bz1_min_mm * kc)
        kz1 = trapezoidal_tooth_kz(dims.d1_mm, stator.hp1_mm, dims.z1, stator.bz1_min_mm, kc)
        h_z1 = steel.steel_tooth_h(dims.steel_grade, b_z1, kz1 if b_z1 > 1.80 else 0.0)
        f_z1 = 0.1 * h_z1 * stator.hp1_mm

        # Rotor oval slot tooth (Goldberg (9-139), (9-140))
        b_z2 = t2 * bd / (rotor.bz2_min_mm * kc)
        kz2 = math.pi * (dims.dn2_mm - (4.0 / 3.0) * rotor.hp2_mm) / dims.z2 / (rotor.bz2_min_mm * kc) - 1.0
        h_z2 = steel.steel_tooth_h(dims.steel_grade, b_z2, kz2 if b_z2 > 1.80 else 0.0)
        f_z2 = 0.1 * h_z2 * (rotor.hp2_mm - 0.2 * rotor.inner_radius_mm)

        h_c1 = steel.steel_yoke_h(dims.steel_grade, stator.b_c1_t)
        h_c2 = steel.steel_base_h(dims.steel_grade, rotor.b_c2_t)
    except ValueError as exc:
        checks.append(
            CheckResult(
                id="STEEL_CURVE_DOMAIN",
                title=f"Область кривой намагничивания стали {dims.steel_grade}",
                severity=CheckSeverity.UNSUPPORTED,
                message=str(exc),
                source="прил. 5, 8, 11, 14",
            )
        )
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    l_c1 = math.pi * (dims.dn1_mm - stator.hc1_mm) / (4.0 * p)
    f_c1 = 0.1 * h_c1 * l_c1
    l_c2 = math.pi * (dims.d2_mm + rotor.hc2_mm) / (4.0 * p)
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


def calc_circuit_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    mag: MagneticResult,
    choices: DesignChoices,
) -> StageOutcome[CircuitResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    p = dims.poles / 2.0
    u1 = dims.phase_voltage_v
    i1_p = dims.i1_preliminary_a
    rho_cu_20 = 57.0

    r1 = stator.turns_per_phase * stator.l_avg1_mm / (rho_cu_20 * stator.parallel_branches * stator.elementary_wires * stator.wire_area_mm2 * 1e3)
    r1_pu = r1 * i1_p / u1

    q1_int = int(round(dims.q1))
    kd1 = float(choices.k_d1) if choices.k_d1 is not None else _KD1_SINGLE_LAYER.get(q1_int)
    if kd1 is None:
        checks.append(CheckResult(id="KD1_TABLE_9_23", title="kд1 однослойной обмотки", severity=CheckSeverity.UNSUPPORTED, message=f"Нет kд1 для q1={dims.q1}"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    try:
        kp1 = _damping_kp1(q1_int, dims.z2 / p)
        kd2 = float(choices.k_d2) if choices.k_d2 is not None else curves.evaluate_kd2_cage(dims.q2)
    except ValueError as exc:
        checks.append(CheckResult(id="CAGE_CIRCUIT_TABLE", title="Коэффициенты рассеяния АДКЗ", severity=CheckSeverity.UNSUPPORTED, message=str(exc)))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    # Stator slot, differential & end leakage (9-185)–(9-193)
    hk1 = stator.hk1_mm
    h2s = 0.6
    active_h = stator.hp1_mm - stator.hsh1_mm - hk1 - h2s
    if active_h <= 0.0:
        checks.append(CheckResult(id="STATOR_SLOT_H1", title="Активная высота паза статора", severity=CheckSeverity.FAIL, message=f"h1={active_h:.2f} <= 0"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))
    lambda_p1 = active_h / (3.0 * stator.bp1_mm) + 3.0 * hk1 / (stator.bp1_mm + 2.0 * stator.bsh1_mm) + stator.hsh1_mm / stator.bsh1_mm + h2s / stator.bp1_mm
    ksh1 = 1.0 - 0.033 * stator.bsh1_mm**2 / (stator.t1_mm * dims.delta_mm)
    lambda_d1 = 0.9 * (stator.t1_mm * stator.k_ob1) ** 2 * kp1 * ksh1 * kd1 / (dims.delta_mm * mag.k_delta)
    tau1_mm = math.pi * dims.d1_mm / dims.poles
    lambda_l1 = 0.34 * dims.q1 / dims.l1_mm * (stator.l_end1_mm - 0.64 * stator.beta1 * tau1_mm)
    lambda_1 = lambda_p1 + lambda_d1 + lambda_l1
    x1 = 1.58 * spec.frequency_hz * dims.l1_mm * stator.turns_per_phase**2 * lambda_1 / (p * dims.q1 * 1e8)
    x1_pu = x1 * i1_p / u1

    # Rotor oval-slot, differential, ring & skew leakage (9-205)–(9-214)
    r1_o, r2_o, h1_o = rotor.outer_radius_mm, rotor.inner_radius_mm, rotor.arc_centers_mm
    lambda_p2 = (
        rotor.hsh2_mm / rotor.bsh2_mm
        + (h1_o + 0.8 * r2_o) / (6.0 * r1_o) * (1.0 - math.pi * r1_o * r1_o / (2.0 * rotor.bar_area_mm2)) ** 2
        + 0.66
        - rotor.bsh2_mm / (4.0 * r1_o)
    )
    lambda_d2 = 0.9 * rotor.t2_mm * dims.q2 * dims.q2 * kd2 / (dims.delta_mm * mag.k_delta)
    lambda_ring = (
        2.9
        * rotor.ring_mean_diameter_mm
        / (dims.z2 * dims.l2_mm * rotor.k_ring * rotor.k_ring)
        * math.log10(2.35 * rotor.ring_mean_diameter_mm / (rotor.ring_height_mm + rotor.ring_width_mm))
    )
    beta_skew = rotor.skew_mm / rotor.t2_mm
    lambda_skew = rotor.t2_mm * beta_skew * beta_skew / (9.5 * dims.delta_mm * mag.k_delta * mag.k_nas)
    lambda_l2 = lambda_ring + lambda_skew
    lambda_2 = lambda_p2 + lambda_d2 + lambda_l2

    x2 = 7.9 * spec.frequency_hz * dims.l2_mm * lambda_2 * 1e-9
    x2_prime = rotor.k_pr * x2
    x2_prime_pu = x2_prime * i1_p / u1
    r2_prime = rotor.r2_prime_20_ohm
    r2_prime_pu = r2_prime * i1_p / u1
    ratio_x = x1 / x2_prime

    checks.append(
        CheckResult(
            id="X1_X2_RECOMMENDED_RANGE",
            title="Соотношение индуктивных сопротивлений x1/x'2 ∈ [0,6; 1,1]",
            severity=CheckSeverity.PASS if 0.60 <= ratio_x <= 1.15 else CheckSeverity.WARNING,
            actual=round(ratio_x, 3),
            limit="0.60..1.10 (рекомендация)",
            source="(9-215)",
        )
    )

    m_t = _effective_cage_mt(spec, choices)
    tau1 = x1 / mag.x_m_ohm
    rho1 = r1 * m_t / (x1 + mag.x_m_ohm)
    r1_c = m_t * r1
    x1_c = x1 * (1.0 + tau1) * (1.0 + r1 * rho1 / x1)
    r2_c = m_t * r2_prime * (1.0 + tau1) ** 2 * (1.0 + rho1 * rho1)
    x2_c = x2_prime * (1.0 + tau1) ** 2 * (1.0 + rho1 * rho1)

    steps.extend(
        [
            CalculationStep("r1", "Активное сопротивление статора (20 °C)", "r1 = w1·lср1/(57·a1·c·S·10^3)", r1, "Ом", "(9-178)"),
            CalculationStep("x1", "Индуктивное сопротивление статора", "x1 = 1,58·f1·l1·w1^2·λ1/(p·q1·10^8)", x1, "Ом", "(9-193)"),
            CalculationStep("x2_prime", "Приведённое индуктивное сопротивление клетки", "x'2 = kпр·7,9·f1·l2·λ2·10^-9", x2_prime, "Ом", "(9-213)"),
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
        r2_20_ohm=rotor.r_bar_20_ohm + rotor.r_rings_20_ohm,
        k_pr=rotor.k_pr,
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


def calc_operating_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    mag: MagneticResult,
    circuit: CircuitResult,
    choices: DesignChoices,
) -> StageOutcome[OperatingResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    u1 = dims.phase_voltage_v
    m1 = spec.phases
    i_cp = u1 / (mag.x_m_ohm * (1.0 + circuit.tau1) * (1.0 + circuit.rho1 * circuit.rho1))
    p_cm1 = m1 * i_cp * i_cp * circuit.r1_circuit_ohm * (1.0 + circuit.rho1 * circuit.rho1)

    p_spec = steel.steel_iron_loss_coeff(dims.steel_grade)
    b_z1 = stator.t1_mm * stator.b_delta_t / (stator.bz1_min_mm * dims.kc)
    m_z1 = 7.8 * dims.z1 * stator.bz1_min_mm * stator.hp1_mm * dims.l1_mm * dims.kc * 1e-6
    p_z1 = p_spec * b_z1 * b_z1 * m_z1
    m_c1 = 7.8 * math.pi * (dims.dn1_mm - stator.hc1_mm) * stator.hc1_mm * dims.l1_mm * dims.kc * 1e-6
    p_c1 = p_spec * stator.b_c1_t * stator.b_c1_t * m_c1
    p_steel = p_z1 * (1.0 + 2.0 * math.sqrt(stator.t1_mm / 10.0) * abs(mag.k_delta - 1.0)) + p_c1

    # IP44 / IC0141 4-pole mechanical & fan loss (Goldberg (9-265))
    k_mx = float(choices.k_mx) if choices.k_mx is not None else 1.0
    p_mech = k_mx * (dims.sync_rpm / 1000.0) ** 2 * (dims.dn1_mm / 100.0) ** 4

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
        checks.append(CheckResult(id="NOMINAL_LOAD_SOLVABLE", title="Разрешимость номинального режима", severity=CheckSeverity.FAIL, message=str(exc), source="(9-270а)"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    if spec.speed_kind == "nominal_loaded":
        expected_slip = (dims.sync_rpm - spec.speed_rpm) / dims.sync_rpm
        rel_diff = abs(nominal.slip - expected_slip) / max(abs(expected_slip), 1e-9)
        checks.append(
            CheckResult(
                id="INPUT_NOMINAL_SPEED_VS_CALCULATED",
                title="Соответствие заданной номинальной скорости расчётному скольжению",
                severity=CheckSeverity.PASS if rel_diff <= 0.15 else CheckSeverity.FAIL,
                actual=round(nominal.speed_rpm, 1),
                limit=f"{spec.speed_rpm:.1f} об/мин (±15% по s)",
                source="(9-278)",
            )
        )

    a1_act = 10.0 * nominal.i1_a * stator.conductors_per_slot / (stator.parallel_branches * stator.t1_mm)
    j1_act = nominal.i1_a / (stator.elementary_wires * stator.wire_area_mm2 * stator.parallel_branches)
    a1_j1_act = a1_act * j1_act
    i_bar_act = 2.0 * m1 * stator.turns_per_phase * stator.k_ob1 * nominal.i2_circuit_a * (1.0 + circuit.tau1) / (dims.z2 * rotor.k_skew)
    j2_act = i_bar_act / rotor.bar_area_mm2
    a2_act = 10.0 * dims.z2 * i_bar_act / (math.pi * dims.dn2_mm)

    checks.append(
        CheckResult(
            id="A1J1_REFINED",
            title="Уточнённая тепловая нагрузка A1·J1 в номинальном режиме",
            severity=CheckSeverity.PASS if a1_j1_act <= 1.15 * stator.a1_j1_limit else CheckSeverity.WARNING,
            actual=round(a1_j1_act, 1),
            limit=f"<= {1.15 * stator.a1_j1_limit:.1f}",
            source="(9-285), рис. 9-8",
        )
    )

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

    rk = circuit.r1_circuit_ohm + circuit.r2_circuit_ohm
    xk = circuit.x1_circuit_ohm + circuit.x2_circuit_ohm
    c_i = _choose_c_i(u1, xk)
    d_circle = u1 / (c_i * xk)
    c_p = m1 * u1 * c_i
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
            CalculationStep("p_steel", "Потери в стали PсΣ (сталь 2013)", "(9-250),(9-254),(9-262)", p_steel, "Вт", "(9-262)"),
            CalculationStep("p_mech", "Механические потери Pмх (IP44)", "(n1/1000)^2·(Dн1/100)^4", p_mech, "Вт", "(9-265)"),
            CalculationStep("s_n", "Номинальное скольжение sн", "1/(1 + Rн/r''2)", nominal.slip, "о.е.", "(9-278)"),
            CalculationStep("i1_nom", "Номинальный ток статора I1", "√(Ia1^2 + Ip1^2)", nominal.i1_a, "А", "(9-283)"),
            CalculationStep("cos_phi", "Номинальный cos φ", "Ia1 / I1", nominal.cos_phi, "1", "(9-284)"),
            CalculationStep("eta", "Номинальный КПД η", "(1 - PΣ/P1)·100", nominal.eta_pct, "%", "(9-298)"),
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
        i2_actual_a=i_bar_act,
        a1_actual_a_cm=a1_act,
        j1_actual_a_mm2=j1_act,
        a1_j1_actual=a1_j1_act,
        a2_actual_a_cm=a2_act,
        j2_actual_a_mm2=j2_act,
        working_points=tuple(working_pts),
        circle=circle,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def calc_torque_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    circuit: CircuitResult,
    operating: OperatingResult,
    choices: DesignChoices,
) -> StageOutcome[TorqueResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    kb1_p = 0.2 + 0.8 * stator.beta1
    # Fixed FAZA cage_advanced.py:95 bug: denominator is (bp1 + 2*bsh1), NOT (bp1 + bsh1)!
    lp1_var = (3.0 * stator.hk1_mm / (stator.bp1_mm + 2.0 * stator.bsh1_mm) + stator.hsh1_mm / stator.bsh1_mm) * kb1_p
    l1_var = lp1_var + circuit.lambda_d1
    lp2_var = rotor.hsh2_mm / rotor.bsh2_mm
    l2_var = lp2_var + circuit.lambda_d2

    lam1 = circuit.lambda_p1 + circuit.lambda_d1 + circuit.lambda_l1
    lam2 = circuit.lambda_p2 + circuit.lambda_d2 + circuit.lambda_l2
    x1_p = circuit.x1_circuit_ohm
    x2_pp = circuit.x2_circuit_ohm

    x_var = x1_p * l1_var / lam1 + x2_pp * l2_var / lam2
    x_fixed = x1_p * (lam1 - l1_var) / lam1 + x2_pp * (lam2 - l2_var) / lam2

    u1 = dims.phase_voltage_v
    r1_p = circuit.r1_circuit_ohm
    x_sat = x_fixed + 0.0825 * x_var
    bracket = r1_p * r1_p + x_sat * x_sat + r1_p * x_sat
    i_m2 = u1 / math.sqrt(2.0 * bracket) - (
        1.24e3 * dims.delta_mm * stator.parallel_branches * (r1_p + 2.0 * x_sat) * x_var
        / (2.0 * stator.conductors_per_slot * bracket)
    )
    if i_m2 <= 0.0:
        checks.append(CheckResult(id="MAX_TORQUE_CURRENT", title="Ток максимального момента", severity=CheckSeverity.FAIL, message="I''м2 <= 0"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    z_m = u1 / i_m2
    z_inf = 0.5 * (math.sqrt(r1_p * r1_p + 2.0 * z_m * z_m) - r1_p)
    r_m = z_inf + r1_p
    m_max_ratio = spec.phases * u1 * u1 * (1.0 - operating.nominal.slip) / (2.0 * r_m * spec.p2_kw * 1e3)
    s_crit = circuit.r2_circuit_ohm / z_inf

    checks.append(
        CheckResult(
            id="MAX_TORQUE_MULTIPLE",
            title="Кратность максимального момента Mmax/Mн ≥ 1,8",
            severity=CheckSeverity.PASS if m_max_ratio >= 1.80 else CheckSeverity.FAIL,
            actual=round(m_max_ratio, 2),
            limit=">= 1.80",
            source="(9-326), ГОСТ",
        )
    )

    steps.extend(
        [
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


def _oval_penetration_area(r1: float, r2: float, h1: float, hp: float, bar_area: float) -> float:
    """Active current-carrying cross section S_p (mm^2) of an oval bar down to depth h_p from top of upper arc."""
    h_bar = r1 + h1 + r2
    if hp >= h_bar - 1e-9:
        return bar_area
    if hp <= r1:
        # Upper semicircle cap of height hp (0 < hp <= r1)
        d = r1 - hp
        return r1 * r1 * math.acos(max(-1.0, min(1.0, d / r1))) - d * math.sqrt(max(0.0, r1 * r1 - d * d))
    if hp <= r1 + h1:
        # Goldberg (9-333), (9-335): upper semicircle + trapezoidal slice down to hp
        bp = 2.0 * r1 - 2.0 * (r1 - r2) * (hp - r1) / h1
        return 0.5 * math.pi * r1 * r1 + (r1 + 0.5 * bp) * (hp - r1)
    # Penetrates into bottom semicircle r2: full bar minus unpenetrated bottom cap of height (h_bar - hp)
    h_rem = h_bar - hp
    d = r2 - h_rem
    cap_rem = r2 * r2 * math.acos(max(-1.0, min(1.0, d / r2))) - d * math.sqrt(max(0.0, r2 * r2 - d * d))
    return max(1e-6, bar_area - cap_rem)


def calc_starting_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    circuit: CircuitResult,
    operating: OperatingResult,
    torque: TorqueResult,
    choices: DesignChoices,
) -> StageOutcome[StartingResult]:
    """§9-12 ADKZ direct-on-line starting with Fig. 9-23 PCHIP skin effect (fixes FAZA bugs #1 & #3)."""
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    m_t = _effective_cage_mt(spec, choices)
    r1_o, r2_o, h1_o = rotor.outer_radius_mm, rotor.inner_radius_mm, rotor.arc_centers_mm
    h_bar = rotor.hp2_mm - rotor.hsh2_mm
    xi = 0.0735 * h_bar / math.sqrt(m_t)

    try:
        phi = curves.evaluate_fig_9_23("phi", xi)
        psi = curves.evaluate_fig_9_23("psi", xi)
    except ValueError as exc:
        checks.append(CheckResult(id="FIG_9_23_DOMAIN", title="Область рис. 9-23 (вытеснение тока)", severity=CheckSeverity.UNSUPPORTED, message=str(exc), source="рис. 9-23"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    hp = h_bar / (1.0 + phi)
    sp = _oval_penetration_area(r1_o, r2_o, h1_o, hp, rotor.bar_area_mm2)
    k_skin = rotor.bar_area_mm2 / sp
    r_bar_start = rotor.r_bar_20_ohm * k_skin
    r2_start_prime = rotor.k_pr * (r_bar_start + rotor.r_rings_20_ohm)

    stationary = (
        (h1_o + 0.8 * r2_o) / (6.0 * r1_o) * (1.0 - math.pi * r1_o * r1_o / (2.0 * rotor.bar_area_mm2)) ** 2
        + 0.66
        - rotor.bsh2_mm / (4.0 * r1_o)
    )
    lp2_start = rotor.hsh2_mm / rotor.bsh2_mm + stationary * psi
    l2_start = lp2_start + circuit.lambda_d2 + circuit.lambda_l2

    lam1 = circuit.lambda_p1 + circuit.lambda_d1 + circuit.lambda_l1
    lam2 = circuit.lambda_p2 + circuit.lambda_d2 + circuit.lambda_l2
    x1_c = circuit.x1_circuit_ohm
    # Fixed FAZA cage_start.py:83,88: at s=1 rotor reactance scales with lambda_total2_start / lambda_total2
    x2_start = circuit.x2_circuit_ohm * (l2_start / lam2)
    l1_var = torque.lambda_1_var
    l2_var = torque.lambda_2_var

    x_var = x1_c * (l1_var / lam1) + x2_start * (l2_var / l2_start)
    x_fixed = x1_c * ((lam1 - l1_var) / lam1) + x2_start * ((l2_start - l2_var) / l2_start)

    tau, rho = circuit.tau1, circuit.rho1
    # Fixed FAZA cage_start.py:93 bug: (1 + rho^2), NOT (1 + rho)^2!
    r2_start_hot = r2_start_prime * m_t * (1.0 + tau) ** 2 * (1.0 + rho * rho)
    r_kp = circuit.r1_circuit_ohm + r2_start_hot

    u1 = dims.phase_voltage_v
    x_sat = x_fixed + 0.0825 * x_var
    denom = r_kp * r_kp + x_sat * x_sat
    i2_start = u1 / math.sqrt(denom) - (
        1.24e3 * dims.delta_mm * stator.parallel_branches * x_var * x_sat / (stator.conductors_per_slot * denom)
    )
    if not (0.0 < i2_start < u1 / r_kp):
        checks.append(CheckResult(id="START_CURRENT_SOLVABLE", title="Пусковой ток ротора (9-368)", severity=CheckSeverity.FAIL, message=f"I''п2={i2_start:.2f} А вне физического интервала"))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    z_kp = u1 / i2_start
    x_kp = math.sqrt(max(0.0, z_kp * z_kp - r_kp * r_kp))
    den_rho = 1.0 + rho * rho
    i_ca = operating.circle.i_ca_mm * operating.circle.c_i_a_per_mm
    i_cp = operating.circle.i_cp_mm * operating.circle.c_i_a_per_mm
    ia_start = i_ca + i2_start * (r_kp / z_kp * (1.0 - rho * rho) / den_rho + x_kp / z_kp * 2.0 * rho / den_rho)
    ir_start = i_cp + i2_start * (x_kp / z_kp * (1.0 - rho * rho) / den_rho - r_kp / z_kp * 2.0 * rho / den_rho)
    i1_start = math.hypot(ia_start, ir_start)
    i_start_ratio = i1_start / operating.nominal.i1_a
    m_start_ratio = spec.phases * i2_start * i2_start * r2_start_hot * (1.0 - operating.nominal.slip) / (spec.p2_kw * 1e3)

    checks.extend(
        [
            CheckResult(
                id="START_TORQUE_MULTIPLE",
                title="Кратность пускового момента Mп/Mн ≥ 1,0",
                severity=CheckSeverity.PASS if m_start_ratio >= 1.0 else CheckSeverity.FAIL,
                actual=round(m_start_ratio, 2),
                limit=">= 1.00",
                source="(9-377)",
            ),
            CheckResult(
                id="START_CURRENT_MULTIPLE",
                title="Кратность пускового тока Iп/Iн ≤ 7,5",
                severity=CheckSeverity.PASS if i_start_ratio <= 7.5 else CheckSeverity.WARNING,
                actual=round(i_start_ratio, 2),
                limit="<= 7.5 (ориентир ГОСТ)",
                source="(9-375)",
            ),
        ]
    )

    steps.extend(
        [
            CalculationStep("xi_start", "Приведённая высота стержня ξ", "0,0735·hст/√mт", xi, "1", "(9-330)"),
            CalculationStep("k_skin", "Коэффициент вытеснения тока kв.т", "Sст / Sр", k_skin, "1", "(9-337)"),
            CalculationStep("i_start_ratio", "Кратность пускового тока Iп/Iн", "Iп1 / I1н", i_start_ratio, "о.е.", "(9-375)"),
            CalculationStep("m_start_ratio", "Кратность пускового момента Mп/Mн", "3·I''п2^2·r''2п·(1-sн)/P2", m_start_ratio, "о.е.", "(9-377)"),
        ]
    )

    res = StartingResult(
        xi=xi,
        phi=phi,
        psi=psi,
        penetration_depth_mm=hp,
        k_skin_resistance=k_skin,
        r2_start_prime_20_ohm=r2_start_prime,
        lambda_p2_start=lp2_start,
        lambda_total2_start=l2_start,
        x_var_start_ohm=x_var,
        x_fixed_start_ohm=x_fixed,
        r_k_start_ohm=r_kp,
        x_k_start_ohm=x_kp,
        z_k_start_ohm=z_kp,
        i_start_a=i1_start,
        i_start_ratio=i_start_ratio,
        m_start_ratio=m_start_ratio,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def calc_thermal_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    circuit: CircuitResult,
    operating: OperatingResult,
    choices: DesignChoices,
) -> StageOutcome[ThermalResult]:
    """§9-13 IP44/IC0141 partial thermal stage (verified losses, v2, α1/αв, Δt'1; finned frame & vent NOT_EVALUATED)."""
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    m1 = spec.phases
    class_limit = _CLASS_LIMIT_C[spec.insulation_class]
    m_t_hot = 1.0 + 0.004 * (class_limit - 20.0)
    k_air = float(choices.thermal_k_air) if choices.thermal_k_air is not None else 0.21  # Table 9-25 IP44 2p=4: 0.20..0.22
    lam_eq = choices.thermal_lambda_eq
    iso_factor = choices.insulation_one_sided_factor

    i1 = operating.nominal.i1_a
    i2_pp = operating.nominal.i2_circuit_a
    p_m1_hot = m1 * i1 * i1 * m_t_hot * circuit.r1_20_ohm
    p_m2_hot = m1 * i2_pp * i2_pp * m_t_hot * circuit.r2_prime_20_ohm

    v2 = math.pi * dims.dn2_mm * operating.nominal.speed_rpm / 60000.0
    try:
        a1 = float(choices.thermal_alpha1_override) if choices.thermal_alpha1_override is not None else curves.evaluate_curve("9-24_b_1", v2).value
        _ = float(choices.thermal_alphav_override) if choices.thermal_alphav_override is not None else curves.evaluate_curve("9-25_b_1", v2).value
    except ValueError as exc:
        checks.append(CheckResult(id="THERMAL_CURVE_DOMAIN", title="Область тепловых кривых IP44 (рис. 9-24б/9-25б)", severity=CheckSeverity.UNSUPPORTED, message=str(exc)))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    sp1 = math.pi * dims.d1_mm * dims.l1_mm
    b_avg = 0.5 * (stator.bp1_mm + (stator.bp1_outer_mm or stator.bp1_mm))
    sip1 = dims.z1 * 2.0 * (stator.hp1_mm + b_avg) * dims.l1_mm
    sl1 = 4.0 * math.pi * dims.d1_mm * stator.l_turn1_mm

    slot_share1 = 2.0 * dims.l1_mm / stator.l_avg1_mm
    end_share1 = 2.0 * stator.l_end1_mm / stator.l_avg1_mm
    pp1 = k_air * (p_m1_hot * slot_share1 + operating.p_steel_w) / sp1
    pip1 = (p_m1_hot * slot_share1) / sip1
    pl1 = (p_m1_hot * end_share1) / sl1

    dtp1 = pp1 / a1
    bi1 = stator.bi1_two_sides_mm * iso_factor
    dtip1 = pip1 * bi1 / lam_eq
    dtl1 = pl1 / a1
    dtil1 = pl1 * (0.4 * iso_factor) / lam_eq
    dt1_p = (dtp1 + dtip1) * slot_share1 + (dtl1 + dtil1) * end_share1

    # Full finned-housing heat transfer (Fig. 9-26, (9-385), (9-391), (9-394)) and external fan ventilation
    # ((5-42)-(5-45)) are not yet digitized — report NOT_EVALUATED honestly instead of fabricating numbers.
    checks.append(
        CheckResult(
            id="ADKZ_THERMAL_HOUSING_MODEL",
            title="Тепловой расчёт оребрённой станины IP44 и вентиляции",
            severity=CheckSeverity.NOT_EVALUATED,
            actual=f"Δt'1={dt1_p:.1f} °C",
            limit=f"класс {spec.insulation_class} ≤ {class_limit:.0f} °C",
            message="Требуются рис. 9-26, геометрия рёбер станины (9-385) и расчёт вентиляции (5-42)–(5-45)",
            source="§9-13, рис. 9-26, (9-385), (5-42)–(5-45)",
        )
    )

    steps.extend(
        [
            CalculationStep("v2", "Окружная скорость ротора v2", "π·Dн2·nн/60000", v2, "м/с", "(9-389)"),
            CalculationStep("dt1_over_air", "Перепад температуры обмотки статора Δt'1", "(9-386)–(9-397)", dt1_p, "°C", "(9-397)"),
        ]
    )

    res = ThermalResult(
        p_m1_hot_w=p_m1_hot,
        p_m2_hot_w=p_m2_hot,
        v2_m_s=v2,
        dt_air_c=None,
        dt_stator_over_air_c=dt1_p,
        dt_stator_c=None,
        stator_temp_c=None,
        dt_rotor_over_air_c=None,
        dt_rotor_c=None,
        rotor_temp_c=None,
        class_limit_c=class_limit,
        air_flow_required_m3_s=None,
        air_flow_actual_m3_s=None,
        air_head_pa=None,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))


def calc_mechanical_cage(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorCageResult,
    choices: DesignChoices,
) -> StageOutcome[MechanicalResult]:
    steps: list[CalculationStep] = []

    d_bare = stator.wire_a_mm
    d_ins = d_bare + stator.wire_insulation_double_mm
    m_m1 = (
        (7.55 + 1.35 * (d_ins / d_bare) ** 2)
        * dims.z1
        * (stator.conductors_per_slot / 2.0)
        * stator.l_avg1_mm
        * stator.elementary_wires
        * stator.wire_area_mm2
        * 1e-6
    )
    # Cast aluminium cage with 15% fan-blade allowance (Goldberg (9-418))
    m_al = 1.15 * 2.7 * (dims.z2 * rotor.bar_area_mm2 * dims.l2_mm + 2.0 * math.pi * rotor.ring_mean_diameter_mm * rotor.ring_area_mm2) * 1e-6

    slot_area1 = 0.5 * (stator.bp1_mm + (stator.bp1_outer_mm or stator.bp1_mm)) * stator.hp1_mm
    slot_area2 = rotor.bar_area_mm2
    m_steel_stator = (
        7.8
        * dims.l1_mm
        * dims.kc
        * max(0.0, 0.25 * math.pi * (dims.dn1_mm**2 - dims.d1_mm**2) - dims.z1 * slot_area1)
        * 1e-6
    )
    m_steel_rotor = (
        7.8
        * dims.l2_mm
        * dims.kc
        * max(0.0, 0.25 * math.pi * (dims.dn2_mm**2 - dims.d2_mm**2) - dims.z2 * slot_area2)
        * 1e-6
    )
    m_steel = (
        7.8
        * dims.l1_mm
        * dims.kc
        * (0.785 * (dims.dn1_mm**2 - dims.d2_mm**2) - dims.z1 * slot_area1 - dims.z2 * slot_area2)
        * 1e-6
    )
    m_i1 = (
        1.35
        * (dims.l1_mm + 20.0)
        * (2.0 * stator.hp1_mm + (stator.bp1_outer_mm or stator.bp1_mm) + stator.bp1_mm)
        * (0.5 * stator.bi1_two_sides_mm)
        * dims.z1
        * 1e-6
    )
    kk1, kk2 = (1.0, 4.0) if choices.k_mk_pair == (1.0, 13.0) else choices.k_mk_pair
    m_struct = kk1 * (dims.dn1_mm**2) * dims.l1_mm * 1e-6 + kk2 * (dims.dn1_mm**1.6) * 1e-3
    m_total = m_m1 + m_al + m_steel + m_i1 + m_struct
    inertia = choices.k_j_inertia * (dims.dn2_mm**4) * dims.l2_mm * 1e-12

    steps.extend(
        [
            CalculationStep("m_m1", "Масса меди статора с изоляцией", "(9-416)", m_m1, "кг", "(9-416)"),
            CalculationStep("m_al", "Масса литого алюминия ротора", "(9-418)", m_al, "кг", "(9-418)"),
            CalculationStep("m_steel", "Масса активной стали", "(9-420)", m_steel, "кг", "(9-420)"),
            CalculationStep("m_total", "Общая масса двигателя mдв", "(9-434)", m_total, "кг", "(9-434)"),
            CalculationStep("inertia", "Момент инерции ротора Jи.д", "0,60·Dн2^4·l2·10^-12", inertia, "кг·м²", "(9-415)"),
        ]
    )

    res = MechanicalResult(
        stator_copper_kg=m_m1,
        rotor_copper_kg=m_al,
        active_steel_kg=m_steel,
        stator_insulation_kg=m_i1,
        rotor_insulation_kg=0.0,
        structural_kg=m_struct,
        total_mass_kg=m_total,
        inertia_kg_m2=inertia,
        stator_steel_kg=m_steel_stator,
        rotor_steel_kg=m_steel_rotor,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=())
