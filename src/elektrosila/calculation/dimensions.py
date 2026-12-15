"""§9-2–9-3 Main dimensions, cores, air gap, and preliminary electromagnetic loads."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    DesignChoices,
    DimensionsResult,
    MotorSpec,
    StageOutcome,
)
from ..reference import catalog, curves

# Table 9-10: axial ventilation channels in rotor core (count, diameter_mm)
AXIAL_DUCTS_TABLE: dict[int, dict[int, tuple[int, float]]] = {
    250: {4: (10, 20.0), 6: (10, 30.0), 8: (12, 30.0), 10: (12, 30.0), 12: (12, 30.0)},
    280: {4: (12, 32.0), 6: (12, 40.0), 8: (12, 40.0), 10: (14, 40.0), 12: (14, 40.0)},
    315: {4: (12, 40.0), 6: (12, 40.0), 8: (12, 40.0), 10: (14, 40.0), 12: (14, 40.0)},
    355: {4: (12, 50.0), 6: (12, 50.0), 8: (12, 50.0), 10: (14, 50.0), 12: (14, 50.0)},
    400: {4: (12, 55.0), 6: (12, 65.0), 8: (12, 75.0), 10: (14, 75.0), 12: (14, 75.0)},
    450: {4: (12, 65.0), 6: (12, 75.0), 8: (12, 90.0), 10: (14, 90.0), 12: (14, 90.0)},
}


def _round_core_length(l1_eff: float) -> float:
    return float(round(l1_eff)) if l1_eff < 100.0 else float(5 * round(l1_eff / 5.0))


def _table_9_3_d1(dn1: float, poles: int) -> float:
    if poles == 4:
        return 0.68 * dn1 - 5.0 if dn1 <= 520.0 else 0.56 * dn1 + 60.0
    if poles == 6:
        return 0.72 * dn1 - 3.0 if dn1 <= 590.0 else 0.60 * dn1 + 82.0
    if poles == 8:
        return 0.72 * dn1 - 3.0 if dn1 <= 590.0 else 0.60 * dn1 + 100.0
    if poles in (10, 12):
        return 0.60 * dn1 + 110.0
    raise ValueError(f"Table 9-3 unsupported poles={poles} for ADFR")


def _table_9_5_load_factors(dn1: float, poles: int) -> tuple[float, float]:
    if poles == 4:
        return 1.0, 1.0
    if 250.0 < dn1 <= 500.0:
        return {6: 0.90, 8: 0.84, 10: 0.72, 12: 0.72}[poles], {6: 1.02, 8: 1.02, 10: 1.04, 12: 1.04}[poles]
    if 500.0 < dn1 <= 700.0:
        return {6: 0.89, 8: 0.84, 10: 0.72, 12: 0.72}[poles], {6: 1.02, 8: 1.02, 10: 1.04, 12: 1.04}[poles]
    if 700.0 < dn1 <= 990.0:
        return {6: 0.90, 8: 0.88, 10: 0.85, 12: 0.85}[poles], {6: 0.97, 8: 0.94, 10: 0.925, 12: 0.925}[poles]
    raise ValueError(f"Table 9-5 unsupported Dn1={dn1}, 2p={poles}")


def _is_strict_int(val: object) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def _is_finite_real(val: object) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val)


def _validate_physical_choices(choices: DesignChoices) -> str | None:
    strict_positive_ints = (
        ("shaft_height_mm", choices.shaft_height_mm),
        ("z1", choices.z1),
        ("z2", choices.z2),
        ("coil_pitch_slots", choices.coil_pitch_slots),
        ("parallel_branches", choices.parallel_branches),
        ("conductors_per_slot", choices.conductors_per_slot),
        ("stator_ca", choices.stator_ca),
        ("stator_cb", choices.stator_cb),
        ("stator_width_conductors", choices.stator_width_conductors),
        ("rotor_elementary_count", choices.rotor_elementary_count),
    )
    for name, val in strict_positive_ints:
        if val is not None and (not _is_strict_int(val) or val <= 0):
            return f"Параметр {name}={val!r} должен быть положительным целым числом"

    if choices.stator_layers is not None and (not _is_strict_int(choices.stator_layers) or choices.stator_layers not in (1, 2)):
        return f"Параметр stator_layers={choices.stator_layers!r} должен быть целым 1 или 2"
    if choices.winding_insertion not in ("manual", "machine"):
        return f"winding_insertion={choices.winding_insertion!r} должен быть 'manual' или 'machine'"

    positive_optional = (
        ("dn1_mm", choices.dn1_mm),
        ("d1_mm", choices.d1_mm),
        ("l1_mm", choices.l1_mm),
        ("l2_mm", choices.l2_mm),
        ("delta_mm", choices.delta_mm),
        ("d2_mm", choices.d2_mm),
        ("a1_preliminary_a_cm", choices.a1_preliminary_a_cm),
        ("b_delta_preliminary_t", choices.b_delta_preliminary_t),
        ("b_c1_t", choices.b_c1_t),
        ("b_z1_max_t", choices.b_z1_max_t),
        ("b_z2_max_t", choices.b_z2_max_t),
        ("wedge_height_stator_mm", choices.wedge_height_stator_mm),
        ("wedge_height_rotor_mm", choices.wedge_height_rotor_mm),
        ("rotor_slot_depth_mm", choices.rotor_slot_depth_mm),
        ("k_mx", choices.k_mx),
        ("thermal_k_air", choices.thermal_k_air),
        ("thermal_alpha1_override", choices.thermal_alpha1_override),
        ("thermal_alphav_override", choices.thermal_alphav_override),
        ("thermal_alpha2_override", choices.thermal_alpha2_override),
    )
    for name, val in positive_optional:
        if val is not None and (not _is_finite_real(val) or val <= 0.0):
            return f"Параметр {name}={val!r} должен быть положительным конечным числом"
    for name, val in (("eta_preliminary", choices.eta_preliminary), ("cos_phi_preliminary", choices.cos_phi_preliminary)):
        if val is not None and (not _is_finite_real(val) or not (0.0 < val <= 1.0)):
            return f"Параметр {name}={val!r} должен лежать в (0, 1]"
    if choices.k_n is not None and (not _is_finite_real(choices.k_n) or not (0.0 < choices.k_n <= 1.2)):
        return f"Параметр k_n={choices.k_n!r} вне (0, 1.2]"
    for name, val in (
        ("m_t", choices.m_t),
        ("m_t_prime", choices.m_t_prime),
        ("insulation_one_sided_factor", choices.insulation_one_sided_factor),
        ("thermal_lambda_eq", choices.thermal_lambda_eq),
        ("k_j_inertia", choices.k_j_inertia),
    ):
        if not _is_finite_real(val) or val <= 0.0:
            return f"Параметр {name}={val!r} должен быть > 0"
    if choices.axial_ducts_count is not None and (not _is_strict_int(choices.axial_ducts_count) or choices.axial_ducts_count < 0):
        return f"axial_ducts_count={choices.axial_ducts_count!r} должен быть целым >= 0"
    if choices.axial_duct_diameter_mm is not None and (
        not _is_finite_real(choices.axial_duct_diameter_mm) or choices.axial_duct_diameter_mm < 0.0
    ):
        return f"axial_duct_diameter_mm={choices.axial_duct_diameter_mm!r} не может быть отрицательным"
    if not _is_strict_int(choices.radial_ducts_count) or choices.radial_ducts_count < 0:
        return f"radial_ducts_count={choices.radial_ducts_count!r} должен быть целым >= 0"
    if choices.radial_ducts_count > 0 and (
        not _is_finite_real(choices.radial_duct_width_mm) or choices.radial_duct_width_mm <= 0.0
    ):
        return f"radial_duct_width_mm={choices.radial_duct_width_mm!r} должен быть > 0"
    return None


def calc_dimensions(spec: MotorSpec, choices: DesignChoices) -> StageOutcome[DimensionsResult]:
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
    if spec.rotor_type != "wound":
        return fail_out("ROTOR_TYPE", "Тип ротора", "В MVP реализована ветвь АДФР (rotor_type='wound')")
    if abs(spec.frequency_hz - 50.0) > 1e-9:
        return fail_out("FREQUENCY_50HZ", "Частота сети", f"Методика гл. 9 ограничена 50 Гц (задано {spec.frequency_hz} Гц)")
    if choices.stator_layers is not None and choices.stator_layers != 2:
        return fail_out("STATOR_LAYERS_ADFR", "Число слоёв обмотки статора АДФР", f"Ветвь АДФР поддерживает только двухслойную обмотку (задано {choices.stator_layers})")
    if choices.radial_ducts_count > 0:
        return fail_out(
            "RADIAL_VENTILATION_NEEDED",
            "Радиальные вентиляционные каналы",
            f"Задано radial_ducts_count={choices.radial_ducts_count}: ветвь радиальной вентиляции ((9-119), (9-264), (5-40)) пока не поддерживается",
        )
    if (spec.ip, spec.cooling, spec.insulation_class) != ("IP23", "IC01", "F"):
        return fail_out("PROFILE_ADFR", "Профиль АДФР", "Текущая ветвь поддерживает IP23 / IC01 / класс изоляции F")
    if spec.connection not in ("delta", "star"):
        return fail_out("CONNECTION", "Схема соединения", "Допустимы только 'delta' или 'star'", CheckSeverity.ERROR)
    if spec.speed_kind not in ("synchronous", "nominal_loaded"):
        return fail_out("SPEED_KIND", "Тип скорости", "speed_kind должен быть 'synchronous' или 'nominal_loaded'", CheckSeverity.ERROR)

    poles = spec.poles
    if poles is None:
        if spec.speed_kind == "nominal_loaded":
            return fail_out("POLES_REQUIRED", "Число полюсов", "При задании номинальной скорости укажите poles (2p)", CheckSeverity.ERROR)
        p_raw = 120.0 * spec.frequency_hz / spec.speed_rpm
        if abs(p_raw - round(p_raw)) > 1e-9 or int(round(p_raw)) not in (4, 6, 8, 10, 12):
            return fail_out("SYNC_SPEED_POLES", "Синхронная частота вращения", f"n_s={spec.speed_rpm} не соответствует 2p∈{{4,6,8,10,12}} для АДФР")
        poles = int(round(p_raw))
    if poles not in (4, 6, 8, 10, 12):
        return fail_out("POLES_SUPPORTED", "Число полюсов АДФР", f"2p={poles} отсутствует в таблице 9-1 для АДФР")

    sync_rpm = 120.0 * spec.frequency_hz / poles
    steps.append(CalculationStep("sync_speed", "Синхронная частота вращения", "n_s = 120·f/(2p)", sync_rpm, "об/мин", "(9-1)"))

    if spec.speed_kind == "synchronous" and abs(sync_rpm - spec.speed_rpm) > 1e-6:
        return fail_out("SPEED_MISMATCH", "Соответствие скорости и полюсов", f"n_s={sync_rpm} != {spec.speed_rpm}", CheckSeverity.ERROR)
    if spec.speed_kind == "nominal_loaded" and not (0.0 < spec.speed_rpm < sync_rpm):
        return fail_out("LOADED_SPEED_RANGE", "Номинальная скорость", "Номинальная скорость должна быть в интервале (0, n_s)", CheckSeverity.ERROR)

    # Always verify Table 9-1 applicability regardless of whether shaft_height_mm is supplied
    rows = catalog.adfr_catalog_candidates(spec.p2_kw, sync_rpm)
    if not rows:
        return fail_out("CATALOG_NOT_LISTED", "Применимость по табл. 9-1", f"Нет сочетания P2={spec.p2_kw} кВт, n_s={sync_rpm} об/мин в табл. 9-1 (АДФР)")
    if choices.shaft_height_mm is not None:
        if choices.shaft_height_mm not in catalog.all_standard_heights():
            return fail_out("HEIGHT_STANDARD", "Высота оси вращения", f"h={choices.shaft_height_mm} отсутствует в табл. 9-2")
        min_cat_h = min(int(r["height_mm"]) for r in rows)
        if choices.shaft_height_mm < min_cat_h:
            return fail_out("HEIGHT_BELOW_CATALOG", "Высота оси вращения", f"h={choices.shaft_height_mm} меньше каталожной {min_cat_h} мм для {spec.p2_kw} кВт / {sync_rpm} об/мин")
        height_mm = int(choices.shaft_height_mm)
    else:
        height_mm = int(rows[0]["height_mm"])

    if not catalog.is_valid_voltage(spec.voltage_v, height_mm):
        return fail_out("VOLTAGE_ROW", "Номинальное напряжение", f"U={spec.voltage_v} В недопустимо для h={height_mm} мм")
    if height_mm >= 400 and spec.connection != "star":
        return fail_out("HV_STAR_REQUIRED", "Соединение ВН", "Для h≥400 мм (6000 В) требуется соединение звездой")

    phase_v = spec.voltage_v if spec.connection == "delta" else spec.voltage_v / math.sqrt(3.0)
    steps.append(CalculationStep("phase_voltage", "Фазное напряжение статора", "U1 = U_L (Δ) или U_L/√3 (Y)", phase_v, "В", "трёхфазная цепь"))

    prof = catalog.stator_profile(height_mm, poles)
    branch = int(prof["graph_branch"])
    dn1 = float(choices.dn1_mm) if choices.dn1_mm is not None else catalog.outer_diameter_mm(height_mm)
    d1 = float(choices.d1_mm) if choices.d1_mm is not None else _table_9_3_d1(dn1, poles)
    if d1 >= dn1:
        return fail_out("DIAMETER_ORDER", "Диаметры статора", f"D1={d1} >= Dн1={dn1}", CheckSeverity.ERROR)

    is_hv = spec.voltage_v >= 1000.0
    try:
        kn = float(choices.k_n) if choices.k_n is not None else curves.evaluate_kn(spec.p2_kw, poles).value
        eta_p = (
            float(choices.eta_preliminary)
            if choices.eta_preliminary is not None
            else curves.evaluate_eta(spec.p2_kw, poles, adfr_ip23=True, high_voltage=is_hv).value
        )
        cos_p = (
            float(choices.cos_phi_preliminary)
            if choices.cos_phi_preliminary is not None
            else curves.evaluate_cos_phi(spec.p2_kw, poles, adfr_ip23=True, high_voltage=is_hv).value
        )
        if choices.a1_preliminary_a_cm is not None and choices.b_delta_preliminary_t is not None:
            a1_p = float(choices.a1_preliminary_a_cm)
            bd_p = float(choices.b_delta_preliminary_t)
        else:
            a_ev, b_ev = curves.evaluate_load_curves(branch, dn1)
            ka, kb = _table_9_5_load_factors(dn1, poles)
            a1_p = float(choices.a1_preliminary_a_cm) if choices.a1_preliminary_a_cm is not None else a_ev.value * ka
            bd_p = float(choices.b_delta_preliminary_t) if choices.b_delta_preliminary_t is not None else b_ev.value * kb
    except ValueError as exc:
        return fail_out("PRELIMINARY_CURVE_DOMAIN", "Область оцифрованных кривых", str(exc))

    p_prime = kn * spec.p2_kw * 1e3 / (eta_p * cos_p)
    i1_p = spec.p2_kw * 1e3 / (3.0 * phase_v * eta_p * cos_p)

    lam_max_base = (1.33 - 0.00087 * dn1) if dn1 <= 700.0 else (1.56 - 0.00088 * dn1)
    k_lam = 1.0 if poles == 4 else 1.05 if poles == 6 else (1.10 if dn1 <= 700.0 else 1.15)
    lam_max = lam_max_base * k_lam

    kob1_p = float(choices.k_ob1_preliminary) if choices.k_ob1_preliminary is not None else 0.92
    if not (0.91 <= kob1_p <= 0.94):
        return fail_out("KOB1_RANGE", "Предварительный обмоточный коэффициент", f"kоб1'={kob1_p} вне [0.91, 0.94]", CheckSeverity.ERROR)

    l1_eff = 8.62e7 * p_prime / (d1 * d1 * sync_rpm * a1_p * bd_p * kob1_p)
    l1 = float(choices.l1_mm) if choices.l1_mm is not None else _round_core_length(l1_eff)
    nk_rad = int(choices.radial_ducts_count)
    bk_rad = float(choices.radial_duct_width_mm) if nk_rad > 0 else 0.0
    if l1 > 300.0 and nk_rad == 0 and choices.l1_mm is None:
        return fail_out("RADIAL_VENTILATION_NEEDED", "Радиальные вентиляционные каналы", f"l1={l1:.1f} мм > 300 мм: требуется разбиение на пакеты (с. 121–122)")

    lam = l1 / d1
    checks.append(
        CheckResult(
            id="LAMBDA_LIMIT",
            title="Относительная длина сердечника λ ≤ λmax",
            severity=CheckSeverity.PASS if lam <= lam_max + 1e-9 else CheckSeverity.FAIL,
            actual=round(lam, 3),
            limit=f"<= {lam_max:.3f}",
            source="табл. 9-6, 9-7",
            return_to=("k_ob1_preliminary", "shaft_height_mm"),
        )
    )

    kc = 0.97 if height_mm <= 250 else 0.95
    try:
        steel_grade = catalog.steel_grade_for_height(height_mm)
        delta = float(choices.delta_mm) if choices.delta_mm is not None else catalog.air_gap_mm(height_mm, poles)
        z1_cat, z2_cat = catalog.slot_pair(height_mm, poles)
    except ValueError as exc:
        return fail_out("DESIGN_TABLE_COVERAGE", "Применимость справочных таблиц 9-9 / 9-12", str(exc))

    dn2 = d1 - 2.0 * delta
    d2 = float(choices.d2_mm) if choices.d2_mm is not None else round(0.23 * dn1)
    if dn2 <= 0.0 or d2 >= dn2:
        return fail_out("ROTOR_DIAMETER_ORDER", "Диаметры ротора", f"Некорректные диаметры ротора D2={d2}, Dн2={dn2}", CheckSeverity.ERROR)
    l2 = float(choices.l2_mm) if choices.l2_mm is not None else (l1 + 5.0 if height_mm > 250 else l1)
    l1_steel = l1 - nk_rad * bk_rad
    l2_steel = l2 - nk_rad * bk_rad
    if l1_steel <= 0.0 or l2_steel <= 0.0:
        return fail_out(
            "RADIAL_DUCT_LENGTH",
            "Активная длина стали при радиальных каналах",
            f"l1_ст={l1_steel:.1f} мм, l2_ст={l2_steel:.1f} мм должны быть > 0",
            CheckSeverity.ERROR,
        )

    z1 = int(choices.z1) if choices.z1 is not None else z1_cat
    z2 = int(choices.z2) if choices.z2 is not None else z2_cat
    if z1 <= 0 or z2 <= 0:
        return fail_out("SLOT_COUNT_POSITIVE", "Число пазов", "z1 и z2 должны быть > 0", CheckSeverity.ERROR)
    q1 = z1 / (poles * 3.0)
    q2 = z2 / (poles * 3.0)

    def_ducts = AXIAL_DUCTS_TABLE.get(height_mm, {}).get(poles, (0, 0.0))
    nk2 = int(choices.axial_ducts_count) if choices.axial_ducts_count is not None else def_ducts[0]
    dk2_raw = float(choices.axial_duct_diameter_mm) if choices.axial_duct_diameter_mm is not None else def_ducts[1]
    # Zero axial ducts MUST force zero effective duct diameter across all downstream stages
    dk2 = 0.0 if nk2 == 0 else dk2_raw

    steps.extend(
        [
            CalculationStep("height", "Высота оси вращения", "h ← табл. 9-1", height_mm, "мм", "табл. 9-1"),
            CalculationStep("dn1", "Наружный диаметр статора", "Dн1 ← табл. 9-2", dn1, "мм", "табл. 9-2"),
            CalculationStep("d1", "Диаметр расточки статора", "D1 ← табл. 9-3", d1, "мм", "табл. 9-3"),
            CalculationStep("p_prime", "Расчётная мощность", "P' = kн·P2/(η'·cosφ')", p_prime, "В·А", "(1-11)"),
            CalculationStep("l1", "Длина сердечника статора", "l1 ≈ l1'", l1, "мм", "(1-30), §9-2"),
            CalculationStep("l2", "Длина сердечника ротора", "l2 = l1 + 5 (h > 250)", l2, "мм", "§9-3"),
            CalculationStep("lambda", "Относительная длина", "λ = l1 / D1", lam, "1", "(9-2)"),
            CalculationStep("delta", "Воздушный зазор", "δ ← табл. 9-9", delta, "мм", "табл. 9-9"),
            CalculationStep("dn2", "Наружный диаметр ротора", "Dн2 = D1 - 2δ", dn2, "мм", "(9-5)"),
            CalculationStep("d2", "Внутренний диаметр ротора", "D2 = 0,23·Dн1", d2, "мм", "(9-6)"),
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
        kc=kc,
        steel_grade=steel_grade,
        graph_branch=branch,
        stator_slot_form=str(prof["stator_slot_form"]),
        stator_winding_kind=str(prof["stator_winding"]),
        phase_voltage_v=phase_v,
        kn=kn,
        eta_preliminary=eta_p,
        cos_phi_preliminary=cos_p,
        p_prime_va=p_prime,
        i1_preliminary_a=i1_p,
        a1_preliminary_a_cm=a1_p,
        b_delta_preliminary_t=bd_p,
        k_ob1_preliminary=kob1_p,
        axial_ducts_count=nk2,
        axial_duct_diameter_mm=dk2,
        radial_ducts_count=nk_rad,
        radial_duct_width_mm=bk_rad,
        l1_steel_mm=l1_steel,
        l2_steel_mm=l2_steel,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
