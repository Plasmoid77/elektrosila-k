"""Stage 4 mechanical & structural engineering: shaft, bearings, fits, balancing, housing, ESKD BOM."""

from __future__ import annotations

import math

from ..domain import (
    BalancingResult,
    BearingSelection,
    BomItem,
    CalculationStep,
    CheckResult,
    CheckSeverity,
    ConstructionResult,
    DimensionsResult,
    FitToleranceEntry,
    HousingEnvelope,
    MechanicalResult,
    MotorSpec,
    OperatingResult,
    RotorCageResult,
    RotorWoundResult,
    ShaftResult,
    StageOutcome,
    StatorResult,
    TorqueResult,
)
from ..reference import catalog

# Standard GOST 12080 / IEC shaft extension diameters (mm)
_STD_SHAFT_D: tuple[float, ...] = (
    14.0, 16.0, 19.0, 22.0, 24.0, 28.0, 32.0, 38.0, 42.0, 48.0,
    55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 110.0, 120.0,
)

MU_0 = 4.0 * math.pi * 1e-7
E_STEEL_MPA = 2.05e5  # Steel 45 Young's modulus, MPa


def _select_bearing(
    d_bearing_mm: float,
    preferred_series: int,
    radial_load_n: float,
    rated_rpm: float,
) -> BearingSelection:
    rows = [b for b in catalog.bearings_gost_8338() if abs(float(b["d_mm"]) - d_bearing_mm) < 1e-6]
    if not rows:
        raise ValueError(f"GOST 8338-75: no bearing catalog entry for bore d={d_bearing_mm} mm")
    # Order preferred series first, then higher-capacity series 3xx as upgrade if L10h < 20000 h
    ordered = sorted(rows, key=lambda b: (0 if int(b["series"]) == preferred_series else 1, -float(b["c_dyn_kn"])))
    p_eq = max(1.2 * radial_load_n, 1.0)  # dynamic equivalent load with shock factor K_b=1.2
    chosen = ordered[0]
    chosen_l10h = -1.0
    for b in ordered:
        c_n = float(b["c_dyn_kn"]) * 1e3
        l10h = (1e6 / (60.0 * max(rated_rpm, 1.0))) * (c_n / p_eq) ** 3
        if l10h >= 20000.0:
            chosen = b
            chosen_l10h = l10h
            break
        if l10h > chosen_l10h:
            chosen = b
            chosen_l10h = l10h
    return BearingSelection(
        designation_gost=str(chosen["gost"]),
        designation_iso=str(chosen["iso"]),
        d_mm=float(chosen["d_mm"]),
        outer_d_mm=float(chosen["D_mm"]),
        width_mm=float(chosen["B_mm"]),
        c_dyn_kn=float(chosen["c_dyn_kn"]),
        c0_stat_kn=float(chosen["c0_stat_kn"]),
        n_lim_rpm=float(chosen["n_lim_rpm"]),
        mass_kg=float(chosen["mass_kg"]),
        radial_load_n=radial_load_n,
        equivalent_load_n=p_eq,
        life_l10h_hours=chosen_l10h,
    )


def calc_construction(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    operating: OperatingResult,
    torque: TorqueResult | None,
    mechanical: MechanicalResult,
    *,
    rotor_wound: RotorWoundResult | None = None,
    rotor_cage: RotorCageResult | None = None,
) -> StageOutcome[ConstructionResult]:
    """Compute shaft geometry/strength, GOST 8338 bearings, GOST 25347 fits, ISO 1940-1 balancing, housing & BOM."""
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def fail_out(cid: str, title: str, msg: str, severity: CheckSeverity = CheckSeverity.FAIL) -> StageOutcome[ConstructionResult]:
        checks.append(CheckResult(id=cid, title=title, severity=severity, message=msg))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    n_nom = max(operating.nominal.speed_rpm, 1.0)
    t_nom = 9550.0 * spec.p2_kw / n_nom
    m_ratio = torque.m_max_ratio if torque is not None else 2.0
    t_max = t_nom * m_ratio

    # 1. Stepped shaft diameters (Steel 45 GOST 1050, allowable preliminary torsion tau = 25 MPa)
    # Require strict shoulder steps: d_ext < d_bearing < d_core.
    d_core = dims.d2_mm
    d_min_torsion = (16.0 * t_nom * 1e3 / (math.pi * 25.0)) ** (1.0 / 3.0)
    target_ext = max(d_min_torsion, 0.45 * d_core)
    if not any(d <= 0.85 * d_core for d in _STD_SHAFT_D):
        return fail_out(
            "SHAFT_CORE_SEAT_TOO_SMALL",
            "Посадочный диаметр вала D2",
            f"D2={d_core:.1f} мм слишком мал для стандартного ступенчатого вала dк < dп < D2",
            CheckSeverity.FAIL,
        )
    bearing_bores = sorted({float(b["d_mm"]) for b in catalog.bearings_gost_8338()})
    strict_bores = [b for b in bearing_bores if b < d_core]
    if not strict_bores:
        return fail_out(
            "SHAFT_BEARING_SEAT",
            "Посадочная шейка подшипника",
            f"Нет стандартного подшипника ГОСТ 8338-75 с d < D2={d_core:.1f} мм",
            CheckSeverity.UNSUPPORTED,
        )
    max_allowed_ext = min(0.85 * d_core, strict_bores[-1] - 1e-6)
    fitting_ext = [d for d in _STD_SHAFT_D if d <= max_allowed_ext]
    if not fitting_ext:
        return fail_out(
            "SHAFT_CORE_SEAT_TOO_SMALL",
            "Посадочный диаметр вала D2",
            f"D2={d_core:.1f} мм слишком мал для стандартного ступенчатого вала dк < dп < D2",
            CheckSeverity.FAIL,
        )
    # Candidate extension diameters >= target_ext; step up if needed to satisfy key crushing at T_nom and T_max
    # while preserving a strict bearing shoulder step d_ext < d_bearing < d_core.
    std_key_lengths = catalog.key_standard_lengths_gost_23360()
    cand_exts = [d for d in fitting_ext if d >= target_ext] or [fitting_ext[-1]]
    chosen_tuple: tuple[float, float, float, float, float, float, float, float, float] | None = None
    for d_ext_try in cand_exts:
        try:
            kr = catalog.key_gost_23360(d_ext_try)
        except ValueError:
            continue
        kb = float(kr["b_mm"])
        kh = float(kr["h_mm"])
        kt1 = float(kr["t1_mm"])
        kl_min = float(kr["l_min_mm"])
        kl_max = float(kr["l_max_mm"])
        le = float(min(max(5.0 * round(2.0 * d_ext_try / 5.0), kl_min + 10.0, 30.0), 210.0))
        allowed_kl = [L for L in std_key_lengths if kl_min <= L <= min(le - 10.0, kl_max)]
        kl = allowed_kl[-1] if allowed_kl else kl_min
        k_eff = max(kl - kb, 4.0)
        sc = 2.0 * t_nom * 1e3 / (d_ext_try * max(kh - kt1, 1.0) * k_eff)
        sc_max = 2.0 * t_max * 1e3 / (d_ext_try * max(kh - kt1, 1.0) * k_eff)
        chosen_tuple = (d_ext_try, le, kb, kh, kt1, kl, sc, sc_max, k_eff)
        if sc <= 100.0 and sc_max <= 180.0:
            break

    if chosen_tuple is None:
        return fail_out(
            "KEY_GOST_COVERAGE",
            "Шпонка ГОСТ 23360-78",
            f"Нет стандартной шпонки ГОСТ 23360-78 для dк={cand_exts[0]:g} мм",
            CheckSeverity.UNSUPPORTED,
        )
    d_ext, l_ext, key_b, key_h, key_t1, key_len, sigma_crush, sigma_crush_max, _ = chosen_tuple

    valid_bores = [b for b in strict_bores if d_ext < b <= 0.92 * d_core]
    if not valid_bores:
        valid_bores = [b for b in strict_bores if b > d_ext]
    d_bearing = valid_bores[0]

    checks.append(
        CheckResult(
            id="SHAFT_SHOULDER_STEP",
            title="Ступенчатость вала dк < dп < D2",
            severity=CheckSeverity.PASS if (d_ext < d_bearing < d_core) else CheckSeverity.FAIL,
            actual=f"{d_ext:g} / {d_bearing:g} / {d_core:.1f} мм",
            limit="dк < dп < D2 (строгая ступень)",
            source="ГОСТ 12080, конструирование валов",
        )
    )

    # 2. Keyway (GOST 23360-78) nominal & overload crushing checks
    checks.extend(
        [
            CheckResult(
                id="KEY_CRUSHING_STRESS",
                title="Напряжение смятия шпонки (номинал) σсм ≤ 100 МПа",
                severity=CheckSeverity.PASS if sigma_crush <= 100.0 else CheckSeverity.FAIL,
                actual=round(sigma_crush, 1),
                limit="<= 100 МПа (Сталь 45)",
                source="ГОСТ 23360-78",
            ),
            CheckResult(
                id="KEY_CRUSHING_OVERLOAD",
                title="Напряжение смятия шпонки при Tmax σсм.max ≤ 180 МПа",
                severity=CheckSeverity.PASS if sigma_crush_max <= 180.0 else CheckSeverity.FAIL,
                actual=round(sigma_crush_max, 1),
                limit="<= 180 МПа (пиковая перегрузка, Сталь 45)",
                source="ГОСТ 23360-78",
            ),
        ]
    )

    # 3. Axial bearing span & preliminary bearing dimensions (account for BOTH stator and rotor axial overhangs)
    preferred_series = 3 if dims.height_mm >= 90 else 2
    probe_brg = _select_bearing(d_bearing, preferred_series, 500.0, n_nom)
    rotor_end_overhang = (
        rotor_wound.l_turn2_mm
        if rotor_wound is not None
        else ((rotor_cage.ring_width_mm + 20.0) if rotor_cage is not None else 30.0)
    )
    half_active_axial = max(0.5 * dims.l1_mm + stator.l_turn1_mm, 0.5 * dims.l2_mm + rotor_end_overhang)
    axial_clearance = max(18.0, 0.06 * dims.dn1_mm)
    shield_t = max(10.0, round(0.03 * dims.dn1_mm))
    bearing_span = round(2.0 * (half_active_axial + axial_clearance) + probe_brg.width_mm, 1)
    slip_ring_len = round(1.1 * d_bearing + 55.0, 1) if spec.rotor_type == "wound" else 20.0
    journal_total_len = max(bearing_span - dims.l2_mm + probe_brg.width_mm + 2.0 * shield_t, 20.0)
    total_length = round(bearing_span + probe_brg.width_mm + 2.0 * shield_t + l_ext + slip_ring_len, 1)

    # 4. Shaft & rotor masses (matches stepped shaft geometry: d_core over l2, d_bearing over journals+shields, d_ext over DE+NDE ends)
    vol_shaft_mm3 = (
        0.25 * math.pi * d_core**2 * dims.l2_mm
        + 0.25 * math.pi * d_bearing**2 * journal_total_len
        + 0.25 * math.pi * d_ext**2 * (l_ext + slip_ring_len)
    )
    m_shaft_kg = 7.85 * vol_shaft_mm3 * 1e-6
    m_rotor_steel = mechanical.rotor_steel_kg if mechanical.rotor_steel_kg > 0.0 else 0.42 * mechanical.active_steel_kg
    m_rotor_total = m_rotor_steel + mechanical.rotor_copper_kg + mechanical.rotor_insulation_kg + m_shaft_kg
    g_rotor_n = 9.81 * m_rotor_total

    # One-sided magnetic pull at 10% static air-gap eccentricity (Behrend/Goldberg)
    eps = 0.10
    f_mag_n = (math.pi / (8.0 * MU_0)) * (stator.b_delta_t**2) * (dims.dn2_mm * 1e-3) * (dims.l2_mm * 1e-3) * eps
    f_total_n = g_rotor_n + f_mag_n

    # 5. Bending, equivalent von Mises stress, fatigue safety factor (Steel 45)
    m_bend_nm = f_total_n * (bearing_span * 1e-3) / 4.0
    sigma_b = 32.0 * m_bend_nm * 1e3 / (math.pi * d_bearing**3)
    tau_t = 16.0 * t_nom * 1e3 / (math.pi * d_bearing**3)
    sigma_eq = math.hypot(sigma_b, math.sqrt(3.0) * tau_t)
    # Endurance limit Steel 45: sigma_-1 = 270 MPa, surface/size factor 0.78, notch K_sigma = 1.8
    allowable_fatigue = 270.0 * 0.78 / 1.8
    safety_factor = allowable_fatigue / max(sigma_eq, 1e-6)

    checks.append(
        CheckResult(
            id="SHAFT_FATIGUE_SAFETY",
            title="Запас усталостной прочности вала nσ ≥ 1,5",
            severity=CheckSeverity.PASS if safety_factor >= 1.5 else CheckSeverity.FAIL,
            actual=round(safety_factor, 2),
            limit=">= 1.50 (Сталь 45)",
            source="ГОСТ 1050, расчёт вала на прочность",
        )
    )

    # 6. Static shaft deflection f <= 0.10 * delta and first critical speed n_kr >= 1.30 * n_s
    # Exact piecewise Euler-Bernoulli / Mohr integral for symmetric stepped shaft:
    # outer bearing segments [0, a] and [L-a, L] have I_b = pi*d_b^4/64; central core segment [a, L-a] has I_c = pi*d_c^4/64.
    i_b = math.pi * d_bearing**4 / 64.0
    i_c = math.pi * d_core**4 / 64.0
    l_core_eff = min(max(dims.l2_mm, 0.0), bearing_span)
    a_seg = 0.5 * (bearing_span - l_core_eff)
    compliance_mm_per_n = (8.0 * (a_seg**3) / i_b + (bearing_span**3 - 8.0 * (a_seg**3)) / i_c) / (48.0 * E_STEEL_MPA)
    deflection_mm = f_total_n * compliance_mm_per_n
    deflection_limit_mm = 0.10 * dims.delta_mm
    f_grav_mm = g_rotor_n * compliance_mm_per_n
    n_crit_rpm = (30.0 / math.pi) * math.sqrt(9810.0 / max(f_grav_mm, 1e-9))
    crit_ratio = n_crit_rpm / dims.sync_rpm

    checks.extend(
        [
            CheckResult(
                id="SHAFT_DEFLECTION",
                title="Статический прогиб вала f ≤ 0,1·δ",
                severity=CheckSeverity.PASS if deflection_mm <= deflection_limit_mm else CheckSeverity.FAIL,
                actual=round(deflection_mm, 4),
                limit=f"<= {deflection_limit_mm:.4f} мм (0,1·δ)",
                source="§6-2, проверка жёсткости вала",
            ),
            CheckResult(
                id="SHAFT_CRITICAL_SPEED",
                title="Запас по критической частоте вращения nкр/nс ≥ 1,3",
                severity=CheckSeverity.PASS if crit_ratio >= 1.30 else CheckSeverity.FAIL,
                actual=round(crit_ratio, 2),
                limit=">= 1.30 (жёсткий вал)",
                source="§6-2, расчёт критической скорости",
            ),
        ]
    )

    # 7. Bearings (GOST 8338-75): radial load, life L10h >= 20000 h, speed limit
    radial_per_brg = 0.5 * f_total_n
    brg = _select_bearing(d_bearing, preferred_series, radial_per_brg, n_nom)
    checks.extend(
        [
            CheckResult(
                id="BEARING_LIFE_L10H",
                title="Ресурс подшипников L10h ≥ 20 000 ч",
                severity=CheckSeverity.PASS if brg.life_l10h_hours >= 20000.0 else CheckSeverity.FAIL,
                actual=round(brg.life_l10h_hours, 0),
                limit=">= 20000 ч (ГОСТ 8338-75)",
                source="ISO 281 / ГОСТ 18855",
            ),
            CheckResult(
                id="BEARING_SPEED_LIMIT",
                title="Предельная частота вращения подшипника nс ≤ nпред",
                severity=CheckSeverity.PASS if dims.sync_rpm <= brg.n_lim_rpm else CheckSeverity.FAIL,
                actual=dims.sync_rpm,
                limit=f"<= {brg.n_lim_rpm:.0f} об/мин ({brg.designation_gost}/{brg.designation_iso})",
                source="ГОСТ 8338-75",
            ),
        ]
    )

    # 8. Fits & tolerances (GOST 25347-2013)
    fits = (
        FitToleranceEntry("Сердечник статора — станина", dims.dn1_mm, "H7/js6", "Посадка сердечника статора в корпус"),
        FitToleranceEntry("Сердечник ротора — вал", d_core, "H7/k6", "Натяг ротора на валу (или со шпонкой)"),
        FitToleranceEntry("Внутреннее кольцо подшипника — вал", d_bearing, "k6" if d_bearing <= 100.0 else "m6", "Циркуляционное нагружение кольца"),
        FitToleranceEntry("Наружное кольцо подшипника — щит", brg.outer_d_mm, "H7", "Местное нагружение наружного кольца"),
        FitToleranceEntry("Подшипниковый щит — станина (замок)", round(dims.dn1_mm + 8.0, 1), "H7/h6", "Центрирующий замок щита"),
        FitToleranceEntry("Выходной конец вала — полумуфта", d_ext, "k6" if d_ext <= 50.0 else "m6", "ГОСТ 12080"),
        FitToleranceEntry("Шпоночное соединение (паз вала)", key_b, "N9/h9", f"Шпонка {key_b:g}×{key_h:g} ГОСТ 23360-78"),
    )

    # 9. Rotor dynamic balancing (GOST ISO 1940-1-2007)
    grade = "G2.5" if dims.sync_rpm >= 1500.0 else "G6.3"
    g_val = 2.5 if grade == "G2.5" else 6.3
    omega = math.pi * dims.sync_rpm / 30.0
    e_per_um = 1000.0 * g_val / omega
    u_per_plane = 0.5 * m_rotor_total * e_per_um
    balancing = BalancingResult(
        grade=grade,
        rotor_mass_kg=round(m_rotor_total, 2),
        service_rpm=dims.sync_rpm,
        e_per_um=round(e_per_um, 2),
        u_per_plane_g_mm=round(u_per_plane, 1),
    )

    # 10. Frame & end-shield envelope (guarantee strict radial clearance below frame for mounting feet)
    r_dn1 = 0.5 * dims.dn1_mm
    h_axis = float(dims.height_mm)
    radial_avail = h_axis - r_dn1
    max_wall_for_feet = max(4.0, math.floor(0.55 * radial_avail)) if radial_avail > 6.0 else max(4.0, math.floor(0.5 * max(radial_avail, 4.0)))
    wall_t = float(min(max(6.0, round(0.035 * dims.dn1_mm)), max_wall_for_feet))
    frame_od = dims.dn1_mm + 2.0 * wall_t
    foot_clearance_mm = h_axis - 0.5 * frame_od
    checks.append(
        CheckResult(
            id="HOUSING_FOOT_CLEARANCE",
            title="Габарит корпуса и лап Rкорп < h",
            severity=CheckSeverity.PASS if foot_clearance_mm >= 4.0 else CheckSeverity.FAIL,
            actual=f"Rкорп={0.5 * frame_od:.1f} мм, h={h_axis:g} мм (запас {foot_clearance_mm:.1f} мм)",
            limit="h - Rкорп >= 4.0 мм",
            source="ГОСТ 13267 / габариты станины",
        )
    )
    frame_mat = "Чугун СЧ20 ГОСТ 1412-85" if dims.height_mm <= 250 else "Сталь Ст3сп ГОСТ 380-2005 (сварная)"
    foot_len = round(bearing_span * 0.72, 1)
    housing = HousingEnvelope(
        frame_outer_d_mm=frame_od,
        wall_thickness_mm=wall_t,
        shaft_height_mm=h_axis,
        foot_length_mm=foot_len,
        overall_length_mm=total_length,
        shield_thickness_mm=shield_t,
        material=frame_mat,
    )

    # 11. ESKD Bill of Materials (GOST 2.106) reconciled to mechanical mass balance
    kind_ru = "АДКЗ" if spec.rotor_type == "cage" else "АДФР"
    base_des = f"ЭСК-{kind_ru}-{spec.p2_kw:g}-{spec.voltage_v:g}"
    m_stator_steel = mechanical.stator_steel_kg if mechanical.stator_steel_kg > 0.0 else 0.58 * mechanical.active_steel_kg
    m_key_kg = round(7.85 * key_b * key_h * key_len * 1e-6, 3)
    rem_struct = mechanical.structural_kg - m_shaft_kg - 2.0 * brg.mass_kg - m_key_kg
    if rem_struct >= 0.5:
        m_frame_est = 0.60 * rem_struct
        m_shield_est = 0.175 * rem_struct
        m_aux_est = 0.05 * rem_struct
    else:
        checks.append(
            CheckResult(
                id="MASS_BALANCE_STRUCTURAL",
                title="Баланс конструктивной массы (станина/щиты ≥ 0,5 кг сверх вала и подшипников)",
                severity=CheckSeverity.FAIL,
                actual=round(rem_struct, 2),
                limit=">= 0.50 кг (проверьте k_mk_pair)",
                source="§9-14, ГОСТ 2.106",
            )
        )
        m_frame_est = max(0.55 * mechanical.structural_kg, 1.5)
        m_shield_est = max(0.18 * mechanical.structural_kg, 0.5)
        m_aux_est = max(0.05 * mechanical.structural_kg, 0.3)
    rotor_winding_name = "Клетка ротора литая (А5)" if spec.rotor_type == "cage" else "Обмотка фазного ротора"
    rotor_winding_mat = "Алюминий А5 ГОСТ 11069" if spec.rotor_type == "cage" else f"Медь М1 ({rotor_wound.bar_id if rotor_wound else 'стержни'})"

    bom_items = [
        BomItem(1, f"{base_des}.001", "Сердечник статора", f"Сталь {dims.steel_grade} ГОСТ 21427.2", 1, round(m_stator_steel, 2), round(m_stator_steel, 2), f"z1={dims.z1}, l1={dims.l1_mm:g} мм"),
        BomItem(2, f"{base_des}.002", "Сердечник ротора", f"Сталь {dims.steel_grade} ГОСТ 21427.2", 1, round(m_rotor_steel, 2), round(m_rotor_steel, 2), f"z2={dims.z2}, l2={dims.l2_mm:g} мм"),
        BomItem(3, f"{base_des}.003", "Вал ротора", "Сталь 45 ГОСТ 1050-2013", 1, round(m_shaft_kg, 2), round(m_shaft_kg, 2), f"dк={d_ext:g}, dп={d_bearing:g}, L={total_length:g} мм"),
        BomItem(4, f"{base_des}.004", "Обмотка статора с изоляцией", f"Провод {stator.wire_id}, кл. {spec.insulation_class}", 1, round(mechanical.stator_copper_kg + mechanical.stator_insulation_kg, 2), round(mechanical.stator_copper_kg + mechanical.stator_insulation_kg, 2), f"w1={stator.turns_per_phase}"),
        BomItem(5, f"{base_des}.005", rotor_winding_name, rotor_winding_mat, 1, round(mechanical.rotor_copper_kg + mechanical.rotor_insulation_kg, 2), round(mechanical.rotor_copper_kg + mechanical.rotor_insulation_kg, 2)),
        BomItem(6, f"{base_des}.006", "Станина (корпус) с лапами", frame_mat, 1, round(m_frame_est, 2), round(m_frame_est, 2), f"h={dims.height_mm} мм"),
        BomItem(7, f"{base_des}.007", "Щит подшипниковый (DE / NDE)", "Чугун СЧ20 ГОСТ 1412-85", 2, round(m_shield_est, 2), round(2.0 * m_shield_est, 2)),
        BomItem(8, "ГОСТ 8338-75", f"Подшипник {brg.designation_gost} (ISO {brg.designation_iso})", "ШХ15 ГОСТ 801", 2, brg.mass_kg, round(2.0 * brg.mass_kg, 3), f"{brg.d_mm:g}×{brg.outer_d_mm:g}×{brg.width_mm:g} мм"),
        BomItem(9, "ГОСТ 23360-78", f"Шпонка призматическая {key_b:g}×{key_h:g}×{key_len:g}", "Сталь 45 ГОСТ 1050", 1, m_key_kg, m_key_kg),
    ]
    if spec.rotor_type == "wound":
        bom_items.append(
            BomItem(10, f"{base_des}.008", "Узел контактных колец и щёткодержателей", "Бронза / электрографит", 1, round(m_aux_est, 2), round(m_aux_est, 2), f"Uк={rotor_wound.ring_voltage_v:.0f} В" if rotor_wound else "")
        )
    else:
        bom_items.append(
            BomItem(10, f"{base_des}.008", "Вентилятор наружного обдува и кожух", "Алюминий / сталь 08кп", 1, round(m_aux_est, 2), round(m_aux_est, 2), "IC0141")
        )

    shaft_res = ShaftResult(
        material="Сталь 45 ГОСТ 1050-2013",
        torque_nominal_nm=t_nom,
        torque_max_nm=t_max,
        d_extension_mm=d_ext,
        l_extension_mm=l_ext,
        d_bearing_mm=d_bearing,
        d_core_seat_mm=d_core,
        bearing_span_mm=bearing_span,
        total_length_mm=total_length,
        key_b_mm=key_b,
        key_h_mm=key_h,
        key_t1_mm=key_t1,
        key_length_mm=key_len,
        key_crushing_mpa=sigma_crush,
        rotor_weight_n=g_rotor_n,
        magnetic_pull_n=f_mag_n,
        bending_moment_nm=m_bend_nm,
        equiv_stress_mpa=sigma_eq,
        fatigue_safety_factor=safety_factor,
        deflection_mm=deflection_mm,
        deflection_limit_mm=deflection_limit_mm,
        critical_speed_rpm=n_crit_rpm,
        critical_speed_ratio=crit_ratio,
    )

    steps.extend(
        [
            CalculationStep("t_nom", "Номинальный крутящий момент Tн", "9550·P2 / nн", t_nom, "Н·м", "механика"),
            CalculationStep("shaft_dims", "Диаметры ступеней вала dк / dп / D2", "ГОСТ 12080 / ГОСТ 8338", f"{d_ext:g} / {d_bearing:g} / {d_core:.1f}", "мм", "§6-2"),
            CalculationStep("shaft_deflection", "Статический прогиб вала f (ступенчатый)", "((Gр+Fм)/48E)·[8a^3/Iп+(Lп^3-8a^3)/Iс]", deflection_mm, "мм", "§6-2"),
            CalculationStep("shaft_ncrit", "Критическая частота вращения nкр", "(30/π)√(g/fст)", n_crit_rpm, "об/мин", "§6-2"),
            CalculationStep("bearing_l10h", f"Подшипник {brg.designation_gost}/{brg.designation_iso}, ресурс L10h", "(10^6/(60n))·(C/P)^3", brg.life_l10h_hours, "ч", "ГОСТ 8338-75"),
            CalculationStep("balancing", f"Балансировка ротора ({grade})", "Uпер = 0,5·mр·(1000G/ω)", u_per_plane, "г·мм", "ГОСТ ИСО 1940-1"),
        ]
    )

    res = ConstructionResult(
        shaft=shaft_res,
        bearing_de=brg,
        bearing_nde=brg,
        fits=fits,
        balancing=balancing,
        housing=housing,
        bom=tuple(bom_items),
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
