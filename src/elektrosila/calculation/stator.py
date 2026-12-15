"""§9-4 Stator winding, conductor selection, and slot geometry (trapezoidal & rectangular)."""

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
    StatorResult,
)
from ..reference import catalog, curves


def _aj_limit(dims: DimensionsResult) -> float:
    base = curves.evaluate_aj_curve(dims.graph_branch, dims.dn1_mm).value
    poles, dn1 = dims.poles, dims.dn1_mm
    if poles == 4:
        k = 1.0
    elif 280.0 <= dn1 <= 500.0:
        k = {6: 0.89, 8: 0.84}[poles]
    elif 500.0 < dn1 <= 660.0:
        k = {6: 0.86, 8: 0.75, 10: 0.66, 12: 0.66}[poles]
    elif 740.0 <= dn1 <= 990.0:
        k = {6: 0.89, 8: 0.83, 10: 0.79, 12: 0.79}[poles]
    else:
        raise ValueError(f"Table 9-15 A1*J1 factor unsupported for Dn1={dn1}, 2p={poles}")
    return base * k


def _yoke_slot_balance_check(check_id: str, title: str, hc: float, hp: float) -> CheckResult:
    rel = 2.0 * abs(hc - hp) / (hc + hp)
    return CheckResult(
        id=check_id,
        title=title,
        severity=CheckSeverity.PASS if rel <= 0.10 + 1e-9 else CheckSeverity.WARNING,
        actual=round(rel * 100.0, 2),
        limit="<= 10% (эвристика, не блокирует)",
        message="" if rel <= 0.10 else f"Отклонение высот спинки и паза {rel * 100:.1f}% > 10% (информационное предупреждение)",
        source="эмпирическая проверка соразмерности",
    )


def stator_winding_configs(dims: DimensionsResult, choices: DesignChoices) -> list[tuple[int, int, int]]:
    """Return feasible (pitch, parallel_branches, conductors_per_slot) configurations."""
    poles = dims.poles
    tau = dims.z1 / poles
    pitches = (
        [int(choices.coil_pitch_slots)]
        if choices.coil_pitch_slots is not None
        else sorted(range(1, math.ceil(tau)), key=lambda y: (abs(y / tau - 0.80), y))
    )
    branches = [a for a in range(1, poles + 1) if poles % a == 0 and (dims.z1 // 3) % a == 0]
    if choices.parallel_branches is not None:
        branches = [int(choices.parallel_branches)] if int(choices.parallel_branches) in branches else []

    configs: list[tuple[int, int, int]] = []
    for a in branches:
        k_a = 10.0 * dims.z1 * dims.i1_preliminary_a / (math.pi * dims.d1_mm * a)
        if choices.conductors_per_slot is not None:
            ns = [int(choices.conductors_per_slot)]
        else:
            lo = max(2, 2 * math.ceil((0.90 * dims.a1_preliminary_a_cm / k_a) / 2.0 - 1e-12))
            hi = 2 * math.floor((1.10 * dims.a1_preliminary_a_cm / k_a) / 2.0 + 1e-12)
            ns = sorted(range(lo, hi + 1, 2), key=lambda n: abs(k_a * n / dims.a1_preliminary_a_cm - 1.0))
        for y in pitches:
            if not (0 < y < tau):
                continue
            for n in ns:
                w = n * dims.z1 / (6.0 * a)
                if abs(w - round(w)) < 1e-8:
                    configs.append((y, a, n))
    return configs


def calc_stator(spec: MotorSpec, dims: DimensionsResult, choices: DesignChoices) -> StageOutcome[StatorResult]:
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def fail_out(cid: str, title: str, msg: str, severity: CheckSeverity = CheckSeverity.FAIL) -> StageOutcome[StatorResult]:
        checks.append(CheckResult(id=cid, title=title, severity=severity, message=msg))
        return StageOutcome(value=None, steps=tuple(steps), checks=tuple(checks))

    if abs(dims.q1 - round(dims.q1)) > 1e-9:
        return fail_out("FRACTIONAL_Q1", "Число пазов на полюс и фазу статора", f"Дробное q1={dims.q1} не поддерживается", CheckSeverity.UNSUPPORTED)

    configs = stator_winding_configs(dims, choices)
    if not configs:
        return fail_out("STATOR_CONFIG", "Конфигурация обмотки статора", "Не найдена допустимая равновитковая двухслойная конфигурация")

    pitch, a1, n_p1 = configs[0]
    p = dims.poles / 2.0
    q1 = dims.q1
    tau = dims.z1 / dims.poles
    beta1 = pitch / tau
    k_p1 = 0.5 / (q1 * math.sin(math.radians(30.0 / q1)))
    k_y1 = math.sin(math.pi * beta1 / 2.0)
    k_ob1 = k_p1 * k_y1
    phi_p = dims.b_delta_preliminary_t * dims.d1_mm * dims.l1_mm * 1e-6 / p
    w1_p = dims.kn * dims.phase_voltage_v / (222.0 * k_ob1 * (spec.frequency_hz / 50.0) * phi_p)
    w1 = int(round(n_p1 * p * q1 / a1))
    phi = phi_p * w1_p / w1
    b_delta = dims.b_delta_preliminary_t * w1_p / w1
    a1_val = 10.0 * n_p1 * dims.z1 * dims.i1_preliminary_a / (math.pi * dims.d1_mm * a1)
    a1_dev_pct = 100.0 * (a1_val / dims.a1_preliminary_a_cm - 1.0)

    checks.append(
        CheckResult(
            id="A1_DEVIATION_10PCT",
            title="Отклонение линейной нагрузки |ΔA1| ≤ 10%",
            severity=CheckSeverity.PASS if abs(a1_dev_pct) <= 10.0 + 1e-9 else CheckSeverity.FAIL,
            actual=round(a1_dev_pct, 2),
            limit="±10%",
            source="§9-4",
            return_to=("conductors_per_slot", "parallel_branches", "k_ob1_preliminary"),
        )
    )

    try:
        aj_lim = _aj_limit(dims)
    except ValueError as exc:
        return fail_out("AJ_CURVE_DOMAIN", "Допустимое произведение A1·J1", str(exc), CheckSeverity.UNSUPPORTED)

    t1 = math.pi * dims.d1_mm / dims.z1
    h = dims.height_mm
    is_loose = dims.stator_winding_kind == "loose_double_layer"

    l1_steel = dims.l1_steel_mm if dims.l1_steel_mm > 0.0 else dims.l1_mm
    if is_loose:
        # Trapezoidal semi-closed slot (h <= 250 mm)
        b_c1_target = float(choices.b_c1_t) if choices.b_c1_t is not None else (1.65 if dims.poles == 4 else 1.50)
        b_z1_target = float(choices.b_z1_max_t) if choices.b_z1_max_t is not None else 1.80
        hc1 = phi * 1e6 / (2.0 * dims.kc * l1_steel * b_c1_target)
        hp1 = (dims.dn1_mm - dims.d1_mm) / 2.0 - hc1
        bz1_min = t1 * b_delta * (dims.l1_mm / l1_steel) / (dims.kc * b_z1_target)
        hsh1 = 0.5
        hk1 = float(choices.wedge_height_stator_mm) if choices.wedge_height_stator_mm is not None else (1.0 if h <= 250 else 3.0)
        bsh1 = 0.3 * math.sqrt(h)
        b1 = math.pi * (dims.d1_mm + 2.0 * hp1) / dims.z1 - bz1_min
        b2 = (math.pi * (dims.d1_mm + 2.0 * hsh1 - bsh1) - dims.z1 * bz1_min) / (dims.z1 - math.pi)
        assembly = 0.2
        b_ins_two = 0.4
        active_h = hp1 - hsh1 - (b2 - bsh1) / 2.0
        clear_area = ((b1 + b2) / 2.0 - assembly) * (active_h - assembly)
        ins_area = b_ins_two * (2.0 * hp1 + b1 + b2)
        spacers = 0.5 * b1 + 0.75 * b2
        wind_area = clear_area - ins_area - spacers
        if min(hc1, hp1, bz1_min, b1, b2, wind_area) <= 0.0:
            return fail_out("STATOR_TRAP_GEOM", "Геометрия трапецеидального паза", "Недопустимые отрицательные размеры паза")

        kmin = 0.65
        kmax = 0.75 if choices.winding_insertion == "manual" else 0.72
        dmax = 1.71 if choices.winding_insertion == "manual" else 1.33
        if choices.stator_wire_id:
            try:
                w_item = catalog.find_wire(choices.stator_wire_id)
            except ValueError as exc:
                return fail_out("STATOR_WIRE_UNKNOWN", "Провод статора", str(exc), CheckSeverity.ERROR)
            if "insulated_d_mm" not in w_item:
                return fail_out("STATOR_WIRE_TYPE_MISMATCH", "Тип провода статора", f"Для трапецеидального паза нужен круглый провод, получен {choices.stator_wire_id}", CheckSeverity.ERROR)
            candidates = [w_item]
        else:
            candidates = catalog.round_wires()
        chosen = None
        for wire in candidates:
            di = float(wire["insulated_d_mm"])
            if di > dmax + 1e-12 and not choices.stator_wire_id:
                continue
            s_w = float(wire["area_mm2"])
            c_lo = max(1, math.ceil(kmin * wind_area / (n_p1 * di * di) - 1e-10))
            c_hi = math.floor(kmax * wind_area / (n_p1 * di * di) + 1e-10)
            c_aj = math.ceil(a1_val * dims.i1_preliminary_a / (1.15 * aj_lim * a1 * s_w) - 1e-10)
            c = int(choices.stator_ca * choices.stator_cb) if (choices.stator_ca and choices.stator_cb) else max(c_lo, c_aj)
            if not choices.stator_wire_id and c > c_hi:
                continue
            fill = n_p1 * c * di * di / wind_area
            j1 = dims.i1_preliminary_a / (a1 * c * s_w)
            chosen = (wire, c, fill, j1)
            break
        if chosen is None:
            return fail_out("STATOR_WIRE_ROUND", "Подбор круглого провода статора", "Не найден допустимый круглый провод по заполнению и A1·J1")

        wire, c, fill, j1 = chosen
        aj = a1_val * j1
        t_cp1 = math.pi * (dims.d1_mm + hp1) / dims.z1
        b_cp1 = t_cp1 * pitch
        l_end1 = 1.2 * b_cp1 + 2.0 * hp1 + 30.0
        l_avg1 = 2.0 * (dims.l1_mm + l_end1)
        l_turn1 = 0.4 * b_cp1 + hp1 / 2.0 + 15.0
        checks.append(_yoke_slot_balance_check("YOKE_SLOT_BALANCE_STATOR", "Соразмерность спинки и паза статора", hc1, hp1))
        checks.append(
            CheckResult(
                id="STATOR_FILL_FACTOR",
                title=f"Коэффициент заполнения паза kз ≤ {kmax:.2f}",
                severity=CheckSeverity.PASS if fill <= kmax + 1e-9 else CheckSeverity.FAIL,
                actual=round(fill, 4),
                limit=f"<= {kmax:.2f} ({choices.winding_insertion})",
                source="(9-37), §9-4",
            )
        )
        checks.append(
            CheckResult(
                id="A1J1_PRELIMINARY",
                title="Тепловая нагрузка A1·J1 ≤ 1,15·(A1·J1)доп",
                severity=CheckSeverity.PASS if aj <= 1.15 * aj_lim else CheckSeverity.FAIL,
                actual=round(aj, 1),
                limit=f"<= {1.15 * aj_lim:.1f}",
                source="рис. 9-8, табл. 9-15",
                return_to=("stator_wire_id", "shaft_height_mm"),
            )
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
            bz1_min_mm=bz1_min,
            b_c1_t=b_c1_target,
            b_z1_max_t=b_z1_target,
            t1_mm=t1,
            t1_min_mm=t1,
            l_end1_mm=l_end1,
            l_avg1_mm=l_avg1,
            l_turn1_mm=l_turn1,
            fill_factor=fill,
            hi1_mm=0.0,
            bi1_two_sides_mm=b_ins_two,
        )
        return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))

    # Rectangular semi-open (h=280..355) or open (h>=400) slots (§9-4, (9-46)–(9-62))
    is_open = dims.stator_slot_form == "rectangular_open"
    b_c1_p = float(choices.b_c1_t) if choices.b_c1_t is not None else (1.40 if is_open else 1.55)
    b_z1_p = float(choices.b_z1_max_t) if choices.b_z1_max_t is not None else 1.80
    hsh1 = 1.0
    hk1 = float(choices.wedge_height_stator_mm) if choices.wedge_height_stator_mm is not None else (3.5 if is_open else 3.0)
    hi1, bi2 = (12.4, 4.1) if h >= 400 else (4.5, 2.2)
    hc_asm = 0.35 if h >= 400 else 0.30
    bc_asm = hc_asm

    t1_min = math.pi * (dims.d1_mm + 2.0 * hsh1 + 2.0 * hk1) / dims.z1
    bz1_min_p = t1_min * b_delta * (dims.l1_mm / l1_steel) / (dims.kc * b_z1_p)
    bp1_p = t1_min - bz1_min_p
    hc1_p = phi * 1e6 / (2.0 * dims.kc * l1_steel * b_c1_p)
    hp1_p = (dims.dn1_mm - dims.d1_mm) / 2.0 - hc1_p
    if min(hc1_p, hp1_p, bp1_p) <= 0.0:
        return fail_out("STATOR_RECT_PRELIM", "Предварительные размеры прямоугольного паза", "Недопустимые отрицательные размеры паза")

    nw_options = [int(choices.stator_width_conductors)] if choices.stator_width_conductors else ([1, 2] if is_open else [2])
    if choices.stator_wire_id:
        try:
            w_item = catalog.find_wire(choices.stator_wire_id)
        except ValueError as exc:
            return fail_out("STATOR_WIRE_UNKNOWN", "Провод статора", str(exc), CheckSeverity.ERROR)
        if "a_mm" not in w_item or "b_mm" not in w_item:
            return fail_out("STATOR_WIRE_TYPE_MISMATCH", "Тип провода статора", f"Для прямоугольного паза нужен прямоугольный провод, получен {choices.stator_wire_id}", CheckSeverity.ERROR)
        wires = [w_item]
    else:
        wires = catalog.rect_wires()

    best: tuple | None = None
    for nw in nw_options:
        if n_p1 % nw != 0:
            continue
        nv = n_p1 // nw
        b_ef = (bp1_p - bi2 - bc_asm) / nw
        a_ef = (hp1_p - hi1 - hk1 - hsh1 - hc_asm) / nv
        if min(a_ef, b_ef) <= 0.0 and not choices.stator_wire_id:
            continue
        for wire in wires:
            a_w = float(wire["a_mm"])
            b_w = float(wire["b_mm"])
            s_w = float(wire["area_mm2"])
            di = float(wire.get("insulation_double_mm", 0.15))
            if not choices.stator_wire_id:
                if b_w > (7.4 if is_open else 4.7) or s_w > (18.0 if is_open else 10.0) or (a_w + di) > (2.5 if is_open else 2.12):
                    continue
            ca_list = [int(choices.stator_ca)] if choices.stator_ca else list(range(1, max(1, math.floor(a_ef / (a_w + di) + 1e-10)) + 1))
            cb_list = [int(choices.stator_cb)] if choices.stator_cb else list(range(1, max(1, math.floor(b_ef / (b_w + di) + 1e-10)) + 1))
            for ca in ca_list:
                for cb in cb_list:
                    c = ca * cb
                    j1 = dims.i1_preliminary_a / (a1 * c * s_w)
                    aj = a1_val * j1
                    if not choices.stator_wire_id and aj > 1.15 * aj_lim:
                        continue
                    # Consistent with (9-52) & Variant 8: include wedge (hk1) and slot opening (hsh1)
                    # in total slot depth hp1 (printed Goldberg (9-56) omits hk1+hsh1, yielding 38 vs 41.95 mm on 160 kW).
                    hp1 = nv * ca * (a_w + di) + hi1 + hk1 + hsh1 + hc_asm
                    bp1 = nw * cb * (b_w + di) + bi2 + bc_asm
                    hc1 = (dims.dn1_mm - dims.d1_mm) / 2.0 - hp1
                    bz1_min = t1_min - bp1
                    if min(hc1, bz1_min) <= 0.0:
                        continue
                    b_c1 = phi * 1e6 / (2.0 * dims.kc * l1_steel * hc1)
                    b_z1_max = t1 * b_delta * (dims.l1_mm / l1_steel) / (bz1_min * dims.kc)
                    if not choices.stator_wire_id and (b_z1_max > 1.10 * 1.90 or b_c1 > 1.75):
                        continue
                    score = (c, abs(b_c1 - b_c1_p), abs(b_z1_max - 1.80), -s_w)
                    if best is None or score < best[0]:
                        best = (score, wire, nw, nv, ca, cb, c, j1, aj, hp1, bp1, hc1, bz1_min, b_c1, b_z1_max, di)

    if best is None:
        return fail_out("STATOR_WIRE_RECT", "Подбор прямоугольного провода статора", "Не найдена допустимая укладка прямоугольного провода в паз")

    _, wire, nw, nv, ca, cb, c, j1, aj, hp1, bp1, hc1, bz1_min, b_c1, b_z1_max, di = best
    bsh1 = bp1 if is_open else 0.6 * bp1_p
    t_cp1 = math.pi * (dims.d1_mm + hp1) / dims.z1
    b_cp1 = t_cp1 * pitch
    # Goldberg (9-60) & (9-62)
    l_end1 = (1.3 * b_cp1 + hp1 + 50.0) if spec.voltage_v <= 690.0 else (1.4 * b_cp1 + 1.5 * hp1 + 100.0)
    l_avg1 = 2.0 * (dims.l1_mm + l_end1)
    l_turn1 = (0.4 * b_cp1 + hp1 / 2.0 + 25.0) if spec.voltage_v <= 690.0 else (0.5 * b_cp1 + hp1 / 2.0 + 50.0)

    checks.extend(
        [
            CheckResult(
                id="BZ1_MAX_LIMIT",
                title="Индукция в зубце статора Bз1max ≤ 2,09 Тл",
                severity=CheckSeverity.PASS if b_z1_max <= 1.10 * 1.90 + 1e-9 else CheckSeverity.FAIL,
                actual=round(b_z1_max, 3),
                limit="<= 2.09 Тл",
                source="(9-59), табл. 9-16",
                return_to=("stator_wire_id", "b_z1_max_t", "shaft_height_mm"),
            ),
            CheckResult(
                id="A1J1_PRELIMINARY",
                title="Тепловая нагрузка A1·J1 ≤ 1,15·(A1·J1)доп",
                severity=CheckSeverity.PASS if aj <= 1.15 * aj_lim + 1e-9 else CheckSeverity.FAIL,
                actual=round(aj, 1),
                limit=f"<= {1.15 * aj_lim:.1f}",
                source="рис. 9-8, табл. 9-15",
                return_to=("stator_wire_id", "parallel_branches", "shaft_height_mm"),
            ),
            _yoke_slot_balance_check("YOKE_SLOT_BALANCE_STATOR", "Соразмерность спинки и паза статора", hc1, hp1),
        ]
    )

    steps.extend(
        [
            CalculationStep("w1", "Число витков фазы статора", "w1 = Nп1·p·q1/a1", w1, "1", "(9-17)"),
            CalculationStep("b_delta", "Уточнённая индукция в зазоре", "Bδ = Bδ'·w1'/w1", b_delta, "Тл", "(9-19)"),
            CalculationStep("hp1", "Высота паза статора", "hп1 = Nв·ca·(a+Δи)+hи1+hк+hш1+hc", hp1, "мм", "(9-56)"),
            CalculationStep("bp1", "Ширина паза статора", "bп1 = Nш·cb·(b+Δи)+2bи+bc", bp1, "мм", "(9-57)"),
            CalculationStep("hc1", "Высота спинки статора", "hc1 = (Dн1-D1)/2 - hп1", hc1, "мм", "(9-25)"),
            CalculationStep("bz1_max", "Макс. индукция в зубце статора", "Bз1max = t1·Bδ/(bз1min·kc)", b_z1_max, "Тл", "(9-59)"),
            CalculationStep("j1", "Плотность тока статора (предв.)", "J1 = I1/(c·S·a1)", j1, "А/мм²", "(9-39)"),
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
        wire_a_mm=float(wire["a_mm"]),
        wire_b_mm=float(wire["b_mm"]),
        wire_area_mm2=float(wire["area_mm2"]),
        wire_insulation_double_mm=di,
        elementary_wires=c,
        ca=ca,
        cb=cb,
        width_conductors=nw,
        height_conductors=nv,
        j1_a_mm2=j1,
        a1_j1=aj,
        a1_j1_limit=aj_lim,
        slot_kind=dims.stator_slot_form,
        hp1_mm=hp1,
        bp1_mm=bp1,
        bp1_outer_mm=None,
        bsh1_mm=bsh1,
        hsh1_mm=hsh1,
        hk1_mm=hk1,
        hc1_mm=hc1,
        bz1_min_mm=bz1_min,
        b_c1_t=b_c1,
        b_z1_max_t=b_z1_max,
        t1_mm=t1,
        t1_min_mm=t1_min,
        l_end1_mm=l_end1,
        l_avg1_mm=l_avg1,
        l_turn1_mm=l_turn1,
        fill_factor=None,
        hi1_mm=hi1,
        bi1_two_sides_mm=bi2,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=tuple(checks))
