"""GOST 2.106 ESKD Bill of Materials (Markdown/CSV) and automated KD normcontrol."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Iterable

from ..domain import BomItem, CheckResult, CheckSeverity, MotorCalculationResult, OverallStatus
from ..reference import catalog


def _gost_2_106_section(item: BomItem) -> str:
    des_u = item.designation.upper()
    name_l = item.name.lower()
    if des_u.startswith("ГОСТ") or des_u.startswith("ISO"):
        return "Стандартные изделия"
    if any(k in name_l for k in ("сердечник", "обмотка", "клетка", "узел", "вентилятор")):
        return "Сборочные единицы"
    return "Детали"


def render_bom_markdown(result: MotorCalculationResult) -> str:
    if result.construction is None:
        return "# Спецификация (ГОСТ 2.106)\n\nКонструктивный расчёт не выполнен.\n"
    con = result.construction
    s = result.spec
    kind_ru = "АДКЗ" if s.rotor_type == "cage" else "АДФР"
    lines = [
        f"# Спецификация ЕСКД (ГОСТ 2.106) — {kind_ru} {s.p2_kw:g} кВт, {s.voltage_v:g} В",
        "",
    ]
    total_bom_mass = 0.0
    sections_order = ("Сборочные единицы", "Детали", "Стандартные изделия")
    grouped: dict[str, list[BomItem]] = {sec: [] for sec in sections_order}
    for item in con.bom:
        grouped[_gost_2_106_section(item)].append(item)
        total_bom_mass += item.total_mass_kg

    for sec in sections_order:
        sec_items = grouped[sec]
        if not sec_items:
            continue
        lines.extend(
            [
                f"## {sec}",
                "",
                "| Поз. | Обозначение | Наименование | Материал / стандарт | Кол. | Масса ед., кг | Масса общ., кг | Примечание |",
                "|---:|---|---|---|---:|---:|---:|---|",
            ]
        )
        for item in sec_items:
            lines.append(
                f"| {item.pos} | `{item.designation}` | {item.name} | {item.standard_or_material} | "
                f"{item.qty} | {item.unit_mass_kg:.3g} | {item.total_mass_kg:.3g} | {item.note} |"
            )
        lines.append("")

    lines.extend(
        [
            f"**Суммарная масса по спецификации:** {total_bom_mass:.1f} кг",
            "",
            "## Посадки и допуски (ГОСТ 25347-2013)",
            "",
            "| Сопряжение | Номинал, мм | Посадка | Примечание | Стандарт |",
            "|---|---:|---|---|---|",
        ]
    )
    for fit in con.fits:
        lines.append(f"| {fit.joint} | {fit.nominal_mm:g} | `{fit.fit}` | {fit.note} | {fit.standard} |")
    bal = con.balancing
    lines.extend(
        [
            "",
            "## Динамическая балансировка ротора",
            "",
            f"- Стандарт: **{bal.standard}**, класс точности: **{bal.grade}**",
            f"- Масса ротора в сборе: **{bal.rotor_mass_kg:.2f} кг**, частота: **{bal.service_rpm:g} об/мин**",
            f"- Допустимый удельный дисбаланс: **e_пер = {bal.e_per_um:.2f} мкм**",
            f"- Допустимый остаточный дисбаланс на плоскость коррекции: **U_пер = {bal.u_per_plane_g_mm:.1f} г·мм**",
            "",
        ]
    )
    return "\n".join(lines)


def write_bom_markdown(result: MotorCalculationResult, path: Path) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(render_bom_markdown(result), encoding="utf-8")


def write_bom_csv(result: MotorCalculationResult, path: Path) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["section", "pos", "designation", "name", "standard_or_material", "qty", "unit_mass_kg", "total_mass_kg", "note"])
        if result.construction is not None:
            for item in result.construction.bom:
                writer.writerow(
                    [
                        _gost_2_106_section(item),
                        item.pos,
                        item.designation,
                        item.name,
                        item.standard_or_material,
                        item.qty,
                        item.unit_mass_kg,
                        item.total_mass_kg,
                        item.note,
                    ]
                )


def run_normcontrol(result: MotorCalculationResult, dxf_paths: Iterable[Path] = ()) -> list[CheckResult]:
    """Automated ESKD / KD normcontrol across calculation status, shaft, key, both bearings, geometry, fits, BOM, and DXF."""
    checks: list[CheckResult] = []
    bad_calc = [
        c.id
        for c in result.checks
        if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)
    ]
    overall_ok = result.status in (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS) and not bad_calc
    checks.append(
        CheckResult(
            id="NORM_OVERALL_CHECKS",
            title="Нормоконтроль: итоговый статус расчёта (отсутствие FAIL/ERROR)",
            severity=CheckSeverity.PASS if overall_ok else CheckSeverity.FAIL,
            actual=result.status.value if overall_ok else f"{result.status.value}: {', '.join(bad_calc)}",
            limit="PASS / PASS_WITH_WARNINGS, 0 FAIL/ERROR",
            source="ЕСКД, техконтроль расчёта",
        )
    )

    con = result.construction
    if con is None:
        checks.append(
            CheckResult(
                id="NORM_CONSTRUCTION_PRESENT",
                title="Нормоконтроль: наличие конструктивного расчёта",
                severity=CheckSeverity.FAIL,
                message="Конструктивный раздел (вал, подшипники, посадки, спецификация) отсутствует",
                source="ГОСТ 2.106",
            )
        )
        return checks

    sh = con.shaft
    strict_steps = sh.d_extension_mm < sh.d_bearing_mm < sh.d_core_seat_mm
    rigidity_ok = (
        strict_steps
        and sh.deflection_mm <= sh.deflection_limit_mm
        and sh.critical_speed_ratio >= 1.30
        and sh.fatigue_safety_factor >= 1.50
    )
    checks.append(
        CheckResult(
            id="NORM_SHAFT_RIGIDITY",
            title="Нормоконтроль: ступенчатость, жёсткость и прочность вала",
            severity=CheckSeverity.PASS if rigidity_ok else CheckSeverity.FAIL,
            actual=(
                f"{sh.d_extension_mm:g}/{sh.d_bearing_mm:g}/{sh.d_core_seat_mm:.1f} мм, "
                f"f={sh.deflection_mm:.4f} мм, nкр/nс={sh.critical_speed_ratio:.1f}, nσ={sh.fatigue_safety_factor:.2f}"
            ),
            limit=f"dк<dп<D2, f≤{sh.deflection_limit_mm:.4f}, nкр/nс≥1.3, nσ≥1.5",
            source="§6-2, ГОСТ 1050, ГОСТ 12080",
        )
    )

    std_key_lengths = set(catalog.key_standard_lengths_gost_23360())
    key_eff = max(sh.key_length_mm - sh.key_b_mm, 1.0)
    sigma_max = 2.0 * sh.torque_max_nm * 1e3 / (sh.d_extension_mm * max(sh.key_h_mm - sh.key_t1_mm, 1.0) * key_eff)
    key_ok = (sh.key_length_mm in std_key_lengths) and (sh.key_crushing_mpa <= 100.0) and (sigma_max <= 180.0)
    checks.append(
        CheckResult(
            id="NORM_KEY_STANDARD",
            title="Нормоконтроль: стандартная шпонка и смятие ГОСТ 23360-78",
            severity=CheckSeverity.PASS if key_ok else CheckSeverity.FAIL,
            actual=f"{sh.key_b_mm:g}×{sh.key_h_mm:g}×{sh.key_length_mm:g}, σсм={sh.key_crushing_mpa:.1f} / σmax={sigma_max:.1f} МПа",
            limit="ряд ГОСТ 23360-78, σсм≤100 МПа, σmax≤180 МПа",
            source="ГОСТ 23360-78",
        )
    )

    brg_de = con.bearing_de
    brg_nde = con.bearing_nde
    sync_rpm = result.dimensions.sync_rpm if result.dimensions is not None else 0.0
    brg_ok = all(
        b.life_l10h_hours >= 20000.0 and (sync_rpm <= b.n_lim_rpm)
        for b in (brg_de, brg_nde)
    )
    checks.append(
        CheckResult(
            id="NORM_BEARING_LIFE",
            title="Нормоконтроль: ресурс и скорость обеих опор (DE и NDE)",
            severity=CheckSeverity.PASS if brg_ok else CheckSeverity.FAIL,
            actual=(
                f"DE {brg_de.designation_gost} (L10h={brg_de.life_l10h_hours:.0f} ч), "
                f"NDE {brg_nde.designation_gost} (L10h={brg_nde.life_l10h_hours:.0f} ч)"
            ),
            limit="L10h ≥ 20000 ч и nс ≤ nпред для DE и NDE",
            source="ГОСТ 8338-75 / ISO 281",
        )
    )

    foot_clear = con.housing.shaft_height_mm - 0.5 * con.housing.frame_outer_d_mm
    checks.append(
        CheckResult(
            id="NORM_HOUSING_GEOMETRY",
            title="Нормоконтроль: габаритная согласованность корпуса и лап (Rкорп < h)",
            severity=CheckSeverity.PASS if foot_clear >= 4.0 else CheckSeverity.FAIL,
            actual=f"Rкорп={0.5 * con.housing.frame_outer_d_mm:.1f} мм, h={con.housing.shaft_height_mm:g} мм",
            limit="h - Rкорп >= 4.0 мм",
            source="ГОСТ 13267",
        )
    )

    fit_joints = " | ".join(f.joint.lower() for f in con.fits)
    req_fits = (
        "сердечник статора",
        "сердечник ротора",
        "внутреннее кольцо подшипника",
        "наружное кольцо подшипника",
        "выходной конец вала",
        "шпоночное соединение",
    )
    missing_fits = [r for r in req_fits if r not in fit_joints]
    checks.append(
        CheckResult(
            id="NORM_FITS_COMPLETE",
            title="Нормоконтроль: полнота таблицы посадок ГОСТ 25347",
            severity=CheckSeverity.PASS if (len(con.fits) >= 7 and not missing_fits) else CheckSeverity.FAIL,
            actual=len(con.fits) if not missing_fits else f"отсутствуют: {', '.join(missing_fits)}",
            limit=">= 7 обязательных сопряжений",
            source="ГОСТ 25347-2013",
        )
    )

    checks.append(
        CheckResult(
            id="NORM_BALANCING_SPEC",
            title="Нормоконтроль: класс балансировки ГОСТ ИСО 1940-1",
            severity=CheckSeverity.PASS if (con.balancing.grade in ("G2.5", "G6.3") and con.balancing.u_per_plane_g_mm > 0.0) else CheckSeverity.FAIL,
            actual=f"{con.balancing.grade}, Uпер={con.balancing.u_per_plane_g_mm:.1f} г·мм",
            limit="G2.5 / G6.3",
            source="ГОСТ ИСО 1940-1-2007",
        )
    )

    bom_names = [item.name.lower() for item in con.bom]
    mandatory_bom_groups: tuple[tuple[str, ...], ...] = (
        ("сердечник статора",),
        ("сердечник ротора",),
        ("вал",),
        ("обмотка статора",),
        ("клетка ротора", "обмотка фазного ротора"),
        ("станина",),
        ("щит",),
        ("подшипник",),
        ("шпонка",),
    )
    missing_bom = [
        "/".join(grp)
        for grp in mandatory_bom_groups
        if not any(any(tok in nm for tok in grp) for nm in bom_names)
    ]
    masses_ok = all(item.total_mass_kg > 0.0 and item.qty > 0 for item in con.bom)
    checks.append(
        CheckResult(
            id="NORM_BOM_COMPLETE",
            title="Нормоконтроль: обязательные позиции и массы спецификации ГОСТ 2.106",
            severity=CheckSeverity.PASS if (not missing_bom and masses_ok and len(con.bom) >= 9) else CheckSeverity.FAIL,
            actual=f"{len(con.bom)} поз." if not missing_bom else f"нет позиций: {', '.join(missing_bom)}",
            limit="все 9 обязательных позиций с массами > 0",
            source="ГОСТ 2.106",
        )
    )

    dxf_list = [Path(p) for p in dxf_paths]
    if dxf_list:
        import ezdxf

        bad: list[str] = []
        for p in dxf_list:
            doc = ezdxf.readfile(p)
            aud = doc.audit()
            if len(aud.errors) > 0 or len(aud.fixes) > 0 or "CENTER" not in doc.linetypes:
                bad.append(f"{p.name}(err={len(aud.errors)},fix={len(aud.fixes)})")
        checks.append(
            CheckResult(
                id="NORM_DXF_AUDIT",
                title="Нормоконтроль CAD: аудит DXF и слоёв ЕСКД",
                severity=CheckSeverity.PASS if not bad else CheckSeverity.FAIL,
                actual=f"{len(dxf_list)} файлов проверено" if not bad else ", ".join(bad),
                limit="0 ошибок / 0 исправлений ezdxf.audit()",
                source="ЕСКД / DXF R2010",
            )
        )
    return checks


def render_normcontrol_markdown(result: MotorCalculationResult, checks: Iterable[CheckResult]) -> str:
    chk_list = list(checks)
    passed = sum(1 for c in chk_list if c.severity == CheckSeverity.PASS)
    failed = sum(1 for c in chk_list if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED))
    verdict = "PASS" if failed == 0 else "FAIL"
    kind_ru = "АДКЗ" if result.spec.rotor_type == "cage" else "АДФР"
    lines = [
        f"# Протокол автоматического нормоконтроля КД — {kind_ru} {result.spec.p2_kw:g} кВт, {result.spec.voltage_v:g} В",
        "",
        f"**Итог нормоконтроля:** `{verdict}` ({passed}/{len(chk_list)} пройдено, провалено: {failed})",
        "",
        "| Код | Проверка | Статус | Факт | Допуск | Источник |",
        "|---|---|---|---|---|---|",
    ]
    for c in chk_list:
        lines.append(f"| `{c.id}` | {c.title} | **{c.severity.value}** | {c.actual or c.message} | {c.limit} | {c.source} |")
    lines.append("")
    return "\n".join(lines)


def write_normcontrol_markdown(result: MotorCalculationResult, checks: Iterable[CheckResult], path: Path) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(render_normcontrol_markdown(result, checks), encoding="utf-8")
