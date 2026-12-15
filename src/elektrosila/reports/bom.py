"""GOST 2.106 ESKD Bill of Materials (Markdown/CSV) and automated KD normcontrol."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Iterable

from ..domain import CheckResult, CheckSeverity, MotorCalculationResult


def render_bom_markdown(result: MotorCalculationResult) -> str:
    if result.construction is None:
        return "# Спецификация (ГОСТ 2.106)\n\nКонструктивный расчёт не выполнен.\n"
    con = result.construction
    s = result.spec
    kind_ru = "АДКЗ" if s.rotor_type == "cage" else "АДФР"
    lines = [
        f"# Спецификация ЕСКД (ГОСТ 2.106) — {kind_ru} {s.p2_kw:g} кВт, {s.voltage_v:g} В",
        "",
        "| Поз. | Обозначение | Наименование | Материал / стандарт | Кол. | Масса ед., кг | Масса общ., кг | Примечание |",
        "|---:|---|---|---|---:|---:|---:|---|",
    ]
    total_bom_mass = 0.0
    for item in con.bom:
        total_bom_mass += item.total_mass_kg
        lines.append(
            f"| {item.pos} | `{item.designation}` | {item.name} | {item.standard_or_material} | "
            f"{item.qty} | {item.unit_mass_kg:.3g} | {item.total_mass_kg:.3g} | {item.note} |"
        )
    lines.extend(
        [
            "",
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
        writer.writerow(["pos", "designation", "name", "standard_or_material", "qty", "unit_mass_kg", "total_mass_kg", "note"])
        if result.construction is not None:
            for item in result.construction.bom:
                writer.writerow(
                    [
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
    """Automated ESKD / KD normcontrol across mechanical, tolerance, BOM, and exported DXF artifacts."""
    checks: list[CheckResult] = []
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
    brg = con.bearing_de
    checks.append(
        CheckResult(
            id="NORM_SHAFT_RIGIDITY",
            title="Нормоконтроль: жёсткость и прочность вала",
            severity=CheckSeverity.PASS
            if (sh.deflection_mm <= sh.deflection_limit_mm and sh.critical_speed_ratio >= 1.30 and sh.fatigue_safety_factor >= 1.50)
            else CheckSeverity.FAIL,
            actual=f"f={sh.deflection_mm:.4f} мм, nкр/nс={sh.critical_speed_ratio:.1f}, nσ={sh.fatigue_safety_factor:.2f}",
            limit=f"f≤{sh.deflection_limit_mm:.4f}, nкр/nс≥1.3, nσ≥1.5",
            source="§6-2, ГОСТ 1050",
        )
    )
    checks.append(
        CheckResult(
            id="NORM_BEARING_LIFE",
            title="Нормоконтроль: ресурс и скорость подшипников",
            severity=CheckSeverity.PASS
            if (brg.life_l10h_hours >= 20000.0 and (result.dimensions is None or result.dimensions.sync_rpm <= brg.n_lim_rpm))
            else CheckSeverity.FAIL,
            actual=f"{brg.designation_gost}/{brg.designation_iso}, L10h={brg.life_l10h_hours:.0f} ч",
            limit="L10h ≥ 20000 ч",
            source="ГОСТ 8338-75 / ISO 281",
        )
    )
    checks.append(
        CheckResult(
            id="NORM_FITS_COMPLETE",
            title="Нормоконтроль: полнота таблицы посадок ГОСТ 25347",
            severity=CheckSeverity.PASS if len(con.fits) >= 7 else CheckSeverity.FAIL,
            actual=len(con.fits),
            limit=">= 7 сопряжений",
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
    checks.append(
        CheckResult(
            id="NORM_BOM_COMPLETE",
            title="Нормоконтроль: полнота спецификации ГОСТ 2.106",
            severity=CheckSeverity.PASS
            if (len(con.bom) >= 9 and all(item.total_mass_kg > 0.0 and item.qty > 0 for item in con.bom))
            else CheckSeverity.FAIL,
            actual=len(con.bom),
            limit=">= 9 позиций с массами > 0",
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
