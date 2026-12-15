"""Markdown and JSON report generators from MotorCalculationResult."""

from __future__ import annotations

import json
from pathlib import Path

from ..domain import MotorCalculationResult

STATUS_RU = {
    "PASS": "ПРОЙДЕНО",
    "PASS_WITH_WARNINGS": "ПРОЙДЕНО С ПРЕДУПРЕЖДЕНИЯМИ",
    "FAIL": "НЕ ПРОЙДЕНО (FAIL)",
    "UNSUPPORTED": "НЕ ПОДДЕРЖИВАЕТСЯ",
    "ERROR": "ОШИБКА",
    "WARNING": "ПРЕДУПРЕЖДЕНИЕ",
    "NOT_EVALUATED": "НЕ ВЫЧИСЛЕНО",
}


def render_markdown(result: MotorCalculationResult) -> str:
    s = result.spec
    kind_ru = "АДКЗ" if s.rotor_type == "cage" else "АДФР"
    lines = [
        f"# Расчёт электродвигателя {kind_ru} ({s.p2_kw:g} кВт, {s.speed_rpm:g} об/мин, {s.voltage_v:g} В {s.connection})",
        "",
        f"**Итоговый статус:** `{STATUS_RU.get(result.status.value, result.status.value)}` (`{result.status.value}`)",
        "",
    ]
    if result.dimensions and result.operating:
        d = result.dimensions
        op = result.operating
        lines.extend(
            [
                "## Основные показатели",
                "",
                "| Параметр | Значение | Ед. изм. |",
                "|---|---:|---|",
                f"| Высота оси вращения h | {d.height_mm} | мм |",
                f"| Наружный диаметр / расточка Dн1 / D1 | {d.dn1_mm:.1f} / {d.d1_mm:.1f} | мм |",
                f"| Длина статора / ротора l1 / l2 | {d.l1_mm:.1f} / {d.l2_mm:.1f} | мм |",
                f"| Число пазов z1 / z2 | {d.z1} / {d.z2} | паз |",
                f"| Номинальный КПД η | {op.nominal.eta_pct:.2f} | % |",
                f"| Номинальный cos φ | {op.nominal.cos_phi:.3f} | 1 |",
                f"| Номинальное скольжение sн | {op.nominal.slip:.4f} | о.е. |",
                f"| Номинальная частота вращения | {op.nominal.speed_rpm:.1f} | об/мин |",
                f"| Номинальный ток статора I1 | {op.nominal.i1_a:.1f} | А |",
            ]
        )
        if result.torque:
            lines.append(f"| Кратность максимального момента Mmax/Mн | {result.torque.m_max_ratio:.2f} | о.е. |")
            lines.append(f"| Критическое скольжение sм | {result.torque.s_critical:.3f} | о.е. |")
        if result.starting:
            lines.append(f"| Кратность пускового тока Iп/Iн | {result.starting.i_start_ratio:.2f} | о.е. |")
            lines.append(f"| Кратность пускового момента Mп/Mн | {result.starting.m_start_ratio:.2f} | о.е. |")
        if result.thermal:
            t_st = f"{result.thermal.stator_temp_c:.1f}" if result.thermal.stator_temp_c is not None else "не вычислено (NOT_EVALUATED)"
            t_rt = f"{result.thermal.rotor_temp_c:.1f}" if result.thermal.rotor_temp_c is not None else "— (не вычислено)"
            lines.append(f"| Температура обмотки статора | {t_st} | °C |")
            lines.append(f"| Температура обмотки ротора | {t_rt} | °C |")
        if result.mechanical:
            lines.append(f"| Общая масса двигателя | {result.mechanical.total_mass_kg:.1f} | кг |")
            lines.append(f"| Динамический момент инерции ротора | {result.mechanical.inertia_kg_m2:.2f} | кг·м² |")
        if result.construction:
            sh = result.construction.shaft
            brg = result.construction.bearing_de
            bal = result.construction.balancing
            lines.append(f"| Вал (dк / dп / D2, Lобщ) | {sh.d_extension_mm:g} / {sh.d_bearing_mm:g} / {sh.d_core_seat_mm:.1f}, L={sh.total_length_mm:.0f} | мм |")
            lines.append(f"| Прогиб вала / допуск (0,1δ) | {sh.deflection_mm:.4f} / {sh.deflection_limit_mm:.4f} | мм |")
            lines.append(f"| Критическая частота вращения nкр | {sh.critical_speed_rpm:.0f} ({sh.critical_speed_ratio:.1f}·nс) | об/мин |")
            lines.append(f"| Подшипники DE/NDE (ГОСТ 8338) | {brg.designation_gost} (ISO {brg.designation_iso}), L10h={brg.life_l10h_hours:.0f} ч | шт (2) |")
            lines.append(f"| Балансировка ротора ({bal.grade}) | Uпер = {bal.u_per_plane_g_mm:.1f} | г·мм/пл |")
        lines.append("")

        if op.working_points:
            lines.extend(
                [
                    "## Рабочие характеристики (§9-10)",
                    "",
                    "| P2/P2н | P2, кВт | s | I1, А | cos φ | η, % | P1, кВт |",
                    "|---:|---:|---:|---:|---:|---:|---:|",
                ]
            )
            for pt in op.working_points:
                lines.append(
                    f"| {pt.load_fraction:.2f} | {pt.p2_kw:.1f} | {pt.slip:.4f} | {pt.i1_a:.1f} | {pt.cos_phi:.3f} | {pt.eta_pct:.2f} | {pt.p1_w / 1000:.2f} |"
                )
            lines.append("")

    lines.extend(
        [
            "## Поверки",
            "",
            "| Статус | Поверка | Факт | Допуск | Источник |",
            "|---|---|---|---|---|",
        ]
    )
    for c in result.checks:
        sev = STATUS_RU.get(c.severity.value, c.severity.value)
        act = "" if c.actual is None else str(c.actual)
        lines.append(f"| {sev} | {c.title} | {act} | {c.limit} | {c.source} |")
    lines.append("")

    if result.steps:
        lines.extend(
            [
                "## Журнал шагов расчёта",
                "",
                "| Параметр | Формула | Значение | Ед. | Источник |",
                "|---|---|---:|---|---|",
            ]
        )
        for st in result.steps:
            val_str = f"{st.value:.4g}" if isinstance(st.value, float) else str(st.value)
            lines.append(f"| {st.title} | `{st.formula}` | {val_str} | {st.unit} | {st.source} |")
        lines.append("")

    return "\n".join(lines)


def write_markdown(result: MotorCalculationResult, path: Path) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(render_markdown(result), encoding="utf-8")


def write_json(result: MotorCalculationResult, path: Path) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(result.to_dict(), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
