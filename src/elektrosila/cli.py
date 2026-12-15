"""Linux CLI for elektrosila (`verify`, `design`, `tui`)."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .design import design_motor, load_project, verify_motor
from .domain import CheckResult, CheckSeverity, DesignChoices, MotorCalculationResult, MotorSpec, OverallStatus
from .solver import summarize_search_failure
from .reports import (
    run_normcontrol,
    write_bom_csv,
    write_bom_markdown,
    write_json,
    write_markdown,
    write_normcontrol_markdown,
)


def _write_outputs(
    result: MotorCalculationResult, out_dir: Path, *, pdf: bool, dxf: bool
) -> tuple[list[Path], list[CheckResult]]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    dxf_written: list[Path] = []
    md_path = out_dir / "report.md"
    json_path = out_dir / "result.json"
    write_markdown(result, md_path)
    write_json(result, json_path)
    written.extend([md_path, json_path])
    if result.construction is not None:
        bom_md = out_dir / "bom.md"
        bom_csv = out_dir / "bom.csv"
        write_bom_markdown(result, bom_md)
        write_bom_csv(result, bom_csv)
        written.extend([bom_md, bom_csv])
    if result.geometry is not None:
        if pdf:
            from .drawings.pdf import export_construction_pdf_sheets, export_pdf_sheets

            written.extend(export_pdf_sheets(result, out_dir))
            if result.construction is not None:
                written.extend(export_construction_pdf_sheets(result, out_dir))
        if dxf:
            from .drawings.dxf import export_construction_dxf_sheets, export_dxf_sheets

            dxf_written.extend(export_dxf_sheets(result, out_dir))
            if result.construction is not None:
                dxf_written.extend(export_construction_dxf_sheets(result, out_dir))
            written.extend(dxf_written)
    norm_checks = run_normcontrol(result, dxf_paths=dxf_written)
    norm_path = out_dir / "normcontrol.md"
    write_normcontrol_markdown(result, norm_checks, norm_path)
    written.append(norm_path)
    return written, norm_checks


def _print_summary(result: MotorCalculationResult, written: list[Path], norm_checks: list[CheckResult]) -> None:
    print(f"Status: {result.status.value}")
    if result.operating:
        op = result.operating.nominal
        print(f"eta={op.eta_pct:.2f}%  cos_phi={op.cos_phi:.3f}  s={op.slip:.4f}  I1={op.i1_a:.1f} A")
    if result.torque:
        print(f"Mmax/Mn={result.torque.m_max_ratio:.2f}  sm={result.torque.s_critical:.3f}")
    if result.starting:
        print(f"Ip/In={result.starting.i_start_ratio:.2f}  Mp/Mn={result.starting.m_start_ratio:.2f}")
    if result.thermal:
        t_st = f"{result.thermal.stator_temp_c:.1f} C" if result.thermal.stator_temp_c is not None else "NOT_EVALUATED"
        t_rt = f"{result.thermal.rotor_temp_c:.1f} C" if result.thermal.rotor_temp_c is not None else "N/A"
        print(f"T_stator={t_st}  T_rotor={t_rt}")
    if result.mechanical:
        print(f"Mass={result.mechanical.total_mass_kg:.1f} kg  J={result.mechanical.inertia_kg_m2:.2f} kg*m^2")
    if result.construction:
        sh = result.construction.shaft
        brg = result.construction.bearing_de
        print(
            f"Shaft={sh.d_extension_mm:g}/{sh.d_bearing_mm:g}/{sh.d_core_seat_mm:.1f} mm  "
            f"Bearing={brg.designation_gost}({brg.designation_iso})  "
            f"f={sh.deflection_mm:.4f}/{sh.deflection_limit_mm:.4f} mm  "
            f"Bal={result.construction.balancing.grade}"
        )
    norm_bad = [c.id for c in norm_checks if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)]
    norm_ok_cnt = sum(1 for c in norm_checks if c.severity == CheckSeverity.PASS)
    norm_status = "PASS" if not norm_bad else f"FAIL ({', '.join(norm_bad)})"
    print(f"Normcontrol: {norm_status} ({norm_ok_cnt}/{len(norm_checks)})")
    for p in written:
        print(f"  wrote: {p}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="elektrosila",
        description="Расчёт, поверка и чертежи активной части АДФР и АДКЗ по методике Гольдберга (гл. 9).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_ver = sub.add_parser("verify", help="Поверочный расчёт по файлу проекта JSON")
    p_ver.add_argument("project", type=Path, help="Путь к JSON-файлу проекта")
    p_ver.add_argument("--out-dir", type=Path, default=Path("out"), help="Каталог вывода отчётов и чертежей")
    p_ver.add_argument("--pdf", action="store_true", help="Сгенерировать PDF-чертежи по ЕСКД и графики")
    p_ver.add_argument("--dxf", action="store_true", help="Сгенерировать 2D DXF-чертежи активной части")

    p_des = sub.add_parser("design", help="Проектировочный подбор двигателя по ТЗ")
    p_des.add_argument("--p2", type=float, required=True, help="Номинальная мощность на валу P2, кВт")
    p_des.add_argument("--rpm", type=float, required=True, help="Частота вращения, об/мин")
    p_des.add_argument("--speed-kind", choices=("synchronous", "nominal_loaded"), default="synchronous")
    p_des.add_argument("--poles", type=int, default=None, help="Число полюсов 2p (обязательно для nominal_loaded)")
    p_des.add_argument("--voltage", type=float, default=380.0, help="Номинальное линейное напряжение, В")
    p_des.add_argument("--connection", choices=("delta", "star"), default="delta", help="Схема соединения статора")
    p_des.add_argument("--rotor-type", choices=("wound", "cage"), default="wound", help="Тип ротора: wound (АДФР) или cage (АДКЗ)")
    p_des.add_argument("--ip", default=None, help="Степень защиты (по умолчанию IP23 для АДФР, IP44 для АДКЗ)")
    p_des.add_argument("--cooling", default=None, help="Способ охлаждения (по умолчанию IC01 для АДФР, IC0141 для АДКЗ)")
    p_des.add_argument("--insulation-class", choices=("B", "F"), default=None, help="Класс нагревостойкости изоляции (B или F)")
    p_des.add_argument("--height", type=int, default=None, help="Опционально зафиксировать высоту оси h, мм")
    p_des.add_argument("--out-dir", type=Path, default=Path("out"), help="Каталог вывода")
    p_des.add_argument("--pdf", action="store_true", help="Сгенерировать PDF-чертежи и графики")
    p_des.add_argument("--dxf", action="store_true", help="Сгенерировать 2D DXF-чертежи")

    p_tui = sub.add_parser("tui", help="Запустить интерактивный терминальный интерфейс (Textual)")
    p_tui.add_argument("project", type=Path, nargs="?", default=None, help="Опциональный JSON-проект для предзагрузки")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "verify":
        try:
            spec, choices = load_project(args.project)
        except (ValueError, OSError) as exc:
            print(f"ERROR: failed to load project {args.project}: {exc}", file=sys.stderr)
            return 2
        res = verify_motor(spec, choices)
        written, norm_checks = _write_outputs(res, args.out_dir, pdf=args.pdf, dxf=args.dxf)
        _print_summary(res, written, norm_checks)
        norm_ok = not any(
            c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED) for c in norm_checks
        )
        return 0 if (res.status in (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS) and norm_ok) else 2

    if args.command == "design":
        default_ip = "IP44" if args.rotor_type == "cage" else "IP23"
        default_cooling = "IC0141" if args.rotor_type == "cage" else "IC01"
        default_class = "B" if args.rotor_type == "cage" else "F"
        spec = MotorSpec(
            p2_kw=args.p2,
            speed_rpm=args.rpm,
            speed_kind=args.speed_kind,
            poles=args.poles,
            voltage_v=args.voltage,
            connection=args.connection,
            ip=args.ip or default_ip,
            cooling=args.cooling or default_cooling,
            insulation_class=args.insulation_class or default_class,
            rotor_type=args.rotor_type,
        )
        overrides = DesignChoices(shaft_height_mm=args.height) if args.height is not None else None
        run = design_motor(spec, overrides=overrides)
        print(f"Search status: {run.status} (evaluated={run.candidates_evaluated}, feasible={run.feasible_count})")
        if run.best is None:
            reason = summarize_search_failure(run)
            if reason:
                print(f"Reason: {reason}")
            return 2
        written, norm_checks = _write_outputs(run.best, args.out_dir, pdf=args.pdf, dxf=args.dxf)
        _print_summary(run.best, written, norm_checks)
        norm_ok = not any(
            c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED) for c in norm_checks
        )
        return 0 if norm_ok else 2

    if args.command == "tui":
        from .tui.app import ElektrosilaApp

        app = ElektrosilaApp(project_path=args.project)
        app.run()
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
