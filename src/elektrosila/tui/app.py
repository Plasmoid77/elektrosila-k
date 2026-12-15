"""Interactive Linux TUI (Textual) calling ONLY elektrosila.design and exporters."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical
from textual.widgets import Button, DataTable, Footer, Header, Input, Label, Static, TabbedContent, TabPane

from ..design import design_motor, load_project, verify_motor
from ..domain import CheckSeverity, DesignChoices, MotorCalculationResult, MotorSpec
from ..reports import (
    run_normcontrol,
    write_bom_csv,
    write_bom_markdown,
    write_json,
    write_markdown,
    write_normcontrol_markdown,
)
from ..solver import summarize_search_failure


class ElektrosilaApp(App[None]):
    TITLE = "elektrosila-k — расчёт АДФР / АДКЗ (Гольдберг гл. 9)"
    CSS = """
    Screen { layout: vertical; }
    .form-row { height: 3; margin: 0 1; }
    .form-row Label { width: 28; content-align: left middle; }
    .form-row Input { width: 24; }
    .actions { height: 3; margin: 1; }
    .actions Button { margin-right: 1; }
    #summary_box { padding: 1 2; border: solid $accent; height: auto; margin: 1; }
    #status_line { padding: 0 2; height: auto; min-height: 2; color: $text; }
    """

    BINDINGS = [
        Binding("f5", "run_verify", "Поверка (F5)"),
        Binding("f6", "run_design", "Подбор (F6)"),
        Binding("ctrl+e", "export_all", "Экспорт (Ctrl+E)"),
        Binding("q", "quit", "Выход"),
    ]

    def __init__(self, project_path: Path | None = None) -> None:
        super().__init__()
        self.project_path = project_path
        self.choices: DesignChoices = DesignChoices()
        self.spec: MotorSpec = MotorSpec(p2_kw=90.0, speed_rpm=1000.0, voltage_v=380.0, connection="delta")
        if project_path is not None and Path(project_path).is_file():
            self.spec, self.choices = load_project(Path(project_path))
        self.last_result: MotorCalculationResult | None = None

    def compose(self) -> ComposeResult:
        yield Header()
        with TabbedContent():
            with TabPane("Ввод / ТЗ", id="tab_input"):
                with Vertical():
                    with Horizontal(classes="form-row"):
                        yield Label("Тип ротора (wound/cage):")
                        yield Input(self.spec.rotor_type, id="in_rotor_type")
                    with Horizontal(classes="form-row"):
                        yield Label("Мощность P2, кВт:")
                        yield Input(str(self.spec.p2_kw), id="in_p2")
                    with Horizontal(classes="form-row"):
                        yield Label("Скорость, об/мин:")
                        yield Input(str(self.spec.speed_rpm), id="in_rpm")
                    with Horizontal(classes="form-row"):
                        yield Label("Напряжение U, В:")
                        yield Input(str(self.spec.voltage_v), id="in_voltage")
                    with Horizontal(classes="form-row"):
                        yield Label("Соединение (delta/star):")
                        yield Input(self.spec.connection, id="in_conn")
                    with Horizontal(classes="form-row"):
                        yield Label("Каталог экспорта:")
                        yield Input("out", id="in_outdir")
                    with Horizontal(classes="actions"):
                        yield Button("Поверка [F5]", id="btn_verify", variant="primary")
                        yield Button("Подбор [F6]", id="btn_design", variant="success")
                        yield Button("Экспорт MD/JSON/PDF/DXF [Ctrl+E]", id="btn_export")
                    yield Static("Нажмите F5 для поверочного расчёта или F6 для автоматического подбора.", id="status_line")
            with TabPane("Результаты", id="tab_results"):
                yield Static("Расчёт ещё не выполнялся.", id="summary_box")
                yield DataTable(id="tbl_working")
            with TabPane("Поверки", id="tab_checks"):
                yield DataTable(id="tbl_checks")
            with TabPane("Шаги расчёта", id="tab_steps"):
                yield DataTable(id="tbl_steps")
        yield Footer()

    def on_mount(self) -> None:
        tbl_w = self.query_one("#tbl_working", DataTable)
        tbl_w.add_columns("P2/P2н", "P2, кВт", "s", "I1, А", "cos φ", "η, %", "P1, кВт")
        tbl_c = self.query_one("#tbl_checks", DataTable)
        tbl_c.add_columns("Статус", "Поверка", "Факт", "Допуск", "Источник")
        tbl_s = self.query_one("#tbl_steps", DataTable)
        tbl_s.add_columns("Параметр", "Формула", "Значение", "Ед.", "Источник")

    def _read_spec_from_form(self) -> MotorSpec:
        rotor_type = self.query_one("#in_rotor_type", Input).value.strip().lower()
        if rotor_type not in ("wound", "cage"):
            raise ValueError(f"Тип ротора должен быть 'wound' или 'cage' (задано {rotor_type!r})")
        p2 = float(self.query_one("#in_p2", Input).value.strip())
        rpm = float(self.query_one("#in_rpm", Input).value.strip())
        voltage = float(self.query_one("#in_voltage", Input).value.strip())
        conn = self.query_one("#in_conn", Input).value.strip().lower()
        if rotor_type != self.spec.rotor_type:
            default_ip = "IP44" if rotor_type == "cage" else "IP23"
            default_cooling = "IC0141" if rotor_type == "cage" else "IC01"
            default_class = "B" if rotor_type == "cage" else "F"
            return replace(
                self.spec,
                rotor_type=rotor_type,
                ip=default_ip,
                cooling=default_cooling,
                insulation_class=default_class,
                p2_kw=p2,
                speed_rpm=rpm,
                voltage_v=voltage,
                connection=conn,
            )
        return replace(
            self.spec,
            p2_kw=p2,
            speed_rpm=rpm,
            voltage_v=voltage,
            connection=conn,
        )

    def _render_result(self, res: MotorCalculationResult, note: str = "") -> None:
        self.last_result = res
        lines = [f"Статус: {res.status.value}" + (f"  ({note})" if note else "")]
        if res.dimensions and res.operating:
            d = res.dimensions
            op = res.operating.nominal
            lines.append(
                f"h={d.height_mm} мм | Dн1={d.dn1_mm:.0f} / D1={d.d1_mm:.1f} мм | "
                f"l1/l2={d.l1_mm:.0f}/{d.l2_mm:.0f} мм | z1/z2={d.z1}/{d.z2}"
            )
            lines.append(
                f"η = {op.eta_pct:.2f} % | cos φ = {op.cos_phi:.3f} | "
                f"sн = {op.slip:.4f} ({op.speed_rpm:.1f} об/мин) | I1 = {op.i1_a:.1f} А"
            )
        if res.torque:
            lines.append(f"Mmax/Mн = {res.torque.m_max_ratio:.2f} | sм = {res.torque.s_critical:.3f}")
        if res.starting:
            lines.append(f"Iп/Iн = {res.starting.i_start_ratio:.2f} | Mп/Mн = {res.starting.m_start_ratio:.2f}")
        if res.thermal:
            t_st = f"{res.thermal.stator_temp_c:.1f} °C" if res.thermal.stator_temp_c is not None else "NOT_EVALUATED"
            t_rt = f"{res.thermal.rotor_temp_c:.1f} °C" if res.thermal.rotor_temp_c is not None else "—"
            lines.append(
                f"T статора = {t_st} | T ротора = {t_rt} (предел {res.thermal.class_limit_c:.0f} °C)"
            )
        if res.mechanical:
            lines.append(
                f"Масса = {res.mechanical.total_mass_kg:.1f} кг | J = {res.mechanical.inertia_kg_m2:.2f} кг·м²"
            )
        if res.construction:
            sh = res.construction.shaft
            brg = res.construction.bearing_de
            lines.append(
                f"Вал dк/dп/D2 = {sh.d_extension_mm:g}/{sh.d_bearing_mm:g}/{sh.d_core_seat_mm:.1f} мм | "
                f"Подшипник {brg.designation_gost} ({brg.designation_iso}) | Балансировка {res.construction.balancing.grade}"
            )
        self.query_one("#summary_box", Static).update("\n".join(lines))
        self.query_one("#status_line", Static).update(lines[0])

        tbl_w = self.query_one("#tbl_working", DataTable)
        tbl_w.clear()
        if res.operating:
            for pt in res.operating.working_points:
                tbl_w.add_row(
                    f"{pt.load_fraction:.2f}",
                    f"{pt.p2_kw:.1f}",
                    f"{pt.slip:.4f}",
                    f"{pt.i1_a:.1f}",
                    f"{pt.cos_phi:.3f}",
                    f"{pt.eta_pct:.2f}",
                    f"{pt.p1_w / 1000:.2f}",
                )

        tbl_c = self.query_one("#tbl_checks", DataTable)
        tbl_c.clear()
        for c in res.checks:
            tbl_c.add_row(c.severity.value, c.title, "" if c.actual is None else str(c.actual), c.limit, c.source)

        tbl_s = self.query_one("#tbl_steps", DataTable)
        tbl_s.clear()
        for st in res.steps:
            val_s = f"{st.value:.4g}" if isinstance(st.value, float) else str(st.value)
            tbl_s.add_row(st.title, st.formula, val_s, st.unit, st.source)

    def action_run_verify(self) -> None:
        try:
            spec = self._read_spec_from_form()
            res = verify_motor(spec, self.choices)
            self._render_result(res, note="поверочный расчёт")
        except Exception as exc:
            self.query_one("#status_line", Static).update(f"Ошибка ввода/расчёта: {exc}")

    def action_run_design(self) -> None:
        try:
            spec = self._read_spec_from_form()
            run = design_motor(spec)
            if run.best is None:
                reason = summarize_search_failure(run)
                msg = f"Подбор не нашёл решения ({run.status}, проверено {run.candidates_evaluated})."
                if reason:
                    msg += f"\nПричина: {reason}"
                self.query_one("#status_line", Static).update(msg)
                self.query_one("#summary_box", Static).update(msg)
                return
            self.spec = run.best.spec
            self.choices = run.best.choices
            self._render_result(run.best, note=f"подбор: {run.feasible_count}/{run.candidates_evaluated} доп.")
        except Exception as exc:
            self.query_one("#status_line", Static).update(f"Ошибка подбора: {exc}")

    def action_export_all(self) -> None:
        if self.last_result is None:
            self.query_one("#status_line", Static).update("Сначала выполните расчёт (F5 или F6).")
            return
        try:
            out_dir = Path(self.query_one("#in_outdir", Input).value.strip() or "out")
            out_dir.mkdir(parents=True, exist_ok=True)
            write_markdown(self.last_result, out_dir / "report.md")
            write_json(self.last_result, out_dir / "result.json")
            if self.last_result.construction is not None:
                write_bom_markdown(self.last_result, out_dir / "bom.md")
                write_bom_csv(self.last_result, out_dir / "bom.csv")
            dxf_written: list[Path] = []
            if self.last_result.geometry is not None:
                from ..drawings.dxf import export_construction_dxf_sheets, export_dxf_sheets
                from ..drawings.pdf import export_construction_pdf_sheets, export_pdf_sheets

                export_pdf_sheets(self.last_result, out_dir)
                dxf_written.extend(export_dxf_sheets(self.last_result, out_dir))
                if self.last_result.construction is not None:
                    export_construction_pdf_sheets(self.last_result, out_dir)
                    dxf_written.extend(export_construction_dxf_sheets(self.last_result, out_dir))
            norm_checks = run_normcontrol(self.last_result, dxf_paths=dxf_written)
            write_normcontrol_markdown(self.last_result, norm_checks, out_dir / "normcontrol.md")
            norm_bad = [c.id for c in norm_checks if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)]
            norm_tag = "НОРМОКОНТРОЛЬ PASS" if not norm_bad else f"НОРМОКОНТРОЛЬ FAIL: {', '.join(norm_bad)}"
            self.query_one("#status_line", Static).update(f"Экспортировано в {out_dir.resolve()} | {norm_tag}")
        except Exception as exc:
            self.query_one("#status_line", Static).update(f"Ошибка экспорта: {exc}")

    def on_button_pressed(self, event: Button.Pressed) -> None:
        if event.button.id == "btn_verify":
            self.action_run_verify()
        elif event.button.id == "btn_design":
            self.action_run_design()
        elif event.button.id == "btn_export":
            self.action_export_all()
