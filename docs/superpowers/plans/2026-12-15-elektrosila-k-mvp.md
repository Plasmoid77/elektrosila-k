# `elektrosila-k` MVP Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a clean, modular Linux Python package (`elektrosila`) that automates Goldberg ch. 9 wound-rotor induction motor (ADFR) design and verification end-to-end (§9-2 – §9-14), exports ESKD PDF and true-entity 2D DXF drawings of the active part, and exposes both a CLI and a Textual TUI over a GUI-ready facade API.

**Architecture:** Pure-stdlib typed calculation core (`src/elektrosila/domain/`, `reference/`, `calculation/`, `solver.py`, `design.py`) with frozen dataclasses and explicit 6-level check severity; parametric 2D CAD geometry (`drawings/geometry.py`) feeding both Matplotlib ESKD PDF sheets and `ezdxf` DXF export; Textual TUI and CLI strictly isolated behind `design.py`.

**Tech Stack:** Python 3.12+ (stdlib core), `matplotlib`, `ezdxf`, `textual`, `unittest`, `uv` for local `.venv`.

**Spec:** `docs/superpowers/specs/2026-12-15-elektrosila-k-design.md`

## Global Constraints

- Linux-only target for MVP; no PySide6/Qt, no Windows scripts/launchers.
- Open repository (`elektrosila-k`), no `LICENSE` file yet; zero textbook scan images (`fig9_23_scan_crop.png` etc.) copied into repo.
- Core packages (`domain`, `reference`, `calculation`, `solver`, `design`, `reports`) must use **Python standard library only** (`matplotlib`, `ezdxf`, `textual` live strictly under `drawings/` and `tui/`).
- All domain contracts are frozen `dataclass` types with explicit units in field names (`_mm`, `_kw`, `_v`, `_a`, `_ohm`, `_t`, `_c`, `_kg`, `_kg_m2`, `_w`, `_pct`).
- No silent extrapolation on curves/tables; missing or out-of-domain branches return explicit `UNSUPPORTED` / `ERROR` status.
- Empirical 10% yoke-to-slot height balance is `CheckSeverity.WARNING`, never `FAIL`.
- Keep architecture simple and flat — no DI containers, plugin registries, or single-use abstractions.

## Review Focus

1. **Variant 8 end-to-end (90 kW, 1000 rpm, 380 V Δ):** must complete without blocking on the 10% yoke/slot heuristic or missing `19.5×2.10 mm` rotor strip, matching coursework within 2% on key KPIs (η ≈ 89.6%, cos φ ≈ 0.862, Mmax/Mn ≈ 1.74, stator ≈ 120.1 °C, rotor ≈ 141.9 °C) — pinned in Task 5 & Task 6.
2. **Loaded-speed mismatch propagation:** supplying `speed_kind="nominal_loaded"` with inconsistent `speed_rpm` (e.g., 900 rpm on 250 kW / 1000 rpm sync) MUST mark `INPUT_NOMINAL_SPEED_VS_CALCULATED` as `FAIL` and set `result.status == OverallStatus.FAIL` — pinned in Task 4.
3. **Out-of-domain / unsupported inputs:** non-50 Hz frequency, catalog dash combinations, or out-of-range curve queries MUST return structured `UNSUPPORTED`/`ERROR` results without crashing with raw `KeyError` or extrapolating — pinned in Task 2 & Task 5.
4. **True CAD DXF entities across motor sizes:** DXF output MUST contain genuine `ARC` and `CIRCLE` entities (no 720-segment circle approximations) and generate cleanly for multiple frames (`Dn1=520, nk2=12` and `Dn1=590, nk2=0`) — pinned in Task 7.
5. **Thermal insulation & limit checks:** exposing `m_t_prime` and `insulation_one_sided_factor` in `DesignChoices` MUST flag `FAIL` on `THERMAL_CLASS_LIMIT` when rotor or stator temperature exceeds class limit (`155 °C` for F) — pinned in Task 4.

---

### Task 1: Project Scaffolding, Domain Models & Cleaned Reference Data

**Files:**
- Create: `pyproject.toml`, `.gitignore`, `README.md`
- Create: `src/elektrosila/__init__.py`
- Create: `src/elektrosila/domain/__init__.py`, `inputs.py`, `checks.py`, `geometry.py`, `results.py`
- Create: `src/elektrosila/reference/__init__.py`, `catalog.py`, `curves.py`, `steel.py`
- Create: `src/elektrosila/reference/data/*.json` (cleaned from FAZA v0.15, stripping raw pixel arrays, fixing `9-4B_b8` / `9-2b` / `9-3b` domain overlaps/gaps, adding `19.5×2.10` rotor bar; zero scan images)
- Test: `tests/test_reference.py`

**Interfaces:**
- Produces:
  - `MotorSpec(p2_kw, speed_rpm, speed_kind, poles=None, frequency_hz=50.0, voltage_v=380.0, connection="delta", ip="IP23", cooling="IC01", insulation_class="F", phases=3)`
  - `DesignChoices(shaft_height_mm=None, dn1_mm=None, d1_mm=None, l1_mm=None, l2_mm=None, delta_mm=None, z1=None, z2=None, coil_pitch_slots=None, parallel_branches=None, conductors_per_slot=None, stator_wire_id=None, stator_ca=None, stator_cb=None, rotor_bar_id=None, rotor_elementary_count=None, b_c1_t=None, b_z1_max_t=None, b_c2_t=None, b_z2_max_t=None, wedge_height_stator_mm=None, wedge_height_rotor_mm=None, axial_ducts_count=None, axial_duct_diameter_mm=None, k_ob1_preliminary=None, winding_insertion=None, k_mx=None, m_t_prime=1.48, t_env_c=40.0, insulation_one_sided_factor=0.5, thermal_params=None)`
  - `CheckSeverity` enum (`ERROR`, `FAIL`, `WARNING`, `UNSUPPORTED`, `NOT_EVALUATED`, `PASS`), `OverallStatus` enum, `CheckResult`, `CalculationStep`
  - `SlotGeometry`, `MotorGeometry`, `MotorCalculationResult` (with `.to_dict()`)
  - `reference.catalog`: `adfr_catalog_candidates(p2_kw, sync_rpm)`, `outer_diameter_mm(h)`, `air_gap_mm(h, poles)`, `slot_pair(h, poles)`, `stator_profile(h, poles)`, `round_wires()`, `rect_wires()`, `rotor_bars()`, `is_valid_voltage(v, h)`
  - `reference.curves`: `evaluate_curve(curve_id, x, *, adfr_ip23=False) -> CurveEvaluation`, `evaluate_eta(p2_kw, poles, *, adfr_ip23=True)`, `evaluate_cos_phi(p2_kw, poles, *, adfr_ip23=True)`, `evaluate_load_curves(branch, dn1_mm)`
  - `reference.steel`: `steel_2312_tooth_h(b_t, k_z) -> float`, `steel_2312_yoke_h(b_t) -> float`, `app15_b_correction(b_t, k_z) -> float`

- [ ] **Step 1: Create `pyproject.toml`, `.gitignore`, `.venv` (via `uv`), and cleaned reference data extractor script**
  - Clean `graph_functions.json` → `reference/data/curves.json` (only runtime fit parameters + domain + branch metadata, stripping `v04_pixels`/raw scan logs), add `19.5×2.10 mm` copper strip (`area_mm2=40.95`) to `rotor_bar_catalog.json`, support `380/400/660/690/6000 V` in `voltage_catalog.json`.
- [ ] **Step 2: Write failing tests in `tests/test_reference.py`**
  - `test_catalog_lookup_variant8_and_dash_rejection`: `adfr_catalog_candidates(90, 1000)` returns `h=280`; unsupported pair returns `[]`.
  - `test_rotor_bar_catalog_includes_variant8_strip`: finds `19.5×2.10 mm` bar and bars `> 100 mm²`.
  - `test_voltage_catalog_allows_380_660_and_400_690`: returns `True` for 380, 400, 660, 690 at `h=280`.
  - `test_curves_preindexed_no_extrapolation_and_no_overlap`: `evaluate_eta(90, 6)` and `evaluate_cos_phi(400, 6)` succeed uniquely; out-of-domain raises `ValueError`.
  - `test_steel_2312_interpolation_and_app15`: checks known nodes in tooth/yoke tables and App. 15 lookup for `B=1.87 T, k_z=0.68`.
  - `test_domain_dataclasses_frozen_and_serializable`: `MotorSpec` / `CheckResult` immutability + JSON round-trip.
- [ ] **Step 3: Run `python3 -m unittest tests/test_reference.py -v` and confirm FAIL**
- [ ] **Step 4: Implement `domain/*` and `reference/*`**
- [ ] **Step 5: Run `python3 -m unittest tests/test_reference.py -v` and confirm PASS**
- [ ] **Step 6: Commit Task 1**

---

### Task 2: Dimensions, Stator & Wound-Rotor Core Stages (§9-2 – §9-6)

**Files:**
- Create: `src/elektrosila/calculation/__init__.py`
- Create: `src/elektrosila/calculation/dimensions.py`
- Create: `src/elektrosila/calculation/stator.py`
- Create: `src/elektrosila/calculation/rotor_wound.py`
- Test: `tests/test_dimensions_stator_rotor.py`

**Interfaces:**
- Consumes: `domain.*`, `reference.*`
- Produces:
  - `calc_dimensions(spec: MotorSpec, choices: DesignChoices) -> StageOutcome[DimensionsResult]`
  - `calc_stator(spec: MotorSpec, dims: DimensionsResult, choices: DesignChoices) -> StageOutcome[StatorResult]`
  - `calc_rotor_wound(spec: MotorSpec, dims: DimensionsResult, stator: StatorResult, choices: DesignChoices) -> StageOutcome[RotorWoundResult]`
  - `build_motor_geometry(dims: DimensionsResult, stator: StatorResult, rotor: RotorWoundResult) -> MotorGeometry`

- [ ] **Step 1: Write failing tests in `tests/test_dimensions_stator_rotor.py`**
  - `test_dimensions_variant8_and_l2_plus_5`: verifies `Dn1=520`, `D1=371..371.4`, `l1=185`, `l2=190` (`l1+5`, fixing FAZA's `l1-5` bug), `delta=0.8`.
  - `test_dimensions_unsupported_frequency_and_catalog_dash`: `frequency_hz=60` and unlisted `(p2_kw, speed_rpm)` return `CheckSeverity.UNSUPPORTED` cleanly (no raw exception).
  - `test_stator_rect_semi_open_variant8`: matches `w1=96`, `hp1=40.0`, `bp1=8.8`, `hc1=34.5`, `Bz1max≈1.80`, uses `wire.insulation_double_mm`, and emits `WARNING` (not `FAIL`) on 14.8% yoke-slot balance.
  - `test_rotor_wound_allows_all_bars_and_variant8_strip`: verifies `rotor_wound` accepts `19.5×2.10` strip (`hp2=47.3`, `bp2=4.0`, `hc2=66.4`, `Uk<=1200 V`) and does NOT filter out bars `> 100 mm²` for `c=1`.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `dimensions.py`, `stator.py`, `rotor_wound.py`** (pure functions, no global state, explicit `CalculationStep` + `CheckResult` lists)
- [ ] **Step 4: Run `python3 -m unittest tests/test_dimensions_stator_rotor.py -v` and confirm PASS**
- [ ] **Step 5: Commit Task 2**

---

### Task 3: Magnetic Circuit & Equivalent Circuit Stages (§9-7 – §9-8)

**Files:**
- Create: `src/elektrosila/calculation/magnetic.py`
- Create: `src/elektrosila/calculation/circuit.py`
- Test: `tests/test_magnetic_circuit.py`

**Interfaces:**
- Consumes: `DimensionsResult`, `StatorResult`, `RotorWoundResult`, `reference.steel`
- Produces:
  - `calc_magnetic(spec, dims, stator, rotor, choices) -> StageOutcome[MagneticResult]`
  - `calc_circuit(spec, dims, stator, rotor, mag, choices) -> StageOutcome[CircuitResult]`

- [ ] **Step 1: Write failing tests in `tests/test_magnetic_circuit.py`**
  - `test_magnetic_trap_slot_kz_includes_minus_one`: verifies trapezoidal stator `kz = t_z/(bz*kc) - 1` (regression test for FAZA `magnetic.py:70`).
  - `test_magnetic_lazy_simpson_skips_3_section_when_bmax_le_1_8`: verifies no crash when `Bmin < 1.2 T` and `Bmax <= 1.8 T`.
  - `test_magnetic_and_circuit_variant8`: verifies `k_delta`, `F_sigma`, `k_nas`, `Im`, `xm`, `r1≈0.0849 Ω`, `x1`, `r2'`, `x2'`, `tau1`, `rho1`, `r1'`, `x1'`, `r2''`, `x2''` against Variant 8 coursework within 2%.
  - `test_circuit_uses_actual_wedge_height_and_690v`: verifies `wedge_height_mm` flows into `lambda_p1` and `690 V` does not abort.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `magnetic.py` and `circuit.py`**
- [ ] **Step 4: Run `python3 -m unittest tests/test_magnetic_circuit.py -v` and confirm PASS**
- [ ] **Step 5: Commit Task 3**

---

### Task 4: Operating Modes, Circle Diagram, Max Torque, Thermal & Mechanical (§9-9 – §9-14)

**Files:**
- Create: `src/elektrosila/calculation/operating.py`
- Create: `src/elektrosila/calculation/torque.py`
- Create: `src/elektrosila/calculation/thermal.py`
- Create: `src/elektrosila/calculation/mechanical.py`
- Test: `tests/test_operating_torque_thermal_mech.py`

**Interfaces:**
- Consumes: `DimensionsResult`, `StatorResult`, `RotorWoundResult`, `MagneticResult`, `CircuitResult`, `DesignChoices`
- Produces:
  - `solve_load_point(p2_kw, circuit, no_load, spec) -> LoadPointResult` (single unified kernel)
  - `calc_operating(spec, dims, stator, rotor, mag, circuit, choices) -> StageOutcome[OperatingResult]` (includes no-load, rated, 5 working points + dense curve points, circle diagram geometry, refined `A1*J1` check, `INPUT_NOMINAL_SPEED_VS_CALCULATED` check)
  - `calc_torque(spec, dims, stator, rotor, circuit, operating, choices) -> StageOutcome[TorqueResult]` (§9-11 saturated `I''_m2`, `Mmax/Mn`, `s_m`)
  - `calc_thermal(spec, dims, stator, rotor, circuit, operating, choices) -> StageOutcome[ThermalResult]` (§9-13 stator + wound rotor temperatures + ventilation `Vv`, `V'v`, `Hv`)
  - `calc_mechanical(spec, dims, stator, rotor, choices) -> StageOutcome[MechanicalResult]` (§9-14 copper/steel/insulation/frame/total masses + `J_id`)

- [ ] **Step 1: Write failing tests in `tests/test_operating_torque_thermal_mech.py`**
  - `test_operating_nominal_and_circle_variant8`: checks `eta≈89.6%`, `cos_phi≈0.862`, `sn≈0.052`, 5 working points monotonic in slip, circle diagram `Da` in `[200, 300]` mm.
  - `test_nominal_loaded_speed_mismatch_fails_check`: `speed_kind="nominal_loaded", speed_rpm=900` on 1000 rpm sync produces `CheckSeverity.FAIL` on `INPUT_NOMINAL_SPEED_VS_CALCULATED`.
  - `test_refined_a1j1_check_flagged_when_exceeded`: confirms refined `A1*J1` re-check triggers `WARNING`/`FAIL` when over limit.
  - `test_torque_variant8`: checks `Mmax/Mn ≈ 1.74` (`> 1.6`), `s_m ≈ 0.167`.
  - `test_thermal_variant8_and_class_limit_failure`: with `insulation_one_sided_factor=0.5` gives stator ≈ `120.1 °C`, rotor ≈ `141.9 °C` (`PASS`); with `insulation_one_sided_factor=1.0` exceeds `155 °C` and emits `CheckSeverity.FAIL` on `THERMAL_CLASS_LIMIT`.
  - `test_mechanical_variant8`: checks total mass ≈ `627 kg` and `J_id ≈ 2.41 kg·m²`.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `operating.py`, `torque.py`, `thermal.py`, `mechanical.py`**
- [ ] **Step 4: Run `python3 -m unittest tests/test_operating_torque_thermal_mech.py -v` and confirm PASS**
- [ ] **Step 5: Commit Task 4**

---

### Task 5: Public Facade (`design.py`), Benchmarks & Markdown/JSON Reports

**Files:**
- Create: `src/elektrosila/design.py`
- Create: `src/elektrosila/reports/__init__.py`, `markdown.py`
- Create: `examples/variant8_90kw_1000rpm.json`, `examples/book_160kw_1000rpm.json`, `examples/faza_250kw_1000rpm.json`
- Test: `tests/test_benchmarks.py`

**Interfaces:**
- Consumes: `domain.*`, `calculation.*`
- Produces:
  - `verify_motor(spec: MotorSpec, choices: DesignChoices | None = None) -> MotorCalculationResult`
  - `load_project(path: Path) -> tuple[MotorSpec, DesignChoices]`
  - `save_project(path: Path, spec: MotorSpec, choices: DesignChoices) -> None`
  - `reports.markdown.render_markdown(result: MotorCalculationResult) -> str`
  - `reports.markdown.write_json(result: MotorCalculationResult, path: Path) -> None`

- [ ] **Step 1: Write failing tests in `tests/test_benchmarks.py`**
  - `test_benchmark_variant8_90kw`: loads `examples/variant8_90kw_1000rpm.json`, runs `verify_motor()`, asserts `status == OverallStatus.PASS` (or `PASS_WITH_WARNINGS`), `eta` within `±0.5 pp` of `89.6%`, `cos_phi` within `±0.01` of `0.862`, `Mmax/Mn` within `±0.05` of `1.74`, `stator_temp_c` within `±3 °C` of `120.1`, `rotor_temp_c` within `±3 °C` of `141.9`, `total_mass_kg` within `±15 kg` of `627`.
  - `test_benchmark_book_160kw`: loads `examples/book_160kw_1000rpm.json` (Goldberg Engine #2), verifies key checkpoints (`w1`, `Im`, `r1`, `eta`, `cos_phi`, `Mmax/Mn`, temperatures) within 3%.
  - `test_benchmark_faza_250kw`: loads `examples/faza_250kw_1000rpm.json`, verifies `eta ≈ 92.98%`, `cos_phi ≈ 0.839`, and verifies `nominal_loaded` mismatch sets `result.status == OverallStatus.FAIL`.
  - `test_markdown_and_json_report_complete`: renders report with Russian labels (zero raw internal snake_case check IDs leaked as titles) and valid JSON.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `design.py`, `reports/markdown.py`, and the 3 JSON examples**
- [ ] **Step 4: Run `python3 -m unittest tests/test_benchmarks.py -v` and confirm PASS**
- [ ] **Step 5: Commit Task 5**

---

### Task 6: Design Solver (`solver.py`) with Outer-Loop Backtracking

**Files:**
- Create: `src/elektrosila/solver.py`
- Modify: `src/elektrosila/design.py` (wire `design_motor()`)
- Test: `tests/test_solver.py`

**Interfaces:**
- Consumes: `design.verify_motor`, `reference.catalog`, `calculation.*`
- Produces:
  - `DesignLimits(max_candidates: int = 500, max_seconds: float = 15.0)`
  - `DesignSearchResult(best: MotorCalculationResult | None, candidates_evaluated: int, feasible_count: int, status: str, trace: tuple[dict, ...])`
  - `design_motor(spec: MotorSpec, overrides: DesignChoices | None = None, limits: DesignLimits | None = None) -> DesignSearchResult`

- [ ] **Step 1: Write failing tests in `tests/test_solver.py`**
  - `test_design_motor_finds_feasible_90kw_variant8_spec`: given only `MotorSpec(p2_kw=90, speed_rpm=1000, speed_kind="synchronous", voltage_v=380, connection="delta")`, `design_motor()` finds a feasible ADFR passing all mandatory checks (including thermal & max torque) in `< 5 s`.
  - `test_design_motor_backtracks_on_downstream_failure`: verifies that when the first stator candidate causes a downstream rotor/thermal `FAIL`, the solver advances to the next stator/height candidate and succeeds instead of aborting.
  - `test_design_motor_ranks_feasible_by_warnings_and_efficiency`: prefers fewer warnings and higher efficiency.
  - `test_design_motor_unsupported_returns_clean_status`: unsupported `MotorSpec` stops immediately without brute-force spin.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `solver.py` and wire `design_motor` in `design.py`** (smart discrete enumeration of `(height, config, wire, bar)` using analytical bounds — NO redundant `Bz2_prime` axis and NO per-candidate SHA-256 disk flush)
- [ ] **Step 4: Run `python3 -m unittest tests/test_solver.py -v` and confirm PASS**
- [ ] **Step 5: Commit Task 6**

---

### Task 7: Unified 2D Geometry & Parametric PDF + DXF Drawings (`drawings/`)

**Files:**
- Create: `src/elektrosila/drawings/__init__.py`, `geometry.py`, `pdf.py`, `dxf.py`
- Copy asset: `src/elektrosila/drawings/assets/osifont.ttf` (from coursework, note provenance in `README.md`)
- Test: `tests/test_drawings.py`

**Interfaces:**
- Consumes: `MotorGeometry`, `MotorCalculationResult`
- Produces:
  - `DrawingPrimitives`: `Line2D`, `Arc2D`, `Circle2D`, `SlotOutline2D`, `CoreDrawing2D`
  - `build_core_drawings(geom: MotorGeometry) -> tuple[CoreDrawing2D, CoreDrawing2D]` (pure math, stdlib only)
  - `export_pdf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]` (`stator_A3.pdf`, `rotor_A3.pdf`, `assembly_A3.pdf`, `characteristics_A4.pdf` with automatic standard GOST scale selection!)
  - `export_dxf_sheets(result: MotorCalculationResult, out_dir: Path) -> list[Path]` (`stator.dxf`, `rotor.dxf`, `assembly.dxf` with layers `CONTOUR`, `AXIS`, `DIMENSIONS`, `DUCTS` and true `ARC`/`CIRCLE`/`LINE` entities)

- [ ] **Step 1: Write failing tests in `tests/test_drawings.py`**
  - `test_dxf_exports_true_arcs_and_circles_for_90kw_and_160kw`: runs `export_dxf_sheets()` for both 90 kW (`Dn1=520, nk2=12`) and 160 kW (`Dn1=590, nk2=0`), reads back via `ezdxf.readfile()`, asserts `ARC`, `CIRCLE`, and `LINE` entity counts > 0, `nk2=0` produces 0 duct circles, and outer diameter circle matches `Dn1 / 2`.
  - `test_pdf_sheets_created_and_nonempty`: runs `export_pdf_sheets()`, asserts 4 valid PDF files (`%PDF-` header, size > 5 KB) including working characteristics sheet.
  - `test_auto_gost_scale_fits_a3_for_large_frames`: verifies scale picks standard GOST reduction (`1:2`, `1:2.5`, `1:4`, `1:5`) so outer diameter fits inside A3 drawing frame without overlapping the 185×55 title block.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `drawings/geometry.py`, `drawings/dxf.py`, `drawings/pdf.py`**
- [ ] **Step 4: Run `python3 -m unittest tests/test_drawings.py -v` and confirm PASS**
- [ ] **Step 5: Commit Task 7**

---

### Task 8: Linux CLI (`cli.py`) & Textual TUI (`tui/app.py`) + Full Integration Verification

**Files:**
- Create: `src/elektrosila/cli.py`, `src/elektrosila/__main__.py`
- Create: `src/elektrosila/tui/__init__.py`, `src/elektrosila/tui/app.py`
- Update: `README.md` (install, CLI, TUI, architecture, benchmarks, known engineering caveats)
- Test: `tests/test_cli_tui.py`

**Interfaces:**
- Consumes: `design.verify_motor`, `design.design_motor`, `design.load_project`, `reports.markdown`, `drawings.pdf`, `drawings.dxf`
- Produces:
  - Entry points in `pyproject.toml`: `elektrosila = "elektrosila.cli:main"`
  - CLI subcommands:
    - `elektrosila verify <project.json> [--out-dir <dir>] [--pdf] [--dxf]`
    - `elektrosila design --p2 <kw> --rpm <rpm> [--voltage <v>] [--connection delta|star] [--out-dir <dir>] [--pdf] [--dxf]`
    - `elektrosila tui [project.json]`
  - Textual `ElektrosilaApp(App)`: tabs for **Ввод / ТЗ**, **Результаты и КПД**, **Поверки** (color-coded `PASS/WARNING/FAIL`), **Шаги расчёта**, and **Экспорт (MD/JSON/PDF/DXF)** — calling ONLY `design.py` and exporters.

- [ ] **Step 1: Write failing tests in `tests/test_cli_tui.py`**
  - `test_cli_verify_variant8_generates_all_artifacts`: runs `cli.main(["verify", "examples/variant8_90kw_1000rpm.json", "--out-dir", tmp, "--pdf", "--dxf"])`, asserts exit code `0` and creation of `report.md`, `result.json`, PDFs, and DXFs.
  - `test_cli_design_90kw`: runs `cli.main(["design", "--p2", "90", "--rpm", "1000", "--voltage", "380", "--connection", "delta", "--out-dir", tmp])`, asserts exit code `0`.
  - `test_tui_pilot_loads_and_runs_verification`: runs `ElektrosilaApp` asynchronously with Textual's headless `app.run_test()`, triggers calculation on Variant 8 preset, asserts KPI summary and checks table populate without errors.
- [ ] **Step 2: Run tests to verify FAIL**
- [ ] **Step 3: Implement `cli.py`, `__main__.py`, `tui/app.py`, and finalize `README.md`**
- [ ] **Step 4: Run full test suite (`python3 -m unittest discover -s tests -v`) and verify ALL tests pass**
- [ ] **Step 5: Commit Task 8**

---

## Self-Review Notes
- **Spec coverage:** Every MVP requirement (stdlib typed core, cleaned FAZA tables/curves, fixed FAZA bugs, ADFR §9-2–9-14, verify & design modes with backtracking, PDF + DXF drawings, CLI + Textual TUI, 3 benchmarks, no Windows/PySide6/scans) maps to Tasks 1–8.
- **Interface consistency:** Exact class/function names match across `domain` → `calculation` → `design` → `solver`/`drawings`/`cli`/`tui`.
- **Review Focus:** All 5 high-risk failure modes are explicitly pinned to unit/integration tests in Tasks 2, 4, 5, 6, and 7.
