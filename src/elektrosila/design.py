"""Public facade API for elektrosila (shared by CLI, TUI, and future GUI)."""

from __future__ import annotations

import json
from dataclasses import fields
from pathlib import Path
from typing import Any

from .calculation import (
    build_cage_motor_geometry,
    build_motor_geometry,
    calc_circuit,
    calc_circuit_cage,
    calc_construction,
    calc_dimensions,
    calc_dimensions_cage,
    calc_magnetic,
    calc_magnetic_cage,
    calc_mechanical,
    calc_mechanical_cage,
    calc_operating,
    calc_operating_cage,
    calc_rotor_cage,
    calc_rotor_wound,
    calc_starting_cage,
    calc_stator,
    calc_stator_cage,
    calc_thermal,
    calc_thermal_cage,
    calc_torque,
    calc_torque_cage,
)
from .domain import (
    CalculationStep,
    CheckResult,
    DesignChoices,
    MotorCalculationResult,
    MotorSpec,
)
from .domain.checks import derive_overall_status
from .solver import DesignLimits, DesignSearchResult, run_design_search

SCHEMA_VERSION = "0.1.0"


def design_motor(
    spec: MotorSpec,
    overrides: DesignChoices | None = None,
    limits: DesignLimits | None = None,
) -> DesignSearchResult:
    """Automatic ADFR design search with downstream backtracking."""
    return run_design_search(spec, verify_motor, overrides=overrides, limits=limits)


def _verify_cage(spec: MotorSpec, ch: DesignChoices) -> MotorCalculationResult:
    """Run full ADKZ (squirrel-cage) verification pipeline (§9-2 – §9-14)."""
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def wrap(
        *,
        dims=None,
        stator=None,
        rotor_cage=None,
        geom=None,
        mag=None,
        circuit=None,
        operating=None,
        torque=None,
        starting=None,
        thermal=None,
        mechanical=None,
        construction=None,
    ) -> MotorCalculationResult:
        all_checks = tuple(checks)
        return MotorCalculationResult(
            schema_version=SCHEMA_VERSION,
            status=derive_overall_status(all_checks),
            spec=spec,
            choices=ch,
            geometry=geom,
            dimensions=dims,
            stator=stator,
            rotor=None,
            rotor_cage=rotor_cage,
            magnetic=mag,
            circuit=circuit,
            operating=operating,
            torque=torque,
            starting=starting,
            thermal=thermal,
            mechanical=mechanical,
            construction=construction,
            steps=tuple(steps),
            checks=all_checks,
        )

    out_dim = calc_dimensions_cage(spec, ch)
    steps.extend(out_dim.steps)
    checks.extend(out_dim.checks)
    if not out_dim.ok or out_dim.value is None:
        return wrap()
    dims = out_dim.value

    out_st = calc_stator_cage(spec, dims, ch)
    steps.extend(out_st.steps)
    checks.extend(out_st.checks)
    if not out_st.ok or out_st.value is None:
        return wrap(dims=dims)
    stator = out_st.value

    out_rt = calc_rotor_cage(spec, dims, stator, ch)
    steps.extend(out_rt.steps)
    checks.extend(out_rt.checks)
    if not out_rt.ok or out_rt.value is None:
        return wrap(dims=dims, stator=stator)
    rotor_cage = out_rt.value
    geom = build_cage_motor_geometry(dims, stator, rotor_cage)

    out_mag = calc_magnetic_cage(spec, dims, stator, rotor_cage, ch)
    steps.extend(out_mag.steps)
    checks.extend(out_mag.checks)
    if not out_mag.ok or out_mag.value is None:
        return wrap(dims=dims, stator=stator, rotor_cage=rotor_cage, geom=geom)
    mag = out_mag.value

    out_cir = calc_circuit_cage(spec, dims, stator, rotor_cage, mag, ch)
    steps.extend(out_cir.steps)
    checks.extend(out_cir.checks)
    if not out_cir.ok or out_cir.value is None:
        return wrap(dims=dims, stator=stator, rotor_cage=rotor_cage, geom=geom, mag=mag)
    circuit = out_cir.value

    out_op = calc_operating_cage(spec, dims, stator, rotor_cage, mag, circuit, ch)
    steps.extend(out_op.steps)
    checks.extend(out_op.checks)
    if not out_op.ok or out_op.value is None:
        return wrap(dims=dims, stator=stator, rotor_cage=rotor_cage, geom=geom, mag=mag, circuit=circuit)
    operating = out_op.value

    out_tq = calc_torque_cage(spec, dims, stator, rotor_cage, circuit, operating, ch)
    steps.extend(out_tq.steps)
    checks.extend(out_tq.checks)
    torque = out_tq.value

    starting = None
    if torque is not None:
        out_start = calc_starting_cage(spec, dims, stator, rotor_cage, circuit, operating, torque, ch)
        steps.extend(out_start.steps)
        checks.extend(out_start.checks)
        starting = out_start.value

    out_th = calc_thermal_cage(spec, dims, stator, rotor_cage, circuit, operating, ch)
    steps.extend(out_th.steps)
    checks.extend(out_th.checks)
    thermal = out_th.value

    out_mech = calc_mechanical_cage(spec, dims, stator, rotor_cage, ch)
    steps.extend(out_mech.steps)
    checks.extend(out_mech.checks)
    mechanical = out_mech.value

    construction = None
    if mechanical is not None:
        out_con = calc_construction(spec, dims, stator, operating, torque, mechanical, rotor_cage=rotor_cage)
        steps.extend(out_con.steps)
        checks.extend(out_con.checks)
        construction = out_con.value

    return wrap(
        dims=dims,
        stator=stator,
        rotor_cage=rotor_cage,
        geom=geom,
        mag=mag,
        circuit=circuit,
        operating=operating,
        torque=torque,
        starting=starting,
        thermal=thermal,
        mechanical=mechanical,
        construction=construction,
    )


def verify_motor(spec: MotorSpec, choices: DesignChoices | None = None) -> MotorCalculationResult:
    """Run full ADFR or ADKZ verification pipeline (§9-2 – §9-14) with explicit choices."""
    ch = choices or DesignChoices()
    if spec.rotor_type == "cage":
        return _verify_cage(spec, ch)
    steps: list[CalculationStep] = []
    checks: list[CheckResult] = []

    def wrap(
        *,
        dims=None,
        stator=None,
        rotor=None,
        geom=None,
        mag=None,
        circuit=None,
        operating=None,
        torque=None,
        thermal=None,
        mechanical=None,
        construction=None,
    ) -> MotorCalculationResult:
        all_checks = tuple(checks)
        return MotorCalculationResult(
            schema_version=SCHEMA_VERSION,
            status=derive_overall_status(all_checks),
            spec=spec,
            choices=ch,
            geometry=geom,
            dimensions=dims,
            stator=stator,
            rotor=rotor,
            magnetic=mag,
            circuit=circuit,
            operating=operating,
            torque=torque,
            thermal=thermal,
            mechanical=mechanical,
            construction=construction,
            steps=tuple(steps),
            checks=all_checks,
        )

    out_dim = calc_dimensions(spec, ch)
    steps.extend(out_dim.steps)
    checks.extend(out_dim.checks)
    if not out_dim.ok or out_dim.value is None:
        return wrap()
    dims = out_dim.value

    out_st = calc_stator(spec, dims, ch)
    steps.extend(out_st.steps)
    checks.extend(out_st.checks)
    if not out_st.ok or out_st.value is None:
        return wrap(dims=dims)
    stator = out_st.value

    out_rt = calc_rotor_wound(spec, dims, stator, ch)
    steps.extend(out_rt.steps)
    checks.extend(out_rt.checks)
    if not out_rt.ok or out_rt.value is None:
        return wrap(dims=dims, stator=stator)
    rotor = out_rt.value
    geom = build_motor_geometry(dims, stator, rotor)

    out_mag = calc_magnetic(spec, dims, stator, rotor, ch)
    steps.extend(out_mag.steps)
    checks.extend(out_mag.checks)
    if not out_mag.ok or out_mag.value is None:
        return wrap(dims=dims, stator=stator, rotor=rotor, geom=geom)
    mag = out_mag.value

    out_cir = calc_circuit(spec, dims, stator, rotor, mag, ch)
    steps.extend(out_cir.steps)
    checks.extend(out_cir.checks)
    if not out_cir.ok or out_cir.value is None:
        return wrap(dims=dims, stator=stator, rotor=rotor, geom=geom, mag=mag)
    circuit = out_cir.value

    out_op = calc_operating(spec, dims, stator, rotor, mag, circuit, ch)
    steps.extend(out_op.steps)
    checks.extend(out_op.checks)
    if not out_op.ok or out_op.value is None:
        return wrap(dims=dims, stator=stator, rotor=rotor, geom=geom, mag=mag, circuit=circuit)
    operating = out_op.value

    out_tq = calc_torque(spec, dims, stator, rotor, circuit, operating, ch)
    steps.extend(out_tq.steps)
    checks.extend(out_tq.checks)
    torque = out_tq.value

    out_th = calc_thermal(spec, dims, stator, rotor, circuit, operating, ch)
    steps.extend(out_th.steps)
    checks.extend(out_th.checks)
    thermal = out_th.value

    out_mech = calc_mechanical(spec, dims, stator, rotor, ch)
    steps.extend(out_mech.steps)
    checks.extend(out_mech.checks)
    mechanical = out_mech.value

    construction = None
    if mechanical is not None:
        out_con = calc_construction(spec, dims, stator, operating, torque, mechanical, rotor_wound=rotor)
        steps.extend(out_con.steps)
        checks.extend(out_con.checks)
        construction = out_con.value

    return wrap(
        dims=dims,
        stator=stator,
        rotor=rotor,
        geom=geom,
        mag=mag,
        circuit=circuit,
        operating=operating,
        torque=torque,
        thermal=thermal,
        mechanical=mechanical,
        construction=construction,
    )


def _filter_dataclass_kwargs(cls: type, raw: dict[str, Any]) -> dict[str, Any]:
    allowed = {f.name for f in fields(cls)}
    unknown = set(raw) - allowed
    if unknown:
        raise ValueError(f"Unknown fields for {cls.__name__}: {sorted(unknown)}")
    return dict(raw)


def load_project(path: Path) -> tuple[MotorSpec, DesignChoices]:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("Project JSON root must be an object")
    if "spec" in raw:
        unknown_top = set(raw) - {"schema_version", "spec", "choices"}
        if unknown_top:
            raise ValueError(f"Unknown top-level project keys: {sorted(unknown_top)}")
        spec_raw = raw["spec"]
        choices_raw = dict(raw.get("choices", {}))
    else:
        spec_fields = {f.name for f in fields(MotorSpec)}
        spec_raw = {k: v for k, v in raw.items() if k in spec_fields}
        choices_raw = {k: v for k, v in raw.items() if k not in spec_fields}
    if "k_mk_pair" in choices_raw and isinstance(choices_raw["k_mk_pair"], list):
        choices_raw["k_mk_pair"] = tuple(choices_raw["k_mk_pair"])
    spec = MotorSpec(**_filter_dataclass_kwargs(MotorSpec, spec_raw))
    choices = DesignChoices(**_filter_dataclass_kwargs(DesignChoices, choices_raw))
    return spec, choices


def save_project(path: Path, spec: MotorSpec, choices: DesignChoices) -> None:
    payload = {
        "schema_version": SCHEMA_VERSION,
        "spec": spec.to_dict(),
        "choices": choices.to_dict(),
    }
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
