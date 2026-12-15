"""Outer-loop ADFR design solver with full discrete group coverage and downstream backtracking."""

from __future__ import annotations

import time
from collections import defaultdict
from dataclasses import dataclass, replace
from typing import Any

from .calculation.cage import calc_dimensions_cage
from .calculation.dimensions import calc_dimensions
from .calculation.stator import stator_winding_configs
from .calculation.thermal import _select_heat_transfer
from .domain import (
    CheckSeverity,
    DesignChoices,
    MotorCalculationResult,
    MotorSpec,
    OverallStatus,
)
from .reference import catalog, steel

_HEIGHT_UNSUPPORTED_CODES = frozenset(
    {
        "STEEL_GRADE",
        "DESIGN_TABLE_COVERAGE",
        "RADIAL_VENTILATION_NEEDED",
        "ROTOR_RECT_HEIGHT",
        "THERMAL_CURVE_DOMAIN",
    }
)


def summarize_search_failure(run: DesignSearchResult, max_items: int = 3) -> str:
    """Format top blocking check IDs and messages from a failed DesignSearchResult trace."""
    seen: list[str] = []
    seen_set: set[str] = set()
    for item in run.trace:
        msgs = item.get("messages") or {}
        codes = item.get("failed") or item.get("checks") or []
        h_val = item.get("h")
        for code in codes:
            msg = str(msgs.get(code, "")).strip()
            prefix = f"h={h_val}: " if h_val is not None else ""
            label = f"{prefix}{code}" + (f" ({msg})" if msg else "")
            if label not in seen_set:
                seen_set.add(label)
                seen.append(label)
                if len(seen) >= max_items:
                    return "; ".join(seen)
    return "; ".join(seen)


@dataclass(frozen=True)
class DesignLimits:
    max_candidates: int = 300
    max_seconds: float = 15.0
    max_feasible_to_rank: int = 12


@dataclass(frozen=True)
class DesignSearchResult:
    best: MotorCalculationResult | None
    candidates_evaluated: int
    feasible_count: int
    status: str  # "FEASIBLE" | "UNSUPPORTED" | "ERROR" | "EXHAUSTED" | "BUDGET_EXCEEDED"
    trace: tuple[dict[str, Any], ...]


def _rank_key(res: MotorCalculationResult) -> tuple[int, float, float]:
    warnings = sum(1 for c in res.checks if c.severity == CheckSeverity.WARNING)
    eta = res.operating.nominal.eta_pct if res.operating else 0.0
    if res.thermal:
        temps = [t for t in (res.thermal.stator_temp_c, res.thermal.rotor_temp_c) if t is not None]
        t_max = max(temps) if temps else res.thermal.dt_stator_over_air_c
    else:
        t_max = 999.0
    return (warnings, -eta, t_max)


def _interleave_by_branch(configs: list[tuple[int, int, int]]) -> list[tuple[int, int, int]]:
    """Round-robin interleave across parallel_branches groups so no branch group is starved."""
    by_a: dict[int, list[tuple[int, int, int]]] = defaultdict(list)
    for cfg in configs:
        by_a[cfg[1]].append(cfg)
    groups = list(by_a.values())
    out: list[tuple[int, int, int]] = []
    idx = 0
    while True:
        added = False
        for g in groups:
            if idx < len(g):
                out.append(g[idx])
                added = True
        if not added:
            break
        idx += 1
    return out


def _run_cage_design_search(
    spec: MotorSpec,
    verify_fn,
    base_ch: DesignChoices,
    lim: DesignLimits,
    t0: float,
) -> DesignSearchResult:
    probe_dim = calc_dimensions_cage(spec, base_ch)
    if not probe_dim.ok:
        severities = {c.severity for c in probe_dim.checks}
        status = "ERROR" if CheckSeverity.ERROR in severities else ("UNSUPPORTED" if CheckSeverity.UNSUPPORTED in severities else "EXHAUSTED")
        bad_checks = [c for c in probe_dim.checks if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)]
        return DesignSearchResult(
            best=None,
            candidates_evaluated=1,
            feasible_count=0,
            status=status,
            trace=(
                {
                    "stage": "dimensions_cage",
                    "status": status,
                    "checks": [c.id for c in bad_checks],
                    "messages": {c.id: c.message for c in bad_checks if c.message},
                },
            ),
        )

    assert probe_dim.value is not None
    if base_ch.shaft_height_mm is not None:
        heights = [int(base_ch.shaft_height_mm)]
    else:
        cat_rows = catalog.adkz_catalog_candidates(spec.p2_kw, probe_dim.value.sync_rpm)
        cat_h = [int(r["height_mm"]) for r in cat_rows if int(r["height_mm"]) in catalog.ADKZ_HEIGHTS]
        start_h = min(cat_h) if cat_h else probe_dim.value.height_mm
        heights = [h for h in catalog.ADKZ_HEIGHTS if h >= start_h][:2]

    evaluated = 0
    feasible: list[MotorCalculationResult] = []
    trace: list[dict[str, Any]] = []
    budget_hit = False
    observed_statuses: set[OverallStatus] = set()

    for h in heights:
        # Preserve the full main search grid for standard ADKZ frames (h > 71);
        # for small frames (h <= 71), default z2=18 gives z2/p=9 < Table 9-22 floor (10),
        # so expand z2 and slot-depth candidates while keeping the inner flux grid compact.
        if h <= 71:
            kob_grid = [base_ch.k_ob1_preliminary] if base_ch.k_ob1_preliminary is not None else [0.94, 0.92, 0.91]
            bc1_grid = [base_ch.b_c1_t] if base_ch.b_c1_t is not None else [1.65, 1.58]
            bz1_grid = [base_ch.b_z1_max_t] if base_ch.b_z1_max_t is not None else [1.80, 1.85]
            bz2_grid = [base_ch.b_z2_max_t] if base_ch.b_z2_max_t is not None else [1.75, 1.70]
        else:
            kob_grid = [base_ch.k_ob1_preliminary] if base_ch.k_ob1_preliminary is not None else [0.94, 0.93, 0.92, 0.91]
            bc1_grid = [base_ch.b_c1_t] if base_ch.b_c1_t is not None else [1.65, 1.58, 1.72]
            bz1_grid = [base_ch.b_z1_max_t] if base_ch.b_z1_max_t is not None else [1.80, 1.85]
            bz2_grid = [base_ch.b_z2_max_t] if base_ch.b_z2_max_t is not None else [1.75, 1.70, 1.80]

        if base_ch.z2 is not None:
            z2_grid: list[int | None] = [base_ch.z2]
        elif h <= 71:
            z2_grid = [30, 34, 26, 20]
        else:
            z2_grid = [None]
        depth_grid: list[float | None] = (
            [base_ch.rotor_slot_depth_mm]
            if base_ch.rotor_slot_depth_mm is not None
            else ([None, 9.0] if h <= 71 else [None])
        )
        for z2_cand in z2_grid:
            for depth_cand in depth_grid:
                for kob in kob_grid:
                    for bc1 in bc1_grid:
                        for bz1 in bz1_grid:
                            for bz2 in bz2_grid:
                                if evaluated >= lim.max_candidates or (time.monotonic() - t0) >= lim.max_seconds:
                                    budget_hit = True
                                    break
                                ch = replace(
                                    base_ch,
                                    shaft_height_mm=h,
                                    z2=z2_cand,
                                    rotor_slot_depth_mm=depth_cand,
                                    k_ob1_preliminary=kob,
                                    b_c1_t=bc1,
                                    b_z1_max_t=bz1,
                                    b_z2_max_t=bz2,
                                )
                                res: MotorCalculationResult = verify_fn(spec, ch)
                                evaluated += 1
                                observed_statuses.add(res.status)
                                bad_checks = [
                                    c
                                    for c in res.checks
                                    if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)
                                ]
                                failed_ids = [c.id for c in bad_checks]
                                trace.append(
                                    {
                                        "h": h,
                                        "z2": z2_cand,
                                        "kob": kob,
                                        "bc1": bc1,
                                        "status": res.status.value,
                                        "failed": failed_ids,
                                        "messages": {c.id: c.message for c in bad_checks if c.message},
                                    }
                                )
                                if res.status in (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS):
                                    feasible.append(res)
                                    if len(feasible) >= lim.max_feasible_to_rank:
                                        break
                            if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
                                break
                        if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
                            break
                    if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
                        break
                if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
                    break
            if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
                break
        if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
            break

    if feasible:
        return DesignSearchResult(
            best=min(feasible, key=_rank_key),
            candidates_evaluated=evaluated,
            feasible_count=len(feasible),
            status="FEASIBLE",
            trace=tuple(trace[:50]),
        )
    if budget_hit:
        final_status = "BUDGET_EXCEEDED"
    elif observed_statuses == {OverallStatus.ERROR}:
        final_status = "ERROR"
    elif observed_statuses == {OverallStatus.UNSUPPORTED}:
        final_status = "UNSUPPORTED"
    else:
        final_status = "EXHAUSTED"
    return DesignSearchResult(
        best=None,
        candidates_evaluated=evaluated,
        feasible_count=0,
        status=final_status,
        trace=tuple(trace[:50]),
    )


def run_design_search(
    spec: MotorSpec,
    verify_fn,
    *,
    overrides: DesignChoices | None = None,
    limits: DesignLimits | None = None,
) -> DesignSearchResult:
    base_ch = overrides or DesignChoices()
    lim = limits or DesignLimits()
    t0 = time.monotonic()

    if spec.rotor_type == "cage":
        return _run_cage_design_search(spec, verify_fn, base_ch, lim, t0)

    probe_dim = calc_dimensions(spec, base_ch)
    if not probe_dim.ok:
        severities = {c.severity for c in probe_dim.checks}
        if CheckSeverity.ERROR in severities:
            status = "ERROR"
        elif CheckSeverity.UNSUPPORTED in severities:
            status = "UNSUPPORTED"
        else:
            status = "EXHAUSTED"
        bad_checks = [c for c in probe_dim.checks if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)]
        return DesignSearchResult(
            best=None,
            candidates_evaluated=1,
            feasible_count=0,
            status=status,
            trace=(
                {
                    "stage": "dimensions",
                    "status": status,
                    "checks": [c.id for c in bad_checks],
                    "messages": {c.id: c.message for c in bad_checks if c.message},
                },
            ),
        )

    assert probe_dim.value is not None
    std_heights = catalog.all_standard_heights()
    if base_ch.shaft_height_mm is not None:
        heights = [int(base_ch.shaft_height_mm)]
    else:
        cat_rows = catalog.adfr_catalog_candidates(spec.p2_kw, probe_dim.value.sync_rpm)
        cat_h = [int(r["height_mm"]) for r in cat_rows] or [probe_dim.value.height_mm]
        max_h = max(cat_h)
        higher = [h for h in std_heights if h > max_h and h < 400][:1]
        heights = cat_h + higher

    # Enumerate ALL catalog rotor bars (sorted by copper area descending) for Pass 2 backtracking
    all_bars = sorted(catalog.rotor_bars(), key=lambda b: -float(b["area_mm2"]))
    explicit_bar_ids: list[str] = [str(b["id"]) for b in all_bars]

    evaluated = 0
    feasible: list[MotorCalculationResult] = []
    trace: list[dict[str, Any]] = []
    budget_hit = False
    observed_statuses: set[OverallStatus] = set()

    def _eval_candidate(
        h_val: int,
        cfg_base_ch: DesignChoices,
        pitch: int,
        a1: int,
        n_p1: int,
        bc1: float,
        bar_id: str | None,
    ) -> tuple[MotorCalculationResult, list[str]]:
        nonlocal evaluated
        ch = replace(
            cfg_base_ch,
            coil_pitch_slots=pitch,
            parallel_branches=a1,
            conductors_per_slot=n_p1,
            b_c1_t=bc1,
            rotor_bar_id=bar_id,
        )
        res: MotorCalculationResult = verify_fn(spec, ch)
        evaluated += 1
        observed_statuses.add(res.status)
        bad_checks = [
            c
            for c in res.checks
            if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)
        ]
        failed_ids = [c.id for c in bad_checks]
        trace.append(
            {
                "h": h_val,
                "cfg": [pitch, a1, n_p1],
                "bar": bar_id or "auto",
                "status": res.status.value,
                "failed": failed_ids,
                "messages": {c.id: c.message for c in bad_checks if c.message},
            }
        )
        return res, failed_ids

    for h_idx, h in enumerate(heights):
        kob_values = [base_ch.k_ob1_preliminary] if base_ch.k_ob1_preliminary is not None else [0.92, 0.93, 0.91, 0.94]
        dims = None
        chosen_kob = kob_values[0]
        height_unsupported = False
        last_dim_checks = ()
        for kob in kob_values:
            d_try = calc_dimensions(spec, replace(base_ch, shaft_height_mm=h, k_ob1_preliminary=kob))
            last_dim_checks = d_try.checks
            if d_try.ok and d_try.value is not None:
                dims = d_try.value
                chosen_kob = kob
                if not any(c.id == "LAMBDA_LIMIT" and c.severity == CheckSeverity.FAIL for c in d_try.checks):
                    break
        if dims is None:
            bad_d = [c for c in last_dim_checks if c.severity in (CheckSeverity.FAIL, CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)]
            if bad_d:
                evaluated += 1
                sevs = {c.severity for c in bad_d}
                st_d = OverallStatus.ERROR if CheckSeverity.ERROR in sevs else (OverallStatus.UNSUPPORTED if CheckSeverity.UNSUPPORTED in sevs else OverallStatus.FAIL)
                observed_statuses.add(st_d)
                trace.append(
                    {
                        "h": h,
                        "status": st_d.value,
                        "failed": [c.id for c in bad_d],
                        "messages": {c.id: c.message for c in bad_d if c.message},
                    }
                )
            continue

        if dims.steel_grade not in steel.SUPPORTED_STEELS:
            evaluated += 1
            observed_statuses.add(OverallStatus.UNSUPPORTED)
            trace.append(
                {
                    "h": h,
                    "status": OverallStatus.UNSUPPORTED.value,
                    "failed": ["STEEL_GRADE"],
                    "messages": {"STEEL_GRADE": f"Сталь {dims.steel_grade} не поддерживается"},
                }
            )
            continue

        if dims.height_mm < 225:
            evaluated += 1
            observed_statuses.add(OverallStatus.UNSUPPORTED)
            trace.append(
                {
                    "h": h,
                    "status": OverallStatus.UNSUPPORTED.value,
                    "failed": ["ROTOR_RECT_HEIGHT"],
                    "messages": {"ROTOR_RECT_HEIGHT": f"h={dims.height_mm} < 225 мм (прямоугольный стержневой паз фазного ротора — только h≥225 мм)"},
                }
            )
            continue

        cfg_base = replace(base_ch, shaft_height_mm=h, k_ob1_preliminary=chosen_kob)
        # Pre-check height-invariant thermal curve domain (v2 depends only on Dn2 and sync_rpm)
        v2_h = 3.141592653589793 * dims.dn2_mm * dims.sync_rpm / 60000.0
        try:
            _select_heat_transfer(dims, v2_h, cfg_base)
        except ValueError as exc:
            evaluated += 1
            observed_statuses.add(OverallStatus.UNSUPPORTED)
            trace.append(
                {
                    "h": h,
                    "status": OverallStatus.UNSUPPORTED.value,
                    "failed": ["THERMAL_CURVE_DOMAIN"],
                    "messages": {"THERMAL_CURVE_DOMAIN": f"v2={v2_h:.3f} м/с вне области кривой: {exc}"},
                }
            )
            continue

        configs = _interleave_by_branch(stator_winding_configs(dims, cfg_base))
        bc1_grid = [base_ch.b_c1_t] if base_ch.b_c1_t is not None else [1.55, 1.48]

        remaining_heights = len(heights) - h_idx
        h_start_eval = evaluated
        pass1_budget = (
            max(40, (lim.max_candidates - evaluated) // remaining_heights)
            if (remaining_heights > 1 and not feasible)
            else (lim.max_candidates - evaluated)
        )
        bar_backtrack_candidates: list[tuple[int, int, int, float]] = []

        # Pass 1: broad stator + auto-bar sweep (or fixed base_ch.rotor_bar_id)
        for pitch, a1, n_p1 in configs:
            for bc1 in bc1_grid:
                if evaluated >= lim.max_candidates or (time.monotonic() - t0) >= lim.max_seconds:
                    budget_hit = True
                    break
                if (evaluated - h_start_eval) >= pass1_budget and remaining_heights > 1 and not feasible:
                    break
                res, failed_ids = _eval_candidate(h, cfg_base, pitch, a1, n_p1, bc1, base_ch.rotor_bar_id)
                if res.status in (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS):
                    feasible.append(res)
                    if len(feasible) >= lim.max_feasible_to_rank:
                        break
                elif any(code in _HEIGHT_UNSUPPORTED_CODES for code in failed_ids):
                    height_unsupported = True
                    break
                elif base_ch.rotor_bar_id is None and res.rotor is not None:
                    # Stator + rotor bar fit succeeded, downstream check failed -> eligible for explicit bar backtracking
                    bar_backtrack_candidates.append((pitch, a1, n_p1, bc1))
            if (
                budget_hit
                or height_unsupported
                or len(feasible) >= lim.max_feasible_to_rank
                or ((evaluated - h_start_eval) >= pass1_budget and remaining_heights > 1 and not feasible)
            ):
                break

        # Pass 2: explicit rotor-bar backtracking ONLY on near-feasible configs
        if (
            not budget_hit
            and not height_unsupported
            and base_ch.rotor_bar_id is None
            and len(feasible) < lim.max_feasible_to_rank
            and bar_backtrack_candidates
        ):
            p2_start = evaluated
            pass2_budget = (
                max(30, (lim.max_candidates - evaluated) // remaining_heights)
                if (remaining_heights > 1 and not feasible)
                else (lim.max_candidates - evaluated)
            )
            for pitch, a1, n_p1, bc1 in bar_backtrack_candidates:
                for bar_id in explicit_bar_ids:
                    if evaluated >= lim.max_candidates or (time.monotonic() - t0) >= lim.max_seconds:
                        budget_hit = True
                        break
                    if (evaluated - p2_start) >= pass2_budget and remaining_heights > 1 and not feasible:
                        break
                    res, failed_ids = _eval_candidate(h, cfg_base, pitch, a1, n_p1, bc1, bar_id)
                    if res.status in (OverallStatus.PASS, OverallStatus.PASS_WITH_WARNINGS):
                        feasible.append(res)
                        if len(feasible) >= lim.max_feasible_to_rank:
                            break
                    elif any(code in _HEIGHT_UNSUPPORTED_CODES for code in failed_ids):
                        height_unsupported = True
                        break
                if (
                    budget_hit
                    or height_unsupported
                    or len(feasible) >= lim.max_feasible_to_rank
                    or ((evaluated - p2_start) >= pass2_budget and remaining_heights > 1 and not feasible)
                ):
                    break

        if budget_hit or len(feasible) >= lim.max_feasible_to_rank:
            break

    if feasible:
        best = min(feasible, key=_rank_key)
        return DesignSearchResult(
            best=best,
            candidates_evaluated=evaluated,
            feasible_count=len(feasible),
            status="FEASIBLE",
            trace=tuple(trace[:50]),
        )
    if budget_hit:
        final_status = "BUDGET_EXCEEDED"
    elif observed_statuses == {OverallStatus.ERROR}:
        final_status = "ERROR"
    elif observed_statuses == {OverallStatus.UNSUPPORTED}:
        final_status = "UNSUPPORTED"
    else:
        final_status = "EXHAUSTED"
    return DesignSearchResult(
        best=None,
        candidates_evaluated=evaluated,
        feasible_count=0,
        status=final_status,
        trace=tuple(trace[:50]),
    )
