"""Pre-indexed, zero-extrapolation Goldberg curve evaluator."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

CURVES_PATH = Path(__file__).parent / "data" / "curves.json"


@dataclass(frozen=True)
class CurveEvaluation:
    curve_id: str
    x: float
    baseline: float
    correction: float
    value: float
    unit: str
    source: str


@lru_cache(maxsize=1)
def _curves_index() -> dict[str, dict[str, Any]]:
    return json.loads(CURVES_PATH.read_text(encoding="utf-8"))


def _eval_smooth_model(m: dict[str, Any], x: float) -> float:
    x_tr = m["x_transform"]
    z = math.log(x) if x_tr == "ln(x)" else math.log10(x) if x_tr == "log10(x)" else x
    t = (z - m["t0"]) / m["tspan"]
    p = m["parameters"]
    a = p[0]
    sg = m["direction"]
    kind = m["kind"]
    if kind == "linear":
        v = a + sg * p[1] * t
    elif kind == "quadratic":
        v = a + sg * (p[1] * t + (p[2] - p[1]) * t * t / 2.0)
    elif kind == "cubic":
        v = a + sg * (
            p[1] * (t - t * t + t**3 / 3.0)
            + p[2] * (t * t - 2.0 * t**3 / 3.0)
            + p[3] * t**3 / 3.0
        )
    elif kind == "exponential":
        v = a + sg * p[1] * math.expm1(p[2] * t) / p[2] if abs(p[2]) > 1e-7 else a + sg * p[1] * t
    elif kind == "logarithmic":
        v = a + sg * p[1] * math.log1p(p[2] * t) / p[2] if abs(p[2]) > 1e-7 else a + sg * p[1] * t
    elif kind == "rational":
        v = a + sg * p[1] * t / (1.0 + p[2] * t)
    elif kind == "logistic":
        v = a + sg * p[1] / (1.0 + math.exp(-p[2] * (t - p[3])))
    elif kind == "quartic_flat":
        v = (
            a
            + p[1] * (t - 1.5 * t * t + t**3 - 0.25 * t**4)
            + p[2] * (1.5 * t * t - 2.0 * t**3 + 0.75 * t**4)
            + p[3] * (t**3 - 0.75 * t**4)
        )
    elif kind == "linear_exp":
        v = a + p[1] * t + p[2] * (-math.expm1(-p[3] * t))
    else:
        raise ValueError(f"Unknown smooth curve model kind: {kind!r}")
    return float(m["offset"] + m["scale"] * v)


def evaluate_curve(
    curve_id: str,
    x: float,
    *,
    adfr_ip23: bool = False,
    allow_branch_review: bool = False,
) -> CurveEvaluation:
    idx = _curves_index()
    if curve_id not in idx:
        raise ValueError(f"Unknown curve id: {curve_id!r}")
    c = idx[curve_id]
    if c.get("approval") == "BRANCH_MAPPING_REQUIRES_CONFIRMATION" and not allow_branch_review:
        raise ValueError(f"{curve_id}: branch mapping requires confirmation")
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        raise ValueError(f"x must be finite real number, got {x!r}")
    lo, hi = float(c["domain"][0]), float(c["domain"][1])
    if not (lo <= x <= hi):
        raise ValueError(f"{curve_id}: x={x} outside domain [{lo:.4g}, {hi:.4g}]; extrapolation disabled")
    left = c.get("left_segment")
    if left and x < float(left["domain"][1]):
        u = (x - float(left["domain"][0])) / (float(left["domain"][1]) - float(left["domain"][0]))
        y = 0.0
        for coeff in reversed(left["coefficients"]):
            y = y * u + float(coeff)
    else:
        y = _eval_smooth_model(c["smooth_model"], float(x))
    if not math.isfinite(y) or y <= 0.0:
        raise ValueError(f"{curve_id}: non-physical evaluated value {y}")
    correction = 0.0
    if adfr_ip23:
        if curve_id.startswith("9-2b"):
            correction = -0.005
        elif curve_id.startswith("9-3b"):
            correction = -0.01
        else:
            raise ValueError(f"adfr_ip23 correction undefined for {curve_id!r}")
    return CurveEvaluation(
        curve_id=curve_id,
        x=float(x),
        baseline=y,
        correction=correction,
        value=y + correction,
        unit=str(c.get("unit", "1")),
        source=f"printed p.{c.get('printed_page')} / PDF p.{c.get('pdf_page')}",
    )


def _select_ordered_branch(candidate_ids: list[str], x: float, *, adfr_ip23: bool = False) -> CurveEvaluation:
    """Resolve overlapping main/high intervals deterministically in declared priority order."""
    idx = _curves_index()
    for cid in candidate_ids:
        c = idx.get(cid)
        if c is None:
            continue
        lo, hi = float(c["domain"][0]), float(c["domain"][1])
        if lo <= x <= hi:
            return evaluate_curve(cid, x, adfr_ip23=adfr_ip23)
    raise ValueError(f"No digitized curve in {candidate_ids} covers x={x}")


def evaluate_kn(p2_kw: float, poles: int) -> CurveEvaluation:
    return evaluate_curve(f"9-1_p{poles}", p2_kw)


def evaluate_eta(p2_kw: float, poles: int, *, adfr_ip23: bool = True) -> CurveEvaluation:
    ids = (
        ["9-2b_p2-4-6-8_main", "9-2b_p2-4-6-8_high"]
        if poles in (2, 4, 6, 8)
        else ["9-2b_p10-12_main", "9-2b_p10-12_high"]
    )
    return _select_ordered_branch(ids, p2_kw, adfr_ip23=adfr_ip23)


def evaluate_cos_phi(p2_kw: float, poles: int, *, adfr_ip23: bool = True) -> CurveEvaluation:
    ids = [f"9-3b_p{poles}", f"9-3b_p{poles}_high"] if poles in (4, 6, 8) else [f"9-3b_p{poles}", "9-3b_p10-12_high"]
    return _select_ordered_branch(ids, p2_kw, adfr_ip23=adfr_ip23)


def evaluate_load_curves(branch: int, dn1_mm: float) -> tuple[CurveEvaluation, CurveEvaluation]:
    return evaluate_curve(f"9-4A_b{branch}", dn1_mm), evaluate_curve(f"9-4B_b{branch}", dn1_mm)


def evaluate_aj_curve(branch: int, dn1_mm: float) -> CurveEvaluation:
    return evaluate_curve(f"9-8_b{branch}", dn1_mm)


def evaluate_kd2(q2: float) -> CurveEvaluation:
    return evaluate_curve("9-19", q2)
