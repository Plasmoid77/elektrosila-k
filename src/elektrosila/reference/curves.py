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


def evaluate_eta(
    p2_kw: float,
    poles: int,
    *,
    adfr_ip23: bool = True,
    high_voltage: bool = False,
    allow_branch_review: bool = False,
) -> CurveEvaluation:
    """Evaluate preliminary efficiency η from Fig. 9-2б (IP23/IC01) or Fig. 9-2а (IP44/IC0141).

    Physical branch switching rule for Fig. 9-2б:
    - low voltage (U <= 690 V, h <= 355 mm): ``*_main`` branch
    - high voltage (U >= 1000 V / 6000 V, h >= 400 mm): ``*_high`` branch
    This eliminates overlap ambiguity around 400–450 kW.
    """
    if not adfr_ip23:
        # IP44 / IC0141 (Fig. 9-2а) for ADKZ
        cid = f"9-2a_p{poles}" if poles in (2, 4, 6) else "9-2a_p8-10-12"
        return evaluate_curve(cid, p2_kw, adfr_ip23=False, allow_branch_review=allow_branch_review)
    suffix = "high" if high_voltage else "main"
    cid = f"9-2b_p2-4-6-8_{suffix}" if poles in (2, 4, 6, 8) else f"9-2b_p10-12_{suffix}"
    return evaluate_curve(cid, p2_kw, adfr_ip23=True, allow_branch_review=allow_branch_review)


def evaluate_cos_phi(
    p2_kw: float,
    poles: int,
    *,
    adfr_ip23: bool = True,
    high_voltage: bool = False,
    allow_branch_review: bool = False,
) -> CurveEvaluation:
    """Evaluate preliminary power factor cos φ from Fig. 9-3б (IP23/IC01) or Fig. 9-3а (IP44/IC0141).

    Physical branch switching rule for Fig. 9-3б:
    - low voltage (U <= 690 V, semi-closed / semi-open slots): base LV curve ``9-3b_p{2p}``
    - high voltage (U >= 1000 V / 6000 V, open slots, larger gap & insulation): ``9-3b_p{2p}_high``
    For example, at P2=400 kW, 2p=6: LV uses ``9-3b_p6`` (~0.893) and 6000 V uses ``9-3b_p6_high`` (~0.845).
    """
    if not adfr_ip23:
        # IP44 / IC0141 (Fig. 9-3а) for ADKZ
        if high_voltage:
            cid = f"9-3a_p{poles}_high" if poles in (4, 6, 8) else "9-3a_p10-12_high"
        else:
            cid = f"9-3a_p{poles}" if poles in (2, 4, 6, 8) else "9-3a_p10-12"
        return evaluate_curve(cid, p2_kw, adfr_ip23=False, allow_branch_review=allow_branch_review)
    if high_voltage:
        cid = f"9-3b_p{poles}_high" if poles in (4, 6, 8) else "9-3b_p10-12_high"
    else:
        if poles not in (2, 4, 6, 8, 10):
            raise ValueError(f"Fig. 9-3b: no low-voltage curve for 2p={poles}; use high_voltage=True for 6000 V")
        cid = f"9-3b_p{poles}"
    return evaluate_curve(cid, p2_kw, adfr_ip23=True, allow_branch_review=allow_branch_review)


def evaluate_load_curves(branch: int, dn1_mm: float) -> tuple[CurveEvaluation, CurveEvaluation]:
    return evaluate_curve(f"9-4A_b{branch}", dn1_mm), evaluate_curve(f"9-4B_b{branch}", dn1_mm)


def evaluate_aj_curve(branch: int, dn1_mm: float) -> CurveEvaluation:
    return evaluate_curve(f"9-8_b{branch}", dn1_mm)


def evaluate_kd2(q2: float) -> CurveEvaluation:
    return evaluate_curve("9-19", q2)


DATA_DIR = Path(__file__).parent / "data"


@lru_cache(maxsize=1)
def _fig_9_12_data() -> dict[str, Any]:
    return json.loads((DATA_DIR / "adkz_fig_9_12_approved.json").read_text(encoding="utf-8"))


@lru_cache(maxsize=1)
def _fig_9_17_data() -> dict[str, Any]:
    return json.loads((DATA_DIR / "adkz_fig_9_17_approved.json").read_text(encoding="utf-8"))


@lru_cache(maxsize=1)
def _fig_9_23_data() -> dict[str, list[tuple[float, float]]]:
    raw = json.loads((DATA_DIR / "fig_9_23_pchip.json").read_text(encoding="utf-8"))
    return {k: [(float(x), float(y)) for x, y in pts] for k, pts in raw["curves"].items()}


def evaluate_adkz_rotor_depth(dn1_mm: float, *, form: int = 1, poles: int = 4) -> float:
    """Goldberg Fig. 9-12 approved linear segment for squirrel-cage rotor slot depth hп2(Dн1), mm."""
    if not math.isfinite(dn1_mm):
        raise ValueError(f"Fig. 9-12: non-finite dn1_mm={dn1_mm!r}")
    for c in _fig_9_12_data()["curves"]:
        p_list = [int(p) for p in str(c["poles"]).replace("2p=", "").split(";")]
        if int(c["form"]) == form and int(poles) in p_list:
            lo, hi = float(c["domain_mm"][0]), float(c["domain_mm"][1])
            if not (lo <= dn1_mm <= hi):
                raise ValueError(
                    f"Fig. 9-12 (form={form}, 2p={poles}): Dn1={dn1_mm:g} mm outside [{lo:.2f}, {hi:.2f}] mm; extrapolation disabled"
                )
            return float(c["slope"]) * float(dn1_mm) + float(c["intercept"])
    raise ValueError(f"Fig. 9-12: no curve for form={form}, 2p={poles}")


def evaluate_kd2_cage(q2: float) -> float:
    """Goldberg Fig. 9-17 approved power-law differential leakage factor kд2(q2) for squirrel-cage rotors."""
    d = _fig_9_17_data()
    lo, hi = float(d["domain_q2"][0]), float(d["domain_q2"][1])
    v0, v1 = float(d["endpoint_values"][0]), float(d["endpoint_values"][1])
    if not math.isfinite(q2) or not (lo <= q2 <= hi):
        raise ValueError(f"Fig. 9-17: q2={q2:.4g} outside [{lo:g}, {hi:g}]; extrapolation disabled")
    return v0 * (q2 / lo) ** (math.log(v1 / v0) / math.log(hi / lo))


def _pchip_slopes(knots: list[tuple[float, float]]) -> list[float]:
    """Shape-preserving monotone PCHIP slopes (Fritsch-Carlson) in pure stdlib."""
    xs, ys = zip(*knots)
    hs = [b - a for a, b in zip(xs, xs[1:])]
    ds = [(b - a) / h for a, b, h in zip(ys, ys[1:], hs)]
    if min(hs) <= 0.0:
        raise ValueError("Fig. 9-23 PCHIP knots must be strictly increasing")
    if len(hs) == 1:
        return [ds[0], ds[0]]

    def _end(h0: float, h1: float, d0: float, d1: float) -> float:
        m = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1)
        if m * d0 <= 0.0:
            return 0.0
        if d0 * d1 < 0.0 and abs(m) > abs(3.0 * d0):
            return 3.0 * d0
        return m

    slopes = [_end(hs[0], hs[1], ds[0], ds[1])]
    for i in range(1, len(xs) - 1):
        a, b = ds[i - 1], ds[i]
        if a * b <= 0.0:
            slopes.append(0.0)
        else:
            w1 = 2.0 * hs[i] + hs[i - 1]
            w2 = hs[i] + 2.0 * hs[i - 1]
            slopes.append((w1 + w2) / (w1 / a + w2 / b))
    slopes.append(_end(hs[-1], hs[-2], ds[-1], ds[-2]))
    return slopes


def evaluate_fig_9_23(curve: str, xi: float) -> float:
    """Evaluate Goldberg Fig. 9-23 deep-bar skin-effect functions (phi, psi, ...) via PCHIP without extrapolation."""
    data = _fig_9_23_data()
    if curve not in data:
        raise ValueError(f"Fig. 9-23: unknown curve {curve!r}")
    knots = data[curve]
    lo, hi = knots[0][0], knots[-1][0]
    if not math.isfinite(xi) or not (lo <= xi <= hi):
        raise ValueError(f"Fig. 9-23 ({curve}): xi={xi:g} outside [{lo:g}, {hi:g}]; extrapolation disabled")
    if xi == hi:
        return knots[-1][1]
    slopes = _pchip_slopes(knots)
    for i, ((x0, y0), (x1, y1)) in enumerate(zip(knots, knots[1:])):
        if x0 <= xi <= x1:
            h = x1 - x0
            t = (xi - x0) / h
            return (
                (2.0 * t**3 - 3.0 * t**2 + 1.0) * y0
                + (t**3 - 2.0 * t**2 + t) * h * slopes[i]
                + (-2.0 * t**3 + 3.0 * t**2) * y1
                + (t**3 - t**2) * h * slopes[i + 1]
            )
    raise ValueError(f"Fig. 9-23 ({curve}): failed to locate interval for xi={xi}")
