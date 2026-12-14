"""Steel 2312 magnetization tables (Goldberg App. 6, 9, 12, and physical App. 15)."""

from __future__ import annotations

import json
import math
from functools import lru_cache
from pathlib import Path

STEEL_2312_PATH = Path(__file__).parent / "data" / "magnetization_2312.json"
MU_0_ACM = 4.0 * math.pi * 1e-5  # T / (A/cm) = 4*pi*1e-7 * 100


@lru_cache(maxsize=1)
def _load_2312() -> dict[str, list[tuple[float, float]]]:
    raw = json.loads(STEEL_2312_PATH.read_text(encoding="utf-8"))
    out: dict[str, list[tuple[float, float]]] = {}
    for section in ("tooth", "yoke", "base"):
        pts: list[tuple[float, float]] = []
        for row_key, values in raw[section].items():
            base = float(row_key)
            for idx, val in enumerate(values):
                if val is not None:
                    pts.append((round(base + 0.01 * idx, 2), float(val)))
        pts.sort(key=lambda pair: pair[0])
        out[section] = pts
    return out


def _interp_table(pts: list[tuple[float, float]], b_t: float, name: str) -> float:
    lo, hi = pts[0][0], pts[-1][0]
    if b_t < lo - 1e-9 or b_t > hi + 1e-9:
        raise ValueError(f"Steel 2312 {name}: B={b_t:.4f} T outside [{lo:.2f}, {hi:.2f}] T")
    b_clamped = min(max(b_t, lo), hi)
    for i in range(len(pts) - 1):
        b0, h0 = pts[i]
        b1, h1 = pts[i + 1]
        if b0 <= b_clamped <= b1:
            if b1 == b0:
                return h0
            return h0 + (h1 - h0) * (b_clamped - b0) / (b1 - b0)
    return pts[-1][1]


def steel_2312_yoke_h(b_t: float) -> float:
    """Appendix 12 (stator yoke AC magnetization, A/cm)."""
    return _interp_table(_load_2312()["yoke"], b_t, "yoke (App. 12)")


def steel_2312_base_h(b_t: float) -> float:
    """Appendix 6 (rotor yoke base magnetization, A/cm)."""
    return _interp_table(_load_2312()["base"], b_t, "base (App. 6)")


def app15_actual_tooth_b(b_apparent_t: float, k_z: float) -> float:
    """Solve Goldberg Appendix 15 equation: B_app = B_actual + mu_0 * H_tooth(B_actual) * k_z."""
    if b_apparent_t <= 1.80 or k_z <= 0.0:
        return b_apparent_t
    pts = _load_2312()["tooth"]
    lo = pts[0][0]
    hi = pts[-1][0]
    # Monotone bisection over the tabulated tooth curve (plus linear saturation extension only above 1.89 T)
    def h_ext(b: float) -> float:
        if b <= hi:
            return _interp_table(pts, b, "tooth (App. 9)")
        # Steel 2312 differential slope above 1.89 T (from App. 6/9 transition toward saturation)
        b_prev, h_prev = pts[-2]
        b_last, h_last = pts[-1]
        slope = (h_last - h_prev) / (b_last - b_prev)
        return h_last + slope * (b - b_last)

    search_hi = max(hi, b_apparent_t)
    for _ in range(64):
        mid = 0.5 * (lo + search_hi)
        if mid + MU_0_ACM * h_ext(mid) * k_z < b_apparent_t:
            lo = mid
        else:
            search_hi = mid
    return 0.5 * (lo + search_hi)


def steel_2312_tooth_h(b_apparent_t: float, k_z: float = 0.0) -> float:
    """Appendix 9 (+ Appendix 15 slot-flux correction for B > 1.80 T), A/cm."""
    pts = _load_2312()["tooth"]
    if b_apparent_t < pts[0][0]:
        # Low-flux tooth region (< 1.0 T): fall back to base table (App. 6) which covers 0.40..1.89 T
        return _interp_table(_load_2312()["base"], b_apparent_t, "base (App. 6)")
    b_actual = app15_actual_tooth_b(b_apparent_t, k_z) if b_apparent_t > 1.80 else b_apparent_t
    if b_actual <= pts[-1][0]:
        return _interp_table(pts, b_actual, "tooth (App. 9)")
    # Above 1.89 T actual (extreme saturation): smooth continuation from App. 9 slope
    b_prev, h_prev = pts[-2]
    b_last, h_last = pts[-1]
    return h_last + (h_last - h_prev) / (b_last - b_prev) * (b_actual - b_last)
