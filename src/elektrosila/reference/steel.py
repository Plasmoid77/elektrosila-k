"""Electrical steel magnetization tables (Goldberg App. 5, 6, 8, 9, 11, 12, 14, 15; zero extrapolation)."""

from __future__ import annotations

import json
import math
from functools import lru_cache
from pathlib import Path

from . import curves

DATA_DIR = Path(__file__).parent / "data"
MU_0_ACM = 4.0 * math.pi * 1e-5  # T / (A/cm) = 4*pi*1e-7 * 100

SUPPORTED_STEELS: tuple[str, ...] = ("2013", "2312")

_STEEL_FILES: dict[str, str] = {
    "2013": "magnetization_2013.json",
    "2312": "magnetization_2312.json",
}

_SATURATION_CURVE: dict[str, str] = {
    "2013": "app14_k0",
    "2312": "app15_k0",
}

# Specific iron loss factor in Goldberg (9-250)/(9-251)/(9-254)/(9-255), W/kg at 1 T, 50 Hz
_IRON_LOSS_COEFF: dict[str, float] = {
    "2013": 4.4,
    "2312": 3.0,
}


def steel_iron_loss_coeff(grade: str) -> float:
    """Return Goldberg specific iron loss factor for stator teeth/yoke (W/kg at 1 T, 50 Hz)."""
    if grade not in _IRON_LOSS_COEFF:
        raise ValueError(f"Unsupported steel grade {grade!r} for iron loss coefficient")
    return _IRON_LOSS_COEFF[grade]


@lru_cache(maxsize=4)
def _load_steel_grid(grade: str) -> dict[str, dict[int, float | None]]:
    """Load steel table as integer centi-Tesla (round(B*100)) -> H (A/cm) or None for conflict cells."""
    if grade not in _STEEL_FILES:
        raise ValueError(f"Unsupported electrical steel grade {grade!r}; supported: {SUPPORTED_STEELS}")
    raw = json.loads((DATA_DIR / _STEEL_FILES[grade]).read_text(encoding="utf-8"))
    out: dict[str, dict[int, float | None]] = {}
    for section in ("tooth", "yoke", "base"):
        grid: dict[int, float | None] = {}
        for row_key, values in raw[section].items():
            base_tick = int(round(float(row_key) * 100.0))
            for idx, val in enumerate(values):
                grid[base_tick + idx] = None if val is None else float(val)
        out[section] = grid
    return out


def _interp_grid(grade: str, section: str, b_t: float, label: str) -> float:
    grid = _load_steel_grid(grade)[section]
    valid_ticks = [t for t, v in grid.items() if v is not None]
    lo_tick, hi_tick = min(valid_ticks), max(valid_ticks)
    if not math.isfinite(b_t):
        raise ValueError(f"Steel {grade} {label}: B must be finite, got {b_t!r}")
    tick = b_t * 100.0
    if tick < lo_tick - 1e-7 or tick > hi_tick + 1e-7:
        raise ValueError(
            f"Steel {grade} {label}: B={b_t:.4f} T outside [{lo_tick / 100:.2f}, {hi_tick / 100:.2f}] T"
        )
    tick_clamped = min(max(tick, float(lo_tick)), float(hi_tick))
    nearest = int(round(tick_clamped))
    if abs(tick_clamped - nearest) < 1e-7:
        val = grid.get(nearest)
        if val is None:
            raise ValueError(
                f"Steel {grade} {label}: cell B={nearest / 100:.2f} T has an unresolved source conflict"
            )
        return val
    t0 = int(math.floor(tick_clamped))
    t1 = t0 + 1
    v0 = grid.get(t0)
    v1 = grid.get(t1)
    if v0 is None or v1 is None:
        raise ValueError(
            f"Steel {grade} {label}: cannot interpolate across unresolved conflict cell near B={b_t:.3f} T"
        )
    return v0 + (v1 - v0) * (tick_clamped - t0)


def steel_yoke_h(grade: str, b_t: float) -> float:
    """Stator yoke AC magnetization H(B) in A/cm (App. 11 for 2013, App. 12 for 2312)."""
    return _interp_grid(grade, "yoke", b_t, "yoke")


def steel_base_h(grade: str, b_t: float) -> float:
    """Rotor yoke base magnetization H(B) in A/cm (App. 5 for 2013, App. 6 for 2312)."""
    return _interp_grid(grade, "base", b_t, "base")


def _tooth_h_zero_kz(grade: str, b_t: float) -> float:
    """Tooth H(B) at k_z = 0 using tabulated tooth section + digitized App. 14/15 k_z=0 curve."""
    grid = _load_steel_grid(grade)["tooth"]
    valid_ticks = [t for t, v in grid.items() if v is not None]
    lo = min(valid_ticks) / 100.0
    hi = max(valid_ticks) / 100.0
    if not math.isfinite(b_t) or b_t < lo - 1e-9:
        raise ValueError(f"Steel {grade} tooth: B={b_t:.4f} T below tabulated floor {lo:.2f} T")
    if b_t <= hi + 1e-9:
        return _interp_grid(grade, "tooth", b_t, "tooth")
    h_hi = _interp_grid(grade, "tooth", hi, "tooth")
    sat_val = curves.evaluate_curve(_SATURATION_CURVE[grade], b_t).value
    # Guarantee monotone transition across table/graph junction (e.g. steel 2013 at 1.80 T)
    return max(h_hi, sat_val)


def _actual_tooth_b(grade: str, b_apparent_t: float, k_z: float) -> float:
    """Solve Goldberg Appendix 14/15 equation: B_app = B_actual + mu_0 * H_tooth(B_actual) * k_z."""
    if b_apparent_t <= 1.80 or k_z <= 0.0:
        return b_apparent_t
    grid = _load_steel_grid(grade)["tooth"]
    lo = min(t for t, v in grid.items() if v is not None) / 100.0
    sat_curve = _SATURATION_CURVE[grade]
    hi = float(curves._curves_index()[sat_curve]["domain"][1])
    max_b_app = hi + MU_0_ACM * _tooth_h_zero_kz(grade, hi) * k_z
    if b_apparent_t > max_b_app + 1e-9:
        raise ValueError(
            f"Steel {grade} ({sat_curve}): B_app={b_apparent_t:.4f} T exceeds digitized upper bound "
            f"{max_b_app:.3f} T (k_z={k_z:.2f})"
        )
    search_hi = min(hi, b_apparent_t)
    # Guard against conflict cells in steel 2013 tooth table below 1.80 T by starting bisection at 1.40 T if safe
    b_lo = max(lo, 1.40) if grade == "2013" else lo
    if b_lo + MU_0_ACM * _tooth_h_zero_kz(grade, b_lo) * k_z > b_apparent_t:
        b_lo = lo
    for _ in range(64):
        mid = 0.5 * (b_lo + search_hi)
        if mid + MU_0_ACM * _tooth_h_zero_kz(grade, mid) * k_z < b_apparent_t:
            b_lo = mid
        else:
            search_hi = mid
    return 0.5 * (b_lo + search_hi)


def steel_tooth_h(grade: str, b_apparent_t: float, k_z: float = 0.0) -> float:
    """Tooth H(B_app, k_z) in A/cm with App. 14 (2013) / App. 15 (2312) slot-flux correction."""
    if grade not in _STEEL_FILES:
        raise ValueError(f"Unsupported electrical steel grade {grade!r}; supported: {SUPPORTED_STEELS}")
    b_actual = _actual_tooth_b(grade, b_apparent_t, k_z) if (b_apparent_t > 1.80 and k_z > 0.0) else b_apparent_t
    return _tooth_h_zero_kz(grade, b_actual)


# Backwards-compatible steel 2312 helpers
def steel_2312_yoke_h(b_t: float) -> float:
    return steel_yoke_h("2312", b_t)


def steel_2312_base_h(b_t: float) -> float:
    return steel_base_h("2312", b_t)


def app15_actual_tooth_b(b_apparent_t: float, k_z: float) -> float:
    return _actual_tooth_b("2312", b_apparent_t, k_z)


def steel_2312_tooth_h(b_apparent_t: float, k_z: float = 0.0) -> float:
    return steel_tooth_h("2312", b_apparent_t, k_z)
