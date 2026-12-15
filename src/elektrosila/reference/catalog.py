"""Reference catalog and design-table loaders (pure stdlib, cached)."""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path
from typing import Any

DATA_DIR = Path(__file__).parent / "data"


@lru_cache(maxsize=None)
def _load_json(filename: str) -> Any:
    return json.loads((DATA_DIR / filename).read_text(encoding="utf-8"))


def adfr_catalog_candidates(p2_kw: float, sync_rpm: float) -> list[dict[str, Any]]:
    cells = _load_json("applicability_catalog.json")["cells"]
    out = []
    for row in cells:
        if row.get("cell") != "VALUE":
            continue
        if abs(float(row["p2_kw"]) - p2_kw) < 1e-9 and abs(float(row["synchronous_rpm"]) - sync_rpm) < 1e-9:
            out.append(row)
    return sorted(out, key=lambda r: int(r["height_mm"]))


def all_standard_heights() -> tuple[int, ...]:
    tbl = _load_json("design_tables.json")["outer_diameters_mm"]
    return tuple(sorted(int(k) for k in tbl))


def outer_diameter_mm(height_mm: int) -> float:
    tbl = _load_json("design_tables.json")["outer_diameters_mm"]
    key = str(int(height_mm))
    if key not in tbl:
        raise ValueError(f"Unsupported shaft height h={height_mm} mm in Table 9-2")
    return float(tbl[key])


def air_gap_mm(height_mm: int, poles: int) -> float:
    tbl = _load_json("design_tables.json")["air_gaps_mm"]
    h_key, p_key = str(int(height_mm)), str(int(poles))
    if h_key not in tbl or p_key not in tbl[h_key]:
        raise ValueError(f"Unsupported air gap entry for h={height_mm}, 2p={poles} in Table 9-9")
    return float(tbl[h_key][p_key])


def slot_pair(height_mm: int, poles: int) -> tuple[int, int]:
    tbl = _load_json("design_tables.json")["slot_pairs"]
    h_key, p_key = str(int(height_mm)), str(int(poles))
    if h_key not in tbl or p_key not in tbl[h_key]:
        raise ValueError(f"Unsupported slot pair for h={height_mm}, 2p={poles} in Table 9-12")
    z1, z2 = tbl[h_key][p_key]
    return int(z1), int(z2)


def steel_grade_for_height(height_mm: int) -> str:
    tbl = _load_json("design_tables.json")["steel_by_height"]
    key = str(int(height_mm))
    if key not in tbl:
        raise ValueError(f"Unsupported steel mapping for h={height_mm}")
    return str(tbl[key])


def stator_profile(height_mm: int, poles: int) -> dict[str, Any]:
    """Table 9-4 stator slot form, winding type, and graph branch for ADFR IP23/IC01."""
    if height_mm <= 250:
        return {
            "stator_slot_form": "trapezoidal_semi_closed",
            "stator_layers": 2,
            "stator_winding": "loose_double_layer",
            "graph_branch": 6,
        }
    if height_mm <= 355:
        return {
            "stator_slot_form": "rectangular_semi_open",
            "stator_layers": 2,
            "stator_winding": "rigid_double_layer",
            "graph_branch": 7,
        }
    return {
        "stator_slot_form": "rectangular_open",
        "stator_layers": 2,
        "stator_winding": "rigid_double_layer_hv",
        "graph_branch": 8,
    }


def is_valid_voltage(voltage_v: float, height_mm: int) -> bool:
    vc = _load_json("voltage_catalog.json")
    if height_mm >= 400:
        return any(abs(voltage_v - float(v)) < 1e-6 for v in vc["high_voltage_v"])
    return any(abs(voltage_v - float(v)) < 1e-6 for v in vc["low_voltage_v"])


def round_wires() -> list[dict[str, Any]]:
    return list(_load_json("wire_catalog_F.json")["round"])


def rect_wires() -> list[dict[str, Any]]:
    return list(_load_json("wire_catalog_F.json")["rectangular"])


def rotor_bars() -> list[dict[str, Any]]:
    return list(_load_json("rotor_bar_catalog.json")["bars"])


def find_wire(wire_id: str) -> dict[str, Any]:
    for group in (rect_wires(), round_wires()):
        for row in group:
            if row["id"] == wire_id:
                return row
    raise ValueError(f"Unknown wire id: {wire_id!r}")


def find_rotor_bar(bar_id: str) -> dict[str, Any]:
    for row in rotor_bars():
        if row["id"] == bar_id:
            return row
    raise ValueError(f"Unknown rotor bar id: {bar_id!r}")


# ADKZ (4-pole IP44/IC0141, h=56..132 mm, Goldberg Tables 9-1, 9-2, 9-9, 9-12)
ADKZ_HEIGHTS: tuple[int, ...] = (56, 63, 71, 80, 90, 100, 112, 132)
ADKZ_OUTERS_MM: dict[int, float] = {56: 96.0, 63: 108.0, 71: 122.0, 80: 139.0, 90: 157.0, 100: 175.0, 112: 197.0, 132: 233.0}
ADKZ_GAPS_MM: dict[int, float] = {56: 0.25, 63: 0.25, 71: 0.25, 80: 0.25, 90: 0.25, 100: 0.30, 112: 0.30, 132: 0.35}
ADKZ_SLOTS_4P: dict[int, tuple[int, int]] = {
    56: (24, 18),
    63: (24, 18),
    71: (24, 18),
    80: (36, 28),
    90: (36, 28),
    100: (36, 28),
    112: (36, 34),
    132: (36, 34),
}


def adkz_catalog_candidates(p2_kw: float, sync_rpm: float) -> list[dict[str, Any]]:
    entries = _load_json("adkz_catalog_table_9_1.json")["entries"]
    out = [
        row
        for row in entries
        if abs(float(row["p2_kw"]) - p2_kw) < 1e-9 and abs(float(row["synchronous_rpm"]) - sync_rpm) < 1e-9
    ]
    return sorted(out, key=lambda r: int(r["height_mm"]))


def adkz_frame_geometry(height_mm: int) -> dict[str, Any]:
    h = int(height_mm)
    if h not in ADKZ_OUTERS_MM:
        raise ValueError(f"Unsupported ADKZ shaft height h={h} mm (supported: {ADKZ_HEIGHTS})")
    z1, z2 = ADKZ_SLOTS_4P[h]
    return {
        "height_mm": h,
        "dn1_mm": ADKZ_OUTERS_MM[h],
        "delta_mm": ADKZ_GAPS_MM[h],
        "z1": z1,
        "z2": z2,
        "steel_grade": "2013",
    }


def bearings_gost_8338() -> list[dict[str, Any]]:
    return list(_load_json("bearings_gost_8338.json")["bearings"])


def key_gost_23360(shaft_d_mm: float) -> dict[str, Any]:
    for row in _load_json("keys_gost_23360.json")["keys"]:
        if float(row["d_min_mm"]) < shaft_d_mm <= float(row["d_max_mm"]):
            return row
    raise ValueError(f"GOST 23360-78 key unsupported for shaft diameter d={shaft_d_mm} mm")


def key_standard_lengths_gost_23360() -> tuple[float, ...]:
    return tuple(float(v) for v in _load_json("keys_gost_23360.json")["standard_lengths_mm"])
