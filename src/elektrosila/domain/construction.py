"""Typed Stage 4 construction, shaft, bearing, tolerances, balancing, housing, and ESKD BOM contracts."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any


@dataclass(frozen=True)
class ShaftResult:
    material: str
    torque_nominal_nm: float
    torque_max_nm: float
    d_extension_mm: float
    l_extension_mm: float
    d_bearing_mm: float
    d_core_seat_mm: float
    bearing_span_mm: float
    total_length_mm: float
    key_b_mm: float
    key_h_mm: float
    key_t1_mm: float
    key_length_mm: float
    key_crushing_mpa: float
    rotor_weight_n: float
    magnetic_pull_n: float
    bending_moment_nm: float
    equiv_stress_mpa: float
    fatigue_safety_factor: float
    deflection_mm: float
    deflection_limit_mm: float
    critical_speed_rpm: float
    critical_speed_ratio: float


@dataclass(frozen=True)
class BearingSelection:
    designation_gost: str
    designation_iso: str
    d_mm: float
    outer_d_mm: float
    width_mm: float
    c_dyn_kn: float
    c0_stat_kn: float
    n_lim_rpm: float
    mass_kg: float
    radial_load_n: float
    equivalent_load_n: float
    life_l10h_hours: float


@dataclass(frozen=True)
class FitToleranceEntry:
    joint: str
    nominal_mm: float
    fit: str
    note: str
    standard: str = "ГОСТ 25347-2013"


@dataclass(frozen=True)
class BalancingResult:
    grade: str
    rotor_mass_kg: float
    service_rpm: float
    e_per_um: float
    u_per_plane_g_mm: float
    standard: str = "ГОСТ ИСО 1940-1-2007"


@dataclass(frozen=True)
class HousingEnvelope:
    frame_outer_d_mm: float
    wall_thickness_mm: float
    shaft_height_mm: float
    foot_length_mm: float
    overall_length_mm: float
    shield_thickness_mm: float
    material: str


@dataclass(frozen=True)
class BomItem:
    pos: int
    designation: str
    name: str
    standard_or_material: str
    qty: int
    unit_mass_kg: float
    total_mass_kg: float
    note: str = ""


@dataclass(frozen=True)
class ConstructionResult:
    shaft: ShaftResult
    bearing_de: BearingSelection
    bearing_nde: BearingSelection
    fits: tuple[FitToleranceEntry, ...]
    balancing: BalancingResult
    housing: HousingEnvelope
    bom: tuple[BomItem, ...]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)
