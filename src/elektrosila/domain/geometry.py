"""Single-source-of-truth motor geometry contract in millimetres."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any


@dataclass(frozen=True)
class SlotGeometry:
    kind: str  # "rectangular_semi_open" | "rectangular_open" | "rectangular_semi_closed" | "trapezoidal_semi_closed" | "oval_semi_closed"
    depth_mm: float
    width_mm: float
    opening_mm: float
    opening_height_mm: float
    wedge_height_mm: float
    width_outer_mm: float | None = None  # trapezoidal only
    wedge_overhang_mm: float = 1.5
    groove_peak_mm: float = 0.4
    outer_radius_mm: float | None = None  # oval_semi_closed only
    inner_radius_mm: float | None = None  # oval_semi_closed only
    arc_centers_mm: float | None = None  # oval_semi_closed only

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class MotorGeometry:
    dn1_mm: float
    d1_mm: float
    l1_mm: float
    dn2_mm: float
    d2_mm: float
    l2_mm: float
    delta_mm: float
    z1: int
    z2: int
    stator_slot: SlotGeometry
    rotor_slot: SlotGeometry
    axial_ducts_count: int = 0
    axial_duct_diameter_mm: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)
