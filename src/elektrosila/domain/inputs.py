"""Input specification and explicit engineering design choices."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any


@dataclass(frozen=True)
class MotorSpec:
    p2_kw: float
    speed_rpm: float
    speed_kind: str = "synchronous"  # "synchronous" | "nominal_loaded"
    poles: int | None = None
    frequency_hz: float = 50.0
    voltage_v: float = 380.0
    connection: str = "delta"  # "delta" | "star"
    ip: str = "IP23"
    cooling: str = "IC01"
    insulation_class: str = "F"
    phases: int = 3
    rotor_type: str = "wound"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class DesignChoices:
    # Main dimensions & core overrides
    shaft_height_mm: int | None = None
    dn1_mm: float | None = None
    d1_mm: float | None = None
    l1_mm: float | None = None
    l2_mm: float | None = None
    delta_mm: float | None = None
    d2_mm: float | None = None
    z1: int | None = None
    z2: int | None = None
    axial_ducts_count: int | None = None
    axial_duct_diameter_mm: float | None = None
    radial_ducts_count: int = 0
    radial_duct_width_mm: float = 10.0
    k_ob1_preliminary: float | None = None
    # Preliminary electromagnetic overrides (optional, for verification mode)
    k_n: float | None = None
    eta_preliminary: float | None = None
    cos_phi_preliminary: float | None = None
    a1_preliminary_a_cm: float | None = None
    b_delta_preliminary_t: float | None = None
    # Stator winding & slot choices
    coil_pitch_slots: int | None = None
    parallel_branches: int | None = None
    conductors_per_slot: int | None = None
    stator_wire_id: str | None = None
    stator_ca: int | None = None
    stator_cb: int | None = None
    stator_width_conductors: int | None = None
    b_c1_t: float | None = None
    b_z1_max_t: float | None = None
    wedge_height_stator_mm: float | None = None
    winding_insertion: str = "manual"
    # Wound-rotor & squirrel-cage choices
    rotor_bar_id: str | None = None
    rotor_elementary_count: int | None = None
    b_z2_max_t: float | None = None
    wedge_height_rotor_mm: float | None = None
    rotor_slot_depth_mm: float | None = None
    stator_layers: int | None = None
    # Equivalent circuit / losses / thermal parameters (explicit, no hidden magic numbers)
    k_d1: float | None = None
    k_d2: float | None = None
    k_mx: float | None = None
    m_t: float = 1.38
    m_t_prime: float = 1.48
    t_env_c: float = 40.0
    insulation_one_sided_factor: float = 0.5
    thermal_k_air: float | None = None
    thermal_lambda_eq: float = 16e-5
    thermal_alpha1_override: float | None = None
    thermal_alphav_override: float | None = None
    thermal_alpha2_override: float | None = None
    k_j_inertia: float = 0.65
    k_mk_pair: tuple[float, float] = (1.0, 13.0)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["k_mk_pair"] = list(self.k_mk_pair)
        return d
