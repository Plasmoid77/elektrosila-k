"""Typed stage results and aggregate motor calculation result."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

from .checks import CalculationStep, CheckResult, OverallStatus
from .construction import ConstructionResult
from .geometry import MotorGeometry
from .inputs import DesignChoices, MotorSpec


@dataclass(frozen=True)
class DimensionsResult:
    poles: int
    sync_rpm: float
    height_mm: int
    dn1_mm: float
    d1_mm: float
    l1_effective_mm: float
    l1_mm: float
    l2_mm: float
    lambda_ratio: float
    lambda_max: float
    delta_mm: float
    dn2_mm: float
    d2_mm: float
    z1: int
    z2: int
    q1: float
    q2: float
    kc: float
    steel_grade: str
    graph_branch: int
    stator_slot_form: str
    stator_winding_kind: str
    phase_voltage_v: float
    kn: float
    eta_preliminary: float
    cos_phi_preliminary: float
    p_prime_va: float
    i1_preliminary_a: float
    a1_preliminary_a_cm: float
    b_delta_preliminary_t: float
    k_ob1_preliminary: float
    axial_ducts_count: int
    axial_duct_diameter_mm: float
    radial_ducts_count: int = 0
    radial_duct_width_mm: float = 0.0
    l1_steel_mm: float = 0.0
    l2_steel_mm: float = 0.0


@dataclass(frozen=True)
class StatorResult:
    pitch_slots: int
    beta1: float
    parallel_branches: int
    conductors_per_slot: int
    turns_per_phase: int
    k_p1: float
    k_y1: float
    k_ob1: float
    flux_wb: float
    b_delta_t: float
    a1_a_cm: float
    wire_id: str
    wire_a_mm: float
    wire_b_mm: float
    wire_area_mm2: float
    wire_insulation_double_mm: float
    elementary_wires: int
    ca: int
    cb: int
    width_conductors: int
    height_conductors: int
    j1_a_mm2: float
    a1_j1: float
    a1_j1_limit: float
    slot_kind: str
    hp1_mm: float
    bp1_mm: float
    bp1_outer_mm: float | None
    bsh1_mm: float
    hsh1_mm: float
    hk1_mm: float
    hc1_mm: float
    bz1_min_mm: float
    b_c1_t: float
    b_z1_max_t: float
    t1_mm: float
    t1_min_mm: float
    l_end1_mm: float
    l_avg1_mm: float
    l_turn1_mm: float
    fill_factor: float | None
    hi1_mm: float
    bi1_two_sides_mm: float


@dataclass(frozen=True)
class RotorWoundResult:
    turns_per_phase: int
    parallel_branches: int
    conductors_per_slot: int
    y_p2: int
    y_p2_prime: int
    y_p2_double_prime: int
    beta2: float
    k_p2: float
    k_y2: float
    k_ob2: float
    k_tr: float
    e2_v: float
    ring_voltage_v: float
    bar_id: str
    bar_height_mm: float
    bar_width_mm: float
    bar_area_mm2: float
    elementary_count: int
    hp2_mm: float
    bp2_mm: float
    bsh2_mm: float
    hsh2_mm: float
    hk2_mm: float
    hc2_mm: float
    b_c2_t: float
    bz2_min_mm: float
    b_z2_max_t: float
    t2_mm: float
    t2_avg_mm: float
    b_z2_avg_mm: float
    l_end2_mm: float
    l_avg2_mm: float
    l_turn2_mm: float
    hi2_mm: float
    bi2_two_sides_mm: float


@dataclass(frozen=True)
class RotorCageResult:
    material: str
    slot_kind: str
    hp2_mm: float
    bp2_mm: float
    bsh2_mm: float
    hsh2_mm: float
    outer_radius_mm: float
    inner_radius_mm: float
    arc_centers_mm: float
    bar_area_mm2: float
    ring_area_mm2: float
    ring_height_mm: float
    ring_width_mm: float
    ring_mean_diameter_mm: float
    hc2_mm: float
    b_c2_t: float
    bz2_min_mm: float
    b_z2_max_t: float
    t2_mm: float
    k_ring: float
    skew_mm: float
    k_skew: float
    k_pr: float
    r_bar_20_ohm: float
    r_rings_20_ohm: float
    r2_prime_20_ohm: float
    i_bar_preliminary_a: float
    i_ring_preliminary_a: float
    j_bar_preliminary_a_mm2: float
    j_ring_preliminary_a_mm2: float


@dataclass(frozen=True)
class StartingResult:
    xi: float
    phi: float
    psi: float
    penetration_depth_mm: float
    k_skin_resistance: float
    r2_start_prime_20_ohm: float
    lambda_p2_start: float
    lambda_total2_start: float
    x_var_start_ohm: float
    x_fixed_start_ohm: float
    r_k_start_ohm: float
    x_k_start_ohm: float
    z_k_start_ohm: float
    i_start_a: float
    i_start_ratio: float
    m_start_ratio: float


@dataclass(frozen=True)
class MagneticResult:
    k_delta1: float
    k_delta2: float
    k_delta: float
    f_delta_a: float
    f_z1_a: float
    f_z2_a: float
    f_c1_a: float
    f_c2_a: float
    f_total_a: float
    k_nas: float
    i_m_a: float
    i_m_pu: float
    e_v: float
    x_m_ohm: float
    x_m_pu: float


@dataclass(frozen=True)
class CircuitResult:
    r1_20_ohm: float
    r1_pu: float
    lambda_p1: float
    lambda_d1: float
    lambda_l1: float
    x1_ohm: float
    x1_pu: float
    r2_20_ohm: float
    k_pr: float
    r2_prime_20_ohm: float
    r2_prime_pu: float
    lambda_p2: float
    lambda_d2: float
    lambda_l2: float
    x2_ohm: float
    x2_prime_ohm: float
    x2_prime_pu: float
    x1_to_x2_prime: float
    tau1: float
    rho1: float
    r1_circuit_ohm: float
    x1_circuit_ohm: float
    r2_circuit_ohm: float
    x2_circuit_ohm: float


@dataclass(frozen=True)
class LoadPointResult:
    load_fraction: float
    p2_kw: float
    r_load_ohm: float
    z_load_ohm: float
    slip: float
    speed_rpm: float
    i2_circuit_a: float
    i1_a: float
    cos_phi: float
    p_m1_w: float
    p_m2_w: float
    p_d_w: float
    p_total_loss_w: float
    p1_w: float
    eta_pct: float


@dataclass(frozen=True)
class CircleDiagramGeometry:
    c_i_a_per_mm: float
    d_circle_mm: float
    c_p_w_per_mm: float
    i_cp_mm: float
    i_ca_mm: float
    bc_mm: float
    be_mm: float
    bf_mm: float


@dataclass(frozen=True)
class OperatingResult:
    p_cm1_w: float
    p_z1_w: float
    p_c1_w: float
    p_steel_w: float
    p_mech_w: float
    i_0a_a: float
    i_0_a: float
    cos_phi_0: float
    nominal: LoadPointResult
    i2_actual_a: float
    a1_actual_a_cm: float
    j1_actual_a_mm2: float
    a1_j1_actual: float
    a2_actual_a_cm: float
    j2_actual_a_mm2: float
    working_points: tuple[LoadPointResult, ...]
    circle: CircleDiagramGeometry


@dataclass(frozen=True)
class TorqueResult:
    lambda_1_var: float
    lambda_2_var: float
    x_var_ohm: float
    x_fixed_ohm: float
    i_m2_double_prime_a: float
    z_m_ohm: float
    z_inf_ohm: float
    r_m_ohm: float
    m_max_ratio: float
    s_critical: float


@dataclass(frozen=True)
class ThermalResult:
    p_m1_hot_w: float
    p_m2_hot_w: float
    v2_m_s: float
    dt_air_c: float | None
    dt_stator_over_air_c: float
    dt_stator_c: float | None
    stator_temp_c: float | None
    dt_rotor_over_air_c: float | None
    dt_rotor_c: float | None
    rotor_temp_c: float | None
    class_limit_c: float
    air_flow_required_m3_s: float | None
    air_flow_actual_m3_s: float | None
    air_head_pa: float | None


@dataclass(frozen=True)
class MechanicalResult:
    stator_copper_kg: float
    rotor_copper_kg: float
    active_steel_kg: float
    stator_insulation_kg: float
    rotor_insulation_kg: float
    structural_kg: float
    total_mass_kg: float
    inertia_kg_m2: float
    stator_steel_kg: float = 0.0
    rotor_steel_kg: float = 0.0


@dataclass(frozen=True)
class MotorCalculationResult:
    schema_version: str
    status: OverallStatus
    spec: MotorSpec
    choices: DesignChoices
    geometry: MotorGeometry | None
    dimensions: DimensionsResult | None
    stator: StatorResult | None
    rotor: RotorWoundResult | None
    magnetic: MagneticResult | None
    circuit: CircuitResult | None
    operating: OperatingResult | None
    torque: TorqueResult | None
    thermal: ThermalResult | None
    mechanical: MechanicalResult | None
    steps: tuple[CalculationStep, ...]
    checks: tuple[CheckResult, ...]
    rotor_cage: RotorCageResult | None = None
    starting: StartingResult | None = None
    construction: ConstructionResult | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "status": self.status.value,
            "spec": self.spec.to_dict(),
            "choices": self.choices.to_dict(),
            "geometry": self.geometry.to_dict() if self.geometry else None,
            "dimensions": asdict(self.dimensions) if self.dimensions else None,
            "stator": asdict(self.stator) if self.stator else None,
            "rotor": asdict(self.rotor) if self.rotor else None,
            "rotor_cage": asdict(self.rotor_cage) if self.rotor_cage else None,
            "magnetic": asdict(self.magnetic) if self.magnetic else None,
            "circuit": asdict(self.circuit) if self.circuit else None,
            "operating": asdict(self.operating) if self.operating else None,
            "torque": asdict(self.torque) if self.torque else None,
            "starting": asdict(self.starting) if self.starting else None,
            "thermal": asdict(self.thermal) if self.thermal else None,
            "mechanical": asdict(self.mechanical) if self.mechanical else None,
            "construction": self.construction.to_dict() if self.construction else None,
            "steps": [s.to_dict() for s in self.steps],
            "checks": [c.to_dict() for c in self.checks],
        }
