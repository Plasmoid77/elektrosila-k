"""§9-14 Masses of active & structural materials and rotor dynamic moment of inertia."""

from __future__ import annotations

import math

from ..domain import (
    CalculationStep,
    DesignChoices,
    DimensionsResult,
    MechanicalResult,
    MotorSpec,
    RotorWoundResult,
    StageOutcome,
    StatorResult,
)


def calc_mechanical(
    spec: MotorSpec,
    dims: DimensionsResult,
    stator: StatorResult,
    rotor: RotorWoundResult,
    choices: DesignChoices,
) -> StageOutcome[MechanicalResult]:
    steps: list[CalculationStep] = []

    di = stator.wire_insulation_double_mm
    s_prime = (stator.wire_a_mm + di) * (stator.wire_b_mm + di)
    m_m1 = (
        (7.55 + 1.35 * s_prime / stator.wire_area_mm2)
        * dims.z1
        * (stator.conductors_per_slot / 2.0)
        * stator.l_avg1_mm
        * stator.elementary_wires
        * stator.wire_area_mm2
        * 1e-6
    )
    m_m2 = 8.9 * dims.z2 * (rotor.conductors_per_slot / 2.0) * rotor.l_avg2_mm * rotor.bar_area_mm2 * 1e-6

    slot_area1 = (
        0.5 * (stator.bp1_mm + (stator.bp1_outer_mm or stator.bp1_mm)) * stator.hp1_mm
        if stator.slot_kind == "trapezoidal_semi_closed"
        else stator.bp1_mm * stator.hp1_mm
    )
    slot_area2 = rotor.bp2_mm * rotor.hp2_mm
    ducts_area = math.pi * (dims.axial_duct_diameter_mm**2) / 4.0 * dims.axial_ducts_count
    l1_steel = dims.l1_steel_mm if dims.l1_steel_mm > 0.0 else dims.l1_mm
    l2_steel = dims.l2_steel_mm if dims.l2_steel_mm > 0.0 else dims.l2_mm
    m_steel_stator = (
        7.8
        * l1_steel
        * dims.kc
        * max(0.0, 0.25 * math.pi * (dims.dn1_mm**2 - dims.d1_mm**2) - dims.z1 * slot_area1)
        * 1e-6
    )
    m_steel_rotor = (
        7.8
        * l2_steel
        * dims.kc
        * max(0.0, 0.25 * math.pi * (dims.dn2_mm**2 - dims.d2_mm**2) - dims.z2 * slot_area2 - ducts_area)
        * 1e-6
    )
    m_steel = (
        7.8
        * l1_steel
        * dims.kc
        * (0.785 * (dims.dn1_mm**2 - dims.d2_mm**2) - dims.z1 * slot_area1 - dims.z2 * slot_area2 - ducts_area)
        * 1e-6
    )

    bil1_2 = 0.6
    m_i1 = (
        1.35
        * dims.z1
        * (
            (dims.l1_mm + 20.0) * (stator.bi1_two_sides_mm * stator.hp1_mm + stator.hi1_mm * stator.bp1_mm)
            + stator.l_end1_mm * (bil1_2 * stator.hp1_mm + bil1_2 * stator.bp1_mm)
        )
        * 1e-6
    )
    bil2_2 = 1.0
    m_i2 = (
        1.35
        * dims.z2
        * (
            (dims.l2_mm + 20.0) * (rotor.bi2_two_sides_mm * rotor.hp2_mm + rotor.hi2_mm * rotor.bp2_mm)
            + rotor.l_end2_mm * (bil2_2 * rotor.hp2_mm + bil2_2 * rotor.bp2_mm)
        )
        * 1e-6
    )

    kk1, kk2 = choices.k_mk_pair
    m_struct = kk1 * (dims.dn1_mm**2) * dims.l1_mm * 1e-6 + kk2 * (dims.dn1_mm**1.6) * 1e-3
    m_total = m_m1 + m_m2 + m_steel + m_i1 + m_i2 + m_struct
    inertia = 1.05 * choices.k_j_inertia * (dims.dn2_mm**4) * dims.l2_mm * 1e-12

    steps.extend(
        [
            CalculationStep("m_m1", "Масса меди статора с изоляцией", "(9-417)", m_m1, "кг", "(9-417)"),
            CalculationStep("m_m2", "Масса меди ротора", "(9-419)", m_m2, "кг", "(9-419)"),
            CalculationStep("m_steel", "Масса активной стали", "(9-420)", m_steel, "кг", "(9-420)"),
            CalculationStep("m_total", "Общая масса двигателя mдв", "(9-435)", m_total, "кг", "(9-435)"),
            CalculationStep("inertia", "Момент инерции ротора Jи.д", "1,05·kJ·Dн2^4·l2·10^-12", inertia, "кг·м²", "(9-415)"),
        ]
    )

    res = MechanicalResult(
        stator_copper_kg=m_m1,
        rotor_copper_kg=m_m2,
        active_steel_kg=m_steel,
        stator_insulation_kg=m_i1,
        rotor_insulation_kg=m_i2,
        structural_kg=m_struct,
        total_mass_kg=m_total,
        inertia_kg_m2=inertia,
        stator_steel_kg=m_steel_stator,
        rotor_steel_kg=m_steel_rotor,
    )
    return StageOutcome(value=res, steps=tuple(steps), checks=())
