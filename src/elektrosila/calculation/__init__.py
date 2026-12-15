"""Goldberg ch. 9 ADFR & ADKZ calculation stages (pure stdlib)."""

from .cage import (
    build_cage_motor_geometry,
    calc_circuit_cage,
    calc_dimensions_cage,
    calc_magnetic_cage,
    calc_mechanical_cage,
    calc_operating_cage,
    calc_rotor_cage,
    calc_starting_cage,
    calc_stator_cage,
    calc_thermal_cage,
    calc_torque_cage,
)
from .circuit import calc_circuit
from .construction import calc_construction
from .dimensions import calc_dimensions
from .magnetic import calc_magnetic
from .mechanical import calc_mechanical
from .operating import calc_operating, solve_load_point
from .rotor_wound import build_motor_geometry, calc_rotor_wound
from .stator import calc_stator
from .thermal import calc_thermal
from .torque import calc_torque

__all__ = [
    "calc_dimensions",
    "calc_stator",
    "calc_rotor_wound",
    "build_motor_geometry",
    "calc_magnetic",
    "calc_circuit",
    "solve_load_point",
    "calc_operating",
    "calc_torque",
    "calc_thermal",
    "calc_mechanical",
    "calc_construction",
    "calc_dimensions_cage",
    "calc_stator_cage",
    "calc_rotor_cage",
    "build_cage_motor_geometry",
    "calc_magnetic_cage",
    "calc_circuit_cage",
    "calc_operating_cage",
    "calc_torque_cage",
    "calc_starting_cage",
    "calc_thermal_cage",
    "calc_mechanical_cage",
]
