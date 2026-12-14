"""Goldberg ch. 9 ADFR calculation stages (pure stdlib)."""

from .circuit import calc_circuit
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
]
