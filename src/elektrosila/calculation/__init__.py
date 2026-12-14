"""Goldberg ch. 9 ADFR calculation stages (pure stdlib)."""

from .dimensions import calc_dimensions
from .rotor_wound import build_motor_geometry, calc_rotor_wound
from .stator import calc_stator

__all__ = [
    "calc_dimensions",
    "calc_stator",
    "calc_rotor_wound",
    "build_motor_geometry",
]
