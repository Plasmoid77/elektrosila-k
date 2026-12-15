"""Domain contracts for elektrosila (frozen dataclasses, explicit units)."""

from .checks import CalculationStep, CheckResult, CheckSeverity, OverallStatus, StageOutcome
from .geometry import MotorGeometry, SlotGeometry
from .inputs import DesignChoices, MotorSpec
from .results import (
    CircuitResult,
    CircleDiagramGeometry,
    DimensionsResult,
    LoadPointResult,
    MagneticResult,
    MechanicalResult,
    MotorCalculationResult,
    OperatingResult,
    RotorCageResult,
    RotorWoundResult,
    StartingResult,
    StatorResult,
    ThermalResult,
    TorqueResult,
)

__all__ = [
    "CalculationStep",
    "CheckResult",
    "CheckSeverity",
    "OverallStatus",
    "StageOutcome",
    "MotorGeometry",
    "SlotGeometry",
    "DesignChoices",
    "MotorSpec",
    "CircuitResult",
    "CircleDiagramGeometry",
    "DimensionsResult",
    "LoadPointResult",
    "MagneticResult",
    "MechanicalResult",
    "MotorCalculationResult",
    "OperatingResult",
    "RotorCageResult",
    "RotorWoundResult",
    "StartingResult",
    "StatorResult",
    "ThermalResult",
    "TorqueResult",
]
