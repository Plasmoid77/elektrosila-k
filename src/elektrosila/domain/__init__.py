"""Domain contracts for elektrosila (frozen dataclasses, explicit units)."""

from .checks import CalculationStep, CheckResult, CheckSeverity, OverallStatus, StageOutcome
from .construction import (
    BalancingResult,
    BearingSelection,
    BomItem,
    ConstructionResult,
    FitToleranceEntry,
    HousingEnvelope,
    ShaftResult,
)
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
    "BalancingResult",
    "BearingSelection",
    "BomItem",
    "ConstructionResult",
    "FitToleranceEntry",
    "HousingEnvelope",
    "ShaftResult",
]
