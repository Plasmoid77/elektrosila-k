"""Check severities, calculation steps, and stage outcome contracts."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
from typing import Any, Generic, TypeVar

T = TypeVar("T")


class CheckSeverity(str, Enum):
    ERROR = "ERROR"
    FAIL = "FAIL"
    WARNING = "WARNING"
    UNSUPPORTED = "UNSUPPORTED"
    NOT_EVALUATED = "NOT_EVALUATED"
    PASS = "PASS"


class OverallStatus(str, Enum):
    ERROR = "ERROR"
    UNSUPPORTED = "UNSUPPORTED"
    FAIL = "FAIL"
    PASS_WITH_WARNINGS = "PASS_WITH_WARNINGS"
    PASS = "PASS"


@dataclass(frozen=True)
class CheckResult:
    id: str
    title: str
    severity: CheckSeverity
    actual: Any = None
    limit: str = ""
    message: str = ""
    source: str = ""
    return_to: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["severity"] = self.severity.value
        d["return_to"] = list(self.return_to)
        return d


@dataclass(frozen=True)
class CalculationStep:
    id: str
    title: str
    formula: str
    value: Any
    unit: str
    source: str
    substitution: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class StageOutcome(Generic[T]):
    value: T | None
    steps: tuple[CalculationStep, ...] = ()
    checks: tuple[CheckResult, ...] = ()

    @property
    def ok(self) -> bool:
        return self.value is not None and not any(
            c.severity in (CheckSeverity.ERROR, CheckSeverity.UNSUPPORTED)
            for c in self.checks
        )


def derive_overall_status(checks: tuple[CheckResult, ...]) -> OverallStatus:
    severities = {c.severity for c in checks}
    if CheckSeverity.ERROR in severities:
        return OverallStatus.ERROR
    if CheckSeverity.UNSUPPORTED in severities:
        return OverallStatus.UNSUPPORTED
    if CheckSeverity.FAIL in severities:
        return OverallStatus.FAIL
    if CheckSeverity.WARNING in severities or CheckSeverity.NOT_EVALUATED in severities:
        return OverallStatus.PASS_WITH_WARNINGS
    return OverallStatus.PASS
