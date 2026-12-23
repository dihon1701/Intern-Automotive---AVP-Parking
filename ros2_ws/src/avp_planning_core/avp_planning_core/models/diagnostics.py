"""Immutable planning diagnostics data models."""

import math

from dataclasses import dataclass

from .enums import ModuleStatus
from .errors import PlanningError


def _identifier(value, name: str) -> None:

    if type(value) is not str:
        raise TypeError(f"{name} must be a string")

    if not value.strip():
        raise ValueError(f"{name} must not be empty")


def _optional_identifier(value, name: str) -> None:

    if value is not None:
        _identifier(value, name)


def _nonnegative_float(value, name: str) -> float:

    if type(value) not in (int, float):
        raise TypeError(f"{name} must be numeric")

    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(
            f"{name} must be finite"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")

    if result < 0.0:
        raise ValueError(f"{name} must be non-negative")

    return 0.0 if result == 0.0 else result


@dataclass(frozen=True, slots=True)
class ModuleDiagnostic:
    """Recorded outcome of a module invocation."""

    module_name: str
    status: ModuleStatus
    elapsed_sec: float
    candidate_id: str | None = None
    reason: str = ""

    def __post_init__(self) -> None:

        _identifier(
            self.module_name,
            "module_name",
        )

        if type(self.status) is not ModuleStatus:
            raise TypeError(
                "status must be a ModuleStatus"
            )

        object.__setattr__(
            self,
            "elapsed_sec",
            _nonnegative_float(
                self.elapsed_sec,
                "elapsed_sec",
            ),
        )

        _optional_identifier(
            self.candidate_id,
            "candidate_id",
        )

        if type(self.reason) is not str:
            raise TypeError(
                "reason must be a string"
            )


@dataclass(frozen=True, slots=True)
class CandidateDiagnostic:
    """Recorded outcome of a transition candidate."""

    candidate_id: str
    status: ModuleStatus
    failed_module: str | None = None
    reason: str = ""

    def __post_init__(self) -> None:

        _identifier(
            self.candidate_id,
            "candidate_id",
        )

        if type(self.status) is not ModuleStatus:
            raise TypeError(
                "status must be a ModuleStatus"
            )

        _optional_identifier(
            self.failed_module,
            "failed_module",
        )

        if type(self.reason) is not str:
            raise TypeError(
                "reason must be a string"
            )

        if (
            self.status is ModuleStatus.SUCCESS
            and self.failed_module is not None
        ):
            raise ValueError(
                "Successful candidate cannot have "
                "a failed_module"
            )


@dataclass(frozen=True, slots=True)
class PlanningDiagnostics:
    """Diagnostic records for one planning request.

    Records retain their original execution order.

    A failed candidate does not necessarily imply
    failure of the complete planning request.
    """

    module_results: tuple[ModuleDiagnostic, ...]
    candidate_results: tuple[CandidateDiagnostic, ...]
    failure_reason: str = ""
    terminal_error: PlanningError | None = None

    def __post_init__(self) -> None:

        if type(self.module_results) is not tuple:
            raise TypeError(
                "module_results must be a tuple"
            )

        if type(self.candidate_results) is not tuple:
            raise TypeError(
                "candidate_results must be a tuple"
            )

        for result in self.module_results:

            if type(result) is not ModuleDiagnostic:
                raise TypeError(
                    "Invalid module diagnostic"
                )

        for result in self.candidate_results:

            if type(result) is not CandidateDiagnostic:
                raise TypeError(
                    "Invalid candidate diagnostic"
                )

        if type(self.failure_reason) is not str:
            raise TypeError(
                "failure_reason must be a string"
            )

        if self.terminal_error is not None:

            if type(self.terminal_error) is not PlanningError:
                raise TypeError(
                    "terminal_error must be a PlanningError"
                )
