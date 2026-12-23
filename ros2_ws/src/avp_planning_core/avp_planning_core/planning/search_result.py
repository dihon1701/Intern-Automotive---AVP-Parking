"""Structural result contract for path search."""

import math

from dataclasses import dataclass

from ..models.enums import ModuleStatus
from ..models.path import PlanningPath


@dataclass(frozen=True, slots=True)
class SearchResult:
    """Intermediate result of a path search operation.

    SUCCESS requires a non-empty path.

    Non-success results must not expose a partial path
    as an accepted search result.

    This model does not certify final path validity,
    route compliance or publication eligibility.
    """

    status: ModuleStatus
    path: PlanningPath | None
    expanded_states: int
    elapsed_sec: float
    reason: str = ""

    def __post_init__(self) -> None:

        if type(self.status) is not ModuleStatus:
            raise TypeError("status must be ModuleStatus")

        if (
            self.path is not None
            and type(self.path) is not PlanningPath
        ):
            raise TypeError(
                "path must be PlanningPath or None"
            )

        if type(self.expanded_states) is not int:
            raise TypeError(
                "expanded_states must be int"
            )

        if self.expanded_states < 0:
            raise ValueError(
                "expanded_states must be non-negative"
            )

        if type(self.elapsed_sec) not in (int, float):
            raise TypeError(
                "elapsed_sec must be int or float"
            )

        try:
            elapsed = float(self.elapsed_sec)

        except OverflowError as exc:
            raise ValueError(
                "elapsed_sec must be finite"
            ) from exc

        if not math.isfinite(elapsed) or elapsed < 0.0:
            raise ValueError(
                "elapsed_sec must be finite and non-negative"
            )

        if elapsed == 0.0:
            elapsed = 0.0

        object.__setattr__(
            self,
            "elapsed_sec",
            elapsed,
        )

        if type(self.reason) is not str:
            raise TypeError("reason must be str")

        if self.status is ModuleStatus.SUCCESS:

            if self.path is None or not self.path.points:
                raise ValueError(
                    "SUCCESS requires a non-empty path"
                )

            if self.reason != "":
                raise ValueError(
                    "SUCCESS must not contain a failure reason"
                )

        else:

            if self.path is not None:
                raise ValueError(
                    "Non-success result must not contain a path"
                )

            if not self.reason.strip():
                raise ValueError(
                    "Non-success result requires a reason"
                )
