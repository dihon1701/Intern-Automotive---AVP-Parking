"""Global route planning interface and result contract."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from ..map.map_repository import MapRepository
from ..models.enums import ModuleStatus
from ..models.route import GlobalRoute, ReferencePath
from ..planning.budget import PlanningBudget
from ..models.planning_request import PlanningRequest


@dataclass(frozen=True, slots=True)
class GlobalPlanningResult:
    """Structural result of global route planning.

    SUCCESS requires a non-empty route and reference path.

    Non-success results may retain partial data for
    diagnostics, but must not be consumed as successful
    route planning results.

    This model does not certify route topology,
    geometric feasibility or collision safety.
    """

    route: GlobalRoute | None
    reference_path: ReferencePath | None
    status: ModuleStatus
    reason: str = ""

    def __post_init__(self) -> None:
        if (
            self.route is not None
            and type(self.route) is not GlobalRoute
        ):
            raise TypeError(
                "route must be GlobalRoute or None"
            )

        if (
            self.reference_path is not None
            and type(self.reference_path) is not ReferencePath
        ):
            raise TypeError(
                "reference_path must be ReferencePath or None"
            )

        if type(self.status) is not ModuleStatus:
            raise TypeError("status must be ModuleStatus")

        if type(self.reason) is not str:
            raise TypeError("reason must be str")

        if self.status is ModuleStatus.SUCCESS:
            if self.route is None or not self.route.lanelet_ids:
                raise ValueError(
                    "SUCCESS requires a non-empty global route"
                )

            if (
                self.reference_path is None
                or not self.reference_path.poses
            ):
                raise ValueError(
                    "SUCCESS requires a non-empty reference path"
                )

            if self.reason != "":
                raise ValueError(
                    "SUCCESS must not contain a failure reason"
                )

        elif not self.reason.strip():
            raise ValueError(
                "Non-success result requires a reason"
            )


class GlobalRoutePlanner(Protocol):
    """Global route planning interface.

    Implementations use repository-owned map and routing
    resources and the shared planning budget.

    PlanningRequest is bound to the concrete PP04 request model.
    Concrete global route planning is deferred to PP04.
    """

    def plan(
        self,
        request: PlanningRequest,
        map_repository: MapRepository,
        budget: PlanningBudget,
    ) -> GlobalPlanningResult:
        """Plan the global route and reference path."""
        ...
