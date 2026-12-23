"""Geometric path integration interface."""

from typing import Protocol

from ..config.configuration import ValidationConfig
from ..models.path import PlanningPath


class PathIntegrator(Protocol):
    """Integrate compatible paths in mission execution order.

    Shared endpoint compatibility uses configured
    position and yaw tolerances.

    The shared pose must occur only once.

    Outgoing direction and curvature at the shared pose
    must describe the following motion.

    Accumulated distances must remain consistent.

    Implementations must not fabricate connecting motions
    to conceal discontinuities.

    Concrete integration is deferred to PP08.
    """

    def merge(
        self,
        first_path: PlanningPath,
        second_path: PlanningPath,
        config: ValidationConfig,
    ) -> PlanningPath:
        """Merge compatible non-empty geometric paths.

        Incompatible paths must be rejected.
        Detailed failure handling is deferred.
        """
        ...
