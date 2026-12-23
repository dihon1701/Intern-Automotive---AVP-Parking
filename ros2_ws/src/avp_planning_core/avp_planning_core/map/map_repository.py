"""Lanelet2 map repository interface."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

from ..models.map_context import MapContext

if TYPE_CHECKING:
    from lanelet2.core import LaneletMap
    from lanelet2.routing import RoutingGraph


class MapRepository(Protocol):
    """Repository-owned map and routing resources.

    MapContext, LaneletMap and RoutingGraph must refer
    to the same map version.

    Consumers must not mutate repository-owned topology.

    Concrete map loading and routing graph construction
    are deferred to PP02.
    """

    def get_map_context(self) -> MapContext:
        """Return the immutable map context."""
        ...

    def get_lanelet_map(self) -> LaneletMap:
        """Return the repository-owned Lanelet2 map."""
        ...

    def get_routing_graph(self) -> RoutingGraph:
        """Return the corresponding routing graph."""
        ...
