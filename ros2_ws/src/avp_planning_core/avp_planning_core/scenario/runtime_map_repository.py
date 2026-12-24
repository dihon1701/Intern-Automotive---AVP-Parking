"""Request-bound repository view for runtime planning."""

from dataclasses import replace

from ..models.map_context import MapContext


class RuntimeMapRepository:
    """Reuse map resources with a request-specific context."""

    def __init__(self, repository, map_context):

        if type(map_context) is not MapContext:
            raise TypeError("Expected MapContext")

        base = repository.get_map_context()

        expected = replace(
            base,
            static_obstacles=map_context.static_obstacles,
            scenario_id=map_context.scenario_id,
            scenario_sha256=map_context.scenario_sha256,
        )

        if expected != map_context:
            raise ValueError(
                "Runtime context changes base map geometry"
            )

        self._context = map_context
        self._lanelet_map = repository.get_lanelet_map()
        self._routing_graph = repository.get_routing_graph()

    def get_map_context(self):
        return self._context

    def get_lanelet_map(self):
        return self._lanelet_map

    def get_routing_graph(self):
        return self._routing_graph
