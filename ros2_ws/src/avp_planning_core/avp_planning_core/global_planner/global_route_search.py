"""Multi-approach native Lanelet2 route search (PP04.03)."""
from __future__ import annotations

from dataclasses import dataclass
import math

from .start_lanelet_matcher import LaneletMatch, StartLaneletMatcher
from ..map.map_repository import MapRepository
from ..models.planning_request import PlanningRequest
from ..models.route import GlobalRoute
from ..models.enums import ModuleStatus, PlanningErrorCode, ErrorScope
from ..models.errors import PlanningError
from ..planning.budget import PlanningBudget


@dataclass(frozen=True, slots=True)
class GlobalRouteCandidate:
    route: GlobalRoute
    approach_lanelet_id: int
    remaining_length_m: float

    def __post_init__(self):
        if type(self.route) is not GlobalRoute:
            raise TypeError("route must be GlobalRoute")
        if type(self.approach_lanelet_id) is not int:
            raise TypeError("approach_lanelet_id must be int")
        if not self.route.lanelet_ids or self.route.lanelet_ids[-1] != self.approach_lanelet_id:
            raise ValueError("Route must end at approach lanelet")
        v = self.remaining_length_m
        if type(v) not in (int, float):
            raise TypeError("remaining_length_m must be numeric")
        if not math.isfinite(v) or not 0 <= v <= self.route.route_length_m:
            raise ValueError("Invalid remaining length")
        object.__setattr__(self, "remaining_length_m", float(v))


def _rank(candidate):
    return candidate.remaining_length_m, candidate.route.lanelet_ids


@dataclass(frozen=True, slots=True)
class GlobalRouteSearchResult:
    status: ModuleStatus
    start_match: LaneletMatch | None
    candidates: tuple[GlobalRouteCandidate, ...]
    unreachable_approach_ids: tuple[int, ...]
    error: PlanningError | None = None

    def __post_init__(self):
        if type(self.status) is not ModuleStatus:
            raise TypeError("Invalid status")
        if self.start_match is not None and type(self.start_match) is not LaneletMatch:
            raise TypeError("Invalid start match")
        if type(self.candidates) is not tuple or any(type(c) is not GlobalRouteCandidate for c in self.candidates):
            raise TypeError("Invalid candidates")
        if type(self.unreachable_approach_ids) is not tuple or any(type(i) is not int or i == 0 for i in self.unreachable_approach_ids):
            raise TypeError("Invalid unreachable IDs")
        if len(set(self.unreachable_approach_ids)) != len(self.unreachable_approach_ids):
            raise ValueError("Duplicate unreachable IDs")
        ids = tuple(c.approach_lanelet_id for c in self.candidates)
        if len(set(ids)) != len(ids) or set(ids).intersection(self.unreachable_approach_ids):
            raise ValueError("Inconsistent approach outcomes")
        if self.candidates and (self.start_match is None or any(c.route.lanelet_ids[0] != self.start_match.lanelet_id for c in self.candidates)):
            raise ValueError("Inconsistent route start")
        if self.candidates != tuple(sorted(self.candidates, key=_rank)):
            raise ValueError("Candidates must be ranked")
        if self.status is ModuleStatus.SUCCESS:
            if not self.candidates or self.error is not None:
                raise ValueError("SUCCESS requires candidates and no error")
        elif type(self.error) is not PlanningError:
            raise TypeError("Non-success requires PlanningError")


def _length(lanelet):
    points = tuple((float(p.x), float(p.y)) for p in lanelet.centerline)
    if len(points) < 2 or not all(math.isfinite(v) for p in points for v in p):
        raise ValueError("Invalid centerline")
    length = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(points, points[1:]))
    if not math.isfinite(length) or length <= 0:
        raise ValueError("Degenerate centerline")
    return length


class GlobalRouteSearch:
    """Search one shortest successor-only route per approach.

    Partial candidates on non-success are diagnostic only. Native calls
    are synchronous; budget checks cannot interrupt them internally.
    """

    def search(self, request: PlanningRequest, map_repository: MapRepository,
               budget: PlanningBudget) -> GlobalRouteSearchResult:
        if type(request) is not PlanningRequest:
            raise TypeError("request must be PlanningRequest")
        match = None
        candidates = []
        unreachable = []

        def result(status, code=None, message=""):
            error = None if code is None else PlanningError(code, ErrorScope.REQUEST, message, "global_route_search")
            return GlobalRouteSearchResult(status, match, tuple(sorted(candidates, key=_rank)), tuple(unreachable), error)

        def failure(code, message):
            return result(ModuleStatus.FAILURE, code, message)

        def interrupted():
            if budget.is_cancelled():
                return result(ModuleStatus.CANCELLED, PlanningErrorCode.REQUEST_CANCELLED, "Request cancelled")
            if budget.remaining_time_sec() <= 0:
                return result(ModuleStatus.TIMED_OUT, PlanningErrorCode.PLANNING_TIMEOUT, "Time budget exhausted")
            if budget.remaining_iterations() <= 0:
                return result(ModuleStatus.TIMED_OUT, PlanningErrorCode.ITERATION_LIMIT_EXCEEDED, "Iteration budget exhausted")
            if budget.is_exhausted():
                return result(ModuleStatus.TIMED_OUT, PlanningErrorCode.PLANNING_TIMEOUT, "Shared budget exhausted")
            return None

        stop = interrupted()
        if stop is not None:
            return stop
        if map_repository.get_map_context() != request.map_context:
            return failure(PlanningErrorCode.SNAPSHOT_MISMATCH, "Repository MapContext mismatch")
        try:
            match = StartLaneletMatcher().match(request, map_repository)
        except (ValueError, KeyError) as exc:
            return failure(PlanningErrorCode.INVALID_MAP, str(exc))
        stop = interrupted()
        if stop is not None:
            return stop
        if match is None:
            return failure(PlanningErrorCode.START_LANELET_NOT_FOUND, "No matching start lanelet")
        approaches = tuple(sorted(request.resolved_mission.approach_lanelet_ids))
        if not approaches:
            return failure(PlanningErrorCode.GOAL_LANELET_NOT_FOUND, "No approach lanelets")
        allowed = set(request.map_context.lanelet_ids)
        layer = map_repository.get_lanelet_map().laneletLayer
        graph = map_repository.get_routing_graph()
        for approach in approaches:
            stop = interrupted()
            if stop is not None:
                return stop
            try:
                start = layer[match.lanelet_id]
                goal = layer[approach]
                path = (start,) if approach == match.lanelet_id else graph.shortestPath(start, goal, 0, False)
                stop = interrupted()
                if stop is not None:
                    return stop
                if path is None:
                    unreachable.append(approach)
                    continue
                ids = tuple(int(l.id) for l in path)
                if not ids or ids[0] != match.lanelet_id or ids[-1] != approach or not set(ids) <= allowed:
                    raise ValueError("Native route endpoints or membership invalid")
                for a, b in zip(ids, ids[1:]):
                    if b not in {int(l.id) for l in graph.following(layer[a], False)}:
                        raise ValueError("Native route contains non-successor edge")
                lengths = tuple(_length(layer[i]) for i in ids)
                full = sum(lengths)
                s = match.longitudinal_s_m
                if not math.isfinite(s) or s < 0 or s > lengths[0] + 1e-9:
                    raise ValueError("Invalid start longitudinal distance")
                remaining = full - min(s, lengths[0])
                candidates.append(GlobalRouteCandidate(GlobalRoute(ids, full), approach, remaining))
            except (ValueError, KeyError, TypeError, RuntimeError) as exc:
                return failure(PlanningErrorCode.MODULE_CONTRACT_VIOLATION, str(exc) or type(exc).__name__)
        stop = interrupted()
        if stop is not None:
            return stop
        if not candidates:
            return failure(PlanningErrorCode.GLOBAL_ROUTE_NOT_FOUND, "No reachable approach lanelets")
        return result(ModuleStatus.SUCCESS)
