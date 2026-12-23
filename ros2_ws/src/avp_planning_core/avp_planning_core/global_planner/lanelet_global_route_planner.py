"""Candidate-aware adapter for the existing GlobalRoutePlanner protocol."""
from dataclasses import dataclass
from .global_route_search import GlobalRouteSearch
from .global_route_planner import GlobalPlanningResult
from .reference_path_generator import ReferencePathGenerator
from ..models.enums import ModuleStatus


@dataclass(frozen=True, slots=True)
class ReferencePlanningResult:
    status: ModuleStatus
    candidates: tuple[GlobalPlanningResult, ...]
    reason: str = ""


class _Interrupted(Exception):
    def __init__(self,status,reason):
        self.status = status
        super().__init__(reason)


class LaneletGlobalRoutePlanner:
    def __init__(self, sampling_interval_m=0.25):
        self._search = GlobalRouteSearch()
        self._generator = ReferencePathGenerator(sampling_interval_m)

    def plan_candidates(self, request, map_repository, budget):
        def check():
            if budget.is_cancelled():
                raise _Interrupted(ModuleStatus.CANCELLED,"Request cancelled")
            if budget.remaining_time_sec() <= 0 or budget.remaining_iterations() <= 0 or budget.is_exhausted():
                raise _Interrupted(ModuleStatus.TIMED_OUT,"Shared planning budget exhausted")
        results = []
        try:
            check()
            search = self._search.search(request,map_repository,budget)
            if search.status is not ModuleStatus.SUCCESS:
                return ReferencePlanningResult(search.status,(),search.error.message)
            for candidate in search.candidates:
                check()
                path = self._generator.generate(candidate,search.start_match,map_repository,check)
                results.append(GlobalPlanningResult(route=candidate.route,reference_path=path,status=ModuleStatus.SUCCESS,reason=""))
            check()
            return ReferencePlanningResult(ModuleStatus.SUCCESS,tuple(results))
        except _Interrupted as exc:
            return ReferencePlanningResult(exc.status,(),str(exc))
        except (ValueError,TypeError,KeyError,RuntimeError) as exc:
            return ReferencePlanningResult(ModuleStatus.FAILURE,(),str(exc) or type(exc).__name__)

    def plan(self, request, map_repository, budget):
        result = self.plan_candidates(request,map_repository,budget)
        if result.status is ModuleStatus.SUCCESS:
            return result.candidates[0]
        return GlobalPlanningResult(route=None,reference_path=None,status=result.status,reason=result.reason)
