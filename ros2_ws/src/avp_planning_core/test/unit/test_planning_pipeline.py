"""Persistent PlanningPipeline interface contracts."""

import inspect

import pytest

from avp_planning_core.map.map_repository import MapRepository
from avp_planning_core.models.planning_result import PlanningResult
from avp_planning_core.planning.budget import PlanningBudget

from avp_planning_core.planning.planning_pipeline import (
    PlanningPipeline,
)


def test_pipeline_cannot_be_instantiated():

    with pytest.raises(TypeError):
        PlanningPipeline()


def test_pipeline_signature():

    assert tuple(
        inspect.signature(
            PlanningPipeline.plan
        ).parameters
    ) == (
        "self",
        "request",
        "map_repository",
        "budget",
    )


def test_pipeline_deferred_annotations():

    assert inspect.get_annotations(
        PlanningPipeline.plan,
        eval_str=False,
    ) == {
        "request": "PlanningRequest",
        "map_repository": "MapRepository",
        "budget": "PlanningBudget",
        "return": "PlanningResult",
    }


def test_pipeline_existing_type_bindings():

    namespace = PlanningPipeline.plan.__globals__

    assert namespace["MapRepository"] is MapRepository
    assert namespace["PlanningBudget"] is PlanningBudget
    assert namespace["PlanningResult"] is PlanningResult


def test_pipeline_has_no_request_placeholder():

    from avp_planning_core.models.planning_request import PlanningRequest

    assert (
        PlanningPipeline.plan.__globals__["PlanningRequest"]
        is PlanningRequest
    )
