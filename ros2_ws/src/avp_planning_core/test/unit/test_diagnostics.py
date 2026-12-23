"""Focused diagnostics model tests."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import ModuleStatus

from avp_planning_core.models.diagnostics import (
    ModuleDiagnostic,
    CandidateDiagnostic,
    PlanningDiagnostics,
)


@pytest.fixture
def module():

    return ModuleDiagnostic(
        module_name="parking_planner",
        status=ModuleStatus.SUCCESS,
        elapsed_sec=0.25,
        candidate_id="candidate_003",
    )


@pytest.fixture
def candidate():

    return CandidateDiagnostic(
        candidate_id="candidate_001",
        status=ModuleStatus.FAILURE,
        failed_module="parking_planner",
        reason="No feasible path",
    )


def test_module_diagnostic(module):

    assert module.module_name == "parking_planner"
    assert module.status is ModuleStatus.SUCCESS
    assert module.elapsed_sec == 0.25
    assert module.candidate_id == "candidate_003"


@pytest.mark.parametrize("status", list(ModuleStatus))
def test_module_statuses(module, status):

    assert replace(module, status=status).status is status


@pytest.mark.parametrize(
    "field,value",
    [
        ("module_name", ""),
        ("module_name", "   "),
        ("candidate_id", ""),
        ("elapsed_sec", -0.1),
        ("elapsed_sec", float("inf")),
        ("elapsed_sec", float("nan")),
    ],
)
def test_invalid_module_values(module, field, value):

    with pytest.raises(ValueError):
        replace(module, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("module_name", None),
        ("status", 1),
        ("elapsed_sec", True),
        ("elapsed_sec", "0.25"),
        ("candidate_id", 3),
        ("reason", None),
    ],
)
def test_invalid_module_types(module, field, value):

    with pytest.raises(TypeError):
        replace(module, **{field: value})


def test_elapsed_time_normalized(module):

    result = replace(module, elapsed_sec=1)

    assert type(result.elapsed_sec) is float


def test_candidate_failure(candidate):

    assert candidate.status is ModuleStatus.FAILURE
    assert candidate.failed_module == "parking_planner"
    assert candidate.reason == "No feasible path"


def test_candidate_success():

    result = CandidateDiagnostic(
        candidate_id="candidate_003",
        status=ModuleStatus.SUCCESS,
    )

    assert result.failed_module is None


def test_success_cannot_have_failed_module(candidate):

    with pytest.raises(ValueError):
        replace(candidate, status=ModuleStatus.SUCCESS)


@pytest.mark.parametrize(
    "field,value",
    [
        ("candidate_id", ""),
        ("failed_module", "   "),
    ],
)
def test_invalid_candidate_values(candidate, field, value):

    with pytest.raises(ValueError):
        replace(candidate, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("candidate_id", 1),
        ("status", 2),
        ("failed_module", 1),
        ("reason", None),
    ],
)
def test_invalid_candidate_types(candidate, field, value):

    with pytest.raises(TypeError):
        replace(candidate, **{field: value})


def test_empty_diagnostics():

    result = PlanningDiagnostics(
        module_results=(),
        candidate_results=(),
    )

    assert result.failure_reason == ""
    assert result.terminal_error is None


def test_candidate_failure_then_success(module, candidate):

    success = CandidateDiagnostic(
        candidate_id="candidate_003",
        status=ModuleStatus.SUCCESS,
    )

    result = PlanningDiagnostics(
        module_results=(module,),
        candidate_results=(candidate, success),
    )

    assert result.candidate_results[0] == candidate
    assert result.candidate_results[1] == success
    assert result.failure_reason == ""


@pytest.mark.parametrize(
    "field,value",
    [
        ("module_results", []),
        ("candidate_results", []),
        ("module_results", ("invalid",)),
        ("candidate_results", ("invalid",)),
        ("failure_reason", None),
        ("terminal_error", "invalid"),
    ],
)
def test_invalid_diagnostics_types(field, value):

    result = PlanningDiagnostics(
        module_results=(),
        candidate_results=(),
    )

    with pytest.raises(TypeError):
        replace(result, **{field: value})


def test_module_immutable(module):

    with pytest.raises(FrozenInstanceError):
        module.elapsed_sec = 1.0


def test_candidate_immutable(candidate):

    with pytest.raises(FrozenInstanceError):
        candidate.reason = "changed"


def test_diagnostics_immutable():

    result = PlanningDiagnostics((), ())

    with pytest.raises(FrozenInstanceError):
        result.failure_reason = "changed"
