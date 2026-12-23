"""Persistent regression tests for structured planning errors."""

from dataclasses import FrozenInstanceError, fields, is_dataclass

import pytest

from avp_planning_core.models.enums import (
    ErrorScope,
    MovementDirection,
    PlanningErrorCode,
)
from avp_planning_core.models.errors import PlanningError


def make_error(**overrides):
    values = {
        "code": PlanningErrorCode.INVALID_REQUEST,
        "scope": ErrorScope.REQUEST,
        "message": "Invalid planning request.",
    }

    values.update(overrides)

    return PlanningError(**values)


def test_valid_error_construction():
    error = make_error()

    assert error.code is PlanningErrorCode.INVALID_REQUEST
    assert error.scope is ErrorScope.REQUEST
    assert error.message == "Invalid planning request."


def test_optional_fields_default_to_none():
    error = make_error()

    assert error.module_name is None
    assert error.candidate_id is None


def test_valid_optional_fields():
    error = make_error(
        module_name="parking_planner",
        candidate_id="candidate_001",
    )

    assert error.module_name == "parking_planner"
    assert error.candidate_id == "candidate_001"


@pytest.mark.parametrize(
    "field_name",
    ("code", "scope", "message"),
)
def test_required_fields_cannot_be_omitted(field_name):
    values = {
        "code": PlanningErrorCode.INVALID_REQUEST,
        "scope": ErrorScope.REQUEST,
        "message": "Invalid request.",
    }

    del values[field_name]

    with pytest.raises(TypeError):
        PlanningError(**values)


@pytest.mark.parametrize(
    "invalid_code",
    (
        100,
        "INVALID_REQUEST",
        "100",
        None,
        True,
        ErrorScope.REQUEST,
        MovementDirection.FORWARD,
    ),
)
def test_invalid_code_type(invalid_code):
    with pytest.raises(TypeError, match="code"):
        make_error(code=invalid_code)


@pytest.mark.parametrize(
    "invalid_scope",
    (
        3,
        "REQUEST",
        "3",
        None,
        True,
        PlanningErrorCode.NONE,
        MovementDirection.FORWARD,
    ),
)
def test_invalid_scope_type(invalid_scope):
    with pytest.raises(TypeError, match="scope"):
        make_error(scope=invalid_scope)


def test_none_error_code_is_rejected():
    with pytest.raises(ValueError, match="NONE"):
        make_error(code=PlanningErrorCode.NONE)


@pytest.mark.parametrize(
    "invalid_message",
    (None, 123, True, [], {}),
)
def test_invalid_message_type(invalid_message):
    with pytest.raises(TypeError, match="message"):
        make_error(message=invalid_message)


@pytest.mark.parametrize(
    "invalid_message",
    ("", " ", "\t", "\n", " \t\n "),
)
def test_empty_or_whitespace_message(invalid_message):
    with pytest.raises(ValueError, match="message"):
        make_error(message=invalid_message)


@pytest.mark.parametrize(
    "field_name",
    ("module_name", "candidate_id"),
)
@pytest.mark.parametrize(
    "invalid_value",
    (123, True, [], {}),
)
def test_invalid_optional_field_type(
    field_name,
    invalid_value,
):
    with pytest.raises(TypeError, match=field_name):
        make_error(**{field_name: invalid_value})


@pytest.mark.parametrize(
    "field_name",
    ("module_name", "candidate_id"),
)
@pytest.mark.parametrize(
    "invalid_value",
    ("", " ", "\t", "\n"),
)
def test_empty_optional_field(
    field_name,
    invalid_value,
):
    with pytest.raises(ValueError, match=field_name):
        make_error(**{field_name: invalid_value})


@pytest.mark.parametrize(
    "field_name",
    ("message", "module_name", "candidate_id"),
)
def test_field_content_is_preserved(field_name):
    original = "  original content  "

    error = make_error(**{field_name: original})

    assert getattr(error, field_name) == original


@pytest.mark.parametrize(
    "field_name,new_value",
    (
        ("code", PlanningErrorCode.INVALID_MAP),
        ("scope", ErrorScope.CANDIDATE),
        ("message", "Changed message"),
        ("module_name", "changed_module"),
        ("candidate_id", "changed_candidate"),
    ),
)
def test_error_fields_are_immutable(
    field_name,
    new_value,
):
    error = make_error()

    with pytest.raises(FrozenInstanceError):
        setattr(error, field_name, new_value)


def test_error_is_frozen_dataclass():
    assert is_dataclass(PlanningError)
    assert PlanningError.__dataclass_params__.frozen


def test_error_has_exact_fields():
    assert tuple(
        field.name
        for field in fields(PlanningError)
    ) == (
        "code",
        "scope",
        "message",
        "module_name",
        "candidate_id",
    )


def test_error_uses_slots():
    error = make_error()

    assert not hasattr(error, "__dict__")

    assert set(PlanningError.__slots__) == {
        "code",
        "scope",
        "message",
        "module_name",
        "candidate_id",
    }


def test_error_rejects_new_attributes():
    error = make_error()

    with pytest.raises((AttributeError, TypeError)):
        error.unexpected_attribute = "not allowed"


@pytest.mark.parametrize(
    "scope",
    (
        ErrorScope.SEARCH_BRANCH,
        ErrorScope.CANDIDATE,
        ErrorScope.REQUEST,
    ),
)
def test_error_scope_is_context_dependent(scope):
    error = make_error(
        code=PlanningErrorCode.PATH_COLLISION,
        scope=scope,
    )

    assert error.code is PlanningErrorCode.PATH_COLLISION
    assert error.scope is scope


@pytest.mark.parametrize(
    "code",
    tuple(
        member
        for member in PlanningErrorCode
        if member is not PlanningErrorCode.NONE
    ),
    ids=lambda member: member.name,
)
def test_each_non_none_error_code_is_representable(code):
    error = make_error(code=code)

    assert error.code is code


def test_error_is_data_not_exception():
    assert not issubclass(PlanningError, BaseException)
