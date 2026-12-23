"""Focused tests for planning request identity."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.planning_request import (
    RequestContext,
)


@pytest.fixture
def context():

    return RequestContext(
        request_id="parking_001",
        map_sha256="a" * 64,
        scenario_sha256="b" * 64,
        config_sha256="c" * 64,
        created_at_ns=2000000000,
    )


def test_request_context(context):

    assert context.request_id == "parking_001"
    assert context.map_sha256 == "a" * 64
    assert context.scenario_sha256 == "b" * 64
    assert context.config_sha256 == "c" * 64
    assert context.created_at_ns == 2000000000


@pytest.mark.parametrize(
    "field",
    [
        "map_sha256",
        "scenario_sha256",
        "config_sha256",
    ],
)
def test_fingerprint_change(context, field):

    updated = replace(
        context,
        **{field: "d" * 64},
    )

    assert updated != context
    assert getattr(updated, field) == "d" * 64


@pytest.mark.parametrize(
    "field,value",
    [
        ("request_id", ""),
        ("request_id", "   "),
        ("map_sha256", "a" * 63),
        ("scenario_sha256", "b" * 65),
        ("config_sha256", "C" * 64),
        ("config_sha256", "z" * 64),
        ("created_at_ns", -1),
    ],
)
def test_invalid_context_values(
    context, field, value
):

    with pytest.raises(ValueError):
        replace(context, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("request_id", 1),
        ("map_sha256", None),
        ("scenario_sha256", 123),
        ("config_sha256", b"a" * 64),
        ("created_at_ns", True),
        ("created_at_ns", 1.5),
    ],
)
def test_invalid_context_types(
    context, field, value
):

    with pytest.raises(TypeError):
        replace(context, **{field: value})


def test_context_immutable(context):

    with pytest.raises(FrozenInstanceError):
        context.request_id = "parking_002"
