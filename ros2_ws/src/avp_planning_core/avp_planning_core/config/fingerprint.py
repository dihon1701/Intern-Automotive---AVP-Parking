"""Deterministic configuration fingerprints for AVP planning."""

import hashlib
import json

from dataclasses import fields
from enum import Enum

from .configuration import (
    PlanningConfiguration,
    EvaluationConfig,
)


FINGERPRINT_SCHEMA_VERSION = 1


def _model_payload(model) -> dict:
    """Serialize declared configuration fields only."""

    payload = {}

    for field in fields(model):

        if not field.init:
            continue

        value = getattr(model, field.name)

        if isinstance(value, Enum):
            value = value.name

        payload[field.name] = value

    return payload


def _canonical_json(payload: dict) -> str:
    """Produce deterministic JSON for normalized configuration."""

    return json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=True,
        allow_nan=False,
    )


def _sha256(payload: dict) -> str:

    canonical = _canonical_json(payload)

    return hashlib.sha256(
        canonical.encode("utf-8")
    ).hexdigest()


def planning_config_sha256(
    config: PlanningConfiguration,
) -> str:
    """Fingerprint the five planning configuration groups."""

    if type(config) is not PlanningConfiguration:

        raise TypeError(
            "config must be PlanningConfiguration"
        )

    vehicle = _model_payload(
        config.vehicle_params
    )

    vehicle["reference_point"] = (
        "rear_axle_center"
    )

    payload = {
        "schema_version": FINGERPRINT_SCHEMA_VERSION,
        "configuration_type": "planning",
        "vehicle_params": vehicle,
        "constraints": _model_payload(
            config.constraints
        ),
        "hybrid_astar": _model_payload(
            config.hybrid_astar
        ),
        "validation": _model_payload(
            config.validation
        ),
        "mission_execution": _model_payload(
            config.mission_execution
        ),
    }

    return _sha256(payload)


def evaluation_config_sha256(
    config: EvaluationConfig,
) -> str:
    """Fingerprint evaluation settings independently."""

    if type(config) is not EvaluationConfig:

        raise TypeError(
            "config must be EvaluationConfig"
        )

    payload = {
        "schema_version": FINGERPRINT_SCHEMA_VERSION,
        "configuration_type": "evaluation",
        "evaluation": _model_payload(config),
    }

    return _sha256(payload)
