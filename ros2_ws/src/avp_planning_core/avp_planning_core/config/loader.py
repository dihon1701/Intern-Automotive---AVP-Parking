"""Strict YAML configuration loading for AVP planning."""

from dataclasses import fields
from pathlib import Path

import yaml

from ..models.enums import MotionPolicy
from ..models.vehicle import VehicleParameters

from .configuration import (
    PlanningConstraints,
    HybridAStarConfig,
    ValidationConfig,
    MissionExecutionConfig,
    EvaluationConfig,
    PlanningConfiguration,
)


# ==================================================
# Configuration loading error
# ==================================================

class ConfigurationLoadError(ValueError):
    """Raised when configuration cannot be loaded."""


# ==================================================
# Strict Safe YAML Loader
# ==================================================

class _StrictSafeLoader(yaml.SafeLoader):
    """Safe YAML loader rejecting duplicate mapping keys."""


def _construct_mapping(loader, node):

    if not isinstance(node, yaml.MappingNode):

        raise yaml.constructor.ConstructorError(
            None,
            None,
            "Expected a mapping node",
            node.start_mark,
        )

    mapping = {}

    for key_node, value_node in node.value:

        key = loader.construct_object(
            key_node,
            deep=True,
        )

        if type(key) is not str:

            raise yaml.constructor.ConstructorError(
                "While constructing a mapping",
                node.start_mark,
                "Mapping keys must be strings",
                key_node.start_mark,
            )

        if key in mapping:

            raise yaml.constructor.ConstructorError(
                "While constructing a mapping",
                node.start_mark,
                f"Duplicate key: {key!r}",
                key_node.start_mark,
            )

        mapping[key] = loader.construct_object(
            value_node,
            deep=True,
        )

    return mapping


_StrictSafeLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG,
    _construct_mapping,
)


# ==================================================
# YAML reading and schema validation
# ==================================================

def _read_yaml(path: Path) -> dict:

    try:

        with path.open(
            "r",
            encoding="utf-8",
        ) as stream:

            data = yaml.load(
                stream,
                Loader=_StrictSafeLoader,
            )

    except (
        OSError,
        UnicodeError,
        yaml.YAMLError,
    ) as exc:

        raise ConfigurationLoadError(
            f"{path}: {exc}"
        ) from exc

    if type(data) is not dict:

        raise ConfigurationLoadError(
            f"{path}: YAML root must be a mapping"
        )

    return data


def _validate_schema(
    path: Path,
    data: dict,
    expected_fields: set[str],
) -> None:

    actual_fields = set(data)

    missing = expected_fields - actual_fields

    unknown = actual_fields - expected_fields

    errors = []

    if missing:

        errors.append(
            "Missing fields: "
            + ", ".join(sorted(missing))
        )

    if unknown:

        errors.append(
            "Unknown fields: "
            + ", ".join(sorted(unknown))
        )

    if errors:

        raise ConfigurationLoadError(
            f"{path}: " + "; ".join(errors)
        )


def _model_fields(model_type) -> set[str]:

    return {
        field.name
        for field in fields(model_type)
        if field.init
    }


def _construct_model(
    path: Path,
    model_type,
    data: dict,
):

    try:

        return model_type(**data)

    except (TypeError, ValueError) as exc:

        raise ConfigurationLoadError(
            f"{path}: {exc}"
        ) from exc


def _load_model(path, model_type):

    path = Path(path)

    data = _read_yaml(path)

    _validate_schema(
        path,
        data,
        _model_fields(model_type),
    )

    return _construct_model(
        path,
        model_type,
        data,
    )


# ==================================================
# Vehicle parameters
# ==================================================

def load_vehicle_parameters(
    path: str | Path,
) -> VehicleParameters:

    path = Path(path)

    data = _read_yaml(path)

    expected_fields = (
        _model_fields(VehicleParameters)
        | {"reference_point"}
    )

    _validate_schema(
        path,
        data,
        expected_fields,
    )

    reference_point = data.pop(
        "reference_point"
    )

    if (
        type(reference_point) is not str
        or reference_point != "rear_axle_center"
    ):

        raise ConfigurationLoadError(
            f"{path}: reference_point must be "
            "'rear_axle_center'"
        )

    return _construct_model(
        path,
        VehicleParameters,
        data,
    )


# ==================================================
# Planning constraints
# ==================================================

def load_planning_constraints(
    path: str | Path,
) -> PlanningConstraints:

    path = Path(path)

    data = _read_yaml(path)

    _validate_schema(
        path,
        data,
        _model_fields(PlanningConstraints),
    )

    policy = data["motion_policy"]

    if type(policy) is not str:

        raise ConfigurationLoadError(
            f"{path}: motion_policy must be "
            "a MotionPolicy name"
        )

    try:

        data["motion_policy"] = MotionPolicy[policy]

    except KeyError as exc:

        allowed = ", ".join(
            item.name
            for item in MotionPolicy
        )

        raise ConfigurationLoadError(
            f"{path}: Invalid motion_policy "
            f"{policy!r}; expected one of: "
            f"{allowed}"
        ) from exc

    return _construct_model(
        path,
        PlanningConstraints,
        data,
    )


# ==================================================
# Hybrid A* configuration
# ==================================================

def load_hybrid_astar_config(
    path: str | Path,
) -> HybridAStarConfig:

    return _load_model(
        path,
        HybridAStarConfig,
    )


# ==================================================
# Validation configuration
# ==================================================

def load_validation_config(
    path: str | Path,
) -> ValidationConfig:

    return _load_model(
        path,
        ValidationConfig,
    )


# ==================================================
# Mission execution configuration
# ==================================================

def load_mission_execution_config(
    path: str | Path,
) -> MissionExecutionConfig:

    return _load_model(
        path,
        MissionExecutionConfig,
    )


# ==================================================
# Independent evaluation configuration
# ==================================================

def load_evaluation_config(
    path: str | Path,
) -> EvaluationConfig:

    return _load_model(
        path,
        EvaluationConfig,
    )


# ==================================================
# Planning configuration aggregate
# ==================================================

def load_planning_configuration(
    config_directory: str | Path,
) -> PlanningConfiguration:

    directory = Path(config_directory)

    vehicle_params = load_vehicle_parameters(
        directory / "vehicle_params.yaml"
    )

    constraints = load_planning_constraints(
        directory / "planning_constraints.yaml"
    )

    hybrid_astar = load_hybrid_astar_config(
        directory / "hybrid_astar.yaml"
    )

    validation = load_validation_config(
        directory / "validation.yaml"
    )

    mission_execution = load_mission_execution_config(
        directory / "mission_execution.yaml"
    )

    try:

        return PlanningConfiguration(
            vehicle_params=vehicle_params,
            constraints=constraints,
            hybrid_astar=hybrid_astar,
            validation=validation,
            mission_execution=mission_execution,
        )

    except (TypeError, ValueError) as exc:

        raise ConfigurationLoadError(
            f"{directory}: Cross-configuration "
            f"validation failed: {exc}"
        ) from exc
