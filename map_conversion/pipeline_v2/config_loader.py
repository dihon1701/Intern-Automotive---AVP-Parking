import json
import math
from pathlib import Path


SUPPORTED_SCHEMA_VERSION = 1


class ConfigError(ValueError):
    """Raised when pipeline configuration is invalid."""


def _require(condition, message):
    if not condition:
        raise ConfigError(message)


def load_config(config_path):
    """
    Load and validate a pipeline JSON configuration.

    Returns:
        dict: Validated configuration with normalized runtime paths.
    """
    path = Path(config_path).expanduser().resolve()

    _require(path.is_file(), f"Configuration file not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as file:
            data = json.load(file)
    except json.JSONDecodeError as exc:
        raise ConfigError(
            f"Invalid JSON at line {exc.lineno}, column {exc.colno}: "
            f"{exc.msg}"
        ) from exc

    _require(isinstance(data, dict), "Root must be a JSON object")

    # Schema version
    version = data.get("schema_version")
    _require(
        type(version) is int,
        "schema_version must be an integer",
    )
    _require(
        version == SUPPORTED_SCHEMA_VERSION,
        f"Unsupported schema_version: {version}",
    )

    # Required sections
    for section in ("map", "geometry", "runtime"):
        _require(
            isinstance(data.get(section), dict),
            f"'{section}' must be a JSON object",
        )

    # Map configuration
    map_config = data["map"]

    _require(
        map_config.get("type") == "pg_map_file",
        "map.type must be 'pg_map_file'",
    )

    blocks = map_config.get("config")
    _require(
        isinstance(blocks, list) and len(blocks) > 0,
        "map.config must be a non-empty list",
    )

    for index, block in enumerate(blocks):
        _require(
            isinstance(block, dict),
            f"map.config[{index}] must be an object",
        )
        _require(
            isinstance(block.get("id"), str)
            and bool(block["id"]),
            f"map.config[{index}].id must be a non-empty string",
        )

    for key in ("lane_width", "lane_num", "exit_length"):
        value = map_config.get(key)
        _require(
            type(value) in (int, float) and math.isfinite(value) and value > 0,
            f"map.{key} must be a positive number",
        )

    start_position = map_config.get("start_position")
    _require(
        isinstance(start_position, list)
        and len(start_position) == 2
        and all(
            type(v) in (int, float) and math.isfinite(v)
            for v in start_position
        ),
        "map.start_position must contain two numbers",
    )

    # Geometry configuration
    interval = data["geometry"].get("sampling_interval")
    _require(
        type(interval) in (int, float)
        and math.isfinite(interval)
        and interval > 0,
        "geometry.sampling_interval must be a positive number",
    )

    # Runtime paths
    runtime = data["runtime"]

    for key in ("metadrive_repo", "metadrive_venv", "ros_setup"):
        value = runtime.get(key)
        _require(
            isinstance(value, str) and bool(value.strip()),
            f"runtime.{key} must be a non-empty string",
        )
        runtime[key] = str(Path(value).expanduser().resolve())

    return data
