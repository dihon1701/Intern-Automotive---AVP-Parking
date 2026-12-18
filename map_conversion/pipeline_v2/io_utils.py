import json
import os
from pathlib import Path


def read_json(path):
    """Read a UTF-8 JSON file."""
    path = Path(path).expanduser()

    with path.open("r", encoding="utf-8") as file:
        return json.load(file)


def write_json_atomic(path, data):
    """
    Write JSON atomically.

    The temporary file is created in the destination directory so
    os.replace() operates on the same filesystem.
    """
    path = Path(path).expanduser()

    if not path.parent.is_dir():
        raise FileNotFoundError(
            f"Output directory does not exist: {path.parent}"
        )

    temp_path = path.with_name(path.name + ".tmp")

    try:
        with temp_path.open("w", encoding="utf-8") as file:
            json.dump(
                data,
                file,
                indent=2,
                ensure_ascii=False,
                allow_nan=False,
            )

        os.replace(temp_path, path)

    except Exception:
        if temp_path.exists():
            temp_path.unlink()
        raise
