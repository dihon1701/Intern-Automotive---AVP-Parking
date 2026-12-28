"""Manage interactive AVP scenario inputs without ROS."""

import math
import tempfile
from pathlib import Path

import yaml

from ..config.scenario_loader import load_scenario
from ..models.geometry import Pose2D
from ..models.enums import ParkingMode
from ..models.scenario import ParkedVehicleSpec


class RuntimeScenarioManager:
    """Manage scenario revisions and immutable scenario snapshots.

    This class does not execute planning or vehicle playback.
    The caller must invalidate old paths when revision changes.
    """

    def __init__(
        self,
        *,
        default_scenario_path,
        parking_ids,
        default_start_pose,
        default_target_parking_id,
    ):
        self._default_path = Path(default_scenario_path)

        self._default_scenario = load_scenario(
            self._default_path
        )

        self._default_yaml = yaml.safe_load(
            self._default_path.read_bytes()
        )

        self._parking_ids = frozenset(parking_ids)

        if type(default_start_pose) is not Pose2D:
            raise TypeError("Expected Pose2D")

        self._default_start_pose = default_start_pose

        self._default_target = default_target_parking_id

        # Preserve the original forward-parking default.
        self._default_parking_mode = ParkingMode.FORWARD

        self._default_parked = {
            spec.parking_id: spec
            for spec in self._default_scenario.parked_vehicles
        }

        for parking_id in self._default_parked:
            self._validate_parking_id(parking_id)

        self._validate_parking_id(self._default_target)

        if self._default_target in self._default_parked:
            raise ValueError("Default target is occupied")

        self._start_pose = self._default_start_pose
        self._target = self._default_target
        self._parked = dict(self._default_parked)

        self._parking_mode = self._default_parking_mode

        self._revision = 0

    @property
    def revision(self):
        return self._revision

    @property
    def start_pose(self):
        return self._start_pose

    @property
    def target_parking_id(self):
        return self._target

    @property
    def parking_mode(self):
        """Requested parking mode of the ego vehicle."""
        return self._parking_mode

    @property
    def occupied_parking_ids(self):
        return tuple(sorted(self._parked))

    @property
    def parked_vehicles(self):
        return tuple(self._parked.values())

    def _validate_parking_id(self, parking_id):
        if parking_id not in self._parking_ids:
            raise ValueError(
                f"Unknown parking ID: {parking_id}"
            )

    def set_start_pose(self, x, y, yaw_rad):
        values = tuple(
            float(v) for v in (x, y, yaw_rad)
        )

        if not all(math.isfinite(v) for v in values):
            raise ValueError("Start pose must be finite")

        pose = Pose2D(
            values[0],
            values[1],
            math.remainder(values[2], math.tau),
        )

        if pose == self._start_pose:
            return False

        self._start_pose = pose
        self._revision += 1

        return True

    def set_target_parking(self, parking_id):
        self._validate_parking_id(parking_id)

        if parking_id in self._parked:
            raise ValueError(
                f"Target parking is occupied: {parking_id}"
            )

        if parking_id == self._target:
            return False

        self._target = parking_id
        self._revision += 1

        return True

    def set_parking_mode(self, parking_mode):
        """Change the ego mission parking mode.

        Changing mode invalidates earlier planning snapshots.
        Parked obstacle vehicle orientations remain independent.
        """

        if type(parking_mode) is not ParkingMode:
            raise TypeError("Expected ParkingMode")

        if parking_mode is self._parking_mode:
            return False

        self._parking_mode = parking_mode
        self._revision += 1

        return True

    def set_parking_occupied(
        self,
        parking_id,
        occupied,
        parking_mode=ParkingMode.FORWARD,
    ):
        self._validate_parking_id(parking_id)

        if type(occupied) is not bool:
            raise TypeError("occupied must be bool")

        if type(parking_mode) is not ParkingMode:
            raise TypeError("Expected ParkingMode")

        if occupied and parking_id == self._target:
            raise ValueError(
                "Cannot occupy the current target"
            )

        if occupied:
            previous = self._parked.get(parking_id)

            if previous is not None:
                return False

            # Restore original obstacle identity and mode
            # for a parking area in the default scenario.
            spec = self._default_parked.get(parking_id)

            if spec is None:
                used_ids = {
                    item.obstacle_id
                    for item in self._parked.values()
                }

                used_ids.update(
                    item.obstacle_id
                    for item in
                    self._default_scenario.fixed_obstacles
                )

                used_ids.update(
                    item.obstacle_id
                    for item in
                    self._default_parked.values()
                )

                obstacle_id = f"runtime_parked_{parking_id}"

                while obstacle_id in used_ids:
                    obstacle_id += "_"

                spec = ParkedVehicleSpec(
                    obstacle_id=obstacle_id,
                    parking_id=parking_id,
                    parking_mode=parking_mode,
                )

            self._parked[parking_id] = spec

        else:
            if parking_id not in self._parked:
                return False

            del self._parked[parking_id]

        self._revision += 1

        return True

    def reset_scenario(self):
        self._start_pose = self._default_start_pose
        self._target = self._default_target
        self._parked = dict(self._default_parked)

        self._parking_mode = self._default_parking_mode

        # Never reuse an earlier revision after reset.
        self._revision += 1

    def build_scenario_config(self):
        """Create a scenario using the existing strict YAML loader."""

        if self._parked == self._default_parked:
            return self._default_scenario

        data = {
            "scenario_id": (
                self._default_scenario.scenario_id
                + "_runtime"
            ),
            "map_id": self._default_scenario.map_id,
            "parked_vehicles": [
                {
                    "obstacle_id": spec.obstacle_id,
                    "parking_id": spec.parking_id,
                    "parking_mode": spec.parking_mode.name,
                }
                for spec in sorted(
                    self._parked.values(),
                    key=lambda item: item.parking_id,
                )
            ],
            "fixed_obstacles": self._default_yaml[
                "fixed_obstacles"
            ],
        }

        raw = yaml.safe_dump(
            data,
            sort_keys=False,
        ).encode("utf-8")

        # Use the existing loader to compute the fingerprint
        # from the exact scenario bytes.
        with tempfile.TemporaryDirectory(
            prefix="avp_runtime_scenario_"
        ) as directory:
            path = Path(directory) / "scenario.yaml"
            path.write_bytes(raw)

            return load_scenario(path)
