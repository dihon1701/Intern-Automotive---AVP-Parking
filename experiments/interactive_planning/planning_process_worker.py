"""Independent process for interactive AVP planning."""

import time

from runtime_request_demo import create_runtime

from avp_planning_core.models.enums import ParkingMode

from avp_planning_core.scenario.runtime_drop_off import (
    validate_drop_off,
)

from avp_planning_core.collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from avp_planning_core.planning.runtime_planning_pipeline import (
    RuntimePlanningPipeline,
)


_manager = None
_builder = None
_pipeline = None


def initialize_worker():

    global _manager, _builder, _pipeline

    _manager, _builder = create_runtime(interactive=True)

    _pipeline = RuntimePlanningPipeline(
        _builder.repository
    )


def warmup():

    return True


def serialize_path(path):

    if path is None:
        return None

    return [
        {
            "x": p.pose.x,
            "y": p.pose.y,
            "yaw": p.pose.yaw,
            "direction": p.direction.name,
            "curvature": p.curvature,
            "distance": p.accumulated_distance_m,
        }
        for p in path.points
    ]


def plan_scenario(data, enable_smoothing, started):

    try:

        mode_name = data.get("parking_mode", "FORWARD")

        if (
            type(mode_name) is not str
            or mode_name not in ("FORWARD", "REVERSE")
        ):
            raise ValueError("Invalid parking mode")

        parking_mode = ParkingMode[mode_name]

        _manager.reset_scenario()
        _manager.set_parking_mode(parking_mode)

        target = data["target"]
        occupied = set(data["occupied"])

        # Free the requested target before selecting it.
        if target in _manager.occupied_parking_ids:
            _manager.set_parking_occupied(target, False)

        _manager.set_target_parking(target)

        for parking_id in tuple(
            _manager.occupied_parking_ids
        ):

            if parking_id not in occupied:

                _manager.set_parking_occupied(
                    parking_id,
                    False,
                )

        for parking_id in sorted(occupied):

            if parking_id not in (
                _manager.occupied_parking_ids
            ):

                _manager.set_parking_occupied(
                    parking_id,
                    True,
                )

        _manager.set_start_pose(
            data["x"],
            data["y"],
            data["yaw"],
        )

        snapshot = _builder.build(
            _manager,
            timestamp_ns=data["timestamp_ns"],
        )

        # AVP may start only inside an authorized drop-off.
        entry_checker = ContinuousCollisionChecker(
            snapshot.request
        )

        validate_drop_off(
            _builder.repository,
            entry_checker,
            snapshot.request,
        )

        baseline, smoothing = (
            _pipeline.plan_with_smoothing(
                snapshot,
                started=started,
                enable_smoothing=enable_smoothing,
            )
        )

        if (
            baseline.parking_mode is not parking_mode
            or baseline.revision != snapshot.revision
            or baseline.request_id != snapshot.request.context.request_id
        ):
            raise ValueError("Worker planning result identity mismatch")

        result = {
            "revision": data["revision"],
            "parking_mode": baseline.parking_mode.name,
            "parent_request_id": data.get("parent_request_id"),
            "status": baseline.status,
            "reason": baseline.reason,
            "elapsed_sec": time.monotonic()-started,
            "request_id": baseline.request_id,
            "map_sha256":
                snapshot.request.context.map_sha256,
            "scenario_sha256":
                snapshot.request.context.scenario_sha256,
            "config_sha256":
                snapshot.request.context.config_sha256,
            "baseline": serialize_path(
                baseline.full_path
            ),
            "optimized": None,
            "smoothing_status": "NOT_AVAILABLE",
        }

        if smoothing is not None:

            result["smoothing_status"] = (
                smoothing.status
            )

            result["optimized"] = serialize_path(
                smoothing.optimized_full_path
            )

        return result

    except Exception as exc:

        return {
            "revision": data["revision"],
            "status": "FAILED",
            "reason": (
                type(exc).__name__ + ": " + str(exc)
            ),
            "elapsed_sec": time.monotonic()-started,
        }
