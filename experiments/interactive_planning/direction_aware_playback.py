"""Direction-aware kinematic playback.

Pure Python simulation timeline for certified PlanningPath
objects. No ROS dependency and no path geometry modification.
"""

from bisect import bisect_right
from dataclasses import dataclass
import math

from avp_planning_core.models.enums import MovementDirection
from avp_planning_core.models.path import PlanningPath
from avp_planning_core.models.vehicle import VehicleState
from avp_planning_core.kinematics.kinematic_bicycle import (
    KinematicBicycle,
)


def _positive(value, name):

    if (
        type(value) not in (int, float)
        or not math.isfinite(value)
        or value <= 0.0
    ):
        raise ValueError(f"Invalid {name}")

    return float(value)


@dataclass(frozen=True, slots=True)
class PlaybackSample:

    state: VehicleState
    distance_m: float
    elapsed_sec: float
    curvature: float
    phase: str
    complete: bool


@dataclass(frozen=True, slots=True)
class _TimelineInterval:

    start_sec: float
    end_sec: float
    point_index: int
    direction: MovementDirection
    steering_rad: float
    speed_mps: float
    is_cusp_stop: bool


class DirectionAwarePlayback:
    """Time-indexed forward/reverse kinematic playback.

    Arc length remains non-negative and increasing during
    movement. At each direction change, the timeline inserts
    a stationary interval at the original cusp pose.
    """

    def __init__(
        self,
        path,
        bicycle,
        *,
        forward_speed_mps=1.0,
        reverse_speed_mps=1.0,
        cusp_stop_sec=1.0,
    ):

        if type(path) is not PlanningPath:
            raise TypeError("Expected PlanningPath")

        if type(bicycle) is not KinematicBicycle:
            raise TypeError("Expected KinematicBicycle")

        if not path.points:
            raise ValueError("Empty playback path")

        self.path = path
        self.bicycle = bicycle

        self.forward_speed_mps = _positive(
            forward_speed_mps, "forward speed"
        )

        # Reverse speed parameter is a positive magnitude.
        # Actual longitudinal velocity is negative.
        self.reverse_speed_mps = _positive(
            reverse_speed_mps, "reverse speed"
        )

        self.cusp_stop_sec = _positive(
            cusp_stop_sec, "cusp stop duration"
        )

        self._build_timeline()

    def _build_timeline(self):

        intervals = []
        cusp_distances = []

        elapsed = 0.0
        previous_direction = None

        params = self.bicycle.vehicle_params

        for i, (a, b) in enumerate(
            zip(self.path.points, self.path.points[1:])
        ):

            direction = a.direction

            if direction not in (
                MovementDirection.FORWARD,
                MovementDirection.REVERSE,
            ):
                raise ValueError("Invalid movement direction")

            distance = (
                b.accumulated_distance_m
                - a.accumulated_distance_m
            )

            raw_steering = math.atan(
                params.wheel_base * a.curvature
            )

            if (
                abs(raw_steering)
                > params.max_steer_angle + 1e-12
            ):
                raise ValueError(
                    "Playback steering exceeds limit"
                )

            # Absorb floating-point roundoff only.
            steering = max(
                -params.max_steer_angle,
                min(
                    params.max_steer_angle,
                    raw_steering,
                ),
            )

            speed = (
                self.forward_speed_mps
                if direction is MovementDirection.FORWARD
                else -self.reverse_speed_mps
            )

            # Verify interpolation geometry agrees with
            # the supplied original segment endpoint.
            endpoint = self.bicycle.propagate(
                a.pose,
                math.copysign(distance, speed),
                steering,
            )

            position_error = math.hypot(
                endpoint.x - b.pose.x,
                endpoint.y - b.pose.y,
            )

            yaw_error = abs(math.remainder(
                endpoint.yaw - b.pose.yaw,
                math.tau,
            ))

            if (
                position_error > 1e-6
                or yaw_error > 1e-6
            ):
                raise ValueError(
                    f"Playback arc mismatch at segment {i}"
                )

            # Insert a stop only for a real direction change.
            if (
                previous_direction is not None
                and direction is not previous_direction
            ):

                end_sec = elapsed + self.cusp_stop_sec

                if (
                    not math.isfinite(end_sec)
                    or end_sec <= elapsed
                ):
                    raise ValueError("Invalid cusp interval")

                intervals.append(_TimelineInterval(
                    start_sec=elapsed,
                    end_sec=end_sec,
                    point_index=i,
                    direction=MovementDirection.STATIONARY,
                    steering_rad=0.0,
                    speed_mps=0.0,
                    is_cusp_stop=True,
                ))

                cusp_distances.append(
                    a.accumulated_distance_m
                )

                elapsed = end_sec

            duration = distance / abs(speed)
            end_sec = elapsed + duration

            if (
                not math.isfinite(end_sec)
                or end_sec <= elapsed
            ):
                raise ValueError("Invalid motion interval")

            intervals.append(_TimelineInterval(
                start_sec=elapsed,
                end_sec=end_sec,
                point_index=i,
                direction=direction,
                steering_rad=steering,
                speed_mps=speed,
                is_cusp_stop=False,
            ))

            elapsed = end_sec
            previous_direction = direction

        self._intervals = tuple(intervals)

        self._end_times = tuple(
            item.end_sec
            for item in intervals
        )

        self.duration_sec = elapsed

        self.cusp_distances_m = tuple(
            cusp_distances
        )

    def sample(self, elapsed_sec):

        if (
            type(elapsed_sec) not in (int, float)
            or not math.isfinite(elapsed_sec)
            or elapsed_sec < 0.0
        ):
            raise ValueError("Invalid playback elapsed time")

        elapsed = min(
            float(elapsed_sec),
            self.duration_sec,
        )

        # Preserve the exact original terminal pose.
        if elapsed >= self.duration_sec:

            return PlaybackSample(
                state=VehicleState(
                    pose=self.path.points[-1].pose,
                    speed_mps=0.0,
                    direction=MovementDirection.STATIONARY,
                ),
                distance_m=self.path.length_m,
                elapsed_sec=elapsed,
                curvature=0.0,
                phase="COMPLETE",
                complete=True,
            )

        index = bisect_right(
            self._end_times,
            elapsed,
        )

        interval = self._intervals[index]
        a = self.path.points[interval.point_index]

        # Hold the exact cusp pose during the stop interval.
        if interval.is_cusp_stop:

            return PlaybackSample(
                state=VehicleState(
                    pose=a.pose,
                    speed_mps=0.0,
                    direction=MovementDirection.STATIONARY,
                ),
                distance_m=a.accumulated_distance_m,
                elapsed_sec=elapsed,
                curvature=0.0,
                phase="CUSP_STOP",
                complete=False,
            )

        b = self.path.points[
            interval.point_index + 1
        ]

        local_distance = min(
            b.accumulated_distance_m
            - a.accumulated_distance_m,
            abs(interval.speed_mps) * (
                elapsed - interval.start_sec
            ),
        )

        signed_distance = math.copysign(
            local_distance,
            interval.speed_mps,
        )

        pose = self.bicycle.propagate(
            a.pose,
            signed_distance,
            interval.steering_rad,
        )

        return PlaybackSample(
            state=VehicleState(
                pose=pose,
                speed_mps=interval.speed_mps,
                direction=interval.direction,
            ),
            distance_m=(
                a.accumulated_distance_m
                + local_distance
            ),
            elapsed_sec=elapsed,
            curvature=a.curvature,
            phase=interval.direction.name,
            complete=False,
        )



class DirectionAwarePlaybackClock:
    """Stateful clock for direction-aware simulated playback.

    Prevents delayed callbacks from skipping cusp stops.
    Time spent paused is excluded from playback progress.
    All timestamps are supplied by the caller, allowing
    deterministic tests without ROS or real-time sleeping.
    """

    def __init__(self, playback):

        if type(playback) is not DirectionAwarePlayback:
            raise TypeError(
                "Expected DirectionAwarePlayback"
            )

        self.playback = playback

        # Both entry and exit boundaries of each cusp
        # stop are protected against callback overruns.
        self._protected_times = tuple(
            t
            for interval in playback._intervals
            if interval.is_cusp_stop
            for t in (
                interval.start_sec,
                interval.end_sec,
            )
        )

        self.reset()

    @staticmethod
    def _validate_time(now):

        if (
            type(now) not in (int, float)
            or not math.isfinite(now)
            or now < 0.0
        ):
            raise ValueError("Invalid monotonic time")

        return float(now)

    def _observe(self, now):

        now = self._validate_time(now)

        previous = self._last_now

        if previous is not None and now < previous:
            raise ValueError(
                "Monotonic clock moved backward"
            )

        self._last_now = now

        if previous is None:
            return 0.0

        return now - previous

    def snapshot(self):

        sample = self.playback.sample(
            self.elapsed_sec
        )

        if self.mode == "RUNNING":
            return sample

        return PlaybackSample(
            state=VehicleState(
                pose=sample.state.pose,
                speed_mps=0.0,
                direction=MovementDirection.STATIONARY,
            ),
            distance_m=sample.distance_m,
            elapsed_sec=sample.elapsed_sec,
            curvature=0.0,
            phase=self.mode,
            complete=self.mode == "COMPLETE",
        )

    def reset(self):

        self.mode = "WAITING"
        self.elapsed_sec = 0.0
        self._last_now = None

        return self.snapshot()

    def start(self, now):

        if self.mode not in ("WAITING", "PAUSED"):
            raise ValueError(
                "Playback cannot start in current state"
            )

        self._observe(now)

        if (
            self.elapsed_sec
            >= self.playback.duration_sec
        ):
            self.mode = "COMPLETE"

        else:
            self.mode = "RUNNING"

        return self.snapshot()

    def advance(self, now):

        delta = self._observe(now)

        if self.mode != "RUNNING":
            return self.snapshot()

        proposed = min(
            self.playback.duration_sec,
            self.elapsed_sec + delta,
        )

        # Stop at the first protected cusp boundary
        # crossed by this callback.
        index = bisect_right(
            self._protected_times,
            self.elapsed_sec,
        )

        if index < len(self._protected_times):

            boundary = self._protected_times[index]

            if proposed >= boundary:

                # Discard callback overrun beyond this
                # boundary instead of skipping the stop.
                proposed = boundary

        self.elapsed_sec = proposed

        if (
            self.elapsed_sec
            >= self.playback.duration_sec
        ):
            self.mode = "COMPLETE"

        return self.snapshot()

    def pause(self, now):

        if self.mode != "RUNNING":
            raise ValueError(
                "Playback is not running"
            )

        self.advance(now)

        if self.mode != "COMPLETE":
            self.mode = "PAUSED"

        return self.snapshot()

    def replay(self, now):

        now = self._validate_time(now)

        self.reset()

        return self.start(now)
