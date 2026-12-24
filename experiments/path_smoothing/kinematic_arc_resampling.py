#!/usr/bin/env python3

"""Kinematic arc resampling experiment for certified P03 path."""

import csv
import hashlib
import json
import math
import tempfile
from dataclasses import dataclass, asdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt


# ============================================================
# Experiment configuration
# ============================================================

BASELINE = (
    Path.home()
    / "avp_planning_evidence"
    / "geometry_guided_jt4vmx12"
    / "full_path.csv"
)

EXPECTED_SHA256 = (
    "af8ff9de60c9394436a383641cb66d74bd"
    "61d0e1275c6caec4f5a85c56270321"
)

OUTPUT_ROOT = (
    Path.home()
    / "avp_planning_evidence"
    / "path_smoothing"
)

MAX_STEP_M = 0.05
WHEELBASE_M = 2.79
MAX_STEERING_RAD = 0.70

POSITION_TOLERANCE_M = 1e-6
YAW_TOLERANCE_RAD = 1e-6
CURVATURE_TOLERANCE = 1e-9


# ============================================================
# Path representation
# ============================================================

@dataclass(frozen=True)
class PathPoint:
    x: float
    y: float
    yaw: float
    direction: str
    curvature: float
    accumulated_distance_m: float


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha256_file(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_path(path):
    points = []

    with path.open(newline="") as file:
        reader = csv.DictReader(file)

        for row in reader:
            points.append(
                PathPoint(
                    x=float(row["x"]),
                    y=float(row["y"]),
                    yaw=float(row["yaw"]),
                    direction=row["direction"],
                    curvature=float(row["curvature"]),
                    accumulated_distance_m=float(
                        row["accumulated_distance_m"]
                    ),
                )
            )

    return points


def save_path(path, points):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(
            file,
            fieldnames=list(asdict(points[0])),
        )

        writer.writeheader()

        for point in points:
            writer.writerow(asdict(point))


# ============================================================
# Kinematic propagation
# ============================================================

def sinc(value):
    if abs(value) < 1e-8:
        return 1.0 - value * value / 6.0

    return math.sin(value) / value


def wrap_angle(angle):
    return math.remainder(angle, 2.0 * math.pi)


def propagate_arc(point, distance):
    half_angle = point.curvature * distance / 2.0

    travel = distance * sinc(half_angle)

    x = point.x + travel * math.cos(
        point.yaw + half_angle
    )

    y = point.y + travel * math.sin(
        point.yaw + half_angle
    )

    yaw = wrap_angle(
        point.yaw + point.curvature * distance
    )

    return PathPoint(
        x=x,
        y=y,
        yaw=yaw,
        direction=point.direction,
        curvature=point.curvature,
        accumulated_distance_m=(
            point.accumulated_distance_m + distance
        ),
    )


# ============================================================
# Arc resampling
# ============================================================

def resample_path(points, max_step):
    require(max_step > 0.0, "Invalid sampling step")
    require(len(points) >= 2, "Path is too short")

    result = []

    for start, end in zip(points[:-1], points[1:]):

        distance = (
            end.accumulated_distance_m
            - start.accumulated_distance_m
        )

        require(distance > 0.0, "Non-positive segment")

        require(
            start.direction == "FORWARD",
            "This experiment supports FORWARD_ONLY",
        )

        subdivisions = max(
            1,
            math.ceil(distance / max_step),
        )

        step = distance / subdivisions

        # Preserve every original path point exactly.
        result.append(start)

        # Insert points on the original kinematic arc.
        for index in range(1, subdivisions):
            result.append(
                propagate_arc(start, index * step)
            )

    # Preserve the original terminal stationary point.
    result.append(points[-1])

    return result


# ============================================================
# Path metrics
# ============================================================

def calculate_metrics(points):
    distances = [
        b.accumulated_distance_m
        - a.accumulated_distance_m
        for a, b in zip(points[:-1], points[1:])
    ]

    moving = points[:-1]

    curvatures = [
        point.curvature
        for point in moving
    ]

    steering = [
        math.degrees(
            math.atan(WHEELBASE_M * curvature)
        )
        for curvature in curvatures
    ]

    curvature_changes = [
        abs(b - a)
        for a, b in zip(
            curvatures[:-1],
            curvatures[1:],
        )
    ]

    steering_changes = [
        abs(b - a)
        for a, b in zip(
            steering[:-1],
            steering[1:],
        )
    ]

    return {
        "point_count": len(points),
        "length_m": (
            points[-1].accumulated_distance_m
            - points[0].accumulated_distance_m
        ),
        "min_step_m": min(distances),
        "max_step_m": max(distances),
        "mean_step_m": sum(distances) / len(distances),
        "max_abs_curvature": max(map(abs, curvatures)),
        "curvature_jump_count": sum(
            change > CURVATURE_TOLERANCE
            for change in curvature_changes
        ),
        "max_curvature_jump": max(
            curvature_changes, default=0.0
        ),
        "total_curvature_variation": sum(
            curvature_changes
        ),
        "max_steering_jump_deg": max(
            steering_changes, default=0.0
        ),
        "total_steering_variation_deg": sum(
            steering_changes
        ),
    }


def validate_kinematics(points):
    max_position_error = 0.0
    max_yaw_error = 0.0

    max_curvature = (
        math.tan(MAX_STEERING_RAD) / WHEELBASE_M
    )

    for point in points:
        require(
            all(math.isfinite(value) for value in (
                point.x,
                point.y,
                point.yaw,
                point.curvature,
                point.accumulated_distance_m,
            )),
            "Non-finite path value",
        )

        require(
            abs(point.curvature)
            <= max_curvature + CURVATURE_TOLERANCE,
            "Curvature limit exceeded",
        )

    require(
        points[-1].direction == "STATIONARY",
        "Terminal point must be stationary",
    )

    require(
        points[-1].curvature == 0.0,
        "Terminal curvature must be zero",
    )

    for start, end in zip(points[:-1], points[1:]):
        distance = (
            end.accumulated_distance_m
            - start.accumulated_distance_m
        )

        require(distance > 0.0, "Invalid path distance")
        require(start.direction == "FORWARD", "Invalid direction")

        predicted = propagate_arc(start, distance)

        position_error = math.hypot(
            predicted.x - end.x,
            predicted.y - end.y,
        )

        yaw_error = abs(
            wrap_angle(predicted.yaw - end.yaw)
        )

        max_position_error = max(
            max_position_error,
            position_error,
        )

        max_yaw_error = max(
            max_yaw_error,
            yaw_error,
        )

    require(
        max_position_error <= POSITION_TOLERANCE_M,
        "Kinematic position residual exceeded",
    )

    require(
        max_yaw_error <= YAW_TOLERANCE_RAD,
        "Kinematic yaw residual exceeded",
    )

    return {
        "max_position_residual_m": max_position_error,
        "max_yaw_residual_rad": max_yaw_error,
        "status": "PASS",
    }


# ============================================================
# Visualization
# ============================================================

def create_plots(original, resampled, output):

    def xy(points):
        return (
            [point.x for point in points],
            [point.y for point in points],
        )

    # Plot 1: Complete path comparison
    fig, ax = plt.subplots(figsize=(10, 8))

    ax.plot(
        *xy(original),
        "o--",
        markersize=3,
        linewidth=1.0,
        color="tab:red",
        label="Baseline",
    )

    ax.plot(
        *xy(resampled),
        ".-",
        markersize=2,
        linewidth=1.5,
        color="tab:green",
        label="Kinematic resampling",
    )

    ax.set_title("P03 - Complete Path Comparison")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(output / "01_path_comparison.png", dpi=180)
    plt.close(fig)

    # Plot 2: Zoom at the beginning of the turn
    fig, ax = plt.subplots(figsize=(10, 6))

    ax.plot(
        *xy(original),
        "o--",
        color="tab:red",
        label="Baseline",
    )

    ax.plot(
        *xy(resampled),
        ".-",
        markersize=4,
        color="tab:green",
        label="Resampled",
    )

    ax.set_xlim(9.5, 12.5)
    ax.set_ylim(7.7, 8.7)

    ax.set_title("Road-to-Parking Transition")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(output / "02_transition_zoom.png", dpi=180)
    plt.close(fig)

    # Plot 3: Curvature profile
    fig, ax = plt.subplots(figsize=(12, 5))

    for points, label, color, style in (
        (original, "Baseline", "tab:red", "-"),
        (resampled, "Resampled", "tab:green", "--"),
    ):
        ax.step(
            [p.accumulated_distance_m for p in points],
            [p.curvature for p in points],
            where="post",
            color=color,
            linestyle=style,
            label=label,
        )

    ax.set_title("Curvature Profile - Unchanged Geometry")
    ax.set_xlabel("Accumulated distance [m]")
    ax.set_ylabel("Curvature [1/m]")
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(output / "03_curvature_comparison.png", dpi=180)
    plt.close(fig)

    # Plot 4: Sampling distance
    fig, ax = plt.subplots(figsize=(12, 5))

    for points, label, color in (
        (original, "Baseline", "tab:red"),
        (resampled, "Resampled", "tab:green"),
    ):
        distances = [
            b.accumulated_distance_m
            - a.accumulated_distance_m
            for a, b in zip(points[:-1], points[1:])
        ]

        ax.step(
            [p.accumulated_distance_m for p in points[:-1]],
            distances,
            where="post",
            color=color,
            label=label,
        )

    ax.axhline(
        MAX_STEP_M,
        linestyle="--",
        color="gray",
        label="Maximum target step",
    )

    ax.set_title("Sampling Distance Comparison")
    ax.set_xlabel("Accumulated distance [m]")
    ax.set_ylabel("Sampling distance [m]")
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(output / "04_sampling_comparison.png", dpi=180)
    plt.close(fig)


# ============================================================
# Experiment entry point
# ============================================================

def main():
    require(
        sha256_file(BASELINE) == EXPECTED_SHA256,
        "Historical path fingerprint mismatch",
    )

    original = load_path(BASELINE)

    require(len(original) == 90, "Unexpected baseline size")

    validate_kinematics(original)

    resampled = resample_path(
        original,
        MAX_STEP_M,
    )

    before = calculate_metrics(original)
    after = calculate_metrics(resampled)

    validation = validate_kinematics(resampled)

    original_points = set(original)
    resampled_points = set(resampled)

    checks = {
        "start_pose_preserved":
            original[0] == resampled[0],

        "goal_pose_preserved":
            original[-1] == resampled[-1],

        "all_original_points_preserved":
            original_points.issubset(resampled_points),

        "sampling_density_increased":
            len(resampled) > len(original),

        "maximum_step_satisfied":
            after["max_step_m"] <= MAX_STEP_M + 1e-10,

        "path_length_preserved":
            abs(before["length_m"] - after["length_m"])
            <= 1e-10,

        "curvature_jumps_preserved":
            before["curvature_jump_count"]
            == after["curvature_jump_count"],

        "curvature_variation_preserved":
            abs(
                before["total_curvature_variation"]
                - after["total_curvature_variation"]
            ) <= 1e-10,

        "steering_variation_preserved":
            abs(
                before["total_steering_variation_deg"]
                - after["total_steering_variation_deg"]
            ) <= 1e-8,

        "kinematic_validation":
            validation["status"] == "PASS",
    }

    require(
        all(checks.values()),
        f"Acceptance failed: {checks}",
    )

    OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)

    output = Path(
        tempfile.mkdtemp(
            prefix="b1_resampling_",
            dir=OUTPUT_ROOT,
        )
    )

    save_path(
        output / "resampled_full_path.csv",
        resampled,
    )

    create_plots(original, resampled, output)

    report = {
        "experiment": "B.1 Kinematic Arc Resampling",
        "status": "PASS",
        "baseline_path": str(BASELINE),
        "baseline_sha256": EXPECTED_SHA256,
        "sampling_step_m": MAX_STEP_M,
        "before": before,
        "after": after,
        "kinematic_validation": validation,
        "checks": checks,
        "planning_reexecuted": False,
        "production_algorithm_modified": False,
        "collision_checker_reexecuted": False,
        "new_path_certified": False,
        "purpose": "Visualization-only resampling",
    }

    (output / "resampling_report.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )

    print("===== KINEMATIC ARC RESAMPLING =====")

    for key in before:
        print(
            f"{key:32s}: "
            f"{before[key]:.10g} -> {after[key]:.10g}"
        )

    print("\n===== KINEMATIC VALIDATION =====")

    for key, value in validation.items():
        print(f"{key}: {value}")

    print("\n===== ACCEPTANCE =====")

    for key, passed in checks.items():
        print(f"{key}: {'PASS' if passed else 'FAIL'}")

    print(f"\nAcceptance: {sum(checks.values())}/{len(checks)} PASS")

    print("Planning reexecuted: NO")
    print("Production algorithm modified: NO")
    print("New path certification: NO")

    print(f"Evidence: {output}")

    print("B.1 KINEMATIC ARC RESAMPLING: PASS")


if __name__ == "__main__":
    main()
