#!/usr/bin/env python3

"""Experimental constrained arc optimization for P03."""

import csv
import json
import math
import tempfile
from pathlib import Path

import numpy as np
from scipy.optimize import minimize


BASELINE = (
    Path.home()
    / "avp_planning_evidence"
    / "geometry_guided_jt4vmx12"
    / "parking_path.csv"
)

OUTPUT_ROOT = (
    Path.home()
    / "avp_planning_evidence"
    / "path_smoothing"
)

WHEELBASE = 2.79
MAX_CURVATURE = math.tan(0.70) / WHEELBASE

# Preserve the approved full-path length target.
MAX_PARKING_LENGTH = 17.19780987184582 * 1.10 - 6.0

MAX_STEP = 0.05

# Experimental objective weights.
W_LENGTH = 1.0
W_CURVATURE = 1.0
W_CHANGE = 20.0


def load_path():
    with BASELINE.open(newline="") as f:
        return [
            {
                "x": float(r["x"]),
                "y": float(r["y"]),
                "yaw": float(r["yaw"]),
                "curvature": float(r["curvature"]),
                "s": float(r["accumulated_distance_m"]),
                "direction": r["direction"],
            }
            for r in csv.DictReader(f)
        ]


def extract_arcs(points):
    lengths = []
    curvatures = []

    for a, b in zip(points[:-1], points[1:]):
        ds = b["s"] - a["s"]
        k = a["curvature"]

        if ds <= 0 or a["direction"] != "FORWARD":
            raise ValueError("Invalid forward baseline")

        if curvatures and abs(k - curvatures[-1]) <= 1e-12:
            lengths[-1] += ds
        else:
            lengths.append(ds)
            curvatures.append(k)

    return np.array(lengths), np.array(curvatures)


def propagate(pose, length, curvature):
    x, y, yaw = pose

    half = curvature * length / 2.0

    travel = length * np.sinc(half / np.pi)

    return np.array([
        x + travel * math.cos(yaw + half),
        y + travel * math.sin(yaw + half),
        yaw + curvature * length,
    ])


def endpoint(start, lengths, curvatures):
    pose = start.copy()

    for length, curvature in zip(lengths, curvatures):
        pose = propagate(pose, length, curvature)

    return pose


def metrics(lengths, curvatures):
    # Include the incoming straight road.
    k = np.concatenate(([0.0], curvatures))

    steering = np.degrees(
        np.arctan(WHEELBASE * k)
    )

    dk = np.abs(np.diff(k))
    dd = np.abs(np.diff(steering))

    return {
        "parking_length_m": float(np.sum(lengths)),
        "full_length_m": float(6.0 + np.sum(lengths)),
        "max_abs_curvature": float(np.max(np.abs(k))),
        "max_curvature_jump": float(np.max(dk)),
        "total_curvature_variation": float(np.sum(dk)),
        "max_steering_jump_deg": float(np.max(dd)),
        "total_steering_variation_deg": float(np.sum(dd)),
    }


def export_candidate(path, start, lengths, curvatures):
    pose = start.copy()
    accumulated = 0.0

    with path.open("w", newline="") as f:
        writer = csv.writer(f)

        writer.writerow([
            "x",
            "y",
            "yaw",
            "direction",
            "curvature",
            "accumulated_distance_m",
        ])

        for length, curvature in zip(lengths, curvatures):
            count = max(
                1,
                math.ceil(length / MAX_STEP),
            )

            step = length / count

            for i in range(count):
                d = i * step
                p = propagate(pose, d, curvature)

                writer.writerow([
                    p[0],
                    p[1],
                    math.remainder(p[2], math.tau),
                    "FORWARD",
                    curvature,
                    accumulated + d,
                ])

            pose = propagate(pose, length, curvature)
            accumulated += length

        writer.writerow([
            pose[0],
            pose[1],
            math.remainder(pose[2], math.tau),
            "STATIONARY",
            0.0,
            accumulated,
        ])


def main():
    points = load_path()

    start = np.array([
        points[0]["x"],
        points[0]["y"],
        points[0]["yaw"],
    ])

    goal = np.array([
        points[-1]["x"],
        points[-1]["y"],
        points[-1]["yaw"],
    ])

    lengths, curvatures = extract_arcs(points)

    n = len(lengths)

    initial = np.concatenate((lengths, curvatures))

    def unpack(z):
        return z[:n], z[n:]

    def objective(z):
        L, K = unpack(z)

        changes = np.diff(
            np.concatenate(([0.0], K))
        )

        return (
            W_LENGTH * np.sum(L)
            + W_CURVATURE * np.sum(L * K**2)
            + W_CHANGE * np.sum(changes**2)
        )

    def goal_constraint(z):
        L, K = unpack(z)

        return endpoint(start, L, K) - goal

    def length_constraint(z):
        L, _ = unpack(z)

        return MAX_PARKING_LENGTH - np.sum(L)

    # Limit how far each arc length can change.
    bounds = [
        (0.25 * length, 2.0 * length)
        for length in lengths
    ] + [
        (-MAX_CURVATURE, MAX_CURVATURE)
        for _ in curvatures
    ]

    constraints = [
        {
            "type": "eq",
            "fun": goal_constraint,
        },
        {
            "type": "ineq",
            "fun": length_constraint,
        },
    ]

    print("===== BASELINE ARCS =====")
    print("Original path points:", len(points))
    print("Grouped arcs:", n)

    for i, (L, K) in enumerate(
        zip(lengths, curvatures)
    ):
        print(
            f"Arc {i+1:02d}: "
            f"L={L:.6f} m, "
            f"k={K:+.6f} 1/m"
        )

    baseline_error = goal_constraint(initial)

    print("Baseline endpoint residual:", baseline_error)

    if np.linalg.norm(baseline_error) > 1e-6:
        raise ValueError("Baseline reconstruction failed")

    print("\n===== SLSQP OPTIMIZATION =====")

    result = minimize(
        objective,
        initial,
        method="SLSQP",
        bounds=bounds,
        constraints=constraints,
        options={
            "maxiter": 500,
            "ftol": 1e-10,
            "disp": True,
        },
    )

    L, K = unpack(result.x)

    before = metrics(lengths, curvatures)
    after = metrics(L, K)

    residual = goal_constraint(result.x)

    position_error = float(
        np.linalg.norm(residual[:2])
    )

    yaw_error = float(abs(residual[2]))

    checks = {
        "optimizer_success": bool(result.success),
        "goal_position": position_error <= 1e-6,
        "goal_yaw": yaw_error <= 1e-6,
        "positive_lengths": bool(np.all(L > 0)),
        "curvature_limit": bool(
            np.max(np.abs(K)) <= MAX_CURVATURE + 1e-9
        ),
        "length_limit": bool(
            np.sum(L) <= MAX_PARKING_LENGTH + 1e-8
        ),
        "steering_variation_reduced": (
            after["total_steering_variation_deg"]
            < before["total_steering_variation_deg"]
        ),
    }

    print("\n===== BEFORE / AFTER =====")

    for key in before:
        print(
            f"{key:32s}: "
            f"{before[key]:.9f} -> {after[key]:.9f}"
        )

    print("\n===== OPTIMIZED ARCS =====")

    for i in range(n):
        print(
            f"Arc {i+1:02d}: "
            f"L={lengths[i]:.6f} -> {L[i]:.6f}, "
            f"k={curvatures[i]:+.6f} -> {K[i]:+.6f}"
        )

    print("\n===== OPTIMIZATION CHECKS =====")

    for key, value in checks.items():
        print(f"{key}: {'PASS' if value else 'FAIL'}")

    print("Goal position error:", position_error)
    print("Goal yaw error:", yaw_error)
    print("Optimizer message:", result.message)

    OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)

    output = Path(tempfile.mkdtemp(
        prefix="b5_arc_optimizer_",
        dir=OUTPUT_ROOT,
    ))

    candidate_created = all(checks.values())

    if candidate_created:
        export_candidate(
            output / "candidate_parking_path.csv",
            start,
            L,
            K,
        )

    report = {
        "method": "SLSQP",
        "weights": {
            "length": W_LENGTH,
            "curvature": W_CURVATURE,
            "curvature_change": W_CHANGE,
        },
        "before": before,
        "after": after,
        "original_lengths": lengths.tolist(),
        "original_curvatures": curvatures.tolist(),
        "optimized_lengths": L.tolist(),
        "optimized_curvatures": K.tolist(),
        "checks": checks,
        "goal_position_error_m": position_error,
        "goal_yaw_error_rad": yaw_error,
        "optimizer_message": str(result.message),
        "candidate_created": candidate_created,
        "collision_checked": False,
        "certified": False,
    }

    (output / "optimization_report.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )

    print("\nCandidate created:", candidate_created)
    print("Collision checked: NO")
    print("Certified: NO")
    print("Evidence:", output)


if __name__ == "__main__":
    main()
