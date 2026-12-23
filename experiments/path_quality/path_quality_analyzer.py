#!/usr/bin/env python3

import csv
import json
import math
import hashlib
import tempfile
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt


# ============================================================
# 1. Configuration
# ============================================================

BASELINE = (
    Path.home()
    / "avp_planning_evidence"
    / "geometry_guided_jt4vmx12"
)

CHECKPOINT = BASELINE / "geometry_guided_verified.json"

CHECKPOINT_SHA256 = (
    "101f6d78a03482e272fa072a2b968bebfe97e6af7ac6c1a1ec2c6331bf65ff04"
)

WHEELBASE = 2.79
MAX_STEERING = 0.7
MAX_CURVATURE = math.tan(MAX_STEERING) / WHEELBASE

CURVATURE_TOL = 1e-9
POSE_TOL = 1e-6

EXPECTED_COLUMNS = [
    "x",
    "y",
    "yaw",
    "direction",
    "curvature",
    "accumulated_distance_m",
]


# ============================================================
# 2. Integrity verification
# ============================================================

def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(path, expected):
    if not path.is_file():
        raise RuntimeError(f"Missing file: {path}")

    if sha256(path) != expected:
        raise RuntimeError(f"SHA256 mismatch: {path}")

    print(f"MATCH: {path.name}")


def verify_baseline():

    verify(CHECKPOINT, CHECKPOINT_SHA256)

    data = json.loads(CHECKPOINT.read_text())

    if data["p03_status"] != "CERTIFIED_FORWARD_MISSION_PATH":
        raise RuntimeError("Unexpected P03 status")

    selected = data["selected"]

    if not selected["continuous_full_path_certified"]:
        raise RuntimeError("Full path is not certified")

    if not selected["parking_footprint_contained"]:
        raise RuntimeError("Parking footprint is not certified")

    protected = data["preserved_fingerprints"]

    if len(protected) != 59:
        raise RuntimeError("Unexpected fingerprint count")

    for path, expected in protected.items():
        verify(Path(path), expected)

    for key in ("road", "parking", "full_path"):
        meta = selected[key]
        verify(Path(meta["path"]), meta["sha256"])

    print("PASS: BASELINE INTEGRITY")

    return data


# ============================================================
# 3. CSV loading
# ============================================================

def load_path(meta):

    path = Path(meta["path"])

    with path.open(newline="") as f:

        reader = csv.DictReader(f)

        if reader.fieldnames != EXPECTED_COLUMNS:
            raise RuntimeError(
                f"Unexpected columns: {path}"
            )

        rows = list(reader)

    if len(rows) != meta["points"]:
        raise RuntimeError(
            f"Unexpected point count: {path}"
        )

    result = {
        key: np.array(
            [float(row[key]) for row in rows],
            dtype=float
        )
        for key in (
            "x",
            "y",
            "yaw",
            "curvature",
            "accumulated_distance_m",
        )
    }

    result["direction"] = [
        row["direction"] for row in rows
    ]

    result["s"] = result.pop(
        "accumulated_distance_m"
    )

    for key in ("x", "y", "yaw", "curvature", "s"):
        if not np.all(np.isfinite(result[key])):
            raise RuntimeError(
                f"Non-finite values in {path}: {key}"
            )

    if abs(result["s"][0]) > POSE_TOL:
        raise RuntimeError("Path does not start at s=0")

    if np.any(np.diff(result["s"]) <= 0):
        raise RuntimeError("Non-increasing arc length")

    if abs(result["s"][-1] - meta["length_m"]) > POSE_TOL:
        raise RuntimeError("Path length mismatch")

    if any(
        direction != "FORWARD"
        for direction in result["direction"][:-1]
    ):
        raise RuntimeError("Unexpected motion direction")

    if result["direction"][-1] != "STATIONARY":
        raise RuntimeError("Invalid terminal direction")

    if abs(result["curvature"][-1]) > CURVATURE_TOL:
        raise RuntimeError("Invalid terminal curvature")

    result["steering"] = np.arctan(
        WHEELBASE * result["curvature"]
    )

    return result


# ============================================================
# 4. Geometry and kinematic consistency
# ============================================================

def wrap_angle(angle):
    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def propagate_arc(x, y, yaw, curvature, distance):

    delta_yaw = curvature * distance

    # Numerically stable constant-curvature propagation.
    half = delta_yaw / 2.0

    scale = distance * np.sinc(half / np.pi)

    new_x = x + scale * math.cos(yaw + half)
    new_y = y + scale * math.sin(yaw + half)
    new_yaw = wrap_angle(yaw + delta_yaw)

    return new_x, new_y, new_yaw


def kinematic_consistency(path):

    position_errors = []
    yaw_errors = []

    for i in range(len(path["s"]) - 1):

        ds = path["s"][i + 1] - path["s"][i]

        px, py, pyaw = propagate_arc(
            path["x"][i],
            path["y"][i],
            path["yaw"][i],
            path["curvature"][i],
            ds,
        )

        position_errors.append(
            math.hypot(
                px - path["x"][i + 1],
                py - path["y"][i + 1],
            )
        )

        yaw_errors.append(
            abs(
                wrap_angle(
                    pyaw - path["yaw"][i + 1]
                )
            )
        )

    max_position_error = max(position_errors)
    max_yaw_error = max(yaw_errors)

    return {
        "max_position_residual_m": float(
            max_position_error
        ),
        "max_yaw_residual_rad": float(
            max_yaw_error
        ),
        "consistent_within_tolerance": bool(
            max_position_error <= POSE_TOL
            and max_yaw_error <= POSE_TOL
        ),
    }


# ============================================================
# 5. Curvature transitions
# ============================================================

def find_transitions(path):

    k = path["curvature"]
    steering = path["steering"]

    transitions = []

    for i in range(1, len(k)):

        dk = float(k[i] - k[i - 1])

        if abs(dk) <= CURVATURE_TOL:
            continue

        terminal = i == len(k) - 1

        transitions.append({
            "point_index": i,
            "s_m": float(path["s"][i]),
            "x_m": float(path["x"][i]),
            "y_m": float(path["y"][i]),
            "curvature_before": float(k[i - 1]),
            "curvature_after": float(k[i]),
            "delta_curvature": dk,
            "abs_delta_curvature": abs(dk),
            "steering_before_deg": float(
                np.degrees(steering[i - 1])
            ),
            "steering_after_deg": float(
                np.degrees(steering[i])
            ),
            "delta_steering_deg": float(
                np.degrees(
                    steering[i] - steering[i - 1]
                )
            ),
            "sign_reversal": bool(
                k[i - 1] * k[i] < 0
            ),
            "type": (
                "TERMINAL_RESET"
                if terminal
                else "MOVING_TRANSITION"
            ),
        })

    return transitions


# ============================================================
# 6. Path quality metrics
# ============================================================

def analyze_path(path):

    ds = np.diff(path["s"])

    # The final point has no outgoing segment.
    moving_k = path["curvature"][:-1]
    moving_steering = path["steering"][:-1]

    transitions = find_transitions(path)

    moving_transitions = [
        t for t in transitions
        if t["type"] == "MOVING_TRANSITION"
    ]

    terminal_transitions = [
        t for t in transitions
        if t["type"] == "TERMINAL_RESET"
    ]

    total_length = float(np.sum(ds))

    metrics = {
        "point_count": len(path["s"]),
        "segment_count": len(ds),
        "length_m": total_length,

        "max_abs_curvature_1pm": float(
            np.max(np.abs(moving_k))
        ),

        "mean_abs_curvature_1pm": float(
            np.sum(np.abs(moving_k) * ds)
            / total_length
        ),

        "rms_curvature_1pm": float(
            np.sqrt(
                np.sum(moving_k ** 2 * ds)
                / total_length
            )
        ),

        "max_abs_steering_deg": float(
            np.degrees(
                np.max(np.abs(moving_steering))
            )
        ),

        "moving_curvature_jump_count": len(
            moving_transitions
        ),

        "curvature_sign_reversal_count": sum(
            t["sign_reversal"]
            for t in moving_transitions
        ),

        "max_moving_curvature_jump_1pm": max(
            (
                t["abs_delta_curvature"]
                for t in moving_transitions
            ),
            default=0.0
        ),

        "total_curvature_variation_1pm": sum(
            t["abs_delta_curvature"]
            for t in moving_transitions
        ),

        "max_moving_steering_jump_deg": max(
            (
                abs(t["delta_steering_deg"])
                for t in moving_transitions
            ),
            default=0.0
        ),

        "total_steering_variation_deg": sum(
            abs(t["delta_steering_deg"])
            for t in moving_transitions
        ),

        "terminal_reset_count": len(
            terminal_transitions
        ),

        "min_sampling_distance_m": float(
            np.min(ds)
        ),

        "max_sampling_distance_m": float(
            np.max(ds)
        ),

        "mean_sampling_distance_m": float(
            np.mean(ds)
        ),

        "curvature_limit_satisfied": bool(
            np.max(np.abs(moving_k))
            <= MAX_CURVATURE + CURVATURE_TOL
        ),

        "kinematic_consistency": (
            kinematic_consistency(path)
        ),
    }

    return metrics, transitions


# ============================================================
# 7. Road-to-parking seam
# ============================================================

def analyze_seam(road, parking):

    position_error = math.hypot(
        road["x"][-1] - parking["x"][0],
        road["y"][-1] - parking["y"][0],
    )

    yaw_error = abs(
        wrap_angle(
            road["yaw"][-1] - parking["yaw"][0]
        )
    )

    # Incoming curvature is stored at the
    # penultimate road point, not its terminal point.
    incoming_k = float(road["curvature"][-2])
    outgoing_k = float(parking["curvature"][0])

    delta_k = outgoing_k - incoming_k

    return {
        "s_m": float(road["s"][-1]),
        "position_error_m": position_error,
        "yaw_error_rad": yaw_error,
        "incoming_curvature_1pm": incoming_k,
        "outgoing_curvature_1pm": outgoing_k,
        "curvature_jump_1pm": delta_k,
        "steering_jump_deg": math.degrees(
            math.atan(WHEELBASE * outgoing_k)
            - math.atan(WHEELBASE * incoming_k)
        ),
        "position_continuity": bool(
            position_error <= POSE_TOL
        ),
        "tangent_continuity": bool(
            position_error <= POSE_TOL
            and yaw_error <= POSE_TOL
        ),
        "curvature_continuity": bool(
            position_error <= POSE_TOL
            and yaw_error <= POSE_TOL
            and abs(delta_k) <= CURVATURE_TOL
        ),
    }


# ============================================================
# 8. Plotting
# ============================================================

def save_plot(fig, out, filename):

    fig.tight_layout()
    fig.savefig(
        out / filename,
        dpi=180,
        bbox_inches="tight"
    )
    plt.close(fig)

    print(f"SAVED: {filename}")


def setup_axis(ax, title, ylabel, seam_s):

    ax.set_title(title)
    ax.set_xlabel("Arc length (m)")
    ax.set_ylabel(ylabel)

    ax.axvline(
        seam_s,
        color="orange",
        linestyle="--",
        label="Road / parking seam"
    )

    ax.grid(True, alpha=0.3)


def create_plots(road, parking, full, transitions, out):

    s = full["s"]
    seam_s = road["s"][-1]

    # 01 - XY path

    fig, ax = plt.subplots(figsize=(10, 7))

    ax.plot(
        road["x"], road["y"],
        "o-", markersize=3,
        color="green",
        label="Road path"
    )

    ax.plot(
        parking["x"], parking["y"],
        "o-", markersize=3,
        color="blue",
        label="Parking path"
    )

    for t in transitions:

        if t["type"] == "MOVING_TRANSITION":

            ax.scatter(
                t["x_m"],
                t["y_m"],
                color="red",
                s=22,
                zorder=5
            )

    ax.scatter(
        road["x"][-1], road["y"][-1],
        color="orange", s=70,
        label="Seam", zorder=6
    )

    ax.scatter(
        full["x"][-1], full["y"][-1],
        color="purple", s=70,
        label="Goal", zorder=6
    )

    ax.set_title("P03 Certified XY Path")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.legend()

    save_plot(fig, out, "01_xy_path.png")

    # 02 - Yaw profile

    fig, ax = plt.subplots(figsize=(11, 5))

    ax.plot(
        s,
        np.degrees(np.unwrap(full["yaw"])),
        marker=".",
        label="Vehicle yaw"
    )

    setup_axis(
        ax, "Yaw Profile", "Yaw (deg)", seam_s
    )

    ax.legend()

    save_plot(fig, out, "02_yaw_profile.png")

    # 03 - Curvature profile

    fig, ax = plt.subplots(figsize=(11, 5))

    ax.step(
        s, full["curvature"],
        where="post",
        label="Outgoing curvature"
    )

    ax.axhline(
        MAX_CURVATURE,
        color="red",
        linestyle=":",
        label="Curvature limits"
    )

    ax.axhline(
        -MAX_CURVATURE,
        color="red",
        linestyle=":"
    )

    ax.scatter(
        s[-1], full["curvature"][-1],
        marker="x", color="black",
        label="Terminal metadata"
    )

    setup_axis(
        ax,
        "Curvature Profile",
        "Curvature (1/m)",
        seam_s
    )

    ax.legend()

    save_plot(fig, out, "03_curvature_profile.png")

    # 04 - Steering profile

    fig, ax = plt.subplots(figsize=(11, 5))

    ax.step(
        s,
        np.degrees(full["steering"]),
        where="post",
        label="Outgoing steering"
    )

    limit_deg = math.degrees(MAX_STEERING)

    ax.axhline(
        limit_deg,
        color="red",
        linestyle=":",
        label="Steering limits"
    )

    ax.axhline(
        -limit_deg,
        color="red",
        linestyle=":"
    )

    ax.scatter(
        s[-1], 0,
        marker="x", color="black",
        label="Terminal metadata"
    )

    setup_axis(
        ax,
        "Steering Angle Profile",
        "Steering (deg)",
        seam_s
    )

    ax.legend()

    save_plot(fig, out, "04_steering_profile.png")

    # 05 - Curvature variation

    fig, ax = plt.subplots(figsize=(11, 5))

    moving = [
        t for t in transitions
        if t["type"] == "MOVING_TRANSITION"
    ]

    if moving:

        ax.stem(
            [t["s_m"] for t in moving],
            [t["delta_curvature"] for t in moving],
            label="Moving curvature jumps"
        )

    setup_axis(
        ax,
        "Curvature Jumps",
        "Delta curvature (1/m)",
        seam_s
    )

    ax.legend()

    save_plot(fig, out, "05_curvature_variation.png")

    # 06 - Sampling distance

    fig, ax = plt.subplots(figsize=(11, 5))

    ax.step(
        s[:-1],
        np.diff(s),
        where="post",
        label="Segment arc length"
    )

    setup_axis(
        ax,
        "Sampling Distance",
        "Delta s (m)",
        seam_s
    )

    ax.legend()

    save_plot(fig, out, "06_sampling_distance.png")


# ============================================================
# 9. Main
# ============================================================

def main():

    print("===== PATH QUALITY AUDIT =====")

    data = verify_baseline()

    selected = data["selected"]

    road = load_path(selected["road"])
    parking = load_path(selected["parking"])
    full = load_path(selected["full_path"])

    out = Path(
        tempfile.mkdtemp(
            prefix="path_quality_audit_",
            dir=BASELINE.parent
        )
    )

    road_metrics, _ = analyze_path(road)

    parking_metrics, _ = analyze_path(parking)

    full_metrics, transitions = analyze_path(full)

    seam = analyze_seam(road, parking)

    report = {
        "audit": "A.2_PATH_QUALITY_ANALYSIS",
        "scope": "Read-only certified P03 path audit",
        "source_checkpoint_sha256": (
            CHECKPOINT_SHA256
        ),
        "source_csv_sha256": {
            key: selected[key]["sha256"]
            for key in (
                "road",
                "parking",
                "full_path"
            )
        },
        "vehicle": {
            "wheelbase_m": WHEELBASE,
            "max_steering_rad": MAX_STEERING,
            "max_curvature_1pm": MAX_CURVATURE,
        },
        "road_path": road_metrics,
        "parking_path": parking_metrics,
        "full_path": full_metrics,
        "road_parking_seam": seam,
        "planning_reexecuted": False,
        "certified_path_modified": False,
        "new_collision_certification": False,
    }

    create_plots(
        road, parking, full, transitions, out
    )

    transition_columns = [
        "point_index",
        "s_m",
        "x_m",
        "y_m",
        "curvature_before",
        "curvature_after",
        "delta_curvature",
        "abs_delta_curvature",
        "steering_before_deg",
        "steering_after_deg",
        "delta_steering_deg",
        "sign_reversal",
        "type",
    ]

    with (out / "curvature_transitions.csv").open(
        "x", newline=""
    ) as f:

        writer = csv.DictWriter(
            f,
            fieldnames=transition_columns
        )

        writer.writeheader()
        writer.writerows(transitions)

    print("\n===== POST-AUDIT INTEGRITY =====")

    verify_baseline()

    report["post_audit_integrity"] = "PASS"

    report_path = out / "path_quality_report.json"

    with report_path.open("x") as f:
        json.dump(
            report, f,
            indent=2,
            allow_nan=False
        )

    print("\n===== ROAD PATH METRICS =====")
    print(json.dumps(road_metrics, indent=2))

    print("\n===== PARKING PATH METRICS =====")
    print(json.dumps(parking_metrics, indent=2))

    print("\n===== FULL PATH METRICS =====")
    print(json.dumps(full_metrics, indent=2))

    print("\n===== ROAD / PARKING SEAM =====")
    print(json.dumps(seam, indent=2))

    print("\n===== CURVATURE TRANSITIONS =====")

    for t in transitions:

        print(
            f"index={t['point_index']:02d} | "
            f"s={t['s_m']:.6f} m | "
            f"k={t['curvature_before']:+.6f} "
            f"-> {t['curvature_after']:+.6f} | "
            f"delta_steering="
            f"{t['delta_steering_deg']:+.3f} deg | "
            f"{t['type']}"
        )

    print("\n" + "=" * 60)
    print("PASS: PATH QUALITY ANALYSIS COMPLETED")
    print(f"Evidence: {out}")
    print(f"Report SHA256: {sha256(report_path)}")
    print("Planning reexecuted: NO")
    print("Certified path modified: NO")
    print("=" * 60)


if __name__ == "__main__":
    main()
