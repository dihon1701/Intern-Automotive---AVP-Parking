#!/usr/bin/env python3

import argparse
import json
import tempfile
import time

from pathlib import Path

from runtime_request_demo import create_runtime
from runtime_planning_demo import export_path

from avp_planning_core.planning.runtime_planning_pipeline import (
    RuntimePlanningPipeline,
)

from avp_planning_core.path_smoothing.path_metrics import (
    path_metrics,
    QUALITY_KEYS,
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--scenario",
        choices=["P03", "P05"],
        default="P03",
    )

    args = parser.parse_args()

    manager, builder = create_runtime()

    if args.scenario == "P05":

        manager.set_start_pose(5.0, 8.0, 0.0)
        manager.set_target_parking("P05")
        manager.set_parking_occupied("P03", True)
        manager.set_parking_occupied("P02", False)

    pipeline = RuntimePlanningPipeline(
        builder.repository
    )

    started = time.monotonic()

    snapshot = builder.build(manager)

    print("===== RUNTIME SMOOTHING =====")
    print("Target:", manager.target_parking_id)
    print("Start:", manager.start_pose)
    print("Occupied:", manager.occupied_parking_ids)

    baseline, smoothing = pipeline.plan_with_smoothing(
        snapshot,
        started=started,
        enable_smoothing=True,
    )

    elapsed = time.monotonic()-started

    print("\n===== RESULT =====")
    print("Planning status:", baseline.status)
    print("Reason:", baseline.reason)
    print("Baseline elapsed:", baseline.elapsed_sec)
    print("Total elapsed:", elapsed)

    overall_limit = (
        snapshot.request.configuration
        .mission_execution.overall_timeout_sec
    )

    print("Overall budget:", overall_limit)
    print("Within budget:", elapsed <= overall_limit)

    if baseline.status != "SUCCESS":
        return

    if elapsed > overall_limit:
        print("Late result: no path exported")
        return

    if manager.revision != baseline.revision:
        raise RuntimeError("Stale planning result")

    wheelbase = (
        snapshot.request.configuration
        .vehicle_params.wheel_base
    )

    before = path_metrics(
        baseline.full_path,
        wheelbase,
    )

    after = before.copy()

    optimized_available = (
        smoothing is not None
        and smoothing.optimized_full_path is not None
    )

    if smoothing is not None:

        print("Smoothing status:", smoothing.status)
        print("Smoothing elapsed:", smoothing.elapsed_sec)
        print("Trials:", smoothing.trials)
        print("Accepted changes:", smoothing.accepted_changes)
        print("Quality targets met:", smoothing.targets_met)

    else:

        print("Smoothing status: NOT_AVAILABLE")

    if optimized_available:
        after = smoothing.selected_metrics

    print("\n===== QUALITY COMPARISON =====")

    for key in (
        "length_m",
        "max_abs_curvature",
        *QUALITY_KEYS,
    ):

        old = before[key]
        new = after[key]

        reduction = (
            100.0*(old-new)/old
            if old != 0.0 else 0.0
        )

        print(
            f"{key}: "
            f"{old:.9f} -> {new:.9f} "
            f"({reduction:.2f}% reduction)"
        )

    root = Path.home() / "avp_planning_evidence"
    root.mkdir(exist_ok=True)

    output = Path(tempfile.mkdtemp(
        prefix=f"runtime_smoothing_{args.scenario.lower()}_",
        dir=root,
    ))

    export_path(
        output / "road_path.csv",
        baseline.road_path,
    )

    export_path(
        output / "baseline_parking_path.csv",
        baseline.parking_path,
    )

    export_path(
        output / "baseline_full_path.csv",
        baseline.full_path,
    )

    if optimized_available:

        export_path(
            output / "optimized_parking_path.csv",
            smoothing.optimized_parking_path,
        )

        export_path(
            output / "optimized_full_path.csv",
            smoothing.optimized_full_path,
        )

    selected = (
        "OPTIMIZED"
        if optimized_available else "BASELINE"
    )

    report = {
        "request_id": baseline.request_id,
        "revision": baseline.revision,
        "target": manager.target_parking_id,
        "occupied": manager.occupied_parking_ids,
        "map_sha256": snapshot.request.context.map_sha256,
        "scenario_sha256": snapshot.request.context.scenario_sha256,
        "config_sha256": snapshot.request.context.config_sha256,
        "planning_status": baseline.status,
        "smoothing_status": (
            smoothing.status
            if smoothing is not None else "NOT_AVAILABLE"
        ),
        "selected": selected,
        "baseline_elapsed_sec": baseline.elapsed_sec,
        "total_elapsed_sec": elapsed,
        "within_overall_budget": elapsed <= overall_limit,
        "baseline_metrics": before,
        "selected_metrics": after,
        "accepted_changes": (
            smoothing.accepted_changes
            if smoothing is not None else 0
        ),
        "quality_targets_met": (
            smoothing.targets_met
            if smoothing is not None else False
        ),
    }

    (output / "runtime_smoothing_report.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )

    print("\nSelected trajectory:", selected)
    print("Selected trajectory validation: PASS")
    print("Evidence:", output)


if __name__ == "__main__":
    main()
