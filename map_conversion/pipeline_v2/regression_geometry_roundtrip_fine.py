#!/usr/bin/env python3

import json
import sys
from pathlib import Path

REPORT_NAME = "metadrive_independent_area_access_audit_fine.json"
AREA_TOLERANCE_M = 1e-3

RUNS = [
    ("M00", Path.home() / "metadrive_phase3_runs/P3_5_orchestrator_M00_01"),
    ("M01", Path.home() / "metadrive_phase2_runs/M01_parking_count_v2"),
    ("M02", Path.home() / "metadrive_phase2_runs/M02_radius"),
    ("M03", Path.home() / "metadrive_phase2_runs/M03_length"),
    ("M04", Path.home() / "metadrive_phase2_runs/M04_lane_width"),
    ("M05", Path.home() / "metadrive_phase2_runs/M05_start_position"),
    ("M06", Path.home() / "metadrive_phase2_runs/M06_repeated_parking"),
    ("M07", Path.home() / "metadrive_phase2_runs/M07_exit_length"),
    ("M08", Path.home() / "metadrive_phase2_runs/M08_deterministic_repeat"),
]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def audit_geometry(name, run_dir):
    path = run_dir / REPORT_NAME
    require(path.is_file(), f"Missing report: {path}")

    report = json.loads(path.read_text())

    identity = report["object_identity"]
    lanelet = report["lanelet_geometry"]
    areas = report["area_geometry"]

    require(identity["lanelet_ids_match"] is True,
            "Lanelet identity mismatch")
    require(identity["area_ids_match"] is True,
            "Area identity mismatch")

    require(lanelet["passed"] is True, "Lanelet geometry failed")
    require(lanelet["compared_points"] > 0,
            "No Lanelet geometry points compared")
    require(lanelet["max_coordinate_error_m"] <= lanelet["tolerance_m"],
            "Lanelet round-trip error exceeds tolerance")
    require(not lanelet["point_count_mismatches"],
            "Lanelet point count mismatch")

    require(len(areas) == identity["model_area_count"],
            "Area count mismatch")

    max_area_error = 0.0
    max_area_difference = 0.0
    total_area_vertices = 0

    for area in areas:
        area_id = area["area_id"]

        require(area["passed"] is True,
                f"{area_id}: geometry failed")
        require(area["polygon_valid"] is True,
                f"{area_id}: invalid polygon")
        require(area["ring_closed"] is True,
                f"{area_id}: ring not closed")
        require(area["outer_boundary_count"] == 1,
                f"{area_id}: outer boundary count mismatch")
        require(area["inner_boundary_count"] == 0,
                f"{area_id}: unexpected inner boundary")
        require(
            area["normalized_vertex_count"] == area["expected_vertex_count"],
            f"{area_id}: normalized vertex count mismatch",
        )
        require(
            area["reloaded_raw_point_count"] >= area["normalized_vertex_count"],
            f"{area_id}: invalid reloaded point count",
        )
        require(
            area["max_coordinate_error_m"] <= AREA_TOLERANCE_M,
            f"{area_id}: coordinate error exceeds 1 mm",
        )

        max_area_error = max(
            max_area_error, area["max_coordinate_error_m"]
        )
        max_area_difference = max(
            max_area_difference, area["absolute_area_difference_m2"]
        )
        total_area_vertices += area["normalized_vertex_count"]

    return {
        "name": name,
        "lanelet_count": identity["model_lanelet_count"],
        "area_count": identity["model_area_count"],
        "lanelet_points": lanelet["compared_points"],
        "lanelet_error": lanelet["max_coordinate_error_m"],
        "area_vertices": total_area_vertices,
        "area_error": max_area_error,
        "area_difference": max_area_difference,
    }


def main():
    results = []
    failures = []

    print("========== GEOMETRY ROUND-TRIP REGRESSION ==========")

    for name, run_dir in RUNS:
        try:
            result = audit_geometry(name, run_dir)
            results.append(result)
            print(
                f"[PASS] {name} | "
                f"Lanelet max error={result['lanelet_error']:.12g} m | "
                f"Area max error={result['area_error']:.12g} m"
            )
        except Exception as exc:
            failures.append((name, str(exc)))
            print(f"[FAIL] {name}: {exc}")

    print("\n========== AGGREGATE ==========")

    if results:
        print("Maps passed:", len(results), "/", len(RUNS))
        print(
            "Maximum Lanelet coordinate error:",
            f"{max(r['lanelet_error'] for r in results):.12g} m",
        )
        print(
            "Maximum Area coordinate error:",
            f"{max(r['area_error'] for r in results):.12g} m",
        )
        print(
            "Maximum absolute Area difference:",
            f"{max(r['area_difference'] for r in results):.12g} m²",
        )
        print(
            "Total Lanelet points compared:",
            sum(r["lanelet_points"] for r in results),
        )
        print(
            "Total normalized Area vertices:",
            sum(r["area_vertices"] for r in results),
        )

    print("Failures:", len(failures))

    if failures:
        for name, message in failures:
            print(f"[FAIL DETAIL] {name}: {message}")
        return 1

    print("\n[PASS] Geometry round-trip regression passed for all maps.")
    print("[INFO] Lanelet tolerance is report-defined; Area tolerance is 1 mm.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
