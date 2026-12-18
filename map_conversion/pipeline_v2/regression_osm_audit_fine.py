#!/usr/bin/env python3

import json
import sys
from pathlib import Path


REPORT_NAME = "metadrive_independent_area_access_audit_fine.json"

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


def check_access_direction(access, key):
    section = access[key]

    expected = section["expected_count"]
    audited = section["audited_count"]
    passed = section["passed_count"]
    details = section["details"]

    require(section["passed"] is True, f"{key}: passed flag is false")
    require(expected == audited, f"{key}: audited count mismatch")
    require(passed == expected, f"{key}: passed count mismatch")
    require(len(details) == expected, f"{key}: detail count mismatch")

    for index, item in enumerate(details):
        require(
            item.get("passed") is True,
            f"{key}: detail {index} did not pass",
        )

    return expected


def check_run(name, run_dir):
    path = run_dir / REPORT_NAME
    require(path.is_file(), f"Missing report: {path}")

    with path.open() as stream:
        report = json.load(stream)

    require(report["status"] == "REVIEW_REQUIRED",
            "Unexpected overall status")

    summary = report["summary"]
    scope = report["scope"]

    # Scope completeness
    expected_scope = (
        "object_identity",
        "lanelet_geometry",
        "area_geometry",
        "lanelet_to_lanelet_topology",
        "lanelet_to_area_access",
        "area_to_lanelet_access",
    )

    for key in expected_scope:
        require(scope.get(key) is True, f"Scope disabled: {key}")

    # Object identity
    identity = report["object_identity"]

    require(identity["lanelet_ids_match"] is True,
            "Lanelet IDs do not match")
    require(identity["area_ids_match"] is True,
            "Area IDs do not match")
    require(len(identity["lanelet_ids_missing"]) == 0,
            "Missing Lanelet IDs")
    require(len(identity["lanelet_ids_extra"]) == 0,
            "Unexpected Lanelet IDs")
    require(len(identity["area_ids_missing"]) == 0,
            "Missing Area IDs")
    require(len(identity["area_ids_extra"]) == 0,
            "Unexpected Area IDs")

    require(
        identity["model_lanelet_count"]
        == identity["reloaded_lanelet_count"],
        "Lanelet count mismatch",
    )
    require(
        identity["model_area_count"]
        == identity["reloaded_area_count"],
        "Area count mismatch",
    )

    require(summary["object_identity_pass"] is True,
            "Summary identity check failed")

    # Lanelet geometry
    lanelet_geometry = report["lanelet_geometry"]

    require(lanelet_geometry["passed"] is True,
            "Lanelet geometry failed")
    require(
        lanelet_geometry["max_coordinate_error_m"]
        <= lanelet_geometry["tolerance_m"],
        "Lanelet geometry exceeds tolerance",
    )
    require(
        len(lanelet_geometry["point_count_mismatches"]) == 0,
        "Lanelet point count mismatch",
    )
    require(summary["lanelet_geometry_pass"] is True,
            "Summary Lanelet geometry failed")

    # Area geometry
    area_geometry = report["area_geometry"]

    require(isinstance(area_geometry, list),
            "Area geometry must be a list")
    require(len(area_geometry) == summary["area_count"],
            "Area geometry count mismatch")

    for item in area_geometry:
        area_id = item["area_id"]
        require(item["passed"] is True,
                f"{area_id}: geometry failed")
        require(item["polygon_valid"] is True,
                f"{area_id}: invalid polygon")
        require(item["ring_closed"] is True,
                f"{area_id}: ring is not closed")
        require(item["outer_boundary_count"] == 1,
                f"{area_id}: unexpected outer boundary count")
        require(item["inner_boundary_count"] == 0,
                f"{area_id}: unexpected inner boundary count")
        require(
            item["max_coordinate_error_m"]
            <= 0.001,
            f"{area_id}: coordinate error exceeds 1 mm",
        )

    require(summary["area_geometry_pass"] is True,
            "Summary Area geometry failed")
    require(summary["geometry_audit_pass"] is True,
            "Summary geometry audit failed")

    # Area access geometry
    access = report["area_access_geometry"]

    require(access["status"] == "PASS",
            "Area access status is not PASS")

    l_to_a = check_access_direction(access, "lanelet_to_area")
    a_to_l = check_access_direction(access, "area_to_lanelet")

    require(summary["lanelet_to_area_pass"] is True,
            "Summary L->Area failed")
    require(summary["area_to_lanelet_pass"] is True,
            "Summary Area->L failed")
    require(summary["area_access_pass"] is True,
            "Summary Area access failed")

    # Lanelet-to-Lanelet RoutingGraph topology
    topology = report["lanelet_to_lanelet_topology"]

    require(topology["status"] == "REVIEW_REQUIRED",
            "Unexpected L->L status")
    require(topology["hard_checks_pass"] is True,
            "Topology hard checks failed")

    hard = topology["hard_checks"]

    for key in (
        "routing_graph_valid",
        "no_missing_authoritative_edges",
        "all_extras_in_geometry_only_candidates",
        "all_extras_duplicate_explained",
    ):
        require(hard[key] is True, f"Topology hard check failed: {key}")

    counts = topology["edge_counts"]

    expected = counts["expected_authoritative_edges"]
    actual = counts["actual_following_edges"]
    matched = counts["matched_edges"]
    missing = counts["missing_edges"]
    extra = counts["extra_edges"]
    candidate_extra = counts["extra_edges_in_geometry_only_candidates"]
    outside_extra = counts["extra_edges_outside_geometry_only_candidates"]

    # Edge-count consistency
    require(expected == matched + missing,
            "Expected edge count is inconsistent")
    require(actual == matched + extra,
            "Actual edge count is inconsistent")
    require(missing == 0, "Missing authoritative edges")
    require(outside_extra == 0, "Extra edges outside geometry-only candidates")
    require(candidate_extra == extra,
            "Not all extra edges are geometry-only candidates")

    # RoutingGraph validity
    routing = topology["routing_graph_validity"]

    require(routing["error_count"] == 0,
            "RoutingGraph validity errors exist")
    require(len(routing["errors"]) == 0,
            "RoutingGraph error list is not empty")
    require(hard["routing_graph_valid"] is True,
            "RoutingGraph validity check failed")

    # Duplicate geometry correlation
    correlation = topology["extra_edge_correlation"]

    explained = correlation["duplicate_explained_count"]
    unexplained = correlation["unexplained_count"]

    require(explained == extra,
            "Not all extra edges are duplicate-explained")
    require(unexplained == 0,
            "Unexplained extra edges exist")
    require(len(correlation["details"]) == extra,
            "Extra-edge detail count mismatch")

    for index, item in enumerate(correlation["details"]):
        require(item["in_geometry_only_candidates"] is True,
                f"Extra edge {index}: outside geometry-only candidates")
        require(item["duplicate_explained"] is True,
                f"Extra edge {index}: not duplicate-explained")

    require(
        summary["lanelet_to_lanelet_status"] == "REVIEW_REQUIRED",
        "Summary L->L status mismatch",
    )

    require(summary["lanelet_count"] == identity["model_lanelet_count"],
            "Summary Lanelet count mismatch")
    require(summary["area_count"] == identity["model_area_count"],
            "Summary Area count mismatch")

    return {
        "name": name,
        "lanelets": summary["lanelet_count"],
        "areas": summary["area_count"],
        "expected": expected,
        "actual": actual,
        "extra": extra,
        "l_to_area": l_to_a,
        "area_to_l": a_to_l,
        "explained": explained,
    }


def main():
    results = []
    failures = []

    print("========== OSM AUDIT REGRESSION ==========")

    for name, run_dir in RUNS:
        try:
            result = check_run(name, run_dir)
            results.append(result)
            print(f"[PASS] {name}")
        except Exception as exc:
            failures.append((name, str(exc)))
            print(f"[FAIL] {name}: {exc}")

    print("\n========== SUMMARY ==========")
    print(
        f"{'Map':<6} {'LL':>5} {'Areas':>6} "
        f"{'Expected':>9} {'Actual':>7} {'Extra':>6} "
        f"{'L-A':>6} {'A-L':>6} {'Explained':>10}"
    )

    for r in results:
        print(
            f"{r['name']:<6} {r['lanelets']:>5} {r['areas']:>6} "
            f"{r['expected']:>9} {r['actual']:>7} "
            f"{r['extra']:>6} {r['l_to_area']:>6} "
            f"{r['area_to_l']:>6} {r['explained']:>10}"
        )

    print(f"\nPassed: {len(results)}/{len(RUNS)}")
    print(f"Failed: {len(failures)}/{len(RUNS)}")

    if failures:
        print("\n========== FAILURES ==========")
        for name, message in failures:
            print(f"{name}: {message}")
        return 1

    print("\n[PASS] All nine OSM audit reports passed regression checks.")
    print("[INFO] Overall map status remains REVIEW_REQUIRED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
