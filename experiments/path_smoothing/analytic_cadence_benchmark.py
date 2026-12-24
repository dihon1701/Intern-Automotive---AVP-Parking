#!/usr/bin/env python3

"""Evaluate analytic expansion cadence for steering-aware search."""

import steering_weight_benchmark as benchmark

import avp_planning_core.parking_planner.steering_aware_hybrid_astar_planner as planner_module


CASES = [
    ("A1_C32", True, 0.0, 0.00, 32),
    ("A2_C16", True, 0.0, 0.00, 16),
    ("A3_C32", True, 0.0, 0.05, 32),
    ("A4_C16", True, 0.0, 0.05, 16),
]


def main():
    original_cadence = planner_module.ANALYTIC_CADENCE
    original_cases = benchmark.CASES

    try:
        for case_id, aware, ws, wc, cadence in CASES:

            planner_module.ANALYTIC_CADENCE = cadence

            benchmark.CASES = [
                (case_id, aware, ws, wc)
            ]

            print("\n" + "=" * 60)
            print("ANALYTIC CADENCE EXPERIMENT")
            print("Case:", case_id)
            print("Cadence:", cadence)
            print("=" * 60, flush=True)

            benchmark.main()

    finally:
        planner_module.ANALYTIC_CADENCE = original_cadence
        benchmark.CASES = original_cases

    print("\nB.3.1 CADENCE EXPERIMENT: FINISHED")


if __name__ == "__main__":
    main()
