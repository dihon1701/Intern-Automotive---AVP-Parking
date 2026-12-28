# AVP Planning PoC - Technical Handoff
## Autoware-Inspired Hybrid A* Optimization and Steering Quality

Date: 2026-12-28
Development phases: S1-S8
Status: CLOSED within tested forward-parking scope
Branch: feature/autoware-hybrid-astar-optimization

## 1. Previous checkpoint

Previous handoff:
AVP_Planning_PoC_Technical_Handoff_2026-12-24_G2_closure_review.md

G2 commit: 8e560af
G2 tag: avp-interactive-forward-parking-g2-v1

The G2 implementation remains the protected comparison
baseline and runtime fallback.

This document records incremental development after G2.
Earlier handoff documents are preserved.

## 2. Development objectives

- Reduce unnecessary steering adjustments during search.
- Reduce maximum steering jumps and steering variation.
- Improve forward-parking path quality before smoothing.
- Adapt relevant optimization mechanisms from Autoware.
- Preserve collision and vehicle footprint validation.
- Preserve interactive planning and simulated playback.
- Prepare a stable foundation for future reverse parking.

## 3. Autoware reference

Repository: autowarefoundation/autoware_universe

Reference revision:
ca2ac55cd3c9f331bbdc0419b88bca56d3b46c00

Reference package:
planning/autoware_freespace_planning_algorithms

Reference implementation:
src/astar_search.cpp

The AVP implementation adapts selected mechanisms from
Autoware while retaining its existing Python architecture,
Lanelet2 map, kinematic model and continuous collision checker.

It is not a complete port of Autoware.

## 4. S1 - Steering-aware state benchmark

A four-dimensional search key including previous steering
was evaluated.

P03 baseline:
- State dimensions: 3
- Expanded states: 641
- Steering TV: 481.285 deg
- Search result: SUCCESS

Four-dimensional variants exceeded the 60-second search budget.

Decision:
Do not use steering as an additional discretized state
dimension in the selected forward-parking configuration.

## 5. S2 - Steering-aware three-dimensional search

Preserve previous steering in the search node while
retaining the discretized state key (x, y, yaw).

Introduce steering magnitude and steering change penalties.

Selected experimental weights:
- Steering weight: 0.5
- Steering change weight: 0.25

P03 result:
- Expanded states: 2038
- Elapsed time: 25.914 s
- Steering TV: 220.589 deg
- Collision validation: PASS

The result demonstrates that steering-aware search costs
can reduce steering variation before path smoothing.

## 6. S3 - Autoware-inspired distance heuristic

Implemented:
- Request-bound occupancy grid.
- Euclidean Distance Transform.
- Eight-neighbor Dijkstra distance map.
- Vehicle half-width clearance filtering.
- Weighted Dijkstra and Reeds-Shepp heuristic.
- Shared deadline and cancellation support.

Heuristic weight: 2.0

P03 distance map:
- Resolution: 0.25 m
- Grid shape: 83 x 139
- Total cells: 11537
- Reachable cells: 5629
- Build time: approximately 0.35 s

S3-T2:
- Expanded states: 961
- Search time: 14.860 s
- Steering TV: 280.749 deg
- Search result: SUCCESS

The weighted heuristic improves search guidance but does
not guarantee a globally optimal path.

## 7. S4 - Additional motion costs

### 7.1 Goal lateral distance cost

Selected lateral weight: 5.0
Near-goal distance: 3.0 m

The cost encourages alignment with the target parking
orientation and lateral position.

P03:
- Steering TV: 280.749 -> 180.482 deg
- Maximum steering jump: 60.161 -> 40.107 deg
- Expanded states: 961 -> 888
- Collision and goal containment: PASS

Decision: ENABLED in selected configuration.

### 7.2 Obstacle distance cost

Implemented nearest-obstacle distance and angle lookup
using the EDT feature transform.

Experimental obstacle weight: 1.75
Cost-free distance: 1.0 m

P03:
- Sampled minimum clearance: 0.600 -> 0.615 m
- Steering TV: 180.482 -> 200.535 deg
- Search time: 14.091 -> 25.871 s

Decision:
Keep the feature available but disable it in A1.
Continuous collision checking remains enabled.

## 8. S5 - Adaptive motion expansion

Implemented optional adaptive expansion distance based on
goal distance and obstacle clearance.

Expansion range: 0.5 - 1.395 m

P03 adaptive variant:
- Expanded states: 110
- Elapsed time: 3.720 s
- Steering TV: 140.375 deg

However, subsequent multi-scenario tests demonstrated
inconsistent performance and path quality.

Decision:
Retain adaptive expansion as an experimental option.
Use fixed expansion for the selected runtime configuration.

## 9. S6 - Search policy benchmark

Evaluated:
- AVP_ANALYTIC
- AVP_LATTICE
- AUTOWARE_LATTICE

P03 adaptive-expansion benchmark:
- AVP_ANALYTIC: 3.767 s, 110 expanded states.
- AVP_LATTICE: 3.350 s, 110 expanded states.
- AUTOWARE_LATTICE: 21.084 s, 738 expanded states.

All three produced the same path in this benchmark.

Decision:
Select AVP_LATTICE for the primary forward parking search.
Retain other policies for experiments and applicable fallback.

## 10. S7 - Selected A1 configuration

Configuration name: A1_FIXED_LATTICE

- State key: 3D
- Previous steering: PRESERVED
- Steering weight: 0.5
- Steering change weight: 0.25
- Weighted Dijkstra/RS heuristic: 2.0
- Goal lateral weight: 5.0
- Obstacle distance weight: 0.0
- Adaptive expansion: DISABLED
- Fixed expansion distance: 0.5 m
- Search policy: AVP_LATTICE
- Primary parking analytic expansion: DISABLED
- Motion policy: FORWARD_ONLY

The configuration was selected from benchmark evidence,
not by assuming every Autoware optimization improves this
particular AVP environment.

Multi-scenario runtime regression: 10/10 PASS.


## 11. S8 - Runtime integration

A1 is integrated as the primary planner for normal
forward-parking search.

Preserved:
- G2 normal fallback, limited to one attempt per request.
- Reference-assisted parking.
- Forward-only validation.
- Shared planning deadline.
- Full path collision validation.
- Goal footprint containment.
- Existing path smoothing.
- Interactive planning worker and session architecture.

Interactive configuration:
- Hybrid A* search timeout: 60 s
- Overall mission timeout: 70 s

Runtime integration regression: 6/6 PASS.

Forced primary-planner failure confirmed the G2 fallback
mechanism. Natural timeout fallback was not exhaustively tested.

The P12 off-heading reference-assisted case remains handled
by the retained reference-assisted mechanism.

## 12. Final comparative path quality

All 12 evaluated trajectories passed collision and target
footprint validation in the tested static scenarios.

### 12.1 Summary

| Target | Planner | Length (m) | Steering TV (deg) | Max jump (deg) | Steering count |
|---|---|---:|---:|---:|---:|
| P03 | G2 baseline | 17.198 | 481.285 | 80.214 | 9 |
| P03 | G2 smoothed | 17.218 | 236.997 | 40.107 | 5 |
| P03 | A1 baseline | 17.000 | 180.482 | 40.107 | 7 |
| P03 | A1 smoothed | 17.004 | 89.730 | 15.478 | 3 |
| P10 | G2 baseline | 17.698 | 481.285 | 80.214 | 9 |
| P10 | G2 smoothed | 17.718 | 236.997 | 40.107 | 5 |
| P10 | A1 baseline | 17.500 | 180.482 | 40.107 | 7 |
| P10 | A1 smoothed | 17.504 | 89.730 | 15.478 | 3 |
| P12 | G2 baseline | 12.000 | 421.124 | 60.161 | 8 |
| P12 | G2 smoothed | 11.812 | 155.950 | 26.958 | 6 |
| P12 | A1 baseline | 11.500 | 180.482 | 40.107 | 7 |
| P12 | A1 smoothed | 11.504 | 89.730 | 15.478 | 3 |

### 12.2 A1 baseline versus A1 smoothed

Across P03, P10 and P12:
- Steering count: 7 -> 3
- Steering count reduction: 57.14%
- Steering TV: 180.482 -> 89.730 deg
- Steering TV reduction: 50.28%
- Maximum steering jump: 40.107 -> 15.478 deg
- Maximum steering jump reduction: 61.41%
- Path length increase: approximately 0.004 m

### 12.3 G2 baseline versus A1 smoothed

P03 and P10:
- Steering TV reduction: 81.36%
- Steering count reduction: 66.67%

P12:
- Steering TV reduction: 78.69%
- Steering count reduction: 62.50%

These are scenario-specific measured improvements.

### 12.4 Goal accuracy trade-off

A1 solutions terminate inside the configured goal tolerance.

Observed A1 endpoint errors:
- Position: approximately 0.086524 m
- Yaw: approximately 0.525757 deg

Path smoothing preserves the accepted baseline endpoint.

G2 analytic solutions reached effectively exact goal poses
for P03 and P10. The accuracy trade-off must remain visible
when reporting the optimization results.

## 13. S8.5 - Steering count metric

Added to:
path_smoothing/path_metrics.py

Output keys:
- steering_count
- steering_count_threshold_deg

Definition:
Count meaningful directional steering adjustments using
the signed steering-angle profile.

Steering angle:
delta = atan(wheelbase * curvature)

Selected threshold: 2.0 deg

Evaluation rules:
- Continuous adjustment in the same direction is one event.
- Returning steering toward neutral can be another event.
- Sub-threshold fluctuations are ignored.
- Terminal stationary point is excluded.
- Artificial start or terminal steering centering is not added.

The metric is not a raw sample-to-sample change count,
nor an actual actuator measurement.

Validation:
- Core unit tests: 9/9 PASS.
- Evidence replay: 12/12 PASS.
- Duplicate-sample invariance: PASS.
- Subdivision invariance for tested profiles: PASS.
- Threshold sensitivity tested at 1, 2, 3 and 5 deg.
- All evaluated counts stable between 2 and 5 deg.
- Existing Steering TV values preserved.
- Smoothing quality acceptance keys unchanged.

## 14. S8.6 - ROS2 and RViz2 integration

Planning status JSON includes:
- threshold_deg
- baseline
- optimized
- active
- reduction
- reduction_pct

Status unit tests: 9/9 PASS.

Unavailable or stale values use null in JSON and N/A in UI.
Zero is preserved as a valid steering count.
Negative reduction is supported.
Scenario revision matching is applied.

PlanningControlPanel:
- Steering threshold.
- Baseline and optimized steering counts.
- Reduction and reduction percentage.
- Active trajectory steering count.

VehicleStatePanel:
- Steering count added to Path Quality Comparison.
- Eight metric rows and four comparison columns.
- Content-based table dimensions.
- Compact labels with original measurement units.
- Existing numeric precision preserved.

The UI displays values calculated by Python Planning Core.
No duplicated steering-count calculation is introduced in C++.

Final interactive regression:
- P03 without smoothing: PASS.
- P03 with smoothing: PASS.
- Active baseline selection: PASS.
- Active optimized selection: PASS.
- P10 with smoothing: PASS.
- P12 with smoothing: PASS.
- Scenario change and stale metrics: PASS.
- Scenario reset: PASS.

Final interactive verdict: 8/8 PASS, user-confirmed.

RViz2 build: PASS.
Quality table layout: user-approved.


## 15. Reproducibility and evidence

Evidence root:
~/avp_planning_evidence/path_smoothing/

Benchmark directories:
- s1_steering_benchmark_d34ceiqb
- s2_steering_3d_benchmark_1hqtt3vp
- s3_autoware_heuristic_benchmark_w6jfra9y
- s4_lateral_cost_benchmark_n17rlay6
- s4_obstacle_cost_benchmark_p7nqw_tb
- s5_adaptive_expansion_benchmark_4zkcoagx
- s6_search_policy_benchmark_886uqjpk
- s7_configuration_ablation_3ib0xt4c
- s7_runtime_preflight__eg0q76m
- s7_runtime_regression_i9VR1O
- s8_integration_qI73YZ
- s8_steering_analysis_iBuHf8
- s8_steering_count_eff44W

Key comparative artifacts:
- steering_summary.csv
- steering_count_summary.csv
- steering_events.csv
- P03_steering_analysis.png
- P10_steering_analysis.png
- P12_steering_analysis.png
- Exported G2 and A1 baseline/smoothed path CSV files.

Evidence directories are external to the Git repository.
They should be retained separately.

ROS distribution: Jazzy
Python: 3.12
ROS_DOMAIN_ID used for interactive tests: 95

Final UI build:
~/avp_builds/s8_quality_layout_v1

RViz configuration:
experiments/interactive_planning/drop_off_interactive.rviz

## 16. Modified implementation components

Planning core:
- parking_planner/motion_primitive.py
- parking_planner/steering_aware_hybrid_astar_planner.py
- parking_planner/autoware_distance_heuristic.py
- parking_planner/autoware_distance_map.py
- parking_planner/autoware_expansion_distance.py
- parking_planner/autoware_motion_cost.py
- path_smoothing/path_metrics.py
- planning/runtime_planning_pipeline.py

Interactive simulation:
- experiments/interactive_planning/interactive_planning_node.py
- experiments/interactive_planning/drop_off_interactive.rviz

RViz plugins:
- src/planning_control_panel.cpp
- src/vehicle_state_panel.cpp

## 17. Known limitations

- Results apply to tested static simulation scenarios.
- Forward-only motion policy remains active.
- Same-side parking remains pending.
- Reverse parking remains pending.
- Retrieval and pickup execution remain pending.
- Dynamic obstacles are outside the current scope.
- Weighted search does not guarantee global optimality.
- Three-dimensional state discretization merges states
  that may have different previous steering values.
- Steering profiles remain piecewise-defined after smoothing.
- Actuator steering-rate feasibility and continuous-time
  vehicle control have not been certified.
- The steering count threshold is an AVP project metric,
  not an Autoware standard.
- Real-world vehicle safety and deployment readiness
  have not been demonstrated.

## 18. Next development phase

Reverse parking development should begin from a dedicated
feature branch after preserving this checkpoint.

Planned technical work:
1. Audit current forward-only assumptions.
2. Introduce signed-distance forward/reverse primitives.
3. Extend motion direction and gear-change search costs.
4. Define reverse parking goal poses from vehicle geometry.
5. Validate continuous collision checking in both directions.
6. Implement forward/reverse path reconstruction.
7. Evaluate curvature and steering metrics across gear changes.
8. Integrate reverse parking in the runtime pipeline.
9. Extend RViz playback and motion direction selection.
10. Perform regression tests for retained forward parking.

Prefer relevant Autoware mechanisms while preserving the
existing AVP validation architecture.

Forward parking regression must remain a required acceptance
criterion during reverse parking development.

## 19. Closure decision

S1-S8: CLOSED within the tested forward-parking scope.

S9 source preservation:
Checkpoint tag: avp-autoware-inspired-forward-parking-s8-v1

Verify the associated commit through the annotated Git tag.

Reverse parking: PENDING.
Same-side parking: PENDING.
Vehicle retrieval/pickup: PENDING.

END OF S8 TECHNICAL HANDOFF
