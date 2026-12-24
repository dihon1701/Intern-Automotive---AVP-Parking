# AVP Planning PoC — Technical Handoff

## RS-R06.1 Closure Review

## 1. Document Identity

- Project: Automated Valet Parking (AVP)
- Review date: 2026-12-23
- Step: RS-R06.1
- Component: Vehicle State Panel and Playback Control
- Implementation status: COMPLETE
- Technical validation status: PASS
- User approval status: APPROVED
- Formal closure status: PENDING FINAL CHECKPOINT
- ROS distribution: ROS 2 Jazzy
- Visualization environment: RViz2

## 2. Executive Summary

RS-R06.1 extends the existing certified P03 forward parking trajectory replay with an RViz2 Vehicle State Panel and interactive playback controls.

The implementation allows the operator to inspect simulated vehicle telemetry, start playback, pause and resume playback, reset the vehicle to its initial pose, and replay the certified trajectory without restarting RViz2.

The RViz2 plugin was built successfully in an isolated external build directory.

Backend service tests, operator-confirmed GUI tests, repeated playback regression and visual confirmation were completed successfully.

All 59 protected planning fingerprints and all three certified trajectory CSV hashes matched their recorded baseline values.

Three completed runs in the official GUI evidence session reached the same certified final pose with zero reported goal errors and zero final speed.

The implementation remains an evidence replay and visualization component. It does not constitute a production vehicle controller or a new planning certification.

## 3. Project Context

The current AVP Planning PoC uses a directly generated Lanelet2 parking map.

The existing certified forward parking mission targets parking space P03.

RS-R06.1 builds upon the existing RS-R06 certified trajectory replay without modifying the certified trajectory or re-executing the planning algorithm.

Approved Planning Foundation and parking map design artifacts remain outside the authorized modification scope.

This handoff does not supersede historical PP01 through PP06 handoff documents.

## 4. Completed Deliverables

| Deliverable | Status |
|---|---|
| Certified P03 trajectory visualization | COMPLETE |
| RViz2 Vehicle State Panel | COMPLETE |
| Sixteen telemetry fields | COMPLETE |
| Playback progress bar | COMPLETE |
| Start / Resume control | COMPLETE |
| Pause control | COMPLETE |
| Reset control | COMPLETE |
| Replay control | COMPLETE |
| ROS 2 playback services | COMPLETE |
| Playback state machine | COMPLETE |
| Per-run evidence generation | COMPLETE |
| Selective RViz2 plugin build | PASS |
| Backend functional validation | PASS |
| GUI functional validation | PASS |
| Repeated playback regression | PASS |
| Protected baseline integrity | PASS |
| Visual confirmation | PASS |
| User approval | APPROVED |

## 5. System Architecture

The implementation consists of:

1. Certified planning checkpoint and trajectory CSV files.
2. Python certified replay node.
3. ROS 2 topics, services and transforms.
4. C++ RViz2 Vehicle State Panel.

The replay node consumes certified trajectory evidence as read-only input.

Vehicle poses are reconstructed along the certified trajectory using the existing kinematic bicycle model.

The panel subscribes to simulated telemetry and sends asynchronous playback commands through ROS 2 services.

Playback operations do not invoke the planning pipeline.

The map visualizer, path markers, vehicle markers and map-to-base_link transform remain available throughout playback operations.

## 6. Repository and Implementation Paths

Repository root:

~/Automated-Valet-Parking/

ROS 2 workspace:

~/Automated-Valet-Parking/ros2_ws/

RViz2 plugin package:

ros2_ws/src/avp_rviz_plugins/

| Relative file | Responsibility |
|---|---|
| CMakeLists.txt | Plugin build configuration |
| package.xml | Package dependencies |
| plugin_description.xml | RViz2 plugin registration |
| rviz/vehicle_state.rviz | Visualization configuration |
| scripts/replay_with_panel.py | Certified replay and playback services |
| src/vehicle_state_panel.cpp | Vehicle telemetry and playback control GUI |

Four files were modified during the playback-control extension:

- CMakeLists.txt
- package.xml
- scripts/replay_with_panel.py
- src/vehicle_state_panel.cpp

The plugin description and RViz2 configuration remained unchanged relative to the pre-playback backup.

No unexpected package differences were identified during backup comparison.

## 7. ROS 2 Runtime Interfaces

### 7.1 Principal Nodes

- /avp_p03_certified_replay
- /avp_planning_map_visualizer
- /avp_vehicle_state_panel
- /rviz

### 7.2 Topics

| Topic | Message type |
|---|---|
| /avp/planning/map_markers | visualization_msgs/msg/MarkerArray |
| /avp/planning/path_markers | visualization_msgs/msg/MarkerArray |
| /avp/planning/vehicle_markers | visualization_msgs/msg/MarkerArray |
| /avp/planning/vehicle_telemetry | std_msgs/msg/String |
| /tf | tf2_msgs/msg/TFMessage |

Telemetry uses an ordered JSON array containing 16 string fields.

The transform uses map as its parent frame and base_link as its child frame.

The vehicle reference point is the rear axle center.

### 7.3 Playback Services

All services use std_srvs/srv/Trigger.

| Service | Function |
|---|---|
| /avp/playback/start | Start or resume playback |
| /avp/playback/pause | Pause active playback |
| /avp/playback/reset | Return to the initial pose and wait |
| /avp/playback/replay | Reset and schedule automatic playback |

### 7.4 Playback States

- WAITING
- RUNNING
- PAUSED
- COMPLETE

AUTO_WAIT is an internal automatic-start state represented as WAITING in telemetry.

## 8. Build and Runtime Instructions

### 8.1 Existing Verified Build

Build directory:

~/avp_builds/rs_r06_1_control_gwX7oQ/

Installed shared library:

~/avp_builds/rs_r06_1_control_gwX7oQ/install/avp_rviz_plugins/lib/libvehicle_state_panel.so

SHA256:

5c0a4244513cc13b5009c9697b622a96afa1dc8c1cbad7def17300dc4642d9e9

The selective build completed successfully with one package built.

A non-blocking FreeImage discovery warning was observed.

### 8.2 Launch Using the Existing Verified Build

Execute from a fresh terminal:

```bash
cd ~/Automated-Valet-Parking

source /opt/ros/jazzy/setup.bash

export BUILD="$HOME/avp_builds/rs_r06_1_control_gwX7oQ"

source "$BUILD/install/local_setup.bash"

export ROS_DOMAIN_ID=93
export PYTHONDONTWRITEBYTECODE=1

ros2 pkg prefix avp_rviz_plugins

/usr/bin/python3 -B \
  "$PWD/ros2_ws/src/avp_rviz_plugins/scripts/replay_with_panel.py"
```

The existing certified evidence and protected source files must remain available at their expected paths.

The replay script verifies the certified inputs before playback.

The script launches RViz2 and manages the replay and map visualization nodes.

### 8.3 Selective Rebuild Procedure

Use this procedure only when a rebuild is required and authorized.

```bash
cd ~/Automated-Valet-Parking

source /opt/ros/jazzy/setup.bash

export PYTHONDONTWRITEBYTECODE=1

mkdir -p "$HOME/avp_builds"

export BUILD="$(mktemp -d \
  "$HOME/avp_builds/rs_r06_1_control_XXXXXX")"

colcon --log-base "$BUILD/log" build \
  --base-paths "$PWD/ros2_ws/src/avp_rviz_plugins" \
  --packages-select avp_rviz_plugins \
  --build-base "$BUILD/build" \
  --install-base "$BUILD/install" \
  --event-handlers console_direct+
```

A newly generated build is not automatically equivalent to the verified build.

Record its fingerprints and repeat the applicable validation before treating it as a new approved baseline.

## 9. Operator Instructions

After RViz2 starts, the replay node automatically schedules playback when the required visualization subscribers are available.

The nominal automatic startup delay is three seconds.

The operator may use the Playback Control section:

| Button | Behavior |
|---|---|
| Start / Resume | Start from WAITING or resume from PAUSED |
| Pause | Freeze active playback progress |
| Reset | Return to the initial pose and remain stationary |
| Replay | Return to the initial pose and schedule another traversal |

The operator does not need to close RViz2 between completed playback runs.

The nominal moving speed is 1.0 m/s.

Waiting, paused and completed states publish stationary simulated vehicle states.

Each completed run produces an individual evidence JSON.

## 10. Certified Mission and Final Results

| Property | Value |
|---|---|
| Map ID | avp_parking_v1 |
| Map version | 1.0.0 |
| Scenario ID | avp_parking_v1_default |
| Target parking | P03 |
| Parking mode | FORWARD |
| Motion policy | FORWARD_ONLY |
| Start pose | (4.0, 8.0, 0.0) |
| Expected goal pose | (15.5, 15.655, pi/2) |
| Certified path length | 17.19780987184582 m |
| Road path points | 26 |
| Parking path points | 65 |
| Full path points | 90 |
| Completed official GUI evidence runs | 3 |

Verified final vehicle pose:

- X: 15.500000107069697 m
- Y: 15.655000431494424 m
- Yaw: 1.5707963268002672 rad
- Final speed: 0.0 m/s
- Goal position error: 0.0 m
- Goal yaw error: 0.0 rad

The reported goal errors are relative to the certified evidence goal.

All three completed runs produced identical final vehicle states.

## 11. Validation Summary

| Validation group | Result |
|---|---|
| Selective plugin build | PASS |
| Backend service validation | PASS |
| GUI functional validation | PASS |
| Playback state transitions | PASS |
| Final playback regression | PASS |
| Protected planning fingerprints | 59/59 MATCH |
| Certified trajectory CSV fingerprints | 3/3 MATCH |
| Completed playback runs | 3/3 PASS |
| Local integration acceptance criteria | 15/15 PASS |
| Visual confirmation | PASS |
| User approval | APPROVED |

The validation results combine automated evidence verification and operator-confirmed functional tests.

No new persistent Planning Foundation pytest cases are claimed.

Dedicated fault-injection tests for stale telemetry and service timeouts were not recorded.

## 12. Evidence Inventory

### 12.1 Certified Planning Evidence

Directory:

~/avp_planning_evidence/geometry_guided_jt4vmx12/

Original checkpoint:

geometry_guided_verified.json

SHA256:

101f6d78a03482e272fa072a2b968bebfe97e6af7ac6c1a1ec2c6331bf65ff04

| Certified CSV | SHA256 |
|---|---|
| road_path.csv | eec61c3776b9d3d1c79469d3e223014dcd44f6ea1147c8fe7ed5b5d795167750 |
| parking_path.csv | aad0cc47853e1dc8a87226ef08e9ae56cf63687a61eb239f5cff86d590837162 |
| full_path.csv | af8ff9de60c9394436a383641cb66d74bd61d0e1275c6caec4f5a85c56270321 |

### 12.2 Backend Evidence

Directory:

~/avp_planning_evidence/rs_r06_1_panel_9x1p4ujz/

Three completed backend playback runs were recorded.

### 12.3 Official Closure Evidence

Directory:

~/avp_planning_evidence/rs_r06_1_panel_w33antvo/

| Evidence file | SHA256 |
|---|---|
| playback_run_001.json | 9071adb50a0de99415b7e6cc26ef30f1c5db516de7e5f367acb468b1da6994b5 |
| playback_run_002.json | 702e471653dae012af032af13b17d2bba3613d22aa82d7c64c42fcef7bf003c7 |
| playback_run_003.json | a922f94a504a0d231d9f2e5d050861c93d3adcd22fd91a3538fada0d91550339 |
| rs_r06_1_panel_verified.json | 6be206cf8ede34e54f4ea4362a2e8cdc00b31ebac9f85d4c414483cf81790e11 |
| rs_r06_1_rviz_complete.png | 0aab7a3712cf68f85decb466696011b51c59390fa300ca2b831e022ff5334278 |

The directory additionally contains rviz_output.log.

Historical evidence files shall remain unchanged.

Per-run JSON files do not independently record GUI command provenance. GUI validation also relies on operator confirmation, terminal logs and visual evidence.

## 13. Source Fingerprints

The following fingerprints were recorded during closure preparation.

| Relative file within avp_rviz_plugins | SHA256 |
|---|---|
| CMakeLists.txt | 60db331684ca4d7cfb9178edeb220d3d8ca347f39939b6c61dac08050a6166d2 |
| package.xml | fb5aea7593099b5c567711d10c7a843152547fef85349d70516e0ced58edaf43 |
| plugin_description.xml | 8669cffd3a0f6258a6351e1dc8aafbdf9c1c00332b06fe55771ca294a792c433 |
| rviz/vehicle_state.rviz | e682b8ac32e1c3080f17cfdd8613b99b3d06b2672a4db361a4e5d789fc549adf |
| scripts/replay_with_panel.py | 61d911cce517534c1637632935ec7761b4462f89df13e60b46610784396524a1 |
| src/vehicle_state_panel.cpp | a2e124fd3adcf28fcbd49b6a7da14642bcfe7976706aed405a5124999d592ab1 |

These fingerprints shall be checked again during final integrity verification.

## 14. Documentation References

### 14.1 Design Document

docs/design/avp_rviz_playback_design.md

SHA256:

ec7e6a10eca8443fe81a65902615161f1426e008c4c10df6d95ac4a506f5ad78

### 14.2 Validation Document

docs/validation/rs_r06_1_playback_validation.md

SHA256:

54adcd996ae213bc90cf686a2d05767188f22078350dfedbaede7026774bd1a3

### 14.3 Existing Documents

- docs/design/avp_parking_v1_design.md
- docs/validation/planning_regression_matrix.md
- Existing PP01 through PP06 technical handoff documents.

RS-R06.1 documentation is maintained separately from the historical approved planning baseline documentation.

## 15. Backup and Repository State

### 15.1 Pre-Playback Backup

~/avp_backups/rs_r06_1_before_playback_20261223_083253/

### 15.2 Backend-Pass Backup

~/avp_backups/rs_r06_1_backend_pass_20261223_085815/

The backups provide recovery references for the RViz2 plugin implementation.

### 15.3 Git State

Recorded HEAD:

e221ddc Initial commit: Automated Valet Parking project

Several project packages, maps, scripts and documentation directories remain untracked.

No Git milestone commit or tag has been established for RS-R06.1.

Git status alone is insufficient to establish the integrity of untracked files.

The recorded SHA256 fingerprints and backup comparisons provide the current integrity references.

Git staging and milestone versioning shall be handled separately.

## 16. Known Limitations and Technical Debt

- The replay system is not a closed-loop vehicle controller.
- Vehicle telemetry is simulated rather than measured.
- Playback uses nominal constant speed without acceleration and braking dynamics.
- AUTO_WAIT is exposed as WAITING, which may temporarily enable a Start command that the backend rejects.
- Dedicated stale-telemetry and service-timeout fault-injection tests remain unrecorded.
- A service timeout does not guarantee cancellation of a server-side operation.
- Per-run JSON does not independently identify GUI or terminal command origin.
- Historical replay report status alone is insufficient to establish successful per-run integrity verification.
- The current mission is limited to certified P03 forward parking in a static scene.
- Reverse parking and unparking are not implemented by RS-R06.1.
- Dynamic obstacle handling and online replanning are outside the current scope.
- Autoware compatibility has not been established.
- Git-based milestone versioning remains incomplete.

The historical panel checkpoint retains PENDING_USER_REVIEW to preserve its original fingerprint.

User approval and visual confirmation are recorded separately in closure documentation.

The historical workspace_rebuilt field refers to replay execution, not the selective RViz2 plugin integration build.

The historical production_modified field refers to the protected planning scope, not the intentionally modified RViz2 plugin.

## 17. Future Development Direction

After formal closure of RS-R06.1, subsequent development may address:

1. Review the certified forward parking planning baseline and remaining roadmap requirements.
2. Define the departure mission from the parked vehicle pose to a requested pickup pose.
3. Establish departure motion policy, maneuver constraints and acceptance criteria.
4. Implement and validate departure planning separately from certified arrival replay.
5. Extend visualization to support newly validated mission paths.
6. Prepare the required interfaces for future Autoware integration.

The existing map design identifies the default pickup pose as (29.0, 8.0, 0.0) on lanelet 105.

This pickup pose is a design reference, not evidence of a certified departure trajectory.

The exact next milestone identifier and implementation scope require roadmap review and explicit approval.

RS-R06.1 closure does not authorize new planning modifications.

## 18. Closure Requirements

The remaining formal closure actions are:

1. Record the SHA256 fingerprint of this technical handoff document.
2. Create a separate final closure checkpoint JSON.
3. Verify all recorded source, build, documentation and evidence fingerprints.
4. Reconfirm the original certified checkpoint, all 59 protected fingerprints and all three certified trajectory CSV hashes.
5. Record the final integrity verification result.
6. Declare RS-R06.1 formally closed only after successful verification.

Existing historical checkpoint and evidence files shall not be overwritten.

## 19. Handoff Conclusion

RS-R06.1 implementation is complete.

Technical validation and operator acceptance have passed within the defined certified trajectory replay scope.

The verified implementation supports vehicle telemetry visualization and interactive repeated playback without restarting RViz2.

The certified planning baseline remains preserved according to the recorded integrity checks.

Formal closure remains pending the final closure checkpoint and final integrity verification.

No new planning certification, production controller approval or Autoware compatibility claim is implied.



---

# Development Handoff - G.2 Closure

Date: 2026-12-24

## 1. Current project status

Development branch: feature/path-quality-improvement

Baseline commit: f92fe36

Baseline tag: avp-path-quality-baseline-v1

Current checkpoint: G.2 Drop-off Integration.

Next task: G.3.1 Same-side Forward Parking Diagnosis.

The user has temporarily paused algorithm development
to prepare a weekly technical report.

This section supersedes historical continuation
instructions in the preceding handoff.

## 2. Project scope

- ROS 2 Jazzy and Lanelet2.
- Kinematic bicycle model.
- Hybrid A* parking planning.
- Reeds-Shepp and Dubins analytic connections.
- Continuous collision checking.
- Forward-only parking.
- Static parked-vehicle obstacles.
- RViz2 interactive planning and playback.

Reverse parking, vehicle retrieval and Autoware
integration remain future tasks.

## 3. Path quality improvement

Implemented constant-curvature arc representation,
dynamic path metrics and constrained local arc
optimization.

Optimization preserves:

- Forward-only motion.
- Maximum curvature limit.
- Baseline start and endpoint.
- Mission goal tolerance.
- Full footprint containment.
- Continuous collision validation.
- Maximum permitted path length.
- Shared planning deadline.

Original experimental objective weights:

- W_LENGTH = 1.0
- W_CURVATURE = 1.0
- W_CHANGE = 20.0

Recorded P03 comparison:

| Metric | Baseline | Optimized |
|---|---:|---:|
| Full length (m) | 17.197809872 | 17.218138096 |
| Maximum curvature | 0.301895477 | 0.301895477 |
| Maximum curvature jump | 0.603790954 | 0.301895477 |
| Curvature variation | 3.582519417 | 1.740319087 |
| Steering jump (deg) | 80.214091 | 40.107046 |
| Steering variation (deg) | 481.284548 | 236.997489 |
| Point count | 90 | 256 |

Maximum steering jump reduced by 50.00 percent.

Total steering variation reduced by 50.76 percent.

Path length increased by approximately 0.12 percent.

These improvements are scenario-specific results.

## 4. Dynamic scenarios and planning requests

Implemented:

- RuntimeScenarioManager.
- RuntimeRequestBuilder.
- RuntimeMapRepository.
- Dynamic start pose.
- Dynamic parking target.
- Dynamic parking occupancy.
- Static obstacle regeneration.
- Independent request snapshots.
- Scenario revision invalidation.
- Canonical scenario serialization.

Scenario serialization is sorted by parking ID to
prevent SHA256 mismatch between planning processes.

Default scenario identity and original obstacle
parking modes are preserved.

## 5. Runtime planning pipeline

Planning stages:

1. Dynamic planning request.
2. Lanelet2 global routing.
3. Reference path generation.
4. Transition candidate generation and ranking.
5. Forward road planning.
6. Hybrid A* local parking search.
7. Full path merging.
8. Continuous collision validation.
9. Goal and footprint containment validation.
10. Optional local arc optimization.
11. Trajectory selection and simulated playback.

Geometry-guided transition ranking uses:

R_min = wheelbase / tan(max_steer_angle)

Wheelbase: 2.79 m.
Maximum steering angle: 0.70 rad.
Minimum turning radius: approximately 3.312 m.

Preferred transition lead: 1.66 * R_min.
Preferred lead: approximately 5.499 m.

The ranking was initially calibrated using P03.

Transition diversity distance: 2.0 m.

Duplicate parking start poses are filtered.

Runtime heuristic: EUCLIDEAN_RS.

Heading-aware heuristic and analytic-only screening
remain experimental and are not currently enabled.

Steering-aware experimental modules are retained,
but are not established as the active runtime planner.

## 6. Planning process and deadline management

Independent planning worker uses ProcessPoolExecutor.

Scenario and path serialization are implemented.

Scenario revision and context fingerprints are
validated before accepting planning results.

Baseline configuration remains:

- Search timeout: 10 s.
- Overall timeout: 15 s.

Separate interactive configuration:

- Search timeout: 60 s.
- Overall timeout: 70 s.

First candidate cap: 50 percent of search timeout,
subject to remaining shared budget.

Timeout is not proof of planning infeasibility.

## 7. Resolved algorithm issues

### P01 zero-length road segment

Corrected numerical mismatch between actual start
pose and projected reference start.

Parking search begins from the actual validated
road endpoint.

Exact path seam continuity is preserved.

Recorded P01 search:

- Expanded states: 1848.
- Search elapsed: approximately 20.03 s.
- Planning READY: approximately 20.76 s.

### Start heading mismatch

Implemented ForwardRoadConnector using forward
Reeds-Shepp and Dubins analytic candidates.

Preserves actual start pose, curvature limits,
route corridor, collision validation and deadline.

P03 with an initial heading of 10 degrees succeeded.

### Numerical geometry discontinuity

Diagnosed microscopic gaps between drivable regions
at southern parking entrances.

Added map-specific coordinate precision normalization
before the drivable-region union.

Grid: 0.00001 m.

Maximum vertex displacement: approximately 0.0000071 m.

No boundary buffering.
No source map modification.
No obstacle or vehicle footprint modification.

Connected parking regions: 12/12 PASS.

Previously invalid P10 diagnostic poses became valid.

Geometry connectivity does not establish parking
feasibility for every target.

### Reference-assisted parking

Implemented ReferenceAssistedParking for difficult
near-start configurations.

The method plans a nominal reference parking path,
connects the actual start to a downstream reference
point and validates the reconstructed full path.

Recorded P12, initial yaw -170 degrees:

- Reference connection: RS RSL.
- Connection reference distance: 7.0 m.
- Full path length: 11.730435360 m.
- Points: 157.
- Goal position error: 0.037334253 m.
- Goal yaw error: 0.234818189 deg.
- Collision validation: PASS.
- Final footprint containment: PASS.

Runtime integration restricts the fallback to an
approved near-start drop-off context.

Maximum near-start transition distance: 1.0 m.
Maximum fallback attempts per request: 1.

The baseline endpoint is preserved during smoothing
within 1e-6 m and 1e-6 rad.

Mission goal tolerances remain configuration-driven.

Recorded P12 runtime result after smoothing correction:

- Status: READY.
- Elapsed: 53.7015916 s.
- Smoothing: FEASIBLE_LOCAL_IMPROVEMENT.
- Baseline and optimized trajectories available.


## 8. Runtime result management

RuntimePlanningSession supports:

- IDLE, PLANNING, READY, FAILED and STALE.
- Scenario revision synchronization.
- Baseline and optimized trajectory selection.
- Dynamic trajectory metrics.
- Playback permission.
- Stale result rejection.

Scenario changes invalidate previous trajectories.

Validated baseline remains available if smoothing
does not produce a validated improvement.

## 9. Interactive RViz2 simulation

Implemented InteractivePlanningNode and Planning
Control Panel.

Features:

- Asynchronous planning.
- Start pose keyboard editing.
- Dynamic target and obstacle selection.
- Baseline and optimized trajectory selection.
- Dynamic quality comparison.
- Vehicle telemetry.
- Start, pause, reset and replay controls.
- Scrollable panel content.

Original map marker builder is reused.

Lanelet boundaries, centerlines, labels, parking
surfaces, entrances and obstacles are preserved.

Path marker republishing restores hidden namespaces
when re-enabled in RViz2.

Final reported RViz2 plugin compilation: PASS.

## 10. Drop-off integration

DROP_OFF_01:

- Lanelet 101.
- Nominal pose: (3.5, 8.0, 0 deg).

DROP_OFF_02:

- Lanelet 205.
- Nominal pose: (30.5, 12.0, 180 deg).

The normalized angle -180 degrees is equivalent
to 180 degrees.

Drop-off validation requires:

- Complete safety footprint containment.
- Heading compatibility with lane direction.
- Configured maximum start speed.
- Collision-free initial pose.

Heading-direction error must be strictly below
90 degrees, subject to the stricter footprint
and collision requirements.

The user can modify nominal pose parameters within
the valid drop-off region.

Drop-off visualization namespaces:

- drop_off_boundaries.
- drop_off_labels.
- drop_off_orientation.

Backend scenario-state fields:

- drop_off_zones.
- drop_off_validation.
- planning_options.

Plan Path is disabled for unapplied or invalid poses.

Planning timeout display is synchronized with backend
configuration: 60 s search and 70 s overall.

## 11. Final drop-off tests

| Case | X | Y | Yaw | Validation | Plan Path |
|---|---:|---:|---:|---|---|
| T1 | 10.0 | 8.0 | 0 | INVALID | Disabled |
| T2 | 3.5 | 8.0 | -180 | INVALID | Disabled |
| T3 | 3.5 | 8.0 | 10 | VALID | Enabled |
| T4 | 30.5 | 12.0 | -170 | VALID | Enabled |

All four UI and entry-validation tests passed.

T2 was rejected by start geometry validation before
completing heading validation.

VALID entry status does not guarantee a successful
parking search.

## 12. Final representative RViz2 demonstration

Start: DROP_OFF_02.
X: 32.5 m.
Y: 12.0 m.
Yaw: -180 deg.
Target: P10.
Occupied: P02, P04, P08, P11.

Observed:

- Drop-off validation: VALID.
- Planning status: READY.
- Elapsed: 15.926 s.
- Smoothing: QUALITY_TARGET_REACHED.
- Available: BASELINE, OPTIMIZED.
- Maximum steering jump: 80.214 to 40.107 deg.
- Total steering variation: 481.285 to 236.997 deg.
- Point count: 100 to 267.

G.2 Drop-off Integration: PASS for demonstrated tests.

## 13. Important implementation modules

Planning core:

- collision/collision_geometry.py
- global_planner/reference_road_path_planner.py
- global_planner/forward_road_connector.py
- parking_planner/analytic_hybrid_astar_planner.py
- parking_planner/reeds_shepp_heuristic.py
- parking_planner/reference_assisted_parking.py
- path_smoothing/arc_geometry.py
- path_smoothing/path_metrics.py
- path_smoothing/local_arc_optimizer.py
- scenario/runtime_scenario_manager.py
- scenario/runtime_request_builder.py
- scenario/runtime_map_repository.py
- scenario/runtime_drop_off.py
- planning/runtime_planning_pipeline.py
- planning/runtime_planning_session.py

Interactive integration:

- experiments/interactive_planning/interactive_planning_node.py
- experiments/interactive_planning/planning_process_worker.py
- experiments/interactive_planning/drop_off_interactive.rviz
- ros2_ws/src/avp_rviz_plugins/src/vehicle_state_panel.cpp
- ros2_ws/src/avp_rviz_plugins/src/planning_control_panel.cpp

Interactive configuration:

- ros2_ws/src/avp_planning/config_interactive/

ROS_DOMAIN_ID: 95.

RViz2 plugin build directory:

~/avp_builds/f4_planning_control

## 14. Open issue: Same-side Forward Parking

| Drop-off | Opposite-side targets | Same-side targets |
|---|---|---|
| DROP_OFF_01 | P01-P06 | P07-P12 |
| DROP_OFF_02 | P07-P12 | P01-P06 |

Same-side parking has not been systematically
validated on the latest implementation.

Earlier trials experienced timeout failures.

Potential investigation areas:

- Transition ranking.
- Search heuristic.
- Motion primitives.
- Minimum turning radius.
- Available maneuvering geometry.
- Static obstacles.
- Shared planning budget.

The root cause is not yet established.

Do not weaken collision validation or safety margins
merely to obtain successful paths.

Next proposed baseline diagnosis:

| Case | Drop-off | X | Y | Yaw | Target |
|---|---|---:|---:|---:|---|
| S1 | 01 | 3.5 | 8.0 | 0 | P09 |
| S2 | 01 | 3.5 | 8.0 | 0 | P10 |
| S3 | 02 | 30.5 | 12.0 | 180 | P03 |
| S4 | 02 | 30.5 | 12.0 | 180 | P05 |

Keep default obstacles and FORWARD_ONLY policy.

Disable smoothing during baseline diagnosis.

All four latest-version cases remain PENDING.

## 15. Proposed continuation roadmap

G.2: CLOSED for demonstrated integration tests.

G.3.1: PENDING - Same-side Forward Parking Diagnosis.

G.3: Forward parking regression testing.

G.4: Forward parking development checkpoint.

H: Reverse Parking.

I: Vehicle Retrieval.

J: Autoware Integration.

Future phase labels are proposed, not completed.

## 16. Weekly technical reporting

The immediate priority is preparation of the weekly
technical development report.

Report topics:

1. AVP problem definition and current operating scope.
2. Lanelet2 map and parking geometry.
3. Kinematic bicycle vehicle model.
4. Vehicle footprint and continuous collision checking.
5. Global routing and reference path generation.
6. Hybrid A* and motion primitives.
7. Reeds-Shepp and Dubins analytic connections.
8. Transition ranking and heuristic experiments.
9. Baseline trajectory analysis.
10. Constrained arc path smoothing.
11. Dynamic scenario and request management.
12. Process isolation and shared planning budget.
13. Algorithm debugging and resolved issues.
14. Forward road and reference-assisted connections.
15. Drop-off validation and RViz2 integration.
16. Quantitative comparison and remaining limitations.

Representative evidence directories:

~/avp_planning_evidence/b7_path_comparison_od5qekcz
~/avp_planning_evidence/interactive_p03_kaccufa0
~/avp_planning_evidence/interactive_p05_dbx04uyj
~/avp_planning_evidence/runtime_smoothing_p03_d01j9_la
~/avp_planning_evidence/runtime_smoothing_p05_r0jsl8jn

These paths were reported by the user and were not
reverified during this documentation update.

The current system is a planning and simulated playback
proof of concept, not a certified real vehicle controller.

## 17. Continuation checkpoint

G.2: CLOSED.
G.3.1: PENDING.

Immediate priority: Weekly technical report.

END OF G2 DEVELOPMENT APPENDIX


## Repository snapshot and provenance

Branch: feature/path-quality-improvement
HEAD: f92fe36a38f6463e2c5f16d34020327a49932bcb
Main: f92fe36a38f6463e2c5f16d34020327a49932bcb
Baseline: f92fe36a38f6463e2c5f16d34020327a49932bcb

Previous handoff: AVP_Planning_PoC_Technical_Handoff_2026-12-23_RS_R06_1_closure_review.md
Previous SHA256: fffd7b43c1773bce5dedede54c7dd58b98215a5837a526917a39b8bc0bdaa015
Previous bytes: 17283

Working tree before handoff creation:

```text
M ros2_ws/src/avp_planning_core/avp_planning_core/collision/collision_geometry.py
 M ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/reference_road_path_planner.py
 M ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/analytic_hybrid_astar_planner.py
 M ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/reeds_shepp_heuristic.py
 M ros2_ws/src/avp_rviz_plugins/CMakeLists.txt
 M ros2_ws/src/avp_rviz_plugins/plugin_description.xml
 M ros2_ws/src/avp_rviz_plugins/src/vehicle_state_panel.cpp
?? experiments/interactive_planning/
?? experiments/path_smoothing/
?? ros2_ws/src/avp_planning/config_interactive/
?? ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/forward_road_connector.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/reference_assisted_parking.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/steering_aware_hybrid_astar_planner.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/steering_cost.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/steering_search_state.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/path_smoothing/
?? ros2_ws/src/avp_planning_core/avp_planning_core/planning/runtime_planning_pipeline.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/planning/runtime_planning_session.py
?? ros2_ws/src/avp_planning_core/avp_planning_core/scenario/
?? ros2_ws/src/avp_rviz_plugins/src/planning_control_panel.cpp
```

Tracked diff statistics:

```text
.../collision/collision_geometry.py                |  87 +++-
 .../global_planner/reference_road_path_planner.py  |   2 +-
 .../analytic_hybrid_astar_planner.py               |  22 +-
 .../parking_planner/reeds_shepp_heuristic.py       |  76 ++-
 ros2_ws/src/avp_rviz_plugins/CMakeLists.txt        |   1 +
 .../src/avp_rviz_plugins/plugin_description.xml    |  26 +-
 .../avp_rviz_plugins/src/vehicle_state_panel.cpp   | 579 ++++++++++++++++++++-
 7 files changed, 771 insertions(+), 22 deletions(-)
```

The previous handoff is preserved byte-for-byte.
No source modification or Git commit was performed.
No additional planning tests were executed.
