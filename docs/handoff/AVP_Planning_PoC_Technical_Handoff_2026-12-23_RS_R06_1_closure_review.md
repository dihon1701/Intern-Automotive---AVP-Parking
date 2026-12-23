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
