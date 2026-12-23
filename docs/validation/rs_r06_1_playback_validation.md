# AVP RViz Playback — Validation Report

## 1. Document Identity

- Project: Automated Valet Parking (AVP)
- Step: RS-R06.1
- Component: Vehicle State Panel and Playback Control
- Validation date: 2026-12-23
- Technical validation status: PASS
- User approval status: APPROVED
- Formal closure status: PENDING FINAL CHECKPOINT
- ROS distribution: ROS 2 Jazzy
- Visualization environment: RViz2
- Map ID: avp_parking_v1
- Map version: 1.0.0

## 2. Validation Objective

The objective of RS-R06.1 validation is to demonstrate that the certified P03 forward parking trajectory can be visualized with simulated vehicle telemetry and interactive playback control without restarting RViz2 or modifying the certified planning baseline.

Validation covers component integration, playback behavior, ROS 2 service communication, GUI functionality, repeatability and evidence integrity.

This validation does not establish new planning feasibility, physical vehicle control performance or Autoware compatibility.

## 3. Design Reference

Design document:

docs/design/avp_rviz_playback_design.md

SHA256:

ec7e6a10eca8443fe81a65902615161f1426e008c4c10df6d95ac4a506f5ad78

The approved map design remains unchanged:

docs/design/avp_parking_v1_design.md

The existing planning regression matrix remains unchanged:

docs/validation/planning_regression_matrix.md

RS-R06.1 integration tests are recorded separately from the persistent Planning Foundation regression suite.

## 4. Validation Environment

- Operating environment: Ubuntu with ROS 2 Jazzy
- Python interpreter: /usr/bin/python3
- C++ compiler: GNU 13.3.0
- Visualization: RViz2
- GUI framework: Qt5
- ROS_DOMAIN_ID: 93
- Reference frame: map
- Vehicle frame: base_link
- Target parking: P03
- Parking mode: FORWARD
- Motion policy: FORWARD_ONLY

Source package:

~/Automated-Valet-Parking/ros2_ws/src/avp_rviz_plugins/

Selective build directory:

~/avp_builds/rs_r06_1_control_gwX7oQ/

Official closure evidence directory:

~/avp_planning_evidence/rs_r06_1_panel_w33antvo/

## 5. Certified Planning Baseline

Original certified checkpoint:

~/avp_planning_evidence/geometry_guided_jt4vmx12/geometry_guided_verified.json

SHA256:

101f6d78a03482e272fa072a2b968bebfe97e6af7ac6c1a1ec2c6331bf65ff04

Certified mission properties:

| Property | Value |
|---|---|
| Target parking | P03 |
| Start pose | (4.0, 8.0, 0.0) |
| Expected goal pose | (15.5, 15.655, pi/2) |
| Certified path length | 17.19780987184582 m |
| Road path points | 26 |
| Parking path points | 65 |
| Full path points | 90 |
| Protected fingerprints | 59 |
| Static obstacles | 4 |
| Road lanelets | 10 |
| Parking areas | 12 |

The existing certified trajectory is consumed as read-only input.

## 6. Build Validation

The avp_rviz_plugins package was built independently using colcon and an external build directory.

Build result:

- Packages selected: 1
- Packages successfully built: 1
- Package: avp_rviz_plugins
- Build duration: approximately 16.7 seconds
- Build status: PASS

The generated shared library was successfully loaded by RViz2.

Installed library:

~/avp_builds/rs_r06_1_control_gwX7oQ/install/avp_rviz_plugins/lib/libvehicle_state_panel.so

SHA256:

5c0a4244513cc13b5009c9697b622a96afa1dc8c1cbad7def17300dc4642d9e9

A non-blocking FreeImage discovery warning was observed during the build. The package completed successfully.

No full planning workspace rebuild was required.

## 7. Backend Functional Validation

All playback services use std_srvs/srv/Trigger.

| Test ID | Test | Result |
|---|---|---|
| PB-B01 | Playback service discovery | PASS |
| PB-B02 | Start playback from WAITING | PASS |
| PB-B03 | Pause active playback | PASS |
| PB-B04 | Resume paused playback | PASS |
| PB-B05 | Reset vehicle to initial pose | PASS |
| PB-B06 | Replay completed trajectory | PASS |
| PB-B07 | Complete repeated playback runs | PASS |
| PB-B08 | Generate per-run evidence | PASS |

Service endpoints:

- /avp/playback/start
- /avp/playback/pause
- /avp/playback/reset
- /avp/playback/replay

The operator executed the backend functional tests and reported successful service responses.

Backend evidence directory:

~/avp_planning_evidence/rs_r06_1_panel_9x1p4ujz/

Three completed playback runs were recorded during backend testing.

## 8. GUI Functional Validation

The RViz2 Vehicle State Panel was loaded successfully.

The operator tested the interactive controls and confirmed successful behavior.

| Test ID | Test | Result |
|---|---|---|
| PB-G01 | RViz2 plugin loading | PASS |
| PB-G02 | Display of 16 telemetry fields | PASS |
| PB-G03 | Playback progress visualization | PASS |
| PB-G04 | Start / Resume button | PASS |
| PB-G05 | Pause button | PASS |
| PB-G06 | Reset button | PASS |
| PB-G07 | Replay button | PASS |
| PB-G08 | Replay without restarting RViz2 | PASS |
| PB-G09 | Stationary state after completion | PASS |
| PB-G10 | COMPLETE-state button availability | PASS |

GUI functional results are based on operator testing, supplied terminal logs and the final RViz2 screenshot.

Telemetry freshness handling and asynchronous service timeout handling are implemented. Dedicated fault-injection tests for stale telemetry and service timeouts were not recorded in this validation.

## 9. Playback State Validation

| Test ID | Transition | Result |
|---|---|---|
| PB-S01 | WAITING to RUNNING | PASS |
| PB-S02 | RUNNING to PAUSED | PASS |
| PB-S03 | PAUSED to RUNNING | PASS |
| PB-S04 | RUNNING to COMPLETE | PASS |
| PB-S05 | Reset to WAITING | PASS |
| PB-S06 | Replay to WAITING and RUNNING | PASS |

The official GUI evidence session recorded the following initial sequence:

WAITING -> RUNNING -> PAUSED -> RUNNING -> COMPLETE

Two subsequent completed replay sequences were recorded:

WAITING -> RUNNING -> COMPLETE

The reset behavior was additionally confirmed during operator functional testing.

## 10. Final Playback Regression

Official evidence directory:

~/avp_planning_evidence/rs_r06_1_panel_w33antvo/

Three completed playback runs were verified.

| Metric | Run 001 | Run 002 | Run 003 |
|---|---|---|---|
| Playback status | COMPLETE | COMPLETE | COMPLETE |
| Final X (m) | 15.500000107069697 | 15.500000107069697 | 15.500000107069697 |
| Final Y (m) | 15.655000431494424 | 15.655000431494424 | 15.655000431494424 |
| Final yaw (rad) | 1.5707963268002672 | 1.5707963268002672 | 1.5707963268002672 |
| Goal error (m) | 0.0 | 0.0 | 0.0 |
| Goal yaw error (rad) | 0.0 | 0.0 | 0.0 |
| Final speed (m/s) | 0.0 | 0.0 | 0.0 |
| Protected fingerprints | 59 MATCH | 59 MATCH | 59 MATCH |
| Certified CSV hashes | 3 MATCH | 3 MATCH | 3 MATCH |
| Result | PASS | PASS | PASS |

The reported goal errors are relative to the certified evidence goal, not rounded design coordinates.

The regression verification used a numerical tolerance of 1e-9 for the final pose and goal-error comparisons.

Final regression result:

- Completed runs: 3
- Passed runs: 3
- Failed runs: 0
- Final pose repeatability: PASS
- GUI evidence regression: PASS

## 11. Playback Evidence Fingerprints

| Evidence file | SHA256 |
|---|---|
| playback_run_001.json | 9071adb50a0de99415b7e6cc26ef30f1c5db516de7e5f367acb468b1da6994b5 |
| playback_run_002.json | 702e471653dae012af032af13b17d2bba3613d22aa82d7c64c42fcef7bf003c7 |
| playback_run_003.json | a922f94a504a0d231d9f2e5d050861c93d3adcd22fd91a3538fada0d91550339 |
| rs_r06_1_panel_verified.json | 6be206cf8ede34e54f4ea4362a2e8cdc00b31ebac9f85d4c414483cf81790e11 |

The per-run evidence files contain run identifiers, final vehicle states, source hashes and playback completion results.

The evidence hashes are identical to the corresponding backend runs because the recorded results are deterministic and do not include GUI command provenance or session timestamps.

GUI interaction provenance is therefore supported by operator confirmation, terminal logs and visual evidence rather than the JSON hashes alone.

## 12. Certified Trajectory Integrity

| Certified input | Points | SHA256 |
|---|---|---|
| road_path.csv | 26 | eec61c3776b9d3d1c79469d3e223014dcd44f6ea1147c8fe7ed5b5d795167750 |
| parking_path.csv | 65 | aad0cc47853e1dc8a87226ef08e9ae56cf63687a61eb239f5cff86d590837162 |
| full_path.csv | 90 | af8ff9de60c9394436a383641cb66d74bd61d0e1275c6caec4f5a85c56270321 |

Integrity results:

- Original certified checkpoint: MATCH
- Protected fingerprints: 59/59 MATCH
- Certified trajectory CSV hashes: 3/3 MATCH
- Planning re-execution during playback: No
- Certified trajectory modification: No

The existing planning certification remains the basis for trajectory feasibility and collision-related claims.

## 13. Source and Build Integrity

Source package fingerprints recorded during closure preparation:

| Relative file | SHA256 |
|---|---|
| CMakeLists.txt | 60db331684ca4d7cfb9178edeb220d3d8ca347f39939b6c61dac08050a6166d2 |
| package.xml | fb5aea7593099b5c567711d10c7a843152547fef85349d70516e0ced58edaf43 |
| plugin_description.xml | 8669cffd3a0f6258a6351e1dc8aafbdf9c1c00332b06fe55771ca294a792c433 |
| rviz/vehicle_state.rviz | e682b8ac32e1c3080f17cfdd8613b99b3d06b2672a4db361a4e5d789fc549adf |
| scripts/replay_with_panel.py | 61d911cce517534c1637632935ec7761b4462f89df13e60b46610784396524a1 |
| src/vehicle_state_panel.cpp | a2e124fd3adcf28fcbd49b6a7da14642bcfe7976706aed405a5124999d592ab1 |

Comparison with the pre-playback backup identified four expected modified files:

- CMakeLists.txt
- package.xml
- scripts/replay_with_panel.py
- src/vehicle_state_panel.cpp

Two files remained unchanged:

- plugin_description.xml
- rviz/vehicle_state.rviz

Unexpected package differences: 0

The installed shared-library fingerprint matched the previously recorded build fingerprint.

## 14. Visual Confirmation

Visual evidence file:

~/avp_planning_evidence/rs_r06_1_panel_w33antvo/rs_r06_1_rviz_complete.png

Image properties:

- Format: PNG
- Resolution: 1407 x 1030
- Color format: RGBA

SHA256:

0aab7a3712cf68f85decb466696011b51c59390fa300ca2b831e022ff5334278

Observed final RViz2 state:

| Property | Displayed value |
|---|---|
| Position X | 15.500 m |
| Position Y | 15.655 m |
| Yaw | 90.00 deg |
| Velocity | 0.00 m/s |
| Steering | 0.00 deg |
| Curvature | 0.0000 1/m |
| Direction | STATIONARY |
| Total distance | 17.198 m |
| Traveled | 17.198 m |
| Remaining | 0.000 m |
| Progress | 100% |
| Target | P03 |
| Planning | CERTIFIED |
| Playback | COMPLETE |
| Goal distance | 0.000 m |
| Goal yaw error | 0.00 deg |

The vehicle is visually positioned inside parking space P03.

No obvious overlap with adjacent static obstacles is visible at the final pose.

The screenshot provides visual confirmation of the final state. It does not independently certify swept-footprint collision avoidance along the entire trajectory.

Visual confirmation result: PASS.

## 15. Acceptance Matrix

| Criterion ID | Acceptance criterion | Result |
|---|---|---|
| PB-C01 | Successful plugin build and loading | PASS |
| PB-C02 | Display all 16 telemetry fields | PASS |
| PB-C03 | Display playback progress | PASS |
| PB-C04 | Start and resume functionality | PASS |
| PB-C05 | Pause functionality | PASS |
| PB-C06 | Reset functionality | PASS |
| PB-C07 | Replay functionality | PASS |
| PB-C08 | Replay without restarting RViz2 | PASS |
| PB-C09 | Stationary state during pause and reset | PASS |
| PB-C10 | Consistent final pose | PASS |
| PB-C11 | Zero reported certified goal errors | PASS |
| PB-C12 | Preserve 59 protected fingerprints | PASS |
| PB-C13 | Preserve three certified CSV hashes | PASS |
| PB-C14 | Generate per-run evidence | PASS |
| PB-C15 | Final visual confirmation | PASS |

Acceptance criteria: 15

Passed criteria: 15

Failed criteria: 0

The acceptance results combine automated evidence verification and operator-confirmed functional testing.

These criteria are local RS-R06.1 integration acceptance criteria, not additions to the persistent Planning Foundation pytest baseline.

## 16. Known Limitations and Open Items

1. The system replays an existing certified trajectory and is not a closed-loop controller.

2. Telemetry values are simulated rather than measured from a physical vehicle.

3. The nominal moving speed is 1.0 m/s without a dynamic acceleration or braking profile.

4. AUTO_WAIT is exposed as WAITING. During the automatic startup delay, the Start button may be enabled while the backend rejects the command.

5. Dedicated fault-injection validation of stale telemetry and service timeouts has not been recorded.

6. A service timeout does not guarantee cancellation of a server-side operation.

7. The current mission is limited to P03 forward parking in a static scene.

8. Reverse parking, unparking, dynamic obstacle handling and online replanning are outside this validation scope.

9. No direct Autoware compatibility claim is established.

10. Per-run JSON files do not independently identify whether commands originated from the GUI or terminal.

11. The historical panel checkpoint retains PENDING_USER_REVIEW. Visual confirmation and user approval are recorded separately to preserve historical evidence.

12. The historical workspace_rebuilt field refers to replay execution. The RViz2 plugin was built separately during integration.

13. The historical production_modified field refers to the protected planning scope. RViz2 plugin source files were intentionally modified.

14. The replay report status is not an independent substitute for successful per-run integrity verification. Closure relies on the verified completed-run evidence.

15. The current repository contains untracked project files. Git-based milestone versioning has not yet been completed.

## 17. Validation Conclusion

RS-R06.1 has satisfied the defined functional, integration, repeatability, visual and integrity acceptance criteria within its certified trajectory replay scope.

- Build validation: PASS
- Backend functional validation: PASS
- GUI functional validation: PASS
- Playback state validation: PASS
- Final regression: PASS
- Protected baseline integrity: PASS
- Certified trajectory integrity: PASS
- Visual confirmation: PASS
- User approval: APPROVED

Technical validation status: PASS.

Formal closure remains pending creation of the Technical Handoff Document, Final Checkpoint and Final Integrity Verification.

No planning algorithm modification, new planning certification or production controller approval is implied by this validation result.
