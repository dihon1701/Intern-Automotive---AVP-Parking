# AVP RViz Playback — Design Specification

## 1. Document Identity

- Project: Automated Valet Parking (AVP)
- Step: RS-R06.1
- Component: Vehicle State Panel and Playback Control
- Status: PENDING CLOSURE REVIEW
- ROS distribution: ROS 2 Jazzy
- Visualization environment: RViz2
- Map ID: avp_parking_v1
- Map version: 1.0.0
- Reference frame: map

## 2. Purpose

The purpose of RS-R06.1 is to extend the certified P03 trajectory visualization with live simulated vehicle telemetry and interactive playback control.

The operator shall be able to inspect vehicle state, pause and resume playback, reset the vehicle to its initial pose, and replay the certified trajectory without restarting RViz2.

This component is an evidence replay and visualization tool. It is not a production vehicle controller or a new planning algorithm.

## 3. Scope

### 3.1 Included

- RViz2 Vehicle State Panel.
- Simulated vehicle telemetry.
- Playback progress visualization.
- Start and resume functionality.
- Pause functionality.
- Reset functionality.
- Replay functionality.
- ROS 2 service-based communication.
- Playback state management.
- Certified trajectory integrity verification.
- Per-run playback evidence.

### 3.2 Excluded

- Re-execution of the planning algorithm.
- Modification of certified trajectory geometry.
- Dynamic obstacle avoidance.
- Online replanning.
- Physical vehicle control.
- Closed-loop trajectory tracking.
- Reverse parking implementation.
- Unparking implementation.
- Autoware integration.

## 4. System Architecture

The system consists of four principal components:

1. Certified trajectory evidence.
2. Python certified replay node.
3. ROS 2 communication interfaces.
4. C++ RViz2 Vehicle State Panel.

The certified replay node reads the existing trajectory evidence, reconstructs the vehicle pose along the certified path, and publishes visualization and telemetry data.

The RViz2 panel subscribes to telemetry and sends playback commands through ROS 2 services.

Playback commands affect only the simulated playback state. They do not modify the source trajectory or invoke the planning pipeline.

## 5. Implementation Files

| File | Responsibility |
|---|---|
| ros2_ws/src/avp_rviz_plugins/scripts/replay_with_panel.py | Certified replay, state management, services and evidence |
| ros2_ws/src/avp_rviz_plugins/src/vehicle_state_panel.cpp | Telemetry display and playback control GUI |
| ros2_ws/src/avp_rviz_plugins/CMakeLists.txt | Plugin build configuration |
| ros2_ws/src/avp_rviz_plugins/package.xml | Package dependency declaration |
| ros2_ws/src/avp_rviz_plugins/plugin_description.xml | RViz2 plugin registration |
| ros2_ws/src/avp_rviz_plugins/rviz/vehicle_state.rviz | RViz2 visualization configuration |

The existing planning and planning-core packages remain outside the modification scope of RS-R06.1.

## 6. ROS 2 Interfaces

### 6.1 Nodes

- /avp_p03_certified_replay
- /avp_planning_map_visualizer
- /avp_vehicle_state_panel
- /rviz

### 6.2 Topics

| Topic | Message type |
|---|---|
| /avp/planning/map_markers | visualization_msgs/msg/MarkerArray |
| /avp/planning/path_markers | visualization_msgs/msg/MarkerArray |
| /avp/planning/vehicle_markers | visualization_msgs/msg/MarkerArray |
| /avp/planning/vehicle_telemetry | std_msgs/msg/String |
| /tf | tf2_msgs/msg/TFMessage |

Vehicle telemetry is encoded as an ordered JSON array containing 16 string fields.

### 6.3 Services

All playback services use std_srvs/srv/Trigger.

| Service | Responsibility |
|---|---|
| /avp/playback/start | Start or resume playback |
| /avp/playback/pause | Pause active playback |
| /avp/playback/reset | Return to the initial pose and wait |
| /avp/playback/replay | Reset and schedule a new playback |

Each service returns a boolean success value and a descriptive response message.

### 6.4 Transform

- Parent frame: map
- Child frame: base_link
- Vehicle reference point: rear axle center

The transform represents the simulated vehicle pose along the certified trajectory.

## 7. Vehicle State Panel

The panel displays the following telemetry fields in the defined order:

| Index | Field | Display unit |
|---|---|---|
| 0 | Position X | m |
| 1 | Position Y | m |
| 2 | Yaw | deg |
| 3 | Velocity | m/s |
| 4 | Steering | deg |
| 5 | Curvature | 1/m |
| 6 | Direction | Enumeration name |
| 7 | Total distance | m |
| 8 | Traveled | m |
| 9 | Remaining | m |
| 10 | Progress | % |
| 11 | Target | Parking ID |
| 12 | Planning | Certification status |
| 13 | Playback | Playback state |
| 14 | Goal distance | m |
| 15 | Goal yaw error | deg |

The panel additionally provides a progress bar, telemetry freshness indication and playback command feedback.

All displayed vehicle quantities are simulated values rather than physical sensor measurements.

## 8. Playback State Machine

### 8.1 Public States

| State | Description |
|---|---|
| WAITING | Vehicle remains at the initial pose |
| RUNNING | Vehicle advances along the certified trajectory |
| PAUSED | Playback progress is temporarily frozen |
| COMPLETE | Vehicle has reached the certified final pose |

AUTO_WAIT is an internal state used for automatic playback scheduling and is exposed through telemetry as WAITING.

### 8.2 State Transitions

| Current state | Event | Next state |
|---|---|---|
| AUTO_WAIT | Subscriber readiness and startup delay | RUNNING |
| WAITING | Start | RUNNING |
| RUNNING | Pause | PAUSED |
| PAUSED | Start / Resume | RUNNING |
| RUNNING | End of trajectory | COMPLETE |
| Any playback state | Reset | WAITING |
| Any playback state | Replay | AUTO_WAIT |

Unsupported state transitions are rejected through the service response.

### 8.3 Reset Behavior

Reset returns the vehicle to its initial pose and clears accumulated playback progress.

The vehicle remains stationary until playback is started again.

### 8.4 Replay Behavior

Replay resets the playback progress and schedules a new traversal of the same certified trajectory.

The RViz2 process, static map, trajectory source and existing communication interfaces are retained.

## 9. Playback Timing and Kinematics

- Nominal replay timer period: 0.1 s.
- Nominal telemetry publication rate: 10 Hz.
- Automatic playback delay: 3.0 s after subscriber readiness.
- Simulated moving speed: 1.0 m/s.
- Stationary speed: 0.0 m/s.
- Motion direction: forward during active playback.

Playback progress is derived from monotonic elapsed time and certified accumulated arc length.

Vehicle pose reconstruction uses the existing kinematic bicycle model and certified path segments.

Steering angle is calculated from path curvature and vehicle wheelbase:

delta = atan(wheelbase * curvature)

Paused, waiting and completed states publish stationary simulated vehicle states.

The playback timing model does not represent a dynamically feasible acceleration or braking profile.

## 10. Playback Control GUI

The panel provides four control buttons:

- Start / Resume
- Pause
- Reset
- Replay

Commands are transmitted through asynchronous ROS 2 service requests.

Button availability depends on telemetry freshness, playback state, service availability and pending command status.

Stale telemetry disables playback commands.

A service timeout indicates that a response was not received within the configured interval. It does not guarantee cancellation of the server-side operation.

The internal AUTO_WAIT state is represented as WAITING in telemetry. The replay node remains the authoritative source for accepting or rejecting commands during this interval.

## 11. Certified Trajectory

The default replay mission uses the approved P03 forward parking trajectory.

| Parameter | Value |
|---|---|
| Start pose | (4.0, 8.0, 0.0) |
| Target parking | P03 |
| Parking mode | FORWARD |
| Motion policy | FORWARD_ONLY |
| Expected goal pose | (15.5, 15.655, pi/2) |
| Certified path length | 17.19780987184582 m |
| Road path points | 26 |
| Parking path points | 65 |
| Full path points | 90 |

The replay node consumes the certified road, parking and full-path CSV files.

No new path is generated by playback operations.

## 12. Integrity and Evidence

The replay process uses the existing certified planning checkpoint and its protected fingerprints.

The protected baseline contains 59 fingerprints.

The certified trajectory inputs are:

- road_path.csv
- parking_path.csv
- full_path.csv

Source checkpoint and trajectory hashes are verified during replay initialization.

Completed playback runs additionally verify the protected fingerprints and trajectory CSV hashes.

Each completed run records a separate evidence JSON containing its run identifier, final pose, goal errors, final speed, source hashes and playback completion status.

Historical checkpoint files shall not be overwritten during documentation or closure activities.

## 13. Baseline Preservation

RS-R06.1 does not authorize changes to:

- Approved PP01 Planning Foundation contracts.
- Existing persistent regression tests.
- Approved PP02.01 map design.
- Certified planning trajectory.
- Historical planning checkpoints.
- Protected planning source fingerprints.

RViz2 plugin implementation and its selective build are distinguished from modifications to the production planning packages.

## 14. Acceptance Requirements

The component shall demonstrate:

- Successful RViz2 plugin loading.
- Display of all 16 telemetry fields.
- Correct playback progress visualization.
- Successful start, pause, resume, reset and replay operations.
- Repeated playback without restarting RViz2.
- Stationary state during pause and reset.
- Consistent final pose across completed runs.
- Zero reported final goal errors relative to the certified goal.
- Preservation of all 59 protected fingerprints.
- Preservation of all three certified trajectory CSV hashes.
- Separate evidence for completed playback runs.

Actual acceptance results and evidence references shall be recorded in the RS-R06.1 validation document.

## 15. Limitations

- Static-scene certified trajectory replay only.
- Default P03 forward parking mission only.
- Simulated telemetry, not physical sensor feedback.
- No acceleration or braking dynamics.
- No closed-loop vehicle controller.
- No dynamic obstacle handling.
- No online replanning.
- No direct Autoware compatibility claim.
- Playback integrity verification does not replace planning algorithm validation.

## 16. Closure

This document records the RS-R06.1 component design.

Formal acceptance results, visual confirmation, evidence hashes and final approval shall be recorded separately in the validation and closure documentation.
