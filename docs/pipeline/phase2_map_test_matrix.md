# Phase 2 - Map Test Matrix

Date: 2026-12-11
MetaDrive: 0.4.3
Status: DESIGN_PROPOSED_NOT_EXECUTED

## 1. Objective

Test procedural pg_map_file configuration variations to identify
which assumptions in the current pipeline are map-specific.

No pipeline algorithm changes are allowed during this checkpoint.

## 2. Baseline configuration

- map type: pg_map_file
- lane_width: 3.5
- lane_num: 1
- exit_length: 30
- start_position: [0, 0]
- sequence: I placeholder -> P
- one_side_vehicle_number: 2
- radius: 4
- length: 8
- geometry sampling interval: 0.05 m

Reference:
metadrive_lanelet2_pipeline_run_20261208_03

## 3. Positive test candidates

| ID | Configuration change | Purpose | Expected result |
|---|---|---|---|
| M00 | Baseline | Regression reference | Successful generation |
| M01 | one_side_vehicle_number=4 | Parking count variation | Successful generation |
| M02 | radius=5 | Parking radius variation | Successful generation |
| M03 | length=10 | Parking length variation | Successful generation |
| M04 | lane_width=3.0 | Global lane width variation | Successful generation |
| M05 | start_position=[10,-5] | Coordinate translation | Successful generation |
| M06 | I -> P -> P, both socket indices 0 | Repeated block topology | Successful generation |

Each test changes one parameter relative to baseline, except M06,
which tests a separate block sequence.

M06 is source-supported as a candidate:
- ParkingLot declares SOCKET_NUM=1.
- ParkingLot registers one output socket.
- The output socket is selected with index 0.
- The next ParkingLot requires one positive lane.
- Runtime construction remains unverified.

## 4. Negative test candidates

| ID | Configuration | Reason | Expected result |
|---|---|---|---|
| N01 | lane_num=2 with ParkingLot | ParkingLot asserts positive_lane_num == 1 | Rejected |
| N02 | P pre_block_socket_index=1 | ParkingLot exposes only socket index 0 | Rejected |

Negative tests must capture the actual exception and ensure
the test runner reports the expected rejection as a test pass.

## 5. Execution rules

1. Preserve the Phase 1 release and baseline directories.
2. Use a fresh output directory for every map test.
3. Do not overwrite an existing output directory.
4. Use a fresh MetaDrive environment for each map generation.
5. Record the exact config JSON, random seed, MetaDrive version,
   generation result, exception (if any), and generated geometry.
6. Do not change the geometry extraction algorithm during this matrix.
7. Do not run Lanelet2 conversion until map generation and geometry
   export are independently checked.
8. A failed map generation must not be silently treated as success.

## 6. Measurements to record

For each successful map:
- Number of source graph lanes.
- Unique source lane IDs.
- Number of sampled geometry points.
- Per-lane point counts.
- Global geometry bounds.
- Lane widths and lengths.
- Block count and block IDs.
- Socket connections.
- Determinism under a repeated run with the same seed.

## 7. Checkpoint 2 exit criteria

- All test configs are explicit and versioned.
- Positive and negative tests are separated.
- Each test has a single stated purpose.
- Expected results and measurable outputs are defined.
- No pipeline source code has been changed.

## 8. Current status

This matrix is proposed and has not been executed.
M06 has source-level support but still requires runtime validation.
The matrix must be reviewed before execution.
