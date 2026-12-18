# Phase 2 - MetaDrive pg_map_file Configuration Survey

Date: 2026-12-11
MetaDrive version: 0.4.3
Status: SOURCE_SURVEY_COMPLETED

## 1. Scope

Survey MetaDrive source behavior for procedural PGMap configuration.
No pipeline algorithm or source code was modified during this survey.

## 2. PGMap construction

Source: metadrive/component/map/pg_map.py

- PGMap supports PG_MAP_FILE = "pg_map_file".
- _config_generate() creates FirstPGBlock directly.
- FirstPGBlock receives:
  - lane_width from global map config, default 3.5
  - lane_num from global map config, default 2
  - length from exit_length, default 50
  - start_point from start_position, default [0, 0]
- blocks_config[0] is skipped by the block construction loop.
- Actual configured blocks start at blocks_config[1:].
- Each actual block uses:
  - id to resolve its class through block_dist_config.get_block()
  - pre_block_socket_index to select a socket on the preceding block
  - remaining fields as extra_config for construct_from_config()

The current config's first {"id":"I","pre_block_socket_index":0}
entry is therefore a placeholder and does not instantiate an I block.

## 3. Global map parameters

| Parameter | Source behavior | Main effect | Status |
|---|---|---|---|
| lane_width | Passed to FirstPGBlock | Geometry | verified_supported |
| lane_num | Passed to FirstPGBlock | Geometry and topology | verified_supported |
| exit_length | Passed as FirstPGBlock length | Geometry | verified_supported |
| start_position | Passed as FirstPGBlock start_point | Geometry / map coordinates | verified_supported |

Defaults in PGMap:
- lane_width = 3.5
- lane_num = 2
- exit_length = 50
- start_position = [0, 0]

Current project config overrides these with lane_width=3.5,
lane_num=1, exit_length=30, start_position=[0,0].

## 4. Block sequence and sockets

- Block IDs are resolved by PGBlockDistConfig.get_block().
- Registry v2 includes ParkingLot (ID P).
- A zero probability in the random-generation distribution does not
  prevent explicit lookup by get_block().
- pre_block_socket_index is used to retrieve the previous block socket.
- Integer socket index must satisfy 0 <= index < number_of_sockets.
- Invalid integer index raises ValueError.
- String socket keys are checked by prefix and dictionary membership.

Status:
- id: verified_supported
- pre_block_socket_index: verified_supported
- invalid integer socket range: verified_rejected
- config[0] placeholder: verified_ignored

## 5. ParkingLot parameters

Source:
- metadrive/component/pg_space.py
- metadrive/component/pgblock/parking_lot.py

PARAMETER_SPACE:
- one_side_vehicle_number: DiscreteSpace(min=2, max=10)
- radius: ConstantSpace(value=4)
- length: ConstantSpace(value=8)

Parameter behavior:
- DiscreteSpace is converted to an integer Box with inclusive bounds.
- Therefore the sampling/contains domain for one_side_vehicle_number is 2..10.
- radius=4 and length=8 are sampling defaults, not immutable overrides.
- ParkingLot reads these values from its block config.
- Parking space width derives from lane_width.
- ParkingLot requires positive_lane_num == 1 on the preceding block.
- Parking space count affects generated geometry and branch structure.

Statuses:
- one_side_vehicle_number: verified_supported
- radius: verified_supported
- length: verified_supported
- actual non-default geometry outcomes: not_tested
- out-of-space explicit values: not_runtime_tested

## 6. Block parameter validation behavior

Source:
- metadrive/component/block/base_block.py
- metadrive/utils/config.py
- metadrive/base_class/base_runnable.py

construct_block():
1. Calls sample_parameters().
2. Checks extra_config keys are a subset of PARAMETER_SPACE.parameters.
3. Merges explicit extra_config into sampled config.
4. Calls update_config().
5. Calls _sample_topology().

Important:
- Unknown parameter keys are rejected by an assertion.
- The construct_block() path does not call PARAMETER_SPACE.contains()
  to validate each explicit value.
- Config update primarily checks key existence and type compatibility.
- Numeric type compatibility is not a physical/geometric range check.
- Runtime validity of explicit values depends on block implementation.

## 7. Block registry

PGBlockDistConfig v2 contains:
Curve, Straight, InRampOnStraight, OutRampOnStraight,
StdInterSection, StdTInterSection, Roundabout, InFork, OutFork,
Merge, Split, ParkingLot, TollGate, Bidirection,
StdInterSectionWithUTurn.

A block with probability 0.0 can still be resolved explicitly
if it exists in the selected registry.

This list is the default v2 registry, not a guarantee that every
block can connect to every other block.

## 8. Current project default map

- map type: pg_map_file
- lane_width: 3.5
- lane_num: 1
- exit_length: 30
- start_position: [0, 0]
- sequence:
  - config[0]: I placeholder
  - config[1]: P / ParkingLot
- ParkingLot:
  - one_side_vehicle_number: 2
  - radius: 4
  - length: 8
- geometry sampling interval: 0.05 m

## 9. Geometry and topology parameter classification

| Parameter | Geometry | Topology |
|---|---:|---:|
| lane_width | Yes | Indirect |
| lane_num | Yes | Yes |
| exit_length | Yes | Indirect |
| start_position | Yes | No, except coordinate placement |
| id | Indirect | Yes |
| pre_block_socket_index | No direct shape change | Yes |
| one_side_vehicle_number | Yes | Yes |
| radius | Yes | Indirect |
| length | Yes | Indirect |

"Indirect" means the parameter may affect block compatibility,
connectivity, or generated geometry through downstream construction.

## 10. Not yet tested

- Alternative PGMap configurations and block sequences.
- All registry block IDs in explicit pg_map_file mode.
- Socket indices for all supported block types.
- Non-default ParkingLot radius and length.
- one_side_vehicle_number values other than 2.
- Different lane_width, lane_num, exit_length, and start_position.
- Geometry extraction and Lanelet2 conversion across multiple maps.

## 11. Checkpoint 1 conclusion

Source survey completed. No pipeline source changes made.

Next: Phase 2 Checkpoint 2 - design a bounded map test matrix.
Do not change geometry extraction or downstream algorithms until
the test matrix and expected outcomes are reviewed.
