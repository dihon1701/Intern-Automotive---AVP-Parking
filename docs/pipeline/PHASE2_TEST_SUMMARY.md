# Phase 2 – MetaDrive Map Generalization Test Summary

- **Project:** MetaDrive Procedural Map to Lanelet2 OSM Pipeline
- **Phase:** Phase 2 – Map Configuration Generalization
- **Status:** Test matrix executed; evidence consolidation in progress
- **Reference workspace:** `~/metadrive_lanelet2_pipeline_v2`
- **Run directory:** `~/metadrive_phase2_runs`

---

## 1. Objectives

Phase 2 evaluates whether the pipeline can process different MetaDrive
`pg_map_file` configurations without relying on fixed lane, parking-area,
or topology counts.

The test scope includes:

- Parking count variation.
- Parking radius and length variation.
- Lane width variation.
- Map start-position translation.
- Repeated parking blocks.
- Exit length variation.
- Deterministic repeat execution.
- Invalid configuration rejection.

The geometry extraction algorithm, Lanelet2 model construction,
authoritative topology rules, OSM export algorithm, routing adapter
algorithm, and BFS routing algorithm are preserved except for
generalizing fixed-count validations.

---

## 2. Test Matrix

| ID | Configuration variation | Expected behavior | Result |
|---|---|---|---|
| M00 | Baseline I -> P | Reference output | PASS |
| M01 | Parking count = 4 | Dynamic lane and area counts | PASS |
| M02 | Parking radius = 5 | Geometry adapts to radius | PASS |
| M03 | Parking length = 10 | Geometry adapts to length | PASS |
| M04 | Lane width = 3.0 | Geometry adapts to lane width | PASS |
| M05 | Start position = [10, -5] | Map is translated | PASS |
| M06 | Repeated parking I -> P -> P | Dynamic repeated-block handling | PASS |
| M07 | Exit length = 40 | Geometry generated for configuration | PASS |
| M08 | Repeat M00 in a fresh run | Deterministic data and OSM | PASS* |
| N01 | Invalid lane_num = 2 | MetaDrive rejects configuration | REJECTED AS EXPECTED |
| N02 | Invalid socket index = 1 | MetaDrive rejects configuration | REJECTED AS EXPECTED |

* M08 is deterministic for the tested data artifacts. Timestamp and
source-path metadata differ between runs.

---

## 3. Evidence Directories

| Test | Evidence directory |
|---|---|
| M00 | `~/metadrive_phase2_runs/M00_baseline_v2` |
| M01 | `~/metadrive_phase2_runs/M01_parking_count_v2` |
| M02 | `~/metadrive_phase2_runs/M02_radius` |
| M03 | `~/metadrive_phase2_runs/M03_length` |
| M04 | `~/metadrive_phase2_runs/M04_lane_width` |
| M05 | `~/metadrive_phase2_runs/M05_start_position` |
| M06 | `~/metadrive_phase2_runs/M06_repeated_parking` |
| M07 | `~/metadrive_phase2_runs/M07_exit_length` |
| M08 | `~/metadrive_phase2_runs/M08_deterministic_repeat` |
| N01 | `~/metadrive_phase2_runs/N01_invalid_lane_num` |
| N02 | `~/metadrive_phase2_runs/N02_invalid_socket` |

M00 and M01 use the `_v2` directories as the selected evidence runs.
Earlier directories without `_v2` are retained and are not used as the
primary evidence for these tests.

---

## 4. Generalization Results

### 4.1 Geometry extraction

The fixed expected lane count of 48 was removed.

Verified configurations include:

| Test | Source lanes | Result |
|---|---:|---|
| M00 | 48 | PASS |
| M01 | 96 | PASS |
| M02 | 48 | PASS |
| M03 | 48 | PASS |
| M04 | 48 | PASS |
| M05 | 48 | PASS |
| M06 | 92 | PASS |
| M07 | 48 | PASS |

M05 translation residual:
`7.944109290391274e-15`

### 4.2 Classification

Classification counts are derived dynamically from configured parking
blocks and detected lane IDs.

| Test | MAIN_ROAD | PARKING_SPACE_LANE | ACCESS_CONNECTOR |
|---|---:|---:|---:|
| M00 | 8 | 8 | 32 |
| M01 | 8 | 16 | 72 |
| M06 | 12 | 16 | 64 |

M00 lane-ID-to-role mapping matches the baseline classification.

### 4.3 Lanelet2 model

| Test | Source lanes | Lanelets | Areas | Parking source lanes |
|---|---:|---:|---:|---:|
| M00 | 48 | 40 | 4 | 8 |
| M01 | 96 | 80 | 8 | 16 |
| M06 | 92 | 76 | 8 | 16 |

Parking pair geometry checks passed with zero reported pair errors
in the tested configurations.

### 4.4 Authoritative topology

| Test | Lanelet -> Lanelet | Lanelet -> Area | Area -> Lanelet | Areas |
|---|---:|---:|---:|---:|
| M00 | 38 | 8 | 8 | 4 |
| M01 | 78 | 16 | 16 | 8 |
| M06 | 74 | 16 | 16 | 8 |

All tested Areas have exactly two incoming and two outgoing
authoritative access relationships.

Authoritative topology validation:
- M00, M02, M03, M04, M05, M07, M08: 17/17 PASS.
- M01, M06: 25/25 PASS.

### 4.5 OSM export

Verified OSM outputs include:

| Test | Lanelets | Areas | OSM size |
|---|---:|---:|---:|
| M00 | 40 | 4 | 1,312,199 bytes |
| M01 | 80 | 8 | 2,245,990 bytes |
| M02 | 40 | 4 | 1,491,041 bytes |
| M03 | 40 | 4 | 1,351,463 bytes |
| M04 | 40 | 4 | 1,297,831 bytes |
| M05 | 40 | 4 | 1,349,571 bytes |
| M06 | 76 | 8 | 2,352,630 bytes |
| M07 | 40 | 4 | 1,405,704 bytes |
| M08 | 40 | 4 | 1,312,199 bytes |

Geometry round-trip errors are below 0.000001 m in the reported
successful exports. RoutingGraph validity errors are zero.

**Important Stage 6 caveat:**

The exporter reports additional geometric `following()` transitions
that are not part of the authoritative topology.

Examples:
- M00: 38 expected, 46 actual, 38 matched, 0 missing, 8 extra.
- M01: 78 expected, 102 actual, 78 matched, 0 missing, 24 extra.
- M06: 74 expected, 90 actual, 74 matched, 0 missing, 16 extra.

Consequently, Stage 6 reports `REVIEW_REQUIRED`, not full PASS.
The zero-unexpected-following-edges condition has not been relaxed.

### 4.6 Routing adapter and BFS

| Test | Lanelets / Nodes | Authoritative edges | Excluded geometric edges |
|---|---:|---:|---:|
| M00 | 40 | 38 | 8 |
| M01 | 80 | 78 | 24 |
| M02 | 40 | 38 | 8 |
| M03 | 40 | 38 | 8 |
| M04 | 40 | 38 | 8 |
| M05 | 40 | 38 | 8 |
| M06 | 76 | 74 | 16 |
| M07 | 40 | 38 | 8 |
| M08 | 40 | 38 | 8 |

Adapter validation: 7/7 PASS in the tested runs.

BFS validation: 6/6 PASS in the tested runs.

No missing authoritative transitions were reported. Geometric-only
transitions were excluded from the authoritative routing graph.

---

## 5. Deterministic Repeat Test – M08

M08 uses a byte-identical copy of the M00 configuration.

### SHA256 results

Authoritative topology:

`604f0904f53b52e47ff37da4f96d0676467921dd19a2570063cf9eab5ebc171d`

OSM:

`9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`

Both files are byte-for-byte identical between M00 and M08.

The other five JSON artifacts differ only in the following metadata:

- `metadata.generated_at_utc`
- `metadata.source_geometry_file`
- `metadata.source_topology_file`
- `source_file`
- `metadata.source_model`
- `metadata.source_topology_report`

Recursive JSON comparison found no other differences.

Conclusion: tested data content and OSM output are deterministic for
the M00 configuration. This does not establish determinism for every
possible MetaDrive configuration.

---

## 6. Negative Tests

### N01 – Invalid lane number

MetaDrive rejected the configuration at Stage 1.

Exception:

`AssertionError: Lane number of previous block must be 1 in each direction`

Pipeline exit code: `1`.

No downstream geometry or Lanelet2 artifacts were generated.

### N02 – Invalid socket index

MetaDrive rejected the configuration at Stage 1.

Exception:

`ValueError: Socket of FirstPGBlock: index out of range 1`

Pipeline exit code: `1`.

No downstream geometry or Lanelet2 artifacts were generated.

Both negative tests behaved as expected.

---

## 7. Evidence and Execution Notes

M08 was executed through the full 10-stage orchestrator and has
`pipeline.log`.

N01 and N02 were also executed through the orchestrator and have
`pipeline.log`.

M00-M07 were primarily executed stage by stage. Their evidence
consists of generated artifacts and individual stage logs rather
than a single `pipeline.log`.

M01 selected evidence directory contains all seven expected
primary artifacts. Its directory includes `geometry_export.log`;
downstream stage results were validated separately.

Missing `pipeline.log` files for M00-M07 must not be interpreted
as failed tests.

---

## 8. Known Limitations

1. Stage 6 can report `REVIEW_REQUIRED` because Lanelet2
   RoutingGraph contains geometric transitions beyond the
   authoritative topology.
2. Only the tested `pg_map_file` configurations are covered by
   this matrix.
3. `ParkingLot` requires the preceding block to have
   `positive_lane_num == 1`.
4. The tested `FirstPGBlock` socket index is 0; index 1 is invalid.
5. M08 verifies deterministic output for the repeated M00
   configuration, not every possible map configuration.

---

## 9. Phase 2 Assessment

The test matrix demonstrates generalization across the tested
parking-count, radius, length, lane-width, translation, repeated
parking, and exit-length configurations.

The authoritative topology, routing adapter, and BFS checks
passed for the tested valid configurations.

The OSM exporter caveat remains open: Stage 6 is
`REVIEW_REQUIRED` where extra geometric following transitions
are present. This is documented and must not be reported as
a full exporter PASS.

N01 and N02 correctly reject invalid configurations.

**Assessment:** Phase 2 test execution is complete for the
defined matrix. Final checkpoint closure should follow a
separate evidence review and approval.
