# Phase 3 - Technical Decision

## P3-1: Validation Contract

### PASS
- Geometry round-trip is within tolerance.
- Lanelet2 RoutingGraph validity errors = 0.
- Missing authoritative edges = 0.
- Extra RoutingGraph edges = 0.

### REVIEW_REQUIRED
- Missing authoritative edges = 0.
- Extra edges > 0.
- Every extra edge is present in geometry-only candidates.
- Every extra edge is explained by confirmed duplicate geometry.

### FAIL
- Any authoritative edge is missing.
- RoutingGraph validity errors > 0.
- Geometry round-trip exceeds tolerance.
- Any extra edge is outside geometry-only candidates.
- Any extra edge cannot be explained by duplicate geometry.

Duplicate geometry without extra edges is diagnostic only.

## P3-2: Duplicate Geometry Correlation

Duplicate geometry is determined by comparing complete left and right
boundaries, allowing:
- Forward or reverse point order.
- Direct or swapped left/right boundaries.
- Coordinate tolerance = 1e-6 m.

Correlation checks both:
- Duplicate source Lanelets sharing the same following target.
- Duplicate target Lanelets sharing the same previous source.

### Results

| Map | Lanelets | Duplicate groups | Extra edges | Source matches | Target matches | Unexplained | Missing |
|---|---:|---:|---:|---:|---:|---:|---:|
| M00 | 40 | 8 | 8 | 4 | 4 | 0 | 0 |
| M01 | 80 | 20 | 24 | 12 | 12 | 0 | 0 |
| M06 | 76 | 16 | 16 | 8 | 8 | 0 | 0 |

All observed extra edges in M00, M01 and M06 are explained
by duplicate source or duplicate target geometry.

Not every duplicate geometry group is related to an extra edge.

## P3-3: Engineering Decision

1. Do not merge or delete geometrically duplicate Lanelets.
2. Do not modify geometry extraction.
3. Do not modify authoritative topology.
4. Keep the exporter's strict zero-extra-edge validation.
5. Do not silently filter extra edges during OSM export.
6. Keep the routing adapter's authoritative-edge whitelist.
7. Classify maps with fully explained extra edges as REVIEW_REQUIRED.
8. Preserve PASS and FAIL criteria defined in P3-1.

The observed correlation does not prove the internal implementation
cause in Lanelet2 RoutingGraph. No geometry or topology algorithm
change is authorized by this decision.

## P3-3 Status

Decision established from M00, M01 and M06 audit evidence.
At the P3-3 decision point, no pipeline source code had been modified.


## P3-4: Regression Across M00-M08

Stage 6 regression was performed on all nine valid configurations.

| Map | Lanelets | Areas | Expected edges | Actual following | Matched | Missing | Extra | Status |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| M00 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M01 | 80 | 8 | 78 | 102 | 78 | 0 | 24 | REVIEW_REQUIRED |
| M02 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M03 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M04 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M05 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M06 | 76 | 8 | 74 | 90 | 74 | 0 | 16 | REVIEW_REQUIRED |
| M07 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M08 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |

Across M00-M08:
- 96 extra RoutingGraph edges were observed.
- All 96 were correlated with duplicate geometry.
- 0 unexplained extra edges.
- 0 missing authoritative edges.
- RoutingGraph validity errors = 0 for every map.
- Geometry round-trip error remained below 1 mm for every map.

M00, M08 and the preserved baseline OSM have identical SHA256:
`9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`

No geometry, classification, model, topology, OSM geometry or routing-adapter algorithm was changed as part of P3-4.

## P3-5: Validation Report and Exit Status

The Stage 6 exporter now writes:
`metadrive_lanelet2_export_validation_fine.json`

The report contains:
- PASS / REVIEW_REQUIRED / FAIL status.
- Expected, actual, matched, missing and extra edge counts.
- Geometry-only candidate correlation.
- Duplicate geometry group and member counts.
- Duplicate-correlated, unexplained and outside-candidate extra edge counts.
- Geometry round-trip error and RoutingGraph validity errors.
- Individual validation checks.

Exporter exit behavior:
- PASS: exit code 0.
- REVIEW_REQUIRED: exit code 0.
- FAIL: nonzero exit code.

The orchestrator reads the Stage 6 report:
- PASS: continue with overall PASS.
- REVIEW_REQUIRED: continue and retain REVIEW_REQUIRED as overall status.
- FAIL or invalid status: stop.

### P3-5 Integration Evidence

Full M00 orchestrator integration run:
`~/metadrive_phase3_runs/P3_5_orchestrator_M00_01`

Observed result:
- All 10 pipeline stages completed.
- Stage 6 produced REVIEW_REQUIRED.
- Stages 7-10 continued successfully.
- Authoritative topology validation: 17/17 PASS.
- Routing adapter validation: 7/7 PASS.
- BFS validation: 6/6 PASS.
- All expected output artifacts were present.

Stage 6 M00 report:
- Expected edges: 38.
- Actual following edges: 46.
- Matched: 38.
- Missing: 0.
- Extra: 8.
- Extra edges in geometry-only candidates: 8.
- Duplicate-explained extra edges: 8.
- Unexplained extra edges: 0.
- Extra edges outside geometry-only candidates: 0.
- Geometry round-trip max error: 7.816957589411425e-07 m.
- RoutingGraph validity errors: 0.
- Strict zero-extra check remains false; final status is REVIEW_REQUIRED.

The controlled status-handling harness passed all four cases:
PASS, REVIEW_REQUIRED, FAIL and invalid status.
The harness verifies status parsing and branch behavior; it is not a full end-to-end pipeline test with a deliberately induced Stage 6 FAIL.

### P3-5 Source Integrity

Two production files were modified:
- `export_metadrive_lanelet2_fine.py`
- `run_pipeline.sh`

Pre-patch backups were retained:
- `export_metadrive_lanelet2_fine.py.phase3_pre_validation_report`
- `run_pipeline.sh.phase3_pre_orchestrator_status`

Their SHA256 values match the recorded pre-patch source hashes.

### Phase 3 Final Status

P3-1 through P3-5 implementation and planned regression checks are complete.

The pipeline correctly distinguishes PASS, REVIEW_REQUIRED and FAIL.
Maps with fully explained extra RoutingGraph edges remain REVIEW_REQUIRED.
The strict zero-extra-edge condition has not been relaxed, and the authoritative routing whitelist remains unchanged.
