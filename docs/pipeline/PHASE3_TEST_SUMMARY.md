# Phase 3 - Test Summary

Date: 2026-12-16
Workspace: `~/metadrive_lanelet2_pipeline_v2`

## 1. Objective

Define and implement Stage 6 validation reporting and pipeline status
handling without changing geometry extraction, Lanelet2 model construction,
authoritative topology, OSM geometry or routing-adapter whitelist behavior.

Detailed engineering decisions are recorded in `PHASE3_DECISION.md`.

## 2. Validation Contract

- PASS: geometry round-trip within tolerance, RoutingGraph validity errors
  equal zero, no missing authoritative edges and no extra following edges.
- REVIEW_REQUIRED: no missing authoritative edges; all extra edges are
  geometry-only candidates and are correlated with confirmed duplicate
  geometry.
- FAIL: missing authoritative edges, RoutingGraph validity errors,
  round-trip tolerance violation, or unexplained/out-of-candidate extra edges.

The strict zero-extra-edge check remains enabled.

## 3. Regression: M00-M08

Stage 6 regression was performed on all nine valid map configurations.

| Map | Lanelets | Areas | Expected | Actual | Matched | Missing | Extra | Status |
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

Regression findings:

- Total extra RoutingGraph edges: 96.
- Extra edges correlated with duplicate geometry: 96.
- Unexplained extra edges: 0.
- Missing authoritative edges: 0.
- RoutingGraph validity errors: 0 for all nine maps.
- Geometry round-trip error: below 1 mm for all nine maps.
- All nine maps correctly remain REVIEW_REQUIRED because extra edges exist.

Duplicate geometry correlation was audited in detail for M00, M01 and M06.
The bidirectional correlation audit was also run for M00-M08.

## 4. Determinism and Baseline Preservation

M00, M08 and the preserved baseline OSM have identical SHA256:

`9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`

File size: 1,312,199 bytes.

This confirms the tested M00 output remains byte-identical to the preserved
baseline OSM.

## 5. Stage 6 Validation Report

The exporter now generates:

`metadrive_lanelet2_export_validation_fine.json`

The report records status, validation checks, edge counts, duplicate
geometry correlation, geometry round-trip error and RoutingGraph validity.

Exporter exit behavior:

| Status | Exit code |
|---|---:|
| PASS | 0 |
| REVIEW_REQUIRED | 0 |
| FAIL | Nonzero |

## 6. Full Orchestrator Integration Test

Run directory:

`~/metadrive_phase3_runs/P3_5_orchestrator_M00_01`

Configuration: M00 baseline.

Observed results:

- All 10 pipeline stages completed.
- Stage 6 status: REVIEW_REQUIRED.
- Stages 7-10 continued.
- Authoritative topology validator: 17/17 PASS.
- Routing adapter: 7/7 PASS.
- BFS: 6/6 PASS.
- All expected artifacts were present.

Stage 6 M00 results:

| Metric | Result |
|---|---:|
| Lanelets | 40 |
| Areas | 4 |
| Expected edges | 38 |
| Actual following edges | 46 |
| Matched edges | 38 |
| Missing edges | 0 |
| Extra edges | 8 |
| Extra edges in geometry-only candidates | 8 |
| Duplicate-explained extra edges | 8 |
| Unexplained extra edges | 0 |
| Extra edges outside geometry-only candidates | 0 |
| Max geometry error | 7.816957589411425e-07 m |
| RoutingGraph validity errors | 0 |

The strict `no_unexpected_following_edges` check remains false.
Therefore REVIEW_REQUIRED is the correct result, not PASS.

## 7. Status Handling Test

The controlled status-handling harness passed:

- PASS -> Continue.
- REVIEW_REQUIRED -> Continue and retain review status.
- FAIL -> Stop.
- Invalid status -> Stop.

This harness tests status parsing and branch behavior. It is not a
full end-to-end pipeline run with a deliberately induced Stage 6 FAIL.

## 8. Source Changes and Integrity

Two production files were modified:

- `export_metadrive_lanelet2_fine.py`
- `run_pipeline.sh`

Pre-patch backups were retained:

- `export_metadrive_lanelet2_fine.py.phase3_pre_validation_report`
- `run_pipeline.sh.phase3_pre_orchestrator_status`

Recorded SHA256:

| File | SHA256 |
|---|---|
| Exporter after P3-5 | `042278ed5ffdb00da841602c4eef0b77030726887aafb894233e3f5a0a3af1ff` |
| Exporter pre-patch backup | `cd3eb826ce74b6813f652359a73054f561b110fe47c9d065f4c89dee6dec73da` |
| Orchestrator after P3-5 | `cbad707ee4d017beba35b75a318955af10f7912778558fa9d58d886beea98c7d` |
| Orchestrator pre-patch backup | `bf67ff839dd32a31fbe0a2a8a8d70c7efa80d773714aaabd00fcddc443aab5e4` |

The workspace is not a Git repository; source integrity is tracked
using retained backups and SHA256 hashes.

## 9. Scope Protection

Phase 3 did not authorize changes to:

- MetaDrive geometry extraction algorithm.
- Lane classification rules.
- Lanelet2 model construction.
- Authoritative topology mapping.
- OSM geometry generation.
- Routing adapter authoritative-edge whitelist.
- BFS routing algorithm.

No duplicate Lanelets were merged or deleted, and extra edges were not
silently filtered during OSM export.

## 10. Final Result

P3-1 through P3-5 implementation and planned regression checks are complete.

The pipeline distinguishes PASS, REVIEW_REQUIRED and FAIL.
The M00 full integration test completed with REVIEW_REQUIRED, while
downstream authoritative topology, adapter and BFS validations passed.

The strict zero-extra-edge condition remains enforced.
All observed extra edges in M00-M08 were explained by duplicate geometry,
with no missing authoritative edges or unexplained extras.

A full end-to-end induced-FAIL integration test remains outside the
completed test evidence.
