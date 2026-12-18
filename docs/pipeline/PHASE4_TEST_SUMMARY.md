# Phase 4 — Independent OSM Topology Audit and Regression

## 1. Objective

Phase 4 adds independent post-export validation of Lanelet2 OSM
identity, geometry, routing topology, and parking Area access.

It also verifies adapter/BFS behavior against the authoritative
topology manifest across the M00-M08 map configuration matrix.

Phase 4 extends the Phase 3 validation contract. It does not replace
or weaken the strict zero-extra-following-edge requirement.

## 2. Scope and non-goals

Implemented and tested:

- Reload exported OSM using Lanelet2.
- Verify Lanelet and Area object identity.
- Verify Lanelet boundary geometry round-trip.
- Verify Area outer-boundary geometry and polygon validity.
- Audit authoritative Lanelet-to-Lanelet RoutingGraph transitions.
- Audit Lanelet-to-Area and Area-to-Lanelet endpoint contacts.
- Validate adapter references to OSM Areas and Lanelets.
- Verify BFS routing uses authoritative transitions only.
- Run regression and negative tests.

Non-goals:

- Do not merge or delete geometrically duplicate Lanelets.
- Do not modify MetaDrive geometry extraction.
- Do not modify authoritative topology generation.
- Do not silently filter extra RoutingGraph transitions.
- Do not relax the strict zero-extra-following-edge condition.
- Do not claim that Lanelet2 RoutingGraph provides direct Area routing edges.

## 3. P4-2 — Independent topology audit

The independent auditor checks:

- Object identity between model and reloaded OSM.
- Lanelet left/right boundary geometry.
- Area outer/inner boundary structure and polygon validity.
- Lanelet-to-Lanelet RoutingGraph following edges.
- Lanelet-to-Area terminal endpoint contact.
- Area-to-Lanelet initial endpoint contact.

Area access is checked geometrically against the Area outer boundary.
The endpoint tolerance is 1e-3 m.

Duplicate Lanelet geometry comparison uses 1e-6 m tolerance.
Lanelet and Area geometry round-trip checks use the configured
1e-3 m tolerance.

The polygon validity test is a custom Python simple-ring check.
It is not a GEOS or Shapely validity test.

### M00-M08 results

| Map | Lanelets | Areas | Expected L->L | Raw following | Extra | Unexplained |
|---|---:|---:|---:|---:|---:|---:|
| M00 | 40 | 4 | 38 | 46 | 8 | 0 |
| M01 | 80 | 8 | 78 | 102 | 24 | 0 |
| M02 | 40 | 4 | 38 | 46 | 8 | 0 |
| M03 | 40 | 4 | 38 | 46 | 8 | 0 |
| M04 | 40 | 4 | 38 | 46 | 8 | 0 |
| M05 | 40 | 4 | 38 | 46 | 8 | 0 |
| M06 | 76 | 8 | 74 | 90 | 16 | 0 |
| M07 | 40 | 4 | 38 | 46 | 8 | 0 |
| M08 | 40 | 4 | 38 | 46 | 8 | 0 |

Results:

- 9/9 independent auditor executions succeeded.
- 9/9 object identity and geometry audits passed.
- 9/9 Area access audits passed.
- 88 Lanelet-to-Area and 88 Area-to-Lanelet relations audited.
- 0 missing authoritative Lanelet-to-Lanelet edges.
- 0 RoutingGraph validity errors.
- 96 extra raw following edges observed.
- 96/96 extra edges correlated with duplicate geometry.
- 0 unexplained extra edges.

The duplicate-geometry correlation is an observed relationship.
It does not prove the internal cause of Lanelet2 RoutingGraph behavior.

All nine maps remain REVIEW_REQUIRED because the strict
zero-extra-following-edge condition is not satisfied.

## 4. P4-3 — OSM regression and negative tests

### 4.1 Audit report regression

The regression checker validates report schema, object identity,
geometry, Area access, RoutingGraph validity, edge-count consistency,
and duplicate-edge correlation.

Result: 9/9 reports passed.

### 4.2 Geometry round-trip regression

Result:

- Maps passed: 9/9.
- Maximum Lanelet coordinate error:
  7.882299270382332e-07 m.
- Maximum Area coordinate error:
  7.36714668326e-07 m.
- Maximum absolute Area difference:
  7.56098313559e-06 m2.
- Lanelet points compared: 110532.
- Normalized Area vertices compared: 14488.
- Failures: 0.

### 4.3 Negative geometry tests

Two temporary OSM copies were corrupted independently.

- Lanelet boundary corruption was detected.
- Area outer-boundary corruption was detected.
- Both reports returned FAIL as expected.
- Original baseline OSM remained unchanged.

Known limitation: the independent auditor records FAIL in its JSON
report but currently returns process exit code 0 for these report-level
failures. This behavior was observed and is not claimed to be fixed
by Phase 4.

## 5. P4-4 — Adapter and BFS integration

The adapter uses the authoritative manifest as its allowed
Lanelet-to-Lanelet adjacency source.

Raw RoutingGraph edges outside the authoritative adjacency are
excluded from the adapter whitelist.

Parking Area entry/exit relations are represented separately from
Lanelet-to-Lanelet RoutingGraph edges.

### 5.1 Positive adapter/BFS tests

M00:

- 40 Lanelets, 4 Areas.
- 38 authoritative edges.
- 46 raw following edges.
- 8 excluded geometric edges.
- 0 missing authoritative edges.
- Adapter validation passed.
- BFS validation passed.

M01:

- 80 Lanelets, 8 Areas.
- 78 authoritative edges.
- 102 raw following edges.
- 24 excluded geometric edges.
- 0 missing authoritative edges.
- Adapter validation passed.
- BFS validation passed.

M06:

- 76 Lanelets, 8 Areas.
- 74 authoritative edges.
- 90 raw following edges.
- 16 excluded geometric edges.
- 0 missing authoritative edges.
- Adapter validation passed.
- BFS validation passed.

### 5.2 Routing coverage

- M01 and M06 multi-hop route tests passed.
- Every transition in the tested multi-hop routes was authoritative.
- M00 unreachable ordered-pair test passed.
- Excluded geometric transitions were not accepted.

### 5.3 Area reference validation

The adapter now builds an index of OSM Area source IDs and validates
Area and Lanelet references in both manifest directions.

Four negative tests passed:

- Unknown Area in lanelet_to_area rejected.
- Unknown Area in area_to_lanelet rejected.
- Unknown Lanelet in lanelet_to_area rejected.
- Unknown Lanelet in area_to_lanelet rejected.

After the patch, positive adapter/BFS regression on M00, M01,
and M06 passed.

## 6. P4-5 — Full M00-M08 adapter/BFS regression

All nine maps were tested with the current adapter.

For every map:

- Adapter status: ADAPTER_VALIDATED.
- BFS status: BFS_ROUTING_PASSED.
- Missing authoritative transitions: 0.
- Incorrectly accepted excluded geometric transitions: 0.
- Failed direct routes for authoritative edges: 0.

Aggregate result:

- Maps passed: 9/9.
- Maps failed: 0/9.

This full regression covers the adapter's seven validation checks
and BFS's six validation checks on each map.

Multi-hop routing and unreachable-pair tests were performed
separately as described in Section 5.2; they were not repeated
for every map in P4-5.

## 7. Engineering decisions retained

1. Do not merge or delete duplicate Lanelets.
2. Do not alter geometry extraction.
3. Do not alter authoritative topology.
4. Keep strict zero-extra-following-edge validation.
5. Do not silently filter extra edges during OSM export.
6. Keep the adapter authoritative-edge whitelist.
7. Fully explained extra edges remain REVIEW_REQUIRED.
8. Preserve PASS, REVIEW_REQUIRED, and FAIL semantics.

## 8. Release integrity

Phase 3 release checksum verification was performed during
Phase 4 release preflight and all listed entries passed.

Phase 4 source files, backups, specification, regression scripts,
and nine independent audit reports were inventoried.

The Phase 4 checksum manifest is maintained separately from
the Phase 3 release manifest.

P4-5 terminal output was observed during the interactive regression.
It was not independently preserved as a dedicated log file.

The release manifest records file integrity, not proof that
all temporary runtime logs or intermediate files were archived.

## 9. Overall conclusion

Phase 4 implementation and regression activities passed within
the scope described above.

The independent audit confirms geometry, identity, Area access,
and authoritative routing consistency across M00-M08.

The remaining raw RoutingGraph extra-following transitions are
fully correlated with duplicate geometry but remain unresolved
at the internal implementation-cause level.

Therefore, map export validation remains REVIEW_REQUIRED under
the unchanged Phase 3 strict validation contract.

Phase 4 does not claim universal support for every possible
MetaDrive pg_map_file configuration.
