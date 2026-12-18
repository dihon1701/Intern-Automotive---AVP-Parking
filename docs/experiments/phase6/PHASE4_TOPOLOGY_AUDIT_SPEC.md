# Phase 4 - Topology Audit Specification

## 1. Purpose

Define an independent audit for Lanelet2 OSM export and reload.

The audit verifies:
- Lanelet and Area object integrity.
- Lanelet and Area geometry integrity.
- Authoritative Lanelet-to-Lanelet topology.
- Authoritative Lanelet-to-Area access.
- Authoritative Area-to-Lanelet access.

This specification does not change geometry extraction,
classification, authoritative topology generation, or routing policy.

## 2. Inputs

Required inputs:
- metadrive_lanelet2_model_fine.json
- metadrive_lanelet2_authoritative_topology_fine.json
- metadrive_topology_report_fine.json
- metadrive_lanelet2_candidate_fine.osm

The audit must inspect the OSM after loading it through Lanelet2.

The manifest must not be treated as proof that the OSM
contains the same topology.

## 3. Object Integrity

### Lanelets
- Reloaded Lanelet count must match model count.
- Every source_lane_id must be preserved.
- Source Lanelet IDs must be unique.
- Every model Lanelet must map to exactly one reloaded Lanelet.

### Areas
- Reloaded Area count must match model count.
- Every source_area_id must be preserved.
- Source Area IDs must be unique.
- Every model Area must map to exactly one reloaded Area.

## 4. Geometry Integrity

### Lanelet geometry
- Compare left and right boundaries against model geometry.
- Use the existing 0.001 m (1 mm) round-trip tolerance.
- Check all boundary points, not only endpoints.

### Area geometry
- Verify outer and inner boundary counts.
- Compare reloaded Area polygon geometry with model polygon.
- Normalize ring representation by removing a duplicated closing point.
- Match polygon vertices cyclically, allowing a different starting
  vertex and either traversal direction.
- Verify ring closure and valid polygon geometry.
- Use a provisional coordinate error tolerance of 0.001 m (1 mm).
- Report absolute polygon area difference as a diagnostic;
  do not use an unvalidated area-difference threshold for PASS.
- The 1 mm Area coordinate tolerance passed the M00 audit.
  It remains subject to M01-M08 regression.

## 5. Lanelet-to-Lanelet Topology

Compare authoritative Lanelet-to-Lanelet edges with
Lanelet2 RoutingGraph following() edges.

Required checks:
- Missing authoritative edges = 0.
- Unexpected following edges = 0 for PASS.
- Existing duplicate-geometry correlation remains diagnostic.
- Fully explained extra edges remain REVIEW_REQUIRED.
- Do not merge or delete Lanelets to force PASS.
- Do not silently filter extra edges.

## 6. Lanelet-to-Area Access

For every authoritative Lanelet-to-Area edge:

- Source Lanelet must exist after OSM reload.
- Target Area must exist after OSM reload.
- Source and target IDs must match authoritative topology.
- The terminal endpoint of the source Lanelet must
  geometrically contact the target Area outer boundary.
- Compare endpoint distance using a provisional tolerance
  of 0.001 m (1 mm).
- Compare the endpoint and shared graph node information
  against the authoritative topology.
- Confirm the tolerance against M01-M08 regression.

M00 observed behavior:
- 8 of 8 access relations have terminal endpoint distance 0 m.
- All 8 pass the provisional 1 mm tolerance.

## 7. Area-to-Lanelet Access

For every authoritative Area-to-Lanelet edge:

- Source Area must exist after OSM reload.
- Target Lanelet must exist after OSM reload.
- Source and target IDs must match authoritative topology.
- The initial endpoint of the target Lanelet must
  geometrically contact the source Area outer boundary.
- Compare endpoint distance using a provisional tolerance
  of 0.001 m (1 mm).
- Compare the endpoint and shared graph node information
  against the authoritative topology.
- Confirm the tolerance against M01-M08 regression.

M00 observed behavior:
- 8 of 8 access relations have initial endpoint distance 0 m.
- All 8 pass the provisional 1 mm tolerance.

## 8. Important Semantic Distinction

Lanelet-to-Area and Area-to-Lanelet relations are stored
separately from Lanelet2 RoutingGraph following().

The adapter currently derives parking_entries and parking_exits
from authoritative manifest records.

Therefore:
- Manifest cardinality alone is not independent OSM validation.
- Area existence alone is not proof of access topology.
- Reloaded object mapping and geometric endpoint checks
  must be performed independently.
- This audit does not claim that Lanelet2 RoutingGraph
  contains direct Area routing edges.

## 9. Status Contract

PASS:
- All required objects are present and uniquely mapped.
- Geometry checks pass.
- No authoritative Lanelet-to-Lanelet edge is missing.
- No unexpected Lanelet-to-Lanelet following edge exists.
- All Area access relations pass identity and geometry checks.

REVIEW_REQUIRED:
- No hard integrity failure exists.
- Any remaining review condition is explicitly reported.
- Fully explained duplicate-geometry extra transitions
  remain REVIEW_REQUIRED under the Phase 3 contract.

FAIL:
- Missing or duplicate source objects.
- Missing authoritative Lanelet-to-Lanelet edges.
- Unexpected unexplained following edges.
- Lanelet or Area geometry exceeds its approved coordinate tolerance.
- Area ring closure, boundary structure, or polygon validity fails.
- Missing or incorrectly mapped Area access objects.
- Area access endpoint geometry fails its approved tolerance.
- Invalid or incomplete audit inputs.

## 10. Regression Requirements

The audit must eventually run against:
- M00 baseline
- M01 parking_count
- M02 radius
- M03 length
- M04 lane_width
- M05 start_position
- M06 repeated parking
- M07 exit_length
- M08 deterministic repeat

Negative tests must use temporary copies and must not modify
the baseline, release snapshot, or production OSM files.

## 11. Non-goals

This phase does not:
- Merge geometrically duplicate Lanelets.
- Delete Lanelets.
- Change authoritative topology.
- Change geometry extraction.
- Relax strict zero-extra-edge validation.
- Claim that geometric contact alone proves route semantics.
- Modify the routing adapter policy.

## 12. Current M00 Evidence

- Reloaded Lanelets: 40
- Reloaded Areas: 4
- L->Area relations: 8
- Area->L relations: 8
- L->Area terminal endpoint contacts: 8/8
- Area->L initial endpoint contacts: 8/8
- Observed Area access endpoint distance: 0 m
- Area polygon maximum coordinate error: 7.14176343498992e-07 m
- Area polygon maximum absolute area difference:
  5.214579687162768e-06 m^2
- All 4 Area rings closed after reload
- Each Area: 1 outer boundary, 0 inner boundaries,
  2 entries and 2 exits
- Area coordinate tolerance: 0.001 m, provisional and passed on M00
- Lanelet2 OSM representation:
  - 40 type=lanelet relations
  - 4 type=multipolygon relations

These results establish the M00 audit design.
They do not yet establish full M00-M08 Area audit regression.
