# Phase 6 — Lanelet2 Identity-Based Exporter
## Prototype Release Candidate
Date: 2026-12-17

### Scope
This release candidate contains an isolated prototype modification to
`export_metadrive_lanelet2_fine.py`.

The production workspace was not modified. The original source snapshot,
pre-patch exporter, prototype patch, regression artifacts and E2E artifacts
are retained as evidence.

### Technical approach
The prototype replaces global coordinate-based Point/LineString reuse
with an authoritative endpoint identity model. A disjoint-set structure
unifies Lanelet endpoints only where authoritative Lanelet-to-Lanelet
and Lanelet-to-Area / Area-to-Lanelet relations require shared identity.

### Regression results
Exporter validation reports for M00-M08:
- 9/9 status PASS.
- 10/10 checks true in every report.
- No missing authoritative following edges.
- No unexpected following edges.
- RoutingGraph validity errors: 0.
- Geometry round-trip error below 1 mm.

Stress fixtures include M01 (increased parking count) and M06
(repeated parking configuration).

### End-to-end result
P6_1_7_E2E_M00_01 completed all 10 pipeline stages with exit code 0.
Final pipeline validation status: PASS.

M00 E2E OSM SHA-256:
2f71ff5f95ff553079a3af8890adc57573e0d9b83bc96be6e56dfb625affcc68

The E2E M00 OSM is byte-identical to the M08 deterministic-repeat OSM.

### Independent Area validation
The E2E M00 Area audit passed 29/29 checks:
- 4 Areas reloaded.
- Each Area has one closed clockwise outer ring.
- Lanelet/Area access relations share Point IDs.
- Each Area has exactly 2 incoming and 2 outgoing relations.
- OSM hash unchanged by the audit.

Other recorded independent Area audits:
M00 identity test 31/31; M01 55/55; M02 31/31; M03 29/29;
M04 29/29; M05 29/29; M06 55/55; M07 29/29; M08 29/29.

Only the audit scripts still present in /tmp at packaging time are
included in this package. The recorded results above are historical
test outputs; missing scripts are not represented as archived scripts.

### Source integrity
- Original source snapshot: 18/18 checksums valid.
- Production workspace: 18/18 files match the original snapshot.
- Prototype: exactly one source file differs from the snapshot:
  `export_metadrive_lanelet2_fine.py`.
- Original production exporter SHA-256:
  `042278ed5ffdb00da841602c4eef0b77030726887aafb894233e3f5a0a3af1ff`
- Prototype exporter SHA-256:
  `42462de959d1c3e65f65e63c1b06ed835489267e147f0922df15ddeb17bc2bd4`

### Limitations and release status
This is a prototype release candidate, not a production deployment.
The evidence covers the tested M00-M08 fixtures and the M00 E2E run.
It does not establish correctness for every possible MetaDrive pg_map_file
configuration or arbitrary map topology.

Production source has not been changed. Promotion requires a separate,
explicit integration decision and subsequent production-level verification.
