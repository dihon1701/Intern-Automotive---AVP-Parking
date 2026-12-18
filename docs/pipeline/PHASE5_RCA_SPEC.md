# PHASE5_RCA_SPEC.md

**Status:** DRAFT --- for review and approval\
**Phase:** 5 --- Root Cause Analysis (RCA) of extra Lanelet2
RoutingGraph `following()` transitions\
**Workspace target:**
`~/metadrive_lanelet2_pipeline_v2/PHASE5_RCA_SPEC.md`\
**Prepared:** 2026-12-16\
**Execution status:** No Phase 5 experiment has been run under this
specification. No production source has been modified for Phase 5.

------------------------------------------------------------------------

## 1. Purpose

Phase 5 investigates the conditions under which raw Lanelet2
`RoutingGraph::following()` returns directed transitions absent from the
authoritative Lanelet-to-Lanelet topology. This is an RCA-only phase:
identify and document causes; do not implement a production fix or
change the pipeline or validation contract.

## 2. Approved choices

  -----------------------------------------------------------------------
  Decision                Selection               Consequence
  ----------------------- ----------------------- -----------------------
  Scope                   `rca`                   Investigation/report
                                                  only; no production
                                                  fix.

  Hypothesis order        `h1`                    H1 duplicate geometry
                                                  first, then H2--H5
                                                  based on findings.

  Reproduction            `both`                  Existing M00--M08
                                                  evidence plus isolated
                                                  minimal OSM fixtures.
  -----------------------------------------------------------------------

H1 is prioritized, not presumed true.

## 3. Verified Phase 4 starting facts

  Map           Lanelets   Authoritative L→L   Raw following    Extra
  ----------- ---------- ------------------- --------------- --------
  M00                 40                  38              46        8
  M01                 80                  78             102       24
  M02                 40                  38              46        8
  M03                 40                  38              46        8
  M04                 40                  38              46        8
  M05                 40                  38              46        8
  M06                 76                  74              90       16
  M07                 40                  38              46        8
  M08                 40                  38              46        8
  **Total**      **436**             **418**         **514**   **96**

Phase 4 observed 96 extra raw transitions; all 96 correlated with
duplicate Lanelet geometry under the existing audit classification; zero
unexplained extras; zero missing authoritative L→L edges; and zero
RoutingGraph validity errors. All nine maps remain `REVIEW_REQUIRED`
because the strict zero-extra condition is unmet.

**Critical distinction:** 96/96 correlation is an observed association,
not proof of Lanelet2's internal cause.

Existing Phase 4 tolerances: duplicate geometry `1e-6 m`; Lanelet
round-trip `1e-3 m`; Area geometry/access `1e-3 m`. These tolerances are
not interchangeable. Lanelet→Area and Area→Lanelet relations are outside
the primary L→L `following()` RCA target.

The workspace `~/metadrive_lanelet2_pipeline_v2` is not a Git
repository. Phase 4 integrity is tracked by backups and SHA256
manifests. The full P4-5 M00--M08 adapter/BFS output was observed
interactively; no separate complete P4-5 log was saved.

## 4. Problem definition

-   **Authoritative edge:** directed Lanelet→Lanelet transition in the
    authoritative topology manifest.
-   **Raw following edge:** directed transition returned by Lanelet2
    `following()`.
-   **Extra edge:** raw following edge absent from the authoritative
    directed edge set.
-   **Missing authoritative edge:** authoritative edge absent from the
    raw following set.
-   **Duplicate-geometry group:** Lanelets identified as duplicate by
    the declared comparison procedure and tolerance.

All comparisons preserve edge direction. Do not reduce directed edges to
unordered pairs.

## 5. Research questions

1.  What are the exact source/target Lanelet IDs for each of the 96
    extra edges?
2.  Which edges involve duplicate-geometry groups, and how?
3.  What geometric relationship exists between each source/target pair
    (duplicate, shared boundary, endpoint contact, near contact,
    intersection, overlap, or unknown)?
4.  What are the centerline directions and boundary point-order
    relationships?
5.  Which Lanelet attributes and traffic-rule settings apply?
6.  Does the transition exist in the in-memory model, or appear only
    after OSM export/reload?
7.  Can the condition be reproduced in a minimal OSM fixture?
8.  Does changing one controlled factor change the result while a
    matched control remains unchanged?
9.  Which hypotheses are confirmed, partially supported, rejected,
    inconclusive, or not tested?

## 6. Hypotheses and order

### H1 --- Duplicate Lanelet geometry (first priority)

Investigate exact duplicate groups, their member IDs, and whether each
extra edge connects: - two Lanelets in the same duplicate group; - one
duplicate-group member and one non-member; or - two Lanelets in
different groups / no identified group.

Compare boundaries using the documented direct/swapped and
forward/reverse methods; record centerline geometry and orientation;
establish whether duplication exists before export, after reload, or
both.

Evaluate subclaims separately: - **H1a:** every observed extra edge has
at least one endpoint in a duplicate group. - **H1b:** an extra edge
connects two members of the same duplicate group. - **H1c:** duplicate
geometry alone is sufficient to produce an extra `following()` edge in a
minimal fixture. - **H1d:** changing only the duplicate condition
prevents that edge in a matched fixture.

Do not infer H1b--H1d from aggregate Phase 4 correlation.

### H2 --- Boundary and endpoint relationships

After H1 is documented, investigate shared/coincident boundaries,
endpoint touching or near-touching, intersections, partial overlaps,
longitudinal/lateral proximity, and directionality. Record measured
distances and tolerances; visual proximity alone is not a topological
proof.

### H3 --- Direction and orientation

Investigate centerline start/end direction, left/right boundary point
order, same/opposite orientation, and whether reversing only a fixture's
direction changes the result. Keep direction changes separate from shape
changes.

### H4 --- Lanelet attributes and traffic rules

Inventory actual loaded subtype, location, participant/regulatory
attributes, traffic-rule configuration, and other attributes shown by
the actual construction path to affect routing. Distinguish absent
attributes from explicit values. Do not assume causality.

### H5 --- OSM representation and serialization

Investigate OSM node/way/relation identity and sharing, coordinate
precision, relation membership, boundary reuse, and differences between
in-memory and post-reload graphs. Attribute an effect to serialization
only with a paired before/after comparison.

## 7. Investigation stages and gates

### P5-0 --- Read-only preflight

-   Confirm workspace and Phase 4 evidence paths.
-   Verify Phase 4 checksums before consuming release evidence.
-   Identify exact M00--M08 OSM, authoritative topology,
    duplicate-geometry, and independent audit artifacts.
-   Record Lanelet2 version, traffic rules, participants, and
    RoutingGraph construction settings.
-   Establish a new Phase 5 evidence/output directory.

No production-source or existing-release edits. **Gate:** stop if input
identity/integrity cannot be established.

### P5-1 --- Inventory all 96 extra edges

For every M00--M08 map: 1. Enumerate raw directed `following()` edges
and compare with authoritative directed edges. 2. Export every extra
with map ID, source ID, target ID, and stable edge identifier. 3. Attach
duplicate group IDs and match method/tolerance. 4. Record geometry
descriptors, centerline directions, endpoints, boundary relationships,
relevant attributes, and OSM identities where available. 5. Classify
geometry relations using explicit measurable rules; retain `unknown`
when evidence is insufficient. 6. Preserve direction and original
identities; do not silently deduplicate records.

Deliver an edge-level machine-readable inventory and summary. **Gate:**
reconcile exactly with the Phase 4 totals; explicitly flag ambiguous
cases.

### P5-2 --- H1-first analysis on real maps

Evaluate H1a and H1b separately. Select representative extra-edge cases
from distinct duplicate groups and map configurations; identify matched
non-duplicate controls where available. Compare M00/M01/M06 and the
remaining M00--M08 cases. Preserve counterexamples and confounders. This
observational stage cannot prove sufficiency or causality.

**Gate:** document which H1 subclaims remain testable in minimal
fixtures.

### P5-3 --- Minimal OSM fixture design

Create fixtures only in a new Phase 5 test directory. Each fixture must
identify its real-map source case, purpose, expected raw and
authoritative edges, and single controlled variable. Include a
reproduction fixture and matched negative/control fixture. Keep
unrelated geometry, IDs, attributes, traffic-rule settings, and OSM
structure identical. Validate loadability before interpreting
RoutingGraph results.

H1 fixtures first. H2--H5 fixtures wait until H1 findings are documented
and the next test is scheduled. A fixture that fails to load is an
invalid experiment, not evidence against a hypothesis.

### P5-4 --- Controlled experiments

For each approved fixture pair: 1. State hypothesis and prediction
before execution. 2. Declare treatment/control and exactly one
independent variable. 3. Record fixed variables and tool/library
settings. 4. Run both through the same RoutingGraph construction path.
5. Capture raw directed edges, validity errors, authoritative
comparison, and relevant measurements. 6. Repeat important cases. 7.
Compare in-memory and post-reload behavior where relevant. 8. Preserve
inputs, outputs, logs, commands, and checksums.

Do not bundle geometry, topology, attributes, or serialization changes
into one experiment. Interaction tests require a separate rationale and
plan.

### P5-5 --- H2--H5

After H1 verdicts are recorded, prioritize the next hypothesis from
unresolved evidence. Use minimal fixture/control pairs and one variable
at a time. Test interactions only after individual factors and only with
documented justification. Any change to the order after H1 must be
recorded before the affected experiment.

### P5-6 --- Synthesis and closure

Produce the complete 96-edge inventory, hypothesis evidence table,
fixture definitions/results, verdicts, limitations, and recommendation
for any separately scoped future engineering phase. Phase 5 closes with
an RCA report, not a production patch.

## 8. Reproduction plan --- both tracks

### Track A: real M00--M08 maps

  Map           Extra edges to inventory
  ----------- --------------------------
  M00                                  8
  M01                                 24
  M02                                  8
  M03                                  8
  M04                                  8
  M05                                  8
  M06                                 16
  M07                                  8
  M08                                  8
  **Total**                       **96**

Track A establishes the observed population and cross-map consistency;
it is observational, not causal proof.

### Track B: minimal OSM fixtures

  -----------------------------------------------------------------------
  Fixture class           Purpose                 Expected evidence
  ----------------------- ----------------------- -----------------------
  H1 reproduction         Reproduce a selected    Relevant directed extra
                          real-map H1 condition   edge appears

  H1 matched control      Change only H1 factor   Predicted edge does not
                                                  appear, if H1 predicts
                                                  absence

  H1 tolerance boundary   Probe declared          Result recorded with
                          duplicate tolerance     exact
                          boundary                geometry/tolerance

  Later H2--H5 fixtures   Isolate one factor per  Treatment/control
                          hypothesis              difference attributable
                                                  to that factor
  -----------------------------------------------------------------------

Determine exact fixture count after P5-1/P5-2; do not invent it in
advance.

## 9. Data and experiment records

Each edge record should include, where available: `map_id`, `edge_id`,
`source_lanelet_id`, `target_lanelet_id`, `is_authoritative`,
`is_extra`, source/target duplicate group IDs, same-group flag,
duplicate match method/tolerance, centerline directions, endpoint
coordinates, boundary relationship, minimum relevant distance,
source/target attributes, OSM relation/way IDs, in-memory and
post-reload presence, classification, and notes.

Unknown/unavailable fields must be explicit (`null` plus reason), not
guessed.

Each experiment record must include experiment/hypothesis IDs,
fixture/control IDs and checksums, independent variable and values,
fixed variables, construction settings, prediction, observation,
interpretation, repetitions, versions, artifact paths/checksums,
deviations, and limitations.

## 10. Controls, integrity, and non-goals

Mandatory controls: - Fresh uniquely named Phase 5 output directory. -
Verify inputs before analysis; preserve M00--M08 and Phase 4 evidence. -
Preserve directed edge identity. - Matched treatment/control fixtures;
one independent variable at a time. - Record exact tolerances, units,
Lanelet2 version, traffic rules, participants, and graph construction
settings. - Separate in-memory from post-reload results. - Retain
negative results, invalid fixture attempts, logs, commands, and
checksums.

Explicit non-goals: 1. Modify
`~/metadrive_lanelet2_pipeline_run_20261208_03`. 2. Modify
`~/metadrive_lanelet2_phase1_release_20261211`. 3. Patch production
sources or orchestrator. 4. Merge/delete/rewrite duplicate Lanelets. 5.
Change authoritative topology or manifest. 6. Filter extra transitions
in exporter or adapter. 7. Relax/redefine strict zero-extra validation.
8. Change adapter whitelist to conceal raw RoutingGraph behavior. 9.
Treat Area access relations as L→L `following()` edges. 10. Claim
universal behavior beyond tested versions and conditions.

Any production fix requires a separately agreed phase/specification
after the RCA report.

## 11. Evidence standards and verdicts

A hypothesis is **CONFIRMED within tested conditions** only if: 1.
Relevant real-map observations are identified precisely. 2. A minimal
fixture reproduces the behavior. 3. A matched control does not reproduce
it as predicted. 4. Exactly one independent variable differs. 5. The
result changes as predicted when that variable changes. 6. The result is
repeatable. 7. Confounders and alternative explanations are documented.
8. The claim is bounded to the tested versions, settings, geometry, and
OSM conditions.

Verdicts: - **CONFIRMED:** all minimum requirements met for a bounded
claim. - **PARTIALLY SUPPORTED:** association or narrower subclaim
supported, but causality/sufficiency not established. - **REJECTED
(within tested conditions):** controlled results contradict the stated
hypothesis within tested conditions. - **INCONCLUSIVE:** fixture
validity, controls, repeatability, or evidence is insufficient. - **NOT
TESTED:** no experiment was performed.

A failed-to-load fixture is not a negative result. Real-map correlation
is not causal proof. One fixture does not establish a universal Lanelet2
rule.

## 12. Exit criteria

Phase 5 may close when: 1. All 96 original extra edges are represented
exactly once, or discrepancies are explicitly reconciled. 2. H1 is
evaluated first, with separate subclaim verdicts. 3. H2--H5 are tested
or explicitly marked not tested/inconclusive with reasons and
evidence-based priority. 4. At least one relevant H1 condition has a
minimal OSM reproduction and matched control, unless a documented
prerequisite prevents valid reproduction. 5. Every executed experiment
has saved inputs, outputs, settings, logs, and checksums. 6. The RCA
report separates observations, hypotheses, experimental results, and
conclusions. 7. No baseline/release/source/topology/whitelist/zero-extra
rule is changed. 8. The tested environment and limits of generalization
are stated.

Completion does **not** require every hypothesis to be confirmed or
every extra edge to be eliminated. The deliverable is a defensible,
reproducible account of what is known and unknown.

## 13. Planned deliverables

Create each artifact only when its stage is approved and completed: -
`PHASE5_RCA_SPEC.md` --- this specification. -
`PHASE5_EXPERIMENT_MATRIX.md` --- cases, controls, variables,
predictions, status. - `PHASE5_EDGE_INVENTORY.json` (or documented
equivalent) --- all 96 extra edges. - `PHASE5_TEST_SUMMARY.md` ---
verified execution results. - `PHASE5_RCA_REPORT.md` --- verdicts,
evidence, limitations, follow-on recommendation. -
`PHASE5_RELEASE_SHA256SUMS.txt` --- checksums for the declared evidence
package.

Do not create placeholder results or checksum manifests before artifacts
exist.

## 14. Approval and execution gates

This document records the selected choices and proposed plan; it does
not itself authorize experiments or source changes.

1.  Review and approve this specification.
2.  Approve P5-0 read-only preflight.
3.  Review P5-0 results before P5-1.
4.  Review the P5-1 inventory before fixture construction.
5.  Approve each experiment batch and expected artifacts before
    execution.
6.  Keep production-source edits out of Phase 5.

**Current state:** specification draft only. No Phase 5 experiment has
been run; no minimal OSM fixture has been created; no production source
has been modified for Phase 5.
