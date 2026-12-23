# AVP Planning — Persistent Regression Matrix

**Milestone:** PP01.09.08 — Persistent Test Structure & Traceability (PT-R01–PT-R04).  
**Review date:** 2026-12-22.  
**Status:** source-based matrix prepared; local installation and formal approval pending.  
**Baseline:** approved RA-R05, 1495/1495 PASS; this review did not execute pytest or modify implementation/test source.

## 1. Evidence and scope

- Source bundle: `pt_source_review.zip`; SHA256 `c6b15d7f626a6887c7b4bfd98f4083196b71c0b404b7253c5c58814e23818371`.
- Approved checkpoint: `/home/duyhoang/avp_planning_evidence/ros_adapters_verified_vnhidrhq/ros_adapters_verified.json`; SHA256 `87bf40f919bb01806cae8d530e864fa935b5ce33d3849e94a4edcc9b225d2aca`.
- JUnit: `persistent_regression.xml` SHA256 `7db76883bd317a48a51268213abcc25aa66bf9bf14a5d5ae277544221c500fd5`; regression log SHA256 `4fc48442a2491c8f0f72a62cdf0c45f5a7120e103e5f1d3a31c8aedc5c1156d1`.
- All 118/118 repository files in review_manifest.json match their recorded hashes. 89/89 included files from the 93-package-fingerprint baseline match. The other four are the two LICENSE files and two resource markers, excluded from the review ZIP; local PT-R01 verified 93/93.
- 1495 unique XML identities map to 429 actual test function definitions across 28 modules, including parameterized cases; no failure/error/skip. This is executed-case traceability, not a statement of line/branch coverage.
- Contract basis: actual model validation, docstrings, interface annotations and adapter behavior, and test bodies (assertions, expected exceptions and inputs). No explicit approved Planning Foundation Contract IDs were found by PT-R02 discovery. Do not assign historical CM/CG/RA/etc. IDs based on filenames or counts.
- All 476 historical Prototype Tests, prior approved contracts, evidence and deferred requirements remain preserved; this archive does not contain the complete 476-case inventory or its original contract-to-test table. No claim is made that all 476 have been migrated.

## 2. Inventory

| Workstream | Modules | Test functions | Executed PASS cases |
|---|---:|---:|---:|
| Package smoke | 2 | 6 | 6 |
| Common Data Models | 16 | 264 | 907 |
| Configuration | 3 | 80 | 332 |
| Module Interfaces | 4 | 47 | 135 |
| ROS adapters | 3 | 32 | 115 |
| **Total** | **28** | **429** | **1495** |

Core: 24 modules, 393 functions, 1376 cases. Integration: 4 modules, 36 functions, 119 cases. Historical 1380 identities were preserved in RA-R05; 115 were added.

## 3. Implementation-to-test Regression Matrix

Each row covers only behavior represented by existing assertions. **DATA** = data contract, **FUNCTIONAL** = executed helper/converter logic, **INTERFACE** = signature and binding, **SYNTHETIC** = fixture-driven structural acceptance, **PACKAGE** = import smoke. All listed suites passed in RA-R05; this is not end-to-end algorithm validation. Test module paths are repository-relative. In the Source column, paths are relative to the corresponding Python package. Representative tests are exact function names; Appendix A gives all source-function anchors and executed case counts.

| Test module | Cases | Source contract / verified behavior | Evidence type | Representative executed functions | Limits |
|---|---:|---|---|---|---|
| [`avp_planning_core/test/test_package_import.py`](../../ros2_ws/src/avp_planning_core/test/test_package_import.py) | 2 | Core package import/version | PACKAGE | `test_package_import`; `test_package_version` | No installed-build proof. |
| [`avp_planning_core/test/unit/test_config_fingerprint.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_config_fingerprint.py) | 57 | config/fingerprint.py: schema v1, canonical payload, field sensitivity, normalized number equivalence, YAML order/comment independence, evaluation isolation | FUNCTIONAL | `test_planning_canonical_payload`; `test_planning_field_changes_fingerprint`; `test_yaml_key_order_and_comments_independent`; `test_normalized_signed_zero_equivalence`; `test_evaluation_changes_do_not_change_planning_hash` | No runtime map/scenario fingerprint binding. |
| [`avp_planning_core/test/unit/test_config_loader.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_config_loader.py) | 87 | config/loader.py: strict YAML schema, safe tags, duplicate/merge/non-string keys rejected, typed conversion, evaluation independence | FUNCTIONAL | `test_duplicate_keys_rejected`; `test_unsafe_yaml_tag_rejected`; `test_missing_field_rejected`; `test_motion_policy_conversion`; `test_invalid_cross_configuration`; `test_invalid_evaluation_does_not_block_planning` | No installed config discovery. |
| [`avp_planning_core/test/unit/test_configuration.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_configuration.py) | 188 | config/configuration.py: defaults, strict numeric domains, odd steering samples, boolean flags, aggregate type and collision step <= primitive length | DATA | `test_hybrid_astar_defaults`; `test_invalid_steering_samples`; `test_invalid_aggregate_dependencies`; `test_collision_step_exceeds_primitive`; `test_independent_search_and_overall_timeouts` | No planner execution or tuning performance. |
| [`avp_planning_core/test/unit/test_diagnostics.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_diagnostics.py) | 39 | models/diagnostics.py: module and candidate outcomes, success/failure metadata and retained failed candidates | DATA | `test_module_statuses`; `test_success_cannot_have_failed_module`; `test_candidate_failure_then_success`; `test_empty_diagnostics` | No execution telemetry or state management. |
| [`avp_planning_core/test/unit/test_enums.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_enums.py) | 113 | models/enums.py: exact 14 IntEnums, 93 members, 51 errors, no aliases; VehicleGear absent | DATA | `test_exact_enum_contract`; `test_individual_error_code_stability`; `test_total_enum_member_count`; `test_deferred_vehicle_gear_is_not_implemented` | No gear/ROS mapping. |
| [`avp_planning_core/test/unit/test_errors.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_errors.py) | 113 | models/errors.py: non-NONE codes, typed scopes, messages, optional IDs, frozen/slotted data | DATA | `test_none_error_code_is_rejected`; `test_error_scope_is_context_dependent`; `test_each_non_none_error_code_is_representable`; `test_error_is_data_not_exception` | No runtime recovery policy. |
| [`avp_planning_core/test/unit/test_foundation_interfaces.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_foundation_interfaces.py) | 29 | planning/budget.py, kinematics/vehicle_kinematics.py, collision/collision_checker.py: Protocol signatures/types, CollisionResult invariants | INTERFACE + DATA | `test_interface_signature`; `test_existing_model_type_bindings`; `test_uncertified_motion_can_be_invalid`; `test_invalid_collision_result` | No budget accounting, propagation, pose/swept collision. |
| [`avp_planning_core/test/unit/test_geometry.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_geometry.py) | 220 | models/geometry.py: finite numeric inputs, yaw range/periodicity, approximate boundary heading and tiny angle accuracy, ring structure, immutability | DATA | `test_pose_yaw_boundary_range`; `test_pose_boundary_heading_equivalence`; `test_pose_tiny_angle_absolute_accuracy`; `test_polygon_accepts_self_intersection_structurally` | Not topology or collision; exact tiny yaw and positive-zero gap (GAP-01). |
| [`avp_planning_core/test/unit/test_map_context.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_map_context.py) | 63 | models/map_context.py: metadata, parking area, distinct road/maneuver regions, holes, identity uniqueness and reference integrity | DATA | `test_map_context_preserves_separate_regions`; `test_drivable_region_preserves_holes`; `test_duplicate_obstacle_ids`; `test_unknown_approach_lanelet`; `test_unknown_obstacle_parking` | No map loading, projection, geometric validity or occupancy. |
| [`avp_planning_core/test/unit/test_metrics.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_metrics.py) | 44 | models/metrics.py: available vs unavailable path metrics, zero distinct from None, finite values, nonnegative counts, yaw bounds | DATA | `test_unavailable_path_metrics`; `test_zero_is_not_unavailable`; `test_excessive_yaw_error`; `test_negative_counts` | No measured runtime metrics. |
| [`avp_planning_core/test/unit/test_mission.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_mission.py) | 38 | models/mission.py: parking/unparking field exclusivity, resolved goal and authorized parking references | DATA | `test_invalid_parking_request`; `test_invalid_unparking_request`; `test_unparking_goal_must_match`; `test_unparking_source_must_be_authorized` | Goal generation is not tested; snapshot deferred. |
| [`avp_planning_core/test/unit/test_obstacles.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_obstacles.py) | 12 | models/obstacles.py: parked/fixed types, physical polygon retained, identifier/type checks | DATA | `test_parked_vehicle`; `test_fixed_obstacle`; `test_obstacle_preserves_physical_boundary` | No intersection/occupancy calculations. |
| [`avp_planning_core/test/unit/test_path.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_path.py) | 30 | models/path.py: outgoing direction/steering curvature, absolute arc length, shared cusp, stationary terminal, structural rejection | DATA | `test_reverse_preserves_steering_curvature`; `test_shared_direction_change_point`; `test_arc_length_is_not_chord_length`; `test_invalid_path_structure` | No kinematics, route validity or physical arc-length computation. |
| [`avp_planning_core/test/unit/test_planning_pipeline.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_planning_pipeline.py) | 5 | planning/planning_pipeline.py: plan signature, deferred PlanningRequest, existing type bindings, non-instantiability | INTERFACE | `test_pipeline_signature`; `test_pipeline_deferred_annotations`; `test_pipeline_has_no_request_placeholder` | No pipeline execution. |
| [`avp_planning_core/test/unit/test_planning_request.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_planning_request.py) | 18 | models/planning_request.py: RequestContext request ID, three hashes, timestamp, immutable values | DATA | `test_request_context`; `test_fingerprint_change`; `test_invalid_context_values`; `test_context_immutable` | Not full PlanningRequest or real snapshot binding. |
| [`avp_planning_core/test/unit/test_planning_result.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_planning_result.py) | 30 | models/planning_result.py: context hashes/poses, segment indices, half-open intervals, shared transition, zero-motion segment | DATA | `test_result_context`; `test_shared_transition_point`; `test_zero_motion_segment`; `test_invalid_segment_values` | No binding to live request or path. |
| [`avp_planning_core/test/unit/test_result_integration.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_result_integration.py) | 48 | models/planning_result.py: mission-specific success acceptance, path/metrics presence, failure reason, request-scope terminal error, complete segment coverage | SYNTHETIC | `test_success_rejects_wrong_mission_validation`; `test_success_rejects_collision_failure`; `test_failure_rejects_final_path_metrics`; `test_invalid_segment_coverage`; `test_terminal_error_requires_request_scope` | No validation-to-path, metrics-to-path, mission ordering or publication certification. |
| [`avp_planning_core/test/unit/test_route.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_route.py) | 28 | models/route.py: traversal ordering and repeats, nonzero signed lanelet IDs, lengths, empty and singleton rules | DATA | `test_route_preserves_traversal_order`; `test_negative_lanelet_id`; `test_empty_route_nonzero_length`; `test_short_reference_nonzero_length` | No Lanelet2 routing or matching. |
| [`avp_planning_core/test/unit/test_route_interfaces.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_route_interfaces.py) | 42 | map/map_repository.py, mission/mission_resolver.py, global_planner/global_route_planner.py, parking_planner/transition_pose_generator.py: signatures/deferred bindings, GlobalPlanningResult | INTERFACE + DATA | `test_lanelet2_deferred_annotations`; `test_mission_resolver_type_bindings`; `test_global_planner_deferred_annotations`; `test_success_rejects_empty_route`; `test_non_success_can_retain_partial_route` | No map/routing/resolution/transition execution. |
| [`avp_planning_core/test/unit/test_search_interfaces.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_search_interfaces.py) | 59 | planning/search_result.py, parking_planner/hybrid_astar.py, reeds_shepp.py, parking_planner.py, global_planner/road_path_planner.py, planning/path_integrator.py, validation/path_validator.py: signatures and SearchResult rules | INTERFACE + DATA | `test_hybrid_astar_type_bindings`; `test_reeds_shepp_type_bindings`; `test_path_integrator_type_bindings`; `test_deferred_annotations`; `test_non_success_rejects_path` | No search, analytic connection, path merge, validation. |
| [`avp_planning_core/test/unit/test_transition.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_transition.py) | 23 | models/transition.py: candidate ID, pose, nonzero lanelet ID, nonnegative route distance, finite score, lower-score convention | DATA | `test_transition_candidate`; `test_lower_score_has_higher_priority`; `test_invalid_values` | Sorting a synthetic pair is not candidate generation/ranking algorithm proof. |
| [`avp_planning_core/test/unit/test_validation.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_validation.py) | 42 | models/validation.py: exact 11 check IDs, FAIL reason, partial/unchecked rejection, mission-specific footprint applicability | DATA | `test_mandatory_check_inventory`; `test_any_failed_parking_check_rejects_path`; `test_unfinished_collision_check_rejects_path`; `test_complete_unparking_validation` | Synthetic statuses; no actual PathValidator execution. |
| [`avp_planning_core/test/unit/test_vehicle.py`](../../ros2_ws/src/avp_planning_core/test/unit/test_vehicle.py) | 46 | models/vehicle.py: dimensions, rear-axle offsets, steering radius/curvature, margin, signed speed/direction consistency | DATA | `test_turning_limits`; `test_body_center_offset`; `test_asymmetric_body_center`; `test_collision_dimensions`; `test_inconsistent_vehicle_state` | No physical motion, footprint transformation or gear binding. |
| [`avp_planning/test/test_package_import.py`](../../ros2_ws/src/avp_planning/test/test_package_import.py) | 4 | Integration package version and Core/ROS imports | PACKAGE | `test_core_dependency_import`; `test_ros_runtime_dependency_import` | No ROS node or installed build. |
| [`avp_planning/test/unit/test_geometry_adapter.py`](../../ros2_ws/src/avp_planning/test/unit/test_geometry_adapter.py) | 71 | adapters/geometry_adapter.py: normalized yaw/quaternion, sign equivalence, rejects invalid/nonplanar inputs, pose round trip and z policy | FUNCTIONAL | `test_quaternion_sign_equivalence`; `test_valid_quaternion_normalization`; `test_invalid_quaternion_rejected`; `test_non_planar_orientation_rejected`; `test_finite_z_is_discarded_without_mutation` | No TF or vehicle state binding. |
| [`avp_planning/test/unit/test_path_adapter.py`](../../ros2_ws/src/avp_planning/test/unit/test_path_adapter.py) | 33 | adapters/path_adapter.py: pose order, reverse vehicle orientation, cusp, frame/time copies, empty path and rejection | FUNCTIONAL | `test_preserve_vehicle_orientation`; `test_reverse_cusp_order_is_preserved`; `test_stamp_copies_are_independent`; `test_core_path_is_not_modified`; `test_invalid_nanosec_rejected` | nav_msgs/Path has no curvature/speed/gear contract; no publication. |
| [`avp_planning/test/unit/test_planning_result_adapter.py`](../../ros2_ws/src/avp_planning/test/unit/test_planning_result_adapter.py) | 11 | adapters/planning_result_adapter.py: structural SUCCESS converts; FAILURE returns None; source preserved, invalid timestamp rejected | FUNCTIONAL + SYNTHETIC | `test_successful_result_conversion`; `test_failure_returns_none`; `test_original_result_is_preserved`; `test_invalid_stamp_rejected_for_both_statuses` | Not runtime publication eligibility. |

## 4. Prototype / future algorithm traceability

Existing six `planning/test_*.py` scripts are outside the 1495-case baseline and reference the original GlobalRoutePlanner. Keep them intact; port relevant assertions when the replacement algorithm is implemented, not into Protocol tests. These links are candidate mappings, not executed persistent coverage.

| Historical source | Observed purpose/assertions | Destination when implemented | Status |
|---|---|---|---|
| `planning/test_lanelet_matching.py` | Expected nearest lanelet for three positions, finite distances | PP02 map / matching; route planner integration | Historical candidate |
| `planning/test_lanelet_heading_matching.py` | Reject wrong heading/outside; matching around junction, heading-dependent parallel lanes | Map matching / global route implementation | Historical candidate |
| `planning/test_centerline.py` | Prints centerline type/points; not an assertion-based test | Map centerline extraction | Diagnostic only |
| `planning/test_global_route_planner.py` | Waypoint counts, heading counts, positive/negative travel headings | Global route/reference path implementation | Historical candidate |
| `planning/test_build_global_path.py` | Expected lanelet sequence, waypoint shape/finite values/headings/path length | Global route/reference path implementation | Historical candidate |
| `planning/test_build_global_path_from_pose.py` | Expected matched start, lanelet sequence, initial/final coordinates and length | Pose matching and route construction | Historical candidate |
| `docs/pipeline/phase2_map_test_matrix.md` | M00–M06 map-generation candidates and N01/N02 reject candidates (original document explicitly design-only) | Map work, if relevant to Lanelet2 inputs | Historical spec; not current tests |
| `docs/pipeline/PHASE3_DECISION.md`, P3-1/P3-4; Phase 4/5 specs, M00–M08 export-validation JSON | Topology audit, authoritative edges and extra-edge classification in map-conversion track | Map validation/routing integration where applicable | Separate historical evidence, not AVP planner acceptance |

## 5. CM-I05 assessment and carry-forward

**Recommended status: OPEN — PARTIALLY TRACED / NON-BLOCKING for Planning Foundation.** Current checkpoint records IN_PROGRESS. Do not close CM-I05 as fully covered until its historical approved requirements and 476-case inventory can be reconciled against actual implementations. The present matrix closes the current source-suite inventory question: 28/28 suites, 429/429 function anchors and 1495/1495 executed identities are reconciled. It does not prove every previous Contract ID or prototype case migrated.

### Actual persistent coverage gap (not a production defect)

- **GAP-01 — exact yaw precision and sign of zero.** `test_pose_tiny_angle_absolute_accuracy` uses abs=1e-15 for ±1e-16 and ±smallest subnormal angles; that assertion permits zero in place of these inputs. `test_pose_yaw_normalization` compares expected zero numerically, so it does not distinguish +0.0 from -0.0. Current `Pose2D.__post_init__` uses math.remainder, the positive-pi guard and positive-zero canonicalization; previous approved CG-T04G.2 diagnostics D01–D06 already verified exact boundaries, tiny angles, positive zero and idempotence (84/84). The bundle does not contain those diagnostic files themselves. Recommend strengthen existing geometry assertions when implementing PP05 kinematics, before relying on these invariants in actual motion. Do not duplicate suites, change model code, or rerun tests in this documentation-only milestone.

### Deferred — not proof of algorithm correctness

| Scope | Present evidence | Required when implemented |
|---|---|---|
| PP02 map | MapContext/routing signatures and separate historic map docs | Read/validate actual Lanelet2 map, projection/TF, topology, polygon validity, occupancy, routing/matching where assigned. |
| PP03 mission/request/ROS input | VehicleState, MissionRequest, ResolvedMission, RequestContext models | VehicleGear, VehicleStateSnapshot, PlanningRequest and Vehicle State/Mission adapters; confirm actual speed/gear/frame/time semantics and stale/superseded inputs. |
| PP04 transition/route | TransitionCandidate, GlobalRoute, ReferencePath and GlobalPlanningResult | Feasible transition generation, ranking, route membership, reference path construction and mission-specific goal resolution per owning milestone. |
| PP05 kinematics/collision | Vehicle dimensions, VehicleKinematics and CollisionChecker Protocols, CollisionResult | Motion propagation/sampling, complete footprint and drivable-region containment, obstacles/contact and continuous swept-motion certification; preserve five Motion Certification Classifications with no invented numeric mapping. |
| Search & integration (owning milestones) | HybridAStar/ReedsShepp/RoadPathPlanner/ParkingPlanner/PathIntegrator/PathValidator/PlanningPipeline interfaces and synthetic results | Actual forward/reverse policy, feasible search, budget/cancellation, analytical connection, continuity, full final validation, request/path/metrics binding, publication gate. |
| PP01.09.09 | Source-level imports, metadata dependency chain and configs | Selective installed package build and installed data/adapter verification; CF-I01/02 SOURCE RESOLVED until runtime check. |

No new issue IDs or milestone numbering are assigned here. Existing issue/deferred registers and Contract decisions remain unchanged until user approval. Maintain RA-D01–RA-D10, RA-I02 deferred PP03, CG-I10 deferred non-blocking, PC-I01 non-blocking, all other previously approved statuses.

## 6. Maintenance rule (minimal workflow)

1. Keep existing 1495 identities as baseline; do not rewrite older evidence. Add tests beside the owning algorithm only when real behavior is implemented or a concrete defect/boundary gap needs a regression.
2. Verify behavior with targeted tests during implementation. Run full persistent regression at the owning milestone closure or after shared behavior changes, not for document-only edits.
3. Record exact suite/function and case-count changes, distinguish synthetic tests from algorithm execution, and preserve historical baseline hash and new evidence paths. Do not equate source-level PASS or geometry conversion with safe path publication.
4. Carry forward all 476 Prototype Tests without claiming migration until the historical inventory is available and semantic equivalents are confirmed.

## Appendix A — exact function-to-executed-case inventory

Paths and source line anchors below come from the reviewed ZIP. Each `test_name@Lline (n)` denotes an actual test definition and the number of matching unique passing JUnit cases (including parametrization). This appendix is a traceability index, not a new suite or a claim of branch coverage.

### `ros2_ws/src/avp_planning_core/test/test_package_import.py` — 2 functions / 2 PASS cases

`test_package_import@L6` (1), `test_package_version@L11` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_config_fingerprint.py` — 17 functions / 57 PASS cases

`test_fingerprint_schema_version@L104` (1), `test_planning_fingerprint_format@L109` (1), `test_evaluation_fingerprint_format@L119` (1), `test_planning_fingerprint_deterministic@L131` (1), `test_evaluation_fingerprint_deterministic@L139` (1), `test_evaluation_canonical_payload@L147` (1), `test_planning_canonical_payload@L167` (1), `test_planning_field_changes_fingerprint@L307` (31), `test_evaluation_field_changes_fingerprint@L337` (3), `test_yaml_key_order_and_comments_independent@L355` (1), `test_evaluation_changes_do_not_change_planning_hash@L393` (1), `test_planning_changes_do_not_change_evaluation_hash@L427` (1), `test_normalized_integer_and_float_equivalence@L465` (1), `test_normalized_signed_zero_equivalence@L489` (1), `test_invalid_planning_fingerprint_input@L517` (5), `test_invalid_evaluation_fingerprint_input@L528` (5), `test_configuration_types_are_not_interchangeable@L535` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_config_loader.py` — 32 functions / 87 PASS cases

`test_load_valid_configuration@L157` (6), `test_vehicle_parameters@L171` (1), `test_motion_policy_conversion@L199` (3), `test_hybrid_astar_default_values@L217` (1), `test_validation_default_values@L228` (1), `test_mission_execution_default_values@L239` (1), `test_evaluation_default_values@L250` (1), `test_unknown_field_rejected@L269` (6), `test_missing_field_rejected@L298` (6), `test_empty_mapping_rejected@L329` (6), `test_invalid_yaml_root@L362` (5), `test_invalid_yaml_syntax@L390` (3), `test_duplicate_keys_rejected@L407` (1), `test_nested_duplicate_keys_rejected@L425` (1), `test_non_string_keys_rejected@L452` (3), `test_yaml_merge_keys_rejected@L472` (1), `test_unsafe_yaml_tag_rejected@L488` (1), `test_missing_file_rejected@L502` (1), `test_invalid_utf8_rejected@L515` (1), `test_invalid_reference_point@L541` (6), `test_derived_vehicle_fields_rejected@L562` (1), `test_invalid_vehicle_parameters@L582` (1), `test_invalid_motion_policy@L615` (7), `test_invalid_hybrid_astar_values@L656` (11), `test_invalid_evaluation_rate@L680` (1), `test_load_planning_configuration@L700` (1), `test_evaluation_independent_of_planning@L725` (1), `test_invalid_evaluation_does_not_block_planning@L744` (1), `test_missing_planning_file_rejected@L776` (5), `test_invalid_cross_configuration@L796` (1), `test_string_path_supported@L819` (1), `test_yaml_key_order_independent@L830` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_configuration.py` — 31 functions / 188 PASS cases

`test_planning_constraints_defaults@L65` (3), `test_motion_policy_is_required@L82` (1), `test_invalid_motion_policy@L92` (4), `test_hybrid_astar_defaults@L102` (1), `test_validation_defaults@L120` (1), `test_mission_execution_defaults@L133` (1), `test_evaluation_defaults@L146` (1), `test_nonfinite_numeric_values@L206` (51), `test_invalid_numeric_types@L214` (34), `test_negative_numeric_values@L221` (17), `test_integer_to_float_normalization@L228` (17), `test_positive_fields_reject_zero@L249` (7), `test_yaw_upper_bound@L272` (4), `test_numeric_overflow_rejected@L290` (1), `test_negative_zero_normalized@L298` (1), `test_valid_steering_samples@L318` (3), `test_invalid_steering_samples@L328` (6), `test_invalid_steering_sample_types@L337` (3), `test_invalid_max_iterations@L346` (2), `test_invalid_iteration_types@L355` (3), `test_invalid_reeds_shepp_flags@L371` (8), `test_reeds_shepp_flags_can_be_disabled@L377` (1), `test_evaluation_rate_bounds@L396` (2), `test_planning_configuration@L412` (1), `test_invalid_aggregate_dependencies@L446` (5), `test_collision_step_exceeds_primitive@L458` (1), `test_collision_step_equals_primitive@L470` (1), `test_collision_step_smaller_than_primitive@L485` (1), `test_independent_search_and_overall_timeouts@L495` (1), `test_configuration_models_are_immutable@L530` (5), `test_aggregate_is_immutable@L538` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_diagnostics.py` — 16 functions / 39 PASS cases

`test_module_diagnostic@L38` (1), `test_module_statuses@L47` (5), `test_invalid_module_values@L63` (6), `test_invalid_module_types@L80` (6), `test_elapsed_time_normalized@L86` (1), `test_candidate_failure@L93` (1), `test_candidate_success@L100` (1), `test_success_cannot_have_failed_module@L110` (1), `test_invalid_candidate_values@L123` (2), `test_invalid_candidate_types@L138` (4), `test_empty_diagnostics@L144` (1), `test_candidate_failure_then_success@L155` (1), `test_invalid_diagnostics_types@L183` (6), `test_module_immutable@L194` (1), `test_candidate_immutable@L200` (1), `test_diagnostics_immutable@L206` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_enums.py` — 11 functions / 113 PASS cases

`test_enum_inherits_int_enum@L182` (14), `test_exact_enum_contract@L191` (14), `test_enum_has_no_aliases@L205` (14), `test_enum_rejects_undefined_value@L214` (14), `test_individual_error_code_stability@L224` (51), `test_exact_enum_class_inventory@L231` (1), `test_total_enum_member_count@L249` (1), `test_error_code_count@L256` (1), `test_enum_types_are_distinct@L260` (1), `test_motion_policy_is_independent_of_parking_mode@L272` (1), `test_deferred_vehicle_gear_is_not_implemented@L284` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_errors.py` — 20 functions / 113 PASS cases

`test_valid_error_construction@L27` (1), `test_optional_fields_default_to_none@L35` (1), `test_valid_optional_fields@L42` (1), `test_required_fields_cannot_be_omitted@L56` (3), `test_invalid_code_type@L81` (7), `test_invalid_scope_type@L98` (7), `test_none_error_code_is_rejected@L103` (1), `test_invalid_message_type@L112` (5), `test_empty_or_whitespace_message@L121` (5), `test_invalid_optional_field_type@L134` (8), `test_empty_optional_field@L150` (8), `test_field_content_is_preserved@L162` (3), `test_error_fields_are_immutable@L180` (5), `test_error_is_frozen_dataclass@L190` (1), `test_error_has_exact_fields@L195` (1), `test_error_uses_slots@L208` (1), `test_error_rejects_new_attributes@L222` (1), `test_error_scope_is_context_dependent@L237` (3), `test_each_non_none_error_code_is_representable@L256` (50), `test_error_is_data_not_exception@L262` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_foundation_interfaces.py` — 9 functions / 29 PASS cases

`test_interface_cannot_be_instantiated@L33` (3), `test_interface_signature@L119` (10), `test_existing_model_type_bindings@L136` (1), `test_valid_collision_result@L150` (1), `test_collision_result_with_obstacle@L159` (1), `test_outside_drivable_region@L173` (1), `test_uncertified_motion_can_be_invalid@L182` (1), `test_collision_result_is_immutable@L190` (1), `test_invalid_collision_result@L269` (10).

### `ros2_ws/src/avp_planning_core/test/unit/test_geometry.py` — 34 functions / 220 PASS cases

`test_model_field_contract@L53` (3), `test_polygon_default_holes@L60` (1), `test_point_valid_coordinates@L80` (8), `test_pose_valid_coordinates@L100` (6), `test_point_invalid_numeric_type@L144` (26), `test_pose_invalid_numeric_type@L156` (39), `test_point_invalid_numeric_value@L181` (10), `test_pose_invalid_numeric_value@L193` (15), `test_pose_yaw_normalization@L229` (17), `test_pose_yaw_periodicity@L242` (7), `test_pose_yaw_boundary_range@L295` (12), `test_pose_boundary_heading_equivalence@L311` (4), `test_pose_tiny_angle_absolute_accuracy@L332` (4), `test_polygon_valid_structure@L356` (9), `test_polygon_invalid_exterior_type@L377` (5), `test_polygon_insufficient_exterior_vertices@L397` (6), `test_polygon_invalid_exterior_element@L413` (6), `test_polygon_invalid_holes_container@L430` (5), `test_polygon_invalid_hole_ring_type@L444` (4), `test_polygon_insufficient_hole_vertices@L459` (5), `test_polygon_invalid_hole_element@L474` (5), `test_polygon_validates_every_hole@L481` (1), `test_polygon_accepts_self_intersection_structurally@L488` (1), `test_polygon_accepts_collinear_vertices_structurally@L496` (1), `test_polygon_accepts_external_hole_structurally@L508` (1), `test_polygon_accepts_overlapping_holes_structurally@L522` (1), `test_geometry_frozen_fields@L544` (7), `test_geometry_slots@L559` (3), `test_geometry_value_equality_and_hash@L575` (3), `test_polygon_preserves_ring_objects@L582` (1), `test_polygon_nested_exterior_is_immutable@L594` (1), `test_polygon_nested_hole_is_immutable@L601` (1), `test_polygon_nested_vertex_is_frozen@L608` (1), `test_geometry_standard_library_dependencies@L617` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_map_context.py` — 29 functions / 63 PASS cases

`test_parking_area@L100` (1), `test_parking_yaw_normalization@L112` (1), `test_parking_negative_area_id@L122` (1), `test_parking_empty_approach_allowed@L129` (1), `test_invalid_parking_values@L158` (8), `test_invalid_parking_types@L179` (8), `test_multiple_drivable_polygons@L187` (1), `test_drivable_region_preserves_holes@L199` (1), `test_empty_drivable_region@L226` (1), `test_invalid_drivable_region_types@L237` (2), `test_map_metadata@L243` (1), `test_invalid_metadata_values@L265` (9), `test_invalid_metadata_types@L281` (3), `test_map_context@L289` (1), `test_map_context_preserves_separate_regions@L299` (1), `test_map_context_without_obstacles@L310` (1), `test_map_context_with_parked_vehicle@L320` (1), `test_duplicate_lanelet_ids@L337` (1), `test_duplicate_area_ids@L346` (1), `test_duplicate_parking_ids@L358` (1), `test_duplicate_obstacle_ids@L370` (1), `test_unknown_approach_lanelet@L381` (1), `test_unknown_obstacle_parking@L395` (1), `test_invalid_scenario_identity@L416` (2), `test_invalid_context_types@L438` (9), `test_parking_immutable@L446` (1), `test_metadata_immutable@L452` (1), `test_drivable_region_immutable@L458` (1), `test_map_context_immutable@L464` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_metrics.py` — 11 functions / 44 PASS cases

`test_success_metrics@L28` (1), `test_unavailable_path_metrics@L37` (1), `test_zero_is_not_unavailable@L51` (1), `test_invalid_float_values@L80` (15), `test_invalid_float_types@L97` (10), `test_negative_counts@L112` (4), `test_invalid_count_types@L128` (8), `test_maximum_yaw_error@L134` (1), `test_excessive_yaw_error@L144` (1), `test_float_normalization@L153` (1), `test_metrics_immutable@L160` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_mission.py` — 14 functions / 38 PASS cases

`test_forward_parking@L65` (1), `test_reverse_parking@L74` (1), `test_unparking@L84` (1), `test_invalid_parking_request@L104` (6), `test_invalid_unparking_request@L122` (5), `test_invalid_mission_types@L141` (6), `test_resolved_parking@L149` (1), `test_resolved_unparking@L159` (1), `test_unparking_goal_must_match@L171` (1), `test_unparking_source_must_be_authorized@L183` (1), `test_invalid_resolved_values@L206` (6), `test_invalid_resolved_types@L225` (6), `test_mission_immutable@L235` (1), `test_resolved_mission_immutable@L241` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_obstacles.py` — 6 functions / 12 PASS cases

`test_parked_vehicle@L42` (1), `test_fixed_obstacle@L55` (1), `test_obstacle_preserves_physical_boundary@L71` (1), `test_empty_obstacle_identifiers@L87` (4), `test_invalid_obstacle_types@L104` (4), `test_obstacle_immutable@L112` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_path.py` — 17 functions / 30 PASS cases

`test_path_point_fields@L33` (1), `test_reverse_preserves_steering_curvature@L50` (1), `test_empty_path@L62` (1), `test_single_stationary_point@L70` (1), `test_forward_path@L79` (1), `test_reverse_path@L93` (1), `test_shared_direction_change_point@L106` (1), `test_arc_length_is_not_chord_length@L120` (1), `test_invalid_curvature@L153` (3), `test_invalid_accumulated_distance@L163` (4), `test_stationary_nonzero_curvature@L169` (1), `test_invalid_point_types@L184` (4), `test_path_requires_tuple@L199` (1), `test_path_requires_path_points@L205` (1), `test_invalid_path_structure@L254` (6), `test_path_point_immutable@L260` (1), `test_planning_path_immutable@L268` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_planning_pipeline.py` — 5 functions / 5 PASS cases

`test_pipeline_cannot_be_instantiated@L16` (1), `test_pipeline_signature@L22` (1), `test_pipeline_deferred_annotations@L36` (1), `test_pipeline_existing_type_bindings@L49` (1), `test_pipeline_has_no_request_placeholder@L58` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_planning_request.py` — 5 functions / 18 PASS cases

`test_request_context@L24` (1), `test_fingerprint_change@L41` (3), `test_invalid_context_values@L64` (7), `test_invalid_context_types@L83` (6), `test_context_immutable@L91` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_planning_result.py` — 12 functions / 30 PASS cases

`test_result_context@L47` (1), `test_result_context_fingerprint_change@L71` (3), `test_invalid_context_values@L94` (6), `test_invalid_context_types@L118` (7), `test_context_immutable@L130` (1), `test_road_segment@L137` (1), `test_parking_segment@L148` (1), `test_shared_transition_point@L165` (1), `test_zero_motion_segment@L202` (1), `test_invalid_segment_values@L224` (3), `test_invalid_segment_types@L245` (4), `test_segment_immutable@L257` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_result_integration.py` — 22 functions / 48 PASS cases

`test_parking_success@L275` (1), `test_unparking_success@L287` (1), `test_failed_candidates_allowed_on_success@L298` (1), `test_failure_result@L307` (1), `test_failure_without_terminal_error@L316` (1), `test_success_requires_final_path@L329` (1), `test_success_rejects_empty_path@L335` (1), `test_success_rejects_wrong_mission_validation@L344` (1), `test_success_rejects_partial_validation@L353` (1), `test_success_rejects_collision_failure@L364` (1), `test_success_rejects_failure_reason@L383` (1), `test_success_rejects_terminal_error@L395` (1), `test_success_requires_path_metrics@L417` (5), `test_failure_rejects_final_path@L429` (1), `test_failure_requires_reason@L439` (2), `test_failure_rejects_segments@L451` (1), `test_failure_rejects_final_path_metrics@L470` (5), `test_terminal_error_requires_request_scope@L491` (2), `test_invalid_segment_coverage@L516` (6), `test_zero_motion_segment_allowed@L535` (1), `test_invalid_result_types@L573` (12), `test_result_immutable@L579` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_route.py` — 18 functions / 28 PASS cases

`test_global_route@L17` (1), `test_route_preserves_traversal_order@L28` (1), `test_negative_lanelet_id@L38` (1), `test_empty_route@L48` (1), `test_empty_route_nonzero_length@L58` (1), `test_invalid_lanelet_id_types@L76` (4), `test_zero_lanelet_id@L85` (1), `test_invalid_route_length@L98` (4), `test_invalid_route_length_type@L107` (1), `test_reference_path@L116` (1), `test_empty_reference_path@L135` (1), `test_single_reference_pose@L146` (1), `test_short_reference_nonzero_length@L164` (2), `test_invalid_reference_pose_types@L181` (2), `test_invalid_reference_lanelet_ids@L191` (1), `test_invalid_reference_length@L205` (3), `test_global_route_immutable@L218` (1), `test_reference_path_immutable@L229` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_route_interfaces.py` — 18 functions / 42 PASS cases

`test_interface_cannot_be_instantiated@L53` (4), `test_interface_signature@L109` (6), `test_map_context_type_binding@L121` (1), `test_lanelet2_deferred_annotations@L129` (1), `test_mission_resolver_type_bindings@L145` (1), `test_global_planner_deferred_annotations@L154` (1), `test_transition_generator_deferred_annotations@L166` (1), `test_success_result@L209` (1), `test_non_success_result@L223` (4), `test_non_success_can_retain_partial_route@L236` (4), `test_result_is_immutable@L249` (1), `test_success_requires_route@L260` (1), `test_success_requires_reference_path@L269` (1), `test_success_rejects_empty_route@L278` (1), `test_success_rejects_empty_reference_path@L290` (1), `test_success_rejects_failure_reason@L303` (1), `test_non_success_requires_reason@L315` (8), `test_invalid_result_types@L334` (4).

### `ros2_ws/src/avp_planning_core/test/unit/test_search_interfaces.py` — 15 functions / 59 PASS cases

`test_protocol_cannot_be_instantiated@L70` (6), `test_interface_signature@L154` (7), `test_hybrid_astar_type_bindings@L166` (1), `test_reeds_shepp_type_bindings@L188` (2), `test_path_integrator_type_bindings@L202` (1), `test_deferred_annotations@L244` (3), `test_success_result@L280` (1), `test_non_success_result@L300` (4), `test_non_success_rejects_path@L319` (4), `test_non_success_requires_reason@L339` (8), `test_success_requires_non_empty_path@L358` (2), `test_success_rejects_failure_reason@L369` (1), `test_result_is_immutable@L381` (1), `test_elapsed_time_normalization@L398` (5), `test_invalid_result_fields@L438` (13).

### `ros2_ws/src/avp_planning_core/test/unit/test_transition.py` — 8 functions / 23 PASS cases

`test_transition_candidate@L25` (1), `test_lower_score_has_higher_priority@L34` (1), `test_negative_lanelet_id@L50` (1), `test_zero_route_distance@L58` (1), `test_invalid_values@L80` (9), `test_invalid_types@L99` (8), `test_numeric_normalization@L105` (1), `test_candidate_immutable@L117` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_validation.py` — 23 functions / 42 PASS cases

`test_mandatory_check_inventory@L66` (1), `test_passing_check@L83` (1), `test_failed_check_with_index@L91` (1), `test_failed_check_without_index@L104` (1), `test_failed_check_at_first_point@L115` (1), `test_invalid_check_values@L136` (4), `test_invalid_check_types@L157` (5), `test_failed_check_requires_reason@L172` (2), `test_complete_parking_validation@L183` (1), `test_complete_unparking_validation@L196` (1), `test_unparking_requires_footprint_na@L217` (1), `test_any_failed_parking_check_rejects_path@L230` (11), `test_unfinished_collision_check_rejects_path@L257` (2), `test_unparking_collision_failure@L273` (1), `test_partial_validation@L294` (1), `test_empty_validation@L317` (1), `test_duplicate_check_rejected@L334` (1), `test_validation_requires_tuple@L346` (1), `test_invalid_validation_item@L355` (1), `test_invalid_mission_type@L364` (1), `test_validation_order_independent@L371` (1), `test_check_immutable@L386` (1), `test_validation_immutable@L393` (1).

### `ros2_ws/src/avp_planning_core/test/unit/test_vehicle.py` — 18 functions / 46 PASS cases

`test_vehicle_dimensions@L37` (1), `test_turning_limits@L43` (1), `test_body_center_offset@L62` (1), `test_asymmetric_body_center@L73` (1), `test_collision_dimensions@L86` (1), `test_zero_safety_margin@L97` (1), `test_invalid_vehicle_values@L129` (16), `test_invalid_vehicle_types@L141` (3), `test_invalid_derived_dimensions@L147` (1), `test_vehicle_parameters_immutable@L157` (1), `test_valid_vehicle_state@L173` (5), `test_inconsistent_vehicle_state@L203` (6), `test_invalid_speed@L219` (3), `test_invalid_speed_type@L229` (1), `test_invalid_pose_type@L239` (1), `test_invalid_direction_type@L249` (1), `test_reverse_preserves_vehicle_heading@L259` (1), `test_vehicle_state_immutable@L274` (1).

### `ros2_ws/src/avp_planning/test/test_package_import.py` — 4 functions / 4 PASS cases

`test_package_import@L6` (1), `test_package_version@L11` (1), `test_core_dependency_import@L16` (1), `test_ros_runtime_dependency_import@L24` (1).

### `ros2_ws/src/avp_planning/test/unit/test_geometry_adapter.py` — 13 functions / 71 PASS cases

`test_yaw_to_unit_planar_quaternion@L43` (9), `test_yaw_round_trip@L57` (9), `test_quaternion_sign_equivalence@L75` (9), `test_valid_quaternion_normalization@L96` (2), `test_invalid_quaternion_rejected@L137` (7), `test_non_planar_orientation_rejected@L151` (2), `test_planar_tilt_within_tolerance@L170` (2), `test_nonfinite_yaw_rejected@L195` (3), `test_invalid_yaw_type_rejected@L205` (3), `test_pose_round_trip@L212` (9), `test_nonfinite_position_rejected@L251` (9), `test_finite_z_is_discarded_without_mutation@L267` (1), `test_invalid_message_type_rejected@L297` (6).

### `ros2_ws/src/avp_planning/test/unit/test_path_adapter.py` — 13 functions / 33 PASS cases

`test_preserve_point_order_and_heading@L66` (2), `test_preserve_vehicle_orientation@L107` (6), `test_reverse_cusp_order_is_preserved@L141` (1), `test_frame_and_stamp_preserved@L185` (2), `test_stamp_copies_are_independent@L212` (1), `test_core_path_is_not_modified@L239` (1), `test_empty_path_conversion@L264` (1), `test_invalid_path_type@L282` (4), `test_blank_frame_rejected@L295` (3), `test_invalid_frame_type@L310` (3), `test_invalid_stamp_type@L325` (3), `test_invalid_nanosec_rejected@L340` (2), `test_valid_time_boundaries@L360` (4).

### `ros2_ws/src/avp_planning/test/unit/test_planning_result_adapter.py` — 6 functions / 11 PASS cases

`test_successful_result_conversion@L168` (2), `test_failure_returns_none@L203` (2), `test_original_result_is_preserved@L215` (1), `test_invalid_result_type@L247` (3), `test_invalid_stamp_rejected_for_both_statuses@L263` (2), `test_invalid_nanosec_rejected@L277` (1).

## PT-R04 completion gate

PT-R01 discovery and PT-R02 source review: complete. PT-R03 matrix prepared. PT-R04: install only this new documentation file, preserve approved source and evidence; record local document SHA256 and user formal approval. No full regression rerun needed for this document-only change.
