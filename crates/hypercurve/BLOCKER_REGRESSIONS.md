# Blocker regression coverage

Every committed change that claims to resolve, remove, or safely discharge an
exact-topology blocker must retain a named regression. The regression must
exercise the decision that formerly blocked; a test that only checks blocker
provenance does not satisfy this gate.

The current history audit covers blocker-resolution commits whose resolved
paths remain reachable in the current API, plus the all-family `CurveRegion2`
milestone. Removed report-only algebraic handoff types are outside this gate
because neither their blocker nor their resolver remains executable. The legacy
region Boolean engine was removed in `bab47bd66`, and the public split and
overlap constructors in `31d1aeef5`. The table tracks the branch decisions,
overlap correspondences and regularized sets exercised by their current consumers.

| Resolved blocker | Regression |
| --- | --- |
| Authored range checks lost query cancellation and reported subdivision on failed derivative evaluation. Preserve the original chart and its inward derivatives across restriction and reversal. | `restricted_interior_cancellation`, `restricted_endpoint_cancellation`, `restricted_evaluation_reports_its_own_operation`, `restricted_rational_knots_use_inward_jets` |
| Interrupted spline parameter evaluation could report undecided ordering. Preserve scalar cancellation and retry on the same carrier. | `polynomial_seam_cancellation`, `nurbs_seam_cancellation`, `open_span_cancellation`, `wrapped_parameter_cancellation`, `spline_stop_before_publication`, `rational_parameter_with_signal_keeps_exact_jets` |
| Selected circle overlap returned a degenerate projection when the rational and radical terms both vanished | `circle_parallel_overlap_retains_selected_boundaries_and_policy` |
| Qualified boundaries or candidate roots blocked exact finite clipping | `selected_projection_replays_selected_boundaries_under_the_original_policy`, `selected_projection_charges_fresh_observations_and_rejects_strict_replay`, `selected_projection_keeps_qualified_bounds_on_a_nonconstant_fiber`, `selected_endpoint_charges_are_scoped_to_the_owning_projection` |
| The numeric guide missed a second circle contact near tangency | `parallel_chord_keeps_both_near_tangent_circle_contacts` |
| A collapsed circular parallel blocked both outer joins at a notch or one join at an eroded reflex corner | `round_dilation_keeps_both_lips_of_a_collapsed_notch`, `eroding_a_frame_rounds_the_collapsed_notch_in_its_hole`, `four_vertex_opening_uses_both_ends_of_a_collapsed_arc`, `full_zone_opening_retains_the_reflex_vertex` |
| Mixed-family `CurveRegion2` workload covering the 67 pathological fixture cells and four exact Boolean operations | `full_pathological_native_workload_decides_all_268_exact_booleans`; `pathological_pi_weight_conic_decides_native_booleans_without_projection`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` |
| Algebraic polyline region crossings and all four Boolean operations (`77c36fad9`) | `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`AlgebraicPolylineContacts`); `shared_demo_conic_cubic_contacts_are_complete`; `shared_demo_cubic_pair_contacts_are_complete` |
| Mixed-family rational-quadratic `RealSign` selection and complex curved Booleans (regression audit `ec05df412`) | `pathological_cell_reaches_curved_intersections_and_decidable_polygon_booleans`; `implicit_conic_route_replays_degree_elevated_line_contact_in_both_orders`; `algebraic_tangent_order_handles_distinct_generators_with_disjoint_enclosures`; corpus case `MixedFamilyRealSign` |
| Real-coefficient conic/cubic parameter images for transcendental weights | `pathological_pi_weight_conic_decides_native_booleans_without_projection`; `rational_point_image_transforms_exact_real_linear_root`; corpus case `RealCoefficientConicParameterImage` |
| Uniform-weight general rational-Bezier region orientation and explicit nonuniform rational interior-side evidence | persisted proptest seed `2055c38f4a356202e7de1c96398eb4e9f7f47a8cf7cb2221081b5b4f8dacf283`; `saved_uniform_cubic_preserves_the_cap_and_cancels_shared_sides`; `uniform_weight_rational_beziers_use_exact_polynomial_moments`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`UniformWeightGeneralRationalArea`); `authored_loop_semantics_support_reversed_nonuniform_rational_regions` |
| A rational quadratic control touches the rectangle while the entire arch stays below it. The vertical gap is 2/3. | persisted proptest seed `c9284dbf7fbc9f12482123e148f9368604cb39c42dbb5a596ca7c479bd3fc729`; `saved_control_on_rectangle_leaves_a_strict_gap` |
| Rational/cubic contact discarded by an unsound algebraic candidate-image interval accelerator | persisted proptest seed `df5adb6252abf2023ed022a724fde67811356d8f24b1b7897472929fa32b8c82`; `retired_candidate_interval_pruning_completes`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`CandidateImageIntervalPruning`) |
| Degree-twelve rational intersection parameter mapped through a cubic rational coordinate | Hypersolve `rational_image_supports_degree_twelve_source_with_cubic_map`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`RationalImageDegreeBound`) |
| Finite exact line-image contacts hidden by degree-elevated projective base factors, including algebraic contact parameters | persisted proptest seed `523b6319840126b06ce95d28a203f63f83762651332045afdb62d6f3858f577d`; `implicit_conic_route_replays_quadratic_line_contact`; `exact_line_image_route_replays_algebraic_conic_contact`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`FiniteLineImageContactReplay`) |
| XOR traversal at a shared endpoint with four incident carriers selected one outgoing half-edge twice | persisted proptest seed `692f0be287f7802dfea1328438bbba68a15a180b672b3f3f8296b26caf991a10`; `shared_endpoint_xor_completes`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`SharedEndpointXorTraversal`) |
| An algebraic conic chart proved an extension contact outside `[0, 1]` but dropped that absence proof before replaying an interior rational-quadratic/cubic contact | persisted proptest seed `3b1daff23b05a6bee1a9c78a2c902941e1dc4c7b767f5b7903b90bbc165b410f`; `implicit_conic_route_retains_an_interior_rational_quadratic_cubic_contact`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`ConicChartAbsencePropagation`) |
| Polynomial-graph replay rejected a valid general-rational/cubic contact when the two resultant projections had different candidate counts | `polynomial_graph_replay_accepts_unequal_resultant_projection_counts`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`PolynomialGraphProjectionReplay`) |
| Specializing a rational-curve resultant at an integer sample canceled its leading eliminated coefficient, so interpolation used a lower-degree Sylvester determinant and shifted the retained roots | `resultant_replay_retains_an_interior_nonuniform_rational_cubic_contact`; Hypersolve `rational_resultant_preserves_specialized_degree_drop_identity`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`RationalResultantDegreeDropSampling`) |
| Independently degree-elevated line images reached a `RealSign` resultant blocker before their exact partial overlap was replayed | persisted proptest seed `1b148efd4f31020f4f09d713a65b897d5475a442fc3de8cdb03dad07a7cae5c5`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`DegreeElevatedLineImageOverlap`); `independently_elevated_edges_keep_the_exact_overlap_correspondence` |
| Endpoint deflation changed the retained carrier of a remaining algebraic conic root, but shared simple-root classification still required the original pre-deflation polynomial | persisted proptest seed `b3f6311940f997e36caddf509424ef76e40326cffea4c73b4b38f296769c16ca`; `simple_root_certificate_accepts_an_endpoint_deflated_algebraic_carrier`; `conic_endpoint_root_isolation_completes`; `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`ConicEndpointRootIsolation`) |
| Affine-transformed degree-elevated lines in curved region Booleans | `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`TransformedDegreeElevatedLineImage`) |
| Coincident circular conics with different seams or reversed traversal, circular contacts at line endpoints, and translated circle intersections | `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`CircularConicSharedComponent`, `ReversedProjectiveConicOverlap`, `CircularLineEndpointReplay`, `DistinctCircularConicContacts`); `coincident_circle_booleans_preserve_the_disk_and_canonical_empty` |
| Subtraction with signed compound circular boundaries and intersecting thermal spokes | `retired_exact_curve_region_boolean_failures_remain_in_the_corpus` (`SignedCompoundCircularSubtraction`, `ThermalSpokeCircularSubtraction`) |
| The general Sturm isolator returned `Ordering` uncertainty after 256 dyadic steps even when exact certificates continued to locate roots near a domain or represented-root boundary | `unit_root_isolation_has_no_fixed_dyadic_depth_limit`; `finite_interval_isolation_has_no_fixed_dyadic_depth_limit` (108 rational, irrational, repeated, close-pair, signed-scale, and finite-extension cases across both policies) |
| Simultaneous exact straight-skeleton line events (`eb53eb143`) | `non_general_position_l_shape_materializes_terminal_vertex_event`; `non_general_position_line_fixtures_complete_exactly` |
| Straight-skeleton edge events and collapse nodes across several edge-length radicals; terminal ridges through multi-way vertex events (28 November 2026) | `general_convex_footprints_complete_exactly`, `concave_footprints_with_split_events_complete_as_trees`, `fully_simultaneous_collapses_stay_trees` |
| Exact branch order and traversal at shared vertices | `certified_branch_order_matches_exact_vector_order`; `shared_endpoint_xor_completes`; `tangent_ordered_traversal_rejects_equal_second_order_outgoing_tangents` |
| Regularization of opposite and partially shared boundaries | `reversed_internal_overlap_traversal_materializes_union_boundary`; `promoted_region_boolean_resolves_partial_reversed_shared_line_boundaries`; `region_intersection_removes_authored_internal_and_canceled_boundaries` |
| Clone-shared additive cancellation below the sign-refinement floor | `shared_cancellation_resolves_rational_weight_monotonicity_blocker`; `shared_cancellation_resolves_rational_evaluation_and_bounds_blockers`; `shared_cancellation_resolves_disjoint_rational_contact_blocker`; Hyperreal `add_cancels_structurally_shared_term_across_nested_sum`, `atan2_shared_cancellation_resolves_positive_y_below_refinement_floor`, `computable_atan2_shared_cancellation_resolves_positive_y`, and `computable_atan2_shared_cancellation_resolves_negative_y` |
| Exact quadratic-surd equality at a convex erosion collapse | `unified_region_convex_erosion_keeps_symbolic_diagonal_offsets_and_collapse_exact`; Hyperreal `exact_sign_reduces_quadratic_surd_field_identities`, `exact_sign_orders_nonzero_quadratic_surds`, and `opposite_sign_quadratic_surd_is_certified_nonzero` |
| Overlap orientation, split ranges and materialized traversal after removal of the public overlap constructors | `native_line_dispatch_retains_partial_overlap_ranges_and_split_endpoints`; `path_overlap_orientation_feeds_canonical_region_boolean_side_logic`; `reversed_internal_overlap_traversal_materializes_union_boundary` |
| Simple Bezier arrangement branches (`27a79a429`) | `tangent_ordered_traversal_resolves_simple_branch_vertex`; `tangent_ordered_traversal_uses_second_order_for_equal_outgoing_tangents`; `tangent_ordered_traversal_rejects_equal_second_order_outgoing_tangents` |
| Fully certified rational and analytic selected-fiber contacts constructed under `APPROXIMATE_512` rejected later `STRICT` replay | `selected_parallel_normal_circle_keeps_contacts_when_center_refines_to_exact`; `selected_parallel_normal_circle_intersects_genuinely_analytic_parallel_in_one_fiber` |
| A selected-fiber angle query used its construction policy instead of the caller's requested terminal policy | `selected_fiber_angle_query_observes_its_requested_policy` |
| Rational circle-contact tangent dot products used the opposite traversal sign, including cached pair-radial publication | `rational_circle_tangent_dot_follows_both_traversals`; `selected_parallel_normal_circle_keeps_contacts_when_center_refines_to_exact` |
| Rational-circle component boundary isolation panicked when its retained center refined to an exact value | `selected_fiber_rational_overlap_keeps_exact_center`; `selected_fiber_rational_component_publishes_its_isolated_endpoint` |
| Certified selected-fiber overlaps and isolated component endpoints rejected STRICT replay after APPROXIMATE_512 construction | `selected_fiber_rational_overlap_replays_certified_policy`; `selected_fiber_rational_component_publishes_its_isolated_endpoint` |
| Reversed selected-fiber overlap shortcuts paired the wrong source/circle endpoints in mapping, inversion, and point location | `selected_fiber_rational_overlap_keeps_exact_center`; `selected_fiber_rational_overlap_replays_certified_policy` |
| A vanishing squared circle incidence on the conjugate speed sheet published false overlap arcs instead of the authored tangent contact or empty result | `selected_fiber_rational_component_rejects_the_conjugate_circle` |
| Ordinary rational and analytic-parallel angular queries used construction policy instead of the caller's permitted terminal | `mapped_rational_angle_query_observes_requested_policy`; `mapped_parallel_angle_query_observes_requested_policy`; `nonrepresented_center_transverse_chamfer_inverts_by_correlated_point` |
| An analytic-parallel bracket cache could replay terminal-consumed evidence into STRICT or a forced-strict subpass after caller-policy forwarding | `mapped_parallel_bracket_cache_does_not_launder_a_terminal` |
| Represented rational-value and diameter-coordinate caches forgot actual terminal provenance instead of preserving it until independent certification | `mapped_circle_rational_cache_preserves_consumed_policy`; `mapped_circle_diameter_cache_preserves_consumed_policy`; `nonrepresented_center_nonrational_chamfer_inverts_with_retained_authority` |
| Circle-pair, recursive pair, chord, and coincident-overlap angle queries ignored the requested terminal policy | `mapped_pair_angle_queries_observe_requested_policy_on_both_sides`; `recursive_pair_angle_queries_observe_requested_policy_on_both_sides`; `mapped_chord_angle_query_observes_requested_policy`; `mapped_overlap_angle_queries_observe_requested_policy` |
| A terminal-resolved overlap endpoint missed the forward-refinement path and selected the antipodal inverse image, reversing its angular ordering | `mapped_overlap_angle_queries_observe_requested_policy` (mapped analytic source, both terminal-resolved endpoints, repeated STRICT and forced-strict replay) |
| Reuse of a retained Sturm certificate for simple and repeated isolated roots | `retained_sturm_certificate_classifies_mixed_root_multiplicity` |

The exact curved-region Boolean property saves random seeds in
[`hypercurve_curve_region_boolean_fuzz.proptest-regressions`](tests/hypercurve_curve_region_boolean_fuzz.proptest-regressions).
Proptest runs the current strategy with those seeds before generating
fresh cases. The comment on each seed records the minimized pair.
Keep the seed and add a deterministic test of that pair in
[the Boolean suite](tests/hypercurve_curve_region_boolean_fuzz.rs).
List both in the table so the geometry remains covered if the strategy
changes. Every retired failure category must also have a named geometry
in `retired_failure_corpus`. The corpus test compares its IDs against
`RetiredFailure::ALL`, so deleting the last reproducer for a retired category
fails the regression gate.

From the workspace root, check the index and run the packages that own its
witnesses. The index check resolves authored test names and retired
categories. It checks that every saved seed is indexed and every indexed seed
is present. The workspace workflow runs this check.
`boolean_property_loads_all_saved_seeds` compares the native loader's
output with the checked-in records. To replay the saved seeds without
generating new cases, run the filtered test below. The last two commands
exercise the owning packages more broadly.

```bash
python3 scripts/test-blocker-regressions.py
HYPERCURVE_EXACT_BOOLEAN_FUZZ_CASES=0 cargo test --release --locked -p hypercurve \
  --test hypercurve_curve_region_boolean_fuzz -- boolean_property_loads_all_saved_seeds \
  generated_exact_curve_region_booleans_complete_and_match_immediate_results
cargo test --locked -p hypercurve -p hypersolve -p hyperreal --all-features --all-targets
cargo test --locked -p hypercurve -p hypersolve -p hyperreal --no-default-features --lib --tests
```
