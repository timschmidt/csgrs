# Future work: exact-composition performance and S5–S7 consolidation

This file records the remaining directions from the 2026 API and machinery review: what is still open, the evidence behind each direction, and approaches that were measured and rejected, so they are not repeated.

The detailed chronological log, including commit hashes, timings and samples, is `exactcore-hyper-comparison/audits/hypercurve-api-review-2026-09-12/implementation.md`. The original review is `review.md` beside it.


The straight skeleton, including holes, weights, faces, roofs and mitred offsets, has its own plan in [`STRAIGHT_SKELETON_PLAN.md`](STRAIGHT_SKELETON_PLAN.md).

## Current state

The 2026-11-04 nonlinear-chart increment extends finite-map line sections,
jointly injective shared-chart pair incidence and simple-loop orientation, with
source-selected contacts and inverse queries in admitted selected fields. A
selected ordinate can become another graph's abscissa through the existing
joint-query fiber-rank verifier when univariate pullback is unavailable. Isolated pullback
zeros and disjoint domains identified by a noninjective map have explicit
regressions. Distinct affine images validate resultant candidates on both
original branches. The [HyperBRep support matrix](../hyperbrep/docs/SUPPORT_MATRIX.md#booleans)
and [implementation ledger](../hyperbrep/docs/IMPLEMENTATION_STATUS.json) hold
the linked scope and qualification record: a nonlinear tensor cap now admits
and replays; its transverse recut now also completes reconstruction, checked
fresh-process replay and another exact cut.
Continuous pullbacks, general preimage enumeration, distinct nonlinear charts,
nonzero offsets and general corner edits remain open; this is not general
operation closure.

The follow-on selected-coefficient increment adds caller-field resultants for
isolated chord contacts through nonlinear maps and retains selected-field
queries on supporting-line intersection points. Fresh native replay followed by
another line intersection and split is exercised through HyperBRep. The same
linked ledger records resource units, qualification and the then-failing
transverse solid graph; continuous components and scalar-only BRep trim/contact
plumbing remain open.

At the selected-trim milestone, Hypercurve consumed foreign selected points
through the same coordinate-level resultant, including vertical-level fallback
and exact finite range exclusion. HyperBRep retained selected clipping/contact
parameters and point images and supplied plane pcurves on selected tensor
sections without requiring an injective ambient plane projection. Line-cut
replay and dual-chart consumers passed at that revision. The full solid recut
reached a scalar-only topology blocker.

The retained-boundary bridge increment also consumes certified
parameter-preserving rational line views in sections of mapped polynomial
branches. Native unmapped rational incidence retains its existing component
and tangent recipes. A shared affine-form proof lookup replays selected line
points without an evaluator fallback cycle; the selected rational-overlap
policy regression guards that distinction. BRep now exercises outer/hole
bridges, partition winding, shared-edge ownership and fresh-process partition
replay. At that revision, selected endpoints without boundary contacts still
blocked the full solid recut. The later transverse-recut regression checks
reconstruction, fresh-process replay and a further cut against a rectangular
prism.
[HyperBRep support matrix](../hyperbrep/docs/SUPPORT_MATRIX.md#booleans).

The initial [executable capability matrix](qualification/README.md) ties named
public fixtures to separate operation stages and asserted outcomes. Its bounded
catalog distinguishes exact successes from typed gaps and inherited qualification;
unspecified stages and the complete algebraic target remain open.

The initial M0 increment qualifies 18 public fixtures and 16 evidence-guard
regressions against `fa312fd849` plus the catalog/driver patch. Both the direct
invocation and the new CI commands pass with stable source and binary digests.
Formatting, typos, repository budget and `zizmor --pedantic --strict-collection .`
pass. Zizmor used its default offline mode; online-only audits were unavailable
without an API token. Hosted artifact upload is inspected, not locally executed.
No Rust kernel or geometry fixture changed, and the full pre-push matrix for
this increment is pending. The scoped report, source patch and raw checks are
in `docs/evidence/2026-10-26-hypercurve-capability-matrix`, with its digest in
`docs/evidence-archive.tsv`.

The exact-only principal API, the `CurveRegion2` migration, and S1 (`SelectedScalar2` dispatch) are complete. S6 is partly done; the remaining sites are listed below.

The historical ignored composition harness (`tests/hypercurve_composed_workloads.rs` and `tests/hypercurve_open_path_compositions.rs`) records 10 of 24 cases completing under a 300 s budget:

| Case | Time |
| --- | --- |
| `chamfered_quadratic_bevel_stroke_round_trips` | 15 s (section 9) |
| `repeated_inward_miter` | 21 s |
| `beveled_rational_seed` | 56 s |
| `weighted_conic` | 61 s |
| `booleans_then_double` | 76 s |
| `bevel_then_round` | 107 s |
| `mixed_family` | 123 s |
| `mixed_cubic_arc` | 203 s |
| `nested_xor` | 290 s |
| `refilleting_a_filleted_vertex_completes` | 163–296 s (section 1) |

Only the first and last rows were remeasured on 2026-10-23. The other 14 were recorded beyond that budget; this historical table has not been fully rerun. The bevel stroke of the filleted weight-2/3 elliptic arcs remains a recorded stall. The separate `round_stroke_boundary_of_a_filleted_arc_corner_refillets_and_erodes` now completes in 13.64 s and runs as an ordinary test; the M1 native-parallel-pair record below gives its scope and evidence.

Sample a stalled case with `gdb -p <pid> -batch -ex "thread apply all bt"` against the test binary. Run it directly, for example `target/release/deps/hypercurve_open_path_compositions-* <name> --ignored --exact`, rather than through `cargo test`. Take the PID from `ps`, not `pgrep -f`, which matches the calling shell.

## 1. Signing radical tower values without squared dense polynomials

**Where the stalls are.** Most remaining stalls end in `RecursiveQuadraticValue::sign` → `hypersolve::dense_two_positive_square_root_sum_sign`. This affects the two-root group (`filleted_union`, `wide_weighted`, the chamfered strokes) and the tail of `refilleting`.

**Why the rule is not the problem.** The recursive rule (sign of a + b√d from the signs of a, b and a² − b²d) is sound. Every leaf sign, though, goes through `dense_polynomial_tuple_sign` on a fully expanded tensor:
- coefficients reach about 25,000 bits;
- degrees reach 15–30 per axis;
- nonzero values then need about 2,000 bits of root refinement to separate, roughly the coefficient size, so the cost is coefficient growth, not geometry.

**Proposed design** (from a code-grounded planning pass): keep the recursive rule, and change only the leaves.
1. **Lazy leaves.** Represent a leaf as an expression DAG over the reduced inputs (r, f, g, p, s1, s2) instead of an expanded tensor.
2. **Interval step.** Evaluate the DAG by interval arithmetic over the shared `RecursiveQuadraticBaseField::source_box` refinement.
3. **Modular nonzero certificate.** Compute the leaf's norm modulo a few primes, directly from the inputs, reducing modulo the selected root's polynomial after each product. Use a good prime: leading coefficients and denominators must be units. If gcd(m mod p, N mod p) is 1, the leaf is nonzero, and interval refinement is complete: refine until it separates, as `sign_with_nonzero_certificate_over_source_box` already does. The exact 25k-bit norm is never built.
4. **Exact fallback.** Use exact local-field arithmetic only for zeros or a likely common factor. One source uses `AlgebraicField`. Two sources use a nested `LocalFieldElement` polynomial ring over the lower-degree root, reusing `predicate_vanishes_at_isolated_root` and `predicate_sign_by_isolation`.

The new path would plug into `RecursiveQuadraticValue::sign` after the existing interval and compact-witness fast paths, keeping the dense route as the final fallback until it is proven. Under a bounded predicate budget, run only the interval and modular steps.

**Measured negatives, so they are not repeated:**
- **Signing the two-radical expression in `AlgebraicField`** (exact reduced field elements, no modular step). On lazy-`Real` coefficients it moved the cost into a field gcd. On rational coefficients it took 94 s for 10 calls, against about 40 s on the dense route with modular-first filter signs. Field reduction alone does not remove the cancellation.
- **A rational interval box enclosure of P(β, x)** after the modular nonzero certificate: no gain.
- **Dyadic shortening of wide rational brackets** before the Bernstein basis change: no gain.
- **A mean-value enclosure** (exact midpoint plus a Horner bound on P′) in the coprime bisection: slower. Exact interval Horner over endpoints of about 2,000 bits inflates intermediates.

This was the original hypothesis, not a prerequisite for further work. H13
below disproved it for the captured refilleting leaves. A different residual
stall must first supply its actual coefficients, selected sources and cost
trace (R16 of the 25 October handoff) before another modular experiment.

**Rechecked for `refilleting` (H13, 2026-10-23).** That case's leaves do not
match the design's premise. After affine source collapse each leaf is a
univariate polynomial of degree 27 in one selected source (coefficients of
1,400 to 64,000 bits), the existing modular coprimality certificate already
proves it nonzero, and its value is large but cancels 340–2,080 bits against
its coefficients. The cost was the certified refinement after that
certificate: exact rational interval Horner and Bernstein enclosures,
normalizing a wide fraction at every operation. Both now run over integer
common denominators, with the same decisions, and the case completes in three
to five minutes (`PERFORMANCE.md`). A modular norm before expansion would not
have changed it, so none was built. The lazy-leaf design above is untested on
the multi-source leaves of `filleted_union`, `wide_weighted` and the chamfered
strokes; capture their leaves before implementing it.

## 2. Exact representation of generated geometry

**Fixed.** A fillet against a line used the unit direction d/|d|, so √|d|² leaked into the fillet contact's defining polynomial as lazy `Real` DAGs. The fix (cb372d03) builds the rational norm of the offset-line incidence, R² − sd²|d|²X₀², and filters candidates to the authored factor.

**Look for the same pattern elsewhere**: any generated object whose `Real` coordinates come from `sqrt` or division of algebraic projections. A strong symptom is that `format!("{:?}", real)` on a coefficient takes seconds. Candidates:
- line offsets in stroke, chamfer and bevel construction (`curve_fillet_centers.rs` `FilletOffsetCarrier2::Line` offset, `line_unit_direction`);
- concentric-arc frames;
- any `LineSeg2::translated` by a unit normal.

**Selecting a fillet-centre parameter in `round_stroke_of_a_filleted_nurbs_pair`.**
- The fillet centre's parameter (`anchor_evidence.center_parallel`, built in `curve_fillet_centers.rs` and reconstructed through `curve_corner_chain.rs` `RetainedFilletRadialFrame2::ParallelNormal`) is a selected root of the degree-214 offset-offset intersection resultant.
- It is square-free but not irreducible (H15, 2026-10-23). Over Q it factors as degrees 2, 8, 40 and 164, and the selected root belongs to the degree-164 factor, which is irreducible (`PERFORMANCE.md` gives the certificate). This establishes degree 164 over Q for the selected parameter. The degrees of the two Cartesian coordinates require separate evidence.
- Every later kernel (`selected_parallel_normal_parallel_intersections` → selected-fiber isolation using the degree-214 carrier) pays for it.
- Substituting the degree-164 factor, at the kernel or at the resultant, did not complete the round stroke and made three of its first four kernel calls slower; the stack has no factorization over Q to obtain the factor cheaply. The longest call now spends its time in the bivariate subresultant pseudo-remainders of `local_sturm_sequence`, after local-field reduction moved to integer arithmetic.
- **Direction:** keep that centre as a selected fiber over the other offset's parameter, with low-degree field arithmetic, instead of publishing a global `BezierParameter2::Algebraic`. This means changing how fillet centres are authored, not adding a local fast path. A selected fiber can avoid arithmetic with the three extraneous factors while retaining the same selected parameter.

## 3. Selected-fiber common-root counting

**Reproduced and captured (R16, 2026-10-25).** The two original STRICT workflows
reach different selected fields. Their uninstrumented baselines both exceed
external 300-second / 8-GiB containment; that is neither typed exhaustion nor
proof that the mathematical operation cannot complete.

- `filleted_boolean_miter_erosion_completes` supplies degree-36 incidence and
  degree-40 predicate polynomials over an irreducible degree-14 rational base.
  Independent exact division proves that the predicate is the incidence times
  a quartic. Divisibility and coprime cofactors establish the maximal GCD of
  degree 36. The diagnostic GCD finishes in about 26 ms; its following Sturm
  sequence remains unfinished at the external limit. Faster GCD construction
  does not address this captured stall.
- `stroke_fillet_stroke_of_a_cubic_arc_path_completes` supplies degrees 4 and
  40 over a degree-10 carrier with coefficients in `Q(sqrt(89))`. Its selected
  root has irreducible rational degree 20. An independent positive-embedding
  proof and exact division establish a maximal degree-4 GCD, with the
  predicate again a multiple of incidence. The general coefficient-field GCD
  takes about 192 seconds in the diagnostic run. These polynomial facts do
  not establish geometric contact or replace the callers' unsquared guards.

The existing rational-function reduction API already proves the first identity.
A private consumer tried that complete-quotient zero proof before common-root
counting. Both its broad and rational-only variants complete the first original
workflow, but neither completes the second within 300 seconds. The broad pass
spends about 200 diagnostic seconds before returning to the original count.
The rational-only variant preserves exact predicate outcomes but fails the
protected timing gate with eight simultaneous adverse intervals in the
controlled same-checkout comparison. Neither
runtime change is retained; the [cost record](PERFORMANCE.md#selected-fiber-quotient-rejection-r16-2026-10-25)
preserves their gains, regressions and limits. Eight independent predicate
tests accompany the captured evidence.

**Measured negative.** Sending large fibers to the reducing Euclidean chain, instead of `rational_local_subresultant_rows`, only moved the cost into `normalize_local_polynomial` field divisions.

Further work needs the actual coefficient field, selected-root identity and
cost, followed by unchanged whole-workflow and protected-control gates. A
modular/CRT strategy has not been measured on the recovered nonrational case.
Avoiding repeated zero/root-count proofs, or a cheaper certified count of the
GCD's roots, remain experiments. Multi-source `filleted_union`/`wide_weighted`
leaves, complete Pell-denominator outcomes and internal work/memory/cancellation
bounds remain open.

## 4. S6 remaining sites (`promote_curve_region_bezier_parameter`)

| Status | Sites |
| --- | --- |
| Done | group A, site 5, group C sites 7, 8 and 11b |
| Deliberate cold fallbacks | cusp_overlap.rs:167 and :208, cusp_semicircle.rs:3709 |
| Group C, two-radical cut relations | sites 6 (cusp_semicircle.rs:3870) and 10 (parameters.rs:4924) |
| Group B | site 4 (parallel_kernel.rs:2820) |
| Group D, frame centres seeding fields or kernels | parameters.rs:2944, fragment.rs:1293, frames.rs:578, chord_kernel.rs:6190, rational_kernel.rs:1486, parallel_kernel.rs:1304, cusp_semicircle.rs:7387 |
| Genuinely global | site 9 (cusp_semicircle.rs:6024), site 18 (tangent.rs:1395) |

**Group C, sites 6 and 10.** These flow through `independent_diameter_sum_is_zero` and need a selected-fiber two-radical zero test (cf. `square_root_sum_sign`) threaded through four `BezierParameter2`-typed functions.

**Group B, site 4.** Widening `BezierAlgebraicCuspSemicircleParallelContact2.parallel_parameter` to `CurveParameter2` gives 32 compile errors.
- About 19 are constructors that need only `.into()`.
- About 13 are readers of Bezier-only APIs.
- Do this after moving those readers to region-parameter APIs.

**Group D.**
- These need a `parallel_normal_center_field(frame)` returning the centre's own field: a Bezier root, a selected fiber's retained parameter, or a projective scalar's denominator field extended by the speed radical.
- The selected-fiber kernels then need porting to the recursive line-kernel form. chord_kernel already owns the smaller exact construction, so start there.
- In the measured stall the centre already used a Bezier parameter with a degree-214 defining polynomial, so group D alone will not speed it up; see section 2.

## 5. S5 and S7

**S5: one comparison ladder.** Embed, then join base fields, then return `Uncertain`, with no global promotion.

**S7: collapse duplicated cusp chart variants.** The duplicated variants are `SelectedFiberRational` and `SelectedFiberParallel`, and the corresponding `*ParameterMap2` pairs: about 106 references, concentrated in `cusp_semicircle/parameters.rs`. The intended gains are in structure and code size. Runtime effects require measurement.

## 6. Public geometry for restricted boolean fragments

Boolean results can carry Bezier and conic fragments that cut their source at algebraic, non-rational parameters. The original demo failure concerned direct access to native controls on a retained carrier. For the affected fragments:
- `Curve2::geometry()` returns `None`.
- `Curve2::native_bezier_fragments()` returns `Blocked(ExactCurveBlocker { operation: NativeTopology, family: Some(QuadraticBezier), reason: Unsupported, .. })`.
- For an authored source range, the public `Curve2::source_restriction()` now borrows the original native curve, its ascending interval and the traversal flag. Reversing traversal preserves the interval. Generated support fragments retain separate internal construction evidence.

**Observed failure, now repaired in the demo.** Two `hypercurve_ui` tests previously failed with "the demo cannot yet edit a QuadraticBezier boolean fragment" (likewise for `CubicBezier` and `RationalQuadraticBezier`):
- `scenes::tests::multi_boolean_defaults_resolve_all_boolean_modes`;
- `scenes::tests::shared_polyline_boolean_state_resolves_all_boolean_modes`.

The [retained demo-result record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hypercurve-demo-retained-results/manifest.json)
repairs both using the existing `project_to_finite_curve_paths` display boundary,
while retaining the original exact region and paths for subsequent operations.
The original three full scene pairs decide all four Boolean modes; seven formerly
blocked operation rows now succeed, and all five prior successful preview byte
streams are unchanged. All 42 demo tests, strict Clippy, formatting, and native
and WASM release builds pass. This does not provide general exact control-point
access for these carriers. Finite JSON/URL editor serialization and legacy
sampled/Geo adapters remain separate boundaries requiring further work.

**Options:**
- Use the existing `source_restriction()` accessor for authored ranges. General selected fragments still need a public view that preserves their own support and parameter evidence.
- Promotion of a restricted fragment to a native Bezier whose control points are exact algebraic `Real`s, so that `native_bezier_fragments` succeeds.
- An explicit display-only approximation, named as such, that cannot re-enter exact operations.

The first keeps the exact-only principal API smallest. The second makes the existing accessor total for these carriers.

## 7. Concurrent contacts across independent radicals

**Resolved for one shared circle and one shared line (2026-10-22).** hypercircuit's Easyduino `stm32f103` board (`benches/easyduino_full_pipeline.rs`, `EASYDUINO_BOARD=stm32f103`) failed in the copper-layer union with "exact Construction for RationalQuadraticBezier was blocked by RealSign". The failure reproduced at `282a3eac52` and now completes; `PERFORMANCE.md` records the runs.

**Where.** `CurveRegionBooleanContext::build_split_topology` found two contacts on the corner arc of pad U2:8, a circular conic whose center carries the radicals of two 135-degree rotations. The first is with a 45-degree route edge `A`. The zero-clearance GND zone is cut by that route, so its boundary keeps a fragment `B` of the same edge, cut from the same support-line allocation. The second contact is with `B`, at the same point. Both are exact `Point2` values with their own square roots, and `B`'s ends are line-circle crossings, so `same_point` could not prove them equal and the pair stayed in `deferred_contact_matches`.

**Fix.** `contacts_decided_same_from_shared_circle_and_line` applies when both contacts share one circle (one carrier or one retained circle) and one line (one carrier or one support allocation, `LineSeg2::shares_support_line`). The line meets the circle in at most the two points `M ± τu`, where `M` is the projection of the center `C`, so the sign of `(P - C)·u` selects the point: equal signs prove equality and different signs prove distinctness. Both signs are exact predicates. `tests/hypercurve_pcb_boolean_regressions.rs` keeps the minimized board case, a 3-4-5 rotation and a reflection, crossings on both sides of the projection, near-tangent crossings 2.4e-5 apart and an exact tangency.

**Already fixed on this board's path (commit 5a4e8aebd).**
- Reversing a straight quadratic fragment kept its retained line support.
- A line-circle relation deflated an endpoint certified on the circle, even when it is not an arc endpoint.

**Independent transforms, M1 increment (2026-10-26).** The retained line owner
now recognizes equal exact support endpoints, including reversal, across
independent allocations. Quadratic and rational Bézier line images map their
retained supports instead of rebuilding them from trimmed endpoints. Region
affine transforms use the same owning implementation. This repairs evidence
transport for algebraically trimmed lines under similarities and general
affine maps; it does not establish full composition closure.

The acceptance witnesses failed on `f612fbfe13` and pass after this change:
`support_line_identity_survives_independent_maps_and_reversal` and
`transforming_a_straight_fragment_keeps_its_exact_line_support`. They check exact
support direction, algebraic endpoints, both traversals, independent maps,
reflection, a nonsimilarity, and distinct or undecided nearby supports. The
owning layer is Hypercurve's line support and transform machinery; the affected
contracts are P12, P17–P19 and closure-plan M1. No tolerance or scalar fallback
was added.

Final local checks passed: formatting, Hypercurve Clippy with all features and
targets and `-D warnings`, the three focused unit tests, 22 rational Bézier
tests, 15 reconstruction tests, and 19 adapter/downstream/mixed-profile tests.
The earlier downstream run also passed 24 exact-profile-sweep tests before
the rational-line transform follow-up. The public PCB suite has nine prior
successes and one new composition failure: a separately transformed cut can
enter the compound region, but its next strict XOR is blocked by
`Intersection/Line/Ordering`. The full all-features run started before the
rational follow-up subsequently finished with 2,635 passes, this one failure,
and 35 existing ignored tests. These are
correctness observations, not performance or completed-closure claims.
The reproduction patch and command logs are retained in evidence record
`docs/evidence/2026-10-26-hypercurve-closure-m1`, with its digest in
`docs/evidence-archive.tsv`.

**Circle transforms, M1 follow-up (2026-10-26).** The complete independently
transformed PCB chain now succeeds, including reconstruction in three operand
orders and the next strict XOR against the corresponding union. Similarity
transforms had discarded retained circle definitions, forcing later contacts
through a general conic calculation with wider endpoint expressions. The
rational quadratic and general rational owners now transport the circle,
tangent contacts, source parameter frame and restriction, and certified
injectivity. Region transforms delegate to those owners. General affine maps
still invalidate circular metric evidence. No sign limit or policy changed.

The domain is retained circular rational spans, including algebraic centers,
trims, degree elevation, negative homogeneous weights, reversal, and certified
similarities; the properties are P12 and P17–P19. The missing-circle witness
failed on `e002496280`. Independent circle parametrization and exact radius,
tangency and parameter relations now pass, alongside near-distinct, repeated
visit and pole controls. Final local checks passed: formatting, strict
all-target/all-feature Hypercurve Clippy, six circle-incidence tests, all ten
PCB tests, and 43 adapter/profile/sweep/mixed-modeling tests. The final
full-suite and pre-push qualification is recorded below; no performance
improvement is claimed. The evidence record is
`docs/evidence/2026-10-26-hypercurve-closure-m1-circle`.

The subsequent full unit run found one storage-dependent assertion in the
original CPArti area fixture: preserved circles now permit native output. The
unchanged original geometry still has exact area. Its qualification now also
constructs an explicit retained boundary, checks the original area bounds for
both views, and requires each reconstructed contour's next XOR to be empty.
All four retained-circular tests, strict Hypercurve Clippy and formatting pass;
the complete suite subsequently passed. Production code is unchanged by this
test extension. Evidence: `docs/evidence/2026-10-26-hypercurve-closure-native-area`.

**Native circle reconstruction, M1 increment (2026-10-26).** Native arcs now
retain the existing shared circular support certificate through promotion,
restriction, corner reconstruction, reversal and rational decomposition.
Similarities use the circle owner's proof transport. The owning layer is
Hypercurve's native circular support and reconstruction machinery; the affected
contracts are P12 and P17–P19.

The new acceptance witness fails on `74fd8fc89c` after asserting that its input
has both contact proofs: native promotion discards them. The repaired path
preserves line and parallel contacts for an algebraic center, negative weights,
quadratic and degree-elevated charts, restricted contact membership, both
traversals, rotation and reflection. All seven circle-incidence tests, strict
all-target/all-feature Clippy and formatting pass. The complete release suite
passes 2,639 tests (35 existing ignored), and all 43 downstream
adapter/profile/sweep/mixed-model tests pass.
The original arc-corner erosion witness still reports `Offset/Line/RealSign`.
This increment establishes neither completed closure nor a performance gain.
Evidence: `docs/evidence/2026-10-26-hypercurve-closure-native-circle`.

**Pre-push qualification (2026-10-26).** Code `4b5bcdde50` completes all 129
locally executable workflow steps and all 196 required strict Clippy
configurations, including feature combinations, stable/MSRV packaged consumers,
coverage, full sanitizer campaigns, examples, fuzz-target checks and release
WASM demos. Per-command records verify unchanged source and dependency inputs;
failed sandbox/offline attempts and cancelled duplicates are retained separately
from completed replacements. Four hosted configuration/upload/deployment
actions were inspected and excluded from local execution. No CI configuration
changed. The concurrent benchmark runs establish no performance improvement.
Evidence: `docs/evidence/2026-10-26-hypercurve-closure-validation`.
This qualifies the committed increments; the remaining closure gaps stay open.

**Scoped capability matrix at `4b5bcdde50`.** Each cell describes only the
named witness below. A dash means this increment does not qualify that role,
not that the target contract excludes it. The target remains the complete
algebraic domain in `AGENTS.md`; arbitrary-degree closure, total resource
accounting and fresh-process replay are not established by these rows.

| Witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| L: algebraically trimmed lines under independent affine maps | Support retained | — | Exact shared support; distinct controls | — | — | — | — | — | — |
| C: rational circle charts under similarities | Circle and selected domain retained | Independent point oracle | Exact inverse parameters; poles and repeated visits retained | — | — | — | — | — | — |
| N: native circle contact transport | Shared circle certificate | — | Line/parallel contact membership | — | — | — | — | Restrict, reverse, decompose | — |
| P: independently mapped PCB cut | Mixed retained supports | — | Circle/line contacts | Certified | Difference, union, XOR | — | — | Next XOR empty | — |
| A: original CPArti overlap | Native and retained views | Exact area bounds | — | Certified | Intersection, next XOR | — | — | Next XOR empty | — |
| O: original arc-corner composition | Generated mixed boundary | — | Earlier contacts complete | Certified before erosion | Rebuild XOR and fillet set differences | Blocked: Offset/Line/RealSign | Both fillets complete | Reversal and rebuild complete | — |

The L witnesses are `support_line_identity_survives_independent_maps_and_reversal`
in `src/segment.rs` and `transforming_a_straight_fragment_keeps_its_exact_line_support`
in `src/bezier.rs`. The C witnesses are
`similarity_preserves_retained_circle_and_selected_chart` and
`circle_incidence_preserves_subranges_reversal_elevation_and_certainty`;
N is `native_arc_reconstruction_preserves_circle_tangent_contacts` in
`src/rational_bezier_general/circle_incidence_tests.rs`. P is
`concurrent_circle_contacts_survive_independent_maps_after_cutting` in
`tests/hypercurve_pcb_boolean_regressions.rs`;
A is `original_cparti_pad_overlap_has_an_exact_area`; O is
`round_stroke_boundary_of_a_filleted_arc_corner_refillets_and_erodes`.
At this revision O was ignored and was run explicitly to reproduce the blocker.
The later native-parallel-pair increment below records its completed erosion.

**Fillet contact and circular incidence evidence, M1 increment (2026-10-26).**
The unchanged arc-corner chain on `4b5bcdde50` / `4ace9a71a2` loses a represented
fillet's source contacts before erosion. Publication now retains each admitted
scalar contact parameter, its owning source chart and exact point. Noncollapsed
concentric offsets share the original circle certificate and compose their
scales. Tangent parallelism is kept separate from incidence: a shifted circle
is incident to the corresponding shifted parallel only after the original
normal-side equation and distance equality are certified. Similarities transport
these relations; changed source, parameter and point controls remain distinct.

The owning layers are Hypercurve's fillet publication, supporting-circle
certificates, normal-parallel incidence and arrangement contact handoff
(P12, P15, P17–P20). The optional circular incidence path reuses the existing
circle relation, parameter inverse and exact concentric construction for a
certified quadratic chart with active domain inside its pole-free unit interval.
It preserves the represented contact point through the next conic inverse.
Extensions, retracing, collapse, coincidence and unrecognized charts retain the
general path. No tolerance, policy limit, public API or archive format changed.

Independent witnesses cover algebraic centers, degree elevation, negative
weights, reversal, negative normal sheets, exact tangency and nearby distinct
circles. They check exact points, original parameters and oriented crossings.
The selected trim witness completes with an explicit 4,096-refinement /
128-promotion budget. A distinct rational tangent against an isolated algebraic
trim exhausts a zero refinement budget, then retries successfully with a larger
budget. These counters do not bound total work, expression growth or heap bytes.
Selected non-scalar fillet contacts and fresh-process certificate replay remain
outside this increment's demonstrated coverage.

Final checks passed: `cargo fmt --all -- --check`; MSRV Hypercurve Clippy with
`--all-targets --all-features -- -D warnings`; the complete release all-features
suite (72 suites, 2,645 passed, 35 existing ignored); and all 43 downstream
adapter/profile/sweep/mixed-model tests. The earlier full retry found one stale
tangent-frontier assertion: represented circular tangents now decide exact
answers. Its geometry is unchanged and the assertion now checks independent
cross/dot expectations. The initial truncated full run, diagnostic storage
exhaustion, read-only ccache startup failure and intermediate failed attempts
are retained separately from successful checks.

The original full arc-corner witness still fails at
`Offset/RationalQuadraticBezier/Predicate` during erosion. Its 12.50-second
failed probe is not a completed-workload cost or speedup claim. This source
increment has not yet completed the full repository pre-push matrix.
Evidence: `docs/evidence/2026-10-26-hypercurve-closure-fillet-contacts`, with
its digest in `docs/evidence-archive.tsv`.

| Scoped witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| T: concentric contact transport | Shared source and composed scale | Exact tangent direction and opposition | Changed-distance incidence checked separately | — | — | Noncollapsed native circle certificate retained | — | Similarity and reflection | — |
| I: circular-source parallel incidence | Exact quadratic chart, degrees 2/5 | Independent circle point oracle | Exact parameters, crossings, trim and retry | — | — | Signed distances through normal reversal | — | Reversal and degree elevation | — |
| O: unchanged original arc-corner chain | Generated mixed boundary | — | Earlier circle/parallel contacts complete | Certified before erosion | Rebuild XOR and fillet set differences | Blocked: Offset/RationalQuadraticBezier/Predicate | Both fillets complete | Reversal and rebuild complete | — |

T is `concentric_circle_contacts_keep_directions_without_false_incidence`;
I comprises the five tests in `src/bezier_offset/parallel/circular_incidence_tests.rs`.
O is the unchanged full witness named above. These rows extend demonstrated
coverage only; the algebraic target contract and other matrix rows remain open.

**Offset band endpoint transport, M1 increment (2026-10-26).** At `532e517b07`,
separate endpoint representations at a certified smooth line/circle junction
can leave a band connector's circular incidence undecided. Band assembly now
shares the represented circle endpoint only after the existing strict tangent
junction proof establishes equality. Parallel source tangents at a common
vertex give equal normals or opposite normals; certified coordinate enclosures
exclude the latter's distance of `2|d|`. This is an exact proof, with no tolerance
merge. Original support fragments, charts and traversal remain authoritative.
The owner is Hypercurve offset band assembly (P12, P15, P17–P19); the domain is
connected certified source loops, rational nonzero offsets and represented
circular endpoints. Unproved joins retain their existing behavior.

The independent witness
`offset_band_endpoints_share_only_certified_smooth_circle_contacts` exercises
smooth and opposed line/quarter-circle junctions at distances `±1/4` and
`±1/10^9`. It checks the exact expected common point and verifies that opposite
normals remain distinct. Final formatting, MSRV all-target/all-feature Clippy
with `-D warnings`, the complete Hypercurve release suite (72 suites, 2,646
passed, 35 existing ignored), and all 43 downstream adapter/profile/sweep/mixed
checks pass. The original full fixture is unchanged and still fails during
erosion at `Offset/QuadraticBezier` against `RationalBezier/RealSign` (11.89 s).
This failed probe is not evidence of completed erosion or a speedup. The
increment establishes no new replay, total-work, heap-byte or cancellation
bound, and has not completed the full repository pre-push matrix. Raw checks,
contract and source patch are in
`docs/evidence/2026-10-26-hypercurve-closure-band-endpoints`; its digest is in
`docs/evidence-archive.tsv`.

| Scoped witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| B: smooth/opposed band junctions | Original fragments and shared proved point | Exact signed normal endpoints | Strict equality or preserved distinction | Certified source loop | — | Signed line/circle bands | — | — | — |
| O after B: unchanged arc-corner chain | Generated mixed boundary | — | Earlier native line/circle band contacts complete | Certified before erosion | Earlier set identities complete | Blocked: QuadraticBezier/RationalBezier/RealSign | Both fillets complete | Reversal and rebuild complete | — |

**Native line endpoint proof transport, M1 increment (2026-10-26).** The
`LineSeg2::with_endpoint_representations` owner on `532e517b07` / `07f1157275`
returns a fresh segment when no retained trim support is present, discarding
independent offset provenance. The new direct regression reproduces that loss:
a proved distinct parallel relation becomes absent after equal endpoint
replacement. The helper now preserves support, signed offset source/distance,
orientation and existing endpoint-distinctness evidence together. Equal endpoint
values remain its caller-certified precondition. P15, P18 and P19 apply; this
changes no public type, serialization format or predicate policy.

The witness
`equal_line_endpoint_representations_preserve_offset_provenance` uses algebraic
coordinates, both trimmed and untrimmed offset lines, coincident/distinct support
relations, and a subsequent signed offset with an independently expected total
distance. The isolated final change passes formatting, strict all-target and
all-feature MSRV Clippy, all 2,647 Hypercurve release tests (72 suites, 35 existing
ignored), and all 43 downstream adapter/profile/sweep/mixed tests. The unchanged
full arc-corner probe still reports the band-only `QuadraticBezier/RationalBezier`
`RealSign` blocker (12.14 s); this repair alone does not complete erosion. No
performance, native replay or total resource-bound claim follows from these
checks, and the full repository pre-push matrix is pending. Raw baseline,
qualification logs and patch are in
`docs/evidence/2026-10-26-hypercurve-closure-line-endpoints`, with its digest in
`docs/evidence-archive.tsv`.

| Scoped witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| L: native offset line endpoints | Support, offset and distinctness proofs retained | Original orientation retained | Coincident/distinct parallel relations preserved | — | — | Exact signed distance composition | — | Certified equal endpoint substitution | — |

**Native oriented contact evidence, M1 increment (2026-10-26).** On
`904e5408e1`, native line/line and line/arc intersections discard exact tangent
signs available from their supporting directions. The focused regression
reproduces an absent positive crossing sign. The native intersection evidence
owner now retains structural signs of the directed support cross product;
for a circle, it uses `cross(L, J(P-C)) = dot(L, P-C)`. Native endpoint
parameters retain the stored arc point identity. Arc reversal and operand
exchange transport the oriented sign. A proved nonzero sign certifies
transversality; a proved zero remains a tangency fact; an unavailable sign
remains absent. P15, P18 and P19 apply without a new public type or format.

`native_contacts_retain_exact_oriented_tangent_facts` covers rational and
algebraically translated centers, crossings, tangencies, collinear endpoint
contacts, reversals, exchanged operands, and lines separated from tangency by
`1/10^12`. Completed native line evidence publishes under zero refinement and
promotion budgets. The optional scalar fact query requests no such work, but
may traverse a shared expression graph: this is not a total-work or memory
bound. No new cancellation or exact replay claim follows.

The final isolated increment passes formatting, strict all-target and
all-feature MSRV Clippy, all 2,648 Hypercurve release tests (72 suites,
35 existing ignored), and all 43 downstream adapter/profile/sweep/mixed tests.
The original full arc-corner fixture remains unchanged and still reports
`Offset/QuadraticBezier` against `RationalBezier/RealSign` (14.80 s). That
failed probe is not completed erosion or a performance comparison. The full
repository pre-push matrix for this increment remains pending. The separate
local evidence branch retains the baseline, checks and source patch under
`docs/evidence/2026-10-26-hypercurve-closure-native-contact-evidence`; its
digest is in `docs/evidence-archive.tsv`.

| Scoped witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| N: completed native contacts | Original lines/arcs and endpoint identity | Directed support tangent signs | Certified crossing/tangency facts retained | Existing corpus protected | Existing corpus protected | — | — | — | — |

**Retained line fragments, M1 increment (2026-10-26).** Exact affine line
subdivision, selected trimming, boundary endpoint sharing and native contour
materialization rebuilt lines from their endpoints, losing known supporting
lines and signed offset relations. The focused baselines reproduce the missing
support and offset facts. A separate `13c3e18375` regression proves that the
first offset of a reversed retained line recorded its source direction
backwards even though its coordinates were correct.

The owning `LineSeg2` restriction helper now transports support, traversal,
existing endpoint-distinctness evidence and signed offset provenance. Its first
offset orients the retained source with the current fragment. Quadratic affine
splits transport each noncollapsed child independently; cuts at zero or one
keep the complete surviving source, and reversed parameter intervals transport
oriented endpoint contacts. Public native subcurves, CurveString trims, equal
boundary vertices and retained native contour materialization use that same
owner. Existing endpoint/range/image validation remains in force. P15 and
P17–P20 apply; no new public carrier or interchange format is introduced.

Seven regressions cover rational and algebraic origins, oblique offsets,
interior and exterior algebraic cuts, collapsed children, independently
represented equal points, both traversal directions, tangent contact incidence,
nearby distinct parallel lines and further signed offsets. Materialization
covers quadratic and rational affine spans in authored, retained and analytic
parallel fragments; the resulting contour retains those proofs. A strict
scalar direction query can transport the sign beyond structural cases. When
broader symbolic direction remains unproved, the exact curve is retained but
oriented contact proof is unavailable. This is not complete algebraic closure.

Final checks pass: `cargo fmt --all -- --check`; MSRV Hypercurve Clippy with
`--all-targets --all-features -- -D warnings`; all 2,655 Hypercurve release
all-features tests (72 suites, 35 existing ignored); and all 43 downstream
adapter/profile/sweep/mixed tests. The unchanged full arc-corner probe still
reports `Offset/QuadraticBezier` against `RationalBezier/RealSign` (13.20 s).
Initial harness/fixture errors remain separate from reproduced proof failures.
The separately captured combined prototype completes the original arc-corner
workflow, but includes native pair changes outside this increment. That
completion is not attributed to this isolated line patch. Refinement/promotion
counts do not bound total graph work or memory; no speedup, new cancellation or
native replay claim follows. The full repository pre-push matrix for this
increment is pending. Baselines, source patches and checks are retained in
`docs/evidence/2026-10-26-hypercurve-closure-line-fragments`, with its digest in
`docs/evidence-archive.tsv`.

| Scoped witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F: selected native line fragments | Shared support and signed offset proofs | Reversal and affine split directions | Endpoint tangencies and distinct parallels | Native contour materialization | Existing corpus | Exact signed distance composition | — | Trimmed/equal boundary endpoints retain proof | — |

**Native parallel pairs, M1 increment (2026-10-26).** At `515e7647a9`, the
unchanged arc-corner workflow still blocks during erosion with
`Offset/QuadraticBezier` against `RationalBezier/RealSign`. The region pair
owner now consumes retained native affine lines and regular quadratic circular
charts without discarding their support, signed offset or selected parameter
relations. Adjacent certified loop endpoints retain their original parameters;
independent exact contacts are mapped back into the selected source range.
Concentric circular components preserve their circle evidence. Native disjoint
circle supports can prove an empty pair, while tangency and coincidence retain
the complete intersection path. Existing general algorithms remain available.

P12, P15 and P17–P20 govern this extension. Its domain is certified native
line sources and retained quadratic rational circle charts on admitted unit
subranges, with algebraic endpoints, signed normal offsets and both traversal
directions. A circular recognition alone does not prove normal regularity:
an injective degree-six chart with a stationary parameter at one half exposed
an incorrect early shortcut. The regression preserves that excluded parameter;
the new whole-domain shortcut requires the existing quadratic-chart and range
proofs. Zero-distance behavior and general higher-degree paths remain intact.

Four focused witnesses check original algebraic trim parameters, operand
exchange and reversal, tangent and coincident circles, negative offsets and
normal reversal, exact `1/10^12` separation, the stationary chart, and a reached
zero refinement budget followed by a successful larger-budget retry. Optional
native paths preserve invalid and exhausted outcomes when falling back.

The original `round_stroke_boundary_of_a_filleted_arc_corner_refillets_and_erodes`
now completes, with its geometry and assertions unchanged. It fillets, builds
a round stroke, reconstructs and reverses the boundary, checks an empty XOR,
refillets, checks added/removed material, erodes by `1/16`, and checks a further
empty difference. It is an ordinary test; only its ignore annotation and stale
blocker explanation were removed. A separate fresh-process run completes in
13.64 s. This is qualification under concurrent load, not a speedup comparison.

Final checks pass: all 2,660 Hypercurve release all-features tests (72 suites,
34 remaining ignored), all 43 downstream adapter/profile/sweep/mixed tests,
MSRV Clippy with `--all-targets --all-features -- -D warnings`, formatting,
typos and repository-budget checks. Source fingerprints establish that the
isolated commit has exactly the source and test bytes of the combined checkout
that ran these checks. Full repository pre-push qualification for this increment
remains pending; the frozen `904e5408e1` run does not cover it. Evidence is
`docs/evidence/2026-10-26-hypercurve-closure-native-pairs`, including the original
blocked baseline, rejected stationary shortcut, final checks and source patches;
its digest is in `docs/evidence-archive.tsv`.

| Scoped witness | Representation | Evaluation/differentials | Incidence/order | Region admission | Booleans | Further offset | Corner edits | Reconstruction | Exact replay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P: native parallel pairs | Retained affine lines and quadratic circle charts | Normal-side and stationary-domain guards | Original selected parameters and directed contacts | Arc-corner result admitted | XOR and difference identities | Completed erosion and subsequent consumption | Completed refillet | Rebuilt/reversed stroke boundary | — |

This completes the named arc-corner witness. M1, general algebraic closure,
generated native save/reload and total work/memory/cancellation bounds remain
open. Counted refinement exhaustion is not a bound on all computation.

**Still open.**
- The completed arc-corner witness does not establish M1 or general closure.
  Broader mixed-family compositions, transformed generated chains and native
  exact replay still need their own acceptance witnesses and algorithms.
- The earlier record listed six cases on this board, four with nonparallel `A` and `B` crossing on the arc. They do not occur on the current board. If such a case recurs: `A` and `B` meet in one point `Q` in their own field. Equality requires `|Q - C|² - r² = 0` and both contacts to select `Q`. On each line, compare the selected contact’s branch sign with the sign for `Q` using that line’s own direction. Two secants through `Q` can select different second intersections. The finite-arc regression `concurrent_secants_share_only_the_selected_common_root` exercises all four pairs.
- The earlier options remain for such cases: line-conic contacts on a circular conic in tower-representable form, from the circle's exact center and radius as `line_circle_relation_at_endpoints` does for native arcs; `quadratic_tower` beyond one outer radical; or a zero-separation bound, which `algebraic_separation_bound_bits` does not give past 256 nodes or at `Inverse` nodes without an exact child sign.

## 8. Polynomial-branch sections and filled arrangements

**Initial graph-branch qualification (October 2026).** A graph branch and its retained invertible rational similarities
meet authored native lines with exact algebraic coordinates, or returned restrictions of them,
in both intersection APIs and both operand orders. Parameters remain in their
original source charts. Both operands split and the pieces re-enter the same
query; selected algebraic trims, reversal, tangent contacts and singular-event
contacts retain their meanings. A selected common line keeps its overlap
correspondence, while other branches retain their finite contacts with that
line. The recorded scalar and selected-field decisions must succeed exactly;
unresolved predicates retain their typed blockers. Selected polynomial pairs
also retain finite contacts and common components in a shared source chart or
equal rational similarity image. Singular tangent signs may remain unclassified.
Generated chords additionally retain certified support views and point-based
parameters for native supports, constant-abscissa charts and proved constant
selected components. Selected graph boundaries also retain these supports in
the shared region arrangement. The bounded region witnesses cover exact
classification, Booleans, reconstruction, open clipping, rational similarities,
mixed circular boundaries and cusp/node incidence. Broader algebraic
similarities, different pair images, nonlinear maps, general unrelated selected
chord supports and completion of the full algebraic region domain were outside
that qualification. Later increments in this section exercise algebraic
similarities and rational maps. The [distinct-chart qualification](#distinct-polynomial-charts-r07-2026-11-04)
records which contacts, overlaps and subsequent operations consume independent charts.

**Rational-similarity section increment (2026-10-26).** Against `b1af6465b3`,
the original translated quintic fixture reproduced `Unsupported`. Pulling the
line back through the retained rational similarity reuses the source section
authority. Native line evaluation retains an affine image of the same selected
fiber, and transformed coordinate comparison consumes its existing field
relations. The independent sloped-line case also reproduced an undecided
point comparison before those relations were consumed. No coordinate
materialization or new implicit equation is required by these paths.

The retained witnesses substitute the transformed quintic independently, check
isolating bounds, both operand orders and reversals, selected trims through a
further transform, subdivision/requery, point-definition replay and distinct
features separated by `2^-80`. They exercise reached counted exhaustion,
larger-budget retry and strict/approximate/strict policy changes. The final
release suite passes 2,664 tests (34 existing ignored; 72 suites), all 43
affected downstream tests, strict all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards and 22 capability witnesses. Typos, the repository
budget and diff checks pass. Raw source attribution, baseline failures and
qualification commands are retained in evidence record
`docs/evidence/2026-10-26-hypercurve-closure-mapped-polynomial`, digest
`81fd5fbcd665b34092c65e8e914400cdb35157a285d7545e84d3e45700f6f91d`.
Point replay here is in memory, and counted refinements/promotions are not a
total-work, memory or cancellation bound. Concurrent timings establish no
performance improvement. A2, full algebraic closure and this increment's full
repository pre-push qualification remain open.

**Line-component section increment (2026-10-26).** Against `45947259af`,
the original shared-line inputs and three new component witnesses reproduced
`Unsupported`. A global line identity and the existing checked slab/fiber
selection now distinguish the selected line branch from the other branches.
The original polynomial remains the point and branch authority. For a different
branch, exact division by the line supplies finite candidates and regular
tangent signs, including a transverse node or tangent contact where the full
polynomial's gradient vanishes.

The existing overlap correspondence clips both original parameter domains;
it retains algebraic trims, traversal and endpoint inclusion without rebasing
the map. Singleton intersections and disjoint same-support intervals remain
distinct. Five new witnesses cover these outcomes, both operand orders and
reversals, rational rotations/reflections, exact restricted parameter pairs,
distinct irrational branches, subdivision/requery, selected-point replay and
reached counted exhaustion followed by a larger-budget retry and policy
changes. A reviewed prototype used closed isolator membership; the retained
implementation delegates endpoint ownership to the checked fiber authority.
The irrational-branch fixture passed both versions and is not evidence of a
runtime failure in that prototype.

The final release suite passes 2,669 tests (34 existing ignored; 73 suites),
all 43 affected downstream tests, strict all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards and all 27 capability witnesses. Typos, repository
budget and diff checks pass. Source snapshots, original failures and exact
commands are retained in
`docs/evidence/2026-10-26-hypercurve-closure-line-components`, digest
`9bc06b8764a2564c2ccd5f4ce42b3e952db4d0edc5e254116c273c3c0cfcf5c4`.
This does not complete A2, repeated/vertical component topology, filled
polynomial regions or fresh-process native replay. Counted work is not a
total-work, memory or cancellation bound. No performance improvement is claimed;
full repository pre-push qualification for this increment remains pending.

**Algebraic native-line increment (2026-10-26).** The original irrational
vertical and sloped lines reproduced `Unsupported` against the frozen
line-component candidate. Direct evaluation at algebraic abscissas already
passed and remains a control. Native line admission now uses exact scalar
decisions for chart direction and substituted coefficients. An initial
prototype falsely reported an empty intersection for the component
`y = -(sqrt(2) + sqrt(3))` of `y^4 - 10y^2 + 1`; the retained implementation
certifies coefficient zeros before distinguishing finite sections, empty
sections and common supports. The failure and candidate are archived.

Seven witnesses cover the original cases, cubic and seventh-root coordinates,
mixed radicals, selected common components and distinct nearby supports.
Independent defining equations, both operand orders and traversals, rational
rotations/reflections, subdivision/requery, retained-point replay and a reached
counted budget followed by retry verify the admitted composition. Policy
changes retain certified results. Selected chord carriers and broader
algebraic maps remain outside this increment's qualification.

The final release suite passes 2,676 tests (34 existing ignored; 74 suites),
all 43 affected downstream tests, strict all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards and all 34 capability witnesses. Typos, repository
budget and diff checks pass. Qualification used `45947259af` plus the frozen
component and algebraic-line inputs; their bytes were verified unchanged when
advancing the commit parent to `9da58d3ac3`. Raw commands, snapshots and failures
are retained in `docs/evidence/2026-10-26-hypercurve-closure-algebraic-lines`,
digest `3404dc901761f282c45021ad7d399095a624a2f5961203a38cdc45734a88aec2`.
This does not complete A2, filled polynomial regions or fresh-process native
replay. Counted work is not a total-work, memory or cancellation bound. No
performance improvement is claimed; full repository pre-push qualification
for this increment remains pending.

**Selected-fiber ordering increment (2026-10-26).** At `fd1313a23a9`,
the independently retained interior point of `(y-x)(y+x)` and event endpoint
of `(y-x)(2y-1)` at `(1/2,1/2)` exhaust all 512 counted refinements without a
promotion. Both base parameters are already exact `1/2`. An interior isolator
can converge to an exact singleton without ever fitting inside it; the missing
step was consuming the retained exact value. This reproduces independently of
the polynomial-pair prototype that exposed the comparison.

P4, P15, P19 and P20 govern the scalar fix. Existing interval proofs run first;
then either operand's retained native or exact singleton evidence can decide
the comparison through the existing scalar authority. Non-budget unknowns keep
the original fallback. A second regression over retained `sqrt(2)` compares
`sqrt(3) +- 2^-80` with independently certified native `sqrt(3)`. When both the
incidence and query are structurally independent of that base, the existing
exact univariate path now decides without refining the irrelevant base. The
original fiber, selectors, multiplicity and actual query dependencies remain
intact; no global coordinate projection or new scalar authority is introduced.

Three public witnesses and two private scalar regressions check both operand
orders, distinct neighbors, negative conjugates, repeated roots, dependent
queries and equations, checked point-definition replay, policy changes and
actual zero-budget exhaustion followed by a larger retry. Final checks pass:
2,681 Hypercurve tests (75 suites, 34 existing ignored), 43 root downstream
tests, and 3,009 tests across Hyperbrep, Hyperbrep IO, Hypercircuit, Hyperdrc,
Hypergraphics and Hyperpack (0 existing ignored). Strict all-target/all-feature MSRV
Clippy, formatting, 16 matrix guards, 37 capability witnesses, typos, repository
budget and diff checks pass. An initial exact unit-test filter matched zero
tests; its retained log is not credited, and the corrected test and full suite
both execute the regression.

Raw baselines, source hashes and commands are retained in
`docs/evidence/2026-10-26-hypercurve-closure-fiber-order`, digest
`a82d1aafbb3ce0ce84f909eb99da5e5ae35b9bf76c82c2382847d05ae64d4435`.
Point replay is in memory; counted refinements/promotions do not bound total
arithmetic, coefficient growth, memory or cancellation. This does not complete
A2, general polynomial operations or fresh-process native archive replay. No
performance improvement is claimed. Full repository pre-push qualification
for this increment remains pending.

**Polynomial-pair incidence increment (2026-10-26).** At `fd1313a23a9`,
three original pair witnesses reproduce `Unsupported`. The original positive
parabola/quintic frontier remains intact as a successful empty result in both
operand orders and APIs. Selected graph branches now intersect in a shared
source chart or equal rational similarity image. Existing Hypersolve complete
resultants propose abscissas; both original selected fibers decide incidence.
Common factors retain selected overlap correspondences, residual roots and
mixed-component contacts at original slab boundaries. Original source equations,
root selections and active trim parameters remain authoritative.

P15 and P17–P20 govern this extension. A same-root sample establishes overlap
only on the checked event-free source slabs. Correspondence uses the original
source abscissa chart, including negative and nonunit ranges. The first
prototype incorrectly clipped a negative overlap to empty with a unit chart;
that failure and its exact regression are retained. Shared similarities are
compared by rational coefficient value, and cross signs account for determinant
orientation, traversal and operand order. Singular incidence may complete with
an absent tangent sign; a vanishing gradient is never published as tangency.
The mixed contact at `(1/2,1/2)` exposed the independently qualified selected-
fiber ordering defect recorded above.

Nine public witnesses cover the original cases, common nonlinear and linear
components, residual and mixed contacts, algebraic trims, exact negative-range
correspondences, tangent and singular contacts, distinct `2^-100` supports,
shared rational transforms, actual reached counted exhaustion and retry, policy
changes, in-memory point replay and split/requery. A regular `y=x^37` section
explicitly exceeds the ordinary bounded resultant degree schedule, then
completes through the existing continuation. This one degree-37 case is not an
arbitrary-degree completion proof. At this revision different image transforms
returned `Unsupported` and the original filled polynomial fixture was blocked.
The later [distinct-chart qualification](#distinct-polynomial-charts-r07-2026-11-04)
covers rational relative similarities. The original two parabola branches and
their closing chord now form a region in
[`polynomial_pair_sections_and_region_admission`](tests/support/polynomial_sections.rs).

The final release suite passes 2,690 tests (76 suites, 34 existing ignored),
all 43 root downstream tests and 3,009 tests across six direct dependent
packages (0 existing ignored). Strict all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards, all 46 capability witnesses, typos, repository
budget and diff checks pass. Qualification used `fd1313a23a9` plus the frozen
selected-fiber prerequisite and pair inputs; non-receipt source bytes were
verified unchanged when advancing the commit parent to `f0fa18b7b8`.
Raw failures, source snapshots and commands are retained in
`docs/evidence/2026-10-26-hypercurve-closure-polynomial-pairs`, digest
`3a1cc48424006b37ad2c2be99587216ef49b9d48e0db8acd31fcdea986ef7b13`.

A2, general algebraic closure, broader coefficient fields and images, repeated
or vertical topology components, filled polynomial operations and fresh-process
native replay remain open. Counted refinements/promotions and external fixture
timeouts are not total-work, memory or cancellation bounds. No performance
improvement is claimed. Full repository pre-push qualification for this
increment remains pending.

**Generated polynomial-line increment (2026-10-26).** At `fd1313a23a9`,
three original generated-line queries return `Unsupported` although exact
native `LineSeg2` controls succeed. The retained cases use rational endpoints,
selected `+-sqrt(2)` endpoints without represented Cartesian coordinates, and
a selected common-line component. Generated chords now reuse certified support
views while retaining their own point-based parameters and finite-domain proof.
Neither selected coordinates nor an authored-family conversion are required
when the existing source-chart relation supplies the support.

P15 and P17–P20 govern this extension. A native retained support or a represented
constant abscissa can certify a line in the world or rational-similarity source
chart. A polynomial independent of source x proves a constant selected support;
exact ordinate comparison selects its common or disjoint branch. Matching
endpoints alone never proves polynomial linearity. Overlaps keep a shared
source/chord correspondence with original domains, repeated clipping, traversal
and endpoint-only contacts. An independent public point-location regression
found a lower-layer omission: chord side refinement bypassed its already
certified cardinal direction. It now consumes the existing exact coordinate
predicate before box refinement, preserving uncertain and exhausted outcomes.

Ten witnesses retain the original failures and native controls. They exercise
both orders and reversals, exact defining equations, finite contacts, tangency,
negative-range overlap clipping and requery, distinct `2^-80` supports, source
drop, in-memory point replay, rational rotations/reflections and the oblique
scale-five map `(3x-4y,4x+3y)`. Transformed contacts satisfy independently expanded
world equations. A reached zero work allowance remains typed exhaustion; a
larger retry and STRICT/APPROXIMATE_512/STRICT retain Certified results. Coincident
endpoints remain a typed invalid construction.

Final checks pass: 2,700 Hypercurve tests (77 suites, 34 existing ignored),
43 root downstream tests, 3,009 tests across six direct dependent packages
(0 existing ignored), strict all-target/all-feature MSRV Clippy, formatting,
16 matrix guards, 56 capability witnesses, typos, repository budget and diff
checks. Qualification used `f0fa18b7b8` plus frozen polynomial-pair inputs and
this patch; non-receipt bytes remain identical after advancing the commit
parent to `00dbdb152a`. Raw baselines and qualification are retained in
`docs/evidence/2026-10-26-hypercurve-closure-polynomial-chords`, digest
`07ec6f93dc278782911c1756d62550e489a493df418ab3efdfdb75193f6cc35d`.

General unrelated selected oblique lines, polynomial/rational and
polynomial/parallel pairs, broader coefficient/transform domains, filled
polynomial operations, A2 completion and fresh-process generated native replay
remain open. Counted refinements/promotions and external fixture timeouts are
not total-work, memory or cancellation bounds. No performance improvement is
claimed. Full repository pre-push qualification for this increment is pending.

**Selected polynomial-abscissa increment (2026-10-26).** The original
polynomial/rational intersection probes exposed an independent evaluation gap.
On `00dbdb152a` plus frozen generated-line inputs, a standalone `point_at`
witness reproduces `Evaluation/ImplicitPolynomial/Unsupported`: the retained
X of `C(t)=(t^2,-t)`, selected by `t^5+t^2+5t-5=0`, has no ordinary Bezier
parameter view. Radical and fifth-root controls already pass and remain intact.

P15 and P18–P20 govern this change. The polynomial fiber is now pulled back
through an abscissa's exact rational source expression over its original
selected algebraic base. Hypersolve owns the arithmetic substitution, clearing
only the active first-coordinate degree and retaining denominator factors.
Hypercurve certifies the original denominator, checks the source slab's ordered
fiber census, selects the original Y branch and retains the rational image.
A subsequent coordinate query can pull point maps back to the same base when
its numerator and denominator are structurally independent of the selected Y
fiber. It does not project unrelated dependent roots or approximate coordinates.

The expanded prototype first exposed a second `Unsupported` when consuming its
own output X. That failure remains alongside the original quintic. Ten public
witnesses now cover repeated output use, checked in-memory point replay, both
ordered parabola branches, both signs of rational denominators, rejected
removable poles, restriction, reversal and an independently expanded transformed
quintic. A retained zero-distance parallel, changed base selections and an exact
`2^-80` coordinate shift preserve their identities. A reached zero counted
allowance permits a larger retry; STRICT/APPROXIMATE_512/STRICT keeps Certified
results. Hypersolve's independent substitution identity test checks degree and
original pole factors.

Final checks pass: 1,213 Hypersolve tests (23 suites, none ignored), 2,710
Hypercurve tests (78 suites, 34 existing ignored), 43 root downstream tests and
3,009 tests across six dependent packages (0 existing ignored).
Strict all-target/all-feature MSRV Clippy for both owners, formatting, 16 matrix
guards, 66 capability witnesses, typos, repository budget and diff checks pass.
Qualification used `00dbdb152a` plus the frozen generated-line and abscissa
inputs; non-receipt bytes remain identical after advancing the commit parent to
`09ce677746`. Raw baselines and qualification are retained in
`docs/evidence/2026-10-26-hypercurve-closure-selected-abscissas`, digest
`1e45871c00e897e88d579812c2bb87e974e9ad9a356f6e36d6cae467992a4014`.

General nested/dependent-fiber charts, broader coefficient domains, polynomial
filled operations, A2 completion and fresh-process generated native archive
replay remain open. The separately tested rational-pair prototype is not
included in this increment. Counted refinements/promotions and external fixture
timeouts do not bound total arithmetic, coefficient growth, retained memory or
cooperative cancellation. No performance improvement is claimed. Full repository
pre-push qualification for this increment remains pending.

**Polynomial/rational section increment (2026-10-26).** Four original
pair fixtures reproduce typed `Unsupported` on the generated-line prerequisite:
a generic quintic against a quadratic and a rational circle, and parabola/circle
common components. An independent retained-abscissa evaluation gap was isolated
and qualified separately before this pair implementation consumed its output.

P15 and P17–P20 govern the extension. Exact homogeneous substitution isolates
finite candidates in the rational source parameter. Original denominators,
active source ranges, selected polynomial branches and exact point equality
validate each retained contact. Homogeneous gradients establish tangent signs.
For an identically vanishing substitution, certified monotone source-abscissa
pieces partition a pole-free rational trace; exact inversion and the source
slab's branch selection establish retained common components. Correspondences
keep both original charts and local span ranges through reversal, restriction,
algebraic clipping and later queries. Rational similarity charts pull back
through their exact inverse. Polynomial `parameter_from_span` now preserves the
original selected abscissa for span zero and rejects invalid span indices.

Expanded probes first exposed incorrect spline span ranges, missing polynomial
span conversion, transformed-chart blockers and a duplicate isolated cusp
contact already covered by an overlap. These failures remain archived alongside
the original four cases. Twenty public tests now pass, including three preserved
abscissa controls. Independent equations and topology assertions cover both
ordered branches, original selected roots, exchange and reversal, tangent and
singular contacts, spline/NURBS seams, multiple visits, cusps, rotation and
reflection, degree-seven and degree-37 sources, selected overlap trims,
no-enlargement checks and subsequent intersections. Checked in-memory point
replay, reached zero-budget exhaustion, larger retry and Certified policy
transitions preserve evidence. The capability catalog adds 17 distinct entries,
without duplicating the three existing controls.

Final checks pass: 2,730 Hypercurve tests (79 suites, 34 existing ignored), 43
root downstream tests and 3,009 tests across six dependent packages
(0 existing ignored). Strict all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards, 83 capability witnesses, typos, repository budget
and diff checks pass. Qualification used `09ce677746` plus frozen abscissa and
rational-section inputs; non-receipt bytes remain identical after advancing the
commit parent to `80bcc08ae9`. Raw baselines and qualification are retained in
`docs/evidence/2026-10-26-hypercurve-closure-rational-sections`, digest
`c55babd43904c40db014bf6053f8aa1fceaad9a4d2a30fdc1d9f2156a8ab5e48`.

Constant-abscissa or collapsed common traces, nonlinear branch maps,
polynomial/normal-parallel pairs, general coefficient fields, polynomial regions,
A2 completion and fresh-process generated native archive replay remain open.
Counted refinements/promotions and external fixture timeouts do not bound all
arithmetic, coefficient growth, retained memory or cooperative cancellation.
Concurrent timings do not establish a performance improvement. Full repository
pre-push qualification for this increment remains pending.

**Polynomial point-location increment (2026-10-26).** Three public
fixtures reproduce `Intersection/ImplicitPolynomial/Unsupported`: a branch's own
selected fiber point, independent native parabola points and a generated
rational contact. These original failures remain alongside the expanded corpus.

P15 and P17–P20 govern the extension. The selected branch recovers a point's
original source abscissa, pulling an invertible similarity back exactly. It
checks the closed active domain and equality with the branch's ordered fiber;
a point on another root of the same polynomial is not incident. A parameter
proved equal to a boundary reuses that boundary's retained authority. No source
or ordinate is rounded or independently projected.

Eight public witnesses now cover selected and native points, both ordered
branches, checked point replay, exact `2^-80` off-support points, shared node
and cusp endpoints, selected trims, reversal, later intersections and location
on their split pieces. Quarter rotation/translation, reflection and uniform
`sqrt(2)` scaling use independently expanded world equations. Reached zero
counted work returns exhaustion; a larger retry and
STRICT/APPROXIMATE_512/STRICT transitions preserve Certified results.

Final checks pass: 2,738 Hypercurve tests (80 suites, 34 existing ignored), 43
root downstream tests and 3,009 tests across six dependent packages
(0 existing ignored). Strict all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards, 91 capability witnesses, typos, repository budget
and diff checks pass. Qualification used `09ce677746` plus frozen abscissa,
rational-section and point-location inputs. All non-receipt bytes remain
identical after advancing the parent to `d7ae8ea218`. Raw evidence is in
`docs/evidence/2026-10-26-hypercurve-closure-polynomial-locations`, SHA-256
`18441451082feb7c408e2951a88f80a9b84e2a05eb699cb35de72f0e8d1433d9`.

Nonlinear rational maps may have multiple or continuous preimages and require
their own inverse/selection contract. This point-location increment left filled
arrangements, A2/A3 completion, broader dependent fields and fresh-process
generated native replay open. The shared-region increment below qualified the
original bounded parabola loop and selected quintic cuts. Counted work and external timeouts do not bound all arithmetic,
coefficient growth, retained memory or cancellation. No performance improvement
is claimed. Full repository pre-push qualification remains pending.

**Polynomial shared-region increment (2026-10-27).** The unchanged H08
parabola boundary first reproduced `Construction/ImplicitPolynomial/Unsupported`
for orientation and admission. Its selected branches now remain supporting
fragments in the existing `CurveRegion2` arrangement. P12–P13, P15 and P17–P20
require the original equation, ordered root, exact domain, traversal and contact
points to survive splitting and publication. A Boolean introduces no new supports.
No rational fit or alternate region authority is introduced.

**API migration:** `CurveError` gains
`UnsupportedFiniteCurveProjection { family }`. External exhaustive Rust
matches must add this arm or an appropriate catch-all, preserving an unsupported
family outcome and returning no sampled geometry. Exact-operation adapters map
it to `ExactCurveError::Blocked` with `UncertaintyReason::Unsupported` and the
affected family. This is a breaking Rust API addition for exhaustive matches
and requires appropriate package release versioning; package publication is
not part of this increment.

Initial carrier admission still produced two loops instead of one for a clip.
The retained original fixture now passes through the existing exact boundary
probe. Selected point incidence is reused before unrelated probes; polynomial
fragment classification retains its exact interior point. The same authority
handles reconstructed path points and open authored/generated clipping. The
original second quintic cut at `x=3/4` is retained with its correct five-piece
expectation (`f(3/4)=-461/1024`), followed by a cut at `7/8` yielding four pieces
(`f(7/8)=21415/32768`). This corrects the test oracle without dropping the case.

Sixteen new public witnesses and the promoted original H08 fixture cover exact
point and path classification, all four Booleans, holes and reversal under both
fill rules, disconnected material, rational similarities, regularized empty
contact, `2^-80` separation, degree-five selected trims, checked point replay,
reconstruction and further operation, mixed circular supports, open clipping,
cusp and node incidence, zero offset, and actually reached budget exhaustion
with a larger retry. STRICT/APPROXIMATE_512/STRICT receipts remain Certified.
Independent equations, source/root/domain assertions and topology accompany the
set identities; sampled membership alone is not the oracle.

The first complete suite exposed one existing error-contract regression:
an unsupported polynomial pair returned a partial result instead of its prior
typed error after region-carrier admission. The generic support fallback now
preserves that representation failure. The original assertion remains unchanged,
and the failed full-suite output is retained with the other attempts.

Final checks on `5de7f0cb05` plus the frozen increment pass: 2,754 Hypercurve
tests (81 suites, 34 existing ignored), 43 root downstream tests and 3,009
tests across six dependent packages (0 existing ignored). Strict Hypercurve
all-target/all-feature MSRV Clippy, formatting, 16 matrix guards, 107 capability
witnesses, typos, repository budget and diff checks pass. All earlier failed
attempts, diagnostic sources and the interrupted prototype are retained. Raw
evidence is in `docs/evidence/2026-10-27-hypercurve-closure-polynomial-regions`, SHA-256
`6f2a9bdaf22a1b19e14126ff46325060a0532769608178d363979ea008f51c9b`. All non-receipt bytes remain identical after adding this record.

This is bounded A3 progress. Arbitrary coefficient fields, general image maps,
vertical/repeated components and every singular local sector remain open.
Nonzero polynomial-support offsets, fillets, chamfers and finite projection
still return typed Unsupported; those guard tests do not count as geometric
completion. Checked point definitions do not establish fresh-process native
replay or full BRep trim support. Counted work and external timeouts do not bound
all arithmetic, coefficient growth, retained memory or cancellation. No
performance improvement is claimed. The separate publication candidate through
`b1c011a070` excludes this increment; full repository pre-push qualification is
still required before publishing it.

**Horizontal boundary-component increment (2026-10-27).** On committed
`5de7f0cb05`, the original `y+2=0` graph in `[-2,2]^2` and both components
of `y^2-4=0` reproduced `BoundaryComponent`. Hypersolve now keeps a horizontal
boundary factor in the original equation and closed fibers. Such a component
has no discrete boundary-entry event. Contacts with other branches are already
zeros of `resultant(F,F_y)`; existing root-free separators and closed strip
counts establish event incidence. P11, P15 and P17–P20 remain owned there.

Ten solver witnesses cover the original lower/upper cases and the documented
circle-plus-boundary fixture, tangent parabola/circle contacts, crossings with
one side outside, algebraic event fibers, `2^-80` distinct components, checked
source replay, and actual counted exhaustion/retry. Independent rational Sturm
counts include closed endpoints. Six Hypercurve witnesses consume these graphs
through degree-five selected trims, finite intersections and overlap, point
location, singular endpoint incidence, reversal, similarity transport and
fresh-process diagnostic source replay followed by another operation. The
original HyperBRep boundary tensor is retained as a positive section witness,
with both pcurves, whole-image validation, native archive replay and affine
transport/revalidation; its upper-boundary counterpart also completes.

The stronger spatial fixture also reproduced a directed pcurve correspondence
mismatch. Matching directed endpoints fixes that error on both the new section
and an already admitted rational source restriction. A further plane contact
then exposed a rational-map dispatch gap: exact similarities stored as quotients
now supply a checked view to the existing line-section algorithm. Original map
definitions and denominator guards remain, including removable factors. This
does not complete general rational images or nonuniform affine incidence.

Final checks pass: 1,223 Hypersolve tests (24 suites), 2,744 Hypercurve tests
(81 suites, 34 existing ignored), 43 root downstream tests and 3,010 tests
across six dependent packages (0 existing ignored). Strict
all-target/all-feature MSRV Clippy for Hypersolve, Hypercurve and HyperBRep,
formatting, 16 matrix guards, 97 capability witnesses, typos, repository budget
and diff checks pass. All failed attempts remain. Raw evidence is in
`docs/evidence/2026-10-27-hypercurve-closure-horizontal-boundaries`, SHA-256 `3f1bfd095d5be2dfeca96045eaa0815ac6b5544b4e045fcfb4be5af0c9547b52`. All non-receipt bytes match the qualified
snapshot after this receipt.

On 30 November, the horizontal boundary cases exposed an off-by-one in
Hypersolve's exterior separator search on `41d258ad0`. For `y = 0` on
`[-1,1] × [0,1]`, the initial level `y = -1` already isolates the boundary
root. With the additional exterior factor `y + 1`, one halving to `-1/2`
suffices. The search now checks the initial level and the last level reached
within its refinement allowance. The solver regression checks both reflected
domains, closed incidence, the exact exterior levels and a subsequent slice.

The October increment preserved the factors and multiplicities in its admitted
domain. Vertical and repeated components, broader coefficient fields and general
algebraic operations were open at that revision. The diagnostic
source encoding is not a native Hypercurve archive format. This increment does
not include the separately qualified polynomial region work. Counted work and
external timeouts do not bound every arithmetic operation, coefficient growth,
retained byte or cancellation. No performance improvement is claimed; full
repository pre-push qualification remains pending.

**Algebraic similarity section increment (2026-10-27).** On committed
`5de7f0cb05`, native-line queries against the selected quintic scaled by
`sqrt(2)` or translated by `(sqrt(3),sqrt(2))` reproduce
`Intersection/ImplicitPolynomial/Unsupported`. Original source-line controls
already succeed. The polynomial owner now lets the exact inverse similarity
feed the existing native-line section authority. P15 and P17–P20 require the
same original source equation, ordered fiber, parameter domain, selected
endpoints, overlap correspondence and retained image to survive the query.

A nonsingular similarity is bijective: contact and overlap pullbacks preserve
the original source abscissa, and its determinant transports oriented crossing
signs. Removing the rational-coefficient restriction adds no geometric carrier
or elimination path. Exact scalar and selected-field decisions remain required;
their undecided or exhausted outcomes keep their typed meaning.

Seven public witnesses cover the original failures, a seventh-root scale,
oblique maps using both `sqrt(2)` and `sqrt(3)`, reflection and all traversal
orders, tangency, selected trim endpoints, excluded parameters, common line
components, repeated overlap clipping and distinct `2^-80` source shifts.
Independent expanded world equations, exact source parameters and topology
assertions accompany checked in-memory point replay and further intersection.
Reached zero counted work returns exhaustion; a larger retry succeeds, and
STRICT/APPROXIMATE_512/STRICT retains Certified receipts after source drop.

Final checks pass: 2,745 Hypercurve tests (81 suites, 34 existing ignored),
43 root downstream tests and 3,009 tests across six dependent packages
(0 existing ignored). Strict Hypercurve all-target/all-feature MSRV Clippy,
formatting, 16 matrix guards, 98 capability witnesses, typos, repository budget
and diff checks pass. Raw failures, source snapshots and exact commands are in
`docs/evidence/2026-10-27-hypercurve-closure-algebraic-similarities`, SHA-256 `cb775d3b839b79110b7dca2f73d291d91217f19dc11e1707d6d9ca10bdf99612`. All non-receipt source bytes remain identical
after this receipt.

The October qualification left general rational images, different-image
polynomial pairs, broader topology coefficient fields, repeated and vertical
components, and implicit offset and corner closure open. The seven witnesses
used in-memory point-definition replay. The region and horizontal boundary
increments were qualified separately. Counted work and external timeouts did
not bound total arithmetic, coefficient growth, retained memory or cancellation.

The 30 November audit found that applying a certified similarity after a
rational affine stretch could hide the affine view when the combined
determinant was irrational. The branch now checks the rational prefix for
singularity and transports its orientation through the final similarity.
The section regression uses the scale `1 + sqrt(2)` and checks exact points,
source parameters, oriented crossings and a second intersection using a
reconstructed piece. Companion cases check two opposite crossings between
selected branches, the winding of a transformed circle and the absence of a
plane inverse after a collapse. Distinct-chart resultant and world-chart
winding dispatch retain their existing qualification limits.

**Selected-branch composition increment (2026-10-27).** This integration
retains all three qualified parents: polynomial regions (`b6da97710c`), closed
horizontal boundary components (`e49c24719f`) and algebraic similarity sections
(`f2d0071114`). Their individual qualification did not establish composition.
The combined closed-rectangle clip/reconstruct/subtract/intersect witness
reproduced an Unsupported Boolean face decision. Existing exterior probes now
also reuse an available exact coordinate while retaining its selected companion
and original point relations. Complete pair replay and the shared winding
authority still establish incidence and the retained face.

Three composition witnesses preserve both fill rules and traversal directions,
exact source and root identities, checked point replay, a selected quintic
ordinate and its quarter-turn image, disconnected side components, and canonical
empty results consumed by further union. A retained rational identity with
denominator guard `3+x`, followed by an algebraic similarity, preserves contact
coordinates, signs, overlap correspondence and subsequent intersection. The
original failing cases remain unchanged. Adding boundary-regularization probe
directions alone did not resolve the rotated case; that experiment was removed
and its failed results remain archived. The rotated failure occurs in the
APPROXIMATE_512 iteration: polynomial/chord intersection replaced the caller
context with its strict counterpart. It now uses the existing strict-predicate
scope, preserving replay authority while suppressing terminal approximation.
No construction-policy barrier is removed.

Final checks pass: 1,223 Hypersolve tests (24 suites), 2,770 Hypercurve tests
(84 suites, 34 existing ignored), 43 root downstream tests and 3,010 tests
across six dependent packages (0 existing ignored). Strict
all-target/all-feature MSRV Clippy for Hypersolve, Hypercurve and HyperBRep,
formatting, 16 matrix guards, 123 capability witnesses, typos, repository budget
and diff checks pass. Raw attempts and qualification are in `docs/evidence/2026-10-27-hypercurve-closure-selected-composition`,
SHA-256 `309880681d97f5bf8760866eea8009a38f0d1764bb4340f13e136d73e8da4499`. All non-receipt bytes remain identical to the qualified
snapshot after this receipt.

The October qualification covered the three named cases and in-memory
point replay. It left broader selected supports, coefficient fields,
nonlinear maps, offsets and corner edits open. Counted work and external
fixture timeouts did not bound total arithmetic, expression growth,
retained memory or cancellation.

The 30 November review also exercised the later nonlinear-map cases in
the composition suite. The folded segment must return both preimages
of its selected point. For the common-line chord case, the branch now
uses a certified shared component and an injectivity proof to clip in
the chord chart and invert on the selected graph. The fixture covers a
partial overlap, reconstructed input, an endpoint contact, disjoint
segments and a folded map whose single correspondence remains unsupported.
The qualification catalog records the two domains separately.

**Selected similarity point policy increment (2026-10-27).** On committed
`2395ba77d8`, two public witnesses produce Certified selected-quintic points
or similarity images under APPROXIMATE_512, then reproduce
`Classification/Unsupported` when the same returned points are queried under
STRICT. Independent STRICT reference constructions already succeed. P4, P8,
P9, P15 and P18–P20 require retained evidence to follow the actual consumed
policy and preserve selected source dependencies through subsequent operations.

In that increment the polynomial point and branch similarity sites passed the
existing `retained_object_policy()` result to `BezierSimilarityPoint2::new`.
The generic constructor retained its supplied policy. Locally exact images
kept strict replay authority. Incompatible source images stayed nested
to preserve their inherited evidence. Checked point replay
continues to validate the original source definition and selected fiber.

The two public witnesses kept the returned points across the policy boundary,
checked affine relations for the selected root of `y^5+5y+5`, replayed
their point definitions in memory and used the points in chord incidence
and branch subdivision. The negative unit witness seeded an observed
consumed-policy receipt on a parent and checked strict endpoint evaluation
and replay of a locally certified child. The generic similarity policy
barrier regression also passed.

The October qualification reported 2,773 Hypercurve tests (85 suites, 34
existing ignored), 43 root downstream tests and 3,010 tests across six
dependent packages (none ignored). Its strict Hypercurve MSRV Clippy,
formatting, 16 matrix guards, 125 capability witnesses, typos, repository
budget and diff checks passed. The archive index identifies
`docs/evidence/2026-10-27-hypercurve-closure-similarity-policy` by SHA-256
`db95b27ddd9dff1a5f89d3e234a663ea7e66140af57edd77b708c033fb95537c`.
The source comparison applies to that receipt. [Archive index](../../docs/evidence-archive.tsv)

Those witnesses qualified selected polynomial similarity points and
in-memory replay. General algebraic operation closure remained open.
Counted limits and external timeouts leave total arithmetic, coefficient
growth, retained memory and cancellation unbounded by that evidence.
Full repository pre-push qualification was pending for that increment.

The November review reproduced a further policy leak on `f4948c60e`. A
strict identity query could return true for a point with qualified
similarity evidence, including beneath a locally certified transform.
Queries now check image admission before shared-storage and constant-form
shortcuts. Approved queries record the consumed parent receipt. The
regression checks coincidence, coordinate order, bounds, affine and
rational queries on both generations. The strict success fixtures also
check the transformed quintic equation on the reconstructed split points.

**Shared algebraic image incidence increment (2026-10-27).** On committed
`4519ec554d`, all eight public pair/chord witnesses reproduce the original
rational-only image restrictions. The composed seventh-root scale also
reproduces `Undecided` in the selected common-fiber solver on that revision.
Earlier prototypes that admitted the common similarity but lacked the solver
fallback exceeded the unchanged public hard case’s 300-second external allowance;
those source snapshots and timeouts are retained.
That revision also accepted a mutated interval as field evidence without a
selected root. These failures concern P15 and P17–P20 at the curve incidence
and selected-field admission boundaries.

Polynomial pairs now compare their shared invertible similarity coefficients
by strict value. Chords admit algebraic inverse coordinate forms and consume
an already proved source-chart support directly, preserving selected endpoints
without a forward/inverse expansion. After an undecided common-fiber GCD,
Hypersolve can reuse its existing projective normalization when every
coefficient ratio has an exact rational proof. A proved nonzero scalar factor
preserves roots and multiplicities; parameter factors are retained. Field and
quotient-ring projection admission recheck point membership or exactly one
owned root in `(lower, upper]`. Uncached singleton endpoints remain supported,
and unavailable selection predicates remain undecided.

Eight curve witnesses cover seventh-root scale/reflection, translation,
independently equal maps, algebraic trims and overlaps, tangent and near-distinct
branches, changed transforms, actual zero-budget exhaustion and retry, policy
transitions, both fill rules, reconstruction, further Booleans, and oblique
chords with selected endpoints. The ten October solver witnesses cover
composed coefficients, signed/transposed equations, nearby distinct equations, vanishing
parameter factors, valid and invalid selectors, singleton membership, and
structural-negation handoff. The first full qualification exposed four valid
singleton regressions and a structural-negation generator regression. The
October repair retained the original tests and minimized seed. Field admission
replays the selection, and arithmetic can still substitute into structural evidence.

October qualification passed 1,233 Hypersolve tests (25 suites, none ignored), 2,781
Hypercurve tests (86 suites, 34 existing ignored), 43 root downstream tests, and
3,605 tests across nine dependent packages. The six curve consumers account
for 3,010 of those tests; additional direct solver consumers are Hyperpath,
Hyperphysics and the standalone exactCore comparison package. Its 19 existing
oracle-defect cases remain ignored. ExactCore source hashes are recorded before
and after execution. Strict Hypersolve/Hypercurve all-target/all-feature MSRV
Clippy, formatting, 16 matrix guards, 133 capability witnesses, typos, repository
budget and diff checks pass. Raw failed attempts, source snapshots and commands
are in `docs/evidence/2026-10-27-hypercurve-closure-algebraic-pair`, SHA-256 `af8f3c08003180038a0db21aa3bbdf5e78fb86a7861c5901c5b43248e2e8703d`. Non-receipt source bytes remain unchanged
after this receipt.

The comparison inventory guard also failed on the unchanged parent because it
omitted HyperBRep I/O and Hyperspatial. Their domain dispositions are now explicit,
with historical audit measurements preserved. Earlier kernel checks retain
their original source attribution: only those two audit metadata files changed.
The complete comparison suite, matrix and hygiene checks ran after that repair;
both failed qualification attempts are archived.

This is a shared-image chart extension and optional projective rationalization,
not a general algorithm for unrelated maps or arbitrary coefficient fields.
Structural root representation validation is not a complete field certificate.
Checked point replay is in memory; fresh-process native interchange and general
algebraic offset/corner closure remain open. Counted limits and external timeouts
do not bound all arithmetic, coefficient growth, memory or cancellation. No
performance improvement is claimed. Full repository pre-push qualification
remains pending for this later increment.

On 30 November, consuming unary negation as a field exposed a different
endpoint failure on `c5f3465a4`. Reflecting the bounds of `x(x-1)` on
`(0,1]` gave `(-1,0]`, which owns zero. Hypersolve now refines a proper
interval with a boundary root under STRICT before reflecting it. A singleton
keeps its point. Root-free boundaries allow direct substitution and field
admission still proves the count on demand. The public regressions cover
owned, excluded and repeated boundary roots, a singleton, nonunit selectors,
budget exhaustion and retry. The generated quadratic test checks boundary
ownership independently using the sum of the roots.

**Selected native source replay increment (2026-10-27).** On committed
`dca6233549`, an authored quadratic restricted at the selected positive root
of `2t^2-1` fails native SVG export. The unchanged library also rejects finite
projection of the retained line range `[1/4,3/4]`, whose independent endpoints
are `(2,0)` and `(6,0)`. Both failures and the library digest are retained.
The owning layers are Hypercurve exact interchange and finite path projection;
the root SVG adapter transports typed failures. P15, P18–P20 and P28–P30 apply.

Version 4 stroke metadata records native sources, selected parameters, original
domains and traversal in dependency order. Selected roots carry their defining
polynomials and isolators; projective charts reference the original selected
root. Replay re-establishes each definition through existing STRICT constructors
before assembling the path. Invalid, forward, cyclic and wrong-kind references
are rejected, including invalid definitions followed by an empty path. Local
allocation keys preserve existing sharing but are never serialized or treated
as mathematical equality. Authored-only paths still emit version 3, and both
versions remain readable. Finite projection consumes the existing retained
source spans through its fragment sampler; display commands never replace the
authoritative metadata. The existing maximum SVG segment count is checked
before publication, and exact replay errors retain their kernel category.

The nine curve witnesses at this revision include a separate-process reload followed by exact point
incidence, further restriction, another archive and reversed overlap; shared
degree-seven roots and projective charts; algebraic coefficients; similarity
and replay; rational trims of all eight authored families; invalid selectors,
ranges, references and chart poles; actual byte/segment limits with retry; and
exact finite-projection endpoints and traversal. Two root adapter witnesses
exercise public replay and typed invalid geometry paired with an empty path.
The all-family witness uses rational trims; selected algebraic trim success
is limited to the named cases.

The October 27 qualification passed 2,790 Hypercurve tests (87 suites, 34 existing ignored),
60 root tests across seven affected suites, and 3,010 tests across six
dependent packages, none ignored. Strict Hypercurve/CSGRS all-target/all-feature
MSRV Clippy, the no-default-feature Hypercurve build, both API documentation
builds with warnings denied, formatting, 16 matrix guards, 142 capability
witnesses, typos, repository budget and diff checks pass. Raw failures, exact
commands and source snapshots are in `docs/evidence/2026-10-27-hypercurve-closure-native-replay`,
SHA-256 `14268be5ef2fa70f0f4a0ff8f5879aa52885e5b2c335c3f42cab6b7ce99bf2dd`. All non-receipt source bytes
remain unchanged after this receipt. The initial compilation errors, projection
failures and lint failure are retained; no existing test or hard fixture was
weakened.

This increment introduced per-path authored-source restrictions. Subsequent
entries cover procedural parallels, additional selected sources and compound
filled boundaries sharing version 5 definitions. The November 30 replay
audit also covers supporting circles on standalone Bézier paths and finite
source charts extending beyond the unit interval. The October qualification
did not exercise those cases or shared scalar-expression DAG serialization.
Byte and segment limits
do not bound total arithmetic, coefficient growth, memory or cancellation. No
performance improvement or universal closure is claimed. Full repository
pre-push qualification and published-package delivery remain pending for this
increment; checks on the earlier publication candidate do not validate these
source bytes.

**Procedural parallel replay increment (2026-10-27).** Committed
`8eea456cee` passes the authored-restriction replay control but rejects a
regular parabola parallel during SVG export. Its qualified unchanged library
also rejects finite projection of an ellipse parallel and an exterior `[2,3]`
line-parallel range. All three failures, source attribution, compiler commands
and the library digest are retained. Hypercurve exact interchange and finite
parallel projection own these changes; P15, P18–P20 and P28–P30 apply.

Version 4 adds shared source/normal-distance supports and selected finite range
records. Replay uses existing strict constructors to re-establish roots,
ascending ranges, denominator and normal guards, and interior cusp exclusions.
Every finite range is checked even when unused by an empty final path. Existing
version 3 and version 4 records remain supported. Local immutable allocation
keys retain sharing but are never serialized or treated as mathematical
equality. Explicit range order matters: the generic curve-range constructor
admits traversal in either direction and cannot certify an ascending domain.

This increment evaluated interval bounds on the original retained range,
including exterior domains, and subdivided inconclusive Ordering enclosures
under the existing depth bound. The analytic box was certified, but its
corners were rounded to binary64 before the distance test. The December 2
audit reproduced a chord outside tolerance and corrected that acceptance test.
The display vertices remain separate from the native source. A pole inside a retained rational range preserves the existing
typed Boundary blocker; it is not relabeled as invalid or counted as completion.

Nine curve witnesses cover parabola, nonrational ellipse, PH cubic and stationary
zero-distance sources with independently derived exact midpoint expectations;
shared cusp boundaries; separate-process reload before region admission,
Booleans and round offset; invalid references and singular/nonascending ranges;
rational pole guards and exterior domains; exact finite line-parallel endpoints;
reached byte limits and retry; algebraic trim, reflected algebraic similarity
and another archive; and distinct distances sharing one source. One root SVG
adapter witness consumes the replayed result in exact point incidence. The cap
fixture checks specified exact relations and operation consumption; its finite
membership assertions do not independently prove the entire expanded set.

Final checks pass: 2,799 Hypercurve tests (88 suites, 34 existing ignored),
61 root tests across eight affected suites, and 3,010 tests across six
dependent packages, none ignored. Strict Hypercurve/CSGRS all-target/all-feature
MSRV Clippy, the no-default-feature Hypercurve build, both API documentation
builds with warnings denied, formatting, 16 matrix guards, 151 capability
witnesses, typos, repository budget and diff checks pass. Raw failures, exact
commands and frozen source snapshots are in `docs/evidence/2026-10-27-hypercurve-closure-parallel-replay`,
SHA-256 `5b0a3f0c28cb0a70f0779f98ab2da108b2078fe5423008e50a92cd37f47f54fe`. All non-receipt source bytes
remain unchanged after this receipt. Failed compilation attempts, the original
projection failures and the descending-range replay failure remain available;
no existing test or hard fixture was weakened. The first downstream build failed
before tests when ccache attempted read-only storage. Its logs are retained;
a task-owned cache resolved the environment failure, and the remaining twelve
groups resumed on unchanged source. The first five passed groups keep their
original command and environment attribution.

This increment qualified procedural parallels in standalone paths. The
later selected chord, point, circle and compound-region increments record
their own domains and cross-path sharing. Existing
byte, segment and subdivision-depth limits do not bound total arithmetic,
coefficient growth, temporary/retained memory or cancellation. No performance
improvement or universal closure is claimed. Full repository pre-push checks
and published-package delivery remain pending for this increment; the earlier
pushed candidate does not qualify these source bytes.

**Selected chord replay increment (2026-10-27).** Committed
`2eb55c5dd5` passes procedural-parallel export but rejects a degree-seven
selected chord after exact construction, midpoint incidence and split. On its
unchanged qualified library, exact incidence queries also change the same path's
finite projection from 82 to 83 points at tolerance 0.01. The original programs,
commands, library digest and source attribution are retained. Hypercurve chord
and point definitions, native SVG interchange and finite projection own this
increment; P15, P18–P20, P27 and P28–P30 apply.

Version 4 adds shared point, supporting-chord, selected-range and curve-endpoint
records. Replay covers exact coordinates, rational source images, rational
expressions and native parallel evaluations at Bezier scalar or selected-root
parameters. The chord owner proves support incidence and strict coordinate
order, then retains the supplied chart and directed endpoints. Valid exterior
ranges and alternative charts survive. The original support remains distinct
from its finite selection; a storage reversal flag alone cannot recover a
split reversed chord's chart. Invalid unused definitions still fail before an
empty final path. Local address keys retain their immutable owners and never
become serialized identities or mathematical equality.

A prior-curve endpoint reference preserves known incidence. Projection uses the
requested analytic-point refinement independently of stronger cached predicate
bounds, including through lazy endpoints. Exact predicates retain their existing
cache. No tolerance, source definition or acceptance assertion was weakened.
The new graph tags, shared retained-curve records and affected display bytes are
an explicit serialization migration in `docs/MIGRATIONS.md`; existing version 3
and version 4 inputs remain supported.

Nine public curve witnesses cover separate-process degree-seven replay before
incidence, overlap, reversal, split and another archive; algebraic-coordinate
region construction and round offset; hand-built chart and exterior-range
records; invalid unused supports and references; correlated rational-expression
endpoints; mixed parallel/chord source and selector sharing with independent
exact coordinates; reached byte limits and retry; original denominator poles;
and mixed native/generated boundaries with a circular hole and disconnected
material through reconstruction, Boolean identities and offset. A direct unit
witness retains the original cold/warm projection failure and checks
coarse/fine/coarse requests. One root SVG adapter test consumes a reloaded
selected chord in split and a second archive. Finite point expectations alone
do not prove the entire intended offset set.

All 17 final groups pass: 2,809 Hypercurve tests across 89 suites, retaining 34
existing ignored cases; 62 root tests across nine affected suites; 3,010 tests
across six dependent packages; strict all-target/all-feature Hypercurve/CSGRS
MSRV Clippy; a Hypercurve build without optional features; both API documentation
builds with warnings denied; formatting; 16 matrix guards; 160 capability
witnesses; typos, repository budget and diff checks. Evidence is in `docs/evidence/2026-10-27-hypercurve-closure-chord-replay`,
SHA-256 `79716febf65ec101df08a8ed67ed3d5411e2b003c616c4a02acc5c04575e1d67`. Non-receipt source bytes
are unchanged after qualification. The initial mistaken point-variant setup
assertion is retained but not counted as a geometry failure. Failed prototypes
preserve the original SVG assertion; the curve endpoint reference alone did not
fix it, and the independent parent probe identified the bounds-cache cause. The initial
mixed-topology setup mistook the native-circle wire for a missing path; its
recovery consumes both exact carriers and retains every geometric assertion.

At this revision, recursive point definitions, selected joint fibers, auxiliary
chord contacts, generated circles, filled-region archives, scalar-expression
DAGs and cross-path sharing were open. The following point and circle replay
increments extend the supported definitions. The projection regression covers
the named analytic endpoint domain. Other equivalent parameterizations need
their own canonical-output evidence.
Byte, segment and depth limits do not bound all arithmetic, coefficient growth,
expression size, temporary/retained memory or cancellation. Metadata growth is
observed only for the named repeated-piece fixture; no general performance or
closure claim follows. Full repository pre-push checks and published-package
delivery remain pending for this increment.

**Selected point graph replay increment (2026-10-27).** Committed
`78c661a8ae` exports a selected chord but rejects both the retained line
and complete circular fillet from a degree-seven selected corner. The original
positive assertions, exact cut expectations, commands, qualified-library digest
and committed-source attribution remain in the evidence. This increment resolves
the retained line. The unchanged complete-circle assertion still fails with an
unsupported generated-curve definition. Hypercurve point construction and native
SVG replay own the geometric work; Hyperbrep owns its planar-point archive and
record admission. P15, P18–P20, P27 and P28–P30 apply.

Version 4 adds polynomial-fiber, rational-image, exact-similarity and unique
supporting-line-intersection point definitions, plus shared chord-displacement
recipes and endpoint selections. Replay retains the correlated base parameter,
re-proves the selected fiber, checks original denominator guards and reconstructs
similarities and unique intersections. Chord displacements preserve the directed
source, signed tangent or left-normal distance, optional origin and exact
translation. A native line or selected chord supplies the original support;
independent scalar materialization is unnecessary. The existing owner validates
the construction, including inherited policy. Invalid unused definitions fail.

The graph writer visits point dependencies iteratively. Local address keys own
their immutable inputs and do not define mathematical equality. Reusing shared
map prefixes emits 14, 26 and 50 native records for the named 4, 8 and 16-span
fixtures; these measurements concern serialization growth, not total memory or
speed. A new configurable point-definition depth limit is propagated through
chord and endpoint indirection. Byte and depth exhaustion are typed and permit a
larger-budget retry. The decoder reuses only prior checked immutable definitions;
public point reconstruction continues to validate its dependencies.

Hyperbrep's new planar-point variant delegates to the same geometry owner. Its
resource pass counts the source and optional origin before scalar parsing. It
retains the existing nested point format. Explicit native-line and selected-chord
source syntax both replay. The API, SVG tags and archive variant are documented
in `docs/MIGRATIONS.md`; existing inputs remain supported. The SVG fuzz target
now exercises both metadata versions under its existing input limits.

Ten public Hypercurve witnesses cover fresh-process replay of the original
fillet-trimmed line before exact midpoint splitting and another archive;
correlated fiber/map/algebraic-similarity relations; independent selected
supporting lines and exterior intersections; invalid references, selectors,
matrices and original poles; reached depth and byte limits with retry; shared
map prefixes; signed tangent and normal displacements with source reversal,
zero distance, arbitrary origin and translation; and shared endpoint recipes.
A unit witness checks inherited approximate-policy rejection and strict recovery.
One CSGRS SVG test repeats the trimmed-line composition. Two public Hyperbrep
archive tests preserve exact displaced points and the original selected fillet
cut through reload and further split, with deterministic serialization checked
separately from those geometric expectations.

All 18 final groups pass: 2,820 Hypercurve tests across 90 suites, retaining 34
existing ignored cases; 63 root tests across ten affected suites; 3,012 tests
across six dependent packages; strict all-target/all-feature Hypercurve,
Hyperbrep and CSGRS MSRV Clippy; Hypercurve and Hyperbrep builds without optional
features; all three API documentation builds with warnings denied; fuzz-target
Clippy; formatting; 16 matrix guards; 170 capability witnesses; typos, repository
budget and diff checks. Evidence is in `docs/evidence/2026-10-27-hypercurve-closure-point-replay`, SHA-256
`e5473caf511936bc1704e8d8ed1251b73bf1e2b17ab078623375a2d8b08f932b`. All non-receipt source bytes remain
identical after qualification. Failed prototypes and their source snapshots are
retained. Those records distinguish construction/codec gaps from invalid fixture
setup, compile failures and filesystem exhaustion. The native-source fixture
now uses its intended native constructor without dropping its view assertion,
exact point expectations or budget checks.

At this revision, generated circles, auxiliary contact and other cusp-derived
definitions, general joint parameter charts, broader generated and filled-region
archives, scalar-expression DAGs and cross-path sharing were open. The next
increment replays the complete fillet from this fixture. The finite corpus is
not a universal closure proof. Point nesting, bytes and existing archive limits
do not bound all arithmetic, coefficient growth, native prefix-vector allocation,
temporary/retained memory or cancellation. Full repository pre-push checks and
published-package delivery remain pending for this increment.

**Selected circle frame replay increment (2026-10-27).** The preceding
point-graph increment `83fd8c03b0` can replay the line cut from the original
degree-seven fillet, while the complete generated circle still fails export.
The unchanged-source baseline and its original positive assertion are retained.
A separate baseline also rejects the independent retained circle point before
serialization. Hypercurve owns circle frames, selected angular domains, exact
point incidence and retained chord directions; native SVG and the CSGRS adapter
consume those owners. P15, P18–P20, P27 and P28–P30 apply.

Version 4 now preserves chord-normal circle frames with their exact center,
directed source chord, nonzero signed radius and orientation. Scalar angular
parameters, signed normal contacts and independently incident points select
finite ascending ranges with explicit traversal. The original point and shared
source definitions remain authoritative; there is no coordinate fitting or
forced independent scalar materialization. Replay proves the literal signed
normal relation, radius, incident-point equation and selected half. Every unused
record is checked, including typed references and cross-circle parameter owners.

Transported oblique chord frames retain a represented unit-direction witness.
The chord owner checks unit squared length. It can reuse a certified tangent
with equal components. Otherwise it proves that the endpoints have equal normal
projections and increasing tangent projections. Supports and finite chord
ranges remain distinct. Represented endpoint directions already reconstructed by the ordinary
constructor keep their existing wire form. This restores the construction fact
needed for deterministic projection after algebraic similarities. Construction
tangent flags are not serialized; the retained normal relations and existing
arrangement predicates re-establish applicable contacts. A changed-neighbor
witness confirms both transverse roots instead of inheriting tangency.

Eleven public curve witnesses cover the complete original fillet in a fresh
process before exact incidence, splitting, reversal and a second archive;
algebraic rotation/scaling and reflection; region admission, all four empty-set
Boolean operations and boundary reconstruction; mixed native/generated boundaries
with a hole and disconnected material; two changed-neighbor crossings in both
orders; invalid unit directions and signed contacts; finite-arc clipping and
`2^-80` separation; malformed frames, selectors and ranges; and reached depth
and byte limits followed by larger retries. A unit witness checks consumed
approximate-policy barriers. The CSGRS SVG adapter repeats complete circle
replay followed by split, reversal and another archive. Exact expectations are
checked separately from deterministic complete SVG bytes.

All 18 final groups pass: 2,832 Hypercurve tests across 91 suites, with the same
34 existing ignored cases; 64 root tests across 11 affected suites; 3,012 tests
across six dependent packages; strict all-target/all-feature Hypercurve,
Hyperbrep and CSGRS MSRV Clippy; builds without optional features; API docs with
warnings denied; fuzz Clippy; formatting; 16 matrix guards; 181 capability
witnesses; typos, repository budget and diff checks. Evidence is in `docs/evidence/2026-10-27-hypercurve-closure-circle-replay`,
SHA-256 `f0d529e9c2ca5cb332cd43e9ae22f01c48bf6b665b2f5fddc946b2742631413d`. All non-receipt bytes remain
identical after qualification. A host filesystem quota truncated extraction of
a required Gerber fixture during the first consumer attempt. Its positive
coverage assertion failed; the full consumer command was rerun successfully on
unchanged source after storage recovery. No fixture or assertion was changed.
Original failures and every prototype source
snapshot are retained, including the selected angular-record gap, missing unit
direction evidence, support/range reference distinction, unchanged older chart
assertion and proved-invalid contact classification. No hard geometry assertion
was replaced by a blocker expectation.

At this revision, other generated circle frames, general mapped contacts,
repeated-offset angular transport and filled-region native archives remained open.
The archived degree-seven/five fiber-center probe reached both exact endpoints
and returned `Blocked(Ordering)` for its independently mapped midpoint. The
next increment resolved that case. Its maintained regression,
`correlated_fiber_circle_midpoint_reenters_native_replay`, locates the midpoint,
splits there, reverses the two pieces and archives them again. This finite corpus is not a universal algebraic closure
proof.
Frame dependency depth and extension bytes do not bound total solver work,
coefficient or scalar-expression growth, temporary/retained memory or cooperative
cancellation. Full pre-push qualification and published-package delivery remain
pending for this increment.

**Correlated point and circle predicate increment (2026-10-27).** The
preceding selected-circle increment `32b114ca03` retains a probe whose
correlated degree-seven/five center imports and evaluates exact endpoints, but
whose midpoint query returns `Blocked(Ordering)`. A fresh unchanged-source build
reproduces that original positive assertion. The existing rational-query API
already proves the radius squared exactly one; oblique affine comparison also
fails before this change. Hypercurve's common point-field authority, circle
incidence and half chart, and chord-direction replay own these changes under
P15, P18–P20, P27, P29 and P30.

Public rational-query arithmetic and geometric predicates now share the same
checked source pullback and common-field alignment. Both selected coordinates
retain their base/fiber relation. Oblique projections subtract before independent
coordinate refinement; circle residuals use nonzero checked denominators and a
positive squared denominator. Original map and operand guards remain owned.
When a certified incident point's displacement reduces to exact constants in a
represented normal frame, the existing rational half-chart inverse consumes
those displacements directly. Signed radii, traversal, diameter endpoints and
complementary-half ownership keep their established meaning. This is not an
algorithm for every independent selected angular field.

A reflected oblique-frame witness also reproduces loss of a compact rational
unit direction during native replay: geometry, metadata and viewBox agree, while
one display coordinate changes after reconstruction through an equal radical
expression. Source/cold/warm probes distinguish this from query mutation. The
existing checked unit-direction record is now omitted only when the ordinary
chord owner reconstructs identical scalar definitions. Readers retain validated
incoming components even when another vector is equal in value. Exact length,
parallelism and orientation predicates still establish validity; byte identity
only decides whether an encoding can omit a definition. No new wire tag or
format version is introduced.

Seven maintained witnesses cover the original selected center without independent
coordinates; exact oblique dot products in both operand orders; midpoint location
and evaluation followed by subdivision, reversal and another native archive;
both signed radii and traversal directions, diameter endpoints, quarter points,
excluded halves and `2^-80` separation; negative denominator maps and original
zero-pole rejection; algebraic similarities and reflected complete SVG replay;
and actually reached zero work budgets followed by successful 512-refinement,
zero-promotion retries. Strict/approximate/strict requests remain Certified when
these exact proofs suffice. Exact geometry and deterministic serialization are
separate assertions. The original external positive program succeeds unchanged,
and the earlier replay corpus remains intact.

All 18 final groups pass: 2,839 Hypercurve tests across 92 suites with the same
34 existing ignored cases, 64 affected root tests across 11 suites, 3,012 tests
across six dependent packages, strict MSRV Clippy for all targets/features of
Hypercurve/CSGRS/Hyperbrep, builds without optional features, denied-warning API
docs and fuzz Clippy, formatting, 16 matrix guards, 188 capability witnesses,
typos, repository budget and diff checks. Raw evidence is `docs/evidence/2026-10-27-hypercurve-closure-fiber-point-order`,
SHA-256 `6f36bec9d2a26a7b7830fdd268ede65c1260e6bfd538218d3f818efe7c43f08a`. The qualification ran on a frozen complete source snapshot
while the preceding increment completed its independent checks. Afterwards,
reparenting imported only the three parent receipts and proved all other source
bytes unchanged. Both the full qualified patch and the final parent-relative
patch are retained; receipt checks follow the final ledger edits.

A host filesystem quota interrupted one Hypercircuit command and its report.
The truncated attempt is retained without inferring success. After verified
storage recovery, the complete command and all remaining groups ran on unchanged
source; the first nine complete source-attributed records remain intact.

Original failures remain available, including the initial harness search-path
error, the distinct angular-inversion blocker after incidence was fixed, and
the reflected display assertion. At the close of this increment, general
independent fields, nonconstant angular inversion, other generated circle
frames, repeated-offset chart transport and filled-region native archives were
open. The following increment covers selected nonconstant angular points.
Counted refinements/promotions do not bound total arithmetic, coefficient
growth, expression size, heap use or cancellation. A finite corpus does not prove universal closure or performance.
Full repository pre-push qualification and published-package delivery remain
pending for these bytes.

**Selected circle-point angular authority increment (2026-10-27).** A fresh
unchanged-source build of the preceding common-field increment `98ec9e8994`
proves the independent unit-circle identity at `u=beta`, but its positive point
location returns `Blocked(Unsupported)`. The original program and all subsequent
split, reversal and replay assertions remain intact. Hypercurve's selected-circle
parameter and shared point-field owners implement this extension under P15,
P18–P20, P26, P27 and P29.

The parameter retains the exact incident point, its selected circle and both
radial-coordinate forms in a common field. Circle incidence and signed half
selection precede publication; diameter endpoints retain canonical ownership.
Exact linear signs order represented chart cuts, while the monotone normal
coordinate orders two points on one half. Similarities transport the shared
radial forms and original point. Native version 4 reuses its checked incident
point record and reconstructs the authority from defining relations; no new
wire tag, independent angular root or coordinate materialization is introduced.
Inherited qualification remains explicit. An earlier one-projection prototype
regressed an existing circular-fillet replay; its unchanged test is retained,
and requiring both radial coordinates resolves that failure.

Five new public witnesses and two private policy/validation tests cover the
original selected point; independent equal definitions and `2^-80` close cuts;
restriction, splitting and reversal; both signed radii and turns; excluded halves
and nearby off-support points; algebraic similarities and reflection; fresh-process
replay before another split; invalid incidence and half selection; reached zero
work limits and larger retries; and Certified strict/approximate/strict requests
when strict evidence suffices. Exact geometry and complete archive determinism
are checked separately. The close-cut fixture completes within 300 seconds, but
ordinary coordinate equality and projection remain measured cost frontiers.

All 18 final groups pass: 2,846 Hypercurve tests in 92 suites with 34 existing
ignored cases, 64 affected root tests in 11 suites, 3,012 tests across six dependent
packages, strict MSRV Clippy across all Hypercurve/CSGRS/Hyperbrep targets/features,
core builds, denied-warning API docs and fuzz Clippy, formatting, 16 matrix guards,
193 capability fixtures, typos, repository budget and diff checks. Evidence is
`docs/evidence/2026-10-27-hypercurve-closure-selected-circle-points`, SHA-256 `51d30ce5818c61dfe18aee1f16cd950e00e5115f7b91cd79bac20adbc2156b68`. Complete before/after source snapshots are identical;
after qualification, only the three parent receipts are imported and all other
bytes are proved unchanged. Both full and parent-relative patches are retained.

The original failed prototypes and interrupted host-quota attempts remain in the
archive. A missing test-harness dependency is corrected without adding a package
or weakening its fresh-process assertions. Interrupted checks are rerun on the
same source after verified storage recovery. A later execution-session interruption
preserves six completed groups and the partial downstream log; the interrupted
command and remaining checks resume on the identical source, with fresh recorded
exit statuses. At this revision, public selected-circle derivatives and
filled-region admission of a closed correlated-center circle both returned
`Blocked(Unsupported)`. The differential increment below subsequently
qualified the derivative probe. The maintained
`selected_circle_cuts_enter_region_and_repeated_round_offsets` witness now
admits the replayed circle and checks the resulting set through both offsets.
General fields and frames still require separate qualification. Instrumented refinement limits do not bound total work, growth,
heap use or cancellation. Full pre-push qualification and package delivery remain
pending; this finite corpus does not establish universal closure or a speedup.

**Selected circle differential increment (2026-10-27).** A fresh build of the
preceding selected-point source `ec61084ab8` reproduces a positive exact
first-derivative magnitude assertion as `Blocked(Unsupported)`, while its point,
split and replay control passes. Hypercurve's rational derivative recurrence,
selected-circle chart and shared point-image owners resolve this witness under
P15, P18–P20, P25 and P29. The unchanged independent magnitude assertion passes.

The existing rational Leibniz recurrence now shares its field-mapping boundary.
Original chart polynomials are differentiated before selected-field reduction.
A represented circle frame supplies a center-free rational chart; its retained
incident point supplies both radial forms and a guarded rational angular inverse.
The center stays constant even when its coordinates and the queried angle share
a selected base root. Exact joint vector images preserve magnitude, source-chart
restriction/reversal semantics, original denominator guards and inherited frame
qualification. One shared guarded angular point feeds all derivative maps,
retaining the map chain without expanding its inverse into every derivative.
Existing point definitions and native graph records consume these images; no new public carrier, independent angular root or wire tag is required.

Twelve public witnesses and one private policy test cover exact first magnitude,
three higher orders from an independent complex formula, eight orders at chart
endpoints/midpoint with signed radii/turns, invalid domains, zero order, retained
restriction/reversal, algebraic similarities, checked point definitions, and a
derivative image consumed by a line whose fresh-process native replay precedes
another exact split. Frame qualification survives center cancellation. An
oversized-output positive witness first reproduces a capacity panic; shared
checked count/allocation guards now return a typed implementation blocker.

Initial budget-test assumptions were incorrect: the retained derivative and
its exact vector comparison complete with zero charged work. Both successes
are now required, while the complete incidence-to-derivative-to-comparison chain
reaches the actual zero limit and succeeds on repeated larger retries. Original
failed assertions remain archived. No artificial charge, weaker geometric
expectation, or false exhaustion was introduced. Instrumented counters do not
bound all rational arithmetic, expression growth, heap use or cancellation.

Two bounds witnesses preserve the original rational denominator guards when the
initial isolator crosses a pole. Exact endpoint comparisons validate the retained
enclosure. Curve and path caches retain only a successful strict enclosure, so an
actually exhausted ZERO attempt can retry with a larger budget and a later warm
ZERO query reuses the exact result. The cache holds one entry per immutable owner;
this is not a heap-byte or total-work bound. Original failed bounds, cached-error
and compiler attempts, plus the interrupted prototype6 capture, remain archived.

The original cold replay also exposed avoidable scalar-image reconstruction in
cardinal coordinate ordering. A 607-second externally stopped attempt, its exact
native SVG and read-only stacks are retained; no completion is inferred from it.
The coordinate-order owner now reuses the existing common-field linear proof.
Both independently mapped equal points and signed `2^-80` differences are tested
with ZERO counters, including public affine-form equality. The original replay
fixture retains its 300-second envelope.
A broader review reproduces recursive source alignment for distinct selected
fibers. The shortcut now consumes maps/wrappers before comparing unmapped sources
through their retained scalar selections. Both original failing polynomial-point
targets and a minimized same-beta/distinct-fifth-root case remain in the corpus.

All 18 final groups pass: 2,859 Hypercurve tests in 92 suites with 34 existing
ignored cases, 64 affected root tests in 11 suites, 3,012 tests across six consumer
packages, strict MSRV Clippy across all Hypercurve/CSGRS/Hyperbrep targets/features,
core builds, denied-warning API docs and fuzz Clippy, format, 16 matrix guards,
205 capability fixtures, typos, repository budget and diff checks. Evidence is
`docs/evidence/2026-10-27-hypercurve-closure-circle-differentials`, SHA-256 `551fcaa43f070caa54efa25e4591460d6d6fc27e94d1950edbb3a81be3618567`. Final source snapshots match; importing only the
three parent receipts preserves every other qualified byte. Full and final
parent-relative patches, original programs and all failed attempts are retained.

The differential corpus uses represented circle frames with scalar cuts or
cuts selected in a shared polynomial-point field. The results for this
revision precede the region, offset and corner-edit witnesses below.
Other fields and frames require their own derivative qualification. This finite corpus is not universal closure, a total resource bound
or a speedup claim. Full pre-push and package delivery remain pending.

**Retained rational point-image increment (2026-10-27).** The preceding
source `b807a8352f` passes scalar-query and original-pole controls but rejects
an exact native selected-point map as `Blocked(Unsupported)`. The unchanged
positive witness now completes its map, checked replay and inverse map. The
owners are Hypercurve point images, selected-parameter predicates, rational
query pullbacks and native replay under P15, P18–P20, P26 and P29.

Each shared immutable image retains its original selected source and rational
map, including the original denominator. Queries reuse the existing common
field and homogeneous projective machinery. Native predicates use retained
chart polynomials before optional coordinate materialization. Original poles
remain invalid even when cancellation is possible. Existing native point graph
records preserve these dependencies; no new public type or wire version is
required. Qualification survives identity and constant queries, and native
replay remains strict inside a provisional scope. Actual work exhaustion is
reported before a point is published.

The eight public cases in this increment use an independent rational Bernstein unit-circle point,
its defining equation and an exact rational inverse. They cover repeated maps,
negative denominators, nearby distinct points, bounds, similarities, original
and downstream removable poles, and a generated line whose fresh-process
native replay precedes another exact midpoint split and rational map. Original
positive no-projection and inner-publication budget failures remain in the
corpus, with actual reached counters and larger retries. Three private policy
cases preserve qualification. A request for approximate policy alone does not
weaken certified evidence.

All 18 final groups pass: 2,870 Hypercurve tests in 93 suites with 34 existing ignored
cases, 64 affected root tests in 11 suites, 3,012 tests across six consumer packages,
strict MSRV all-target/all-feature Clippy, core builds, denied-warning docs and
fuzz Clippy, formatting, 16 matrix guards, 213 capability fixtures, typos, repository
budget and diff checks. Evidence `docs/evidence/2026-10-27-hypercurve-closure-rational-point-images` has SHA-256 `79bf8acccb4cf36a8782e5288fa411c360f85b4d2c65a7d2777e5aead3a88c01`. Final source
snapshots match; importing only the three parent receipts changes no other
qualified byte. Original programs, compile failures, resource observations and
policy regressions remain archived.

The finer resource probe distinguishes construction, which already used no
coordinate promotions, from the later comparison that requested one. The
original failed constructor also returned inner success after reaching a ZERO
refinement limit; the outer scope correctly reported exhaustion. Neither is
counted as completed geometry. These are instrumented refinement/promotion
limits, not bounds on total arithmetic, expression growth, heap or cancellation.
Other fields, arbitrary algebraic region/operation closure and published package
delivery remain open. Full pre-push qualification is pending for this increment.

**Selected circle regions increment (2026-10-28).** The owning layer is Hypercurve common point-field predicates, retained line representatives, circle endpoint contacts, minor-arc and line winding, and the existing CurveRegion2 arrangement,
under P12, P15 and P17–P20, with native adapter obligations under P26.
The measured domain includes the named degree-seven/five joint-field circle centers, represented unit frames, exact angular restrictions, retained generated lines, holes and disconnected components.

Point-backed circle rays share native minor-arc crossing and endpoint ownership. Common-field determinants and transverse-coordinate line representatives preserve coordinate correlation and original guards. Two distinct endpoints on a nonzero circle exhaust its line contacts; selected halves and transverse signs are still checked. The existing arrangement consumes these relations for material, hole and Boolean fragment classification. Candidate ray searches suppress approximate terminals while seeking an exact answer. Native independent-field contact and endpoint-winding proofs retain priority.

Eight added public fixtures cover the unchanged split/complement/native path replay, region admission, +1/4 then -1/4 round offsets and exact XOR chain; winding multiplicity and cancellation; reversal; holes; disconnected circles; a semicircle/diameter boundary; complete endpoint contacts; complementary and reversed secants; and strict/approximate-requested/strict certainty. Independent point and radius identities supplement topology and set identities.

All 18 fresh local qualification groups pass: 2,878 Hypercurve
cases in 93 suites, 34 existing ignored cases; 64
root adapter cases in 11 suites; 3,012 cases across six
consumer packages; strict MSRV all-target/all-feature and fuzz Clippy, core
builds, denied-warning docs, formatting, 16 matrix guards, 221
capability fixtures, typos, repository budget and diff checks. Both unchanged
native oblique fillet and composite chord-role regressions pass. Record
`docs/evidence/2026-10-28-hypercurve-closure-selected-circle-regions` has SHA-256 `fc6fe4b2838bd73c3b30eee19c1da57af1c2fabf612c29e8f8e1d71e5c225bc8`.
Every non-receipt byte matches the freshly qualified snapshot. A host restart
removed earlier temporary runs; recovery provenance and the fresh runs are
archived, and lost attempts are not credited. The interrupted nested-workspace
attempt is retained, followed by a complete rerun outside the outer workspace.

This increment demonstrated exact path replay before region admission. The following region replay increment covers fresh-process filled-region replay, and the circle line contacts increment covers erosion of the unit disk by two. General independent circle/line fields and arbitrary algebraic regions remain open. Shared refinement counters, external timeouts and process peak
RSS do not establish total-work, expression-growth, retained-memory or
cancellation bounds. No comparative performance or universal closure claim is
made. Full pre-push validation and delivery remain pending for this increment.

**Region replay increment (2026-10-28).** The owning layer is Hypercurve native SVG graph interchange, CurveRegion2 regularization-policy replay, and the CSGRS SVG adapter,
under P12, P15 and P17–P20, with native adapter obligations under P26.
This increment covers finite exact boundary graphs admitted by the existing native path graph format, including joint-field selected circles, holes, islands, disconnected components, canonical empty regions and supported SVG transforms.

Native v5 stores multiple path roots in one checked definition graph, preserving shared source, selected-root and fiber identities. Every definition, including unused definitions, is validated; typed prior references, selectors, denominator guards, closed boundaries, and trailing bytes are checked. Filled export obtains exact regularized boundary paths from CurveRegion2. Display path data remains a separate projection. Import uses the existing arrangement, fill semantics and transform handling. Retained regularized topology is revalidated under the requested policy before cached or empty shortcuts, because retained boundaries cannot reprove removed topology.

Two additional point-composition fixtures, eight native region fixtures and one root-adapter fixture cover fresh-process annulus replay and further offsets; holes, islands and disconnected components; coarse/fine/coarse display with exact semantic equality; altered display data; malformed graph references and selectors; byte/depth limits and retry; reflection; legacy formats; canonical empty graphs; and strict/approximate/strict topology qualification.

All 18 fresh local qualification groups pass: 2,888 Hypercurve
cases in 94 suites, 34 existing ignored cases; 65
root adapter cases in 12 suites; 3,012 cases across six
consumer packages; strict MSRV all-target/all-feature and fuzz Clippy, core
builds, denied-warning docs, formatting, 16 matrix guards, 231
capability fixtures, typos, repository budget and diff checks. Both unchanged
native oblique fillet and composite chord-role regressions pass. Record
`docs/evidence/2026-10-28-hypercurve-closure-region-replay` has SHA-256 `2890052379c7cb1997e3c1e57174c0101cde7f1e8fe4a6315a788a4f7e37917e`.
Every non-receipt byte matches the freshly qualified snapshot. A host restart
removed earlier temporary runs; recovery provenance and the fresh runs are
archived, and lost attempts are not credited. The interrupted nested-workspace
attempt is retained, followed by a complete rerun outside the outer workspace.

At this historical revision, zero-root native graphs represented canonical empty regions while whole empty-document export still refused finite bounds. The Empty native replay increment below resolved that limitation. Byte and depth limits are not total-work or memory bounds. Large erosion remains the following contact increment; general algebraic interchange and package delivery are not claimed. Shared refinement counters, external timeouts and process peak
RSS do not establish total-work, expression-growth, retained-memory or
cancellation bounds. No comparative performance or universal closure claim is
made. Full pre-push validation and delivery remain pending for this increment.

**Circle line contacts increment (2026-10-28).** The owning layer is Hypercurve common point-field rational queries, circle/chord incidence, chord orientation and overlap, and point equality using retained two-support evidence,
under P12, P15 and P17–P20, with native adapter obligations under P26.
The fixtures cover selected circles with represented unit frames and signed radius, joint-field centers and chord endpoints, known incident endpoints, finite/reversed/partial chord domains, and the named repeated-offset region chains.

For an incident endpoint A, circle center C and nonzero chord direction D, the other supporting-line root, counted with multiplicity, is A - 2((A-C) dot D)D/(D dot D). The common field retains the norm guard in the original rational map. A zero dot product proves tangency; candidate residuals, selected halves, finite domains, parameters and transverse signs are still checked. Shared-field orientation proves line coincidence or separation without separating coordinates. Two-support intersection evidence is consulted before generic point equality. Actual budget exhaustion propagates and does not poison retry.

Eight additional public fixtures preserve the full concentric Boolean, radius-one erosion-by-two, canonical empty, further offset and union chain. They also exercise signed and reversed radii, finite clipping and tangency, independent oblique contacts, nonconstant retained fibers, selected halves, splitting and native replay, partial and reversed line overlaps, 2^-80 distinct parallels, transverse contacts in both identity orders, zero-budget retry and policy transitions.

All 18 fresh local qualification groups pass: 2,896 Hypercurve
cases in 94 suites, 34 existing ignored cases; 65
root adapter cases in 12 suites; 3,012 cases across six
consumer packages; strict MSRV all-target/all-feature and fuzz Clippy, core
builds, denied-warning docs, formatting, 16 matrix guards, 239
capability fixtures, typos, repository budget and diff checks. Both unchanged
native oblique fillet and composite chord-role regressions pass. Record
`docs/evidence/2026-10-28-hypercurve-closure-circle-line-contacts` has SHA-256 `4f5b200100277b66bf2680c5c6992fa9966c7172f005142e9a8390a5de762ea5`.
Every non-receipt byte matches the freshly qualified snapshot. A host restart
removed earlier temporary runs; recovery provenance and the fresh runs are
archived, and lost attempts are not credited. The interrupted nested-workspace
attempt is retained, followed by a complete rerun outside the outer workspace.

At this revision the corner probes exposed a generated diameter setback identity blocker and an unsupported explicitly constrained selected-circle fillet. The following selected circle corners increment qualified both programs. General independent circle/line fields, arbitrary algebraic operation closure and complete resource bounds remain open. Shared refinement counters, external timeouts and process peak
RSS do not establish total-work, expression-growth, retained-memory or
cancellation bounds. No comparative performance or universal closure claim is
made. Full pre-push validation and delivery remain pending for this increment.

**Selected circle corners increment (2026-10-28).** The owning layer is Hypercurve common point fields, selected-circle incidence and endpoint transport, corner reconstruction, arrangement side rays, finite projection and native circle definitions,
under P12, P15 and P17–P20, with native adapter obligations under P26.
The fixtures cover the named jointly selected degree-seven/five circle centers, represented metric frames, signed radii, translated support contacts, finite and reversed overlaps, and diameter-corner edits with explicit algebraic constraints.

Common-field relations retain exact translated circle/circle and nonincident circle/line contacts, original radius equations, finite domains and tangent signs. Derived-point query views preserve coordinate guards and source identity. Coincident supports reuse the existing angular correspondence authority; overlap endpoints replay through their original point definitions. Mapped cuts use the fragment endpoint authority after concentric offsets. A finite set of distinct side rays in the certified normal half-plane avoids endpoint-collinear candidates without guessing winding. Exact point translations retain consumed policy and inherited barriers. Projection reuses only vertices whose exact connectivity is validated, while native definitions remain authoritative.

The unchanged chamfer and constrained fillet programs now complete construction, independent contact checks, boundary reconstruction, path and filled-region replay, round dilation/contraction and semantic XOR. Twelve additional public fixtures cover exact roots, tangency, finite clipping, 2^-80 gaps, selected halves, reversal, partial overlap restriction/replay, fresh-process contact replay, policy transitions and resource retry. Three unit regressions cover mapped cut rays and retained policy dependencies. A CSGRS adapter fixture constructs a fillet from a compact exact seed, reloads its filled result and consumes further offsets.

All 18 fresh local qualification groups pass: 2,911 Hypercurve
cases in 94 suites, 34 existing ignored cases; 66
root adapter cases in 12 suites; 3,012 cases across six
consumer packages; strict MSRV all-target/all-feature and fuzz Clippy, core
builds, denied-warning docs, formatting, 16 matrix guards, 251
capability fixtures, typos, repository budget and diff checks. The unchanged
native oblique fillet, composite chord-role, collapsed selected-circle and
affine-chord regressions pass. Record
`docs/evidence/2026-10-28-hypercurve-closure-selected-circle-corners` has SHA-256 `d39113527e8a6013bce19c9ada17faefc0be34fd2a8bd8e5adaeb85168b904b9`.
Every non-receipt byte matches the freshly qualified snapshot. Original
failures, subsequent diagnostic attempts and fixture corrections are archived.
The initial attempt omitted the ignored SVG seed from source attribution and
is not credited; the fresh complete attempt includes every final input.
The third attempt exposed a native collapsed-circle regression and was
interrupted without claiming resource exhaustion. Native coordinate-order
dispatch now retains priority unless wrappers retain joint-field dependencies.
The unchanged regression took 29.96 seconds in the final focused run. This is not a comparative benchmark.
The fourth attempt exposed an affine-chord dispatch regression. The join now
reuses its original chord frame instead of constructing a replacement direction
chord; the original dispatch and geometric assertions pass unchanged.

A separate source-attributed whole-chain probe exhausted the configured zero
and 65,536 refinement limits, then completed two retries using 278,432 root
refinement units and zero promotions each under limits of 4,194,304 and 4,096.
Strict, approximate-requested and strict erosion/replay/XOR chains were certified.
The archived probe includes the initial insufficient-budget attempt; exhaustion
is distinct from completed geometry.

Six fresh probes on this source still fail whole empty-document export or inherited empty-topology replay/projection. These historical failures were resolved by the following Empty native replay increment. Their source-attributed programs are archived as a separate follow-on frontier. This is a bounded completion envelope for the named shared-field circles and corner chains. General independent coefficient fields, nonrepresented circle frames, arbitrary algebraic curve operations, complete cancellation and total arithmetic/memory bounds remain open. Shared refinement counters, external timeouts and process peak
RSS do not establish total-work, expression-growth, retained-memory or
cancellation bounds. No comparative performance or universal closure claim is
made. Full pre-push validation and delivery remain pending for this increment.

**Empty native replay increment (2026-10-28).** The owning layer is CurveRegion2 normalization publication and replay, Boolean identity dependencies, affine transforms, finite projection and strict native SVG export,
under P12 and P17–P20, with native adapter obligations under P26.
The measured domain is Canonical and generated exact empty regions, supported finite strokes, and existing symbolic approximation-dependent empty topology; exact empty results remain valid subsequent operands.

Empty arrangement publication retains actual consumed policy before removing the last boundary. Consumers validate and observe that retained topology before shortcuts. Boolean identities validate both operands and retain dependencies on each returned normalized carrier; affine identities validate the same receipt. Exact unchanged policies preserve shared storage. A changed dependency keeps boundary definitions, incidence and ownership while isolating policy caches. Whole empty SVG documents reuse the existing zero-root version-five graph and an explicit unit display viewport; the viewport adds no geometry. Both public finite profile projection APIs and CSGRS use these owning checks.

The maintained cold-replay fixture now checks the transmitted version-five graph
before importing it. A plain empty SVG also imports as empty and has a separate
negative control for the native-graph witness. The zero-instrumented-work probe
below also runs as an ordinary Hypercurve regression.

Ten added Hypercurve fixtures and one CSGRS fixture cover canonical and generated empty export, independent zero graph cardinalities, changed display data, deterministic and fresh-process replay, all four subsequent Booleans, offsets, identity/translation/reflection/shear, both projection APIs and invalid options. Qualified empty input is exercised in both operand orders and batched Booleans, with each returned region reconsumed separately under strict and approximate policies. An existing positive-height symbolic collapse regression now also checks returned-object replay; its independent exact positive-height assertion is preserved.

All 18 local qualification groups pass: 2,921 Hypercurve
cases in 94 suites, 34 existing ignored cases; 67
root adapter cases in 12 suites; 3,012 cases across six
consumer packages; strict MSRV all-target/all-feature and fuzz Clippy, core
builds, denied-warning docs, formatting, 16 matrix guards, 261
capability fixtures, typos, repository budget and diff checks. The 15 focused
groups also pass, including the unchanged native regressions and strengthened
positive-height collapse test. Record docs/evidence/2026-10-28-hypercurve-closure-empty-native-replay has SHA-256 6b577979c9cbf9bbcc76d32a9fccc5622233d308c790a98788c8ef970478c346.
Every non-receipt byte matches the freshly qualified snapshot. The completed
corner parent is retained by commit; synchronizing its three receipts did not
change implementation or acceptance bytes. Original failing probes and every
subsequent attempt are archived, with outcomes kept distinct.

A separate source-attributed canonical empty offset/affine/projection/native
replay/Boolean chain completes under WorkBudget::ZERO, recording zero root
refinements and zero promotions under strict, approximate-requested and strict
policies. Each result remains certified. This measures those instrumented units;
it does not establish a total computational or memory bound. Existing extension
byte/depth limits, invalid-option checks and later retries remain exercised.

Fresh probes on this qualified source still reproduce inherited-qualification loss in membership, area, role/profile, native-view, side/fact and bounds queries, and similarity native lowering. Those seven failing probes and the passing material-component control are archived as an explicit follow-on frontier; this increment does not claim to fix them. Two older CSGRS receipt-composition fixtures also still expect strict boundary readback after approximate construction. Their failures reproduce on both the committed corner parent after an owned-package rebuild and this candidate. Their explicit certainty migration belongs to the following query increment; the 67-case downstream subset here is not a claim that the complete CSGRS suite passes. The measured domain does not establish arbitrary algebraic operation closure or universal symbolic decisions. Complete total-work, expression/coefficient growth, retained-memory and cancellation bounds remain open. Shared refinement counters, external timeouts and process peak
RSS do not establish total-work, expression-growth, retained-memory or
cancellation bounds. No comparative performance or universal closure claim is
made. Full pre-push validation and delivery remain pending for this increment.

**Qualified region queries increment (2026-10-28).** The owning layer is CurveRegion2 geometric queries, policy-aware native contour caching and native similarity lowering,
under P9, P12, P14 and P19.
The measured domain is Canonical exact empty and rational-square regions, plus existing symbolic approximate normalization and its empty or nonempty Boolean successors. Structural collection accessors remain structural observations.

A shared owning-layer validator checks and observes the retained normalization policy before geometric queries interpret empty boundaries or reuse cached facts. Membership, signed and filled area, roles and profiles, filled sides, native facts and contours, and bounds share this requirement. The native cache keeps an internal strict policy barrier as typed uncertainty so an authorized approximate request can continue without promoting the result. Native similarity lowering also attaches the consumed dependency to its returned region. Requesting approximation alone leaves exact controls certified.

Ten public integration fixtures preserve the eight original probes and add exact empty/square controls and a qualified nonempty union. The independent positive-height cap has source area 2h/3>0 and interior point (1,h/4), although approximate normalization retained no boundary. Its disjoint square union has intended area 4+2h/3. Repeated queries, strict/approximate/strict cache transitions, bounds, native views, similarity output and separately consumed material components preserve their qualification; exact operands remain unchanged.

All 19 local qualification groups pass: 2,931 Hypercurve
cases in 95 suites, 34 existing ignored cases; 67
root adapter cases in 12 suites; 3,012 cases across six
consumer packages; strict MSRV all-target/all-feature and fuzz Clippy, core
builds, denied-warning docs, formatting, 16 matrix guards, 271
capability fixtures, typos, repository budget and diff checks. All 24 focused
groups pass, including ten query fixtures, unchanged exact parent regressions,
and seven documented readback migrations. Those seven preserve the original
geometry expectations while requiring inherited approximation receipts;
strict readback rejects the unproved source claim before and after warming.
The complete CSGRS suite also passes, including migrated receipt-composition
consumers whose explicit boundary-adoption control has a separate source claim.
Record docs/evidence/2026-10-28-hypercurve-closure-qualified-region-queries has SHA-256 e53da03d4e3a828d095c5531aa534edf10504c0446e94343f5c74086c3c6256c. Every non-receipt byte matches the final
qualified snapshot. The completed empty-replay parent is retained by commit;
only its three admission receipts were synchronized afterward.

A separate source-attributed zero-budget probe records zero root refinements
and promotions for exact and qualified query controls under strict,
approximate-requested and strict policies. Exact controls stay certified;
qualified inputs keep typed strict blockers or authorized consumed certainty.
This is instrumentation of those units, not a total computational bound.
Original failures and all incomplete or rejected attempts remain archived.

A fresh CSGRS public probe still returns Certified false for qualified empty membership because its adapter bypasses the native query. Its bounds control already preserves the receipt. This reproduced wrapper gap is archived as a separate follow-on increment; no end-to-end adapter completion is claimed here. These fixtures qualify the named query and receipt paths, not arbitrary algebraic operation closure or universal symbolic decisions. General coefficient fields, all representation/degeneracy combinations, complete total-work and coefficient/expression growth accounting, retained-memory bounds, cooperative cancellation and package delivery remain open. Shared refinement counters, external timeouts and process peak
RSS do not establish total-work, expression-growth, retained-memory or
cancellation bounds. No comparative performance or universal closure claim is
made. Full pre-push validation and delivery remain pending for this increment.

**Qualified region adapters increment (2026-10-28).** The owning layer is CSGRS native region membership adapter, delegating to CurveRegion2,
under P9, P19, P25 and P30. The measured domain is Canonical and generated exact empty regions, exact square controls, and qualified empty/nonempty descendants of the independently positive-height symbolic cap.

The adapter removes its is_empty shortcut and always consumes the owning Hypercurve membership query through GeometryDecisions. Native strict blockers and Approximate512Consumed receipts survive the wrapper; a returned empty boundary alone cannot certify that the original source had no interior. No geometry algorithm is duplicated in the adapter.

Three public Rust fixtures exercise strict/approximate/strict membership and bounds on exact and qualified empty/nonempty inputs, the strict convenience API, typed Predicate blockers, Boolean descendants and exact operand nonmutation. A separately proven positive source height and interior point prevent using collapsed topology as an exact oracle. Real Node binding controls also consume canonical empty and square-minus-itself results through strict and contextual membership and bounds. Those JavaScript additions exercise exact empty controls; the symbolic inherited-qualification witness is Rust-only.

All 13 local qualification groups and two focused groups pass. The complete
CSGRS all-feature release run has 691 passing cases in
76 suites, with 7 existing ignored
cases. Three new adapter fixtures also pass with only the curve feature.
Hyperdrc, Hypercircuit and the FFI crate contribute 2,037 passing
cases. Strict MSRV and WASM Clippy, denied-warning docs, formatting, typos,
repository budget and diff checks pass. Actual generated Node bindings run
five JavaScript programs; TypeScript declarations are checked and three typed
programs are compiled and executed by the repository's binding script.

Record docs/evidence/2026-10-28-hypercurve-closure-qualified-region-adapters has SHA-256 1a421bfa417a475db8cbdb9fd72a13751c2863685b63255386603d9a1489ae75. All non-receipt bytes match the qualified
source. The completed query parent is retained by commit; its full kernel and
consumer qualification is separate evidence. Only the four intended adapter
paths differ from that parent before synchronizing the three receipts.

This closes the reproduced CSGRS membership shortcut, not arbitrary algebraic operation closure or all ABI provenance surfaces. The adapter inherits the parent kernel support envelope and resource limits. Total work, coefficient/expression growth, retained-memory bounds, cooperative cancellation and full package delivery remain open. Full pre-push validation and publication remain pending.

**Retained-field polynomial substitution increment (2026-10-28).**
Hypersolve owns this arithmetic extension under P1, P7, P18 and P19.
`compose_bivariate_homogeneous_polynomial` homogenizes each
term `c x^i y^j` to `c X(t)^i Y(t)^j W(t)^(d-i-j)` in the selected recursive
field. Where `W(t)` is nonzero the sum equals `W(t)^d P(X(t)/W(t), Y(t)/W(t))`.
A zero weight still gives the polynomial's homogeneous value. The domain is
finite bivariate equations with supported exact `Real` coefficients and nonempty coordinate polynomials at a sufficient degree.
The implementation uses existing field arithmetic, retains denominator factors
and rejects incompatible fields or invalid degrees. It creates no independent
coordinate roots, cancels no guards and selects no geometric branch.

Five independent witnesses pass: explicit cubic-center circle coefficients,
degree-37 binomial coefficients, denominator and invalid-input controls,
consumption by the exact ordered-field root isolator, and a nested radical
identity. The first three witnesses reproduced the missing API on parent
`6d3630028c7f7a5eb9aeb2b1ec74119269d1b31b` before implementation. The final 13-group qualification passes:
Hypersolve all-feature/all-target release tests (1,240
passes, 0 ignored), minimal release tests
(1,237 passes,
0 ignored), affected Hypercurve consumers
(160 passes) and CSGRS consumers
(13 passes), strict MSRV Clippy for the
solver and curve crates, denied-warning docs, the four-iteration allocation
lifetime profile, formatting, typos, repository budget and diff checks.

The archived record `docs/evidence/2026-10-28-hypercurve-closure-polynomial-substitution` has SHA-256 `99744a5cbe56cd5f10eb2657d6a7cc46abacaeed0f81b079bba79e01785b69a1`. Source attribution,
commands, logs and prior failures are retained; all non-receipt bytes match
the final qualified snapshot. These are local arithmetic and consumer results,
not a shipped package or geometric chamfer completion claim. No new bound on
total work, coefficient growth, expression size, memory or cancellation is
established; external time and RSS measurements are not such bounds.

The preserved geometric frontier has six `Unsupported` offset/chamfer/fillet
cases on admitted parabola and elliptic caps, plus a chamfer blocker at the
Boolean-generated elliptic corner `y=1/2, x^3+3/4=0, x<0`. These outcomes are reproduced on this frozen source after qualification;
source and exact relation controls pass. General implicit distance contacts, correlated contact
points, branch/domain replay, trimming and downstream closure remain open.
Full pre-push verification for this changed implementation remains pending.

**Selected polynomial field increment (2026-10-28).**
Hypersolve owns this extension under P1, P7, P18, P19 and P20.
`SelectedPolynomialField` retains a finite chain of selected polynomial roots
over an admitted native recursive quadratic field. Strict Sturm counting
checks that each open interval contains exactly one distinct root and excludes
endpoint roots. Repeated, reducible and nonmonic equations remain supported.
Values retain their shared parent, original defining equation and positive
rational denominator proof; arithmetic reduces locally without global
inversion or independent coordinate projection.

Eight acceptance witnesses pass, including dependent degrees 3, 3 and 5
(`c^45=2`), a locally invertible denominator on a reducible equation, repeated
roots, invalid and ambiguous selectors, zero-budget refusal and successful
retry, independently factored root counts, and roots separated by `2^-160`.
The original elliptic corner contact is also constructed in one retained field:
`4a^3+3=0`, corner `(a,1/2)`, radius `1/64`. Its selected point satisfies
`y^2=1+x^3`, the original squared chord-distance equation and the retained
left/down side conditions. This proves the scalar contact construction only.
The missing APIs were reproduced on parent `d88ae9e028c7d2c3dc4061bc515ee917d34be65b` before implementation.

All 23 final qualification groups pass: full/all-target solver release tests
(1,248 passed,
0 ignored), minimal solver tests
(1,245 passed), full Hypercurve tests
(2,931 passed,
34 ignored), full CSGRS tests
(691 passed,
7 ignored), six downstream consumer suites,
strict MSRV Clippy, minimal core checks, denied-warning docs, solver and curve
fuzz-target lint, allocation lifetime profiling, the capability matrix and
hygiene. Existing ignored tests remain ignored; they are not completion evidence.

The archived record `docs/evidence/2026-10-28-hypercurve-closure-selected-polynomial-fields` has SHA-256 `6d899441a567c861c800cff052716fcdd7b26dbc7ef69c8b0b62ccb655815d46`. It retains baseline
failures, final source attribution, commands and logs. All non-receipt bytes
match the qualified source. One promotion unit admits a new extension proof;
this counter does not bound arithmetic work, coefficient growth, expression
size, memory or cancellation. No performance or universal closure claim follows.

On the October 28 qualification revision, offset, chamfer and fillet returned
`Unsupported` on both the parabola and elliptic caps. The chamfer at the
generated algebraic elliptic corner also returned `Unsupported`. All three
source controls passed. General independent-field joins, Hypercurve point/parameter integration,
trimming, reconstructed boundaries and exact native replay were still open at that
revision. The later [repeated chamfer qualification](#repeated-selected-polynomial-chamfer-2026-10-29)
exercises the generated chord in a second elliptic-path edit.
Full pre-push verification for this changed implementation remained pending.

**Selected polynomial field join increment (2026-10-28).**
Hypersolve owns these scalar embeddings under P1, P7, P18, P19 and P20.
`SelectedPolynomialField::joined_with` builds a common field for finite selected
polynomial towers over admitted recursive quadratic fields. It reuses native
source union and embeddings, then replays divergent polynomial equations over
their mapped parent values in the original singleton intervals. The retained
correspondences transport finite rational values and positive denominator
proofs. Ancestor joins reuse authority; independent allocations and different
polynomial presentations do not determine mathematical value equality.

Five new witnesses pass: dependent divergent generators (`b^3=a`, `c^5=a`,
`a^3=2`), rational quotients and a further selected extension; independently
selected equal roots and opposite branches; foreign native cubic/quadratic
roots with a retained positive radical; distinct roots separated by `2^-160`;
and zero-budget refusal, larger-budget retry and ancestor reuse without
approximate consumption. The eight preceding selected-field witnesses also
pass. The missing join API was reproduced before implementation on the exact
inherited producer snapshot. Alignment to committed parent `ebc9df9b09c201166ebdef714a48391d31e3fbbe` changed
only Git ancestry and the three admission receipt files; every qualified
non-receipt source byte is unchanged.

All 13 qualification groups pass: full/all-target Hypersolve release tests
(1,253 passed,
0 ignored), minimal tests
(1,250 passed), affected Hypercurve consumers
(160 passed), CSGRS consumers
(13 passed), strict MSRV lint for solver and
curve, denied-warning solver docs, allocation lifetime profiling and hygiene.
At that revision the geometry paths had yet to call the join API.
The parent separately qualified its shared root-sign changes across the full
downstream stack.

The evidence record `docs/evidence/2026-10-28-hypercurve-closure-selected-polynomial-joins` has SHA-256 `f6d1431299629a7604de444a7c4433db2d5faf3f886db8e45c75817bbe0890ff` and retains commands,
logs, source attribution, the missing-API witness and parent-alignment proof.
Each appended polynomial selection consumes the shared promotion entry; this
counter does not bound total arithmetic, coefficient growth, expression size,
memory or cancellation. Equal independent generators may retain separate
representations while exact predicates prove equality. No performance or
universal completeness claim is made.

Seven geometric operations returned `Unsupported` on the archived source,
with three exact source controls passing. Adding coordinate queries from
independently selected cubic-root points also returned `Unsupported` there,
while both source equations and zero-divisor rejection passed. The later
point and parameter increment integrates joins into the query path. Its
[current witnesses](tests/selected_polynomial_points.rs) check the two cubic
relations, their sum after replay, and the original zero-divisor guard.
Constructed contact carriers, trimming, arrangement and exact native replay
were outside the qualification of this join increment.
Full pre-push verification for this changed implementation remains pending.

**Selected polynomial enclosure increment (2026-10-28).**
Hypersolve owns exact scalar enclosure certificates under P1, P7, P18, P19
and P20. `SelectedPolynomialValue::enclosed` discovers dyadic bounds by strict
field comparisons. `SelectedPolynomialEnclosure::try_new` checks authored
closed bounds, and `refined` narrows a clone while retaining the original
value, root dependencies and finite-denominator evidence. Neither bounds nor
midpoints replace an authoritative coordinate or create an independent root.

Five witnesses passed on the qualified revision: rational endpoint certificates for dependent
`c^45=2`; rational-image and negative-value equations with exact zero; invalid
bounds and closed endpoints; separation of values `2^-160` apart; and budget
refusal, larger retry and zero-step certificate reuse without approximation.
The thirteen preceding field selection/join witnesses also passed. Missing APIs
were reproduced before implementation. Alignment to parent `4f018c062029149707d9b1a2023422c5d36e2b46` changed
only Git ancestry and three admission receipts; qualified implementation bytes
remain identical.

All 13 historical qualification groups passed, including full/all-target solver release
(1,258 passed,
0 ignored), minimal solver tests
(1,255 passed), affected Hypercurve consumers
(160 passed), CSGRS consumers
(13 passed), strict MSRV lint, denied-warning
docs, allocation lifetime profiling and hygiene. The archive `docs/evidence/2026-10-28-hypercurve-closure-selected-polynomial-bounds` has
SHA-256 `a0fe988c8ad9e07d71923244cc2ef91e9791f81100a283d1bf91f147f3047e83` and preserves commands, source attribution, baseline
failures, original witnesses and alignment evidence.

Every new bound comparison charges one shared `RootRefinement` unit. This is
an attempt count, not a total arithmetic, coefficient-growth, expression-size,
memory, time or cancellation bound. Checked singleton and zero-step reuse need
no new comparison. No performance or universal closure claim is made.

On the archived source, seven geometric operations and the independent cubic-root
point-query sum returned `Unsupported`, and their controls passed. At that
revision the geometric paths did not yet use the enclosure API, and the full
pre-push verification was still pending. Hypercurve
now retains the field enclosure in its [selected parameter query](src/selected_query_scalar.rs).
Its [finite projection test](src/finite_projection.rs) checks the projected
bounds against the exact query, including the reversed chart, and exercises
zero-budget refusal before retry. The scalar [enclosure tests](../hypersolve/tests/selected_polynomial_bounds.rs)
also check a midpoint-proved singleton under a zero-budget reuse.

**Selected polynomial graph replay increment (2026-10-28).**
Hypersolve owns shared scalar definitions and strict replay under P1, P4-P6,
P8 and P18-P20. SelectedPolynomialDefinition retains native selected roots,
positive radical extensions, polynomial relations and rational coordinates in
a flat graph. Iterative export deduplicates owned immutable storage within one
call. Replay validates every backward reference, root selection, radicand,
coefficient field and denominator, including unused records, before exposing
outputs. Serialized validity/count flags and live caches are not proof.

At the qualified revision, eight witnesses and their fresh-process child passed
alongside eighteen preceding field witnesses. They covered the dependent root
c^45=2, subsequent arithmetic, selection, joins, enclosures, all eight original
graph variants, both native radicals, repeated nonmonic relations and roots
separated by 2^-160. Other cases exercised invalid references, field ownership,
selectors, point witnesses, radicals, zero denominators, budget refusal and
retry, deterministic encoding and 1000 shared output aliases.
The original elliptic contact replays its curve equation, radius 1/64 and
left/down selection. Scalar JSON is a test-only adapter using Hyperreal's
validated exact interchange; this API does not prescribe a production format.

The archive records 14 passing qualification groups, including full/all-target
solver release (1,267 passed,
0 ignored), minimal solver tests
(1,264 passed), production minimal-core checking,
affected Hypercurve consumers (160 passed),
CSGRS consumers (13 passed), strict MSRV
lint, denied-warning docs, allocation profiling and hygiene. The archive
docs/evidence/2026-10-28-hypercurve-closure-selected-polynomial-replay has SHA-256 fb6e286a80355fe74b82833f708652cfdcdef185cb2394b1531693f7d1730316 and retains commands, source attribution,
baseline/compile failures and original witnesses. Alignment to 0ca183ed007f50a35921366df924cd5c18433682
changed Git ancestry and three receipts, preserving qualified implementation
bytes.

Graph limits count records. Native base/extension admissions and polynomial
selections charge the shared promotion counter. These are not total arithmetic,
coefficient-size, memory, time or cancellation bounds. No performance or
universal closure claim is made.

On the archived revision, seven geometric operations and the independent
cubic-root point-query sum returned `Unsupported`. Their controls passed.
Geometry consumers and full pre-push qualification were pending at the time.
The later [selected point fixtures](tests/selected_polynomial_points.rs)
exercise shared-field arithmetic and replay from the geometric point definition.
Hypersolve’s [scalar replay tests](../hypersolve/tests/selected_polynomial_replay.rs)
check 1,000 output references and recover the original elliptic corner from
the replayed point and displacement. The native parent requires a receipt
after the child reconstructs the field tower and selects a further root.

**Combined pre-push qualification (2026-10-27).** The source revision
`b1c011a070e61970fc7ee15a0c206b2f3b84e5f0` combines the qualified closure increments through
polynomial/rational sections with the unchanged-write voxel test correction.
The archive records 328 successful command groups on this revision, comprising 131 locally executable
workflow groups, 196 strict Clippy groups and the CI security audit. The full
Hypercurve suite, downstream consumers, feature combinations, documentation,
benchmarks, WASM/demo builds and both release/package checks are included.
All 13 address-sanitized fuzz campaigns passed with recorded mutation evidence.
Stable 1.99.1, MSRV 1.95.0 and nightly-2026-10-27 are recorded with the commands.
The sanitizer launch wrapper was interrupted, while its original workflow child
continued the unchanged campaigns. That child's actual OS exit status and every
full-budget campaign outcome are retained separately from the wrapper failure.

The complete inventory, original unsuccessful attempts, source attribution and
hosted-action review are in `docs/evidence/2026-10-26-hypercurve-closure-validation-expanded`,
SHA-256 `6e43b5a833fff1a7c2f6c99e21741693681f7d91b4440a7061699f54e8e25cc3`.
Each success is attributed to the named revision. The four archive exclusion
receipts are preserved, and all 350 archived records verify. This receipt changes
only three documentation files; every other tracked byte matches the qualified
revision. Formatting, typos, repository budget, diff and archive verification
are rerun after the receipt edit. Earlier statements that this combined code
still awaited pre-push qualification describe its incremental qualification
history and are superseded by this record.

Hosted configuration, uploads and deployment actions were inspected rather than
executed; local packaging does not establish publication or deployment. Timing
under concurrent load is not a performance claim. Later point-location,
polynomial-region, horizontal-boundary, algebraic-similarity and integration work
is excluded from this revision. The full exact-closure plan and the unsupported
capabilities in the matrix remain open.

**Replay publication pre-push qualification (2026-10-28).** The frozen
source `9d64f5dcab87ee79b5761a6db010d7e84e103b16` includes the qualified closure and native replay increments
through retained fiber-point order. The archive records 328 successful command groups on this revision, comprising 131 locally executable workflow groups, 196 strict Clippy
groups and the CI security audit. The full Hypercurve suite, downstream
consumers, feature combinations, documentation, benchmarks, WASM/demo builds
and both release/package checks are included. All 13 address-sanitized fuzz
campaigns passed with recorded mutation evidence. Stable 1.99.1, MSRV 1.95.0 and
nightly-2026-10-27 are recorded with the commands.

The complete inventory, source attribution, fresh unsuccessful attempts and
hosted-action review are in `docs/evidence/2026-10-28-hypercurve-closure-replay-publication-validation`, SHA-256 `da99dd32d0146a81c5e18080e73a3058aa4305338b7b40a45831ccd6b85ea446`. Each success is attributed to the named revision. A host restart removed the earlier
in-flight runs; all required commands were rerun after recovery. The first
recovered normal attempt exposed outer Cargo workspace discovery, so the
checkout was relocated and every normal phase rerun on identical source bytes.
All 364 archived records verify; four historical third-party
archive exclusion receipts remain. This receipt changes only three documentation
files, with every other tracked byte equal to the qualified revision. Formatting,
typos, repository budget, diff and archive verification are rerun afterward.
Earlier pending pre-push statements for the included increments describe their
incremental history and are superseded by this record.

Hosted configuration, uploads and deployment actions were inspected rather than
executed; local packaging does not establish publication or deployment. Timing
under concurrent validation is not a performance claim. Selected-circle point
queries, circle differentials, rational point images and the later region,
compound replay, contact and corner increments are excluded from this candidate.
The full exact-closure plan and outstanding capability gaps remain open.

**Selected polynomial point and parameter increment (2026-10-28).**
The independent cubic-root query sum now composes in a shared selected field.
Hypercurve retains both original point queries, selected roots and denominator
guards; Hypersolve remains the field, sign, join and enclosure authority. The
new parameter carrier feeds affine charts, rational evaluation, restriction,
reversal and subdivision without reconstructing independent coordinates.
Native point/query records replay original sources and guards, including unused
records. HyperBRep stores these points and rational parameter recipes through
the same planar authority, counting nested sources and polynomial metadata before
scalar decoding. Public model witnesses cover cold replay, further subdivision,
forged guards/selectors and inclusive admission limits with larger retries. Query parameters retain their declared authority after reload,
so the original-fiber restriction can be saved again. Display sampling consumes checked
enclosures while exact definitions remain authoritative. Exhausted query
refinement retains its typed cause through the SVG projection boundary.

The original native point chain initially hit an external 300-second timeout;
this was not typed geometric exhaustion. A reproduced scalar witness showed
that an unchanged native source union rebuilt polynomial ancestors. Reusing the
first native base through the existing foreign-field embedding preserves those
ancestors when no new radical is introduced. The original point chain and both
scalar ancestry witnesses now complete. Strict downstream Clippy also caught
avoidable inline scalar growth. Sharing that immutable scalar behind Arc reduces
CurveParameter2 from 216 to 56 bytes and its range from 432 to 112 on x86_64 with
Rust 1.98.1. This does not measure retained heap or execution time. Concurrent
qualification timings are not performance claims.

Full-suite review also reproduced regressions in two unchanged fillet cases,
a chamfer-fillet-Boolean composition and a selected-quintic Boolean fixture.
Native orientation and circle residuals now use their established field
authority before general query pairing. Query-pair alignment consumes its
common field before optional coordinate equality, retaining equality as a
fallback. All four earlier cases and the ten original generated-line cases are included
in the 30-group focused run, together with the three projective-gauge fixtures
and four reproduced full-suite regressions. Reversed support intersections now
transport their tangent sign before positive-weight normalization; cardinal
imports retain their actual gauge sign. The opposite-fiber capability migration
preserves the original fixture and requires stronger exact equations, separate
selectors, policy certainty and replay. Shared scalar, finite and batched chord dispatch
consumes existing certified cardinal-support evidence before the general
determinant; original overlap, restriction and reversal retain their meaning.
Matched parent/candidate/fix observations and the interrupted runs remain
archived; external timeouts are not typed geometry exhaustion or completion.

The focused witnesses cover the independent cubic-sum polynomial, equal roots,
2^-160-separated roots, a dependent degree-21 coordinate, original denominator
failures, exact policy transitions and transforms, rational evaluation, cold
native replay and further arithmetic. A retained parabola restriction completes
save/reload, reversal, split and another save/reload in a fresh process.
Malformed references, original guards, depth/promotion/refinement refusal and
larger retries remain explicit. Complementary enclosures preserve exact bounds.

The archived point-increment run passed all 24 affected qualification groups.
These included full solver release
(1,269 passed, 0 ignored),
minimal solver tests (1,266 passed), full
Hypercurve (2,950 passed,
34 ignored), CSGRS
(691 passed, 7 ignored),
six downstream consumer suites, strict MSRV lint, minimal checks, denied-warning
docs, fuzz-target lint, allocation profiling, the capability matrix and hygiene.
The archive docs/evidence/2026-10-28-hypercurve-closure-selected-polynomial-points, SHA-256 cf7d597a8f89561195e6748497e678ad3c34a0a3635ce9741df6ff3f5886631b, retains source snapshots, commands,
logs, original baseline/review failures and the completed witnesses. The public
point-definition/error additions and rational-parameter recipe API are documented
in the changelog. HyperBRep documents its additive version-14 records; older
readers reject new variants while existing record encodings remain unchanged.

Shared promotion/refinement counts and native byte/depth limits do not bound
total arithmetic, coefficient growth, memory, elapsed time or cancellation.
At that checkpoint seven polynomial region offset/corner operations returned
Unsupported and all three controls passed. The native parabola, retained
parabola and rational quotient also returned Unsupported for derivatives
at a generated query parameter. The represented-parameter and evaluation
control passed. The later selected query derivative increment below covers
those three rational-source cases. General query derivatives and
region/offset/corner closure require separate evidence. The 24 groups record
the focused qualification available at that checkpoint. Full pre-push
qualification was still pending then. This entry supersedes earlier point-query and
native-parameter gaps only for its demonstrated domain.

**2026-10-28 selected-field root-discovery increment:**
The original fast isolator declined both t^3-a and (t^3-a)^2 with a^3=2,
while the original elliptic contact control completed. These outcomes were
reproduced on the target source before implementation. Hypersolve now supplies
a separate complete ordered-field discovery entry point using its existing
Sturm distinct-root count and exact quotient. The bounded Bernstein API keeps
its existing contract. No new sign kernel or independent coordinate projection
is introduced.

The new route admits finite polynomial degree, repeated/reducible/nonmonic
relations, algebraic coefficients, exact boundary and midpoint roots, and
degree drops. Search ranges require lower < upper, matching the existing
Bernstein entry point; reversed and zero-width ranges are explicitly invalid. Certified temporary deflation never replaces the original
equation used by later selection. Nonpoint selectors exclude separately
reported roots at their endpoints. Ordered subdivision preserves root order
without approximate sorting. Exact field decisions must complete; this does
not give arbitrary computable real expressions a decision guarantee.

Eleven named tests include a fresh-process child. Independent expectations
cover nested cubic relations, the original elliptic curve/distance/side
equations, multiplicity and endpoint exclusion, field degree drop and root
joins, 2^-160 separation, zero/rootless/invalid outcomes, degree17 over an
algebraic field, cold replay and a further construction proving c^63=2.
Original discovery failures remain archived. Bounded remainder-context refusal
is distinguished from an actual denied refinement charge. Small-budget runs
publish no partial list and larger retries succeed repeatedly.

The archived run passed all 15 affected qualification groups, including full Hypersolve
(1,280 passed,
0 ignored), minimal solver tests, selected
curve/model/native archive consumers, strict four-package MSRV Clippy, denied-
warning docs and solver fuzz lint, the allocation lifetime control and hygiene.
The qualified source is reconstructable from retained base/seed/candidate
patches and file inventories. Only the finalized point parent's three receipt
files changed during alignment. Commands, logs and source snapshots are in
docs/evidence/2026-10-28-hypercurve-closure-selected-field-root-discovery, SHA-256 2d7816185d4199b16fb59c194500599805dc62ebb230f7f3f6a7ef0f2c15aa8e. Receipt checks run after the final ledger edit.

At this checkpoint the seven original polynomial region offset/corner
operations returned Unsupported and their three controls passed. The next
increment used complete scalar discovery to select dependent polynomial-query
fibers. Subdivision counts measure instrumented refinements. Total arithmetic,
coefficient growth, memory and elapsed time require separate accounting.
Full pre-push qualification was pending at this checkpoint. General
operation closure remained open.

**2026-10-29 dependent polynomial-query fibers:**
An exact source query v with v>0, 16v^3=u and u>0, 8u^2=1 could not be
consumed as the abscissa of y^2=x. The original source control passed and
branch evaluation returned Unsupported on the target revision. Hypercurve
now retains that query as the base of a polynomial fiber, reusing Hypersolve's
selected fields and complete Sturm discovery. The point keeps its original
equation, parameter recipe and selector alongside shared field coordinates.
Original branch domains, slab root counts and ordering still select the arc.

Ten acceptance cases pass. Independent relations include 2048x^6=1,
positive-root incidence and a further polynomial evaluation recovering the
original v. They cover repeated and opposite roots, exact events, degree17,
mixed authored/generated queries, rational evaluation, trim/reversal/affine
transport, 1/10^12 separation, certainty, cold native replay and further use.
HyperBREP archives also replay in a fresh process and feed another exact
affine point construction. Native-base fixtures retain their geometry and assertions.
PolynomialFiber.parameter now uses CurveParameter2; CHANGELOG and MIGRATIONS
document conversions and native query references.

A new zero-depth case exposed an ignored configured limit; the shared Sturm
implementation now enforces optional per-segment depth before publishing a
complete result. Exhaustion returns no partial roots and larger retries pass.
Another reproduced failure attributed invalid construction to Evaluation;
the diagnostic now retains Construction. Both failures and the original
unsupported chain remain archived alongside corrected results.

The archived run passed all 25 affected qualification groups, including full Hypersolve
(1,281 passed), Hypercurve
(2,960 passed), CSGRS
(691 passed), six downstream suites, strict
four-package MSRV Clippy, minimal checks, strict docs and both fuzz manifests,
allocation lifetime controls, capability checks and hygiene. Commands record
ignored tests separately. The qualified source is reconstructable from
retained revisions, patches and file inventories; only the finalized parent's
three receipt files change during alignment. Source, original failures,
completion times and peak RSS are in docs/evidence/2026-10-29-hypercurve-closure-selected-query-fibers, SHA-256 24c4e6fddbed73a91bffa8466b176f8fab26ff22b4abea8749712c8b9f4b380d.
Receipt checks run after the final ledger edit. No speedup is claimed.

The isolated checkpoint recorded seven unsupported region offset/corner
operations and three passing controls. Its depth and refinement limits bounded
subdivision. Native scalar fibers without source-query recipes, relative
coefficients and wider operation closure were outside that qualification.
The integrated source received its own later publication run.

Two integration witnesses failed on that checkpoint. Differentiation could
not consume the generated fiber parameter, and a derived quotient accepted
the original divisor pole. The integrated tests in
`crates/hypercurve/tests/polynomial_query_fibers.rs` now exercise both cases.
They evaluate the first three parabola derivatives, reuse the derivative in
another polynomial, and require rebinding at the removed pole to report
`ZeroRationalPointDenominator`.

**Rational quotient guard increment (2026-10-29).**
A source-bound quotient now preserves the original divisor denominator in its
exported scalar recipe. The baseline kept the exact value of a/d divided by
b/e, but exporting a*e/(d*b) discarded e as a guard: rebinding a valid cubic
source to the original divisor pole incorrectly succeeded. The correction
retains e in both numerator and denominator. An already shared denominator
keeps that guard once. Original source selectors, operands and typed failures
remain authoritative; no new scalar kernel or archive record is introduced.

Five named witnesses pass. They check an independent cubic quotient identity,
both distinct and shared original guards, a zero divisor, strict/approximate/
strict certainty, actual refinement-budget refusal and repeated larger retries.
A fresh process replays a restricted parabola at the selected parameter t,
proves 3t^3-6t^2+6t-2=0 and y=t^2, subdivides with a shared exact endpoint, then
saves and reloads again. Replayed recipes still reject the original divisor
pole. The original failing witness and subsequent fixture compilation error
remain in the evidence; no assertion or policy was weakened.

The archived run passed all 20 affected qualification groups, including full Hypercurve
(2,955 passed,
34 ignored), CSGRS
(691 passed,
7 ignored), six downstream consumer suites,
strict MSRV Clippy, minimal builds, denied-warning docs, fuzz-target lint,
the full capability matrix and hygiene. Only the finalized point parent's
three receipt files changed after qualification; implementation and fixture
bytes remain identical. Commands, raw logs, source inventories and patches
are retained in docs/evidence/2026-10-29-hypercurve-closure-rational-query-guards, SHA-256 8dd0311b5bd14b8b8502a1c6f267a3bd45317ff8bda41a18549a2105caf4978d. Receipt checks follow the final
documentation edit.

At the guard checkpoint, the seven original polynomial region offset/corner
operations returned Unsupported and three controls passed. Refinement and
promotion counters do not bound total work, guard-polynomial growth, memory or cancellation. No general speed,
universal closure or publication claim is made. Complete pre-push qualification
of this increment remains required.

**Selected query derivative increment (2026-10-28).**
Rational source spans now consume source-bound query parameters for derivatives.
The original native and retained parabola cases and rational quotient case were
reproduced as Unsupported on source identical to the point increment before
implementation. Hypercurve reuses its existing rational derivative recurrence:
it differentiates original source polynomials before evaluating in the selected
joint field. Point and derivative images share one rational pullback that keeps
original roots, source recipes and denominator guards. Native spline charts
apply the kth power of their affine scale; restrictions and reversal keep the
source parameter convention. This does not complete general parallel or singular
implicit derivatives or geometric region operations.

Twelve focused witnesses pass. Independent expectations include the parabola
jet, quotient rule, monomial falling factorials through order nine, factorial
Mobius derivatives through order six, a knot domain [2,5], explicit one-sided
knot slopes and similarity linear parts. A polynomial value becoming constant
at a selected root does not make its source derivative zero. Original poles
and out-of-domain queries remain invalid even at zero order. A fresh process
replays a restricted curve and derivative point, then uses the derivative
coordinates as another evaluation and derivative parameter and saves again.

The initial zero-promotion fixture incorrectly expected proof reuse to fail.
The retained probe measured two refinements and zero promotions for reuse;
fresh definition replay plus three derivatives used four refinements and four
promotions. Both original source/logs remain. The corrected tests preserve
zero-promotion exact success, require typed refusal of an actual refinement or
promotion charge, and repeat larger-budget retries without cache poisoning.
Strict and approximate-policy requests in this exact corpus remain certified.
The unrepresentable usize::MAX order is an implementation size refusal, not
claimed configured resource exhaustion. No artificial charge was added.

The archived run passed all 20 affected qualification groups, including full Hypercurve
(2,962 passed,
34 ignored), CSGRS
(691 passed,
7 ignored), the original derivative/point/native
predecessors, six downstream consumer suites, strict MSRV Clippy, minimal checks,
denied-warning docs, curve fuzz-target lint, the full capability matrix and
hygiene. Qualification used an isolated checkpoint; after the point increment
was finalized, only its three receipt files changed. Every implementation/test
byte matches the qualified source. The seed/base patches, file inventories and
alignment proof are retained in docs/evidence/2026-10-28-hypercurve-closure-selected-query-derivatives, SHA-256 a2de299ec93bb57265fd466575f7ca4a72fc11b86a4b93a5f8d85b0ef889ccd4, with original
failures and all commands/logs. Receipt checks run after the final documentation
edit. No public type or archive format addition is needed for this increment.

The aligned derivative checkpoint recorded seven unsupported polynomial region
offset/corner operations and three passing controls. Shared refinement
and promotion counts do not bound total arithmetic, coefficient/expression
size, memory, elapsed time or cancellation. Concurrent test timings do not prove
a performance improvement. This supersedes the earlier query-derivative gap
only for its demonstrated domain; the full closure plan and pre-push qualification
of this new increment remain open.

**Selected-field join correspondence increment (2026-10-29).**
At this checkpoint, repeated joins retained the validated correspondence to
each original source generator. The baseline preserved exact cubic values but appended a duplicate
generator when consuming its original second operand: depth grew from two to
three. Immutable construction links preserved both operands through repeated
and diamond joins. Independent selections retained their own source records.
The current join can also reuse a generator value after proving its defining
equation and membership in the original isolator. Both original selections
survive that reduction and can be reconsumed after replay.

Definition graphs retain a `JoinedField` operation and replay the original join,
source selections and coefficient maps. Original denominator checks precede
native and polynomial ratio reconstruction. Positive ratios keep shared nodes;
negative ratios normalize exactly, and zero guards remain invalid. The new
public enum variant and joined-field export representation are documented in
the solver changelog. Semantic equality and deterministic re-export are separate
claims; the original failing cold byte comparison remains unchanged.

Nine named witnesses pass, including both original operands, repeated and
diamond joins, independent equal/opposite/nearby roots, foreign-native fields,
invalid selectors/references, configured refusal and larger retries, fresh-process
replay followed by further joins, and negative-denominator controls. All 24
qualification groups pass: full Hypersolve (1,276
passed, 0 ignored), minimal solver configuration,
Hypercurve (2,950 passed,
34 ignored), CSGRS
(691 passed,
7 ignored), six downstream consumer suites,
strict MSRV Clippy, minimal builds, denied-warning docs and fuzz lint,
allocation lifetime control, the capability matrix and hygiene.

Only the finalized point parent's three receipts changed after qualification;
implementation and fixture bytes remain identical. Commands, source inventories,
patches and raw failures are in docs/evidence/2026-10-29-hypercurve-closure-selected-join-correspondence, SHA-256 450fce88ea94d1730595564db3bf8e48f84ca8335e3f0243f7823143c475af21. Receipt checks follow
the final documentation edit. Seven original region offset/corner operations
remain Unsupported while their three controls pass. The named depth reduction
is not a general speed or memory result; total work, coefficient growth, retained
memory and cancellation remain outside the existing counters. General algebraic
closure and this increment's full pre-push qualification remain open.

**Selected-field publication pre-push qualification (2026-10-28).**
The frozen source `c57653e9963a199e88fdfddac3d60f5ff9b07351` includes selected polynomial fields, independent-field
joins, enclosures and exact field replay, together with its earlier qualified
Hypercurve increments. All 328 required command groups pass in fresh executions:
131 locally executable workflow groups, 196 strict Clippy groups and the CI
security audit. The complete inventory includes feature and target combinations,
tests, documentation, benchmarks, fuzz checks, release/package checks and
WASM/demo builds. All 13 address-sanitized fuzz campaigns pass with mutation
evidence. Commands record stable 1.99.1, MSRV 1.95.0 and nightly-2026-10-28.

The source attribution, complete commands/logs and hosted-action review are in
`docs/evidence/2026-10-28-hypercurve-closure-selected-field-publication-validation`, SHA-256 `3a7a6ffabad06e26c19f33dbeb24f66eb0ac5f3251f2b4f4e52ca5ea55a85164`. No historical outcomes count toward this run.
All 380 archived records verify; four historical third-party
archive exclusion receipts remain. This receipt changes three documentation
files; every other tracked byte matches the qualified revision. Formatting,
typos, repository budget, diff and archive verification run after receipt edits.
This supersedes pending pre-push status for the included increments only.

The five GitHub-hosted configuration/upload/deployment actions were inspected
because they cannot run locally. Local package checks do not establish
publication or deployment. Concurrent timings do not establish performance
improvements. The later selected query point/parameter and derivative increments
are excluded from this candidate. Scalar closure and replay do not complete
the original polynomial region offset/corner operations; the full exact-closure
plan and recorded capability gaps remain open.

**2026-10-29 integrated selected-query composition:**
The individually qualified point, derivative, complete-root, pole-guard,
join-correspondence and dependent-fiber increments now share one candidate.
The original generated-fiber control passed, but its parameter was Unsupported
in rational differentiation, and a derived quotient recipe incorrectly accepted
an input excluded by the original divisor denominator. Both failures were
reproduced on the frozen fiber revision and retained before integration.

Four new composition fixtures pass with the original ten fiber cases. For
u>0, 8u^2=1 and v>0, 16v^3=u, evaluate positive y^2=x at x=v. Its ordinate t
feeds C(t)=(t,t^2), whose derivatives are independently (1,2t), (0,2) and
(0,0); a further polynomial evaluation recovers v. The quotient with value
y-1 keeps the excluded pole y^2-1=0. Cold native replay of the derivative
proves dx=1, dy>0 and dy^12=2, then completes another polynomial evaluation
and derivative. Exact equations and semantic equality are distinct from
deterministic serialization. The two incoming native fiber test constructors
use the previously documented parameter conversion; their assertions remain.

All 25 combined qualification groups pass, including full Hypersolve
(1,288 passed), Hypercurve
(2,981 passed), CSGRS
(691 passed), six downstream suites, every
predecessor acceptance target, strict four-package MSRV Clippy, minimal checks,
strict docs and both fuzz manifests, allocation lifetime controls, capability
checks and hygiene. Raw commands report ignored tests separately. All six
predecessor admissions and the earlier selected-field publication receipt are
retained as code/evidence parents. Only three receipt files change after the
combined source qualification; receipt checks run after their final edit.

The evidence is in docs/evidence/2026-10-29-hypercurve-closure-selected-closure-integration, SHA-256 1aadc6e3a90206655e2100570527b1f68497ced2f9c3f650ee5d8eb174fa3ae2. It retains the original
failures, source inventories, patches, compiler settings, completion times and
peak RSS. The capability catalog preserves every predecessor row. No speedup
or universal closure claim follows from these measurements.

Seven original implicit-region offset/corner operations remain Unsupported,
with all three source controls passing. General algebraic region operations,
singular cases and total work, coefficient, expression, memory and cancellation
contracts remain open. Full repository pre-push qualification of this combined
source is still required before publication.

**Selected-query publication pre-push qualification (2026-10-29).**
The frozen source `146cc0804f478833decc8cda2b9bb66c4529e971` includes selected polynomial query points and
parameters, derivatives, rational denominator guards, join correspondence,
query fibers, selected-coefficient roots and exact replay, together with its
earlier qualified Hypercurve increments. All 328 required command groups pass in fresh executions:
131 locally executable workflow groups, 196 strict Clippy groups and the CI
security audit. The complete inventory includes feature and target combinations,
tests, documentation, benchmarks, fuzz checks, release/package checks and
WASM/demo builds. All 13 address-sanitized fuzz campaigns pass with mutation
evidence. Commands record stable 1.99.1, MSRV 1.95.0 and nightly-2026-10-29.

The source attribution, complete commands/logs and hosted-action review are in
`docs/evidence/2026-10-29-hypercurve-closure-selected-query-publication-validation`, SHA-256 `16bb2f370d87339a407032aabf6cf47d15e64195bc228f497e1839693a08dc37`. No historical outcomes count toward this run.
All 389 archived records verify; four historical third-party
archive exclusion receipts remain. This receipt changes three documentation
files; every other tracked byte matches the qualified revision. Formatting,
typos, repository budget, diff and archive verification run after receipt edits.
This supersedes pending pre-push status for the included increments only.

The five GitHub-hosted configuration/upload/deployment actions were inspected
because they cannot run locally. Local package checks do not establish
publication or deployment. Concurrent timings do not establish performance
improvements. The later selected-circle and polynomial-chamfer experiments are
excluded from this candidate. Scalar closure and replay do not complete the
original polynomial region offset/corner operations; the full exact-closure
plan and recorded capability gaps remain open.

**Open, in dependency order:**
- **Split cost, remaining contact reuse.** R05 (2026-10-25) tested evaluating
  each cut once and sharing its selected point between adjacent pieces. The
  measured quintic split improved, but the section control regressed. The
  candidate was removed under the handoff's literal latency gate; its exact
  rows and measurements remain in [the experiment record](PERFORMANCE.md#shared-polynomial-cut-points-r05).
  Passing the original intersection contact's authority into subdivision
  remains a distinct experiment.
- **Broader common components.** Qualified polynomial pairs now retain selected
  common nonlinear supports and residual/mixed contacts in a shared source or
  rational similarity chart. Different images, broader coefficient fields and
  repeated/vertical topology components still need their own acceptance work.
- **Horizontal-line replay.** On a horizontal line the line parameter is the
  branch abscissa's own root, so a returned line piece's endpoint is a line
  point that is proved equal to, not stored as, the branch point. A
  selected-fiber image of the abscissa would keep the replay identity at the
  cost of fiber-field arithmetic.
- **Selected abscissas and broader maps (H06, milestones 2 and 3).** Native-line
  sections now consume retained algebraic similarities and checked rational-map
  similarities where the original exact source decisions complete. Their
  composition has a separate witness. General selected chord supports, nonlinear
  rational images, further pair images and selected coefficient fields still
  need their own source-domain and incidence proofs; source-x monotonicity is
  not world-x monotonicity.
- **Repeated and vertical components (H07).** Hypercurve's vertical-component
  tests cover coordinate exchange, retained defining powers, selected quintic
  columns and admission of vertical edges to a reconstructed region. The
  solver tracks the remaining general topology work. [Hypersolve work ledger](../hypersolve/FUTURE_WORK.md)
- **Complete implicit regions and BRep trims (H08).** The unchanged H08 cap
  now passes loop orientation and shared `CurveRegion2` admission. The bounded
  region corpus exercises retained graph supports, holes, disconnected and
  touching material, mixed circles, exact trims and later operations. This
  does not complete arbitrary implicit branches, coefficient fields, singular
  sectors, image maps or BRep trimming. On the original parabola cap, a
  trim-only chord-setback chamfer survives reconstruction and Boolean
  comparison. Finite projection bounds the cap's display chords and retains
  the exact branch. A separate algebraic path chamfer replays in a fresh
  process and recovers both selected cuts. The cap's nonzero round offset
  and circular fillet still report `Unsupported`. Extending these operations
  to other inputs requires preserving source, root, domain and contact evidence.

## 9. Selected-root comparison, fillet centres and tangent events (2026-10-23)

Items H09–H12 of the 2026-10-22 research queue, rechecked at `916e1e5f41`. `PERFORMANCE.md` records the measurements.

**Done: overlapping local polynomial roots (H10).** `cmp_by_refinement` orders two recursive roots whose isolators still overlap after 32 bisection steps by one sign of either defining polynomial at the other root (`order_against_polynomial_root`). Before, the 64 such comparisons in the release suite all ran 512 more bisection steps and then promoted both roots to global parameters, and a pair 2^-603 apart stayed undecided. A recursive root also keeps native algebraic roots it has been proved equal to. Together these let `chamfered_quadratic_bevel_stroke_round_trips` complete in about a minute; it did not finish in forty.

**Equivalent-field replay milestone (R15, 2026-10-25).** Reproduction located all
12 mixed formula/polynomial fallbacks in the selected-field chord-overlap test.
Their coefficient fields have equivalent selected sources but distinct
allocations, so ancestor lifting declines. After that decline, the formula path
now uses the existing equivalent-base/tower embeddings and homogeneous
evaluation with its certified positive denominator. The twelve comparisons
decide locally. Independent tests also order the roots of `f` and `f - 2^-600`,
which the previous full comparison leaves undecided. Different sources and
unproved source permutations retain the old fallback; no source union was added.
The [cost record](PERFORMANCE.md#equivalent-field-root-comparisons-r15-2026-10-25)
reports the targeted improvement and adverse controls. Shared singleton
certificate factoring, general field joins, cold archive continuation and total
work/memory/cancellation guarantees remain open. Combined primary validation
is recorded in the research ledger.

**Done: equality with a high-degree eliminant root (H14, 2026-10-23).** The remaining time of the chamfered case was one 47.6 s proof that a degree-6 local root over a two-source, one-extension tower equals a root of the degree-192 polynomial the chord/parallel system projects for its candidates (`parameter_is_in_ordered_range`). The proof is the sign-preserving remainder of the eliminant by the local relation, which is identically zero; no gcd is computed. Hypersolve now builds that remainder along the eliminant's Horner sequence and reduces tower products without a content gcd, and the proof takes about 1.4 s; the case takes about 15 s. A modular gcd would not shorten a zero remainder. A candidate filter that does not first project the system to degree 192 remains a possible further step. Promoting the local root first and comparing the two native roots is no faster (62–82 s per equality; rejected).

**Not implemented: two-sided field joins (H09).** `recursive_polynomial_sign_joined` returns `Unsupported` when a query's coefficient field has a selected source that the root's base lacks; there is no fallback inside it. The internal regression (`t^2 = 2 + sqrt 2` in the root's field; `beta = sqrt 3` in an independently built field, in both source orders) reproduces this and is kept as the ignored test `recursive_polynomial_root_signs_queries_over_an_independent_source`. A join over the union of both source tuples, factored from `recursive_merge_projective_point_fields`, decides all of its queries locally. With route tracing over the full release suite and the four open-path workflows, the only queries that reached the missing-source case came from that test, so the join was not kept. Production integration remains route-gated. The 25 October experimental charter separately authorizes a distinct advanced design on selected/mapped CAD/CAM fixtures without requiring an existing production caller; the tested variant's negative result remains a control.

**Not the cost: centre promotion in the selected parallel-normal kernel (H11).** In `round_stroke_of_a_filleted_nurbs_pair_completes`, the fillet centre reaching `selected_parallel_normal_parallel_intersections` is already a `BezierParameter2` of degree 214, so its promotion there is a no-op. Of five calls, four took 0.35 s, 12.1 s, 0.36 s and 110 s, and the fifth had not finished at the 40-minute limit; the time is in selected-fiber isolation over the degree-214 field (`LocalAlgebraicField::reduce`, local subresultants and Sturm sequences). Widening the consumer to `CurveParameter2` does not change this; authoring the centre as a low-degree selected fiber does (section 2). Its selected-factor degree is 164 (H15, section 2).

**Tangent events (H12).**
- `refilleting_a_filleted_vertex_completes`: the second fillet signs point-incidence predicates at recursive roots through `dense_two_positive_square_root_sum_sign` (section 1). It did not finish in forty minutes; with integer-form enclosures in the certified leaf refinement it completes in three to five minutes (H13).
- The October 23 arc/line fixture reached `RealSign` during erosion after the
  second fillet. The later native-parallel-pair increment in section 7 carries
  the line and circular support evidence through this operation. The arc/line
  and line/line fixtures both complete the round stroke, reconstruction,
  reversal, second fillet and erosion by 1/16. The inner-corner fillet adds
  material, and the distant round end cap contracts from radius 1/2 to 7/16.
  Broader tangent configurations remain open.

## 10. Box containment and CAM-derived contracts

**Admitted.** `Curve2::box_containment` and `CurvePath2::box_containment`
decide whether a curve image lies in a closed axis-aligned box, with an exact
witness point when it does not (`PERFORMANCE.md`, 2026-10-23). The cached
`bounds()` enclosure is the fast path; unsettled sides use the exact extremum
candidates of lines, arcs, polynomial quadratic and cubic Béziers, rational
quadratics and spline spans of those kinds.

The R23 implementation extends the query to nonmonotone rational spans, including
degree-four and NURBS inputs, and retained rational/source-range trims within
the unit source chart. Quotient-derivative roots are filtered by exact active-
range membership before their coordinates are compared. The denominator proof
belongs to the active range, so a source pole outside a valid trim is harmless.
Native, selected, transformed and periodic fixtures include exact tangency,
`2^-200` clearance, source-parameter replay, source drop and budget retry.
The owner and Alumina consumer gates pass. This is a completion improvement;
existing-query costs and remaining blockers are recorded in `PERFORMANCE.md`.

**Open:**
- **Broader derivative domains.** Retained extensions outside the unit source
  chart and analytic-parallel or implicit-polynomial interior extrema need their
  own complete candidate enumeration. Symbolic root-isolation/ordering blockers
  retain their typed meaning; no new internal total-work or heap bound is claimed.
- **Witness parameter.** The witness is a point. An arc's native fragment
  parameter is not its curve chart, so a curve parameter is not published.

**Hull subdivision experiment.** One midpoint split suffices for the cubic
whose peak is 9/4. For the separate cubic with its maximum at
`(5 - sqrt(7))/6`, an upper bound `2^-200` above the peak takes 201 hull
tests and reaches depth 100. The original timing was 10.7 ms for
subdivision and 43.4 µs for the warm derivative-root query at that upper
bound. At exact
tangency the irrational parameter lies inside a piece at every finite
dyadic depth. Its ordinate is a weighted average of the piece's control
ordinates with every weight positive. Since that coordinate is nonconstant,
some control ordinate exceeds the attained maximum. The derivative-root
query can certify tangency directly.

**C07 fixtures 2 to 4 (Alumina `ef94d9e`), with R24 follow-up (2026-11-04).**
- *Set distance and same-parameter distance.* On a certified span the
  convex control hull lies in the closed tolerance capsule around its chord.
  For rational spans the accepted local hull requires weights of common
  nonzero sign. Every curve point therefore lies within tolerance of the
  chord. Projection of the continuous curve onto the chord reaches both
  endpoints and every point between them, proving the reverse distance
  bound. A point chord is covered by its endpoint disk. The surrounding
  policy evaluation records any approximate decision. The certificate
  publishes the requested tolerance and subdivision statistics. The example
  `C(t) = (t³, 0)` flattens to one chord at every positive tolerance, yet
  `L(t) = (t, 0)` is 3/8 away at `t = 1/2`. A pointwise claim needs
  its own parameter correspondence and proof.
- *Fidelity across split and copy.* The R24 curve/path milestone now retains
  per-output source, metric, bound and consumed qualification through extraction,
  supported edits and checked native replay. Selected source parameters are not
  projected to scalars. See the [single owner qualification](PERFORMANCE.md#r24-per-output-parallel-fidelity-2026-11-04)
  for the demonstrated domain and costs. Filled arrangements, other consumers
  and command quantization remain open. At the cited Alumina revision a
  moving join requires two line motion elements traced to source spans
  classified as lossless.
- *Step quantization.* At Alumina revision `ef94d9e`, the compiler uses
  `Real::round_certified` on the scaled source position and checks the
  signed command error in millimetres. The 8 mm source endpoint fits the
  8.0003 mm travel limit. At 1600/3 steps/mm it rounds from 12800/3 to
  4267 steps, or exactly 8.000625 mm. The separate canonical travel check
  rejects that command.

## 11. Resource experiments H16–H20 (2026-10-23)

Items H16–H20 of the 2026-10-22 research queue, rechecked at `d3d5e6ebef`. `PERFORMANCE.md` records the measurements.

**Deferred Bézier carrier preparation (H18).** Before scheduling pairs, both
Boolean builders prepare Bézier carriers with selected endpoint images or a
trim bound outside the ordinary Bézier parameter representation. This keeps
preparation failures in input order even for an isolated carrier. Surviving
Bézier/Bézier pairs and pairs with either operand on a selected polynomial
branch prepare both operands for the common intersection kernel. Unary
self-intersections also need an operand where injectivity remains unproved.
Each builder reuses the prepared curve. On the six Easyduino boards measured
in 2026-10, about 99% of the former cross-operand preparations went unused.
The reported reductions in allocation calls (0.7–2.7%), peak live bytes
(up to 5.6%) and Nano CAM instructions (6.1%) apply to that experiment.

**Degree-elevation cache (H16).** A retained rational Bézier source keeps
every intermediate degree. The H16 experiment measured 1.2–1.9 MB at degree
64 against 42–207 kB for the target alone. Elevating a quadratic directly
to degree 64 took 0.38 ms in one cold sample, compared with 3.87 ms through
the cache. Computing each successive degree directly took 1.7–8.4 times
as long as using the cache. The six boards issued no elevation requests.
Degree five was the highest target reached by production callers in the
surveyed unit tests. HyperBRep also exercises a degree-seven conic in its
revolution and replay fixture. Rational Bézier and NURBS elevation
check that the required vector layouts are addressable before computing
intermediate degrees. These size checks give no practical memory or completion
bound. Bounded checkpoints remain an open experiment for high-degree callers.

**Shared Boolean selection views (H17).** A nontrivial `boolean_regions` batch
shares its intersection and split topology across selections. Each selection
still constructs its own boundary. None of the six boards in the H17 survey
made a nontrivial batch call. In the circles and elevated-circles benchmarks,
the fragment walk, cloning and graph construction accounted for at most two of
39–52 samples of the per-operation stage. The historical profiles identified
two costs that also apply to single Booleans:

- On two circles, testing retained arcs for an exact line image during
  coalescing accounted for half the stage.
- On Nano, testing loop boxes for pairwise disjointness accounted for 34%
  of the stage and line merging for 55%.

R11 (2026-10-25) tested retaining certified roles through strict, indexed
directed-image coalescing. Repeated queries improved with identical exact rows
and construction allocations, but control latency nonregression remained
unproved. The candidate was removed; see
[the inconclusive experiment](PERFORMANCE.md#retained-loop-roles-through-line-coalescing-r11).
Line-fit reuse between coalescing and all-line compaction, and the remaining
cold role proof, are separate open experiments.

**Rational span pairs (H19).** Each region carrier represents one boundary
fragment. All rational pair tables traced on the H19 board workloads were
1×1. Direct intersection of multi-span curves can reserve a full Cartesian
table before individual rational kernels use certified-disjoint bounds to
avoid candidate construction. The table keeps one entry even for a rejected
pair. Count overflow and failed reservation report `StorageUnavailable`.
The historical 64-by-64 cubic B-spline probe reported 66 contacts, 69 ms
and 3.6 MB peak transient storage. It establishes no general limit on the
cost of sparse intersections.

**Open: retained scalar caches (H20/R17).** The earlier H20 report projection
held 87.6 MiB. Its allocation-site attribution put Hypercurve structures at
about 12%, exact rationals at 30%, Hyperreal rational derived forms at 17% and
`Computable` evaluation cells at 9%. The inclusive π-Laurent category (21%)
overlaps those origins. Its pipeline peaks were mostly transient work
(201–308 MiB against 108–170 MiB live at the end).

R17 reproduces current ownership with a complete archived trace and a separate
cache census. A smaller rational-cache layout lowers Nano memory but fails its
protected native latency gate, so only regression tests are retained. Full
pipeline post-drop samples do not establish a byte bound. See
[Hyperreal's owner-specific evidence](../hyperreal/PERFORMANCE.md#retained-scalar-ownership-and-rejected-layout-r17-2026-10-25).

Any scalar retention change belongs in Hyperreal. The rejected per-call memo
variants under "Closed normal-form memo sharing" in `PERFORMANCE.md` do not
answer what outlives a call. In H20's small-region probe, query caches for exact
signed area, boundary path views and classification indexes added 27–240% to a
queried region; recomputing them repeats the same exact work, so no eviction was
implemented.

## 12. Consumers of approximately closed loops (2026-10-23)

The A01 receipt fixture closes a unit square at `(z, 0)`, where
`z = sin(e + 1) - sin(e) cos(1) - cos(e) sin(1)`. The sine addition
formula gives zero. Strict construction cannot prove the seam and returns
`Blocked(RealSign)`. Approximate construction succeeds with an
`Approximate512Consumed` receipt.

- Strict classification, intersection and affine transformation of the
  normalized square return a retryable blocker. Translation, reflection,
  anisotropic scaling and self-intersection preserve the qualification.
  Reversing the authored path exercises the opposite seam traversal.
  A rational gap remains invalid and an exact square remains certified.
  [Closure and affine tests](tests/qualified_closure.rs)
- Native line profiles carry the junction proof into contour area and cap
  triangulation. A detached profile also retains the policy used to assign
  material and holes. Extrusion uses the same represented vertex for caps
  and side walls. The unit-square fixture yields eight vertices and twelve
  triangles with qualified certainty and no sampling or finite projection.
  The approximate union of two touching squares remains a separate control
  with structurally closed boundaries.
  [Modeling receipt tests](../../tests/receipt_composition.rs)
- A quadratic cap of height `2^-1024` at its control point can disappear
  during approximate normalization while its source has positive area.
  Finite curve-path export and both finite-profile exports replay that
  decision under the caller's policy, including after union with a disjoint
  square. Detached native and sampled profiles of the surviving square
  require the same qualification.
  [Projection and ownership tests](tests/qualified_region_queries.rs)
- Strict native SVG export rejects qualified emptiness and unresolved
  junctions. The cold-process fixture reimports an exact empty native graph.
  Transmission and reconstruction of an approximately closed source with
  its original decision dependencies remains open.
  [Native SVG replay tests](tests/svg_region_replay.rs)

Hypercircuit exposes receipt-bearing outcomes for point classification,
inset, and containment of a disk, segment or axis-aligned box. The original
classification methods remain available. [Board boundary implementation](../hypercircuit/src/layout.rs)

## Fast paths added in this round

### Hypersolve

- Recursive field merges can reuse a retained positive generator when its
  square matches the incoming radicand. This recognizes previously adjoined
  generators. General tower irreducibility requires a separate proof.
- The local-field remainder sequence removes common positive rational content
  when its coefficients permit primitive integer normalization. This preserves
  signs and roots while reducing the size of intermediate coefficients.
- For a rational sign-changing root bracket, the two-root sign query can
  certify nonvanishing by modular coprimality or a rational norm. A common
  norm factor may require a local-field GCD on the selected sheet. Bernstein
  exclusion then tries to certify the sign across a subinterval. An
  inconclusive shortcut leaves the complete sign query available.
- The affine-relation recognizer computes centered coefficients as needed on
  equal-degree equations. It checks the resulting candidate map on the selected
  roots before reporting a relation.
- Incremental refinement can bisect a certified singleton with opposite
  nonzero endpoint signs. It checks the initial payload before transporting
  the selection. The caller supplies the original uniqueness evidence.

### Hypercurve

- Recursive bracket splitting tries bounded midpoint and quarter-point signs
  before the full midpoint predicate.
- A recursive-field value strictly enclosed in a sign-changing singleton
  bracket can be ordered against its root by a bounded sign of the defining
  polynomial at that value.
- A strict Horner interval sign can finish before Bernstein restriction.
  When the defining coefficient count exceeds twice the filter coefficient
  count, the dispatcher can use a common-factor test and filter-side exclusion.
- From defining degree 16, exact rational coefficients permit an early
  modular coprimality test. An ungated version slowed two historical workloads
  from 110 to 127 seconds and from 58 to 73 seconds. Those measurements concern
  the two recorded workloads. [Gate and measurement record](https://github.com/timschmidt/csgrs/commit/1f1aa4911)
- For a rational source line, distances and span data, a fillet line-offset
  contact can enumerate candidates with a rational norm. The sign test on
  the two factors retains the authored offset side and rejects its conjugate.

## Native circular endpoint projection follow-up (2026-10-09)

The full CPArti board replay certified the J1 A5/A6 overlap at copper indices
1723 and 1724. The maintained pad fixture uses the original finite-input
coordinates, checks the area bounds and rebuilds both boundary views as
native contours. Each rebuilt region has empty symmetric difference with the
overlap. A separate circular cap checks its signed area against π/6 − √3/4,
including after degree elevation and reversal. [Retained circular-area record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hypercurve-retained-circular-area/manifest.json)
[Maintained fixtures](src/bezier_region/retained_circular_tests.rs)

Native line and arc lowering can request an exact quadratic endpoint. Strict
branch selection and polynomial replay retain the original isolator. The owning
contour caches the completed view, and subsequent chord queries use the
original selected field. The archived
global projection and shared witness-cache experiments regressed chord and
offset workloads. Similarities preserve the selected source across cold and
warm native views. [Quadratic projection tests](src/bezier_parameter/represented_roots.rs)

The historical run retained two demo editability failures, also reproduced
on its baseline. The later demo-result record above covers their repair.
Sections 1–7, more general restricted fragment controls, higher retained
moments, exterior traversal and the ignored compositions remain separate work.

## Downstream workload findings (2026-10-22)

The [downstream profile fixtures](../../tests/downstream_profiles.rs) exercise
the SynapsCAD and exactcore-hyper-comparison workloads through csgrs.

**Eroded polygons with normalized edge offsets.** `circle(15, 40)` from
csgrs, offset by -1 with round corners (the inner half of SynapsCAD's
`offset.scad` wall), is the regular 40-gon with every edge moved inward by 1.
Its area agrees with `4500 sin(pi/20) (1 - sec(pi/40)/15)^2` to 10^-30, and
the wall fixture checks seven selected locations. The eroded region's
bounding box and the wall's classification of the inner vertex
`(15 - sec(pi/40), 0)` end in
`ExactCurveBlocker { reason: Ordering }`. The vertices are intersections of
lines offset along unit normals, so they carry the square roots of the
squared edge lengths `450 (1 - cos(pi/20))`. Coordinates equal by symmetry,
or equal to an independently built `15 - sec(pi/40)`, are then not proved
equal. This is the pattern of section 2 (line offsets by a unit normal):
recognizing `sqrt(900 sin^2(pi/40)) = 30 sin(pi/40)`, or offsetting along an
unnormalized normal, would keep the coordinates in Q(zeta_80). The October
debug run measured 12.9 s for erosion and 54 ms for the outward offset.

**Bounds of regions with algebraic cut fragments are envelopes.** SynapsCAD's
quadratic Bezier region `{x^2 <= y <= 4}` minus `[-3, 3] x [2, 5]` is
`{x^2 <= y <= 2}`, with corners `(+-sqrt 2, 2)`. Its area,
selected memberships and transformed area have independent checks. The October
run reported the X enclosure `[-3/2, 3/2]` for the unscaled cut. The maintained
fixture checks enclosure of the scaled cut's X range `[-2 sqrt(2), 2 sqrt(2)]`
and equality of both Y extrema, 0 and 6. Each cut fragment ends at an
algebraic parameter. Its envelope bounds the source curve over a rational
interval around that parameter (`bezier_retained_measure.rs`). The documented contract is an
enclosure, so this is not wrong, but a consumer that centres a 2D region by
its bounds, as OpenSCAD's `center = true` does, uses the envelope's midpoint,
which for an asymmetric cut is not the set's. Tight bounds need the cut
endpoints' exact coordinates; refining the parameter interval only narrows
the envelope.

## Guarded circular line fits (R28, 2026-10-25)

The private positive-radius/finite-connected/nonconstant circle shortcut is
rejected under the literal latency gate. Thirty balanced native pairs preserve
all 5,760 outcome rows and improve warm circle queries, but five simultaneous
protected intervals regress on ordinary point/line cases. Allocation reductions
and instrumented Nano dispatch counts do not override this veto. See
[`PERFORMANCE.md`](PERFORMANCE.md#guarded-circular-line-fit-rejection-r28-2026-10-25)
for timing boundaries, adverse controls and all evidence limitations.

The experiment also confirms that `NotLine` is not a nonlinear-image proof:
coincident endpoints return it even for a constant point. Its description is
corrected, and seven independent regression tests preserve circle restrictions,
collapsed point fitting, retracing, singular/mixed-weight chart declines,
similarities, tiny native arcs and policy qualification. No runtime shortcut is
retained. At the time of R28 the general similarity path dropped circular
provenance. The current rational Bézier implementation transports the selected
chart, circle definition and tangent contacts through certified similarities.
The [circle incidence fixtures](src/rational_bezier_general/circle_incidence_tests.rs)
check contact membership, signed parallel distance and multiplicity after
scaling and reflection. The affine shear control clears circular evidence.

Reopen optimization only with a changed premise, such as producer-owned proof
or a dispatch shape that protects ordinary fit costs. The next candidate must
repeat protected direct-query checks and then complete full circle/board
geometry, provenance, receipt, continuation and resource gates. The current
single-board diagnostic run skips the all-board golden comparison and reports
six release blockers. Broader H17 selection APIs remain a separate experiment.


## Selected-coefficient root points (P2/P18-P20/P26/P36)

The selected-coefficient root increment has passed local and downstream qualification. Hypercurve owns
source-bound coefficient recipes and selected point definitions; Hypersolve
owns common-field embeddings, exact polynomial evaluation and singleton root
selection. HyperBRep and SVG retain those definitions through native replay.
The admitted representation is `(z,0)` for a finite nonzero polynomial whose
coefficients are retained point queries. An open singleton isolator or a checked
represented exact root selects z. Original coefficient denominators remain
part of the source recipe, including zero and trailing coefficients. Repeated
factors are retained; no degree cap or independent coordinate projection is
introduced. Broader symbolic coefficients still require exact decisions.

The original missing-API witness combines independent positive selections
8a^2=1 and 17b^5=1, selects z^3+a*z-b=0, replays the definition, then consumes
it through y^2=x and y=x^2 and proves equality with z. The first draft exceeded
its 180-second external test cap. Progress-only diagnostics completed the same
assertions in 195.59 and 191.30 seconds, with the final equality dominating.
Reusing certified zero/unit values after field alignment made the unchanged
fixture complete in 15.62 seconds in the focused run. These are individual raw
measurements, not a universal performance claim. External timeout is not a
kernel resource-exhaustion result. Original unsuccessful records are retained.

Focused witnesses also cover repeated/opposite roots, degree seventeen,
nonmonic equations, exact and invalid selectors, roots separated by 10^-12,
original pole guards, exhausted-budget retry, and fresh-process SVG replay into
rational derivatives. Native HyperBRep witnesses check cold further geometry,
invalid graph references/selectors/guards, metadata limits and repeated shared
coefficient dependencies. Definition identity only accelerates serialization;
the encoder owns its memoized inputs until that one encoding finishes.

The October probe recorded seven unsupported operations and five passing controls.
On the December implementation the original chamfer calls succeed for the
parabola cap, the elliptic cap and its algebraically cut corner.
Both nonzero round offsets and both circular fillets still return an exact-operation
blocker with reason `Unsupported`. All five controls pass, including the two
circle sections. The maintained region tests check the chamfer geometry, its
setbacks and subsequent operations. [Polynomial region admission fixtures](tests/polynomial_region_admission.rs)

Promotion and root-refinement counters measure calls to those primitives. They
give no total bound on arithmetic, coefficient growth, memory or cancellation.

**2026-10-29 selected-coefficient root admission:** Eight focused curve cases,
the native wire regression and affected solver/archive cases pass. All 25
qualification groups pass, including full Hypersolve
(1,289 passed), Hypercurve
(2,990 passed), CSGRS
(691 passed), six downstream suites, strict MSRV
Clippy, minimal builds, strict docs/fuzz manifests, allocation lifetime checks,
the 325-row capability matrix and hygiene. Ignored cases remain separately
reported in the raw commands. The finalized integrated predecessor and its
evidence history are retained; only the three receipt files change afterward.

The archived admission retains the original failures, source attribution,
shared-definition replay and completion costs for that revision. The record
digest is `b1bd56cb33bf1770f7d27863ebf24ab995eb3fe5ea6fb2d3fdd6053e3641678b`.
[October admission record](https://github.com/timschmidt/csgrs-evidence/blob/f9373479078afb36b85094ee23402696d83bf191/docs/evidence/2026-10-29-hypercurve-closure-selected-coefficient-roots/admission.json)


## Review: polynomial probe contacts (P12-P19/P35)

On main `8cda1ec`, the region y² <= x <= 1/4 classified (1/8,3/16)
as Outside, despite 9/256 < 1/8 < 1/4. The region below y=x³+2x on
[-1,1], closed through (1,-3) and (-1,-3), also classified (1/2,1)
as Outside with its tight enclosing y interval [-3,3]. The loose [-4,4]
interval passed and remains a control. The exact expectation is
-3 < 1 < 9/8. Both wrong answers were reproduced before production edits.

The shared arrangement now retries a probe when a contact lacks certified
transversality or a nonzero tangent cross. The analogous regularization
paths preserve those events too. An exterior-face seed uses only the first
ordered boundary contact, so it cannot skip an unresolved event and assign
zero winding to a later face. No sampled geometry or approximate predicate
supplies the missing proof.

Three maintained witnesses cover both original cases and continuation through
reversal, both fill rules, regularization, boundary reconstruction and exact
symmetric difference. The affected nine Hypercurve integration targets passed
233 tests (three existing ignored cases), including polynomial regions,
Boolean/fuzz, analytic parallels, promotion, strokes, qualified queries and
SVG region replay. Commands used `cargo +1.98.1 test --locked --release
--all-features -p hypercurve` with these named targets. Formatting and the
16 evidence-driver tests passed. The captured source digest for that region
run is `1d6d0374d7ab3f61aa5a0a016e761c0ff72f1f15b0f1151fb9e9896d6999ad05`.
Downstream integration and the complete pre-push matrix remain separate gates;
this focused review increment does not assert general algebraic closure.


The current classification fixtures also check the exact boundary and its two
neighbors at displacement 2⁻⁸⁰. For the parabola the displacement is in x at
y = 1/4. For the cubic it is in y at x = 1/2, with tight and loose graph bounds.
Both traversal senses and fill rules must distinguish all three locations.
The separate forced-direction checks exercise the probe’s inconclusive outcome.
[Public classification and continuation witnesses](tests/polynomial_probe_contacts.rs)

## Review: affine selected-query growth (P2/P5/P18-P20/P35/P36)

The first affine scale of a joint selected query y/(1+y) reproduced a
retained denominator of (1+y)². The affine chart now uses
N'=scale*N+offset*D and D'=D, preserving the original pole without repeated
squaring. General projective chart behavior is unchanged.

The maintained witness completes 32 successive maps for each of two offsets,
checks independent closed-form values and degree-one denominators at every
step, and rejects y=-1 when rebinding every recipe. A zero-scale constant
image retains the same exclusion. Strict/approximate/strict policy scopes
consume certified results. All 51 tests in the five affected query/chart,
query derivative/fiber and SVG point replay targets passed with release,
all features and Rust 1.98.1. This measures retained denominator degree, not
a total work or memory bound. Downstream and full pre-push qualification
remain pending for the combined review changes.


The current degree-growth witness checks the original denominator guard after
each of the 32 maps under both offset choices. Its measurements concern the
retained denominator degree. [Affine query guards](tests/rational_query_guards.rs)

## Review: capability catalog capture integrity (P35-P37)

A deterministic rewrite after parsing reproduced a successful capability
report whose witness came from the original catalog while its digest and
archive came from the replacement. The driver now captures bytes once,
parses and hashes those bytes, archives that capture, and compares the final
catalog against the original digest. A changed catalog invalidates every
stage claim. This does not claim a filesystem lock or detection of an
unobserved change followed by restoration.

All 17 evidence-driver tests passed at the time of that fix, including the new capture race and the
existing changed-catalog/binary, missing/ignored/zero-test, failed build,
timeout and interruption controls. Source-attributed baseline and fixed
records retain the contradictory original report. The semantic fixture
catalog and its advertised geometry contracts are unchanged by this driver fix.


Four additional regression cases cover a fixture ID colliding with the build
log, retargeting a catalog symlink to different bytes, replacing the catalog
with a directory, and a run transcript naming a different test
from the one requested. The driver preserves both logs, rechecks the requested catalog path,
finalizes the report when the input disappears or becomes unreadable, and
requires the exact test name in the execution transcript. All 22 driver tests
passed in the follow-up audit. [Evidence-driver regressions](scripts/test_capability_matrix.py)

## Review: rational-image sign traversal (P4/P5/P8-P10/P18-P20/P35/P36)

Instrumentation reproduced 1, 13, 121 and 9,841 successful polynomial-sign
dispatches for identity-image depths 0, 2, 4 and 8. One query now shares its
successful signs across original guards and pulled-back numerators and
denominators. The same witness uses 1, 5, 9 and 17 dispatches and preserves
exact equality with the independent original x/(2+x) query.

The memo belongs to one query and policy, owns its immutable source points,
and uses exact polynomial structure plus positive storage identity. It cannot
establish inequality between different allocations. Ordinary leaf queries
allocate no memo. Failed or exhausted attempts do not become retained facts;
all entries are released with the query. The measured linear dispatch count
does not assert a total work, coefficient growth or heap-byte bound.

All 38 affected rational-image/form/guard, SVG point replay and internal
policy/guard unit tests passed in release with all features and Rust 1.98.1.
The original pole, negative-denominator, qualified-source, reached-budget and
larger-retry controls remain. One incomplete installer run was canceled and
one missing-wrapper compile failure was corrected before the passing run;
those records remain retained. Downstream and full pre-push checks are
separate combined-review gates.


The current regression pins all four observed dispatch counts. The trace counts
entry into polynomial-sign dispatch during construction of each successful
query. The subsequent exact comparison with the original query takes place
outside that measurement. [Identity-image witness](tests/rational_point_images.rs)

## Review: retained map ancestry and diagnostics (P2/P5/P18-P20/P26/P36)

Retaining every prefix of 128 and 512 rational translations of a selected
cube-root fiber reproduced 198,720 and 2,367,552 live heap bytes, respectively.
Immutable shared map ancestry uses 67,600 and 270,352 bytes on the same
workload. Live allocation counts changed from 1,281/5,121 to 1,153/4,609.
The maintained allocator witness also checks x=n+2 and y³=2 independently,
and releases the retained prefixes on a 128 KiB thread stack. An iterative
structural comparison preserves equality behavior; pointer equality supplies
only a positive identity shortcut. Bounds may still use a temporary linear
list of borrowed map references.

Exact native exports before and after this representation change are identical
for 4, 8 and 16 retained spans (4,828, 8,253 and 15,110 bytes). Re-import and
re-export preserve those bytes; separate existing replay tests retain semantic
checks. Heap accounting and wire size are distinct measurements. Neither
establishes a bound on arbitrary algebraic arithmetic or construction depth.

A bounded diagnostic writer reproduced field/value Debug output exceeding
2,048 bytes at each tested depth. Shallow diagnostics now use 98/179 bytes
at depths zero through three, while independent square relations validate
each dependent selection. Diagnostics retain kind, degree and coordinate
shape without recursively formatting parent fields or coefficients.

All 106 affected map, order, incidence, query, SVG replay and selected-field
checks pass with release/all features on Rust 1.98.1. Strict all-target,
all-feature Hypercurve/Hypersolve Clippy passes on MSRV 1.95.0. The first
Clippy attempt used 1.98.1, whose component is unavailable; that tool failure
remains recorded. Downstream integration, archive graph depth and full
pre-push qualification remain separate gates.


The current release witness reproduced 67,600/270,352 live requested bytes
and 1,153/4,609 blocks. It checks both orders of a noncommuting translation
and scale, and verifies both endpoints of every reloaded line against x=n+2
and y³=2 at the three archive sizes. The current diagnostic lengths are
113/194 bytes at depths zero through three. The regression checks the field
kind, defining coefficient count and value coordinate shape within the
2,048-byte limit. [Map sharing](tests/polynomial_map_sharing.rs) and
[selected-field diagnostics](../hypersolve/tests/selected_polynomial_join_retention.rs)

## Review: prepared ordered-field Sturm counts (P2/P4-P6/P8/P10/P35/P36)

Complete isolation rebuilt its signed remainder sequence 9, 19 and 19 times
for the retained degree-two, degree-three and repeated degree-six witnesses.
One operation-owned chain per temporary polynomial now requires 1, 2 and 2
preparations. Exact midpoint deflation discards that chain and prepares the
quotient anew. The requested subdivision counts remain 8, 17 and 17.
Independent root expectations and original-equation endpoint exclusions pass.

One shared signed-remainder recurrence serves retained chains and streaming
one-shot sign/count queries. The isolator retains the sequence's coefficient
vectors; this trades temporary storage for repeated arithmetic and does not
claim a total work or memory bound. The original equation, field authority,
positive scaling and per-chain remainder limit remain authoritative. Reached
refinement budgets publish no partial roots, and a larger retry succeeds.

The initial two-target reproduction captured both the preparation excess and
the separate SVG typed-error failure. Sixteen focused solver/SVG/adapter
checks then passed. All 155 broader affected checks also pass, including the
36 signed-root/ordered-field unit cases, selected-field discovery/replay,
polynomial regions and SVG consumers. Strict all-target/all-feature lints pass
for Hypersolve, Hypercurve and HyperBRep on MSRV 1.95.0. Tests used release,
all features and Rust 1.98.1. Full pre-push qualification remains pending.


The degree-two, degree-three and degree-six regressions now assert the
subdivision counts alongside the preparation counts. Each selector must
report exactly one distinct root, including the repeated-root case. A
reported exact root must equal both interval endpoints.
[Prepared-chain isolation witness](../hypersolve/tests/ordered_field_sturm_reuse.rs)

## Review: typed SVG arrangement failures (P6/P12/P14/P18-P20/P26/P35)

A cubic-cap import under actually reached zero/one root-refinement limits
returned a Geometry string instead of its exact BudgetExhausted blocker.
Boundary arrangement and union of imported regions now preserve SvgError::Exact;
the existing CSGRS adapter retains that cause as IoError::Construction.
Larger-budget import succeeds and its independent interior point remains
Inside after native export and reimport. Empty-document export documentation
now describes the existing zero-root graph and unit display viewport; the
historical ledger identifies the increment that resolved its earlier refusal.

The identity-Similarity endpoint regression already passed before production
edits. It retains structurally different, exactly coincident closing endpoints,
exports/reimports a filled triangle and proves the symmetric difference empty.
No structural-closure implementation was changed. Fourteen focused SVG and
adapter cases pass, alongside the broader 155-check solver/SVG run described
above. Final combined downstream and pre-push qualification remains pending.


The cubic import regression now checks the denied work kind and classifies
both lobes before and after native replay. At parameters 1/4 and 3/4 the
graph, a point halfway to the closing chord, and a point beyond the graph
give independent boundary, interior and exterior checks.
[SVG arrangement witnesses](tests/svg_arrangement_errors.rs)

## Review: quotient and oblique displacement compositions (P2/P6/P8/P9/P15/P18-P20/P26/P35)

The selected sqrt(2) component of (x²-2)(x-3) joins an independent cube root
of three. Division by x-3 succeeds locally even though that divisor has no
global inverse modulo the reducible equation. Native value replay preserves
q(x-3)=b and the original relation; a subsequent positive selection satisfies
z²+q=0. Replacing the quotient denominator with a correctly typed earlier
parent-field zero is rejected as ZeroDenominator. This new composition passes
without a production change. Its first fixture incorrectly treated every
cubic ancestor as the original relation; matching all original coefficients
corrects that assertion and retains the failing attempt in the evidence.

A degree-seven selected chord displacement is transported by the oblique
similarity (3,-4;4,3) and translation (2,-1), then reloaded from exact SVG.
Independently constructed selected coordinates prove both endpoints and a
midpoint. Incidence, splitting, another replay and explicitly lossy finite
projection succeed under strict/approximate/strict scopes with certified
consumed decisions. Projected values never supply an exact incidence decision.
All 11 selected join-retention and 15 SVG point-replay cases pass. Broader
composition coverage and the archive sharing/depth fix remain separate work.

The December review follows the oblique displacement through its second SVG
replay. Each split piece must retain both oriented endpoints. An independently
constructed point displaced vertically from the midpoint by 2⁻⁸⁰ has no
incidence. The finite projection consumes the reloaded pieces.

## Review: shared BRep dependencies and depth admission (P2/P5/P6/P15/P18-P20/P26/P35/P36)

Repeated selected chord displacements reproduced exponential inline archive
expansion: depths three/six used 16,547/129,667 bytes. Version 15 interns point
and generated-chord definitions in the existing selected graph, reducing the
same outputs to 5,088/7,707 bytes. Independent endpoints and midpoint incidence
retain exact meaning; deterministic re-export is checked separately. Typed
backward references reject cycles, missing definitions and wrong node kinds.
Original selectors, denominator guards and construction relations are replayed.

A sixty-four-level selected-root graph overflowed a 256 KiB thread stack despite
JSON nesting of only eleven. Metadata now checks logical selected-definition
depth before scalar decoding. Default limit 64 rejects observed depth 65,
including a malformed scalar behind the gate; retry with depth 256 on a 2 MiB
stack completes the original graph. A twelve-level graph completes import,
export, validation, exact comparison and drop on the smaller stack. These
measurements do not bound every construction graph, total work, heap or stack.
The graph retains one depth integer per definition during admission.

The explicit 14→15 migration preserves the three original cone fixtures apart
from their header. Inline definitions remain valid in version 15; canonical
export interns them. Exact quota tests count definition records and encoded
reference occurrences. Existing forged-selector tests now follow the shared
definitions and preserve their typed-error expectations. There is no version-14
compatibility reader; the archive contract documents the migration and limits.

All 684 HyperBRep all-feature tests, 127 downstream IO tests and 23 minimal
archive tests pass in release with Rust 1.98.1. Strict all-target Clippy passes
for all/minimal features on MSRV 1.95.0. WASM library checking and strict Clippy
pass on installed stable. Explicit 1.95/1.98 WASM attempts lacked the target
component; those failures remain recorded. Documentation with warnings denied,
formatting and whitespace checks pass. The initial full run's five fixture
failures and the later inline surface assertion are retained with their fixes.
Full combined workflow qualification and publication remain pending.

The oblique displacement composition above also passes through the public
HyperBRep archive: independently derived selected endpoints and midpoint,
incidence, splitting, a second exact replay and finite projection under
strict/approximate/strict policies. Display coordinates never supply the
incidence or splitting proof. This adds a consumer witness without a new
geometry algorithm; the existing implementation ledger records this increment.

The December archive witness checks the same off-chord point and all four
oriented endpoints after reloading the split. The metadata visitor follows
backward references when computing the longest dependency path. Definition
replay checks that each reference exists and has the required type.

## Polynomial finite projection and whole-branch SVG replay (2026-10-29)

On `eb7ab943b1`, direct finite projection and the original chamfer SVG
fixture fail as unsupported. Selected graph branches now obtain certified
whole-arc boxes from an exact interior fiber and nonzero polynomial edge
signs. Guarded maps transport those boxes; exact capsule tests verify the
actual emitted binary64 chords. Exact source definitions remain authoritative.
The witnesses include waves missed by endpoint/midpoint sampling, singular
endpoints, selected trims, maps, reversal, exhausted-budget retry and a
quantization limit that must remain undecided.

SVG records retain source equations, domains, topology/evaluation controls,
selected branch ordinals, exact parameter dependencies, maps and traversal.
Replay rebuilds topology and checks all definitions, including unused ones.
Invalid selectors, source references, topology limits and shared-budget
exhaustion remain typed through CSGRS. Exact trim bounds separate disconnected
components before general incidence. Native SVG replay retains an uncut
original native line and its provenance after the same arrangement checks its
complete source range; ordinary construction keeps its established publication; analytic parallels and selected chords keep their existing carriers. Holes, disconnected material, exact
XOR, empty continuation and deterministic output are checked separately.

All 17 affected implementation qualification groups pass; six further checks
correct and regenerate the original projection capability receipt without
changing implementation bytes. The implementation checks include
2,029 Hypercurve owner tests,
18 existing CSGRS export/replay tests,
2 new typed adapter tests, native BRep
replay, BRep IO, graphics, strict MSRV Clippy, minimal builds, docs, fuzz checks
and the selected capability matrix. The focused source run also completes
the unchanged original and isolated-trim fresh-process fixtures within their
180-second external caps. Raw records preserve individual timings, peak RSS,
unsuccessful candidates and ignored-test counts.

Evidence: `docs/evidence/2026-10-29-hypercurve-closure-polynomial-svg-replay`, SHA-256 `5b5409589a07d1712338c656e47827ccc10c678662c355d982dd618219f82e4f`. Default polynomial display limits
are depth 128 and 65,536 attempted boxes per path, with up to 512 refinements
per scalar enclosure attempt. These are not total-work or memory bounds.
General algebraic topology, nonzero implicit offsets/fillets, the original
repeated polynomial chamfer and complete pre-push qualification remain open.

The December review checked the parabola y=x²−1/2 against each emitted
binary64 chord. Its secant error on [a,b] is at most (b−a)²/4. The source
still splits exactly after display projection. Separate fixtures exercise
maps, reversal, singular endpoints, budget retry and fresh-process SVG replay.

## Repeated selected polynomial chamfer (2026-10-29)

The original second chamfer of the elliptic path now completes in
63.20 seconds in its unchanged 180-second external
envelope, including the recorded Cargo invocation. Its exact squared setbacks,
generated-line collinearity and traversal, original cut-parameter reuse and
four-piece connectivity assertions pass. Earlier timeout and typed unsupported
outcomes remain preserved; this is a completion result, not a matched speedup.

Generated normalized chord points now expose queries over their shared selected
source field, with one positive speed relation `s^2 = dx^2 + dy^2`. The original
procedural construction remains authoritative. Both coordinates and endpoint
queries share successful derived values; policy mismatch and exhausted work
are checked before reuse. Failed attempts do not enter the cache. Tests cover
signed tangent and normal setbacks, reversal, translation, explicit origins,
zero distance, original denominator guards and fresh-process native SVG replay.

All four focused groups and all 27 affected qualification groups pass.
The latter include full Hypersolve (1,304 passed),
Hypercurve (3,031 passed), CSGRS
(693 passed), six downstream suites, strict MSRV
Clippy, minimal builds, strict docs and fuzz checks, allocation lifetime checks,
the capability matrix and hygiene. Logs retain ignored-test counts. Evidence:
`docs/evidence/2026-10-29-hypercurve-closure-selected-chord-composition`, SHA-256 `0e16db489d3a194f55c9d7763a8ab6ae21184fe6ce7d4f5be0969cc003967ca3`. These are local admission checks; full pre-push
qualification and package publication are separate.

This establishes the named two-chamfer path and query corpus, not arbitrary
implicit offsets, fillets or universal finite composition. A separate probe on
an exact direction of size `2^-1100` reproduces a pre-existing zero-distance
bounds/export blocker; its unchanged owner and follow-up are retained in the
record. That gap is not credited as completed by these tests.

The December regression checks all three oriented junctions and both outer
endpoints after the second chamfer, alongside the exact squared setbacks,
selected cut, collinearity and progress on the original generated chord.

## Zero-distance chord bounds (2026-10-29)

This closes the separate bounds/export gap recorded by the preceding selected
chord admission. On clean `6296155cf7`, both new tests fail with `Ordering`
for a nonzero direction `(2^-1100, 2^-1100)`: the original line exports, while
a zero-distance displacement requires an unnecessary unit direction. After
source and policy validation, bounds now translate the original endpoint or
explicit origin enclosure directly when the distance is exactly zero.
The original definition remains authoritative and nonzero-distance guards
remain unchanged. No new cache or retained carrier is introduced.

Tests cover rational and selected cubic coordinates, both directions and
endpoints, reversal, explicit origins and translation. Fresh-process SVG replay
retains the original source and displacement, checks exact source endpoint
identities, and exports again. Bounds use the independent zero-distance
identity; display coordinates and serialized bytes are not equality oracles.

All 21 affected groups pass on the combined source after `d31ef199c3`,
including the new and prior displacement witnesses, the original repeated
chamfer within 180 seconds, full Hypercurve (3,033
passed), modeling export consumers, six downstream suites, strict MSRV Clippy,
minimal builds, strict docs/fuzz checks and the selected capability matrix.
Logs retain ignored-test counts and local timing/RSS samples. Evidence:
`docs/evidence/2026-10-29-hypercurve-closure-zero-chord-displacement`, SHA-256 `d9478cf7445392d7d2db9e84efa8e0ca6516fd20f28d041aafb3b49b70833930`. Original failures and source attribution are
retained. General implicit closure, nonzero tiny-source normalization and full
pre-push qualification remain separate.

## Repeated polynomial support through consumers (2026-10-29)

Polynomial branches retain their original defining equation, selected fibers
and factor powers through restriction, reversal, maps and native replay.
Differentials, incidence, component quotients and projection use the owner's
checked reduced support. Defining exponent remains separate from winding and
local singularity or intersection order. Native SVG and BRep encoding retain
the original polynomial and reconstruct factor evidence without trusted flags.

Eight curve witnesses cover repeated graph jets, circle events, mixed-power
overlaps and contacts, region admission and reconstruction, fresh-process SVG,
rational quarter-circle overlap, algebraic selected-chord cuts and a chamfer
whose generated line is queried again. Five original downstream witnesses
failed before the consumer changes; their original inputs and assertions remain.
The existing repeated-chamfer hard case also passes its unchanged 180-second
envelope. Plane/tensor sections retain even/odd defining exponents, validate
both pcurve images after cold replay and accept later intersections. Exponent
parity describes the signed plane value only along regular open arcs with both
sides in the parameter domain; it does not establish transversality.

All eight focused groups and all 24 affected qualification groups pass.
The latter include full Hypersolve (1,312 passed),
Hypercurve (3,039 passed), CSGRS
(693 passed), six downstream suites, strict MSRV
Clippy, minimal builds, strict docs and fuzz-target checks, allocation lifetime
checks, the capability matrix and hygiene. Counts are harness-reported passes;
logs retain ignored counts. The matrix verifies 361
advertised outcomes, including explicit blocker witnesses. Evidence:
`docs/evidence/2026-10-29-hypercurve-closure-polynomial-multiplicities`, SHA-256 `b71cabb2d4267a8bfe032a6f09fe06b479ed2b5f90b40eb0a22cd2310c37e0b3`. These local admission checks do not establish
full pre-push qualification or complete general algebraic operation closure.

This completes the named rational finite-fiber multiplicity corpus. General
implicit offsets, fillets, algebraic coefficients, vertical components and
curved solid operations remain open. The parallel tiny-source zero-distance
correction is not included in this source. Failed experiments, compile-only
attempts and the interrupted review run remain in the evidence record.

The December integration review exercised the zero-distance and repeated-support
fixtures together. The two cold BRep section tests now require a receipt from
the child after it revalidates both pcurves and recuts the single restored edge.
The selected model replay helper transfers these archives through stdin.

## Empty polynomial sources through consumers (2026-10-29)

Empty first-coordinate polynomial topology now enters the native curve set,
retains its original equation and domain for reconstruction, and accepts further
fiber queries. Three rational tensor patches with exact heights `u^2+1`, `u-3`
and `(u-2)^2` over `[0,1]^2` are disjoint from the zero-height plane. Both operand
orders return successful empty sections. A fresh process validates each native
archive, repeats the queries, applies a nonsingular affine map, saves/reloads
and queries again. Exact sign expectations establish disjointness independently;
deterministic serialization is checked separately. The child-test selector was
audited on the qualified binary to exclude a zero-test successful exit.
The maintained fixture now requires a confirmation from each child after
its transformed archive passes both intersection orders.

All eight focused groups and all 24 affected qualification groups pass.
The latter include full Hypersolve (1,311 passed),
Hypercurve (3,032 passed), CSGRS
(693 passed), six downstream suites, strict MSRV
Clippy, minimal builds, strict docs and fuzz-target checks, allocation lifetime
checks, the capability matrix and hygiene. Counts are harness-reported passes;
logs retain ignored counts. The matrix verifies 354
advertised outcomes, including explicit blocker witnesses. Evidence:
`docs/evidence/2026-10-29-hypercurve-closure-empty-axis-topology`, SHA-256 `87bc3fab2d2ee245cab8b2877f1966e8eeeb563b01c54c60d6679f86d79b447c`. These local admission checks do not establish
full pre-push qualification or complete general algebraic operation closure.

Original topology/boundary tests and the repeated-chamfer hard case are retained;
the latter still passes its unchanged 180-second envelope. Compile-only failed
probes and the incorrect new budget expectation remain in the evidence record.
Actual vertical components, arbitrary algebraic coefficients and general
implicit operations remain open. The independent multiplicity and zero-distance
changes are not included here. No full-solid or performance claim is made.

## Dilation of regions with holes (2026-10-30)

Closure-plan corpus item: holes, disappearing features and canonical empty
identities (P12-P14, P17-P19). On `08556d2d10`, positive `CurveRegion2::offset`
used the raw boundary walk for every region. A hole whose inward parallels
cross keeps its orientation after trimming, so winding regularization kept it.
An annulus dilated by its hole radius failed with a topology error; dilated
further it kept a reversed hole (area 20 pi instead of 81/4 pi). Square, slot
and cut-corner holes stayed open past their half-width, and a dumbbell hole's
channel never closed. These were wrong answers, not blockers. Material erosion
past the inradius and a closing slot in a material loop were already correct.

Positive offsets of regions with holes now apply the exact boundary bands by
union, as contraction applies them by difference. Two exact certificates keep
the walk for holes that provably survive: one supporting circle with
`r^2 > d^2`, or a strictly convex polygon whose shifted edges all keep positive
length. Undecided signs fall back to the bands. Bands for every hole cost 6-28
times the walk on surviving holes; with the certificates the measured circular,
square and annular cases match the base within noise.

Seven witnesses in `tests/disappearance_chains.rs` compare against
independently authored exact regions, including lobe boundaries with `sqrt 2`
and `sqrt(5)/2` endpoints. Four fail on the base; three controls (empty
composition, a vanishing disconnected component, corner styles on a surviving
hole) pass on both.

Final checks on `9617bf0eac`: formatting; strict Clippy with all targets and
features on 1.99.1 (Hypercurve, HyperBRep) and MSRV 1.95.0 (Hypercurve); the
full Hypercurve release suite (3,063 passed, 34 existing ignored); HyperCircuit
(105) and HyperDRC (1,670) release suites; the capability guard tests and all
seven new capability rows. Evidence:
`docs/evidence/2026-10-30-hypercurve-closure-hole-dilation`, SHA-256
`83b0fba114b363ac0abe6d581361b400127e8c2613d509858ec6a7cab34e0ddb`.

An elliptical hole (the unit disk scaled by 2 along x) also stayed open on the
previous source when dilated by its minor semi-axis. Its witness checks closing
at 1 and 3/2 against authored regions, and surviving holes at 1/4 and 3/4,
where nonrational parallels form swallowtails, through exact Boolean identities
with the separately eroded ellipse.

At exactly the smallest radius of curvature, 1/2, the inner parallel's cusps
fall on the half-arc endpoints at `(+-2, 0)`. Both the ellipse eroded by 1/2 and
the framed hole dilated by 1/2 failed with `Invalid(Offset, RationalBezier,
Topology("parallel supporting-line root lies outside the unit domain"))`: the
band chord meets the parallel at that cusp, the pointwise derivative scale
`1 - d k` vanishes there, the tangent sign was undecided, and the two-sided
neighbor fallback has no exterior side within the retained range. Such a root
now asks the range's singularity analysis whether every parallel cusp and
source singularity lies at a range end. If so, the interior scale sign is the
one-sided limit at the cusp, and the contact is classified from the source
tangent exactly as at an ordinary endpoint; otherwise the previous outcome
stands. A first version that always used the interior sign was wrong where
the queried range contains interior cusps:
`selected_parallel_arrangement_splits_interior_cusps` regularized to an empty
region. It was replaced before commit. The witness adds distance 1/2.
Evidence: `docs/evidence/2026-10-30-hypercurve-closure-ellipse-endpoint-cusp`,
SHA-256 `1871b1142e2918a157c88f13bc462328b92bb5a9256bf1adf9c7452d7f145862`.

Exact SVG replay of these outputs preserves the set: the ellipse-hole dilation
by 1/4 and the dumbbell dilation by 3/2 both replay with an empty symmetric
difference, and the replayed ellipse result erodes further. Dilating the
replayed dumbbell result by another 1/2, where each lobe collapses exactly,
was `Blocked(Offset, Line, RealSign)`, while the same dilation of the
unreplayed region succeeds with one loop. The cause was the joins' circle
certificate, not scalar sharing. Each join is a rational quadratic that
retains its circle (center, radius squared, tangent contacts); the graph wrote
only the native controls and weights. Without the circle, further offsets of
the replayed joins used general conic machinery: the undecided contact
comparisons held scalars of 1 to 128 MB once serialized. Interning decoded
scalars or whole points by their bytes did not help. Recognizing the circle
again from the controls gives center expressions of about 500 KB and stays
blocked. Attaching the original center and radius alone, without tangent
contacts, completes the dilation.

Graph tag 31 now carries a circular rational quadratic with its center and
radius squared. Replay re-establishes the circle only after proving that the
homogeneous parameterization satisfies `|X - cW|^2 = r^2 W^2` identically: five
exact zero tests on the degree-four Bernstein coefficients, and `r^2 > 0`. A
refuted certificate is malformed input; an undecided one is a typed blocker.
`replayed_circular_joins_support_further_offsets_through_collapse`
(`svg_region_replay`) replays the 3/2 dilation, dilates it by 1/2 and compares
with one dilation by 2; it fails on the previous source with the blocker
above. Tangent contacts are not serialized: they reference parallel
constructions that would need their own checked records, and this witness
does not need them. Version 3 single-path metadata still writes native
controls only. HyperBRep's `RawPcurve` likewise stores a rational
quadratic's controls and weights only, so its persistence drops the circle
too; no HyperBRep operation witness consumes the circle yet.
Evidence: `docs/evidence/2026-10-30-hypercurve-closure-replayed-circle-certificates`,
SHA-256 `c614c3ad18e784cb1f82867124ddc401e19ac475f554f82d284774bb9eed5dc3`.

Open: holes that are neither circular nor convex polygonal, and curved
non-circular holes, take the slower band route even when they survive; their
cost on larger workloads is unmeasured. The ellipse above supplies a
conic-hole disappearance chain. Broader Bézier and implicit-hole families
remain open. The annulus fixture checks the exact surviving outer and inner
radii as well as area. The corpus also covers invalid miter options on
canonical empty regions at positive, negative and zero distance, and an
island meeting its shrinking hole (`island_meets_its_shrinking_hole`).
Pairing other invalid operands with an empty region remains a separate
coverage obligation.

## Exact replay of retained Bezier ranges (2026-10-31)

Exporting the ellipse `x^2/4 + y^2 <= 1` cut by `x <= 1` and chamfered with
chord setbacks 1/8 failed with "exact SVG metadata does not encode this
generated curve definition". The chamfer meets the ellipse at an algebraic
parameter, so the remaining arc is a `RetainedBezier` fragment: a native source
conic and an exact range in its own chart, with no native subcurve. Graph tag 32
writes the source as a native record and both boundaries as parameter
references; import checks the source family and that the range is ordered
inside `[0, 1]`, then rebuilds the piece with `split_at_parameters_refined`, the
splitter that created it. `replayed_chamfered_ellipse_keeps_its_retained_arc_range`
(`svg_region_replay`, 15 s) checks an empty symmetric difference after replay,
a further difference against the original, and a further dilation containing
the replayed region; it fails on the previous source with the export error.
`graph/retained_bezier_tests.rs` replays forward and reversed pieces at the
root of `2t^2 - 1` and rejects descending, empty and out-of-chart ranges and a
line source.

Open: exporting that region's 1/16 dilation, and the filleted chains, fails with
"exact circle replay requires a retained chord-normal frame" for generated round
joins. An XOR between the dilations of the original and the replayed region is
`Blocked(Boolean, RationalBezier, Ordering)`, although each dilation completes.
Evidence: `docs/evidence/2026-10-31-hypercurve-closure-retained-bezier-replay`,
SHA-256 `9225b74939384ce6927e3c82d58ec82a7970a864b9738dc9c5f258463d01326a`.

## Closing a chamfered ellipse dilation (2026-10-31)

Closure-plan fixture "noncircular ellipse offset: cut, fillet or chamfer, then
reoffset". The unit disk scaled by 2 along x is dilated by 1/2, cut by x <= 1,
and chamfered at one cut corner with chord setbacks 1/8. Dilating that region by
1/16 takes 0.7 s, but eroding the result by 1/16 did not finish in 30 minutes.
The region is convex, so the closing must equal the chamfered region. Without
the chamfer, the cut region closes in 22 s and the filleted one in 30 s. The
plain ellipse cut at x = 1 and chamfered closes in 61 s; a circle analogue in
0.6 s.

The dilation keeps the chamfer edge as a normal offset of the chamfer chord,
but no boundary junction shares one point object between adjacent fragments.
Erosion builds one band per span, so each smooth junction yields two coincident
normal connectors with different endpoint representations: a selected-circle
point on the round join, and a chord-parallel point on the edge. The edge's band
offset composes back to the chamfer chord as zero-distance parallel points.
No structural relation links these, and the chord pair kernel refines
recursive-quadratic signs that are zero or costly
(`pair_sides_by_refinement` -> `recursive_support_tangent_cross_sign`).

Rejected: returning the source chord when composed distances cancel exactly in
`parallel_left_retained`. Together with sharing algebraic selected-circle
junction endpoints in `share_exact_offset_band_endpoints`, it completes the
closing exactly in about 300 s. But it breaks three existing fillet tests that
require the +1 then -1 round trip to stay procedural, and slows the plain-ellipse
case to 76-78 s. Sharing alone does not finish within 900 s. Neither change is
committed. The chain needs retained junction identity in regularized
boundaries, or band connectors that carry their normal-line relation to the
span tangent. Even then, single pairs over these fields take 5-50 s, which is M2
cost work. Evidence: `docs/evidence/2026-10-31-hypercurve-closure-chamfer-closing-gap`,
SHA-256 `ba2d77dd9550c6ba3d0ba11e69c5770dfd0010fdfebb8758122849f3dbf8cd27`.

Resolved by "Closing a chamfered ellipse dilation: connector identity
(2026-11-02)" below.

## Parabola offsets and their rational reparameterization (2026-10-30)

Closure-plan corpus item "parabola offset: known rational reparameterization
versus procedural definition; Boolean and replay". For `C(t) = (t, t^2)`,
`t = (u^2 - 1) / (4u)` makes `1 + 4t^2` a square, and the unit left normal is
`(1 - u^2, 2u) / (u^2 + 1)`. `tests/parabola_offset_identities.rs` uses the
segment `t in [-3/8, 3/8]` (`u in [1/2, 2]`, end normals `(+-3/5, 4/5)`). The
procedural parallels at -1/4 and 1/8 evaluate exactly to the closed form at
thirteen rational parameters. Points at distance 1/4 along each closed-form
normal lie on the 1/4 dilation of the region under the segment's chord, with
nearer points inside and farther points outside. The convex disk identities
hold for offsets of 1/8 and 1/4. After version 5 replay, the 1/8 dilation
supports a difference, a union and an erosion back to the source. All pass on
the current source in well under a second; no source change was needed.
Perturbing the closed form by 2^-40 or moving the expected boundary to 1/5
fails the evaluation and normal tests.

Not established: an exact overlap correspondence between the procedural
parallel and an independently authored degree-six rational curve of the same
image; parabola offsets with cusps (distance beyond the vertex radius 1/2);
chamfers and fillets on these outputs.

## Pythagorean-hodograph region offsets (2026-10-30)

Closure-plan corpus item "PH curve offset: exact rational specialization
equals retained parallel; repeat offset with both orientations". The region
bounded by the PH cubic `P(t) = (t - t^3/3, t^2)` and its chord is convex, so
disk offsets obey exact identities. `tests/repeated_offset_identities.rs`
checks that two dilations by 1/8 equal one by 1/4, that closing by 1/8 returns
the region, and that dilating by 1/4 then eroding by 1/8 equals dilating by
1/8. It also rebuilds the 1/8 dilation from the materialized rational PH
offset, the chord moved along `(-3, 2)/sqrt 13` and two round joins, and finds
an empty symmetric difference with the procedural result. Both pass on the
current source in about a second; no source change was needed.

Open: eroding the 1/16 erosion by another 1/16 did not finish within 10
minutes. A sample sits in `RecursiveQuadraticValue::sign` through the dense
two-radical leaves of section 1, reached from algebraic chord/rational pair
intersections while the second erosion's band difference is built. The
erosion-composition identity therefore remains unqualified for this region.

Rejected: composing repeated round offsets at region level. Recording each
round offset's source and distance and recomputing a further same-sign round
offset from the source by the summed distance is an exact set identity and
removes this stall. A trial run of the release suite showed it bypasses the
second offset in at least eleven existing tests that deliberately offset
generated geometry again, among them
`repeated_region_offsets_compose_retained_exact_parallels_under_both_policies`
and `repeated_round_erosion_composes_with_a_single_erosion`; those checks of
output reuse would pass without exercising it. The stall belongs to the
consumption of generated parallels and corners, which a shortcut would hide
rather than fix. Evidence for this section, including the rejected patch:
`docs/evidence/2026-10-30-hypercurve-closure-coefficient-limits-and-ph-offsets`,
SHA-256 `ec3646428eada106e37ebdd690544487843ea60119033adc5af7a4d04282a5ac`.

## Review: probe contacts, nested displacements and composed chains (2026-10-31)

**Probe-contact regressions.** With the source half of `0a0ada8846`
reverse-applied, all three `polynomial_probe_contacts` tests still pass, so
they do not guard that fix. Two independent protections now cover the same
property: the crossing loop from `0a0ada8846`, and a later guard from
`70cccec462` that sends any uncertified contact to another probe before the
loop. Removing either alone changes no result. Removing both makes the
tight cubic's original corner probe `y = 2x` report Outside for `(1/2, 1)`, yet
the three integration tests still pass, because axis probes and ray
classification decide first.

Two library tests now replay each probe candidate alone through a test-only
candidate selector: none of the 16 indices may misclassify the parabola, its
reversal or either cubic, at least one must decide each, and the original
`y = 2x` probe must refuse its odd-order contact. Both pass on this revision
and with either protection removed; both fail with both removed. A probe
dump shows the original cubic and parabola probes meet contacts that are not
certified transverse and have no tangent cross.

**Nested chord displacements.** Extending the archive test from depths 3/6 to
16 took 1134 s. Phase timing showed construction alone was exponential (layer
14 at 197 s, doubling per layer), with three separate tree expansions of the
two-node-per-layer construction DAG:

1. `BezierAlgebraicChordParallelPoint2` conservative bounds refined both source
   endpoints at every layer. Strict-scope outcomes are now kept on the shared
   pair allocation, keyed by endpoint, refinement steps, locality and policy
   (at most 64 entries). Deterministic unavailable outcomes are kept, since
   local bounds are commonly unavailable; budget exhaustion and anything
   computed while exhausted are not, and approximate-capable scopes always
   recompute so their consumed decisions are observed.
2. `uses_selected_field` re-walked `point_retains_joint_field` through every
   layer on each line construction. The structural answer is now computed
   once per pair.
3. Strict definition replay validated each source's definition per path.
   Sources are now replayed once per top-level replay, memoized by
   `replay_storage_key` (now available without the `svg` feature) while the
   memo holds each key's point alive. Selector, denominator, similarity and
   incidence checks of each construction still run.

Sixteen layers now build in 0.12 s and replay in 0.12 s; the wire sizes
5088/7707/16437 bytes are unchanged. A new thirty-two-layer test builds the
chain, receives the typed `DependencyDepth` refusal (limit 64) by default, and
replays the exact endpoints `(β, 32)` and `(β + 1, 32)` with a depth limit
of 256. Here β is the root of `2β⁷ = 1` selected in [3/4, 1]. The logical
depth is 65. Construction through 48 layers stayed under 0.15 s, so growth is
linear in these measurements, which do not bound other construction graphs.

**Composed chain.** `selected_chord_displacements` now maps a left-normal
displacement of a selected-field chord (distance 1/8, translation (2,-3))
through the orientation-reversing similarity `(x,y) -> (1-2x, 2y)`, checks the
image is the right-side displacement by 1/4 translated by (-4,-6) through
exact cross, dot and squared-distance relations, chamfers the image corner with
setback 1/16 and checks it equals the image of the original chamfer with
setback 1/32, then exports SVG and repeats the relations and chamfer in a fresh
process.

Verification on this revision, Rust 1.99.1 release, `--all-features
--locked`: Hypercurve 3082 passed (34 existing ignored), HyperBRep 687,
Hypercircuit 354, HyperDRC 1670, all with no failures (before the probe
tests and the helper gating below). Strict Clippy without the `svg` feature
first failed on the chain test's ungated helpers; after gating them, strict
Clippy on all targets passes for Hypercurve and HyperBRep with all, default
and no default features, formatting passes, and the probe, chain and
probe-contact targets pass.

The complete pre-push matrix then passed on `b2a8c1ac5c`: all 328 command
groups, including 131 workflow groups, 196 strict Clippy groups and the security
audit, plus 13 ASan campaigns with mutation evidence that started from an empty
fuzz state. Evidence: `docs/evidence/2026-11-01-hypercurve-closure-review-validation`,
SHA-256 `022946f2607e6e1f22d7c2d692e6d88fc69fe12b2980d2070cc72d5a0bbf7586`.

## Review: cross-source arithmetic sign scopes and an off-diagonal chain (2026-11-01)

**Arithmetic pullback.** An outside review traced from the source a path that
`7a8e04b545` missed. Cross-source `add`, `subtract` and `multiply` align their
operands through `common_point_form_sources`, then `point_form_source`. That
path pulled a query back through each rational image with
`RationalPointImage2::pullback`. Each pullback validated the image guard in a
fresh `PointSignScope`, which re-proved every ancestor guard, so successful
traversal was quadratic in image depth. A new dispatch-count test,
`nested_identity_image_arithmetic_uses_linear_sign_dispatch`, reproduced it.
It combines a query on `n` nested identity images with a query on the
original source. Before the fix, each operation took 1, 11, 37 and 137
successful sign dispatches at depths 0, 4, 8 and 16 (`n(n+1)/2 + 1`).

The pullback now runs in one scope, shared by both operands, and rechecks each
image's original policy and guard there. This is the same structure as
`rational_form_parameter`. The original pole and policy checks remain at every
level, and exhaustion is still reported, never retained. The counts are now 1,
5, 9 and 17, the same as the bounds and comparison counts. The test also checks
the exact sum, zero difference and product. The unused
`RationalPointImage2::pullback` was removed.

**Off-diagonal chain.** The earlier reflection witness used a diagonal map.
`swapped_reflection_of_explicit_origin_displacement_replays_then_chamfers`
uses `T(x, y) = (2y + 3, 2x + 1)`, which swaps the axes, scales by 2 and has
determinant -4. It applies `T` to left-normal displacements by 1/8 with
explicit origins `(3, -1)` and `(5, 4)` and translation `(2, -3)`. In the image
it checks:
- each point minus `T(origin)` minus `(-6, 4)` has squared length 1/16;
- that offset is orthogonal to the image line and on its right;
- a chamfer with setback 1/16 has chord ends at squared distance 1/256 from the
  corner;
- that chamfer equals the image of the original chamfer with setback 1/32.
It then exports SVG and repeats the relations and the chamfer in a fresh
process.

Verification on this change, Rust 1.99.1, `--locked`:
- strict Clippy (`-D warnings`, all targets) passes for Hypercurve with all,
  default, no default and `dispatch-trace` features;
- release `--all-features` tests: Hypercurve 3086 passed (34 existing ignored),
  HyperBRep 687, Hypercircuit 354, HyperDRC 1670, with no failures;
- formatting passes.

The complete pre-push matrix then passed on `1e7847896b`: all 328 command
groups, plus 13 ASan campaigns with mutation evidence that started from an empty
fuzz state. That revision also covers the receipt-only push `61bb34b610`. Evidence:
`docs/evidence/2026-11-02-hypercurve-closure-arithmetic-scope-validation`, SHA-256
`78fd4105b130cca49c0f645fda961228164a77bb5a968e8bccf2890bf34cdae8`.

## Closing a chamfered ellipse dilation: connector identity (2026-11-02)

This resolves the stall recorded in "Closing a chamfered ellipse dilation
(2026-10-31)". On `d92fc4be9b` the chamfer variant still did not finish in an
hour. Stack samples and gdb counts showed a single tangent-cross sign in the
erosion's band arrangement, running through the recursive norm.

The erosion builds the same normal connector twice at the chamfer's junction
with the ellipse offset:
- from the round join's cusp-semicircle band;
- from the chamfer edge's band, whose composed displacement is exactly zero.

The two copies have unrelated endpoint representations, so the arrangement had
to prove their zero tangent cross and zero endpoint sides by refinement. Two
changes, both required, remove that:
- **Zero-displacement identity.** A chord-parallel point with structurally
  zero composed distance and translation is its displacement origin
  (`CurvePoint2::zero_displacement_origin`). The pair-side kernel's endpoint
  equality and `same_point` use this identity. The procedural representation
  is kept, so the round-trip fillet tests that rejected returning the source
  chord still pass.
- **Tangent-junction sharing.** `share_exact_offset_band_endpoints` now also
  shares the certified offset endpoint of cusp-semicircle join fragments, and
  of algebraic points. The tangent-junction proof makes the ends exactly equal,
  so representation is not a precondition.

Either change alone still reaches the recursive norm, about 230 s per pair.

Release timings, with each closing exactly equal to its input:

| Variant | Before | After |
| --- | --- | --- |
| chamfer | did not finish in 60 min | 274 s |
| chamfer and fillet | did not finish in 300 s | 279 s |
| cut only | 21.7 s | 14.9 s |
| fillet only | 30.3 s | 13.1 s |
| plain-ellipse chamfer | 61 s | 23.1 s |
| circle analogue | 0.6 s | 0.6 s |

The remaining time is spread over cusp-fragment regularization probes,
cusp-semicircle chord intersections, retained parallel contacts and pair sides.
That is M2 cost work, not a stall, and the ordinary completion envelope for
this chain stays open at about four and a half minutes.

Coverage:
- `cancelled_chord_displacements_are_their_source_endpoints` (unit test with
  a dispatch-trace path check);
- the ignored slow regression `chamfered_ellipse_offset_closing_returns_the_input`,
  which passed in 243-248 s.

Validation:
- release `--all-features` suites: Hypercurve 3,087 passed (35 ignored),
  HyperBRep 687, Hypercircuit 354, HyperDRC 1,670;
- strict Clippy on the four Hypercurve feature sets;
- formatting.

Evidence:
`docs/evidence/2026-11-02-hypercurve-closure-chamfer-closing-identity`, SHA-256
`4bd819c29e47a46cad0362357108154f14066561f2fadffbebc899247a412d95`.

Pre-push campaign on `57515fe506`, recorded in
`docs/evidence/2026-11-02-hypercurve-closure-chamfer-identity-validation` (SHA-256
`e63f643847b8d6294bbf1b47ecaa821a6e126cf296f800f7113156c8bb7bee45`):
- all four normal phases passed: 16 quick, 196 lint, 101 workflow and 2 release steps;
- the directed ASan fuzz-smoke step failed. `jacobi_epsilon` seeds `[21, 2, 173, 155, 1, 1]`
  and `[8, 127, 94, 2, 1, 3]` exceeded or approached the 10 s per-input limit under unrelated
  host load. That target's code is unchanged from `1e7847896b`, where both seeds passed.

`main` was fast-forwarded to `57515fe506` with the owner's authorization despite that failure.
Open: `jacobi_epsilon` has little headroom. Even under the same load, the timeout seed alone took
10.4 s with ASan. It needs a quiet-host rerun, or a cost reduction in the epsilon evaluation path.

## Review: direct point bounds through nested images (2026-11-02)

An outside review traced from the source a path that the arithmetic and
rational-form fixes did not cover. Direct `CurvePoint2::bounds()` reaches
`RationalPointImage2::bounds`. That method validated its guard, then enclosed
its source through the general dispatcher, which validated the next image
again in a fresh `PointSignScope`. Each validation re-proved every remaining
ancestor guard, so the traversal was quadratic in the image depth.

The new test `nested_identity_image_point_bounds_use_linear_sign_dispatch`
calls `point.bounds()` on `n` nested identity images. It checks that each box
equals the source point's box and that the image coincides with the source.
On `e83de9ee8c` it took 0, 10, 36 and 136 successful sign dispatches at depths
0, 4, 8 and 16 (`n(n+1)/2`), and failed its linear limit at depth 16.

The top image's validation already proves the guard of every direct image
ancestor, once each, in its one sign scope. The enclosure now descends through
direct image ancestors without revalidating them. It still checks each
ancestor's retained policy and evaluates each map's bounds. The counts are now
0, 4, 8 and 16.

Not covered: a chain that alternates rational images with other point kinds,
such as similarity images, still reaches each image through the general
dispatcher. Each such image opens its own validation scope. No test measures
that case yet.

Verification on this change, Rust 1.99.1, `--locked`:
- all 11 tests in `tests/rational_point_images.rs` pass with `dispatch-trace`;
- strict Clippy (`-D warnings`, all targets) passes for Hypercurve with all,
  default, no default and `dispatch-trace` features;
- release `--all-features` tests: Hypercurve 3,088 passed (35 existing
  ignored), HyperBRep 687, Hypercircuit 354, HyperDRC 1,670, with no failures;
- formatting passes.

The complete pre-push matrix has not yet been run on this change.

## Simplification program: hypercurve packages (planned, 2026-11-03)

An external review proposed source simplification. Its packages are in
[`docs/research/simplification-and-api-program.md`](../../docs/research/simplification-and-api-program.md), where the claims
were spot-checked. The proposals below describe the initial plan. The program’s outcome table records subsequent decisions for each package.

- **K01:** one shared pass-through operator for `Classification`, applied by a
  codemod to exact pass-through arms only. It starts with `bezier_offset`,
  which has about 2,079 such arms, and replaces the per-file `decided` helpers.
- **K04:** shared skeletons in `cusp_semicircle/`. These cover the sign of
  `A + B√S`, circle-line contact classification, and angular ordering. The
  work falls under P05 of `hypercurve_rd_program.md`.
- **K05:** remove the second Bernstein root isolator in `bezier_parameter.rs`
  in favor of hypersolve's. The precondition is identical isolating intervals
  and identical ownership.
- **K06 (run first):** a head-to-head benchmark of the
  `SelectedPolynomialField` route (`polynomial_curve_selected_circle.rs`)
  against the per-case cusp kernels on the existing fixtures.
- **K08:** test-support helpers, such as a policy loop, exact literal macros and
  `decided_ok`, with no assertion dropped.

Each refactor must keep exact outputs, checksums and certainty identical under
both policies. It must also keep dispatch-trace counts identical and show no
benchmark or binary-size regression. The order of sign calls must not change.

## Load-sensitive cancellation retention test (2026-11-03)

`cancellation_release::cancelled_stalled_stroke_releases_its_temporary_heap`
requires a warm cancelled attempt to retain under 1% of its peak heap. On a
heavily loaded host (load average 22-37) it fails intermittently, even on
`main` (`e83de9ee8c`): it failed 5 of 6 runs there, 1 of 4 on `062a289ad4`, and
3 of 6 with the simplification packages applied. With load around 10 it
passed. The failing runs retained 20-60 kB of a 4.1 MB peak in the fifth or
sixth attempt. Which process-wide tables a one-second attempt warms depends
on how far it gets, so warm-up can extend past the four attempts the test
allows for.

The test should not depend on host load. Options: warm until retention stops
shrinking before measuring, compare retention across consecutive warm attempts
instead of against a fixed fraction of the peak, or run the stalled
computation for a fixed amount of work rather than a fixed wall time.

## Offsetting a glyph with holes takes over a minute (2026-11-03)

SynapsCAD's `geb_letter_solids_are_closed` builds `offset(0.5) text("B")` and
extrudes it, and it now exceeds its one-minute deadline. At the csgrs level,
`truetype_text("B", Liberation Sans, 10)` followed by
`CurveRegion2::offset(1/2, Round)` takes 73.5 s on `main` (`e83de9ee8c`) and
75.4 s with the simplification packages. Extruding to 18,592 triangles adds
about 5 s. The two revisions agree, so the cost predates this program. "B"
has two holes, and since the "Dilation of regions with holes" migration such
regions are dilated through exact boundary bands rather than the boundary
walk. The likely cost is the band arrangement over the glyph's many Bezier
spans. Profile it and treat it as M2 cost work. It is also a completed-workload
envelope regression for text offsets.

## Vertical native charts (R06, 2026-11-04)

Whole rational vertical components now enter the existing selected graph carrier
through an exchanged chart and exact reflection. Original nonvertical graphs
use the solver's residual fiber equation and reduced graph support; neither
vertical columns nor residual isolated points on those columns disappear.
Full equations, selected fibers, source rectangles and defining powers remain
available after restriction, reversal, similarities and native SVG/BRep replay.
The [qualification](PERFORMANCE.md#r06-native-vertical-charts-2026-11-04)
records the demonstrated workflows and their limits. The original
`vertical_topology_consumer_boundary` witness is now a positive native census;
separate fixtures cover selected quintics, singular/boundary columns, filled
reconstruction, cold replay and actual resource-denial/retry receipts.

R06/R07 remain in progress. General algebraic coefficient fields and selected
rectangle bounds, incidence beyond the proved rational relative-chart domain,
singular differential germs, implicit offset/corner operations and total
resource contracts remain open. The second complete decomposition can add
avoidable projection events and work; this is not the minimum-cost chart atlas
or a general closure claim. Keep native specializations and original hard
cases while completing these consumers.

## Distinct polynomial charts (R07, 2026-11-04)

Native polynomial pairs with proved rational relative similarities now use
shared resultant/component authority while retaining both source charts and
nonlinear overlap transport. Degree-17 inverse cuts and joint quintic/septic
selected contacts remain consumable; named circle overlaps feed filled
Booleans and reconstruction, and selected cuts replay cold. The
[qualification](PERFORMANCE.md#r07-polynomial-pairs-in-distinct-charts-2026-11-04)
records the missing witnesses, sufficient closure argument and actual scope.
This does not complete general algebraic coefficients, rational images,
singular differential germs, arbitrary BRep trims, offset/corner chains or
total resource bounds. Keep R06/R07 open.

The archived R07 probe reported `Unsupported` for the shear (x,y) → (x+y,y)
of y=x² against y=1/2 on [-2,2]. On 3 December 2026 both the polynomial
and authored-line operands returned the two contacts. Their world abscissas
are 1/2 ± √(1/2). The regression evaluates each operand at its reported
parameter. [Sheared parabola fixture](tests/polynomial_closure_composition.rs)

## Selected native-line inverse and point-order transport (2026-11-04)

A native straight line now locates a joint selected point without requiring
independent coordinates. Its original affine support equation must vanish; a
proved nonzero direction component supplies the inverse affine parameter. The
existing finite-domain admission retains endpoint identity, selected trims and
explicit uncertainty. The regression uses an independently replayed quintic
point, reversed and restricted target charts, an excluded interval and a
distinct parallel line separated by 2^-60.

Generated straight chords expose their defining oriented support and selected
point for checked consumer replay. Reversal transports the order-dual chart
without treating a geometric parameter as a stored scalar. A sufficient
support/chart proof checks oriented coordinate order and exact collinearity;
finite restrictions remain a separate obligation. HyperBRep consumes these
laws in materialized pcurves, edge uses and native archive version 17. It
checks wrong-frame identity separately from equal spatial images.

The consumer acceptance splits a face with selected endpoints and no retained
boundary-contact records, chains selected restrictions in reordered/reversed
input, checks material on opposite sides and shared-edge ownership, and
replays the model before another split. The original nonlinear tensor recut
now passes partition, selection, retained-point atomization, reconstruction,
cold/fresh-process replay and another exact cut. A polynomial relation proof
pulls through the original rational maps before divisibility testing; a
nonconstant affine image coordinate in the graph abscissa supplies a sufficient
single-branch injectivity proof even when the ambient plane map folds. Neither
proof certifies a general inverse or an injective chart for different branches.
This extends incidence/chart/replay support; it does not complete general
spatial inverse queries, solid Booleans, arbitrary algebraic operation closure
or total-resource/cancellation guarantees. Current validation and remaining
work stay in HyperBRep's linked implementation ledger.

## Selected native rational preimages (2026-11-04)

Native polynomial/rational Bézier and finite spline spans now invert retained
joint queries through the existing selected polynomial coefficient-field
solver. Candidate roots satisfy an original homogeneous coordinate equation;
the other coordinate, original denominator and exact active domain validate
each candidate. Entire constant spans need a nonzero-denominator proof.
Authored knot maps and exact seam identity survive spline decomposition.
Mixed discrete/interval preimages and punctured constant-span preimages remain
explicit gaps in the current result contract. General retained rational images
still require their own complete inverse authority.

Acceptance covers independently constructed quintic queries, rational targets,
selected trims, reversals, retracing maps, constant coordinates, original poles,
nearby distinct roots, policy transitions and budget refusal followed by retry.
The spatial consumer additionally checks all three coordinates, then consumes
recovered parameters in topology splits, native replay and another operation.
This uses existing selected-root definitions rather than a new archive format.
No total-work, coefficient-growth, memory or universal completion bound follows
from the solver's existing refinement limits. Qualification and remaining
consumer work are recorded in HyperBRep's implementation ledger.

## Rational-map preimages and selected tensor consumers (2026-11-04)

`Curve2::rational_image_point_locations` queries a retained rational map
without publishing a replacement image curve. Native homogeneous spans use
exact polynomial substitution and the existing selected coefficient-field
root solver. Selected polynomial branches pull coordinate levels through all
original maps, isolate resultant candidates over the query's joint field, and
replay the original branch, exact active trim, map guards and both coordinates.
Ordinary mapped-branch point location now reports every finite visit. Private
consumers requiring uniqueness retain their explicit blocker on several visits.

Map/source poles remain excluded after cancellation. A zero global map
denominator is invalid. A zero tangent derivative on the original connected
branch can prove a constant image; entire-domain success additionally requires
nonzero-denominator coverage. Constant projections, retracing maps, nearby
selected fields, native circular charts and spline seams have independent
acceptance witnesses. Source UV equality is proved before merging equal knot
parameters; discontinuous one-sided charts remain distinct even when a map
identifies their images. Budget refusal and larger retry remain separate from
geometric completion. Native rational point preimages now retain proper
intervals, isolated visits and original denominator punctures in
`CurvePointLocations2::Components`; exact parameter-component intersection is
owned here and consumed by TensorImage inversion. Components keep source span
charts, selected endpoints and inclusion flags, including distinct discontinuous
knot germs. Finite-only consumers retain explicit blockers. Selected implicit
branch punctures, unresolved shared components and unsupported procedural
sources remain open. Checked expansion can reach platform storage limits;
existing refinement and local resultant counters do not establish aggregate
work or heap bounds.

HyperBRep consumes these roots as spatial inverse parameters, checking all three
original tensor coordinates and transporting the source chart. Acceptance
continues through both uses of a face edge, cold and fresh native replay, another
selected split and reflected affine replay. The tensor U-reflection proof checks
complete controls/weights and the transported UV source and parameter law.
Current qualification and remaining work belong to the linked BRep ledger;
no whole work package or all-operation closure claim follows from this increment.
