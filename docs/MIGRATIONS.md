# Migrations

These entries describe changes that require caller action or affect represented
geometry and serialized artifacts. Each dated entry describes the transition at
that revision. The [README](../readme.md) and API documentation describe the
current interfaces.

## Large rational Bezier benchmark checksums (2027-01-02)

Regenerate checksum baselines for the three `rational_bezier_large_`
measurements. Each row now sums unsigned 64-bit values modulo 2⁶⁴ across
iterations. Cold evaluation uses the binary64 bits of the midpoint's x
coordinate, cached evaluation uses those of y, and the split row sums
both output control counts. Previously, repeated observations cancelled
in pairs under XOR and 32-bit targets discarded the high bits. Geometry
and the timed operations are unchanged.

## Transforming exact points (2027-01-02)

Replace `map.transform_point(&point)` with
`point.transform_similarity(&map)?`. The point method now returns
`CurveResult<Point2>`. Handle `CurveError::StorageUnavailable` for a
refused point allocation and `CurveError::Blocked` when work stops.
Retry from the original point and certified similarity. The affine
rows, scale and orientation keep their exact meaning.

A failed contact image also stops an intersection, fillet or Boolean.
A translation obstacle can fail during reflection or construction of
its boundary. Check the outer `ExactCurveResult` before interpreting
any geometric blocker or using the result as a placement constraint.

## Hershey bearing arithmetic (2027-01-02)

`Glyph::advance()` now returns `i64`. Keep the signed value through
layout or convert directly to `Real`. Each public bearing is an `i32`,
so their difference can range from −4,294,967,295 to 4,294,967,295.
The compiled records retain the same spacing. A stopped work scope
reaches the caller of `hershey::strings` as `TextError::Curve` with
a blocked curve error, even for blank text.

## Retrying triangulation and circle replay (2027-01-02)

For `triangulate_linear_contours`, handle `hypertri::Error::ReservationFailed`
when the adapter cannot reserve a buffer. Its source is the original
`TryReserveError`. The finite ring and profile adapters report their
own storage failures as `ExactCurveError::Blocked` with
`UncertaintyReason::StorageUnavailable`. Keep this distinct from
`BudgetExhausted`. Retry from the original contours or projected profile.
Only a successful result can supply triangles or establish an empty mesh.

When saving or loading an exact circle cut, retry a blocked operation
from its original inputs. A resource failure during contact replay
cannot justify trying a different component or tangent proof.

## Collecting circle cuts (2027-01-02)

When finding a circle overlap or recovering a parameter from a point,
handle storage refusal and work exhaustion before using the result.
A failed collection gives no usable prefix. Retry from the same
geometry with available storage and a fresh work scope.

A completed inverse can have no visits, isolated visits or an entire
parameter interval. Keep those outcomes distinct when clipping to
a finite range or reconstructing a boundary.

## Reusing selected parameters (2027-01-02)

Inspect the certainty of each operation that uses a selected parameter.
An exact Bézier representation can still depend on a selection made
with `APPROXIMATE_512`. Reusing that representation carries the
qualification into the new observation. A strict caller cannot consume
a qualified selection.

After cancellation or work exhaustion, retry with a fresh work scope.
A cached parameter can avoid another promotion, but a stopped scope
cannot return it as a completed result. Clipping a represented circle
contact can report `StorageUnavailable` when the root equation cannot
be copied. The original selector remains usable for retry.

## Descending restrictions and projected roots (2027-01-02)

For polynomial and rational Bézier restrictions, handle
`InvalidBezierRange` when the start is provably greater than the end,
even if one cut cannot be located relative to a unit endpoint. A proved
exterior cut still takes priority and gives `InvalidBezierParameter`.
Retry an undecided comparison only when it is needed to settle the range.

If projected root selection reports a work or storage refusal, retry the
whole selection with sufficient resources. A completed finite chart alone
cannot stand in for the requested finite and incident ray results.

## Unit restrictions and overlap endpoints (2027-01-02)

When calling `RationalBezier2::subcurve_between_exact`, handle
`InvalidBezierParameter` for a cut outside the closed unit interval and
`InvalidBezierRange` for descending unit cuts. Correct those inputs before
retrying. A required comparison that remains undecided can still block
subdivision. Equal cuts require a finite image and give a constant curve.

A shared position can have distinct parameter visits. Keep both parameters
when consuming intersection contacts. A strict mismatch on either curve
can distinguish the visits or rule out full overlap even if another
comparison remains unresolved.

## Prepared circle intersections (2027-01-02)

A finite sweep or rational chart can rule out a supporting circle
contact even when the other inverse is undecided. Check
`CurveIntersectionResult2::is_disjoint` for a complete miss. An empty
contact list alone can also accompany overlaps, continuous point
preimages or unresolved span pairs.

A resource failure in a joint native predicate identifies both curve
families in operand order. A failure building one curve's chart can
still identify just that curve. Retry the original operands in a fresh
work scope after a refusal. A denied read cannot consume a provisional
preparation receipt.
## Native contact exclusions and overlap evidence (2027-01-02)

A proved miss on either finite segment or arc can now give a certified
empty intersection even if the other endpoint test is unresolved.
Nested circles can also be provably disjoint while center equality
remains unknown. Use the returned relation and certainty when deciding
whether to retry.

An exact overlap follows the first operand. Keep the returned segment
when applying another signed offset or reusing a circular support.
Rebuilding it from endpoints loses construction evidence. A refusal to
store a contact, shared line support or paired overlap blocks the whole
intersection. Retry both operands together.

## Circular seam chamfers and native restrictions (2027-01-02)

For a path consisting of one full circle, pass the two chord setbacks
to `CurvePath2::chamfer_vertex_by_setbacks` in traversal order. Zero
on the incoming side preserves parameter one. Zero on the outgoing
side preserves parameter zero. A zero and a diameter now give one
chord followed by the surviving semicircle in either order.

When handling a failed native scalar `Curve2::subcurve`, reject a
proved bound violation as `InvalidCurveParameter` even when another
comparison is unresolved. Reserve an ordering retry for a range that
could still be admissible. Storage or work refusal during component
selection requires a fresh attempt with sufficient resources.

## Full-circle trims and sweep replay (2027-01-02)

`CircularArc2::sweep_fraction` returns zero at the seam. When both
cuts lie on one full turn, `CurveString2::trim_between_points` uses
zero for a starting seam and one for an ending seam. Two seam cuts
keep the whole turn. A single cutter hit there follows the same rule.

When the other cut lies outside the turn, handle a `Boundary` blocker
or use `trim_between_parameters` with `CurveStringTrimPoint2` to choose
the intended visit. For a line entering a circle, ending at fraction
zero keeps just the line portion. Ending at one also keeps the circle.

Keep the certainty receipt when approximating arc incidence or splitting
a sweep. A later strict query on the source can still block. Denied
work also blocks cached cuts and endpoint queries. Retry in a fresh
work scope.

## Repeated contour visits and integral retries (2027-01-02)

A full circular arc visits its seam twice. When another segment joins
it there, only one visit is the ordinary join. Expect
`CurveString2::has_self_contacts` to report the other visit even for a
tangent tail. For two tangent full circles, `Contour2::intersect_self`
retains a point event at the common seam. Splitting at that event
preserves both full source ranges. Two complementary semicircles still
have only ordinary joins.

Handle `CurveError::Blocked` on `Contour2::signed_area` and
`signed_x_first_moment` even on a clone with a cached result. After
work denial, retry in a fresh work scope. An unresolved geometric
sweep can still give `Ok(None)`. A resource failure while comparing
curve contacts also blocks the search, even if the other operand
could distinguish the contacts.

## Curve decision blockers (2027-01-02)

Replace matches on `CurveError::UncertainFiniteCurveProjection { reason }`
with `CurveError::Blocked { reason }`. The same reason can stop event
admission, an exact proof or a display projection. The diagnostic now
says “curve operation blocked by …”. Match the reason to distinguish
unresolved predicates, unavailable storage and exhausted work. A work
receipt can distinguish cancellation from a reached limit.

Keep handling `UnsupportedFiniteCurveProjection { family }` for a missing
sampler and `UncertainSimilarityTransform { reason }` for a similarity
test. Principal operations still use `ExactCurveError::Blocked` to carry
operation and support context.

In csgrs, dispatch on `ValidationError::kind()` and inspect the source
chain for details. A native cause inside `ExactCurveError::Invalid` or
a marching-squares segment or region now keeps its specific category.
For example, a refused reservation reports `ResourceUnavailable` through
each route. A zero-length line still reports `InvalidInput` on direct
submission and `Geometry` as a generated contour defect.

## Projected sketch bounds (2027-01-01)

Update matches on Hypersolve's `SketchResidualFormKind`. The row position
alone cannot distinguish a lower-only range from an upper-only range.
For a raw residual `r`, use the following variants.

| Removed variant | Lower bound, `r >= 0` | Upper bound, `r <= 0` |
| --- | --- | --- |
| `BoundedSquaredProjectedDistancePolynomial` | `SquaredProjectedDistanceLowerBound` | `SquaredProjectedDistanceUpperBound` |
| `BoundedSquaredProjectedPointLineDistancePolynomial` | `SquaredProjectedPointLineDistanceLowerBound` | `SquaredProjectedPointLineDistanceUpperBound` |
| `BoundedSquaredProjectedLineLengthPolynomial` | `SquaredProjectedLineLengthLowerBound` | `SquaredProjectedLineLengthUpperBound` |

The unit-frame equality still comes first. The point-to-line forms also
require a final strictly positive squared direction length. With no
bounds, valid references still give a reference-only report. The
strategies, residual expressions and candidate comparisons are unchanged.

## Hyperevolution expression trees (2027-01-01)

Use `GpRealExpr::input(index)` and `GpRealExpr::constant(value)` for
leaves. Replace boxed `Add`, `Sub`, `Mul`, `Div` and `Neg` construction
with arithmetic on expressions. For example, write
`(GpRealExpr::input(0) - GpRealExpr::constant(Real::one())) / denominator`.
The operators consume both subtrees and defer all arithmetic to evaluation.
Clone an expression explicitly to use it twice.

Replace recursive pattern matching with `expr.nodes()`. At position
`i`, a unary child or the first binary operand starts at `i + 1`. A
`GpNode::Binary` identifies the `GpBinaryOp` and the distance to its
second operand, which starts at `i + right_offset`. Matching gives
borrowed nodes. The expression owns the complete sequence. Debug text
now shows the flat representation and is unsuitable for interchange.

## Hyperevolution surrogate scores (2027-01-01)

Move `BlackBoxEvaluationReport::surrogate_stage` to
`FitnessReport::surrogate_stage`. Supply `Some(Box::new(stage))` for
estimates, including lossless screens. Direct fitness literals use
`None`, as does `FitnessReport::scalar` by default. Use a `CandidateId`
in `SurrogateScreenReport::candidate`.

Replace `report.is_promotable()` with `report.fitness.is_promotable()`
and `report.requires_replay()` with its negation. A screened score cannot
enter an archive, win selection or enter a hill climb's accepted history.
Annealing requires direct scores on both sides. Obtain a fresh direct
score with accepted domain replay before promoting the proposal.

## Signed longitude wrapping (2027-01-01)

In Hyperspatial, call `longitude.wrap_signed(&mut context)?` on an
existing longitude. This preserves its input qualifications and any
approximate decisions. For a new angle, use
`Longitude::unrolled(angle).wrap_signed(&mut context)?`. The former
`Longitude::wrap_signed(angle, &mut context)` accepted only a bare angle,
so normalizing a derived longitude lost its receipt. The signed range
remains `[-π, π)`. A transverse inverse relation is reusable only if
the represented longitude is unchanged and the other chart checks pass.

## First-parameter products (2027-01-01)

`hypersolve::bivariate_arithmetic::bivariate_multiply_first_parameter`
now returns `Result<BivariatePolynomial, std::collections::TryReserveError>`.
Propagate the error with `?` in a Hypercurve construction. A refused
grid leaves both inputs available for retry. An empty factor or a grid
without any scalar entries still gives a successful empty grid. A
nonempty row of explicit zeros keeps its stored width.

## Quotient matrix proofs and scoped chart images (2027-01-01)

Handle `hypersolve::PolynomialProofError` in place of `TryReserveError`
for both `quotient_ring_rational_map_matrices` and
`determinant_local_bernstein_signs_from_enclosures`. Propagate
`StorageUnavailable` or the original `BudgetExceeded(receipt)`
before trying another algorithm. For a classification, map the
error with `PolynomialProofError::reason`. Only `Ok(None)` declines
the method. A singular denominator can still produce matrices.
Check the original denominator at the selected root.

Hypercurve can reuse completed chart proofs under a work budget.
A scoped request leaves new matrices, determinant coefficients,
image equations and root inventories out of the shared chart cache.
Retry after leaving a denied scope. The [workspace example](#handling-rational-image-workspace-failures-2026-12-28)
uses the current interface.

## Interval proof columns and storage (2027-01-01)

Give each Hypersolve problem variable a distinct symbol for a square
Krawczyk proof. Handle `KrawczykSystemError::DuplicateSymbol` by fixing
the indicated columns. If two equations constrain one unknown, use a
single variable in both expressions. Repeating a radius request is
allowed. The final radius applies after all occurrences pass validation.

Handle `KrawczykSystemError::StorageUnavailable` for matrix and proof
tables. Match `IntervalBoxError::StorageUnavailable { constraint_index }`
with `Some(index)` for Krawczyk center evaluation or `None` for shared
box storage. Both failures permit a fresh attempt. Neither determines
rank or root count.

## Primitive fiber reduction (2027-01-01)

Match `hypersolve::primitive_bivariate_fiber_component_exact` as
`Result<Option<BivariatePolynomial>, PolynomialProofError>`.
Use `Ok(Some(equation))` for the normalized residual. A zero input
or an inconclusive arithmetic proof gives `Ok(None)` and establishes
no emptiness claim. Propagate `StorageUnavailable` and
`BudgetExceeded(receipt)` before considering another proof. A new
work scope can retry from the original equation.

Keep the original for whole fibers. For example, retaining z in
`(z−1)(z+1+y)` removes the factor `z−1`. Intersecting only the
residual with `y=0` then finds z=−1 and misses the contact at z=1.

## Curve substitution outcomes (2027-01-01)

Use `hypersolve::BezierPowerBasisSubstitutionStatus` for both Bézier
reports. Remove imports of `RationalBezierPowerBasisSubstitutionStatus`.
The shared status and `BsplineKnotSpanSubstitutionStatus` distinguish
`BudgetExhausted` from `StorageUnavailable`. Inspect the enclosing
work scope for the first denial and retry in a fresh scope. A storage
refusal can occur while saving a net that exceeds the configured degree.
The degree remains available even when the source copy is empty.

Only `Constructed` supplies a curve. A failed knot span can retain its
domain and a prefix or all of its controls. Restart from the original
controls and knots. The standalone spline basis returns an error
without a partial table. HyperBrep propagates a stopped basis as
`GeometryError::WorkBudget` with the original receipt.

## Factor search receipts and linear quotients (2027-01-01)

In `hypersolve::exact_factor`, handle `PolynomialProofError` from
`exact_rational_polynomial_root`, `bivariate_exact_square_root` and
`bivariate_bilinear_factor_from_roots`. Match `StorageUnavailable` for a
refused proof buffer. Keep the receipt in `BudgetExceeded` when shared
work stops. Only `Ok(None)` allows treating a proposal as inconclusive.
A successful bilinear reconstruction still requires division of the
original polynomial before accepting the factor.

Replace `divide_by_linear_root` with `write_linear_quotient`. Supply a
mutable slice with one slot per nonconstant coefficient and use the
returned prefix. A constant or empty dividend or insufficient space
gives `None` without changing the buffer. The writer does not test the
remainder. To remove a factor, first establish that the proposed root
satisfies the dividend.

## Proposal preprocessing evidence (2027-01-01)

Replace `report.preprocessing.completed` with
`report.preprocessing.completed()`. Check `requested` separately.
An interrupted drag, a failed discovery or seeding pass, or a failure
to validate the substitution graph now leaves a
`ProposalPreprocessingFailure` in `failures`. The same row can appear
during discovery and again during seeding. Inspect the retained
`DirectSolveError` for the source index and cause. For
`SubstitutionValidation`, use `has_inconsistency()` and
`has_undecided_offsets()` on the graph report. The retained offsets
make `ProposalPreprocessingReport` comparable with `PartialEq` only.

When constructing a report, initialize `failures` and `no_real_root_rows`.
For methods that skip seeding, use
`ProposalPreprocessingReport::not_requested()`. Discovery includes
proved empty root sets in `quadratic_soluble_alone_rows`. During seed
application, count those rows in `no_real_root_rows`. Count only skipped
rows with real roots in `rejected_quadratic_seed_assignments`. Discovery
and application use separate scans and can fail independently.

## Direct solver evidence (2027-01-01)

Handle an empty real root set even when the radicand initially lacks a
structural sign. A negative sign proved by scalar square root has the same
meaning as a structural negative sign. Active-set regeneration reports
`NoRealRoots` for this case.

| Former match | Current match |
| --- | --- |
| `DirectSolveError::UnsupportedSquareRoot` | `SquareRootFailed { constraint_index, source }` for remaining errors |
| `DirectSolveError::UnsupportedDivision` | `DivisionFailed { constraint_index, source }` |
| `DirectAffineSystemStatus::UnsupportedDivision` | `DivisionFailed { pivot, source }` |
| `ExactBranchStatus::UnsupportedCoefficientSign` | `UnknownCoefficientSign` on the branch with the retained symbol |
| `ExactBranchStatus::UnsupportedDivision` | `DivisionFailed(source)` |
| `ExactBranchStatus::UnsupportedSquareRoot` | `SquareRootFailed(source)` for remaining errors |

In `ExactBranchEnumerationReport`, count `construction_failures` separately
from `unsupported_rows`. The latter counts absent forms and zero leading
coefficients. A failed radical with `hyperreal::Problem::Exhausted` leaves
the real root count undecided. The branch enumerator can still process
later rows. Batch extraction returns the first error without partial results.

## Sketch residual form coverage (2027-01-01)

Remove matches on `SketchResidualFormsStatus::UnsupportedConstraint`.
`SketchSolveProblem::residual_forms_for_constraint` now handles each
`SketchConstraintKind` explicitly. A wrong carrier such as a distance
passed to a horizontal constraint returns `InvalidInputs` with a
source diagnostic. Preserve `UnresolvedExactBound` when a ratio or
margin lacks a structural sign decision. An unrestricted parameter
range validates its handle before returning `ReferenceOnly`.

Update exhaustive `SketchResidualFormKind` matches for the new terms.

| Relation | New form kinds |
| --- | --- |
| Coincidence, horizontal and vertical | `CoordinateDifference` |
| Planar lengths and signed radii | `SquaredLineLengthEqualityPolynomial`, `SquaredLineLengthRatioPolynomial`, `SquaredLineLengthDifferencePolynomial`, `LineLengthDifferenceBranchPredicate`, `RadiusDifference` |
| Planar direction | `DirectionCrossProductPolynomial`, `DirectionDotProductPolynomial`, `DirectionSameOrientationPredicate` |
| Midpoint and reflection | `MidpointCoordinateDifference`, `AxisSymmetryMirrorSum`, `LineSymmetryMidpointOnAxisPolynomial`, `LineSymmetryPerpendicularOffsetPolynomial` |
| Scalar constraints | `ParameterLowerBound`, `ParameterUpperBound`, `ParameterOrdering`, `ParameterMargin`, `StayNearParameter` |

Keep every `ExactProof` form in source order, including repeated
coordinates, nonnegative differences and positive direction or
denominator guards. Read comparisons, activation and proposal weights
from the lowered constraints. An upper bound alone still requires a
nonpositive residual. An active soft objective requires zero at exact
replay even when its proposal weight is zero.

## Sparse factorization resources (2027-01-01)

Handle `SparsePatternError::WorkDenied(receipt)` in exhaustive
matches. `StorageUnavailable` now covers the coefficient rows, fill
and final pattern as well as the permutation and pivot schedule.

For the pattern-preserving and minimum-degree solves, handle
`SparseBareissError::StorageUnavailable` and
`SparseBareissError::WorkDenied(receipt)` during ordering and
numeric elimination. Keep the nested `Pattern` and `SparseReplay`
errors so callers can identify which phase stopped. Preserve the first
work receipt, including cancellation. A refused table or denied work
gives no solution or partial schedule. Retry from the original terms
and right-hand side in a fresh scope with sufficient resources.

## Sparse replay resources (2027-01-01)

Exhaustive matches on `hypersolve::SparseResidualReplayError` now
need two additional cases. `StorageUnavailable` means the coefficient
index, rows or reports could not be reserved. `WorkDenied(receipt)`
identifies the first recorded work limit or cancellation. Preserve the
receipt when handling `SparseBareissError::SparseReplay` as well.

Neither case supplies a candidate classification. Retry the original
inputs after restoring resources in a fresh work scope. A failed
`replay_batch` returns no prefix. A successful replay with
`accepted == false` still means a proved nonzero residual. These
checks cover sparse assembly and replay tables. Scalar payloads and
the elimination algorithm have separate allocation behavior.

## Dense replay storage (2027-01-01)

Exhaustive matches on `hypersolve::DenseResidualReplayError` must
handle `StorageUnavailable`. A refused residual or sign table prevents
replay. Keep that failure separate from `UnknownResidual`, which
requires an unresolved sign. The dense solver and simplex projection
use their existing storage errors and discard provisional results.

Hypercircuit maps this case to `CircuitError::ReplayStorageUnavailable`
for real MNA replay, including replay within `LinearMnaSystem::solve_exact`.
Update exhaustive matches on that error too. After restoring storage,
retry on the original inputs. These checks cover vector reservations.
Scalar payloads and circuit assembly can still allocate separately.

## Hypersolve proposal methods (2027-01-01)

Call `run_proposal(state)` in place of `solve_damped_least_squares(state)`.
It consumes the same initial problem and configuration and reports the
last evaluated residuals. Recovering updated coordinates from the report
is unsupported. On iteration exhaustion the final update can follow
the last evaluation.

Use these `ProposalEngineKind` values for the same operations.

| Previous selection | Current selection | Meaning of `SolverConfig::damping` |
| --- | --- | --- |
| `DampedLeastSquares`, `LevenbergMarquardt`, `Sqp` | `DampedLeastSquares` | Fixed diagonal addition |
| `ModifiedNewtonLeastSquares` | `SeededDampedLeastSquares` | Same addition after exact seed attempts, with optional drag rows |
| `PowellHybrid`, `Dogleg` | `Dogleg` | Fixed trust radius |
| `Bfgs` | `Bfgs` | Direction length limit |

The former SQP selection never solved a separate constrained subproblem.
Both length limits have a binary64 epsilon floor. The two existing
bounded-seed fuzz target names still identify their original corpora.

Read `SolveReport::proposal_engine` directly for the configured method.
The former `ProposalEngineReport::used` echoed the request even on a
zero iteration budget. Check `linear_reports` for completed directions
and `preprocessing` for seed work. All selectable methods have an
implementation. Remove checks for `is_implemented()`, `supported`,
`ProposalEnginePrecision::Unsupported` and
`ConvergenceReason::UnsupportedProposalEngine`.

Use `engine.precision()` for the method's `LinearAdapterPrecision`.
Pass the selected method to `report_lossy_adapter_only_candidate` and
match `CertifiedCandidateStatus::LossyAdapterOnly { engine }`.
Every such row is unknown until independent replay supplies evidence.

## Hypersolve tangent inequality (2027-01-01)

Replace `tangent_same_direction_constraint` with
`tangent_nonnegative_dot_constraint` at the crate root and in
`hypersolve::domain::geometry`. The argument order and the
unit-weight inequality are unchanged. The row accepts perpendicular
vectors and any pair containing a zero vector.

To establish a common direction for two nonzero tangents, also add
`tangent_parallel_equation`. The cross product then vanishes and the
nonnegative dot product excludes opposite directions. Check regularity
separately when either vector may vanish.

## Hypersolve quadratic signs (2027-01-01)

`RecursiveQuadraticValue::exact_real_witness_sign_through` returns
`Classification<Option<RealSign>>`. Match `Decided(Some(sign))` for
a certified sign. Only `Decided(None)` permits the caller to try
another proof. Propagate `Uncertain(reason)` even when the value
already has a scalar witness.

For affine and nested square-root signs, supply strictly positive
radicands and only certified coefficient signs. Leave an unproved
sign as `None`. A permitted approximate zero applies to the final sum
after strict replay. For example, replacing 2⁻²⁰⁴⁸ by zero inside
2²⁰⁴⁸ × 2⁻²⁰⁴⁸ − ½ would reverse the sign.

`sign_with_projected_zero_fallback` needs a certified zero norm.
Use the ordinary `sign` query to order a value with a nonzero norm.
Pass a component callback to `sign_at_projected_zero` only after
proving the norm vanishes. The callback must respect the context’s
strict pass and return uncertainty when its evidence runs out.

## Hypersolve represented coordinates (2027-01-01)

Use `represented_tensor_coordinates` for the shared basis and ordered
coordinate polynomials. The optional `represented_affine_tensor_basis`
entry point is removed. Match `Classification::Decided((sources, values))`
or propagate `Classification::Uncertain(reason)`.

`represented_strict_sign` now returns `Classification<RealSign>`.
`represented_zero_offset_unit_scales` returns `Classification<u8>`.
Test the positive and negative bits only on a decided mask. Zero means
the search certified neither scale. Either scale can still hold.
Invalid evidence, unavailable storage and exhausted work no longer
produce that empty mask.

When constructing affine images, vector products, quotients or line
intersections, preserve `StorageUnavailable` and `BudgetExhausted`.
A retry requires available storage or a fresh work scope. Neither
failure says anything about whether a crossing exists.

## Hypersolve sketch evidence (2027-01-01)

Read a construction certificate through its methods. For example, use
`certificate.status()` and `certificate.residual_replay().rows`. The
reports are borrowed and `provenance()` returns a slice. Clone a report
to edit a separate diagnostic copy. After changing the sketch, call
`certify_sketch_construction` again to obtain a new verdict.

Match `SketchUnitToleranceStatus::UnknownToleranceSign { missing_unit }`.
A missing unit invalidates the declaration independently of the unknown
sign, so a row can contribute to both counts. Use `status.is_invalid()`
when testing a row for any established violation.

## Principal angles (2027-01-01)

Use the fallible `atan2` on each receiver. There is no panicking
convenience method. The receiver remains y and angles are in radians.

- For `Real`, replace `y.try_atan2(x)?` with `y.atan2(x)?`. Calls
  that previously assumed success must handle `Result<Real, Problem>`.
  A required unresolved quadrant gives `Problem::Exhausted`.
- For `Computable`, replace `y.try_atan2_until(x, floor)` with
  `y.atan2(x, floor)`. To keep the old one-argument method's sign
  budget, pass `Computable::DEFAULT_ATAN2_FLOOR` (−4096). Handle
  `None` when the branch cannot be established.

The range remains (−π, π] with zero at the origin. When x stays
unresolved, both layers can now certify a nonzero y by refinement
and use the [half-angle formula](../crates/hyperreal/docs/admission-atan2-right-half-plane.md).

## Hyperreal magnitude benchmarks (2027-01-01)

Four `Rational` methods now return their existing success values in
`Result<_, Problem>`. Propagate the result with `?` or handle the
specific refusal before recording an answer or a timing.

- [Unsigned division](../crates/hyperreal/src/rational/arithmetic/barrett_division.rs)
  returns `Problem::DivideByZero` from `div_rem_magnitudes_barrett_candidate`,
  `div_rem_magnitudes_barrett_batch_candidate` and
  `div_rem_magnitudes_backend_batch` for a zero divisor. Both batches
  check this even on empty input. An empty batch with a positive
  divisor returns an empty vector.
- [Transform multiplication](../crates/hyperreal/src/rational/arithmetic/ntt_multiplication.rs)
  returns `Problem::Exhausted` from `multiply_magnitudes_ntt_candidate`
  when two nonzero inputs with a and b base-32768 digits need more
  than 2^23 coefficients (a + b − 1). A zero factor still gives zero.
  Callers requiring a product without forcing this benchmark algorithm
  can use `multiply_magnitudes_selected`.

The [regression tests](../crates/hyperreal/tests/magnitude_candidates.rs)
exercise retry, carry propagation and reconstruction. No serialized
geometry or arithmetic policy changed.

## Signed rational product slices (2027-01-01)

[`Rational::signed_product_sum2_ordering_slice`](../crates/hyperreal/src/rational/arithmetic/aggregate_products.rs)
now returns `Result<Ordering, Problem>`. Propagate the result with `?`
or handle `Problem::DimensionMismatch` when the sign and product
counts differ. Matching empty slices return `Ok(Ordering::Equal)`.
Keep all terms when correcting a mismatch. Truncating either slice
can change the sign of the sum.

The [shape tests](../crates/hyperreal/tests/product_sum_dimensions.rs)
cover missing and surplus signs, zero products and retry. Callers
with paired inputs can continue to use
`signed_product_sum2_ordering_iter` with a replayable iterator.

## Rational arithmetic input checks (2027-01-01)

The [specialized scalar operations](../crates/hyperreal/src/real/arithmetic/facts.rs)
now check the stored representation before using rational components.

- Dyadic division, parameterized points and interpolation require stored
  dyadic rationals, even for zero weights. Complex division and vector
  normalization require stored rationals. Matrix inversion checks every
  entry against the requested rational or dyadic representation.
- Handle `Problem::StructureMismatch` by keeping the original operands
  for general arithmetic. It makes no claim about mathematical
  irrationality or singularity. A zero divisor scale still takes
  precedence in division and point construction. Normalizing an empty
  array now returns `Problem::DimensionMismatch`.
- Prepared signed sums and complex multiplication retain symbolic
  factors through general exact arithmetic. The dyadic product sum also
  handles odd denominators. Call `exact_rational_ref()` on the result
  if the next operation requires rational storage.

The [regressions](../crates/hyperreal/tests/rational_adapter_inputs.rs)
exercise the error categories and consume the symbolic results.

## Dyadic line coordinates and principal square roots (2027-01-01)

The [dyadic line routines](../crates/hyperreal/src/real/arithmetic/facts.rs)
now return `None` for symbolic coordinates such as π or √2, even when
the stored rational multiplier is one. Pass stored dyadic rationals for
both endpoints of each line. Keep the original coordinates for a general
fallback. A declined fast path leaves the intersection undecided.
The [line tests](../crates/hyperreal/tests/dyadic_line_parameter_materialization.rs)
exercise every coordinate position.

[`RealInterval::nonnegative_square_root`](../crates/hypersolve/src/real_interval.rs)
now clips a negative lower enclosure bound to zero on coarse grids.
For [the interval from 2 to 3](../crates/hypersolve/tests/real_interval_enclosures.rs)
and exponent 3, adding one to the result now proves a positive divisor.
Use the returned bounds directly. A lower bound of zero alone does
not prove that the input contained zero.

## Tensor norm coefficient limits (2027-01-01)

When calling [constrained tensor elimination](../crates/hypersolve/src/tensor_resultant.rs)
inside `with_coefficient_bit_limit`, allow for the largest stored rational
coefficient of the final norm as well as instrumented products and matrix
entries. For example, the norm of `1 + x` over `x² − 7x + 7` is `15`.
Its numerator needs four bits and its denominator needs one. A limit of
four now returns `BudgetExhausted` without a tensor. Read the enclosing
`CoefficientGrowth` receipt and retry in a fresh scope with five bits for
this example. The [regression tests](../crates/hypersolve/tests/tensor_resultant_contract.rs)
also cover growth during interpolation.

## Spatial triangle operands (2027-01-01)

[`TriangleBenchmark::coordinates()`](../crates/comparisons/src/triangle_benchmark.rs)
now borrows a static slice containing only the requested sites. Use its
length directly. Point queries have 12 integers, lines and segments 15,
and triangle pairs 18. Copy the slice if a caller needs mutable storage.
The [named workloads](../crates/comparisons/INTEGRATION.md#spatial-triangle-workloads)
keep their selectors, geometric inputs and expected Booleans.

## Retained planar relations (2027-01-01)

Pass the exact coordinate count to [`ec_benchmark_relation_new`](../crates/comparisons/cpp/exactcore_bench.h).
For family 1, pass four integers to selectors 5 and 6 and six to selectors
0 and 1. Family 2 selector 0 also takes six. Remove unused sites from
these calls. A padded range now returns null. Line and segment pairs
still take eight integers. The same selectors and answers are measured,
but the [fixture costs](../crates/comparisons/INTEGRATION.md#planar-line-and-segment-observations)
have changed.

## Point distance benchmarks (2027-01-01)

Append `.checked` to the planar and spatial `line_point_distance` and
`segment_point_distance` IDs and to `geometry3.point_distance` and
`geometry3.plane_point_distance`. Use the [new measurement
contracts](../crates/comparisons/INTEGRATION.md#checked-point-distances)
for both Criterion and the memory sweep. Start a fresh results directory.
`PreparedBenchmark::new` and the memory workers reject the old IDs.
The one-shot oracle functions keep their existing projection contract.

Remove calls to `memory_profile_link_anchor()`. The sweep already uses
the retained benchmark types to link native instrumentation. Treat every
nonzero native run status as failure. `run_iterations` preserves the
original status in `OracleError`.

## Specctra audit reports (2026-12-31)

Read width rows with `audit.items()`. For a straight-trace clearance audit,
replace `report.item_audits` with `report.widths().items()` and `report.pairs`
with `report.pairs()`. These slices borrow the complete findings. Rerun the
audit after editing the inputs. Check both `report.widths().all_widths_certified()`
and `report.all_clearances_certified()` when both constraints matter. A lone
unruled wire has no pairs and still lacks a width certificate.

Handle `SpecctraRouteRuleAuditError::ReportTooLarge` for unaddressable
counts or layouts and `StorageUnavailable { elements, element_bytes }`
for a refused reservation. Neither error returns a partial report.
A proved negative wire diameter now takes precedence over an earlier
unresolved rule sign, selected maximum or wire sign.

## Hyperpath area replay (2026-12-31)

Match `RectangularRestMaterialError::AreaCertificationFailed { cutter_index, report }`.
An index identifies the first failed stage in input order, starting at
zero. `None` identifies the final stock balance. Inspect the row status
to distinguish a certified violation, an undecided sign and an evaluation
failure. Borrow the error when inspecting it repeatedly. It owns the
report and no longer implements `Copy` or `Eq`.

For `rectangular_difference_area_equation`, use the signed residual
to check the area balance. Beyond four remainder pieces the expression
may include sums of adjacent areas. Code inspecting the expression tree
must account for these additions. Grouping can affect bounded sign proofs.

## Hyperpath contact root evidence (2026-12-31)

Read `LineCubicBezierIntersectionReport::algebraic_support_status` for
the genuine cubic support equation. Direct contacts and axial inverses
leave this field empty. Check `LineCubicBezierInverseBoundaryRoots::status`
or `LineRationalQuadraticBezierInverseBoundaryRoots::status` for each
axial boundary equation. Include the new fields in struct literals.

These fields use Hypersolve’s `AlgebraicRootRepresentationStatus`.
Only `Represented` supplies isolated visits for domain checks.
`InvalidEvidence` withholds the whole equation, including any plausible
point witnesses. An empty list alone cannot prove a miss. A conic with
undecided coefficient signs can report `UnsupportedIsolationStatus`
before isolation. Storage or work refusals still produce `ContactFailure`.

## Hyperpath loop role blockers (2026-12-31)

Remove `CurveArrangementLoopRoleBlocker::UnsupportedEdge` from exhaustive
matches. Every retained edge family has a ray test and no path emitted
that variant. Keep `UnsupportedCubicRay` for a cubic equation whose roots
cannot be replayed. A horizontal Bézier span can now certify a miss or
a boundary hit even when the ray equation vanishes identically.

## Hyperpath arc sweeps and split errors (2026-12-31)

Match `ExplicitArcArrangementError::FragmentConstruction { arc, source }`
and `LineArrangementError::ArcFragmentConstruction { arc, source }` for
failed prefix and fragment construction. Both expose the original
`CircularArcError` through `Error::source`. Handle
`LineArrangementError::OverlapConstruction { first, second, source }`
and `LineFragmentConstruction { segment, source }` for failed segment
bounds. These preserve `LinePathSegmentError`. Reserve
`UndecidablePointEquality` for unresolved point identity.

Use `classify_point` and `certified_sweep_length` to query explicit arcs.
A cached `ExplicitArcSweepClass::Unknown` can still admit a certified
decision when the radial determinant is refined. Terminal endpoint or
chord decisions remain ineligible for exact arrangements.

## Radial dimensions and capsule clearance (2026-12-31)

Use `hyperpath::DimensionError` in place of `DiameterError` for sweep
widths, circular pads, wire and via failures, Specctra and Hypercircuit
route conversion. The same type now covers the radius passed to
`PcbCircularBoardOutline::new` and the diameters passed to
`PcbObroundBoardOutline::new` and `PcbObroundPad::new`. Replace string
checks with `Negative` or `Unresolved { needed, stage }`. The latter
retains the predicate's request for refinement and the stage it reached.

An obround board check can now settle clearance when the closest point
on the spine is undecided. An end disk can prove containment. A strict
lower bound from the supporting line or spine box can prove a violation.
Keep handling `ClearanceStatus::Unknown` when neither bound suffices.

## Directed offsets and circle contact (2026-12-31)

Match `LineOffsetError::DegenerateSegment` in place of `UnknownDirection`
for a positive offset of a point, including inside `MeanderError::Offset`.
The endpoints are certified equal. A missing sign or bounds decision
still gives `PredicateUnresolved`.

Match `ArcOffsetError::EndpointScaleFailed(problem)` and
`RationalQuadraticBezierError::DenominatorFailure(problem)` with their
`hyperreal::Problem` payloads. Both expose the cause through
`Error::source()`. A failed division alone does not prove a pole.

When the squared center distance equals the squared radius difference,
coincidence is possible. Handle `ExplicitCircleRelationClass::Unknown`
if the support comparison cannot distinguish that case from internal
tangency. No tangent witness is available on that path.

## Bézier controls and offset samples (2026-12-31)

Use `HigherOrderBezier::new(controls)` in place of `try_new`. Five or
six controls select the quartic or quintic Bernstein basis, even if
the represented polynomial has lower degree.

After calling an `offset_*_bezier_sample` function, handle two results.
The outer `BezierOffsetError` covers distance and tangent validation.
The sample's `offset_point` now holds `Result<Point2, hyperreal::Problem>`.
Handle `Ok(point)` and `Err(problem)` in place of `Some` and `None`.
The sample retains its exact differential when normalization fails.

A certified nonzero component can establish regularity even if the
squared speed is too small to resolve. This can produce a sample where
the previous code returned `PredicateUnresolved`. If neither component
nor the squared speed decides regularity, that error remains possible.

## PH inverse length and smoothing (2026-12-31)

Call `all_satisfied()` on the Hyperpath report to check a proposed
parameter or join. The report requires the one inverse equality or all
eight smoothing rows in order. Use `certification` for the individual
residuals and reasons. Repeat replay after changing the inputs.

For quintic smoothing, handle `PhCurveError::DegenerateTangent` whenever
any of the four tangents is proved zero. An earlier unresolved norm used
to mask that result. `PredicateUnresolved` still means a direction lacks
proof when no zero could be certified.

## Jerk schedule replay (2026-12-31)

Use the planning and certification functions to obtain
`JerkRampFeedScheduleReport`, `JerkRampElementPhaseReport`,
`MultiPhaseJerkRampFeedScheduleReport` and
`PlannedJerkFeasibleLookaheadSchedule`. They now retain private counts
from the original inputs. Removing a failed suffix or removing a phase
together with its continuity record invalidates the verdict. A missing
record can have an index equal to the current list length. Use `get`
when inspecting a failure. Repeat replay after editing numeric values.

Handle `RouteCertificationError::PhaseCountTooLarge { phases }` if the
solver cannot assign distinct symbols to all phase lengths of one
element. Planning arrays, jerk reports and the length variable table
can also return `ReportTooLarge` or `StorageUnavailable`. These errors
propagate immediately, independently of the component halving limit.
Allocations inside scalar operations and solver evaluation have their
own resource requirements.

## Projection and join replay (2026-12-31)

Obtain `AxisProjectedMotionLimitsReport`, `CornerLookaheadLimitReport`,
`TangentChainReport` and `G1ChainCertificationReport` from the planner,
classifier or replay functions. They now store their original dimensions
internally. Struct literals outside the owning crate cannot supply this
evidence. Missing or surplus records invalidate the verdict even when the
remaining prefix passes. A missing final join can give a failure index
equal to the current vector length. Use `get` to inspect that position.
Rerun the operation after edits to values or geometry.

Handle `RouteCertificationError::ReportTooLarge` for host layout overflow
and `StorageUnavailable { elements, element_bytes }` for a failed
reservation. These diagnostics cover the dense grid, deferred axis
comparisons and the lookahead join and span report buffers. Scalar,
solver and other planning allocations have separate limits.

A later axis or geometric corner bound can now settle the minimum when
two weaker caps cannot be ordered. Axis projection rejects a proved
invalid input even after an unresolved sign. It still requires proof of
the first minimizing row for each of the three scalar limits.

## Meander contact and side selection (2026-12-31)

`obstacle_aware_detour_meander` and `keepout_aware_detour_meander`
can now return a route when the preferred side is proved clear and
the opposite side has unresolved incidence. Use the placement
classifiers when you need both decisions. They still require both
sides of every window to be decided.

The first undecided comparison no longer determines the outcome. A
proved invalid shape rejects the input even after an unresolved shape
check. Once inputs are valid, a single contact blocks a side. A window
with both sides blocked gives `MeanderError::ObstacleConflict` even
when another window is undecided. If a required contact decision
remains open, handle `MeanderError::ObstacleDecisionUnknown`. The
router never switches to the opposite side without proving the
preferred side blocked and its replacement clear.

## Specctra rule diagnostics (2026-12-31)

For fixed-grid import and text parsing, match
`NegativeRuleValue(SpecctraRuleField)`. Both check clearance before width.
The parser first requires a nonzero grid. The direct record converter
checks dimensions before the grid.

In `SpecctraRouteRuleAuditError`, use the following zero-based indices.

- `NegativeRuleValue` and `RuleSignUnresolved` identify the rule and
  field. The audit checks width before clearance in each rule, including
  unmatched rules. A proved negative minimum takes precedence over an
  unresolved sign.
- `RouteWidth` identifies the trace or arc slice, position within it
  and `DiameterError`. This replaces `NegativeRouteWidth` and covers
  unresolved wire signs. `InvalidTrace` now includes the trace index and
  the import error.
- `RuleOrderUnresolved` identifies the field and two source rule indices.
  `PairOrderUnresolved` identifies the two traces whose effective
  clearances still need comparison. These and the sign failures replace
  `UnknownRuleOrdering`.

Preserve `needed` and `stage` on unresolved predicates. When an effective
minimum exists but comparison with the wire is undecided, the audit
succeeds with `SpecctraRouteRuleWidthStatus::Unknown { needed, stage }`.
Inspect width findings separately from pair clearance.

## Wire widths and routing identity (2026-12-31)

Construct the `width` of a Hyperpath `SpecctraRouteArc` or
`SpecctraRouteBezier` with `WireWidth::new(value, policy)?`. Use
`width.value()` to borrow the exact diameter or `width.sweep(line)` to
consume the checked width for a straight segment. Zero represents the
centerline. Hypercircuit's `PcbRoute::to_hyperpath` now checks the common
width even for empty or curve-only routes. Handle `DiameterError` before
using the result. Layout validation still requires a nonempty, connected
route with positive copper width.

When matching `RoutingAdapterError::IndeterminateCandidateVia`, use the
fields `candidate`, `existing`, `check`, `needed` and `stage`. The candidate
index is zero-based. `ViaMatchCheck` identifies the first unresolved
comparison for a possible source via. A proved difference in either
coordinate or diameter rules out that source. Otherwise an unresolved
earlier match blocks reuse of a later via's mask.

For a nonempty candidate via list, supply unique source via IDs. A new
`autoroute-via-N` gets a numeric suffix if its name is reserved. Read the ID
from the returned record. `RoutingSolution::append_to` rejects repeated
IDs anywhere in the combined route list or the combined via list.

A reversed or collapsed axis now yields `InvalidBox` from
`BoardBoundaryGeometry::contains_axis_aligned_box` even when the other
axis order is undecided. Authoring a rectangular outline alone does
not prove a valid filled board.

## Hyperpath wire and via admission (2026-12-31)

Match `DiameterError` from `SweptLineSegment::new` and
`PcbCircularPad::new`. A negative diameter fails the domain check.
`Unresolved { needed, stage }` preserves the outstanding proof request.
All three `PcbViaStack` constructors return `ViaError`. Match
`ReversedLayerSpan`, `Land(error)` or `Drill(error)` in place of strings.
In `SpecctraImportError` and `SpecctraParseError`, match `Width(error)`
for straight or circular wires and `Via(error)` for vias. These replace
`NegativeWidth`, `NegativeDiameter`, `ReversedLayerSpan` and the generic
`PredicateUnresolved` for dimension signs.

Match `ViaLayerError::EmptyBoard` or `OutsideBoard` from
`classify_layer_transition`. Fabrication wraps these in
`ViaFabricationError::Layer`. Its `PolicySignUnresolved` variant now
carries the affected `ViaFabricationField`, refinement need and stage.

In Hypercircuit, `PcbRoute::to_hyperpath` returns `DiameterError` for a
failed straight sweep and `PcbVia::to_hyperpath` returns `ViaError`.
Match both the identity and the cause in the routing adapter's
`InvalidExistingRoute` and `InvalidExistingVia` variants. For geometry
construction during negotiated routing or ts-circuit import, match
`WireWidth` and `Via`. The underlying typed errors are also available
through `Error::source()`.

When equally scoped rules compete, an undecided comparison between
weaker bounds can now yield a certified audit if a stronger bound
covers both. Keep handling `UnknownRuleOrdering` for unresolved input
signs and unproved maxima.

## Hyperpath rectangular pad validation (2026-12-31)

Match `RectPadError` from `PcbRectPad::new`, `PcbCardinalRectPad::new`,
`PcbRoundedRectPad::new`, `PcbOrientedRectPad::new` and
`PcbCardinalRectPad::effective_rect`. Callers that previously matched
error strings should inspect `Invalid(check)` or
`Unresolved { check, needed, stage }`. Keep the latter details when
reporting a missing proof. The `RectPadCheck` names the local dimension,
corner condition or unit direction. For the effective rectangle the
dimensions are in board axes after rotation.

Polygonal, oriented and obround clearance checks can now report a
proved short despite an unresolved projection. They can also certify
spacing without identifying a unique nearest feature. The reports
still leave the axis gap and centerline intersection unset.

## Hyperpath segment endpoint comparison (2026-12-31)

Replace `LinePathSegment::exact_endpoint_equal` with `same_endpoints`.
The method compares unordered endpoint pairs and returns a
`PredicateOutcome<bool>`. Keep its certainty when using the result.
An approximate match cannot establish endpoint identity. Incompatible
coordinate orders can now certify a mismatch even when individual
point comparisons are unresolved.

`LinePathSegmentFacts::endpoint_order` holds the certified start-to-end
comparisons in x and y. Read these from `segment.facts()`. A detached
copy has no binding to a segment.

## Hypertri N-dimensional validation (2026-12-31)

Replace `DelaunayTriangulationD` with `TriangulationD::new(tds)?`. The
wrapper checks combinatorial storage. Run `tds().validate_geometric(&context)`
for finite-cell checks and retain the returned certainty. Use
`nd::delaunay_complex` to enumerate all full-dimensional candidates.

Regenerate stored geometric and flip diagnostics. In JSON the cell violation
has a required `failure` of `Invalid` or `Undecided`. The flip report has a
required `decision` of `Legal`, `Blocked` or `Failed` carrying the failure.
An `Undecided` value requires both the predicate and its refinement request.
Use `blocks_delaunay()` to distinguish an occupied sphere from a validation
failure. Only the latter has a reason. A certified inequality or interior
site can now settle a decision despite an earlier unresolved comparison.

## Mesh interchange diagnostics (2026-12-31)

Match `ValidationError::PredicateUndecided { predicate, policy, refinement }`
for modeling decisions. The separate `PredicateStorageUnavailable` variant
is gone. Use `kind()` to distinguish `ResourceUnavailable` from `Undecided`.
Inspect `Some(refinement)` for the stage and request. A guard without a
classifier report carries `None`. Projection can try another component
after an undecided comparison, but stops on a storage refusal.

Match `IoError::Construction { format, line, source }` for native mesh,
predicate and triangulation failures. OBJ face errors carry a one-based
line number when available. Other adapters can return `None`. The WebAssembly
construction error has an optional numeric `line`. Inspect the typed Rust
source for the underlying failure, including `ValidationError::AttributeAlignment`
for misaligned OBJ attributes. Local format checks can still return text
diagnostics. The direct source of `IoError::StdIo` is the original
`std::io::Error`.

DXF export now returns the native out-of-bounds error for a missing
triangle position instead of panicking. STL and AMF also retain that
cause. Earlier metadata or coordinate checks can still fail first.
VRML import accepts one leading UTF-8 byte order mark before the V2.0
header and rejects repeated marks.

## Triangulation diagnostics (2026-12-31)

Match `hypertri::Error::InvalidRingIndex` and `InvalidSimplex` to recover
the original Hyperlimit diagnostic through the payload or `Error::source`.
An indexed traversal position can differ from an authored polygon offset.
Flat hole layout errors still use `InvalidInput`.

In projected mesh operations, inspect `HypermeshError::Triangulation`
for rejected input, unsupported recovery or a missing ear. Those cases
previously shared `SurfaceArrangementFailed`. The modeling categories now
agree with direct triangulation. The field and sample wrappers also use
the shared scalar and predicate categories, including `resource_exhausted`
for cancellation and `resource_unavailable` for refused storage.

## Ring predicates (2026-12-31)

Hyperlimit now uses one borrowed `RingView` for direct and indexed walks.
Construct it with `RingView::direct(&points)` or
`RingView::indexed(&points, &indices)?`. The indexed constructor changed
from `Option` to `Result`. Handle `hyperlimit::error::RingIndexError`
before running any predicate. An invalid reference previously appeared
as `None` or `Unknown(Unsupported)` depending on the entry point.

| Removed direct and indexed functions | Call on the view |
| --- | --- |
| `ring_area_sign`, `indexed_ring_area_sign` | `area_sign(policy)` |
| `ring_convexity`, `indexed_ring_convexity` | `turns(policy)` |
| `ring2_facts`, `indexed_ring2_facts` | `report(policy)` |
| `classify_point_ring_even_odd`, `classify_point_indexed_ring_even_odd` | `locate_even_odd(point, policy)` |
| `point_in_ring_even_odd`, `point_in_indexed_ring_even_odd` | `contains_even_odd(point, policy)` |
| `classify_point_ring_even_odd_report`, `classify_point_indexed_ring_even_odd_report` | `even_odd_report(point, policy)` |

Replace `Ring2Facts` with `Ring2Report`. Match the separate `signed_area`
and `convexity` outcomes and retain both receipts when using both.
Handle `PredicateOutcome::Unknown` in place of `RingConvexity::Unknown`.
Hypertri identifies unresolved winding and membership queries by
`RingView::area_sign` and `RingView::contains_even_odd`.

## Simplex predicates (2026-12-31)

Hyperlimit's `orient_d`, `insphere_d` and `affine_independent_d` now return
`Result<PredicateOutcome<T>, hyperlimit::error::SimplexError>`. Use
`orient_d(&vertices, policy)?` in a caller that propagates the shape error.
Correct empty inputs, zero dimension, vertex count or coordinate widths
before retrying. These failures previously returned `Unknown(Unsupported)`.
For well-shaped input, keep handling `Unknown` and qualified decisions.
Affine dependence still yields a zero orientation when proved.

## Rectangular material records (2026-12-31)

Hyperpath keeps a rest-material graph and its stages read-only so that
the cuts and covers cannot change underneath their area certificates.
Replace direct field reads on `RectangularRestMaterialGraph` and
`RectangularRestMaterialStage` with methods of the same name. For example,
iterate over `graph.stages()` and inspect `stage.cuts()`. Rebuild with
`rectangular_rest_material_graph` to certify a different cutter sequence.

`RectangularPocket::new` now returns `UnorderedBounds` when Y is proved
reversed even if X is unresolved. Only retry `PredicateUnresolved` when
further order evidence is available.

## Scalar clamp (2026-12-31)

Hyperlimit's `real_clamp` returns `PredicateOutcome<RealClamp>`. Match
the decided variant before using the scalar. A proved inversion now
gives `ReversedBounds` with the comparison receipt. Remove any handling
of `Unknown(Unsupported)` for this case. An undecided comparison still
returns `Unknown`.

`Clamped(value)` requires verified bound order. With a terminal tie
against a bound the expression can now contain an absolute difference
to retain the exact projection. `UnverifiedBounds(value)` requires an
independent order check before use. Preserve the enclosing certainty
and stage in either case. Saving the scalar alone loses the qualification.

## Plane distance and cell bounds (2026-12-31)

Hyperlimit's `compare_point_plane_distance_squared` now returns
`PredicateOutcome<PlaneDistanceComparison>`. Match `Distance(order)`
for comparison with a squared Euclidean distance. Handle
`ZeroNormalResidual(order)` separately. It compares the squared plane
expression directly with the threshold. For example, the constant
equation 5 = 0 gives an equal residual at 25 but defines no plane.
Keep the outcome's certainty and stage. An approximate zero normal
can still have a nonzero coordinate.

Recompute cached point-to-box comparisons and derived sphere-cell
reports when corner coordinates tied at the approximate terminal.
Those comparisons can change because both extrema now survive a tie.
In HyperSDF, `SdfMetricStatus::complemented()` returns `Unknown` for
`UnsignedDistance` and `ConservativeLowerBound`. Negation can change
the sign of a distance and reverses the direction of a bound.

## Triangle pair evidence (2026-12-31)

In Hyperlimit, use `TriangleTriangleClassification::right_vertex_sides`
for the right vertices against the left plane and `left_vertex_sides`
for the converse. Both are absent on degeneracy. For the former coarse
labels, map each optional triple with `PlaneTriangleRelation::from`.
Keep the report's `certainty` and `stage` when consuming those labels.

`validate()` checks local consistency. Match the predicate outcome of
`validate_against_triangles` before handling its inner result. A strict
refusal is now `Unknown`. A decided mismatch can arise from a change
in ordered signs even when all six edges still miss.

For two nondegenerate coplanar triangles, a single point counts as
touching. A shared segment or area counts as overlapping, including a
triangle whose three vertices lie on the edges of the other. Recompute
stored classifications that used the earlier boundary rule.

## Ray contact decisions (2026-12-31)

For a Hyperlimit `RayTriangleIntersectionReport`, match `origin_side`
and `direction_sign` as predicate outcomes. Both are required.
`triangle_location` contains an outcome only for a unique candidate,
which can lie outside the triangle. Keep the producing outcome with
the report. Ray classifiers and batches preserve the aggregate stage
instead of assigning `Exact` to every strict success.

Match the predicate outcome of `validate` or `validate_against_sources`
before inspecting the inner result. A blocked scalar comparison or
replay now returns `Unknown`. Inspect `RatioDivisionFailed(problem)`
for an inversion error. A forward crossing requires a positive
parameter. Reserve zero for a transverse origin on the plane.
Recompute reports from the original sources after editing coordinates.

Ray and segment replay now compare the decisions and structural
expressions independently of the dispatch path. Reusing a cached proof
can change a stage. Both the retained and fresh receipts qualify the
result. Derived report equality still includes the receipts.

## Segment crossings and triangle reports (2026-12-31)

Call `intersect_segment_with_plane_values(&d0, &d1, &p0, &p1, policy)`.
Remove side labels. Each value must be the same affine plane expression
evaluated at the corresponding endpoint. For a root on the supporting
line, replace `construct_segment_plane_crossing_from_values` with
`interpolate_plane_root`. Its result can extrapolate beyond either endpoint.

Read both `endpoint_sides` as predicate outcomes. Match the outer decision
on `event.relation` or `classify_segment_triangle3_intersection_report(...)`,
then match the inner result. `Unknown` keeps the refinement request.
`Err(problem)` carries the scalar error under the same receipt.
These replace the unknown and construction failure labels and the
separate `SegmentPlaneConstructionFailure` field. A retained triangle
location now includes its own decision receipt.

Match both layers on local validation and source replay too. A successful
check can still be approximate. Retain the producing receipt and recompute
from original geometry for a fresh decision under another policy.

## Triangle queries and crossing replay (2026-12-31)

For repeated planar containment, prepare
`triangle2_orientation(&a, &b, &c, policy)`. Pass the record by reference
to `classify_point_triangle_with_orientation(&record, &point, policy)`.
Read `record.turn()` for the original sign outcome. Use `orient2` for
a standalone sign query.

For spatial containment, use `triangle3_orientation(&a, &b, &c, policy)`
and `classify_point_triangle3_with_orientation(&record, &point, policy)`.
Both records borrow their vertices. Rebuild after an edit or permutation.
A detached `Triangle2Facts` collapse hint now triggers a fresh structural check.

Recompute stored segment/triangle crossings from the sources. The plane
event uses the signed values of `orient3(a,b,c,x)` for both labels and
ratio. In a triangle report both ratio terms change sign together.
The parameter and intersection stay mathematically unchanged. The
point-defined segment/plane operation shares that expression construction,
so its symbolic representation can also change.

## Retained lifted determinants (2026-12-31)

Keep the ordered sites with the evidence. The borrowed constructors
`incircle2_evidence(&a, &b, &c)` and `insphere3_evidence(&a, &b, &c, &d)`
return `Incircle2Evidence<&Point2>` and `Insphere3Evidence<&Point3>`.
For an independent record, move the points into
`Incircle2Evidence::from([a, b, c])` or
`Insphere3Evidence::from([a, b, c, d])`. Read the rows with `sites()`.

Replace the site arguments to `incircle2_with_evidence` and
`insphere3_with_evidence`. Both calls now take `(&evidence, &query, policy)`.
Prepare new evidence for changed coordinates or row order. The direct
predicates and their sign conventions are unchanged.

## Retained planar orientations (2026-12-31)

Prepare a borrowed line with `line2_orientation(&a, &b)` or move
the endpoints into `Line2Orientation::from([a, b])`. The inferred types
are `Line2Orientation<&Point2>` and `Line2Orientation<Point2>`.
Read scheduling facts with `line.facts()`. The constructor
`line2_orientation_with_facts` has been removed. Both forms derive
facts from the same ordered points as the filters.

For `classify_point_line`, `classify_point_segment` and `point_on_segment`,
the retained forms ending in `_with_orientation` take
`(&line, &point, policy)`. Those ending in `_with_orientation_and_query`
take `(&line, &query, policy)` where `query = line2_orientation_query(&point)`.
Stop using borrowed records before changing their inputs. Prepare a new
line after reversal and a new query after editing a point. Independently
established orientation signs still require proof for the exact tuple.

## Plane evidence and report receipts (2026-12-31)

Use `classify_point_plane_with_evidence(point, &evidence, policy)`.
`Plane3Evidence<'a>` borrows the explicit plane passed to
`plane3_evidence`. End its use before editing that plane and prepare
fresh evidence for further queries.

`PlaneAabbReport::support_points` replaces the two required point fields.
Match `Some([lower, upper])` for proved witnesses. A missing product
ordering in `axis_term_orderings` leaves the pair absent. The values
remain exact extrema. Recompute reports produced by older code before
using them for bounds. Keep the outer certainty for the signs and
relation. Handle both validation methods as
`PredicateOutcome<Result<(), PlaneAabbReportValidationError>>` so that
an inconclusive replay remains distinguishable from a contradiction.

`TrianglePlaneReport::vertex_sides` and the input to
`triangle_plane_relation_from_sides` now contain three
`PredicateOutcome<PlaneSide>` values. Inspect the relation as
`PredicateOutcome<TrianglePlaneRelation>`. Match `PredicateOutcome::Unknown`
for the first refusal. Structural validation compares the aggregate
receipt. Source replay compares every receipt, including later vertices.

## Enclosure signs and projection margins (2026-12-31)

Replace `conservative_min_distance` and `conservative_max_distance` with
one call to `slab.expanded_bounds(&report, policy)`. A successful result
contains `[lower, upper]` in projection units. Handle the predicate
receipt and validation error separately. Even a qualified successful
build can retain a tiny negative margin. Expansion therefore requires
certified nonnegativity. A report declaring no expansion must have
a proved zero margin. Rebuild cached bounds computed with unproved
margins. Keep the construction receipt for source qualification.

Use `classify_interval_sign` in place of `certified_interval_sign`.
Use `classify_ball_sign(center, radius, policy)?` for both former ball
entry points, including `certified_ball_sign`. A proved negative radius
now returns `PredicateError::NegativeRadius { operand: 0 }`. An undecided
radius comparison prevents classification even under `APPROXIMATE_512`.

Both filters return `PredicateOutcome<Option<Sign>>` after domain checks.
A decided `None` means the endpoint signs differ under the policy. A
decided `Some(sign)` means they agree. Preserve the certainty for both.
Handle `Unknown` as an unresolved comparison. The dispatch operations
and interval atlas label use the new function names.

In Hypersolve, replace `CertifiedCandidateStatus::BallCertified` with
`BallSign`. For an inconclusive residual ball, match `MixedBallSigns`
for a decided difference and `BallUnknown` for the refinement request.
`BoundedUnknown` still represents an undecided point sign. Only certified
uniform signs can establish row satisfaction or violation via a ball.

## Witnessed directional bounds (2026-12-31)

Replace `WitnessedSupportSlab3` literals with `WitnessedSupportDop3::build`
from source points and integer axes. Rebuild cached carriers that used
approximate comparisons. The slab now stores a private enclosure when
final validation uses a terminal decision. Its public `min` and `max` are
policy-selected candidates. Read raw bounds from `to_support_slab3()`
or `to_support_dop3()?` and handle each optional witness index separately.
Keep the construction or refresh receipt alongside the converted result.
For expanded bounds, supply a proven nonnegative margin in projection units
to the slab's conservative distance methods.

Handle `SupportDopValidationError::EnclosureMismatch` on replay. Changes
to source expressions or available proofs can change the retained bounds
or indices. Stronger proofs can also disqualify a candidate. Rebuild from
the source if replay fails. A refresh that only replaces an enclosure
counts as an axis rebuild even if no candidate was invalidated.

## Closed intervals and planar box queries (2026-12-31)

Recompute cached interval, box and triangle-bound exclusions that used
approximate endpoint order. Hyperlimit now compares the query with both
interval endpoints or all three projected vertices as needed. Two
intervals can require four comparisons across their endpoint pairs
after normalization. A terminal tie may still qualify contact. Keep
the certainty receipt with the result.

Rebuild directional box reports that used approximate product order.
A tied coordinate now contributes an exact absolute difference to the
projection. This can change the stored expression and source replay.
A singleton strictly inside a slab still yields `ConservativeOverlap`.
That label alone cannot establish positive overlap width.

Rebuild directional slabs from source points if the original selection
used an approximate comparison. On each affected axis,
`SupportDop3::from_points` performs a second, balanced scan. An extremum
can now contain an absolute difference and have no proved attaining
index. Handle `None` for either witness and retain the construction
receipt. This does not change the integer-axis `WitnessedSupportDop3`
contract requiring explicit witnesses.

For ordered 2D boxes, membership and overlap can now return false after
an earlier unresolved comparison. This includes Hypercurve's closed
box queries. Keep handling uncertainty when no inequality disproves
the result. Unordered inputs still require successful normalization.

## Polygon box queries (2026-12-31)

Recompute cached polygon box hits, pair lists and Boolean results that
depended on terminal extrema. `ExactBvh` now rechecks individual
projections when a terminal tie may have hidden a polygon or vertex.
This also applies to candidate pairs and the compact winding hierarchy.
A single query can scan all faces and a pair query can test the full
Cartesian product. A terminal decision still qualifies the result under
`APPROXIMATE_512`. Only use `primitives()` for independent rejection
when the build receipt is certified.

Hyperlimit's ordered 3D box intersection and containment predicates can
return false after a later comparison proves rejection. A hierarchy node
whose overlap is unresolved now allows descent. A required unresolved
primitive comparison still returns an error. Query callbacks start
after all hits are known, and pair callbacks publish complete left rows.
Handle `ReservationFailed` for refused hierarchy tables and query buffers.

## Hypermesh point pruning (2026-12-31)

Recompute stored point selections that used `APPROXIMATE_512` for
hierarchy construction or queries. A terminal tie could hide a small
coordinate or a negative normal component. Multiplication by a large
factor could then give opposite, certifiable signs within a group
previously returned or skipped as a unit.

`ExactPointBvh` now scans points when the build consumed a terminal
comparison. The approximate policy keeps the build qualification for
matching inputs. Strict queries decide point signs independently.
On a certified tree, an inconclusive box test forces descent. The same
rule protects the borrowed hierarchy used during convex hull construction.
Call signatures and index order are unchanged.

## Hypermesh plane classifications (2026-12-31)

Replace `classify_projective_point` with `classify_homogeneous_plane_form`
at the Hypermesh crate root or in `geometry`. Its sign belongs to the
supplied tuple. To recover affine sidedness, establish that the weight is
nonzero and reverse a nonzero result for negative weight. Keep the
certainty of both decisions. For affine inputs use `classify_point`.
The form accepts directions and even the all-zero tuple, so its result
alone cannot validate a projective point.

`Plane::axis_split_value` now tests symbolic coefficients under the
selected policy. Handle `PredicateUndecided` for a required unresolved
sign and `Scalar` for division failure. A successful `None` means the
policy found a zero normal or at least two nonzero components. With
`Approximate512Consumed`, a terminal zero can affect either `Some` or
`None`. Check the receipt before using a split as proof of alignment.

## Hypermesh reduced triangle sources (2026-12-31)

Regenerate cached Boolean batches and any snapshots that include
`TriangleSource` rows. A coplanar fan previously assigned its least
source to every replacement triangle. Each replacement now takes the
least positive-area contributor to that triangle and the orientation
relative to that contributor. The global triangle numbering is unchanged.
When strict attribution is undecided the reducer retains the original
fan, which can change vertex and index rows too.

## Hypermesh Boolean program diagnostics (2026-12-31)

Match the `reason` in `HypermeshError::InvalidBooleanProgram` on
`hypermesh::error::BooleanProgramError`. It replaces a static string.
`EmptyRoots` signals no requested outputs. `OperandOutOfBounds` identifies
the node and mesh index. `NonEarlierDependency` identifies the node and
its first invalid reference. `RootOutOfBounds` identifies the requested
output and missing node. All indices are zero-based. An empty input slice
still gives `EmptyInput` before program validation.

## Hyperlattice transform classification (2026-12-31)

Replace `Matrix3TransformKind::Projective` and
`Matrix4TransformKind::Projective` with the corresponding `General`
variants, including in exhaustive matches. The recognition order is
unchanged. This fallback can include a singular matrix, an affine map
with a nonunit homogeneous scale, or an entry whose zero status is
unknown. Use the matrix and the input domain to establish finite images
and orientation. A signed permutation can also move the weight coordinate.

## Hyperlattice direction prescaling (2026-12-31)

For a spatial direction `v` of type `Vector3`, call
`matrix.div_diagonal_direction_vector([a, b, c], &v)?`.
The previous call accepted a fourth divisor and a fourth input
coordinate but ignored both. The result remains a `Vector4` with the
weight from the matrix's last row.

For an existing `Vector4` whose weight matters, call
`matrix.div_diagonal_vector([a, b, c, d], &v)?` instead. Only a known
zero weight can skip division by `d`. To obtain the full matrix
quotient, use `matrix.div_diagonal([a, b, c, d])?`, which requires
all four scales to be invertible.

## Hyperlattice matrix batch storage (2026-12-31)

Handle `BlasResult<Vec<_>>` at each call to `Matrix3::transform_vec3_batch`
and the four `Matrix4` methods `transform_direction3_batch`,
`transform_vec4_direction_batch`, `transform_vec4_point_batch` and
`transform_vec4_batch`. For example, use
`let output = matrix.transform_vec4_batch(&vectors)?;` in a function
returning `BlasResult`.

A refused result or workspace reservation returns `Problem::Exhausted`.
An impossible buffer layout returns `Problem::OutOfRange`. Inputs stay
available for retry. Successful calls preserve order and return the
entire batch, including an empty vector for empty input. The point and
direction specializations still require their stated input weights.

## Hyperlattice vector length (2026-12-31)

For `Vector2`, `Vector3` and `Vector4`, replace `v.norm()` with
`v.magnitude()?` and propagate the scalar `Problem`. The former method
panicked when the square root could not establish the sign of the sum
of squares. Keep using `norm_squared()` when you need the squared value.
Replace `Vector3::zeros()` with `Vector3::zero()` and make the same
change in two and four dimensions.

Rust callers of `Vector3Js::length` now receive `Result<f64, JsValue>`.
JavaScript callers still receive a number on success. Catch a
`GeometryError` on scalar failure, including `resource_exhausted` on
sign refinement exhaustion. A successful length that cannot be projected
to finite binary64 continues to give `NaN`.

## Hyperlattice product status queries (2026-12-31)

All `ProductSum2Facts<N>` queries take `&self`. Method calls borrow
automatically. Pass a reference in fully qualified calls and update
function pointer signatures. Store `known_zero_count()`,
`known_nonzero_count()` and `unknown_zero_count()` in `usize`.
The counts include all `N` entries, even above `u32::MAX`.

| Previous product query | New name |
| --- | --- |
| `known_zero_mask()` | `known_zero_prefix_mask()` |
| `known_nonzero_mask()` | `known_nonzero_prefix_mask()` |
| `unknown_zero_mask()` | `unknown_zero_prefix_mask()` |

Bit `i` still represents term `i` for `i < min(N, 64)`. Use
`all_terms_known_zero()` to check every term, including the unmasked
tail. The displacement and vector mask names are unchanged.

## Hyperlattice benchmark measurements (2026-12-31)

Update Criterion filters and stored-result consumers for `mathbench`.
Only native rows exercise checked methods, cancellation signals and
operator aliases. Historical adapter rows carrying those labels timed
ordinary methods. Rerun measurements in a fresh `CRITERION_HOME`.

| Historical filter | Current selection |
| --- | --- |
| Adapter `scalar_ops` reciprocal variants or `powi_negative_one` | `reciprocal` |
| Adapter `scalar_ops` transcendental method ending in `_abort` | The unsuffixed method |
| Adapter `scalar_ops` `zero_status` | `is_zero` for a Boolean. Native `zero_status` retains three outcomes. |
| Adapter `vector_ops` `vec3 dot_abort` or `vec3 magnitude_abort` | `vec3 dot_dense` or `vec3 magnitude_dense` |
| Adapter `vector_ops` checked normalization or scalar division | `vec3 normalize` or `vec3 div_scalar` |
| `vector_ops` `vec4 dot` or `vec4 magnitude` | `vec4 dot_dense` or `vec4 magnitude_dense` on all backends |
| Adapter `matrix_ops` checked or signal-aware method | Ordinary `inverse`, `powi`, `div_scalar` or `div_matrix` |
| Adapter `matrix_ops` `bitxor` | `powi` for the cube |
| Native `affine_inverse` or profile `inverse_checked_affine` | `affine_inverse_checked` |
| Profile `div_matrix_affine` | `affine_div_matrix` |
| Identity point or direction `_transform_direct` | `_transform` with the same prefix |
| Translated diagonal point or direction `_batch_public_assumed` | `_batch_assumed` with the same prefix |

The dense dot and magnitude measurements return scalars. Historical
adapter Vec4 reductions and Vec3 magnitude included vector construction
and zero padding. For matrix profiles, one four-vector batch counts as
one method call. Older profiles divided by four for these batches
except the signed permutation. The raw dispatch counts already covered
the whole batch.

## Compare Real values with explicit evidence (2026-12-31)

`Real` keeps structural `==`. It no longer implements `PartialOrd` for
pairs of reals or for either order with `f64`. Previously ln(529) and
2 ln(23) could compare numerically equal while `==` returned false.

- Replace ordering operators and `partial_cmp` with
  `a.certified_cmp_until(&b, floor)`. Match `CertifiedRealOrdering::Known`
  for the ordering and its certificate. Propagate `Unknown` or retry with
  finer precision. Never pass a guessed tie to a sort comparator.
- Import a float with `Real::try_from` first. Nonfinite input is a
  conversion failure. A finite float retains its exact binary value.
- Use `Real::DEFAULT_COMPARISON_FLOOR` in place of
  `Real::PARTIAL_CMP_MIN_PRECISION` to retain the −2048 floor.
  Callers with a predicate policy should keep using its decision
  and certainty handling. The floor does not bound total work or memory.
- Replace `a.min(&b)` and `a.max(&b)` with `a.min_until(&b, floor)` and
  `a.max_until(&b, floor)`. Both return `Option<&Real>`. A proved tie
  selects `a`. Previously an undecided order also selected `a`.
  It now returns `None`.

## Evaluate cone rulings at selected distances (2026-12-31)

Pass the joint UV directly to `Surface::point_at`, `partials_at`
or `normal_at` when the cone longitude has a scalar view. The
second coordinate measures distance along the ruling from the apex.
A negative distance gives `SurfaceParameterOutsideDomain`. At zero
distance the point is the apex and `normal_at` reports
`SingularSurfaceParameter`. Use exact comparisons on selected points
and vectors even when `try_coordinates()` is absent.

A split through a frustum seam can now retain selected distances
through area queries and native validation. Both require enough
storage to reassemble the line restrictions. Retry numeric exhaustion
with the same model or archive. The native record format is unchanged.

## Evaluate cylinder rulings at selected heights (2026-12-31)

`Surface::point_at`, `partials_at` and `normal_at` now accept a
cylinder UV with a selected height when its longitude projects to
an exact scalar. Pass the joint UV from the pcurve directly. A
point can have a `surface_source()` and no `try_coordinates()`
view. Compare it using `coincides_with` or an exact linear form.
A longitude without a scalar view can still give
`UnsupportedSelectedEvaluation`. Similarities scale the axial
coordinate and reflections negate the unwrapped longitude.
Native replay uses the existing `SurfaceImage` record.

## Retry tensor graph validation after storage refusal (2026-12-31)

Building a solid can now return
`BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))`
when the tensor graph proof cannot reserve its buffers. Native validation
reports this through `PersistenceError::Build`. Keep the source bytes
and decode them again when storage is available. A refused reservation
leaves the geometry undecided. The archive format and signatures are
unchanged.

## Retry a mixed skeleton after storage refusal (2026-12-31)

A line and arc contour can now report `StorageUnavailable` during
`StraightSkeleton` when reserving active vertices, copying a trial,
splitting a cycle or retaining tied candidates. Discard the failed
attempt and retry the original contour when storage is available.
Cancellation still reports exhausted work. Neither outcome establishes
a geometric blocker or a partial graph. Public signatures are unchanged.

## Handle storage refusal during skeleton admission (2026-12-31)

A refused self-contact bound now returns a `StorageUnavailable`
error for `StraightSkeleton`. Use `UncertainSelfContact` only for
an unresolved geometric test. The error can also occur when creating
a line trajectory point, retaining tied candidates or recording a
collapse. Retry with the original contour once storage is available.
No public signature changed.

The WASI cancellation fixture now uses the same `TryFrom` conversion
as the host for both rational quadratic arcs. The chart and path must
be constructed successfully before checking their release.

## Require completion for skeleton combs (2026-12-31)

A split can finish one child with a terminal ridge while the other
child continues. A simultaneous collapse can also use a split node
as one end of a ridge. Inspect the returned stage and graph before
using the event counts. A certified receipt alone can accompany a
blocker. Graph growth and copying nested support histories can report
`StorageUnavailable` through the existing straight skeleton error.
Retry from the input after storage becomes available.

Select `comb_8/contour`, `comb_12/contour` or `comb_20/contour` in the
straight skeleton benchmark. These groups replace the `evidence`
groups which could time an incomplete attempt. No public signature
changed.

## Handle refusal inside skeleton contact queries (2026-12-31)

The `StraightSkeleton` blocker can now report `StorageUnavailable`
while intersecting moving supports, selecting a junction or collecting
tangencies and triple contacts. Even the second point of a pair can
fail. Discard the attempt and retry from the original input when storage
is available. Treat an empty list as evidence of no predicted events
only after the query succeeds. No signature or policy change is needed.

## Handle straight skeleton storage refusal (2026-12-31)

When building a straight skeleton or predicting events, handle a
`StraightSkeleton` blocker with reason `StorageUnavailable` before
reading the graph, trajectory list or events. This can now occur when
reserving source rows, gathering three supports, copying a trial
splice, allocating a conic branch or growing an event list. A global
contact query can also report refusal from its nested line schedule.

Retry from the original contour or path when storage is available.
Cancellation still requires a fresh work scope and a live token.
A refused prediction says nothing about whether a contact exists.
Signatures and successful outputs are unchanged.

## Handle work refusal in native views and skeleton queries (2026-12-31)

`Curve2::native_image` and `Curve2::native_segment` can return a
`NativeTopology` blocker even for a stored line or arc. Path and
contour skeleton queries, including trajectory and event queries,
can return a `StraightSkeleton` blocker before producing a report.
Handle the outer error before inspecting the report's own blocker.

After denial or cancellation, inspect the enclosing work receipt for
the cause of `BudgetExhausted`. Retry in a fresh scope with sufficient
work and a live token. A refused reservation for the path's segment
row returns `StorageUnavailable`. Retry that operation when storage
is available. Neither failure establishes a missing primitive image
or an empty event set.

## Budget unary images and retry refused map storage (2026-12-31)

Polynomial and rational images can refine a rational source beyond
64 bisections to separate close conjugates. Rational maps can also
continue narrowing to exclude a denominator zero after proving the
selected root is a nonpole. A successful direct construction may now
leave component reports empty. Consume the selected representation
when the final status is `Transformed`.

Use `hypersolve::work_budget::with_budget` to cap bisections and
promotions. A finite cap may give `BudgetExhausted` where a fixed
schedule previously stopped or tried another construction. Retry
with a fresh scope. A refused refined domain or cached reduction
reports `StorageUnavailable` and leaves that stage open to retry.

## Budget adaptive root separation (2026-12-31)

Allow for more than 64 bisections per source when separating competing
binary images, excluding a linear pole or reversing a selected interval.
This also applies when comparison constructs a difference with zero
comparison rounds. For rational source data and rational pole coefficients
where relevant, previous refusals can become certified results. Under a
finite budget the next bisection can instead return `BudgetExhausted`.

Use `hypersolve::work_budget::with_budget` to bound promotions and
refinements. Retry exhausted attempts in a fresh scope. These counters
leave total time, scalar sizes and heap use unbounded. Symbolic source
data and general unary image enclosure tests retain the short schedule.
Handle `StorageUnavailable` when squaring a represented root and consume
only a successful result.

## Consume refined binary images (2026-12-30)

`transform_algebraic_roots_binary` can now return `Transformed`
when the starting bounds include competing resultant roots. For
division, a divisor selected in `(0, 1]` can also succeed once the
solver proves closed bounds away from zero. Use the returned
representation on success. A zero in the original enclosure alone
does not prove division by zero.

Allow for root refinements before the promotion for division and
after it for all four operations. Retry on `BudgetExhausted` with a
fresh work scope. `NonIsolatingImageInterval` can mean that a source
recount failed or that the internal round limit left several
candidates. Increasing the external budget cannot change that limit.

## Inspect domain preflight receipts (2026-12-30)

Handle the `Result` from `certify_candidate_domains`. On
`DomainReportStorageError`, use `constraint_index` to locate the source
row and `Error::source` to inspect the reservation failure. Retry the
whole preflight when space is available. There is no partial report.

In a completed report, match `DomainCheckStatus::Evaluated { operand,
outcome }`. The value previously stored in `DomainCheck::operand` now
accompanies the `PredicateOutcome<bool>`. Inspect the decision's
certainty and stage or the unresolved comparison's need and stage.
Use `is_certified_valid()` or `is_certified_invalid()` when a proof is
required. An approximate answer satisfies neither query.

Match `DomainCheckStatus::EvaluationFailure(error)` for an operand that
could not be evaluated. For a missing binding, match
`ExprEvalError::UnboundSymbol(symbol)` to access its ID and optional
label. The same error type distinguishes failed evaluator storage from
a scalar domain error. Other checks remain available.

## Handle typed replay failures (2026-12-30)

Match `ReplayFailure { error }` on `CertifiedCandidateStatus` and
`ActiveSetRowStatus` in place of `DomainFailure { message }`.
Inspect the retained `EvalError`. For example, retry
`EvalError::Expr(ExprEvalError::StorageUnavailable)` with more space.
Use `is_replay_failure()` on a candidate status to include invalid ball
radii in the same count while retaining the separate radius diagnostic.

Use `ReplayFailure` for the corresponding batch, failed-constraint and
active-set outcomes and for `AlgebraicRootCandidateStatus` (previously
`ReplayDomainFailure`). Read `replay_failure_rows`,
`replay_failure_candidates` and `replay_failure_constraints` in place of
the corresponding `domain_failure_` fields. An affine or multivariate
quadratic Krawczyk box can now report
`IntervalBoxError::StorageUnavailable { constraint_index }` at its center.

The names on `CertifiedCandidateRow`, `ActiveSetAuditRow` and
`ActiveSetUpdateRow` are owned `Box<str>` snapshots. Borrow them as
`row.name.as_ref()` for string comparisons. Replay after editing a
problem or bindings. Batch and active-set queries now examine the
retained rows and can reject stale counts or inconsistent update masks.

## Preserve zeroth-power domains during root extraction (2026-12-30)

Handle `ExprEvalError::StorageUnavailable` when matching point replay
errors. It can occur while saving pending operands or copying the
label of a missing binding. Retry the original expression when storage
is available. `EvalError::Expr` retains the underlying error.

Recompute isolation reports for equations containing zeroth powers.
For example, x²(x − 2)x⁰ has just the root 2. Zero is outside the
domain of the expression. Degree, multiplicity, Descartes variations
and Bernstein controls now describe the equation after removing
excluded factors. Evaluate the source expression for its value.
An identity with excluded points such as x⁰ − 1 gives
`UnsupportedCoefficient` in whole-line isolation.

## Replay exact point proposals (2026-12-30)

Replace `certify_isolated_rational_root_witnesses` and
`certify_isolated_rational_root_witnesses_with_config` with
`certify_isolated_root_witnesses(analysis, base_context, reports, config)`.
Pass `CandidateCertificationConfig::default()` to keep the default
precision floor. A supplied `Real` can represent a radical.

Match `NoPointWitness` in place of `NoExactRationalWitness`. A missing
or unrecognized symbol on a point gives `MissingSymbol`.
Only `ReplayRejected` establishes a violation. Without a proved
violation, inspect `ReplayDomainFailure` for evaluation errors and
`ReplayUndecided` for unresolved signs or an empty replay. Retain
the nested row report for mixed outcomes. `ReplayCertified` proves
the current active constraints at the proposed bindings. Use
`represent_univariate_algebraic_roots_from_reports` when the root
selection and census also need validation.

## Budget nested Taylor joins (2026-12-30)

When joining generated models, allow one graph entry per simultaneously
suspended query. This limit applies to construction of the full range as
well as later subbox queries. Check it separately from each stage's table
requirements. A chain of 256 generated operands needs at least 256 entries
even when every stage exposes just one row. An insufficient entry limit
returns `TaylorPolynomialError::Taylor(TaylorError::Expression(ExpressionError::SizeExhausted))`.
Keep a clone of a consumed operand for retry with a larger budget.

Inspect nested sources through `joined`. The model's debug output now
summarizes the source, stage count and final range.

## Inspect retained Taylor certificates (2026-12-30)

`TaylorPolynomialTerms` is a read-only coefficient table. Replace map
indexing with `terms.get(&[(symbol, exponent)])` and handle an absent key.
Use `terms.get(&[])` for the constant and `terms.iter()` for the ordered
powers and coefficients. A present exact zero differs from an absent term.
Construct models through the polynomial operations. Editing a coefficient
in isolation would invalidate the stored enclosure and residual evidence.

`TaylorPolynomialModel::model_map` returns `Option<&TaylorModel>`.
Keep the original shared handle when passing a model to `compose` if
you also need it independently. An `apply` stage owns its generated
certificate. Borrow it for inspection or replay its source, request and
remainder selection to construct another model.

## Record QR and affine noise choices (2026-12-30)

Rebuild incomplete Hyperdynamics recipes from the original run settings.
The decoder rejects missing choices. JSON `null` explicitly disables an
optional method. Changing a choice can change the enclosure or the work
needed for completion.

- For `QrEvolutionOptions`, supply `proposals` and `taylor_order`. Select
  `EveryWindow` for a comparison in each window and `None` for Picard
  alone. Rust construction defaults select backoff up to 16 and order 3.
- For `FlowNoiseRequest` and `FlowNoiseEvolutionOptions`, supply
  `remainder`, `round_coefficients` and `column_cutoff_bits`. To run with
  Lagrange remainders, exact coefficients and no cutoff, use `Lagrange`,
  `false` and `None`. The evolution constructor defaults to `Adaptive`,
  `true` and `Some(16)`.

On storage refusal in a QR branch, use the completed window prefix.
A projected branch alone cannot settle a pending comparison. In Taylor
and affine evolution a successful refinement can remain in the attempt
history when recording its accepted index fails. Use the accepted
segments to determine the reached time. Retry from the original inputs
with fresh resources to certify the whole horizon.

## Handle field storage refusal (2026-12-30)

Hyperdynamics reports refused field tables and shared owners through
`FieldError::Expression(ExpressionError::StorageUnavailable)`. Follow
the source chain from the operation that stopped. Keep a replayable
definition when passing ownership. Retry with available memory and a
fresh budget. Scalar payloads, boxed differentiation rules and total
heap use remain outside this guarantee.

Use `segments()` to consume a certified evolution prefix. A verified
attempt can lack an accepted segment index. Clock output covers only
mapped segments. Chart transport publishes original-coordinate results
together. Check whole-horizon status before consuming the final endpoint.

An `Rk4Failure` owns the request and trace inline so that reporting a
refused reservation needs no new owner. Borrow these through the getters.
Cloning the failure can now allocate for the request and trace. Neither
a sampled endpoint nor a partial trace certifies a step.

## Handle expression graph storage refusal (2026-12-30)

Match `ExpressionError::StorageUnavailable` when a flat graph cannot
reserve a table, symbol label or shared owner. Check the same cause
inside `CurveRangeError::Expression` and `SurfaceRangeError::Expression`.
An entry overflow still reports `SizeExhausted`. Extra work units
cannot guarantee storage. Retry with available memory and a fresh
budget. Keep replay data if retrying `from_definition`, which consumes
its input. Scalar payloads and boxed local differentiation rules
remain outside the graph storage guarantee.

Composition, affine reparameterization, coordinate changes, QR,
chart transitions and primitive proposal preparation and estimation
also report this cause. Follow the adapter error's `source()` chain.
Keep a replayable copy of any consumed parameterization, chart or
basis request needed for retry. Reuse the original validated source
with a fresh budget. No partial map, factorization or estimate is
returned on storage refusal.

## Propagate univariate elimination stops (2026-12-30)

Handle `UnivariateResultantError::WorkDenied(denial)` and
`UnivariateSubresultantChainError::WorkDenied(denial)` in direct
callers. A stop in Sylvester elimination now reaches the first
variant directly. Remove matches on
`Determinant(BareissError::WorkDenied(_))`. Other determinant
errors retain their arithmetic cause.

A stopped scope rejects even scalar inputs before validation.
Keep the first denial and retry in a fresh scope. The batch API
still reports a work denial for the entire schedule. An allocation
refusal in the exact component probe also stops the attempt.

## Report ordered-field work denials (2026-12-30)

Implement `OrderedFieldPolynomialContext::work_error` for every
coefficient context. Map the supplied `work_budget::BudgetExceeded`
to the field's work failure without allocating or invoking arithmetic.
A forwarding context can use `F::work_error(denial)`. The enclosing
work scope retains the precise denial, including cancellation.

Propagate this error from direct quotient, sign remainder, gcd,
root count, sign and vanishing queries. A stopped scope rejects even an
empty polynomial. A fresh zero-unit scope still admits an uncharged
query. Retry a denial outside the stopped scope. Isolation
keeps its existing report for solver stops and propagates callback
errors directly.

## Import a native field into a selected polynomial field (2026-12-30)

`SelectedPolynomialField::from_recursive` now returns
`Result<SelectedPolynomialField, SelectedPolynomialArithmeticError>`.
Use `let field = SelectedPolynomialField::from_recursive(native)?;`
in arithmetic, selection and replay. The original native authority
and its selected roots remain shared. No new root selection is needed.

If the shared owner cannot be allocated, arithmetic reports
`Uncertain(StorageUnavailable)`. A stopped work scope gives
`Uncertain(BudgetExhausted)`, including when a lift can reuse a value
directly. Field predicates and definition replay carry the same reasons
through their classification channel. Retry in a fresh scope after
a work stop. The definition format and record limits are unchanged.

## Propagate recursive quadratic construction failures (2026-12-30)

In Hypersolve use `let child = parent.extension(radicand)?;` and
`let value = child.element(retained, radical)?;` in functions
returning `Result<_, UncertaintyReason>`. Both methods and
`RecursiveQuadraticValue::from_extension` now return that result
type. The caller still proves strict positivity of the radicand.
A wrong parent or an element requested on a base gives `Unsupported`.
Only that reason allows a search for a different field through
`optional_recursive_image`. Propagate `StorageUnavailable` and
`BudgetExhausted` to the caller.

`RecursiveQuadraticValue::normalize_positive_scale` now reports
`UncertaintyReason` directly. Failed replacement leaves the tuple
and its sharing intact. The base constructor retains its classification
and optional admission result. Failure to allocate its owner gives
uncertainty. For explicit native base and extension handles use
`triomphe::Arc`, including identity comparisons. The native replay
format is unchanged.

## Inspect or replay a recursive quadratic field (2026-12-30)

Hypersolve removed `RecursiveQuadraticField::base_and_extension_path`.
Use `field.retained_base()` to borrow the selected base. Clone this
handle when the base must outlive the field. Use `field.extension_depth()`
to count the positive square roots adjoined above the two base speeds.
Neither query allocates.

For ordered replay, use `let path = field.extension_path()?;` in a
function returning a result with `UncertaintyReason`. The handles
remain in parent-before-child order. A base alone gives an empty
path. A refused path returns `StorageUnavailable` and interrupted
work returns `BudgetExhausted`. Joins and embeddings propagate these
failures through their existing result or classification channels.
The input tower remains available for retry.

## Propagate Bézier prefix table failures (2026-12-30)

In Hypercurve, `BezierAreaPrefixSums2::from_contributions` and
`BezierAreaMomentPrefixSums2::from_contributions` now return
`CurveResult<Self>`. Propagate the result before reading a range.
For example, use `let table = BezierAreaPrefixSums2::from_contributions(areas)?;`.
The quadratic and cubic constructors already return results.

Refused table allocation or growth returns `CurveError::StorageUnavailable`.
A stopped work scope blocks construction and range subtraction, including
empty inputs. A failed constructor can consume contributions before it
stops. Retry with a fresh iterator over the original data.

## Handle polynomial Bézier evaluation and subdivision failures (2026-12-30)

In Hypercurve, `QuadraticBezier2::point_at` and `CubicBezier2::point_at`
now return `CurveResult<Point2>`. Both degrees accept extrapolation.
`CubicBezier2::split_at_exact` now returns `CurveResult<(Self, Self)>`,
matching the quadratic operation. Propagate each result before using
the point or either child.

```rust
use hypercurve::{CubicBezier2, CurveResult, Point2, Real};

fn cut(curve: &CubicBezier2, t: Real) -> CurveResult<Point2> {
    let point = curve.point_at(t.clone())?;
    let (left, right) = curve.split_at_exact(t)?;
    assert_eq!(left.end(), right.start());
    Ok(point)
}
```

Refusal of point or child control storage returns
`CurveError::StorageUnavailable`. Exhausted work returns
`CurveError::UncertainFiniteCurveProjection` with
`UncertaintyReason::BudgetExhausted`. A failed split publishes
neither child. Retry with the original curve. The work scope does
not bound every allocation in scalar arithmetic.

## Preserve stopped work in Hypersolve trivariate maps (2026-12-30)

Handle `PolynomialProofError` in place of `TryReserveError` for these
functions in `hypersolve::trivariate_arithmetic`.

- `trivariate_substitute_affine_axis`
- `trivariate_axis_bivariate_coefficients`
- `trivariate_specialize_axis_bivariate`
- `trivariate_linear_axis_coefficients`
- `trivariate_from_axis_bivariate_coefficients`
- `trivariate_restrict_to_box_bounds`

Propagate the outer error with `?`. For a classification use
`PolynomialProofError::reason` to distinguish `BudgetExhausted` from
`StorageUnavailable`. Only `Ok(None)` permits another strategy when
a map is optional. The box restriction always returns a tensor on
success. `TrivariatePolynomial::to_dense_polynomial` keeps its error
type and now also reports `UncertaintyReason::BudgetExhausted`.

Supply at least one stored coefficient per factor to `multiply` and
`sum_products`. Empty factors give `Unsupported` regardless of partner
degree or other terms. For a zero factor, store one zero or lift the
empty coefficient list with `from_axis_polynomial_or_zero`. Ragged
omissions within a populated tensor still contribute zero.

## Use the squared radius in Hypercurve segment facts (2026-12-30)

Replace `Segment2Facts::exact_rational_arc_radius` with
`Segment2Facts::radius_squared_exact_rational`. This matches
`CircularArc2Facts`. A stored square of 2 qualifies even though the
radius is √2. A line has no radius and always reports `false`.
For an arc, a clear flag leaves rationality undecided.

## Share display coordinates across Hypercurve plot layers (2026-12-30)

Inside the demo, collect wires, shapes and intersection markers
in one `Layers` value per frame. Use `show_editor` for editable
plots and pass the supplied scale to drag handling. The transform
in the plot response maps display coordinates. Labels, live edits
and serialized records remain in model units. The fixed corner and
stress scenes use `Layers::draw` in their existing model units.

## Edit only incident Hypercurve handles (2026-12-30)

In the Hypercurve demo, `Polyline::handles()` now iterates in table
order. Use `handle(index)` for one slot and collect only when a
snapshot is needed. Use `set_handle` on drafts and validate at Apply.
For an admitted live wire, handle the error from `drag_handle` before
redrawing. A rejected move leaves the last valid wire in place.

Editing either copy of a matching endpoint moves its neighbor at
that joint, including the closing seam. To move an independent
control at the same coordinates, edit its own row. A repeated visit
to a crossing and coincident ends of an open wire stay independent.

## Validate editor drafts and shared scenes before applying them (2026-12-30)

In Hypercurve UI, correct a rejected draft in the same tab and apply it
again. A failed submission preserves both drafts and the live wires.
The single offset tab reads one wire object. The Boolean tab reads
`polyline1` and `polyline2` in an object. The multi-offset tab reads
a `polylines` array inside an object. Give each operand and each
weight exactly once. Applying a fixed layout preserves any additional
stored wires beyond its visible slots.

Use at least two vertices for a bulge chain. For explicit primitives,
match adjacent endpoints exactly at their stored binary64 coordinates.
To close such a wire, include the edge or edges that return to the
start. Setting `is_closed` alone cannot supply a missing edge.
The single offset editor permits an open source. Both Boolean wires
and each ring in the nonempty multi-offset list must be closed.
An empty compound Boolean operand remains valid.

The Share action checks the records that will be reauthored on
load, including hole boundaries, before copying a URL. A pole
between preview samples or a zero control weight now stops the
submission. The general Hypercurve path constructor can still
represent open paths and rational spans with denominator zeros.

## Project rational quadratic weights together (2026-12-30)

Use `RationalQuadraticBezier2::finite_display_weights()?` to obtain
the start, middle and end weights for a finite editor. Multiplying
all three by the same nonzero factor leaves the curve unchanged.
Independent binary64 conversions can erase that relation. The
display triple may have a different common scale from `weights()`.

Handle `CurveError::RationalQuadraticDenominatorZero` as a zero of
the source denominator on the unit interval. A finite restriction
can still be meaningful. `CurveError::InvalidDisplayWeights` means
the projected triple would lose a weight sign or introduce a zero
of the denominator. Keep the source for exact operations in both
cases and propagate undecided predicates and stopped work.

The Hypercurve editor requires explicit `start_weight`, `control_weight`
and `end_weight` for every rational quadratic. Include both
`curve_data` and `vertex_data` on each wire, using an empty array
for unused controls, and set `is_closed` and `is_hole`. Shared scenes
also require `fillet_radius`, `chamfer_setback`, the `torture` request
and the `segmented` switch on both Boolean scenes and the stress
scene. Regenerate incomplete links or records from their authored
inputs. The editor no longer infers those values on import.

## Project circular controls from the source arc (2026-12-30)

Use `CircularArc2::finite_display_bulge` for a signed display coefficient.
The existing `bulge()` borrows an authored coefficient when retained.
A center-defined arc can have a finite display bulge without one.
Handle `Ok(None)` as a full circle and propagate a projection error.
A vanishing coefficient cannot be substituted for a straight edge.

One stored arc can now supply two editor spans. A full turn uses two
semicircles. An arc with coincident display endpoints can use its
interior sweep midpoint when visible. Keep the source path for exact
queries. Editor JSON and share links reauthor the displayed spans,
so control indices need not correspond to native edge indices.

Plotting now tests the emitted samples for finite coordinates.
A radius of `1e300` no longer suppresses a semicircle merely because
squaring the radius overflows. On the same diameter a bulge of
`1e10` requires a sagitta outside binary64 and the entire plot item
is withheld. Screen conversion can still fail independently.

## Choose a binary projection explicitly (2026-12-30)

Replace `f32::from(real)`, `f64::from(real)` and float-valued `real.into()`
with one of the following borrowed calls. Remove clones made solely to
export the number. Exact float ingress via `Real::try_from` is unchanged.

| Need | Call | Failure handling |
| --- | --- | --- |
| Nearest binary32 or binary64, ties to even | `real.to_f32_rounded(floor)` or `real.to_f64_rounded(floor)` | Match `Problem`. A finer floor can resolve uncertainty. Clear an asserted stop before retrying. |
| Finite display approximation | `real.to_f32_lossy()` or `real.to_f64_lossy()` | Handle `None` for overflow or interruption. An unresolved symbolic sign can display as zero. |
| Curve editor control or sample | `hypercurve::finite_display_scalar(&real)` | Propagate the curve error. A stopped symbolic projection preserves the cancellation cause. |

Round directly to the destination width. Narrowing an already rounded
binary64 value can erase a displacement from a binary32 midpoint.
The checked methods accept floors from 0 down to −1,000,000. Stored
ratios need no refinement. Keep the source for exact decisions and
never substitute zero or infinity for a failed export.

## Handle interrupted scalar rounding (2026-12-30)

Match `Problem::Cancelled` when `Real::try_scientific`, `try_decimal`,
`try_fixed_decimal` or `to_f64_rounded` observes a stop. Keep the flag
asserted until return and clear it before retry. Increasing the precision
floor's magnitude cannot clear a stop. Request validation takes precedence,
and stored rationals still round directly. `diagnostic_decimal` prints
`[Cancelled]` for this case. Native formatting traits and `fixed_decimal`
have their own marker rules.

Borrowed `to_f32_lossy` and `to_f64_lossy` decline stopped symbolic
inputs even on a cache hit. Handle `None` without substituting a number.
For a typed binary64 decision, use `to_f64_rounded`. Recompute display
buffers that used tiny intermediate factors. For example, the finite
product `2^1023 * exp(-746)` previously displayed as zero.

## Handle interrupted graphics and shared rows (2026-12-30)

`GraphicsMesh` stores both fixed tables in `triomphe::Arc<MeshRows<_>>`.
Continue borrowing slices for upload. For independent edits use
`triomphe::Arc::make_mut` on the table being changed. Native source
tables retain `std::sync::Arc` and their weak identity keys. To supply
a graphics table, adopt a boxed slice with `MeshRows::from` and check
`triomphe::Arc::try_new` for the owner. Header refusal during export
returns `ValidationError::AllocationFailed { elements: 1 }` through
`AdapterError::Construction`.

Only the four built-in strategies can reuse graphics projections.
Custom adapters execute their own conversions on each request.
A position with an attached stop signal prevents cache insertion even
while the flag is clear. Keep a requested stop asserted until return.
Clear it before retry. `Real::is_aborted()` observes the current flag.

Handle `GpuMeshError::AttributeProjectionCancelled` separately from
a nonfinite attribute. Normal construction retains the triangle index
and `Problem::Cancelled` under `TriangleNormalFailed`. Direct float
adapters report `AdapterError::Hyperreal(Problem::Cancelled)`. The C
status for an observed stop is `RESOURCE_EXHAUSTED` (6).

## Consume mesh rows and checked ABI exports (2026-12-30)

`adapter::GraphicsMesh` now holds `Arc<MeshRows<_>>` for both vertices
and indices. Borrow `&graphics.vertices[..]` and `&graphics.indices[..]`
for upload. Construct shared rows with `hypermesh::MeshRows::share(vec)`.
Handle `AdapterError::Construction(ValidationError::AllocationFailed { .. })`
when importing points or exporting mesh rows.

Rust clients can import the generated functions directly from `csgrs_ffi`.
Remove local declarations that bypassed private family types. C symbols
and descriptor layouts are unchanged. On `RESOURCE_UNAVAILABLE` (11) no
output ownership transfers, even when a late scalar allocation failed.
Branch on status because message storage can itself be unavailable.

Borrowed binary32 and binary64 projections of computable expressions now
use guarded significand rounding. Regenerate display data that depends
on the low bits of these lossy views. Exact sources remain authoritative.
Use `Real::to_f64_rounded` when a proved binary64 rounding is required.

## Inspect PCB projection and envelope failures (2026-12-30)

Handle `GeometryMaterializationError::ProjectionStorage { field, source }`
when sampling routes or projecting cubic board contours. Use the source
to distinguish `ValidationError::CapacityOverflow` from
`AllocationFailed { elements }`. The count includes rows already in
the table. Remove any checks for allocation wording in `RouteOutline`.

In `HyperDrcHandoff::omissions`, inspect `ProfileConstruction` for
courtyard table and union failures as well as rejected polygons.
`InvalidComponentEnvelope` identifies an empty component polygon.
A placement can retain a courtyard failure and still supply a body
envelope. See the [handoff guidance](../crates/hypercircuit/docs/manufacturing-release.md#readiness-evidence).

## Share indexed mesh rows (2026-12-30)

`TriangleMesh` positions and triangles and `BooleanMeshBatch` vertices
now use `Arc<MeshRows<T>>`. Pass vectors directly to the constructors.
For a replacement table use `hypermesh::MeshRows::share(rows)`. An
exact-capacity vector transfers its allocation, a vector with spare
capacity can shrink and a borrowed slice is copied.

Use `&mesh.positions[..]` for slice comparisons and
`Arc::make_mut(&mut mesh.triangles).iter_mut()` for edits. Detaching
either owner invalidates cached facts even if the row address survives.
Rebuild the mesh to establish fresh construction evidence.

## Triangulate profiles and exchange indexed arrays (2026-12-30)

Replace `curve::try_triangulate` with `curve::triangulate`. Keep the
outcome through subsequent operations or require certified decisions.
A flat mesh need not bound a solid. Curved profiles can require sampling.

Pass actual `Float64Array` and `Uint32Array` views to `MeshJs.fromArrays`.
Validate before creating the views, especially if indices can be negative,
fractional or too large. Implicit JavaScript conversion previously changed
some inputs without reporting the loss. Rust callers of the binding now
borrow those JS views. Native callers can use `TriangleMesh` directly.

TypeScript now describes the two `toArrays` records with
`MeshDisplayArrays` and `RegionDisplayArrays`. The Rust mesh export
methods return `Result`. In JavaScript handle a thrown `GeometryError`
for invalid indices, failed reservations or unresolved face directions.
Previously the display path skipped every failed face normal. Proved
degenerate faces still contribute no direction. See the
[binding contract](../bindings/js/WASM.md#indexed-mesh-arrays).

## Project planar profiles and sweep point handles (2026-12-30)

Replace `curve::try_finite_profiles` with `curve::finite_profiles` and
`curve::try_sweep` with `curve::sweep`. Both still take a
`GeometryContext` and return a fallible `GeometryOutcome`. Retain the
receipt through subsequent operations or use `require_certified()`
where only a certified decision is acceptable. Sampling and projection
remain separate sources of geometric loss.

Generated TypeScript clients now have `RegionProfileInput` and
`RegionProfilesResult` in place of untyped profile records. Supply
exactly two finite coordinates per vertex. The old adapter silently
discarded additional ordinates. Decide how to project those points
before import. The JS sweep parameter remains `Point3Js[]`. Direct
Rust callers of the WASM wrapper pass that array as a `JsValue` so
the wrapper can reserve space before taking ownership. See the
[binding guide](../bindings/js/WASM.md#profiles-and-sweep-handles)
for failure categories and consumption on error.

## Keep raster trace counts and certainty (2026-12-30)

Pass a final `GeometryContext` to `curve::from_image`. The returned
`GeometryOutcome<curve::RasterTraceReport>` retains dimensions, selected
pixel count, exposed unit-edge count and closed walk count. Native
admission can simplify or regularize those walks. The
[example](../readme.md#filled-regions-and-open-curves) keeps the receipt
through a bounds query. Use `trace.map(curve::RasterTraceReport::into_region)`
to keep the receipt while dropping counts.

Use `csgrs::Error` in place of `curve::image::RasterTraceError`.
Native failures remain available through `Curve` and `ExactCurve`.
`OpenRasterBoundary` retains the stopping corner. A zero area yields
`DegenerateRasterContour`. Unsupported area and unresolved orientation
use separate diagnostics. A refused tracing table or point owner has
kind `ResourceUnavailable`, distinct from capacity overflow.

## Keep clipping, text and planar field receipts (2026-12-30)

In `csgrs::curve`, use `hilbert_paths`, `hilbert_strings`, `truetype_text`,
`hershey_strings` and `metaballs` with a final `GeometryContext`. Drop
the `_with_context` suffix on earlier policy-taking calls. Pass padding,
text scale, stroke size and isovalue directly as `IntoReal` arguments.
Each success now contains a `GeometryOutcome`.

For certified geometry, pass `GeometryContext::STRICT` and call
`require_certified()?` on the outcome. For an existing region outcome,
use `and_then` as in the [clipping example](../readme.md#filled-regions-and-open-curves)
to keep earlier qualifications even when no paths survive. Choose
`hilbert_paths` for retained trim evidence or `hilbert_strings` for
connected lines with scalar endpoints. In planar metaballs the policy
applies to extraction. Hypersdf still validates and samples strictly.

## Carry native shape receipts into the next operation (2026-12-29)

Choose a final `GeometryContext` for these functions in `csgrs::curve`.

- `rectangle`, `square`, `circle`, `ellipse`, `regular_ngon`, `right_triangle`,
  `rounded_rectangle`, `polygon` and `polygon_points`
- `arrow`, `trapezoid`, `star`, `teardrop`, `egg`, `heart`, `squircle`,
  `pie_slice` and `supershape`

Drop the `_with_context` suffix on earlier policy-taking calls. For a
previously strict call, pass `GeometryContext::STRICT` and use
`curve::square(2, policy)?.require_certified()?` wherever a bare region
is required. To preserve a construction receipt across a chain, follow
the [transform example](../readme.md#filled-regions-and-open-curves).
Scalar arguments accept `IntoReal` directly. Remove ambiguous literal
`.into()` calls. Polygon rows and native points retain their exact types.
The `Csg` session continues to supply the policy and record the outcome.

For the ten [WebAssembly shape constructors](../bindings/js/WASM.md),
append `false` for strict predicates or `true` to allow the 512-bit
terminal. Read the result's `certainty` before calling `intoRegion()`.
A certified polygon gives no error bound against a smooth source.

## Select planar Booleans and scalar construction policy (2026-12-29)

`ScalarCurve<A>` and its real, binary32, binary64 and integer aliases now
take a final `GeometryContext` for every predicate-bearing constructor
and operation. `empty()` and wrapping an existing native region need no
decision. Use the [adapter example](../readme.md#boundary-adapters) to
carry construction, clipping and bounds receipts through a chain.

| Previous scalar call | Replacement |
| --- | --- |
| `square(w)` or `rectangle(w, h)` | `square(w, context)` or `rectangle(w, h, context)` |
| `circle(r, n)` | `circle(r, n, context)` for the inscribed polygon |
| `polygon(rows)` or `polygon_with_context(rows, context)` | `polygon(rows, context)` |
| `a.union(&b)` | `a.boolean(&b, BooleanOp::Union, context)` |
| `a.difference(&b)` | `a.boolean(&b, BooleanOp::Difference, context)` |
| `a.intersection(&b)` | `a.boolean(&b, BooleanOp::Intersection, context)` |
| `a.xor(&b)` | `a.boolean(&b, BooleanOp::Xor, context)` |

Import `csgrs::curve::BooleanOp`. For two native regions use
`curve::boolean(&a, &b, operation, context)`. Both interfaces return a
`GeometryOutcome` on success. Approximate permission alone leaves a proved
answer certified. Even an empty result can depend on qualified topology.
Use `require_certified()` for a consumer that cannot accept that evidence.
A strict request remains strict inside a provisional or preview scope.

The JavaScript Boolean names and policy flag are unchanged. The C ABI
retains its signatures and requires certified strict region operations.
A pending polygon table or profile array reservation can fail with
`CSGRS_STATUS_RESOURCE_UNAVAILABLE`. A failed call leaves the output
slot untouched. A null profile destination fails before projection.

## Carry receipts through planar transforms and bounds (2026-12-29)

Use one entry point per operation. Remove the `_with_context` suffix
from calls that already pass a context. For calls that previously
selected strict predicates implicitly, pass `GeometryContext::STRICT`
as the last argument.

| Rust surface | Names | Successful value inside `GeometryOutcome` |
| --- | --- | --- |
| `curve` | `transformed`, `translated`, `rotated`, `scaled` | `CurveRegion2` |
| `curve` | `bounding_box` | `Option<Aabb>` |
| `ScalarCurve` | `transform`, `translate`, `rotate`, `scale` | `ScalarCurve` |
| `ScalarCurve` | `bounding_box` | Optional bounds in the selected scalar family |

Pass numbers directly for native translation, rotation and scaling.
Finite floats retain their binary values. A scalar adapter still
validates the third component, even when a Z scale has no effect.

Keep the outcome through dependent steps using
[`and_then`](../readme.md). For a certified-only consumer, call
`require_certified()?` on the combined outcome. It rejects actual
terminal consumption with `ValidationError::ApproximateOutcome`
(category `Undecided`). It accepts certified results under either
policy. This check cannot reconstruct a receipt already discarded
or certify the fidelity of a rounded export. Native C transform and
bounds calls and fabrication profile scaling require a certified
receipt before publication.

For [JavaScript regions](../bindings/js/WASM.md), use `transform`,
`translate`, `rotate`, `scale` and `boundingBox` with the policy flag
last. Replace `CurveBooleanResultJs` annotations with
`CurveRegionResultJs` for all region-producing outcomes, including
Booleans. Read certainty before `intoRegion()`. The mesh API is unchanged.

A denied loop, fragment or source table now returns a typed
transformation blocker. Affine cubic and rational quadratic control
storage failures retain the support family. Retry from the original
region after storage is available.

## Classify planar points with a receipt (2026-12-29)

Replace both `curve::contains_xy` and `curve::contains_xy_with_context`
with `curve::classify_xy(&region, x, y, context)?`. Pass
`GeometryContext::STRICT` for the former three-argument call.
Both coordinates accept `IntoReal`. Pass ordinary numbers directly,
or pass a `Real` to keep a rational or symbolic expression.

Match the outcome's `value` using `curve::RegionPointLocation`.

| Previous success | New location |
| --- | --- |
| `Some(true)` | `Inside` |
| `Some(false)` | `Outside` |
| `None` | `Boundary` |

Keep `certainty` even for a boundary or an empty region. Use
`GeometryOutcome::and_then` to combine it with the construction receipt.
Undecided predicates still return a validation error in Rust. A refused
coordinate owner now yields `ResourceUnavailable` and permits retry.

Replace both JavaScript methods `containsXY` and `containsXYWithContext`
with `region.classifyXY(x, y, approximate512)`. Pass `false` for strict
queries. Read [the status](../bindings/js/WASM.md) before the value and
free the returned object. A strict undecided predicate now gives
`Uncertain` with a reason and no receipt. A completed `Boundary` carries
certainty. Resource failures and unsupported queries throw `GeometryError`.
Rust code constructing `GeometryBoolResultJs` now passes an outcome
containing a region location or a mesh containment Boolean.

The earlier A02 review found a one-to-one mapping for completed
locations. The old short forms dropped certainty, and the separate
JavaScript implementation treated every blocker as uncertainty.
Both bindings now use the same native classification and failure categories.

## Account for weighted tangent proofs (2026-12-29)

When inspecting dispatch traces, count the exact direction proof
before attributing a tangent query to metric normalization.

| Operation | Path | Decision |
| --- | --- | --- |
| `algebraic-chord-tangent-relation` | `unscaled-rational-cross` | Includes a cardinal partner |
| `algebraic-chord-tangent-relation` | `unscaled-rational-cross-dot` | Dot product or weighted turn and projection |
| `algebraic-chord-tangent-linear-form` | `unscaled-rational-projection` | Projection onto two supplied coefficients |
| `algebraic-chord-tangent-linear-form` | `unscaled-rational-vector-cross` | Chord crossed with a vector |
| `algebraic-chord-tangent-linear-form` | `unscaled-rational-anchor-cross-dot` | Vector first in a weighted relation |

For `AffineDet2ExactWordFilter::direction_cross_dot_sign`, supply
weights in cross, dot order. For `direction_linear_form_sign`,
supply coefficients in x, y order. Both return the exact sign,
including zero. Keep the fallback on `None`. Changing the operand
order reverses the cross term alone. Neither result establishes
a metric length or finite segment intersection.

## Trace rational line decisions directly (2026-12-29)

Trace consumers can now observe `line-endpoint-admission` with
`distinct-rational` when coordinate comparisons establish distinct
endpoints. A retained oblique direction can decide crossing and side
without computing a unit vector. Count `unscaled-rational-cross` and
`unscaled-rational-side` on the corresponding chord predicates.
A metric query can now incur the first normalization cost.

`AffineDet2ExactWordFilter::direction_cross_sign` compares directed
displacements. A zero result includes a zero displacement. Callers
must check nondegeneracy separately and retain an exact fallback
when checked arithmetic returns `None`. The native point and chord
formats are unchanged.

## Choose transient rational storage (2026-12-29)

Replace `Rational::with_transient_arithmetic(f)` with
`TransientArithmetic::ReuseOnly.run(f)` and import `TransientArithmetic`
from `hyperreal`. This preserves the cancellation, report and spline
callers’ rule that temporary work leaves empty pool slots untouched.

For directed differences that may initialize fixed integer slots, use
`TransientArithmetic::InternIntegers.run(f)`. Chord side tests use this
mode for nonzero rational coordinate bounds. It can publish signed
integers of magnitude 2 through 64. Reuse-only scopes take precedence
when nested in either order. Both modes are thread-local, and either
can still require private storage. The scalar wire format is unchanged.

## Unit directions can retain just the radical certificate (2026-12-29)

For two Cartesian components that share a Euclidean length, use
`let (u, v) = Real::normalize2(&x, &y)?;`. The general offset and
retained line tangent paths now do this. Keep the existing geometric
checks for direction, selected support and traversal. A zero vector
has no direction.

A scalar such as √2/2 can have a scale and named basis with an empty
optional graph. Cloning such a radical preserves the empty field.
Code that needs an enclosure should handle a cache miss and request
`certified_rational_interval`. An unavailable enclosure remains
inconclusive. A graph attached for cancellation stays attached on clones.

The scalar schema is unchanged. Regenerate byte fixtures that included
a materialized graph for these components. Compare exact values and
source definitions separately from byte stability. Native SVG stores
the supporting lines for their intersection and reconstructs the
tangents during replay.

## Reading parallel image maps can fail (2026-12-29)

Change `let maps = receipt.image_transforms();` to
`let maps = receipt.image_transforms()?;` in functions that return
`ExactCurveResult`. Keep the receipt alive while borrowing the maps.
They still run from the construction frame to the current frame.
A successful empty list means the history needs no image maps.
A refused list returns an `Evaluation` blocker with the current family
and `StorageUnavailable`. Retry on the same receipt.

The shared path definition, source selections, per-span receipts and
retained edits now report storage refusal through their enclosing
operations. A failed split yields neither child. A failed native
replay can be retried with the same bytes. The wire format is unchanged.
Line offsets and mapped line endpoints and supports also propagate
point allocation failures. Scalar arithmetic can still allocate
infallibly, including when validating the length of a trimmed line.

## Native curves retain their chart fallibly (2026-12-29)

Replace `Curve2::new(geometry)`, `Curve2::from(span)` and implicit
`.into()` conversions to `Curve2` with `Curve2::try_from(value)?` or
`.try_into()?`. This applies to lines, arcs, directed wire segments,
Bézier spans, splines and the corresponding native geometry enums.
The error is `CurveError::StorageUnavailable` if either the original
parameter chart or the shared curve cannot be allocated. Keep a clone
of the input if you need to retry. Wrapping a native geometry starts
a fresh chart. Use `NativeBezierFragment2::into_curve()?` to retain a
decomposed span’s existing parameter lineage.

```rust
use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2};

let p = Point2::from_values;
let lines = [LineSeg2::try_new(p(0, 0), p(2, 0))?,
             LineSeg2::try_new(p(2, 0), p(2, 3))?];
let curves = lines.into_iter().map(Curve2::try_from).collect::<Result<Vec<_>, _>>()?;
let path = CurvePath2::try_new(curves)?;
assert_eq!(path.curves()[1].end().coordinates(), Some(&p(2, 3)));
# Ok::<(), Box<dyn std::error::Error>>(())
```

The four spline constructors on `Curve2` continue to return
`ExactCurveResult`. A refused owner blocks construction with the
spline family and `UncertaintyReason::StorageUnavailable`. Scalar
arithmetic and unrelated buffers still have separate allocation limits.

## Fallible analytic parallel construction (2026-12-29)

Use `BezierParallel2::from_source(source, distance)?` to retain a
signed left-normal offset. The function now returns
`CurveResult<BezierParallel2>`. If storage for either the shared
source or signed offset is refused, the error is
`CurveError::StorageUnavailable`. Clone a source you need to keep
before passing it by value. Existing `parallel_left` and
`parallel_right` methods propagate the same failure.

```rust
use hypercurve::{BezierParallel2, BezierParallelSource2, CubicBezier2, Point2, Real};

let p = Point2::from_values;
let cubic = CubicBezier2::new(p(0, 0), p(1, 2), p(3, 2), p(4, 0));
let source = BezierParallelSource2::Cubic(cubic);
let parallel = BezierParallel2::from_source(source.clone(), Real::one())?;
assert_eq!(parallel.source(), &source);
let reverse = parallel.reversed()?;
assert_eq!(reverse.distance(), &-Real::one());
let half = (Real::one() / Real::from(2))?;
let y = (Real::from(5) / Real::from(2))?;
assert_eq!(reverse.point_at(&half)?, Point2::new(Real::from(2), y));
# Ok::<(), Box<dyn std::error::Error>>(())
```

Construction records the definition. Evaluation at any finite affine
parameter checks the denominator and any required normal. Other scalar
and proof allocations can still abort on refusal.

## Fallible reversal, line evaluation and native spans (2026-12-29)

Propagate the result of these Hypercurve operations before using the
geometry. A failed allocation leaves the source usable for retry.

| Call | Return type | What the caller receives |
| --- | --- | --- |
| `line.point_at(t)` on `LineSeg2` | `CurveResult<Point2>` | The affine point, including extrapolation outside `[0, 1]`. The point owner can fail to allocate. |
| `bezier.reversed()` on `RationalBezier2` | `ExactCurveResult<RationalBezier2>` | Reversed homogeneous controls and the original source relation at `1 − t`. Refusal of either row or the span owner blocks reversal. |
| `parallel.reversed()` on `BezierParallel2` | `CurveResult<BezierParallel2>` | The reversed source with negated signed distance. Errors from reversing controls or retained line evidence propagate. |
| `span.into_curve()` on `NativeBezierFragment2` | `ExactCurveResult<Curve2>` | A unit-domain curve with the original parameter lineage. A refused curve owner blocks construction. Clone a borrowed span before consuming it. |

`LineSeg2::reversed` still swaps traversal directly. For a bounded
query, `Segment2::point_at` checks the unit interval. A zero interior
weight needs no affine projection during rational reversal.

```rust
use hypercurve::{Curve2, LineSeg2, Point2, RationalBezier2, Real};

let line = LineSeg2::try_new(Point2::from_values(0, 1), Point2::from_values(4, 1))?;
let half = (Real::one() / Real::from(2))?;
let midpoint = line.point_at(half.clone())?;
let curve = RationalBezier2::try_new(
    vec![line.start().clone(), midpoint.clone(), line.end().clone()],
    vec![Real::one(); 3],
)?;
let reversed = curve.reversed()?;
assert_eq!(reversed.start(), line.end());
let native = Curve2::try_from(reversed)?;
let span = native.native_bezier_fragments()?[0].clone().into_curve()?;
assert_eq!(span.point_at(&half.into())?.coordinates(), Some(&midpoint));
# Ok::<(), Box<dyn std::error::Error>>(())
```

These changes cover the indicated storage requests. Some scalar
arithmetic still uses infallible allocation. See [analytic parallel construction](#fallible-analytic-parallel-construction-2026-12-29)
for the shared parallel records.

## Affine control points and Bernstein weights (2026-12-29)

`RationalBezier2::affine_control_points()` and
`NurbsCurve2::affine_control_points()` now return
`ExactCurveResult<Option<&[Point2]>>`. Propagate the result with
`?` before matching the optional view. A proved zero weight prevents
projection of the complete row. It says nothing by itself about
whether the curve has a pole. An undecided projection, exhausted
work budget or refused allocation returns an error with the curve
family and reason. A later query can retry the projection.

`RationalBezier2::weights()` follows the [NURBS iterator contract](#nurbs-weight-iteration-2026-12-29).
Use `curve.weights()` directly in loops. To index a single weight,
use `curve.homogeneous_controls()[i].weight()`. The specialized
`RationalQuadraticBezier2` still returns its fixed array.

This quadratic has denominator `(1 − t)² + t²`, which is positive
on the unit interval. Its middle control has no affine image.

```rust
use hypercurve::{ExactCurveResult, HomogeneousControl2, Point2, RationalBezier2, Real};

fn check() -> ExactCurveResult<()> {
    let curve = RationalBezier2::from_homogeneous_controls(
        [(0, 0, 1), (1, 2, 0), (2, 0, 1)]
            .map(|(x, y, w)| HomogeneousControl2::new(x.into(), y.into(), w.into()))
            .to_vec(),
    )?;
    assert!(curve.weights().eq(&[1, 0, 1].map(Real::from)));
    assert!(curve.affine_control_points()?.is_none());
    let half = (Real::one() / Real::from(2)).unwrap();
    assert_eq!(curve.point_at(&half)?, Point2::from_values(2, 2));
    Ok(())
}
check().unwrap();
```

## NURBS weight iteration (2026-12-29)

`NurbsCurve2::weights()` now borrows weights directly from the
homogeneous controls. The iterator has an exact length, supports
reverse traversal and can be cloned. It preserves zero and negative
weights without projecting the controls or allocating a second row.
This applies to authored curves and to results of knot edits,
clamping, degree elevation and transformations.

Use `curve.weights()` in place of `curve.weights().iter()`. For indexed
access use `curve.homogeneous_controls()[i].weight()`. Use the following
pattern when a consumer needs a separate owned row.

```rust
use hypercurve::{NurbsCurve2, Real};
use std::collections::TryReserveError;

fn copy_weights(curve: &NurbsCurve2) -> Result<Vec<Real>, TryReserveError> {
    let mut row = Vec::new();
    let weights = curve.weights();
    row.try_reserve_exact(weights.len())?;
    row.extend(weights.cloned());
    Ok(row)
}
```

The stored control order and the native interchange representation
are unchanged. When reversing a spatial lift, reverse the weight row
along with the control points.

## Retained boundary and point views (2026-12-29)

`CurveRegionBoundaryLoop2::curves()` now returns
`ExactCurveResult<&[Curve2]>`. Propagate the result before iterating.
The first successful call caches the complete ordered slice. Access to
an existing `CurvePath2` still borrows its stored curves directly.

`CurveParameter2::point_ordered_line_definition()` now returns
`ExactCurveResult<Option<(Curve2, CurvePoint2)>>`. Use
`is_algebraic_chord()` when only the parameter kind matters. When
replaying the chart, handle the error before inspecting the option.

```rust
use hypercurve::{CurveParameter2, CurveRegionBoundaryLoop2, ExactCurveResult};

fn inspect(
    boundary: &CurveRegionBoundaryLoop2,
    parameter: &CurveParameter2,
) -> ExactCurveResult<usize> {
    let curves = boundary.curves()?;
    let Some((line, _point)) = parameter.point_ordered_line_definition()? else {
        return Ok(0);
    };
    Ok(curves.iter().filter(|curve| *curve == &line).count())
}
```

The example counts structurally equal directed curves. A missing
point-ordered definition contributes zero. A storage refusal blocks the
query and can be retried on the original input. Line construction,
analytic parallel construction and reversal also report a blocker if
they cannot reserve the retained carrier or its endpoint references.
Coordinates of lazy endpoints remain unevaluated during construction.

## Quadratic line promotion and subdivision (2026-12-29)

`QuadraticBezier2::from_line_segment` and
`QuadraticBezier2::split_at_exact` now return `CurveResult`.
Propagate both failures before publishing the result.

```rust
use hypercurve::{CurveResult, LineSeg2, QuadraticBezier2, Real};

fn split_line(
    line: LineSeg2,
    parameter: Real,
) -> CurveResult<(QuadraticBezier2, QuadraticBezier2)> {
    let elevated = QuadraticBezier2::from_line_segment(line)?;
    elevated.split_at_exact(parameter)
}
```

Promotion stores the affine parameterization and any offset history.
Subdivision can need a shared support, a line record for each
noncollapsed child and storage for the incident tangent witnesses.
If storage is refused, handle `CurveError::StorageUnavailable` and
retry on the original input. Rebuilding from controls alone loses
construction evidence. A split at zero or one still gives a point
child and the original line image. Exterior parameters still
extrapolate. For an ordered restriction inside the unit interval,
use `subcurve_between_exact`.

## Directed arc bulges (2026-12-29)

`CircularArc2::bulge()` returns `Option<SignedRealRef<'_>>`.
Reversal and reflection change the sign of the view. A concentric
offset that preserves the sweep keeps its sign. For example, compare
`reversed.bulge() == arc.bulge().map(|b| -b)` for structural equality.
A mismatch can leave mathematical equality undecided.

Use `arc.bulge().map(|b| b.value())` for the directed coefficient.
The result borrows a direct value and owns a materialized inverse.
Use `b.value().into_owned()` when a caller needs a `Real`.
Materialization can allocate. Use `b.source()` only for the underlying
definition, whose sign can differ. Native replay writes the directed
value and reads it back as a direct coefficient. The wire format is
unchanged. `BulgeVertex2::bulge()` still borrows its authored `Real`.

`Real::exact_set_facts` and `RealExactSetFacts::from_reals` accept
iterators of borrowed scalars or signed views. For an empty iterator
with no other type context, specify the item type as in
`Real::exact_set_facts(std::iter::empty::<&Real>())`.

## Native reversal and affine line evidence (2026-12-29)

Handle the `CurveResult` from `CircularArc2::reversed`,
`Segment2::reversed` and `QuadraticBezier2::transform_affine`.
Propagate failure before publishing the surrounding chain. For
example, use `let reversed = arc.reversed()?;` in a function that
returns `CurveResult`. A reversed arc needs its own directed facts.
A transformed quadratic with retained line evidence needs storage
for the transported proof. A refused owner returns
`CurveError::StorageUnavailable`. A singular affine image that
provably collapses to a point still has valid Bernstein controls.

`LineSeg2::reversed` returns a line directly. Its traversal changes
without rebuilding the original parallel construction. The first
offset, including zero, can fail to store its chord or displacement.
Retry the same inputs after addressing the storage limit.

## Exact similarity admission (2026-12-29)

Handle `CurveError::UncertainSimilarityTransform { reason }` in
exhaustive matches. A strict sign test can remain undecided even
for a valid similarity. Keep the exact coefficients for another
proof. If the shared work scope stopped, address that limit or
cancellation before retrying. Neither case authorizes a rounded
replacement or a conclusion that the matrix changes angles.

`Similarity2::try_from_real_affine` still returns
`InvalidSimilarityTransform` for a proved unequal column length,
nonzero column dot product or zero determinant. The finite adapter
also uses that error for invalid inputs or failed tolerance checks.
Exact operations carry the new uncertainty as a blocker. The
modeling layer reports `Undecided` for a missing sign proof and
`ResourceExhausted` for a shared work denial.

## Exact control nets and construction receipts (2026-12-29)

Supply a `GeometryContext` as the last argument to each exact
constructor. Drop the display count and use the same name for
both policies. Read `.certainty` before consuming `.value`.

| Previous call | Current call |
| --- | --- |
| `bezier_path(net, samples)` | `bezier_path(net, GeometryContext::STRICT)` |
| `bezier_region(net, samples)` | `bezier_region(net, GeometryContext::STRICT)` |
| `bspline_path(net, degree, samples)` | `bspline_path(net, degree, GeometryContext::STRICT)` |

For the former `_with_context` forms, keep the original context,
remove the suffix and omit the count. The count only affected input
validation. If a caller needs a sampled path, pass its own
`FiniteProjectionOptions` to `CurvePath2::project_to_finite_polyline`
after construction. No fixed number of display segments is implied.

Control, knot and unit-weight reservations report the requested
element count on allocation failure. A refused native point or path
keeps its kernel cause. Use `ValidationErrorKind::ResourceUnavailable`
for a storage refusal. Invalid controls, unresolved closure and a
successfully regularized empty region remain distinct.

## Single-digit storage and dispatch traces (2026-12-29)

Resolve Hyperreal with `num-bigint` 0.4.8 or later in the 0.4 series.
The repository locks 0.4.8. Downstream trace readers should recognize
`backend-burnikel-ziegler` for large normalized divisions. Count
`backend-divide-and-conquer` from 32 native limbs for each displayed
decimal magnitude. The [algorithm ledger](../crates/hyperreal/ALGORITHM_PARITY.md)
explains both cutoffs.

Use `reduce_backend_burnikel_ziegler_cold` and
`exact_remainder_burnikel_ziegler` for the two large division cases
in `scalar_micro`. Select `radix_format_large_integer` for the
32-limb crossover and `radix_format_64_limbs` for the wider input.
Historical measurements retain their original backend names.

## Fallible bivariate composition (2026-12-29)

Use `bivariate_compose(&equation, &x, &y)?` in callers that can
propagate `std::collections::TryReserveError`. Otherwise handle that
error before using the polynomial. The solver now checks reservations
for the constants, products and sums in both Horner loops. This
does not bound allocations inside scalar arithmetic.

Hypercurve maps a refused coefficient grid to `StorageUnavailable`.
A failed projection cannot justify a geometric decision or a retry
through another angular chart. Retry the operation once storage is
available. Successful substitutions keep the original variable order
and zero padding.

Recompute cached certainty for projections through displaced chords
and points derived from selected circle contacts. Include comparisons
where field alignment moved a constant away from a qualified chord
intersection. Even a zero projection can depend on the original
selection. A forced strict pass must decline that evidence. Keep
the resulting qualification when using the comparison in another
operation. Retry an interrupted pullback or alignment in a fresh
work scope, including when both operands share a source.

## Winding of long circular arcs (2026-12-29)

Recompute saved membership decisions that used major circular arcs.
For example, the counterclockwise arc from (3,4) to (4,3) about
the origin, closed by a straight chord, contains (4,−2). Winding
could report zero there. Splitting the arc at the antipode (−3,−4)
keeps both crossings within the half-turn limit of the ray test.

The public signatures are unchanged. If chart storage is refused,
check for `StorageUnavailable` on the classification blocker.
This failure previously appeared as `Ordering`. A contour batch
keeps the error in the affected point's slot. Retry when resources
are available.

## Contour and region point batches (2026-12-29)

Use `let results = contour.classify_points(&points)?;` before iterating.
The outer `ExactCurveResult` now carries connection errors, failed index
preparation, refused output storage and shared work exhaustion. Even
an empty slice checks the contour and work scope. On success each
input has one `ExactCurveResult<ContourPointLocation>` in input order.
Handle these individually to keep later decisions when a single point's
boundary lookup fails.

`CurveRegion2::classify_points` still returns
`ExactCurveResult<Vec<RegionPointLocation>>`. The whole batch must
succeed. A resource failure takes precedence over an earlier undecided
predicate. Retry a refused batch on the same geometry once resources
are available.

## Structural facts for native paths (2026-12-29)

Use `let facts = path.structural_facts()?;` for a `CurveString2` or
`Contour2`. Both methods now return `ExactCurveResult<CurveStringFacts>`.
`CurveRegion2::structural_facts` keeps its result type. All three report
storage or work refusal as a blocker on `CurveOperation2::Classification`.
Check the reason before retrying with more resources.

An undecided geometric bound can still leave a successful summary
without a complete box. A string or contour counts every available
segment box, including those after a missing one. Use the exact query
on the original geometry to decide containment. The summary alone
cannot establish that a point is outside or that the region is empty.

## Selected-field certificates and residues (2026-12-29)

Use `AlgebraicField::from_value(&saved)?` to reopen a certified
value and `field.constant(scalar)?` to embed a scalar. Both now
return `Result<_, AlgebraicFieldError>`. Reopening shares the
original source and copies the working root, including any refined
isolator and shorter modulus. It starts with empty caches. A
constant needs one numerator entry and no stored denominator.

Propagate `AlgebraicFieldError::StorageUnavailable` when a root,
residue or cache row cannot be reserved. A caller can retry from
the saved value. Treat storage refusal as a failed calculation
even if an alternative chart could be tried for an undecided
predicate. Scalar internals and reference-counted ownership
blocks have separate allocation requirements.

## Ordered-field coefficient ownership (2026-12-29)

Implement `copy_coefficient(&mut self, value: &C) -> Result<C, Self::Error>`
on every `hypersolve::OrderedFieldPolynomialContext<C>`. Move the
method from `ResultantField<C>` if present and replace that bound
with `OrderedFieldPolynomialContext<C>`. The separate resultant
trait has been removed. The resultant entry points still require
`C: Clone`. Ordered-field root isolation, division, GCD, sign
and root-count queries no longer require that bound.

Share immutable handles or reserve all owned rows fallibly.
Preserve the exact selection, scaling and denominator guards.
Copying consumes no arithmetic operation. Forward the original
failure through wrapped fields. A copy failure stops the proof
even if earlier intervals were already isolated.

## Ordered-field resultant storage (2026-12-29)

For custom fields passed to `ordered_field_resultant_bivariate`,
`resultant_bivariate_ordered_field` or
`resultant_bivariate_perturbation_ordered_field`, implement
`hypersolve::ordered_field_resultant::ResultantField<C>` on the
existing `OrderedFieldPolynomialContext<C>`. Use that bound on
generic callers. The coefficient type still needs `Clone`.
The supplied selected polynomial and recursive quadratic contexts
already implement the new trait.

Implement `copy_coefficient` as a storage operation. Retain the
same value, dependencies and guards. Share immutable handles
directly. For owned buffers, check every reservation and return
the original field error on refusal. Re-evaluating the coefficient
or scaling by one would change the arithmetic trace and budget.
The solver reports its own failed reservations as
`StorageUnavailable`. A failed field copy follows the existing
`Context` or bounded `Coefficient` error path. Neither case
returns a partial polynomial.

## Recursive quadratic projection (2026-12-29)

Pass a borrowed slice of ascending coefficients to
`hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_projection`.
Keep the row for a retry or for checking the selected positive sheet.
The returned tensor can contain conjugate roots. Check candidates against the original
equation and its domain before selecting a contact.

The following Hypersolve operations now return
`Result<T, UncertaintyReason>`.

- `RecursiveQuadraticField` methods `constant`, `lift`, `embed_value`,
  `rebased_to_equivalent_base` and `extension_embeddings_to_equivalent_tower`.
- `RecursiveQuadraticValue` methods `rebased_to_equivalent_base`, `add`,
  `subtract`, `scale`, `multiply`, `extension_cross_term` and `square`.
- `recursive_quadratic_rational_value` and the `recursive_quadratic_polynomial_`
  functions ending in `combine`, `scale`, `multiply` and `projection`.
- `evaluate_bivariate_homogeneous_polynomial` and
  `compose_bivariate_homogeneous_polynomial`.

Use `?` to propagate the reason or `Classification::from` at a decision
boundary. For an optional field image, `optional_recursive_image` lets
`Unsupported` decline when work remains available. Preserve a stopped
scope, refused storage or an unresolved reduction. A failed attempt
cannot establish disjointness or authorize an approximate result.

## Tensor lifts and radical arithmetic (2026-12-29)

In `hypersolve`, propagate `Result<T, UncertaintyReason>` with `?` or
convert it directly with `Classification::from` when returning a decision.
This applies to the following operations.

- `TrivariatePolynomial` axis lifts, `from_coefficients`, `ab_ac_determinant`,
  sums, differences, scaling, products and their weighted or signed batches,
  plus `trivariate_arithmetic::trivariate_from_bivariate_axes`.
- `radical_expression::ExactPolynomialRing` arithmetic and `zero_like`,
  the fallible constructors, arithmetic and norms on `SquareRootExpression`
  and `TwoSquareRootExpression`, and reduction with a free output axis.
  Storage-only `checked_copy` still returns `Option`. For typed generic
  arithmetic on dense tensors use the trait, for example
  `ExactPolynomialRing::multiply(&left, &right)`. The inherent dense
  operations still return `Option`.
- `tensor_support::dense_reduce_selected_root_relations`. Supply one axis
  per defining equation followed by the free variable. Even with no
  sources, check the result before using the output.

Use `from_axis_polynomial_or_zero` when empty coefficients denote zero.
The nonempty lift rejects that input. Invalid axes, mismatched operand
ranks and empty arithmetic batches give `Unsupported`. Propagate
`StorageUnavailable` for refused buffers or overflowing grids and
`BudgetExhausted` for stopped work. Neither authorizes another projection
or a conclusion about the presence of roots. Replay norm candidates on
the original selected sheets.

## Trivariate reductions and binary images (2026-12-29)

In `hypersolve::trivariate_arithmetic`, propagate the error from
`trivariate_substitute_sum_axis` and `trivariate_substitute_product_axis`
before testing whether a substitution applies. Both now return
`Result<Option<BivariatePolynomial>, PolynomialProofError>`.
Only a missing extent or invalid axis permutation gives `Ok(None)`.
A failed reservation or stopped work ends the proof.

`trivariate_reduce_axis_mod_defining` returns
`Result<TrivariatePolynomial, UncertaintyReason>`. Call it when
a stored power reaches the degree of the defining equation. To
retain a lower-degree input, skip that axis before moving the tensor.
An axis with nothing to eliminate, invalid axes, missing extents
and equations of degree below one give `Unsupported`. A zero
leading coefficient gives `Boundary`. An unresolved divisor gives
`RealSign`. Propagate `StorageUnavailable` and `BudgetExhausted`
without trying a different projection.

In `hypersolve::exact_factor`, `bivariate_linear_root_resultant`
and `bivariate_quadratic_constraint_resultant` now return
`Result<Option<T>, PolynomialProofError>`. The linear formula
requires at least two defining entries. The quadratic formula
requires exactly three and at most three input rows. Only these
shape checks may give `Ok(None)`. A successfully computed zero
still requires replay on the selected roots.

## Tuple remainders and trivariate grids (2026-12-28)

`TrivariatePolynomial::to_dense_polynomial` and
`hypersolve::tensor_support::dense_reduce_selected_tuple_relations`
return `Result<DenseTensorPolynomial, UncertaintyReason>`. Propagate
the reason with `?` or return `Classification::Uncertain(reason)`.
For a three-source tuple, keep both operations fallible.

```rust
let grid = polynomial.to_dense_polynomial()?;
let remainder = dense_reduce_selected_tuple_relations(grid, &sources)?;
```

A missing axis or wrong rank gives `Unsupported`. A refused shape,
coefficient buffer or division row gives `StorageUnavailable`.
A tuple reduction also preserves an unresolved leading sign and
reports stopped work even when every axis is already reduced.
A nonzero remainder may still vanish on the selected tuple.
The separate output-relation function keeps its last axis free.

## Recursive coefficient transport (2026-12-28)

`RecursiveQuadraticRebase::value` and the foreign base embedding's
`base_polynomial`, `base_expression` and `value` methods now return
`Result<RecursiveQuadraticValue, UncertaintyReason>`. Propagate the
reason with `?` when an image is required. For a candidate embedding,
`optional_recursive_image` turns `Unsupported` into decided absence.
For example, a shallower tower may lack a required generator. A failed
strict reduction, allocation refusal or stopped work scope must reach
the caller before trying another candidate.

Match `SelectedPolynomialArithmeticError::Uncertain(reason)` on
polynomial joins and field arithmetic. The former `StorageUnavailable`
case now carries `UncertaintyReason::StorageUnavailable`. Preserve
`BudgetExhausted` and undecided predicates separately. Conversion into
`SelectedPolynomialError` transports the reason to the classification
path. `ConstructionUnavailable` still denotes a missing arithmetic image.

## Dense interval results (2026-12-28)

Choose the enclosure by the tensor shape. For one axis per source use
`dense_polynomial_interval` in place of `dense_polynomial_value_interval`.
With a trailing unit output axis use `dense_image_interval` in place of
`dense_tensor_interval`. Both take `DenseIntervalOptions` as their last
argument, as do `dense_positive_square_root_interval` and
`dense_two_positive_square_root_interval`. Set the fields for outward
rounding and scalar witnesses in place of the former precision and
witness variants. The default keeps unrounded coefficients and uses
each source’s own selection.

These queries, `represented_tensor_nested_interval` and
`dense_substitute_affinely_related_sources` return a `Result`.
Propagate `StorageUnavailable` and `BudgetExhausted` before any fallback.
A failed strict source proof can give `Predicate`. A malformed shape,
conflicting witness or unavailable enclosure gives `Unsupported`.
A recursive field still declines invalid inputs with `Decided(None)`
and now preserves unresolved source replay as predicate uncertainty.

```rust
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootRepresentation as Root, DenseIntervalOptions, DenseTensorPolynomial,
    classification::UncertaintyReason, dense_image_interval, dense_polynomial_interval,
};

let sources = [Root::from_exact_value(&Real::from(2)).unwrap()];
let x = DenseTensorPolynomial::try_new(vec![2], vec![Real::zero(), Real::one()]).unwrap();
let options = DenseIntervalOptions {
    coefficient_precision: Some(-64),
    ..Default::default()
};
let bounds = dense_polynomial_interval(&x, &sources, options).unwrap();
assert_eq!((bounds.lower, bounds.upper), (Real::from(2), Real::from(2)));
assert_eq!(
    dense_image_interval(&x, &sources, options),
    Err(UncertaintyReason::Unsupported)
);
```

## Reading tensor image failures (2026-12-28)

Check the status before using an image or its elimination count.
`represent_algebraic_tensor_image` and
`project_selected_tensor_fiber_via_tagged_norm` now return `Undecided`
when strict replay cannot settle a source equation. A missing admission
or a disproved point still gives `InvalidSourceEvidence` for an image
and `InvalidEvidence` for a projection. Interval-only sources still
require an upstream isolation proof.

Dense value queries return `UncertaintyReason::Predicate` for an
unresolved source and `StorageUnavailable` for a refused equation or
enclosure buffer. Hypercurve preserves predicate uncertainty on tagged
projection. A cancelled image attempt reports `BudgetExhausted` and
withholds the result even when the substitutions already finished.
Retry from the original inputs in a fresh scope.

```rust
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootRepresentation as Root, AlgebraicTensorImageStatus as Status,
    DenseTensorPolynomial, represent_algebraic_tensor_image as image,
};

let relation = DenseTensorPolynomial::try_new(
    vec![2, 2], [0, 1, -1, 0].map(Real::from).to_vec(),
).unwrap(); // y − x
let source = Root::from_exact_value(&Real::from(2)).unwrap();
let mut stale = source.clone();
stale.polynomial_coefficients = vec![Real::zero(), Real::one()];
let rejected = image(&relation, &[stale], &source.interval);
assert_eq!(rejected.status, Status::InvalidSourceEvidence);
assert!(rejected.representation.is_none());

let result = image(&relation, std::slice::from_ref(&source), &source.interval);
assert_eq!(result.status, Status::Transformed);
let root = result.representation.unwrap();
assert!(root.has_valid_local_evidence());
assert_eq!(root.exact_point_witness(), Some(&Real::from(2)));
```

## Reading sampled tensor norms (2026-12-28)

Match `TensorConstraintResultantStatus` before consuming the tensor.
An unresolved trailing coefficient during interpolation now reports
`UndecidedCoefficient`. Reserve `InterpolationDivisionFailed` for a failed
division. A refused workspace reports `AllocationFailed` and may have no
message. Check `resultant_error` for a nested determinant failure. A denied
work scope, including cancellation, reports `BudgetExhausted`. Retry from
the original operands after resolving the cause. No partial grid is usable.

For `project_selected_tensor_fiber_via_tagged_norm`, handle
`AlgebraicFiberProjectionStatus::StorageUnavailable` when either
square or their sum cannot fit in memory. Increasing predicate
precision cannot resolve a refused buffer. A coefficient growth
limit still gives `BudgetExhausted`.

Eliminating x = 2 from t + (x − 2)u leaves t. The u axis stays in place
with extent one, so a second elimination can still use the original order
of the remaining axes.

```rust
use hyperreal::Real;
use hypersolve::{
    DenseTensorPolynomial as Tensor, TensorConstraintResultantStatus as Status,
    resultant_tensor_polynomial_univariate_constraint as eliminate,
};

let source = Tensor::try_new(
    vec![2, 2, 2],
    [0, -2, 0, 1, 1, 0, 0, 0].map(Real::from).to_vec(),
).unwrap();
let first = eliminate(&source, &[-2, 1].map(Real::from), 1, -64);
assert_eq!(first.status, Status::Constructed);
let t = first.resultant.unwrap();
assert_eq!(t.dimensions(), &[2, 1]);
let second = eliminate(&t, &[-3, 1].map(Real::from), 0, -64);
assert_eq!(second.status, Status::Constructed);
assert_eq!(second.resultant.unwrap().coefficients(), &[Real::from(3)]);
```

## Reading scheduled resultant evidence (2026-12-28)

Match the outer result from `schedule_univariate_resultant_pairs` before
reading any pair. `UnivariateResultantScheduleError::StorageUnavailable`
means the report vector could not be reserved. `WorkDenied` carries the
active scope's denial, including cancellation. Either ends the batch
without a prefix. A failed polynomial calculation inside a completed
schedule retains its own position and cause. Labels may repeat.

Match `pair.outcome` in place of `pair.status` and the four optional
evidence fields. `UnivariateResultantPairOutcome` carries the completed
resultant even when the chain fails. In particular, two zero polynomials
have empty determinant one and no last nonzero remainder. The three
summary counts are now methods. They scan the current outcomes, so a
replaced pair changes the counts. `all_classified()` stops at the first
unresolved pair. Neither query replays the algebra.

```rust
use hyperreal::Real;
use hypersolve::{
    UnivariateResultantPairInput, UnivariateResultantPairOutcome as Outcome,
    UnivariateResultantScheduleError, schedule_univariate_resultant_pairs,
};

let pairs = [UnivariateResultantPairInput {
    pair_index: 7,
    left_coefficients: [-1, 0, 1].map(Real::from).to_vec(),
    right_coefficients: [-1, 1].map(Real::from).to_vec(),
}];
match schedule_univariate_resultant_pairs(&pairs, -64) {
    Ok(batch) => {
        assert_eq!(batch.certified_common_factor_pairs(), 1);
        let Outcome::CertifiedCommonFactor { resultant, chain } = &batch.pairs[0].outcome
        else { panic!("expected the common factor x−1") };
        assert_eq!(resultant.resultant, Real::zero());
        assert_eq!(chain.last_nonzero, pairs[0].right_coefficients);
    }
    Err(UnivariateResultantScheduleError::StorageUnavailable) => {
        eprintln!("Retry the batch when report storage is available");
    }
    Err(UnivariateResultantScheduleError::WorkDenied(receipt)) => {
        eprintln!("Elimination stopped with {receipt:?}");
    }
}
```

## Retrying elimination after storage refusal (2026-12-28)

Handle `StorageUnavailable` in `BareissError`, `UnivariateResultantError`,
`UnivariateSubresultantChainError` and `SimplexProjectionError`.
A refused Sylvester row or determinant workspace stops the operation.
Keep the original inputs for a retry. Increasing sign precision alone
cannot supply storage. A failed cofactor lift returns no maps. Check
its status even when it has no nested determinant error.

When interpolating samples of Res(P, Q) with P fixed, pass the degree
of Q **before** specialization to `into_resultant_with_right_degree`.
The raw report uses the actual trimmed degree. For example, if a
quadratic Q specializes to 3, the missing powers each contribute one
factor of the leading coefficient of P. The method consumes the report.
Keep it instead when the pivot evidence or trimmed coefficients are needed.

```rust
use hyperreal::Real;
use hypersolve::{UnivariateResultantError, resultant_univariate_polynomials};

let p = [-1, 0, 2].map(Real::from);
let q = [3, 0, 0].map(Real::from);
match resultant_univariate_polynomials(&p, &q, -64) {
    Ok(report) => {
        assert_eq!(report.resultant, Real::from(9));
        assert_eq!(report.into_resultant_with_right_degree(2), Some(Real::from(36)));
    }
    Err(UnivariateResultantError::StorageUnavailable) => {
        eprintln!("Keep p and q and retry when storage is available");
    }
    Err(error) => panic!("unexpected elimination error {error:?}"),
}
```

## Handling rational image workspace failures (2026-12-28)

Match the outer result from `quotient_ring_rational_map_matrices` and
`determinant_local_bernstein_signs_from_enclosures`. Only `Ok(None)`
allows another method. The original reservation error now has a
[polynomial proof diagnostic](#quotient-matrix-proofs-and-scoped-chart-images-2027-01-01).
Integer-node interpolation returns
`Classification<Vec<Real>>`. A storage failure stops the attempt.
Retry with the original inputs and keep the denominator check at
the selected source root.

Hypercurve also corrects the equation obtained by sampling a nonmonic
source when a leading coefficient cancels at an interpolation node.
Recompute affected image equations and their root selections from the
source and chart. For example, with `2t^13 − 1/4096 = 0` the image
of `1/2` under `t/(1+t)` is `1/3`.

```rust
use hyperreal::{Rational, Real, RealSign};
use hypersolve::{PolynomialProofError, classification::Classification};
use hypersolve::curve_resultant::interpolate_integer_node_samples;
use hypersolve::quotient_ring::{
    determinant_local_bernstein_signs_from_enclosures, quotient_ring_rational_map_matrices,
};

let source = [Real::from(-2), Real::zero(), Real::one()];
let numerator = [Real::zero(), Real::one()];
let Ok(Some(pencil)) =
    quotient_ring_rational_map_matrices(&source, &numerator, &[Real::one()])
else {
    panic!("the quadratic fixture requires a pencil");
};
let signs = determinant_local_bernstein_signs_from_enclosures(
    &pencil, &Rational::new(1), &Rational::new(2), -16,
);
use RealSign::{Negative, Positive, Zero};
assert_eq!(Classification::from(signs.map_err(PolynomialProofError::reason)),
    Classification::Decided(Some((vec![Negative, Zero, Positive], Positive))));
let samples = [Real::from(-2), Real::from(-1), Real::from(2)];
assert_eq!(interpolate_integer_node_samples(&samples),
    Classification::Decided(source.to_vec()));
```

## Preparing a rational map for selected roots (2026-12-28)

Pass three owned `Vec<Real>` rows to `AlgebraicRootRationalMap::new`
in ascending power order. Move the rows once and borrow them through
`source_polynomial_coefficients()`, `numerator_coefficients()` and
`denominator_coefficients()` when replay needs the original data.
For a single evaluation on borrowed slices, call
`transform_algebraic_root_rational_image` directly.

The source row identifies which selections can reuse elimination
work. A different equation gets its own proof. Inspect the report
for each selection, including when a common factor would cancel.
For example, the map `(t²−1)/(t−1)` still excludes one.

```rust
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootRationalImageStatus, AlgebraicRootRationalMap,
    AlgebraicRootRepresentation, PredicatePolicy,
};

let root = AlgebraicRootRepresentation::from_exact_value(&Real::from(1)).unwrap();
let map = AlgebraicRootRationalMap::new(
    vec![Real::from(-1), Real::from(1)],
    vec![Real::from(-1), Real::from(0), Real::from(1)],
    vec![Real::from(-1), Real::from(1)],
    PredicatePolicy::STRICT,
);
assert_eq!(map.source_polynomial_coefficients(), root.polynomial_coefficients);
assert_eq!(map.numerator_coefficients().len(), 3);
assert_eq!(map.denominator_coefficients(), &[Real::from(-1), Real::from(1)]);
assert_eq!(
    map.transform(&root).status,
    AlgebraicRootRationalImageStatus::CertifiedZeroDenominator
);
```

## Looking up a positive generator (2026-12-28)

Match `field.retained_positive_square_root(&square)` as
`Classification<Option<RecursiveQuadraticValue>>`. Reuse the value on
`Decided(Some(root))`. On `Decided(None)`, another exact construction
may apply. Propagate `Uncertain(reason)` before attempting any fallback.
An interrupted comparison can hide an existing generator. Adjoining a
second copy changes the field representation.

Use `field.extension_generator()` to obtain the newest generator as a
value in its own tower. It has the same result shape and gives decided
absence on a base. This operation assumes the caller established strict
positivity when creating the extension. To select either of the two base
speeds, handle `recursive_quadratic_base_generator` as
`Classification<RecursiveQuadraticValue>`. A refused coefficient row
returns `Uncertain(StorageUnavailable)`.

For `retained_root_value`, a missing source axis still gives
`Decided(None)`. After matching an axis, a refused coefficient row
now gives `Uncertain(StorageUnavailable)`. Keep that distinction
when deciding whether to import another source.

## Exact speed comparisons (2026-12-28)

Match the result of `dense_exact_positive_scale` and
`dense_positive_square_root_scale` as `Classification<Option<Real>>`.
Use the factor only for `Decided(Some(factor))`. A zero reference, a
different rank or a disproved positive ratio gives `Decided(None)`.
An unresolved sign can leave the identity open. Propagate work and
storage refusals before trying another representation.

`polynomial_square_root` now requires a strict proof even for callers
that allow approximate predicates. An unresolved high coefficient can
change the degree. Handle `Uncertain(RealSign)` instead of treating the
truncated polynomial as an exact square.

## Positive generators and selected speeds (2026-12-28)

Construct a level with `parent.extension(radicand)` after proving
strict positivity. The constructor checks that the parent owns the
radicand. Inspect the definition through `parent()` and `radicand()`.

Obtain generator pairs through `joined_with`, a rebase, or
`extension_embeddings_to_equivalent_tower`. Use `source()` and
`target()` to inspect a pair. Keep the ordered sequence together.
`embed_value` checks the two parent chains for an independent base
and reuses the proved equalities. For a base change with different
speed radicals or reordered coordinates, use the full map's
`value` method.

Replace `recursive_foreign_base_root` with
`field.speed_root(&square, prior, &policy)`. The receiver determines
the base. Start with `None`. Given `Decided(Some((tower, first)))`,
use `first.value()` for the selected coefficient and
`tower.speed_root(&next_square, Some(&first), &policy)` to reuse
its proof. A prior from an unrelated field gives decided absence.
A returned coefficient can live at an earlier level. Use
`tower.lift(first.value())` for arithmetic at the returned level.

## Checked recursive field embeddings (2026-12-28)

Replace `recursive_rebase_field_preserving_base` with
`source.rebase(target_base, axes)`. Move the index vector into the call.
On `Classification::Decided(Some((field, map)))`, use `map.value(&value)`
in place of `recursive_rebase_value_preserving_base`. The map retains
both bases, the axes and the generator correspondences. A value from
an earlier level stays at its corresponding level until lifted.

The rebase checks the stored images of both squared speeds, allowing
reduction by the target equations. Use
`recursive_embed_foreign_field(&source, axes, target, &policy)` for
different speed bases. The target tower supplies its own base. Read
the resulting substitutions through `axes()`, `first_root()`,
`second_root()` and `extensions()`.

Both operations reject an out-of-range index or a different selection
even when the speeds are constant. Handle decided absence separately
from an open predicate, refused proof storage or exhausted work.
Rebuild the map when the desired target changes.

## Selected root identity in field joins (2026-12-28)

Use both index maps returned by `recursive_quadratic_source_union`.
A refined isolator or an independently proved point may now share the
original axis. The first occurrence sets its position. A later proved
point can replace the interval representation there. Compare source
labels separately from scalar equality. The union checks local evidence
and still requires upstream isolation of interval-only inputs.

Handle `Unsupported` for invalid records and `Predicate` for unresolved
local validation, alongside the existing resource outcomes. For a
retained root import, use `exact_real_value_with_retained_witnesses()`
to consult the point learned by the imported value. Recomputing from
the unchanged original base alone can still lack that point.

## Affine rank evidence (2026-12-28)

Replace `ExactAffineRankStatus::Undecided` and the report's optional
`error` field with a match on `status`. `Stopped(error)` carries the
original Bareiss error, including work denial. `UndecidedMinor` records
the first open sign at the blocking order. Its constraint indices
refer to the original problem. Column `variable_count` is the residual
constant. Use the column count of this minor for its order. The old
synthetic pivot index was one less than that order.

If only the augmented sign remains unresolved, `coefficient_rank` and
`degrees_of_freedom` now retain the homogeneous result. Require
`Certified` for affine consistency. `Inconsistent` still supplies both
ranks and the dimension of the homogeneous kernel.

## Quadratic alpha comparisons (2026-12-28)

Use `UnivariateQuadraticAlphaStatus::is_certified()` for the inclusive
Newton basin test or match `ExactSimpleRoot` for an exact simple root.
Replace `CertifiedSmaleAlphaBound` and `BoundFailed` matches with
`Threshold { scaled_order, residual_request, derivative_request }`.
The order compares eight times the numerator with the denominator.
`Ok(Less)` certifies the bound. `Ok(Equal)` also requires
`derivative_request.is_none()`. A greater left side rules out the
certificate even when the derivative could be zero.

For the old `Undecided` case, inspect `UndecidedDerivative` at a root,
`UndecidedResidual` at a stationary point or `UndecidedMultiplicity`
when both vanish. Each carries the predicate request. At the threshold
step inspect all three fields. The order can be unresolved and a decided
order can coexist with an open point comparison.

## Square proof reports and quadratic bounds (2026-12-28)

Read `AffineKrawczykReport` and `MultivariateQuadraticKrawczykReport`
through `status()`, `variable_count()` and `assembled_row_count()`. The
last accessor replaces the `equality_rows` field and counts rows accepted
before assembly stopped. Both reports expose `certified_unique_root()`.
Borrow the coordinate prefix with `steps()` or `variables()` and the
quadratic system's Taylor data with `residuals()`. A failed proof can
have a nonempty prefix. The zero-dimensional system can succeed with
empty slices.

In both quadratic status enums replace `ImageOutsideBox` with
`ImageBoundExceedsRadius` and `NonContractiveDerivative` with
`ContractionBoundAtLeastOne`. These describe sufficient tests. Neither
failure rules out a unique root.

`certify_multivariate_quadratic_krawczyk_box` now accepts retained affine
rows, including constants. A mixed system can reach shape, inversion or
coordinate checks where an affine row previously stopped assembly. The
univariate certifier still requires a retained univariate quadratic.

## Square Krawczyk box diagnostics (2026-12-28)

For `AffineKrawczykStatus` and `MultivariateQuadraticKrawczykStatus`,
match missing centers, missing radii and rejected radius signs through
`BoxError(IntervalBoxError)`. `UnknownVariableRadiusSign` preserves the
refinement request. The square solvers require a radius for every
variable. Use zero for a point. Scope denial still uses
`SystemError(KrawczykSystemError::WorkDenied(receipt))`.

Read `reason` on `UndecidedContainment` for both solvers. Replace the
multivariate `Undecided` match with separate `UndecidedContainment`
and `UndecidedContraction` arms. Only the latter means the coordinate
already passed the closed image test.

## Whole-box replay and interval errors (2026-12-28)

Move a `Vec<VariableBall>` into `certify_interval_box_candidate`. Access
the retained request and evidence through `package()`, `variable_balls()`,
`status()` and `certification()`. Replace `InvalidInput` and message
parsing with `IntervalBoxCertificationStatus::Failed(error)`. Use the
error's display text for people. Match the typed cause for decisions.
`Unknown` is a completed replay without a whole-box verdict.

Replace `AffineIntervalError` and `QuadraticIntervalError` with
`IntervalBoxError` in the individual interval APIs and the univariate
Krawczyk API. The individual interval calls still borrow radius slices.
Handle `WorkDenied` before retrying. `UnknownVariableRadiusSign` carries
the predicate request and stage in `reason`. Only `NegativeVariableRadius`
proves negativity. Remove matches on the unused `UnknownCoefficientSign`
and `UnknownMagnitudeSign` interval variants and the multivariate
Krawczyk `UnknownMagnitude` variant. Magnitudes use exact absolute values.

## Univariate quadratic proof reports (2026-12-28)

Handle the `Result` from `certify_univariate_quadratic_alpha`. It returns
the scope’s `BudgetExceeded` on denial. Univariate Krawczyk returns that
receipt inside `QuadraticIntervalError::WorkDenied`. Retry in a fresh
scope when work is available.

On both reports, replace `.rows` with `.rows()`, `.examined_rows` with
`.rows().len()` and `.certified_rows` with `.certified_rows()`. The row
slice is read-only. The count scans current proof statuses. A successful
summary concerns each examined equation independently.

For `QuadraticKrawczykStatus`, replace `SingularOrUnsupportedDerivative`
with `ZeroDerivative`, `UndecidedDerivative` and `ReciprocalFailed`.
Replace `Undecided` with `UndecidedBounds` and inspect the containment
and contraction diagnostics. Remove the unused `UnknownMagnitude` arm.
The scalar classifier constructs exact absolute values.

## Square Krawczyk proofs (2026-12-28)

In `AffineKrawczykStatus` and `MultivariateQuadraticKrawczykStatus`,
replace `SingularOrUnsupportedPivot` with `SystemError(error)`. Match
`KrawczykSystemError::Singular` for certified rank deficiency of the
center matrix. Handle `UndecidedPivot` and `DivisionFailed` separately.
The reported pivot column is zero-based. An unresolved row index refers
to working order after swaps. For `WorkDenied`, inspect the receipt and
retry in a fresh scope when resources permit. Even an empty system
checks for denial before reporting success.

## Direct affine pivots (2026-12-28)

Replace matches on `DirectAffineSystemStatus::SingularOrUnsupportedPivot`
with separate handling of `Singular` and `UndecidedPivot`. Both retain
the zero-based pivot column. Only `Singular` proves rank deficiency.
Use augmented rank to check consistency. An undecided pivot leaves
rank open and supplies no assignments.

Direct affine solving now tries strict sign decisions when structural
evidence runs out. For example, `(√2 − √3)x = √2 − √3` can solve on
the first attempt. Active-set regeneration and modified Newton seeding
can therefore reach candidate replay earlier.

## Joint equality classes (2026-12-28)

Pass the source equations for all connected symbols together to
`equality_substitution_classes`. The result now contains an
`EqualitySubstitutionClasses` value on success. Read individual components
through `components()` and pass the entire value by reference to
`apply_equality_substitution_classes` or
`eliminate_affine_rows_with_substitution_classes`. Keep the original edges
to rebuild after edits. Appending separately built components could leave
a symbol unbound or let the last offset determine a contradiction.

For a single order-dependent assignment pass, replace
`apply_equality_substitutions(...).unwrap()` with
`apply_ordered_substitutions(...)`. It returns a write count directly,
skips unavailable right sides and allows later writes to overwrite earlier
ones. Use the validated classes for simultaneous equations.

## Modified Newton equality seeds (2026-12-28)

When comparing proposal traces, allow a class to seed before the first
linear solve if strict comparison proves differently written anchors equal.
For example, fixing `x = √2 + √3` and `y = √3 + √2` in `x = y = z` now
seeds free `z` immediately. The original fixed and previously seeded
expressions survive. A skipped class can indicate undecided equality or
bounds. Check the original residuals before declaring a solution.

## Source cancellation during dense replay (2026-12-28)

Keep scalar stop flags clear on every constant and binding referenced
by the active source expression when requesting numerical estimates.
Affine and quadratic replay can eliminate a term from the computed value.
The original term still participates in cancellation, including when a
symbolic derivative becomes constant. A stopped source cancels both
estimates in its row. After successful expression evaluation the exact
row remains available. Clear the flags and replay for fresh estimates.

## Dense projection outcomes (2026-12-28)

Use `hypersolve::ResidualEvaluation` for both Hypersolve and Hyperphysics
replay. The duplicate `hyperphysics::HypersolveResidualRow` has been removed.
Both estimate fields now return `Result<f64, DenseEstimateError>`. Match
`Unavailable` for a missing finite estimate and `Cancelled` for an observed
stop. Read the weighted result independently of unweighted overflow.

Handle `EvalError::Cancelled` for interrupted Jacobian projections and
`ConvergenceReason::Cancelled` for stopped solver proposals. Keep scalar
stop flags set until return. Clear them before replaying the source.
An interrupted estimate could previously appear as a zero residual and
trigger numerical convergence.

## Cancelled proposal constants (2026-12-28)

Callers of `ExpressionProgram::float_proposal` and
`ExpressionField::rk4_proposer` should handle
`FloatProposalError::Expression(ExpressionError::Scalar { node, source: Problem::Cancelled })`.
Previously an interrupted conversion could leave a finite placeholder in
the prepared view. Keep the scalar stop flag set until preparation returns,
then clear it and prepare a new view from the original source. For an
already prepared view, use graph cancellation to stop evaluation.

## Manufacturing finding bindings (2026-12-28)

Use the findings returned by native readiness with their original
profile and in execution order. Regenerate the report when changing
the profile, geometry or source subjects. A caller assembling test
evidence must attach subjects before binding the profile digest.
See the [release context](../crates/hypercircuit/docs/manufacturing-release.md#readiness-evidence).

Live release checks and bundle replay reject missing or stale finding
bindings. The JSON layout is unchanged. For separate replay, pass
the original finding text to `Violation::from_json` with the expected
context. Compare the portable `evidence_id` across toolchains. The
display key is recomputed locally.

## HyperDRC coverage and manufacturing releases (2026-12-28)

`CheckCoverage::default()` now records the current registry version,
matching an empty run. Test `checks.is_empty()` for an empty selection.

For [HyperCircuit manufacturing releases](../crates/hypercircuit/docs/manufacturing-release.md#readiness-evidence),
regenerate partial or stale reports with the full default readiness plan.
Preserve finding order and per-check counts. Handle
`ReleaseBlocker::DrcEvidence(reason)` when matching live release blockers.
Bundle verification rejects inconsistent evidence even with a refreshed
artifact digest.

Handle `ManufacturingReleaseError::DrcEvidenceJson` when packaging a
caller-supplied report. Nonfinite finding geometry previously caused
a panic. The JSON error is available through `Error::source()`.

## HyperDRC report assembly (2026-12-28)

Replace `Report` literals with `ReportParts` and call `finish()`.
Supply the two finding lists, files, inputs, diagnostics and coverage.
Omit `violation_count`, `waived_count` and `summary`. They previously
could become stale when a caller edited a list or promoted a warning.

Read `report.parts().violations.len()` and
`report.parts().waived_violations.len()` for the two counts.
Read the other run data through `report.parts()` and the aggregate
counts through `report.summary()`. To edit, consume the finished
report with `into_parts()` and [finish the edited parts](../crates/hyperdrc/README.md#finding-identity-and-review).
This preserves execution coverage unless you change it explicitly.

The serialized report keeps its flat layout and field order. The CLI
now reports building the model before summarizing the findings.

## HyperDRC readiness callbacks (2026-12-28)

Keep passing `&mut Vec<Violation>` to `ReadinessRunner::run`. Change
an explicitly typed callback's second argument to `&mut FindingSink<'_>`.
Import `hyperdrc::FindingSink` or let Rust infer the type. Existing calls
to `push` and `extend` work directly. Move owned batches with
`sink.extend(batch)` or use `sink.extend(batch.drain(..))` to reuse
the source vector.

Keep adapter state in the closure. Previously, replacing or clearing earlier
findings could invalidate coverage or panic. Callbacks now have append-only
access. An adapter error still stops the plan without coverage and leaves
all additions in the destination, including those from the interrupted check.

## HyperDRC finding access (2026-12-28)

Read `Violation` through methods with the former field names. For
example, change `finding.check` to `finding.check()` and
`finding.message.as_deref()` to `finding.message()`. The text and
collection accessors borrow strings and slices. `severity()`,
`island_index()` and `total_area()` return values. Use
`into_message()` to take the diagnostic and discard the finding.

Construct edited evidence with `Violation::new`. Apply `with_subjects`
before binding policy and release digests. Use `promote_to_error()`
when a release policy escalates a warning, then compute the summary.
The method returns whether it promoted a warning. It preserves the
bound digest and waiver ID. See [finding identity and review](../crates/hyperdrc/README.md#finding-identity-and-review).

Existing valid report bytes, key definitions and check implementation
versions are unchanged. Rebuild any report that previously relied on
editing a finished finding in place. Such edits could leave stale
totals and IDs and suppress a changed finding with an earlier waiver.

## HyperDRC finding identity (2026-12-28)

Regenerate baselines, waiver stubs, evidence files and any releases
that include findings. Review each ID-based waiver against the new
display key before enabling it. Replace dependent digests and
re-sign changed releases. Keep the old artifacts with their original
reports. Comparing different fingerprint versions classifies the
old and new groups separately.

- `id` now includes polygon, ring and marker boundaries. The
  `hyperdrc-evidence-v2` namespace separates absent and supplied
  digests and orders absent sources before supplied spans.
  `evidence_id` still starts with `sha256:`.
- Baseline fingerprints use `hyperdrc-geometry-v2`. All three keys
  round the exact binary64 input to the nearest millionth with ties
  away from zero. Large finite coordinates no longer saturate.
  [Finding totals](../crates/hyperdrc/README.md#finding-identity-and-review)
  round once and the empty sum is positive zero. These changes affect
  report encoding and comparison. Check implementation version 26
  and its coverage records stay unchanged.
- Propagate or handle `ReviewError` from `report_to_geojson`,
  `report_to_sarif`, `report_to_baseline`, `report_to_waiver_stubs`
  and `compare_baselines`. A nonfinite area or coordinate makes the
  affected export fail. Baseline comparison checks both inputs.
  Direct JSON serialization also fails on nonfinite finding fields.
- The CLI writes a requested diff before the current baseline. A bad
  reference or failed diff write leaves the baseline in place when
  other outputs have separate paths. File writes remain sequential.

## HyperDRC copper reports (2026-12-28)

Recompute reports with shared check implementation version 26. It
covers the [profile changes](#hyperdrc-drawing-area-2026-12-28)
and the following changes to copper review. The execution record schema
is unchanged.

- Density windows now round area once from the displayed corners.
  Very wide, thin cells can regain a spatial warning. A collapsed
  edge or final area outside the positive finite range still blocks
  that cell. Native eligibility, clipping and thresholds are unchanged.
- A refused reservation for a comparison table or the density findings
  list produces a blocking geometry uncertainty. Retry the batch from
  the same layers. No prefix of warnings represents a completed run.

Review affected finding IDs and waivers, then regenerate any release
bundle that includes the changed readiness evidence.

## HyperDRC drawing area (2026-12-28)

| Previous call | Current call |
| --- | --- |
| `polygon.unsigned_area()` | `polygon.report_area()?` |
| `multipolygon.unsigned_area()` | `multipolygon.report_area()?` |
| `polygon.signed_area()` | `polygon.exterior().signed_area()?` for the exact signed `Real` of the exterior. Use `.to_f64_rounded(0)?` on that value if a rounded number is needed. |

For native material decisions keep using `try_area()?`. The checked
drawing calls use the stored vertices, subtract absolute hole areas
and round once after summing all profiles. Missing rings and nonfinite
coordinates fail. Handle `PcbGeometryCause::ReportArea(problem)` in
exhaustive matches for a failed conversion of the total.

Regenerate reports and compare them before updating baselines or
waivers. Earlier binary64 products could erase a translated square
or overflow on a finite drawing. A change that crosses a millionth
quantization boundary can change both `Violation::id` and
`Violation::evidence_id` even when the native decision is unchanged.

## Projected measurements and display ownership (2026-12-28)

Handle the `CurveResult` on each projected measurement. Drop the
`try_` prefix if you already used a checked call. The unprefixed
calls now perform the checks and return the same result types.

| Current Hypercurve call | Successful value |
| --- | --- |
| `finite_ring_signed_area(points)?` or `polyline.signed_ring_area()?` | Signed binary64 area, including an implicit closing edge |
| `finite_polyline_vertex_centroid(points)?` or `polyline.vertex_centroid()?` | `None` for an empty slice, otherwise `Some([x, y])` |
| `profile.projected_filled_area()?` | Absolute material area less the sum of absolute hole areas |

Reject nonfinite coordinates and arithmetic overflow even if an old
caller accepted a NaN, an infinite value or zero for a short invalid
ring. Valid rings with fewer than three normalized vertices measure
zero. The vertex mean counts interior repetitions and omits one
closing copy. Propagate work and normalization failures.

Regenerate displays that used fallback hole assignment. After native
ownership declines geometrically, `project_to_finite_profiles` now
tests samples on the projected hole boundary. This keeps an interior
island from claiming a surrounding hole and handles concave holes
whose vertex mean misses the material. Collapsed orientation and
indistinguishable boundary samples give topology errors. Use
`project_to_finite_profiles_exact` when grouping must follow native
ownership. Both operations return rounded coordinates. See the
[projection audit](research/rustdoc-audit.md#projected-measurements-and-display-ownership-28-december-2026).

## Ring import and reconstruction storage (2026-12-28)

Keep the original coordinates when handling a failed polygon import.
Retry with more available storage. A failed material or hole cannot
be treated as empty. Callers can distinguish these outcomes without
parsing a diagnostic string.

- Direct Hypercurve ring, string and fitting buffers report
  `CurveError::StorageUnavailable`.
- Profile recovery and native curve promotion carry storage refusal
  as an `ExactCurveError::Blocked` with the operation and, where
  applicable, the family. Refusal of a path owner during reversal
  or similarity transport identifies that operation.
- CSGRS retains native causes. Its own material slot, strict ring
  key and cache entry reservations can return
  `ValidationError::AllocationFailed`. The category for these
  refusals is `ValidationErrorKind::ResourceUnavailable`.

No signature or file format changes. These cases cover specific
buffers and shared owners. Scalar internals, other curve constructors
and arbitrary iterators can still allocate independently. The
[ring audit](research/rustdoc-audit.md#ring-import-and-reconstruction-storage-28-december-2026)
records the tested paths and limits.

## Gerber straight strokes and circular cap joints (2026-12-28)

Regenerate derived layers and checksums for nonzero D01 draws,
polygon tools and aperture rotation. Straight draws sweep the same
convex outer polygon used by flashes. They preserve native pen
positions even when adding a large aperture radius in binary64
would have erased the entire displacement. In this example the
right edge lies at exactly 1.000000000000000001 mm.

```text
%FSLAX46Y46*%%MOMM*%
%ADD10R,2X1*%%SFA0.000000000001*%
D10*X0Y0D02*X1D01*M02*
```

The parser and projection checks still apply, including distinct
binary64 pen positions for nonzero draws and nonzero half dimensions.
When the largest scaled aperture length is subnormal, the aperture
retains its parsed binary64 model. Polygon and LR angles use
decimal degrees. A single mirror reverses the template angle when
combining turns. A flash hole follows the load rotation independently
of the template angle. A nonzero draw ignores the hole but still
requires a valid definition. Polygon clearance is checked against
the original decimals even for an unused tool.

Arc strokes still use binary64 sampling. A vanished radius change
or a coincident inner and outer sample now returns
`IoError::UnrepresentableCoordinate` with field `circular stroke radii`
or `circular stroke samples`. The partial sweep shares its four cap
joints with the radial arcs. Check `IoError::Construction` for
native contour or region failures. Sampling gives no analytic
fidelity or general topology bound.

Hypercurve line merging requires proof of collinearity and forward
direction under both policies. If the first support test cannot
decide, the opposite support may still prove that a corner must
stay. Handle an unresolved merge as a typed blocker even under
`APPROXIMATE_512`. Optional ring compaction can keep the input.

See the [stroke audit](research/rustdoc-audit.md#gerber-strokes-and-certified-line-merging-28-december-2026).

## Gerber repeat grids and native contacts (2026-12-28)

Use positive X and Y counts and unsigned decimal I and J pitches
in file units. Close each grid with `%SR*%` before opening another.
For example, the two 0.3 mm flashes below now share one internal
edge. Changing I to 0.30000000000000001 leaves a gap.

```text
%FSLAX46Y46*%%MOMM*%
%ADD10R,0.3X1*%D10*
%SRX2Y1I0.3J0*%X0Y0D03*%SR*%M02*
```

Each completed exposure repeats along the final image axes. Copies
follow X-major, Y-minor order. A clear exposure acts on previously
accumulated material. Zero pitch still incurs the full copy count.
Allow for `IoError::SizeOverflow` on count overflow and
`IoError::Construction` on failed reservations or native operations.
Limit input sizes separately when a total work or memory bound matters.

For exact point queries on straight rings and ordinary unrotated
rectangular flashes, use the original decimal values and convert
inches by 127/5. A binary64 query at 12.7 mm can lie strictly inside
an inch-wide rectangle centered at zero. Image offsets and scales,
flash dimensions, aperture scale and repeat translations now retain
their decimal values on this path. Recheck any expected areas,
contacts and exported grids that depended on intermediate rounding.

Rings containing arcs and nonzero strokes still use projected pen
positions. If the largest scaled flash dimension is subnormal, all
its lengths use the parsed binary64 model. Rotation and sampling
also limit source fidelity. A circular draw requires equal absolute
image scales before and after rounding. Check for line-specific
`IoError::GerberParsing` on malformed transforms or lost input
magnitudes, `IoError::UnrepresentableCoordinate` on failed projection
and `IoError::MalformedInput` on invalid native hole clearance.
See the [contact audit](research/rustdoc-audit.md#gerber-repeat-grids-and-native-contacts-28-december-2026).

## Gerber template references and decimal underflow (2026-12-28)

Declare a macro once, before defining an aperture that names it.
Names are case-sensitive. Use up to 127 ASCII letters, digits,
underscores, dots or dollar signs. Start with a non-digit and
reserve C, R, O and P for standard templates. Use at least two
characters for a custom name referenced by an aperture. For example,
`%AMCX1*1,1,1,0,0*%` may precede `%MOMM*%%ADD10CX1*%`. Macro
exposures remain unsupported.

Check `IoError::GerberParsing` for the source line of an invalid
name, duplicate declaration or unresolved reference. The same
error identifies a nonzero standard dimension or polygon rotation
that rounds to zero on input. Use a literal zero for a deliberate
region marker. Other decimals still round to binary64. A zero
hole diameter remains invalid.

For CAM review, inspect the per-file geometry failures even when
the manifest verifies and HyperDRC lists every definition. The
release blocker records the number of issues. See the
[template audit](research/rustdoc-audit.md#gerber-template-references-and-decimal-underflow-28-december-2026)
for replay checks and precision limits.

## Gerber aperture dimensions and hole clearance (2026-12-28)

Check standard aperture definitions even if the file uses them
only for strokes or never selects them. Lengths must be finite
and nonnegative. A zero-diameter marker can label a region, but
a flash needs positive dimensions. A polygon needs at least three
vertices and a finite rotation.

Keep circular holes positive and strictly inside the tool. For
example, `%ADD10P,4X4X0X3*%` declares a square with diagonal 4.
Its side is 2√2, so a diameter-3 hole cuts through the sides.
The reader now rejects this definition with `IoError::MalformedInput`.
If unit conversion or scaling loses clearance before a flash,
expect `IoError::UnrepresentableCoordinate`.

The parser still rounds dimensions to binary64. Halving the
scaled dimensions now preserves a nonzero native radius even at
the smallest positive binary64 diameter. See the
[aperture audit](research/rustdoc-audit.md#gerber-aperture-clearance-and-hole-ownership-28-december-2026)
for ownership after scaling and the remaining limits.

## Gerber declaration order (2026-12-28)

Write a single `%MOMM*%` or `%MOIN*%` before aperture definitions,
image offsets, repeat distances and drawing operations. The format
may precede the units. Define each aperture before its first selection,
including selections without a subsequent flash or stroke. For example,
`%ADD10R,2X2*%D10*` defines and selects a square. Use `D10*` again
to reuse it. Leading zeros refer to the same aperture.

Recheck files whose units or aperture definitions appeared after
first use. The reader previously applied later declarations to
earlier commands. These files now return `IoError::GerberParsing`
with the original source line. See the
[declaration review](research/rustdoc-audit.md#gerber-declaration-order-28-december-2026).

## Gerber command boundaries and fixed-point input (2026-12-28)

Reimport drawings that contain multiple commands on one line or
explicit positive signs. A packed line can now expose material that
the line parser previously skipped. For example, `X-0300Y+0400D02*`
on a 2.2 grid moves to (−3, 4) in absolute mode. The sign belongs to
the field it introduces. A subsequent X-only move keeps Y at 4.

- Declare matching X and Y formats before any coordinate. Use 1–6
  integer digits and 0–6 fractional digits. Write X, Y, I and J at
  most once each, in that order. The digit limit includes padding
  and excludes the optional sign.
- Use G01 for lines and G02 or G03 with I, J or both for circular
  draws. A circular draw with only center offsets makes a full turn.
  Select an aperture in its own command. Remove any offsets from
  moves, flashes and straight lines.
- Terminate each command and end the image with `M02*`. Only aperture
  macros may span lines in this reader. Check `IoError::GerberParsing`
  for malformed records. Preflight diagnostics use the original source
  line. The dependency can report a different line after packed commands
  have been separated.

The adapter accepts historical grid formats. A manufacturing metadata
check can impose a narrower format. See the
[reader audit](research/rustdoc-audit.md#gerber-command-boundaries-and-fixed-point-input-28-december-2026)
for the tested domain.

## Gerber output coordinates and layer failures (2026-12-28)

Regenerate Gerber files and any fabrication manifests or checksums
derived from them. The writer now requires native profile ownership.
Each projected binary64 sample is rounded directly to the selected
grid with ties to even. For example, 0.25 mm at one decimal place
becomes 0.2 mm. Inch output uses the exact ratio of 5 inches to
127 millimeters before rounding.

- Use absolute formats with 1–6 integer and 0–6 fractional digits.
  Invalid widths return `IoError::MalformedInput`.
- Check `IoError::UnrepresentableCoordinate` for `x` or `y` after
  rounding and for `contour` if a material or hole boundary collapses
  or reverses. Review the grid and original geometry before retrying.
  Check `IoError::Construction` for native projection failures.
- Match `FabricationPackageError::CopperExport` by layer and
  `ProcessExport` by role. Inspect the enclosed `csgrs::io::IoError`
  through the variant or `Error::source`. The local component and
  profile writers still report their own `Gerber` diagnostics.
  Borrow or move `FabricationPackageError` and `ReleaseError`.
  Compare the relevant payloads directly. The retained I/O errors
  preclude deriving `Clone` and `PartialEq` on these enums.

Even a certified projection can produce new contacts or change
hole containment after sampling and rounding. Inspect the generated
artwork before fabrication.

## Gerber pen coordinates and arc directions (2026-12-28)

Reimport drawings that use incremental coordinates, inches, image
rotation or circular interpolation. Refresh derived boundaries and
checksums. The reader resolves the pen on the parser's grid in
tenths of a nanometer before converting to binary64 millimeters.
Two moves of 0.1 and 0.2 now reach the same grid point as one of
0.3. Quarter turns of the image exchange and negate axes exactly.

Check import failures before treating a layer as empty.

- `IoError::UnrepresentableCoordinate` identifies merged command
  endpoints, a collapsed or nonfinite image radius, a lost minor
  or major sweep, or a flattened sampled region arc or stroke
  boundary. Check the field and image transform.
- `IoError::MalformedInput` covers singular or nonfinite circular
  scales, zero source radius and a command ending at the center
  or at a different point along the same ray.
- `IoError::Unsupported` still reports nonsingular anisotropic
  scaling of circular commands.

The angular checks preserve the directed sweep class. The projected
radius allowance and sampled boundaries still give no analytic
fidelity guarantee. See the
[reader audit](research/rustdoc-audit.md#gerber-pen-coordinates-and-arc-directions-28-december-2026).

## Gerber region arc endpoints (2026-12-28)

Reimport Gerber artwork containing circular interpolation inside
G36/G37 regions and regenerate any derived contours or checksums.
Both import entry points now end each arc at the resolved command
position in binary64 millimeters. Previously the final angular
sample could move a following edge, add a tiny closing segment
or cause a valid next arc to fail the radius check.

Interior samples, aperture stroke construction and the radius
allowance are unchanged. A certified result still describes
decisions on the constructed polygon. It gives no bound on the
distance to the analytic arc. See the
[regression cases](research/rustdoc-audit.md#gerber-region-arc-endpoints-28-december-2026).

## Gerber profile arc checks (2026-12-28)

Re-export board profiles with circular edges. Previously a valid
source arc could produce a command with unequal radii or change
between minor, half and major turns. Inspect these additional
`FabricationPackageError` variants before accepting a package.

- `ArcRadiusMismatch` gives the squared end radius minus the squared
  start radius in square grid units. One step is 0.000001 mm.
- `ArcSweepChanged` gives the original and encoded radial cross
  signs. The interpolation direction stays fixed.
- `UndecidedArcSweep` retains the strict predicate refinement needed
  to certify the original sign.

Each identifies the contour and zero-based segment. Check the
source dimensions and unit declaration. No repair, snapping or
substitution of chords is performed. Passing these checks does
not bound clearances or certify the projected topology.

## Zone operations and layer images (2026-12-28)

Match `GeometryMaterializationError::Profile { feature, source }`
for required profile operations, including zone clipping, offsets,
signed composition, island extraction and artwork. This replaces
`Boolean(String)` and the curve failures in `ZoneIsland(String)`.
Inspect `CurveOperationError` for the original diagnostic. A
resource refusal during cutter screening now stops the fill.
A geometric blocker still sends the cutter to full composition.

For an island threshold, match `UnsupportedIslandArea` when a
boundary lacks a supported integral and `UndecidedIslandArea`
when the comparison needs refinement. Both identify the zone and
zero-based component. Removing all unconnected islands no longer
requires area integration.

The `blocker` fields of `LayerImage` and `ProcessLayerImage` now
hold `Option<LayerImageError>`. Use `as_ref()` and match the cause.
The corresponding 3D, DRC and fabrication diagnostics also carry
`LayerImageError`. Inspect `Composition` for the boxed curve error.
Consumers distinguish a missing union from an inconsistent source
inventory. Fabrication checks inventory before reading the images
and reports structural mismatches as `LayerInventory`. Treat an
explicit blocker as authoritative even if a report retains geometry.

## Drill subtraction and copper replay (2026-12-28)

For a failed thermal via cut, match
`GeometryMaterializationError::DrillCut { feature, drill, source }`
instead of parsing a Boolean error string. Inspect the boxed
`DrillCutError` for the whole cutter, sector construction or
individual sector difference. The sector cases retain the first
blocker. Sector indices start at zero and run counterclockwise
from the sector facing north.

In `Pcb3dAssemblyOmission::DrillSubtractionFailed`, replace
`detail` with `cause` and optional `replay`. Keep the outer
layer and tool identity. The replay error may refer to a different
tool that succeeded earlier on the aggregate. Regenerate review
scenes where one failed drill preceded another blocked cut.
Rebuilding copper now excludes earlier omissions. Check the
extrusion result separately from the planar subtraction receipts.

## Straight PCB strokes and drill review (2026-12-28)

Remove `MaterializationOptions::circular_segments` and reads of
`PcbMaterializationReport::preview_circular_segments`. These fields
did not control any geometry. Exact circular lands, slots and round
drills need no segment count. Use the route chord error settings
only for mixed or curved centerlines.

Handle `GeometryMaterializationError::Profile` for straight edge,
path, stroke and segment union failures. For `StrokeRetry`, retain
the feature and original blocker alongside the capsule error.
A denied work or storage request stops the direct construction.
Check the enclosing work result before consuming callback output.

Replace `Pcb3dAssemblyOmission::InvalidDrillGeometry { source, detail }`
with `DrillProfileFailed { source, cause }`. The source identifies the
tool. Inspect the boxed materialization error for its cause. Use
`PartialEq` for omissions and `Pcb3dGltfReport` since the full
materialization diagnostic supports partial equality.

## Profile admission failures (2026-12-28)

Use `csgrs::errors::CurveOperationError` in place of
`CurveBooleanError`. Match `Native` for the former `Curve` case and
`Exact` for `ExactCurve`. Both expose the underlying Hypercurve
diagnostic as their immediate error source.

In Hypercircuit, handle `GeometryMaterializationError::Profile` for
native and exact failures while admitting polygons or rounded pads.
Keep the feature label and inspect the cause. A zero-length edge
of a projected stroke outline can still trigger the swept retry.
A blocker now stops that construction. Inspect the enclosing work
result for cancellation before using any callback value.

Replace `Pcb3dAssemblyOmission::InvalidComponentBody(instance)` with
`ComponentBodyProfileFailed { instance, source }`. The instance is a
`CircuitInstanceId`. Use `instance.as_str()` for display and retain
`source` when reporting the partial assembly.

## Projected stroke caps and Gerber profiles (2026-12-28)

Regenerate mixed-route copper, DRC results and fabrication checksums.
Each side now supplies the tangent contacts of a twelve-edge cap once.
Previously the trigonometric endpoint could add a short edge or trigger
the rectangle and joint fallback. The fallback now places each joint's
axis contacts directly on the corresponding axes.

Handle `FabricationPackageError::InvalidDimension` if a board profile
line or projected cubic chord loses its length after rounding to six
decimal places in millimetres. For arcs, check for an endpoint rounded
onto the encoded center or a change in full-turn status. Diagnostics
identify the contour and zero-based segment, plus the zero-based chord
for a cubic. Inspect the original design and declared source units
before generating a new package.

## Mixed route projection (2026-12-28)

Handle `GeometryMaterializationError::Projection { field, source }` for
binary64 input rounding and `UndecidedFlatness` for an inconclusive
strict control-distance test. A projected segment with zero or
nonfinite length now returns `RouteOutline`. An arc endpoint that
rounds onto its center or a width that loses its half-width also
blocks construction.

For cubic Gerber contours, match `FabricationPackageError::Projection`
for scalar conversion and `ContourProjection` for subdivision or
predicate failures. Use the nested error and zero-based segment
path when diagnosing failures. Regenerate projected copper and
profiles if earlier builds flattened small bends. The requested
distance applies to rounded subcurve controls before stroking and
CAM rounding. The semantic route and board contour remain authoritative.

## PCB preview projections (2026-12-28)

For board and negotiated-route previews, replace
`PcbSvgProjection::source` with `source_display` and `emitted` with
`audit_decimal`. Recover the input to drawing arithmetic with
`f64::from_bits(projection.binary64_bits)`. The fixed decimal text can
round to zero even when the SVG coordinate is nonzero.

Handle `PcbSvgError::Projection { field, source }` for checked conversion
failures and `NonFinite` for overflow in display arithmetic. Handle
`CollapsedDimension`, `CollapsedArc` and `UndecidedSweep` before
publishing a preview. Frame and replay errors wrap these in
`NegotiatedRouteSvgError::Pcb`.

Regenerate SVGs and replays containing circular arcs. With the board
coordinates copied directly, increasing source angles require the
positive SVG sweep flag. A replay renders each retained state in order,
even when pass labels repeat. An individual query by label still
selects the first match.

## Routing JSON numbers (2026-12-28)

For Hypercircuit's tsCircuit adapter, read
`TscircuitRoutingProjection::source_display` and
`TscircuitRoutingNumericImport::value_display` in place of `exact`.
Retain the source model for exact replay. Use
`f64::from_bits(projection.binary64_bits)` for the first rounding and
`projection.emitted` for the JSON token. Export rounds to binary64,
then to the requested decimal places, with even ties at each step.
The wire spelling and last digits can change. Recheck clearance and
connectivity after routing.

Pass the original response text to import. Each numeric receipt's
`source` retains the decimal token. Keep decoded keys unique in the
root, trace and route point objects. Export rejects a connection point without
a conductor.

Handle `TscircuitRoutingError::Scalar { field, source }` for projection
failures in place of `NonFinite`. Inspect the underlying Hyperreal
problem before retrying. Match `Centerline` for line construction
failures, `Hyperpath` for static sweep or via diagnostics and `Semantic`
for a boxed `RoutingAdapterError` with candidate details.

For PCB previews, handle `PcbSvgError::InvalidPrecision(places)` for
counts outside 1 through 65,535. This includes zero, previously
reported as an invalid layout. Routing frames and nonempty replays
wrap the same failure in `NegotiatedRouteSvgError::Pcb`.

## Polynomial comparison queries (2026-12-28)

Import `exactcore_hyper_comparison::polynomial`. Replace the
`polynomial_` prefix with `polynomial::` and call
`polynomial::discriminant_proxy` for CORE's unnormalized
discriminant. Move `RealRootCount`, `bivariate_eval` and
`bivariate_resultant_eval` into the same module. Select arithmetic
with `Binary` and the variable to remove with `Eliminate::X` or
`Eliminate::Y`.

Propagate `OracleError` for empty coefficient lists or invalid grids.
Both degree queries now return `Result<Degree, OracleError>`.
Handle `Degree::ZeroPolynomial` separately from `Degree::Finite(0)`
for a nonzero constant. The corresponding C calls now take a final
`int *degree` and return status. Read the output only on success,
when −1 denotes zero. The [comparison guide](../crates/comparisons/INTEGRATION.md#polynomial-arithmetic-and-elimination)
describes how the adapter handles padded divisors.

## Real comparison queries (2026-12-28)

Use `exactcore_hyper_comparison::real`. Replace `expr_unary` and
`expr_binary` with `real::unary_projection` and
`real::binary_projection`. Use `real::Unary::Root(n)` for a general
root and `real::power_projection(base, exponent)` for an integer
power. Select π or e with `real::Constant` in
`real::constant_projection`. Propagate `OracleError` on failure.
Use `real::sign` for a `RealSign` result and `real::round` with
`real::Rounding` for integer text.

The four C projection functions in the
[oracle header](../crates/comparisons/cpp/exactcore_oracle.h) return
a status and write through a final double pointer on success.
`ec_expr_sign_unary` distinguishes invalid domain (−2), unproved
zero (−3), bad input text (−4) and allocation refusal (−5).
`ec_expr_round` takes 0 for floor or 1 for ceiling. Update filters
for the [checked workloads](../crates/comparisons/INTEGRATION.md#real-expressions)
by appending `.checked` to real keys except `real.sin_sign`.

## Rational comparison queries (2026-12-28)

In the comparison crate, import `exactcore_hyper_comparison::rational`.
Use the module's `Binary` and `Unary` selectors. The new functions
are `rational::binary`, `rational::unary`, `rational::compare` and
`rational::parts`. Handle the comparison result as
`Result<std::cmp::Ordering, OracleError>`. For example, test a
successful comparison with `.is_lt()` after propagating the error.

In C, `ec_rational_compare` returns −5 on a caught allocation
failure. Invalid text still gives −2. Invalid arithmetic selectors
return −1 before parsing operands.

Append `.checked` to the nine `rational.` operation IDs for timing
and memory requests. Native fixture callers use
`ec_benchmark_rational_new` with the inputs and targets in the
[table](../crates/comparisons/src/rational_benchmark.rs).
The [guide](../crates/comparisons/INTEGRATION.md#rational-arithmetic)
explains why the reciprocal family carries a warning.

## Cartesian complex arithmetic (2026-12-28)

In the comparison crate, import `exactcore_hyper_comparison::complex`.
Use `complex::binary(complex::Binary::Add, left, right)` in place of
`complex_binary(ComplexBinary::Add, left, right)`. Pass a single pair
to `complex::norm_squared((real, imag))`. The C oracle now rejects
unknown selectors before reading the component strings.

Append `.checked` to `complex.add`, `complex.subtract`,
`complex.multiply`, `complex.divide` and `complex.norm_squared`
in Criterion filters and memory requests. Native fixture callers
use `ec_benchmark_complex_new` with the operands and targets from
the [table](../crates/comparisons/src/complex_benchmark.rs).
The [measurement guide](../crates/comparisons/INTEGRATION.md#cartesian-complex-arithmetic)
explains the component checks and squared norm classification.

## Vector and matrix output checks (2026-12-28)

In the comparison crate, pass 3 as the first argument to
`ec_vector_cross3_projection`. A different count returns −1.
The Rust function takes two triples as before.

For both latency and memory runs, append `_projection` to the
following operation names. For example, use `vector3.cross_projection`
and `matrix4.multiply_projection`.

| Prefix | Former suffixes |
| --- | --- |
| `vector2.`, `vector3.`, `vector4.` | `add`, `subtract` |
| `vector3.` | `cross` |
| `matrix3.`, `matrix4.` | `add`, `subtract`, `multiply`, `transpose`, `determinant` |

`PreparedBenchmark::new` takes the new IDs. Native benchmark
callers use `ec_benchmark_linear_new` with the inputs and targets
from the [fixture table](../crates/comparisons/src/linear_benchmark.rs).
The [measurement guide](../crates/comparisons/INTEGRATION.md#vector-and-matrix-output-checks)
explains which historical results require qualification.

## Signed measures and circle queries (2026-12-28)

In the comparison crate, import the five functions below from
`exactcore_hyper_comparison::determinants`. Handle `Result` before
reading any sign or projected value. An orientation of −1 is a valid
answer. Degenerate defining triples for the circle return an error
with status −3.

| Former root function | Current function | Successful result |
| --- | --- | --- |
| `orientation2` | `orientation2` | Planar orientation sign |
| `area2` | `determinant2_projection` | Binary64 view of twice the signed area |
| `incircle2` | `incircle2` | Winding-dependent circle side |
| `orientation3` | `orientation3` | Spatial orientation sign |
| `volume3` | `determinant3_projection` | Binary64 view of six times signed volume |

C callers pass the number of coordinates before the pointer.
Replace `ec_area2` and `ec_volume3` with `ec_determinant2_projection`
and `ec_determinant3_projection`. Both require a final writable
`double *` and publish a value only on status zero. Update both
measurement catalogs using the [six new IDs](../crates/comparisons/INTEGRATION.md#signed-measures-and-circle-queries).

## Vector scalar projections (2026-12-28)

In comparison timing and memory runs, replace the `dot` and `norm`
suffixes for `vector2`, `vector3` and `vector4` with `dot_projection`
and `norm_projection`. Keep old measurements under their original IDs.
Each new run [checks a finite scalar](../crates/comparisons/INTEGRATION.md#vector-scalar-projections).

Native retained callers pass two to four signed components per vector
and the closed acceptance range to `ec_benchmark_vector_projection_new`.
Pass a null second vector for the norm. Rust callers select an ID
through `PreparedBenchmark::new`. The one-shot signatures are unchanged.

## Verified inverse products (2026-12-28)

In the comparison harness, read `BareissInverseProjection.inverse_check`
after handling the query result. Require `InverseCheck::Verified` for
a completed inversion. Preserve `ZeroDivisor` and `FailedIdentity`
as separate diagnostic outcomes. The scalar and unscaled block remain
lossy observations. C callers of `ec_bareiss_inverse_projection` must
pass a final writable `int *` for the check and discard all outputs
on nonzero status.

Use `matrix3.inverse_products` and `matrix4.inverse_products` in
Criterion and memory runs. Native retained callers pass nine or
sixteen row-major integers to `ec_benchmark_inverse_new`. The old
`matrix3.inverse` and `matrix4.inverse` IDs are retired. Keep archived
measurements separate because [the work changed](../crates/comparisons/INTEGRATION.md#verified-inverse-products).

## Spatial triangle observations (2026-12-28)

Replace `triangle3_relation(selector, &coordinates)` in the comparison
harness with a function from `exactcore_hyper_comparison::triangles`.
Supply just the XYZ triples listed below as a flat array by value.
Handle `Result<bool, OracleError>` before comparing the native report.

| Former selector | Function | Points |
| --- | --- | --- |
| 0 | `coplanar` | ABCD |
| 1 | `reports_containment` | ABCD |
| 2 | `on_edge` | ABCD |
| 3 | `reports_interior` | ABCD |
| 4 | `reports_segment_hit` | ABCDE |
| 5 | `reports_line_hit` | ABCDE |
| 6 | `reports_triangle_hit` | ABCDEF |

For C, use `ec_triangle3_relation(op, count, coordinates)` and
`ec_benchmark_triangle_new(op, coordinates, count, expected)`.
The exact count is 12, 15 or 18 integers. Remove unused triples.
Invalid supports and off-plane strict queries return −3.
An edge of ABC in the plane of DEF gives −9 for unsafe clipping.
Retained constructors return null on refusal. Scaling fixtures need
proper triangles, coplanar point queries and distinct pair planes.
Review [native limitations](../crates/comparisons/INTEGRATION.md#spatial-triangle-observations)
before interpreting a successful report.

## Spatial comparison queries (2026-12-28)

Replace the comparison harness's numeric Rust selectors with named
calls from `exactcore_hyper_comparison::spatial`. Pass the indicated
XYZ triples by value in a flat integer array. All queries return
`Result<_, OracleError>`. Incidence predicates return a Boolean.
Side and reported dimension return signed integers.

| Former call and selector | New calls in selector order | Points |
| --- | --- | --- |
| `line3_relation` 0 | `line3_contains` | ABC |
| 1–4 | `line3_parallel`, `line3_skew`, `line3_reported_dimension`, `line3_coincident` | ABCD |
| `segment3_relation` 0 | `segment3_contains` | ABC |
| 1–3 | `segment3_reported_dimension`, `segment3_coincident`, `segment3_coplanar` | ABCD |
| `plane3_relation` 0–1 | `plane3_contains_point`, `plane3_side` | ABCD |
| 2–5 | `plane3_contains_line`, `plane3_line_reported_dimension`, `plane3_contains_segment`, `plane3_segment_reported_dimension` | ABCDE |
| 6–7 | `plane3_parallel`, `plane3_reported_dimension` | ABCDEF |

Move `point3_distance`, `line3_point_distance`, `segment3_point_distance`
and `plane3_point_distance` to `metrics` and append `_projection` to
each name. Handle the result before using the binary64 value.
A missing line direction or plane normal gives status −3. Equal
segment endpoints use point distance.

[C relation queries](../crates/comparisons/cpp/exactcore_oracle.h)
take the exact scalar count between the selector and the coordinates.
Remove padding from retained spatial fixtures too. For distance calls
use the new names prefixed with `ec_` and pass count, coordinates and
output pointer. Read the output only on status zero. See the
[known dimension discrepancies](../crates/comparisons/INTEGRATION.md#spatial-comparison-queries).

## Planar comparison metrics (2026-12-28)

In the standalone comparison harness import the named calls from
`exactcore_hyper_comparison::metrics`. Handle `Result<_, OracleError>`
before reading a sign or a binary64 observation. The coordinate arrays
retain their original XY order. Pass ordinary integer radii.

| Previous call | Current call |
| --- | --- |
| `circle2_relation(0, r, xy)` | `disk2_line_gap_sign(r, xy)` |
| `circle2_relation(1, r, xy)` | `circle2_segment_excess_sign(r, xy)` |
| `circle2_distance(0, r, 0, xy)` | `circle2_point_excess_projection(r, xy)` |
| `circle2_distance(1, r, s, xy)` | `disk2_gap_projection(r, s, xy)` |
| `point2_distance(xy)` | `point2_distance_projection(xy)` |
| `line2_point_distance(xy)` | `line2_point_distance_projection(xy)` |
| `segment2_point_distance(xy)` | `segment2_point_distance_projection(xy)` |

Coincident line endpoints and negative radii now give status −3.
A singleton segment uses point distance. A segment excess sign of
−1 means penetration, which leaves the boundary count open.
[C callers](../crates/comparisons/cpp/exactcore_oracle.h) use the
same names prefixed with `ec_`, supply the coordinate count before
the array and pass separate output storage for projections. Read
that storage only on status zero. See the
[projection limits](../crates/comparisons/INTEGRATION.md#planar-metrics).

## Planar circle radius validation (2026-12-28)

Handle the outer `hyperlimit::error::Result` from
`classify_circle_line2` and `classify_circle_segment2` before inspecting
the predicate outcome. For example, in a function that propagates
`PredicateError`, use
`let outcome = classify_circle_line2(&center, &r2, &a, &b, policy)?;`.
The arguments and relation labels stay the same.

- Handle `PredicateError::NegativeRadiusSquared` for a negative squared
  radius, including coincident endpoints. Zero remains valid.
- Keep `Ok(PredicateOutcome::Unknown { .. })` when the sign is unresolved.
  An approximate sign qualifies any decided relation. A terminal zero
  alone cannot certify the radius domain.
- Match each entry of `classify_circle_line2_batch` and
  `classify_circle_segment2_batch` independently. The same rule applies
  to the `_parallel` variants. Each input keeps its index.

For a closed segment and an arbitrary signed threshold, use
`compare_point_segment2_distance_squared` to compare minimum squared
distance directly. A collapsed segment uses its sole point.

## Closed balls and spatial distance thresholds (2026-12-28)

Update the Hyperlimit calls and their argument order. In this table
`r` and `s` are ordinary radii, `r2` is a squared radius and `p`
is the query point. Pass the predicate policy last in every call.

| Former call | Current call |
| --- | --- |
| `classify_sphere3_intersection(a, r, b, s, policy)` | `classify_ball3_intersection(a, r, b, s, policy)` |
| `classify_point_sphere3(c, r2, p, policy)` | `compare_point3_distance_squared_to_threshold(c, p, r2, policy)` |
| `classify_aabb3_sphere_intersection(lo, hi, c, r2, policy)` | `compare_point_aabb3_distance_squared(c, lo, hi, r2, policy)` |

Handle the outer `Result` of the ball query first. A negative radius
gives `PredicateError::NegativeRadius { operand }`, indexed from zero.
An unresolved first sign still stops evaluation before the second
radius. Match the inner `PredicateOutcome` to retain that distinction
and the certainty of each decision. Replace `SphereIntersection` with
`BallIntersection` and its `Touching` and `Overlapping` cases with
`ExternalContact` and `StrictOverlap`. `Disjoint` keeps its meaning.
The test compares center distance with the sum of the radii. For
example, concentric balls of radii 1 and 3 overlap strictly even
though their boundary spheres are disjoint.

The point and box queries now return `PredicateOutcome<Ordering>`.
Any real threshold is valid. Before interpreting it as a squared
radius, establish nonnegativity and preserve that evidence.

| Ordering | Former `SpherePointLocation` | Former `AabbSphereIntersection` |
| --- | --- | --- |
| `Less` | `Inside` | `Overlapping` |
| `Equal` | `On` | `Touching` |
| `Greater` | `Outside` | `Disjoint` |

Use `order.is_le()` for closed-ball incidence. A zero-radius center
inside the box gives equality. A singleton box can give less. For
strict containment of an entire box, also check its farthest corner.

## Circle contacts and distance receipts (2026-12-28)

Update matches on Hyperlimit's `CircleSegmentRelation`, including
scalar and batch results. The labels are independent of traversal.
The squared radius must be nonnegative. `CircleLineRelation` retains
its separate infinite-line classification.

| Former segment label | Current segment labels |
| --- | --- |
| `Tangent` | `BoundaryPoint`, `BoundaryToInside`, `InteriorTouch` |
| `Secant` | `BoundaryToOutside`, `Chord`, `InsideToOutside`, `TwoCrossings` |
| `Disjoint` | `Disjoint` |
| `ContainedInside` | `ContainedInside` |

For closed-disk incidence, exclude only `Disjoint`. For boundary
incidence, also exclude `ContainedInside`. `BoundaryToOutside` leaves
the second intersection unresolved. For instance, the unit-circle
segments from (1,0) to (1,1), (2,0) and (−2,0) have the same endpoint
classification. Only the first is tangent and only the last has two
boundary contacts. Recompute from the source if an older record lacks
the distinction you need.

Retain the full `PredicateOutcome` when consuming distances and
contacts. A successful direction, projection, normal or radius test
now contributes to the result's certainty and escalation stage.
An approximate branch can select a different feature even when the
last comparison is exact. Strict unresolved comparisons still return
`Unknown`. A zero-normal plane still uses its scalar offset convention.

## Segment identity and coplanar candidates (2026-12-28)

Update these Hyperlimit calls directly. Each replacement accepts the
same labels as the former method. Retain the predicate outcome to
distinguish certified results from qualified decisions.

| Type | Former method | Current method |
| --- | --- | --- |
| `SegmentIntersection` | `has_positive_length_overlap()` | `is_collinear_overlap_or_identical()` |
| `SegmentTriangleIntersection` | `intersects()` | `may_intersect()` |
| `RayTriangleIntersection` | `intersects()` | `may_intersect()` |

For positive length, accept `CollinearOverlap`. For `Identical`, also
establish that one operand has distinct endpoints. Two copies of the
same point satisfy the identity test.

For triangle contact, resolve `Coplanar` in the plane using the actual
segment bounds or forward ray. For example, the triangle with vertices
(0,0,0), (1,0,0) and (0,1,0) misses the segment from (2,2,0) to
(3,2,0) and the ray continuing from (2,2,0) in the same direction.
Both pass the candidate test. Keep using `intersects()` for
`SegmentIntersection` and `TriangleTriangleIntersection`.

## Planar line and segment observations (2026-12-28)

Import the standalone comparison queries from
[`lines`](../crates/comparisons/src/lines.rs). Each returns
`Result<_, OracleError>`. Pass the XY coordinates by value in a fixed
array. Remove unused trailing points. For `between2` the middle pair is
the query. For the other three-point tests the last pair is the query.

| Former call or selector | Current query | Integers |
| --- | --- | ---: |
| `between2` | `between2` | 6 |
| `line2_relation` 0 | `line2_orientation` | 6 |
| 1 | `line2_contains` | 6 |
| 2 | `line2_parallel` | 8 |
| 3 | `line2_reported_dimension` | 8 |
| 4 | `line2_coincident` | 8 |
| 5 | `line2_vertical` | 4 |
| 6 | `line2_horizontal` | 4 |
| `segment2_relation` 0 | `segment2_contains` | 6 |
| 1 | `segment2_reported_dimension` | 8 |
| 2 | `segment2_coincident` | 8 |
| 3 | `segment2_parallel` | 8 |
| `line2_intersection` | `line2_intersection_projection` | 8 |

Handle the `Point`, `Parallel` and `Coincident` variants of
`Line2IntersectionProjection` separately. Only orientation and
reported dimensions return signed integers. The remaining predicates
return Booleans. A collapsed line or a segment without a direction
in a parallelism test gives −3.

[C callers](../crates/comparisons/cpp/exactcore_oracle.h) now supply
a coordinate count before each input pointer. The two relation
functions retain the selectors above. Switch to
`ec_line2_intersection_projection` and read the output only on status
zero. The [integration notes](../crates/comparisons/INTEGRATION.md#planar-line-and-segment-observations)
detail the native discrepancies and the retained fixture layout.

## Linear comparison projections (2026-12-28)

Import vector and square matrix queries from the standalone comparison
crate's [linear module](../crates/comparisons/src/linear.rs). Append
`_projection` to `vector_dot`, `vector_binary`, `vector_cross3`,
`vector_norm`, `matrix_binary` and `matrix_transpose`. Replace
`LinearBinary` with `VectorBinary` or `MatrixBinary`. Only matrices
accept multiplication. Handle `Result<_, OracleError>` for all eight
queries.

Replace `matrix_determinant` with `bareiss_determinant_projection`
and `matrix_adjugate` with `bareiss_inverse_projection`. Read
`reported_determinant` and `output_block` separately. A finite
observation can lose bits or reflect a native pivot error. Use exact
matrix operations for invertibility and inverse checks.

[C callers](../crates/comparisons/cpp/exactcore_oracle.h) use the
same names prefixed with `ec_`, pass dimensions as `size_t`, supply
scalar destinations and check status before reading any output.
See [the examples and limits](../crates/comparisons/INTEGRATION.md#linear-projections).

## Decimal comparison results (2026-12-27)

C callers of the standalone comparison oracle now pass an
`OracleTextReceiver` to every text-producing query. Replace destination
buffers and lengths with a callback and context. Copy the supplied
byte ranges during the callback. One call delivers both components
of a pair. Return zero to accept. A nonzero query status means the
caller must discard the result. See the
[C declarations](../crates/comparisons/cpp/exactcore_oracle.h).

Rust callers receive the same string shapes. Embedded NULs now
follow each query's invalid-input path. Handle −5 for a refused
allocation and −6 for an unrepresentable native size on text queries.
The 65,535-byte payload limit is gone. The native decimal conversion
still requires its buffer length to fit a signed C++ integer.

## Sturm comparison queries (2026-12-27)

In the standalone comparison crate, handle the `Result` from
`polynomial_root_count` and `polynomial_root_count_interval`. Match
`RealRootCount::Finite(n)` or `RealRootCount::Infinite` on success.
The zero polynomial has one distinct root on a singleton. Integer
bounds now retain all 64 bits. Empty coefficient lists and reversed
bounds return errors.

Replace `polynomial_isolate_roots` with
`polynomial_root_interval_projections`. Destructure each pair as
`[lower, upper]`. Projected endpoints can coincide across distinct
roots and can lose containment. The zero polynomial returns error
status −7. A successful empty list means no real roots.

C count callers must handle −7 for infinity and other negative values
as failures. Replace `ec_polynomial_isolate_roots` with
`ec_polynomial_root_interval_projections` and provide a reservation
callback and context as specified in the
[header](../crates/comparisons/cpp/exactcore_oracle.h).
Keep the callback's buffer alive until return. Commit only on zero.

## Empty-circle comparison oracle (2026-12-27)

Use `empty_circle_triples` in the standalone comparison harness in
place of `delaunay_dt4`. Its output can contain overlapping triples.
Index order and the treatment of duplicate sites are unchanged.

C callers now pass a receiver and context to `ec_empty_circle_triples`
instead of supplying a worst-case output buffer to `ec_delaunay_dt4`.
The receiver gets a borrowed array and an index count. Copy the result
during the call. Accept only status zero, including when an empty
result skips the receiver. See the [handoff and failure rules](../crates/comparisons/INTEGRATION.md#empty-circle-triples).

## HyperDRC check names and distance arguments (2026-12-27)

Use the same selectors in explicit CLI plans, Rust calls and built-in
capability profiles. The default plan keeps all 160 checks in order.

| Removed selector and `Check` variant | Use instead |
| --- | --- |
| `drill-copper-clearance` / `DrillCopperClearance` | `drill-to-copper-clearance` / `DrillToCopperClearance` |
| `net-spacing` / `NetSpacing` | `different-net-spacing` / `DifferentNetSpacing` |
| `registration-tolerance` / `RegistrationTolerance` | `layer-registration-tolerance` / `LayerRegistrationTolerance` |

The `--registration-tolerance` rule value still sets the physical
tolerance. Only the name passed to `--check` changes. Built-in profile
revision 2 uses `layer-registration-tolerance` in the enforcement table.
Regenerate policy digests and release evidence for those profiles.
Review finding identifiers and waivers bound to the policy digest.
External registries can still declare their own identifiers.

Drop the final area argument from `gold_finger_drill_keepout_readiness`
and `testpoint_copper_clearance_readiness`. Both measure distance and
include tangency. Neither used the area threshold.

## HyperDRC sampled widths and report allocation (2026-12-27)

Regenerate readiness reports and review waivers for check version 25.
For sampled arcs and cubic Béziers, a subnormal squared chord length
or half-width can change the stroke even when all four corners remain
distinct. These cases now use a native strip on the sampled endpoints.
Sampling still has no certified error bound against the original curve.

Handle `PcbGeometryCause::Reservation` when constructing profiles or
requesting polygon and violation reports. Retry a failed drawing from
the native owner. If aggregation itself failed, rebuild the owner from
its inputs before retrying the query.

## KiCad track range and sampled graphics (2026-12-27)

Recompute HyperDRC readiness reports and waivers for check version 24.
Update exhaustive matches on `TrackLoadFailure`. Remove the finite
adapter case `UnsupportedGeometry`. Handle `EmptyMaterial` if a positive
width unexpectedly produces no native material. Straight tracks whose
width or endpoints round together can now load. Request drawings via
`PcbRegionExt::try_to_multipolygon` and handle its error separately.
This also applies to native line strips whose corners coincide after
rounding. Native geometry retains its exact endpoints and width.

Check `arc_line_polygons` and `bezier_line_polygons` results before use.
If all chords of a nonconstant span vanish during sampling, the entire
request now returns one failed polygon. A constant cubic still contributes
no strokes.

For KiCad graphics, fix invalid arc triples and incomplete cubic chains.
Selected footprint curves can now return a path-qualified geometry error
from the loader. Check board and custom-pad profiles before use. The
first exact cubic control anchors the footprint feature, which can move
a finding near a threshold. See the [sampling limits](../crates/hyperdrc/src/kicad/README.md#sampled-graphics).

## HyperDRC report coordinates and copper features (2026-12-27)

Pass an iterator of `&PcbRegion` to `paste_overhang_from_features` and
`solder_mask_expansion_from_features`. For an existing slice of references
use `regions.iter().copied()`. Arrays of references can be passed by value.
Preserve source order and include all copper features on the paired face.
Inward offsets still require a union for multiple inputs.

Include `cause` when constructing `PcbGeometryUncertainty`. Use `None`
for a diagnostic without a typed cause. Inspect `PcbGeometryCause` for
the coordinate index and scalar problem or the failed reservation.
`Error::source()` exposes the original error.

Required native point markers now use checked nearest-even rounding.
Recheck saved findings and waivers. Inconclusive rounding can now
produce a blocking `geometry-uncertainty` finding. A corrected marker
can affect quantized evidence when it moves across a grid boundary.

## Gerber Job dimensions (2026-12-27)

Handle `FabricationPackageError::UndecidedJobExtent` when a linear
exterior cannot be ordered. The diagnostic retains the field, exterior
vertex, refinement need and decision stage. Inspect `Projection` for a
scalar error such as overflow and `InvalidDimension` for a length that
rounds to zero. Curved exteriors still omit `Size`.

Regenerate packages and releases from their semantic source. CAM replay
checks layer thicknesses and the board total for consistent rounding.
Bundle verification reprojects the semantic dimensions and checks the
ordered stackup. See [Gerber Job dimensions](../crates/hypercircuit/docs/manufacturing-release.md#gerber-job-dimensions).

For scalar callers requiring a correctly rounded finite binary64 result,
use `Real::to_f64_rounded(min_precision)` and handle signed underflow to
zero when the domain requires a nonzero length.

## Hypercircuit fabrication inventory and CAM replay (2026-12-27)

Use `FabricationIntegrityIssue::Manifest` to inspect the schema family
or revision rejected by `FabricationManifest::verify_files` or
`FabricationPackage::verify_integrity`. A missing required copy now
reports `MissingManifest`. Encoding failure reports `ManifestEncoding`.
Reserve `ManifestBytesMismatch` for a differing copy.

Match `FabricationCamRoundTripIssue::Integrity(issue)` for manifest
failures, including missing and duplicate copies. Decode errors carry
`FabricationIntegrityIssue::Manifest(FabricationManifestError)`.
Each extra manifest contributes one issue. Replace text searches on
the former CAM `Manifest` variant with `ProfileInventory`, `OutputUnit`
or `TestPointInventory` for the corresponding cross-file findings.

Rebuild a stale report from the matching board. Release replay requires
one fabrication manifest, the semantic PCB identity, matching catalog
roles for the complete bundled fabrication directory and consistent
integrity and omission counts. The fabrication and release formats
remain at versions 10 and 1. See the [verification boundaries](../crates/hypercircuit/docs/manufacturing-release.md#fabrication-evidence).

## Hyperpath midpoints and Hypercircuit board arcs (2026-12-27)

Call `ExplicitCircularArc::midpoint()` for the point halfway along a
directed arc. A full turn reaches its antipode. An unknown cached sweep
class alone does not preclude construction. Handle
`ArcMidpointError::Uncertified` with the original start, end and chord
decisions, and `Arithmetic` with the underlying Hyperreal problem.

For KiCad PCB export, remove matches on
`KiCadExportOmission::CircularRouteArc`. A full copper turn writes two
tracks. Its `.mid` coordinates describe their common endpoint and
`.quarter` and `.three_quarter` describe the two through points.
Reimport creates a route per track. Keep the native model for route
identity and exact geometry.

Handle `KiCadExportError::ArcMidpoint` for construction failures and
`ProjectedArc` for a lost or reversed decimal turn. Only the latter
calls for retrying the same arc with more decimal places. Both apply
to copper and board contours. Class resolution now preserves
`NetClassResolutionError` through `NetClassResolution` in place of the
generic PCB `InvalidDesign`. Remove matches on `NonFiniteScalar` from
both KiCad PCB and LCEDA export. Decimal failures carry their field
and cause in `DecimalProjection`. LCEDA still reports omitted route arcs.

## Hypercircuit native schemas (2026-12-27)

Use `SemanticDocument::from_json` and `DesignHistory::from_json` directly.
The checked readers accept semantic documents v30 and editor histories
v15 containing a v30 document. Removed both `from_json_migrating` methods,
migration step and report types, and the minimum migratable versions.

Regenerate older documents from authored circuit and layout data. Supply
the design revision, explicit shared drawings and placement references,
typed bundle members, model transforms and directed contours. For an
existing history preserve the replay base, log and reversible stacks.
If those records are unavailable, start a new history from a validated
snapshot and discard stale edits. Changing a version tag cannot recover
missing evidence.

The `legacy_csgrs` module and its exports have been removed. Author device
models, terminal bindings, land patterns and pin-to-pad mappings explicitly.
A captured geometry claim cannot supply circuit connectivity.

Regenerate fabrication manifests from the source board and materialization.
`FabricationManifest::from_json` requires v10 with explicit Gerber revisions,
test points, their count and connectivity omissions. An incomplete record
can fail JSON decoding before version checking. Verify the files separately.

Remove matches on `FabricationPackageError::NonFiniteDrill` and
`KiCadSchematicExportError::NonFiniteScalar`. Both exporters report
`Projection` with the field and cause. Handle invalid drill dimensions
through `FabricationPackageError::InvalidDimension`.

## Hypercircuit CLI and HyperDRC finding IDs (2026-12-27)

Replace `hypercircuit release DESIGN OUTPUT` with
`hypercircuit release build DESIGN OUTPUT`. The release subcommand is
required. Replace `hypercircuit ir` with `hypercircuit snapshot`, keeping
the design selector and optional `--out` argument.

In HyperDRC finding exports, use the display ID wherever a geometry-hash
field used to repeat that ID. Preserve repeated findings. Select columns
by name because removing the duplicate shifts later positions.

| Output | Where to read the display ID |
| --- | --- |
| JSON Lines | `violation.id` |
| SQLite | `findings.id` via the nonunique `idx_findings_id` index |
| Arrow IPC and Parquet | `id` on finding rows |
| SARIF | `properties.hyperdrcId` or `partialFingerprints.hyperdrcStableId` |
| GitHub annotations and JUnit | `id` in the annotation or failure body |
| HTML | `data-finding-id` on the finding card |
| GenCAD review | First value after `FINDING` |
| IPC-D-356 review | `ID` on `FINDING` and `DIFF_FINDING` |
| IPC-2581 review | Annotation `id` attribute |

Write a fresh SQLite file if the report tables differ from the current
definitions. The writer rejects mismatches before replacing rows.
The separate evidence digest, baseline and waiver-stub `geometry_hash`
fingerprints and review metadata retain their meanings. None of these
keys proves equality of exact geometry.

## Planar box intersection (2026-12-27)

Replace `hyperlimit::classify_aabb2_intersection_with_facts(a, b, c, d, first, second, policy)`
with `hyperlimit::classify_aabb2_intersection(a, b, c, d, policy)`.
Remove the two `aabb2_facts` calls if they only supplied those arguments.
The classifier and `aabb2s_intersect` now skip the separate structural
scans. Keep explicit calls for consumers that inspect the snapshots.
Recompute them if the corners change. Continue to check the returned
certainty before using a relation as proof.

## Native HyperDRC check inputs (2026-12-27)

For the following functions in `hyperdrc::checks`, drop the
`_with_grid` suffix and omit the unused source grid.

| Function | Argument to remove |
| --- | --- |
| `board_outline_self_intersection_readiness`, `board_outline_notch_readiness` | Last |
| `board_outline_duplicate_readiness`, `board_outline_nesting_readiness` | Last |
| `board_outline_cutout_clearance`, `chassis_stitching_readiness` | Last |
| `drill_to_copper_clearance` | Third, after the sidecar drills |

Keep the grid for `board_outline_drill_clearance_with_grid`. It can
establish whether a rectangular containment shortcut applies.

For `paste_overhang_from_features` and
`solder_mask_expansion_from_features`, remove the aggregate region
between the copper layer name and the feature slice. Pass all the
copper features for that face. An empty slice means the face is bare.
If the layer is unavailable, report that failure before calling the
check. For a single region use `paste_overhang` or `solder_mask_expansion`.

## Weighted quadratic promotion (2026-12-27)

For a `hypercurve::RationalQuadraticBezier2` named `span`, replace
`RationalBezier2::from(span)` and the corresponding `.into()` with
`RationalBezier2::try_from(&span)?` in a function returning
`CurveResult`. The borrowed conversion preserves the parameter,
weight signs and available circle evidence. It leaves `span` available
for retry after `CurveError::StorageUnavailable` or interrupted work.
Successful conversion alone does not rule out a denominator zero
inside the interval.

## Rational Bézier similarities (2026-12-27)

`hypercurve::RationalBezier2::transform_similarity` returns
`CurveResult<RationalBezier2>`. In a function returning `CurveResult`,
use `let image = span.transform_similarity(&map)?;` before evaluating
or composing the image. A certified similarity preserves the source
parameter, including the direction of a reversed chart. Transporting
its control net and retained circle contacts can still fail.

Handle `CurveError::StorageUnavailable` separately from a work refusal
in `CurveError::UncertainFiniteCurveProjection`. Retry with the original
span after resources are available. A failed transform produces no
image. SVG callers should match `SvgError::Exact` for a blocked rational
span transform or an error from exact similarity dispatch.

## Batched fiber root counts (2026-12-27)

`hypersolve::count_bivariate_fiber_roots_at_algebraic_parameter_intervals`
returns `Result<Vec<AlgebraicFiberRootCountReport>, TryReserveError>`.
Propagate the outer error if the report table or initial Sturm cache
cannot be reserved. On success, inspect each report in input order.
A later cache growth failure gives the affected interval
`StorageUnavailable` and no root count. Other intervals can still
have valid counts. A caller that needs all counts must withhold the
combined result on any such failure.

## Selected-root signs (2026-12-27)

`hypersolve::sign_at_selected_root` and `sign_at_selected_tuple`
return `Result<Option<Ordering>, UncertaintyReason>`. Match
`Ok(Some(order))` for a certified sign. Only `Ok(None)` permits a
different proof, subject to the caller's evidence requirements.
A root query still requires an independently certified singleton.
For an exact point witness, evaluate the predicate at that point.
A tuple query substitutes point witnesses before signing at most
one unresolved axis.

Propagate `Err(StorageUnavailable)` and `Err(BudgetExhausted)` through
the enclosing operation. Do not use `.ok().flatten()` or cache a
refusal as a fact about the selected root. Retry with the original
inputs when resources are available.

## Ordered-field storage (2026-12-27)

Implement `OrderedFieldPolynomialContext::storage_error` for every
coefficient field. Convert the supplied `std::collections::TryReserveError`
to the field's storage failure without allocating or charging arithmetic.
Propagate that failure through root counts, signs and isolation. A refused
reservation cannot justify switching from Bernstein subdivision to Sturm
isolation. The field still owns allocations inside its operations and
coefficient clones.

## Integer GCD ownership (2026-12-27)

`Rational::gcd_magnitudes` returns `Cow<'a, BigUint>` tied to both
operands. Use `gcd.as_ref()` for division and `*gcd` for value
comparisons. Use `gcd.into_owned()` before replacing an operand or
keeping the result past its lifetime. A zero operand or a pair of
nonzero u128 values where one divides the other permits borrowing.
The nonnegative divisor and the convention gcd(0, 0) = 0 are unchanged.

## Homogeneous polynomial composition (2026-12-27)

Handle the outer `Result` from Hypersolve’s
`compose_univariate_polynomial_linear_fractional`. Propagate
`PolynomialProofError::BudgetExceeded` with its original receipt or
`PolynomialProofError::StorageUnavailable` before inspecting the
optional row. Hypercurve now propagates either failure at all four
call sites. The performance atlas counts only a produced row.

`Ok(None)` means the input was empty or the degree remained
undecided. A nonempty zero polynomial gives `Ok(Some(vec![Real::zero()]))`.
For a row of length `n + 1`, composition clears the denominator
to power `n`, including any high zero coefficients in that count.
Keep the original denominator guard when selecting roots. For
example, substituting `(x + 1)/(x + 1)` into `t² − 2` gives
`−(x + 1)²`, whose only zero is excluded from the fraction’s domain.

## Rational denominator clearing (2026-12-27)

Keep the slice of references alive while consuming
`Rational::clear_common_denominator_slice(&refs)`. It now returns
`impl ExactSizeIterator<Item = Rational>`. Call `.len()` for the
remaining count. Pass the iterator directly to `extend` or `map`.
Reserve destination storage first where allocation failure must
be reported. Hypercurve now fills its checked scalar row directly.
The common scale still includes every stored denominator, even
if the caller consumes only a prefix.

## Affine restriction and Bernstein enclosures (2026-12-27)

Handle the reservation error on both Hypersolve pullbacks.

- `polynomial_restrict_to_interval` returns
  `Result<Vec<Real>, TryReserveError>`.
- `trivariate_restrict_to_box_bounds` returns
  `Result<TrivariatePolynomial, TryReserveError>`.

Propagate the error before consuming the polynomial. A zero-width
interval still produces a constant with its original padding.
Descending bounds preserve traversal. Hypercurve callers preserve
`StorageUnavailable` when a restriction, control row or column fails.
Only a completed inconclusive sign test permits a stronger proof.

## Bernstein sign work and storage (2026-12-27)

`rational_interval_bernstein_strict_sign` now returns
`Result<Option<RealSign>, PolynomialProofError>`. Use
`PolynomialProofError::StorageUnavailable` for a failed reservation
and keep the receipt in `PolynomialProofError::BudgetExceeded`.
Only `Ok(None)` allows a stronger sign test. It does not establish
a zero. A direct hull certificate still needs no refinement units.

Allow one `RootRefinement` unit per attempted midpoint split of
both interval bounds together. In Hypercurve, include each
enclosure pass and any subsequent exact fiber splits in the
operation budget. Retrying after a denial requires a fresh scope.
The outer Bernstein root report table still uses `TryReserveError`.

## Bernstein storage failures (2026-12-27)

`subdivide_bernstein_univariate_polynomial_interval_roots` returns
`Result<Vec<BernsteinSubdivisionReport>, TryReserveError>`. Handle
the batch reservation before reading any rows. Within a successful
batch, check each report. `StorageUnavailable` discards the entire
partition for that row, including any point witnesses. Other rows
retain their own outcomes. The single-expression entry point still
returns one report directly.

`rational_interval_bernstein_strict_sign` returns
`Result<Option<RealSign>, TryReserveError>`. Only `Ok(Some(sign))`
certifies a strict sign. On `Ok(None)`, a caller may try a stronger
proof. Propagate `Err` as a storage failure. Hypercurve does this
before considering further selected-fiber refinement.

## Bernstein subdivision work (2026-12-27)

Handle `BernsteinSubdivisionStatus::BudgetExhausted` on the
single-expression and active-equality subdivision paths. Each
attempted midpoint split costs one `RootRefinement` unit.
`max_depth` counts splits on a single branch. The work receipt
counts them across all branches and rows in the scope.

A depth stop retains a partition with unresolved leaves. A denied
split or observed cancellation clears the interrupted row, including
endpoint witnesses. Retry the original interval in a fresh scope.
An empty cell excludes interior roots only. Check separate point
witnesses before excluding its endpoints.

## Root isolation and signed square roots (2026-12-27)

Handle `BudgetExhausted` in `RootIsolationStatus`,
`IsolatedRootRefinementStatus`, `AlgebraicRootRepresentationStatus`
and `AlgebraicRootSquareRootStatus`. A work denial or cancellation
interrupts even a point replay. Inspect the work receipt for the
cause and retry in a fresh scope.

- Repeat interrupted Sturm isolation from the source equation.
  Its empty interval vector establishes no root count. Replaying
  that report preserves the failure. Earlier completed rows remain
  available in the isolation batch.
- Conversion runs after isolation. When isolation exhausts the
  shared scope, conversion cannot publish any pending represented
  roots. Retry with a complete census.
- An interrupted refinement keeps the original interval and
  accepted step count. It supplies no replacement. Reaching
  `max_refinement_steps` can still yield a valid bracket wider
  than the requested width.
- Retry a signed square root with the original selection and
  branch. A decreasing map may need work to exclude an unowned
  root before reversing the bounds.

## Comparing selected roots under a work budget (2026-12-27)

Handle `AlgebraicRootComparisonStatus::BudgetExhausted` in direct,
refining and difference comparisons. Stop the current search and
inspect the enclosing work receipt for the denied resource or
cancellation. Retry with the original selections in a fresh scope.
A field can retry with the same generator.

Use the final comparison status to decide whether an order is
available. A difference report may retain a completed refinement
pass even when subtraction was denied. A failed left bisection
can leave the right history empty. Reaching the configured round
count alone still permits a difference proof. A zero work allowance
still permits comparisons with no new charges.

## Affine proofs for selected roots (2026-12-27)

Handle the outer `Result` from `translated_algebraic_root_difference`
and `algebraic_root_affine_relation` before inspecting the optional
certificate. Propagate `StorageUnavailable` and `BudgetExhausted`.
Retry with fresh resources. Only `Ok(None)` leaves the caller free
to try another proof in this attempt.

The translation certificate gives `left - right`. Negate it to get
the offset from left to right. The affine certificate already gives
the scale and offset for `right = scale * left + offset`. A missing
certificate leaves that equation open. It can also indicate invalid
input, so keep the original isolators and their validation evidence.

## Isolated Bézier parameter transfer (2026-12-27)

When evaluating or replaying a rational point, retain its source
definition until the operation succeeds. Transferring an isolated
parameter into a solver proof can now report `StorageUnavailable`
for the defining equation or `BudgetExhausted` for interrupted work.
Retry from that source with fresh resources. Neither failure proves
that the parameter has no exact witness or that the point is a pole.

An admitted isolator can still identify an exact root without a
standalone scalar. A linear witness, when available, supplements
the equation and bounds. The original denominator guard still applies.

## VTM header flags (2026-12-27)

With Voxelis's `vtm` feature, use `voxelis::io::Flags` for the header
word. Its encoding constants and the `bits`, `from_bits`,
`from_bits_retain`, `from_bits_truncate` and `contains` methods remain
available in constant expressions. Use `from_bits` to reject reserved
bits before choosing a decoder.

Import `bitflags::Flags as _` from bitflags 2 for name lookup,
`iter`, `iter_names`, and the other named set operations. These trait
methods run at runtime. For constant empty and full VTM 1.0 masks,
use `Flags::NONE` and `Flags::COMPRESSED`. The wire encoding is unchanged.

## Native base witnesses (2026-12-27)

Match the result of `RecursiveQuadraticField::base` before using a
new field. The source order fixes the axis order of both squared speeds.

- `Decided(Some(field))` admits the tuple. An axis without a compact scalar
  witness keeps its original equation and isolating interval.
- `Decided(None)` rejects a rank mismatch or invalid local selection evidence.
- `Uncertain(StorageUnavailable)` reports a refused witness table or
  compact equation copy. `Uncertain(BudgetExhausted)` reports stopped work.
  Propagate the reason and retry with fresh resources if appropriate.

The caller still establishes isolation and nonnegative squared speeds.
The constructor consumes the tuple and tensors on every path. Keep
their defining data if another attempt may be needed.

## Selected polynomial export (2026-12-27)

Match the error from `SelectedPolynomialDefinition::from_values` as
`SelectedPolynomialExportError`. Its `NodeLimit(SelectedPolynomialNodeLimit { limit })`
variant means the graph needs more distinct records than the inclusive
limit allows. Repeated references to the same value count once.

`StorageUnavailable` means a buffer could not be reserved. Raising
the record limit alone does not address that failure. Both errors
leave the original values available for retry. Replay continues to
report an oversized input through `SelectedPolynomialReplayError::NodeLimit`
and a refused graph or coefficient copy through
`Classification::Uncertain(UncertaintyReason::StorageUnavailable)`.

## Positive coefficient scaling (2026-12-27)

Implement `OrderedFieldPolynomialContext::normalize_positive_scale` with
a return type of `Result<(), Self::Error>`. Apply one strictly positive
factor to the entire polynomial or leave every coefficient unchanged
when the simplification is unavailable. Both outcomes return `Ok(())`.
If workspace reservation fails, keep the original tuple and propagate
the error before counting roots, taking a remainder or signing a value.

`RecursiveQuadraticValue::normalize_positive_scale` now returns
`Result<(), std::collections::TryReserveError>`. At a classification
boundary use `hypersolve::classification::coefficient_storage` to report
`UncertaintyReason::StorageUnavailable`. The same input can be retried.
Arithmetic on selected polynomial values reports refused coordinate
rows through `SelectedPolynomialArithmeticError::StorageUnavailable`.

## Selected source unions (2026-12-27)

Match `Classification` before unpacking the result of
`hypersolve::recursive_quadratic_field::recursive_quadratic_source_union`.
On success the tuple still contains the ordered sources, the first
operand’s axis map and the second operand’s axis map. Repeated entries in
either operand can point to the same axis.

`RecursiveQuadraticField::retained_root_value` now returns
`Classification<Option<RecursiveQuadraticValue>>`. A decided `None`
means this field did not supply an image. Only that outcome permits an
alternative proof. Propagate `StorageUnavailable` and `BudgetExhausted`
before trying another field. The original selections remain usable for
retry in a fresh scope.

## Recursive scalar witnesses (2026-12-27)

Use `RecursiveQuadraticValue::cached_real_witness()` to borrow an
already proved scalar as `Option<&Real>`. This replaces
`real_witness().get()`. A vacant cache says nothing about whether
the value has a scalar representation. To attempt exact reconstruction
and retain a successful result, use
`exact_real_value_with_retained_witnesses()`.

The coordinate storage and its cache are internal. Use
`extension_coefficients()` to borrow the retained and radical
coefficients of an extension. Use `shares_storage()` to check
whether two values share one allocation. Independent allocations
may represent the same number. For an exact equality proof by stored
structure or scalar witnesses use `is_stored_equivalent_to()`.
A false result leaves equality open.

## Recursive field inputs (2026-12-27)

Read the defining data of a `RecursiveQuadraticBaseField` through
`sources()`, `source_real_witnesses()`, `first_speed_squared()` and
`second_speed_squared()`. The first two return slices in tensor axis
order. Each speed accessor borrows its polynomial. Use `source_box`
for refined brackets.

To change a source or speed, call `RecursiveQuadraticField::base`
with the new ordered tuple and both matching radicands. The constructor
checks dimensions and local selection evidence, derives fresh witnesses
and starts with an empty refinement cache. The caller still establishes
isolation for interval selections and validity of the speed radicands.
Construct dependent values in the new field. A clone shares the original
field and its refinement progress.

## Root refinement and field enclosures (2026-12-27)

For a one-shot request use `hypersolve::refine_source_bounds` in
place of `refined_represented_root`. Match `Classification` on both
`RepresentedRootRefinement::new` and `refine_to`. The latter borrows
the latest committed bracket. A refusal leaves the owner ready to
retry the same cumulative target in a fresh scope.

The refinement and difference comparison reports borrow unchanged
operands. Keep both inputs alive while using the report. Read
`refined_left` and `refined_right` through dereference or `as_ref()`.
The fields use `Cow` to own newly refined selections. A refused
history or selection copy gives `StorageUnavailable` without an order.

Construct the base with `RecursiveQuadraticField::base`. The refinement
cache is private. Handle the result of `base.source_box(steps)` before
using any axis. Use `value.interval(steps, None)` for default coefficient
bounds or `value.interval(steps, precision)` in place of
`interval_with_coefficient_precision`. The projective scalar still takes
only the step count. Both interval queries now return
`Result<RealInterval, UncertaintyReason>`. An unavailable enclosure
gives `Unsupported`. Propagate storage and work failures before trying
a different proof.

`bounded_or_exact_real_witness_sign` now returns
`Classification<Option<RealSign>>`. Only a decided `None` permits a
fallback. A refused sign cannot authorize an approximate terminal.

## Selected root comparison and source boxes (2026-12-27)

Use `hypersolve::represented_order(left, right)` in place of
`represented_strict_order`. For equality, replace
`represented_roots_strictly_equal` with
`represented_order(left, right).map(Ordering::is_eq)`. Only
`Classification::Decided(false)` proves a mismatch. Propagate work and
storage failures before considering another proof.

For a `RecursiveQuadraticValue`, call
`interval_over_source_box(sources, precision, use_real_witnesses)`.
Pass `true` for the former two-argument behavior. Pass the previous
third argument when replacing `interval_over_source_box_with_witnesses`.
Handle `Result<RealInterval, UncertaintyReason>` before using the bounds.

Both `sign_over_source_box` and
`sign_over_progressively_refined_source_box` return
`Classification<Option<RealSign>>`. A decided `None` permits further
proof. A refused comparison, allocation or work charge reported by
these queries must stop the caller.

## Exact point equations (2026-12-27)

`hypersolve::AlgebraicRootRepresentation::from_exact_value(&value)`
returns `Result<AlgebraicRootRepresentation, TryReserveError>`. Propagate
the error with `?` when the caller accepts a reservation failure. In a
predicate, use `hypersolve::classification::coefficient_storage` to
preserve `UncertaintyReason::StorageUnavailable`. When mapping an
optional witness, call `.transpose()?` before testing for absence.

The ascending row has two slots for a rational or general exact
coefficient and three for a nonconstant quadratic normal form. Keep
the interval and witness with the row. The two conjugates can have
the same equation. A refused row leaves the input available for retry.

## Bivariate specialization and finite fibers (2026-12-27)

Handle the `Result<Vec<Real>, TryReserveError>` from three functions in
`hypersolve::bivariate_arithmetic`. For a grid representing
`P(x, y) = Σ a[i][j] xⁱ yʲ`, each result lists coefficients in ascending
order, including stored high zeros.

| Call | Polynomial returned | Number of coefficients |
| --- | --- | --- |
| `bivariate_specialize_first(&p, &x)` | `P(x, Y)` | Longest row length, or zero for an empty grid |
| `bivariate_specialize_second(&p, &y)` | `P(X, y)` | Stored row count |
| `bivariate_second_parameter_coefficient(&p, j)` | Coefficient of `Yʲ` in `P(X, Y)` | Stored row count |

Missing entries contribute zero. Propagate a refused output allocation
before using the row. The source remains available for retry.

Remove match arms for `BivariateTopologyError::RepeatedComponent` and
`BivariateTopologyError::BoundaryComponent`. Read the defining exponents
from `repeated_factorization()` when reduction was required. Horizontal
boundary branches appear in the closed fibers and slabs. A point query
on a whole vertical interval still returns `VerticalComponent`. Use
`vertical_components()` for those intervals.

## Polynomial derivatives and rational tangents (2026-12-27)

Handle the `Result<Vec<Real>, TryReserveError>` returned by
`hypersolve::bivariate_arithmetic::polynomial_derivative`. For ascending
powers the output omits the constant slot and keeps explicit high zeros.
An empty or constant input succeeds with an empty derivative. A refused
row leaves the input available for retry.

For a single rational coordinate use
`polynomial_quotient_derivative_numerator(&n, &w)?` in the same module.
It computes `N′W − NW′` in ascending powers. The derivative divides by
`W²` only where the original denominator is nonzero. Keep the original
domain and pole checks even if the numerator vanishes identically.

Root selection, transported images, vertical multiplicity proofs and
curve tangents report unavailable coefficient storage to their callers.
Retry from the original data. A missing row establishes neither a
stationary point nor a failed intersection.

## Certified Sturm queries and signed square roots (2026-12-27)

Use the checked operations directly. Each returns a `Result` with
`hypersolve::SturmError`.

| Former call | Current call | Successful result |
| --- | --- | --- |
| `UnivariateSturmSequence::new` | `UnivariateSturmSequence::from_coefficients` | A chain for a nonzero polynomial in ascending powers |
| `chain.classify_point` | `chain.evaluate_at` | Root membership or the variation count at a nonroot |
| `chain.count_distinct_roots` | `chain.root_count` | Distinct roots in `(lower, upper]` for caller-ordered bounds |
| `certify_univariate_polynomial_nonnegative` | `prove_univariate_nonnegativity` | Whether the polynomial is nonnegative on the closed interval |

A repeated root counts once at the upper endpoint and is excluded at
the lower endpoint. The zero polynomial is nonnegative but has no
finite root census. Only `Ok(false)` establishes a negative value.
Match `StorageUnavailable` separately from `Undecided` and invalid
input. A refused sign split, selector copy or image row also returns
`StorageUnavailable` from the signed square-root operation. Retry
from the original selection.

## Square-free reduction and primitive fibers (2026-12-27)

Use `hypersolve::square_free_part` for ascending coefficient rows.
It replaces `root_isolation::square_free_for_proof` and now returns
`Result<Vec<Real>, root_isolation::SturmError>`. A successful zero
row represents zero and supplies no certificate of finitely many roots.
For nonzero input, retain the original equation for multiplicity and
the isolator for root selection.

`primitive_bivariate_fiber_component_exact` also returns a result
with `SturmError`. Its normalized equation omits common factors in
the retained parameter. Track whole fibers from those factors
separately when the original zero set matters.

Match `StorageUnavailable` before considering another proof.
`Undecided` leaves the arithmetic open. Check the enclosing work
scope before using a fallback or publishing a reduced carrier.

## Exact polynomial proofs (2026-12-27)

Handle `hypersolve::PolynomialProofError` wherever a factor search
previously returned `trivariate_arithmetic::AxisFactorError`. Match
`BudgetExceeded(receipt)` to retain the work denial and
`StorageUnavailable` for a refused row. Use `reason()` at a
classification boundary.

`divide_univariate_polynomial_exact`,
`greatest_common_divisor_univariate_polynomials_exact`,
`trivariate_axis_content` and `trivariate_divide_axis_content` now
return a result around the optional proof. Only `Ok(None)` permits
a different proof strategy. A resource failure invalidates the
attempt, including earlier deflations and completed tensor fibers.

Replace `divide_bivariate_polynomial_exact(&p, &q)` with
`p.exact_quotient(&q)`. Match the returned `Classification`.
A predicate decline leaves divisibility open. Propagate work or
storage refusals before trying any other strategy.

## Bilinear proposals and tensor lifts (2026-12-27)

Handle `AxisFactorError` from `bivariate_bilinear_factorizations_bounded`
and `rational_multi_affine_lift_scale` before using the factor list
or optional scale. A resource failure invalidates the whole attempt,
including any pairs already proved. Retry from the original inputs.
An empty successful list leaves irreducibility open.

Handle `TryReserveError` before matching the optional value from
`exact_rational_polynomial_root`, `bivariate_bilinear_factor_from_roots`,
`trivariate_axis_lift_degree`, `trivariate_axis_lift_power_slice`,
`trivariate_axis_lift_taylor_slice` and
`rational_multi_affine_lift_factor_coefficients`. Only `Ok(None)`
permits the caller to continue with another proposal strategy.

## Tensor axis division and square proofs (2026-12-27)

Match `AxisFactorError` from `trivariate_divide_linear_axis_factor`
before inspecting the optional quotient. Only `Ok(None)` permits
`trivariate_normalize_and_divide_linear_axis_factor` to remove shared
content and try again. A failed proof can leave divisibility open.
Retry a resource failure from the original tensor and factor.

Handle `TryReserveError` first when slicing, specializing or rebuilding
an axis with `trivariate_axis_bivariate_coefficients`,
`trivariate_linear_axis_coefficients`, `trivariate_specialize_axis_bivariate`
or `trivariate_from_axis_bivariate_coefficients`. The same applies to
`bivariate_exact_square_root`. The inner option retains each operation's
geometric or algebraic decline. Use `zero_trivariate_coefficients`
in place of `try_zero_trivariate_coefficients` and handle the reservation
result directly.

## Common components and diagonal division (2026-12-27)

Match the `Classification` returned by `divide_bivariate_system_component`
and `deflate_bivariate_parameter_diagonal_exact` before inspecting the
optional residual. An ordinary decline gives no new quotient. A refused
row or exhausted work scope discards earlier progress. Retry from the
original equations. A returned residual certifies the divisions made
and does not establish that every common factor was removed.

Propagate `TryReserveError` from `rational_parameter_component_support`,
`parameter_component_union_support` and `merge_parameter_component_support`.
Only a successful call can report an absent support. Keep the original
denominator guards, parameter ranges and selector predicates for replay.

## Separable products and native spline spans (2026-12-27)

Propagate `TryReserveError` from `bivariate_outer_product`,
`bivariate_tensor_product` and `bivariate_parameter_difference`
before testing a coefficient or recording a contact. The outer
product reserves the full rectangle before multiplication. The tensor
product fills one row at a time. Both retain stored zero coefficients.

When matching `BsplineKnotSpanSubstitutionStatus`, handle
`StorageUnavailable` as a retryable failure of basis expansion.
HyperBREP preserves that status in `GeometryError::SplineBasisSubstitution`.
The knot chart, endpoint ownership and serialized geometry are unchanged.

## Hypersolve diagonal restrictions and affine maps (2026-12-27)

Handle `TryReserveError` before testing a coefficient or choosing
another chart. The following operations now return `Result`.

| Operation | Value on success |
| --- | --- |
| `bivariate_substitute_second_equal_first(&p)?` | Coefficients of `P(s,s)` |
| `bivariate_substitute_second_equal_one_minus_first(&p)?` | Coefficients of `P(s,1−s)` |
| `bivariate_complement_second_parameter(&p)?` | Bivariate grid for `P(s,1−t)` |
| `p.substitute_affine(&a,&b,&c,&d)?` | Bivariate grid for `P(ax+b,cy+d)` |

The first two operations restrict the parameters to a line. Use the
third when reversing one axis of an independent pair. A refused
restriction leaves the relation undecided, including when a retry
would prove that all coefficients vanish.

## Hypersolve polynomial chart storage (2026-12-27)

Replace `bivariate_projective_second_parameter(&p, &n, &d)` with
`p.substitute_projective_axis(CurveResultantParameter::Second, &n, &d)?`.
Use `First` for the first parameter. Both choices clear the denominator
to the stored degree on that axis. Check the original denominator
before using a root or recovering a sign.

Handle `TryReserveError` from this method, `bivariate_swap_parameters`,
`polynomial_powers`, `bivariate_substitute_first_rational`,
`bivariate_substitute_second_equal_affine_first` and
`bivariate_on_parameter_lift_cleared`. A failed reservation leaves
the result unavailable. Propagate it before considering another chart.

For `trivariate_substitute_affine_axis`, handle the outer `Result`
before matching the `Option`. Only invalid or repeated axes and
empty tensor extents give `Ok(None)`.

## Pre-release API changes across the stack (2026-12-26)

Update callers directly. The former names in the entries below identify
code to change. Remove superseded API names in the same change.
Versioned data formats keep their own documented replay rules.

Remove the Hypercurve feature `comparative-benchmarks`. Run the public
comparison suite with `cargo bench --locked -p hypercurve-benchmarks --bench comparative`.
For the five manual offset drivers, select `-p hypercurve --lib` for
exact modes and `-p hypercurve-benchmarks --test manual_offsets` for
Cavalier modes. The [comparison guide](../crates/hypercurve/COMPARATIVE_BENCHMARKS.md#manual-offset-comparisons)
lists the filters and iteration controls.

Replace `solid::renormalized(&mesh)` with `mesh.clone()`. Native
triangle meshes share positions, indices and construction evidence
across clones. They store no face normals to rebuild. For a unit face
normal, normalize the cross product of two edges in winding order and
handle failure on a degenerate face.

In Hypervoxel, enable `voxelis-adapter` in place of `legacy-voxelis`.
Replace `materialize_legacy_voxelis_u8_chunk_paged_storage` with
`ChunkPagedSparseGrid::from_voxelis_u8` using the same four arguments.
For callers of `materialize_legacy_voxelis_u8_exact_surface_triangle_mesh`,
import the grid first and call `chunk_paged_exact_surface_triangle_mesh(&grid)`.
This lets the caller retain the grid when the surface is empty or nonmanifold.

Replace `CurveRegion2::intersect_region` with `intersect_boundaries`.
The report and its contact, overlap and blocker types now use the
`BoundaryIntersection` prefix in place of `CurveRegionIntersection`.
A complete report with disjoint boundaries permits strict containment.
For the common filled set call `a.boolean_region(&b, BooleanOp::Intersection)`.

Use `SdfPrimitive::scalar_value(point)?` for strict scalar construction.
Handle `SdfEvaluationError` for invalid domains, undecided branches and
arithmetic failure. The optional projection and the `try_scalar_value`
spelling have been removed.

## Hypersolve selected root and interval failures (2026-12-26)

Move a `TwoSquareRootExpression<DenseTensorPolynomial>` into
`reduced_at_source_tuple`. It consumes the four tensors and reuses
rows that need no reduction. Both this method and
`RecursiveQuadraticValue::from_base` now return
`Result<_, UncertaintyReason>`. Propagate the reason through callers
that require the selected representation.

Implement `ExactPolynomialRing::checked_copy` for each ring. Preserve
the stored shape, empty rows and coefficients without evaluating them.
Return `None` if container storage is refused.

`dense_two_positive_square_root_interval_with_coefficient_precision`
now returns `Result<RealInterval, UncertaintyReason>`.
`RecursiveQuadraticValue::bounded_interval_sign` now returns
`Classification<Option<RealSign>>`. Use `Decided(Some(sign))` for
a proof. Only `Decided(None)` permits trying another sign method.
Propagate `Uncertain(reason)` immediately, including when the solver
could not reserve the source intervals.

## HyperBREP parameter ownership and directed endpoints (2026-12-26)

Use `Parameter::from(value)` for a `Real`, `BezierParameter2` or
`CurveParameter2`. This replaces `Parameter::from_real`. The conversion
keeps the original chart and selection without checking a curve domain.

`Parameter::curve_parameter()` now borrows the planar value. Pass that
reference directly to Hypercurve queries. To take ownership, use
`CurveParameter2::from(parameter)`, or clone the borrowed view if
the spatial value must remain available.

Replace `pcurve.domain_start()?` and `pcurve.domain_end()?` with
`pcurve.start_parameter()` and `pcurve.end_parameter()`. Both return
`Parameter` directly. They follow traversal, so the first can exceed
the last after reversing a restriction. Keep error handling on point
evaluation, parameter comparisons, chart maps and range construction.

## Coplanar triangle reports (2026-12-26)

Match `choose_coplanar_projection` as a predicate outcome. A decided
`None` means all three turns compared equal to zero. Check certainty
before inferring collinearity. An unresolved request survives if no
plane provides a nonzero witness.

Handle `IndexOutOfRange` from `classify_coplanar_triangles` and indexed
replay. Both classifiers retain `certainty` and `stage` on the report.
Match `CollinearLeft` separately from `Unknown(request)`. Keep partial
edge facts with their receipt. Each of the nine ordered slots is now
optional. The first absent slot ends the known prefix. A complete edge
array alone does not establish a contact result. Handle the validation
error from `derive_coplanar_triangle_relation` when any edge or vertex
label is missing. Source replay now compares qualification as well as
geometry labels.

In `TriangleTriangleClassification`, match `TriangleEdgeContact` in the
two edge arrays. Replace the old `SegmentTriangleIntersection::Coplanar`
case with separate `CoplanarDisjoint` and `CoplanarContact` branches.
Only the latter contributes boundary contact. A spatial miss without
strict plane separation needs all six edge facts to validate. The
degenerate, plane-separated and fully coplanar branches have no edge
facts.

## Projected area and planar turn order (2026-12-26)

Replace `projected_polygon_area2_abs_value(points, projection, policy)`
with `projected_polygon_area2_value(points, projection).abs()`. This
constructs an exact magnitude directly, even for a signed expression
whose sign the policy cannot resolve.

Replace `ccw_projected_turn_less` with `compare_ccw_turns2`. Match
`PredicateOutcome` and retain the certainty and stage. The previous
true case corresponds to `Some(Ordering::Less)` for valid directions.
Handle ties and greater angles separately when needed. A decided
`None` marks an undefined angle under the chosen policy. Approximate
zero does not prove a collapsed direction. An unresolved predicate
returns `Unknown` with its refinement request.

## Hyperlimit division and projected crossings (2026-12-26)

Match `PredicateOutcome` before the scalar `Result` from `reciprocal_real`,
`segment_parameter_from_axis`, `projected_segment_parameter3` and
`projected_line_parameter3`. A decided error now retains certainty and
stage. An approximate `DivideByZero` leaves exact zero unproved. Handle
`Unknown` separately, including its refinement need.

Replace `intersect_segment_with_projected_line3` with
`point_at_projected_line_crossing3` and use the same outcome handling.
This construction can extrapolate along the first support. Establish
segment membership and spatial incidence separately when required.

## Hyperlimit support buffers (2026-12-26)

Use `witnessed.to_support_dop3()?` and handle `std::collections::TryReserveError`.
The conversion still copies the raw projection bounds and indices. Keep the
witnessed source for replay and retain the original certainty receipt.

For construction, refresh, box and plane queries and report replay, handle
`PredicateOutcome::Unknown` with `RefinementNeed::StorageUnavailable` at
`Escalation::Undecided` when a required row reservation fails. A failed
refresh leaves the previous carrier intact. Retry with the same changed
indices once storage is available.

## Gear, rack and airfoil constructors (2026-12-26)

Use `curve::involute_gear`, `cycloidal_gear`, `involute_rack`,
`cycloidal_rack` and `airfoil_naca4` with a final `GeometryContext`.
Remove the former `_with_context` suffix. For a call that previously
omitted the policy, pass `GeometryContext::STRICT`. Scalar parameters
accept `impl IntoReal`. A finite float retains its binary value, so
use `csgrs::ratio(1, 10)?` for exactly one tenth.

Each successful call returns a `GeometryOutcome<CurveRegion2>`. Keep
the receipt through later operations, even if a later step uses strict
predicates. This example carries both decisions into the final claim.

```rust
use csgrs::{curve, GeometryCertainty, GeometryContext};

let context = GeometryContext::STRICT;
let rack = curve::involute_rack(1, 2, 30, 0, 0, context)?;
let solid = rack.and_then(|region| curve::try_extrude(&region, 2.into(), context))?;
assert_eq!(solid.certainty, GeometryCertainty::Certified);
assert!(!solid.value.triangles.is_empty());
# Ok::<(), csgrs::errors::ValidationError>(())
```

The eighth argument to `solid::helical_involute_gear` is named
`twist_degrees`. Its position and meaning are unchanged. A value of 30
over three slices rotates successive sections by 0°, 10°, 20° and 30°
about +Z for either sign of thickness. Callers starting with a tooth
helix angle must calculate the desired total rotation separately.

## Unit directions for rotation (2026-12-26)

`Matrix4::rotation_between_unit_vectors` takes two `&UnitVector3`
arguments. Build each direction once from the original vector and keep
it through successive rotations. For example, a sweep step can use

```rust
use hyperlattice::{BlasResult, Matrix4, UnitVector3, Vector3};

fn advance(previous: &UnitVector3, tangent: &Vector3) -> BlasResult<(Matrix4, UnitVector3)> {
    let next = UnitVector3::from_direction(tangent)?;
    let turn = Matrix4::rotation_between_unit_vectors(previous, &next)?;
    Ok((turn, next))
}
```

Use `UnitVector3::x()`, `y()`, or `z()` for the positive axes.
Borrow the coordinates with `as_vector()` for arithmetic. A sum such
as a chord bisector needs its own normalization. The constructor
rejects zero length and retries an unresolved structural guard through
scalar normalization. Other scalar errors propagate.

For opposite directions, the minimal rotation has no unique axis.
The unit method reports `Problem::DivideByZero` for a proved zero
Rodrigues denominator. If you want automatic half-turn selection,
pass ordinary vectors to `Matrix4::rotation_between_vectors`. That
method requires checked normalization of both inputs.

## Affine frames and dot products (2026-12-26)

Build the forward matrix with `Matrix4::from_affine(linear, origin)`
in place of `Matrix4::affine_orthonormal`. The columns of the
row-major block are the images of the coordinate directions.
Construction accepts singular blocks.

Choose the operation by the equation you need to solve.

| Desired operation | Call |
| --- | --- |
| Undo a general affine map | `forward.inverse()?` |
| Solve `X * forward = left` | `(left / forward)?` |
| Dot the displacement from the origin with each axis | `Matrix4::frame_dot_products(linear, origin)` |
| Right-multiply by that dot-product map | `left.mul_frame_dot_products(linear, origin)` |

The removed `affine_orthonormal_inverse` and `div_affine_orthonormal`
always computed the last two formulas. Those formulas implement
inversion and division when the axes are orthonormal, including a
reflected basis. Retain that proof if you use them for this purpose.
For example, an X scale of two gives a dot product of two for a unit X
displacement, while its inverse gives one half. A singular block still
defines dot products. General inversion and division report a scalar
error when they cannot establish an inverse.

The corresponding matrix dispatch paths are now `from-affine4`,
`frame-dot-products4` and `mul-frame-dot-products4`.

## Signed row selection and permutation proofs (2026-12-26)

Use `Matrix4::from_signed_rows(rows)` to construct a matrix from four
signed selectors. This replaces `Matrix4::signed_permutation(rows)`.
Use `Matrix4::transform_signed_rows` and `Matrix4::transform_signed_rows_batch`
in place of `transform_signed_permutation_vector` and
`transform_signed_permutation_batch`. All three accept repeated axes.
W is an ordinary fourth coordinate. Propagate the batch result with
`?` or handle `Problem::OutOfRange` for an impossible output layout and
`Problem::Exhausted` for a refused allocation.

For inversion and right division, construct `SignedPermutation4::new(rows)?`
once and pass it to `Matrix4::signed_permutation_inverse` or
`dividend.div_signed_permutation`. Selecting the same input twice,
even with opposite signs, returns `Problem::StructureMismatch`.
Such a matrix omits a column and has no inverse.

For a matrix you already have, match on `matrix.structural_facts().signed_permutation`.
This replaces `signed_permutation_rows` and the `is_signed_permutation()`
query. Use the proof directly or call `proof.rows()` for forward selection.
`None` means the structure was unrecognized. Recompute the facts after
editing the matrix.

## Triangular inverses and right division (2026-12-26)

`Matrix3` and `Matrix4` now check the required zero entries before
any named triangular inverse or right division, including the
`_checked` methods. Review callers that filled just one triangle
and left other entries as workspace. Construct the intended matrix
explicitly. For a general matrix use `inverse`, `inverse_checked`,
`/` or `div_matrix_checked`. Right division solves `X * divisor = dividend`.

Handle `Problem::StructureMismatch` for a proven violation of the
requested zero pattern. The matrix may be invertible. The modeling
error category is `InvalidInput`. A missing zero proof returns
`Problem::UnknownZero` and an observed stop request around exact
shape reduction returns `Problem::Cancelled`. A failed shape check
takes precedence over diagonal errors. The checked methods still
require known nonzero pivots before taking reciprocals.

## Dimension projection and blueprint export (2026-12-26)

Use `hyperlattice::Point2` for `BlueprintEdge::start` and `end`.
Replace imports and literals of `csgrs::parts::ProjectedPoint2` directly.
The drawing coordinates remain native reals.

Propagate `csgrs::Error` from `export_blueprint_svg` in place of a
string. An unavailable binary64 coordinate or overflowing view box
returns `UnsupportedPrimitive`. An otherwise zero extent at large
coordinates expands to the available finite neighbors. SVG remains
a lossy display format.

Handle strict projection errors from `annotate` before using the
drawing. An unresolved collapse decision for the extensions or
measurement line leaves the view unchanged. An end-on measurement
can still draw extensions. It skips label conversion even with
`hershey-text`.

## Symbolic frame orientation and cancellation (2026-12-26)

Recheck placements with omitted up vectors, sampled ring positions
and circle parameter origins if your model relies on automatic roll.
`Vector3::orthonormal_basis_checked` keeps the rational paths described
below. For other directions it tries positive Y first when it can
prove that the squared X component exceeds the sum of the other two
squares. It tries X first on ties and inconclusive comparisons.
Every candidate still needs a checked nonzero projection. Give both
attachment frames explicit nonparallel up vectors to specify roll.

A cancellation signal observed on any input coordinate at entry or
before return gives `Problem::Cancelled`. Clear the request before
retrying. Both checks use the original input, including coordinates
that disappear from the selected projection.

## Frame selection and assembly errors (2026-12-26)

Use `AttachmentFrame::new(...)?` and place a child with
`child.mate(&parent)?`. These replace `AttachmentFrame::try_new` and the
free `parts::mate` function. `InstallationVector::new`, `dimension` and
`dimension_x`, `dimension_y`, `dimension_z` also return `Result`. Propagate
`csgrs::Error` or distinguish invalid lengths and directions from strict
predicate refusals and underlying scalar failures. Construction checks the
attachment axis. Mating checks roll and normalizes the current fields.

Recheck implicit roll and sampled ring positions when changing revisions.
For a direction with two stored rational coordinates, at least one nonzero,
and one symbolic coordinate, `Vector3::orthonormal_basis_checked` now
crosses the positive axis of the symbolic coordinate with the original
direction. Frusta and arrows pass their original displacement to this
selection. Other directions use the first usable X, Y or Z seed. Automatic
roll can depend on representation and fallback sign evidence. Supply
nonparallel up vectors on both attachment frames to specify roll.

## Hyperlattice right division and arithmetic results (2026-12-26)

Use `BlasResult<T>` wherever you previously named `CheckedBlasResult<T>`,
including imports and explicit return types. Both names denoted
`Result<T, Problem>`. The redundant alias is removed. Keep the checked
operation when a divisor must already be known nonzero.

For a general 4×4 dividend and an affine divisor with a diagonal
linear block and translation, all ownership forms of `left / right`
now allow scalar inversion to refine each scale in axis order.
Previously, consuming either matrix could stop at `UnknownZero` even
when borrowing both succeeded. Refinement can take additional work,
establish reusable evidence, or expose a later `DivideByZero`.
Use `div_matrix_checked` or `div_matrix_checked_with_abort` to retain
the guard that stops at the first unknown scale.

For fixed-divisor matrix benchmarks and traces, replace
`direct_div_matrix` and the 4×4 `direct_div_matrix_exact_left` with
`direct_div_matrix_checked`. All three ran the same checked operation.
The signal-aware row remains `direct_div_matrix_checked_abort`.
The ordinary `div_matrix` row cycles through different divisors.

## Hyperlattice matrix inversion (2026-12-26)

For both `Matrix3` and `Matrix4`, replace `m.reciprocal()` with
`m.inverse()` and `m.reciprocal_checked()` with `m.inverse_checked()`.
Both compute the inverse for matrix multiplication. The ordinary
method can resolve a divisor whose zero status is initially unknown.
The checked guard returns `Problem::UnknownZero` if the required proof
is unavailable. Keep scalar and complex reciprocal calls unchanged.

Use `inverse` in place of `reciprocal` in the `matrix_ops` and
`matrix_forms` benchmark filters. This includes `uniform_scale_inverse`,
`diagonal_inverse` and the `direct_inverse` variants. Select the existing
checked and direct rows once. The extra matrix method trace events
`reciprocal` and `reciprocal-checked` have been removed.

The curated mathbench tables read current Criterion paths only.
Regenerate missing measurements with the current registration names.
The native columns use `hyperreal` and `hyperreal-rational`. Old
`realistic` names and alternate directory spellings no longer supply
estimates. Set `HYPERLATTICE_SKIP_BENCHMARK_REPORTS` to suppress writes.
Use `zero_status` for external scalar zero comparisons. The duplicate
`zero_status_abort` benchmark never attached a signal. Symbolica Atom
measurements belong only in the hyperbolic construction table. The
explicit float output table leaves that column blank.

## Supporting-line construction and arrangement events (2026-12-26)

Replace `proper_segment_intersection_point`,
`construct_line_intersection_point` and its `_with_policy` form with
`hyperlimit::intersect_supporting_lines2(a, b, c, d, policy)`. Use
`PredicatePolicy::STRICT` for the former strict call. If the crossing
must lie inside both segments, first require a certified
`SegmentIntersection::Proper` from `classify_segment_intersection`.
The constructor works on infinite lines.

Propagate scalar errors and retain the request and stage on
`PredicateOutcome::Unknown`. On a decision, keep the certainty with
the value. A point can lie beyond either endpoint. A decided `None`
means the determinant compared equal to zero under the selected policy.
Only a certified zero establishes that there is no unique intersection.

In Hyperpath, read `LineArrangementEvent::class` directly as
`hyperlimit::SegmentIntersection`. Remove reads of `segment_intersection`
and replace `LineArrangementEventClass::ProperCrossing` with
`SegmentIntersection::Proper`. The other decided variants keep their
names. For mixed contacts, read `LineArcArrangementEvent::class` in
place of `line_arc_intersection`. Both schedulers reject unresolved
pairs before publishing events. Remove event matches on `Unknown`.

Handle `LineArrangementError::UndecidableLinePair` with its new
`refinement` field, `LineIntersectionScalar` with its arithmetic
source and `MissingLineWitness` with the decided relation that required
a point or interval. Remove matches on the unused `ParameterDivision`.
The refinement and arithmetic failures are accessible via `Error::source`.

Hypermesh now records the supporting-line decision when splitting
projected face constraints. Handle `Scalar` and `PredicateUndecided`
at this step. An approximate zero has no outstanding refinement
request. A certified zero after a proper crossing still reports
`SurfaceArrangementFailed`.

## Hypercircuit board receipts (2026-12-26)

Call `BoardOutline::boundary_geometry` and the board methods
`classify_point`, `inset`, `contains_disc`, `contains_segment` and
`contains_axis_aligned_box` without an `_outcome` suffix. All six return
`hypercurve::Provisional`. For a strict consumer, handle `None` from
`certified()` before inspecting the result. A certified operation can still
return an error or an undecided classification. If accepting provisional
geometry, retain the receipt across operations with `Provisional::map`.
An explicit `into_unverified()` leaves the caller responsible for carrying
that qualification forward.

Match `PlacementSolveIssue::IndeterminateBoardContainment { instance, reason }`
and `PhaseTuningSynthesisIssue::IndeterminateBoardBoundary { net, reason }`.
For failed construction or segment queries, inspect
`PhaseTuningSynthesisIssue::BoardBoundary { net, source }`. Handle
`PhaseTuningIssue::Search` and `PhaseTuningSynthesisIssue::Search` for
comparison refusals. Remove the unused `PhaseTuningIssue::IndeterminateSkew`
and `PhaseTuningSynthesisIssue::IndeterminateOrdering` match arms.
`LengthTuningIssue::IndeterminateOrdering` still reports a generated line
construction failure.

## Contour events and split evidence (2026-12-26)

The endpoint constructors return `ExactCurveResult` and work in a function that
propagates `ExactCurveError`.

| Previous call | Replacement |
| --- | --- |
| `event.segment_index(operand)` | `event.source_segment_index(operand)` |
| `ContourSplitMarkers::with_contour_endpoints(contour)` | `ContourSplitMarkers::endpoints(contour)?` |
| `ContourSplitMap::with_segment_count(count)` | `ContourSplitMap::endpoints(count)?` |
| `markers.split_markers()` | `markers.markers()` |
| `map.split_points()` | `map.parameters()` |

Both iterators borrow their entries. Destructure each parameter entry
as `(segment_index, param)` with a borrowed `Real`. Use `.count()` for
the number of visits. Both endpoints of every chart remain visible.
A preview split line uses its displayed endpoints and carries its source
range. A collapsed preview chord blocks subdivision with `Unsupported`.

Every event carries both zero-based indices, including an uncertain
event. Compare the new result directly with an index. When accepting
events from another source, use `contour.segments().get(index)` to
check the index. The recorded number alone cannot prove incidence.

The endpoint constructors report refused storage and interrupted work
as arrangement blockers. A zero segment count still gives an empty
map. A failed merge preserves the previous bins and pending evidence.
Retry with the same events after resolving the resource limit.

When admitting supplied events, markers, maps or fragment ranges,
handle `CurveError::UncertainFiniteCurveProjection` separately from
`CurveError::Topology`. An undecided chart comparison carries
`Ordering`, and an undecided squared overlap length or radius carries
`RealSign`. A proved out-of-range parameter or a proved collapsed
overlap still gives a topology error.

## Retained rational queries (2026-12-26)

Replace `CurveParameter2::rational_form_source()` with
`parameter.retained_rational_form()?` in a function returning
`ExactCurveResult`.

- `None` means the scalar stores no point query. Other representations
  can still denote the same value.
- `Some(form)` retains the selected point and the quotient in the
  current orientation. The reverse of N/D is (D−N)/D. Preserve D
  even when the expression simplifies to a constant.
- A refused table or row gives a `StorageUnavailable` construction
  blocker. Interrupted work gives `BudgetExhausted`. Retry the
  original parameter when the resource is available.

For an owned definition, `form.into_recipe()` moves out the point,
numerator and denominator in that order. It drops any separate operand
history. Read `form.operands()` first when that provenance is needed.
Rebuild with `point.rational_form(numerator, denominator)?.parameter()?`
to validate the denominator and evaluate in the retained field.

HyperBREP keeps the existing archive representation. A failed query
copy during save or selected-coefficient replay propagates through
`PersistenceError::Build(BuildError::Geometry(GeometryError::PlanarCurve(_)))`.
A missing coefficient definition still fails reference validation.

## Polynomial identity certificates (2026-12-26)

Preserve proof failures when changing these calls.

| Replace | With | Meaning of `Classification::Decided` |
| --- | --- | --- |
| `branch.certifies_polynomial_identity(f)` | `branch.certify_polynomial_identity(f)` | The equation vanishes on the entire image |
| `a.has_same_parameterization(b)` | `a.certify_same_parameterization(b)` | Equal image points at equal parameters on the shared source chart |
| `bivariate_homogeneous_compose(f, x, y, w, d)` | `f.compose_homogeneous(x, y, w, d)` | The polynomial obtained by clearing the weight to degree `d` |

For either branch proof, match `Decided(())` and propagate any
`Uncertain(reason)` for which `reason.is_resource_failure()` holds.
HyperBREP preserves these failures as
`GeometryError::PlanarClassificationUnresolved(reason)`. A
`Predicate` decline can mean that divisibility on the whole support
failed even though the selected arc satisfies the equation. Different
source charts give `Unsupported`. In either case, equality remains
open. Check trims and traversal separately before reusing a chart.

For substitution, use a common degree covering all nonzero terms.
An unproved zero above that degree also gives `Unsupported`.
Keep every original pole exclusion even if the resulting polynomial
vanishes there. Retry the original inputs after restoring storage or
work. Clearing a denominator alone never extends a parameter domain.

## Guarded rational charts (2026-12-26)

Use the checked `PolynomialCurveBranch2` queries for chart inspection.

| Replace | With | Meaning of a decided result |
| --- | --- | --- |
| `affine_view()` | `certify_affine_view()` | `[a, b, d, e, x, y]` maps `(u,v)` to `(au+bv+x, du+ev+y)` with nonzero determinant |
| `similarity_view()` | `certify_similarity_view()` | `None` for the source chart, `Some(transform)` for an explicit composition, even an identity |

Match on `Classification`. If an `Uncertain(reason)` has
`reason.is_resource_failure()`, propagate it and retry with the
original branch when resources are available. Other declines leave
the chart unproved and permit another exact method. HyperBREP reports
resource refusals from these queries as
`GeometryError::PlanarClassificationUnresolved(reason)`.

Keep the original map sequence. A common polynomial weight can divide
both numerators exactly and still exclude points. For example,
`(x², xy)/x` is the identity only where `x ≠ 0`. A box crossing that
line still fails the whole-box certificate. Conversely, a strictly
positive common weight may allow a tighter box for a subsequent map.
Retry earlier blocked compositions using the original definitions.

## Polynomial sections and vertical events (2026-12-26)

Hypercurve 0.4.0 now recovers a graph endpoint even when the full
equation vanishes on its entire vertical column. For example, on
`x(y − x) = 0` the diagonal selects `y = 0` at `x = 0` using the
residual equation `y − x = 0`. Keep the original topology and its
incident root indices when retrying an earlier failed reconstruction.
The vertical component retains its separate chart.

In Hypersolve 0.4.0 callers that need a failure reason can replace
`divide_bivariate_polynomial_exact(&p, &q)` with `p.exact_quotient(&q)`.
Consume the quotient only on `Classification::Decided`. A `Predicate`
decline leaves divisibility unproved. Stop on `StorageUnavailable`
or `BudgetExhausted` and retry with sufficient resources. For just
the proof use `p.certify_multiple_of(&q)`. The optional function
remains available.

For checked coefficient storage use `p.sum(&q)`, `p.difference(&q)`,
`p.product(&q)` or `p.partial_derivative(axis)`. These return
`TryReserveError` on table or row refusal. Scalar operations can
allocate separately.

## Component division and interpolation (2026-12-26)

In Hypersolve 0.4.0 add a `StorageUnavailable` arm to exhaustive
matches on these enums in `hypersolve::curve_resultant`.

- `CurveIntersectionParameterLiftStatus`
- `TrivariateConstraintResultantStatus`
- `TrivariateConstraintSubresultantStatus`
- `TrivariatePolynomialSystemSubresultantStatus`

This also affects fourth-axis reports that reuse the constraint
statuses. A checked table or coefficient row could not be reserved.
Discard the attempt and retry the original equations when storage
is available. Do not try another order or treat missing coefficients
as a vanishing polynomial. Check `BudgetExhausted` separately.

The existing component and topology storage outcomes now also cover
refused quotient proofs. Hypercurve forwards a refused parameter lift
as `UncertaintyReason::StorageUnavailable` and leaves the cache empty.
The optional integer-node interpolation helper still returns `None`
when it cannot construct the complete row.

## Integer polynomial determinants (2026-12-26)

In Hypersolve 0.4.0 add `CurveIntersectionResultantStatus::StorageUnavailable`
to exhaustive matches on bivariate and parametric curve resultants.
A symbolic matrix or coefficient reservation failed. Stop the current
attempt and retry with the same equations when storage is available.
If an enclosing work or coefficient limit was reached, the report
returns `BudgetExhausted`. Check the scope receipt before retrying.

Both statuses leave the coefficient vector empty. Only `Constructed`
makes it meaningful to inspect the polynomial, including the case
of a single zero coefficient. Increasing the degree bound does not
address either resource failure.

Bivariate topology and Hypercurve preserve the storage reason.
HyperBREP event projection carries the solver status in
`GeometryError::PolynomialResultant`. The one-axis tensor norm
uses its existing `AllocationFailed` status for a refused row.
These checks cover the symbolic determinant tables and coefficient
rows. Individual scalar magnitudes and interpolation scratch can
still allocate separately.

## Selected inverse storage (2026-12-26)

Hypersolve 0.4.0 keeps the existing public signatures and error types.
Handle a refused inverse, reconstruction or product row as a failed
attempt. An exact retry can use the same field and operands.

- `AlgebraicField::divide` and `rational_function` return
  `AlgebraicFieldError::StorageUnavailable`. This also applies if
  storing or reducing a cached inverse fails.
- Native rational quotient normalization in a `SelectedPolynomialField`
  propagates these refusals as `SelectedPolynomialArithmeticError::StorageUnavailable`.
  The policy-aware `SelectedPolynomialValue::divide` reports
  `Classification::Uncertain(UncertaintyReason::StorageUnavailable)`.

The selected denominator must still be nonzero. A bad prime or a
factor vanishing only at another root can prevent global inversion.
Those cases still permit an independent exact proof or a quotient
with a proved local denominator. Neither outcome certifies a pole.

## Modular coprimality and selected fiber rows (2026-12-25)

Hypersolve 0.4.0 adds `ModularCoprimality::StorageUnavailable`.
Handle it in exhaustive matches on
`univariate_polynomials_modular_coprimality`. Stop the current proof
and retain both inputs for a fresh attempt. A later refusal can
interrupt a sequence of primes that suggested a common factor.

Only `Coprime` excludes common roots. `CommonFactorLikely` and
`Inconclusive` still require an independent decision when the
answer matters. Hypercurve 0.4.0 propagates the new failure as
`UncertaintyReason::StorageUnavailable` during parameter sign
replay and parallel component sampling.

For selected fiber counts and isolation use the typed status.
The diagnostic now names the operation because a refused buffer
can belong to a stage other than refinement of the retained root.

## Selected fiber images and quotient proofs (2026-12-25)

In Hypersolve and Hypercurve 0.4.0, callers that previously tried
another projection after an unsupported ratio or absent image may now
receive `StorageUnavailable` or `BudgetExhausted`. Keep the original
numerator, denominator and root selections for a fresh attempt.
A common factor that vanishes at the selected root still prevents
evaluation of the original ratio.

Use `BivariatePolynomial::certify_multiple_of` when a positive proof
of divisibility suffices. Only `Decided(())` certifies the identity.
A zero divisor, a nonzero remainder or an undecided coefficient can
all yield `Uncertain(Predicate)`. Continue with the original predicate
in that case. Keep using `divide_bivariate_polynomial_exact` when
the quotient itself is needed.

## Selected fiber relations and minors (2026-12-25)

Hypersolve 0.4.0 adds `StorageUnavailable` to
`AlgebraicFiberSubresultantError`. Add an arm to exhaustive
matches. A checked table can exceed its layout limit or fail
reservation. Stop the current order and retry with the original
equations and root. An undecided pivot may still use division-free
elimination. A refused pivot minor stops before that fallback.
Hypercurve 0.4.0 reports the same refusal during selected pair
correlation as `UncertaintyReason::StorageUnavailable`.

For a polynomial image, check the projection status before using
global coefficients. If global elimination fails, a complete
`retained_relation` can still describe local candidates. Retain
the selected source and check any `identically_zero_fiber_factor`
before using those candidates. Failure to export the relation
leaves both outputs absent. A successful local-only request also
leaves global coefficients empty. Checked tables do not bound
all allocations inside scalar or field arithmetic.

## Hypersolve analysis and norm storage (2026-12-25)

Call `ProblemAnalysis::try_from(&problem)` in Hypersolve 0.4.0 to
handle a refused analysis table or label copy. It returns
`TryReserveError` and leaves the problem available for retry.
`problem.analyze()` keeps its allocating behavior. Both forms
include inactive constraints and every matching variable column.
Expression traversal and scalar arithmetic can still allocate.

Check existing storage outcomes when computing polynomial and
rational images, projecting a fiber or deciding a two-root sign.
A refused quotient matrix stops the attempt before interpolation
or another sign method. Tensor elimination reports
`TensorConstraintResultantStatus::AllocationFailed`. A completed
local fiber relation may survive a failed global projection.
Check the projection status before reading its coefficients.

Hyperpath 0.3.0 uses checked analysis for cubic support, cubic
and rational quadratic inverse boundaries and cubic rays. A required
contact reports `BezierContactFailure::StorageUnavailable`. For an
optional ray proof, inspect the loop role blocker separately.

## Hyperpath subdivision and cell storage (2026-12-25)

Hyperpath 0.3.0 adds `StorageUnavailable` to the following error
enums. Update exhaustive matches and retry the original inputs
when enough storage is available.

| Error type | Checked storage |
| --- | --- |
| `BezierArrangementError` | Caller-supplied split rows, restrictions, retained sources and graph |
| `ExplicitArcArrangementError` | Arc event and visit lists, restrictions, retained sources and graph |
| `LineArrangementError` | Line and arc splits, pair events, retained sources and both line and curved graphs |
| `CurveArrangementCellError` | Conversion, incidence, ordering, walk and role buffers |
| `LineQuadraticBezierArrangementError`, `LineCubicBezierArrangementError`, `LineRationalQuadraticBezierArrangementError` | Native visits, pair events, overlap candidate lists, fragments, source copies and curved graphs |
| `LineMixedBezierArrangementError` | Merged line cuts, cubic return splits, boxes, envelopes, pair proofs and combined graph |

Handle `LineArrangementError::StorageUnavailable` even for a line-only
arrangement. The mixed scheduler keeps each family failure in its
existing wrapper. Its initial line/arc pass can report
`LineMixedBezierArrangementError::Arc(LineArrangementError::StorageUnavailable)`
even when the arc slice is empty.
For a quadratic overlap, a refused candidate row stops the schedule.
An `Unknown` event can still identify an unresolved geometric comparison.
For cubic and conic contacts, reservation of the solver variable,
constraint or inverse boundary rows can return
`ContactFailure(BezierContactFailure::StorageUnavailable)`. This error
also covers checked storage within the contact proof.

The cubic and rational quadratic schedulers now report their own
`StorageUnavailable` when they cannot retain inverse equation rows,
algebraic visits, promotions, pair orders, sequences, blockers, spans
or endpoint envelopes. A successful report can still contain a blocked
sequence or omit a box when an extremum is undecided. Match boxes by
their span index. An ordered sequence alone does not authorize a
native split.

An interior probe can leave `CurveArrangementLoopRoleBlocker::StorageUnavailable`
on a retained face. Check the role before using its depth or point.

A required reservation failure includes an unrepresentable byte layout.
It supplies no partial arrangement. Do not drop cuts or infer disjointness.
These checks impose no aggregate memory cap. Other allocations, including
coefficient and image clones, native stable sort scratch, extrema
calculations, expression construction, predicate internals and scalar
clones, can still fail outside this contract.

## Hyperpath cubic ray decisions (2026-12-25)

In Hyperpath 0.3.0, read `CurveArrangementLoopRoleReport.class` and
`containment_depth` for the nesting decision. Check `representative`
before using the point. A single bounded face with no unresolved
walks proves depth zero independently. Its `blocker` can now report
`StorageUnavailable` or `BudgetExhausted` when the optional point
could not be certified. A refusal during a required probe leaves
the role uncertain. Check the solver scope receipt for cancellation
or the exhausted limit and retry in a fresh scope.

A horizontal ray can now distinguish a crossing, a miss and an
exact boundary hit even when the initial isolator overlaps a
parameter endpoint or the ray origin. Recompute cached uncertain
roles from the original curves.

## Hyperpath selected contact domains (2026-12-25)

In Hyperpath 0.3.0, read `LineCubicAlgebraicRootDomain` and
`LineRationalQuadraticBezierInverseRootDomain` as classifications of
the selected parameter. An isolator can cross zero or one even after
a strict comparison decides which side contains the root. Keep the
original isolator for replay. Use the domain classification for
membership. Treat span bounds as conservative enclosures.

A narrow line segment can now retain a crossing whose coordinate
enclosure extends beyond either endpoint. A projection outside the
rational map solver's scalar domain can also reuse a selected coordinate
by exact affine transport. Check the promotion list before using either
visit as a native split. A represented visit alone cannot authorize a
face walk.

## Hyperpath line contact failures (2026-12-25)

In Hyperpath 0.3.0, add a `ContactFailure(reason)` arm to exhaustive
matches on `LineCubicBezierIntersectionClass`,
`LineRationalQuadraticBezierIntersectionClass`,
`LineCubicBezierArrangementError` and
`LineRationalQuadraticBezierArrangementError`. Mixed arrangements
forward the error through `Cubic` or `RationalQuadratic`.

- For `BezierContactFailure::StorageUnavailable`, retry the original
  inputs when enough storage is available for the checked rows.
- For `BezierContactFailure::WorkDenied`, inspect the enclosing
  Hypersolve budget receipt for the denied request or cancellation.
  Retry in a fresh scope with an appropriate budget and a live token.

A failed intersection can retain coordinate diagnostics. Do not
infer disjointness from missing roots or use those diagnostics as
a split schedule. An ordinary `Unknown` can still retain useful
algebraic evidence. Schedulers now stop on a resource refusal during
selection, projection or comparison.

## Selected images and cubic rays (2026-12-23)

Update exhaustive status matches in Hypersolve 0.4.0 and Hyperpath 0.3.0.

- Handle `AlgebraicRootPolynomialImageStatus::StorageUnavailable` when
  a checked row cannot be reserved. Polynomial and rational image reports
  carry no final representation on refusal. If copying the supplied map
  failed, use the caller's coefficients because the report fields are empty.
- Handle `CurveArrangementLoopRoleBlocker::BudgetExhausted` when a
  cubic ray image needs more work than the active budget allows. A refused
  image allocation now reaches the existing `StorageUnavailable` blocker.
  Either outcome leaves containment unresolved. Retry with sufficient
  resources before using the crossing count.

## Hypersolve independent axes (2026-12-23)

Use `DenseTensorPolynomial::remove_independent_axis` on a mutable tensor. Clone the
input first if the original tensor must remain available after success.

- `Decided(true)` removes the axis. Later axes shift down by one.
- `Decided(false)` proves dependence and leaves the input unchanged.
- `Uncertain(reason)` leaves the input unchanged. An unresolved sign
  can permit a different proof. Propagate storage and work refusals
  before attempting another elimination.

The borrowed method still returns `None` for every unsuccessful
attempt, including refused output storage.

## Hypersolve fiber projection storage (2026-12-23)

Handle `AlgebraicFiberProjectionStatus::StorageUnavailable` in exhaustive
matches. A refused proof row or tensor elimination leaves no projection
coefficients. Retry with the original relation and selected roots.

For quadratic tensor norms, a refused fiber now reports
`TensorConstraintResultantStatus::AllocationFailed`. Tensor images
preserve that report in `failed_elimination` and return
`AlgebraicTensorImageStatus::StorageUnavailable`.

## Hypersolve root refinement storage (2026-12-23)

Handle `StorageUnavailable` in exhaustive matches on these Hypersolve types.

- Root refinement and comparison use `IsolatedRootRefinementStatus` and
  `AlgebraicRootComparisonStatus`.
- Arithmetic and images use `AlgebraicRootArithmeticStatus`,
  `AlgebraicRootAffineTransformStatus`, `AlgebraicRootBinaryTransformStatus`,
  `AlgebraicRootMobiusTransformStatus`, `AlgebraicRootRationalImageStatus`
  and `AlgebraicTensorImageStatus`.
- Selected fields and fibers use `AlgebraicFieldError`,
  `AlgebraicFiberRootCountStatus`, `AlgebraicFiberRootIsolationStatus`,
  `AlgebraicFiberDiagonalDeflationStatus`,
  `AlgebraicFiberRationalReductionStatus` and
  `AlgebraicFiberPolynomialImageProjectionStatus`.

A refused proof row leaves the original root available for retry.
Refinement returns no new interval. A comparison stops on the failing
side and records that attempt without certifying an order. Inspect each
entry in a rational image batch independently. A later numerator can
retry a shared denominator proof that could not reserve storage.

The existing square root storage status also covers a refused proof when
reversing endpoint ownership. Callers that need the reason for unchanged
bounds should inspect `refine_isolated_univariate_polynomial_interval`.
The convenience function `refined_represented_root` returns the input
bounds when it cannot refine them. Scalar arithmetic, nested allocations
and diagnostic formatting can still allocate independently.

## Hypersolve polynomial storage and Hyperpath ray replay (2026-12-23)

Handle `StorageUnavailable` in exhaustive matches on the following types.

- Hypersolve root reports use `RootIsolationStatus`,
  `AlgebraicRootRepresentationStatus`, `DescartesRootCountStatus`,
  `BernsteinRootCountStatus` and `BernsteinSubdivisionStatus`.
- Hypersolve factor and topology queries use
  `BivariatePolynomialAxisFactorStatus`, `BivariatePolynomialComponentStatus`
  and `BivariateTopologyError`.
- Hyperpath reports a blocked cubic-ray root proof through
  `CurveArrangementLoopRoleBlocker`.
- CSGRS retains the topology error in `ValidationError::PolynomialTopology`
  and classifies a storage refusal as `ValidationErrorKind::ResourceUnavailable`.

A refused coefficient or proof buffer gives no root count, factor or
loop classification. Retry the affected query when storage is available.
An empty list in a failed report carries no geometric conclusion.

Three functions in `hypersolve::trivariate_arithmetic` now return
`AxisFactorError` in the error arm of `Result`.

- `trivariate_normalize_and_divide_linear_axis_factor`
- `trivariate_quadratic_axis_factorizations`
- `trivariate_rational_multi_affine_axis_factorizations`

Match `AxisFactorError::BudgetExceeded(receipt)` to access the previous
`BudgetExceeded` value, including `receipt.kind()`. Handle
`AxisFactorError::StorageUnavailable` separately. Increasing the work budget
alone cannot guarantee a successful allocation. The existing `Ok(None)`
cases retain their meanings.

## Hypercurve control storage (2026-12-22)

Add `CurveError::StorageUnavailable` to exhaustive matches. A refused
homogeneous control buffer in `RationalBezier2::try_new` returns this
diagnostic. Contextual operations report `ExactCurveError::Blocked`
with reason `UncertaintyReason::StorageUnavailable`. CSGRS reports
`ValidationErrorKind::ResourceUnavailable`. Retry with available storage.
Invalid control counts and known zero weights retain their own diagnostics.

## Hyperlimit even-odd report replay (2026-12-22)

Replace `report.validate_against_sources(points, query, policy)` with
`report.replay(RingView::direct(points), query, policy)`. For indexed
walks use `RingView::indexed(points, indices)`. As of 2026-12-31,
handle `Err(RingIndexError)` for invalid indices. Neither form needs
a second edge buffer.

Handle `PredicateOutcome::Unknown` separately from a decided validation
error. On a decision, inspect certainty and stage for both `Ok(())` and
`Err(error)`. Replay only compares retained decisions and cannot recover
the original receipt.

Rebuild inconsistent records from their sources. The two strict-above
flags for a shared vertex must agree wherever both edges retain them,
including across the closing pair. A conflict gives `CrossingMismatch`.

## Ring predicate storage and report validation (2026-12-22)

Add `StorageUnavailable` to exhaustive matches on
`hyperlimit::RefinementNeed`. The new variant follows the three existing
variants and has the same spelling in Serde. A failed reservation for
symbolic area products or retained even-odd edges returns this need at
`Escalation::Undecided`. No partial sign or report is published.
Changing precision cannot supply the missing storage.

Hypertri and Hypermesh carry this reason in the predicate refinement.
Required modeling decisions expose `ValidationError::PredicateStorageUnavailable`.
All three paths map to `ValidationErrorKind::ResourceUnavailable`.
Optional planar reduction now propagates this failure.

Rebuild hand-authored `RingEvenOddReport` records from their source if
validation fails. Edge positions must form a consecutive prefix starting
at zero, ending at the first boundary or covering the ring. On straddles,
direction must agree with the second above flag and the segment label
must agree with orientation. Retain the original certainty receipt.

## HyperBREP tensor control storage (2026-12-22)

`Surface::iso_curve` varies the named axis. For a NURBS surface the
constant is in the other axis's native knot interval. The returned
curve keeps the varying axis's degree and knots. No call changes
are needed.

A refused weighted grid, contraction buffer, projected control array
or knot copy now returns `GeometryError::Numeric(Problem::Exhausted)`.
The same diagnosis can surface during evaluation, subdivision, plane
sections and whole-edge validation. Interval range preparation wraps
a refused grid in `SurfaceRangeError::Geometry`.

Retry with the original surface when storage is available. A complete
weighted grid can survive a later failure. Range preparation borrows
a warm grid or builds its own temporary rows. Individual scalar and
shared handle allocations remain outside these checks.

## HyperBREP bilinear plane sections (2026-12-22)

When a plane cuts a positive-weight 2×2 Bézier patch or a single
bilinear NURBS span, `Surface::intersect_surface` can now return
`GeometryError::Numeric(Problem::Exhausted)` for refused cut,
control or component arrays. The same error can reach whole-edge
validation when it composes a quadratic chart with the patch.

Retry with the original operands once storage is available.
A refused second branch or knot remap fails the whole section.
The returned spline chart still uses the authored knot bounds.
Scalar operations and nested constructors can allocate separately.

## HyperBREP planar query storage (2026-12-22)

When `SolidRef::classify_point` tests planar trims, a refused
boundary image array now returns
`QueryError::Geometry(GeometryError::Numeric(Problem::Exhausted))`.
Retry on the same solid when storage is available. The refusal
does not decide which side contains the point.

Wire validation and Boolean clipping also propagate refused
segment, loop, cut and fragment arrays through their geometry
errors. A missing native contour can still select an exact
curve path. Only successful contour lists enter the cache.
These checks cover the listed buffers. Cloning geometry and
calculating exact scalar values can still allocate separately.

## HyperBREP planar vertex witnesses (2026-12-22)

When testing a candidate supporting plane, one vertex proved to
lie outside rules out that convexity certificate. Validation can
then try other shell proofs. When testing a boundary contact, one
common vertex with the exact contact position proves shared
incidence. Either proof can now succeed after an undecided
comparison against a different vertex. If no candidate proves
the claim, the first undecided comparison remains an error.

During solid construction, a refused polygon projection, shared
edge list, line section or sorted scalar grid can now return
`BuildError::Geometry(GeometryError::Numeric(Problem::Exhausted))`.
Shell ownership stays unchanged on failure. Retry after storage
becomes available. These checks do not bound the entire builder.

## HyperBREP spatial visit storage (2026-12-22)

`Curve3::parameters_of` can return
`GeometryError::Numeric(Problem::Exhausted)` if it cannot reserve
a projection, visit or component buffer. The same error applies
to phase and contact buffers in scalar conic sections computed by
`Surface::intersect_curve`. A full turn can return both endpoint
parameters for the same point. Keep both visits when splitting
a curve or comparing its domain.

`stitch_selected_faces` wraps geometry errors in
`BooleanError::Geometry`, including refused endpoint, edge,
visit and cut storage. Retry with the same graph when storage
is available. No partial result is published. These checks
cover the named buffers only.

## HyperBREP face witness storage (2026-12-22)

Containment probes, face selection and stitching can now return
`BooleanError::Geometry(GeometryError::Numeric(Problem::Exhausted))`
when a witness buffer or transferred cylinder parameter cannot
be reserved. Selection discards partial results. Retry on the
same graph once storage is available.

During the early cylinder ownership check, a geometric uncertainty
can still lead to a separate spatial classification. A
`BooleanError::Unresolved` carrying `Boundary`, `BudgetExhausted`
or `StorageUnavailable` now stops that check. Here `Boundary`
means an undefined scalar result. A point proved to lie on the
other solid's boundary still participates in ownership selection.
Planar work and storage blockers retain their original geometry error.

## HyperBREP periodic clip storage (2026-12-22)

Graph construction and face partitioning can now return
`BooleanError::Geometry(GeometryError::Numeric(Problem::Exhausted))`
when a reservation fails for chart shifts, lifted points or traces,
meridian pieces, retained intervals or their endpoint contacts.
Retry a failed graph query on the source models. A failed partition
can be retried on the same graph.

The existing limit of three candidate shifts per periodic coordinate
still returns `GeometryError::UnsupportedIntersection` when exceeded.
Increasing available storage cannot extend that chart support.

## HyperBREP circle trace refusals (2026-12-22)

When matching edges during stitching, a failed comparison of
selected trim endpoints could look like a mismatch. If root
refinement exhausts work, inspect the classification blocker in
`BooleanError::Geometry(GeometryError::PlanarCurve(...))`. A
geometrically inconclusive comparison can still allow another proof.

A refused reservation for circular trace groups, ordered arcs or
coverage intervals now returns
`BooleanError::Geometry(GeometryError::Numeric(Problem::Exhausted))`.
Retry on the same graph after increasing the relevant resources.
A failed attempt publishes no partial partition.

## HyperBREP Boolean graph refusals (2026-12-22)

During graph construction, a work or storage refusal while clipping
a retained chart, a supporting line or a full conic now returns
`BooleanError::Geometry(GeometryError::PlanarCurve(...))`. The same
applies to native span extraction on a clipped conic. Inspect the
original blocker for the operation, families and reason. Previously
the graph could carry only an unresolved trim. Geometrically
undecided trims can still appear in a successful diagnostic graph.

A refused reservation for face bounds, retained pairs, graph trace
rows, partition records or face classifications now returns
`BooleanError::Geometry(GeometryError::Numeric(Problem::Exhausted))`.
Retry graph construction on the source solids or a failed partition
or selection on the existing graph. During duplicate removal a
failed spatial comparison can now identify the classification that
exhausted work before the planar intersection starts.

A graph prepares a separate list of cuts for each face. The
`source_index()` of a partition trace addresses that list. Use
`intersections()` for the original face pairs and trim evidence.
Direct face splits still use the caller's input positions.

## HyperBREP planar partition provenance (2026-12-22)

`FaceRef::split_by_curves` can now use the retained surface planner
when a line needs other lines to reach the boundary. For example,
four rays meeting at the center of a square can partition it into
four faces. Inspect each trace's splits for individual cuts, chain
members and loop members. A dangling ray still fails. The network
route checks both spatial endpoints against the plane before using
their projections.

Use the line indices in topology errors directly with the original
input slice. The bridge route previously reported sorted positions
for overlapping or unattached cuts. Two overlapping lines on the
rim could also escape overlap detection when both received boundary
proofs. The planar API now reports `OverlappingFaceSplitTraces`
for that pair. A shared endpoint alone is allowed.

Refusal of storage for public partition histories can now return
`TopologyEditError::Geometry` on face edits or `BooleanError::Geometry`
during graph partitioning and selection. A refused reservation carries
`GeometryError::Numeric(Problem::Exhausted)`. Retry on the source face
or the existing graph after restoring resources.

## HyperBREP branched surface partitions (2026-12-22)

`FaceRef::split_by_surface_curves` can now accept four sections
meeting at the center of a square. The first path cuts the square
in two and exposes the junction for the remaining cuts. The result
has four faces. A cycle connected to the rim by spokes can likewise
contribute to several open cuts. When two paths share both anchors,
the first interior junction can select the face for the next path.

Inputs that returned `FaceSplitTraceNotInSingleRegion` or
`FaceSplitTraceAmbiguous` can therefore succeed. Use each record's
`source_index()` to find the input. An individual split can follow a
chain in the same partition. A dangling arm still fails the edit.
There is no general search over all possible path orders. Graph or
split record allocation refusal can return numeric exhaustion.

## HyperBREP boundary junction loops (2026-12-22)

A polygon of retained surface sections can divide several faces.
`FaceRef::split_by_surface_curves` now keeps junctions on an existing
rim or a crossing support out of the interior loop search. For
example, a diamond joining the four side midpoints of a square
creates four corner triangles and a central diamond. The edit
previously returned `FaceSplitTraceNotInSingleRegion`.

Use each trace's splits to distinguish individual cuts, open chain
members and loop members. A simple diamond wholly inside one face
still creates a hole and an enclosed face. The explicit
`split_by_surface_curve_loop` operation still requires an interior
loop. These rules do not select among arbitrary interior branches.

## HyperBREP bridge hole preservation (2026-12-22)

`FaceRef::split_by_curves` and `FaceRef::split_by_surface_curves`
can now complete a bridge cycle when a separate hole has an exact
curve path but no line and arc contour. For example, three bridges
can cross two holes and leave a parabolic hole on one side. Keep the
native curve. Both resulting boundaries and the assignment of holes
must pass validation. A bridge crossing the parabolic hole still fails.

A refused reservation for boundary pairs, wire compaction or the
per-trace snapshots returns `TopologyEditError::Geometry` with
`GeometryError::Numeric(Problem::Exhausted)`. Restore resources and
retry on the original face. After success use the descendant references
from the returned partition. A retired wire can leave a surviving wire
at a different index.

## HyperBREP partition endpoint diagnostics (2026-12-22)

`FaceRef::split_by_curves` and `FaceRef::split_by_surface_curves`
check both ends of a candidate cut. A resource failure at either end
now stops the partition even if the opposite endpoint misses that
face. Preserve the nested error. A refused endpoint or candidate
buffer gives `TopologyEditError::Geometry` with
`GeometryError::Numeric(Problem::Exhausted)`. Restore resources
before retrying on the source revision.

For retained surface traces, an incomplete pcurve intersection now
reports `GeometryError::PlanarClassificationUnresolved(reason)`
in place of the generic `UnsupportedIntersection`. A resource reason
on any span pair takes priority. Otherwise the first blocker supplies
the reason. For example, `RealSign` means a sign remained undecided.
Isolated contacts in a partial report do not establish all splits.

## HyperBREP surface loop proof failures (2026-12-22)

`FaceRef::split_by_surface_curve_loop` and partitions that use it
can now return `TopologyEditError::Geometry` where another orientation
attempt previously concealed a failure. An unavailable area integral
still permits a simple-loop proof. An inconclusive geometric proof
can still lead to a winding search. Exhausted work, refused storage
and invalid input stop the edit.

Keep the nested error when reporting a failed cut. A planar query can
identify the failed operation and curve family. Refused temporary
buffers in both open and closed chain edits report
`GeometryError::Numeric(Problem::Exhausted)`. After restoring resources,
retry on the unchanged source face. An unsupported contour after the
grid search does not establish that the input is degenerate.

## Hypercurve loop orientation and winding (2026-12-22)

`CurvePath2::simple_loop_orientation` can try another boundary point or
fragment when a geometric predicate is undecided. If choosing a point,
computing its tangent or counting crossings fails for lack of resources,
the query now returns the blocker immediately. This can identify a
`Boolean` operation because orientation uses the arrangement's winding
proof. Cancellation after the final ray can block `Classification`.

Keep the reported operation, family and reason. On `StorageUnavailable`
or `BudgetExhausted`, restore resources and retry on the same path.
Neither outcome establishes whether the loop is simple or which side
contains material. Region point queries also stop when they cannot
reserve space for loop counts, fragment evaluators or incidence flags.

## Hypercurve path intersection failures (2026-12-22)

`CurvePath2::intersect_path` and `CurvePath2::intersection_topology`
use bounding boxes to skip separated pairs when there is more than
one pair. An undecided box still allows exact intersection. A resource
failure while computing a box now stops the query. Preserve the
reported operation and curve family, which can identify a nested
operation such as `NativeTopology`.

Both calls check for denied work before returning a result, even
when all pairs were filtered out. A refused vector reservation for
grouping cuts or listing split records gives an `Arrangement` blocker
with `StorageUnavailable`. Retry either operation on the original
paths after restoring resources. A blocked call establishes neither
disjointness nor a partial split.

## HyperBREP wire contact diagnostics (2026-12-22)

During face validation, a known contact away from the required
seam of adjacent curves now yields `BuildError::SelfIntersectingWire`
even if another span of the same pair is unresolved. A contact at
the seam alone leaves `IncompleteWireIntersection` in force. Treat
the former as a failed simplicity check and retain the latter's
curve positions and span blocker when reporting an incomplete proof.

If the validation path, restriction reassembly or boundary overlap
buffers cannot reserve memory, handle `GeometryError::Numeric` with
`Problem::Exhausted` through the enclosing build or edit error.
An impossible layout gives `Problem::OutOfRange`. Retry a refused
reservation with the original input once memory is available.

## Mapped polynomial point bounds (2026-12-22)

When a native polynomial fiber carries rational maps,
`CurvePoint2::bounds` can return an evaluation blocker with
`StorageUnavailable` if the temporary list of map references cannot
grow. A refused work scope during a map's box proof also retains its
resource reason. Retry the same point with storage or work available.
The map order, original weight checks and public signatures are unchanged.

## Native circle and polynomial storage (2026-12-22)

When exporting exact SVG, handle a construction blocker with reason
`StorageUnavailable` inside `SvgError::Exact` if the writer cannot
record a shared circle frame, a mapped cut on that frame or a
polynomial chart. Retry the original geometry when storage is
available. A higher `max_point_definition_depth` only helps with
nesting limits. The document format and public signatures are unchanged.

## Native point replay storage (2026-12-22)

Exact SVG export can now return a construction blocker with
`StorageUnavailable` if it cannot grow the point traversal stack,
cycle set or source, query and displacement tables. Import reports
the same cause for refused polynomial row storage. Match the blocker
inside `SvgError::Exact`. Retry with the original input once storage
is available. Raising the graph depth limit does not address this error.

`CurvePoint2::definition` reports an evaluation blocker if copying
the coefficients of a retained rational expression fails.
`CurvePointDefinition2::into_point` reports a construction blocker if
its table of replayed sources cannot grow. The latter consumes its
input, so keep the original point or a definition for retry.

The wire format is unchanged. A selected polynomial root requires at
least 12 bytes per coefficient for its source index and two row counts.
If that minimum exceeds the remaining byte budget, the reader now
reports `SvgError::SizeOverflow` before inspecting any source index.
An invalid reference within budget still gives `SvgError::MalformedInput`.

## Directed chord offsets (2026-12-22)

`CurvePath2::approximate_parallel_blend2d_certified` can now offset
a line made by `Curve2::try_line` with stored coordinate pairs at both
ends. Keep the original chord when its point order matters. The returned
line carries an `ExactImage` receipt. Its `construction_source_range()`
of `[0,1]` covers the whole traversal. Use `source_curve()` for the
original chart. `source_parameter_at()` supplies no pointwise mapping.

Adjacent offsets must still meet. The method adds no joins. Nonzero
offsets of chords that require selected endpoint constructions remain
unsupported on this path. Native graphs reuse version 4 records. Update
readers before exchanging these receipts because older fidelity
inspectors reject chord records.

## HyperBREP native graph admission (2026-12-21)

When loading version 17 archives, handle `PersistenceError::NativeCurve`
from `RawModel::from_json` as well as from `RawModel::validate`. The
metadata pass used to include Hypercurve's diagnostic in a JSON error
string. Match the enclosed `SvgError` to distinguish malformed bytes,
unsupported graph records, codec limits and exact construction failures.
For a refused graph buffer, restore capacity and retry the original input.

JSON field errors still use `PersistenceError::Json`. An exceeded
`ArchiveLimits` allowance still reports `PersistenceError::ResourceLimit`.
Existing archives need no conversion.

## Hypercurve native offset replay and line equality (2026-12-21)

The native fidelity inspector now accepts the existing version-four
record for a homogeneous rational Bézier with a circle certificate.
Count one geometry element per homogeneous control. The center and
squared radius add bytes. Inspection checks the record layout. Use
`Curve2::from_native_parallel_fidelity_definition` to verify the circle
and the claimed offset. No conversion of saved definitions is needed.

The exact SVG codec can return `SvgError::Exact` with a construction
blocker reporting `StorageUnavailable` for a refused graph buffer.
Retry the original operation after restoring capacity. Increasing
the decoded byte limit only addresses the corresponding
`SvgError::SizeOverflow` diagnostic.

`LineSeg2` equality now ignores whether a query has cached a copy
of the endpoints as the supporting chord. The ordered endpoints
and the chord defining a trim still matter. Use geometric predicates
when comparing images with different supports or parameterizations.

## Hypercurve verified path offsets (2026-12-21)

When calling `approximate_parallel_blend2d_certified`, handle a
resource refusal separately from a request for a different fit or
corner join. If a scalar check reaches its precision limit, the cubic
fitter can still try a different candidate and verify it independently.
Subdivision stops on shared work denial, explicit cancellation or
storage refusal. A path can also return `StorageUnavailable` when
its span vector cannot grow or
the total number of verification leaves cannot fit in `usize`.
Retry from the source after restoring capacity or work. A count that
exceeds the platform width still cannot be represented.

A proved gap between consecutive parallel segments still returns
`Unsupported`. An undecided endpoint comparison now preserves its
reason. An open path need not close, but a resource refusal during
either closure check stops construction. Public signatures and
serialized receipts are unchanged.

## Hypercurve retained parallel offsets (2026-12-21)

`BezierParallel2::singularity_analysis` can report `StorageUnavailable`
while recording a confirmed cusp. A repeated offset also checks storage
before joining regular pieces or emitting split ranges. Retry the complete
operation after restoring capacity. A blocked analysis gives no evidence
that a span is regular.

An endpoint may be defined by a selected algebraic root whose projection
exceeds the local degree limit. Offset and fillet construction can still
use that root directly. If a shared work limit prevents the attempted
promotion, the caller now receives `BudgetExhausted` and can retry with
a fresh budget. Public signatures and saved geometry formats are unchanged.

## Hypercurve regular offset storage (2026-12-21)

On a regular Bézier span, the offset builder can prove that the speed
is a polynomial and construct an exact rational parallel. If the proof
does not apply, the builder can retain the analytic parallel. A refusal
while attempting that construction now stops the operation. Earlier
versions could continue with the analytic parallel after a refusal.

Callers of `BezierParallel2::exact_pythagorean_hodograph_offset` can
retry a blocked materialization on the same parallel. A completed speed
proof can be reused. Callers of `CurveRegion2::stroke_path` should retry
the complete stroke after restoring storage or work capacity. Public
signatures and saved geometry formats are unchanged.

## Hypercurve stationary offset branches (2026-12-21)

When a Bézier source stops at an interior parameter, the offset
builder compares the two one-sided endpoints and traversal directions.
Previously a refused comparison could leave two spans and let the
stroke builder continue with an incomplete decision.

If this step reports `StorageUnavailable` or `BudgetExhausted`, retry
the operation with sufficient resources. A geometric comparison that
cannot prove a smooth continuation still leaves the spans separate.
Public signatures and saved geometry formats are unchanged.

## Hypercurve selected circle directions (2026-12-21)

Offset joins and filled-face traversal can now resolve a turn between a
circle and a retained parallel when the circle endpoint has no stored
Cartesian coordinates. A matching contact supplies the radius vector
after an exact point comparison. A parallel at a different distance can
share the tangent direction without passing through the contact.

If the point comparison reports `StorageUnavailable`, retry when storage
is available. Previously this refusal could appear as `Unsupported`.
Public signatures and saved geometry formats are unchanged.

## Hypercurve quadratic point incidence (2026-12-21)

`RationalQuadraticBezier2::parameters_for_point` could return an empty
list when a constant residual had an unresolved sign. The corresponding
`contains_point` call returned `false`. Both now report a `RealSign`
blocker if neither coordinate can settle the query. A proved miss still
returns an empty list. A constant curve proved equal to the query still
returns the single representative parameter zero.

If a direct Bézier root, point, bound or contact query reports
`StorageUnavailable`, retry when storage is available. A refused
insertion supplies no partial list of visits or cuts.

## Hypercurve polynomial ray contacts (2026-12-21)

`CurveRegion2::classify_point` and `classify_points` can now report
`StorageUnavailable` when a supporting-line solve previously retried
and returned a location. A refused batch has no usable prefix. Retry
the whole query once storage is available. The same refusal during
rational Bézier coefficient conversion now retains its cause on both
full and trimmed spans.

## Hypercurve retained tangencies and span pairs (2026-12-21)

When a curve intersection stops during span pair discovery, read
`family()` and `counterpart_family()` in operand order. A resource
failure can now identify both supports even when one kernel computed
the predicate. This includes replay of a known overlap and recovery
of a parallel tangent to a circular arc. A missing geometric proof
can still trigger another exact method. Retry a refused calculation
with available resources before using its contacts.

`RationalQuadraticBezier2::conic_kind` can now report
`BudgetExhausted` during evaluation even when the three weights have
immediate rational values. Retry under a fresh work budget. The weight
discriminant alone still cannot establish a finite chart or rule out
collinear controls.

## Hypercurve parallel and circle contacts (2026-12-21)

When intersecting an analytic parallel with a rational circular arc,
handle `BudgetExhausted` or `StorageUnavailable` before using the contact
list. The solver used to fall through to another method after a refused
circle calculation. It now stops that attempt. Retry with a fresh work
budget or cancellation token, or after restoring storage. A geometric
decline can still use an alternative exact method. During Boolean pair
discovery the refusal identifies both families in operand order, including
when the root multiplicity check reports a projection error.

## Hypercurve evaluation on authored restrictions (2026-12-21)

When a query falls outside an authored restriction, match
`CurveOperation2::Evaluation` on `InvalidCurveParameter` for derivatives
as well as points. Derivative range checks previously reported
`Subdivision`. The operation that creates a restriction still uses
`Subdivision`.

An interrupted query on a restricted source can now report
`CurveError::Scalar(Problem::Cancelled)` in place of an ordering blocker.
The check covers the original query scalar across both comparisons,
including hits on stored endpoints. Hold the signal through return and
clear it before retrying. Exact rational storage bypasses this check.
Reversal changes traversal and preserves the source parameter and the
inward derivative at each boundary.

## Hypercurve spline parameter cancellation (2026-12-21)

For a polynomial B-spline or NURBS, check the cause of
`ExactCurveError::Invalid` before rejecting the parameter. A
`CurveError::Scalar(Problem::Cancelled)` during point or derivative
evaluation means the calculation stopped. Earlier versions could
report an ordering blocker during seam or span selection.

The spline and native `Curve2` APIs check the original scalar
parameter before work and before returning, including across periodic
reduction. Keep its `Real::abort` flag set through return and clear it
before retrying the same query. Parameters stored as exact rationals
bypass these checks. Asking to wrap an open spline still reports
`CurveIsNotPeriodic`.

## HyperBREP planar query failures (2026-12-21)

Handle `GeometryError::PlanarCurve(ExactCurveError::Blocked(blocker))`
when a planar query reports `BudgetExhausted` or `StorageUnavailable`.
Inspect `blocker.reason()` and retain its operation and curve family.
Boolean and wire builders wrap the error in `BooleanError::Geometry`
and `BuildError::Geometry`, respectively. Continue to handle
`PlanarClassificationUnresolved` for decisions that supply only a reason.

Earlier versions could accept a later witness, a different periodic lift,
an inverse or a general wire proof after a refusal. Clipped span extraction
could report an inapplicable split. Retry from the original input once
resources are available. Native archive bytes need no migration.

Candidate comparisons also stop on `CurveError::Scalar` carrying
`Cancelled` or `Exhausted`. Inspect the cause in `PlanarCurveConstruction`
or in the `ExactCurveError::Invalid` carried by `PlanarCurve`. Clear the
cancellation signal or replenish the exhausted resource before retrying.

## HyperBREP cylinder support cuts (2026-12-21)

When partitioning a cylinder, handle `BooleanError::Geometry` carrying
`GeometryError::PlanarClassificationUnresolved` with `BudgetExhausted`
or `StorageUnavailable` during meridian extension. Earlier partitions
could continue with the original trace after either refusal. Retry on
the same intersection graph once work or storage is available. The
native archive format is unchanged.

## Constant spans and tensor overlaps (2026-12-21)

Recompute cached intersections of constant rational spans with selected
polynomial graphs. Inspect `CurveIntersectionResult2::parameter_components`
even when the contact and overlap lists are empty. Use
`Curve2::parameter_from_span` on both bounds of the free range before
cutting the original spline. The other operand contributes a single
graph visit. Keep the original denominator exclusions.

For tensor images meeting a cone, retain every returned range. The
curve can stay at the apex for an interval, leave the cone and return
later. When a closed overlap requires an ambiguous spline knot,
`Surface::intersect_curve` can now propagate the same boundary error
as `Curve3::point_at`. Restricting the source first can select a
one-sided endpoint even at the knot. The native geometry encoding
is unchanged.

## Hypercurve crossings on shared arcs (2026-12-21)

Recompute stored intersection and split results for self-crossing
rational Béziers and their rational parallel images. A shared arc
can contain a point visited by two branches. Each visit can meet
the opposite branch, even when the entire arc overlaps. Keep the
ordered parameter pairs when applying cuts. Deduplicating by point
alone can lose a cut on one branch.

## Hypercurve parallel intersection retries (2026-12-21)

When intersecting a selected semicircle with a parallel, a resource
failure in the rational shortcut now ends the attempt. The same rule
applies when the solver tests whether a whole parameter interval
maps to one point. Handle `BudgetExhausted` and `StorageUnavailable`
before interpreting overlap evidence. Retry after restoring the
resource. A geometric uncertainty can still allow another exact
method to decide the intersection.

## Hypercurve region pair refusals (2026-12-21)

`CurveRegion2::intersect_region` now returns an error if any blocker
on a carrier pair reports exhausted work or unavailable storage.
Splitting also preserves that refusal when an earlier blocker on the
pair describes geometric uncertainty. Handle the error before using
the result. For a successful report, check `is_complete()` before
inferring that two boundaries have no other contacts. Geometric
blockers can still accompany certified contacts.

## HyperBREP planar revolution turns (2026-12-21)

`boolean::intersect_faces` can now return a `FacePairTrim::SurfaceRegion`
for coplanar revolutions whose radial turns previously stopped at
`UnrepresentableParameter`. Read the overlap in the plane identified by
`parameterized_on`. A projected straight meridian can use a segment
parameter even when its spatial edge has nonuniform speed. Use the
original face for profile parameters. The native archive is unchanged.
Keep handling the error for cuts without a proved scalar representation.

## Hypercircuit exchange deadline (2026-12-21)

`SubprocessIntelligentPcbExchangeAdapter::with_timeout` sets one
allowance after spawn for writing the request, reading the reply
and diagnostics, and confirming the direct child's exit. The default
remains 120 seconds. A zero allowance expires immediately after spawn.

Close or redirect inherited standard streams in background workers.
Previously a worker could keep the call waiting after its parent exited.
An incomplete transfer at the deadline now returns
`IntelligentPcbExchangeError::Timeout` even if the bytes received so
far form valid JSON. The adapter attempts to kill and reap the direct
child. The caller still owns descendant supervision. On non-Unix
systems an inherited pipe can keep a detached I/O thread alive.

The allowance excludes validation, JSON encoding and decoding, spawn
and OS cleanup. Use external supervision for a deadline on the entire
operation.

## Hyperpath stationary cubic returns (2026-12-21)

Rebuild mixed fragment indices, pair records and cell graphs when a
cubic turns back to an endpoint inside its parameter interval. For
example, the scalar coordinate 3t(2t−1)² returns to zero at 1/2.
The mixed scheduler also cuts at 1/6 and 2/3, the two visits to the
first peak. Each traversal keeps its own edge and source interval.

Use `source_curve`, `start.parameter` and `end.parameter` to relate
the mixed result to the original cubic. A fragment index from the
line/cubic scheduler can refer to a different interval in the mixed
report. Extra cuts do not qualify unresolved line contacts for walks.
Other self-intersections still need explicit splits.

## Hyperpath repeated corner visits (2026-12-21)

Add `MixedCurveFragmentSeparationClass::RepeatedCorner { relations }`
to exhaustive matches. It applies when the boxes meet at a single
corner and at least one fragment starts and ends there. The three
optional corner fields identify the first certified turn in traversal
order. An isolated corner can have as many as four endpoint pairs.

Use `MixedCurveFragmentSeparation::endpoint_relations()` to read all
four entries for any distinct-source pair. Index first by left endpoint
and then by right endpoint, with 0 for start and 1 for end. The method
returns `None` for siblings. A `MixedCurveEndpointRelation::UndecidableTurn`
confirms a shared point while leaving its turn open. Reversing a
closed fragment can now recover a schedule when a later pair supplies
the required turn. Recompute cached refusals and check graph successors
and unresolved walks separately.

## Hyperpath quadratic boundary separation (2026-12-21)

Add an arm for `MixedCurveFragmentSeparationClass::QuadraticBoundary
{ axis, turns }` to exhaustive matches. The axis identifies the shared
extremal coordinate. Read `turns[i][j]` with the left fragment first,
using 0 for start and 1 for end. Each populated entry records one
outgoing turn. Four empty entries mean the images are disjoint.

The three optional fields on the separation record still describe
only `EndpointContact`. They are empty even for a two-contact lens
under the new variant. Recompute cached mixed refusals and inspect
`cell_graph.unresolved_walks` before using face areas.

## Hyperpath quadratic contacts (2026-12-21)

Recompute cached line contacts and mixed envelopes for quadratic and
rational quadratic paths. A chord can now expose endpoint visits
previously reported as `Unknown`. A retracing curve on the line support
can be `Disjoint` from the finite segment while retaining axial inverse
equations. Use the event class to interpret those records.

An exact envelope can now reach the later curve-pair or face checks.
Inspect `cell_graph.unresolved_walks` before using a mixed schedule for
face classification. A returned envelope alone gives no area decision.

## Native handle ownership (2026-12-21)

Release real bounds with Go's `FreeAabb3Real` or Python's
`Aabb3Real.close()`. Use only one cleanup path per export. Go callers
can instead transfer the six coordinates with `TakeAabb3Real`. Python
callers can supply `Real` objects directly to `RealFamily.matrix4`.
Raw pointer inputs still require live owners. Python now searches the
workspace release directory before the legacy path. Set `CSGRS_LIBRARY`
or pass a path to select a particular build before first use.

Install a native TypeScript loader before adopting handles. Read the
`handle` getter directly while the owner is live. It now throws after
`free()` and is no longer an enumerable field. Release every owner before
changing loaders, even after an operation fails. See the
[ownership rules](../bindings/README.md#native-ownership) for cleanup
after errors and the separate obligations for raw outputs.

## Native integer arguments and Go diagnostics (2026-12-21)

Use nonnegative integers representable by the target `size_t` for sample
counts and polyhedron indices. Python, Go and C++ report validation
failure (4) for invalid count conversions in their geometry wrappers.
The C signatures remain unchanged. In C++, select the desired overload
when taking a function address, for example
`Region (*circle)(double, std::size_t) = &Region::circle;` for the
binary64 region type. Validate any conversion you perform yourself.

Native TypeScript loaders can declare `sizeTBits` as 32 or 64. The facade
defaults to a 64-bit range and throws `RangeError` with `status === 4`
on invalid count or index conversion. The loader must still check that
arguments fit its own ABI. The generated WebAssembly bindings have a
[separate contract](#javascript-geometry-counts-2026-12-21).

In Python, `I128.from_int`, `Real.from_i128` and integer geometry now
reject overflow with conversion status 3. Fractional geometry arguments
also fail conversion. For intentional low-word arithmetic, reduce to a
signed value explicitly before calling the wrapper. `I128Family.matrix4`
accepts integers, packed records and checked signed-high/unsigned-low
word pairs. Direct writes into ctypes records can still narrow values.

Go now copies thread-local diagnostics on the thread that returned the
status. Callers no longer need to pin their own goroutine to associate
the message with that call. Handle ownership is unchanged. See the
[native binding guide](../bindings/README.md#counts-and-integer-inputs).

## JavaScript geometry counts (2026-12-21)

Rebuild the generated JavaScript glue and WebAssembly module together.
The JavaScript and TypeScript signatures still take numbers, and the
Rust methods retain their integer parameters. The underlying WebAssembly
exports now take binary64 counts so the binding can reject fractions,
negative values, nonfinite values and integers above 4,294,967,295
before conversion. These inputs throw `GeometryError` with code
`invalid_input` even when geometry would be empty.

Check subdivision levels, shape sample counts, revolution segments and
twisted extrusion slices at the caller. For example, replace
`circle(1, 3.5)` with `circle(1, 3)` only if a triangle was intended.
See [passing counts](../bindings/js/WASM.md#passing-counts) for operation
limits and the separate typed-array boundary.

## JavaScript geometry errors and symbolic directions (2026-12-21)

Catch an ordinary JavaScript `Error` named `GeometryError` for modeling
failures. This now includes point, matrix and vector inputs, vector
operations, plane constructors, curve Booleans, profile conversion and
nonfinite revolution or twisted extrusion parameters. These paths
previously threw strings. Inspect `code` for the category and use
`message` for display. The TypeScript type is `GeometryValidationError`.
Interchange failures retain their separate `GeometryIoError` contract.

For planes, a certified zero normal or certified collinearity gives
`invalid_input`. An unresolved predicate gives `undecided`. If a
constructor refused a terminal zero under the approximate policy, the
error also has its own `approximate512Consumed` field set to `true`.
Absence of that field supplies no general certainty guarantee.

For checked nonzero directions, a shared rational scale can now
establish zero or π in vector and dihedral angles. A negative scale
can also resolve a half turn in `Vector3Js.rotationBetween`. Its
quaternion still uses binary64 output components and the documented
axis selection. No tolerance is applied to close directions.

## Mesh construction failures and normal angles (2026-12-21)

Add `HypermeshError::Scalar { operation, source }` to exhaustive matches.
It carries the original Hyperreal problem for affine batches, midpoint
and centroid arithmetic, reflection and dihedral angles. The modeling
category follows the problem. Existing specialized scalar variants
remain in use. Inconsistent intersection records, including conflicting
rational positions for one construction identity, now report
`SurfaceArrangementFailed` and map to `geometry_failure`. A missing
face index no longer signals storage exhaustion.

For reflection and dihedral angles, handle a terminal zero squared norm
as `PredicateUndecided` with no refinement request. Only a certified
zero establishes a degenerate normal. After checked normalization,
structurally equal or opposite vectors can establish the exact angle
zero or π even when inverse cosine would exhaust refinement.
JavaScript callers of `Vector3Js.angle`, `PlaneJs.reflectionMatrix` and
`PlaneJs.reflectionMatrixWithContext` should catch a `GeometryError`
and inspect its `code` instead of matching a thrown string.

Subdivision requires every triangle index to refer to an original
position. A malformed later face can no longer refer to a midpoint
produced earlier in the same pass. An unaddressable final triangle
array reports `CapacityOverflow` before refinement. A refused working
buffer reports `ReservationFailed`.

## Predicate refinement diagnostics (2026-12-21)

When matching `hypertri::Error::PredicateUndecided` or
`hypermesh::HypermeshError::PredicateUndecided`, bind the new
`refinement` field or use `{ predicate, .. }`. Hypermesh's
`ConvexHullPredicate` keeps its hull `stage` and now also contains
`predicate` and `refinement`. Existing variant names remain available.

Use `Some(hyperlimit::PredicateRefinement { needed, stage })` for a
request from one unresolved Hyperlimit predicate. The dispatch stage
is distinct from the hull stage. Use `None` when constructing an error
without such a request. A qualified determinant of zero, for example,
cannot justify dividing to construct a unique crossing. The source
chain exposes the request when present. The modeling category remains
`Undecided`, including when the classifier requested `Unsupported`.
Matching on the displayed error text can now miss the added detail.

Hypertri's `TdsGeometricViolationD` and `BistellarFlipReportD` expose
`refinement()`. See the 31 December entry for the current report schema.

## Checked geometry buffer reservations (2026-12-21)

Handle `ValidationErrorKind::ResourceUnavailable` for a refused modeling
buffer, marching-squares buffer or Hershey font reservation. These
`AllocationFailed` errors previously mapped to `ResourceExhausted`. The
native errors retain their requested element counts. Bindings that expose
these categories report `resource_unavailable` in JavaScript and status 11
in C. Capacity overflow still maps to `resource_exhausted` and status 6.
Callers may retry a refused reservation after freeing memory.

Segmented revolution now checks the angular table reservation before
sampling a nonempty profile. An empty profile still requires a valid
angle, resolution and addressable table size, but needs no samples.
The operation still checks the policy used to select an empty boundary.
Other allocations during geometry construction can still abort.

## Hypergraphics viewport coordinates and benchmark output (2026-12-21)

Refresh any stored display coordinates and picks for extreme viewports.
`Viewport::center` rounds after translation. Projection preserves the two
rounded edges at normalized ±1, and a finite off-screen projection or pick
can now succeed even if an intermediate displacement used to overflow.
Projection and picking still use `f64`. Keep handling `NonFiniteProjection`
separately from `Ok(None)`.

Consumers of the Hyperparts `queries` and Hyperevolution `fitness` benchmark
logs should read the named totals in place of `checksum`. Those drivers and
Hypergraphics `graphics` now check fixture outcomes. Rebaseline timings with
the same checks enabled on both revisions.

## Hypersdf preview reports (2026-12-21)

Regenerate stored gradient proposals and their connectivity when comparing
extreme scales. Wide finite differences, corner averages and the linearized
projection can now recover finite results. A missing corner position blocks
projection with `NonFiniteProjection`. A kept row must still have a finite
point inside its reported cell when queried.

Both contour reports count missing and nonfinite sample rows. Mesh preview
crossing counts require two finite endpoints at the stored precision.
The mesh consistency check also inspects output positions, normals and
metric labels. These changes affect preview diagnostics only. Replaying
the field remains necessary for claims about the continuous zero set.

## Hypersolve selected polynomial storage (2026-12-21)

Add `SelectedPolynomialArithmeticError::StorageUnavailable` to exhaustive
matches. Extension arithmetic, including `SelectedPolynomialValue::add` and
`multiply`, returns it when a coefficient convolution length overflows or
its output reservation fails. Keep it separate from `ConstructionUnavailable`,
which can let an optional exact construction decline.

Conversion to `SelectedPolynomialError` preserves the refusal as
`Uncertain(UncertaintyReason::StorageUnavailable)`. Division and definition
replay propagate that uncertainty even if an optional inverse failed.
A reached shared work limit takes precedence. Retry with the original
operands when storage is available and any exhausted scope has ended.
Increasing precision cannot fix an unrepresentable buffer length.

## Mesh edge pairing (2026-12-21)

Use the native `TriangleMesh` methods directly.

| Previous call | Replacement |
| --- | --- |
| `mesh.is_closed_manifold()` or `solid::is_closed_manifold(&mesh)` | `mesh.has_paired_indexed_edges()?` |
| `mesh.is_closed_manifold_geometry(&context)?` | `mesh.has_paired_geometric_edges(&context)?` |

The indexed query now returns `HypermeshResult<bool>`. Handle
`VertexIndexOutOfBounds` separately from a negative answer and propagate
edge table storage errors. The old Boolean calls retain their original
invalid-index and infallible allocation behavior during migration.

The geometric query retains its `MeshOutcome<bool>` and checks unique
nondegenerate faces. Inspect both the value and its certainty. Neither
pairing query checks vertex links or self-intersections. Use
`validate_closed_pwn` for the distinct Boolean input contract, which accepts
balanced higher edge multiplicities. See the
[topology examples](construction-evidence.md#choosing-a-topology-check).

## Hyperreal dispatch recording scopes (2026-12-21)

With `dispatch-trace` enabled, `RecordingGuard` now stays on the thread
that called `recording_scope()`. It no longer implements `Send`. Create a
guard inside each worker and return an owned `TraceSnapshot` to the caller.
End the scope before an `.await` if the future needs to be `Send`.

Keep the guard alive for the work being measured. Overlapping scopes
share one set of counters. Dropping a guard in any order leaves recording
enabled until the last guard drops, including when `with_recording`
returns a guard. Previously an early drop could suppress active events
and count later unrelated work. Recollect any traces affected by that
ordering. Use `reset()` to discard earlier counts or `take_trace()` to
retrieve and clear them. Neither operation ends a live scope.

## Hypersolve residual report queries (2026-12-20)

`CandidateCertificationReport` retains the counters computed at replay.
`all_satisfied()` also requires current proofs for all rows and rejects
conflicting totals. `has_certified_violation()` and `has_only_uncertainty()`
inspect current rows even if the counters have become stale. An empty
report answers false to all three. Each query may scan the entire report.

This affects consumers such as Hyperpath jerk schedules. Replacing a
span proof with an unknown status makes that span fail the schedule
check. Replay from the source after changing constraints or bindings.
These queries cannot authenticate edited proofs.

## Hypersolve fixed variables in dense proposals (2026-12-20)

For `x + k = 4` with `k` fixed at 3, the undamped solver now solves
one equation in `x`. Previously the two columns could produce a singular
system. Step limits, BFGS updates and linear report width hints now
cover only free variables. A violated fully fixed model can stop with
`StepTooSmall` on the first iteration. Check the residuals before accepting
a candidate. A rank hint alone cannot establish feasibility or uniqueness.

The public symbolic Jacobians retain both columns in model order. Use
`Variable::fixed` when selecting the columns available to a solver step.
The forward-difference API still returns zero in fixed columns.

## Hypersolve dogleg steps and domain reports (2026-12-20)

Dogleg and Powell hybrid can now take small nonzero steps where a
squared gradient or segment length previously triggered a zero step or
a singularity report. The trust radius still has a binary64 epsilon floor
and the dense solver uses its existing pivot threshold. Use the configured
step tolerance to decide when to stop. Replay the candidate to check
exact feasibility.

`CandidateDomainReport`, `SketchParameterDomainReport` and
`SketchEntityDomainReport` retain the counters computed at preflight.
Validity queries now require the current row statuses and counters to
agree on validity. A violation query looks for a current proof of
invalidity. Both queries may scan the rows. An empty sketch preflight
passes, while the candidate query needs at least one check. Recompute
preflight after changing the model or its bindings. Inspecting a report
cannot replay the original evidence.

## Complete SVG documents (2026-12-20)

Hypercurve's document import functions, `SvgGeometry2::from_svg` and
`csgrs::io::svg::import_svg` require one `<svg>` root with matching
element tags. Earlier versions could return empty or partial geometry
from missing, multiple or unfinished roots. Wrap element fragments in
`<svg>…</svg>`. For a path's `d` string use
`hypercurve::parse_svg_path_data`. Use `<svg/>` for an empty drawing.

Self-closing `<g/>` and `<svg/>` elements now validate the same paint,
transform and nested viewport attributes as explicit start/end pairs.
Fix invalid attributes even on hidden groups. A malformed document
reports `MalformedInput`. Unsupported nested viewport transforms still
report `Unsupported`. Native path records and export formats are unchanged.

## Hyperphysics particle totals, step replay and GJK errors (2026-12-20)

In 0.3.0, replace `FluidFixture3::conservation_report` with `particle_totals`
and `FluidConservationReport3` with `FluidParticleTotals3`. The fields and
sums are unchanged. The debug type name changes. Each record contributes once,
even for a repeated handle. Conservation across time requires a second snapshot
and accounting for exchanges and forces. Update atlas and benchmark filters to
`fluid particle totals` and `exact_fluid_particle_totals`.

Use `StepReplayReport3::symplectic_euler_replay` for velocity-first replay.
The result identifies `IntegrationPolicy::SymplecticEulerReplay`.

Add `PhysicsError::GjkWorkDenied(receipt)` to exhaustive matches. A refusal
observed by the query itself can prevent publication even after the last
support call. Projection refusals retain `SimplexProjection(WorkDenied(_))`.
Inspect the budget receipt through `Error::source` in either case. A failed
distance square root now retains `ScalarOperation` with operation
`"GJK distance"`. An iteration limit still returns an incomplete report.

## Hyperpack exact search placements (2026-12-20)

Include `placements` in `ExactSearchReport3` literals or match with
`..`. The existing `incumbent` remains the verification report.
The solver now returns both fields on success, including an empty
vector for a feasible empty inventory. Use `None` for both fields
on infeasible or unknown outcomes. Rerun search to obtain coordinates
for an older result. The objective alone cannot reconstruct a layout.

Borrow `report.placements.as_deref()` for replay or snapshot export.
Match placements by id and preserve search order to reproduce the
solver’s sum structurally. Replay with the original declarations can
add exact symbolic volumes in a different order. After any edit, run
`verify_packing_3d` again and check the unplaced count.

## Hypercircuit terminal tree length (2026-12-20)

In Hypercircuit 0.3.0 replace reads of
`euclidean_mst_lower_bound.as_ref()` with `terminal_mst_length()`
on both `RoutingQualityReport` and `RoutingQualityNetEvidence`.
The accessor borrows the existing value. Use `.cloned()` for an owned
copy. Use `terminal_mst_length` in struct literals.

The metric is unchanged. It measures a Euclidean minimum spanning
tree on terminal centers. Additional junctions can make a connected
route shorter, so allow negative excess and stretch below one.
Coincident terminals can give zero length and no stretch. If a tree
is unresolved the aggregate tree length is absent. Check the report
issues and validate connectivity and clearance separately.

## Hypercircuit MNA column identities (2026-12-20)

When editing a `LinearMnaSystem` or `AcMnaSystem`, keep one column per
net voltage or branch current. Both `solve_exact` and `replay_candidate`
now return `CircuitError::DuplicateUnknown` for a repeated identity,
even when the candidate values agree. A net and a branch may still
share a name. Keep the candidate and matrix columns in the same order.

Reassemble from the intended circuit or stamps if the correspondence
is uncertain. Successful replay certifies the stored equations only.

## Hypercircuit KiCad dimensions and semantic edits (2026-12-20)

Add `KiCadExportError::DegenerateDimension(field)` to exhaustive
matches. The board writer now refuses to publish a required nonzero
dimension or model scale that rounds to zero. This also applies to
width, clearance, length and diameter settings emitted in rule and
project companions. A scalar rounding failure still returns
`DecimalProjection`. No board or companion report is returned on
either failure.

Retry with more `KiCadExportOptions::decimal_places` on the original
layout. At the default nine places even 0.0000000005 mm rounds to
zero by the ties-to-even rule. Eleven places also retain the smaller
0.00000000025 mm regression exactly. A successful projection does
not certify connectivity, bend clearance or acceptance by external
tools. Review omissions, including any skipped segments.

The `semantic_edit` example now accepts `-h` and `--help` on their own.
Supply exactly five positional arguments for edits. Trailing arguments
are rejected before file access. Output now reports import omissions
and the projected route width alongside edit revisions and export
omissions. Use a fresh output path. Board and companion writes are
sequential and can overwrite existing files.

## Hypercircuit Shockley current replay (2026-12-20)

Recheck stored diode reports that depend on expression structure.
When the normalized junction voltage is rational and its magnitude
is below one, replay now uses `expm1`. This preserves the sign of
tiny forward and reverse currents even when the proposal voltage
rounds to zero. A solve that stopped at `UnknownResidual` can now
produce a candidate and a tolerance decision.

Check `DiodeNewtonSolveReport::status` for convergence. A converged
bias can still have `replay.exact_zero == false`. AC promotion retains
that qualification and the lossy origin of the linearization. A sum of
opposing currents can still leave a strict residual sign unresolved.

## Hypercircuit pulse timing and exponential sources (2026-12-20)

For an admitted pulse, handle `SourceWaveformEvaluationError::Scalar`
with `Problem::Cancelled` when sampling or looking up a breakpoint.
A stop on a non-rational timing input can now reach the caller even
when the cycle index simplifies to a rational. Hold the flag through
return. Clear it before retrying the same session step. Timing
validation still comes first.

Recheck stored structural comparisons of exponential source values
within the first time constant of each ramp. Rational elapsed fractions
below one now use `-expm1(-x)` to retain the residual sign. The exact
law and source parameters are unchanged. Compare values with a certified
predicate if the expression shape can differ.

## Hyperreal certified integer decisions (2026-12-20)

Handle `Problem::Cancelled` from certified floor, ceiling, truncation,
nearest rounding, fractional part and Euclidean remainder. A stop on a
non-rational operand could previously appear as `Exhausted` or be missed
on a warm graph. Keep the flag set through return and clear it before
retrying. Exact rational storage still bypasses these polls. Remainder
checks the modulus before considering the dividend.

For periodic spline evaluation, inspect the cause of
`ExactCurveError::Invalid`. A `CurveError::Scalar(Problem::Cancelled)`
means the scalar decision stopped. Retry after clearing the signal.
This failure no longer enters the approximate quotient fallback.

## HyperBREP spherical latitude charts (2026-12-20)

Revalidate partitioned spheres and coaxial cylinder intersections
previously rejected as `DegenerateShellVolume` or `UnsupportedSolidShell`
when their caps or bands used different longitude origins or opposite
poles. The validator can now establish coverage across those charts.
Keep the original pcurves and traversal. No archive conversion is needed.

## HyperBREP periodic shell admission (2026-12-20)

Handle `BuildError::SelfIntersectingSolidShell` when two rectangular
sheets in a common ring torus chart cover the same open cell. A double
cover could previously report `DegenerateShellVolume` from the vertex
fan. The shell still fails solid admission, including during replay.

Revalidate coaxial sphere and cylinder shells previously rejected as
`UnsupportedSolidShell` or `InwardSolidShell` when their cylindrical
faces used different charts. Exact coincidence and coverage can now
certify these walls even when an axis is reversed. The archive format
and authored charts are unchanged.

## Hyperreal borrowed rational float overflow (2026-12-20)

Handle `None` at the overflow midpoint and above for exact rational
`Real` values. The binary64 midpoint is 2^1024 − 2^970 and the binary32
midpoint is 2^128 − 2^103. The same magnitude limits apply to negative
values. A generic estimate could previously return a signed maximum,
including for binary32 with a cancellation flag attached. An unset flag
now retains rational rounding. Review cached exports near the limits.
The structural `NormalFinite` category still describes the exponent
alone. Symbolic approximations have separate rounding limitations.

## HyperDRC straight KiCad tracks (2026-12-20)

Regenerate version 22 board reports, compare findings and review waivers
before using version 23. Noncoincident straight tracks now use the exact
source coordinates and width to construct perpendicular end caps.
A horizontal 0.11 mm track at y = 1 mm spans 0.945 through 1.055 mm.
The previous projected corners could trigger a width violation at the
0.11 mm limit. Diagonal tracks can now have algebraic corners. Projection
for reports can lose distinctions present in the copper.

The loader retains its finite input range checks and rejects collapsed
projections. Coincident endpoints still give a disk. Review round end
effects separately. The example configuration now inherits its eleven
shared USB constraints, so changing the parent affects both pair members.

## Performance atlas initial-call outcomes (2026-12-18)

In `perf-atlas/1`, treat both `ok-ceiling` and `error-ceiling` as time
stops. Only the latter reports a failed callback. The seventh point
field can hold a success note or a failure reason. The eighth is null
because a stopped warm-up supplies no resource measurement. Older
`ceiling` rows have unknown outcomes.

For grids, read each entry of `time_ceilings` as a zero-based row,
column and optional message. Read the decision from `errors[row][column]`.
Older writers omitted this list and set every time stop's error flag
to false. Their grids cannot reliably identify which cells stopped.

Resource runs now check the warm-up duration at callback return, before
result destruction and without private stack setup or scanning. Historical
runs included those costs. This can change which samples are reached near
the limit. Measured resource calls retain their existing windows.

## Hypersdf dual contour grids (2026-12-17)

Exhaustive matches on `SdfDualContouringBlocker` need two new arms.
For `ZeroGridStep(axis)`, choose distinct grid layers before requesting
volume validation. For `UndecidedGridStep { axis, needed, stage }`,
retain the comparison diagnostic and obtain a nonzero proof before
retrying. The report identifies the first blocked axis in x, y, z order.
Either step direction is valid. Preview point sampling still allows
repeated positions.

## Hyperparts query scores (2026-12-17)

`QueryCandidate::rank` now uses `isize` to hold the score of any
representable constraint vector. Use `isize::try_from` when assigning
an existing integer and `i32::try_from` when sending the score to a
32-bit field. The weights and family ID tie breaker are unchanged.

## Hyperevolution interval admission (2026-12-17)

Handle the new `InvalidIntervalBounds` variant of `SelectionError` and
`HillClimbStopReason` for reversed endpoints. Supply an ordered enclosure
or correct the evaluator. An undecided order still needs a proof and
returns `UnknownComparison`. Check the stop reason even with a zero scan
budget. Replay acceptance alone does not certify the starting interval.
Both selectors now check bounds even when only one accepted entry remains.

## Hyperevolution division diagnostics (2026-12-17)

For `GpRealExpr::eval` and `eval_gp_batch`, handle
`GpValidationIssue::DivisionByZero` for a proved zero divisor and
`GpValidationIssue::DivisionFailed(problem)` for other scalar failures.
Exhaustive matches need the new variant. Keep `Problem::UnknownZero`
unresolved even for a zero numerator.

## Hypergraphics camera decisions (2026-12-17)

Handle `Error::IndeterminatePredicate` when a zoom or projection domain
check reaches the approximate terminal. This also applies to
`ExactCamera::project_point`. A terminal equality could previously
produce `InvalidCameraParameter` for a positive factor. Preserve the
camera on failure and distinguish an unresolved comparison from a
proved domain violation. Binary64 projection checks still apply after
certification.

## Assembly links (2026-12-17)

Insert a fresh step before adding its children. Inserting a node
with retained children now returns `AssemblyError::InvalidLink` for
the first copied child. A cloned leaf still accepts a new parent.

Preserve the tree when editing nodes. The bill of materials and manual
reject broken links, repeated visits and unreachable entries even in
branches that supply no quantities. Check `PosedAssembly::blockers`
before consuming a drawing. The pose traversal reports bad links and
keeps the usable branches. A local exploded view checks only the
selected subtree. Traversals use heap storage for deferred visits.

## Assembly quantities (2026-12-17)

Handle the new `Result` from `csgrs::parts::bill_of_materials` and
`csgrs::parts::assembly_manual` before accessing report fields. Both
use `AssemblyError`. For example, use `let bom = bill_of_materials(&doc)?;`
in a function that propagates assembly errors.

Handle `InstanceCountOverflow(id)` for a step or part whose ancestor
product exceeds `u64::MAX`, and `LineTotalOverflow(id)` for the
contributor that exceeds the limit for a category and key. The old
reports could omit parts, substitute zero or saturate. Manual totals
could panic or wrap. Count errors now prevent output and drawing path
callbacks. Missing instructions remain in a successful manual’s blockers.

`InvalidLink(id)` identifies a bad link encountered in traversal.
Counts edited to zero now yield `ZeroCount` when counted.
`instance_count` retains its optional return type and now returns
`None` on zero counts and broken or cyclic parent chains. Keep the document a
consistent tree. Counting does not validate geometry or every node.

## Voxelis VTM placement and read errors (2026-12-17)

Use `voxelis::io::import::read_vtm` with a buffered file, the node
budget and `VtmReadOptions` to handle a failed read as an `io::Error`.
The optional `max_payload_bytes` applies to uncompressed data. It
excludes decoder state, node storage and model tables. The default
keeps the previous uncapped payload size. The existing path function
`import_model_from_vtm` still panics on errors. Neither reader prints
the file header.

Supply positive finite chunk edge lengths, including the stored length
when overriding placement. Negative local dimensions are invalid.
Signed chunk positions remain supported. VTM export now rejects invalid
placement before opening the destination. Both `vtm-export` and
`vtm-viewer` report invalid models before export or graphics startup.

## Hypermesh face subdivision (2026-12-17)

Handle `HypermeshError::TriangulationScalar(problem)` when solving for
a projected crossing’s missing coordinate fails. The previous arrangement
diagnostic always called the projection coefficient zero. Inspect the
cause to distinguish `DivideByZero` from `UnknownZero`. The modeling
layer reports these as invalid input and undecided respectively.

Reserving an unchanged face’s triangle row can now return
`ReservationFailed` instead of aborting. Collinear line and membership
tables preserve their contents when endpoint storage is refused.
Unrepresentable sizes yield `CapacityOverflow`. Retry subdivision
from the original meshes.

## Hypermesh cell winding storage (2026-12-17)

Handle `HypermeshError::ReservationFailed` during cell classification
if the allocator refuses the incidence lists, winding rows, visitation
marks, traversal queue, or the compact source hierarchy’s query stack
or matching face IDs. These requests could previously abort. An
unrepresentable size still yields `CapacityOverflow`. Retry the whole
operation with the original inputs. The public BVH callback API is
unchanged.

## Hypermesh radial scratch storage (2026-12-17)

Handle `HypermeshError::ReservationFailed` if the allocator refuses
space for a radial ring or its coincident layer boundaries. Both
reservations now precede the side joins for that edge. A size that
cannot fit still yields `CapacityOverflow`. Retry from the original
operands after a refusal.

## Hypermesh facet assembly (2026-12-17)

Handle `HypermeshError::ReservationFailed` for refused growth of the
facet index, bundles, contributions and offsets, winding transitions,
side counts, radial edges and their uses, and final geometric facets.
Growing the bundle or edge list could previously abort the process.
Retry assembly from the original meshes. Unrepresentable sizes still
yield `CapacityOverflow`. Invalid internal triangle ranges and missing
winding rows fail before use, even when coincident sheets cancel.

## Hypermesh corefinement storage (2026-12-17)

Handle `HypermeshError::ReservationFailed` when a face needs more space
for contacts or constraints. An allocation refusal during a cut could
previously abort the process. The error also preserves the native cause
for addressable reservations of incidence facts, face work, graph point
remaps, offsets, triangle rows, retained vertex marks, overlay point
IDs and propagated edge contacts. Retry the whole operation with the
original meshes. Unrepresentable counts still yield `CapacityOverflow`.
This covers those reservations only.

## Hypermesh segment-plane interpolation (2026-12-17)

Include `HypermeshError::SegmentPlaneScalar(problem)` in exhaustive
matches. A failed crossing interpolation previously returned
`UnknownClassification`. The original Hyperreal problem now remains
available through `Error::source()`. The modeling layer classifies
`UnknownZero` as `Undecided` and `DivideByZero` as `InvalidInput`.
A failed optional three-plane construction can still fall back to
interpolation without reporting an error if interpolation succeeds.

## Hypermesh polygon intersection storage (2026-12-17)

Handle `HypermeshError::ReservationFailed` for addressable reservations
of polygon vertex rows, embedded-input groups and their directed edges,
coplanar sign matrices, point queries, edge predicates and contact
candidates. The operation label and original collection error are
available for diagnosis. Retry with the original polygons when storage
is available. Size arithmetic and compact index overflow still yield
`CapacityOverflow`.

## Hypermesh intersection graph storage (2026-12-17)

Handle `HypermeshError::ReservationFailed` when the allocator refuses an
addressable request for face counts, face-pair facts, events, segments,
construction recipes, offsets or ordered rows. The error retains the
operation label and original collection error. Retry the operation with
the same inputs once storage is available. A count outside the compact
index range or an unaddressable inline byte count still yields
`CapacityOverflow`. This change covers the graph builder’s explicit
reservations.

## Hypermesh planar reduction storage (2026-12-17)

Handle `HypermeshError::ReservationFailed { operation, source }` when an
addressable reservation fails for source plane class rows, planar
reduction vertices, incidences, directed edges, facets, vertex fans,
projected polygons or lifted triangles. The operation label identifies
the table and the original allocation error remains available through
`Error::source()`. Unrepresentable counts and inline byte sizes still
yield `CapacityOverflow`. These checks cover the explicit reservations.
Optional coordinate sharing still skips its entire pass if it cannot
reserve scratch storage.

## Hypertri collinear point sets (2026-12-17)

For four distinct collinear sites, handle a successful empty triangle
list from `cdt::delaunay`, `cdt::delaunay_spatial` and the Delaunay
constraint builders with no requested edges. The finite binary64
adapters follow the same rule. The point table stays in input order.
Check the returned certainty before interpreting collinearity as
certified. Duplicate sites and requests to realize protected segments
on a line still fail. The orientation-only hull builder retains its
separate input requirements.

## Hyperpath cell walks with unresolved area (2026-12-17)

Include `unresolved_walks` in literal construction and exhaustive patterns
for `CurveArrangementCellGraph`. Use `CurveArrangementCellGraph::empty()`
for a graph with no incidence. A conic or mixed graph can have linked
half-edges even when its face list is incomplete. Check for missing
successors and unresolved walks before relying on the face inventory.

Match `CurveArrangementUnresolvedWalk::Integral` to locate the first
missing contribution. The `Sign` variant retains the exact doubled area
and the reason comparison with zero stopped. Follow `next` from the
recorded directed edge to replay either walk. While any such walk
remains, retained bounded faces have uncertain roles. A representative
or a list of proved containers does not establish the final depth.

Schedulers that require complete areas now report an undecided area
sign as `UndecidableCellArea { edge }`. Reserve `UndecidableCellOrder`
for failures of local ordering.

## Hyperpath rectangular board bounds (2026-12-17)

Update callers of `PcbBoardOutline::new` that expect `&'static str` to
accept `hyperpath::BoardBoundsError`. Match `Reversed(axis)` for a proved
negative extent. Handle `Unresolved { axis, needed, stage }` as a missing
order proof and retain that diagnostic when propagating the failure.
Only the reversal keeps the previous display message.

The constructor still checks x first and stops on the first failure.
Both policies require certified order. Equal coordinates are valid.

## Hyperpath coincident cell edges (2026-12-17)

Rebuild cached curve cell graphs from the original sources and cuts.
An edge now retains at most one visit from each curved source. A
retraced curve split at its turn can therefore contribute two edges
even when another curve covers the same span.

Coincident edges between distinct vertices occur in opposite orders
at their ends. This can change half-edge successors and recover
nonzero faces. Use fragment references to recover source traversal.
The outgoing order alone does not assign overlap ownership.

## HyperBREP bilinear section archives (2026-12-17)

New plane sections of bilinear patches can encode the same exact
coordinates with smaller arithmetic expressions. Recompute byte
snapshots for regenerated sections after checking the parameter maps
and both surface images. The archive format and admission limits are
unchanged. Existing archives retain their original expressions. To
obtain the compact construction, repeat the cut on the source patch.

## Hypercircuit schematic source history (2026-12-17)

`Design::add` now records an inline symbol definition before its
placement. Both refer to the symbol constructor. Existing source maps
still decode. Rebuild from the authoring program to obtain missing
declaration sites. An old map alone cannot recover them.

Treat generated wire IDs as opaque. After deleting or renaming wires
or introducing a collision, `Design::connect` can use a larger suffix
than the current wire count. Keep the ID of the actual replacement
when updating sheet membership, presentation or external references.
Automatic allocation never reissues an earlier generated ID in the
same design. Manual edits can still reuse a key.

Use `Design::check` to obtain ordered source locations. Two identical
wire findings may now point to different endpoints. Keep both in
validation order. The source map retains all recorded calls for a pin
binding and the entry points for direct edits. It cannot identify the
individual writes made through a mutable reference.

## Hypercircuit tuning search (2026-12-17)

Add a `Search` arm to exhaustive matches on `LengthTuningIssue`,
`PhaseTuningIssue` and `PhaseTuningSynthesisIssue`. For a rejected
phase member, inspect its length report in `members`. Synthesis
includes the net when the failure belongs to one member.

- `TuningSearchError::Undecided` identifies the comparison, required
  refinement and decision stage. This covers length, span and skew
  comparisons previously reported as generic ordering or skew failures.
  The old variants remain available. A line constructor can still return
  `LengthTuningIssue::IndeterminateOrdering`.
- `WorkDenied` carries the solver receipt. Retry in a fresh scope
  with sufficient resources and a live cancellation token.
- `Storage` identifies the cycle count whose point or segment buffer
  could not be represented or reserved. Check the requested dimensions
  and available memory before retrying.

The search chooses the smallest count in the closed tolerance interval.
Each cycle adds twice the amplitude and consumes twice the pitch. Both
products now use the full count even above half the native integer range.
An unreachable length and a span too short for the selected count remain
separate outcomes. The cycle limit alone cannot bound total search cost.

## Hypercircuit placement anchors (2026-12-17)

After editing a footprint or binding, resolve any
`InvalidPlacementConstraint` before retrying a pin or pad distance
rule. Check the existing placement and land pattern for duplicate
identities. Each selected physical pad must occur exactly once. Each
selected pin needs one binding and at least one mapping, with a
distinct existing pad for every mapping. A pin may still use several
pads. Its anchor is the equal-weight mean of all their transformed
centers. A missing pad invalidates the rule even if other pads remain.

## Hypercircuit pair and tuning checks (2026-12-17)

Exhaustive matches on `LayoutDimension` need `DifferentialPair`,
`LengthTuning`, `PhaseTuning` and `TuningSynthesis` arms. Inspect
`DifferentialPairCheck` or `TuningCheck` to identify the requirement.
The synthesis group ID names a proposal and may have no retained
declaration. The document format is unchanged.

Handle `Dimension(LayoutDimensionError)` in `LengthTuningIssue`,
`PhaseTuningIssue` and `PhaseTuningSynthesisIssue`. A missing strict
proof carries the refinement and stage. A work refusal carries the
solver receipt. Phase realization and synthesis report the first
layout issue after their own input checks. Inspect `PcbLayout::validate`
for simultaneous board defects.

Handle `LengthTuningIssue::InvalidPattern` even for a length already
within tolerance. Restore a unique pattern and explicit route on the
selected net, at least three region vertices, positive target, pitch
and amplitude, nonnegative tolerance and a nonzero cycle limit.
Automatic selection also requires an unambiguous replacement key.

After editing rules directly, repair the patterns and optional pair
before declaring a group. A pair skew bound must be positive when
present. A phase group may require zero skew. Failed fluent declarations
add no source trace. Retry an undecided check with stronger evidence
and a denied operation in a fresh solver scope.

## Hypercircuit layout dimensions (2026-12-17)

Add a `Dimension(LayoutDimensionError)` arm to exhaustive matches on
`LayoutValidationIssue`, `PlacementResolutionIssue`, `RoutingAdapterError`
and `GeometryMaterializationError`. Use `dimension()` to identify the
physical layer, via, style or net class. A layer index counts every
entry from zero, including nonconductors. `ViaCheck` distinguishes the
land, bore, drill fit and each mask opening. `NetClassCheck` identifies
the sign or effective diameter comparison.

For `Undecided`, retain the requested refinement and decision stage.
For `WorkDenied`, retain the solver receipt and retry in a fresh scope.
The existing `LayoutValidationIssue::UndecidedViaDimensions` still
reports unresolved effective drill fit. Placement, routing and
materialization expose that comparison as `NetClassCheck::ViaFit`.
Routing and materialization report the first layout finding after
circuit validation. Inspect `PcbLayout::validate` for concurrent issues.

Fluent via, style and class declarations can return
`DesignBuildError::UndecidedLayout` or wrap `CircuitError::WorkDenied`.
They publish no record or declaration trace on failure. After direct
edits, repair the effective named style or override its selection.
Child classes also recheck inherited signs when an ancestor has a
dimension failure. The wire format is unchanged.

## Hypercircuit handles after direct edits (2026-12-17)

After editing a `Design` directly, restore unique keys before using a
handle in a fluent request. Ambiguous references return the existing
`DesignBuildError::ForeignHandle`. Keep handling specific errors for
missing nets, instances, models and pins. Ownership checks such as
`belongs_to` do not look up retained records. A compatible replacement
under the same key remains addressable.

`BusHandle::members` keeps the original order. A new slice reads the
current order and requires distinct live nets in the selected range.
Placement rules require live instances. Recheck class ancestry, named
via styles, routes and tuning targets after board edits. An unrelated
broken inheritance chain no longer suppresses a new class's via checks.

Before binding a module, repair the local net and port tables of both
designs and check for name collisions with retained subcircuits.
`ModuleBuildError::Hierarchy` can now carry a local
`HierarchyError::InvalidLibrary` during instantiation. Its issues
identify the affected circuit definitions. Bindings follow the current
child port, while `PortHandle::net` retains the original net. Failed
requests leave the parent unchanged. No serialized fields changed.

## Hypercircuit route checks and reusable parts (2026-12-17)

Update exhaustive matches on `LayoutValidationIssue`,
`PlacementResolutionIssue`, `RoutingAdapterError` and
`GeometryMaterializationError` to handle `RouteGeometry`. Inspect the
contained `RouteGeometryError`. For `Undecided`, use the route ID,
`RouteCheck`, requested refinement and decision stage. Junction indices
identify the preceding segment. Bend indices count all segment types
from zero. For `WorkDenied`, retain the solver receipt and retry in a
fresh scope. Routing and materialization report the first layout issue.
Inspect `PcbLayout::validate` for the full list.

`NonPositiveRouteWidth`, `DisconnectedRoute` and `InvalidRouteArcWidth`
now require a proved defect. The fluent `Design::route` returns
`DesignBuildError::UndecidedLayout` for a missing proof and
`DesignBuildError::Circuit(CircuitError::WorkDenied(_))` for a stopped
solver. A rejected route can be resubmitted under the same name.

After direct edits, keep one record per definition key. A reusable
instance requires the original set of model pin names, a unique
footprint when declared and a matching symbol definition when placing
units. Restore missing or ambiguous records before retrying a
`ForeignHandle` error. Export reads the live records and validates the
portable definition. Both inline and reusable parts need free instance,
component and requested placement keys. A reusable symbol also needs
its generated key and instance-unit pair free. These checks precede
insertion. Run `Design::check` for other edits within the records.
No native document encoding changed.

## HyperDRC waiver files and spreadsheet warnings (2026-12-17)

Check every `--waiver` file before rerunning a release review. An unknown
key at the top level or inside an entry now stops loading before any
waivers apply. For example, change `"layer": ["B.Cu"]` to
`"layers": ["B.Cu"]`. Previously the unknown selector disappeared and
a remaining check selector could suppress findings on other layers.

Use `waivers` for the list. Entries accept `id`, `check`, `layers` and
`message_contains` for selection, plus `reason`, `owner`, `review_date`,
`source` and `geometry_hash` for review. Move custom metadata outside
this file. Generated waiver stubs still load. Missing review details
remain a separate governance concern.

Refresh diagnostic snapshots. Under each artifact table role, check
`spreadsheet-worksheet-unreadable` and `spreadsheet-formulas-unreadable`
alongside merged-region and XLSX metadata warnings. A cached range
can be empty even when the underlying XML is incomplete. A failed XML
part contributes no feature counts. The package scan can still report
partial totals from other sheets. Style counts separate base and cell
formats. Conventional drawing, media, comment, chart and pivot part
counts exclude directories, symlinks and unrelated chart styles.

## HyperDRC GenCAD and IPC-2581 evidence (2026-12-17)

Regenerate package inventories and diagnostic snapshots. GenCAD, GCD,
IPC2581 and CVG suffixes select exchange readers before artwork or
IPC-D-356 keywords. Generic CAD and XML names still need a format hint.

GenCAD counts declarations separately from their child commands. Unique
names retain quoted spaces, case and embedded hashes. Numeric line counts
exclude comments, quoted labels and nonfinite tokens. Check
`manufacturing-handoff::gencad-invalid-record` when totals are unavailable.

IPC-2581 counts use whole local names. A package reference contributes a
name, while a software package or part number does not. Pad stacks do not
contribute to stackup counts. An unrelated document, including HyperDRC's
XML review companion, receives `manufacturing-handoff::ipc2581-unsupported-root`.
Malformed XML can produce `manufacturing-handoff::ipc2581-xml-invalid`
or `drawing::svg-invalid` with the start line of the rejected event.
The shared reader withholds partial inventories.

## HyperDRC inspection handoffs (2026-12-17)

Regenerate input inventories and diagnostic snapshots. SVF and BSDL
suffixes identify boundary-scan handoffs on their own. Use separate
filename tokens for AOI, ICT and BON, optionally followed by digits.
Words such as `carbon` and `prediction` no longer select the inspection
reader. Fixture reports and AOI XML now reach it. Explicit IPC-2581
XML and IPC-D-356 text keep their exchange roles.

SVF counts include configuration, scan headers, trailers and parallel
I/O. Comments and incomplete commands do not contribute. Check
`manufacturing-handoff::boundary-scan-unterminated` for the start
line of an unfinished recognized command.

Table rows can include quoted newlines. Fix malformed quotes, mismatched
widths or competing result headers at the line reported by
`manufacturing-handoff::test-inspection-table-invalid` before relying
on a tally. Pass labels are `PASS`, `PASSED` and `OK`. Failure labels
are `FAIL`, `FAILED` and `ERROR`. Open and short labels may include
the word `CIRCUIT`. `FAIL: OPEN` and `FAIL: SHORT` also count as failures.
Matching ignores ASCII case and surrounding whitespace. Other nonempty
values such as `BYPASS` contribute only to `other-results`.

## HyperDRC KiCad JSON diagnostics (2026-12-17)

Regenerate report snapshots. Discovery recognizes `kicad_drc.json` as a
manufacturing handoff. This filename and `*_statistics.json` take precedence
over artwork and test keywords. Converted sidecars now include the source
hash and transformation history in `inputs`. These fields describe the run
that discovered the files. Use a clean destination for each conversion.

Count one diagnostic per DRC entry, with affected descriptions in its
message and its one-based JSON line when available. Excluded entries carry
a warning and retain the supplied severity. Expect
`kicad-drc::report-invalid-structure` for unsupported report shapes and
`kicad-drc::report-invalid-entry` for malformed entries. Arbitrary nested
descriptions no longer generate errors. Unknown severity labels default
to error.

Statistics summaries count unsigned integer fields without a machine-word
limit. Only direct Boolean `filled` fields on objects in `zones` arrays
contribute to `filled-zone-values`. KiCad reports reject duplicate decoded
keys. JSON tables, glTF and KiCad reports reject unpaired surrogate escapes,
including in unselected metadata.

## HyperDRC ODB++ handoff reports (2026-12-17)

Regenerate reports and check the input roles. Discovery gives `odb`
archives with ZIP, TAR, TGZ or GZ suffixes priority over artwork,
netlist and inspection keywords. GZ denotes gzip-compressed TAR.
An unpacked job with `matrix/matrix` and a `steps` directory now appears
as a manufacturing handoff. Recursive discovery leaves those two trees
to the job reader. Supply standalone artwork elsewhere or by direct path.

Tree counts exclude directory entries and links. Step identities include
the job prefix and retain case. Only `eda/data` contributes component
line counts. A successful read can report zero lines. Under
`manufacturing-handoff::`, handle `odb-content-truncated` and
`odb-content-unreadable` by member path. In either case expect
`odb-content-partial` in place of `odb-content-summary`. These are
review counts, with no claim of semantic import.

## HyperDRC raster reports (2026-12-17)

Regenerate drawing and preview reports. For a recognized header with
a conflicting suffix, expect `drawing::raster-format-mismatch` or
`manufacturing-handoff::review-image-format-mismatch` before the
summary. The summary names the detected format. Missing, contradictory
or zero dimensions can now yield `-unknown-dimensions`. Core BMP and
simple WebP headers can now supply dimensions.

Read `ratio=width/height` for the exact pixel ratio. The `aspect` display
rounds to six decimal places with ties to even and uses the fraction
when rounding would display zero. A header summary does not certify a
complete image or a physical measurement.

## HyperDRC drawing evidence (2026-12-17)

Regenerate package reports and check the input roles. During discovery,
`is_gerber_path` and the IPC-D-356 heuristic exclude PDF, DXF, DXB,
SVG, DWG, SAT, SAB, ACIS, PS, EPS, PLT, HPGL, HPG, PNG, JPG, JPEG, TIF,
TIFF, BMP and WebP suffixes. Rename mislabeled artwork or supply it
directly. For drawings without a recognized role in the name, specify
`--fab-drawing`, `--assembly-drawing` or `--rout-drawing`.

DXF counts include complete numeric pairs within individual entities.
Decimal extrema can retain exponents and more than six decimal places.
Missing bounds can accompany `drawing::dxf-invalid-group`,
`drawing::dxf-unpaired-coordinate`, `drawing::dxf-invalid-coordinate`
or `drawing::dxf-number-unavailable`. Each code identifies its first
affected line. The bounds describe source fields only.

SVG dimensions come from the root. Foreign elements no longer contribute
to the inventory. Check `drawing::svg-invalid` for structural, namespace
or attribute errors. No public signature changed.

## HyperDRC mechanical package evidence (2026-12-17)

Regenerate package reports. During automatic discovery, `is_gerber_path`
and the sidecar readers now reserve STEP, STP, STEPZ, STL, OBJ, PLY, GLB,
glTF and U3D suffixes for mechanical files. Rename any artwork that used
these suffixes or supply it as a direct Gerber input. This affects names
such as `outline.stl` and `ipc356.obj`. Public signatures are unchanged.

Use diagnostic codes and source lines when reviewing missing vertex
bounds. A malformed position produces `invalid-vertex` and refusal by
the exact parser produces `number-unavailable` after the format prefix.
Reported extrema can contain exponents and more than six decimal places.
Check binary STL and GLB length warnings and glTF array shape and duplicate
key errors. Each mechanical summary is evidence for manual review only.

## HyperDRC structured production tables (2026-12-17)

Regenerate production artifact reports and review waivers for placement
collisions, quantity and rotation disagreements, invalid numbers and
spreadsheet warnings. Check names and public signatures are unchanged.

- Supply valid tables for `.json` sidecars. Mixed row shapes, duplicate
  decoded keys and collisions between flattened headers within a row
  now fail table loading. JSON decimal and exponent tokens pass directly
  to field parsers, so nearby placements can remain distinct.
- Check the new `spreadsheet-binary-numbers` diagnostic. A workbook
  floating cell contributes the exact value returned by the reader.
  Use text for a required decimal spelling such as `0.1`.
- Each explicitly named sheet must exist and have rows in each workbook
  for that role. Omit the sheet flags to use automatic header matching.
  Parser diagnostics now use the same sheet selection as readiness.
  Duplicate columns and hash-prefixed rows can expose additional issues
  that previous exports hid.

## HyperDRC package names and Gerber metadata (2026-12-17)

Regenerate file manifest and production artifact reports and review
waivers tied to changed findings. Recheck automatic Gerber layer
selection. Explicit CLI selections and public signatures are unchanged.

- Only the last path component supplies filename evidence. Both slash
  styles delimit components. Full paths still identify sources. Words
  such as `review` no longer imply a revision, and `Revision_A` and
  `revA` agree.
- An explicit copper side takes precedence over the layer number and
  subsequent qualifiers. When supplied to role inference, a function
  with an empty comma field falls back to the name. The geometry
  importer can reject malformed files before these checks run. Correct
  import errors first. Review parser warnings and supply an explicit
  role if a filename cannot identify the intended layer.
- Empty positions in software, project and part declarations remain
  visible in comparisons. A declared date must have an ISO day followed
  by end of input or `T`, or a standalone compact day in 2000–2099.
  The manifest compares written days without time zone conversion.
  A parser warning can still accompany a compact day.

## HyperDRC mechanical outline checks (2026-12-17)

Regenerate mounting-hole edge, panel-feature outline and edge-plating
reports and review affected waivers. The check names and signatures
are unchanged. Finding counts, polygons and evidence identifiers can
change.

- A rectangular board now uses the same outside-area rule as other
  outlines. Only proved containment skips subtraction. A warning
  includes the outside components strictly above `min_area` and the
  drill center. A negative expanded radius produces uncertainty and a
  zero radius leaves no material. An inconclusive comparison alone
  cannot establish a breach.
- Panel graphics and outside copper now need finite report rings only
  when they qualify for reporting. A nearby plating-labeled net can
  still produce a marker without an outside polygon.
- Review geometry uncertainty alongside independent findings. A failed
  local check can coexist with other warnings for the same board.
  Shared work denial blocks the board review.

## Hypercurve Bézier range equality (2026-12-17)

Comparing a `BezierParameterRange2` with a `ParamRange` now compares
each endpoint by representation in traversal order. An algebraic
selection stays distinct from a direct scalar even if a clone has
learned its exact value. Previously two equal ranges could give
different answers against the same scalar range after a cache update.

To compare currently stored scalar views, use
`range.scalar_endpoints() == Some((other.start(), other.end()))`.
To request reconstruction, call `promote_represented_exact_endpoints()`
and handle the result. Endpoints that cannot be materialized stay
algebraic. For a comparison by value in a common parameter chart, use
`BezierParameter2::cmp_by_refinement` on the corresponding endpoints
and propagate any blocker. The geometry and traversal are unchanged.

## HyperDRC production artifacts (2026-12-16)

The [package review](../crates/hyperdrc/src/checks/README.md#artifact-checks)
keeps both public entry points and all input types. Consumers comparing
warnings or baselines should account for these changes.

- Coordinates and component heights accept one optional `mm` suffix.
  Rotations accept one optional `deg` suffix. Case is ignored. Wrong or
  repeated suffixes no longer supply numeric keys. Different designators
  must share the same exact point and side to produce a placement collision.
  Repeated rows for one designator still get their own warning.
- Supplied tables with a recognized reference heading participate in
  comparisons even when empty. Omitting a file supplies no evidence.
  Unfitted parts are known BOM references for netlists. Placing one still
  produces a population warning. Padded ranges preserve their leading zeros.
- A placeholder contributes no part comparison key. Value and footprint
  conflicts are checked independently. A fitted row with a blank quantity
  now warns. Counts distinguish exhausted exact expansion from malformed
  data. Price checks reject repeated currency marks and broken thousands
  groups. Orientation marks are separate from numeric angles.
- Release dates must be valid calendar days. Parent directories and the
  word `review` no longer create revision conflicts. The checker recognizes
  equivalent layer-count spellings and checks word boundaries for
  ambiguous abbreviations and listed order parameters.

## HyperDRC Gerber metadata (2026-12-16)

The public types and entry points keep their names. Consumers of
[the report](../crates/hyperdrc/src/gerber_metadata.rs) should expect
different counts and warnings on these inputs.

- Count contour segments in `coordinate_operations`. A `D01` inside
  `G36`/`G37` adds a segment without using an aperture, as specified in
  [Ucamco Gerber 2024.05, section 4.8](https://www.ucamco.com/files/downloads/file_en/456/gerber-layer-format-specification-revision-2024-05_en.pdf).
  In the manifest fixture the only aperture use is now the `D10`
  selection on line 16. The arc on line 20 remains a draw with its
  original center offset. Strokes outside regions still require a selection.
- Commands take effect in source order through `M02*`. A later format or
  definition cannot change earlier evidence. An undefined selection
  clears the previous aperture. Legacy `G54Dnn` selections, combined
  mode prefixes and current-point flashes are recorded. Omitted axes
  remain absent. Standardized comments contribute only attributes.
- Macro bodies can span lines. Their statements stay inside the macro.
  The count excludes comments and includes variable assignments. A
  declared macro named `CX1` takes precedence over compact circle syntax.
  Repeated invalid step fields cannot be repaired by a second field.
  Empty positions in attribute values remain visible to validators.

Check `issues` when reviewing file intent. The convenience projection
discards diagnostics. The independent geometry loader still determines
whether the design can be loaded.

## HyperDRC boundary distances (2026-12-16)

Board checks that use native boundary distances can now resolve a
previous `geometry-uncertainty` when an independent edge supplies
the required proof. Check names and public signatures are unchanged.

- For an inclusive clearance query, one certified close pair or point
  suffices. This can clear a missing-return warning or establish a drill
  keepout violation, depending on what the rule asks.
- For a minimum distance, a proved crossing establishes zero even when
  another pair is undecided. Without such a proof, an upper bound alone
  cannot resolve the failed measurement.
- A valid empty boundary has no minimum and cannot supply a match.
  A clearance query then needs no sign proof for the limit. Operand
  validation and the shared work budget still apply.

Review changed findings against the native board. Continue treating
unsupported or invalid geometry and unresolved required predicates as
blocking. The infinity convention in the old drawing fixtures is test-only.

## HyperDRC board neighbors and edges (2026-12-16)

The ten board edge and neighbor checks retain their public paths,
signatures and check names. Reports can now include independent warnings
alongside `geometry-uncertainty`. Continue to treat uncertainty as blocking.
Shared work exhaustion still invalidates the board review.

Power via isolation can retain proved markers from a net with an
unresolved pair or marker. The first local blocker per net now carries
a `net` subject. Its identity can change. Reconcile stored baselines and
waivers against the subject and the reviewed board. Coincident layer
copies still count as occurrences and need a distinct neighbor.

The five edge checks compare native component area before drawing.
Equality with `min_area` excludes the component. Pullback and stitching
can still warn on a closed boundary gap. A confirmed ground stitch can
clear an otherwise unreportable intrusion. A required drawing that
cannot be represented still blocks the feature.

Use check names and structured report fields when matching results.
Warning text now describes the via, distinct-center criterion and edge
screens without asserting a layer change or a particular edge distance
for copper outside the board.

## HyperDRC copper boundary angles (2026-12-16)

The CLI selector `acid-trap`, finding name `acid-trap-candidate` and
Rust function `checks::layer::acid_trap_candidates` remain available.
Review saved findings and waivers for these changes.

- The check measures the opening between native incident tangents on
  each retained profile. Drawing chords no longer add corners to arcs
  or hide corners through rounding. Authored line rings include the
  closing join and omit consecutive duplicate coordinates. Each hole
  and repeated profile contributes its own joins.
- A positive opening must be strictly below the configured angle in
  degrees. A smooth join opens by 180 degrees. A single span's interior
  is outside this rule. Tips and recesses use the same unsigned angle.
- The grouped warning now says “copper boundary angles”. It can retain
  several markers at one rounded location. Only hits need finite marker
  coordinates. The first failed join per ring produces a blocking
  `geometry-uncertainty` with profile and contour indices. Independent
  hits remain visible. Shared work exhaustion blocks the layer.

The separate trace-junction rule still measures the rays to segment
anchors. Both rules use the same exclusive angle limit. The default is
30 degrees. JSON decks take numbers directly and command-line values
override the deck.

## HyperDRC native board queries (2026-12-16)

The six public function paths and signatures stay the same. Review
baselines and waivers for the following changes.

- `acid-trap-trace-junction` uses the native overlap bounds to locate
  the junction. Near a cutoff, rounding the midpoint could previously
  change the decision. A failed angle or comparison now produces
  `geometry-uncertainty`. Its requested rule is `acid-trap-trace-junction`,
  previously `trace-junction-acid-trap-readiness`.
- `reference-plane-void-readiness` and the junction check apply the
  strict component area filter before drawing polygons. Filtered
  components outside finite drawing range can now pass without error.
- `gold-finger-spacing-readiness` counts containment as zero material
  separation. For a nonnegative limit, both source markers remain
  even if the area cutoff removes all polygons.
- These checks and `gold-finger-readiness`, `gold-finger-edge-readiness`
  and `gold-finger-drill-keepout-readiness` retain independent findings
  alongside local failures. Shared work exhaustion blocks the entire
  affected review, including an otherwise empty drill search.

## HyperDRC via-in-pad and teardrop warnings (2026-12-16)

The public functions and rule names are unchanged. Review stored
baselines and waivers for `via-in-pad-readiness` and `teardrop-readiness`.

- The checks test each connected overlap against the strict area cutoff
  before requesting report rings. A filtered component outside finite
  report range no longer blocks an otherwise complete review.
- Via-in-pad uses the copper geometry for candidate selection. A required
  marker or geometry failure now reports uncertainty on the affected
  layer alongside independent warnings. A warning describes copper
  overlap. Check drill placement and fill requirements separately.
- Shared work exhaustion blocks either review even if a candidate search
  would otherwise yield no warnings.

## HyperDRC board clearance (2026-12-16)

The public paths, signatures and rule identifiers remain stable. Review
baselines and waivers for `different-net-spacing`,
`layer-registration-tolerance` and `panelization-clearance`.

- A contained feature has zero material clearance. For nonnegative
  limits a strict area cutoff can now leave a marker finding even
  when all overlap polygons are filtered out. The cutoff is applied
  to native component area before report projection.
- A panel warning lists layers with reportable hits. Layers that only
  passed the spatial filter drop out. A supplied drill participates
  regardless of plating. Only non-plated board drills participate.
- Local uncertainty can now accompany independent findings from the
  same review. Treat the uncertainty as blocking even if other pairs
  have complete reports. Shared exhaustion still rejects the review.

## HyperDRC board pairs and net layers (2026-12-16)

Public paths, check names and the inferred suffix grammar remain stable.
Review stored baselines and waivers for these changes.

- `different-net-spacing` now checks a named feature against nearby
  unassigned copper even when the unnamed feature appears first. The
  named marker comes first. Resolve the missing assignment before
  interpreting such a clearance finding as an electrical conflict.
- An inferred loose-pair warning requires a certified gap above the
  configured limit. An unresolved comparison can block release even
  when no excess warning appears.
- A failed ground zone can no longer by itself satisfy the reference
  screen. Review the failed source or supply another valid selected
  ground zone. Presence alone cannot certify return-path continuity.
- The inferred mate, via symmetry, gap and four net layer checks now
  retain independent findings on marker failure. Passing inventory
  checks need no finite marker. A shared budget denial rejects the
  board check. Retry after providing enough work.
- Trace consumers should use `pair_layers` for the inferred spacing
  group count. Net inventory traces use `features` and `nets` for
  the matching selected entries and distinct names.

## HyperDRC stackup and via checks (2026-12-16)

The check names and configuration keys are unchanged. Review saved
reports and waivers for these changes when a decision is unavailable.

- Treat `geometry-uncertainty` as a blocker. Check the named fabrication
  field and layer, or the affected net and feature. Retry with sufficient
  resources after a budget denial. A preferred or cost warning requires
  evidence that the hard limit on that side permits the value.
- Check both land and drill findings. The first selected same-net via
  at the exact drill center supplies the land. An earlier candidate with
  unresolved center equality can prevent association. After association,
  a failed land measurement leaves the drill policy in force.
- Resolve ambiguous class windows before relying on counts, lengths or
  pair checks. Reports can now include findings for other classes and
  features alongside an uncertainty. A failed marker projection can
  suppress the affected finding while independent findings remain visible.

## HyperDRC net rules and impedance (2026-12-16)

Check stored baselines and message-based waivers for cycles and target
impedance findings. The configuration keys and check identities are unchanged.

- Remove cyclic `extends` links. Each cyclic group now gets one warning.
  No member imports defaults from another member of the group. Declare
  shared defaults on an independent parent and name it on each member.
- Set `impedance_controlled` to true only for an approved stackup. Give each
  signal copper layer a unique nonblank name after trimming. Specify both
  `differential_pair` and `differential_role` for paired intent, and omit
  both for single-ended intent. Incomplete intent and unavailable stackup
  approval now produce target warnings.
- Recheck narrow traces where width is less than dielectric height. The
  corrected microstrip equation can change single-ended and pair estimates.
  Each positive segment contributes once per pair even if several classes
  select it. All matched target and tolerance settings must still agree.
- Treat `geometry-uncertainty` as a blocking review finding. An unresolved
  model choice or tolerance comparison can no longer pass silently. Other
  measured mismatches remain visible when a marker cannot be projected.

These are screening estimates. Confirm trace impedance with the fabricator
before treating a stackup as qualified.

## HyperDRC sidecar tables (2026-12-16)

Review message-based waivers and stored expectations for package checks.
Row diagnostics and warnings now count physical lines in the supplied
`TextArtifact` including comments and blanks. For converted inputs, these
are lines in the generated table. Leading and trailing empty TSV fields
keep their positions. Quoted header punctuation no longer selects the
separator.

Prefer distinct reference, X, Y, rotation and side columns. The parser
tries exact normalized aliases in priority order before partial matches.
Use standalone axis names or recognized forms such as `Mid X` and
`Center-Y(mm)`. Letters inside `Index`, `Qty` or `Layer` cannot stand
in for coordinates. Provide the manufacturer name separately from
the part number. A dedicated MPN takes priority over a generic value.

Separate `TAL`, `IAg` and `OSP` from adjacent letters and digits in
release notes. Text such as “digital” or “wire bond diagram” no longer
satisfies these handoff checks. The warnings remain heuristic.

## Hypercurve retained boundary bounds (2026-12-16)

Treat `CurveRegion2::bounds` as an outer enclosure. The per-curve
fallback can include Bézier controls beyond the actual extrema. When
a terminal comparison cannot distinguish corners, the merge now
constructs their exact minimum or maximum. Keep the provisional
receipt even if the resulting coordinates simplify.

For a retained rational quadratic, finite endpoints and stationary
points alone no longer justify a box. A zero of the denominator
within the selected range blocks the extrema path with `Boundary`.
A finite restriction can still succeed when poles lie outside it.

Handle `BudgetExhausted` even for an empty region. The empty answer
`Ok(None)` requires permitted work and compatible topology replay.
A per-curve blocker keeps its reason during the ordering fallback.
Inspect the enclosing receipt and retry in a fresh scope after
cancellation. Public signatures are unchanged.

## Hypercurve polynomial arc length (2026-12-16)

Quadratic and cubic `inverse_length_parameter_region` now require
evidence that the curve reaches the target. The upper bound on total
length alone cannot establish this. For example, the quadratic with
horizontal controls at 0, 2 and 0 has polygon length 4 and travels
only 2. A request for 3 with both depths zero now blocks with
`Ordering`. Setting `metric_depth` to one proves the target invalid
and returns `InvalidBezierArcLengthTarget`. Increasing `search_depth`
alone can leave the length undecided.

Treat the returned span as closed. Its right endpoint has a prefix
lower bound at least as large as the target under the query policy.
Keep the surrounding certainty receipt for provisional decisions.

Prefix and inverse queries report `BudgetExhausted` for denied work
and `StorageUnavailable` when the requested partition's leaf count
cannot fit `usize`. An unresolved scalar divisor blocks with `RealSign`.
Direct length bounds keep `CurveResult` and report cancellation and
other shared work refusals through `CurveError::Scalar` with `Cancelled`
and `Exhausted` respectively. Direct refinement reports `OutOfRange`
for an unindexable leaf count. Inspect the enclosing work receipt for
the original denial. The public signatures are unchanged.

## Hypercurve structural facts and interpolation (2026-12-16)

`LineSeg2Facts::is_axis_aligned` and `Segment2Facts::axis_aligned_line`
require one known zero delta and a known nonzero delta on the other
axis. A collapsed or unresolved direction no longer qualifies. Treat
`false` as absence of this shortcut. Derivatives and endpoint tangents
can now report `NonZero` when a component proves it even if the squared
norm remains unresolved. Structural equality includes the stored status.
The existing `exact_rational_arc_radius` field describes the **squared**
radius. A circle of radius √2 can set it.

Match quadratic parameter interpolation errors on
`CurveOperation2::Interpolation` instead of `Evaluation`. Endpoints and
exterior parameters give `Boundary`, unresolved placement gives
`Ordering` and an unresolved divisor gives `RealSign`. An undecided
squared separation in a polynomial `contains_point_at_parameter` now
gives `RealSign`, consistent with rational quadratics.

Handle `BudgetExhausted` even on simple inputs to these queries,
rational quadratic `point_at` and `Aabb2::from_points` (including
polynomial control hulls). A denied scope can block a singleton or
endpoint result. Inspect the outer receipt for the cause and retry
with a fresh scope. Public signatures are unchanged.

## Hypercurve translation obstacles and Hyperpack replay (2026-12-16)

Use `TranslationObstacle2::vertex_sources()` to trace each counterclockwise
boundary vertex to the two original segment starts. Subtract the moving
point from the fixed point. Keep the source contours in their original
order. Equality now includes the source indices. Compare geometry separately
when inventories have been rotated, reversed or subdivided.

Check the outer `ExactCurveResult` before checking the inner geometric
blocker. Construction and classification now return `ExactCurveError::Blocked`
for denied work, including cancellation. An unresolved area sign produces
`UncertainOrdering`. A missing or zero area still produces `InvalidOrientation`.
Only the fixed count is present if normalization stopped on the moving input.

In Hyperpack, match `IrregularPackError2::ExactCurve` for resource refusals
and invalid obstacle queries. Keep the enclosing budget receipt and retry
denied work in a fresh scope. Geometric blockers can still leave a pair
unknown. The [replay review](research/rustdoc-audit.md#hypercurve-translation-obstacles-and-hyperpack-replay-16-december-2026)
covers the change in observable behavior inside a cancelled callback.

## HyperDRC Excellon import and comparisons (2026-12-16)

Update exhaustive matches on `ExcellonIssueKind` for three new variants
in unreleased HyperDRC 0.3. Handle `InferredCoordinateFormat`,
`InvalidCoordinateFormat { declaration }` and `UnsupportedCommand { command }`.
Use `parse_excellon_report` or `load_excellon_report` to retain diagnostics
and inspect `has_incomplete_geometry()`. The geometry-only entry points
discard these warnings. Checks that consume partial drill data can now
have uncertain CLI coverage even when some hits were recovered.

Reimport drill files and review findings and waivers. Supply explicit
decimals or a consistent coordinate width and zero mode. KiCad suppressed
zeros, incremental moves and omitted axes can now yield different positions.
A malformed or conflicting width blocks integer coordinates. Split programs
at `M30` and review routed features separately. Keep plating tokens in the
filename itself. Duplicate and plating checks now compare exact millimeter
values, so nearby distinct holes can stop matching. See the
[drill review](research/rustdoc-audit.md#hyperdrc-excellon-import-and-comparisons-16-december-2026).

## HyperDRC KiCad rule precedence (2026-12-16)

Regenerate merged `.kicad_dru` decks with `merge_rules_into_kicad_dru`
or the two CLI merge paths. The generated block now precedes the
project rules. KiCad checks later rules first, so a matching project
constraint wins even when its minimum is lower. Review project exceptions
and run DRC again. Move any hand edits out of generated blocks and avoid
the six reserved names. Escaped variants remain user text.

Older merges appended general warnings. On the
[fixture track](research/rustdoc-audit.md#hyperdrc-kicad-rule-precedence-16-december-2026)
that could hide a project error or downgrade it to a warning. Tools
that split off a trailing generated block should locate its markers.

Use a separate `--kicad-dru-output` file for standalone rules. Merge
input and output may still be the same file. A flagged rational minimum
now returns `ThresholdFailure::Aborted` even when no numerical refinement
would be necessary. Clear the request or supply a fresh value before retry.

## HyperDRC review drawings and companions (2026-12-16)

Nine renderers in unreleased HyperDRC 0.3 now return
`Result<_, hyperdrc::report::ReviewError>`. Propagate the result before
opening a file. The success values remain `String` or, for PDF, `Vec<u8>`.
The affected functions are `report_to_gerber`, `report_to_gerber_keepout`,
`report_to_excellon`, `report_to_dxf`, `report_to_pdf`,
`report_to_kicad_markers`, `merge_report_into_kicad_board`,
`report_to_gencad_review` and `report_to_ipc2581_review`. The CLI retains
its existing options. A rendering failure leaves that destination intact.
Earlier artifacts in the same run can already have been written.

Regenerate affected [review files](research/rustdoc-audit.md#hyperdrc-review-drawings-and-companions-16-december-2026)
from the source report.

- Gerber selects D10 and closes hole contours. Holes after any earlier
  exposure are local to the owning region. Handle coordinates outside
  the 4.6 format and contours with fewer than three distinct grid points.
- Read the Excellon `FILE_FORMAT` declaration even for short integers.
  The fractional width is three. A previous `X5` could reimport as 5 mm
  instead of 0.005 mm. Hit values must fit signed 64-bit thousandths.
- DXF uses AC1015 records. PDF now preserves positive board Y. Remove
  any extra vertical reflection previously needed when comparing pages.
- Merge markers into an original board copy with one root. Layer matching
  uses direct table entries. Numerical conflicts can use fallback numbers
  50 and 51, or fail if those are also occupied. Generated hole IDs now
  include their owning polygon.
- GenCAD pin measurements use six-place decimals with checked rounding.
  Parse the new coverage section and `EVIDENCE_ID` field. IPC-2581-style
  XML includes coverage, evidence IDs, supplied island indices and hole
  coordinates. These custom companions omit parts of the source report.

## HyperDRC report evidence (2026-12-16)

SQLite `findings.id` is now a nonunique display and waiver key.
A repeated check can emit the same finding twice. Count rows and use
`rowid` to distinguish occurrences within the current snapshot. Keep
`evidence_id` for release comparisons. It can also repeat. The historical
`geometry_hash` alias still holds the display ID. Recreate reports from
source to recover occurrences already overwritten by an older writer.

A write replaces the run and upgrades the standard legacy tables in
one transaction. Use a fresh database for a customized schema. SQLite
now rejects counts and indices that exceed the signed integer range.
SQLite, Arrow IPC, Parquet and JSON Lines reject nonfinite geometry.

Select columns by name. SQLite and the two columnar files add
`coverage_json` and `files_json` to summary rows and `evidence_id` and
`subjects_json` to findings. Arrow and Parquet also add `island_index`.
The JSON Lines header and SARIF invocation properties now include
`coverage`. SARIF results expose `evidenceId` and `subjects` in properties.
Inspect coverage even when there are no findings.

The [review filters](research/rustdoc-audit.md#hyperdrc-report-evidence-16-december-2026)
use `data-layers-json` to distinguish names containing a vertical bar.
Standalone SVG retains `data-layers` for existing consumers. Use the JSON
attribute for unambiguous parsing. Clearing all states hides all cards
and overlay marks. Explicit polygon holes use even-odd fill.

## HyperBREP face charts (2026-12-16)

`SurfaceIntersectionPcurve::is_available` is now public. Earlier guidance
mentioned this check while it was still internal. Use it on each operand
and continue to handle evaluation and materialization errors.

When a sphere and a frustum use opposite longitude directions, rebuild
affected sphere partitions from the original operands. Joining latitude
arcs previously lost the direction and could leave a live result that
failed native validation with `EdgeUseSupportMismatch`. The archive
format is unchanged. See the [replay case](research/rustdoc-audit.md#hyperbrep-face-charts-16-december-2026).

## HyperBREP Boolean products (2026-12-16)

Some [parallel cylinder operations](research/rustdoc-audit.md#hyperbrep-boolean-products-16-december-2026)
now succeed across unequal slabs and wall seams. Match
`BooleanError::IncompatibleExtrusionSlabs` by variant. The message now
describes the height restriction without excluding cylinders.

Treat `FacePairTrim::NoCurveInterior` as compatible with isolated
contact. Mixed component clipping could previously report `NoContact`
in this case. Check each pcurve with `is_available`. The Cartesian
face count now fails with a numeric `OutOfRange` error if it exceeds
`usize`. Signatures and the native archive format are unchanged.

## HyperBREP construction (2026-12-16)

Callers can pass a complete circular arc as a contour to extrusion or
positive-radius revolution. Polynomial sweep frames and convex lofts may
now succeed with a negative interior control when the entire span stays
regular. Native validation repeats the proof. The archive format is unchanged.

Match `ConstructionError` variants when handling failure. Shared profile
messages now apply to all builders. An unchecked lone open arc reaches
the planar closure check and can report a nested disconnected-curve error.
Batch extrusion continues to keep overlapping inputs as separate solids.
See the [construction record](research/rustdoc-audit.md#hyperbrep-construction-16-december-2026).

## HyperBREP periodic shell validation (2026-12-16)

Callers can keep the original [periodic face charts](../crates/hyperbrep/docs/SUPPORT_MATRIX.md#periodic-shell-validation)
when validating a ring torus or cutting a spherical void from a cylinder.
A single torus face can own both seam pairs. Iterate over edge uses when
working with a face, since one edge can occur twice. A spherical cap requires
a complete latitude circuit. Public signatures and archive records are
unchanged. Loading an archive rechecks the geometry.

## HyperBREP revolution and sphere sections (2026-12-16)

Callers of `Surface::intersect_surface` can now receive additional exact
results for [two surface pairs](../crates/hyperbrep/docs/SUPPORT_MATRIX.md).
Signatures and the archive format stay the same.

- For a plane normal to a revolution axis, inspect both `points()` and
  `surface_curves()` in `Components`. Repeated axis visits contribute a
  single point. Use exact incidence when `try_coordinates()` is absent.
  If the plane contains the full profile, `ContainedSurface` identifies
  the revolution operand. Check face trimming separately.
- For a sphere centered on a ring torus axis, tilted poles can now yield
  `None`, `Circle` or `Circles`. These circles carry spatial geometry.
  Require both pcurves explicitly before using a chart-dependent operation.

## HyperDRC width and apparent text height (2026-12-15)

The three [profile checks](../crates/hyperdrc/src/checks/layer/width.rs)
keep their signatures and rule names. A single layer can now produce
both indexed geometry errors and valid findings on other profiles.
Process all entries. An error still leaves the check inconclusive.
Enumeration failure and shared resource denial still reject partial
output. Profiles that clear the native test need no display coordinates.

Profile indices start at zero in the input layer. They participate in
both finding identities. Review affected waivers and baseline differences,
especially for previously unindexed failures and recovered warnings.
Attach subjects before binding evidence to the release and policy.
For copper profiles over the contour limit, the warning now gives the
number that skipped opening. This count alone cannot establish a defect.

## HyperDRC decimal outlines and artwork roles (2026-12-15)

- Regenerate KiCad outline, panel and copper baselines. Straight
  board edges, rectangles, polygons, custom pad and footprint
  polygon coordinates and zone outlines now survive decimal import.
  The loader reads zone `polygon` records and does not reconstruct pours.
  Equal report coordinates can represent distinct endpoints.
  Self-contact review can see the original walk even after filling.
- A detached open chain no longer prevents a separate closed loop
  from filling. A branch left over after a walk closes keeps that
  whole component on the individual 0.05 mm stroke path. Separate
  closed loops contribute material independently. Review possible
  cutouts before relying on the filled outline.
- Check load errors and retained geometry failures for malformed
  point pairs and vertices. A bad supported custom primitive can now
  prevent use of the pad even alongside valid shapes. Unsupported
  shapes and some incomplete records can still be skipped.
- If you inspect `SourceGridFacts`, handle `ExactLiftKind::Unknown`
  even with a known unit. Decimal exponents shift the written grid.
  Fractions use their written denominator. A missing or overflowing
  denominator alone gives no evidence of a binary64 source.
- Check Gerber role overrides after discovery. Filename heuristics
  ignore parent directories, including archive extraction paths.
  Paste discovery and check selection recognize both `gtp`/`gbp`
  and `gpt`/`gpb`. A recognized X2 file function still takes priority.

## HyperDRC straight strokes and KiCad artwork (2026-12-15)

- `geometry::line_polygon` imports finite coordinates and width exactly.
  It still uses perpendicular ends. Distinct endpoints with positive
  width now yield a polygon even when a binary64 norm would vanish.
  Check `try_exact_region` for construction failure. An unavailable
  or collapsed display ring cannot establish emptiness.
- Recompute area, bounds, clearance and width baselines. For example,
  the difference between `0.10_f64` and `0.05_f64` exceeds the exact
  decimal `0.05`. A strict balance check can now report a second
  finding alongside a narrow trace. Use decimal inputs where decimal
  equality matters.
- Footprint copper now follows the pad placement convention. Positive
  90 degrees maps local `(1, 0)` to `(0, -1)` before translation.
  A malformed footprint placement required by copper artwork fails
  the load with a path and `PcbGeometryUncertainty`. A failed polygon
  remains visible to checked consumers, even without a usable exterior.
- Straight footprint and custom-pad lines and filled circles keep
  source coordinates. Board circles use the same native disk.
  Noncoincident tracks, sampled curves and estimated text boxes retain
  finite approximations. Recheck generated reports and persisted board
  results before reusing them.

## HyperDRC sampled drawings and signed area (2026-12-15)

Check [geometry](../crates/hyperdrc/src/geometry/README.md) consumers
that interpret zero as a missing measurement or assume every polygon
has a drawable exterior.

- `Polygon::signed_area()` now returns NaN for missing or nonfinite
  vertices, unavailable conversion or denied work. A true zero remains
  zero. Use `polygon.exterior().signed_area()` for a checked scalar
  over the stored ring, or `polygon.try_area()` for native material.
- A circle or rounded pad can retain valid native geometry after
  drawing allocation fails. Required reports fail. An absent or
  nonfinite view no longer permits an empty shape or replacement of
  the original profiles with a drawing of their union.
- Arc and cubic stroke constructors keep their vector signatures.
  Check the returned polygons or their assembled profile. Impossible
  stroke counts, refused reservations and nonfinite intermediate
  samples yield a failed polygon, including when earlier spans succeeded.
  Strokes remain approximations with no certified error bound.

## HyperDRC outline contacts and recesses (2026-12-15)

Regenerate outline and layer sanity reports and review affected waivers.
Public signatures, CLI names and shared execution version 22 are unchanged.

- Outline checks use each original line ring supplied to `Polygon::new`,
  including after rigid placement. A regularized fill can hide a crossing.
  Generated profiles contribute their native boundaries. Grid metadata
  cannot restore detail lost before import.
- Within a ring, nonadjacent touches and retraced edges now count along
  with crossings. Layer sanity also checks finite display rings, so it can
  report a rendering defect on a simple native profile.
- The notch warning includes sharp reflex openings up to 60° alongside
  the existing shallow reflex turns up to 60°. A right angle clears both
  tests. Holes use their own winding. Zero signed area, unavailable
  tangents or unresolved comparisons can now block review.

## HyperDRC local copper density (2026-12-15)

Recompute density reports and review affected waivers. The two public
signatures, CLI names and shared execution version 22 are unchanged.

- Local measurements use the regularized copper within each window.
  Overlapping flashes count once and a void stays empty. Apply the
  area cutoff to joined material components and windows. The cutoff
  no longer acts as a lower bound on the sparse fraction.
- With a gap of at least half a window, positive copper against zero
  now reports an unbounded ratio even at a zero area cutoff. The
  global comparison excludes zero areas even with a negative cutoff.
- Window markers use the native grid edges rounded for display.
  Findings and their identifiers can change. An unavailable local
  measurement or unrepresentable warning rectangle produces geometry
  uncertainty with a zero-based `density-window` column and row.
  Source and grid failures can prevent the entire comparison.

See [the copper checks](../crates/hyperdrc/src/checks/README.md)
for eligibility and threshold equality.

## HyperDRC layer sanity reports (2026-12-15)

Recompute layer sanity baselines and review affected waivers. The
public check signatures and readiness implementation version 22
remain unchanged.

- Feature and duplicate checks can now finish without a display view
  of every profile. The general ring inspection still requires one.
  Nonpositive feature limits disable selection after validation.
- A failed local measurement or required report can appear beside
  independent findings. Treat geometry uncertainty as blocking even
  when warnings include some display polygons.
- A feature refusal identifies the original zero-based profile
  position. Whole-layer preparation failures include the source name
  as a subject. When a layer label repeats, source and pair findings
  distinguish occurrences by zero-based caller order within the label.
  Those identifiers can change when equal-named inputs are reordered.

## HyperDRC board contours (2026-12-15)

Regenerate board nesting, cutout and duplicate reports, then review
baselines and waivers. Readiness implementation version 22 spans
both behaviors. The six public check signatures are unchanged.

- A protruding contour no longer qualifies by nearly complete overlap.
  Exact repetitions count once for nesting. A strictly smaller enclosed
  contour can still meet the separate duplicate warning tolerance.
- Authored and generated hole boundaries participate. Each level of
  containment alternates between board and cutout. A window excludes
  its immediate material islands before clearance expansion. Conflicting
  parents block the cutout decision.
- Distinct nested contours can share a display center. When there are
  multiple windows or no report polygons, each cutout warning now
  carries the zero-based boundary index in
  `island_index`. Its identifiers depend on boundary order. Reordering
  outlines can require a fresh waiver.
- Unavailable display coordinates no longer hide certified duplicates.
  A required nesting marker or cutout polygon that cannot be displayed
  yields geometry uncertainty alongside independently reportable findings.

## HyperDRC IPC-D-356 test records (2026-12-15)

Recompute reports, baselines and waivers that use IPC-D-356 inputs.
The shared readiness implementation version remains 22. It cannot
distinguish reports produced before and after this parser change.

- Update exhaustive matches on `Ipc356IssueKind` for `UnsupportedUnits`
  and `UnresolvedMeasurement`. Both contribute to `total_issues`.
  Only structural and numeric syntax errors count as malformed. Read
  `Ipc356Report::issues` to see why a row was rejected. The points-only
  entry points discard diagnostics.
- The parser returns millimetres in file axes. For KiCad `P UNITS CUST 0`
  exports, use `[origin_x + x, origin_y - y]` before native board checks.
  The CLI does this for each board. Supply only sidecars that belong with
  all selected boards. A missing auxiliary origin denotes zero. An invalid
  or repeated origin blocks registration. Gerber and Excellon comparisons
  still require matching fabrication axes.
- In loose records, put the optional diameter after the coordinates and
  hints after the measurements. Missing identifiers remain absent. A
  malformed supplied diameter rejects the row. Empty net labels no longer
  reserve annotation slots. Explicitly named records can still fill them.
- The review companion includes copper overlap findings. Read `<blank>`
  as missing net evidence and decode `HYPERHEX_` tokens on `C NET` rows
  once as UTF-8 hex. The CLI also protects significant label whitespace
  before invoking the native overlap check, which trims supplied labels.
  Board checks retain independent findings alongside local uncertainty.

See [input and comparison limits](../crates/hyperdrc/docs/design-readiness-plan.md#ipc-d-356-inputs).

## HyperDRC external conversion evidence (2026-12-15)

Use separate source and destination trees. Each `--convert-input` uses
a numbered directory below `--conversion-output-dir`. Start with a fresh
output base because the manifest and layer discovery include existing
files. The input fingerprint is now taken before directory creation and
command execution. A converter that edits its own input can therefore
produce a different fingerprint from earlier versions. The v1 hash uses
the Rust default hasher. Compare it within a build and keep the original
source separately for replay.

Supply an accessible file or tree of regular files with UTF-8 inventory
names. Ordinary symlink aliases retain their own names. Missing paths,
broken links, cycles and special files can no longer silently disappear
from an otherwise successful inventory. Tool failures take precedence
over an input scan failure. Files may remain after any failed conversion.

Treat code 5 as a possible findings result only for KiCad DRC. Other
nonzero export statuses, including 15, are failures. Inspect the actual
report for findings. The independent version probe still records nonzero
status. `ConversionStepLog` continues to show the first 4,096 bytes per
stream with replacement decoding and a truncation marker on overflow.
Command text now marks an empty argument with two single quotes.

Unix guard cancellation and CLI signal handling forcibly stop the
converter process group. Workers outside the group require their own
supervision. Normal completion waits for pipe closure without a deadline.
The public `ChildProcessGuard::wait_with_output` still retains all bytes.
Use an external supervisor for time limits or untrusted tools.

## Hypercircuit structural pad checks and authoring errors (2026-12-15)

Validate every land pattern against the intended board before release,
including definitions without placements. Every pad layer, copper graphic
and explicitly selected keepout layer must name a conductor in the stack.
Empty copper selections and nonconsecutive conductor IDs remain supported.
Use front-facing conductor IDs within the pattern even for a rear placement.
Match `LayoutValidationIssue::UnknownPadLayer`, `UnknownGraphicLayer`
and `UnknownKeepoutLayer` for missing references. KiCad library import
expands `*.Cu` using `KiCadPartLibraryImportOptions::copper_layers`.
For a front-only stack, configure that map with just `F.Cu` before
importing a wildcard pad. The default map selects both outer layers.
Check import omissions for any explicitly selected unmapped layers.

Provide positive land dimensions, finished drill diameters and slot widths.
A polygon needs at least three vertices. Rounded corners must lie between
zero and half the shorter side inclusive. Zero now materializes as a
rectangle. Board-independent checks also apply to portable parts.
Signed mask and paste margins are separate. Admission does not certify
polygon topology, clearance, annular rings or cutter containment.

Handle `PadGeometry` in `LayoutValidationIssue`, `PlacementResolutionIssue`,
`RoutingAdapterError`, `GeometryMaterializationError` and, for portable
parts, `PackageResolutionError`. Inspect `PadGeometryError` for the failed
dimension, an undecided strict comparison or a solver denial. A qualified
materialization policy does not relax structural admission. Placement
search still identifies each affected instance for proved envelope errors.
The original board report retains the full local diagnostic.

Use a nonblank reusable part name and reserve generated model, symbol
and footprint keys before adding an inline part. A collision now returns
`DesignBuildError::DuplicatePartDefinition` before committing changes.
Match `DesignBuildError::RouteSegment` for unresolved line bounds and
`DesignBuildError::UndecidedLayout` for undecided placement bounds or
effective via fit. These retain the path error or layout issue. Authoring
diagnostics include direct edits across root renames. Recheck any
design after direct edits, since handles can retain earlier names and
membership. No schema or wire encoding changed.

## Native manufacturing profile admission (2026-12-15)

Use `handoff.run_readiness(&policy)?` or
`handoff.run_readiness_selected(&policy, checks)?`. Both return
`Result<HyperDrcReadinessReport, DrcReadinessError>`. Even an empty
plan validates the profile and computes its digest before consuming
the iterator. Handle `Profile` and `Digest` separately. Release callers
must handle `ReleaseError::Readiness`, nested under
`ManufacturingReleaseError::Release` for bundles.

`CapabilityProfile::validate` now returns `CapabilityProfileError`
in place of a string. Fix invalid fields before retrying. `Undecided`
retains the comparison and refinement request. `WorkDenied` retains
the solver receipt, including cancellation. Retry denied work in a
fresh scope with sufficient resources.

Supply the current schema and nonblank ID, revision, source and notice.
Each supplied drill, imaging or panel assembly limit must be strictly
positive and name enforcing checks. Every enforcement entry needs a
nonblank key and a nonempty list of nonblank IDs. External IDs remain
permitted. Verify actual check selection and coverage separately.

Keep supplied stackup dimensions, dielectric constants and layer counts
positive and ranges ordered, including preferred bounds within hard
limits. Equal bounds are valid. Cost triggers and maximum loss may
be zero. Glass transition temperatures in Celsius may be signed.
These checks cover declared overrides before board defaults.

Canonical bytes and digests retain their prior format. A digest alone
does not establish validity or cover adapter thresholds. Bundle replay
now rejects blank profile identities and malformed digests even when
repeated consistently. A bundle lacks the original profile bytes. To
verify a historical profile, validate the retained source separately
and compare its ID, revision and recomputed digest with the manifest.

## Hypercircuit native process checks (2026-12-15)

Build `HyperDrcHandoff` from a matching layout and materialization.
Callers constructing it directly must populate `required_process_layers`
from the roles of all source features and supplied images, including
failed unions. Preserve `predicate_policy` and `predicate_certainty`
from the source on the handoff and `HyperDrcReadinessReport`.
A clean selected check describes the supplied geometry. Inspect the
inherited qualification and the original process omissions separately.

Request layer aggregation for mask, paste and legend checks. When a
populated role has no usable image, the dependent checks now report
`Uncertain` even if another face produced findings. A missing outline
blocks edge checks for populated roles. Legend overlap needs a mask and
legend on the same face. Paste overhang and mask expansion require the
corresponding surface copper. Standalone images with no feature
inventory can yield diagnostic findings but lack coverage evidence.
Regenerate feature-only snapshots and inspect coverage alongside the
handoff omissions. Intentionally disabled aggregation adds no union
failure to the omission list.

## Hypercircuit zone, projection and 3D review corrections (2026-12-15)

Regenerate materialized layers, manufacturing files and 3D previews from
the retained layout. Recheck zone clearances, connectivity and drill
registration. Earlier hatched pours could miss one side of a boundary.
Hatch strips now span the zone center and rotate about it. Spokes radiate
from the land center at equal intervals starting along positive X. Each
spoke stops at the clearance bounds and is clipped to the intersection
of the zone and substrate, including board cutouts. Spokes on generated
stitching vias now receive the same drill cut as authored vias.

Cubic projection checks both control points against the finite chord
segment. Collinear reversals can add subdivisions. A route arc whose
sweep or angular step cannot be resolved in binary64 now returns
`GeometryMaterializationError::RouteOutline`. Review the requested
chord error and retain the original curve for exact work.

The assembly still lists layers from front to back. Their Z coordinates
now agree with the mounting planes. The back surface is zero and the
front is at total stack thickness. Remove any downstream layer reversal
used to compensate. Missing or inconsistent populated images now cause
explicit copper or mask omissions. The preview skips an indeterminate
mask or failed mask cut. Match `Pcb3dAssemblyOmission::MissingLandPattern`
for a placement with a stale library reference. Inspect omissions even
when the remaining layers serialize successfully.

## Hypercircuit fabrication inventories and rounding (2026-12-15)

Regenerate fabrication packages and their digests together. Board profiles,
component positions, rotation, drill dimensions and electrical-test points
now use six-place decimal rounding directly from `Real`, with ties to even.
Excellon tools are grouped and numbered by the emitted diameter string.
Review any downstream tooling that depends on tool numbers. A slot must
retain distinct ends and every tool must retain positive width. Profile,
component and drill coordinate magnitudes must round below 10,000 mm.
Copper and process images still use the csgrs Gerber projector. Keep
the original model and materialization report for source-level checks.

Match the new `FabricationPackageError` cases `Projection`, `InvalidDimension`,
`DuplicateFile` and `LayerInventory`. Scalar projection errors retain
`hyperreal::Problem` through `Error::source`. The older `NonFiniteDrill`
case remains available. Resolve duplicate layer names after filename
sanitization, including clashes with `Profile` and process filenames.
Regenerate missing or stale aggregates from the source layout.

Match `DuplicateFile`, `DuplicateEntry`, `DuplicateManifest` and
`PackageSummaryMismatch` in `FabricationIntegrityIssue`. The schema remains
at version 10. For CAM replay supply one canonical manifest, one board
profile and one Gerber Job with one correctly attributed row per payload.
Supply one IPC-D-356 file when the manifest lists points. Include the
ordered test-point table even if a separate count is present. Replay
checks the files. Call `verify_integrity` as well to check the retained
in-memory package summary.

## Hypercircuit KiCad schematic frames (2026-12-15)

Regenerate flat drawings and every file in a book from the circuit
and schematic. Earlier exports could place a symbol pin away from its
wire, or connect a different pin after rotation. Check the regenerated
netlist in KiCad before relying on it. A successful render or native
round trip alone cannot detect a disconnected pin.

Keep the hidden `HyperCircuit Coordinate Frame` property on embedded
definitions. New files use `Y-up` for library anchors and graphics,
counterclockwise angles, and Y-down page coordinates. Import of
unmarked definitions restores the legacy drawing interpretation and
reports `KiCadSchematicImportOmission::LegacyDrawingFrame`. Review
any edits made in KiCad before upgrading those drawings. Mirrored
placements require explicit remodeling. The drawing carrier has no
reflection flag.

Check reference-based links after regeneration. Units of a logical
instance share the reference assigned to its first placement in the
whole layout. References no longer restart on each sheet. Use a
distinct root basename and one child file per placement. Keep
visible sheet pin and child label names consistent with their hidden
link metadata. Use book import for files containing child sheets.

Numeric receipts now reflect nearest-even rounding of the original
real in the native frame. A pin-bound wire follows the combination of
the rounded anchor and rounded symbol origin. A collapsed segment or
required dimension needs a representable drawing or finer precision.
Update exhaustive matches for `Projection`, `UndecidedGeometry`,
`DegenerateDimension` and `Sheet` in `KiCadSchematicExportError`.
The sheet error retains its cause. The accepted precision remains
zero through twelve fractional digits.

## Hypercircuit schematic validation and SVG review (2026-12-15)

A drawing can show an unwired optional pin. To draw a wire to it, bind
the instance pin to that wire's net first. For `UnboundWirePin`, check
the wire, symbol and logical pin in the diagnostic. Update the circuit
or remove the incorrect wire before reloading a native drawing. The
document schema is unchanged.

Handle `UndecidedSymbolGeometry` and `UndecidedDimension` separately
from invalid input. Both preserve the requested refinement and stage.
A missing graphic index identifies a body dimension.

Regenerate review images from the native source. SVG now writes fixed
decimal tokens rounded directly from the source and selects one arc
through the specified interior point. Expect different bytes, bounds
and arc radius receipts. Use the source for geometric decisions.
In exhaustive matches on `SchematicSvgError`, handle these additions.

- `Projection` retains the Hyperreal error. Inspect its source before
  changing precision. Fractional precision must be 1 through 1,000,000.
- `UndecidedArc` identifies a strict decision required for the sweep.
- `DegenerateProjection` reports a lost dimension, collapsed viewport
  or unrepresentable arc orientation. Finer precision can help with
  rounding loss. Bounds and label offsets still require binary64.

## Hypercircuit layout module mounting (2026-12-15)

Recompose boards from the circuit library and `LayoutAssembly` before
routing, design-rule checks or fabrication. The wire format is unchanged.
Older flat boards cannot show which layer selections came from a module.

For a rear-mounted module, author copper layers in the local front frame.
Remove any manual layer swaps made to compensate for earlier composition.
The parent stack pairs the first conductor with the last, skipping all
nonconductors. The same permutation now applies to routes, zones, copper
keepouts, direction and escape rules, vias, via styles and stitching spans.
Front and rear mask treatments exchange places. Keep pad layers local to
the footprint. Their final mounted face already accounts for reflection.
Group placement acts only on the listed components.

Check nonconsecutive and permuted layer IDs. An authored span must still
cover consecutive indices. If its reflected lands cannot form one
inclusive span, `LayoutCompositionError::DisconnectedLayerSpan` stops
composition. Remap conductor IDs consistently or redesign the span.
`UnknownModuleLayer` identifies an absent rear mapping.

Hatch axes now follow the module turn and reflection. Regenerate fills
and stitching from the transformed policies. `RouteDirection::Arbitrary`
selects directions outside the four axis and diagonal families. Rotating
only that selection by 30 degrees would change the excluded directions.
Use a representable orientation or revise the rule explicitly. A complete
direction set remains unrestricted at any angle.

Handle `UndecidedDirection` separately from `RoutingConstraintTransform`.
The former includes the requested refinement and stage. Match
`LineTransform` and `ArcTransform` for the path-qualified route, segment
index and original Hyperpath error. `RouteTransform` remains available
for older diagnostics.

## Hypercircuit LCEDA mapping 6 and legacy review entries (2026-12-15)

Regenerate LCEDA review archives from the native design. After exact unit
conversion, the writer rounds once to the requested decimal places with
ties to even. At two places, `2.675` now emits `2.68`. The unquoted
number in each projected field matches `LcedaNumericProjection::emitted`.
Keep the native model for further exact work. Rounding can still collapse
distinct features, and an editor may impose its own numeric limits.

Handle `LcedaExportError::DecimalProjection` and inspect its field and
Hyperreal cause before retrying. Rebuild external links to generated
PCB, component and pad identifiers for names containing punctuation
or non-ASCII characters. The writer uses an underscore followed by the
hexadecimal UTF-8 bytes after the prefix for these names. Nested net
identifiers now escape their JSON string components. Use the retained
Hypercircuit identities for baseline-relative import.

For retired csgrs electronics captures, use the checked `from_json` and
`to_json` methods. Both check the version 1 header and report
`LegacyCsgrsElectronicsImportError::MissingOmission` for the first
uncovered claim. Restore the corresponding land pattern, device model
or terminal mapping review entry from the source capture. One entry
covers duplicate claims with the same key. The terminal key includes
both handle and role. Clearing warnings while claims remain no longer
clears `requires_review()`. Save authored replacements in the native
semantic document and keep the original capture for review.

## Hypercircuit LCEDA mapping 5 and schematic turns (2026-12-15)

Regenerate review archives from the native circuit and drawing. The LCEDA
writer now places wire ends at the rotated pin. Earlier files can show an
unconnected lead even if a baseline-relative import restored the right net.
SVG text and KiCad schematic placement now widen quarter turns before
converting to degrees. Recheck drawings with negative or multiple turns.

Map conductors by position from the front of the stack. In a footprint,
`layerId` identifies a local editor layer. The component specifies the
mounting face. The new `hypercircuitLayers` array lists the original local
conductor IDs, including an empty selection. Review
`LcedaExportOmission::PadCopperSelection` when a generic editor layer
cannot describe the lands. A drilled pad can use MULTI while having lands
on only a subset of the conductors. A copper-free undrilled pad goes on
DOCUMENT. Keep the native definitions for reimport and fabrication.

Both importers require a complete stored ZIP with consistent local and
directory entries and one record stream. Repair stale directory checksums
or truncated containers at their source. Valid earlier exports still use
the caller's baseline. Update both layer fields together on tracks, zones
and vias. All straight segments of a route must agree on width and layer.
Editable decimal tokens now retain digits previously lost to binary
rounding on input. Recheck saved imports against the editor file.

Update exhaustive error matches for `LcedaExportError::UnknownConductor`,
`LcedaExportError::UndecidedExtent` and
`SchematicAutoLayoutError::UndecidedPolicy`. The latter two preserve
the field, required refinement and final decision stage. They leave the
geometric comparison unresolved.

## Hypercircuit KiCad footprint coordinates (2026-12-15)

Reimport KiCad boards and standalone footprints from the original
files. Earlier imports can have incorrect turns, mirrored centers and
misplaced footprint cuts even on the correct conductor. For authored
native designs, keep the native coordinates and regenerate review
exports. Check any manual compensation applied to earlier files.

The board origin and numeric X and Y axes stay fixed. A positive KiCad
quarter turn takes `(x, y)` to `(y, -x)` in these axes. A file footprint
turn `k` becomes native placement `-k`. The file already contains the
rear reflection. Recover native pad centers by reversing the local X
sign on the back. For a board pad angle `a` (zero if omitted), use
`k - a` on the front and `a - k` on the back. A standalone pattern
uses the file's local coordinates and negates pad and text angles.
The importer preserves signed turns without normalizing modulo 360.

Board export inverts these conversions. For example, placing a pad
at local `(2, 1)` on the rear at `(5, 5)` and native 90 degrees gives
a file offset of `(-2, 1)`, a footprint angle of -90 and a physical
center of `(4, 3)`. A native 30-degree pad in that placement has file
angle -60. Projection records pair native source values with converted
decimal tokens. Import records retain the original file tokens.

Patterns that previously differed only because of the placement turn
can now share a definition. Review saved pattern and model references
and rebuild derived artifacts. These corrections apply to the planar
subset. Consult omission reports for unsupported graphics and shapes.
Model transforms and precise text appearance still require separate
verification.

## Hypercircuit rear copper placement (2026-12-15)

Keep pad and copper artwork IDs local to the front-facing land pattern.
List conductors from front to back in the board stack. Rear placement
reflects their positions, skipping dielectric and other nonconducting
layers. For a stack with IDs `[0, 2, 7, 1]`, a local land on `0` goes
to `1` and a local land on `2` goes to `7`. A middle conductor stays
in place. The order of the numbers has no bearing on this mapping.

KiCad board pad selectors describe physical layers. Import now inverts
rear selections before sharing patterns. Export resolves each instance's
lands and copper artwork on the board. Reimport boards saved through
the old importer from the original KiCad sources. Older native files
have no marker distinguishing an imported board ID from an authored
local ID. For edited files, compare each rear instance against the
source and check shared patterns before changing any IDs. Regenerate
routing inputs, previews, DRC reports and fabrication outputs. Review
positions and rotations independently of layer membership. For example,
an off-center rear pad can still plot on the wrong side of the instance
origin. Verify the plotted coordinates against your source before using
the board for fabrication.

Handle `RoutingAdapterError::UnknownPadLayer { instance, pad, layer }`
in exhaustive matches. The ID names the missing local conductor. Supply
that conductor or correct the pattern. Structural layout validation
alone does not check every pattern against the placed stack.

## KiCad copper selection and failure reporting (2026-12-15)

Hypercircuit board import expects one layer table. Give each copper
layer a distinct name and unsigned 16-bit slot. Declare conductors in
stack order, including when slot numbers follow a different order.
Reserve `*.Cu` for all copper, `F&B.Cu` for the two faces and `*In.Cu`
for numbered inner layers. Use the same canonical names in a library's
routing map. A library that used `F&B.Cu` to obtain inner lands must
request them explicitly or use `*.Cu`. HyperDRC now expands `*In.Cu`
and counts a layer once per primitive even when selectors overlap.
Regenerate saved results that depended on the former interpretation.

The Hypercircuit 20240108 writer assigns canonical copper names by
stack position. Inspect `StackupLayerNameLowered` for source names.
A drill no longer expands a subset of lands to every copper layer.
Supply every referenced routing index in the stackup. Review omissions
on the export report even if no design rule sidecar was generated.

Update exhaustive error matches before rebuilding.

- `KiCadExportError` distinguishes `ZeroDecimalPlaces`, `InvalidCircuit`,
  `InvalidLayout`, `TooManyConductors` and `UnknownCopperLayer`.
  The two validation variants carry the original issue lists.
  `InvalidDesign` remains a guard for class resolution.
  The selected file version accepts at most 32 conductors.
- `KiCadLibraryImportError::UndecidedComparison` carries the field,
  refinement need and escalation stage. Handle it separately from an
  invalid dimension or malformed number. Use `PartValidation` or
  `Error::source` to inspect a `PackageResolutionError`. The legacy
  `InvalidPortablePart` variant remains available.

## Hypercircuit KiCad net and pad identity (2026-12-15)

Use a bare positive signed 32-bit integer to refer to a net by code.
Quote names that look like numbers. For example, `(net 1)` selects
code 1 and `(net "1")` selects the net named `1`. Zero, an empty name
or an absent field marks an unconnected pad. A declaration or inline
code and name pair can supply a name anywhere in the board, including
after the first use. Keep one name per positive code and one code per
numbered name. Repeating an identical pair is harmless.

Check `KiCadImportError::UnknownNetCode`, `ConflictingNet` and
`ConflictingNetCodes`. Resolve inconsistent zone labels and ensure
all pads of a logical pin have the same connection, including the
unconnected case. Use one net field per feature. Malformed fields
produce `Parse`. When a file has both an unmatched closing delimiter
and a later unterminated string, the shared parser now reports the
unmatched close first.

Regenerate boards with shared pads from the original source. The
writer emits logical pin numbers on mapped pads and records a distinct
physical ID in `KiCadExportOmission::PadIdentifier`. Keep the original
layout for physical IDs. A pad mapped to multiple pins, or an unmapped
pad whose ID would connect it to another pad's pin, fails with
`KiCadExportError::AmbiguousPad`.

Keep top-level symbol names unique in standalone libraries. The reader
returns `KiCadLibraryImportError::DuplicateSymbol` on repetition.
Board and library imports can now assign another suffix when a generated
physical ID is already occupied.

## Hypercircuit KiCad project dimensions and decimal export (2026-12-15)

Reimport project files from their original bytes if small differences in
net-class dimensions matter. The previous reader could round a JSON
number before recording it. The importer now keeps the authored
`track_width`, `clearance`, `via_diameter` and `via_drill` number tokens,
including exponents and trailing zeros. Remove duplicate object keys,
including equivalent Unicode escapes. Use JSON numbers for dimensions.
If a generated rule selects a different set of nets from a populated
project class, the importer reports `UnsupportedDesignRule` and skips
the conflicting bounds. Reordering the same set is allowed.

Regenerate all three KiCad files together. Board, rule and project
numbers now round directly to the requested fractional places, with
ties to even. The project retains each emitted number verbatim. The
result can differ from earlier output, particularly near a tie or
beyond binary64 precision. Keep the original model for exact work.
Rounding a small feature to zero can make a file unsuitable for reuse.

Handle `KiCadExportError::DecimalProjection { field, source }`. The
source is the Hyperreal rounding failure. Check the requested places
(1 through 1,000,000) and the unresolved scalar. The writer uses a
refinement floor of `-4096` for computable values. It returns no partial
report on failure. `NonFiniteScalar` remains possible when the writer
cannot construct a board arc midpoint. The `layout` feature now uses
the existing Serde dependency for native project encoding and decoding.

## Hypercircuit KiCad board import (2026-12-15)

Check `KiCadImportError` when reading board and footprint graphics.
Repair open line or arc chains (`OpenBoardContour`), shared junctions
(`BranchedBoardContour`) and collapsed edges, collinear arcs or
two-line retraces (`DegenerateBoardContour`). Each error names a
source item. Check for empty footprint names and explicit empty
references on `Parse` failures. Inspect `UnsupportedEdgePrimitive`
omissions for graphics outside the supported subset.

Reimport curved outlines from the original board when checking old
models. For a single exterior with strictly interior holes, the
leftmost point of the retained sweeps and lines now identifies the
exterior. This can reverse a mistaken exterior and cutout assignment
for a circle drawn as two arcs. Import does not prove loop nesting
or disjointness.

Match `UndecidedConductorThickness { needed, stage }` separately from
`InvalidConductorThickness`. The latter requires a proved nonpositive
value. The `circuit_issues` and `layout_issues` fields of
`InvalidImportedDesign` now carry the validation findings. Read
`.len()` for the previous counts.

## Hypercircuit history and placement checks (2026-12-15)

The editor keeps history schema v15. Direct `DesignHistory` deserialization
now validates the current document and replay evidence. Use `from_json`
or `from_json_migrating` for schema upgrades, duplicate-key rejection and
typed failures. Handle `DesignHistoryError::InvalidReplayLog` for empty
write sets, inconsistent revision order, mismatched inverse pairs and
reports that disagree with a retained original commit or the latest
operation. Restore a trusted snapshot if the history is inconsistent.
Starting a new `DesignHistory` from that snapshot discards undo, redo and
earlier rebase evidence.

Revisions locate original commits even if batch names repeat. Reports
for abandoned redo branches may have no surviving edits to compare.
The checks cannot authenticate past values. Keep the original history
when provenance matters.

A newly attached board must satisfy its placement rules by the end of
the batch. When moving an anchor, include matching origin changes for
all components driven by relative offsets, including indirect dependents.
The editor rejects a mismatch with `PlacementConstraintConflict` and
retains the original document. Check `UndecidedPlacement` for comparisons
that still require evidence.

## Hypercircuit native replay and editor diagnostics (2026-12-15)

Use `SemanticDocument` and `DesignHistory` with `from_json` or
`from_json_migrating` and `to_json_pretty` for checked interchange.
Direct Serde calls on `SemanticDocument` bypass validation. The schema
versions stay the same. Remove duplicate object keys, including equivalent escaped
spellings, and extra fields on exact points and segments. Scalar and
primitive construction failures during decoding still return `Json`
with the decoder message.

For `SemanticInterchangeError` variants that carried `issue_count`, read
`issues` from the first failing stage. Use `issues.len()` for its count.
For `InvalidEventTrace`, inspect both the zero-based request indices and
findings in `issues` and the optional first scheduling failure in `agenda`.
Handle `IndeterminateTransientRun` separately from `InvalidTransientRun`.
A strict comparison that needs more evidence cannot establish invalidity.

Handle `UncertifiedArc` before saving. Its `path` locates a board outline,
cutout or route segment by JSON pointer. Its `receipts` preserve start
incidence, end incidence and chord order in that order. Reconstruct from
the original geometry with certified endpoints. The native wire format
cannot retain a terminal approximation decision.

For `DesignEditError::UnsatisfiedPlacementConstraints` use `issues` in
place of `issue_count`. Handle `UndecidedPlacement` using `instance`,
`needed` and `stage`. A proved mismatch returns `PlacementConstraintConflict`.
Follow `Error::source` through history and edit errors for nested failures.

When upgrading embedded schematic drawings, omit the definition selector
and supply the original dimensions and pins. A missing unit defaults to
one on the placement and drawing. Pre-v15 histories may acquire several
definition IDs for distinct drawings of one symbol across undo and redo.
Migration looks up models in the current document. It cannot infer a
missing historical model. Supply one unambiguous 3D model declaration
when upgrading legacy board bodies.

## Hypercircuit electrical checks and release gates (2026-12-15)

For a single circuit, handle `CircuitValidation` and `UnexpandedSubcircuit`
in `ErcIssue` and `ErcRuleId`. These findings always block release, even
when a deck requests suppression. A ground port on a signal cannot power a
load. For hierarchy, call `CircuitLibrary::coppertrace_erc` with the
authored intent. Inspect both `structural` and `issues` or use `is_valid`.
Hierarchy validation can fail before intent validation.

Update matches on `SupplySource::FunctionalRole`. Read the containing
circuit from `target` and the occurrence from `path` (empty at the root).
Keep `role` and the full target to distinguish regulators within a scope.
A supply with no physical power output or root power input counts buck
and LDO roles once per instantiated owner. Bind an output locally or to
the selected child. Other references must have one unique flat destination.
An unused definition supplies nothing.

Bind each required terminal once, including aliases. A pin binding uses
its connected net. Declare the net kind or mark a local ground. Handle
`AmbiguousRoleBinding`, `UnconnectedRolePin`, `MissingRoleNetKind`,
`UnresolvedRoleOutput`, `ChildGroundPortOnSignal` and `SupplyOnGround`
in `CopperTraceErcIssue`. Handle `CurrentSenseDimensionMismatch` when
a resolved sense resistor lacks the appropriate dimension for resistance,
tolerance (relative or absolute resistance) or power rating.

Native `check` includes the hierarchy and semantic rules even without a
PCB. Findings return exit code 2. Include `ReleaseReport::semantic_erc`
when constructing or inspecting reports. `ElectricalRules` counts both
structural and semantic issues. Root PCB assembly still blocks unexpanded
children. Use `CheckedProject` to release a physically composed design.
Handle `ReleaseError::Assembly`. For assembly diagnostics, use
`AssemblyOutputs::try_from((&circuit, &layout))` and match
`AssemblyInputIssue::Circuit` or `Layout`. The existing `from_design`
returns `None` on either failure.

## Hypercircuit hierarchy, bundle and intent admission (2026-12-15)

### Resolving flattened names

Use `CircuitFlatteningReport::root_nets` to resolve authored root nets.
Include the new field when constructing reports or use `..` when matching.
The first root net in declaration order represents aliases with the same
global key. Otherwise the first instantiated declaration allocates the
global. Unused definitions still undergo validation and contribute no
flat nets. Ground markers follow connected ports and aliases. Distinct
ground representatives, incompatible boundary types and conflicting
rail declarations can prevent flattening.

Use `FlattenedCircuitScope::path` for the original segments and its
`nets` and `instances` maps for generated IDs. Rebuild cached flattened
circuits and composed layouts from the authored definitions. In generated
names, each path segment and child leaf escapes `%` as `%25` and `/` as
`%2F`. For example, a single child named `a/b` yields `a%2Fb/R` for its
local `R`, while two successive children still yield `a/b/R`. Preserve
root names verbatim. A generated net can receive a prefix and numeric
suffix to avoid a collision. Conflicting root and child component owners
fail with `DuplicateComponent`, including owners of manual stamps.

### Updating validation and error handling

- Handle `CircuitLibraryValidationIssue::UnresolvedCircuit` alongside
  `InvalidCircuit`. Inspect the full local issue list in either case.
  Forwarding to a missing child retains `UnknownModuleParameterTarget`.
- Handle `HierarchyError::WorkDenied` and `IndeterminateRailAgreement`.
  `DesignIntentIssue::IndeterminateGlobalValue` means strict equality
  was undecided for matching nominal metadata. A proved difference or
  incompatible metadata still yields `ConflictingGlobalNet`. Resolve
  the comparison before relying on a joined circuit.
- Handle `SignalBundleValidationIssue::AmbiguousEndpointCircuit` and
  `InvalidEndpointSurface`, and `SignalBundleBindingError::InvalidInstance`
  and `InvalidBindings`. Failed binding leaves the library unchanged.
  Run library validation after completing all child connections.
- Give pin origins a declared model terminal. Byte offsets and editor
  coordinates must agree on ordering, including equality for empty spans.

## Hypercircuit Newton evidence and small-signal AC (2026-12-15)

### Producing and reusing a bias

In 0.3.0, obtain `DiodeNewtonSolveReport` and `MosfetNewtonSolveReport`
from a solver. Each report now has a private field. Replace struct
literals with solver calls and use `..` in destructuring patterns.
The public fields remain available for inspection. Converged reports
share the accepted state, tolerances and equations with any promoted
`AcOperatingPoint`. Iteration-limit reports lack that evidence even
if their last residual replay passed.

Handle `AcOperatingPointError::InconsistentEvidence` for missing or
inconsistent final evidence. Editing public values cannot certify a
different bias. Inspect `current_tolerance()`, `voltage_tolerance()`
and `provenance()` on the accepted point. A true-law residual can
satisfy its tolerance without being zero. The diode derivative still
crosses the binary64 boundary.

A complete small-signal lowering requires the receiving circuit's
time-zero linear stamps and nonlinear device laws to match the accepted
equations. Instance order may change. Matching uses the retained scalar
representations, identities and terminal bindings. This also applies to
reports from standalone Newton solves. Recompute the DC point after
changes to the bias equations or their representation. AC amplitudes
can change independently. A transient companion stamp generally differs
from the corresponding static device stamp.

### Updating diagnostic matches

- Handle `AcAnalysisError::BiasMismatch` for different DC stamps or
  incomplete coverage and `BiasLowering` for failures reconstructing the
  bias. Changed device laws can produce `AcDeviceLoweringIssue::UncertifiedOperatingPoint`.
  Inspect every issue before using a partial lowering report.
- Handle `AcAnalysisError::UnresolvedCircuit` and
  `IndeterminateAngularFrequency`. Both nonlinear DC solvers carry an
  unresolved validation report in `LinearLowering` through
  `DeviceLoweringIssue::UnresolvedCircuit`. MOSFET parameter and policy
  comparisons can return `IndeterminateComparison`.
- Match `AcDeviceLoweringIssue::IndeterminateParameter`, `Admittance`,
  `Diode` and `Mosfet` to retain the failed check or original cause.
  Inspect `CircuitError::LinearDivision` for the scalar failure during
  real or complex elimination. Complex solve and replay propagate `WorkDenied`.
- Bind the leading positional pins of linear devices explicitly, even
  when a pin is optional in the model. An auxiliary pin cannot supply its
  missing role. A Shockley diode needs exactly two bindings. Standalone
  MOSFET solves require distinct component IDs.

## Hypercircuit admission and manual stamps (2026-12-15)

Update exhaustive matches for the following changes in 0.3.0.

- Handle `CircuitValidationIssue::UnresolvedSourceTiming` and
  `IndeterminateRailCurrent` when the strict predicate cannot decide a
  timing condition or current limit. Sampling and breakpoint lookup share
  the timing checks and report undecided comparisons as
  `SourceWaveformEvaluationError::IndeterminateTime`.
- In `DeviceLoweringIssue`, inspect `UnresolvedCircuit` for the complete
  validation report, including any independent structural failures.
  `IndeterminateParameter` identifies a passive coefficient with unresolved
  sign. `ResistanceReciprocal` carries the failed division. For a waveform
  evaluation failure inspect `Waveform { component, error }`. A scalar
  source parameter cannot replace a failed waveform.
- Match `SourceWaveformEvaluationError::Scalar` for the original
  `hyperreal::Problem`. Exhaustion while finding the pulse cycle applies
  to the floor decision schedule. Match `DeviceLoweringIssue::Waveform`
  to keep the component and its cause together.
- Handle `IndeterminateTimestep` and inspect `Incomplete` on both
  `TransientStepError` and `DiodeTransientStepError`. A missing non-ground
  voltage in a diode endpoint now produces `DiodeTransientStepError::MissingVoltage`.
  A candidate of the wrong size fails with `CandidateLengthMismatch` through
  `DiodeNewtonSolveError::Mna`.
- Both `TransientRunError` and `DiodeTransientRunError` expose
  `IndeterminatePolicy`. Session setup wraps an undecided run policy in
  `TransientSessionError::Run`. Handle `TransientRunError::IndeterminateTime`
  for unresolved run-time ordering.
- With `layout`, connecting a pin or attaching a stimulus after model
  removal can return `DesignBuildError::MissingDeviceModel`. Restore the
  referenced model before retrying. Pin handles retain a declaration
  snapshot. A successful pin edit leaves manual equations unchanged.

`Circuit::linear_mna_system` treats the marked reference name and `None`
as ground on all stamp terminals. Handle `CircuitError::MultipleGroundNets`
for conflicting markers and `DuplicateUnknown` when a voltage unknown
reuses the ground name. When calling `LinearMnaSystem::from_stamps`
directly, use `None` for every grounded terminal. That constructor has
no circuit declaration to consult.

## Hypercircuit transient sessions (2026-12-15)

Match `TransientRunStatus::InProgress` for a running session. Only a
reached sample cap produces `AcceptedStepLimit`. Batch runs still return
terminal statuses. A breakpoint or an explicit target can shorten a step
below the configured minimum. A fixed run resumes its authored proposal.
Adaptive proposals resume at or above the minimum before the next clip.
Recheck saved sample grids and any diagnostic fingerprints that depend
on the old stepping or progress behavior.

Use `agenda_mut()` to schedule, cancel or replace events. Leave delivery
and clock advancement to the session. Handle the new
`TransientSessionError::AgendaOutOfSync` if the clock or delivery count
changes independently. A target that cannot be ordered now produces
`IndeterminateTargetTime`. A proved range violation gives `InvalidTargetTime`.

Both callback adapters count every delivery against the per-action cap.
After `DeltaCycleLimit`, the next due event remains pending. Resume with
the same runtime and a positive cap. A stop-time event added after
completion reopens delivery. An event beyond the stop stays pending.

Handle `TransientSessionError::WorkDenied` at session admission and
publication checks. An error from inside a solve still travels through
`Run` and its source chain. Completed samples, deliveries and callback
mutations remain committed on interruption. Resume in a fresh scope.
If only the final publication was interrupted, another action confirms
completion without repeating the solve or callback.

For `TransientSessionAuditReport` literals, include
`first_behavior_failure`. It holds the first failed dispatch ID and its
typed error, boxed together, or `None`. A handler error consumes the
delivery and blocks certification even if later steps reach the stop.
The diagnostic fingerprint includes this failure when present. Rebuild
the session and runtime from the original inputs to replay a failed
handler from scratch.

## Hypercircuit event replay and scalar diagnostics (2026-12-15)

Regenerate stored diagnostic fingerprints from the retained inputs.
The agenda algorithm is now `fnv1a64-pair-v2` and the transient session
uses `hypercircuit-session-fnv1a64-pair-v2`. Both lanes now multiply
by `0x100000001b3` after each byte XOR. The first lane starts at
`0xcbf29ce484222325` and the second at `0x84222325cbf29ce4`.
Compare fingerprints only
within one implementation version. Agenda clocks include the retained
recipe for opaque values. Both fingerprints exclude disposable numeric
caches. A match cannot authenticate a log or prove mathematical equality.

Hyperreal's `{:-?}` debug form prints the scale and class of a `Real`
and expands its recipe for an opaque basis. A `Computable` prints its
recipe. Ordinary `{:?}` includes live accelerator state as before.
Keep ordinary debug for inspecting cache contents.

When restoring a `CircuitEventAgenda`, preserve the phase of the most
recent delivery at the current clock. A forward clock advance clears
that phase. Keep the next identity equal to the number of successful
schedules, including replacements. An inconsistent snapshot now fails
during decoding, before a handler or simulation can consume its queue.

Each nonempty `schedule_preordered` call records a half-open range of
**lifecycle record positions** in `preordered_batches`. For example,
a single direct schedule followed immediately by a two-event trace
records `[{"start":1,"end":3}]`. Old JSON without bulk admissions can
omit the field. For older snapshots with a nonzero `preordered` count,
replay the original scheduling calls or recover their exact ranges from
the original trace log before import. The count alone cannot establish
the boundaries. A missing witness causes a counter mismatch.

Add the following `CircuitEventReplayIssue` cases to exhaustive matches.

- `InvalidSequence` and `NextIdentityMismatch` identify allocation errors.
- `ClockMismatch` and `InvalidDeliveryOrder` identify a wrong phase,
  time or skipped predecessor, including a later cancellation.
- `InvalidPreorderedBatch` and `InvalidRequest` identify bad trace
  ranges and inadmissible event text. Keep the latter's typed source.

Check `is_valid()` before using reconstructed events. A refused queue
ordering leaves the replay queue empty. Verify the initial clock,
intermediate analog advances and external cause claims separately.
Restoring a `StochasticStream` now checks the generated samples, next
index and continuation state. The seed cannot establish the intended
use of a caller-supplied label.

## Hypercircuit placement search and route tuning (2026-12-15)

Regenerate placement reports when a rotation or board side can change
the location of a pin or pad. Later trials now use the accepted transform
of the other component. Update exhaustive `PlacementSolveIssue` matches
to keep the first geometry failure reported for a component.

- `UndecidedConstraint` identifies the rule and instance.
  `UndecidedClearance` identifies both components. Preserve `needed`
  and `stage` for either refusal.
- `BoardQueryFailed` carries the board geometry error. Keep this
  distinct from `IndeterminateBoardContainment`, which can also arise
  when a search coordinate cannot be ordered against the board bounds.

A legal length adjustment must stay inside or on the requested polygon
for every leg. A detour may touch a routing region only if the rule
permits its net, layer and direction or excludes the net from its scope.
When no later span succeeds, inspect `LengthTuningIssue` for
`RouteConstraintViolation` or `IndeterminateRouteConstraint`. Both
carry the route and region IDs. The latter means contact could not be
decided. A single length proposal still needs separate checks for pad
escape, width and clearance before fabrication.

`PhaseTuningReport::members` includes the failed length attempt on
member rejection. Earlier members can contain provisional changes.
Apply the group with `PhaseTuningReport::apply_to` on the source layout.
A rejected group has no replacements and returns `None`.

## Hypercircuit placement and inherited routing rules (2026-12-15)

Update exhaustive matches for the following diagnostics. Keep the
`needed` and `stage` values when reporting a refused strict comparison.

- `LayoutValidationIssue::UndecidedPlacementConstraint` identifies a
  region ordering or maximum distance whose validity is unknown.
  `PlacementResolutionIssue::Undecided` carries that refusal or one
  encountered while checking alignment, bounds, distance or rotation.
  Search can surface it inside `PlacementSolveIssue::ConstraintResolution`.
- `PlacementPinAccessIssue::UndecidedPolicy` names the field that stopped
  the direct audit. A proved sign violation still yields `InvalidPolicy`.
- `LayoutValidationIssue::UndecidedViaDimensions` identifies an effective
  drill and land whose order could not be established.
  `RoutingAdapterError::UndecidedWidth` stops a complete per-net rule
  when the preferred width and minimum cannot be ordered.

Check `is_satisfied()` before consuming resolved positions. A relative
cycle leaves affected origins at their authored positions, including
those depending on the cycle. Search distinguishes
`PlacementSolveIssue::IndeterminateEnvelope` from `InvalidPadEnvelope`.
The first means the selected envelope could not be bounded. The second
identifies a malformed pad selected for bounding. Repair the geometry or
resolve the undecided comparison and rerun search. Check `is_solved()`
before applying a report. The search can still return provisional moves.

Rebuild routing problems after class resolution. The emitted rule uses
the larger of the effective preferred and minimum widths when both are
present. The original declarations remain available. If a named style
does not supply via geometry, ensure that the effective preferred drill
does not exceed the land, even when the two fields come from different
classes. A proved oversize yields `InvalidNetClassConstraint`. Equality
passes this comparison. Check physical annular clearance separately.

## Hypercircuit stitching and ts-circuit routing (2026-12-15)

Assign a conductor to each index in a stitching span. A gap now yields
`LayoutValidationIssue::InvalidZonePolicy` and direct realization stops
with `ZoneStitchingStop::InvalidPolicy` before the first candidate.
Check copper keepouts on every connected layer, including internal
lands. A site must clear each applicable polygon by at least the land
radius plus the authored edge clearance. Rebuild derived vias, routing
obstacles and fabrication evidence after applying this change.

For `SimpleRouteJson`, supply unique, nonblank layer names and unique
indices. Include all conductors between each returned via’s endpoints.
Successive vias must share the same exact point and the preceding exit
layer must match the next entry layer. Give the original JSON text to
`TscircuitRoutingImportReport::from_str`. Parsing and reserializing it
through binary64 first can erase short segments. Numeric import records
now retain the original number spelling. Recheck candidates whose
coordinates previously rounded to the same value.

Handle three new `TscircuitRoutingError` variants. `Scalar` retains
the field and original arithmetic error. `Undecided` retains the strict
predicate request and stage. For `CollapsedDimension`, try increasing
`decimal_places` up to 15 and check that the emitted dimensions and
board bounds survive. Rebuild the routing problem after layout changes.
Projection records now show the number token written to JSON, which
may omit trailing zeros. Line orientation is computed before projection.
Check proposals against the exact source layout because rounding can
change clearance even when every dimension survives.

## Hypercircuit and HyperDRC readiness (2026-12-15)

Handle `DrcHandoffOmission::NetClassResolution` if the class graph has
changed since validation. Repair the graph and rebuild the handoff.
Independent pair rules remain available. Specify plating on slots as
well as round holes. With `UnspecifiedDrillPlating`, the native plating
flag is a placeholder. Check omissions separately when using
`HyperDrcReadinessReport::is_release_clean` directly. It now requires
zero blocking coverage records and zero errors. Provide uniquely named
conductors in physical order for mask and paste checks. An unavailable
surface image can block coverage even when no violation was measured.

Handle `DrcHandoffOmission::TestAccess` for local validation failures.
Match `TestIntentIssue::UndecidedProbeDiameter { access, needed, stage }`
to retain the strict comparison request. `InvalidProbeDiameter` now
means proved nonpositive. Supply access positions and diameters in
their declared frame. Remove any manual axis reversal or unit conversion
already described by that frame. Panelization converts both quantities
before child placement and rejects invalid frames. The direct
`HyperDrcHandoff::from_materialization_with_context` assumes millimetres.
The release workflow uses `fabrication.source_length_unit`. Read generated
scan claim IDs from the handoff because a collision with an authored ID
can add a numeric prefix.

In Hypercircuit, list the desired layer IDs in `KeepoutScope::Copper`.
An empty selection covers no layers. In direct HyperDRC calls,
`AuthoredKeepoutScope::Copper(Vec::new())` selects copper on every layer.
Use `All` to include component envelopes on both faces as well.

## Hypercircuit release identity and test coverage (2026-12-15)

Handle the new `Result` from `IntelligentPcbExchangePackage::digest`,
`ManufacturingReleaseBundle::manifest_json_pretty` and the
`canonical_bytes` and `digest` methods on both `ArtifactCatalog` and
`ManufacturingReleaseCore`. Propagate failures with `?` before publishing
an identity. Handle `ArtifactCatalogError::InvalidDigest(path)` for
a descriptor without a canonical SHA-256 digest. Bundle verification
retains that error through `Catalog` and reports core encoding failures
through `ManifestJson`. Valid catalog and release encodings are unchanged.

Exchange digests now verify the package, including each payload. Use
`IntelligentPcbExchangePackage::new` to order descriptors by path.
Supply nonblank media labels and a valid source release digest.
For IPC-2581 inspection, set `namespace_attribute` to `xmlns` on an
unprefixed root or to the declaration for its actual prefix, such as
`xmlns:ipc` for `ipc:IPC-2581`. The reference ban also applies to
attribute values at every depth. Keep CDATA inside the document element.
Official schema validation remains a separate step.

Regenerate stored HyperDRC test target IDs and boundary-scan claim IDs
from authored names. In circuit, instance and chain components, encode
`%` as `%25` and `/` as `%2F` in that order. Keep the trailing net or
pin verbatim. For example, circuit `board/net:A` and net `B` produce
`circuit:board%2Fnet:A/net:B`. The old spelling could also identify net
`A/net:B` in circuit `board`. Recheck coverage using the original intent
because the old combined string alone cannot resolve that ambiguity.

## Hypercircuit grid and keepout decisions (2026-12-14)

Recompute cached route proposals and placement access scores. A short
trace inside a keepout or a via land overlapping a copper keepout on
either incident layer can now block a previously accepted proposal.
Escape policies also apply to a segment that meets a terminal’s closed
Manhattan neighborhood very near an endpoint.

Count distinct coordinates when sizing a feature-aligned grid. A state
allowance bounds search expansions and limits the mesh dimensions.
It does not cap a move’s physical length in pitch units. Queue costs
saturate at `u64::MAX`. Adaptive snapping refuses an unrepresentable
pitch index with `GridTooLarge`.

Handle `IndeterminatePredicate` when the router cannot establish a
required scalar order or measure pair geometry. Refinement now reports
such a refusal even where a missing proposal previously produced
`NoProgress`. Search-time failures remain in the iteration reports.

## Hypercircuit route measurements and search counts (2026-12-14)

Add a match arm for `RoutingQualityIssue::SegmentLength { route, segment, source }`.
The index is zero-based within the named route. The scalar error makes the
report `Unmeasurable` even if another net is missing. Discard any stored
totals derived from partial measurements. A multi-terminal net whose route
records all have empty segment lists now contributes `MissingRoute`.

Recompute lengths that previously exhausted sign refinement. Hyperreal can
recover some exact norms by proving both displacements rational before
squaring. Hyperpath line lengths and Hypercircuit route and terminal-tree
measurements use this recovery. A complete measurement still leaves
connectivity, clearance and the availability of a stretch ratio to the caller.

Refresh search work baselines for runs that reached an expansion limit.
Single-net and differential-pair searches now count only admitted states,
including the target check. A refused state used to add one to the reported
count. Each pair continues to share one allowance per joint search.

## Hyperpath tangent branches and vertex crossings (2026-12-14)

Regenerate stored curve cell graphs and derived nesting reports. At a
shared tangent, outgoing order now depends on how the curves separate
near the vertex. Two externally tangent disks can recover both bounded
faces and their common exterior. Handle `UndecidableCellOrder` if the
local comparison cannot be certified. Keep supplying all required splits
to the fragment builders. Local order alone cannot discover missing
intersections or resolve boundary ownership on coincident spans.

Recompute loop roles even for walks whose areas are unchanged. At a
vertex on a horizontal ray, each incident branch below the ray contributes
one crossing. This corrects both false and missed holes when a line meets
an arc or a Bézier. Interior extrema leave parity unchanged. A boundary
hit or undecided containment can still leave a role `Uncertain`.

## Hyperpath direct Bézier contacts and subdivision (2026-12-14)

Update exhaustive matches on `BezierArrangementError` to handle
`EventCountMismatch { curves, event_lists }`. For nonempty input,
pass one event list per source, including an empty list for an uncut
curve. An empty source slice still gives `EmptyInput`.

Recompute cached line contacts. A double root with zero curve velocity
in a quadratic support equation now gives `OnePoint` when the first
nonzero displacement is transverse. A segment reduced to a point
also cannot establish tangency. Mixed arrangements continue to reject
degenerate lines. Diagonal overlaps can now split a rational quadratic
whose middle weight is zero.

For an axial conic overlap, the values in `hodograph_numerator_controls`
remain unchanged. Earlier documentation mislabeled them as Bernstein
controls. For stored values `[a,b,c]`, use
`derivative_numerator_bernstein()` to obtain `[2a,b,2c]` for N′W−NW′.
Divide the evaluated numerator by W² to obtain the coordinate derivative.

## Hyperpath selected Bézier visits (2026-12-14)

Recompute cached cubic and rational quadratic arrangement reports. An
overlapping pair of isolators can now yield strict order or equality.
Use the order and sequence fields to decide whether to traverse spans.
Equal visits still block a strict sequence. A proved order alone supplies
no native cut.

For cubic support contacts and axial inverse boundaries, a verified
rational root can now appear as a singleton before segment clipping.
This can change the number of fragments and their indices, including when
a contact lies exactly at a line endpoint. Use the promotion records to
identify native visits. Root recovery has a finite refinement cap and can
leave a parameter represented only by its interval. Overlap traversal may
remain unresolved even after all individual endpoints have been promoted.

## Hyperpath overlap evidence and face walks (2026-12-14)

Rebuild cached line and Bézier arrangements. Check the pair events and
`CurveArrangementHalfEdge::next` before traversing a graph. Unresolved
line/conic and line/cubic contacts can leave vertices, edges and twins
available for inspection with all successors unset. Faces and loop roles
are then empty. This does not establish an empty region. An isolated cubic
equation can still supply walks if every possible visit has a native split.
Individual overlap promotions cannot settle the full traversal.

For an axis-aligned cubic that doubles back along the line, handle
`Unknown` even when the endpoints appear disjoint or touch at just one
point. For example, the image of 24t(1−t) reaches 6 between two endpoints
at zero. The inverse witnesses at 9/2 survive at 1/4 and 3/4. An isolated
stationary parameter can also preserve monotonicity. At a shared corner
the first nonzero outgoing control difference determines the turn.

Conic inverse roots outside the unit interval or with undecided membership
remain in `algebraic_breakpoints`. Only candidates certified in both domains
participate in source sequences and spans. Follow the stored indices into
the full candidate list. Filtering that list first changes the indices.

## Hyperpath Bézier arrangements and loop roles (2026-12-14)

Recompute cached cell graphs and all areas derived from quadratic or conic
fragments. `CurveArrangementCellFace::signed_area_twice` sums the oriented
integral of `x dy − y dx` over the walk. For the quadratic with controls
(0, 0), (4, 8), (8, 0) and its chord, the bounded face now reports 128/3.
Divide the final walk value by two for signed area. A translated edge also
contributes an endpoint term, so rescaling old reports cannot repair them.
An unsplit closed cubic can now contribute an edge whose two vertex indices
are equal. Use the half-edge and twin indices to distinguish its directions.

For simple, fully split walks with disjoint or nested interiors,
`CurveArrangementLoopRoleReport::containers` records enclosing walks.
A smaller child can cover the parent's interior witness. It no longer
counts toward the parent's depth. Handle `Uncertain` if a required
comparison or ray decision fails. An unresolved role can have a partial
container list.

Direct line contacts with polynomial quadratics, degree-lowered cubics
and rational quadratics count distinct points in the intersection class.
Iterate the entire witness list even for `OnePoint`. Separate parameters
can visit the same point. Both policies require certified comparisons.
If a line/quadratic relation remains `Unknown`, its pair and mixed
arrangements withhold the cell graph. Check events before interpreting an
empty graph. For cubics and conics, also check the algebraic promotion
records before using fragment boundaries.

## Hyperpath detour checks and length reports (2026-12-14)

`obstacle_aware_detour_meander` and `keepout_aware_detour_meander` now
check the retained segment when the requested extension is zero. Contact
with a closed obstacle, including tangency or an endpoint on the boundary,
returns `MeanderError::ObstacleConflict`. A clear segment, even a diagonal,
remains a single segment with no side choices. The bump count must still be
positive. A proved reversal of either rectangle axis gives
`InvalidObstacleBounds`. If neither axis is proved reversed and the order
cannot be certified, handle `ObstacleDecisionUnknown`.

Callers that inspect certification rows should account for two active
constraints in `length_match_problem`. The original `length match` equality
is followed by `nonnegative extension`. A negative extension can no longer
certify a shorter target. The variable also retains its proposal lower bound.

For single, repeated and nonuniform detours, `certify_target_length` adds
a third row, `measured meander length`, using the current segments. An
empty list sums to zero. A source or leg without a certified axial length
gives `UnsupportedSourceGeometry`, including a retained diagonal. Check
`all_satisfied()` across the report. Validate connectivity, agreement with
bump metadata and copper clearance separately.

## Measurement scope for elastic and dielectric properties (2026-12-13)

`ResolvedPropertyReport::scope` accompanies every published value. It records
the trimmed unit, material state and source condition. An external proposal
carries its own scope. Source lists continue to include every considered row.

`derive_isotropic_shear_modulus` accepts exact inputs measured in the same state
and condition, with Poisson ratio expressed as a fraction in unit `1`. The
reported shear modulus inherits the unit of Young's modulus. Convert percentage
data to an exact fraction before supplying it. Handle
`PhysicsError::IncompatibleElasticScope` for incompatible exact measurements
and `UnresolvedElasticInputs` for an input conflict, interval, external proposal,
invalid enclosure, incompatible rows or undecided comparison. The latter carries
the status of each input. A missing input alone still yields `Ok(None)`.

For controlled-impedance boards, each dielectric layer's permittivity and
loss tangent must share a measurement scope. The board-wide pair requires a
common declared test condition across layers. Per-layer evidence records its
scope. Handle `IncompatibleDielectricMeasurements`,
`IncompatibleDielectricLayerConditions` and `UndecidedDielectricHomogeneity` in
matches on `DrcHandoffOmission`. An unresolved sign now carries the refinement
request in `PcbMaterialPropertyIssue::Undecided`. A definite sign violation
retains its existing diagnostic.

## Material property interval resolution (2026-12-13)

Handle `InvalidInterval`, `IncompatibleScope` and `Undecided { needed, stage }`
in exhaustive matches on `PropertyResolutionStatus` and `PcbMaterialPropertyIssue`.
A strict comparison that cannot separate two exact claims now carries its
refinement request. Missing data still resolves as `Unknown`.

Numeric rows of one kind must agree on unit (after trimming whitespace),
state and condition. Resolution intersects all their closed enclosures.
An exact scalar must lie inside every enclosure. A singleton produced solely
by interval assertions retains its interval status. `PropertyValue::interval`
returns `UndecidedParameter` for unresolved order and `InvalidPropertyInterval`
for a proved inversion.

## Mass orientation and residual replay diagnostics (2026-12-13)

Match `PhysicsError::UnknownSignedVolume { min_precision }` when a mass
report cannot certify orientation. The field records the binary refinement
floor requested from Hyperreal. It also reaches modeling callers through
`ValidationError::MassProperties` with kind `Undecided`. A proved zero
volume still gives `ZeroVolume`.

Handle `PhysicsError::ResidualEvaluation(error)` when an active residual
expression fails. The error chain exposes the Hypersolve evaluation error,
the expression error and any underlying Hyperreal problem. A successfully
evaluated row can separately have an unresolved sign.

`HypersolveResidualReplayReport::all_residuals_zero` checks the current
normalized values, including after public-field edits. The stored signs
and summary status describe the original replay. A strict inequality has
zero normalized residual at equality. Use `hypersolve::certify_candidate`
with the original problem and bindings to check feasibility.

## Physical triangle and plane queries (2026-12-13)

Point/plane, segment/plane and point/triangle queries now return
`PhysicsError::UndecidedParameter` for an unresolved required sign.
Applications matching `UnknownShapeQuery` on these paths should inspect
`parameter`, `needed` and `stage`. Plane queries name the point, start or
end numerator. Triangle queries identify the winding normal, the plane
numerator or the directed edge AB, BC or CA. Coplanar triangle reports
still require three edge signs. A single proved nonzero normal coordinate
can establish nondegeneracy.

## Physical ray and plane queries (2026-12-13)

Handle `PhysicsError::ZeroPlaneNormal` and `ZeroRayDirection` for degenerate
inputs to shape and optical queries. The carriers still accept public-field
edits. Classification checks the geometry used by the current call.

Ray queries report an unresolved comparison as `UndecidedParameter` with the
operand name, refinement need and stopping stage. The old optical path used
`UnknownOpticalClassification`; the shape path used `UnknownShapeQuery`.
A scalar failure constructing the intersection parameter carries its cause in
`ScalarOperation`. Optical classification needs only the relation. A valid
on-plane ray gives `OnInterface` in optics and `OriginOnPlane` with parameter
zero in the shape report, including when the direction is tangent.

## Physical parameter admission and report status (2026-12-13)

Handle `PhysicsError::UndecidedParameter { parameter, needed, stage }` for
strict parameter sign and fraction checks. The parameter name identifies the
quantity under test. Contact material admission uses this diagnostic for
unresolved friction and restitution. Density retains its own diagnostic.

Thermal, optical, mechanical integration, shear-modulus and photochemical
formula errors can return `PhysicsError::ScalarOperation { operation, source }`.
The scalar cause is available through the standard error chain. A proved
negative optical depth gives `NegativeOpticalDepth`. A negative heat-generation
input gives `NegativeHeatGeneration`.

Replay checks the current public operands of the thermal slab and lumped steps,
Snell and Fresnel formulas, passive attenuation, working curve and diffusion
numbers. The linear isotropic electric response inherits the material status,
including `Lossy` and `BoundedUnknown`.

## Mass-property diagnostics and mesh history (2026-12-13)

On `PhysicsError`, handle `UndecidedDensity { needed, stage }` when strict
classification cannot determine the density sign. `NonPositiveDensity`
identifies proved zero or negative density. This applies to solid materials,
fluid rest density and uniform-density mesh reports. Handle
`MassPropertyDivision(problem)` for a rejected scalar quotient.
At the modeling boundary, `solid::exact_mass_properties` returns the native
failure in `ValidationError::MassProperties`. Its error source can be
downcast to `hyperphysics::PhysicsError`.

When constructing or destructuring `MassPropertyCertificate3`, account for
the new `construction` field. It records the native mesh's construction
qualifications for the current call. A bare triangle list has untracked
history. Interpret the volume sign as evidence about the supplied coordinates.

## Hyperparts interval order diagnostics (2026-12-13)

Handle `PartsError::UndecidedIntervalOrder { needed, stage }` when constructing
a voltage envelope, voltage rating or closed assertion interval. It carries
the strict predicate's refinement request and stopping stage.
`InvalidVoltageEnvelope` and `InvalidAssertionRange` now identify a proved
reversal.

For a pin with two parsed voltage tokens, inspect
`ImportIssueKind::VoltageInterval { endpoints, error }`. A reversal appears in
`rejected_fields`. An undecided order appears in `review_requirements`.
Both keep the source spellings in lower, upper order. The terminal receives a
voltage envelope only when strict comparison proves the endpoints are ordered.

## Hyperparts numeric import diagnostics (2026-12-13)

Handle `ImportIssueKind::Numeric(problem)` when matching import issues.
When Hyperreal fails to parse a field, the importer retains its `Problem` in
`rejected_fields` with the original field path. For example, `3/b` gives
`BadFraction` and `3/0` gives `DivideByZero`. Source-format checks such as
the ban on underscore separators still produce `Rejected`. An exact scientific
literal can enter the handoff even when its power of ten needs lazy storage.
A pin with one supplied voltage endpoint now records that field's parse outcome
alongside the requirement to review the missing endpoint.

## Hyperparts physics handoff readiness (2026-12-13)

After editing a supplied physical property handle, retain its nonempty owner,
handle and property strings. After editing an assertion interval, ensure that
strict comparison can prove its lower endpoint is at most its upper endpoint.
`PhysicsHandoffReport::is_certified_ready` checks both conditions again when
called, including for nested records. A singleton interval is valid.

## Hyperparts EDA handoff readiness and footprint units (2026-12-13)

Supply a strictly positive `exact_grid` for an exact route. An invalid grid
qualifies the route for review, and its handoff carries the field rejection.
A route declared missing retains its source handle in evidence. A model with
an omitted owner has an unresolved reference. Neither provides a usable
geometry address until the source is corrected.

After editing an intake result, call `is_exact_ready` to check the current
report, source references, required handoff fields and recorded qualifications.
The downstream owner validates the actual model, route, circuit or artifact.

Scientific notation in compact footprint dimensions now contributes to the
coefficient. For example, `pitch=1e-3mm` gives 1/1000 mm. A unit beginning
with an exponent-like sequence can be separated by whitespace, as in `4 e2`.

## Hyperparts imported package pin roles and identities (2026-12-13)

Use `Terminal::pin_function` to inspect the original source assertion, including
a differential pair label, a custom role or an explicit omission. A no-connect
role now gives `Unsafe` in either connection direction. Shield, thermal, custom
and differential roles need more information for a positive connection verdict.
A differential pin retains its signal polarity.

Package pin IDs are case-sensitive. When several rows have the same ID, intake
rejects every row with that ID and records its source index. Correct the ID in
the source before looking up that terminal. Uniquely identified pins remain
available even when the package needs review.

## HyperBREP rational Bézier archive diagnostics (2026-12-13)

When a homogeneous endpoint cannot be projected during native replay, inspect
`GeometryError::PlanarCurve` inside `PersistenceError::Build`. Pcurves, rational
sources of analytic parallels and rational point definitions now carry the same
Hypercurve constructor diagnostic. A zero endpoint weight reports construction
of a rational Bézier with the boundary reason. Interior controls can have zero
weight when the source and its requested operation admit them.

## HyperBREP selected rulings on multi-span NURBS patches (2026-12-13)

A plane parallel to the translation direction of a ruled NURBS patch can now
return a selected straight ruling at an isolated profile root in either knot
axis. The section retains the original knot coordinates. Its surface pcurve
can use a polynomial graph over the root enclosure, and its spatial curve
can use the corresponding planar image. Use the returned parameter range and
pcurve correspondences. An interior root carries the order of the incident
span’s plane equation. A ruling at a shared knot can still report `None` for
that order. Replay of a polynomial section on a multi-span spline requires its
graph rectangle to fit inside one native knot cell.

## HyperBREP plane sections in a single NURBS knot rectangle (2026-12-13)

A plane section of a clamped single-span NURBS patch can now return an exact
selected branch when the profile intersection has no scalar point or parameter.
This recovery requires a certified injective projection onto the cutting plane
and a successful decomposition of its incidence polynomial. The surface pcurve
uses the original knot coordinates. For example, on a chart spanning [2,5] by
[−3,3], a double ruling can run from −3 to 3 at the root of (u−2)³ = 27/5.
Use the returned edge domain and each pcurve’s correspondence to evaluate it.

## HyperBREP plane sections of translated tensor patches (2026-12-13)

A plane section along a straight ruling can now report the root order of the
profile's signed plane height through `polynomial_contact_exponent()`. For
example, the patch `(2u, v, (2u−1)²)` cut by `z=0` gives one line with
exponent two. A plane cutting across the translation direction gives exponent
one. A ruling on an interior spline knot can still return `None` because the
adjacent spans have separate equations.

For rational Bézier patches, a profile contact without scalar coordinates
can now yield a selected polynomial section through the general pullback.
Consumers can evaluate its two pcurves, restrict or reverse the section, and
recompute it from the native patch. Code matching on a line representation
should use the section's spatial curve and parameter mappings.

## Hyperbrep tensor-image contact classification (2026-12-13)

A tensor-image curve crossing a repeated factor or the meeting point of two
factors can now report `Repeated`. The contact kind refers to the first
derivative of the original surface equation along the curve. A plane that
meets the closed tensor chart at just one corner can still give a `Simple`
contact at a curve endpoint. A curve remaining at that corner can give
`Contained`, or a closed overlap if only some parameters remain there.
Consumers matching on contact kind should handle these outcomes when
recomputing an intersection.

Hypercurve now accepts retained scalar selectors in the unit interval when
evaluating derivatives of a native line. The first derivative is the directed
endpoint difference and all higher derivatives are zero. Domain validation
also applies to requests for zero derivatives.

## Hyperbrep tensor contacts and represented root recovery (2026-12-13)

A tensor-image overlap with a native cone now includes only the portion on
the cone's nonnegative axial side. A curve crossing the apex can return
one or more closed ranges. An isolated apex visit can return a boundary
contact, and a curve wholly on the opposite nappe returns an empty
intersection. A discontinuous spline knot can require one-sided parameter
ownership that a closed overlap cannot express. In that case clipping can
return `UnsupportedIntersection`.

Exhaustive matches on `GeometryError` need an arm for
`WorkBudget(BudgetExceeded)`. Represented root recovery for tensor
coordinates, plane sections and conic contacts propagates an enclosing
work refusal or cancellation with its original receipt. Callers can
inspect its kind, limit, usage and denied request via the variant or
`Error::source()`. Retry the original geometry in a fresh scope.

Quartic candidate generation now admits a zero root of Ferrari's auxiliary
cubic when it gives a real quadratic factorization. As with other radical
proposals, the consuming operation must still certify that the candidate
equals the selected coordinate.

## Hyperbrep tensor edge domains and elimination errors (2026-12-13)

When constructing a rational Bézier tensor image or validating a rational
graph edge on a bounded patch, the entire retained UV curve must stay in
the closed chart.
An archive with an edge that leaves the patch between its endpoints can now
fail validation on reload. Trim the pcurve and its corresponding edge to the
intended in-chart interval. A control hull may cross the boundary when exact
extrema prove containment. Edge validation on NURBS patches uses the active
knot ranges on each axis.

Exhaustive matches on `GeometryError` need an arm for
`PolynomialResultant(status)`. A denied elimination during tensor-image
coordinate recovery carries `CurveIntersectionResultantStatus::BudgetExhausted`.
The caller can retry under a fresh work budget. Hypercurve box-containment
queries likewise propagate a denied work receipt even if another candidate
could show an escape.

## Hyperbrep boundary incidence and incomplete wire intersections (2026-12-13)

A spatial face cut can return the original geometry error when it cannot
decide vertex coincidence, edge incidence or a required trim bound. Callers
that use an off-boundary result to try another face should preserve these
errors for the caller of the overall operation.

Exhaustive matches on `BuildError` need an arm for
`IncompleteWireIntersection { wires, curves, blocker }`. During face
validation this reports a curve pair whose planar intersection remains
incomplete. The two indices address curves in the assembled validation paths.
The blocker records the promoted spans and the solver’s reason. A certified
contact between distinct wires still produces `IntersectingFaceWires`.
A native wire with a certified interior self-contact on a single piece now
fails with `SelfIntersectingWire`, even if it meets each neighbor only at the
intended endpoint. Existing archives with such a crossing can fail validation
on reload.

## Hyperbrep face cut validation (2026-12-13)

An open face cut must produce two valid outer wires, with every existing
hole contained in exactly one descendant. A closed cut must also leave
valid nesting on both sides of the new loop. A cut that crosses a hole or
the outer wire can now return `TopologyEditError::Validation` even when
its endpoint attachments succeed. Inspect the report for
`SelfIntersectingWire` or `IntersectingFaceWires`. Earlier versions
could publish a model that failed validation on reload. A rejected cut
leaves the original model available for a different trace.

## Hyperbrep partition provenance (2026-12-13)

A key from `ModelBuilder` now resolves through every handle to its published
revision, including the output of an empty face partition and the first
split’s source model. Earlier versions could report `ForeignModel` through
those handles. Edited descendants still require references obtained from
their own model.

For grouped surface traces, `SurfaceCurveFaceSplitRef::chain_member` and
`loop_member` return the piece’s position in the oriented chain or loop and
its canonical edge in the edit that created it. Use the enclosing trace’s
`source_index` to recover the caller’s input position. A later edit can
change the topology occupying the same slot.

## Hyperbrep chordal mesh storage (2026-12-13)

A subdivision policy can request a representable number of vertices whose
coordinates exceed the addressable size of a single array. Handle
`TessellationError::RefinementOverflow` for oversized whole-sphere grids
and trimmed-face subdivisions. Earlier requests could panic or begin
refinement before discovering that the requested mesh could never fit.
An allocator refusal when reserving an addressable output buffer is
reported as `TessellationError::Geometry(GeometryError::Numeric(Problem::Exhausted))`.
A smaller policy can be retried on the same face. The sampling policy
specifies density and does not impose a total memory or time budget.

## Hyperreal structural facts for the reciprocal of zero (2026-12-13)

An unchecked `Computable::zero().inverse()` retains an undefined recipe.
Its `zero_status()` now returns `ZeroKnowledge::Unknown`, and its structural
facts have no sign or magnitude. Earlier versions incorrectly reported a
zero result. Use `zero.inverse_until(min_precision)` on the original
denominator for the typed `Problem::DivideByZero` diagnostic. Sampling the
unchecked recipe still reaches the kernel’s domain failure.

## Hyperreal fixed display on interruption (2026-12-13)

Native `Computable` display and `Real::fixed_decimal` print `[Exhausted]`
when they observe an attached stop flag. This also applies when alternate
`Real` display selects fixed notation. Previously a stopped −π/2 could
print `-0.000` at three places. Clear the flag before retrying. A completed
fixed display can still round a small positive or negative value to zero.

## Hyperreal native scientific display diagnostics (2026-12-13)

The Rust `e` and `E` formatters for `Computable` and `Real` can now emit
`[UnknownZero]` when their magnitude search cannot distinguish zero.
An observed stop or a known nonzero value whose leading bit remains
unresolved produces `[Exhausted]`. A leading exponent or requested
mantissa grid outside the formatter’s native range produces `[OutOfRange]`.
The scientific branch of alternate `Real` display follows the same rules.
Previously a stopped evaluation of pi could print `0.000e0`.

Use `Real::try_scientific` to receive a rounded string or a typed
`Problem`. Exact rational inputs to that API can still be rounded
directly while a numerical refinement signal is set.

## Hyperreal reciprocal magnitude search (2026-12-13)

Recompute externally saved integer samples of a reciprocal if its divisor
was too small for the previous default magnitude search, or if a divisor
wrapper had a stop signal independent of the evaluation. The earlier
sampler could publish zero for a large reciprocal or refuse a representable
sample. Native expression graphs retain the divisor and can be replayed.

The raw integer sampler now uses the active evaluation signal and stops
with a panic if it cannot separate a divisor on the usable grids. A
failed request leaves the parent available for retry. For checked domain
admission use `Computable::inverse_until`, which distinguishes a proved
zero divisor from an unresolved nonzero test.

## Hyperreal product samples at extreme binary grids (2026-12-13)

Recompute stored product, square and three-term weighted-sum samples if
an operand grid or intermediate exponent crossed the signed 32-bit limits
in a previous optimized build. A wrapped fine request could publish zero.
The low-level integer sampler now panics before publishing a result when
a necessary operand grid is finer than `i32::MIN`. Coarse requests can
use a sample at `i32::MAX` with its actual scale. A subsequent ordinary
request remains usable after a failed fine request.

Recompute cached or exported zero samples from products and squares when
an operand had already produced a separated sample above the maximum
signed 32-bit exponent, or when an operand carried a stop flag independent
of the active evaluation. Both cases could previously publish zero for a
nonzero result. Product magnitude probes now retain the wide exponent and
use the same cancellation signal as the operand samples.

A nonzero rational weight whose binary exponent lies outside `i32` now
participates in the three-term sum. Previous builds could silently drop
its contribution. The exact source expression suffices to recompute it.

## Hyperreal binary shifts, sums and reciprocal samples (2026-12-13)

Recompute externally stored integer samples from sums or binary shifts whose
child precision crossed an `i32` boundary in earlier optimized builds.
A required child grid below `i32::MIN` now panics in the low-level sampling
API. A shifted operand requested above `i32::MAX` can still supply a valid
sample by rounding from the coarsest representable grid.

Call `Computable::inverse_until` when accepting an operand of unknown domain.
It reports a proved zero divisor as `Problem::DivideByZero`. Sampling a raw
reciprocal with a proved zero divisor now panics before caching an integer.
Reciprocal grid planning also checks the required divisor precision before
sampling and preserves valid coarse zero samples of nonzero reciprocals.

## Hyperreal series evaluation and extreme precision requests (2026-12-13)

Recompute any stored sine or cosine samples produced by a Taylor recurrence
that reached term order 46,342 or higher on a build with overflow checks
disabled. The former signed 32-bit divisor could wrap and reverse the sign
of a term. The shared trigonometric recurrences now form the divisor in
64 bits. Exact source expressions retain their meaning.

The low-level integer approximation API rejects an unrepresentable series
working grid or tau-to-pi precision with a panic in optimized builds as
well as debug builds. Requesting tau at `i32::MIN` requires a pi grid one
bit finer. Previous optimized builds could publish a coarse sample in the
finest tau cache slot. A failed request now leaves ordinary retries usable.

## Hyperpath rectangular stock and schedule decisions (2026-12-13)

Closed rectangle construction accepts point and segment bounds. A proved
reversal yields `RectangularPocketError::UnorderedBounds`. Handle the new
`PredicateUnresolved` variant when coordinate order is unknown. Support
footprints likewise distinguish an unresolved margin from a negative one.
Both policies require certified comparisons for these exact carriers.

Ring and bead schedulers distinguish unresolved input signs from proved
domain violations. Check `stop` on a successful schedule or link graph
for a certified prefix. When the first placement is unresolved, the pocket
link builder returns `UnknownComparison` and the infill builder returns
`PredicateUnresolved`.

Rectangle intersection still retains closed edge and point contacts.
Subtraction and rest machining now return an empty positive-area cover for
point or segment stock. The rest graph retains the source stock, cutter order
and area receipts, including stages whose active cover is empty.

## Hyperpath finite line/arc contacts and arrangement splits (2026-12-13)

Update exhaustive matches on `LineExplicitArcIntersectionClass`. A single
witness is `Tangent` when the supporting line has a double root and
`OneTransversePoint` when clipping retains one of two simple roots. A point
segment on the selected arc yields `PointOnArc` from either intersection
method. Arranging a point segment still returns `DegenerateSegment` with its
source index. The mixed arrangement event enum also has `OneTransversePoint`.

Read `line_pair_events` and `arc_pair_events` for within-family contacts in
both mixed reports. Cross-family contacts remain in `events` on the line/arc
report and `arc_events` on the mixed Bézier report. Fragment indices and face
walks can change because every incident source now splits at the contact.

Handle indexed undecidable line/line, line/arc and arc/arc decisions when
constructing an arrangement. An unresolved incidence carries its source
index, and an unresolved face area carries its edge index. This also applies
when the caller permits approximate predicates but requests an exact graph.

## Hyperpath arc evidence, local offsets and detours (2026-12-13)

Explicit arc construction under `APPROXIMATE_512` still accepts endpoint
comparisons decided by the permitted terminal. Inspect `start_incidence`,
`end_incidence` and `chord_order` in the arc facts, or use
`has_certified_endpoints()` when an exact sweep is required. Radius admission
requires a certified positive sign for both arc carriers. A qualified sweep
can yield `None` from `certified_sweep_length`, an unresolved offset or an
unknown membership or intersection report. Line/arc and arc-only arrangement
errors now include `UncertifiedArc { arc }` with the input arc’s index.

Same-circle overlap compares closed images. Two proper arcs with both
endpoints in common have equal images when they follow the same portion of
the circle, including opposite traversals. Complementary sweeps report
`EndpointTouch` with both points. An unresolved support comparison reports
`Unknown`.

Local offsets require a certified nonnegative distance. Zero distance
retains an axis-aligned point segment. A positive distance still requires a
direction. Detour builders and placement queries now require certified sign
and obstacle decisions before they can emit an unchanged source or select a
side. For count-derived segment and placement buffers, handle
`MeanderError::BumpCountTooLarge` for unaddressable indices or byte layouts
and `StorageUnavailable { elements, element_bytes }` for a refused reservation.

## Hyperpath unit parameters and certified curve domains (2026-12-13)

Construct a `BezierParameter` with `BezierParameter::new(numerator, denominator)`.
Read the original integer pair with `numerator()` and `denominator()`. Replace
field writes with construction of a new pair and handle `ZeroDenominator` or
`OutOfRange`. The closed interval includes both endpoints. Before this change a
field write or struct literal could bypass validation, leading to a panic on
conversion or certified inverse-length replay outside the span.

Under `APPROXIMATE_512`, PH construction, inverse-length target validation,
PH smoothing tangent checks and rational quadratic weight validation now return
`PredicateUnresolved` when the available evidence cannot certify the required
sign. Handle this separately from proved degeneracy or a proved negative input.

## Unavailable spatial intersection pcurves (2026-12-13)

A surface intersection can retain an exact spatial curve while one or both
operands lack a map into their authored UV charts. Calling
`SurfaceIntersectionPcurve::materialize` on such a mapping now returns
`GeometryError::UnsupportedIntersection` for represented and algebraically
selected endpoint domains alike. Callers matching `UnrepresentableParameter`
for this case should handle the missing mapping explicitly. The spatial
curve remains available for evaluation and further supported operations.

## Spatial curve overlap correspondence (2026-12-13)

Match `CurveCurveIntersection::Overlap(overlap)` in place of the former
`Overlap { first, second }`. Each element of `Components.overlaps` is also
a `CurveCurveOverlap`. Read the increasing spatial bounds with
`first_range()` and `second_range()`. To split the other operand at the same
visit, call `second_parameter(&first)` or its inverse
`first_parameter(&second)`. These methods preserve reversed traversal,
nonlinear reparameterizations and selected parameters. An input outside the
component returns `Ok(None)`. A failed exact decision propagates an error.

Process `Components.points` alongside the overlaps. A self-intersection can
supply an isolated pair of visits even when each parameter lies inside its
operand’s overlap range. The point list omits a pair only when the
correspondence already accounts for it when planar or tensor-source contacts
are lifted into space. Native circular arcs retain their full-turn seam
convention described below.

## Native circular overlap ranges (2026-12-13)

Exhaustive matches on `hypercurve::ArcArcIntersection` must handle
`TwoOverlaps(parts)`. Visit both parts in first-operand order. Each
`ArcArcOverlap` supplies a segment and two directed angular ranges in
the original unit charts. The segments can meet at a full-circle seam or
belong to disconnected portions of two proper arcs. In either case, emit
both ranges when splitting a contour. The second range descends when the
operands traverse in opposite directions.

Two full turns with the same seam return one `Overlap` covering both unit
charts. At a full-turn seam, the same geometric point can carry zero at
departure and one at arrival.

For two proper arcs sharing an interval and a separate endpoint, handle
`ArcArcIntersection::OverlapAndPoint { overlap, point }`. The overlap has
the same directed ranges as an `ArcArcOverlap`. The isolated point carries
its own angular fraction on each operand. Contour intersection emits an
event for each component.

In HyperBRep, `Curve3::intersect_curve` returns
`CurveCurveIntersection::Components` when an interior full-turn seam divides
the shared circle into two parameter intervals. Keep each first-chart range
paired with its matching second-chart range. Both spatial ranges store
increasing angular bounds, including when the curves traverse oppositely.

Spatial contact lists promise first-operand parameter order. When a comparison
cannot decide that order, `Curve3::intersect_curve` now propagates the
comparison error, including when it exchanges the operand charts. Callers can
inspect the predicate stage and refinement need on `GeometryError::PredicateUnresolved`.

## Hyperpack portfolio ranking evidence (2026-12-13)

Supply `undecided_rankings` when constructing a `SheetPortfolioReport2` or
`CuboidPortfolioReport3`. Each entry names the incumbent and challenger from
the evaluated schedule whose used area or volume remained unordered. The
portfolio keeps its incumbent for that comparison. An empty list is
appropriate for a zero budget or a run with no unresolved ranking.
`Complete` describes the evaluated prefix. Each proposal's replay and trace
supply its placement evidence.

## Hyperpack sheet proposal uncertainty (2026-12-13)

Supply `undecided_fit_items` in `SheetHeuristicReport2` literals. It lists
omitted items with an unresolved sheet-size or visited placement test.
`SheetHeuristicTrace2` adds `undecided_candidate_fits`, `undecided_orderings`,
`undecided_score_comparisons`, `undecided_contact_scores` and
`undecided_free_rects`. Use `..Default::default()` for zero-initialized counters.

Shelf ordering with symbolic heights now moves an item only past a certified
smaller predecessor. This can change proposal order and prevents sorting
panics. Side and overlap lengths retain exact expressions when endpoint order
is unresolved. Contact ranking keeps its incumbent when either complete score
is unavailable. Only the contact-point rule requests contact scores. Comparison
charges can change. Replay still describes the emitted subset.

## Hyperpack order search and bin-emptying reports (2026-12-13)

Supply `SearchUncertainty3` in literals for local, tabu, multistart,
reinsertion and bin-emptying reports. `OrderEvaluation3::undecided_fit_items`
identifies omissions affected by unresolved fits in that order. Match
`Undecided` in local, tabu, reinsertion and bin-emptying stop reasons. It is
returned when a full scan accepts no move and the run encountered an unresolved
fit, objective comparison or relocation replay. A configured limit takes
precedence when it interrupts the scan. The counters remain available.

A zero local step budget returns `StepLimit` after initial replay. Unused
neighbor capacity expires at the end of each pass. Tabu search retains a
witnessed improvement even if a neighbor limit prevents committing the step.
An insert move's `to` is the item's final index. Forward insertions can
therefore change historical search results. Seeded shuffle reduces each
64-bit draw modulo the range before converting to a host index, which can
change prior narrower-target seed sequences. Bin emptying accepts only
relocations with a proved feasible aggregate replay. Its initial assignment
retains the original replay status.

## Hyperpack cuboid proposal uncertainty (2026-12-13)

When constructing `CuboidHeuristicReport3` literals, supply
`undecided_fit_items` alongside `rejected`. The new list is the subset of
omitted items for which a visited site had an undecided fit. The trace adds
`undecided_candidate_fits`, `undecided_free_boxes`, `undecided_orderings`
and `undecided_score_comparisons`. Each counts events during the proposal.
Use the attached replay for feasibility of the emitted subset.

Symbolic ordering keys move past a predecessor only on a certified
descending comparison. Inputs with unresolved comparisons can therefore
produce a different deterministic proposal. A proved conflict on a later
axis or pair now settles a candidate whose earlier constraint was undecided.
The `exact_comparisons` trace records charges at instrumented sites. These
charges can change with the number of sites and constraints examined.

## Hyperpack binary snapshot writers (2026-12-13)

Propagate or handle `PackResult<Vec<u8>>` from `snapshot_stock_1d_binary`,
`snapshot_sheet_2d_binary` and `snapshot_packing_3d_binary`. Representable
frames retain their v1 bytes. Field counts or individual field lengths above
`u32::MAX` return `PackError::SnapshotFrameLimit`. Exhaustive error matches
also need arms for `InvalidSnapshot` and `SnapshotScalar`, returned by the
new readers. Both readers preserve the model inputs for explicit replay.

## Hyperpack capacity bounds and solver-model export (2026-12-13)

Propagate or handle `PackResult` from `capacity_bounds_2d`,
`capacity_bounds_3d`, `pair_incompatibilities_2d`, `pair_incompatibilities_3d`,
`export_no_overlap_model_2d`, `export_no_overlap_model_3d` and
`analyze_packing_3d`. Their inventory admission now matches placement replay.
Duplicate IDs, proved nonpositive extents and undecided extent signs have
distinct errors. The existing fallible `height_objective_3d` applies the same
inventory checks even for empty placements. Infeasible and undecided geometric comparisons on admitted
inputs still produce reports.

Each exported `PlacementDomain2` and `PlacementDomain3` now carries the
item’s fixed `size`. Include it in struct literals and use its axis extents
when constructing the pair separation inequalities. Two items can share
identical origin ranges and require different separations.

Placement ordering groups by stable ID and moves repeated-ID records past a
neighbor only when the strict coordinate comparison certifies the move. This
can change the partial order and comparison counts when coordinates are
undecided. The estimated pair count saturates only when the pair count itself
exceeds the target word size.

## Hyperpack model admission and support reports (2026-12-13)

Handle `PackError::UndecidedSign { needed, stage }` when strict sign
classification cannot certify an input dimension, weight, cost, limit or
clearance. The existing sign errors now indicate proved violations. Replay
checks public dimensions and load claims even for unplaced inventory.
Stock, sheet and cuboid replay resolve all placement IDs before containment.

Use `DomainImportReport3::input_facts` for original per-record provenance
and status. Check `SupportEvidence3::area_complete` before consuming
`supported_area` as the total. An incomplete area is a certified lower
bound and can still establish a support threshold. Update exhaustive
matches and struct literals that construct these reports.

Repeated assignments within one bin now produce an infeasible replay
with per-bin and aggregate duplicate accounting. Every placement contributes
to used volume and each used bin contributes its cost once.

## KiCad rectangular outlines and quoted delimiters (2026-12-13)

Board import now accepts a straight-sided `gr_rect` or `fp_rect` on
`Edge.Cuts` with one two-coordinate `start` and one `end`. The four exact
corners form a closed contour. Footprint rectangles follow the placement's
reflection, rotation and translation. Board export writes four line edges.
Match the new `KiCadImportError::DegenerateBoardRectangle` for a zero side
and `UnsupportedRectangleAttribute` for an unrecognized rectangle attribute.
Missing, duplicated or malformed corner fields produce a parse or number error.

KiCad board, schematic, library and rule readers now retain quoted `"("`
and `")"` as atom values. Only unquoted parentheses delimit lists.

## Package publication and module source history (2026-12-13)

Package publication installs a synced file in the digest namespace. A retry
after a writer terminates can publish the same coordinate. An identical
existing object returns `created == false`. Different bytes at that path
still produce `ArtifactDigestCollision` and remain available for inspection.
The store needs same-directory staging and filesystem support for installing
a file without replacing an existing destination. A killed process can leave
a `.package-*` staging file. Readers and subsequent publishers use the digest
path. Directory-entry durability after power loss depends on the filesystem.

`PackageResolutionError::ArtifactIo` now carries `PackageFileError`. Inspect
its `operation` and `path`, or downcast the resolution error's `source()`
to `std::io::Error` for the original kind and OS code.

Use `CheckedProject::source_map_at` with the full design-module instance
path to recover its ordered authoring history. An empty path selects the root.
`CheckedProject::sources` still gives the first history for each reusable
circuit definition. Struct literals now also require `source_overrides`,
which is empty when every occurrence uses its definition's first history.

## Package locks, stored requirements and digest spelling (2026-12-13)

`CircuitPackageStore::load_verified_lock` and `load_verified_circuit_lock`
now check dependencies decoded from each stored artifact against the same
lock used for catalog verification. A missing dependency, incompatible version
or different required source returns `LockedDependencyMismatch` with the
declaring package and dependency names. Refresh catalog metadata from the
published artifact and resolve the roots again when repairing such a lock.

On an unsatisfiable graph, `PackageResolutionError::Unsatisfied` identifies
a conflicting name from the first failed branch in deterministic search
order. That name can be a transitive dependency. Its constraint may depend
on the releases selected along that branch.

Use `PackageDigest::new` to normalize digest fields assembled from text. A
version-2 lock uses its first colon as the separator between algorithm and
value. Construction now rejects an algorithm containing that separator.
Colons in an opaque digest value round-trip. Catalog admission and Serde
serialization reject noncanonical public field literals. The reader continues
to normalize padding, ASCII algorithm case and hexadecimal SHA-256 case.

## Project dielectric diagnostics (2026-12-13)

For project manifest diagnostics, handle `ProjectManifestError::PcbMaterialScalar`
when Hyperreal cannot read a dielectric value. It retains the material handle,
field, original input text and scalar error. `UndecidedPcbMaterial` carries
the strict classifier's refinement need and stage if it cannot establish the
sign. A proved out-of-domain value still returns `InvalidPcbMaterial`.

## Zone stitching work limits and identity replay (2026-12-13)

`PcbLayout::realize_stitching_vias` and `PcbLayout::resolved_vias` now return
`Result<ZoneStitchingReport, ZoneStitchingError>`. Use `?` before inspecting the
report. Match `CandidateLimit { zone, limit }` when another grid center would
exceed that zone's allowance. `WorkDenied` carries the original solver budget
or cancellation receipt. Either error discards the entire traversal, including
vias accepted in earlier zones. The accepted-via cap still returns a report
with `truncated` when another center remains.

Update exhaustive matches on routing, PCB SVG, KiCad, LCEDA and geometry
materialization errors to handle their `Stitching` variant. Pin-access,
phase-tuning and synthesis reports also carry that variant in their issue
lists. Ordinary release reports the denial through the materialization error.

Add `maximum_candidates: None` to Rust literals of
`CopperZoneStitchingPolicy` to retain the prior grid allowance. Historical
native JSON that omits this field has the same behavior. `Some(n)` permits up
to `n` centers per zone per call, including rejected centers. Zero permits an
empty grid. LCEDA Pro exports a configured allowance as `maximumCandidates`
in the zone's stitching metadata. Work within one center, including a board
clearance query, remains subject to the underlying predicates' resource rules.

Native interchange now rejects an empty string wherever it decodes one of
the circuit identity newtypes, including object keys. Repair such names and
their references before loading the document. Whitespace, case and Unicode
remain part of each name. Event and random-draw sequence IDs retain their
unsigned integer format.

## Zone stitching admission and failure reports (2026-12-13)

Use `ZoneStitchingEvidence::is_complete()` to check a zone and
`ZoneStitchingReport::is_complete()` to check the whole realization.
A malformed zone, missing copper layer, invalid or undecided policy, or
failed board construction can stop a grid before it examines any centers.
The optional `stop` field records that condition or an undecided grid extent.
Current rejection counts refer to centers actually examined. Existing serialized
evidence without the field remains readable. Add `stop: None` to existing
Rust literals that describe a grid which started successfully.

Inspect `first_board_failure` on the live report for the original construction
cause or the first failed board query. Candidate diagnostics identify the
zone, row and column. A partial report can contain accepted vias. The grid's
maximum-via count bounds accepted output.

For segment and rectangular board-clearance queries, inspect the returned
`Classification::Uncertain(reason)`. An incomplete intersection report now
supplies the first span-pair reason. Errors raised while constructing the
report still carry the original curve error.

## Board boundary queries and construction receipts (2026-12-13)

Use `BoardOutline::boundary_geometry_outcome` when the caller needs the
predicate certainty of construction. Materialization retains that receipt.
Board geometry, placement, routing and materialization diagnostics now carry
the originating curve or arithmetic error where one exists.

Handle the result of `BoardBoundaryGeometry::exterior_bounds()`. A round
inset may produce several components or an empty substrate. Its bounds enclose
all surviving components. An empty result remains queryable and its bounds
return `BoardBoundaryGeometryError::EmptyBounds`. Supply nonnegative radii
and inset distances, distinct segment endpoints, and strictly increasing
rectangle coordinates on each axis. Invalid queries can now return a domain
error even when their first point lies outside the board.

## Panel placement and assembly CSV replay (2026-12-13)

Regenerate assembly and test-access artifacts for rotated or mirrored panel
children. The assembly angle in native board axes is the child's quarter-turn
angle plus the component angle for an unreflected child, and their difference
for a reflected child. Reflection swaps the physical mounting or probe face.
The centroid field is the placed footprint origin. Supply board-local input
coordinates in the placement's length unit. Panel and child name
segments in qualified output IDs now escape literal `%` as `%25` and `/` as
`%2F`. The trailing component or access name retains its original text.

Placement CSV now emits signed improper fractions such as `-9/4`. The reader
also accepts the historical mixed spelling `-2 1/4`. An ordinary BOM
references cell still contains space-separated designators. When any
designator in the group contains whitespace, the decoded cell starts with a
literal tab followed by `json:` and a JSON array of the complete names.
External readers should check for this prefix after decoding CSV quoting.
Handle `AssemblyRoundTripIssue::UndecidedPlacement` when strict comparison
of a parsed coordinate or angle needs further refinement. Its designator,
field, stage and refinement need identify the blocked decision.

## Panel substrate checks and diagnostics (2026-12-13)

Panel validation now measures the placed, filled linear outlines, including
cutouts. A child may touch the panel perimeter. Children must have disjoint
interiors and a Euclidean gap at least as large as `minimum_web`, including
when their nearest points are corners. Reviews of concave boards, nested
boards or diagonal spacing can therefore produce different findings. A curved
exterior or cutout returns `CurvedOutlineRequiresCertifiedGeometry`. Linear
panel SVGs include the cutouts and project fractional coordinates to decimal
numbers. Regenerate drawings through the release writer.

Match `SemanticInterchangeError::InvalidPanel { issues }` to inspect all
findings. Its `source()` exposes the first one. Handle
`ManufacturingReleaseError::Panel` for failures during assembly expansion,
test-access expansion or drawing output. `PanelIssue::InvalidFrame` carries
the coordinate error. Exhaustive matches on `PanelIssue` also need the new
boundary, geometry, empty-substrate, work-denial and drawing cases. Direct
child lookup and panel output expansion require unambiguous instance names.

## Manufacturing frame admission and release diagnostics (2026-12-13)

Construct `RigidTransform2` with `new` or `default`. Read the rotation with
`quarter_turns()`. Code using struct literals or assigning the former public
`quarter_turns` field must construct a validated transform. Each of the four
cardinal rotations serializes to its original integer value, 0 through 3.
Native decoding rejects other counts before the transform can be applied.

`ManufacturingReleaseBundle::from_report` and evidence replay now require a
source PCB. A circuit-only source returns `ReleaseError::MissingPcb` inside
`ManufacturingReleaseError::Release`. Replay also validates the release
coordinate frame.

Exhaustive matches on `ManufacturingReleaseError` must handle `Filesystem`,
`Zip`, `SemanticDocument`, `FabricationManifest` and `CoordinateFrame`. These
variants expose the original error through `source()`. The filesystem
variant retains the operation and path. The ZIP variant retains the codec
error and the affected entry or container operation. The `ManifestJson`
payload is now a `serde_json::Error`, preserving the parser category, line
and column.

## Manufacturing release catalog order (2026-12-13)

Catalog decoding and bundle verification now require artifact paths in strictly
increasing lexical order. Construct catalogs with `ArtifactCatalog::new` to
sort descriptors and reject duplicates. Call `validate` after editing the
public list. Exhaustive matches on `ArtifactCatalogError` must handle
`OutOfOrderPath`. Catalogs produced by the constructor retain their bytes.
`ManufacturingReleaseError::source` exposes the underlying release or catalog
error. Materialization and fabrication failures retain their typed causes at
the next step in the chain.

## Dense solver work denial and electrothermal resistance (2026-12-13)

Callers matching `BareissError`, `DenseResidualReplayError`,
`SimplexProjectionError`, or `CircuitError` exhaustively must handle
`WorkDenied`. Its receipt identifies the active resource limit or cancellation.
This applies even to an empty valid system in a denied scope. The empty
determinant is still one in a fresh scope. GJK propagates a failed closest-point
projection through `PhysicsError::SimplexProjection`.

Electrothermal replay now returns `CircuitError::IndeterminateResistance` if
the strict predicate cannot decide the sign of the reference or adjusted
resistance. Handle this separately from a certified negative resistance.

## HyperBREP retained-point coincidence (2026-12-12)

`GeometricPoint3::coincides_with` now returns the original invalid-input
or resource error from a shared-parameter comparison, a tensor projection,
or a coordinate comparison. Previously a later projection could replace its
diagnostic or prepare additional curve data after work had been denied.
Callers inspecting the failed operation may now see the original classification.
A retry with sufficient work can reuse the same point and selector.

Rotation construction likewise preserves a resource failure while checking
whether the origin is off the axis, including after an undecided normal sign.

## HyperBREP spatial inverse comparisons (2026-12-12)

Retry previously undecided native Bézier point queries when another coordinate
plane can establish the complete preimage. A candidate from that plane must
still pass the spatial incidence check at the same parameter. For a native
NURBS, any certified control difference allows the inverse to proceed to
its Bézier spans.

Queries on native lines can now exclude a retained point using a second
normal residual, or exclude an affine correspondence using the displacement
between supports when their direction comparison is undecided.
Inverse-locus membership now propagates an invalid comparison or resource
failure even when a later candidate could match.

## HyperBREP line and conic inverse parameters (2026-12-12)

`Curve3::parameters_of` now preserves small exact displacements in circle
and ellipse parameters when the quadrant is unresolved. Earlier versions
could return exactly a quarter turn for a point slightly to one side of the
axis. Recompute affected inverse results from the original spatial geometry.

For a represented point on a finite line, an unresolved direction coordinate
can be followed by a certified nonzero coordinate that supplies the parameter.
A certified mismatch on another axis is enough to exclude the point. If
incidence still depends on an unresolved comparison, the query reports it.

## HyperBREP strict callbacks (2026-12-12)

`OperationContext::evaluate` keeps Hypercurve principal queries strict for the
whole synchronous callback. Previously, a nested provisional query could
consume the terminal approximation and panic on return to HyperBREP. A
nested preview could also accept an endpoint using its display tolerance.
Both paths now return the curve query's ordinary strict result, including
its blocker when the parameter cannot be ordered. The caller's policy and
preview settings are restored on return and unwinding.

Run intentional display previews outside the authoritative BREP callback.
Other exact consumers can require the same nesting behavior with
`hypercurve::with_strict_topology`. Hypercurve's `evaluate_under` still
observes nested policy changes when used outside a required strict scope.

## Hyperlimit witnessed support bounds (2026-12-12)

Use `WitnessedSupportDop3::build(points, axes, expansion, policy)`. Pass
`None` for zero margin or `Some(report)` for explicit metadata. Replace
`validate_against_points` with `replay(points, policy)`,
`SupportDopExpansionReport::validate` with `replay(policy)`, and
`refresh_for_changed_vertices` with `refresh(points, changed, policy)`.
Match the enclosing `PredicateOutcome` for the certainty of a decision or
the refinement need of an unresolved comparison. The inner `Result` carries
the constructed value, refresh counters or a specific validation error.
Keep the build or refresh receipt when a later step uses its witness choices.
A stricter replay can independently establish the current bounds.

Use `WitnessedSupportDop3::build` with `None` for zero expansion.
An unresolved slab order gives `PredicateOutcome::Unknown` with its
refinement need and stage. A failed refresh restores the
previous slabs on failure, even if an earlier axis was already rebuilt.

## Hyperlimit support-DOP box and plane replay (2026-12-12)

Use `report.replay(None, policy)` to check the retained evidence. Pass
`Some((&dop, &min, &max))` for a box or `Some((&dop, &plane))` for a plane to
also compare against a freshly classified source report. Both a successful check
and a specific mismatch carry a predicate receipt. Match `PredicateOutcome::Unknown`
for a comparison that needs further refinement. Keep the original classification
outcome when its certainty matters to the next operation.

## Hyperlimit halfspace report replay (2026-12-12)

`HalfspaceFeasibilityReport::validate_against_planes` now searches the supplied
system when an infeasible report has no Farkas certificate. Keep the certificate
when available to avoid repeating active-set enumeration. Feasible reports must
have a witness satisfying every inequality and every listed active equality.
Use distinct in-range active indices and keep contradiction data on infeasible
reports only.

Inspect the returned `PredicateOutcome<bool>` when using a Farkas replay.
An unresolved child decision yields `Unknown`, and a decision that consumes
the approximate terminal carries `Certainty::Approximate`. Request `STRICT`
when the caller needs a certified validation.

## Hypermesh geometric face index storage (2026-12-12)

`TriangleMesh::has_unique_nondegenerate_triangles` and
`TriangleMesh::is_closed_manifold_geometry` now return
`HypermeshError::ReservationFailed` with the operation
`geometric mesh face index` when the allocator refuses growth of the
duplicate-face table. Previously the infallible insertion could abort the
process. The modeling layer reports `ResourceUnavailable` and preserves the
allocator error as a source. Callers can retry either query on the same mesh.

## Hypermesh source predicate query storage (2026-12-12)

Polygon soup preparation now reports `HypermeshError::ReservationFailed`
if the allocator refuses an addressable table of rational point filters or
their sparse source indices. The modeling error category is
`ResourceUnavailable` and its cause chain retains the native
`TryReserveError`. Callers can retry with the original mesh. An
unrepresentable count still reports `CapacityOverflow`.

## Hypermesh box face recognition (2026-12-12)

`TriangleMesh::axis_aligned_box_bounds` now requires the two triangles
on each face to tile the rectangle along either diagonal. Two outward
triangles can cover all four corners while overlapping and leaving a gap.
Such a mesh returns `None` from box recognition. Subsequent closed-surface
validation reports its open edges, including after the recognition query.

## Hypermesh homogeneous point failures (2026-12-12)

Callers matching `HypermeshError` exhaustively must handle
`InvalidHomogeneousPoint` for the certified all-zero tuple and
`ProjectiveScalar(source)` for an arithmetic failure during affine
conversion. The modeling API exposes the latter's native scalar cause.
`PointAtInfinity` now requires a certified zero weight and a proved
nonzero spatial component. A weight classified as zero only by the 512-bit
terminal returns `PredicateUndecided`. At a certified zero weight the same
error applies when the direction and the null tuple both remain unproved.
This applies to mesh transforms, polygon queries and affine vertex
reconstruction. A triangle with opposite nonzero vertex weights still
reports `UnboundedProjectiveTriangle`.

## Hypersdf native piecewise gradients (2026-12-12)

Box, rounded-box, cylinder and capsule queries previously returned an
unsupported differential at every point. Use the point report to distinguish
a certified vector, including zero, from a missing derivative. Use the normal
report for a nonzero direction. Capsule facts now report `ExactSymbolic`
because the squared segment distance has a continuous derivative across its
cap joins. The other three families retain `PiecewiseExact`. A normal at a
nonlinear contour endpoint still requires separate proof of edge-root
uniqueness before it can contribute a complete Hermite row.

## STEP missing-reference locations (2026-12-12)

When reporting `ErrorKind::MissingEntity(id)`, STEP import now locates the
reference it actually consumed. Use `Error.entity` for the referring instance
and `Error.offset` for the byte position of its `#`. A direct numeric query for
an absent representation or context returns `None` and byte zero. The missing
target ID is available in the variant in both cases.

## STEP export checks stored rational widths (2026-12-12)

Faceted and advanced STEP export now apply `WriteLimits::number_bits` to
the stored numerator and denominator before reducing a rational. An exact
intersection coordinate equal to 3 can retain a 98-bit component. A 97-bit
allowance now returns `WriteResource::NumberBits` even if a previous caller
has already read the reduced value. The error reports the observed width
so callers can choose whether to retry. At 98 bits the regression fixture
exports the same STEP bytes as an integer scale of 3.

## Torus point derivatives and STEP error sources (2026-12-11)

Hypersdf now classifies the torus polynomial gradient as `ExactSymbolic`.
Callers can obtain its unnormalized world-space derivative after strict
radius admission, including a zero vector on the center circle of a
zero-radius tube. Use the normal report to decide whether a direction exists.

Generic Rust error handlers can now walk the native cause of a Part 21
numeric error, a STEP import failure wrapping syntax, numeric, geometry,
build or validation errors, or a STEP export failure wrapping numeric or
geometry errors. The existing typed fields retain their source locations.

## Hypersdf derivatives in world coordinates (2026-12-11)

`Sdf::gradient_point` and its batch form now apply the chain rule to affine
fields, sine, cosine, strictly positive square roots and tangent away from
its poles. For a world-to-child map with linear part B, the world gradient
is the transpose of B times the child gradient at the mapped point. A
certified nonzero result also supplies an unnormalized normal direction.

Code matching `SdfGradientStatus` should expect affine maps, sine and cosine
to preserve the child's structural class. Use the point report's evidence
and optional vector to determine whether differentiation succeeded there.
When native scalar construction reports an unresolved zero or exhausted
search, point classifications and derivatives now request real refinement.
Scalar evaluation continues to expose the original native cause.
For example, the chain rule can still decline at an unresolved child branch.
Dual contour reports for affine images of recognized linear fields can now
carry unique edge roots and corresponding exact Hermite data.

## Qualified Surface Nets edge crossings (2026-12-11)

Both native Surface Nets entry points and their SDF modeling consumers now
check the raw affine zero against the closed edge when either endpoint sign
used an approximate terminal. A certified interior or endpoint parameter
retains its original scalar value and the approximate sampling receipt.
Certified opposite memberships already bound the parameter.

Exhaustive matches on `SurfaceNetsError` must handle `CrossingOutsideEdge`.
It carries the cell and both sample indices when the parameter is provably
exterior. If containment is undecided, extraction returns
`PredicateUndecided` at the stage `closed edge parameter`. A construction
that previously published a vertex on the strength of a terminal sign alone
can now report either error. Division failures still carry the scalar cause.

## Sampled grid orientation and extraction failures (2026-12-11)

Native Surface Nets and SDF sampling with descending bounds now reverse
triangle winding for an orientation-reversing grid placement. Source sample
order, position rows, quad diagonals and face order are preserved. A
singular placement retains the grid traversal for nondegenerate faces.
An unresolved orientation under the selected policy is reported before
publishing faces. A faceless result needs no orientation decision.

Exhaustive matches on `SurfaceNetsError` must handle `EdgeInterpolation`
and `BufferStorage`. A failed crossing division carries the lower cell
corner, endpoint sample indices and original scalar problem. The modeling
layer classifies it by that problem. A grid or extraction table refusal
carries its native mesh storage diagnostic and allocator cause when
available. `VertexConstructionFailed` still describes a failed cell mean.

## Transverse section interpolation and storage (2026-12-11)

Exhaustive matches on `HypermeshError` must handle `SectionEdgeScalar`.
It identifies the source position indices and exposes the underlying
`hyperreal::Problem` through `Error::source`. The modeling layer applies
the scalar problem's usual category. A vertex sign that remains unknown
under the selected policy still produces `PredicateUndecided`.

When a common height translation obscures a transverse edge's denominator,
the slice can use the previously classified opposite heights to construct
the parameter relative to the plane. Endpoint order and affine parameter
direction remain tied to the source indices. Refusal of a section table
reservation yields a native storage error before publication. Retrying
with the original mesh and height is supported.

## Mesh point storage and branched horizontal sections (2026-12-11)

A refused addressable allocation during point interning now yields
`HypermeshError::ReservationFailed` with operation `point interning` and
the original allocator error. Geometric position canonicalization and
directed edge counting also report refused table reservations. At the
modeling boundary these errors have kind `ResourceUnavailable`. Continue
to handle `CapacityOverflow` for unaddressable counts or layouts.
A failed point insertion leaves the retained rows available for retry.

A horizontal section with an open branch attached to a directed cycle
can now return both a filled limit and a wire where it previously returned
only wires. The wire follows the remaining directed segments. Callers
that consume mixed-dimensional sections should inspect both outputs.

## Polygon-soup storage (2026-12-11)

When the combined face count or its inline byte size exceeds the platform
limit, `polygon_soup` and its Boolean consumer return
`HypermeshError::CapacityOverflow` for `source polygons`. An addressable
reservation refused for the face table, either operand-fact table, source
vertex marks or a polygon winding vector now yields `ReservationFailed`
with its operation and allocator cause. The modeling layer classifies
these outcomes as `ResourceExhausted` and `ResourceUnavailable`,
respectively. A caller may retry with the same inputs.

## GPU output buffer storage (2026-12-11)

Exhaustive matches on `hypermesh::GpuMeshError` must handle
`BufferStorage(HypermeshError)`. A required exact or projected output
table now reports an unaddressable layout as `CapacityOverflow` or an
addressable allocation refusal as `ReservationFailed`, with the table name
and original collection error. The modeling error categories are
`ResourceExhausted` and `ResourceUnavailable`, respectively.

The automatic triangle builder uses the iterator’s lower size hint.
Explicit triangle capacities remain advisory. The returned buffers contain
exactly the yielded corners and their sequential indices.

## Boolean cell storage (2026-12-11)

Boolean cell assembly now returns `HypermeshError::ReservationFailed` with
the operation `surface cell side nodes` when allocation of its parent table
is refused. Callers can retry with the same inputs. A count outside the
compact range or an unrepresentable allocation layout returns
`CapacityOverflow`. Final cell labeling reuses that table.

## Boolean output and retained support storage (2026-12-11)

A valid-size reservation refused during Boolean truth evaluation, boundary
certification or output assembly now retains its operation label and
`TryReserveError` in `HypermeshError::ReservationFailed`. The same applies to
the working tables for retained plane classes, crease partners, and bounded
batch-to-mesh conversion. Through csgrs this has category
`ValidationErrorKind::ResourceUnavailable`. Proven count and byte-layout
overflows still return `CapacityOverflow`.

The Boolean returns a batch after all requested roots finish. A caller can
retry it on the same mesh views. `into_triangle_meshes` takes ownership of
the batch, so retrying that conversion requires a retained clone or a fresh
batch. The new diagnostics cover these working tables. Nested scalar
allocations, planar reduction and final shared-buffer allocation have their
own resource behavior.

## Polygon and overlay storage failures (2026-12-11)

Callers of `clip_polygon`, `ConvexPolygon::vertices`, and Boolean operations
that consume coplanar overlays can receive `HypermeshError::ReservationFailed`
when a checked working table cannot grow. Its operation label identifies the
table and its error source retains the standard library's `TryReserveError`.
Through csgrs this is `ValidationErrorKind::ResourceUnavailable`. A proven
count, byte-layout or compact identity-index overflow remains `CapacityOverflow`.

A caller can retry with the same input geometry after a transient refusal.
The fallible reservations cover classification, emitted edge and winding rows,
affine vertices, overlay identity and output tables, and arrangement point
and identity reservations, including source-edge contact scheduling.
Other allocations, including scalar internals and
one-sided polygon cloning, have separate behavior.

## Hypermesh straight-through polygon corners (2026-12-11)

An ordered convex quad may have one authored point between two other
corners on a straight side. `convex_quad` keeps all four positions and
edge indices even when the first three input points lie on that side.
`vertex(i)` returns the selected endpoint at homogeneous weight one when
its adjacent planes alone cannot locate it. Its surviving images retain
that selection through reversal, clipping and clipping to a box. Other
corners keep the existing signed-cofactor representation.

Collapsed triangles and quads now return `InvalidPolygon` with reason
`PolygonInputError::Degenerate` and the accumulated certainty. Exhaustive
matches on the reason need the new variant. Backtracking can also violate
the convex winding check. A fallible `vertex_point` request outside the
cycle returns `VertexIndexOutOfBounds`, including for an empty polygon.
The raw `vertex` accessor still requires an in-range edge index.

## Hypermesh authored quadrilateral validation (2026-12-11)

Supply four coplanar corners in convex cyclic order to `convex_quad`. The
constructor checks the fourth corner against the plane of the first three.
It rejects a reflex or crossed traversal when a turn contradicts that
orientation. The returned `HypermeshError::InvalidPolygon` carries a
`hypermesh::error::PolygonInputError` reason and the accumulated certainty.
Exhaustive matches on the native error enum need an arm for the new variant.

Earlier versions could retain one fourth vertex while returning a different
one from the plane intersection, or flip an individual edge plane to accept
an inconsistent traversal. Split a nonplanar or concave face into its
intended planar pieces before construction. An unresolved required sign
returns a predicate error under strict policy. The approximate policy can
accept a terminal incidence, which qualifies the construction receipt.

For plane-based corner reconstruction, supply corners with nonzero turns.
A redundant straight-through corner can have two coincident edge supports.
The current constructor can retain that authored position even though the
three-plane formula cannot reconstruct it.

## Hypermesh finite polygon point queries (2026-12-11)

Callers can pass either sign of homogeneous scale to
`ConvexPolygon::contains_point` and `contains_point_strictly`. Both now
return the same membership for equivalent finite representatives. The closed
query includes edges and vertices. The strict query tests the relative
interior. An empty polygon returns false for every finite point.

The queries decide the weight before inspecting the polygon. A weight
classified as zero, including the all-zero tuple, returns
`HypermeshError::PointAtInfinity`. A required sign that the policy cannot
decide returns a predicate error. Successful outcomes carry the qualification
of the decisions consumed. Callers using `classify_projective_point` directly
still receive the sign of the homogeneous plane expression, which reverses
under negative rescaling. The [12 December migration](#hypermesh-homogeneous-point-failures-2026-12-12)
updates the zero-weight error categories.

## Hypermesh reversed polygon edges and coplanar contacts (2026-12-11)

For an authored polygon with reversed traversal, `inverted().edge_planes()[i]`
now supports the segment from reversed vertex i to its successor. The
projective vertex returned by `vertex(i)` is that segment’s endpoint.
Code that compensated for the old cyclic shift should use the same index for
the edge plane and its source identity.

Coplanar Booleans propagate a retained corner to neighboring source triangles
when a clip touches that corner or shares a boundary interval. A neighboring
triangle can therefore gain a subdivision point even when the clipped face
keeps its original shape.

## Hypermesh box query inputs (2026-12-11)

Supply componentwise ordered minima and maxima to polygon hierarchy queries,
box overlap, polygon clipping, point containment and longest-axis selection.
Equal coordinates are valid. These operations check the supplied endpoints
even for empty or disjoint geometry. Constructors and coordinate replacement
methods still store the supplied values directly.

Handle `HypermeshError::InvertedBounds { axis, certainty }` in exhaustive
matches. The axis is zero-based and the certainty covers the endpoint
decisions consumed before rejection. The modeling category is `InvalidInput`.
An unresolved required ordering gives `PredicateUndecided`. Successful
queries include the ordering decisions in their certainty receipt.

## Hypermesh polygon bounds and clipped corners (2026-12-11)

Editing `ConvexPolygon::approx_bounds` no longer changes which polygons
a hierarchy reports. To change the geometry, construct a polygon with the
new boundary. A split clears the old box on both fragments. Clipping through
an existing corner emits that corner once on each piece that contains it.

Use `ExactBvh::certainty()` when reading `primitives()` directly. Public
box and pair queries carry the certainty of the bounds they use. Strict
queries on qualified hierarchies can scan the primitives and test overlap
from vertices. An unresolved required comparison remains a predicate error.
`ApproxBounds::for_points` and hierarchy construction on a polygon with
an empty boundary return `HypermeshError::EmptyInput`. Building a hierarchy
over an empty slice of polygons still succeeds.

## Hypermesh point hierarchy queries (2026-12-11)

Pass `bvh.points()` to query the immutable coordinates retained by
`ExactPointBvh::build`. Existing callers can still supply an equal-length
slice. If the coordinates have changed, queries classify the supplied points
individually. Reusing qualified extrema carries the build certainty into the
query outcome. A strict query on such a hierarchy classifies the supplied
points directly and can report an undecided predicate.

## Hypermesh working-buffer reservations (2026-12-11)

When handling mesh concatenation, surface compaction, Minkowski sums and
projected face triangulation, match `ReservationFailed { operation, source }`
for a refused vector with a representable requested length and inline byte
size. The modeling category is `ResourceUnavailable`. Count and byte-size
overflow still report `CapacityOverflow`, and an exceeded Minkowski option
still reports `ResourceLimitExceeded`. A later retry can reuse the inputs.

## Collinear point fact storage (2026-12-11)

Handle `hypertri::Error::CollinearLineCountOverflow` when a new line of
three or more distinct indices would exceed the 32-bit line count. Adding
the last representable record succeeds. A refused line leaves the previously
accepted memberships usable. Hypermesh reports its existing `CapacityOverflow`
for the count limit. The modeling category is `ResourceExhausted`.

Handle `ReservationFailed { operation, source }` in exhaustive matches on
the Hypertri and Hypermesh errors. Appending memberships, building the
triangulation index and reserving Hypermesh's face collinearity tables can
return this error. The operation identifies the failed step and `source()`
exposes the original `TryReserveError`. The modeling category is
`ResourceUnavailable` and the C binding status is 11. An absent point
index still violates the triangulation input contract.

## Earcut diagnostics and checked simple rings (2026-12-11)

The six cumulative ear-test and containment fields in `EarcutDiagnostics`
now use `u64` on every target. Callers storing them in `usize` must use a
checked conversion. Serde field names are unchanged. Exhaustive matches on
`hypertri::Error` must handle `EarcutCounterOverflow` when a count would
exceed `u64::MAX`. The modeling error category is `ResourceExhausted`.

Both checked simple-ring operations now verify triangle orientation and
directed incidence after clipping. A folded or inconsistently oriented
triangulation fails with `NoEarFound`. The winding checks use the caller's
predicate policy and contribute to the returned certainty.

## Planar line construction and triangulation errors (2026-12-11)

Use Hyperlimit's `intersect_supporting_lines2` to retain the policy receipt
when constructing a unique supporting-line intersection. A decided `None`
records a zero direction determinant under that policy. `Unknown` retains
the outstanding refinement and scalar construction errors retain their
`Problem`. The two existing optional-point constructors still project this
result to `Option<Point2>`.

Exhaustive matches on Hypertri errors now need an `Error::Scalar(problem)`
arm. Hypermesh exposes `HypermeshError::TriangulationScalar(problem)` for
that failure from a triangulation. Both errors expose the original problem
through `source()`. The modeling boundary assigns its usual scalar category.

## Voxelis sampling names and chunk coordinates (2026-12-11)

Use `sample_triangle_cube_overlap` for the legacy voxel occupancy decision.
It can accept a box that crosses the triangle’s supporting plane beyond the
triangle’s edges. Use `triangle_contains_projection` and
`quad_contains_projection` for membership of projected points. Off-plane
points can pass both queries.

`Voxelizer::new` measures dense dimensions in chunks. Each extent includes
the chunk containing the uppermost vertex. The chunk edge must be finite
and positive. `simple_voxelize` places referenced vertices relative to the
OBJ minimum using the same physical cell size as the surface sampler. A
vertex on an interface belongs to the higher cell. For surface sampling, a
triangle on a shared face can occupy cells in both adjacent nonnegative
chunks. These placement corrections can change chunk counts, cell addresses
and exported VTM files. Sparse chunk keys must fit in nonnegative `i32`.
The corresponding global finest-cell address can be wider. Vertex-only
sampling validates all referenced addresses before writing any of them.

`Obj::parse` now accepts a borrowed `Path` directly.

`ByteSize` displays powers of 1024 with KiB, MiB and GiB unit labels.

## Voxelis pool layout and index lifetimes (2026-12-11)

Both memory pools require an issued, occupied index for access and
deallocation. Invalid indices panic before any value is borrowed or retired.
Pass `PoolAllocatorLite::allocate` a vacant index from the same pool for
explicit reuse. A stale numeric index identifies the current occupant once
reallocated. Code using unissued slots as preinitialized storage must now
allocate those slots with their intended values.

`PoolAllocator::block_size()` now includes trailing padding needed for the
free-list link. For a nine-byte value on a target with eight-byte words, the
stride is 16 bytes. Use the reported stride when budgeting capacity. The
optional `stats()` method reports reserved payload bytes, occupied slots
and issued slots available for reuse. The vacancy bitmap uses additional
storage. Zero-sized lightweight slots require zero payload bytes.

## Voxelis interner slots and imported references (2026-12-11)

`VoxInterner::is_valid_block_id` checks whether the index is occupied in
this store at the given generation. It accepts the empty sentinel and
pending imported slots. Unissued, recycled and out-of-range indices return
false. Callers must still use the issuing store and preserve the handle's
kind and octant masks. Generation numbers eventually wrap.

The low-level indexed importer requires its requested index to be the next
available slot at generation zero. A mismatch leaves the allocator ready
for retry. Complete each branch reservation once with matching child masks,
valid child slots and a caller-verified aggregate and acyclic graph. A group
of child retains that encounters a saturated count leaves all original
counts intact. The model reader uses the same edge accounting and validates
the complete VTM graph.

A fresh construction branch now carries the application's default material.
The canonical and indexed leaf paths reject that empty material in every
build profile. Releasing an unowned slot panics before its count can wrap.
A balanced explicit reference to the permanent empty branch leaves it in
the table. Memory statistics include the sentinel in peak occupancy and
count raw reservations separately from registered patterns. Raw imports
do not contribute canonical cache hits or misses.

## Voxelis chunk ownership and VTM replay (2026-12-11)

Use `VoxModel::read_payload` to merge a complete VTM payload into an existing
model. It returns an I/O result. Incoming chunk positions replace their old
roots and unrelated chunks keep theirs. The existing `deserialize` and file
import functions still panic on failure. The reader checks child references,
depth, octant occupancy, stored material averages and unique chunk positions
before installing roots. It rejects trailing payload bytes. A full node pool
or saturated reference count leaves existing chunk roots available for retry.

Snapshots include only patterns reachable from the model's chunks. The
writer orders chunks by their stored positions and panics before appending
if two placements coincide. Valid older snapshots with unused patterns still
load. Pattern numbers depend on live slot order, so compare replayed geometry
when testing equivalence across independently allocated stores.

Local model dimensions are exclusive. Adding or replaying a nonnegative
chunk expands them to include that site when its upper corner fits in
`i32`. Negative sites and coordinates equal to `i32::MAX` can still be
stored by signed key. Dense constructors and resize reject negative axes
and unrepresentable capacity.

Release any guard on the model's shared interner before calling
`VoxModel::clear` or `resize`. Both now release the model's root references.
For the vector-backed `VoxWorld`, call `release_chunks` with the owning
interner before resizing or discarding a populated vector. If chunks use
different stores, clear each with its own store first. Store-free `clear`
and `resize` panic when a populated chunk would lose its root.

## Voxelis VTM integers and triangle input (2026-12-11)

VTM pattern identifiers must fit in 32 bits. The native integer helper
uses the host word width. A decoder returns `None` for an overflowing
terminal group or a continuation on the last available group. It consumes
that group and leaves subsequent bytes unread. Writers preserve the wire
encoding of valid values. The file exporter checks the 255-byte UTF-8 name
and stored payload length before opening the destination. File exporters
now surface errors flushing their last buffered bytes.

`Obj::read` accepts a buffered source and returns an I/O result. The
existing `Obj::parse` path entry point panics on errors. Triangle faces
must resolve to three position indices. Relative negative indices now
resolve to positive one-based positions, and a polygon with extra corners
is rejected. Blank lines and comments are accepted. Empty vertex input
has zero size and inverted bounds. Vertex positions and their extent must
fit in finite binary64 values.

Pass `vtm-voxelize` a depth from 0 through 6 and a positive finite chunk
edge length in meters. Larger decimal depths used to wrap when narrowed
to a byte. The tool's 16 GiB interner budget requires an address width
that can represent it. The `vtm-export` binary enables VTM I/O in its
dependency even with default features disabled.

## Voxelis addressing, bounds and surface extraction (2026-12-11)

Child-index macros evaluate each coordinate and depth expression once.
Call them only when a child level exists and its coordinate bit fits in a
native word. Terminal and reversed levels and oversized shifts panic in
optimized builds too. Morton paths still interleave the low ten bits per axis.

An inverted axis of a Voxelis `Aabb2d` describes an empty box. It cannot
intersect another box or enlarge a valid hull. Zero-width intervals still
include their endpoints. A hull operation propagates the first NaN-bearing
operand, so invalid bounds remain visible to the caller.

Place each occupancy tile entirely within the 64-cell grid or exterior
face. A misplaced tile now panics before writing. Six occupied neighbors
suppress the outside faces while preserving walls around internal voids.
Meshes with these cavities gain the missing triangles. An appended quad
must fit all four vertex indices in `u32`.

## Voxelis batched edits and sphere fixtures (2026-12-11)

Create batches at the destination tree's depth. Out-of-frame local writes
and mismatched batch depths panic before recording or applying an edit.
A batch applies its uniform fill first and then the last patch at each site,
including clears. Reapplying a batch with the same result returns `false`.
Direct and batched edits both record a split leaf as a branch child. Packed
root identifiers for affected edits can therefore differ from older runs.

Use nonnegative radii for the integer lattice sphere fixture. Radius zero
selects the center if it is in frame. Squared distances now cover the full
signed 32-bit coordinate and radius domain for admitted radii.
`utils::shapes` and the numeric tree benchmark require
`numeric_voxel_impls`, which is enabled by default. Custom material stores
can build with default features disabled.

## Hypervoxel triangle schedule totals (2026-12-11)

Use `u128` for accumulated triangle predicate work, ray retries, and row
memberships across axes in the six scheduled voxelization reports.
`TriangleSolidCellReport::ray_triangle_tests()` also returns `u128`.
Per-attempt counts, distinct cell counts, and per-axis row counts still use
`usize`. Widen those operands when comparing them to a work total. Use
`usize::try_from` if a downstream interface requires a native count.

`conflicting_component_cells` counts each affected cell once, including when
both its own axis votes disagree and its retained vote differs from the
component's first available vote.

Exhaustive matches on `HypervoxelError` need a
`TriangleScheduleAllocation { cells }` arm for failed reservations of dense
classifier, flag or vote arrays. A frame volume too large for a native index
continues to return `AddressOverflow`.

## Hypervoxel snapshots, face consumers and replay (2026-12-11)

Regenerate TextV1 fixtures containing a material density or a field bound.
A present optional scalar now uses `Some(<Hyperreal JSON definition>)`;
`None` still denotes absence. Hypervoxel enables Hyperreal's Serde feature
to encode retained scalar recipes without live caches. Use `Real::from_json`
on the inner definition for checked scalar intake. Frame coordinate strings
and BinaryV1 scalar fields remain diagnostic displays.

Propagate the `HypervoxelResult` from `greedy_face_patches` and
`lossy_obj_from_quad_mesh`. Greedy patch construction rejects invalid
lattice addresses. OBJ export identifies a nonfinite vertex and coordinate
axis or a triangle reference beyond the vertex list. Valid input keeps
the same patches, face winding and OBJ numbering.

A box whose positive extent is undecided publishes unknown cells even if an
earlier axis alone excludes the frame. Chunk-page replay readiness checks
both the current page key and the supplied depth limit. A component-local
row cache rechecks an ambiguous window when its lower bound changes.
Diagnostic cache hits and candidate counts may differ on those requests.

## Hypervoxel source preflight (2026-12-11)

Single-cell half-space and convex-set queries now reject a proved zero normal.
Convex queries also reject an empty plane list and check every plane before
returning an outside classification. An unresolved normal yields unknown cells.
In the convex source report, `unknown_normal_halfspaces` counts vectors for
which structural evidence establishes neither zero nor nonzero.

Callers matching whole-frame triangle mesh voxelization or prepared-solid
errors can handle `HypervoxelError::TrianglePreflightUndecided` to obtain
the source row, Hyperlimit refinement need and escalation stage. Proved
degeneracy continues to produce `InvalidSourceGeometry`. The row is a
zero-based index in the submitted mesh. Its optional face ID is independent.

Component schedules now count a frame-touching component as exterior by
connectivity only after proving the frame encloses every source facet.
On a clipped frame, the existing ray or row classifiers decide occupancy.
Reports can therefore show fewer exterior shortcuts and more parity work.

## Hypervoxel triangle intake and report counts (2026-12-11)

Use `solid.surface()`, `surface.triangles()` and
`solid.exact_closed_solid_replay_available()` to inspect retained inputs.
Use `into_surface()` and `into_triangles()` to take ownership. After
editing triangles, reconstruct the surface and supply a closure claim for
those rows. An absent or degenerate source is invalid for a single-cell
triangle query as well as whole-frame voxelization.

Under `hypermesh-adapter`, match `HypervoxelError::Hypermesh` or follow
`Error::source()` for the original Hypermesh diagnostic. A successful
adapter call can retain surface geometry even when validation consumes the
approximate terminal. Such a result has no exact closed-solid replay claim.
Inspect `surface.hypermesh_construction()` or the resulting voxelization
report’s `hypermesh_construction` field for input qualifications, including
sampling or coordinate projection. The outer mesh outcome reports the
certainty consumed by this validation.

The predicate packet’s `certified_cells()` and `classified_cells()` return
`u128` so sums of independently supplied native counts remain representable.
Whole-frame topology readiness checks both the classifier population and the
aggregate population against the frame volume.

## Hypervoxel occupancy evidence and lattice queries (2026-12-11)

Use `VoxelCell::empty()` to erase a sparse address. A row with empty
occupancy and a material, field, process or contradictory occupancy payload
now survives sparse storage, paging and octree replay. To classify a raw
cell, use `cell.report().conservative_occupancy()`. Conflicting tags yield
unknown occupancy unless either tag carries lossy evidence. Aggregates count
such cells as possibly occupied and preserve their material handles.

Handle the `HypervoxelResult` from `voxel_neighbors6` and
`SparseVoxelGrid::query_neighbors6`. The free function validates the center
at its own depth. The grid method also checks the frame depth. Support-mask
queries reject invalid directions even for empty targets. Paged support rows
follow address order, and cross-page probes use the support grid’s chunk width.

Manhattan previews count and qualify only sites at the sampled level,
including sites outside the query box. Handle `DistanceFieldAllocation`
when the host cannot reserve a dense buffer and `AddressOverflow` when the
sample count exceeds the host index range.

## Hypervoxel page capacity and exact field intake (2026-12-11)

Construct a page shape with `ChunkShape::new` and read its exponent with
`log2_cells()`. Handle the `HypervoxelResult` from
`ChunkPageSummary::from_addresses` and `VoxelAddress::child_path` when
passing raw public addresses. `DepthTooLarge.depth` now holds a `usize` so
it can report the full length of a rejected octant path.

Use `u64` for `page_capacity_cells`. Each occupied page contributes its
address capacity at its own level. A root page holds one slot and a single
full-width page at depth 21 holds 2⁶³, including on 32-bit targets.

Exact continuous-field intake now rejects a payload that conflicts with its
occupancy or carries unknown or lossy evidence. Producers should supply
consistent cell tags before requesting an exact finest-depth cover.

## Recursive ordered-field coefficient signs (2026-12-11)

Match `RecursiveQuadraticOrderedFieldError::Uncertain(reason)` to read the
coefficient sign's original `UncertaintyReason`. Previously this variant
had no payload. A caller with another exact proof can try it after an
ordinary predicate decline. When `reason.is_resource_failure()` is true,
propagate the refusal before publishing a root, sign or degree.

## Replaying contour splits (2026-12-10)

Keep the `ContourIntersectionSet` when passing native crossings to a split.
The set retains the source charts and policy qualification. On an independently
constructed contour, each selected record must match its segment kind and its
point at the stated local parameter. Raw marker bins also require geometric
replay. An off-source point yields a topology error under strict evaluation.
Reuse preview results within the original absolute and relative tolerances.
An incompatible policy returns a typed blocker.

A failed split merge restores the previous markers or parameter bins, so a
retry can start from the same object. Subdividing a full circular arc with
endpoint markers alone now returns the original directed arc over `[0, 1]`.

## Contour overlap event admission (2026-12-10)

`ContourIntersectionSet::new` now returns `CurveError::Topology` when
either operand's segment kind disagrees with the retained overlap geometry.
A finite overlap of positive length requires two lines or two circular arcs
of the same support. When constructing an event, preserve each operand's
actual kind and its directed parameter range. Oppositely traversed ranges
remain valid. The constructor checks record consistency. Checking incidence
and segment indices against the original contours requires those operands.

## Möbius images and selected poles (2026-12-10)

Exhaustive matches on `AlgebraicRootMobiusTransformStatus` must handle
`CertifiedZeroDenominator` and `BudgetExhausted`. The first certifies a
pole at the selected root of an invertible map. `DenominatorMayVanish`
now describes an unresolved pole or a source interval that still contains
a possible pole after bounded refinement. A singular coefficient matrix
continues to return `NonInvertible`. A denied or cancelled scope returns
`BudgetExhausted` and clears the candidate image.

When the original mapped bounds cannot be validated, the solver can select
the exact image on a dyadic enclosure using one additional refinement unit.
The resulting bounds can differ in serialized root evidence. If this proof
is inconclusive, the report retains the original candidate with `Undecided`.
Consumers can still inspect its validation diagnostic.

## Affine images of tightly isolated roots (2026-12-10)

Hypersolve can now return a validated affine image with dyadic isolating bounds
when exact comparisons on the mapped bounds are undecided. The new bounds
enclose the mapped interval. Strict polynomial replay establishes which root
they select. Callers comparing serialized selectors can therefore see different
bounds for the same geometric point.

If that proof is inconclusive, the affine report returns `Undecided` and
retains the original candidate for inspection. Arithmetic reports preserve that
distinction. Exhaustive matches on `AlgebraicRootAffineTransformStatus` must
handle the new `BudgetExhausted` variant. The additional isolation attempt costs
one refinement unit. An exhausted or cancelled scope suppresses the result.

## Affine transforms of selected chord endpoints (2026-12-10)

A diagonal affine map can keep a projected Bézier coordinate when Hypersolve
accepts its transformed root. If transformed bounds cannot be validated, the
chord can retain the exact numerators, shared denominator and selected source
parameter. Earlier versions could expose a rejected diagnostic root as a
completed coordinate. Successful affine steps now preserve the original
projection report alongside the current numerator and selected value.

The Hypercurve split benchmark row `bezier_split_linear_algebraic_promotion_cubic`
is now `bezier_split_linear_algebraic_source_range_cubic`. Passing the selected
root of 2t−1 produces two source ranges in the cubic's parameter chart. Passing
the exact scalar 1/2 exercises native subdivision. The benchmark checks the
output family, charts and common endpoint before timing each cut.

## Retained traversal with deferred endpoint positions (2026-12-10)

A labelled Bézier endpoint can now join an unlabelled endpoint through its
retained source image. This applies to either traversal direction. Where
two vertex IDs decide incidence, traversal can still skip point construction.
Where incidence needs coordinates and a position is unavailable, traversal
reports uncertainty. Previously it could publish separate open chains.

Independent algebraic endpoint records now require decided point and tangent
images to compare equal. Copies of one record keep their shared identity.
Validating against a reconstructed source always requires decided images,
even when both requests encounter the same rational pole.

## Connectivity at partially labelled Bézier endpoints (2026-12-10)

Retained traversal can now join chains that previously split when the graph
reached 16 fragments. A labelled end with an algebraic coordinate or another
native coordinate lacking a rational hash key can still meet an unlabelled
start by coordinate equality. Two supplied vertex IDs continue to decide
their own incidence.

Coordinate equality used by retained endpoints and rational Bézier candidate
replay now checks the local selection evidence before trusting a stored
point witness. Matching copies of a malformed endpoint no longer establish
a connection. Candidate replay also checks the evidence before using an
axis interval to exclude a contact.

## Retained tangent comparisons with stale evidence (2026-12-10)

A retained Bézier tangent comparison can now report `ArithmeticFailed`
where stale Cartesian bounds previously supplied an angular order.
Reconstruct the affected coordinate from its selected source before
retrying. A failed arithmetic report can retain a candidate root for
diagnosis. Only a successful construction supplies a scalar for subsequent
tangent products, sums or differences. A separate interval proof can
still sign a determinant when its original input selections replay.

## Ordering retained Bézier coordinates (2026-12-10)

Comparing a projected coordinate to a scalar now returns an uncertain order
when the stored selection fails local replay. A stale point witness or an
interval with a declared count other than one could previously compare equal.
Interval-only coordinates still require their upstream isolation proof.

When Hypercurve delegates a root pair to Hypersolve, either curve policy now
spends at most one solver pass per call. Close roots can return an unresolved
order within the same work allowance under both policies. Direct scalar
comparisons can still consume the approximate terminal and qualify the result.

## Division by a selected zero root (2026-12-10)

Callers matching `AlgebraicRootArithmeticStatus` exhaustively must handle
`CertifiedZeroDenominator`. Division now reports that status when it proves
the selected divisor equals zero. Both result fields are empty. An unresolved
domain can still return `Undecided`. An interval spanning zero can select
a nonzero root. The identities `0/α` and `α/α` can now return exact zero
and one when the defining polynomial excludes zero from all its roots.

Hypercurve calls the arithmetic constructor once under either policy. If
a difference interval contains multiple conjugates, `APPROXIMATE_512`
can now return `Undecided` within the same one-promotion budget as `STRICT`.

## Resource refusals while locating finite chord parameters (2026-12-10)

Clipping a point of known support incidence to a finite chord can return
`BudgetExhausted` even for an endpoint or an exterior point when an earlier
request exhausted the same work scope. Previously the inner classification
could report an endpoint, an interior parameter or an empty result while the
outer work receipt recorded refusal. The local box search and endpoint replay
now preserve resource failures. Retry with a fresh work allowance and the
original chord and point.

## Resource refusals in finite chord intersections (2026-12-10)

The retained chord-pair kernel now reports an already refused work request
before using common endpoints or disjoint bounds to finish an intersection.
Both input policies are validated first. A resource refusal returned by
the bounded or strict pass ends that attempt. A fresh work scope can retry
the same two operands, including their retained parameter correspondences.

## Resource refusals in retained chord-side replay (2026-12-10)

Chord-side refinement and the finite-incidence query that consumes it now
preserve an enclosing work refusal even for a shared endpoint. Previously
the inner side query could report `On` after a refinement had already been
refused. The enclosing work-budget receipt still reported the failure.
Chord/parallel Boolean discovery now checks resource outcomes before using
endpoint sides, parameter order or monotone contact to finish a pair.
A fresh scope can reuse the same chord. Exact endpoint identity and a
simple integer determinant can both succeed with a zero work allowance.

## Planar supporting-line distance comparison forms (2026-12-10)

Driving `EqualLengthPointLineDistance2` and `EqualPointLineDistances2`
constraints now return `Generated` from `residual_forms_for_constraint`
for valid operands. Callers matching `SketchResidualFormKind` exhaustively
must handle `SquaredLineLengthPointLineDistancePolynomial` and
`SquaredEqualPointLineDistancesPolynomial`. Test the first form for zero
and every following `PositiveDenominatorLengthSquared` form for strict
positivity at the same candidate. Each guard belongs to one supporting
line, in operand order. A measured segment may have length zero.
Invalid operands yield `InvalidInputs` with the lowering diagnostics.

## Scalar interruptions during Taylor center evaluation (2026-12-10)

If Hyperreal reports `Problem::Exhausted` or `Problem::Cancelled` while
evaluating a Taylor coefficient at the center, the model returns
`TaylorError::Expression(ExpressionError::Scalar { node, source })`.
The index identifies the original expression node. Previously a second
attempt with generated partial formulas could consume the remaining graph
budget and report `ExpressionError::WorkExhausted`, obscuring the scalar
cause. Increasing graph work alone can leave the scalar refusal in place.
For a sign-limited scalar, a stronger certified sign on its retained operand
can allow the same model and graph budget to succeed on retry.

## Comparing retained offset cusps with scalar parameters (2026-12-10)

Callers that saw a classification blocker when comparing a selected Bézier
cusp with an independently constructed radical can retry at the same
precision. The scalar separation proof can extract a positive rational
perfect power from a radicand. When a nearby scalar lies inside the remaining
single-root interval after 64 bisections, strict comparison can use the
retained Sturm chain to determine its side. Both policies certify the two
cusps of the half-unit left offset of the cubic with controls (0, 0),
(1, −4), (2, −4), (3, 0), and distinguish perturbations of 10⁻³⁰ in either
direction. Other comparisons can still return a typed blocker.

## Taylor node series and dense powers under an entry limit (2026-12-10)

The Taylor model and ODE recurrence builders now check the number of
coefficients stored for reachable nodes and the number of coordinates
stored in a dense exponent table against the graph entry limit. A limit
that admitted individual rows can now yield `ExpressionError::SizeExhausted`
through `TaylorError::Expression`. Count each reachable node once, even
when several outputs reference it. For a third ODE step with four reachable
nodes, twelve slots suffice for the node series. The separate checks for
binding, output and convolution tables still apply.

## Taylor recurrence convolution tables under an entry limit (2026-12-10)

Taylor model construction and ODE coefficient evaluation now return
`ExpressionError::SizeExhausted` through `TaylorError::Expression` when the
ordered monomial splits stored across one recurrence table exceed the graph
entry limit. Previously the check considered one row at a time. For example,
the fifth univariate ODE step uses fifteen pairs across five rows. A caller
that allowed fourteen entries can retry that step with fifteen if the other
stages fit. Each table has its own entry check and shares the operation's
work budget.

## First-order ODE coefficients at inverse-function endpoints (2026-12-10)

Callers of `ExpressionProgram::ode_taylor_coefficients` can retry degree-one
requests for `x′ = acos(x)` and `x′ = acosh(x)` at `x = 1`. Both now return
the exact coefficient row `[1, 0]`. The inverse functions are defined at
that endpoint, so the initial value and the field value suffice. Degree two
still needs a derivative recurrence that divides by zero there and returns
`Ok(None)`. The returned coefficients are conditional on a solution existing.

## Dyadic powers at the stored exponent floor (2026-12-10)

A positive integer power in `ExpressionProgram::eval_dyadic` or a Taylor
monomial can now return its tight enclosure on the requested grid when the
unrounded endpoints would require an exponent below the storage floor.
Callers who encountered `Overflow` for these inputs can retry at the original
precision. The arithmetic bit and work limits still apply.

## Boolean chord and parallel intersections under denied refinement (2026-12-10)

When the supporting-line proof for a retained chord and parallel reaches a
work limit, Boolean pair discovery returns a blocker naming both carrier
families and the reason `BudgetExhausted`. Handle that error before reading
contacts or deciding disjointness. The budget observation identifies the
refused work. The same geometry can be retried under a fresh budget.
For adjacent fragments, the monotonicity check also propagates an inherited
refusal before reporting that the shared vertex accounts for all contacts.

## Derivative output storage (2026-12-10)

For rational Béziers, selected rational charts, represented chords and
implicit polynomial branches, a checked jet dimension or reservation that
cannot fit now gives an evaluation blocker with reason `StorageUnavailable`.
Callers that previously matched `Unsupported` or `BudgetExhausted` for this
case can request fewer derivatives on the same source. A genuine geometric
restriction, such as differentiating in the x chart at a vertical tangent,
still has its own diagnostic.

## Rational curve intersections under a denied work budget (2026-12-04)

When shared elimination exhausts the active work budget,
`Curve2::intersect_curve` reports `ExactCurveError::Blocked` with operation
`Intersection`, both operand families and reason `BudgetExhausted`. Callers
that previously inspected an incomplete contact report for this denial
should handle the operation error. `evaluate_with_budget` also returns the
work kind, limit, usage and requested units. Retry the same operands under
a larger budget.

## Path intersection pair counts (2026-12-04)

`CurvePath2::intersect_path` and `intersection_topology` now return a
path-level `Intersection` blocker with reason `StorageUnavailable` when the
Cartesian count of authored curve pairs exceeds `usize::MAX`. Earlier code
saturated the report count and entered pair preparation. Callers handling
large paths on 32-bit targets can retry on a wider target. A failed
reservation for the candidate table or collected intersection evidence
also returns this blocker.

## Dense tensor axis embedding (2026-12-03)

`hypersolve::tensor_support::dense_tensor_embed_axes` now returns `None`
when the requested target rank cannot fit in a vector or the allocator refuses
the dimensions, coefficient buffer or exponent workspace. Previously an
unrepresentable rank could panic even for a scalar. Callers can retry with
a representable rank. A scalar embedded at rank zero still has its original
coefficient.

## Recursive quadratic field source evidence (2026-12-03)

Recompute recursive field enclosures and signs that used a separately supplied
source box. Earlier versions could evaluate a coordinate at a different root
of the same rank. Each supplied axis must now identify the corresponding
retained root under strict comparison. Equivalent defining polynomials and
refined isolators may be used. Box-only queries decline an unverified tuple.
With an independent nonzero certificate, sign refinement falls back to the
field’s own tuple. Projected-zero sheet replay reports `Unsupported` before
querying components on an unverified box.

Field construction now replays each source’s local evidence before retaining
a scalar witness. For interval-only sources the producer still supplies the
isolation proof. Rebuild inconsistent point witnesses from their defining
equations and selections.

## Trivariate content division and slice reconstruction (2026-12-03)

Hypersolve now requires evidence of a nonzero positive-power coefficient
before reporting nonconstant axis content. When dividing by proposed content,
it certifies the divisor degree before skipping any zero fibers. Recompute
quotients previously obtained with a zero, constant or undecidable divisor.
A valid divisor with trailing zeros now uses its mathematical degree. A stored
zero tensor has a zero quotient even if the divisor exceeds its stored degree.

Rebuilding a tensor from bivariate axis coefficients now returns `None` when
all rows are empty. A stored scalar zero is sufficient to represent a zero
tensor, and empty slices beside populated ones still contribute zero.

## Bivariate degree bounds on 32-bit targets (2026-12-03)

Hypersolve now returns `DegreeBoundExceeded` for bivariate projections,
cofactor lifts and interpolated common components when the retained-axis
degree would require more interpolation nodes than fit in `usize`. Earlier
degree arithmetic could overflow before the configured cap was checked,
including on WebAssembly. The report stores the degree bound saturated at
`usize::MAX`. A cap of `usize::MAX` still enforces this node-count limit.
Admission at this boundary consumes zero algebraic promotions.

## Exact binomial weights and factor proposals (2026-12-03)

`hypersolve::exact_factor::checked_binomial` now returns every representable
`u64` coefficient. Previously, intermediate multiplication could cause a false
overflow starting at C(63,29). Hypercurve's moment code uses the same calculation
with its native index limit.

Bounded bilinear factor discovery now checks a proposed root against the
remaining polynomial when a specialization yielded only a partial root list.
Re-run searches that previously omitted a factor. Each returned factor and
cofactor must still multiply back to the source.

For trivariate lifts, an unresolved leading slice can now return `None`
where earlier code reported a smaller degree. Taylor slices accept lift
coordinates 0 and 1. Rebuilding a multi-affine factor requires both input
slices to be bilinear, including any certified zero padding. Scale recovery
requires a linear anchor equation in the probed variable. Alignment across
two anchors now requires nonzero multipliers for both anchors and the leading
slice. Previously a zero multiplier could discard the second anchor.

## Rational image selection across a reduced denominator pole (2026-12-03)

For an interval-isolated source, reducing a rational map modulo the source
equation can introduce a denominator zero inside the interval. Earlier
versions could use endpoints on opposite sides of that pole to select a
different real root of the correct image equation. This also affected
parameter maps that consumed the selected root in Hypercurve.

Recompute affected images from the original source selection and map
coefficients. Checking the saved image equation alone cannot distinguish its
conjugates. The constructor now checks the reduced branch before transporting
its endpoints and can use the original quotient to enclose the selected value.

## Strict replay before represented-root operations (2026-12-03)

Hypersolve now reports `Undecided` when strict replay of an admitted root
cannot certify its live point equation during direct arithmetic, affine source
validation, polynomial evaluation or rational evaluation. A refuted equation
still yields `InvalidEvidence`. Callers that treat a refuted witness as a
permanent input error should handle an unresolved proof separately.

In shared-denominator rational images, an unresolved source leaves both
component evaluations without values. If the source passes replay and only
the denominator sign is unresolved, the numerator keeps its evaluation.

Binary resultant, polynomial and Möbius images also report `Undecided` on
unresolved source replay. Signed square roots report the new
`AlgebraicRootSquareRootStatus::UndecidedEvidence` before testing the radical
branch. Exhaustive matches can handle this alongside `UndecidedSign` when
both should propagate predicate uncertainty.

The bounded polynomial-image constructor reports `UnsupportedScalarRepresentation`
for an admitted source or a map coefficient lacking the required rational
storage. An empty coefficient array still yields `InvalidImagePolynomial`.
Nonlinear rational images propagate the new status and retain the failed
numerator or denominator report. Hypercurve's direct conic parameter mapping
propagates the storage restriction as `UncertaintyReason::Unsupported`.

## Checked Hypervoxel field balls (2026-12-03)

`CertifiedFieldInterval::enclosing_ball()` now returns
`HypervoxelResult<CertifiedFieldBall>`. Use `interval.enclosing_ball()?` to
propagate a failed order check. Ordered endpoints give the same exact midpoint
and half-width, including zero radius for a singleton. The method rechecks
the public endpoints on every call.

A proved inversion in a scalar field-sample record now yields
`HypervoxelError::InvalidFieldEnvelope` when building an aggregate, as it
does for vector and tensor components. An unresolved comparison still yields
`HypervoxelError::UnknownScalarOrdering`.

## Represented-root comparisons and coordinate ownership (2026-12-03)

Direct, refinement and difference comparisons in Hypersolve now report
`Undecided` when strict replay of a previously admitted point witness cannot
establish its defining equation. A disproved witness yields `InvalidEvidence`.
Both outcomes carry no ordering.

Hypercurve’s Bézier coordinate comparison respects the half-open interval of
an isolated root. For example, the coordinate represented by `x(x−2)` on
`(0, 2]` compares greater than zero. A singleton at zero still selects zero.

## Configured curve degree and constant solver rows (2026-12-03)

The Bézier, rational Bézier, B-spline span and NURBS span substitutions
accept degrees above 32 when allowed by the caller’s `max_degree`.
The default limit remains eight. The high-degree expansion uses exact forward
differences. Span extraction returns coefficients in the normalized local
parameter and retains the original knot interval. Rational output retains its
homogeneous weight, including its zeros. An unrepresentable knot-vector
length yields `InvalidKnotVectorLength` for an admitted degree.

Handle `SolverBlockRowKind::ConstantSatisfiedInequality` when matching solver
rows. Its nonzero residual satisfies the inequality. A zero residual that
violates strict positivity now yields `ConstantCertifiedContradiction`.
`ConstantCertifiedZero` denotes an accepted zero. Raw constant sign counts in
problem analysis still describe the residual itself.

Bounded ordered-field resultant admission reports `BudgetExhausted` if the
last coefficient sign probe cancels before the matrix-size check. A fresh
attempt evaluates the configured matrix allowance again.

## Selected algebraic fiber intervals and resource failures (2026-12-03)

A closed fiber count accepts a singleton interval. It counts a multiple root
at that point once and reports `IdenticallyZeroFiber` when every coefficient
vanishes on the selected sheet. Open and batched open counts require positive
width. Counting and refinement use certified order, including under
`APPROXIMATE_512`. An explicit refined point must agree with both stored bounds.
Field admission preserves `Undecided` when strict replay cannot settle a live
point witness.

Handle the new `BudgetExhausted` variant in exhaustive matches on
`AlgebraicFieldError`, `AlgebraicFiberRootCountStatus`,
`AlgebraicFiberRationalReductionStatus`, `AlgebraicFiberDiagonalDeflationStatus`
and `AlgebraicFiberSubresultantError`. A caller can retry the selection after
leaving the denied work scope. This also applies to a cached root refiner.

## Retained root reports and rational-image targets (2026-12-03)

Handle `AlgebraicRootRationalImageStatus::InvalidTargetInterval` when
pruning against reversed bounds. Bounds whose order cannot be certified
give `Undecided`. Equal endpoints specify a valid closed point target.

`represent_univariate_algebraic_roots_from_reports` checks the current active
equality, its variable and the complete set of selected real roots. Regenerate
stale reports after editing the problem. Report order may vary, but each
distinct root must be selected exactly once.

Polynomial evaluation retains coefficients of unresolved sign. Exact root
arithmetic, affine images and rational maps may return an undecided outcome
when the sign of a scale or denominator cannot be certified. For a sign
decision with an explicitly permitted and recorded approximate terminal, use
`represented_policy_sign`.

## Univariate root reports for the zero polynomial (2026-12-03)

Handle `IdenticallyZero` in exhaustive matches on `RootIsolationStatus`,
`AlgebraicRootRepresentationStatus`, `DescartesRootCountStatus`,
`BernsteinRootCountStatus` and `BernsteinSubdivisionStatus`. This outcome
covers literal zero and coefficients that cancel exactly. Every point
satisfies the equation. Isolation supplies no finite list, Descartes supplies
no finite multiplicity or variation bound, and Bernstein records both endpoints
as roots of any admitted interval. A nonzero constant still excludes all roots.

Root evidence uses the certified stages of the requested predicate policy.
A previously rounded root, sign, or multiplicity can now be undecided.
Candidate certification continues to report the certainty of its own replay.

Handle `AlgebraicRootSquareRootStatus::StorageUnavailable` when the
coefficient array for a square-root image exceeds addressable or available
storage. Hypercurve propagates this outcome as `UncertaintyReason::StorageUnavailable`
from its represented radical classification paths.

## Tensor resultant coefficients and bounded fiber projection (2026-12-03)

Rank-independent tensor elimination returns the coefficient scale of the norm
against the monic constraint, including rational content. A direct univariate
projection previously removed that content. Callers that require a primitive
defining polynomial can normalize the result explicitly.

Exhaustive matches on `AlgebraicFiberProjectionStatus` must handle
`DegreeLimitExceeded { degree, limit }`. A larger admitted matrix dimension
can permit the same validated input to proceed. A denied coefficient charge
during tensor or fiber projection returns `BudgetExhausted` with no output.

## Active masks, quadratic candidates and source replay (2026-12-03)

`audit_active_mask` returns `Result<ActiveSetAuditReport, ActiveMaskLengthError>`.
Propagate the error or inspect its `supplied` and `expected` flag counts.
A matching empty mask and problem still give an empty audit.
`ActiveSetAuditReport::has_certified_problem()` requires a proved mask mismatch
or residual violation. Callers that also stop on replay errors must inspect
`domain_failure_rows`.
`ProblemAnalysis::evaluate_constraint_residual` returns
`EvalError::MissingConstraint { constraint_index, constraint_count }` when
the source index is out of range.

Quadratic regeneration now binds each symbol once per candidate. For that
symbol the generator is the equality with the fewest roots, with source order
breaking ties. Use `assignments` for the actual bindings and `direct_solutions`
for all extracted source rows. The candidate limit applies to the product over
distinct symbols. Exhaustive status matches must handle
`NoRealRoots { constraint_index }` for a proved empty row and
`CandidateStorageUnavailable` if the candidate report vector cannot be reserved.
`NoCandidates` means no applicable quadratic equality was extracted.

## Univariate quadratic evidence (2026-12-03)

`UnivariateQuadraticAlphaRow::residual` and `derivative` are now
`Option<Real>`. An unbound symbol leaves both absent. At a stationary root,
the alpha report distinguishes a proved double root, an identically zero
polynomial, and undecided multiplicity. Exhaustive matches must handle
`UnivariateQuadraticAlphaStatus::IdenticallyZeroPolynomial`.

`certify_univariate_quadratic_krawczyk_box` now returns
`Result<QuadraticKrawczykReport, QuadraticIntervalError>`. Handle
`NegativeVariableRadius` and `UnknownVariableRadiusSign` on the error
before iterating rows. Previously the report attached either failure to a
synthetic row at index zero. A valid empty problem returns an empty report.

The row’s `symbol`, `candidate`, `radius`, `residual`, and `derivative`
fields are optional. Every returned row has a real source constraint index.
An inapplicable row has no selected univariate symbol. A missing center or
radius retains the other supplied value. Both measurements are present once
the polynomial has been evaluated, including at a singular derivative.

## Batch predicate schedule capacity (2026-12-03)

Exhaustive matches on `BatchPredicateScheduleError` must handle
`CapacityUnavailable` if the requested item count overflows or the scheduler
cannot reserve the required storage. With a positive chunk size, zero active
rows or zero candidates yields a complete empty schedule. The report retains
both input counts.

## Residual-ball row selection (2026-12-03)

`certify_candidate_with_residual_balls` now returns
`Result<CandidateCertificationReport, ResidualBallIndexError>`. Propagate the
error or inspect its `ball_index`, `active_row` and `active_row_count` fields.
Previously an absent ordinal could silently leave the point candidate certified
without considering the requested ball.

Number the active constraints in source order starting at zero. For example,
if source constraint 0 is inactive and source constraint 1 is active, select
ordinal 0 to enclose constraint 1. A repeated valid ordinal applies its balls
in input order and retains the last decision. An empty selection requests
ordinary point replay. Failed-constraint diagnostics now include rank-redundant
affine equality and soft rows when a residual ball proves zero. The diagnostic
retains the ball receipt and the rank after removing the row.

## Circuit replay and equality-substitution diagnostics (2026-12-03)

Real and complex circuit MNA replay require one complete equation per ordered
unknown. After editing a public matrix, supply a matching right-hand side and
candidate. A shape mismatch returns `CircuitError::CandidateLengthMismatch`.
Hypersolve's dense residual replay continues to accept rectangular matrices.

`EqualitySubstitutionProblem::DuplicateLeft` identifies competing rewrites.
Two equations with the same left-hand symbol can agree. Use
`has_inconsistency()` for proved conflicts and `has_undecided_offsets()` for
unresolved comparisons. Exhaustive matches must handle `ConflictingOffset`,
`UndecidedOffset` and `UndecidedCycle`. Class construction returns its
validation report when an offset conflicts or remains undecided.

Class application reports `UndecidedBoundMember` and increments
`undecided_classes` when an existing binding cannot be verified. That class
receives no writes. Successful applications preserve the expressions of
existing bindings. Affine elimination reports `reduced_satisfied_constant_rows`
and counts contradictions according to the source comparison. A zero residual
on a strict-positive row increments both `reduced_zero_rows` and
`reduced_contradiction_rows`.

## Zero polynomial pairs and pseudo-remainder diagnostics (2026-12-03)

Two explicitly stored zero polynomials have an empty Sylvester matrix. Its
determinant is one. The batch scheduler previously counted that value as a
coprimality certificate. It now preserves the determinant and reports
`SubresultantChainError` with `BothPolynomialsZero`. The direct chain call
returns the same typed error because there is no last nonzero member.
A zero polynomial paired with a polynomial of positive degree still returns
that polynomial as a common factor.

Exhaustive matches on `UnivariateSubresultantChainError` must also handle
`UndecidedChainCoefficient { index }`. Its index identifies a power of a
working polynomial after input degree validation. An unresolved leading
coefficient encountered while admitting an operand retains its original side
and power in `UndecidedCoefficient`.

## Resultant input validity and degree evidence (2026-12-03)

Hypersolve now reports `InvalidHomogeneousWeight` whenever either nonempty
rational chart has an identically zero weight, even if the other weight has an
undecided coefficient. A single certified nonzero coefficient establishes that
a weight polynomial is nonzero. Individual denominator roots still require
checks at the original parameter pair.

Trivariate and quadrivariate projection can now complete when an unresolved
term lies within every certified axis degree. A zero tensor under a constant
constraint now gives `InvalidConstraint`, and an unresolved constraint degree
gives `UndecidedCoefficient`. Check the status before consuming the projected
polynomial. An unaddressable interpolation node count gives `DegreeBoundExceeded`.

## Certified Möbius decisions and root ordering (2026-12-03)

Root transformation and denominator-cleared polynomial composition return
exact evidence without a terminal approximation receipt. When the caller
allows an approximate terminal comparison, these two operations now use the
certified part of that policy for their decisions. A determinant too small
to distinguish from zero at terminal precision could previously report
`NonInvertible` even when the map was invertible. An unproved determinant
now yields `Undecided`. Composition returns `None` if it cannot establish
the output degree. Previously it could discard a nonzero leading term.

The direct, refined and difference-based represented-root comparisons also
require certified ordering decisions. Two exact point witnesses separated by
less than terminal precision could previously compare equal. Callers should
inspect the comparison status when its ordering is absent.

Represented-root validation now requires certified bounds and point-witness
checks. A reversed interval could previously appear valid when its endpoints
rounded together. An unresolved witness-containment test gives `Undecided`.
A proved exclusion still gives `WitnessOutsideInterval`.

## Inclusive arc sweep orientation (2026-12-03)

Use `SketchArcLengthSweep::requires_nonnegative_cross` to select the
orientation test. It returns true for counterclockwise minor and
clockwise major sweeps. Either orientation test admits a zero determinant.

## Sketch distance range forms (2026-12-03)

`residual_forms_for_constraint` now exposes the inclusive bounds on ordinary
planar or spatial point-pair distance. Each supplied bound yields a form in
lower-then-upper order. `SquaredDistanceLowerBound` requires a nonnegative
residual and `SquaredDistanceUpperBound` a nonpositive one. A range with
neither bound returns `ReferenceOnly` once both point references and their
dimensions have been checked. Existing lowered row indices and comparisons
are preserved.

Exhaustive matches on `SketchResidualFormsStatus` must also handle
`UnresolvedExactBound`. It means the structural check could not establish a
required sign or ordering. Previously the projected range and ratio extractors
reported `InvalidInputs` even though the diagnostic row identified an
unresolved bound. Proven invalid bounds and invalid references still report
`InvalidInputs`.

## Supporting lines in sketch incidence (2026-12-03)

Planar and workplane-projected point-on-line constraints now append a
`PositiveDirectionLengthSquared` proof form and a strict inequality after the
collinearity equation. A segment with coincident endpoints formerly admitted
every point. A spatial segment normal to the workplane could even pass a
construction certificate for an unrelated projected point.

Account for one additional row per incidence constraint when indexing a
lowered sketch. The line extends beyond its endpoints in both directions.
For coincidence with a selected point, use a point coincidence constraint.
For the determinant alone, express its equality directly in the generic solver.

## Solver and sketch handle capacity (2026-12-03)

Solver variable identifiers and sketch parameter, entity and constraint handles
use zero-based 32-bit indices. On a wider host, inserting at index 2³² used to
reuse handle zero. Direct insertion now panics before assigning an overflowing
handle. Compound point, normal and distance builders check all their component
parameters and the new entity before appending anything.

Call `Problem::check_variable_capacity` or `SketchSolveProblem::check_capacity`
before inserting an input-dependent batch to recover a `HandleCapacityError`
identifying the first full table. Pass the number of **additional** slots in
each table. Index `u32::MAX` is available when the resulting count fits the
host's `usize`. These checks do not reserve memory. Existing handles, symbol
bindings and serialized representations keep their original numbering.

## Empty native range boxes (2026-12-03)

Projecting an already-certified empty rational Bézier curve or tensor-surface
range to native bounds now succeeds with zero endpoint entries, one graph
work unit and zero dyadic work. The result borrows the original evidence and
its `bounds()` returns `None`. A zero work allowance returns `WorkExhausted`.
Previously, the absent box could report `SizeExhausted` at entry limits below
four for curves or six for surfaces. Consumers that retry on size exhaustion
can use the completed empty result directly.

## Radius domain for sketch arc lengths (2026-12-03)

Minor-arc length, selected sweep length and workplane-projected sweep length
now append a strict positivity check on the original radius. The corresponding
retained form has kind `PositiveArcRadius`. The preceding endpoint, branch,
length and frame rows keep their positions within each constraint. Account for
one additional row per length constraint when indexing a lowered sketch.

A candidate with a negated radius could previously satisfy every squared
equation, even with the correct segment length and endpoint positions.
Candidate replay now rejects that sign change. With a positive radius,
coincident endpoints still give zero minor-sweep length and full-turn
major-sweep length under the residual equations. Sketch degeneracy preflight
evaluates coincident endpoints separately.

## Isolated sketch circle tangency (2026-12-03)

Projected line–circle tangency now checks that the supporting line has positive
squared length in the workplane and that the circle radius is positive. These
two strict inequalities follow the unit-frame and tangency equations. A line
parallel to the plane normal previously satisfied the tangency equation at any
projected point.

Planar circle–circle tangency keeps the branch equation first, followed by
strict positivity of both radii in operand order. Internal tangency also
requires positive squared center separation. Identical circles previously
satisfied the internal equation and have infinitely many common points.
Consumers that inspect row counts or match residual-form kinds must handle
the additional guards. Use a squared-distance equality directly when the
intended constraint is only the branch polynomial.

## Sparse Bareiss evidence (2026-12-03)

Callers that persist triangular coefficients or pivots should regenerate them
for sparse systems with skipped elimination steps. Each upper entry now has
the fraction-free scale of its bordered minor, including in disconnected
blocks. The solution remains in source-column order. Symbolic pivot status
refers to the original entry in the selected source row after earlier swaps.
A fill pivot may have no such entry. An unresolved numeric entry test carries
the elimination step at which it failed.

## Solver singularity, simplex limits and collision evidence (2026-12-03)

A dense Bareiss solve now reports the failed elimination column when it proves
that the remaining pivot column is zero. A singularity detected by the final
determinant check still names the final column. Handle `UndecidedPivot` when
terminal approximation produces the only zero evidence, including for batched
right-hand sides. The affine rank diagnostic now accepts a nonzero minor
of the current order even if an earlier minor of that order was unresolved.
Sketch bounded and angular preflight now reports a proved
membership violation even when endpoint ordering remains unresolved.

For simplex projection, `VertexLimitExceeded.max_vertices` reports the smaller
of the configured vertex limit and the face-mask capacity. For GJK queries,
`min_precision` also governs simplex weight and distance comparisons. A
certified supporting plane can now complete separation when equality with an
active support point remains unresolved. Callers retaining query reports
should regenerate them if they depend on those counts or termination reasons.

## Selected sketch arcs and work-budget observations (2026-12-03)

Regenerate planar and projected point-on-arc certificates. Both now append
a check that the source radius is strictly positive. A minor sweep also appends
the inclusive start-radius dot-product bound before that radius check.
Existing determinant rows keep their order within the constraint. At coincident
positive-radius endpoints, the zero-angle minor sweep admits only the endpoint.
Each major selection still admits its named closed half. Construction preflight
continues to flag coincident endpoints.

In `work_budget::consume`, `Cancellation` polls active tokens and
`CoefficientGrowth` observes the supplied bit count. Earlier versions could
report cancellation for either request with no cancelled token. Use
`observe_coefficient_bits` for observations wider than `usize` on 32-bit
targets. Neither observation spends refinement or promotion units.

A child `with_budget` or `with_coefficient_bit_limit` now checks enclosing
cancellation before publishing a value. Handle its outer `BudgetOutcome` even
when the callback completed without polling. An existing denial retains its
original kind and counts.

## Structural degree and partial candidate bindings (2026-12-03)

Rebuild cached solver classifications for positive integer powers above
`u32::MAX`. Their structural degree now saturates at `u32::MAX`, as it
already did for products. The expression retains its full signed exponent
for evaluation and differentiation.

Candidate certification and active-set auditing now require the bindings
referenced by each source row. Supply a value even for a symbol whose
quadratic coefficient cancels. An unrelated model column can be omitted
from the candidate when evaluating an affine row. Missing operands are
reported using their source expression labels.

## Circle incidence at a sketch candidate (2026-12-03)

Regenerate lowered problems and certificates that place a planar or projected
point on a circle. Both constraints now check the unsquared radius after the
squared-distance equation. A negative radius fails even when its magnitude
equals the distance. Previously, callers had to impose the sign separately.
Models that intentionally compare squared magnitudes can express that relation
as an explicit polynomial equality. The planar radial-distance proposal keeps its position
between the two proof forms. The projected unit-frame check remains first.

At zero radius, candidate replay accepts exactly the center in the measured
plane. Construction preflight still reports a degenerate circle. A planar
circle with a spatial center now identifies that center in the diagnostic.

## Regular mirror axes in sketch reflection (2026-12-03)

Regenerate lowered problems and certificates for planar and workplane-projected
line symmetry. Both now append a strict positive squared-length check for the
mirror direction. The projected constraint retains that check as its fourth
proof form, after the unit frame, midpoint incidence and perpendicular offset.
A spatial mirror segment normal to the workplane fails even when its endpoints
are distinct in space.

Reflection uses the whole supporting line. Reversing the segment or placing
the midpoint beyond an endpoint is valid. A point on that line can be its own
reflection.

## Equality of measured sketch angles (2026-12-03)

Regenerate certificates and lowered problems for ordinary and oriented
line-pair angle equality. Each segment supplies its start-to-end direction.
An ordinary angle ranges from zero to π. Equal clockwise and counterclockwise
turn magnitudes satisfy this constraint. Supplementary acute and obtuse angles
have different principal angles and now fail the cosine-sign check.

The ordinary constraint emits six exact rows in order. The squared-cosine
equation is followed by a nonnegative product of the two dot products and
one strictly positive squared length per direction, in operand order.
The retained forms keep their original polynomial and proposal at indices
zero and one, then append the five new proof forms.

Oriented equality compares turns modulo 2π. Its existing angle-vector
dot-product row now requires strict positivity. A collapsed planar direction
or a spatial line that projects to a point fails this row.

## Regular cubic tangency and signed curvature (2026-12-03)

Regenerate lowered constraints and certificates for cubic-line tangency,
cubic-cubic G1 and cubic-cubic G2, including their workplane projections.
The orientation row now requires a strictly positive dot product between the
two measured directions. A collapsed line or a stationary cubic derivative
fails this row, including when projection removes the entire spatial direction.
The proof forms retain their indices and source expressions.

G2 still admits two regular straight jets with different positive speeds and
zero signed curvature. Parametric C2 compares position, velocity and
acceleration coordinate by coordinate and admits matching stationary jets.

## Oriented arc-cubic and arc-arc contact replay (2026-12-03)

Regenerate certificates and lowered rows for both orders of arc-cubic contact,
including workplane projections, and for planar arc-arc tangency. Each source
arc appends a strict `PositiveArcRadius` form for its original distance
parameter. Arc-arc contact appends the two checks in operand order. Existing
form indices within a constraint still identify the same expressions.

Arc-cubic orientation requires a strictly positive signed cross product with
the derivative in the measured plane. A stationary derivative fails, including
when a regular spatial cubic moves normal to the workplane. Second-order contact
also retains the squared-speed plus radial-acceleration equation. Arc-arc
contact requires a strictly signed radial dot product for the selected branch.
A common regular point on coincident supports can satisfy the same-direction
branch. The constraint establishes local contact at the selected endpoints.

## Oriented arc-line sketch contact (2026-12-03)

Regenerate lowered rows and certificates for planar and workplane-projected
arc-line contact. The signed cross product of the radial vector and outgoing
line tangent must now be strictly positive on the selected branch. A collapsed
line, a spatial line normal to the workplane, and a zero radial vector fail
this test. The endpoint-on-circle equation still uses the squared radius.
A new final row checks the original radius is positive, which rejects a
negative distance with the same square.

Planar contact emits six rows and projected contact emits seven, including
the unit-frame check. Existing form positions within each constraint stay
stable. Exhaustive form matches must handle `PositiveArcRadius`. The
entity-coverage fixture now includes the spatial segment and cubic and a
separate endpoint on the unit circle for its quarter arc. Resolve fixture
handles from the current sketch when reading its entities.

## Sketch line direction replay (2026-12-03)

Regenerate certificates and resolve row indices from the current sketch lowering.
Planar and workplane-projected parallelism and perpendicularity each append a
strict positivity check on each operand's squared direction length. For a
spatial segment the measured direction is its workplane projection. Retained
projected forms expose the two new rows as
`SketchResidualFormKind::PositiveDirectionLengthSquared`. Include this variant
when matching form kinds exhaustively.

Planar same-direction lines, same-direction tangent carriers and projected
same-direction lines still use two direction predicates. The orientation row
now requires a strictly positive dot product. Collapsing either direction
violates that row. Reversing one regular segment preserves parallelism and
perpendicularity and reverses its orientation relative to the other.

## Unsigned supporting-line distance replay (2026-12-03)

Regenerate lowered sketch rows and certificates for planar and workplane
point-to-line distances, their equality comparisons, projected radius
comparisons and bounded projected point-line ranges. Each measured support
now contributes a strict positive-squared-length row under the current
candidate bindings. Comparing two point-line distances requires both rows.
A projected direction may vanish even when the spatial segment is regular.
Ranges with neither bound still resolve their operands and produce no
equations.

Direct distance constraints also append an inclusive sign check on the
unsquared target. Zero is valid on the infinite line, including beyond the
segment endpoints. A negative target fails regardless of which side contains
the query. Retained forms keep the existing proposal positions and append the
new proof obligations. Exhaustive matches on `SketchResidualFormKind` must
handle `NonnegativePointLineDistance`. Callers using generic row indices
should resolve them from the lowering report for the current sketch.

## Sketch length ratios, differences and supporting-line distances (2026-12-03)

Regenerate lowered rows and cached certificates for planar segment ratios and
ordered differences, and for their projected segment and point-pair variants.
Each ratio now appends a strict inequality on the squared denominator length.
This rejects zero over zero, including two nonzero spatial displacements that
both project to zero. Each ordered difference appends an inclusive inequality
on the original distance parameter. Lengths 7 and 4 therefore admit +3 and
reject −3.

When comparing a projected segment length with a point-to-line distance,
replay also requires a strictly positive squared length for the supporting
direction. The compared segment may still project to zero. These guards use
the current candidate bindings.

Clients that index a sequence of lowered constraints must account for one
additional row per affected constraint. The projected proof-form packages
carry their new guard in the last position. Exhaustive matches on
`SketchResidualFormKind` need arms for `PositiveDenominatorLengthSquared`
and `NonnegativeLengthDifference`.

## Sketch preflight and construction certificates (2026-12-03)

Recompute sketch preflight and construction reports that previously relied on a
terminal approximate comparison. Both predicate policies now require certified
evidence for domain, degeneracy, tolerance-sign and workplane-unit decisions.
When a frame's unit status is unresolved, lift and projection withhold coordinates.

Callers matching `SketchConstructionCertificateStatus` exhaustively must handle
`UnresolvedPreflight`. Its attached rows identify the outstanding obligations.
A proved violation or invalid reference takes precedence as `InvalidPreflight`.
An intentional reference-only row can accompany a certified construction when
the active residual rows are nonempty and all are proved satisfied.

Recompute reports containing active projected point-pair distance, point-line
distance or segment-length ranges with both bounds omitted. Lowering now
validates their workplane and operands before reporting a reference-only row.
A stale reference can therefore make construction lowering incomplete. For a
valid unrestricted range, retained form extraction reports `ReferenceOnly` with
an empty form list. Explicit reference dimensions still emit only provenance.

## Integer rounding near zero (2026-12-02)

`Real::round_certified` and `trunc_certified` can now return zero when a
symbolic value has undecided sign and its enclosure lies strictly inside
the corresponding rounding interval. If that enclosure check observes an
abort request, handle `Problem::Cancelled` before retrying. An enclosure
that reaches a rounding boundary can still yield `Problem::Exhausted`.
`fract_certified` propagates the truncation outcome.

## Closed-range ordered-field root isolation (2026-12-02)

Recompute saved Bernstein root lists if the coefficient field could decline an
endpoint or split-point sign. Earlier successful lists could omit a boundary
root. When the bounded isolator returns `CompleteFallbackRequired`, retry
with the complete ordered-field isolator or the caller's exact fallback.
This status can also arise when the range order is undecided. A certified
reversed or zero-width range still yields `InvalidInterval`. Cancellation
observed before the report is returned yields `BudgetExhausted` with an empty
list.

## Standard SVG arc traversal and finite display output (2026-12-02)

A positive sweep flag now follows increasing angle in SVG user coordinates.
Older Hypercurve exports wrote the opposite flag for circular strokes. If an
older document still carries its native `data-hypercurve-path` attribute,
import and re-export it to regenerate the standard display path from the
stored center and traversal. For a standard-only file created by that exporter,
recovering the intended curve requires knowing its provenance. Ordinary SVG
files from conforming writers can be imported directly.

Small display coordinates may now use scientific notation to preserve their
finite binary64 value. Regenerate text or checksum baselines that depend on
the old spelling. An unrepresentable viewport extent now returns a geometry
error. A visible rounded rectangle whose positive corner radius underflows
the sampler now returns an unsupported-representation error.

## Diagonal traces against rectangular pads (2026-12-02)

Hyperpath now measures clearance from the finite diagonal centerline to the
pad rectangle. The previous test could flag a short anywhere inside the
trace's bounding box. The correction also applies to the inner rectangle of
a rounded pad and to rectangular pads rotated by a quarter turn. Exact
copper contact still counts as a short.

## PCB clearance witnesses and source-rule selection (2026-12-02)

Swept widths, pad extents, contour geometry and Specctra rule ordering now
require certified decisions under either predicate policy. Handle unresolved
construction and rule-selection errors. A width or clearance comparison can
return an unknown status even under `APPROXIMATE_512`. A crossed polygon with
consistent local turns now returns `BoardContourError::SelfIntersecting` from
the convex pad and board constructors.

On a rectangular board, a clear report can omit its optional gap when all four
edges pass but the closest edge cannot be identified. A violation carries the
margin of the edge that failed the check. Orthogonal-board trace checks compare
each edge against the required distance.

## Inclusive PCB layer counts (2026-12-02)

`PcbViaStack::spanned_layer_count()` and `ViaLayerSpanReport::shared_layers`
now use `u32`. Callers storing these counts must allow 65,536 for the inclusive
span from layer 0 to layer 65,535. Individual layer identifiers remain `u16`.
A transition report is bounded by its validated `u16` board layer count, so its
`spanned_layers` field still fits in `u16`.

## Certified via fabrication inputs and margins (2026-12-02)

Hyperpath and HyperDRC report an unknown annular ring when the minimum sign
or the land margin is unresolved. Exact equality at the required margin still
passes. Via and circular-pad constructors require a certified nonnegative
diameter even when the caller permits terminal approximation.

Exhaustive matches on Hyperpath's `ViaFabricationError` must handle
`PolicySignUnresolved`. It means the supplied thickness, minimum ring or
aspect-ratio limit could not be validated. Once the inputs are valid, an
undecided aspect or ring comparison remains visible in the fabrication report.

## Exact zero in dyadic sums and translated affine images (2026-12-02)

For nonempty dyadic intervals, adding the singleton zero or subtracting it
copies the other operand on its stored grid. Subtracting an interval from
zero reflects the endpoints. A seven-bit mantissa now fits a seven-bit stage
limit and fourteen work units for either operation. A nonsingleton that
contains zero still participates in ordinary interval arithmetic.

A rectangular affine map applied to a translated zero-dimensional unit now
charges once for copying the translation. An empty parameter restriction
still yields an empty image, including for zero-dimensional sources.

## Dyadic half projections and contraction budgets (2026-12-02)

At exponent `i32::MIN`, dyadic midpoint and radius enclosures now reserve
three work units per bit of the maximum endpoint magnitude plus its carry
bit. A half-step projects to its two adjacent grid points, including for a
negative midpoint. A 2,049-bit endpoint therefore fits a 2,050-bit stage
limit and 6,150 work units per projection.

The nonempty 0×0 contraction margins return representable scalar one with
zero dyadic work. For positive dimensions, `identity_minus` negates each
off-diagonal interval on its stored grid. Callers can now reflect a
seven-bit dyadic entry with a seven-bit stage limit.

## Cartesian reduction and single-axis selection budgets (2026-12-02)

Dyadic one-norms start with the first absolute coordinate or matrix entry
in each sum. Both induced norms of a nonempty matrix with zero rows or
columns now return zero without spending scalar work. In one dimension,
a logarithmic measure copies the signed diagonal and a dominance margin
takes its absolute image. For example, the measure of the one-entry matrix
`[-127, 3] × 2^-100` now fits a seven-bit budget with fourteen work units.

`IntervalVector::widest_axis` returns index zero for a nonempty one-lane
box without measuring its width. Callers that also need the exact distance
can request `widths` with the budget needed to construct it. Empty boxes
still have no selected axis.

## Affine projection from a zero-dimensional box (2026-12-02)

For a nonempty matrix with zero columns and the unit parameter box,
`IntervalMatrix::affine_enclosure` returns an accounted copy of the
translation. This also applies when projecting an `AffineMap` on that
box. Callers tracking dyadic work now pay only for copying the translation
coordinates. For example, the constant point `127 × 2^-100` can be
projected with a seven-bit budget. An empty parameter box still has an
empty image.

## Coarse tangent and cotangent enclosures (2026-12-02)

Hyperinterval can now complete finite tangent and cotangent images on the
grid with exponent `i32::MAX` when the certified quotient magnitude fits
in the first cell. For example, tangent maps `[0, 1]` radians into the
closed dyadic enclosure `[0, 1] × 2^i32::MAX` with complete domain
coverage. Materializing the scaled divisor previously exhausted the
size budget. Callers that track deterministic work can observe a lower
debit on coarse grids. A rounded pair of rays that covers the entire
line still carries partial coverage when the source crosses a pole.

## Finite projection of Bézier spans and procedural parallels (2026-12-02)

Chord acceptance now includes the distance from the represented span to
the actual binary64 vertices. Previously a straight span at height
`2^54 + 1` could project to height `2^54` with a requested error of 0.25.
Large finite arches could lose their curvature when binary64 squares overflowed.

A caller can receive more vertices or a typed evaluation blocker where a
projection previously succeeded. Reaching the 32-level subdivision limit
reports `BudgetExhausted`. For the horizontal example, a tolerance of one
admits the two rounded vertices. A larger tolerance changes the requested
display accuracy. The retained curve is available for exact operations.

Exact-scalar `flatten_certified` and `segment_certified` report
`BudgetExhausted` on reaching the caller's subdivision depth limit.
Code that handled this case as `Unsupported` can retry with greater depth.
The returned certificate reports the depth actually used. Hypergraphics
exposes `segmentation_certainty()` on curve line meshes and on each region
loop's line evidence. It distinguishes a strict chord decision from one
that consumed the 512-bit terminal.

## Exact SVG replay of circular Béziers and finite source charts (2026-11-30)

A standalone rational Bézier path with retained circle evidence now uses the
version 4 graph. A rational quadratic with affine controls uses existing
tag 31. A homogeneous Bézier uses tag 43, including after degree elevation
or as the source of a point or parallel. The record carries native controls,
the center and squared radius. Replay requires a positive squared radius and
proves incidence over the whole parameterization before attaching the circle.
Tangent contacts require separate construction evidence.

Tag 32 still requires an ascending nonempty subrange of the unit interval.
Replay now preserves its original source parameters even when both endpoints
are rational. Tag 44 carries the same source, bounds and traversal for a
general finite chart. Replay checks order and rational denominator validity
over the entire selected interval. Older readers reject the new tags.
Previously written version 3 paths remain readable with the geometry and
evidence their bytes carry.

## Hyperlimit performance atlas receipts and fixtures (2026-11-30)

Regenerate timing and resource baselines for the predicate atlas. Direct,
prepared and binary64 reference determinant sweeps now use the same sites
and frame at a given magnitude. The two trigonometric policies share
source parameters. Sequential and parallel batches use the same cases.

A decision’s diagnostic gives its native certainty. A completed batch
counts exact, filtered and approximate decisions. An incomplete batch
retains its size and largest stopping stage and identifies its first
unresolved case. Grid cells retain the shared atlas format, which has
no text slot for these diagnostics. Reciprocal errors retain the native
scalar failure or the unresolved predicate reason.

The homogeneous intersection and incidence series now require a certified
nonzero projective tuple. Points at infinity remain admissible. Halfspace
feasibility includes strict membership replay of the returned witness.
Segment–plane crossing includes strict validation of the retained event.
Binary64 lattice coordinates and lengths require exact representability,
including at subnormal magnitudes.

## Hypersolve performance atlas fixtures and outcomes (2026-11-30)

Regenerate baselines for root separation, Mignotte coefficients, polynomial
degree, affine rank and budget-scope overhead. Earlier close-pair points at
exponent `k` measured a gap of `2^-(k+1)`. The degree-eight Mignotte
coefficient sweep now has its own operation and reaches `a = 2^128`.
The three scope-overhead series use identical polynomial coefficients at
each degree. Monic arithmetic fuzz samples report a rootless operand during
setup. The expression series formerly labeled `balanced product tree` is
`balanced sum of products`. Expression magnitudes count construction steps.
The symbolic derivative resource series retains its output tree.

A modular coprimality success now requires a certificate. Shared-factor
indications appear with the reason `CommonFactorLikely`. Root-refinement
points require the advertised width or an exact point witness. Taylor
construction, solver refusal and budget exhaustion now carry reasons in
the report. Timing and resource comparisons should use matching fixtures
and completion criteria.

## Hypercurve circular straight-skeleton trajectories and terminal pairs (2026-11-30)

Callers inspecting a trajectory or graph arc should handle a line at a
persistently tangent line–circle or circle–circle junction. Splice-generated
circle pairs now report the conic family obtained from their moving equations.
A contact between concentric circles of different signed radius intercepts can
last just one instant and supplies no vertex trajectory.

Two circular arcs bounding a lens or crescent can now produce a complete
skeleton in either traversal direction. At their terminal contact both
indexed supports appear on the node. A neck closure with surviving disks
still reports a blocker. Exhaustive matches on `StraightSkeletonBlocker2`
must handle `GeneratedTerminalPairRequired`, which carries the lineage of
both surviving supports when either came from a splice.

All five contour skeleton queries check the stored circle radius and both
endpoint incidences. A proved mismatch returns `RadiusMismatch`. If strict
incidence remains unresolved, the graph result identifies the source edge
and the event and trajectory queries return the predicate blocker.

## Hyperdynamics atlas results (2026-11-30)

Regenerate resource baselines. A measured job now retains its successful
output through the shape read, including one box for type erasure. Heap and
timing results reflect that lifetime. Sensitivity results report the step
count, configured series terms and whole-horizon derivative matrix bits.
Affine-noise steps report the retained program order. Sweep and fuzz errors
identify preparation, proposal or certificate failures.

The one-dimensional Lorenz-96 series now evaluates the periodic field
`x′ = 8 − x`. The series formerly named `Van der Pol, default 16384-bit policy`
is now `Van der Pol, default scalar-bit limit`. It keeps the atlas graph and
scalar work limits and changes the scalar size limit for the timed call.
WASI Preview 1 can run the atlas with finite counters. The CLI reports when
the host cannot start its cancellation worker.

## Hypercurve span endpoints and performance atlas results (2026-11-30)

Promoted spans and parameter components retain the authored values at local
zero and one, including descending charts and independently supplied radical
knots. Endpoint queries and affine transport can reuse those expressions.
Affine restriction and same-chart preimage intersection reuse surviving local
cuts. A newly introduced clipping bound can still require an inverse affine
map and certified ordering decisions.

Regenerate Hypercurve atlas reports before comparing seeded placements or
offset distances. The irrational series now guarantees irrational sine and
cosine. Offset ratios record the actual dyadic inputs and refer to the radius
at the vertex. Intersection resource counts include collapsed-image parameter
components. Fixed-contact and point-location recipes report a fixture error
when the geometry disagrees with the expected answer. On threadless hosts,
guarded recipes report the unavailable cancellation worker.

## Hyperinterval membership and atlas reports (2026-11-30)

`RealBall::classify_point` checks both source cancellation flags around
symbolic refinement. An observed request returns `EnclosureUnavailable`.
Clearing the request allows a fresh call. An exact rational displacement
settles closed-ball membership directly at every grid exponent.

Hyperinterval atlas consumers can read domain coverage and ball membership
from a successful sweep or fuzz point's diagnostic slot. A completed
classification can report `Unresolved`. A failed interval operation retains
its native error. Resource shape counts the nonempty output components or a
scalar. Grids retain the harness's existing status and shape format.

The operation formerly labeled `log and exp near their fixed points` is now
`log near one and exp near zero`. The real-ball series formerly labeled
`classify nearby point` is now `classify independent rational point`.
The harness seeds fixtures by operation and series name, so regenerate those
series when comparing revisions. The ordered rational interval series now
draws the upper endpoint in (2, 8) and the lower endpoint in (1/2, 2).
Preconstructed IEEE enclosure series have empty axes on unqualified targets.
Native proposal and direct conversion series still run there.

## Hypercircuit nonlinear solves and atlas coordinates (2026-11-30)

`solve_piecewise_linear` still selects the first certified, uniquely solved
region in enumeration order. `alternative_regions` now counts additional
regions with that same complete voltage and branch-current vector.
Use `distinct_state_regions` for regions yielding another equilibrium and
`singular_regions` for systems the linear solver could not classify.
`candidates_tried` is the one-based position of the selected region.

Update exhaustive matches on `PiecewiseLinearSolveError` for
`LinearRegion`, `IndeterminateInterval`, `IndeterminateStateEquality` and
`CombinationCountOverflow`. A linear failure retains its region index and
underlying `CircuitError`. A singular region can admit a continuum. When
every nonsingular candidate is excluded and a singular region remains, the
solver reports the first singular system. `NoConsistentRegion` now requires
a proved exclusion in every region.

A retained Shockley instance must bind its model's first two pins as anode
and cathode, with exactly two bound pins. Supply distinct component IDs when
calling the raw Newton solver. Undecided parameter signs use
`IndeterminateComparison`. Recompute stored binary64 tangent coefficients
when comparing replay history across versions. Small forward and reverse
currents now use the cancellation-resistant exponential difference.

Regenerate Hypercircuit atlas baselines for node and component counts and
irrational coefficient series. The unary hierarchy series now has a separate
scope-depth axis. The replay series records setup failures, and the aggregate
board series requires the requested layer images to complete.

## Hypercurve retained wavefront edges and branch selection (2026-11-30)

A closed `CurvePath2` can now pass a generated edge to `straight_skeleton`
when its complete traversal has a certified line or circular-arc image.
Graph indices refer to the input path order. A restriction of one native
circle can cross internal rational chart boundaries. Its major or minor
sweep and its direction survive `native_segment` and `native_image`.
Use the source curve for queries in the original parameter chart.

Update exhaustive matches on `StraightSkeletonBlocker2`.
`UncertainCurveFamilyReduction` carries the original `reason` alongside
`curve_index` and `family`. `AmbiguousWavefrontBranch` means two moving
intersections depart from a common tangency without a selected side.
The same blocker applies when a circle starts at zero radius and the
recorded point supplies no radial direction. A graph that requires either
choice has no completed skeleton.

## Hyperpath directed offsets and atlas inputs (2026-11-30)

Recompute circular offsets made with `offset_cardinal_arc` or
`offset_explicit_arc`. Left and right now follow traversal in Cartesian
coordinates for lines, Béziers and both arc carriers. On a counter-clockwise
arc, left decreases the radius. On a clockwise arc, right decreases it.
Swap the side argument in callers that require their previous radius choice.

An undecided inward radius or squared Bézier speed now returns
`PredicateUnresolved`. A certified zero-distance Bézier sample retains its
source point even at a stationary parameter. For positive distances inspect
`offset_point` for the normalized witness.

Regenerate Hyperpath atlas baselines for Bézier emission, common-chord arcs,
geometry sizes and clearance certification. The previous common-chord fixture
remains available as `nested displaced half-arcs`.

## Hypermesh convexity on shared vertex arrays (2026-11-30)

Recompute convexity results for meshes whose position table contains unused
points, including bounded meshes materialized from a multi-root Boolean.
`certify_convex_mesh` now tests vertices used by the selected surface.
Previously a point belonging only to a different root could produce
`NonConvexInput`. Callers requiring containment of additional points must
test those points against the supporting half-spaces separately. Minkowski
validation now identifies an open, degenerate or unbalanced right operand as
mesh index 1, including when the left operand is empty.

Use `TriangleMesh::try_from(batch)` when exactly one finite result is required.
Handle `HypermeshError::ExpectedSingleBooleanOutput { actual }` in exhaustive
matches. A single bounded empty root succeeds. Multi-root callers can continue
to consume the ordered rows with `BooleanMeshBatch::into_triangle_meshes`.

## HyperBRep planar face boundary contacts (2026-11-30)

Update exhaustive matches on `FacePairTrim` for `PlanarBoundaryContact`.
Two closed faces can share a corner or an edge while their regularized
area intersection is empty. Previously, contained tensor/plane pairs
and coincident planar pairs with no splitting traces could report
`NoContact` in this case. Recompute stored contact classifications.

Use `parameterized_on` to select the source plane that lifts the report's UV
points to space. Each paired parameter belongs to its reported boundary
curve, in face argument order. Shared ranges retain traversal and endpoint
inclusion. Inspect `CoincidentFaces` separately for partition traces along
extended supports. A regularized solid intersection can still be empty.

## HyperBRep contained-face partitions (2026-11-30)

Recompute any direct `partition_contained_face_by_plane_region` result for
which the caller assumed coplanarity from a projection or a shared rim.
A parallel offset cutter could split a tensor even when the faces were
provably disjoint. The operation now checks that the tensor has the
cutter's supporting plane. Inapplicable inputs return `Ok(None)`.
Use `intersect_faces` to query a transverse section.

## HyperBRep model bounds and disjoint Boolean results (2026-11-30)

Recompute saved model bounds and any disjoint Boolean decisions derived
from them. A trimmed face can extend beyond all its edges. In particular,
a tensor-capped solid could incorrectly report an empty intersection with
a block entirely inside it. A whole spherical sheet could return no box.
The revised query includes bounded carriers used by faces. Its box may
extend beyond the trim. Use exact intersection or classification to
decide material overlap when boxes intersect.

Regenerate HyperBRep atlas reports for the four-vertex concave profile,
cap edits and area, archive encoding, bounds and incidence. Encoding now
keeps the complete JSON through heap observation. Predicate workloads
check and retain the native results. Model coordinate shape is unavailable
when any vertex has only a selected representation.

## Hyperlattice shared-scale facts and atlas results (2026-11-30)

Point and vector shared-scale constructors return `None` for arrays longer
than 128 coordinates. Callers that retain the coordinates can still use them
without a shared-scale packet. Discard previously stored packets for larger
dimensions. Their masks could assign multiple lanes to one bit.

Regenerate Hyperlattice atlas baselines that include irrational inputs,
projective intersections, orientations, structural facts or failure counts.
The irrational generator now always selects a nonsquare rational radicand.
Dependent plane equations report that they have no unique projective line.
Orientation timings include the check against the fixture's exact sign.
Arithmetic failures retain the native cause, and resource runs keep the
complete matrix fact packet through observation.

## Cartesian interval partition budgets and atlas results (2026-11-30)

Existing `bisect_axis` callers keep the same closed children and typed
failure interface. Recompute recorded work counters that include a box
partition. The split axis now uses the scalar `DyadicInterval::bisect`
cost, and each child still pays for its copies of the other lanes.

Regenerate Hyperlattice-interval resource reports before comparing them.
The atlas now measures the returned value through its lifetime, including
the box used to store its concrete type. A failed sample identifies
fixture preparation or evaluation. The narrow series is named
`narrow (one source step)`. Series labels seed the fixture generator,
so the renamed series draws a different deterministic stream. The
Krawczyk shape sweep now varies the coefficient perturbation in A = I + E.

## Hypertri circuit flips and topology replay (2026-11-30)

Recheck saved bistellar flip decisions before replay. Supply the complete
set of cells sharing the disappearing face. The replacement face must be
absent and the two sides must triangulate the same affine circuit. A
cospherical tie still permits either valid triangulation of that circuit.

Decoding a `TriangulationD` or its Delaunay-labelled wrapper now runs the
same combinatorial validation as construction. To inspect malformed stored
tables, decode the underlying `TriangulationDataStructureD` and call
`validate_combinatorial_report`. Geometric validation remains a separate
operation with an explicit predicate policy.

## Hyperpack one-bin search and replay (2026-11-30)

Recompute stored infeasibility decisions from the face-origin search. A
capacity violation remains sufficient, but exhausting candidate origins in
a fixed order could miss a feasible packing. The revised solver uses its
remaining nodes to explore pairwise axis separations. A small node budget
can therefore return `Unknown` where an older run returned `Infeasible`.
Read the new `ExactSearchReport3::blocker` field for the item limit, node
limit or unresolved predicate. Update report literals and exhaustive
destructuring to account for this field.

Construct positive extents with `AxisBox3::new`. One-bin search and
feasibility replay now check public extents on entry, even when no items
are placed. Handle `PackError::NonPositiveDimension` for a zero, negative
or uncertified extent, and `PackError::DuplicateItem` for repeated ids.

## Hypercurve signed bulges, finite similarities and exact SVG paths (2026-11-29)

Reflections now reverse a circular arc’s retained bulge along with its
clockwise flag. This corrects signed areas of reflected contours. Primitive
and string transforms retain the same directed arc evidence. Transforming
an unchecked string checks its source junctions before sharing endpoints.

`Similarity2::try_from_f64_affine` tests the determinant, column dot
product and difference of squared column lengths against the supplied
absolute tolerance on the exact binary input values. This can change
admission at a rounding boundary. Representable uniform scales through
`f64::MAX` can be projected without overflowing an intermediate sum.
Call `try_from_real_affine` to require that an authored matrix is itself
a similarity.

Version 3 SVG path import now requires strict proof of the joins between
authored curves, including inside a provisional scope. Match
`SvgError::Exact` to distinguish a disconnected path from an unresolved
predicate. The native curve reader used by versions 3, 4 and 5 also
preserves constructor failures and checks a stored bulge against the
arc’s center and direction. An older record with contradictory arc data
can now fail with `InvalidArcSweep`. Re-export from the original geometry
after reapplying the corrected reflection.

## Hypercurve unchecked contour junctions (2026-11-29)

Use `Contour2::try_new` to check adjacency and closure at construction.
With `Contour2::new_unchecked`, straight-skeleton queries, area and first
moment, point queries, intersection and subdivision, collinear merging,
native region admission and finite-ring projection check those junctions
before consuming the closed boundary. Successful exact checks are reused.
A contour materialized from a provisionally connected region loop retains
the junction policy. Reusing that evidence in a provisional operation
records its qualification again. Strict use requires a strict proof,
including when another caller previously cached the area.

An empty segment list gives `EmptyCurveString`. A proved gap gives
`DisconnectedCurveString`. If exact junction equality is undecided, the
low-level diagnostic is `AmbiguousCurveStringConnection`. Operations
returning `ExactCurveResult` expose that ambiguity as a `RealSign`
blocker with the consuming operation. For an open path, use `CurveString2`
and its open-polyline projection.

## Hypervoxel logical cell counts (2026-11-29)

Aggregate count fields now use `u64` on every target. A depth-21 frame
represents 2⁶³ finest cells even when its SVO occupies a single node.
Use `usize::try_from(count)` at allocation boundaries. Physical node and
collection lengths still use `usize`. Dense whole-frame voxelizers return
`AddressOverflow` before traversal if their visit count exceeds `usize::MAX`.

Existing native-count constructors accept the same argument types. Use
`VoxelOccupancyInterval::from_logical_counts` for fallible construction
from unsigned 64-bit counts and `VoxelAggregateFacts::combine` for fallible
composition across frames. Counts must satisfy `definite <= possible <= total`.
The infallible convenience functions panic on invalid counts or an unrepresentable
sum. A zero-cell summary contributes no occupied cells or volume to its parent.

## Hypervoxel address validation and surface winding (2026-11-29)

Construct voxel addresses with `VoxelAddress::new` when accepting coordinates
from an external source. Segments, metric bounds and sparse, paged and SVO
cell access now reject out-of-range coordinates supplied through public fields.
Edit batches validate every address before applying the first replacement.

Exact surface triangles and OBJ preview triangles now wind toward the
source face's outward normal. Consumers that previously reversed triangle
winding to obtain outward normals should remove that reversal when using new
output. Face keys, split ordinals and the diagonal of each quad retain their
meaning. Two solids touching only at a vertex have separate surface fans
there. Meshing their combined grid now returns `InvalidSourceGeometry`;
separated components and closed cavity boundaries remain admissible.

## Hyperreal numeric text and square-extraction sizing (2026-11-29)

Use ASCII digits in each unsigned component of a rational or real literal.
Earlier arbitrary-width conversion paths sometimes accepted an extra plus or
underscore. For example, `1.2_5` could silently produce 41/40. It now gives
`Problem::BadDecimal`. Write `1.25` for 5/4. A single leading sign and the
optional sign of a scientific exponent still have their usual meanings.

Use `Rational::is_small_for_square_extraction` to query the symbolic
simplifier’s size hint. Use `perfect_nth_root(2)` to test for and obtain an
exact rational square root.

## Hyperevolution evaluator binding and uncertain hill-climb moves

In the unreleased 0.3.0 API, use `?` or match on the result of
`hill_climb_exact` and `evaluate_candidate_with_oracle` before reading the
report. `CandidateReportMismatch` carries the expected and returned IDs.
Correct a stale or misrouted evaluation at its producer.

Handle `HillClimbStopReason::UnknownComparison` when consuming a completed
scan. The last accepted incumbent remains available. A rejected or unknown
initial evaluation remains available in `final_fitness` with an empty
`accepted_reports` history.

The four pair counters in `DiversityReport` now use `u128`. Keep accumulated
counts in that type and use checked conversion at interfaces with a narrower
range. Population size and indices continue to use `usize`.

## Hyperevolution hill-climb history (2026-11-29)

Zero `tabu_memory` now retains only the current genome. Earlier versions
also excluded every previously visited genome at zero. Searches that
accept plateaus can therefore revisit an earlier state and reach their
step limit. For the previous full-history behavior use `usize::MAX`.
A positive limit retains that many prior genomes in addition to the current one.

## Validated dynamics certificate inputs (2026-11-29)

Supply integer dyadic mantissas (JSON integers or signed decimal strings)
and a JSON integer exponent. CAPD hexadecimal endpoints must be exact
finite binary64 values. Correct records retain their rational bounds.
Regenerate malformed records from the source adapter if validation previously
depended on mantissa truncation, floating-point rounding or a mismatched
solver label.

## Performance atlas scalar measurements (2026-11-29)

Resource reports now omit the shape of a scalar-based result when traversal
stops at the reader’s node limit. Treat `shape: null` as unavailable. Keep
a measured zero as zero and read callback success independently. Earlier
reports from affected readers can contain partial counts, depths and widths
without a truncation marker. Regenerate those reports for comparison.

The HTML index now links each counter registration separately, including
names that normalize to the same filename. Follow the generated index when
opening those pages. A zero resource value has no finite ratio as a
denominator and no longer produces a cliff or valley multiplier.

## Native execution coverage reports (2026-11-29)

With an explicit `CARGO_TARGET_DIR`, collect the five participating crates’
reports from `$CARGO_TARGET_DIR/coverage-reports/<crate>/`. The default
location remains the crate’s `target/coverage/`. Rebaseline comparisons
against the revised mapped-library line counts. Empty reports now fail.
[Source selection and participating crates](../scripts/coverage-lines/README.md)

## Hyperinterval grid admission and Taylor join budgets (2026-11-29)

The endpoints of a dyadic interval lie on every finer grid. Regridding to
an equal or finer precision now charges for two copies of the normalized
mantissas. Extremely fine requests can succeed with the same budget as an
equal-grid copy. A coarser grid still rounds both endpoints outward.

`from_grid_bounds` now charges the shared rational arithmetic budget before
checking endpoint order. An insufficient budget can return a size or work
error before reversed endpoints are diagnosed. A fresh sufficient budget
recovers the original validation result. Taylor joins likewise include the
parameter correspondence and both per-node tables in stage accounting.
Increase tight replay budgets to cover these operations.

## HyperSDF contour evidence (2026-11-29)

Exhaustive matches on `SdfDualEdgeRootEvidence` need an arm for
`ExactEndpointWithoutUniqueness`. The root point and parameter are
available, but the edge can contain additional zeros. Two zero endpoints
of a nonlinear restriction now give unknown coincidence evidence. The
crossing-kind field continues to describe the observed endpoint signs.

Handle `SdfDualContouringBlocker::UnresolvedCellInterior` when reading
cell and batch blockers. Equal-sign samples can surround an entire
component. A nonlinear cell without crossings now needs a certified
inside or outside result over the whole cell to pass this check.

An incomplete grid yields a structurally inconsistent preview mesh report
with no extracted geometry. For a full grid, `non_finite_output_count`
includes scalar inputs rejected during conversion to the backend’s f32.

## HyperSDF point evidence and grid reports (2026-11-29)

Point, gradient and normal reports now include the strict decisions used
to construct scalar operands. A report can therefore have stage `Refined`
even if its final sign is rational. A decisive CSG location remains
available when another operand prevents construction of the combined scalar.

Preview sign counts now put a missing or strictly undecided scalar sign in
`unknown_sign_count`. Lossy sample values remain available independently.
Grid construction can return `TooManySamples` or `TooManyCells` when
reservation of the output buffer fails. `SdfVoxelBatch::is_complete`
requires every in-range address exactly once, in any order.

## HyperSDF projection replay report binding (2026-11-29)

Exhaustive matches on `SdfProjectionReplayStatus` need an
`InconsistentReport` arm. A supplied classification with a different
point, contradictory classification fields or a different metric receives
that status. Undecided point equality and approximate signs produce
`Unknown`. To admit a projection on the zero level, check
`BoundaryCertified`.

`SdfProjectionReplayReport` has a new `evidence` field covering its replay
status. Struct literal constructors must supply it. Use
`Sdf::replay_projection_proposal` to classify against a retained source.
The lower-level `from_candidate_report` accepts a trusted classification
from the intended field and checks that it applies to this candidate.

## HyperSDF enclosure and differential evidence (2026-11-29)

Consumers of interval, cell and Lipschitz reports can now see `Refined`
when selecting a bound or mapping a cell used certified scalar refinement.
An undecided inverse-cell comparison returns its original refinement need.
Use the evidence's certainty to determine certification. The stage records
how the decision was reached.

Gradients and normals of sphere and slab primitives require a valid squared
radius or half-width, respectively. The same half-width requirement applies
to slab Lipschitz bounds. Check for an absent vector or bound with unknown
evidence when reading reports for unvalidated inputs.

## HyperSDF box queries and shader literals (2026-11-29)

Box and rounded-box queries accept either opposite corner first on each
axis. The public `min` and `max` fields in query reports preserve the
supplied corners. Read `interval.lower` and `interval.upper` for ordered
bounds on the scalar. Point classification now forwards an undecided
scalar branch's refinement request. Callers matching `Unsupported` should
also handle the specific refinement need in the evidence.

GLSL preview source may now use exponential notation. Numeric literals
round-trip the requested host float projection. Both precision settings
still emit a function with a GLSL `float` return type.

## Straight-skeleton input traversal and operation diagnostics (2026-11-29)

A path edge reduced to its endpoint chord must cover that chord continuously
and in order. Retracing now yields `StraightSkeletonBlocker2::SelfContact`.
Disconnected spline spans yield `CurveError::DisconnectedCurvePath`. An
isolated stationary parameter on a monotone span remains admissible. The
standalone Bézier line-image fit continues to describe the geometric image.

Straight-skeleton queries now attribute their errors to
`CurveOperation2::StraightSkeleton`. Downstream exhaustive matches on
`CurveOperation2` need an arm for this variant. Callers previously checking
`Offset` to identify skeleton failures should check the new variant.

Line collision scheduling can now report `UncertainWavefrontRelation` when
relative velocity or separation is undecided. For circle tangencies and
two-circle terminal events, center separation is checked before taking its
square root. Undecided separation yields `UncertainWavefrontRelation`.
Proved concentricity retains the degenerate-event diagnostic.

## Straight-skeleton trajectories and terminal support decisions (2026-11-29)

For a smooth join on one oriented circle, Hypercurve now returns the radial
line through the join and an affine wavefront time coordinate. Previously
all three line coefficients were zero. Equal signed radii at distinct
centers still give the perpendicular bisector with no affine time coordinate.

When a line wavefront needs to decide whether every surviving support has
an opposing coincident partner, an undecided pairing can now yield
`UncertainWavefrontRelation`. A proved partner settles an individual
support. A support with every possible partner ruled out proves that the
set is nonterminal.

## Normal-function window and integer beta indices (2026-11-29)

The windowed Hyperreal normal functions require an exact argument in
`[-10, 10]`. Values just outside that range that round to ±10 in binary64
now return `Problem::Exhausted`. Both endpoints are included. The same
check applies to standardized arguments, log tails and the bounds of
nondegenerate intervals. A stopped nonrational window check returns
`Problem::Cancelled` and can be retried. Equal interval endpoints still
give zero mass before window admission.

Positive integer beta formulas accept a final factor or binomial index
`a + b - 1` equal to `u64::MAX`. For example, `B(u64::MAX, 1)` now returns
the exact reciprocal. An index exceeding that limit still gives
`Problem::OutOfRange`. The index bound provides no practical upper bound
on the size of exact products.

## Homogeneous evaluation of zero equations (2026-11-29)

`evaluate_bivariate_homogeneous_polynomial` now returns `None` when its
three coordinates come from different retained fields, including for an
empty or all-zero coefficient grid. Embed the coordinates in one field
before evaluating. A zero equation in a shared field still returns that
field's exact zero.

## Recursive projective scalar admission (2026-11-29)

The public components of `RecursiveQuadraticProjectiveScalar` must belong
to one retained field, and the denominator must be strictly positive on
its selected sheet. Call `validate` when assembling a pair. A positive
denominator alone cannot establish field compatibility. Embed independent
presentations in a common field before assembling the quotient.

`order_to_real` checks denominator positivity before cross multiplication.
A nonpositive denominator produces a field invariant error. An unresolved
strict sign leaves the comparison undecided, including under the approximate
policy. Scalar and interval extraction return `None` when their field or
denominator requirements cannot be established. Hypercurve enforces the same
admission check when callers already have parameter bounds.

Handle the new `CurveError::FieldInvariant` variant in exhaustive matches.
Its source is the original `hypersolve::FieldInvariantError`. The modeling
category is `Geometry`, including when an exact curve operation supplies
additional context. Callers with a string-only topology diagnostic may
continue to use `CurveError::Topology`.

`rational_interval_bernstein_strict_sign` now withholds a sign for a raw
control pair whose lower bound exceeds its upper bound.

## Hypercurve scalar error sources (2026-11-29)

`CurveError::from(hyperreal::Problem)` now produces
`CurveError::Scalar(problem)`. Add an arm for this variant to exhaustive
matches. Callers can match a particular arithmetic failure or downcast
`std::error::Error::source()` to `hyperreal::Problem`. The existing
`Real(String)` constructor remains available for curve-level messages.
The display prefix for a converted scalar error remains `Real operation failed`.

In csgrs, `ValidationError::Scalar` now exposes the original problem as
its immediate source. Direct, curve, exact-curve and marching-squares scalar
errors report the same modeling category. Unknown zero and unknown certificate
map to `Undecided`. Exhaustion and cancellation map to `ResourceExhausted`
and can be distinguished by the typed source. Division by zero, negative
square root, NaN, infinity and dimension mismatch map to `InvalidInput`.
Other scalar problems on these paths map to `Geometry`.

## Finite triangulation with collapsed material (2026-11-29)

`triangulate_finite_rings` also validates hole rings when the material
collapses to fewer than three vertices during normalization. The result
is empty if every hole collapses. A nonfinite coordinate or a repeated
nonadjacent vertex still fails validation. A surviving hole has no material
owner and produces the new `CurveError::HoleWithoutMaterial` within the
subdivision error. Include this variant when matching `CurveError` exhaustively.

With Hypercurve's `triangulation` feature, failures returned by Hypertri now
use `CurveError::Triangulation`. The original `hypertri::Error` is available
through its payload and the standard source chain. This includes the native
reason when a hole cannot be connected to the material. Handle this variant
when migrating a match on the old text-only `Topology` diagnostic.

## Hypersolve ODE coefficient budgets (2026-11-29)

Callers with tightly sized graph budgets may now receive `WorkExhausted`
while reading or emitting initial lanes, or `SizeExhausted` when a
coefficient table exceeds the entry limit. For a completed order-d result
with n state lanes the output alone contains n(d+1) entries. At step k the
binding table contains k entries per binding. Other stage checks and
cumulative work charges also apply. Retry with an appropriate budget on the
same compiled source.

## Hyperreal interrupted comparisons (2026-11-29)

Use `Computable::try_compare_to_until` when the caller needs evidence of
order or equality. An interrupted numerical probe yields `None`. An exact
decision can still succeed while a root stop flag is set. The single-probe
`compare_absolute` uses `Ordering::Equal` for an inconclusive result,
including an interrupted sample or an unrepresentable guard precision.
Keep the requested stop asserted until the comparison returns.

`Real::qnorm` now propagates `Problem::Cancelled` when its numerical
probability or seed-cap comparison observes cancellation. Callers can retry
with a cleared control. An ordinary unresolved domain comparison can still
return `Problem::Exhausted`.

## Hyperreal native reciprocal admission (2026-11-28)

For a defined `Computable` whose nonzero condition still needs proof, call
`inverse_until(min_precision)` and handle `DivideByZero`, `UnknownZero` and
the new `Problem::Cancelled` category. For cancellation, use a root abort
flag that stays asserted until the attempt finishes. A finer precision floor
can help an unresolved attempt. Callers of the existing `inverse` constructor
remain responsible for proving its nonzero precondition.

## Hyperreal sign decisions (2026-11-28)

Replace `Real::best_sign` with
`value.certified_sign_until(min_precision)`. Match `CertifiedRealSign::Known`
to consume a sign and its certificate, and propagate `Unknown` or retry with a
finer floor. Zero is represented by a known `RealSign::Zero`. The legacy method
used a floor of -2000 on the computable basis. The certificate-bearing API also
consults structural evidence, so the two queries can take different paths.

## Performance atlas resource outcomes (2026-11-28)

Resource objects in `perf-atlas/1` now include a Boolean `succeeded` reporting
the measured callback's outcome. A series or fuzz row can have status
`memory-ceiling` with either outcome. Consumers that count completed work
should read the new field and handle older records where it is absent. In an
older series or fuzz row, a recorded failure reason establishes failure.
A reasonless historical heap stop has an unknown outcome. Grid readers should
also account for older writers that emitted a false error flag for every heap
stop. Compare the recorded peak with the report's peak ceiling to identify
these historical cells.

## Hyperreal product-sum dimensions (2026-11-28)

`Real::sum_products` now returns `Problem::DimensionMismatch` for unequal
slice lengths, instead of `Problem::ParseError`. Update matches that handled
this arithmetic shape error as a parsing failure. The new unit variant is
appended to the existing non-exhaustive `Problem` enum; existing variants
retain their order.

The shape check still precedes scalar arithmetic. An empty slice paired with
a nonempty slice is invalid even when every supplied value is zero. Two empty
slices remain valid and return exact zero; all equal-length sums retain their
existing behavior. No scalar or geometry serialization format changes.

## Hyperdynamics affine-noise endpoint remainders (2026-11-27)

`FlowNoiseEvolutionOptions` and `FlowNoiseRequest` have a new `remainder`
field.
- **Default.** `FlowNoiseEvolutionOptions::default()` now uses
  `TaylorRemainder::Adaptive`:
  - The cheap mean-value form is kept where, for every output, it is at most
    1/16 of the polynomial's range.
  - Otherwise it is intersected with the order-two (Lagrange) bound.
  - The intersected remainder fits inside both bounds. The mean-value-only
    path has no width guarantee relative to `Lagrange`. The reported flow
    benchmarks measured endpoint widths up to about 1.4% wider and speedups
    of 2–3.5× on long horizons.
- **Reproducing earlier outputs.** Set `remainder: TaylorRemainder::Lagrange`.
- **Struct literals.** Literals of either type must name the field.
  `Default::default()` gives `Lagrange` for the field itself. Since 30 December,
  serialized values must specify the field.

## Hyperdynamics trajectory Taylor and QR defaults (2026-11-26)

Two Hyperdynamics defaults changed. Both alternatives remain available, and
every result is still certified, but exact enclosures and frame choices can
differ from earlier runs.

- `FlowTaylorCoefficients::default()` is now `Recurrence`. Programs from
  `flow_taylor`, including those prepared by the adaptive controller and QR
  evolution, enclose step coefficients with Hypersolve's Taylor-mode ODE
  recurrence. To reproduce earlier exact outputs, call
  `program.with_coefficients(FlowTaylorCoefficients::Formulas)`.
- `QrProposalPolicy::default()`, and therefore
  `QrEvolutionOptions::default().proposals`, is now
  `Backoff { maximum_interval: 16 }`. Deferred windows report `deferred()`
  and have no `comparison()`; read `choice()` instead. Set
  `proposals: QrProposalPolicy::EveryWindow` to compare every window as
  before. Since 30 December, serialized options must include `proposals`.

## Exact work-budget receipts (2026-11-23)

`hypersolve::work_budget::BudgetExceeded` (re-exported by Hyperbrep and
Hypercurve) now has private fields. Read it through `kind()`, `limit()`,
`used()` and `requested()`. The counts are `u64` and exact on every target.
Previously, on 32-bit targets, a coefficient-growth denial saturated its bit
limit and observed bit length at `usize::MAX`, so a limit or observation above
4,294,967,295 bits was reported only as a lower bound.

Replace `error.limit` with `error.limit()`, and likewise for the other fields.
Comparisons with `usize` counters need a conversion, for example
`u64::try_from(usage.refinements)`. Replace a struct literal with
`BudgetExceeded::new(kind, limit, used, requested)`, which returns `None` for
counts no denial reports: a unit-kind request that fits its remaining
allowance or exceeds `usize`, a cancellation with a nonzero limit or use, or a
coefficient observation that does not exceed its limit.

Equality, `Debug` text and `Display` text are unchanged where the counts fit
`usize`. On 32-bit targets, a coefficient-growth message above that range now
states the exact limit and observation instead of "exceeded a limit of at
least 4294967295 bits". The receipt keeps its size on every target, and
`Option<BudgetExceeded>` stays the same size as the receipt.

## Hypersolve domain certainty (2026-11-20)

This repairs a domain
preflight bug that discarded `PredicateOutcome` certainty and could report an
approximate equality as `CertifiedValid` or `CertifiedInvalid`.

`DomainCheckStatus::Approximate { valid, stage }` now preserves that answer with
its `Certainty::Approximate` qualification and predicate escalation stage.
Exhaustive status matches must handle the added variant. It is neither an exact
proof nor an undecided predicate. Exact and filtered decisions keep their
existing certified variants; strict uncertainty and evaluation failures keep
their existing variants.

Approximate checks are excluded from the certified, unknown and failure
counters. `CandidateDomainReport::approximate_checks()` counts them on demand;
adding this value to the four stored status counters accounts for every check
returned by the preflight. `all_checks_certified_valid()` and
`has_certified_invalid_domain()` continue to query proofs, so a qualified
approximate answer cannot make either query true on its own. Callers needing
an exact domain proof must not consume the approximate `valid` flag as one.

No function is renamed, and these reports have no native or serde codec to
migrate. Expression traversal and lower-before-upper predicate order are
preserved.

## Dense linear proposal failures (2026-11-20)

`hypersolve::LinearSolveError` adds `NonFiniteInput` and
`NonFiniteArithmetic`. Exhaustive matches must handle both. NaN or infinite
coefficients, residuals and numerical options fail as input errors; finite
inputs whose arithmetic becomes non-finite fail before publishing a proposal.
The numerical adapter still returns lossy proposals, not exact rank or
convergence certificates. Existing dimensional and finite singularity errors
retain their meanings.

`ConvergenceReason` adds `NonFiniteLinearInput` and
`NonFiniteLinearArithmetic` to preserve these diagnostics through the nonlinear
solver. These carriers have no native serialization format. Finite successful
steps retain their existing receipt and operation order.

## Hypervoxel field-envelope admission (unreleased)

`FieldEnvelopeFacts::from_envelopes` now checks every component's exact endpoint
order and verifies that each tensor's `rows * cols` matches its component count
without overflow. Reversed components and malformed tensor storage return the
new `HypervoxelError::InvalidFieldEnvelope` variant. Exhaustive error matches
must handle that variant. A scalar comparison that cannot certify order still
returns `UnknownScalarOrdering`; it is not treated as invalid or certified.

This corrects earlier false certification of malformed public records, including
first envelopes and records whose incompatible shapes would otherwise skip
merging. Valid incompatible shapes still produce an unknown aggregate; absent
envelopes remain an absence report. Valid zero-dimensional products remain
supported. Public source fields remain writable, so each aggregation validates
the current values. The infallible arithmetic methods on the public scalar/ball
records are outside this aggregate-boundary repair.

## Unsigned voxel occupancy counts (unreleased)

Hypervoxel preserves the full unsigned range when converting logical occupancy
counts to exact fractions. On 64-bit targets, a filled depth-21 compressed
subtree now reports occupancy 1 rather than -1. Counts, certainty, and public
method signatures are unchanged. Valid lower-count inputs retain their exact
results; zero total still reports an unknown unit interval. This fixes count
conversion, not validation of inconsistent count triples or public mutations.

## Cancellable publication check (2026-11-21)

`hypersolve::work_budget::with_cancellable_budget` checks cancellation once
more after its callback returns, before publishing the result. Previously, a
callback that cancelled its token without reaching another instrumented unit
or exhaustion check could return `Ok(value)`. It now returns
`BudgetExceeded { kind: WorkKind::Cancellation, limit: 0, used: 0, requested: 0 }`
when the final check first observes that request. An earlier resource failure
retains its original reason and counters.

Callers must handle the outer resource result before consuming the callback's
value and use a fresh token for retry. The callback still runs when its token
was cancelled before entry; cancellation remains cooperative. This change does
not preempt uninstrumented work, undo callback side effects or establish a time,
heap or total-work bound. Cancellation after the final check may still race
with successful publication. Ordinary `with_budget` behavior is unchanged.
The same final check governs Hypercurve's `evaluate_with_cancellable_budget`,
so a cancelled value cannot escape that boundary as a successful `Provisional`.

## Parallel-normal circle and contact SVG replay (2026-11-11)

Version 4 and 5 graph metadata adds tags 41 and 42 for a selected
parallel-normal circle frame and its selected normal contact. The circle
retains the exact source parallel, selected center parameter, signed radius
and traversal convention. Its regular source frame is rechecked, including
denominator and tangent guards; the center locus may have a cusp or collapse.

A contact retains the other exact source parallel, its original selected
parameter, signed radial distance and angular location. Import re-establishes
the joint center relation through the existing parallel-pair and component
authorities, including continuous and point-image correspondences. Strict
source-tangent signs establish the retained semicircle and angular location.
Serialized selectors and endpoint labels are inputs to those proofs. They are
never accepted as proof by themselves. Original source and parameter identities
are retained after validation.

Older readers reject the added tags; existing graph records remain readable.
Byte and dependency-depth limits remain explicit. General circle-frame replay,
arbitrary operation closure, total arithmetic work, memory and cancellation
remain separate qualification targets. The maintained original full NURBS
fillet witness and its requested-approximate companion exercise the finite
extension; per-source execution results live in the admission receipts.

## Selected rational SVG range replay (2026-11-10)

Version 4 graph metadata adds tag 40 for a retained rational source range.
The record references the exact native rational source, ordered parameter
endpoints, both original endpoint point definitions and traversal. Import
validates every reference, proves an ascending nonempty domain, excludes
source poles and checks each endpoint against the source at its parameter.
The range contributes one dependency level to the existing point-definition
depth limit. Older readers reject the added tag. Existing graph records remain
readable.

Standalone retained Bezier pieces now select the graph codec and its existing
tag 32. Their native source chart and algebraic trim parameters survive replay.
Newly supported standalone paths therefore use version 4 metadata. Applications
that compare deterministic bytes should also validate the exact geometry.

The named generated NURBS trims replay in a fresh process before exact inverse
queries on their authored spans. At that checkpoint, generated circles using
retained normal frames required the additional replay support described above.
Extension bytes and dependency
depth have explicit limits. Total arithmetic work, memory and cancellation
remain separate open resource contracts.

## Hidden SVG path validation (2026-11-10)

SVG paths hidden by display, visibility or opacity now require a `d` attribute.
For a standard path, the importer checks the complete command grammar before
selecting empty geometry. For a native path, it checks the declared extension
version, decoding limits and exact definitions. Invalid syntax and metadata
now surface as typed errors through both Hypercurve and the CSGRS SVG adapter.

A valid hidden standard path selects empty geometry, including an authored
noncircular elliptical arc. Native metadata remains authoritative when the
document supplies it. The hidden path is excluded from fill and stroke
construction after validation.

## Exact unrounded SVG rectangles and validated empty selection (2026-11-09)

Rectangle `x`, `y`, `width` and `height` now retain exact decimal/scientific
values and exact endpoint sums for unrounded boundaries. Missing or exactly
zero nonnegative corner radii select four native lines, including when just
one radius is zero. Positive dimensions such as `1e-400`, distinct extents
above `2^53`, and finite source attributes whose exact sum exceeds binary64
remain native geometric data. Native SVG export still requires its existing
finite display projection; native construction does not impose that limit.

Dimension positivity and corner-radius nonnegativity are checked exactly.
Negative tiny radii that previously rounded to zero now return
`SvgError::MalformedInput`. Hidden or unpainted rectangles validate all required
attributes before successful empty selection. Valid hidden rounded rectangles
remain empty without requiring sampled geometry to be materialized, including
otherwise overflowing or underflowing intermediate floating calculations.

Valid visible rounded rectangles whose dimensions underflow or computed bounds
overflow the legacy binary64 sampler now return `SvgError::Unsupported`, retained
as SVG unsupported by the root adapter. They previously returned malformed-input
errors. This records a representation gap; it does not complete analytic
rounded-rectangle support or authorize source approximation.

This intentionally corrects previously rounded geometry and invalid-input
admission. Public signatures, codec versions, fill rules and arrangement
authority are unchanged. Visible nonzero-radius rounded rectangles retain their
existing sampled calculation; analytic rounded/circle/ellipse fidelity, broad
source conformance and total arithmetic-work/memory/cancellation bounds remain
separate open work.

## Hidden native SVG input validation (2026-11-09)

Native lines and polygon/polyline point lists now validate their coordinates,
point counts and degeneracy before selecting empty geometry for zero opacity,
`display="none"` or hidden visibility. Malformed native primitives previously
concealed by that visibility shortcut now return `SvgError::MalformedInput`
(and the CSGRS SVG adapter preserves the typed error). Valid hidden primitives
still produce canonical empty geometry. This corrects invalid-input admission;
other SVG families retain their existing visibility handling.

## Exact SVG paint selection (2026-11-09)

Opacity, fill-opacity, stroke-opacity and stroke-width now retain their exact
decimal/scientific sign and validated range for geometry selection. A positive
value such as `1e-400`, including a percentage or a product of inherited
opacity factors, no longer disappears through binary64 underflow. Negative
values and opacity above one return `SvgError::MalformedInput` even when their
floating conversion rounds to zero or one. Percentage bounds are checked
exactly before normalization. Required undecided scalar decisions stay typed
blockers rather than becoming invisible geometry.

This intentionally corrects selection of the represented set. The existing
centerline stroke model, property precedence, public signatures and native
metadata versions are unchanged. Primitive coordinates and sampled shape
conventions remain separate work. The finite numeric syntax envelope is
unchanged; this does not establish complete SVG source conformance or a total
arithmetic-work, memory or cancellation bound.

## Exact native SVG primitive coordinates (2026-11-09)

Line `x1`/`y1`/`x2`/`y2` attributes and polygon/polyline `points` now retain
their authored decimal/scientific values exactly. For example, `.1` denotes
`1/10`; adjacent integers above `2^53` and underflow-small nonzero coordinates
remain distinct. This intentionally changes previously rounded geometry and
restores valid input that collapsed into a degenerate shape after rounding.

The existing numeric syntax/finite-range, point-count and degeneracy checks
remain. Omitted internal line coordinates still default to exact zero. Public
signatures, native codec versions, paint selection and arrangement authority
are unchanged. Native metadata remains authoritative when display coordinates
round together. Sampled circle/ellipse/rounded-shape conventions remain separate work; no complete SVG source-conformance or total
resource-bound claim is added.

## Exact SVG transform ingress (2026-11-09)

Standard SVG matrix, translate, scale, rotate and skew transform arguments now
retain exact decimal/scientific values. Affine compositions use exact scalars;
rotation centers and rational-degree angles are retained symbolically. Geometry
that previously depended on rounded coefficients or intermediate binary64 sums
intentionally changes to the authored transform. Tangent poles produce typed
scalar errors rather than a finite rounded skew. Existing signatures, native
metadata versions and grammar-validation range are unchanged. Primitive numeric
attributes, style dimensions and sampled shape conventions remain separate work.


## Exact decimal SVG path ingress (2026-11-08)

Standard SVG path-data numbers now enter as exact decimal/scientific values,
instead of first rounding through binary64. For example, `.1` denotes `1/10`.
Adjacent large integers and underflowing nonzero values no longer collapse.
Previously merged unequal ellipse radii now retain the existing typed
unsupported-ellipse result. This intentionally corrects imported geometry;
callers depending on rounded coordinates must supply their intended model
explicitly. Public signatures and native metadata versions are unchanged.
Malformed numeric unit suffixes retain their SVG syntax-error classification.
Existing native exact metadata remains authoritative. Numeric SVG attributes,
transform strings, and the grammar validator's finite-number range are separate
limits; this change does not establish complete SVG or D03 support.

## Selected graph common sections (2026-11-08)

Finite point-location queries can now complete despite unselected common
components of the defining polynomial and pulled query equation. Previously
unsupported cases may return exact finite or empty results. Continuous selected
sections still require a correspondence and retain their typed blocker. Existing
public signatures, native formats and certainty outcomes are unchanged.

Hypersolve adds `resultant_bivariate_perturbation_ordered_field` and
`OrderedFieldResultantPerturbation`. Its first nonzero formal coefficient retains
candidate projections; it does not select a real branch. `None` denotes an
identically zero formal resultant, never a proved empty intersection. The
coefficient-call and matrix problem-size allowances do not bound total work,
coefficient growth or memory. See the
[admission](research/implicit-shared-sections-2026-11-08.md).

## Selected polynomial constant-image domains (2026-11-08)

`Curve2::rational_image_point_locations` can now return
`CurvePointLocations2::Components` for a constant rational image of a selected
polynomial branch whose query denominator has isolated zeros. Retain open
endpoints even when numerator and denominator factors cancel. A nonzero guard
polynomial vanishing on the selected branch gives an empty query domain; a
globally zero denominator remains invalid.

`Curve2::point_at_component` accepts these components in span zero with the
identity source parameter chart. It checks current membership and the active
source domain, then evaluates the original branch. Parameter metadata alone
does not certify incidence with another query. Native formats are unchanged;
replay reconstructs the source and recomputes its query components.

## Native NURBS parameter components (2026-11-07)

Partially constant native spatial NURBS point queries now return complete
`CurveParameterLocation::Components` results through the existing finite span
incidence authority. Keep interval interiors and every source chart; native
knot visits can belong to both incident germs. The native positive-weight and
knot-multiplicity validation rules are unchanged.

`Curve3::point_at_component` also accepts native NURBS components. After checking
the current chart, it uses the original NURBS evaluator. Selected points retain
that source and the authored global parameter through native replay. Scalar
parameters keep the existing coordinate-view behavior.

`CurveLocationComponent2::from_span_parameters` constructs checked, nonempty
parameter metadata with a nonzero chart and local closure inside `[0,1]`.
It does not certify incidence with a curve or query point. Consumers validate
the current source chart and recompute its image. Native archive 17 is unchanged;
query components are recomputed after decoding.

## BRep integration and resource refusal (2026-11-05)

HyperBRep's native archive is now version 17. The incoming tensor-image and
point-on-chord grammar requires an explicit discriminator migration from
versions 15/16 followed by fresh full validation; changing a version number
never grants a geometry certificate. The checked `ParallelFidelity` records
from main remain supported in version 17. Preserve originals before migration.
See [selected archive grammar](../crates/hyperbrep/docs/SELECTED_ARCHIVE.md).

`CurvePointLocations2::Components` adds continuous parameter components to
complete point-preimage results. Update exhaustive matches and retain each
component's source span chart and endpoint inclusion; a range closure alone
does not represent excluded denominator roots. Isolated visits remain explicit.
The existing `EntireCurve` and finite `Locations` outcomes remain distinct.

Spatial inverse queries add `CurveParameterLocation::Components`, reusing
Hypercurve's exact component records. Update exhaustive matches; interval
closures need endpoint inclusion and original source span identity. Component
charts map into the spatial curve's parameter domain. `contains(parameter,
curve.domain())` tests membership without replacing a continuum by its ends.
`Parameter::from(CurveParameter2)` retains a selected parameter losslessly.

Use `Curve3::point_at_component` to evaluate a returned source germ at a
discontinuous retained planar/tensor knot. The planar owner validates the source
span/chart and computes the actual point; ordinary parameter-only evaluation
keeps its typed ambiguity. A component record alone does not certify incidence
with a separate query point or a changed source. Finite-contact consumers that
cannot assemble a continuum fail explicitly rather than report no incidence.
These query results are recomputed after native model validation; archive
version 17 and the existing selected-source grammar are unchanged. Direct
native NURBS mixed loci and punctured selected implicit branches remain open.

Point-ordered generated chords reverse their order chart with `t -> -t`.
Use `Curve2::reversal_parameter_affine_map()` when transporting parameters:
native intervals reflect about their endpoint sum, while other retained source
charts preserve their parameters and reverse traversal independently. This map
does not materialize selected scalar coordinates.

`UncertaintyReason::StorageUnavailable` distinguishes unavailable storage or
unaddressable dimensions from a reached configured work limit. Update exhaustive
matches. It remains retryable, cannot authorize an approximate terminal, and
cannot become a permanent cached blocker. CSGRS exposes
`ValidationErrorKind::ResourceUnavailable` (`resource_unavailable` in JS/TS),
and the C ABI adds `CSGRS_STATUS_RESOURCE_UNAVAILABLE = 11`; existing status
numbers retain their values. Resource refusal remains an error with its source.

The bounded ordered-field resultant API delegates to the existing shared
resultant engine. Its coefficient-operation allowance counts arithmetic/sign
context calls. Its matrix-entry allowance bounds the Sylvester problem size
`(m+n)^2`, even when the chosen algorithm allocates less. Neither allowance
bounds the cost of one coefficient operation, coefficient growth, heap bytes,
or cancellation latency within an operation. Storage refusal does not imply
that either configured allowance was reached.

## Per-output parallel fidelity (2026-11-04)

Certified primitive path parallels now retain per-output source/fidelity
receipts on `Curve2`, including after extraction and supported exact edits.
`parallel_fidelity()` distinguishes exact images from continuously verified
same-parameter approximations; `None` means unrecorded fidelity. Rebuilding
from raw geometry starts an unverified model. Similarity and affine-image
bounds refer to explicitly transported reference images.

Native SVG graph tags 33–39 add checked construction/edit definitions. Old
plain native payloads retain their grammar; older readers can reject the new
tags as unsupported. Annotated lines/arcs remain `SvgGeometry2` paths after
reimport, instead of becoming strings that would discard their receipts.
Native bytes and container counts can therefore change intentionally; ordinary
SVG rendering still projects the represented geometry. Native import performs
fresh strict verification and can fail typed at its configured resource limit.

BRep now explicitly enables Hypercurve’s existing SVG/native graph feature
for exact definition replay; its new scalar-free admission shares that codec.
BRep archive version 15 adds the `ParallelFidelity` pcurve tag for annotated
native sources; older readers can reject this new tag. Ordinary unannotated
pcurves keep their existing encoding. `PersistenceError::NativeCurve` preserves
strict native proof failures; update exhaustive matches. `SvgError` now supports
`Clone`, `Eq` and `PartialEq` for that typed carrier. Native graph records,
references, array sizes/degrees and dependency depth count toward existing
BRep admission limits before scalar decoding, and the declared verification
depth counts toward `solver_steps`.

`SvgOptions` gains `max_parallel_verification_depth`, default 64 and required
positive. Update exhaustive struct literals, or use `..Default::default()`.
The serialized construction depth request grants no replay budget. A verifier
that actually needs a deeper subdivision returns the named parallel
verification depth limit, allowing an explicit larger-budget retry. This is
not a total-work or memory guarantee. See the [owner qualification](../crates/hypercurve/PERFORMANCE.md#r24-per-output-parallel-fidelity-2026-11-04)
for demonstrated compositions and remaining consumer gaps.

## Cache-independent convex-hull scheduling (2026-11-04)

Hypermesh's three free convex-hull functions and the mesh method break equal
scheduling scores by the first retained input index. If any retained coordinate
is symbolic, eyes are chosen by input index. Stored rational coordinates use
fresh binary64 projections to rank candidates by approximate volume on
each face. Certified visibility predicates, source coordinates, set semantics
and failure types are unchanged.

Triangle diagonals, row order and checksums may change, including for existing
degenerate/coplanar hulls. Update artifact baselines intentionally; matching
sets and matching serialized rows are separate checks. Fixed-input repeatability
does not promise identical rows after input permutation. The original 32-by-16
sampled sphere retains its trigonometric coordinates; it is not resampled.
See the [R30 qualification](../crates/hypermesh/PERFORMANCE.md#r30-cache-independent-hull-scheduling-2026-11-04)
for the reproduced failures, independent set checks and measured costs.

## Polynomial pair chart admission (2026-11-04)

Native polynomial graph pairs with proved rational relative similarities now
return complete contacts, overlaps or disjointness where earlier revisions
returned Unsupported. Both source charts and nonlinear overlap maps remain
retained. Public types and native archive grammar are unchanged. Existing
shared-chart semantics remain; closed overlaps own their endpoints without
duplicate isolated contacts. The original quintic/parabola unsupported fixture
now proves emptiness on unchanged operands. General rational image maps and
algebraic relative transforms remain unqualified. See the
[owner qualification](../crates/hypercurve/PERFORMANCE.md#r07-polynomial-pairs-in-distinct-charts-2026-11-04).

## Lazy expression failure context

`SolidExpr::evaluate_with_context` and `Csg::evaluate` now wrap evaluation
failures in `Error::Expression { node_path, source }`. `Error::kind()` is
unchanged; callers matching a native variant directly should inspect the
boxed `source`. The standard error source chain also retains that boxed cause
and its native sources. Geometry, predicate order and successful receipts are
unchanged. Failures converting a transform's number at construction time still
return `Error::InvalidNumber` directly, before an expression node exists.

`node_path` is a sequence of `SolidExprChild::{Input, Left, Right}`, relative
to the expression being evaluated. `SolidExpr::node_at(&node_path)` resolves
it. Transform failures identify that transform. Indexed input failures
identify the first lowered occurrence of that operand, even when it is
shared. Unlocalized kernel and shared-arrangement failures identify the root
evaluation with an empty path; that does not claim a unique offending leaf.
Paths are not stable identifiers across expression edits. This is an
intentional diagnostic change to the unreleased lazy API.

## One name per transform and query

The following solid and curve operations each had a plain name that forwarded
to a `try_` function with the same signature. The plain name now owns the
implementation. The policy-taking variants also dropped their `try_` prefix.
These aliases existed in source builds after the 0.20.1 release.

| Removed | Use |
| --- | --- |
| `solid::try_bounding_box`, `try_center`, `try_float`, `try_mirror`, `try_rotate`, `try_scale`, `try_transform` | `solid::bounding_box`, `center`, `float`, `mirror`, `rotate`, `scale`, `transform` |
| `solid::try_*_with_context` for the same operations | `solid::*_with_context` (for example `transform_with_context`) |
| `curve::try_bounding_box`, `try_rotated`, `try_scaled`, `try_transformed`, `try_translated` | `curve::bounding_box`, `rotated`, `scaled`, `transformed`, `translated` |
| `curve::try_*_with_context` for the same operations | `curve::*_with_context` |

Behavior and errors are unchanged: each kept name is the former `try_`
function. `try_` names without a plain twin, such as `curve::try_extrude` and
`SolidExt::try_union`, are not affected.

## `GeometryContext` by value

Every function, method and closure that took `&GeometryContext` now takes a
`GeometryContext`, a one-byte `Copy` policy. Callers drop the borrow, as in
`curve::try_extrude(&profile, height, GeometryContext::STRICT)`, and
`Csg::run(|context| ...)` receives the policy by value. A borrow of a derived
kernel context, such as `&GeometryContext::STRICT.mesh_context()`, is
unchanged. The 0.20.1 release predates `GeometryContext`.

## Convenience constructors accept ordinary numbers

The STRICT convenience functions of `solid` and `curve`, those without an
explicit `GeometryContext` parameter, now take `impl IntoReal` for each scalar
that was a `Real`, as `Csg` methods already did. So do `SolidExt::translated`,
`rotated` and `scaled`. `Real` and `&Real` still convert exactly, integers
convert exactly, `f32`/`f64` convert to their exact binary value, and NaN or an
infinity is the existing `ValidationError::InvalidNumber`. Functions that take
an explicit `GeometryContext` keep exact `Real` parameters.

Two caller patterns no longer infer a type:

- `solid::cube(2.into())` must become `solid::cube(2)` (or `Real::from(2)`);
- a function item used as a function pointer, such as
  `[solid::gyroid, solid::schwarz_p]`, needs concrete argument types at its
  call, such as `sheet(&bounds, 4, Real::from(1), Real::from(0))`.

Values are unchanged: each converted parameter is bound to `into_real()?` at the
top of the function, and every example writes byte-identical files.

## Sampled-field diagnostics are an option

The six diagnostic variants of the sampled-field constructors are removed.
Diagnostics are requested through a new `solid::SampleOptions` argument of the
`_with_context` forms, and returned inside the outcome as
`solid::SampledMesh { mesh, diagnostics }`. `diagnostics` is `Some` exactly
when `SampleOptions::with_diagnostics()` requested it. The default collects
none, because the report costs an exact sign and extremum comparison per
sample. The policy stays an explicit argument and is not part of the options
(P8). The plain `sdf`, `sdf_expr` and `metaballs` are unchanged. None of these
names were published.

| Removed | Use |
| --- | --- |
| `solid::sdf_with_diagnostics(f, res, min, max, iso)` | `solid::sdf_with_context(f, res, min, max, iso, GeometryContext::STRICT, SampleOptions::with_diagnostics())` |
| `solid::sdf_with_diagnostics_and_context(..., context)` | `solid::sdf_with_context(..., context, SampleOptions::with_diagnostics())` |
| `solid::sdf_expr_with_diagnostics`, `sdf_expr_with_diagnostics_and_context` | `solid::sdf_expr_with_context(..., context, SampleOptions::with_diagnostics())` |
| `solid::metaballs_with_diagnostics`, `metaballs_with_diagnostics_and_context` | `solid::metaballs_with_context(..., context, SampleOptions::with_diagnostics())` |
| `solid::sdf_with_context(..., context)` and the other two `_with_context` forms | add `SampleOptions::default()`; the mesh is `outcome.value.mesh` |

A `(mesh, diagnostics)` tuple becomes
`SampledMesh { mesh, diagnostics: Some(diagnostics) }`. Sampling, meshes,
certainty and errors are unchanged. A test checks that requesting diagnostics
changes neither the mesh nor the certainty.

## Modeling sessions and exact number conversion

These additions are additive. Existing functions keep their signatures.

- **`ValidationError::InvalidNumber`.** `ValidationError` has a new variant,
  `InvalidNumber(hyperreal::Problem)`, classified as
  `ValidationErrorKind::InvalidInput`. It is `#[non_exhaustive]`, so matches
  already have a wildcard arm. It is returned only by the new conversions
  (`IntoReal`, `ratio`, `decimal`) and by `Csg` methods given a NaN, an
  infinity, a zero denominator or malformed decimal text.
- **New aliases.** `csgrs::Error` (an alias of `ValidationError`) and
  `csgrs::Result<T>` are now the single error and result types of the modeling
  API. Kernel errors such as `HypermeshError` convert into it with `From`, and
  remain its `source()`.
- **`SolidExpr` and new `SolidExt` methods.** `SolidExpr` is a lazy CSG
  expression evaluated as one Boolean program (`Csg::evaluate` or
  `SolidExpr::evaluate_with_context`). Its result is the same regularized set
  as step-by-step evaluation, but its triangulation can differ, because it
  comes from one shared arrangement. `SolidExt` gains `rotated`, `scaled`,
  `mirrored` and `centered`. A type that implements `SolidExt` outside CSGRS
  must add them; within CSGRS only `TriangleMesh` implements it.
- **The `Csg` session.** It chooses the predicate policy once and retains the
  weakest receipt it records. The quickstart uses the session. The free
  functions and `SolidExt` remain available.

  The previous quickstart called `.into_value()` on the extrusion, discarding
  its operation receipt before the difference. Use `Csg::run` for a
  context-bearing call or `Csg::record` for an outcome obtained elsewhere.
  A later strict step can have a certified local receipt while its mesh
  retains approximate construction ancestry. Read `Csg::certainty()` for
  recorded session decisions and `TriangleMesh::construction_evidence()` for
  the returned mesh's history.

## Coefficient growth limits

`WorkKind` has a new `CoefficientGrowth` variant; exhaustive matches on it must
handle that case. It appears only inside `work_budget::with_coefficient_bit_limit`
scopes, when an instrumented construction produces an exact coefficient larger
than the limit. Such a `BudgetExceeded` reports the limit as `limit` and the
observed bit length as `requested`. Code that does not enter these scopes sees
no new outcome.

## Dilation of regions with holes

`CurveRegion2::offset` with a positive distance now builds the result from the
exact boundary bands, as contraction already did, when a region has a hole
that is not certified to survive. The previous boundary walk kept a hole whose
parallels had crossed: an annulus, square or slot hole dilated to or beyond its
half-width, a channel that should close between two surviving lobes, or a
convex hole edge that vanishes first. Those results were wrong and are now
correct. Circular holes wider than the distance, and strictly convex polygonal
holes whose shifted edges all keep positive length, still use the walk and
their existing representation, as do hole-free regions. Other dilations with
holes describe the same set as before when that set was already correct, but
their boundary may be split or ordered differently, so serialized bytes can
change.

## Cooperative cancellation of budgeted work

`WorkKind` has a new `Cancellation` variant; exhaustive matches on it must
handle that case. It appears only in scopes entered with
`work_budget::with_cancellable_budget` or Hypercurve's
`evaluate_with_cancellable_budget`, after their `CancellationToken` is
cancelled. Such a `BudgetExceeded` has zero `limit` and `used`. Code that only
uses `with_budget` or `evaluate_with_budget` sees no new outcome. Inner
operations report a cancelled request through their existing budget-exhausted
blockers; the outer result's kind distinguishes it from a reached limit.

## Reusing selected points and equal field generators

Polynomial branch evaluation may return an already selected point after proving
its source abscissa, defining equation, ordered branch and complete fiber census.
It no longer necessarily constructs a fresh `PolynomialFiber` definition. This
also applies in a retained similarity chart. Callers must use point semantics
and the returned definition instead of assuming that every branch evaluation
has one definition variant. Original source selections and denominator guards
remain authoritative; no coordinates are rounded or independently selected.

Selected-field joins can prove that an independently allocated generator equals
an existing parent generator. They retain both original defining equations,
selectors and source identities, and use the proved linear relation internally
to avoid an independent coordinate axis. Repeated factors remain in the original
definition. Native `JoinedField` replay validates the source selections and
re-establishes this relation; there is no serialized equality flag or new tag.
Coordinate expression shape and serialized bytes can change. Semantic replay
and deterministic re-export are separate obligations. Promotion accounting
continues to apply; these changes do not establish a total work or memory bound.

## Polynomial chord setbacks and selected chord incidence

Trim-only chamfers can cut admitted polynomial graph branches at exact Euclidean
chord setbacks. The selected circle sections retain the corner's shared fields;
retained branch endpoints and generated chord endpoints keep the same point
evidence. Existing finite-solution selection, zero-design, invalid-input and
no-solution outcomes still apply. Nonzero trim-or-extend requests require a
separate branch-continuation contract and remain explicitly unsupported.

Polynomial incidence consumes finite generated chords with selected endpoints
in the same source plane or an inverse similarity chart. It validates candidate
contacts against the original branch and domains, preserves point-based chord
parameters, and proves common-component identity before reporting overlap.
Singular tangent signs can remain unclassified even when the contact set is
complete. These additions do not establish general polynomial offsets, fillets,
whole-path SVG interchange or unrestricted repeated corner edits. The capability
matrix and work records distinguish the completed witnesses from those gaps.

## Polynomial roots with retained coefficient queries

`CurvePointDefinition2::SelectedPolynomialRoot` defines the point `(z, 0)`
from ascending `CurvePointRationalForm2` coefficients and a singleton root
selector. Exhaustive matches on the definition enum must handle this variant.
Keep each original query and its denominator, including zero coefficients;
extracting independent scalar coordinates is neither required nor equivalent.
A nonexact selector is an open interval containing exactly one distinct root.
An exact root must equal both bounds and satisfy a nonzero equation. The supplied
root-count field is not trusted. Invalid selectors and equations remain errors;
undecided predicates and reached resource limits remain typed blockers.

Native SVG path graph version 4 adds selected-coefficient point tag 28. Each
coefficient references a point definition and carries its original numerator
and denominator. HyperBRep format 14 adds `SelectedPolynomialRoot`, whose
coefficients reference checked rational-query records in the selected-parameter
graph. Older readers can reject these new variants; existing records keep their
meaning and encoding. Replay validates all references, original guards and the
root selection. Repeated coefficient sources use shared graph dependencies.

This extends exact points and their consumers. It does not establish general
implicit-region offsets, corner edits or a total work/memory bound.

## Polynomial fibers over retained query parameters

`CurvePointDefinition2::PolynomialFiber::parameter` now takes `CurveParameter2`
so that a generated selected-field query can become the base of another fiber.
Wrap existing `BezierParameter2` arguments with `.into()`. Code matching the
native representation should use `parameter.as_bezier_parameter()`; absence
of that view does not mean the exact parameter is invalid.

Native SVG path graph version 4 retains its existing fiber record (tag 14),
whose parameter reference may now name a checked query parameter (tag 27).
The same source recipe is retained by HyperBRep's planar fiber archive field.
Readers for the earlier restricted schema can reject these new dependencies;
they cannot reconstruct them by extracting independent coordinates. Existing
native-base records retain their geometry and encoding. Replay validates the
original source guards and root selector, including the retained base field.

This extends selected graph evaluation and point composition. It does not
establish general implicit-region offsets, corner edits or topology closure.

## Region query certainty after approximate construction

Geometric queries on `CurveRegion2` retain the policy required by its
normalization. Earlier membership, area, role, bounds and native-view queries
could report a strict result after an explicitly approximate construction had
removed or changed topology. These queries now return
`ExactCurveError::Blocked(Predicate)` under `STRICT` when that inherited
requirement has no strict proof. A cached value or an empty boundary does not
establish fidelity to the original source.

An explicitly authorized `evaluate_under(PredicatePolicy::APPROXIMATE_512, ...)`
readback keeps its `Approximate512Consumed` receipt and the retained geometry's
query value. Callers should keep that receipt through subsequent operations;
obtaining a strict source claim requires a new proof or strict reconstruction
from the original inputs. Exact constructions remain certified even when the
caller requests the approximate policy.

The existing approximate Boolean, miter-option and stroke-connectivity
fixtures retain their inputs, construction policies and geometric expectations.
Their readback assertions now require strict rejection followed by authorized
qualified success, then strict rejection again. The independent positive-height
cap regression prevents treating a disappeared boundary as proof of the source
empty set.

The CSGRS receipt-composition fixtures apply the same rule to boundary
readback, translation, extrusion and `GeometryOutcome::and_then`/`map`.
Strict source claims remain blocked; authorized operations retain the
approximation receipt and their original geometry expectations. Their
separate strict reconstruction control explicitly adopts the extracted
boundary as a new model. Its local proofs do not establish fidelity to the
original approximate construction. Meshes with missing source history keep
that missing-history marker rather than claiming certified ancestry.

## Finite profile projection retains topology certainty

Both finite profile projection APIs and CSGRS `try_finite_profiles` validate
the input region's retained normalization policy before using an empty result
or cached loop topology. An approximate closure or normalization therefore
remains `Approximate512Consumed` under explicitly authorized projection;
strict reuse returns a typed `Predicate` blocker unless the source claim has
a strict proof. Reusing topology avoids recomputation but does not upgrade
its certainty. This applies to nonempty profiles as well as empty results.

The existing terminal-closure profile fixture keeps its original source and
single-profile expectation. It now checks the construction receipt, strict
rejection, authorized qualified readback and repeated policy transitions.
Projection remains a boundary product with its declared sampling and coordinate
loss model; its validity does not certify fidelity to the original source.

## Exact empty SVG documents

Hypercurve and CSGRS now export a valid exact empty region without strokes as
an SVG document. Previously this returned an error because the empty set has
no finite bounding box. The document uses a unit `viewBox` for display and a
version-five native graph with no definitions or roots; the viewport creates
no geometry. Native reimport returns the empty region, which remains a valid
operand for further operations. Callers that used export failure to detect
emptiness should inspect the geometry instead.

Invalid export options still fail. A region whose empty topology depends on
an approximate decision still fails strict exact export; removing its final
boundary does not certify its source geometry.

## Fallible constructors and operations

These functions now return `Result`. They used to return empty or partial
geometry on error; now they fail. Propagate errors with `?`, or match
`ValidationError::kind()`.

| Area | Functions | Notes |
| --- | --- | --- |
| 2D primitives | rectangle, square, circle, ellipse, regular polygon, right triangle, polygon and rounded-rectangle constructors | Policy-taking and compound variants return `Result<GeometryOutcome<CurveRegion2>, ValidationError>`. |
| Sampled 2D profiles | `arrow`, `trapezoid`, `star`, `teardrop`, `egg`, `squircle`, `pie_slice`, `heart`, `supershape` | An equal-width arrow no longer emits duplicate shoulders. In WASM, star, teardrop, egg and heart throw `GeometryError` with a `code` instead of publishing failed profiles. |
| Gears and airfoils | the five gear, rack and airfoil constructors | Invalid profiles no longer become successful empty solids, including at zero thickness. |
| Splines | `bezier_path`, `bspline_path`, `bezier_region` | A missing path or empty geometry no longer stands in for failed construction. |
| Hilbert curves | `hilbert_strings` | Replaces midpoint-only clipping and empty-on-error behavior. Output segmentation may change at actual boundary contacts. |
| Text | both text constructors, `parts::annotate` | Invalid fonts, missing glyphs, failed outlines and undecided scales no longer produce empty or partial text. |
| Curve transforms | `curve::transformed`, `translated`, `rotated`, `scaled` | Failures no longer become empty regions. `contains_xy` returns `Result<Option<bool>, ValidationError>`. |
| 3D primitives | `cube`, `cuboid`, `sphere`, `cylinder`, `ellipsoid`, `frustum`, `frustum_between`, `octahedron`, `icosahedron`, `arrow`, `torus` | Return `Result<TriangleMesh, ValidationError>`. |
| Bounds | `solid::bounding_box`, `curve::bounding_box`, `SolidExt::exact_bounds` | Bounds queries return `Result<Option<Aabb>, ValidationError>`. `None` is a completed query on empty geometry. |
| Placement | `solid::center`, `solid::float` | Both return `Result<TriangleMesh, ValidationError>`. |
| SDF and metaballs | the four SDF constructors, the 3D metaball constructors, `curve::metaballs` | Grid dimensions below two are rejected instead of silently increased. |
| TPMS | `gyroid`, `schwarz_p`, `schwarz_d` and their `_solid` forms | Sampling formulas and valid resolutions are unchanged. Resolutions below two are rejected instead of clamped, and undecided sampling no longer produces an empty model. |
| Merge and distribution | `solid::merge`, `distribute_linear`, `distribute_grid`, `distribute_arc` | Invalid input, undecided predicates and capacity exhaustion no longer become empty successful models. |
| Planar sections | `flatten`, `slice_z` | Also a correctness change: slice topology was corrected, and earlier slice serialization is not preserved. |

Other legacy convenience operations that replace errors with empty geometry
remain an open migration target.

## Error types

- **Retained curve policy.** `hypercurve::CurveError` gains
  `IncompatiblePredicatePolicy`; exhaustive matches must handle it. Retained
  chord and selected-fiber replay validators now distinguish policy mismatch
  from malformed topology. Principal operations expose it as
  `ExactCurveError::Blocked` with reason `Predicate`; CSGRS classifies both
  that blocker and the low-level cause as `ValidationErrorKind::Undecided`.
  Callers may retry under an explicitly permitted policy. Truly malformed
  loops remain invalid.
- **Scalar adapter Booleans.** `ScalarMesh::{union, difference, intersection,
  xor}` and their context variants report
  `AdapterError::Construction(ValidationError::Mesh(...))` instead of the
  text-only `AdapterError::Validation`.
- **C ABI Booleans.** In the C ABI and its C++, Python and Go wrappers,
  undecided mesh Booleans report `PREDICATE_UNDECIDED` (5) instead of
  `VALIDATION_FAILED` (4). Invalid input still reports (4).
- **Export failures.** PLY, glTF (including `GltfSceneObject::new`) and OBJ
  native construction failures used `IoError::Geometry` with only a string.
  Match `IoError::Construction` instead. Its display prefix is
  `"<format> construction failed:"`, followed by the native diagnostic.
  Successful serialization is unchanged.
- **glTF documents.** Empty glTF operations that returned `IoError::Geometry`
  now succeed. A document without a scene is `Unsupported` rather than
  `MalformedInput`.
- **Sweep frames.** `curve::try_sweep` reported every frame-construction
  failure as `ValidationError::InvalidArguments`. An undecided predicate now
  reports `PredicateUndecided` with the sweep step as `predicate`, for
  example `"sweep path reversal"` or `"sweep frame transport"`. Other scalar
  failures report `ValidationError::Scalar` with their cause. Invalid paths
  still report `InvalidArguments`. Code that treated `InvalidArguments` as
  every sweep failure should match `ValidationError::kind()` instead. Paths
  whose transport axis lacked a structural nonzero certificate, such as
  non-planar sampled paths, now succeed. Previously supported paths keep
  their exact rows.
- **Twisted extrusion parameters.** `curve::extrude_twisted` reported a zero
  height and every invalid end scale as `ValidationError::InvalidArguments`.
  A zero height now reports `ZeroParameter { name: "twisted-extrusion
  height" }`, and an end scale with one zero or a negative component
  `NonPositiveParameter { name: "twisted-extrusion end scale" }`. Both
  scales zero now succeed, tapering to an apex. `ValidationError::kind()`
  is `InvalidInput` for all three variants, so WASM `extrudeTwisted` keeps
  its `invalid_input` code; its message now names the parameter.
- **WASM curve meshes.** `CurveRegionJs.sweep`, `revolve` and
  `extrudeTwisted` throw a `GeometryError` with a `code`, as `extrude`
  does, instead of a bare message string for native failures.
- **Booleans of approximate results.** A Hypermesh Boolean result, and so a
  csgrs solid Boolean result, retains that its triangles meet only in shared
  vertices or edges, so a later Boolean skips testing it against itself.
  When the result's own Boolean consumed the `APPROXIMATE_512` terminal, that
  fact now keeps the approximate certainty. A later `STRICT` Boolean no
  longer takes it as proved: it tests the result against itself, as it does
  the same rows rebuilt, and can report `PredicateUndecided` where it
  reported a certified result. A later `APPROXIMATE_512` Boolean still uses
  the fact, publishes the same rows, and reports `Approximate512Consumed`
  where it could report `Certified`. Results whose Booleans were certified
  are unaffected.

## Serialized output and geometry

These changes alter represented sets, coordinates, file lengths or checksums.

- **Polynomial branch SVG replay (2026-10-29).** Versions 4 and 5 add shared
  polynomial source and selected-branch records (tags 29 and 30). The defining
  equation, original domain, construction/evaluation controls, slab/root
  indices, selected trims, traversal, rational maps and similarities are kept.
  Readers rebuild topology and validate every definition, including unused
  records. Older readers reject these tags; existing records retain their
  encoding. `SvgError::PolynomialTopology` is a new exhaustive-match arm.
  CSGRS retains that cause in `ValidationError::PolynomialTopology` and maps
  its category without converting it into a string or a successful empty result.
  Polynomial display projection now has a certified chord-error bound and
  explicit subdivision limits, while exact metadata stays authoritative.
  Conservative polynomial bounds now clip the source abscissa by certified
  trims before image transport; this can tighten exported display viewports.
  Native SVG replay now retains uncut original native lines after the same
  arrangement checks their complete source ranges. Ordinary region construction
  retains its established publication; selected chords and analytic parallels
  preserve their existing carriers.
  This extends admitted finite-fiber graph branches; it does not complete
  arbitrary implicit regions, repeated corner edits or total resource bounds.

- **Shared selected-point queries (2026-10-29).** Independent rational queries
  over admitted selected fields can now compose exactly while preserving each
  original selector and denominator guard. Callers that previously handled
  `Blocked(Unsupported)` for different selectors may receive certified results;
  opposite roots remain distinct. `CurvePointDefinition2::RationalQueryPair`
  and `CurveError::UncertainFiniteCurveProjection` require new exhaustive-match
  arms. Native SVG graph tags 26 and 27 retain query-pair points and source-bound
  query parameters. Older readers reject these tags; existing records keep
  their encoding. HyperBRep archives retain the corresponding source recipes.
  Replay validates source references, selectors and original guards, including
  unused definitions. This capability does not complete general algebraic
  region operations or their resource envelope.

- **Rational images of selected rational-curve points (2026-10-27).**
  `CurvePoint2::rational_image` accepts native selected rational-curve point
  images and repeated rational maps. Each immutable image shares its original
  point and keeps the original map and denominator. Exact point queries,
  similarities, line construction and native replay consume those definitions.
  Original poles remain invalid after algebraic cancellation. Native replay
  remains strict inside a provisional scope, and identity and constant queries
  preserve retained qualification. An actually reached work limit is reported
  before a new image is published. Existing point definitions and wire records
  suffice; no new public carrier or format version is required. Other point
  fields and general region/operation closure remain open.

- **Selected circle chart derivatives (2026-10-27).** Public derivative queries
  consume represented angular parameters and incident points in a shared
  polynomial-point field when the circle has a represented unit frame. Exact
  coordinate images preserve magnitude and every requested derivative order.
  The center stays constant in the source chart even when its coordinates and
  the queried parameter share algebraic dependencies. Retained restrictions and
  reversal keep the source parameter; similarities apply their linear part to
  vectors. Inherited frame qualification survives center cancellation. Existing
  point definitions support replay and further line construction without a new
  wire version. Other frame and point-image carriers and general region admission
  remain open; these fixtures do not establish universal operation closure.

- **Exact SVG retained Bezier ranges (2026-10-31).** Graph metadata (versions
  4 and 5) writes a curve that keeps an algebraically bounded range of a native
  Bezier source as definition tag 32: a native source record, two parameter
  references and the traversal flag. Import requires a polynomial or rational
  Bezier source and an ordered range inside `[0, 1]`, then rebuilds the piece
  with the same exact splitter that created it. Such curves previously failed
  export as an unencoded generated definition. Older Hypercurve readers reject
  documents containing the tag.

- **Exact SVG circle certificates (2026-10-30).** Graph metadata (versions 4
  and 5) writes a rational quadratic that retains its supporting circle as
  definition tag 31: the native curve, then the center and radius squared.
  Import attaches the circle only after five exact zero tests prove that the
  curve lies on it, and requires a positive radius squared; a refuted
  certificate is malformed and an undecided one is a typed blocker. Tangent
  contacts stay unserialized. Filled exports with round joins change bytes, and
  older Hypercurve readers reject them as an unknown definition tag. Version 3
  single-path metadata is unchanged.

- **Exact filled-region SVG replay (2026-10-27).** Filled exports now carry
  version 5 compound path roots over the existing checked definition graph.
  One SVG path contains all regularized material/hole boundaries with even-odd
  fill and a separate finite drawing. Hypercurve import validates definitions,
  selections and closure, then rebuilds `CurveRegion2` through its arrangement.
  Versions 3 and 4 remain readable, and standalone stroke output keeps those
  versions. Older Hypercurve readers reject version 5; other SVG viewers render
  the drawing. Serialized filled exports intentionally change. No approximate
  region is promoted by an archive: unresolved strict replay fails. Limits count
  the complete compound extension and point depth; a larger retry is supported.
  Empty compound metadata imported as empty. Whole-empty-document export
  gained a unit viewport. Arbitrary implicit-region replay, general circle
  incidence and total resource control remained open. See the later
  [empty SVG migration](#exact-empty-svg-documents).

- **Selected circle regions (2026-10-27).** Shared-field circular boundaries now
  retain selected points through winding, side classification and the existing
  Boolean arrangement. Native minor-arc predicates and region fill semantics
  remain authoritative. Generated line representatives reuse a common field,
  and circle/line endpoint proofs retain exact half-chart and transverse data.
  Named degree-seven/five fixtures cover holes, disconnected components, winding
  cancellation, mixed boundaries and a round +1/4 then -1/4 offset chain. No public
  type or wire version changes. General incidence, large erosions and exact
  filled-region native replay remain implementation gaps.

- **Selected circle points as angular authority (2026-10-27).** An exact point
  incident on a selected circle can retain its joint rational/algebraic field
  through point location, restriction, subdivision, reversal and similarities
  when the circle has a represented unit frame and both radial coordinates share
  a query field. Coordinate and angular roots need not be materialized.
  Existing circle incidence and signed half selection still gate admission.
  Native version 4 reuses its checked incident-point record and rebuilds the
  query authority from the point and circle; no new tag or version is added.
  Prior source/contact carriers retain their authority when the field pullback
  is unavailable. The later differential extension covers represented frames
  and shared polynomial-point images; general filled-region admission for
  correlated centers remains open.

- **Correlated point predicates and frame replay (2026-10-27).** Shared rational
  point-field pullbacks now serve oblique linear comparison and selected-circle
  incidence. A proved constant displacement in a represented circle frame uses
  the existing exact half-chart inverse, preserving signed radius, traversal and
  complementary-half ownership. The original degree-seven/five fiber-center
  midpoint case now continues through splitting and native replay. This does not
  provide general angular inversion in independent selected fields.
  Version 4 uses its existing checked unit-direction record when an ordinary
  endpoint normalization would reconstruct a different scalar definition.
  Readers retain the checked incoming components even if another vector has
  equal values. Reconstructible identical definitions keep their old encoding;
  affected transformed frames may gain an existing tag25 record. Geometry is
  unchanged and no format tag or version is added.

- **Selected-circle graph replay (2026-10-27).** Version 4 adds a chord-normal
  circle frame, scalar angular parameter, signed normal contact, finite circle
  range and independently incident point (tags 20–24). A checked chord unit
  direction (tag 25) preserves transported oblique frames; its reference retains
  the distinction between an infinite support and a finite chord. Native endpoint
  directions already reconstructed from represented coordinates keep their old
  encoding. Readers validate every unused definition, the literal signed
  displacement, circle incidence, selected half and ascending domain. No tangent
  or incidence Boolean is accepted as proof. Older readers reject the new tags;
  existing version 3 and version 4 records remain readable. Circle frames add one
  dependency level to `SvgOptions::max_point_definition_depth`. These witnesses
  cover named chord-normal frames, not all generated circle charts or filled
  region archives.

- **Selected-point graph replay (2026-10-27).** Version 4 metadata adds
  polynomial-fiber, rational-image, similarity, supporting-line-intersection
  and shared chord-displacement point records (tags 14–19). Existing version 3
  and version 4 records remain
  readable; older readers reject the new tags. Authored version 3 encoding is
  unchanged. Shared rational-map prefixes are encoded once per path. Check
  geometric equality separately when updating deterministic output expectations.
  `SvgOptions` adds `max_point_definition_depth` with default 256; complete Rust
  struct literals must set it or use `..SvgOptions::default()`. The new
  `CurvePointDefinition2::ChordDisplacement` variant requires exhaustive enum
  matches to add an arm. Zero allows leaf
  point definitions. The limit counts map, similarity, displacement and
  intersection nesting
  in the input graph, including dependencies reached through curve endpoints,
  even when a constructor can simplify the resulting point. It does not bound
  total arithmetic work, coefficient growth, heap use or cancellation.
  Hyperbrep native planar-point archives also add `ChordDisplacement`, replaying
  it through Hypercurve after counting its source and optional origin records.
  Older readers reject this new variant; existing archive variants keep their
  format. Hyperbrep retains its existing nested point syntax and archive budgets.
- **Selected-chord SVG replay (2026-10-27).** Version 4 native path metadata
  gains point, supporting-chord, selected-range and curve-endpoint records
  (tags 7–13). Repeated retained curves may share one definition, changing
  metadata length and checksum for those paths. Current readers still accept
  existing version 3 and version 4 records; older readers cannot consume the
  new tags. Authored version 3 encoding is unchanged. Applications comparing
  generated-path bytes should regenerate their serialized expectations while
  checking exact geometry separately. The standard SVG projection of selected
  parallel endpoints now follows a reproducible refinement sequence, so warmed
  predicate caches no longer choose different display vertices. Existing
  display files affected by that bug can change; authoritative exact geometry
  and the requested projection tolerance are preserved.
- **PLY decimal spelling.** Positions and normals used a fixed 17 fractional
  digits, which could round small nonzero values to zero. Each binary64 value
  is now spelled exactly, with up to 1074 fractional digits where needed.
  Already exact spellings, headers and face rows keep their bytes. Affected
  files change length and checksum, and some become larger.
- **AMF decimal spelling.** Vertex coordinates and color components used a
  fixed 17 fractional digits, which rounded magnitudes below `5 * 10^-18` to
  zero and could change the binary64 value of others below 0.1. Each binary64
  value is now spelled exactly, with the formatter PLY, OBJ and ASCII STL
  use. Already exact spellings, such as integers and dyadics with at most 17
  fractional binary digits, keep their bytes; other files change length and
  checksum and become larger.
- **TrueType outlines.** Native lines and quadratic/cubic Bézier curves
  replace the former eight-chord sampling. The point size uses exactly
  `127/360` millimeters per point instead of binary64 `0.3527777`. Represented
  sets, edge counts and serialized artifacts may change. The `truetype-text`
  feature now includes `curve` and no longer depends on `ttf-parser-utils`.
- **SDF meshing.** The modeling path uses Hypermesh's
  `surface_nets_standalone`. That includes every face whose four incident
  cells are present, where the chunked convention could omit final-layer faces.
- **3D metaballs.** Extraction samples the normalized field
  `F = (iso - I)/(iso + I)`. This removes the former distance cutoff, finite
  singularity sentinel and hidden `f32` vertex construction. Output
  coordinates and serialized artifacts change.
- **2D metaballs.** `curve::metaballs` samples the same normalized field. This
  removes its cutoff, center sentinel and empty-on-error fallback. 2D
  coordinates and serialized artifacts change.
- **Triangulation and linear extrusion.** Certified line profiles go through
  Hypertri without finite-coordinate projection. Exact vertices and output
  artifacts can differ from the former quantized output.
- **Sweep, twisted extrusion and revolution.** `curve::try_sweep`,
  `extrude_twisted` and `revolve` consume certified line profiles the same
  way. A profile whose vertices binary64 represents exactly keeps its rows.
  The vertices of other line profiles, such as coordinates in thirds or
  multiples of sqrt(2), are now the exact authored values, so their rows,
  exported coordinates and checksums change. Their construction evidence no longer reports
  `source_sampled()` or `coordinates_projected()`. Caps are triangulated by
  `hypercurve::triangulate_linear_contours`, as in extrusion. An undecided
  loop orientation in any of these operations, extrusion included, reports
  `PredicateUndecided` for `"profile side-ring signed area"`; extrusion
  reported `"extrusion side-ring signed area"`.
- **Mixed modeling profiles.** A curved sibling or hole no longer quantizes
  all line geometry. Triangulation, extrusion, sweep, twisted extrusion and
  revolution select exact or sampled boundaries per classified profile.
  Within sampled profiles, native line spans and representable curve endpoints
  stay exact, with one coordinate authority at each certified join. Nonlinear
  interiors and endpoints without native coordinates still use the existing
  finite sampler at a `1e-3` chord-error request. Sampling is not an analytic
  fidelity or topology certificate; the whole mesh continues to report
  `source_sampled()` and `coordinates_projected()`. Formerly rounded native
  coordinates, mesh rows, serialized sizes and checksums can change. The
  explicit `try_finite_profiles` export still quantizes every coordinate.
- **Algebraic Bézier samples.** Finite export and sampled modeling now refine
  retained parameter intervals until their source control enclosure meets the
  projection quality request. Coarse isolator midpoints no longer substitute
  for cut endpoints. Sample coordinates, counts, sizes and checksums can
  change; this remains a sampled representation without a new certified
  topology or source-fidelity bound.
- **Full revolutions across the axis.** The earlier radial-fold change
  replaced overlapping opposite-side bodies with their union, fixing winding
  two. R01 preserves that regularization while correcting the odd-segment
  phase: both signed halves now keep the placement
  `(x cos(t), y, x sin(t))` and their polyhedra are united by Hypermesh.
  Adding a distant positive component no longer rotates a negative component
  by half a turn. Mixed-sign full turns with odd segment counts intentionally
  change geometry, triangle rows, output sizes and checksums from the folded
  version. Even lattices still use the equivalent planar fold. One-sided
  profiles and partial sweeps retain their previous placement.
- **Revolution coverage and start.** Exact integer multiples of 360 degrees
  now cover one full turn with the requested number of segments and the
  authored direction; 720 and 1080 no longer fail. Oversized noninteger
  sweeps such as 450 remain invalid, preserving the previous domain instead
  of silently saturating or applying modulo reduction. An unproved integral
  turn count reports `PredicateUndecided`. `curve::revolve_from` selects an
  explicit starting meridian (degrees); `revolve` continues to start at zero.
  Mesh coverage does not represent the traversal multiplicity of a
  parameterized multi-turn surface. These are CSGRS semantics, without a
  claim of matching every OpenSCAD version or call default.
- **Regularized partial revolution.** The additive `curve::revolve_solid`
  operation accepts axis-crossing profiles and returns the regularized union
  of their signed segmented sweeps. Move callers requiring material with
  winding zero or one to this API; legacy `revolve` and `revolve_from` keep
  their partial swept-boundary semantics. The scalar adapters, C ABI, C++ and
  Python expose `revolve_solid`; WASM exposes `revolveSolid`. These use the
  existing failure and certainty channels. Contacts can be nonmanifold under
  the native closed PWN contract. Nonlinear profiles retain their existing
  sampling qualifications. Angular tables exceeding platform addressability
  now fail with `CapacityOverflow` before allocation; this is not a total
  work or memory budget. See the [R20 record](research/regularized-revolution-2026-11-04.md)
  for measured completion and unresolved sanitizer stress limits.
- **Vertical polynomial topology.** Hypersolve decomposes rational vertical
  factors into whole closed intervals with selected event coordinates, defining
  exponents and residual graph contacts. Event `roots()` describes the
  nonvertical part; read `vertical_components()` as well. `graph_equation()`
  provides reduced residual support, while `geometric_equation()` includes
  vertical components. Repeated-factor evidence refers to the residual when
  vertical content is present; `vertical_content()` retains the exact original
  factor/quotient identity. The finite `rational_fiber()` query retains its
  `VerticalComponent` error on a whole interval. Native admission now assembles
  vertical components in exchanged source charts, with exact reflections.
  `curves()` returns the original graph branches followed by exchanged-chart
  components. Each branch's parameter, slab/root indices and topology belong
  to its own chart. Use `graph_branch(slab, root)` to select a branch of a
  collection's original chart; indexing the complete collection by a source
  slab/root pair is insufficient. Native replay validates this distinction.
  `certifies_polynomial_identity` supplies a sufficient whole-image proof
  through retained maps, including these charts; false is not nonincidence.
  BRep newly mapped admission is limited to the exact unit-square coordinate
  exchange; general mapped UV domains require additional certification. The
  original vertical BRep section now succeeds through native replay and recut. Archive/SVG record grammar is unchanged. General mixed-chart incidence
  and implicit operation closure remain open. See the
  [native R06 qualification](../crates/hypercurve/PERFORMANCE.md#r06-native-vertical-charts-2026-11-04).
- **Stationary straight BRep sweeps.** `hyperbrep::builder::sweep_curve`, its
  region form and fixed-axis moving-frame inputs admit strictly increasing
  straight images with isolated stationary parameters. Their surfaces and
  spatial edges use regular plane/line charts; rational pcurves and coordinate
  correspondences retain the authored progress and inverse selections. The
  original stationary fixtures now construct prisms. Existing regular-success
  archive rows are preserved in the measured control corpus. Backtracking,
  lateral stationary paths and varying-frame stationary paths keep the
  `NonMonotoneSweepPath` code; its diagnostic now states the missing admitted
  certificate. Archive syntax is unchanged, but the new plane-correspondence
  payloads require the updated validator. See the
  [R21 qualification](../crates/hyperbrep/PERFORMANCE.md#r21-stationary-straight-sweep-images-2026-11-04)
  for completion evidence, costs and uncounted Sturm work.
- **Imported face triangulation.** OBJ, DXF and VRML import project each
  planar polygon face onto two coordinates before triangulating it. The
  dropped coordinate is still the largest normal component whenever strict
  comparison decides it, so those faces keep their triangles. Otherwise it is
  the first component the policy proves nonzero. Under `APPROXIMATE_512`, a
  face whose largest component only the 512-bit terminal could decide now
  takes that path: its triangles can differ, and it consumes the terminal only
  if proving that component nonzero needs it. When no component is proved
  nonzero, the error detail reads "face projection normal is indeterminate"
  instead of "dominant projection axis is indeterminate".
- **Minkowski sums.** `solid::minkowski_sum` adds the represented bounded
  closed-PWN solids. The former convexification of all stored vertex sums is
  `solid::minkowski_hull`; move point-cloud or intentional convex-hull callers
  to that name.
- **Boolean batches.** Conversion from a shared Hypermesh Boolean batch gives
  empty rows zero positions as well as zero triangles.
- **Boolean output rows.** A Hypermesh Boolean result, and therefore every
  csgrs solid Boolean (`try_union`, `try_difference`, `try_intersection`,
  `try_xor` and the operations built on them), no longer keeps corefinement
  vertices that its represented set does not need. Coplanar pieces of each
  result are merged; a vertex inside one plane, or on a straight crease
  between two planes, is removed and the space around it is retriangulated
  with Hypertri. Represented sets, closure, orientation, the certainty
  receipt and the exact coordinates of the remaining vertices are unchanged,
  and no vertex is added. Vertex and triangle rows, their counts and order,
  and file lengths and checksums of exported results change, mostly to much
  smaller outputs: sixteen square holes in a block give 332 triangles instead
  of 1,600. A result triangle that covers several coplanar input triangles
  reports the least of them as its `hypermesh::TriangleSource`. Points that
  a later Boolean builds on such a result use the source face planes that the
  result retains, so symbolic coordinates keep their values but can be stored
  as smaller expressions. Where a later cut crosses an edge between two of
  the result's distinct planes, the new vertex is built from those two planes
  and the cutting plane instead of interpolated between the edge's
  endpoints: the same exact value, stored as an expression that does not
  grow with earlier operations. Each retriangulated polygon fans around its
  least vertex wherever that vertex sees it, ranking the vertices of an
  operand that retains an earlier Boolean's facts first and then by first
  use; that choice of diagonals is part of the published rows. The ranking
  changes the diagonals only when such an operand follows one that does not,
  as in `tool.union(&body)`. Coordinates of one axis that
  strict policy proves equal are stored as one expression, the smallest of
  them, so a coordinate's expression can differ from the one its
  construction produced while its value stays the same. A coordinate of a
  segment-plane crossing is stored as its exact normal form, a rational
  combination of square roots of rationals possibly times powers of pi,
  when that has fewer expression nodes; such a value can now be stored as
  an exact rational where its radicals cancel. Serialized `Real` expressions
  of those coordinates change; their values do not. Regenerate pinned
  Boolean rows, counts and checksums.

## Shared reciprocal expression artifacts

The R19 exact-completion change may construct an exact `One` computable
expression for `x * inverse(x)` when both operands share the same
retained nonzero value and a bounded audit can preserve every cancellation
handle. The exact mathematical value and certainty are unchanged, but serialized
expressions of newly constructed products can differ. This is intentional
representation migration accompanying an exact-completion fix. Regenerate
fixtures that pin those newly constructed expression bytes.
The wire schema is unchanged; cold import preserves the input expression, and
invalid or unproved children are still checked before cancellation. Distinct
nodes, conflicting handles and oversized audit graphs keep the existing path.
See the [R19 evidence and cost disclosure](../crates/hyperreal/PERFORMANCE.md#cold-domain-continuation-and-resource-audit-r19-2026-10-25).

## SVG circle and ellipse validation (10 November 2026)

Circle and ellipse fields are validated before hidden or unpainted selection.
Negative/nonfinite fields and missing required radii report malformed input
instead of becoming successful empty geometry. Valid selected-empty inputs do
not require sampled geometry, including positive radii below binary64 range.
Visible exact-positive radii lost at the sampling boundary report
`SvgError::Unsupported` (and CSGRS `IoError::Unsupported`), rather than malformed
input. Existing hidden zero-radius empty results are preserved; visible
zero-radius semantics remain unchanged. Ordinary visible geometry retains the
existing sampled model; this change does not introduce analytic ellipse/circle
source-fidelity guarantees.

## Cargo features

- **No dependency-named features.** Optional dependencies no longer create
  features of their own, so `stl_io`, `chrono`, `dxf`, `base64`,
  `serde_json`, `gerber-types`, `gerber_parser`, `ttf-parser`, `image`,
  `hypersdf`, `wasm-bindgen`, `js-sys`, `serde-wasm-bindgen` and `serde`
  are not valid `csgrs` features. Enable the capability feature instead, for
  example `stl-io` for `stl_io`, `image-io` for `image` and `sdf` or
  `metaballs` for `hypersdf`. The [README](../readme.md#features) lists them.
- **`image-io` enables no image codecs.** `image-io` depends on `image`
  without its default features. `curve::from_image` still takes an
  already-decoded `image::GrayImage`, and its regions are unchanged. CSGRS no
  longer turns on `image`'s format decoders and encoders or its `rayon`
  feature. A program that decodes or encodes image files, and relied on CSGRS
  to enable those formats, must request them in its own manifest, for example
  `image = { version = "0.25", default-features = false, features = ["png"] }`;
  Cargo unifies them with the CSGRS dependency. Without them, `image::open`
  and `image::load_from_memory` report an unsupported format at run time
  rather than failing to compile. DXF thumbnail reading under `dxf-io` is
  unaffected: the `dxf` crate requests the BMP codec it uses itself.

## Successive-operation research records (2026-10-25)

`SUCCESSIVE_OPERATIONS_RAW` now requires a new path and syncs each completed
row before the next step. The 18 TSV columns are unchanged; metadata comments
now contain an embedded build record and a final completion marker. Direct
Cargo builds identify themselves as unattributed. Use
[`scripts/successive-operations.py`](../scripts/successive-operations.py) for
source/compiler attribution, actual executable hashes and interruption status.
Historical timing records retain their original, weaker attribution.

## Dyadic product exponent normalization (2026-11-14)

`DyadicInterval::mul` now normalizes an out-of-range temporary exponent using
exact common factors or a budgeted mantissa shift, as squares and powers already
do. For example, `2^i32::MAX * 2` succeeds with mantissa `2` at exponent
`i32::MAX`. The original upper-boundary regression is retained with this exact
expectation. A lower-boundary hull `[-2,4] * 2^(i32::MIN-1)` likewise succeeds as
`[-1,2] * 2^i32::MIN`; an odd endpoint at that lower exponent remains `Overflow`.

This intentionally extends the former failure contract. Callers must not use
exponent-sum `Overflow` as a proxy for unrepresentability or as a resource guard.
For these formerly rejected inputs, product and normalization reservations may
now return `SizeExhausted` or `WorkExhausted` before representability is decided.
Use an explicit `DyadicBudget` and retain its typed outcome. Normalization growth
is charged before shifting; a fresh budget permits retry. These accounting units
do not bound actual CPU time or heap bytes. Previously successful in-range
products retain their exact bounds and work accounting. Empty/zero shortcuts and
serialized interval format are unchanged. No public name or feature changes.
