# Changelog

## [0.4.0] - Unreleased

- Distinguish lower and upper bounds in projected range forms. See
  [the replacement variants](../../docs/MIGRATIONS.md#projected-sketch-bounds-2027-01-01).

- Keep `DiagnosticOnly` sketch constraints out of residual extraction and
  candidate replay. The diagnostic and its metadata remain available in
  the construction certificate.

- Reuse small signed integers when an upper-triangular equation
  subtracts one from an integer right-hand side. This applies to
  dense, batched and sparse Bareiss back substitution.

- Reuse small signed integers when converting integer polynomial rows
  to exact real coefficients. Values outside the machine word retain
  their original arbitrary-precision magnitude and sign.

- Report refused storage when multiplying a bivariate polynomial
  by a factor in its first parameter. See the
  [migration notes](../../docs/MIGRATIONS.md#first-parameter-products-2027-01-01).

- Preserve the first work denial in quotient matrices and local
  Bernstein proofs. See the [migration notes](../../docs/MIGRATIONS.md#quotient-matrix-proofs-and-scoped-chart-images-2027-01-01)
  for both changed result types.

- Reject duplicate symbols in square Krawczyk proofs. Mixed affine
  and quadratic rows could otherwise certify incompatible equations.
  Report refused box and system tables. See the
  [migration notes](../../docs/MIGRATIONS.md#interval-proof-columns-and-storage-2027-01-01).

- Preserve the first work denial during primitive fiber reduction.
  See the [migration notes](../../docs/MIGRATIONS.md#primitive-fiber-reduction-2027-01-01)
  for the new result type and the effect on whole fibers.

- Report storage refusal and stopped work during curve substitution.
  Polynomial and rational Bézier reports share one status type.
  See the [migration notes](../../docs/MIGRATIONS.md#curve-substitution-outcomes-2027-01-01).

- Preserve cancellation and earlier work denials in direct rational
  root searches, bivariate square roots and bilinear reconstruction.
  Use the checked linear quotient writer for known roots. See the
  [migration notes](../../docs/MIGRATIONS.md#factor-search-receipts-and-linear-quotients-2027-01-01).

- Check rational scale storage before normalizing tensor images and
  tagged projections. Reuse the coefficient row and retain the number
  of completed eliminations on failure. A refused diagnostic buffer
  leaves tensor statuses and nested elimination evidence intact.
- Check scratch storage and cancellation while finding linear and
  quadratic witnesses for selected roots. Preserve the failure reason
  during field construction and source union. Reuse the coefficient
  screen for both rational and quadratic proposals.

- Return typed failures when selected-fiber isolation or refinement
  cannot reserve a row or interval. Preserve reported Bernstein cuts on
  exhaustion. Discard cancelled isolators, diagonal quotients and
  retained-field reductions before publishing a result.
- Withhold selected-fiber root counts after cancellation, including
  modular exclusions. Batched queries keep completed reports and mark
  the interrupted interval and all later intervals `BudgetExhausted`.
- Stop local image norms and subresultants at matrix construction and
  determinant row boundaries after cancellation. Preserve the original
  work receipt and discard partial coefficients.
- Retain the entire specialized source factor when both rows of a
  rational map vanish at the selected base. Preserve repeated roots
  and input axis order, without authorizing any finite image.
- Project absent and empty rows of a zero bivariate grid to the same
  zero norm on either axis. Keep strict selection and degree checks
  before allocating the constant result.
- Check foreign root selections before substituting them in
  `AlgebraicField::rational_function`. An interval containing zero or
  multiple distinct roots cannot stand in for an isolated root on the
  strength of a stored count. Reuse proved substitutions within a batch.
- Keep [proposal preprocessing failures](../../docs/MIGRATIONS.md#proposal-preprocessing-evidence-2027-01-01)
  in pass order. Count empty real root sets separately from skipped seeds.
- Preserve [direct solver evidence](../../docs/MIGRATIONS.md#direct-solver-evidence-2027-01-01)
  when a scalar sign proof excludes real roots or a checked operation fails.
  Affine, substitution and branch queries now inspect retained rows.
- Reject missing residuals and contradictory point or ball proofs in
  candidate replay queries and sketch fixture checks. Empty fixture
  replays must have zero counts.
- Extract proof forms for the remaining sketch relations, including
  planar direction and metric guards, reflections and soft objectives.
  Update [form and status matches](../../docs/MIGRATIONS.md#sketch-residual-form-coverage-2027-01-01).
- Handle [sparse factorization resource failures](../../docs/MIGRATIONS.md#sparse-factorization-resources-2027-01-01)
  during symbolic analysis, ordering and numeric elimination. A failed
  reservation or cancelled schedule withholds the entire report.
- Handle [sparse replay resource failures](../../docs/MIGRATIONS.md#sparse-replay-resources-2027-01-01)
  in exhaustive matches. Assembly and replay now report refused tables
  and work denial, including cancellation during batch replay.

- Handle [dense replay storage refusal](../../docs/MIGRATIONS.md#dense-replay-storage-2027-01-01)
  in exhaustive matches. A refused dense solve or simplex workspace
  now stops the operation before publishing any candidate.
- Sparse symbolic elimination returns `SparsePatternError::StorageUnavailable`
  when the source permutation or pivot schedule cannot be reserved.
- Exact affine rank analysis reports `Stopped(BareissError::StorageUnavailable)`
  when a workspace reservation fails. It withholds both ranks and nullity.
  A retry can reuse the same problem analysis.
- Use `run_proposal` and select one of four numerical methods.
  The report distinguishes the configured method from completed
  directions. See the [proposal migration](../../docs/MIGRATIONS.md#hypersolve-proposal-methods-2027-01-01).
- Symbolic Jacobians now propagate cancellation of an active row's
  weight even when a satisfied inequality, structural sparsity or
  fixed variables let the solver skip every derivative.
- Recursive quadratic constants and lifts now build their levels
  iteratively and share lower zero coefficients within a call.
  Dropping a complete or partial graph can still recurse.
- Scaling and mapping recursive quadratic values now preserve shared
  coefficient images within each operation. Traversal storage failures
  return `StorageUnavailable`. Long paths use an explicit work stack.
- Rename the tangent inequality to `tangent_nonnegative_dot_constraint`.
  See the [caller changes](../../docs/MIGRATIONS.md#hypersolve-tangent-inequality-2027-01-01)
  for the additional conditions needed to establish direction.
- Recursive ordered-field queries reject coefficients from other
  towers, including zeros. Lift an ancestor value or map a foreign
  value into the context field before using it.
- Cancelled recursive field maps preserve the work failure even on
  incompatible inputs. Copying a witnessed source now checks for
  cancellation before returning the tuple.
- Preserve the sign of a nested radical when a large outer root
  amplifies a small inner term. Require a certified projected zero
  and strict component signs before choosing the radical branch.
- Report cancellation separately from missing scalar signs. See the
  [quadratic sign migration](../../docs/MIGRATIONS.md#hypersolve-quadratic-signs-2027-01-01).
- Skip singleton axes during recursive tensor witness evaluation.
  Thousands of constant axes could previously overflow the stack.
- Use `represented_tensor_coordinates` for shared tensor bases.
  Strict signs and unit-scale masks now carry their failure reasons.
  See the [caller changes](../../docs/MIGRATIONS.md#hypersolve-represented-coordinates-2027-01-01).
- Affine images, vector products, direct and nested quotients and
  projective line intersections preserve refused working storage
  and exhausted product budgets. Cancelled point shortcuts stop
  before returning coordinates.
- Dense interval evaluation checks every selected source and uses
  recursive frames only for axes with positive degree. A tensor with
  thousands of constant axes could previously overflow the stack.
- Sketch construction certificates expose read-only reports. Access the
  verdict with `status()` and inspect the original candidate with
  `residual_replay()`. Certify again after editing the sketch.
- A missing unit invalidates a declared tolerance even when its sign is
  unresolved. The `UnknownToleranceSign` variant carries `missing_unit`.
  Invalid and unknown counts can overlap. Unit and degeneracy queries
  inspect current rows in standalone reports.
- Residual replay distinguishes mixed endpoint signs, undecided ball
  comparisons and invalid radii. The `BallSign` status retains the
  certainty of a uniform sign. Approximate decisions remain unresolved
  in candidate summaries.
- Nested Taylor joins use iterative enclosure and release. The graph entry
  budget covers suspended queries. Debug formatting summarizes each model.
- Polynomial construction reports storage refusal for term tables, histories,
  compositions and joins. Inspect `TaylorPolynomialTerms` by slice lookup or
  ordered iteration. `model_map` borrows the retained Taylor certificate directly.
- Jacobian and coefficient rules borrow local expressions during graph import.
  Small factorial divisors use the scalar integer constructor.

- Bivariate quotient compilation reports refused binding and output
  storage, including a binding failure with no requested outputs.

- Polynomial, composition and join queries borrow the retained monomials
  and report refused output and parameter tables.

- Taylor affine and noise operations report table storage refusal.
  A full ranking can replace a weaker column without an extra slot.

- Centered Taylor models, subdomain queries and ODE series report table
  storage failures. Dense partials use degree ranges to locate convolution
  pairs. Short derivative paths share traversal storage across requests.

- `ExpressionProgram::copy_definition` makes a budgeted editable copy.
  Coefficient construction now reports storage refusal for the sparse
  requests, graph, traversal stack and derivative lookup tables.

- Return `TryReserveError` when batched fiber counting cannot reserve
  the reports or initial Sturm cache. Check individual report statuses
  for refused cache growth on disjoint intervals.
- Distinguish refused storage and exhausted work from inconclusive
  selected-root and tuple signs. Both queries now return
  `Result<Option<Ordering>, UncertaintyReason>`. Only a nonrational
  coefficient can decline the integer chain to field arithmetic.
- Return field errors on refused ordered-field root, sign and Sturm
  workspaces. Implement the required `storage_error` conversion on
  coefficient contexts. Bernstein sign variations now use constant
  auxiliary space and still visit every sign predicate.
- Root isolation can discard a positive denominator when testing
  a residual against zero. Each Sturm member keeps its sign and
  common zeros still use the right-hand Taylor signs.
- Multiply integer Sturm coefficients by native exponents and cancel
  signed leading terms with a borrowed GCD when possible. Integer
  products, quotients and carries can still allocate internally.
- Handle the outer `PolynomialProofError` from
  `compose_univariate_polynomial_linear_fractional`. A denied work
  scope or unavailable coefficient row also blocks a Möbius root
  transform. Neither failure permits another expansion.
- Handle `TryReserveError` from `polynomial_restrict_to_interval`
  and `trivariate_restrict_to_box_bounds`. Both use in-place
  affine Horner steps and retain zero high powers.
- Rational Bernstein sign queries return `PolynomialProofError`
  on cancellation, work denial or unavailable storage. Each split
  of the two bounds consumes one shared refinement unit.
- `scale_polynomial_sum` scales both summands and preserves
  zero high coefficients in one checked row.
- Handle the outer reservation error on Bernstein subdivision batches
  and rational interval sign queries. Subdivision keeps deferred
  siblings on the heap. A failed row reservation clears its partition
  and reports `StorageUnavailable`.
- Bernstein subdivision charges one root-refinement unit per split.
  Handle `BernsteinSubdivisionStatus::BudgetExhausted` separately
  from `DepthLimit`. A work denial leaves no partial partition.
- Handle `BudgetExhausted` in Sturm isolation, interval refinement,
  represented-root conversion and signed square-root reports.
  Interrupted refinements keep the original interval and accepted
  step count. Repeat interrupted isolation from the source equation.
- Handle `AlgebraicRootComparisonStatus::BudgetExhausted` in
  exhaustive matches. A work denial or cancellation stops comparison
  before another proof and suppresses the order. Earlier refinement
  attempts remain available. Field transport checks the active scope
  even when reusing an identity or a cached substitution.
- Handle the outer `Result` from `translated_algebraic_root_difference`
  and `algebraic_root_affine_relation`. Refused proof storage and
  interrupted work stop the search. `Ok(None)` leaves the relation open.
- Use `BivariatePolynomial::compose_homogeneous` to distinguish insufficient
  degree, refused power tables or coefficient grids, and interrupted work.
- Use `BivariatePolynomial::exact_quotient` to distinguish a declined
  divisibility proof from unavailable storage or exhausted work.
  The new `sum`, `difference`, `product` and `partial_derivative` methods
  return reservation errors for their coefficient tables and rows.
- Handle `StorageUnavailable` on parameter lifts and on trivariate
  constraint and system elimination reports. Component discovery
  stops if it cannot reserve a checked content, interpolation or
  quotient row. Retry the original system after restoring storage.
- Handle `CurveIntersectionResultantStatus::StorageUnavailable` in
  exhaustive matches. A refused symbolic determinant row stops the
  projection before interpolation. A coefficient limit reached in
  elimination yields `BudgetExhausted` with no coefficients.
- Selected division now stops on a refused inverse proof row.
  Retry the same operands after storage becomes available. A
  denominator with a zero on a different sheet can still be used.
- Handle `ModularCoprimality::StorageUnavailable` in exhaustive
  matches. A refused residue row stops the prime trials. Fiber
  counts and square-free proofs also propagate refusals during
  interpolation, integer reconstruction and exact division.
- Use `BivariatePolynomial::certify_multiple_of` for a strict proof
  when the quotient is unnecessary. A declined proof leaves
  divisibility open. Tensor ratios and local fiber projections now
  preserve more storage and work failures, including cancellation
  before the constant ratio shortcut.
- Handle `AlgebraicFiberSubresultantError::StorageUnavailable` in
  exhaustive matches. Refused matrices and pivot minors stop the
  current order. Local images, diagonal deflation and fiber projection
  also distinguish refused coefficient tables from undecided proofs.
- Use `ProblemAnalysis::try_from(&problem)` to recover from a refused
  analysis table, dependency row or label copy. `Problem::analyze`
  keeps its allocating behavior.
- Images, fiber projections and tensor elimination now report refused
  quotient matrices through their existing storage outcomes. Two-root
  signs propagate checked proof storage failures before fallback.

- Prepared rational maps retain completed stages across calls. Retry
  the same map after `StorageUnavailable` during reduction, scaling,
  derivative construction or image selection. Affine, Möbius, square
  root and rational point images report a refused linear equation
  through their existing storage statuses.
- Handle `AlgebraicRootPolynomialImageStatus::StorageUnavailable` in
  exhaustive matches. Polynomial and rational images and shared-root
  arithmetic propagate refused selection rows. If a report cannot
  copy its map, its coefficient fields are empty and it carries no
  final representation.
- `root_isolation::prove_one_owned_root`, `square_free_for_proof`
  and `represented_root::refine_source_bounds` expose refused proof
  rows to callers. Bernstein counting and subdivision report unavailable
  conversion rows. `DenseTensorPolynomial::into_parts` transfers both
  buffers without copying.
- `DenseTensorPolynomial::reduce_axis_in_place` preserves the original
  tensor on uncertainty. Selected tuple signs, nested radical checks,
  tensor images and field imports report refused reduction rows as
  `StorageUnavailable`.
- Tensor shifts, diagonal and affine substitution, last-axis queries,
  bivariate conversion and coefficient packing check row reservations.
  Tensor images report refused input or substitution rows as
  `StorageUnavailable` and preserve the completed elimination count.
- `DenseTensorPolynomial::remove_independent_axis` classifies dependence
  and resource failures before changing the tensor.
- Quadratic tensor norms distinguish refused rows from dimension
  overflow. Tensor images retain the failing report. Handle the new
  `AlgebraicFiberProjectionStatus::StorageUnavailable` in exhaustive
  matches on fiber projections.
- Dense tensor scaling, addition and subtraction return `None` if
  shape or coefficient storage is refused, including zero and unit
  scales and sums with different extents.
- `represented_order` preserves the reason a strict comparison of
  selected roots stopped. `represented_affine_relation` can certify
  identity across different defining equations and distinguishes a
  missing certificate from a resource refusal.
- `represented_tensor_coordinates` reports why a shared affine basis
  could not be built. Vector dot and cross products
  now preserve a failed basis proof and respect denied work even
  for exact point vectors.
- `represented_quarter_turns` certifies an origin-centered rotation
  between two vectors of selected roots. A missing certificate leaves
  other proofs open. A resource failure stops the search.
- `represented_policy_sign` and `represented_order_to_real` preserve
  storage refusal during strict comparison.

- Selected polynomial convolutions report length overflow and refused
  coefficient buffers as `SelectedPolynomialArithmeticError::StorageUnavailable`.
  Optional inverse construction and replay propagate storage uncertainty.
- Candidate residual queries check current row statuses in linear time
  at worst. Stale counters could previously certify an unresolved row or
  hide a violation after a report was edited.
- Dense proposal engines solve for free variables only. Fixed variables
  previously consumed pivots or part of the step limit, and an unavailable
  fixed derivative could trigger finite differences for the entire model.
- Dogleg and Powell hybrid preserve small gradient directions and
  interpolate short segments inside the trust-region model. Small positive
  squared lengths could previously trigger a zero step or a singularity.
- Candidate and sketch domain reports now inspect the current proof rows
  when querying validity or a violation. These queries can take linear time.

- Bounded ordered-field root isolation requests complete isolation when it
  cannot decide the range order or a required boundary sign. Earlier versions
  could omit an endpoint or repeated subdivision root and report success.
  A cancellation observed before returning now yields `BudgetExhausted`.
  Isolated roots are emitted in subdivision order across deflation restarts.

- Taylor model joins now account for the parameter map, node demand counts
  and value slots together. Recipes with tight structural budgets may require
  more entries or work to reproduce their previous certified result.

- `ExpressionProgram::taylor_model_with` (`taylor-model`) takes a
  `TaylorRemainder`. `taylor_model` keeps `Lagrange`, the bounded order n+1
  coefficients. `MeanValue`, for order-one models only, bounds the remainder
  by each regular Jacobian entry's deviation over the domain from its center
  coefficient, times its variable's shift.
  - It reuses the regularity proof's Jacobian enclosure, so no second-order
    coefficients are bounded.
  - It is also of second order in the domain width, usually with a larger
    constant.
  - Other orders return the new `TaylorError::RemainderOrder`.
  - `Adaptive` keeps the mean-value form when, for every output, its width is
    at most 1/16 of the polynomial range width. That remainder can be wider
    than `Lagrange`. If any output exceeds the threshold, all outputs use
    the intersection with the Lagrange bound. Other orders and variable-free models use `Lagrange`.
  - `TaylorRemainderTerm::kind` reports which form each term belongs to.
  - `TaylorModel::remainder_form` retains the requested selection for replay,
    including for empty domains and adaptive models that use a single form.
  - For a mean-value term, `request_index` names the first-order coefficient
    and `coefficient_bound` encloses its deviation. For a Lagrange term they
    identify and bound an omitted normalized partial of order n+1.

- `ExpressionProgram::ode_taylor_coefficients` (`taylor-model`) encloses the
  normalized Taylor coefficients `x^(k)(tau)/k!` of solutions of
  `x' = f(t, x)` over a time interval and a state box with the univariate
  Taylor-mode recurrence `x_(k+1) = [f(t, x)]_k / (k + 1)`. It reuses the same
  per-primitive recurrences as `taylor_model`, and `OdeBinding` maps binding
  slots to time or state lanes. It returns `None` when a recurrence is
  unavailable on the boxes. New `TaylorError::OdeShape` reports mismatched
  shapes.
  - The entry limit now covers both the retained coefficient table and the
    per-step table of binding series. Reading and emitting initial lanes
    consumes graph work even at degree zero. A nonempty time interval and
    zero state lanes give a completed empty table at any degree.
  - Integer-power recurrences retain exact binomial factors when a derived
    exponent falls below `i64::MIN`. This applies to centered Taylor models
    and ODE coefficients.

- `taylor-model` computes the exact centered coefficients with the same
  Taylor-mode recurrences in exact `Real` arithmetic, instead of generating
  repeatedly differentiated partial formulas and evaluating them at the center.
  The formulas are generated only when a recurrence is unavailable or when
  requested. **Breaking:** `TaylorModel::coefficient_program` now takes a graph
  budget and returns a freshly generated `CoefficientProgram`; use
  `TaylorModel::coefficient_requests` for the request list. Coefficients,
  remainders and images are unchanged (generated formulas agree exactly with
  rational coefficients and to 2^-70 otherwise in the tests). Model
  construction is 3–49% faster at order 2 and 66–99.8% faster at order 8 (a
  rational conic coordinate at order 8: 170 ms to 0.32 ms); polynomial and
  composition re-differentiation is 23–45% faster. This removes the fixed
  small-model overhead of the interval recurrence entry below.

- `taylor-model` bounds each degree-(n+1) remainder partial with interval
  Taylor-mode recurrences over the domain box instead of natural evaluation of
  repeatedly differentiated partials. Integer powers compose certified power
  images. Natural evaluation remains the fallback when a recurrence meets a
  domain boundary or zero divisor. Remainders are much tighter at higher orders
  (`1/(1+x)` on [-1/4, 1/4] at order 6: about 2e26 to 1.2e-3), some models that
  previously failed with a zero-containing generated partial now build, and
  `apply`/`join` quotients improve over wide ranges.
  Model construction in the Taylor benchmarks is 4.7–34% faster where it
  builds transcendental or rational models (fresh builds of sine/cosine models
  about 30% faster); builds of tiny polynomial models of 16–45 µs gain a fixed
  1–3 µs (+3% to +8%).

- `taylor-composition` adds `Arc<TaylorModel>::apply` and
  `TaylorPolynomialModel::apply`, which build a certified outer model of an
  exact program over the current certified range, centered at its midpoint,
  and compose through it. Division and transcendental maps of generated models
  no longer need a hand-built outer model.

- Add opt-in `taylor-combination`: `Arc<TaylorModel>::join` and
  `TaylorPolynomialModel::join` append an independently built model's rows,
  re-expanded exactly about the receiving center with every truncated term and
  the operand's complete remainder retained, so later polynomial maps combine
  models from different sources, centers and orders over shared parameters.
  `TaylorOperand` accepts original and generated models; `joined` exposes each
  retained operand.

- Taylor remainder monomials and `PowI` interval evaluation compute positive
  integer powers exactly before regridding them outward, instead of using the
  general rational-power image. Results are identical. A long-horizon correlated
  rotation runs 12.5–15% fewer instructions.

- **Breaking:** `work_budget::BudgetExceeded` fields are private. Use the
  `kind()`, `limit()`, `used()` and `requested()` accessors, which return exact
  `u64` counts, and `BudgetExceeded::new` to build an expected receipt. On
  32-bit targets coefficient-growth denials no longer saturate their limit and
  observed bit length at `usize::MAX`. The receipt keeps its size. See
  [the migration note](../../docs/MIGRATIONS.md).

- Add a strict half-line constraint so oriented G1 tangent replay rejects a
  zero tangent. A zero tangent was previously accepted as an oriented join.

- `certify_interval_box_candidate` no longer builds a whole-box verdict from
  rows checked only at the box center. `x³ = 0` previously certified
  `[-1, 1]` and reported a violation on `[0, 2]`.

- Check cancellation once more before `with_cancellable_budget` publishes.
  A token cancelled after the callback's last instrumented unit previously
  let `Ok(value)` escape. See [the migration note](../../docs/MIGRATIONS.md).

- Enforce `with_coefficient_bit_limit` on the final coefficients of
  `DenseTensorPolynomial::sum_products`. The fused sum previously published
  `256 - x²` under a nine-bit limit.

- Reject non-finite linear proposals. Normal equations and BFGS could return
  successful NaN steps from finite overflowing inputs, and normal equations
  accepted NaN input. `LinearSolveError` and `ConvergenceReason` gain typed
  non-finite variants. See [the migration note](../../docs/MIGRATIONS.md).

- Keep approximate residual-ball receipts out of exact satisfaction summaries.
  The affine interval-box facade previously promoted approximate receipts,
  including nonzero equality residuals, to `Certified`. Failed-constraint
  diagnostics now retain their qualification.

- Add `DomainCheckStatus::Approximate { valid, stage }`. The domain preflight
  previously counted approximate predicate answers as exact domain
  certificates; a negative square-root operand could be `CertifiedValid`.
  See [the migration note](../../docs/MIGRATIONS.md).

- Evaluate each `finite_difference_jacobian` column at the variable's context
  binding. A rebound free variable previously stepped from its model value, so
  `x²` bound at 3 with model value 1 and step 1 gave −5 instead of 7.

- Require certified comparisons for pivot selection, elimination and
  containment in `certify_affine_krawczyk_box` under both predicate policies.
  Under `APPROXIMATE_512` a terminal approximation could previously certify a
  rootless box, report uniqueness for dependent rows, or accept a root that
  fails an original equation. Such cases now return their unresolved status.

- Require certified comparisons when classifying a univariate quadratic
  Krawczyk row. An unresolved containment or contraction comparison can now
  return `Undecided` under `APPROXIMATE_512`.

- Require certified comparisons for univariate quadratic alpha reports under
  both predicate policies. A zero residual with an unresolved derivative now
  returns `Undecided`. An approximate comparison can no longer classify a
  nonroot as an exact simple root.

- Require a certified nonnegative radius for interval-box and Krawczyk
  certificates. An unresolved radius sign returns the existing typed error
  even when the caller permits approximate terminal predicates.

- Compile native bivariate polynomial quotients into shared expression/Jacobian
  programs with exact coefficients, ordered bindings, original denominator guards
  and explicit graph/work budgets.

- Add opt-in sensitivity-retained Taylor noise enclosures for repeated affine
  observations, retaining exact sources, shared selected monomials and every
  omitted contribution in distinct residual bounds.


- Add opt-in certified Taylor model composition, preserving both source proofs,
  full outer-domain inclusion, generated polynomial/cross-remainder evidence and
  the complete outer residual. Generated results accept subsequent model maps.

- Add opt-in exact QR coordinate construction with orthogonality and reconstruction evidence.

- Add opt-in exact source-bound coordinate transitions for direct chart transport.

- Add opt-in polynomial output maps over existing Taylor models, retaining exact
  coefficients, every truncated term and residual cross-product, shared proof
  stages, checked subdomain reuse and source/map replay. `taylor-polynomial`
  leaves established feature sets unchanged. `TaylorRange` reuses the existing
  Cartesian range carrier, including empty/unit distinctions.

- Add source-bound nonlinear program composition with explicit binding selection,
  shared nodes, retained inner domain checks and original-source replay. Existing
  Jacobian/Taylor consumers retain the guard prefix when certifying final values.

- Add opt-in fixed-size Jacobian projections retaining source/domain evidence,
  checked rectangular shapes and shared graph/native copy budgets.

- Add opt-in exact coordinate programs with STRICT inverse proofs, shared graph substitution and replayable source association.
- Add source-bound affine Taylor forms with exact coefficient combination, retained original residual coordinates, subdomain reuse and composed-map replay.
- Add optional demanded sparse normalized partials and exact-coefficient Taylor
  models with explicit certified remainders, source guards and analytic-domain
  evidence. Subdomain reuse preserves the global remainder; replay rebuilds
  coefficients and proof from original definitions. Graph/native budgets retain
  scalar-refinement and heap-byte exclusions.

- Add graph-bounded `ExpressionProgram::jacobian` construction through the
  existing symbolic derivative rules and shared source references. Retain source
  guards, ordered variables and replay by regeneration. This does not establish
  global smoothness or bound all scalar arithmetic and payload costs.
- Correct identity-power derivatives at a zero base while retaining the base's
  original domain guards; `x^1` no longer introduces an artificial `x != 0` guard.

- Add experimental `interval-program` evaluation of owned expressions over
  dyadic input boxes. Preserve
  source guards, including Expr's exclusion of zero-to-zero. Refuse partial
  domains instead of treating their images as complete field evidence. Graph
  and dyadic budgets remain separate; Hyperreal constant refinement and symbolic
  derivative construction still lack whole-operation resource accounting.

- Add experimental `expression-program` support for immutable flat symbolic
  definitions, explicit ordered bindings, validated DAG replay, and exact scalar
  evaluation. Preserve source guards and typed scalar failures. Structural work
  and entry limits include cancellation and retry; they do not bound scalar
  arithmetic or heap bytes. Optional `serde` retains validated Hyperreal scalar
  definitions. This is not an interval field or validated ODE implementation.

- Preserve the exact integer-power derivative at `i64::MIN` using a quotient
  whose exponent remains representable, including repeated differentiation and
  the nonzero-base domain. Report an unavailable dense symbolic-Jacobian
  conversion through `DenseSolverEstimateUnavailable` instead of a zero entry.

- Add `resultant_bivariate_perturbation_ordered_field` and
  `OrderedFieldResultantPerturbation` to retain finite-contact projections beside
  common supports. Reuse the existing ordered-field determinant authority and
  count original coefficient-context calls across all lifted work. A zero
  formal resultant remains explicit; candidate evidence still requires branch,
  domain and denominator validation.
- Complete an exact selected-field sign through the strict counterpart after
  the approximate-selected whole-value attempt declines. Preserve successful
  predicate order, shared work scopes and bounded speculative declines. See the
  [admission](../../docs/research/implicit-shared-sections-2026-11-08.md).

- Expose `bivariate_topology::bivariate_polynomial_gcd` through the checked
  rational-coefficient factor reducer used by curve topology. Hypercurve reuses
  it to distinguish selected and unselected denominator components. Projection
  limits and counted work remain separate from total arithmetic and memory.

- Add `ordered_field_resultant_bivariate` over an existing exact ordered
  coefficient context, including correlated selected algebraic values. Share
  the pivot-free determinant recurrence, preserve original polynomial scale,
  use compact constant-resultant powers and ragged scans, and propagate typed
  context/storage/resource failures. Native topology and rational-map preimage
  integration remain open. See the [qualification](PERFORMANCE.md#r06-selected-coefficient-bivariate-resultants-2026-11-04).

- Decompose rational vertical polynomial content into selected closed interval
  components with defining exponents and residual graph attachments. Preserve
  exact content/quotient reconstruction. Event point roots describe the
  nonvertical part; consult `vertical_components()` for whole intervals.
  `graph_equation()` distinguishes residual support from the full geometry.

- Add `certify_univariate_polynomial_nonnegative` with an explicit policy
  restricted to certified stages. Shared Sturm counts and inward Taylor signs
  cover repeated and endpoint roots; unresolved decisions remain `None`.
  Sign-cell subdivision and coefficient arithmetic have no total-work bound.

- Add `with_coefficient_bit_limit` and `observe_coefficient_bits`. Integer
  polynomial Bareiss entries, pseudo-quotient multiplication matrix entries and
  exact rational dense tensor products report their bit lengths, and one above
  an active limit fails the scope with `WorkKind::CoefficientGrowth` instead of
  being used. The bound is deterministic but covers only these constructions;
  it is not a memory bound.

- Add cooperative cancellation to work-budget scopes. `CancellationToken` can be
  cancelled from any thread; `with_cancellable_budget` then fails the next
  instrumented unit or exhaustion check with `WorkKind::Cancellation` and
  publishes no value. Outer tokens stop nested scopes; inner tokens do not
  poison their parents. `WorkBudget::UNLIMITED` bounds a scope by cancellation
  alone. Cancellation is not a wall-clock deadline: uninstrumented arithmetic
  between checks still runs to completion.

- Reuse one prepared Sturm chain for complete root-isolation counts until the
  temporary polynomial changes by exact deflation, preserving remainder and
  refinement limits.

- Keep selected polynomial field/value diagnostics shallow so shared coefficient
  towers do not expand into diagnostic trees.

- Reduce repeated rational bivariate factors for finite-fiber topology while
  retaining the original polynomial, its exact scalar and factor exponents.
  Checked selected-root and open-branch memberships preserve multiplicities
  separately from the reduced support. Native consumers replay the original
  definition; vertical components and algebraic-coefficient admission remain
  separate capabilities. Configured degree and shared work limits still apply.

- Admit empty topology for first-coordinate-only rational polynomials whose
  complete closed-domain projection has no source roots. Retain original
  equations and degree/work controls; whole vertical components retain their
  interval records and make a finite-fiber query return `VerticalComponent`. Empty fiber queries and native consumers remain exact.

- Normalize invertible native rational quotients and selected-field denominators
  with verified modular or Bezout inverses, retaining nonunit local quotients.
  Proved parent images keep their original relations, multiplicity and selectors.
  Strict sign filters refine selected roots over guarded coefficient enclosures;
  rational coefficients keep their existing exact remainder path and work cost.
  Original source graphs survive enclosure, repeated reciprocals and fresh replay.

- Prove correspondence between independently selected equal generators before
  adjoining an independent coordinate. Retain the original relation, selector,
  multiplicity and source origin while using a certified linear reduction.
  Existing join recipes re-establish the relation during fresh replay; serialized
  coordinate expressions may change. Promotion accounting and typed retry remain.

- Exact scalar witnesses ignore structurally zero tensor padding after selected
  source reduction. Constants and mixed tensors no longer require witnesses
  for unused generators; their native fields and source selections stay intact.

- Evaluate polynomial coefficients from admitted selected fields at represented
  scalars without projecting their dependencies. Exact arithmetic reuses stored
  zero and unit identities after field alignment; division still validates its
  denominator before publishing an admitted value.

- Add configured-depth use of the complete ordered-field Sturm isolator.
  Separation and singleton refinement share the same implementation as the
  unrestricted API. Reached local depth limits return `BudgetExhausted` with
  no partial roots, while shared work accounting remains active.

- Selected-field joins retain validated source-generator correspondences.
  Reusing either original operand or a corresponding generator from another
  join preserves its existing authority instead of adjoining a duplicate root.
  Definition graphs retain the join recipe and re-establish these relations
  through strict source and selection replay.
  Replay validates original rational denominators before retaining shared
  coordinate nodes, preserving native re-export structure. Negative
  denominators remain valid after exact sign normalization; zero stays invalid.

- Selected polynomial joins retain the first native base when the ordered
  source union adds no axes and the existing foreign-field embedding adds no
  radical. Subsequent joins preserve polynomial ancestors instead of appending
  those generators again. New radical extensions keep the existing replay path.

### Breaking

- `SelectedPolynomialDefinitionNode` gains `JoinedField`; exhaustive matches
  and graph format owners must handle the new operation record. Existing
  records retain their meanings. Joined fields intentionally export their
  construction dependencies instead of an unrelated polynomial selection.

- Prepared problem objects are replaced by immediate analysis. The `prepared`
  module and `PreparedProblem`, `PreparedProblemFacts` and
  `PreparedConstraintFacts` become `ProblemAnalysis` (returned by the new
  `Problem::analyze`), `ProblemFacts` and `ConstraintFacts` in the `analysis`
  module; `facts_depend_on_symbol` stays at the crate root.
  `symbolic_jacobian_prepared` becomes `symbolic_jacobian_with_analysis`.
- Prepared residual and block types are renamed: `PreparedAffineResidual`,
  `PreparedQuadraticResidual`, `PreparedUnivariateQuadraticResidual`,
  `PreparedLinearTerm`, `PreparedQuadraticTerm`, `PreparedSolverBlock` and
  `PreparedSolverBlockFacts` become `AffineResidual`, `QuadraticResidual`,
  `UnivariateQuadraticResidual`, `QuadraticLinearTerm`, `QuadraticTerm`,
  `SolverBlock` and `SolverBlockFacts`. Replace `prepare_affine_residual`,
  `prepare_quadratic_residual` and `prepare_univariate_quadratic_residual`
  with each type's `from_expr`. `SolverBlockRowKind::PreparedAffine` and
  `AffineUnprepared` become `AffineForm` and `AffineWithoutForm`, and
  `ExprEvalError::PreparedShapeMismatch` becomes `ResidualShapeMismatch`.
- `PreparedSparseLinearSystem`, `prepare_sparse_linear_residual_system` and
  `replay_sparse_linear_residual_batch_prepared` are replaced by
  `SparseLinearSystem::from_terms` and its `replay_candidate` and
  `replay_batch` methods.
- `build_equality_substitution_classes`, `build_sketch_workplane_frame` and
  `build_sketch_workplane_frame_with_policy` are renamed
  `equality_substitution_classes`, `sketch_workplane_frame` and
  `sketch_workplane_frame_with_policy`.
- `solve_dense_linear_system_bareiss`, `replay_dense_linear_residuals` and
  `arithmetic_algebraic_root_representations` take an explicit
  `PredicatePolicy`. Reports record the evidence consumed:
  `BareissSolveReport::certainty`, `BareissDeterminantReport::method`,
  `DenseResidualReplayReport::certainty` and
  `DenseResidualReplayRow::certainty` are new, dense replay rows no longer
  store `residual`, and `CertifiedCandidateStatus::BallSign` records
  `certainty` and `satisfied`.
- `AlgebraicRootKind` and `AlgebraicRootRepresentation::kind` are removed.
  `exact_rational_witness` is replaced by `exact_point_witness`, which can
  return any exact `Real`, not only a rational.
  `CurveIntersectionResultantSample` and
  `CurveIntersectionResultantReport::samples` are removed; reports retain the
  resultant coefficients without reconstruction samples.
- Exhaustive status and error enums gained variants, which also shifts their
  implicit discriminants. Algebraic-root arithmetic, binary-transform,
  polynomial-image and rational-image statuses and
  `CurveIntersectionResultantStatus` gain `BudgetExhausted`; arithmetic and
  evaluation statuses gain `ComputedExactRealWitness` or
  `EvaluatedExactRealWitness` for exact `Real` results without a rational
  payload; `AffineIntervalError` and `QuadraticIntervalError` gain
  `UnknownVariableRadiusSign`; `AlgebraicRootRationalImageStatus` gains
  `ImageIntervalDisjoint`.
- `AlgebraicRootPolynomialImageStatus::NonMonotoneImage` is replaced by
  `ImageIsolationFailed`. A polynomial image no longer has to be monotone on
  the source interval; it fails only when bounded refinement cannot certify
  one image root.
- Requires `hyperreal` 0.14, `hyperlattice` 0.7 and `hyperlimit` 0.5; `Real`
  and the re-exported Hyperlimit predicate types come from those releases.

### Added

- Complete ordered-field root isolation reuses exact Sturm counts for simple
  and repeated roots, retaining original-equation selectors and shared work
  accounting. The bounded Bernstein entry point keeps its fallback contract.

- Shared selected-polynomial field/value definitions retain original selectors,
  native radicals and rational coordinates. Strict replay validates every record
  and denominator before publishing outputs, with an explicit graph-node limit.
  The scalar graph supplies format owners with exact data; geometric native
  interchange still requires its own integration.

- Certified closed bounds for retained selected-polynomial values validate
  containment and refine by exact comparisons without independent root images.
  Shared refinement limits preserve typed refusal and larger-budget retry.

- Exact joins of independently selected polynomial fields retain native and
  polynomial generator embeddings, original singleton selectors, and finite
  denominator proofs for further arithmetic and selected constructions.

- Retain arbitrary finite-degree polynomial extensions and dependent rational
  values over selected coefficient fields. Exact root counting validates open
  singleton selectors, including repeated roots; denominator guards are checked
  at the selected root. Native quadratic fields remain shared dependencies.
- Compose bivariate equations with polynomial homogeneous coordinates in one
  retained recursive coefficient field. The result preserves selected algebraic
  dependencies and denominator factors for subsequent exact root isolation;
  it does not select a geometric branch or extend a rational chart domain.
- `PredicatePolicy`, `PredicateOutcome`, `PredicateCertainty`,
  `PredicateSign`, `classify_real_sign_predicate` and
  `compare_real_predicate` are re-exported from Hyperlimit.
- The `work_budget` module (`with_budget`, `WorkBudget`, `BudgetOutcome`,
  `BudgetExceeded`) limits instrumented root-subdivision and
  algebraic-promotion attempts across nested synchronous calls and reports
  exhaustion as a typed failure. It does not bound every solver path, scalar
  arithmetic, memory or elapsed time.
- Exact multivariate polynomials: `BivariatePolynomial`,
  `TrivariatePolynomial`, `QuadrivariatePolynomial` and
  `DenseTensorPolynomial`, with exact division
  (`divide_univariate_polynomial_exact`, `divide_bivariate_polynomial_exact`),
  `greatest_common_divisor_univariate_polynomials_exact`, `square_free_part`,
  `univariate_polynomials_modular_coprimality`, and the `exact_factor`,
  `quotient_ring`, `bivariate_arithmetic` and `trivariate_arithmetic`
  modules.
- Exact eliminations: `resultant_bivariate_polynomial_system`, trivariate,
  quadrivariate and tensor constraint resultants and subresultants (for
  example `resultant_trivariate_polynomial_univariate_constraint` and
  `subresultant_trivariate_polynomial_system`), bivariate component and
  axis-factor extraction, and parameter lifts
  (`linear_parameter_lifts_bivariate_polynomial_system`).
- Algebraic fibers: count, isolate and project the roots of a bivariate
  polynomial at an algebraic parameter
  (`count_bivariate_fiber_roots_at_algebraic_parameter`,
  `isolate_bivariate_fiber_roots_at_algebraic_parameter`,
  `project_bivariate_fiber_at_algebraic_parameter`).
- Represented algebraic roots: the `represented_root` module for exact values,
  intervals and ratios built from isolated roots, `RealInterval`,
  `square_root_algebraic_root_representation`,
  `represent_algebraic_tensor_image`,
  `transform_algebraic_root_rational_images`,
  `algebraic_root_affine_relation`, `translated_algebraic_root_difference`
  and `compose_univariate_polynomial_linear_fractional`.
- Ordered-field root tools (`isolate_ordered_field_polynomial_roots`,
  `ordered_field_sign_at_selected_root`, `sign_at_selected_root`,
  `sign_at_selected_tuple`) and the `recursive_quadratic_field` and
  `radical_expression` modules.
- `solve_dense_linear_system_bareiss_multi_rhs`,
  `solve_sparse_linear_system_bareiss_minimum_degree`, and
  `project_origin_onto_simplex` (also
  `project_origin_onto_simplex_with_config`), which returns the exact closest
  point, squared distance and barycentric evidence for small convex hulls.

### Changed

- License is now `MIT OR Apache-2.0` (was `Apache-2.0`).
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.3.0 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.
- `ordered_field_polynomial_sign_remainder` reduces a dividend at least four
  degrees above the modulus along its Horner sequence. The remainder is the
  same polynomial; a degree-192 dividend by a degree-6 modulus takes 2,430
  field products instead of 19,635.
- Quotient-ring reductions of exact rational polynomials, including tensor
  reduction at selected source tuples and local algebraic field reduction,
  use integer pseudo-division without first removing the dividend's integer
  content. Results are unchanged. With the previous item, Hypercurve's
  chamfered bevel stroke round trip takes about 15 s instead of about 60 s.

### Fixed

- Use the inverse BFGS update for the named numerical route. Earlier builds
  used DFP, which agrees with BFGS on scalar problems but can propose a
  different second step on coupled affine rows.
- Preserve active row positions and the sign of violated strict inequalities
  in dense proposals. Stopping comparisons now handle residuals and steps
  whose squared lengths overflow or underflow. Unavailable required dense
  controls and coordinate projections return `EvaluationFailed`. Drag rows
  now form the weighted displacement before binary64 projection, so distinct
  targets with the same rounded coordinate can still drive a step.
- Require certified comparisons for exact modified-Newton seed bounds. A
  quadratic seed requires proof that exactly one root meets both bounds.

- `certify_multivariate_quadratic_krawczyk_box` no longer scales its
  contraction bound by the variable radii. The old bound could report
  `CertifiedUniqueRoot` for a box that contains two roots.
- `certify_candidate_domains` checks that the base of `powi(0)` is nonzero
  (`DomainCheckKind::ZeroPowerBaseNonZero`), because Hyperreal leaves `0^0`
  undefined. Previously only negative exponents were checked.
- Curve-intersection resultants report an undecided vanishing top coefficient
  as `UndecidedCoefficient` instead of `InterpolationDivisionFailed`.

### Removed

- The placeholder `hypersolve` binary target.

For 0.3.0 and earlier, see [crates.io](https://crates.io/crates/hypersolve/versions).
