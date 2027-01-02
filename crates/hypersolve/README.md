<h1>
  Hypersolve
  <img src="./doc/hypersolve.png" alt="Hypersolve logo" width="144" align="right">
</h1>

Exact-aware symbolic constraints, direct subproblem solvers, candidate
certification, and explicit numerical proposal adapters for the Hyper stack.

Hypersolve represents variables and residuals with `hyperreal::Real`, analyzes
their algebraic structure, solves supported exact subproblems, and records
whether a proposed candidate was certified, violated, or left unresolved. It
is not a claim that every nonlinear problem can be solved exactly, nor is its
dense floating-point proposal loop a source of topology truth.

Domain geometry remains owned by Hyperlimit, Hypercurve, Hypertri, and their
consumers. Hypersolve owns reusable equation structure and certification.

This README describes crate version `0.4.0`.

## Primary types

| Type | Role |
| --- | --- |
| `Expr`, `SymbolId`, `ExprFacts`, `ExprDegree` | Symbolic residual and structural facts |
| `Problem`, `Variable`, `Constraint` | Solver model |
| `ProblemAnalysis`, `ConstraintFacts`, `SolverBlock` | Dependency, degree, affine, polynomial, and sparsity analysis |
| `EvaluationContext`, `ResidualEvaluation` | Exact candidate bindings and residual values |
| `AffineResidual`, `QuadraticResidual`, `UnivariateQuadraticResidual` | Recognized exact subproblems |
| `CandidateCertificationReport`, `CandidateDomainReport` | Candidate proof, violation, uncertainty, and domain evidence |
| `AlgebraicRootRepresentation` | Isolated exact algebraic root carrier |
| `work_budget::{WorkBudget, BudgetOutcome, BudgetExceeded, CancellationToken}` | Shared synchronous refinement/promotion accounting with typed exhaustion and cooperative cancellation |
| `SolverConfig`, `SolverState`, `SolveReport` | Explicit proposal-engine state and diagnostics |
| `SketchSolveProblem`, `SketchConstraintBuildReport` | Sketch-specific equation construction and reports |

## Install

Add hypersolve 0.4.0 to a project with `cargo add hypersolve`; it requires Rust
1.95 or newer. The examples below are checked in; from the root of a
[CSGRS source checkout](../../readme.md), run:

```sh
cargo run -p hypersolve --example basic
```

The Krawczyk example certifies a box around the positive solution of
`x² = 2` and `x² + y² = 4`. It checks each coordinate's Newton displacement,
image bound and contraction bound. Tightening the box shows how the
computed bound can exceed a radius even when the fixed-point image fits.

```sh
cargo run -p hypersolve --example krawczyk_certificate
```

Hypersolve has no default features. `dispatch-trace` is for exact-dispatch
instrumentation and does not change the mathematical API.

## Quick start

This checked example evaluates and certifies the candidate \(x=2\) for
\(x^2-4=0\).

<!-- quickstart:start -->
```rust
//! Certifying an equality at the exact candidate already bound in a problem.
use hyperreal::Real;
use hypersolve::{Constraint, Expr, Problem, certify_candidate, context_from_problem};

/// Replay x² − 4 at x = 2 and require the sole active row to be certified satisfied.
fn main() {
    let mut problem = Problem::default();
    let x = problem.add_variable("x", Real::from(2));
    let x_expr = Expr::symbol(problem.variables[x.0 as usize].symbol, "x");
    problem.add_constraint(Constraint::equality(
        "x squared is four",
        x_expr.clone() * x_expr - Expr::real(Real::from(4)),
    ));

    let analysis = problem.analyze();
    let candidate = context_from_problem(&problem);
    let certification = certify_candidate(&analysis, &candidate);

    assert_eq!(certification.certified_satisfied_rows, 1);
    assert!(!certification.has_certified_violation());
}
```
<!-- quickstart:end -->

Run it with:

```sh
cargo run -p hypersolve --example basic
```

## Solver model

```text
Expr + Variable + Constraint
             │
          Problem
             │ analyze
       ProblemAnalysis
        ┌────┴───────────────┐
 exact/direct routes    numerical proposal
        │                        │
        └──────── candidate ─────┘
                     │
       domain preflight + exact replay
                     │
       certified / violated / unknown
```

Structural analysis is intentionally reusable. It records dependencies,
degrees, constant/affine/polynomial rows, sparse Jacobian structure, and solver
blocks before an algorithm is selected.

## API guide

### Expressions, models, and evaluation

- `Expr::{real, symbol, structural_facts, dependencies, simplify, derivative,
  eval_real}` builds and inspects symbolic residuals. Standard arithmetic and
  supported elementary functions compose expressions.
- `Variable::new` and `Variable::with_bounds` create variables directly.
  `Problem::{add_variable, add_constraint, analyze}` is the usual model path.
- `Constraint::equality` creates a zero-residual equation;
  `ConstraintKind` identifies other row semantics.
- `context_from_problem`, `EvaluationContext::bind`, and
  `evaluate_residuals` create and evaluate exact candidates.
- `jacobian::symbolic_jacobian` and `symbolic_jacobian_with_analysis`
  differentiate symbolic rows and return dense binary64 proposals. These
  matrices include derivatives with respect to fixed variables. Forward
  differences leave the corresponding columns zero.
  For either `g >= 0` or `g > 0`, the weighted proposal residual is
  `w * max(-g, 0)`. At `g(x) = x = -3` with weight 2, both symbolic APIs
  and a unit forward difference give −2. At a known zero, the symbolic
  APIs choose a zero row. Certify strict feasibility separately because
  the numerical hinge also vanishes on the excluded boundary.
- Finite differences require a nonzero binary64 step and a finite estimate
  for every weighted row and difference quotient. Each exact residual
  retains two independent projection results. For example, scaling
  `2^1024` by `2^-1024` gives a weighted estimate of one even though the
  unweighted value overflows. An unavailable weighted estimate stops
  the dense solver with `EvaluationFailed` and retains the exact rows.
- After exact replay, each active row checks its original scalar constants
  and current symbol bindings around numerical projection. This includes
  terms such as `x - x` that coefficient extraction can eliminate. A stopped
  source leaf cancels both estimates. A stopped weight alone cancels just
  the weighted estimate. Unused bindings and inactive constraints have no
  effect. Symbolic Jacobians also check the source when differentiation
  eliminates a binding.
- Keep a scalar stop request set until return, including on cache hits.
  Interrupted estimates report `DenseEstimateError::Cancelled`. A solver
  that needs one stops with `ConvergenceReason::Cancelled`. Clear the flag
  and replay from the original state. The checks do not interrupt every
  arithmetic step or the linear backend.

### Expression programs and work budgets

The experimental `expression-program` feature adds owned flat expression
graphs with ordered bindings and validated replay. It retains the existing
`Expr` grammar and exact scalar definitions. Enable `serde` to serialize its
unvalidated definitions; load them through `ExpressionProgram::from_definition`
before evaluation. Graph budgets cover structural work and entry counts, not
scalar arithmetic or heap bytes. `ExpressionProgram::jacobian` builds symbolic
partials through bounded local templates and a shared DAG, retaining original
source guards and ordered differentiation variables for replay. Its combined
program evaluates source outputs before column-major partials. This bounds graph
expansion, not total scalar work; removable derivative singularities can still
prevent evaluation. Validated evolution remains separate work. Run the source and
symbolic-Jacobian example with:

```sh
cargo run -p hypersolve --features expression-program --example owned_program
```

`ExpressionProgram::compose` binds an outer program's input slots to selected
inner output slots, preserving shared nodes and independent identifier scopes.
Its executable retains every inner output before the composed values so ignored
inputs cannot erase domain checks. Use `CompositionProgram::composed_output` to
locate results after evaluating or certifying the complete program. Repeated
composition retains these guard outputs; replay rebuilds both original sources
and their binding selection. Taylor output projection can select final values
while retaining the full source proof; the existing regularity restrictions still
apply to every retained output.

`interval-program` adds `eval_dyadic` over input boxes, retaining the exact
definition and refusing partial-domain images. Graph work and dyadic arithmetic
have separate budgets; Hyperreal constant refinement is outside their total-work
accounting. This is an interval expression evaluator, not a validated ODE solver.
Run `cargo run -p hypersolve --features interval-program --example enclosed_program`
for an oscillator image and source-bound symbolic-Jacobian enclosure.

`interval-lattice` adds `RegularJacobianEnclosure::matrix::<R, C>()`. It checks
source output and selected-variable counts, then copies partials into the same
row-major `IntervalMatrix` used by Hyperlattice. The returned `JacobianMatrix`
borrows the original regularity evidence, retaining source, arguments and grid.
Its `intervals()` supplies numerical products and norms; `into_intervals()`
explicitly extracts only the numerical matrix. Copies share caller-owned graph
and dyadic budgets. Empty domains stay empty even with zero matrix dimensions;
nonempty zero-dimensional products remain distinct. Replay rebuilds the original
evidence through `enclose_regular`; no serialized proof flag is accepted.

Use `program.copy_definition(&mut budget)?` when editing a validated graph.
It preserves all bindings, names and output guards, spending one structural
unit per binding, node and output. Validate the edited definition with
`ExpressionProgram::from_definition` before evaluation. The copy and the
coefficient engine's graph, request and lookup tables can report
`ExpressionError::StorageUnavailable`. Jacobians and higher derivatives use
the same local rules with borrowed operands. Exact scalar payloads and
arbitrary-width factorial arithmetic retain separate allocation costs.

`taylor-model` adds demanded normalized mixed partials through
`ExpressionProgram::coefficients` and centered exact-coefficient models through
`taylor_model`. Supply an exact singleton dyadic center, a finite box, total
polynomial degree and enclosure grid. The model retains exact `Real` coefficients,
source regularity and every degree-(n+1) contribution to a certified remainder.
The recurrence evaluates each reachable node as a truncated series. Exact
`Real` arithmetic supplies the center coefficients, and dyadic interval
arithmetic bounds the partials over the box. Integer powers compose
certified power images. Generated partial formulas are available through
`coefficient_program`. Model construction also uses them when a recurrence
encounters a domain obstruction, such as a rounded divisor interval
containing zero. If exact center arithmetic exhausts its
scalar search or reports cancellation, construction returns the original
source-node index and scalar cause. The model image includes the remainder
and intersects an independent natural source enclosure. Subdomain reuse
retains the original global remainder and grid. Replay regenerates evidence
from the source and request. This requires the
current primitive grammar's open analytic domains, which can be stricter than
value evaluation. Empty products remain explicit. Structural/native arithmetic
budgets retain the scalar-refinement and heap-byte exclusions above.

If the model cannot reserve its request, recurrence or image tables,
it returns `TaylorError::Expression(ExpressionError::StorageUnavailable)`.
The same applies to ODE coefficient tables, including the initial column.
A refused allocation stops construction. A domain obstruction can still
select the formula path for a centered model or yield `Ok(None)` for an
ODE recurrence.

At order one, `taylor_model_with` also accepts `TaylorRemainder::MeanValue`
to bound the variation of the Jacobian from its center value. Read each
remainder term’s `kind()` when interpreting its coefficient bound. Use
`model.remainder_form()` to replay the original selection, including for
empty and adaptive models.

`ode_taylor_coefficients` maps each binding to time or a state lane and
returns one row of normalized time derivatives per state. Degree zero copies
the initial box. At higher degrees, a guard or zero divisor can make the
recurrence unavailable. These coefficients describe solutions conditional
on their existence. The graph entry limit applies to the growing result
table and the binding series used at each step.

`float-proposal-program` adds `ExpressionProgram::float_proposal` and a prepared
`FloatProposalProgram::estimate` view. Demanded constants are projected once;
ordered bindings, original domain guards and shared nodes remain in the schedule.
Native results are finite point estimates, without enclosure or exact-source
claims. Numerical domain/overflow errors do not prove failure of the exact source.
Recompute consumed evidence from the retained original program. Graph budgets
cover preparation and evaluation bookkeeping; scalar projection and native math
library internals remain outside whole-work accounting.

If a demanded constant has a Hyperreal abort signal, preparation checks it
before and after projection, including cache hits. Keep a stop request set
until the call returns. An observed stop returns `FloatProposalError::Expression`
with `ExpressionError::Scalar`, the original node and `Problem::Cancelled`.
Clear the signal and prepare again to retry. Unused constants have no effect.
Once prepared, the view uses stored numbers. To cancel an estimate, use
`ExpressionBudget::cancellation`.

`work_budget::with_budget` bounds instrumented root-subdivision and tensor-image
promotion attempts across nested synchronous operations. Exhaustion is a typed
resource failure and never authorizes approximation. The counters do not yet
cover every solver path or bound scalar arithmetic, coefficient sizes,
allocation, or elapsed time. `work_budget::with_cancellable_budget` adds a
`CancellationToken`. The callback runs even if cancellation preceded entry.
The solver checks the request before admitting work, on `exhaustion()` and
before publishing a value, including in ordinary nested scopes. A child
can cancel independently using its own token. Clones share cancellation.
An earlier denial keeps its original reason within the affected scope.
Retry outside the cancelled scope with a fresh token.
`work_budget::with_coefficient_bit_limit` checks instrumented Bareiss and
pseudo-quotient matrix entries. `DenseTensorPolynomial::multiply`,
`DenseTensorPolynomial::sum_products` and
`resultant_tensor_polynomial_univariate_constraint` check each final stored
rational coefficient by adding its numerator and denominator bit lengths.
The fused sum can admit cancelling terms whose separate products would
exceed the limit. A constrained norm can hit the limit in an earlier
product or matrix entry, or when assembling the final coefficients.
Either way it reports `BudgetExhausted` and returns no tensor.
A denial records the exact bit limit and observed bit length as `u64` on
every target. Read `limit()` and `requested()` on the `CoefficientGrowth`
receipt. For example, the diagnostic for an observation one bit above a
limit of 2³² bits is `coefficient growth limit exceeded: 4294967297 bits against a limit of 4294967296`.
The module documents the instrumented operations and thread-local
scope rules. [Work-budget contract](src/work_budget.rs)

### Taylor model transformations

Enable `taylor-affine` for `TaylorAffineModel`, which retains exact affine output maps over a shared `TaylorModel`.
It combines equal polynomial monomials before enclosure and composes subsequent
maps against the original residual coordinates. A shear followed by its inverse
therefore does not adopt an intermediate output box. Rectangular/singular maps,
nonrational exact coefficients, empty/unit dimensions and subdomain reuse are
supported. Replay the original source/request and the composed `TaylorAffineMap`;
serialized derived coefficients or flags are not proof. This is an image of a
function, not an ODE coordinate-change certificate or nonlinear model arithmetic.
The graph/native budgets apply with the existing scalar/payload exclusions;
entry checks are stage-local, not a total live-memory bound.
When storage for monomial groups, coefficients or projections is refused,
the affine operation returns `TaylorError::Expression` carrying
`ExpressionError::StorageUnavailable` inside `TaylorAffineError::Taylor`.
Keep a shared source handle and the map recipe for retry.

`taylor-noise` adds `TaylorNoiseModel` over an existing `TaylorAffineModel`.
It retains at most a requested number of shared monomial columns, ranked by
certified coefficient-times-monomial widths. Every omitted contribution enters
its affine output omission residual; equal bounds do not merge identities.
Original Taylor residual coordinates keep their exact affine weights separately,
so duplication and cancellation of a known shared residual remain available.
`enclose` combines exact coefficients for an affine observation before projecting
retained noise. Independence is an outer-enclosure device, not a claim about the
original functions. The exact source and all discarded term indices remain
available. Reducing capacity can widen answers; no box replaces the source.
Replay the original Taylor definition/request, affine map and capacity. Graph
and native budgets cover selection and queries, with the existing exact-scalar
and heap-byte exclusions. See the Hyperdynamics `taylor_noise` example for a
field-image consumer; no ODE noise-propagation guarantee is implied.
Noise ranking, residual and query tables use the same storage diagnostic.
A failed observation leaves the selected columns available for another query.

Enable `taylor-polynomial` for `TaylorPolynomialModel` output maps over an
existing shared Taylor model. Validated `ExpressionProgram` maps may use constants,
inputs, negation, addition, subtraction and multiplication. Products retain exact
coefficients and account for every truncated monomial and residual cross-product;
generated models accept further maps without new differentiation. Subdomain
queries return `TaylorRange`, the existing Cartesian image carrier, preserving
empty/unit products. Use `terms(output)` and `discarded_terms()` to inspect
the exact sparse rows. Look up a key by slice with `get`, or use `iter` to
visit all powers and coefficients in canonical order, including explicit zeros.
Refused term, stage, image or query storage returns the graph storage error
inside `TaylorPolynomialError`. Keep handles to consumed operands for retry.
Replay the original source/request and each map definition.
Division and transcendental maps go through `apply` under `taylor-composition`,
and `taylor-combination` below combines independently centered models. Use `taylor-affine` when composing linear maps
against the original residual coordinates is the intended operation.

Enable `taylor-composition` to compose certified Taylor maps through
`Arc<TaylorModel>::compose` or `TaylorPolynomialModel::compose`. The inner image
must fit every outer input domain, including unused inputs. The inner parameter
center/domain/order stay fixed; existing polynomial propagation accounts for all
truncated terms and residual cross-products, then adds the outer model's entire
remainder. Both original certificates remain shared, and generated output accepts
further polynomial or certified-model maps. Result coefficients describe a
polynomial plus residual, not necessarily the derivatives of the exact composite
at the inner center. `model_map` exposes the retained outer certificate;
`polynomial_map` supplies node indices for product evidence. Replay each original
definition/request and the ordered map sequence. Existing stage resource limits
and scalar/whole-heap exclusions apply; this does not merge independently based
parameter models or automatically select centers, orders or subdivisions.

`Arc<TaylorModel>::apply` and `TaylorPolynomialModel::apply` build the outer
model themselves: a certified Taylor model of an exact outer program over the
current certified range, centered at its exact dyadic midpoint, at a requested
order, then composed as above. Division, roots and the other source primitives
thus become model maps, for example `1/u` or, after a join, `u/v`. Regularity
failures, such as a reciprocal over a range containing zero, are returned.
`(1+x)/(1+x)` from two differently centered models encloses to width 1.2e-9 on
[-1/16, 1/16] at outer order 7 and 2.4e-3 on [-1/4, 1/4] at order 6, against
0.25 and 1.07 for the quotient of their ranges.

Enable `taylor-combination` to combine independently built models over shared
parameters. `Arc<TaylorModel>::join` and `TaylorPolynomialModel::join` append
another certified model's rows, a `TaylorOperand` holding either an original
model or a generated one with its whole history, after the receiving rows.
Parameters match by symbol: every operand parameter must be a receiving
parameter, and the receiving domain must lie inside the operand's domain. The
operand's exact polynomial is re-expanded about the receiving center by the same
truncation/cross-remainder engine, and its complete remainder is added; no
derivative is regenerated. Later maps add, subtract or multiply rows from both
sources while keeping their shared dependence on the parameters. For example,
`sin(x)` about 0 minus a separately built `x - x^3/6` about 1/16 encloses to width
5.1e-7 on [-1/8, 1/8], where the difference of the two independent ranges has
width 0.75. `joined` exposes each retained operand and `polynomial_map` its
re-expansion graph. Replay both original definitions/requests and the ordered
stages. Receiving center, domain and order stay authoritative.
Queries visit generated operands in stage order. Each active nested join
suspends one query until the child returns. The graph entry limit bounds
this depth separately from each stage's tables. Work is charged on every
visit to a shared operand. Empty subboxes preserve output arity and skip
the child visits. Debug formatting summarizes the model and last-owner
release drains nested histories without allocating a traversal stack.

### Exact coordinate programs

The opt-in `coordinate-program` feature certifies finite exact state charts
`x = c + A*y`. `ExpressionProgram::change_coordinates` validates a supplied
inverse B with STRICT proofs of B*A=I, then retains `B*f(c+A*y)` as a shared DAG.
`CoordinateProgram` keeps the original definition, chart, source-node mapping and
inverse outcomes. Nonselected inputs remain unchanged; source guards survive
zero coefficients. Invalid shapes, wrong inverses, undecided identities and
resource failures are distinct. Replay the original definition and chart to
regenerate the evidence. Graph limits do not bound exact scalar/predicate payload
work, total heap bytes or cancellation inside one scalar/predicate stage.

The opt-in `coordinate-transition` feature composes two validated charts of the same source into an exact affine map, retaining both inverse proofs. Interval evaluation can then project that map without first projecting through source coordinates.

The opt-in `qr-coordinates` feature constructs exact unpivoted QR frames from a square basis. It retains positive residual-norm decisions, the source-bound orthogonality proof and all reconstruction residual decisions; dependent and undecided columns remain distinct failures.

### Structural and direct exact solving

- `ProblemAnalysis::{facts, constraints, jacobian_sparsity,
  affine_residuals, univariate_quadratic_residuals, quadratic_residuals,
  evaluate_residuals}` exposes retained row structure.
- `AffineResidual::from_expr`, `QuadraticResidual::from_expr`, and
  `UnivariateQuadraticResidual::from_expr` recognize useful exact forms.
- `solve_direct_affine_equalities` isolates one-variable equalities.
  `solve_direct_affine_system` uses square Gauss–Jordan elimination.
  Both try strict scalar signs when structural signs alone cannot settle
  a coefficient or pivot. A column of proved zeros gives `Singular`.
  A column with unresolved entries and no certified nonzero gives
  `UndecidedPivot`. Replay assignments against the original constraints.
- `determinant_bareiss`, `solve_dense_linear_system_bareiss`, and the sparse,
  multi-right-hand-side, pattern-preserving, and minimum-degree Bareiss
  variants provide exact fraction-free linear algebra with reports. Dense
  solves take an explicit `PredicatePolicy`, extend unresolved fast pivots
  through that policy, fall back to a pivot-free exact determinant construction
  when no pivot can be selected, and retain the weakest pivot,
  determinant, and residual certainty in their reports. Sparse pattern,
  pivot, and replay signs keep the requested refinement bound as their fast
  path, then use the strict exact predicate cascade; unsupported identities
  remain explicit rather than becoming approximate sparse decisions.
  The pattern-preserving solve keeps the authored column order. The
  minimum-degree solve permutes both axes and replays the solution
  in source order. A full symbolic schedule can still encounter a zero
  pivot after numeric cancellation. Check `accepted` on the source
  replay. Both paths report unavailable tables and poll for cancellation.
  Fill can become dense and scalar payloads can allocate separately.
- `analyze_exact_affine_rank` treats active equalities and soft rows as
  equations, including fixed variable columns. Multiple stored rational
  rows share one rectangular elimination. Other inputs use a minor search
  that can take combinatorial work. An open augmented sign preserves the
  coefficient rank and homogeneous nullity. Check the status before using
  nullity as a solution dimension or removing a redundant equation.
- `find_equality_substitutions` extracts unit-difference equations.
  Use `validate_equality_substitutions` for diagnostics. Pass all equations
  together to `equality_substitution_classes` to validate their offsets
  and group connected symbols. Inspect the result through `components()`.
  Both `apply_equality_substitution_classes` and
  `eliminate_affine_rows_with_substitution_classes` take the validated
  collection. They leave the source problem unchanged.
- `apply_ordered_substitutions` performs one pass of assignments in input
  order. A bound right side overwrites the left side. The returned write
  count makes no claim about consistency.
- `solve_direct_univariate_quadratic_equalities` and
  `certify_direct_univariate_quadratic_roots` enumerate and replay supported
  quadratic candidates. The square root can prove a radicand negative
  even if its structural sign was unknown. This yields a proved empty
  root set. A scalar failure such as exhausted sign refinement stops
  the batch and preserves the source error.
- `enumerate_direct_univariate_quadratic_branches` keeps a separate
  record for each construction failure and continues to later rows.
  Each candidate replaces one symbol in the initial bindings and must
  satisfy every active constraint. This search does not combine roots
  of independent equations.

### Polynomial and algebraic roots

- Root-isolation APIs provide Descartes/Bernstein bounds, recursive Bernstein
  subdivision, square-free reduction, exact dyadic Fujiwara whole-line bounds,
  Sturm intervals, bounded refinement, and exact rational-witness replay.
  Positive-width Sturm partitions own `(lower, upper]`; explicit exact
  witnesses own their point and are strictly checked for closed containment,
  polynomial vanishing, and unique-root evidence. Linear carriers are solved
  exactly, while validated one-root intervals bisect by exact midpoint and
  defining-polynomial sign under hard step and optional exact-width bounds.
  The public interval-presence query excludes both endpoints and returns an
  explicit unknown when its configured exact predicates do not decide. It uses
  endpoint/monotonicity proofs first, then exact Bernstein variation, a
  repeated-quadratic discriminant rule, square-free reduction, and Sturm as the
  complete fallback; a variation greater than one is never treated as a
  disproof. Polynomial and rational image constructors count the
  endpoints owned by the image and collapse proved point selections
  before returning a root. After eight batches of eight bisections,
  the shared selector can double the cumulative depth for stored
  rational source data. Each deeper batch requires a finite enclosure
  and a decisive count. A missing enclosure or unresolved count stops
  the extension. Use `work_budget::with_budget` to cap bisections.
- `represent_univariate_algebraic_roots` and
  `validate_algebraic_root_representation` create and check retained isolated
  roots.
- `square_root_algebraic_root_representation` selects either signed
  square root of a positive value. All three branches select zero at
  zero. A negative radicand has no real image. For an interval without
  a point witness, supply a proved singleton. The negative branch may
  refine the source before reversing its half-open bounds.
- `compact_algebraic_root_low_degree_witness` looks for a linear or
  quadratic equation for the selected value. It verifies proposals
  exactly. Keep the original root if the search returns `None` and
  check the enclosing work receipt before using any result. Field
  construction distinguishes unavailable storage and cancelled work
  from a search that found no witness.
- `recursive_quadratic_source_union` maps two ordered tuples of isolated
  roots into a shared set of axes. It checks the source constraint,
  symbol and root ordinal before sharing a coordinate. A refined interval
  or a later point can still name the same axis after an exact proof.
  A joined field keeps the point without modifying either original field.
  Distinct axes can still represent equal values.
- `RecursiveQuadraticField::rebase` checks the selected coordinates and
  both squared speeds once. Use the returned map's `value` method to move
  coefficients through the rebuilt positive-root tower. When the two speed
  bases differ, `recursive_embed_foreign_field` can express the original
  radicals in the target tower or extend it. Both paths require the
  same source labels and a proof of the selected coordinate at each index.
- Generator pairs retain proved positive-root equalities. Use
  `embed_value` to move a coefficient through the returned pairs
  and lift it to the target level. `speed_root` selects a nonnegative
  root and retains the reduced square for later proportional speeds.
  Its optional prior must belong to the same tower or an ancestor.
  The scale comparison checks a polynomial identity across all
  coefficients. If this is inconclusive, an independent exact proof
  can still succeed at the selected tuple. A refused comparison or
  square replay row stops selection with `StorageUnavailable`.
- `extension_generator` returns the positive root defining the
  newest level. `retained_positive_square_root` searches the existing
  levels for the oldest matching equation and lifts its root into the
  current field. Both distinguish absence from an interrupted search.
  A structural miss leaves open equalities requiring a selected-root
  predicate.
- `polynomial_square_root` certifies a square under STRICT even when
  approximate decisions are permitted elsewhere. For example,
  `(1 - t)²` yields `1 - t` because its constant term is positive.
  The nonnegative speed at `t = 2` uses the opposite sign.
- `compare_algebraic_root_representations`, affine/Möbius/binary transforms,
  polynomial images, rational images, and arithmetic reports operate without
  first lowering roots to primitive floats.
- Represented-root comparison and sign replay cached-valid payloads under the
  strict policy before making a decision. Exact witnesses supersede wider
  stored bounds, exact operands are skipped during Sturm refinement, and
  difference comparison preserves direct/self orders before trying point
  polynomial replay, interval GCD evidence, narrowed-operand construction, or
  a represented difference sign. Rational sign decisions stay in rational
  payloads. A refused row in the shared-root or translation proof stops
  difference comparison with `StorageUnavailable` and no ordering.
  `translated_algebraic_root_difference` and `algebraic_root_affine_relation`
  propagate resource failures through `Err`. An inconclusive `Ok(None)`
  cannot establish that two roots are independent.
- Möbius transforms strictly replay their source carrier and accept
  general exact `Real` coefficients. A singular map, a proved pole and
  an unresolved pole have separate outcomes. A point witness gives a
  linear equation for its image. Otherwise homogeneous Horner substitution
  constructs the equation, with an expanded sum available when trimming
  symbolic coefficients is inconclusive. Rational coefficients and
  endpoint calculations use exact rational arithmetic where possible.
- Affine transforms use homogeneous Horner substitution without a
  machine-sized binomial limit. A zero scale is invalid for an invertible
  change of coordinates. A negative scale reverses the endpoints.
- Before reversing a proper interval, affine maps, Möbius maps and
  negation separate boundary roots so the result still owns
  `(lower, upper]`. This refinement, linear pole exclusion and separation
  of competing independent-root images start with eight batches of
  eight bisections per active source. For stored rational source data
  and rational pole coefficients where applicable, later batches double
  the total depth. Other inputs retain the initial limit. Use
  `work_budget::with_budget` to limit bisections and promotions. These
  units do not bound coefficient growth, scalar storage or total time.
- Represented-root arithmetic distinguishes stored exact rational results from
  general exact `Real` results without a rational payload, accepts either as a
  scalar for supported affine or Möbius lowering, and uses policy-certified
  inversion when ordinary
  exact division cannot decide a symbolic denominator. Direct point and
  identity routes replay their source payloads under `STRICT`; missing binary
  operands and unsupported coefficient fields retain distinct reports. Zero
  divided by a certified nonzero represented root is exactly zero, a selected
  nonzero root divides by itself exactly even when its interval touches zero,
  same-root addition uses an affine image, and rational quadratic squares use
  their defining linear relation instead of a general resultant.
- Algebraic-root polynomial and rational-expression evaluation strictly
  replays cached-valid point evidence and reports rational payloads separately
  from general exact `Real` values. Borrowed trimming and leading-seeded Horner
  avoid transient coefficient storage; rational intervals stay in `Rational`
  through endpoint products and quotients. Rational expressions reuse one
  source admission and the denominator/numerator sign proofs, with direct
  exact-zero, same-value, unit-denominator, and rational-payload quotient paths.
- Independent-root binary transforms strictly replay both source carriers,
  square-free repeated defining polynomials before enforcing the bounded
  resultant degree, and retain explicit unsupported-degree and denominator-
  domain reports. Exact-integer resultants use a scalar fraction-free path;
  general exact-rational coefficients keep the report-bearing fallback.
- Signed square-root transforms strictly replay their source representation
  and adaptively tighten exact dyadic image bounds when a nearby conjugate
  defeats the initial enclosure. Exact rational sources produce the canonical
  linear witness for rational square roots or the minimal quadratic relation
  for irrational ones; every bounded failure remains an explicit report.
- Unary polynomial-image transforms strictly replay their source evidence and
  admit only nonempty exact-rational authored image storage. Exact relations
  `q = scale * P + constant` collapse directly to a canonical rational point,
  while an oversized repeated carrier is square-freed before the same bounded
  Sylvester limit is enforced. Rational Horner and interval kernels stay in
  rational payloads until their final report values are constructed.
- Rational images check the authored denominator before cancellation.
  When its enclosure contains zero, an exact GCD test can establish
  whether the selected root is a pole. For a proved nonpole with rational
  data, the same growing batches can separate the denominator from zero.
  After domain admission, common factors and exact remainders modulo the
  source polynomial reduce the map before its fixed resultant budget. Exact
  constants and linear-fractional maps reuse general exact-`Real` Möbius
  support, decreasing maps preserve `(lower, upper]` endpoint ownership, and
  fixed-size batches share denominator admission, refinement and source
  conversion in input order. A storage refusal while retaining a refined
  domain or reduced map leaves that stage available for retry. Check
  each report before using its image. The batch shares one work budget.
- `resultant_parametric_curve_intersection` and
  `resultant_rational_parametric_curve_intersection` expose solver-level curve
  elimination reports. Equal-degree rational systems through degree 12 use a
  half-size Bezout matrix, while other modest systems use a sparse Sylvester
  matrix. Both lanes evaluate one division-free polynomial determinant instead
  of repeated scalar determinants plus interpolation; the generic
  exact-coefficient path remains authoritative outside those bounded lanes.
  Planar curve carriers and filled-region topology still belong to Hypercurve.
- `bivariate_topology::decompose_bivariate_curve` is a source-tree prototype for
  complete rational polynomial zero-set graphs in a closed rational rectangle.
  It isolates all projection events and fibers, including interior loops and
  isolated contacts, and retains root-free connection strips with exact branch
  counts. The source equation, domain, event roots and ordered branches remain
  queryable; `rational_fiber` continues exact slice queries without a polyline
  conversion. Singular nodes and cusps need no generic-position assumption.
  Simple horizontal components on either closed rectangle boundary remain in
  the original equation and graph. Their contacts are projection events and
  their incidence uses the same closed-fiber counts and separator proofs.
  Vertical components retain the entire closed second-coordinate interval at
  their selected first coordinate. Repeated factors carry a checked factorization
  and their defining exponents while the graph uses the reduced support.
  Source/projection degree, fiber depth and
  connection refinement controls are distinct from the shared work budget;
  none establishes a total scalar-work or heap bound. This constructor does
  not itself certify filled regions or general surface intersections; consumers
  retain their own admission and image requirements. The diagnostic graph
  records used in tests are not a native BRep archive format.
- `primitive_bivariate_fiber_component_exact` removes common factors
  in the retained parameter and normalizes the residual. Keep the
  original for whole fibers at roots of those factors. Only
  `Ok(Some(equation))` supplies a residual. A missing proof, a stopped
  work scope and a storage refusal are distinct outcomes.
- The rational root, bivariate square root and bilinear reconstruction
  searches in `exact_factor` return `Ok(None)` when a proposal is
  unavailable. For example, the rational search skips a primitive leading
  magnitude above one billion. A miss cannot prove that the polynomial
  has no rational roots. Check for a work denial or storage failure
  before choosing another proof. A reconstructed bilinear factor still
  needs exact division against the original polynomial.
- Univariate, typed trivariate/quadrivariate, and rank-independent tensor
  resultants use the requested coefficient-refinement bound as their fast
  path, then continue unresolved exact degree, trimming, zero, normalization,
  and scheduled-resultant signs through the strict predicate cascade.
  Unsupported identities remain explicit `UndecidedCoefficient` or
  `UndecidedResultantSign` outcomes; no approximate sign enters elimination.
- Algebraic-fiber polynomial images and exact-`Real` quotient-ring norms use
  strict exact zero proofs when canonicalizing degree-bearing input,
  determinant output, and projective output storage. An unsupported trailing
  coefficient remains retained and participates in the configured degree
  rather than being discarded as an approximate zero.
- `quotient_ring_rational_map_matrices` builds the two multiplication
  matrices for a source of degree 1 through 12. Use
  `determinant_local_bernstein_signs_from_enclosures` to certify the
  signs of the localized determinant controls. A zero leading term
  leaves the full-degree test inconclusive. Both calls return
  `PolynomialProofError` on denied work or refused table storage.
  Polling spends no refinement or promotion units. The determinant
  table has 2ⁿ slots for a matrix of size n.
- `project_algebraic_fiber_rational_image_relation` returns candidate
  images over a selected base. Check the original denominator at the
  selected source before using a candidate. For example, on
  `u² − 1 = 0`, the map `(u² − 1)/(u − 1)` gives zero at `u = −1`
  and excludes `u = 1`. The report retains `u − 1` as a separate
  source factor. When both map polynomials specialize to zero, the
  entire nonconstant fiber is excluded and there is no image equation.
- Tensor elimination normalizes the constraint to monic and keeps the exact
  norm coefficients, including sign, multiplicity and rational scale.
  `project_bivariate_fiber_at_algebraic_parameter` returns the complete
  norm up to nonzero scale. Its degree-limit status gives the required
  and admitted matrix dimensions. A grid without coefficients projects
  to `[0]` after source and degree checks. Another root of the defining
  polynomial can also make the norm zero. Use the selected-fiber root
  count to distinguish an identically zero specialization from isolated
  roots. General bivariate resultants require a stored coefficient for
  each equation, including an explicit zero for the zero polynomial.
- Selected-fiber isolation searches a closed range with distinct bounds.
  A represented root has equal bounds and an exact witness. Other
  isolators enclose a single distinct root, including a repeated root.
  `AlgebraicFiberRootRefiner` checks ownership even for zero requested
  steps. After `BudgetExhausted` retry in a fresh work scope. A refused
  output reservation gives `StorageUnavailable`. Neither failure
  publishes partial intervals.
- Selected-fiber counts distinguish an endpoint hit from an interior
  count. For `(y − 1)²` on bounds 1 and 2, the open query reports
  `EndpointRoot` and the closed query counts one distinct root. Check
  each report from `count_bivariate_fiber_roots_at_algebraic_parameter_intervals`.
  Cancellation leaves completed intervals intact and gives
  `BudgetExhausted` for the interrupted interval and the rest of the batch.
- `AlgebraicField::new` and `AlgebraicField::rational_function` check the
  selected point or require exactly one distinct root in `(lower, upper]`.
  For example, `(1, 2]` selects the positive root of `x² − 2`. Widening it
  to `(-2, 2]` gives `InvalidEvidence` even if the saved count is one.
  The field caches proved identity and affine substitutions for unchanged
  presentations. A valid root with no certified substitution can still
  give `Undecided`. Denominators must be nonzero at the selected root.
- Selected-fiber and tensor-image operations preserve the defining field and
  source relations through projection. Tensor images and tagged projections
  clear common rational content across a complete relation. If a scale
  row cannot be reserved, both return `StorageUnavailable`. The image
  report still counts every completed axis. Match on the status even
  when the diagnostic message is absent.
  Local fiber image norms and
  subresultants check for cancellation while building matrices and
  expanding determinants. A single row can still require expensive
  arithmetic. Retry in a fresh work scope after a cancellation.
  Consult the performance record for the
  determinant, reduction and storage strategies and their measured domains.
  [Retained measurements](PERFORMANCE.md#retained-measurements)
- Bézier, rational Bézier, B-spline span, and NURBS span substitution functions
  convert retained curve data into polynomial systems with explicit status.
  Only `Constructed` publishes power coefficients. On a failed span,
  any retained controls describe extraction progress. Check the status
  before using them. A knot span uses a normalized parameter from zero
  to one. The separate `bspline_span_basis_power_basis` function uses
  the original knot coordinate. Rational output retains its weight
  polynomial, including any excluded parameter where the weight vanishes.

### Certification

- `certify_candidate` and `certify_candidate_with_config` replay active rows
  at the candidate bindings. `certify_candidate_with_residual_balls` applies
  the requested balls by zero-based active-row ordinal. Handle its
  `ResidualBallIndexError` before using the report. A proved negative
  radius produces `InvalidBallRadius`. An unresolved comparison gives
  `BallUnknown` with the refinement request. `MixedBallSigns` records
  different signs at the endpoints. `BallSign` records a uniform
  decision under the selected policy. Inspect its certainty before
  using it as proof.
- `CandidateCertificationReport` stores counts from replay. Its queries
  inspect the current statuses. `all_satisfied()` requires a nonempty
  report, consistent totals and a proof for each row. A proof requires a
  retained signed residual and a verdict compatible with the relation and
  any recorded sign. A malformed proof establishes neither satisfaction nor
  violation. Approximate ball decisions and proposal-only rows remain
  unresolved. Repeat replay after changing the problem or the candidate.
- `certify_candidate_domains` preflights division, powers, square root,
  logarithm, inverse circular functions, and inverse hyperbolic functions.
  Handle `DomainReportStorageError` before inspecting the report. Each
  `DomainCheckStatus::Evaluated` keeps the operand and the comparison
  outcome, including certainty or an unresolved predicate request.
  `EvaluationFailure` keeps the original expression error. A valid domain
  report alone cannot establish residual satisfaction.
- `certify_interval_box_candidate` takes the radius vector and preserves
  every entry. All radii need certified nonnegative signs. Repeated symbols
  use the final value. Missing radii fix their coordinates. Use `status()`
  for the whole box. A completed `Unknown` replay can still contain point
  evidence in `certification()`. A `Failed` attempt preserves the typed
  `IntervalBoxError` and publishes no partial replay. In particular, a
  radius with an unresolved sign may be mathematically valid.
- Affine and multivariate quadratic Krawczyk proofs concern a square
  system of active equalities. Give each problem column its own symbol.
  `KrawczykSystemError::DuplicateSymbol` identifies the first collision.
  Several radius entries may still describe one coordinate.
  The multivariate solver accepts retained
  affine and quadratic forms together. An affine row has zero remainder
  and constant gradient. The supplied box includes every variable,
  independently of fixed flags and solver update limits.
  Use `status()` or `certified_unique_root()` for the system verdict.
  A failure can preserve a prefix in `steps()` or `variables()`.
  With no variables and no active rows, the empty tuple is the unique
  solution when the supplied radii pass validation.
- The univariate Krawczyk and alpha reports certify individual
  equations. Two rows can succeed with different roots of the same variable.
  Read `rows()` in source order and use `certified_rows()` for the count.
  Alpha skips non-equalities and rows without a retained univariate quadratic
  form. Univariate Krawczyk reports every active row. Both calls discard
  partial results on cancellation or exhaustion of an active work budget.
- The quadratic alpha report distinguishes an exact simple root from a
  Newton basin certificate. Read `Threshold.scaled_order` as the comparison
  of `8 |f| |a|` with `|f′|²`. Strictly less proves a positive denominator.
  Equality qualifies only with an independent nonzero derivative proof.
  Use `is_certified()` for either kind of acceptance. Both policies keep
  unresolved point and threshold requests. A stationary root is double
  only if the leading coefficient is provably nonzero. Exact cancellation
  to the zero polynomial has its own status. An unbound center leaves
  both point measurements absent.
- Univariate and multivariate quadratic Krawczyk reports require certified
  containment and contraction comparisons under both predicate policies.
  Handle the univariate certifier’s radius-validation and work errors before
  reading row evidence. A zero center derivative, an unresolved sign and
  a failed reciprocal have separate statuses. When the final bounds are
  undecided, the row retains each missing comparison’s diagnostic.
  Affine Krawczyk reports likewise use only certified comparisons for pivot
  selection, elimination and containment. [Affected comparisons and examples](../../docs/research/interval-box-proof-scope.md#krawczyk-containment-contraction-and-elimination)
- The affine and multivariate quadratic box reports share
  `BoxError(IntervalBoxError)` for missing centers, missing radii and
  failed radius sign checks. Supply a radius for every variable.
  `UndecidedContainment` preserves the unresolved comparison. The
  multivariate solver can also return `UndecidedContraction` after
  containment succeeds for that coordinate.
- `IntervalBoxError::StorageUnavailable` carries `Some(index)` for a
  Krawczyk center evaluation and `None` for shared box storage. Square
  system tables use `KrawczykSystemError::StorageUnavailable`. Retry
  from the original inputs. Scalar operations can allocate separately.
- Both square solvers also use `KrawczykSystemError` for work denial and
  elimination failures. Only `Singular` proves a deficient center matrix.
  `UndecidedPivot` retains the first unresolved comparison in that column.
  `DivisionFailed` preserves the scalar cause. A cancelled or exhausted
  work scope yields `WorkDenied` with no proof payloads. A singular
  Jacobian alone cannot decide how many nonlinear roots lie in the box.
- `certify_candidate_batch` replays candidates in input order.
  `schedule_candidate_batch_predicates` separately lists the active source
  indices for each candidate in configurable chunks. A zero chunk size or a
  schedule too large to store produces a typed error.
- `replay_dense_linear_residuals` is the shared policy-explicit exact replay
  helper for domain crates that generate small dense systems. Its residuals
  are retained once, while row evidence records sign and certainty without
  duplicating each `Real`.
- `SparseLinearSystem::from_terms` adds duplicate stamps in input order
  and retains each distinct coordinate, including sums of zero. Reuse it
  with `replay_candidate` or `replay_batch`. A completed replay can reject
  a candidate. Check `accepted` or the per-candidate status. A shape
  error, undecided sign, denied work or unavailable table stops the
  entire call. Individual scalar operations can allocate separately.
- `project_origin_onto_simplex` searches the convex hull of up to eight
  vertices. Only `SimplexProjectionStatus::Certified` proves the point is
  closest. With `Unknown`, its squared distance is a feasible upper bound.

Unknown certification is a result, not a request to fall through to a float
comparison.

### Proposal engines and active sets

- `run_proposal` consumes a `SolverState` and returns a `SolveReport`.
  Read `proposal_engine` for the configured method and
  `proposal_engine.precision()` for its numerical precision. Check
  `linear_reports` for completed directions and `preprocessing` for
  seed and substitution counts. The report contains the last evaluated
  residuals, which can precede the final update on exhaustion. It does
  not return new coordinates.
- Check `preprocessing.requested` to see whether the solver tried to seed
  the proposal. `preprocessing.completed()` is true when every requested
  pass finished, including when none were requested. Read
  `preprocessing.failures` in order. Discovery stops at its first error,
  but each seed pass can still run. A failed pass can coexist with numerical
  convergence. Replay the candidate independently to test feasibility.
- For a quadratic such as `x² + 1 = 0`, seed application counts one
  `no_real_root_rows` entry. For `x² = 4` without bounds, it counts one
  rejected assignment because both roots are admissible. An exhausted
  square-root decision leaves the root count unknown and records a failure.
- `SolverConfig` selects the iteration limit, tolerances and method.
  Each numerical control must have a binary64 projection. Only
  `SeededDampedLeastSquares` attempts exact seeding and uses drag
  targets. Seeds require certified bounds, including exclusion of
  the other roots when choosing a quadratic branch. In an equality
  class, subtract each fixed or previously seeded
  member's offset to recover the common representative. If those expressions
  differ, strict comparison must prove them equal. An undecided comparison
  skips the class and leaves earlier seeds intact.
  Fixed values contribute to residuals. The solver differentiates
  only along free coordinates. Cancellation stops the attempt. Other
  derivative failures trigger forward differences. The solver uses the
  same free-coordinate order to compute and measure the step, apply drag
  weights and update BFGS history.
- Both damped least-squares methods add `damping` to the diagonal
  of the normal matrix. Dogleg uses it as a fixed trust radius. BFGS
  uses it as a direction length limit, starts with the identity inverse
  Hessian and updates it using the displacement after bounds and rounding.
  Both length limits have a floor of binary64 epsilon.
- `audit_active_set`, `propose_active_set_update`,
  `regenerate_active_set_affine_candidate`,
  `regenerate_active_set_quadratic_candidates`, and
  `run_active_set_update_loop` make active-mask changes auditable.
  Pass one flag per source row to `audit_active_mask`, including inactive rows.
  Quadratic regeneration enumerates one root per distinct symbol and retains
  every directly solved equality by source index. When an active quadratic
  has no real roots, the report identifies that row before candidate budgeting.
- Failed-constraint search reports identify single, pair, and bounded set
  removals without silently weakening the source model.

### Sketch and domain helpers

- `SketchSolveProblem` and the `sketch_builders` modules build exact-aware 2D
  and projected-workplane constraints.
- Builder methods cover coincidence, incidence, horizontal/vertical,
  parallel/perpendicular/same-direction, distances and ranges, radii,
  concentricity, length equality/ratio/difference, angles, tangency,
  midpoint/symmetry, parameter bounds, chamfer/fillet-related continuity, and
  projected 3D equivalents.
- Use `residual_forms_for_constraint` with a retained handle to inspect
  a single relation. Each constraint kind exposes its equations and guards
  when its inputs resolve and it generates rows. Keep the `ExactProof`
  expressions in order and use the lowered rows for comparisons. A
  `Generated` report can still describe a violated constraint. For example,
  the numerator of a ratio can vanish, but the denominator length must
  remain positive. Candidate replay checks both rows.
- For a projected distance or length range, inspect the form kind to
  distinguish a lower bound from an upper bound. Either can be the first
  row after the unit-frame guard. The raw residual must be nonnegative
  for a lower bound and nonpositive for an upper bound.
- Set a constraint's role to `DiagnosticOnly` or `ReferenceDimension` to
  keep its name and metadata without generating equations. Both set the
  reference flag permanently. Adding a comment or editing the role of a
  parameter or entity leaves driving equations in place.
- Sketch preflight functions audit entity domains, workplanes, unit/tolerance
  declarations, degeneracy, compatibility fixtures, construction
  certificates, and failed constraints.
- `SolverPoint2`, `squared_distance_expr`, `point_coincidence_equations`, and
  tangent helpers are small reusable equation builders.

Routing, PCB, and toolpath residual builders live in Hyperpath, where their
domain semantics can be documented and validated.

## Guarantees and boundaries

- Residual definitions, direct algebra, and certification use
  `hyperreal::Real`.
- A numerical proposal is never automatically a certified solution.
- Domain-invalid expressions are reported before residual acceptance.
- Geometry predicates are delegated to the crate that owns the geometry.
- Dense finite linear algebra, finite differences, convergence tolerances, and
  numerical stopping conditions are named adapter policy.
- Exact reports retain dependencies, row structure, pivots, permutations,
  intervals, witnesses, or replay values needed to audit the conclusion.

The nonlinear proposal layer is experimental. Consumers should accept a
candidate only when the required domain and residual reports are certified for
their use case.

## Feature flags

All features are opt-in. The middle column lists the other Hypersolve features
enabled directly by each flag.

| Feature | Enables in Hypersolve | Purpose |
| --- | --- | --- |
| `expression-program` | — | Owned expression graphs with ordered bindings and validated exact replay |
| `interval-program` | `expression-program` | Dyadic enclosures with source-domain checks and separate graph and native work limits |
| `interval-lattice` | `interval-program` | Fixed-size Jacobian matrix projections retaining source and domain evidence |
| `float-proposal-program` | `expression-program` | Finite binary64 point estimates from a prepared expression graph |
| `coordinate-program` | `expression-program` | Exact coordinate charts with checked inverse identities |
| `coordinate-transition` | `coordinate-program` | Exact affine maps between validated charts of the same source |
| `qr-coordinates` | `coordinate-program` | Unpivoted exact QR frames with positive-norm and reconstruction checks |
| `taylor-model` | `interval-program` | Exact Taylor coefficients and certified remainder bounds |
| `taylor-affine` | `taylor-model` | Affine output maps that preserve shared polynomial and residual coordinates |
| `taylor-noise` | `taylor-affine` | Capacity-limited selection of shared monomial columns with bounds on omitted terms |
| `taylor-polynomial` | `taylor-affine` | Polynomial output maps with bounds on truncated terms and residual products |
| `taylor-composition` | `taylor-polynomial` | Composition with an outer Taylor model after checking its input domain |
| `taylor-combination` | `taylor-composition` | Arithmetic on independently built models over shared parameters |
| `serde` | — | Serialization of supported definitions and validated exact scalar replay |
| `dispatch-trace` | — | Hyperreal, Hyperlattice and Hyperlimit dispatch instrumentation |

## Validation and performance

Run these commands from the Hypersolve crate directory.

```sh
cargo fmt --all -- --check
cargo test --locked --all-targets --all-features
cargo clippy --locked --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps --all-features --document-private-items
cargo check --locked --manifest-path fuzz/Cargo.toml --bins
scripts/representation_coverage.sh
scripts/coverage.sh
scripts/allocation_profile.sh
cargo bench --locked --bench representations
cargo bench --locked --bench competitive
```

The representation matrix explicitly inventories Hyperreal's 22 optimized
finite certificate classes and all eight public structural kinds. It also
exercises variable-depth opaque computable DAGs. The coverage script generates
an HTML report and enforces an 85% production-line floor. The default
allocation profile and representation benchmark use the same coefficients
and require satisfied constraints and accepted dense and sparse replays.
The dense solve permits the approximate terminal. Sparse replay requires
strict signs. The profiler reports requested bytes and allocation counts
after warm-up and fails on a nonzero signed live-byte delta. Competitive Criterion rows compare exact Hypersolve
roots and dense solves with the proposal-only `roots` and `nalgebra` float
APIs. The [CGAL comparison](benches/competitors/run_cgal_quadratic.sh)
requires a C++17 compiler, CGAL, MPFR, GMP with C++ support and Python 3.
Before timing root construction it checks that the two exact roots are
distinct and both square to two. The timing checksum counts roots across
warmup and measured iterations. The driver validates this count and the
ordered, positive timing statistics before replacing the report.

The Bareiss solve cases in the certification benchmark and the
performance atlas check replay acceptance inside the timed call.
Exact dense cases require certified solve and replay decisions. The
separate transcendental terminal case requires an approximate receipt.
Sparse fixtures with planted rational solutions also check the returned
coordinates in source order. The minimum-degree solve must pass replay
in both orders. Compare timings only across runs with the same checks.

Sketch timings include checks on each measured report. Lowering checks
the mapping from source constraints to solver rows. Form extraction
counts proof and proposal expressions separately. Neither step establishes
candidate satisfaction. The six built-in sketches must pass replay, with
no rows expected for the entity-only case. The construction benchmark
expects the horizontal constraints on 3–4–5 triangles to fail. The separate
diagnostic benchmark expects sixteen violations of a target distance of
four at a separation of five.

The benchmark protocol and retained/rejected optimization record are in
[PERFORMANCE.md](PERFORMANCE.md). The automatically refreshed
[benchmarks.md](benchmarks.md) catalogues every timing and diagnostic suite,
stored Criterion rows with reported estimates, and comparative ratios; the custom algebraic-fiber
timings are retained in
[algebraic_fiber_benchmarks.md](algebraic_fiber_benchmarks.md), and the external
exact CGAL/Gmpq comparison writes
[cgal_quadratic_benchmarks.md](cgal_quadratic_benchmarks.md). Fuzz replay
instructions are in [fuzz/README.md](fuzz/README.md); dispatch instrumentation
is documented in [dispatch_trace.md](dispatch_trace.md).

## References

These sources describe the exact algebra, interval certification, nonlinear
proposal, and geometric-constraint techniques relevant to Hypersolve:

- Bareiss, E. H. “Sylvester’s Identity and Multistep Integer-Preserving
  Gaussian Elimination.” *Mathematics of Computation* 22, 1968.
  [DOI: 10.1090/S0025-5718-1968-0226829-0](https://doi.org/10.1090/S0025-5718-1968-0226829-0).
- Bouma, W., Fudos, I., Hoffmann, C. M., Cai, J., and Paige, R. “A Geometric
  Constraint Solver.” *Computer-Aided Design* 27(6), 1995.
  [DOI: 10.1016/0010-4485(95)00007-4](https://doi.org/10.1016/0010-4485(95)00007-4).
- Collins, G. E. “Subresultants and Reduced Polynomial Remainder Sequences.”
  *JACM* 14(1), 1967.
  [DOI: 10.1145/321371.321381](https://doi.org/10.1145/321371.321381).
- Farouki, R. T., and Rajan, V. T. “Algorithms for Polynomials in Bernstein
  Form.” *Computer Aided Geometric Design* 5(1), 1988.
  [DOI: 10.1016/0167-8396(88)90016-7](https://doi.org/10.1016/0167-8396(88)90016-7).
- Krawczyk, R. “Newton-Algorithmen zur Bestimmung von Nullstellen mit
  Fehlerschranken.” *Computing* 4, 1969.
  [DOI: 10.1007/BF02234767](https://doi.org/10.1007/BF02234767).
- Levenberg, K. “A Method for the Solution of Certain Non-Linear Problems in
  Least Squares.” *Quarterly of Applied Mathematics* 2, 1944.
  [DOI: 10.1090/qam/10666](https://doi.org/10.1090/qam/10666).
- Marquardt, D. W. “An Algorithm for Least-Squares Estimation of Nonlinear
  Parameters.” *SIAM Journal on Applied Mathematics* 11(2), 1963.
  [DOI: 10.1137/0111030](https://doi.org/10.1137/0111030).
- Moore, R. E. *Interval Analysis*. Prentice-Hall, 1966.
- Nocedal, J., and Wright, S. J. *Numerical Optimization*, 2nd ed. Springer,
  2006. [DOI: 10.1007/978-0-387-40065-5](https://doi.org/10.1007/978-0-387-40065-5).
- Powell, M. J. D. “A Hybrid Method for Nonlinear Equations.” In *Numerical
  Methods for Nonlinear Algebraic Equations*, 1970.
  [DOI: 10.1007/BFb0067700](https://doi.org/10.1007/BFb0067700).
- Sederberg, T. W., and Nishita, T. “Curve Intersection Using Bézier
  Clipping.” *Computer-Aided Design* 22(9), 1990.
  [DOI: 10.1016/0010-4485(90)90039-F](https://doi.org/10.1016/0010-4485(90)90039-F).
- Smale, S. “Newton’s Method Estimates from Data at One Point.” In *The
  Merging of Disciplines*, 1986.
  [DOI: 10.1007/978-1-4612-4984-9_1](https://doi.org/10.1007/978-1-4612-4984-9_1).
- Sturm, C. “Mémoire sur la résolution des équations numériques.” 1835.
  [EuDML](https://eudml.org/doc/183280).
- Tinney, W. F., and Walker, J. W. “Direct Solutions of Sparse Network
  Equations by Optimally Ordered Triangular Factorization.” *IEEE Transactions
  on Power Apparatus and Systems*, 1967.
  [DOI: 10.1109/TPAS.1967.291823](https://doi.org/10.1109/TPAS.1967.291823).
- Yap, C. K. “Towards Exact Geometric Computation.” *Computational Geometry*
  7(1–2), 1997.
  [DOI: 10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).

## Acknowledgements

Hypersolve builds on
[Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal),
[Hyperlattice](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlattice), and
[Hyperlimit](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlimit). The research cited
above informs its algorithms and evidence boundaries without implying
source-code derivation.

## License and contributing

Licensed under the [MIT License](LICENSE) or the
[Apache License 2.0](LICENSE-APACHE), at your option.

Bug reports should include the smallest problem, initial candidate, selected
proposal engine, enabled features, and complete analysis/certification report.
Before proposing a change, run formatting, the focused regression, all-feature
tests, and strict Clippy.

## Extension protocol

Extensions follow the stack-wide [admission protocol](../../docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
