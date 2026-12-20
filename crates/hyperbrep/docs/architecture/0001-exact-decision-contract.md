# 0001: Exact Scalar and Decision Contract

Status: Accepted
Date: 2026-07-29
Amended: 2026-12-20 (strict scopes and certified comparison)

## Context

`hyperreal::Real` deliberately separates fast structural equality from
mathematical equality. Two values may denote the same real number while
`PartialEq` returns false because their representations differ. Conversely,
bounded refinement may be unable to decide a valid mathematical question.

A BREP kernel cannot turn representation identity or failure to decide into a
topological decision. Vertex incidence, edge closure, loop nesting, surface
membership, orientation, and Boolean classification all depend on mathematical
predicates.

The pre-rebuild kernel used direct point equality and `Real::partial_cmp`
in authoritative paths. This decision establishes the predicate contract
for the geometry and topology APIs.

## Decision

### Authoritative scalar

`hyperreal::Real` is the only authored coefficient scalar accepted or stored
by core geometry. There is no generic coefficient scalar parameter.

A selected solution need not have an independently stored `Real` value.
Opaque `Parameter` retains an exact authored value or an admitted selected
algebraic root, including its source relation and isolator. `try_real` is an
optional view; its absence is not invalidity or approximation. Mathematical
comparison is fallible and strictly certified. Generic polynomial arithmetic
remains in Hypersolve; Hypercurve owns the reused root/chart evidence. HyperBREP
composes this authority into spatial incidence without a second solver.

The retained-parameter API covers spatial inverse queries and comparison.
`GeometricPoint3` can retain selected curve and surface images. The available
comparison, bounds and affine operations depend on the carrier. Topological
vertices store these points. `ParameterRange` retains
canonical selected edge trims separately from authored `ParameterDomain`
coefficients. Exact edge subdivision retains every incident pcurve's source
chart and correspondence. [Selected archive replay](../SELECTED_ARCHIVE.md)
covers the versioned record grammar. General selected surface and contact
validation remains open. Consumers that require independent coordinates
must report their absence explicitly. Selected conic angles return
`UnsupportedSelectedEvaluation`; they are never reinterpreted as rational
chart coordinates. See the
[current contract](../ARCHITECTURE.md#retained-inverse-parameters).

Primitive floats may be accepted only by explicitly named boundary adapters.
An adapter classifies conversion as exact lifting, certified approximation,
lossy import/export, or rejection. A float never becomes an implicit tolerance
or topology policy.

### Three distinct relations

The kernel keeps these concepts separate:

1. Identity: bound references refer to the same model revision and record.
   Use ordinary `Eq`.
2. Representation equality: two values have the same authored/canonical
   representation. Use a specifically named method if an operation needs it.
3. Mathematical equality: two values or geometric images denote the same
   object. Use a certified predicate.

Core geometric carriers do not expose a misleading `PartialEq` as a substitute
for mathematical equality. Tests of geometric meaning use certified helpers,
not `assert_eq!` on carriers.

### Predicate ownership

- Scalar sign/order/equality is implemented by `hyperreal` and surfaced through
  Hyperlimit's predicate API.
- Point equality and lexicographic order use `hyperlimit::point2_equal`,
  `point3_equal`, and the point comparison predicates.
- Orientation, incidence, containment, intersection, and distance comparison
  use the corresponding Hyperlimit predicates.
- Algebraic candidate generation and root isolation belong to `hypersolve`.
- HyperBREP composes those decisions into topology but does not implement a
  second private scalar predicate layer.

The only allowed structural-fact use in HyperBREP is conservative scheduling:
selecting a certified fast path, eliminating work already proved irrelevant, or
choosing an arithmetic kernel. Missing structural facts cannot decide geometry.

Predicate-bearing BREP entry points use the crate's
[strict operation scope](../../src/context.rs). It calls
`hypercurve::with_strict_topology` so ambient and nested provisional or
display-preview callbacks cannot authorize an approximate principal curve
decision. The caller's scope is restored on return and unwinding. Scalar
and spatial predicates continue to receive Hyperlimit's explicit strict policy.
New predicate-bearing entry points must establish this authority before any
principal Hypercurve call. Reading immutable records and metadata requires no
predicate scope.

`OperationContext::strict(WorkBudget)` additionally establishes a caller-visible
synchronous scope through `evaluate`. It shares Hypersolve's instrumented root
refinements and algebraic promotions across nested calls, retaining the outer
`BudgetExceeded` result and admitted `WorkUsage`. Each evaluation starts a fresh
scope; nested scopes also charge their parents. The two counters do not bound
all scalar or geometry work, coefficient growth, memory or time. Worker
allocations, cancellation and full proof-stage receipts remain separate
requirements. See the [operation-scope contract](../ARCHITECTURE.md#operation-scopes)
and [qualification evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-14-operation-context/manifest.json).

### Outcomes

At the predicate boundary, HyperBREP consumes `PredicateOutcome<T>` without
discarding `Unknown`:

```rust
pub enum PredicateOutcome<T> {
    Decided {
        value: T,
        certainty: Certainty,
        stage: Escalation,
    },
    Unknown {
        needed: RefinementNeed,
        stage: Escalation,
    },
}
```

At an operation boundary, outcomes are translated without conflation:

- invalid authored input;
- unsupported geometry family or combination;
- unresolved mathematical predicate;
- exhausted caller resource/refinement policy;
- successful certified result.

Resource exhaustion is not mathematical ambiguity. Unsupported is not
inequality. Unknown is not false.

Scalar failures cross the geometry boundary as
`GeometryError::Numeric(hyperreal::Problem)`. Keep the original `Problem`:
`DivideByZero` proves a zero denominator; `UnknownZero` does not certify a
nonzero denominator; `Exhausted` reports an arithmetic resource/refinement
limit. Do not replace these with a generic projective, elementary-function,
or transform failure, or infer a degenerate geometric result from them.
An overflowing degree/index calculation reports `OutOfRange`.

Single-cause geometry, construction, query, edit, Boolean, persistence and
tessellation errors expose their wrapped cause through `std::error::Error`.
Multi-cause validation reports retain their complete `errors()` collection;
Boolean fallback failures retain both public branch errors. Consumers must
inspect those collections rather than treating one arbitrary cause as the
complete diagnostic.

### Resource policy

Ordinary APIs have no tolerance argument. Operations that can require unbounded
work accept a named resource/refinement policy. The policy controls time,
refinement, expression growth, or fallback availability; it does not redefine
geometric equality.

A reached resource limit must produce a typed resource failure. A predicate
that cannot decide within its supported methods retains its uncertainty.
The two outcomes have different recovery paths.

Derivative jet storage checks both the entry count and its byte layout before
allocation. An unaddressable buffer returns `Numeric(OutOfRange)`; allocator
refusal returns `Numeric(Exhausted)`. The implementation uses Rust's
[checked array layout](https://doc.rust-lang.org/std/alloc/struct.Layout.html#method.array)
and [fallible vector reservation](https://doc.rust-lang.org/std/vec/struct.Vec.html#method.try_reserve_exact).
This guards the requested derivative buffers, not all scalar allocations,
total operation memory, or elapsed time. The full shared work-budget contract
remains a separate requirement.

### Proposal and certification

Approximate arithmetic, spatial indexes, and numerical solvers may propose:

- candidate pairs;
- parameter intervals;
- roots;
- split locations;
- classifications;
- correspondence between intersection branches.

No proposal changes topology until exact replay or certification succeeds.
Approximate results may be returned only by explicitly approximate downstream
operations such as tessellation.

## API Rules

- Authored coefficients use `Real`, `Point2`, `Point3`, exact vectors and exact
  transforms. Selected geometric values use `Parameter`, `ParameterRange`
  and `GeometricPoint3`; their optional stored views do not define validity.
- Point evaluation and topological correspondence borrow `&Parameter` when
  ownership is unnecessary. Native coefficient algorithms borrow `&Real` and
  report an explicit blocker if the required stored view is unavailable.
- The trait target for IDs and direction/role enums is `Eq`, `Ord` and
  `Hash`. Typed slot IDs implement all three. `Direction` and `Orientation`
  currently implement `Eq` and `Hash`. Use their explicit reversal rules
  to change traversal or orientation.
- Geometry records keep fields private.
- Constructors return `Result`; geometric input never causes a public panic.
- A successful `Model` guarantees its documented invariants.
- `RawModel` and failed builder/edit commits retain all known diagnostic
  blockers.
- Successful conventional operations return conventional values rather than a
  readiness report.

## Required Regression Fixtures

The test suite must include:

- two structurally unequal `Real` expressions that are mathematically equal;
- two points with structurally unequal but mathematically equal coordinates;
- a nearby-but-unequal value requiring refinement;
- an equality that remains unresolved under a deliberately small policy;
- exact zero extents represented by non-identical expressions;
- exact loop closure across distinct coordinate representations;
- vertex classification using semantic rather than structural equality.

The [executable example on `STRICT_PREDICATES`](../../src/lib.rs)
compares `Real::pi() + Real::e()` with `Real::e() + Real::pi()`.
Their stored representations differ. Passing the strict policy as the
third argument to `hyperlimit::compare_reals` gives a decided
`Ordering::Equal` with `Certainty::Exact`. The example carries both values
into `Parameter::compare` and requires the same mathematical order.

The [retained parameter tests](../../tests/retained_parameters.rs) exercise
an undecided order separately. For a small positive difference of
exponentials, the strict comparison of one with one plus that difference
returns `GeometryError::PredicateUnresolved` even inside a provisional
callback. That failure cannot justify merging the parameters. The
[work budget tests](../../tests/work_budget.rs) separately check exhaustion,
retry and restoration of strict scopes.

## Consequences

- Some formerly boolean APIs become fallible or explicitly outcome-bearing.
- Algorithms cannot use derived `PartialEq` for convenience on geometric
  carriers.
- Exact common cases remain fast because structural facts and certified filters
  are still valid dispatch tools.
- Tests become clearer about whether they assert identity, representation, or
  geometry.
- Cross-crate equality defects must be fixed before HyperBREP relies on the
  affected operation.

## Rejected Alternatives

### Treat `Real::PartialEq` as mathematical equality

Rejected because it is intentionally structural and incomplete.

### Use an epsilon in HyperBREP

Rejected because epsilon equality is scale-dependent, non-transitive, and
cannot authoritatively determine topology.

### Convert to `f64` for broad or common cases

Rejected for decisions. Conservative floating filters are acceptable only when
their error bounds certify the result.

### Treat unknown as non-equal or outside

Rejected because it silently changes topology according to compute budget.

### Make the scalar generic

Rejected because the goal is one exact kernel with one semantic contract, not a
family of weaker numeric implementations.
