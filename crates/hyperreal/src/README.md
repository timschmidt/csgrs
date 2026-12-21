# Hyperreal source map

Hyperreal represents exact rational values and symbolic real expressions.
Callers can ask for a proof about a value, request a numerical view or keep
the definition for later use. Construction and predicates sometimes evaluate
operands internally, including to check a domain or select an algorithm.

## Where to look

| Source | Responsibility |
| --- | --- |
| [lib.rs](lib.rs) | Crate exports, including the scalar types, predicate filters and proof records |
| [rational/](rational/README.md) | Signed arbitrary-precision ratios, dyadic arithmetic and shared reducers |
| [real/](real/README.md) | Symbolic bases, arithmetic, checked decisions, approximation and conversion |
| [computable/](computable/README.md) | Retained expression graphs, recognition, refinement and integer kernels |
| [verified/](verified/mod.rs) | Executable kernels shared with the verification entry point, with optional proof annotations |
| [structural.rs](structural.rs) | Public facts and certificates for sign, equality, order, magnitude and representation |
| [problem.rs](problem.rs) | Scalar failure categories and their limits |
| [serde.rs](serde.rs) | Feature-gated interchange of definitions, without transient caches or abort signals |
| [simple.rs](simple.rs), [main.rs](main.rs) | Prefix expression evaluation and the command-line program with feature `simple` |
| [trace.rs](trace.rs), [dispatch_trace.rs](dispatch_trace.rs) | Internal trace hooks and optional `dispatch-trace` instrumentation |

## Choosing evidence

- Keep exact rational inputs in `Rational` or `Real`. Finite binary floats enter
  with their exact binary values. Use `Rational::fraction(1, 10)` for one tenth.
  The value of `0.1_f64` differs. Checked import rejects NaN and infinities.
- Use structural facts for questions the representation can answer directly.
  Missing evidence leaves the question open. With `Real`, a successful `==`
  certifies a match. A failed match can still describe equal values.
- Use `certified_sign_until`, `certified_eq_until` or `certified_cmp_until`
  to retain the decision route or an unresolved outcome. A precision floor
  limits outer requests. Child kernels may need guard bits and earlier work
  can supply finer evidence.
- On completed evaluation, `Computable::approx(p)` gives an integer sample
  within one unit of the value scaled by 2^(-p). More negative exponents
  request finer absolute resolution. For an enclosing interval of a scaled
  `Real`, use `certified_rational_interval`. Check its interruption contract.

Warming caches can change the proof route, strengthen an unresolved result
or change which permitted sample is returned. Keep the exact expression
authoritative. A cache hit must preserve proved facts and the requested
accuracy. A primitive float projection alone cannot certify equality.

## Failure and resource limits

Read the returning method alongside `Problem`. Division by a proved zero
gives `DivideByZero`. Failure to establish nonzero can give `UnknownZero`.
A finite comparison schedule can end in `Exhausted` without measuring total
work or memory. An operation reporting `Cancelled` observed a stop request.
Some integer-sample APIs return no status at all. Never use an interrupted
sample to decide a predicate. See the [integer decisions](real/README.md#integer-decisions)
for an example of retries and exact shortcuts.

Choose domain-specific operations where possible. Product sums can share
denominators, fixed-length dot products can drop known-zero lanes and exact
perfect roots avoid expanding a new graph. Stable functions such as `ln_1p`
and `sqrt1pm1` retain the small residual directly. These techniques limit
avoidable growth. They provide no global bound on expression size or cost.

## Build and inspect

Run from the repository root.

```sh
cargo check -p hyperreal --all-features
cargo doc -p hyperreal --all-features --no-deps --document-private-items
cargo test -p hyperreal --all-features --test public_numeric_semantics --test periodic_rounding
```

Private library Rustdoc omits test-only code and local definitions. See the
[review ledger](../../../docs/research/rustdoc-audit.md) for separate checks.

Use dispatch traces to identify the selected path and Criterion to time
equivalent completed workloads. The [benchmark manifest](../Cargo.toml)
lists targets and required features. The [report writer](../examples/write_benchmarks_md.rs)
reads stored Criterion results to update [benchmarks.md](../benchmarks.md).
Running the writer alone measures nothing.
