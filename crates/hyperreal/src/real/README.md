# Real

`Real` combines an exact rational scale with a symbolic or computable basis.
The value is the scale times that basis. In particular, `Real::new(r)` uses
the unit basis and stores the exact rational `r` without allocating a graph.

## Reading the representation

| Field | Meaning |
| --- | --- |
| `rational` | Signed multiplier, available to exact reducers before graph construction |
| `class` | The unit basis, a named form such as a power of π or a logarithm, or an opaque basis |
| `computable` | Optional graph for the **basis** and a handle for an attached stop signal |
| `primitive_approx_cache` | Atomic, disposable float view, excluded from serialized definitions |

See [classification.rs](arithmetic/classification.rs) for the invariants of
each named form. The internal tag `Irrational` requires a retained graph.
It proves neither irrationality nor nonzero value. Even exact zero can
have an opaque representation. Some named bases can rebuild a missing
payload. [Folding](convert.rs) incorporates the outer scale when an
operation needs the whole value.

`Real::abort` attaches a flag, materializing a missing graph if necessary,
and clears the local float view. It leaves the flag's value, existing
clones' attachments and shared node caches alone. A derived expression
can replace the graph or carry only one operand's signal. Check the
operation's contract before relying on cancellation.

## Unit directions

Use `Real::normalize2(&x, &y)` when both components need the same
Euclidean length. For (1, −1) the result is (√2/2, −√2/2). Squaring
and adding the components gives one exactly. Reversing both signs
reverses the direction. A proved zero length gives
`Problem::DivideByZero`. For symbolic inputs, deciding the length or
dividing by it can exhaust refinement.

A rational squared length can yield a scale and radical with no stored
evaluation graph. Cloning preserves that representation. Structural
sign and magnitude queries use the scale and radicand directly. A
request for an enclosure can build a temporary graph, so a later
request need not find a cached interval. Use `Real::sqrt` for the
principal root itself when the length is the desired result.

## Integer decisions

For a defined value and completed evaluation, choose the operation that
matches the boundary you need.

| Operation | Successful result |
| --- | --- |
| `near_integer` | Either adjacent integer. At an integer both choices coincide. Rational storage currently chooses floor. |
| `floor_certified`, `ceil_certified` | Greatest integer at most the value, or least integer at least the value |
| `trunc_certified` | Integer toward zero |
| `round_certified` | Nearest integer, with half ties away from zero |
| `fract_certified` | Exact difference from truncation, carrying the input sign when nonzero |
| `rem_euclid_certified` | Exact difference from a whole multiple of a positive modulus, in the half-open interval from zero to the modulus |

For −3/2, floor and nearest give −2. Ceiling and truncation give −1.
The fractional part is −1/2 and the remainder modulo one is 1/2.
The [public tests](../../tests/public_numeric_semantics.rs) exercise these
distinctions. [Replay tests](../../tests/periodic_rounding.rs) cover exact
integer and half-integer boundaries represented by nontrivial graphs.

`near_integer` returns a bare integer. A numerical sample at exponent −2
suffices to choose a neighbor on a completed graph evaluation. An interrupted
sample carries no adjacency guarantee. Never use this method as a fallback
for a cancelled decision.

The [certified methods](arithmetic/representation.rs) use a comparison
floor of −1024 on their bounded decision paths. For example, floor tries
nine integers around an estimate and can still use an exact rational
normal form if comparisons leave the boundary open. An unresolved sign
can suffice for truncation or nearest rounding when an enclosure of the
scaled value lies strictly inside the corresponding interval around zero.
`Problem::Exhausted` can mean this decision schedule failed. The precision
floor sets no total work or memory limit.

For these certified methods an observed stop on an operand outside rational
storage gives `Problem::Cancelled`, including on a warm graph. Hold the flag
through return and clear it before retrying. The original operand is polled
before work and again before publication. Remainder checks the modulus
first and checks the dividend only after proving positivity. A zero rational
modulus therefore still gives `Problem::NotANumber`. Exact rational storage
bypasses the polls. A short pulse between polls can go unseen.

## Other operations and limits

- [Comparisons](arithmetic/comparison.rs) use structural equality for `==`.
  [Certified ordering](arithmetic/facts.rs) can prove equality across
  distinct representations, so `Real` has no `PartialOrd` implementation.
  Use `certified_cmp_until` or `certified_eq_until` to keep the proof
  route and distinguish missing evidence from a proved difference.
  `min_until` and `max_until` borrow the left operand on a proved tie.
  Neither selects an operand when the comparison is unresolved.
- [Product sums and linear algebra](arithmetic/linear_algebra.rs) share
  rational reducers. `sum_products` checks lengths before using known-zero
  lanes. `hypot2` and `hypot3` use dot products before taking a root.
  `eval_poly` and `eval_rational_poly` accept scalar coefficients.
- [Elementary functions](arithmetic/elementary_functions.rs) include
  stable small-residual forms such as `ln_1p`, `expm1` and `sqrt1pm1`,
  and removable limits such as `sinc`. `root_n` recognizes perfect rational
  roots, handles negative odd roots by symmetry and rejects proved negative
  even roots. Positive non-perfect roots of degrees three through nine
  retain explicit root nodes. Larger degrees use rational powers.
- The same file holds the statistical functions. The direct standard normal
  density and CDF use the closed window [−10, 10]. `normal_interval` can
  prove zero mass for equal endpoints before checking that window.
  `qnorm` requires a probability strictly between the CDF caps at −10
  and 10. A float seeds the solver and the retained probability defines
  the result. Gamma and beta support restricted argument families.
  Consult each method for shape restrictions and failure categories.
- [Conversion](convert.rs) preserves the exact binary value of finite
  primitive inputs. Floating output is a projection. Checked [decimal](arithmetic/decimal.rs)
  and [scientific](arithmetic/scientific.rs) formatting have separate decisions.

## Module layout

[mod.rs](mod.rs) connects the modules. [arithmetic.rs](arithmetic.rs)
assembles files in one private scope with `include!`. The sibling
`constructors.rs`, `facts.rs`, `linear_combination.rs` and `approximation.rs`
are documentation anchors. [exact_set.rs](exact_set.rs) summarizes sequences.
Tests include [tests.rs](tests.rs), [arithmetic/tests.rs](arithmetic/tests.rs)
and [immediate equality cases](immediate_equality_tests.rs).

See the [source map](../README.md#build-and-inspect) for build commands
and the [graph guide](../computable/README.md) for refinement and caching.
