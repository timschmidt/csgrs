# Rational

`Rational` is the exact fraction carrier beneath `hyperreal::Real` and the Hyper
geometry kernels. It represents arbitrary-width rational numbers using a sign,
an unsigned numerator and a nonzero unsigned denominator. It does not represent
irrational numbers; `Real` supplies the broader scalar representations.

## Architecture

```text
integer / finite IEEE input ── convert.rs ──┐
                                          ▼
text input ── arithmetic/format_parse.rs ── Rational ── Real / geometry consumers
                                          ▲
                   arithmetic/*.rs ────────┘
                   exact operations, queries and retained evidence
```

| Source | Responsibility |
| --- | --- |
| [mod.rs](mod.rs) | Connect the private modules and re-export arithmetic items to the crate facade. |
| [arithmetic.rs](arithmetic.rs) | Include implementation fragments into one module with shared representation and helper authority. |
| [arithmetic/representation.rs](arithmetic/representation.rs) | Shared payload, retained facts, cache layouts and optional Serde interchange. |
| [arithmetic/ownership.rs](arithmetic/ownership.rs) | Static identities, dynamically shared payloads and weak keys for retained arithmetic. |
| [arithmetic/construction.rs](arithmetic/construction.rs) | Constructors, exact reduction, canonicalization and shared-value reuse. |
| [arithmetic/ops.rs](arithmetic/ops.rs), [aggregate_products.rs](arithmetic/aggregate_products.rs) | Scalar operations, balanced iterator products and fused exact reductions. |
| [arithmetic/comparison.rs](arithmetic/comparison.rs), [queries_conversion.rs](arithmetic/queries_conversion.rs) | Exact equality/order, hash, canonical observations and explicit float views. |
| [convert.rs](convert.rs) | Primitive integer ingress/egress and exact finite-float imports. |
| [arithmetic/format_parse.rs](arithmetic/format_parse.rs) | Text parsing and display; [parse.rs](parse.rs) is only a private documentation anchor. |

Clones share the payload and its retained evidence. Zero has sign `NoSign`,
numerator zero and denominator one. Some internal constructions retain a marked
unreduced ratio with its exact value intact. Canonical observations such as
numerator/denominator access, hashing and formatting obtain a shared reduced
value; exact comparisons can also use the stored ratio directly. A cache entry
or allocation identity is not the definition of rational equality.

`Rational::zero()`, `Rational::one()` and their negations use three static
payloads with independent caches. Even the first `-Real::one()` needs no
heap storage for the signed unit. Arithmetic that uses the small-value pools
stores signed integers of magnitude 2 through 64 and signed reciprocals of
2^k for k from 1 through 63 directly in write-once slots. Reduced fractions
with both magnitudes at most 20 also have inline slots. After a retained
negative misses, negation can borrow a published opposite or initialize its
inline slot. For example, negating a shared 7/11 needs no heap storage even
when −7/11 has never been used.

Square extraction on a permanent integer can reuse the same slots
for its factors. For example, −18 gives (3, −2) because 3² × −2 = −18.
When both parts of a pooled fraction are squares, extraction can
reuse the reduced root and signed unit. For example, 9/4 gives
(3/2, 1). After checking for a retained reciprocal, inversion of a
pooled nonunit integer can borrow the corresponding signed unit fraction.
These paths let a diagonal unit direction use both 2 and 1/2 without
retaining a new pair of reciprocal links.

For a pooled fraction n/d, a shift by ±1 can reuse a small result
because n ± d remains coprime to d. For example, 1/2 + 1 and 3/2 − 1
use the same inline slots as the midpoint and step of a folded cubic.

For a pooled integer x of magnitude at least two, x + 1 can borrow an
existing integer or initialize a slot in ordinary arithmetic.
Ordinary x − 1 keeps an independent nonunit result so later arithmetic
does not add cache links to a permanent integer. The two shifts toward
zero from ±2 give the shared signed units. Both transient modes can
borrow published integer results even from private sources.

For 1 − x with a pooled or fractional operand, the checked word
calculation forms the signed result directly when it fits. This lets
Bernstein conversion compute 1 − 4 and degree elevation compute 1 − 1/3
without first allocating 3 or −2/3.

Other pooled fractions use boxed payloads. If a constructor cannot publish
a box it can still try private storage. Negating a shared 31/29 with a cold
opposite also needs private storage. Some constructors bypass the pools.
Required owners and multiword limbs can still abort on allocation failure.
A weak cache key can outlive an operand without keeping its dynamic value alive.

## Temporary arithmetic

Use `TransientArithmetic::ReuseOnly.run(f)` for cancellable work. It can
read published entries and leaves empty slots untouched. Use
`TransientArithmetic::InternIntegers.run(f)` for short calculations
that may initialize signed integers in the fixed table. For example,
the two interval bounds of 1 − 3 can share −2 even on first use.
Cold fractions still require private storage. Neither mode adds
arithmetic links to protected owners. Ordinary operands can retain
their own results.

The restriction applies to the current thread until the callback
returns or unwinds. An enclosing or nested reuse-only restriction
takes precedence while both are active. Other threads can publish
entries concurrently. Values already published survive an unwind.

## Build and use

From the repository root:

```sh
cargo build -p hyperreal --lib
cargo doc -p hyperreal --lib --no-deps --document-private-items
```

Open `target/doc/hyperreal/index.html` with the default Cargo target directory.
The private docs include `rational` and its implementation modules. Add
`--all-features` to include optional APIs such as Serde. Test functions and
function-local declarations are not automatically exposed by ordinary library
Rustdoc; their coverage is tracked in the [audit ledger](../../../../docs/research/rustdoc-audit.md).

```rust
use hyperreal::{Problem, Rational};

/// Construct exact tenths and divide the sum by a nonzero integer.
fn main() -> Result<(), Problem> {
    let tenth = Rational::fraction(1, 10)?;
    let sum = &tenth + "0.2".parse::<Rational>()?;
    assert_eq!(sum, Rational::fraction(3, 10)?);
    assert_ne!(Rational::try_from(0.1_f64)?, tenth);
    let quotient = sum.checked_div(&Rational::new(3))?;
    assert_eq!(quotient, tenth);
    Ok(())
}
```

## Current behavior and limits

Integer inputs and ordinary ASCII integer, decimal, scientific and fraction
literals preserve their exact values. Finite binary32/binary64 imports preserve
the encoded binary value, including subnormals; `0.1_f64` is not decimal 1/10.
Both signed zeros become canonical rational zero. NaNs and infinities return
`Problem::NotANumber` and `Problem::Infinity` respectively.

`fraction` rejects a zero denominator, including 0/0, and `inverse` rejects zero
with `Problem::DivideByZero`. Use `checked_div` when the divisor can be zero
to receive the same typed error. The `/` operator requires a nonzero divisor
and panics on zero, including 0/0. Integer export rejects fractions before checking the target range;
it does not truncate. Root and other specialized helpers have their own domains
and decline/error contracts, documented with their implementations.

Display is presentation, not general exact replay: an improper fraction can
print as `1 2/3`. Use `Rational::from_mixed_fraction` for that spelling.
Ordinary `FromStr` accepts `5/3` instead. Alternate decimal formatting truncates
at its digit limit. Parsing accepts ASCII digits, one optional leading sign,
and an optional exponent sign in scientific notation. A separator in a numeric
component gives a typed syntax error at every input width. See the
[parser documentation](arithmetic/format_parse.rs).

Shared reductions, dyadic paths and retained products can avoid repeated work,
but arbitrary-width arithmetic and retained result graphs have no general local
work, memory or cancellation budget. The scientific parser's exponent-expansion
guard reports `Problem::Exhausted` for excessive nonzero scale; it is not a bound
on all parsing or allocation. Cache-slot counts and inline node sizes likewise
do not bound retained bytes.

The [crate overview](../../README.md) introduces the public scalar API.
Measurements and optimization history belong in
[PERFORMANCE.md](../../PERFORMANCE.md); open work is tracked in
[FUTURE_WORK.md](../../FUTURE_WORK.md) and the repository audit ledger.
