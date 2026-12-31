# Principal complex inverse hyperbolic tangent

Baseline `7042b1ef2`, branch `hyperspatial`, after the epsilon increment.
Hyperlattice owns complex assembly, with existing Hyperreal primitives.
P1–P7 and P17–P20 apply. The missing API is Complex::atanh for the principal
analytic branch on the complex plane excluding real cuts (-infinity,-1] and
[1,infinity). The real axis reuses `Real::atanh`. The logarithmic branch
points at ±1 return `Infinity` when recognized. Proved exterior real points
return `NotANumber`. An unresolved complex cut test returns `Exhausted`.
The scalar real-axis formula can also propagate `UnknownZero` for an
unresolved `1-x` divisor before checking the logarithm's domain. No signed-zero
convention chooses a bank of the cut. This operation is a prerequisite for
reconstructing the isometric coordinate from a native Thompson continuation.

The [DLMF principal-value/logarithm definitions](https://dlmf.nist.gov/4.37)
give, for z=x+i*y off the cuts:

    Re atanh(z) = log(((1+x)^2+y^2)/((1-x)^2+y^2))/4
    Im atanh(z) = atan2(2*y, (1-x)*(1+x)-y^2)/2.

When the sign of x is already available, use a nonnegative log1p argument:
4*x/((1-x)^2+y^2) for x>=0, or -4*x/((1+x)^2+y^2) and negate the result
for x<0. This avoids constructing a ratio near one or a log1p argument near
minus one. Keep the exact logarithmic quotient fallback when x's sign is
unknown; that is not a domain failure. The imaginary axis uses i*atan(y).
Prove cut exclusion from either nonzero y or -1<x<1; do not silently classify
an unknown zero or infer domain membership from display values.

Acceptance starts with a missing-method compile failure. Add an independent
MPFR interval power-series oracle with its whole-tail bound, reciprocal
continuation for large nonreal inputs and explicit coverage of its restricted
comparison domain. Exercise both axes, exact endpoints and cuts, all scalar
families, parity/conjugation, huge and tiny values, offsets near ±1 on both
sides, genuinely unresolved domains, precision order, cancellation, concurrency
and serialized component replay. Feed outputs into subsequent native arithmetic
and spatial consumers with qualification preserved. Keep existing complex,
epsilon and scalar tests. Add independently gated production coverage, completed
benchmark rows, directed cases, sanitizer evidence and a source example.

No new scalar node or wire tag is proposed. This API alone does not implement
Thompson/Lee inversion or establish any physical observational accuracy. Native
scalar precision/cancellation behavior applies; no total-work or heap bound is
claimed. Record executed evidence separately before retaining the increment.

## Original verification

The missing-method failure was reproduced on `7042b1ef2` before integration.
The candidate's 732 frozen runtime, test, README and tooling files match
the integrated tree byte for byte. Complete stable/MSRV checks, native suites,
all four cache configurations, directed/ASan campaigns, twelve independent
coverage floors and all thirteen root integration checks pass. The
[verification record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperspatial/verification/2026-10-19-e2-complex-atanh/README.md)
records commands, failures, hashes, benchmark scope and remaining limits.

## Axis cancellation

On a recognized real axis, refinement of the real component follows the
flag attached to x. On the imaginary axis, refinement of the angle follows
the flag attached to y. The other component is exact zero. The scalar
[quadrant contract](../../hyperreal/docs/admission-atan2-right-half-plane.md)
covers the inverse tangent reductions. Mixed complex arithmetic has no
general rule combining independent cancellation signals.

## Directed series bounds

The [series reference](../tests/support/complex_atanh_oracle.rs) takes
native input intervals and uses MPFR for the independent formula. After
possible reciprocal continuation, require an upper bound
`q = max |Re z| + max |Im z| ≤ 3/4`. The first omitted power is 771.
Dropping the odd divisors bounds the absolute remainder by
`q^771 / (1 - q²)`. Round the radius, numerator, square and quotient up
and the denominator down. Borrow MPFR operands through each directed
operation so an intermediate cannot first round to nearest.

The [tests](../tests/complex_atanh.rs) and
[benchmark](../benches/complex_atanh.rs) require overlap and strict upper
width bounds on both intervals. These checks apply to ordered finite
bounds in the working exponent range. The original verification predates
the rounding repair and its four dyadic regressions.

## Comparing complex enclosures

The [shared interval checks](../tests/support/complex_interval.rs) apply
to atanh, Jacobi sn/cn/dn and Jacobi epsilon. Compare the native rational
endpoints directly with the MPFR endpoints of the reference. Require
ordered pairs and closed overlap. For example, the points 1 and
1 + 2⁻⁸⁰⁰ are disjoint even though rounding the second down to 768
significand bits gives 1.

Use outward conversion to bound widths. Both upward-rounded widths
must be strictly below 2⁻²⁰⁰ in the reference tests and below 2⁻⁹⁶
in each timed workload's validation. Reject incomplete or extra
components. Overlap establishes consistency with the independent
formula at this resolution. It cannot prove equality, and both paths
use native input bounds.

For [component replay](../tests/support/complex_enclosures.rs), evaluate
the original and decoded values separately before any subtraction can
cancel their definitions. The cache tests require one common intersection
across four initial requests, a retry after clearing cancellation and
four concurrent reads. Consecutive overlaps alone permit drift.
