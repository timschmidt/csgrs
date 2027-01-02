# Changelog

## [0.14.0] - Unreleased

Exact integer quotients from fraction-free elimination can share
signed integer storage. Permanent rational pivots can reuse small
pooled reciprocals, including signed units and fractions.

`Real::integer` now shares the signed small-integer pool with
primitive constructors. Larger integers retain their full magnitude
and sign, including quotients used in Euclidean remainders.
Rounding an exact rational to a signed integer now uses its canonical
denominator to decide whether truncation needs a one-unit correction.
This avoids allocating a temporary rational for the integer part.

`Real::sum_results` streams fallible terms in order and propagates the
first error. Long and unknown-length streams use balanced addition.

### Exact order for weighted arctangents

[Sign queries](src/real/arithmetic/facts.rs) can prove more rational
combinations of principal arctangents and π without sampling. For
example, atan(1/2) + atan(1/3) − π/4 is exactly zero. This also lets
checked replay reject its reciprocal as undefined. The proof counts
full turns and limits the sizes of the weights and tangents. When it
declines, other sign methods remain available.

### Exact signs across wide binary shifts

[Sign queries](src/real/arithmetic/facts.rs) can now certify some
principal-angle sums even when their common power of two would be
too large to construct. Multiplying both sides of an angle comparison
by the same positive scale preserves order. The sign reader keeps
full turns and checks the gap between deferred exponents when
combining dot-product lanes. Unrelated shifts can still require
large allocations.

The [quick start](README.md#quick-start) uses the local checkout for
the unreleased API.

### Exact signs for retained angle dot products

[Sign queries](src/real/arithmetic/facts.rs) now recognize selected
three-term dot products of principal angles. For example, the two
acute angles of a 3–4–5 triangle minus π/2 give exact zero, even
after JSON replay. Direct angle readers also reuse shared sums
without counting a repeated operand only once. Recognition remains
limited by expression depth, argument forms and binary shifts.

### Exact rotations with shared angle expressions

A [radical sign query](src/real/arithmetic/quadratic_tower_sign.rs) can
now recover exact sine and cosine values when repeated uses of a
shared sum hide a large binary shift. A bounded second pass combines
all contributions to each shared term before expanding its children.
This lets whole turns and cancelling terms drop out without building
enormous powers of two. Expressions beyond the traversal limits can
still reach the ordinary coefficient expansion.

### Exact comparisons for retained inverse sine and cosine

A [Computable sum](src/computable/node/algebra.rs) can now certify
`asin(1/2) − π/6` as zero without sampling. The same proof orders
selected scaled or replayed angles against rational multiples of π
using the original argument. Unsupported comparisons can still
require refinement or remain undecided.

### Exact arctangent comparisons and range reduction

Sign queries can now compare a retained principal arctangent with
selected rational multiples of π, including π/8 and π/12. The proof
uses the original argument and its exact difference from the tangent.
See [Real::atan](src/real/arithmetic/elementary_functions.rs).

The rational arctangent kernel now checks the threshold for reciprocal
reduction even when the argument's binary exponent exceeds i32::MAX.
This keeps very large nonintegers out of a divergent series.

### Checked principal angles

Both scalar types now expose a single fallible `atan2`. The Real
method returns a result. The Computable method takes an explicit
sign floor and returns an option. Both can now use a refined nonzero
ordinate when the sign of x remains unknown. See the
[migration](../../docs/MIGRATIONS.md#principal-angles-2027-01-01).

### Structural equality and numerical order

- Replace `Real` ordering operators with explicit certified comparisons.
  Use `min_until` and `max_until` to select a borrowed operand only when
  the order is known. See the [migration guide](../../docs/MIGRATIONS.md#compare-real-values-with-explicit-evidence-2026-12-31).

### Extreme precision grids

- Plan the factorial series for e across the full signed precision range.
  Skip oversized powers of two for coarse quotient rounding and zero
  dyadic endpoints. Inverse isometric latitude now checks its initial
  guard precision before constructing the root bracket. An unrepresentable
  guard still panics. Large nonzero fine-grid values can still exhaust memory.

### Shifted angle coefficients

- Keep large binary shifts separate while proving signs of sine and
  cosine for recognized linear angles. Cancel distributed terms and
  preserve turn parity through half angles. Other expression shapes can
  still expand large powers of two.

### Arctangent rotations

- Extend `Real::radical_tower_sign` to sine and cosine of recognized
  dyadic sums of rational arctangents and quarter turns. Keep full
  turns when selecting half-angle signs. Reject excessively shifted
  single arctangents before expanding their weights. Compound inputs
  can still build large coefficients before the local guards apply.

### Certified enclosures

- Add `Real::to_f64_rounded` for checked nearest-even binary64 projection.
  Exact rationals round directly. Other inputs use the enclosure search
  shared by the checked decimal formatters.
- Keep interrupted samples out of permanent sine, cosine and tangent
  range decisions. Construction may finish a required probe even
  with a stop requested. Discard stopped evaluation samples as before.
- Refine tangent and cotangent directly for coarse output grids. This
  can change the returned integer within the one-unit error bound
  and lets some near-pole requests finish within the refinement limit.
  Check residual grids before sampling and preserve the exact opposite
  exponent for a right shift by `i32::MIN`.
- Correct coarse cosine, tangent and cotangent samples, including
  imported cotangents close to a pole. Coarse quotient requests can
  now require denominator refinement and reach the native precision
  guard. Keep the leading exponent wide for trigonometric dispatch
  and skip optional rational coefficient construction when the
  shift magnitude cannot fit a signed precision.
- Respect the evaluator's stop signal when planning nested
  exponentials. A stopped `expm1` skips operand sampling and series
  planning. A stopped `exp` constructor can retain the exact
  exponential without probing an unrepresentable child grid.
  Keep the stop asserted through return and discard interrupted
  samples before retrying.
- Preserve nonnegative roots across extreme binary scales. The
  square-root evaluator keeps magnitude estimates wide, checks the
  Newton grids before recursion and honors the caller's stop signal
  during magnitude discovery. Direct roots through degree nine can
  move binary offsets into the requested grid. A proved zero no
  longer needs a logarithm. Some unrepresentable native demands
  still panic, and integer operations have no total resource bound.
- Evaluate fitting integer shifts, square-root seeds and Newton
  steps with checked word arithmetic. A fresh kernel sample can
  move into the cache when both neighboring grid integers fit in
  `i128`. Wider values retain arbitrary precision. This removes
  temporary allocations that could abort a cold selected-root
  query under storage refusal. Other allocations can still fail.
- Read cached enclosure endpoints directly when both neighboring
  grid integers fit in `i128`. A finer sample rounds to nearest with
  ties toward positive infinity. Wider endpoints retain the full
  arbitrary-precision path. Constructing the rational bounds and
  evaluating a cold expression can still allocate.
- Restore negative binary precisions through −127 by forming the
  power-of-two denominator in a `u128` before conversion. Wider
  denominators retain arbitrary-precision construction.

### Polynomial signs

- Use `Real::eval_poly_up_to_positive_scale` for a sign or zero test.
  Short rational rows can return the reduced numerator when the
  intermediate products and sums fit in native words. The scale may
  vary with the argument. Use `Real::eval_poly` for the actual value.

### Borrowed integer factors

- `Rational::gcd_magnitudes` can borrow the result from either input.
  Use `.into_owned()` when the divisor must outlive its inputs.
  Denominator clearing keeps the larger multiple directly when one
  denominator divides the other.

### Denominator clearing

- `Rational::clear_common_denominator_slice` returns an exact-size
  iterator borrowing the input slice. The first item uses the scale
  of the whole slice. Callers can reserve their destination once.

### Binary64 bounds near zero

- For reduced dyadics below the least normal magnitude, binary64
  projections and enclosures borrow integer digits without allocating
  shifted copies. Inexact values now get adjacent bounds, including
  values that round to zero. An exact view still requires representability.
- Projected line filters skip a coordinate difference when its multiplier
  is proved zero. An uncertain direction still requires both terms.

### Rational coordinates with stop flags

- Attaching a stop flag to a rational coordinate no longer trips a debug
  assertion in `RationalLine2Filter`. Borrowed binary32 and binary64
  projections round the stored ratio directly even with the flag set.
  This preserves tie and overflow decisions without refining a graph.

### Structural facts

- `Real::structural_scale_sign` can certify that two arrays differ by
  a common positive or negative rational scale without dividing by a
  symbolic component. Consumers still have to establish nonzero length.

### Checked fixed-point output

- `Real::try_fixed_decimal` rounds to a fixed number of fractional
  digits, with exact ties going to even. It shares the
  checked scientific formatter's enclosure search and typed failures.

### Scalar diagnostics

- Use `{:-?}` on `Real` and `Computable` to inspect retained definitions
  without cached approximations, accelerator facts or cancellation handles.
  Ordinary `{:?}` still exposes runtime diagnostics. Both forms can expand
  shared subexpressions. Use native interchange for persistence.

### Planar norms

- When the squared norm exhausts sign refinement, `Real::hypot2` can
  recover exact rational components and move their common denominator
  outside the square root. An observed operand stop blocks this retry.

### Certified integer rounding

- `round_certified` and `trunc_certified` can now return zero for a symbolic
  input of undecided sign when its certified enclosure lies strictly inside
  the interval that rounds to zero. This enclosure check distinguishes an
  observed abort from insufficient separation. Half ties still round away from zero.

### Native reciprocal admission

- `Computable::inverse_until` checks the nonzero domain of a defined native
  operand before constructing its reciprocal. `Problem::Cancelled` reports
  an observed root cancellation. Numeric sign refinement now discards a
  sampled integer when it observes cancellation before publishing the sign.

### Rational division

- `Rational::checked_div` returns the exact quotient for nonzero divisors and
  `Problem::DivideByZero` for zero divisors, including 0/0.

### Exact numeric text

- Integer, fractional and decimal input rejects separators and extra signs
  consistently in word, arbitrary-width and product-tree conversion. This
  fixes incorrect exact values such as 41/40 for malformed `1.2_5`.

### Comparison fixes

- Independently built or reimported three-term dot products now compare
  structurally equal when their rational weights and coefficient graphs match
  in order. This lets exact subtraction and exponential identities reuse the
  represented dot product without numerical refinement.
- Native ordering now checks both operands' root cancellation flags around
  numerical sampling. A stopped sample can no longer reverse a comparison.
  Exact ordering returns `None` when the probe is interrupted. The legacy
  tolerance probe reports its existing no-separation value, `Ordering::Equal`.
  Normal-quantile admission propagates an interrupted probe as `Problem::Cancelled`.
- A numerical tolerance probe at `i32::MIN` declines when the guard precision
  cannot fit. Exact structural comparisons at that tolerance remain available.

### Breaking

- Use `Rational::is_small_for_square_extraction` in place of
  `extract_square_will_succeed`. The predicate checks the stored widths of
  both magnitudes. Exact square-root recognition uses `perfect_nth_root(2)`.

- Use `Real::certified_sign_until` to preserve uncertainty and proof route.
  The removed `best_sign` mapped an unresolved sign to `Sign::NoSign`.

- `Real::sum_products` reports unequal slice lengths as the new
  `Problem::DimensionMismatch`, replacing the unrelated `ParseError` category.
  Shape admission still precedes arithmetic, and matching empty slices still
  produce exact zero. See the repository migration notes.
- With the `serde` feature, `Real::from_json`, `Real::from_bytes`, conversion
  from a CBOR `Value` and the `Deserialize` impl for `Real` now validate the
  decoded value instead of trusting it. Invalid named certificates, an opaque
  value without its computable payload, a payload that contradicts its class,
  and known domain violations return `Problem::ParseError`; a certificate or
  payload relationship that cannot be proved returns the new
  `Problem::UnknownCertificate`. Every partial operation in a computable
  payload must have its operand domain proved, so an undecided domain also
  returns `Problem::UnknownCertificate`. The wire layout is unchanged.
- Removed `Computable::sign`, which reported both zero and an unresolved sign
  as `Sign::NoSign`. Use `Computable::sign_until`, which returns `None` when
  bounded refinement cannot decide the sign.
- `RealOrderingCertificate` has a new `StructuralFacts` variant, so exhaustive
  matches must handle it. The implicit discriminants of
  `DifferenceStructuralFacts` and `BoundedRefinement` increased by one.
- For a nonzero nonunit base and exponent magnitude above 255,
  `Rational::powi` returns `Problem::Exhausted` when the magnitude times
  the sum of the input numerator and denominator widths exceeds 65,536 bits.
  Version 0.13.0 rejected only exponents of 1000 or more bits.
  `Real::powi` keeps such powers exact as lazy values rather than eager
  rationals. Zero raised to a negative power now returns
  `Problem::DivideByZero` from `Rational::powi` instead of zero.
- With the `dispatch-trace` feature, `dispatch_trace::RationalTraceStats` has a
  new public field, `gcd_operand_widths`, so struct literals must set it.

### Added

- `Real::abort_signal` returns the flag attached with `Real::abort`, so a
  consumer can reattach it to a value derived for refinement.

- Add `Rational::ratio_parts`, a borrowed exact, potentially unreduced ratio
  view for resource admission before coefficient copying or canonicalization.
  Existing canonical numerator/denominator getters retain their behavior.

- Add `Rational::reduction_input_bits` to report the operand width of a
  possible deferred reduction without allocating or consulting its cache.

- Cold-domain continuation regressions cover rational cotangents around pi,
  extreme shifted trig arguments, malformed hidden children, exact downstream
  consumers and abort/reset. Bounded structural proofs restore the scoped
  cases without changing imported wires. Shared checked reciprocal products
  may now retain an exact-one expression. The R19 admission records adverse
  construction costs; no general speedup is claimed.

- Rational cache regression tests cover all initial cache kinds, concurrent
  unary publication, independent wide-integer arithmetic and continued exact
  use after source operands are dropped. The R17 lazy-slot layout experiment
  was rejected by its protected latency gate; runtime storage is unchanged.

- Elementary and numerically stable `Real` functions: `cbrt`, `root_n`,
  `powi_i64`, `pow_rational`, `exp2`, `exp10`, `expm1`, `ln_1p`/`log1p`,
  `ln_1m`/`log1m`, `softplus`, `sigmoid`, `logit`, `logaddexp`, `logsubexp`,
  `cot`, `sin_pi`, `cos_pi`, `tan_pi`, `cot_pi`, `sinc`, `sinc_pi`, `cosc`,
  `atan2`, `sqrt1pm1`, `sqrt1m1`, `hypot_minus`, `hypot2`, `hypot3`,
  `mul_add`, `sum_products`, `diff_of_products`, `eval_poly` and
  `eval_rational_poly`.
- Probability and special functions on `Real`: the error-function family
  (`erf`, `erfc`, `erfcx`, `erfinv`, `erfcinv`), standard and parameterized
  normal densities, distribution functions, quantiles, log forms, hazards,
  Mills ratios and moments (`dnorm`, `pnorm`, `qnorm`, `normal_cdf`,
  `normal_quantile` and related methods), `gamma`, `lgamma`, `beta`,
  `ln_beta`/`lbeta`, the regularized incomplete beta and gamma functions, and
  `chi_square_cdf`/`chi_square_sf`. Their domains and implemented parameter
  ranges are documented per method.
- Elliptic and geodetic functions: Carlson `elliptic_rf` and `elliptic_rd`;
  Legendre `elliptic_k`, `elliptic_e_complete`, `elliptic_f` and `elliptic_e`;
  `jacobi_amplitude`, `inverse_elliptic_e`, `jacobi_sncndn`, `jacobi_epsilon`
  and `jacobi_sncndn_epsilon` (parameter m < 1); and
  `inverse_isometric_latitude`.
- Decimal text: `Rational` and `Real` parse scientific notation (for example
  `"1200e-2"`) exactly, without going through floating point, and `Real`
  retains extreme powers of ten lazily. `Real::try_scientific` with
  `ScientificCase` and `Real::try_decimal` return certified rounded text or a
  typed `Problem::UnknownZero` or `Problem::Exhausted`;
  `Real::diagnostic_decimal` and `Real::fixed_decimal` provide display views.
- Certified enclosures and rounding: `certified_rational_interval`,
  `cached_rational_interval`, `certified_dyadic_interval`,
  `Rational::to_f64_enclosure`, `Real::to_f64_exact_dyadic`, the directional
  `floor_certified`, `ceil_certified`, `round_certified`, `trunc_certified`,
  `fract_certified` and `rem_euclid_certified`, and the total `near_integer`.
- Exact sign and structure queries: `immediate_equality`, `immediate_sign`,
  `is_structural_negation_of`, `definitely_irrational`,
  `exact_quadratic_normal_form`, `quadratic_tower_sign` and
  `radical_tower_sign` (signs decided exactly in iterated square-root
  towers).
- Certified geometric determinant signs that avoid building the exact
  determinant (`Real::certified_affine_det2_sign`, `certified_affine_det3_sign`,
  `certified_incircle2_sign`, `certified_insphere3_sign`,
  `certified_linear_form3_sign`), exact 3x3 and 4x4 rational matrix inverses,
  and signed product-sum kernels for downstream geometry crates.
- `Rational` implements `Eq`, `Hash` and `Product` (owned and borrowed) and
  gains `numerator`, `denominator`, `is_positive`, `is_negative`,
  `perfect_nth_root` and `is_perfect_power`. `Real` implements `Product` and
  gains `Real::integer` and `Real::average_pair`. `Problem` implements `Eq`.
  `Computable` gains the error and normal-distribution kernels, `expm1`,
  `near_integer`, `atan2` and `try_compare_to_until`.
- The `simple` expression language and `hyperreal` calculator binary accept
  the new elementary, probability and special functions.
- `Real::representation_size` reports the stored size of a value as a
  `RepresentationSize`: distinct expression-graph nodes, the longest path and
  the largest stored rational in bits, visiting at most a caller limit of
  nodes. It reads stored fields only and is meant for observing growth across
  repeated operations, not as a cost bound.

- `Real::exact_rational_normal_form` proves exact zeros whose leaves are
  rationals, `sin(pi * r)` and `cos(pi * r)` for rational `r`, `sqrt(2)`,
  `sqrt(3)` and square roots of rationals with square-free part dividing 6.
  These values lie in one cyclotomic field, so relations between different
  angles, such as `cot(pi/16) = tan(7 pi/16)`, now decide. The proof reduces
  the expression modulo primes at every conjugate and bounds its norm; it
  never approximates, proves only zero, and declines beyond 4096 nodes, field
  order 16384, degree 1024 or 2^25 work charges. It runs right after the
  polynomial attempt.
- `Real::exact_rational_normal_form` applies `sin(a)^2 + sin(b)^2 = 1` and
  `cos(a)^2 + cos(b)^2 = 1` when `a + b` is proved to be exactly `pi / 2`.
  Exact `cos(pi * r)` is stored as `sin(pi * (1/2 - r))`, so this is the form
  in which the sine and cosine of one rational turn meet; before, only a
  sine and a cosine of one argument were related. Turns beyond the
  cyclotomic order limit now decide, such as `sin^2 + cos^2 - 1` at 1/10000,
  1/360 or 12.345 degrees, and so do Booleans that need it: a cube rotated by
  12.345 degrees and back, or rotated by 1/10000 degree and subtracted from
  itself, was `PredicateUndecided` under strict policy.
- `Real::extended_rational_normal_form` repeats the relation attempt of
  `exact_rational_normal_form` with degree 12 instead of 8 and 32,768 work
  charges instead of 8,192, and accepts a completed projection whether or
  not a relation was used. It is meant to run after every cheaper exact
  stage declines. It decides the zeros of a cylinder rotated by 1/10000
  degree about the axis (1, 1, 1) or by the Euler angles `[a, -a, a]` (degree
  above 8 in the rotation's sines and cosines), which no fixed number field
  of small degree contains.

### Changed

- `Real` and `Computable` are now `Sync` and `RefUnwindSafe`; they were
  neither in 0.13.0. Cloning a `Rational` or `Computable` shares its storage
  instead of copying it.
- More results stay exact: `sin` and `cos` at multiples of π/12 return
  `(√6 ∓ √2)/4` forms; square roots of quadratic surds denest when the
  conjugate norm is a rational square (for example
  `sqrt(x + y + 2*sqrt(x*y))`); and sine, cosine and cotangent of recognized
  `atan(x) + k*π/2` forms are exact, so `sin(atan(4/3) + π/2)` is `3/5`.
- Rational arithmetic, GCD, comparison and approximation paths were
  optimized throughout. Per-change measurements and their limits are recorded
  in [`PERFORMANCE.md`](PERFORMANCE.md).
- License is now `MIT OR Apache-2.0` (was `Apache-2.0`).
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.13.0 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.

### Fixed

- With `dispatch-trace`, decimal output now predicts the locked backend's
  large-base conversion from 64 limbs. Proper fractions classify the
  remainder and denominator. Improper fractions also classify the printed
  whole part. This changes trace counts for affected sizes and fractions.
  The formatted values and the event names are unchanged.

- `Real::exp`, `exp2`, `exp10`, `expm1`, `log2`, `log10`, `ln_1p` and
  `ln_1m` now carry the input's stop flag through exact reductions. This
  includes the `log1p` and `log1m` aliases. Rational points remain readable
  during a stop. Attaching a flag can materialize a lazy basis in serialized
  data. Replay restores the value without the live flag.

- Carlson, Legendre and real Jacobi results now retain cancellation across
  exact reductions. In particular, `jacobi_epsilon` and
  `jacobi_sncndn_epsilon` both retain the flag on a complete quarter period.
  Legendre and Jacobi use the argument's flag first, then the parameter's.
  A flagged result can materialize a previously lazy basis in serialized
  data. The format is unchanged and live flags are never serialized.

- `Real::atan` and `Real::atanh` retain the input's cancellation flag
  through exact reductions and deferred evaluation. `Real::atan2` retains
  a single flag supplied by either or both coordinates.
  Distinct flags continue to follow the selected arithmetic path.

- Compact retained line parameters promote to arbitrary-size rational parts when
  their reduced quotient exceeds `u128`, instead of panicking after a successful
  intersection. Regression coverage includes the original `2^-200` witness,
  both parameter positions, signed large quotients, exact reconstruction,
  binary64/deferred-point entry points and downstream segment predicates.
- Reciprocals of constant products with pi exponent `-32768` retain an exact
  expression when the positive exponent exceeds the compact certificate.
  Large pi powers use shallow graphs, and Laurent recognition preserves the
  reciprocal relation through multiplication and native replay. Regressions
  cover radical/exponential factors, all inverse/division routes, both signs,
  fresh-process replay and policy-controlled downstream use.
- Cyclotomic zero recognition rejects oversized rational-turn orders before
  LCM arithmetic. Large finite angles such as `sin(pi/(2^62+1))` no longer
  panic in checked builds or acquire a false exact-zero certificate when
  overflow checks are disabled. Regression tests preserve both outcomes,
  shared-cache behavior, field limits and downstream exact sign decisions.
- Base-ten logarithm quotients clear the numerator's primitive float cache.
  Warming `ln(5)` before dividing by `ln(10)` no longer makes the quotient
  export the numerator's old binary32 or binary64 value. Regression coverage
  includes scaled and negative logs, all division ownership routes, and replay.

- Small rational pools keep their entries alive for the process lifetime.
  Their caches previously could pin wide descendants of an early simulation
  state. A 1024-step exact spring integration left 3.8 MB live after callers
  released their values.
  - A protected owner can retain an already protected result, or promote a
    fresh result whose numerator and denominator each fit in 64 bits.
    Protection propagates through retained results. Small successors can
    still form chains, and promotion can precede a failed slot insertion.
  - The spring probe recorded 2.4 KB and then 1.9 KB of additional retained
    storage across its first two runs, with no further growth observed, and
    ran about 25% faster. The probe measures that workload. The retention
    rule imposes no total byte or depth cap.
  - The Jacobian and polynomial-import dispatch traces held. The warm
    degree-257 Bézier probe used two more temporaries after the policy
    declined multiword links on an interned parameter.
- The final extended relation attempt can prove common-factor cancellations
  after expansion declines, including the zeros that blocked the binary64
  four-angle cube rotation union. Every factor's inverse obligations remain
  checked; expanded polynomial limits and the shared work budget are unchanged.
  The R18 admission records adverse and inconclusive costs, not a speedup.
- `Real` import accepted a computable payload whose partial operation had an
  operand outside its domain whenever bounded rational admission could not
  refute it, such as `sqrt(-pi)`, `asin(pi)`, `1/(sqrt(2)*sqrt(2) - 2)` or
  `tan(pi/2)`. Strict queries on such a value then certified a sign
  (`asin(pi) > 0`), certified zero under a zero factor or scale, panicked, or
  did not terminate; a Hyperbrep archive with such coordinates validated as a
  trusted model. Import now proves each operand domain, operands first, from
  an exact identity, the existing binary64 filter, or the certified sign
  query that native `Real` operations use. A refuted domain returns
  `Problem::ParseError` and an undecided one `Problem::UnknownCertificate`.
  `Computable` decoding keeps its rejection-only checks, like its unchecked
  native constructors.
- Parsing a decimal with more digits than fit a machine word left its
  fraction unreduced without recording that, although stored parts are read
  as reduced. Equal values then hashed differently and kept dyadic facts
  hidden; the exact binary64 spelling of 10/3 stored a 170-bit denominator
  instead of 52 bits. Such decimals now parse to reduced rationals.
- `Real::to_f64_lossy` and `Real::to_f32_lossy` round exact rationals to the
  nearest value, ties to even, whatever their representation. A rational with
  operands wider than 53 bits, such as a long decimal parsed over a power of
  ten, was rounded twice and could land one ulp away, so equal values could
  convert differently. A value just above a binary32 midpoint could narrow to
  the lower neighbour. A nonzero rational whose denominator exceeds the
  binary64 range returned `0.0`.
- Integer powers of a negative base that fall back to the lazy
  `exp(k * ln x)` construction took the logarithm of the negative base. They
  now use its magnitude and restore the sign by parity.
- `Computable::compare_absolute` could report a perturbation as within
  tolerance from an uncertified magnitude estimate. It now requires a
  certified magnitude.
- A deserialized constant product with a zero power of π evaluated as π
  instead of 1.
- Binary-exponent arithmetic in approximation, shift rewrites and magnitude
  bounds is overflow-checked at the extremes of the `i32` precision range,
  and a nonzero rational whose exponent lies outside that range is no longer
  bounded as zero.

For 0.13.0 and earlier, see [crates.io](https://crates.io/crates/hyperreal/versions).
