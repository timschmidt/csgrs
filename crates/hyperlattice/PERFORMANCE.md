# Performance and Reference Audit

This ledger preserves selected historical optimization experiments and maps the
five linear-algebra references in the README to implementation choices. It records
retained and rejected experiments, including a dense exact-rational determinant
dispatch and a rejected zero-mask multiplication schedule.

## Reading the evidence

Measurements, test counts, source/layout sizes, and words such as "current" or
"now" in the experiment sections refer to those experiments' revisions and
conditions. They are not results from the reader's checkout. Scalar facade and
prepared-matrix names in older sections may no longer exist. Consult the current
[API guide](README.md) and generated Rustdoc for supported entry points; use the
linked checkpoints for historical build, input, and measurement provenance.

The `numerica128` rows use Numerica's Rug-backed `Float` through Symbolica.
The 128 specifies import precision in bits. With the locked dependencies,
`sqrt(128)` returns 129 bits and `exp(128)` returns 121. The direct Rug/MPFR
adapter keeps 128 bits for both. These are storage precisions. The
[adapter tests](tests/mathbench_engines.rs) check them independently of timing.
The `symbolica` rows construct Atom expressions without a target precision.

Input construction, checked-domain handling, cancellation, ownership and setup
costs, retained caches, and output materialization can differ.
Even a common primitive export does not by itself establish identical exact inputs,
certainty, or error guarantees. Historical timing ratios are retained below, but
do not certify interchangeable arithmetic or an end-to-end geometry speedup.

The stored matrix transform timings predate finite export and sign refinement
checks. The symbolic Mat3 batch labeled `all-coord approx` exported only
nine of twelve coordinates. Both Mat3 batch `structural facts` rows queried
only those first nine lanes. The corrected workloads visit all four vectors
and preserve unknown structural facts. Compare fresh measurements from the
same workload revision. The dispatch report counts whole-vector exports
separately from individual scalar conversions.

| Artifact | What it records | Limits when interpreting it |
| --- | --- | --- |
| [`benchmarks.md`](benchmarks.md) | Stored Criterion estimates and retained-case score sections. | Regeneration does not run every workload or prove stored rows share a revision, machine, policy, or completion contract. |
| [`dispatch_trace.md`](dispatch_trace.md) | Selected unmeasured diagnostic closures and caller-normalized matrix profiles. | Trace and timing registrations differ; category labels and counts are not value or performance proofs. |
| [`api_dispatch_trace.md`](api_dispatch_trace.md) | Four fixed public-family workloads, including construction and explicit lossy point exports. | Checks fixed answers and selected dispatch counts. The exported integers are exactly representable. Other rounding cases need separate tests. |
| [`slow_performers.txt`](slow_performers.txt), [`promoted_slow_offenders.txt`](promoted_slow_offenders.txt) | History and selected target/seed identities for the benchmark's own callback recipes. | Seeds are not serialized libFuzzer inputs. Best-of-five wall-clock probes and historical maxima have no stored revision/machine or exact-success receipt; the returned promotion set need not contain 100 cases. |

The promoted score is an integer arithmetic mean of fresh best-of-five probes.
Its "derivative" is a difference of successive score deltas, without division by
elapsed time; promoted sets can change between scores. These measurements do not
establish mathematical replay fidelity or equivalent selection pressure across runs.

## Native scalar API ownership (2026-09-05)

Scalar arithmetic and structural facts now use Hyperreal's native API and type
names. Hyperlattice deletes 36 scalar forwarding functions, including their
abort-specific variants, rather than retaining compatibility aliases. The two
remaining scalar functions, `reciprocal_checked` and `reciprocal_ref_checked`,
have a distinct contract: they reject structurally unknown divisors without
refinement. Native `Real::inverse` may refine to prove a divisor nonzero.

Native `ln`, `log10`, `asin`, and `acos` already own their exact domain checks;
the duplicate lattice preflights are gone. Cancellation is attached directly
with `Real::abort` before scalar arithmetic. Structural `zero_status` neither
refines nor observes cancellation, so its abort wrapper, 21 identical private
matrix helpers, and eight no-op public triangular abort methods are deleted.
General matrix operations retain their genuinely cancellable arithmetic paths.
No replacement interface or persistent cache is added. Production source falls
by 689 lines; `src/scalar.rs` falls from 347 to 64 lines.

The measurements below compare frozen release executables against a snapshot
taken after canonical type renaming but before these deletions. Both use the
same unchanged Hyperreal source, compiler, feature selection, and build target.
The `hyperreal` fixtures construct exact inputs from `f64`; the
`hyperreal-rational` fixtures parse their decimal strings as exact rationals.
Comparisons are within each fixture family, not between those representations.
Timing is pinned to CPU 7 of a Ryzen 7 5800X3D, with compilation and test workers
stopped. Criterion's automatic change reports are not used: each result is the
median of separately recorded process point estimates for that exact row.

Three alternating scalar pairs use 40 samples, 0.1 seconds of warm-up, and
0.5 seconds of measurement per row. The native `asin` rows improve 31.8-32.9%,
`acos` 15.6-18.3%, integer powers 10.4-11.5%, and structural zero queries
10.2-12.3%. The `ln` and `log10` rows improve 2.9-12.0%; explicitly attached
abort variants improve 5.1-27.0%. Unchanged `exp` controls move +0.2% and +1.6%.
These are focused construction/query measurements, not end-to-end geometry
performance claims.

Five longer alternating matrix pairs use 100 samples, 0.5 seconds of warm-up,
and 2 seconds of measurement per row. The complete retained medians are:

| Checked abort operation | f64-derived exact input | Decimal-rational input |
| --- | ---: | ---: |
| Matrix3 inverse | 5.0295 -> 5.0359 us (+0.1%) | 2.8801 -> 2.9354 us (+1.9%) |
| Matrix3 right division | 23.792 -> 24.582 us (+3.3%) | 6.1677 -> 6.0344 us (-2.2%) |
| Matrix4 inverse | 7.5360 -> 7.6492 us (+1.5%) | 6.4780 -> 6.3463 us (-2.0%) |
| Matrix4 right division | 37.442 -> 38.491 us (+2.8%) | 9.9092 -> 9.7470 us (-1.6%) |

The initial two short pairs suggested 4.9-6.7% slower f64-derived division;
three longer pairs then had a noisy +5.0% rational Matrix3 inverse row. All five
longer pairs are retained, including their outliers; the table does not claim
uniform flatness or a matrix speedup. An isolated `checked_pivot` forced-inlining
trial did not establish an overall improvement and was not applied. The native
scalar wins and machinery deletion are retained with the small measured matrix
tradeoff explicitly open for further optimization.

The matched counting-allocator harness checks four scalar operations in both
construction and explicit `f64` export modes, plus checked Matrix3/Matrix4
inversion with exact identity assertions. All 24 baseline/candidate comparisons
at 64 and 256 iterations have identical allocation counts, allocated bytes,
extra peak live bytes, end-live growth, and checksums. Construction-only scalar
checksums summarize structural zero tags, not independently proven values;
export rows and the functional tests cover the arithmetic results. Scalar
end-live growth is zero. Matrix lifetime-cache setup is constant across iteration
counts, not a per-operation leak. This small harness does not replace full slow-fixture
memory accounting.

The unchanged regression-sentinel executable is essentially size-neutral:
text/data/bss total 5,805,199 -> 5,805,259 bytes. The matched memory executable
shrinks 20,500 loaded-section bytes. Mathbench shrinks 147,424 loaded-section
bytes, but also loses obsolete benchmark rows; that number is not a library-only
size improvement.

Final local gates pass 203 default all-target tests, 205 all-feature all-target
tests, 203 all-feature release library/integration tests, and the doctest.
Default and all-feature strict Clippy, warning-denied rustdoc, formatting, and
all fuzz-target builds pass. A deterministic scalar fuzz smoke completes 1,024
runs with inputs up to 64 bytes. Its initial sandbox run hit LeakSanitizer's
ptrace restriction; the host rerun passes without disabling the sanitizer.
The representation oracle additionally verifies that native domain operations
preserve every invalid certificate exposed by all 22 finite scalar recipes,
four signed scales, and both cancellation states.

The cross-crate evidence is recorded in Hypercurve's
`benchmarks/checkpoints/2026-09-05-native-scalar-api.json`. Historical sections
below describe earlier experiments; references to scalar facades there do not
describe the current public API.

## Reference-to-code map

| Reference | Applicable idea | Result in `hyperlattice` |
| --- | --- | --- |
| Bareiss (1968) | Fraction-free elimination controls intermediate growth and avoids rounding in determinant computation. | Not adopted for the fixed 3x3 and 4x4 determinant-only kernels. Bareiss needs pivot selection, exact division, and a singular-pivot policy; the explicit cofactor schedules are division-free and share minors with adjugate/inverse paths. A historical experiment reported a 6.4% improvement from selecting the fused exact-rational reducer for dense public 4x4 determinants; the [recorded point estimates](#retained-dense-exact-rational-determinant-dispatch) imply a different percentage. |
| Berkowitz (1984) | A division-free characteristic-polynomial algorithm over arbitrary commutative rings, expressed as a balanced product of lower-triangular Toeplitz matrices for low parallel depth. | Not adopted. The crate has only fixed 3x3/4x4 determinant and power APIs, not a characteristic-polynomial API. At these sizes the required submatrix powers and Toeplitz products do substantially more sequential work than the existing explicit determinant schedules. Its asymptotic parallel-depth advantage does not apply to these scalar kernels. |
| Gustavson (1978) | Sparse multiplication should schedule work from known nonzero structure instead of forming every nominal product. | Already represented by exact zero probing, per-cell active-lane counts, unrolled 0-4-term reducers, and identity/diagonal/affine shortcuts. Reusing the public structural zero masks was tested and rejected because mask indexing cost more than the scalar's cached zero query. The new sparse sentinels cover this decision. |
| Hou (1998) | The Leverrier-Faddeev recurrence derives characteristic-polynomial coefficients from matrix products and traces, and can produce adjugate/inverse information. | Not adopted for determinant-only or small-power operations. It requires repeated full matrix multiplications plus traces and division by the recurrence index. The source already records benchmark rejection of Cayley-Hamilton/Faddeev-LeVerrier and Berkowitz-style power routes in favor of direct small exponents and exponentiation by squaring. Reconsider only if a caller needs the characteristic polynomial and adjugate together. |
| Yap (1997) | Exact geometric computation benefits from separating combinatorial decisions from numerical realization, filtering easy cases, and delaying exact expansion/division. | Already represented by `Real`-backed structural facts, zero/support masks, immediate matrix dispatch, shared-scale views, homogeneous/projective carriers, and delayed affine division. These facts let downstream predicates choose a small certified route without giving up exact fallback. |

## Immediate matrix API gate

The public matrix API no longer exposes cache, right-divisor, transformed-value,
or materialization lifecycles. `Matrix3` and `Matrix4` now own immediate inverse,
division, scalar transform, and batch-transform dispatch. Batch calls may retain
facts inside one invocation, but that implementation detail does not escape as a
caller-managed object.

The serialized pre-change gate measured the public dense Matrix3 batch transform
at 3.2248 us, the public Matrix4 direction batch at 2.3223 us, and direct checked
Matrix4 division at 7.6979 us. The matching post-change medians were 1.8641 us
(42.2% faster), 2.3565 us (no statistically detectable change), and 7.8231 us
(within Criterion's 2% noise threshold), respectively.

## Retained dense exact-rational determinant dispatch

The cached inverse/division path already had a caller-certified reducer for the
fixed six-minor 4x4 determinant formula, but public `Matrix4::determinant` always
entered the generic zero-probing reducer. The retained branch first certifies that
all sixteen entries are nonzero exact rationals, then reuses the known-rational
minor and final product-sum kernels. Sparse and symbolic matrices keep the original
path, and the determinant remains division-free and infallible.

The historical record lists the dense fractional sentinel at 1.5012 us before and
1.4390 us after, alongside a reported 6.4% improvement and a 95% change interval of
5.38% to 7.46% faster (`p < 0.01`). The two listed point estimates imply a 4.14%
decrease, not 6.4%; reconciling those statistics requires the original sample and
estimator provenance. The recorded numbers are preserved here without treating
them as one consistent percentage calculation. A separate exact-value regression
checks the fractional determinant `75933 / 5000`.

## Retained canonical acosh domain ownership

The compatibility `acosh` and `acosh_with_abort` facades formerly queried
`Real::acosh_domain` and then called `Real::acosh`, which independently enforces
the same exact domain contract. Removing the duplicate preflight leaves domain
ownership in the canonical scalar implementation and eliminates one complete
structural-fact traversal from every successful call. Existing invalid-domain,
endpoint, near-one, and abort regressions retain the public facade semantics.

Matched 100-sample Criterion runs around only the facade change measured:

| exact input | duplicate preflight | canonical owner | result |
| --- | ---: | ---: | ---: |
| `9` | 121.73 ns | 80.929 ns | 33.52% faster |
| `1 + 10^-12` | 274.48 ns | 176.00 ns | 35.88% faster |
| `10^6` | 121.06 ns | 80.531 ns | 33.48% faster |
| `e` | 116.50 ns | 87.589 ns | 24.82% faster |

Combined with hyperreal's exact-MSD domain certificate, exact-symbolic
`acosh(e)` improved from 997.60 ns to 87.589 ns end to end (91.22%) and now
lands within 1.65% of the 86.164 ns exact-dyadic hyperreal control while
beating the 1.6814 us Numerica 128 and 9.8471 us Symbolica rows on the same
construction workload.

## Canonical forward-hyperbolic ownership and crossover

The `sinh`, `cosh`, and `tanh` compatibility facades now delegate to their
canonical `Real` methods instead of independently rebuilding two exponentials.
This preserves the exact zero and integer-log collapses and lets Hyperreal own a
measured hybrid: ordinary inputs retain the compact two-exp structure, while
exact rationals with magnitude at least eight use one `expm1` node and explicit
negative symmetry.

Fresh 50-sample combined construction medians were:

| Operation | Exact dyadic input | Explicit exact rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| `sinh` | 543.51 ns | 532.01 ns | 1.1279 us | 10.839 us |
| `cosh` | 498.27 ns | 481.75 ns | 1.0596 us | 9.5707 us |
| `tanh` | 537.20 ns | 521.00 ns | 1.2054 us | 23.036 us |

Permanent half, negative-tiny, positive-20, and negative-20 controls guard the
crossover. Across those cases Hyperreal construction spans 282.10--595.51 ns
for ordinary inputs and 395.11--585.82 ns for large inputs, while Numerica spans
612.47 ns--1.3376 us. The former large-input gaps of roughly 2.5 us for
`sinh`/`cosh` and 5.0 us for `tanh` are now 526.06--585.82 ns,
534.75--558.47 ns, and 395.11--406.15 ns respectively.

A second group forces an explicit borrowed `f64` result. This includes
materialization but leaves differences in input and rounding contracts. Hyperreal spans
326.70--715.36 ns across all 24 input/representation/operation rows, versus
662.83 ns--1.3919 us for Numerica 128. The view is seeded only from an exact
rational input and remains an approximation accelerator, never an exact
predicate.

## One-pass exact rational-turn cosine

Hyperreal's canonical cosine reducer now returns the signed `SinPi` complement
for a non-tabulated rational turn instead of adding one half and visiting the
rational curve reducer a second time. This preserves the exact facade result
while reducing the `hyperreal-rational/pi_7/cos` row from 486.27 ns to
201.99 ns (58.46%). Fresh controls measured 50.240 ns for the dyadic hyperreal
input, 552.42 ns for Numerica 128, and 1.7514 us for Symbolica.

The cross-stack trace records 12 events instead of 14, one rational comparison
instead of three, no rational addition, and the retained
`pi-rational-direct-sinpi-certificate` dispatch.

## Signed deferred exact-rational inverse sine

Hyperreal now retains every non-special exact-rational inverse sine in one
signed `AsinRational` node. Tiny values preserve the direct series, while
mid-domain and endpoint values defer the same guarded `pi/2 - acos(|x|)`
schedule until approximation. This removes the recursive sign normalization
and eager complement graph without moving approximation to a floating-point
boundary.

Fresh cross-library construction runs reduced `asin(0.999999)` from 239.49 ns
to 156.22 ns and `asin(-0.999999)` from 358.40 ns to 152.54 ns. The exact
rational facade is 93.9--94.1% faster than Numerica 128 and 98.8% faster
than Symbolica on those rows. Cross-stack trace events fell from 14 to 11 for
the positive endpoint and from 15 to 9 for the negative endpoint. Across the
four-value scalar-API batch, inverse-sine events fell from 48 to 39, and the
abort facade fell from 56 to 47.

The scalar API fuzz harness now derives a dyadic half-integer exponent in
`[-4, 4]` for general `pow`. This continues to cover integer, inverse, and
fractional exponent schedules without letting an arbitrary exact integer
allocate gigabytes before the remaining scalar API executes. A final
sanitizer-backed campaign completed 620 cases without a failure.

## Bounded exact-integer exponential powers

Hyperreal now recognizes positive exact integers from 2 through 256 and builds
the exact expression as a binary power of its shared `e` constant. This removes
the former `ln(2)` range-reduction graph while preserving that fallback for
negative integers and values above the measured crossover limit.

The dedicated cross-library `exp 128` row measured medians of 251.06 ns for the
exact-dyadic-input facade and 252.53 ns for the explicit-rational facade, versus
1.0444 us for Numerica 128 and 1.9075 us for Symbolica. Hyperreal is therefore
4.16 times and 7.60 times faster on this exact construction workload. A
controlled build of the former graph measured 3.0952 us, so the retained path
is 91.9% faster than its direct predecessor.

The regenerated dependency trace records `bounded-integer-e-power` for both
Hyperreal rows, making the exact route independently visible in the public API
benchmark. Hyperreal's exhaustive value oracle covers every retained exponent,
and the full Hyperlattice all-target/all-feature gate, strict Clippy, and
warning-denied documentation checks passed with the final dependency source.

## Exact dyadic vector norm reduction

Vector magnitude and normalization were spending most of their time below the
lattice layer while Hyperreal extracted square factors from the exact dyadic
norm radicand. Hyperreal now splits large power-of-two denominators directly
and shares exact residue probes across its remaining factor schedule. No
Hyperlattice arithmetic route or public API changed.

Fresh cross-library medians show the downstream effect:

| Workload | Exact dyadic input | Explicit exact rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| `vec3 magnitude` | 796.04 ns | 1.99 us | 354.38 ns | 8.84 us |
| `vec3 normalize` | 3.30 us | 4.77 us | 601.15 ns | 16.87 us |
| `vec4 normalize` | 3.62 us | 2.70 us | 727.14 ns | 21.87 us |

Relative to the preceding ledger, the exact-dyadic-input route improves by 75.5% for vec3
magnitude, 37.7% for vec3 normalization, and 27.5% for vec4 normalization.
Numerica remains 2.25--5.48 times faster on these construction workloads;
Hyperreal is 5.1--11.1 times faster than Symbolica. The regenerated trace
records the dependency's large-power-of-two square-extraction path beneath the
public vector magnitude and normalization rows.

## Exact reciprocal-radical scaling

The remaining normalization profile was dominated by multiplying each exact
f64 coordinate by the shared reciprocal norm radical. Hyperreal now
cross-cancels dyadic/general rational scales before forming their word or
arbitrary-precision products, while retaining defensive reduction for raw
noncanonical internal fractions. Hyperlattice's borrowed component multiply
and public normalization semantics are unchanged.

Fresh matched 100-sample runs measured:

| Workload | Exact dyadic input | Explicit exact rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| `vec3 normalize` | 2.57 us | 4.67 us | 591.76 ns | 16.62 us |
| `vec4 normalize` | 3.16 us | 2.67 us | 736.42 ns | 22.07 us |

Relative to the preceding ledger, the exact-dyadic-input route is 22.2% faster for vec3 and
12.6% faster for vec4. The exact-rational controls improve by about 2.2% and
1.1%, respectively. Numerica remains 4.34 and 4.29 times faster on these
construction rows; Hyperreal is 6.48 and 6.98 times faster than Symbolica.
The dependency microbenchmark for one coordinate scale fell from 558.37 ns to
239.73 ns (57.1%). A shared batch-scaling prototype did not improve vec3 and
was removed, leaving the direct borrowed component schedule in place.

## Adaptive retained dense self-dots

Repeated magnitude and normalization calls were rebuilding the same exact
three- or four-term sum of squares. Hyperreal now admits that self-dot to its
existing bounded product and linear caches after borrowed-arithmetic reuse is
observed. Admission requires identical `Real` references and a dense row. The
first call, sparse vectors, and equal-but-distinct vectors therefore retain the
aggregate zero-pruned reducer and its allocation behavior.

Matched retained-path medians measured:

| Workload | Before | Current | Change |
| --- | ---: | ---: | ---: |
| three-term dyadic self-dot sentinel | 140.66 ns | 59.50 ns | 57.7% faster |
| `vec3 magnitude`, exact dyadic | 736.4 ns | 183.15 ns | 75.1% faster |
| `vec3 magnitude`, explicit rational | 1.757 us | 108.54 ns | 93.8% faster |
| `vec4 magnitude`, exact dyadic | 734.29 ns | 225.04 ns | 69.4% faster |
| `vec4 magnitude`, explicit rational | 636.05 ns | 228.93 ns | 64.0% faster |

The exact-dyadic vec3 magnitude now beats the matched Numerica 128 row at
361.11 ns by 1.97 times. The cold three-term sentinel remained effectively
unchanged at 211.16 ns before and 210.75 ns after. Permanent cold, retained,
and equal-but-distinct sentinels protect the dispatch boundary. Exact outputs
and the downstream CSGRS benchmark checksums were unchanged; its sparse face
normal and general dot-product controls remained on their former schedules.
No Hyperlattice API or arithmetic schedule changed. The initial self-dot route
added no cache kind or node-layout growth.

## Retained normalization with multiple product partners

Normalization gives each dense coordinate two repeated products: its square in
the norm and its scale by the shared inverse norm. A single primary product slot
cannot retain both. Hyperreal now uses an existing polymorphic binary entry only
after both primary slots are occupied, and records one conflict-admission attempt
in the existing retained-facts byte. Full boxes fall back after that attempt.
One-shot normalization therefore keeps its former allocation policy,
`RationalData` remains 88 bytes, and the retained box stays bounded and
serialization-invisible.

The inverse-radical path also reuses the exact rational already carried by the
`Sqrt` class instead of reconstructing an equal integer node. Four-term
self-dots use a balanced sum, and `1 + 1` returns the canonical small integer;
together these keep norms containing unit coordinates on stable identities.

Matched public medians measured:

| Workload | Before | Current | Numerica 128 | Current vs before |
| --- | ---: | ---: | ---: | ---: |
| `vec3 normalize`, exact dyadic | 978.73 ns | 516.77 ns | 590.64 ns | 47.2% faster |
| `vec4 normalize`, exact dyadic | 1.1886 us | 585.67 ns | 676.71 ns | 50.7% faster |
| `vec4 normalize`, explicit rational | 1.224 us | 1.032 us | - | 15.7% faster |
| wide-dyadic retained normalization sentinel | 1.5685 us | about 0.30 us | - | about 80.9% faster |

The exact-dyadic vec3 and vec4 rows are now 12.5% and 13.5% faster than
Numerica 128, respectively. Explicit-rational vec3 normalization remained
effectively neutral at 1.915 us. The cold wide-dyadic sentinel measures 1.50 us
and never allocates the secondary-product box; the retained self-dot sentinel
remains near 59.5 ns.

## Word-accumulated exact dyadic dots

The exact-rational shared-denominator reducer previously allocated one
`BigUint` product per dense dyadic lane, even when the aligned signed total fit
in `u128`. Hyperreal now tries a checked word accumulator first, reduces its
power-of-two denominator by shifts, and falls through unchanged when a product,
alignment, or total overflows. This adds no cache or object storage.

Matched public medians measured:

| Workload | Before | Current | Numerica 128 | Current advantage |
| --- | ---: | ---: | ---: | ---: |
| `vec3 dot`, exact dyadic | 453.02 ns | 227.11 ns | 257.12 ns | 11.7% |
| `vec4 dot`, exact dyadic | 408.77 ns | 223.75 ns | 326.88 ns | 31.5% |
| `mat3 transform vec3`, exact dyadic | 2.77 us | 2.01 us | 906.03 ns | - |
| `mat4 transform vec4`, exact dyadic | 7.49 us | 3.47 us | 1.66 us | - |

The vec3/vec4 dot construction rows improve by 49.9%/45.3%. Matrix transforms
also benefit without changing their arithmetic dispatch; the follow-up below
removes their remaining structural-fact overhead. The sparse vec4 dot control
remains 51.45 ns. A wide-denominator regression exercises the word result with
a denominator beyond `u128`, while an over-wide numerator proves exact fallback
to the arbitrary-precision reducer.

## Minimal direct transform dispatch

Direct matrix-vector multiplication formerly built the complete public matrix
fact report before reading only identity, diagonal, affine, and translation
flags. That report scans exact-set structure, masks, symbolic dependencies,
uniform scales, triangularity, and signed permutations; those facts remain
appropriate for explicit `structural_facts` queries and internal batch dispatch,
but were dead work for a one-shot transform.

The const-generic direct transform bridge now short-circuits over only the facts
its branches consume. Six bridge-only mask/dependency/uniform-scale helpers were
removed with the duplicated full-report construction, reducing
`src/matrix/core.rs` by 204 net lines without changing public types or stored
state.

Matched medians measured:

| Workload | Before | Current | Numerica 128 | Current advantage |
| --- | ---: | ---: | ---: | ---: |
| owned `mat3 transform vec3` | 2.01 us | 728.52 ns | 906.03 ns | 19.6% |
| owned `mat4 transform vec4` | 3.47 us | 1.123 us | 1.66 us | 32.3% |
| borrowed mat3 transform | 2.081 us | 603.61 ns | - | 71.0% faster than before |
| borrowed mat4 transform | 3.213 us | 869.60 ns | - | 72.9% faster than before |

Identity, diagonal, translated point/direction, dense, projective, symbolic,
owned/borrowed, and batch equivalence tests protect the same exact dispatch
decisions. No approximation or new public lifecycle is involved.

## Scalar-owned dense 4x4 inverse

Dense exact-rational 4x4 inversion formerly wrapped each of twelve minors,
sixteen cofactors, and the determinant as separate `Real` intermediates before
scaling the result. The exact-rational route now transfers the fixed cofactor
schedule to Hyperreal once, where those intermediates remain `Rational` values.
Sparse, affine, triangular, diagonal, identity, and symbolic matrices keep
their existing lattice-owned schedules.

Fresh matched medians measured:

| Workload | Before | Current | Numerica 128 | Change |
| --- | ---: | ---: | ---: | ---: |
| dense `mat4 inverse`, exact dyadic | 23.016 us | 21.288 us | 9.132 us | 7.5% faster |
| dense `mat4 inverse`, explicit rational | about 7.85 us | 6.877 us | - | 12.4% faster |
| dense `mat4 inverse checked`, exact dyadic | 24.57 us | 20.987 us | 8.900 us | 14.6% faster |
| dense `mat4 inverse checked abort`, exact dyadic | about 24.6 us | 21.108 us | - | about 14% faster |

Perf sampling moved `Real::detailed_facts` below 1% self time; arbitrary-
precision division/GCD and dyadic alignment now dominate. A rejected
common-denominator prototype regressed the heterogeneous exact-f64 workload to
83.3 us by widening every entry to the smallest exponent, so no such schedule
or retained state remains. Exact inverse/product identities and singular-error
tests cover the scalar aggregate, ordinary, checked, and abort-aware routes.

## Representation-aware dense matrix inverse

Dense inverse now distinguishes exact dyadic inputs from general exact
rationals in one retained scan. General rationals retain Hyperreal's aggregate
cofactor kernel, while binary64-derived dyadics enter a certified shift-aligned
two-factor reducer. Mat3 uses its Real-level dense cofactor schedule; mat4
passes the retained representation fact into its scalar aggregate. Generic
non-dyadic product sums never pay a failed dyadic classification per cofactor.

Fresh matched medians measured:

| Workload | Before | Current | Numerica 128 | Improvement |
| --- | ---: | ---: | ---: | ---: |
| exact-dyadic mat3 reciprocal | 5.537 us | 4.146 us | 2.304 us | 25.1% |
| exact-dyadic mat3 inverse checked | 4.794 us | 4.226 us | 2.283 us | 11.8% |
| exact-dyadic mat4 reciprocal | 21.676 us | 18.257 us | 8.759 us | 15.8% |
| exact-dyadic mat4 inverse checked | 21.229 us | 18.756 us | - | 11.6% |

The explicit-rational controls remain 2.860/3.248 us for mat3 reciprocal and
checked inverse, and 7.432/7.456 us for mat4. A full common-denominator
integerization prototype was rejected: heterogeneous binary64 exponents widened
cofactors enough to regress mat3/mat4 reciprocal to 30.7/82.7 us.

## Minimal direct matrix multiplication dispatch

The six owned/borrowed 3x3 and 4x4 multiplication wrappers formerly built two
complete structural fact reports to read only identity and diagonal flags.
Dense and sparse arithmetic then independently scanned zero structure for its
active product schedule. Perf attributed roughly 30% of dense mat4 time to the
discarded exact-set and scalar fact construction.

One const-generic short-circuit probe now serves those wrappers and the direct
mat3 transform path. It checks only off-diagonal zeros and, when diagonal, the
diagonal ones. Removing the older mat3-only probe leaves
`src/matrix/core.rs` thirteen lines smaller; public structural facts and scalar
arithmetic internals are unchanged.

Fresh matched medians measured:

| Workload | Before | Current | Numerica 128 | Current advantage |
| --- | ---: | ---: | ---: | ---: |
| owned `mat3 mul mat3`, exact dyadic | 4.746 us | 1.461 us | 2.445 us | 40.2% |
| owned `mat4 mul mat4`, exact dyadic | 8.395 us | 3.380 us | 5.290 us | 36.1% |
| borrowed `mat3 mul refs`, exact dyadic | - | 1.303 us | 2.160 us | 39.7% |
| borrowed `mat4 mul refs`, exact dyadic | - | 3.017 us | 4.992 us | 39.6% |
| sparse owned mat4 multiply | 4.061 us | 678.14 ns | - | 83.3% faster than before |

Explicit-rational owned mat3/mat4 multiplication measures 1.209/2.545 us.
Post-change profiling contains no matrix/scalar structural-fact frames above
1% self time; the exact signed-product reducer is now the dominant work. The
mat3 transform control remains flat at 724.25 ns.

Matrix fuzzing also exposed that the older `powi` dense shortcut sampled only
three nonzero lanes. A sparse extreme-f64 matrix could therefore select a
dense reducer that disagreed with ordinary zero-pruned multiplication. The
certificate now proves every lane nonzero while replacing, rather than adding
to, the fallback's full zero scan. The minimized reproducer and a fresh 10,000
case campaign pass. Dense exact-dyadic mat3/mat4 `powi` remain ahead of
Numerica 128 at 5.019/7.164 us versus 6.277/14.065 us.

## Minimal checked-normalization certificate

Checked vector normalization previously built the complete public structural
fact summary merely to decide whether the squared norm was zero. That summary
also scans for exact-set properties, symbolic dependencies, zero masks, and
geometric metadata that normalization does not use. The checked path now scans
only component zero status and stops at the first proven nonzero component.
This is exact in an ordered real field because a sum of squares is nonzero if
and only if at least one component is nonzero. All-zero inputs still report
`DivideByZero`, and undecidable inputs still report `UnknownZero`.

Fresh matched 100-sample runs measured:

| Workload | Exact dyadic input | Explicit exact rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| `vec3 normalize checked` | 2.56 us | 3.60 us | 528.75 ns | 17.43 us |
| `vec3 normalize checked abort` | 2.60 us | 3.63 us | - | - |

Criterion measured a 15.5% improvement for the Hyperreal checked path and
11.6% for exact rational inputs. The abort-aware forms improved by 15.8% and
12.0%, respectively. The remaining Hyperreal-to-Numerica gap on the comparable
checked row is 4.85 times, down from 5.73 times in the fresh pre-change run;
Hyperreal is 6.8 times faster than Symbolica. The full all-target/all-feature
gate, 256-case property suites, strict Clippy, warning-denied documentation,
and 5,928 clean-exit vector fuzz executions passed with the final source.

## Native exact integer-power delegation

The scalar `powi` facade formerly specialized powers through five with generic
`Real` multiplication. Profiling exponent five showed that the three
multiplications spent most of their time constructing intermediate `Real`
values and reducing exact rational products. The retained implementation now
delegates to Hyperreal's machine-sized integer-power kernel, which raises the
retained rational scale directly and preserves radical and symbolic classes.

Fresh four-case Criterion medians measured:

| Engine | Before | After | Result |
| --- | ---: | ---: | ---: |
| Hyperreal exact dyadic input | 376.76 ns | 161.11 ns | 57.2% faster |
| Hyperreal explicit rational | 2.813 us | 210.93 ns | 92.5% faster |
| Numerica 128 control | 85.45 ns | 84.53 ns | unchanged |
| Symbolica control | 1.559 us | 1.545 us | unchanged |

The exact-dyadic gap to Numerica fell from 4.41x to 1.91x, and Hyperreal is 9.6x
faster than Symbolica on the same construction workload. The regenerated
cross-stack trace replaces the multiplication chain with
`native-real-i64-kernel`, `real/powi-i64/rational-exact`, and the exact
word-sized or dyadic-denominator Rational power path. Regression tests cover
fractional fifth powers and symbolic reciprocal preservation.

Hyperreal's follow-up adaptive product-chain reuse removes the remaining repeated
`powi(..., 5)` gap without changing this facade. Matched medians are now
43.44 ns for exact dyadic inputs and 75.84 ns for explicit rational inputs, versus
83.31 ns for Numerica 128 and 1.507 us for Symbolica. The first call still uses
the direct exact integer kernel; only an observed repeated base takes the bounded
retained-product chain.

## Canonical square-root domain ownership

The compatibility `sqrt` facade formerly built complete structural and domain
facts before calling `Real::sqrt`, which immediately performs the authoritative
exact sign/domain check itself. Removing that duplicate preflight preserves the
same `Problem::SqrtNegative` contract and leaves domain ownership in Hyperreal.

The stored 573.91 ns row had already fallen to 196.04 ns after dependency-side
square extraction work. Around only the facade change, the four-case exact-dyadic
median fell another 21.4% to 153.56 ns and the explicit-rational row fell 22.4%
to 154.89 ns. Fresh controls measured 95.12 ns for Numerica 128 and 1.450 us
for Symbolica, reducing the exact-dyadic/Numerica gap from the stored 5.95x to
1.61x while making Hyperreal 9.4x faster than Symbolica.

The regenerated trace removes four domain-fact, four detailed-fact, and four
structural-fact events from each four-case workload. Canonical `Real::sqrt`
still records every exact sign and perfect-square or retained-radical route.

Hyperreal's follow-up adaptive square-reduction retention removes the remaining
repeated-call gap without changing this facade. Fresh 50-sample medians are
49.18 ns for exact binary64-derived dyadics and 34.07 ns for explicit rationals, versus
96.34 ns for Numerica 128 and 1.478 us for Symbolica. That is 68.0% and 78.0%
faster than the preceding Hyperreal rows, and both exact forms now beat the
fixed-precision control. A permanent per-case group confirms the result is not
an averaging artifact: both Hyperreal forms beat Numerica on `9`, `1e-12`,
`1e12`, and imported `e`. The trace exercises three calls per source value and
records both adaptive admission and the retained exact reduction.

## Retained exact scalar products

Fresh core arithmetic measurements replaced stale ledger rows and identified
multiplication as the largest scalar gap: 105.23 ns for exact binary64-derived dyadics and
198.74 ns for explicit decimal rationals, versus 48.48 ns for Numerica 128 and
1.532 us for Symbolica. Perf sampling attributed most exact cost to result
allocation/free, word-result construction, and a wide dyadic BigUint schedule;
`Real` dispatch itself accounted for only about 1.5% of samples.

Hyperreal now shares canonical storage for small reduced dyadics, keeps
word-sized numerators in `u128` when only a combined dyadic denominator is
wide, and retains one exact product per immutable operand under weak,
cycle-free keys in both commutative directions. A direct dependency benchmark
measures a retained rational product at 10.38 ns and the rational-backed
`Real` product at 23.03 ns. The separately recorded fresh wide-dyadic row is
166.78 ns, keeping cold construction visible rather than folding it into the
retained result claim.

The decimal-rational fixture also formerly saturated `value * 10^15` into
`i64` for values above about 9,223. It now parses Rust's finite decimal display
exactly. The decimal fixture can therefore represent `10^9 * 10^-9` as
one. A competitor importing binary64 can still represent a different input.

Final matched Criterion medians are:

| Operation | Exact dyadic input | Explicit exact decimal rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| add (retained workload) | 29.68 ns | 31.27 ns | 42.36 ns | 1.287 us |
| subtract (retained workload) | 31.14 ns | 32.72 ns | 44.66 ns | 2.434 us |
| multiply (retained workload) | 32.98 ns | 32.90 ns | 44.16 ns | 1.532 us |

The adjacent multiplication rerun remains 25.3% faster than Numerica 128 and
46 times faster than Symbolica for the exact-dyadic-input route, after starting 2.17
times slower than Numerica. The complete regenerated trace exercises all five
arithmetic operators; multiplication records cold word/wide routes followed by
`retained-product` hits while `Real` reports its authoritative
`exact-rational` route.

## Retained exact scalar linear operations

Per-case probes showed that small-dyadic add/subtract cases were already within
about 1-3 ns of Numerica 128. The remaining aggregate deficit came from repeated
wide-dyadic results: exact `10^9 +/- 10^-9` cost about 79-80 ns, while
subtracting opposite exact `10^-12` inputs cost about 86 ns.

Hyperreal gives each immutable rational one lazily boxed linear-result slot,
separate from product retention. Shared storage on either operand admits a
result immediately. Otherwise, the first borrowed operation records a one-byte
reuse hint without allocating, the second admits the bounded result, and later
operations reuse it. Sum and directed-difference results can use opposite
operand slots. Weak keys keep identity exact, serialization ignores the
accelerator, occupied slots avoid speculative allocation, and `RationalData`
remains 88 bytes. Direct cold sentinels measured 87.78 ns for both operations;
retained rational operations measured 8.47 ns and 9.05 ns.

Matched facade medians fell from 55.58 ns to 29.68 ns for addition and from
68.41 ns to 31.14 ns for subtraction, reductions of 46.6% and 54.5%.
Hyperreal is now 29.9% faster than Numerica 128 on addition and 30.3% faster on
subtraction; the adjacent multiplication rerun remains 25.3% faster. Shared
scalar trace rows execute twice, while borrowed carrier rows execute three
times to record `rational/linear/reuse-observed`, admission on the second
operation, and `retained-sum` or `retained-difference` on later operations.

## Adaptive borrowed carrier operations

The original carrier decomposition showed no meaningful array-construction
penalty: representative scalar lanes accounted for the complete `Vec3` time.
The missing information was reuse of a rational stored uniquely inside a
borrowed `Real`; its `Arc` count alone could not see that the outer vector,
matrix, complex number, or point was retained.

Adaptive admission removes that blind spot without penalizing first use. A
fresh exact `Vec3` add/sub sentinel measured 293.31 ns / 296.81 ns versus the
prior direct 299.67 ns / 300.79 ns. Repeated borrowed medians are:

| Operation | Previous Hyperreal | Adaptive Hyperreal | Numerica 128 | Hyperreal advantage |
| --- | ---: | ---: | ---: | ---: |
| scalar add refs | 157.91 ns | 19.74 ns | 44.28 ns | 55.4% |
| scalar sub refs | 123.80 ns | 19.97 ns | 47.00 ns | 57.5% |
| Vec3 add refs | 187.50 ns | 72.61 ns | 122.07 ns | 40.5% |
| Vec3 sub refs | 221.44 ns | 76.22 ns | 136.57 ns | 44.2% |
| Vec4 add refs | 382.04 ns | 93.99 ns | 176.08 ns | 46.6% |
| Vec4 sub refs | 369.78 ns | 98.57 ns | 179.82 ns | 45.2% |
| Complex add refs | 160.77 ns | 34.44 ns | 84.70 ns | 59.3% |
| Complex sub refs | 188.79 ns | 35.33 ns | 93.02 ns | 62.0% |
| Mat3 add refs | 679.18 ns | 355.33 ns | 439.02 ns | 19.1% |
| Mat3 sub refs | 757.42 ns | 385.40 ns | 470.46 ns | 18.1% |
| Mat4 add refs | 807.89 ns | 493.29 ns | 765.62 ns | 35.6% |
| Mat4 sub refs | 964.41 ns | 555.35 ns | 817.04 ns | 32.0% |

Borrowed `Point3 - Point3` also falls from 75.03 ns with cloned scalar
operands to 53.03 ns, a 29.3% reduction.

## Owned linear carrier operations

Owned vector and matrix operators previously moved every `Real` through nested
array iterators, built a second result array, and then destroyed both consumed
inputs. Nested derived matrix cloning also compiled into substantially more work
than the equivalent fixed set of vector clones.

Owned add/sub now update the consumed left carrier through exact `AddAssign` or
`SubAssign` lanes and return that storage. Exact-rational assignment replaces
only the rational scale, while explicit fixed-size Matrix3/Matrix4 clones expose
every lane directly to cross-crate inlining. The public row-major representation
and exact results are unchanged.

| Operation | Previous Hyperreal | Reused Hyperreal | Numerica 128 | Hyperreal advantage |
| --- | ---: | ---: | ---: | ---: |
| Vec3 add | 185.97 ns | 118.64 ns | 123.73 ns | 4.1% |
| Vec3 sub | 189.31 ns | 117.81 ns | 135.87 ns | 13.3% |
| Vec4 add | 225.02 ns | 159.83 ns | 174.44 ns | 8.4% |
| Vec4 sub | 231.31 ns | 159.87 ns | 176.50 ns | 9.4% |
| Mat3 add | 993.23 ns | 332.77 ns | 452.86 ns | 26.5% |
| Mat3 sub | 1.040 us | 347.12 ns | 482.26 ns | 28.0% |
| Mat4 add | 1.253 us | 635.13 ns | 758.16 ns | 16.2% |
| Mat4 sub | 1.338 us | 665.25 ns | 816.63 ns | 18.5% |

Owned scalar multiplication and the reciprocal-multiply phase of owned scalar
division now use the same consumed-carrier schedule. The exact multiplier updates
only each lane's rational scale; symbolic lanes retain the general borrowed
arithmetic fallback.

| Operation | Previous current path | Optimized current | Numerica 128 | Hyperreal / Numerica |
| --- | ---: | ---: | ---: | ---: |
| Vec3 mul scalar | 126.30 ns | 91.63 ns | 119.31 ns | 0.77x |
| Vec4 mul scalar | 150.85 ns | 108.07 ns | 158.24 ns | 0.68x |
| Mat3 mul scalar | 412.60 ns | 184.44 ns | 647.22 ns | 0.28x |
| Mat4 mul scalar | 553.19 ns | 305.44 ns | 1.124 us | 0.27x |
| Vec3 div scalar | 382.95 ns | 118.51 ns | 169.34 ns | 0.70x |
| Vec4 div scalar | 438.33 ns | 147.80 ns | 225.42 ns | 0.66x |
| Mat3 div scalar | 1.040 us | 229.99 ns | 787.66 ns | 0.29x |
| Mat4 div scalar | 1.527 us | 381.16 ns | 1.37 us | 0.28x |

Scalar multiplication and division now beat the comparison baseline at every fixed
carrier size. Shared exact divisors retain one reciprocal in Hyperreal's bounded
arithmetic cache. The forward edge owns that result and its reverse edge is weak, so
repeated division presents a stable factor identity to every lane's product cache
without an ownership cycle. The rational-fixture division rows are similarly
118.51--377.44 ns. Mat4 subtraction remained statistically unchanged at 671.87 ns
while the cache layout was varied.

Exact negation now retains one opposite-sign rational beside the existing reciprocal
without enlarging `RationalData` or displacing either linear-result slot. Fixed-size
owned and borrowed vector/matrix kernels make each lane explicit, and borrowed exact
`Real` negation constructs the result directly instead of cloning and then replacing
its rational scale. The clone-inclusive scalar row falls from 57.60 ns to 19.23 ns,
beating Numerica 128 at 20.38 ns and Symbolica at 1.06 us. Matched carrier medians are:

| Operation | Previous Hyperreal | Optimized Hyperreal | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| Vec3 neg (clone-inclusive owned row) | 195.68 ns | 89.59 ns | 50.34 ns | 3.13 us |
| Vec4 neg (clone-inclusive owned row) | 222.00 ns | 108.93 ns | 63.70 ns | 4.02 us |
| Mat3 neg (clone-inclusive owned row) | 775.02 ns | 209.49 ns | 423.07 ns | 9.02 us |
| Mat4 neg (clone-inclusive owned row) | 1.20 us | 357.86 ns | 728.99 ns | 13.98 us |
| Vec3 neg ref | 169.24 ns | 42.82 ns | 46.09 ns | 3.09 us |
| Vec4 neg ref | 214.43 ns | 50.90 ns | 63.57 ns | 4.04 us |
| Mat3 neg ref | 538.23 ns | 118.77 ns | 416.49 ns | 8.43 us |
| Mat4 neg ref | 766.60 ns | 197.26 ns | 748.76 ns | 13.80 us |

Borrowed negation and both matrix ownership forms now beat Numerica at every fixed
carrier size. The main owned vector row still times cloning the reusable fixture inside
the loop, unlike the external engines' reference-to-result API; that 42--47 ns setup
cost is recorded separately instead of being attributed to the negation kernel. The
clone-inclusive owned vector rows still improve by 51--54%, and all optimized rows
remain at least 34 times faster than Symbolica.

## Rejected zero-mask multiplication experiment

Matrix multiplication obtains `Matrix3StructuralFacts` or `Matrix4StructuralFacts`
before entering the sparse borrowed kernel. The experiment passed those facts' retained
zero masks into the kernel and replaced each `Real::definitely_zero()` probe with a bit
lookup. The arithmetic schedule and result construction were otherwise unchanged.

Criterion measurements used exact-rational upper-triangular by lower-triangular products:

| Sentinel | Existing cached zero probes | Retained-mask experiment | Effect |
| --- | ---: | ---: | ---: |
| `sentinel/matrix3/sparse_mask_product` | about 2.862 us | about 2.970 us | 3.8% slower |
| `sentinel/matrix4/sparse_mask_product` | about 4.667 us | about 4.735 us | 1.5% slower |

Dense borrowed multiplication also showed no statistically significant improvement:
the 3x3 sample moved from about 4.940 us to 4.785 us with a confidence interval spanning
no change (`p = 0.55`), while 4x4 moved from about 8.192 us to 8.153 us within noise.
The production experiment was therefore removed completely. The focused benchmark rows
remain because they directly guard the Gustavson-style sparse scheduling surface.

## Retained and cold exact complex multiplication

Complex multiplication now has one canonical component scheduler across all
owned and borrowed operators and integer powers. Exact rationals with retained
reuse evidence use Gauss's three-product identity, exposing stable sums and
products to Hyperreal's arithmetic caches. Isolated values instead enter one
paired scalar reducer that converts all four exact rational components once and
returns both canonical results. Wider or symbolic inputs retain the general
exact product-sum fallback.

The cold reducer recognizes word-sized dyadic and 2/5-smooth decimal
denominators without entering a general GCD. This is exact fraction reduction,
not decimal approximation. General denominators and overflowing word products
still fall through to the arbitrary-precision reducer.

| Workload | Exact dyadic input | Explicit exact rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| retained owned multiply | 157.85 ns | 162.59 ns | 247.72 ns | 10.11 us |
| retained borrowed multiply | 138.77 ns | 140.11 ns | 235.87 ns | 10.11 us |
| cold varying multiply | 222.77 ns | 280.76 ns | 286.27 ns | 10.24 us |
| integer power five | 679.67 ns | 788.02 ns | 1.2294 us | 45.329 us |

The retained trace records `mul-components-three-product-exact-rational`.
Fresh varying inputs record `mul-components-fused-cold-exact-rational` followed
by the scalar-owned `paired-word-sized` reducer. The cold Criterion group uses
`iter_batched`, so input construction and decimal parsing are excluded from the
measured multiplication interval for every engine.

## Common-scale exact complex division

Owned, borrowed, and checked complex division now share one component helper.
When all four components are exact rationals, Hyperreal forms the conjugate
product and squared norm at common integer scales, then cross-cancels those
scales into the two final fractions. Dyadic inputs align exponents directly;
word-sized general denominators use LCM scaling with identity-GCD elision.
Overflow and wider arbitrary-precision rationals retain the exact general
fallback, while symbolic inputs retain the previous norm/inverse/product-sum
schedule. Exact zero norms still return `DivideByZero`; checked symbolic norms
still reject `UnknownZero`.

| Workload | Exact dyadic input | Explicit exact rational | Numerica 128 | Symbolica |
| --- | ---: | ---: | ---: | ---: |
| reciprocal | 214.64 ns | 239.19 ns | 276.47 ns | 10.88 us |
| reciprocal checked | 218.43 ns | 248.39 ns | 275.94 ns | 10.89 us |
| complex division | 373.81 ns | 474.95 ns | 615.42 ns | 22.03 us |
| complex division checked | 375.42 ns | 470.50 ns | 632.26 ns | 22.41 us |
| borrowed complex division | 349.79 ns | 457.13 ns | 503.22 ns | 21.84 us |

The exact-rational object trace records
`div-components-fused-exact-rational`; the scalar trace distinguishes
`paired-dyadic-word-sized`, `paired-general-word-sized`, and the
arbitrary-precision fallback.

## Single retained shared-scale fact packet

`SharedScaleVec` now stores one `VectorSharedScaleFacts` packet instead of
retaining the same `RealExactSetFacts` summary both directly and inside that
packet. On the 64-bit validation target, `SharedScaleVec<3>` shrank from 384 to
288 bytes; the eliminated scalar-owned summary is 96 bytes. A layout regression
test reconstructs the former duplicated shape and requires the consolidated
carrier to save at least one complete exact-set summary.

The historical fresh-construction sentinel lists the duplicated baseline at
228.10 ns and the consolidated carrier at 221.13 ns, alongside a reported 2.78%
mean improvement and Criterion's 95% change interval of -4.71% to -0.60%. The
listed endpoints imply a 3.06% decrease; the 2.78% statistic cannot be reconstructed
from those endpoints alone. Both records are retained pending their original
sample/estimator provenance. The experiment retained the scalar fact scan and
scheduling behavior. Hyperlattice also reexports
Hyperreal's canonical `RealExactSetFacts` directly rather than maintaining a
second compatibility type name.

Immediate `Matrix3Facts` and `Matrix4Facts` packets now likewise keep the
exact-set summary only inside their public structural packet. Their stack
layouts fell from 224 to 128 bytes and from 240 to 144 bytes, respectively.
The public `Matrix3::exact_facts` and `Matrix4::exact_facts` queries return that
retained nested summary directly. A layout test limits private scheduling state
to 32 bytes beyond the public packet, preventing another 96-byte exact-set copy.

The 40-sample matrix4 exact-fact query measured 2.4440 us before and 2.4517 us
after consolidation; Criterion detected no change (95% interval -0.23% to
+1.69%). A longer alternating affine point-batch check likewise detected no
change (95% interval -2.00% to +1.47%) after an initial noisy short run was
rejected and repeated.

## Trace evidence

The stored `dispatch_trace.md` records a diagnostic build in which dense
exact-rational public determinant workloads enter
`matrix4-factors-dense-exact-known-rational` and
`determinant4-from-factors-known-rational`, while sparse rational determinant rows
retain `matrix4-factors` and zero pruning. Dense and sparse multiplication, inverse,
affine, diagonal, batch, and transform paths remain separately observable.
Tracing changes the build, so use the default build for timing. Each recording
resets counters and can reuse scalar caches warmed by earlier diagnostic passes.
Matrix profiles use a separate pass. Each `real` column sums events across all
paths for that operation and divides by the caller's declared call count.
For example, four checked 3×3 right divisions on the fixed divisor record 36
`mul` events and 40 `dot_product` events, or nine and ten per call. A fused
dot product need not emit individual multiplication events. A zero cell says
only that the operation label was absent or its displayed ratio rounded to zero.
The driver does not enforce the denominator. Re-run the trace to check a new
build or fixture.

`api_dispatch_trace.md` complements the Criterion-integrated matrix report with
single-run workloads for the public algebra2, point, projective, and AABB families.
The [driver](benches/api_dispatch_trace.rs) checks exact rational results,
integer exports, selected structural facts and path counts before writing the
report. It checks all paths in the planar helper, point and projective layers
of their respective workloads, plus three retained rational differences.
AABB has no separate event, so the driver checks scalar constructors and both
corners of each box. It cannot distinguish uninstrumented operations that
produce identical values and counts.

The snapshot includes fixture construction. The driver checks borrowed
coordinate order and shared-scale metadata while the operands are live.
It drains each trace before constructing and comparing expected scalars.
The correlation categories overlap. Linear Algebra includes the workload
marker, which Dependency Dispatch excludes. The driver always checks all
four workloads. It publishes a complete snapshot only with `--bench`.
The flags `--test`, `--list`, `--help` and the presence of
`HYPERLATTICE_SKIP_BENCHMARK_REPORTS` each suppress publication.
To run the checks from the crate directory, use

```sh
HYPERLATTICE_SKIP_BENCHMARK_REPORTS=1 cargo test --locked --bench api_dispatch_trace --features hyperreal-dispatch-trace
```

## Product status regressions

The [API tests](tests/api_surface_coverage.rs) check empty product packets
and vary the final status of a 65-term packet beyond the prefix mask.
The ordinary suite also passes a boxed 256 KiB packet to a worker
with a requested stack of 128 KiB. Its queries borrow the packet.

On optimized 64-bit builds, the opt-in test varies the last of 2³² terms
and checks each count at 2³². The packet alone occupies 4 GiB on the
tested host. To accommodate possible temporaries during construction,
the builder reserves a stack of two packet sizes plus 4 MiB. The test
joins the builder before querying the packet on the ordinary test thread.
Allow space for the heap, builder stack and the rest of the process.

```sh
cargo test --locked --release --test api_surface_coverage -- --ignored --exact all_zero_terms_beyond_u32_count
```

The symbolic checks in the same suite compare certified enclosures with
open rational intervals of width 10⁻⁸. The intervals for the complex
product, quotients and homogeneous conversion follow from the component
formulas using independent bounds for π, e and √2. Interval containment
can reject wrong values but cannot establish exact equality.

## Representation, coverage, and allocation gates

The [representation suite](tests/real_representations.rs), fuzz callback,
Criterion group and allocation profiler construct the same
[22 positive scalar recipes](../hyperreal/tests/support/representations.rs).
`One` denotes the unit basis with a rational scale of 3/2. `Irrational`
selects the opaque expression sin(1). These labels describe representations.

| Check | Evidence and limits |
| --- | --- |
| Public structural kinds | Exhaustive match over eight kinds before exercising the carriers. Several private recipes share one kind. |
| Private classes with `serde` | Check the tag of each serialized recipe and the complete ordered list of 22 tags in the unknown-variant diagnostic. The latter depends on Serde's message format. Reload in the same process checks kind and scalar consistency. |
| Ordered pairs | All 484 pairs exercise dot products, wedge antisymmetry, complex commutativity and multiplication by the identity matrix. They do not cover arbitrary inversion or projective intersections. |
| Criterion | For each recipe x, clone outside timing and construct a vector, matrix and complex number inside. Check the public kind after registration, including filtered rows. A separate integration test checks the [timed operations](tests/support/representation_products.rs) against x²+5, 6x+1 and (x³−3x)+(3x²−1)i. |
| Fuzz replay with `arbitrary` | Decode 26 rotations and the all-zero input through the [shared callback](tests/support/representation_fuzz.rs). The 22 fixed and four opaque positions yield 676 ordered index pairs. Inputs vary, so a position can represent different values between rotations. |

The [shared scalar check](../hyperreal/tests/support/representation_checks.rs)
uses binary precision floors of −160 in the integration identities and −128
in the fuzz callback. Certified inequality or a proved nonzero difference
fails immediately, even when enclosures overlap. Only when both decisions
are unknown can two available, intersecting rational enclosures pass as
consistent. Overlap leaves equality unresolved. A rational midpoint from a
finer enclosure of π exercises this distinction in both harnesses. These
checks cannot certify fresh-process replay or deterministic bytes.

[scripts/representation_coverage.sh](scripts/representation_coverage.sh)
runs without default features, then with each Hyperreal primitive cache
feature separately, then with all lattice features and both cache switches.
The last configuration includes the Serde and replay checks. These are
four selected builds. The script stops at the first failure and adds no
resource bound.

The [fuzz target](fuzz/README.md) checks the public kinds before scaling.
Bytes select the scale, offset, partner rotation, powers and opaque graph
updates. Replay covers the specified inputs only. A bound on graph updates
cannot bound evaluation work or memory.

`examples/allocation_profile.rs` reports complex multiplication, a vector dot/cross
tuple, Matrix3 determinant, and Matrix4 point transform for 22 labeled recipes.
The allocation profiler checks the expected public structural kind after all
four operations on each shared Hyperreal recipe. Fixture setup and one warm-up
precede each counting window. Counted iterations include result destruction.
One warm-up does not establish steady state. The shell wrapper uses a release,
all-feature build and takes its iteration count from
`HYPERLATTICE_ALLOCATION_ITERATIONS` (unset or empty means 128).

The process-global allocator wrapper counts successful allocations/reallocations
and observed frees. Requested-byte traffic includes each realloc's full new size.
The live balance starts at zero. A free or shrink of pre-existing storage
reduces it by the full amount. The peak includes the initial zero and the end
reading can be negative. Both cover the whole window. Call and traffic columns
are averaged per operation. Earlier runs clamped the live balance at zero on
subtraction. The observations exclude resident pages, allocator overhead and
temporary storage inside a resize. Counters assume totals fit in 64 bits and
workers are quiescent at the window boundaries. The profiler supplies no
independent check of the resulting geometry.

`scripts/coverage.sh` uses Rust's LLVM tools to merge profiles from selected
no-default/all-feature lib and integration tests, then all-feature Cargo test
targets. Example test harnesses need not execute example mains. The report
suppression environment variable is a request to targets that honor it.
Annotated text and HTML default to `target/coverage`. The final table counts
mapped ordinary library lines, retains production items after inline tests
and rejects an empty denominator. Hyperlattice sets no minimum hit percentage. [Source selection and report paths](../../scripts/coverage-lines/README.md)

## Reproduction and validation

Run these commands from `crates/hyperlattice`. They exercise current sources;
reproducing a historical timing comparison additionally requires its recorded
revisions, fixtures, build configuration, hardware and measurement protocol.
Timing and trace commands can rewrite reports; the coverage script replaces its previous
text, HTML and merged profile.

```sh
cargo bench --bench regression_sentinels -- 'sentinel/matrix3/sparse_mask_product'
cargo bench --bench regression_sentinels -- 'sentinel/matrix4/sparse_mask_product'
cargo bench --bench regression_sentinels -- 'sentinel/matrix4/determinant_fractional'
cargo bench --bench regression_sentinels -- 'sentinel/matrix4/exact_facts'
cargo bench --bench regression_sentinels -- 'sentinel/vector/shared_scale_owned_common_denominator'
cargo bench --bench mathbench -- scalar_large_integer_exp
cargo bench --bench mathbench -- real_representations
cargo bench --bench mathbench --features hyperreal-dispatch-trace -- --write-dispatch-trace-md
cargo bench --bench api_dispatch_trace --features hyperreal-dispatch-trace
scripts/representation_coverage.sh
scripts/allocation_profile.sh
scripts/coverage.sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run hyperreal_representations --fuzz-dir fuzz -- -max_total_time=30
cargo fmt --all -- --check
cargo test --locked
cargo check --benches --locked
cargo clippy --all-targets --locked -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --locked
```
