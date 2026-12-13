# HyperBREP Performance Contract

R24's planar-image receipt consumer is qualified in the [Hypercurve owner record](../hypercurve/PERFORMANCE.md#r24-per-output-parallel-fidelity-2026-11-04).
It exercises restriction, reversal and native persistence of the retained
planar source; it makes no new spatial error-bound or solid-fidelity claim.

## R21 stationary straight sweep images (2026-11-04)

Baseline `8b6749ec24a3d388a6f2628e41d7e8b43146a08f` rejects `t²` and the
shifted cubic even though their fixed-frame images are ordinary prisms. The
missing acceptance witness reproduced `NonMonotoneSweepPath`; the original
hard fixtures remain in `tests/monotone_sweeps.rs`, with exact positive
expectations for this intentional domain extension. The owning layers are
Hyperlimit for certified policy restriction, Hypersolve for polynomial sign
laws, and BRep geometry/topology for regular charts and full-image admission
(P6/P8/P9/P17–P20/P25–P27/P35–P39).

The existing affine and regular-positive-progress paths run first. The new
certificate requires positive weights, collinear controls, distinct oriented
endpoints and `D = N'W - NW' >= 0` on the complete source domain. Since the
endpoints differ, `D` is nonzero and has finitely many zeros: progress is
strictly increasing on every nonempty interval. Bernstein coefficients give
the cheap proof; otherwise one shared Sturm chain and inward Taylor signs
separate every sign cell, including repeated roots. The explicit predicate
policy is restricted to certified stages; neither a requested nor cached
approximate terminal can certify this law. Backtracking, lateral stationary
paths, constant images, invalid weights and varying-frame stationary paths
remain typed failures. This does not extend general guided sweeps.

New images use regular planar sides and canonical spatial lines. Two shared
rational pcurves retain the authored normalized progress, weights and reversed
traversal through the existing coordinate correspondence. Replay proves the
whole coefficient identity and injective source law; endpoint matching and
serialized flags are insufficient. Selected inverse parameters remain selected.
Planar queries and exact triangulation consume the proven line image without
replacing the stored source chart; triangulation retains every split vertex.
The chordal sampler still evaluates the authored parameter law. No archive
variant, trusted flag, general curve fit or approximate geometric fallback is
introduced. See [migration](../../docs/MIGRATIONS.md).

The shared eight-recipe corpus covers `t/t²/t³`, shifted cubic and quintic,
degree elevation, nonuniform positive weights, oblique/reversed frames, holes,
`2^-80` features, algebraic height, all four Booleans, repeated cuts,
reconstruction, reflection/nonuniform scaling, replay and further operation.
Independent prism expectations, 1,400 affine-coordinate membership checks,
full defining relations and exact triangulation incidence/Euler/volume checks
supplement symmetric-difference emptiness. Cubic and quintic inverse queries
explicitly lack scalar views. Mutating lateral controls or reversing progress
with unchanged endpoints fails publication and leaves the source unchanged.
Four solver groups include 486 independent signed rational-root multisets,
algebraic coefficients, endpoint roots and a `2^-80` negative pocket. A native
child process independently reloads and cuts the archive.

Final unchanged Rust source (hashes retained in the archive) passes:

- `cargo test --offline --locked --release --all-features` for Hyperlimit,
  Hypersolve, BRep and BRep IO: **2,537 passing executions**, zero failures or
  ignores, including one fresh-process child execution. BRep accounts for
  701, IO 123, Hyperlimit 377 and Hypersolve 1,336.
- Without optional features, both monotone and stationary BRep suites pass
  16 parent tests plus the fresh-process child.
- All-target/all-feature Clippy with `-D warnings` on stable Rust 1.98.1 and
  MSRV 1.95.0, and warning-denied all-feature rustdoc for the same four crates.
- Both BRep and Hypersolve standalone fuzz manifests compile with `--locked`;
  this is compilation, not a runtime sanitizer campaign. The BRep lock was
  already stale on the baseline; reconciliation adds its existing direct
  `stacker` dependency and moves 0.1.24 to the manifest-required 0.1.25.
- Actual Node 22.22.2 execution of all **12 zero-import WASM exports**: the
  eight shared BRep recipes and four mechanically exported solver tests.
  Module size 20,799,312 bytes; process maximum RSS 152,832 KiB. Workspace-path
  dependencies and native process spawning are separate qualification limits.
- Workspace formatting, whitespace and repository retention budget checks.

Initial final native/Clippy/docs/cost builds failed the OS disk quota. Removing
reproducible owned build and incremental caches allowed unchanged source to
pass on retry. All failed logs remain. The combined native command warns of
unchanged duplicate example output names; its hashed test executables are
separate, and it does not qualify example execution. Separate Clippy is clean.

The final cost probe compares frozen baseline `8b6749ec24` and the source
hashes above on Rust 1.98.1, shared x86-64 host, one pinned CPU. Three alternating
process pairs each run two warmups, one artifact call and 20 measured calls per
legacy fixture (960 measured calls: 840 successful, 120 expected rejections).
Each successful call constructs, obtains exact volume/classification, encodes,
decodes and validates a fresh model, and re-encodes it while retaining both
models and the JSON receipt. Row-file writing is outside the timer. All six
legacy row files are byte-identical (SHA-256
`d908a8c37383d0e63ee99b9dea6ab91ad39a287a75f93993ad516748c68589bd`);
this deterministic comparison supplements the independent geometric corpus.
These costs measure this construction/replay workload, not every cut recipe.

| Legacy fixture | Median microseconds, baseline → candidate | Requested bytes, baseline → candidate | Allocation calls, baseline → candidate |
| --- | ---: | ---: | ---: |
| affine-lateral | 1,087.2 → 1,063.0 | 1,309,808 → 1,309,808 | 4,016 → 4,016 |
| monotone-lateral | 1,165.0 → 1,130.3 | 1,332,314 → 1,332,314 | 4,417 → 4,417 |
| elevated-straight | 3,120.9 → 3,083.5 | 2,593,026 → 2,593,026 | 13,278 → 13,278 |
| strict-sturm | 1,295.7 → 1,302.7 | 1,504,248 → 1,504,248 | 4,752 → 4,752 |
| monotone-hole | 2,337.9 → 2,324.6 | 2,767,387 → 2,767,387 | 9,957 → 9,957 |
| moving-taper | 1,095.5 → 1,076.5 | 1,310,711 → 1,310,711 | 4,057 → 4,057 |
| cuboid-cut-reunion | 34,619.1 → 34,910.1 | 37,237,017 → 37,238,681 | 234,221 → 234,273 |
| backtracking-rejection | 18.5 → 22.7 | 11,175 → 12,759 | 68 → 86 |

Successful legacy median ratios range 0.9702–1.0084. Six have identical
allocation traffic/calls; the cuboid chain adds 52 calls/1,664 bytes from shared
wire-image collection. Rejection costs about 4.2 microseconds and 18 calls more
because it checks the additional admitted certificate. Legacy logical peaks
and retained bytes agree in every sample; post-drop deltas are zero.

| Newly successful workflow (20 samples each) | Median microseconds | Requested bytes | Peak logical bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: |
| stationary-cubic | 1,437.7 | 1,193,049 | 382,014 | 252,744 |
| stationary-fifth | 1,986.3 | 1,453,573 | 387,774 | 259,012 |
| stationary-hole | 2,702.1 | 2,158,104 | 603,566 | 472,566 |
| stationary-quadratic | 1,159.7 | 966,558 | 315,030 | 251,045 |
| stationary-rational | 1,417.7 | 1,051,613 | 318,742 | 254,756 |

New rows have no speedup ratio to former rejection. Retention includes two
models and encoded evidence; all post-drop deltas are zero. Requested traffic
counts the full new allocation request on `realloc`, separately from logical
live-byte growth. Neither is allocator RSS or a memory limit. Probe executable
size is 29,570,344 → 29,642,032 bytes (+71,688); hashes and section sizes are
retained. Shared-host timings with allocator instrumentation do not establish
a statistical speedup or universal nonregression.

Both exploratory cost phases remain: the first counts positive realloc growth,
and the second corrects request traffic before the final source changes.
Their exact earlier source hashes were not retained, so neither is attributed
to this final candidate. The first observed an adverse roughly 10.5% Sturm
latency increase; the final observed ratio is 1.0054. Preserve both observations
without treating repeated shared-host timing as a statistical admission proof.

Resource audit: under `WorkBudget::ZERO`, a multi-root sign-law proof completes
with zero charged usage. Its Sturm chain, root counts, coefficient arithmetic
and sign-cell subdivision are **not accounted**. The stationary constructor
and inverse query separately exhaust an actually requested root refinement;
the same-model inverse retries successfully with 512 refinements/64 promotions
using 68 refinements and preserving a nonscalar selected inverse. These are
resource-handling observations, not a total-runtime/heap bound or cancellation
qualification. Arbitrary degree, root separation and algebraic coefficient
complexity remain unbounded. Broader guided sweeps, general curved Booleans,
offsets/fillets, release packages, external language bindings, full-workspace
CI, coverage and directed sanitizer/lexicase qualification remain open. No
push or complete algebraic closure claim.

Raw baseline failures, rejected prototypes, source hashes, locks, commands,
all cost phases, native/WASM results and resource receipts are retained in
`docs/evidence/2026-11-04-research-r21` in the
[evidence archive](../../docs/evidence-archive.md). The support matrix and
implementation ledger link this single qualification record.

## 2026-10-23: reflected charts of shared pcurves

An orientation-reversing transform reflected every pcurve about one pivot,
the first coordinate's reversal sum of its owning surface chart, and returned
`UnsupportedTransform` when one pcurve was shared by charts with different
pivots (reproduced at `1a279a3f6f`). The public `Edit::replace_edge_use` and
the native archive admit such a model: a curved sweep whose top-cap use of
the segment `(0,0)→(1,0)` shares the side patch's record, plane pivot 0 and
rational Bézier pivot 1. Reflection now keeps one transported record per
pivot. The first keeps its arena position and later ones are appended, so a
model without conflicting pivots produces the same records as before; the
axial chart path, which already did this, is unchanged. Sharing follows
certified pivot equality; an undecided comparison now yields one more equally
exact record instead of `PredicateUnresolved`.

Same probe, host and protocol as the straight-sweep entry below. Archives of
the reflected cuboid, curved sweep, cylinder (both branches), NURBS and arc
prisms, torus and sphere are byte-identical before and after.

| Reflection (build, transform, volume) | Calls | Requested bytes | Median time |
| --- | --- | --- | --- |
| Cuboid, `x → -x` | 1,518 → 1,512 | 228,394 → 227,442 | 273.2 → 272.3 us |
| Curved sweep, `x → -x` | 1,741 → 1,733 | 479,358 → 477,830 | 452.0 → 445.7 us |
| Cylinder, `x → -x` | 4,255 → 4,249 | 439,502 → 438,550 | 554.1 → 558.9 us |
| Cylinder, `diag(-2, 2, 2)` (axial path, unchanged) | 4,557 → 4,557 | 474,990 → 475,062 | 612.5 → 611.2 us |

The reflected cases save allocations because the pcurve and edge-use vectors
are reserved once instead of growing while fallible results are collected.
The shared-pcurve model is a former failure.

## 2026-10-23: monotone fixed-frame sweep progress

`sweep_curve` and `sweep_curve_region` required the path's plane progress to
be an exact affine function of the parameter. `z = (t + t²)/2` on `[0, 1]`,
which sweeps the same prism as `z = t`, returned `NonMonotoneSweepPath`
(reproduced at `1a279a3f6f`). Construction and the curve-sweep record now
share one certificate: the existing affine identity first, then `N'W - NW' > 0`
on `[0, 1]` from its degree `2d - 1` Bernstein coefficients, then an exact
Sturm count when an interior coefficient is negative. A zero rate anywhere
stays rejected. Affine certificates take the former query path unchanged;
a monotone one locates a point's section by the path's unique plane contact
and classifies a selected contact through Hypercurve's retained-point
classifier. Fixed frames keep the existing volume formula. Moving frames
still require affine progress.

Same probe, host and protocol as the entry below.

| Case | Calls | Requested bytes | Median time |
| --- | --- | --- | --- |
| Affine curved sweep (build, volume, classification) | 1,520 → 1,518 | 391,169 → 390,633 | 358.8 → 356.3 us |
| Affine moving-frame taper | 1,268 → 1,266 | 310,241 → 309,897 | 287.5 → 283.5 us |
| `z = (t + t²)/2`, `x = t²`, classified at an irrational section | typed error after 54 → 1,888 | 11,400 → 412,969 | 16.6 → 398.7 us |
| `z = (t + t³)/2`, `x = t²`, classified at a selected root | typed error after 55 → 3,427 | 12,584 → 588,823 | 23.7 → 604.0 us |
| Sturm-certified dipping cubic (build, volume) | typed error after 60 → 1,739 | 12,744 → 472,953 | 23.9 → 430.8 us |

The affine rows save two allocation calls: construction now uses the
recognizer's division-free identity instead of its own divided copy, which is
removed. The new rows are former failures and have no speedup baseline;
their cost is comparable to the affine sweep. The Sturm fallback is not
charged to `WorkBudget`.

## 2026-10-23: straight sweeps along degree-elevated paths

A straight `sweep_curve` along an affine path written with degree two or
more, such as `z = t` with controls `0, 1/2, 1`, failed construction with
`PlanarCurve(DisconnectedCurvePath)` (reproduced at `1a279a3f6f`). Its side
patches are planar, so the prism recognizer took two opposite sides as caps.
Their curved path-edge pcurves are coordinates in the patch chart, which is
the canonical plane frame scaled by the degree along the path, and were joined
with line edges projected into that frame. A cap pair is now declined unless
each curved boundary pcurve's face chart is the frame: the native plane that
defines it, an identical plane, or a constant-weight tensor patch on the
frame's affine grid. A degree-one path, whose patch chart is the frame, keeps
its prism record; the degree-elevated sweep keeps its curve-sweep record.

Measured with a temporary counting-allocator example (not committed), built
by `cargo build --release -p hyperbrep --example <probe>` with Rust 1.98.1 on
a shared 16-thread Ryzen 7 5800X3D (load average 6.6-11.7). Baseline
`1a279a3f6f` and the candidate tree of this research batch alternated for
three rounds. Each case runs once warm, then once for its allocation calls and
requested bytes, then 15 samples of five iterations; the table gives the
median sample. Allocation counts were identical in every round; times are
noisy evidence only. Archives of the unchanged cases are byte-identical.

| Case (build, volume, one classification) | Calls | Requested bytes | Median time |
| --- | --- | --- | --- |
| `cuboid` | 1,423 → 1,423 | 164,893 → 164,933 | 242.4 → 237.0 us |
| Prism over a NURBS-edged path | 1,738 → 1,738 | 239,657 → 239,697 | 279.3 → 270.9 us |
| Prism over a half disk (arc edge) | 929 → 929 | 123,685 → 123,725 | 143.1 → 140.5 us |
| Straight sweep, degree-one path | 4,549 → 4,561 | 695,885 → 697,301 | 871.3 → 849.3 us |
| Straight sweep, degree-two path | typed error after 3,089 → 5,590 | 552,584 → 881,221 | 663.2 → 1,149.4 us |

The prism rows add no allocation call; their 40 extra bytes are consistent
with the 8-byte progress field that the monotone-sweep entry adds to each
curve-sweep record slot. The degree-one sweep's 12 extra calls are the exact
affine-grid comparison of its two planar side patches. The probe executable
grows by 38,720 bytes (+0.17%) for all of this batch's changes together.

## 2026-10-18: upstream equality integration

Three alternating pairs of each complete six-group native, nine-group spline and seven-group measurement consumer preserve every outcome, assertion and iteration count (22 groups; 18 processes). Observed time ratios range 0.773215–1.036326, with median 0.986173; 0 exceed the 10% review marker and 0 increase allocation requests. All slower and adverse rows remain. This is a finite downstream comparison on a shared host, not a rerun of the preceding 192-case catalogue, a general speedup, statistical significance or an internal resource bound.

The [integration record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-equality-upstream-integration/README.md)
and [complete observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-equality-upstream-integration/costs.md)
retain every row, allocation request, RSS observation and executable/WASM size.
BRep/IO production source is unchanged; the comparison measures the updated
scalar/Point2 dependency path. Historical adverse costs remain open, including
upstream direct Rational comparison. No release or pre-push completion claim.

## 2026-10-18: exact prism admission with optional measurements

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-measurement-admission/README.md)
qualifies native rational prisms, cold replay and STEP continuation without a
represented area/volume integral. Existing represented measurements remain;
unavailable queries return their typed error.

All 192 original receipts and iterations remain across 22 corpora and 72 processes. 38 cases in seven affected corpora have three alternating pairs; 154 cases in fifteen corpora have one pair as preservation probes. Across all rows the median observed ratio is 0.999352, range 0.818567–1.236156; One row exceeds the 10% review marker; 10 rows increase allocation requests. The six preceding native and nine preceding spline groups have separate three-pair comparisons. Seven new complete groups have absolute costs from three processes, with no ratio against former failures. Every unfavorable observation remains. Shared-host observations and single pairs establish no general speedup or controlled-host timing admission. A fixed three-pair full-arc follow-up retains all twelve receipts; structural-fact replay then has ratio 0.983872, with the original 1.236156 single-pair observation retained separately. Neither campaign establishes a causal or significance claim.

The [complete costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-measurement-admission/costs.md) and
[resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-measurement-admission/resource-review.md)
retain all adverse rows, allocator requests, process RSS and binary sizes. Earlier
cost regressions remain open. This feature establishes no new resource bound
or release/pre-push qualification.

## 2026-10-18: exact spline exchange feature admission

The [qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-spline-exchange/README.md) completes exact profile interchange
and continued modeling. All 192 original receipts remain across 22 full corpora and 132 fresh processes. Median case ratio 0.996668; range 0.853556–1.162079. 1 timing rows exceed the 10% review marker; 45 rows increase allocation requests. The preceding six native workflow groups have three further alternating paired processes. Nine new full acceptance groups have separate absolute observations from three fresh processes; former unsupported work is never a speedup baseline. All raw unfavorable observations remain. The 192-case median ratio is 0.996668, with range 0.853556–1.162079. The one row above the 10% review marker is faceted/step/units_2000: 4.458330 to 5.180932 ms (+16.21%), with identical allocation counts and requested bytes. Its original baseline samples include both 4.42–4.46 ms and 5.23 ms. Three additional alternating pairs of the complete seven-case faceted harness retain all original fixtures, iterations, receipts and allocation records; units_2000 is then 5.211703 to 5.226788 ms (ratio 1.002895). This follow-up does not reproduce the original gap and does not erase it or establish a controlled-host performance claim. All six preceding native/control groups retain their outcomes and assertions. Eight-profile and planar-replay allocations are unchanged (timing ratios 0.998414 and 0.996350). Cut/restoration rises from 6.045088 to 6.374779 ms (+5.45%), with 1,054 more allocation calls (+5.19%) and 62,386 more requested bytes (+2.39%). Thin/touching components have ratio 1.005446, +0.413% calls and −1.021% bytes. The unequal-hole expected rejection rises from 2.371594 to 2.788615 ms (+17.58%), with 1,354 more calls (+17.05%) and 153,676 more bytes (+14.75%). Self-intersection rejection has ratio 1.015412 and unchanged allocations. The added native enclosure path explains additional work by source inspection; this is not a profiler attribution. The expensive rejection is retained explicitly as an expected typed control, not counted as a successful solid workflow or hidden in the 192-case aggregate. Across the original 192 cases, 45 rows increase allocation requests; the largest relative increases are similarity/profile_families at +0.118344% calls and +0.083462% requested bytes. The separate native-group increases above are larger and remain open costs. The unchanged arc executable is byte-identical; the other 21 harnesses grow by 1,232–67,216 bytes. The same 138-group WASM harness grows 54,518 bytes (0.258%). Observed maximum process RSS in the main campaign is 43,656 KiB baseline and 42,336 KiB candidate; these are not retained-heap bounds. The new nine-group consumer peaks at 18,656–19,604 KiB. Its eight-profile exchange/cut group costs 230.643 ms and the ten independently authored variant/unit workflows together cost 99.705 ms per full group. All nine absolute groups and every raw sample remain in the report; there is no ratio to a former unsupported result. These are shared-host local observations. No performance-only optimization, significant speedup, retained-heap bound or distribution-size improvement is claimed; historical cost obligations remain open.

The [full report](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-spline-exchange/costs.md), [new absolute costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-spline-exchange/new-cost-summary.json),
[prior native comparisons](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-spline-exchange/prior-native-cost-summary.json) and
[resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-spline-exchange/resource-review.md) retain every observation.
This feature does not close historical resource, delivery or project gates.

## 2026-10-18: native boundary image feature admission

The [complete qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-native-boundary-images/README.md) extends retained-profile
construction and continued modeling. This is a capability extension, with
previous successful routes and all deterministic receipts preserved.

All 192 original case receipts are preserved across 22 full corpora and 132 fresh processes (three alternating CPU-pinned pairs). Median case ratio 1.003374; range 0.803214–1.139206. 1 rows exceed the 10% review marker; 12 rows increase allocation requests. Every adverse row, raw process sample, allocation and executable/WASM size is retained and reviewed. Six new complete native regression groups have separate absolute costs from three fresh processes, with four completion groups distinguished from two expected-rejection controls. No faster-error comparison or speedup claim. The one above-marker row measures 5.22210 to 5.94905 ns, a 0.72695 ns difference on a nanosecond-scale structural-fact replay. It remains an unfavorable observation; these shared-host trials do not establish a significant speed change or its cause. The largest allocation-request increase is 1,149.000 calls (0.044397%) and 72,800.000 requested bytes (0.035288%) in similarity/primitive_matrix. Native harness size deltas range from -23,816 to +20,752 bytes; the unchanged 138-group WASM harness changes by -41,188 bytes. These small observed costs are retained for the expanded exact native workflow. No performance-only optimization, significant speedup, retained-heap bound or distribution-size improvement is claimed; historical cost obligations remain open.

The [full report](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-native-boundary-images/costs.md),
[new absolute costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-native-boundary-images/new-cost-summary.json) and
[resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-native-boundary-images/resource-review.md) retain every observation.
Allocation requests and process RSS are not retained-heap bounds; harness sizes
are not distribution sizes. Historical regressions remain tied to their source
and are not erased by this campaign. All project completion gates remain open.

## 2026-10-17: exact prism admission proof scheduling

Kept after the [complete qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-prism-admission-cost/README.md).
The necessary shared internal-edge condition precedes a wall support query.
Native plane grouping shares the full intersection relation proof and omits
unused transverse intersection-line construction. Exact topology, strict
certainty, supported composition, deterministic output and failure semantics
remain unchanged.

The matched campaign preserves all 192 original case receipts across 22 full corpora in 132 fresh processes (three alternating CPU-pinned pairs per corpus). Median case ratio 0.995179; range 0.625531–1.059740. No case-median ratio exceeds 1.10. NURBS boundary extrusion measures 1.207123 to 0.844273 ms (0.699410x); butt-region ratios are 0.896605 and 0.883451. There are 4 rows with increased allocation requests; all raw/adverse rows, process CPU/wall/RSS and executable/WASM sizes remain. The largest allocation-request increase is 1,363 calls (0.052635%) and 85,128 requested bytes (0.041245%) in the primitive-matrix workflow. Native harness size changes range from -1,104 to +5,712 bytes; the same 138-group WASM harness is 7,958 bytes smaller. The resource review retains these tradeoffs without claiming a heap bound. The two preliminary full-harness pilots and pre-edit historical reproduction stay separate. Retain the measured reduction in redundant proof work against the complete current domain; shared-host samples establish neither broad speedup significance nor a retained-heap/distribution-size bound. Earlier cost observations remain open.

[All cost observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-prism-admission-cost/costs.md) retain every case and raw sample.
All 211 preceding final native/STEP artifacts agree byte-for-byte. Broader
geometry, resource, coverage, delivery and historical cost obligations remain
open; all 28 work packages remain open or in progress.

## 2026-10-17: partial-depth axial shells and continued modeling

Kept for exact capability and downstream consumption. [Admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/README.md)
retains the four original blocked result cases, their complete continuations,
and the original shear and periodic failures. Native extrusion carriers and
some native/STEP artifacts intentionally migrate; this is not performance-only
work.

All 184 preceding cases across 21 full benchmark corpora retain original inputs, iterations, assertions and materialization; 6 changed receipts are explicit representation migrations, with deterministic per-revision output and separate semantic acceptance. Eight new complete workflows have absolute cost only. Three alternating pairs per old corpus and three new-corpus processes total 129 fresh processes. Median case ratio 1.000016, range 0.782783–1.753610; 3 rows exceed the 10% review marker and 85 have increased allocation requests. All raw/adverse observations, CPU/wall/RSS, requested allocation bytes and executable sizes remain. Exact capability and continued consumption justify retention as a feature, not an optimization or all-cohort performance admission. Shared-host timings do not establish significance; allocation requests do not bound live heap and harness sizes are not distribution sizes. The NURBS-boundary path-extrusion probe regresses from 0.690851 to 1.211483 ms (1.753610x), with all three candidate samples slower than all three baselines; butt-region exchange regresses by 13.3% and 15.3%. These adverse results require follow-up isolation, not dismissal as timer noise. New complete workflows take about 2.1-3.1 seconds and request about 0.75-1.13 GB cumulatively; eight-row process peak RSS is 23,572-24,036 KiB.

[All adverse rows and new absolute costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/costs.md) retain the full
workloads and all raw samples. [Artifact and receipt review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/migration-review.md)
separates deterministic representation changes from semantic preservation.
Source qualification, resource, package and historical performance obligations
remain open. All 28 work packages remain open/in progress.

## 2026-10-17: axial intersection and cold continuation prerequisites

Kept for exact capability and downstream consumption. [Admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-partial-prism/README.md)
retains all original failed cases, the reversed-bore regression and the circular
parameter-map failure. Genuine partial-depth shells remain unsupported.

The matched campaign retains all 180 preceding case receipts across twenty full corpora in three alternating pairs; four new complete workflow rows have absolute costs in three further processes (123 processes total). Median case ratio 1.001813, range 0.801846–1.053511; 0 rows exceed the 10% review marker and 25 have increased allocation requests. All adverse rows, raw logs, process CPU/wall/RSS, allocator requests and executable sizes remain published. The new exact domain and continued consumption justify feature retention; this is not an optimization or an all-cohort performance-gate claim. Shared-host timing, requested allocation bytes and harness sizes do not establish speedup significance, retained-heap bounds or distribution size.

[All adverse rows and new absolute costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-partial-prism/costs.md) include the complete
four-workflow native/STEP consumer, with one warmup and three measured iterations
per process. Existing source qualification, resource, package and historical
performance obligations remain open. All 28 work packages remain open/in progress.

## 2026-10-16: retain positive builder admission proofs

Kept after the [source-bound qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-builder-certificates/README.md).
The builder reuses successful strict admission proofs, retries missing families,
and preserves complete validated-transfer semantics. No validation, output
materialization, policy, representation or artifact migration is changed.

All 167 original cases across 17 corpora preserve their exact receipts in three
alternating CPU-0 pairs (102 processes). Four fresh/reused circular-import cases
have candidate/baseline time ratios 0.721784–0.778750 and fewer allocator
requests. This local result is not a whole-kernel or controlled-host speedup.
The sole row above the 10% review marker is the unchanged arc executable's
structural replay, 5.85585 to 6.48705 ns (1.107790). Both executable hashes are
identical; retain the observation without attributing it to this BREP change
or claiming an all-row timing pass. Other slower rows remain in the complete
report, including analytic export ratios up to 1.051813.

Eleven rows request eight additional bytes per operation (sixteen for the two
two-body cases), with no additional allocation calls. Across all corpora,
median process peak-RSS deltas range from -480 to +372 KiB. Native harness size
deltas range from -424 to +17,920 bytes; the 83-group WASM probe grows 12,198
bytes. These costs are accepted for the measured reduction in repeated proof
work. Allocator requests and process RSS do not establish retained-heap bounds;
harness sizes are not distribution sizes. Earlier campaigns and unresolved
regressions remain historical evidence, not waived or arithmetically combined
with these ratios. All 28 work-package gates remain open or in progress.

## 2026-10-15: direct circular STEP composition and scalar certificates

The [source-bound evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-circles/README.md)
qualifies exact direct circle/cylinder import through native splitting, archive
replay, reflection, disconnected Boolean composition and empty continuation.
Hyperreal owns the added quarter-turn/reconstructed-angle proof; topology uses
ordinary native validation. This is a completeness extension, not an optimization.

The initial three alternating CPU-0 pairs preserve all receipts but exceed the
10% gate in 53 of 64 native rows, with median/max ratios 1.256921/1.340681.
Raw processes show a common timing shift in both binaries. One predefined
complete replication has median/max 0.992343/1.036984; pooling all six pairs
has 0.997557/1.053811. No observation is dropped and no cause or significance is
inferred. The default-feature native corpus omits the same two optional
tessellation rows on both sides.

The complete 12-row default arc corpus retains 256-arc inputs and unchanged
iteration counts. Initial/repeat/pooled median ratios are
0.997553/1.011208/0.998373. The pooled cached 256-arc query costs 39.2 to
43.25 ns (**1.103316**), exceeding the default budget. The repeat's cold row
also exceeds the budget (1.104945); its pooled ratio is 0.991284. Keep these
failures explicit. Retain the new exact domain as a feature baseline under the
contract's semantic exception; controlled-host and all-cohort timing admission
remain open, including the older archive and closed-edge observations.

All five closed-edge rows retain their exact measures, source/topology facts,
complete JSON bytes and allocator requests across six pairs. Their pooled
median/max ratios are 0.984569/1.046618. Native/arc/closed-edge executables grow
5,424/18,016/5,408 bytes. Process peak RSS spans 21,680–22,168 / 21,524–21,968 KiB
for native baseline/candidate, 29,256–29,976 / 29,448–29,796 for arc, and
9,592–9,912 / 9,516–9,844 for closed edges. RSS is separate from Rust allocation
requests and is not an internal retention bound.

The broader scalar fallback is rejected with its source and raw evidence:
frustum replay cost 1.384127 times baseline and retained arc-witness replay
1.653519. The narrower shared recognizer preserves all 64/12/5 native receipts,
all 6/7 existing advanced/faceted receipts, and the focused 134/124 scalar probes.
New circular import costs and full materialization boundaries are documented in
[HyperBRep IO](../hyperbrep-io/PERFORMANCE.md#direct-analytic-circles-and-cylinders--2026-10-15).
All work-package, complete resource, release, formal and coverage gates remain open.

## 2026-10-15: native closed circles and ellipses

Kept for exact closed-edge and full-circle contour completeness. The
[evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-closed-edges/README.md) starts from
`d60bd1cf4`, after the upstream acceptance integration and BodySet migration.
All 64 existing default-feature BREP receipts match in three alternating CPU-0
pairs. The median of case median time ratios is **1.020399**, with range
**0.993175–1.041137**. The largest row is linear tensor/plane iso-curve
intersection, 10.633 to 11.070 microseconds. These are observed costs, not a
speedup claim. Both binaries omit the same two optional tessellation rows.

The complete 12-row default arc harness also retains its existing observations,
including 256-arc inputs and ten large-case iterations. Its median ratio is
1.003615; the largest is **1.118080** for structural-fact replay, 6.462 to
7.225 nanoseconds. This exceeds the default 10% cohort budget and is retained
explicitly, not discarded as a timer outlier. The semantic retention reason is
native full-circle composition through the existing exact region carrier;
this is not an optimization or an all-cohort timing-gate pass. The final
candidate is the new feature baseline; its predecessor and all samples remain
available. Controlled-host performance qualification remains open, including
the earlier independent archive-admission issue. No statistical significance
or cause for the subnanosecond replay difference is inferred.

The new `closed_edges` benchmark measures 100 completed operations per row in
each of three fresh processes. Input/expected-result preparation is outside
timing; exact measures, classification, output counts, JSON materialization
and complete archive equality are inside. Split operations reuse their input
models. These are absolute costs because the old closed-edge constructor failed.

| Completed operation | Median | Rust allocation calls | Requested bytes | Archive bytes |
| --- | ---: | ---: | ---: | ---: |
| Construct | 287.738 µs | 757.01 | 133,250.76 | 12,287 |
| Replay | 452.817 µs | 1,064 | 166,429 | 12,287 |
| Split circular edge | 175.748 µs | 397 | 106,426 | 14,328 |
| Split seam edge | 174.660 µs | 401 | 108,074 | 14,211 |
| Replay reversed/shifted chart | 503.273 µs | 1,718 | 218,925 | 12,453 |

Calls and bytes are per-completion averages of allocation/reallocation requests,
not retained heap; fractional values include one-time work within the loop.
Archive sizes, fingerprints and allocation totals match all three processes.
The BREP executable grows 1,136 bytes to 24,890,392; the arc executable shrinks
128 bytes to 16,714,312. The new benchmark executable is 22,534,448 bytes.
BREP process peak RSS ranges from 21,756–21,980 KiB before and 21,672–22,040
after; the new benchmark uses 9,564–9,920 KiB. These do not establish memory
bounds or significant savings. Existing cost rows do not isolate the added
finite-cylinder face bound. Cold/warm correctness is tested, but no separate
cold allocation/timing study or new general resource contract is claimed.

A provisional whole-model bound fallback passed the same receipts and focused
tests. It was replaced by the more local finite-cylinder face-bound proof;
its source, controls and all measurements are preserved separately and excluded
from final-source statistics. New source geometry, policies, harness resolutions
and iteration counts were not weakened to obtain completion.

## 2026-10-15: shared archive structure admission

Kept as partial WP13 resource-contract work. The
[qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-archive-structure/README.md) compares
against `155f15e4f` in three alternating process pairs pinned to CPU 0.
All 66 native receipts match. The median of case median timing ratios is
0.995768; the largest is 1.073196, within the default 10% budget. Three further
pairs preserve eight spline replay receipts with ratios 0.999766–1.014925.
This comparison does not close the prior archive-input-admission timing issue.

The allocation-instrumented cuboid decode/encode case changes from 379.930 to
380.386 microseconds (1.001200 ratio). Its 695 allocation calls and 216,464
requested allocator bytes per iteration are unchanged. The three existing
syntax rejections remain allocation-free and within the timing budget.
Four new structural rejections, each measured for 10,000 iterations per process,
have these medians and Rust allocator requests per iteration:

| Rejected allowance | Median | Allocation calls | Requested bytes |
| --- | ---: | ---: | ---: |
| Records (100 observed, 99 allowed) | 180.694 µs | 7 | 214 |
| Degree (300 observed, 256 allowed) | 1.082 µs | 4 | 126 |
| Geometry elements (128 observed, 64 allowed) | 9.104 µs | 5 | 166 |
| Topology references (128 observed, 64 allowed) | 8.556 µs | 4 | 126 |

Fixtures differ; the rows are not a relative cost comparison of the resources.
Error construction and metadata parsing can allocate. Counts include Rust
allocation/reallocation requests, not foreign allocations, retained heap or
native stack. The kernel executable grows 224,768 bytes to 24,997,880;
median native process peak RSS is 21,796 versus 22,008 KiB. No significance
or universal resource bound is inferred.

An initial implementation retained separate version and metadata passes.
Its four established allocation-instrumented cohorts exceeded the 10% gate;
cuboid decode/encode had ratio 1.529619. That prototype was superseded by shared
version/metadata admission on the successful path. Every initial observation
and the source difference remain in the evidence bundle; none contributes to
the final-source cost statistics. Numeric reconstruction and iterative WASM-safe
decoding remain open. This is a resource-contract extension, not a speedup claim.

## 2026-10-15: explicit archive input admission

Kept as a WP13 resource-contract extension with an architectural cost
exception. **Pooled native timing qualification remains unresolved.** The
[qualification and decision](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-archive-admission/README.md)
retain every sample and explain why an iterative pre-deserialization guard is
required. No optimization or full regression-budget pass is claimed.

Against `11078836b`, six alternating pinned pairs preserve all 66 native
receipts. First-three-pair median/largest pooled case ratios are
1.001281/1.265185; repeat-three-pair ratios are 1.003303/1.127975. Combining all
six yields 1.243534/1.340618, exceeding the default 10% gate. A diagnostic median
of each case's six within-pair ratios yields 1.003536/1.050614; it does not
replace the failed pooled gate. Pairs 3 and 5 show roughly 26% harness-wide
median differences, whose cause has not been established. Controlled-host
requalification and investigation of stable failures remain required before
release performance admission.

Three additional paired runs preserve eight existing spline replay receipts.
The seven replay/encode cohorts grow 2.04–4.01%; the short prepared injectivity
query has equal 86 ns medians. The kernel executable grows 1,872 bytes to
24,773,112. Median process peak RSS across all six native trials is 22,046 KiB
for baseline and 21,748 KiB for candidate. No significance or general memory
bound is inferred.

The new `archive_limits` bench records 256 native cuboid decode/encode
iterations and 100,000 iterations per rejection cohort in each of three
processes. Native decode/encode has median 470.637 µs, 695 Rust allocator calls
and 216,464 requested bytes per iteration. Byte, depth and token rejection
medians are 25, 117 and 213 ns; all have zero Rust allocation calls and requested
bytes. Instrumentation counts Rust allocation/reallocation requests, not foreign
allocations or retained/peak storage. Sources are prepared outside timing.
Input syntax limits do not bound scalar reconstruction or geometric replay.
The new guarded executable is retained as the next feature baseline while the
frozen unguarded baseline and failed pooled timing evidence remain available.

## 2026-10-15: trimmed spline replay and complete-image injectivity

Kept for exact native/selected spline trim replay. The
[qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-spline-replay/README.md) compares against
`7091576d8` in three alternating process pairs pinned to CPU 0. All 66 native
receipts retain case order, iterations, units and checksums. The median of
per-case median timing ratios is 0.989699; the largest is 1.073174 for
`analytic_kernel/homothetic_loft_build_measure_classify`
(1,116,308 to 1,197,993 ns), within the 10% cohort budget. Executable size
increases 10,704 bytes to 24,771,240. Median process peak RSS is 21,764 KiB for
the baseline and 21,712 KiB for the candidate. These descriptive samples do
not establish a speedup or significant memory difference.

The `spline_replay_cost` harness measures 100 iterations in each of three
processes. Authoring and initial root isolation are outside timing. Each replay
parses JSON, reconstructs proofs, checks topology/selected-coordinate counts,
and encodes byte-identical JSON. Selected cases contain one native cut and two
algebraic cuts.

| Cohort | Median per iteration | Archive bytes |
| --- | ---: | ---: |
| Full rational Bezier sheet | 379.494 µs | 9,206 |
| Native rational Bezier trim | 884.277 µs | 10,892 |
| Selected rational Bezier trims | 1.160422 ms | 14,141 |
| Selected rational quadratic trims | 1.133407 ms | 14,175 |
| Selected single-span NURBS trims | 1.426204 ms | 15,428 |
| Selected multi-span NURBS trims | 1.616475 ms | 17,047 |
| Eight multi-span replay/encode cycles | 12.824790 ms | 17,047 input |
| Prepared two-span injectivity query | 72 ns | — |

Each selected archive retains one root and one pcurve source; rational Bezier
variants have three chart images and NURBS variants two. Eight-cycle timing is
a fixed composition case, not an asymptotic bound. The prepared query is a
short sample with existing span caches warm; it is not a cold/warm comparison.
No per-query allocation count, statistical significance, external-kernel
comparison or general growth bound is claimed.

## 2026-10-15: independent selected solid proofs

Kept for exact selected-solid replay and composition. The
[qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-solids/README.md) compares
against `340d51bce` in three alternating process pairs pinned to CPU 0.
All 66 native receipts preserve case order, iteration count, unit and checksum.
The median of per-case median timing ratios is 1.011113; the largest is 1.093023
for `rational_bilinear_tensor_plane_complete_containment` (903 to 987 ns).
Executable size increases 29,640 bytes to 24,760,536. Median process peak RSS
is 21,668 KiB for the baseline and 21,424 KiB for the candidate. These descriptive
samples establish neither a speedup nor a significant memory difference.

`selected_solids` measures independent JSON parsing/proof reconstruction,
exact volume and two point classifications. Sources and selected roots are
constructed outside timing. Three processes run 100 iterations per cohort:

| Cohort | Median per iteration |
| --- | ---: |
| Native cuboid replay and queries | 868.034 µs |
| Cuboid with one selected edge split | 1.091859 ms |
| Cuboid with all twelve edges split | 2.705168 ms |
| Cylinder with all four axial edges split | 2.127920 ms |
| All-edge cuboid reload, split, reload and queries | 6.093168 ms |
| Eight complete all-edge cuboid reload/encode/query cycles | 24.682930 ms |

The native, one-edge, all-edge and cylinder archives are respectively 33,834,
36,397, 47,138 and 46,999 bytes. Each selected archive retains one root and one
chart image; pcurve source counts are 2, 12 and 8. Repeated replay preserves
archive bytes and topology counts. These fixed composition cases are not
allocation counts or bounds on arbitrary operation chains.

The receipt checker rejected an initial runner mistake that selected the
integration-test executable sharing the benchmark's name. The corrected runner
selects Cargo artifacts by target kind. Initial feature metadata also counted
all parameter records under a `roots` label; the final harness reports roots
and chart images separately and its three processes were rerun. Both setup
records are retained in the qualification bundle. No invalid process contributes
to the reported native comparison or final feature medians.

## 2026-10-15: selected archive replay

[Evidence and commands](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-archive/README.md)
cover format 9 graph persistence and independent sheet validation. Three
alternating pinned process pairs preserve all 66 native benchmark receipts
against `3426a3a43`. The median of case median timing ratios is **1.00163**;
the largest sampled ratio is **1.03629**. The benchmark executable grows
**205,040 bytes**; median process peak RSS changes from **21,636 to 22,020 KiB**.
This is a correctness/completeness extension, not a claimed optimization.
Format 9 intentionally changes archive bytes; its own round trips are checked
for byte stability. Existing geometric benchmark outputs retain their checksums.

The new `selected_archive` benchmark constructs sources outside timing and
checks exact area, selected-coordinate retention and topology counts during
replay. Medians across three processes, each with 100 iterations:

| Operation | Median per iteration | Archive bytes |
| --- | ---: | ---: |
| Native sheet encode | 27.472 µs | 8,163 |
| Native sheet parse, validate and area | 109.994 µs | 8,163 |
| Selected sheet encode | 44.462 µs | 9,681 |
| Selected sheet parse, validate and area | 218.026 µs | 9,681 |
| Selected sheet plus 16 cuts encode | 133.211 µs | 26,923 |
| Selected sheet plus 16 cuts replay and area | 587.420 µs | 26,923 |
| Selected replay, another split and area | 258.493 µs | 9,681 input |

The 5-edge and 21-edge archives both retain one selected root and one authored
pcurve source. This fixed composition fixture checks sharing; it is not an
asymptotic time/memory bound. RSS is not an allocation count. Selected solid
revalidation and bounded hostile-input decoding remain open.


Correctness is exact. Performance determines which certified route reaches the
answer, not what answer is accepted.

## Architecture

- Typed integer IDs provide O(1) arena lookup.
- `Model` retains vertex/edge, edge/use, use/wire, wire/face, face/shell, and
  shell/solid ownership indexes.
- Geometry is immutable and clone-shared through `Arc`.
- Expensive immutable geometry facts use thread-safe once caches.
- Ordinary model queries do not rebuild identifier maps.
- Broad phases may eliminate work only with conservative certified bounds.
- Numerical solvers may propose candidates only; exact replay decides topology.

## Required benchmark cohorts

Every established operation will be measured for:

- small integers and rationals;
- large rationals;
- dyadic values lifted from binary interchange;
- algebraic values;
- lazy/computable values;
- close but unequal values;
- exact degeneracies;
- mixed scalar representations;
- cold and warm caches;
- increasing topology and candidate-pair counts.

Operations include geometry construction/evaluation, model commit, adjacency,
classification, intersections, editing, Booleans, area, volume, and derived
tessellation as those capabilities land.

## Instrumentation

Benchmarks should retain counts for:

- broad-phase candidates and certified rejections;
- exact predicate calls and unresolved outcomes;
- refinement and solver replay;
- cache hits and misses;
- allocations;
- expression-size or exact-arithmetic growth where observable without changing
  semantics.

The default regression budget is 10% for an established cohort. A deliberate
regression requires a recorded semantic or architectural reason and a new
baseline.

## Selected topology — 2026-10-15

Kept for exact selected vertices, trims, shared-edge subdivision and pcurve
composition. The [qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-topology/README.md)
records ten public regressions, four rejected mutants and all native/WASM-build
checks. The first native-mapping prototype exceeded the default budget in
three editing cohorts and was replaced with direct stored-scalar formulas.
Selected charts continue to use Hypercurve's existing algebraic authority.

All 66 existing receipts agree across three alternating process pairs. The
median of case median ratios is **1.011410**, with a maximum of **1.058066**;
all cohorts stay within 10%. Binary size grows **67,040 bytes**; median process
peak RSS is **21,472 → 21,808 KiB**. The
[comparison](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-topology/comparison.json) and
[rejected prototype](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-topology/prototype/comparison.json)
retain every sample. No allocation-count or statistical significance is claimed.

The new four-row topology harness measures native/selected splits, sixteen
composed splits and reflection/inverse with exact checks. Prepared roots and
source construction are outside timing. Median costs are 148.213,
161.454, 1931.441 and 337.269 µs respectively; these are
feature costs, not speedups. Selected archive graphs, complete work bounds,
large-chain growth and external comparisons remain open.

## Retained spatial points — 2026-10-15

Kept for exact evaluation and composition of selected line, Bézier and NURBS
images. A point shares immutable source geometry and one selected parameter.
XY/XZ carrier and image preparation are independently lazy; identity proofs
avoid projection work. Affine composition transforms the native controls and
keeps the selector, without adding point-wrapper depth. The tests cover source
lifetime, concurrent readers and retry after stronger scalar evidence. This
is a capability extension, not a claimed optimization.

The [qualification record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-spatial-points/manifest.json)
binds sources, commands, four rejected mutants, executables and raw logs.
The kernel harness has a direct public-API migration at six call sites;
[the audit](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-spatial-points/migration-audit.json)
verifies unchanged fixtures, iterations and assertions. It is not byte-identical
source. All **66 receipts** agree across three alternating process pairs.
The median of case median ratios is **1.00352**; the largest is **1.07127** for
`boolean_kernel/disjoint_sphere_union_remap_validate`, within the 10% cohort
budget. Binary size increases by **25,232 bytes**. Whole-process median peak
RSS is **21,468 → 21,736 KiB**. These descriptive samples establish neither
allocation counts nor statistical significance. All samples and rows remain in
[comparison.json](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-spatial-points/comparison.json).

The new `retained_points` harness runs 1,000 exact-assertion iterations per row.
Three-run median costs are:

| Scenario | Median per iteration |
| --- | ---: |
| Authored scalar line evaluation and stored-coordinate check | 735 ns |
| Fresh selected line carrier/image and six coordinate order checks | 76.804 µs |
| Shared point identity | 17 ns |
| Independent weighted selected images, warm coincidence | 989 ns |
| Fresh NURBS image on warm carrier, authored knot chart and origin check | 75.174 µs |
| Warm bounds plus six enclosure checks | 115.144 µs |
| Affine transform/inverse pair plus exact coincidence | 30.750 µs |

Root isolation is outside these timings; even the cold-carrier row shares a
prepared selector. These are feature costs, not baseline speedups. The four
retained-parameter and four migrated work-budget receipts also agree in three
runs each. See
[feature-cost.json](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-spatial-points/feature-cost.json).

## Retained inverse parameters — 2026-10-15

Kept for exact inverse-query completeness. `Parameter` retains admitted roots
without requiring a stored scalar; NURBS chart transport reuses Hypercurve's
existing implementation. Represented Bézier queries keep the previous 3D
evaluation check. A second projection is built only when a selected candidate
needs a nonconstant third-coordinate proof, and is shared across that query's
candidates. This is a capability extension, not a claimed optimization.

The [qualification record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-inverse-parameters/manifest.json)
binds sources, commands, three rejected mutants, executable hashes and logs.
All 66 unchanged kernel receipts agree across three alternating process pairs.
The median of case median ratios is **0.97391**; the largest is **1.05369** for
`spline_kernel/nurbs_planar_face_build_exact_area`, within the 10% cohort budget.
Binary size increases by **18,096 bytes**. Whole-process median peak RSS is
**21,712 → 21,784 KiB**. These are descriptive samples, without statistical or
allocation-count claims. Every row and sample remains in
[comparison.json](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-inverse-parameters/comparison.json).

The new `retained_parameters` release harness includes exact assertions and
runs 250 iterations per row. Three-run median costs are **44.280 µs** for a
quintic root query, **126.885 µs** for a weighted spatial quintic,
**139.514 µs** for rejection of a planar-only candidate, and **137.711 µs** for
two authored NURBS spans. These capabilities were unavailable in the baseline;
the measurements are feature costs. The migrated work-budget harness preserves
its four receipts as well. See
[feature-cost.json](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-retained-inverse-parameters/feature-cost.json).

## Initial kernel baseline

`benches/kernel.rs` measures the first stable final-API cohorts: exact cuboid,
native-cylinder, boundaryless-face sphere, truncated-cone, periodic-patch
torus, polygonal-revolution, affine linear-sweep, fixed-frame rational
Bézier curved-sweep, and homothetic-loft
construction; retained-certificate
solid-volume evaluation; and exact point classification.
Every cohort includes semantic assertions so a faster but incorrect path
cannot become the baseline.
The editing cohorts separately expose canonical edge attachment, repeated
whole-model revalidation, deterministic multi-trace partitioning, and retained
intersection-graph partition dispatch.

The 2026-07-29 optimized baseline on the development workstation is:

The tensor-plane cohort is deliberately rebased from `4.455 us` to
`5.203 us`: it now constructs and retains exact pcurves on both surface
operands rather than returning only a spatial curve. That semantic expansion
is the recorded reason for exceeding the ordinary 10% repeat budget.

Tensor patch validation now derives and compares exact homogeneous iso-curves
rather than recognizing only stored boundary rows and columns. That stronger
certificate deliberately rebases rational Bézier patch construction from
`66.082 us` to `74.365 us` and NURBS patch construction from `286.598 us` to
`323.509 us`.

- cuboid build + exact volume + classification: `248.478 us/iteration`;
- cylinder build + exact volume + classification: `341.097 us/iteration`;
- sphere build + exact volume + classification: `3.610 us/iteration`;
- cone-frustum build + exact volume + classification: `4.153020 ms/iteration`;
- torus build + exact volume + classification: `1.208950 ms/iteration`;
- revolved polygon build + exact volume + classification:
  `889.698 us/iteration`;
- native two-arc circular-profile revolution with eight periodic faces,
  exact curved face carriers, Pappus volume, and radial/profile
  classification: `711.462 us/iteration`;
- affine linear sweep build + exact volume + classification:
  `307.438 us/iteration`;
- fixed-frame nonuniform-weight rational Bézier curved sweep with four native
  tensor translation sides, Bernstein affine-progress certification, exact
  volume, and exact section classification: `306.620 us/iteration`;
- explicit moving-frame polynomial taper with native tensor sides, exact
  Bernstein area-law integration, volume, and section classification:
  `387.317 us/iteration`;
- homothetic loft build + exact volume + classification:
  `343.839 us/iteration`;
- convex corresponding non-homothetic loft with four native bilinear sides,
  exact quadratic section-area volume, and interpolated-section
  classification: `230.517 us/iteration`;
- three-section C⁰ loft with one homothetic span, one convex bilinear span,
  topology-derived layer recertification, exact piecewise volume, and seam
  classification: `485.146 us/iteration`;
- cuboid edge split + full revalidation: `214.314 us/iteration`;
- cuboid face split + full revalidation: `203.518 us/iteration`;
- cuboid curve-driven face split, including two exact boundary-edge splits and
  three full revalidations: `708.639 us/iteration`;
- cuboid two-trace face partition, including four exact boundary-edge splits,
  two face splits, and their current full revalidations:
  `1.596921 ms/iteration`;
- cuboid two-diagonal arrangement, including one exact shared-chord split,
  three face splits, and their current full revalidations:
  `947.797 us/iteration`;
- unit prism cap replacement by an affine-image rational Bézier tensor,
  full shell recertification, and exact volume: `242.584 us/iteration`;
- rational Bézier patch build + validation: `74.365 us/iteration`;
- NURBS patch build + validation: `323.509 us/iteration`;
- native-domain NURBS extrusion-patch build, complete profile-image
  validation, and certified monotone-planar exact face area:
  `176.412 us/iteration`;
- paired complete rational Bézier and native-domain NURBS affine-image area
  queries under separable positive projective weights:
  `18.645 us/paired iteration`;
- two-face rational Bézier patch shell construction with projective boundary
  matching, identity stitching, and full validation: `76.707 us/iteration`;
- explicit tensor-face chordal derivation with four exact samples per boundary
  use, three shared-midpoint refinement levels, 896 output triangles, and
  exact source-surface evaluation at every retained vertex:
  `1.361081 ms/iteration`;
- linear tensor patch / parallel-plane exact native iso-curve and two-pcurve
  intersection: `4.820 us/iteration`;
- curved u-linear translation tensor / oblique-plane exact native
  non-isoparametric curve, rational graph pcurve materialization, and midpoint
  evaluation: `11.368 us/iteration`;
- non-separable positive-weight rational bilinear tensor / oblique-plane exact
  rational-quartic spatial section, rational-quadratic graph construction, and
  midpoint evaluation: `32.671 us/iteration`;
- equivalent degree-one NURBS tensor over authored `[2, 5] × [-3, 7]` active
  knot domains, including exact native-coordinate pcurve remapping and
  midpoint evaluation: `34.393 us/iteration`;
- non-separable positive-weight rational bilinear tensor / plane intersection
  with one retained denominator pole, two bounded rational-quartic branches,
  and spatial plus pcurve midpoint evaluation on both components:
  `69.205 us/iteration`;
- non-separable positive-weight planar rational bilinear tensor / containing
  plane exact complete-surface relation: `395 ns/iteration`;
- non-separable positive-weight planar rational bilinear face / partially
  overlapping bounded plane face exact `CurveRegion2` trim:
  `54.358 us/iteration`, including the exact contained-face coverage
  difference proof;
- complete non-isoparametric rational tensor section, graph-control
  recertification, curved-loop validation, identity-shared face split, and full
  model revalidation: `180.175 us/iteration`;
- complete single-span non-isoparametric NURBS tensor section with a native
  `[2,5]` parameter domain, rational graph recertification, identity-shared
  face split, and full model revalidation: `407.129 us/iteration` for the
  u-linear layout and `404.990 us/iteration` for the v-linear layout;
- complete two-span non-isoparametric NURBS tensor section with exact
  per-span graph elevation, native-domain NURBS pcurve assembly, knot/control
  recertification, identity-shared split, and full revalidation:
  `500.329 us/iteration`;
- two represented partial NURBS graph fragments, exact cross-span carrier
  merging, deterministic all-fragment descendant partitioning, two
  identity-shared same-boundary splits, exact Bezier-loop orientation,
  partial-profile recertification, and full model revalidation:
  `3.641689 ms/iteration`;
- two transverse retained tensor iso-curves, certified pcurve intersection,
  exact crossing atomization, one identity-shared crossing vertex, four
  descendant faces, and full model revalidation: `1.322209 ms/iteration`;
- tensor face intersection, exact two-pcurve clipping, canonical boundary
  attachment, identity-shared iso-curve split, and full revalidation:
  `340.603 us/iteration`;
- affine rational-tensor auxiliary-plane section, authoritative inverse
  pcurve, two-boundary endpoint attachment, identity-shared face partition,
  and full model revalidation: `380.718 us/iteration`;
- constant-weight affine-tensor parameter-plane certification, exact curved
  rational inverse pcurve, identity-shared face partition, and full model
  revalidation: `553.064 us/iteration`;
- rank-one projective affine-bilinear certification, two exact Möbius inverse
  coordinates, homogeneous Bernstein denominator product, identity-shared
  face partition, and full model revalidation: `1.556065 ms/iteration`;
- degree-one projective affine NURBS certification over authored
  `[2, 5] × [-3, 7]` active knot domains, native-coordinate Möbius inverse,
  identity-shared face partition, and full model revalidation:
  `2.076926 ms/iteration`;
- circular rational-span normalization, one closed NURBS inverse pcurve,
  identity-shared inner/outer topology, and full model revalidation:
  `1.082481 ms/iteration`;
- mixed-degree rational Bézier/NURBS span normalization, homogeneous degree
  elevation, one closed NURBS inverse pcurve, identity-shared inner/outer
  topology, and full model revalidation: `1.548178 ms/iteration`;
- two disjoint affine-tensor inverse-pcurve fragments crossing one face hole,
  four exact boundary attachments, paired outer/inner bridge authorship,
  identity-shared descendants, exact volume, and full revalidation:
  `3.992495 ms/iteration`;
- three affine-tensor inverse-pcurve fragments threading two face holes, six
  exact boundary attachments, generalized bridge-cycle authorship, explicit
  wire-arena compaction, exact volume, and full revalidation:
  `8.555741 ms/iteration`;
- disjoint cuboid 6×6 face intersection graph with 36 certified broad-phase
  rejections: `11.423 us/iteration`;
- overlapping cuboid intersection graph with exact transverse trim clipping
  and coincident-plane support evidence: `319.782 us/iteration`;
- retained overlapping-cuboid graph to deterministic transverse and
  coplanar-support face partitions: `6.389954 ms/iteration`;
- retained graph partition plus exact planar interior-witness classification
  and intersection selection: `6.638052 ms/iteration`;
- retained graph partition, selection, identity transfer, union shell
  stitching, validation, and exact volume: `15.505052 ms/iteration`;
- skew-cuboid transverse arrangement, selection, convex-shell stitching,
  validation, and exact volume: `25.483189 ms/iteration`;
- skew-cuboid difference through general concave planar-shell pair
  certification, validation, and exact volume: `31.308049 ms/iteration`;
- contained skew-cuboid difference through general planar void assignment,
  strict shell nesting, validation, and exact volume: `3.141293 ms/iteration`;
- sphere/planar-face graph with exact rational-conic region clipping:
  `3.091935 ms/iteration`;
- disjoint sphere union + arena remap + validation: `3.569 us/iteration`;
- partial sphere intersection + periodic-cap build + exact volume:
  `152.334 us/iteration`;
- oriented coaxial cylinder interior cut + two-solid rebuild + exact volume:
  `1.537104 ms/iteration`;
- coincident cone-frustum interior cut + two-solid rebuild + exact volume:
  `2.274817 ms/iteration`.
- axial plane/cone ray clipping, longitudinal half-frustum standard
  intersection, exact volume, compact JSON encoding, untrusted parse, and full
  revalidation: `460.130112 ms/iteration`. The result JSON is required to stay
  below 100 KB so planar arrangement-expression history cannot silently
  re-enter mixed-shell pcurves.
- coaxial revolution contained cut + inward-shell rebuild + exact volume:
  `2.415905 ms/iteration`.

The cuboid, cylinder, and sphere figures are wall-clock means over 1,000
semantic-checked iterations. The larger torus, cone-frustum, editing, spline,
and Boolean cohorts use the iteration counts printed by the benchmark.

Run the core cohorts with:

```sh
cargo bench --bench kernel
```

Run the derived-output cohort as well with:

```sh
cargo bench --all-features --bench kernel
```

The deleted report-oriented benchmark measured the displaced API and is not a
compatibility target.

## Native analytic similarities (2026-10-16)

The [source-bound admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-analytic-similarity/README.md) retains the exact metric/chart,
profile-reflection, archive and torus-measurement changes. No surrounding
implementation was changed. All 123 prior case receipts and fixture facts agree
across 60 alternating processes; seven previous STEP files are byte-identical.
The largest case-median candidate/baseline timing ratio is 1.063686;
3 rows have changed allocator observations. Per-case costs,
all unfavorable samples, allocation requests, requested bytes, executable sizes
and process resources remain in the manifest. These are descriptive shared-host
observations, not a statistical performance gate or a general speedup.

Nine separately named new workloads include exact checks and complete archive
materialization/revalidation. Three processes measure rational, reflected and
radical cylinder replay, primitive/clipped/void/profile matrices, repeated
selected subdivision/inverse cycles, periodic near-offsets and rejection/recovery.
A previously failing scale operation is not their performance baseline. Integer
matrix receipts count completed workflows; each operation also asserts exact
formulas, images, provenance or deterministic archive contracts as appropriate.
No total scalar-work, heap, expression-growth or cancellation bound is established.
The source-path WASM consumer and optional OCCT reader do not close release gates.

## Seam-aligned analytic cuts (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-seam-cuts/README.md) qualifies the original full-size seam cuts
and their replay dependencies. The complete final 66-process campaign preserves
131 of 132 prior receipts. One radical-cylinder archive has an explicit exact
expression migration: all 32 changed scalar values prove equal, every non-scalar
field agrees, and both full archives validate. No other receipt is waived.
The largest final case-median timing ratio is 1.150828; 1 rows
exceed 10%, and 5 rows change allocator observations. All raw
timing, allocation, requested-byte, executable-size and process-resource records
remain. These are shared-host observations, not statistical performance admission.

The first campaign remains intact, including its failed byte comparison and
five spline timing ratios of 1.135–1.241. The optional boundary proof now checks
its native line representation before reconstructing nonlinear pcurves; complete
correctness and all corpora were repeated. Six new workloads have separate
absolute costs over three processes, including exact checks, complete archive
materialization and validation. Previously failing cuts are not a speedup
baseline. The original 70 MB swapped cone archive failure and the 46,077-byte
completed result both remain; the 16 MiB default admission cap is unchanged.
The remaining native NURBS Mobius inverse pcurve partition row has ratio
1.150828; its cause is not isolated. Retain the exact extension as the next
feature baseline for the recorded semantic reason, with the all-cohort timing
gate open. No total-work, retained-heap, expression-growth or cancellation bound
is claimed.
All broader work-package, typed-frontier and delivery gates remain open.

## Repeated curved composition (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-curved-coplanar/README.md) qualifies native recuts, canonical-empty
recovery and complementary reconstruction on three original full-size torus/cone
half cuts, both applicable orders and six exact similarities. All 138 preserved
cases run in twelve complete corpora, three alternating CPU-0 pairs each, without
receipt waivers. The largest case-median ratio is 1.117570; 3 rows
exceed 10%, and 10 rows change allocator observations. Every sample,
allocator request, process resource and executable size is retained. These are
shared-host observations, not statistical performance admission.

Eleven new workloads have separate absolute costs from three processes. Exact
checks and complete archive materialization/revalidation remain inside timing;
each case has one untimed warmup. The matrix hashes all complete outputs and
continues through split/reflection/replay. Existing failures cannot serve as a
speedup baseline. The old NURBS Mobius inverse, archive and cached-arc timing
exceptions remain open, alongside any current over-budget rows. Retain this
increment for its exact completion/correctness extension with all costs visible.
The first complete campaign remains, including six over-budget rows. The native
line-side exclusion reduces the largest focused native ratio from 1.295617 to
1.119734; four focused spline rows remain over budget. The final full campaign
above follows complete requalification and retains every cohort. No total-work,
retained-heap, cancellation or controlled-host claim is made.
The five remaining quarter/band diagnostics and all broader work-package,
resource/provenance and delivery gates remain open.

## Analytic sector and band continuation (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-sector-cuts/README.md) retains the complete preserved corpus, new successful workflows and affected scalar costs.

The complete 78-process campaign compares all 149 preserved cases across thirteen corpora, with no receipt waiver. The largest case-median candidate/baseline ratio is 1.3891891098983489; 5 rows exceed 10%, and 51 rows change allocator observations. Every timing sample, allocator request, process resource and executable size is retained. Seven new successful workflows have separate absolute costs across three processes, including full materialization, exact checks, replay and the thirty-configuration matrix. The affected inverse-trigonometric corpus has 33 cases and 12 alternating baseline/candidate processes with raw Criterion samples. Scalar costs retain their original construction/approximation boundaries; they are not topology receipts. No failed operation is used as a speedup baseline. Shared-host observations do not close controlled-host or statistical performance admission. Prior spline, archive and cached-arc timing exceptions remain open.

No public compatibility shim or archive schema change is added. A private clipping carrier is replaced by the existing materialized correspondence. Iso coefficients and area expressions consume existing exact scalar proofs; one necessary scalar certificate preserves acos(±1/2) as exact multiples of pi. The complete old benchmark receipts and all 22 STEP artifacts remain unchanged. Rejected split-parameter, reflection and boundary-contact compaction trials are removed and their failures retained.

These observations qualify their named contracts only. All 28 work-package gates remain open; prior timing exceptions and the explicit dependency/release limitations in the manifest remain. Previously failed geometry is not a speedup baseline.


The two largest timing ratios are `holed_affine_tensor_paired_bridge_partition`
(1.389189) and `multi_hole_affine_tensor_bridge_cycle_partition` (1.312397).
Complete wire validation is retained because the original crossing-hole control
was incorrectly accepted. These observations do not isolate its contribution to
either slowdown. Future work should reuse native validation evidence while
preserving the complete original fixtures and rejection controls; reinstating
an unjustified simplicity flag would invalidate the repair. The other rows above
10% are `arc_structural_facts_replay` (1.127722),
`arc_large_cached_native_promotion_256_arcs` (1.137500), and `step/units_2000`
(1.135400). Scalar case medians remain within 10% in this shared-host campaign;
that observation is not a controlled-host performance gate.

## Periodic conic continuation (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-oblique-cuts/README.md) retains complete before/after outputs and the original failed fixtures.

The full 84-process campaign compares 156 preserved cases in fourteen corpora; every receipt agrees. The largest case-median candidate/baseline ratio is 1.248962; 3 rows exceed 10%, and 37 rows change allocator observations. Every adverse row, raw sample, allocation request, process resource and executable size is retained. Three newly successful torus continuation workloads have separate absolute costs across three processes, with exact checks and full output materialization inside timing. No failed operation serves as a speedup baseline. Shared-host measurements do not close controlled-host/statistical gates or earlier timing exceptions.

Rows above 10% in this campaign:

- `coplanar/coplanar/circular_boundary_provenance`: 1.248962.
- `pcurves/pcurves/partial_fresh`: 1.112107.
- `pcurves/pcurves/partial_reused`: 1.121601.

Retain this increment for its exact inverse-query repair and completed Boolean continuation. It makes no aggregate speedup claim. Earlier archive/spline/cached-arc observations remain visible; a favorable later sample does not discharge their gates. No operation-wide resource bound is established.

The new periodic lifting helper repeats certified membership/end-point comparisons. Reusing those comparisons is the next BREP performance experiment. Its contribution to the partial-pcurve allocation/latency changes has not yet been isolated; preserve the full admitted corpus and exact receipts when evaluating it.

## Upstream native integration (2026-10-16)

The [integration evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-upstream-native-integration/README.md) compares the same completed BREP contracts before and after the dependency merge.

The full 90-process campaign preserves all receipts across 159 cases and fifteen corpora. Maximum case-median candidate/baseline latency is 1.148357; 3 rows exceed 10%, and 25 rows change allocation observations. All raw samples, allocation requests, process resources, executable sizes and adverse rows are retained. These shared-host observations do not establish a statistical speedup, total-resource bound or closure of prior performance gates.

Rows above 10% in this campaign:

- `faceted/step/units_2000`: 1.147205.
- `kernel/boolean_kernel/sphere_planar_conic_trim_graph`: 1.148357.
- `oblique/oblique/millimetre_reflection`: 1.102298.

Prior pcurve, provenance, archive, spline and cached-arc observations remain visible. Any conic comparison-reuse experiment needs its own source-bound qualification and complete preserved receipts; it introduces no performance claim by being planned.

## Per-call conic comparison reuse (2026-10-16)

The [comparison record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-conic-comparison-reuse/README.md) isolates one BREP helper against the qualified upstream integration.

Retained after the complete preserved correctness and cost campaign. The helper reuses strict decided orderings for the same immutable value/domain and changes no accepted geometry, endpoint identity or deterministic output contract. Both partial pcurve cases remove 656 allocation calls and 45,904 requested bytes per operation; their observed full-campaign time ratios are 0.971130 and 0.977347. All 159 cases preserve their receipts and no case-median time ratio exceeds 1.035024. The two similarity matrices with increased allocation observations remain visible; each increase is less than 0.075% of its corresponding baseline. Native harness growth of up to 1,208 bytes and WASM growth of 275 bytes are retained as adverse size observations. These shared-host samples justify this limited local reuse; they do not establish a general speedup, universal allocation reduction or closure of earlier performance, resource, correctness or release gates.

The full 90-process campaign preserves all receipts across 159 cases and fifteen corpora. Maximum case-median candidate/baseline latency is 1.035024; 0 rows exceed 10%, and 33 rows change allocation observations, including 2 with increased calls or requested bytes. All raw samples, allocation requests, process resources, executable sizes and adverse rows are retained. The six-case focused probe is preserved separately. Shared-host observations do not establish a controlled-host speedup, total-resource bound or closure of prior cost gates. Native harness size changes range from 0 to 1208 bytes; the WASM probe grows 275 bytes. These are harness sizes, not shipped-package measurements.

Full-campaign pcurve observations per iteration; requested allocation bytes are not a retained-heap bound:

| Case | Median time ratio | Calls before → after | Requested bytes before → after |
| --- | ---: | ---: | ---: |
| `pcurves/full_fresh` | 0.981064 | 3,542.0 → 3,354.0 | 444,493.0 → 430,933.0 |
| `pcurves/full_reused` | 0.982889 | 3,485.0 → 3,297.0 | 323,089.0 → 309,529.0 |
| `pcurves/partial_fresh` | 0.971130 | 11,634.0 → 10,978.0 | 1,080,321.0 → 1,034,417.0 |
| `pcurves/partial_reused` | 0.977347 | 11,577.0 → 10,921.0 | 958,917.0 → 913,013.0 |
| `pcurves/edit_replay_composition` | 0.991581 | 14,611.0 → 14,423.0 | 1,964,675.0 → 1,951,115.0 |
| `pcurves/reject_nonmaster_height` | 0.948991 | 742.0 → 660.0 | 171,900.0 → 165,948.0 |

No case has a median time more than 10% above baseline in this campaign. Prior cost gates remain open.

Observed allocation increases are retained separately from the pcurve reductions:

| Case | Calls before → after | Requested bytes before → after |
| --- | ---: | ---: |
| `analytic_similarity/similarity/primitive_matrix` | 2,647,253.0 → 2,648,868.0 | 209,903,801.0 → 210,003,137.0 |
| `analytic_similarity/similarity/clipped_void_matrix` | 7,356,861.0 → 7,362,304.0 | 519,115,139.0 → 519,496,547.0 |

These are process observations, not a universal allocation reduction claim.

The original focused probe and all unfavorable rows remain in the evidence. No prior archive, spline, cached-arc, pcurve or provenance cost gate is closed by this experiment.


## Exact prism continuation (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-prism-continuation/README.md) retains original failures, the full preserved corpus and reviewed representation migrations.

The complete 96-process campaign measures 159 preserved cases in fifteen corpora and eight new completed workflows. 8 old case receipts and 1 fixture-fact records have individually reviewed migrations. Maximum preserved-case median latency ratio is 1.713776; 19 rows exceed 10%. 68 rows change allocation observations, including 60 increases in calls or requested bytes. All raw samples, adverse rows, output receipts, process resources and executable sizes remain. Native harness size changes range from 4336 to 67920 bytes; the WASM harness grows 492304 bytes and includes twelve new test groups. Shared-host observations do not establish a general speedup, controlled-host performance, isolated scalar primitive costs, shipped binary size or closure of earlier cost gates.

Retain the exact capability and correctness extension under the governing ladder: the original rational/radical prism cuts, bore continuation, two-semicircle annulus orientation, split/archive replay and supported STEP compositions now complete their independent exact assertions, while every preceding supported workload remains. This is not retained as an optimization. The 19 preserved-case median ratios above 1.10 (maximum 1.713776), 60 allocation increases and harness growth are adverse outcomes and remain open cost work. Eight old case receipts and one fixture-fact record change intentionally; four complete old/new archives prove equality of all 115 changed scalar values and identity of all non-scalar fields. Seven prism artifacts have separate documented carrier/chart migrations. Neither migration substitutes for semantic tests. Retain the bounded extension with these disclosed costs; merge upstream next, then investigate repeated BREP certificate construction against this complete feature baseline without weakening validation or moving unrelated work out of its owning thread. No broader work-package, release, resource-bound or pre-push gate is closed.

Every observed preserved-case median ratio above 10%:

- `analytic_export/analytic_export/partial_imported`: 1.179108.
- `analytic_export/analytic_export/edit_roundtrip`: 1.179471.
- `analytic_similarity/similarity/radical_replay`: 1.124558.
- `arc/arc_retained_inverse_witness_replay`: 1.262752.
- `circles/circles/closed_fresh_document`: 1.287108.
- `circles/circles/closed_reused_document`: 1.286667.
- `circles/circles/partial_fresh_document`: 1.696032.
- `circles/circles/partial_reused_document`: 1.713776.
- `circles/circles/edits_replay_composition`: 1.315466.
- `kernel/analytic_kernel/cylinder_build_measure_classify`: 1.169058.
- `kernel/analytic_kernel/homothetic_loft_build_measure_classify`: 1.170378.
- `kernel/spline_kernel/nurbs_path_extrusion_build_exact_volume`: 1.200637.
- `kernel/boolean_kernel/oriented_cylinder_interval_cut_build_measure`: 1.113730.
- `pcurves/pcurves/full_fresh`: 1.202172.
- `pcurves/pcurves/full_reused`: 1.210364.
- `pcurves/pcurves/partial_fresh`: 1.389983.
- `pcurves/pcurves/partial_reused`: 1.389129.
- `pcurves/pcurves/edit_replay_composition`: 1.230131.
- `pcurves/pcurves/reject_nonmaster_height`: 1.197891.

New successful workflows have separate absolute costs, with exact checks and full archive/STEP materialization inside timing. A formerly failed operation is not a speedup baseline.

| New workflow | Median milliseconds per iteration |
| --- | ---: |
| `prism_exchange/prism_exchange/half_cylinder` | 15.502098 |
| `prism_exchange/prism_exchange/annular_prism` | 29.438153 |
| `prism_exchange/prism_exchange/preserved_planar` | 84.642063 |
| `prism_exchange/prism_exchange/covering_circular` | 134.602519 |
| `prisms/prisms/same_height` | 129.102996 |
| `prisms/prisms/covering_cylinders` | 4878.928089 |
| `prisms/prisms/covering_bores` | 596.449667 |
| `prisms/prisms/annular_cut` | 39.546634 |

The historical `covering_circular` row timed five completed STEP exports and
one nonrational refusal together. The driver now times those outcomes separately
as `encodable_covering_cuts` and `irrational_covering_cut`. The historical
median applies only to the combined workload.

Requested allocation bytes and process RSS do not bound retained heap or total work. Earlier archive, spline, cached-arc, pcurve and provenance timing gates remain open. All broader work-package and delivery gates remain open.

## Exact ring-torus exchange (2026-10-17)

The [source-bound admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-torus-exchange/README.md) retains the original exchange/replay failures, shared scalar proof, native contact/image facts, rejected alternatives and explicit capability migrations.

The complete 105-process campaign compares 167 preserved cases in seventeen corpora and records three new completed torus workflows separately. 162 old exact receipts are unchanged; five archive receipts have explicitly reviewed exact representation migrations. Their complete artifact comparison is linked in the admission record. The original no-migration gate remains failed. All 54 separately retained STEP/archive artifacts agree byte-for-byte. The maximum preserved-case median latency ratio is 1.807459; 15 rows exceed 10%. 65 rows change allocation observations, including 35 increases in calls or requested bytes. All raw samples, unfavorable results, allocation requests, process resources and executable sizes remain in the evidence. These shared-host observations do not establish a general speedup or close earlier cost gates.

Retain the selected exact feature and composition extension under the governing ladder. Ring-torus STEP workflows now compose through native cuts, units, transforms, periodic seams, subdivision and archive replay using shared scalar and native proofs. Prior certified behavior and independent geometric assertions remain; five canonical-expression receipts change only under the complete explicit migration proof. This is not an optimization. The main campaign retains 15 median latency ratios above 1.10 (maximum 1.807459), 65 changed allocation rows including 35 increases, native harness growth of 6880-65176 bytes, and WASM growth of 318775 bytes with seven added groups. The dependency supplement retains five ratios above 1.10 (maximum 1.452677), including four inverse-angle scalar cases and one 9-11 ns predicate case. All adverse observations remain; shared-host samples do not establish a general speedup or controlled-host performance admission. Profile repeated angular certificates against this complete feature baseline next, retaining the same strict success, replay, output and resource-observation contracts.

Every preserved-workflow median ratio above 10%:

| Corpus / case | Candidate / baseline |
| --- | ---: |
| `analytic_export/analytic_export/closed_imported` | 1.149632 |
| `analytic_export/analytic_export/partial_imported` | 1.334782 |
| `analytic_export/analytic_export/edit_roundtrip` | 1.251074 |
| `arc/arc_retained_inverse_witness_replay` | 1.807459 |
| `circles/circles/closed_fresh_document` | 1.393839 |
| `circles/circles/closed_reused_document` | 1.460995 |
| `circles/circles/partial_fresh_document` | 1.627308 |
| `circles/circles/partial_reused_document` | 1.621428 |
| `circles/circles/edits_replay_composition` | 1.194098 |
| `pcurves/pcurves/full_fresh` | 1.283222 |
| `pcurves/pcurves/full_reused` | 1.291432 |
| `pcurves/pcurves/partial_fresh` | 1.456298 |
| `pcurves/pcurves/partial_reused` | 1.466652 |
| `pcurves/pcurves/edit_replay_composition` | 1.161300 |
| `pcurves/pcurves/reject_nonmaster_height` | 1.275334 |

New workflows include exact assertions and full output materialization inside timing. Formerly unsupported operations are not speedup baselines.

| New workflow | Median milliseconds per iteration |
| --- | ---: |
| `torus_exchange/whole_frames_units` | 216.689574 |
| `torus_exchange/halves_reconstruction` | 1780.628593 |
| `torus_exchange/rational_band` | 899.330116 |

Native harness size changes range from 6,880 to 65,176 bytes. The WASM harness changes by 318,775 bytes and now includes 90 probe groups; this is not a matched package-size comparison. Cumulative allocator requests and process RSS do not bound retained heap or total work. Four native subdivision/reload cycles grow the archive from 91,506 to 142,937 bytes and serialized Computable occurrences from 780 to 2,089. Their maximum serialized depth rises from 16 to 18. These five states establish no arbitrary-depth or cancellation guarantee.

The separate dependency microcost supplement records 175 cases in 12 processes, with 5 median ratios above 1.10 and maximum 1.452677. Its scalar baseline was reconstructed after the blocker was discovered; it was not frozen prospectively. Criterion alone supplies no geometric completion or allocation receipt. The four complete dependency library suites preserve all 3,514 named outcomes (3,508 passed, six ignored); the separately reproduced inherited zero-factor debug failures remain.

The [follow-up experiment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-torus-exchange/future-angle-costs.md) targets repeated proof work while preserving every successful workflow. No individual helper's contribution has yet been isolated. Prior archive, spline, cached-arc, pcurve, provenance and prism cost observations remain open. All broader work-package, resource and delivery gates remain open.


## Exact rotated reconstruction (2026-10-17)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-curved-continuation/README.md)
qualifies two formerly exhausted full-size torus reconstructions and their
repeated native composition. This is an exact-completion extension, not an
optimization. Existing successful proof paths remain first; later exact
rounding and function-congruence attempts may add work.

The complete 108-process campaign preserves all 170 existing receipts across eighteen corpora; two new completed reconstruction workflows have separate absolute costs. 8 existing timing rows exceed 1.10, with maximum ratio 1.261011; 30 rows increase allocation calls or requested bytes. The dependency supplement retains all 196 scalar/predicate/rounding cases across eighteen processes, with 1 ratio above 1.10 and maximum 1.108295.

All main timing ratios above 1.10:

| Case | Candidate/baseline median |
| --- | ---: |
| `circles/circles/closed_fresh_document` | 1.219381 |
| `circles/circles/closed_reused_document` | 1.261011 |
| `circles/circles/partial_fresh_document` | 1.248502 |
| `circles/circles/partial_reused_document` | 1.249149 |
| `circles/circles/edits_replay_composition` | 1.167773 |
| `kernel/spline_kernel/rational_bilinear_tensor_plane_complete_containment` | 1.149944 |
| `kernel/boolean_kernel/sphere_planar_conic_trim_graph` | 1.115818 |
| `oblique/oblique/millimetre_reflection` | 1.102625 |

New complete-workflow absolute medians, including cold replay, exact measures,
classification, topology, two further cycles and full archive receipts:

| Case | Seconds | Allocation calls | Requested bytes |
| --- | ---: | ---: | ---: |
| `sectors/rotated_torus_reconstruction_false` | 13.705385 | 97,057,293 | 7,332,676,263 |
| `sectors/rotated_torus_reconstruction_true` | 14.514327 | 103,895,846 | 7,763,426,189 |

All dependency microcost ratios above 1.10:

| Case | Candidate/baseline median |
| --- | ---: |
| `scalar_micro/symbolic_reductions/div_pi_square_e` | 1.108295 |

All raw samples and adverse allocation, RSS and size observations remain in
the record. All prospective frozen baselines have matching library features
and profiles. Sector whole-process resources/size include two additional
workflows, and WASM adds four groups. These are harness observations, not
package sizes, controlled-host performance or total-resource bounds. Earlier
cost gates remain open; later favorable rows do not discharge them.

Follow the [proof-cost investigation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-curved-continuation/future-proof-costs.md).
Measure repeated exact proof attempts against this complete feature baseline
before changing scheduling or caching. A new proof attempt's contribution to
any observed slowdown has not been isolated. Preserve every original input,
successful receipt, invalid-input control and explicit unresolved outcome.


## Exact rotated cone continuation (2026-10-17)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-continuation/README.md)
qualifies the original cone band and both complementary reconstruction orders,
including two further native continuation cycles. This extends exact completion;
it is not an optimization. The additional algebra attempt follows every previous
successful proof path and may add work when earlier attempts are insufficient.

All 172 existing completed main cases retain their receipts across eighteen corpora and 108 alternating processes. Three new complete cone workflows have absolute costs only. 0 existing timing rows exceed a 1.10 ratio, with maximum 1.053376; 18 rows increase allocation calls or requested bytes. The dependency supplement retains all 196 scalar/predicate/rounding cases in eighteen processes, including 0 ratios above 1.10 and maximum 1.073448.

All existing main timing ratios above 1.10:

| Case | Candidate/baseline median |
| --- | ---: |
| No rows above 1.10 | — |

New complete-workflow absolute costs, including cold replay, exact measures,
classification, topology, both further cycles and archive receipts:

| Case | Seconds | Allocation calls | Requested bytes |
| --- | ---: | ---: | ---: |
| `sectors/rotated_cone_reconstruction_false` | 3.618879 | 25,411,660 | 1,647,315,954 |
| `sectors/rotated_cone_reconstruction_true` | 3.184539 | 22,029,258 | 1,410,698,862 |
| `sectors/rotated_cone_band` | 9.341455 | 74,202,224 | 4,608,022,429 |

Requested bytes are cumulative allocator requests over each completed workload,
not peak or retained memory. Process RSS and serialized archive sizes are
recorded separately in the linked evidence.

All dependency timing ratios above 1.10:

| Case | Candidate/baseline median |
| --- | ---: |
| No rows above 1.10 | — |

Every allocation, RSS and size row remains in the linked record, including
increases. Sector process resources include three new cases; edge-image process
resources include an extended untimed preflight; WASM adds nine groups. These
are shared-host harness observations, not controlled-host speedups, package
sizes or operation-wide resource bounds. A median of unrelated case ratios is
not an aggregate speedup. Earlier adverse observations and open cost gates
remain visible. Isolate repeated proof costs under this complete baseline before
changing scheduling or caches; preserve exact receipts and failed controls.


## Exact conical STEP exchange (2026-10-17)

All 175 preceding main benchmark cases retain their exact receipts across 18 preserved corpora. One new complete cone exchange workflow adds absolute cost, for 19 corpora and 111 processes. 1 existing timing rows exceed a 1.10 ratio; maximum 1.123806. 40 rows increase allocation calls or requested bytes. The dependency supplement preserves all 196 cases in 18 processes, with 2 ratios above 1.10 and maximum 1.223467.

The new completed workflow has median 2850.531 ms per call, 19204391 allocation requests and 1213465037 requested bytes. It includes exact checks, STEP materialization/reimport, source maps, cold native replay, repeated Booleans and empty recovery. The prior unsupported result is not a successful-work comparison.

The unchanged geometric contracts retain their inputs and receipts. Consumer cost also includes additional source-map provenance and the extended graph/formula oracle; this is not a pure-kernel optimization claim. Every adverse timing, allocation and size observation remains in the report. Shared-host timings, allocator requests, process RSS and harness sizes do not prove aggregate speedups or retained-heap/package bounds. See the [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/README.md), [main costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/benchmark-summary.json) and [dependency costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/dependency-costs-v1/summary.json).


## Public normalized-region extrusion (2026-10-17)

Three fresh benchmark processes each execute one warmup and three measured iterations of all four new complete stroke workflows, with exact checks and STEP/native materialization inside timing. Three further processes execute both multi-component workflows; 24 alternating old-path processes retain every success and unsupported failure. Old successful-process timing observations: Butt-reverse-false ratio 1.019337; Butt-reverse-true ratio 1.029781. All latency, allocator requests, process RSS, artifact checksums and executable sizes remain. These are absolute new-capability costs and short shared-host preservation observations, not a general speedup, retained-heap bound or package-size claim. Private construction and existing callers are unchanged; historical broad benchmark campaigns are not reattributed to this source.

| Completed stroke workflow | Median ms per call | Allocation requests per call | Requested bytes per call |
| --- | ---: | ---: | ---: |
| `Butt-reverse-false` | 13.323994 | 26,919.667 | 4,797,360.333 |
| `Butt-reverse-true` | 13.304208 | 26,941.667 | 4,800,831.333 |
| `Round-reverse-false` | 35.024829 | 94,662.333 | 10,763,923.667 |
| `Round-reverse-true` | 35.053538 | 94,351.333 | 10,763,410.667 |

This exposes the existing native component constructor through a strict model-owning API. It does not add general rational-path area, a new planar arrangement or broader Boolean/analytic closure. A local strict construction does not certify an earlier approximate source intent; complete source-qualification delivery remains open. Solver budgets do not bound total work, expression growth, retained heap or cancellation. Source-path native/WASM consumers and optional OCCT reads do not establish package/MSRV, actual C/Python/JavaScript bindings, formal proofs, coverage, runtime fuzz/ASan/lexicase, release or the full pre-push matrix. All 28 work packages remain open or in progress. No push is included.

See the [source-bound admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-region-extrusion/README.md) for complete samples and reproduction.


## Selected-profile native extrusion (2026-10-18)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/README.md) extends exact completion through native subcurve images and supported product-solid continuation. This is a capability extension, not an optimization.

Three alternating pairs preserve all 22 existing consumer groups in 18 processes, with original assertions, iterations and outcomes. Time ratios range 0.981471–1.224120; 1 exceed the 10% review marker and 3 increase allocation calls or requested bytes. Eleven new complete groups have absolute costs from three processes. All adverse observations remain. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or internal resource bound. The unequal_holes expected-rejection group rises from 2.696819 to 3.301229 ms (1.224120 ratio), with allocation calls 9123 to 11483; this adverse cost remains an explicit open obligation, not a speedup claim.

The [adverse review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/adverse-review.md) explains the retained rejection cost and the separate proof-search experiment required before any optimization.

[Every cost row](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/costs.md) and the [resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/resource-review.json) retain slower observations, allocation requests, process RSS, executable sizes and forty exact archive states. New completed workflows have absolute costs only. Prior rejected ideas and adverse cost obligations remain attached to their original revisions. Allocation requests, archive nesting and process RSS do not bound retained heap, coefficient growth, total work or cancellation. All distribution and broader work-package gates remain open.


## Exact procedural pcurve replay (2026-10-18)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-parallel-pcurve-replay/README.md) adds exact native persistence of analytic parallels and supported planar continuation. This is a capability extension; it introduces no new geometry solver or optimization.

Three alternating pairs preserve all 33 preceding consumer groups in 24 processes, with original assertions, iterations and outcomes. Time ratios range 0.979430–1.065905; 0 exceed the 10% review marker and 5 increase allocation calls or requested bytes. Seven new complete acceptance groups have absolute costs from three processes. Every slower and adverse observation is retained. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or an internal resource bound.

[All cost rows](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-parallel-pcurve-replay/costs.md) and the [resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-parallel-pcurve-replay/resource-review.json) retain timing, allocation, RSS, executable size and 25 exact archive observations. The previous selected-profile unequal-hole rejection cost and all earlier adverse obligations remain open. These finite samples do not bound arbitrary composition, retained heap, coefficient growth, total work or cancellation. Spatial parallel-cap extrusion and broader release gates remain open.


## Retained planar curves and nonlinear cap extrusion (2026-10-18)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-planar-curve-lift/README.md) adds exact planar spatial images and the original full nonlinear parallel-cap extrusion, replay and supported solid continuation. This is a capability extension.

Three alternating pairs preserve all 40 preceding consumer groups in 30 processes, with original assertions, iterations and outcomes. Time ratios range 0.965088–1.121568; 1 of 40 groups exceed the 10% review marker and 20 increase allocation calls or requested bytes. Twelve new complete acceptance groups have absolute costs from three processes. Every slower and adverse observation is retained. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or an internal resource bound.

All [cost rows](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-planar-curve-lift/costs.md) and [resource observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-planar-curve-lift/resource-review.json) are retained. Earlier selected-profile unequal-hole rejection and other adverse costs remain open; this is no general performance or bounded-resource claim.


## Selected planar spatial images (2026-10-18)

The [admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-planar-images/README.md) extends exact selected point queries, trim replay and supported solid continuation. It is a capability extension.

Three alternating pairs preserve 51 unchanged preceding consumer groups in 36 processes; one migrated control is recorded separately without a time ratio, with original assertions, iterations and outcomes. Time ratios range 0.768883–1.338501; 1 of 51 groups exceed the 10% review marker and 7 increase allocation calls or requested bytes. Fourteen new complete acceptance groups have absolute costs from three processes. Every slower and adverse observation is retained. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or an internal resource bound.

[All raw costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-planar-images/consumer-costs.json), [absolute new costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-planar-images/new-costs.json) and [resource observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-planar-images/resource-review.json) retain adverse results. The migrated mixed control has no matched ratio; earlier adverse obligations remain.


## Retained finite curve/plane contacts (2026-10-18)

The [admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-retained-plane-contacts/README.md) extends exact contacts, source-bound parameter/point queries and supported split/replay/solid continuation. It is a capability extension and public API migration.

Three alternating pairs per cohort cover 64 unchanged preceding consumer groups in 42 processes, retaining their full assertions, iterations and outcomes. Two migrated controls are recorded separately without time ratios. Time ratios range 0.976042–1.262197; 1 of 64 groups exceed the 10% review marker and 17 increase allocation calls or requested bytes. Fourteen new complete acceptance groups have absolute costs from three processes. Every slower and adverse observation is retained. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or an internal resource bound.

[All raw costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-retained-plane-contacts/consumer-costs.json), [absolute new costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-retained-plane-contacts/new-costs.json) and [resource observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-retained-plane-contacts/resource-review.json) retain adverse results. The two migrated groups have no matched ratios; earlier adverse obligations remain.


## Selected procedural-profile construction (2026-10-18)

The [admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-procedural-profiles/README.md) extends exact construction and supported edit/replay/slab continuation, with direct API/archive migration.

Three alternating pairs per cohort cover 79 preceding semantic-workflow groups in 48 processes, retaining their full assertions, iterations and outcomes. One capability-migrated control is recorded separately without time ratios. Time ratios range 0.950832–3.131993; 3 of 79 groups exceed the 10% review marker and 63 increase allocation calls or requested bytes. Twelve new complete acceptance groups have absolute costs from three processes. Every slower and adverse observation is retained. Archive-version migration changes serialization work; these are the same complete semantic workflows, not identical encoded bytes. Candidate includes upstream dbe99e3cc and cannot isolate the feature effect. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or an internal resource bound.

[Complete costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-procedural-profiles/costs.md) and [resource observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-procedural-profiles/resource-review.json) retain every adverse result. The capability-migrated control has no ratio. Earlier adverse obligations and whole-operation resource gates remain open.
## Native surface interval ranges

The opt-in [surface range adapter](docs/SURFACE_INTERVAL_RANGES.md) has a
measured sixteen-cell workload at source
`2d2fc538b7cc8b3b76555878cf34064e4f4ee072`. The
[checked-in benchmark](benches/surface_ranges.rs) compares preparing each cell
independently with preparing one shared program inside each portfolio. Both
paths retain all three coordinate and six partial enclosures, original source
and domain evidence, native spatial exclusion, and output destruction. Exact
analytic extrema and full output agreement are checked before ordinary timing.
This compares two uses of the new API; it is not a comparison with the previous
native surface or Boolean kernel.

Measurements used Rust 1.95.0 release builds on an Intel Xeon E5-2680 v2,
pinned to CPU 8, with no concurrent compiler/test workers. Warm measurements
discard two samples and retain thirty alternating pairs of sixteen portfolios.
Cold measurements retain thirty alternating fresh-process pairs, each with one
portfolio. Original surface construction is excluded in both. Cold time sums
query/materialization and destruction spans, with the independent oracle between
them outside timing; cold refers to the process scalar-cache lifecycle, not OS
or machine cache state. Ratios below are paired geometric speedups with 95%
percentile bootstrap intervals (10,000 resamples, seed 20261114).

| Source over [0,1]² | Warm independent/shared mean ms | Warm speedup | Cold speedup |
| --- | --- | --- | --- |
| (u,2v,uv) | 3.051 / 1.774 | 1.720 [1.710,1.727] | 1.815 [1.786,1.848] |
| (u/(1+u),v,0) | 2.989 / 1.808 | 1.653 [1.652,1.654] | 1.712 [1.700,1.723] |
| (u,v,u^8 v^3), degree 8×3 | 15.859 / 4.809 | 3.297 [3.296,3.299] | 3.298 [3.277,3.316] |

Each workload completes all sixteen cells with certified C1 ranges and exact
native exclusion. Graph limits are 1,000,000 entries and 1,000,000,000 work
units; dyadic limits are 16,384 bits and 1,000,000,000,000 work units. Structural
work units are not total CPU, coefficient-growth or heap bounds.

Five identical warmed allocation observations per row use a separate executable
with the same workload helper, dependency versions, features, profiles and
compiler flags. Ownership headers distinguish measured allocations from earlier
ones. Bytes count requested payload, excluding allocator overhead and RSS.

| Source / preparation | Graph work | Dyadic work | Allocation + reallocation calls | Requested bytes | Peak live bytes | Output live bytes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Polynomial / independent | 53,936 | 5,589,900 | 35,998 | 1,869,560 | 229,784 | 221,256 |
| Polynomial / shared | 15,731 | 5,589,900 | 19,213 | 481,325 | 50,384 | 41,856 |
| Rational / independent | 53,936 | 7,466,146 | 37,828 | 1,920,344 | 229,392 | 220,864 |
| Rational / shared | 15,731 | 7,466,146 | 21,043 | 532,109 | 49,992 | 41,464 |
| Degree 8×3 / independent | 2,077,424 | 14,459,784 | 208,702 | 15,268,088 | 1,576,616 | 1,515,544 |
| Degree 8×3 / shared | 217,079 | 14,459,784 | 43,552 | 2,415,413 | 183,776 | 122,704 |

All warmed rows return tracked live storage to zero after destruction. Cold
observations retain 888 bytes for polynomial and 584 bytes for rational sources
after both source and output destruction. Degree 8×3 retains 20,032 bytes in
independent mode and initially 15,632 in shared mode. A separate 32-query
fresh-source diagnostic finds the first three values stable; shared degree 8×3
grows through 18,936 and 19,760 to 20,032 bytes on its fourth query, then remains
there. These observations are consistent with existing process-global small
rational caches; they do not establish exact allocation attribution, leak
freedom or a uniform retention bound.

The benchmark executable is 18,147,672 bytes (text 14,633,175; data 341,832;
bss 1,760); the allocation probe is 18,166,848 bytes. These distinct harnesses
are absolute size observations, not an API binary-growth comparison.

For raw warm/cold samples, allocation observations, retained-state diagnostics,
build equivalence and original adverse attempts, consult the source-specific
[interval refactor progress](../../INTERVAL_REFACTOR_PROGRESS.md). Full Rust 1.95
owner/downstream release tests, strict lint/docs, stable compilation and WASM
library checks pass. Nine archives and the unchanged native example are verified;
the archived example also executes through a test-only WASM export. Packaged
documentation exposes every feature after a metadata-only followup. These checks
do not establish arbitrary-degree performance, general surface operation closure,
public JS binding support, hosted execution or the full coordinated release.
