# Hyperreal Performance Profile

These notes are hand-maintained profiling anchors. `benchmarks.md` and
`dispatch_trace.md` are generated; this file records the current best timing
targets, the important dispatch paths behind them, and the goals to preserve or
improve during later optimization work.

In benchmark mode the Criterion report callback refreshes the catalogue in
`benchmarks.md` from stored estimates. A filtered run can include older rows.
`cargo run --example write_benchmarks_md` rebuilds the catalogue without
rerunning a timing suite. It also groups comparisons by relative time.

Timings below are Criterion medians from the stored benchmark data through
2026-07-18. Treat them as local guardrails, not portable absolute limits.

## Benchmark Commands

Run these commands from `crates/hyperreal`. Set
`HYPERREAL_SKIP_BENCHMARK_REPORTS=1` to leave the generated reports alone.
The dispatch runner samples once per selected workload. A successful
filtered write replaces the whole trace file. A filter with no recorded
paths fails in reporting mode and preserves the previous snapshot.

```sh
cargo test
cargo bench --bench scalar_micro
cargo bench --bench numerical_micro
cargo bench --bench adversarial_transcendentals
cargo bench --bench borrowed_ops
cargo bench --bench float_convert
cargo bench --bench library_perf --features simple
cargo bench --bench dispatch_trace --features dispatch-trace
cargo bench --bench real_representations
scripts/memory_profile.sh 64
```

Select the sibling package explicitly for cross-crate regression checks.

```sh
cargo bench -p hyperlattice --bench mathbench -- 'scalar_trig/hyperreal.*/(0.1|1.23456789|1e6|1e30|1000pi_eps)/(sin|cos)'
cargo bench -p hyperlattice --bench mathbench -- 'matrix[34]/hyperreal'
cargo bench -p hyperlattice --bench mathbench --features hyperreal-dispatch-trace -- --write-dispatch-trace-md
cargo bench -p hyperlimit --bench predicates
cargo bench -p hyperlimit --bench predicates --features dispatch-trace -- --write-dispatch-trace-md
```

## Cold domain continuation and resource audit (R19, 2026-10-25)

Retained for scoped exact completion under P1–P6, P8–P11, P18–P20 and
P26–P27 after all 20 final primary/downstream checks pass on 2,354 unchanged
source/manifests. Performance-only admission fails. Evidence record
`2026-10-25-research-r19` retains the failed prototypes and adverse costs;
see the [archive ledger](../../docs/evidence-archive.md#follow-on-records).
No release or complete pre-push claim is made.

Native rational cotangents immediately around pi already retain a nonzero
denominator proof. Cold imports could lose it at the -2048 refinement floor.
Import now replays the theorem that, for rational `q != 0` and rational `a`,
neither `sin(q + a*pi)` nor `cos(q + a*pi)` vanishes. Recognition inspects
bounded structure without expanding binary shifts or trusting wire flags.
Postorder admission still checks every child before a parent can cancel it.
Refuted domains remain `ParseError`; unproved domains remain
`UnknownCertificate`.

Contained public probes exposed failures in two intermediate candidates: a
Laurent replay requested roughly 2 EiB for an extreme shift, and structural
import admission alone left later strict consumers panicking. The final
candidate adds a bounded outward-interval proof for trig arguments in [-1,1]
and constructs exact one for shared, retained-nonzero reciprocal products only
after auditing all removed cancellation handles. The optional audit declines
after 32 visits or on incompatible handles. These are local proof limits, not
cumulative arithmetic, heap, stack or cancellation budgets.

Two fresh-process matrices execute 1,106 processes across exact pi brackets
from 32 through 8,192 bits and `i32::MIN` shifted trig/reciprocal graphs. JSON,
CBOR and Value imports feed STRICT sign, checked reciprocal identity and
orientation consumers: 303 previously failing cells become Exact, with no
observed old exact-success loss. An 82,012-byte baseline-native cuboid archive
also reloads with eight independently checked exact corners, exact volume and
unchanged bytes. Invalid/unproved children, zero/cancellation wrappers, scales,
poles and abort/reset remain acceptance cases. Private full suites pass:
Hyperreal 1,396, Hyperlimit 376, Hypertri 214, Hypermesh 295 (seven existing
ignores), and Hyperbrep 669, plus affected strict Clippy, docs and formatting.
The Hypertri addition tests source-buffer identity and policy admission;
caller collinearity assertions remain trusted mathematical preconditions.

Final main validation repeats those full suites and adds Hypercurve (2,633,
35 existing ignores), CSGRS (679, seven existing ignores), Hypercircuit (354),
the original full cylinder matrix, three long successive-operation tests and
full planter. All pass, together with default/all-feature owner and downstream
Clippy, all-feature docs, four-owner WASM release builds, formatting, repository
budget and diff checks. There are 49 default ignores; five hard controls are
explicitly executed. All measured candidate repository inputs match the final
source. Packaged-consumer and complete pre-push matrices remain separate.

Matched frozen native binaries differ in four runtime files. Baseline-only
calibration precedes five pilot and 30 final balanced pairs for import and
construction controls; two complete modeling workflows have eight pairs.
Scalar verification and exact workflow artifact extraction are outside timing;
workflow timers include construction, operations and required validation.
Final runs verify 15,656,040
imports, 13,763,040 constructions and 64 workflows with 32 identical exact
artifact pairs. The 118 protected latency metrics share a Bonferroni 95%
family: 101 upper bounds exceed one, nine metrics are marginally adverse and
three are simultaneously adverse. The 18-Add-node reciprocal decline costs
70.22 -> 200.59 ns in warm medians (paired ratio 2.8556, simultaneous interval
2.6977–3.0228); its warm maximum is adverse too. The shared negative reciprocal
costs 69.18 -> 84.87 ns (ratio 1.2309, interval 1.0914–1.3881). All four workflow
upper bounds exceed one, with no adverse workflow interval. No general speedup
or timing equivalence is established.

Five separate counting-System pairs give identical samples for every protected
allocation counter: 48 of 304 byte/call/live/peak rows decrease, all on the
32-bit pi-bracket imports, and none increases. Retained live/peak measurements
describe complete batches, not an individual-operation heap bound. Native
import/construction/workflow executable files grow 5,176/5,056/5,192 bytes;
runtime source grows 8,831 bytes and 210 lines. New shared reciprocal products
may serialize an exact-one expression; this intentional representation change
is described in [MIGRATIONS](../../docs/MIGRATIONS.md#shared-reciprocal-expression-artifacts).
Imported input wires and the protected unchanged-construction JSON artifacts
are preserved. General import resource bounds, huge-shift fallback kernels,
recursive teardown and packaged-consumer validation remain open.

## Factored compound rotation completion (R18, 2026-10-25)

The retention basis is exact completion under P1–P6, P8–P11 and P17–P20,
with costs disclosed. On the current research stack, the original independently
imported binary64 angles `13.1, 17.3, -13.1, -17.3` reproduce a strict cube-union
failure. Decimal literals are different exact inputs and already complete.
Two captured declining predicates have independent rational-polynomial zero
proofs: opposite products with common factors, then a factored residual reduced
by the existing equal/complementary-angle unit-circle identities.

Only after the original extended expansion declines, the candidate reuses its
completed projections and remaining budget. It retains at most 12 admitted
factors per product and requires a common polynomial factor. If distributing
summands hides a common sum, one fallback preserves those factors. Every factor
and inverse obligation is checked before cancellation. `C * 0 = 0` requires
no nonzero assumption about `C`. A nonzero or unproved residual declines.
Expanded factors and residuals still obey degree 12, 64 terms and 4096-bit
coefficient guards; the 512-node, depth-64, 32-atom and 32,768-charge limits
remain shared, with cancellation and no refunds. Unexpanded products may have
greater total degree. These guards are not operation-wide time or heap bounds.

The broader intermediate variant reduced individual factors without requiring
a common factor. It violated the existing degree-14 decline test and was
removed before timing. That test is unchanged. Five added scalar tests cover
7/12/13-factor boundaries, invalid and unproved inverses, positive/negative
perturbations, distinct trigonometric arguments, exact remaining-work limits,
exhaustion, cancellation and fresh retry. The clean candidate passes 1,381
Hyperreal and 376 Hyperlimit tests, both owner Clippy configurations, five
default downstream-solid tests, the full cylinder rotation matrix and all 20
successive-operation tests, including the six-icosahedron chain.

Both original rotation inputs and 18 fresh axis/family/policy combinations
complete Certified. An independent oracle requires a closed outward cube
boundary on its six half-space planes and exact unit volume. Subtraction
produces canonical empty geometry, consumed by a subsequent strict union.
No intermediate coordinate/sign queries prewarm the original union. The
retained public tests also strengthen both original cases with empty-union
continuation.

All 20 final primary/downstream checks pass on unchanged source: formatting;
owner default and six-crate all-feature/all-target Clippy with warnings denied;
all-feature documentation; full release suites for Hyperreal (1,381),
Hyperlimit (376), Hypertri (213), Hypermesh (295, seven existing ignores),
Hypercurve (2,633, 35 existing ignores), CSGRS (679, seven existing ignores),
Hyperbrep (669) and Hypercircuit (354); downstream Clippy and docs;
the explicitly requested ignored cylinder matrix, three long successive tests
and full planter; four-owner WASM release builds; repository budget and diff
checks. The source inventory contains 2,352 unchanged inputs. This is affected
change validation, not the complete pre-push matrix or a release claim.

Native System-allocator binaries use the same private checkout, target,
toolchain, dependency lock and harness; only three runtime files differ.
No dispatch tracing or task-owned heavy work overlaps timing. Baseline-only
calibration fixes batches before five pilot and 30 final balanced randomized
pairs. Eight cases, both policies, first queries of fresh roots and warmed
queries yield 64 median/maximum-of-seven-batch metrics. Construction, output
storage allocation, verification and drop are outside the scalar timer.
All 227,028,480 timed results are checked; 13,440 outcome rows form 6,720
equal result/receipt/checksum pairs. Shared built-in constants may already be
warm in the fresh-root phase.

Paired log-ratio Student t intervals use marginal 95% and Bonferroni simultaneous
95% across those 64 metrics. Every simultaneous upper bound exceeds 1:
**performance-only admission fails**. Two degree-14 controls are marginally
adverse: strict warm median ratio 1.0481, marginal [1.0033, 1.0949], simultaneous
[0.9674, 1.1355]; approximate cold maximum ratio 1.0815, marginal
[1.0076, 1.1608], simultaneous [0.9499, 1.2313]. Inconclusive simultaneous
intervals are not nonregression evidence. No general speedup is claimed.

Five separate allocation pairs check 17,920 results. Every paired batch has
equal live and peak growth. Only the degree-14 control changes requested
traffic: +2,096 bytes and +68 calls per query under both policies/phases.
Requested bytes include full new realloc requests; batch-normalized peaks are
not individual-query peaks. The native scalar probe file grows 8,888 bytes,
including 7,264 bytes of `.text`.

Eight additional native pairs compare the complete decimal rotation workflow
and six icosahedron unions, each twice per process. All 64 workflows complete;
32 canonical exact artifact pairs preserve coordinate order, triangle indices,
certainty and per-step topology/size receipts. Each coordinate's compact exact
quadratic tower is reloaded and proved equal under strict policy outside timing.
The initial single-quadratic artifact checker failed on the normalized
icosahedron's nested radicals; the corrected checker and failed attempt remain
recorded. Both compared builds enable the same serialization feature.

The four workflow ratios (first/second fresh instances) are 1.0006/0.9954 for
decimal rotations and 1.0063/0.9733 for icosahedron unions. Their separate
four-metric simultaneous upper bounds are 1.1017, 1.0434, 1.0418 and 1.0739;
none proves nonregression. Workflow timing includes construction, operations,
validation and ordinary intermediate drops, excluding final artifact extraction
and final-result destruction. Shared state, including the first artifact
check, may warm the second workflow. This is scoped cost disclosure.

Raw commands, sources, failed variants, captures, proof scripts, samples and
final validation belong to evidence record `2026-10-25-research-r18`.
General rotations, cold large-graph archive continuation, operation-wide
resource bounds, release packaging and the wider research program remain open.

## Retained scalar ownership and rejected layout (R17, 2026-10-25)

**Decision:** retain three regression tests and the ownership evidence. Reject
the private lazy-slot layout; no runtime representation or cache policy changes.
The owner is Hyperreal's rational derived storage and `Computable` evaluation
cache, under P1–P6, P8–P9, P17–P20 and P35–P39. Memory savings cannot override
the protected latency gate.

The original Nano fixture and release options are unchanged. A complete replay
of 373,035,877 Heaptrack records finds 91,877,230 end-live bytes in 1,122,504
blocks at the held report. Exclusive allocation origins include:

| Allocation origin | Bytes | Share |
| --- | ---: | ---: |
| Rational arithmetic/value storage | 33,140,104 | 36.1% |
| Hypercurve | 18,024,416 | 19.6% |
| Rational derived records | 15,567,376 | 16.9% |
| Other Hyperreal scalar work | 12,848,168 | 14.0% |
| `Computable` evaluation cache | 8,490,024 | 9.2% |

The inclusive π-Laurent weight is 19,076,936 bytes (20.8%) and overlaps those
rows. These are allocation origins, not a complete semantic ownership graph.
Rust's pre-exit report snapshot is 91,887,290 bytes; it excludes C allocations
and precedes exit cleanup, unlike the Heaptrack end-live total. The original
376,934,246-byte trace has SHA-256
`171b2ab758a9917d929fce3414930e5d78a2d1d5697dfee1172ce4dd965574be`.

The initial folded-report analyses exhausted storage or output budgets. Their
partial reports do not establish ownership. The replacement decoder consumes the complete trace under external resource
limits, passes held/freed-allocation and malformed-input controls, and matches all 61,335 positive live weights from the official
Heaptrack report. The failed attempts and replay provenance remain recorded.

A separate cache-state census finds 116,924 cells of 72 bytes: 115,931 contain
only an approximation and 993 also contain a quadratic tower. Their 8,418,528
bytes exactly match the cell-allocation origin. No decline-only cell occurs in
the sampled Nano stages. Both repeated runs leave 1,811 approximation-only
cells after local roots drop; this does not bound other retained storage.
Without the census, three full profile repetitions leave 7,026,833,
7,486,201 and 7,604,585 bytes. No plateau, leak classification or heap bound
follows. H20's earlier 208-byte result concerned a different, small-region probe.

The private layout moves only the fourth/fifth rational slots into a lazy
allocation. The main record measures 120 bytes instead of 176; entry capacity,
write order, exact results, square-reduction storage and weak keys are preserved.
The three new tests first pass on unchanged production code. The candidate then
passes 1,376 Hyperreal tests including serialization/domain continuation, 376
Hyperlimit tests, formatting and all-feature/all-target Hyperreal Clippy with
warnings denied. The tests add independent `BigRational` expectations, source
drop with retained outputs and concurrent late publication.

The identical diagnostic benchmark is built sequentially in one private
checkout/target. Both versions complete two profile passes and a full Nano
release. Printed layer statistics, DRC findings, CAM/assembly issue counts and
release blockers match; full release reports 268 findings and six blockers.
These statistics are not an independent full-geometry oracle or the all-board
golden snapshot, which the single-board filter bypasses.

| Diagnostic measure | Baseline | Candidate |
| --- | ---: | ---: |
| First profile report live payload | 91,887,842 B | 87,005,858 B |
| Two-pass profile peak payload | 239,391,612 B | 228,065,324 B |
| Full-release peak payload | 238,265,322 B | 227,423,138 B |
| Full-release requested bytes | 90,485,554,875 B | 88,843,530,931 B |
| Full-release allocation calls | 1,227,927,849 | 1,228,045,484 |
| Full-release post-drop payload | 6,981,505 B | 6,413,473 B |

Requested bytes sum successful sizes, including the full new realloc size;
live/peak values count Rust payload, excluding allocator overhead. Peaks are
cumulative. Diagnostic RSS falls from 287,508 to 274,468 KiB on full release,
but these instrumented runs are not a native latency comparison. Some earlier
baseline diagnostics overlapped other diagnostic work, as recorded.

For native timing, frozen System-allocator binaries share checkout, target,
flags, harness and acceptance tests; only four rational implementation files
differ. No diagnostic allocator or dispatch tracing is present. All task-owned
heavy work finishes before collection. Five pilot pairs precede thirty balanced,
seeded final pairs. Sixteen cases cover primary/secondary/tertiary linear slots,
primary and later unary slots, square reduction, products and wide rationals.
Each protects the median and maximum of seven cold construction/retention
batches and seven warm-query batches: 64 metrics. Batch maxima are tail proxies,
not individual-query percentiles.

The final run executes 892,631,040 timed probe queries and validates 6,720
output rows (3,360 pairs) against independent `BigRational` and Python `Fraction`
expectations. Exact conversions/assertions run outside the timed loops; this is
not a count of individually checked timed results. Geometric paired ratios use
two-sided Student intervals on log ratios, with simultaneous 95% coverage via
Bonferroni over all 64 metrics. The predeclared requirement is every simultaneous
upper ratio bound at most 1, with no slowdown margin or additional sampling.

All 64 upper bounds exceed 1. Three marginal intervals are adverse; only the
last row is simultaneously adverse:

| Protected query | Candidate / baseline | Simultaneous interval |
| --- | ---: | ---: |
| Primary product, warm batch maximum | 1.085016 | [0.968168, 1.215967] |
| Wide late inverse, cold median | 1.055413 | [0.974423, 1.143133] |
| Wide late negation, warm median | 1.046227 | [1.032709, 1.059922] |

The native probe is 10,064 bytes smaller (`.text`: −4,672 bytes). Those savings
and lower Nano payload cannot override the latency veto. No full native Nano,
WASM or deployed-size admission campaign follows that veto. Only the three
tests are copied to primary; all prototype runtime files are restored.

All eight final primary checks pass: formatting; all-feature/all-target
Hyperreal and Hyperlimit Clippy with warnings denied; their docs with warnings
denied; 1,376 Hyperreal tests, 376 Hyperlimit tests and 24 downstream tests;
repository budget and whitespace checks. The recorded Rust source/manifests
remain unchanged throughout validation. This is not a full pre-push or release
validation claim. Raw commands, source manifests, controls, failed diagnostics,
complete trace, census, native samples and the rejection are retained as `docs/evidence/2026-10-25-research-r17` in the
[evidence archive](../../docs/evidence-archive.md), with record SHA-256
`d84deab1807baf7215662ae22f0aa517dbf449fcb139c9391fa3b90c0e00874f` at local commit
`6b9323f1aed17c0397d973cdb80b73541fb3a1d2`. Broader retention, complete geometry/golden
comparisons and internal work/byte/cancellation bounds remain open.

## Imported operand-domain proofs (2026-10-22)

`Real` import now proves the domain of every partial operation in a computable
payload, operands first. This is a correctness change. Before it, import admitted
any opaque operand that bounded rational admission could not refute, and strict
queries on such values gave wrong answers. Probes on `cc0d350d04` decoded
`asin(pi)` and `atanh(pi)` as certified positive, and `NthRoot(sqrt(2) - 2, 3)`
as certified zero. `0 * sqrt(-pi)`, a zero outer scale over `sqrt(-pi)`, and
`z / z` for the hidden zero `z = sqrt(2)*sqrt(2) - 2` were all certified zero.
Sign queries on `sqrt(-pi)`, `acos` of `pi` and `cot(z)` panicked, and queries on
`1/z` or a quantile of `pi` did not terminate. Hyperlimit's strict `orient2`
returned `Decided`, `Exact` for the first four cases, and a Hyperbrep cuboid
archive with forged coordinates validated as a trusted model.

Each condition is decided by one of these routes, in order:

1. an exact rational operand, or a defined exact identity of the node itself
   (`quantile(Phi(r)) = r`);
2. the existing outward-rounded 32-node binary64 filter on the operand;
3. for tangent and cotangent poles, the exact pi-Laurent normal form, which
   proves that an algebraic operand has no pole;
4. the certified sign query `Computable::sign_until(-2048)`, the same floor that
   native `Real` partial operations use.

Release-build decode cost was measured with a temporary counting-allocator
harness: 2,000 decodes per sample, the median of 15 samples per process, and
three alternating baseline/candidate process pairs pinned to CPU 6 of a Ryzen 7
5800X3D. The build used Rust 1.98.1 on a shared host. The values below are
medians of the three process medians.

| Payload | Before ns | After ns | Change | Allocations |
| --- | ---: | ---: | ---: | --- |
| rational 3/2 | 270 | 285 | +5.4% | 4 → 4 |
| pi | 383 | 393 | +2.5% | 6 → 6 |
| sqrt(2) | 853 | 896 | +5.1% | 20 → 20 |
| 1/(pi - 3) | 1,250 | 1,368 | +9.4% | 26 → 26 |
| sqrt(pi) | 473 | 518 | +9.5% | 7 → 7 |
| asin(1/pi) | 484 | 1,730 | +257% | 7 → 49 |
| tan(sqrt(2)) | 650 | 1,017 | +56% | 13 → 27 |
| qnorm(1/3) | 798 | 893 | +12% | 13 → 13 |
| (sqrt(3)/2 + 5/7) pi - 2 sqrt(3) | 1,945 | 2,081 | +7.0% | 39 → 39 |
| sum of sqrt(2..17) | 6,352 | 7,015 | +10.4% | 138 → 138 |
| sin(1) | 498 | 535 | +7.4% | 8 → 8 |

The rational row runs no new code. Its change was -0.1% in the previous run of
the same pair. `asin(1/pi)` is the adverse row: the filter does not enclose
`1/pi`, so both endpoint conditions build a shifted node and refine it.
`tan(sqrt(2))` builds the pi-Laurent form. The harness binary's text grows by
9,268 bytes (+0.49%) and its data by 64 bytes.

Two earlier variants were rejected. The first proved every condition through
`sign_until`, walked the graph with a visited set, and decided poles from the
cosine or sine image. It cost +15% to +387% on the same rows, with up to 53
extra allocations. It also stopped an existing test from completing: an
imported `quantile(Phi(1000))` was still refining `1 - Phi(1000)`, which is
about 10^-217000, when the run was stopped after more than ten minutes. With
the exact identity route that test binary finishes in 4.5 s.

## Extended relation attempt as the last exact sign stage (2026-10-23)

Research project M05 asked whether an embedded number-field descriptor would
decide the zeros that stopped strict Booleans of near-coincident rotations
(`tests/downstream_solids.rs`). It would not: 1/10000 degree is a rational
turn of order 3,600,000, so its cosine has degree 480,000, and the binary64
angle 13.1 degrees is a turn of order 45 * 2^52. A
temporary probe captured the undecided values (157 to 203 nodes) and ran
each normal-form attempt on them. Every attempt declined at a limit, not for
want of an identity: the polynomial attempts at degree 8, the relation
attempt at 8,192 work charges. Raising the limits one at a time decided them:

| Value | Decides with | Declines with |
| --- | --- | --- |
| cylinder rotated by 1/10000 degree about (1, 1, 1) | relation attempt, 24,576 charges | 16,384 charges |
| cylinder rotated by Euler angles `[a, -a, a]` | quotient attempt, degree 12 | degree 10 |
| cube rotated about z by binary64 13.1, 17.3, -13.1, -17.3 degrees | degree 24, 4,096 terms, 4,194,304 charges | degree 16, 256 terms, 262,144 charges |

Raising the ordinary limits to degree 12 and 65,536 charges cost 13.9% more
instructions on the icosahedron union chain, whose 702 normal-form declines
then each ran longer, and nothing elsewhere in the corpus. The kept change
leaves every ordinary attempt as it was and adds
`Real::extended_rational_normal_form`, the relation attempt at degree 12 and
32,768 charges, which Hyperlimit tries only after the radical towers decline.
Both cylinder rotations then complete all three Booleans as certified closed
manifolds, about 2 s each in release against 0.2 s to fail before. The
binary64 compound rotation stayed undecided at that checkpoint. The later
[R18 factoring recovery](#factored-compound-rotation-completion-r18-2026-10-25)
completes that specific workflow without raising those expansion limits.

User-space instructions with and without the stage, in one build (`perf stat`,
release test binaries, four test threads):

| Workload | Without | With | Change |
| --- | ---: | ---: | ---: |
| nine symbolic successive-operation chains, one process each | | | below 0.001% each |
| Hypercurve composed workloads | 1,553.2 G | 1,554.0 G | +0.05% |
| Hypercurve open-path compositions | 875.4 G | 876.0 G | +0.07% |
| Hypercurve stationary fillets | 602.8 G | 602.5 G | -0.05% |
| Hypercurve PCB Boolean regressions | 81.4 G | 83.8 G | +2.9% |
| Hypercurve region Booleans | 29.7 G | 30.0 G | +1.1% |
| Hypercurve region strokes | 14.8 G | 15.3 G | +3.5% |
| Hypermesh Boolean tests | 9.57 G | 9.81 G | +2.6% |
| Hypermesh repeated operations | 0.31 G | 0.31 G | 0.0% |
| csgrs downstream profiles | 36.8 G | 37.0 G | +0.4% |

The stage runs only where every earlier exact stage declined, so no decided
predicate changes its stage or cost; certified corpus chains execute the same
instructions. The added cost is on predicates that end undecided under
`STRICT` or consume the 512-bit terminal under `APPROXIMATE_512`, which the
Hypermesh and Hypercurve test suites exercise on purpose (hidden zeros such
as the angle-addition identity `sin(e + 1) - sin(e) cos(1) - cos(e) sin(1)`).
A decline
costs at most four times the work charges of the ordinary relation attempt.

## Deferred: cross-predicate reuse of pi-Laurent forms (2026-10-23)

Research project S01. `exact_quadratic_surd_parts` expands each fresh
predicate value into its pi-Laurent normal form with a memo that lives for
one call, so shared descendants (arrangement coordinates, plane
coefficients) are expanded again by every predicate that uses them.

**The lead holds on `6d1f6e467c`.** A temporary probe kept, for every
expanded node, the kind of result an earlier root call produced, keyed by a
`Weak` so that no address could be reused. Over the successive-operation
corpus (release, `--untouched`), expansion took 42-67% of the step time of
every symbolic chain, measured around each root call. In the 6-gon, 8-gon,
30-degree and 45-degree chains every root form was atom-free, and 80-85% of
the node visits re-expanded a subtree that an earlier root call had already
completed atom-free; more than 99% of those earlier calls ran in the same
Boolean operation. In the trigonometric chains (16- and 32-gon, 10-degree,
ring, sphere, icosahedron) 91% (10-degree) to more than 99% of the root
forms contain atoms (`sin(pi/8)` and similar nodes), and the atom-free
repeats are mostly single-node subtrees.

**Prototype.** A thread-local cache of atom-free forms (measurement only),
cleared at each Boolean step: lookups and insertions only at shared nodes,
admission of results with at least two node visits from a call that had not
yet met a work or depth limit, a 16 MiB bound with clear-all eviction, and
one node visit charged per hit, so a warm call never visits more nodes than
a cold one. A verification run computed the cold expansion beside every warm
root that used a hit (2.25 million hits over the corpus): warm and cold
always agreed on whether the form was a quadratic surd, and on its parts.
Running the cold recognizer again after every warm decline, as the research
proposed, raised allocation in the trigonometric chains by 13-53% and was
dropped.

User-space instructions for one process per chain (`perf stat`, release,
untouched; repeated runs agreed to 0.05%), against the same binary with the
cache disabled. The compaction columns use the prototype of the change M05
kept, which compacted at two construction sites; the kept version is
measured in hypermesh `PERFORMANCE.md`:

| Chain | Baseline | Operation cache | Per-triangulation cache | Hypermesh predicates only | Compaction (M05) | Compaction + operation cache | Compaction + Hypermesh only |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 8-gon drills | 14.87 G | -52.5% | -42.8% | -3.8% | -43.9% | -51.9% | -46.9% |
| 30-degree cuts | 4.84 G | -52.4% | -39.6% | -5.0% | -46.8% | -53.0% | -49.1% |
| 45-degree cuts | 4.91 G | -55.4% | -42.1% | -4.5% | -51.8% | -57.9% | -53.7% |
| 10-degree cuts | 2.74 G | -5.0% | -4.0% | -0.3% | -2.5% | -4.9% | -2.7% |
| 16-gon drills | 30.37 G | -5.2% | -4.7% | -0.5% | -0.1% | -5.2% | -0.5% |
| icosahedron unions | 20.51 G | +0.8% | +0.7% | +0.4% | +0.9% | +1.5% | +1.1% |

The operation cache also lowered corpus allocation from 45,125 MB to
41,057 MB, but raised the peak live heap of a 6-gon drill step from 0.6 MB to
11.7 MB.

**Why it is deferred.** The research admits only an operation-owned
workspace in Hypermesh's `DecisionContext`, reached through a minimal public
sign entry point. 84-90% of the root expansions, however, come from
predicates that do not pass through Hypermesh's sign and comparison
wrappers, mostly Hypertri's triangulation of each corefined face through
Hyperlimit's `orient2`, segment and comparison predicates, which receive
only a policy (sampled call stacks; Hypermesh's own BVH and segment tests
make up the rest). A workspace
reachable from Hypermesh's own sign and comparison calls ("Hypermesh
predicates only") saves 4-5% alone and 2-3 points after the coordinate
compaction that M05 kept (hypermesh `PERFORMANCE.md`), which captures most of
the same cost without any new API. Reaching the triangulation needs a
workspace in Hypertri's per-operation `PredicateEvaluator` and workspace
variants of about eight Hyperlimit predicates; with the compaction in place
it would save a further 12-16% on the quadratic chains and 5% on the 16-gon
chain. On 2026-10-24 the maintainer decided not to add that API for now; the
design and its contract are kept in [`FUTURE_WORK.md`](FUTURE_WORK.md) for a
later decision, with the measurements above as its evidence.

## Not implemented: filter-first sign preflight (2026-10-22)

The proposal was to try immediate facts, the cached root approximation and
the existing 32-node binary64 filter before `exact_sign` expands a fresh
predicate into its pi-Laurent normal form. The first two already run at the
head of `exact_sign`. Only the filter would be new.

A temporary probe on `5820b364f0` counted every root expansion. At the same
point it also evaluated the filter, which never changed a result. Totals
below are summed over test processes. "Filter decides" means a separated
interval or an exact `[0, 0]`.

| Workload | Expansions | Expansion CPU | Share of user CPU | Filter decides |
| --- | ---: | ---: | ---: | ---: |
| root `successive_operations`, release | 118,906 | 1.38 s | 39% | 0 |
| same, `--ignored` long chains, one thread | 2,312,236 | 32.7 s | 52% | 0 |
| Hypermesh `cargo test`, debug | 152,130 | 12.0 s | 2.2% | 9 |
| Hypercurve composed workloads, boolean, offset and fillet tests, debug | 379,812 | 116 s | 5.6% | 565 |

The lead holds: in the root chains, 99.8% of structural sign walks reach the
expansion, and it is the largest single cost. The existing filter cannot be
the preflight, though. In the root chains it evaluated none of the expanded
graphs, even with an unlimited node budget, because every one contains a node
kind the filter does not enclose. Its 565 decisions are all in the Hypercurve
boolean tests: 0.43% of that binary's 132,820 expansions. They would save 10 ms
of its 5.8 s of expansion time, while the attempts themselves cost 135 ms. No
filter decision disagreed with an expansion result.

The first node outside the filter, in depth-first order, was a shared
constant other than pi and e (such as `sqrt(2)` or `sqrt(3)`) in 63% of the
root-chain cases and 79% of the Hypercurve boolean cases. A trigonometric
node came first in 26% and 4%, and a `Sqrt` or `NthRoot` node in 12% and 16%.
A preflight would first need certified enclosures for those kinds, which is a
separate change to a shared filter. Even then, the 5,192 and 34,150 exact zeros
proved by the root-chain expansions would still pay for the failed filter
attempt first. No preflight was implemented. Raw probe lines were not archived.

## Rejected experiment: iterative node teardown (2026-10-22)

The aim was to remove the recursive-drop abort recorded in
[`FUTURE_WORK.md`](FUTURE_WORK.md). The candidate released operands with
`Arc::into_inner` and queued uniquely owned interior nodes in four inline
slots, with a fallible overflow vector. Shared operands were only decremented.
A child-process regression on a 2 MiB thread exercised an 80,000-term sum, a
shared root, shared interior partial sums and eight concurrent final owners.
It aborted on `3836df74fa` and passed with every variant below. The unique
chain dropped with no scratch allocation, and once its bounded caches were warm
its live bytes returned exactly to their starting total.

Teardown time was measured in release with a temporary harness. Each sample
built 1,024 fresh values outside the timer and timed only the drop of the
batch. Each process took the median of 41 samples, pinned to CPU 6. The table
gives the change in median drop time across three or four alternating
baseline/candidate process pairs. Baselines were 19 ns for `sqrt(2)`, 12 ns
for `1/(pi - 3)`, 88 ns for `(sqrt(3)/2 + 5/7) pi - 2 sqrt(3)`, 145 ns for
`3 sin(pi/18) - 2/5 cos(pi/18)`, 560 ns for `sqrt(2) + ... + sqrt(17)`, and
52–62 ns per level for 1,000- and 10,000-level chains.

| Variant | sqrt(2) | 1/(pi-3) | mesh | rotated | 16 roots | deep, per level |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| always iterative | +129% | +101% | +247% | +201% | +161% | +106% to +119% |
| recursive while a thread-local depth is below 64, payload moved out | +43% | +25% | +57% | +44% | +48% | +104% to +110% |
| as above, leaf test by tag, iterative path out of line | +34% | +28% | +53% | +34% | +34% | +105% |
| as above, payload dropped in place | +20% | +12% | +30% | +23% | +22% | +104% to +108% |
| recursive within 16 KiB of stack below the outermost node drop | +30% | +19% | +29% | +19% | +16% | +100% |

Exact rationals, `pi`, `sin(1)` and drops of shared clones stayed within
noise in every variant: they have no uniquely owned interior node. User-space
instruction counts confirm the last two rows. They were measured with
`perf stat`, and construction was excluded by subtracting a run that leaks the
same values. Per value, `sqrt(2)` went from 490 to 545 and 553 instructions,
the mesh coordinate from 2,246 to 2,590 and 2,552, and the 16-root sum from
9,970 to 11,410 and 11,230.

None of these is kept, because ordinary small-value drops regress
materially. The cost that remains is the bracket on each value's outermost
node drop, plus the doubled per-level cost wherever the iterative path takes
over. [`FUTURE_WORK.md`](FUTURE_WORK.md) records the remaining design, a
construction-time depth hint.

## Shared exact equality facts (2026-10-18)

`Real::immediate_equality` exposes existing rational proofs without constructing
a difference or arbitrary-width cross products. Both returned Boolean values
are certified; `None` is inconclusive. `Rational::eq` shares the same inlined
proof selection and retains its complete cross-product fallback. Borrowed
digit comparisons still depend on input size. This adds no internal work or
heap bound.

The [admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-18-point-equality-facts/README.md)
preserves independent fraction/cross-product oracles, symbolic uncertainty,
all earlier proposals, and every raw cost row. The matched direct Rational
control uses the actual native-build dependency features, Rust 1.98.1, CPU 6
on a Ryzen 7 5800X3D, and B-C-C-B-C-B-B-C process order. Four samples per
implementation retain 4,096 first comparisons, followed by 67,108,864 repeated
comparisons per ordinary family or 262,144 for the full large-coefficient case.
The independent equality oracle runs inside the timed loop.

| Direct Rational family | Repeated median time change |
| --- | ---: |
| Integer | -0.37% |
| Shared storage | +0.54% |
| Decimal | +3.27% |
| Non-dyadic | -2.23% |
| Subrange | -2.54% |
| Superrange | -1.95% |
| Large coefficients | -0.60% |

All four candidate decimal samples exceed all four baseline samples. This
observed regression is accepted alongside the broader Point2 time and
allocation improvements documented in Hypercurve's performance ledger.
Direct-control allocation counts, requested bytes, and live/peak payloads
match in every corresponding row; its executable grows 56 bytes. Every first
traversal and adverse sample remains in the evidence. These allocator-instrumented
observations do not establish uniform scalar or application speedup, statistical
significance, RSS, or a general resource bound.

The unhinted extraction is rejected as-is: ordinary direct Rational repeated
controls regressed about 17–25%. The separately built inline pilot is only
exploratory because transitive dependency features differed. Its results and
initial compile failure remain preserved. The original full-comparison Point2
proposal is also rejected: its large-coefficient case was about 6.7 times slower.

## Unresolved absolute-value evaluation

`sqrt(Square(x))` now approximates `x` once at the requested precision and
takes the integer magnitude. Absolute value is 1-Lipschitz, so this preserves
the existing one-unit approximation bound even when the sign is unresolved.
No node variant, field, public API or serialization format changes. Known-sign
constructor simplifications remain unchanged; the squared intermediate is not
evaluated or cached, and aborted evaluations do not publish a result.

The 2026-09-05 Escardo comparison uses fresh graphs, CPU6-pinned process CPU,
nine alternating-order samples per case, and separate allocation-count runs.
Across 32/128/512/2048-bit demands, unresolved positive/negative examples are
2.68--3.70x faster and allocate49--78% fewer cumulative bytes. An opaque
trigonometric identity perturbed by +/-2^-256 is2.01--2.69x faster once the
request resolves the perturbation; exact zero is effectively unchanged at
2048bits. Ordinary square-root controls are within1.5%, with identical
allocation counts/bytes. Initial short-run noise is excluded from these claims.

The linked serde/oracle driver changes text by-368 bytes, data by0 and BSS
by+384; this is a scoped artifact observation, not a general binary-size claim.
Independent MPFR/exact controls cover coarse requests, both signs, zero,
cancellation, cache history and serde. Two regressions additionally verify
raw-node rational bounds and abort/cache behavior. Raw sources,480 final
timing/allocation rows and the pilot are retained in the workspace's
`exact-real-references/escardo-qualification/` directory.

## Rational equality unification evaluation (2026-09-06)

Delegating rational equality to the existing exact ordering cascade was
evaluated and **not retained**. Reusing its leading-significand bounds removes
duplicate numeric dispatch, but the measured geometry and matrix costs outweigh
the 15-line runtime reduction under the project's priority order. Production
equality remains unchanged; no filter, cache, public API, or compatibility shim
was added.

The final guarded candidate preserved inline identity/sign exits. Three paired
Criterion runs gave the following median-of-mean changes:

| Evaluated case | Change |
| --- | ---: |
| Separated 1024-bit equality | -72.49% |
| Shared-identity equality | -68.42% |
| Close 1024-bit equality | +17.13% |
| Hyperlimit equal-point predicate | -53.14% |
| Hyperlattice fractional matrix inverse | +4.67% |

The complete Hypercurve comparison retained all 88 invocations and 856 lane
records. Selected-fiber replay cost +3.94%; the seven additional native pairs
showed cold conic/cubic contacts +6.96%, candidates +6.00%, and region process
time +1.22%. Both favorable and unfavorable lanes, plus two superseded scalar
variants, remain in the [evaluation checkpoint](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperreal/benchmarks/checkpoints/2026-09-06-rational-equality.json).
The prespecified within-binary whole-process range guard passed; desktop,
frequency and thermal effects remain uncontrolled.

A complete equality-oracle Heaptrack run reduced allocations from 28,247 to
25,495 and requested bytes from 8,218,780 to 7,459,484. Peak/end-live bytes stayed
196,512/1,056. Callgrind instructions fell from 44,947,244 to 42,685,011. These
are whole-test observations, not geometry attribution or ecosystem leak proof.
Final-guarded native text grew 1,088--4,256 bytes across six fixtures; matched-path
UI WASM shrank 2,918 bytes. Lower-priority memory/size observations do not
override the measured performance costs.

The retained additions are one independent cross-product oracle over 110
values (12,100 ordered pairs, two replay passes) and eight equality cases in
`scalar_micro`. Final retained-source validation passes 705 default test
executions plus 1,271 benchmark smoke cases, 827 all-feature test executions,
formatting, and both warning-denied all-target Clippy configurations.
The separate rejected-candidate qualification passed Hypercurve's 1,766
full-feature tests, 1,728 minimal-feature tests (four opt-in tests covered in
full), 37 UI tests, and Hypermesh's 228/229 default/full-feature executions
including every opt-in YeahRight case. Its remaining lint/docs/WASM/fuzz-compile
gates also passed after an approved sandbox retry. No new fuzz campaign or
qualification of the concurrent live Computable drafts is claimed.

## Binary32 export fast path

Exact-rational `Real::to_f32_lossy` now narrows the allocation-free binary64
view at this explicitly approximate IO boundary instead of materializing a
Computable graph and refining it at binary32 precision. When a binary64 view is
already retained, narrowing is reused only if its adjacent binary64 values map
to the same binary32 result; midpoint-adjacent values retain the full fallback.
The binary64-cache build publishes the rational proposal for later rows without
adding storage. Overflow and signed-zero handling remain explicit, and property
tests compare cached and uncached results over 512 generated rationals plus a
retained midpoint regression.

In the 48,384-row CSG adapter corpus this reduced `f32` export from roughly
59.4 ms to 1.04 ms (98.2%) while preserving the finite interleaved row/index
contract used by the HyperMesh boundary. The HyperMesh large-buffer sentinel
records the current direct binary32 conversion cost independently.

## Fuzz coverage

The standalone `fuzz` workspace covers six runtime-bearing public families:

| Target | Exactness and API boundary |
| --- | --- |
| `rational_arithmetic` | Rational construction, every core arithmetic ownership path, inverse/powers, truncation/fraction decomposition, and exact dyadic conversion |
| `real_exact` | Exact Real arithmetic, fused dot/product-sum and dyadic line-intersection kernels, lazy-coordinate canonical boundaries, retained determinant filters, certified facts/comparisons, exact conversion, and serde round trips |
| `real_elementary` | Domain-bearing roots, logarithms, powers, trigonometric, inverse/hyperbolic, normal, error, and gamma-family construction with forced lazy evaluation, plus degree-3--9 root reconstruction and exact-zero certification |
| `computable_approximation` | Direct Computable graph construction, transcendental dispatch, repeatable multi-precision approximation, structural facts, and bounded sign refinement |
| `structural_representations` | All 20 private optimized `Real` certificate forms, every ordered binary dispatch pairing, every public structural kind, and variable-depth shared `Computable` DAGs |
| `string_parsing` | UTF-8 numeric text across integer, fraction, decimal, scientific, resource-boundary, and invalid forms, with `Rational`/`Real` acceptance consistency |

Inputs remain bounded exact rationals. Primitive-float values are requested only
through the explicitly lossy output API and are checked for finiteness, never
used as proof. The live campaign found and fixed a public-contract defect where
`Rational::dyadic_to_f64_exact` debug-asserted on non-dyadic input despite its
`Option` return type; arbitrary non-dyadics now return `None`.

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
CCACHE_DISABLE=1 cargo +nightly fuzz run -s none rational_arithmetic --fuzz-dir fuzz -- -runs=1000 -timeout=10 -max_len=64
CCACHE_DISABLE=1 cargo +nightly fuzz run -s none real_exact --fuzz-dir fuzz -- -runs=1000 -timeout=10 -max_len=64
CCACHE_DISABLE=1 cargo +nightly fuzz run -s none real_elementary --fuzz-dir fuzz -- -runs=1000 -timeout=10 -max_len=64
CCACHE_DISABLE=1 cargo +nightly fuzz run -s none computable_approximation --fuzz-dir fuzz -- -runs=1000 -timeout=10 -max_len=64
CCACHE_DISABLE=1 cargo +nightly fuzz run -s none structural_representations --fuzz-dir fuzz -- -runs=1000 -timeout=10 -max_len=64
CCACHE_DISABLE=1 cargo +nightly fuzz run -s none string_parsing --fuzz-dir fuzz -- -runs=1000 -timeout=10 -max_len=256
```

The `-s none` smoke setting is needed only in ptrace-managed environments where
LeakSanitizer cannot attach. Normal local campaigns should retain the default
AddressSanitizer configuration.

## Representation performance and memory

`benches/real_representations.rs` keeps the optimized `Real` certificate
inventory synchronized with performance measurement. For each of the 20
forms, it measures exact-symbolic construction plus binary64 export, retained
clone/export, and 192-bit certified enclosure. Construction, clone, and export
rows are paired with the equivalent value represented by Rug/MPFR at 192-bit
precision. Those rows compare useful boundaries, but not identical semantics:
Hyperreal retains an exact symbolic value while MPFR retains a fixed-precision
approximation.

`examples/allocation_profile.rs` installs a counting wrapper over the system
allocator and runs the same 20-form inventory through construction, structural
facts, 128-bit certification, binary64 export, inversion, and destruction. It
reports allocation/deallocation/reallocation events, allocated/deallocated
bytes, peak live-byte growth, and retained bytes as CSV. Shared process caches
are warmed before each measured form; retained accelerator storage created by
the measured workload remains visible.

## Rational Path

Current timing anchors:

| Row | Median |
| --- | ---: |
| `construction_speed/rational_one` | 15.5 ns |
| `construction_speed/rational_new_one` | 16.9 ns |
| `borrowed_op_overhead/rational_clone_pair` | 44.3 ns |
| `pure_scalar_algorithm_speed/rational_mul` | 117.5 ns |
| `pure_scalar_algorithm_speed/rational_mul_retained_general` | 10.38 ns |
| `pure_scalar_algorithm_speed/rational_mul_wide_dyadic_cold` | 166.78 ns |
| `pure_scalar_algorithm_speed/rational_add` (retained) | 8.47 ns |
| `pure_scalar_algorithm_speed/rational_sub` (retained) | 9.05 ns |
| `pure_scalar_algorithm_speed/rational_add_wide_dyadic_cold` | 87.78 ns |
| `pure_scalar_algorithm_speed/rational_sub_wide_dyadic_cold` | 87.78 ns |
| `pure_scalar_algorithm_speed/rational_inverse_owned_cold` | 21.13 ns |
| `pure_scalar_algorithm_speed/rational_inverse_retained` | 7.45 ns |
| `pure_scalar_algorithm_speed/rational_neg_owned_cold` | 7.12 ns |
| `pure_scalar_algorithm_speed/rational_neg_retained` | 6.14 ns |
| `pure_scalar_algorithm_speed/real_exact_add` (retained) | 22.78 ns |
| `pure_scalar_algorithm_speed/real_exact_sub` (retained) | 22.58 ns |
| `pure_scalar_algorithm_speed/rational_div` | 595.3 ns |
| `borrowed_op_overhead/rational_add_owned` | 973.5 ns |
| `dense_algebra/rational_dot_64` | 36.8 us |
| `dense_algebra/rational_matmul_8` | 229.8 us |

Relevant path notes:

- Integer identity constructors avoid BigInt conversion and reduction.
- Dyadic denominators use shift-only reduction instead of full gcd.
- The fused exact-dyadic line-intersection kernel still canonicalizes both
  segment parameters for ordering, but its two point coordinates retain the
  exact affine numerator and shared determinant internally. A public
  numerator/denominator view, exact `Real` extraction, formatting, hashing,
  serialization, integer/dyadic query, root, aggregate dyadic specialization,
  or lossy IO view computes one canonical value in the node's existing primary
  cache slot. Sign and exact cross-product comparison need no reduction. The
  `RationalData` allocation remains 88 bytes.
- On Hypercurve's matched 21-sample, 50-iteration star1024 exact-contour row,
  this boundary measured 12.761 ms/operation versus the 13.517 ms clean
  checkpoint (5.6% faster). Three standalone one-operation runs used
  31,288--31,504 KiB peak RSS (31,416 KiB median), effectively flat against
  the 31,336 KiB clean anchor. The star64 dispatch trace recorded 40 fused
  intersections and no coordinate canonicalization during Boolean assembly.
  A 30-second AddressSanitizer `real_exact` campaign completed 85,423 inputs
  without failure after adding fused-intersection equivalence, canonical
  numerator/denominator, and serialization checks.
- Dense exact-dyadic dots align lane products in checked `u128` totals before
  allocating arbitrary-precision magnitudes. Wide aligned sums and shifts fall
  through to the former `BigUint` reducer. Hyperlattice's public vec3 dot fell
  from 453.02 ns to 227.11 ns and vec4 dot from 408.77 ns to 223.75 ns; both
  now beat Numerica 128 at 257.12 ns and 326.88 ns. The sparse vec4 control
  remains 51.45 ns.
- General rational reduction, add/subtract, and product-sum LCM construction
  keep pairs through `u128` in the native binary GCD and dispatch exactly
  mixed-width pairs (one operand through `u128`, one wider) to one full-width
  remainder followed by that native reducer. Balanced wide inputs stay on
  `BigUint`'s binary GCD. Routing balanced wide reductions through the custom
  cross-cancellation algorithm regressed a 500-operation cold-union profile
  from 1.28 s to 1.85--1.90 s. The mixed-width dispatch instead reduced the
  same alternating-input profile to 1.22--1.26 s (roughly 3--4%).
- Reduced dyadics with odd magnitude at most 63 and denominator through `2^63`
  share canonical immutable storage.
- Each product pair retains one exact multiplication result under a weak operand
  key that is queried in both commutative directions. The cache is bounded,
  cycle-free, and ignored by serialization; misses continue through the same exact
  word/BigUint kernels.
- Linear-result admission is adaptive. Storage sharing alone is not arithmetic
  reuse: a one-byte relaxed hint records the first borrowed observation, the
  second result is admitted, and later calls reuse it. An existing product or
  linear cache remains immediate reuse evidence. This keeps cloned one-shot
  operands allocation-light while preserving repeated-pair reuse. The hint fits
  existing `RationalData` padding,
  keeping that allocation at 88 bytes. The lazily allocated arithmetic cache holds
  up to three weak-keyed binary results (sums, directed differences, or secondary
  products) and, for shared values, one reciprocal and one
  opposite-sign result. Unary owners retain their result strongly while reverse
  edges are weak, so repeated division and negation reuse stable identities without
  ownership cycles. Five polymorphic entries leave room for both unary pairs and at
  least two binary results regardless of which operation initializes the box. A dedicated lazy
  slot retains an exact square factor and residual only after repeated
  square extraction is observed, without displacing those arithmetic entries. Sum and
  directed-difference entries can also
  occupy opposite operand caches and remain ignored by serialization. Occupied
  entries are checked before constructing a candidate. Cold wide-dyadic add/sub
  sentinels measured 87.78 ns; cold owned inversion measured 21.13 ns and retained
  inversion 7.45 ns; unique owned negation measured 7.12 ns and retained negation
  6.14 ns.
- Dense exact self-dots reuse those existing bounded product and linear entries
  only after the leading coordinate has already shown borrowed-arithmetic reuse.
  The first evaluation, vectors containing zero coordinates, and equal-but-distinct
  operands retain the aggregate zero-pruned reducer. On Hyperlattice's three-term
  regression sentinel this adaptive route reduced a retained self-dot from
  140.66 ns to 59.50 ns (57.7%) while the cold row remained effectively unchanged
  at 211.16 ns versus 210.75 ns.
- Repeated normalization can give one coordinate two stable product partners: itself
  in the norm and the shared inverse norm in the output. If both operands' primary
  product slots are occupied, one existing polymorphic binary entry now retains the
  secondary product. A single bit in the existing retained-facts byte limits a
  conflicted self-dot to one admission attempt; full boxes then fall back instead of
  repeatedly rebuilding an uncacheable schedule. `RationalData` remains 88 bytes,
  one-shot normalization does not allocate this secondary box, and serialization
  still ignores every accelerator. Integer-radical inversion also reuses the exact
  `Sqrt` class radicand instead of reconstructing an equal rational node, while the
  four-term self-dot uses a balanced sum and canonicalizes the `1 + 1` identity.
  Hyperlattice's retained wide-dyadic normalization sentinel fell from 1.5685 us to
  roughly 0.30 us; public exact-dyadic vec3/vec4 normalization now measures
  516.77 ns/585.67 ns versus Numerica 128 at 590.64 ns/676.71 ns.
- Exact-rational `Real += &Real`, `Real -= &Real`, and `Real *= &Real` replace
  only the rational scale and invalidate the lossy approximation accelerator,
  preserving the existing exact class payload in place. Every build caches a
  borrowed `f64` view in the already-present atomic slot; default-feature exact
  rational clones leave it empty, while `cached-f64-approx` builds copy a
  populated view across those clones.
- When a dyadic denominator product overflows `u128` but both numerators and their
  product fit, multiplication cancels and multiplies those numerators in registers
  before allocating only the final exact result.
- Dispatch tracing records rational temporary construction, reductions, gcds,
  power-of-two common factors, common-factor distributions, and peak operand
  sizes. Matrix regressions should be investigated with those counters before
  changing algebra code.
- Finite binary64 inputs are imported as exact dyadic rationals so
  `hyperlattice` and `hyperlimit` can stay on structural paths.

Goals:

- Keep `rational_one` and `rational_new_one` under 20 ns.
- Keep rational clone pairs under 50 ns.
- Avoid adding gcds to dyadic import and matrix hot paths.
- If rational add/div rows move, inspect dispatch trace counters before
  assuming the operation itself changed.

## Real Path

Current timing anchors:

| Row | Median |
| --- | ---: |
| `construction_speed/real_from_i32_one` | 74.4 ns |
| `construction_speed/real_new_rational_one` | 74.6 ns |
| `construction_speed/real_one` | 75.5 ns |
| `pure_scalar_algorithm_speed/real_exact_mul` | 186.8 ns |
| `pure_scalar_algorithm_speed/real_exact_mul_retained` | 23.03 ns |
| `pure_scalar_algorithm_speed/real_exact_add` | 454.5 ns |
| `pure_scalar_algorithm_speed/real_exact_div` | 664.9 ns |
| `structural_query_speed/pi_minus_three_sign_query` | 34.9 ns |
| `symbolic_reductions/pi_minus_three_facts` | 38.2 ns |
| `dense_algebra/real_dot_36` | 28.3 us |
| `dense_algebra/real_matmul_6` | 153.0 us |

Scalar trig anchors from `hyperlattice`:

| Row | Median |
| --- | ---: |
| `hyperreal/1e30_cos` | 89.3 ns |
| `hyperreal/1e6_sin` | 90.3 ns |
| `hyperreal/1000pi_eps_sin` | 90.9 ns |
| `hyperreal/1000pi_eps_cos` | 91.0 ns |
| `hyperreal/0.1_cos` | 152.7 ns |
| `hyperreal/0.1_sin` | 153.9 ns |
| `hyperreal/1.23456789_cos` | 204.6 ns |
| `hyperreal/1.23456789_sin` | 209.0 ns |
| `hyperreal-rational/1000pi_eps_sin` | 855.4 ns |
| `hyperreal-rational/1000pi_eps_cos` | 861.9 ns |

Relevant path notes:

- `Real::sin` and `Real::cos` keep large exact rationals at the Real layer and
  construct large-rational deferred Computable nodes directly. This is what
  keeps the `1e6`, `1e30`, and f64 `1000pi_eps` rows in the 90 ns range.
- `ConstOffset` values of the form `k*pi + eps` reduce to the rational residual
  before trig. This is the important path for rational `1000pi_eps`.
- `Real::clone` normally rebuilds symbolic computable certificates rather than
  cloning cold payloads, but `ConstOffset` is intentionally cloned because
  rebuilding its cached-pi plus offset tree dominated the rational
  `1000pi_eps` benchmark.
- Exact pi multiples use `SinPi`/`TanPi` certificates where useful. Plain
  rational trig stays in Computable, but now enters owned rational constructors
  to avoid redundant Ratio construction.
- `pi - 3` and similar almost-simple constants are expected to answer sign and
  full structural facts around 35-40 ns.

Goals:

- Keep large scalar trig and f64 `1000pi_eps` rows under 100 ns.
- Keep small scalar trig rows such as `0.1` under 160 ns.
- Bring medium scalar rows such as `1.23456789` below 200 ns without regressing
  large rows.
- Keep rational `1000pi_eps` sin/cos under 1 us.
- Keep exact-rational inverse-sine construction below 200 ns across signs and
  endpoint/mid-domain schedules.
- Any new symbolic class must show wins in `scalar_micro`, `hyperlattice`, and
  `hyperlimit`; otherwise keep the representation simpler.

### Retained rational predicate queries

Repeated geometric predicates can now retain the floating interval for an
exact-rational homogeneous point once and reuse its values and conservative
conversion-error radii across several fixed linear forms. The affine 3D helper
sets the homogeneous weight to exact `1.0` with zero error instead of
reconverting the same rational one for every plane test. A filter that cannot
certify separation still returns `None` and reaches the unchanged arbitrary-
precision product-sum fallback. One-shot callers use the immediate certified
sign API; repeated callers construct the filter and query types directly.

The motivating `hypermesh` paths improved by 2.46--3.03% end to end in matched
on/off release runs. Direct tests cover positive, negative, and boundary-
inconclusive retained queries, as well as the affine exact-one specialization.
A 15-second `real_exact` sanitizer campaign completed 63,207 executions without
a target failure.

The 2026-07-27 migration from lifecycle-named preparation methods to direct
filter/query constructors preserved the retained representation and exact
fallback. Its downstream `hypermesh` gate measured subdivided-cube union at
80.350 ms versus the 80.657 ms baseline; the four cube operations showed no
Criterion regression in the accepted serialized repeat.

### Exact-MSD domain certificates

Exact symbolic values with a unit-magnitude outer rational scale now promote
their certified sign and exact binary MSD into comparisons with one. A positive
value with MSD above zero is provably greater than one; one with MSD below zero
is provably less. The same certificate supplies absolute comparisons for
inverse-trigonometric and inverse-hyperbolic domain facts. Non-unit outer scales
remain unknown because multiplying two exact MSDs can carry into the next
binade; a `3e/8 > 1` regression protects that boundary.

`Real::acosh` consumes the certificate before constructing `x - 1`. In the
cross-crate exact-symbolic `acosh(e)` row, this reduced construction from
997.60 ns to 116.50 ns (88.32%) while the hyperlattice facade still performed
its own preflight. The exact subtraction/refinement path remains active for
uncertified values.

### One-pass rational-turn cosine reduction

Non-tabulated `cos(q*pi)` formerly asked the cosine table to reduce `q`, then
constructed `q + 1/2` and sent that new rational through the complete sine
curve reduction. The cosine reducer now returns either an exact table value or
the canonical signed `SinPi` complement in one visit. The resulting `Real` has
the same outer sign, reduced rational, class, and computable certificate as the
former half-turn identity, so inverse identities and exact equality are
unchanged.

Fresh 100-sample cross-crate Criterion runs measured the exact-symbolic
`pi/7` cosine construction at 486.27 ns before and 201.99 ns after, a 58.46%
improvement. The retained path is 63.44% faster than Numerica 128 at 552.42 ns
and 88.47% faster than Symbolica at 1.7514 us. The direct `Real::cos_pi(1/7)`
sentinel measured 213.00 ns. The exact tabulated control `cos(pi/3)` remained
on its table path at 46.271 ns.

Cross-stack dispatch evidence fell from 14 events to 12. Rational comparisons
fell from three to one, the half-turn addition disappeared, and the trace now
records `pi-rational-direct-sinpi-certificate`. Signed multi-period regressions
compare the complete exact result with `sin_pi(q + 1/2)` and also retain a
finite approximation oracle.

### Signed deferred exact-rational inverse sine

Exact-rational `asin` formerly expanded positive mid-domain and endpoint
inputs into `pi/2 - acos(x)` during public construction. Negative values first
negated the rational, recursively repeated that dispatch, built the same
complement graph, and then added an outer negation. A single signed
`AsinRational` node now retains the input instead. Tiny values still enter the
direct odd series. Mid-high and endpoint magnitudes form the cancellation-safe
acos complement inside the cold approximation kernel and combine its terms
once with two guard bits; smaller non-tiny rationals retain the former
adaptive complement graph on the first cold approximation.

Fresh 100-sample cross-stack construction runs measured exact rational
`asin(0.999999)` at 239.49 ns before and 156.22 ns after (34.8% faster), and
`asin(-0.999999)` at 358.40 ns before and 152.54 ns after (57.4% faster). The
retained rows are 93.9--94.1% faster than Numerica 128 and 98.8% faster
than Symbolica on the same inputs. The direct public `asin(7/10)` sentinel
measured 96.02 ns, with the positive and negative endpoint sentinels at
111.58 ns and 106.43 ns.

Cold p=-96 approximation also improved: the final 100-sample positive endpoint
row fell from 2.0483 us to 1.8843 us (8.0%), while the signed adversarial row
fell from 2.4611 us to 1.9225 us (21.9%). Differential tests compare the new node
with the former explicit acos complement at p=-16, -40, -96, and -256 across
both signs, the 7/8 schedule boundary, direct mid-domain values, the adaptive
3/10 schedule, and endpoint values.
Cross-stack construction traces fell from 14 to 11 events for the positive
endpoint and from 15 to 9 for the negative endpoint; the latter no longer
constructs pi, an acos node, a second rational node, or either negation wrapper.
Sanitizer-backed live campaigns completed 24,241 public Real elementary cases
and 544 direct Computable approximation cases without a failure.

The retained rational residual can also serve directly as the squared argument
of the specialized atan series. Avoiding a wide re-square of the sampled root
reduced the fresh `asin(7/10)` p=-96 cold row from 6.4495 us to
6.0863 us (5.6%). The paired standalone `acos(7/10)` row remained effectively
unchanged at 5.6700 us because it retains the sampled-root schedule that is
faster for that independent entry point.

### Bounded exact-integer exponential powers

Positive exact-integer exponentials from 2 through 256 now reuse the shared
exact `e` constant and build `e^n` by binary exponentiation. The former path
constructed an `ln(2)` quotient, rounded the reduction index, and retained a
large prescaled exponential graph even though the input already identified the
integer power. Zero and one keep their canonical shortcuts; negative integers
and values above 256 retain the cancellation-safe range-reduction fallback.

At p=-128, the 100-sample `exp(128)` cold row fell from 7.0691 us to 4.7178 us
(33.3%). The limit sentinel `exp(256)` measured 6.8843 us, while the adjacent
fallback `exp(257)` measured 12.4353 us. Cross-library construction of the same
exact `exp(128)` expression fell from 3.0952 us on the old graph to 251.06 ns
(91.9%); the retained path is 4.16 times faster than Numerica 128 at 1.0444 us
and 7.60 times faster than Symbolica at 1.9075 us. The exact-rational facade
measured 252.53 ns.

The first binary-power prototype exposed an over-optimistic magnitude estimate
in chained squares and products. Structural MSD estimates are now propagated
through those nodes only when their child estimates are exact, and the square
kernel obtains a certified cached MSD before setting its working precision.
An exhaustive oracle compares every exponent from 2 through 256 with the former
`ln(2)` reduction at p=-40, with deeper p=-128 sentinels at 2, 13, 128, and 256.
Sanitizer-backed campaigns then completed 26,468 public elementary cases and
364 direct approximation cases without a failure.

The regenerated trace reduces `computable/exp_large_rational` from 29 events to
5, records `bounded-integer-e-power`, and removes the old `ln2-range-reduction`
and its rational add, multiply, comparison, and word-result traffic.

### Exact base-two and base-ten logarithm cancellation

`Real::exp2` and `Real::exp10` now expose the existing exact power machinery
with bases two and ten. More importantly, `Real::pow` recognizes the matching
retained logarithm certificates before constructing a generic
`exp(ln(base) * exponent)` graph. For a positive rational `r` and exact
rational scale `q`, it applies the exact identities
`2^(q log2(r)) = r^q` and `10^(q log10(r)) = r^q`. Integer results stay
rational, fractional powers stay algebraic, and nonmatching or opaque
exponents retain the former arbitrary-exponent path.

Matched Criterion runs of the complete `real_exact_exp_log10` group measured:

| Exact construction | Before | Retained | Change |
| --- | ---: | ---: | ---: |
| `2^log2(3)` | 9.260--9.409 us | 101.1--102.6 ns | about 98.9% faster |
| `10^log10(2)` | 6.414--6.525 us | 99.18--100.68 ns | about 98.5% faster |

The old results were generic irrational graphs; the retained results are the
exact rationals three and two, respectively, so the timing win accompanies a
strict exactness improvement. Small exhaustive tests cover 576 positive
rational round trips, signed rational certificate scales, integer and
algebraic exponents, Simple-expression parsing, and a 1,040-case binary64
cross-reference grid. The public API benchmark also compares generic
`exp2(3/4)` and `exp10(3/4)` construction against 128-bit MPFR; those rows are
semantic boundary measurements because Hyper retains an exact algebraic value
while MPFR computes a fixed-precision approximation.

The reverse direction now retains a compact exact certificate for rational
base-two and base-ten powers that are not already rationals or quadratic
surds. Thus `log2(exp2(q))` and `log10(exp10(q))` return the exact rational
`q`; half-integer powers keep their more useful `Sqrt` representation and use
a separate exact inverse rule. The two certificates each carry one `Rational`,
so the guarded `Class` and `Real` layout limits remain 16 and 48 bytes.

This also removes the former generic `pow` construction for those rational
exponents. Matched Criterion runs measured:

| Exact operation | Before | Retained | Change |
| --- | ---: | ---: | ---: |
| `exp2(3/4)` | about 5.36 us | 172.87--175.46 ns | about 96.8% faster |
| `exp10(3/4)` | 5.277--5.365 us | 167.69--171.58 ns | about 96.8% faster |
| `log2(exp2(1/7))` | 419.00--430.95 ns | 82.99--84.79 ns | about 80.0% faster |
| `log10(exp10(6411/4096))` | 752.16--761.45 ns | 87.98--89.12 ns | about 88.2% faster |

The retained results are structural exact rationals, whereas bounded equality
of the former logarithm graphs remained unknown even after 2,048 bits of
refinement. Tests cover 2,080 signed rational inverse round trips, the
`6411/4096` hard exponent, clone reconstruction, base mismatch, exhaustive
private-class JSON/CBOR round trips, layout guards, and the existing numerical
cross-reference grid.

## Computable Path

Current timing anchors:

| Row | Median |
| --- | ---: |
| cached trig/inverse/hyperbolic rows | 37-40 ns |
| `computable_transcendentals/sin_zero_cold_p96` | 34.2 ns |
| `computable_transcendentals/tan_zero_cold_p96` | 34.0 ns |
| `computable_transcendentals/cos_zero_cold_p96` | 75.5 ns |
| `computable_transcendentals/cos_cold_p96` | 1.49 us |
| `computable_transcendentals/sin_cold_p96` | 1.59 us |
| `computable_transcendentals/cos_f64_cold_p96` | 1.70 us |
| `computable_transcendentals/sin_f64_cold_p96` | 1.73 us |
| `computable_transcendentals/sin_1e30_cold_p96` | 2.07 us |
| `computable_transcendentals/cos_1e30_cold_p96` | 2.20 us |
| `computable_transcendentals/sin_1e6_cold_p96` | 2.29 us |
| `computable_transcendentals/cos_1e6_cold_p96` | 2.30 us |
| `computable_transcendentals/tan_cold_p96` | 3.38 us |
| `computable_transcendentals/exp_large_cold_p128` | 4.72 us |
| `computable_transcendentals/asin_cold_p96` | 6.09 us |
| `computable_transcendentals/acos_cold_p96` | 5.67 us |
| `computable_transcendentals/acosh_cold_p128` | 9.47 us |

Relevant path notes:

- Large exact-rational sin/cos/tan use deferred nodes with direct half-pi
  residual arithmetic rather than constructing a generic reduced expression
  graph.
- Medium exact rationals use direct `pi/2 - r` residual nodes for sin/cos and
  cotangent complement nodes for tan.
- Public `Real::cot`/`cot_pi` use exact rational-turn and inverse-atan rewrites,
  then retain the cached `cos(x)/sin(x)` graph for generic refinement after one
  centralized sine nonzero decision. A direct `PrescaledCot` prototype was
  rejected because it refined up to 74% slower at 1,024 fractional bits on the
  sampled nontrivial inputs; `tan(x).inverse()` was also rejected as the
  public definition because it incorrectly rejects the valid zero at odd
  half-pi turns. In the retained paired Criterion rows, `cot(atan(2))`
  constructs exactly in 41.15 ns versus 1.354 us for the quotient control and
  4.257 us for inverse-tangent composition. Cold `cot(2^-10)` at p=-256 takes
  9.172 us versus 7.838 us and 10.207 us for those controls respectively; the
  modest policy overhead buys exact pole/uncertainty semantics and exact
  inverse-trig images. A counting-allocator replay (input construction excluded)
  measured exact `cot(atan(2))` at 3 calls/456 bytes versus 20/2,176 for the
  quotient and 37/3,272 for inverse-tangent composition. For the cold p=-256
  tiny row, the retained path used 152 calls/6,888 bytes versus 148/6,624 and
  164/8,192 respectively. A same-source clean release comparison measured the
  public API at +7,818 bytes in the rlib (+0.11%) and +2,827 aggregate text
  bytes (+0.20%), with no data or BSS increase.
- Small exact rationals now use rational-backed prescaled trig nodes so
  construction avoids a child Ratio node. The approximation dispatcher
  materializes the same rational input only when digits are requested.
- Scaled inverse-trig compositions use a conservative exact upper bound in pi
  units through rational products, sums, binary shifts, and admitted asin/acos
  ranges. Arguments certified within `[-pi/2, pi/2]` enter the prescaled kernel
  without calling `approx(-1)` merely to choose a reduction path.
- Cached approximation rows are intentionally very sensitive to code layout.
  During optimization, keep helper functions away from the middle of hot
  `sin`/`cos`/`tan` kernels unless the low-level numerical benches prove there
  is no regression.
- Dispatch trace path names to watch: `large-rational-deferred`,
  `medium-rational-half-pi-rewrite`, `structural-small-prescaled`,
  `integer-pi-plus-rational`, and `generic-half-pi-reduction`.
- The Payne--Hanek principle that only the low quotient bits and reduced
  residual matter is also applied to the narrow exact-rational interval
  `7/2 <= |x| <= 39/10`.  That interval certifies a nearest half-pi multiple
  of `+/-2` without approximating pi.  The former slow offender
  `tan(3 + 190/219)` fell from 11.34 us to 3.29 us at p=-96 (about 71%).

Goals:

- Keep cached rows below 45 ns and zero rows below 80 ns.
- Keep cold sin/cos baseline around 1.5-1.6 us and avoid widening the
  sin/cos gap.
- Bring large exact-rational cold sin/cos closer to 2 us or below.
- Reduce tan cold paths toward 3 us without changing pole behavior.
- The biggest remaining low-level targets are inverse trig and hyperbolic
  cold paths: `acos`, `asin`, `atan`, `acosh`, and `asinh`.

### Bounded outward binary64 sign filter

Current Hyperlattice traces supplied the trigger that the historical
exactCore filter corpus did not: symbolic 3x3 and 4x4 matrix dispatch repeatedly
entered arbitrary-precision sign refinement and made two attempts before
deciding at p=0. The retained implementation is independently derived rather
than a port of exactCore's value/op-index heuristic. After exact signs, caches,
and structural bounds are exhausted, `Computable::sign_until` tries an
on-demand interval evaluation with a hard 32-node budget.

The supported surface is deliberately narrow: small exact integers and
rationals whose words convert exactly to binary64, independently MPFR-checked
adjacent enclosures for e and pi, negate, normal binary offsets, inverse,
square, add, multiply, and the existing fused three-term linear form. Each
rounded addition, multiplication, or division endpoint is expanded by one
representable value. Overflow, a reciprocal interval containing zero,
unsupported nodes, oversized words, scales outside the supported range, and
budget exhaustion all return `None` to the unchanged arbitrary-precision
path. The decision threshold `2^p` is assembled directly from IEEE-754 bits,
including subnormal thresholds, and a sign is accepted only when the whole
interval lies beyond the caller's same precision band. Thus the filter cannot
silently make `sign_until(0)` stronger; for example,
`pi - 103993/33102` remains unknown at p=0 and certifies at p=-64.

No field was added to the 56-byte node, and the evaluator allocates no scratch
storage. A successful interval is an exact sign certificate and can use the
existing packed fact word; an inconclusive interval retains nothing. MPFR
constant containment, every supported wrapper, the 32-node cutoff, 10,000
deterministic `a*pi + b*e + c` cases checked against independently separating
p=-256 approximations, and generated mixed-expression fuzz traffic guard the
proof boundary. Dispatch rows separately require `binary64-filter-sign` for
the p=0 mixed and p=-64 close hits and ordinary `precision-refinement` plus
`unknown` for the p=0 close fallback.

An alternating same-process A/B harness, with named constants prewarmed and
fresh graphs for every query, measured the mixed p=0 query at 938.26 ns without
the filter versus 198.58 ns retained (-78.8%), and the close p=-64 query at
1,122.29 versus 325.20 ns (-71.0%). Including construction and destruction,
the same cases fell from 989.74 to 435.30 ns (-56.0%) and from 1,686.93 to
951.07 ns (-43.6%). The deliberately inconclusive close p=0 control measured
626.60 versus 637.04 ns for the query (+1.7%) and 1,200.76 versus 1,248.83 ns
end to end (+4.0%). Across two alternated runs, an unsupported sine-difference
query ranged from neutral to +2.3%; its fresh end-to-end movement changed sign
between runs and was not repeatable.

Successful mixed and close queries reduce measured allocations from 8 calls /
536 bytes and 7 / 448 to 2 / 264 in both cases. The close p=0 fallback remains
5 / 400 in both builds, and the unsupported fallback remains 6 / 488. At the
downstream workload boundary, final-code Hyperlattice runs put the symbolic
matrix3 sign-refinement mean at 4.0162 us versus the 5.6095 us baseline
(-28.4%), and matrix4 at 9.6327 us versus 11.416 us (-15.6%); their
construction-only controls remain statistically unchanged at 2.7488 and
8.0610 us. A same-source
default-release comparison isolates 13,188 rlib bytes (+0.19%) and 4,024 text
bytes (+0.29%), with unchanged data, BSS, and public layouts.

The complete default/all-feature Hyperreal matrices pass 605/685 library
tests plus every target and benchmark smoke. Formatting, strict all-target
Clippy, warning-denied rustdoc, fuzz-bin compilation, both release builds, and
a 10,000-run sanitizer-backed Computable campaign pass; that campaign reached
4,575 coverage points and 15,776 feature edges. Hyperlattice, Hyperlimit,
Hypersolve, and Hypertri pass their default and all-feature/all-target matrices.
Hypercurve was excluded at the user's direction during concurrent editing.

### Bounded algebraic-zero separation and explicit small roots

The archived exactCore `RootBounds.h` suggested revisiting equality of closed
radical expressions, but its implementation was not transferred: it carries
stale/uninitialized fields, unchecked exponent arithmetic, incorrect rounding,
and a broken forwarding path. Hyperreal instead uses an independently derived
on-demand certificate. It represents a supported value as `alpha = beta/q`,
where `beta` is an algebraic integer, and retains upper bounds `Q` and `H` for
`log2(q)` and every conjugate magnitude of `beta`. If `D` bounds the containing
field degree and `alpha != 0`, the algebraic norm is a nonzero integer, giving
`|alpha| >= 2^-(Q + (D-1)H)`. An approximation within one scaled unit at
`p <= -(Q + (D-1)H)-2` therefore proves exact zero when its magnitude is at
most one.

The analysis is local to an unresolved sign query and adds no field to the
16-byte `Computable` handle or 56-byte node. It supports exact rational leaves,
negation, addition, multiplication, normal binary offsets, squares, square
roots, positive bounded-degree roots, inverses whose child is already proved
nonzero, and the fused three-term linear form. Rational roots of the same
degree use an exact bounded multiplicative-dependency test, which keeps
Ramanujan-style related radicals from inflating the field-degree product. Hard
limits are 256 visited nodes, 16 root generators, field degree `2^20`, log
bounds `2^17`, 4,096 dependency combinations, and 4,096-bit dependency
operands. Overflow, unsupported nodes, or any exhausted limit fail closed.
Ordinary values pay no metadata work if they separate before 64 bits; a
shallower negative caller floor triggers the analysis only after ordinary
refinement exhausts that floor. A proved target caps the next refinement and
the caller's floor is never crossed.

Positive non-perfect `Real::root_n` degrees three through nine now retain one
explicit `NthRoot` node. Its integer kernel asks the radicand at `n*(p-4)`,
encloses the scaled root between floor/ceiling integer nth roots of the child
interval, and rounds the midpoint once. Degree ten and above retain the prior
exp/ln representation. Modest rational powers with denominators three through
nine reuse the explicit root plus logarithmic repeated squaring. The new serde
variant is appended after every preexisting variant, preserving old JSON/CBOR
encodings byte for byte, and deserialization rejects degrees outside the
constructor's 3--9 invariant.

The exact separation bounds for the two archived Ramanujan identities and Many
Digits C10 are 85, 376, and 70 bits. All three formerly returned `Unknown` after
2,048-bit refinement; they now return exact zero and stop near their proved
thresholds. Alternating same-process source-matched A/B measurements, including
fresh construction, report:

| Operation | Prior representation | Retained representation | Change |
| --- | ---: | ---: | ---: |
| Construct `root_n(17,5)` | 3.856 us | 152.41 ns | -96.05% |
| Fifth-root interval, p=-128 | 11.378 us | 3.019 us | -73.47% |
| Fifth-root interval, p=-2048 | 339.843 us | 113.411 us | -66.63% |
| Ramanujan one sign, floor -2048 | 5.242 ms (`Unknown`) | 36.542 us (`Zero`) | -99.30% |
| Ramanujan two sign, floor -2048 | 3.802 ms (`Unknown`) | 133.624 us (`Zero`) | -96.49% |
| Many Digits C10 sign, floor -2048 | 3.810 ms (`Unknown`) | 44.869 us (`Zero`) | -98.82% |
| Close nonzero eighth-root sign, floor -64 | 17.676 us | 5.813 us | -67.11% |
| Unsupported near-sine fallback, floor -64 | 4.402 us | 4.422 us | +0.45% |

The p=-128 root interval drops from 147 allocations/7,792 bytes to 74/5,080.
Ramanujan one drops from 25,462 allocations/4,333,496 bytes to 611/29,720, and
C10 from 18,218/3,085,320 to 771/53,312. The p=0 unsupported control is neutral
within run noise. In alternating matched runs, the deliberately unresolved
near-sine p=-64 control added 0.45--4.2% (at most about 0.19 us) with unchanged
allocations, bounding the cost of attempting and rejecting unsupported metadata.
Permanent `computable_algebraic_roots` Criterion rows and
dispatch rows preserve construction, p=-128/p=-2048 intervals, the degree-ten
fallback, ordinary nonzero separation, all three exact-zero identities, and
the unsupported fallback. A cap probe found degree nine faster than exp/ln by
45.3% at p=-128, 10.6% at p=-2048, and 89.0% at p=-32768; degree ten was
14.1% slower at p=-2048, establishing the retained cutoff. Broader nested
composite-root prototypes were removed after representative medium-precision
regressions reached 65--216%. MPFR tests cover degrees three through nine across
integer, rational, and `2^+/-2048` radicands through p=-1024; exact dependency,
inverse, tiny signed perturbation, resource-cap, serde-forgery, public rational
power, and archived-identity tests guard the proof boundary.

The implementation cost is measured rather than hidden. Relative to the exact
pre-change source snapshot, production `src` code adds 522 lines and removes 6.
A same-name clean default release grew the rlib by 173,040 bytes (2.452%); summed
object sections grew by 20,568 text bytes (1.467%) and 96 data bytes, with no BSS
change. With all features, the rlib grew by 166,896 bytes (1.606%), while summed
sections grew by 33,772 text bytes (1.651%) and 168 data bytes, again with no BSS
change. No public or private scalar layout changed. The source and binary costs
are retained because they buy exact-zero completeness plus the large time and
allocation reductions above; the slower broader composite-root prototypes were
not retained.

Final validation passes 609 default and 689 all-feature library tests, both
complete all-target matrices, formatting, strict all-target Clippy, warning-
denied rustdoc, default/all-feature release builds, every fuzz-target build, and
sanitizer-backed `real_elementary` and `computable_approximation` campaigns. The
AddressSanitizer campaigns replayed 2,712 and 1,192 executions without a finding,
reaching 10,021/30,225 and 6,160/21,873 coverage points/feature edges; leak
detection alone was disabled for the ptrace-managed environment. Hyperlattice,
Hyperlimit, Hypersolve, and Hypertri pass default and all-feature/all-target
matrices, strict all-feature Clippy, warning-denied rustdoc, and all-feature
release builds. Hyperlimit's exhaustive private-node crossing inventory now
includes `NthRoot`; Hypersolve's quotient-ring regression separately guards the
newly decidable radical identity and an unsupported trigonometric-zero control.
Hypercurve was excluded at the user's direction during concurrent editing.

### Retained asinh series crossover

The exact-rational asinh dispatcher formerly sent every value with binary MSD
`<= -1` through the direct Taylor recurrence. That includes the whole
`[1/2, 1)` binade, where convergence becomes progressively slower. The retained
threshold limits the series to MSD `<= -2`; larger subunit rationals use the
existing cancellation-safe
`ln1p(x + x^2 / (sqrt(1 + x^2) + 1))` transform. Both paths remain exact
Computable graphs and round only at the requested approximation precision.

Paired 100-sample Criterion runs at 128 bits measured:

| Input | Series control | Retained `ln1p` path | Change |
| --- | ---: | ---: | ---: |
| `asinh(1/2)` | 6.866 us | 6.355 us | 8.36% faster |
| `asinh(3/4)` | 16.344 us | 4.695 us | 71.18% faster |

The new three-quarters sentinel guards the crossover and its exact
`asinh(3/4) = ln(2)` value. Construction tracing now records
`near-zero-ln1p-transform` for the mid case while the tiny case retains
`exact-small-rational-series`. The complete all-target/all-feature gate, strict
Clippy, and warning-denied documentation passed. The Computable approximation
and public Real elementary fuzz targets each completed 1,000 sanitizer-backed
runs without a failure, reaching 4,254 and 6,355 coverage edges respectively.

Two inverse-trig follow-ups were measured and fully removed. Routing the
`acos(7/10)` square-root residual through the generic Computable atan graph
raised the paired asin/acos rows from 5.954/5.689 us to 7.787/7.466 us
(30--31% slower). Explicitly reducing that graph around the cached
`atan(1/2)` anchor still measured 7.632/7.537 us. The direct
`atan_sqrt_rational_small` kernel therefore remains the correct schedule for
this exact-rational range.

Negative rational acos values now use the retained `pi - acos(|x|)` node over
their complete domain instead of expanding mid-range values through nested
half-pi/asin identities. A stack regression composes both positive and negative
rational acos phases with exact gear-like carrier and rolling-angle scales,
then constructs and evaluates all corresponding sine/cosine coordinates. This
keeps the representation exact and bounded without a binary floating-point
probe or recursive constructor expansion.

## Reference Audit (2026-07-15)

This audit read every work in the README reference list, mapped each proposed
mechanism to the implementation, and retained code only when a focused trace,
benchmark, and correctness test supported it.

| Reference | Transferable mechanism | Result in hyperreal |
| --- | --- | --- |
| Bareiss (1968) | Exact division and fraction-free elimination keep intermediate coefficients integral. | Already reflected in delayed rational reduction and product-sum aggregation.  General elimination is outside this scalar crate. |
| Boehm et al. (1986) | Precision-driven functional exact reals, cached best approximations, variable-precision Newton steps, and balanced expression trees. | The representation, approximation cache, and Newton kernels already follow the paper. A later scaling audit retained thresholded balanced symbolic sums without changing the previously rejected short-sum path; balanced exact iterator products are also retained. Details follow. |
| Boehm (2020) | Separate terminating approximate comparison from potentially divergent exact comparison; preserve symbolic facts and cached recursive approximations. | Existing structural facts, bounded refinement, exact float import, explicit lossy export, and cached `Computable` graphs cover the applicable API.  A fixed rational-size cap would change exact-rational extraction semantics and was not adopted. |
| Brent (1976) | Variable-precision Newton iteration and high-precision AGM/Landen elementary functions. | Newton reciprocal and square root are already variable precision.  AGM was not introduced because the paper itself notes that conventional kernels win at modest precision, which is the measured regime here. |
| Brent--Zimmermann (2010) | Staged argument reduction, `ln1p` symmetry, binary splitting, and asymptotically fast pi/functions. | Existing trig reduction, the `x/(2+x)` logarithm transform, Newton kernels, and binary-split exponential cover the useful mechanisms. Binary-split Chudnovsky pi was subsequently retained after an exact 120,605-bit argument exposed the high-precision bottleneck; details below. |
| Johansson (2015) | Table-based argument reduction plus rectangular splitting shortens medium-precision elementary-function series while retaining rigorous error bounds. | Retained a minimal exact-rational `atan(2/3)` table point assembled from the existing pi and `atan(1/5)` caches.  The representative interval sweep improved by 24% at 32 bits, 30% at 96 bits, and 41% at 256 bits; a larger table and rectangular splitting remain unjustified at the current operand sizes. |
| Middeke--Jeffrey--Koutschan (2021) | Predict systematic common row/column factors in fraction-free matrix decompositions. | No LU/QR decomposition exists here on which to attach the three-entry factor predictor.  Rational aggregation already shares denominators and strips dyadic/common factors. |
| Odrzywolek (2026) | Lower elementary expressions to the binary `exp(x)-ln(y)` operator. | Rejected for this runtime: lowering expands the graph and imports complex principal-branch and infinity semantics absent from this real-only API. |
| Payne--Hanek (1983) | Reduce huge trig arguments using only the quotient bits and residual bits that affect the result. | Retained as an exact narrow-sector certificate for the promoted tangent tail; measured result below. |
| Shewchuk (1997) | Floating filters followed by adaptive nonoverlapping expansions and exact fallback. | Conservative f64 filters plus retained exact-word and arbitrary-precision fallbacks already provide the profitable first and final stages.  Expansion stages remain a cross-stack candidate only if near-degenerate traces show exact fallback dominates. |
| Smith--Powell (2011) | Avoid pivot normalization until the end of Gauss--Jordan elimination. | Consistent with delayed division, but the crate has no row-reduction API.  Adding one would be a new subsystem, not a local optimization. |
| Yap (1997) | Exact decisions may use approximations; compile recurring expressions, carry error bounds, and drive precision from the root. | This is the architecture of `Real`/`Computable` structural graphs, certified approximations, and predicate filters.  Algebraic root isolation and geometric-object packages belong above this scalar substrate. |

### Retained experiment: certified tangent sector

The promoted slow-offender trace identified `tan(3 + 190/219)` as repeatedly
entering generic half-pi reduction.  The interval
`7/2 <= |x| <= 39/10` lies strictly between `3*pi/4` and `5*pi/4`, so the
nearest half-pi multiple is exactly `+/-2`.  A rational comparison now proves
that sector before approximation and reuses the already-computed exact
magnitude classification.

| Case, p=-96 | Before | After | Result |
| --- | ---: | ---: | ---: |
| `tan(3 + 190/219)` | 11.34 us | 3.29 us | -71% |
| `tan(-(3 + 177/200))` | about 11 us | 3.22 us | same certified path |
| `tan(-(5 + 15/187))` | about 7.6-7.8 us | 7.84 us | unchanged sentinel |
| `tan(-(7 + 5/6))` | about 5.4 us | 5.41 us | unchanged sentinel |

The dispatch trace must contain `near-large-rational-deferred`,
`large-rational-direct-quotient`, `fixed-half-pi-multiple-2`, and
`quarter-pi-large-rational` for the positive target, with no generic fallback.
The numerical cross-reference test covers both signs and the inclusive upper
boundary.

### Retained experiment: thresholded balanced arbitrary-length Real sums

Boehm et al. suggest balancing long addition trees. The first experiment used
a full pairwise tree for only 64 symbolic square roots. It increased
construction from 5.87 us to 14.17 us and construction-plus-`to_f64_lossy`
from 32.74 us to 118.87 us, so that implementation was correctly removed.

A later exactCore thesis audit supplied large-sum results and prompted a
scaling check. The rejected experiment had measured below the crossover:
every binary `Computable::Add` requests two child guard bits, so a sequential
1,024-term sum drives its earliest leaves roughly 2,000 bits deeper than the
root request. The retained reducer activates only when an iterator's lower
size hint proves at least 256 terms. It carries adjacent partial sums through
logarithmically many slots and combines the occupied slots from oldest to
newest. Short and size-unknown iterators keep the former sequential fold. A
homogeneous rational or symbolic prefix collapses in place before balancing;
if the complete input shares one basis, no tree is built.

The permanent Criterion rows construct fresh square-root children outside the
timed sample so cache warming cannot turn later samples into a different
workload. On 1,024 terms, a matched rerun measured sequential construction at
113.14 us and balanced construction at 234.68 us, an explicit 107.4%
construction-only cost. Cold construction plus binary64 approximation fell
from 5.603 ms to 2.070 ms, a 63.1% reduction or 2.71x speedup. The 64-term
construction guard remained statistically unchanged at 6.56 us. In an
isolated five-run scaling
probe, 4,096-term construction plus first approximation fell from 82.75 ms to
8.25 ms, about 90.0% or 10.0x.

A separate 15-round alternating threshold probe rebuilt cold children outside
each timed interval and measured two evaluations per round. At the exact
256-term activation boundary, sequential versus public construction plus first
binary64 approximation was 715.9 versus 481.8 us (-32.7%). The corresponding
512-term values were 1.897 ms versus 0.948 ms (-50.0%), and 1,024 terms were
5.721 ms versus 1.918 ms (-66.5%). Counts through 255 retain the identical
sequential implementation and were neutral within run noise. The boundary
therefore pays its roughly 2x construction-only cost only where end-to-end cold
evaluation already wins materially.

An adversarial exact-rational probe caught an early balanced version regressing
1,024-term construction from 25.8 us to 655.3 us. The homogeneous-prefix path
removed that regression. Permanent matched Criterion rows now measure the
former sequential fold at 20.71 us and the retained aggregate at 16.12 us, a
22.2% reduction. A 1,024-term exact oracle covers all four owned and borrowed
aggregate entry points.

Final diff reconciliation found that the first generic reducer cloned every
long owned input before consuming it. Separate owned and borrowed front ends
now move owned values directly, keep short borrowed iteration clone-free, and
clone borrowed values only after balancing is selected. Paired permanent
Criterion rows reproduce the former extra clone at 225.353 us and measure the
move-preserving path at 134.630 us, a 40.3% reduction. A structural 1,024-term
square-root test proves that all four aggregate entry points retain one scaled
symbolic basis.

A counting allocator measured construction plus first 64-bit certification.
At 1,024 terms, allocation calls fell from 50,372 to 26,701, allocated bytes
from 3,982,712 to 1,171,920, peak live growth from 617,568 to 431,664 bytes,
and retained bytes from 584,728 to 431,352. At 4,096 terms, calls fell from
276,769 to 108,145, allocated bytes from 53,312,136 to 4,739,184, peak growth
from 6,207,952 to 1,743,816 bytes, and retained bytes from 6,076,736 to
1,743,264.

An independent 384-bit integer-square-root oracle brackets every term of a
257-square-root sum and checks the certified 256-bit result interval through
`sum_owned`, `sum_refs`, and both iterator `Sum` implementations. The default
release rlib grew by 47,578 file bytes (0.68%): loadable text grew 12,173 bytes
(0.88%), data 16 bytes, and BSS did not change. These values come from
sequential and retained builds at the same temporary source path after the
owned-path refinement. Public scalar and node layouts are unchanged.

### Retained experiment: balanced exact iterator products

The exactCore Core2 `sumProd` corpus contrasts a left-associated Wallis product
with an aggregate product. Its harness has no numerical oracle and its signed
`4*i*i` term overflows above 23,170, including the default 100,000-term run, but
the expression-shape question transfers cleanly when the factors are constructed
as exact `Rational` values.

`Rational` and exact rational-backed `Real` now implement owned and borrowed
`Iterator::product`. Exact factors are reduced in balanced 512-factor chunks;
chunk products enter a binary-carry tree, so a streaming caller retains at most
one chunk plus logarithmically many partial products. Empty and all-one inputs
return one, a single owned factor is returned directly, zero still consumes the
complete iterator, and mixed symbolic `Real` factors retain their established
left-fold order after the balanced exact prefix.

The permanent Criterion group constructs fresh factors outside every timed
sample so bounded operand-product caches cannot turn later samples into cache
hits. On the 1,000-factor Wallis corpus, isolated 100-sample runs measured:

| Operation | Mean | 95% interval | Versus rational left fold |
| --- | ---: | ---: | ---: |
| borrowed rational left fold | 56.668 ms | 56.417-56.937 ms | baseline |
| owned `Rational::product` | 1.667 ms | 1.659-1.674 ms | 97.1% faster / 34.0x |
| borrowed `Rational::product` | 1.654 ms | 1.643-1.666 ms | 97.1% faster / 34.3x |
| owned exact `Real::product` | 1.686 ms | 1.676-1.696 ms | 97.0% faster / 33.6x |

A counting-allocator probe also compared the retained 512-factor hybrid with a
full in-place balanced tree. At 1,000 factors, peak live growth fell from
176,168 to 90,280 bytes while staying within about 2.2% of the full-tree
Criterion mean. At 10,000 factors it fell from 1,760,168 to 103,320 bytes
(94.1%); requested allocation
volume was 257.73 MB, versus 123.40 GB for the sequential product. The measured
10,000-factor end-to-end run was 57.78 ms versus 14.99 s for the left fold, and
both produced exactly equal 39,991/39,990-bit numerator/denominator results.
Regression tests cover owned and borrowed identities, signs, zero with complete
iterator consumption, odd trees, the 511/512/513 chunk boundaries, a 777-factor
tail, exact Wallis equality, and mixed symbolic order.

A matched minimal release probe switched only between the balanced `Product`
call and the former left fold. The retained path added 12,544 file bytes and
10,524 text bytes, with 104 additional data bytes and 2,424 fewer BSS bytes
(`size` total +8,204 bytes). This is a bounded code-size cost for the public API,
34x measured speedup, and allocation-volume reduction; no scalar layout changed.

### Retained experiment: exact square-factor screens

Exactly imported binary64 vector coordinates are dyadic rationals, so their squared norm
often has a denominator that is a large power of two. The former rational
square extractor repeatedly divided that denominator by four and issued
separate arbitrary-precision remainder probes for every small square factor
and fixed residual divisor. Those probes dominated exact square-root
construction even though the input shape was simple.

The retained extractor splits a large power-of-two exponent in constant time.
For other large integers it first applies exact quadratic-residue screens
modulo 64 and 63, then shares one remainder across the small square factors
and one across the fixed divisor schedule. The screens only reject residue
classes that no integer square can occupy; factor extraction and canonical
residual reconstruction remain exact. Exhaustive roots through 4096, large
power-of-two exponents, and every scheduled factor have dedicated regression
coverage.

| Workload | Before | After | Result |
| --- | ---: | ---: | ---: |
| exact dyadic vector-norm radicand | 2.097 us | 432.04 ns | 79.4% faster |
| Hyperlattice `vec3 magnitude` | 3.067 us | 798.41 ns | 74.0% faster |
| Hyperlattice `vec3 normalize` ledger | 5.30 us | 3.30 us | 37.7% faster |
| Hyperlattice `vec4 magnitude` ledger | 2.64 us | 832.44 ns | 68.5% faster |

An eager full perfect-square test and a specialized three/four-term
sum-of-squares API did not improve the end-to-end rows, so both experiments
were removed. Sanitizer-backed nightly fuzzing completed 774,516 rational
arithmetic cases, 93,237 exact-real cases, and 35,767 elementary-real cases
without a failure. Dispatch tracing distinguishes residue rejection, the
large-power-of-two path, and both shared-remainder schedules.

### Retained experiment: exact square-root reductions

Repeated public square roots were still re-running exact square-factor
extraction even though the immutable rational radicand was unchanged. The
retained path now records a one-byte reuse observation, keeps the first call on
the original exact extractor, and only admits the exact square factor and
residual on the second observation. Later calls clone those two
canonical results. The lazy pair is bounded, ignored by serialization, and
cannot point back to its source, while reciprocal, negation, and both linear
cache identities remain independently available. The added observation byte
fits existing padding, so `RationalData` remains 88 bytes.

Fresh 50-sample direct medians measured 165.32 ns for a fresh uniquely owned
`sqrt(90)` and 78.79 ns for its retained shared-input route, a 52.3% reduction.
More expensive repeated reductions fell from 433.54 ns to 75.33 ns for the exact
dyadic vector-norm sentinel and from 2.03 us to 54.31 ns for the non-dyadic
sum-of-squares sentinel. The cold fixture is deliberately outside the global
small-integer pool, so it also proves one-shot inputs do not receive an eager
cache allocation.

On Hyperlattice's matched four-case scalar facade, exact binary64-derived dyadics now measure
49.18 ns and explicit rationals 34.07 ns, versus 96.34 ns for Numerica 128 and
1.478 us for Symbolica. Both exact forms beat the fixed-precision control. The
four individual cases also beat Numerica, including the imported tiny dyadic
(83.26 ns versus 94.73 ns) and imported `e` (63.00 ns versus 100.52 ns).
Regression tests prove exact factor equality, stable retained identities,
cycle-free destruction, and coexistence with both unary and both linear pairs;
dispatch tracing records `reuse-observed` followed by `retained-reduction`.

### Retained experiment: perfect-norm quadratic-surd square roots

The exactCore `progs/compare` corpus compares
`sqrt(x) + sqrt(y)` with `sqrt(x + y + 2*sqrt(x*y))`. Before this transfer,
Hyperreal's bounded quadratic-surd parser could certify the inner radicand but
the outer square root became opaque; three integer/rational probes returned
`Unknown` at -2,048 bits after 118-145 us.

For a recognized positive value `z = a + b*sqrt(d)`, the retained `Real::sqrt`
path now computes the conjugate norm `n = a^2 - b^2*d`. It rewrites only when
`n = s^2` is an exact nonnegative rational square and both `(a+s)/2` and
`(a-s)/2` are nonnegative:

```text
sqrt(z) = sqrt((a+s)/2) + sign(b)*sqrt((a-s)/2)
```

The existing 256-node surd-parser budget and rational square-extraction size
gate bound the proof attempt. Negative, nonsquare, oversized, or malformed
norms retain the generic computable square root. Addition also recognizes the
strictly local cancellation `(u + v) - (v + u)` so independently ordered root
terms can certify zero without globally sorting or flattening addition trees.

The permanent Criterion rows measure 1.183 us (1.168-1.201 us) to construct the
exact root of `3 + 2*sqrt(2)` and 226.20 ns (224.22-228.38 ns) to certify the
historical nested identity after construction. In a matched 5,000-case release
loop, construction rose from about 21.0 ms to 32.5 ms because the result now
carries the recovered exact terms; the subsequent bounded comparison fell from
586.3 ms to 3.32 ms (about 177x), while decided equalities rose from 0/5,000 to
5,000/5,000. Nonfoldable negative- and nonsquare-norm construction added about
0.26 us and 0.47 us respectively in the same source A/B. The existing
`real_irrational_ops/add_refs` sentinel remained in the overlapping 63-64 ns
range after the local commuted-pair check.

A counting allocator over 1,000 complete build-and-compare cases measured
86,027 allocations, no reallocations, 4.39 MB requested, and 3,872 peak live
bytes, versus 1,779,009 allocations, 228,000 reallocations, 143.64 MB, and
9,448 peak bytes before the fold. Thus allocation calls fall 95.2%, requested
bytes 96.9%, and peak live memory 59.0%. A matched release executable grew
10,480 file bytes and 8,860 text bytes, added 296 data bytes, and removed 936
BSS bytes (`size` total +8,220); no scalar layout changed.

Regression coverage includes positive and negative radical coefficients,
scaled forms, foldable and nonfoldable norms, both commuted cancellation
orientations, 128 deterministic rational sum/difference pairs, the exactCore
integer and fraction examples, and a separate 2,000-pair release stress sweep.

### Retained experiment: exact dyadic/general product cancellation

Profiling one exact binary64-derived dyadic coordinate multiplied by a reciprocal vector-norm
radical placed most samples in the word-sized rational multiplication and
result-reduction paths. The retained multiplier recognizes products with one
power-of-two denominator, removes internal dyadic factors by shifts, reduces
raw general parts when necessary, and cross-cancels both operands before
forming either product. Power-of-two numerators over odd denominators provide
a cheap proof that the general operand is already reduced; small opposing
numerators use one remainder before the binary GCD. The arbitrary-precision
counterpart applies the same cancellation schedule before wide products.

The generic word path remains defensive because internal decimal construction
may temporarily carry values such as `16/10`. It bypasses its final reduction
only when denominator-one, unit-numerator, or dyadic structural facts prove
both inputs reduced. Checked multiplication, rather than a shift-count check,
guards the reconstructed denominator against word overflow. The all-feature
adversarial benchmark caught both boundaries during development; final
regressions cover unreduced even and odd decimal factors, wide raw general
parts, and overflowing shifted denominators.

| Workload | Before | After | Result |
| --- | ---: | ---: | ---: |
| exact dyadic reciprocal-radical scale | 558.37 ns | 239.73 ns | 57.1% faster |
| wide dyadic/general cross-cancel sentinel | 1.263 us | 1.194 us | 5.5% faster |
| Hyperlattice `vec3 normalize` | 3.30 us | 2.57 us | 22.2% faster |
| Hyperlattice `vec4 normalize` | 3.62 us | 3.16 us | 12.6% faster |

A shared batch-scaling API was also measured across vector normalization. It
did not improve vec3 and changed the other rows by only a few percent, so the
API and its Hyperlattice caller were removed. The retained optimization stays
inside exact rational multiplication and does not introduce a floating-point
decision boundary.

### Retained experiment: native machine-sized integer powers

Profiling Hyperlattice's exact scalar `powi(..., 5)` facade placed the hot path
in three generic `Real` multiplications, repeated rational reductions, and
temporary arbitrary-precision storage. Hyperreal now raises reduced word-sized
rationals in checked `u128` storage when the powered numerator and denominator
fit, constructs a dyadic denominator from its exact shift when they do not, and
uses the former arbitrary-precision schedule as the exact fallback. The public
`Real::powi_i64` entry point also avoids allocating a `BigInt` exponent and
retains the existing rational and symbolic `Real::powi` semantics.

Fresh cross-library medians for the four-case Hyperlattice facade moved from
376.76 ns to 161.11 ns for exact dyadic inputs and from 2.813 us to 210.93 ns for
explicit rational inputs. The Numerica 128 control was 84.53 ns and Symbolica
was 1.545 us, reducing the exact-dyadic/Numerica gap from 4.41x to 1.91x while
remaining 9.6x faster than Symbolica. Hyperreal's direct exact-17 benchmark
moved from 290.51 ns to 115.72 ns, and the Rational row from 185.66 ns to
80.40 ns.

The cross-stack trace records `native-real-i64-kernel`,
`real/powi-i64/rational-exact`, and either `rational/powi/word-sized` or
`dyadic-denominator-shift`. Exact equivalence tests cover rational, radical,
symbolic, unknown-sign, negative-exponent, zero-domain, and `i64::MIN` cases;
none of the new dispatch decisions use a primitive approximation.

A follow-up retained path now records one byte of reuse evidence for exponents
two through five. The first call stays on the direct checked-integer kernel;
later calls use an explicitly ordered repeated-squaring chain whose edges are
already covered by bounded exact-product retention. Commutative multiplication
also checks the right operand's retained edge when the left slot is occupied.
No power-result cache is added, and the extra atomic fits existing padding so
`RationalData` remains 88 bytes.

The cold unique fifth-power sentinel is 234.46 ns, while its retained shared-base
counterpart is 59.16 ns. On the matched four-case Hyperlattice facade, exact-dyadic
inputs measure 43.44 ns and explicit rational inputs 75.84 ns, versus 83.31 ns
for Numerica 128 and 1.507 us for Symbolica. Both exact input forms now beat the
fixed-precision control, while the unrelated direct exponent-17 sentinel remains
at 83.67 ns.

### Retained experiment: two-thirds arctangent table reduction

Johansson's medium-precision elementary-function work suggests reducing an
argument against a small table before entering a power series.  The exact
identity `atan(2/3) = pi/4 - atan(1/5)` provides an unusually cheap table point:
both source constants already have shared caches, and
`atan(r) - atan(2/3) = atan((3r-2)/(3+2r))` keeps the residual rational.
For `1/2 < r <= 4/5`, its magnitude is at most `1/8`, compared with as much as
`1/3` under the previous unit anchor.

| Case | Before | After | Result |
| --- | ---: | ---: | ---: |
| four-point interval sweep, p=-32 | 6.56 us | 5.02 us | -24% |
| four-point interval sweep, p=-96 | 13.15 us | 9.22 us | -30% |
| four-point interval sweep, p=-256 | 34.81 us | 20.31 us | -41% |
| upper edge `atan(4/5)`, p=-96 | 2.82 us | 2.68 us | -5% |
| representative `atan(7/10)`, p=-96 | 3.29 us | 2.11 us | -36% |

The sweep covers `11/20`, `3/5`, `7/10`, and `4/5`; the upper-edge row guards
the point with the smallest expected gain.  The full rational inverse-trig
cross-reference grid passes, and dispatch tracing records
`two-thirds-anchor-shared` with the existing pi and `atan(1/5)` caches.

### Retained forward-hyperbolic crossover and primitive views

Forward `sinh`, `cosh`, and `tanh` now keep the two-exponential structural
identity for ordinary exact rationals and symbolic values, where it remains the
cheapest exact graph. Exact rationals with magnitude at least eight instead use
one stable `expm1` identity; negative large inputs first enter odd/even symmetry
so the residual never approaches minus one. Integer multiples of an exact
logarithm still collapse to exact rationals before either generic route.

The public lossy `f64` edge now uses the lock-free cache slot already present in
every `Real`. Forward-hyperbolic results seed that view only when the input is an
exact rational with a finite primitive view. This accelerator is never consulted
by arithmetic, equality, sign, domain, or topology decisions, and every later
exact mutation invalidates it normally.

| Direct construction case | Before | After | Result |
| --- | ---: | ---: | ---: |
| `sinh(ln(2))` exact collapse | 258.31 ns | 140.12 ns | 45.75% faster |
| `cosh(ln(2))` exact collapse | 275.88 ns | 141.73 ns | 48.63% faster |
| `tanh(ln(2))` exact collapse | 546.35 ns | 281.85 ns | 48.41% faster |
| `sinh(1)` generic | 648.26 ns | 367.72 ns | 43.28% faster |
| `cosh(1)` generic | 589.89 ns | 337.13 ns | 42.85% faster |
| `tanh(1)` generic | 873.54 ns | 502.86 ns | 42.43% faster |

The retained trace records `generic-exp-identity` for `1/2`,
`generic-expm1-identity` for `20`, and one `negative-symmetry` dispatch per
operation for `-20`. A focused `perf` profile of the large-tanh output row found
the remaining cost in exact node construction, rational conversion, and
allocation; the cached primitive read itself no longer appears as a hot path.

### Thread-local tracing and paired word reduction

Dispatch recording enablement and counters now share thread-local ownership.
Concurrent recording scopes can reset and drain only their own events, removing
the global mutex from every diagnostic dispatch and eliminating cross-test
trace races. Hypercurve's two parallel dispatch tests passed 100 consecutive
default-harness runs after this change.

The exact rational aggregate layer now initializes a word LCM from its first
live denominator, uses native `u64` binary GCD when possible, and recognizes
2/5-smooth decimal denominators through a precomputed power table. Complex
products can request a paired word reducer that converts four components once
and returns `(ac - bd, ad + bc)` as two independently canonical rationals.
Overflow and non-word inputs fall back to the existing arbitrary-precision
signed-product reducers.

These scalar changes support both cold and retained object schedules. A new
observational reuse fact returns false on an isolated rational's first query and
true on subsequent borrowed queries, without consulting approximations or
altering exact arithmetic. Hyperlattice uses it to distinguish a 222.77 ns cold
dyadic complex product from a 138.77 ns retained borrowed product.

### Common-scale exact complex quotients

Exact complex division now has a scalar-owned quotient kernel. Four rational
components are converted once, each complex pair is lifted to one common
integer scale, and the conjugate product and norm are formed before either
output is canonicalized. Dyadic inputs use exponent alignment and shift
cancellation; arbitrary word denominators use two LCMs and cross-cancel the
left/right scales before multiplication. Equal denominators and equal scales
bypass GCD entirely. Wider values fall back to the existing arbitrary-precision
conjugate-product, norm, and exact-division operations.

This changes neither division-by-zero semantics nor representation exactness.
In Hyperlattice's 50-sample comparison, exact-dyadic-input complex division measured
373.81 ns and decimal-rational division 474.95 ns, versus 615.42 ns for
Numerica128 and 22.03 us for Symbolica. Borrowed division measured 349.79 ns
and 457.13 ns for the two Hyperreal inputs versus 503.22 ns for Numerica128.

### Direct dyadic approximate filter views

The borrowed rational-to-`f64` view now recognizes power-of-two denominators
within binary64's normal exponent range before computing an exact shifted
most-significant bit. The denominator's certified shift directly constructs
the exact binary64 power of two, avoiding both the shifted BigUint comparison
and a second BigUint conversion. Non-dyadic rationals, extreme exponents, and
all general Computable values retain the previous path. This remains only an
approximate filter view: predicate error bounds and exact fallbacks are
unchanged.

A preserved release binary and the candidate each prepared 500 sphere/box
arrangements with fresh thread-local Boolean state. Retired instructions were
stable to 0.01% or better across seven runs:

| exact Boolean | previous view | direct dyadic view | result |
| --- | ---: | ---: | ---: |
| union | 12,591,702,744 | 12,151,185,037 | 3.50% fewer instructions |
| difference | 10,131,421,412 | 9,870,401,358 | 2.58% fewer instructions |

One-operation fresh-process measurements, after subtracting identical input
construction and process overhead, confirmed 3.21% fewer union instructions
and 2.38% fewer difference instructions. The matched five-sample kernel run
still identifies cold CSGRS-to-CGAL gaps for both operations, while retained
CSGRS extraction is 17.75x faster for union and 20.46x faster for difference;
CSGRS also exceeds the tight OpenCascade rows at both temperatures.

Validation passed all 524 all-feature library tests and every integration,
oracle, benchmark-smoke, strict Clippy, warning-denied rustdoc, benchmark-build,
and fuzz-build gate. AddressSanitizer campaigns completed 1,000 rational,
1,292 Real-exact, 2,439 Real-elementary, and 1,000 Computable executions without
failure. All-feature Hyperlattice, Hyperlimit, Hypersolve, Hypercurve, and
Hypermesh suites passed, as did all 304 downstream CSGRS library tests.

### Combined dyadic exponents and one-reduction rational means

Normal dyadic filter views now borrow the numerator's leading limbs, retain a
sticky bit through a round-to-odd reduction, and combine numerator and
denominator exponents before constructing binary64 scale factors. This handles
ratios whose numerator and denominator are individually outside binary64 while
avoiding BigUint conversion, `powi`, and division on the normal-result path.
Subnormal and non-dyadic inputs retain the general exact-magnitude fallback. A
5,000-case generated oracle compares the resulting bits with a 53-bit GMP/MPFR
rounding for 65- to 2,048-bit dyadic numerators.

Against the preceding direct-denominator view, seven runs of 500 fresh
sphere/box arrangements measured:

| exact Boolean | direct denominator | combined exponent | result |
| --- | ---: | ---: | ---: |
| union | 12,151,588,013 | 11,171,830,223 | 8.06% fewer instructions |
| difference | 9,866,988,732 | 8,914,639,640 | 9.65% fewer instructions |

`Rational::mean_refs` adds a scalar-owned exact aggregate for borrowed values.
It scans once to select a dyadic, equal-denominator, or general LCM schedule,
incorporates the element count into the final denominator, and canonicalizes
only the result. Dyadic, equal-denominator, mixed-LCM, zero, wide, and empty
schedules are checked against expanded exact arithmetic. On a four-value exact
rational mean, Hyperreal measured 222.36--224.87 ns versus 231.29--232.21 ns
for GMP.

Validation passed all 526 all-feature library tests and every integration,
oracle, benchmark-smoke, strict Clippy, warning-denied rustdoc, benchmark-build,
and fuzz-build gate. AddressSanitizer campaigns completed 1,000 rational,
1,300 Real-exact, 2,437 Real-elementary, and 1,000 Computable executions
without failure. All-feature Hyperlattice, Hyperlimit, Hypersolve, Hypercurve,
and Hypermesh suites passed, as did all 304 downstream CSGRS library tests.

### Reused dyadic product-sum plans

Fixed signed product sums now retain the denominator shifts, maximum shift, and
wide-reducer decision produced while classifying their factors. The exact
dyadic reducer and ordering comparison consume that plan directly instead of
rescanning every denominator after word arithmetic is rejected. Non-dyadic
inputs also avoid repeating a failed dyadic scan before entering the general
LCM reducer. The selected reducer and its exact result are unchanged.

A preserved release binary and the candidate each prepared 500 fresh
sphere/box arrangements. Across seven runs, the combined plan reduced both
instructions and cycles:

| exact Boolean | previous instructions | planned instructions | instruction result | cycle result |
| --- | ---: | ---: | ---: | ---: |
| union | 9,105,085,369 | 9,000,801,433 | 1.15% fewer | 1.91% fewer |
| difference | 7,526,352,842 | 7,431,776,799 | 1.26% fewer | 1.80% fewer |

In a matched 15-sample cross-kernel run, cold CSGRS difference measured
1.882 ms versus 1.887 ms for CGAL EPECK, while union measured 2.677 ms versus
2.409 ms. Retained CSGRS difference and union were respectively 19.93x and
13.68x faster than CGAL; the cold union remains the next measured gap.

Validation passed all 526 all-feature library tests and the complete
all-target integration, oracle, and benchmark-smoke gate, plus strict Clippy,
warning-denied rustdoc, and every fuzz-target build. AddressSanitizer campaigns
completed 1,000 Rational and 1,293 Real-exact executions without failure. All
1,067 executed Hypermesh tests and 369 downstream CSGRS all-feature library
tests passed.

### Native operation GCD for word pairs

The rational-operation reducer now keeps pairs whose magnitudes both fit
`u128` in the existing native binary GCD instead of converting the same values
back through `BigUint`'s binary GCD. Mixed-width pairs retain their single wide
remainder, and balanced arbitrary-precision pairs retain the backend reducer.
Direct 500,000-operation profiles across generated 32-, 64-, 96-, and 128-bit
pairs used 7.7--14.7% of the backend instructions and 10.8--22.4% of its
cycles, including the identical pair-to-`u128` classification cost.

In the alternating-input CSGRS guard, 500 exact sphere/box operations showed
the downstream effect without an arrangement-cache hit. Across 15 runs, union
instructions fell from 10,175,942,673 to 10,034,912,735 (1.39%) and cycles
fell 0.23%. Difference instructions fell from 8,022,265,477 to 7,935,606,012
(1.08%), with cycles neutral (+0.01%).

Validation passed all 526 all-feature library tests and the complete all-target
gate, strict Clippy, warning-denied rustdoc, and every fuzz-target build.
AddressSanitizer campaigns completed 1,000 Rational and 1,124 Real-exact
executions without failure. Hypermesh's full all-target/all-feature suite and
all 370 downstream CSGRS library tests plus integrations passed.

When exactly one native operand fits `u64`, the word GCD now takes one exact
`u128` remainder and finishes in the existing `u64` binary reducer. A
power-of-two small operand needs only trailing-zero counts. Balanced two-limb
operands retain the subtraction/shift reducer, avoiding repeated compiler-rt
division. Direct 500,000-operation profiles of 96- and 128-bit magnitudes
against 16-, 32-, 48-, and 64-bit divisors used 20.7--39.1% of the former
instructions and 14.9--33.4% of its cycles. In the post-shared-output CSGRS
guard, union instructions fell another 0.14% and cycles 0.78%; difference
instructions fell 0.14% with cycles neutral.

### Structural operation GCD certificates

The rational-operation GCD now resolves mixed-width identity and power-of-two
operands without a full-width remainder or binary reduction, and returns equal
wide operands directly. Word pairs retain the identical native dispatch;
general mixed pairs retain one exact remainder, and general wide pairs retain
the backend binary reducer. Dispatch tracing now reports the selected algorithm
instead of labeling every operation GCD as backend binary.

One exact rational-offset sphere/box union issued 759 operation GCDs: 129 wide
identity, 189 wide power-of-two, seven equal-wide, 85 native-word, 24 mixed
wide/word, and 325 general backend-binary calls. Thus the structural proofs
removed 325 backend entries without changing any exact result. A broader
one-remainder experiment for balanced wide pairs was rejected after regressing
union instructions 2.19% and difference instructions 1.37%.

Eight alternating counter runs each performed 500 fresh, globally shifted 8x4
sphere/box operations:

| operation | backend-only instructions | structural instructions | instruction result | cycle result |
| --- | ---: | ---: | ---: | ---: |
| union | 8,037,894,768 | 7,975,123,366 | 0.78% fewer | 0.45% fewer |
| difference | 6,788,466,262 | 6,745,313,386 | 0.64% fewer | 0.68% fewer |

Heap profiles over 100 unions fell from 1,909,758 to 1,884,759 allocations,
removing 24,999 allocations, or 249.99 per operation.

Validation passed the 527-test all-feature library gate and its complete
all-target integration, oracle, and benchmark-smoke matrix; the 460-test default
library gate plus integrations and doctests; strict Clippy; warning-denied
rustdoc; every fuzz-target build; and 20-second AddressSanitizer fuzz campaigns
covering 488,852 rational-arithmetic and 92,656 exact-real cases. Downstream
validation passed Hypermesh's 962-test all-feature and benchmark-smoke gate,
no-default build, strict Clippy, warning-denied rustdoc, benchmark and fuzz-target
builds, locked release WebAssembly build, and 371-case AddressSanitizer Boolean
pipeline campaign, followed by CSGRS's 370-test all-feature library gate and all
integration suites.

### Borrowed dyadic comparison digits

Exact rational comparison no longer materializes a shifted `BigUint` when two
dyadic cross-products have the same bit width. A most-significant-first iterator
combines adjacent borrowed `u64` digits with the residual bit shift, while common
whole-value shifts cancel before iteration. Unequal bit widths and equal
denominators keep their existing constant-time exits. Dispatch tracing records
the selected path as `dyadic-borrowed-digits`.

A 5,000-case generated oracle plus shifts bracketing consecutive 64-bit
boundaries compares the borrowed walk with materialized arbitrary-precision
shifts. The new public GMP comparison row measured a 261-bit dyadic ordering at
17.334 ns for Hyperreal versus 37.180 ns for GMP, making Hyperreal 53.4% faster.

Eight order-alternating counter pairs each performed 500 fresh, globally shifted
8x4 sphere/box operations:

| operation | shifted allocation instructions | borrowed-digit instructions | instruction result | cycle result |
| --- | ---: | ---: | ---: | ---: |
| union | 4,817,143,439 | 4,730,655,727 | 1.80% fewer | 1.31% fewer |
| difference | 4,165,783,610 | 4,077,290,648 | 2.12% fewer | 0.83% fewer |

Heap profiles over 100 unions fell from 1,235,801 to 1,158,120 allocations,
removing 77,681 allocations, or 776.81 per operation (6.29%).

Validation passed the 529-test all-feature library gate and complete all-target
integration, oracle, and benchmark-smoke matrix; the 461-test default library
gate plus integrations and doctests; strict Clippy; warning-denied rustdoc; all
benchmark and fuzz-target builds; and 20-second AddressSanitizer campaigns over
491,333 rational-arithmetic and 90,527 exact-real cases. Downstream validation
passed Hypermesh's 962-test all-feature/all-target gate, no-default build, strict
Clippy, warning-denied rustdoc, benchmark and fuzz-target builds, locked release
WebAssembly build, and 369-case AddressSanitizer Boolean pipeline, followed by
CSGRS's 370-test all-feature library gate and every integration suite.

### Retained projected rational point queries

Certified 2D line filters can consume a `RationalPoint3Query` and
select two coordinate axes without reconverting the same arbitrary-precision
rationals. Fixed line endpoints can be projected from the same retained
value/error intervals. Invalid projections and intervals that cannot certify a
sign still return `None`; the caller's exact predicate remains authoritative.
One-shot callers use the immediate certified line-sign API; repeated callers
construct the point query and line filter directly. The affine four-term query
constructor retains its own conversion path so unrelated point-plane predicates
do not pay for this abstraction.

Eight alternating counter runs each performed 500 fresh, globally shifted
sphere/box operations through downstream CSGRS:

| exact Boolean | repeated-conversion instructions | retained-point instructions | instruction result | cycle result |
| --- | ---: | ---: | ---: | ---: |
| union | 9,955,432,140 | 9,516,772,993 | 4.41% fewer | 4.04% fewer |
| difference | 8,488,857,196 | 8,487,528,295 | 0.02% fewer | neutral |

In the union profile, `Rational::to_f64_lossy` fell from 4.91% to 2.09% self
time. Heap profiles added only 45 allocations over 50 unions (0.9 per
operation) for the retained-query vector. A focused regression compares direct
and retained positive, negative, and uncertain line signs and rejects invalid
axis projections.

Validation passed the complete default and all-feature test suites, all targets,
the explicit GMP API-coverage audit, Clippy with warnings denied, warning-clean
documentation, benchmark compilation, and every fuzz-target build. Twenty-second
ASAN campaigns completed 505,059 `rational_arithmetic` executions and 92,851
`real_exact` executions without failure. Downstream Hypermesh passed its full
test/build/lint/documentation/benchmark/WASM matrix plus 365 ASAN Boolean-pipeline
executions, and downstream CSGRS passed all 370 library tests and every integration
test.

The 2026-07-27 migration from preparation methods to direct point-query and
line-filter constructors preserved these retained intervals and the exact
fallback. Downstream Hypermesh's serialized triangle-output gate reported no
Criterion regression across all four cube operations; the larger YeahRight
union measured 10.356 ms versus the 10.302 ms baseline.

### Canonical primitive small integers

Every signed and unsigned primitive `Rational::from` conversion now classifies
its magnitude before materializing a `BigUint`. Zero and one retain their
identity constructors, magnitudes 2 through 64 reuse the existing canonical
small-integer storage, and larger primitive values materialize exactly once.
`Rational::new(i64)` enters through the same constructor, so primitive widths
and signs no longer implement different storage policies. Exact value and
storage-identity tests cover positive and negative conversions through `u8`,
`u128`, `i8`, `i128`, and `Rational::new`.

Matched 30-sample Criterion measurements show the allocation-free retained
path:

| constructor | previous | canonical primitive | result |
| --- | ---: | ---: | ---: |
| `Rational::from(4_u8)` | 38.53 ns | 4.51 ns | 88.3% faster |
| `Rational::from(-4_i8)` | 36.64 ns | 5.15 ns | 85.9% faster |
| `Real::from(4_u8)` | 50.17 ns | 16.65 ns | 66.8% faster |
| `Real::from(-4_i8)` | 49.92 ns | 17.76 ns | 64.4% faster |

### Aggregate dense 4x4 rational inverse

`Real::exact_rational_matrix4_inverse_known_exact` now gives fixed-matrix
callers one scalar-owned cofactor operation, analogous to the existing 3x3
entry point. Twelve minors, the determinant, and sixteen cofactors stay in the
`Rational` layer and are wrapped only when the final matrix is returned. The
operation is exact and reports `DivideByZero` for a singular matrix; it adds no
cache or object storage.

In Hyperlattice's matched comparison this reduced exact-dyadic dense 4x4
inverse from 23.016 us to 21.288 us and the explicit-rational row from about
7.85 us to 6.877 us. Checked and abort-aware exact-dyadic inversion now measure
20.987 us and 21.108 us. A common-integer-scale prototype was rejected after
heterogeneous binary64 exponents widened its intermediates and regressed the
public row to 83.3 us.

### Certified dyadic two-factor product sums

Fixed determinant and cofactor rows use signed sums whose terms each contain
two rational factors. Prepared matrix callers now classify the complete input
once and route certified binary64-derived rationals directly to the dot
reducer's exact shift-aligned accumulator. The generic product-sum entry point
does not probe this specialization, so authored non-dyadic rationals retain the
word/LCM schedule without repeated failed denominator scans.

Downstream matched Hyperlattice medians moved exact-dyadic mat3 reciprocal from
5.537 us to 4.146 us and checked inverse from 4.794 us to 4.226 us. Mat4
reciprocal moved from 21.676 us to 18.257 us and checked inverse from 21.229 us
to 18.756 us. Explicit-rational controls remained 2.860/3.248 us for mat3 and
7.432/7.456 us for mat4. The mixed-denominator six-term scalar control improved
from 476.94 ns to 459.67 ns after removing the exploratory generic probe.

### GCD operand trace and ordered two-limb tail

`RationalTraceStats` now groups exact GCD operands into both-`u64`, mixed
`u64`/`u128`, both-`u128`, and arbitrary-precision buckets. This preserves the
existing aggregate and peak-bit counters while making cross-crate traces useful
for choosing a native or wide algorithm from measured operand distributions.
Hypercurve's exact star64 Boolean reports 465 GCDs: 80 mixed native-width, 80
balanced two-limb, and 305 arbitrary-precision calls, with a 359-bit peak.

The balanced `u128` Euclidean tail now orders its odd inputs before taking the
first remainder. Previously an ascending pair paid for a compiler-runtime
`u128` remainder whose result was necessarily the smaller input, only to swap on
the next iteration. The change removes that call and leaves the tuned remainder-
to-`u64` plus binary-GCD schedule and canonical result unchanged. In the same
downstream twenty-operation Callgrind workload, the complete exact Boolean path
fell from 102,991,860 to 99,745,892 instructions after this scalar fix, certified
dyadic determinant dispatch, and retained broad-phase boxes. A randomized 20,000-
pair word-GCD oracle, the complete 542-test all-feature suite, the 471-test
no-default suite, GMP API coverage, and all downstream crate suites passed. A
1,000-run nightly AddressSanitizer rational-arithmetic campaign reached 1,735
coverage points and 4,317 feature edges without failure.

The retained 128-bit crossover sentinel measures the selected native path at
458.54 ns versus 5.333 us for the otherwise identical allocation-heavy BigUint
Euclidean reference. The wider 192-, 512-, 1,024-, and 4,096-bit sentinels remain
separate, so a future word-tail change cannot hide behind a Lehmer improvement.

### Certified dyadic quotients and parameterized points

Callers that have already classified both operands as exact dyadics can now divide
without first expanding their power-of-two denominators. The scalar kernel
cross-cancels the two stored magnitudes, applies only the net binary shift, and
constructs the canonical rational directly. The related 2D aggregate returns a
parameter and `origin + parameter * delta` by forming two dyadic affine numerators
before quotient construction. This removes the two canonical general-rational
products and additions that a line intersection otherwise creates for its point.

On small cached operands, the standalone exact quotient measured 82.02 ns versus
58.74 ns for the benchmark's 128-bit MPFR approximation. The parameter-plus-point
aggregate measured 366.75 ns versus 150.93 ns for MPFR. Those rows compare dispatch
overhead, not identical semantics: Hyperreal returns canonical unbounded exact
rationals, while the MPFR row rounds at 128 bits.

GMP/MPFR remains a competitive benchmark and test-oracle dependency through the
development-only `rug` entry. It is absent from Hyperreal's normal release graph;
the retained quotient and aggregate are implemented entirely by Hyperreal's native
rational and magnitude kernels.

In downstream Hypercurve star64 intersection, the combined dyadic determinant,
quotient, and point schedule reduced a twenty-operation Callgrind run from
99,745,892 to 81,698,829 instructions (18.09%). Prepared-region DHAT allocation
fell from 11,640,961 bytes in 100,732 blocks to 10,608,905 bytes in 83,760 blocks
(8.87% fewer bytes and 16.85% fewer blocks); peak live heap fell 9.87%. The trace
contains no expanded division-cross numerator or denominator events, and final
rational reductions fell to 284. Exhaustive signed dyadic scales are compared with
general division, and the `real_exact` fuzzer differentially checks both new APIs.

### Native-word dyadic quotient results

When both stored dyadic magnitudes fit `u128`, the certified quotient kernel now
keeps cross-cancellation and the net power-of-two scale in native words. It enters
the existing reduced-word result constructor only after the final numerator and
denominator are known. A checked shift retains the arbitrary-precision path for a
word-sized input whose scaled result no longer fits `u128`; an already-wide input
takes the same fallback. Tests compare both routes with general exact division, and
the dispatch trace locks one native and one wide-result selection.

In the downstream twenty-operation Hypercurve star64 workload, stripped Callgrind
fell from 75,700,486 to 74,297,181 instructions (1.85%). Prepared-region DHAT
allocation fell from 83,735 to 81,575 blocks (2.58%); reads fell 1.39% and writes
0.52%, while allocated bytes were effectively flat. A matched 31-sample,
500-iteration run measured ordinary exact region output at 223.696 us/iter versus
29.410 us for the fastest approximate competitor. Hyperreal implements the branch
with its own `u128` and `BigUint` kernels; GMP/MPFR remains development-only
benchmark/oracle tooling and is absent from the normal release graph.

### Small-quotient two-limb GCD steps

The balanced `u128` Euclidean tail resolves quotients one through four with native
subtraction. For larger quotients it divides the high dividend limb by a strict
upper bound on the divisor, producing a quotient that cannot overshoot, then
corrects the residual once or retains the exact full-width remainder fallback. On
supported 64-bit targets, a `u128` remainder enters a compiler-runtime helper; the
star64 trace showed thousands of those calls even though the high-limb estimate is
usually exact or one low. Deterministic random pairs and adversarial quotient,
low-high-limb, and near-overflow cases are checked against the Euclidean reference.

The selected 128-bit GCD sentinel first fell from 458.54 ns to 169.64 ns with the
small-quotient steps, then to 138.75 ns with the bounded high-limb estimate (another
18.2%, or 69.7% overall). In the downstream exact star64 region workload, the latter
change reduces the twenty-operation Callgrind total from 77,709,243 to 76,985,290
instructions (0.93%). Prepared-region allocation remains exactly 9,608,934 bytes in
83,760 blocks. The implementation remains wholly native; GMP/MPFR is still confined
to competitive benchmarks and test oracles and is absent from the release graph.

### Paired affine determinant filter

The paired 2D affine filter converts four segment endpoints to certified exact-dyadic
`f64` views once, then exposes the two orientation directions independently so callers
retain a same-side early exit. Every returned sign uses the existing conservative
roundoff bound; an inconclusive determinant remains `None` for the homogeneous word
filter or arbitrary-precision exact fallback. Hypercurve's twenty-operation star64
trace reduced calls to the cached scalar conversion from 62,990 to 47,222 (25.0%) and
reduced the complete stripped Callgrind lane from 76,985,290 to 76,081,746 instructions
(1.17%). Prepared-region allocation blocks were unchanged, while DHAT reads fell 1.00%.
This filter and every fallback are implemented by Hyperreal; the development-only
GMP/MPFR oracle remains absent from the release dependency graph.

### Retained exact-dyadic affine determinant inputs

Geometry caches that have already proved a lossless binary64 view can now construct
the paired affine determinant filter directly from those retained coordinates.
The filter applies the same conservative roundoff bound, and non-finite or
inconclusive arithmetic still returns no sign for the caller's exact word or
arbitrary-precision fallback. This avoids repeating eight scalar-cache loads for
each candidate without treating a binary64 result as topology evidence by itself.

In the downstream Hypercurve star64 intersection, reusing contour-level endpoint
certificates reduced a 5,000-operation hardware-counter run from 8,274,445,706 to
8,038,736,058 retired instructions (2.85%). The post-change symbol trace no longer
contains `Real::exact_dyadic_f64_cached` among functions above 0.2% self-time. A
15-sample run measured exact region output at 143.792 us/iter; the fastest
approximate competitor measured 27.348 us/iter, so the exact path remains 5.26
times slower.

### Repeated-denominator crossing reduction boundary

The downstream star1024 exact-contour profile now attributes 15.24% self time to
the tuned `u128` GCD, 5.46% to fixed-stack dyadic products, 2.72% to the fused
line-intersection wrapper, and 1.21% to the remaining compiler-runtime `u128`
division. The workload constructs 5,320 proper crossings and records 21,280
rational cancellations: two parameters and two coordinates per crossing. The
two point coordinates reuse the parameter divisor algebraically, but canonical
standalone rationals still require the residual direction/determinant
cancellations.

Matched end-to-end trials rejected several locally plausible replacements.
Stripping powers of two during the wide loop and shortening its small-quotient
decision tree each regressed about 0.7%. A direct x86-64 two-limb-by-one-limb
remainder regressed about 0.6%. A scalar Lehmer batch increased the selected
128-bit sentinel from roughly 134 ns to 368 ns. Moving the product cache out of
every rational node increased star1024 contour time from roughly 13.44 to 14.11
ms because retained arithmetic then needed extra allocations. Selecting the
line with the larger parameter cancellation and deriving coordinate
cancellations from a separately certified primitive direction were also slower
or flat after their proof costs were included.

These results set the next crossover: another standalone GCD algorithm is not
justified by this geometry trace. A material improvement must amortize
canonicalization across the shared determinant or retain a compact crossing
form until the event consumer actually needs independent canonical rationals.
Any such representation must preserve exact equality, ordering, and public
standalone `Rational` output; GMP remains benchmark/oracle-only.

### Direct fixed-stack product accumulation

Dyadic determinant, dot-product, parameter-ordering, and affine-point kernels
previously shifted every native or wide product into a zeroed six-limb temporary
and then added all six limbs into the destination. The shared accumulator now
checks the occupied shifted range first, synthesizes each aligned limb directly
at its destination, and propagates an arithmetic carry only while it remains
live. This removes one full stack temporary and one unconditional six-limb pass
without changing the fixed-width admission boundary or arbitrary-precision
fallback.

Matched downstream Hypercurve contour trials measured star64 at 53.849 versus
55.065 us/iteration (2.2% faster), star256 at 448.589 versus 467.143
us/iteration (4.0%), and star1024 at 7.203 versus 7.550 ms/iteration (4.6%).
In the 500-operation star1024 profile, accumulator self-time fell from 17.46% to
12.64%. The star64 heaptrack workload remained exactly 59,096 allocations and
697.47 KiB peak heap; eleven standalone star1024 runs moved median process RSS
from 24,172 to 23,928 KiB, within the expected process-layout variance and with
no memory regression.

Boundary tests compare narrow and wide-narrow aligned products, carry
propagation, and overflow fallback with `BigUint`. The 561-test all-feature
Hyperreal suite, the complete downstream Hypercurve all-feature suite, strict
Clippy, warning-denied rustdoc, and a 10,000-run AddressSanitizer region-Boolean
campaign (5,902 coverage points and 18,712 feature edges) passed.

### Normalized fixed-width dyadic quotient ordering

Retained line intersections store each parameter as a signed `u128` dyadic
numerator divided by a signed `u128` dyadic denominator. Comparing two such
parameters previously sent both cross-products through the general six-limb
signed-product accumulator even though each magnitude product is bounded to
256 bits. The compact comparator now forms those products directly in four
`u64` limbs. Different effective bit lengths decide immediately; equal lengths
are shifted conceptually to a common most-significant bit and compared one limb
at a time. Sign reversal is applied only after the magnitude order is known.
No approximation or arbitrary-precision materialization is involved.

The ordinary accumulator route remains available because its smaller inlined
body has better instruction locality for short sorts. Downstream Hypercurve
selects the normalized route only for certified crossing sets of at least
1,024 events. Two alternating paired star1024 contour trials measured
6.765--6.948 ms/iteration with normalized products versus
7.219--7.316 ms/iteration through the preceding accumulator route, a 5--6%
end-to-end gain. Star64 and star256 remain on the previous path and were neutral
across repeated paired runs.

The 500-operation star1024 profile attributes 6.63% self-time to the normalized
comparator while accumulator self-time falls from 12.60% to 6.07%, leaving only
the final exact point-construction uses. A 20,000-case deterministic oracle
compares both compact implementations against `BigUint` cross-products across
both signs and denominator shifts through 2,047. The complete 562-test
all-feature Hyperreal suite, downstream Hypercurve suite, strict Clippy,
warning-denied rustdoc, and the 10,000-run AddressSanitizer region-Boolean
campaign (5,906 coverage points and 18,772 feature edges) pass.

### Reused affine determinant certificates

The certified binary64 affine determinant filter previously classified each
rounded product and the final difference independently even after establishing
a normal aggregate error bound. The product-magnitude sum and its scaled error
bound are sufficient: when the latter is normal it also dominates the absolute
rounding error of a subnormal product or difference, while an overflow makes
the magnitude non-normal. Removing the redundant intermediate classifications
preserves the same conservative topology boundary and admits only cases whose
absolute underflow error is already covered.

The reusable two-dimensional filter now also retains its checked line direction
instead of recomputing it for every query, and accepts two retained exact-dyadic
binary64 points in one call. Downstream Hypercurve retains the fixed source
line filter once per broad-phase suffix and constructs the other direction only
after the first same-side rejection fails. No approximate result is cached:
every returned sign remains independently bounded, and inconclusive directions
or points still enter the exact word and arbitrary-precision fallbacks.

Two alternating 21-sample star1024 contour comparisons measured
5.996--6.121 ms/iteration with reused certificates versus 6.115--6.251 ms at
the preceding exact prefix-sweep checkpoint, about 2% faster end to end. The
complete comparison matrix measured ordinary/prepared exact contours at
5.878/5.856 ms, versus 19.807 ms for Cavalier, 10.233 ms for `i_overlay`, and
10.604 ms for `geo`. Star64 remained neutral within run noise and star256
improved about 2%. The ordinary four-segment rectangle-union contour path also
improved from 5.471 to 5.367 us/iteration.

Tests retain the 20,000-case exact determinant oracle and add direct coverage
for retained binary64 pairs, direction overflow, safely dominated subnormal
products, and aggregate-underflow fallback. Ten downstream star1024 contour
operations remain exactly 1,104,312 allocations, 2,192 temporaries, and
16.58 MiB peak heap. The complete 563-test all-feature Hyperreal suite,
downstream Hypercurve suite, strict Clippy, and warning-denied rustdoc pass.
The 10,000-run AddressSanitizer differential Boolean campaign completed
without failure at 5,892 coverage points and 18,786 feature edges.

### Retained exact-dyadic lines

Compact and wide fused line-intersection kernels previously converted both
source lines to native dyadic words and rebuilt both exact deltas for every
crossing. Hypercurve's retained candidate stream is already grouped by its
first segment, so the first endpoint words and delta now live in an
`ExactDyadicLine2` for that segment's entire group. The second line,
three determinants, and both final rational coordinates remain independently
computed per crossing. Inputs outside the word-sized endpoint/delta envelope
still return `None` for the unchanged general exact path.

Two alternating 21-sample star1024 contour trials measured
5.733--5.737 ms/iteration with the retained exact line versus
5.865--5.880 ms at the preceding predicate-reuse checkpoint, a further
2.2--2.5% improvement. Dedicated smaller trials measured 53.155 us at star64
versus 53.560 us, and 0.423 ms at star256 versus 0.434 ms. The ordinary
four-segment rectangle path remained healthy at 5.339 us versus 5.487 us.

The complete comparison matrix measured ordinary exact star1024 contours at
5.816 ms, and a dedicated prepared-contour rerun measured 5.863 ms. Finite
competitor rows were 19.590 ms for Cavalier, 10.316 ms for `i_overlay`, and
10.275 ms for `geo`. The preparation is stack-only: ten star1024 contour
operations remain exactly 1,104,312 allocations, 2,192 temporaries, and
16.58 MiB peak heap.

The existing 512-case compact and 256-case wide exact-arithmetic oracles now
run every admitted crossing through both one-shot and retained-line plans, compare
both retained parameters and coordinates, and cover endpoint-word overflow
fallback. Both complete all-feature suites, strict Clippy, and warning-denied
rustdoc pass. The 10,000-run AddressSanitizer differential Boolean campaign
completed without failure at 5,892 coverage points and 18,825 feature edges.

### Direct binary64 dyadic word plans

The exact line AABB cache already retains each endpoint as an exact finite
binary64 value, but crossing construction still traversed and canonicalized
four retained `Rational` values to recover the same dyadic words. The direct
path now decodes sign, significand, and exponent from the IEEE-754 bits,
normalizes the power-of-two denominator, and enters the unchanged compact or
wide determinant plan. Non-finite values and endpoints outside the native-word
envelope return `None` for the existing exact fallback.

Two alternating 21-sample star1024 contour comparisons measured
5.634 and 5.542 ms/iteration on the direct path versus 5.769 and 5.686 ms at
the prepared-rational checkpoint, a 2.3--2.5% improvement. Seven-run hardware
counters for 320 fixed iterations fell from 8.247 to 8.080 billion cycles,
26.274 to 25.969 billion instructions, and 4.443 to 4.345 billion branches.
Matched star64 and star256 trials measured 51.242 us and 0.416 ms versus
52.424 us and 0.435 ms.

The complete star1024 matrix measured ordinary/prepared exact contours at
5.656/5.445 ms, versus 19.809 ms for Cavalier, 10.139 ms for `i_overlay`, and
10.074 ms for `geo`. Per-operation heap behavior and the 16.58 MiB peak are
unchanged. The profiled process has one additional 240-byte startup temporary,
so its ten-operation totals are 1,104,313 allocations and 2,193 temporaries
versus 1,104,312 and 2,192 at the preceding binary.

A 20,000-pattern randomized test proves that direct finite-binary64 decoding
matches the canonical rational word and rejection envelope. The compact
512-case crossing oracle exercises the direct plan too; a separate
approximately 200-bit determinant case covers the wide direct plan, along with
non-finite and oversized-endpoint fallback. Both complete all-feature suites,
strict Clippy, and warning-denied rustdoc pass. The 10,000-run AddressSanitizer
differential Boolean campaign completed without failure at 5,891 coverage
points and 18,881 feature edges.

### Native-word two-product sums

Compact line determinants and affine point numerators previously entered the
384-bit stack accumulator even when both aligned products and their signed sum
fit `u128`. They now try checked native multiplication, alignment, signed
addition/subtraction, and dyadic normalization first. Any product, shift, sum,
or cancellation result outside that envelope immediately reruns the unchanged
stack path; wide and arbitrary-precision behavior is unaffected.

In two same-layout alternating 21-sample star1024 contour comparisons, the
native path measured 5.575 and 5.653 ms/iteration versus 5.732 and 5.736 ms,
an improvement of 2.7% and 1.4%. Seven-run counters over 320 iterations
reduced instructions from 25.969 to 25.392 billion, branches from 4.345 to
4.152 billion, and branch misses from 23.52 to 21.04 million; cycle totals
were equal within run noise. Reversed star64 trials improved 2.7--3.0%, while
ordinary rectangle contours fell from 5.768 to 5.223 us.

Making the fixed two-term shape explicit instead of routing it through a
const-generic loop then reduced a 31-sample star1024 contour trial from
5.550 to 5.403 ms. Seven-run counters fell from 8.119 to 7.792 billion cycles
and 25.392 to 25.190 billion instructions. Final star64 and star256 trials
measured 49.806 us and 0.392 ms; rectangle contours measured 5.306 us.

The complete final star1024 matrix measured ordinary/prepared exact contours
at 5.661/5.376 ms, with the ordinary row noisier than its dedicated trial.
Competitors measured 19.857 ms for Cavalier, 10.119 ms for `i_overlay`, and
10.117 ms for `geo`. Heaptrack is unchanged from the direct-binary64
checkpoint: ten operations use 1,104,313 allocations, 2,193 temporaries, and
16.58 MiB peak heap.

A 20,000-case randomized arithmetic oracle compares every admitted native sum
with the 384-bit result and forces checked overflow deferrals. The compact and
wide line-intersection oracles cover the integrated fallback. Both complete
all-feature suites, strict Clippy, and warning-denied rustdoc pass. The
10,000-run AddressSanitizer differential Boolean campaign completed without
failure at 5,891 coverage points and 18,933 feature edges.

The next exact-line checkpoint adds compact retained point carriers alongside
the existing eager APIs. A carrier stores the two fixed-stack affine
numerators and their shared determinant denominator without allocating or
canonicalizing two `Rational` values. Its explicit `materialize` boundary
replays the same exact quotient construction. Compact and wide prepared-first
entry points let downstream topology retain this representation when point
coordinates are not immediately observed, while the original eager functions
keep their established code-generated hot path.

Randomized compact and wide intersection oracles compare carrier
materialization with the eager exact result, including sign, normalization,
and fallback cases. Layout guards cap the compact carrier at 160 bytes and the
wide carrier at 176 bytes. In Hypercurve's fixed star1024 exact-contour
workload, consuming these carriers lazily reduced ten-operation heaptrack
allocations from 1,104,313 to 464,773 and lowered the contour median from the
5.403 ms scalar checkpoint to about 3.95 ms. Exact parameters and arbitrary
precision fallback behavior are unchanged.

This API is deliberately a substrate for geometry carriers rather than a
general replacement for `Real`: callers that immediately need independent
canonical rationals should continue to use the eager point functions. Further
work is driven by whole-Hypercurve profiles, especially large complex
polynomial/rational Bézier, arc, spline/NURBS, offset, and region workloads.

### Primitive integer ratios and exact integer quotients

Elimination polynomials and projective coordinate tuples are invariant under
one shared nonzero scale. `Rational::clear_common_denominator_slice` now exposes
the existing exact common-denominator machinery for dynamic coefficient sets,
while the fixed-array `primitive_integer_ratio` additionally removes their
integer content without a result-vector allocation. Both retain every component
and apply one positive common scale; empty and all-zero inputs remain
shape-preserving.

Fraction-free Bareiss elimination also guarantees that its integer numerator is
exactly divisible by the previous integer pivot. The new
`checked_exact_integer_quotient` primitive verifies that contract with one
division/remainder operation and constructs the integer result directly. A
noninteger operand, zero divisor, or nonzero remainder returns `None`, allowing
callers to retain their general exact-division fallback.

In Hypercurve's one-cell all-family exact `CurveRegion2` workload, normalizing
rational-image resultants to primitive integer matrices and consuming the
exact quotient reduced ten-run instructions from 320,660,631 to 189,533,986
(40.9%). Median ordinary end-to-end time fell from 26.628 ms to 18.154 ms and
pair preparation from 16.830 ms to 9.016 ms. Exhaustive small signed quotient
tests, disparate-denominator image replay, and the full downstream topology
suite retain the same exact results.

`checked_exact_integer_cross_difference_quotient` extends that boundary to the
whole fraction-free recurrence. It computes `(a*b - c*d)/e` directly from
integer magnitudes, verifies the final divisibility, and returns `None` for
fractional operands, a zero divisor, or a remainder. Hypersolve retains its
general exact-arithmetic fallback for every rejected input. Exhaustive small
signed cross differences cover all sign, zero, divisible, and remainder cases.

Using the fused primitive in every dense, multi-right-hand-side, and sparse
Bareiss update reduced the same downstream Hypercurve sentinel from
151,620,313 to 131,393,603 instructions (13.3%). Its eleven-run ordinary
complete median fell from 14.994 ms to 12.985 ms and pair preparation from
8.682 ms to 7.844 ms, with identical exact topology.
The complete all-feature test and API-coverage suites, strict all-target
Clippy, and warning-denied rustdoc passed.

### Two-observation linear cache admission

The former linear-result policy treated `Arc::strong_count() > 1` as evidence
that an exact sum or directed difference would recur. Ownership clones are
common in immutable geometry carriers, however, and do not imply that the same
operand pair will be evaluated again. Those one-shot pairs allocated a bounded
arithmetic cache and retained a result that was never queried.

Binary linear admission now depends on an arithmetic observation, an existing
product cache, or an existing linear cache. A first isolated operation records
the existing one-byte fact, a second operation admits its result, and later
calls reuse that exact identity. Product, inverse, negation, and square-reduction
caches retain their established policies. The dense self-dot helper already
knows that its schedule is recurring, so it explicitly primes the intermediate
products before its sum tree; its second and later results retain the same
identity behavior.

Matched 100-sample Criterion runs add explicit fresh-but-cloned sentinels. The
one-shot add fell from 111.87 ns to 93.85 ns (16.1%), and subtraction from
116.40 ns to 97.04 ns (17.1%). Existing retained add/sub rows measured
8.37/8.94 ns, while the fresh unshared wide-dyadic controls remained within
their noise threshold.

On Hypercurve's one-cell all-family exact Boolean sentinel, the ten-run
instruction median fell from 77,532,932 to 76,301,712 (1.6%), 76.2% below the
original 320,660,631 baseline. Heaptrack allocations fell from 115,778 to
114,193, allocations beneath `retain_linear` from 7,971 to 3,718, and peak
heap from 1.96 to 1.53 MiB; temporary allocations measured 6,833. Eleven
ordinary runs had an 8.840 ms complete median, a 6.630 ms preparation median,
and a 0.376 ms exact-polyline projection median. Exact topology and checksum
were unchanged.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and release WASM library builds passed. The downstream
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,903
coverage points and 19,183 feature edges; LeakSanitizer alone remained
disabled under ptrace.

### Fused exact integer scaled differences

`checked_exact_integer_scaled_difference` computes `a - b*k` directly from
the two integer magnitudes and a signed `i64` scale. It avoids constructing,
reducing, caching, and then discarding the intermediate rational product.
Fractional operands return `None`, allowing callers to preserve their general
exact-arithmetic fallback. Exhaustive small signed cases cover every sign and
zero arrangement; fractional rejection and a 192-bit case cover the remaining
representation boundaries.

Matched fresh 192-bit Criterion sentinels measured the composed multiply then
subtract at 310.13 ns and the fused operation at 102.50 ns, a 67.0% reduction.
Hypersolve now uses the fused primitive for every flat quotient-ring sample
entry `N - y*D`; failure preserves its established Sylvester-resultant
fallback. A zero scale or zero subtractand returns the already-immutable left
operand directly.

On Hypercurve's one-cell all-family exact Boolean sentinel, the ten-run
instruction median fell from 74,732,427 to 72,782,675 (2.6%), 77.3% below the
original 320,660,631 baseline. Heaptrack allocations fell from 112,178 to
108,842; temporary allocations fell from 6,833 to 6,236, peak heap remained
1.53 MiB, and peak RSS was 12.55 MiB. Eleven ordinary runs had a 7.672 ms
complete median, a 5.501 ms preparation median, and a 0.339 ms exact-polyline
projection median. Exact topology remained 9 candidate pairs, 48 fragments,
2 classifications, 4 decided operations, no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and release WASM library builds passed. The downstream
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,895
coverage points and 19,144 feature edges; LeakSanitizer alone remained
disabled under ptrace.

The checked integer cross-difference quotient now returns directly after sign
application when the divisor magnitude is one. This preserves every integer,
nonzero-divisor, and sign guard while avoiding a big-integer `div_rem` during
the first Bareiss stage. Positive and negative unit divisors are covered
alongside the existing exhaustive signed/divisibility cases.

A matched fresh 192-bit Criterion sentinel measured the composed
multiply/subtract/divide at 625.27 ns and the fused unit-divisor path at
190.15 ns, a 69.6% reduction. On the downstream Hypercurve sentinel, the
ten-run instruction median fell from 72,782,675 to 72,479,577 (0.4%), 77.4%
below the original baseline. Heaptrack allocations fell from 108,842 to
107,461; temporary allocations remained 6,236, peak heap remained 1.53 MiB,
and peak RSS was 12.65 MiB. Eleven ordinary runs had a 7.552 ms complete
median, a 5.446 ms preparation median, and a 0.353 ms exact-polyline projection
median, with unchanged topology and checksum.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and release WASM library builds passed. The downstream
AddressSanitizer region-Boolean replay completed the requested 2,509-run
budget after 2,513 executions at 5,900 coverage points and 19,165 feature
edges; LeakSanitizer alone remained disabled under ptrace.

### Direct primitive big-integer ratios

`primitive_bigint_ratio` applies the same positive common scale and content
removal as `primitive_integer_ratio`, but writes the result directly as
`BigInt` coefficients. Scale-invariant polynomial and elimination kernels no
longer construct a temporary vector of `Rational` wrappers only to unpack
those integers immediately. Fixed disparate-denominator, sign, zero, and
empty cases compare the direct output with the retained rational components;
the API audit classifies both projective normalization schedules as having no
one-call GMP analogue.

Downstream Hypercurve now uses this representation for a primitive
pseudo-remainder sequence in rational GCD and Sturm work. Its rational Horner
evaluation uses the retained fixed two-product accumulator. Ordinary
value-preserving polynomial reduction and every symbolic-coefficient case
retain field division. A direct regression compares positive-scaled
pseudo-remainders with ordinary field remainders, including negative leading
coefficients and exact division.

On Hypercurve's one-cell all-family exact Boolean sentinel, the ten-run
instruction median fell from 64,678,125 to 61,647,633 (4.7%), 80.8% below the
original 320,660,631 baseline. Heaptrack allocation events rose from 96,817
to 98,024 and temporary events from 6,165 to 6,461, while peak heap fell from
1.49 to 1.41 MiB; peak RSS measured 12.45 MiB. Eleven ordinary runs had a
6.229 ms complete median, a 4.193 ms preparation median, and a 0.332 ms
exact-polyline projection median. Every run retained 9 candidate pairs,
48 fragments, 2 classifications, 4 decided operations, no blockers, and
checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy,
all-feature and no-default-feature rustdoc, and default and no-default release
WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 executions at 5,896 coverage points and 19,157 feature
edges with no finding; LeakSanitizer alone remained disabled under ptrace.

### Single-owner product retention

Commutative product lookup probes both operands, but fresh results were
installed redundantly in both primary product slots. One retained edge is
sufficient to serve either operand order. Product retention now returns after
the first available canonical operand accepts the edge, tries the other
operand only when that slot is unavailable, and retains the established
secondary linear entry only when both primary slots are occupied. This leaves
the unused primary slot available for a distinct product and preserves the
existing repeated-power product chain.

An identity regression verifies that one fresh pair occupies exactly one
primary slot and that reversed multiplication returns the same retained
result. The existing direct/reversed, occupied-primary fallback, and repeated
small-power identity suites continue to cover the other cache schedules.

On Hypercurve's one-cell all-family exact Boolean sentinel, the rounded
ten-run instruction median fell from 31,366,779 to 31,293,247 (0.23%), 90.24%
below the original 320,660,631 baseline. Heaptrack allocation events fell
from 43,984 to 43,975; recorder-level temporary events remained 2,685 and the
postprocessor count remained 2,933. Peak heap remained 1.13 MiB, peak RSS
measured 11.26 MiB, and retained/leaked memory fell from 101.92 to 96.57 KiB.
Every measured run retained 9 candidate pairs, 48 fragments, 2
classifications, 4 decided operations, no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy,
all-feature and no-default-feature rustdoc, and default and no-default release
WASM library builds passed. The downstream AddressSanitizer region-Boolean
replay completed all 2,509 executions at 5,892 coverage points and 19,115
feature edges with no finding; LeakSanitizer alone remained disabled under
ptrace.

### One-limb reduced-word materialization

The checked native rational kernels produce reduced `u128` numerator and
denominator parts. Their final constructor always entered `BigUint` through
its `u128` conversion, whose general implementation grows a digit vector in a
loop even when the value fits one machine limb. Most geometric coefficients
in the downstream trace fit `u64`.

Reduced-word materialization now selects the direct `u64` `BigUint`
constructor independently for each fitting part and retains the original
`u128` conversion for wide values. This changes neither reduction nor cache
admission. A boundary regression compares a near-`u64::MAX` fraction and a
100-bit dyadic fraction with the arbitrary-precision rational constructor.

On Hypercurve's one-cell all-family exact Boolean sentinel, the rounded
ten-run instruction median fell from 31,293,247 to 31,154,077 (0.44%), 90.28%
below the original 320,660,631 baseline. Inclusive instruction cost beneath
`from_reduced_word_parts` fell from 4,754,793 to 4,617,528 (2.9%). Heaptrack
allocation events remained 43,975; recorder-level temporary events remained
2,685 and the postprocessor count remained 2,933. Peak heap remained 1.13 MiB,
peak RSS fell from 11.26 to 11.12 MiB, and retained/leaked memory remained
96.57 KiB. Every measured run retained 9 candidate pairs, 48 fragments, 2
classifications, 4 decided operations, no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy,
all-feature and no-default-feature rustdoc, and default and no-default release
WASM library builds passed. The downstream AddressSanitizer region-Boolean
replay completed the requested 2,509-run budget after 2,519 executions at
5,894 coverage points and 19,153 feature edges with no finding; LeakSanitizer
alone remained disabled under ptrace.

### Word-reduction denominator-shape tracing

The optional dispatch trace now classifies native odd-denominator reduction
into powers of three, five, or seven; mixed 3/5/7-smooth values; other small
odd values; other `u64` values; and wider values. This does not execute in
ordinary builds. Hypercurve's pathological benchmark can place its complete
mixed-family retained Boolean workload in one shared recording window and
print these raw counts with the existing rational reducer summary.

The one-cell trace recorded 3,027 odd-denominator reductions: 1,030 powers of
five, 56 powers of three, 93 powers of seven, 1,574 mixed 3/5/7-smooth
denominators, 72 other small denominators, 144 other `u64` denominators, and 8
wider denominators. Replacing the tuned binary GCD for the smooth group with
repeated exact divisibility loops was rejected: the ten-run instruction median
rose from 31,154,077 to approximately 31.316 million (0.52%) with unchanged
topology. Expanding canonical dyadic storage from odd magnitudes 63 through
127 was also rejected after it removed no allocations, retained seven extra
static rationals, and moved the median slightly upward.

### Lazy small general-fraction canonicals

Reduced native-word arithmetic formerly materialized every non-dyadic
fraction as a fresh `RationalData`, even when geometry produced the same small
coefficient many times. Positive and negative reduced fractions whose
magnitude and denominator are both at most 63 now use fixed arrays of lazy
canonical slots. This matches the established inclusive scalar and dyadic
boundary, adds no hash or lock allocation, and retains only entries a process
actually reaches. Integer and dyadic results still take their earlier, denser
caches first; larger fractions preserve direct one-limb materialization.

Independent product schedules cover positive, negative, and upper-bound
results and verify pointer identity as well as exact value. Bound sweeps on
Hypercurve's one-cell all-family Boolean sentinel measured ten-run instruction
medians of 27,614,683 at 7, 27,372,850 at 15, 27,205,906 at 31, and 26,882,288
at 63; the final retained build measured 26,883,298, compared with the
committed 27,757,309 baseline. The retained 63 bound
is 3.15% faster at this checkpoint and 91.62% below the original 320,660,631
baseline. Every run retained 9 candidate pairs, 48 fragments, 2
classifications, 4 decided operations, no blockers, and checksum 6.

Heaptrack allocation events fell from 37,651 to 34,370 and peak heap from
987.31 to 936.80 KiB. Process-lifetime retained memory rose from 89.49 to
167.77 KiB as the lazy canonicals populated, while peak RSS remained
effectively flat at 10.97 MiB. The increase is a fixed cache cost rather than
curve-size-proportional storage; the lower allocation count and working-set
peak therefore improve the large-curve limit.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and default and no-default
release WASM builds passed. The AddressSanitizer rational-arithmetic replay
completed all 2,509 requested executions at 1,834 coverage points and 4,646
feature edges with no finding; LeakSanitizer alone remained disabled under
ptrace. The downstream Hypercurve region-Boolean replay completed the same
requested budget after 2,706 executions at 5,989 coverage points and 19,311
feature edges with no finding.

### Tiny word-GCD table

The native binary GCD still spent 798,546 self instructions in the same
downstream profile. Operand tracing found 2,238 calls with both values at most
63, the largest individual shape bucket. A compile-time 64-by-64 `u8` table
now resolves that bucket before the subtraction loop. It occupies 4 KiB of
read-only data, performs no initialization or heap allocation, and is
exhaustively cross-checked against Euclidean reduction for all 4,096 entries;
the existing two-limb randomized suite covers the unchanged fallback.

The final ten-run Hypercurve instruction median fell from 26,883,298 to
26,798,608 (0.32%), or 91.64% below the original 320,660,631 baseline.
`gcd_word` self cost fell to 713,411 instructions (10.7%). Exact topology and
checksum remained unchanged. Heaptrack remained at 34,370 allocations, 2,702
recorder temporaries, 2,950 postprocessed temporaries, 936.80 KiB peak heap,
and 167.77 KiB retained memory; peak RSS measured 10.91 MiB.

The complete Hyperreal all-feature and no-default-feature suites, formatting,
strict all-target Clippy, warning-denied rustdoc, and both release WASM builds
passed, as did Hypercurve's all-feature suite. The Hyperreal ASAN rational
replay completed 2,509 executions at 1,838 coverage points and 4,663 feature
edges; the downstream region-Boolean replay completed the requested budget
after 2,716 executions at 5,998 coverage points and 19,363 feature edges.
Neither found an error; LeakSanitizer alone remained disabled under ptrace.

### Partitioned reduced-word canonical construction

Reduced native-word results previously probed the integer, dyadic, and
general-fraction canonical caches in sequence. Those result classes are
disjoint once the already-reduced denominator is known. Construction now
branches once on denominator one, power-of-two, or general form and consults
only the applicable cache. The private cache helpers consume those established
preconditions and use direct bounded indexing, avoiding repeated checked
subtraction, integer conversion, and denominator-shape tests. Small-integer
construction likewise checks its inclusive 64 boundary before direct indexing.
Tests cover the cached 64 boundary and uncached 65 neighbor in addition to the
existing dyadic and general-fraction identity checks.

On the one-cell all-family Hypercurve Boolean sentinel, successive ten-run
medians were 26,754,422 after denominator partitioning, 26,705,293 after
specializing the reduced cache helpers, and 26,664,017 after direct integer
indexing. The final result is 0.502% below the committed 26,798,608 checkpoint
and 91.68% below the original 320,660,631 baseline. Every run retained 9
candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The control-flow change leaves heap behavior unchanged at 34,370 allocation
events, 2,702 recorder temporaries, 2,950 postprocessed temporaries, 936.80 KiB
peak heap, 167.77 KiB process-lifetime retained memory, and 10.91 MiB peak RSS.
The complete Hyperreal and downstream Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and default/no-default release WASM builds passed. AddressSanitizer
completed the requested 2,509 rational-arithmetic executions at 1,829 coverage
points and 4,629 feature edges. The downstream region-Boolean replay completed
the requested budget after 2,706 executions at 5,985 coverage points and
19,266 feature edges. Neither found an error; LeakSanitizer alone remained
disabled under ptrace.

### Clone-shared expression identity

`Computable::internal_structural_eq` previously descended through both
expression graphs even when the two `Computable` handles shared the same
immutable `Arc<Node>`. This is common in exact geometry: retained source
coordinates are cloned across candidate, fragment, and result evidence, then
compared again during topology assembly. Every recursive child comparison
repeated the same avoidable descent.

Structural equality now accepts shared node identity before inspecting either
expression variant. Independently constructed equal graphs retain the existing
recursive comparison, so no numeric or symbolic equivalence rule changed. A
named composite-expression regression covers the shared-node case, and the
`computable_compare/compare_to_clone_shared_composite` benchmark retains the
workload. Its Criterion median fell from 12.848 ns to 3.630 ns, a 71.8%
reduction (3.54x).

On Hypercurve's three-cell all-family workload, which includes the first
transcendental rational-quadratic weights, same-source Callgrind instruction
references fell from 326,746,257 to 273,691,629 (16.24%). On the complete
67-cell, 100.5 MiB workload, matched ten-run native Boolean medians fell from
1.6343 seconds to 1.0095 seconds (38.2%). Preparation fell from 1.0640 seconds
to 949.8 milliseconds (10.7%), while the union phase fell from 539.3 to 26.75
milliseconds (95.0%, or 20.2x). Every run retained 2,883 candidate pairs,
3,248 fragments, 134 point classifications, 268 decided operations, no
blockers, and checksum 6.

The shortcut allocates and retains nothing. Heaptrack remained at 14,614,979
allocation events, 36.00 MiB peak heap, and 96.82 MiB recorder-inclusive peak
RSS for the complete workload. The release benchmark gained 160 bytes of text
(4,663,333 to 4,663,493 bytes); its total loadable size remained unchanged
because the linked layout displaced the same amount of zero-filled storage.

Validation passed across Hyperreal's complete all-target suite and fuzz-target
build, plus all-feature test suites in Hyperlattice, Hyperlimit, Hypersolve,
and Hypercurve. Hypercurve's strict all-target Clippy, all 37 UI tests, UI
Clippy, and release `wasm32-unknown-unknown` build also passed. AddressSanitizer
completed 2,509 `computable_approximation` executions at 5,271 coverage points
and 19,200 feature edges, while the downstream `region_boolean` replay
completed 2,704 executions at 5,984 coverage points and 19,292 feature edges.
Neither found an error; LeakSanitizer alone remained disabled under ptrace.

### Fixed-limb rational-operation GCD

After shared-node equality stopped dominating the three-cell profile, 1,107
balanced arbitrary-precision rational reductions drove 196,954 iterations
through `num_bigint`'s allocating binary shift/subtract loop. Right shift alone
accounted for 25,556,768 instructions (9.34% of the complete workload), with
another 11,234,924 in subtraction.

The existing allocation-free four-limb binary reducer is now const-generic and
adds an eight-limb tier. Rational-operation GCDs at or below 512 bits use the
smallest matching stack buffer; larger operands retain the existing backend
fallback. The focused balanced 512-bit cold-reduction median fell from
6.396 microseconds to 5.000 microseconds (21.8%). A deterministic regression
cross-checks the fixed reducer against `BigUint` at 257, 384, 511, and 512 bits
and preserves explicit fallback coverage above the tier.

On the same three-cell Callgrind workload, instruction references fell from
273,691,629 to 266,961,560 (2.46%). The complete 67-cell native Boolean
ten-run median fell from 1.0095 seconds to 965.8 milliseconds (4.33%);
preparation fell from 949.8 to 912.3 milliseconds (3.95%) and union from
26.75 to 24.40 milliseconds (8.80%). Every run retained 2,883 candidate
pairs, 3,248 fragments, 134 point classifications, all 268 operations decided,
no blockers, and checksum 6.

Heaptrack retained the same 36.00 MiB peak heap and 96.81 MiB
recorder-inclusive peak RSS. Allocation events rose 0.36%, from 14,614,979 to
14,668,175, while postprocessed temporary allocations fell by 67 to 3,743,028.
The release benchmark gained 6,080 bytes of text (0.13%) and 4,096 bytes of
total loadable size.

Validation passed for Hyperreal's all-feature tests, warning-denied all-target
Clippy, and fuzz-target build; all-feature suites in Hyperlattice, Hyperlimit,
Hypersolve, and Hypercurve; strict Hypercurve and UI Clippy; all 37 UI tests;
and the release WASM demo build. AddressSanitizer completed 2,509
`rational_arithmetic` executions at 1,830 coverage points and 4,630 feature
edges. The downstream `region_boolean` replay completed 2,706 executions at
5,989 coverage points and 19,320 feature edges. Neither found an error;
LeakSanitizer alone remained disabled under ptrace.

### Direct lifted determinant filters

Reusable in-circle and in-sphere filters now use `Incircle2Filter::from_reals`
and `Insphere3Filter::from_reals`, matching the other determinant filters.
Immediate callers retain `Real::certified_incircle2_sign` and
`Real::certified_insphere3_sign`; no preparation lifecycle remains.

The downstream Hyperlimit gate preserved the filter layout, query path, and
exact fallback. Retained-query medians improved from 35.430 to 34.545 ns for
in-circle and from 77.820 to 76.003 ns for in-sphere. Full evidence derivation
measured 1.716 us versus the 1.736 us baseline for in-circle and 3.433 us
versus 3.399 us for in-sphere; Criterion reported no regression.

### High-precision pi and exact-rational range reduction

The audited Many Digits C08 workload, `sin(6^(6^6))`, supplies an exact
120,605-bit integer argument and therefore needs roughly 120,700 bits of pi to
produce 100 decimal output digits. The historical Core2 program exhausted
memory, and its recorded Maple value is incorrect. Independent correctly
rounded MPFR and Hyperreal agree that the value starts
`0.95395374345732063524921114340552534258`.

Two independent costs were visible in the original Hyperreal path. The
deferred exact-rational reducer first computed pi just deeply enough to choose
the half-pi quotient, then immediately recomputed it at the finer precision
needed by the residual. Exact inputs of at least 4,096 bits now include the
requested residual precision in the quotient estimate, so the shared pi cache
serves both stages. Smaller inputs retain the narrower estimate: the existing
`sin(10^30)` sentinel remains at 2.081-2.107 us.

The remaining high-precision Machin series dominated the workload. Pi requests
with any fractional bit now use a binary-split Chudnovsky series with 64
fixed-point guard bits. The initial 4,096-bit gate was deliberately
conservative; a later audit of exactCore's binary-split Machin implementation
triggered a fresh-process sweep and found Chudnovsky already faster at one bit,
so only coarse nonfractional or unsupported requests retain the Machin
fallback. Consecutive absolute terms are bounded by a ratio below `2^-43`, two
additional terms cover the alternating tail, and the guarded integer square
root and final division are rounded once to the public approximation scale.
Abort checks occur throughout the balanced recursion and aborted results are
never published.

Fresh-process release timings show that there is no profitable negative-
precision Machin band:

| requested pi bits | Machin | binary-split Chudnovsky | reduction |
| ---: | ---: | ---: | ---: |
| 1 | 30.64 us | 22.17 us | 27.6% |
| 128 | 38.50 us | 24.91 us | 35.3% |
| 256 | 57.27 us | 26.84 us | 53.1% |
| 512 | 74.78 us | 32.47 us | 56.6% |
| 1,024 | 91.31 us | 44.46 us | 51.3% |
| 2,048 | 205.47 us | 72.55 us | 64.7% |
| 4,095 | 589.38 us | 141.09 us | 76.1% |
| 4,096 | 629.5 us | 142.3 us | 77.4% |
| 8,192 | 2.084 ms | 401.5 us | 80.7% |
| 16,384 | 6.936 ms | 1.280 ms | 81.5% |
| 65,536 | 93.185 ms | 15.947 ms | 82.9% |
| 120,700 | 316.110 ms | 48.136 ms | 84.8% |

For the end-to-end C08 approximation at 440 fractional bits, the original
matched probe took 643.026 ms. Reusing one sufficiently fine pi pass first
reduced that to 321.862-323.547 ms. With the retained high-precision kernel,
five fresh-process runs measured 53.601-58.327 ms (55.671 ms median), a 91.34%
reduction or 11.55x speedup. An immediate repeated `approx(-440)` is a
210-240 ns cache hit. The 100-decimal result and 128-bit sine, cosine, and
tangent integers match independent MPFR oracles.

Heaptrack at 120,700 pi bits reports 167,121 allocation calls and 67,178
temporaries for Machin versus 51,973 and 10,806 for Chudnovsky, reductions of
68.9% and 83.9%. Balanced splitting raises peak heap from 180.82 KiB to
400.20 KiB; uninstrumented peak RSS rose from 3.19 to 3.52 MiB. The complete
C08 probe remained at about 3.68 MiB RSS.

A cold counting-allocator probe confirms the same trade at ordinary
precisions. At 128 bits, Chudnovsky uses 94 allocations plus 10 reallocations
and 3,200 allocated bytes, versus Machin's 224 allocations and 6,096 bytes;
peak live memory falls from 1,072 to 480 bytes. At 1,024 bits, total allocation
operations fall from 1,459 to 416 and bytes from 70,256 to 17,680, with
essentially unchanged peak live memory. At 4,095 bits, operations fall from
5,711 to 1,501 and bytes from 715,456 to 80,720; balanced splitting raises peak
live memory from 4,544 to 7,448 bytes.

The code-size cost is bounded and measured. A minimal release probe gained
9,344 bytes of text and 12,288 bytes of total loadable size; its file grew
10,040 bytes. The default release rlib grew 9,832 bytes (0.142%). No public or
private scalar layout changed. MPFR cross-checks cover 4,096, 4,097, 16,384,
65,536, and 120,700 bits, plus 27 boundary precisions from 1 through 4,095,
alongside the exact C08 quadrant regression and an abort-path test. Lowering
the already-compiled kernel's gate is code-size neutral: the matched release
probe changed by -48 file bytes, -12 text bytes, and +4 total loadable
bytes.

### Structural opposite-scale certificate

Higher layers sometimes need to replay a canonical exact point whose linear
polynomial stores `-point` as its constant coefficient. Constructing another
negated `Real` solely to check that relationship allocated for symbolic values.
`Real::is_structural_negation_of` now compares the existing symbolic bases and
their rational scales directly. A `true` result is an exact certificate;
`false` remains inconclusive for identities that require normalization or
refinement. The method neither mutates caches nor adds a scalar field.

Permanent Criterion rows measure 14.47 ns for a matching `sqrt(2)` pair and
3.83 ns for an unrelated `sqrt(2)`/pi miss. The public regression covers
rational, pi-scaled, quadratic-surd, and opaque computable bases in both
directions, exact zero, same-sign rejection, and unrelated constants.
Hypersolve's strict exact-`Real` point comparison fell from the first complete
1.091 us path to 945.03 ns, while exact-`Real` represented-root sign fell from
139.8 to 58.48 ns. The corresponding warmed allocation profiles fell from 25
calls/1,400 bytes to 21/1,176 for comparison and from 3/152 to zero for sign.

Against the preceding clean algebraic-root snapshot, the default rlib grows
10,166 bytes (0.141%), from 7,229,290 to 7,239,456, and the all-feature rlib
grows 10,226 bytes (0.097%), from 10,558,926 to 10,569,152. The catalog now
contains 224 Criterion rows. Default/no-default and all-feature library suites
pass 610/690 tests, every all-feature target passes, and strict Clippy,
warning-denied rustdoc, release builds, every fuzz binary, API classification,
formatting, and diff hygiene pass.

### Architecture and measurement triggers

- Shewchuk expansion stages become applicable only if predicate traces in `hyperlimit` or
  `hypermesh` prove that near-degenerate floating inputs frequently reach the
  arbitrary-precision fallback.  The paper reports nontrivial ordinary-input
  overhead, so a scalar-only microbenchmark is insufficient justification.
- Further pi-kernel or AGM changes must beat the retained all-fractional-
  precision Chudnovsky path and the C08 end-to-end result; Machin remains only
  a coarse/unsupported fallback.
- Fraction-free LU/QR common-factor prediction belongs in the crate that
  owns a general matrix decomposition, not in the exact scalar substrate.
- Additional arctangent table points or rectangular splitting require a measured
  precision/input band that remains series-dominated.  The retained two-thirds point
  captures the largest residual in the current exact-rational interval without
  growing the shared-constant representation.

## Regression Triage

When a scalar row regresses:

1. Regenerate traces first, separately from Criterion.
2. Check whether the row moved from a specialized path to a generic path.
3. If the trace path is unchanged, suspect code layout, extra clone/certificate
   rebuilds, or rational reduction counters before changing algorithms.
4. Re-run the smallest affected Criterion filter, then one cross-crate guard
   from `hyperlattice` and one from `hyperlimit`.

For this snapshot, the most important regression sentinels are:

- `scalar_trig/hyperreal/(1e6|1e30|1000pi_eps)/(sin|cos)`: under 100 ns
- `scalar_trig/hyperreal-rational/1000pi_eps/(sin|cos)`: under 1 us
- `structural_query_speed/pi_minus_three_*`: sign/facts around 35-40 ns
- `computable_transcendentals/*_cached_*`: under 45 ns
- `matrix3|matrix4/hyperreal*`: no broad regression after clone or symbolic
  representation changes

## Explicit fixed-decimal display view, 2026-10-09

`Real::fixed_decimal()` borrows a Display view over the existing bounded
absolute-precision Computable formatter. It is an approximate presentation
boundary, so unresolved exact-zero identities can render at a requested number
of fractional places without proving a nonzero scientific leading bit. Native
values and predicates are unchanged. General alternate/scientific formatting
still needs a separate bounded-failure audit.

The [point-consumer campaign](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-point-consumers/manifest.json)
retains a timed formatting-stall witness, five scalar regressions, a doctest,
all-feature scalar tests, strict Clippy and documentation checks. Five sequential
release processes pinned to CPU 0 measured 1,000 repeated calls to
`format!("{:.6}", value.fixed_decimal())` per row. Expression construction and
first/last string verification are outside timers. Median costs were
0.295 microseconds for an unresolved zero native distance,
0.720 microseconds for pi and 0.601 microseconds for pi times
1e-100. The exact strings `0.000000`, `3.141593`, `0.000000` match across all
trials. These are capability costs with warm native evidence; no matched
speedup, allocation count or scalar-library size change was measured. The
combined probe's RSS includes the existing million-sample DRC fixture and is not
attributed to this formatter. Requested precision, magnitude and underlying
expression work remain outside any claim of a total resource bound.

## Owned polynomial coefficients, 2026-10-09

Bounded Laurent/radical recognition now scales owned coefficients in place,
consumes each left coefficient once when multiplying by a monomial, and moves
the sole coefficient out before inversion. This removes vector copies while
preserving arithmetic and insertion order, recognition limits, and fallback.
Public APIs, scalar layouts, persistent caches, and decision strata are unchanged.

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-17.json)
compares production revision `86b6212d9` with only this scalar file changed.
An independent Fraction oracle verifies 126 identities. Five fresh processes
per version measure construction and first, warm, and cloned public normal-form
queries, with identical exact answer witnesses. Requested Rust allocation
counts repeat identically across all five runs. First-query totals for 1,000
inputs are:

| Identity family | Allocation calls, before → after | Requested bytes, before → after |
| --- | ---: | ---: |
| Multiradical square | 79,833 → 77,118 | 4,380,488 → 4,321,048 |
| Quadratic reciprocal | 35,155 → 33,155 | 1,674,120 → 1,642,120 |
| Pi parameter transport | 40,150 → 40,150 | 4,185,648 → 4,185,648 |
| Radical Laurent transport | 1 → 1 | 8,000 → 8,000 |
| Opaque linear atom | 35,150 → 30,150 | 3,353,648 → 3,233,648 |
| Conjugate product | 45,538 → 43,538 | 2,822,592 → 2,790,592 |

Construction allocations and retained bytes are unchanged. The radical Laurent
inputs already reduce to rationals during construction; their timer-scale query
results do not establish a normalization speedup. Separate uninstrumented
timing processes use 4,096 inputs per family. Summed operation-time medians are
175.469 ms before and 157.924 ms after, with substantial sample variation even
in unchanged controls. No statistical significance or application speedup is
claimed. Allocation counts exclude allocator metadata and native C/GMP heaps.
The timing probe's ELF grows 184 bytes while its text section shrinks 112 bytes;
the allocation probe's ELF grows 168 bytes.

Validation passes 762 default and 849 all-feature scalar tests, 297 selected
curve tests, formatting, and strict release scalar/curve Clippy. The original
full-board test passes its unchanged 120 worker CPU second gate; process CPU
time is 57.01 seconds, and the harness does not print worker CPU time on success.
Five paired processes preserve all 231 historical capability rows. Two fresh
report processes per version preserve complete twelve-check report bytes for
both full boards, including the fixed IPC sidecar: 1,543,306 and 291,822 bytes.
This admits the ownership change alone. The separate native-source candidate
still fails the original runtime gate and remains provisional.

## Initial Laurent reconstruction prototype (rejected)

The [bounded reconstruction trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-27.json)
reuses the current π-Laurent recognizer to rebuild rational/radical coefficients
without increasing its depth or work limits. Five focused tests pass, including
50 independent binomial identities, rational cancellation, abort retention and
unsupported forms. All forty original capsule areas compact and their total
proves exactly equal to the analytic formula; the original aggregate is still
Unknown. The exp/log representation used by general integer powers remains an
explicit unsupported case, with the initial failed trial retained.

The initial scalar API and implementation were held as prototypes pending curve
integration, complete validation and cost/allocation/size evidence. These results
established a focused completeness opportunity, with no speedup claim.

The [sign-retention counterexample](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-29.json)
rejects that prototype as written. Two near-zero expressions retain certified
positive/negative signs before reconstruction but lose them afterward, even at
a later 512-bit query. The repair must transfer the existing valid sign proof
to the equal reconstructed payload, preserve scaling and abort state, and keep
the original query budgets. The full counterexamples are retained; that version was not admitted.

The [sign-proof repair validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-31.json)
transfers an already valid exact-sign certificate to the equal reconstructed
payload. Both original near-zero counterexamples now retain their signs at
precision 0 and -512, including negative outer scaling and repeated compaction.
No approximation cache is copied and recognition limits remain unchanged.
Isolated validation passes 768 default and 855 all-feature scalar library tests,
2,420 curve tests (28 existing ignored), strict lint/docs, and the unchanged board
gate. The final source adds only the API inventory classification; all 950 scalar
library/integration tests pass. The subsequent admission record below adds
consumer/report replay and matched resource measurements. The earlier rejected
source and raw counterexamples remain archived.

## Bounded Laurent reconstruction admission, 2026-10-09

`Real::compact_pi_laurent` now reconstructs the existing bounded π-Laurent
certificate with rational/radical coefficients. It preserves the rational scale,
abort signal and an already valid exact-sign certificate. Opaque coefficients or
existing recognition limits return `None`; the depth-64, 512-node, eight-term and
eight-radical limits are unchanged. General exp/log integer-power graphs remain
outside the recognizer. Three curve loop-area consumers use this optional result
to keep subsequent exact sums representable.

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-33.json)
retains this as a completeness repair with measured costs. The complete forty-loop
analytic area is now exactly decidable. Validation includes 768 default and 855
all-feature scalar library tests, 950 all-feature scalar library/integration
invocations, 2,420 curve tests (28 existing ignored), and 1,559 DRC tests, plus
strict lints/docs and the unchanged board gate. The library invocations overlap;
these are not counts of distinct tests. All 231 historical capability witnesses
and complete twelve-check report bytes for both full boards remain identical.
The inherited snapshot's missing committed via fixture was restored unchanged;
the failed file-read run and complete passing rerun are both retained.

Five fresh processes per version and measurement mode cover 54 construction,
first-query and repeated-query rows over nine exact shape families. First contour
queries cost more: the huge-coordinate capsule median rises from 28.633 to 62.418
microseconds. Capsule region queries retain substantially less Rust heap and have
lower measured medians; some circle and rectangle rows cost more. Exact allocation
samples repeat in all five trials. The timing ELF grows 4,640 bytes and the separate
allocation ELF 4,592 bytes; each text section grows 3,264 bytes. See the curve
performance table for representative rows and the complete raw cost record for
all samples. No uniform optimization, statistical significance or application
speedup is claimed. No broader native-stroke prototype is admitted here.

The [post-repair native profile](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-35.json)
recovers 10,493 cycle samples with zero losses. Bounded polynomial normalization
accounts for 50.399% of sampled cycles and the explicit compaction path 0.754%
in recovered stacks; inclusive groups overlap. Comparison, zero, point equality
and sign queries remain substantial callers. This separate frame-pointer build
is diagnostic, with an unchanged source inventory and complete board pair. Its
211.730 worker CPU seconds are perturbed timing, not release admission evidence.
The no-inline decoder can omit wrappers, so named caller groups do not measure
complete check durations. A reuse diagnostic is planned before considering any
persistent certificate cache; no such cache is admitted by this profile.

The [full-fixture reuse diagnostic](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-36.json)
observes 290,920,402 compound-form computations. Of these, 98.613% produce
rational/radical Laurent forms without opaque atoms; 214,338,451 computations
(73.676%) repeat a previously covered expression identity within bounded windows.
The 16,384-entry windows reset 5,748 times. Weak references prevent address reuse
without changing strong reference counts. The original per-call memo also serves
79,576,242 hits; these are counted separately from recomputations.

This isolated instrumentation passes 16 scalar/curve regressions and completes
both original boards with the same 12/197 findings. Main production source is
unchanged. Counts combine recursive subexpressions and top-level queries;
inclusive work totals overlap. They do not predict cache hit rates, saved CPU,
memory use or admission. Top-level reuse still needs to be separated before
choosing a cache location, and any candidate must preserve cold/warm decisions,
proof limits, abort behavior and serialization. No persistent cache is retained.

The [root-query diagnostic](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-37.json)
separates entry-point calls from recursive work. Among 20,118,580 root queries,
116,711 (0.580%) repeat a recognized expression at the identical depth budget
within the tracking windows. Those repeated queries consume 3,114,953 of
432,660,224 recorded node-budget units (0.720%). No recognized/unrecognized
transition occurs for a repeated identity/budget pair in the observed windows.
Sixteen focused tests pass and both complete boards retain 12/197 findings; the
instrumented runtime gate still fails. Source hashes and raw records are retained.

A root-only persistent cache is declined before implementation on this evidence.
The counters do not bound reuse outside their windows or predict weighted CPU
savings. Recursive reuse remains unproved at the recognition limits. The next
local trial targets repeated bounding-box comparisons already identified by the
profile; no persistent certificate cache or performance improvement is admitted.

## Per-call normal-form memo experiments (2026-10-10)

All seven memo experiments below are rejected. Production runtime is unchanged.

Three isolated sharing trials preserve 19,140 recognition-frontier receipts but
fail the measured resource tradeoff. [Term-vector sharing](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-61.json)
slows 20 of 24 timing medians; [whole-result sharing](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-62.json)
slows 14 and retains the extra allocation in two query families.
[Caller-directed sharing](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-63.json)
removes those allocation regressions but slows 19 medians, including several
first/warm queries with nonoverlapping sample ranges. All three are rejected.
Raw timings, allocations, binary sizes, source patches and failed comparisons
remain available; no persistent cache or sharing representation is retained.

The [unused-root-entry trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-64.json)
keeps the original owned representation and omits only the final root memo entry,
which would be dropped before any lookup could consume it. All 19,140 query
results, work-budget outcomes and recursive entries match. The raw receipts
differ in 5,220 cases solely because that final entry is absent. The diagnostic
also checks reference counts and approximation caches after each query; a separate
Fraction oracle supplies 126 exact identities. These are scoped checks, not a
proof of the complete recognizer.

Across five alternating fresh processes per version and mode, five cloned-query
families each save 667 allocations and 42,688 requested bytes per 1,000 fixtures.
All other allocation metrics are unchanged, including retained and peak bytes.
Thirteen of 24 timing medians improve; ratios range from 0.950 to 1.040, with the
largest regression having overlapping sample ranges. All five allocation-saving
rows improve their medians, but no uniform speedup is claimed. The timing and
allocation executables grow 3,416 and 3,432 bytes. This trial advanced to broader
validation on that evidence; the production measurements below determine
retention.

The [broader native check](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-65.json)
passes 880 serde-enabled scalar test invocations, 12 tests in three focused curve
integration binaries, and strict release curve/DRC Clippy. Both complete boards
retain 12/197 findings, but the unchanged 120-second gate fails at 195.668 worker
CPU seconds. This single run establishes no application speedup. The following
gate isolates the scalar omission against admitted production source. Full native
curve/DRC validation, native-source admission and the complete plan remain open.

The [production-only validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-66.json)
passes 768 default scalar library tests, 950 all-feature scalar library/integration
invocations, 2,430 curve tests (28 existing ignored), and 1,559 DRC library plus 35
integration tests. The scalar counts overlap. Formatting, strict Clippy/rustdoc
and the original board gate pass; the board run uses 54.36 process CPU seconds
and retains 12/201 findings. An input audit restores 261 missing committed
configuration/fixture files from exact blobs before validation; its initial
failure is preserved. No Rust file differed from the committed baseline before
the one-file scalar patch.

The [production resource gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-67.json)
rejects root-entry omission. Fifteen of 24 timing medians are slower. Conjugate
construction, first and cloned queries regress 3.5%, 10.5% and 4.6% with
nonoverlapping sample ranges; the warm median is 9.6% slower with overlap. All
samples, including candidate outliers, are retained. Five cloned rows still save
667 allocations and 42,688 requested bytes per 1,000 fixtures, with unchanged
retained and peak bytes; both executables grow 3,344 bytes. Under performance
before memory, those savings do not admit this implementation. The reason for the
timing differences is unestablished, and no uniform or application speedup is
claimed. Complete report replay was not run after this rejection; its prepared
runner is retained.

[Memo-index borrowing](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-68.json)
uses a fresh production baseline with the original root memo behavior. Both
variants pass four focused tests and strict checks; all 19,140 raw frontier
receipts match each other and the earlier diagnostic corpus. The
[resource gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-69.json)
rejects this version: 20 of 24 timing medians are slower, the median ratio is
1.140, and the maximum is 1.274. Thirteen query regressions have nonoverlapping
sample ranges. Nine query rows save allocations: two per multiradical fixture,
three per pi-transport fixture and one per opaque-linear fixture. Retained and
peak bytes are unchanged throughout. Executables grow 1,864/1,880 bytes. Every
sample remains available, and no broader suites or reports were run after this
rejection. A [static result-consumer alternative](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/memo-consumer-candidate.json)
has now passed the focused gate below; the timing cause remains unestablished.


[Static memo consumers](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-70.json)
retain the owned return type and original root entry. Multiply, square and
square-root consumers can borrow nonempty closed entries from the existing memo;
opaque results keep the original ownership path. Four fresh focused tests and
strict checks pass, with the unchanged baseline validation reused by verified
hash. All 19,140 raw recognition-frontier receipts remain byte-identical.

The [resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-71.json)
retains five initial alternating process pairs per mode and one bounded ten-pair
timing follow-up on the same executables and workload. The initial radical-Laurent
construction median regresses 3.3% with nonoverlapping ranges; the follow-up ratio
is 1.0093 with overlap, and the combined ratio is 1.0242. Across all fifteen samples
per variant, sixteen of 24 timing medians improve and eight worsen; ratios range
from 0.9629 to 1.0246, with overlapping ranges throughout. Every adverse sample
remains available. Overlap does not establish equivalence or erase the initial
regression; no statistical significance or application speedup is claimed.

Nine first/warm/cloned rows save allocations: two per multiradical fixture,
three per pi-transport fixture and one per opaque-linear fixture. All five
allocation samples repeat exactly per variant, and retained/peak bytes remain
identical throughout. Both executables grow 13,808 bytes. This advanced the trial to broader
production validation, without runtime admission. The subsequent production
resource gate below determines retention. The wider native prototype and the
complete property plan stay open.


The [production validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-72.json)
removes only the diagnostic test module from that candidate. It passes 768 default
and 950 all-feature scalar test invocations (overlapping sets), 2,430 curve tests
with 28 existing ignored, and 1,559 DRC library plus 35 integration tests. Formatting,
strict Clippy and rustdoc pass. The unchanged board gate passes at 54.85 process
CPU seconds, with the expected 12/201 findings and 892,000 KiB peak RSS. The source
audit verifies all 24,686 candidate inputs, including the 261 previously restored
non-Rust inputs, and all 1,155 main-worktree source hashes remain unchanged.
This single board run establishes no application speedup. The following resource
gate determines retention; complete report replay was still pending at this stage.


The [fresh production resource gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-73.json)
rejects static consumers. Fifteen of 24 timing medians are slower; the median
ratio is 1.0167 and the maximum is 1.3783. Quadratic-reciprocal first and warm
queries regress 11.5% and 37.8%, with nonoverlapping sample ranges; cloned queries
regress 21.9% with overlap. All rows and outliers remain available, including
favorable warm-query results and already-reduced radical-transport controls.
The timing differences have no established cause, and no statistical significance
is claimed.

The same nine query rows save allocations, every allocation sample repeats exactly
per variant, and retained/peak bytes remain unchanged. Both executables grow
13,832 bytes. Those lower-priority savings do not admit this implementation.
The earlier focused measurements, bounded follow-up and complete passing
production validation are retained. Full report replay was not run after the
rejection; its prepared runner remains available. A
[shared compound-expansion helper](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/memo-shared-expansion-candidate.json)
was recorded as a separate hypothesis with the same exactness and resource
gates. It is not an established explanation or fix for these measurements.


The [shared-expansion focused gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-74.json)
moves only the compound-expression match and its existing opaque fallback into
a nongeneric helper. Cheap recognition, arithmetic order, memo completion and
budget charging remain unchanged. Four fresh focused tests and strict checks
pass, and all 19,140 raw receipts match the original baseline. Baseline checks
are reused only after verifying their source and receipt hashes.

A separate production source tree removes only the diagnostic module and verifies
24,686 inputs before the early resource probe. This trial measures that production
library from the outset. The focused checks alone do not admit it.


The [shared-expansion production resource gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-75.json)
rejects this seventh memo variant. Fourteen of 24 timing medians are slower, with
a median ratio of 1.0100 and maximum 1.0461. Conjugate first/warm/cloned queries
regress 3.6%/3.9%/4.6%; warm ranges do not overlap. Opaque-linear construction/warm
medians regress 4.0%/4.4% with overlap. Favorable multiradical and pi-transport rows,
already-reduced radical controls, and every adverse sample remain recorded.

The same nine query rows save allocations with exactly repeating samples and
unchanged retained/peak bytes. Timing/allocation executables grow 11,760/11,776
bytes over baseline. The timing executable and its text section are 2,072 and
1,328 bytes smaller than the prior static-consumer binary, respectively. The
emitted-symbol inventory confirms compound-helper code, but is not a causal
explanation or inclusive cost measurement. These lower-priority savings do not
admit the mixed timing tradeoff. No statistical significance is claimed.

Full production suites and complete reports were not run after this early
rejection; the earlier static-consumer validation does not cover this distinct
source. This closes the current memo-ownership sequence without a runtime change.
The separately profiled arc-membership endpoint path is the next source review;
removing a later equality retry must not be assumed to preserve completeness.


The [formatting frontier audit](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/assessment.json)
returns to the preserved unresolved-hypot formatting stall after the endpoint
experiment was closed. It links the unchanged admitted scalar library and runs
96 separate processes: twelve input families, four formatting modes, and fresh
or explicitly prepared inputs, all at decimal precision six. Every prepared
interval request at binary precision -128 succeeds.

Seventy-eight cases return. Eighteen alternate/lower/upper scientific queries
on unresolved zero, translated cancellation and the original unresolved hypot
reach the external three-second cutoff during formatting. Fixed decimal output
completes every case. These are bounded process observations, not proof of
nontermination, a matched benchmark or a typed library budget. Each child also
has a recorded 512 MiB address-space cap; no other process failure occurs.

Independent rational reference values, pi/square-root brackets and exact
trigonometric identities check the returned digits. Two fixed outputs for the
negative unresolved 1e-40 offset differ only in rounded-zero sign. Both tested
preparation states print `0.000000`; this does not establish a numerical error
or cache-history divergence. All original sources and raw outcomes are retained.

No runtime repair is admitted. The next isolated candidate must preserve
scientific significant-digit intent and distinguish an unproved nonzero value
from a proved zero. A checked formatting boundary should expose finite refinement
limits and typed outcomes; a precision cutoff alone is not a universal time or
memory bound. Deeper preparation, rounding carries and existing downstream
report bytes remain required coverage before any retention.

The isolated checked scientific formatter now passes
[complete scalar validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/checked-scalar-validation.json):
858 default-feature tests, 962 all-feature tests and 26 doctests, with no ignores.
Its earlier focused record includes strict Clippy, rustdoc and formatting checks.
The [expanded frontier](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/checked-frontier.json)
preserves all 3,816 receipts across two process orders, preparation, cloning and
concurrent queries. Every returned string matches independent exact reference
bounds. Twelve old scientific-format process cutoffs become typed `UnknownZero`
outcomes; the six alternate-format cutoffs remain outside this checked API.

The [resource characterization](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/checked-cost.json)
retains five fresh alternating samples per variant and measurement mode. Twelve
of 22 common timing medians improve and ten cost more. Pi queries cost about
3.7 times the existing approximate formatter; first queries on 1,000 huge/tiny
pi-scaled values retain 384,000 requested Rust bytes. Every output is checked
on every iteration, all common checksums match, and allocation samples repeat
exactly. Typed failure rows have their own costs, without a legacy timing ratio.
These paths provide different rounding and completion guarantees, so this is
API cost characterization rather than a drop-in optimization comparison.

No runtime change is admitted. A separate candidate will test whether values
with an exact nonzero class can avoid the full structural zero query. The
measured costs do not establish that query as their cause. Its proof receipts,
resource tradeoff and downstream compatibility still need verification; the
existing formatting traits and the complete property plan remain open.

The [exact-class zero precheck](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/class-precheck-cost.json)
is not retained. Its separate source passes the complete scalar suites and all
3,816 receipts in both process orders, but every allocation, retained-byte and
peak-byte measurement is identical to the first checked candidate. Twenty-one
of 28 timing medians are slower, seven faster, with all sample ranges overlapping.
Neither a timing cause nor equivalence is established. The 16/32-byte executable
reduction does not justify an extra branch without a demonstrated benefit higher
in the preference ladder. All five sample pairs and both sources remain retained;
sampling is closed. Downstream validation proceeds with the first checked
formatter, whose explicit certification costs remain as reported above.

The first checked formatter now passes
[downstream validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/downstream-checked-scientific.json):
2,430 curve tests with 28 documented ignores, 1,559 DRC library tests, 35 DRC
integration tests, and strict curve/DRC Clippy and documentation checks. The
unchanged original board gate passes at 54.44 process CPU seconds. Both fresh
replays preserve all 231 historical witnesses. Complete twelve-check reports
repeat byte-for-byte and match the admitted reports: CPArti has 1,543,306 bytes
and 2,605 findings; HVP109A has 291,822 bytes and 654 findings. This is downstream
compatibility evidence, not a matched application speedup or native admission.

An additional [exact rational audit](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/rounding-cell-audit.json)
verifies all 2,256 returned corpus strings against their nearest-even rounding
cells, including asymmetric decade carries and exact tie inclusion. It uses
only rational arithmetic and independent reference enclosures, strengthening
the earlier high-precision decimal reference check. Compatibility with the
existing native worktree remains the final scoped integration check before
retaining this API. Existing formatting traits and broader property work remain
open.

The first checked formatter is now
[retained](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/retention.json).
The separate native combination passes 860 default-feature scalar tests, 964
all-feature tests, 26 doctests, 72 focused native curve/DRC tests and strict
checks. Its 3,816 receipts match the production candidate in both process orders.
The final review verifies 253 artifact references and exact identity between
the seven staged formatter files and the validated production candidate.
Worktree runtime/test source also matches the validated native combination.

That review initially found a documentation-only mismatch: the native snapshot
had omitted the existing `cached_rational_interval` README table row. The failed
review is retained, and the corrected check preserves exactly that row without
including it in this API commit. No runtime or test change resolved this metadata
failure. The [updated main source guard](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-10-hyperreal-formatting-frontier/integrated-main/sources.json)
records the resulting worktree, including its still-unadmitted native prototype.
The original native performance failure, existing formatting-trait stalls,
underlying total-work limits and the wider property plan remain open. No complete
workspace/pre-push matrix or native admission is claimed.

## Exact atan quarter turns and periodic replay — 2026-10-15

Extend the existing integer-pi certificate to integer quarter turns. The exact
rotation swaps signed sine/cosine numerators; retained rational and quadratic
arguments remain in their native scalar forms. A single bounded Laurent
projection, attempted after cheap trigonometric recognition fails, proves
reconstructed periodic interpolation such as
`a*(1+q) - (a-2*pi)*q = a-pi`, where `a=atan(4/3)` and
`q=(pi-2*pi)/(2*pi)`. This closes native circular STEP split/archive replay;
it does not add a scalar carrier, serialized tag or persistent cache.
The leaf-only `exact_rational` contract and general linear recognizer are unchanged.

The broader prototype that searched Laurent coefficients at every multiply in
general inverse-trig recognition is **rejected**. Its complete matched corpus
retained output receipts but measured 1.384127 times baseline frustum replay and
1.653519 times retained arc-witness replay. Its patch, new files and raw trials
remain available. An unrelated full scalar catalogue was interrupted during a
baseline million-bit GCD workload; that partial run earns no comparison credit.

The narrower implementation has three alternating CPU-0 pairs for 134 selected
`scalar_micro` cases and 124 selected `numerical_micro` cases. Median case ratios
are 0.997985 and 1.001211; maxima are 1.082050 and 1.073026. The largest rows are
negative structural-sign queries (18.526 to 20.046 ns) and cached asin at 96 bits
(34.292 to 36.796 ns). Criterion uses ten samples, 10 ms warmup and 30 ms requested
measurement per case; exact selection regex, raw samples and estimates are saved.
These are short affected-group probes, not full-catalogue or controlled-host
speedup claims. Executable sizes change by -520/+4,464 bytes respectively.

The [source-bound admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-circles/README.md)
retains full native/curve/import comparisons, including the initial unfavorable
geometry series and its one predefined complete replication. Exact semantic,
replay and negative controls, 1,050 all-feature and 937 minimal-feature scalar
results, full predicate/curve/solver downstream suites and actual WASM execution
qualify the new domain. Root strict-drill 16/32 failures remain open. The bounded
recognizer does not establish operation-wide time, coefficient-size, retained
memory or cancellation limits, and no release/formal/coverage gate closes here.
