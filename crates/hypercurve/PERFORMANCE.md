# Performance and Reference Audit

Cross-crate measurements live in
[`COMPARATIVE_BENCHMARKS.md`](COMPARATIVE_BENCHMARKS.md). They are kept separate from
this exact-path audit because peer crates use different numeric and topology contracts.

This document records how every source in the README reference list maps to
`hypercurve`, which ideas are already embodied by the implementation, and which
optimization experiments were retained or rejected. The governing constraint is
that a speedup may not weaken exact topology, erase retained evidence, or move a
finite approximation across a predicate boundary.

## Parallel pair benchmark (2027-01-02)

Run [the pair regression](scripts/test-offset-pair-bench.sh) with
`sh scripts/test-offset-pair-bench.sh --all-features` from this crate.
It runs the `bezier-pair-intersection` group of the offset benchmark.
The three quadratic cases require one isolated contact, one partial
overlap and an empty intersection respectively. An incomplete report
fails the measurement.

For the cubic with controls `(0,0), (1,2), (2,-2), (3,0)`, the left
offsets at distances one and two each have two interior cusps. A single
`Curve2` cannot span either pair of cusps. The benchmark isolates them
and constructs both connected three-span paths before timing. Each timed
iteration intersects the complete paths and checks the recovered source
parameters. The only contact joins the first span of the unit offset
to the middle span of the double offset. Both parameters retain their
algebraic selections.

The [August component measurements](#exact-parallel-pair-component-checkpoint-2026-08-02)
describe the earlier kernel workload. The cubic row now includes path
intersection, span ownership and contact checks.

## R24 per-output parallel fidelity (2026-11-04)

At baseline `628ede94d28404cd9e81b85442c81102de6c35d4`, extracted curves
have no per-output fidelity query. The corrected missing-API witness fails to
compile there; an initial metadata-only prototype then demonstrably loses the
receipt at native SVG reload. Hypercurve's immutable parameter lineage owns
this repair (P15/P19/P20/P27/P36). The published domain is the existing
`approximate_parallel_blend2d_certified` primitive path constructor, with
exact restrictions, reversal, copying, native spans, similarities and the
existing native SVG affine image backend. Its smooth-path and moving-corner
preconditions are unchanged. This is a provenance and interchange extension,
not a performance-only refactor or a general closure claim.

`Curve2::parallel_fidelity` borrows one shared construction: the original path,
source index, original signed distance, construction source span, consumed
qualification, metric and verifier leaf count. Exact-image receipts carry zero
error without asserting same-parameter correspondence. Fitted quadratic/cubic
spans retain the verifier's continuous same-parameter Euclidean bound. The
range accessor intentionally reports the original certified span; later exact
restrictions retain a conservative bound, and `source_parameter_at` uses the
existing selected-parameter/lineage authority without scalar projection.
Earlier construction errors remain visible through the immediate source;
this receipt does not silently add them into an end-to-end error budget.
`Curve2::try_from(curve.geometry().unwrap().clone())?` explicitly creates an
unverified source model. Allocation identity is only a sharing accelerator.

Similarities transport the bound by their positive scale. An affine SVG image
retains its actual map and uses the certified operator upper bound
`|a|+|b|+|c|+|d|`; the reference is the transformed original parallel, never an
offset commuting through a shear. Its realized image has fresh incidence
identity. Consecutive affine native restrictions and image maps compose;
reversal pairs and identity maps cancel. Circular restrictions retain their
actual charts, rather than applying a false affine parameter identity. Shared
source paths, shallow debug views and edit normalization avoid copying the
construction DAG into a tree; arbitrary composition still has no uniform cost
bound.

Native SVG tags 33–39 retain source constructions, checked root receipts and
exact edits in the existing graph grammar. A decoder revalidates source paths,
indices, spans, candidate geometry and bounds under STRICT. Serialized flags
never establish a proof; a weaker historical qualification remains weaker.
The caller's `SvgOptions.max_parallel_verification_depth` (default 64) controls
actual verifier subdivision, independently of a serialized generation request.
An actually reached cap returns a named size limit; cancellation/exhaustion is
typed before publication, and a larger-budget retry is not poisoned. Existing
byte/collection/dependency-depth guards remain. These are not bounds on total
work, coefficient growth, allocation, latency or all nested solvers. Export
keeps annotated lines/arcs as paths to avoid dropping the receipt in a string
conversion; see [migration](../../docs/MIGRATIONS.md#per-output-parallel-fidelity-2026-11-04).

The maintained pilot covers mixed exact/fitted output, both policies, scalar
and selected algebraic cuts, reversal/reflection/scaling, shear, circle chart
edits and native spans, explicit unverified reconstruction, the independent
`t³` versus chord error of 3/8, 128 repeated edit pairs, successive nonzero parallels retaining both receipts, original quadratic
normal formulas, native replay in a fresh child process and subsequent edits.
Separate graph adversaries reject invalid references/ranges/bounds and test
actual depth exhaustion, cancellation and successful retry. A HyperBRep
planar-image consumer restricts/reverses these outputs, saves/reloads them and
queries the retained planar source before another edit. None of this proves
that arbitrary filled arrangements, all other consumers, machine commands or
lossy exports preserve this new receipt. Those R24 obligations remain open;
no region/quantization or moving-join policy is replaced.

A reproduced downstream failure showed that BRep persistence kept only native
controls. Its new `ParallelFidelity` pcurve record uses Hypercurve's same exact
graph, with no display projection or second geometry solver. Scalar-free graph
inspection counts actual definitions/backwards references, polynomial degree,
variable controls/weights/knots and dependency depth before BRep scalar decoding.
BRep also charges the declared independent proof-replay depth to `solver_steps`;
the historical generation request cannot authorize work. Four restrictive BRep
admission controls reject these records before decoding; corrupt scalar CBOR
still permits syntax inspection, but strict native replay rejects it. Larger
admission limits recover. Native graph byte/definition-depth limits remain
separate from arithmetic, total work and memory. The source-only planar bound
is not silently converted into a spatial Euclidean bound.

The native cost probe runs three alternating process pairs, five cases and
12 calls per case/process (360 completed Certified calls). Registry versions,
features, allocator, source formulas and candidate generation are matched; the
baseline lacks the newly required fidelity/replay work. Raw geometry artifacts
agree in all five cases, and the plain native control is byte-identical.
Annotated native artifacts intentionally grow: construction 1,766 to 4,222
bytes, and the retained quadratic after edit/replay 1,200 to 4,308 bytes.

| Completed probe | Median time, base → candidate (ms) | Requested bytes, base → candidate | Allocation calls, base → candidate | Logical peak bytes, base → candidate |
| --- | --- | --- | --- | --- |
| Plain edit and native replay | 0.094 → 0.094 | 57,851 → 57,963 | 351 → 351 | 18,392 → 18,440 |
| Construct mixed parallel | 0.797 → 0.959 | 603,512 → 604,448 | 11,800 → 11,805 | 44,760 → 45,304 |
| Construct and edit | 0.898 → 0.951 | 615,880 → 619,080 | 11,908 → 11,919 | 44,760 → 45,304 |
| Construct, edit and recheck native replay | 0.960 → 2.042 | 666,107 → 1,434,108 | 12,208 → 24,094 | 44,760 → 94,464 |

| Construct, edit and recheck BRep native replay | 0.930 → 1.874 | 637,784 → 1,310,686 | 11,991 → 23,636 | 44,760 → 80,141 |

These are descriptive observations under concurrent validation load, not
confidence intervals, a speedup, or a performance nonregression admission.
The recheck's additional proof work is material. Allocation traffic counts
requested payload (including reallocations), and logical peak excludes
allocator overhead/RSS. Warm post-drop deltas reach zero; cold residuals in
the raw data include input-owned scalar caches, so no leak or retained-memory
bound is inferred. A retained output deliberately keeps the original connected
source path alive. No source-slicing memory optimization is claimed.
`Curve2` remains 8 bytes on this host; its native lineage and lineage root each
gain one optional shared pointer (8 bytes each). The matched standalone native
probe grows 21,664,360 → 21,836,928 bytes; this is not an installed library or
binding-size measurement. The shared six-recipe zero-import WASM pilot is
19,411,035 bytes. Five unchanged core recipe bodies use 1,835,008 bytes
of linear memory after each fresh-instance run; the unchanged BRep receipt
consumer uses 5,111,808 bytes. The BRep dependency explicitly enables the
existing SVG/native graph feature; these matched probes include that feature
on both revisions. This does not isolate the feature's compile/distribution
cost. Native SVG/cold-process checks remain native-only in this pilot.


Fourteen primary commands pass: nine receipt tests, twelve SVG graph tests,
eleven BRep persistence unit tests, 26 profile/planar consumers, 127 BRep IO
results, 67 root profile/receipt results and five minimal-feature receipt tests;
stable/MSRV all-target Clippy, strict docs and owner fuzz compilation also pass.
Configurations overlap. A separate current-source check repeats the named
receipts and SVG tests, standalone default-feature BRep replay and both archive
admission targets. Eight capability witnesses pass individually with stable
source/binary inputs. The larger earlier Hypercurve stage records 3,124 passes
and 37 unchanged ignores; it predates final native-consumer/compiler work and
is not a whole-final-source suite claim. Source stages and failed attempts stay
in the evidence record.

The expanded immutable type graph overflowed rustdoc's auto-trait search at the
compiler default of 128. A crate-local compiler recursion limit of 256 permits
strict documentation generation. Runtime precision, geometry, solver, work,
memory and validation limits are unchanged. The affected native tests, docs,
stable/MSRV owner/downstream Clippy and fuzz compiles are rerun after that
compiler-only adjustment. Stored span/control-net degrees in native admission
are distinct from implicit support and coefficient-field degrees.

The [sealed record](https://github.com/timschmidt/csgrs-evidence/blob/83fee6675297a92c1d58d04be6fa7d5db2c73656/docs/evidence/2026-11-04-research-r24-fidelity/README.md)
contains raw source stages, recipes, commands, data and digests. Its local
append-only archive receipt is recorded in [the source ledger](../../docs/evidence-archive.md#r24-per-output-parallel-fidelity-2026-11-04).
It was local-only at the source-commit checkpoint; final pre-push validation and
publication are separate. Broader target coverage remains unqualified.

## R07 polynomial pairs in distinct charts (2026-11-04)

At `c688fbfd9e4d1d06ba6113986a7752de8bdabb24`, the two native
half axes of xy in distinct source charts report intersection/Unsupported.
The retained missing witness reproduces that failure. Hypercurve owns pair
incidence and source parameter transport (P15, P17–P20); its known-point
incidence also lacked a usable parameter for the exchanged parabola at
(1/2,1/4). This increment admits native rational-coefficient graph supports
with no rational image maps and a proved rational relative similarity.
Algebraic selected coordinates and dependent query parameters remain exact.

### Representation and completeness within this increment

For world images A and B, form the rational query view L=B^-1 A and pull
B's equation into A's chart. Existing exact resultant and component extraction
own finite candidates and common supports. Every retained candidate is checked
against both selected branches and active domains. The original sources and
world images remain authoritative; no sampled or fitted geometry is added.
The existing shared-chart path keeps its dispatch and algorithms.

On a common component, injective graph arcs are regular inside their certified
slabs. Membership can change only at an endpoint; singular events already bound
those slabs. Transport both operands' endpoints into A, then test one exact
interior point per interval. Paired endpoints determine monotone transport and
traversal orientation. A private correspondence retains both original curves
and ranges and maps either direction through exact point incidence, including
nonlinear relations such as t=s^2. Mixed common/residual intersections are
covered by residual resultants and both operands' endpoints. Closed overlaps
own their endpoints; they do not publish duplicate isolated contacts.

Differential cross signs use pulled-back gradients and both chart orientations.
A singular support gradient still yields an unknown tangent germ, rather than
inventing a tangent. For an affine coordinate of an already selected point,
the point-incidence fallback retains its original joint field/query recipe
and validates the complete source-fiber census and selected ordinal. It does
not require independent coordinate projection or swallow budget/invalid errors.

### Demonstrated scope and limits

The maintained corpus covers axes, swapped parabolas, translated disjoint
supports, a rational rotation with an independently isolated cubic contact,
nonlinear overlaps in both orders and traversals, repeated quintic columns,
32 mixed common-component branch pairs, opposite reducible roots and distinct
2^-80 translations. A degree-17 overlap transports inverse cuts without
materializing scalar roots. Independent quintic and septic supports retain a
joint degree-35 selected point and feed splitting and further intersection.
Rotated implicit-circle overlaps feed the existing CurveRegion2 arrangement,
all four Boolean identities and EvenOdd reconstruction. Fresh-process native
SVG replay retains both selected contact equations, endpoint identity and
source locations, then completes another intersection and split. Native
archive grammar is unchanged; deterministic bytes are checked separately.

The former quintic/parabola Unsupported assertion keeps its original operands
and now proves complete emptiness: their x domains meet only at x=1, where
the parabola endpoint (1,0) has strictly positive quintic residual. The line
oracle for mixed common components explicitly reconciles closed-overlap
endpoint duplicates with the polynomial kernel's isolated-contact convention;
both closed endpoints must agree exactly. No hard case is removed.

Zero allowance actually declines a promotion (used 0, limit 0, requested 1),
pre-cancellation propagates, and larger-budget/policy-transition retries
complete with certified outputs. These controls do not bound total coefficient
arithmetic, projected-system size, retained heap or cancellation latency.
General algebraic coefficients/bounds, unproved nonrational relative views,
rational image maps, complete singular germs, implicit offset/corner closure,
and arbitrary filled/BRep chains remain open. R06/R07 remain in progress.

The November qualification probe retained the shear (x,y) → (x+y,y) of
y=x² and queried y=1/2 on x in [-2,2]. The native polynomial and authored
line both reported `Unsupported`. The archive retains the original source
and outcomes.

On 3 December 2026 the same probe completed both queries. The two contacts
satisfy (X−Y)²=Y and 2Y=1 within both active domains. The regression
evaluates each operand at its reported parameter and checks the resulting
point against the corresponding exact solution.
[Composition fixture](tests/polynomial_closure_composition.rs)

### Completed-workload cost observations

The same external allocator and nine legacy recipes run against an archive of
the committed base and this candidate. Three alternating process pairs, pinned
to one allowed CPU, supply 1,080 measured calls. All six outcome/artifact files
have SHA-256 `bd4f2c207f537b93711fc7aa64aa62025b9d59a4e472d6bbbbe03f986b490580`;
allocation-call and requested-byte observations are identical in every row.
Eight native SVG controls complete; the full implicit-circle SVG row already
reports BudgetExhausted on the base and remains an exhausted outcome. Its
receipt alone does not prove an actual reached resource guard. Median time
ratios range from 0.898 to 0.999 on this shared host with concurrent validation;
these observations establish neither a speedup nor statistical nonregression.

The 13 shared native chart-pair test recipes supply another 260 completed
construction/query/validation/drop samples. Medians range from 0.774 to
763.781 ms, with measured peak logical live increments of 36,760–536,562 bytes.
These include the assertions and subsequent operations in each named test,
not merely result construction; they exclude the native cold-child SVG recipe.
They have no successful counterpart on the base, so rejection time is not a
speedup baseline. Some samples retain allocations after drop. A separate
500-call degree-17 workflow, after two warmups, retains 105,848 bytes over the first 100 measured
calls and zero additional bytes over each following 100-call block. This
bounds only that observation and does not identify every owner or establish a
universal retained-memory/cancellation bound.

The matched legacy native probe grows from 20,784,200 to 20,835,824 bytes
(+51,624). That is a linked executable observation including dependency paths,
not isolated library size. The six measured public carrier sizes are unchanged:
Curve2 8, CurveParameter2 56, CurveIntersectionResult2 8,
CurveIntersectionOverlap2 584, PolynomialCurveBranch2 544 and CurveRegion2 8
bytes. Raw samples, allocator, sources, build inputs and binary hashes remain
in the evidence record. The inherited cost driver's four additional vertical
rows were already supported by R06; they are controls, not newly completed
chart-pair contracts. Its initial missing-feature harness failure is retained
alongside the corrected warning-free campaign.

### Validation

The final combined Hypercurve/BRep/IO library and integration run completes
3,927 passing tests in 205 batches, with 37 pre-existing ignores. The unchanged
1848-pass Hypercurve unit group takes 582.67 s; BRep/IO contribute 817 passes.
Additional final commands pass 11 root adapter/receipt tests, 13 minimal-feature
chart tests and 11 doctests. Stable and MSRV 1.95 Clippy cover all targets and
features of all three packages with warnings denied; strict docs, formatting
and both fuzz manifests' bin checks pass. The 17 capability-driver guards pass,
then all eight new witnesses pass with a stable source snapshot. Thirteen
mechanically shared geometry recipes run in fresh zero-import WebAssembly
instances under Node 22.22.2; native cold-child replay is a separate test.
All six final Rust source hashes remain unchanged through these checks.

No runtime sanitizer/fuzz campaign, full pre-push CI, installed package or
production binding qualification was added by this increment. The archive
retains all raw results and earlier failures; its receipt follows below.

Local evidence branch `research-r07-charts-2026-11-04`, commit
`6d353969435e3ef8e79eed64da8d28c32439dfed`, record `docs/evidence/2026-11-04-research-r07-charts`
(176 files; 5,500,566 bytes), SHA-256
`55f79bbaf2cd07e594373412f54c753116d22871663bcb188eee1f78216a645c`. The durable local bare archive is verified;
only this record is added to parent `7764d5b4fd4d81ae529924c0dd8cd7c9684c5efe`.
Earlier archive records and root receipts remain unchanged. No push occurred.

## R06 native vertical charts (2026-11-04)

The original `x=0` topology on `[-1,1] × [-2,2]` is certified by
Hypersolve at `ff9926b76e0da47f4a886dcef4db53f4621bfd9a`, but
`PolynomialCurveSet2::from_topology` reports construction/Unsupported. The
missing witness reproduces that exact failure before this change. Hypercurve
owns chart admission, selected fibers, differential and incidence support
(P15, P17–P20); BRep owns spatial/pcurve validation and native references.
This increment extends rational-coefficient, rational-rectangle topology,
including algebraic selected coordinates. It does not admit arbitrary
algebraic coefficients or selected rectangle bounds.

### Representation and proof

For the solver's checked identity `F(x,y)=p(x)R(x,y)`, the original chart
retains all nonvertical graphs of R. A second complete decomposition of
`F(v,u)` in the exchanged rectangle supplies precisely the graphs selected
by `p(v)=0`; exact reflection maps them back to the original plane. An open
slab cannot change selected factor before its certified event boundary.
Together these cover the complete zero set without replacing a selected
curve with a fitted line or materializing its algebraic abscissa. Full
equations (up to exact coordinate exchange), defining powers, rectangles,
ordered fibers and chart maps remain authoritative and reconstruct on replay.
Residual isolated points on a whole column are incident to that column,
not isolated components of the union. Other isolated points remain retained.

Point fibers use the unreduced residual R when vertical content is present;
geometric graph queries use the solver's reduced `graph_equation()`. The
full supporting equation is not a graph differential at a removed vertical
factor. The original full equation remains available as provenance.

`graph_branch(slab,root)` selects only a collection's original chart;
`curves()` appends exchanged components after those branches. SVG and BRep
replay use this distinction when checking references. Native record grammar
is unchanged. `certifies_polynomial_identity` pulls an equation through the
retained coordinate forms and checks exact divisibility by graph support.
It is a sufficient whole-image certificate; false does not prove
nonincidence. Unmapped branches reuse the prior direct divisibility path.
BRep consumes the certificate and still validates spatial/pcurve parameter
agreement. Its newly mapped path admits only the exact coordinate exchange
of an original unit-square source rectangle. General UV maps still need a
whole-domain certificate: endpoints inside the patch plus a polynomial
identity are insufficient. The negative translated parabola witness has valid
endpoints but an out-of-domain interior; it reproduced a draft-certificate
failure and now obtains no image certificate. No independent geometry kernel
or trusted serialized proof flag is added.

### Demonstrated scope and limits

The maintained witnesses include the original x, xy and x(x²+y²) inputs;
x²y³; node, cusp, crossing and tangential parabola products; squared boundary
columns; columns separated by 2^-80; and a repeated selected quintic column
with `max_axis_degree=16`. Independent equations, component counts, defining
powers, exact point forms and jets supplement the topology authority.
Selected output is consumed by line incidence, splitting, reversal,
similarities, filled square reconstruction and Boolean empty-set identities.
Cold SVG replay checks the transported quintic relation and further
restriction. The original BRep vertical section now completes whole-image
validation, native replay, affine transport and recut; a squared vertical
section also reconstructs its defining power in a fresh process.

Configured degree, fiber and refinement limits apply to the exchanged
construction as well. A zero-budget admission actually declines one
promotion (used 0, limit 0, requested 1); a pre-cancelled attempt reports
cancellation and a later retry succeeds. Failure publishes no partial set.
These controls do not bound total coefficient arithmetic, expression size,
heap, elapsed time or cancellation latency. The second complete projection
can add avoidable events and retained work; this is not a minimal-cost atlas.

At that R06 revision, two half axes from xy in distinct retained
charts report intersection/Unsupported; the subsequent R07 increment above
resolves that witness. General mixed-chart
polynomial incidence, singular differential germs, algebraic coefficient and
bound admission, implicit offset/corner closure and complete trimmed solids
remain open. Passing these named workflows does not complete R06/R07 or prove
the universal algebraic closure target. The native square witness does not
qualify every hole or disconnected vertical-boundary configuration.

### Completed-workload cost observations

A frozen archive of the committed base and the candidate use the same
external source, warmups, allocator and nine legacy topology/point-query/
reversal/native-SVG outcome recipes. Three alternating process pairs pinned
to one allowed CPU supply 1,080 measured calls (20 per case per process).
All six complete outcome/artifact row files have identical SHA-256
`bd4f2c207f537b93711fc7aa64aa62025b9d59a4e472d6bbbbe03f986b490580`.
The full implicit-circle SVG attempt already reports BudgetExhausted on the
base; it is preserved as an exhausted outcome, not an exact-success control.
That receipt alone does not prove a reached resource limit. Eight other SVG
controls complete. Semantic identities and deterministic bytes are separate
checks.

Legacy allocation-call and requested-byte observations are unchanged in all
nine rows. Median time ratios range from 0.7445 to 1.1903; the slower boundary
row is 215.8 → 256.9 µs, and the cusp is 42.11 → 47.36 ms. Other validation
jobs were active on this shared host. These observations establish neither a
speedup nor statistical performance nonregression; the adverse observations
are retained with the rest.

Four newly successful native construction/query/incidence-location/split/
reversal workflows have 20 samples each. Their medians are 279 µs (one
column), 1.385 ms (crossing powers), 1.502 ms (node and column) and 25.038 ms
(circle and algebraic columns). Requested allocation traffic is respectively
150,730; 729,845; 1,209,800; and 10,147,724–10,151,084 bytes. Peak logical live
bytes are 32,765; 68,030; 79,332; and 701,602–707,186. These are different
completed contracts from the former unsupported admissions, so there is no
successful baseline speedup comparison. They do not include native SVG or
BRep completion. The circle/columns row retains post-drop deltas of
0–5,584 bytes; legacy cusp/circle observations retain up to 384 bytes. No
leak-free or universal ownership bound is claimed. BRep performance was not
rebenchmarked in this increment.

The follow-up retention probe performs 100 calls per case in three cycles of
fresh source inputs. Both builds retain startup allocations of 166,128 bytes
for the legacy circle and 303,192 for the cusp; the candidate additionally
retains 263,192 for the new circle/columns workflow. The measured totals stop
growing between calls 20 and 100, and later cycles return to their starting
logical live-byte level after source/result drop. This is bounded warm-cache
stability, not identification of every owner or a universal ownership bound.
Measured topology/branch sizes stay 416/544 bytes. The main probe grows
20,760,296 → 20,788,552 bytes (+28,256), including candidate-only workflow
and certificate code; this does not isolate library code-size growth.

### Validation and evidence

The broad library/integration run reports 3,912 passing executions in 204
batches and 37 existing ignored tests. It started before the final direct
unmapped identity fast path and BRep bounded-domain guard; its compiled-source
attribution is limited, so this is not a claim that the entire broad suite ran
against the final bytes. The final affected checks are separate: BRep/IO
reports 817 passes and no ignored tests; polynomial curve unit checks report
75 passes and one existing ignored test; the two focused integration targets
report ten passes (including native cold replay); minimal features report
nine passes. The late independent whole-image rectangle assertions are rerun
natively, in minimal features, WASM and the capability driver. Source hashes
cover all fifteen changed/new Rust files. No subsequent production edits occur.
The root adapter/receipt/profile checks pass all 41 tests, including all 576
revolution matrix cells (the 30 profile tests finish in 686.60 seconds). CSGRS
has no HyperBRep dependency, so the later BRep domain guard does not change
that qualified dependency closure. Eleven owner/consumer doctests pass.
Stable 1.98.1 and MSRV 1.95 warning-denied all-feature/all-target Clippy, strict
rustdoc, both standalone fuzz manifest checks and final formatting pass.
The seventeen capability-driver guards and all six reviewed witnesses pass;
source inputs remain stable during each final witness run.

The initial broad linker failure occurs at the measured full `/tmp` user
quota; cost/WASM/Clippy attempts also record explicit quota errors. Removing
finished owned caches, including 13 GiB of package release artifacts, allows
unchanged-source retries. Storage failure is distinct from geometric resource
exhaustion. The translated-parabola counterexample separately catches a real
working-draft BRep over-admission before commit; the final unit-square exchange
guard and the complete BRep/IO corpus pass afterward. The failure and correction
remain in the evidence.

Nine actual zero-import WASM exports execute the shared native curve and
empty-set recipes in fresh Node 22.22.2 instances. Their final module is
13,833,516 bytes; process maximum RSS is 99,256 KiB. Native SVG/BRep fresh-child
replay is separate. One additional shared BRep recipe passes in a fresh
zero-import WASM instance after the bounded-domain guard: the original
vertical section completes image validation, in-memory native JSON replay,
affine transport and recut. That module is 18,750,152 bytes and process peak
RSS is 106,712 KiB. These are workspace-path probes, not package/binding gates. The existing SVG libFuzzer target, seeded with newly
encodable vertical records, completes 28,107 AddressSanitizer runs in 61 seconds
with reported peak RSS 476 MiB. LeakSanitizer is disabled; this is bounded
coverage-guided evidence, not exhaustive/lexicase coverage or a leak guarantee.
Nightly's recursive Send/Sync warning at unchanged `bezier_region.rs` static
`EMPTY` reproduces on the committed base with that warning denied. It is not
suppressed; stable/MSRV warning-denied checks are distinct.

Raw phases, lockfiles, source snapshots, exact selectors/artifacts, all cost
and retention samples, the old failure receipts and current mixed-chart
blocker are retained in external record
`docs/evidence/2026-11-04-research-r06-native`, indexed by the
[evidence archive](../../docs/evidence-archive.md). This increment is a local
commit, with no push, full workspace CI, installed package or production
binding qualification.

## K06: selected polynomial field route versus cusp semicircle kernels (2026-11-03)

**Verdict: rejected.** On the only partner family the two routes share,
finite rational lines, the harness reported matching contact points in all
18 cases. The general route is 31–61 times slower on the two rational-frame
fixtures, and 19–33 times slower without the half-selection filter. On the
ellipse-offset fixture it is about 10,000 times slower: it
takes about a minute where the kernel takes 5–11 ms, and it requests about
300 GB of allocation traffic. It also covers far fewer partner kinds. Do not
scope a K04/P05 consolidation that routes cusp-semicircle contacts through
`selected_circle_sections`.

### Coverage limit

`PolynomialCurveBranch2::selected_circle_sections`
(`src/polynomial_curve_selected_circle.rs:132-137`) intersects a circle with
an exact center only against an implicit polynomial branch:
- It substitutes the two rational circle charts (`:162`) into
  `self.topology().geometric_equation()` (`:164`).
- That equation's coefficients are scaled as `Real` constants (`:63-70`).
  `BivariatePolynomial` holds `Vec<Vec<Real>>` (`hypersolve/src/curve_resultant.rs:66-69`).
- Branches pulled back through rational maps are `Unsupported` (`:138-140`).

The kernels cover four partner kinds:

| Kernel partner | Entry | General route |
| --- | --- | --- |
| Finite chord | `cusp_semicircle/chord_kernel.rs:7454` | **Overlap only for chords on a rational line.** A chord whose endpoints are selected algebraic points has no `Real`-coefficient equation unless its endpoints are materialized. Importing its coefficients would join the center field with the endpoint fields in `selected_root_candidates` (`src/polynomial_point/selected_root.rs:22-28`). That join is the one this route is meant to avoid. |
| Rational Bézier span | `cusp_semicircle/rational_kernel.rs:15` | Only through implicitization, which AGENTS.md rules out as a default. The only in-tree implicit form is the conic (`src/rational_bezier_general.rs:4863-4872`, degree 2 only). Even a conic would be re-decomposed as a polynomial branch, so contacts would carry branch parameters rather than the span's Bézier parameters. |
| Parallel (offset) curve | `cusp_semicircle/parallel_kernel.rs:3144` | None. General offsets are nonrational, and no implicit equation is retained. |
| Other selected circle | `cusp_semicircle/pair_kernel.rs:2846` | Only when the other center is rational. Two algebraic centers would require the field join this route is meant to avoid. |

Even inside the overlap, the general route returns less. It intersects the
whole circle and returns `(branch parameter, point)` pairs. The kernel
returns `BezierAlgebraicCuspSemicircleRetainedChordContact2`
(`src/bezier_offset.rs:3336-3341`), which also carries:
- the half-circle selection;
- the semicircle parameter;
- the chord parameter;
- the tangent-cross sign.

For the benchmark, the general route's points are filtered with the kernel's
own `BezierAlgebraicCuspSemicircleFragment2::contains_point`. That filter is
timed separately as "half-selection". The general route has no
half-selection predicate of its own.

### Fixtures

All fixtures are in `src/bezier_offset/k06_selected_field_bench.rs`.

| Fixture | Construction | Frame | Center | Radius |
| --- | --- | --- | --- | --- |
| `sqrt-center` | Same as `algebraic_cusp_semicircle_intersects_exact_oblique_chords_exactly` | Rational frame, cardinal normal | (√½, 0) | 2 |
| `cubic-cusp` | Same as `general_algebraic_cusp_semicircle` | Rational frame | Cusp of the distance-½ parallel of cubic (0,0),(0,4),(4,−4),(4,0), ≈ (3.54969, −0.65526) | ¼ |
| `ellipse-cusp` | `from_selected_parallel_normal`, the production parallel-normal frame | Parallel-normal frame | Cusp of the inward distance-1 offset of the ellipse quarter x²/4+y²=1, where the curvature radius is 1, ≈ (1.08178, −0.25992) | ¼ |

The ellipse quarter is a rational quadratic with weights 1, 1, 2.

Each fixture uses three lines `y = x/3 + k`. The center line passes near
the circle center. The cusp fixtures shift it vertically by ±154/1024.
The square-root fixture uses absolute intercepts of ±1.

| Fixture | Center (1024 k) | Above (1024 k) | Below (1024 k) |
| --- | ---: | ---: | ---: |
| `sqrt-center` | -241 | 1024 | -1024 |
| `cubic-cusp` | -1883 | -1729 | -2037 |
| `ellipse-cusp` | -635 | -481 | -789 |

Each line is both an exact `BezierAlgebraicChord2` and a one-branch
`PolynomialCurveSet2` with identical endpoints. Both checks are asserted.

### Agreement

The November harness (`88bdf6e16`) compared three fixtures on three lines
under `STRICT` and `APPROXIMATE_512`. The routes returned equal counts
(0, 1 or 2 selected contacts from two full-circle sections). Every point
matched exactly one point in the other list in both directions under
`coincides_with` and `same_point`. This compares positions only. It does
not check the kernel's parameters or tangent signs.

The harness called decided lists certified without checking for consumed
approximation terminals. It gave the kernel, full-circle solve and
half-selection separate 120 s cooperative allowances. A late return could
pass before the watchdog observed it. Timed repetitions did not repeat the
point comparisons. The measurements below describe that historical run.

The 16 December harness observes certainty during setup, both routes and
point comparison. One 120 s allowance per route covers initial agreement,
including both phases of the general route. A late return fails even when
the solver never polls. The deadline excludes setup, point matching and
timed calls. Each timed list must match the initial certified kernel list
before the harness prints the result.

Two 16 December release runs with tracing each failed the benchmark. Each
certified 14 of 18 comparisons. The general route missed the deadline for
both shifted ellipse-cusp lines under each policy. The four incomplete
cases supply no timings or evidence of differing point sets. The
[Rustdoc audit](../../docs/research/rustdoc-audit.md#hypercurve-k06-contact-benchmark-16-december-2026)
records the configurations and logs.

The [30 December recheck](../../docs/research/rustdoc-audit.part-6.md#k06-release-recheck-30-december-2026)
at `7b91d601d` certified all 18 comparisons with `dispatch-trace`.
Both policies selected one, zero and two ellipse contacts for the center,
above and below lines respectively. The slowest initial general call
took 95.945 s. The two tests including point matching, diagnostics and
timed repeats took 5,798.36 s. This single traced run establishes
completion for those inputs on that build. It cannot isolate the cause
of the timing difference or establish a general time bound.

### Measurements

**Measurement conditions.**
- Release build on a host shared with a long validation campaign.
- One fresh fixture per repetition; construction is outside the timer.
- Median [min..max] in ms, n = 9. The ellipse general route has n = 3 and no
  warm run.
- Allocation calls/bytes are per-thread medians of requested sizes from the
  counting allocator in the bench module. They count allocation traffic, not
  peak memory.
- The general times include `center_point_evidence` and half-selection.

**Results.**

| Case | Policy | Contacts | Kernel ms | Kernel allocs / MB | General ms (half-selection) | General allocs / MB | Ratio |
| --- | --- | --- | --- | --- | --- | --- | --- |
| sqrt/center | STRICT | 1 | 0.456 [0.387..0.719] | 10,389 / 0.49 | 18.0 [17.3..20.0] (5.0) | 311,656 / 16.3 | 39× |
| sqrt/above | STRICT | 2 | 0.428 [0.413..0.489] | 10,704 / 0.51 | 14.3 [13.0..16.2] (4.1) | 269,034 / 13.7 | 33× |
| sqrt/below | STRICT | 0 | 0.383 [0.370..0.650] | 9,941 / 0.46 | 13.4 [13.1..17.2] (3.8) | 270,390 / 13.8 | 35× |
| cubic/center | STRICT | 1 | 3.00 [2.98..3.03] | 52,434 / 3.9 | 182 [175..191] (88) | 3.66 M / 170 | 61× |
| cubic/above | STRICT | 1 | 3.03 [2.99..3.95] | 52,436 / 3.9 | 185 [179..264] (91) | 3.61 M / 170 | 61× |
| cubic/below | STRICT | 1 | 4.82 [4.67..4.88] | 52,428 / 3.9 | 180 [176..288] (90) | 3.64 M / 172 | 37× |
| ellipse/center | STRICT | 1 | 10.9 [9.6..11.9] | 92,930 / 8.6 | 64,861 [64,467..98,535] (51,274) | 584 M / 298,043 | 5,926× |
| ellipse/above | STRICT | 0 | 5.36 [5.14..7.30] | 86,661 / 8.1 | 75,740 [61,061..91,154] (63,178) | 715 M / 309,941 | 14,123× |
| ellipse/below | STRICT | 2 | 6.09 [5.49..7.32] | 91,441 / 8.3 | 62,103 [59,623..65,653] (47,080) | 736 M / 301,195 | 10,204× |
| sqrt/center | APPROX_512 | 1 | 0.402 [0.385..0.439] | 10,392 / 0.49 | 18.2 [17.2..18.8] (4.9) | 311,662 / 16.3 | 45× |
| sqrt/above | APPROX_512 | 2 | 0.412 [0.405..0.455] | 10,704 / 0.51 | 12.9 [12.7..13.6] (3.7) | 269,034 / 13.7 | 31× |
| sqrt/below | APPROX_512 | 0 | 0.392 [0.364..0.531] | 9,941 / 0.46 | 13.6 [12.8..15.1] (3.8) | 270,390 / 13.8 | 35× |
| cubic/center | APPROX_512 | 1 | 3.10 [3.01..3.25] | 52,434 / 3.9 | 174 [170..179] (84) | 3.66 M / 170 | 56× |
| cubic/above | APPROX_512 | 1 | 2.92 [2.88..3.17] | 52,436 / 3.9 | 172 [167..184] (84) | 3.61 M / 170 | 59× |
| cubic/below | APPROX_512 | 1 | 2.96 [2.91..3.02] | 52,428 / 3.9 | 174 [168..183] (87) | 3.64 M / 172 | 59× |
| ellipse/center | APPROX_512 | 1 | 5.53 [5.45..5.67] | 92,930 / 8.6 | 56,806 [55,973..68,476] (45,248) | 584 M / 298,043 | 10,272× |
| ellipse/above | APPROX_512 | 0 | 5.82 [5.29..7.59] | 86,661 / 8.1 | 62,915 [60,785..67,643] (49,459) | 715 M / 309,942 | 10,812× |
| ellipse/below | APPROX_512 | 2 | 5.54 [5.37..7.84] | 91,441 / 8.3 | 57,540 [56,097..60,439] (45,067) | 736 M / 301,195 | 10,391× |

**The cost gap does not come from the half-selection filter.** Leaving out
the filter, the general solve alone is still:
- 22–33× slower for `sqrt-center`;
- 19–31× slower for `cubic-cusp`;
- 1,241–2,468× slower for `ellipse-cusp` (11.6–15.0 s).

**Warm repeats on the same objects do not close the gap.** They are within
noise of the cold runs for both routes (for example, sqrt/center general
17.6 ms warm). The general route retains no reusable proof between calls.

### Field joins

The general route never joins the center field with a foreign algebraic field
for a rational line. Every substituted coefficient is a query on the one
center. It does, however, import each coefficient separately and join each
import with the first (`selected_root.rs:22-28`).

`k06_center_field_imports` imports both coordinates of one retained center
and joins them:

| Fixture | Imports share authority | Join cost |
| --- | --- | --- |
| `ellipse-cusp` | Yes | Trivial: 0 allocations |
| `cubic-cusp` | No | Native join into the first import: 1.27 ms, 17,871 allocations |
| `sqrt-center` | No | New joined field: 54 µs, 773 allocations |

For the same reason, the general contacts' fields are traced to the center
field only for `ellipse-cusp`: exactly one adjoined generator (`Some(1)`).
For the other two fixtures the trace reports `None`. That is a re-imported
copy of the same field, not a different algebraic field.

`selected_field` and `join.rs` have no `dispatch-trace` points. Joins were
therefore counted structurally, not with trace counts. The trace paths
recorded per route are listed below.

`STRICT` traces, center line. The other two lines take the same paths, with
equal general-route counts. The report pairs 18 `APPROXIMATE_512` traces (9 cases × 2
routes) with 18 identical `STRICT` counterparts. The trace build also
reproduced agreement in all 18 cases.

| Fixture | Kernel paths | General paths |
| --- | --- | --- |
| `sqrt-center` | `algebraic-circle-chord-kernel/recursive-projective-retained-chord`=1, `certified-unit-bounds`=1 | `point-polynomial-sign/dispatch`=33, `retained-interval-sign`=18, `recursive-quadratic-sign` compact witnesses=6, `cardinal-coordinate-precedence`=2 |
| `cubic-cusp` | `recursive-projective-retained-chord`=1, `retained-interval-sign`=4, `represented-root-refinement/advance`=1 | `retained-interval-sign`=55, `point-polynomial-sign/dispatch`=37, `represented-root-refinement/advance`=76 |
| `ellipse-cusp` | `recursive-projective-retained-chord`=1, `retained-singleton-query`=1, `dense-polynomial-tuple-sign/retained-univariate-parameter`=3, `analytic-parallel`=2 | `retained-singleton-query`=2,268, `dense-polynomial-tuple-sign/retained-univariate-parameter`=2,268, `point-polynomial-sign/dispatch`=37, `analytic-parallel`=7 |

On all three fixtures the kernel takes the single
`recursive-projective-retained-chord` path. On the ellipse center the general
route repeats the selected-parameter sign query about 750 times as often as
the kernel. A stack sample during the solve shows where:
`PolynomialCurveBranch2::point_parameter` → `query_fiber_rank` →
nested `SelectedPolynomialValue::sign_strict` →
`dense_two_positive_square_root_sum_sign` → big-rational interval products.

### Commands

```text
CARGO_TARGET_DIR=/home/tim/Documents/GitHub/workspace/csgrs/target/k06-bench \
  cargo +1.99.1 test --locked --release -j 8 -p hypercurve --lib k06_ -- --ignored --nocapture
CARGO_TARGET_DIR=/home/tim/Documents/GitHub/workspace/csgrs/target/k06-bench \
  cargo +1.99.1 test --locked --release -j 8 -p hypercurve --features dispatch-trace \
  --lib k06_selected -- --ignored --nocapture
```

The timing run took 3,420 s; the ellipse general route accounts for nearly
all of it. Base revision `82d7466f13`, toolchain 1.99.1.

### What would change the verdict

The selection and solve costs on the parallel-normal center dominate. A
general-route candidate would need all of the following:
- its own half-circle selection;
- semicircle and chord parameter publication;
- a cheaper sign path for the ellipse center's field (the stack sample shows
  `point_parameter` → `query_fiber_rank` → nested `RecursiveQuadraticValue::sign`).

Even then, it would cover only rational-line chords and rational-center circles.

## Equivalent-field root comparisons (R15, 2026-10-25)

The candidate extends exact completion: formula roots can sign a polynomial
over an independently allocated equivalent selected-source base and radical
tower. The existing evaluator runs first; only its `Unsupported` result enters
equivalent-field replay. Homogeneous evaluation uses the formula's proved
positive denominator. No source union, new radical, cache or global limit is
introduced. Other typed outcomes and the complete fallback remain available.

Fourteen independent formula/polynomial cases and eight equivalent-tower cases
pass without global projection. On the current primary counterfactual, the
`f` versus `f - 2^-600` cases remain undecided under both policies. Gates also
cover selected conjugates, negative scaling, reciprocal charts, invalid
denominators, foreign/reordered sources, 36 repeated-root cases, source drop,
cache saturation/poison, changed charts, budget retry and a qualified approximate
terminal that must not enter the exact equality cache. The private owner passes
2,608 tests (35 existing ignores), 24 downstream tests, Clippy, docs, formatting
and default-feature WASM compilation. The final combined primary run passes
all 2,618 Hypercurve tests (35 ignores), 24 downstream tests and all eight
recorded checks; its compiled sources are unchanged across validation.

The final native campaign has 30 balanced randomized process pairs across
seven public trim fixtures, two directions, two policies and two lifetime
lanes. Eight samples per process yield 26,880 Certified query/validation
samples and 1,680 equal full artifact pairs. Exact endpoint/source-parameter
and contact replay precede encoding; all per-sample checksums and sizes match.
The artifact is a declared comparison record, not a general carrier archive.

Cold is the first sample; warm is the median of the next seven. The retained
lane excludes input construction, while the workflow lane includes construction
and input destruction. Both include query, exact validation, encoding and
result destruction; the first sample includes artifact-file export. Process
startup, stdout and an extra source-drop replay are outside the timer. Sources,
locks, compiler flags, CPU affinity, randomized order and raw samples are kept.
Native executables use the system allocator. Allocation instrumentation runs
separately. The frozen measurement base predates R23, so these figures do not
establish native performance of the final combined stack.

All sixteen targeted bottom/top-overlap metrics under approximate policy have
paired geometric candidate/baseline ratios 0.0392–0.0462; the largest simultaneous
95% upper bound is 0.0507. Their receipts remain Certified. For example, the
forward bottom-overlap retained cold median is 311.83 to 13.03 ms. However,
none of the other 96 protected metrics establishes the literal upper-bound
nonregression criterion. Sixteen have adverse marginal 95% intervals. The warm
forward STRICT top-overlap complete workflow is adverse even with Bonferroni
simultaneous 95% intervals across all 112 protected metrics: ratio 1.0272
[1.0136, 1.0411], medians 8.904 to 9.141 ms. Intervals use paired log ratios
and Student's t. **Performance-only admission fails.** The retention
basis is the independently reproduced exact-completion gain, with these costs
disclosed; no general speedup or latency nonregression is claimed.

Five separate allocation pairs give 4,480 Certified samples and 280 equal
artifact pairs. Eight overlap/policy/direction/lifetime cells reduce traffic;
the other 48 resource sequences match. Forward approximate bottom-overlap first
query requests 476,366,157 to 14,548,485 bytes in 8,209,939 to 264,598 calls;
query peak live deltas fall from 157,960 to 130,664 bytes. Validation traffic
also falls. Net live growth after whole-input destruction is zero in the last
five samples of both variants, which is not a heap bound. Native probe `.text`
grows 2,096 bytes and the file 12,712 bytes; neither is a deployed WASM claim.

Evidence belongs to local archive record `2026-10-25-research-r15`. Shared
singleton-certificate factoring, cancellation, cold archive replay, broader
P06 work and release packaging remain open.

## Rational box containment completion (R23, 2026-10-25)

Kept for exact completion, with adverse costs disclosed. General rational
Bézier/NURBS spans and selected rational trims now use all quotient-derivative
roots in their active unit source chart. A denominator proof belongs to that
active range; each stationary parameter must be inside it before becoming an
exact retained point. Selected coordinates are compared without mandatory
Cartesian reconstruction. Conservative `bounds()` keeps its existing contract.

Independent fixtures cover rational and irrational peaks, degree four,
repeated roots, constant coordinates, signed weights, NURBS knots, selected
trims, reversal, similarity transforms, periodic seams, exact tangency and
`2^-200` clearance. A finite trim beside a source pole completes; an active
pole cannot become a containment success. Witness definitions and source
parameters replay after source drop. A denied refinement budget retries under
a larger budget. Definition replay is not a cold serialization/import test.

The final private source passes 2,610 Hypercurve tests (35 ignored), 24 affected
CSGRS tests, all-feature/all-target Clippy with warnings denied, docs and format
checks. In pinned Alumina interface `2c49c81a` / firmware `bdee397d` copies, the
same twenty travel-envelope cases improve from six completed / fourteen
unresolved to twelve admitted / eight correct escapes. Three existing travel
and rounded-command checks pass in both. This does not expand motion scheduling
or establish a published release. Final primary checks are recorded in the
[research ledger](../../docs/research-program.md).

The final native probe uses 30 alternating process pairs, 14 fixtures × two
directions × two policies and 20 queries per process: 67,200 outcomes. Baseline
has 16,800 successful queries and 16,800 blockers; candidate has 28,800 successes
and 4,800 existing typed blockers. All 1,080 old full artifact pairs match;
21,600 old per-sample receipt/checksum/size pairs also match. New success is not
timed against a baseline error as a speedup.

Selected adverse controls, forward STRICT, cold after input construction:

| Query | Baseline / candidate median | Paired ratio, bootstrap 95% interval |
| --- | --- | --- |
| Cubic hull | 39.08 / 45.46 µs | 1.143 [1.048, 1.263] |
| Cubic tangency | 61.82 / 68.38 µs | 1.159 [1.092, 1.236] |
| Cubic escape | 61.93 / 73.72 µs | 1.219 [1.119, 1.326] |
| Monotone rational, warm | 155 / 260 ns | 1.637 [1.391, 1.908] |
| Unsupported analytic carrier, warm | 305 / 365 ns | 1.105 [1.020, 1.199] |

Nineteen old query cells have adverse unadjusted intervals. No latency
nonregression or speedup is claimed. Polynomial stationary candidates add eight
requested bytes without extra allocation calls. Other old allocation sequences
match. The second candidate removes an initial 2,120-byte / eleven-allocation
duplicate endpoint cost; both candidate histories remain in the evidence.
Native probe `.text` grows 8,160 bytes and the file 9,584 bytes; these are not
deployment or WASM measurements.

New forward STRICT queries range from 89.03 µs cold / 19.37 µs warm for a
selected tangent trim to 1.330 ms / 0.761 ms for a trim beside a pole. That
latter query requests 960,724 cold / 848,056 warm bytes. Validation/serialization
and result drop are measured separately. Inputs and artifact/source destruction
are excluded. Retained-after-result-drop deltas plateau over twenty samples
with the source alive; this is not a heap bound. External process limits do not
establish an internal total-work or cancellation guarantee.

Raw sources, locks, binaries' digests, commands, adverse rows and corrections
belong to evidence record `2026-10-25-research-r23`. Outside-unit derivative
domains, analytic/implicit interior extrema, published source-location witnesses,
cold archive continuation and release packaging remain open.

## Resource experiments H16–H20 (2026-10-23)

Items H16–H20 of the 2026-10-22 research queue, rechecked at `d3d5e6ebef`.
Each was measured on real workloads before any change: the six Easyduino
boards through `easyduino_full_pipeline`, the hypercurve Boolean benches and
the release unit-test suite. Hardware performance counters are not available
on this host, so time shares come from `eu-stack` snapshots of the running
process (2.5–10 Hz), call counts from temporary `eprintln` traces, allocation
counts and live bytes from a temporary counting allocator, live bytes by
allocation site from `heaptrack`, and instruction counts from `callgrind`.
None of the instrumentation is committed, and the raw logs were not archived
in the evidence repository; this entry records the commands and their
summary. The host load was 8–24 on 16 cores, so wall and user times are noisy
evidence only. `FUTURE_WORK.md` section 11 lists what remains open.

### Accepted: deferred Bezier carrier preparation (H18)

The unary and cross-operand pair builders prepared a top-level `Curve2` for
every Bezier carrier before the broad phase. Only a Bezier-Bezier pair that
survives the broad phase, or the self context of a carrier without a certified
injective image, reads it. A union of a board's copper aggregate with one
small feature therefore prepared every carrier of the aggregate. Traced over
the default pipeline (all six boards run concurrently, so the preparation
times are inflated):

| Board | Cross-operand builders | Bezier carriers prepared | Read by a surviving pair | Preparation time |
| --- | ---: | ---: | ---: | ---: |
| nano | 1,674 | 553,901 | 5,473 | 2.49 s |
| uno | 5,143 | 354,507 | 3,626 | 2.23 s |
| esp32 | 3,043 | 256,074 | 2,978 | 2.21 s |
| esp32s3 | 3,593 | 320,626 | 4,004 | 2.56 s |
| rp2040 | 4,474 | 401,278 | 4,901 | 2.76 s |
| stm32f103 | 3,425 | 265,268 | 3,828 | 2.31 s |

The unary builders read 93–97% of their prepared curves. On nano, 546,647 of
the 553,901 cross-operand preparations happen in the CAM round-trip audit: 939
Booleans whose first operand averages 582 Bezier carriers.

A Bezier carrier is now prepared on first use. A carrier whose preparation can
fail, because it has selected-fiber endpoint images or a range end that is not
a Bezier parameter, is still prepared before any pair and in carrier order, so
a preparation error and its order are unchanged; for every other Bezier
carrier, `restrict_certified` and `from_retained_fragment` have no failure
path. Prepared curves are built from the same carrier and policy as before, so
every pair context is unchanged. With the `dispatch-trace` feature each
preparation records `hypercurve/boolean-carrier-preparation/prepared`;
`boolean_prepares_only_carriers_of_surviving_pairs` unions sixteen capsules
with one capsule that meets the second of them, and requires at most the 8 cap
carriers of surviving pairs to be prepared. The previous code prepares all 68
Bezier carriers and fails the test.

Default pipeline, baseline and candidate built from the same tree with a
temporary counting allocator in the bench, run concurrently in pairs:
`EASYDUINO_BOARD=<board> /usr/bin/time -v <easyduino_full_pipeline binary>`
from `crates/hypercircuit`, built with
`cargo bench --locked -p hypercircuit --bench easyduino_full_pipeline --features "drc interchange" --no-run`.

| Board | Findings, blockers | Allocation calls | Requested bytes | Peak live bytes | Max RSS, KiB | User time |
| --- | --- | --- | --- | --- | --- | --- |
| nano | 268, 6 (equal) | 1,344.9 M → 1,314.6 M (−2.25%) | 92.05 → 89.60 GB (−2.66%) | 240.7 → 227.2 MiB | 303,072 → 291,252 | 116.8 → 114.6 s |
| uno | 847, 6 (equal) | 1,135.9 M → 1,107.3 M (−2.52%) | 74.97 → 72.75 GB (−2.96%) | 212.0 → 200.7 MiB | 271,460 → 257,716 | 121.8 → 117.6 s |
| esp32 | 911, 5 (equal) | 1,139.7 M → 1,109.4 M (−2.66%) | 74.33 → 72.03 GB (−3.09%) | 216.1 → 215.2 MiB | 277,968 → 275,404 | 101.6 → 100.5 s |
| esp32s3 | 1,705, 5 (equal) | 1,925.9 M → 1,886.2 M (−2.06%) | 125.47 → 122.48 GB (−2.39%) | 309.9 → 308.1 MiB | 382,100 → 379,388 | 200.7 → 202.1 s |
| rp2040 | 1,362, 6 (equal) | 1,734.3 M → 1,692.3 M (−2.42%) | 113.40 → 110.20 GB (−2.83%) | 280.5 → 273.1 MiB | 352,748 → 348,668 | 160.1 → 155.6 s |
| stm32f103 | 1,389, 6 (equal) | 3,449.7 M → 3,425.0 M (−0.72%) | 230.98 → 229.08 GB (−0.82%) | 249.8 → 240.2 MiB | 315,140 → 303,640 | 307.1 → 300.9 s |

Allocation counts repeat closely: three runs of the eager code counted
109,466,995 to 109,467,043 calls in nano's materialization stage. That stage
is unchanged: `callgrind` of nano's materialization stage gives 62,471,571,155
and 62,485,692,003 instructions for two baseline runs and 62,443,345,901 for
the candidate.

Instruction counts repeat to within 0.02%, so they measure the CAM audit,
where the saving is, without host noise. `valgrind --tool=callgrind` on nano in profile mode with no DRC
checks (`EASYDUINO_STAGE=profile EASYDUINO_CHECK=none`), stopped after the CAM
round-trip audit:

| Scope | Baseline | Candidate |
| --- | ---: | ---: |
| Whole run up to the end of the CAM audit | 432,034,030,202 | 413,782,485,735 (−4.2%) |
| `FabricationPackage::audit_cam_round_trip` | 298,134,631,503 | 279,921,520,268 (−6.1%) |
| `PcbLayout::materialize` | 62,385,866,359 | 62,353,052,210 |
| `build_cross_operand_carrier_pairs` | 41,751,653,836 | 23,721,422,290 (−43%) |

The eager preparation itself was 19,035,837,826 instructions, 4.4% of the
baseline run.

### Rejected: direct homogeneous degree elevation (H16)

`RationalBezier2::elevated_to_degree` still stores every intermediate degree
in the source's elevation cache. The direct formula
`H'_i = Σ_j C(n, j) C(D − n, i − j) / C(D, i) H_j`, implemented in a temporary
probe with exact integer binomials, gives exactly equal homogeneous controls
(STRICT comparison of every coordinate) for rational and for algebraic
controls. Bytes retained by a
kept source after one request, against one directly built target (counting
allocator, requested bytes):

| Source degree n | Target D | Slots kept | Retained by source | Direct target | Cold iterative | Cold direct |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 8 | 39 | 23,208 B | 9,928 B | 114 µs | 43 µs |
| 2 | 16 | 147 | 72,136 B | 16,856 B | 215 µs | 89 µs |
| 2 | 32 | 555 | 299,352 B | 20,520 B | 1.03 ms | 0.17 ms |
| 2 | 64 | 2,139 | 1,237,192 B | 43,752 B | 3.87 ms | 0.38 ms |
| 3 | 64 | 2,135 | 1,253,000 B | 44,520 B | 2.96 ms | 0.50 ms |
| 6 | 16 | 125 | 57,488 B | 13,368 B | 129 µs | 132 µs |
| 6 | 64 | 2,117 | 1,270,088 B | 41,680 B | 2.47 ms | 0.87 ms |
| 6 (algebraic) | 64 | 2,117 | 1,874,736 B | 206,992 B | 7.9 ms | 3.9 ms |

A repeated request is a cache hit (0.5–2.6 µs). Requesting every degree from
n+1 to 64 in turn costs 2.4–2.9 ms with the cache (6.8–21 ms for algebraic
controls) and 9.6–22.7 ms by direct computation per request (25.6–66.1 ms):
1.7 to 8.4 times slower. Times are single cold samples. No real path elevates
far: the six boards make no `elevated_to_degree` call, and in the release
unit-test suite the production callers are degree alignment in
`same_projective_control_net_degree_aligned` (1→2, 2→3, 2→4, 2→5), line-image
alignment before rational intersection (2→5) and NURBS span elevation (2→3,
2→4); the highest production target is 5, and 69% of the 1,711 calls hit the
cache. The quadratic retention is real only for explicit high-degree requests,
and target-only storage would regress sequential promotions, so the cache is
unchanged.

### Rejected: shared Boolean selection views (H17)

None of the six boards makes a nontrivial `boolean_regions` call; their
Booleans are single operations. Hyperbrep's axial-shell validation is the only
caller outside tests, and its call is nontrivial only when several caps lie at
one height. On the batch bench in all-four mode, per-operation output
construction is 47.7% of the samples for `circles`, 39.4% for
`elevated-circles`, 31.6% for `analytic-curved-cap`, 11.5% for `capsules`,
8.4% for `mobius-cubic-overlap` and about 1% for `aligned-conic-overlap`. The
part the lead proposed to share, walking, cloning and reversing split
fragments and building the selected graph, is at most 2 of the 39–52 samples
of that stage for `circles` and `elevated-circles`. The rest depends on the
selected output: for `circles`, half is the coalescing pass testing each kept
arc fragment for an exact line image and 40% is certification of tangent
successors; on nano, loop-role certification
(`retained_loops_have_pairwise_disjoint_bounds`, 34%) and line merging (55%)
dominate the per-operation stage, which is 17.3% of the run. Sharing views
would not remove either.

### Not applicable: bounded span-pair preparation (H19)

Region carriers are single Bezier spans, so every `prepare_rational_pairs`
call made by a region Boolean prepares one span pair: 16–218 calls per board,
23 in the one-cell pathological Boolean, 1,638 in the release unit tests, all
1×1. Each span pair first rejects certified-disjoint bounds before building
candidates. The Cartesian product is reached only by direct intersection of
multi-span curves. A probe of uniform cubic B-splines: a 4-span steep spline
across a 4-, 16- or 64-span zigzag (16–256 span pairs, one contact) takes
2.3–4.6 ms; two mirrored zigzags of 4, 16 and 64 spans (16, 256 and 4,096 span
pairs; 6, 18 and 66 contacts) take 35, 45 and 69 ms, with 1.1, 1.7 and 3.6 MB
peak transient and 0.7, 1.0 and 1.4 MB retained by the result and the curves'
caches. No measured workload makes this material.

### Audit: retained authority and accelerators (H20)

Requested bytes in a temporary probe (release build; the second run of each
case, after process-lifetime tables are warm). "Queries" are `signed_area`,
`filled_area`, `loop_roles`, five `classify_point` and `boundary_paths` on
each of the four results.

| Operands | Authored | All-four results | Results after operand drop | STRICT queries add | APPROXIMATE_512 after STRICT | Contact points after results drop | After all drops |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| two capsules | 10,088 | +20,272 | 21,272 | +31,768 | 0 | 752 | 0 |
| two circles | 10,408 | +29,288 | 31,144 | +74,264 | 0 | 896 | 456 |
| capsule, round-joined route | 76,944 | +176,976 | 259,400 | +246,384 | 0 | 80,832 | 26,952 |
| two clipped cubic regions | 29,256 | +81,211 | 103,259 | +27,472 | 0 | 27,800 | 6,880 |

Cloning the four results costs 32 bytes, and regularizing a normalized region
none. Results share carrier allocations with their operands, and contact
points keep their sources, as endpoint authority should. The query caches add
27% to 240% of a result's bytes; the exact signed area is the largest of them
(2.5, 47.8, 231.1 and 49.7 KB on first use in the process), then the boundary path views
(9–49 KB) and classification (10–24 KB). A strict proof serves a later
approximate query without new entries. After eight successive unions of
capsules and circles the final value holds 5.4 KB (11.9 KB after the queries);
keeping the history holds 102 KB, and the final value alone is 11.7 KB once
the history is dropped. Dropping everything returns to within 208 bytes; first
runs leave bounded process-lifetime state (small-rational tables, thread-local
constant approximations, the 32-entry weak exponential cache). No cycle was
found.

On nano (profile stages, counting allocator) the live heap is 80.0 MiB after
materialization, 87.6 MiB after the report projection and 111.2 MiB after the
DRC checks; dropping the DRC handoff frees 5.8 MiB. Over the default pipeline
the peak (201–308 MiB on the six boards, candidate build) is far above the
final live heap with the report (108–170 MiB), so transient work, not retained
state, sets the peak. Of the 87.6 MiB live after the report projection,
`heaptrack` attributes by innermost project frame 30% to `Rational`
construction (the exact scalars), 17% to rational derived forms retained by
`hyperreal` (`retain_linear`, `retain_negation_entry` and inverses), 9% to
`Computable` evaluation cells and about 12% to hypercurve structures
(arrangement traversal output, `Curve2` objects, retained fragments, native
span promotion, circular conic provenance). Allocations made inside pi-Laurent
sign normal forms account for 21% inclusively. No hypercurve accelerator is
large enough at board scale to justify eviction that would cost recomputation,
so none was implemented.

## Leaf signs, eliminant remainders and fillet-centre factors (2026-10-23)

Items H13–H15 of the 2026-10-22 research queue, rechecked at `d3d5e6ebef`.
`FUTURE_WORK.md` sections 1, 2 and 9 record what remains open. Each workload
ran in release builds, one process per row, on a shared 16-core host with
load 8–25; wall time is noisy evidence, and the before/after rows of each
table ran under comparable load. A temporary route probe and `gdb`
backtrace samples located each cost; neither is committed.

**H14: the degree-192 equality is a remainder, not a gcd.** The 47.6 s proof
in `chamfered_quadratic_bevel_stroke_round_trips` is reached from
`cmp_bezier_parameter`: the bounded vanishing replay declines (its
elimination budget is 10), and the sign fallback reduces the degree-192
rational eliminant modulo the local root's degree-6 relation over a
two-source, one-extension tower (two quartic sources, so absolute degree at
most 192). The remainder is identically zero, which is the equality proof.
No gcd or root isolation is involved, so a modular/CRT gcd with a maximality
certificate has nothing to replace here; a modular image could only prove a
nonzero remainder, and a modular zero proof would need height bounds for
tower coefficients through source reduction. Two exact changes in Hypersolve
(its `PERFORMANCE.md`) shorten the same proof. The remainder now follows the
eliminant's Horner sequence (19,635 to 2,430 tower products), and
source-quotient reduction no longer computes the content gcd of each wide
product, which was 13 of 15 samples of the remaining time. Every remainder
coefficient is unchanged.

| Chamfered bevel stroke | Remainder | Whole case |
| --- | ---: | ---: |
| `d3d5e6ebef` | 48.4 s | 62.8 s |
| Horner schedule only | 16.4 s | 28.3 s |
| content gcd removed only | 4.85 s | 19.7 s |
| both | 1.35 s | 13.4 s |

Alternating runs of the final build against every change switched off at run
time took 17.4 and 14.7 s of user time against 66.8 and 78.8 s.

**H13: leaf signs.** `refilleting_a_filleted_vertex_completes` reached
`dense_two_positive_square_root_sum_sign` as described in section 1, but the
leaves are not where the modular-before-expansion hypothesis puts the cost.
After affine source collapse every leaf captured with a 500 ms threshold was
a univariate polynomial of degree 27 in one selected source (a root of a
degree-28 polynomial with 74-bit coefficients), with coefficients of 1,400
to 64,000 bits. The existing modular coprimality certificate already proves
each one nonzero before any refinement (an independent exact gcd over Q has
degree 0), and the values are not small: for five leaves evaluated at high
precision, `|leaf(root)|` is `2^600` to `2^5610` against coefficients of
`2^938` to `2^7685`, a relative cancellation of 340–2,080 bits. The time was the
certified refinement that follows: 21 of 24 samples were in
`coprime_filter_sign_by_bisection`, inside the exact interval Horner and the
Bernstein restriction to each bracket, normalizing a rational with a wide gcd
at every operation. Expansion of the leaf was not visible in the samples. A
modular norm before expansion would therefore remove neither cost, and was
not built.

The interval Horner and the Bernstein test now run over integer common
denominators. With `D` the coefficients' denominator and the bracket
`[p/q, r/q]`, the Horner enclosure after `x^i` is `D q^(n-i)` times the
rational one, and the coefficients of
`sum_i (D c_i) (p + r x)^i (q + q x)^(n-i)` are positive multiples of the
Bernstein coefficients on the bracket. Both decide exactly as before:
`rational_bernstein_sign_regression` compares 1,152 polynomials and brackets,
and edge cases, with the rational basis change and an exact `Real` interval
Horner.

| Refilleting a filleted vertex | Outcome | Wall |
| --- | --- | ---: |
| `d3d5e6ebef`, and with the H14 changes | killed at the limit | > 1,508 s |
| integer Bernstein test only | completed | 527 s |
| integer Bernstein and Horner enclosures | completed (twice) | 291–296 s |
| final commits, host load 7 | completed | 163 s |

Four leaves with 63,500-bit coefficients took 101–137 s each in the second
row; the third row is the same with or without the H14 changes. The
chamfered case took 13.3 s in the same final run.

The [December enclosure review](../../docs/research/feature-tradeoffs.md#integer-bracket-signs-27-december-2026)
checks the same integer sign identities after switching to three linear
rows. A proof can reuse the scaled coefficients on a narrower bracket.
The row count bounds coefficient slots only. The bit lengths of the
current powers, products and sums still depend on the polynomial and
the endpoint denominators. The October timings above are historical.

**H15: the degree-214 fillet centre factors.** The centre that reaches
`selected_parallel_normal_parallel_intersections` in
`round_stroke_of_a_filleted_nurbs_pair_completes` is a root of a square-free
integer polynomial of degree 214 (425-bit coefficients, content 1) on
`[63/64, 127/128]`; its coefficient field is Q, so relative and absolute
degree agree. Over Q it factors as degrees 2, 8, 40 and 164
(`3t^2 - 3t - 1`, a degree-8 factor with 10-bit coefficients, and factors
with 73- and 341-bit coefficients). The factors divide it exactly and their
product is the polynomial. Only the degree-164 factor changes sign on the
isolating interval, so it owns the selected root. It is irreducible: its
factorization patterns modulo 19, 29 and 31 (degrees 77+37+24+15+6+3+2,
139+22+3 and 83+66+9+6) admit no proper factor degree in common. The
selected value therefore has intrinsic degree 164, 23% below the published
214. SHA-256 of the captured polynomial file:
`e56954fbe73023ba266e011b4e2ae1bb702d6bf43c59fd9574e6b2ca6560d2f6`.

Reduction to that factor was measured by substituting it, read from a file,
in two places. Each projection of this resultant in the fillet yields ten
roots in its domain; two belong to the degree-164 factor and eight to the
others.

| Round stroke of the filleted NURBS pair | Fillet | Calls 1–4 of the kernel | Call 5 |
| --- | ---: | --- | --- |
| degree 214 | 15.9 s | 0.23, 12.1, 0.33, 169 s | not finished at 40 min |
| degree 164 at the kernel only | 20.1 s | 48.7, 128, 101 s, ... | stopped |
| degree 164 at the resultant | 25.8 s | 1.13, 27.3, 1.33, 105 s | not finished at 40 min |

Substituting at the consumer breaks the shared identity with the other roots
of the 214 polynomial, and comparisons then build gcds and Sturm counts.
Substituting at the source keeps it, but mixed 214/164 roots still cost more
in three of four calls. No factorization over Q exists in the stack to make
the reduction cheap, and it does not complete the stroke, so it was not
adopted. In call 5 every sample was in `LocalAlgebraicField::reduce`, which
divided in normalized rational `Real` arithmetic; it now uses the integer
remainder of Hypersolve's quotient-ring reduction. The same deterministic
sequence of reductions reached its 176th reduction after 119 s instead of
1,545 s, and the samples moved to the bivariate subresultant
pseudo-remainders of `local_sturm_sequence`. The stroke still does not
finish within 30 minutes.

The release suite passes with every change and with every change switched off
at run time, the two runs of each test binary concurrent: 66 binaries,
identical results, 4,093 s of user time against 4,141 s.

## Local selected-root comparison (2026-10-23)

Items H09–H12 of the 2026-10-22 research queue, rechecked at `916e1e5f41`.
`FUTURE_WORK.md` section 9 records what remains open.

**Overlapping polynomial roots.** When the isolators of two recursive roots
still overlap after the 32-step native refinement and the projective-scalar
routes do not apply, `cmp_by_refinement` now asks
`order_against_polynomial_root` in each direction, in a bounded exact pass.
The stored bracket `[a, b]` of a polynomial root `q` isolates one simple root
of its defining polynomial `g`, with `g(a)` and `g(b)` nonzero and of
opposite signs. The other value is ordered exactly against `a` and `b`;
strictly inside, the sign of `g` there decides the order against `q`, and a
zero proves equality. The sign is evaluated in that value's field through
`recursive_polynomial_sign_joined`. If both directions decline, the former
512-step bisection and global promotion follow unchanged.

**Proved native equalities.** A recursive root's shared projection cache now
keeps up to four native algebraic roots it has been proved equal to, by the
native-root replay or by the exact promoted comparison. A later comparison
with the same root identity (shared refinement authority, or equal
polynomial, interval and root count) answers `Equal` from that entry. Only
exact equality proofs are kept; the `APPROXIMATE_512` terminal, unequal and
undecided comparisons leave no entry. The entries live as long as the root's
projection, which its clones and refinements share; each holds one reference
to a native root's data, the first four are kept and none is evicted, and a
poisoned lock reads as empty. A warm entry changes only the route to the same
exact answer.

`chamfered_quadratic_bevel_stroke_round_trips`, release build, one process
per row, run directly from the test binary with
`HYPERCURVE_OPEN_PATH_TRACE=1 <binary> chamfered_quadratic_bevel_stroke_round_trips --ignored --exact --nocapture`
under `/usr/bin/time -v`, single samples on a shared 16-core host with load
8–21:

| Variant | Outcome | Wall | User | Peak RSS |
| --- | --- | --- | --- | --- |
| `916e1e5f41` | killed at the 2,400 s limit | 2,400 s | 2,149 s | 151,492 KiB |
| order certificate only | completed (five runs) | 539–647 s | 468–563 s | 24,840–25,044 KiB |
| certificate and native-equality retention | completed (two runs) | 61–67 s | 63 s | 24,220 KiB |

A temporary route trace (not committed) located each cost. The baseline
spends its first 19.7 s in one comparison of two equal local roots that
exhausts the 512 bisection steps, then promotes both (0.98 s and 0.49 s); a
backtrace at eight minutes is still refining equal local roots while it
rebuilds the stroke region from its boundary. With the
certificate, the six comparisons of equal local roots take 0.11–0.34 ms each,
and 97% of the time is one pair: a degree-6 local root over a two-source,
one-extension tower against the equal root of the degree-192 polynomial that
the chord/parallel system projects for its candidates. Each exact proof of
that equality takes 44–80 s, and the arrangement asked it nine times for one
root identity. With retention it is proved once (47.6 s) and answered from
the entry eight times (3–40 µs).

Allocation calls and requested bytes, from a temporary counting allocator
(not committed). Comparisons of the fixtures in
`recursive_polynomial_roots_compare_through_retained_defining_signs`, STRICT,
two runs each with identical counts:

| Pair | Certificate disabled | Certificate |
| --- | --- | --- |
| roots of `f` and `7f` over rebuilt fields | `Equal`, 2,786,129 / 160.9 MB, 118 ms | `Equal`, 17,744 / 0.95 MB, 0.95 ms |
| roots of `f` and `f - 2^-600` | `Uncertain(Ordering)`, 2,891,495 / 172.9 MB, 120 ms | `Less`, 20,767 / 1.14 MB, 1.2 ms |
| reciprocal chart and its own relation | `Equal`, 3,339,889 / 190.3 MB, 129 ms | `Equal`, 20,047 / 1.10 MB, 1.1 ms |

The second row is a completion change: the two roots are 2^-603 apart, 512
bisection steps cannot separate them, and the promoted comparison stays
undecided. The whole chamfered case, certificate in both variants:

| Variant | Allocation calls | Requested bytes |
| --- | --- | --- |
| without retention | 5,478,337,501 | 1,220.6 GB |
| with retention | 841,295,069 | 149.5 GB |

Release suite with the route trace (`cargo test --release --locked
--all-features --no-fail-fast -- --test-threads=2`): before, 64 comparisons
of two polynomial roots and 12 of a formula root with a polynomial root ran
all 512 steps and then promoted both roots; the polynomial pairs alone spent
31.0 s of thread time in that loop. After, 76 polynomial pairs are decided by
the certificate (72 `Equal`, two `Less`, two `Greater`), and the 12 mixed
pairs decline and keep the former route, about 0.1 s each. Every test passed
in both runs.

**Rejected: promotion first against high-degree native roots.** Promoting
the local root and comparing two native roots, before the local vanishing
test, when the native degree exceeds eight times the local degree: the
chamfered case took 631 s against 559 s for the local test, and each of the
nine equalities took 62–82 s either way. The local root's promotion itself
took 0.13 s; the native comparison with the degree-192 root is the cost.

**Original two-sided coefficient-field experiment (H09).** The query
at `t² = 2 + √2` returned `Unsupported` when the query field also
contained an independently selected `√3`, in both source orders.
Factoring a union from `recursive_merge_projective_point_fields` decided
all queries in a bounded pass without promotion. The traced release suite
before and after the certificate and the four open-path workflows reached
the case only from the regression. The experiment was removed.

The [December review](../../docs/research/rustdoc-audit.md#independent-coefficient-fields-27-december-2026)
enabled `recursive_polynomial_root_signs_queries_over_an_independent_source`
as an ordinary test and measured a separate selected-field implementation
on prepared cubic incidence. The workflow timings below predate that change.

The historical workflows at `916e1e5f41`, same host and limit:

| Workflow | Baseline | Now |
| --- | --- | --- |
| `chamfered_quadratic_bevel_stroke_round_trips` | killed at 2,400 s | 61–67 s |
| `round_stroke_of_a_filleted_nurbs_pair_completes` | killed at 2,400 s (fillet 18.2 s) | unchanged; selected-fiber isolation over a degree-214 fillet centre |
| `refilleting_a_filleted_vertex_completes` | killed at 2,400 s (first fillet 29 ms) | unchanged; dense two-radical signs in the second fillet |
| fillet, round stroke, rebuild, reverse, second fillet, erosion | not present | line/line corner completes; arc/line corner blocks in the erosion |

## Exact box containment (2026-10-23)

`Curve2::box_containment` and `CurvePath2::box_containment` are new queries
(C07 of the 2026-10-22 research queue). At `1a279a3f6f` the only path-level
answer was `bounds()`, the cached control-hull box for polynomial Béziers. For
the cubic `(8, 0), (9, 3), (11, 3), (12, 0)`, which reaches `y = 9/4`, that box
reaches `y = 3`, so Alumina's travel check rejects `y <= 5/2`. The decision
also depends on the representation: the halves at `t = 1/2` have hull height
9/4 and are accepted, and the pieces at `t = 1/3` reach 8/3 and are rejected.
The new query keeps `bounds()` as the fast path and decides each remaining side
from exact extremum candidates, so the same image gives the same answer for
the unsplit cubic, splits at 1/2, 1/3 and (1/3, 5/8), cubic splines with
knots inserted at 1/2 or at 1/3 and 3/4, and all their reversals. The answer for
`y <= 2` is an escape at `(10, 9/4)`; for `y` at most the irrational peak
`5/9 + 7 sqrt(7)/18` of `(0, 0), (1, 3), (2, 1), (3, 0)` it is contained.
Existing operations are unchanged: no shared path was edited.

Per-query requested allocations and medians of 200 iterations after one
warm-up, release build, from a temporary counting-allocator test (not
committed). Load average was about 22 on 16 CPUs, so times are descriptive.
"Warm" reuses one path, whose `bounds()` is cached; "cold" constructs it.

| Workload | Allocation calls | Requested bytes | Median |
| --- | ---: | ---: | ---: |
| Fixture, `bounds()` and four comparisons, `y <= 5` (warm) | 0 | 0 | 0.1 µs |
| Fixture, `box_containment`, `y <= 5` (warm) | 0 | 0 | 0.1 µs |
| Fixture, `bounds()` and four comparisons, `y <= 5/2` (warm, wrongly rejects) | 0 | 0 | 0.1 µs |
| Fixture, `box_containment`, `y <= 5/2` (warm) | 8 | 656 | 2.1 µs |
| Fixture, `box_containment`, `y <= 2` (warm, escapes) | 8 | 656 | 2.1 µs |
| Fixture, construct and `bounds()` check, `y <= 5/2` (cold) | 11 | 2,112 | 1.4 µs |
| Fixture, construct and `box_containment`, `y <= 5/2` (cold) | 19 | 2,768 | 3.6 µs |
| Irrational peak + 2^-200 (warm) | 412 | 26,429 | 43.4 µs |
| Irrational peak, tangent (warm) | 401 | 25,936 | 41.4 µs |
| Irrational peak - 2^-200 (warm, escapes) | 412 | 26,416 | 42.1 µs |
| Arc of radius sqrt 2, `y <= 7/5` (warm, escapes at `(0, sqrt 2)`) | 150 | 8,904 | 13.4 µs |
| Arc of radius sqrt 2, `y <= 3/2` (warm, decided by `bounds()`) | 24 | 1,416 | 1.9 µs |
| Three-span cubic spline, `y <= 5/2` (warm, decided by `bounds()`) | 0 | 0 | 0.1 µs |
| Three-span cubic spline, `y <= 7/3` (warm, middle span refined) | 23 | 1,832 | 2.3 µs |

A second run at lower load reproduced every allocation count, with medians
25 to 45 percent lower; the spline row is from that run.

The rejected alternative, halving until every piece's control hull lies in
the box (public `split_at` and `bounds()`), needs 3 hull tests for the
dyadic-peak fixture at any gap. For the irrational peak it needs 5, 9, 17, 25,
65 and 201 hull tests for gaps of 2^-4, 2^-8, 2^-16, 2^-24, 2^-64 and 2^-200,
taking 0.09 to 10.7 ms, and at the tangent bound it is still undecided after
12 levels. Tests: `tests/curve_box_containment.rs`.

## Concurrent contacts on a shared circle and line (2026-10-22)

Region construction now decides two contacts that share one circle and one
supporting line by the side of the circle center's projection on the line
(`contacts_decided_same_from_shared_circle_and_line`; `FUTURE_WORK.md`
section 7 has the argument). It runs before the general `same_point`
comparison and applies only when both contacts share the circle and share the
line, by carrier or by retained allocation. This is a capability extension:
the Easyduino STM32F103 copper aggregate previously ended in a typed
`RealSign` blocker.

Full release pipeline, one board per process, baseline `282a3eac52` and the
candidate built from the same tree. The two variants ran concurrently on a
shared 16-core host, one sample each, so the times are noisy evidence only.
Command, from `crates/hypercircuit`:
`EASYDUINO_BOARD=<board> /usr/bin/time -v <easyduino_full_pipeline binary>`,
built with `cargo bench --locked -p hypercircuit --bench easyduino_full_pipeline --features "drc interchange" --no-run`.

| Board | Baseline | Candidate | Findings, release blockers | Peak RSS, KiB |
| --- | --- | --- | --- | --- |
| nano | 80.9 s | 81.3 s | 268, 6 → 268, 6 | 302,456 → 302,648 |
| uno | 79.0 s | 78.6 s | 847, 6 → 847, 6 | 270,072 → 270,400 |
| esp32 | 82.2 s | 81.5 s | 911, 5 → 911, 5 | 276,688 → 277,260 |
| esp32s3 | 160.1 s | 159.2 s | 1,705, 5 → 1,705, 5 | 381,728 → 381,944 |
| rp2040 | 119.7 s | 120.7 s | 1,362, 6 → 1,362, 6 | 351,468 → 351,916 |
| stm32f103 | typed termination after 153.5 s | completed in 201.2 s | none → 1,389, 6 | 229,776 → 315,168 |

The release-snapshot comparison in the benchmark runs only without a board
filter, and its fixture (`tests/fixtures/easyduino/ordinary-release.json`)
predates later changes: Nano's 268 findings already differ from its 236, so
that fixture was not used as evidence and is left unchanged.

Allocation calls and requested bytes, from a temporary counting-allocator test
(not committed), debug build, two rounds, identical inputs per variant:

| Workload | Baseline | Candidate |
| --- | --- | --- |
| Two circles, `boolean_regions` | 17,788 / 1,316,467 B | 17,788 / 1,316,467 B |
| Pad ∪ route | 239,654 / 16,389,943 B | 239,654 / 16,389,943 B |
| Pad, route and zone outline, one compound region | 663,570 / 44,726,162 B | 663,570 / 44,726,162 B |
| Zone outline cut by the route | 168,329 / 10,364,849 B | 168,329 / 10,364,849 B |
| Pad, route and cut zone (the regression) | 1,828,837 / 115,124,044 B, `RealSign` blocker | 1,647,109 / 106,228,039 B, completed |

The second round repeats each count pattern: unchanged rows are equal in both
variants, and the regression row is 1,804,253 failing against 1,622,251
completing. The benchmark executable grows by 3,048 bytes (42,014,880 →
42,017,928). Raw logs were not archived in the evidence repository; this
entry records the commands and their summary.

## Restricted-support and relation-restriction refactors (2026-10-22)

The 2026-10-22 remaining-research queue (items H01–H03, written from
source inspection of older revisions) proposed three internal refactors: one
chart-qualified restricted-support view shared by open spans and region
carriers, one support-pair query for the open and filled consumers, and one
relation-restriction contract that separates empty, singleton and
one-dimensional components. A refactor is retained only for a measured
benefit, so the defects they name were rechecked at `282a3eac52` through the
public API with a temporary probe, not committed:

- **Singleton at the end of a clipped overlap.** Pieces of one support that
  touch at a single point give exactly one non-transverse contact there, and
  both contact parameters replay to that point. Checked in all four traversal
  combinations, both operand orders and both predicate policies, for: lines
  [0,1] and [1,2], and a line split at a rational and at an irrational
  parameter; touching and split arcs; quadratic, cubic, circle conic, ellipse
  conic, rational cubic, spline (inside a span and at a knot) and NURBS
  splits; authored quadratics touching on one parabola; a line against a
  degree-elevated line; and a retraced quadratic against a line. Arcs over
  [0°, 270°] and [180°, 360°] keep both the overlap and the separate contact
  at 0°. Region Booleans of corner-touching squares and of arc, conic and
  parabola segments touching at one point give the expected area for all four
  operations in both orders.
- **Restrict, reverse, restrict.** Cutting a curve at an algebraic contact
  parameter, reversing the tail and cutting it again keeps the singleton
  contacts, including against the first prefix and after a 3-4-5 rotation and
  a reflection. Checked for a line, minor and major arcs, quadratic and cubic
  Béziers, circle, ellipse and hyperbola conics, a rational cubic, a spline
  and a NURBS curve.

No case failed or stayed undecided, so none of the three refactors has a
completion benefit to measure; what remains is source consolidation, which
does not justify migrating several pair families in one change. H01 and H03
are therefore not retained, and H02 is deferred until a support-pair defect
or a measured cost names a family to migrate first.
`CurveIntersectionOverlap2::restrict` still returns `None` for a singleton
restriction, as its documentation states: it reports positive-length
components only, and intersecting the restricted curves reports the point.

## Polynomial-branch sections by rational lines (2026-10-22)

The vertical section below now extends to every authored `LineSeg2` with
rational endpoints, and to returned restrictions of one. For a non-vertical
line the candidate abscissas are the distinct real roots of
`F(x, y0 + (x - x0) dy/dx)` in the source rectangle. A root is kept only when
the branch's own fiber point there satisfies `dy*x - dx*y + c = 0` exactly, so
roots that belong to another branch of the same zero set are discarded; roots
of even multiplicity are tangencies and are kept. Interior contacts carry the
sign of `(dy F_y + dx F_x) F_y`, so a tangency publishes a certified zero
cross sign and no transverse claim. Boundary contacts are classified only
where `F_y` is proved nonzero, as before. An identically zero substitution
means the line lies in the zero set; that remains a typed `Unsupported`
blocker rather than an empty result. The line parameter is `(y - y0)/dy` of
the branch point, which replays it, or `(x - x0)/dx` on a horizontal line,
which stays in the abscissa's own field. At `a7532c51f8` every non-vertical
line returned `Blocked(Intersection, ImplicitPolynomial, Unsupported)`.

Acceptance, `tests/polynomial_curves.rs`: the quintic against `y = 3x` (a
root of `243x^5 + 14x + 5`) in both orders and all reversals, both operands
split, every returned line piece against the returned branch pieces at their
shared boundary, and a second line `y = x/2 - 9/10` on a restricted piece; the
upper half of a circle met twice by `y = 3/5` while the lower half, which
shares the substituted roots, is disjoint; `y = 0` tangent to `y = x^2` with a
zero cross sign, `y = 1/4` crossing it twice and `y = -1/4` missing it; the
line through the quintic's domain event `(-1, -1)`; and the line `y = x` inside
`y - x = 0` as a typed blocker in both APIs and orders. Contact coordinates
are checked against independently bracketed or solved roots. All three new
tests fail at `a7532c51f8`; the H05 tests pass unchanged.

Per-iteration requested allocations and CPU-pinned medians of 20 iterations
after one warm-up (load average about 16 on 16 CPUs; times are descriptive):

| Workload | Allocation calls | Requested bytes | Median |
| --- | ---: | ---: | ---: |
| Quintic, vertical `x = 0`, `intersect_curve` | 655 | 43,217 | 89 µs |
| Quintic, vertical, `intersection_topology` | 2,094 | 130,368 | 267–290 µs |
| Quintic, `y = 3x`, `intersect_curve` | 4,335 | 231,796 | 464–495 µs |
| Quintic, `y = 3x`, `intersection_topology` | 8,190 | 448,984 | 0.96–1.02 ms |
| Returned `y = 3x` line piece against branch piece, topology | 2,331 | 130,642 | 223–281 µs |
| Upper circle half, `y = 3/5`, two contacts | 5,023 | 266,498 | 414–483 µs |
| Lower circle half, `y = 3/5`, disjoint | 3,711 | 214,184 | 305–365 µs |
| `y = x^2` tangent to `y = 0` | 339 | 21,984 | 58–62 µs |

The vertical path keeps its H05 work: each vertical row allocates one more
83-byte vector of sections than at `a7532c51f8` (654 → 655 calls for the
section, 2,093 → 2,094 for the topology, 242 → 243 for endpoint reuse). The
sign-query polynomials are built only when a boundary or a non-vertical line
needs them. A sloped section takes about five times the time and seven times
the allocations of a vertical one, mostly for the fiber isolation over an
algebraic abscissa and the exact zero proof of the line residual there. A
disjoint branch still pays for root isolation and one residual sign per root
of the substituted polynomial.

## Polynomial-branch vertical sections (2026-10-22)

An unmapped `PolynomialCurveBranch2` now meets an authored rational vertical
`LineSeg2`, or a returned restriction of one, through `intersect_curve` and
`intersection_topology` in either operand order. At baseline `61da737db3`
all four entry points returned `Blocked(Intersection, ImplicitPolynomial,
Unsupported)`, and `split_curve` lowered every cut through Bézier support
spans, which a graph branch does not have. With the dispatch alone, the
topology still failed with `Blocked(Arrangement, ImplicitPolynomial,
Unsupported)`; graph-branch cuts now go to `split_at_parameters` in the source
abscissa chart.

At `x = c` the branch's own fiber authority selects at most one point. An
active boundary returns the retained boundary parameter and stored endpoint,
so an event keeps its event-fiber incidence. The line parameter is the affine
form `(y - y0) / dy` of that point, so evaluating the line, including at a
returned piece's endpoint, replays the polynomial point rather than building
coordinates. Neither operand is promoted to a Bézier carrier. Interior
contacts are simple open-fiber roots, so `F_y` is nonzero and they are
certified transverse with a cross sign from traversal alone. A boundary
contact is transverse only when `F_y` is proved nonzero there; the vertical
tangent of `y^2 = x` and the cusp of `y^2 = x^3` are not. Non-vertical and
irrational lines, mapped branches, branch pairs and filled regions with
polynomial boundaries keep their typed `Unsupported` blockers.

Acceptance, `tests/polynomial_curves.rs`: `y^5 + 5y + 5 - x` on
`[-1, 1] x [-2, 2]` (irreducible quintic fiber at `x = 0`) sectioned at
`x = 0`, both operands split, the right piece restricted and reversed and
sectioned at `x = 1/2`, and every returned line piece re-intersected with the
returned branch pieces at their shared endpoint. Coordinates are checked
against independently bracketed fiber roots, with reversal sign rules, and
with outside, short-line, rational-endpoint, domain-event, `2^-80` near-cut,
vertical-tangent and cusp cases, budget denial and recovery, strict →
approximate → strict certainty, and context drop before reuse. A unit test
covers duplicate, endpoint, unknown-span and out-of-range cuts. Four of the
five new integration tests fail at baseline; the fifth records the blockers
that remain and passes on both.

The change adds two carrier matches to the geometry-free intersection
dispatch and one to `split_curve` for other pairs. A counting allocator
(release, CPU-pinned, 20 iterations after one warm-up) recorded identical
per-iteration counts at baseline and candidate:

| Workload | Allocation calls | Requested bytes |
| --- | ---: | ---: |
| Native line/line `intersection_topology` | 75 | 12,544 |
| Selected-range quadratic/line evidence and topology | 1,357 | 129,724 |

Five alternating CPU-pinned process pairs of the `curve_path` bench gave a
median per-row ratio of 0.9925 (range 0.832–1.041;
`curve_path_immediate_intersection_topology` 14.809 → 15.017 µs). Three
pairs of `rational_bezier` gave 0.9923 (range 0.909–1.143). Every checksum
matched. The host load average was about 23 on 16 CPUs, so these are
descriptive and establish neither a speedup nor a regression ceiling. The
stripped bench executables grow 4,224 bytes (`curve_path`) and 10,128 bytes
(`rational_bezier`).

The new capability's own cost, for the quintic at `x = 0`:

| Operation | Allocation calls | Requested bytes | Median |
| --- | ---: | ---: | ---: |
| `intersect_curve` | 654 | 43,134 | 101 µs |
| `intersection_topology` | 2,093 | 130,284 | 312 µs |
| Returned line piece against returned branch piece, topology | 242 | 15,471 | 31 µs |

The topology costs about three times the section because each cut fiber is
re-isolated once for each adjacent piece; see `FUTURE_WORK.md` section 8.
Raw samples stayed in the working session and are not archived in the
evidence repository.

## Point equality from shared scalar facts (2026-10-18)

Point2 consumes Hyperreal's exact `immediate_equality` fact for coordinate pairs
with suitable known rational structure. Otherwise it uses its original
difference/zero-proof path. Shared point identity, symbolic fallback, numerical
policies, and supported inputs are preserved. A rational coordinate alone does
not certify equality of a mixed symbolic point. The acceptance tests allow
warming to establish a stronger proof and reject contradictory facts.

The [admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-18-point-equality-facts/README.md)
retains the same nine-family input construction and B-C-C-B probe: 36 processes,
72 first/repeated rows, and independently derived exact equality labels. The
full `1e12000 + i*1e-400` case remains unchanged. Repeated-traversal observations
are:

| Point family | Median time change | Allocation calls, baseline → candidate |
| --- | ---: | ---: |
| Integer | -76.03% | 5,952 → 0 |
| Shared coordinates | -66.69% | 5,952 → 0 |
| Same x coordinate | -81.12% | 6,048 → 0 |
| Decimal | -86.55% | 187,646 → 0 |
| Non-dyadic | -90.39% | 181,584 → 0 |
| Subrange | -75.57% | 1,090,336 → 211,131 |
| Superrange | -91.09% | 189,706 → 0 |
| Large coefficients | -21.37% | 1,161,938 → 977,072 |
| Symbolic | -3.99% | 1,103,760 → 1,103,760 |

The probe executable grows 1,160 bytes. Large-coefficient first-traversal live
payload grows 560 bytes, and subrange repeated-traversal live payload grows
736 bytes. The separate matched direct Rational control has a +3.27% decimal
median regression and +0.54% shared-storage change; those costs are retained
explicitly in Hyperreal's ledger. This is a scoped tradeoff for the Point2
improvements, not a uniform performance claim. Allocator instrumentation counts
requested Rust payload, excluding allocator overhead and native allocations;
it does not measure RSS or prove a retained-heap bound.

Independent semantic regressions and affected consumer suites accompany the
cost measurements. Twelve complete native reports remain byte-identical, and
the original full-board, copper-neck, and Gerber resource gates pass. These
checks do not establish a whole-application speedup. The exact-track importer
remains separately unadmitted: its combination with the unhinted proposal
failed the original timing gates; an inline/importer combination was not run.

## Native full-circle contour composition — 2026-10-15

`CurveString2` now restricts its zero-chord guard to lines. Equal endpoints of a
`CircularArc2` denote a full circle; arc validity and exact-query certification
remain owned by the existing carrier. The
[closed-edge evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-closed-edges/README.md)
retains the original runtime failure and unchanged zero-line rejection, and
checks full-circle winding, area, first moment, Booleans, annular difference
and offset reversal through `CurveRegion2`.

Three alternating CPU-0 process pairs against `d60bd1cf4` preserve all 12
default arc benchmark rows, original iterations and result tails. The four
large-input cases retain 256 arcs and ten iterations. The median of case
median timing ratios is **1.003615**, with range **0.910870–1.118080**.
The largest is structural-fact replay, 6.462 to 7.225 ns; cached top-level
evaluation changes from 232.643 to 243.940 ns (1.048560). These unfavorable
observations remain in the record. The 11.81% row exceeds a 10% cohort budget;
no universal budget pass or speedup is claimed. The completeness extension is
retained as a new feature baseline, with the predecessor and unresolved
controlled-host timing qualification preserved.

The unchanged arc harness has eleven result tails and one timing-only row;
its receipt equality is not an independent geometry oracle. The executable
shrinks 128 bytes to 16,714,312. Process peak RSS is 29,652–30,080 KiB before
and 29,692–30,020 after. No significant size/memory benefit is inferred.
Five absolute BREP composition/allocation cases are reported in
[BREP performance](../hyperbrep/PERFORMANCE.md); they do not isolate this method
or establish general operation work/memory bounds. The original full corpus
and superseded-candidate samples remain in the evidence bundle.

## Complete-image injectivity for connected native spans

`Curve2::has_certified_injective_image` reuses prepared rational evaluators and
existing strict axis-monotonicity proofs. Multi-span success also requires
exact joins and one common direction. It never caches a negative result or
uses provisional near-equality. `false` means no certificate, not a proven
self-intersection. The implementation adds no solver or global cache.

The [qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-spline-replay/README.md)
records positive/reversed/restricted weighted NURBS cases, backtracking and
disconnected-span rejection, strict behavior in a provisional scope, and three
rejected injectivity faults. A fourth fault tests BREP spline-image agreement.
Eight focused Hypercurve regressions pass; this is not a full Hypercurve suite.

A prepared two-span query takes a median 72 ns across three short 100-iteration
process samples in `hyperbrep`'s `spline_replay_cost` harness. Preparation is
outside timing. The 66 existing BREP receipts match, with a median case timing
ratio 0.989699 and largest 1.073174 against `7091576d8`. Whole executable size
increases 10,704 bytes; median process peak RSS changes from 21,764 to 21,712
KiB. These are descriptive cross-crate costs, not an isolated method size,
allocation count, statistically established speedup or complete growth bound.

## Rejected strict-scope entry fast path

The [scope-entry experiment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-14-strict-scope-fast-path/manifest.json)
skipped frame save/restore when the ambient state was already strict and had
no preview context. The candidate passed the focused policy and budget tests
and all 238 HyperBRep tests. Three alternating, CPU-0-pinned trials preserved
all 66 benchmark rows, iteration counts, units and checksums.

The median of per-case median timing ratios was 0.98947, but rational bilinear
tensor containment rose from 897 ns to 977 ns, and the benchmark executable
grew by 22,984 bytes. The candidate was rejected; the patch, all raw trials
and per-case comparisons remain available. These samples do not establish
statistical significance or a full-suite regression ceiling. Strict scope
isolation remains in force without this optimization.

## Native segment metrics

`Segment2::distance_squared` and `point_distance_squared` measure exact native
lines and circular arcs using endpoint, intersection, and stationary candidates.
The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-08-hyperdrc-native-geometry/metric-manifest.json)
retains independent distance oracles, both predicate policies, tiny separations,
large translations, reversal, degeneracies, preview isolation, and resource
failure tests. This adds a primitive measurement capability; HyperDRC's source
geometry and readiness consumers still need integration.

The [six-fixture probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-08-hyperdrc-native-geometry/metric-probe/manifest.json)
contains five sequential CPU-0-pinned trials of 1,000 iterations per row. Medians
are descriptive; the slower third trial is retained and no speedup or statistical
regression ceiling is asserted. There is no prior native metric implementation
in this comparison.

| Fixture | Warm query, µs | Construction and query, µs |
| --- | ---: | ---: |
| Line / line | 2.098 | 2.577 |
| Line / arc | 17.772 | 18.800 |
| Arc / arc | 27.729 | 29.437 |
| Concentric arcs | 4.913 | 6.429 |
| Disjoint angular sweeps | 7.064 | 8.705 |
| Independent radical radii | 69.549 | 74.431 |

The construction row includes fresh input and oracle construction; shared
scalar caches may already be warm. The initial and final results in every row
match exact fixture oracles. The benchmark executable is 4,752,824 bytes and
whole-process peak resident memory was 4,240–4,452 KiB. These are not per-query
allocation counts, a library-size delta, or a bound on scalar growth or runtime.

## Explicit operation work budgets

The shared refinement/promotion budget adds typed resource exhaustion without
changing the selected predicate policy. Its initial coverage and unbounded
paths are documented in `hypersolve::work_budget`; this is not yet a complete
time or memory bound for curve operations.

The retained counters inline their scope lookups and admission helper. The
[paired probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#curve-work-budget-accounting)
preserves every reported workload count and trace value across 11 unbudgeted
parameter workloads. The foundation's median changes range from -3.74% to +2.91%; the
initial variant's deepest isolation row was +5.28%. Both experiments and raw
samples are retained. The change provides a caller-visible resource contract;
no performance improvement, allocator reduction, or competitive-suite result
is claimed. Native budget/cache regression tests compare exact outputs after
exhaustion and retry, including simple roots, repeated roots, and the unchanged
five-root stationary-distance quintic.

The subsequent shared-isolator extension checks a thread-local activity flag
before accessing the budget stack. Its
[curve probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/curve-budget-fast/manifest.json)
again preserves all reported evidence, with medians from -4.18% to +3.95%
against the same pre-budget executable. The separate
[selected-fiber measurements](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#shared-ordered-field-and-selected-fiber-isolators)
retain both the initial overhead and the activity-flag variant. These focused
probes do not establish a full-suite regression ceiling or a time bound.

The subsequent represented-root image hooks preserve budget exhaustion through
coordinate and arithmetic adapters. A denied coordinate promotion leaves a
lazy point unresolved and retryable; a completed exact point remains reusable
with no additional budget. Solver image timings and the constant-image
overhead experiment are recorded in the
[image-promotion gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#represented-root-image-promotions).

Selected-fiber image and quotient adapters also preserve typed budget failure.
The analytic-point adapter stops after a denied coordinate projection, and
selected-fiber helpers retain exact saturation evidence on a larger-budget
retry. This prevents a resource denial from starting a general-resultant or
global-scalar fallback. The associated solver
[projection measurements](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#selected-fiber-projection-promotions)
cover inactive accounting overhead, not a complete curve-operation bound.

Shared bivariate and tensor-axis resultants now expose resource exhaustion
through the curve projection adapters. The public rational-curve intersection
regression retains a typed pair blocker after a denied elimination, then
recovers all three certified contacts under a larger budget and compares their
evidence with an unbudgeted query. These additional hooks also increase the
admitted work counted inside existing tensor-image and tagged projections;
the counters describe the instrumented algorithm and retained evidence, rather
than a fixed cost for each public API call. See the
[elimination measurements](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#shared-bivariate-and-tensor-elimination)
for the selected solver workloads.

Fixed-rank norm and subresultant adapters now preserve the same resource
blocker. Curve regressions retain an even contact whose target degree drops
only in the selected source factor, and recover the exact projected parameter
after a denied three-variable norm. Both policies return certified results
after retry; exhaustion does not authorize a tensor or approximate fallback.
The [fixed-rank solver probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#fixed-rank-norms-and-subresultants)
records selected inactive-accounting timings and executable size, with exact
retry evidence tested separately.

Cofactor lift replay now preserves budget exhaustion through candidate pairing
and stops alternate lift attempts after a resource denial. Its operation cache
leaves denied reports uncached, then retains a completed exact report for reuse
without another promotion. Regressions cover both policies, cached proof reuse,
an already exhausted scope, and certified pairing after a larger-budget retry.
The [native lift probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#cofactor-parameter-lifts)
measures cofactor construction; it does not time the entire curve replay/cache
path.

Common-component adapters now stop on budget exhaustion while extracting source
correspondences, saturating rootless axis factors, splitting selector boundaries,
removing branch-zero factors, and reducing multiplicity. A partially processed
support cannot become a completed component result. Trivariate factor replay
also propagates normalization failure before an alternate factor or approximate
policy attempt. Both policies have exact retry regressions, including denial
after a previously extracted factor. The
[component probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/benchmarks/baselines/2026-10-08-properties/README.md#common-components-and-axis-factors)
measures the native solver paths; it does not establish timing or allocation
bounds for those complete curve consumers.

## Rational-image batch API gate

HyperSolve's shared-denominator transform is now consumed through the immediate
`transform_algebraic_root_rational_images` operation. Its
`AlgebraicRootRationalMap` remains a mathematical map reused across separately
discovered roots. HyperCurve's private conic carrier is correspondingly a
`ConicParameterCandidate2`; no preparation lifecycle remains at this boundary.

Three serialized 20,000-iteration runs gated the immediate batch migration.
The rational Bezier algebraic point-and-tangent image median moved from
6.132 us to 6.123 us per iteration (-0.15%), and every run retained all 40,000
expected transformed coordinate images.

Three serialized optimized runs compared the live code with archived
pre-change HyperSolve and HyperCurve sources. The 20,000-iteration rational
Bezier algebraic point-and-tangent image row moved from a 5.317 us median to
5.315 us per iteration (-0.04%). The 100-iteration irrational-weight
conic/cubic contact row improved from a 736.837 us median to 732.518 us per
query (-0.59%). Every run retained its expected transformed-image and contact
checksums.

## Runtime path tracing

Coverage is audited by executable public family, not by assigning artificial
timings to every enum variant, evidence accessor, or zero-cost data carrier. A
family is covered only when a public workload has semantic test assertions, a
release benchmark, and—when it enters exact computation—a nonempty dispatch
recording. Finite-only adapters are benchmarked and tested but correctly have
no exact-dispatch requirement.

| Public executable family | Semantic tests | Release benchmark | Exact path trace |
| --- | --- | --- | --- |
| Line, arc, bounds, transforms, and primitive evaluation | `hypercurve_arc_bezier`, `hypercurve_bbox`, `hypercurve_curve`, `hypercurve_bezier_evaluation` | `arc`, `bezier_evaluation`, `api_surface` | line/line, arc/arc, quadratic evaluation, similarity transform |
| Curve intersections and curve paths | `hypercurve_curve_intersection`, `hypercurve_curve_string`, `hypercurve_self_contacts` | `intersection`, `intersection_sweep`, `curve_path` | line/line and arc/arc intersections |
| Exact straight-skeleton trajectories, event predictors, construction, and native-family dispatch | straight-skeleton unit fixtures plus `hypercurve_dispatch_trace` and the `straight_skeleton` fuzzer | `straight_skeleton` | general-position concave construction |
| Polynomial/rational Bezier algebra, splitting, arrangement, and retained evidence | the `hypercurve_bezier_*` tests and `hypercurve_rational_bezier` | the `bezier_*` benches and `rational_bezier` | quadratic evaluation and region Boolean |
| B-spline, polynomial spline, and NURBS construction/evaluation | `hypercurve_bspline`, `hypercurve_polynomial_spline`, `hypercurve_nurbs`, `hypercurve_nurbs_interpolation` | `bspline`, `rational_bezier`, `api_surface` | global NURBS interpolation |
| Editing, offsets, fitting, and reconstruction | `hypercurve_contour`, `hypercurve_offset`, `hypercurve_bezier_fit_offset`, `hypercurve_reconstruct` | `editing`, `offset`, `reconstruction` | checked curve-string offset |
| Contours, regions, Boolean topology, and batched point queries | `hypercurve_boolean`, `hypercurve_region*`, `hypercurve_curve_region_boolean` | `containment`, `bezier_region` | region Boolean and batched containment |
| Pathological retained-region memory, transforms, intersections, and all Boolean operations | benchmark fixture smoke paths plus the ordinary family/Boolean suites | `pathological_regions`; feature-gated pathological lanes in `comparative` | every curve family and `Real` representation class across calibrated 100 MiB, 500 MiB, and 1 GiB native inputs |
| Finite projection, retained import, and triangulation boundary | `hypercurve_region`, `hypercurve_triangulation` | `api_surface` | not applicable to the finite-only adapter work; exact reconstruction/topology is traced by the rows above |

The `dispatch-trace` feature enables the shared `hyperreal`/`hyperlimit`
exact-computation trace recorder. The `dispatch_trace` benchmark exercises
public line and arc intersections, polynomial Bezier evaluation, curve-string
offsetting, exact similarity transforms, global NURBS interpolation, region
Boolean construction, and batched region containment. Each workload is
isolated in its own recording window and fails if it produces no dispatch or
rational-reducer evidence.

```bash
cargo test --features dispatch-trace --test hypercurve_dispatch_trace
cargo bench --features dispatch-trace --bench dispatch_trace
HYPERCURVE_PATHOLOGICAL_MODE=boolean \
HYPERCURVE_PATHOLOGICAL_CELL_LIMIT=1 \
HYPERCURVE_PATHOLOGICAL_TIERS=100mb \
HYPERCURVE_PATHOLOGICAL_DISPATCH_TRACE=1 \
cargo bench --features dispatch-trace --bench pathological_regions
```

The integration test protects the trace contract itself; the benchmark prints
the per-operation summaries and cross-stack correlation counters used to relate
performance observations to exact predicate, structural-fact, reducer, cache,
refinement, and approximation paths. The pathological opt-in records one
complete mixed-family retained Boolean run in a shared window and prints every
raw dispatch count plus the rational reducer summary.

The complementary `api_surface` benchmark covers public adapter and authoring
families that are not hot paths inside the topology workloads: checked and
unchecked finite measurements, exact similarity transforms, global NURBS
interpolation, retained import records, and feature-gated finite-ring
triangulation. With `dispatch-trace` enabled, every row records an explicit
`hypercurve-benchmark/api-surface/recorded-workload` entry marker and fails on an empty recording,
including finite-only rows that correctly emit no exact-arithmetic events.

```bash
cargo bench --features triangulation,dispatch-trace --bench api_surface
```

The `straight_skeleton` benchmark times vertex trajectories, global contacts
and construction from a concave contour and its curve path. The orthogonal
comb groups `comb_8/contour`, `comb_12/contour` and `comb_20/contour` run
500, 100 and 10 iterations by default. They require certified completion
under `STRICT`. The per-iteration checksum adds event times, nodes and arcs
by count and must be 29, 41 and 77 respectively. A blocker fails the run.
Use `sh scripts/test-straight-skeleton-bench.sh --release` to check all three
and the zero-iteration skip. The [comb tests](tests/straight_skeleton_combs.rs)
check the graph geometry independently.

The straight skeleton fuzzer applies topology-preserving changes in orientation,
scale and translation to
complete convex, split, and non-general-position fixtures, then compares contour and
curve-path dispatch while validating every emitted graph index.

```bash
cargo bench --bench straight_skeleton
ASAN_OPTIONS=detect_leaks=0 cargo +nightly fuzz run straight_skeleton -- -runs=1000
# Isolate one workload and iteration count under a profiler.
HYPERCURVE_STRAIGHT_SKELETON_GROUP=concave/contour \
HYPERCURVE_STRAIGHT_SKELETON_ITERATIONS=1 cargo bench --bench straight_skeleton
```

The retained-overlap arrangement sentinel defaults to 100 repetitions because
each repetition traverses a 64-curve graph through every retained overlap
view. Set `HYPERCURVE_BENCH_ARRANGEMENT_ITERATIONS` for longer statistical
runs without changing the benchmark workload.

## Reference-by-reference findings

| Reference | Applied finding and disposition |
| --- | --- |
| CGAL, *2D Regularized Boolean Set Operations* and *2D Arrangements* | The arrangement model supports the existing split, classify, resolve, and traverse pipeline in `bezier_arrangement`, `boolean`, and the region Boolean modules. Its aggregate-sweep idea motivated the retained adaptive x-interval scheduler for large curve-string pair batches. A full x-monotone arrangement sweep would require a different exact event/status and provenance architecture, rather than a local optimization of the current pipeline. |
| Bentley and Ottmann, intersection enumeration | Retained as an adaptive one-axis event sweep for large curve-string pair batches. It is deliberately a conservative AABB candidate scheduler, not a full Bentley--Ottmann intersection-status implementation: exact line/arc predicates and source ordering remain unchanged. The crossover and dense fallback are measured below. |
| de Casteljau, affine Bézier evaluation | Directly underlies polynomial Bézier evaluation, exact splitting, flattening, metric prefixes, and moment prefixes. Reusing common affine weights throughout subdivision triangles produced the retained optimization measured below; evaluation preserves that expression graph for non-rational parameters. |
| de Berg et al., *Computational Geometry* | Plane-sweep, arrangement, point-location, and robust subdivision principles match the crate's broad-phase filtering and explicit topology stages. The retained conservative x sweep applies the scheduling portion while leaving exact intersection predicates and ownership unchanged. |
| Boehm, knot insertion | `bspline` performs exact homogeneous Boehm insertion and retains the resulting Bézier spans and source provenance. This is already the appropriate local transformation; no lossy span approximation was introduced. |
| de Boor, splines | Local B-spline evaluation and knot-domain rules are reflected in exact evaluation, sided behavior at discontinuous knots, refinement, and extraction. Cached decomposition and native topology already avoid repeatedly rebuilding that work. |
| Farouki and Neff, plane offsets | The curvature/evolute analysis supplies the exact distance-dependent cusp equation. `bezier_offset` retains the analytic parallel, isolates source and offset cusps, materializes line-image and Pythagorean-hodograph offsets exactly, and keeps all other products behind conservative certification. |
| Farouki and Rajan, Bernstein-form algorithms | Bernstein arithmetic, sign variation, subdivision, substitution, and elimination support the rational-Bézier sign tests, monotonicity certificates, resultants, and root isolation. It also reinforces retaining Bernstein/de Casteljau form instead of eagerly converting every operation to expanded power basis. |
| Farin, CAGD | Bézier/B-spline evaluation, subdivision, rational homogeneous form, derivatives, and variation-diminishing bounds are pervasive throughout the curve carriers. The retained shared-weight change preserves these exact affine identities. |
| Foster, Hormann, and Popa, degenerate polygon clipping | The key lesson is to classify and label degenerate intersections explicitly instead of perturbing them. Curve arrangements retain contact multiplicity, tangent/crossing status, overlap ranges, vertex identities, and operation-aware ownership before traversal. |
| Greiner and Hormann, arbitrary polygon clipping | Intersection insertion followed by entry/exit traversal is reflected in split/classify/traverse Boolean structure. Hypercurve extends the carrier and evidence model for curves and exact degeneracies rather than copying a floating-point polygon-only traversal. |
| Hobby, finite-precision segment output | Finite output can create or erase incidences, so certified flattening, SVG import/export, and reconstruction stay explicit boundaries with evidence. Snap rounding is not silently applied inside exact topology. |
| Hormann and Agathos, point in polygon | Boundary classification precedes winding decisions, and contours expose both nonzero and even-odd fill rules. Conservative boxes and internal batch indexes accelerate repeated classification without changing the winding result. |
| Kasa, algebraic circle fitting | The fit is fast but is a multi-sample algebraic approximation with known bias. It was rejected for deterministic streaming reconstruction, where `reconstruct` instead uses the exact three-point circumcircle/Menger witness and records the finite source provenance. |
| Martinez, Rueda, and Feito, polygon Boolean operations | The sweep overlay provides the asymptotic design and explicit event classification used to motivate the retained large-batch x scheduler. The current curved-region events still retain contour/curve candidates and provenance; replacing them with the paper's polygon-only status structure would be a new carrier architecture and would not preserve curved overlap evidence by construction. |
| Menger, metric geometry | Three-point Menger curvature/circumcircle geometry is used by polyline-to-line/arc reconstruction. It gives the deterministic local witness needed by the streaming reconstruction policy. |
| Patrikalakis, Maekawa, and Cho, *Shape Interrogation* | Bernstein/B-spline interrogation, subdivision solvers, intersections, and offset singularities provide the broad model for native curve carriers and certified candidate isolation. Existing exact interval/resultant stages follow that model while returning uncertainty when completeness is not proved. |
| Schneider and Eberly, geometric tools | Primitive distance, intersection, and construction formulas support the line, arc, box, transform, and offset building blocks. Hypercurve evaluates their branch predicates through the exact policy layer instead of treating approximate formulas as topology decisions. |
| Sederberg and Nishita, Bézier clipping | Convex-hull/Bernstein sign exclusion and recursive parameter contraction are used throughout rational-Bézier candidate and root isolation. Exact parameter intervals are retained when a represented scalar cannot yet be recovered; tolerance is not substituted for proof. |
| Shewchuk, adaptive robust predicates | Adaptive evaluation with exact fallback is supplied through `hyperlimit` and used before topology branches. Hypercurve preserves the separation between a fast certificate and the exact result rather than using epsilon signs. |
| Tiller and Hanson, profile offsets | Exact line/arc joins, caps, and primitive profile offsets are implemented in `offset`. Free-form Bézier offset fitting remains staged behind exact hazard analysis because trimming and singular joins need separate certificates. |
| Raph Levien, parallel Béziers and path simplification | Endpoint-tangent cubic fitting with positive arm solving through the exact midpoint is tried before subdivision. It is only a candidate: exact parallel verification controls acceptance, while a deterministic Blend2D lane remains the completion fallback. |
| Blend2D, simplification and offsetting | Exact same-parameter cubic-to-two-quadratic reduction and the quadratic endpoint-normal construction provide deterministic candidates and radial diagnostics. Hypercurve does not treat Blend2D's radial heuristic as a Hausdorff proof; its independent verifier certifies every emitted span. |
| Vatti, generic polygon clipping | Scanbeam clipping demonstrates a general event/ownership formulation that handles holes and complex polygons. Hypercurve's region pipeline keeps those roles explicit, and its retained x scheduler supplies the compatible broad-phase benefit. A second polygon-only scanbeam carrier would duplicate rather than optimize the curved-arrangement representation. |
| Yap, exact geometric computation | The exact-object discipline is the crate-wide rule: structural filters may accelerate a decision, but a topology branch needs certified evidence. Homogeneous carriers, algebraic parameter intervals, retained blockers, and internally retained construction evidence preserve the information needed for replay. |

## Certified Bézier offset completion and baseline

The retained exact parallel evaluates `P + d J(P') / |P'|` without pretending
that a general cubic parallel is another finite polynomial Bézier. Exact Sturm
isolation schedules source singularities and distance-dependent parallel cusps.
Polynomial Pythagorean hodographs are replayed as exact arbitrary-degree
rational Béziers. Regular non-PH spans try a Levien-style cubic, then Blend2D
quadratic construction, and are accepted only by an exact-scalar conservative
same-parameter bound.

`CurvePath2::approximate_parallel_blend2d_certified` exposes those paths as an
explicit approximation adapter. It does not participate in
`CurveRegion2::offset`: region offset topology is owned only by the exact
analytic-parallel/arrangement engine, and unsupported exact carriers remain
explicit blockers rather than being replaced by source chords.

A release run on the same development machine measured:

| Workload | Result |
| --- | ---: |
| Exact cubic parallel point evaluation | 5.98 us/iter |
| Exact offset-cusp isolation | 122.9 us/iter |
| Exact cubic PH rational materialization | 15.7 us/iter |
| Tight certified cubic construction, 3 spans / 32 verifier leaves | 313.2 ms/iter |
| Smooth four-quadratic `CurveRegion2` certified offset | 4.00 ms/iter |
| Same region through the older source-chord fallback | 9.91 ms/iter |

The feature-gated cross-suite lane uses an identical open cubic and a `0.05`
tolerance where applicable. A three-sample, fixed-one-iteration release smoke
run measured 331.0 ms for Hypercurve's certified construction, 1.28 ms for its
weaker chord fallback, and 10.6 us for Curvo's floating heuristic. These are
intentionally labeled by guarantee: the speed difference is not an
interchangeable-correctness comparison. A focused regression also proves a
case where the accepted Levien cubic uses one span instead of Blend2D's initial
two-quadratic reduction.

```bash
cargo bench --bench offset
HYPERCURVE_COMPARE_GROUP=bezier_offset/open_cubic \
  cargo bench --locked -p hypercurve-benchmarks --bench comparative
```

## Retained affine de Casteljau optimization

Every interpolation node at a fixed parameter uses the same pair of affine
weights, `1 - t` and `t`. Previously, each `Point2::lerp` invocation rebuilt the
complement. Polynomial splitting now computes the complement once and passes
both weights through the complete de Casteljau triangle. The generic subdivision
kernels used by prefix length and area moments do the same. Certified flattening
now delegates its midpoint split to the canonical optimized split implementation,
removing a second hand-written triangle.

The following timings are paired runs of the focused release benchmarks on the
same machine. They are wall-clock sentinels, not portable absolute performance
claims.

| Workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| Exact cubic split materialization, 25,000 iterations | 29.248 us/iter | 27.027 us/iter | 7.6% faster |
| Linear-algebraic split promotion, 25,000 iterations | 30.354 us/iter | 27.709 us/iter | 8.7% faster |
| Certified cubic flattening, 10,000 iterations | 98.307 us/iter | 88.890 us/iter | 9.6% faster |
| Cubic prefix length bounds | 7.067 us/iter | 6.481 us/iter | 8.3% faster |

Cubic prefix area moments moved by about 0.9%, below a useful independent
signal because integration dominates that workload. It still uses the same
shared subdivision kernel whose benefit is visible in the length measurement.
The benchmark rows remain in `bezier_split_materialization` and `bezier_region`
as focused regression sentinels.

The change is algebraically identical: the same exact `Real` subtraction is
performed once and its result is reused. It neither introduces a finite scalar
nor changes the order or grouping of coordinate multiplications and additions
within an interpolation node.

## Retained exact-rational polynomial evaluation

Farouki and Rajan's Bernstein arithmetic suggests reducing repeated polynomial
work without moving a topology decision into floating point. A focused A/B test
found two useful schedules when the parameter is structurally an exact rational:
quadratics use exact power-basis Horner evaluation, while cubics compute the four
Bernstein weights once and share them across both coordinates. Non-rational and
symbolic parameters still use the original de Casteljau triangle because its
expression structure is observable to downstream `Real` zero-status reasoning.

The focused release benchmark cycles through `1/4`, `1/2`, and `3/4` for 500,000
evaluations. The table evidence medians of three same-machine runs.

| Workload | de Casteljau baseline | Rational fast path | Change |
| --- | ---: | ---: | ---: |
| Exact-rational quadratic evaluation | 1.309 us/iter | 0.853 us/iter | 34.8% faster |
| Exact-rational cubic evaluation | 2.833 us/iter | 2.113 us/iter | 25.4% faster |

An initially unconditional version was rejected after an irrational
`sqrt(2) / 2` cross-check showed that differently grouped but mathematically
equal expressions were not always proved equal by `Point2`'s zero-status query.
The retained structural guard therefore preserves the prior expression graph for
that entire input class. The regression test compares both optimized rational
evaluation and the guarded irrational path against explicit de Casteljau replay,
including extrapolation outside `[0, 1]`.

## Rejected experiment

The same complement-sharing idea was tested in homogeneous rational de
Casteljau subdivision. A short run suggested a small improvement, but a longer
250,000-iteration A/B sequence measured 35.122 us/iter for the provisional
version, 35.686 us/iter for the baseline, and 35.690 us/iter when the provisional
version was repeated. That spread does not distinguish the implementation from
system noise, so the rational production change was reverted. The rational
quadratic split benchmark remains as a sentinel for a future, independently
measurable optimization.

## Retained adaptive x-interval sweep

Bentley--Ottmann and the polygon-overlay references motivated testing an ordered
broad phase rather than continuing to defer the idea without a crossover
workload. Curve-string pair queries now choose an x-interval event sweep when
the flat product contains at least 4,096 pairs and an 8-by-8 exact-rational
sample is not dense. Certified dyadic enclosures provide conservative event
coordinates; starts precede ends at equal coordinates, so endpoint contact is
never pruned. An event-only counting pass abandons the schedule when more than
half the flat pairs overlap in x. Surviving rows are restored to source-index
order before the existing exact AABB and line/arc predicates run.

The benchmark uses globally overlapping curve-string boxes with remote tails,
so a whole-object AABB rejection cannot manufacture the result. Each retained
number is the median of five release-profile runs; every run preserved the flat
candidate count, skip/test accounting, an empty exact intersection set, and the
same checksum.

| Workload | Flat scan median | Adaptive sweep median | Change |
| --- | ---: | ---: | ---: |
| 64 x 66 segments, direct | 970.400 us | 107.487 us | 88.9% faster |
| 64 x 66 segments, prepared (historical, API retired) | 911.943 us | 72.506 us | 92.0% faster |
| 128 x 130 segments, direct | 3.841 ms | 212.683 us | 94.5% faster |
| 128 x 130 segments, prepared (historical, API retired) | 3.797 ms | 142.745 us | 96.2% faster |
| 512 x 514 segments, direct | 69.282 ms | 1.001 ms | 98.6% faster |
| 512 x 514 segments, prepared (historical, API retired) | 68.029 ms | 632.556 us | 99.1% faster |

The adversarial x-dense/global-overlap sentinel selected the flat scan. Its
64-, 128-, and 512-segment medians stayed within 1.3% of baseline; the largest
movement was a 1.1% slowdown and is below the retention threshold. A 64-by-65
equal-x endpoint-contact regression exercised the active sweep and proved that
the immediate and now-retired retained-query lanes produced the same event and
source indices.

## Retained exact AABB separation short-circuit

`Aabb2::overlaps` formerly certified all four directed axis separations before
combining them. A single strict separation is already a complete exact proof
that two closed boxes are disjoint, so later comparisons were redundant. They
could also turn a proved disjoint result into `Uncertain` if an unrelated later
axis exhausted its ordering budget. The classifier now visits the four
directions in the same order and returns `Decided(false)` on the first certified
separation; only a still-required undecidable comparison returns uncertainty.
Edge and corner contact remain inclusive because equality is not separation.

On the csgrs Reuleaux region-Boolean workload, the paired 30-sample median fell
from 14.266 to 12.523 ms/op (12.22%). The optimized 12.405--12.598 ms/op
interquartile range did not overlap the 14.199--14.441 ms/op control range.
Dispatch tracing showed the mechanism directly: Real comparisons fell from
16,081 to 12,307 (23.5%), comparison refinements from 7,163 to 5,830 (18.6%),
and total dispatch events from 141,208 to 116,040. The all-target/all-feature
gate exercised every integration, benchmark, and example target without a
failure.

## Retained shared-coordinate NURBS solve

Global NURBS interpolation solves the same exact basis matrix for the x and y
control coordinates. The former path constructed one coefficient determinant,
then one replaced-column determinant per control and coordinate. The rational
branch now uses Hypersolve's shared multi-right-hand-side Bareiss elimination:
the matrix is eliminated once, both coordinate columns follow the same
certified row operations, and each coordinate retains its Cramer numerators and
independent exact residual replay. Symbolic chord/centripetal inputs keep the
existing determinant-identity path because their mathematically zero residuals
are not always normalizable by the current scalar package.

Five same-machine 10,000-iteration release runs reduced the uniform quadratic
interpolation median from 19.276 us/iter to 13.098 us/iter (32.1%), with the
same checksum. Dispatch events fell from 11,520,001 to 6,400,001 per 10,000
constructions (44.4%) with no refinement events on either path. The exact test
suite retains determinant and numerator evidence, exercises rational weighted,
nonuniform, and symbolic parameterizations, and property-checks generated cubic
control recovery. An intermediate integration of two independent augmented
solves was rejected at 20.356 us/iter because it repeated the matrix
elimination.

## Retained certified triangulation-conformity fast path

Finite regions with holes delegate exact triangulation to HyperTri. HyperTri formerly
followed every successful earcut with a global exact vertex-on-triangle-edge scan to
repair source boundary vertices that normalization may have skipped. The retained
implementation first certifies the emitted mesh structurally: every authored exterior
or hole edge must occur exactly once and every other triangle edge exactly twice. Only
a certified mesh skips the scan; any missing authored edge runs the unchanged exact
geometric repair. A collinear-boundary regression proves both certificate rejection
and repaired conformance.

For `finite_ring_triangulation`, five same-source release control runs had a
62.656 us/iter median; five retained runs had a 32.671 us/iter median (47.9% faster),
with the same eight-triangle checksum. Per 10,000 calls, trace events fell from
8,460,001 to 7,260,001 (14.2%) and exact predicates from 5,460,000 to 4,260,000
(22.0%); neither path refined. Hypercurve's six triangulation integration tests,
strict all-target/all-feature Clippy, and warning-denied rustdoc passed after the
dependency change.

The retained dependency then adds an exact rectangular-annulus dispatch for the common
four-corner material plus one four-corner hole case. It structurally identifies both
axis-aligned rectangles, proves strict containment through exact scalar ordering,
constructs eight consistently wound triangles, and requires the authored boundary
certificate before returning. Rotated starts and reversed winding are supported;
nonrectangular, touching, multi-hole, or collinear-authored inputs use general earcut
and its exact conformity repair.

Five additional release runs reduced the median from 32.671 to 6.254 us/iter (80.9%),
or 90.0% from the original 62.656 us/iter control, at the same checksum. The retained
one-call trace has 136 events and 52 predicates, down from 726 and 426 respectively;
scalar comparisons fell from 141 to 8 and orientations from 87 to 8, with no
refinements. Hypertri's full unit/adversarial/differential/property and all-target gate
plus Hypercurve's public triangulation integration tests remain green.

## Retained finite-ring boundary deduplication

`Contour2::import_finite_ring` previously promoted every source point before
using exact `Point2`/`LineSeg2` construction to count cyclic duplicate edges,
then exact-compared adjacent points again while filtering those duplicates.
Finite input equality is already authoritative at this explicit adapter
boundary: equality of finite binary64 coordinates is identical to equality of
their promoted exact dyadics, including signed zero. The importer now validates
all coordinates for finiteness, counts and filters source duplicates in one
finite pass, and promotes each retained point once. Because finite dyadic
promotion preserves that equality proof, and the cyclic native segments share
cloned endpoints, the adapter now constructs the already-proven nonzero,
connected, closed exact ring directly instead of repeating two exact squared-
distance validation passes.

The direct 384-point retained-import sentinel fell from the original 751.199
to 127.175 us/iter over 10,000 iterations (83.1%), or 76.2% from the preceding
533.464 us/iter retained version, with the same 384 emitted segments and
retained-record accounting. CSGRS's involute-gear constructor, which crosses
this boundary with its finite analytic tessellation, fell from 0.637 to 0.173
ms/op across matched 30-sample runs (72.8%); cycloidal gear fell from 0.391 to
0.118 ms/op (69.8%). Their one-call traces fell from 24,619 to 943 and from
12,839 to 799 dispatch events respectively, with zero approximations,
refinements, fallbacks, or unknown facts. Signed-zero, adjacent/closing duplicate,
all-duplicate, and nonfinite regressions protect the adapter semantics; an
exact unified-region comparison proves retained point order and coordinates.
The dedicated retained-import target completed 1,000
AddressSanitizer-instrumented executions (651 coverage points and 1,686 feature
edges). Its isolated 64-point dispatch sentinel records 128 events and zero
approximations, refinements, or unknown facts.

## Retained Boolean query work

The evidence-bearing direct region Boolean path already collected one exact
boundary-intersection set, but its contact checks recomputed that set and its
fragment classifier rebuilt both operands' contour and region boxes for every
representative point. The retained path now consumes the original intersection
set throughout contact and overlap decisions, constructs transient prepared
views once for fragment classification, and reuses their conservative segment,
contour, and region boxes. These remain filters only: a box can discard only a
certified miss, while every surviving candidate reaches the same exact boundary
and winding predicates.

Prepared winding classification now also uses each retained segment box's
maximum x. Winding casts a ray toward positive x, so a segment whose certified
maximum is strictly left of the query cannot contribute. Equality remains on
the exact path, preserving boundary behavior, and an undecidable comparison
retains the candidate.

The comparative 64-vertex star intersection fell from 37.065 ms/iter to
18.742 ms/iter (49.4% faster), with the same 100-segment checksum. Rectangle
union fell from 163.476 us/iter to 139.375 us/iter (14.7% faster), with the same
eight-segment checksum. These are end-to-end medians from the release
comparative runner; the final run used 15 samples with a 50 ms calibration
target. A one-iteration Callgrind sweep of all comparative lanes fell from
1,413,942,582 to 725,893,515 instructions (48.7%). The exact implementation
still trails finite-only competitors in these lanes, so these numbers are a
checkpoint rather than a parity claim.

The dedicated `region_boolean` fuzz target compares direct and prepared results
for all four Boolean operations and point classification over generated exact
rectangles. It completed 1,000 AddressSanitizer-instrumented executions with
4,829 coverage points and 10,609 feature edges. The full nightly fuzz build also
now handles reversed algebraic-endpoint split fragments instead of failing its
exhaustiveness check.

The next profile showed that graph traversal repeatedly revalidated the same
directed-fragment geometry while transferring an already-validated private
carrier through chain and loop stages. Public chain, chain-set, loop, and
loop-set constructors still perform their complete ownership, nonzero,
connectivity, and closure checks. Internal transitions now preserve the proof
established by fragment emission and adjacency traversal instead of replaying
it at every carrier boundary. The star intersection fell again from 18.742 to
16.925 ms/iter (9.7%), and the complete comparative Callgrind sweep fell from
725,893,515 to 631,370,861 instructions (13.0%). Cumulatively, the star lane is
54.3% faster and the sweep executes 55.3% fewer instructions than the original
checkpoint.

Split materialization then accounted for almost a quarter of the remaining
Boolean work. Every adjacent marker pair proved its endpoints distinct with an
exact squared-distance expression, and retained line fragments repeated the
same proof in their support-range constructor. Line segments now retain whether
their construction certified distinct endpoints. After split-marker incidence
and strict parameter order are established, affine injectivity carries that
fact to each line fragment; arcs keep the geometric check because a full-circle
sweep may revisit its start point. The private support-range constructor also
accepts the immediately preceding endpoint proof instead of recomputing it.

Prepared contour point classification now uses its retained line/arc predicate
handles for both boundary membership and winding orientation. The canonical
boundary-first order, half-open winding convention, fill rule, and uncertainty
behavior remain unchanged; only fixed-endpoint predicate preparation is reused.
Together these changes reduced the star intersection from 16.925 to 13.453
ms/iter (20.5%) and rectangle union from 135.149 to 127.385 us/iter (5.7%) in
the same 15-sample, 50 ms comparative configuration. The complete one-iteration
Callgrind sweep fell from 631,370,861 to 517,904,109 instructions (18.0%). From
the original checkpoint, the star lane is now 63.7% faster and the sweep uses
63.4% fewer instructions, with unchanged output checksums.

The next winding profile showed 3,306 exact line-orientation calls despite the
retained segment boxes. Once a line is certified to straddle the query y, a box
whose minimum x is strictly greater than the query x proves that the positive
horizontal ray crosses the line. The crossing direction already determines the
winding delta, so both prepared and ordinary cached-box classifiers now avoid
orientation in that case. Equality and uncertain x order still execute the
exact orientation predicate. This reduced prepared winding orientations to
1,098 in the comparative sweep, the star intersection to 11.292 ms/iter (16.1%
below the preceding checkpoint), and the full sweep from 517,904,109 to
427,921,184 instructions (17.4%). Cumulatively, the star lane and instruction
sweep are both about 69.5% below the original checkpoint.

Boundary emission then spent 46.2 million instructions re-proving that every
selected directed fragment had nonzero geometry. Public fragment emission still
performs that proof because callers can supply their own `ContourFragmentSet`.
The private region Boolean pipelines now preserve the stronger provenance from
`ContourFragmentSet::from_split_markers`: strict adjacent marker order on an
injective source segment certifies nonzero output, and reversal preserves endpoint
inequality. Ownership uniqueness and unresolved-boundary validation still run at
the emission boundary. This reduced star intersection from 11.292 to 10.237
ms/iter (9.3%) and the comparative sweep from 427,921,184 to 383,736,469
instructions (10.3%).

The sealed `BooleanBoundaryLoop` carrier similarly already guarantees nonzero,
connected, closed geometry: its public constructor proves those invariants, and
its private extraction constructor receives an exactly assembled closed chain.
Contour transfer now constructs the closed carrier directly instead of asking
`CurveString2` and `Contour2` to replay the same endpoint proofs. Public loop and
loop-set constructors retain their full validation. Star intersection fell again
to 9.220 ms/iter (9.9%), rectangle union measured 121.996 us/iter, and the full
sweep fell to 336,036,245 instructions (12.4%). From the original checkpoint,
the star lane is 75.1% faster and the instruction sweep is 76.2% smaller, with
unchanged output checksums. A direct midpoint/lazy fallback experiment was
rejected after increasing the sweep by 7.8 million instructions.

The exact Boolean differential fuzz target completed another 1,000
AddressSanitizer-instrumented runs after these carrier changes, reaching 4,969
coverage points and 13,625 feature edges without a failure.

The dominant remaining fragment-classification scan still asked every prepared
contour to prove boundary exclusion before computing winding. For an internally
produced split set, successful marker construction has already rejected unresolved
segment relations. When the complete retained intersection set contains no overlap,
every opposite-boundary contact is therefore a marker endpoint, so a strict
one-half/one-third/two-thirds fragment sample cannot lie on that boundary. The direct
and prepared Boolean pipelines now preserve this proof and use winding-only prepared
classification in that case. Any overlap or unresolved event keeps the canonical
boundary-first classifier, as do all public point-classification APIs.

This reduced prepared line classifications from 1,098 to 549 in the comparative
sweep. Star64 intersection fell from 9.220 to 7.822 ms/iter (15.2%), while rectangle
union remained in its recent noisy range at 126.046 us/iter. The full Callgrind sweep
fell from 336,036,245 to 280,749,710 instructions (16.5%). Cumulatively from the
original checkpoint, star64 is 78.9% faster and the sweep executes 80.1% fewer
instructions, with unchanged output checksums. The post-change exact Boolean
differential target now checks decided output membership against the Boolean truth
table in addition to comparing direct and prepared paths. It completed 1,000
AddressSanitizer-instrumented runs at 5,067 coverage points and 14,297 feature edges
without a failure.

Boundary-contour role assignment then accounted for almost the entire next
output-materialization hotspot. After pairwise exact contour intersection has
accepted every contour pair, the start point already stored on each candidate
contour is a valid nesting sample against every other boundary. Nevertheless,
the implementation eagerly constructed three exact interpolants on every
segment before trying that start point. Nesting now evaluates those interior
samples lazily: the existing endpoint is classified first, while the unchanged
one-half/one-third/two-thirds sequence remains available if an exact
point-containment predicate is undecided. Intersection validation, containment
classification, uncertainty propagation, and public role evidence are unchanged.

In the same 15-sample, 50 ms comparative configuration, star64 intersection
fell from 7.822 to 6.379 ms/iter (18.4%) and rectangle union measured 105.207
us/iter, with unchanged checksums. The complete one-iteration Callgrind sweep
fell from 280,749,710 to 227,341,565 instructions (19.0%), removing the prior
53.4-million-instruction eager interpolation cost rather than replacing it with
an approximate sample. From the original checkpoint, star64 is now 82.8% faster
and the instruction sweep is 83.9% smaller. The exact Boolean differential fuzz
target completed 1,000 AddressSanitizer-instrumented runs at 5,054 coverage
points and 14,451 feature edges without a failure.

Structural evidence construction and prepared predicates then recomputed the same
`LineSeg2Facts` across immutable line carriers. Those facts depend only on the
endpoint coordinate set and the structural zero status of `(dx, dy)`, so lines
now retain them lazily. Clones carry an already-computed cell, reversal preserves
it because coordinate-set and zero-mask facts are direction invariant, and any
operation that changes endpoint geometry starts with an empty cell. The public
facts API and its conservative scheduling semantics are unchanged.

This reduced line-fact computations in the comparative sweep from 5,790 to 730
(87.4%). Star64 intersection fell from 6.379 to 5.309 ms/iter (16.8%), and
rectangle union fell from 105.207 to 62.840 us/iter (40.3%), with unchanged
checksums. The complete one-iteration Callgrind sweep fell from 227,341,565 to
185,994,304 instructions (18.2%). From the original checkpoint, star64 is now
85.7% faster and the sweep executes 86.8% fewer instructions. An alternative
heap-shared cache representation was rejected because it increased the full
sweep and added about 0.8 million instructions to the offset lane. The exact
Boolean differential fuzz target completed 1,000 AddressSanitizer-instrumented
runs at 5,071 coverage points and 14,417 feature edges without a failure.

Prepared winding classification then retained two exact candidate schedules
instead of re-proving every axis test for every fragment sample. All prepared
contours with decidable exact boxes retain segment order by maximum x, allowing
queries to skip the prefix strictly left of the sample. All-line contours with
at least eight segments additionally retain exact ranks by minimum y and maximum
y, plus each segment's vertical direction, so the half-open crossing condition
`min_y <= y < max_y` is intersected with the x candidates using integer ranks.
Mixed contours, smaller line contours, `EdgePreview` data, and any undecidable
ordering or query comparison keep the prior conservative scan. Boundary-first
public classification and exact orientation tests are unchanged. Boolean
fragment classification also constructs its unchanged one-half, one-third, and
two-thirds fractions once per selection rather than once per fragment.

In the same 15-sample comparative configuration, star64 intersection fell from
5.309 to 4.621 ms/iter (13.0%), while rectangle union measured 62.692 us/iter
and remained within baseline noise. The complete one-iteration Callgrind sweep
fell from 185,995,006 to 161,994,281 instructions (12.9%). From the original
checkpoint, star64 is now 87.5% faster and the sweep executes 88.5% fewer
instructions. Specialized midpoint and affine-step interpolation experiments
were rejected after increasing either the instruction sweep or multiple wall-time
lanes. A half-open vertex-level differential regression now covers the retained
line index, and the exact Boolean differential fuzz target completed 1,000
AddressSanitizer-instrumented runs at 5,113 coverage points and 14,772 feature
edges without a failure.

Nonparallel line intersection then spent four shared-endpoint comparisons plus
four endpoint-incidence predicates before solving parameters even when every
endpoint coordinate was exact rational. For that structural class, the exact
rational parameters already decide finite-range membership and endpoint status,
so the kernel now solves first and reuses a source endpoint whenever either
parameter is zero or one. Symbolic and mixed
lines retain the endpoint-first path because their source incidence can remain
decidable when a derived parameter is not; a dedicated symbolic shared-endpoint
regression preserves that distinction. Ordinary lines also reuse the already
certified support determinant as their fragment determinant, borrow their
ordinary deltas instead of cloning support deltas, and construct the support
origin delta only in the parallel branch. Cross and dot kernels now use
`Real::diff_of_products` and `Real::dot2_refs`, preserving the same exact
polynomials while delaying rational normalization.

Star64 intersection fell from 4.621 to 4.233 ms/iter (8.4%) and rectangle union
from 62.692 to 59.657 us/iter (4.8%) in the final 15-sample comparative run, with
unchanged checksums and effectively unchanged offset/NURBS lanes. The complete
one-iteration Callgrind sweep fell from 161,994,281 to 148,433,531 instructions
(8.4%). From the original checkpoint, star64 is now 88.6% faster and the sweep
executes 89.5% fewer instructions. A whole-polynomial point-interpolation route
was rejected after increasing the sweep to 162,499,975 instructions and
regressing offset/NURBS timing. The exact Boolean differential fuzz target
completed 1,000 AddressSanitizer-instrumented runs at 5,156 coverage points and
14,798 feature edges without a failure.

Fragment classification still constructed at least one new exact interior point
for every emitted split fragment, even when an existing source vertex had already
been proved off the opposite boundary. Region event collection now retains a
point-contact endpoint index keyed by contour and source segment. Endpoint queries
check both incident segments around the closed contour, so event normalization at
a shared vertex cannot make the other segment appear contact-free. A fragment may
classify an existing start or end point only when the complete event set contains
no overlap or unresolved event and that endpoint has no retained contact. Unknown
parameter comparisons disable the shortcut, strict-interior split parameters remain
contacts, and an uncertain endpoint classification falls through to the unchanged
one-half/one-third/two-thirds sequence. Public and custom fragment classifiers keep
their canonical sampling path.

In the final 15-sample comparative run, star64 intersection fell from 4.233 to
2.858 ms/iter (32.5%) and rectangle union fell from 59.657 to 49.612 us/iter
(16.8%), with unchanged checksums. The complete one-iteration Callgrind sweep fell
from 148,433,531 to 95,828,985 instructions (35.4%). From the original checkpoint,
star64 is now 92.3% faster and the sweep executes 93.2% fewer instructions. Direct
prepared exact-rational orientation and retained-range `point_at` experiments were
rejected after increasing the sweep to 149,737,564 and 187,988,683 instructions,
respectively. A closed-contour adjacency regression covers contact ownership by
either incident segment. The exact Boolean differential fuzz target completed
1,000 AddressSanitizer-instrumented runs at 5,229 coverage points and 15,007 feature
edges without a failure.

The remaining fragment-classification cost was proportional to the number of
fragments even when the normalized event set already proved a repeated sequence
of transverse line crossings. A new retained crossing-winding index records the
exact integer winding change at each strict proper crossing from the sign of the
two oriented line directions. The Boolean classifier computes one seed winding
per source contour, then visits its fragments once and applies those retained
transitions. This tracks the full integer winding rather than toggling an inside
bit, so both non-zero and even-odd fill rules remain valid even when a contour is
self-intersecting.

The path is intentionally narrow. It requires one material contour and no holes
on each side, at least one retained point event, line primitives on both sides,
strict-interior `Crossing` events, unique and comparable source parameters, zero
net winding change around both closed contours, and a one-to-one match between
events and materialized split boundaries. Endpoint contacts, tangencies, arcs,
overlaps, duplicate parameters, uncertain predicates, and any
proof mismatch retain the per-fragment classifier. A differential regression
compares the new selection and evidence with the canonical classifier and confirms
that a qualifying two-contour case issues only two seed winding queries.

In the latest 15-sample comparative run, star64 intersection fell from 2.858 to
2.428 ms/iter (15.0%). Rectangle union stayed on the existing small-event path
and measured 53.079 us/iter with a 50.727 us minimum; offset and NURBS lanes were
effectively unchanged. The complete one-iteration Callgrind sweep fell from
95,828,985 to 80,471,959 instructions (16.0%), with unchanged checksums. From the
original checkpoint, star64 is now 93.5% faster and the sweep executes 94.3% fewer
instructions. The exact Boolean differential fuzz target completed 1,000
AddressSanitizer-instrumented runs at 5,253 coverage points and 15,082 feature
edges without a failure.

Exact line-intersection witnesses then used the general point interpolation path,
which cloned the source parameter and normalized two independent multiply-add
expressions per coordinate. The nonparallel line kernel now constructs the same
`(1 - t) * start + t * end` polynomial with the fused exact two-product sum. This
is deliberately local to line intersection: applying the representation change to
all point interpolation increased the offset lane's Callgrind subtree from 742,275
to 756,286 instructions, while the specialized kernel improved the complete sweep.

The retained crossing-winding path also eagerly built two prepared region views
before proving that it needed only two seed winding numbers. It now scans each
already-certified all-line source contour directly for those seeds and constructs
prepared predicates only on fallback. Because that changes the crossover economics,
every nonempty event set may attempt the conservative retained-crossing proof; any
ineligible event still falls through unchanged. Finally, fragment evidence recover
the primitive family directly from the `Segment2` variant instead of recomputing
full structural facts for each source and materialized fragment. Splitting preserves
the primitive family, so kind counts and provenance evidence remain identical.

In the final 15-sample comparative run, star64 intersection fell from 2.428 to
1.734 ms/iter (28.6%) and rectangle union from 53.079 to 35.740 us/iter (32.7%).
Offset measured 20.194 us/iter and NURBS evaluation 1.167 us/iter, with unchanged
checksums. The complete stripped one-iteration Callgrind sweep fell from 80,471,959
to 61,253,225 instructions (23.9%). From the original checkpoint, star64 is now
95.3% faster and the sweep executes 95.7% fewer instructions. The full all-feature
and no-default-feature test matrices, warnings-as-errors Clippy and rustdoc gates,
and the exact Boolean differential fuzz target all passed; the latter completed
1,000 AddressSanitizer-instrumented runs at 5,587 coverage points and 15,636 feature
edges without a failure.

Exact AABB construction then remained the largest Hypercurve-owned source of
coordinate cloning. A connected all-line curve string previously boxed both ends
of every edge and repeatedly unioned shared vertices; closed contours also revisited
their final endpoint even though it is the first vertex. Line strings now visit each
authored vertex once, and line contours visit each segment start once. Mixed and arc
carriers retain the existing certified sweep-extrema construction. Region event
collection also retains each contour box and lazily retains each segment-box set once
across all material/hole role combinations instead of rebuilding the same immutable
broad-phase evidence for each tested contour pair. Contours rejected by their outer
boxes never pay for segment boxes.

For contour pairs with at least 256 Cartesian segment pairs, event collection now
orders decided second-operand boxes by exact minimum x. Each first-operand scan stops
only after a certified strict x separation; earlier candidates are rejected only by
the same exact x/y interval comparisons as the flat filter. Missing or uncertain
boxes remain candidates, an unprovable retained ordering falls back to the flat scan,
edge contact remains inclusive, and candidate pairs are restored to source segment
scan order before exact intersection. A differential unit regression compares the
retained candidates with the original flat AABB filter and includes an unknown box.
`Segment2::kind` also exposes the authoritative enum family directly so event and
fragment evidence no longer request unrelated structural facts merely to name a
primitive.

In the final 15-sample comparative run, star64 intersection fell from 1.734 to
1.565 ms/iter (9.7%) and rectangle union from 35.740 to 30.344 us/iter (15.1%),
with unchanged checksums. Offset measured 20.854 us/iter and NURBS evaluation
1.139 us/iter. The complete stripped one-iteration Callgrind sweep fell from
61,253,225 to 55,566,500 instructions (9.3%). From the original checkpoint,
star64 is now 95.8% faster and the sweep executes 96.1% fewer instructions. The
full all-feature and no-default-feature test matrices, warnings-as-errors Clippy
and rustdoc gates, and the exact Boolean differential fuzz target all passed; the
latter completed 1,000 AddressSanitizer-instrumented runs at 5,615 coverage points
and 15,661 feature edges without a failure.

The retained x sweep originally collected every surviving segment pair in one
global vector before restoring source order. It now visits one first-operand
segment at a time, restores only that segment's second-operand order, and then
reuses the buffer. Exact AABB rejection, uncertain-box retention, event order,
and the flat-scan fallback are unchanged, while temporary candidate storage is
bounded by the second contour's segment count instead of the total surviving
pair count.

The evidence-bearing region Boolean path also kept borrowed intermediate geometry
alive through final materialization, cloned closed chains into loops, cloned
loops into contours, and cloned every completed stage evidence into the aggregate
evidence. Successful stages now consume chains and loops and move their evidence;
the public evidence remains identical without the redundant exact carriers.
Against the preceding checkpoint, the stripped one-iteration comparative
Callgrind sweep fell from 55,566,500 to 53,745,141 instructions (3.28%). The
one-cell all-operation pathological comparison fell from 165,920,306 to
159,422,324 instructions (3.92%). In the matching 15-sample, 50 ms run,
star64 intersection measured 1.431 ms/iter, rectangle union 24.758 us/iter,
offset 20.081 us/iter, and NURBS evaluation 1.113 us/iter, with unchanged
checksums.

The new native pathological fixture calibrates each all-family shard at roughly
1.5 MiB. Its 100 MiB construction tier selected 67 shards and observed a
102.8 MiB resident-set increase in about 135 ms; an exact deep-copy rotation of
the built tier took 20.5 ms. The curved Boolean lane prepared all 67 pairs and
retained 9,288 candidate carrier pairs, then reported 268 exact predicate
blockers rather than approximating them. The common finite projection decided
all 268 operation/cell combinations in about 277 ms. These lanes are diagnostic
capacity tests, not claims that unlike numeric and topology models have equal
semantics.

Ordinary Boolean and boundary-role APIs then still constructed the complete
audit trail used by their `*_with_evidence` counterparts and immediately dropped
it. Fragment emission and chain assembly now share one topology core with
separate lean and evidence-retaining materialization. The ordinary consuming
path moves chains into loops and loops into contours without allocating
per-fragment provenance, and ordinary boundary nesting assigns material/hole
roles without retaining per-contour sample copies. Evidence-bearing methods keep
the existing evidence and blockers unchanged. The Boolean fuzz target now
differentially compares ordinary, evidence-bearing, and prepared results for all
four operations.

Exact scalar ordering also returns directly from two exposed rational carriers
instead of routing them through general symbolic predicate refinement. The
curve-string x scheduler likewise reuses exact rational endpoints when present,
falling back to certified outward dyadic intervals for other representations.
Sparse schedules are capped at 1,048,576 materialized pairs; larger or dense
cases retain the authoritative flat scan rather than risking quadratic schedule
storage. In paired local runs, the rational endpoint path reduced the 64-, 128-,
and 512-segment prepared sparse intersection lanes by approximately 7.7%, 5.8%,
and 3.3%, respectively.

Against the preceding checkpoint, the stripped comparative Callgrind sweep fell
from 53,745,141 to 48,341,067 instructions (10.05%), while the one-cell
all-operation pathological comparison fell from 159,422,324 to 142,864,302
instructions (10.39%). In the matching 15-sample run, star64 intersection fell
from 1.431 to 1.170 ms/iter (18.2%) and rectangle union from 24.758 to
17.717 us/iter (28.4%); offset and NURBS lanes remained within run-to-run noise.
The 67-cell, 100 MiB finite exact Boolean tier fell from about 277 to 181 ms
(34.6%) with all 268 operation/cell results still decided. The updated
AddressSanitizer fuzz target completed 1,000 runs at 5,693 coverage points and
15,929 feature edges without a failure.

Large sparse contour pairs still rescanned the complete minimum-x prefix for
every first-operand segment. Expired intervals therefore accumulated into a
quadratic exact-comparison workload even when each segment overlapped only a
constant number of neighbors. Pairs with at least 16,384 Cartesian segment
pairs now use a balanced interval index when an eight-by-eight exact sample has
at most one-eighth x overlap. Each node stores only the source position whose
box has the greatest certified maximum x in that subtree. Queries prune a
subtree only when its exact minimum or retained maximum proves separation;
unknown boxes remain candidates, unorderable maxima retain the previous scan,
and candidate indices are restored to source order before intersection.

A diagonal-ribbon benchmark keeps whole-contour boxes overlapping while local
segment boxes stay disjoint. Against the prior ordered-prefix scan, the 64-,
128-, and 512-rung lanes (130, 258, and 1,026 closed-contour segments) improved
by approximately 35%, 59%, and 87%, respectively. Temporary index and candidate
storage remain linear in the second contour rather than in the Cartesian pair
count. Prepared contours with at least 128 retained segment boxes cache the
same index for repeated queries.
The ordinary star64 comparative lane remains below the indexed crossover and
its complete Callgrind sweep stayed effectively flat (48,341,067 versus
48,384,838 instructions).

Ordinary region splitting still called the evidence-bearing builder and cloned
every exact source endpoint, parameter range, and output fragment into
provenance that only `*_with_evidence` callers observe. Splitting now shares one
four-role contour traversal with optional evidence retention. Lean callers keep
only the fragment inventory; evidence-bearing calls retain the same successful
and partial-blocker evidence. The ordinary Boolean pipeline also consumes its
completed selection when no shared boundary needs resolution instead of
cloning it out of a evidence wrapper.

The same profile found two repeated exact-proof walks. `ContourSplitMarkers`
already guarantees endpoint coverage, strict parameter order, unique inserted
events, and source incidence, so fragment materialization now trusts that
private invariant instead of re-comparing every adjacent parameter and point.
The proper-line crossing proof likewise certifies and applies each transition
in one traversal. Its deliberately narrow two-contour index now uses two
segment-indexed vectors instead of a general `BTreeMap`; missing, duplicate,
non-identical, or non-closing transitions still reject the proof and fall back
to canonical per-fragment classification.

Against the preceding checkpoint, the stripped one-iteration comparative
Callgrind sweep fell from 48,384,819 to 45,721,981 instructions (5.50%). The
corresponding allocator-path instruction cost fell from 2,177,445 to 1,863,759
(14.4%), and `Real` clone instructions from 958,985 to 829,529 (13.5%). In the
final 15-sample wall-time run, rectangle union measured 16.127 us/iter versus
18.014 us/iter (10.5% lower), and star64 intersection measured 1.132 ms/iter
versus 1.235 ms/iter (8.4% lower). Offset and NURBS evaluation remained within
run-to-run noise, and all comparative checksums were unchanged. The
`HYPERCURVE_COMPARE_GROUP` filter now isolates named lanes without changing the
default complete peer sweep. The AddressSanitizer differential Boolean fuzzer
completed 1,000 runs at 5,646 coverage points and 15,821 feature edges without
a failure.

The retained minimum-x order previously ran an exact comparison throughout its
sort and repeated all four exact interval comparisons while scanning every
prefix candidate. It now sorts one finite `f64` preview per source box, then
certifies every adjacent ordering exactly. A rounded collision or misordering
retries an allocation-free exact unstable sort; an order that still cannot be
certified retains the flat scan. The preview therefore schedules work but never
decides topology. A regression places two exact rationals below one binary64 ulp
in reverse source order and proves that exact certification recovers their true
order.

Dense certified contour pairs with at least 4,096 Cartesian pairs also retain
exact ranks for second-operand maximum x, minimum y, and maximum y. Four exact
binary-search cuts per first segment replace the repeated interval predicates
inside the minimum-x prefix. Equal interval boundaries remain candidates,
unknown boxes bypass the ranks, any uncertain sort or partition falls back to
the previous scan, and source pair order is restored before intersection. The
schedule stores four `u32` cuts per first segment and three `u32` ranks per
second segment (16 and 12 bytes respectively); each coordinate sort reuses only
16 transient bytes per second segment. A dense differential regression includes
x/y edge contacts and an unknown box and matches the authoritative flat filter.

Against the preceding checkpoint, the isolated debug-info Callgrind star64 run
fell from 43,543,161 to 42,351,387 instructions (2.74%), while exact
`compare_reals` calls fell from 30,165 to 18,264 (39.5%). In the paired
11-sample, 500-iteration release run, star64 intersection fell from 1.074 to
1.049 ms/iter (2.32%), with unchanged checksums. The all-feature and
no-default-feature test matrices, warnings-as-errors Clippy and rustdoc gates,
and both candidate-schedule differential regressions passed. The
AddressSanitizer differential Boolean fuzzer completed 1,000 runs at 5,647
coverage points and 15,809 feature edges without a failure; LeakSanitizer alone
was disabled because the sandbox executes under ptrace.

The exact-rational line kernel now classifies each parametric quotient against
the closed unit interval from its borrowed numerator and signed denominator.
An exact miss returns before constructing either quotient, and retained
interior/endpoint evidence avoids repeating the same comparisons after a hit.
Symbolic and mixed carriers keep the existing quotient, ordering, and
uncertainty path. Intersection points reuse the already-computed line delta in
the affine evaluation, and a direct borrowed-carrier check replaces the full
four-coordinate structural-fact cache when selecting this rational fast path.

The dense candidate schedule also passes its certified AABB-overlap proof into
the private segment-pair kernel. Decided ranked candidates therefore avoid two
redundant endpoint-box tests; candidates involving an unknown box still use the
complete public intersection path. Finally, module-private event collectors now
construct their result directly after normalizing every appended relation,
while the public constructor continues to validate arbitrary event vectors.

Against the preceding checkpoint, the isolated debug-info Callgrind star64 run
fell from 42,351,387 to 28,656,205 instructions (32.34%). Exact
`compare_reals` calls fell from 18,264 to 10,527 (42.36%), allocator calls from
27,290 to 22,742 (16.67%), and deallocator calls from 28,101 to 23,079
(17.87%). The exact divisions in the line-pair profile fell from 1,074 to 276.
In paired release measurements, the 11-sample star64 median fell from 1.049 to
0.700 ms/iter (33.31%), and rectangle union fell from 16.127 to 14.563
us/iter (9.70%), with unchanged checksums. The all-feature and
no-default-feature test matrices, format, warnings-as-errors Clippy and rustdoc
gates, and candidate-proof differential regression passed. The
AddressSanitizer differential Boolean fuzzer completed 1,000 runs at 5,732
coverage points and 16,121 feature edges without a failure; LeakSanitizer alone
was disabled under ptrace.

Dense decided line candidates now reuse the ranked AABB crossover to run a
bounded exact-sign orientation filter before arbitrary-precision intersection
algebra. Exact dyadic coordinates use retained certified `f64` determinant
signs; inconclusive rational coordinates retry a checked homogeneous `i128`
filter. A strict same-side proof rejects the finite segment pair, two opposite-
side proofs certify a proper crossing, and every zero, overflow, symbolic, or
otherwise inconclusive case falls through to the existing exact kernel. The
filter is disabled for edge-preview policy and for small/public line pairs, so
it neither changes tolerance semantics nor taxes the measured rectangle path.

On star64, all 537 dense candidates were decided by the bounded filter: 399
strictly separated pairs returned without an exact determinant and 138 proper
crossings carried their nonzero/interior proof into parameter construction.
Exact line-pair determinant materializations fell from 1,272 to 414 (67.45%).
Against the preceding checkpoint, the isolated debug-info Callgrind run fell
from 28,656,205 to 25,735,959 instructions (10.19%), allocator calls from
22,742 to 16,941 (25.51%), and deallocator calls from 23,079 to 17,278
(25.14%). A paired 15-sample, 1,000-iteration release run fell from 0.707 to
0.615 ms/iter (13.05%); the rectangle Callgrind lane also fell slightly from
1,275,560 to 1,271,514 instructions, and all checksums were unchanged. Both
feature-mode test matrices, format, warnings-as-errors Clippy and rustdoc, and
the certified/fallback differential regressions passed. The AddressSanitizer
Boolean differential fuzzer completed 1,000 runs at 5,743 coverage points and
16,123 feature edges without a failure; LeakSanitizer alone remained disabled
under ptrace.

Exact contour-multiset identity now uses pointer identity first and cached exact
signed-area magnitude second. Unequal cached rational magnitudes or denominators
prove that two contours cannot have the same boundary, while equal areas and
oppositely oriented boundaries still fall through to the complete cyclic exact
boundary comparison. Split line fragments also share one retained source-support
allocation per source segment instead of independently rebuilding an equivalent
support for every child. On star64 this prepared 234 supports for 510 fragments,
eliminating 276 allocations while preserving each composed source range.

Against the preceding checkpoint, the isolated debug-info Callgrind star64 run
fell from 25,735,959 to 25,085,971 instructions (2.53%), allocator calls from
16,941 to 16,101 (4.96%), and deallocator calls from 17,278 to 16,438 (4.86%).
The rectangle control lane fell from 1,271,514 to 1,255,584 instructions (1.25%).
Interleaved 11-sample, 1,000-iteration release runs remained centered near 0.60
ms/iter amid scheduler noise, with unchanged checksums. Both feature-mode test
matrices, format, warnings-as-errors Clippy and rustdoc, and focused cached-area
and shared-support regressions passed. The AddressSanitizer Boolean differential
fuzzer completed 1,000 runs at 5,771 coverage points and 16,223 feature edges
without a failure; LeakSanitizer alone remained disabled under ptrace.

All-line contour area now accumulates the doubled shoelace sum with the existing
exact multiply/subtract kernel and performs the common division by two once
after the complete edge walk. Mixed line/arc contours retain their existing
per-segment contribution path. A 1,024-edge subdivided exact rectangle
regression matches its 65,536-unit closed-form area.

On star64 this removes 126 exact divisions across the two 64-edge input
contours. Two interleaved 11-sample, 1,000-iteration release comparisons lowered
the combined median from 0.589 to 0.582 ms/iter (1.29%); allocator calls fell
from 16,101 to 15,843 (1.60%) and deallocator calls from 16,438 to 16,180
(1.57%), with unchanged checksums. Rectangle release throughput remained
neutral near 14.17 us/iter, while its Callgrind lane fell from 1,255,584 to
1,252,683 instructions (0.23%). The complete star64 Callgrind lane increased
from 25,085,971 to 25,268,873 instructions (0.73%): retaining the fast dyadic
multiply/subtract schedule costs more simple instructions than aggregate
determinant variants, but avoids their measured 7--10% throughput regression.
Both feature-mode test matrices, format, warnings-as-errors Clippy and rustdoc
passed. The AddressSanitizer Boolean differential fuzzer completed 1,000 runs
at 5,775 coverage points and 16,241 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Prepared region Boolean convenience queries now enter the same authoritative
lean arrangement pipeline as ordinary region queries while supplying their
already-built prepared point and winding classifiers. Evidence-bearing prepared
queries select the same shared pipeline with evidence retention enabled. This
removes a separate 266-line prepared orchestration copy whose convenience path
always paid evidence construction, and prevents the two implementations from
drifting apart again. The comparative polygon lanes now time both ordinary and
prepared Hypercurve and verify that their boundary sizes match before sampling;
preparation remains outside the timed operation.

In paired 11-sample, 1,000-iteration release runs, prepared star64 intersection
fell from 1.275 to 0.565 ms/iter (55.7%) and became 3.7% faster than the 0.587
ms ordinary lane in the same run. Prepared rectangle union fell from 25.83 to
12.43 us/iter (51.9%). The complete one-iteration comparative Callgrind process,
including both Hypercurve lanes and all competitors, fell from 51,897,089 to
40,095,332 instructions (22.7%); allocator calls fell from 30,978 to 22,784
(26.5%) and deallocator calls from 31,805 to 23,345 (26.6%). Whole-process DHAT
traffic fell from 9,108,171 bytes in 35,871 blocks to 7,528,699 bytes in 26,165
blocks, while peak heap fell from 1,782,938 to 1,144,334 bytes (35.8%). The
production and benchmark diff removes a net 157 lines before this note.

Both feature-mode test matrices, format, warnings-as-errors Clippy and rustdoc
passed, including prepared/direct adversarial polygon parity and evidence
evidence regressions. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,304 coverage points and 15,624 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace. The prepared star64 lane is
still about 20.5 times slower than `cavalier_contours`, so the large-curve goal
remains open despite this API-wide correction.

Ordinary and prepared boundary-loop and boundary-contour convenience queries
now reuse that same once-visiting arrangement pipeline. They previously rebuilt
contact evidence and then classified fragments individually, making adjacent
public APIs 9--19 times slower than region materialization. One shared output
selector now preserves extracted loop provenance when loops are requested and
unwraps contours directly for contour or region callers. The comparative suite
times all six Hypercurve result shapes and verifies their boundary sizes before
sampling. The production and benchmark diff removes a net 551 lines before this
note.

On star64, ordinary contours fell from 10.033 to 0.579 ms/iter (94.2%),
ordinary loops from 9.632 to 0.586 ms/iter (93.9%), prepared contours from
5.516 to 0.551 ms/iter (90.0%), and prepared loops from 5.212 to 0.548 ms/iter
(89.5%). Rectangle controls improved by 57--67%, while ordinary and prepared
region throughput remained neutral within 0.7%. Across the complete expanded
one-iteration comparative process, Callgrind instructions fell from
1,203,208,210 to 107,825,800 (91.0%), allocator calls from 540,759 to 64,523
(88.1%), and deallocator calls from 560,784 to 65,883 (88.3%). DHAT traffic
fell from 67,974,402 bytes in 753,945 blocks to 23,670,444 bytes in 76,208
blocks; peak live heap fell from 1,321,910 to 1,144,334 bytes (13.4%).
Both feature-mode test matrices, format, warnings-as-errors Clippy and rustdoc
passed. The AddressSanitizer Boolean differential fuzzer completed 1,000 runs
at 5,307 coverage points and 15,628 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Lean Boolean boundary materialization now consumes its certified split output,
selection, emitted fragments, and assembled chains. Provenance, source ranges,
segments, and reversed segments therefore move through the once-visiting path
instead of being cloned at each representation boundary. Evidence-bearing and
public borrowed APIs retain their previous evidence-preserving behavior, while
both assembly modes share one endpoint-index traversal. The comparative runner
also accepts `HYPERCURVE_COMPARE_IMPL` so individual implementations can be
profiled without timing the other validated lanes.

Against the preceding checkpoint, paired five-sample, 500-iteration star64
release medians improved across all six Hypercurve result shapes: ordinary
regions by 13.88%, contours by 12.15%, loops by 12.59%, prepared regions by
9.25%, prepared contours by 13.66%, and prepared loops by 11.51%. A paired
seven-sample, 10,000-iteration rectangle control improved from 16.116 to 13.466
us/iter (16.44%), with unchanged checksums. Across 100 selected ordinary
star64 operations plus fixture validation, Callgrind instructions fell from
587,900,022 to 568,715,069 (3.26%). DHAT allocation traffic fell from
139,890,257 to 123,804,705 bytes (11.50%), peak live heap from 1,144,344 to
991,924 bytes (13.32%), reads by 4.02%, and writes by 11.06%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,429 coverage points and 15,904 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Ranked and indexed AABB traversal now compares wide exact dyadic coordinates
through Hyperreal's lossless binary64 view before falling back to arbitrary-
precision rational ordering. This is a certified representation fast path, not
an approximation: only exactly representable dyadics commit an ordering. The
dispatch stays inside the large-contour broad phase and keeps small native-word
rationals on their cheaper existing comparator.

Against the preceding checkpoint, a paired 11-sample, 1,000-iteration ordinary
star64 run fell from 0.532 to 0.513 ms/iter (3.67%). In seven-sample runs,
ordinary contours, prepared regions, prepared contours, and prepared loops
improved by 3.73--4.84%; the ordinary loop median was neutral within 0.17%.
The 10,000-iteration rectangle control remained neutral at 12.922 versus 12.902
us/iter. Across 100 selected ordinary star64 operations plus fixture
validation, Callgrind instructions fell from 568,715,069 to 558,453,381
(1.81%). DHAT allocation bytes, block counts, and peak heap were identical;
heap reads fell by 6.46% while writes differed by 0.17%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,520 coverage points and 16,089 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Contour fragment materialization now reserves the exact adjacent-marker upper
bound before rebuilding geometry, and Boolean emission reserves the exact
number of already-selected directed fragments. Both counts come from retained
work that the corresponding passes must consume anyway; no predicate,
classification, or output ordering changes. A second experiment that
pre-counted events for every per-segment marker bin regressed star64 by 3.1%
and was removed.

Against the preceding checkpoint, a paired 15-sample, 1,000-iteration ordinary
star64 run fell from 0.537 to 0.511 ms/iter (4.70%). In seven-sample runs, the
other five ordinary and prepared result-shape lanes improved by 4.88--8.70%.
The 10,000-iteration rectangle control remained neutral at 12.597 versus
12.601 us/iter. Across 100 selected ordinary star64 operations plus fixture
validation, Callgrind instructions fell from 558,453,381 to 553,363,425
(0.91%). DHAT allocation traffic fell from 123,804,705 bytes to 88,575,169
bytes (28.46%), heap reads by 10.55%, and writes by 20.68%; block count fell by
0.38% and peak heap remained neutral within 0.12%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,524 coverage points and 16,097 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Lean region traversal now consumes two invariants already certified by its
retained carriers. Internally constructed split markers no longer replay source
incidence validation, while normalized point-event kinds route only endpoint
events into the endpoint-contact index and carry strict-interior proof directly
into line-crossing winding propagation. Proper crossings therefore avoid four
redundant exact comparisons against zero and one. A marker-bin pre-count and an
in-place single-chain permutation were also profiled; their extra event walk
and large-record memory traffic regressed release throughput, so both were
removed. The retained production diff removes a net three lines before this
note.

Against the preceding checkpoint, a paired 21-sample, 1,000-iteration ordinary
star64 run fell from 0.501 to 0.496 ms/iter (1.06%). The other five ordinary and
prepared result-shape lanes improved by 0.80--1.87% in their stable paired
runs. A 21-sample, 10,000-iteration rectangle control fell from 12.703 to
12.239 us/iter (3.65%). Across 100 selected ordinary star64 operations plus
fixture validation, Callgrind instructions fell from 553,363,425 to 544,236,152
(1.65%). DHAT allocation bytes, block counts, and peak heap were identical;
heap reads fell by 2.49% and writes by 0.55%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,517 coverage points and 16,109 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Contour intersection storage now boxes the uncommon overlap payload instead of
inflating every event to the size of its largest variant. On the measured
64-bit target this reduces `ContourIntersection` from 648 to 224 bytes, the
size of its common point payload. Exact overlap geometry, parameter ranges, and
source evidence are unchanged; only the enum representation differs.

Across 100 selected ordinary star64 operations plus fixture validation,
Callgrind instructions fell from 543,939,023 to 540,965,420 (0.55%). DHAT
allocation traffic fell from 88,575,169 to 82,949,537 bytes (6.35%), peak live
heap from 993,076 to 965,940 bytes (2.73%), reads by 1.11%, and writes by 4.20%,
with the same block count. Twenty-iteration Callgrind controls improved all six
ordinary/prepared region, contour, and loop lanes by 0.19--0.59%; a 1,000-
iteration rectangle-union control improved by 0.68%.

Focused line- and arc-overlap tests preserve their exact event evidence. The
single line-overlap control added 516 instructions and 512 total allocated
bytes, while the arc-overlap control added 1,002 instructions but allocated
21,558 fewer bytes. Both complete feature-mode test matrices, format,
warnings-as-errors Clippy and rustdoc passed. The AddressSanitizer Boolean
differential fuzzer completed 1,000 runs at 4,728 coverage points and 8,665
feature edges without a failure; LeakSanitizer alone remained disabled under
ptrace.

Lean contour and region results now consume endpoint-chain indices directly
into their final `Segment2` contour vectors. The previous shared path first
materialized a 776-byte `DirectedBooleanFragment` for every ordered chain
position, only to discard its provenance fields while converting the chain to
the requested contour. Loop-returning APIs retain that full carrier, and the
ambiguous tangent-order fallback retains the established chain traversal.

Against the compact-event checkpoint, the 100-operation ordinary star64
Callgrind lane fell from 540,965,420 to 539,699,496 instructions (0.23%). DHAT
allocation traffic fell from 82,949,537 to 71,190,377 bytes (14.18%), reads by
8.15%, and writes by 14.85%; allocation blocks fell by 210 and peak live heap
was unchanged. The four ordinary/prepared contour and region lanes improved by
0.22--0.24% in focused Callgrind runs, while the two loop lanes stayed neutral
within 0.03%. A 1,000-iteration rectangle-union control improved by 1.58%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,145 coverage points and 12,378 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Lean region splitting now keeps endpoint-only marker bins implicit. The first
retained event touching a segment materializes that segment's endpoint markers
and reserves room for the event in the same required merge visit; untouched
segments move directly into the fragment output with the implicit full source
range. Public marker constructors still expose explicit endpoint evidence, and
the lean path adds neither an event pre-count nor a second predicate pass.

Against the direct-contour checkpoint, the 100-operation ordinary star64
Callgrind lane fell from 539,699,496 to 528,231,186 instructions (2.13%). DHAT
allocation traffic fell from 71,190,377 to 66,807,657 bytes (6.16%), allocation
blocks from 417,533 to 403,837 (3.28%), reads by 1.93%, and writes by 5.10%; peak
live heap was unchanged. Focused Callgrind runs improved all six ordinary and
prepared result lanes by 2.00--2.15%, and a 1,000-iteration rectangle-union
control improved by 5.33%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,269 coverage points and 13,981 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Lean contour output now builds its endpoint schedule from borrowed selected
fragments before consuming the certified split. When endpoint adjacency is
unambiguous, it moves only the oriented `Segment2` values into the final
contours instead of first allocating the 776-byte directed provenance carrier.
Loop-returning APIs retain the full carrier, and duplicate starts or other
branch topology still fall through to the existing tangent-ordered traversal.

Against the implicit-marker checkpoint, the 100-operation ordinary star64
Callgrind lane fell from 528,231,186 to 524,245,052 instructions (0.75%). DHAT
allocation traffic fell from 66,807,657 to 63,111,657 bytes (5.53%), reads by
4.05%, and writes by 4.15%; allocation blocks were unchanged and peak live heap
fell by eight bytes. Focused Callgrind controls improved ordinary/prepared
region and contour lanes by 0.69--0.78%, the two loop lanes by 0.07--0.13%, and
a 1,000-iteration rectangle-union control by 2.66%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,366 coverage points and 14,475 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Both Boolean classifiers now reserve their already-computed exact source
fragment count. This replaces geometric growth with one classification-vector
allocation while leaving classification order, evidence, and fallback behavior
unchanged.

Against the borrowed-endpoint checkpoint, the 100-operation ordinary star64
Callgrind lane fell from 524,245,052 to 523,766,373 instructions (0.09%). DHAT
allocation traffic fell from 63,111,657 to 62,125,545 bytes (1.56%), allocation
blocks from 403,837 to 403,195, reads by 0.41%, writes by 1.01%, and peak live
heap by 1,152 bytes. Twenty-iteration Callgrind controls improved all six
ordinary/prepared region, contour, and loop lanes by 0.06--0.12%; a 1,000-
iteration rectangle-union control improved by 0.72%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,412 coverage points and 15,070 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Internally classified Boolean fragments now retain the proof supplied by their
complete keyed source traversal. The public constructor still validates and
sorts arbitrary owner evidence, while the two internal classifiers no longer
allocate and sort a duplicate owner vector after visiting every certified
fragment exactly once. A debug assertion guards the complete-count invariant.

Against the preallocation checkpoint, the 100-operation ordinary star64
Callgrind lane fell from 523,766,373 to 522,336,104 instructions (0.27%). DHAT
allocation traffic fell from 62,125,545 to 61,560,585 bytes (0.91%), reads by
1.08%, and writes by 0.67%; allocation blocks fell by 107 and peak live heap was
unchanged. Twenty-iteration Callgrind controls improved all six ordinary and
prepared result lanes by 0.26--0.28%, and a 1,000-iteration rectangle-union
control improved by 0.67%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,391 coverage points and 15,235 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Certified all-line contours whose endpoint coordinates have lossless binary64
views now use transient 32-byte boxes for their contour-pair sweep. Binary64 is
used only to order and reject candidates after exact representability has been
proved; every retained pair still reaches the exact line relation kernel.
Arcs, non-representable coordinates, preview mode, and exact-symbolic mode keep
the general exact-box path. Keeping the compact boxes operation-local avoids
increasing retained or peak heap as source complexity grows.

Against the certified-traversal checkpoint, the 100-operation ordinary star64
Callgrind lane fell from 522,336,104 to 454,215,855 instructions (13.04%). DHAT
allocation traffic fell from 61,560,585 to 58,966,409 bytes (4.21%), reads by
21.05%, and writes by 7.61%; allocation blocks fell by 624 and peak live heap
was unchanged. Twenty-iteration Callgrind controls improved the three ordinary
region, contour, and loop lanes by 11.28--11.35% and the three prepared lanes
by 1.50--1.53%. A 1,000-iteration rectangle-union control improved by 10.47%.

In an 11-sample, 500-iteration release comparison, ordinary star64 intersection
measured 0.401 ms/iter, versus 0.028 ms for `cavalier_contours`, 0.035 ms for
`i_overlay`, and 0.036 ms for `geo`. The exact Hypercurve path therefore remains
behind approximate competitors, but has fallen from the previously recorded
0.496 ms/iter before the four latest memory and traversal checkpoints.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,512 coverage points and 15,911 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Strict line crossings now reuse the sign carried by their certified support
relation when building the winding-propagation index. The fallback still forms
the exact determinant for symbolic or inconclusive inputs, while the common
lossless-binary64 path avoids reconstructing and normalizing that determinant.
Validated crossing and tangent events also insert split markers only among the
strictly interior slots that their event kind certifies, omitting impossible
comparisons against parameters zero and one.

Against the compact exact-dyadic sweep checkpoint, paired twenty-iteration
Callgrind runs improved all six ordinary and prepared region, contour, and loop
lanes by 2.89--3.07%. DHAT allocation traffic fell from 58,966,409 to
58,029,945 bytes (1.59%), allocation blocks from 402,464 to 383,739 (4.65%),
reads by 3.75%, and writes by 1.62%; peak live heap remained 964,780 bytes. In
an 11-sample, 500-iteration release comparison, ordinary star64 intersection
measured 0.393 ms/iter, versus 0.027 ms for `cavalier_contours`, 0.034 ms for
`i_overlay`, and 0.036 ms for `geo`.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,575 coverage points and 16,103 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Prepared contour intersections now select the same compact, lossless-binary64
line sweep as ordinary certified contours before falling back to their cached
general `Aabb2` path. The compact bounds remain operation-local: a rejected
prototype retained them in every prepared contour, increasing live heap even
when no intersection query followed preparation.

Against the certified-crossing-reuse checkpoint, twenty-iteration Callgrind
runs reduced the prepared region, contour, and loop lanes by 5.25--5.28%. The
three ordinary controls shifted by 0.70--0.71% despite having no changed call
path. Prepared-lane DHAT reads fell from 46,826,598 to 43,727,644 bytes (6.62%).
Building the transient bounds per query increased total allocation from
15,284,369 to 15,609,641 bytes (2.13%), allocation blocks from 101,701 to
103,987, and peak live heap from 964,789 to 971,829 bytes; unlike the rejected
retained cache, that storage is released with the query and does not enlarge
every prepared object. In an 11-sample, 500-iteration release comparison,
prepared star64 region intersection measured 0.394 ms/iter, versus 0.028 ms for
`cavalier_contours`, 0.035 ms for `i_overlay`, and 0.036 ms for `geo`.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,543 coverage points and 15,891 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Strict-crossing winding propagation now asks only which side of the first
oriented support contains the second segment's start. The normalized event has
already certified an interior crossing, so the previous four-orientation
segment relation repeated three unnecessary side tests. The narrow binary64 or
checked-word predicate retains the exact direction-determinant fallback when
its filter is inconclusive.

Against the prepared compact-sweep checkpoint, paired twenty-iteration
Callgrind runs improved all six ordinary and prepared region, contour, and loop
lanes by 0.887--0.899%. Prepared-lane DHAT allocation bytes, blocks, and peak
live heap were unchanged; reads fell from 43,727,644 to 43,503,578 bytes
(0.51%). An 11-sample, 500-iteration release comparison measured ordinary
star64 intersection at 0.397 ms/iter, versus 0.028 ms for
`cavalier_contours`, 0.035 ms for `i_overlay`, and 0.036 ms for `geo`.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,553 coverage points and 15,950 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

The strict-crossing winding index now borrows exact parameters from its
retained region event set instead of cloning a `Real` into every transition.
Its lifetime makes that dependency explicit. Per-segment bins reserve the two
records that cover the common case before retaining geometric growth for denser
crossing distributions, cutting unused first-allocation capacity in half.

Against the narrow-crossing-predicate checkpoint, twenty-iteration Callgrind
runs improved all six ordinary and prepared result lanes by 0.19--0.23%.
Prepared-lane DHAT allocation fell from 15,609,641 to 15,208,745 bytes (2.57%),
peak live heap from 971,829 to 956,917 bytes (1.53%), reads by 0.32%, and writes
by 0.71%. The smaller initial bins added 54 growth blocks across twenty
operations (0.05%) where a few star edges exceeded two crossings, without an
instruction regression.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,544 coverage points and 15,946 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

The strict-crossing winding index now stores each contour's transitions in one
segment-sorted flat vector instead of allocating an empty vector for every
source segment and a second allocation for every crossing-bearing segment.
Exact duplicate-parameter validation remains grouped by source segment, and
fragment lookup uses the retained segment order without cloning any `Real`.
The refactor also removes five lines from the implementation.

Against the borrowed-parameter checkpoint, twenty-iteration Callgrind runs
improved all six ordinary and prepared region, contour, and loop lanes by
0.426--0.455%. Prepared-lane DHAT allocation fell from 15,208,745 to
15,114,582 bytes (0.62%), allocation blocks from 104,041 to 101,881 (2.08%),
and peak live heap from 956,917 to 953,506 bytes (0.36%). The flat construction
and lookup raised reads by 0.41% and writes by 0.08%, while still reducing
executed instructions in every measured path.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,552 coverage points and 16,010 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Internal region splitting now counts each event's per-segment marker upper
bound before materializing markers. Every touched bin reserves that exact bound
once and installs its source endpoints once, replacing repeated source-segment
lookups and geometric marker-vector growth. Multiple contour-pair contributions
retain the same incremental merge and exact duplicate suppression behavior.

Against the flat-crossing-index checkpoint, twenty-iteration Callgrind runs
improved all six ordinary and prepared region, contour, and loop lanes by
0.239--0.257%. Prepared-lane DHAT allocation fell from 15,114,582 to
14,796,630 bytes (2.10%), reads by 0.11%, and writes by 0.08%. Allocation blocks
remained 101,881 and peak live heap remained 953,506 bytes because the temporary
per-segment count arrays replace the eliminated marker slack during that phase.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,567 coverage points and 16,090 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Non-evidence strict-crossing Booleans now split into a private compact fragment
carrier that retains only source index, exact parameter range, and native
segment geometry. The public and evidence-bearing `ContourFragment` continues to
carry both source endpoints. Direct contour output moves compact segments into
the result, while loop output clones original source endpoints only for selected
fragments. Overlaps, endpoint contacts, curved inputs, incomplete winding
proofs, and evidence requests retain the general provenance-rich pipeline.

Against the exact-marker-preallocation checkpoint, twenty-iteration Callgrind
runs improved all six ordinary and prepared large-star lanes. Region and
contour outputs fell by 2.006--2.036%; provenance-retaining loop outputs fell by
1.470--1.478%. Prepared-region DHAT allocation fell from 14,796,630 to
13,558,086 bytes (8.37%), peak live heap from 953,506 to 907,666 bytes (4.81%),
reads by 5.78%, and writes by 7.86%. Allocation blocks fell by 27. The prepared
loop lane reduced allocation from 16,244,460 to 15,005,916 bytes (7.62%), peak
live heap by 4.81%, reads by 4.53%, and writes by 6.72%.

In an 11-sample, 500-iteration release comparison, ordinary star64 intersection
measured 0.407 ms/iter, versus 0.028 ms for `cavalier_contours`, 0.035 ms for
`i_overlay`, and 0.037 ms for `geo`. Exact point construction remains the
dominant performance boundary despite the smaller Boolean carrier.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,787 coverage points and 16,413 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

Medium dense exact-line contour pairs now retain their certified proper-
crossing candidates before constructing exact points. The retained pair list
provides the exact final event capacity, and its orientation certificate goes
straight to the nonparallel line kernel instead of repeating the support test.
Any inconclusive, collinear, endpoint, or otherwise non-point relation falls
back to the original exact sweep. The schedule is limited to 256--16,384 raw
segment pairs so its compact scratch carrier stays bounded and large sparse or
degenerate contours retain the one-pass path.

Against the compact-fragment checkpoint, two-point Callgrind slopes improved
all six ordinary and prepared star64 region, contour, and loop lanes by
8.20--8.36%. The 1,000/2,000-operation prepared rectangle control increased by
0.44%; the complete sparse-intersection benchmark shifted by 0.08%, including
fixed process startup. Prepared-region DHAT allocation fell from 13,558,086 to
13,132,998 bytes (3.14%), allocation blocks from 101,854 to 101,503 (0.34%),
peak live heap from 907,666 to 903,634 bytes (0.44%), reads by 8.85%, and writes
by 7.15%.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,795 coverage points and 16,410 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

The compact strict-crossing Boolean path now carries line endpoints, exact
source range, source index, and shared support directly instead of embedding a
full mixed `Segment2` in every candidate fragment. Interior classification and
endpoint chaining consume that representation in place; full line geometry is
materialized only for fragments retained in the result. Unsplit lines continue
to clone their authored geometry, while curved or otherwise unsupported inputs
fall through to the general provenance-rich pipeline.

Against the retained-crossing checkpoint, two-point Callgrind slopes improved
all six ordinary and prepared star64 region, contour, and loop lanes by
4.30--4.34%. The 1,000/2,000-operation prepared rectangle control improved by
1.23%, while the complete sparse-intersection benchmark differed by only 37
instructions including fixed process startup. Prepared-region DHAT allocation
fell from 13,132,998 to 11,849,958 bytes (9.77%), peak live heap from 903,634
to 857,346 bytes (5.12%), reads by 3.76%, and writes by 7.03%; allocation block
count remained 101,503.

In an 11-sample, 500-iteration release comparison, ordinary star64 intersection
measured 0.349 ms/iter, versus 0.027 ms for `cavalier_contours`, 0.035 ms for
`i_overlay`, and 0.036 ms for `geo`. Exact point and event construction remain
the dominant gap to approximate competitors after fragment materialization was
moved behind selection.

Both complete feature-mode test matrices, format, warnings-as-errors Clippy and
rustdoc passed. The AddressSanitizer Boolean differential fuzzer completed
1,000 runs at 5,803 coverage points and 16,425 feature edges without a failure;
LeakSanitizer alone remained disabled under ptrace.

The public straight-skeleton surface now has a dedicated release/scaling benchmark,
an exact-dispatch trace, and an AddressSanitizer differential fuzzer covering the
trajectory and event predictors, contour construction, native `CurvePath2` dispatch,
orientation reversal, and topology-preserving scale and translation. The first
1,000-run post-change fuzz pass reached 3,243 coverage points and 9,054 feature edges
without a failure; LeakSanitizer remains disabled under ptrace.

General line-event scheduling now retains only the current exact minimum-time group
while visiting candidates, instead of materializing every edge, split, and vertex
candidate and scanning the collection twice. Output nodes and arcs reserve their
known linear topology allowance. Uncommon conic geometry and generated-support
provenance moved behind separately named payloads, so ordinary line/source-bisector
arcs do not carry their maximum enum storage. On the benchmark target,
`StraightSkeletonArc2` fell from 520 to 48 bytes (90.8%), its geometry carrier from
440 to 8 bytes, and its kind carrier from 64 to 24 bytes. Two-point DHAT slopes for
the completed eight-edge concave construction fell from 71,776 bytes in 579 blocks
to 44,960 bytes in 570 blocks per operation: 37.4% less allocation traffic and 1.6%
fewer blocks. The isolated Callgrind lane fell from 1,956,957 to 1,938,966
instructions (0.92%), and a 1,000-iteration release run measured 93.906 us/iter.

The dense exact-dyadic line path now carries its existing input certificate into
the three determinant constructions needed for each retained proper crossing.
Those determinants enter Hyperreal's shift-aligned dyadic reducer directly instead
of repeating generic denominator-shape discovery. Immutable contour clones also
share one lazy compact binary64 AABB array, so ordinary and prepared repeated
queries stop rescanning the same exact coordinates and reallocating identical
broad-phase storage. The cached array remains only a rejection filter; all
topology and output coordinates remain exact.

The end-to-end dispatch harness now includes the actual star64 intersection and
prints rational operand-width statistics. One traced operation reported 465 GCDs:
80 mixed 64/128-bit calls, 80 balanced 128-bit calls, and 305 calls with an
operand wider than 128 bits, peaking at 359 bits. That evidence exposed an
unconditional no-op remainder when balanced two-limb inputs reached Hyperreal in
ascending order; ordering them before the Euclidean tail removes it without
changing the algorithm or canonical result.

Across identical twenty-iteration Callgrind runs, the ordinary star64 region path
fell from 102,991,860 to 99,745,892 instructions (3.15%). Prepared-region DHAT
allocation fell from the preceding 11,849,958 bytes in 101,503 blocks to
11,640,961 bytes in 100,732 blocks (1.76% fewer bytes and 0.76% fewer blocks).
Retaining both 64-segment box arrays raised peak live heap from 857,346 to 861,653
bytes (0.50%); this bounded 4.3 KiB cost replaces repeated allocation and scanning.
A 31-sample, 500-iteration comparison measured ordinary star64 intersection at
327.611 us/iter and prepared boundary-contour output at 318.558 us/iter. The same
run measured 27.959 us for `cavalier_contours`, 36.093 us for `i_overlay`, and
35.929 us for `geo`, so the exact path remains about 11.7 times slower than the
fastest approximate competitor.

The complete all-feature and no-default Hypercurve suites, warnings-as-errors
Clippy, and the all-feature test suites of CSGRS, Hypermesh, Hyperlattice,
Hyperlimit, Hypersolve, and Hyperreal passed. Nightly AddressSanitizer campaigns
completed 1,000 region-Boolean runs at 5,886 coverage points and 16,891 feature
edges and 1,000 straight-skeleton runs at 3,252 coverage points and 9,172 feature
edges without failure; LeakSanitizer alone remained disabled under ptrace.

Retained exact-dyadic proper crossings now construct both parameters and the point
without expanding a general affine expression. Hyperreal first cross-cancels the
stored magnitudes of each dyadic quotient and applies the net power-of-two shift. For
the point, two fused dyadic numerators represent
`origin * denominator + parameter_numerator * delta`; dividing those directly by
the original determinant avoids canonicalizing `parameter * delta` before adding
the origin. The public and fallback paths still return identical canonical `Real`
parameters and coordinates, as checked against the unreserved dense sweep.

Against the retained-box and ordered-GCD checkpoint, twenty-operation Callgrind
fell from 99,745,892 to 81,698,829 instructions (18.09%). Prepared-region DHAT
allocation fell from 11,640,961 to 10,608,905 bytes (8.87%), allocation blocks from
100,732 to 83,760 (16.85%), peak live heap from 861,653 to 776,589 bytes (9.87%),
reads by 13.25%, and writes by 13.02%. The exact trace eliminated all 104 expanded
cross-numerator and cross-denominator division events seen in the first aggregate
prototype.

A 31-sample, 500-iteration release comparison measured ordinary, contour, and loop
star64 outputs at 256.917, 255.464, and 297.433 us/iter. Prepared variants measured
253.557, 254.123, and 298.960 us/iter. The same run measured 27.695 us for
`cavalier_contours`, 38.628 us for `i_overlay`, and 35.682 us for `geo`. The exact
region path is 21.6% faster than the previous 327.611 us checkpoint, but remains
9.28 times slower than the fastest approximate competitor.

Compact exact-line Boolean output now retains lightweight selected-fragment
references through chain assembly and materializes each `Segment2` directly into
its final contour order. The former schedule first allocated every selected segment
in source order, then allocated the same large geometry again while following chain
indices. The once-visiting schedule preserves the same exact endpoints, source
ranges, retained supports, direction, and validated closed-contour constructor.

The accompanying native Hyperreal two-limb GCD tail handles Euclidean quotients one
through four by subtraction before invoking full-width remainder. Together, the
ordinary twenty-operation star64 Callgrind lane fell from 81,698,829 to 77,709,243
instructions (4.88%). Prepared-region DHAT allocation fell from 10,608,905 to
9,608,934 bytes (9.43%); reads fell 6.24% and writes 7.34%, with the same 83,760
blocks and effectively unchanged peak live heap.

A matched 31-sample, 500-iteration comparison measured ordinary region, contour,
and loop outputs at 232.400, 227.763, and 281.681 us/iter. Prepared variants measured
230.817, 225.869, and 276.898 us/iter. `cavalier_contours`, `i_overlay`, and `geo`
measured 28.345, 37.839, and 36.074 us/iter. Ordinary exact region output is 9.54%
faster than the preceding checkpoint and remains 8.20 times slower than the fastest
approximate competitor.

Hyperreal's native two-limb tail now replaces most remaining quotient-five-and-up
compiler-runtime remainders with a non-overshooting high-limb quotient estimate and
an exact residual correction. The twenty-operation ordinary star64 Callgrind lane
fell from 77,709,243 to 76,985,290 instructions (0.93%). Prepared-region DHAT stayed
at 9,608,934 bytes in 83,760 blocks with a 776,618-byte peak; reads fell slightly
from 28,209,578 to 28,207,882 bytes and writes remained 12,912,843 bytes.

In a matched 31-sample, 500-iteration release comparison, ordinary region, contour,
and loop outputs measured 231.336, 224.095, and 272.283 us/iter. Prepared variants
measured 224.789, 224.390, and 271.700 us/iter. `cavalier_contours`, `i_overlay`, and
`geo` measured 28.282, 36.484, and 37.278 us/iter. The ordinary exact path remains
8.18 times slower than the fastest approximate competitor. The optimization and all
production arithmetic are implemented by Hyperreal itself; GMP remains limited to
development-only competitive benchmarks and test oracles.

Line-pair support classification now prepares the four endpoints' certified dyadic
views once and evaluates the reverse orientation only after the first same-side exit
fails. Each inconclusive floating determinant retains the same homogeneous word filter
and arbitrary-precision fallback. In a symbolized twenty-operation star64 trace, calls
to Hyperreal's cached exact-dyadic conversion fell from 62,990 to 47,222 (25.0%). The
matching stripped Callgrind lane fell from 76,985,290 to 76,081,746 instructions
(1.17%). Prepared-region DHAT allocation remained at 83,760 blocks; allocation traffic
was effectively unchanged at 9,608,905 bytes, while reads fell from 28,207,882 to
27,925,250 bytes (1.00%) and writes remained effectively flat.

The matched 31-sample, 500-iteration release comparison measured ordinary region,
contour, and loop output at 225.848, 221.581, and 272.583 us/iter. Prepared variants
measured 222.742, 228.006, and 271.049 us/iter. `cavalier_contours`, `i_overlay`, and
`geo` measured 28.092, 36.044, and 36.004 us/iter. The ordinary exact path is 2.37%
faster than the preceding median and remains 8.04 times slower than the fastest
approximate competitor.

The shared exact-dyadic contour-box cache now also retains its minimum-x segment
order. Repeated Boolean calls previously allocated and sorted the identical index
vector before every dense candidate scan. The cached order uses four-byte indices;
contours beyond that representable range retain their exact boxes and take the
unreserved exact fallback. Against the paired-filter checkpoint, the ordinary
twenty-operation star64 Callgrind lane fell from 76,081,746 to 75,700,486
instructions (0.50%). Prepared-region DHAT allocation fell from 9,608,905 bytes in
83,760 blocks to 9,595,641 bytes in 83,735 blocks. Reads fell 1.94% and writes 1.17%;
retaining the two fixture orders raised peak live heap by 560 bytes (0.07%).

The corresponding 31-sample, 500-iteration run measured ordinary region, contour,
and loop output at 227.693, 226.728, and 289.004 us/iter. Prepared variants measured
224.163, 220.254, and 271.473 us/iter. `cavalier_contours`, `i_overlay`, and `geo`
measured 28.230, 36.503, and 37.340 us/iter. The mixed wall-clock movement remains
within the recent run-to-run range; the deterministic instruction and allocation
reductions justify retaining the shared order. The ordinary exact path remains 8.07
times slower than the fastest approximate competitor.

Hyperreal's certified dyadic quotient now keeps word-sized cross-cancellation and
net binary scaling in its native `u128` reducer, falling back before any overflowing
shift or for an already-wide magnitude. The ordinary twenty-operation star64
Callgrind lane fell from 75,700,486 to 74,297,181 instructions (1.85%). Prepared-
region DHAT allocation fell from 83,735 to 81,575 blocks (2.58%); reads fell 1.39%
and writes 0.52%, with effectively flat allocated bytes. Peak live heap rose by a
bounded 2,560 bytes as more small quotient results entered Hyperreal's canonical
storage cache.

The matched 31-sample, 500-iteration run measured ordinary region, contour, and loop
output at 223.696, 217.832, and 272.180 us/iter. Prepared variants measured 217.497,
216.799, and 267.500 us/iter. `cavalier_contours`, `i_overlay`, and `geo` measured
29.410, 36.466, and 35.752 us/iter. Ordinary exact region output is 1.76% faster than
the preceding median and remains 7.61 times slower than the fastest approximate
competitor in this run. The production quotient branch is implemented entirely by
Hyperreal; GMP/MPFR remains confined to development-only competitive benchmarks and
test oracles and is absent from release dependencies.

Certified proper line crossings now pass their four exact dyadic endpoints to one
bounded Hyperreal kernel. It retains coordinate differences and all three
determinants as signed native words or fixed stack accumulators until constructing
the final two parameters and point. Inputs outside those bounds fall through to the
unchanged arbitrary-precision construction. Against the preceding fused-affine
checkpoint, the twenty-operation star64 Callgrind lane fell from 63,819,545 to
58,160,378 instructions (8.87%). DHAT allocation fell from 8,852,333 bytes in
55,238 blocks to 7,958,405 bytes in 39,275 blocks; reads and writes fell 13.91% and
9.01%, while peak live heap remained effectively flat.

The corresponding 31-sample, 500-iteration release run measured ordinary region,
contour, and loop output at 160.947, 158.426, and 205.317 us/iter. Prepared variants
measured 159.871, 155.453, and 200.508 us/iter. `cavalier_contours`, `i_overlay`, and
`geo` measured 28.084, 36.449, and 37.192 us/iter. Ordinary exact region output is
10.67% faster than the preceding 180.17 us checkpoint and remains 5.73 times slower
than the fastest approximate competitor. The Curvo cubic-offset comparison fixture
also now avoids an inflection at its randomized tessellation probe, eliminating a
nondeterministic too-few-control-points failure without changing either library's
timed implementation.

The retained exact-line candidate scan now carries each already-certified crossing
orientation into region winding propagation instead of recomputing the determinant
after event materialization. Up to 63 signs occupy one optional nonzero machine word
inside the otherwise opaque event set; larger sets take the unchanged exact fallback
without allocating a sidecar. Candidate indices also use the scan's existing
16,384-pair bound, shrinking each temporary record from two machine words to six
bytes. Event equality, debug output, public construction, and exact fallback behavior
remain unchanged.

Against the fused-crossing checkpoint, the symbolized twenty-operation star64
Callgrind lane fell from 58,145,388 to 57,721,161 instructions (0.73%). DHAT allocation
fell from 7,958,405 to 7,925,789 bytes with the same 39,275 blocks; peak live heap
fell slightly to 779,825 bytes. Two order-reversed, CPU-pinned 41-sample runs measured
the new path at 160.047 and 160.254 us/iter versus 161.534 and 163.055 us/iter for the
committed baseline, a 0.9--1.7% wall-time improvement. The exact path remains roughly
5.7 times slower than the latest matched `cavalier_contours` checkpoint.

Compact strict-crossing fragments now borrow exact split points and parameters from
one shared marker owner per contour. Previously every fragment cloned both exact
endpoints and its parameter range out of the already-retained marker bins, then
dropped those duplicates after selection. Unsplit lines now retain only their source
segment index; split fragments retain that index, their marker position, and the
shared source support. Endpoint chaining and winding propagation borrow the original
exact values, while only selected output fragments clone the values required by
`LineSeg2`'s retained support range. This preserves exact coordinates, parameter
ranges, source-support identity, and the existing general fallback.

Against the certified-orientation checkpoint, the 5,000-operation star64 instruction
run fell from 8,758,225,603 to 8,274,445,706 retired instructions (5.52%). Twenty-
operation DHAT allocation fell from 7,925,789 to 6,217,661 bytes (21.55%), reads from
21,541,922 to 19,967,289 bytes (7.31%), and writes from 10,454,460 to 8,257,928 bytes
(21.01%). Allocation blocks rose by 54 (0.14%) because each contour now has one shared
marker-owner allocation; peak live heap remained exactly 779,825 bytes. A final
CPU-pinned 11-sample paired release run measured ordinary exact region output at
144.352 us/iter, 7.87% faster than the 156.674 us post-provenance-removal baseline.
`cavalier_contours`, `i_overlay`, and `geo` measured 28.274, 34.958, and 36.666
us/iter in that run, leaving the exact path 5.11 times behind the fastest approximate
competitor.

The shared exact-dyadic contour cache now retains two endpoint-direction bits per
line. Together with its existing exact binary64 AABB, those bits reconstruct the
directed endpoints without storing four duplicate coordinates. The dense candidate
scan passes these already-proved dyadic views to Hyperreal's paired determinant
filter, avoiding eight repeated scalar-cache loads per candidate. Every floating
sign still uses the conservative determinant error bound; an inconclusive result
continues through the exact homogeneous-word or arbitrary-precision fallback.

Against the shared-marker checkpoint, the 5,000-operation star64 hardware-counter
run fell from 8,274,445,706 to 8,038,736,058 retired instructions (2.85%). The new
twenty-operation DHAT run allocated 6,213,997 bytes in 39,323 blocks, down 0.06% and
six blocks; peak live heap rose by only 176 bytes to 780,001 bytes. Reads rose 0.17%
and writes fell 0.04%. In the post-change profile,
`Real::exact_dyadic_f64_cached` disappeared from the functions above 0.2% self-time.

A 15-sample, 1,000-iteration comparison measured ordinary exact region, contour,
and loop output at 143.792, 136.661, and 176.869 us/iter. Prepared variants measured
138.004, 135.744, and 179.380 us/iter. `cavalier_contours`, `i_overlay`, and `geo`
measured 27.348, 34.722, and 36.379 us/iter. The exact region path therefore remains
5.26 times slower than the fastest approximate competitor.

Both complete feature-mode test matrices, all-target/all-feature warnings-as-errors
Clippy, and warnings-as-errors rustdoc passed. The AddressSanitizer region-Boolean
differential fuzzer completed 1,138 runs at 5,472 coverage points and 16,159 feature
edges without a failure; LeakSanitizer alone remained disabled under ptrace.

Large exact-dyadic line pairs now retain the certified binary64 candidate filter and
fused exact crossing kernel through a bounded 4,194,304-pair Cartesian product,
provided both contour indices fit the compact event record. Previously the dispatcher
returned to the generic exact segment kernel above 16,384 pairs even though both
paths perform the same conservative x sweep. A binary64 decision still only rejects
or certifies a proper crossing under its error bound; any inconclusive relation
restarts the unchanged exact fallback. The bound caps worst-case temporary candidate
storage while admitting the 256- and 1,024-edge scaling fixtures.

Prepared contour boundary queries now collect only x-interval candidates. Prepared
winding schedules share the event module's binary64-sort/exact-adjacency
certification, and their binary partitions may use a lossy position only after the
exact predecessor and successor certify it. Boolean role assignment reuses the
validated off-boundary winding path instead of rescanning every container boundary.
For non-overlap all-line Boolean output, the exact turn at the lexicographically
minimum vertex recovers the already-directed material/hole role; mixed line/arc,
zero-turn, unresolved, and overlap cases retain exact nesting. Strict-crossing
winding propagation also keeps direct per-segment offsets rather than repeating a
binary search for every adjacent fragment.

In the final seven-sample release comparison, star256 exact region and contour output
measured 1.435 and 1.216 ms/iter, down from 3.296 and 2.239 ms at the preceding
large-curve checkpoint. Star1024 exact region, contour, and loop output measured
31.582, 22.219, and 23.059 ms/iter; the preceding checkpoint measured 183.2, 38.26,
and 38.55 ms. Prepared region and contour output measured 31.462 and 22.219 ms.
`cavalier_contours`, `i_overlay`, and `geo` measured 19.218, 9.922, and 10.027 ms.
Thus exact boundary output is now 1.16 times the Cavalier time instead of 1.94
times, while complete role-assigned output is 5.80 times faster than the preceding
exact checkpoint. A one-operation star1024 region run peaked at 31,388 KiB process
RSS (30.7 MiB), versus 38.1 MiB at the preceding checkpoint.

The complete all-feature test matrix, all-target/all-feature warnings-as-errors
Clippy, and warnings-as-errors rustdoc passed on the integrated change. The final
AddressSanitizer region-Boolean differential fuzz pass completed 1,295 executions at
5,626 coverage points and 16,867 feature edges without a failure; LeakSanitizer alone
remained disabled under ptrace.

Strict line-crossing Boolean assembly now orders each contour's retained crossings
once and consumes that order throughout the compact pipeline. A finite binary64
parameter preview supplies an inexpensive candidate order, but exact adjacent
comparisons certify every same-segment relation; rounded ties, nonfinite previews,
and ambiguous preview orders fall back to the all-exact sort, while an undecidable
exact order rejects the narrow proof. The previous uniqueness check compared every
crossing pair on a source segment. Fragment classification now advances through the
certified crossing deltas ordinally instead of searching the same segment by exact
parameter for every adjacent fragment. Finally, compact
splitting borrows the already-ordered parameters and points from that crossing
index, avoiding a second marker insertion and sort. These shortcuts remain confined
to the complete, unique, proper all-line crossing proof; all other event sets retain
the general exact pipeline.

In the clean seven-sample release comparison, exact star64 contour output measured
136.070 us/iter, down from 149.8 us at the preceding checkpoint. Star256 region and
contour output measured 1.240 and 1.018 ms/iter, down from 1.435 and 1.216 ms.
Star1024 exact region, contour, and loop output measured 22.754, 13.615, and 14.162
ms/iter, down from 31.582, 22.219, and 23.059 ms. Prepared region and contour output
measured 22.491 and 13.613 ms. `cavalier_contours`, `i_overlay`, and `geo` measured
19.189, 10.013, and 10.123 ms. Exact star1024 boundary contours are therefore 38.7%
faster than the preceding exact checkpoint and now complete 1.41 times faster than
Cavalier; role assignment remains the next scaling target for complete region
output. A standalone one-operation star1024 region run peaked at 31,200 KiB process
RSS, slightly below the preceding 31,388 KiB checkpoint.

Both default and all-feature test matrices, all-target/all-feature warnings-as-errors
Clippy, and warnings-as-errors rustdoc passed. A rounded-preview-tie regression
directly exercises exact order recovery and duplicate rejection. The final
AddressSanitizer region-Boolean differential fuzz pass completed 1,299 executions at
5,638 coverage points and 16,904 feature edges without a failure; LeakSanitizer alone
remained disabled under ptrace.

Directed all-line Boolean contours now recover material/hole orientation from the
exact winding of their tangent directions around the origin. For a simple closed
polyline this tangent-map rotation index is exactly the contour orientation.
Previously the role shortcut found a lexicographically extreme output vertex by
comparing every wide rational intersection coordinate, then tested its local turn.
Split lines already retain their source support, so the new path performs the same
once-visiting proof over the much smaller exact source directions. One reversal bit
keeps shared supports oriented with emitted fragments; it occupies existing
`LineSeg2` padding, leaving the type at 328 bytes. Mixed curves, undecidable signs,
exact half turns, and winding counts other than positive or negative one retain the
extreme-vertex proof and general nesting fallbacks.

Stage timing on star1024 reduced exact role assignment and result construction from
about 8.6 to 1.1 ms. In the clean seven-sample release comparison, ordinary and
prepared exact region output measured 15.206 and 14.818 ms/iter, down from 22.754
and 22.491 ms. Exact contour and loop output measured 13.772 and 14.359 ms.
`cavalier_contours`, `i_overlay`, and `geo` measured 19.205, 9.879, and 9.954 ms.
Complete exact star1024 region output is therefore 33.2% faster than the preceding
checkpoint and now completes 1.26 times faster than Cavalier. Star64 exact region
output measured 135.817 us and star256 measured 1.195 ms, both within the recent
small- and medium-fixture run range. A standalone star1024 run peaked at 31,336 KiB
RSS, effectively unchanged from the preceding 31,200 KiB checkpoint.

Default and all-feature tests, all-target/all-feature warnings-as-errors Clippy, and
warnings-as-errors rustdoc passed. Direction-winding regressions cover both
orientations of simple concave contours, reversed retained fragments, equivalence
with the prior exact extreme-vertex proof, and exact half-turn rejection. The final
AddressSanitizer region-Boolean differential fuzz pass completed 1,305 executions at
5,674 coverage points and 16,991 feature edges without a failure; LeakSanitizer alone
remained disabled under ptrace.

The next clean star1024 contour checkpoint reproduced at 13.44--13.55 ms/iter,
versus about 9.9--10.0 ms for `i_overlay` and `geo`. A 999 Hz profile assigned
15.24% self time to Hyperreal's exact `u128` GCD, 5.46% to fixed-stack dyadic
products, 4.88% to retained candidate/event collection, 4.42% to memory moves,
and 2.72% to the fused exact line-intersection wrapper.

Several bounded alternatives were measured and removed. Choosing the smaller of
minimum-x and maximum-x candidate prefixes reduced candidate samples but was
wall-time neutral. A cached exact-AABB hierarchy preserved the public event
order but increased contour time about 4%. Enlarging the compact-candidate
reservation regressed about 0.5%. Compacting `LineSeg2`'s retained parameter
range reduced that type from 328 to 256 bytes, but `Segment2` remained fixed by
the 376-byte arc variant and the extra conversion increased contour latency.
Prepared primitive-direction certificates removed wide coordinate reductions
inside Hyperreal but left star1024 unchanged after certificate plumbing.

The remaining scaling target is therefore the event representation, not another
candidate filter: proper crossings need a compact shared-determinant form that
can serve split ordering, point identity, and winding propagation before public
APIs materialize four independent canonical rationals. This is also the
architecture required to reduce the large line-only `Segment2` memory traffic
without boxing public arc variants or weakening exact degeneracy behavior.

The first shared-determinant representation step now lives at the Hyperreal
intersection boundary. Both segment parameters remain eagerly reduced because
split order observes them. The two exact affine point coordinates retain their
unreduced quotient internally, so the compact all-line pipeline can clone,
compare, and emit them without performing two odd GCDs per proper crossing.
Observable rational access, exact extraction, hashing, formatting,
serialization, representation-sensitive dyadic kernels, and lossy IO all
canonicalize through one thread-safe retained value. Sign and cross-product
comparisons remain exact on the stored ratio. This uses the existing primary
cache slot and leaves `RationalData` at 88 bytes.

The star64 dispatch trace recorded 40 fused line intersections and zero
lazy-coordinate canonicalizations during Boolean assembly. In the matched
21-sample, 50-iteration star1024 contour run, the clean 13.517 ms checkpoint
fell to 12.761 ms/iteration (5.6%). The wider nine-sample comparison measured
star64 region/contours at 129.8/137.7 us, star256 at 1.080/0.958 ms, and
star1024 at 13.742/12.681 ms; prepared star1024 contours measured 12.497 ms.
At star1024 this is faster than `cavalier_contours` at 19.340 ms, but remains
behind `i_overlay` and `geo` at 10.000 and 10.095 ms. At 64 and 256 vertices
the finite competitors also remain faster, so the broad completion target is
not met: candidate/event storage and exact parameter canonicalization remain
the next scaling work, and the general mixed-curve pipeline and LineArc
accelerator remain in place.

Three standalone star1024 runs peaked at 31,288--31,504 KiB RSS (31,416 KiB
median), effectively flat against the 31,336 KiB checkpoint. Hyperreal's full
557-test unit suite plus every integration, property, serde, oracle, and doc
test passed. Its extended AddressSanitizer `real_exact` fuzz target completed
85,423 executions in 31 seconds without failure; LeakSanitizer alone was
disabled because the managed ptrace environment cannot attach it.

The next parameter experiment established a narrower boundary. Deferring the
two parameter GCDs reduced the star64 trace from 116 to 55 total GCDs, but
repeated ordering on the larger unreduced cross-products raised the matched
star1024 contour row from 12.621 to 13.548 ms. That experiment was removed:
canonical parameters are cheaper for the current repeatedly compared event
model. A future shared determinant event must compare its native words
directly rather than store ordinary unreduced `Rational` nodes.

The retained event-storage step instead consumes the already sorted crossing
index directly. It no longer rebuilds a contour-sized
`Vec<Vec<SegmentSplitMarker>>`, repeats the segment index on every marker, or
clones source endpoints and zero/one parameters into every crossed segment.
Compact marker arrays now contain only true intersection points and parameters;
source endpoint geometry is implicit, and one zero/one parameter pair is shared
by all sibling fragments. One shared split-data node owns those values and the
source support, reducing `CompactLineContourFragment` from 40 to 32 bytes and
its interior marker from 56 to 48 bytes on 64-bit targets. Removing the
superseded marker builder and certified constructor also leaves this change 60
source lines smaller.

The conservative matched 31-sample, 50-iteration star1024 contour median is now
12.548 ms against the immediate 12.621 ms checkpoint and the original 13.517
ms clean anchor. The nine-sample matrix measured star64 region/contours at
125.8/127.5 us, star256 at 1.086/0.966 ms, and star1024 at 13.981/12.643 ms;
prepared star1024 contours measured 12.815 ms. Cavalier measured 19.333 ms at
star1024, while `i_overlay` and `geo` remain ahead at 10.034 and 10.097 ms. The
compact representation is retained for its measured latency, static memory
reduction, and larger-curve capacity. The full all-feature suite passed, and
the AddressSanitizer `region_boolean` target completed 8,431 executions in 31
seconds without failure after seeding from 1,039 retained cases. It does not
satisfy the completion gate.

A native determinant-event prototype established the next representation
boundary. It retained crossing numerators and the shared denominator in fixed
words, compared parameters without constructing `Real` values, sorted the
crossing index in that form, and materialized the public event values on
demand. Complete Boolean output still has to put the selected parameters into
each emitted `LineSeg2::support_range`, however, so every retained crossing
parameter was eventually materialized while the determinant carrier remained
live. The prototype therefore added storage instead of replacing it.

On the star64 dispatch trace, the prototype increased total dispatch events
from 3,272 to 3,461, rational temporaries from 177 to 194, reductions from 24
to 47, GCDs from 116 to 140, and `Real` constructions from 903 to 915; the 40
fused line intersections were unchanged. The fixed 11-sample, 50-iteration
star1024 exact-contour comparison measured 12.680 ms/iteration versus 12.548 ms
for the retained checkpoint, a 1.05% regression. The prototype was removed.
Another determinant event should be attempted only after retained line source
ranges can hold a shared compact determinant-backed form, or another
representation that replaces the two final `Real` parameters rather than
coexisting with them.

The retained-line prerequisite is now smaller than a new parameter
representation: `LineSeg2::support_range` was duplicate state. Its only
consumer asked whether two fragments sharing the same source support were
strictly disjoint. Ordering the fragment endpoints on a certified nonconstant
support coordinate proves the same interval relation exactly, including
vertical and reversed fragments, without retaining or composing two source
parameters. Recursively split and similarity-transformed fragments keep the
same support and endpoint proof. Removing the field, its composition
arithmetic, and its reversal plumbing reduces `LineSeg2` from 328 to 232 bytes
on 64-bit targets and removes 19 net implementation lines before the new
regression coverage. The public mixed `Segment2` remains 376 bytes because the
arc variant still fixes its inline size.

The star64 dispatch trace is unchanged at 3,272 events, 177 rational
temporaries, 24 reductions, 116 GCDs, 903 `Real` constructions, and 40 fused
line intersections: the improvement removes duplicate retained state rather
than moving arithmetic elsewhere. The immediate matched 11-sample,
50-iteration star1024 exact-contour median fell from 12.787 to 12.340 ms. A
more conservative 31-sample run measured 12.291 ms, 2.0% below the preceding
12.548 ms checkpoint. The nine-sample matrix measured ordinary and prepared
exact contours at 12.324 and 12.168 ms, exact regions at 13.596 and 13.407 ms,
and exact loops at 12.997 and 12.798 ms. Cavalier measured 19.669 ms, while
`i_overlay` and `geo` remain ahead at 10.041 and 10.196 ms.

All-feature tests, warnings-as-errors all-target Clippy, and warnings-as-errors
rustdoc passed. The AddressSanitizer `region_boolean` differential fuzz target
completed 8,257 executions at 5,844 coverage points and 18,140 feature edges
without failure; LeakSanitizer alone remained disabled under ptrace. Direct
contour emission no longer materializes retained line parameters, so a compact
determinant event can now replace ordinary parameter `Real`s on that path.
Evidence-bearing boundary-fragment APIs still require exact parameters on demand
and remain the materialization boundary. The broad competitor gate is not met.

The next retained-crossing experiments further narrowed that boundary and were
removed. A fixed-word determinant carrier could not represent every star1024
crossing. Falling back without repeating the broad phase restored the retained
star64 arithmetic trace exactly (3,272 dispatches, 177 temporaries, 24
reductions, 116 GCDs, 903 `Real` constructions, and 40 fused intersections),
but the 11-sample, 50-iteration star1024 median was 12.800 ms, about 4% slower
than the 12.291 ms retained checkpoint. Widening or retaining that carrier
would therefore add live state without removing the eventual parameter
materialization.

An exact point plus each source line's nonconstant dyadic coordinate was a
smaller carrier and ordered crossings without parameters. Reconstructing a
parameter as `(point_axis - start_axis) / (end_axis - start_axis)` is exact,
but complete Boolean output repeated costly rational divisions after the fused
intersection kernel had already computed those parameters. It measured 54.371
ms/iteration. Retaining the eager parameters while lazily constructing public
events reduced that to 14.406 ms, and borrowing those parameters directly
through winding and compact markers reached 14.012 ms. The clean checkpoint
reproduced at 13.473 ms on the same run sequence, so the lazy event sidecar and
indirection were also removed. The existing contiguous normalized event vector
is the faster carrier while selected output still observes ordinary `Real`
parameters.

Finally, the retained profile attributed 15.25% of instructions to Hyperreal's
balanced `u128` GCD. Replacing its tuned quotient/subtraction hybrid with a
remainder-free Stein loop passed all 483 Hyperreal unit tests but raised the
same star1024 median from 13.473 to 14.059 ms. Lower retired instruction count
does not compensate for the longer dependency chain on these determinant
operands. Future work should avoid creating or repeatedly observing parameter
GCD inputs at the event/output boundary rather than replacing the established
native reducer.

A contour-only determinant lane now crosses that boundary without changing the
public intersection APIs or evidence-bearing provenance path. Hyperreal retains
only the two determinant numerators and their shared denominator in a 96-byte
fixed-word carrier. It compares either source parameter by aligned native
cross-products, with an exact arbitrary-precision comparison fallback for
extreme exponent gaps, and reduces a parameter only if an observable API asks
for it. Hypercurve pairs that carrier with the exact point in a lazy event
sidecar. The all-line Boolean crossing index consumes the carrier directly;
compact fragment classification and endpoint-chain assembly consume only exact
points. Crossings outside the fixed kernel retain the eager parameters, and
mixed, curved, overlap, loop-provenance, and evidence-bearing queries retain the
existing exact pipeline. A static layout regression requires the lazy crossing
carrier to be no larger than the eager point event.

The star64 trace fell from 3,272 to 3,116 dispatch events, from 177 to 175
rational temporaries, from 116 to 40 GCD observations, and from 903 to 825
`Real` constructions; reductions remained 24 and all 40 intersections stayed
on exact line kernels. Unlike the rejected point-coordinate ordering prototype,
the trace contains no coordinate canonicalization during crossing sort. A
randomized Hyperreal regression compares both retained parameter orders with
their materialized exact values, and the Hypercurve dense-event regression
materializes the lazy events and proves equality with both eager retained and
arbitrary-precision collectors.

The conservative 31-sample, 50-iteration star1024 region median is 9.819 ms,
20.1% below the retained 12.291 ms checkpoint. In fixed 11-sample runs,
ordinary and prepared contour output measured 8.668 and 8.653 ms, while
prepared region output measured 9.675 ms. The contemporary finite competitors
measured 19.439 ms for Cavalier, 9.954 ms for `i_overlay`, and 10.230 ms for
`geo`, so exact Hypercurve region and contour output lead this large fixture.
The crossover remains incomplete: star64 region/contour output measured about
99 us versus 28--36 us for the finite competitors, and star256 contour output
measured 0.692 ms versus 0.478--0.512 ms. Provenance-bearing loop output remains
eager by design.

Three standalone one-operation star1024 runs peaked at 32,848--32,868 KiB RSS,
about 1.4 MiB above the preceding 31,416 KiB median despite the lazy carrier
not exceeding the eager event's static size. The large-curve latency and exact
arithmetic reductions justify retaining the lane, but lowering process peak
memory remains an explicit follow-up rather than a completed gate. Both full
all-feature suites, warnings-as-errors Clippy, and warnings-as-errors rustdoc
passed. The AddressSanitizer `region_boolean` differential target completed
7,864 executions at 5,863 coverage points and 18,235 feature edges without a
failure; LeakSanitizer alone remained disabled under ptrace.

The next checkpoint extends the retained determinant lane instead of
materializing parameters when a crossing exceeds the native carrier. Hyperreal
now retains up to four fixed limbs per determinant component, compares
wide/wide and wide/native parameters with exact fixed-limb cross-products, and
constructs the exact point with the existing checked stack accumulator. The
uncommon 128-byte wide carrier is boxed; packing the dominant native carrier
reduced it from 96 to 80 bytes. Boxing the already-uncommon eager parameter pair
at the same enum boundary reduced the complete lazy crossing event from 224 to
192 bytes, versus 224 bytes for the eager point event. Randomized wide dyadic
crossings check both reconstructed coordinates and retained parameter ordering
against expanded arbitrary-precision arithmetic.

The star64 trace is now 2,823 dispatch events, 135 rational temporaries, 12
reductions, 12 GCD observations, and 755 `Real` constructions. In a 21-sample,
500-iteration release run, region/contour output measured 78.044/76.726
us/iteration and prepared region/contour output measured 75.347/74.972
us/iteration. The finite competitors measured 27.433 us for Cavalier, 34.420 us
for `i_overlay`, and 35.872 us for `geo`; the small-fixture crossover therefore
remains open. Across 100 selected ordinary star64 operations plus fixture
validation, heaptrack allocations fell from 108,153 at the preceding checkpoint
to 71,271, while temporary allocations fell from 4,513 to 1,153. In addition to
the wide carrier, compact split data now stores its common single-marker case
inline rather than allocating a separate marker vector.

In fixed 11-sample, 500-iteration runs, star256 region/contour output measured
0.723/0.593 ms, with prepared contour output at 0.588 ms; Cavalier,
`i_overlay`, and `geo` measured 0.480, 0.507, and 0.516 ms. In a 21-sample,
50-iteration star1024 run, region/contour output measured 9.667/8.475 ms and
prepared region/contour output measured 9.686/8.523 ms. The corresponding
finite competitors measured 19.280, 10.047, and 10.161 ms, so exact Hypercurve
still leads all three on both large exact output lanes. Three standalone
one-operation star1024 runs peaked at
32,972--33,076 KiB RSS (33,048 KiB median), 188 KiB above the preceding 32,860
KiB median. Both all-feature suites, warnings-as-errors Clippy, and
warnings-as-errors rustdoc passed. With LeakSanitizer disabled because ptrace
prevents it from starting, the AddressSanitizer `region_boolean` differential
target completed 7,991 executions at 5,881 coverage points and 18,384 feature
edges without a failure.

The next checkpoint compacts the immutable native geometry rather than changing
its arithmetic. `Point2` now owns exact coordinates through one shared `Arc`;
clones and endpoint-chain identities reuse that allocation while preserving
`Send + Sync`. `CircularArc2` moves its geometry into the `Rc` allocation that
already held its lazy exact facts, so an arc clone shares both geometry and
certificates. A source `LineSeg2` lazily retains one fragment support for all of
its children. Consuming reversal drops that oriented cache, and fragments which
already carry a source support continue to reuse it directly. On 64-bit targets,
`Point2`, `LineSeg2`, `CircularArc2`, `Segment2`, and the compact split marker
fell from 104, 232, 376, 376, and 152 bytes to 8, 48, 8, 48, and 56 bytes.
Static layout regressions, shared-coordinate/cache tests, and a reversal
orientation regression protect those boundaries.

The star64 arithmetic trace is exactly unchanged at 2,823 dispatch events, 135
rational temporaries, 12 reductions, 12 GCD observations, 755 `Real`
constructions, and 40 fused line intersections. The current CPU profile reduces
`memmove` from 10.65% at the preceding inline-geometry checkpoint to 1.33%;
the previously visible per-source fragment-support allocator is no longer a
top-level sample. Across 100 selected ordinary star64 operations plus fixture
validation, heaptrack records 68,828 allocations and 1,154 temporaries, versus
71,271 and 1,153 at the preceding checkpoint. The line-support cache removes
8,267 allocations from the otherwise-identical compact-point candidate. Peak
tracked heap fell from 838.92 to 703.89 KiB.

In the fixed 21-sample, 500-iteration star64 matrix, ordinary region/contour
output measured 65.328/65.431 us per iteration and prepared region/contour
output measured 64.289/63.286 us, versus 78.044/76.726 and 75.347/74.972 us at
the preceding checkpoint. Provenance-bearing ordinary/prepared loop output
measured 119.299/118.905 us. The finite competitors measured 27.760 us for
Cavalier, 34.915 us for `i_overlay`, and 36.078 us for `geo`, so the small
crossover remains open. Arc-only star-loop isolation improved by 9--11%, and a
mixed capsule inward-offset lane improved by 6--10%, showing that the compact
arc carrier is not merely a line-Boolean specialization.

In fixed 11-sample, 500-iteration star256 runs, region/contour output measured
0.655/0.532 ms and prepared contour output measured 0.523 ms. Cavalier,
`i_overlay`, and `geo` measured 0.480, 0.507, and 0.513 ms, leaving exact contour
output close to but still behind the finite implementations at this size. In
the 21-sample, 50-iteration star1024 matrix, region/contour output measured
9.379/8.161 ms and prepared region/contour output measured 9.196/8.055 ms.
Cavalier, `i_overlay`, and `geo` measured 19.607, 10.078, and 10.278 ms, so exact
Hypercurve retains its large-fixture lead. Five standalone one-operation
star1024 runs peaked at 24,016--24,356 KiB RSS (24,284 KiB median), 8,764 KiB
or 26.5% below the preceding 33,048 KiB median.

All-feature tests, warnings-as-errors all-target Clippy, and
warnings-as-errors rustdoc passed. With LeakSanitizer disabled because ptrace
prevents it from starting, the AddressSanitizer `region_boolean` differential
target completed 7,730 executions at 5,940 coverage points and 18,614 feature
edges without failure. Stable Rust cannot const-dereference `Arc` or `Rc`, so
the public `Point2`, `CircularArc2`, native-segment, prepared-segment, and AABB
accessors that traverse these handles are no longer `const fn`; their ordinary
signatures, immutability, exact values, and runtime behavior are unchanged.

The following checkpoint removes duplicated compact-split ownership. The
retained line-crossing index already stores each exact point and optional
materialized source parameter in certified per-segment order, and it remains
alive through fragment classification and output emission. A compact fragment
is now an 8-byte view containing only a `u32` source-segment index and a `u32`
boundary-marker index; a sentinel represents an unsplit source segment. The
previous per-source split allocation, then its contour-local data and marker
arenas, are unnecessary. Selected fragments still materialize ordinary exact
line geometry at the same output boundary.

Endpoint-chain assembly also uses a short-lived hash table keyed only by
process-local shared-point allocation identities. A SplitMix finalizer
scrambles the aligned pointer values without the keyed general-purpose hash
overhead; these keys are internal identities rather than user-supplied
geometry, and `HashMap` still resolves collisions normally. Two alternating
41-sample, 1,000-iteration star64 contour runs measured 54.1--54.2 us with the
identity hasher and 56.3--57.5 us with the standard hasher.

The paired release matrices below compare the preceding compact-native-geometry
checkpoint with the retained crossing-index view. Star64 used 21 samples of
500 iterations, star256 used 21 samples of 200 iterations, and star1024 used
11 samples of 20 iterations.

| Workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| star64 region / contours | 67.161 / 65.261 us | 55.696 / 54.590 us | 17.1% / 16.4% faster |
| star64 prepared region / contours | 63.118 / 62.805 us | 52.010 / 51.546 us | 17.6% / 17.9% faster |
| star64 ordinary / prepared loops | 116.824 / 114.927 us | 108.701 / 104.826 us | 7.0% / 8.8% faster |
| star256 region / contours | 0.653 / 0.529 ms | 0.582 / 0.457 ms | 11.0% / 13.5% faster |
| star1024 region / contours | 9.163 / 8.030 ms | 8.770 / 7.501 ms | 4.3% / 6.6% faster |
| star1024 ordinary / prepared loops | 13.158 / 13.316 ms | 11.997 / 11.773 ms | 8.8% / 11.6% faster |

Exact Hypercurve contour output now measures 0.457 ms at star256, ahead of
Cavalier at 0.482 ms, `geo` at 0.524 ms, and `i_overlay` at 0.540 ms in this
run. At star1024, exact region/contour output measures 8.770/7.501 ms, versus
19.691 ms for Cavalier, 10.058 ms for `i_overlay`, and 10.448 ms for `geo`.
The star64 crossover remains open: exact contour output is 54.590 us, versus
27.414, 34.123, and 35.904 us respectively.

Across 100 selected ordinary star64 contour operations plus fixture validation,
heaptrack records 59,096 allocations and 1,052 temporaries, versus 68,828 and
1,154 at the preceding checkpoint. Peak tracked heap is effectively unchanged
at 697.47 KiB versus 703.89 KiB. Eleven paired standalone star1024 runs measured
24,080 KiB median RSS versus 24,132 KiB for the preceding binary. The exact
trace also reflects the eliminated parameter copies: star64 falls from 2,823
to 2,819 dispatch events, 135 to 131 rational temporaries, and 755 to 751
`Real` constructions; reductions and GCD observations remain 12 each.
The full all-feature test suite, warnings-as-errors all-target Clippy,
warnings-as-errors rustdoc, and all-feature bench compilation pass. With
LeakSanitizer disabled under ptrace, the AddressSanitizer `region_boolean`
differential target completed 10,000 executions at 5,901 coverage points and
18,616 feature edges without failure.

The next event-collector checkpoint packs each retained proper-crossing
candidate's two `u16` segment indices into one `u32`. Crossing orientation was
already representable in the existing sub-64-event bitset, so the temporary
record falls from 6 to 4 bytes without moving or weakening a predicate. A
static layout assertion protects that bound. Two paired 31-sample star256
contour runs measured 0.456 versus 0.475 ms and 0.475 versus 0.489 ms, a
2.8--4.0% improvement. A 21-sample star1024 run measured 7.557 versus
7.605 ms, while star64 remained within roughly 1% of the preceding checkpoint.
Heaptrack still records 59,096 allocations, 1,052 temporaries, and 697.47 KiB
peak heap because the change shrinks an existing staging allocation.

Three broader variants were measured and removed. Emitting crossings during
the broad-phase scan avoided one allocation and improved star1024 by about 3%,
but geometric vector growth raised the eleven-run RSS median from 24,040 to
24,432 KiB; the two-stage collector intentionally keeps its exactly sized
retained output. A lazy exact-f64 interval tree raised star1024 to 8.060 ms,
6.7% slower than the packed linear sweep. Replacing endpoint hashing with a
sorted flat index raised star64 by about 2% and star1024 by about 2.5%.

The next cross-stack checkpoint removes a full-width temporary from
Hyperreal's exact dyadic product accumulator. Fixed-stack determinant,
parameter-ordering, and affine-point products are now shifted directly into
their destination limbs, with carry propagation stopping as soon as the carry
does. The six-limb admission boundary and arbitrary-precision fallback are
unchanged.

Matched contour-only trials measured star64 at 53.849 versus 55.065 us,
star256 at 448.589 versus 467.143 us, and star1024 at 7.203 versus 7.550 ms:
2.2%, 4.0%, and 4.6% faster. Follow-up full matrices showed gains across
ordinary and prepared region, contour, and loop outputs after isolated noisy
rows were rerun: dedicated star64 prepared-loop trials measured 102.027 versus
103.476 us, and star256 ordinary-region trials measured 568.358 versus 580.775
us. In the final absolute comparison, exact contours measured 52.623 us at
star64, 441.384 us at star256, and 7.039 ms at star1024. The corresponding
competitor rows were 27.729/34.924/36.712 us, 492.026/514.954/530.687 us, and
20.281/10.135/10.351 ms for Cavalier, `i_overlay`, and `geo`. Exact contour
output therefore retains the star256 and star1024 lead; the star64 crossover
remains open.

The 500-operation star1024 profile reduced exact accumulator self-time from
17.46% to 12.64%. Heaptrack remains exactly 59,096 allocations and 697.47 KiB
peak heap in the 100-operation star64 contour workload. Eleven standalone
star1024 processes measured 23,928 KiB median RSS versus 24,172 KiB for the
preceding binary, with normal process-layout variance. Hyperreal's 561-test
all-feature suite and Hypercurve's complete all-feature suite, strict Clippy,
warning-denied rustdoc, and a 10,000-run AddressSanitizer region-Boolean
campaign (5,902 coverage points and 18,712 feature edges) pass.

The next exact-ordering checkpoint specializes retained compact line parameters.
Each quotient comparison now multiplies its two `u128` magnitudes into four
fixed limbs, compares the product bit lengths plus their dyadic exponents, and
only when those totals tie compares lazily normalized limbs from most to least
significant. This is the exact cross-product order: it neither converts through
binary64 nor materializes a `BigUint`. Wide and mixed events retain their
existing arbitrary-precision paths.

Applying the larger comparator to every sort improved star1024 but regressed
star64 by 1--3% through instruction-layout pressure. The crossing index
therefore selects it only for certified sets containing at least 1,024 events;
smaller inputs keep the preceding compact accumulator. Two alternating paired
41/31/21-sample contour runs left star64 and star256 neutral and moved star1024
to 6.765--6.948 ms from 7.219--7.316 ms, a 5--6% gain. In the final full
matrix, exact contour output measured 52.727 us at star64, 446.860 us at
star256, and 6.932 ms at star1024. The corresponding finite competitor rows
were 27.603/34.323/36.519 us, 485.112/511.131/519.842 us, and
20.359/10.193/10.312 ms for Cavalier, `i_overlay`, and `geo`. Exact Hypercurve
therefore extends its star256 and star1024 lead; the star64 crossover remains
open. Dedicated reruns also found ordinary/prepared full-region output faster
and provenance-bearing loop output neutral within run noise.

The 500-operation star1024 profile moves exact accumulator self-time from
12.60% to 6.07%; the new fixed-product comparator accounts for 6.63%, and the
remaining accumulator work constructs final exact points. Heaptrack remains
exactly 59,096 allocations with 697.48 KiB peak heap for 100 selected star64
contour operations. Eleven paired star1024 processes measured 24,024 KiB median
RSS versus 23,912 KiB for the preceding binary, within normal layout variance
and with no retained allocation added.

Three broader variants were removed. A product-bit-bound prefilter made star64
about 3% slower and did not improve larger cases. Eagerly normalizing two
`u128` halves reduced generated code but made star1024 about 1--2% slower
because most comparisons decide after the first lazy `u64` limb. Selecting the
fixed-product path at all sizes preserved the large gain but paid its
instruction-locality cost on small contours. A 20,000-case `BigUint` oracle
covers both parameter coordinates, signs, and shifts through 2,047. Both
complete all-feature suites, warnings-as-errors Clippy and rustdoc, and the
10,000-run AddressSanitizer differential Boolean campaign pass; the fuzzer
finished at 5,906 coverage points and 18,772 feature edges.

The following crossing-index checkpoint separates the dense integer key from
the exact local key. Large certified crossing arrays are first grouped by
source-segment index using the allocation-free unstable integer sort. The
already-required segment-offset vector then identifies independent parameter
slices. Groups of at most 16 crossings use one exact insertion pass that both
locates each value and rejects equality; larger groups retain `sort_unstable`
and a separate adjacent certificate, preserving \(O(k \log k)\) behavior for a
pathological segment crossed many times.

Two alternating 21-sample, 30-iteration star1024 contour trials measured
6.391--6.427 ms after grouping versus 6.815--6.842 ms at the normalized-product
checkpoint, another 5.7--6.6% improvement. Repeated star64 and star256 trials
remain neutral because they stay below the 1,024-event crossover. In the
complete star1024 matrix, ordinary/prepared exact contours measured 6.813/6.705
ms, versus 20.301 ms for Cavalier, 10.188 ms for `i_overlay`, and 10.086 ms for
`geo`.

The 500-operation profile reduces normalized-comparator self-time from 6.63%
at the preceding checkpoint to 3.72%; final exact point construction leaves
5.27% in the shared dyadic accumulator. Heaptrack records exactly 1,104,312
allocations, 2,192 temporaries, and 16.58 MiB peak heap for both binaries across
ten star1024 contour operations. A corrected in-place counting-bucket prototype
improved the preceding checkpoint by only 1--2% and required an additional
segment-sized cursor allocation, so the faster zero-allocation grouped sort was
retained instead.

Direct tests cover shuffled segment groups, exact local order, duplicates, and
the bounded dense-group fallback. The complete all-feature suite, strict
Clippy, and warning-denied rustdoc pass. The 10,000-run AddressSanitizer
differential Boolean campaign completed without failure at 5,912 coverage
points and 18,797 feature edges.

The following broad-phase checkpoint eliminates repeated expired-prefix visits
without retaining another index. Each existing four-byte minimum-x order entry
now packs its segment index in the low 16 bits and the segment supplying the
greatest maximum x in its prefix in the high 16 bits. A binary search over
those nondecreasing prefix maxima skips every box whose maximum x is strictly
left of the current source box. Touching boundaries remain candidates, and all
coordinates in this cache remain lossless binary64 dyadics; exact segment
predicates still decide every surviving pair.

For the star64, star256, and star1024 fixtures, the skipped expired prefix
removes 1,330 of 2,116, 22,110 of 33,804, and 356,634 of 540,592 ordered box
visits respectively. Alternating fixed-iteration star1024 contour trials moved
from 6.46--6.50 ms medians to 6.28 ms, a 2.8--3.3% improvement; star64 improved
about 2% and star256 remained neutral within run noise. In the follow-up full
star1024 matrix, ordinary/prepared exact contours measured 6.169/6.099 ms,
versus 19.344 ms for Cavalier, 10.131 ms for `i_overlay`, and 10.044 ms for
`geo`.

The collector's self-time in the frame-pointer profile fell from 11.47% to
7.97%. In-place packing preserves the preceding trace exactly: ten star1024
contour operations still record 1,104,312 allocations, 2,192 temporaries, and
16.58 MiB peak heap. Direct tests cover a changing prefix maximum, strict
left-of rejection, boundary retention, packed order, and equality with the
unreserved exact collector. The complete all-feature suite, strict Clippy, and
warning-denied rustdoc pass. The 10,000-run AddressSanitizer differential
Boolean campaign completed without failure at 5,924 coverage points and 18,872
feature edges.

The next cross-stack predicate checkpoint reuses the fixed affine line through
each source segment's entire candidate suffix. Hyperreal's prepared filter now
retains its already-certified direction and evaluates both retained exact-dyadic
binary64 query points together. The second line direction remains lazy, so a
first-line same-side separation still exits before doing that work. Its
aggregate determinant bound also makes separate product and result
classifications redundant: a normal scaled bound dominates absolute subnormal
rounding, while non-normal magnitudes still fall through to the unchanged exact
filters.

Two alternating 21-sample star1024 contour comparisons measured
5.996--6.121 ms versus 6.115--6.251 ms at the preceding prefix-sweep
checkpoint, about 2% faster. Star64 remained neutral within run noise and
star256 improved about 2%. In the complete star1024 matrix, ordinary/prepared
exact contours measured 5.878/5.856 ms, versus 19.807 ms for Cavalier,
10.233 ms for `i_overlay`, and 10.604 ms for `geo`. The ordinary four-segment
rectangle-union contour path also improved from 5.471 to 5.367 us.

The reuse is stack-only. Heaptrack remains exactly 1,104,312 allocations,
2,192 temporaries, and 16.58 MiB peak heap across ten star1024 contour
operations. Direct tests compare retained pair queries with one-shot
certificates, cover direction overflow and subnormal-boundary fallback, and
retain equality with the unreserved exact event collector. Both complete
all-feature suites, strict Clippy, and warning-denied rustdoc pass. The
10,000-run AddressSanitizer differential Boolean campaign completed without
failure at 5,892 coverage points and 18,786 feature edges.

The next exact-point checkpoint prepares each source segment's compact dyadic
endpoint words and exact delta once for its A-major candidate group. Compact
and wide determinant plans reuse that first line while still deriving the
second line, all three exact determinants, and both rational coordinates per
crossing. A source line outside the fixed-word envelope immediately returns to
the unchanged exact collector, so the optimization neither widens an
approximate predicate nor narrows supported geometry.

Two alternating 21-sample star1024 contour trials measured
5.733--5.737 ms versus 5.865--5.880 ms at the preceding predicate-reuse
checkpoint, another 2.2--2.5% improvement. Star64 measured 53.155 us versus
53.560 us, and a reversed 41-sample star256 rerun measured 0.423 ms versus
0.434 ms. Ordinary rectangle contours measured 5.339 us versus 5.487 us.

The complete star1024 comparison measured ordinary exact contours at
5.816 ms; a dedicated prepared-contour rerun measured 5.863 ms. The competitor
rows were 19.590 ms for Cavalier, 10.316 ms for `i_overlay`, and 10.275 ms for
`geo`. Heaptrack remains exactly 1,104,312 allocations, 2,192 temporaries, and
16.58 MiB peak heap across ten contour operations.

Hyperreal's compact and wide randomized exact-arithmetic oracles now compare
one-shot and prepared parameters and points for every admitted case. The
retained collector equality test covers the downstream grouping and fallback.
Both complete all-feature suites, strict Clippy, and warning-denied rustdoc
pass. The 10,000-run AddressSanitizer differential Boolean campaign completed
without failure at 5,892 coverage points and 18,825 feature edges.

The next point-construction checkpoint consumes the exact finite binary64
endpoints already reconstructed by the line AABB cache. Hyperreal decodes
their IEEE-754 sign, significand, and exponent directly into normalized dyadic
words, avoiding four retained-rational canonicalization and magnitude probes
per crossing. The compact/wide determinant plans and every exact fallback are
otherwise unchanged.

Two alternating 21-sample star1024 contour comparisons measured
5.634 and 5.542 ms versus 5.769 and 5.686 ms at the prepared-rational
checkpoint, a 2.3--2.5% improvement. Seven-run counters over 320 fixed
iterations reduced cycles from 8.247 to 8.080 billion, instructions from
26.274 to 25.969 billion, and branches from 4.443 to 4.345 billion. Star64
measured 51.242 us versus 52.424 us; star256 measured 0.416 ms versus
0.435 ms.

The complete star1024 matrix measured ordinary/prepared exact contours at
5.656/5.445 ms, versus 19.809 ms for Cavalier, 10.139 ms for `i_overlay`, and
10.074 ms for `geo`. The 16.58 MiB peak and per-operation allocations are
unchanged. Heaptrack records one extra 240-byte process-startup temporary, so
the ten-operation process totals are 1,104,313 allocations and 2,193
temporaries instead of 1,104,312 and 2,192.

The retained collector still matches the unreserved exact sweep. Hyperreal
also compares direct and canonical dyadic words over 20,000 random IEEE-754
patterns, runs the direct compact path through the 512-case crossing oracle,
and covers a wide direct determinant plus non-finite and oversized fallback.
Both complete all-feature suites, strict Clippy, and warning-denied rustdoc
pass. The 10,000-run AddressSanitizer differential Boolean campaign completed
without failure at 5,891 coverage points and 18,881 feature edges.

The next exact-arithmetic checkpoint specializes the two-product sums used by
compact line determinants and affine point numerators. Checked `u128`
multiplication, alignment, signed summation, and normalization handle the
common binary64 envelope directly; any overflow or shift miss reruns the
unchanged 384-bit stack accumulator.

Two same-layout alternating 21-sample star1024 contour comparisons measured
5.575 and 5.653 ms versus 5.732 and 5.736 ms, improving 2.7% and 1.4%.
Seven-run counters over 320 iterations reduced instructions from 25.969 to
25.392 billion, branches from 4.345 to 4.152 billion, and branch misses from
23.52 to 21.04 million; cycles were neutral within system noise. Reversed
star64 trials improved 2.7--3.0%, and ordinary rectangle contours improved
from 5.768 to 5.223 us.

Replacing the const-generic loop with the explicit fixed two-term shape then
reduced a 31-sample star1024 contour trial from 5.550 to 5.403 ms. Seven-run
counters fell from 8.119 to 7.792 billion cycles and from 25.392 to
25.190 billion instructions. Final star64 and star256 trials measured
49.806 us and 0.392 ms; rectangle contours measured 5.306 us.

The complete final star1024 matrix measured ordinary/prepared exact contours
at 5.661/5.376 ms, with the ordinary row noisier than its dedicated trial.
Competitors measured 19.857 ms for Cavalier, 10.119 ms for `i_overlay`, and
10.117 ms for `geo`. Heaptrack remains 1,104,313 allocations, 2,193
temporaries, and 16.58 MiB peak heap across ten operations.

Hyperreal's 20,000-case native-versus-stack oracle covers admitted results and
checked overflow deferrals; the existing compact/wide crossing oracles and
retained collector equality test cover integration. Both complete all-feature
suites, strict Clippy, and warning-denied rustdoc pass. The 10,000-run
AddressSanitizer differential Boolean campaign completed without failure at
5,891 coverage points and 18,933 feature edges.

The next point-storage checkpoint removes eager rational materialization from
proper line crossings that only need a retained point. Hyperreal now returns
the two fixed-stack affine numerators and their shared denominator as a compact
exact carrier. `Point2` retains that carrier behind the same one-word shared
handle used by ordinary points and materializes its two public `Real`
coordinates once, on demand. Low pointer bits distinguish the ordinary,
compact, and wide shared payloads; compile-time alignment checks, matching
`Arc` clone/drop dispatch, stable `OnceLock` storage, and cross-thread tests
protect the ownership boundary. Ordinary point payloads remain exactly two
`Real` values (96 bytes), so the broad public point API does not pay for the
line-only optimization.

This changes storage, not geometry: exact crossing parameters, ordering,
fallbacks, point equality, and public `x`/`y` results are unchanged. Randomized
compact and wide arithmetic oracles compare deferred materialization with the
eager path, while retained-event tests cover downstream grouping and fallback.

The fixed star workloads show the scaling effect. Star64 exact contours fell
from 49.806 to 35.327 us, star256 from 0.392 to 0.308 ms, and the complete
star1024 matrix measured ordinary/prepared exact contours at 3.948/3.886 ms.
The same star1024 run measured 19.455 ms for Cavalier, 10.033 ms for
`i_overlay`, and 10.075 ms for `geo`, making the exact contour row about 2.5
times faster than the nearest finite competitor on this polygon workload.
Ordinary exact regions measured 5.027 ms and prepared regions 5.281 ms;
complete loop-producing rows measured 11.129/11.049 ms. Rectangle contours
remained effectively flat at 5.390--5.404 us versus 5.306 us.

Across ten star1024 contour operations, heaptrack allocations fell from
1,104,313 to 464,773 (57.9%) while the 2,193 temporary peak and 16.58 MiB peak
heap were unchanged. Seven counter runs over 320 iterations fell from 7.792 to
5.854 billion cycles, 25.190 to 19.254 billion instructions, and 4.152 to
2.994 billion branches. The remaining polygon profile is led by event
collection, support relations, and normalized parameter comparison rather than
point rational construction.

The complete default and all-feature suites, strict default/all-feature
Clippy, warning-denied rustdoc, fuzz-target builds, and the native demo suite
pass. The post-change AddressSanitizer `region_boolean` differential campaign
completed 10,000 executions without failure at 6,025 coverage points and
19,382 feature edges.

This is a line-overlay scaling checkpoint, not the endpoint of the Hypercurve
audit. The next selection is based on large complex polynomial/rational
Bézier, arc, B-spline/NURBS, offset, arrangement, and pathological-region
profiles across the whole public API. The general `CurveRegion2` pipeline and
the `LineArc` accelerator remain until those mixed-curve workloads meet the
same exactness, capacity, and competitive performance gates.

## Large complex-curve scaling checkpoint

The next whole-API pass added parameterized 64/256/1024-scale lanes for
arbitrary-degree rational Béziers, B-spline/NURBS decomposition, rational and
polynomial arrangement, arc paths, and curved-region containment. These lanes
are isolated with `HYPERCURVE_BENCH_*` environment variables so one operation
can be profiled without timing unrelated benchmark setup.

Three shared algorithm changes dominate the result:

- Boehm insertion now grows one control slot and updates only its affected
  window in reverse. Exact knot multiplicity and insertion-span searches use
  binary partitions. A randomized repeated-knot oracle compares both searches
  with complete scans.
- Retained Bézier overlap preparation caches conservative control hulls and
  uses an exact-certified x sweep for sparse pairs. Control-hull separation is
  attempted before degree-aligned same-image algebra, and tangent traversal
  builds adjacency and predecessor counts in one pass.
- Bernstein/power conversion now uses in-place forward differences and
  arbitrary-precision binomials, removing the former `u64` degree ceiling and
  quadratic Pascal-triangle storage. High-degree point evaluation stays in
  Bernstein form instead of retaining exponentially large power coefficients.
  Homogeneous subdivision uses Hyperreal's exact two-lane aggregate, and a
  linear control-net certificate avoids constructing a doubled-degree
  derivative merely to prove obvious monotonicity.

Same-machine release measurements were:

| Exact workload | Before | After |
| --- | ---: | ---: |
| 1024-control NURBS cold Bézier decomposition | 800.3 ms | 13.1 ms |
| 256-curve retained overlap workflow | 721 ms | 82.5 ms |
| 1024-curve retained overlap workflow, before/after exact x sweep | 2.054 s | 711 ms |
| 256-control rational Bézier midpoint split | 3.215 s | 13.5 ms |
| 1024-control rational Bézier midpoint split | 1.205 s / 567 MiB isolated peak at the preceding in-place checkpoint | 325.7 ms / 7.0 MiB |
| 1024-control rational Bézier point evaluation after removing the degree blocker | 430.4 ms / 1.44 GiB aggregate peak with retained power basis | 10.3 ms / 9.0 MiB isolated peak |
| 1024-arc `CurveRegion2` containment without `LineArcRegion2` | `Uncertain(Ordering)`; then 300.9 ms after the first completeness fix | decided `Inside` in 4.15 ms |

The rational point evaluator still reuses a power basis if another algebraic
API already retained one. Otherwise degree-above-256 evaluation uses an exact
linear Bernstein recurrence with constant auxiliary state. An independent
varying-weight test compares it coordinate-for-coordinate with homogeneous de
Casteljau replay. Arbitrary-degree offset conversion has the matching
power-to-Bernstein fix.

The arc result does not call the native line/arc accelerator. Irrational-weight
quadratic contacts first use the represented exact quadratic solver, while
exact-rational polynomials retain their algebraic-parameter carrier. Ray replay
checks every contact, including tangencies, for zero projection before winding;
an inconclusive optional point-incidence precheck therefore falls through
without weakening boundary detection. Conservative control-hull tests reject
irrelevant fragments and cast in both directions, which is especially
important for a query near one end of a thousand-arc path.

```bash
HYPERCURVE_BENCH_NURBS_ONLY=1 HYPERCURVE_BENCH_NURBS_CONTROLS=1024 \
  HYPERCURVE_BENCH_NURBS_ITERATIONS=1 cargo bench --bench bspline
HYPERCURVE_BENCH_RATIONAL_ONLY=1 HYPERCURVE_BENCH_RATIONAL_CONTROLS=1024 \
  HYPERCURVE_BENCH_RATIONAL_ITERATIONS=1 cargo bench --bench rational_bezier
HYPERCURVE_BENCH_ARC_ONLY=1 HYPERCURVE_BENCH_ARC_COUNT=1024 \
  HYPERCURVE_BENCH_ARC_ITERATIONS=1 cargo bench --bench arc
HYPERCURVE_BENCH_ARRANGEMENT_CURVES=1024 \
  HYPERCURVE_BENCH_ARRANGEMENT_ITERATIONS=1 cargo bench --bench bezier_arrangement
```

The current `bspline` harness checks one native fragment per nonempty span
on the large cold run. Its warm midpoint timing includes an exact comparison
of both coordinates against a de Boor reference prepared before timing.
Earlier warm runs converted the x coordinate to binary64 for a checksum.
The fixed-size cubic workload labeled `owned_native_subcurves` now
materializes an owned vector of native curves. Its predecessor repeated
the unified fragment query. Treat these as different timed workloads.

At this checkpoint the all-family pathological cell remained an explicit next
target. It prepared 84 candidate pairs in about 659 ms and blocked Boolean
selection on a `RationalQuadraticBezier` `RealSign` classification, while its
exact line/arc projection decided all four operations in about 1.4 ms. The arc
containment fix removed one instance of that blocker class without yet closing
the mixed-region gap.

### Exact endpoint adjacency indexing

The next arrangement profile showed that traversal still compared every
fragment end with every fragment start, even though exact-rational endpoints
provide a canonical hash key. Materialized, branch-free, tangent-ordered, and
retained tangent traversal now build one start index once the graph reaches 16
fragments. Retained traversal combines exact coordinate buckets with topology
vertex buckets: two carried vertex identifiers remain authoritative, while a
missing identifier still falls through to exact coordinate equality.

This is a candidate scheduler only. Every selected pair still passes through
the existing exact equality predicate. Symbolic or algebraic endpoints are
kept in an unkeyed bucket and compared wherever they could equal a keyed
endpoint; an entirely unkeyed query retains the complete scan. The
large-exact-rational case therefore changes from a quadratic candidate scan to
linear indexing plus actual endpoint multiplicity, without approximating a
coordinate or rejecting a supported representation. End keys are created only
for the current query instead of being retained in a second graph-sized array.
Graphs below the measured crossover retain the allocation-free complete scan.

Same-machine release A/B measurements against commit `6065ecd` were:

| Exact arrangement workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| 256-curve materialized tangent traversal | 4.229 ms | 0.728 ms | 82.8% faster |
| 256-curve complete retained-overlap workflow | 79.781 ms | 66.814 ms | 16.3% faster |
| 1024-curve materialized tangent traversal | 113.818 ms | 4.928 ms | 95.7% faster |
| 1024-curve complete retained-overlap workflow | 682.674 ms | 283.142 ms | 58.5% faster |

The 256-curve after values are medians of three 30-iteration runs. The
1024-curve rows are sequential three-iteration runs of the baseline and
optimized binaries. Tiny three-curve tangent-order sentinels remain at their
previous complete-scan timings. The arrangement integration suite includes a
16-fragment symbolic-endpoint case so the indexed crossover cannot silently
drop unkeyed equality candidates.

### Retained exact overlap classification

The next retained-workflow profile showed the same exact overlap scan being
rebuilt by evidence inspection, duplicate consumption, linear refinement, and
the refined traversal. A graph now retains the complete certified-policy
classification after its first scan. The retained value includes uncertainty
as well as decided evidence, so reuse cannot turn an undecided predicate into a
decision. Other policies continue to scan independently. Graph equality and
debug output remain functions of fragments alone, while clones preserve the
cache because their fragment indices and exact geometry are unchanged.
Overlap-evidence clones share their immutable record vector.

When an exact overlap scan produces no split boundaries, linear and rational
refinement now preserve the graph directly and emit one exact unit-range
provenance record per fragment. This avoids rebuilding every fragment,
resorting `[0, 1]` boundaries, and then rescanning the identical refined graph.
Nonempty overlap split sets still run the complete existing construction and
validation path.

Same-machine release A/B measurements against commit `95e10c5`, with 1,024
curves and 20 iterations, were:

| Exact arrangement workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| Materialized tangent traversal | 4.251 ms/iter | 3.848 ms/iter | 9.5% faster |
| Complete retained-overlap workflow | 280.502 ms/iter | 17.750 ms/iter | 93.7% faster |
| Reversed overlap cancellation | 217.594 us/iter | 20.244 us/iter | 90.7% faster |

A separate one-iteration run, which includes the cold classification, reduced
the complete workflow from 302.255 to 95.639 ms. In the isolated scan lane the
first 1,024-curve classification took 55.115 ms and immediate retained access
took 60 ns. The tangent row confirms that retaining overlap evidence does not
regress the endpoint index. Relative to the original 682.674 ms arrangement
checkpoint, the repeated complete workflow is cumulatively 97.4% faster.

The benchmark supports isolated profiling through
`HYPERCURVE_BENCH_ARRANGEMENT_GROUP`: `overlap-scan`,
`cold-splitting-overlap`, `tangent-order`, and `full-overlap`. With no group it
retains the complete original benchmark sequence.

### Retained all-family Boolean topology

The all-family pathological cell now decides every exact Boolean operation,
but its rational-quadratic algebraic split endpoints exposed another retained-
proof bottleneck. One endpoint image was constructed independently for both
adjacent fragments, and the public split-materialization validator rebuilt it
again. Each of the four Boolean operations then rebuilt the same events,
splits, representative-point locations, and endpoint images. Generated graph
and region carriers replayed the public endpoint-provenance validators yet
again.

Algebraic endpoint images are now one-word clone-shared immutable handles.
Generated split boundaries construct each image once, while the public split,
arrangement, loop, and region constructors retain their complete forged-
evidence validation. The private Boolean pipeline transfers the proof from
sorted split construction through arrangement traversal into its output region.
Its operation-independent contact topology, split fragments, and exact
inside/outside/boundary classifications are retained once and shared by union,
intersection, difference, and XOR.

The one-cell release benchmark against commit `dc0e884` changed as follows:

| Exact all-family workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| Prepare and materialize all four `CurveRegion2` Booleans | 4.315 s | 551.721 ms | 87.2% faster |
| Candidate pairs / decided operations | 9 / 4 | 9 / 4 | unchanged |

The after value is the median of three complete process runs; all runs produced
the same six-boundary checksum with no blocker. One instrumented run separated
42.7 ms of pair preparation from operation times of 341.3 ms, 0.315 ms,
0.340 ms, and 155.1 ms. The first union includes construction of the shared
topology; intersection and difference then consume it directly, while XOR
retains more boundary and still performs the larger tangent traversal. The
exact polyline projection measured 0.646 ms in the matched median run, so
native all-family parity remains an optimization target rather than a completed
claim.

### Loop-wide exact Boolean classification

The retained topology profile after commit `a19a50a` showed three kinds of
operation-independent proof being recomputed eagerly:

- tangent ordering constructed algebraic squared norms and cross products
  before checking whether certified coordinate enclosures already decided
  their signs;
- every rational algebraic split endpoint constructed second- and
  third-derivative images even though only a same-tangent branch needs them;
- every split fragment independently ran a complete exact point-in-region ray
  classification, despite the retained contact topology already proving where
  a regular boundary crossing changes inside/outside state.

Arrangement traversal now has a sign-only exact enclosure route while the
public evidence API still constructs and returns represented scalar roots.
Private refined rational splits retain point and first-derivative evidence and
reconstruct higher derivatives from their retained source only at an actual
same-tangent tie. Public endpoint constructors remain eager. Exact fragment
classification starts once per connected boundary loop, remains unchanged
across ordinary authored vertices, and toggles only across a unique strict-
interior contact whose algebraic tangent cross is certified nonzero. Tangencies,
multi-contact vertices, and overlap endpoints conservatively run the full
classifier.

The algebraic parameter certificate is also a one-word clone-shared immutable
handle. Decided rational-root reconstruction, including a decided irrational
result, is retained across parameter clones and certified interval refinement;
uncertain policy-dependent results are not cached.

The same one-cell all-family release workload changed as follows:

| Exact all-family workload | `a19a50a` | Current | Change |
| --- | ---: | ---: | ---: |
| Prepare and materialize all four `CurveRegion2` Booleans | 551.721 ms | 126.015 ms | 77.2% faster |
| Exact representative-point classifications / split fragments | 48 / 48 | 2 / 48 | 95.8% fewer |
| Candidate pairs / decided operations / checksum | 9 / 4 / 6 | 9 / 4 / 6 | unchanged |

The current value is the median of three complete process runs. Its median
pair preparation was 43.486 ms; operation times were 80.907 ms, 0.218 ms,
0.212 ms, and 0.879 ms. The matched exact polyline projection median was
0.525 ms. This checkpoint is 97.1% faster than the earlier 4.315 s all-family
baseline, but the remaining roughly 240x native gap still gates removal of the
embedded line/arc accelerator. The next profile frontier is split endpoint
point/tangent rational-image construction and initial retained-pair
preparation.

### Lazy retained algebraic endpoint evidence

The next frame-pointer profile attributed 59.7% of the complete workload to
refined split construction. Rational point and derivative image resultants
accounted for 43.7% of the process even though most endpoint coordinates were
used only to reconnect fragments whose exact topology vertex identities were
already retained. Refined splitting also spent about one third of the complete
run trying to reconstruct nonlinear algebraic roots as represented rationals
before putting the irrational roots back into algebraic carriers.

Private rational split endpoints now retain the source curve, algebraic
parameter, and policy, and construct point or first-derivative images on first
observation. Public endpoint constructors and public `is_transformed`
observation remain eager and validate the same exact evidence. Retained
arrangement traversal treats its internal topology vertex identity as the
primary connectivity certificate; exact coordinate keys remain the fallback
for public or untagged fragments. Tangents are reconstructed from the retained
source only at a genuine multi-successor branch or at a unique contact whose
transversality proof is needed for loop-wide classification. Reversal carries
the derivative source and applies the existing odd-derivative sign rule.

The private Boolean split path also leaves nonlinear algebraic roots
algebraic. It no longer pays an exhaustive rational-root reconstruction merely
to discover that an intersection parameter is irrational. Public split APIs
retain their existing promotion behavior, including exact materialization of
represented nonlinear rational roots. Rational point and derivative image
results are clone-shared one-word handles and are cached with their algebraic
parameter. General rational and rational-quadratic caches remain distinct
because the two public curve families intentionally expose different
coefficient certificates for the same affine derivative.

The same one-cell all-family release workload changed as follows:

| Exact all-family workload | Previous | Current | Change |
| --- | ---: | ---: | ---: |
| Prepare and materialize all four `CurveRegion2` Booleans | 126.015 ms | 85.632 ms | 32.0% faster |
| First complete union, including shared-topology construction | 80.907 ms | 37.256 ms | 53.9% faster |
| Exact representative-point classifications / split fragments | 2 / 48 | 2 / 48 | unchanged |
| Candidate pairs / decided operations / checksum | 9 / 4 / 6 | 9 / 4 / 6 | unchanged |

The current value is the median of three sequential complete process runs
(88.625, 85.632, and 81.441 ms). Pair preparation remained around 43--47 ms;
the other three operations were each below 1 ms. The matched exact polyline
projection median was 0.525 ms, leaving a roughly 163x complete native gap.
Relative to the earlier 4.315 s all-family baseline, the cumulative reduction
is 98.0%.

The post-change profile puts initial retained-pair preparation at 50.4% and
the two required algebraic contact-tangent constructions at 34.0%; refined
split construction is down to 4.9%. These are the next exact-work frontiers,
and the native line/arc accelerator therefore remains justified. All feature
and default test matrices, strict all-feature Clippy, warning-denied rustdoc,
library and UI WASM builds, and UI tests/Clippy passed. Six AddressSanitizer
fuzz targets covering algebraic parameters, algebraic images, split
materialization, arrangement, retained regions, and region Booleans completed
at least 1,000 executions without a library failure. The image campaign found
and corrected an overstrong fuzz assertion: a positive rational denominator
does not imply that an irrational coordinate image is monotone enough to
transform, so `XImageFailed` or `YImageFailed` remains valid exact evidence.

### Retained simple-crossing certificates

The implicit-conic intersection route already isolates the roots of the
cleared exact substitution polynomial. A simple root of that polynomial,
together with the route's nonsingular conic frame and certified nonzero
rational denominators, proves that the two affine curve images are transverse.
That proof is now retained on rational-Bezier and top-level curve contacts.
Multiple roots and undecided multiplicity remain on the existing exact tangent
fallback; a degree-elevated tangent-line regression verifies that they are not
misclassified.

Curved-region topology consumes the retained proof in two places. It toggles
the loop-wide inside/outside classification without constructing algebraic
tangent coordinate images. For Boolean arrangement traversal, the already
retained before/after region classifications and filled-side orientation
recover the sign of the tangent cross product. Fragment reversal then supplies
the remaining direction signs needed by the existing half-turn ordering.
Only a unique strict-interior two-carrier crossing uses this shortcut; all
tangencies, overlaps, multi-contact vertices, and incomplete local
classifications retain tangent-order fallback. Start vertices are indexed once,
so the shortcut adds linear rather than quadratic graph work.

The same one-cell all-family release workload changed as follows:

| Exact all-family workload | Previous | Current | Change |
| --- | ---: | ---: | ---: |
| Prepare and materialize all four `CurveRegion2` Booleans | 85.632 ms | 55.178 ms | 35.6% faster |
| First complete union, including shared-topology construction | 37.256 ms | 9.657 ms | 74.1% faster |
| Exact representative-point classifications / split fragments | 2 / 48 | 2 / 48 | unchanged |
| Candidate pairs / decided operations / checksum | 9 / 4 / 6 | 9 / 4 / 6 | unchanged |

The current values are medians of five sequential complete process runs. The
complete runs were 55.178, 58.821, 55.089, 57.498, and 54.230 ms; median pair
preparation was 44.420 ms. Median operation times were 9.657, 0.226, 0.228,
and 0.460 ms for union, intersection, difference, and XOR. The matched exact
polyline projection median was 0.484 ms, leaving a roughly 114x complete native
gap. Relative to the earlier 4.315 s all-family baseline, the cumulative
reduction is 98.7%.

The fresh frame-pointer profile no longer shows algebraic contact-tangent
construction as a material frontier. About four fifths of measured wall time
is now pair preparation, with exact rational normalization dominating self
cycles; initial topology construction accounts for most of the remainder.
The native line/arc accelerator therefore remains justified. Complete default
and all-feature tests, strict all-feature Clippy, warning-denied rustdoc,
library and UI WASM builds, and the 32-test UI suite passed. Seven
AddressSanitizer campaigns covering algebraic parameters and images, split
materialization, tangent ordering, arrangements, retained regions, and region
Booleans completed at least 1,000 executions without a finding.

### Batched square-free contact certification

The retained crossing proof initially classified every isolated contact root
independently. Algebraic roots of one implicit substitution share the same
defining polynomial, so this repeated the exact derivative construction and
`gcd(P, P')` calculation for every root. Multiplicity classification now
builds that square-free evidence once per polynomial. A constant GCD certifies
the whole batch as simple; if repeated roots exist, one Sturm sequence for the
repeated factor is reused across the disjoint root isolators. Represented roots
still validate the polynomial and derivative directly, and any undecidable
GCD, sign, or interval count remains uncertified.

A controlled release comparison rebuilt the committed and batched sources
against the same dependency state. On the one-cell all-family workload, ten
`perf stat` process runs reduced exact benchmark instructions from 653,107,010
to 650,584,843 (0.39%). Median complete Boolean time fell from 52.778 ms to
52.030 ms (1.42%), while median pair preparation fell from 42.168 ms to
41.783 ms (0.91%). All runs retained 9 candidate pairs, 48 fragments, 2 exact
point classifications, 4 decided operations, and checksum 6. The optimization
does not change the roughly two-orders-of-magnitude gap to the exact polyline
projection, so the native line/arc accelerator remains justified. Focused
AddressSanitizer campaigns completed 1,000 algebraic-parameter executions and
2,509 region-Boolean corpus executions without a library finding.

### Modular rejection of irrational parameter roots

Exact root isolation promotes represented rational roots before returning its
ordered parameter set. For an irrational root, the former path refined its
Sturm isolator until the rational-root-theorem denominator bound made continued
fraction reconstruction unique, only to replay and reject the candidate. This
was useful work for rational roots but dominated implicit conic intersection
preparation when every contact parameter was irrational.

The rational-coefficient polynomial is already cleared to a primitive integer
polynomial to derive that denominator bound. Root isolation now reduces those
integer coefficients modulo a fixed set of small primes. For any prime that
does not divide the primitive leading coefficient, a reduced rational root
would have an invertible denominator and therefore appear as a finite-field
root. A single rootless reduction is consequently an exact proof that the
polynomial has no rational root. Polynomials that survive every tested prime
run the unchanged bounded reconstruction and exact replay. The resulting
denominator decision is also shared by all isolated roots of one polynomial.

A controlled ten-run `perf stat` comparison against commit `abc2169`, using
the same dependency build, reduced instructions from 650,584,843 to
409,730,483 (37.0%). Median instrumented complete Boolean time fell from
52.030 ms to 33.939 ms (34.8%), and median pair preparation fell from
41.783 ms to 23.361 ms (44.1%). Five ordinary release runs had a 32.513 ms
complete median and a 22.445 ms preparation median; the exact polyline
projection median was 0.440 ms. Every run retained 9 candidate pairs,
48 fragments, 2 exact point classifications, 4 decided operations, and
checksum 6. The remaining roughly 74x native gap still justifies the line/arc
accelerator. Complete default and all-feature tests, strict all-feature
Clippy, warning-denied rustdoc, and the library WASM build passed. Focused
AddressSanitizer campaigns completed 1,000 algebraic-parameter executions and
2,509 region-Boolean corpus executions without a finding.

The [December storage and work audit](../../docs/research/feature-tradeoffs.md#rational-root-reconstruction-27-december-2026)
keeps the same prime fields. The shared scale preserves all coefficient
slots for sign enclosures. The sieve additionally divides out common
integer content before testing a prime. Square-free projection now
charges the bisections after isolation as well. The earlier Boolean
timings above predate these changes.

### Lazy alternate contact-point evidence

Implicit-conic contact replay asks the conic operand for exact point evidence
first and uses the general rational operand only when that construction cannot
complete. The implementation expressed this priority with `Option::or`, whose
argument is eager, so both algebraic point images and their resultant
determinants were constructed even when the first was retained. Replay now
evaluates the alternate operand only after a missing first result. The selected
public evidence and fallback order are unchanged.

A controlled ten-run `perf stat` comparison against commit `fa10383` reduced
instructions from 409,730,483 to 383,444,180 (6.42%). Median instrumented
complete Boolean time fell from 33.939 ms to 30.804 ms (9.24%), and median
pair preparation fell from 23.361 ms to 20.410 ms (12.6%). Five ordinary
release runs had a 30.524 ms complete median, a 20.414 ms preparation median,
and a 0.428 ms exact-polyline projection median. All topology counts and the
six-boundary checksum remained unchanged; the resulting roughly 71x native
gap still retains the line/arc accelerator. The complete all-feature test
matrix, strict all-feature Clippy, warning-denied rustdoc, and a 2,509-run
AddressSanitizer region-Boolean campaign passed.

### Adaptive conic-parameter isolation

Mapping an implicit conic contact back to the conic's parameter requires a
monotone rational image of the other curve's algebraic parameter. The former
path bisected every source isolator eight times before attempting that proof.
Those extra bisections can help difficult maps, but most contacts need much
less separation. The mapping now tries two certified bisections first and
escalates through four and the original eight only when the exact rational
image remains undecided. Exact parameters still take the single direct path.
No approximate parameter or sampled fallback is introduced.

A controlled ten-run `perf stat` comparison against commit `6cb7ed9` reduced
instructions from 383,444,180 to 320,660,631 (16.4%). Median instrumented
complete Boolean time fell from 30.804 ms to 28.137 ms (8.66%), and median
pair preparation fell from 20.410 ms to 18.095 ms (11.3%). Every run retained
9 candidate pairs, 48 fragments, 2 exact point classifications, 4 decided
operations, and checksum 6. A zero-refinement control correctly remained
undecided on the same workload, while the escalating path preserves the former
eight-step certification budget for such inputs. Five ordinary release runs
had a 26.628 ms complete median, a 16.830 ms preparation median, and a
0.442 ms exact-polyline projection median. The remaining roughly 60x native
gap still justifies the line/arc accelerator. Complete default and all-feature
tests, strict all-feature Clippy, warning-denied rustdoc, the library WASM
build, and a 2,509-run AddressSanitizer region-Boolean campaign passed.

### Primitive integer rational-image elimination

Algebraic rational images were feeding exact fractional coefficients directly
into every sampled Sylvester determinant. A resultant's roots are invariant
when either input polynomial is multiplied by a nonzero constant, so
Hypersolve now clears the source polynomial to primitive integers and clears
the rational map's numerator and denominator with one shared primitive integer
scale. The original rational map still supplies its denominator-domain proof
and exact interval endpoints. Hyperreal also provides a checked exactly
divisible integer quotient for Bareiss' fraction-free recurrence, with the
former general exact division retained as fallback.

The combined cross-crate change reduced ten-run instructions from 320,660,631
to 189,533,986 (40.9%). Denominator clearing accounted for the first reduction
to 229,530,874, checked integer Bareiss division reached 192,745,230, and
primitive content removal supplied the remainder. Five ordinary release runs
had an 18.154 ms complete median, a 9.016 ms preparation median, and a
0.429 ms exact-polyline projection median. Every run retained 9 candidate
pairs, 48 fragments, 2 exact point classifications, 4 decided operations, and
checksum 6. The remaining roughly 42x native gap still justifies the line/arc
accelerator. Complete all-feature tests, strict all-feature Clippy,
warning-denied rustdoc, the release library WASM build, and a 2,509-run
AddressSanitizer region-Boolean campaign passed.

### Integer-scaled images and adaptive split refinement

The sibling polynomial-image path still formed fractional Sylvester matrices,
and every sampled resultant path reconstructed its power basis with rational
Lagrange divisions. Hypersolve now normalizes polynomial, rational, and binary
algebraic inputs to primitive integers. It interpolates their integer
resultant samples through forward differences while retaining one harmless
common factorial scale, then removes content once. Polynomial images scale the
symbolic image variable together with the mapped coefficients, while rational
images retain one shared numerator/denominator scale, so neither transformation
changes the represented algebraic value.

Split-carrier construction also no longer refines every algebraic boundary
eight times before attempting exact materialization. It first tries one
certified refinement step, then escalates through two, four, and the original
eight whenever the complete split, endpoint-image, or topology-vertex replay
does not succeed. Successful evidence is still exact, and difficult inputs
retain the former proof budget and final error behavior.

Primitive polynomial-image relations reduced ten-run instructions from
189,533,986 to 176,631,590, and shared integer-scaled interpolation reached
165,927,095. Adaptive carrier refinement then reached 151,620,313: 20.0% below
the preceding committed checkpoint and 52.7% below the 320,660,631 adaptive
conic-image baseline. Eleven ordinary release runs had a 14.994 ms complete
median, an 8.682 ms preparation median, and a 0.427 ms exact-polyline
projection median. Every run retained 9 candidate pairs, 48 fragments, 2 exact
point classifications, 4 decided operations, and checksum 6. The remaining
roughly 35x native gap still justifies the line/arc accelerator. Complete
all-feature tests, strict all-feature Clippy, warning-denied rustdoc, the
release library WASM build, and a 2,509-run AddressSanitizer region-Boolean
campaign passed.

### Fused integer Bareiss updates

Primitive integer Sylvester matrices still passed every Bareiss recurrence
through three separate rational operations: two products, a subtraction, and
then the checked quotient. Hyperreal now provides one checked integer
cross-difference quotient, and Hypersolve uses it across determinant, dense,
multi-right-hand-side, and sparse elimination. The operation constructs only
the signed integer cross difference and its exactly divisible quotient.
Fractional operands and any failed divisibility proof retain the former general
exact `Real` fallback.

Ten-run instructions fell from 151,620,313 to 131,393,603 (13.3%), or 59.0%
below the 320,660,631 adaptive conic-image baseline. Eleven ordinary release
runs had a 12.985 ms complete median, a 7.844 ms preparation median, and a
0.407 ms exact-polyline projection median. Every run retained 9 candidate
pairs, 48 fragments, 2 exact point classifications, 4 decided operations, and
checksum 6. The remaining roughly 32x native gap still retains the line/arc
accelerator.
The complete all-feature suite, strict all-target Clippy, warning-denied
rustdoc, and release WASM library build passed. A 2,509-run AddressSanitizer
region-Boolean campaign completed without failure at 5,894 coverage points and
19,170 feature edges; LeakSanitizer alone remained disabled under ptrace.

### Retained algebraic-root refinement

Each curved split boundary previously re-entered Hypersolve's general isolated-
root refinement API. That correctly rebuilt a square-free polynomial and Sturm
sequence, but Hypercurve had already certified the defining polynomial and
singleton interval. Algebraic parameters now retain one successful Sturm
sequence across clones, carry the isolation-time sequence directly into every
root produced by that pass, and bisect through Hypercurve's existing certified
singleton refinement. A represented midpoint root is still promoted exactly;
uncertain work retains the original isolator.

Refined intervals share the source root's private identity. `same_value` uses
that identity as an exact certificate when topology maps a refined split back
to its original event. Structural `PartialEq` deliberately remains unchanged,
preserving its transitivity for independently constructed equal isolators.
Square-free and repeated-root regressions compare three local refinement steps
with the former Hypersolve reference, prove the interval changed, and prove
clone-shared value identity and Sturm retention.

The same-clean-tree Callgrind A/B fell from 126,924,875 to 91,848,172
instructions (27.6%). The final ten-run median was 91,844,448 instructions,
30.1% below the preceding 131,393,603 checkpoint and 71.4% below the
320,660,631 adaptive conic-image baseline. Eleven ordinary runs had a 9.517 ms
complete median, a 6.354 ms preparation median, and a 0.392 ms exact-polyline
projection median. Every run retained 9 candidate pairs, 48 fragments, 2 exact
point classifications, 4 decided operations, and checksum 6.

Clean matched Heaptrack runs fell from 155,590 to 138,889 allocations (10.7%)
and from 11,438 to 9,916 temporary allocations (13.3%); peak heap fell from
2.06 to 2.00 MiB. In the final repeated frame-pointer profile, pair
intersection preparation accounts for 41.6%, resultant construction 20.3%,
split carriers 15.6%, and remaining Sturm construction 6.4%. The roughly 24x
native projection gap still retains the line/arc accelerator.
The complete all-feature and no-default suites, strict all-target Clippy,
warning-denied rustdoc, and release WASM library build passed. The requested
2,509-run AddressSanitizer region-Boolean campaign completed without failure
at 5,897 coverage points and 19,162 feature edges; LeakSanitizer alone remained
disabled under ptrace.

### Sign-certified odd-root refinement

A singleton algebraic isolator whose defining polynomial has opposite nonzero
signs at its endpoints contains an odd-multiplicity root. Exact midpoint
evaluation therefore selects the unique sign-changing child without a Sturm
count. Hypercurve now tries that continuous-polynomial certificate before its
retained Sturm fallback. Midpoint roots still promote to represented exact
parameters, while equal endpoint signs, undecided signs, and even-multiplicity
roots retain the former path.

The repeated-root reference regression now exercises both branches: the simple
quadratic refines three times without constructing a Sturm sequence, while its
squared companion reuses one retained sequence and matches Hypersolve's
square-free reference interval exactly.

The final ten-run instruction median fell from 91,844,448 to 85,201,993 (7.2%),
73.4% below the 320,660,631 adaptive conic-image baseline. Eleven ordinary
runs had an 8.606 ms complete median, a 6.084 ms preparation median, and a
0.390 ms exact-polyline projection median. Every run retained 9 candidate
pairs, 48 fragments, 2 exact point classifications, 4 decided operations, and
checksum 6. Heaptrack fell from 138,889 to 133,767 allocations, from 9,916 to
9,677 temporary allocations, and from 2.00 to 1.92 MiB peak heap. The remaining
roughly 22x projection gap still retains the line/arc accelerator.

The complete all-feature and no-default-feature suites, warning-denied Clippy
and rustdoc, formatting, and the release WASM library build passed. The
requested AddressSanitizer region-Boolean fuzz replay completed all 2,509 runs
at 5,893 coverage points and 19,169 feature edges; LeakSanitizer alone remained
disabled under ptrace.

### Quotient-ring algebraic image resultants

Hypersolve now handles affine and linear-fractional algebraic images through
its exact Mobius substitution. General polynomial and rational maps construct
the numerator and denominator multiplication matrices once in `Q[x] / (P)`,
clear them with one shared scale, and interpolate exact relation norms from
`deg(P)`-dimensional Bareiss determinants. This replaces repeated six- or
seven-dimensional Sylvester determinants with four-dimensional determinants
for the sentinel's quartic parameter evidence. The defining polynomial changes
only by a nonzero global scale; a generated test compares the new samples with
the retained Sylvester fallback for cubic sources and quadratic-over-linear
maps.

The ten-run instruction median fell from 85,201,993 to 79,151,572 (7.1%),
75.3% below the original 320,660,631 baseline. Eleven ordinary runs had an
8.625 ms complete median, a 6.272 ms preparation median, and a 0.393 ms
exact-polyline projection median. All runs retained 9 candidate pairs,
48 fragments, 2 exact point classifications, 4 decided operations, no
blockers, and checksum 6. Heaptrack fell from 133,767 to 119,861 allocations
and from 9,677 to 7,949 temporary allocations; measured peak heap moved from
1.92 to 1.97 MiB. The roughly 22x projection gap still retains the line/arc
accelerator.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied Clippy and rustdoc, and release WASM library
builds passed. The requested AddressSanitizer region-Boolean fuzz replay
completed at 2,512 executions with 5,897 coverage points and 19,158 feature
edges; LeakSanitizer alone remained disabled under ptrace.

### Fraction-free quotient reduction

Hypersolve's quotient-basis construction now pseudo-reduces primitive integer
source and map polynomials without rational division. Scaling every quotient
column by the same fixed power of the source leading coefficient preserves the
numerator/denominator norm samples up to one common nonzero factor. The
nonmonic and interpolation-degree-cancellation regressions exercise that
invariant; unsupported coefficient forms retain the Sylvester fallback.

The ten-run instruction median fell from 79,151,572 to 78,335,067 (1.0%),
75.6% below the original baseline. Eleven ordinary runs had an 8.458 ms
complete median, a 6.073 ms preparation median, and a 0.430 ms exact-polyline
projection median. Every run retained the same 9 candidate pairs, 48
fragments, 2 classifications, 4 decided operations, no blockers, and checksum
6. Heaptrack fell from 119,861 to 116,469 allocations and from 7,949 to 6,834
temporary allocations while peak heap remained 1.97 MiB.

The complete Hypersolve and Hypercurve feature matrices, warning-denied Clippy
and rustdoc, formatting, and release WASM library builds passed. The requested
AddressSanitizer region-Boolean fuzz replay completed all 2,509 executions at
5,895 coverage points and 19,157 feature edges; LeakSanitizer alone remained
disabled under ptrace.

### Homogeneous Horner Mobius images

Hypersolve now constructs exact-rational Mobius image polynomials with a
homogeneous Horner recurrence. For inverse linear forms `A(y) = d*y - b` and
`B(y) = a - c*y`, it tracks the growing power of `B` while repeatedly forming
`A*H + p_k*B^j`. This produces the same
`B(y)^n P(A(y) / B(y))` as the retained power-sum construction without
rebuilding every pair of powers. A dedicated two-diagonal convolution handles
the known-linear multipliers. Non-exact-rational coefficients keep the former
general `Real` path.

A fixed degree-five regression and generated degree-zero-through-five
exact-rational cases compare both construction schedules directly. On the
one-cell all-family exact Boolean sentinel, the ten-run instruction median
fell from 78,335,067 to 77,532,932 (1.0%), 75.8% below the original
320,660,631 baseline. The specialized linear convolution contributed a further
0.10% reduction from the generic Horner version. Eleven ordinary runs had an
8.593 ms complete median, a 6.437 ms preparation median, and a 0.409 ms
exact-polyline projection median. Heaptrack recorded 115,778 allocations,
6,834 temporary allocations, 1.96 MiB peak heap, and 13.01 MiB peak RSS.
Every run retained 9 candidate pairs, 48 fragments, 2 classifications,
4 decided operations, no blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and release
WASM library builds passed. The requested AddressSanitizer region-Boolean fuzz
replay completed all 2,509 executions at 5,895 coverage points and 19,165
feature edges; LeakSanitizer alone remained disabled under ptrace.

### Two-observation rational linear caches

Hyperreal no longer treats an ownership clone by itself as proof that the same
exact sum or directed difference will recur. A first arithmetic observation
records the existing compact reuse fact, a second admits a bounded cache
entry, and later calls reuse it. Existing product or linear caches remain
immediate evidence. The known-repeat dense self-dot path explicitly primes its
sum intermediates, preserving its retained-result behavior.

This policy fits Hypercurve's immutable carriers: coefficient and endpoint
values are often cloned into several owners but paired only once during
elimination, root isolation, area construction, or topology replay. Hyperreal's
matched fresh-but-cloned scalar sentinels improved add from 111.87 to 93.85 ns
(16.1%) and subtract from 116.40 to 97.04 ns (17.1%); retained and fresh
unshared controls did not regress.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 77,532,932 to 76,301,712 (1.6%), 76.2% below the original
320,660,631 baseline. Heaptrack allocations fell from 115,778 to 114,193,
allocations beneath `retain_linear` from 7,971 to 3,718, and peak heap from
1.96 to 1.53 MiB. Temporary allocations measured 6,833 and peak RSS was
12.60 MiB. Eleven ordinary runs had an 8.840 ms complete median, a 6.630 ms
preparation median, and a 0.376 ms exact-polyline projection median. All runs
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and release WASM library builds passed. The requested AddressSanitizer
region-Boolean fuzz replay completed all 2,509 executions at 5,903 coverage
points and 19,183 feature edges; LeakSanitizer alone remained disabled under
ptrace.

### Flat integer quotient determinants

Hypersolve's quotient-ring image path now evaluates each already-flat
exact-integer multiplication matrix with a private flat Bareiss kernel. It
avoids rebuilding nested `Real` rows and constructing the public determinant
report for every interpolation sample. The recurrence retains Hyperreal's
checked exact integer cross-difference quotient. A failed shape check or exact
division returns `None`, preserving the established Sylvester-resultant
fallback.

Fixed zero-, one-, two-, and three-dimensional cases plus generated
four-by-four integer matrices compare the flat result with the public
report-bearing determinant. The existing generated quotient-ring/Sylvester
comparison continues to cover the caller. On the one-cell all-family exact
Boolean sentinel, the ten-run instruction median fell from 76,301,712 to
74,732,427 (2.1%), 76.7% below the original 320,660,631 baseline.

Heaptrack allocations fell from 114,193 to 112,178; temporary allocations
remained 6,833, peak heap remained 1.53 MiB, and peak RSS was 12.51 MiB.
Eleven ordinary runs had an 8.004 ms complete median, a 5.749 ms preparation
median, and a 0.379 ms exact-polyline projection median. Every run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations,
no blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and release
WASM library builds passed. The requested AddressSanitizer region-Boolean fuzz
replay completed all 2,509 executions at 5,890 coverage points and 19,156
feature edges; LeakSanitizer alone remained disabled under ptrace.

### Fused integer quotient samples

Hyperreal now provides a checked exact integer scaled difference that computes
`a - b*k` directly from integer magnitudes and a signed machine-word scale.
Hypersolve uses it for every flat quotient-ring interpolation entry `N - y*D`,
avoiding a general rational product, reduction, cache admission, and
subtraction. Fractional inputs return `None` and preserve the established
Sylvester-resultant fallback.

Exhaustive small signed cases, fractional rejection, and a 192-bit scalar case
cover the primitive. Fixed and generated determinant/resultant equivalence
continues to cover the caller. Matched fresh 192-bit Criterion sentinels
measured the composed multiply then subtract at 310.13 ns and the fused
operation at 102.50 ns, a 67.0% reduction.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 74,732,427 to 72,782,675 (2.6%), 77.3% below the original
320,660,631 baseline. Heaptrack allocations fell from 112,178 to 108,842 and
temporary allocations from 6,833 to 6,236; peak heap remained 1.53 MiB and
peak RSS was 12.55 MiB. Eleven ordinary runs had a 7.672 ms complete median,
a 5.501 ms preparation median, and a 0.339 ms exact-polyline projection
median. Every run retained 9 candidate pairs, 48 fragments, 2 classifications,
4 decided operations, no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and release WASM library builds passed. The requested AddressSanitizer
region-Boolean fuzz replay completed all 2,509 executions at 5,895 coverage
points and 19,144 feature edges; LeakSanitizer alone remained disabled under
ptrace.

### Unit-divisor Bareiss updates

Hyperreal's checked integer cross-difference quotient now applies the sign and
returns directly when the divisor magnitude is one. All exact-integer and
nonzero-divisor guards remain in force, but the first Bareiss stage no longer
invokes big-integer division. Positive and negative unit-divisor tests
supplement the existing exhaustive signed/divisibility coverage.

A matched fresh 192-bit Criterion sentinel measured the composed
multiply/subtract/divide at 625.27 ns and the fused unit-divisor path at
190.15 ns, a 69.6% reduction. On the one-cell all-family exact Boolean
sentinel, the ten-run instruction median fell from 72,782,675 to 72,479,577
(0.4%), 77.4% below the original 320,660,631 baseline.

Heaptrack allocations fell from 108,842 to 107,461; temporary allocations
remained 6,236, peak heap remained 1.53 MiB, and peak RSS was 12.65 MiB.
Eleven ordinary runs had a 7.552 ms complete median, a 5.446 ms preparation
median, and a 0.353 ms exact-polyline projection median. Every run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations,
no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy and
rustdoc, and release WASM library builds passed. The requested AddressSanitizer
region-Boolean replay completed its 2,509-run budget after 2,513 executions at
5,900 coverage points and 19,165 feature edges; LeakSanitizer alone remained
disabled under ptrace.

### Fused quotient-basis pseudo-reduction

Hypersolve now evaluates every affected pseudo-reduction coefficient as one
checked exact integer cross difference,
`leading*value - source*eliminand`. Only the untouched low-degree prefix is
scaled separately, and a unit source leading coefficient leaves that prefix
unchanged. Shifted relation coefficients are cloned directly instead of being
added to zero. A failed integer check still returns `None` and preserves the
Sylvester-resultant fallback.

The generated quotient-ring/Sylvester property covers the complete schedule.
On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 72,479,577 to 71,182,596 (1.8%), 77.8% below the original
320,660,631 baseline. Heaptrack allocations fell from 107,461 to 105,140;
temporary allocations rose from 6,236 to 6,409, peak heap remained 1.53 MiB,
and peak RSS fell from 12.65 to 12.37 MiB.

Eleven ordinary runs had a 7.446 ms complete median, a 5.430 ms preparation
median, and a 0.343 ms exact-polyline projection median. Every run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations,
no blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and release
WASM library builds passed. The requested AddressSanitizer region-Boolean
replay completed all 2,509 executions at 5,893 coverage points and 19,125
feature edges; LeakSanitizer alone remained disabled under ptrace.

### Single-pass Sturm endpoint validation

Each interval root count formerly evaluated the defining polynomial at both
endpoints to reject endpoint roots, then evaluated it again as the first member
of the Sturm variation scan. The first sequence member is the defining
polynomial in every caller, so the scan now rejects a zero first-member sign
itself and reuses that evaluation for variation counting. Later zero sequence
members retain the standard Sturm skip rule.

Fixed endpoint-root rejection and generated interval-count tests preserve the
carrier boundary. On the one-cell all-family exact Boolean sentinel, the
ten-run instruction median fell from 71,182,596 to 69,867,161 (1.8%), 78.2%
below the original 320,660,631 baseline. Heaptrack allocations fell from
105,140 to 103,004; temporary allocations remained 6,409, peak heap remained
1.53 MiB, and peak RSS measured 12.66 MiB.

Eleven ordinary runs had a 7.038 ms complete median, a 5.052 ms preparation
median, and a 0.334 ms exact-polyline projection median. Every run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations,
no blockers, and checksum 6.

The complete Hypercurve all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and the release WASM library
build passed. The requested AddressSanitizer region-Boolean replay completed
its 2,509-run budget after 2,514 executions at 5,893 coverage points and
19,173 feature edges; LeakSanitizer alone remained disabled under ptrace.

### Carried Sturm boundary variations

Unit-interval root isolation now evaluates each initial boundary's complete
Sturm evidence once and carries the resulting variation counts with every
pending interval. A non-root midpoint is likewise scanned once, then its
variation count is shared by both child intervals. The interval root count is
therefore the carried endpoint difference instead of two repeated sequence
evaluations. A midpoint that is itself a root remains distinguished and is
still returned as an exactly represented parameter.

A fixed partition test compares carried variation differences with independent
interval root counts and checks the exact-midpoint-root case. On the one-cell
all-family exact Boolean sentinel, the ten-run instruction median fell from
69,867,161 to 66,871,601 (4.3%), 79.1% below the original 320,660,631
baseline. Heaptrack allocations fell from 103,004 to 98,658, temporary
allocations from 6,409 to 6,389, peak heap from 1.53 to 1.50 MiB, and peak RSS
from 12.66 to 12.41 MiB.

Eleven ordinary runs had a 6.781 ms complete median, a 4.797 ms preparation
median, and a 0.332 ms exact-polyline projection median. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hypercurve all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and default and no-default release WASM library builds passed. The
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,894
coverage points and 19,157 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Scalar reconstruction and preview

Clones and refinements share the selected root. A completed rational
search can save further refinements, but an attempt skipped because
of symbolic bounds says nothing about the next bracket. A preview
can read an existing scalar. It cannot supply a scalar or close the
search, since even a preview with terminal approximation disabled
can round a nonzero residual to zero.

The linear and quadratic formulas reserve at most two candidate
slots before replay. Refusal stops projection. The
[measurements](../../docs/research/feature-tradeoffs.md#scalar-reconstruction-and-preview-27-december-2026)
separate the cost of native projection from complete unit isolation.

### Algebraic root ownership

A selection stores its bracket separately from the polynomial,
source chart and proof caches. Refining a bracket allocates one
new owner. The old and new brackets share the equation, including
the coefficient storage. A projective change composes the chart
and creates a fresh selection. A certified simplicity proof can
cross that change. A Bernstein sign taken from the approximate
terminal cannot seed such a proof. A later multiplicity request
can use the retained Sturm chain or build one on demand.

The [measurements](../../docs/research/feature-tradeoffs.md#algebraic-root-ownership-27-december-2026)
cover completed isolation and three successive refinements,
with separate runs for reversals and a repeated root.

### Unit Bernstein isolation

The scalar and rational-weight paths use the same stack. During
de Casteljau subdivision the active prefix shrinks in place.
The suffix retains the right edge of the triangle in parameter
order. Copy the left edge into one new net. The weighted case
therefore needs just one new row per level, including the initial
control, plus the outer vector. Each selected bracket keeps its
own copy of the original equation. The
[measurements](../../docs/research/feature-tradeoffs.md#unit-bernstein-isolation-27-december-2026)
include that copy, the root owners and the final ordering step.

### Batch root multiplicity

After isolation, the batch classifier can reuse a retained
simplicity proof for the original equation. If the caller supplies
a factor, the classifier first checks whether deflation preserved
multiplicities. A complete rational replay also gives the orders
of the removed roots. Otherwise a shared GCD with the source
derivative separates repeated from simple selected roots.
The [measurements](../../docs/research/feature-tradeoffs.md#source-root-multiplicity-27-december-2026)
cover classification of already isolated parameters, with
isolation and crossing tests timed separately below.

### Sturm partitions and crossing checks

The isolator borrows sorted boundaries and stores both endpoint
variation counts in each pending cell. On the five-root example
in the [cost review](../../docs/research/feature-tradeoffs.md#sturm-partitions-and-crossing-incidence-27-december-2026),
strict isolation requested 832 fewer bytes. Checking all five
crossings as well took 8.07% longer than the earlier call that
accepted any unique root in the bracket. A rational remainder
of zero proves that the original equation contains the deflated
factor. Other selections may require evaluation at the root.

### Deferred singleton midpoint scans

Root isolation now consumes a certified singleton interval before evaluating
its midpoint's complete Sturm sequence. The retained carrier's rational-root
reconstruction still replays any represented root exactly, including a root at
the midpoint, while an irrational singleton avoids a scan that cannot affect
its already-proved root count. Midpoint Sturm evidence remains mandatory for
intervals that touch represented or unit-domain boundaries and therefore
still require bisection.

The mixed represented/algebraic isolation regression covers the exact
midpoint reconstruction path. On the one-cell all-family exact Boolean
sentinel, the ten-run instruction median fell from 66,871,601 to 66,350,069
(0.78%), 79.3% below the original 320,660,631 baseline. Heaptrack allocations
fell from 98,658 to 97,906 and temporary allocations from 6,389 to 6,367;
peak heap remained 1.50 MiB and peak RSS remained 12.41 MiB.

Eleven ordinary runs had a 6.776 ms complete median, a 4.755 ms preparation
median, and a 0.328 ms exact-polyline projection median. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hypercurve all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and default and no-default release WASM library builds passed. The
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,899
coverage points and 19,170 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Direct polynomial-remainder leading cancellation

Each long-division step chooses its factor from the current and divisor leading
coefficients, so updating the aligned leading slot can only compute exact zero.
Polynomial remainder now updates the strictly lower divisor coefficients and
pops that algebraically canceled slot directly. The next normalization pass
still classifies and removes any additional lower-order cancellation, so
symbolic uncertainty behavior is unchanged.

The fixed and generated Sturm, GCD, root-count, and algebraic-parameter suites
cover the shared remainder kernel. On the one-cell all-family exact Boolean
sentinel, the ten-run instruction median fell from 66,350,069 to 64,966,544
(2.1%), 79.7% below the original 320,660,631 baseline. Heaptrack allocations
fell from 97,906 to 97,195, temporary allocations from 6,367 to 6,331, peak
heap from 1.50 to 1.49 MiB, and peak RSS from 12.41 to 12.39 MiB.

The clean eleven-run ordinary replacement series had a 6.755 ms complete
median, a 4.691 ms preparation median, and a 0.349 ms exact-polyline projection
median. Every measured run retained 9 candidate pairs, 48 fragments, 2
classifications, 4 decided operations, no blockers, and checksum 6.

The complete Hypercurve all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and default and no-default release WASM library builds passed. The requested
AddressSanitizer region-Boolean replay completed after 2,523 executions at
5,896 coverage points and 19,157 feature edges with no finding; LeakSanitizer
alone remained disabled under ptrace.

### Borrowed polynomial divisors and quotient leading cancellation

The private polynomial-remainder kernel now borrows its divisor from the
parameter polynomial, GCD loop, or Sturm sequence. It scans trailing
coefficients in that slice with the same exact zero classifier instead of
cloning and normalizing an owned vector, and divides borrowed leading
coefficients. The coupled Hypersolve quotient-ring multiplication likewise
omits its highest pseudo-reduction update: the chosen quotient coefficient
makes that term identically `leading*eliminand - leading*eliminand`, so it is
assigned exact zero directly. Lower coefficients, integer guards, and the
Sylvester fallback remain unchanged.

The fixed and generated Sturm, GCD, root-count, algebraic-parameter, and
quotient-ring/Sylvester comparisons cover both changes. On the one-cell
all-family exact Boolean sentinel, the ten-run instruction median fell from
64,966,544 to 64,678,125 (0.44%), 79.8% below the original 320,660,631
baseline. Heaptrack allocations fell from 97,195 to 96,817 and temporary
allocations from 6,331 to 6,165; peak heap remained 1.49 MiB and peak RSS
remained 12.39 MiB.

Eleven ordinary runs had a 6.967 ms complete median, a 4.841 ms preparation
median, and a 0.337 ms exact-polyline projection median. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hypersolve and downstream Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy,
all-feature and no-default-feature rustdoc, and default and no-default release
WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 executions at 5,892 coverage points and 19,170 feature
edges with no finding; LeakSanitizer alone remained disabled under ptrace.

### Primitive integer Sturm pseudo-remainders

Rational GCD and Sturm construction now clear each coefficient ratio directly
to primitive `BigInt` values and use division-free pseudo-remainders. Each
elimination step cancels its leading term in place. Because a negative divisor
leading coefficient contributes one sign per step, the kernel corrects that
parity before removing positive integer content; every retained Sturm member
is therefore a positive multiple of the ordinary field remainder and has the
same sign variations. The existing field-remainder kernel remains in place
for value-preserving power-basis reduction and for any symbolic coefficient.

Exact-rational polynomial evaluation now feeds Horner's two terms through
Hyperreal's retained fixed product-sum accumulator. A direct regression
compares the primitive result with field division for fractional inputs,
negative leading coefficients, both step parities, and an exact zero
remainder. The fixed and generated GCD, Sturm, root-count, root-isolation,
algebraic-parameter, and downstream Boolean suites cover the complete
dispatch.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 64,678,125 to 61,647,633 (4.7%), 80.8% below the original
320,660,631 baseline. Root isolation's inclusive profile fell from about
4.52 million to 2.22 million instructions. Heaptrack allocation events rose
from 96,817 to 98,024 and temporary events from 6,165 to 6,461, while peak
heap fell from 1.49 to 1.41 MiB; peak RSS measured 12.45 MiB.

Eleven ordinary runs had a 6.229 ms complete median, a 4.193 ms preparation
median, and a 0.332 ms exact-polyline projection median. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hyperreal, Hypersolve, and Hypercurve all-feature and
no-default-feature suites, formatting, warning-denied all-target Clippy,
all-feature and no-default-feature rustdoc, and default and no-default release
WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 executions at 5,896 coverage points and 19,157 feature
edges with no finding; LeakSanitizer alone remained disabled under ptrace.

### Direct integer quotient resultants and interpolation

Hypersolve's quotient-ring resultant path now converts exact coefficients to
`BigInt` before pseudo-reduction and retains that representation through the
sampled Bareiss determinants. One determinant matrix is overwritten for every
sample, and one quotient-product buffer is reused across columns with reduced
coefficients moved into the multiplication matrix. Exact division remainders
are still checked, and inputs outside the exact integer boundary still select
the existing Sylvester fallback.

Newton interpolation now updates integer forward differences and its
falling-factorial basis in place, uses an arbitrary-size factorial scale, and
removes coefficient content once before constructing output `Real` values.
Algebraic-image callers therefore avoid an immediate duplicate rational
normalization pass. The arbitrary-size scale also removes the former `i64`
factorial ceiling; a degree-22 regression covers that extended exact range.
Fixed and generated determinant, quotient/Sylvester, polynomial-image,
rational-image, and binary algebraic-image suites cover the complete dispatch.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 61,647,633 to 57,499,110 (6.73%), 82.07% below the original
320,660,631 baseline. Heaptrack allocation events fell from 98,024 to 87,084;
temporary events rose from 6,461 to 7,847 as direct integer products are
released promptly, peak heap remained 1.41 MiB, and peak RSS measured
12.51 MiB.

Eleven ordinary runs had a 5.736 ms complete median, a 3.794 ms preparation
median, and a 0.331 ms exact-polyline projection median. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and
supported default and no-default release WASM library builds passed. The
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,899
coverage points and 19,166 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Specialized rational endpoint derivative jets

General rational Bezier endpoint topology formerly evaluated homogeneous
numerator and denominator derivative jets through the full power-basis Horner
recurrence at parameters exactly zero and one. Start jets now select each
factorial-scaled power coefficient directly. End jets retain the same reverse
recurrence and exact addition order while omitting multiplications by one.
Interior derivative evaluation remains on the general Horner path.

A direct regression compares third-order start and end results against the
general evaluator for an unequal-weight cubic. The existing rational tangent
ordering, retained traversal, conic, and higher-derivative suites cover the
downstream use.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 57,499,110 to 56,559,931 (1.63%), 82.36% below the original
320,660,631 baseline. Heaptrack retained 87,084 allocation events and 7,847
temporary events, peak heap remained 1.41 MiB, and peak RSS fell from 12.51 to
12.43 MiB.

Eleven ordinary runs had a 5.732 ms complete median, a 3.910 ms preparation
median, and a 0.312 ms exact-polyline projection median. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
strict Clippy and rustdoc checks, and supported default/no-default WASM library
builds passed. AddressSanitizer region-Boolean replay completed all 2,509
executions at 5,892 coverage points and 19,098 feature edges with no finding;
LeakSanitizer alone remained disabled under ptrace.

### Area-only polynomial Bezier Green integrals

Polynomial quadratic and cubic signed-area queries formerly delegated to the
full area-and-first-moments evaluator, constructing and integrating the
unused `x^2 dy` and `y^2 dx` products. Area-only queries now evaluate the
quadratic and cubic Green integrals directly from grouped control-point cross
products. Prefix area queries reuse the same path after exact subdivision;
the complete moment API and its general power-basis evaluator remain
unchanged.

A direct regression compares both specialized formulas with the complete
moment evaluator. Existing exact area, moment, prefix, fitting, region-role,
and generated Boolean suites cover their public and downstream use.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 56,559,931 to 52,759,597 (6.72%), 83.55% below the original
320,660,631 baseline. Heaptrack allocation events fell from 87,084 to 82,283
and temporary events from 7,847 to 7,829; peak heap fell from 1.41 to 1.37
MiB and peak RSS from 12.43 to 12.21 MiB.

Across twenty-two ordinary runs, the complete median was 5.671 ms,
preparation was 3.768 ms, and exact-polyline projection was 0.368 ms. Every
measured run retained 9 candidate pairs, 48 fragments, 2 classifications, 4
decided operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
strict Clippy and rustdoc checks, and supported default/no-default WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,897 coverage points and 19,144 feature edges with no
finding; LeakSanitizer alone remained disabled under ptrace.

### Source-root-first implicit-conic contact evidence

The implicit-conic intersection route maps each retained source root into the
quadratic conic's parameter space. It formerly constructed the exact contact
point through that newly mapped parameter first, even though the original
root and source curve already define the same certified incidence. Contact
replay now constructs and retains the source-parameter point image first and
keeps the mapped-conic construction as an exact fallback. This also warms the
image cache consumed by later source splitting.

An irrational parabola/line regression verifies that preparation retains the
source point image without constructing the mapped conic image. Existing
implicit-conic order, tangency, algebraic image, split, and Boolean suites
cover the contact and topology semantics.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 52,759,597 to 51,224,737 (2.91%), 84.03% below the original
320,660,631 baseline. Heaptrack allocation events fell from 82,283 to 80,043
and temporary events from 7,829 to 7,562; peak heap fell from 1.37 to 1.35
MiB and peak RSS from 12.21 to 12.17 MiB. Every measured run retained 9
candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
strict Clippy and rustdoc checks, and supported default/no-default WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,897 coverage points and 19,156 feature edges with no
finding; LeakSanitizer alone remained disabled under ptrace.

### Closed-form rational-quadratic endpoint jets

Retained arrangement traversal formerly promoted every rational quadratic to
a general rational Bezier before asking the homogeneous power-basis quotient
recurrence for its endpoint derivatives. Rational quadratics now evaluate
their first three affine derivatives directly from the two endpoint-relative
weight ratios and control-point differences. End traversal uses the same
identity in the reversed parameter and restores the odd-derivative signs. The
zero-denominator and exact-sign decisions remain routed through the active
curve policy.

A direct regression compares first-, second-, and third-order derivatives at
both ends with the general rational evaluator for polynomial, unequal
positive-weight, and unequal negative-weight cases. Existing irrational-conic,
rational same-tangent, retained traversal, and region-Boolean suites cover the
downstream topology use.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 51,224,737 to 49,357,412 (3.65%), 84.61% below the original
320,660,631 baseline. Heaptrack allocation events fell from 80,043 to 76,840
and temporary events from 7,562 to 7,334; peak heap fell from 1.35 to 1.32
MiB and peak RSS from 12.17 to 12.07 MiB. Every measured run retained 9
candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,516 executions at 5,897
coverage points and 19,105 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Single-loop roles and unique conic extrema

A retained region with one boundary loop has containment depth zero by
construction. When no authored role is attached, filled-side classification
now uses that loop's exact nonzero signed-area orientation directly instead of
constructing sample-point nesting evidence. Multi-loop regions retain the full
curved containment classifier, and unsupported or zero-area single loops keep
their existing explicit uncertainty.

Rational-quadratic bounds split one sorted parameter sequence into consecutive
monotone windows. The bounds evaluator formerly sampled each interior split
twice, once as a window end and again as the next window start. It now samples
only non-unit window ends, which visits every interior extremum exactly once.
A focused single-loop regression covers both orientations and verifies that
filled-side classification does not populate nesting bounds; the complete
rational evaluation/bounds and region suites cover the monotone-window change.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 49,357,412 to 48,952,778 (0.82%), 84.73% below the original
320,660,631 baseline. Heaptrack allocation events fell from 76,840 to 76,363
and temporary events from 7,334 to 7,332; peak heap remained 1.32 MiB and peak
RSS fell from 12.07 to 12.02 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,899
coverage points and 19,138 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Representation-aware rational-quadratic point evaluation

Unit-end-weight rational quadratics use a conjugate expression to eliminate a
non-rational middle weight from the affine quotient. That expression formerly
ran for rational middle weights too, where it added a second denominator
product without eliminating anything. Conjugation is now limited to genuinely
non-rational weights. For an exact-rational parameter, the remaining path
evaluates the weighted coordinate and denominator quadratics directly in
power-basis Horner form; non-rational parameters retain the homogeneous
Bernstein evaluator.

A direct unequal-weight regression checks the exact rational midpoint produced
by the power quotient. Existing irrational circular-arc, rational evaluation,
subdivision, bounds, contact, and generated intersection suites cover both the
conjugate and Bernstein fallbacks.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 48,952,778 to 48,246,452 (1.44%), 84.95% below the original
320,660,631 baseline. Heaptrack allocation events fell from 76,363 to 75,087
and temporary events from 7,332 to 7,330; peak heap fell from 1.32 to 1.31 MiB
and peak RSS from 12.02 to 11.96 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,515 executions at 5,893
coverage points and 19,125 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Direct rational-conic quotient derivatives

Rational-quadratic extrema formerly expanded each weighted coordinate
numerator and the homogeneous denominator into power form, multiplied out
`N'D - ND'`, and relied on the cubic terms cancelling. The quotient derivative
is now formed directly from its three quadratic Bernstein controls:
`w0*w1*(p1-p0)`, `w0*w2*(p2-p0)`, and `w1*w2*(p2-p1)`. The x and y solves
share their three weight products and denominator power basis, and finite-root
validation evaluates that denominator with Horner's rule. The general
quadratic root helper also classifies its leading coefficient once instead of
repeating the same exact-zero predicate.

An unequal-weight regression constructs a conic whose x quotient derivative
has the exact root `1/2`. Existing rational bounds, subdivision, conic
intersection, topology, and Boolean suites cover algebraic roots, projective
denominator boundaries, negative weights, and downstream extrema use.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 48,246,452 to 48,079,691 (0.35%), 85.01% below the original
320,660,631 baseline. Heaptrack allocation events fell from 75,087 to 74,759
while temporary events moved from 7,330 to 7,350; peak heap moved from 1.31 to
1.33 MiB and peak RSS from 11.96 to 12.11 MiB. Every measured run retained 9
candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,898
coverage points and 19,154 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Retained polynomial endpoint-tangent evidence

Quadratic and cubic endpoint-tangent construction already computes a
structural zero/nonzero classification from the exact squared norm.
Arrangement endpoint extraction formerly cloned the two `Real` components,
discarded that classification, and immediately rebuilt the same squared norm
to reject zero tangents. Extraction now moves the owned components into the
arrangement vector and carries the structural classification through the
validation boundary. Only structurally unknown and rational-quotient tangents
invoke the policy-driven exact fallback. That fallback also retains its first
squared-norm expression instead of constructing it twice.

A focused regression checks that exact zero and nonzero endpoint tangents keep
their structural evidence through arrangement conversion. Existing
quadratic/cubic branch traversal, zero-tangent rejection, equal-tangent
higher-derivative ordering, rational tangent, and Boolean suites cover the
downstream behavior.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 48,079,691 to 47,834,643 (0.51%), 85.08% below the original
320,660,631 baseline. Heaptrack allocation events fell from 74,759 to 74,515
while temporary events remained 7,350; peak heap remained 1.33 MiB and peak
RSS fell from 12.11 to 11.92 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,514 executions at 5,895
coverage points and 19,124 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Demand-driven arrangement higher-order jets

Retained traversal formerly constructed second- and third-order endpoint
derivatives for every materialized fragment before it knew whether a tangent
tie existed. Boolean topology already supplies certified successors for
crossing branches, so most of those exact quotient and polynomial jets were
never observed. Traversal now builds endpoint points and first tangents first,
constructs adjacency, and checks whether every multi-successor vertex has
usable certified evidence. Higher derivatives are omitted when that evidence
fully determines traversal; if any branch is uncovered, endpoint data is
rebuilt with the original exact higher-order path before comparison. The
ordinary public tangent-order traversal still requests complete jets
immediately.

The deferral applies equally to native polynomial, rational-quadratic, general
rational, and retained algebraic endpoint images. A focused partial-evidence
regression forces the fallback at an equal-tangent quadratic branch and
verifies that it exactly matches ordinary retained tangent traversal. Existing
second-/third-order, rational/algebraic, overlap, and Boolean suites cover the
certified and fallback paths.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 47,834,643 to 45,626,071 (4.62%), 85.77% below the original
320,660,631 baseline. Heaptrack allocation events fell from 74,515 to 71,365
while temporary events remained 7,350; peak heap fell from 1.33 to 1.30 MiB
and peak RSS from 11.92 to 11.69 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,894
coverage points and 19,160 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Direct rational-conic Green numerators

Rational-quadratic signed area formerly expanded the weighted x and y
coordinates into power form, differentiated both, multiplied the two
coordinate/derivative pairs, and subtracted them before their cubic terms
cancelled. The homogeneous Green numerator is now formed directly from its
three quadratic Bernstein controls:
`w0*w1*(P0 cross P1)`, `w0*w2*(P0 cross P2)`, and
`w1*w2*(P1 cross P2)`. Its common factor two cancels the Green integral's
one-half factor before integration. The denominator, affine-boundary
certification, and exact inverse-quadratic integration branches are unchanged.
The now-unused generic polynomial-difference layer was removed.

A focused unequal-weight regression verifies invariance under a uniformly
negative projective weight scale. Existing exact polynomial-equivalence,
irrational quarter-circle, split/reversal, same-sign conic-region, and
projective-boundary tests cover polynomial, elliptic, subdivision, orientation,
and unsupported-denominator behavior.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 45,626,071 to 45,347,329 (0.61%), 85.86% below the original
320,660,631 baseline. Heaptrack allocation events fell from 71,365 to 71,190
and temporary events from 7,350 to 7,342; peak heap fell from 1.30 to 1.28 MiB
while peak RSS moved from 11.69 to 11.78 MiB. Every measured run retained 9
candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, all-feature and no-default-feature rustdoc,
and supported default/no-default release WASM library builds passed.
AddressSanitizer region-Boolean replay completed all 2,509 executions at 5,898
coverage points and 19,135 feature edges with no finding; LeakSanitizer alone
remained disabled under ptrace.

### Target-bounded algebraic rational images

Mapping an algebraic curve-intersection parameter back to a rational-conic
parameter formerly constructed a full exact resultant before checking whether
the mapped root lay in the Bezier parameter domain. The rational-expression
domain check had already produced a conservative exact value enclosure, but
that evidence was only used to certify the denominator. Hypersolve now offers
a target-bounded rational-image transform that returns retained disjointness
evidence before elimination when the enclosure is wholly outside a requested
closed interval. Hypercurve requests `[0, 1]` for conic parameters and keeps
the existing exact construction for overlapping, boundary-touching, or
inconclusive enclosures. Nine of the sentinel's sixteen conic parameter maps
now avoid their unused resultants.

Focused hypersolve regressions cover certified disjointness and ensure that a
boundary-touching enclosure still constructs the represented image. Existing
implicit-conic contact, parameterization-invariance, curved-intersection, and
Boolean suites cover the consuming path and preserve its exact topology.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 45,347,329 to 42,877,040 (5.45%), 86.63% below the original
320,660,631 baseline. Heaptrack allocation events fell from 71,190 to 65,679
and temporary events from 7,342 to 7,008; peak heap remained 1.28 MiB and peak
RSS remained 11.78 MiB. Every measured run retained 9 candidate pairs, 48
fragments, 2 classifications, 4 decided operations, no blockers, and checksum
6.

The complete all-feature and no-default-feature test suites passed in both
hypersolve and hypercurve, together with formatting, warning-denied all-target
Clippy, warning-denied all-feature and no-default-feature rustdoc, and
supported default/no-default release WASM library builds. AddressSanitizer
region-Boolean replay completed all 2,509 executions at 5,897 coverage points
and 19,176 feature edges with no finding; LeakSanitizer alone remained disabled
under ptrace.

### Direct quotient-ring determinant polynomials

Algebraic polynomial and rational images formerly evaluated their quotient-ring
matrix pencil at `degree + 1` integer image values, ran a separate
fraction-free Bareiss determinant for every sample, and interpolated the
resultant polynomial afterward. Hypersolve now expands the determinant of the
linear polynomial matrix directly with an exact subset dynamic program. Each
partial assigns one source-basis row to a distinct column, retains its
permutation sign, and accumulates integer coefficients in ascending image
power. Structurally zero constant or linear matrix entries are skipped. The
result remains the same elimination polynomial up to the shared nonzero scale
introduced by the quotient-ring basis; the existing Sylvester path remains the
fallback when integer matrix construction is unavailable.

A fixed nonmonic cubic-source regression and generated monic cubic cases
evaluate the new coefficient form at every old sample point and compare it
both to the retained flat-Bareiss reference and to independently constructed
Sylvester resultants up to one scale. Existing polynomial-image,
rational-image, algebraic-parameter, curve-intersection, and Boolean suites
cover the two consuming construction paths.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 42,877,040 to 40,252,053 (6.12%), 87.45% below the original
320,660,631 baseline. Heaptrack allocation events fell from 65,679 to 61,157
and temporary events from 7,008 to 5,376; peak heap remained 1.28 MiB and peak
RSS fell from 11.78 to 11.76 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites passed in both
hypersolve and hypercurve, together with formatting, warning-denied all-target
Clippy, warning-denied all-feature and no-default-feature rustdoc, and
supported default/no-default release WASM library builds. AddressSanitizer
region-Boolean replay completed all 2,509 executions at 5,898 coverage points
and 19,139 feature edges with no finding; LeakSanitizer alone remained disabled
under ptrace.

### Lazy polynomial algebraic split endpoints

Refined Boolean splitting already retained rational endpoint images as lazy
first-order source evidence, but polynomial quadratic and cubic boundaries
still constructed algebraic point, tangent, second-derivative, and
third-derivative images immediately. Certified topology usually supplies both
the endpoint vertex and branch successor, leaving every one of those
polynomial images unused. The lazy endpoint carrier now supports all four
Bezier source families. When a topology vertex is present, traversal retains
only the source curve and algebraic parameter. Point, tangent, and
higher-order polynomial images are constructed from that source only if
coordinate fallback or an uncovered tangent branch observes them. Public split
construction and validation retain their eager exact-evidence behavior.

A focused irrational-parameter cubic regression compares lazy point and
tangent observation with the eager endpoint image, then constructs first-,
second-, and third-order derivatives through the retained source and verifies
that every represented vector matches its eager counterpart. Existing partial
certified-successor fallback, algebraic tangent-order, split validation, and
Boolean suites cover demand-driven traversal and source validation.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 40,252,053 to 37,185,392 (7.62%), 88.40% below the original
320,660,631 baseline. Heaptrack allocation events fell from 61,157 to 55,571
and temporary events from 5,376 to 4,764; peak heap fell from 1.28 to 1.15 MiB
and peak RSS from 11.76 to 11.44 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,895 coverage points and 19,155 feature edges with no
finding; LeakSanitizer alone remained disabled under ptrace.

### Loop-local rational-conic area kernels

Exact loop orientation formerly reconstructed the same weight-only
inverse-quadratic integral for every rational-quadratic fragment. Circular-arc
decomposition in particular produces several conics with identical weight
denominators but different geometric cross-product numerators, so each segment
repeated the same exact square root and arctangent construction. Native and
retained Bezier loop accumulation now keep a small local cache keyed by the
exact Bernstein-to-power denominator polynomial. A successfully constructed
inverse-quadratic definite integral is reused only for an exactly equal
denominator; the remaining numerator-dependent rational terms are still
evaluated independently. Standalone segment queries retain the uncached path,
and unsupported or degenerate integral branches are not cached.

A focused regression evaluates two geometrically different conics with equal
weights through both paths, verifies exact equality with their independently
constructed uncached results, and confirms that only one denominator integral
is retained. Existing polynomial/conic area, negative projective scale,
quarter-circle sector, split/reversal, region-orientation, and Boolean suites
cover the consuming loop paths.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 37,185,392 to 36,366,179 (2.20%), 88.66% below the original
320,660,631 baseline. Heaptrack allocation events fell from 55,571 to 53,735
and temporary events from 4,764 to 4,159; peak heap remained 1.15 MiB and peak
RSS moved from 11.44 to 11.45 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,892 coverage points and 19,133 feature edges with no
finding; LeakSanitizer remained disabled under ptrace.

### Cross-operand conic area evidence

Retained Boolean preparation asks both input regions for their exact filled
side before constructing carrier pairs. Similarity-transformed or independently
authored operands commonly preserve rational-conic weights, but each region
formerly owned a separate loop-local area cache. Boolean carrier preparation
now passes one short-lived exact area-integral cache through both orientation
queries. The regions continue to retain only their decided filled-side result;
the shared cache does not become persistent region state and standalone region
queries retain their existing local lifetime.

A focused regression constructs two independent rational-quadratic regions
with equal denominator weights, decides both orientations through one cache,
and verifies that the second region does not add another inverse-quadratic
integral. Existing clone-sharing, transformed-region, filled-side, conic-area,
and Boolean suites cover cached and already-decided operands.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 36,366,179 to 35,910,812 (1.25%), 88.80% below the original
320,660,631 baseline. Together, the two area-kernel checkpoints reduce the
preceding 37,185,392 median by 3.43%. Heaptrack allocation events fell from
53,735 to 52,711 and temporary events from 4,159 to 3,825; peak heap remained
1.15 MiB and peak RSS fell from 11.45 to 11.35 MiB. Every measured run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,895 coverage points and 19,144 feature edges with no
finding; LeakSanitizer remained disabled under ptrace.

### Single-conversion rational Sturm chains

Exact Bezier parameter isolation uses scale-invariant Sturm sequences. For
rational defining polynomials, every pseudo-remainder step formerly converted
both of its already-rational operands back to primitive integer coefficient
vectors. The rational path now clears denominators once, derives and
content-reduces the integer derivative, and builds the complete signed
pseudo-remainder chain in the integer domain. Only the completed chain is
converted back to `Real` coefficients for the existing retained certificate
and point-variation APIs. Nonrational polynomials continue through the
unchanged field-arithmetic fallback.

A focused equivalence regression compares variation and exact-root evidence
from the integer chain with an ordinary field-division Sturm construction for
rational quadratic through quartic polynomials, including sparse, mixed-sign,
fractional, and repeated-root inputs. Existing rational reconstruction,
multiplicity, refinement, algebraic ordering, and five-root isolation suites
cover the downstream certificate consumers.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 35,910,812 to 35,779,537 (0.37%), 88.84% below the original
320,660,631 baseline. Heaptrack allocation events fell from 52,711 to 52,252
and temporary events from 3,825 to 3,759; peak heap remained 1.15 MiB and peak
RSS fell from 11.35 to 11.32 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,899 coverage points and 19,192 feature edges with no
finding; LeakSanitizer remained disabled under ptrace.

### Conservative native-region query hulls

Repeated point classification retains one exact outer box for each native
Bezier boundary loop. These boxes are used only to reject points that are
provably outside a loop; no consumer requires a tight extrema envelope.
Polynomial fragments therefore now contribute their exact control hulls
instead of isolating derivative roots and evaluating interior extrema.
Rational-quadratic fragments take the same route only after certifying that
all homogeneous weights have one nonzero sign, which supplies the rational
Bezier convex-hull guarantee. Mixed-sign conics keep the existing extrema
fallback, and general rational fragments retain their existing certified
same-sign control-hull classifier.

A focused regression uses a cubic whose control hull is strictly wider than
its tight extrema box, verifies that the query bound equals that hull, and
checks exact containment of points across the parameter domain. Existing
native/retained point classification, boundary, nesting, Boolean, rational
projective-denominator, and unified-region bounds suites cover the consuming
queries and the fallback boundary.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 35,779,537 to 33,781,716 (5.58%), 89.47% below the original
320,660,631 baseline. Heaptrack allocation events fell from 52,252 to 49,025
and temporary events from 3,759 to 3,540; peak heap fell from 1.15 to 1.14 MiB
and peak RSS from 11.32 to 11.18 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. The requested 2,509-case AddressSanitizer region-Boolean
replay completed at 5,897 coverage points and 19,147 feature edges with no
finding; LeakSanitizer remained disabled under ptrace.

### Shared quotient-ring source conversion

Algebraic rational images construct numerator and denominator multiplication
matrices in the same quotient ring. Each matrix formerly converted the common
source polynomial from exact rational `Real` coefficients to integer
coefficients independently. The paired construction now performs that source
conversion once, converts each relation separately, and reuses the integer
source for both existing pseudo-reduction passes.

The pseudo-reduction scaling itself remains unchanged. In particular, even a
constant relation must retain the zero high-degree reduction steps because
they apply the source-leading scale shared by the numerator and denominator
matrices when the source polynomial is nonmonic. The algebraic tangent-order
regression exercises this invariant, while the algebraic rational-image and
resultant suites cover the paired construction and downstream root evidence.

On the one-cell all-family exact Boolean sentinel, the ten-run instruction
median fell from 33,781,716 to 33,700,629 (0.24%), 89.49% below the original
320,660,631 baseline. Heaptrack allocation events fell from 49,025 to 48,920;
temporary events remained 3,540, peak heap remained 1.14 MiB, and peak RSS
fell from 11.18 to 11.10 MiB. Every measured run retained 9 candidate pairs,
48 fragments, 2 classifications, 4 decided operations, no blockers, and
checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. The requested `-runs=2509` AddressSanitizer
region-Boolean replay completed with libFuzzer reporting 2,512 executions at
5,896 coverage points and 19,164 feature edges with no finding; LeakSanitizer
remained disabled under ptrace.

### Scale-preserving constant quotient operators

The quotient-ring resultant pads numerator and denominator relations to one
shared degree so that their multiplication matrices carry the same
fraction-free source-leading scale. When one relation is constant, its padded
pseudo-reduction is exactly a diagonal operator: the relation constant times
the source-leading coefficient raised to the shared relation degree. The
constant path now constructs that diagonal directly instead of allocating a
product workspace and visiting zero high-degree coefficients for every
column.

A focused nonmonic regression verifies the retained source-leading power in
the diagonal. This guards the scale that must be shared with the nonconstant
matrix; omitting it changes the represented resultant and breaks downstream
algebraic tangent ordering. The quotient/Sylvester comparison, rational-image
suite, and that tangent-order regression cover the direct operator and its
consumers.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 33,700,629 to 33,658,227 (0.13%), 89.50% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
48,920 to 48,884 and temporary events from 3,540 to 3,238; peak heap remained
1.14 MiB, while peak RSS moved from 11.10 to 11.20 MiB. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,898 coverage points and 19,166 feature edges with no
finding; LeakSanitizer remained disabled under ptrace.

### Pair-scoped implicit-conic parameter maps

Implicit conic/general-rational intersection first isolates every parameter
root on the general curve and then transports each root into the conic's
parameterization. The two rational transport maps depend only on the curve
pair, but were formerly rebuilt for every isolated root. Their homogeneous
conic frame, curve power basis, dual coordinates, and source-range
localization are now prepared once per pair and borrowed by every root
transformation and refinement retry.

The retained transport contains only exact `Real` polynomial coefficients.
Root-specific isolating-interval refinement, denominator certification,
resultant construction, and represented-root validation remain unchanged.
The sentinel profile now constructs 9 pair maps for 13 contact roots and
reuses their localized coefficients across 16 exact transformation attempts.
Focused implicit-conic source-image, degree-elevated line, tangent,
transversality, and algebraic tangent-order regressions cover the prepared
maps and both parameter formulas.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 33,658,227 to 33,192,889 (1.38%), 89.65% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
48,884 to 48,406 and temporary events from 3,238 to 3,226; peak heap remained
1.14 MiB and peak RSS moved from 11.20 to 11.19 MiB. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. AddressSanitizer region-Boolean replay completed all
2,509 executions at 5,900 coverage points and 19,131 feature edges with no
finding; LeakSanitizer remained disabled under ptrace.

### Pole-free conic parameter transport

The retained conic transport formerly used two dual-coordinate ratios. One
ratio has a pole at the conic's final parameter and the other at its initial
parameter, so endpoint and wide-interval contacts can force a second exact
algebraic image construction. For dual coordinates
`lambda_0, lambda_1, lambda_2`, the same parameter is
`(lambda_1 + 2 lambda_2) / (2 (lambda_0 + lambda_1 + lambda_2))`. At a conic
point the denominator is the certified nonzero frame determinant times the
nonzero projective scale, so this primary map has no conic-parameter endpoint
pole.

The pair-scoped transport now prepares only that localized primary ratio.
It retains the three coordinate polynomials and constructs the two former
endpoint ratios lazily only if all existing primary-map refinement attempts
remain uncertain. Thus adversarial decisiveness is preserved without paying
for fallback maps on ordinary contacts. The sentinel's 13 roots now need 14
image attempts instead of 16. A focused unequal-weight rational-quadratic
regression proves the dual-coordinate identity at both endpoints and an
interior parameter; the implicit-conic, tangent, transversality, and algebraic
ordering suites cover the lazy fallback boundary and downstream evidence.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 33,192,889 to 32,852,557 (1.03%), 89.75% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
48,406 to 47,321 and temporary events from 3,226 to 2,988; peak heap remained
1.14 MiB and peak RSS fell from 11.19 to 11.13 MiB. Every measured run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. The requested `-runs=2509` AddressSanitizer
region-Boolean replay completed with libFuzzer reporting 2,515 executions at
5,896 coverage points and 19,148 feature edges with no finding; LeakSanitizer
remained disabled under ptrace.

### Retained spline span-boundary classification

Polynomial-spline and NURBS evaluation first scan retained Bezier span
intervals to select every span containing the authored parameter. That scan
already proves whether the parameter equals the selected span's start or end,
but the result formerly retained only span indices. Point and derivative
evaluation then repeated exact subtraction and division to reconstruct local
parameter zero or one and evaluated the full rational or polynomial Bezier
span.

Both selectors now retain a typed start/interior/end location beside each
selected index. Point queries at certified boundaries clone the exact retained
span endpoint, while derivative queries reuse exact local zero or one before
applying the existing authored-knot chain scale. Interior parameters follow
the unchanged normalization and evaluator paths. At discontinuous knots the
first and last selected spans retain their own end and start locations, so
automatic, left, and right side behavior is unchanged. The polynomial-spline
and NURBS endpoint, interior-knot, discontinuity, periodic-seam, derivative,
higher-derivative, reversal, and editing suites cover these paths.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 32,852,557 to 32,813,991 (0.12%), 89.77% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
47,321 to 47,301 and temporary events from 2,988 to 2,982; peak heap remained
1.14 MiB and peak RSS fell from 11.13 to 11.12 MiB. Every measured run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. The requested `-runs=2509` AddressSanitizer
region-Boolean replay completed with libFuzzer reporting 2,511 executions at
5,898 coverage points and 19,152 feature edges with no finding; LeakSanitizer
remained disabled under ptrace.

### Retained native endpoint evaluation

Top-level native-curve evaluation formerly validated a parameter against both
ends of the unit interval and then discarded whether either comparison proved
equality. Exact endpoint queries consequently evaluated a full polynomial
Bezier, built and projected a rational power basis, or promoted and searched a
circular-arc decomposition even though every geometry already retains its
authored endpoints.

Closed-unit-interval classification now returns a typed
start/interior/end/outside location while preserving the former Boolean helper
for its other consumers. `Curve2` reuses that classification to clone retained
native endpoints directly. Rational quadratic and general rational curves take
the shortcut only after the selected endpoint weight is certified nonzero;
unknown or zero projective weights retain the former evaluator and typed
boundary behavior. Interior queries and authored spline-domain evaluation are
unchanged. A focused all-family regression covers both endpoints and verifies
that rational endpoint queries do not construct the homogeneous power basis.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 32,813,991 to 32,588,978 (0.69%), 89.84% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
47,301 to 47,057 and temporary events from 2,982 to 2,960; peak heap fell from
1.14 to 1.13 MiB and peak RSS remained 11.12 MiB. Every measured run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature test suites, formatting,
warning-denied all-target Clippy, warning-denied all-feature and
no-default-feature rustdoc, and supported default/no-default release WASM
library builds passed. The requested `-runs=2509` AddressSanitizer
region-Boolean replay completed at 5,898 coverage points and 19,147 feature
edges with no finding; LeakSanitizer remained disabled under ptrace.

### Shared projective coordinate transforms

Exact algebraic rational-point and derivative images transform two coordinate
numerators at one represented parameter over the same homogeneous denominator.
The coordinate wrapper formerly invoked the complete rational-image package
independently for x and y, repeating denominator evaluation and source
polynomial conversion before each coordinate-specific resultant.

Point and tangent construction now prepare one shared-denominator Hypersolve
transform and consume it sequentially. This retains the original x-first
failure boundary: y is still skipped when x cannot be represented. Successful
coordinates preserve their complete independent evaluation, resultant,
isolating-interval, validation, and fallback reports; only the denominator
certificate and lazily converted source polynomial are shared. Rational
quadratic and general rational point, tangent, higher-derivative, intersection,
algebraic split, and typed projective-boundary suites cover both the successful
and blocked paths.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 32,588,978 to 32,508,278 (0.25%), 89.86% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
47,057 to 46,869 and temporary events from 2,960 to 2,930; peak heap remained
1.13 MiB and peak RSS moved from 11.12 to 11.17 MiB. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and supported
default/no-default release WASM library builds passed. The requested
AddressSanitizer region-Boolean replay completed with libFuzzer reporting 2,515
executions at 5,893 coverage points and 19,142 feature edges with no finding;
LeakSanitizer remained disabled under ptrace.

### Shared conic-map elimination across contact roots

One implicit conic substitution produces a single exact polynomial whose
isolated roots are all transported through the same conic-parameter map. The
map's direct rational-image resultant depends on that source polynomial and
the map coefficients, not on the individual isolating interval. The former
contact loop nevertheless normalized the same map and rebuilt its identical
resultant for each represented root and refinement attempt.

The primary conic-parameter candidate is now normalized and prepared once per
substitution polynomial. Its exact primitive source and direct resultant are
retained lazily across every contact root and adaptive refinement. Root-local
denominator, monotonicity, image-interval, selection, and validation evidence
is still reconstructed independently. The two endpoint-oriented fallback maps
remain lazy: they are normalized and prepared only if the pole-free primary
map exhausts its refinement budget.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 32,508,278 to 32,120,772 (1.19%), 89.98% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
46,869 to 46,054; recorder-level temporary allocation events fell from 2,930
to 2,714, while the postprocessor's broader temporary count was 2,962. Peak
heap remained 1.13 MiB and peak RSS measured 11.25 MiB. Every measured run
retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and supported
default/no-default release WASM library builds passed. The requested
AddressSanitizer region-Boolean replay completed with libFuzzer reporting 2,510
executions at 5,900 coverage points and 19,164 feature edges with no finding;
LeakSanitizer remained disabled under ptrace.

### Retained conic-map algebra

The prepared Hypersolve map now retains the conic transport's normalized
numerator and denominator, constant-map classification, quotient-rule
derivative polynomial, and common integer coefficient scaling as separately
lazy stages. These values depend only on the pair-scoped transport, not on a
particular implicit-conic contact root. Root-local interval evaluation,
monotonicity certification, image bounds, selection, and exact validation are
unchanged.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 32,120,772 to 32,005,223 (0.36%), 90.02% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
46,054 to 45,821; recorder-level temporary events fell from 2,714 to 2,702 and
the postprocessor count fell from 2,962 to 2,950. Peak heap remained 1.13 MiB
and peak RSS fell from 11.25 to 11.15 MiB. Every measured run retained 9
candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete Hypersolve and Hypercurve all-feature and no-default-feature
suites, formatting, warning-denied all-target Clippy and rustdoc, and supported
default/no-default release WASM library builds passed. The AddressSanitizer
region-Boolean replay completed all 2,509 requested executions at 5,900
coverage points and 19,225 feature edges with no finding; LeakSanitizer
remained disabled under ptrace.

### Allocation-free small-prime root sieve

The exact rational-root rejection sieve reduces primitive `BigInt`
coefficients modulo eleven fixed primes no larger than 31. It formerly created
a `BigInt` modulus, one `BigInt` remainder per coefficient, and a fresh residue
vector for each tested prime. Root isolation invokes this proof once for every
implicit substitution polynomial even when the first useful prime rejects all
rational roots.

Small-prime residues now fold the existing magnitude limbs directly in native
`u64` arithmetic and apply the signed floor-remainder adjustment explicitly.
One residue buffer is reused across primes. This changes only how the exact
finite-field coefficients are represented; candidate evaluation and the
one-sided rejection rule are unchanged. A signed zero, boundary integer, and
positive/negative 200-bit regression compares every native residue against
`BigInt::mod_floor`, while the existing generated rational-root suite proves
that roots with denominators through eight remain admitted.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 32,005,223 to 31,937,120 (0.21%), 90.04% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
45,821 to 45,504; recorder-level temporary events fell from 2,702 to 2,663 and
the postprocessor count fell from 2,950 to 2,911. Peak heap remained 1.13 MiB
and peak RSS measured 11.16 MiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers,
and checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,896 coverage points and 19,168
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Native integer Sturm sign evaluation

Sturm point evidence needs only the sign of each sequence member at a rational
boundary. The primitive Sturm chain already has exact integer coefficients, but
the generic evaluator formerly constructed and normalized a `Rational` value
at every Horner step before discarding everything except its sign.

The sign scan now evaluates the homogeneous integer numerator directly. A
checked `i128` path covers the common small-coefficient chain without allocating;
overflow or wider exact integers fall back to the same recurrence in `BigInt`.
Noninteger coefficients and parameters outside the exact rational tower retain
the generic `Real` evaluation and predicate path. Root isolation also transfers
its coefficient vector into the parameter polynomial and recovers it only when
a represented rational root requires another division pass, removing the
unconditional clone. Ordinary rational samples, zero, and signed 200-bit
coefficients are checked against exact rational evaluation, while a noninteger
coefficient verifies the generic fallback remains selected.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 31,937,120 to 31,366,779 (1.79%), 90.22% below
the original 320,660,631 baseline. Inclusive instruction cost beneath
`sturm_point_evidence` fell from 769,824 to 193,338 (74.9%). Heaptrack
allocation events fell from 45,504 to 43,984; recorder-level temporary events
rose from 2,663 to 2,685 and the postprocessor count rose from 2,911 to 2,933.
Peak heap remained 1.13 MiB and peak RSS measured 11.18 MiB. Every measured
run retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,897 coverage points and 19,144
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Fixed exact cubic Bernstein sums

Cubic Bezier evaluation at an exact rational parameter constructs four
Bernstein weights and formerly evaluated each coordinate as four independent
products joined by three pairwise additions. For exact rational control
coordinates, that expression repeatedly normalized intermediate rationals even
though the complete fixed product sum is already known to stay in the exact
rational tower.

The rational-parameter branch now sends each four-term coordinate through
Hyperreal's fixed exact rational product-sum reducer. The fast path is selected
only after all eight control coordinates prove exact rational. A symbolic
control coordinate preserves the former Bernstein expression and operation
order verbatim, while parameters outside the exact rational tower retain the
former de Casteljau evaluation. A focused regression checks the fused result
against exact de Casteljau evaluation across endpoints, interior and exterior
rationals, and an algebraic parameter; it separately verifies that symbolic
controls retain the established Bernstein representation at rational
parameters and the established de Casteljau representation otherwise.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from the current dependency-qualified 31,154,077
baseline to 30,417,147 (2.37%), 90.51% below the original 320,660,631
baseline. Inclusive instruction cost beneath `CubicBezier2::point_at` fell
from 1,175,419 to 590,316 (49.8%). Heaptrack allocation events fell from
43,975 to 42,571; recorder-level temporary events remained 2,685 and the
postprocessor count remained 2,933. Peak heap moved from 1.13 to 1.14 MiB,
peak RSS measured 11.09 MiB, and retained memory moved from 96.57 to 100.03
KiB. Every measured run retained 9 candidate pairs, 48 fragments, 2
classifications, 4 decided operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The requested `-runs=2509`
AddressSanitizer region-Boolean replay completed with libFuzzer reporting 2,513
executions at 5,897 coverage points and 19,125 feature edges with no finding;
LeakSanitizer remained disabled under ptrace.

### Fixed exact squared distances

Squared point distance first constructs the two coordinate differences. It
formerly squared each difference independently and added the two normalized
products, creating three more rational normalization boundaries for the common
exact-coordinate case.

When both constructed differences prove exact rational, `Point2` now sends the
two squares through Hyperreal's fixed exact rational product-sum reducer.
Symbolic differences retain the former two-products-and-add expression
verbatim. A focused rational regression compares the fused result against the
former exact expression, while a radical-coordinate case verifies that the
symbolic expression and representation stay unchanged.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 30,417,147 to 29,809,524 (2.00%), 90.70% below
the original 320,660,631 baseline. Inclusive instruction cost beneath
`Point2::distance_squared` fell from 1,710,171 to 1,231,286 (28.0%).
Heaptrack allocation events fell from 42,571 to 41,714; recorder-level
temporary events remained 2,685 and the postprocessor count remained 2,933.
Peak heap fell from 1.14 to 1.04 MiB, peak RSS remained 11.09 MiB, and retained
memory moved from 100.03 to 103.18 KiB. Every measured run retained 9 candidate
pairs, 48 fragments, 2 classifications, 4 decided operations, no blockers, and
checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,935 coverage points and 19,233
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Shared exact point determinants

Line-contour area accumulation and polynomial Bezier moment formulas both
evaluate the same point determinant `x0*y1 - y0*x1`. Each private helper
formerly constructed and normalized the two products separately before
subtracting them.

Both consumers now route through Hyperreal's exact-aware
difference-of-products reducer; the Bezier formula shares an internal
`Point2` cross-product kernel, while the contour formula retains its historical
negative-term operand order explicitly. Exact rational coordinates are reduced
as one signed product sum; symbolic coordinates retain each caller's former
two-products-and-subtraction expression. Focused exact and radical-coordinate
regressions verify both operand-order contracts, while the contour and Bezier
area suites exercise the downstream consumers.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 29,809,524 to 28,805,252 (3.37%), 91.02% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
41,714 to 39,952; recorder-level temporary events moved from 2,685 to 2,686
and the postprocessor count from 2,933 to 2,934. Peak heap fell from 1.04 to
1.03 MiB, peak RSS from 11.09 to 10.98 MiB, and retained memory from 103.18 to
101.49 KiB. Every measured run retained 9 candidate pairs, 48 fragments, 2
classifications, 4 decided operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,936 coverage points and 19,068
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Fixed exact similarity point transforms

Similarity point transformation evaluates two affine coordinates, each as two
products plus a translation. The former implementation normalized both
products and their first sum before adding the translation.

When the point and the three coefficients for a coordinate are all exact
rational, the similarity kernel used by `Point2::transform_similarity`
reduces the complete affine
coordinate as one fixed signed product sum, representing the translation as
`offset * 1`. If any participating value is symbolic, it retains the former
two-products-and-two-additions expression verbatim. A focused exact regression
compares both fused coordinates against the former formula, while radical
point coordinates verify that the symbolic expression stays unchanged.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 28,805,252 to 28,431,564 (1.30%), 91.13% below
the original 320,660,631 baseline. Heaptrack allocation events fell from
39,952 to 39,349; recorder-level temporary events moved from 2,686 to 2,687
and the postprocessor count from 2,934 to 2,935. Peak heap fell from 1.03 to
1.02 MiB, peak RSS moved from 10.98 to 11.00 MiB, and retained memory fell
from 101.49 to 96.06 KiB. Every measured run retained 9 candidate pairs, 48
fragments, 2 classifications, 4 decided operations, no blockers, and checksum
6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,927 coverage points and 19,037
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Fixed exact rational-quadratic power evaluation

Rational quadratic evaluation at a rational parameter uses a quadratic power
basis for the denominator and both coordinate numerators. Its former Horner
schedule normalized two products and two additions independently for each of
those three polynomials.

When the parameter and all three power coefficients are exact rational, the
evaluator now reduces the constant, linear, and quadratic terms as one fixed
signed product sum. A symbolic coefficient retains the former Horner
expression verbatim. Focused regressions compare the fused exact result and
the guarded radical-coefficient expression against explicit Horner replay.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 28,431,564 to 28,001,118 (1.51%), 91.27% below
the original 320,660,631 baseline. Inclusive cost beneath
`RationalQuadraticBezier2::point_at` fell from 1,328,719 to 960,107
instructions (27.7%). Heaptrack allocation events fell from 39,349 to 38,467;
recorder-level temporary events remained 2,687 and the postprocessor count
remained 2,935. Peak heap fell from 1.02 MiB to 987.31 KiB, peak RSS remained
11.00 MiB, and retained memory fell from 96.06 to 89.49 KiB. Every measured
run retained 9 candidate pairs, 48 fragments, 2 classifications, 4 decided
operations, no blockers, and checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,932 coverage points and 19,036
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Batched exact line-contour area

The all-line contour area path formerly reduced every edge determinant
separately and normalized the running rational sum after every edge. Large
exact contours therefore crossed two rational normalization boundaries per
edge even though all operands were known before accumulation began.

When every line coordinate is exact rational, contour area now reduces eight
edge determinants at a time as one fixed 16-term signed product sum. A short
remainder uses the existing determinant helper, and any symbolic coordinate
retains the former per-edge fold verbatim. The 1,024-edge exact polygon
regression exercises batching across many blocks; a focused eight-edge radical
case compares the guarded path against explicit replay of the former
accumulation.

On the one-cell all-family exact Boolean sentinel, the rounded ten-run
instruction median fell from 28,001,118 to 27,757,309 (0.87%), 91.34% below
the original 320,660,631 baseline. Inclusive cost beneath
`compute_contour_signed_area` fell from 512,425 to 261,884 instructions
(48.9%). Heaptrack allocation events fell from 38,467 to 37,651;
recorder-level temporary events remained 2,687 and the postprocessor count
remained 2,935. Peak heap remained 987.31 KiB, peak RSS fell from 11.00 to
10.96 MiB, and retained memory remained 89.49 KiB. Every measured run retained
9 candidate pairs, 48 fragments, 2 classifications, 4 decided operations, no
blockers, and checksum 6.

The complete all-feature and no-default-feature suites, formatting,
warning-denied all-target Clippy and rustdoc, and supported default/no-default
release WASM library builds passed. The AddressSanitizer region-Boolean replay
completed all 2,509 requested executions at 5,959 coverage points and 19,056
feature edges with no finding; LeakSanitizer remained disabled under ptrace.

### Reused Sturm multiplicity certificates

Implicit conic intersection isolates every root of the substituted polynomial
with a retained Sturm chain, then classifies root multiplicity to certify
transverse contacts. Multiplicity classification formerly rebuilt
`gcd(P, P')` even though the final nonzero polynomial in that retained
polynomial-remainder chain is already the same gcd up to a nonzero scalar.

The classifier now reads the retained final remainder. A constant remainder
certifies that the source polynomial is square-free immediately. A
nonconstant remainder is reused as the repeated-root polynomial, and only that
smaller polynomial receives the additional Sturm chain needed to locate its
roots. A nonconstant chain that reaches the 64-polynomial construction bound
retains the former unbounded gcd path because its last remainder is not yet a
completion certificate. Exact-parameter derivative evaluation is unchanged.
The mixed simple/repeated-root regression explicitly verifies that root
isolation retained the certificate before multiplicity classification consumes
it.

On a same-build A/B of the one-cell all-family exact Boolean sentinel,
Callgrind instruction references fell from 26,627,740 to 26,021,056 (2.28%).
Inclusive cost beneath `simple_root_classifications` fell from 673,447 to
48,369 instructions (92.8%). Every run retained 9 candidate pairs, 48
fragments, 2 point classifications, 4 decided operations, no blockers, and
checksum 6. The optimized heaptrack run recorded 33,232 allocation events,
2,712 temporary allocations, 935.00 KiB peak heap, and 10.93 MiB peak RSS.
The release benchmark executable contains 4,639,985 bytes of text; the
release curve-intersection test binary attributes 1.4 MiB of text to
Hypercurve, 808.4 KiB to Hyperreal, 223.1 KiB to Hypersolve, 87.5 KiB to
Hyperlattice, and 14.5 KiB to Hyperlimit.

The blocker-resolution history audit and its named regression gate are
recorded in `BLOCKER_REGRESSIONS.md`. In particular, the formerly blocked
captured demo geometry now runs through core `CurveRegion2` preparation,
requires an empty blocker list, decides union, intersection, difference, and
XOR, and projects every result through the finite family-preserving boundary.

The complete all-feature/all-target test and benchmark suite, the no-default
library and integration suite, strict Clippy in both feature configurations,
and warnings-as-errors rustdoc passed. Default and no-default release WASM
library builds passed. The Hypercurve UI passed all 37 native tests and strict
Clippy, then Trunk 0.21.14 produced the release Pages bundle for
`/hypercurve/`. The requested `-runs=2509` AddressSanitizer region-Boolean
replay completed 2,718 executions at 5,985 coverage points and 19,306 feature
edges with no finding; LeakSanitizer remained disabled under ptrace.

### Exact Real-coefficient conic parameter images

The all-representation pathological schedule first became blocked when its
rational-quadratic weights reached `pi`. The specialized implicit-conic route
isolated the correct roots, but its rational parameter map then tried to force
those certified Real-coefficient roots through Hypersolve's intentionally
rational-coefficient algebraic-number representation. That conversion
correctly rejected the evidence, and the generic resultant fallback eventually
reported `RealSign`.

Prepared conic candidates now retain the exact numerator and denominator of
their rational parameter map. They also construct its exact image polynomial:
the resultant is sampled at enough integer image parameters to cover its
degree, then reconstructed by exact Lagrange interpolation. When the existing
rational-coefficient fast path cannot represent the source root, Hypercurve
isolates the Real-coefficient image roots once and refines the source isolator
until conservative exact interval arithmetic certifies that the mapped
interval lies inside exactly one image-root isolator. No primitive floating
point conversion or approximate topology decision is involved. Rational
Bezier point images likewise retain the certified source root and exact
rational-coordinate expressions when only the narrower Hypersolve
representation is unavailable.

On the 67-cell, 100.5 MiB all-family benchmark, the exact native Boolean path
moved from 40 decided and 228 blocked operations to all 268 operations decided
with no blocker. Preparation fell from approximately 312.397 seconds to
1.077 seconds (about 290x), and total native Boolean time fell from
approximately 312.5 seconds to 1.663 seconds (about 188x). The completed path
now materializes 3,248 fragments and performs 134 point classifications,
compared with 488 fragments and 20 classifications when most operations
stopped early, so the timing improvement includes substantially more exact
topology work. The family-flattened exact control decided the same 268
operations in 17.289 milliseconds.

Heaptrack measured 36.00 MiB peak heap for the complete 67-cell run; its
largest consumers remain Hyperreal rational storage and bigint growth rather
than the retained image objects. A three-cell Callgrind run, which includes the
first `pi` cell, completed all 12 operations and recorded 326,746,257
instruction references. Hyperreal computable structural equality was the
largest exclusive symbol at 13.48%, identifying expression comparison as the
next local optimization target. The release benchmark executable contains
4,663,333 bytes of text, 23,348 bytes (0.50%) more than the preceding
checkpoint.

The blocker matrix names both the end-to-end
`pathological_pi_weight_conic_decides_native_booleans_without_projection`
regression and the focused
`rational_point_image_retains_real_coefficient_root_expression` evidence test.
The complete all-feature suite and no-default library/integration suite,
strict all-target Clippy in both feature configurations, formatting,
warnings-as-errors rustdoc, and default/no-default release WASM library builds
passed. The Hypercurve UI passed all 37 native tests and strict Clippy; its
release WASM build and Trunk 0.21.14 Pages bundle for `/hypercurve/` both
completed successfully. The requested `-runs=2509` AddressSanitizer
region-Boolean replay completed 2,708 executions at 5,985 coverage points and
19,289 feature edges with no finding; LeakSanitizer remained disabled under
ptrace.

### Clone-shared exact expression identity

The preceding three-cell profile attributed 13.48% of all exclusive
instructions to Hyperreal's structural expression equality. Retained
Hypercurve geometry frequently compares two handles cloned from the same
immutable `Computable` node, but the scalar layer formerly traversed the
complete expression graph before accepting those handles as structurally
equal.

Hyperreal now accepts shared node identity first while preserving recursive
comparison for independently constructed graphs. On the identical three-cell
Callgrind workload, instruction references fell from 326,746,257 to
273,691,629 (16.24%). The complete 67-cell, 100.5 MiB native Boolean
benchmark's matched ten-run median fell from 1.6343 seconds to 1.0095 seconds
(38.2%). Preparation fell 10.7%, from 1.0640 seconds to 949.8 milliseconds;
union fell from 539.3 to 26.75 milliseconds (95.0%, or 20.2x). All 268
operations remained decided with no blockers, 2,883 candidate pairs, 3,248
fragments, 134 point classifications, and checksum 6.

Heaptrack remained at 14,614,979 allocation events and 36.00 MiB peak heap.
The release benchmark gained 160 bytes of text, while its total loadable size
remained unchanged. Hyperreal retains a named shared-composite regression and
Criterion row for the optimized comparison.

Validation passed across the complete Hyperreal all-target suite and
fuzz-target build, all-feature suites in Hyperlattice, Hyperlimit, Hypersolve,
and Hypercurve, strict Hypercurve Clippy, all 37 UI tests, UI Clippy, and the
release WASM demo build. The `computable_approximation` AddressSanitizer replay
completed 2,509 executions at 5,271 coverage points and 19,200 feature edges;
the downstream `region_boolean` replay completed 2,704 executions at 5,984
coverage points and 19,292 feature edges. Neither found an error; LeakSanitizer
alone remained disabled under ptrace.

### Bounded exact GCD reduction

The next three-cell profile attributed 9.34% of the complete workload to
`num_bigint` right shifts inside balanced rational-operation GCDs. Hyperreal
now extends its existing allocation-free fixed-limb binary reducer from 256 to
512 bits while preserving the backend for larger operands. Its focused cold
reduction improved 21.8%, from 6.396 to 5.000 microseconds.

On the identical three-cell workload, instruction references fell from
273,691,629 to 266,961,560 (2.46%). The complete 67-cell native Boolean
ten-run median fell from 1.0095 seconds to 965.8 milliseconds (4.33%);
preparation fell 3.95% and union fell 8.80%. All 268 operations remained
decided with no blockers and unchanged candidate, fragment, classification,
and checksum counts.

Peak heap remained 36.00 MiB and recorder-inclusive peak RSS was 96.81 MiB.
Allocation events increased 0.36%, while postprocessed temporary allocations
fell by 67. The release benchmark gained 6,080 bytes of text (0.13%) and 4,096
bytes of total loadable size.

Validation passed across all-feature Hyperreal, Hyperlattice, Hyperlimit,
Hypersolve, and Hypercurve suites, strict Hyperreal/Hypercurve/UI Clippy, all
37 UI tests, and the release WASM demo build. The `rational_arithmetic`
AddressSanitizer replay completed 2,509 executions at 1,830 coverage points
and 4,630 feature edges; `region_boolean` completed 2,706 executions at 5,989
coverage points and 19,320 feature edges. Neither found an error;
LeakSanitizer alone remained disabled under ptrace.

### Exact bound caching and shared cancellation

Hyperreal approximation-bound publication now derives the magnitude bit length
without allocating a temporary absolute-value bigint. The concurrent cache
upgrade only replaces absent or unknown bounds, so an approximation cannot
weaken an exact structural MSD certificate already published by another
analysis.

The same audit found a supportable `RealSign` blocker in rational Bézier
weights shaped as `(pi + epsilon) - pi`, where `epsilon` was smaller than the
sign-refinement floor. Exact nested-addition cancellation now recognizes the
shared or structurally equivalent term and returns `epsilon` directly.
Rational Bézier monotonicity, evaluation, derivative, bounds, and disjoint
contact queries that previously preserved this blocker now complete with exact
curve evidence. `BLOCKER_REGRESSIONS.md` names the focused Hyperreal sign and
atan2 tests and all three downstream Hypercurve blocker-resolution tests.

On the identical three-cell exact native Boolean workload, instruction
references fell from 266,961,560 to 261,496,219 (2.05%). The matched ten-run
median for the complete 67-cell workload fell from 965.8 to 949.3
milliseconds (1.7%), and preparation fell from 912.3 to 895.6 milliseconds
(1.8%). Heaptrack allocation events fell from 14,668,175 to 13,458,420
(8.25%); peak heap remained 36.00 MiB.

The final current-build native run prepared all 67 regions and decided all 268
union, intersection, difference, and XOR operations with zero blockers. It
retained 3,248 exact native curve fragments from 2,883 candidate pairs,
performed 134 exact point classifications, and produced checksum 6. The
family-flattened exact-polyline lane remains a comparison only and is never
substituted for a native curve result.

All-feature Hyperreal and Hypercurve library/integration suites and strict
all-target Clippy passed. The `computable_approximation` AddressSanitizer
replay completed 2,509 executions without a finding; the downstream
`region_boolean` replay completed 2,717 executions at 5,987 coverage points
and 19,309 feature edges without a finding. LeakSanitizer alone remained
disabled under ptrace.

### Exact quadratic-surd collapse certification

A convex right-triangle erosion exposed a remaining supportable blocker at its
exact collapse distance, `4 - 2 sqrt(2)`. The native offset constructed exact
curves, but its final degeneracy predicate expanded to a quadratic-surd
identity that ordinary structural cancellation did not recognize. The
operation therefore returned `RealSign` uncertainty instead of the exact empty
region.

Hyperreal now has a bounded exact reducer for one quadratic field
`a + b sqrt(d)`. It recognizes rational arithmetic, shared square-root
constants, exact rational square roots, powers of two, products, squares,
inverses, and fixed three-term linear combinations. Sign comparison squares
the opposing rational magnitudes exactly; it never uses an approximation as a
predicate. Parsing is capped at 256 expression nodes and memoizes shared DAG
nodes in a lazy compact vector, so unrelated or larger expression families
continue through the existing conservative path.

The named Hypercurve regression now requires the inradius erosion to return a
decided empty `CurveRegion2`. Hyperreal regressions independently cover the
expanded collapse identity, conjugate inversion, nonzero surd ordering, and a
previously unresolved opposite-sign sum. `BLOCKER_REGRESSIONS.md` links the
downstream resolution to every scalar regression.

On the identical three-cell Callgrind workload, instruction references moved
from 261,496,219 to 262,166,772, a 0.26% correctness cost. In the complete
67-cell native workload, the stronger exact signs eliminated 120 conservative
candidate pairs, from 2,883 to 2,763. Every one of the 268 union,
intersection, difference, and XOR operations still completed with exact native
curve results, zero blockers, 3,248 fragments, 134 point classifications, and
checksum 6.

The current ten-run native median was 994.7 milliseconds, compared with 949.3
milliseconds before the additional proof capability. The family-flattened
exact-polyline comparison median was 17.43 milliseconds, so the native path
remains about 57 times slower even though both decide all 268 operations.
Consequently, the `LineArc` accelerator remains: its correctness replacement
gate is satisfied for this fixture, but its performance-removal gate is not.

Heaptrack recorded 13,717,229 allocation events, 2,495,405 temporary
allocations, and 36.05 MiB peak heap. Relative to the prior exact-bound/shared-
cancellation baseline, allocations increased 1.92%, temporary allocations
fell 0.78%, and peak heap was effectively unchanged. The release benchmark
grew by 9,560 bytes of text (0.20%), 8,168 bytes of total loadable size
(0.17%), and 10,608 bytes on disk (0.17%).

All 584 all-feature Hyperreal library tests passed. The complete all-feature
and no-default-feature Hypercurve library/integration suites passed, and the
final compact-memo representation was rechecked through the focused collapse
test in both feature configurations. Strict all-target Clippy passed in both
repositories. The `computable_approximation` AddressSanitizer replay completed
2,509 executions at 5,410 coverage points and 19,539 feature edges; the
downstream `region_boolean` replay completed 2,721 executions at 5,980 coverage
points and 19,259 feature edges. Neither found an error; LeakSanitizer alone
remained disabled under ptrace.

### Once-only certified bounds before implicit conic solving

Retained rational-Bezier preparation formerly tried the implicit-conic solver
before consulting the same-sign control-hull certificate already used by the
generic resultant path. A disjoint conic/cubic pair therefore constructed the
cubic homogeneous power basis, substituted it into the conic implicit form,
and isolated an empty polynomial root set before reaching an exact bounds test
that could have rejected the pair immediately.

Preparation now performs that exact rejection first. When both rational curves
have one certified weight sign and their exact control-hull boxes are disjoint,
it retains an already-complete `NoIntersection` result without constructing
implicit or resultant algebra. Overlapping and uncertified boxes continue
unchanged. The generic fallback reuses the first bounds outcome rather than
boxing and comparing the pair a second time. This is a once-visiting schedule
change only: lossy coordinates do not participate in the decision.

The new cold benchmark improved from 10.945 microseconds to 413 nanoseconds per
disjoint conic/cubic preparation, a 96.2% reduction (26.5x). Its regression
requires complete cached no-contact evidence and verifies that the cubic
homogeneous power basis remains unconstructed, proving that the implicit solver
was skipped rather than merely producing the same answer later.

On the identical three-cell exact-native Callgrind workload, instruction
references fell from 262,166,772 to 229,883,683 (12.31%). The final ten-run
median for the complete 67-cell workload fell from 994.7 to 861.1
milliseconds (13.4%), while preparation fell from 936.2 to 802.5 milliseconds
(14.3%). All 268 native union, intersection, difference, and XOR operations
remained exact and decided with zero blockers, 2,763 carrier candidate pairs,
3,248 fragments, 134 point classifications, and checksum 6.

Heaptrack allocation events fell from 13,717,229 to 11,563,420 (15.70%) and
temporary allocations from 2,495,405 to 2,093,056 (16.12%). Peak heap moved
from 36.05 to 35.97 MiB. The release benchmark added 4,192 bytes of text
(0.09%), 4,096 bytes of total loadable size (0.08%), and 4,856 bytes on disk
(0.08%).

The latest family-flattened exact-polyline comparison median was 18.27
milliseconds, leaving the native exact-curve path about 47 times slower.
`LineArc` removal therefore remains gated on native performance even though
the workload's correctness and feature-completion gate remains satisfied.

Complete all-feature and no-default-feature library/integration suites passed,
as did strict all-target Clippy. The targeted `bezier_region`
AddressSanitizer replay completed 2,509 executions at 10,140 coverage points
and 34,775 feature edges without a finding; LeakSanitizer alone remained
disabled under ptrace.

### Direct exact contacts reject certified disjoint bounds first

The public `RationalBezier2::intersection_contacts` path still performed the
implicit-conic substitution before the certified control-hull rejection used
by retained preparation and generic resultant candidates. It also called the
generic candidate entry point after the special cases, repeating both rational
bounds and their exact overlap comparison when the boxes were not disjoint.

Direct contacts now use the shared certified-bounds rejection before any
implicit or resultant algebra and continue directly to the post-bounds
candidate path after the special cases. A missing weight-sign or box-ordering
certificate still falls through to the complete algebraic solver, while
touching boxes remain inclusive. The optimization therefore changes only the
once-visiting schedule; every rejection still comes from same-sign rational
control hulls and exact `Real` comparisons.

The new direct-path regression checks a disjoint conic/cubic pair, requires a
complete `NoIntersection` result, and verifies that the cubic homogeneous power
basis remains unconstructed. Before the source change, the new 2,000-iteration
cold benchmark took 10.947 microseconds per call. Its five-run optimized median
is now 396 nanoseconds per call, a 96.4% reduction (27.6x).

The complete 67-cell exact-native workload still prepared every region and
decided all 268 Boolean operations with zero blockers, 2,763 carrier pairs,
3,248 fragments, 134 point classifications, and checksum 6. The measured run
took 836.0 milliseconds, including 779.3 milliseconds of retained preparation;
the direct-only change is intentionally outside that retained call graph. The
pathological benchmark's text, data, BSS, and total loadable sizes were
unchanged at 4,682,077, 256,360, 2,960, and 4,941,397 bytes respectively; its
file grew by 32 bytes.

Complete all-feature and no-default-feature library/integration suites passed,
including both retained and direct cache-state regressions, as did strict
all-target Clippy. The `bezier_region` AddressSanitizer replay completed 2,509
executions at 10,241 coverage points and 37,743 feature edges without a finding;
LeakSanitizer alone remained disabled under ptrace.

### Lazy exact conic image fallback

Implicit conic contact analysis built the real-coefficient algebraic image
polynomial for every parameter map. Constructing that fallback
evaluates one resultant per source-polynomial sample, interpolates those exact
`Real` values, certifies the resulting degree, and later isolates its roots.
The primary `AlgebraicRootRationalMap` transform usually decides the
same parameter directly, so most of this symbolic algebra was never read.

The parameter candidate now retains an empty `OnceCell` for the fallback image
polynomial. Only an uncertain primary transform constructs it, deriving the
source polynomial from the already-retained algebraic parameter; its exact
polynomial and isolated image roots remain cached for subsequent refinement.
This changes neither representation nor acceptance: primary and fallback maps
use the same exact numerator and denominator, and no finite projection is
introduced.

The focused regression isolates a quadratic algebraic parameter, applies an
exact identity rational map, and verifies both that the mapped parameter is
decided and that the fallback `OnceCell` remains empty. Existing conic/cubic
contact and pathological pi-weight Boolean regressions continue to exercise the
fallback and complete exactly. A new 100-iteration pi-weight conic/cubic
benchmark moved from 259.630 to a five-run median of 234.401 microseconds per
contact query (9.72%).

On the identical three-cell exact-native Callgrind workload, instruction
references fell from 229,883,683 to 162,196,807 (29.44%). Dispatch tracing
retained the same 310 certified sign refinements while reducing exact `Real`
rational constructions from 74,832 to 55,335, zero constructions from 20,816
to 17,884, rational reductions from 1,820 to 352, and GCDs from 2,693 to 716.
The gain therefore comes from deferred unused algebra rather than weaker
predicate work.

The ten-run median for the complete 67-cell workload fell from 861.1 to 790.5
milliseconds (8.20%), with retained preparation falling from 802.5 to 733.2
milliseconds (8.63%). Every run still prepared all 67 regions and decided all
268 native Boolean operations with zero blockers, 2,763 carrier pairs, 3,248
fragments, 134 point classifications, and checksum 6. The corresponding
exact-polyline median was 17.96 milliseconds, so native exact curves remain
about 44 times slower and `LineArc` removal remains performance-gated.

Heaptrack allocation events fell from 11,563,420 to 10,928,391 (5.49%),
temporary allocation events from 2,093,056 to 2,083,289 (0.47%), and peak heap
from 35.97 to 35.69 MiB. The release pathological benchmark lost 3,336 bytes
of text, 4,072 bytes of total loadable size, and 2,144 bytes on disk.

Complete all-feature and no-default-feature library/integration suites passed,
including the slow all-operation exact Boolean regression, as did strict
all-target Clippy. The `bezier_region` AddressSanitizer replay completed 2,509
executions at 10,312 coverage points and 39,522 feature edges without a finding;
LeakSanitizer alone remained disabled under ptrace.

### Exact Bernstein endpoint roots avoid radical cancellation

The pi-weight rational quadratic in the pathological fixture has a transformed
axis derivative whose endpoint Bernstein value is exactly zero. The generic
power-basis quadratic solver nevertheless constructed that endpoint through
the quadratic formula. Comparing the resulting radical expression with one
could not prove equality even after refinement to precision -4096, so certified
bounds discarded the monotone split and retained a much wider control hull.

Quadratic Bernstein callers now pass their retained endpoint values into the
shared root solver. Structurally zero endpoints are emitted directly as exact
zero or one parameters, and the other root is recovered by Vieta's formula
before the generic radical path is considered. Line contacts, point incidence,
matching-weight graph roots, and rational-quadratic monotonicity all use the
same endpoint-preserving path. No approximate parameter is introduced.

The focused pi-weight regression failed with `Ordering` before the change and
now returns the exact monotone parameter `[1]`. The complete 268-operation
regression continues to pass, and its debug runtime fell from 9.05 to 6.26
seconds. Dispatch tracing on the three-cell workload removed every unresolved
sign refinement: 303 sign queries remain, with 224 decided at precision zero
and 79 at the first -16 step. Previously 310 queries included two comparisons
that exhausted -512 and then retried the same expression through -4096.

On the identical three-cell exact-native Callgrind workload, instruction
references fell from 162,196,807 to 147,498,172 (9.06%). Exact endpoint bounds
also reduced the complete 67-cell workload from 2,763 to 603 carrier pairs
(78.2%) while retaining 3,248 fragments, 134 point classifications, all 268
exact Boolean results, zero blockers, and checksum 6.

The final five-run complete-workload median fell from 790.5 to 574.3
milliseconds (27.4%), with retained preparation falling from 733.2 to 519.4
milliseconds (29.2%). The matched exact-polyline median was 17.06 milliseconds,
narrowing the native exact-curve gap from roughly 44x to 34x; `LineArc` removal
therefore remains performance-gated. The release pathological executable now
contains 4,683,825 bytes of text and 4,945,497 total loadable bytes.

### Refined quotient-ring conic parameter images

The lazy conic parameter fallback still started too early. A coarse algebraic
source interval can leave a rational-map denominator apparently containing
zero even though the represented root is outside that zero set. The candidate
loop immediately constructed the fallback image polynomial on that first
answer, so its later exact interval refinements never had an opportunity to
certify the already-prepared primary map.

Primary rational maps now exhaust the retained `[0, 2, 4, 8]` refinement
schedule before any real-coefficient image fallback is considered. The focused
regression starts with a denominator interval containing zero, proves that
refinement decides the exact image, and verifies that the fallback `OnceCell`
remains empty. Full-workload dispatch records 67 initial
`denominator-may-contain-zero` reports, followed by exact primary decisions
without constructing a fallback for those coarse reports.

The 114 genuinely non-rational defining equations that still require a
fallback formerly evaluated and interpolated one Bareiss resultant per image
degree. The replacement reduces the rational-map numerator and denominator
once in the quotient ring of the source polynomial, then computes
`det(M_n - y M_d)` directly over exact `Real` coefficients. Its subset
determinant is bounded to source degree 12; higher degrees retain the existing
sampled Bareiss path. The new non-rational regression eliminates
`x² - pi` through `y = x / (x + 1)` and checks every exact coefficient of
`y² - pi(1 - y)²`. No primitive approximation or projected curve participates.
Dispatch confirms that all 114 workload fallbacks use the quotient-ring path
and none use sampled Bareiss interpolation.

On the identical three-cell exact-native Callgrind workload, instruction
references fell from 147,498,172 to 122,760,480 (16.77%). Heaptrack allocation
events fell from 220,100 to 173,956 (20.97%), and temporary allocations fell
from 34,085 to 19,534 (42.69%). The complete debug blocker regression now
finishes in 4.29--4.43 seconds while still returning all 268 exact results.

The final seven-run complete-workload median fell from 574.3 to 432.0
milliseconds (24.8%), with retained preparation falling from 519.4 to 379.9
milliseconds (26.9%). Every run retained 603 carrier pairs, 3,248 fragments,
134 point classifications, all 268 exact Boolean results, zero blockers, and
checksum 6. The matched exact-polyline median was 17.88 milliseconds, narrowing
the native exact-curve gap from about 34x to 24.2x; `LineArc` removal therefore
remains performance-gated.

The release pathological executable contains 4,696,565 bytes of text,
4,957,789 total loadable bytes, and 6,234,776 bytes on disk. Relative to the
preceding endpoint-root build, those are increases of 12,740, 12,292, and
18,112 bytes respectively. Complete all-feature and no-default-feature
library/integration suites passed, including the full 268-operation blocker
sentinel and the new fallback regressions, as did strict all-target Clippy in
both feature configurations.

### Shared nonrational quotient-ring source inverse

The numerator and denominator multiplication matrices for an algebraic
rational image reduce in the same quotient ring. Every column reduction
formerly divided by the unchanged source leading coefficient independently,
and the two matrices repeated that work again. For a symbolic leading
coefficient each division constructs a fresh exact reciprocal expression.
The paired construction now creates that reciprocal once and borrows it for
both matrices and every column. Exact-rational leaders retain the direct
division path, whose structural quotient simplifications are cheaper.

The regression scales `x² - pi` by the nonrational factor `pi`, maps both
defining polynomials through `y = x / (x + 1)`, and verifies exact coefficient
equality of the two quotient-ring images. This exercises the shared symbolic
inverse while proving that a nonzero source scale neither changes the image
polynomial nor introduces a projection.

On the identical three-cell exact-native Callgrind workload, instruction
references fell from 122,760,480 to 121,965,154 (0.65%). Heaptrack allocation
events fell from 173,956 to 171,683 (1.31%), and temporary events from 19,534
to 19,069 (2.38%). Dispatch tracing reduced generic exact reciprocal
construction from 124 to 114 events. The complete nine-run 67-cell workload
had a 427.8 millisecond median, including 376.4 milliseconds of retained
preparation, and continued to decide all 268 exact Boolean operations with
zero blockers. Its matched exact-polyline median was 18.03 milliseconds, so
the native exact-curve gap is now about 23.7x and `LineArc` removal remains
performance-gated.

The release pathological executable contains 4,697,361 bytes of text,
4,957,801 total loadable bytes, and 6,235,664 bytes on disk. Complete
all-feature and no-default-feature suites passed, including the full
268-operation blocker regression and the new nonrational-scale regression, as
did strict all-target Clippy in both feature configurations.

### Immediate top-level curve intersections

The public top-level curve workflow no longer exposes a prepared pair handle.
`Curve2::intersect_curve` immediately returns complete contact, overlap, and
blocker evidence, while `Curve2::intersection_topology` returns that evidence
with its exact split topology. `span_pair_count` moved onto the evidence result.
Path and region Boolean batches retain a private curve-pair context only for
the duration of one call, so their evidence passes still share expensive
native or resultant replay without exposing a long-lived cache API.

The private context no longer needs the prepared handle's outer `Rc` allocation
or its unused cached-topology slot. Clone-shared result and arrangement data
remain unchanged. Exact line, line/arc, coincident-arc, endpoint, retained
lineage, and general rational dispatch all feed the same immediate result
constructors, with no projection or predicate weakening.

The immediate curve/path regressions cover every native dispatch, partial
nonlinear and algebraic overlap splitting, spline-knot deduplication, operand
order, and the complete four-operation path matrix. The pathological blocker
sentinel still decides all 268 native exact Boolean operations with zero
blockers.

On the identical three-cell Callgrind workload, instruction references fell
from 97,554,466 after the immediate path-Boolean conversion to 96,661,943
(0.91%). Heaptrack allocation events fell from 130,794 to 130,767, exactly one
removed context allocation for each of the 27 candidate carrier pairs;
temporary allocations remained 11,973. A five-run complete 67-cell release
workload had a 271.2 millisecond native exact-Boolean median and a 16.83
millisecond exact-polyline median while preserving 603 candidate pairs, 3,248
fragments, 134 point classifications, checksum 6, and all 268 exact results.
The release pathological executable contains 4,752,425 bytes of text,
5,011,041 total loadable bytes, and 6,282,984 bytes on disk.
Complete all-feature and no-default-feature validation passed, including the
slow all-mode algebraic blocker regression, as did strict all-target Clippy in
both feature configurations.

### Immediate rational-Bezier intersections

The final public retained intersection handle has been removed.
`RationalBezier2::intersection_candidates`, `intersection_contacts`, and the
new `intersection_topology` now form an immediate result surface. A private
one-call context still shares candidates and paired contact replay while a
top-level curve/path/region operation is in progress, but it cannot escape or
be cloned into a long-lived prepared API. Its cached topology slot and outer
`Rc` allocation are gone; immediate topology is built exactly once for its
call, and returned topology continues to lazily share only its arrangement.

The disjoint conic/cubic regression proves that both immediate candidates and
contacts terminate at certified bounds without constructing the implicit
power basis. The algebraic-resultant regression now obtains immediate topology
and still verifies its exact algebraic contact, four source fragments, and
four-vertex arrangement. Exact full-image overlap continues to return the
typed arrangement blocker rather than projecting or manufacturing a split.
The blocker-history gate now explicitly names the complete 268-operation
mixed-family regression.

The release rational-Bezier benchmark measured disjoint candidates at
0.715 microseconds, disjoint contacts at 0.739 microseconds, algebraic
immediate contacts at 100.8 microseconds, and algebraic immediate topology
including arrangement access at 119.0 microseconds per call. On the identical
three-cell Callgrind workload, instruction references were 96,697,042 versus
96,661,943 at the preceding immediate-curve checkpoint (a 0.036% difference).
Heaptrack allocation events fell from 130,767 to 130,740, exactly one removed
allocation for each of the 27 candidate carrier pairs; temporary allocations
remained 11,973.

Five complete 67-cell release runs had a 272.8 millisecond native exact-Boolean
median and a 16.66 millisecond exact-polyline median. Every run preserved 603
candidate pairs, 3,248 fragments, 134 point classifications, checksum 6, all
268 exact results, and zero blockers. The release pathological executable
contains 4,749,141 bytes of text, 5,011,037 total loadable bytes, and
6,278,912 bytes on disk, reductions of 3,284, 4, and 4,072 bytes respectively.

### Persistent exact curve-region Boolean fuzzing

The exact curved-region property test now generates paired closed regions over
all eight retained carrier families, requires blocker-free intersections and
all four Boolean results, and compares each immediate result with the shared
four-operation batch. Proptest persists minimized failures beside the test and
replays them before fresh generation. A separate named corpus maps every
retired failure category to at least one authored geometry and compares that
coverage with the exhaustive `RetiredFailure::ALL` list.

The corpus also retains the shared-endpoint XOR failure whose filled-face
traversal must pair each incoming half-edge with a distinct outgoing boundary
at a four-carrier vertex.

The first campaign exposed a uniform-weight general rational region whose
orientation was previously unsupported. Equal nonzero weights now cancel
exactly into the arbitrary-degree polynomial Green integral. Nonuniform
rational loops can instead carry authored left/right interior-side topology;
this is exact caller evidence and does not project or sample the carrier.

The next persisted seed exposed an algebraic point-image interval accelerator
that discarded a real rational/cubic contact. Those intervals were only an
optimization and were not sound enough to decide pair inequality, so exact
candidate replay no longer uses them. The resulting complete replay then
exposed a degree-twelve rational/rational intersection parameter whose cubic
coordinate map exceeded Hypersolve's dimension-12 rational-image ceiling. The
bounded exact package now admits Sylvester dimension 16 and has a direct
degree-twelve/cubic regression.

The extended campaign then found finite rational/line contacts hidden by
degree-elevated line parameterization factors. Exact line images are now
recognized before the generic resultant: supporting-line roots are solved
directly, mapped back to the finite line parameter through an exact rational
image, and retained as exact or algebraic point evidence. Conic parameter
charts also skip an exact pole and try their remaining charts instead of
turning a projective base point into global `Predicate` uncertainty.

The extended generated campaign found three further exact replay defects.
Conic charts now retain certified out-of-domain image results, polynomial-graph
replay no longer assumes the two unpaired resultant projections have equal
cardinality, and Hypersolve skips retained-parameter samples where
specialization lowers a Sylvester polynomial's eliminated degree. The last fix
restored the correct roots for nonuniform rational/rational contacts and made
the full pathological native workload complete all 268 exact Booleans.
Independently degree-elevated line images also replay their certified partial
overlap before entering the generic resultant.

The next minimized seed combined a shared conic endpoint with a second
nonrational intersection. Unit-interval isolation had correctly deflated the
represented endpoint, so the remaining algebraic root retained a lower-degree
carrier. Shared multiplicity classification now uses that certified carrier
for algebraic roots while continuing to classify represented endpoints
against the original polynomial.

Removing the unsafe pruning increases difficult debug-profile campaigns:
32 generated cases plus the persisted seeds complete in about 9.6 seconds on
the current host. This is the deliberate exactness/performance boundary until
a replacement accelerator carries independently validated conservative image
bounds.

### Immediate unified-region classification

`CurveRegion2` no longer exposes `CurveRegionQuery2`. The facade only borrowed
the authoritative region, populated caches already owned clone-shared by that
region, and conditionally constructed a native `RegionQuery2`. Immediate
classification already selected the cached line-image region directly. Immediate
signed depth now follows the same route after populating the region-owned caches,
instead of allocating segment boxes, sweep indexes, winding indexes, and prepared
predicate handles for a transient query object on every call.

The retained `curve_region_immediate_native_signed_depth` benchmark guards this
one-shot path. On the current host, 2,000 exact classifications of a point inside
an exact native rectangle measured 1.219 microseconds per call. Replaying the
removed facade's native-query construction schedule over the same source,
point, policy, and checksum measured 10.542 microseconds per call, so the
immediate path is 88.4% faster. Higher-order and signed-loop paths still reuse
the same native-bound and rational-evaluator caches; no projection, finite
predicate, or topology contract changed.

The complete all-feature and no-default-feature library/test matrices, strict
all-target Clippy, formatting, and warning-denied rustdoc passed. Regenerated
nightly-rustdoc API coverage and the five-crate static call graph contain no
`CurveRegionQuery2` item or call edge. The no-default matrix also exposed and
fixed a feature-gated `Ordering` import left by the preceding exact conic replay.

### Immediate native query surface

The remaining public `CurveStringQuery2`, `ContourQuery2`, and `RegionQuery2`
handles duplicated immediate intersections, trimming, Boolean operations, and
point classification while making cache lifetime a caller concern. They are no
longer exported. Conservative boxes, winding indexes, and prepared predicates
remain internal implementation details. Immediate `structural_facts` methods
return scheduling evidence directly, while `Contour2::classify_points` and
`LineArcRegion2::classify_points` reuse one internal index across an explicit
point batch. `hyperbrep` follows the same model through
its transient `LineArcRegion2::classify_point` face-region query rather than a
retained public query facade.

The removal deleted 1,060 net production lines from `hypercurve` and 90 from
`hyperbrep`; tests, fuzzers, benchmarks, and documentation were migrated away
from retained public handles. A same-compiler build of commit `64933fd` and the
new source measured the default-feature pathological benchmark executable:

| Release artifact component | `64933fd` | Immediate-only surface | Change |
| --- | ---: | ---: | ---: |
| Text | 4,877,637 bytes | 4,870,301 bytes | 7,336 bytes smaller (0.150%) |
| Total loadable | 5,138,013 bytes | 5,133,925 bytes | 4,088 bytes smaller (0.080%) |
| File size | 6,441,104 bytes | 6,427,312 bytes | 13,792 bytes smaller (0.214%) |

The release containment sentinel classified 64 decided contour misses in
8.207 microseconds per batch (128 nanoseconds per point), versus 461
nanoseconds for scalar immediate calls, a 72.2% per-point reduction. A mixed
64-point sparse-region batch measured 1.215 milliseconds (18.99 microseconds
per point), versus a 45.56-microsecond scalar average for its alternating
outside and single-hit points, a 58.3% reduction. These are complete-call
measurements including internal index construction and output allocation; they
do not claim the lifecycle semantics of the retired already-built handle.

The first replacement routed one-shot region trimming through a transient
retained index and regressed the release sentinel from 14.1 to 29.4
microseconds, so that experiment was reverted. The final immediate region trim
measured 14.056 microseconds versus 14.138 at `64933fd`. Reusing source boxes
inside immediate two-cutter curve trimming was retained: that lane improved
from 5.333 to 5.051 microseconds (5.3%) without changing exact intersection or
materialization behavior.

### Immediate symbolic-conic contacts

The immediate rational-Bezier contact path formerly treated an uncertain
direct line-image shortcut as terminal. A quadratic with a symbolic weight
such as pi therefore returned a `RealSign` blocker before reaching the exact
implicit-conic replay that already supports coefficients in that field.
Immediate contacts now treat only decided shortcut results as terminal and
schedule symbolic quadratic conics through implicit replay first. Candidate,
contact, and topology regressions cover the exact pi-weight conic against a
degree-elevated cubic line in both operand orders.

Five alternating release runs of the complete `rational_bezier` benchmark
measured a median 1.024462 milliseconds per pi-conic contact call before route
selection and 775.225 microseconds after it, a 24.3% reduction. Both variants
included the correctness fallback; the comparison isolates the scheduling
change. Callgrind over the full benchmark measured 4,513,909,722 versus
4,300,545,239 instructions (4.73% fewer). Inclusive work below
`exact_line_image_intersection_contacts` fell from 459,522,283 to 247,279,812
instructions (46.2%), removing that unsuccessful layer from each symbolic
conic call.

Heaptrack over the same complete benchmark recorded 4,983,018 versus 4,722,544
allocations (5.23% fewer), 535,909 versus 453,880 postprocessed temporary
allocations (15.3% fewer), and 23.85 versus 23.84 MiB peak heap. A same-compiler
symbolized executable changed as follows:

| Release artifact component | Fallback only | Symbolic implicit-first | Change |
| --- | ---: | ---: | ---: |
| Text | 3,261,112 bytes | 3,262,724 bytes | 1,612 bytes larger |
| Total loadable | 3,515,050 bytes | 3,515,046 bytes | 4 bytes smaller |
| Debug file size | 122,954,768 bytes | 122,985,160 bytes | 30,392 bytes larger |

The full rational, curve-path, curve-region, containment, editing, and
all-feature API-surface benchmark gates completed. The all-feature test suite,
the 268-decision pathological Boolean workload, strict all-target Clippy, and
10,000 nightly libFuzzer algebraic-image runs under AddressSanitizer also
completed without an exactness or safety failure.

### Deferred implicit-conic contact coordinates

Implicit-conic replay already proves an exact pair of source parameters maps to
the same contact point. It formerly evaluated both algebraic coordinate images
immediately even though region Boolean topology only observes those coordinates
when it must deduplicate a contact vertex. Algebraic contacts now retain the
exact rational-Bezier source and algebraic parameter behind the existing
`RationalBezierIntersectionPointEvidence2::Algebraic` surface. The parameter
remains immediately available; x and y images are materialized once, through a
clone-shared cache, only if topology comparison requests them. Exact-parameter
contacts retain their previous eager path.

The one-cell pathological Boolean sentinel retained identical work: four
decided operations, nine candidate pairs, 48 fragments, two point
classifications, no blockers, and checksum 6. Callgrind measured 28,520,330
instructions before and 28,089,032 after, a reduction of 431,298 instructions
(1.51%). Heaptrack recorded 37,793 versus 36,802 allocations (2.62% fewer) and
2,942 versus 2,723 postprocessed temporary allocations (7.44% fewer). Peak RSS
fell from 11.63 to 11.47 MiB. Peak heap rose from 985.42 to 993.77 KiB and
reported retained memory rose from 210.97 to 213.02 KiB; these costs are
recorded rather than hidden by the allocation-count improvement.

Fifteen CPU-pinned, alternating executions of the complete 67-cell native
Boolean lane measured medians of 582.504 milliseconds before and 574.434
milliseconds after, a 1.39% reduction. Every execution completed 268 decided
operations over 603 candidate pairs and 3,248 fragments with no blocker and
checksum 6.

A same-compiler symbolized pathological executable changed as follows:

| Release artifact component | Eager coordinates | Deferred coordinates | Change |
| --- | ---: | ---: | ---: |
| Text | 4,866,059 bytes | 4,866,715 bytes | 656 bytes larger |
| Total loadable | 5,125,731 bytes | 5,129,827 bytes | 4,096 bytes larger |
| Debug file size | 124,856,728 bytes | 124,906,632 bytes | 49,904 bytes larger |

The workspace call-graph utility regenerated all source, test, benchmark,
example, and fuzz nodes for `hypercurve`, `hyperlattice`, `hyperlimit`,
`hyperreal`, and `hypersolve`. SCC-condensed depth stayed 4 for
`CurveRegion2::boolean_regions`, 9 for
`RationalBezier2::implicit_conic_intersection_contacts`, and 6 for the
contact-comparison helper; every reachable SCC remained a single node.

The final source passed the complete all-feature/all-target test run, strict
all-target Clippy, warning-denied rustdoc, the no-default-feature library/test
matrix, and `cargo bench --workspace --all-features`. The benchmark command
executed every benchmark target, including every immediate API lane and the
complete comparative target; no representative subset was substituted.

### Algebraic conic primary-absence short circuit

The implicit-conic replay maps each exact source parameter through a primary
conic chart before considering two equivalent fallback charts. For an
algebraic source parameter, the prepared rational-image route returns
`Decided(None)` only after proving that the chart image is disjoint from the
target parameter interval. The fallback charts represent the same nonsingular
conic parameter and therefore cannot recover an in-range value. Replay now
accepts that exact negative result immediately. An exact source parameter keeps
the old fallback behavior because its direct quotient-ring image also uses
`None` when the primary chart has a pole.

The one-cell pathological Boolean sentinel retained the same four decisions,
nine candidate pairs, 48 fragments, two point classifications, zero blockers,
and checksum 6. Callgrind fell from 28,089,644 to 24,958,182 instructions, a
reduction of 3,131,462 instructions (11.15%). Fifteen CPU-pinned alternating
runs of the complete 67-cell native Boolean lane measured medians of 546.624
milliseconds before and 467.197 milliseconds after, a 14.53% reduction. Every
run completed all 268 decisions over 603 candidate pairs and 3,248 fragments
with zero blockers and checksum 6. The final unpinned release all-benchmark run
completed the same lane in 464.411 milliseconds.

Heaptrack over matched one-cell executables changed as follows:

| Heap metric | Fallback charts after exact absence | Short circuit | Change |
| --- | ---: | ---: | ---: |
| Allocation events | 36,801 | 31,702 | 5,099 fewer (13.86%) |
| Postprocessed temporary allocations | 2,722 | 2,083 | 639 fewer (23.48%) |
| Peak heap | 993.77 KiB | 960.37 KiB | 33.40 KiB lower |
| Peak RSS | 11.45 MiB | 11.48 MiB | 0.03 MiB higher |
| Reported retained memory | 213.02 KiB | 179.62 KiB | 33.40 KiB lower |

A same-compiler symbolized pathological executable retained the same
5,129,827-byte total loadable size. Text grew by 144 bytes, BSS fell by 144
bytes, and the debug file grew by 2,616 bytes; the matched stripped file grew by
144 bytes. The workspace call-graph utility regenerated all source, test,
benchmark, example, and fuzz nodes across `hypercurve`, `hyperlattice`,
`hyperlimit`, `hyperreal`, and `hypersolve`. Its graph contains 41,973 nodes
and 71,153 edges. SCC-condensed reachable counts and depths were unchanged:
68/depth 4 for `CurveRegion2::boolean_regions`, 224/depth 9 for implicit-conic
contacts, 155/depth 8 for conic parameter recovery, and 48/depth 6 for contact
comparison; each reachable SCC remained a single node.

The final source passed the complete all-feature/all-target workspace test run,
the no-default-feature library/test matrix, strict all-target Clippy,
warning-denied rustdoc, and `cargo bench --workspace --all-features`. That
benchmark command executed every benchmark target, including all immediate API
and comparative lanes. AddressSanitizer fuzzing completed 10,000
algebraic-image runs and 10,000 region-Boolean runs. The heavier Bézier-region
fuzzer completed 10,381 target executions across fresh processes; its first
process stopped only at libFuzzer's cumulative 2 GiB RSS guard after 9,381
successful inputs, and the emitted input replayed alone in 38 milliseconds
without reproducing a target OOM.

No prepared API or carrier is removed by this change. It uses the existing
prepared algebraic-image proof to avoid redundant fallback work, so any future
prepared-surface removal remains subject to the complete gate below.

### Certified contact-source separation

Region Boolean topology deduplicates algebraic contact vertices by comparing
their exact affine coordinate images. Deferred implicit-conic contacts retain
the source rational Bezier and isolated source parameter, but the comparison
formerly resolved both coordinate images before proving that contacts from
widely separated source curves were unequal. Contact comparison now asks each
lazy point image for its source curve's certified bounds first. When both
rational Bezier weight sequences have a decided common sign, their exact
control hulls enclose the full affine images. Decided disjoint hulls therefore
prove point inequality without constructing either coordinate image. Overlap,
an uncertain weight sign, or nonparametric evidence falls through to the
existing exact represented-root comparison unchanged.

Regressions exercise both proof outcomes. Disjoint lazy sources remain
unresolved after comparison, while overlapping sources still resolve their
coordinate evidence and compare equal. The one-cell dispatch trace recorded 12
`source-bounds-disjoint` decisions and 40
`lazy-topology-deferred` endpoint images. It retained four decided operations,
nine candidate pairs, 48 fragments, two point classifications, no blockers,
and checksum 6. Rational temporaries fell from 16,267 to 15,701 (3.48%) and
GCDs from 186 to 156 (16.1%).

Callgrind over the matched one-cell exact Boolean workload fell from 24,958,182
to 23,457,930 instructions, a reduction of 1,500,252 instructions (6.01%).
Heaptrack changed as follows:

| Heap metric | Coordinate comparison | Source-hull rejection | Change |
| --- | ---: | ---: | ---: |
| Allocation events | 31,702 | 29,305 | 2,397 fewer (7.56%) |
| Postprocessed temporary allocations | 2,083 | 1,711 | 372 fewer (17.86%) |
| Peak heap | 960.37 KiB | 918.80 KiB | 41.57 KiB lower |
| Peak RSS | 11.48 MiB | 11.25 MiB | 0.23 MiB lower |
| Reported retained memory | 179.62 KiB | 169.54 KiB | 10.08 KiB lower |

The complete 67-cell release Boolean lane completed all 268 decisions over 603
candidate pairs and 3,248 fragments with zero blockers and checksum 6 in
450.579 milliseconds. The preceding checkpoint's final unpinned complete run
measured 464.411 milliseconds, so the observed reduction was 2.98%.

The exact prefilter adds code in exchange for removing substantially more
dynamic algebraic work. A same-compiler stripped pathological executable
changed as follows:

| Release artifact component | Coordinate comparison | Source-hull rejection | Change |
| --- | ---: | ---: | ---: |
| Text | 4,866,859 bytes | 4,877,009 bytes | 10,150 bytes larger |
| Total loadable | 5,129,827 bytes | 5,138,025 bytes | 8,198 bytes larger (0.160%) |
| Stripped file size | 5,129,360 bytes | 5,139,792 bytes | 10,432 bytes larger (0.203%) |

The workspace call-graph utility regenerated source, tests, benchmarks,
examples, and fuzz targets for `hypercurve`, `hyperlattice`, `hyperlimit`,
`hyperreal`, and `hypersolve`: 41,996 nodes and 71,186 edges. SCC-condensed
reachable counts/depths were 68/depth 4 for
`CurveRegion2::boolean_regions`, 224/depth 9 for implicit-conic contacts, and
60/depth 6 for contact comparison. Every reachable SCC remained a single node;
the Boolean and contact-comparison depths are unchanged.

The final source passed all-feature/all-target tests, the no-default-feature
library/test matrix, strict all-target Clippy, warning-denied rustdoc, and
`cargo bench --workspace --all-features`. That optimized command executed
every benchmark target, including every immediate API and comparative lane; no
representative subset was used. AddressSanitizer completed 10,000 region
Boolean runs and 10,000 algebraic-image runs without a target failure. Leak
detection alone was disabled because LeakSanitizer cannot run under the
managed ptrace environment.

No prepared API or implementation carrier is removed by this change.

### Retained-output-only Boolean fragment cloning

The immediate four-operation region Boolean path shares one classified split
topology across union, intersection, difference, and XOR. Result construction
formerly cloned every classified split fragment before applying the
operation-specific keep/discard action. The one-cell pathological workload
therefore cloned all 48 topology fragments four times even though discarded
fragments never entered an arrangement graph. Result construction now borrows
the shared classification through action selection and clones or reverses only
a retained output fragment. Every exact action, topology vertex, source index,
and traversal branch is unchanged.

Symbolized Callgrind attribution also ruled out an apparent adjacent hotspot:
all 182 `Curve2::point_at` calls and their 2,392,596 inclusive instructions
belong to benchmark fixture flattening, not Boolean result construction. On the
matched one-cell exact Boolean workload, total instructions fell from
23,525,066 to 23,446,849, a reduction of 78,217 instructions (0.33%).
Inclusive work in `build_boolean_region_from_topology` fell from 2,485,913 to
2,415,025 instructions (2.85%), and `CurveRegion2::boolean_regions` fell from
14,210,772 to 14,140,026 instructions (0.50%). The workload retained four
decisions, nine candidate pairs, 48 fragments, two point classifications, zero
blockers, and checksum 6. Its dispatch counts and 15,701 rational temporaries,
54 reductions, and 156 GCDs were unchanged.

The removed clones share their backing evidence and therefore were reference
count traffic rather than heap allocations. Heaptrack accordingly remained at
29,305 allocation events, 1,711 postprocessed temporary allocations, 918.80
KiB peak heap, and 169.54 KiB reported retained memory. Peak RSS including
Heaptrack overhead measured 11.27 MiB versus a matched 11.26 MiB baseline, a
0.01 MiB increase. A same-compiler default-feature release artifact lost 244
text bytes and four total loadable bytes; the stripped file shrank by 240
bytes, from 5,139,792 to 5,139,552 bytes.

The workspace call-graph utility regenerated source, tests, benchmarks,
examples, and fuzz targets for `hypercurve`, `hyperlattice`, `hyperlimit`,
`hyperreal`, and `hypersolve`: 41,997 nodes and 71,186 edges. Replacing the
parser's heuristic `.cloned()` target with an explicit fragment `clone` adds
one named leaf but no edge or depth. SCC-condensed reachable counts/depths were
68/depth 4 for `CurveRegion2::boolean_regions`, 75/depth 7 for Boolean result
construction, 224/depth 9 for implicit-conic contacts, and 60/depth 6 for
contact comparison. Every reachable SCC remained a single node.

The final source passed all-feature/all-target tests, the no-default-feature
library/test matrix, strict all-target Clippy, warning-denied rustdoc, and the
unfiltered `cargo bench --workspace --all-features` command. That optimized
command executed every benchmark target and lane. The complete 67-cell
pathological workload decided all 268 exact Booleans over 603 candidate pairs
and 3,248 fragments with no blocker and checksum 6. AddressSanitizer completed
10,000 region-Boolean runs and 10,000 algebraic-image runs without a target
failure. Leak detection alone remained disabled for the managed ptrace
environment.

No prepared API or implementation carrier is removed by this change.

### Connectivity-first retained Boolean endpoints

Retained arrangement traversal formerly built tangent evidence for every
materialized endpoint before it knew whether tangent ordering was needed.
Region Boolean construction already carries certified successor choices from
the classified split topology. When that evidence completely determines every
multi-successor vertex, endpoint tangents and their higher derivatives are
unobserved work.

Traversal with certified successors now builds a connectivity-only endpoint
view first. It retains exact endpoint coordinates and topology vertices but
does not construct first-, second-, or third-derivative evidence. If any
multi-successor vertex lacks a valid certified successor, traversal discards
that partial view and rebuilds the complete tangent-order view before choosing
a branch. The public tangent-ordered traversal still requests the complete
view immediately. A zero-tangent regression proves that certified branch-free
traversal no longer observes an unused tangent, while the existing partial
successor regression proves that fallback still rebuilds and applies all
higher-order exact evidence.

The matched one-cell pathological Boolean workload retained four decided
operations, nine candidate pairs, 48 fragments, two point classifications,
zero blockers, and checksum 6. Its trace used the connectivity-first path four
times and never rebuilt tangent order. It retained 40 lazy topology-keyed
endpoint images and 12 contact-source bound rejections. Rational reductions
and GCDs stayed at 54 and 156; rational temporaries fell from 15,701 to 14,252,
a 9.23% reduction.

Symbolized Callgrind attribution changed as follows:

| Inclusive instruction scope | Complete endpoint view | Connectivity first | Change |
| --- | ---: | ---: | ---: |
| Whole one-cell workload | 23,446,849 | 22,284,706 | 1,162,143 fewer (4.96%) |
| `CurveRegion2::boolean_regions` | 14,140,026 | 12,989,614 | 1,150,412 fewer (8.14%) |
| Shared Boolean result construction | 3,716,114 | 2,565,842 | 1,150,272 fewer (30.95%) |
| One result-region build | 2,415,025 | 1,264,692 | 1,150,333 fewer (47.63%) |
| Retained arrangement traversal | 2,104,569 | 962,607 | 1,141,962 fewer (54.26%) |

The old path made 78 native
`endpoint_data_with_higher_derivatives` calls costing 1,038,787 inclusive
instructions. The connectivity-only workload makes none of those calls.
Fixture flattening remains outside the changed Boolean path.

Heaptrack over same-compiler, one-cell executables changed as follows:

| Heap metric | Complete endpoint view | Connectivity first | Change |
| --- | ---: | ---: | ---: |
| Allocation events | 29,305 | 28,215 | 1,090 fewer (3.72%) |
| Postprocessed temporary allocations | 1,711 | 1,663 | 48 fewer (2.81%) |
| Peak heap | 918.80 KiB | 881.22 KiB | 37.58 KiB lower (4.09%) |
| Peak RSS | 11.27 MiB | 11.14 MiB | 0.13 MiB lower |
| Reported retained memory | 169.54 KiB | 155.82 KiB | 13.72 KiB lower (8.09%) |

A matched default-feature release pathological executable also shrank:

| Release artifact component | Complete endpoint view | Connectivity first | Change |
| --- | ---: | ---: | ---: |
| Text | 4,876,765 bytes | 4,873,209 bytes | 3,556 bytes smaller |
| Total loadable | 5,138,021 bytes | 5,133,921 bytes | 4,100 bytes smaller (0.080%) |
| Stripped file size | 5,139,552 bytes | 5,135,944 bytes | 3,608 bytes smaller (0.070%) |

The unfiltered optimized `cargo bench --workspace --all-features` command
executed every benchmark target and lane. The affected immediate API lanes
completed at 16.173 microseconds per union, 94.248 microseconds per four-op
region Boolean batch, and 111.578 microseconds per immediate curve-path Boolean
batch, with their exact checksums unchanged. The complete comparative matrix
ran rectangle and 64-, 256-, and 1,024-vertex polygon Booleans across all
implementations, as well as every offset and NURBS comparison; no
representative subset was substituted. The release 100 MiB pathological lane
completed all 268 exact Booleans over 603 candidate pairs and 3,248 fragments
with no blocker and checksum 6 in 440.582 milliseconds.

The workspace call-graph utility regenerated source, test, benchmark, example,
and fuzz nodes for `hypercurve`, `hyperlattice`, `hyperlimit`, `hyperreal`, and
`hypersolve`: 41,999 nodes and 71,199 edges. SCC-condensed reachable
counts/depths stayed 68/depth 4 for `CurveRegion2::boolean_regions` and
75/depth 7 for Boolean result construction. The private retained traversal
gained two reachable leaf nodes, from 228 to 230, while staying depth 11.
Implicit-conic contacts remained 224/depth 9 and contact comparison remained
60/depth 6. Every reachable SCC remained a single node.

The final source passed the complete all-feature/all-target workspace test run,
the no-default-feature library/test matrix, strict all-target Clippy,
warning-denied rustdoc, and the full optimized benchmark command above.
AddressSanitizer completed 10,000 region-Boolean runs and 10,000
algebraic-image runs without a target failure; leak detection alone remained
disabled for the managed ptrace environment.

No prepared API or implementation carrier is removed by this change.

### Topology-only retained Boolean connectivity

The connectivity-first traversal still cloned exact endpoint coordinates for
materialized fragments. Those coordinates are necessary when a graph mixes
topology-keyed and unkeyed endpoints, because exact coordinates provide the
fallback join. Region Boolean output graphs are stronger: every start and end
already carries a topology vertex from the shared classified split topology.
When that graph-wide invariant holds, endpoint equality is decided entirely by
vertex identity.

Certified traversal now detects complete topology coverage once and constructs
endpoint records containing only the two topology vertices. Mixed or unkeyed
graphs keep the previous exact-coordinate connectivity path, and incomplete
successor evidence still rebuilds full first-, second-, and third-derivative
tangent evidence. A regression deliberately gives two joined topology
fragments different endpoint coordinates and proves that authoritative
topology connects them without observing either coordinate. Existing mixed-key
and tangent-rebuild regressions continue to cover both fallbacks.

The matched one-cell workload retained four exact decisions, nine candidate
pairs, 48 fragments, two point classifications, zero blockers, and checksum 6.
Its trace used `topology-connectivity-first` four times and never rebuilt
tangent order. Rational reductions and GCDs stayed at 54 and 156; temporaries
fell from 14,252 to 13,577, a 4.74% reduction.

| Inclusive instruction scope | Coordinate connectivity | Topology only | Change |
| --- | ---: | ---: | ---: |
| Whole one-cell workload | 22,284,706 | 21,550,160 | 734,546 fewer (3.30%) |
| `CurveRegion2::boolean_regions` | 12,989,614 | 12,256,949 | 732,665 fewer (5.64%) |
| Shared Boolean result construction | 2,565,842 | 1,832,951 | 732,891 fewer (28.56%) |
| One result-region build | 1,264,692 | 531,005 | 733,687 fewer (58.01%) |
| Retained arrangement traversal | 962,607 | 262,699 | 699,908 fewer (72.71%) |

Heaptrack recorded 28,215 versus 27,599 allocations, 616 fewer (2.18%).
Postprocessed temporary allocations stayed at 1,663. Peak heap fell from
881.22 to 873.91 KiB, while reported retained memory stayed at 155.82 KiB and
peak RSS including Heaptrack overhead rose from 11.14 to 11.26 MiB. The
same-compiler stripped pathological executable grew from 5,135,944 to
5,140,448 bytes, a recorded 4,504-byte (0.088%) tradeoff.

The unfiltered optimized `cargo bench --workspace --all-features` command again
executed every benchmark target and lane. The affected release API target
completed at 15.987 microseconds per immediate union and 96.865 microseconds
per immediate four-operation batch with exact checksums unchanged. The complete
67-cell pathological lane decided all 268 exact Booleans over 603 candidate
pairs and 3,248 fragments with zero blockers and checksum 6 in 433.937
milliseconds, versus 440.582 milliseconds at the preceding checkpoint. Every
competitor and 64-, 256-, and 1,024-vertex comparative lane ran; no
representative subset was substituted.

The workspace call-graph utility regenerated all source, test, benchmark,
example, and fuzz targets across the five hyper crates: 42,010 nodes and 71,225
edges. Public SCC-condensed counts/depths stayed 68/depth 4 for
`CurveRegion2::boolean_regions` and 75/depth 7 for result construction. The
private retained traversal grew from 230 to 236 reachable singleton SCCs while
remaining depth 11; every reachable SCC remains a single node.

The final source passed all-feature/all-target tests, the no-default-feature
library/test matrix, strict all-target Clippy, warning-denied rustdoc, and the
full optimized benchmark command. AddressSanitizer completed 10,000
region-Boolean and 10,000 algebraic-image runs without a target failure. Leak
detection alone remained disabled for the managed ptrace environment.

No prepared API or implementation carrier is removed by this change.

### Cross-stack prepared-removal gate

Prepared implementation surfaces below Hypercurve are removed only after two
ordered gates. The first gate covers every immediately affected public API:
exact-result and failure-boundary regressions, executed release benchmarks,
Callgrind instructions, Heaptrack allocations, loadable and file size, and
static callgraph depth. A failure at this tier is reverted before broader
validation. A passing candidate must then run correctness and the complete
executed benchmark suite, including every benchmark target, for all
Hyper crates. A representative subset cannot substitute for this gate.
Relevant sanitizer fuzzers remain the final cross-stack correctness tier.

Run `scripts/prepared-removal-all-hyper-gate.sh` from this crate with
`--immediate-evidence PATH --artifacts DIR`. The driver requires a
nonempty regular report and records its SHA-256 digest. Reviewers must
check its contents. Use a separate output directory per run. The driver
records the Git revision and short status before the commands and after
success. Archive any uncommitted changes separately.

Cargo selects the entire workspace even when launched inside a member.
The driver runs locked all-feature, all-target correctness tests once in
the root workspace and once in the separate Hypervoxel workspace, then
all-feature workspace benchmarks in the same order. This includes the
other members of both workspaces. Logs use the `root` and `hypervoxel`
prefixes. A failed command stops the run and can leave partial logs.
The mutually exclusive `--correctness-only` and `--performance-only`
options each run only one phase. Accept each candidate-versus-baseline
result explicitly before removal. Successful command exits alone do
not establish equivalent results or performance.

The attempted immediate replacement for Hypersolve's shared-denominator
rational-image carrier stopped at the first gate. Although denominator and
source-polynomial reuse and x-before-y short circuiting were preserved, the
best pair-return form raised the complete algebraic-parameter Callgrind count
from 9,570,229,121 to 9,586,812,181 instructions (0.17%); moving the two large
evidence reports accounted for 7,880,394 `memcpy` instructions. An output-slot
variant reached 9,598,735,012 instructions and added 4,092 loadable bytes.
Both were reverted. A separate local experiment replacing the conic chart's
small absence vector saved 18 allocations but was instruction-neutral and
added 712 text bytes plus one 4 KiB loadable page, so it was also reverted.
These rejected results prevent API simplification from silently weakening the
current performance envelope.

### Closed curve-operation policy

`CurvePolicy` is now the only public numeric-policy type. Its private state
admits two valid constructions: certified topology, or an explicitly
toleranced edge preview. The redundant `ExactSymbolic` label, separately
public `NumericMode` and `Tolerance` types, mutable predicate policy, and public
fields are removed. Exact decisions retain the strict Hyperlimit predicate
policy; the old exact-symbolic cache bypasses were removed because those
caches contain lossless exact evidence.

The release containment and intersection gates were run serially before and
after the change. Because repeated sub-microsecond wall-clock passes moved by
more than the candidate/control deltas, the committed pre-change tree was also
built in a local sibling clone and interleaved with the candidate. Wins and
losses reversed between adjacent passes, and every candidate timing band
overlapped its unchanged control band. The final private representation and
crate-internal reads preserve the pre-change field order, discriminants, and
strict predicate-policy storage, so the public simplification does not insert
an accessor boundary or alter a topology algorithm.

Representative final candidate and immediately adjacent unchanged-control
passes were:

| Containment case | Candidate | Unchanged control |
| --- | ---: | ---: |
| Contour bounding-box miss | 439 ns | 420 ns |
| 64-point batched bounding-box miss | 6.262 us | 6.329 us |
| Sparse-region outside | 32.440 us | 33.051 us |
| Sparse-region single hit | 54.266 us | 52.808 us |
| 64-point batched sparse region | 831.960 us | 821.772 us |
| Sparse-region filled area | 14.166 us | 14.192 us |

| Intersection case | Candidate | Unchanged control |
| --- | ---: | ---: |
| Line/circle secant relation | 1.936 us | 1.974 us |
| Circle/circle secant relation | 568 ns | 512 ns |
| Same-circle arc overlap | 6.710 us | 6.649 us |
| Same-circle endpoint pair | 4.334 us | 4.346 us |
| Two-point arc crossing | 1.849 us | 1.780 us |
| Sparse 160-segment self contacts | 120.873 us | 124.567 us |
| Sparse 160-segment curve intersections | 21.732 us | 21.582 us |
| Sparse 120-contour region events | 2.475 us | 2.426 us |

Earlier candidate passes reached 421 ns for the contour miss, 31.424 us for
sparse outside classification, 52.346 us for the single-hit case, 121.277 us
for sparse self contacts, and 1.872 us for the line/circle relation. The
unchanged controls varied comparably, including 420--445 ns for the contour
miss, 13.409--14.435 us for filled area, 1.974--2.086 us for the line/circle
relation, and 6.512--6.798 us for same-circle overlap. There is no repeatable
performance regression within the observed machine-noise envelope.

Correctness validation covered the all-feature library and integration suite,
the no-default-feature library and integration suite, the UI example, and all
in-workspace direct consumers (`csgrs`, `hyperbrep`, `hypercircuit`,
`hyperdrc`, `hyperpack`, and `synaps-cad`).

### Retain immediate line-orientation evidence

These measurements cover the migration from `PreparedLine2` to explicit
endpoints and separate `Line2Orientation` evidence. Retaining both certified
dyadic and exact-word filters across containment queries avoided rebuilding
them for each point. The current line and arc queries borrow the endpoints
through the orientation itself. The measurements below predate that change.

Two serialized release runs before and after the migration showed no
regression. The affected single-hit and batched sparse-region paths improved
slightly, while unrelated controls remained within their observed run-to-run
variation:

| Containment case | Before range | After range |
| --- | ---: | ---: |
| Contour bounding-box miss | 442--451 ns | 430--440 ns |
| 64-point batched bounding-box miss | 6.205--6.471 us | 6.392--6.712 us |
| Sparse-region outside | 32.521--32.948 us | 32.471--32.623 us |
| Sparse-region single hit | 52.099--56.555 us | 53.415--54.387 us |
| 64-point batched sparse region | 830.291--845.751 us | 825.186--830.554 us |
| Sparse-region filled area | 13.538--14.050 us | 14.054--14.240 us |

### Immediate arrangement reports

These measurements describe historical reporting interfaces. Unordered
arrangement now returns `CurveRegion2` through the common exact-result type;
its former report, stage, and eager summary computation have been removed.
Counts and native views are requested on the region. The historical timings
below do not measure that later removal.

The unordered line/arc arrangement API now returns an immediate
`RegionArrangement2` with a semantic `RegionArrangementReport2`. Public
`ExactCurveArrangement*Cache2`, bucket, reference, and fact carriers, along
with cache-returning accessors, are gone from the crate root and generated
documentation. The result and report expose output, blocker, count, and
provenance facts directly; private caches remain an implementation detail.
The curved arrangement result then followed the same `report()` vocabulary.

The first pre-change serialized editing run measured 21.046 us for the line
arrangement, 21.473 us for the native line/arc arrangement, and 3 ns for report
replay. Candidate wall-clock samples varied enough to make a comparison
against that one run ambiguous, so the committed pre-change tree was built in
an isolated sibling checkout. Five pre-change runs and then five candidate
runs used their already-built release executables serially in the same
session. Medians were:

| Editing case | Pre-change | Immediate report | Change |
| --- | ---: | ---: | ---: |
| Boundary-contour control | 15.446 us | 15.257 us | -1.2% |
| Unordered line arrangement | 21.697 us | 21.428 us | -1.2% |
| Unordered native line/arc arrangement | 22.015 us | 22.385 us | +1.7% |
| Arrangement report replay | 274.292 us / 100k | 279.281 us / 100k | +1.8% |

Checksums and observed fact totals were unchanged. The immediate surface
therefore introduces no repeatable performance regression: both affected
increases remain below 2%, and every five-run candidate range overlaps its
pre-change range.

Correctness validation covered all all-feature Hypercurve tests, including
the retired curved-region Boolean corpus and pathological workload, strict
all-target Clippy, warning-free rustdoc, the focused immediate arrangement
tests, and compilation of every fuzz target.

### Single immediate arrangement result

`RegionArrangementReport2` and the `report()` / `into_report()` transitions
have now been retired. `RegionArrangement2` owns its shared immutable facts,
summary, and optional region directly, so callers inspect the completed
operation without entering a second report lifecycle. At this checkpoint,
the curved arrangement result used the same ownership model after immediately
promoting native output and exposed its summary, status, blocker, and source count. Three duplicate
source-cache fields that became unreachable with the report wrapper were also
removed.

Three serialized editing runs of the committed pre-change tree in an isolated
checkout and three candidate runs produced the following ranges and medians:

| Editing case | Pre-change range (median) | Immediate-only range (median) | Median change |
| --- | ---: | ---: | ---: |
| Boundary-contour control | 15.252--15.669 us (15.414 us) | 15.528--15.673 us (15.632 us) | +1.4% |
| Unordered line arrangement | 22.265--22.596 us (22.534 us) | 21.901--22.928 us (22.620 us) | +0.4% |
| Unordered native line/arc arrangement | 22.691--22.958 us (22.830 us) | 22.613--23.128 us (22.994 us) | +0.7% |
| Immediate evidence replay | 274.141--282.661 us / 100k (277.530 us) | 129.212--130.491 us / 100k (129.861 us) | -53.2% |

All construction ranges overlap, and their sub-percent affected median changes
are smaller than the control movement. The replay case intentionally measures
the new direct borrow instead of cloning the retired report wrapper; checksums
remain identical.

### Completed overlap-split terminology

Linear and rational overlap-refinement results now expose
`overlap_splits()` instead of `split_plan()`. The refinement call has already
derived, applied, resolved, and validated every returned split, so the new
name describes completed immutable evidence rather than implying a deferred
operation.

The serialized 64-curve full-overlap workflow measured 636.574 us/iteration
before the rename. Two post-change runs measured 647.987 and
590.214 us/iteration with the same 25,800 checksum. The post-change range
straddles the baseline and the confirmation is 7.3% faster, so this
terminology-only API change introduces no measurable regression.

### General-rational cache-state boundary

`RationalBezier2` now exposes exact evaluation, derivative, containment,
intersection, and elevation results without exposing whether its private
homogeneous control or power-basis cells are populated. Clone-sharing and lazy
retention are unchanged; tests compare the repeated exact results instead of
observing representation state.

The full serialized rational-Bezier benchmark showed stable or improved core
paths. Because its default 64-control sentinel runs only ten iterations, the
committed pre-change tree and candidate were also built in isolated sibling
directories and run alternately for 1,000 iterations. Pre-change/candidate
times were 484.376/477.364 us for cold evaluation, 8.115/8.009 us for retained
evaluation, and 628.701/619.791 us for exact splitting. Checksums were
unchanged, and each candidate result is about 1.3--1.4% faster.

### Algebraic-parameter cache-state boundary

`BezierAlgebraicParameter2` now exposes represented rational roots directly,
without exposing whether the clone-shared reconstruction cell is populated.
The immediate accessor keeps a small inline retained-result path and delegates
first-use reconstruction to a private helper. Its focused replay sentinel was
lengthened from 5,000 to 500,000 calls so sub-microsecond comparisons are
meaningful.

Three serialized runs of isolated pre-change and final binaries showed no
regression. Replaying 500,000 represented roots took 17.248--18.773 ms before
and 16.966--17.371 ms after. Refined ordering overlapped at
11.768--12.326 us versus 11.975--12.178 us, while polynomial point/tangent
images improved from 2.559--2.772 us to 2.518--2.634 us. Every checksum was
unchanged.

### Rational-operation cache-state boundary

Completed rational-Bezier topology and degree-elevation carriers now expose
their arrangement and elevated curves directly, without public
`is_*_cached` probes. Repeated views, owned arrangements, elevated curves, and
retained failure results remain clone-shared and are tested by value.

Serialized isolated pre-change/candidate binaries measured the immediate
topology workflow at 99.628/95.708 us, cold degree elevation at
25.614/25.340 us per curve, and 100,000 retained elevations at
652.916/513.835 us. The full rational benchmark kept every checksum unchanged;
the two additional candidate runs also placed topology and cold elevation
within their observed pre-change variation.

### Intersection-topology cache-state boundary

Intersection topology, path Boolean selections, and retained overlap graphs
now expose their immediate arrangement, traversal, region, and overlap
evidence results without public cache-state probes. Clone-sharing remains
private; tests verify repeated borrowed-result identity or exact value
equality.

Serialized curve-path runs measured immediate topology at 21.563 us before
and 20.638--21.174 us after. The four retained line, arc, nonlinear, and
circle-region replays remained 2--6 ns. The Boolean batch baseline of
115.729 us was bracketed by 112.772 and 123.095 us candidate runs. The
64-curve full-overlap workflow similarly moved from 600.337 us to a candidate
range of 587.604--614.277 us with the same 25,800 checksum.

### NURBS editing cache-state boundary

NURBS knot insertion, exact knot removal, span elevation, and
continuity-preserving carrier elevation now return their immediate results
without public cache-state probes. Equal requests, failures, and blockers
remain privately retained across clones; tests verify repeated exact results
and shared retained data directly.

Serialized `bspline` runs measured cold batch insertion at 5.268 us before and
4.775--5.008 us after, exact knot removal at 7.040 us before and
6.331--6.566 us after, and exact span elevation at 37.907 us before and
36.633--37.500 us after. Continuity-preserving elevation measured 79.279 us
before and 78.746 us in the confirming candidate run. Retained operations
remained 3--34 ns.

### Spline representation cache-state boundary

Polynomial splines and NURBS now expose their immediate Bezier decomposition
and exact evaluation results without public decomposition or rational-span
cache-state probes. Decompositions remain clone-shared borrowed values, and
tests verify identity or repeated exact evaluation directly.

The serialized `bspline` baseline/candidate measured polynomial retained
decomposition at 2/2 ns, general rational evaluation at 962/936 ns, its first
derivative at 2.950/2.866 us, and derivatives one through three at
10.648/9.997 us. The 256-control NURBS cold decomposition measured
1.912/1.907 ms and retained evaluation measured 9.840/9.790 us.

### Curve and path result cache-state boundary

Top-level curves and paths now expose bounds, native fragments, closed Bezier
boundaries, and exact derivatives directly without public cache-state probes.
Borrowed result lifetimes and private clone sharing are unchanged; tests
verify repeated exact derivatives instead of cache transitions.

Serialized `arc` baseline/candidate runs measured retained native promotion at
2/2 ns, top-level evaluation at 7.398/7.380 us, 256-arc cold native promotion
at 1.506/1.401 ms, and its retained replay at 8/7 ns. Serialized `curve_path`
runs kept retained path promotion at 2/2 ns and immediate topology at
21.073/20.836 us.

### Curve-region result cache-state boundary

Curve regions now expose classification, native-contour eligibility, boundary
roles, exact rational evaluation, and signed area through their result APIs
without public cache-state probes. Clone-shared retention remains private;
tests verify repeated classification and area results across clones.

Serialized `bezier_region` runs measured algebraic ray classification at
76.196 us before and 75.368--77.510 us after, clone-retained curve-region
classification at 35.781 us before and 35.932--37.578 us after, native signed
depth at 1.197 us before and 1.192--1.334 us after, and retained algebraic
classification at 27.837 us before and 27.703--27.884 us after. The serialized
`editing` signed-area gate improved cold computation from 11.010 to 10.249 us
and 100,000 clone replays from 32 to 31 ns each.

### Immediate curve-region classification path

Curve-region classification no longer runs a separate eager preparation phase
that populated native boundaries, bounds, rational evaluators, and line-image
state together. Immediate native line/arc queries now retain only their result;
unsupported carriers fall through to the exact boundary representation, which
initializes only the data that representation consumes.

Against the immediately preceding serialized run, two candidate
`bezier_region` runs measured retained curve-region classification at
35.674--36.017 us versus 35.932 us, native signed depth at 1.185--1.196 us
versus 1.192 us, algebraic classification at 27.333--28.293 us versus
27.703 us, and algebraic line-role evidence at 58.883--60.406 us versus
59.425 us.

### Retained structural-fact collapse

Circular arcs now retain `CircularArc2Facts` lazily in their existing shared
geometry allocation. The one-word `CircularArc2` handle and 48-byte
`Segment2` ceiling are unchanged, and the fact packet allocates only after a
caller requests it. A permanent replay row improved from 470 ns to 3--5 ns per
query, about 117x.

Prepared line and arc query objects no longer duplicate
`LineSeg2Facts`/`CircularArc2Facts` solely for equality. Their Hyperlimit
orientation evidence already retains the fixed-input facts and filters used by
classification. Curve-string and exact-region evidence paths that only need a
segment family now call the constant-time `Segment2::kind()` discriminator
instead of scanning every scalar into a complete fact packet.

The serialized neighboring rows remained stable after the collapse: major arc
containment 9.35 us, top-level evaluation 7.19 us, inverse-witness replay
1.56 us, 256-arc sparse path intersection 1.11 ms, and 256-arc region
containment 0.992 ms.

Point and line fact caches were rejected because they would violate the
one-pointer point layout or consume the 48-byte line/segment budget. Inline
Bezier caches were also rejected because the workspace call graph found no
production repeated-fact consumer; general rational Bezier, spline, NURBS,
top-level curve/path, and curved-region owners already retain the expensive
derived evidence their algorithms use.

### One-byte curve context and explicit preview boundary

The predicate-only `CurveContext` replaces `CurvePolicy` throughout the
crate, tests, benchmarks, fuzz targets, examples, and standalone UI. There is
no compatibility alias. `CurveContext` is a one-byte transparent value whose
public states map exactly to Hyperlimit `STRICT` and `APPROXIMATE_512`.
Lossy display tolerances moved into validated `CurvePreviewOptions`, which
scopes preview-only evidence to one synchronous closure and cannot be used as
certified topology or construction provenance.

An initial implementation consulted thread-local preview state at every
predicate site. Repeated pathological runs exposed a roughly 3% strict-path
regression, so that design was rejected. The final representation carries a
private preview tag in the otherwise unused context bits and only enters the
cold, non-inlined thread-local tolerance lookup when the tag is present.

Nine final-source pre-change/candidate pairs were run interleaved, reversing
execution order on alternate pairs. The complete mixed-family, mixed-`Real`
100 MiB Boolean workload produced identical topology in every run: 67
completed cells, 603 candidate carrier pairs, 3,248 fragments, 134 point
classifications, 268 decided operations, no blockers, and checksum 6.

| Pathological all-operation Boolean | Pre-change | One-byte context | Change |
| --- | ---: | ---: | ---: |
| Range | 470.718--493.192 ms | 469.766--494.102 ms | overlapping |
| Median | 480.842 ms | 481.742 ms | +0.2% |

The standalone comparative benchmark also showed no repeatable small-rectangle
regression: 32,768-iteration interleaved controls measured 4,910.7 and
4,865.5 ns, while candidates measured 4,875.5 and 4,693.3 ns. The release
pathological executable grew from 5,523,105 to 5,535,425 bytes (+12,320,
0.22%) relative to the immediately preceding checkpoint, and by 4,132 bytes
(0.075%) relative to the frozen consolidation baseline. This temporary Phase
1 size debt is recorded for repayment when the superseded policy and legacy
engines are deleted.

Validation covered the complete all-feature suite (including the 170-second
exact CurveRegion2 fuzz corpus and all 268 pathological operations), all-target
Clippy with warnings denied, no-default-feature compilation, every fuzz
target, the standalone UI, formatting, and diff whitespace checks.

### Compact `CurveRegion2` shared carrier

`CurveRegion2` is now a one-word shared handle. Immutable boundary and loop
semantics plus their lazy exact caches live in one `Arc` allocation instead of
copying the boundary vector while independently sharing six cache allocations.
All empty values reuse one process-wide data allocation. Clones therefore
share geometry and computed exact area, consuming a uniquely owned value still
moves out its loop vector, and consuming a shared clone returns independent
owned loops without affecting the source.

The handle shrank from 112 to 8 bytes. The boxed four-region payload inside
`CurveRegionBooleanResults2` consequently shrank from 448 to 32 bytes while
the result wrapper remains 40 bytes. A permanent carrier-only mode in the
`bezier_region` benchmark times one million nonempty clones and one million
empty constructions. Fifteen parent/candidate process pairs were interleaved
with reversed order:

| Carrier operation | Parent median | Shared-carrier median | Change |
| --- | ---: | ---: | ---: |
| 1,000,000 nonempty clones | 314.899 ms | 3.728 ms | -98.8%; 84.5x |
| 1,000,000 empty constructions | 119.232 ms | 3.128 ms | -97.4%; 38.1x |

An isolated Heaptrack run recorded 12,000,166 allocation calls for the parent
and 151 process/fixture allocations for the candidate. The candidate's two
million timed carrier operations added no heap allocations; the change
eliminated 12,000,015 calls from this workload.

Nine interleaved pathological runs retained exactly 67 cells, 603 candidate
pairs, 3,248 fragments, 134 point classifications, 268 decided operations, no
blockers, and checksum 6. The all-four Boolean median moved from 470.503 to
473.041 ms (+0.54%) with overlapping ranges. Eleven interleaved construction
runs moved from 79.137 to 76.650 ms (-3.1%) with overlapping ranges. Full-run
Heaptrack allocation calls fell from 8,250,415 to 8,248,405 and peak heap from
36.22 to 36.20 MiB.

The release pathological executable fell 4,080 bytes, from 5,535,425 to
5,531,345 bytes. It is now only 52 bytes larger than the frozen consolidation
baseline, repaying essentially all native size debt from the one-byte context
checkpoint.

Validation passed the complete all-feature suite, including the 173.86-second
exact Boolean corpus and all 268 pathological operations; all-feature
all-target and no-default library/test Clippy with warnings denied;
no-default all-target compilation; every fuzz-target build; and all 37
standalone UI tests, including its 333.28-second shared Boolean scene. The
warning-denied all-feature rustdoc and standalone release WASM build also pass.
The no-default test runner still exposes predicate-dependent rational-moment
and arc assertions that also fail at the paired parent revision; this
checkpoint does not hide or claim to repair that pre-existing feature-contract
defect.
Machine-readable samples and provenance are in
[`2026-07-31-compact-curve-region-carrier.json`](benchmarks/checkpoints/2026-07-31-compact-curve-region-carrier.json).

### Policy-explicit `CurveRegion2` construction

Boundary-path promotion, native/retained loop validation, retained arrangement
materialization, and signed-area/nesting evidence now receive the caller's
`CurveContext`. The authoritative `CurveRegion2` boundary-path constructor no
longer enters the policy-free cached Bezier boundary path. A symbolic closure
whose endpoints differ structurally as `pi + e` and `e + pi` is therefore a
typed `Construction/RealSign` blocker under `STRICT`; `APPROXIMATE_512`
decides the same terminal equality and the operation observation records
`Approximate512Consumed`. No compatibility overload preserves the old
policy-free surface.

The complete all-feature suite passed with 251 unit tests, the 167.01-second
exact CurveRegion2 Boolean corpus, and all 268 pathological operations. The
all-feature/no-default warning-denied matrices, fuzz targets, rustdoc, and the
affected standalone UI paths also pass.

Five release pathological processes retained exactly 67 cells, 603 candidate
pairs, 3,248 fragments, 134 point classifications, 268 decided operations, no
blockers, and checksum 6. The all-four Boolean median was 470.731 ms versus
473.041 ms at the immediately preceding checkpoint (-0.49%, overlapping
ranges). The release executable fell from 5,531,345 to 5,523,149 bytes
(-8,196 bytes, -0.15%).

Two production `STRICT` references remain in `bezier_region.rs`: both are
conservative rational-line symbolic-area capability probes. They do not admit
topology or construct `CurveRegion2`; they belong to the forthcoming
policy-explicit measurement/evaluation API cutover.

Machine-readable samples and provenance are in
[`2026-07-31-policy-explicit-curve-region-construction.json`](benchmarks/checkpoints/2026-07-31-policy-explicit-curve-region-construction.json).

### Explicit construction outcomes

Every predicate-bearing public `CurveRegion2` constructor and arrangement
entry point now returns `CurveOutcome<T>` across `d7bc1ab` and the retained
traversal completion `cd11bb4`. Construction therefore cannot silently discard
an Approximate-512 terminal decision. Internal composition uses private raw
builders under one outer observation frame, so the geometry is built once and
certainty is aggregated once. The same contract applies when exact line-role
evidence is promoted back into the authoritative region. No dereference or
implicit-value compatibility shim was added.

The complete all-feature suite passed with 251 unit tests, the 173.92-second
exact CurveRegion2 Boolean corpus, and all 268 pathological operations. Both
warning-denied feature matrices, fuzz targets, rustdoc, and all 37 standalone
UI tests also pass.

Seven uncontended release processes retained exactly 67 cells, 603 candidate
pairs, 3,248 fragments, 134 point classifications, 268 decided operations, no
blockers, and checksum 6. The all-four Boolean median was 475.984 ms, 1.12%
above the preceding 470.731 ms checkpoint and 0.96% above the frozen
471.450 ms baseline, with overlapping ranges and one retained scheduler
outlier. The separately timed construction median was 74.537 ms, 2.76% below
the compact-carrier checkpoint. The release executable fell another 16,380
bytes to 5,506,769 bytes, 0.44% below the frozen baseline.

The seven-sample competitive lane remains stable against the frozen
Hypercurve medians (all movements within 5.2%). Hypercurve measured 4.765 us
for a tiny rectangle union, 36.380 us at 64-star intersection, 425.674 us at
256 vertices, and 5.170 ms at 1,024 vertices. The finite engines retain their
small-input advantage; Hypercurve is 1.50--1.61 times faster than iOverlay and
Cavalier Contours at 256 vertices, and 1.94--3.80 times faster at 1,024
vertices. The exact certified cubic-offset and general NURBS lanes remain much
slower than heuristic/finite competitors and are explicit optimization
targets, not like-for-like exactness comparisons.

Machine-readable samples, competitive medians, validation, binary size, and
call-graph evidence are in
[`2026-07-31-curve-region-construction-outcomes.json`](benchmarks/checkpoints/2026-07-31-curve-region-construction-outcomes.json).

### Explicit query outcomes

Every predicate-bearing public `CurveRegion2` read/query operation now returns
`CurveOutcome<T>`: point classification and signed depth, filled area and
bounds, loop roles/profiles/filled sides, native-contour eligibility, and the
three retained role-evidence routes. Internal Boolean, projection, transform,
offset, and SVG composition call private raw kernels under their existing
outer observation frame, so no query is recomputed and no nested public
outcome is discarded. The one-word region carrier and its persistent storage
are unchanged.

A symbolic right boundary authored with `pi + e` and queried with `e + pi`
remains a certified outer outcome containing explicit uncertainty under
`STRICT`. `APPROXIMATE_512` identifies the same point as boundary and reports
`Approximate512Consumed`; the returned point and region geometry remain exact.
No implicit value or dereference compatibility shim was added.

Seven parent/candidate `bezier_region` process pairs were interleaved with
execution order reversed on alternate pairs. The timing ranges overlap:

| Public query | Parent median | Outcome median | Change |
| --- | ---: | ---: | ---: |
| Retained point classification | 34.457 us | 33.896 us | -1.63% |
| Native signed depth | 0.846 us | 0.821 us | -2.96% |
| Retained algebraic classification | 26.104 us | 25.696 us | -1.56% |
| Algebraic line-role evidence | 56.436 us | 56.537 us | +0.18% |

Seven pathological processes retained 67 cells, 603 candidate pairs, 3,248
fragments, 134 point classifications, all 268 decided operations, zero
blockers, and checksum 6. Their median was 470.508 ms, 1.15% below the
preceding checkpoint and 0.20% below the frozen baseline. The build median was
74.008 ms and median observed RSS delta was 34.6 MiB. The stripped release
executable grew 1,591 bytes to 5,508,360 bytes, remaining 22,933 bytes below
the frozen consolidation baseline.

The seven-sample competitive lane remained stable: the largest movement from
the frozen Hypercurve medians was a 7.0% improvement in the source-chord cubic
fallback, while every other exact Hypercurve lane remained within 4.0%.
Hypercurve retains its larger-input polygon advantage and its explicit
exactness/performance gap on certified general offsets and NURBS evaluation.

Validation passed the complete all-feature suite, including the 161.61-second
exact CurveRegion2 corpus and all pathological operations; warning-denied
all-target and no-default matrices; fuzz builds; rustdoc; the release WASM UI;
and all 37 standalone UI tests in 323.96 seconds.

Machine-readable samples and call-graph evidence are in
[`2026-07-31-curve-region-query-outcomes.json`](benchmarks/checkpoints/2026-07-31-curve-region-query-outcomes.json).

### Explicit measurement outcomes

Signed-area and first-moment evaluation now follows the same policy/outcome
contract as construction and topology queries. `BezierSubcurve2`,
`BezierBoundaryLoop2`, `BezierRegion2`, `CurveRegionBoundaryLoop2`, and
`CurveRegion2` accept the caller's `CurveContext` and return
`CurveOutcome<Classification<Option<T>>>`. Private raw kernels keep internal
composition one-pass. The rational-line fallback no longer performs a hidden
strict capability probe or turns strict uncertainty into unsupported
geometry.

A degree-four rational line whose interior ordinates contain
`(pi + e) - (e + pi)` exercises the terminal path. `STRICT` returns a
certified outer outcome containing `Classification::Uncertain(RealSign)`;
`APPROXIMATE_512` returns the exact chord area and first moments and reports
`Approximate512Consumed`. An approximate-first region cache retains both the
exact value and its strict blocker: a later strict query remains uncertain,
while a repeated approximate query reuses the value and still reports
consumption.

The immutable signed-area cache was specialized after the first generic
policy-aware implementation proved too large. On this 64-bit baseline
machine, the compact single-`OnceLock` carrier is 64 bytes and the shared
`CurveRegion2` data is 424 bytes. That is 56 bytes smaller than the temporary
two-slot design and only 8 bytes larger than the original policy-unaware data.
The public `CurveRegion2` handle remains one word. A portable layout test caps
the cache overhead at one alignment word.

Seven parent/candidate release pairs ran the focused measurement lane at
250,000 iterations, with execution order reversed on alternate pairs:

| Exact measurement | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Cached `CurveRegion2` signed area | 36.090 ns | 33.613 ns | -6.86% |
| Polynomial subcurve signed area | 382.970 ns | 398.066 ns | +3.94% |
| Polynomial subcurve area moments | 14.192 us | 13.895 us | -2.09% |

All three parent/candidate ranges overlap. The signed-area regression is
reported rather than dismissed; that standalone polynomial kernel does not
touch the changed region cache, so no cache-design causality is established.
The cached public operation materially improved and the much more expensive
moment kernel also improved.

Seven final-source pathological processes retained 67 cells, 603 candidate
pairs, 3,248 fragments, 134 point classifications, all 268 decided
operations, zero blockers, and checksum 6. Their Boolean median was
472.054 ms, 0.33% above the preceding checkpoint and 0.13% above the frozen
baseline. Construction improved 1.57% to 72.843 ms and median observed RSS
delta remained 34.5 MiB.

The final-source competitive suite kept every exact Hypercurve lane within
3.9% of its frozen median except the source-chord fallback, which improved
6.0%. The stripped pathological executable is 5,521,424 bytes: 13,064 bytes
above the preceding checkpoint and 9,869 bytes below the frozen consolidation
baseline.

Validation passed the complete all-feature suite with 253 unit tests, the
161.36-second exact CurveRegion2 corpus, and all pathological operations;
warning-denied all-target all-feature and no-default matrices; every fuzz
target; warning-denied rustdoc; the release WASM UI; and all 37 standalone UI
tests in 321.27 seconds.

Machine-readable samples, layout evidence, competitive medians, binary size,
and the 22,309-node/38,138-edge call graph are in
[`2026-07-31-curve-region-measurement-outcomes.json`](benchmarks/checkpoints/2026-07-31-curve-region-measurement-outcomes.json).

## CurveRegion2 mutation outcome checkpoint

The next policy cut returns `CurveOutcome<T>` from the public
`CurveRegion2` affine/similarity transforms, parameter-based chamfer and
fillet edits, certified segmentation, certified segmented offset, and
certified Bezier-parallel offset. Private raw kernels preserve one-pass
composition, so a nested mutation does not replay geometry or lose terminal
certainty. The combined policy regression covers strict and Approximate-512
transform, fillet, segmentation, and exact-collapse offset paths while
asserting that returned coordinates remain exact.

That regression exposed and closed two historical paths. Native fillet
reconstruction no longer computes legacy contour signed areas merely to seed
filled-side evidence; an unresolved center-arc quadrant now returns no legacy
area instead of calling infallible `Real::atan2` and panicking. Contracting
all-line components now schedule exact orthogonal erosion before constructing
degenerate joined offset linework, so an Approximate-512 symbolic collapse
returns the exact empty region and reports the terminal decision.

Three direct `CurveRegion2` rows were added to the persistent editing
benchmark. Seven interleaved parent/candidate pairs at 10,000 iterations
measured:

| Exact mutation | Parent median | Outcome median | Change |
| --- | ---: | ---: | ---: |
| Affine transform | 4.419 us | 4.420 us | +0.04% |
| Parameter chamfer | 10.295 us | 9.695 us | -5.83% |
| Parameter fillet | 19.056 us | 12.088 us | -36.56% |

The transform row is neutral. Chamfer and especially fillet benefit from
removing eager legacy area evaluation.

Seven final-source pathological processes retained 67 cells, 603 candidate
pairs, 3,248 fragments, 134 point classifications, all 268 decided
operations, zero blockers, and checksum 6. Their Boolean median improved
1.70% from the preceding checkpoint to 464.034 ms; construction remained
within 0.85% at 73.462 ms, and median observed RSS delta remained 34.7 MiB.

The broad seven-sample competitive run kept all Boolean rows within 3.0% of
the preceding checkpoint and improved both Bezier-offset rows. Its isolated
capsule row initially appeared 4.2% slower, but three interleaved
parent/candidate controls with 11 samples per run rejected that reading:
the matched median improved 2.91%, from 19.194 us to 18.635 us. The stripped
pathological executable shrank 9,152 bytes to 5,512,272 bytes, 19,021 bytes
below the frozen consolidation baseline.

Validation passed the complete all-feature suite with 254 unit tests, the
160.91-second exact CurveRegion2 corpus, and all pathological operations;
warning-denied all-target all-feature and no-default matrices; every fuzz
target; and warning-denied rustdoc. CSGRS and HyperDRC were migrated without
shims at `f47a28e` and `6c6d776`; their all-feature suites pass, including
HyperDRC's 1,114 unit tests.

Machine-readable semantic evidence, samples, caller validation, binary size,
and the 22,341-node/38,191-edge call graph are in
[`2026-07-31-curve-region-mutation-outcomes.json`](benchmarks/checkpoints/2026-07-31-curve-region-mutation-outcomes.json).

## Finite projection outcome checkpoint

Finite projection now follows the same explicit policy/outcome contract as
authoritative construction, queries, measurements, and mutation.
`CurvePath2::project_to_finite_polyline`, the three `CurveRegion2` projection
families, and the retained line/arc and borrowed-region adapters receive a
`CurveContext` and return `CurveOutcome<T>`. Private raw kernels keep nested
projection one-pass. Rational weight signs, algebraic split parameters, and
materialized loop joins are all decided under the selected policy.

Two terminal regressions prove the boundary. A symbolically closed quadratic
path cannot certify endpoint closure under `STRICT`, while `APPROXIMATE_512`
completes the explicitly finite boundary projection and reports consumption.
A region constructed under Approximate-512 from symbolically equal
materialized endpoints is rechecked when projected: a later strict request
cannot inherit the earlier terminal decision, while a permitted approximate
request completes and marks the terminal. Materialized circular paths retain
their exact rational-conic carrier and circular provenance rather than being
reconstructed or chordized. Finite polylines and profiles remain deliberately
lossy output adapters and never feed authoritative topology.

The persistent focused benchmark compares the policy-unaware parent to the
final source with seven alternating release pairs:

| Finite projection | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Degree-four rational path to polyline | 2.796 ms | 2.831 ms | +1.23% |
| Exact CurveRegion profiles | 576.046 us | 567.718 us | -1.45% |
| Native CurveRegion curve paths | 595.629 ns | 494.088 ns | -17.05% |

The rational ranges overlap and the 1.23% movement is treated as neutral. The
native path win comes from retaining already-authoritative materialized
carriers, avoiding reconstruction and duplicate connectivity validation.
Strict operations also avoid installing Approximate-512 observation state.

Seven final-source pathological processes retained 67 cells, 603 candidate
pairs, 3,248 fragments, 134 point classifications, all 268 decided
operations, zero blockers, and checksum 6. Their Boolean median was
465.624 ms, within 0.35% of the preceding checkpoint and 1.24% below the
frozen baseline. Construction improved 0.56% to 73.051 ms and median observed
RSS delta remained 34.6 MiB.

The broad competitive lane remained stable: its largest movement was a 4.07%
rectangle improvement and every other exact Hypercurve row remained within
3.7% of the preceding checkpoint. The stripped pathological executable grew
2,056 bytes to 5,514,328 bytes and remains 16,965 bytes below the frozen
baseline.

Validation passed the complete all-feature suite with 257 unit tests, the
166.04-second exact CurveRegion2 corpus, and all pathological operations;
warning-denied all-target all-feature and no-default matrices; every fuzz
target; and warning-denied rustdoc. CSGRS removed its whole-operation
strict-then-approximate replay at `59c86ec`, consumes Hypercurve's outcome
once, and passes its all-feature compile/Clippy and focused terminal-policy
regression against the final source. Hypermesh was not modified.

Machine-readable samples, semantic evidence, caller validation, binary size,
and the 22,408-node/38,297-edge call graph are in
[`2026-07-31-finite-projection-outcomes.json`](benchmarks/checkpoints/2026-07-31-finite-projection-outcomes.json).

## Higher-order edit policy checkpoint

`CurvePath2` and `CurvePathView2` parameter chamfer/fillet operations now
receive `CurveContext` and return `CurveOutcome<CurvePath2>`. Point,
derivative, subcurve, native-fragment, and arc-sweep work follows the active
policy beneath one outer operation observation. `CurveRegion2` higher-order
fallbacks call the raw kernels inside their existing observation frame, so
geometry is evaluated once and terminal certainty is not lost or counted
twice. The terminal regression exercises every public curve family:
`STRICT` preserves the exact blocker, while `APPROXIMATE_512` returns exact
fillet geometry and reports consumption.

The arc audit also closed a deeper certainty defect. A fragment derived from
an approximate sweep no longer receives certified sweep facts, and a later
strict evaluation remains uncertain. Directed radial angle construction now
classifies both quadrant signs under the active policy instead of reaching an
infallible `Real::atan2`. The final immutable arc caches use one compact value
plus its optional strict blocker. `CircularArcRetainedFacts2` is 328 bytes,
down from 384 in the strict-only parent and 392 in the rejected first
policy-aware design. `CurveData2` fell from 544 to 528 bytes and
`CurvePathData2` from 176 to 168 bytes.

Cache-miss initialization is cold-outlined while cache hits remain inline.
This restored the native-fragment hot accessor to 215 bytes of release text
versus 217 in the parent. Nine interleaved focused parent/candidate process
pairs at 10,000 operations measured:

| Exact higher-order edit | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Path chamfer | 3.672 us | 3.501 us | -4.66% |
| Path fillet | 6.428 us | 6.510 us | +1.28% |
| Region chamfer | 9.385 us | 9.537 us | +1.62% |
| Region fillet | 19.386 us | 20.102 us | +3.69% |

All ranges overlap. Paired geometric-mean changes are -4.73%, +3.30%,
+0.89%, and +2.42%, respectively. Three complete editing-suite `perf stat`
pairs record a 0.30% instruction increase for explicit policy/certainty, with
the touched carrier layouts and cache accessor both smaller.

Seven matched pathological parent/candidate pairs retained 67 cells, 603
candidate pairs, 3,248 fragments, 134 point classifications, all 268 native
operations decided, zero blockers, and checksum 6. The all-four Boolean paired
geometric mean improved 0.83%; construction moved 1.90% and median observed
RSS remained effectively unchanged at 34.5 MiB. The stripped executable grew
12,840 bytes (0.23%) from the immediate parent and remains 5,997 bytes below
the frozen consolidation baseline.

The seven-sample competitive suite remained within 5% of the preceding exact
Hypercurve lanes. An isolated three-process, 11-sample matched capsule-offset
control improved 2.70%, rejecting the broad-run apparent line/arc regression.
Hypercurve remains faster than every measured finite peer at 256- and
1,024-vertex star intersections; certified general offset and exact NURBS
evaluation retain their explicitly non-equivalent guarantee/performance gaps.

Validation passed the complete all-feature suite with 258 unit tests and all
integration tests other than the two explicitly ignored release-scale PCB
performance corpora; all 268 pathological Booleans; warning-denied all-target
all-feature and no-default Clippy; every fuzz-target build; warning-denied
rustdoc; formatting; and diff checks. Hypermesh was not modified.

This does not close the Phase 1 policy audit. Public strict-only wrappers still
exist for directed sweep and materialized boundary paths; closed-path Bezier
classification retains a strict-only cache; curve-intersection routes still
mix an active policy with policy-free native-fragment promotion; and spline
subcurve/reconstruction policy propagation remains incomplete. Those are the
next authoritative cuts.

Machine-readable semantic evidence, samples, layouts, binary size, remaining
audit, and the 22,469-node/38,434-edge call graph are in
[`2026-07-31-higher-order-edit-policy.json`](benchmarks/checkpoints/2026-07-31-higher-order-edit-policy.json).

## Curve intersection policy checkpoint

Every public top-level curve and curve-path intersection surface now returns
`CurveOutcome<T>`. This includes immediate evidence and topology on `Curve2`
and `CurvePath2`, plus the single-operation, all-four, and materialized-region
path Boolean entry points. Private raw kernels preserve one-pass composition,
so a complete operation is evaluated once and reports terminal certainty once.
All native-fragment and rational-evaluator selection inside the intersection,
split, trim, and Boolean representative-point paths now follows the caller's
`CurveContext`; the obsolete strict-only rational-evaluator wrapper was
removed.

An ambiguous exact semicircle exercises the retained preparation boundary.
`APPROXIMATE_512` returns complete contact evidence whose point remains an
exact `Real` construction and reports `Approximate512Consumed`. A later
`STRICT` request against the same retained arc still returns an
`Intersection/RealSign` blocker, proving that approximate cache facts were not
upgraded. Equivalent symbolic rectangle paths provide the same terminal
regression for Boolean batching, a single selection, and a materialized
region. Public Boolean failures are consistently remapped to the Boolean
operation, and no implicit value, dereference, or compatibility shim was
added.

Eleven release parent/candidate process pairs were interleaved against the
immediate `7a087c1` parent:

| Exact immediate operation | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Path intersection evidence | 2.179 us | 2.155 us | -1.09% |
| Path intersection topology | 19.857 us | 20.166 us | +1.55% |
| All-four path Boolean batch | 105.970 us | 107.298 us | +1.25% |
| Lineage partial nonlinear overlap | 1.375 us | 1.383 us | +0.60% |
| Native circle dispatch | 124.372 us | 116.397 us | -6.41% |

The paired geometric-mean changes were -2.20%, +2.28%, +1.59%, +2.31%, and
-4.06%, respectively; the timing ranges overlap. Seven interleaved
whole-benchmark `perf stat` controls measured a 0.290% instruction increase.
That process includes unchanged promotion, subdivision, and cached replay
rows, so it is a conservative complete-surface sentinel.

All seven matched pathological pairs retained 67 cells, 603 candidate pairs,
3,248 fragments, 134 point classifications, all 268 operations decided, zero
blockers, and checksum 6. The Boolean median moved from 465.410 to
470.802 ms (+1.16%; +0.80% paired geometric mean), construction improved
4.14%, and median observed RSS moved from 34.3 to 34.5 MiB. Removing the dead
strict path reduced the stripped release executable by 27,272 bytes to
5,498,376 bytes, 32,917 bytes below the frozen consolidation baseline.

The seven-sample competitive matrix remained stable: 64- and 1,024-vertex
exact intersections moved +0.01% and -0.24% from the preceding checkpoint,
while 256 vertices improved 2.26%. Hypercurve therefore retains its
larger-input advantage over the measured finite engines. The other exact
Hypercurve sentinels moved between +0.26% and -1.96%; the certified general
offset and exact NURBS lanes retain their explicitly non-equivalent
guarantee/performance gap.

Validation passed the complete all-feature suite with 258 unit tests, the
162.27-second generated CurveRegion2 Boolean corpus, every integration suite
other than the two explicitly ignored release-scale PCB corpora, all 268
pathological Booleans, both warning-denied Clippy feature matrices, every fuzz
target, warning-denied rustdoc, formatting, and diff checks. CSGRS still
passes its all-feature check. Hypermesh was not modified.

This checkpoint closes the intersection portion of the Phase 1 decision
context audit, not Phase 1 itself. Strict-only public native-fragment,
materialized-boundary, closed-path classification, and directed-sweep paths
remain, as does spline subcurve/reconstruction propagation. Machine-readable
samples, semantic evidence, binary size, caller status, and the
22,495-node/38,527-edge call graph are in
[`2026-07-31-curve-intersection-policy.json`](benchmarks/checkpoints/2026-07-31-curve-intersection-policy.json).

## Closed curve-path policy checkpoint

Closed `CurvePath2` topology now follows the active policy through public
boundary materialization and point classification. Boundary construction
checks every authored adjacency, the closing seam, and the complete promoted
native-fragment cycle. Paths whose authored joins were already structurally or
strictly certified skip redundant predicates; a path admitted through an
Approximate-512 nonstructural join retains that fact and is revalidated for
every later policy. Region construction and closed-path fillet/chamfer
certification use the same connectivity validator.

The terminal regression uses symbolically equivalent `(pi + e)` and
`(e + pi)` seam coordinates. Approximate-512 returns an exact boundary and an
exact Inside classification while reporting `Approximate512Consumed`; a
later strict boundary request still returns an `Arrangement/RealSign`
blocker. Strict classification preserves that uncertainty inside one
certified outer outcome. A separately approximately joined internal path is
also rejected by later strict `CurveRegion2` construction and accepted only
when Approximate-512 is explicitly selected.

At this checkpoint, the native boundary carrier no longer duplicated the path's promoted fragment
vector. `NativeBezierBoundaryLoop2` was 24 bytes instead of 48 and retained only
the validated `BezierBoundaryLoop2`; `CurvePathData2` is 160 bytes instead of
168. This removes one retained vector buffer per materialized boundary. The
obsolete fragment-copy accessors were deleted without a compatibility shim.

The September 2026 general-path migration subsequently removed
`NativeBezierBoundaryLoop2`. `CurvePath2::boundary_loop` now caches the lossless
`CurveRegionBoundaryLoop2` used by path classification and region admission;
these historical size and timing measurements describe the earlier native-only
implementation.

Eleven interleaved release parent/candidate pairs measured:

| Exact closed-path operation | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Cached boundary reference | 2.680 ns | 3.174 ns | +18.45% (+0.494 ns) |
| Fresh boundary materialization | 880.854 ns | 628.167 ns | -28.69% |
| Cached point classification | 7.633 us | 7.639 us | +0.08% |

The cached reference now replays policy certainty and pays a visible
percentage on a sub-four-nanosecond accessor. Fresh construction benefits from
removing duplicate fragment retention, while classification is neutral.
Seven complete `curve_path` instruction controls improved 0.542%.

Seven matched pathological runs retained 67 cells, 603 candidate pairs, 3,248
fragments, 134 point classifications, all 268 operations decided, zero
blockers, and checksum 6. Boolean execution improved 1.60% by paired geometric
mean; construction added 1.18%, and process-scale RSS moved from 34.4 to
34.6 MiB. The stripped executable grew 6,128 bytes but remains 26,645 bytes
below the frozen consolidation baseline.

The broad competitive matrix stayed within 1.3% of the parent except for one
noisy 64-vertex star process. Five matched 11-sample controls rejected that
apparent regression: the median moved only +0.07% and the paired geometric
mean improved 0.66%. The 256- and 1,024-vertex exact lanes remain faster than
the measured finite competitors.

Validation passed the complete all-feature suite with 260 unit tests, the
163.81-second generated CurveRegion2 Boolean corpus, every integration suite
other than the two explicitly ignored release-scale PCB corpora, all 268
pathological Booleans, both warning-denied Clippy feature matrices, the
no-default all-target check, every fuzz-target build, warning-denied rustdoc,
formatting, and diff checks. CSGRS still passes its all-feature check;
Hypercurve UI passes all-target check and warning-denied Clippy. Hypermesh was
not modified.

The next policy cut is the public native-fragment and directed-sweep surface,
followed by `CurveRegion2` materialized boundary paths and spline
subcurve/reconstruction propagation. Machine-readable samples, layouts,
semantic evidence, caller status, binary size, and the
22,539-node/38,601-edge call graph are in
[`2026-07-31-closed-curve-path-policy.json`](benchmarks/checkpoints/2026-07-31-closed-curve-path-policy.json).

## Native curve-topology policy checkpoint

Public native promotion and arc topology now obey the selected
`CurveContext`. `Curve2::native_bezier_fragments`,
`CurvePath2::native_bezier_fragments`, and
`CircularArc2::rational_bezier_decomposition` return borrowed exact geometry
inside `CurveOutcome`; piecewise decomposition evaluation returns an exact
`Point2` inside the same outcome. `CircularArc2::directed_sweep_angle`
returns a classified borrowed `Real`, removing the historical clone of the
retained scalar. Internal evaluation, intersection, arrangement, and edit
composition still use raw policy kernels beneath one outer observation frame.

The terminal integration matrix exercises an ambiguous symbolic arc sweep,
conic decomposition, curve and path native promotion, and a piecewise
decomposition span join. Approximate-512 completes each operation with exact
geometry and reports `Approximate512Consumed`; repeated cache replay reports
the same consumption. Later strict requests on the same retained objects
preserve typed `RealSign` or `Ordering` uncertainty. Approximate cache entries
therefore cannot certify a later strict request.

Eleven interleaved default-feature release parent/candidate pairs pinned to
one CPU measured:

| Exact native-topology operation | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Cached arc decomposition | 1.853 ns | 1.030 ns | -44.41% |
| Cached directed sweep | 37.817 ns | 1.025 ns | -97.29% |
| Decomposition point evaluation | 3.279 us | 3.205 us | -2.26% |
| Cached `Curve2` native promotion | 2.068 ns | 1.066 ns | -48.44% |
| Cached top-level arc evaluation | 3.345 us | 3.228 us | -3.51% |
| Cached `CurvePath2` native promotion | 2.215 ns | 1.087 ns | -50.92% |

The same path control kept cached boundary access within -0.35%, fresh
boundary construction within +0.13%, and improved cached classification,
immediate Boolean batching, and native-circle dispatch by 0.71--1.52%.
Seven complete `arc` instruction controls fell from a median
7,901,856,295 to 7,181,167,962 instructions, a 9.12% reduction.

After one warm-up pair, eight matched pathological runs retained 67 cells,
603 candidate pairs, 3,248 fragments, 134 point classifications, all 268
operations decided, zero blockers, and checksum 6. Construction improved
0.68% at the median, Boolean execution improved 0.70% by paired geometric
mean, and process-scale RSS remained 34.5 MiB. The stripped pathological
executable is 1,560 bytes smaller than the parent and 28,493 bytes below the
frozen consolidation baseline.

The broad competitive matrix kept every exact Hypercurve lane within 3.1% of
the matched parent. The 256- and 1,024-vertex exact intersection lanes remain
faster than Cavalier, i_overlay, and Geo in this harness; finite offset and
NURBS peers retain explicitly weaker or different guarantees and are not
treated as parity claims.

Validation passed the complete all-feature suite with 260 unit tests, the
172.97-second generated `CurveRegion2` Boolean corpus, every integration suite
other than the two explicitly ignored release-scale PCB corpora, all 268
pathological Booleans, both warning-denied Clippy feature matrices, both
all-target checks, every fuzz-target build, warning-denied rustdoc, formatting,
and diff checks. CSGRS and the Hypercurve UI remain warning-clean. Hypermesh
was not modified.

The remaining old zero-argument native/sweep calls are confined to Hyperbrep,
whose accumulated Phase 1 migration remains deferred until the last public
policy surfaces stabilize. The next cut is
`CurveRegion2::boundary_paths`, followed by spline subcurve and
reconstruction propagation. Machine-readable samples, competitive medians,
binary size, caller status, and the 22,564-node/38,642-edge call graph are in
[`2026-07-31-native-curve-topology-policy.json`](benchmarks/checkpoints/2026-07-31-native-curve-topology-policy.json).

## Materialized boundary policy checkpoint

`CurveRegion2::boundary_paths` now accepts the caller's
`CurveContext` and returns
`CurveOutcome<Classification<Vec<CurvePath2>>>`. Its private edit/materialize
kernel remains beneath one outer observation frame. Every representable
fragment preserves its exact carrier and parameterization; an algebraic
endpoint that cannot inhabit a public `Curve2` remains explicit `Unsupported`
uncertainty rather than becoming sampled geometry.

The terminal regression constructs a one-quadratic loop whose closing points
are symbolically equivalent `(pi + e)` and `(e + pi)`. The loop is admitted
only by Approximate-512. Later strict materialization returns a certified outer
operation containing `Classification::Uncertain(RealSign)`;
Approximate-512 returns the exact quadratic path and reports
`Approximate512Consumed`. Repeated approximate replay reports consumption
again, while subsequent strict replay remains uncertain.

Path and region carriers now retain whether cyclic materialized connectivity
was structurally strict. Both flags occupy existing alignment padding:
`CurvePathData2` remains 160 bytes and `CurveRegionData2` remains 424 bytes.
The one-word public handles are unchanged and no cache buffer or heap
allocation was added. Strictly certified regions materialize with no endpoint
predicate; approximate-derived loops take the complete shared path validator.
The same cyclic certificate removes a duplicate seam check from finite
curve-path projection.

Eleven interleaved default-feature parent/candidate pairs pinned to one CPU
measured:

| Operation | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Rational path finite projection | 2.792 ms | 2.817 ms | +0.91% |
| Exact region-profile projection | 572.428 us | 573.664 us | +0.22% |
| Exact materialized boundary paths | 560 ns | 479 ns | -14.46% |
| Exact finite curve-path projection | 509 ns | 503 ns | -1.18% |

The paired geometric-mean changes were +1.25%, +0.47%, -15.30%, and -1.21%.
Seven complete `finite_projection` instruction controls fell from a median
24,399,568,052 to 22,938,568,096 instructions, a 5.99% reduction.

After a warm-up pair, eight matched pathological runs retained 67 cells, 603
candidate pairs, 3,248 fragments, 134 point classifications, all 268
operations decided, zero blockers, and checksum 6. Exact Boolean execution
moved -0.09% at the median and -0.14% by paired geometric mean. Construction
moved +0.26% at the median; process-scale RSS remained 34.5 MiB.

The broad competitive matrix kept every exact Hypercurve lane within 4% of
the matched parent. The 256- and 1,024-vertex exact intersections remain
faster than Cavalier, i_overlay, and Geo in this harness; finite offset and
NURBS peers retain explicitly different guarantees. The matched pathological
artifact adds only 8 loadable bytes. Its stripped file adds 848 bytes and
remains 28,280 bytes below the frozen stripped baseline.

Validation passed the complete all-feature suite with 260 unit tests, the
163.01-second generated `CurveRegion2` Boolean corpus, every integration suite
other than the two explicitly ignored release-scale PCB corpora, all 268
pathological Booleans, both warning-denied Clippy feature matrices, both
all-target checks, every fuzz target, warning-denied rustdoc, formatting, and
diff checks. CSGRS and the Hypercurve UI remain warning-clean. Hypermesh was
not modified.

Four zero-argument materialized-boundary calls remain in Hypercircuit. Their
breaking caller cutover remains deferred until the final Phase 1 policy
surfaces stabilize; no compatibility shim was added. The next cut is spline
subcurve and reconstruction policy propagation. Machine-readable samples,
layout evidence, binary size, caller status, and the 22,575-node/38,676-edge
call graph are in
[`2026-07-31-materialized-boundary-policy.json`](benchmarks/checkpoints/2026-07-31-materialized-boundary-policy.json).

## Spline subdivision policy checkpoint

Public NURBS and polynomial-spline subdivision now obeys the selected
`CurveContext`. `split_at`, `subcurve`, and `clamped_subcurve` on
`NurbsCurve2`, `PolynomialSplineCurve2`, `Curve2`, and `CurveView2` return
exact geometry inside `CurveOutcome`. Range validation, knot insertion,
carrier reconstruction, piecewise-Bezier clamping, unit-weight NURBS
conversion, polynomial reconstruction, native promotion, and top-level
lineage preservation all compose beneath one outer policy observation.

The terminal matrix uses the represented parameter
`1 + ((pi + e) - (e + pi))`. Strict NURBS and polynomial subdivision retains
typed `Subdivision` or `Ordering` blockers. Approximate-512 constructs the
exact split, subcurve, and clamped carriers and reports
`Approximate512Consumed`; no coordinate or knot is sampled. A later strict
request on the same source still blocks. Decomposition, native-fragment, and
rational-evaluator caches now retain one exact decided value plus an optional
strict blocker, so approximate-first evaluation cannot certify a later strict
request. Full-domain structural extraction remains immediately `Certified`.

Eleven interleaved default-feature release parent/candidate pairs pinned to
one CPU measured:

| Exact spline/path operation | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Full-domain subcurve | 20.954 ns | 18.278 ns | -12.77% |
| Native exact split | 2.394 us | 2.452 us | +2.43% |
| NURBS exact split | 7.176 us | 7.188 us | +0.17% |

The paired geometric-mean changes were -13.44%, +2.71%, and +1.03%.
The native split cost remains a visible sentinel; the materially more relevant
NURBS reconstruction lane is neutral. Eleven matched competitive-group
controls moved exact Hypercurve NURBS evaluation from 1.123 to 1.114 us
(-0.73% at the median, -1.51% paired geometric mean). Curvo's roughly 58 ns
finite lane has a weaker and numerically different contract and is not an
exactness-parity claim. In the broad candidate snapshot, Hypercurve's exact
256- and 1,024-vertex Boolean lanes remain faster than the measured finite
competitors, while small Boolean, offset, and spline-evaluation rows remain
optimization targets.

After a warm-up pair, eight matched pathological runs retained 67 cells, 603
candidate pairs, 3,248 fragments, 134 point classifications, all 268
operations decided, zero blockers, and checksum 6. Exact Boolean execution
improved 0.93% by paired geometric mean; construction moved +0.66%, and
process-scale RSS remained 34.4 MiB. `NurbsData2` falls from the synthetic
historical 520-byte layout to 512 bytes. `PolynomialSplineData2` remains 288
bytes, both public handles remain 8 bytes, and no heap cache or buffer was
added. The matched pathological executable is 1,260 loadable bytes and 1,240
stripped bytes smaller than its parent, and remains 32,200 loadable bytes
below the frozen consolidation baseline.

Validation passed the complete all-feature suite with 262 unit tests, the
165.86-second generated `CurveRegion2` Boolean corpus, every integration suite
other than the two explicitly ignored release-scale PCB corpora, all 268
pathological Booleans, both warning-denied Clippy feature matrices, every fuzz
target, warning-denied rustdoc, UI warning-denied Clippy, formatting, and diff
checks. Hypermesh was not modified.

Hypercurve's tests, benches, and UI example consume the breaking policy API.
One direct old NURBS clamped-subcurve call remains in Hyperbrep alongside its
accumulated native-promotion cutover; callers remain deferred until the last
Phase 1 surfaces stabilize, and no compatibility shim was added. Public spline
construction, evaluation, editing, and decomposition still contain
hard-coded strict boundaries and form the next audit. Machine-readable
samples, comparative controls, layouts, binary size, caller status, and the
22,635-node/38,791-edge call graph are in
[`2026-07-31-spline-subdivision-policy.json`](benchmarks/checkpoints/2026-07-31-spline-subdivision-policy.json).

## Spline construction and interpolation policy checkpoint

NURBS and polynomial-spline construction now receives an explicit
`CurveContext` and returns exact carriers in `CurveOutcome`. This includes
periodic constructors and the four top-level `Curve2` spline factories. All
five NURBS interpolation entry points use the same boundary. Private raw
kernels keep periodic expansion, carrier validation, the Hypersolve exact
solve, and exact authored-point replay beneath one policy observation.

Terminal tests retain the represented knot
`1 + ((pi + e) - (e + pi))`. Strict construction and interpolation return
typed `Construction`/`Interpolation` ordering blockers. Approximate-512 keeps
that exact symbolic knot in the resulting carrier and reports
`Approximate512Consumed`; no parameter, knot, control point, or weight is
replaced by a finite approximation. Hypercurve's source, tests, benches, fuzz
fixtures, and UI example consume the breaking signatures without a
compatibility shim.

Eleven interleaved default-feature release parent/candidate pairs pinned to
one CPU measured:

| Exact spline operation | Parent median | Policy-explicit median | Change |
| --- | ---: | ---: | ---: |
| Periodic NURBS construction | 7.777 us | 7.763 us | -0.18% |
| Uniform global interpolation | 14.424 us | 14.322 us | -0.71% |
| Symbolic centripetal interpolation | 279.848 us | 275.727 us | -1.47% |
| Cached rational evaluation control | 896 ns | 893 ns | -0.33% |
| 256-control cold decomposition | 1.889 ms | 1.885 ms | -0.22% |

The paired geometric-mean changes were +0.92%, -1.72%, -1.25%, +0.42%, and
-1.20%, respectively: all controls are neutral to slightly faster, with
periodic construction retaining a sub-one-percent noise sentinel. In eleven
fixed-iteration competitive processes, exact Hypercurve rational NURBS
evaluation measured 1.169 us at the median versus Curvo's 59.4 ns finite
heuristic. That large gap remains an optimization target, but the contracts
are not exactness-equivalent.

After a warm-up pair, eight matched pathological runs retained 67 cells, 603
candidate pairs, 3,248 fragments, 134 point classifications, all 268
operations decided, zero blockers, and checksum 6. Exact Boolean time moved
+0.20% at the median and +0.37% by paired geometric mean. Median RSS moved
from 34.5 to 34.6 MiB. No carrier layout or heap cache changed. The
representative stripped artifact adds 5,072 bytes (+0.09%) and remains 23,856
bytes below the frozen stripped baseline.

Validation passed the complete all-feature suite with 262 unit tests, all
integration suites other than the two explicitly ignored release-scale PCB
corpora, the generated Boolean corpus, all 268 pathological Booleans, both
warning-denied Clippy feature matrices, every fuzz target, warning-denied
rustdoc, UI warning-denied Clippy, formatting, and diff checks. Hypermesh was
not modified.

Hypersolve remains an exact evidence producer and does not silently own a
Hyperlimit geometry policy. Interpolation now honors supportable terminal
ordering, endpoint, determinant, denominator, carrier, and replay decisions;
a caller-authorized continuation for a Bareiss `UndecidedPivot` is still an
explicit Phase 0A/1 gap. Evaluation and direct decomposition are the next
cohesive spline cut, followed by exact edits and the pivot-proposal bridge.
Machine-readable samples, size evidence, remaining scope, and the
22,656-node/38,865-edge call graph are in
[`2026-07-31-spline-construction-interpolation-policy.json`](benchmarks/checkpoints/2026-07-31-spline-construction-interpolation-policy.json).

## Spline evaluation and decomposition policy checkpoint

NURBS and polynomial-spline decomposition, point evaluation, wrapped
evaluation, and first/higher derivatives now receive an explicit
`CurveContext` and return `CurveOutcome`. The same contract reaches `Curve2`
and `CurveView2`. Private raw kernels keep span selection, cached extraction,
rational promotion, seam recognition, periodic reduction, denominator signs,
and one-sided agreement beneath one outer certainty observation.

The terminal regressions retain two symbolically adjacent interior knots at
`1/2` and `1/2 + ((pi + e) - (e + pi))`. Strict decomposition and evaluation
return typed `Ordering` blockers. Approximate-512 retains the exact authored
knots and returns exact decompositions, borrowed span views, NURBS native
topology, points, and derivatives with `Approximate512Consumed`; later strict
requests still block. Equivalent periodic seam tests cover both spline
families and the top-level curve/view paths. The cold periodic fallback chooses
between two adjacent exact integer quotients, so it does not replace the
symbolic parameter or period with a finite value.

The same audit repaired lower-level B-spline uncertainty handling. Binary
knot partition, multiplicity, insertion-span selection, distinct-break
extraction, span-fact validation, and native-topology evidence now propagate
uncertainty instead of treating it as inequality, skipping a span, or
collapsing it into `InvalidBSpline`. A decided decreasing knot vector remains
an ordinary invalid input. Internal approximate evidence is validated under
the active policy; public evidence constructors still require strict proof.

One warm-up process per artifact followed by eleven alternating-order,
default-feature release parent/candidate pairs pinned to one CPU measured:

| Exact spline operation | Parent median | Policy-explicit median | Median change | Paired mean |
| --- | ---: | ---: | ---: | ---: |
| Polynomial Bezier extraction | 5.857 us | 6.182 us | +5.54% | +2.99% |
| Rational-cubic Bezier extraction | 6.906 us | 6.833 us | -1.06% | -0.91% |
| Cached NURBS decomposition + native queries | 5.812 ns | 9.286 ns | +59.78% | +58.25% |
| Cached general-rational point | 890.426 ns | 872.949 ns | -1.96% | -2.99% |
| Cached general-rational first derivative | 2.746 us | 2.784 us | +1.37% | +0.58% |
| Cached derivatives 1 through 3 | 9.978 us | 9.731 us | -2.47% | -1.64% |
| Cached large periodic point | 1.163 us | 1.160 us | -0.28% | -0.37% |
| Cold 256-control decomposition | 1.910 ms | 1.902 ms | -0.47% | -0.64% |
| Cached 256-control point | 9.203 us | 8.961 us | -2.64% | -2.02% |

Specializing the plain-STRICT branch at the shared outcome resolver recovered
the dynamic-policy cost in the mathematical kernels without changing preview
or Approximate-512 behavior. The remaining cached-query delta is 3.47 ns total
across two calls and reflects their explicit certainty-bearing return values.
The roughly three-percent paired-mean polynomial-extraction cost is retained as
a visible sentinel for complete uncertainty and evidence validation.

In eleven matched fixed-iteration competitive processes, exact Hypercurve
rational NURBS evaluation improved from 1.180 us to 1.159 us at the median.
Curvo measured 57.2 ns, a 20.26x finite-contract gap. That remains an important
optimization target, but it is not an exactness-equivalent comparison.

After a warm-up pair, eight matched pathological runs retained 67 cells, 603
candidate pairs, 3,248 fragments, 134 point classifications, all 268
operations decided, zero blockers, and checksum 6. Exact Boolean execution
improved 8.52% by paired geometric mean; fixture construction was neutral at
+0.10%. Median RSS moved from 34.45 to 34.50 MiB. No carrier layout, heap
cache, or buffer changed.

The representative pathological executable adds 9,688 text bytes (+0.18%),
8,200 total loadable bytes (+0.15%), and 9,776 stripped bytes (+0.18%) against
its matched parent. It remains 8,144 loadable and 8,432 stripped bytes below
the frozen consolidation baseline. The smaller default B-spline artifact adds
9,852 text bytes (+0.34%).

Validation passed the complete all-feature suite with 262 unit tests, the
165.24-second generated `CurveRegion2` Boolean corpus, every integration suite
other than the two explicitly ignored release-scale PCB corpora, all 268
pathological Booleans, both warning-denied Clippy feature matrices, the
no-default all-target check, every fuzz target build, warning-denied rustdoc,
UI warning-denied Clippy, formatting, and diff checks. Hypermesh was not
modified and no compatibility shim was added.

Exact spline edits and retained edit evidence remain the next Phase 1 cut.
The caller-authorized Hypersolve `UndecidedPivot` proposal/certification bridge
remains explicit work after that cut; Hypersolve does not silently own
Hyperlimit geometry policy. Machine-readable samples, size evidence, caller
status, and the 22,700-node/39,003-edge call graph are in
[`2026-07-31-spline-evaluation-decomposition-policy.json`](benchmarks/checkpoints/2026-07-31-spline-evaluation-decomposition-policy.json).

## Spline exact-edit policy checkpoint

NURBS knot insertion/removal, span and continuity-preserving degree elevation,
reversal, and similarity reconstruction now receive an explicit
`CurveContext` and return `CurveOutcome`. Polynomial-spline insertion,
reversal, and similarity reconstruction use the same contract through their
unit-weight NURBS carrier. `Curve2`, `CurveView2`, `CurvePath2`, and
`CurvePathView2` propagate it without a strict compatibility overload.

The retained B-spline span-fact and native-topology evidence constructors now
return policy-aware classifications. Terminal regressions use adjacent exact
knots at `1/2` and `1/2 + ((pi + e) - (e + pi))`. Strict operations retain a
typed ordering blocker. Approximate-512 completes every supportable edit,
retains the authored symbolic knots and exact reconstructed carrier, and
reports `Approximate512Consumed`. Strict-first, approximate-first, replay, and
clone-shared cache isolation are all covered.

Four bounded NURBS edit caches retain certified values, invalid inputs, strict
blockers, or an approximate result paired with its original strict blocker.
Evaluation remains outside the mutex and preview contexts bypass retained
topology state. The final hot path borrows an owned key for lookup, clones it
only on a cache miss, and replays entries by reference. This reduced the
preliminary retained two-knot result from roughly 74 ns to 35 ns without
growing either spline carrier.

One warm-up process per artifact followed by eleven alternating-order,
default-feature release parent/candidate pairs pinned to one CPU measured:

| Exact spline edit | Parent median | Policy-explicit median | Change | Paired mean |
| --- | ---: | ---: | ---: | ---: |
| Cold batch knot refinement | 4.949 us | 5.023 us | +1.49% | +1.58% |
| Cold sequential knot refinement | 7.787 us | 7.604 us | -2.35% | -0.90% |
| Retained batch knot refinement | 30.177 ns | 34.759 ns | +15.18% | +19.17% |
| Cold exact knot-removal proof | 6.539 us | 6.702 us | +2.49% | +3.28% |
| Retained knot-removal proof | 31.206 ns | 21.809 ns | -30.11% | -28.95% |
| Cold span degree elevation | 36.884 us | 36.356 us | -1.43% | -1.39% |
| Retained span degree elevation | 13.251 ns | 17.560 ns | +32.52% | +34.37% |
| Cold continuity-preserving elevation | 77.481 us | 77.436 us | -0.06% | -0.31% |
| Retained continuity-preserving elevation | 7.707 ns | 8.962 ns | +16.28% | +15.65% |

The retained percentages correspond to only 1.25--4.58 ns of policy replay.
Knot removal is faster because interior-domain validation is now part of the
retained proof instead of running before every lookup. The cold mathematical
kernels remain within -2.35% to +2.49% at the median.

Two new competitive lanes make their unequal contracts explicit. Across
eleven 200,000-iteration processes, retained exact Hypercurve refinement
measured 154.0 ns versus 113.5 ns for Curvo's cloned `f64` recomputation, a
1.36x gap on this tiny fixture. Retained exact degree elevation measured
18.0 ns versus 1.216 us for Curvo recomputation, making the clone-shared exact
proof 67.54x faster. These are competitive controls, not claims of numerical
equivalence.

After a warm-up pair, eight matched pathological runs retained 67 cells, 603
candidate pairs, 3,248 fragments, 134 point classifications, all 268
operations decided, zero blockers, and checksum 6. Exact Boolean time improved
0.49% by paired geometric mean. Median process peak RSS moved by 80 KiB
(+0.17%). The representative pathological executable is load-byte neutral and
240 stripped bytes smaller than its parent; it remains 8,144 loadable and
8,112 stripped bytes below the frozen consolidation baseline.

Validation passes the complete all-feature suite after the cache hot-path
optimization: all 262 unit tests, the 165.84-second generated `CurveRegion2`
Boolean corpus, every integration suite other than the two explicitly ignored
release-scale PCB corpora, and all 268 pathological Booleans. Both
warning-denied Clippy feature matrices, no-default checking, every fuzz target
build, warning-denied rustdoc, UI checks, formatting, and diff checks pass.
Hypermesh was not modified.

The Hypercurve spline policy audit is now complete. Exact edits require no new
solver primitive. The remaining Phase 1 boundary is a caller-authorized
Hypersolve Bareiss terminal-pivot proposal and exact-certification bridge;
Hypersolve must not silently choose Hyperlimit geometry policy. Samples,
layouts, size evidence, caller status, and the 22,742-node/39,129-edge call
graph are in
[`2026-07-31-spline-edit-policy.json`](benchmarks/checkpoints/2026-07-31-spline-edit-policy.json).

## Hypersolve interpolation policy bridge checkpoint (2026-07-31)

The remaining spline boundary is closed at Hypercurve `9b7c3ab`, Hypersolve
`c1348d7`/`5cbce32`, and the controlled Hypercircuit caller `265a38e`.
Hypersolve's dense solve and residual-replay APIs now require an explicit
`PredicatePolicy`; the returned certainty includes pivot selection,
determinant construction, and residual replay. The common path remains bounded
fraction-free Bareiss elimination. An unresolved pivot can be extended only by
the caller's selected policy. If exact construction still cannot use that
pivot, an exact pivot-free Faddeev--LeVerrier determinant and Cramer fallback
preserve the strict path without installing geometry policy in Hypersolve.

Hypercurve now has one interpolation solve chain for rational and symbolic
inputs. The local non-rational Cramer fork is deleted, and the Hypersolve
multi-right-hand-side residual rows are the authoritative proof of the exact
homogenized authored-point constraints. Certified nonzero row denominators
complete the equivalence to public point interpolation, so production no
longer repeats the same expensive point evaluation after exact residual
replay. The retained uniform-system cache also drops its unused parameter
slice, and dense replay rows no longer duplicate each `Real` residual.

The public symbolic regression uses authored points containing `pi`, `e`, and
`pi + e`. STRICT returns a typed `Interpolation/Predicate` blocker.
APPROXIMATE_512 returns the exact NURBS carrier, reports
`Approximate512Consumed`, and all authored points compare equal under the same
terminal policy. No coordinate, knot, weight, or returned curve is replaced by
a finite approximation.

Eleven CPU-pinned release processes measured exact uniform interpolation at a
median 8.479 us per curve, 40.80% faster than the 14.322 us historical
checkpoint. Symbolic centripetal interpolation measures 1.481 ms, 5.37x the
historical 275.7 us lane. Those symbolic contracts are not equivalent: the
historical local Cramer branch skipped residual equality, whereas the current
lane performs the requested 512-bit terminal proof and records its
consumption.

Direct Hypersolve Criterion measurements put a two-by-two exact rational dense
solve at 1.469 us, the new pivot-free terminal determinant at 2.639 us, and an
APPROXIMATE_512 symbolic solve plus residual replay at 7.141 us. The terminal
lanes are new correctness coverage and do not replace the rational fast path.

A new competitive interpolation group gives Hypercurve and Curvo identical
chord parameters on four collinear integer points. Hypercurve's exact STRICT
construction and certification measures 16.84 us; Curvo's `f64` numeric solve
measures 844.6 ns, a 19.94x gap. This is an explicit optimization target under
unequal exactness contracts, not a parity claim.

The default-feature `bspline` artifact is 4,076 loadable bytes and 1,616
stripped file bytes smaller than the previous spline checkpoint. The final
22,733-node/39,116-edge call graph contains one interpolation path into the
Hypersolve multi-RHS solver and no local Cramer node. Full Hypercurve and
Hypersolve feature suites, warning-denied Clippy and rustdoc gates, the seven
generated region corpora, and all 268 pathological exact Booleans pass.
Hypermesh was neither searched for policy callers nor modified. Complete
machine-readable evidence is in
[`2026-07-31-hypersolve-interpolation-policy-bridge.json`](benchmarks/checkpoints/2026-07-31-hypersolve-interpolation-policy-bridge.json).

## Affine `CurveRegion2` shared-arrangement checkpoint (2026-07-31)

`CurveRegion2::boolean_regions` now sends two nonempty, nonidentical
affine-line regions through one canonical candidate schedule, split graph,
fragment-classification propagation, and four-bit operation mask. Exact
degree-elevated line carriers keep a private native line-pair solver inside
that arrangement. This is the first historical region path moved into the
authoritative general kernel; the ordinary one-operation entry still keeps
its faster native-region route.

The general traversal's line output is compacted before publication. Adjacent
codirected exact line runs merge without replaying already-certified contour
closure, loop orientation assigns material and hole roles under the active
policy, and a private constructor installs the certified filled-left and
native-line-region evidence without repeating authored-path validation.
Union, intersection, and difference retain four fragments on the overlapping
rectangle fixture; XOR retains eight. A forced-general differential test
matches native signed areas and a dense half-grid classification matrix, and a
second regression preserves a nested material/hole result.

STRICT blocks symbolically equivalent boundaries that it cannot prove equal.
APPROXIMATE_512 completes the same shared batch, returns exact retained
regions, and reports `Approximate512Consumed`; it does not replace a
coordinate or carrier with a finite value.

Fifteen alternating-order CPU-pinned release processes, with 10,000 batches
per contract, measured 75.416 us for the shared arrangement versus 79.403 us
for four independent historical `boolean_region` calls. The canonical batch
is 5.02% faster while publishing the same compact 20-fragment aggregate.
Heaptrack over 1,000 batches records 489,270 allocation calls versus 511,268
and 10,037 temporary allocations versus 21,037: 22 fewer allocations and 11
fewer temporaries per batch.

The current competitive one-operation rectangle sentinel remains explicit:
exact STRICT Hypercurve measures 4.887 us, Cavalier 0.916 us, i_overlay 1.018
us, and geo 1.236 us under their finite contracts. The small-polygon gap is a
continuing target, not an equivalent-guarantee comparison. The new batch does
not alter that single-operation route.

The temporary coexistence with the historical engine costs 16,624 stripped
linked bytes (+0.30%) in a matched pathological executable. That debt is
accepted for the measured speed and allocation wins and must be repaid as the
remaining interaction families migrate and legacy machinery is deleted. The
22,833-node/39,274-edge call graph, full all-feature suite, both warning-denied
Clippy matrices, no-default build, every fuzz target, rustdoc, and all 268
pathological Booleans pass. Evidence is in
[`2026-07-31-affine-curve-region-boolean.json`](benchmarks/checkpoints/2026-07-31-affine-curve-region-boolean.json).

## Circular-conic `CurveRegion2` shared-support checkpoint (2026-07-31)

The canonical all-four arrangement now covers regions composed entirely of
retained circular conics. A full-circle decomposition shares one implicit
conic and one exact circle-support object across its four rational-quadratic
spans. An operation-local intersection cache computes one
`CircleCircleRelation` for each retained support pair and supplies that witness
to every span-pair context. Per-span parameter filtering and coincident-overlap
evidence remain exact and authoritative.

The overlapping-circle differential matches all four historical native
results over a dense half-grid classification matrix. A reordered symbolic
center equality blocks under STRICT; APPROXIMATE_512 completes the exact
regions, reports `Approximate512Consumed`, and produces empty difference and
XOR without replacing authored coordinates. Sixteen full-circle span-pair
contexts retain only one support relation.

Fifteen alternating-order, CPU-pinned release processes with 1,000 batches
per contract measured 1.160 ms for the shared arrangement and 1.113 ms for
four independent native operations. The canonical route is presently 4.25%
slower, so this is a topology-unification checkpoint rather than a speed win.
Heaptrack over 100 batches nevertheless records 1,446,199 allocation calls
versus 1,504,098 and 50,992 temporary allocations versus 129,892: 579 fewer
allocations and 789 fewer temporaries per batch. Peak heap is effectively
unchanged.

The shared result currently publishes 30 exact rational-quadratic fragments
across all four operations versus 20 native arc fragments. An experimental
exact eager compactor could reduce that to 15, but exact role recovery and
native re-promotion raised the batch cost to roughly 4.5--8 ms, so it was
removed. Compact circular publication must instead reuse construction-time
certificates or remain lazy. Per-span native arc reconstruction was also
removed after measuring roughly 1.94 ms.

The matched pathological executable changes by only four loadable bytes and
272 stripped file bytes. The call graph contains 22,894 nodes and 39,361
edges. The complete all-feature test suite, both warning-denied Clippy feature
matrices, no-default checking, formatting, all seven generated region corpora,
and all 268 pathological Booleans pass. Hypermesh was not modified. Complete
machine-readable evidence is in
[`2026-07-31-circular-conic-curve-region-boolean.json`](benchmarks/checkpoints/2026-07-31-circular-conic-curve-region-boolean.json).

## Mixed line/circular-conic `CurveRegion2` checkpoint (2026-07-31)

The all-four canonical arrangement now accepts every combination of retained
affine-line and circular-conic carriers. Affine pairs retain native line
dispatch, conic pairs reuse their exact circle-support relation, and both
line/conic orders use the existing exact rational specialization. The ordinary
single-operation API continues through the native line/arc fast path.

Native-vs-shared differentials cover shifted capsules, transverse and tangent
line/conic contacts, disjoint supports, containment, coincident line runs, and
arc endpoint contacts. Both routes publish identical capsule fragment counts:
10 union, 6 intersection, 6 difference, and 12 XOR. The matrix also exposed a
zero-loop construction defect. Certified empty traversals now return the
process-shared canonical empty region, so role and point queries remain valid.

A symbolic circle-center displacement blocks the mixed operation under STRICT.
APPROXIMATE_512 completes the exact authored geometry and reports
`Approximate512Consumed`; no coordinate or carrier is replaced by a finite
value.

Fifteen alternating-order CPU-pinned processes with 500 batches per contract
measured 532.902 us for one canonical all-four capsule arrangement and 1.571
ms for four historical native calls: the shared route is 66.09% faster, a
2.95x speedup, with identical compact output. Heaptrack over 100 batches
records 571,534 allocation calls versus 1,378,632, eliminating 8,071 calls per
batch. It also exposes 110 additional short-lived allocations per batch,
which makes compact operation-local arenas a concrete next memory target.

The new curved competitive lane measures the same all-four capsule workload at
541.726 us for exact STRICT Hypercurve and 8.741 us for four Cavalier binary64
calls, a 61.98x gap under unequal exactness and degeneracy contracts. This is
an explicit optimization target, not an equivalence claim.

The matched pathological executable shrinks by eight loadable bytes and 48
stripped bytes. The call graph contains 22,918 nodes and 39,450 edges. All 266
unit tests, 14 focused region Boolean tests, seven generated Boolean corpora,
268 pathological operations, both warning-denied Clippy feature matrices, and
the no-default build pass. Hypermesh was not modified. Complete evidence is in
[`2026-07-31-mixed-line-conic-curve-region-boolean.json`](benchmarks/checkpoints/2026-07-31-mixed-line-conic-curve-region-boolean.json).

## Authoritative all-family Boolean batch checkpoint (2026-07-31)

Every nonempty, nonidentical `CurveRegion2::boolean_regions` call now builds
exactly one candidate schedule, split graph, classification pass, and
operation-mask traversal. The former curve-family gate, four repeated native
eligibility probes for general operands, and partial immediate-result plumbing
are deleted. Empty and structurally identical operands retain a zero-topology
set-identity path. Affine, circular-conic, mixed, and general pair fast paths
remain private dispatches inside the arrangement.

The focused matrix covers all four set identities, both policy modes, every
authored curve family, 20 retired exact blockers, and all 268 pathological
operations. The 67-cell all-family result is unchanged at 603 candidate pairs,
3,248 fragments, 134 point classifications, and checksum 6.

Eleven alternating-order immediate-parent comparisons measured 472.644 ms for
the universal route and 471.514 ms for the gated parent. The +0.24% median and
+0.25% paired geometric mean are within process noise. Heaptrack is exactly
unchanged at 8,229,440 allocation calls and 1,380,404 temporary allocations;
both artifacts report 34.70 MiB peak heap.

Removing the dead selection/plumbing path shrinks the matched pathological
executable by 11,568 stripped file bytes and 8,172 loadable bytes. The call
graph contracts to 22,915 nodes and 39,445 edges. All 266 unit tests, 15
focused batch tests, seven generated corpora, both warning-denied Clippy
feature matrices, and no-default checking pass. Hypermesh was not modified.
Complete evidence is in
[`2026-07-31-authoritative-curve-region-boolean-batch.json`](benchmarks/checkpoints/2026-07-31-authoritative-curve-region-boolean-batch.json).

## General-pair policy and degeneracy checkpoint (2026-07-31)

The authoritative arrangement now handles policy-certified line images stored
as general rational Beziers without entering a degenerate resultant replay.
Both carriers are certified against exact endpoint segments, the native
line/line relation supplies the complete contact or overlap witness, and exact
curve parameters are recovered only for contacts on both images. This closes
the line/general `RealSign` blocker under `APPROXIMATE_512` while retaining a
typed blocker under `STRICT` for the deliberately unresolved symbolic case.

Promotion from a rational quadratic into the general rational carrier now
retains its implicit quadratic and circular-conic support. Independently
degree-elevated circle spans consequently keep conic/general specialization
and support sharing instead of falling through to general resultants.
`CurvePath2` also exposes policy-aware connectivity construction as an
explicit `CurveOutcome`; internal composition continues through the raw
one-pass constructor.

Deterministic tests exercise every ordered pair among line, arc, quadratic,
cubic, rational quadratic, general rational Bezier, polynomial B-spline, and
NURBS carriers. All 64 transverse pairs, 64 shared-endpoint pairs, and 64
tangent/overlap pairs complete. Coincident images cover all eight same-family
pairs and eight degree-equivalent cross-family directions. The selected
carrier pair is proven to interact in each fixture, all four regularized set
operations run, and structurally different results are checked through an
exact XOR differential. The 20 retired blockers and 268-operation
pathological corpus also remain clear.

Symbolic general/general caps, line/general elevated lines, conic/general
elevated circles, and path connectivity all block under `STRICT` and complete
under `APPROXIMATE_512` with `Approximate512Consumed`. Returned coordinates
and carriers remain exact; the terminal is used only for a predicate decision.

Eleven alternating-order CPU-pinned full-workload pairs measured 494.472 ms
for the candidate and 493.573 ms for its parent. The +0.18% median contrasts
with a -0.11% paired geometric mean, so throughput is neutral. Heaptrack drops
from 8,229,442 to 8,227,030 allocation calls while temporary allocations stay
at 1,380,405; peak heap and leaked memory are unchanged. The matched
pathological executable adds 2,336 stripped bytes and 4,108 loadable bytes
(0.072%), an accepted correctness cost.

The isolated static graph moves from 22,915 nodes/39,445 edges to 22,960
nodes/39,609 edges, dominated by the exhaustive integration-test matrix. All
266 unit tests, 19 focused Boolean tests, 11 generated corpora, both
warning-denied Clippy feature matrices, formatting, and the exact pathological
gate pass. Hypermesh was not modified. Complete evidence is in
[`2026-07-31-general-pair-curve-region-policy.json`](benchmarks/checkpoints/2026-07-31-general-pair-curve-region-policy.json).

## Retained overlap-clipping checkpoint (2026-07-31)

Second-generation Boolean operands can retain algebraic subranges of different
exact parameterizations of the same image. A quadratic cap and its exact cubic
degree elevation, clipped independently and then combined, previously reached
the identity-only overlap clip and returned
`Blocked(Boolean, QuadraticBezier, Unsupported)`. The same failure occurred
when the cubic parameterization was reversed.

Overlap clipping now proves projective control-net equivalence after exact
degree alignment, transports forward parameters identically, and transports
reversed parameters through an exact unit complement. For an algebraic
parameter, the complement uses Horner composition of its defining polynomial
with `1 - t`, reverses the certified singleton isolator, and preserves known
simple-root evidence. No root or coordinate is approximated. The forward and
reversed retained-region chains now produce the correct union, intersection,
difference, and XOR under `STRICT`.

The same clip routine now serves public retained intersection evidence and
Boolean topology; the second copy is deleted. One provenance-preserving
`RationalBezier2::try_from_subcurve` implementation also replaces the separate
`Curve2` and `CurveRegion2` rationalization bodies. If either carrier misses a
source overlap range, the positive-length clipped overlap is now immediately
and correctly empty.

Eleven repeated alternating-order, CPU-pinned all-feature processes measured
491.554 ms for the candidate and 489.325 ms for its parent. The +0.46% median
and -0.34% paired geometric mean classify throughput as neutral. Heaptrack
adds 151 allocation calls and 307 temporary classifications over all 67 cells,
with unchanged 34.70 MiB peak heap and leak total. The loaded executable is 16
bytes smaller; the stripped file adds 1,776 bytes for exact algebraic parameter
transport.

The isolated graph moves from 22,960 nodes/39,609 edges to 22,977 nodes/39,639
edges. All 267 unit tests, 20 focused Boolean tests, 11 generated/retired
corpora, and both warning-denied Clippy matrices pass. The next overlap boundary
is an explicit correspondence witness for nonlinear line and Mobius conic
parameterizations. Hypermesh was not modified. Complete evidence is in
[`2026-07-31-retained-overlap-clipping.json`](benchmarks/checkpoints/2026-07-31-retained-overlap-clipping.json).

## Exact overlap-correspondence checkpoint (2026-07-31)

Retained Boolean operands may now clip a shared curve image even when their
parameters are related nonlinearly. The overlap evidence classifies one private
correspondence as identity, exact unit complement, or a clone-shared general
rational-Bezier pair. Identity and reversal stay on the existing compact clip
path. A general witness tries the retained conic rational map, an affine
polynomial graph, exact point incidence, and finally a certified injective-axis
transport. The last path uses Hypersolve's exact algebraic rational image,
forms the target preimage polynomial, isolates every root on `[0,1]`, and
selects a unique parameter by exact algebraic-coordinate equality.

The arrangement clips the first carrier, transports only its two endpoints,
and maps backwards only when the second carrier shortens that interval. No
algebraic parameter or returned coordinate is approximated. STRICT therefore
retains a typed blocker when a proof is unavailable, while APPROXIMATE_512 may
terminate only the inherited equality predicate and reports that consumption
at the public outcome boundary. The private correspondence is excluded from
public overlap equality. This work also fixes reversed complete-control-net
overlaps so the documented second range is oriented `1 -> 0`.

Forward and reversed regressions cover a Mobius-reparameterized quadratic
conic with weights `[1,2,4]` and independent monotone line parameters
`x(t)=2t+2t^2` and `x(s)=6s-2s^2`. All four regularized operations pass under
both policies. An isolated `82c1eea` build of the final harness cannot execute
either fixture: it returns `Unsupported` Boolean blockers for the quadratic
and general-rational families. The new paths are mathematical coverage that
did not exist in the historical engine.

Eleven alternating CPU-pinned full-workload pairs measured 486.777 ms for the
candidate and 484.547 ms for the historical parent: +0.46% at the median and
+0.54% by paired geometric mean, which is throughput-neutral. The previously
supported aligned-conic lane moves from 354.843 to 359.010 us per all-four
batch (+1.17% median, +0.74% paired mean), confirming that it remains on the
fast transport. The newly supported Mobius fixture takes 1.121 ms for one
shared batch versus 4.494 ms for four independent calls, a 4.01x speedup.

The nonlinear line fixture exposes the next optimization boundary. The shared
arrangement takes 215.173 us versus 86.561 us for four independent calls, or
2.49x longer, and publishes six rather than four union fragments. Independent
calls re-promote the line image into the mature native line kernel, whereas
the shared authority retains general rational carriers. Folding native line
publication into the unified arrangement is therefore a measured target, not
a speculative rewrite.

Heaptrack is exactly unchanged over the 67-cell workload at 8,227,180
allocation calls, 1,380,711 temporary allocations, and 34.70 MiB peak heap.
For 200 Mobius batches, the shared route makes 3,572,697 allocations versus
13,956,097 independently, a 74.40% reduction. For 1,000 nonlinear-line
batches it makes 2,077,060 versus 391,058, confirming the native-line target.
The matched pathological executable adds 12,292 loadable bytes (0.214%) and
14,056 stripped file bytes (0.245%), an accepted cost for the two exact
completion classes.

The isolated graph moves from 22,977 nodes/39,639 edges to 23,032 nodes/39,783
edges. All 267 unit tests, 22 focused Boolean tests, 11 generated/retired
corpora, no-default checking, and both warning-denied Clippy matrices pass.
Remaining Boolean work includes shared components without a certified
injective coordinate or retained inverse, complete lower-dimensional
ownership, and native line/arc publication inside the one authority. Hypermesh
was not modified. Complete evidence is in
[`2026-07-31-overlap-parameter-correspondence.json`](benchmarks/checkpoints/2026-07-31-overlap-parameter-correspondence.json).

## Authoritative exact line-image Boolean checkpoint (2026-07-31)

Every nonempty, nonidentical single-operation and all-four `CurveRegion2`
Boolean call now enters `CurveRegionBooleanContext`. The nontrivial dispatch
to the historical `LineArcRegion2` region Boolean engine is deleted; only
empty and structurally identical set identities bypass topology. Exact
retained algebraic line images are canonicalized inside the arrangement to
quadratic line carriers with exact parameters zero and one, so native affine
pair dispatch remains a specialization beneath the single authority.

Source-backed algebraic endpoints cannot prove line membership by themselves.
The lowering path must also prove that the retained source curve is an exact
line image. A mutation-checked rational cubic power-curve regression has two
exact rational algebraic endpoint images while its source is nonlinear; it is
rejected under both STRICT and APPROXIMATE_512. Authorized approximate
terminals remain predicate decisions only, report `Approximate512Consumed`,
and never replace returned geometry with finite coordinates.

Eleven alternating CPU-pinned pairs reduce the independently nonlinear-line
all-four batch from 176.118 to 65.679 us, a 62.71% reduction and 2.68x
speedup. Heaptrack over 1,000 batches falls from 1,221,318 to 408,292
allocation calls (-66.57%) and from 58,293 to 7,238 temporary allocations
(-87.58%). Output remains four union, four intersection, zero difference, and
four XOR fragments under both policies.

Four isolated candidate operations rebuild the authoritative topology four
times and therefore take 208.667 us versus 81.489 us for the deleted legacy
route. The intended candidate all-four call is nevertheless 1.24x faster than
those four historical calls and 3.18x faster than four candidate calls. This
makes reusable topology or a compact single-mask arrangement the measured
single-operation optimization boundary without reintroducing a second
Boolean engine.

The complete 67-cell workload moves from 474.066 to 478.732 ms (+0.98%
median, +0.79% paired geometric mean), while allocation and temporary counts
are exactly unchanged at 8,271,997 and 1,388,763. The aligned-conic control
improves 1.24% at the median and the Mobius-conic median is neutral. The
matched executable shrinks 14,256 stripped file bytes and 12,280 loadable
bytes. The isolated graph moves from 23,045 nodes/39,808 edges to 23,049
nodes/39,818 edges.

All 268 all-feature unit tests, the complete integration/documentation suite,
264 default-feature library tests, 22 focused Boolean tests, 11 persistent
generated/retired corpora, formatting, and both warning-denied Clippy matrices
pass. Hypermesh was not modified. Complete evidence is in
[`2026-07-31-authoritative-line-image-boolean.json`](benchmarks/checkpoints/2026-07-31-authoritative-line-image-boolean.json).

## Lower-dimensional Boolean ownership checkpoint (2026-07-31)

Regularized `CurveRegion2` operations now separate exact contact evidence from
two-dimensional result publication. Vertex-only and shared-edge intersections
remain complete intersection witnesses, but they do not become zero-area
region interiors. Externally and internally tangent conics follow the same
contract. Tests cover complete and partial shared edges, attached components,
boundary-contained material, and all four operations under STRICT and
APPROXIMATE_512.

The defect was in publication, not traversal: an unchanged two-loop affine
result had no explicit roles, so a later point query could interpret a shared
vertex as ambiguous nesting and return `Uncertain(Boundary)` for a deep
interior point. One line-image compactor now replaces the former affine and
retained-line variants. It preserves unchanged exact geometry and provenance
while attaching exact oriented-area roles; only actually reducible collinear
fragments are rebuilt. Empty regularized results retain the process-shared
zero-allocation representation. Removing the role attachment reproduces the
interior-classification failure.

Eleven alternating-order CPU-14 pairs measure 485.095 ms for the candidate
and 485.135 ms for its parent over the complete 67-cell workload (-0.008%
median, -0.058% paired geometric mean). The dedicated point-contact all-four
batch moves from 53.864 to 54.269 us (+0.75% median, +0.99% paired mean),
inside the two-percent gate. Whole-workload allocation and temporary counts
are exactly unchanged at 8,271,997 and 1,388,763. Over 1,000 point-contact
batches the candidate adds only two process-lifetime role-table allocations
and no temporary or recurring allocation.

The matched pathological executable adds 4,320 stripped file bytes and 4,164
loadable bytes (0.072%); the dedicated batch executable adds 3,368 bytes
(0.052%). The complete static graph moves from 23,049 nodes/39,818 edges to
23,085/39,890, dominated by three integration regressions; source-only growth
is eight nodes and 26 edges while two compactor entries collapse to one.

All 268 all-feature unit tests, the complete integration/documentation suite,
264 default-feature library tests, 25 focused Boolean tests, 11 persistent
generated/retired corpora, formatting, and both warning-denied Clippy matrices
pass. The historical parent and candidate share eight predicate-dependent
moment-test failures only when the predicate feature is deliberately disabled;
the no-default build and warning-denied Clippy gate pass. Hypermesh was not
modified. Complete evidence is in
[`2026-07-31-lower-dimensional-boolean-ownership.json`](benchmarks/checkpoints/2026-07-31-lower-dimensional-boolean-ownership.json).

## Projective cubic shared-component checkpoint (2026-07-31)

Equal-degree rational Beziers now recognize endpoint-fixed projective/Mobius
reparameterizations directly from their exact control nets. Affine control
points must agree in the selected orientation, and the complete homogeneous
weight sequence must certify one positive geometric ratio. Complete overlaps
retain that scale directly. Partial overlaps retain the same one-`Real` scale
and derive their forward and inverse maps from the overlap ranges already
stored in the intersection witness. Identity and unit complement remain the
smaller affine variants. A one-pass relation classifier avoids repeating
control-point comparisons on failed candidates.

The regression cubic has controls `(0,0)`, `(7,-5)`, `(8,-4)`, `(3,3)` and,
in the affine frame `u=(x+y)/2`, `v=(x-y)/2`, has `u=3t` and
`v=18t(1-t)`. Its image is injective even though both authored coordinates
reverse internally, so the earlier injective-axis correspondence cannot apply.
Weights `[1,2,4,8]` preserve the image through a projective parameter map.
Independently clipped regions now retain two contacts and one complete overlap,
then publish the correct `[4,2,0,4]` union/intersection/difference/XOR fragment
counts under both STRICT and APPROXIMATE_512. The isolated historical parent
instead returns `Blocked(Boolean, CubicBezier, Boundary)`.

The remaining algebraic endpoint transport exposed a Hypersolve issue: the
source polynomial and a rational map could share a factor whose root lay
outside the selected isolator. That factor made the image resultant vanish
identically even though the denominator was nonzero on the represented root.
Hypersolve now cancels an exact primitive-polynomial GCD and certifies both
division remainders. Nonconstant linear-over-linear maps stay on their former
fast path because they are either coprime or already recognized as constant.
The matched linear rational-image control is neutral at 8.020 versus 8.057 us
with overlapping intervals; the degree-12/cubic control improves from 1.9500
to 1.9274 ms.

Eleven alternating CPU-14 all-family pairs measure 488.331 ms for the
candidate and 489.006 ms for its parent (-0.14% median, +0.38% paired
geometric mean), so the complete workload is neutral. The supported aligned
conic control is likewise neutral. On the newly completed cubic, one shared
all-four arrangement takes 2.302 ms versus 9.130 ms for four independent
authoritative calls, a 3.97x speedup. Over 100 batches, sharing reduces
allocation calls from 14,243,895 to 3,711,595 (-73.94%) and temporary
allocations from 419,323 to 109,423 (-73.90%). The complete 67-cell heap
profile is exactly unchanged at 8,295,412 calls, 1,392,519 temporaries, and
34.70 MiB peak heap.

The matched pathological image adds 16,560 stripped bytes and 16,396 loadable
bytes (0.29%); the focused batch image adds 20,752 stripped bytes (0.42%). The
complete static graph moves from 23,086 nodes/39,896 edges to
23,136/40,006; source-only growth is 45 nodes and 97 edges. All 270
all-feature unit tests, the complete integration/documentation suite, both
policy regressions, both warning-denied Clippy matrices, formatting, and the
Hypersolve all-feature/no-default suites pass. Hypermesh was not modified.
Complete evidence is in
[`2026-07-31-projective-cubic-shared-component.json`](benchmarks/checkpoints/2026-07-31-projective-cubic-shared-component.json).

## Native circular Boolean publication checkpoint (2026-07-31)

The authoritative `CurveRegionBooleanContext` now publishes a lazy native
line/arc view whenever every retained result fragment is provably affine or
circular. This is a view of the same arrangement result, not a second Boolean
engine. Rational quadratics and arbitrary-degree rational Beziers retain their
implicit conic and exact circle support through splitting and reduction. A
single circular-conic recognizer now serves publication and straight-skeleton
callers; the historical straight-skeleton copy was deleted.

The hard regression intersects a native circle with a second circle whose four
rational-quadratic spans were exactly elevated to cubics. One exact support
relation is shared across every promoted span pair. Exact witness parameters
are cached by clone-shared curve data and retained `Point2` identity, with an
exact control-hull rejection before conic inversion. Physical contacts likewise
merge by retained point identity before falling back to scalar distance proof.
The result preserves exact `Point2` witnesses, lowers selected endpoint images
to provenance-bearing rational quadratics, and lazily computes native contours
and material/hole roles only when requested.

Split elevated curves already carry a certified quadratic root frame and an
exact lineage interval. Publication now evaluates the quadratic blossom on
that interval instead of running inverse degree elevation and proving all
homogeneous residuals again. The first complete implementation recorded
66,610,605 Callgrind instructions in the focused process; witness reuse and
lineage reconstruction reduce that to 42,786,356. No finite coordinate,
tolerance, or sampled carrier is introduced. STRICT requires the exact
certificates; APPROXIMATE_512 can terminate only inherited predicate decisions
and still returns the same exact geometry while reporting consumption.

Both policies publish native contours for union, intersection, difference,
and XOR. Total fragment counts are `[8,4,6,12]`. The historical parent has the
same totals but leaves `[4,4,4,8]` algebraic-endpoint fragments and cannot
publish native contours; the candidate leaves none. Eleven matched,
alternating CPU-14 pairs measure 965.828 us for the complete candidate and
685.571 us for that incomplete historical result, a 40.88% median completion
premium. The candidate is only 2.19% slower than its own 945.101 us native
circle control. One shared candidate arrangement is 3.23x faster than four
candidate calls.

The already-complete native controls improve materially. Overlapping circles
move from 1.159 ms to 945.101 us (-18.47% median, -18.45% paired geometric
mean). Capsules move from 549.686 to 451.288 us (-17.90% median, -18.26%
paired mean). Heaptrack over the native-circle process reduces allocation
calls 20.01%, temporary allocations 14.32%, and peak heap 2.50%.

For the newly completed elevated case, exact quadratic-surd witness proof
raises total allocation calls 50.48% relative to the unresolved historical
output. Those allocations are short-lived: temporary allocations fall 57.97%,
peak heap falls from 266.89 to 242.59 KiB (-9.10%), and retained leaked memory
falls from 72.33 to 51.95 KiB. Callgrind records a 21.41% instruction premium
over the incomplete historical path, consistent with the wall-clock result.

Matched release size grows 29,592 file bytes, 19,400 stripped bytes (0.377%),
18,792 text bytes (0.385%), and 20,472 loadable bytes (0.398%). The source
graph moves from 17,003 nodes/28,734 edges to 17,064/28,864. This sub-half-
percent cost is accepted for a new exact completion class; eager native
publication was rejected because it made ordinary circle Booleans about four
times slower. The retained lazy design instead speeds those ordinary paths.

All 29 all-feature and 12 no-default focused Boolean tests pass, including
explicit STRICT/APPROXIMATE_512 native-publication and noncircular-conic
negative regressions. The complete all-feature suite passes: 270 library tests,
every integration target, the adversarial Boolean corpus, and doc tests. Both
warning-denied Clippy matrices, formatting, and the shared straight-skeleton
recognition test pass. The complete no-default suite reaches the same inherited
eight rational-moment equality failures as the exact parent revision; the
failures are predicate-disabled `None` results rather than this cut's Boolean
regressions. Hypermesh was not modified. Complete evidence is in
[`2026-07-31-native-circular-boolean-publication.json`](benchmarks/checkpoints/2026-07-31-native-circular-boolean-publication.json).

## Exact rational Bezier parallel carrier checkpoint (2026-07-31)

`BezierParallel2` is now a one-word clone-shared exact carrier for native
quadratic/cubic and arbitrary-degree rational Beziers. Polynomial sources stay
native; homogeneous power bases, tangent numerators, and their derivatives are
built only on first use and shared thereafter. For `P=(X/W,Y/W)`, the carrier
uses `H=(X'W-XW',Y'W-YW')`, evaluates
`P+d*R90(H)/sqrt(H dot H)`, differentiates that expression exactly, rejects
projective denominator roots, and isolates rational offset cusps from
`d W^2 (H' cross H)+|H|^3=0` with exact post-square sign filtering.

Homogeneous PH sources materialize exactly as
`(XS-dW Hy, YS+dW Hx, WS)`. The former arbitrary 32-degree search ceiling is
gone: once `WS` is certified strictly positive on the unit interval,
incremental Bernstein elevation continues to the mathematically guaranteed
all-positive representation. A regression whose first positive representation
is degree 65 passes under STRICT and APPROXIMATE_512. Circular rational conics
retain a degree-two same-parameter fast path, including exact radius collapse
and negative radial reversal. Regular rational PH spans now enter certified
`CurvePath2` parallels without chord fallback.

Fifteen alternating CPU-9 parent/candidate release pairs measured:

| Workload | `92b9477` | `8284dcf` | Change |
| --- | ---: | ---: | ---: |
| Exact carrier construction | 1,594.1 ns | 66.0 ns | -95.86% |
| Repeated exact point evaluation | 5,200.5 ns | 3,996.0 ns | -23.16% |
| Exact polynomial PH materialization | 15,921.7 ns | 15,745.7 ns | -1.11% |

Heaptrack over 100,000 constructions records 4,300,074 to 100,040 allocation
calls (-97.67%), 800,002 to 100,002 temporary allocations (-87.50%), and a
2.97% peak-heap reduction. Over 10,000 evaluations, allocations fall 27.60%;
the retained lazy caches add a visible 1.03 KiB peak-heap sentinel. The matched
release benchmark executable grows 55,488 bytes (0.87%), with text up 1.18%.
That first-cut size cost is accepted for general rational exactness and removal
of the mathematical completion cap; piecewise low-degree PH publication is the
next memory/size optimization boundary.

The seven-process competitive open-cubic median improves 1.38% for
Hypercurve's certified lane and 1.05% for its weaker chord control; Curvo's
floating heuristic is unchanged within noise (+0.49%). The guarantees remain
deliberately non-equivalent. All 274 all-feature library tests, the complete
integration/adversarial/doc suite, 38 focused tests in both feature matrices,
formatting, and both warning-denied Clippy matrices pass. Hypermesh was not
modified. Complete raw samples and evidence are in
[`2026-07-31-exact-rational-bezier-parallel-carrier.json`](benchmarks/checkpoints/2026-07-31-exact-rational-bezier-parallel-carrier.json).

## Exact parallel-pair component checkpoint (2026-08-02)

`BezierParallel2::parallel_intersections` now completes general exact
parallel/parallel interaction through one authority. Same-direction source
overlap is selected only when the signed distances are equal; reversed source
overlap requires opposite signed distances. Partial source ranges retain their
exact reparameterization. Other positive-dimensional parameter components are
extracted through Hypersolve, divided exactly from both equations, and the
residual system is projected again so isolated contacts are not lost beside a
shared component. A component fast probe is deliberately nonauthoritative:
degenerate resultants always retain the exact component path.

Coupled algebraic candidates first use exact affine box restriction and
tensor-Bernstein signs for rejection. An exact midpoint-Jacobian adjugate
preconditions rotated transverse systems for a Poincare-Miranda existence
certificate. Progressive isolator refinement is now identical with and
without the predicate feature. For independent regular tangents, the two
selected signed projection equations uniquely determine the separation vector,
so the squared-norm eliminant need not be replayed. STRICT and
APPROXIMATE_512 traverse this same proof graph; the latter may terminate only
an inherited equality decision at 512 bits and never substitutes approximate
geometry.

The accompanying Hypersolve cuts accelerate bounded rational resultants and
replace equal-degree eliminated systems through degree 12 with an `n` by `n`
polynomial Bezout matrix instead of a `2n` by `2n` Sylvester matrix. Direct
resultant orientation tests and deterministic Bezout/Sylvester cross-checks
cover both retained axes through degree five.

Pinned release timings for the complete new group are 31.676 ms for the
general quadratic contacts, 292.014 us for partial source overlap, 1.451 ms
for removal and residual handling of a false source component, and 730.318 ms
for the deliberately hard cubic residual algebraic contact. The corresponding
candidate projections take 30.012 ms, 292.304 us, 210.474 us, and 2.707 ms.
Against `ea99fe6`, three alternating pinned pairs put the already-supported
general candidate at 29.851 versus 29.346 ms (+1.72%) and complete contact
replay at 31.015 versus 30.402 ms (+2.02%). The historical revision cannot
produce complete results for the newly measured overlap/component cases, so
those rows are completion costs rather than like-for-like regressions.

Heaptrack over the mixed-iteration group records 187,853,454 allocation calls,
7.33 MiB peak heap, and 20.37 MiB recorder-inclusive peak RSS. Live memory is
bounded, but the short-lived exact resultant/component allocation traffic is a
clear later optimization target. The matched release image adds 45,288 file
bytes and 36,572 text bytes (0.64% text), with no per-carrier growth. The
workspace graph contains 30,433 nodes and 55,096 edges, up 202 and 525 from
the exact-similarity checkpoint including its new tests and benchmark lanes.

All 334 all-feature library tests and every integration, adversarial,
fuzz-corpus, and documentation target pass. The no-default matrix passes all
298 library tests and every available integration target. Both warning-denied
Clippy matrices, benchmark compilation, formatting, and diff checks pass.
Hypermesh was not modified. Complete machine-readable evidence is in
[`2026-08-02-exact-parallel-pair-components.json`](benchmarks/checkpoints/2026-08-02-exact-parallel-pair-components.json).

## Policy-complete algebraic parameter ordering checkpoint (2026-08-02)

Hypercurve now has one policy-aware bridge for represented-root comparison and
arithmetic. Arrangement endpoint identity, algebraic tangent order, rational
Bezier coordinate equality, and parameter ordering no longer call Hypersolve
through independent policy assumptions. Each bridge runs STRICT evidence first;
if only APPROXIMATE_512 succeeds, it records terminal consumption in the
enclosing curve operation before returning the result. Hypersolve arithmetic
itself now requires an explicit policy at every caller, with no compatibility
overload.

For exact-rational selected roots, Hypersolve can prove an exact translation
from normalized polynomial coefficients, affine-transform the selected
isolator, and accept the candidate only after an exact common-root proof. Two
quadratic roots separated by `2^-600` therefore order exactly under STRICT and
remain Certified under APPROXIMATE_512. A companion nested-radical fixture is
outside the bounded rational algebraic package: it stays explicit uncertainty
under STRICT and reaches equality only at APPROXIMATE_512's 512-bit terminal,
with `Approximate512Consumed`. STRICT retains the historical 64 exact
bisections before symbolic difference construction; only approximate policy
pays its specified 512-step terminal. Unit isolators touching zero also gain an
exact constant-coefficient sign proof instead of needless endpoint refinement.

The matched common-path performance gate is effectively neutral. Ten shared
analytic-square all-four Boolean batches move from 71,626,820 to 71,661,655
Callgrind instructions (+0.0486%). Three alternating pinned process medians for
the exact line/arc capsule batch move from 383.713 to 377.705 us (-1.57%). A
current competitive sample measures 376.729 us for the exact batch and 9.019 us
for four Cavalier finite calls; the 41.77x ratio is a contract difference, not
parity, because the latter has no canonical-Real witnesses or strict policy.
The hard polynomial-graph replay is likewise neutral at 32.31 versus 32.55
seconds in optimized tests.

Heaptrack is exactly unchanged on 25 analytic batches: both artifacts record
132,323 allocation calls, 9,596 temporary allocations, and 154.91 KiB peak
heap. The representative production artifact adds 23,456 `.text` bytes
(0.530%) and 25,360 stripped bytes (0.408%), with no public-carrier growth. The
Hypercurve/Hypersolve static graph contains 32,268 nodes and 59,743 edges, up
64 and 137 from the preceding checkpoint. All 210 Hypersolve and 375 Hypercurve
all-feature unit tests, Hypersolve's README/property/smoke suites, the directly
affected Hypercurve integration suites, both warning-denied Clippy matrices,
formatting, and both feature build matrices pass. Hypermesh was not modified.
Complete evidence is in
[`2026-08-02-algebraic-parameter-policy-ordering.json`](benchmarks/checkpoints/2026-08-02-algebraic-parameter-policy-ordering.json).

## Exact orthogonal retained-algebraic erosion checkpoint (2026-08-05)

The authoritative `CurveRegion2::offset` route now contracts a single-material
nonconvex axis-aligned retained-algebraic region through local wavefront events.
One exact finite coordinate-fiber arrangement handles ordinary contraction,
arm disappearance, equality at a collapsed neck, separation past that neck,
and complete disappearance. Exact coordinate ordering produces integer grid
indices and a compact occupancy bitmap; no rational/dyadic sample coordinate,
epsilon, or binary64 geometry enters the result. Both authored orientations,
`NonZero` and `EvenOdd`, and STRICT/APPROXIMATE_512 pass. The approximate policy
uses the same exact geometry and can terminate only through the shared 512-bit
decision authority.

The optimized route retains certified source directions, lazily shares sorted
x/y fibers and bounds, constructs perpendicular crossings from already-proved
bracketing, and translates certified chords without replaying their endpoint
equality. Against the first complete scheduler at `0c42d45`, five matched
CPU-11 process medians fall from 893.011 to 339.949 us per operation (-61.93%).
Retired instructions fall 63.04%, cycles 61.84%, branches 63.25%, and branch
misses 62.12%. The retained-algebraic lane is now 2.19x the same operation on
native exact represented coordinates and 1.52x its retired instructions.

Matched Heaptrack traces over 100 operations reduce allocation calls from
2,329,058 to 800,409 (-65.63%), temporary allocations from 273,797 to 56,661
(-79.31%), and peak heap from 259.19 to 234.46 KiB (-9.54%). `CurveRegion2`
remains a one-word clone-shared handle. The production-like all-feature image
adds 2,504 text bytes (0.036%) and 2,544 stripped bytes (0.036%); the
no-default artifact has identical allocated sections. The 35,255-node,
68,054-edge Hypercurve/Hypersolve graph confirms one public offset route through
the private scheduler and back into `regularized_region_raw` and the existing
Boolean context.

The refreshed competitive control measures 150.387 us for Hypercurve's native
canonical-`Real` exact region result and 11.092 us for Cavalier Contours' `f64`
contour result (13.56x). This is throughput context, not semantic parity:
Cavalier does not retain selected algebraic fields or implement Hyper's
STRICT/APPROXIMATE_512 topology contract. Coupled material/hole wavefront
events, retained algebraic circular arcs for round joins/fillets, diagonal
selected-field parallels, and general non-orthogonal post-collapse scheduling
remain explicit boundaries. Hypermesh was not modified. Complete evidence is
in
[`2026-08-05-exact-orthogonal-algebraic-erosion.json`](benchmarks/checkpoints/2026-08-05-exact-orthogonal-algebraic-erosion.json).

## Selected-algebraic round-offset checkpoint (2026-08-05)

Axis-aligned retained-algebraic regions now keep round joins exact when a
corner center exists only in a selected field. Direct circles reuse the
existing algebraic-cusp circle frame, fragment, winding, split, and pair
machinery; exact-rational centers still lower to the smaller rational-conic
carrier. Authored endpoint images are proved once and shared thereafter,
translated chords retain their certified axis, adjacent circle tangencies are
discharged structurally, and a complete selected supporting circle is rejected
against an exact carrier box only after strict separation. Raw fragments still
rejoin `regularized_region_raw` and `CurveRegionBooleanContext`; there is no
second offset or Boolean engine.

Matched CPU-11 measurements against the first complete exact implementation
at `1545874` are:

| Workload | First complete | Optimized `78ee137` | Change |
| --- | ---: | ---: | ---: |
| Selected-algebraic exact round | 969.788 us | 254.910 us | -73.71% |
| Same-fixture exact miter | 215.579 us | 175.499 us | -18.59% |
| Cavalier Contours `f64` round | 1.115 us | 1.141 us | contextual |

The optimized exact round is 1.45x its exact-miter control and 223.43x the
finite Cavalier sentinel. The latter ratio is not semantic parity: Cavalier
does not retain selected algebraic fields, exact topology witnesses, or
STRICT/APPROXIMATE_512 evidence. The historical semantic control at
`dc98de0` rejected the selected-center operation and therefore has no valid
target latency. Five fixed-work perf repetitions confirm the wall result:
instructions fall 73.72%, cycles 73.72%, branches 73.99%, and branch misses
80.23%.

Heaptrack over 100-operation processes records round allocation calls falling
from 1,197,865 to 368,924 (-69.20%), temporary allocations from 124,656 to
42,664 (-65.77%), and peak heap from 293.77 to 163.23 KiB (-44.44%). The
incremental round-minus-miter allocation count falls 97.41%; the optimized
round now costs 5.45% more calls and 0.67% more peak heap than exact miter.

Against the matched rejecting semantic control, the representative
all-feature image adds 15,704 text bytes (0.228%) and the no-default image adds
6,084 text bytes (0.100%). The optimization itself adds 4,812 text bytes
(0.050%) to the all-feature comparative image while removing 73.72% of exact
round instructions. A regenerated 29,162-node/56,262-edge graph confirms the
single public route through the existing offset scheduler and Boolean context.

All 469 all-feature library tests, 57 promotion tests, and 29 focused
CurveRegion Boolean tests pass. The no-default check, formatting, diff check,
both warning-denied no-dependency Clippy matrices, and representative release
builds pass. The policy regression runs both
STRICT and APPROXIMATE_512, remains Certified in both, and asserts that the
new structural pair paths eliminate every general solver survivor in the
fixture. The multi-hour all-target fuzz matrix is not claimed at this
checkpoint. General circle/chord pairs, transformed direct-circle tangent
evidence, diagonal selected centers, correlated centers, circle re-offsetting,
and general retained-algebraic fillets remain explicit boundaries. Complete
evidence is in
[`2026-08-05-selected-algebraic-round-offset.json`](benchmarks/checkpoints/2026-08-05-selected-algebraic-round-offset.json).

## Truthful exact-Real algebraic image bridge checkpoint (2026-09-02)

Hypercurve now consumes Hypersolve's general exact-`Real` arithmetic terminal
as a successful result everywhere the represented-root bridge uses it. A
STRICT exact-`Real` result returns before an unnecessary APPROXIMATE_512 retry,
and tangent-sign, arrangement-negation, and selected-parameter relation
consumers retain the result instead of reporting unsupported arithmetic. The
three result-bearing statuses are recognized through one shared predicate;
reports that omit both result carriers still fail closed.

Root metadata now describes the scalar payload rather than merely the presence
of an exact point. `ExactRationalWitness` requires
`Real::exact_rational_ref`; a radical, pi expression, or other exact scalar is
an `IsolatingInterval` even when its point is retained. Tangent and arrangement
construction share that rule instead of duplicating synthetic root builders.
Conversely, a valid singleton received from Hypersolve with structurally equal
lower and upper endpoints can become `BezierParameter2::Exact` even when the
canonical representation intentionally omits `exact_root`. Policy-equal but
structurally different bounds do not enter this path. No public carrier, cache
field, persistent allocation/layout, coordinate order, or coefficient order
changed.

Four independent pre-fix library regressions captured the wrong kind, rejected
exact-`Real` tangent scalar, rejected arrangement negation, and retained
parameter wrapper; the public rational-Bezier image also failed its truthful
kind assertion. Post-fix, the exact-`Real` filter passes 7/7 under default,
all-feature, and no-default builds, the public algebraic-image suite passes 9/9
under all three configurations, and all 26 parameter tests pass. The rational
image retains its `[x,y]` order and common denominator, constructs under
STRICT, and needs APPROXIMATE_512 only in the test's independent comparison of
two mathematically equal but structurally different `Real` expressions.

The existing release benchmark retains identical work counts. One pre-change
sample and five post-change direct runs give post medians of 18.985 us for
degree-32 Bernstein conversion, 2.336 us for Sturm isolation, 12.510 us for
refined ordering, 17.616 us for quintic isolation, 35 ns for cached rational
reconstruction, 2.304 us for polynomial point/tangent images, and 59 ns for
cached rational point/tangent images. These are noise-neutral against the
single 19.152 us / 2.337 us / 12.541 us / 17.099 us / 33 ns / 2.304 us / 56 ns
baseline; no comparative timing claim is made from a one-process baseline.
The current default/all-feature rlibs are 43,082,884 and 44,967,768 bytes, but
the reopened worktree contains a concurrent 9,500-line offset change, so those
absolute sizes are not misrepresented as byte-matched bridge deltas.

Both release builds, warning-denied all-feature rustdoc, formatting, and diff
checks pass. Strict all-target/all-feature Clippy stops on 15 diagnostics in
the pre-existing concurrent offset/region edits; with exactly those unrelated
lint classes exempted, the same complete Clippy surface passes. A default
851-test library run passed every bridge-owned test but exposed multiple
failures in that concurrent topology work and was interrupted after several
silent minutes, so this checkpoint deliberately does not claim a green global
Hypercurve gate. Complete machine-readable evidence and the caveat are in
[`2026-09-02-exact-real-algebraic-image-bridge.json`](benchmarks/checkpoints/2026-09-02-exact-real-algebraic-image-bridge.json).

## Stripped exact-point API checkpoint (2026-09-02)

The represented-root bridge now exposes one point vocabulary. Hypercurve's
public query is `represented_exact_point`; its parameter and range promotions
are `promote_represented_exact_point` and
`promote_represented_exact_endpoints`. The three rational-named public methods
were deleted rather than retained as compatibility shims. Private point,
coordinate, vector, center, and component-frame helpers were renamed in place.
Hypersolve likewise exposes only `exact_point_witness`; a caller that truly
needs a rational numerator and denominator must prove that narrower fact with
`Real::exact_rational_ref`.

All 39 production uses of the former Hypersolve alias were classified. None
consumed a rational payload, while the actual rational-root theorem and
reconstruction paths already used the explicit rational gate. The shared
`OnceLock<Option<Real>>` cache and every persistent carrier retain their prior
layout. A non-rational linear root such as `1/pi` now exercises the public
exact-point query and promotion directly. A source-free `pi` point also folds
through the selected tensor basis as a constant without manufacturing a
source axis; represented roots without materialized points remain correlated
field axes.

The all-feature and no-default parameter integrations pass 27/27, the image
integrations pass 9/9, and the exact-Real filters pass 7/7. The selected tensor
constant regression, parameter module, and the three affected rational-curve
controls pass. Both releases, no-default all-target checking, warning-denied
rustdoc, formatting, and raw all-target/all-feature Clippy with `-D warnings`
pass. Four unused recursive-projective target helpers were deleted, and the
15 diagnostics inherited from the reopened offset/region work were resolved
without lint allowances.

Ten direct benchmark executions retain identical work counts. Their medians
are 19.361 us Bernstein, 2.320 us Sturm, 12.686 us refined ordering, 17.187 us
quintic isolation, 33.774 ns rational reconstruction, 2.280 us polynomial
point/tangent images, and 58.018 ns cached rational point/tangent images. The
movement from the preceding bridge medians is noise-scale. Matched rlibs shrink
from 43,084,470 to 43,076,812 bytes by default (-7,658) and from 44,970,464 to
44,962,270 bytes with all features (-8,194); these are directional archive-size
measurements, not linked executable claims.

This checkpoint does not claim global release readiness. The rational-Bezier
aggregate passed 47 cases before its final polynomial-graph replay remained
CPU-bound for several minutes, and the prior broad library run exposed
unrelated topology failures in the reopened Boolean/offset work. Those are the
next release blockers. Complete evidence is in
[`2026-09-02-exact-point-payload-alias-reconciliation.json`](benchmarks/checkpoints/2026-09-02-exact-point-payload-alias-reconciliation.json).

## Canonical scalar API qualification (2026-09-05)

Hypercurve exposes Hyperreal's `ZeroKnowledge` directly; the `ZeroStatus` alias
is deleted, with no compatibility export. Hyperlimit and Hyperlattice likewise
use the canonical structural type names. Thirteen production files across
Hypercurve and Hyperlimit were verified to differ only in those names and
formatting. A public endpoint-tangent regression pins Hypercurve's canonical
return type. Hyperlattice's accompanying cleanup removes 36 scalar forwarding
functions, 21 duplicate private matrix helpers, and eight no-op public abort
methods; native scalar domain checks and genuine matrix cancellation remain.

The complete all-feature release suite now passes 1,747 tests with zero failures
and zero ignored cases, using `--include-ignored --test-threads=2`. This includes
all six opt-in offset/analytic-contact unit cases and all three opt-in cusp or
stationary-source stroke cases. The no-default release suite passes 1,709 tests;
its four ignored cases are covered by the all-feature run. Strict all-target,
all-feature Clippy, warning-denied rustdoc, minimal all-target checking, fuzz
target builds, formatting, and diff checks pass. The UI passes 37 tests, strict
Clippy, and a release WASM build.

Downstream release qualification passes Hyperlimit 361 all-feature and 348
minimal tests, Hyperlattice 203 library/integration tests, Hypertri 191 tests,
Hypersolve 794 tests, and Hypermesh 222 tests. Hypermesh's seven manual/external
stress cases remain ignored. Hyperreal source is unchanged from the preceding
qualified checkpoint. These current gates supersede the historical incomplete
or failing aggregate runs described in the September 2 entries above.

This is a green local functional gate, not a claim that uniform geometry
performance, full slow-fixture memory accounting, or release readiness is
finished. No browser, coverage, deployment, publication, or push is included.
Matched scalar/matrix timings, allocation checks, executable sizes, source
fingerprints, and validation-log hashes are retained in
[`2026-09-05-native-scalar-api.json`](benchmarks/checkpoints/2026-09-05-native-scalar-api.json).

## Native fiber specialization qualification (2026-09-06)

The selected-fiber paths now reuse `bivariate_specialize_second` and native
`Real::eval_poly`; the duplicate Horner evaluator is deleted. Production
shrinks 14 lines, with no public API, compatibility layer, or carrier-layout
change. Two regressions cover native quadratic-root zero certificates and
ragged/dense coefficient ordering. The former evaluator lost a known-zero
certificate; this is not a claim that its numerical result was wrong or that
an observed end-to-end Boolean blocker was fixed.

The current stack, including concurrent Hyperreal `bd92d87`, passes 1,749
all-feature release tests with zero ignored cases, 1,711 minimal release tests,
and 37 UI tests. The four minimal opt-in cases are covered by the all-feature
run. Strict lint, documentation, fuzz compilation, formatting, and release
WASM checks pass. A stale fuzz assertion expected a nonmonotone coordinate
image to fail despite its existing exact-success regression. The corrected
oracle checks the represented coefficients and strict bounds; the saved input
and a fresh 1,024-run sanitizer-enabled corpus replay pass.

Three alternating CPU-pinned pairs put selected-fiber, recursive chord, and
recursive radial test medians at 53.86 -> 52.28, 16.98 -> 16.87, and
31.20 -> 29.93 seconds. The region benchmark moves 5.84 -> 5.79 seconds.
This is not a uniform speedup: seven further rational-benchmark pairs confirm
cached point incidence at 148.104 -> 176.752 ns (+19.34%). Twenty-iteration
whole-process Callgrind controls move -0.08387% for rectangles, +0.04474% for
circles, and -0.03045% for capsules. The circle result is not a strict
no-instruction-regression pass. Native certificate preservation takes priority
over these recorded costs; flat performance remains an open objective.

Complete raw Heaptrack recordings of the selected-fiber test both contain
1,438,323,054 allocations. Requested allocation traffic is 55,945,825,188
versus 55,945,825,493 bytes; peak live heap is 1,822,814 versus 1,822,815 bytes,
and end-live heap is unchanged at 993,904 bytes. These are complete libtest
processes, not geometry-only counts, and end-live bytes are not a leak diagnosis.
Heaptrack's allocation-index rehash exhausted memory during interpretation.
A local streaming counter, checked against its small-workload interpreter and
allocation histogram, accounts for both full traces with about 14 MiB analysis
RSS. Partial recordings and failed interpretations are excluded from the gate.
Full memory accounting for the other slow/pathological workloads remains open.

Matched production benchmark images each lose 2,016 `.text` bytes, with file
reductions of 3,480--3,632 bytes; matched WASM shrinks 2,281 bytes. The frozen
unit/timing/heap pair uses Hyperreal `21e76ea`; the separate production benchmark
and WASM pairs both use `bd92d87`. Live functional gates were repeated on the
new dependency revision. All 62 timing invocations and 590 per-lane measurements,
including regressions, are retained in
[`2026-09-06-native-fiber-specialization.json`](benchmarks/checkpoints/2026-09-06-native-fiber-specialization.json).
ExactCorelib mining/uplift remains closed; full release readiness remains open.

## Ordered-field subdivision reuse (2026-09-06)

Hypersolve `42f2bdb` reuses the existing ordered-field Bernstein kernel's
midpoint tableau for both children. Recomposition every eight levels bounds
the accumulated coefficient-arithmetic depth above each fresh interval
composition. The public API, represented-root deflation, exact sign authority,
and complete caller fallback are unchanged. This adds 28 production Rust lines
and 166 regression-test lines; it introduces no compatibility interface.

Complete allocation-stack attribution identified interval power-to-Bernstein
recomposition on 99.3821% of the baseline selected-fiber allocation paths.
The matched complete libtest processes fall from 1,438,323,054 to 581,778,683
allocations (-59.55%), and from 55,945,825,259 to 24,045,842,988 requested bytes
(-57.02%). Peak live heap falls from 1,822,879 to 1,495,808 bytes (-17.94%);
end-live heap falls from 993,904 to 574,240 bytes. These include libtest and
retained process state; end-live bytes are not a leak diagnosis. Both profiles
use Hyperreal `bd92d87` and the same Hypercurve source. The validated streaming
counter analyzes the complete traces using 14,844/14,412 KiB RSS. Initial
recordings split by a sandbox FIFO collision are excluded.

Matched all-feature native benchmark images grow by 2,912--5,328 `.text` bytes
and 5,704--10,360 file bytes; the matched WASM demo shrinks by 14,044 bytes.
The native growth is an explicit cost of the higher-priority improvement.
Three alternating, CPU-pinned timing pairs reduce the selected-fiber median
from 52.80 to 20.76 seconds (-60.68%). The chord control is 17.27 -> 17.37
seconds (+0.58%), radial control 30.23 -> 30.12 (-0.36%), and the broader
Bézier-region benchmark 6.47 -> 6.59 (+1.85%). The rational-Bézier process
median remains 0.36 seconds at coarse whole-process timing resolution.
An initial +7.44% algebraic-derivative lane becomes +1.29% across seven
additional pairs (177.104 -> 179.388 ns); both sets remain in the report.
Rectangle/circle/capsule instruction controls change by +0.0990%, -0.0347%,
and +0.0145%. This is not a blanket no-regression result. All 62 timing
invocations and 590 per-lane measurements are retained in
[`2026-09-06-ordered-field-subdivision.json`](benchmarks/checkpoints/2026-09-06-ordered-field-subdivision.json).

The all-feature suite passes 1,749 tests with none ignored; the minimal-feature
suite passes 1,711 with four ignored cases covered by the full run. Hypersolve
passes 799 optimized all-target checks and its 85% production-coverage gate
at 86.30%. Strict lint, representation/cache layouts, allocation lifetimes,
fuzz-target compilation, docs, and UI/WASM gates also pass.
ExactCorelib mining/uplift remains closed. Full Hypercurve release readiness,
uniform performance, and complete memory accounting for the other slow and
pathological workloads remain open.

## Late exact retained-root refinement (2026-09-06)

A certified algebraic parameter can become exactly represented during any
refinement stage, not only the initial 64-step pass. Selected-fiber predicate
signs now reuse the existing exact univariate specialization when that happens
later. This removes a reachable panic without changing the public API, root
refinement schedule, terminal policy, or root authority. Production grows nine
Rust lines and regression tests grow 70; no compatibility interface is added.
The regression retains `2^-100` algebraically after 64 steps and discovers its
exact value by 128 while the selected fiber stays irrational. Positive and
negative predicates remain certified under both STRICT and APPROXIMATE_512.
The frozen baseline fails this test; the candidate passes. An initial command
that selected zero tests is explicitly excluded from the regression gate.

All-feature release qualification passes 1,750 tests with none ignored;
minimal features pass 1,712 with four opt-in cases covered by the full run.
Strict lint, documentation, fuzz-target compilation, 37 UI tests, and release
WASM gates pass. No new fuzz campaign or full heap profile ran in this slice.

Three alternating pinned pairs give selected-fiber medians of 20.42 -> 20.44
seconds (+0.10%), chord 16.77 -> 16.85 (+0.48%), radial 29.61 -> 29.60
(-0.03%), and the Bézier-region process 6.37 -> 6.43 (+0.94%). Seven additional
native benchmark pairs put the region process at 6.39 -> 6.37 (-0.31%) and
cached classification at 37,790.761 -> 37,911.063 ns (+0.32%), compared with
the initial +5.49%. The repeated degree-12 axis-monotonicity lane is +4.32%
and algebraic contact replay +2.89%; these remain explicit performance
follow-ups. Rectangle/circle/capsule instruction controls change -0.08630%,
-0.00113%, and +0.00200%. This is not a uniform no-regression result.
Matched native images each lose 96 `.text` bytes and 8--32 file bytes;
the WASM demo grows 296 bytes. Memory observations here are whole-process
peak RSS, not fresh allocation or complete-heap accounting.

An independent pilot that reused each narrowed fiber interval with unchanged
refinement tranche sizes was slower (20.71 -> 21.77 seconds) and was removed
before qualification of this correctness fix. All 76 retained timing
invocations, 856 lane measurements, rejected-pilot evidence, and 198 reverified
artifacts are recorded in
[`2026-09-06-late-exact-fiber-refinement.json`](benchmarks/checkpoints/2026-09-06-late-exact-fiber-refinement.json).
ExactCorelib mining/uplift remains closed. Full Hypercurve release readiness,
uniform performance, and remaining slow/pathological heap coverage stay open.
A separate algebraic-only assumption in selected-circle rational contact
seeding remains under audit; this fix does not claim to cover it.

## Shared finite-fiber seeding (2026-09-06)

Scalar parameters, rational circle contacts, and analytic circle contacts now
share finite-fiber refinement, exact-center representation, complete Hypersolve
root isolation, and status translation. The seed operation borrows incidence
and consumes the caller's refinement parameter; contact authorities retain
their original ownership. Both circle seed paths validate and isolate inside
an explicit STRICT predicate pass, while later predicates keep the requested
context. Production shrinks 14 Rust lines and tests grow 89. No public API,
compatibility shim, or parallel root solver is added.

The regression constructs a regular circle centered at `(1/2, 0)` from a
certified algebraic representation of its center parameter. The baseline
panics when refinement represents that center exactly. The shared dispatch
instead certifies both irrational contacts with `x=0`, their coordinates
`y=+/-sqrt(3)/2`, and opposite tangent-cross signs under both policies.
All-feature release qualification passes 1,751 tests with none ignored;
minimal features pass 1,713 with four opt-in cases covered by the full run.
Strict lint, docs, fuzz-target compilation, 37 UI tests, and release WASM pass.

Complete heap recordings of the existing general rational-contact test each
contain 137,180,221 allocations. Requested traffic is 21,093,473,768 ->
21,093,473,921 bytes; peak live heap is 12,806,848 -> 12,806,553 bytes, and
end-live heap remains 443,528 bytes. These are full libtest processes, not
geometry-only counts or leak diagnoses. Both streams validate completely;
streaming accounting uses 9,540/9,652 KiB analysis RSS. Independent stack sums
agree with raw totals. Rational equality accounts for 74.9257% of nearest
exact-stack allocation ownership in both versions; that remains an upstream
optimization candidate, not a speedup delivered by this consolidation.

Three alternating pinned pairs give selected-fiber medians of 20.86 -> 20.62
seconds (-1.15%), general contacts 11.60 -> 11.39 (-1.81%), chord 17.20 ->
17.13 (-0.41%), radial 29.94 -> 30.23 (+0.97%), and region 6.61 -> 6.48
(-1.97%). Seven additional native pairs put region at 6.49 -> 6.43 (-0.92%),
but retain degree elevation at 11.89968 -> 12.69673 ns (+6.70%) and algebraic
line-image overlap at 12,111.39 -> 12,769.022 ns (+5.43%). Cached point
incidence is -0.17% in those additional pairs, versus the initial +3.71%.
Rectangle/circle/capsule instruction controls change -0.08260%, +0.03951%,
and +0.01668%. This does not satisfy a uniform no-regression gate.
Native text grows 304--1,072 bytes and files grow 1,368--1,696 bytes;
the WASM demo shrinks 542 bytes. These costs remain explicit.

All 82 timing invocations, 856 lane measurements, both complete heap profiles,
and 216 reverified artifacts are retained in
[`2026-09-06-shared-fiber-seeding.json`](benchmarks/checkpoints/2026-09-06-shared-fiber-seeding.json).
No new fuzz campaign ran. ExactCorelib mining/uplift remains closed; full
release readiness, uniform performance, and remaining slow/pathological heap
coverage stay open. STRICT replay of exact contacts created under approximate
policy remains a separate audit; this regression does not yet cover it.

## Certified contact replay and tangent orientation (2026-09-06)

Certified selected-fiber rational and analytic contacts constructed under
`APPROXIMATE_512` now replay under `STRICT`. Publication uses the existing
consumed-policy authority; an actual terminal decision still prevents strict
replay. Selected-fiber angle order and bracket queries use the caller's policy
instead of silently reusing the construction policy. No public API or
compatibility interface is added, and duplicate contact construction is removed.

Independent tangent assertions also exposed reversed rational-circle dot
signs. For radius vector `r`, target tangent `v`, and traversal `turn`, the
correct relation is `dot(turn*J(r), v) = turn*cross(r, v)`. The selected-fiber,
ordinary one-field, and pair-radial replay/publication sites now share the
existing turn-sign convention. Both circle traversals, both horizontal cutter
traversals, and both policies are covered. Production shrinks 21 Rust lines;
tests grow 153. All four focused regressions pass after their recorded failures.

Pinned-snapshot qualification passes 1,753 all-feature tests with none ignored,
1,715 minimal-feature tests with four opt-in cases covered by the full run, and
37 UI tests. Both warning-denied lint and documentation matrices, formatting,
fuzz-target compilation, and release WASM pass. Every dependency was archived
from its recorded commit; the concurrent Hyperreal formatter draft is excluded.
No new fuzz campaign, coverage run, or complete heap recording ran here.

Matched default-feature native text shrinks 1,744 bytes in the region and batch
artifacts and 1,632 bytes in the rational-Bezier artifact. The WASM demo grows
2,103 bytes. Rectangle/circle/capsule instruction controls change +0.05672%,
+0.01181%, and +0.00685%, respectively. These costs remain explicit. Paired
three-round medians are 21.31 -> 21.16 seconds for selected-fiber Booleans,
11.58 -> 11.41 for general contacts, 31.13 -> 30.67 for radial contacts,
17.18 -> 17.40 for chord replay, and 5.89 -> 5.86 for the region benchmark.
The chord cost and initial 3--6% increases in several short native lanes mean
this is not a uniform no-regression result. Seven additional native pairs put
the region process at 5.86 -> 5.87 seconds (+0.17%). Their largest lane costs
are immediate rational contacts (+2.68%) and retained algebraic source bounds
(+2.51%); none of the initial greater-than-3% increases repeats at that size.
All 82 invocations and 856 lane observations are recorded in
[`2026-09-06-certified-contact-replay.json`](benchmarks/checkpoints/2026-09-06-certified-contact-replay.json).
Memory evidence in this slice is whole-process peak RSS, not fresh allocation
or peak-live-heap accounting.

ExactCorelib mining/uplift remains closed. Full release readiness, uniform
performance, and remaining slow/pathological heap coverage stay open. Rational
overlap publication must separately preserve decisions consumed after its map
is created; its algebraic-only boundary-seeding assumption also remains under
audit. Other mapped angle queries and their retained caches require joint
policy review before extending this change beyond the uncached selected-fiber
maps.

## Authored-circle components and overlap correspondence (2026-09-06)

Source commit `5156f67` repairs four selected-fiber rational-circle regressions.
The squared incidence can vanish on the conjugate speed sheet without
describing the authored circle. The existing selected-field identity proof
now certifies the unsquared authored equation before component publication.
When only the conjugate factor vanishes identically, the nonzero authored
factor has exactly the zeros of its radical coefficient; that coefficient
returns to the same finite-contact authority. This retains a true tangent
contact for tangent conjugate circles and no contacts for disjoint ones,
instead of publishing false overlap arcs. No alternate solver is introduced.

Component boundaries now use the shared complete finite-fiber authority,
including centers that refine to `Exact`. Publication predicates run before
the one shared map captures the weakest policy actually consumed. Certified
`APPROXIMATE_512` construction therefore replays under `STRICT`, while actual
terminal consumption still forbids it. One orientation-aware endpoint pairing
serves location, forward mapping, and inversion. Point-evidence publication
also checks the requested policy before returning an object.

The authored-support proof and complete angular-root partitions establish
strict order directly on regular cells, removing repeated mapped-root ordering.
Duplicate seeding/status handling and three polynomial clones are removed.
Production grows 27 Rust lines and tests grow 361; no retained-object field,
public API, compatibility interface, alias, or shim is added. The four new
tests fail with the old production and pass with the repair. Their matrices
cover exact-refining and genuinely algebraic centers, both traversals, both
policies, consumed-terminal rejection, exact points/angles, and inverse maps.
Importantly, the first intermediate candidate passed every qualification gate
before the conjugate-circle probe exposed the remaining false-overlap defect.
Its artifacts are preserved separately, not reported as final evidence.

Final pinned-snapshot qualification passes 1,757 all-feature tests with none
ignored, 1,719 minimal-feature tests with four opt-in cases covered by the full
run, and 37 UI tests. Formatting, both strict lint and documentation matrices,
fuzz-target compilation, and release WASM pass. All six source repositories
were archived from recorded commits; concurrent Hyperreal changes are excluded.
No fresh fuzz campaign, coverage run, or lower-stack/Hypermesh qualification
is claimed by this checkpoint.

Complete raw Heaptrack streams of the unchanged folded-overlap libtest record
718,910 -> 719,508 allocations (+598), 52,260,475 -> 52,258,931 requested bytes
(-1,544), and 1,529,585 -> 1,528,513 peak live bytes (-1,072). End-live heap
remains 542,168 bytes. This is full-process accounting with identical test
catalogs and measured test bodies, not geometry-only counts or a leak claim.
Both compressed streams validate and final live-state accounting reconciles.
The direct overlap instruction control costs +0.10027%; rectangle, circle,
and capsule controls change -0.05722%, +0.04386%, and -0.06830%, respectively.
These are instruction counts, not timings from instrumented runs.

Matched default-feature native size changes are:

| Artifact | `.text` change (bytes) | File change (bytes) |
| --- | ---: | ---: |
| `bezier_region` | -1,568 | -7,912 |
| `rational_bezier` | +2,560 | +1,488 |
| `curve_region_boolean_batch` | -1,072 | -4,904 |

The release WASM demo shrinks 2,953 bytes, from 17,032,621 to 17,029,668.
The rational-Bezier text increase and extra heap allocation calls remain
explicit lower-priority costs of the correctness/completeness repair.

Three alternating CPU-7 pairs give selected-fiber Boolean medians of
20.86 -> 21.34 seconds (+2.30%), general contacts 11.46 -> 11.67 (+1.83%),
radial contacts 30.48 -> 31.06 (+1.90%), chord replay 17.11 -> 17.19 (+0.47%),
and region 5.90 -> 5.91 (+0.17%). The folded-overlap process is 0.04 seconds
on both sides at the timer's coarse resolution. These results do not satisfy
a uniform no-regression gate. Seven additional native pairs put region at
5.84 -> 5.88 seconds (+0.68%). Immediate union costs +2.43% and region
materialization +1.62%, versus their initial +4.02%/+3.35%. The largest
additional-pair lane cost is disjoint conic/cubic candidates at +4.20%;
immediate all-operations Booleans cost +2.70% and resolved-overlap region
materialization +2.56%. Those remaining costs are not dismissed as noise.

All 88 completed timing invocations and 856 lane measurements are recorded in
[`2026-09-06-authored-circle-components.json`](benchmarks/checkpoints/2026-09-06-authored-circle-components.json),
alongside complete heap/instruction records and source/artifact checksums.
An initial timing attempt was stopped after an external audit occupied the
SMT sibling threads; its two completed runs and one incomplete invocation
are preserved separately and excluded. The final matrix began after those
workers disappeared, with a compact midpoint process check confirming no
external build/test/profile worker. Desktop load and frequency scaling were
not controlled.

ExactCorelib mining/recorded uplift remains closed. Full Hypercurve release
readiness, uniform performance, remaining heap coverage, and integration with
the live lower-stack work remain open. Other mapped-circle query policies
must be audited together with their retained caches before extending this
repair. No push or publication is part of this checkpoint.

## Mapped-circle query policies and cache certainty (2026-09-06)

Source commit `42272fc` fixes requested-policy handling in ordinary rational
and analytic-parallel circle maps. Angular ordering, bracket refinement,
rational-value promotion, and retained-chord replay use the caller's context
instead of silently selecting the construction context. Brackets, represented
rational values, and represented diameter coordinates retain actual terminal
provenance. Permitted cache replay observes that consumption; STRICT and
forced-strict subpasses cannot reuse terminal-consumed values as certified.
Independent certification upgrades the scalar caches without downgrading
existing certified evidence. Bracket caches keep monotone refinement state
per policy and prefer certified evidence at equal refinement depth.

Five new regressions fail against original production and pass with the fix.
Forwarding parallel queries alone first exposed bracket laundering; checking
only raw context identity still failed the forced-strict assertion. The first
wide-entry candidate then failed the existing cache-size guard and transverse
chamfer round-trip test. Passing the rational caller policy restores that
ordering. Boxing only terminal-consumed rational values restores the original
96-byte cache entry, instead of growing every entry to 104 bytes. Evidence
remains 48 bytes and the bracket record remains 112 bytes on this host.
The diameter cache adds policy to its existing boxed payload, not a second
allocation. All intermediate sources and failures are preserved separately.

The unused rational-map test-only bracket interface and a single-use generic
cache-retention helper are deleted; tests call the shared parameter API.
Two map methods become private. No public API, compatibility alias, shim, or
alternate kernel is added. Rust source grows 343 lines: the production prefix
grows 49 (including deletion of the test-only forwarder outside the test
module), and test modules grow 294. These are source counts, not compiled-size
estimates. Final original-code, layout-only, and compact controls have identical
912-test catalogs and byte-identical final conversion-test modules.

All eleven final qualification gates pass: 1,762 all-feature tests across 46
suites with none ignored, 1,724 minimal-feature tests across 46 suites with
four opt-in tests covered by the full run, and 37 UI tests. Formatting, both
warning-denied lint/documentation matrices, fuzz-target compilation, and
release WASM pass. All six source repositories are archived from pinned
commits; concurrent Hyperreal work is excluded. This is not a fresh fuzz
campaign, coverage run, lower-stack suite, or Hypermesh requalification.

Complete raw Heaptrack streams for the existing mapped-inverse/cache-expiry
workload record 85,169 allocations on both sides. Requested bytes are
4,394,462 -> 4,394,455; peak live bytes 410,612 -> 410,605; end-live bytes
remain 218,792. A passing layout-only control isolates the terminal-value box:
55,310 -> 55,311 allocations, 2,839,772 -> 2,839,783 requested bytes, and
346,197 -> 346,208 peak live bytes, with end-live bytes unchanged at 171,512.
These are whole-libtest records with different executable-name lengths;
byte-level startup differences are not claimed as geometry savings or leak
proof. Both comparisons use matching catalogs and measured test bodies;
compressed streams validate and final live-state accounting reconciles.

The mapped instruction control costs +0.00596%. Rectangle, circle, and capsule
controls change +0.04671%, +0.04057%, and -0.02211%, respectively. Instrumented
durations are not elapsed-time performance comparisons. Matched default-feature
native sizes change as follows:

| Artifact | `.text` change (bytes) | File change (bytes) |
| --- | ---: | ---: |
| `bezier_region` | +2,512 | +5,032 |
| `rational_bezier` | +1,824 | +3,248 |
| `curve_region_boolean_batch` | +2,080 | +4,376 |

Release WASM grows 1,060 bytes, from 17,028,942 to 17,030,002. The extra
terminal-path allocation and binary growth are explicit lower-priority costs
of the exactness/completeness repair.

The first full timing matrix and seven-pair follow-up crossed a large machine-
state change affecting both unchanged binaries: region runs moved from about
6 seconds to 11–15 seconds and recovered. Both CPU and elapsed times rose;
the cause was not established. All 88 invocations and 856 lane records remain
under `variable-host-timing`, excluded from interpreted latency comparisons.
Their apparent radial gain and region cost are not presented as code effects.

Before one fresh retry, the recorded rule required every nontrivial whole-
process fixture's within-binary maximum/minimum ratio to stay at or below 1.5
in each matrix; a repeat violation would be reported as inconclusive without
another retry. The retry passes, with maximum ratio 1.125. Three alternating
CPU-7 pairs give selected medians 20.99 -> 20.70 seconds (-1.38%), radial
30.37 -> 29.95 (-1.38%), contacts 11.55 -> 11.30 (-2.16%), chord
16.92 -> 17.01 (+0.53%), and region 5.94 -> 5.82 (-2.02%). The mapped test
rounds to zero at centisecond resolution, so its timer gives no percentage.

Seven additional native pairs give region 6.05 -> 5.96 seconds (-1.49%) and
rational Bezier 0.33 -> 0.33. Remaining median lane costs include cached point
incidence +9.64%, algebraic polynomial-graph overlap +6.96%, signed-depth
queries +6.54%, immediate contacts +5.91%, cached basis resultants +4.16%,
and resolved-overlap materialization +3.61%. This is not a uniform no-regression
result, and those costs are not dismissed as noise. Host snapshots observed
the owned measurement worker and desktop processes; desktop activity,
frequency scaling, scheduling, and thermal conditions were not controlled.
Instantaneous CPU-frequency samples are not continuous stability evidence.

The final 88 invocations/856 lane records, the complete excluded attempt,
source hashes, heap/instruction records, and 542 independently verified
artifacts are recorded in
[`2026-09-06-mapped-circle-policy.json`](benchmarks/checkpoints/2026-09-06-mapped-circle-policy.json).
The checkpoint SHA256 is
`9968c654c8a72ae251a89d2543e7fe8adddc6b0168decdbc93b1cbf617184a21`.

ExactCorelib mining/recorded uplift remains closed; full Hypercurve release
readiness and uniform performance remain open. Pair, chord, overlap-pair, and
specialized mapped-circle query families still require a joint policy/cache
audit. The pair-map first/second ordering and bracket forwarders are a concrete
next deduplication target. Concurrent lower-stack work and the native lane
costs above remain separate follow-ups. No push or publication is performed.

## Unified mapped-circle angular query kernel (2026-09-06)

Source commit `6d8ab40` merges fresh and resumed angular bisection into one
optional-seed refinement loop. Simple mapped families use the existing common
parameter API; the analytic-parallel map retains its provenance-safe incremental
cache. Exact/complement, overlap, similarity, and chamfer transports keep their
specialized behavior. Pair, chord, overlap-pair, and selected-contact angular
predicates now honor the requested policy throughout their retained queries.

Forwarding policy alone exposed a second error: a terminal-resolved zero on a
partial overlap missed endpoint recognition and selected the antipodal inverse
image, reversing angular order. Requested-policy boundary recognition now selects
forward refinement. Retained chord tangent queries also validate the requested
evidence policy. This extends the preceding checkpoint without weakening STRICT
or forced-strict replay.

Twenty functions are removed: sixteen runtime functions and four test-only
overlap-bracket forwarders outside the conversion-test module. The production
prefix shrinks 278 lines, the test module grows 217, and the Rust file shrinks
61 lines overall. No retained-object field, public API, compatibility alias,
shim, or alternate kernel is added. These source counts are separate from
compiled-size measurements.

Four final regressions fail against unchanged original production; the seven
existing policy/cache/chamfer guards pass there. All eleven pass in the final
candidate. The shared helper checks both terminal-resolved endpoints, repeated
STRICT replay, and forced-strict subpasses. Original, matched-original, and
candidate catalogs contain the same 916 tests. The final regression helper,
six angle-query test bodies, and seven measured workload bodies match the
control byte for byte; the entire conversion-test module does not, because
other tests migrate from deleted private APIs to the common parameter API.

All eleven final qualification gates pass: 1,766 all-feature tests across
46 suites with none ignored; 1,728 minimal-feature tests across 46 suites with
four opt-in cases covered by the full run; and 37 UI tests. Formatting, both
warning-denied lint/documentation matrices, all fuzz-target compilation, and
release WASM pass. An earlier epoch passed its tests but both lint matrices
rejected four redundant ignored-field patterns. Those patterns were removed
and every final gate rerun. The first fuzz compile encountered a read-only
ccache in the sandbox; its approved escalated retry succeeded. Earlier sources,
failures, qualification logs, and superseded profiles remain separately
preserved under `pre-lint-cleanup`, not used as final-source evidence.

Six repositories are archived at fixed commits, without live dependency
symlinks. Both revisions build in the same archived Hypercurve path. Unit
controls use all features; native benches use the empty default feature set;
UI/WASM uses UI defaults. Concurrent Hyperreal drafts are excluded and untouched.
This is not a fresh fuzz campaign, coverage run, lower-stack suite, or Hypermesh
requalification.

Complete, validated Heaptrack streams use equal-length executable names and
reconcile final live allocation state. The mapped inverse/cache-expiry workload
has identical allocation totals, requested bytes, peak, and end-live state.
The retained lens and nested-chord reoffset workloads have small recorded
allocation costs:

| Whole-libtest workload | Allocations, before -> after | Requested bytes, before -> after | Peak live bytes, both | End-live bytes, both |
| --- | ---: | ---: | ---: | ---: |
| Mapped inverse/cache expiry | 85,169 -> 85,169 | 4,395,055 -> 4,395,055 | 410,597 | 218,792 |
| Pair-mapped lens reoffset | 524,719 -> 524,720 | 37,946,714 -> 37,947,346 | 374,232 | 139,096 |
| Nested-chord cap reoffset | 1,559,426 -> 1,559,434 | 119,858,142 -> 119,863,582 | 1,723,164 | 916,224 |

These are single whole-libtest traces, not geometry-only accounting, RSS
attribution, or ecosystem leak proof. The final equal-length-name controls
supersede the earlier profile epoch; its small startup-byte differences are
not claimed as geometry savings.

Instruction counts change +0.01240%/-0.01277%/-0.04989% for rectangle/circle/
capsule controls, and +0.00581%/+0.01593%/+0.02199% for mapped/lens/chord
controls. Every trace's summary and total agree. Instrumented durations are
not latency measurements, and these results do not establish a broad speedup.

| Artifact | `.text` change (bytes) | File change (bytes) |
| --- | ---: | ---: |
| `bezier_region` | -16,832 | -21,496 |
| `rational_bezier` | -16,752 | -24,208 |
| `curve_region_boolean_batch` | -16,832 | -21,504 |

Matched-path release WASM shrinks 34,250 bytes, from 17,029,294 to 16,995,044.
Prior-checkpoint WASM builds used a different archive path and are not the
baseline for this comparison.

One prespecified timing matrix ran from 2026-09-06 23:50:56 UTC to
2026-09-07 00:03:04 UTC, after owned build/profile workers finished. Three
alternating CPU-7 pairs cover five unit workloads, two native matrices, and
three Boolean batches; seven additional pairs cover both native matrices.
All 88 invocations pass and all 856 lane measurements are retained, with
no retry or favorable subrange selection. Every nontrivial whole-process
fixture stays within the prespecified within-binary max/min guard of 1.5;
the maximum observed ratio is 1.125. Passing that guard does not establish
continuous host stability.

Three-pair medians give selected 20.97 -> 21.17 seconds (+0.95%), radial
30.32 -> 30.44 (+0.40%), contacts 11.40 -> 11.67 (+2.37%), chord
17.26 -> 17.48 (+1.27%), and region 5.86 -> 5.88 (+0.34%). Rectangle,
circle, and capsule whole-process medians cost +1.89%, +1.00%, and +1.94%.
Rational Bezier is 0.32 -> 0.32 seconds. The mapped test rounds to zero at
centisecond resolution and has no meaningful percentage.

Seven additional native pairs give region 5.89 -> 5.90 seconds (+0.17%) and
rational Bezier 0.33 -> 0.32 (-3.03%, only one process-timer tick). Median
lane costs include resolved-overlap region materialization +3.46%, pi-conic/
cubic contacts +3.11%, immediate contacts +2.84%, immediate topology +2.38%,
and retained algebraic endpoint envelopes +2.18%. Other lanes are faster;
the complete report retains both directions. The algebraic-derivative lane,
for example, changes +11.77% in the first three pairs and -8.55% in the seven
additional pairs. Neither matrix is selected away. These measurements are
not a uniform no-regression result, and recorded costs are not dismissed as
noise. Host snapshots are point observations; desktop activity, scheduling,
frequency scaling, and thermal state were not controlled.

The source hashes, final regressions, complete timing/allocation/instruction
results, earlier epoch, and 440 independently verified artifacts are recorded in
[`2026-09-06-angular-query-kernel.json`](benchmarks/checkpoints/2026-09-06-angular-query-kernel.json).
The checkpoint SHA256 is
`a2643f4719acee2d5f94fb6e1a13bcb6369a2a1c0219e682de9e86445ef42454`.
Raw evidence remains in `target/angular-kernel.STP6dx`. Only this run's finished
scratch-check build cache was removed with approval (1.4 GiB); sources, logs,
frozen binaries, and previous proof artifacts remain intact. Rebuilding
regenerates the deleted cache.

ExactCorelib mining/recorded uplift remains closed. Full Hypercurve release
readiness, uniform performance, broader allocation coverage, and live
lower-stack integration remain open. Next audits include non-angular retained
point/coordinate policy paths and the native costs above. Rational equality
delegation to its existing exact ordering and the one-item coarse-sign loop
are separate deduplication candidates, not new filter/cache interfaces.
No push, publication, or external-worker termination is performed.

## Retained chord affine-query kernel (2026-09-07)

Source commit `884605e1ac5da51eb078daf952d66f3813db75c3` unifies six
private retained circle/chord query paths under one affine predicate,
`a.P + b.C + offset`. Derived queries pull coefficients through
`C+r(P-C)+sJ(P-C)+T` before entering the existing retained field.
Four unused arithmetic/query helpers are also removed. The change removes
1,046 production lines, adds 393 test lines, and reduces Rust source by
653 lines overall. No public API, compatibility shim, cache, object field,
or retained representation is added.

The requested policy now controls each decision after construction-provenance
validation. Recursive unrotated linear queries and previously unsupported
rotated carrier queries complete in the same authority. Same-source equality
also recognizes distinct rotated transforms denoting the same point.
Recursive projective denominators remain positive; signed dense quotients
use the sign of `N*D`, not merely `N`.

All eight final focused checks pass; six fail on unchanged original production.
Separate initial controls preserve the two original requested-policy failures
before the stronger oracle assertions. Final baseline/candidate catalogs each
contain 920 tests, with byte-identical conversion-test modules. Closed-form
coordinates, exact transform cancellation, a retained exact-line oracle,
policy/forced-strict replay, and independent certified interval brackets cover
all seven actual carrier families: axis, oblique, represented oblique,
retained offset, recursive quadratic line, selected radial, and dense
chord-normal projective. Explicit fallback constructors prevent newer preferred
dispatch from silently bypassing the intended coverage.

All eleven qualification gates pass: 1,770 all-feature executions across
46 suites with none ignored, 1,732 minimal-feature executions across 46 suites
(the four opt-in cases are covered by the full run), and 37 UI tests.
Both warning-denied lint/documentation matrices, formatting, fuzz-target
compilation, and release WASM pass. Seven repositories are archived at pinned
commits without live dependency symlinks. Concurrent Hyperreal drafts are
excluded and untouched. This is not a new fuzz campaign, coverage run,
browser qualification, lower-stack suite, or Hypermesh requalification.

Only workloads completing in both versions are allocation/instruction controls;
an unsupported early exit is not equivalent work. Equal-length executable
names and complete Heaptrack format-3 streams give:

| Whole-libtest workload | Allocations, before -> after | Requested bytes, before -> after | Peak live bytes, both | End-live bytes, before -> after |
| --- | ---: | ---: | ---: | ---: |
| Independent-field oblique contacts | 1,337,343 -> 1,337,343 | 146,088,780 -> 146,088,780 | 644,405 | 231,888 -> 231,888 |
| Represented rank-independent contacts | 108,348,219 -> 108,348,050 | 13,862,847,407 -> 13,862,833,671 | 4,490,156 | 939,536 -> 938,640 |

End-live allocation counts reconcile (3,114 in both oblique runs;
12,907 -> 12,899 represented), with two untracked frees in every stream.
These are single whole-test profiles, not geometry-only attribution or leak
proof. Callgrind summaries equal totals: 856,839,817 -> 856,851,758
(+0.00139%) and 78,063,902,507 -> 78,113,865,429 (+0.06400%).
Instrumented durations are not latency measurements.

Native `.text` shrinks 32,656/32,656/32,752 bytes for region/rational/batch
benchmarks; their files shrink 42,440/43,384/42,704 bytes. Matched-path release
WASM shrinks 21,218 bytes, from 16,995,497 to 16,974,279.

One prespecified CPU-7 matrix ran from 2026-09-07 03:51:47 to 04:03:56 UTC
after owned builds and profiles finished: three alternating pairs over five
geometry guards, two native matrices, and three Boolean batches, then seven
additional native pairs. All 88 invocations pass; all 856 lane records remain.
Every nontrivial within-binary whole-process max/min guard passes its 1.5
limit (maximum 1.09678). There is no retry or favorable subrange selection.
Host scheduling, desktop activity, frequency scaling, and thermal state
remain uncontrolled; passing the guard does not establish host stability.

Three-pair medians change selected 21.21 -> 20.74 s (-2.22%), radial
31.18 -> 30.30 (-2.82%), chord 17.36 -> 17.49 (+0.75%), contacts
11.57 -> 11.62 (+0.43%), and region 5.95 -> 5.91 (-0.67%).
Rectangle/circle/capsule medians change +0.96%/+0.36%/-1.32%.
Rational Bezier remains 0.32 s; mapped rounds to zero and is correctness-only.
Seven further pairs give region 5.88 -> 5.98 s (+1.70%), with rational
Bezier still 0.32 s. Persistent lane costs include cached point incidence
(+9.28% in three pairs, +7.88% in seven), retained source envelopes
(+5.00%/+7.28%), and exact endpoint envelopes (+3.28%/+5.76%).
Other lanes improve; both complete matrices are retained. The higher-priority
policy/completeness repairs are kept despite these recorded costs, not claimed
as a uniform speedup or no-regression result.

The full report is
[2026-09-07-retained-chord-affine-kernel.json](benchmarks/checkpoints/2026-09-07-retained-chord-affine-kernel.json),
SHA256 `43f102fe692b4d71a1af3fd1ac535753dd6ccf6814d5745a932964b5694e60f7`.
Raw evidence remains in `target/chord-query-kernel.bgTImi`; all 1,639 final
manifest entries independently verify. Manifest SHA256:
`bb2d70f7596da4e5f0c5eec7cf709cc3dcb6c3259d7df6c929f3c3fcc9051dcb`.
Earlier failing oracle fixtures and the preliminary report seal are preserved.
The /tmp quota required approved host execution with workspace-local temporary
files. Only the previous rational-equality experiment's completed Cargo cache
was cleaned with approval (14,665 files, 5.2 GiB); all earlier proof remains,
and rebuilding regenerates that cache.

ExactCorelib mining/recorded uplift remains closed. Full Hypercurve readiness,
uniform performance, broader allocation coverage, and finalized lower-stack
integration remain open. The first expanded oracle preserved a separate
recursive transformed-bounds limitation at refinement 64; `FOLLOWUPS.md`
in the evidence root identifies both failed fixtures. Diagnose that gap,
investigate the native costs above, and continue single-authority/policy audits.
The one-item coarse-sign loop is a separate simplification: undecided coarse
comparisons must still fall through to exact-fiber specialization.
No push, publication, or external-worker termination is performed.

## Recursive transformed bounds (2026-09-07)

Source commit `da72dfe5ac9b79881434c0e5e5d5d7446ac5e3a3` closes the two
recursive transformed-bounds failures preserved by the affine-query checkpoint.
A contact may extend its center's field by a discriminant root. The old helper
multiplied their values before lifting the center; multiplication correctly
rejects different fields even for constant denominators. Bounds now reuse the
existing projective `rotated_radial_image` authority, which performs that exact
ancestor-field lift. The duplicate bounds arithmetic is deleted.

The change removes 30 production lines and adds 42 test lines (12 more Rust
lines overall). No public API, compatibility interface, cache, object field,
or retained representation is added. Positive projective denominators,
certified interval evaluation, and requested-policy validation are preserved.

Both original recursive controls fail with `Uncertain(Unsupported)`; all eight
candidate controls pass. Their conversion-test modules and 920-test catalogs
match byte for byte. Six signed/radial/rotated transforms now exercise the
independent affine-bounds oracle across all seven retained carrier families.
Translated recursive contacts on exact `y=-1` must enclose `y=1` at refinement
steps 0, 2, 16, and 64 under both construction policies. Field diagnostics
confirm that direct multiplication fails while the exact lifted product works.

All eleven gates pass: 1,770 full-feature executions across 46 suites with
none ignored, 1,732 minimal-feature executions across 46 suites (four opt-in
cases covered by full), and 37 UI tests. Both warning-denied lint/docs matrices,
formatting, fuzz-target compilation, and release WASM pass. Seven repositories
are pinned in source archives without live dependency symlinks. Concurrent
Hyperreal drafts are untouched and excluded. This is not a fresh fuzz campaign,
coverage/browser qualification, lower-stack suite, or Hypermesh requalification.

The same-field recursive tangent control completes identical work in both
versions. Whole-libtest allocations change 755,084 -> 755,228 and requested
bytes 42,656,437 -> 42,665,013. Peak live bytes remain 659,994; end-live bytes
remain 313,224 with 4,313 allocations. Whole-test instructions change
455,963,380 -> 455,978,519 (+0.00332%).

The newly complete recursive fixture is profiled candidate-only: 5,063,698
allocations, 250,035,299 requested bytes, 1,277,658 peak-live bytes, and
294,112 end-live bytes in 4,060 allocations; 2,943,985,967 instructions.
An original unsupported early exit is not equivalent work. Every Heaptrack
format-3 stream reconciles, with two untracked frees, and compressed-stream
integrity checks pass. Callgrind summaries equal totals. These are single
whole-libtest profiles, not geometry-only attribution or leak proof;
instrumented durations are not latency measurements.

| Artifact | Native `.text` change (bytes) | File change (bytes) |
| --- | ---: | ---: |
| `bezier_region` | -1,760 | -2,232 |
| `rational_bezier` | -1,760 | -2,184 |
| `curve_region_boolean_batch` | -1,760 | -2,208 |

Matched-path release WASM shrinks 1,329 bytes, from 16,973,976 to 16,972,647.

Three prespecified alternating CPU-7 pairs ran from 2026-09-07 05:19:31 to
05:30:02 UTC after owned builds/profiles finished. All 60 invocations pass;
all 282 lane records remain, without retries or favorable subrange selection.
Every nontrivial within-binary whole-process max/min guard passes its 1.5
limit (maximum 1.16723). Scheduling, desktop activity, frequency scaling, and
thermal state remain uncontrolled; this guard does not prove host stability.

The unchanged recursive-chord workload improves 17.37 -> 12.27 s (-29.36%).
Radial changes 31.87 -> 30.88 s (-3.11%), contacts 11.66 -> 11.48 s (-1.54%),
selected 21.18 -> 21.27 s (+0.42%), and region 5.86 -> 5.91 s (+0.85%).
Rectangle/circle/capsule medians improve 1.85%/1.14%/0.44%; rational Bezier
remains 0.32 s. Mapped rounds to zero and is correctness-only. Recorded lane
costs include algebraic line-image overlap +7.90%, cubic exact area moments
+2.94%, and rational exact derivatives +2.79%. These costs remain in the report;
the higher-priority completeness fix is not a uniform speedup claim.

The stronger selected-radial oracle now takes 61.45/61.68 s in the original/
candidate controls, compared with 26.71 s for the previous three-transform
test. This adds complete work, not a matched historical performance comparison.
A separate sampled run passes with 6,538 samples and none lost. Its flat
profile is dominated by big-integer division/shifting and rational GCD; it
does not attribute the cost to a specific caller. Preserve the assertions
and investigate that cost, as detailed in the evidence root's `FOLLOWUPS.md`.

The full report is
[2026-09-07-recursive-transformed-bounds.json](benchmarks/checkpoints/2026-09-07-recursive-transformed-bounds.json),
SHA256 `bbcd76c3d422e80f93f3ffd960f6994a9f646e4548b9ea6ab6cdb5a139484cab`.
Raw evidence remains in `target/recursive-bounds.tCa7hH`. All 1,530 sealed
artifacts independently verify; manifest SHA256:
`e31bb5c41d0e540f04fb0558ed99c8166607b041354bc25d2465e99354189543`.
The /tmp quota required approved host execution with workspace-local temporary
files. Only the previous chord-query experiment's completed Cargo cache was
cleaned (10,968 files, 3.8 GiB), after all 1,639 prior proof entries verified.
All sources, logs, frozen binaries, and proof remain; rebuilding regenerates
the deleted cache.

ExactCorelib mining/recorded uplift remains closed. The preserved recursive
transformed-bounds failures are resolved. Full Hypercurve readiness, the
selected-radial cost, uniform performance, broader allocation coverage, and
finalized lower-stack integration remain open. No push or publication is
performed.


## Selected-radial affine signs (2026-09-08)

Source commit: `74ceac36216c59da100002824a9fa2d7ae6a2eba`.

The unchanged four-field, six-transform oracle spent 59.70 seconds in its
affine-sign calls, versus 0.030 seconds in all transformed-bounds calls in one
63.61-second instrumented diagnostic. Reuse the existing recursive point/center
frame and its reduced-field affine predicate instead of expanding a separate
quadrivariate nested-radical norm for every selected-radial query. The diagnostic
candidate completes in 3.28 seconds. These stage runs identify the work; the
paired measurements below, not their instrumented duration, gate latency.

For positive projective denominators, the shared numerator is
`(a.Np + offset*Dp)*Dc + (b.Nc)*Dp`. The existing kernel preserves retained
selected roots, field identity, positive denominators and branch validation;
the requested policy still controls the sign. The zero-center-coefficient case
omits the second denominator product. No API, compatibility shim, production
function, object field, cache, or representation is added. Production Rust
shrinks 13 lines; stronger tests add 18, for a net five source lines.

Nine matched original and candidate regression invocations pass. Test modules
and 920-test catalogs are byte-identical. Six signed/radial/rotated interval
brackets remain across seven retained carrier families. The exact four-field
tangent fixture additionally checks its retained map and opaque-zero coordinate
queries under STRICT, APPROXIMATE_512 and forced-strict replay, repeated in both
chord orientations. All assertions are retained.

### Matched timings

All 72 invocations and
282 native lane records pass:
three alternating CPU-7 pairs, Tue Sep  8 07:04:40 UTC 2026 through
Tue Sep  8 07:18:11 UTC 2026. Six geometry workloads are unchanged from main;
the strengthened tangent workload is identical in both revisions. Two native
matrices and three 1,000-iteration Boolean batch fixtures complete the matrix.
The tangent fixture was added before any timing began because its allocation
profile showed a cost. Every timing sample is retained without retries or
favorable subrange selection.

| Workload | Original median, s | Candidate median, s | Change |
| --- | ---: | ---: | ---: |
| affine | 63.65 | 3.14 | -95.07% |
| bezier_region | 5.90 | 6.01 | +1.86% |
| capsules | 4.61 | 4.58 | -0.65% |
| chord | 11.85 | 11.89 | +0.34% |
| circles | 13.95 | 13.61 | -2.44% |
| contacts | 11.45 | 11.86 | +3.58% |
| mapped | 0.00 | 0.00 | correctness only |
| radial | 30.87 | 30.57 | -0.97% |
| rational_bezier | 0.33 | 0.32 | -3.03% |
| rectangles | 1.05 | 1.05 | +0.00% |
| selected | 21.28 | 21.14 | -0.66% |
| tangent | 0.33 | 0.57 | +72.73% |

Maximum nonzero within-binary whole-process max/min is
1.04167 against the prespecified 1.5 guard
(all pass).
This is not proof of host stability: scheduling, desktop activity, frequency
scaling and thermal state remain uncontrolled. Native lane costs include
bezier_region/curve_region_empty +17.85%; bezier_region/curve_region_cached_algebraic_classification +10.29%; rational_bezier/rational_bezier_algebraic_derivatives_1_through_3 +8.70%.
The complete lane-level measurements remain in the report. Do not infer a
uniform speedup or geometry-only attribution from whole-process measurements.

### Memory, instructions and size

Complete matched whole-libtest Heaptrack format-3 streams reconcile, with
compression-integrity checks and two untracked frees in each stream. Equal-length
control/candidate binary names are used. Requested allocation traffic is not
simultaneously live memory; final live counts are not leak proof.

| Fixture | Allocation count, original -> candidate | Requested bytes | Peak live bytes | End-live bytes |
| --- | ---: | ---: | ---: | ---: |
| affine | 659,320,334 -> 24,056,600 | 355,193,588,807 -> 1,492,541,782 | 23,976,557 -> 23,687,765 | 1,092,400 -> 765,088 |
| tangent | 6,481,310 -> 9,814,408 | 275,096,337 -> 414,536,025 | 1,102,401 -> 1,182,001 | 434,552 -> 486,840 |

The large affine improvement has a real tangent cost: its allocation count
rises 51.43%, traffic rises 50.69%, and peak live bytes rise 7.22%.
Tangent whole-libtest instruction count moves
3,802,190,638 -> 5,836,296,723
(+53.50%); each Callgrind summary equals its total.
No instruction-count claim is made for the long affine fixture. Instrumented
durations are not latency evidence.

Each matched native artifact's `.text` shrinks 1,888 bytes; the
region/rational/batch files shrink 2,184/2,168/2,200 bytes respectively.
Matched-path WASM shrinks 1,759 bytes.
The substantial affine-work reduction and smaller shared implementation are
retained with the tangent tradeoff explicitly open for further optimization
within the shared kernel.

### Qualification and remaining work

All eleven gates pass: full 1,770 test executions/46
suites, 0 ignored; minimal 1,732/46,
4 opt-in cases covered by full; 37 UI tests. Both
warning-denied lint/docs matrices, formatting, fuzz-target compilation and UI
release WASM pass. Seven committed source archives are pinned with no live
dependency symlinks. No new fuzz campaign, coverage/browser run, lower-stack
suite, or Hypermesh requalification is claimed. Concurrent Hyperreal drafts
remain untouched and excluded.

A separate opaque-shifted tangent construction probe fails identically in the
original and affine candidate before affine queries: a selected-circle fallback
enters a rational-frame-only operation. An isolated rational-frame guard removes
that topology error but the construction remains Unsupported. Stage diagnostics
show the selected system builds and its contact discriminant is
Uncertain(RealSign). Preserve these failed complete-tangent assertions for a
later construction/completeness repair. Neither that experimental guard nor a
relaxed discriminant proof is included in this source commit.

Report:
[2026-09-08-selected-radial-affine-kernel.json](benchmarks/checkpoints/2026-09-08-selected-radial-affine-kernel.json).
Raw evidence: `target/selected-radial.TKAekH`, with all
1,654 manifest entries independently verified.
Manifest SHA256: `8eb149c403df233abe0ce797c93083b97da99bba9a148eb31fcec36807ec42db`.
The /tmp quota required approved host execution with workspace-local TMPDIR and
apply_patch. A formatting-only test correction preceded both final builds;
the preformat sources and failed check remain preserved.

ExactCorelib mining/recorded uplift stays closed. This selected-radial affine
hotspot is resolved for the qualified fixture. Opaque-tangent construction,
uniform performance, broader allocation coverage, finalized lower-stack
integration and full Hypercurve release readiness remain open. No push or
publication is performed.

## 2026-09-12: direct borrowing for curves and paths

Removed `CurveView2`, `CurvePathView2`, and their `as_view` constructors.
Borrow `&Curve2` or `&CurvePath2` directly and iterate with
`path.curves().iter()`. Earlier entries naming those types describe the APIs
used for their historical measurements; the measurements remain unchanged.

The curve view only forwarded borrowed operations. Its path counterpart
duplicated reversal and similarity while discarding the source path's retained
connectivity certificate. Direct borrowing uses the existing shared carrier,
caches, and certificate-preserving path operations. All controlled callers
were updated; no compatibility aliases remain.

Validation: 107 release tests pass across `hypercurve_curve`,
`hypercurve_nurbs`, `hypercurve_polynomial_spline`, and
`hypercurve_derivative_completeness`, with `dispatch-trace` enabled. This is
API and correctness qualification; no new throughput benchmark is claimed.

## 2026-09-28: exact composition replay

Three serial matched pairs, with alternating execution order, measured the
following complete release-test workloads. Every run passed its exact geometry
and retained-evidence assertions.

| Workload | Baseline median | Updated median | Change |
| --- | ---: | ---: | ---: |
| Joined continuous-fillet selection and replay | 3.018 s | 0.314 s | -89.59% |
| Degree-six reparameterized offset overlap | 47.878 s | 45.834 s | -4.27% |

The joined-path test makes 68 public fillet requests across both traversal
directions and policies. It requires an additional exact constraint for a
continuous family, rejects incompatible constraints, checks selected centers,
contacts, radius and circle orientation, and repeats successful selections under
the strict policy. Its constructor helpers and successful operation/assertion
sequence match the earlier baseline; only failure diagnostics changed. The
previously recorded 3.017-to-5.471-second regression no longer appears in this
workload. This comparison spans several intervening implementation changes and
does not isolate their individual contributions.

The offset comparison changes only Hypersolve's common rational ordinate
content normalization before interpolation, subsequently committed as
`106130aa5c45672fe170386635ad7e94741097d7`. Both binaries run the unchanged
degree-six regression: two isolated crossings, one closed overlap, and exact
reuse of its retained correspondences through public overlap clipping. All
three updated times lie below all three baseline times.

These are subprocess wall times for whole tests, including startup and
process-wait polling. They are not per-fillet latencies or a claim about all
curve operations. The joined-path binary precedes the later mechanically
verified overlap-orientation rename. No new allocation, retained-memory or
binary-size measurements are claimed.

Samples, exact test names, source snapshot identifiers and executable hashes:
[2026-09-28-exact-composition-replay.json](benchmarks/checkpoints/2026-09-28-exact-composition-replay.json).

## 2026-09-28: regularized region point queries

`CurveRegion2::classify_point` and `classify_points` accept retained exact
`CurvePoint2` values, including generated points without stored Cartesian
coordinates. The separate public signed-depth query has been removed: published
regions represent regularized filled sets, and point membership is the public
query. Internal contour winding and signed contributions remain part of exact
classification and arrangement construction.

The immediate native benchmark now calls `classify_point`, with its input point
constructed before timing, and reports
`curve_region_immediate_native_classification`. Earlier signed-depth timings
above describe the removed API and are retained as historical measurements;
this change claims no new timing comparison.

## 2026-10-05: exact-only principal API

Every public curve, path, region, carrier, parameter, contour, string,
segment, point and split operation now takes no predicate policy and returns
`ExactCurveResult<T>`. An undecided predicate is an
`ExactCurveError::Blocked` that names its operation and, for single-support
decisions, its curve family. `CurveContext` and `CurveOutcome` are
crate-private; the descriptions of them above are historical.

Approximate evaluation is explicitly qualified:

- `hypercurve::provisional(|| ...)` evaluates principal operations under
  `APPROXIMATE_512`.
- `hypercurve::evaluate_under(policy, || ...)` selects by a Hyperlimit
  `PredicatePolicy` for callers whose policy is configuration.

Both return `Provisional<T>`, whose `certified()` yields the value only when no
terminal was consumed. Principal operations inside
`CurvePreviewOptions::evaluate` use the adapter's edge-preview context.

This change makes no performance claim. The policy-taking bodies are the
crate-private `*_with_policy` forms that the principal methods call.

## Optimization boundary

The retained x sweep addresses broad-phase pair scheduling only. A full
Bentley--Ottmann status ordered by exact curve y-at-x, or the Martinez/Vatti
overlay ownership machinery, remains architecture-inapplicable to the current
mixed line/arc pair API unless it can preserve degeneracy evidence, overlaps,
and authored provenance. The new sparse and dense sentinels are the crossover
evidence for the portion that can be adopted independently.

## Retained circular endpoint projection (2026-10-09)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hypercurve-retained-circular-area/manifest.json) adds exact signed-area and native-contour
views for retained circular fragments with representable endpoints. The source
curve, selected polynomial, isolator and traversal direction remain authoritative.
The original complete CPArti board's A5/A6 overlap now has an exact integral.
Independent cap, semicircle and major-arc identities cover reversal and degree-five
elevation. Exterior traversal without a certificate remains unsupported.

**Rejected:** making every optional root projection reconstruct quadratic surds
broke independent chord/offset field operations. The failed suite and exact
source archive are retained. The accepted bridge is local to native line/arc
endpoints and never fills the general scalar-witness cache. A dedicated regression
requests the projection before an independent-field chord query. The existing
native contour/area caches retain completed views. A complete curve run then
exposed one similarity-transform regression: rebuilding from the new native view
discarded retained chord fields and changed later round-offset carriers. Similarity
transforms now preserve retained algebraic carriers directly. The existing test
covers cold and warmed native views under both policies without weakening its
family or point-classification assertions; the rejected run is archived.

The curve library suite passes 2436 tests, with
33 existing ignored cases, strict all-feature/all-target
Clippy and docs. The demo has 35 passing tests and two
existing restricted-fragment editability failures, reproduced with identical
diagnostics on the isolated committed baseline. Strict demo Clippy and the
release WASM build pass. The two demo tests remain failed pre-push checks.
Downstream validation passes 1561 DRC tests and 14 selected
consumer tests. Six snapshots and the complete full-board report replays change
only their documented implementation-version fields (18 to 19).

Five sequential CPU-0-pinned capability trials use the unchanged full-board pair:

| Query | Median, µs |
| --- | ---: |
| `original-cparti-intersection-area` | 5295.577 |
| `original-cparti-warm-area` | 1325.539 |
| `original-cparti-intersection-native-view` | 4214.140 |
| `original-cparti-warm-native-view` | 0.011 |

All 231 previous operation rows, inputs, iteration counts and exact witnesses
remain unchanged (26801 bytes, SHA-256
`5fa8936b39564a0ac9158917935e4d43a8e36a5c1359cd1ff36474fc5ac27c4b`). The full fixture takes 59.753837
seconds against its unchanged 120-second gate, with 917,176
KiB peak RSS. The new capability executable is 23,323,736 bytes;
process RSS spans 296,504–297,152 KiB and includes
board parsing outside the timers. These are capability costs, with no matched
speedup, allocation-count, or library-size reduction claim.

General retained integration and higher moments, complete composition coverage,
all ignored workloads, and total resource bounds remain open.

## Full capsule area expression diagnosis

The [forty-capsule diagnostic](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-26.json)
keeps the complete translated fixture from the pending native-stroke prototype.
Every individual area proves equal to its independent analytic formula, but
the aggregate equality remains Unknown. Separating chord and sector terms is
insufficient; compacting each algebraic contribution with the existing exact
quadratic certificate makes both sequential and balanced totals prove equal to
`28√5 + 26√13 + 26√34 + 40π`. The recovered contour contains four quarter-circle
arcs; an initial probe's mistaken semicircle assumption and failure are retained.

This is read-only correctness diagnosis with unchanged production source and
proof budgets. It admits no optimization or new area implementation and does
not resolve the native prototype's board runtime failure. The next candidate is
bounded scalar normal-form reconstruction before loop-area accumulation.

The [loop-integration candidate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-28.json)
now makes the original forty-capsule aggregate exactly decidable. Ten focused
tests pass, including independent analytic contours, reversal, region rebuilding
and forty holes. Both new public regressions fail with Unknown against admitted
production libraries. This establishes a scoped completeness improvement;
isolated validation, board/report replay and resource costs remain admission
requirements. The candidate was held for the validation and measurements below.

The [repaired isolated candidate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-31.json)
preserves certified scalar signs and passes the complete 2,420-test curve run,
with 28 existing ignored cases, strict Clippy and docs. Its unchanged full-board
gate passes in 57.33 seconds of process CPU (57.62 seconds wall time); worker CPU
is not printed. Counts remain 12 and 201. This validates the three loop-area
consumers over admitted production source, without other native-stroke changes.
The subsequent admission record below completes the report comparisons and
matched cost measurements. This validation alone did not admit a speedup.

## Exact loop-area reconstruction admission, 2026-10-09

The three loop-area return sites now compact supported rational/radical π-Laurent
expressions through the shared scalar recognizer. This keeps all forty translated
capsules exactly composable as `28√5 + 26√13 + 26√34 + 40π`, including reversed
contours, rebuilt regions and material-minus-hole area. The independent forty-loop
regressions fail with Unknown on the prior production libraries. Unsupported
forms retain their original exact value and all existing proof limits remain
unchanged. Already certified scalar signs survive reconstruction.

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-33.json)
includes the complete scalar/curve/DRC validation, 231 unchanged historical
capability witnesses, and byte-identical complete twelve-check reports for both
full boards in two fresh processes per version. An independent Git-object audit
checks 988 Rust/Cargo inputs across all eleven workspace packages in the DRC build
graph. Only the seven intended API, consumer, regression and inventory files
differ; the unrelated native-stroke prototypes are excluded.

Five alternating fresh CPU-0-pinned processes per version measure 128 operations
per timing row. Separate allocation processes measure 64 operations per row with
held results. The table shows time per operation; allocation calls and retained
bytes are totals for all 64 held results, including their result vector.

| Operation | Median µs, before → after | Allocation calls, before → after | Retained bytes, before → after |
| --- | ---: | ---: | ---: |
| π-translated √5 capsule, first contour area | 28.572 → 50.602 | 31,809 → 52,358 | 192,000 → 27,096 |
| π-translated √5 capsule, first region area | 307.973 → 204.131 | 298,497 → 176,961 | 1,996,288 → 26,624 |
| √13 capsule at 1e400, first contour area | 28.633 → 62.418 | 42,190 → 87,391 | 194,152 → 40,360 |
| √13 capsule at 1e400, first region area | 489.717 → 288.168 | 446,209 → 312,449 | 3,917,312 → 26,624 |
| π-translated circle, repeated region area | 208.408 → 239.945 | 324,545 → 327,553 | 351,744 → 7,680 |
| π-translated rectangle, first region area | 10.409 → 10.801 | 15,489 → 16,129 | 8,192 → 10,752 |

The first-query overhead is accepted for representational completeness. These
samples do not establish a uniform speedup: timing varies even in unchanged
construction controls. All 54 rows and nine analytic witnesses are retained;
allocation results repeat exactly across five runs. Accounting excludes allocator
metadata and native C heaps. Timing/allocation ELFs grow 4,640/4,592 bytes.
The original full-board gate passes at 57.33 process CPU seconds; worker CPU is
not printed. General retained integration, higher moments, the 28 ignored curve
cases, total resource bounds and the separate native-stroke runtime gate remain
open. This is not the complete workspace or pre-push validation matrix.

The [combined native-prototype replay](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-34.json)
passes 42 focused scalar/curve/DRC invocations but still fails the unchanged
120-worker-CPU-second full-board gate at 207.576 seconds. Counts remain 12/197;
process CPU is 207.91 seconds and peak RSS is 1,625,476 KiB. Layer sanity costs
93.862/20.448 seconds and copper-neck checks 68.670/13.025 seconds on the two
boards. The exact-area repair therefore does not admit the wider native-stroke
prototype. This single replay is not a matched speedup result.

The [initial bounding-box pair trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-38.json)
uses one certified comparison per axis to establish the first two points' extrema.
Singleton boxes reuse the original point. This isolated candidate passes 29 focused
tests, formatting and strict Clippy, including 864 independently ordered boxes with
3,456 exact-extremum assertions. No main runtime source changes are admitted.

Five alternating fresh processes per version and measurement mode preserve all
72 exact witness rows. Median query times improve in 69 of 72 rows, including all
singleton rows. Separate allocation samples repeat exactly: a batch of 256 rational
singleton results needs one allocation and 4,096 retained bytes, down from 513
allocations and 61,440 bytes. A π-translated two-point query uses 10,765 allocations,
down from 20,493, with the same 86,592 retained bytes. Timing/allocation ELF sizes
shrink by 3,208/5,472 bytes. All input families, sizes, phases and raw samples are
retained; the initial probe dependency-path build failure is preserved separately.

Short rational two-point first/warm medians regress by 22.0%/5.1%, and the
π-translated eight-point cloned median regresses by 1.9%. Construction controls
also vary. Focused fresh-process runs at the original and a larger rational batch
size will test whether the short-case result persists without earlier singleton
allocator activity. That explanation is a hypothesis. Production isolation,
downstream report replay and runtime admission remain pending.

The [focused follow-ups](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-39.json)
retain five fresh paired processes for each questioned case. At 32,768 rational
pairs, unconditioned first/warm/cloned medians improve by 4.8%/15.6%/8.0%.
The 1,024-pair processes still vary substantially, including a 43.3% increase in
the unchanged construction median, so they do not isolate query cost reliably.

A separate pass performs 100 ms of integer-only CPU activity before constructing
any geometry. It changes no CPU settings and does not prime point allocations;
query timing excludes this activity. All nine questioned query medians improve:
28.1%/41.6%/40.0% for 1,024 rational pairs, 0.9%/13.3%/9.4% for 32,768 rational
pairs, and 3.8%/11.4%/5.5% for 4,096 π-translated eight-point boxes. Exact witnesses
remain identical throughout. These are conditioned-processor measurements, not
cold-start latency claims. The candidate advances to isolated production checks
and report replay; no main runtime source or persistent cache is admitted yet.

The [production-isolated validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-40.json)
checks 990 committed Rust/Cargo inputs across eleven workspace packages. Only
bounding-box initialization and the two new regression tests differ. All 2,422
curve tests and 1,559 DRC tests pass, with 28 existing curve ignores. Formatting,
strict release/all-target Clippy for both crates and strict all-feature curve
documentation also pass. The unchanged full-board gate passes with 12/201 findings,
54.51 process CPU seconds and 891,760 KiB peak RSS; worker CPU is not printed on
success. This single gate run is not a matched speedup result. Complete production
report replay and paired production costs remain pending before runtime retention.
The linked record also names three unimplemented follow-up hypotheses from
read-only inspection; none is included in this candidate.

The [production comparison and admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-41.json)
retains this two-file change. Initial bounds use one certified comparison per
axis; singleton bounds reuse the immutable input point. All 231 historical
capability rows remain identical. The complete twelve-check reports repeat byte
for byte across both versions: CPArti has 1,543,306 bytes and 2,605 findings;
HVP109A has 291,822 bytes and 654 findings. Their previous checksums are unchanged.

Five alternating fresh processes per version and mode measure the full six-family
production matrix after the documented 100 ms integer-only CPU conditioning.
Query medians improve in 69 of 72 rows. All eighteen three-point rows improve
by 9.6–27.3%; two-point ratios span 0.504–1.013 and eight-point ratios span
0.887–1.020. The rational-pair first query and π-translated eight-point first
and cloned queries are 1.3%, 1.5% and 2.0% slower. Their sample ranges overlap,
and corresponding construction controls vary by 14.6% and 1.7%. Earlier focused
trials improve these questioned cases. These observations support scoped
retention, without claiming a uniform or cold-start latency improvement.

All allocation samples repeat exactly, with no increased allocation-call or
requested-byte row. Three tiny-quadratic queries retain more memory per batch of
256 results: cloned pairs add 12,288 bytes, while warm three- and eight-point
queries each add 8,960 bytes. Their medians improve by 49.6%, 27.3% and 10.8%,
and requested allocation traffic falls; these memory tradeoffs are accepted
under the governing performance-before-memory priority. Timing/allocation ELF
sizes shrink by 2,896/5,152 bytes. Raw samples, earlier unfavorable results and
the dependency-path harness failure remain available. The two admitted source
files are checked against the compiled production archive; the broader native
stroke prototype still requires its own original board gate and final admission.

The subsequent [native-prototype gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-42.json)
still fails the original 120-second limit at 200.284163321 worker CPU seconds
(200.60 process CPU seconds, 1,626,672 KiB peak RSS). Both full fixtures finish
with the unchanged 12/197 findings. The earlier native run took 207.576353903
worker CPU seconds; these individual runs do not establish a causal speedup.
All 1,152 recorded main source/Cargo/fixture hashes match the earlier isolated
native candidate, allowing reuse of its 29 focused tests and strict Clippy;
those tests were not rerun. The broader prototype remains unadmitted. Read-only
inspection also identified a possible finite-input overflow in the existing
floating-point ray filter, which will be checked before further optimization.

### Finite-intermediate ray filtering

The [ray-filter counterexample record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-43.json)
confirms an existing exactness defect before further optimization. A verbatim
copy of the committed private filter rejects 16 of 34 independently known
finite-input box/ray witnesses. Finite coordinates can overflow during midpoint
or projection arithmetic; NaN comparisons leave the rejection flags true.

The public retained-range reproduction builds the exact lens
`x=2t-1, y=±2t(1-t)`, represented on the source chart `u=t+1`. Its center is
strictly inside. After exact translation to either ±1e308 with scale 1e307,
both STRICT and APPROXIMATE_512 instead return a certified `Outside`: four
failures. Both ordinary-scale retained controls and all six native-chart
controls pass. Complete sources, commands and results are retained, including
the first harness's Option/Result compile error, which ran no geometry query.

An isolated candidate declines floating-point exclusion whenever the computed
error bound or either projection is non-finite, preserving the existing exact
fallback. Focused/full validation and resource/report checks precede admission.
No tolerance, scalar proof budget, public API or main runtime source has changed
at this checkpoint; the broader native prototype remains unadmitted.

The [focused isolated repair](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-44.json)
passes all four new tests and formatting. The source audit checks 991 committed
Rust/Cargo inputs and freezes 24,424 workspace files; only the private guard and
two test modules differ. The matrix verifies 32 known box intersections, two
ordinary rejections, six original public cases, and 176 affine lens configurations
with 5,280 classification assertions and 176 independent exact-area assertions.
It covers both policies, eleven signed/extreme frames, unit/retained charts,
reversal, prepared inputs, and first/repeated/cloned queries. Full production
suites, report replay and resource checks are still pending before admission.

The [complete isolated production validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-45.json)
passes 2,426 curve tests across 49 binaries and all 1,559 DRC tests. The 28
existing curve ignores remain. Strict release/all-target Clippy for both crates,
strict all-feature curve documentation, and formatting pass. The separate
unchanged production board gate passes with 12/201 findings, 55.32 process CPU
seconds and 892,152 KiB peak RSS; worker CPU is not printed on success. This
single gate run is not a matched speedup result. Complete report/capability
replay and paired resource comparisons remain pending before runtime admission.

The [matched production comparison and admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-46.json)
retains the guard and its two regression modules as an exactness repair. Four
retained-chart configurations previously constructed empty regions: positive,
negative and mixed ±1e308 translations at scale 1e307, and a mixed translation
at scale 1e-400. All now retain one loop with the independent exact lens area.
Their construction and first/warm/cloned query witnesses account for sixteen
corrected rows out of sixty-four. Every candidate witness is correct and repeats
across five fresh alternating processes per version and measurement mode.

The other forty-eight witness rows remain unchanged, with identical allocation
calls, requested bytes, retained bytes and peak bytes in every memory sample.
Their timing ratios range from 0.911 to 1.062, with a median of 1.003; this is
not a uniform speedup claim. Correct geometry has real resource costs: for the
positive large translation, construction changes from 426.6 to 393.5 μs per
region, but the first query changes from an incorrect empty-region lookup at
20.2 ns to a correct query at 119.2 μs. Per sixty-four constructed fixtures,
retained bytes increase from 918,984 to 1,686,528; the first query retains
698,944 bytes instead of 64. These costs follow the restored geometry and are
accepted under exactness before performance and memory. Timing/allocation ELF
files grow by 536/544 bytes, with 640 additional text bytes in each.

All 231 historical capability rows remain identical. Both complete twelve-check
board reports repeat byte for byte across both versions and repetitions, keeping
their previous sizes, findings and checksums. The replay's inherited descriptive
label was corrected separately, with its original manifest and executed script
preserved. The three staged source files match the compiled production archive,
and unrelated native-prototype edits are preserved byte for byte. The broader
native gate, full floating-point proof and complete properties.md scope remain
open. A separately recorded contact-index range-rounding hypothesis has not
yet been measured or included in this repair.

### Conservative contact-index ranges

The [contact-index counterexamples](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-47.json)
confirm that nearest-rounded interval widths can omit a certified-equal contact.
Two independently isolated representations of the same degree-five root produce
valid but different point enclosures; the old range search skips the wider one.
The reproducer uses actual public point producers and certified equality inside
the private index. A complete public Boolean wrong-answer example has not been
established. Raw signed-zero ordering also disagrees with mathematical interval
ordering and can make the tree range invalid.

The [retained repair](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-58.json)
uses the subtraction residual to round a width upward only when required. Exact
widths, including `f64::MAX`, remain exact. Nonfinite intermediates retain the
conservative fallback. Integer order keys identify both signed zeros and preserve
the mathematical order of non-NaN endpoints. No public API, scalar proof budget,
index field or tolerance changes. The
[focused evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-55.json)
includes four production tests, 94,442 independent exact-rational width checks,
and 6,354,216 independently evaluated interval-overlap comparisons. These are
deterministic corpora with an algebraic argument, not exhaustive binary64
enumeration or a machine-checked proof.

Earlier candidates remain recorded. Unconditionally increasing every width
caused avoidable infinity saturation and a 3.62x first-query median in the
[initial resource trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-50.json).
A zero-endpoint exception fixed that case but still visited 65 entries instead
of one for an exact symmetric MAX-width enclosure; the
[counterexample](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-52.json)
uses an actual selected-point producer. The general residual fixes both cases.
The [first residual candidate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-54.json)
also retained two ordinary timing regressions; replacing its float zero check
with integer keys was evaluated before full admission.

The [final matched resource trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-56.json)
covers forty construction/first/warm/cloned rows in five alternating fresh
processes per version and measurement mode. Twelve query witnesses recover
previously omitted contacts. All twenty-eight unchanged witnesses preserve all
four allocation metrics, with five identical memory samples. Their timing
ratios range from 0.8635 to 1.1704, with median 0.9912. The unfavorable MAX-width
first-query median is retained: 385.4 to 451.1 ns, with broadly overlapping
samples. Other unchanged medians regress by at most 5.9%, also with overlapping
sample ranges. This is not a uniform speedup claim or a whole-application timing
comparison. Corrected queries retain their required output vectors: 32 bytes
for a singleton or 512 bytes for 64 contacts. Timing/allocation probe ELF sizes
increase by 392/424 bytes. These costs are accepted for the exactness repair.

[Production validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-57.json)
passes 2,430 curve tests across 49 binaries and all 1,559 DRC tests, strict
Clippy/docs, and formatting; 28 existing curve ignores remain. The unchanged
board gate passes with 12/201 findings, 54.25 process CPU seconds and 892,248 KiB
peak RSS. Worker CPU is not printed on success, and this single gate run is not
a matched speedup measurement. All 231 historical capability rows and both
complete twelve-check board reports remain byte-identical across versions and
repetitions, preserving their prior sizes and checksums. The
[installation check](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/contact-index-admission/admission.json)
verifies that the two staged source files equal the tested archive and that all
unrelated native-prototype edits survive byte for byte. Broader native admission,
the full workspace/pre-push matrix, and the remaining properties stay open.

### Closed normal-form memo sharing: rejected experiments

The [combined native-prototype recheck](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-59.json)
passes the eight recent ray-filter/contact-index regressions but still fails the
original board gate: 198.598573827 worker CPU seconds against 120, with the same
12/197 findings. All 1,155 recorded source/Cargo/fixture inputs remain frozen
during the run. This is a fresh gate result, not a matched speedup comparison or
native-prototype admission.

The earlier sampled profile identified substantial coefficient cloning inside
the bounded, per-call polynomial memo. Two isolated experiments share only closed
rational/radical polynomials: opaque coefficients retain ordinary cloning so
their expression-node reference counts and memo eligibility stay unchanged.
The [first experiment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-60.json)
shares term vectors, restoring ownership before mutation. The second shares
whole immutable polynomial results and retains the original vector arithmetic.
Both pass four selected scalar tests, strict all-target scalar Clippy and
formatting. All 19,140 diagnostic receipts match the unchanged baseline across
58 DAG fixtures, three fresh/warm/cloned stages, ten depth budgets and eleven
work budgets. Receipts include exact coefficients, opaque-atom identities,
ordered memo entries and remaining work. Recognition also preserves graph owner
counts and approximation caches. These are scoped differential checks, not an
exhaustive proof or full scalar/curve/DRC validation.

The [term-vector resource trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-61.json)
and [whole-result trial](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-62.json)
each preserve all twenty-four witnesses in five fresh alternating processes per
version and measurement mode. Their public identities have 126 independent
exact-rational algebra checks. Twenty of twenty-four timing medians regress in
the first trial, and fourteen regress in the second; most sample ranges overlap.
The second trial's clearly faster radical-transport query controls were already
reduced during construction and do not show faster normalization.

Both representations have identical allocation accounting. Multiradical-square
and pi-transport queries save one allocation, while quadratic-reciprocal and
conjugate-product queries add one. Every changed query family increases peak
requested bytes; retained bytes remain unchanged. Timing/allocation probe ELF
sizes grow by 5,088/5,088 bytes for term-vector sharing and 4,112/4,128 bytes for
whole-result sharing. Neither experiment establishes a sufficient resource
improvement, so both are rejected before full application validation. The raw
samples, source archives and recognition receipts remain preserved. Main runtime
source is unchanged. The [subsequent memo record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-75.json)
closes all seven variants as rejected; the scalar performance ledger retains
their individual frontier, validation and resource results.


### Arc endpoint retry diagnostic (2026-10-10)

The [complete-fixture diagnostic](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-76.json)
observes the original endpoint checks before and after the radius query. It
preserves all original comparisons and mathematical operations; thread-local
integer counters record their outcomes by policy. Strict curve Clippy and
formatting pass, along with 14 Point2, seven segment and 17 arc integration test
invocations. The instrumented source and main prototype hashes remain unchanged.

Across both complete native boards, 20,744 arc-membership calls contain 10,446
endpoint retries after a successful radius query. Every retry follows an exact
negative endpoint result: 50.36% of membership calls and all observed retries.
No negative-to-positive or unknown-to-positive retry transition is observed.
These counts do not prove universal idempotence or preservation of subsequent
cache-dependent decisions, and they do not measure weighted CPU savings. All
observed board calls use unbounded exact policy and initially proven non-endpoints.
Positive/unknown endpoints, uncertain radii, bounded passes, approximation and
preview require separate coverage.

Both boards retain 12/197 findings. The unchanged 120-second gate fails at
196.725053116 worker CPU seconds (197.05 process CPU seconds); instrumentation
makes this unsuitable for admitting a performance change. Full native suites
and complete report-byte replay were not run for this diagnostic.

A [local exact-negative certificate candidate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/arc-endpoint-certificate-candidate.json)
is now isolated in separate production source trees. It reuses only a qualified
exact negative endpoint result in the same membership call, retaining unknown,
approximate and preview retries. The existing conservative Point2 equality path remains authoritative.
Cold/warm and subsequent-query receipts, independent geometry witnesses, matched
resources and full downstream gates are required before admission. The wider
native prototype and complete property plan remain open.


The [focused differential gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-77.json)
passes 36 selected test invocations per variant, strict all-target curve Clippy
and formatting. All 63,652 receipt rows match, containing 445,564 membership,
sweep, endpoint, location, point-equality and circle-incidence query receipts.
The independent Fraction oracle contains 152 rational circle cases; proved
similarity identities and reversal supply 2,128 membership expectations across
seven coordinate representations. Fresh, repeated, cloned, numerically prepared
and four-thread shared queries cover clockwise/minor/major/semicircle/full-circle
arcs, rational extremes, radicals, pi and opaque transcendental translations.

Coverage includes 960 unchanged tiny-scale preview uncertainties, 27 unresolved
primary membership outcomes and three primary Approximate512Consumed receipts.
Preview results are not credited as exact topology. All non-preview certified
membership decisions agree with the independent oracle. The original segment
test filter selected zero tests; those logs remain preserved. Its correction
runner initially borrowed the seven-test native count, then failed after both
actual production segment regressions passed. Source-verified reruns complete
the gate with the correct two-test count; no Rust changed during validation.

The production pair contains no diagnostic Rust. Matched resource measurements
are next; no speedup or runtime admission follows from these correctness receipts.
Full curve/DRC suites, original board gates, historical witnesses and report-byte
replay remain required. Explicit shared-work-budget sweeps and universal cache
frontier preservation are not established by this corpus. The native prototype
and the wider property plan remain open.


The [early production resource gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-78.json)
uses libraries without diagnostic Rust. Five fresh alternating processes per
variant and mode preserve every witness across twelve public membership families.
Construction and first/warm/cloned queries are separate; timing executables have
no allocation counter. All fifteen query rows in the intended non-endpoint circle
families improve 18.4% to 42.3%, fourteen with nonoverlapping sample ranges. Ten of
48 medians are slower, by at most 4.68%; all slower ranges overlap. These descriptive
ranges do not prove that regressions are absent. Changes in construction or
unchanged-control timing are not attributed to certificate reuse.

Fifteen rows save requested Rust allocations and bytes. None increases allocation
calls, retained bytes or peak bytes; native heaps and allocator overhead are
outside this accounting. Timing/allocation ELF sizes grow by 168/136 bytes. This
tradeoff supports proceeding to complete production curve/DRC tests, strict
checks and the original full-board gate, followed by historical witness and
complete report replay. It does not yet admit a runtime change or the native
prototype. The raw samples and all slower controls remain in the record.


A later coverage audit narrows the original abort claim: the flag was attached
to an intermediate scalar before constructing the query coordinate, and every
aborted/prepared row still refined all eight coordinates successfully. Those
cases establish their recorded uncertain/approximate behavior but do not verify
an effectively aborted final coordinate. The frozen sources, labels and samples
remain preserved. A separate final-coordinate abort probe, with an explicit
unavailable-interval assertion and a cache-warming/flag-clear sequence, is
required before runtime admission.


The [production validation](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-79.json)
passes all 2,430 configured curve tests across 49 binaries, with 28 documented
ignores; 1,559 DRC library and 35 integration tests also pass. Strict curve/DRC
Clippy, rustdoc and workspace formatting pass. The original 120-second worker
CPU gate succeeds with 12/201 findings and 55.2 process CPU seconds. This single
smoke run is not a matched application speedup or a complete report-byte replay.
Both production trees and the main prototype retain their recorded source hashes.

The [separate final-coordinate abort gate](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-80.json)
attaches flags after all query-coordinate arithmetic. Every active non-rational
coordinate refuses certified intervals before and after the query sequence,
including after warming and reenabling its flag. All 210 rows match in three
fresh processes per variant across six families and seven contexts. First and
repeated membership, endpoint equality, certainty and the scoped zero-budget
outcomes remain identical. Exact structural proofs can still decide an aborted
input; the test does not require every aborted query to become uncertain.

The original intermediate-flag probes and their corrected coverage interpretation
remain preserved. Complete historical witness and report replay, followed by a
separate native-prototype recheck, are still required before runtime admission.
The [local reuse argument and provenance](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/arc-endpoint-certificate-proof.json)
distinguish the mathematical negative certificate from operational cache behavior.


The [complete production replay](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-81.json)
preserves all 231 historical capability witnesses in five fresh processes per
variant. Both complete twelve-check reports repeat byte-for-byte in two fresh
processes per variant and equal the admitted contact-index checkpoint: CPArti
has 1,543,306 bytes and 2,605 findings; HVP109A has 291,822 bytes and 654 findings.
These complete reports are distinct from the smaller board-smoke check set.

The replay also preserves all broad workload timing samples. Four initial
five-pair rows have nonoverlapping slower ranges: huge-center pair proximity,
huge-center pair return, pi decimal formatting and the sparse thermal fixture.
They are not dismissed because some lie outside the changed method. One fixed
ten-pair extension will measure every one of the 231 workloads with the same
binaries and combine all fifteen samples per variant. Further sample extension
is excluded. That review and the separate native recheck remain ahead of any
runtime retention decision.


The [fixed follow-up](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-82.json)
retains all fifteen samples per variant and preserves every historical witness.
The independent extension and combined set have no nonoverlapping slower ranges;
that is not interpreted as proof of no regression. Huge-center proximity,
huge-center pair return and pi formatting retain combined median ratios near
1.060, 1.030 and 1.066, with 11/15, 13/15 and 12/15 slower pairs. Sparse fixture
coverage has the largest combined ratio, 1.104. Duplicate-layer area is slower
in 14/15 pairs, including all ten additional pairs, with a combined ratio of 1.043.
The thermal fixture narrows to 1.011 overall and 1.002 in the additional sample.

Across all 231 rows the combined median of ratios is 1.0016. The full paired
results, initial adverse data and every larger median remain recorded. These
costs must be weighed against the targeted endpoint improvements; no final
runtime retention is claimed. Further sample extension for these binaries is
excluded. The separate native-prototype recheck is the next outstanding gate.


The [clean native comparison](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-83.json)
preserves 24,693 inputs per variant, with only the endpoint patch differing.
Both variants pass 72 focused tests, formatting and strict curve/DRC Clippy.
Their original 120-second worker CPU gates both fail: baseline takes 195.283
seconds and candidate 195.493 seconds, each with 12/197 findings. Peak RSS is
1,626,876/1,626,908 KiB, and the candidate executable grows by 216 bytes.
This single pair shows no application gain; it does not establish a universal
performance ratio or complete native report-byte identity.

The [final retention review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-native-linear-strokes/diagnostics-84.json)
closes this candidate as **not retained**. All scoped correctness and complete
production report evidence remains valid, as do the targeted 18.4–42.3% query
savings and allocation reductions. Those gains do not establish an acceptable
cross-workload tradeoff against the persistent adverse broad medians and no
demonstrated application improvement. This conservative decision does not claim
statistical significance, universal slowdown or a correctness defect. All 288
referenced artifacts verify. Both metadata-only preparation/review corrections
are preserved; neither changed sources or measurements.

No endpoint patch is applied to main, and sampling for these binaries is closed.
The original native gate and the wider property plan remain open. The next
separate audit returns to the recorded alternate/scientific scalar-formatting
stall, retaining its original unresolved-hypot input and precision contract.


## Exact retained Bezier images for BRep (2026-10-18)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/README.md) extends exact completion through native subcurve images and supported product-solid continuation. This is a capability extension, not an optimization.

Three alternating pairs preserve all 22 existing consumer groups in 18 processes, with original assertions, iterations and outcomes. Time ratios range 0.981471–1.224120; 1 exceed the 10% review marker and 3 increase allocation calls or requested bytes. Eleven new complete groups have absolute costs from three processes. All adverse observations remain. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or internal resource bound. The unequal_holes expected-rejection group rises from 2.696819 to 3.301229 ms (1.224120 ratio), with allocation calls 9123 to 11483; this adverse cost remains an explicit open obligation, not a speedup claim.

The [adverse review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/adverse-review.md) explains the retained rejection cost and the separate proof-search experiment required before any optimization.

[Every cost row](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/costs.md) and the [resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/resource-review.json) retain slower observations, allocation requests, process RSS, executable sizes and forty exact archive states. New completed workflows have absolute costs only. Prior rejected ideas and adverse cost obligations remain attached to their original revisions. Allocation requests, archive nesting and process RSS do not bound retained heap, coefficient growth, total work or cancellation. All distribution and broader work-package gates remain open.


## Procedural parallel definitions for BRep replay (2026-10-18)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-parallel-pcurve-replay/README.md) adds exact native persistence of analytic parallels and supported planar continuation. This is a capability extension; it introduces no new geometry solver or optimization.

Three alternating pairs preserve all 33 preceding consumer groups in 24 processes, with original assertions, iterations and outcomes. Time ratios range 0.979430–1.065905; 0 exceed the 10% review marker and 5 increase allocation calls or requested bytes. Seven new complete acceptance groups have absolute costs from three processes. Every slower and adverse observation is retained. This finite shared-host comparison does not rerun the historical 192-case catalogue or establish a general speedup, significance or an internal resource bound.

[All cost rows](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-parallel-pcurve-replay/costs.md) and the [resource review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-parallel-pcurve-replay/resource-review.json) retain timing, allocation, RSS, executable size and 25 exact archive observations. The previous selected-profile unequal-hole rejection cost and all earlier adverse obligations remain open. These finite samples do not bound arbitrary composition, retained heap, coefficient growth, total work or cancellation. Spatial parallel-cap extrusion and broader release gates remain open.


### Retained loop roles through line coalescing (R11)

**Admission withdrawn.** The P00–P29 handoff requires literal latency
nonregression. This experiment does not establish it on the unchanged controls,
so the production change has been removed. The measurements below describe
the archived candidate, not the retained stack.

Tested for strict, one-to-one directed loop images on 2026-10-25. The measured
baseline proves two mixed line/arc components disjoint, merges their forward
line runs, discards the role proof, then repeats it on every role query.
The rewrite now validates unchanged loop indices, replays the source policy
dependency, and shares its role Arc only when source and rewrite are strict.
Geometry-dependent caches are rebuilt; no new global cache is introduced.
Qualified dependencies are not upgraded. The existing adjacency, collinearity,
forward-direction and cyclic-seam predicates are unchanged.

Thirty alternating process pairs for eight cases (mixed and linear regions
with 1, 2, 8 and 32 components), five samples per process, produce 2,400
certified results. Exact geometry/role/area JSON, serialized sizes and
checksums match byte for byte. Boolean construction allocation bytes, calls
and peak live growth match for every paired sample. Warm median costs for ten
successive role queries are:

| Mixed components | Baseline time | Retained proof time | Allocated bytes, before → after |
| --- | ---: | ---: | ---: |
| 2 | 47.49 µs | 0.57 µs | 65,780 → 20 |
| 8 | 160.08 µs | 0.56 µs | 230,000 → 80 |
| 32 | 686.56 µs | 0.60 µs | 886,880 → 320 |

Cold query savings are similar. Single-loop and line-only queries already
retain their roles. Boolean construction timing is noisy: the median paired
ratios span 0.989–1.031, with no general Boolean speed claim. All samples,
including the slower controls, remain in the archive. The first prototype's
extra boundary-vector allocation was removed; its adverse results are kept.
For 8/32 mixed components the result retains an additional 24/48 bytes of
role authority. All paired post-drop live-byte deltas match. Native probe
`.text` grows from 11,101,567 to 11,114,159 bytes; file size grows by 7,448
bytes. These are probe sizes, not production/WASM size attribution.

Diagnostic builds record the same 14 line-image requests, 12 merge attempts,
2 forward merges and 4 native materializations in the two-component fixture.
Construction proves the roles once in both versions; each subsequent query
proves them once before the change and zero times after it. Line-fit reuse
between normalization passes remains open.

Six public regressions cover source drop, independently derived areas and
point locations, holes and restoration, touching components, backtracking,
cyclic seams, reversal, swapped operands and selected arc endpoints. Three
unit guards exercise rejected correspondence, retained provenance and
strict/approximate/strict dependencies. Final local/downstream checks include
298 Rust tests, an additional seeded Boolean rerun, C/C++/Python consumers,
JS/TS WASM, BRep profiles and PCB materialization, Clippy and docs. Fourteen
pre-existing ignored continuation gates remain open. No new total-work,
heap-byte or cancellation guarantee is claimed; probe timeouts are external.

Evidence: `docs/evidence/2026-10-25-research-r11` in the local evidence archive,
with its digest in [`evidence-archive.tsv`](../../docs/evidence-archive.tsv).
The source, compiler, hardware, feature, timing, allocation and completion
records are retained. This is a focused shared-host probe, not a PCB campaign
or a release/distribution acceptance claim.


### Shared polynomial cut points (R05)

**Admission withdrawn.** The section control has an adverse latency interval.
This fails the P00–P29 handoff's literal nonregression rule, so the production
change has been removed. The measurements below describe the archived candidate.

The first R05 experiment retains one selected point per cut in a polynomial
branch split. Adjacent pieces share that point, the source topology, slab/root
selector, parameter chart and image maps. Both the public one-cut split and
the internal multi-cut path use the same producer. There is no new global
cache, public API or admitted intersection family. The original contact in
`intersection_topology` still owns a separately constructed point; passing
that contact into subdivision is additional work.

The baseline genuinely recomputes each shared interior fiber: the quintic
`y^5 + 5y + 5 - x` needs one isolation for a vertical section and three for
section plus splitting. Its adjacent split endpoints have distinct storage.
The retained split evaluates each cut once. Exact polynomial residuals,
selected source parameters, replay, reversal, domain guards and downstream
sections establish meaning independently of the cost probe's byte comparisons.

Thirty alternating process pairs, ten cases and twenty samples per process
produce 12,000 certified completions. All exact JSON rows, sizes and checksums
match, including retained point definitions and map/selector authority.
The native release probes use identical dependency locks checked against the
workspace lock. Construction, definition serialization and drop are outside
the operation timer. Sample zero is cold; samples 10–19 form the steady-warm
summary on this shared, unpinned Ryzen 7 5800X3D host:

| Operation | Warm median, before → after | Requested bytes, before → after |
| --- | ---: | ---: |
| Quintic split at x=0 | 95.61 → 54.75 µs | 76,352 → 39,528 |
| Vertical intersection topology | 185.24 → 141.97 µs | 140,624 → 103,560 |
| Split at selected x=√(1/2) | 152.94 → 87.15 µs | 105,258 → 53,981 |
| Reversed branch split | 96.20 → 50.61 µs | 76,352 → 39,528 |
| Translated branch split | 97.18 → 56.63 µs | 77,120 → 39,912 |
| Rational image split | 104.86 → 59.56 µs | 81,760 → 42,664 |

The rational image is `(x/(2+x), y/(2+x))`, with `x` in `[-1,1]`, so its
denominator is strictly positive. Warm paired median time ratios are
0.528–0.557 for splits and 0.767 for topology. The unchanged section control
is 1.016 (paired bootstrap 95% interval 1.004–1.028); the native line's first
cold call is 1.171. These adverse observations and all repetitions are
retained. Restriction, section, line and quadratic controls have identical
allocation bytes, calls, peaks and retained deltas in every paired sample.
This is a focused cost result, not a general kernel speed claim.

The initial five-sample run showed 852 more live bytes on the selected-cut
case during warming. The extended run demonstrates the same cumulative
retained scalar-cache growth in both versions and zero additional post-drop
growth for every sample 10–19. Warm result storage is smaller by 2,560–3,152
bytes on the changed cases; peak live growth is also lower. The allocation
counter includes the one-cut path's new temporary vector. The linked native
probe's `.text` grows by 3,728 bytes and its file by 776 bytes. Production
and WASM size attribution remain separate.

Strict replay of an approximate-policy similarity remains an existing typed
blocker, reproduced identically in both versions. Sharing a cut does not
upgrade that policy dependency. The three new unit guards cover that boundary,
strict replay after source drop, duplicate/endpoint cuts, map and selector
identity, invalid cuts and zero-budget failure followed by recovery. No new
heap-byte, total-work or cancellation guarantee is claimed.

Final affected checks pass: 214 Rust tests across subdivision, polynomial
continuation, selected-point/curve consumers, BRep sections/archives and root
modeling; root and Hypercurve all-target/all-feature Clippy with warnings
denied; Hypercurve docs and wasm32 check; formatting and repository budget.
There is no new polynomial binding API or release acceptance claim.

Evidence: `docs/evidence/2026-10-25-research-r05` in the local evidence archive,
with its digest in [`evidence-archive.tsv`](../../docs/evidence-archive.tsv).
The original five-sample run, expanded run, adverse controls, commands,
compiler/build identities and exact outputs are retained. Selected/algebraic
line queries, mapped intersections, branch pairs and common components remain
open R05 milestones.

### Guarded circular line-fit rejection (R28, 2026-10-25)

**Optimization rejected.** A private shortcut proves a finite, connected,
nonconstant image on a positive-radius circle before returning `NotLine`.
Same-sign nonzero Bernstein weights establish finiteness; distinct endpoints
establish nonconstancy. Unknown evidence takes the original fit path. The
proposal changes neither mixed-weight admission nor point fitting. The seven
independent acceptance tests pass on baseline and candidate, including collapsed
and retraced images, selected restrictions, negative gauges, tiny circles,
similarities, singular charts and strict → qualified → strict receipts.

The native cost comparison uses the frozen retained stack including R23 and
R15, identical dependency locks and normalized build paths, Rust 1.98.1 release
probes with the System allocator, and no tracing. Thirty balanced randomized
process pairs (seed 20261025), pinned to CPU 0 of a Ryzen 7 5800X3D under the
reported powersave governor, follow a separate five-pair variance pilot.
No task-owned builds or heavy jobs run concurrently. Shared-host interference
is not ruled out. Each process contributes its first query and the median of
seven batches of 8,192 queries; inner iterations are not independent samples.
Each timed query includes the public fit, certainty and exact-result checks,
checksum update and result destruction. Input construction, JSON encoding and
process startup are excluded. Construction may already warm facts, so the first
query is not a globally cold-cache claim.

All 5,760 paired outcome rows match. The 82,576,800 Certified queries comprise
68,814,000 successful `Fit`/`NotLine` queries and 13,762,800 preserved typed
`Unsupported` outcomes. The twelve fixtures under both policies cover native
and general circles, selected circle output, points, lines, noncircular conics
and mixed-sign charts. Paired log-ratio Student intervals protect all 48
fixture/policy/phase metrics with Bonferroni simultaneous 95% coverage. The
eight warm circle targets have ratios 0.2512–0.3250, with maximum simultaneous
upper bound 0.3601, meeting the predeclared target below 0.8. Nevertheless,
33 protected upper bounds exceed one: all 32 noncircle controls and the first
STRICT selected-native-circle query. Ten marginal intervals and these five
simultaneous intervals are adverse:

| Protected control | Phase | Median ns, baseline → candidate | Paired ratio | Simultaneous 95% interval |
| --- | --- | ---: | ---: | --- |
| General point, STRICT | First | 17,518.5 → 24,859 | 1.3408 | [1.1240, 1.5993] |
| General point, APPROXIMATE_512 | First | 18,073.5 → 24,478 | 1.2905 | [1.1319, 1.4713] |
| Native line, STRICT | Warm | 631.02 → 673.21 | 1.1018 | [1.0284, 1.1804] |
| Native line, APPROXIMATE_512 | First | 70,190.5 → 79,454.5 | 1.2084 | [1.0290, 1.4191] |
| General line, APPROXIMATE_512 | Warm | 687.17 → 714.90 | 1.0441 | [1.0077, 1.0818] |

Five separate allocation pairs preserve 107,760 Certified outcomes / 960 paired
rows. Every eight-sample allocation sequence repeats across the five pairs. Only the eight
circle/policy cells change: native query traffic falls 224 → 0 bytes, general
selected-circle traffic 272 → 0, and general elevated-circle traffic 1,744 → 0
on first use and 320 → 0 when warm. The elevated circle's 1,424 retained bytes
also disappear. The other sixteen cells have identical allocation sequences.
Native `.text` grows 23,472 bytes and file size 25,112 bytes; maximum process RSS
is 9,400 → 9,440 KiB. These are probe costs, not deployed/WASM size claims or
internal heap bounds. Allocation instrumentation is absent from native timing.

Separate diagnostic traces reproduce 202 circular fits per two-circle case
and 1,745,095 fits in the original Nano pipeline. Candidate fit-outcome count
maps match; Nano uses the shortcut 39,076 times and each kind of reference
vector falls 6,086 → 723. Both Nano runs complete with 268 DRC findings and
six release blockers. Per-fit stderr instrumentation invalidates native timing
inference. These count checks are not full exact geometry/provenance artifacts;
the original single-board filter also skips the all-board golden comparison.

The protected direct-query regression is the predeclared early veto. Full
workflow timing and exact-artifact admission are therefore not claimed, and
the optimization remains private. Only the independent tests and the `NotLine`
documentation correction are retained in production source. A future candidate
needs a changed producer/dispatch premise that protects ordinary fits, followed
by both direct-query and complete circle/board workflow gates.

Evidence: `docs/evidence/2026-10-25-research-r28` in the local evidence archive,
with its digest in [`evidence-archive.tsv`](../../docs/evidence-archive.tsv).
It retains all raw pairs, every adverse/inconclusive row, build/source hashes,
the functional and variance pilots, the predeclared design, allocation-review
correction, diagnostic traces and retained-change validation. The trace logs
are losslessly compressed with original-content digests.

### Selected-fiber quotient rejection (R16, 2026-10-25)

**Both runtime variants rejected; eight independent tests retained.** The
original STRICT `filleted_boolean_miter_erosion_completes` and
`stroke_fillet_stroke_of_a_cubic_arc_path_completes` both exceed external
300-second / 8-GiB containment on the retained stack. Exact input capture
separates their causes:

| Captured predicate | Independently checked field and factor | Diagnostic cost |
| --- | --- | --- |
| Filleted Boolean erosion | Irreducible rational base degree 14; incidence degree 36 divides predicate degree 40; maximal GCD degree 36 | GCD 26.17 ms, then Sturm construction unfinished at timeout |
| Cubic/arc stroke composition | Degree-10 carrier over `Q(sqrt(89))`; selected rational degree 20; incidence degree 4 divides predicate degree 40; maximal GCD degree 4 | General coefficient GCD 192.22 s; subsequent count 0.112 s |

The independent checkers use exact rational arithmetic, root isolation,
irreducibility, exact division and coprime cofactors. The second additionally
proves the positive quadratic embedding. These are polynomial identities;
they do not prove geometric contact or replace unsquared caller guards.
The second diagnostic GCD counts 287.82 billion allocated bytes, including
positive realloc growth. Nested instrumentation, capture work and allocation
overhead make these diagnostic observations unsuitable for native speed claims.

The existing rational-function reduction API can prove the first quotient
zero. A private consumer tries it once after the bounded predicate gate and
accepts only an Exact, nonempty literal-zero numerator with authored unit
denominator. The broad version completes the first original workflow in
78.89 s but spends about 200 diagnostic seconds reducing the second case
before re-entering common-root counting. Its rational-only revision first
requires literal rational coefficients and completes the first workflow in
76.39 s. Neither completes the second within 300 seconds. The baseline
timeouts are censored observations, not speed ratios or an independent proof
of mathematical-domain extension. These candidates therefore face the
performance-only admission gate.

The controlled native experiment builds both frozen binaries sequentially
in the same checkout and target; only `fiber_sign.rs` differs. It uses the
retained R23/R15 stack, Rust 1.98.1, identical locks/features, the System
allocator and no tracing. Thirty balanced randomized process pairs follow
a separate five-pair variance pilot, pinned to CPU 0 of the Ryzen 7 5800X3D
under the recorded powersave governor (seed 20261025). No task-owned heavy
jobs run concurrently; shared-host interference is not ruled out. Each
process contributes its first query and the median of seven warm batches.
Batches are frozen by baseline calibration, from 4 to 65,536 queries.
Timing includes the private predicate, receipt/sign checks, checksum and
result destruction; construction, JSON and startup are excluded. The first
query is not a claim of globally cold caches.

All 85,110,240 queries have the expected Certified signs, and all 5,760
paired outcome rows match. Twelve fixtures under both policies include zero
quotients, positive/negative residues, branch selection, repeated incidence,
reducible bases, degree drops, residues `±2^-120`, nonrational coefficients,
constant/exact-incidence controls and a changed selected base. Student
intervals on paired log ratios protect all 48 fixture/policy/phase metrics
with Bonferroni simultaneous 95% coverage. The target zero's STRICT first
and warm ratios are 0.7774 [0.7098, 0.8514] and 0.2123 [0.1938, 0.2324];
APPROXIMATE_512 gives 0.8187 [0.7370, 0.9096] and 0.1989 [0.1944, 0.2036].
Nevertheless, 43 protected upper bounds exceed one. Fifteen marginal
intervals and these eight simultaneous intervals are adverse:

| Protected control | Policy / phase | Paired ratio | Simultaneous 95% interval |
| --- | --- | ---: | --- |
| Selected branch sign | STRICT / warm | 1.1124 | [1.0870, 1.1384] |
| Selected branch sign | APPROXIMATE_512 / warm | 1.1207 | [1.0408, 1.2068] |
| Repeated incidence | STRICT / warm | 1.0773 | [1.0004, 1.1602] |
| Reducible selected base | STRICT / warm | 1.0651 | [1.0047, 1.1292] |
| Reducible selected base | APPROXIMATE_512 / warm | 1.0397 | [1.0009, 1.0800] |
| Changed selected base | STRICT / warm | 1.1909 | [1.1758, 1.2062] |
| Changed selected base | APPROXIMATE_512 / first | 1.1076 | [1.0169, 1.2063] |
| Changed selected base | APPROXIMATE_512 / warm | 1.1747 | [1.0614, 1.3002] |

This fails the literal nonregression gate. The linked probe grows 71,296 file
bytes while `.text` shrinks 208 bytes; maximum process RSS is 12,696 → 12,624
KiB. Allocation campaigns, deployed/WASM size and whole-workflow performance
admission stop at this early veto. No new memory or cancellation bound is
claimed. The earlier 30-pair comparison used differing absolute build paths;
its eleven adverse intervals remain in the archive but are excluded from
controlled source-change attribution. The repaired comparison preserves the
same fixtures, batches, seed, estimator, sample count and threshold.

Two capture/replay corrections are part of the evidence. Ordinary tree
serialization produced 5.87 GB and then hit the disk quota while writing the
next scalar. Complete shared graph exports instead retain every exact value;
an independent decoder reduces them to `a + b sqrt(89)`. A streaming replay
reproduces all 5,874,413,454 original bytes and the second 476,352,512-byte
partial prefix with matching SHA-256. The archive retains losslessly compressed
graphs, the generator and digests instead of redundant expanded copies.
Separately, compact coefficient replays initially aborted while asserting or
printing full `Real` vectors. Bounded-output reruns return Exact reduction in
about 180 s, with one nonliteral numerator and literal unit denominator.
The aborts cannot be attributed to arithmetic alone. This shape audit does
not independently verify the exported native expression, and a literal-zero
consumer cannot use that nonliteral export.

The retained runtime is unchanged. All eight final targeted checks pass:
eight new predicate tests, 46 selected-fiber/parameter integration tests,
24 downstream modeling/receipt/error tests, formatting, Hypercurve/CSGRS
all-target/all-feature Clippy with warnings denied, Hypersolve/Hypercurve/CSGRS
documentation with warnings denied, repository budget and diff checks.
The existing Pell-denominator test also passes, but permits either exact
completion or honest `Predicate` uncertainty; it does not establish completion.
The second original workflow, multi-source leaves, complete Pell outcomes
and internal work/heap/cancellation bounds remain open. No full pre-push or
release validation is claimed.

Evidence: `docs/evidence/2026-10-25-research-r16` in the local evidence archive,
with its digest in [`evidence-archive.tsv`](../../docs/evidence-archive.tsv).
It preserves exact captures, independent proofs, all failed attempts and
corrections, private prototypes, native pairs, source/build identities and
retained-change validation.
