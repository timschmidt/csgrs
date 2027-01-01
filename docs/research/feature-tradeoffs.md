# Feature tradeoff ledger

[The admission protocol](../admission.md#bounded-code-and-binary-size-exceptions)
favors features that add capability while improving performance, reducing
memory use and shrinking code. Every retained feature with any of those
effects, or a trade between them, is listed here with its measured effects.
Reconsider this ledger at least at each coordinated release and phase close.
For each entry, decide whether to keep, simplify, merge or remove it, measured
against the current codebase. Record the decision and the date in the entry.

Signs are relative to the revision before the feature. "Development" sizes are
tests, benches, examples and probes, which are recorded but do not block
retention. "Shipped" sizes are linked release or deployed images.

## Entries

### Bivariate coefficient storage (1 January 2027)

Keep the [direct row construction](rustdoc-audit.part-6.md#bivariate-storage-and-inverse-projections-1-january-2027).
Across 648 one-shot eliminations against zero with companion evaluations,
LeakSanitizer went from 236,304 bytes in 9,288 allocations to no leaks
reported. The separate retained benchmark still leaks during reduction.
All 380 paired worker rows matched on allocator counters and checksums.
The development worker shrank by 880 bytes on disk and 896 bytes of
text. Recheck both paths when updating CORE. No latency or shipped
binary claim.

### Spatial triangle operands (1 January 2027)

Keep the [exact query lengths](rustdoc-audit.part-6.md#spatial-triangle-operands-and-determinant-observations-1-january-2027).
The previous coplanarity fixture exposed 18 integers for a 12-integer
query. Only supplied points are lifted now. The Hyper worker still
reserves space for the largest case. Live setup stayed at 872 bytes
on all seven rows. Counts, requested bytes and peaks matched the
parent across 380 worker rows. The development binary grew by 4,496
bytes on disk and 2,480 bytes of text. Recheck when changing the
retained representation. No shipped binary or latency claim is made.

### Retained relation operands (1 January 2027)

Keep the [selector-specific inputs](rustdoc-audit.part-6.md#retained-relation-operands-1-january-2027).
With two repetitions per worker, all 29 Hyper and 19 affected CORE
rows used fewer requested bytes at setup and lower absolute live peaks.
In Hyper's line versus plane dimension test, removing the unrelated
second plane reduced setup from 2,480 to 1,192 bytes. Operation requests
rose from 208 to 736 bytes. The peak including setup fell from 2,584 to
1,824 bytes and payload remaining after drop fell from 1,752 to 1,088.
The development worker shrank by 2,928 bytes on disk while text grew
by 1,808. Recheck the phase split when plane construction or caching
changes. No latency or shipped binary claim follows from these runs.

### Checked point distances (1 January 2027)

Keep the [six checked distance fixtures](rustdoc-audit.part-6.md#checked-point-distances-and-native-completion-1-january-2027).
The prior native loop accepted a substituted zero in every case.
The checked loop rejects zero and both retained paths verify the
rational squared length. The measurements below cover different work.

The Linux x86-64 debug sweep measured requested payload in bytes.
Each cell gives the parent `adea5afe7` followed by the checked run.
Traffic sums allocated and reallocated bytes over two calls. The
fixture columns give live bytes after setup.

| Support | CORE fixture | Hyper fixture | CORE traffic | Hyper traffic |
| --- | ---: | ---: | ---: | ---: |
| Planar line | 3920 → 3104 | 288 → 464 | 4064 → 18496 | 2240 → 5032 |
| Planar segment | 3408 → 2848 | 288 → 464 | 10768 → 25200 | 2656 → 5448 |
| Spatial point | 2504 → 2824 | 288 → 456 | 2000 → 12352 | 1080 → 1464 |
| Spatial line | 4024 → 4424 | 432 → 608 | 7616 → 30824 | 4512 → 7304 |
| Spatial segment | 3648 → 4048 | 432 → 608 | 16416 → 40416 | 4928 → 7720 |
| Plane | 7624 → 8024 | 336 → 504 | 3856 → 23048 | 176 → 456 |

The native planar fixtures dropped an unused second support. All
fixtures retain the reference square. The largest native operation
peak growth rose from 7,472 to 13,728 bytes. Hyper plane residual
payload after drop rose from 176 to 560 bytes. The development
worker grew from 15,450,552 to 15,459,776 bytes. No shipped crate
changed. Revisit temporary storage for exact checks at phase close.
These data establish no timing or RSS comparison.

### Cubic coefficients and derivative signs (31 December 2026)

Keep [the shared four coefficients and three signs](rustdoc-audit.part-6.md#cubic-coefficients-and-derivative-signs-31-december-2026).
The two diagonal overlaps each avoided one allocation. Requests matching
four Real values fell from 16 to 14 for a cubic image and from 21 to
17 for its arrangement. Scalar and solver storage remain. Five query
traces and four ordinary schedules retained dispatch counts under both
policies. The ordinary reports matched byte for byte in debug output.

On Linux x86-64 the first inline arrays increased the release probe’s
stack use from 39,384 to 39,624 bytes. Separate projected root images
and ray classification from their callers. The final probe used 38,008
bytes with three fill patterns. In separate runs ordinary and translated
cases stayed at 33,560 bytes and the lens fell from 39,416 to 38,040.
These are deepest changed bytes on an 8 MiB worker stack from startup
through return. Untouched reservations and other stacks are unmeasured.

Two passes over the ordinary, translated and lens cases requested
2,295,316 bytes in 15,785 calls, down 29,592 bytes and 168 calls from
`7a23f5deb`. Peak and retained Rust heap stayed at 110,342 and 26,760
bytes through thread join. The probe counts logical allocator requests,
including replacement buffers. It excludes allocator overhead and C
storage. Its optimized executable shrank by 11,992 bytes, its text
section by 8,736 and the sum of text symbol sizes matching
`hyperpath::` by 7,998. Inlining limits attribution. The three library
files shrank by 64 lines.

Four alternating debug pairs of ten repetitions per policy took
120.95–128.13 ms before and 121.26–123.04 ms after. Both peaked at
19,660 KiB RSS. Separate unpinned debug Criterion runs gave slower
candidate estimates. With incremental compilation forced on, four
all-feature release estimates rose 0.81–4.91%. Rebuilding in place
with identical dependencies reproduced the binaries and slower cubic
results. The same binaries also ran two unchanged quadratic controls
2.98% and 10.06% slower. With default features three incremental
estimates fell and cubic overlap rose 1.13%.

The standard nonincremental `cargo bench` builds used a fixed CPU
per pair, one checkout and shared dependencies. In order of conic
overlap, cubic overlap, cubic image and cubic breakpoint promotion,
changes in the means of two Criterion estimates per revision were
−2.10%, −0.56%, +0.17% and +0.32% with default features and −1.42%,
+0.58%, −0.19% and −0.08% with all features. The increases are
within Criterion’s 1% noise threshold in both standard builds.
Retain the storage reduction on those results. The incremental
timing differences remain unexplained.
These development builds establish no general speed or shipped size
claim. The csgrs dependency tree for successive operations excludes
Hyperpath.

### Symbolic quadratic cuts and line departures (31 December 2026)

Keep [the shared ordinates, unit weights and line orders](rustdoc-audit.part-6.md#symbolic-quadratic-cuts-and-line-departures-31-december-2026).
At a symbolic cut a coordinate can require two structural comparisons.
Unit weight recognition inspects the stored rational. The conic evaluator
now forms both numerators even if the denominator check later fails.
An unresolved line half-plane comparison can reuse two stored orders.
Three Linux x86-64 debug processes ran 24 reflected schedules each
in 1.26–1.32 s with peak RSS 7,796 KiB.

Four ordinary schedules retained dispatch counts and full debug reports
under both policies. Four alternating pairs of ten repetitions per policy
took 119.31–120.47 ms on `110a9b1c9` and 120.34–121.16 ms after.
Both peaked at 19,576 KiB RSS. The line, line fragment, envelope,
separation and mixed report remained 504, 912, 416, 72 and 1,272
bytes inline. The three library files grew by 52 lines. The development
executable shrank by 96 bytes, its `.text` by 2,016 bytes and its
disassembly by 153 instructions. Concurrent debug runs leave a small
timing difference unresolved. They establish no general speed or
shipped size result.

### Ordered line restrictions and mixed envelopes (31 December 2026)

Keep [the inherited bounds and extremum proofs](rustdoc-audit.part-6.md#ordered-line-restrictions-and-mixed-envelopes-31-december-2026).
On a failed coordinate comparison the segment reads two orderings.
An unresolved curve endpoint box can cost a scan of the line fragments.
A quadratic can require two derivative signs, a conic another quadratic
solve, and a box pair up to four scalar comparisons. Three debug
processes checked 72 reflected and reversed schedules each in
4.57–4.80 s with peak RSS 8,168 KiB on Linux x86-64.

Ordinary cubic, conic and mixed schedules kept the same dispatch
counts and full report debug output for both policies. Four alternating
process pairs of ten repetitions per policy took 117.87–119.96 ms on
`56e209300` and 119.05–119.60 ms after. Peak RSS was 7,920 KiB on both.
The segment, line fragment, envelope, separation and mixed report
remained 504, 912, 416, 72 and 1,272 bytes inline. The six library files
grew by 93 lines. The development executable grew by 7,008 bytes, its
`.text` by 3,232 bytes and its disassembly by 638 instructions.
These concurrent measurements do not establish a general speed
change or shipped artifact size.

### Contact root evidence (31 December 2026)

Keep [the equation status and selection check](rustdoc-audit.part-6.md#contact-root-evidence-31-december-2026).
Each represented equation now checks the validation flags of up to
three roots before mapping any visit. The cubic report, cubic and
conic inverse rows and respective cubic and conic events stayed at
280, 80, 80, 304 and 280 bytes on Linux x86-64. Three debug processes
each checked 88 schedules in 134.33–135.85 ms with peak RSS 6,536 KiB.

A cubic crossing, an axial cubic overlap and a conic with two visits
kept their dispatch counts under both policies. Four alternating
process pairs for ten repetitions per policy took 82.53–85.12 ms on
`66945987d` and 82.98–84.55 ms after. Peak RSS was 7,784 KiB on both.
The five library files grew by 163 lines including tests. The development
executable grew by 7,256 bytes, its `.text` by 3,440 bytes and the
disassembly by 676 lines. These concurrent measurements establish
neither a general speed change nor a shipped binary size.

### Curve departures and loop witnesses (31 December 2026)

Keep [the direction and containment proofs](rustdoc-audit.part-6.md#curve-departures-and-loop-witnesses-31-december-2026).
An inconclusive norm can require two component comparisons. A horizontal
Bézier span needs an image test, including up to two stationary parameters
for a cubic. When midpoints and the vertex average fail to certify an
interior point, testing arc centers can add one ray query per surviving
arc. The external check of 72 square arrangements took 695–838 ms per
debug process on Linux x86-64 with a peak RSS of 5,860 KiB. The parent
failed the regression cases, so these have no matched completion times.

The ordinary shared tangents, mixed cubic split and tangent alignment
kept their dispatch counts under both policies. Four alternating process
pairs took 76.82–97.81 ms on `51fabf1b8` and 74.92–77.53 ms after
for ten repetitions per policy. Peak RSS was 7,792 KiB on both revisions.
The graph, role, blocker, join and cubic report retained their inline
sizes of 144, 152, 1, 3 and 312 bytes. The five library source files
grew by 218 lines including private tests. The development executable
grew by 29,672 bytes, its `.text` by 15,568 bytes and the disassembly
by 3,474 instruction lines. These measurements under concurrent load
establish neither a general speed change nor a shipped binary size.

### Arc incidence and split diagnostics (31 December 2026)

Keep [the certified sweep fallback and construction causes](rustdoc-audit.part-6.md#arc-incidence-and-split-diagnostics-31-december-2026).
A missing structural sign now costs a certified cross sign query on
demand. If arccosine exhausts refinement, the unsigned determinant
and dot product provide another exact angle construction. The 120
directed arcs in the external check took 1.82–2.02 s per debug process
including certified comparisons down to a precision floor of −4,200.
The parent failed on the original incidence and length examples.

Ordinary splits of overlapping lines, a circle and a quadrant retained
the dispatch rows of `9e24cc353` under both policies. Four alternating
process pairs on Linux x86-64 took 104.90–107.20 ms before and
103.75–104.55 ms after for ten repetitions per policy. Peak RSS was
7,780 KiB on both revisions. Both error types remained 24 bytes.
The line, arc and mixed results stayed at 384, 336 and 552 bytes.
Library source grew by 118 lines, excluding tests. The development
executable grew by 18,064 bytes, its `.text` by 11,648 bytes and the
disassembly by 2,430 instruction lines. These observations do not
establish a general speed change or a shipped artifact size.

### Capsule board containment (31 December 2026)

Keep [the independent bounds and dimension errors](rustdoc-audit.part-6.md#capsule-board-containment-31-december-2026).
On `f325a8396` a missing projection could block a proved board decision.
Only after an undecided distance or threshold does Hyperpath check the
end disks, supporting line and box. These checks add at most eleven
scalar comparisons per unresolved center. The ordinary integer probe
retained the same dispatch rows under both policies.

On Linux x86-64 the three constructor errors shrank from 16 bytes
each to two. Inline results stayed at 248 bytes for the disk board,
656 for the capsule board and 664 for the capsule pad. Both report
types stayed at 56. Four alternating debug process pairs on the 7,744
integer pad and trace cases took 374.25–380.32 ms before and
368.21–372.15 ms after. Peak RSS reached 8,092 KiB on both.
The development executable gained 2,760 bytes. Its `.text` grew by
3,568 bytes and disassembly by 692 instruction lines. Hyperpath
library source grew by 69 lines. The timings cover decided projections.
They establish neither general performance nor shipped artifact size.

### Directed offsets and circle contact (31 December 2026)

Keep [the support check and offset changes](rustdoc-audit.part-6.md#directed-offsets-and-circle-contact-31-december-2026).
At the internal tangency threshold, an unresolved common support can
require up to two extra comparisons. They prevent a false tangency on
coincident circles. A point segment now has a distinct rejection.
The keepout route used 318 endpoint and other scalar comparisons,
down from 321 on `2775c25e8`. Two zero arc offsets required no radial
or incidence comparisons after checking the distance signs.

On Linux x86-64 the scalar cause increased `ArcOffsetError` from one
byte to two. The explicit offset result stayed at 704 bytes and the
conic point result at 96. Four alternating debug process pairs on
the 1,200 line and 800 paired arc cases took 154.46–155.62 ms before
and 129.45–130.77 ms after. Peak RSS reached 7,848 KiB on each.
The test executable gained 7,664 bytes, including 3,648 bytes in
`.text` and 734 additional disassembled instruction lines. Library
source grew by 71 lines. The timing fixture exercises offsets and
their inverses. It does not measure contact classification or establish
a shipped size or general speed improvement.

### Bézier offset normalization (31 December 2026)

Keep [the component proof and scalar result](rustdoc-audit.part-6.md#bézier-offset-normalization-31-december-2026).
On `fac3b1404` a nonzero derivative could lose its direction when the
squared norm was too small to resolve. Up to two additional sign tests
can recover a normal. An oblique direction then needs a component ratio
and a rescaled norm. Symbolic axial samples can avoid the radical using
a proved sign. The ordinary rational dispatch traces were unchanged.

For the degree two through five fixture on Linux x86-64, four alternating
debug process pairs took 1.144–1.222 s before and 1.137–1.188 s after.
Peak RSS was 8,348 KiB on both revisions. Inline point results stayed
at 96 bytes, samples and admission results at 552 each. Library source
grew by 88 lines. The development executable gained 90,456 bytes,
including 63,600 bytes in `.text` and 12,600 more disassembled instruction
lines. These observations do not establish a speedup or shipped size.

### PH inverse length and smoothing (31 December 2026)

Keep [the PH replay checks](rustdoc-audit.part-6.md#ph-inverse-length-and-smoothing-31-december-2026).
On `6b2117ae4`, discarding the failed direction row could make a
reversed join appear certified. Hyperpath now checks the single inverse
equality or eight join rows, including positions, kinds and residual
presence. Continuing after a missing norm proof can cost up to three
additional sign checks to catch an independent zero tangent. The two
rational dispatch traces for completed replays were unchanged.

Across four alternating Linux x86-64 debug process pairs, the ten-pass
integration fixture took 1.304–1.332 s before and 1.308–1.316 s after.
Peak RSS was 7,848 KiB on both revisions. The library gained 74 source
lines. The development executable grew by 11,280 bytes, including 2,448
in `.text`, with 780 more disassembled instruction lines. These figures
do not establish a speedup or bound shipped size.

### Jerk schedule evidence and cleanup (31 December 2026)

Keep [the schedule counts and iterative cleanup](rustdoc-audit.part-6.md#jerk-schedule-evidence-and-cleanup-31-december-2026).
The parent `89d621319` accepted incomplete replays and overflowed the
stack after proving a 32,768-phase length sum. The complete public case
now passes with a 512 KiB test-thread stack. The planner updates one
component list in place and no longer stores a second array of ranges.

On Linux x86-64 the single-phase schedule, multi-phase schedule and
element report each gained eight inline bytes. The jerk lookahead plan
gained sixteen. The phase report stayed at 360 bytes. On four alternating
2,048-phase debug runs the peak RSS ranges were 9,856–10,436 KiB before
and 9,876–10,712 KiB after. Elapsed times were 1.232–1.255 s before and
1.212–1.226 s after. These observations do not establish a speedup.

Library source grew by 80 lines. The matched development test executable
grew by 31,544 bytes, including 12,592 bytes in `.text`. Static disassembly
of that section gained 3,029 instruction lines. These figures apply to
the debug test, with no shipped binary or dynamic instruction count claim.

### Checked ring views (31 December 2026)

Keep [the indexed diagnostics and qualified outcomes](rustdoc-audit.part-6.md#checked-ring-predicates-31-december-2026).
On Linux x86-64 debug builds the borrowed view and full report remained
32 and 40 bytes respectively relative to `ff3540c4a`. The index error
stores three machine words (24 bytes). Validation scans the indices once
when constructing a view. Reuse that view across queries.

All 28 rational square comparisons matched the parent in outcomes and
allocation counts and bytes under both policies. In each window of 128
warmed calls, retaining per-edge evidence requested 8,192 bytes in 128
allocations, with 64 bytes of peak growth and zero remaining after drop.
The other measured queries and replay required no allocations. These
windows exclude fixture setup and do not establish symbolic costs or
latency.

### Simplex validation and large determinants (31 December 2026)

Keep [the shape checks and division-free fallback](rustdoc-audit.part-6.md#simplex-determinants-31-december-2026).
Relative to `ae294608d`, the Linux x86-64 debug orientation result grew
from 3 to 32 bytes to carry indexed shape diagnostics. Four warmed
17D rational orientations allocated 71,840 bytes on each revision. Four
sparse symbolic orientations went from 694,048 to 66,112 requested
bytes. The corresponding strict lifted calls went from 5,063,040
to 97,440 bytes. The explicit stack stores active column indices
and partial sums in place of copied minors.

The dense 17D witness exceeded five seconds on the parent. The new
schedule completed both policies inside that guard. Four warmed strict
calls requested 7,194,312 bytes, with peak live growth of 125,864 bytes
and 77,080 bytes still live at window end. These allocator measurements
include result inspection and destruction. They exclude fixture setup,
stack, and process overhead. No completed parent comparison is available
for the dense case. Revisit the cofactor allowance with larger mixed symbolic
matrices and measurements of retained scalar storage.

### Scalar projection and interval validity (31 December 2026)

Keep [the clamp result](rustdoc-audit.part-6.md#scalar-projection-and-rectangular-material-31-december-2026)
that distinguishes ordered, reversed and unverified bounds. Relative
to `c7cecf49c`, the Linux x86-64 debug payload grew from 48 to 56 bytes
and the enclosing outcome from 56 to 64. Each of 16 exact integer rows
still allocated zero bytes over 256 warmed calls.

Four fresh inputs tying zero at the approximate terminal on `[0, 1]`
requested 2,016 more bytes per group of four for either sign of
the displacement. These calls now construct a correction with an
absolute difference. Peak and net live deltas matched the parent.
The singleton rows retained their original allocation counts. They
now return the endpoint on a terminal value tie. The input graphs
outlive the measurements. Revisit correction costs when projected
graphs are evaluated at higher precision or used in bulk.
The `2026-12-31-order/window.log` record covers construction and drop.
It establishes neither comparative throughput nor peak process memory.

### Plane comparisons and thin cells (31 December 2026)

Keep the [distance and residual distinction](rustdoc-audit.part-6.md#distance-and-cell-evidence-31-december-2026)
and preserve both box extrema when approximate endpoint ordering ties.
Relative to `ecc903fea`, Linux x86-64 debug storage grew from 1 to 2
bytes for a plane comparison and from 3 to 4 for its outcome. Over
256 warmed calls per case under each policy, the exact plane controls
still allocated nothing. Each exact box row still allocated 26,624
bytes with a 104-byte peak increase and zero live change.

Four fresh thin boxes under `APPROXIMATE_512` allocated 983,984 bytes
in ascending order and 971,856 reversed, previously 894,832 and
581,232. Peak increases changed from 21,776 to 20,432 bytes and from
19,136 to 21,208 respectively. The previous reversed result was wrong.
The inputs and their proof caches outlive each measurement window.
Revisit expression sharing for repeated ties. These observations cover
the measured calls only. See `2026-12-31-distance/window.log` for the
two revisions and the remaining live deltas.

### Triangle pair evidence (31 December 2026)

The [spatial pair report](rustdoc-audit.part-6.md#triangle-pair-evidence-31-december-2026)
retains two ordered side triples and the aggregate qualification.
Relative to `c21aa6a96`, the report grew from 31 to 37 bytes and its
outcome from 33 to 39 bytes in the Linux x86-64 debug layout probe.
Keep the extra inline storage to distinguish reordered sides on replay.

Validation checks up to six edge labels against the side triples.
The coplanar reduction counts distinct boundary vertices during the
existing scan. Neither change requires new scalar decisions. Revisit
array costs for large batches. The `2026-12-31-triangle-pairs` record
includes layout probes and a 104-case atlas run. These establish
neither peak memory nor comparative throughput.

### Ray triangle receipts (31 December 2026)

The [ray report](rustdoc-audit.part-6.md#ray-triangle-receipts-31-december-2026)
retains the origin, direction and any location decisions. On Linux
x86-64, debug inline storage grew from 296 to 304 bytes for the
report and from 304 to 312 for its outcome relative to `ab74cc0f3`.

Local validation now checks the numerator sign on a forward crossing
and compares the origin parameter to zero once. Replay joins the
retained and fresh decisions even when proof reuse changes a stage.
The ray report benchmark checks all 512 contacts and misses against
integer inequalities and requires certified validation. Its workload
changed. Revisit array storage and symbolic replay costs for large
batches. The `2026-12-31-ray-triangle` layout probes and 104 quick
atlas cases establish neither peak memory nor comparative throughput.

### Segment crossing receipts (31 December 2026)

The [segment event and triangle report](rustdoc-audit.part-6.md#segment-crossing-receipts-31-december-2026)
retain both endpoint outcomes, the aggregate construction decision and
any candidate location receipt. Compared with `e3cbb301b`, Linux x86-64
debug inline storage grew from 312 to 320 bytes for a plane event and
from 320 to 328 bytes for a triangle report.

The supplied-value entry now decides two signs. Point-defined callers
reuse their two orientation decisions. Local validation checks a crossing
numerator against the first side after verifying the quotient. This adds
a comparison and can return a refinement request. The segment report
benchmark now checks every candidate, including triangle misses. Revisit
array storage and symbolic replay costs on larger workloads. The
`2026-12-31-segment-plane` record includes layout probes and a 28-point atlas
smoke run. Neither measures peak memory or comparative throughput.

### Triangle orientations and plane replay (31 December 2026)

Keep [the ordered triangle](rustdoc-audit.part-6.md#triangle-orientations-and-plane-replay-31-december-2026)
with the turn or normal. In the Linux x86-64 debug probes against
`1e1abd530`, a detached planar turn occupied three bytes. Its new
record with three vertex references occupies 32 bytes. The spatial
record grew from 152 to 176 bytes. Planar structural facts stayed at
29 bytes. A positive collapse hint now costs a fresh structural check
before it can authorize a zero. Repeated queries with an accepted
planar orientation still require just the three edge turns.

On 196 tilted plane crossings per policy the triangle reports retained
16,464 Hyperlimit dispatch events. Computing the point-defined segment
event separately took 1,960 events, down from 5,488, by sharing the
winding plane construction and avoiding unused filter preparation.
The measured grid had no mismatches between the two event records
after the fix. The separate benchmark dispatch report also matched
the parent. See `2026-12-31-triangle` for the grid and inline layout
probes. Revisit dense retained storage and hint frequency in caller
workloads. Elapsed time and peak memory remain unmeasured.

### Retained lifted determinants (31 December 2026)

Keep [the ordered sites](rustdoc-audit.part-6.md#retained-lifted-determinants-31-december-2026)
with the circle and sphere evidence. Supplying the sites separately
allowed a row permutation to reverse a certified decision.
Against `596bee4bf` on Linux x86-64, the debug inline sizes for
borrowed evidence rose from 512 to 544 bytes for a circle and from
576 to 608 bytes for a sphere. Owned evidence occupies 800 and
1,152 bytes respectively, equal to the former records plus three
96-byte or four 144-byte points. The owned form stores those points
once and allows the caller to move them into the record.

The 32-row dispatch report matched the parent. The quick atlas completed
both prepared and direct series for all four determinant families.
The `2026-12-31-lift` size probes and reports do not measure peak
stack, heap or shipped size. Revisit retained storage and timing on
large query batches before drawing performance conclusions.

### Retained planar orientations (31 December 2026)

Keep [the source binding](rustdoc-audit.part-6.md#retained-planar-orientations-31-december-2026).
A line filter and a query must each use the coordinates from which
they were built. In the Linux x86-64 debug probes against `ec2a791d1`,
a borrowed Hyperlimit line grew from 192 to 208 bytes and its query
stayed at 64. A Hypermesh line with two indices grew from 208 to
224 bytes. The dense grid retained 37 lines, adding 592 bytes across
those records. Keeping the original projection separate from the
crossings eliminated a second filter build and matched every parent
dispatch count under both policies.

Hypercurve now borrows the point payload. The prepared line shrank
from 400 to 224 bytes, the prepared arc and segment enum from 688
to 432 each. The point handle stayed at eight bytes. See the size,
layout and grid probes in `2026-12-31-orient`. These are inline sizes
and event counts. Peak storage, shipped size and elapsed time remain
unmeasured. Recheck the cost of the two indices on larger face schedules.

### Plane evidence and support extrema (31 December 2026)

Keep the [plane corrections](rustdoc-audit.part-6.md#plane-evidence-and-support-extrema-31-december-2026).
A prepared filter must refer to its own source. Triangle reports need
each vertex decision and the aggregate. A box must enclose every corner
even when axis order is unresolved at the approximate terminal.

The Linux x86-64 debug probe in `2026-12-31-plane/cost.log` prepared a
plane, classified a point, classified and replayed a box and a triangle,
and dropped all outputs. Relative to `9c7009a9a`, plane evidence grew
from 304 to 312 bytes and the triangle report from 4 to 12. The box
report remained 392 bytes. The integer workload under both policies
still used no measured heap allocations and an estimated 12 KiB stack.
The development executable's text grew from 3,512,188 to 3,531,536 bytes.

The separate three-axis terminal case needs exact absolute values
and retains their expressions. Peak requested heap bytes on the first
call and retry were 27,278 and 20,854, with an estimated 80 KiB stack.
The parent used 15,647 and 10,807 bytes and 76 KiB but could invert the
range. These measurements include cache effects. They establish no
deployment bound or performance equivalence. Revisit repeated term
corrections and retained report costs at phase close.

### Witnessed directional bounds (31 December 2026)

Keep the [enclosure repair](rustdoc-audit.part-6.md#witnessed-directional-bounds-31-december-2026).
A tie under the terminal policy could exclude a source point on conversion.
Only axes that consume a terminal decision in final validation need separate
bounds. Keeping those bounds inline cost 128 extra bytes per slab on Linux
x86-64. The selected representation adds eight inline bytes and reserves
one 128-byte pair only when needed.

The single-thread debug probe in `2026-12-31-witnesses/cost.log` compares
`dd5a0b924`, the inline trial and this version. It builds from three points,
refreshes one point, replays, converts, retains both outputs and drops both.
The table gives peak requested heap bytes for integer inputs on either
policy. The 13 axes repeat one direction.

| Axes | Parent | Inline | Selected | Selected bytes with both outputs live |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 2,152 | 2,792 | 2,192 | 704 |
| 13 | 12,424 | 16,136 | 12,656 | 9,152 |

Each integer case still used three allocations and zero or two resizes,
with a 16 KiB stack estimate. The separate 13-axis symbolic case required
30,112 peak bytes on first use and 23,064 on retry, with a 56 KiB stack
estimate. The parent gave an incorrect index on that case. The debug
probe text section grew from 3,278,926 to 3,368,662 bytes. These figures
cover one development executable. Deployment headroom and instruction
cost remain unmeasured. Revisit sharing across duplicate axes and the
cost of rebuilding qualified expressions during replay at phase close.

### Extreme precision grids (31 December 2026)

Keep the [precision changes](rustdoc-audit.part-6.md#extreme-precision-grids-31-december-2026).
Rounding e at the coarsest grid and converting a zero endpoint at the
finest grid previously requested 268,435,464 and 268,435,472 bytes
respectively. In isolated debug probes each now requested zero heap
bytes. Coarse rounding divides before shifting and can materialize a
large integer quotient. Recheck that tradeoff if callers start passing
large numerators on coarse grids. The finest e plan selected index
86,181,406 with no measured heap allocation. Computing the sum
still requires substantial time and storage. Check cancellation during
planning and the size of nonzero endpoints in future resource work.

### Sparse angle coefficients (31 December 2026)

Keep the [sparse projection](rustdoc-audit.part-6.md#sparse-angle-coefficients-31-december-2026).
The exact projection now handles distributed cancellation at the minimum
signed shift. For a two-atan cosine query with one shift of magnitude
1,048,576, the requested heap fell from 131,936 bytes for either sign to
744 for a positive shift and 536 for a negative one. These are debug
observations on prebuilt inputs. Ordinary angles now pay for an extra
bounded scan. Large shifts on supported forms can require a common
denominator and modular arithmetic. Other forms retain the ordinary
reader's costs. Check shared graphs, traversal costs and denominator
growth at the next phase review.

### Rational arctangent rotations (31 December 2026)

Keep the [rotation proof](rustdoc-audit.part-6.md#rational-arctangent-rotations-31-december-2026).
It resolves the two-angle point equality and ordering checks exactly,
including after replay. Binary accumulation uses at most 256 weight
bits per recognized angle. The shared two-coordinate regression still
takes two paired products per query. Its public release probe requested
9,276 heap bytes initially and 9,084 on repeat. For the single atan
shifted by ±1,048,576, checking the exponent before expansion reduced
the debug probe's requested bytes from 131,512 to 88 per decline.
These probes start with a built graph and exclude stack and process
costs. Compound shifts can still expand before admission. Reassess
sharing between coordinates and total work at the next phase review.

### Signed arctangent half angles (31 December 2026)

Keep the [signed radical projection](rustdoc-audit.part-6.md#signed-arctangent-half-angles-31-december-2026).
The archived cone endpoint now takes six exact radical decisions per
policy across the fixture and its coincidence checks. A public constructor
can expose the same equality structurally. A second halving needs one
radical decision per resolver for each tested residual. The new path
visits an angle through the bounded Laurent reader and can build a
principal root for the initial normalization and each halving. The
tower remains local to the query. None of these counts bounds total
allocation or measures a speed change. At phase close measure repeated
reads of shared angles and declines on unrelated trigonometric inputs.

### Selected cone rulings (31 December 2026)

Keep [selected cone evaluation and seam replay](rustdoc-audit.part-6.md#selected-cone-rulings-31-december-2026).
Along a fixed ruling each point retains three affine numerators and
a unit weight. The angular partial retains three joint forms.
Reassembling side restrictions for area and shell checks needs temporary
curve and segment buffers. Three inverse returns of the same reflected
point produced identical 3,885-byte archives. The seam split, archive
and Boolean fixture used 3,050 exact rational comparisons with debug
assertions and 3,040 in release. At phase close compare the cost of
sharing reassembly across queries on longer chains of selected cuts.
These counts measure the accepted workloads only.

### Selected cylinder heights (31 December 2026)

Keep [selected ruling evaluation](rustdoc-audit.part-6.md#selected-cylinder-heights-31-december-2026)
for exact seam replay. Reusing the joint rational image representation
costs three affine maps and a constant weight per retained point.
Two measured repetitions of the three-cycle similarity workload
issued 870,587 allocation requests for 79,469,058 bytes, including
archive replay and the new endpoint checks. Earlier runs omitted those
checks. At phase close compare a shared ruling frame against the same
completed workload, including proof retention and inverse queries.

### Tensor graph shell storage (31 December 2026)

Keep [fallible proof buffers](rustdoc-audit.part-6.md#tensor-graph-shell-storage-31-december-2026)
to distinguish refusal from an inapplicable graph certificate. In both
policies the base-hole replay used six fewer requests and 248 fewer
requested bytes. Each cut retained 24 fewer bytes. Peak requested
live bytes were unchanged. In the second series paired median times
rose by 0.22% to 1.20%. The development probe grew by 45,100 bytes.
Recheck the small bowl replay cost and the effect of many holes at
phase close. These measurements exclude shipping binaries.

### Mixed wavefront junctions (31 December 2026)

Keep the [checked incoming junctions](rustdoc-audit.part-6.md#mixed-wavefront-junctions-31-december-2026).
Four isolated allocation failures previously aborted. All 48 warmed
comparisons preserved results, dispatch traces and retained bytes.
The six-edge notch graph used 34 fewer requests, 10,768 fewer requested
bytes and 1,440 fewer peak live bytes on both policies. The three
development image totals fell by 81,900, 86,012 and 81,928 bytes.

In the repeat after builds, the notch graph took 1.3–2.0% less
time and the sector graph took 0.2–0.5% longer. The triangle
trajectory query took 0.6–3.2% longer. Recheck sector and triangle
costs at the next scheduler change. The probes cover fixed inputs
and development binaries.

### Line event storage and cyclic collapses (31 December 2026)

Keep the [checked event groups and shared line collapse](rustdoc-audit.part-6.md#line-event-storage-and-cyclic-collapses-31-december-2026).
Three allocator refusals previously aborted the process. A fourth
refusal lost its cause during admission. All 46 warmed comparisons
preserved results and dispatch. Every measured comb used fewer
requests and less peak live storage, saving 605,920 requested bytes
and 1,264 peak bytes at 512 edges. The three development image totals
fell by 8,204, 4,100 and 4,088 bytes.

In the quiet repeat, rectangle construction took 2.0–4.0% less time
and triangle trajectories took 5.9–6.8% less. The cross and bridge
took 0.3–1.1% longer. Local triangle events took 6.4–7.6% longer and
triangle splice queries took 5.7–7.5% longer. Recheck these small
query costs, smooth circle events and comb scaling against the same
completed graphs when working on the mixed scheduler.

### Simultaneous split ridges and graph storage (31 December 2026)

Keep the [terminal ridge and storage checks](rustdoc-audit.part-6.md#simultaneous-split-ridges-and-graph-storage-31-december-2026).
The comb completes through 512 edges in the measured atlas. The prior
implementation stopped at the first event group. Five injected
allocation failures now return errors. All 32 warmed comparisons
preserved outputs, dispatch traces, peak live bytes and retained
bytes. The bubble graph used one fewer request and 40 more requested
bytes. GNU size totals for the two development probes changed by
+8,192 and −16 bytes.

In the repeat, paired median times rose 6.4–9.1% for triangle
trajectories, 4.7–6.4% for cap trajectories and 2.0–2.6% for bubble
splicing. Triangle construction from a contour fell 1.0–1.5%.
Revisit the slower paths and the 359,023,976 bytes of cumulative
requests on the cold 512-edge comb. The earlier blocker gives no
baseline for completed comb performance.

### Moving support contacts and work polls (31 December 2026)

Keep the [checked contacts and five local work polls](rustdoc-audit.part-6.md#moving-support-contacts-and-skeleton-tests-31-december-2026).
Four injected refusals previously aborted the process. The new paths
report the failure and preserve both branches on retry. Across 32
warmed queries the outputs and dispatch traces matched. The notch
squeeze used 14 fewer allocation requests and the bubble graph used
ten fewer. Peak live storage fell by 384 bytes for each. GNU size
totals for the two development examples fell by 184,320 and 12,280
bytes.

Against the immediate parent, paired medians for smooth circle events
fell by 5.4–8.3% and cap trajectories by 8.8–9.6%. Cap events took
3.1–4.6% longer and local triangle events took 0.8–1.8% longer.
Changing the common poll also slowed triangle splice prediction by
2.6–4.1%, so leave the common helper alone. Recheck the cap and ring
costs with later changes to graph storage. The quiet repeat also
showed slower sector prediction and bubble splicing.
These are fixture timings
and development image sizes.

### Skeleton workspaces and conic branches (31 December 2026)

Retain the [checked skeleton allocations](rustdoc-audit.part-6.md#skeleton-workspaces-and-conic-branches-31-december-2026).
The original queries aborted on allocation refusal. Callers can now
handle these failures and retry from the same input. The release probe
matched all 32 warmed outputs and dispatch snapshots. For the
notch squeeze, peak live bytes fell from 8,696 to 7,544. The cap
event query took 8.0–8.8% less time. Smooth semicircle prediction
took 24.5–25.3% longer and cap trajectories took 4.7–5.5% longer.
Revisit those costs while preserving cancellation checks. The two
development probes grew by 188,416 and 16,388 bytes in GNU size.
Review the local predictor and splice trials again when making
internal contact and adjacency storage fallible. The probe measures
development code and requested heap bytes on one host.

### Native curve views and skeleton work limits (31 December 2026)

Keep the [checked native views and skeleton queries](rustdoc-audit.part-6.md#native-curve-views-and-skeleton-work-limits-31-december-2026).
They prevent publication after work denial and let callers handle a
refused path segment row. The release probe preserved all 20 outputs,
dispatch traces and measured allocation counts and sizes. Checking for
an active scope first reduced the overhead on stored geometry. Borrowing
still took 21 ns versus 15 ns and copying a segment took 58–59 ns versus
50–51 ns across two CPUs and two policies. Local arc prediction took
2.3–3.7% longer by paired medians. The reversed line restriction and
the two triangle schedules took less time. The development probe grew
by 8,208 bytes. Revisit the stored cases and the local predictor when
checking the remaining scheduler allocations. These fixtures do not
bound larger graphs or measure shipped size.

The same audit repeated the previous unary measurements. Isolating
the checked boxes gave different effects with and without the longer
refinement schedule. Keeping the box helper out of line cost another
1.0–2.1% on warm maps. Discard that experiment. Check code generation
and stage access together before changing reuse.

### Unary images and rational map storage (31 December 2026)

Keep the [new exact selections and checked owners](rustdoc-audit.part-6.md#unary-images-and-rational-map-storage-31-december-2026).
They resolve three release probe failures under both policies and
prevent aborts on two allocation refusals. The 12 ordinary cases kept
identical reports, dispatch and heap measurements. Median time changes
across those cases were +2.08% and +2.12% on two CPUs. Investigate warm
map reuse first (+3.96% to +5.28%). The development probe grew by
20,472 bytes across text, data and BSS. The largest new fixture took
512 bisections and 28,408 bytes of peak live heap growth. Revisit batch
sizes and generated code while retaining late denial and retry tests.


### Adaptive root separation and square storage (31 December 2026)

Keep the short initial batches and double subsequent cumulative depths
for rational selections. The [release probes](rustdoc-audit.part-6.md#adaptive-root-separation-and-square-storage-31-december-2026)
separated close radical differences and a nearby Möbius pole in both
policies. The latter took 4,096 bisections and requested 26,601,800
heap bytes cumulatively after warmup. Retain explicit work limits and
review the cost of overshooting the first sufficient depth. The 16
matched binary cases kept dispatch and heap measurements unchanged.
A fixed array removed a 144-byte request and an abort on the square path.
Development probe sizes were unchanged or smaller. Stack and shipped
size remain unmeasured.


### Separating independent algebraic images (30 December 2026)

Keep bounded source refinement and shared pole exclusion. The
[signed grid](rustdoc-audit.part-6.md#separating-independent-algebraic-images-30-december-2026)
gained 316 exact selections in two policies. All 14 zero divisors
remained guarded. The 16 matched probes retained identical allocation
counts, bytes and dispatch. The development probe grew by 8,188 bytes
across text, data and BSS. The new radical differences with upper
bounds 8 and 2²⁰ used 2,920 and 3,352 bytes of peak live heap growth.
Revisit the fixed schedule for close conjugates and wide inputs.
No shipped size or aggregate memory claim follows.


### Domain preflight and representation checks (30 December 2026)

Keep checked traversal and report growth, typed operand failures and
complete predicate receipts. The [release probe](rustdoc-audit.part-6.md#domain-preflight-and-representation-checks-30-december-2026)
completed a previously aborting depth case. Materializing paths only at
checked operands cut requests on the 16-row benchmark from 1,110 to
262. A status now includes the operand when available. The status grew
from 24 to 56 bytes while each enclosing check shrank from 136 to 120.
The development probe grew eight bytes across text, data and BSS.
Revisit repeated evaluation and path bytes for many nested restrictions,
keeping operand order, distinct occurrences and typed errors.

### Typed replay failures and retained evidence (30 December 2026)

Keep the typed cause, checked affine storage and current-row checks.
The [eight-row probe](rustdoc-audit.part-6.md#typed-replay-failures-and-retained-evidence-30-december-2026)
shows why the row names use fixed-length storage. Keeping growable names
cost eight extra bytes per row. Compacting only the symbolic label left
that increase in place. The chosen layout restores the previous row
sizes on this host. A missing binding now takes 25 allocation requests
instead of 61 in point certification. The development probe grew by
4,072 bytes across text, data and BSS. Recheck long batches and masks
where scanning current evidence replaces a constant-time query. Track
unhandled report allocations separately from checked evaluator storage.

### Guarded root equations and borrowed traversal (30 December 2026)

Keep the domain proofs and iterative borrowed walks to prevent false
roots and complete the 2,048-level queries on a 256 KiB thread stack.
The [release probe](rustdoc-audit.part-6.md#guarded-root-equations-and-borrowed-traversal-30-december-2026)
matched 32 unchanged reports and dispatch snapshots. The median of
their timing changes was +4.48%. Shallow point evaluation rose from
153 to 226 ns in the first pass. The 64-level replay added 3,584 bytes
of peak live heap growth. The development binary grew by 36,864 bytes
across text, data and BSS. The new guard checks cost extra work.
Revisit stack initialization and operand moves on short inputs and
repeated proof construction on guarded rows. Keep the failure order,
small-stack completion and exact exclusions as acceptance criteria.

### Sturm isolation and point replay (30 December 2026)

Keep the iterative traversal. Two 256 KiB stack failures now complete.
Across [nine cases per policy](rustdoc-audit.part-6.md#sturm-isolation-and-point-replay-30-december-2026)
the reports and dispatch traces matched. A 64-step refinement reduced
peak live heap growth from 14,960 to 2,096 bytes. Two branching cases
needed one additional 480-byte allocation each. Descartes reflection
saved one 528-byte row at degree ten. Sample median changes ranged
from −5.92% to +2.04%. The development probe grew by 4,100 bytes
across text, data and BSS. Recheck the inline cell and spill capacity
on larger branching workloads alongside expression extraction costs.

### Binary image endpoint ownership (30 December 2026)

Keep the conditional source proof. On the [signed grid](rustdoc-audit.part-6.md#binary-image-endpoint-ownership-30-december-2026)
it corrected two wrong products and resolved 54 nonisolating images.
Five ordinary cases under each policy retained identical reports,
dispatch traces and allocator measurements. Increasing addition with
a competing lower root used one extra certified comparison. Its
sample median rose by 1.13% and 0.82% under the two policies. The
development probe grew by 4,100 bytes across text, data and BSS.
Revisit boundary proofs and nonunit boxes together when extending
binary image selection. No shipped-size or general speed claim.

### Nested Taylor joins (30 December 2026)

Keep iterative queries and last-owner release. The previous implementation
overflowed a 128 KiB native stack in three independent cases. The final
[comparison](rustdoc-audit.part-6.md#nested-taylor-joins-and-fuzz-inputs-30-december-2026)
saved eight retained bytes per measured model. A single generated join
saved five requests and 528 cumulative bytes. Deeper visits need a
fallible stack of suspended queries. Their aggregate memory depends on
the active depth and row widths. Across 35 paired cases the median time
changed by −0.1% under load and −4.5% after compilation. Development
text, data and BSS grew by 8,208 bytes in total. Revisit shared subgraphs
and simultaneous queries when changing the history or entry budget.

### Polynomial histories and local derivatives (30 December 2026)

Keep fallible term tables and history publication, borrowed local
derivatives and shared scalar simplification. Across [35 paired cases](rustdoc-audit.part-6.md#polynomial-histories-and-local-derivatives-30-december-2026)
the first run had a median change of −6.7%. A second run under
load showed substantial timing variability. At order 33, composition
saved 184,520 allocation requests and 644,080 peak bytes. Producing
the second coefficient of a square saved 29 requests with unchanged
peak storage. The development probe grew 8,200 bytes across text, data
and BSS. The derivative probe shrank by the same amount.
Recheck sparse multivariate products and deep joins when
changing term storage or history traversal.

### Taylor projections and bivariate bindings (30 December 2026)

Keep fallible coefficient groups, noise rankings, query rows and graph
bindings. Across [56 paired cases](rustdoc-audit.part-6.md#taylor-projections-and-bivariate-bindings-30-december-2026)
no allocation count or measured peak grew. At order 64 the affine map
saved 7,112 peak bytes. The nested query took 10.2% less time at order
16 and 5.5% more at order one on the repeat run. Compiling 64 quotients
saved four requests and took 3.5% longer. Development text, data and BSS
together shrank 4,112 bytes for the noise example and grew 12 bytes for
the quotient probe. Recheck short joins and small graphs when changing
polynomial construction or table reservations.

### Reachability history and endpoint transport (30 December 2026)

Keep fallible partition and prefix storage and charge nested native
reports to the cover's entry limit. Deferring only upper siblings and
reserving one initial prefix reduced peak storage by 95,919 bytes for
32 stationary leaves. The median time fell 31.4%. With 16 leaves and
16 prefixes per cell the peak fell 32 bytes and the median fell 3.7%.
All [ten paired cases](rustdoc-audit.part-6.md#reachability-history-and-endpoint-transport-30-december-2026)
retained equal dispatch, budget and endpoint records. Development
text, data and BSS together shrank 4,116 bytes for the reachability
example and grew 4,092 bytes for the probe. Recheck longer histories
when changing the reservation strategy or native report layout.

### Taylor model tables and derivative lookups (30 December 2026)

Keep fallible model and recurrence tables, degree ranges and shared
derivative traversal storage. Across [25 paired cases](rustdoc-audit.part-6.md#taylor-model-tables-and-derivative-lookups-30-december-2026)
no allocation count or peak increased. The order-eight bivariate
model saved 1,652 requests and 13,760 peak bytes. Its median time
fell 34.0%. Preparing order four took 17.6% less time. Four-step
sensitivity took 3.3% longer with unchanged allocation counts.
Optimized development examples `taylor_orders` and `flow_sensitivity`
each grew by eight combined text, data and BSS bytes and by 2,808
and 5,200 bytes on disk respectively. Recheck the lookup threshold
with wider fields and the cost of long sensitivity histories.

### Taylor storage and sensitivity (30 December 2026)

Keep the typed storage failures, fallible derivative tables, borrowed
sensitivity iterators and compact signed power-of-two division.
In [18 paired cases](rustdoc-audit.part-6.md#taylor-storage-and-sensitivity-30-december-2026)
request counts and peak live bytes never increased. Preparing order four
saved 3,448 peak bytes but took 15.9% longer by median. Four adaptive
segments saved 300 requests and took 1.4% longer. Deriving sensitivity
over four segments took 36.1% less time. The optimized development example
`taylor_orders` grew by 4,096 combined text, data and BSS bytes and 7,360
bytes on disk. `flow_sensitivity` shrank by 4,108 and 13,120 respectively.
Revisit short derivative lookups and higher-dimensional preparation.

### Chart transport and replay (30 December 2026)

Keep fallible chart and history buffers and compact conversion of exact
dyadic points. In [18 measured cases](rustdoc-audit.part-6.md#chart-transport-and-replay-30-december-2026)
allocation requests and peak live bytes never increased. Eight Taylor QR
windows saved 990 requests and 18,480 requested bytes. Their median time
fell 9.4%. Rounding −3/8 to integer bounds took 204 ns instead of 182 ns
on this host. The optimized development example `coordinates` grew by
4,084 combined text, data and BSS bytes and 3,880 bytes on disk.
Recheck rounded inputs and larger charts before extrapolating these costs.

### Field and evolution storage (30 December 2026)

Keep fallible Hyperdynamics field bindings, chart and clock owners,
evolution records and RK4 buffers. In [30 instrumented cases](rustdoc-audit.part-6.md#field-and-evolution-storage-30-december-2026),
requests and peak live heap bytes never increased. At width 16, building
the field saved 504 peak bytes and the Jacobian saved 1,080. Returning
the failed RK4 request inline removes one allocation but enlarges
`Rk4Failure<16>` from 8 to 1,552 bytes. Its enclosing result stayed at
2,664 bytes. At width zero that result grew from 248 to 280 bytes.
Cloning a failure can copy buffers. Median times on this host varied
from 31.0% less for a width-one invalid request to 9.3% more for the
zero-dimensional image. The optimized development example
`expression_field` shrank by 8,200 combined text, data and BSS bytes
and 12,320 bytes on disk. Recheck larger dimensions, error cloning
and scalar storage separately.

### Expression composition and coordinate storage (30 December 2026)

Keep fallible graph storage through composition, parameter substitution,
coordinate changes, QR, transitions and primitive estimates.
[Paired workloads](rustdoc-audit.part-6.md#expression-composition-and-coordinate-storage-30-december-2026)
on x86-64 Linux showed no increase in requests, peak live bytes or
retained bytes across 29 cases. At width 16, QR saved 528 requests
and 393,760 requested bytes. At width 128, preparing primitive
estimates took 68.8% less time, while estimating took 15.3% longer
and parameter substitution took 22.2% longer. The optimized oscillator
example shrank by 4,080 combined text, data and BSS bytes and 3,136
bytes on disk. Revisit symbol copies and value initialization with
the field consumers. These results describe instrumented development
workloads on one host.

### Expression graph validation (30 December 2026)

Keep fallible graph tables and the single shared definition and
binding allocation. [Graph measurements](rustdoc-audit.part-6.md#expression-graph-validation-30-december-2026)
on x86-64 Linux covered four Horner degrees. The degree-128 graph
saved 8,424 peak live bytes during compilation, 16,552 during
replay and 12,528 during differentiation. Scalar evaluation used
two fewer requests at the same peak. The development oscillator
example saved 12,276 bytes in combined text, data and BSS
and 13,856 bytes on disk in debug builds. In release builds its
combined size stayed flat and the file grew by 1,936 bytes. At
degree 128 the optimized median compile time rose 12.3% while
replay fell 9.6%. Recheck wide binding tables and deeper graphs
when extending storage handling through composition.

### Curve storage and replay (30 December 2026)

Keep fallible range and line staging for typed refusal and retry.
[Range comparisons](rustdoc-audit.part-6.md#curve-storage-and-replay-30-december-2026)
on x86-64 Linux saved 3–6 allocation requests and 64–2,416 peak
live bytes per shared query. Allocation counters matched for 12
line stroke and replay workloads. The development range benchmark
grew by 4,100 bytes in combined text, data and BSS and shrank by
2,368 bytes on disk. The stroke probe grew by 4,096 and 11,024
bytes respectively. Debug range medians rose by 0.4–0.9% on a
shared host. Recheck release timings and memory when extending
fallible storage through solver validation and differentiation.

### Selected sections and vertical products (30 December 2026)

[Query measurements](rustdoc-audit.part-6.md#selected-sections-and-vertical-products-30-december-2026)
on x86-64 Linux cover 12 selected sweep classifications and 12
tensor graph classifications. Borrowing the path controls saved
one 576-byte request per selected cubic query. Keeping the first
height order and disagreement flags saved one eight-byte request
per tensor query. The two instrumented development tests grew by
39,328 and 21,784 bytes respectively, including new regression tests.
The selected cylinder intersection now completes. Exclude the old
failure from cost comparisons. Recheck larger nets and cap tables
when changing projection or admission. These measurements establish
neither peak memory nor elapsed time or shipped size.

### Selected boundary attachments (30 December 2026)

[Open cuts](rustdoc-audit.part-6.md#selected-boundary-attachments-30-december-2026)
share closed-cut record staging and no longer copy a full arena and
its caches before validation. On x86-64 Linux the 20 previously
completed cuts, including native replay and areas, requested
6,664,484 bytes in 22,659 calls, down 159,344 bytes and 1,100 calls.
The four selected-trim runs now complete and requested 1,428,556
bytes in 5,112 calls. Exclude the previous refusals from cost
comparisons. The instrumented test grew from 76,876,680 to
77,351,880 bytes including new tests. Recheck large wire and shell
tables, which coexist with validation storage. No peak memory,
timing or shipped size claim.

### Checked closed cuts (30 December 2026)

[Stage the subdivision](rustdoc-audit.part-6.md#checked-closed-cuts-30-december-2026)
in checked record buffers and borrow the unchanged surfaces and
solids for replay. On x86-64 Linux, 28 cuts with native replay and
volume requested 21,406,920 bytes in 115,083 calls, down 479,488
bytes and 1,328 calls. The 16 unedited controls stayed at 11,696,128
bytes in 59,041 calls. The instrumented development test grew from
81,097,696 to 81,144,928 bytes including new tests. Large shells
still need copies of the face lists and staged records live through
validation. Recheck peak memory for large models. These totals do
not measure peak retention, elapsed time or shipped binary size.

### Surface proof ownership and rim coverage (30 December 2026)

Keep [the two carrier references](rustdoc-audit.part-6.md#surface-proof-ownership-and-rim-coverage-30-december-2026)
to prevent reuse of a proof on a foreign chart. A retained intersection
grew from 1,376 to 1,392 bytes on x86-64 Linux. Its shared immutable
surfaces can now live as long as the trace. Recheck retention for large
tensor nets and high fragment counts. The 36 replay controls requested
29,377,308 bytes in 159,593 calls, up 10,816 bytes and 124 calls.
The four difference runs each required one more certified comparison
to exclude a different rim. Without this latitude check, the candidate
requested 29,537,116 bytes in 161,513 calls. The instrumented development
test binary grew from 80,972,296 to 81,087,280 bytes including new
tests. No peak memory, timing or shipped binary claim.

### Polar regions (30 December 2026)

Keep [subdivided polar replay](rustdoc-audit.part-6.md#polar-regions-30-december-2026).
All 16 completed x86-64 Linux controls matched in geometry, volume,
work, dispatch and allocation requests. Each revision requested
11,696,128 bytes in 59,041 calls. The 20 newly completed cut and replay
runs requested 17,670,364 bytes in 100,428 calls. Grouping adds one
checked face ID per participant before interval ordering. Recheck with
longer chains and mixed chart frames. The instrumented development
test executable grew from 80,939,800 to 80,972,152 bytes including
tests. No timing, peak memory or shipped size claim.

### Spherical latitude edits (30 December 2026)

Keep [repeated latitude cuts and replay](rustdoc-audit.part-6.md#spherical-latitude-edits-30-december-2026).
Across 16 completed x86-64 Linux controls both revisions requested
7,438,624 bytes in 36,331 calls. Models, volume results, solver work
and dispatch counts matched. Each newly completed equator cut through
reload and volume requested 465,073 bytes in 2,453 calls. The instrumented
development test executable grew from 80,748,400 to 80,878,464 bytes
including tests. Ordering multiple bands can take quadratic comparisons
and linear temporary storage. Recheck with longer chains and changes to
chart normalization. No timing, peak memory or shipped size claim.

### Edit revisions (30 December 2026)

Keep [checked replacement lists and contour slot reuse](rustdoc-audit.part-6.md#edit-revisions-30-december-2026).
On x86-64 Linux each of 20 measured edits saved one allocation request.
The wire, face and shell replacements each saved 448 requested bytes,
the solid replacement 576 and the split 480. Serialized models and
solver work matched throughout. All replacement dispatch counts matched.
Split comparisons varied on both revisions with shared vertex search.
The instrumented development executable grew from 102,738,944 to
102,888,296 bytes including new tests. Recheck on changes to the arena
or cache layout. No timing, peak memory or shipped size claim.

### Shared face partition records (30 December 2026)

Keep [checked chain, loop and bridge ownership](rustdoc-audit.part-6.md#shared-face-partition-records-30-december-2026).
A refused record now returns exhaustion and leaves the original face
available for retry. On x86-64 Linux the chain and loop each requested
eight fewer bytes at the same allocation count. Each three-bridge edit
requested 756 fewer bytes in 18 fewer calls. Both operand partitions of
the cylinder–cuboid graph together showed unchanged request traffic.
All 16 paired outputs, predicate traces and work counts matched.
The instrumented development test executable grew from 102,637,992 to
102,686,408 bytes. These measurements exclude timing, peak memory and
shipped size. Recheck when bridge assembly or model ownership changes.

### Selected section charts (30 December 2026)

Keep [native graph restrictions and shared endpoint contacts](rustdoc-audit.part-6.md#selected-section-charts-30-december-2026).
A nonempty contact list costs one additional shared owner on attachment.
Reversal and restriction can then share unchanged lists without copying
their records. In each of four runs, building the cylinder–cuboid
graph, partitioning both operands and serializing the models took
48 fewer allocation requests and 39,456 fewer requested bytes.
Each run used 96 refinements and zero promotions. All 20
comparison records matched in output bytes, dispatch and solver work.
The development executable grew from 102,528,264 to 102,556,440 bytes
on x86-64 Linux. No timing, peak memory or shipped size claim.
A selected graph can still require construction of all profile spans.

### Translated profile sections (30 December 2026)

Keep the [complete transverse clip and checked graph storage](rustdoc-audit.part-6.md#translated-profile-sections-30-december-2026).
A two-span profile can stay clear of the cutting plane even when
its control heights change sign. The clip now returns an empty
section after excluding isolated contacts. All 24 probe traces
and solver counts matched, as did the 20 previously successful
results. Across those 20 calls, serialized geometry and pcurves
matched byte for byte. Both runs made 21,729 allocation requests.
Requested bytes fell from 3,556,584 to 3,550,184, counting each
reallocation at its new size. Three allocation refusals during
graph materialization now return exhaustion. Retrying the same
mapping succeeds.

The common x86-64 Linux development executable decreased from
102,425,872 to 102,404,992 bytes. No shipped size, elapsed time
or peak memory result is inferred from this comparison.

### Single-span NURBS plane sections (30 December 2026)

Keep the [single-span plane solver after a native decline](rustdoc-audit.part-6.md#single-span-nurbs-plane-sections-30-december-2026).
Six formerly unsupported graphs now complete under both outer policies.
The two-arc loop used 109 solver refinements and two promotions.
A strict one-sided hull and a coplanar hull each needed zero of either
unit. All 20 previously successful direct solver observations retained
their outcomes, solver counts and dispatch traces. Refusing the 5,760-byte
crossing output now returns exhaustion and permits retry.

The common x86-64 Linux development test executable grew from
102,404,488 to 102,406,728 bytes. The new public completions have no
successful public baseline for timing. Peak memory and shipped sizes
remain unmeasured.

### Axis factors and root exclusion (30 December 2026)

Keep the [work checks around axis proofs and polynomial GCDs](rustdoc-audit.part-6.md#axis-factors-and-root-exclusion-30-december-2026).
The direct calls previously published 1,020 answers after a stop
in the allocation sweep. Every injected stop now reaches the
caller as budget exhaustion. The same thirteen uninterrupted
workloads used 1,318 ordinary allocations in total on either
revision. All 26 cold and warm reports and dispatch traces matched.

The common development executable grew from 21,148,744 to
21,159,248 bytes on x86-64 Linux. The sweep excludes reallocations.
It measures neither cancellation latency nor peak memory. Runtime
and shipped sizes remain unmeasured.

### Bivariate projection and parameter recovery (30 December 2026)

Keep [degree-aware minors and checked projection storage](rustdoc-audit.part-6.md#bivariate-projection-and-parameter-recovery-30-december-2026).
The old lift used stored padding to set the matrix dimension.
At certified degree one the padded and unpadded cases now each
need 68 ordinary allocations on the warm probe. The three padded
variants previously needed 120, 107 and 105 while producing wrong
or missing maps. These counts measure different outcomes.

Keep the homogeneous equation in one checked grid so each product
updates its destination directly. The 18 unaffected cold and warm
reports and dispatch traces matched. Six refused buffers now return
typed failures. The common development test executable grew from
20,804,304 to 20,818,144 bytes on x86-64 Linux. Runtime, peak
memory and shipped size were not measured.

### Fixed-rank elimination grids (30 December 2026)

Keep the [checked tensor workspaces and work polls](rustdoc-audit.part-6.md#fixed-rank-elimination-grids-30-december-2026).
Five refused allocations aborted the original process. All five now
report storage refusal. Eleven cancellations stopped publication,
including three previously reported as determinant errors. Constraint
normalization reuses its checked copy. Grid and interpolation loops
pay for work checks between samples, rows and Newton orders.

On x86-64 Linux the reports and dispatch counts matched for all
22 uninterrupted cold and warm calls. Reusing the inputs immediately
after the cancellation probe added one first arithmetic observation
on the trivariate norm, from 13 to 14. The exact report matched.
With a common probe the development executable decreased from
20,630,056 to 20,554,280 bytes. Runtime, peak memory and shipped
size were not measured.

### Native univariate elimination stops (30 December 2026)

Keep the [work checks and diagonal observation](rustdoc-audit.part-6.md#native-univariate-elimination-30-december-2026).
Five of six cancelled calls returned values and the sixth nested
the denial in a determinant error. All six now expose the same
first cancellation directly. One observation suffices for all
copies of the scaled integer diagonal. With a four-bit limit,
both encodings of the five-bit diagonal now stop.

On x86-64 Linux the direct reports, work usage and arithmetic
dispatch counts matched on eight input pairs. With a common
probe the development test executable grew from 6,410,912
to 6,418,784 bytes.

Polling adds scope lookups on successful paths and avoids further
elimination after a stop is observed. A single scalar operation
can still allocate and run to completion. No elapsed-time, peak
memory or shipped size measurement was made.

### Ordered-field resultant cancellation (30 December 2026)

Keep the [polls between coefficient calls](rustdoc-audit.part-6.md#ordered-field-resultant-cancellation-30-december-2026).
A field error from a later call could mask cancellation in the direct
engine. An error from the cancelling call itself still propagates.

On x86-64 Linux, six grid pairs exercised both elimination axes,
bounded elimination and formal perturbation. Cancelling separately
at each of 18,367 callback positions, including copies, exposed 440
late calls before the change and zero after. All 440 came from the
direct engine. Each late call refused work on entry. The 24 completed
results, callback counts and arithmetic dispatch traces matched.

The development test executable with the same sweep measured
10,667,752 bytes before and 10,664,024 after. Additional polls cost
work on uninterrupted paths. This comparison establishes where
callbacks stop. It does not measure elapsed-time performance,
peak memory or shipped binary size.

### Ordered-field work denials (30 December 2026)

Keep the [direct query checks](rustdoc-audit.part-6.md#ordered-field-work-denials-30-december-2026).
A stopped request could return an intermediate proof even though
the enclosing work scope withheld its final answer.

On x86-64 Linux, eight queries after cancellation went from 21
coefficient copies and one Sturm preparation to zero of each.
Cancellation in the first sign of the positive square-root isolation
went from 20 copies and one preparation to zero of each. Both
isolation reports withheld all intervals. The uninterrupted direct
queries retained all eight results, 21 copies, one preparation and
the same recorded arithmetic dispatch counts.

The development test executable with the shared trace probe grew
from 6,684,920 to 6,766,336 bytes including the new regressions.
The checks add entry and publication polls. These measurements
establish avoided work on the stopped paths only. Timing, peak
memory and shipped binary size remain unmeasured here.

### Retained query cancellation (30 December 2026)

Keep the [work checks for rational queries](rustdoc-audit.part-6.md#retained-query-cancellation-30-december-2026).
An interrupted copy or promotion could expose a result to the caller
and compute the reflected interval before the caller retried.

On x86-64 Linux the development probe read the field value, copied
the recipe, promoted a singleton and reused a zero-step enclosure.
Four consecutive calls per orientation ran under each policy, strict
first. Without a preceding denial the parent and candidate matched
on all 16 allocation counts, byte totals and dispatch snapshots.
With a denial the candidate reproduced those same measurements.

| Query | Allocation requests | Bytes requested |
| --- | ---: | ---: |
| 1/4 each time | 5 | 368 |
| 3/4 first strict call | 48 | 7,496 |
| 3/4 second strict call | 45 | 4,188 |
| 3/4 remaining calls | 44 | 4,012 |

The parent computed reflected bounds during denied work. Its first
strict retry used 47 requests for 5,656 bytes. The first retry in
each policy skipped two complement operations. The corrected retry
does that work in the permitted scope. These totals exclude setup
and independent value checks. They do not measure time or peak
memory. Revisit polling costs if profiles implicate repeated query
copies or projections.

### Selected polynomial owners (30 December 2026)

Keep [checked selected fields and coordinates](rustdoc-audit.part-6.md#selected-polynomial-owners-30-december-2026).
The allocation count stayed constant on these x86-64 Linux development
probes. Requests for the field owner fell from 232 to 224 bytes and
for the value owner from 72 to 64. Each probe ran three times under
each policy. The table gives totals for one completed call.

| Operation | Requests | Original bytes | Checked bytes |
| --- | ---: | ---: | ---: |
| Wrap a native field with empty source tuple and unit speeds | 1 | 232 | 224 |
| Embed the scalar 2 | 16 | 1,492 | 1,484 |
| Select x³ = 2 in (1, 2), first call | 542 | 49,832 | 49,424 |
| Repeat the selection, each of five calls | 541 | 49,656 | 49,248 |
| Construct the selected generator | 51 | 4,572 | 4,540 |
| Normalize (6, −12) over the native field | 30 | 2,408 | 2,392 |
| Normalize the same pair over the cubic | 69 | 4,396 | 4,356 |

The selection includes cloning the coefficient row. Each scale
measurement resets the input handles. Outside the measurements the
probes check positivity, the cubic residual, both normalized entries
and zero approximate decisions. These totals measure requested bytes.
They do not establish peak memory, time or costs for arbitrary fields.
Revisit polling overhead if profiles implicate same-field lifts or
coefficient copies in completed elimination workloads.

### Recursive quadratic owners (30 December 2026)

Keep [checked shared construction](rustdoc-audit.part-6.md#recursive-quadratic-owners-30-december-2026).
Refusing a native base, extension or coefficient now returns a typed
failure. A work poll on each side of allocation also covers cancellation
during construction. Revisit the polling cost if completed workloads
show a regression in repeated coefficient operations.

On x86-64 Linux, six development runs per operation covered both
policies over an empty source tuple with unit speeds. The base,
extension by √2 and coefficient 0 + 1√2 each required one allocation.
Requested bytes fell from 200 to 192, 40 to 32 and 272 to 264
respectively. Squaring that coefficient used six allocations in both
builds, requesting 736 and 720 bytes in total. Each run checked the
positive sign and the zero residual against the lifted two. These
counts exclude fixture construction and assertions. They measure
neither peak memory nor throughput.

### Quadratic field paths (30 December 2026)

Keep the [separate field queries](rustdoc-audit.part-6.md#quadratic-field-paths-30-december-2026).
Base and depth inspection require no generator buffer. Ordered
replay trades an extra parent walk for a checked exact reservation.
Revisit repeated walks if profiles of completed joins warrant it.

On x86-64 Linux development builds, the original base, depth and path
queries each requested four handle slots at depths one through four,
then four and eight slots at depths five through seven. The revised
base and depth probes saw none of those layouts. For each tested
depth d, the path probe saw only the d-slot layout. Each handle takes
eight bytes. This probe observes layout presence. It does not measure allocation
counts, retained memory or elapsed time. With four generators, refusing
32 bytes previously aborted equivalent-tower embedding. It now reports
storage failure and a retry returns all four correspondences.

### Parallel cusp equations (30 December 2026)

Keep the [checked cusp equations](rustdoc-audit.part-6.md#parallel-cusp-equations-30-december-2026).
A refused residual row now blocks classification and allows retry.
Revisit the table of single-coefficient rows if first-axis lifts
dominate completed workloads.

For the unit left parallel of (t,t²), warm x86-64 Linux development
requests for the first-axis derivative constraint rose from 26 for
2,744 bytes at `87fb3e16a` to 27 for 2,840 bytes. The second axis
fell from 17 for 2,240 bytes to 15 for 2,048 bytes. Both policies
kept the same coefficients, 45 rational multiplications and 41 zero
constructions per constraint. The probe counts temporary allocation
requests and resizes. Peak memory, latency and linked size remain
unmeasured.

### Rational moment storage (30 December 2026)

Keep the [checked rows and pivot reuse](rustdoc-audit.part-6.md#rational-moment-storage-30-december-2026).
A refused coefficient table can now return a storage error and the
original span can be measured again. Revisit the dense solve if large
factor multiplicities dominate completed workloads.

Warm x86-64 Linux development requests for a fourth-power quadratic
integral fell from 56 for 14,256 bytes at `74f5bcb2f` to 40 for
9,936. A repeated quadratic fell from 133 for 24,944 to 120 for
20,480. Both policies retained the measured rational multiplication
counts and certified values. These figures include temporary requests
and resizes. They do not measure peak memory, latency or linked size.

### Rational shifts and square factors (30 December 2026)

Keep the [small-value reuse](rustdoc-audit.part-6.md#rational-shifts-and-square-factors-30-december-2026).
A folded cubic now completes both length queries after each refused
point allocation is retried. Reconsider if the immediate fraction
range or the transient publication rules change.

On x86-64 Linux relative to `42975752a`, the warm development
probe dropped from eight requests for 832 bytes to five for 520
in one subdivision, and from seven for 800 to three for 312 in
the half-prefix. Both policies produced the same figures and
kept the 24 prefix multiplications. The existing slots can fill
earlier and keep results alive for the process lifetime. No slots
were added. Request bytes include temporary allocations and
resizes. Peak memory, elapsed time and shipped sizes are unmeasured.

### Recursive parameter identities (30 December 2026)

Keep the [checked parameter owners](rustdoc-audit.part-6.md#recursive-parameter-identities-30-december-2026).
An affine image can attach evidence to its own fresh record. An input
shared with another handle first detaches the record and retains the
original projection cache. Recheck if these records gain weak owners
or a new cache key.

A Linux x86-64 development probe attached `t = x/2` at `(1,2)` to a
shared projective midpoint, then formed `2−3t`. Both policies recovered
`2−3x/2` and certified `1/2`. Relative to `412485358`, the first measured
call fell from 22 requests for 4,064 bytes to 21 for 3,544. Each of the
next five calls fell from 21 for 3,888 to 20 for 3,368. The figures
count allocations and resizes, including temporary storage. Separate
traces recorded seven exact rational multiplications, zero exact
rational comparisons and no approximation per image on both builds.
No timing, peak memory or shipped size conclusion follows.

### Checked tangent storage (30 December 2026)

Keep the [checked derivative owners and rows](rustdoc-audit.part-6.md#tangent-storage-and-evaluation-guards-30-december-2026).
Refusal now stops publication. Tangent clones only need a strong reference.
Recheck if the cache starts retaining weak references to tangents.

On x86-64 Linux the development probe retained 64 pairs of first and
second derivatives of `(2t,4t)` at independently isolated positive roots
of `2t² = 1`. In each of three batches per revision, live heap requests
fell from 572,800 bytes at `98dede2a9` to 571,776 bytes. Both made
5,696 allocation or resize requests, retained 1,472 blocks, and returned
to the baseline after checking the coordinates and dropping the results.
The 16-byte saving per pair is consistent with removing two weak counts.
The linked probe shrank by 6,120 bytes. Its text fell by 6,120 bytes,
initialized data grew by 1,080 and BSS grew by 952. These figures apply
only to the probe. They do not measure peak use or execution time.

### Stopped sign and tensor queries (30 December 2026)

Keep the [interruption checks](rustdoc-audit.part-6.md#stopped-sign-and-tensor-queries-30-december-2026).
They prevent a stopped query from publishing a cached sign or a mapped
polynomial. The small tensor batch cost about 62 µs more at the median.
Recheck that cost on larger axis slices before changing poll frequency.

Twenty alternating pairs of fresh processes on one pinned CPU compared
`49addb962` with this change at development optimization level 1. Each
process warmed each case once, timed 64 queries into a preallocated vector,
then checked every ordering or coefficient and dropped the results.

| Batch | Median µs | Allocation and resize calls | Live requested bytes at return |
| --- | --- | --- | --- |
| Sign of x/(2+x) after four identity images | 26,219.43 → 26,140.07 | 112,064 → 112,064 | 0 → 0 |
| Slice and reassemble 1+xyz, restrict, densify, substitute and specialize | 753.50 → 815.58 | 2,944 → 2,944 | 64,512 → 64,512 |

The first query uses (x,x²) with x the positive root of 2x² = 1.
The box reverses x and fixes y at 2. Separate substitutions use y = x+1
and z = 2. Both builds returned to the original live byte and block
counts after validation. GNU size reported 15,357,249 → 15,360,933 text
bytes and 15,749,361 → 15,749,365 total bytes for the linked probe.
These observations cover the development binary and these batches only.
They do not measure peak memory or shipped size.

### Selected point replay (30 December 2026)

Keep the [checked point and projection owners](rustdoc-audit.part-6.md#selected-point-replay-30-december-2026).
An interrupted projection must reach the caller even when a joint
expression could describe the same point. Revisit the cost of the affine
rows when measuring a whole chain of transformed chords.

Twenty alternating pairs of fresh processes on one pinned CPU replayed
`(2t², 4t²)/1`. Each process warmed each case once, then cloned and
replayed 256 definitions into a preallocated vector. Every result matched
the expected point by exact coincidence after timing. The columns compare
`7a23caf75` with this change at development optimization level 1.

| Parameter | Median batch time in µs | Allocation and resize calls | Live requested bytes at return |
| --- | --- | --- | --- |
| 1/2 | 377.52 → 331.35 | 1,024 → 1,024 | 26,624 → 26,624 |
| Positive root of 2t² − 1 | 499.81 → 503.03 | 1,536 → 1,536 | 210,944 → 208,896 |

The shared expression retained eight fewer bytes per point. After the
checks and dropping the points, both builds had zero net bytes in the
first case and 384 bytes in three blocks in the second. GNU size reported
15,332,497 → 15,353,689 text bytes and 15,720,689 → 15,745,273 total
bytes for the linked probe. The extra 24,584 bytes cover the entire
change in that development binary. These measurements establish neither
peak memory nor shipped size or a general speed improvement.

### Stationary graph contacts (30 December 2026)

Keep the [direction check](rustdoc-audit.part-6.md#stationary-graph-contacts-30-december-2026).
The old zero determinant could turn a crossing into a certified tangency.
The new proof costs work even at a regular tangency. Revisit whether the
section can reuse a certified nonzero velocity component before constructing
a full tangent. Keep the stationary, endpoint and refusal tests.

Sixteen alternating pairs compared native vertical sections at zero on
the graph `y = x` mapped to `(t^a, t^b)`. Each development process warmed
each case once, then completed 20 intersections including contact publication.
These are batch medians at optimization level 1 on one pinned CPU.

| Powers | Cross sign, parent → current | Time in ms | Allocation and resize calls |
| --- | --- | --- | --- |
| 1, 2 | positive → positive | 3.946 → 4.052 | 11,040 → 11,040 |
| 2, 1 | zero → zero | 4.546 → 6.246 | 11,280 → 19,880 |
| 3, 4 | zero → positive | 4.780 → 8.229 | 11,940 → 30,560 |
| 2, 3 | zero → unknown | 4.619 → 6.582 | 11,561 → 22,301 |
| 5, 6 | zero → positive | 4.950 → 11.023 | 12,700 → 47,240 |

Only the first two rows returned the same signs. Live allocation deltas
matched, one extra block of 176 bytes on the turn and zero elsewhere.
GNU `size` on the development probe showed +27,944 bytes of text and
+28,664 bytes across text, data and BSS. These samples establish neither
peak memory nor shipped size, release throughput or a stress envelope.

### Editor plot coordinates (30 December 2026)

Keep [shared plot coordinates](rustdoc-audit.md#editor-plot-coordinates-30-december-2026)
for extreme bounds. Twelve paired native development runs compared
ordinary headless egui frames with an arc, a square with a hole and
an intersection marker. The larger case adds 31 line layers. All
pairs matched the shape counts and hashes of the paint commands.
The probe includes sampling and frame output through paint commands.
It excludes GPU work and window presentation.

| Layers | Median µs, parent → current | Allocator calls | Bytes requested | Extra live bytes at peak |
| --- | --- | --- | --- | --- |
| 3 | 578 → 584 | 287 → 288 | 116,750 → 116,651 | 58,773 → 58,708 |
| 34 | 819 → 804 | 912 → 855 | 602,992 → 601,940 | 525,198 → 523,074 |

The initial implementation staged layers inline and requested
620,324 bytes in the larger case. Reserving the contour count and
transferring boxes directly to egui avoided that growth. The final
native probe was 1,728 bytes smaller than the parent. All timed
loops ended with zero net additional bytes. These comparisons use
optimized UI code, debug dependencies and allocator instrumentation.
Small timing differences do not establish a speed change.

Separate live edits on a two-vertex wire took 3.26 µs for a line
and 31.74 µs for a half-unit bulge, with eight and eleven allocations
respectively. Both revisions already validate incident segments.
Revisit the extra small-frame allocation, repeated arc validation
and mixed-scale rendering at phase close.

### Editor drag (30 December 2026)

Keep [incident handle edits](rustdoc-audit.md#editor-drag-30-december-2026).
Twelve paired native runs moved one joint on a closed wire of
256 lines. Median time for lookup fell from 22.84 to 0.17 µs,
iteration from 23.67 to 2.59 µs and a draft edit from 38.23 to
0.29 µs. All three now avoid heap allocation on this input.
The table still collects one snapshot per frame.

A live edit validates both incident segments. It took 14.74 µs
and 28 allocations against 37.85 µs and 513 allocations for
the unchecked edit. Additional peak live bytes rose from 48
to 1,296. Both versions produced identical wire JSON and
retained zero additional bytes. The native development probe
grew by 15,992 bytes. These measurements use optimized UI code,
debug dependencies and an instrumented allocator. They exclude
rendering, hit testing and later operations. Recheck short wires
and expensive arcs at phase close, where validation may dominate.

### Editor admission (30 December 2026)

Keep [transactional wire admission](rustdoc-audit.md#editor-admission-30-december-2026).
Twelve paired native development runs compared the same default
scenes and the same two-wire JSON. Direct decoding with exact wire
checks took a median 508 µs against 260 µs. Peak additional live
bytes fell from 59,594 to 16,824, and allocation calls from 453 to
402. Preparing all tabs for sharing took 2.31 ms and 2,087 calls
against 2.41 µs and 20 calls for unchecked cloning. These measurements
exclude JSON compression, URL assembly and browser interaction.

Opening the built-in scenes took 511 ms against 528 ms and restoring
from JSON took 513 ms against 521 ms. Both include the expensive
corner fixtures. Across pairs, additional live bytes at the restore
peak ranged from 1,061,785 to 1,062,329 against 1,096,894 to
1,097,630. The development probe grew by 99,024 bytes. All pairs
reproduced the same scene JSON. The probes used optimized editor
code with debug dependencies, and the parent omitted the new
checks. No shipped size or general speedup claim follows. Revisit
the cost of repeated exact validation on larger inputs at phase
close, including whether a validated draft can safely reuse proofs.

### Editor weights (30 December 2026)

Keep [joint rational weight projection](rustdoc-audit.md#editor-weights-30-december-2026).
In twelve alternating release pairs the warmed display conversion
of `(1, 2, 1)` took a median 52 ns against 31 ns for independent
scalar conversion. For `(1, −1/4, 1)` the two chart checks brought
the time to 962 ns against 31 ns. Neither case allocated.
With common scales of 2⁻¹²⁰⁰ and 2¹²⁰⁰ the new path produced
`(0.5, 1, 0.5)` in 1.66 and 1.61 µs. Each required ten allocations
requesting 1,328 bytes with 768 additional live bytes at peak and
none retained. The parent produced all zeros or failed on overflow.

The baseline applies the previous scalar calls in the same release
probe. It omits chart checks. These figures exclude path construction,
sampling, the renderer and shipped images. At phase close revisit
reuse of the source denominator proof for exactly representable
mixed weights, including the cost of proving lossless conversion.

### Circular display controls (30 December 2026)

Keep [source-based arc projection](rustdoc-audit.md#circular-display-controls-30-december-2026).
In twelve alternating release pairs the old coordinate and angle
estimate took 74 ns per warmed unit quarter turn, the new dyadic
route 163 ns. Both made zero allocator calls. The intermediate
algebraic implementation took 9.35 µs and 26 calls on that fixture.
The final major sweep took 163 ns against 83 ns, the semicircle
78 ns against 74 ns and the retained coefficient 24 ns against 12 ns.
Recovery of `7/11` from a non-dyadic center cost 3.20 µs and six
allocator calls requesting 624 bytes against 135 ns and no calls.
The old estimator can select the wrong sweep on translated fixtures.

Adding the dyadic route to the algebraic implementation grew the
development probe by 2,472 bytes and the release rlib by 1,976 bytes.
These measurements cover the display coefficient in isolation. They
exclude cold support validation, further sampling, drawing and shipped
images. Revisit non-dyadic recovery and repeated projection costs on
generated offset paths at phase close.

### Symbolic binary32 narrowing (30 December 2026)

Keep [source-based narrowing](rustdoc-audit.md#symbolic-binary32-narrowing-30-december-2026).
The previous fast path could change overflow to a finite result after a
binary64 read. In twelve alternating release pairs, repeated binary32
reads after binary64 took a median 16.5 ns for `1/3`, 21 ns for pi and
39 ns for `13*pi`, previously 15.5, 15.8 and 15.8 ns. The scaled
interval filter avoided the 1.23 µs and five allocations seen with
unconditional symbolic reevaluation. When the filter declined,
`sin(9)` and `sqrt(2)` took 325 and 214 ns, up from 15.8 ns each.
All six final warmed cases including `exp(1)` had zero allocator calls.

The development probe grew 1,056 bytes and the release rlib shrank
1,698 bytes. Neither measures a shipped image. Revisit mixed-width
costs and filter coverage at phase close, especially for graphics
rows with radicals and trigonometric coordinates.

### Explicit binary projections (30 December 2026)

Keep [explicit float projection](rustdoc-audit.md#explicit-binary-projections-30-december-2026).
In twelve alternating pairs of release probes the checked binary32
conversion of `1/3` took a median 153 ns with no allocator calls. Cloning
and consuming the value previously took 779 ns and two calls. For pi
the checked binary32 call took 2.39 µs and six calls against 446 ns
and none. Checked binary64 sine took 2.62 µs and twelve calls against
310 ns and none. The new symbolic calls prove the rounding, a stronger
requirement. Display callers can still use a warmed lossy binary64
projection, which stayed allocation-free in all four samples.

All five quantile constructions kept their serialized graphs and
quantile dispatch rows. For `3/4`, median construction fell from
3.76 to 1.29 µs and requested bytes from 488 to 200. For `pi/4`,
median construction measured 19.65 and 18.57 µs with 40 and 38
allocator calls. These measurements exclude evaluation of the resulting
quantile. The development probe grew 16,144 bytes while the release
rlib shrank 11,904 bytes. No shipped size comparison. Revisit the
cost of enclosure agreement on repeated symbolic projections at phase close.
### Checked decimal storage (30 December 2026)

Keep [checked digit storage](rustdoc-audit.md#checked-decimal-storage-30-december-2026).
Eight previously fatal allocation refusals now leave the exact requested
text available. Refusing the output or the divisor table returns a typed
failure. Big-integer limb allocation remains a separate risk.

Twelve alternating release pairs on one CPU produced identical strings
for 21 cases. Median scientific formatting time for `1/8` at six places
fell from 493 to 259 ns, with five allocator calls down to one. For
`1/3` fixed at 4,096 places the median fell from 161 to 108 µs, calls
from 253 to 142 and peak additional live requests from 23,144 to
20,491 bytes. The 1,200-digit all-nines numerator divided by seven
took 35.66 and 18.43 µs at 50 fixed places, requesting 15,803 and
9,356 bytes respectively.

Short fixed outputs cost more in these samples. The six-place eighth
rose from 148 to 165 ns with the same single nine-byte request.
Three-place fixed rounding of `9.9999` rose from 140 to 157 ns and
twelve-place fixed pi from 2.68 to 2.85 µs. Revisit short fixed calls
at phase close. The development probe shrank by 3,152 bytes and the
release rlib by 6,516 bytes. Shipped image size, stack high water and
application throughput remain unmeasured.

### Scalar projection and rounding stops (30 December 2026)

Keep [the range checks and cancellation handling](rustdoc-audit.md#scalar-projection-and-rounding-stops-30-december-2026).
In twelve alternating release pairs on one CPU, constructing and
displaying `2^1023 * exp(-746)` took a median 24.62 µs with 77 allocator
calls and 5,216 bytes requested per operation. The old 13.48 µs path
requested 4,752 bytes in 62 calls and returned zero. Only the new path
agreed with the MPFR bounds. Revisit the cost of folding extreme scales
at phase close. Any faster path must preserve both signs and the full
range of the final product.

Cached binary64 sine reads measured 6.15 and 5.84 ns before and after,
binary32 reads 15.25 and 15.96 ns. Both remained allocation-free. The
checked pi projection kept its 12 calls and 896 requested bytes. The
development probe grew by 1,776 bytes and the release Hyperreal rlib by
46 bytes. Neither measures a linked distribution. These observations
include allocator instrumentation and concurrent build load.

### Graphics cancellation and cache ownership (30 December 2026)

Keep [checked graphics owners and signal handling](rustdoc-audit.md#graphics-cancellation-and-cache-ownership-30-december-2026).
The fixed FIFO avoids the refused cache box and vector. In the Linux
release probe its thread-local symbol grew from 40 to 336 bytes. A full
cache retains up to eight sources and outputs. This is a trade for
inline slots even on threads with no exports. The C shared library grew
by 21,336 bytes and the static archive by 9,690 bytes with 64 codegen
units. The development probe grew by 12,584 bytes.

Sixteen alternating process groups on one CPU each measured 200 calls
per case. For identical indexed cubes, hits remained allocation-free.
Median hit times went from 48 to 34 ns for binary64 and 47.5 to 36 ns
for native rows. Cycling sixteen source identities forced misses. Each
miss used five allocations instead of six and requested 32 fewer bytes.
Median miss time rose from 22.23 to 23.63 µs for binary64 and 25.20
to 26.97 µs for native rows. Without inlining the two signal accessors,
binary64 misses took 25.60 µs. The original candidate stored an extra
adapter key and had slower hits. Recheck cold symbolic meshes and
many-thread workloads at phase close. No speed claim for custom or
signal-bearing sources, which now bypass retention.

### ABI ownership and guarded display rounding (30 December 2026)

Keep [checked publication and shared conversion](rustdoc-audit.md#abi-ownership-and-guarded-display-rounding-30-december-2026).
Refusing a handle now leaves the caller free to retry. In six alternating
release pairs on one CPU, each averaging 200 warmed operations, allocating
and freeing ABI zero took one allocation instead of two. Exporting an
indexed cube used two allocations instead of five. Requested bytes fell
from 2,064 to 1,296 for native rows and 624 to 336 for binary64. Warm
graphics cache hits remained allocation-free. The Linux shared library
shrank by 61,480 bytes and the static archive by 310,102 bytes. These
measurements cover the combined change with 64 release codegen units.

Guarded rounding restored agreement on the 48,384-corner sphere. Creating
and projecting `sin(9)` to binary64 used 40 allocations instead of 35 and
2,296 requested bytes instead of 2,192. Median time rose from 22.16 to
23.42 µs for this corrected result. No general throughput or rounding
guarantee follows. Recheck colder meshes, symbolic projections and
unchecked cache costs at phase close.

### PCB profile storage (30 December 2026)

Keep the [checked projection and placement tables](rustdoc-audit.md#pcb-profile-storage-30-december-2026).
Five refused allocations previously aborted. The new path reports
storage failures and preserves a courtyard union blocker through DRC.

Six alternating process pairs each measured 20 warm operations on one
CPU. For a strict 31-vertex placement, requested bytes per call fell
from 12,896 to 9,424 and calls from 95 to 63. Median time fell from
29.70 to 26.35 µs. On both policies an eight-point stroke saved 12,576
bytes per call and the collapsed-miter retry saved 15,440. Stroke and
retry medians moved in both directions within 0.5%. Peak requested
growth fell by 6,144 and 400 bytes respectively. The development probe
shrank by 24,304 bytes. No shipped size or general timing claim. Recheck
on mixed routes, larger boards and colder caches at phase close.

### Shared mesh rows (30 December 2026)

Keep the [row owner](rustdoc-audit.md#shared-mesh-rows-30-december-2026).
The 64 MiB WASM fixture now imports 3,145,728 faces and reports both
refused index exports. The linked module shrank by 5,934 bytes. Development
executables changed by +3,280 bytes for the Hypermesh benchmark and
−1,400 for successive operations.

With one boxed native mesh, peak requested heap on that input fell
from 150,995,120 to 75,497,808 bytes. Live storage after construction
matched. Two weak handles alone retained 64 bytes even for empty tables
(previously 32 empty or 75,497,648 at that face count). Copy-on-write
with a strong clone cost one extra allocation on the 31/79 fixture.
Spare capacity can require resizing. The 48 square drill steps including
interchange allocated 1,259,216 fewer bytes with 17 extra calls and
64 more bytes at the largest step start. Peak growth matched.
Across twelve alternating pairs pinned to one CPU, median step totals
changed from 328.508 to 328.677 ms for those drills and 56.403 to
56.290 ms for 16 cube unions. Both ranges overlapped. Recheck allocation
counts, small meshes and timings at phase close. Shared headers and
scalar allocations remain outside checked row reservation.

### Checked indexed mesh arrays (30 December 2026)

Keep the [array changes](rustdoc-audit.md#indexed-mesh-arrays-and-planar-triangulation-30-december-2026).
Borrowing typed views removes two generated input copies. Single-channel
exports now materialize one table and smooth normals no longer need an
incident-count table. Two oversized imports now report refused storage
under a 64 MiB WASM limit. Final shared mesh storage can still trap
on a smaller input. Compared with `74455a200` under the same wasm
profile and wasm-bindgen 0.2.126 Node target, the linked module grew
4,021 bytes to 14,541,817 bytes. JS grew 1,326 bytes and the main
declarations grew 856 bytes. For 512 vertices and 510 faces the
observed median import increased from 167 to 220 µs. Position-only
export fell from 1,603 to 39 µs, index-only from 1,461 to 18 µs
and all three channels from 1,460 to 1,307 µs. These are warm Node
samples under concurrent builds, seven batches of six calls per
operation. Revisit per-element host reads and the second allocation
for shared native rows under isolated timing and memory measurement.

### Checked profile and sweep import (30 December 2026)

Keep the [profile and sweep changes](rustdoc-audit.md#profile-storage-and-sweep-handles-30-december-2026).
With the same wasm profile and wasm-bindgen 0.2.126 Node target,
replacing the serde profile adapter and automatic handle conversion
with checked imports reduced the linked module from 14,554,370 to
14,537,796 bytes and JS from 117,044 to 114,093 bytes relative to
`1bceba6d0`. The main declarations grew by 935 bytes for typed records
and documentation. Under a 64 MiB linear memory ceiling, the large ring
and sweep probes now report refused allocation and allow retry. This
comparison covers the combined change. It establishes no throughput
or peak memory advantage. Recheck storage and linked size when extending
the same handling to display buffers.

### Raster trace receipts and checked workspaces (30 December 2026)

Keep the [raster import changes](rustdoc-audit.md#raster-tracing-and-cell-ownership-30-december-2026).
On x86-64 Linux the first refused edge allocation aborted the
parent `8e4c71056`. Checked growth, a sorted outgoing index and
one reusable corner buffer give typed failures and preserve
the selected cell model. Independent line endpoints keep the
native graph stable. The rejected shared endpoint candidate
changed replay bytes and dispatch counts.

| Strict harness side | Fresh requests before / after | Resizes | Requested bytes | Peak live increase |
| --- | ---: | ---: | ---: | ---: |
| 8 | 4,177 / 4,132 | 51 / 47 | 575,274 / 571,194 | 108,200 / 107,176 |
| 32 | 86,700 / 86,120 | 193 / 158 | 12,710,047 / 12,651,135 | 2,334,364 / 2,317,980 |

One warm-up preceded each measured construction, bounds
query and drop. Net retained deltas were unchanged at zero
and 1,912 bytes respectively. These are allocator requests,
excluding internal resize workspace and allocator metadata.
Twelve alternating process pairs per side timed ten warm
iterations each. Median times were 0.952 / 0.947 ms and
21.870 / 21.743 ms with overlapping ranges.

The four library sources shrank by 20 lines. The native release
development harness grew 16,552 file bytes including 10,876
bytes of text. No shipped size, instruction or speed claim.
Recheck sparse and high-perimeter rasters when revisiting
arrangement storage or point-owner serialization.

### Weighted tangent signs (29 December 2026)

Keep [checked direction and projection proofs](rustdoc-audit.md#weighted-tangent-signs-29-december-2026).
On x86-64 Linux at `2266ecd73`, the first dot query on (1,8)
and (2,3) normalized both chords. With rational weights the
common positive scale cancels. A separate vector regression
found nine requests totaling 1,080 bytes after work refusal.
Admitting the chord before rotating or weighting the vector
eliminates all nine. The two vector signs also need no requests
on the successful retry.

| Optimized strict probe | First requests before | Second requests before | After, first / second |
| --- | ---: | ---: | ---: |
| Dot | 34 | 17 | 0 / 0 |
| Weighted cancellation | 28 | 17 | 0 / 0 |
| Projection | 12 | 1 | 0 / 0 |
| Cardinal partner turn | 8 | 0 | 0 / 0 |
| Oblique partner turn | 0 | 0 | 0 / 0 |
| Explicit unit vector | 8 | 0 | 8 / 0 |

Each pair of calls shares a fresh chord. The probe compared
the parent with the direction changes before the vector caller
fix. The second policy loop shared scalar cache state. It also
reached zero requests for all five sign queries. The first unit
query in each loop still requested 976 bytes. The committed
tests pin zero requests for the selected direct and vector
queries. Recheck storage when expanding the coefficient domain.

The final six-cut driver retained the same 15,158 requests
and 3,220,915 requested bytes. Its development image grew by
5,672 text and 2,528 BSS bytes with data unchanged. Shipped
images were outside this check. Four alternating 120-pair
series on CPU 4 gave paired median changes of −0.946% and
−0.732% during builds, then −0.066% and −0.074% after them.
The quiet series give no evidence of a material speed change.
The cut snapshots including traces agreed under both policies.

### Rational chord directions (29 December 2026)

Keep [the retained rational direction](rustdoc-audit.md#rational-chord-directions-29-december-2026).
On x86-64 Linux at `c467dbbac`, the exterior supporting-line
crossing at each of slopes ±8 aborted on 26 cold and 25 warm
individual allocation refusals. The new definition replay has
six requests in either state. Each refusal yields a typed storage
error. Exact coordinate comparisons avoid squared lengths. Two
retained endpoints supply direction until a metric query needs
the unit vector. Recheck cache lifetime and metric costs when
extending fallible arithmetic to private scalar storage.

| Warm isolated slope-8 round trip under either policy | Before | After |
| --- | ---: | ---: |
| Allocation requests | 770 | 696 |
| Requested bytes | 63,536 | 54,112 |
| Peak additional bytes | 20,032 | 12,272 |
| Additional bytes retained after drop | 0 | 0 |

Each policy ran 128 iterations with construction, definition
export and replay, and two point checks. Allocation totals for
reflection, axial, diagonal and slope-3 controls stayed fixed.
Over twelve complete six-cut runs per policy, peak live bytes
fell from 321,118 to 320,214 and final live bytes from 106,660
to 106,452. The first run requested 4,030,810 bytes across 16,349
allocations, down 1,056 bytes and six requests. The release
development driver gained 9,784 text and 136 data bytes and
lost 1,736 BSS bytes. Shipped images were outside this check.

Four alternating 120-pair series on CPU 4 gave median time changes
of −0.324%, −0.204%, −0.135% and −0.116%. These small differences
do not resolve the earlier throughput question. Exact cut results
and receipts matched. The changed predicate dispatch is recorded
in the [caller notes](../MIGRATIONS.md#trace-rational-line-decisions-directly-2026-12-29)
and pinned in the regression tests.

### Transient integer publication (29 December 2026)

Keep [integer publication for directed chord differences](rustdoc-audit.md#transient-integer-publication-29-december-2026).
On x86-64 Linux at `9ffefd016`, refusing allocations one at a time
aborted 20 cold and 20 warm processes across slopes ±1 through ±7.
The updated replay survived every refusal in that range. At ±8,
26 cold and 25 warm refusals per slope still abort. The fixed table
keeps its existing capacity. Reuse-only callers can leave slots cold.

| Isolated slope-3 round trip under either policy | Before | After |
| --- | ---: | ---: |
| Allocation requests | 700 | 696 |
| Requested bytes | 54,528 | 54,112 |
| Peak additional bytes | 12,272 | 12,272 |
| Additional bytes retained after drop | 0 | 0 |

Each measurement covers 128 warm round trips per policy. A round
trip constructs the crossing, exports and replays its definition
and checks both points. Earlier fixtures that publish −2 mask
the savings. The mixed sequence matched on both revisions.

Six successive cuts still made 15,164 requests for 3,221,971 bytes.
Complete lifetime measurements over 12 chains under each policy
matched, including the maximum live count of 321,118 bytes and
106,660 bytes live after the final drop. The development benchmark
gained 388 text and 8 data bytes and lost 416 BSS bytes. Four
alternating series of 120 pairs on one CPU gave median time
changes of −0.386%, −0.361%, −0.296% and −0.299%. The first two
overlapped builds. These small changes do not establish a speedup
or recovery of the earlier cut regression.

### Oblique line tangents (29 December 2026)

Keep [deferred rational radicals for unit directions](rustdoc-audit.md#oblique-line-tangents-29-december-2026).
On x86-64 Linux at `66f5bc340`, single-request refusals aborted ten
cold and four warm replays of the intersection at (2,2). The new
replay survives every refusal in that fixture. Deferring construction
alone moved failures to cloning. Preserving the empty graph on clones
alone still left graph construction in sign and comparison queries.
Both changes need the direct bound calculation.

| Measured operation | Before | After |
| --- | ---: | ---: |
| Cold requests for one intersection | 24 | 11 |
| Warm requests for one intersection | 10 | 6 |
| Warm requests for definition replay and two point checks | 646 | 638 |
| Requested bytes for that round trip | 52,352 | 51,776 |
| Peak additional bytes in the round trip probe | 12,848 | 12,272 |
| Requests inside six successive cuts | 15,168 | 15,164 |
| Requested bytes inside those cuts | 3,222,387 | 3,221,971 |

Both predicate policies certified the same crossing. The complete
six-cut lifetime retained 208 fewer bytes after each of 12 runs.
The cut benchmark was slower. Four alternating series of 120 pairs
gave median paired changes of +2.93%, +1.87%, +1.36% and +1.24%.
The last two followed the concurrent release builds. The development
benchmark grew by 23,620 text bytes, 16 data bytes and 944 BSS bytes.
This change restores failure handling on the replay fixture. Revisit
the time cost with the next scalar dispatch change. Measure repeated
enclosures separately because temporary graphs can be rebuilt.

### Unit arithmetic and exact spline edits (29 December 2026)

Keep [direct complements and scoped knot differences](rustdoc-audit.md#unit-arithmetic-and-exact-spline-edits-29-december-2026).
On `58a22b352` ten refusals aborted the uniform quadratic probe
in both cold and warm sweeps. Rejected ordinary subtraction for
the inverse blend because it retained an extra 176-byte cache.
Borrowing every permanent predecessor also left 176 more bytes
live after the first six-cut chain and 72 more on later chains.
Only transient subtraction borrows predecessors.

On x86-64 Linux, clamping and elevating both charts, reversing
and reflecting a second quadratic, inserting, splitting and
evaluating its jets saved the following storage per warm chain.

| Policy | Requests before and after | Requested bytes before and after | Median paired time changes |
| --- | --- | --- | --- |
| STRICT | 229 → 219 | 75,240 → 74,200 | −1.30%, −0.77% |
| APPROXIMATE_512 | 246 → 235 | 81,008 → 79,864 | −1.50%, −1.27% |

All 40 peak and post-drop live samples matched the parent. In two
series of 40 pairs per policy the line chain took 2.15–3.02% less
time with identical storage. Each timing sample ran 20 chains.
The six successive cuts saved 14 requests and 1,744 requested
bytes across the measured steps. Including construction, exact
volume checks and cleanup, the first chain saved 1,152 peak bytes
with equal retention. Over 12 repetitions per policy the highest
live reading fell from 322,510 to 321,326 bytes and the final
reading from 106,900 to 106,868. Four series of 120 pairs took
0.92–1.33% less time. Two quieter repeats took 0.38% and 0.35%
less time. These are allocator readings and local timings.

All 20 scalar allocation profiles matched. Five Criterion estimates
ranged from −0.85% to +40.92% under concurrent load. Two quieter
repeats ranged from −0.29% to +1.00%, with multiplication up 1.00%
both times. Recheck that cost and the cold private fallback at
the next review. Development text grew by 304 bytes for each
scalar binary, 848 for successive cuts and 29,968 for each spline
probe. Shipped sizes and stack were unmeasured.

### Signed small fractions and cold negation (29 December 2026)

Keep [the signed pool lookup](rustdoc-audit.md#signed-small-fractions-and-cold-negation-29-december-2026).
On `1bc9ded87` the first negation of 7/11 and midpoint subdivision
of a translated line aborted when their negative owners were refused.
The inline fraction bound of 20 fits the existing static storage
budget. Revisit lookup cost and the remaining private allocations
before expanding that bound. Cold 31/29 still requires storage.

On x86-64 Linux, compact boxed slots cut total static table space
from 180,928 to 175,520 bytes. At 64 iterations the exponential
profile saved two requests and 280 bytes requested, peak and retained.
The other 19 profiles matched. Development text grew 152 bytes for
the profile, 140 for the scalar bench and 132 for successive cuts.
Shipped sizes were not measured.

Cold strict line composition saved five requests and 648 bytes
requested, peak and retained. Warm cost stayed at 47 requests
and 9,160 bytes. Two series of 40 pairs per policy showed median
paired times down 1.55% and 1.30% under `STRICT`, and 1.00% and
1.05% under `APPROXIMATE_512`. Six successive cuts saved 249 requests
and 30,088 requested bytes but took 0.94% and 0.88% longer in two
120-pair series. Two repeats with reversed starting order showed
0.88% and 0.80% increases. Five scalar Criterion estimates varied
from −20.40% to +7.57% under concurrent load. Two further runs in
opposite orders ranged from −0.97% to +0.84%.

### Parallel fidelity and mapped line owners (29 December 2026)

**Keep for explicit failure.** Against `363fec4dd`, the shared
construction, selected source, per-span receipt and each edit
can report refused storage. The selected source uses one concrete
construction handle. Field checks at that boundary keep the public
carriers usable at the compiler's default recursion limit. Refusal
of line endpoints and retained support points now propagates through
the same geometry operations. The ordered map query is fallible.

On x86-64 Linux, generate the unit left parallel of (0,0)–(4,0),
reverse, evaluate and split at 1/2, reflect one half, check the
second reversal and read the reference maps. Both policies retained
the exact endpoints, certification, rational statistics and all 58
dispatch rows across the two runs. Warm allocation calls stayed at
47 per chain. Requested bytes fell from 9,224 to 9,160 and peak
live growth from 8,536 to 8,472 bytes. Neither revision retained
additional bytes after a warm chain. In four alternating batches
of 40 pairs of 20 chains, median paired time increased by 1.28–1.98%
under strict predicates and 1.23–1.72% under the
512-bit approximate policy. Revisit the cost of retaining a
parent edit during subdivision when addressing the cold scalar
allocation in line validation.

The six successive solid cuts kept identical snapshots on both
policies. Each chain requested 3,254,219 bytes over 15,431 calls.
In four batches of 120 pairs, the median paired time fell by
0.475–0.556%. The development benchmark's text grew 1,708 bytes
and its text, data and BSS total fell four bytes. These local
samples establish neither a general speedup nor a shipped size
bound. See the [audit](rustdoc-audit.part-6.md#parallel-fidelity-and-mapped-line-owners-29-december-2026)
for coverage and the outstanding cold allocation.

### Native curve owners and similarity maps (29 December 2026)

**Keep for explicit failure.** Relative to `7827a3a67`, native
chart and curve refusal now reach the caller. The composed image
map uses the same fallible shared storage without a weak count.
On x86-64 its allocation fell from 360 to 352 bytes. After warmup,
wrapping the line (0,0)–(4,2), reversing, evaluating at 1/2,
splitting, reflecting one piece and checking the endpoints and
second reversal took 28 requests on both revisions. Requested
bytes fell from 5,632 to 5,624 and peak live growth from 5,112
to 5,104. Both retained zero additional bytes after drop.
The first strict sample also saved eight requested and peak bytes.

Four alternating paired timing series used 40 pairs of 20 line
chains or 120 pairs of six successive profile cuts per column.
Values are median paired elapsed time changes. Concurrent builds
affected absolute times, especially the fourth cut series.

| Completed workload | A | B | C | D |
| --- | ---: | ---: | ---: | ---: |
| Line chain, strict | +5.72% | +7.27% | +6.69% | +6.39% |
| Line chain, approximate policy | +5.62% | +5.83% | +5.58% | +5.47% |
| Six cuts | +0.94% | +1.26% | +1.06% | +0.92% |

All six cuts remained certified with 15,431 requests and
3,254,219 bytes per chain. The development executable text
grew by 468 bytes for the line chain and 1,256 for the cuts.
Shipped sizes were not measured. Revisit native wrapping and
image map traffic together at the next phase close. Preserve
typed refusal, chart identity and replay on any faster path.
See the [audit and evidence](rustdoc-audit.part-6.md#native-curve-owners-and-similarity-maps-29-december-2026).

### Analytic parallel owners (29 December 2026)

Keep [fallible parallel construction](rustdoc-audit.md#analytic-parallel-owners-29-december-2026).
Refusing either shared record used to abort cubic reversal. On
x86-64 Linux against `b21339e09`, a fresh source and signed offset
still requested 376 bytes. The source fell from 288 to 280 bytes
and the offset rose from 88 to 96. Each additional distance on
that source therefore costs eight extra bytes. A circle equation
cache lazily shares an identity token with its target. The token
requires a separate allocation but lets a dead target's entire
record be freed. Revisit this cost on models with many distances
or many circle contacts.

In 40 lifetime samples of cubic construction, reversal, evaluation,
subdivision and reflection, requests, bytes, peaks and post-drop
live bytes matched in every pair. Steady chains used 95 requests,
13,272 requested bytes and 8,288 bytes of peak growth. This fixture
does not populate the circle cache. Both policies produced
certified results.

Median paired time changes across four series of 40 alternating
pairs on one core follow. The offset bench uses strict predicates
and the PH loop includes repeated access to the same parallel.

| Completed workload | A | B | C | D |
| --- | ---: | ---: | ---: | ---: |
| Cubic chain, strict | +2.61% | +2.04% | +2.40% | +2.44% |
| Cubic chain, approximate policy | +1.45% | +1.24% | +1.57% | +1.37% |
| Construction | −7.79% | −7.93% | −8.01% | −7.80% |
| Evaluation | −1.56% | −2.68% | −1.89% | −2.12% |
| PH offset | +3.12% | +2.01% | +0.62% | +2.84% |
| Similarity | +1.91% | +1.97% | +1.84% | +1.42% |

Six successive cuts matched allocation counts and bytes with
paired time changes of −0.327%, −0.258%, −0.360% and −0.281%
over four 120-pair series. Concurrent builds affected timing.
Development text grew by 1,636 bytes for the offset bench,
3,216 for the composition probe and 4,504 for successive cuts.
Shipped sizes were not measured.

### Signed units and small rational owners (29 December 2026)

Keep [static signed units and inline pool entries](rustdoc-audit.md#signed-units-and-small-rational-owners-29-december-2026).
The first negative unit and four cold spline requests used to abort
under allocation refusal. Revisit the cost of discriminating static
borrows from dynamic owners when addressing the remaining scalar
allocations. Keep the one-word handle and check weak expiration and
exclusive mutation again if that representation changes.

On x86-64 Linux against `0070734f9`, the small pool tables fell from
193,536 to 180,928 bytes, excluding heap payloads and the three
identities. At 64 iterations, two of 20 allocation profiles (`PiPow`
and `PiExp`) each saved one request and 104 bytes requested, peak
and retained. The other rows matched. Six successive cuts saved 47
requests and 8,888 requested bytes. Median paired time fell by
1.101% and 1.033% across two series of 120 pairs.

Scalar costs varied. Across 40 pairs per subtraction case, median
paired times rose 1.51% to 8.45%. Across 18 Criterion rows the first
run under concurrent load ranged from −38.51% to +64.06%. Two
repeats in opposite orders put owned rational addition at +8.85%
and +8.92%, subtraction at +9.85% and +9.80%, and borrowed
multiplication at −10.06% and −10.19%. Development text grew
22,044 bytes for the scalar driver, 23,664 for the arithmetic bench
and 183,624 for successive cuts. Shipped sizes were not measured.

### Control reversal and native publication (29 December 2026)

Keep [checked reversal and line evaluation](rustdoc-audit.md#control-reversal-and-native-publication-29-december-2026).
Refusing storage for a control row, point or final native owner used
to abort the process. Returning the failure lets a caller retry.
Line evaluation now assembles constant and varying coordinates before
allocating the point. Revisit the remaining scalar, parallel and
initial native allocations as their owners become fallible.

On x86-64 Linux, a release probe elevated a weighted quadratic, reversed
and split it, checked affine controls and weights, and compared a line
midpoint with the quadratic lift. Against `8c1c924a7`, each of 40 runs
saved two requests and 208 bytes. The first strict run went from
54,244 to 54,036 requested bytes, steady runs from 33,508 to 33,300.
Peak and post-drop live bytes matched in every pair. In two series of
80 alternating pairs of 20 chains, median paired times increased by
0.564% and 0.623% under strict policy and 0.602% and 0.561% under
`APPROXIMATE_512`. Retain the refusal checks and monitor this cost.

The six-cut fixture went from 15,482 to 15,478 requests and 3,263,523
to 3,263,107 requested bytes. Median paired times fell 2.504% and
2.662% over two series of 120 pairs. Both policies preserved the
recorded geometry, certainty and dispatch counts. Development text
shrank by 2,832 bytes for six cuts, 3,404 for the timed chain and
3,420 for the live allocation probe. Concurrent host work limits
timing interpretation. Shipped size, RSS and stack were unmeasured.

### Affine control views and Bernstein weights (29 December 2026)

Keep [typed affine projection and direct Bernstein weight iteration](rustdoc-audit.md#affine-control-views-and-bernstein-weights-29-december-2026).
The public views separate a proved zero weight from a failed
projection. Reading a three-control weight row no longer needs
a 144-byte allocation. Revisit spatial consumers that still need
an owned copy when their control storage changes.

On Linux x86-64 the release probe created a weighted quadratic,
elevated it to degree four, reversed it and split at one half.
It read both views on all five curves, verified clone sharing,
tested x monotonicity, located y extrema and evaluated each
midpoint. Both policies certified the same exact outputs.

| Completed chain | Parent `fcd32187f` | Changed |
| --- | ---: | ---: |
| First strict requests | 391 | 386 |
| First strict requested bytes | 54,460 | 53,164 |
| First strict peak live bytes | 38,996 | 37,700 |
| Warm requests under either policy | 231 | 226 |
| Warm requested bytes | 34,004 | 32,708 |

Peak live storage fell by 1,296 bytes on all 40 observed chains.
Post-drop live bytes matched. Across 80 alternating pairs of
20 warm chains per policy, paired median elapsed time changed
by −1.14% under STRICT and −0.93% under APPROXIMATE_512.
The six-cut benchmark retained 15,482 requests and 3,263,523
requested bytes. Two sets of 120 pairs measured −0.36% and
−0.42%. These timings include concurrent checks on this host.
Development executable text shrank by 1,608 bytes for the
timed probe, 1,668 for the live storage probe and 1,900 for
the six-cut benchmark. Stack, RSS and shipped sizes were
unmeasured.

### Spline assembly and weight iteration (29 December 2026)

Keep [checked spline assembly and borrowed weights](rustdoc-audit.md#spline-assembly-and-weight-iteration-29-december-2026).
On x86-64 Linux the NURBS handle stayed at eight bytes and its
shared data shrank from 488 to 456 bytes. Removing the duplicate
weight row eliminated a 192-byte request on the first read of
four generated controls. In six warm refusal sweeps, aborts
fell from 29 on `78a85300b` to ten. All remaining aborts
reached Hyperreal rational payloads.

The control chain reverses, reflects, inserts knots, splits
and evaluates derivatives. The extended chain also clamps an
unclamped quadratic, elevates both the source and the clamped
chart, inspects their weights and evaluates the midpoint.
Both policies certified every result. The table shows requests
per completed warm release chain and paired median elapsed change
over 60 alternating pairs of 20 chains. Other checks ran on the
same host. These timings describe the probes only.

| Chain | Policy | Allocations | Requested bytes | Time change |
| --- | --- | ---: | ---: | ---: |
| Control | STRICT | 98 → 98 | 30,576 → 30,320 | −4.07% |
| Control | APPROXIMATE_512 | 98 → 98 | 30,576 → 30,320 | −3.66% |
| Extended | STRICT | 240 → 229 | 81,928 → 75,720 | −6.27% |
| Extended | APPROXIMATE_512 | 257 → 246 | 87,760 → 81,552 | −6.35% |

The extended chain’s first strict peak fell from 65,244 to
62,924 bytes. Peak savings stayed at 2,320 bytes across 40
measurements. Post-drop live bytes matched throughout. The
control probe text shrank by 1,816 bytes and the extended
probe grew by 3,332. The successive cuts benchmark text grew
by 1,884 bytes. Two runs of 120 six-cut pairs each measured
0.38% less time with the same allocations. All three sizes
are development executables. Stack and shipped sizes are
unmeasured. Reconsider the growth strategy on discontinuous
nets if many spans require separate one-sided controls.

### Transient unit differences (29 December 2026)

Keep [reuse of published signed differences](rustdoc-audit.md#transient-unit-differences-29-december-2026)
for the storage failures reproduced on `55bfa4f76`. Refusing the
numerator of the inverse blend aborted knot removal. All eight
remaining requests now report the operation and allow retry.
Replay of an oblique crossing avoids two aborts per refusal sweep.
Four warm square root allocations can still abort.

On x86-64 Linux, under both policies, 128 warm debug crossing
round trips requested 6,701,056 bytes instead of 6,754,304.
Peak extra live storage stayed at 12,848 bytes with none left
after drop. In release builds, 20 spline chains including
insertion, removal, reversal, transformation, splitting and
derivative checks requested 742,400 bytes instead of 744,480.
All results were certified.

Paired median elapsed time rose by 1.38% under strict policy and
0.86% under the fallback policy in 40 spline pairs. Without
the initial insert and remove it rose by 1.43% and 1.95%.
Two runs of 120 six-cut pairs took 0.42% and 0.44% longer.
Development benchmark text grew by 356 bytes. Stack and shipped
sizes were unmeasured. In 30 pairs of 50,000 subtractions,
published hits for 3, −3 and 65 took 52–69% less time across
both scalar types. Ordinary forward subtraction took 2–3%
longer and transient `Real` subtraction at 66 took 10% longer.
These probes show a cost for misses. Revisit that cost when
fallible scalar storage can replace the reuse requirement.

Rejected reuse outside transient arithmetic. It increased both
peak and retained storage in the six-cut chain by 176 bytes
cold and 104 warm. Also rejected transient subtraction on zero
bounds because it repeated negation during cold replay.

### Similarity and intersection replay (29 December 2026)

Keep the [checked point records](rustdoc-audit.md#similarity-and-intersection-replay-29-december-2026).
On `e2884bcda` refusing either allocation aborted strict replay.
On x86-64 Linux the similarity record request fell from 384 to
376 bytes and the two-support intersection from 112 to 104.
The shared pair of projective lines is also fallible. A refused
cache entry leaves the next query free to retry.

Each row covers 128 warm debug runs under each policy. Each run
reconstructs the point, exports and replays its definition, compares
both points with independent exact coordinates and drops them.

| Input | Expected | Requested bytes | Peak additional live bytes |
| --- | --- | ---: | ---: |
| Reflect (7,11) across the y axis | (−7,11) | 2,543,616 → 2,541,568 | 4,776 → 4,760 |
| Cross y = 0 and x = 1 inside both segments | (1,0) | 4,831,232 → 4,829,184 | 10,944 → 10,928 |
| Cross y = x and y = 4 − x beyond both segments | (2,2) | 6,756,352 → 6,754,304 | 12,864 → 12,848 |

Both policies retained certified results, matching dispatch summaries
and identical allocation counts. Net live bytes were zero. Recheck
after changes to point storage or replay. These measurements cover
successful runs only. Refusing scalar storage during the oblique
crossing can still abort. Timing, stack and binary size remain unmeasured.

### Chord displacement replay (29 December 2026)

Keep the [checked displacement and explicit origin](rustdoc-audit.md#chord-displacement-replay-29-december-2026).
On `bde775e30` refusing either record aborted replay. On x86-64
Linux the displacement request fell from 320 to 312 bytes and the
optional origin from 32 to 24. Endpoint pairs still share one record.
Translation shares the explicit origin. A reflected point needs a
new origin and a new record.

Each row covers 128 warm debug runs through drop. The input chord
runs from (0,0) to (3,4). Move five units along the selected direction,
then add (2,−1). Each run reconstructs the point, exports it, replays
it and checks both images against the expected coordinates.

| Direction and origin | Expected | Requested bytes | Peak additional live bytes |
| --- | --- | ---: | ---: |
| Left normal from start | (−2,2) | 8,973,312 → 8,971,264 | 14,816 → 14,800 |
| Left normal from (7,11) | (5,13) | 10,243,072 → 10,238,976 | 14,880 → 14,848 |
| Tangent from start | (5,3) | 8,854,528 → 8,852,480 | 14,352 → 14,336 |
| Tangent from (7,11) | (12,14) | 10,124,288 → 10,120,192 | 14,416 → 14,384 |

Both policies retained certified results, matching dispatch summaries
and the same allocation counts. Net live bytes were zero. Recheck
after changes to the similarity or point owners. These measurements
establish no timing, stack or binary size bound.

### Retained curve owners (29 December 2026)

Keep the [shared fragment and endpoint slots](rustdoc-audit.md#retained-curve-owners-29-december-2026).
On `d6a2c6447` refusing any of three allocations aborted both
line construction and reversal. A checked shared carrier now holds
both strict projection slots. The endpoint tag fits in one word.
The original point type remains 16 bytes on x86-64. A detached
endpoint keeps the fragment and both slots alive.

The table gives allocation requests, bytes requested and peak live
byte increase for 128 debug iterations through drop. Both predicate
policies gave the same counts. The first two cases construct a
curve without reading either endpoint. The chains reverse it twice
and check the endpoint images.

| Case | Requests | Bytes | Peak bytes |
| --- | ---: | ---: | ---: |
| Line | 512 → 384 | 130,048 → 128,000 | 1,016 → 1,000 |
| Zero parallel of (2t, t²) | 384 → 256 | 119,808 → 117,760 | 936 → 920 |
| Line chain | 1,536 → 1,152 | 390,144 → 384,000 | 3,048 → 3,000 |
| Parallel chain | 88,832 → 87,680 | 10,823,680 → 10,774,528 | 11,688 → 11,304 |

Separate endpoint owners increased the unused parallel by two
requests and 72 bytes per curve. An inline Boolean widened
point storage and raised the line peak to 1,032 bytes. Both
experiments were discarded. Recheck retention when one endpoint
outlives the other, particularly for long-lived selected contacts.
The allocation windows cover the indicated inputs through drop.
They establish no timing, stack or shipped binary size bound.

### Rational midpoint complement (29 December 2026)

Keep [exact half reuse](rustdoc-audit.md#rational-midpoint-complement-29-december-2026).
The cold NURBS sweep went from 16 allocation aborts to five. For each of ordinary Rational, transient Rational
and Real, 50,000 complements of a half went from 50,000
allocations and 5,200,000 requested bytes to zero. With 24
alternating pairs on CPU 8, paired median times fell by 73.65%,
73.26% and 62.33% respectively.
The other four fractions retained one allocation per call.
Their paired median times rose 2.81–5.25%. Recheck this cost
when changing the unit shortcuts. The separate Criterion
owned Real subtraction control also ran slower. Four
alternating pairs estimated 59.66–62.97 ns before and
61.44–78.14 ns after. Neither operand there is one.
Recheck code layout and the owned adapter before attributing
this difference to the new branch.

Twenty spline edit chains typically used 1,960 requests and
611,520 bytes, down from 2,060 and 621,920. Some batches
on both builds included four additional requests and 900
bytes. Two series of 40 alternating pairs on CPU 7 had
paired median changes of −2.92% and −2.56% under STRICT,
−3.45% and −2.89% under APPROXIMATE_512. The spline
probe preserved dispatch counts and rational statistics.
In two sets of 12 pairs on CPU 6, all 18 loops through
removal retained their checksums. Cold batch refinement
took 8.38% and 7.85% less time, sequential refinement
8.20% and 6.71% less. Cached derivatives through order
three took 0.97% and 1.45% more.

Six cuts used 15,506 requests and 3,266,307 bytes, down
four requests and 416 bytes. The two series of 180 pairs
on CPU 4 took 0.57% and 0.34% longer by paired median. In the
first cut, four more retained sums and four more retained
products replaced four word additions and four word products.
First observations fell by two, cached integer and unit
results by four each and temporary rationals from 3,430 to
3,422. All other steps matched. Across twenty complete driver calls, including
setup and teardown, requested peak and return live bytes
matched on every call. The twentieth peaked at 343,453 and
returned to 129,732. These counts exclude stack and RSS.

Reject general reuse of published signed integers in both
orders of unit subtraction. It avoided one additional abort
but raised live and peak bytes by 176 on the cold call and
104 after warmup. Revisit with a scoped solution for
inverse blending. The retained patch adds nine kernel lines
and 76 test and example lines. Development binaries grew
376 bytes for the filtered spline benchmark, 448 for the
probe and 432 for the cuts. Their text sections grew 304,
332 and 304 bytes respectively. No shipped size claim.

### NURBS knot edits (29 December 2026)

Keep [checked knot editing](rustdoc-audit.md#nurbs-knot-edits-29-december-2026).
The shared owner fell from 504 to 496 bytes on this target.
The public insertion path borrows its retained request and
a saturated edit shares the source. The common batch of
twenty edit chains fell from 2,240 requests and 656,480 bytes
to 2,060 and 621,920 under both policies. This saves nine
requests and 1,728 bytes per chain. Occasional batches on both
sides added four requests and 900 bytes. Scalar allocations
can still abort on refusal.

Paired median elapsed changes against `aa2d18874` follow.
Each series alternated processes. The repeat ran after builds.

| Completed work | First series | Repeat |
| --- | ---: | ---: |
| NURBS cold batch insertion | −1.23% | −0.75% |
| Cold sequential insertion | +0.94% | +0.75% |
| Retained batch insertion | −0.29% | −0.60% |
| Removal proof | +0.58% | +0.82% |
| Retained removal | +0.44% | +1.32% |
| NURBS cached rational point | −11.57% | −10.91% |
| Polynomial cold construction and decomposition | +1.29% | +0.57% |
| Polynomial cached native promotion | +11.87% | +11.69% |
| Edit chain under strict predicates | −2.76% | −2.39% |
| Edit chain under approximate predicates | −2.00% | −2.10% |
| Six extruded L cuts | −0.94% | −1.02% |

On CPU 6 twelve pairs ran the first eighteen Hypercurve
`bspline` loops through retained removal. All checksums and
counts matched. Cached polynomial promotion rose from 12.42
to 13.88 ns in the repeat. This path has no direct knot edit.
Recheck it alongside the remaining NURBS paths before assigning
a cause. Sequential insertion and removal also warrant review.
On CPU 7 forty pairs ran twenty edit chains per policy. The
cuts used 180 pairs on CPU 4. Geometry and dispatch records
matched. Cut allocations were unchanged.

Development executable sizes fell by 7,664 bytes for the
filtered benchmark, 1,944 for the probe and 2,496 for the
six-cut driver. No peak memory or shipped size measurement.

### Polynomial spline edits (29 December 2026)

Keep [checked storage and directed line evidence](rustdoc-audit.md#polynomial-spline-edits-29-december-2026).
Seven refused allocations now return typed errors and allow
retry. The edited spline keeps a degree-elevated line's
direction for subsequent consumers.

Paired median elapsed changes against `a8b47250f` follow.

| Completed work | First series | Repeat |
| --- | ---: | ---: |
| Hypercurve cold construction and decomposition | +2.53% | +2.41% |
| Cached query | −0.91% | −0.13% |
| Cached native promotion | +0.39% | −0.28% |
| Edit chain under strict predicates | +0.12% | +1.46% |
| Edit chain under approximate predicates | +1.01% | +0.15% |
| Six extruded L cuts | +0.51% | +0.35% |

Each series alternated processes. On CPU 6 twelve pairs ran
the three polynomial loops in Hypercurve's `bspline` benchmark
for 20,000 iterations each. The repeated cold slowdown warrants
profiling alongside the NURBS work. That loop constructs and
counts fragments of a clamped cubic. Attribution is open.
On CPU 7 forty pairs ran twenty edits per policy. The most
common batch used 2,560 allocation requests and fell from
607,200 to 606,400 bytes, or 40 fewer bytes per edit.
Occasional batches on both sides added four requests and
900 bytes. The cuts used 180 pairs on CPU 4. Their allocations
matched. Checksums, geometry records and dispatch counts
agreed where measured.

Development executable sizes changed by −168 bytes for the
filtered spline benchmark, +12,400 for the edit probe and
+10,144 for the six-cut driver. Peak memory and shipped
binary sizes remain unmeasured.

### Native polynomial spline storage (29 December 2026)

Keep the [checked spline owner](rustdoc-audit.md#native-polynomial-spline-storage-29-december-2026).
Refusal is recoverable and a stopped work scope can prevent
publication. On this 64-bit target replacing the two reference
counts with one changed the allocation from 304 to 296 bytes.
Clones still share both caches. The construction probe made
the same number of requests in the most common case and used
160 fewer bytes per twenty cycles under both policies. Some
strict batches on either side made four additional requests
for 900 bytes. Counts include the test process.

Paired median elapsed changes against `f82278331` on the
same host follow. The repeat ran after the other builds.

| Completed work | First series | Repeat |
| --- | ---: | ---: |
| Hypercurve cold construction and decomposition | −0.78% | −0.91% |
| Cached query | −0.47% | −0.32% |
| Cached native promotion | +0.88% | +1.30% |
| csgrs clamped cubic constructor | +1.37% | +1.02% |
| Mixed control nets under strict predicates | −0.14% | −0.33% |
| Mixed control nets under approximate predicates | −0.18% | −0.25% |
| Six extruded L cuts | +0.66% | +0.58% |

Each series used alternating processes. Twelve pairs ran
the three polynomial loops of Hypercurve's `bspline` benchmark
on CPU 6, each for 20,000 iterations. Checksums matched.
Thirty pairs ran `profile_primitives` on CPU 7 with two
warmups and five samples of 1,000 constructions. Forty pairs
ran twenty mixed cycles per policy on CPU 7. The six cuts
used 180 pairs on CPU 4. Geometry diagnostics, counts and
chain allocations matched. The cuts do not isolate spline
costs. Recheck these differences alongside the next changes
to spline editing and derivative storage.

Development executable growth in bytes was 1,728 for the
filtered spline benchmark, 1,520 for the profile benchmark,
1,776 for the probe and 1,496 for the six-cut driver.
No peak memory or shipped size measurement.

### Exact control net inputs (29 December 2026)

Keep the [three context-taking constructors](rustdoc-audit.md#exact-control-net-inputs-29-december-2026).
They report certainty without a separate entry point and
propagate five tested allocation failures that aborted
`9aa3a3d30`. The strict four-control constructor benchmarks
in `profile_primitives` measured the following on CPU 7.

| Path | Parent ns | Revised ns | Paired change |
| --- | ---: | ---: | ---: |
| Cubic Bézier | 757.49 | 763.31 | +0.68% |
| Clamped cubic B-spline | 1,167.65 | 1,251.62 | +7.70% |

Each process used two warmups and five samples of 1,000
constructions. Compare process medians across 30 alternating
pairs. Work units, curve counts and checksums matched.
Two further series of 40 rotating groups of four processes
used 1,500 constructions per sample. B-spline time rose
7.31% and 7.70% over the parent. Duplicating endpoint knots
by cloning or repeated construction in separate runs cost
15.45% and 17.86% over the parent. Extending from one
iterator with clamping or branches cost 13.50% and 8.21%.
Keep the checked loop. These experiments do not attribute
the cost to one individual operation. Recheck when changing
spline validation or native storage.

A separate cycle built degrees one through four, a quadratic
spline and a closed cubic region. Geometry diagnostics,
certainty, dispatch counts and rational statistics matched
the parent for each policy. Median paired time changes over
40 alternating process pairs on CPU 7 were +0.78% strict and
+0.39% approximate during builds, then +0.61% and +0.40%.
Each process timed 20 cycles per policy after warmup. The
most common process-wide counts fell by four requests and
104 bytes per cycle. Some strict batches included four extra
requests totaling 900 bytes over all 20 cycles on either
revision. The counters include test infrastructure.

Six extruded L cuts took 0.13% longer by paired median
over 120 pairs on CPU 3 during builds and 0.20% longer
over 180 pairs on CPU 4 afterward. Allocation and retained
growth records matched at each step. Timings are local to
this shared host. Development executable growth was 5,560
bytes for `profile_primitives`, 296 for `successive_operations`,
6,424 for the probe and 43,808 for the path tests. No
shipped binary or peak memory measurement.

### Selected circle contact maps (29 December 2026)

Keep [fallible map construction](rustdoc-audit.md#selected-circle-contact-maps-29-december-2026).
Refusing the parallel map's 240-byte request aborted
`c4f739224`. Refusing the corresponding 232 bytes returned
`StorageUnavailable` on the revision and allowed a retry.

Each cycle builds chord, rational, analytic parallel and
circle-pair maps and orders their cuts against the angular
midpoint. Include the pair's construction and translation.
Prepare the other operands and the parallel tangency before
timing. Both policies certified the workload with matching
dispatch counts and rational statistics. The calling thread
made 4,160 requests per cycle on both revisions. Removing
one unused weak count per map reduced requested bytes from
350,811 to 350,779 on x86-64.

| Series | Policy | Parent µs | Revised µs | Paired change |
| --- | --- | ---: | ---: | ---: |
| During builds | `STRICT` | 1,992.22 | 2,011.10 | +0.92% |
| During builds | `APPROXIMATE_512` | 1,998.66 | 1,999.59 | +0.29% |
| Repeat | `STRICT` | 1,291.22 | 1,295.01 | +0.24% |
| Repeat | `APPROXIMATE_512` | 1,292.46 | 1,296.67 | +0.24% |

The table reports separate medians and the median paired
change over 40 alternating process pairs per series on CPU 7.
Each process ran a preliminary cycle, a traced cycle, three
warmups and ten timed cycles per policy. The six extruded L
cuts in `successive_operations` took 0.55% less time by paired
median during builds over 120 pairs on CPU 3. After builds
the paired change over 180 pairs on CPU 4 was −0.28%
(21.102 → 21.043 ms by separate medians).
Allocation and retained growth records matched at every
step of the six cuts. These are local timings on a shared
host. The benchmark executable grew 9,056 bytes, the
Hypercurve test binary 27,088 bytes and the instrumented
probe 26,152 bytes. These are development targets. Shipped
binaries and peak memory were not measured.

### Selected circle inverse cache (29 December 2026)

Keep [checked cache publication](rustdoc-audit.md#selected-circle-inverse-cache-29-december-2026)
and propagation of reversed-key construction errors. Refusing
the first four cache slots (384 bytes) in an isolated release
probe aborted `4dd082a16`. The same request on the revision
returned `StorageUnavailable`, left the witness absent and
allowed an exact retry.

Each cycle publishes a weak inverse, scalar and bracket for
the analytic quarter's t = 1/3 cut, checks the retained depth
and value 1/4 and inverts the live selection on its source map.
The initial projection is outside the timed loop. Both policies
certified the result with identical dispatch counts and rational
statistics. Requests on the calling thread stayed at 1,311
and 67,496 bytes per cycle.

| Series | Policy | Parent µs | Revised µs | Paired change |
| --- | --- | ---: | ---: | ---: |
| During builds | `STRICT` | 231.06 | 229.56 | −0.73% |
| During builds | `APPROXIMATE_512` | 232.88 | 232.20 | −0.54% |
| Repeat | `STRICT` | 230.38 | 229.24 | −0.36% |
| Repeat | `APPROXIMATE_512` | 232.43 | 231.53 | −0.32% |

Each row gives separate medians and the median paired change
over 40 alternating process pairs on shared CPU 7, with 20
warmups and 200 timed cycles per policy in each process.
The six extruded L cuts in `successive_operations` took
2.97% less time by paired median over 120 pairs on CPU 3
during builds. After builds the paired change over 180 pairs
on CPU 4 was −0.67% (19.117 → 18.997 ms by separate medians).
Per-step allocation and retained growth records matched. Treat
these as local observations. Development executables grew by
6,704 bytes for the benchmark, 67,864 for the Hypercurve tests
and 69,000 for the instrumented probe. No shipped artifact or
peak memory measured.

### Selected circle policy and contact transport (29 December 2026)

Keep the [checked pair and map owners](rustdoc-audit.md#selected-circle-policy-and-contact-transport-29-december-2026),
frame policy checks and checked image lists. On `219af55ac`
refusing the 608-byte pair allocation aborted the process.
Refusal of the revised 600-byte allocation returned
`StorageUnavailable`. Four paths that had returned an
unqualified result now carry the inherited receipt.

The direct release probe intersects a unit half with itself,
reflects the overlap, reuses the image and checks orientation,
the endpoint map and the point (4, 0). Both policies certified
the exact input with matching dispatch counts and rational
statistics. Requests stayed at 51 per cycle on the calling
thread. Requested bytes fell from 8,235 to 8,219.

| Series | Policy | Parent ns | Revised ns | Paired change |
| --- | --- | ---: | ---: | ---: |
| During tests | `STRICT` | 28,202 | 29,049 | +3.09% |
| During tests | `APPROXIMATE_512` | 28,130 | 28,887 | +3.22% |
| Repeat | `STRICT` | 17,404 | 18,102 | +4.38% |
| Repeat | `APPROXIMATE_512` | 17,269 | 18,039 | +4.19% |

Each series used 40 alternating process pairs on shared CPU 7,
20 warmups and 200 timed cycles per policy. Times are separate
medians. Changes are median paired ratios. The slowdown persisted
under different loads. Profile the ownership, policy and work
checks separately before optimizing this path.

The six extruded L cuts in `successive_operations` serve as a
downstream control. Median paired time rose by 0.38% across
120 pairs on CPU 3 and 0.19% across 180 pairs on CPU 4
(32.210 → 32.282 ms by separate medians in the latter).
Per-step allocation and retained growth records matched.
Development executables grew by 6,696 bytes for the benchmark,
137,688 for the final Hypercurve tests and 132,592 for the
instrumented probe. No shipped image or peak memory measured.

### Native selected-fiber ownership (29 December 2026)

Keep checked allocation for the shared equation, alternate proofs,
selected root, affine definition and selected rational contact map.
On `de0eac560`, refusing the 104-byte equation owner in isolation
aborted the process. The [revised construction](rustdoc-audit.md#native-selected-fiber-ownership-29-december-2026)
returned `StorageUnavailable` on refusal of the corresponding
96-byte owner. A second candidate can no longer conceal a refused
projective comparison. Separate tests exercise cancellation and retry.

The release probe constructs 1/2 over the positive root of
2α² = 1, attaches the affine source x/2 at (1, 2) to a shared
handle, takes the unit complement twice and checks the resulting
value, affine coefficients and equality before dropping both
selections. Both policies certified the result. The instrumented
observations agreed on dispatch counts and rational statistics.
Requests remained at 47 per cycle, falling from 5,024 to 4,920
bytes in total. These counts cover the calling thread.

| Test executable | Policy | Parent ns | Revised ns | Paired change |
| --- | --- | ---: | ---: | ---: |
| Initial | `STRICT` | 8,517 | 9,130 | +6.88% |
| Initial | `APPROXIMATE_512` | 8,443 | 8,850 | +4.55% |
| Final | `STRICT` | 8,532 | 8,857 | +3.83% |
| Final | `APPROXIMATE_512` | 8,438 | 8,574 | +1.35% |

These are separate medians and median paired changes over 40
alternating pairs of processes per build on shared CPU 7. Each
policy had 50 warmups and 1,500 timed cycles per process. Only
an unrelated test changed between builds. The direction persisted
but the magnitude varied. Profile the construction, detachment
and work checks independently before changing them.

The six extruded L cuts are a downstream control. They do not
measure this particular selection. In 120 alternating pairs on CPU 3
during builds and 180 on CPU 4 after builds, the median paired
changes were −1.51% and −0.75%. The latter series measured
19.162 → 19.022 ms by separate medians. All per-step allocation
and retained growth records matched. The development benchmark
grew by 18,560 file bytes and 14,748 text bytes. The instrumented
release library test executable, including the added regressions,
grew by 80,280 file bytes and 63,424 text bytes in the first
build and 81,584 file bytes and 65,020 text bytes in the final
build. No shipped size or general performance change is inferred.

### Checked homogeneous coordinates (29 December 2026)

Keep the [rational conversion change](rustdoc-audit.md#checked-homogeneous-coordinates-29-december-2026).
It recovers the six-cut slowdown measured below while retaining
the allocation repair. Borrow each canonical ratio once and check
the number of base-2⁶⁴ digits before assembling a magnitude.
The eligibility limits and the order of reductions are unchanged.

Each row summarizes 240 rounds of the six extruded L cuts in
`successive_operations`, rotating the three release builds each
round. Times are separate medians of summed step milliseconds.
Changes are medians of paired ratios. CPU 3 shared the host with
builds and tests. CPU 4 ran after those jobs ended.

| CPU | Before storage change `24c1e413a` | Parent `de15ca390` | Revised | vs. parent | vs. before storage change |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 20.219 | 20.985 | 20.156 | −4.56% | −0.78% |
| 4 | 21.578 | 22.444 | 21.318 | −4.87% | −1.11% |

The revised build beat the parent in 228 and 238 rounds respectively.
Per-step requested bytes, allocation counts, peak growth and retained
growth matched the parent. Across the six steps both builds requested
3,266,723 bytes in 15,510 calls. Separate instrumented runs under
both policies matched all recorded positions, triangles, construction
evidence, certification, rational statistics and dispatch counts.

In a standalone release probe on CPU 7, preparing the 2D query
`(−17/4, 7/3)` took 41.21 → 28.57 ns. A prepared line sign took
54.71 → 43.36 ns and a plane sign took 98.50 → 77.48 ns. Each
value is the median of 30 processes with 1,024 warmups and 180,000
timed calls per case. See `micro.rs` and `finaltimes.log` in the archive.

The development benchmark lost 8,656 file bytes and 7,868 text
bytes. Separate linked copies of the 2D helper fell from seven to
one. The standalone probe lost 528 file bytes and 324 text bytes.
The release `hyperreal` CLI with `simple` measured 2,908,248 →
2,908,208 bytes and had no named copy of either point helper.
Small binary differences can reflect build paths and layout.
Recheck other workloads and targets before generalizing these gains.

### Single-digit storage and wide quotients (29 December 2026)

Keep inline single-digit integers. In the [allocation replay](rustdoc-audit.md#single-digit-storage-and-wide-quotients-29-december-2026)
against `24c1e413a`, refusing a four-word buffer could abort the
process during a scalar sum on both native and WASI builds. All
matching requests in the cubic fixture now come from checked rows.
Larger integers and shared scalar owners can still allocate infallibly.

The earlier backend-only trial lost performance on wide GCDs.
For ordered positive operands with a divisor wider than 64 native
limbs and a bit-length difference at most 63, use leading bits
to prove the short quotient when possible. Otherwise retain full
division. The divisor head B has 64 bits and the dividend head A
has at most 127 after the same shift. For q = ⌊A/B⌋ the test
A − qB ≥ q puts the full ratio between q inclusive and q+1
exclusive. Both Euclidean reduction and the recursive candidate
use this proof. The selected GCD family is unchanged.

Repeated both `scalar_micro` magnitude generators in standalone
release binaries. Each column gives the median of 12 processes on
shared CPU 4 in milliseconds, with build order reversed each round.
Each cell lists recursive half-GCD followed by Lehmer. Inputs were
prepared before timing. All three builds returned the same GCDs.
These measurements cover one deterministic pair per width.

| Bits | Parent, 0.4.6 | Parent, 0.4.8 | Revised, 0.4.8 |
| ---: | ---: | ---: | ---: |
| 8,192 | 0.797 / 0.707 | 0.825 / 0.725 | 0.744 / 0.634 |
| 16,384 | 6.837 / 2.016 | 7.094 / 3.153 | 5.642 / 1.639 |
| 65,536 | 24.514 / 21.262 | 30.565 / 49.697 | 22.508 / 14.254 |
| 262,144 | 714.434 / 298.452 | 2,809.099 / 920.865 | 240.928 / 193.626 |

The six extruded L cuts in `successive_operations` used 15,510
allocation calls and 3,266,723 requested bytes, down from 19,300
and 3,377,227. Maximum per-step peak growth fell from 180,378 to
178,826 bytes. Each step remained certified and manifold with the
same recorded geometry counts and complexity. These summaries
alone cannot certify equality of the sets. The development executable
grew from 24,041,832 to 24,158,048 bytes. Text grew by 98,456 bytes.
No shipped binary measurement is inferred.

The median paired change in summed step time was **+3.84%, +4.17%,
+4.57% and +4.05%** across 120, 240, 480 and 240 alternating pairs.
The first series used CPU 3 and the others CPU 4. The last series
ran after the concurrent builds and took 21.564 versus 22.441 ms
by separate medians. Retain the storage repair and revisit small
operand costs before release. Keep the wide GCD and geometry
measurements separate.

The [scalar catalogue](../../crates/hyperreal/benchmarks.md#scalar_micro)
records mean times and 95% intervals for the two recursive division
cases and the 32- and 64-limb decimal outputs. Criterion used 30
samples, a 0.5 s warmup and a one-second target on shared CPU 4.
The archive includes the new GMP/MPFR comparisons. Only the
polynomial sign and rounded binary64 value are compared on their
respective exact dyadic fixtures.

### Positive generator lookup (28 December 2026)

At `3f0947739`, refusing the last comparison row for a tower already
containing √u, u = ∛2, published a second copy of the generator.
Keep typed construction failures. Search the existing equations in
order and construct only the matching generator. The defining square
already belongs to the parent. Lift it to the query field before
subtracting so the coefficient checks retain their original order.

The [audit evidence](rustdoc-audit.md#positive-generator-lookup-and-axis-import-28-december-2026)
includes two versions of the search. Comparing in successive parent
fields took less storage but changed the order of zero checks. In the
last-match case the zero-scale count grew from 68 to 96 and on a miss
from 3 to 63. The retained version matches both original counts. All
14 snapshots match the parent outside the explicitly checked decreases
in scalar constructors and temporary rationals. For instance, the
last-match case creates 324 zeros instead of 527 and 332 temporary
rationals instead of 548 under both policies.

Nine optimized pairs alternated order on shared CPU 3. Each process
warmed each case eight times and completed and dropped 64 embeddings
per timed batch. For the first four cases import the squared speeds
u and 1 into the indicated tower. Check depth, root ownership, sign,
the defining square and the unit. In the four-level cases the other
squares were 5, 7 and 11, with 13 also present on a miss. The last
three cases repeat the [polynomial replay workloads](#exact-polynomial-square-replay-28-december-2026).
No approximate terminal was consumed.

| Case | Requested bytes per call | Extra peak live bytes | STRICT batch µs | APPROXIMATE_512 batch µs |
| --- | ---: | ---: | ---: | ---: |
| Single level | 7,056 → 6,968 | 5,720 → 4,424 | 861 → 781 | 858 → 787 |
| Oldest of four | 37,248 → 30,344 | 35,912 → 23,864 | 3,211 → 2,472 | 3,244 → 2,478 |
| Newest of four | 120,072 → 79,872 | 35,912 → 23,864 | 9,905 → 6,287 | 9,954 → 6,336 |
| No match in four | 127,176 → 81,776 | 35,912 → 23,864 | 10,390 → 6,388 | 10,337 → 6,433 |
| Prior root | 4,320 → 4,320 | 3,432 → 3,432 | 551 → 558 | 544 → 560 |
| Polynomial square | 3,552 → 3,496 | 1,616 → 1,616 | 638 → 655 | 643 → 656 |
| Constant | 2,488 → 2,392 | 1,688 → 1,688 | 317 → 320 | 316 → 325 |

These medians increased on all three controls. Shared-host timing
varied substantially. Requested heap counts exclude setup, allocator
overhead and stack. The development probe grew from 8,551,792 to
8,555,376 bytes. Shipped sizes were unmeasured. Revisit repeated lifts
and shared zero coefficients before generalizing to deep towers.

### Exact polynomial square replay (28 December 2026)

Keep strict coefficient decisions and typed comparison failures. At
`918575dad` the approximate terminal could certify a square after
dropping a positive cubic coefficient. A refused comparison buffer
could also disappear during speed selection. The corrected proof
borrows the input, moves the recovered coefficients into their axis
and checks the product against the original powers without allocating
a difference row.

The [audit record](rustdoc-audit.md#exact-polynomial-squares-and-speed-comparisons-28-december-2026)
retains the optimized foreign-field embedding probe. For u = ∛2 the
first case maps squared speeds u and 9u, the second maps (1 − u)²
and 1. The third expresses √2 and √3 over a base with √8 and √3.
Each run checked the first sign, tower depth and the corresponding
scale or root identities. No terminal was consumed. Separate trace
builds matched all six dispatch snapshots exactly.

Nine pairs alternated order on shared CPU 3. After eight warmups,
each batch completed and dropped 64 embeddings. Columns give requested
heap bytes per call, additional peak live bytes and median batch
microseconds. Setup, allocator overhead and stack are excluded.

| Case | Requested before → after | Peak before → after | STRICT µs | APPROXIMATE_512 µs |
| --- | ---: | ---: | ---: | ---: |
| Prior root | 4,416 → 4,320 | 3,432 → 3,432 | 949 → 940 | 941 → 958 |
| Polynomial square | 3,936 → 3,552 | 1,712 → 1,616 | 1,269 → 1,169 | 1,236 → 1,181 |
| Constant | 2,488 → 2,488 | 1,688 → 1,688 | 592 → 586 | 592 → 598 |

The approximate-policy medians increased for the prior and constant
cases. One parent STRICT square batch took 5,322 µs. These shared-host
samples support a reduction in requested storage on the square path.
They establish no general timing improvement. The development probe
grew from 8,543,072 to 8,543,664 bytes. Shipped sizes were unmeasured.
Revisit the comparison buffers alongside retained generator arithmetic.

### Positive generator proofs and speed reuse (28 December 2026)

At `766c562a1` a caller could change a generator correspondence or
supply a speed with a different defining square. Rechecking stored
coefficients also rejected a proved equality across independent bases
when one formula contained 2√2 − √8. Keep the defining data together
and check the two chains of parent handles on direct prefix transport.

Nine optimized pairs on shared CPU 3 alternated order. Each case used
eight warmups per process. The first harness prepared a base with unit
speeds and successive positive square roots of seven. It moved a base
constant or the last generator along an existing map to an independently
allocated equivalent tower and dropped the result. Before timing it
checked the receiving field and recovered seven by repeated squaring of
the generator. Times are median batch microseconds. Requested allocation
totals and extra live peaks are bytes per call.

| Depth and coefficient | Calls | Total before → after | Peak before → after | µs before → after |
| --- | ---: | ---: | ---: | ---: |
| 1, base | 512 | 2,672 → 1,200 | 1,472 → 1,200 | 1,767 → 646 |
| 1, generator | 512 | 2,672 → 1,200 | 1,472 → 1,200 | 1,756 → 696 |
| 2, base | 256 | 6,832 → 2,208 | 3,232 → 2,208 | 1,969 → 510 |
| 2, generator | 256 | 7,296 → 2,672 | 3,232 → 2,672 | 2,137 → 701 |
| 4, base | 64 | 28,560 → 5,040 | 12,640 → 5,040 | 1,901 → 258 |
| 4, generator | 64 | 35,024 → 11,504 | 12,640 → 11,504 | 2,374 → 737 |
| 6, base | 16 | 105,584 → 8,960 | 48,608 → 8,960 | 1,755 → 108 |
| 6, generator | 16 | 143,456 → 46,832 | 48,608 → 46,832 | 2,456 → 766 |

All eight traces changed. Reusing the proof removes the subtraction
and zero tests for every defining square. The depth-six generator
went from 566 recorded dispatches to zero. Its coefficients still
require storage. The depth-six base lift retained 12 zero constructors.

The second harness constructed and dropped 64 foreign embeddings per
batch, including the new speed selection and map. For c = ∛2 the prior
case selected √c and 3√c and the sheet case selected c − 1 for
(1 − c)². The constant case embedded speeds √2 and √3 into a base
with speeds √8 and √3. No approximate terminal was consumed.

| Case | Total before → after | Peak before → after | STRICT µs | APPROXIMATE_512 µs |
| --- | ---: | ---: | ---: | ---: |
| Prior | 4,520 → 4,416 | 3,536 → 3,432 | 546 → 541 | 545 → 541 |
| Sheet | 4,088 → 3,936 | 1,864 → 1,712 | 684 → 684 | 683 → 682 |
| Constant | 2,536 → 2,488 | 1,688 → 1,688 | 293 → 312 | 295 → 313 |

The constant case became slower. Keeping an individual speed proof
alive retains its reduced tensor. The first development executable
shrank by 1,704 bytes and the second grew by 2,272. No general speed,
stack, allocator overhead or shipped binary bound follows.

### Checked field embeddings (28 December 2026)

At `4529d80dc`, a base-only rebase checked index bounds and trusted
the caller to preserve the source and both speed radicals. The new
map binds the proof to the corresponding bases and indices. This
correctness change adds work before the first coefficient can move.
An unchanged constant grid needs no new tensor to check its image.

The optimized harness constructed the map, transported a prepared
constant seven and dropped both results 2,048 times per batch on
shared CPU 3. Prepared tuples and field construction are excluded.
The parent borrowed the index slice. The harness copies that slice
for the consuming API, costing eight bytes per coordinate here.
Production joins can move the vector returned by the source union.
The table gives median batch microseconds for the second series of
nine alternating pairs after eight warmups per case and process.
Requested totals and extra live peaks are bytes per call.

| Case | Total before → after | Peak before → after | µs before → after |
| --- | ---: | ---: | ---: |
| ∛2 into (∛2, √2) | 592 → 600 | 528 → 536 | 2,479 → 2,704 |
| √2 into (∛2, √2) | 592 → 600 | 528 → 536 | 2,456 → 2,690 |
| ∛2 into a nested bracket | 528 → 536 | 496 → 504 | 2,413 → 3,355 |
| One additional positive generator | 2,136 → 2,144 | 1,912 → 1,920 | 8,082 → 8,321 |
| First squared speed 1 + √2 | 592 → 728 | 528 → 536 | 2,458 → 3,253 |
| Repeated √2, xy reduced to 2 | 528 → 1,824 | 496 → 896 | 2,473 → 9,144 |
| Wrong axis, now declined | 592 → 8 | 528 → 8 | 2,456 → 152 |
| Changed speed, now declined | 592 → 88 | 528 → 88 | 2,476 → 777 |

The first series ran during heavy compilation. Its allocation counts
agreed and all six successful cases also had higher median times.
Both series are archived. The development executable grew 92,272
bytes. These measurements exclude stack, allocator overhead and
shipped binaries. The last two rows changed outcomes. Neither these
rows nor a constant coefficient alone establish correct transport.
The regression suite checks the radical images and products.

Reuse one map across coefficients. When a join has just computed
the target speeds, replaying a repeated-axis reduction can duplicate
that work. Investigate constructing the target and map together
while preserving validation of independently supplied bases.

### Refined root axes and point witnesses (28 December 2026)

Keep the first source position after a strict equality proof and use
a later point there when available. The [original source union](#selected-source-unions-27-december-2026)
split a refined ∛2 interval and two descriptions of 1/257 at
`bdf28f860`. Replaying the point and checking its incidence in the
other selection suffices. Nested brackets of the same equation need
only containment. For other overlapping brackets of that equation
check the common-root count on their half-open intersection.

Nine optimized pairs on shared CPU 3 alternated order after eight
warmups per case. The harness built and dropped both index maps and
the union of two prepared singletons 256 times per batch. Times are
median batch microseconds. Requested allocation totals and extra
live peaks are bytes per call.

| Inputs | Axes before → after | Total before → after | Peak both | µs before → after |
| --- | ---: | ---: | ---: | ---: |
| ∛2 and copy | 1 → 1 | 112,016 → 112,016 | 1,344 | 40,110 → 38,931 |
| ∛2 and nested bracket | 2 → 1 | 112,176 → 111,984 | 1,344 | 39,481 → 36,285 |
| Same nested pair with different ordinals | 2 → 2 | 112,176 → 112,176 | 1,344 | 39,476 → 39,074 |
| Point 1/257 first | 2 → 1 | 56,304 → 56,112 | 1,248 | 19,821 → 18,007 |
| Point 1/257 second | 2 → 1 | 56,304 → 56,304 | 1,152 | 19,843 → 18,091 |
| √2 and copy | 1 → 1 | 4,368 → 4,368 | 2,192 | 3,798 → 4,055 |
| Opposite square roots | 2 → 2 | 4,520 → 4,520 | 2,144 | 3,882 → 4,002 |

All timing ranges overlap. Three outputs changed so their timings
measure different results. The development harness grew 110,136
bytes over the parent. The trial using the full difference-ordering
path grew 573,952 bytes. The narrower proof avoids linking that path
and kept the same seven trial outcomes. No shipped size, stack,
allocator overhead or general speed claim follows. Optional compact
factor discovery still accounts for substantial allocation traffic.

### Rectangular affine rank (28 December 2026)

Keep one rectangular Bareiss pass for multiple stored rational rows.
The algorithm skips zero columns, pivots only on coefficient entries
and checks remaining constants for inconsistency. Symbolic systems and
single rows retain the descending minor search. They borrow source
rows and keep the first unresolved selection per order.

Compared `0521c021b` and the edited library using prepared cyclic unit
rows with zero constants, starting at x₀. Both optimized executables
checked status, both ranks and nullity and dropped the report. Nine
pairs alternated order on shared CPU 3 after one warmup per case.
Bytes are requested per call and times are median batch microseconds.

| Rows × columns | Calls | Total bytes before → after | Extra live peak before → after | µs before → after |
| --- | ---: | ---: | ---: | ---: |
| 1 × 1 | 12,000 | 656 → 240 | 520 → 152 | 11,374 → 7,965 |
| 3 × 3 | 1,200 | 4,912 → 712 | 2,824 → 712 | 7,096 → 932 |
| 2 × 5 | 1,500 | 3,472 → 688 | 2,312 → 688 | 5,420 → 1,003 |
| 8 × 16 | 150 | 45,184 → 6,912 | 26,312 → 6,848 | 6,795 → 828 |
| 10 × 20 | 90 | 70,736 → 10,768 | 40,872 → 10,576 | 6,823 → 759 |
| 16 × 8 | 1 | 117,111,120 → 7,744 | 28,504 → 7,552 | 181,670 → 8 |

The [tall search](#affine-pivot-evidence-and-rank-storage-28-december-2026)
at 20 × 10 was measured separately in one pair. Cumulative requests
fell from 2,458,969,440 to 12,000 bytes and peak from 43,832 to
11,552. The observed times were 4,038,945 and 13 µs. Small timings
have microsecond resolution. The linked development harnesses grew by
14,872 and 14,904 bytes. These results exclude setup, stack and
allocator overhead. They do not bound shipped sizes, arbitrary
coefficient growth or the remaining symbolic search.

### Quadratic alpha comparison evidence (28 December 2026)

Keep the scaled order and open point requests. For both predicate
policies, 14 inputs on `4b7702894` and the edited library matched on
certification, presence of the denominator and all recorded dispatch
counts. They include masked residuals, derivatives and coefficients.

Nine alternating optimized pairs on shared CPU 3 checked and dropped
reports for prepared copies of x² + x, x² + 4x + 2 and x² + x + 1
at zero under strict policy. All three cases kept the same allocation
traffic and extra live peak per call, 242 bytes for one row and 3,878
bytes for 16 rows. No requested bytes remained live above baseline.
Median times in µs for 32,000 single-row calls were 47,496 → 42,184,
52,359 → 50,405 and 47,321 → 48,039. For 2,000 batches of 16 they
were 40,307 → 40,683, 49,296 → 48,744 and 47,778 → 47,014.
Every timing range overlapped its counterpart. The development cost
and diagnostic binaries grew by 96 and 3,448 bytes. These measurements
exclude setup, stack and allocator overhead and establish no speedup
or shipped binary size bound.

### Mixed square proofs and read-only reports (28 December 2026)

Keep the square solver's affine admission and shared residual storage.
Report accessors borrow evidence. Storing source indices and consuming
the report's residuals directly avoids a second set of values and bounds.

Nine alternating optimized pairs on shared CPU 3 compared `36bdee0d4`
and this change on the same [prepared systems and replay control](#square-proofs-and-multivariate-taylor-bounds-28-december-2026).
The square quadratic workloads prove xᵢ² + xᵢ = 0 on quarter-radius
boxes at zero. The one-variable case requested 1,148 → 1,020 bytes per
call with a peak of 740 → 612 extra live bytes. The eight-variable case
requested 29,452 → 28,588 bytes with the same 11,552-byte peak.
Median times for 14,000 and 300 calls were 49,382 → 47,457 µs and
29,722 → 29,679 µs. Affine system and interval replay allocations
were unchanged. All timing ranges overlap. The timing and diagnostic
development binaries shrank 2,824 and 800 bytes. No shipped size,
stack or allocator overhead claim follows.

For x + y = 1/8 and y + y² = 0, the parent rejected the affine row
in either order. The new proof completed with both policies and row
orders. Each call requested 2,316 bytes with a peak of 1,204 extra live
bytes. Nine optimized batches of 5,000 calls per configuration had
medians between 39,801 and 40,115 µs. This is a new completion case.
Check larger mixed systems before generalizing.
[Checks and evidence](rustdoc-audit.md#square-report-integrity-and-mixed-rows-28-december-2026)

### Square proofs and multivariate Taylor bounds (28 December 2026)

Keep the borrowed radii and ordered gradient. An initial deterministic
replay used hash lookups in dependency order. Its eight-variable median
rose from 25,288 to 26,306 µs. A sorted vector reduces allocation and
fixes expression grouping. A trial skipped adding the initial zero for a
quadratic contribution. The retained implementation restores that addition
and its dispatch counts. Canceled variables can leave more source symbols
than term occurrences. In that case the vector uses only retained symbols.

Nine alternating optimized pairs on shared CPU 3 compared `92fb4fab5`
with this change. Centers were zero with radii 1/4. Under strict policy
the square systems used xᵢ = 0 and xᵢ² + xᵢ = 0. Interval replay used
3 + xᵢ + xᵢx₀ ≥ 0. Each call used a prepared problem and radius slice,
checked the verdict and payload lengths, then dropped the report.

| Workload | Variables | Calls per batch | Requested bytes per call | Peak extra bytes | Median µs per batch |
| --- | ---: | ---: | ---: | ---: | ---: |
| Affine system | 1 | 14,000 | 644 → 484 | 492 → 332 | 16,056 → 15,591 |
| Quadratic system | 1 | 14,000 | 1,308 → 1,148 | 900 → 740 | 49,536 → 48,126 |
| Interval replay | 1 | 14,000 | 667 → 479 | 423 → 423 | 24,333 → 22,981 |
| Affine system | 8 | 1,100 | 9,388 → 8,268 | 5,048 → 4,320 | 31,637 → 31,158 |
| Quadratic system | 8 | 300 | 30,572 → 29,452 | 12,192 → 11,552 | 29,453 → 29,452 |
| Interval replay | 8 | 1,750 | 4,068 → 2,956 | 1,656 → 1,656 | 25,365 → 24,643 |

The ranges overlap. The tests exclude analysis, stack and allocator
overhead. The timing binary grew 9,184 bytes and the diagnostic binary
shrank 2,568 bytes. Both are development probes. Recheck dense and
highly canceled rows before extrapolating.
[Checks and evidence](rustdoc-audit.md#square-box-diagnostics-and-gradient-order-28-december-2026)

### Whole-box replay and radius storage (28 December 2026)

Keep the typed interval failures and read-only report. The report takes
ownership of the supplied vector. An initial trial also copied each
radius into the validation table. Peak requested bytes rose from 828
to 884 for one variable and from 2,576 to 3,024 for eight. Borrowing
the radii and reusing the table for the final verdict avoided that growth.

Nine alternating optimized pairs on shared logical CPU 3 compared
`bc29d77e6` with this change. Each batch examined 30,000 nonnegative
constraints over origin-centered unit boxes under strict policy.
Rows were 3 + xᵢ, 3 + xᵢ² or 3 + xᵢx₀. With one variable the last
two expressions coincide. Both clients started from prepared slices,
materialized owned reports, checked the verdict and row proofs, and
dropped the reports. Values show requested bytes per call, peak extra
live requested bytes and median batch time.

| Package | Variables | Bytes before → after | Peak before → after | µs before → after |
| --- | ---: | ---: | ---: | ---: |
| Affine | 1 | 1,160 → 756 | 828 → 724 | 50,441 → 49,174 |
| Univariate | 1 | 1,128 → 724 | 828 → 724 | 54,445 → 50,956 |
| Multivariate | 1 | 1,372 → 968 | 828 → 724 | 61,891 → 58,599 |
| Affine | 8 | 7,340 → 5,292 | 2,576 → 2,384 | 140,390 → 135,823 |
| Univariate | 8 | 6,572 → 4,524 | 2,576 → 2,384 | 47,655 → 44,758 |
| Multivariate | 8 | 8,524 → 6,476 | 2,576 → 2,384 | 62,713 → 60,098 |

Timing ranges overlap. Recheck mixed sparse boxes and repeated symbols
before generalizing. Analysis, allocator metadata and stack are excluded.
The development timing and diagnostic binaries grew 17,720 and 6,224
bytes respectively. These figures establish no shipped size bound.
[Checks and evidence](rustdoc-audit.md#whole-box-replay-and-radius-diagnostics-28-december-2026)

### Univariate proof batches (28 December 2026)

Keep the read-only alpha and Krawczyk reports. Dropping rows could
previously leave a passing summary. Both APIs now check work denial.
The Krawczyk report reserves one entry per active constraint. Alpha
reserves the cached univariate count when every constraint is an
equality. This adds a scan of constraint kinds but avoids reserving
space for skipped inequalities on mixed inputs.

Nine alternating optimized pairs on shared logical CPU 3 compared
`bb2f41ee7` with the edit. Each group examined 60,000 rows in
batches of one or sixteen. Equations were x² + (4+i)x for zero-based
row i at zero, under strict policy with unit Krawczyk radius. Calls
include the summary query and drop. Figures show requested bytes per
batch, extra peak live requested bytes and median time for the group.

| Proof | Rows per call | Bytes before → after | Peak before → after | µs before → after |
| --- | ---: | ---: | ---: | ---: |
| Alpha | 1 | 963 → 243 | 963 → 243 | 56,646 → 56,748 |
| Alpha | 16 | 6,768 → 3,888 | 5,787 → 3,888 | 55,558 → 54,650 |
| Krawczyk | 1 | 1,908 → 660 | 1,908 → 660 | 93,762 → 92,478 |
| Krawczyk | 16 | 11,892 → 6,900 | 10,228 → 6,900 | 83,173 → 83,031 |

The single-row alpha median rose 0.2%. Every pair of timing ranges
overlapped. Recheck large sparse and mixed batches before generalizing.
The timing executable grew 12,184 bytes. The diagnostic executable
grew 80,576 bytes with the new receipt checks. Both are development
probes. Figures exclude analysis, allocator overhead and stack. No
shipped size or universal speed claim follows.
[Checks and evidence](rustdoc-audit.md#univariate-quadratic-proof-reports-28-december-2026)

### Center matrix failures and affine displacement storage (28 December 2026)

Keep distinct pivot and work-denial evidence in both square Krawczyk
proofs. Reuse the affine right-hand side as the displacement. A first
trial kept spare capacity through containment, raising the one-variable
peak from 628 to 636 bytes. Reserving the square dimension after accepting
the first row reduced that peak to 492 bytes.

Nine alternating optimized pairs on logical CPU 3 compared `be439778a`
with the edit. Each strict call covers proof through report destruction
on a prepared origin-centered unit box. Each row is x or x² + 4x in a
different coordinate. The table gives cumulative requested bytes per
call, peak extra live requested bytes and median batch time in µs.

| Proof | Calls | Bytes before → after | Peak before → after | µs before → after |
| --- | ---: | ---: | ---: | ---: |
| Affine, one variable | 40,000 | 908 → 644 | 628 → 492 | 49,976 → 45,835 |
| Affine, four variables | 10,000 | 3,372 → 3,180 | 1,772 → 1,772 | 66,659 → 64,747 |
| Quadratic, one variable | 40,000 | 1,308 → 1,308 | 900 → 900 | 142,688 → 146,189 |
| Quadratic, four variables | 10,000 | 9,068 → 9,068 | 4,056 → 4,056 | 255,832 → 256,373 |

The quadratic medians rose 2.5% and 0.2% with overlapping ranges on
a shared host. Revisit polling cost on larger coupled systems. The
development timing and diagnostic executables grew by 23,000 and
18,128 bytes respectively. These samples exclude analysis, allocator
overhead and stack use. They establish no shipped size or time bound.
[Checks and evidence](rustdoc-audit.md#square-krawczyk-system-failures-28-december-2026)

### Affine pivot evidence and rank storage (28 December 2026)

Keep the strict fallback because both direct solvers can isolate x = 1
in (√2 − √3)x = √2 − √3 before any rank query. Keep the incremental
minor search because it bounds the live index storage by twice the
minor order. Reconsider determinant work on tall or deficient matrices
before extending the diagnostic to larger systems.

Nine alternating optimized pairs on a shared logical CPU compared
`1060de66d` with the edit. Each rank call analyzes both matrices for
the same prepared cyclic unit rows, with x₀ first and zero constants.
The table reports peak extra live requested bytes and median batch
microseconds. Allocation figures exclude stack and allocator overhead.

| Rows × columns | Calls | Parent bytes | Edited bytes | Parent µs | Edited µs |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 × 1 | 12,000 | 720 | 520 | 16,612 | 10,950 |
| 3 × 3 | 1,200 | 3,088 | 2,824 | 8,739 | 6,917 |
| 8 × 8 | 150 | 18,088 | 17,096 | 6,415 | 6,211 |
| 2 × 5 | 1,500 | 3,016 | 2,312 | 9,374 | 5,228 |
| 8 × 16 | 16 | 2,368,616 | 26,312 | 60,921 | 764 |
| 10 × 20 | 2 | 40,841,080 | 40,872 | 108,331 | 153 |
| 16 × 8 | 1 | 1,245,424 | 28,504 | 200,217 | 195,721 |

Wide examples settle both ranks at the first minor. For the tall
examples the search must exclude every minor of order one above
the coefficient rank in the augmented matrix. A separate 20 × 10
pair went from 21,115,776 to 43,832 peak bytes but still requested
2,458,969,440 bytes cumulatively after the edit.

The rational direct probes at orders one, three and eight had matching
total requested bytes, peak live bytes and overlapping timing ranges. The development
rank executable shrank by 272 bytes. The combined direct and rank probe
grew by 252,368 bytes. These sizes are specific to the linked harnesses.
See `2026-12-28-affine-pivots/paired.log`, `timing.log` and `fullsize.log`.

### Joint equality classes (28 December 2026)

Keep the validated collection. It prevents overlapping groups from
silently overwriting each other's offsets. Consumers borrow the same
component storage and solver preprocessing can release one group at a
time. Revisit the cost if incremental graph edits require repeated
validation.

Nine alternating optimized pairs on one logical CPU compared `2b0e4d276`
with the new API. Each call validates a chain of unit offsets and either
propagates the last binding or eliminates every affine source row.
The table gives median batch times in microseconds after other checks
finished. Timed requested bytes and peak extra live bytes matched in
each pair. The timing executable shrank by 624 bytes.

| Symbols | Operation | Calls | Parent µs | Edited µs | Bytes per call | Peak bytes |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 3 | Bind | 7,000 | 21,867 | 21,377 | 4,604 | 1,912 |
| 3 | Eliminate | 7,000 | 26,366 | 26,312 | 5,368 | 1,912 |
| 32 | Bind | 656 | 21,298 | 21,625 | 31,652 | 15,088 |
| 32 | Eliminate | 656 | 40,888 | 41,154 | 49,784 | 15,088 |

One warmup left another 176 bytes live during the first elimination
batch on the parent. With 64 warmups the four successive live increases
were 712, 176, 13,384 and 4,928 bytes on both builds. Timed calls
returned to those baselines. Counts exclude stack and allocator overhead.
The sample ranges overlap. A concurrent-build run had wider timing
variation. See `2026-12-28-affine-rows/paired.log`, `busy.log` and
`cold.log` for both comparisons and the failed warmup assumption.

### Modified Newton substitution anchors (28 December 2026)

Keep strict comparison after a structural mismatch. The reordered root
and trigonometric sums and the conjugate product now seed a third
coordinate and converge before the first linear solve. At `a07857835`
they exhausted the one-iteration allowance. Exclude these changes of
outcome from comparisons of completed work.

Nine alternating release pairs on one shared logical CPU used two fixed
integer anchors and a chain of equalities. Equal anchors start at a
solution. Conflicting anchors require one step and hit the iteration
limit. Both versions gave the same respective outcomes. Times are median
batch microseconds. Requested bytes per solve and peak additional live
bytes were identical across revisions.

| Members | Anchors | Solves | Parent µs | Edited µs | Bytes per solve | Peak bytes |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 3 | Equal | 1,200 | 24,960 | 25,004 | 17,124 | 5,748 |
| 3 | Conflicting | 1,200 | 28,377 | 29,569 | 17,804 | 5,748 |
| 16 | Equal | 225 | 61,143 | 61,032 | 186,822 | 40,982 |
| 16 | Conflicting | 225 | 68,371 | 68,308 | 195,502 | 40,982 |

The three-member conflict median rose 4.2%. Sample ranges overlap.
The development timing executable grew by 112 bytes. These measurements
exclude stack use and allocator overhead. Recheck the conflict path and
expensive symbolic mismatches before specializing it. See
`2026-12-28-substitution-anchors/paired.log` and `timing.log`.

### Source signals in dense replay (28 December 2026)

Keep the source checks because direct and analyzed replay at `c2fe3806a`
disagreed on a stopped rational binding. Borrowing a single leaf across
both checks cut the added cost of looking it up twice. Compound expressions
still require a traversal on either side of successful projection. Measure
larger expression trees before deciding whether to retain signal references.

On the same workloads as the dense projection study with an unset stop
flag, nine alternating release pairs on a shared CPU measured these
median batch times in µs.
The first implementation walked even single leaves twice. Its separate
parent run is in `2026-12-28-replay-signals/walk-timing.log`.

| Operation | Rows | Calls | Parent | Single leaf borrowed once |
| --- | ---: | ---: | ---: | ---: |
| Replay | 1 | 12,000 | 5,811 | 6,282 |
| Replay | 32 | 375 | 5,339 | 5,770 |
| Solve | 1 | 1,200 | 6,731 | 6,733 |
| Solve | 32 | 37 | 2,762 | 2,826 |

The requested bytes and peak additional live requests matched the
[dense projection measurements](#dense-projection-outcomes-28-december-2026).
The development timing binary grew from 7,624,416 to 7,626,312 bytes.
These samples exclude stack and allocator overhead. See the evidence
archive's `2026-12-28-replay-signals/paired.log`.

For `(x + y)^2 - 2x` at (3, 2) with two distinct unset flags, the same
batch counts gave median replay times of 12,779 → 15,076 µs for one row
and 12,521 → 14,722 µs for 32 rows. Solve times were 22,537 → 22,420
and 15,856 → 16,278 µs. The extra traversals cost about 18% for this
replay. Both projections returned 19. See `compound.log` and
`comparisons.log` in the same record.

One warmup call left additional allocations during the first batch.
On both builds, live requested bytes grew by 352 for one-row replay
and 528 for one-row solving between warmups 1 and 64. After 64 warmups
all timed batches returned to their starting live counts. Requested
traffic and peak live increases matched between builds. These figures
exclude stack and allocator overhead.

### Dense projection outcomes (28 December 2026)

Keep the typed errors and signal checks. At `a6318a046`, cancellation
could turn a nonzero residual into numerical convergence. Nine alternating
release pairs on one shared CPU measured the same successful calls with
an unset scalar flag. Each batch verified every projected value and
dropped each result. Solves include cloning the problem, creating default
controls and completing one damped step. Times overlap across builds.

| Operation | Rows | Calls | Median µs before → after | Requested bytes per call | Peak extra live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Replay | 1 | 12,000 | 6,127 → 5,341 | 450 | 449 |
| Replay | 32 | 375 | 4,798 → 5,004 | 6,784 | 5,393 |
| Solve | 1 | 1,200 | 5,904 → 6,111 | 3,155 | 3,018 |
| Solve | 32 | 37 | 2,507 → 2,523 | 44,885 | 38,478 |

Both allocation columns were unchanged and exclude stack and allocator
overhead. The development measurement binary shrank from 7,630,368 to
7,624,416 bytes. Revisit repeated projection checks for larger systems
if replay dominates. The evidence archive retains the full samples in
`2026-12-28-dense-abort/paired.log`.

### Cancellation during constant projection (28 December 2026)

Keep the two signal checks around lossy conversion. A stopped refinement
could otherwise publish a plausible finite value. Against `cbb71c4cc`,
nine alternating release pairs on one shared-host CPU timed preparation,
estimation, output checks and drop after warmup. For 10,000 calls with
one rational constant the median changed from 3,961 to 3,759 µs without
a signal and from 3,945 to 3,770 µs with an unset signal. For 400 calls
with 64 constants the medians rose from 1,654 to 1,677 µs and from 1,655
to 1,686 µs respectively. Recheck the larger case if preparation becomes
a bottleneck. These timings exclude graph construction and cold refinement.

Requested allocation traffic and peak additional live bytes per call
stayed at 169 and 152 for one constant, 4,216 and 2,648 for 64. Graph
charges stayed at 10 and 577 units respectively. The development timing
binary grew from 6,614,128 to 6,614,368 bytes. These measurements exclude
stack and allocator overhead. See `2026-12-28-solver-scope/paired.log` in
the evidence archive.

### Manufacturing finding bindings (28 December 2026)

Keep the profile check and per-finding replay. At `0ce257278`, replacing
the profile digest in the core, DRC header and every coverage row
could leave the original finding keys attached to a clean bundle.
Reading original JSON tokens also preserves the binary64 values used
to compute those keys.

For the same clean `release-board-v1.zip` as the previous entry,
five alternating debug pairs measured the second verification after
loading on a single CPU. Median time changed from 4,603,209 to
4,589,443 µs on a shared host. Requested allocation traffic fell
from 202,823,832 to 202,821,497 bytes. Peak additional live requests
remained 3,280,290 bytes. The development probe grew from 83,041,008
to 83,469,256 bytes. These samples exclude stack and ZIP loading.
They establish no general speedup or shipped binary size.

The verifier retains the array text and borrows individual records,
decoding one geometry at a time. Revisit the array copy and canonical
sorting storage on larger reports. Keep the [binding and rounding
regressions](rustdoc-audit.md#manufacturing-finding-bindings-28-december-2026)
when comparing alternatives.

### Manufacturing readiness evidence (28 December 2026)

Keep the complete default check plan, typed coverage replay and fallible
DRC encoding. At `b1a3449f9`, a bundle could omit a passing check or
claim a failed check had emitted no findings. Packaging a nonfinite
marker could panic.

Five alternating pairs on one CPU measured a second `verify()` of the
same clean `release-board-v1.zip` after loading it. Requested allocator
traffic grew from 202,786,121 to 202,823,832 bytes per verification.
Additional live requested bytes peaked at 3,280,290 in both builds.
The linked debug probe grew from 82,843,880 to 83,041,008 bytes.
The separate report export probe grew by 248 bytes and produced
identical output, allocation traffic and peak live bytes for both
nonempty reports. These development samples exclude stack use and do not predict
shipped size or throughput.

Revisit the intermediate JSON tree and owned record strings if evidence
size becomes a limit. Preserve the string-only status and severity
checks, typed failures and exact ordering when changing decoding.
See the [audit](rustdoc-audit.md#manufacturing-readiness-evidence-28-december-2026).

### HyperDRC finding identity (28 December 2026)

Keep the shared integer encoding of binary64 millionths, explicit
waiver boundaries and checked exports. Earlier keys could suppress a
distinct marker or confuse a hole with point locations. Exact summation
also recovers units lost after a large polygon and permits intermediate
overflow followed by cancellation.

Compared with `e36141d1e`, the constructor preserved every field
except the two intentionally replaced keys on repeated triangles of
area 0.5. The probe includes creating and dropping the input and output.
Nine alternating debug pairs ran on one CPU with a counting allocator.
Traffic measures requested bytes per call. Peak measures additional
live requested bytes above the warmed baseline.

| Polygons | Calls per sample | Traffic before → after | Peak before → after | Median µs per sample before → after |
| --- | ---: | ---: | ---: | ---: |
| 1 | 4,000 | 598 → 590 | 401 → 401 | 179,143 → 148,268 |
| 64 | 160 | 25,286 → 25,286 | 17,537 → 17,537 | 100,836 → 102,504 |

Converting every term to a rational left 10,560 additional live bytes
after 4,096 repeated 64-polygon calls and 69,512 after varying the
per-call area from 0.5 + 1/8192 through 1. The retained implementation
checks whether each intermediate addition is exact and continues in
temporary rational arithmetic on the first loss. Both probes finished
with zero additional live bytes. Forcing the fallback with a first area
of 2^53 cost 45,083 requested bytes per call, peaked at 17,657 bytes
and left 120 bytes after 4,096 varying calls. Shared unit values can
still initialize inside temporary arithmetic.

The linked development probe grew from 10,655,824 to 11,433,224 bytes.
Builds ran concurrently and timing ranges overlapped. These measurements
give no release speed or process memory bound. See [finding identity](rustdoc-audit.md#hyperdrc-finding-identity-28-december-2026)
for the correctness and release checks.

### HyperDRC density windows (28 December 2026)

Keep the checked grid storage and the single rounding of the displayed
window area. On `3d04be091`, a refused 3,848-byte span allocation
aborted a 37-layer check. The new check reports geometry uncertainty
and can retry. On finite inputs, one reported area changed by one ulp
and a wide, thin window regained its correctly located warning.

For an ordinary comparison, the first layer covered the left half and
the second covered every unit cell. Full debug output matched byte for
byte, including the ordered markers and report IDs for two and 128
warnings. The independent checks used the known right-half cells.
Nine alternating debug pairs on one CPU measured whole warmed calls
under the counting allocator. Peak is additional live requested bytes
above the warm baseline. Traffic is requested bytes per call.

| Grid | Calls per sample | Traffic before → after | Peak before → after | Median µs per sample before → after |
| --- | ---: | ---: | ---: | ---: |
| 2 × 2 | 40 | 10,664 → 10,232 | 5,330 → 5,186 | 36,635 → 36,683 |
| 16 × 16 | 2 | 570,052 → 548,308 | 99,560 → 99,416 | 91,868 → 81,034 |

The queue reserves one position per piece and windows reuse a single
totals array. The linked development probe grew from 55,822,440 to
55,849,376 bytes. Builds ran concurrently and timing ranges overlapped.
These samples establish neither a release speedup nor a general resource
bound. Revisit sparse and heavily fragmented layers with native clipping.
See [the audit record](rustdoc-audit.md#hyperdrc-density-windows-28-december-2026).

### HyperDRC drawing area (28 December 2026)

Keep the checked area for profile reports. On `16313dea6` the public
report conversion gave zero on nine of twelve translated squares of
area 16. All twelve now report 16. The unit disk drawn with 128 sides
changed from 3.14033115695475429 to 3.14033115695475296, agreeing with
the rounded exact chord integral. The native decision still uses π.

The public debug consumer ran on one CPU with all features. Nine
alternating pairs measured completed conversions including ring copies
after priming the same profile. Median times in microseconds follow.

| Drawing | Calls | Parent | Checked |
| --- | ---: | ---: | ---: |
| Four-unit square at (2, 2) | 1,000 | 3,593 | 3,979 |
| Unit disk, 128 chords | 150 | 2,383 | 2,114 |

The square got slower. The two disk outputs differ. These are
diagnostic samples with no release speed claim. Without caching,
one debug run took 21,136 and 190,285 microseconds respectively.
Keep one successful rounded measurement per immutable drawing.
Multiple profiles still require exact summation, even after priming.

A separate allocator probe primed only native area before measuring
the first conversion. Summed allocation requests stayed at 304 bytes
for the square and rose from 2,288 to 161,416 bytes for the disk.
Repeated conversions used 304 and 2,288 bytes on both versions.
These counts measure allocation traffic, not peak live memory.
A separate area cache added 16 live bytes per construction. Sharing
the bounds allocation restored the measured retained bytes in all
three rounds, ending at 4,152 and 8,224 respectively. The debug
consumer grew from 54,229,824 to 54,237,936 bytes.

Revisit cold and multi-profile dyadic accumulation on large boards.
Keep the implicit closing edge, single rounding and error provenance.
See the [review and evidence](rustdoc-audit.md#hyperdrc-drawing-area-28-december-2026).

### Projected measurements and display ownership (28 December 2026)

Compared the checked slice operations at `ab42bb198` with their
unprefixed replacements. The release probe measured both area
and vertex mean, checked each answer against the square and
counted allocator requests. Each square has four or 4,096 edges
before repetition and includes the closing vertex. Repeated
inputs duplicate every vertex before that closing copy.

Seven alternating pairs after warm-up on CPU 3, fresh processes
with other host activity, gave the following medians. Each call
pair measures one slice. Requested bytes exclude fixture setup.

| Edges | Repeated | Pairs | Parent ms | Updated ms | Bytes per pair |
| ---: | --- | ---: | ---: | ---: | ---: |
| 4 | No | 500,000 | 54.274 | 28.229 | 64 → 0 |
| 4 | Yes | 500,000 | 67.438 | 65.074 | 128 → 128 |
| 4,096 | No | 1,500 | 51.043 | 30.051 | 65,536 → 0 |
| 4,096 | Yes | 1,500 | 88.809 | 63.914 | 131,072 → 131,072 |

Kept borrowed clean rings and one pass for the mean. A preliminary
version with separate coordinate checks took 84.432 ms against
74.050 ms on the small repeated case. A nonfinite running sum
cannot become finite again by adding more binary64 values or
dividing by the positive vertex count. The final check also covers
a repeated infinite closing point because the first copy contributes.
Duplicate removal still uses one fallible normalization allocation.

The timing probe grew from 7,049,776 to 7,052,056 bytes. The
development API benchmark grew from 5,591,416 to 5,593,296.
Rejected a 19,062,424-byte version that built a native contour
for setup. The benchmark now measures both traversals and
preserves the four checksums and trace summaries. Its finite
workload changed, so its timings are excluded from the comparison.

Display ownership can require a ray test per hole vertex and
per chord midpoint on contact, each linear in the candidate
material boundary. Usually the first vertex separates. The table
covers only the statistics. No claim about grouping cost, peak
memory or shipped size. See the
[projection audit](rustdoc-audit.md#projected-measurements-and-display-ownership-28-december-2026).

### Ring import and reconstruction storage (28 December 2026)

Kept checked reservations and fallible publication for native
ring promotion and materialized pair operands. Failure now stops
before returning a partial profile or evicting a valid cache key.
Reused the finite ring normalizer and closed the retained samples
in place. Parameter roots and path data have only strong owners.

Compared `bee0e55a2` with the candidate on the same development
host. A counting allocator recorded cumulative requested bytes
including the full new size on reallocation. Each policy started
in a fresh process. Each trial included Gerber export.

| Certified workload | Parent bytes | Candidate bytes | Allocation calls |
| --- | ---: | ---: | ---: |
| Pentagon, projection and recovery, strict cold | 134,864 | 134,328 | 1,106 → 1,103 |
| Same, strict first repeat | 70,966 | 70,494 | 592 → 589 |
| Same, approximate policy cold | 134,256 | 133,720 | 1,104 → 1,101 |
| Same, approximate policy first repeat | 128,144 | 127,608 | 1,010 → 1,007 |
| Circular tool, strict cold | 27,330,012 | 27,327,932 | 493,158 |
| Same, strict first repeat | 1,363,314 | 1,363,314 | 22,952 |
| Same, approximate policy cold | 27,317,404 | 27,315,324 | 493,155 |
| Same, approximate policy first repeat | 25,532,243 | 25,530,163 | 485,663 |

Strict requests can populate the ring cache. Approximate requests
can read a strict entry, even though they cannot insert one.
The pentagon kept all five directed edges, area 8 and the same
dispatch rows. Export bytes matched for both shapes. Requested
bytes do not establish peak live memory.

In seven paired unoptimized trials after warm-up on CPU 3 with
other builds running, the median for two circular-tool round
trips changed from 1,203 to 1,160 ms and the maximum process RSS
from 25,708 to 25,480 KiB. For 50 diagonal rectangular draws
the corresponding observations were 85 to 84 ms and 24,112 to
24,100 KiB. Repeating after compiler load fell gave 622 to 625 ms
for the circular tool and 48 to 47 ms for the rectangle. The sign
of the circular timing difference changed between runs.

The timing probe grew from 59,654,688 to 59,664,528
bytes. The allocation probe shrank from 60,010,584 to 60,010,360.
No shipped-size or speed claim. The earlier cold circular-tool
regression remains open. See the
[ring audit](rustdoc-audit.md#ring-import-and-reconstruction-storage-28-december-2026).

### Gerber strokes and certified line merging (28 December 2026)

Straight D01 draws select supports on the native convex aperture
in two passes. They retain short edges even when binary64
addition would round both translated vertices to the same point.
Hypercurve checks a second support only after an unresolved
predicate and requires strict proof before deleting a junction.
This changes output and failure behavior. Correctness takes
priority over the cold circular-tool cost below.

Compared `eb52d6fc3` with the candidate using unoptimized builds
without debug info. Each fresh process imports and exports the
listed number of times, split evenly between STRICT and
APPROXIMATE_512. Both directions of conversion certified.
Seven alternating pairs on CPU 3 after one warm-up pair, with
other work on the host. Times are medians per batch. Memory is
the largest process RSS across the seven runs.

| Probe | Parent µs | Candidate µs | Parent KiB | Candidate KiB |
| --- | ---: | ---: | ---: | ---: |
| 50 diagonal rectangle draws | 138,485 | 53,742 | 23,920 | 24,040 |
| 2 straight circular-tool draws | 61,443 | 645,615 | 24,488 | 25,504 |
| 50 three-flash controls | 271,490 | 267,791 | 23,768 | 23,480 |

The Gerber-only probes checked one profile per draw. The
2 × 4 mm rectangle translated by (3, 2) retained area 24 mm²
and identical bytes. The 0.15 mm disk translated by (0.75, 0)
changed starting vertex. Both policies emitted the same directed
66-vertex cycle on the export grid after cyclic alignment. Grid
agreement cannot prove native equality. The default-feature
flash control retained area 10 mm² and identical bytes. Local
probe binaries changed from 59,746,696 to 59,654,896 bytes for
draws and from 60,478,880 to 60,386,400 for flashes.

The circular-tool batch costs about 10.5 times as much. Profile
construction and reuse of certified convex rings before extending
this path. Preserve source identities and policy receipts. These
development probes establish neither shipped sizes nor general
throughput or memory bounds. See the
[stroke audit](rustdoc-audit.md#gerber-strokes-and-certified-line-merging-28-december-2026).

### Gerber repeat grids and native contacts (28 December 2026)

The reader retains borrowed aperture arguments and ordered decimal
transform and repeat records. Exact pitch alone opened false gaps
against rounded widths. Flash placement and straight contours now
carry native values alongside projection checks. Each active region
ring keeps projected points and, until its first arc, native points.
Completed rings keep native contours. Ordinary flashes parse their
dimensions on exposure. Reuse would need to account for active
scale, clearance and the subnormal construction frame.

Dark copies append directly after reserving the full destination
range. Clear copies still require temporary storage before subtraction.
Count checks and fallible growth do not bound downstream work, memory
or the number of coincident copies.

At `46d2db1b7` and with the revision, seven alternating fresh
process pairs followed a warm-up pair on CPU 3. Both policies
certified each import and export. Each workload matched the
parent's output bytes. RSS is the largest measured process
sample. All builds used the development profile without debug
information.

| Work per process | Probe bytes | Median time (µs) | RSS (KiB) |
| --- | ---: | ---: | ---: |
| 50 round trips of three rectangles with tool reuse and area checks, default features | 60,357,192 → 60,478,880 | 270,205 → 274,117 | 23,712 → 24,004 |
| Two round trips of a 4 by 2 grid, eight profiles and area 32, Gerber only | 59,619,728 → 59,735,416 | 52,116 → 53,187 | 23,756 → 23,948 |

Both medians and peak samples increased. Concurrent work and
unoptimized builds limit interpretation. These integer controls
exclude changed decimal contacts. Revisit per-exposure parsing
and the extra ring buffer on large mixed artwork. See the
[contact audit](rustdoc-audit.md#gerber-repeat-grids-and-native-contacts-28-december-2026).

### Gerber template references and decimal underflow (28 December 2026)

**Keep the source checks.** A set of borrowed macro names lives
until preflight ends. The reader checks standard parameters for
underflow while it can still distinguish a literal zero from a
lost nonzero value. This repeats binary64 parsing for standard
decimal fields. See the [template audit](rustdoc-audit.md#gerber-template-references-and-decimal-underflow-28-december-2026)
for the boundary tests.

Seven pairs of fresh x86-64 processes alternated on one CPU after
a warm-up pair. Both policies certified import and export. Each
pair produced identical bytes. Cells compare the parent with the
revised development probe. RSS is the largest sample per build.

| Work per process | Probe bytes | Median time (µs) | RSS (KiB) |
| --- | ---: | ---: | ---: |
| 50 round trips of three rectangles with tool reuse and area checks, default features | 60,323,288 → 60,357,192 | 267,106 → 268,519 | 23,860 → 23,424 |
| Two round trips with 128 macro definitions, 128 custom tools, 1,024 standard tools and one rectangular flash, Gerber only | 59,578,728 → 59,612,512 | 367,438 → 370,013 | 23,500 → 23,372 |

Both medians rose slightly. Unoptimized timings with concurrent
work do not establish a release cost or a memory improvement.
Revisit repeated decimal conversion if the dependency exposes
raw parameter spans alongside decoded values.

### Gerber aperture clearance and hole ownership (28 December 2026)

**Keep the clearance checks and ownership proof.** A polygon with
a declared hole needs a strict comparison with its inscribed disk.
Flash construction checks the scaled dimensions again. A temporary
change of units for subnormal flashes adds a native scale transform.
The [aperture audit](rustdoc-audit.md#gerber-aperture-clearance-and-hole-ownership-28-december-2026)
records the retained proof and the failures on the previous revision.

Seven pairs of fresh x86-64 processes alternated after a warm-up
pair on one CPU. Both policies certified the native work. The
outputs matched byte for byte. Each row compares the parent and
the revised development build. Times are medians per process and
RSS is the largest observed across the seven samples.

| Work per process | Probe bytes | Time (µs) | RSS (KiB) |
| --- | ---: | ---: | ---: |
| 50 imports and exports of three rectangular flashes with tool reuse and area checks, default features | 60,314,584 → 60,323,288 | 268,829 → 272,576 | 23,932 → 23,564 |
| Two imports and exports of a square with a circular hole, checking one profile and both edge counts, Gerber only | 59,555,464 → 59,564,304 | 793,228 → 796,304 | 24,232 → 24,228 |

These unoptimized controls ran alongside builds. They cannot
establish a speedup, release size or a bound on exact predicates.
Recheck repeated polygon flashes when investigating reuse of
clearance proofs.

### Gerber declaration order (28 December 2026)

**Keep the order checks.** The
[reader review](rustdoc-audit.md#gerber-declaration-order-28-december-2026)
found that later declarations could supply dimensions and units to
earlier exposures. Preflight keeps one integer key per aperture in
a temporary hash set, with checked reservation. It drops that set
before the parser allocates the document tables.

The x86-64 development probe grew from 60,295,248 to 60,314,584
bytes. Each run imported three rectangular flashes using two tools,
checked area 10, exported the result and retained all bytes 25 times
per policy. All 22,000 bytes matched and all native decisions were
certified. After warm-up, seven pairs of fresh processes alternated
on one CPU. Median time per 50 round trips was 566,164 µs before
and 546,953 µs after. Maximum sampled RSS rose from 23,756 to
23,924 KiB. Concurrent builds affected the unoptimized measurements.
This control cannot establish a speedup or bound the cost of a large
aperture table.

### Gerber command boundaries and fixed-point input (28 December 2026)

**Keep the source checks.** The
[reader audit](rustdoc-audit.md#gerber-command-boundaries-and-fixed-point-input-28-december-2026)
found misplaced flashes, discarded fields and a circular draw
interpreted as a chord. Preflight scans the source once before
parsing. It borrows ordinary input. For packed records, positive
coordinate signs or bare center offsets it reserves a byte buffer
as needed, copying unchanged runs together. An inserted separator
and mode add at most four bytes per rewritten command.

The x86-64 development probe grew from 60,202,392 to 60,295,360
bytes. Each run imported a square with a square hole, checked area
12, exported the region and accumulated all bytes 25 times under
each policy. Native decisions were certified and all 13,350 bytes
matched. Seven fresh process pairs alternated after warm-up on
one CPU. Median time per 50 round trips increased from 160,181
to 163,971 µs. Peak RSS across the samples increased from 22,880
to 23,188 KiB. Concurrent builds and unoptimized code limit this
control. Recheck large packed layers and peak normalization storage
when reviewing the parser dependency.

### Gerber output grid and layer failures (28 December 2026)

**Keep single rounding and contour checks.** The
[writer review](rustdoc-audit.md#gerber-output-grid-and-layer-failures-28-december-2026)
reproduced coordinate drift, field overflow and lost or reversed
material. Each contour now retains grid indices and one reusable
exact point buffer proportional to the sample count. Each axis
uses checked fixed decimal formatting. Hypercircuit allocates a
boxed I/O cause on layer export failure.

The x86-64 development probe grew from 60,051,992 to 60,203,520
bytes. A four millimeter square with a centered two millimeter
square hole produced matching bytes and certified native decisions
for 25 exports per policy. Seven fresh process pairs alternated
after warm-up on one CPU. Median time per 50 exports increased from
16,798 to 21,413 µs. Maximum RSS was 23,052 and 23,000 KiB.
These are unoptimized controls with concurrent builds. Measure
larger boards and evaluate direct extraction of the rounded integer
in Hyperreal before optimizing the decimal conversion.

### Gerber pen coordinates and arc directions (28 December 2026)

**Keep the grid pen and projection checks.** The
[reader review](rustdoc-audit.md#gerber-pen-coordinates-and-arc-directions-28-december-2026)
reproduced a false full circle, reflected material on the wrong side
and unintended empty regions. Two i128 components replace two f64
components for the source pen. Orientation uses the shared strict
predicate on source coordinates. Checking sampled boundaries can
visit all their points if they are collinear.

The x86-64 development probe grew from 60,033,552 to 60,045,448
bytes. It imported a clockwise quarter sector, materialized all
34 vertices, formatted the ordered dyadic coordinates and exported
the region under each import policy. Both decisions were certified
and all 26,570 bytes of records and exports matched. Seven fresh
process pairs alternated after warm-up on one CPU. Median time
went from 53,016 to 52,361 µs and maximum RSS from 23,516 to
23,672 KiB. Concurrent builds and unoptimized code limit this
comparison to a control. Recheck on workloads with many incremental
commands, tiny arcs and multiple image transforms.

### Gerber region arc endpoints (28 December 2026)

**Keep the resolved vertex and pen position together.** The
[reader review](rustdoc-audit.md#gerber-region-arc-endpoints-28-december-2026)
found a displaced edge, an extra closing segment and a false
radius failure. The interpreter now streams interior samples into
the ring and stores the command endpoint once. Aperture strokes
no longer allocate or clone the unused region samples.

For a clockwise quarter turn ending at (2, 0) mm, both readers
produced the same 34 edges and certified the decisions under both
policies. The ordered vertex records and exports matched byte for
byte (26,570 bytes combined). Each fresh process imported both
ways, extracted and formatted the boundary and exported it.
Seven alternating pairs followed warm-up on one x86-64 CPU.
Median time went from 30,324 to 29,956 µs and maximum RSS from
23,648 to 23,640 KiB. The development probe grew from 60,033,376
to 60,033,552 bytes. Concurrent builds and the unoptimized
profile limit interpretation. These measurements cover one
unchanged drawing. Revisit when the sampling rule changes.

### Gerber profile arcs (28 December 2026)

**Keep the integer radius and sweep checks.** The
[profile review](rustdoc-audit.md#zone-operations-layer-images-and-gerber-arcs-28-december-2026)
reproduced unequal projected radii and a changed sweep. The new
radius diagnostic retains a signed 128-bit squared difference.
With owned strings for the new segment labels the fabrication
error grew from 48 to 64 bytes on x86-64. Boxed string slices
restored 48 bytes. This excludes heap storage.

Each unoptimized run encoded a quarter circle, a major arc,
a diameter spanning the ten-digit coordinate range and a full
circle 500 times. All 163,000 bytes matched the earlier writer.
The arc probes share the zone and layer changes. Each comparison
used seven alternating pairs after a warm-up on one CPU.

| Probe | Earlier writer (µs) | Checked writer (µs) | Peak RSS for each (KiB) | Earlier / checked test bytes |
| --- | ---: | ---: | ---: | ---: |
| String labels | 42,351 | 44,544 | 12,844 | 58,554,104 / 64,989,480 |
| Boxed labels | 81,445 | 88,251 | 12,772 | 58,554,104 / 64,996,344 |

The median increased in both comparisons. Concurrent build and
test loads varied across runs. Compare within each row only.
The development binaries include new tests and a Gerber reader
control. Measure optimized package export separately before
attributing a cost to a shipped binary.

### Zone operations and layer images (28 December 2026)

**Keep the boxed composition error.** On the x86-64 development
build, storing it inline increased both layer records from 48
to 64 bytes and the fabrication error from 48 to 56 bytes. A box
restored their original sizes and kept the assembly omission at
88 bytes. The failed path owns a heap allocation for the cause.
The original message string also owned storage. These measurements
cover the records themselves and exclude heap payloads.

The [zone audit](rustdoc-audit.md#zone-operations-layer-images-and-gerber-arcs-28-december-2026)
used a six-unit square with two side-two cutters, one interior
and one disjoint. Each run screened both, composed the fill and
retrieved both boundaries 20 times per policy. The first result
under each policy had identical ordered line starts and certified
receipts across revisions. Each process consumed 320 edges.

| Revision | Median time (µs) | Peak process RSS (KiB) | Test executable (bytes) |
| --- | ---: | ---: | ---: |
| `87467dfa9` | 168,959 | 22,204 | 54,064,352 |
| Typed zone and layer failures | 154,920 | 22,424 | 54,545,496 |

Seven alternating pairs followed a warm-up pair on one CPU.
RSS covers the whole process. The unoptimized test binary includes
new regressions. These observations cannot establish a speedup
or a shipped size change. Recheck larger pours and the cost of
retaining many failure records separately.

### Drill subtraction and copper replay (28 December 2026)

**Keep the typed failures and per-layer cut history.** The
[drill audit](rustdoc-audit.md#drill-subtraction-and-copper-replay-28-december-2026)
covers a later cut lost during replay. A separate development probe
on x86-64 measured the successful whole-cutter path. Each run built
a six-unit square and a diameter-two drill at (3,3) once per policy,
then subtracted it ten times from the original square per policy.
Timing includes setup and retrieval of all 160 boundary pieces.
For the first result under each policy, the ordered line and rational
quadratic families, start coordinates and certified receipt matched
across revisions.

| Revision | Median time (µs) | Peak process RSS (KiB) | Test executable (bytes) |
| --- | ---: | ---: | ---: |
| `41f477b71` | 59,001 | 23,224 | 54,000,912 |
| Typed drill failures | 58,375 | 23,724 | 54,054,656 |

Seven alternating pairs followed one warm-up pair on a single CPU.
The unoptimized executable includes new tests and RSS covers the
whole harness. These measurements establish neither a speedup nor
a shipped size change. Measure replay costs separately on boards
with many features and multiple failed drills.

### Straight PCB strokes and drill review (28 December 2026)

The [stroke audit](rustdoc-audit.md#straight-pcb-strokes-and-drill-review-28-december-2026)
keeps both attempts on a failed capsule retry. A development
probe on x86-64 built 40 width-two segments from (0,0) to (4,0)
per policy and consumed all 480 boundary pieces per run. The
first boundary under each policy had the same ordered line and
rational quadratic families, vertices and certified receipt in
both builds.

| Revision | Median time (µs) | Peak process RSS (KiB) | Test executable (bytes) |
| --- | ---: | ---: | ---: |
| `b998f8f0b` | 207,273 | 22,764 | 53,873,872 |
| Typed stroke failures | 206,922 | 22,900 | 53,946,232 |

Seven alternating pairs followed one warm-up pair on a single CPU.
RSS includes the harness and executable size includes new tests.
These observations cannot establish a speedup or a shipped size
change. Measure longer routes and failed retry chains separately.

### Profile admission failures (28 December 2026)

**Keep the typed cause.** The [profile audit](rustdoc-audit.md#profile-admission-failures-28-december-2026)
found that a failed contour or blocked region could select the
same stroke retry. Move the contour into region admission and
preserve the actual failure. On x86-64, a geometry development
probe constructed a 4 × 3 rectangle 40 times per policy and
read all 320 boundary edges per run. The exact vertices and
certainty matched under strict and approximate policies.

| Revision | Median time (µs) | Peak process RSS (KiB) | Test executable (bytes) |
| --- | ---: | ---: | ---: |
| `03867ccda` | 54,107 | 20,604 | 53,787,320 |
| Typed failures | 54,283 | 20,608 | 53,873,736 |

Seven alternating pairs after warm-up do not establish a speedup
or isolate the effect of removing a clone. Peak RSS includes the
harness. Recheck the cost on larger polygons and shipped builds.

### Projected stroke caps and Gerber profiles (28 December 2026)

**Keep the corrected contacts.** The
[stroke audit](rustdoc-audit.md#projected-stroke-caps-and-gerber-profiles-28-december-2026)
found 21, 26, 19, 18 and 28 boundary pieces for five two-point
strokes on `5f11329ae`. All five now have 26. Each development
probe constructed the five strokes twice under strict policy and
materialized their boundary paths. Seven alternating x86-64 runs
after warm-up gave the following costs.

| Variant | Median time (µs) | Peak process RSS (KiB) | Test executable (bytes) |
| --- | ---: | ---: | ---: |
| Parent | 202,857 | 24,484 | 53,733,288 |
| Corrected | 87,888 | 22,752 | 53,794,040 |

The boundary changed, so these timings cannot establish a speedup
for equivalent work. Peak RSS includes the harness. Recheck release
cost and the frequency of fallback on longer mixed routes. The
probe does not time Gerber encoding.

### Mixed route projection (28 December 2026)

**Keep the filtered comparison.** The
[route audit](rustdoc-audit.md#mixed-route-projection-28-december-2026)
reproduced lost bends and scalar failures on `61141d643`.
A geometry development probe projected the cubic (0,0), (0,4),
(8,4), (8,0) at 0.01 source units. All three variants returned the
same 32 vertices. After warm-up, seven alternating x86-64 runs on
one CPU gave these medians for 64 projections per process.

| Variant | Time (µs) | Development executable (bytes) |
| --- | ---: | ---: |
| Parent | 5,276 | 53,561,616 |
| Strict predicate on every leaf and split | 151,974 | 53,688,792 |
| Filter with strict fallback | 6,017 | 53,728,152 |

The filtered run cost 14% more than the parent on this example.
Peak process RSS was 13,136 KiB in all three series, which cannot
resolve allocation differences within the projection. Executables
include tests. Recheck release workloads and the fallback rate for
small chords before further optimization.

### PCB preview projections (28 December 2026)

**Keep the checked conversion.** The
[preview audit](rustdoc-audit.md#pcb-preview-projections-28-december-2026)
found a silent zero and overflows in derived geometry. Against
`e9ad74584` the x86-64 development probe grew from 51,955,112
to 51,971,600 bytes. Both versions wrote the same 1,217-byte
two-layer SVG with 59 projections. After a warm-up pair, seven
alternating process pairs gave median times of 71,129 and 78,672
µs per 256 renders and peak RSS of 12,852 KiB for both. The
local debug probe ran alongside builds. It gives no release
performance bound. Recheck symbolic-heavy boards and long replay
histories at phase close.

### Routing JSON numbers (28 December 2026)

**Keep checked projection and verbatim decimal tokens.** The
[routing review](rustdoc-audit.md#routing-json-numbers-28-december-2026)
found lost digits and ambiguous imports. On x86-64 the two-resistor
development probe grew from 54,581,872 to 54,676,720 bytes against
`959957760`. Both emitted the same 1,706-byte request. Across seven
alternating pairs after a warm-up pair, median time for 256 exports
fell from 323,936 to 291,988 µs. Peak process RSS was 21,548 and
21,600 KiB respectively. These are local debug observations with
concurrent builds. They establish no release speed or memory bound.
Recheck larger obstacle lists and symbolic inputs at phase close.

### Retained polynomial inputs (28 December 2026)

**Keep the smaller native fixtures.** The
[retained input review](rustdoc-audit.md#retained-polynomial-inputs-28-december-2026)
found that even a single Sturm count retained an unused quadratic
and an evaluation site. Isolated x86-64 workers recorded the
following live input payloads in bytes. All 16 operations retained
the same operands needed by the computation and the same checks.

| Native workload | At `b3dff3300` | Current |
| --- | ---: | ---: |
| Discriminant, both counts and isolation | 416 | 192 |
| Evaluation and second derivative | 416 | 232 |
| Resultant and GCD | 416 | 368 |
| Sum, difference, product, remainder and composition | 416 | 408 |
| Square-free degree | 192 | 192 |
| Bivariate evaluation | 608 | 360 |
| Bivariate elimination | 608 | 528 |

Rejected capturing polynomial pairs by value. For the sum,
the first change lowered retained payload to 376 bytes but
raised peak setup from 476 to 612. Sharing the immutable pair
brought the peak to 460 and reduced setup traffic from 884 to
652. Across the 16 operations, setup traffic decreased in every
case and setup peak never increased. The GCC 14.2 `-O3` development
benchmark object grew from 329,902 to 333,255 text bytes. Data
stayed at 12,512 bytes.

Native probes at zero, one and eight calls matched the parent for
operation traffic, peak growth and residual bytes. Teardown after
zero calls left zero bytes. At eight calls the independent worker
measurements agreed and the Hyper measurements were unchanged.
The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md#arithmetic)
reproduces leaks of 192 bytes per GCD, 256 per Sturm count and
808 per bivariate elimination on this build. Recheck those costs
when the upstream implementation changes. The short timing samples
check report generation only.

### Polynomial comparison queries (28 December 2026)

**Keep the significant coefficient checks.** The
[polynomial query audit](rustdoc-audit.md#polynomial-comparison-queries-28-december-2026)
found that a padded divisor could stop reduction and crash CORE.
Scanning high zeros before construction also avoids copying
and converting them. After one warmup, eight native evaluations
of 3 + 2x at 7 each delivered 17 exactly once. The tracked bytes
below exclude the caller's arrays. Both builds ended with zero
tracked bytes live in this probe.

| Coefficient slots | Traffic at `d5ca0cafc` | Current traffic | Previous peak | Current peak |
| --- | --- | --- | --- | --- |
| 2 | 2,464 | 2,464 | 188 | 188 |
| 65,536 | 46,138,400 | 2,464 | 4,194,344 | 188 |

The x86-64 development oracle object grew from 263,627 to 265,331
text bytes with GCC 14.2 at `-O3`. Data stayed at 5,576 bytes.
This includes the degree and status checks. They bound specific
integer expressions in CORE. Intermediate growth remains unbounded.

In separate debug workers, all 16 retained polynomial and bivariate
fixtures on both sides matched the parent for live payload, setup
peak, operation peak growth, traffic and residual after eight
iterations. CORE still left 1,536 tracked bytes after the GCD,
2,048 after each Sturm count and 6,464 after bivariate elimination.
R4 in the [upstream report](../../crates/comparisons/CORE_BUG_REPORT.md)
isolates a pseudo-division leak. Other residuals need separate
attribution. Revisit after upstream fixes. The short timing runs
support no speed claim.

### Real expression observations (28 December 2026)

**Keep the checked projections.** The
[real comparison audit](rustdoc-audit.md#real-expression-observations-28-december-2026)
found that the one-shot CORE path requested binary64 while retained
CORE and Hyper could stop at expression construction. The 26
projection workloads now verify a common numerical target each
iteration. Their old and new costs cover different work.

The isolated debug workers measured the following tracked fixture
payloads in bytes on x86-64. Each arrow starts at `8221f5dae`.
The native constructor now retains only the operands used by the
query. The Rust closures carry the checks.

| Query | CORE live | Hyper live | CORE setup peak |
| --- | --- | --- | --- |
| Elementary unary | 1,248 → 424 | 160 → 192 | 1,288 → 480 |
| Binary arithmetic | 1,248 → 824 | 312 → 344 | 1,288 → 872 |
| Seventh power | 1,248 → 416 | 312 → 184 | 1,288 → 480 |
| Constants | 16 → 24 | 0 → 40 | 1,288 → 24 |
| Sine sign | 1,248 → 408 | 152 → 160 | 1,288 → 480 |
| Integer bounds | 1,248 → 424 | 152 → 192 | 1,288 → 480 |

Evaluating the projection can cost much more than constructing
the expression. Over eight arcsines of 1/3, Hyper's tracked
operation traffic including reallocations rose from 2,848 to
491,832 bytes and peak growth from 576 to 8,192 bytes. After
drop, 4,648 bytes remained live compared with 520 before. These
measurements do not identify the owners of residual storage.
CORE's traffic rose from 14,080 to 21,592 bytes and peak growth
from 888 to 1,400 bytes, with zero residual. For sine sign and
both integer bounds each library retained its prior operation
traffic, peak growth and residual.

With GCC 14.2.0 the development oracle object gained 1,431 text
bytes and the benchmark object lost 17,449. No shipped target
changed. Revisit the Hyper inverse trigonometric conversion path
at the next comparison review using the same completed projection.

### Rational arithmetic and ordering (28 December 2026)

**Keep exact answers and shorten target lifetimes.**
The [rational audit](rustdoc-audit.md#rational-arithmetic-and-ordering-28-december-2026)
found a wrong sign in an unnormalized CORE reciprocal. The nine
checked workloads retain independent answers. Extracting the order
code or integer parts before building the native operands avoids
keeping the parsed target alive during fixture construction.

Tracked payload bytes from isolated debug workers follow. Live
figures compare `4e6607104` with the final checked fixture. Both
checked versions have identical live payloads. The setup peak
column compares the first checked version to the final one.

| Workload | CORE live | Hyper live | CORE setup peak |
| --- | --- | --- | --- |
| Four binary operations | 176 → 256 | 232 → 344 | 256 → 256 |
| Three unary operations | 176 → 176 | 120 → 232 | 176 → 176 |
| Compare | 176 → 176 | 224 → 232 | 264 → 176 |
| Parts | 176 → 168 | 112 → 224 | 240 → 168 |

Operation traffic including reallocations and peak growth matched
in all three versions for each library and workload over eight
iterations. All residuals were zero. GCC 14.2.0 development object
text grew 158 bytes in the oracle and fell 1,441 bytes in the
benchmark against the parent. The final benchmark used 548 more
text bytes than the first checked version. The additional checks
change the workload. Short timing samples support no speed claim.
Revisit fixture costs when extending the retained input domain.

### Cartesian complex arithmetic (28 December 2026)

**Keep the exact targets and independent component copies.**
The [Cartesian review](rustdoc-audit.md#cartesian-complex-arithmetic-28-december-2026)
reproduced a native abort after a failed shared copy. Separate
components allow retry. Both libraries now check the expected
fraction for each result component on every iteration.

Tracked live fixture bytes in isolated debug workers changed as
follows from `da70d77fb` to the checked workloads. The four binary
operations have identical setup sizes within each implementation.

| Workload | CORE | Hyper |
| --- | --- | --- |
| Binary operations | 304 → 496 | 616 → 840 |
| Squared norm | 304 → 248 | 304 → 416 |

The native norm fixture now omits the second operand. Over eight
iterations of each case, operation allocation and reallocation
traffic, peak growth and residual bytes were unchanged on each
side. Native residuals were zero. Hyper residuals ranged from
312 to 1,952 bytes. The two development objects for the oracle
and retained loop decreased in text by 1,209 and 2,052 bytes
respectively with GCC 14.2.0. These are different workloads.
The short Criterion runs check reporting and support no speed
claim. Revisit setup storage if the fixture domain grows.

### Vector and matrix output checks (28 December 2026)

**Keep shared binary inputs.** The [linear review](rustdoc-audit.md#vector-and-matrix-output-checks-28-december-2026)
found that old retained loops stopped at native results. For 17
workloads both libraries now check every projected component.
The first checked native version captured both containers by
value. Copying the callable copied each entry again. Constructing
the pair once in shared storage lowered setup peaks for all 13
binary cases at a cost of 24 or 32 additional live bytes per pair
over the first checked version. Unary calls omit the second operand.

These are tracked CORE payload bytes from isolated debug workers.
The three columns for each measure show the archived workload at
`ec5baaf90`, initial checked closures and final checked closures.

| Workload | Live after setup | Setup peak |
| --- | --- | --- |
| Vector 2 sum | 352 → 360 → 384 | 456 → 560 → 464 |
| Vector 3 cross | 480 → 492 → 516 | 624 → 776 → 616 |
| Matrix 3 product | 1,232 → 1,260 → 1,292 | 1,393 → 2,048 → 1,292 |
| Matrix 4 product | 2,088 → 2,144 → 2,176 | 2,361 → 3,520 → 2,176 |
| Matrix 4 transpose | 2,088 → 1,120 → 1,120 | 2,362 → 2,224 → 2,224 |
| Matrix 4 determinant | 2,088 → 1,060 → 1,040 | 2,364 → 2,104 → 2,080 |

The smallest native sum still cost eight extra peak bytes against
the archive. Hyper live fixture payload fell by 19–795 bytes.
Across eight repetitions, allocation and reallocation traffic and
peak growth stayed equal to the archived measurements for each
library and operation. Native residuals were zero. Hyper residuals
fell by 208 bytes for the order-three transpose and determinant,
and held steady elsewhere. These are payload observations under the
comparison worker's allocator. The new oracle and retained object
text sections shrank by 58 and 2,149 bytes against the parent.
Retained data shrank by 256 bytes. The shared version adds 394
text bytes over the first checked version. These are development
objects. No speed claim follows from the short reporting runs.

### Signed measures and circle queries (28 December 2026)

**Keep the defining-triple guard and complete projections.** The
[comparison review](rustdoc-audit.md#signed-measures-and-circle-queries-28-december-2026)
reproduced two process exits. Checking orientation before constructing
the native circle makes both inputs recoverable. The retained fixture
now builds that circle each iteration. Wedge and both determinant
fixtures now evaluate the native expression through binary64 conversion.
The wedge also uses the same planar determinant as the one-shot call.

Isolated debug workers measured these CORE payload bytes at
`8c3371664` and after the change. Traffic includes reallocation
requests over eight repetitions. All native rows had zero residual.

| Operation | Fixture live | Loop traffic | Peak growth |
| --- | ---: | ---: | ---: |
| Planar wedge | 352 → 2,480 | 1,920 → 19,264 | 216 → 2,408 |
| Planar determinant | 2,472 → 2,480 | 6,272 → 19,264 | 784 → 2,408 |
| Circle side | 3,384 → 3,272 | 31,872 → 37,248 | 3,584 → 3,584 |
| Spatial determinant | 4,880 → 4,872 | 54,720 → 63,488 | 5,592 → 7,920 |

The two native orientation fixtures each saved eight bytes with
unchanged loop traffic and peak growth. Hyper fixture changes ranged
from −29 to +8 bytes. Hyper traffic, peak growth and residuals
were unchanged across all six cases. Residuals ranged from 520 to
2,928 bytes. The oracle and retained object text sections grew by
626 and 88 bytes. Retained data shrank by 64 bytes. These are
development artifacts. The change in completed work precludes a
speed comparison with the archived runs.

### Vector scalar projections (28 December 2026)

**Keep the rational accumulator and checked projections.** The
[comparison review](rustdoc-audit.md#vector-scalar-projections-28-december-2026)
reproduced a stack failure at 65,536 components. A single sum
followed by one root completed that case on the same 2 MiB stack.
The first Rust fixture stored space for the largest pair in every
case. Specializing the closure at setup reduced tracked live payload
on all six inputs, including 656 to 328 bytes for the planar norm.
Rust now pays for a boxed call in the timing loop.

Each entry gives tracked payload bytes at `9721113f3` and with
the new projection checks. Isolated debug workers ran eight
iterations per norm. Traffic includes requested reallocations.

| Library and dimension | Fixture live | Loop traffic | Peak growth | Live after drop |
| --- | ---: | ---: | ---: | ---: |
| CORE 2 | 872 → 184 | 7,360 → 8,000 | 888 → 800 | 0 → 0 |
| CORE 3 | 1,280 → 248 | 9,152 → 9,536 | 1,112 → 912 | 0 → 0 |
| CORE 4 | 1,672 → 312 | 10,944 → 10,176 | 1,336 → 912 | 0 → 0 |
| Hyper 2 | 636 → 328 | 800 → 800 | 592 → 592 | 1,008 → 800 |
| Hyper 3 | 940 → 480 | 2,144 → 2,144 | 1,432 → 1,432 | 1,984 → 1,672 |
| Hyper 4 | 1,244 → 632 | 3,032 → 3,032 | 1,504 → 1,504 | 2,192 → 1,776 |

Dot fixtures retained 24 fewer bytes for CORE and three fewer
for Hyper. Their loop traffic, peak growth and residuals were
unchanged. Residuals include state retained by the process.
The development oracle and benchmark object text changed by
−172 and +209 bytes on x86-64. Benchmark data fell by 80 bytes.
No shipped binary changes. These samples give no total memory
bound or speed comparison across the different output contracts.
Revisit the adaptations if the upstream templates change.

### Verified inverse products (28 December 2026)

**Keep the exact checks in the comparison harness.** The
[review](rustdoc-audit.md#verified-inverse-products-28-december-2026)
found a wrong divisor hidden by binary64 rounding. Both sides now
materialize an inverse and check both products. The retained input
omits the unused second matrix. The development oracle and benchmark
objects grew by 1,219 and 1,495 text bytes on x86-64, with unchanged
data and BSS. No shipped artifact changes.

These isolated debug workers ran eight iterations per input. Each
cell gives tracked payload bytes on `fa0f38e98` and after the change.
Traffic includes requested reallocations during the loop.

| Library and order | Fixture live | Loop traffic | Peak growth | Live after drop |
| --- | ---: | ---: | ---: | ---: |
| CORE 3 | 1,240 → 600 | 129,024 → 187,136 | 3,184 → 3,184 | 0 → 0 |
| CORE 4 | 2,096 → 1,032 | 305,792 → 425,344 | 5,536 → 5,536 | 0 → 0 |
| Hyper 3 | 2,039 → 1,368 | 2,016 → 2,016 | 2,016 → 2,016 | 3,160 → 2,952 |
| Hyper 4 | 2,503 → 1,704 | 13,312 → 13,312 | 1,664 → 1,664 | 936 → 936 |

The residuals include state retained by the process. These measurements
do not identify leaks or bound total memory. The old workloads lacked
the product checks and CORE omitted normalization. The latency samples
exercise reporting only. Revisit this cost if the workloads change.

### Spatial triangle observations (28 December 2026)

**Keep exact support checks and the clipping guard.** The
[comparison review](rustdoc-audit.md#spatial-triangle-observations-28-december-2026)
found invalid native hits and a path to temporary polygon storage.
Against `b4d6af833`, retained setup for each of the seven Boolean
queries used 4,856–7,280 live payload bytes, down from 8,048.
The eight-iteration retained runs requested 1,560–13,664 more bytes
including setup. Direct calls requested 5,664–14,432 more bytes per
query. One and eight iterations reproduced the same native pair
residuals on both revisions. The other six operations left zero
tracked live bytes after teardown and MPFR cache release.

The development oracle, retained benchmark and memory worker objects
grew by 2,046, 3,687 and 579 text bytes respectively on x86-64.
Benchmark object data fell by 80 bytes. The measurements cover
C++ and GMP requests and unlinked optimized objects. They establish
no latency or shipped binary claim. Revisit the guards if the pinned
native predicates or their ownership rules change.

### Spatial comparison queries (28 December 2026)

**Keep support checks before native construction and division.** The
[review](rustdoc-audit.md#spatial-comparison-queries-28-december-2026)
reproduced three process exits on the parent. Retained spatial
queries now build only the requested operands. Plane checks evaluate
the exact normal. The comparison oracle and benchmark objects gained
2,393 and 3,925 text bytes respectively against `699ea05ef` with the
same x86-64 C++ release flags. Benchmark object data fell by 240 bytes.
These are unlinked development objects. The comparison package is
outside the shipped workspace. No latency or peak memory conclusion
follows from these sizes. Revisit the checks if the external oracle
changes its handling of collapsed geometry.

### Planar comparison metrics (28 December 2026)

**Keep checked projections and singleton handling.** The
[review](rustdoc-audit.md#planar-comparison-metrics-28-december-2026)
reproduced four native process exits and different disk gaps for
the same pair in opposite orders. Compared with `b59509172`, the
development probe gained 3,476 text bytes on x86-64. The isolated
segment sign now avoids constructing an unused circle. Requested
C++ and GMP bytes fell from 11,472 to 7,992 and peak live bytes
from 8,672 to 6,832. The five ordinary projection cases requested
64 to 256 more bytes each. Peak increases ranged from 0 to 112
bytes. The cancellation control requested 152 more bytes with
unchanged peak. Each case returned to zero tracked live bytes
after cache release.

Eight alternating process pairs on one CPU ran 2,000 calls per
sample. The median segment sign fell from 9.96 to 6.95 µs. On
the segment distance fixture, checking projection raised the
median from 24.34 to 29.38 µs. The corrected cancellation case
took 34.25 µs. The parent gave the wrong value. These measurements
cover native comparison fixtures only. Revisit the projection
cost at the next harness review.

### Planar circle radius validation (28 December 2026)

**Keep the domain check.** The
[circle review](rustdoc-audit.md#planar-circle-radius-validation-28-december-2026)
found invalid and unresolved inputs reaching certified relations.
Borrowed rational signs require no predicate dispatch. The optimized
probe retained all 36 valid rational traces when run separately.
Rejecting invalid inputs earlier can change later scalar cache hits
in mixed workloads. Symbolic radii now require a sign decision.

Relative to `5790861fd`, all-feature Hyperlimit release archive text
grew from 1,215,304 to 1,220,435 bytes on this x86-64 host. Data stayed
at 4,288 bytes. The stripped development probe grew from 2,531,648 to
2,533,824 bytes including result formatting. Shipped size, throughput
and peak memory remain unmeasured. Revisit at the next coordinated
release or when changing radius representation.

### Closed balls and spatial thresholds (28 December 2026)

**Keep the typed radius failure and scalar comparisons.** The
[ball review](rustdoc-audit.md#closed-balls-and-spatial-thresholds-28-december-2026)
distinguishes invalid input from unresolved signs and separates
closed-ball incidence from threshold comparisons. All 46 paired
queries retained their dispatch paths and counts in debug and
optimized builds.

Relative to `f009472a6`, all-feature release archive text fell from
1,216,362 to 1,215,304 bytes in Hyperlimit and rose from 613,314 to
613,344 bytes in HyperSDF on this x86-64 host. Data stayed at 4,288
and 8,264 bytes respectively. The stripped development probe fell
from 2,503,240 to 2,499,544 bytes. Its output includes the changed
diagnostic formatting. These measurements leave shipped size,
throughput and peak memory open. Recheck at the next coordinated
release or if the distance dispatch changes.

### Distance receipts and circle contacts (28 December 2026)

**Keep the guard evidence and distinguish endpoint positions.**
The [distance review](rustdoc-audit.md#distance-receipts-and-circle-contacts-28-december-2026)
found a certified equality for a strictly smaller squared distance.
The repaired query retains the approximation used to select the
endpoint. The circle classifier now distinguishes nine geometric
cases using the same comparisons. All recorded paths and counts
matched `e7938f8b4` on the 52 debug queries.

On this x86-64 build, the all-feature release Hyperlimit archive
gained 667 bytes of text (1,215,695 to 1,216,362). Data stayed at
4,288 bytes. Hypertri text and data were unchanged. Two stripped
development clients grew from 2,560,096 to 2,561,200 bytes and
from 2,465,240 to 2,471,040 bytes. The second isolates a very short
segment, including symbolic and rational descriptions. Ten benchmark
smoke cases passed on each revision. Shipped size, throughput and
peak memory remain unmeasured. Recheck the costs if the distance
queries gain another projection or endpoint test.

### Planar line and segment observations (28 December 2026)

**Keep exact arity and resolve ambiguous zero projections.** The
[planar review](rustdoc-audit.md#planar-line-and-segment-observations-28-december-2026)
found an extra input point constructed on axis queries and a nonzero
projection of the origin. The C11 probes compare the native one-shot
calls with `bd26433ef`. On a horizontal line the adapter now reads
two points. Requested C++ and GMP bytes fell from 3,200 to 2,480
and peak live bytes fell from 2,872 to 2,152. Resolving the origin
cost 80 additional requested bytes and 32 additional peak bytes.
The other nine fixtures had unchanged allocation counts, traffic and
peaks. Each returned to zero tracked live bytes after cache release.
Development probe text grew by 3,104 bytes.

Eight alternating process pairs on one CPU ran 2,000 checked calls
per sample. The median axis query fell from 4.38 to 3.62 µs. The
corrected origin projection took 42.35 µs compared with 38.82 µs
for the incorrect result. The small nonzero point rose from 14.50 to
15.05 µs with overlapping sample ranges. Revisit refinement cost
if large cancelling coordinates become frequent. Neither Rust caller
cost nor shipped geometry performance was measured by these probes.

### Linear comparison projections (28 December 2026)

**Keep direct rational construction and checked projection.** The
[linear review](rustdoc-audit.md#linear-comparison-projections-28-december-2026)
found four allocation aborts and a successful infinity. Eight small
release probes produced the same bits as `190f0c367`. Rust still
allocates once for a returned vector or square and zero times for
a scalar or triple. Requested native bytes include the C++ and GMP
hooks. Each measurement ended with zero tracked bytes live.

| One-shot call | Native bytes before → after | Peak bytes before → after | Median ns before → after |
| --- | ---: | ---: | ---: |
| Dot product | 1,344 → 1,008 | 592 → 544 | 2,062.5 → 1,832.5 |
| Norm | 4,152 → 4,152 | 4,024 → 4,024 | 4,358 → 4,450.5 |
| Cross product | 1,584 → 1,584 | 1,224 → 1,224 | 2,914.5 → 2,983 |
| Vector sum | 1,464 → 1,128 | 696 → 648 | 2,118 → 1,818.5 |
| Matrix product | 6,248 → 5,240 | 2,144 → 2,000 | 11,529 → 10,758 |
| Transpose | 2,024 → 1,520 | 1,160 → 1,088 | 2,597.5 → 2,209.5 |
| Determinant | 3,660 → 3,156 | 1,372 → 1,300 | 6,550.5 → 6,049 |
| Augmented Bareiss | 17,640 → 17,136 | 3,832 → 3,760 | 34,622.5 → 34,186 |

Eight rounds on one CPU alternated process order with 4,000 checked
calls per sample. CORE's triple constructor skips an explicit zero
pass. The generic fill took 3,053.5 ns for the cross product. Norm
and cross medians remain about 2% above the parent with overlapping
ranges. Recheck if these workloads dominate a larger campaign. Probe
text changed from 1,548,774 to 1,114,820 bytes across different link
boundaries. The development probes establish neither shipped size
effects nor the cost of equivalent completed inversions.

### Decimal comparison results (27 December 2026)

**Keep the synchronous receiver and checked decimal conversion.** The
[text review](rustdoc-audit.md#decimal-comparison-results-27-december-2026)
reproduced partial integer success on allocation failure. Reconsider
the transfer if the native formatter's signed size limit becomes a
practical obstacle.

Eight release fixtures against `5718c5b97` returned identical strings.
Peak requested Rust bytes for the parts of 7/13 fell from 131,080
to 8. For 3+2x at x=1 they fell from 65,537 to 1. A single output
saved one allocation and a pair saved two. These figures exclude
native allocations. Development probe text grew by 4,092 bytes.

Six alternating process pairs on one CPU ran 10,000 checked calls per
sample during other builds. Median times for those two fixtures changed
from 6.56 to 0.75 µs and 4.29 to 1.19 µs respectively. The archive
includes all eight workloads and sample ranges. These probes cover
small one-shot calls only.

### Sturm comparison queries (27 December 2026)

**Keep exact bounds and one checked output reservation.** The
[comparison review](rustdoc-audit.md#sturm-comparison-queries-27-december-2026)
found lost integer bits, an unsafe zero case and two allocation aborts.
The native list stays live while the caller fills one vector.
Revisit the adapter if the harness needs certified interval transfer
or bounded native isolation.

Six paired release fixtures against `3c72b2cd3` gave identical projected
endpoint bits. Peak Rust bytes for the cubic fell from 96 to 48,
from 64 to 16 for a single real root of x³−2 and from 32 to zero
for x²+1. Nonempty cases used one Rust allocation. These measurements
exclude native storage. The development probe's text grew 4,760 bytes.

For the cubic, medians of six alternating process pairs on one CPU
(3,000 checked calls per sample) changed from 126.14 to 126.39 µs
for projection, 43.52 to 44.02 µs for total count and 44.33 to
44.86 µs for the closed count. Ranges overlap and other builds ran
concurrently. These observations establish no speed improvement.

### Empty-circle comparison storage (27 December 2026)

**Keep a single checked transfer of the completed list.** The
[oracle review](rustdoc-audit.md#empty-circle-comparison-oracle-27-december-2026)
reproduced four allocation aborts on `399837017`. Original site order
and exact triples matched the parent. Both versions use the same
native scan. Reconsider the transfer if larger inputs require an
explicit native work or memory budget.

| Fixture | Triples | Parent Rust peak (bytes) | Final Rust peak (bytes) | Rust bytes held in either result |
| --- | ---: | ---: | ---: | ---: |
| 48 collinear sites | 0 | 208,320 | 0 | 0 |
| Six-site fan | 5 | 396 | 60 | 60 |
| Eight cocircular sites | 56 | 1,472 | 672 | 672 |
| Repeated origin | 2 | 136 | 24 | 24 |

Each final call made zero or one Rust allocation. The temporary
streaming implementation retained 36, 96 and 24 extra bytes in
the three nonempty results and was discarded. The counters cover
requested Rust payloads from entry to result drop. The native list
overlaps the Rust copy. C++ allocation, allocator overhead, RSS and
stack are outside the table.

Six alternating pairs on one CPU measured 2,000 complete scans of
the fan per sample after 20 warmups, with the ordered result checked
each time. Median per-call times were 85,500 and 83,689 ns on this
host. The development probe text shrank by 117 bytes. The comparison
harness is unpublished. No general speedup or shipped size claim follows.

### HyperDRC report buffers and sampled widths (27 December 2026)

**Keep checked copies and direct aggregation of report leaves.**
The [report audit](rustdoc-audit.md#hyperdrc-report-buffers-and-sampled-widths-27-december-2026)
reproduced eight allocation aborts on `6ef3cc92e`. A release probe
projected and filtered 128 repeated squares, a 15-hole profile, a
sampled disk and 13 generated components. The four serialized shape
lists matched across revisions, cold and warm views and both policies.

The first request used 127 fewer allocations and 13,208 fewer requested
bytes per policy. On repeat calls both versions requested 64,840 bytes
in 331 allocations. Peak and live increases were unchanged in every
pair. The probe excludes fixture setup, serialization and allocator
overhead. Development text grew by 3,660 bytes. Shipped size and
timing were unmeasured. Revisit with large nested contours and profile
projection costs. The separate native strip fallback fixes subnormal
width errors. Its cost depends on the sampled endpoints.

### HyperDRC spatial reservations (27 December 2026)

**Keep checked candidate lists and direct residual grouping.**
The [spatial audit](rustdoc-audit.md#hyperdrc-spatial-reservations-27-december-2026)
reproduced six allocator aborts against `b9b280e69`. Reconsider list
growth when measuring dense neighborhoods with many repeated cell hits.

The paired release fixture checked 1,025 drills, nine uncovered squares
and 128 apertures including a coincident pair. Findings serialized
identically under `STRICT` and `APPROXIMATE_512`, on initial and repeat
calls. Each run used 15 fewer allocation calls and requested 364,272
fewer cumulative bytes. The peak increase fell from 1,036,360 to
839,928 bytes. The live increase while holding results was unchanged.
The counters exclude fixture construction, serialization and allocator
overhead. Development text grew by 11,956 bytes in that probe and
5,900 bytes in the drill benchmark. Shipped size was unmeasured.

Each benchmark sample required zero findings over 200 passes on 10,003
drills. Four alternating pairs on one CPU after the workspace build
gave medians of 4,105.83 → 4,153.51 ms. Two earlier series overlapped
builds and tests. Their medians were 6,116.27 → 9,684.57 ms without
affinity and 4,917.04 → 5,724.46 ms on one CPU. Host load varied.
The evidence archive retains all samples in `measure`, `pinned` and
`repeat`, plus the allocation and report comparison in `pairedProbe`.

### KiCad tracks and copper reports (27 December 2026)

**Keep native track construction and checked report reservations.**
The [KiCad audit](rustdoc-audit.md#kicad-track-range-and-sampled-graphics-27-december-2026)
retains all six range cases and reproduces two allocation aborts.
Reconsider the cost of projecting four native corners when a cheaper
method can prove the same nearest-even coordinates and failures.

Against `307f73701`, six alternating release runs on 768 horizontal,
3–4–5 and diagonal tracks took a median 184.57 → 192.40 ms under
`STRICT` and 168.91 → 176.62 ms under `APPROXIMATE_512`. Each run
loaded the board, certified every area and required a closed five-point
drawing per track. Parsing alone took 144.59 → 151.93 and
128.99 → 136.67 ms respectively. The development probe's text section
changed from 18,859,976 to 18,855,084 bytes. These measurements cover
the combined change on one host. They do not isolate a cause or measure
shipped size.

In the repeated aggregate fixture, requested bytes retained for reports
changed from 13,108 to 12,996 at 16 inputs and 33,460 to 32,964 at 64.
This excludes transient allocations. Check the archive's `allBoards`
and `retained` logs when revisiting the choice.

### Trigonometric residuals (27 December 2026)

**Keep direct coarse rounding and uninterrupted construction probes.**
The [residual audit](rustdoc-audit.md#trigonometric-residuals-27-december-2026)
reproduced an interrupted range decision that survived serialization.
A required constructor probe can now delay cancellation. At grid 8192
both signs of `cot(2^-8200)` finish within the existing refinement
guard. At grid one, `tan(39/5)` changed from 10 to 9 and `tan(7)`
from 1 to 0. All four integers meet the strict error bound.

Against `2629a69af`, all 20 grid-one cases kept their dispatch traces
and peak live byte increases. Seven used fewer allocations and fewer
cumulative bytes. For `cot(1/64)` the counts fell from 57 to 41 calls
and 848 to 624 bytes. Retained bytes rose by eight for `tan(-7)` and
fell by eight for `tan(7)`. Shared constants may warm between cases.

All 40 fine-grid cases matched on samples, traces, calls, cumulative
bytes, peak and retained increases. Median times by case changed by
−0.84% to +1.20% across eight alternating pairs and −3.61% to +1.94%
across eight shuffled layouts. The selected-root control preserved
42 sign, usage and trace records and 28 allocation records. Its median
changes ranged from −2.36% to −0.22% and −4.62% to +1.25% respectively.
Concurrent builds limit the timing comparison. The development trig
and solver executables grew by 2,720 and 2,240 bytes respectively.
Shipped size and worst-case cancellation delay remain unmeasured.

### Trigonometric grids (27 December 2026)

**Keep the corrected coarse results and wide grid decisions.**
The [trig audit](rustdoc-audit.md#trigonometric-grids-27-december-2026)
found two exponent overflows and a second failure while materializing
an optional coefficient. Five cold samples also violated their error
contract. Four now need division or refinement. At grid one the twelve
signed cases used 1–196 allocations, 72–5,432 requested bytes and
72–1,864 additional peak live bytes. These measurements include shared
constants that may warm. The broken shortcuts supply no time baseline.

Against `752c004ed`, all 24 completed fine-grid cases matched on
samples, dispatch, allocation calls, cumulative bytes, peak and
retained byte increases. The eight alternating pairs at 64 and 256
fractional bits gave case median changes from −0.78% to +0.59%.
Eight shuffled text layouts gave −0.48% to +2.16% with a median
across cases of +1.15%. Recheck this cost on isolated hardware.

The selected-root control preserved 42 sign, usage and trace records
and 28 first and warm allocation records. Median changes ranged
from −0.74% to +3.06% and from −2.11% to +1.76% with shuffled
layouts. Other builds ran during measurement. The development
executables grew by 1,704 bytes for trig and 1,656 for the solver.
Shipped size and total memory remain unmeasured. Revisit coarse
quotient work and precision limits when reviewing near-pole inputs.

### Exponential cancellation (27 December 2026)

**Keep the signal checks and the shared exponential planner.**
The [cancellation audit](rustdoc-audit.md#exponential-cancellation-27-december-2026)
found two panics after a stop, an unnecessary cache write and
a reduction that followed the child's stop flag. Planning under
the requested signal preserves the exact expression for retry.

Against `14f5ad615`, all 24 completed exponential cases matched on
samples, dispatch, allocation calls, requested bytes and incremental
peak and retained bytes. The test used fresh serialized inputs for
`exp` and `expm1` at 64 and 256 fractional bits, with shared constants
allowed to warm. Across eight alternating pairs the case medians
ranged from −1.94% to +1.76%. With eight shuffled text layouts they
ranged from −1.99% to +0.56%.

The selected-root control preserved 42 sign, usage and trace records
and all 28 first and warm allocation records. Its median changes
ranged from −5.49% to +2.46% and from −1.43% to +2.44% with shuffled
layouts. Other builds ran during measurement. These timings establish
no general speed change. The two development executables grew by
2,160 and 2,272 bytes respectively. Shipped size and total memory
remain unmeasured. Recheck latency and size when reviewing cancellation
through nested logarithms and the remaining precision limits.

### Extreme root precision (27 December 2026)

**Keep the wider planning arithmetic and cancellation checks.**
The [root audit](rustdoc-audit.md#extreme-root-precision-27-december-2026)
found a cached zero in place of one, child refinement after an
entry stop and two higher-root panics on valid inputs at
`1c2e7523b`. Binary offsets can make the required operand grid
representable even when the original exponent product is outside
i32. Retain those offsets in the expression. This fix adds no
global precision, work or memory guarantee.

The ordinary release probes matched on 18 square-root records,
21 degree-three through degree-nine integer records, 28 serialized
enclosure records and 42 selected-sign outcomes with work and
dispatch. Measured allocation counts and requested bytes matched,
including peak additional live bytes and bytes live at return in
the two cold probes. The first use of process-wide constants can
affect individual readings. These probes exclude stack, allocator
overhead and external memory.

Eight alternating pairs on CPU 15 compared medians of 101 batches.
Positive changes mean slower execution. Each batch checked eight
new cold values, 32 warm reads or three signs. Both versions ran
the same allocator instrumentation.

| Workload | Default link | Eight shuffled link pairs |
| --- | ---: | ---: |
| Cold √5 enclosure, 16–4,096 bits | +0.80% to +4.02% | Unmeasured |
| Cold √5 integer, same grids | +0.76% to +3.27% | Unmeasured |
| Cold roots of 5, degrees 3–9 at 16, 64 and 512 bits | −8.16% to −1.23% | Unmeasured |
| Warm √5 and −3√5 enclosures | −3.47% to +0.68% | −1.98% to +2.00% |
| Selected signs | −2.77% to +0.24% | +0.14% to +2.90% |

The square-root slowdown is a cost of the retained correction on
this build. Timing differences across layouts preclude a general
speed claim. The cold square-root, warm enclosure and sign probes
each grew 4,080 bytes. The higher-root probe grew 4,120 bytes.
These are development executables. Recheck common small-grid
latency together with interruption behavior before changing the
precision planner again.

### Cold square-root enclosures (27 December 2026)

**Keep the cold refusal fix.** The [regression](rustdoc-audit.md#cold-square-root-enclosures-27-december-2026)
reached an infallible scalar allocation before Hypersolve could
report a refused table. The first cold query now reports the typed
failure and the retry proves equality on native and WASI. Direct
integer queries, wide samples and nested kernels can still allocate.
This decision prioritizes recoverable failure on the witnessed
operation. Recheck warm scaled reads before extending this path.

Compared with `405870b75`, fresh √5 queries used fewer requested
bytes at nine precisions from 16 to 4,096 fractional bits. With one
process per precision, the 64-bit enclosure went from 21 allocations
and 688 requested bytes to 11 and 432. Peak extra live bytes fell
from 424 to 392. No isolated or separately primed case increased
peak or live bytes at return, including the direct integer calls.
In an increasing sweep one 32-byte first-use allocation moved from
59 to 128 bits. Measuring only the latter call would show 32 extra
live bytes. Counts exclude allocator overhead and stack space.

Eight alternating pairs on CPU 15 used 101 batches per process.
Median paired time fell 2.98–33.81% for fresh enclosures and
1.76–46.61% for integer queries with eight fresh inputs per batch.
The first candidate retained up to 64 extra bytes. Packing cached
digits as well slowed one warm case by 19.11%. Keep the compact
conversion on fresh values and return owned endpoints directly
for unit scale. The 28 serialized bounds and replay traces agreed.

| Warm workload | Default link | Eight shuffled link pairs |
| --- | ---: | ---: |
| √5, 32 checked reads | −3.02% to +0.35% | −5.64% to −1.51% |
| −3√5, 32 checked reads | +2.11% to +4.33% | −0.61% to +1.49% |
| Selected signs, three checked queries | −9.56% to −2.86% | +0.39% to +1.98% |

Warm allocations matched. All 42 sign, work and dispatch records
matched under the two source-count policies. First filter calls
went from 31 allocations and 1,128 bytes under STRICT and 30 and
1,096 under APPROXIMATE_512 to 21 and 872 in both cases. Release
development probes grew from 2,261,888 to 2,277,504 bytes for
cold reads, 2,286,504 to 2,302,272 for warm reads and 3,470,968
to 3,486,648 for signs. These instrumented measurements establish
neither a general speedup nor a shipped binary or memory bound.

### Cached scalar enclosures (27 December 2026)

**Keep direct extraction of neighboring grid integers.** The
[cache audit](rustdoc-audit.md#cached-scalar-enclosures-27-december-2026)
reproduced a WASI abort at the cached sample clone. Restricting
the fast path to samples fitting in a signed word left failures
at both pointer widths after finer evaluation. Read the quotient
from the high digits and resolve negative ties from the low bits.

Compared with `9b3227ffe`, 28 cold and warm enclosure records
agreed on serialized endpoints and replay traces. For √5 and −3√5
on seven grid pairs, every warm query saved one allocation and
8–56 requested bytes. Across eight alternating pairs on CPU 15,
the median paired changes were −16.65% to −1.89% for 101 samples
of 32 checked calls per case. The scalar probe grew from 2,280,040
to 2,286,488 bytes.

All 42 selected-root traces agreed under both source-count policies.
The strict field query fell from 71 allocations requesting 4,812
bytes to 69 requesting 4,780. The solver probe grew from 3,465,032
to 3,470,952 bytes. Across 14 cases with 101 samples of three calls
per pair, the eight ordinary pairs ranged from −1.23% to +4.14%.
The largest increase was a rational zero query bypassing this filter.
With eight matching linker shuffle seeds the range was −5.48% to
−1.00%. The solver timings depend on layout. Retain both sets and
make no overall solver speed claim. Development probe sizes do not
measure shipped size. Cold square-root storage remains open.

### Selected-root sign storage (27 December 2026)

**Keep checked Sturm–Tarski rows and native denominator shifts.**
The [selected-root sign audit](rustdoc-audit.md#selected-root-sign-storage-27-december-2026)
reproduced an abort on the derivative product. In the field chain,
move each completed divisor into the table and copy the dividend
only when a reduction needs it. Reject an intermediate version that
constructed an extra zero during remainder negation on the narrow
π bracket. Borrowing the coefficient for negation restored dispatch.

Against `08efa6193`, all 42 release records agreed on signs, usage
and dispatch. Seven queries followed source counts under each policy.
The sign query itself always runs strict. In eight alternating pairs
on CPU 15, each case used 101 warmed samples of three calls each.
Median paired time changes across the 14 cases ranged from −3.91%
to −1.94%. The repeated-root field query went from 78 allocations
requesting 5,316 bytes to 71 requesting 4,812. The narrow π query
kept 1,567 allocations and saved 32 requested bytes. The development
probe shrank from 3,472,104 to 3,465,032 bytes.

These are warm microbenchmarks. They exclude geometry construction,
peak memory and shipped size. In particular, allocating digits for
a cached scalar can still abort on refusal. Revisit cache ownership
and measure the full enclosure path before claiming a storage bound.

### Ordered-field storage (27 December 2026)

**Keep fallible solver buffers and count possible sign variations in
one pass.** The [ordered-field audit](rustdoc-audit.md#ordered-field-storage-27-december-2026)
reproduced an abort on a refused Sturm row. The field supplies the
failure type. A run of unknown Bernstein signs needs only its length,
the preceding nonzero sign and the accumulated decision.

Against `ad07e99d7`, all 192 release probe records matched, including
dispatch and work. Eight alternating pairs on CPU 15 each used 101
warmed samples per case. Across both policies, the eight completed
Bernstein cases used fewer allocations and the median paired changes
in time ranged from −5.76% to −2.00%. For two simple roots the strict
case fell from 76 requests for 4,280 bytes to 55 for 3,864. The
approximate policy went from 74 for 3,928 to 53 for 3,512. All twelve
Sturm cases used the same allocation counts and fewer requested bytes.
Their median time changes ranged from −2.37% to +2.45%. Four declined
Bernstein cases have no completion timing credit.

The development probe shrank from 3,391,696 to 3,389,504 bytes.
These small row measurements exclude Hypercurve replay and do not
establish a general speedup, peak memory bound or shipped size change.
Recheck longer chains and large coefficient clones when extending
fallible storage into the fields.

### Scaled polynomial residuals (27 December 2026)

**Keep single-point evaluation up to positive scale in Hyperreal,
Hypersolve and Hypercurve.** The [repeated-root regression](rustdoc-audit.md#scaled-polynomial-residuals-27-december-2026)
no longer aborts on either of two digit requests that shared the Sturm
owner layout. Keep full values where magnitudes or ratios matter.

The first version reduced every coefficient step in Bézier bisection.
Repeated-root time rose by 10–12% in the initial run and 12–15% on
replay. Deferring reduction across zeros left a 5–7% increase.
Reject both partial versions. The retained version also uses scaled
residuals for the solver's sign queries. The two policies matched
the parent `9b0228067` on all 24 warmed release results, including
the defining rows, brackets and source charts. Arithmetic dispatch
changed. The proof comparisons, signs and work charges matched.

On CPU 15, eight process pairs alternated build order. Each warmed
batch took 101 samples of two calls. Times below are median percentage
changes between paired batch medians. Requests and requested bytes
are per operation, including construction of the result. First-call
times use 32 alternating pairs of fresh processes per case and policy,
after preparing the input, with the second call checked separately.

| Case | Policy | Warm requests | Warm bytes | Warm time | First time |
| --- | --- | ---: | ---: | ---: | ---: |
| Square-free fallback | Strict | 131 → 125 | 4,908 → 4,668 | −1.96% | +0.65% |
| Square-free fallback | Approximate 512 | 131 → 125 | 4,908 → 4,668 | −1.57% | +3.38% |
| Two simple roots | Strict | 102 → 76 | 6,316 → 4,188 | −19.05% | −9.53% |
| Two simple roots | Approximate 512 | 97 → 75 | 5,436 → 4,012 | −19.64% | −12.16% |
| Three bisections | Strict | 49 → 40 | 2,584 → 2,080 | −12.39% | −18.50% |
| Three bisections | Approximate 512 | 49 → 40 | 2,584 → 2,080 | −12.04% | −19.06% |
| Reversing chart at each step | Strict | 82 → 62 | 5,872 → 4,512 | −22.19% | −15.44% |
| Reversing chart at each step | Approximate 512 | 82 → 61 | 5,872 → 4,336 | −21.08% | −16.86% |
| Repeated root | Strict | 165 → 121 | 8,776 → 5,736 | −15.06% | −30.49% |
| Repeated root | Approximate 512 | 151 → 121 | 7,752 → 5,736 | −15.18% | −28.48% |

First-call requests for the repeated root fell from 267 to 150
and bytes from 14,800 to 7,456 under both policies. The remaining
14 warmed cases had unchanged allocation counts and bytes with
timing shifts from −1.32% to +4.20%. The development executable
grew from 5,205,704 to 5,209,368 bytes. These probes do not measure
peak memory, instruction counts, shipped sizes or end-to-end models.
Recheck the fallback and wider rational rows before broadening use.

### Integer Sturm factors and midpoint refinement (27 December 2026)

**Keep borrowing integer factors and excluding preview signs from
refinement.** The [root regressions](rustdoc-audit.md#integer-sturm-factors-and-midpoint-refinement-27-december-2026)
cover a false exact midpoint and digit allocations during construction
of the signed remainder sequence. Retain the locked division backend.
Callers that need to keep a GCD independently can still pay for a copy.

Compared with `6487bb9b5`, all 24 warmed release cases returned the
same roots, brackets and source data. Eight alternating process pairs
on CPU 15 measured 101 samples per case per side, two calls per
sample. The table gives the median change between paired batch medians
and total allocation requests and requested bytes per call.

| Case | Policy | Requests | Bytes | Time |
| --- | --- | ---: | ---: | ---: |
| Two simple roots | Strict | 110 → 102 | 6,500 → 6,316 | −3.81% |
| Two simple roots | Approximate 512 | 105 → 97 | 5,620 → 5,436 | −4.63% |
| Repeated root and three bisections | Strict | 197 → 165 | 9,608 → 8,776 | −6.05% |
| Repeated root and three bisections | Approximate 512 | 183 → 151 | 8,584 → 7,752 | −6.19% |

The other paired medians ranged from −5.31% to +0.84%. No case
requested more bytes. The release development probe grew from
5,201,520 to 5,205,704 bytes and the scalar benchmark from
10,451,568 to 10,452,024 bytes. These samples measure neither
peak storage nor the size of a shipped application.

The first sequential Criterion runs showed a large timing shift
even in the unchanged 262,144-bit Lehmer baseline (289 to 437 ms).
The revised binary measured 289 ms when run first on CPU 15.
Ten alternating process pairs on CPU 15 then used the same scalar
fixtures, checking complete divisors. The median paired change was
−0.09% for the selected 262,144-bit GCD and +0.04% for the unchanged
baseline. Balanced 128, 192 and 4,096-bit cases and the unbalanced
4,096-bit case ranged from −1.32% to −0.38%. Recheck wider workloads
before changing backend or retention strategy. Two word allocations
during rational Horner evaluation still abort on refusal.

### Bézier endpoint decisions (27 December 2026)

**Keep the publication checks and quadratic storage reuse.** The
[endpoint regressions](rustdoc-audit.md#bézier-endpoint-decisions-27-december-2026)
show why construction, isolation, crossing and solver import must
exclude preview signs. A release allocator probe under both policies
measured one fewer 144-byte row request when converting Bernstein
controls (1,3,5) and (1,3,6). Refusing that layout aborted the parent
process. The revision completed all four cases with zero work units.

Against `ec66abddf`, eight alternating release pairs on CPU 15 each
used 101 samples per polynomial and policy. A sample averaged three
calls including coefficient copy, construction, traced unit isolation,
crossing decisions for every root and destruction. Median paired
elapsed time increased on these small exact inputs.

| Polynomial | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: |
| 3t − 1 | +3.75% | +3.90% |
| t² − t | +10.77% | +10.67% |
| (2t − 1)² | +5.31% | +5.59% |
| 2t² − 1 | +4.38% | +4.42% |
| t(1 − t)(1 − 2t) | +4.24% | +4.59% |

All ten comparisons matched in outputs, trace counters, dispatch,
certainty, charged work and allocation requests. The development
probe grew from 5,348,952 to 5,355,856 bytes. Revisit repeated
policy and work checks on short chains at phase close. Keep checks
at independent entry points and before publication. This probe
does not measure peak memory, shipped sizes or full contact workloads.

### Homogeneous composition and preview (27 December 2026)

**Keep fallible substitution and preview isolation.** The
[regressions](rustdoc-audit.md#homogeneous-composition-and-preview-27-december-2026)
cover two allocator aborts, a lost ray root, collapsed chart orientation
and publication after denial. Preview no longer writes shared rational
point or derivative images, so a later exact query may repeat work.

Against `7d8d1c1de`, eight alternating release pairs on CPU 15
measured 101 samples per input. Each sample averaged three complete
calls including output destruction. The maps were `(3x + 1)/(cx + 5)`.
The table gives median paired changes in elapsed time.

| Input coefficients | c = 0 STRICT | c = 0 APPROXIMATE_512 | c = 2 STRICT | c = 2 APPROXIMATE_512 |
| --- | ---: | ---: | ---: | ---: |
| 3 rational | +1.93% | +1.93% | +1.89% | +2.08% |
| 9 rational | +0.04% | −0.11% | +0.17% | +0.27% |
| 24 rational | −0.56% | −0.42% | −0.44% | −0.32% |
| 4 including √2 | +5.07% | +5.54% | +4.09% | +3.91% |
| 8 including √2 | +1.92% | +2.07% | +2.59% | +2.67% |

All 20 cases matched in output, recorded dispatch, allocation count
and total requested bytes. The development probe grew from 2,918,504
to 2,932,272 bytes. These measurements cover composition alone.
They exclude shipped sizes, peak memory, fallback timing and the
cost of rebuilding a preview image. Recheck small symbolic inputs
at phase close while retaining work polls and typed storage failure.

### Scalar reconstruction and preview (27 December 2026)

**Keep the cache and candidate storage fixes.** Against `08320cb03`,
the [regressions](rustdoc-audit.md#scalar-reconstruction-and-preview-27-december-2026)
restore strict equality after preview, retry after a symbolic
bracket and typed failure for refused candidate lists.

Eight alternating release pairs on CPU 15 used 101 samples per
fixture and policy. Each sample includes two calls and drops both
outputs. Median paired changes under STRICT and APPROXIMATE_512,
respectively, were −5.73% and −3.76% for the linear equation,
+0.27% and −0.96% for the double root and −2.84% and −3.31% for
two distinct roots. These three unit isolation fixtures scale the
equation by π. Native scalar projection of the positive root of
4t² − 1 took 4.31% and 3.49% longer. Recheck this short path
when reviewing inline candidate storage. Reconstruction of 1/3
took 0.92% and 0.98% longer. A completed rational search miss for
√(1/2) took 1.26% and 1.65% less time.

Calling-thread allocation counts and cumulative requested bytes
matched in all 36 comparisons. The development probe grew from
5,205,072 to 5,205,808 bytes. These figures exclude peak live
storage and shipped binary sizes. Preview and symbolic retry
have intentionally different results and were tested separately.

### Algebraic root ownership (27 December 2026)

**Keep fallible owners and share the defining equation.** Refusing
the selected root, its evidence, the source chart or a Sturm chain
could abort on `06f5b1da9`. All 17 owner failures in the
[audit](rustdoc-audit.md#algebraic-root-ownership-27-december-2026)
now return a storage error. A qualified Bernstein control previously
left a reusable simplicity flag. Recording the certainty of each
bound and interior sign protects subsequent multiplicity checks.

Eight alternating release pairs on CPU 15 each used 101 samples
per input and policy. Each sample includes two complete calls
and drops both outputs. Across STRICT and APPROXIMATE_512 the
median paired time for three refinements fell by 0.73–1.98%
for the simple and repeated cases. With reversal at each step it
rose by 0.27–0.73%. The rational Bernstein fixtures with two and
four roots took 5.13–6.92% longer. The Sturm pair took 4.88–6.73%
longer. Recheck observer and allocation costs on these short paths
at the next review. The earlier owner-only measurements overlapped
compilation and are retained separately.

On the repeated root under STRICT, cumulative requested bytes fell
from 10,472 to 9,608. Additional peak live bytes fell from 3,544
to 3,240 on the third measured call. The peak probe counted changes
in requested heap bytes on the calling thread. It treats a resize
as one change and excludes allocator overhead, stack and other
threads. Residual changes after comparison and drop matched in
each pair and were zero by the third call. The development probe
grew from 5,182,616 to 5,193,600 bytes. These results do not measure
shipped sizes or complete region modeling workloads.

### Unit Bernstein isolation (27 December 2026)

**Keep the checked traversal and reuse the right control net.**
On `afac955b4`, refusing a single vector allocation could abort
the process. The [audit](rustdoc-audit.md#unit-bernstein-isolation-27-december-2026)
separates those rows from scalar and shared-owner failures.
Direct consumption of Hyperreal's scaled integers saves an
intermediate vector. In-place subdivision retains the same
averaging order and the same root brackets.

Eight alternating pairs of release probes on CPU 15 compared
the median of 101 samples per run. Each sample includes two
complete isolations with ordering and destruction. On the
quadratic with roots at thirds, strict allocation requests fell
from 39 to 32 and cumulative requested bytes from 4,120 to 3,224.
On the π-scaled cubic they fell from 529 to 472 and from 30,768
to 28,416 bytes. Across six fixtures with roots and two policies,
median paired time fell by 1.54–6.79%. The two positive inputs
returned empty lists 1.96–5.21% more slowly. Recheck the costs
of polling and reserving before an empty result at the next
review. The development probe grew from 5,145,392 to 5,156,136
bytes. These observations exclude peak memory, shipped binary
size and complete modeling workloads.

### Source root multiplicity (27 December 2026)

**Keep the source check and reuse complete deflation.** On
`5a5604ecf`, a simple root of Q was reported simple in Q².
The [audit](rustdoc-audit.md#source-root-multiplicity-27-december-2026)
also reproduced four allocation aborts. The revised classifier
reuses a carrier proof only when multiplicities agree. When Q
divides P but its orders may differ, count roots of gcd(Q, P′)
in the retained brackets. The same computation serves the batch.

The release probe classified already isolated parameters on CPU
15. Each of eight pairs alternated execution order. The time
column gives the median paired change in run medians, with 101
samples of nine complete calls per run. The calling thread counts
allocation requests and the full new size on resize. The mixed
case uses (2t² − 1)²(8t² − 1). The five-root case uses
t(t − 1)(2t − 1)²(8t² − 8t + 1).

| Batch under STRICT | Requests before → after | Bytes before → after | Time |
| --- | ---: | ---: | ---: |
| No roots | 1 → 0 | 96 → 0 | −84.73% |
| Positive root of 2t² − 1 | 2 → 1 | 98 → 2 | −50.60% |
| Roots of t(2t² − 1) | 3 → 2 | 340 → 148 | −47.06% |
| Endpoints of t(t − 1) | 2 → 2 | 100 → 100 | +1.36% |
| Five roots | 38 → 17 | 2,186 → 1,466 | −7.24% |
| Mixed | 43 → 41 | 2,148 → 1,716 | −13.65% |
| Mixed with additional factor t | 44 → 42 | 2,582 → 2,054 | −17.88% |

The first version used a GCD after every degree drop. It took
about eleven times the parent time on t(2t² − 1). A coefficient
shift plus proof that Q(0) is nonzero suffices there. Replaying
rational factors but still evaluating P′ at each scalar cost
+64.23% on five roots. Using the degree drops directly removed
that duplication. Under `APPROXIMATE_512`, five roots took 7.61%
less time, with 16 requests for 1,290 bytes. Endpoints alone
took 0.99% longer. Recheck partial batches with expensive symbolic
coefficients at the next review. The development probe grew from
4,970,792 to 4,971,952 bytes. The comparison excludes isolation,
peak memory, shipped binaries and end-to-end contact timings.

### Sturm partitions and crossing incidence (27 December 2026)

**Keep the checked partition and the proof of incidence.**
On `2b5d40f5c`, eight allocation refusals aborted the process.
The [audit](rustdoc-audit.md#sturm-partitions-and-crossing-incidence-27-december-2026)
also found a false crossing at √(1/2) for 4t − 3. The revised
query checks the selected root before using the endpoint signs.
Rational divisibility usually proves incidence after deflation.
If division leaves a remainder, evaluate the original equation
at the selected root. The two equations may share just that root.

Eight pairs of release runs alternated order on CPU 15. Each run
took 101 samples per query. Times give median paired changes in
per-run medians, including result construction and disposal. The
probe counts calling-thread requests and the full new size on
resize. The five-root case is t(t − 1)(2t − 1)²(8t² − 8t + 1).
The combined query isolates the roots and checks parity at each.

| Query | Requests before → after | Bytes before → after | Time |
| --- | ---: | ---: | ---: |
| Strict isolation of t(t − 1) | 27 → 24 | 1,516 → 1,100 | −9.70% |
| Strict isolation of five roots | 332 → 326 | 18,112 → 17,280 | +1.52% |
| Approximate policy, isolation of five roots | 327 → 321 | 17,232 → 16,400 | +0.16% |
| Strict combined query on 2t² − 1 | 99 → 97 | 4,676 → 4,436 | +1.76% |
| Strict combined query on five roots | 999 → 1,000 | 44,088 → 44,448 | +8.07% |
| Approximate policy, combined query on five roots | 993 → 997 | 43,032 → 43,560 | +8.48% |

The parent omitted the incidence proof. Direct evaluation for
every differing equation cost +60.73% and +60.22% on the two
five-root combined queries. Exact division avoids that cost for
the residual quadratic. Revisit sharing its proof across roots
when measuring batch multiplicities. The linked development probe
grew from 5,120,832 to 5,273,152 bytes. The figures establish
neither peak storage nor a shipped size or throughput bound.

### Rational root reconstruction (27 December 2026)

**Keep checked rows and charge every attempted split.** On
`329982c4f`, the public scalar query aborted when denied either
integer coefficients or residues. The [audit](rustdoc-audit.md#rational-root-reconstruction-27-december-2026)
also found three uncharged bisections after two Bernstein splits.
The repaired projection of (3t − 1)(1 + t²) needs five refinements
to certify 1/3 from the unit domain. Four now block the query.

The sieve and bracket filters borrow the same power coefficients
and share denominator clearing. Only the sieve removes content.
Its GCD can stop at one. A symbolic coefficient declines before
any scaling arithmetic. An earlier version allocated eight bytes
on the first symbolic input and could have built a large common
denominator for a prefix. The new tests cover both positions.

Eight pairs of release runs alternated order on CPU 15. Each
run took 101 samples per case. The probes use a non-test library
and count allocator requests on the calling thread, charging the
full requested size on resize. The time column gives the median
paired change in the per-run median time for a completed call.

| Query | Requests before → after | Bytes before → after | Time |
| --- | ---: | ---: | ---: |
| Sieve for 5(3t − 1)(1 + t²)/7 | 37 → 25 | 448 → 328 | −9.57% |
| Exclude rational roots of 2t² − 1 | 25 → 9 | 316 → 164 | −57.88% |
| Sieve for (3t − 1)(1 + t¹⁵) | 92 → 25 | 1,780 → 796 | −21.75% |
| Strict reconstruction of 1/3 from the unit interval | 426 → 414 | 8,624 → 8,504 | −1.27% |
| Strict isolation and scalar query on the same cubic | 555 → 543 | 17,288 → 17,168 | −1.68% |

The two complete cubic queries under approximate policy also saved
12 requests and 120 bytes each. Their paired times changed by
−0.91% and −1.90%. The symbolic decline still took 13 ns versus
8 ns on the parent with zero allocation requests in both. Retain
the shared work checks even for an unsuccessful search. The
development probe grew from 4,835,848 to 4,855,736 bytes. These
measurements do not establish peak memory, shipped binary size
or end-to-end intersection performance.

### Integer bracket signs (27 December 2026)

**Keep checked storage for the two sign filters.** The
[bracket audit](rustdoc-audit.md#integer-bracket-signs-27-december-2026)
compares Hypercurve with `883b2147f`. Clearing coefficient denominators
once and generating powers incrementally bounds the workspace to
three linear rows of integers. The previous Bernstein test kept
all powers through the degree. Both use quadratic integer operations.

| Retained bracket query | Allocation requests before → after | Requested bytes before → after |
| --- | ---: | ---: |
| Horner separates 1 + 2t + 3t² | 28 → 27 | 360 → 304 |
| Bernstein separates 4 − 6t + 6t² | 71 → 44 | 1,256 → 616 |
| Same polynomial padded through degree 16 | 530 → 291 | 17,176 → 3,936 |
| Inconclusive (1 − 2t)² padded through degree 32 | 1,525 → 811 | 54,552 → 9,632 |

The release probes call the library without test configuration.
Each sample includes the completed query and output. Allocation
counts include scalar traffic and count resizes at their full
requested size. The two policy passes gave the same counts.
Two separate archived leaf replays preserved the 1,024 and 4,096
refinement receipts. The larger replay remained inconclusive.

Eight balanced warm runs on CPU 15 used 101 samples each. The
median paired change from the parent for the positive quadratic
was −43.18% under strict policy and −42.84% under approximate
policy. The degree-16 and inconclusive degree-32 probes changed
by −41.86% and −50.51% under strict policy, −41.75% and −50.50%
under approximate policy. Horner alone changed by −4.68% and
−4.26%. The archive also retains six earlier runs of 51 samples
during other builds. These measurements apply to the probes only.

Direct basis conversion is policy independent. Comparing
`210b6219e` with `883b2147f` reproduced the earlier cost for
small degrees outside the test harness. The first pass showed
+18.52%, +15.00% and +12.78% for constant, linear and quadratic
inputs and −16.56% for degree eight. This repair moved quadratic
conversion by less than 1% in both passes. Inlining the shared
`require_projection` helper in a separate build saved less than
1% on quadratics and added about 2% to the degree-32 sign probe.
The shared helper remains unchanged. The small-degree cost is open.

The strict refilleting test passed once per revision in 357.81
and 337.47 seconds with peak RSS of 71,692 and 72,232 KiB.
Concurrent builds limit the comparison. The test checks completion
and endpoints when a solution exists. It does not require two
nonempty solutions. Its executable grew from 23,806,576 to
23,824,496 bytes. The release probe shrank from 4,985,760 to
4,980,952 bytes. Both are development artifacts. Shipped size
and overall modeling throughput remain unmeasured here.

### Affine restriction and Bernstein enclosures (27 December 2026)

**Retain the checked rows and reusable columns.** The
[enclosure audit](rustdoc-audit.md#affine-restriction-and-bernstein-enclosures-27-december-2026)
compared affine and box pullbacks, two basis changes, a strict
cube sign and five closed-fiber queries with `210b6219e` under
both policies. The direct conversions are policy independent.
All 20 complete outputs and dispatch records matched. The fiber
queries also kept their refinement counts and one-unit outcomes.

The ragged box needed 8 allocation requests instead of 48
(624 versus 3,912 requested bytes). The cube sign dropped from
32 to 23. Degree-eight conversion saved 33 requests and 4,880
bytes, and affine restriction saved eight requests and 1,728
bytes. Each fiber query saved one request and 120 bytes.
Quadratic conversion retained four requests.

Two initial pairs used 51 samples. In four longer pairs of
151 samples each, the median of paired median time changes
for affine restriction was −7.8% and −8.1% in the two passes.
The box changed by −20.8% and −20.2% and the degree-eight
conversion by −19.6% and −19.4%. Quadratic conversion cost
14.0% and 14.3% more. The cube sign cost 7.8% and 6.8% more.
Fiber changes ranged from −0.2% to +7.0% across both policies.

Each pinned sample timed 50 warmed calls in an instrumented
release test executable. Its size grew from 63,289,432 to
63,300,280 bytes. Storage hooks are active in this configuration.
Recheck small-degree costs without test instrumentation before
drawing conclusions about shipped throughput. Peak live memory
and shipped size remain unmeasured. Keep the typed failure
contract when optimizing the small-degree path.

### Bernstein fiber sign work (27 December 2026)

**Retain the split charges and checked midpoint arithmetic.** The
[fiber sign review](rustdoc-audit.md#bernstein-fiber-sign-work-27-december-2026)
compared five closed-fiber queries under both policies with
`1f8b92261`. The hull, one-split and two-split certificates
needed 0, 2 and 3 refinements including the retained center.
The two tangent queries declined exclusion after 8 and 60 units.
The latter outcomes still require projection for root discovery.

All ten unrestricted decisions and recorded dispatch rows matched.
Stopping at an inconclusive shared midpoint reduced the ½ tangent
from 805 allocation requests to 262 (30,134 to 9,830 requested
bytes). The ⅓ tangent still reaches the local depth cutoffs.
Scaling sums in place saved 24 requests there (1,149 to 1,125).
The three successful exclusions retained their allocation counts.

Two pinned pairs of 51 samples showed 46.6–48.4% lower median
time on the ½ tangent. The other median changes ranged from
−1.0% to +4.1%. In four longer pairs of 151 samples each,
the median of paired changes was −50.0% and −49.8% on the ½
tangent under STRICT and APPROXIMATE_512 respectively. The ⅓
tangent gave +3.0% and −1.2%. Individual repeats reached +12.3%.
Recheck the deeper path on a broader workload. Each sample timed
50 warmed certificate calls. The development test executable with
the same probe grew from 63,246,584 to 63,250,304 bytes. Shipped
size and peak live memory were not measured.

### Bernstein subdivision storage (27 December 2026)

**Keep checked buffers and iterative traversal.** The
[storage review](rustdoc-audit.md#bernstein-subdivision-storage-27-december-2026)
reproduced four allocation aborts and a stack overflow on `afa8b5955`.
A depth-512 double root now returns a depth stop on a 256 KiB
thread stack. Deferred siblings need up to one heap entry per
level. Reusing the real parent offset the new stack allocation
on the quadratic fixture. In 18 paired runs across two policies
the depth stop and quadratic used the same allocation counts,
and the cubic needed one extra request. Reports and observed
comparison and scaling counts matched.

Two pinned pairs of 17 Criterion cases (20 samples each)
included intentional depth stops and completed partitions.
Changes in median time ranged from −3.9% to +10.2%. Repeating
five cases in both orders with 50 samples put the degree-four
cluster at +0.5% and +2.2% and the repeated-root depth stop at
+1.7% and +3.2%. The linear, spread quadratic and batch cases
ranged from −2.7% to +1.1%. Revisit pending-node storage if
deep clusters dominate a downstream workload.

The optimized development benchmark grew from 17,113,096 to
17,122,288 bytes. Shipped size and peak heap use remain unmeasured.

### Bernstein subdivision work (27 December 2026)

**Retain the shared split charge.** The [subdivision audit](rustdoc-audit.md#bernstein-subdivision-work-27-december-2026)
paired a depth stop, a split with real controls and three splits
with integer controls across both policies. All 18 pairs matched
in reports, allocation requests, exact rational comparisons and
primitive scalings. The optimized certification executable grew
from 17,110,296 to 17,113,088 bytes.

In two pinned pairs of 17 Criterion cases (20 samples each),
individual expression medians changed by −1.4% to +3.5%.
The batch case rose by 12.8% then 0.4%. Two longer pairs
(50 samples, opposite run order) gave −7.9% and +1.5%.
The larger batch change did not repeat. The individual cases
include intentional depth stops and complete partitions.
No shipped size or peak memory measurement was made.

### Root isolation and signed square roots (27 December 2026)

**Retain the work checks at entry and publication.** The
[isolation review](rustdoc-audit.md#root-isolation-and-signed-square-roots-27-december-2026)
compared Sturm isolation, census replay, two bisections of √2
and the negative square root of the positive fifth root of two.
Across three processes per build, the 72 paired observations
matched in completed reports, allocation requests, exact rational
comparisons and primitive scalings. The first three workloads
ran under both policies. The radical uses strict decisions in
both passes.

The debug storage executable with the cost probe and regressions
grew by 130,680 bytes before the final dispatch assertion. The
optimized certification executable grew from 17,104,072 to
17,110,288 bytes. Two pairs of pinned Criterion runs (17 cases,
20 samples each, revised build first and last) showed changes
between −9.5% and +10.5%. Linear witness refinement rose by
3.4% and 3.2%. Repeated unwitnessed point images rose by 3.3%
and 3.7%. Whole-line isolation varied by +10.5% and −0.8%.
A release build overlapped the first pass. Retain the checks
for the observed denial cases and remeasure the short paths
when changing them. No shipped artifact or peak memory
measurement was made.

### Comparing selected roots under a work budget (27 December 2026)

**Keep the explicit exhaustion status and stop at the first denied
step.** The [comparison audit](rustdoc-audit.md#comparing-selected-roots-under-a-work-budget-27-december-2026)
paired identity, disjoint, translation and refinement queries under
both policies. Three processes per build each ran three passes.
The 72 pairs matched in reports, dispatch and allocation counts
when run without earlier denials. After exercising budgets of zero,
one and two steps, the first strict refinement took 98 requests
instead of 91 in each process. All other counts and all completed
reports matched. The isolated debug test executable including the
probe and new regressions grew by 93,688 bytes.

The optimized all-feature certification benchmark grew from
17,102,088 to 17,104,072 bytes. On CPU 15, the first two paired
runs overlapped other builds and median changes ranged from
−42.5% to +117.4%. Reversing the run order without those builds
gave −5.7% to +11.0% across 15 cases (20 samples per case per
pass). In particular, comparing an exact point with a common
root by difference rose from 545 to 602 ns and 546 to 606 ns.
Keep the checks for cancellation and denial. Investigate that
cost on further changes to the comparison path. These short
runs establish neither overall speed nor shipped size or peak
memory.

### Affine proofs for selected roots (27 December 2026)

**Keep the typed proof failures.** The
[affine proof audit](rustdoc-audit.md#affine-proofs-for-selected-roots-27-december-2026)
measured strict Bézier parameter substitution for the positive sixth
root of two under translation by ½, doubling and reflection about
zero. Each debug process ran those cases in order, three times each.
All 27 paired results matched the parent in exact scale, offset,
allocation count and requested bytes. First calls took 669 requests
for 25,136 bytes, 172 for 8,880 bytes and 141 for 7,352 bytes
respectively. Only the translation began with a fresh process.

The debug Hypercurve test executable including the probe and new
regressions grew by 20,480 bytes. The counters cover the calling
thread. They provide no peak memory, elapsed time or shipped binary
measurement. Revisit the added work polls with full contact workloads.

### Isolated Bézier parameter transfer (27 December 2026)

**Keep the checked equation copy and work polls.** The
[parameter audit](rustdoc-audit.md#isolated-bézier-parameter-transfer-27-december-2026)
compared strict and approximation-permitting transfers of positive
roots of 2t − 1, 2t² − 1 and t³ + t − 1 on [0,1]. Each debug process
made one cold and two warm transfers per case. All 54 paired
observations matched the parent in coefficient values, retained
intervals, allocation counts and requested bytes. The quadratic
needed one 144-byte request. The first linear query in a fresh
process needed four requests totaling 264 bytes, then one of 96 bytes.

The debug test executable with the matched probe and new regressions
grew by 104,960 bytes on this host. This is a development target.
The counters cover the calling thread. They do not measure peak
memory, scalar growth in general, or elapsed time. Revisit the
extra work polls when measuring whole point and contact workloads.

### VTM flag descriptions (27 December 2026)

**Keep the documented word and trait implementation.** Callers can
inspect the validation and reserved-bit rules at each local signature.
Generic set methods now require the trait in scope and run at runtime.
The [flag audit](rustdoc-audit.md#direct-vtm-flag-documentation-27-december-2026)
compared the release CLI files against `2cc703d45`. The local
`vtm-export` and `vtm-voxelize` files shrank by 1,016 and 520 bytes.
The development VTM test executable with the comparison probe grew by
4,328 bytes. The nightly Voxelis library estimate fell from 12,768
to 11,807 compiler units. These are separate builds and measures.
They establish no timing or peak memory improvement. Recheck the
method set and the word mask before adding a second encoding bit.

### Native base witnesses (27 December 2026)

**Keep the checked witness table.** The constructor can now report a
refused allocation before publishing a field. It polls the active work
scope while building the table. The [review](rustdoc-audit.md#native-base-witnesses-27-december-2026)
compared tuples repeating the explicit point 7, the positive square
root of 2 and the positive cube root of 2. All 36 paired debug samples
matched in allocation count and requested bytes, including copies
of the inputs. The 33-axis case used 10,347 requests and 648,592
requested bytes in each run. The dispatch counts also matched.

These observations cover construction on the test thread. They do
not measure peak memory, elapsed time or downstream curve imports.
Revisit the polling cost and retained data when extending cancellation
and checked storage to the radical maps and source validation.

### Selected polynomial export (27 December 2026)

**Keep the checked graph traversal.** Export now holds the active
ancestor path and visits dependencies one at a time. It retains one
output index per occurrence. The [review](rustdoc-audit.md#selected-polynomial-export-27-december-2026)
checks export of the same native ∛2 value under three output counts.
Nine paired debug runs per count gave the following allocation totals
on the test thread during export, with byte-identical encoded graphs.

| Output count | Earlier requests | Current requests | Earlier requested bytes | Current requested bytes |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 35 | 28 | 4,172 | 3,828 |
| 37 | 34 | 28 | 6,812 | 4,116 |
| 4,096 | 34 | 28 | 331,532 | 36,588 |

A separate cubic quotient probe included selection, arithmetic, export,
encoding, replay and verification. Each of nine paired runs per policy
used 53 fewer requests and 2,464 fewer requested bytes. Dispatch counts
matched. These measurements cover requested allocations only. Check
peak memory and traversal cost for deep towers and many distinct
outputs in the next review.

### Selected polynomial rows (27 December 2026)

**Keep checked rows and reuse numerator storage.** Refusing a small
coordinate or normalization buffer could abort a selected calculation.
The [review](rustdoc-audit.md#selected-polynomial-rows-27-december-2026)
compares selection of the positive root of x³ = 2, forming (3x + 1)/x,
encoding and replaying the pair, and checking both equations and sign.

Each of nine paired debug runs under each policy needed five fewer
allocation requests and 1,808 fewer requested bytes on the test thread.
The encoded definitions and dispatch counts matched. These counts cover
the combined calculation, including verification. They do not establish
peak memory, throughput or cost for a deeper tower. Revisit retained
row capacity and sharing table costs on wide and repeated extensions.

### Selected source unions (27 December 2026)

**Keep checked source rows and reuse duplicate axes.** Refusal of one
compact equation could split two occurrences of √2 across different
axes. The [source union review](rustdoc-audit.md#selected-source-unions-27-december-2026)
also reproduced an abort when the tuple itself could not be reserved.

For two lists of 1, 8 and 32 copies each of ∛2, the completed union
retained one axis and both index lists. Each of nine paired observations
per size saved 1, 15 and 63 allocation requests respectively (192, 2,880
and 12,096 requested bytes). Dispatch counts matched at each size.
These debug probes count requests in the union on the test thread.
They exclude input preparation and do not measure peak memory or
throughput. Reusing a three-term row for a proved linear equation can
retain one spare slot. Check larger distinct tuples, shared owners and
the complete lifetime of nested selections in the next cost review.

### Independent coefficient fields (27 December 2026)

**Keep the selected-field join for missing source axes.** The
[incidence and order regressions](rustdoc-audit.md#independent-coefficient-fields-27-december-2026)
need both sets of coefficient relations. The previous successful chord
control kept its complete dispatch trace. For 48 certified signs on
prepared cubic frames, the debug probe measured 17.94–24.38 ms per sign
(median 22.31 ms), 21,749–24,995 allocation or reallocation requests
and 1,296,176–1,484,664 requested bytes on the test thread. The solver
charged 128–264 refinements and zero promotions. These totals exclude
setup and intersection. The parent declined this sign, so there is no
completed time comparison. Measure peak storage, linked size and growth
with more axes before extending the join to formula roots.

### Native Bézier refinement (27 December 2026)

**Keep the explicit outcome and retryable base cache.** The
[native review](rustdoc-audit.md#native-bézier-refinement-27-december-2026)
reproduced publication of an unchanged isolator as a completed
64-step refinement. The cache now reserves the owner before publication.
Concurrent callers can wait for initialization. A failed attempt leaves
the slot open. Successful native selections, certainty receipts, work
charges and dispatch counts agreed with the parent for 56 observations
from a fresh process and 56 after a common cache exercise. These are
single-thread controls. Check contention, peak memory and linked size
when revisiting the other shared parameter owners.

### Root refinement and field enclosures (27 December 2026)

**Keep for typed failure and proof reuse.** The
[refinement review](rustdoc-audit.md#root-refinement-and-field-enclosures-27-december-2026)
reproduced a lost equation refusal and an abort during comparison.
Bisection stages only the changed interval. Comparison reports borrow
unchanged inputs, extending the required input lifetime. New retained
equations and histories require successful reservations. All 24 root
and 12 field observations matched the parent on completed selections,
signs where requested, policy observations and dispatch. These controls
do not measure peak memory, timing or shipped size. Revisit when the
native parameter owner and shared evidence caches are reviewed.

### Selected root comparison and source boxes (27 December 2026)

**Keep for typed resource failure.** The
[selected root review](rustdoc-audit.md#selected-root-comparison-and-source-boxes-27-december-2026)
reproduced a successful sign after a refused source comparison.
Field admission now follows parent links without building an extension
list. Successful curve comparisons matched the parent on 28 optimized
controls including dispatch, certainty and warm allocation counts.
Four solver controls matched interval, sign and dispatch results.
No timing, peak memory or shipped size claim follows. Revisit as
refinement owners and retained source caches gain fallible storage.

### Exact point equations and selected tuples (27 December 2026)

**Keep for recoverable storage failures.** The
[point equation review](rustdoc-audit.md#exact-point-equations-and-selected-tuples-27-december-2026)
reproduced two process aborts. On optimized x86-64 Linux, 20 solver
cases matched their results, dispatch traces, allocation counts and
requested heap peaks. No measured stack peak grew. The development
client gained 4,888 text bytes and 136 data bytes. Four curve face
checks matched their signs and traces while saving two to five
allocation requests each. Shipped sizes, curve stack peaks and elapsed
time remain unmeasured. Recheck when isolated parameters and comparison
fallbacks propagate their remaining storage failures.

### Bivariate specialization and separator proofs (27 December 2026)

**Keep for recoverable storage failures.** The
[specialization review](rustdoc-audit.md#bivariate-specialization-and-separator-proofs-27-december-2026)
reproduced two process aborts. The optimized x86-64 Linux development
client matched 17 results and dispatch traces. For the five graphs
followed by a fiber query, warm allocations fell by 10 to 21 requests
and peak requested heap fell by 280 to 848 bytes. No measured stack
peak grew. Client text shrank by 5,692 bytes and data grew by 608 bytes.
Shipped sizes and elapsed-time effects remain unmeasured. Review again
when the remaining selector and factor storage becomes fallible.

### Checked derivatives and tangent numerators (27 December 2026)

**Keep for recoverable storage failures.** The
[derivative review](rustdoc-audit.md#polynomial-derivatives-and-tangent-numerators-27-december-2026)
reproduced aborts in differentiation, coordinate selection and vertical
multiplicity. A refused row now permits an exact retry. The optimized
solver client on x86-64 Linux matched the parent’s results and dispatch
traces in 18 cases. For 129 numerator coefficients and W = 1+t²,
warm peak requested heap fell from 56,584 to 34,696 bytes. No measured
stack peak grew. The development client gained 17,708 text bytes and
the parameter benchmark lost 2,040 text bytes. Shipped size is unmeasured.

Four runs per revision on CPU 5 alternated order in pairs. All eleven
strict benchmark checksums matched. For 20,000 selected point and
tangent queries, the median polynomial quadratic time rose from 130.917
to 136.587 ms and the rational quadratic time from 131.472 to 136.517 ms.
The polynomial quadratic uses a dedicated first derivative. These
timings do not isolate the cost of the general derivative row.
Recheck both image paths with matched compiler caches and profile
the coordinate projections before changing their proof order.

### Selected root witnesses and image guards (26 December 2026)

**Keep for typed failure and exact retry.** The
[guard audit](rustdoc-audit.md#selected-root-witnesses-and-image-guards-26-december-2026)
closes the three aborts left by the preceding coefficient change.
Recheck the cost of recursive sign classification and shared owner
storage when extending the remaining optional paths.

On x86-64 Linux, Rust 1.95.0, optimized default features, the following
raw exports used fewer allocations than `e6461492c`. Counts and
cumulative requests were unchanged for the other six fixtures.
Requested peak and retained bytes matched for every raw save, and
each released its allocations on drop.

| Fixture | Allocations | Cumulative requested bytes |
| --- | ---: | ---: |
| Selected coefficient square root | 7,816 → 7,232 | 414,052 → 397,700 |
| Nonlinear image | 215 → 189 | 22,084 → 21,028 |

**Memory exception.** Repeated the [coefficient workload](#selected-point-coefficient-storage-26-december-2026)
in 16 fresh process pairs per fixture. One worker constructed the
source, exported raw and JSON, loaded, validated and re-encoded the
model, held all four objects and dropped them, then repeated the
cycle. No increase in allocation or reallocation counts, cumulative
requests or requested peak, retained or residual bytes.

`cumulative.log` retains the earlier charges against `2b16cad2d`.
For each fixture, pass and metric, charge the larger positive
difference against the freshly measured parent or the preceding
recorded maximum. Apply the same cumulative caps of 5% of the
original maximum and 512 heap or 4,096 stack bytes, whichever is
smaller. A zero baseline permits no growth. Largest additional
glibc usable charges were 224 bytes at peak, 128 retained and 96
after drop. Largest cumulative charges were 288, 160 and 96 bytes,
leaving 224, 352 and 416 bytes on those rows. Stack increases for
the paired query, translated pair, selected root and sixth root
were 240, 160, 144 and 144 bytes, leaving 1,290, 1,384, 1,454 and
1,454 bytes. The earlier 48-byte cubic fiber charge remains.

Usable heap peaked at 242,456 bytes and stack at 57,016, leaving
over half of the respective 1 MiB and 2 MiB allowances free. Stack
watermarks scan bytes from worker startup through return, excluding
pthread teardown. No scan was censored. Unwritten stack space can
escape detection. These limits exclude RSS, allocator metadata,
concurrent execution and recovery costs beyond the measured cycles.
Refusal and retry tests check outcomes separately.

The 23 Rust files gained 552 lines net, including tests. Nightly
monomorphization estimates rose from 529,469 to 530,728 in Hypersolve
and from 1,801,756 to 1,802,036 in Hypercurve with SVG and triangulation.
Instantiations changed by +12 and −18. Archive object text grew by
10,971 and 9,799 bytes and data changed by −152 and +1,272. Stable
development section totals fell by 12,296 bytes for spline replay,
8,224 for archive limits and 8,200 for selected archive. No shipped
image was measured.

On a shared Xeon E5-2680 v2, three series of six alternating pairs
on logical CPU 12 compared 500 warm raw saves per fixture excluding
drop. Nonlinear image medians fell by 2.94%, 18.80% and 2.56%.
Across 23 archive benchmarks with matching checksums, median changes
ranged from −4.05% to +12.34%, −7.29% to +34.18% and −5.77% to
+3.82%. Replay of 16 cuts took 6.77%, 4.04% and 2.57% longer.
Recheck that path before extending the replay work.

On CPU 14, four alternating pairs matched outcome counts on nine
algebraic fiber cases and eleven Bézier parameter cases. Median
changes ranged from −4.48% to +0.72% and −1.42% to +4.20%
respectively. Boundary root isolation was slower in all four pairs.
Development section totals changed by +4,096 and −12,288 bytes.
On CPU 10 the 200 operation steps totaled 138.90 seconds on the
parent, 182.74 during a busy build and 148.14 on repeat. These
runs establish neither a general speedup nor runtime parity.

### Selected point coefficient storage (26 December 2026)

**Keep for typed failure and retry.** The [coefficient audit](rustdoc-audit.md#selected-point-definitions-and-coefficient-storage-26-december-2026)
reproduced 24 aborts on `2b16cad2d`. Three still occur in solver
validation. Recheck the cost of the borrowed branch and topology
rejection paths when extending storage checks. Do not retain excess
capacity from imported query rows.

On x86-64 Linux with Rust 1.95.0, optimized default features, raw
export gave the following counts. The seven point fixtures save a
chord to (3,1). Definition-only requests and bytes were unchanged.
Requested peak and retained bytes for each save matched, and all raw
outputs released their allocations on drop.

| Fixture | Allocations | Cumulative requested bytes |
| --- | ---: | ---: |
| Cubic fiber | 17 → 14 | 5,676 → 5,388 |
| Pair of cubic queries | 45 → 31 | 13,924 → 12,964 |
| Translated pair | 63 → 42 | 17,380 → 16,084 |
| Two expressions of one quadratic root | 20 → 17 | 6,996 → 6,708 |
| Selected coefficient square root | 7,819 → 7,816 | 414,340 → 414,052 |
| Nonlinear image | 226 → 215 | 22,780 → 22,084 |
| Sixth root by fiber | 32 → 26 | 11,636 → 11,108 |
| Mapped unit branch | 16 → 16 | 4,612 → 4,612 |

**Memory exception.** Sixteen fresh process pairs per fixture ran
one worker each. Both cold and repeated calls constructed the source,
saved raw and JSON, decoded, validated and re-encoded, retaining all
four objects until drop. The first implementation retained 768 extra
requested bytes on the two paired cases. Checked copies at import
removed that growth. The final workers showed no increase in allocation
or reallocation counts, cumulative requests or requested peak,
retained or residual bytes.

`account.log` records incremental and cumulative positive charges and
remaining bytes per fixture, pass and metric against `2b16cad2d` with
no prior charges for this workload. Each cap is the smaller of 5% of
its baseline maximum and 512 bytes for heap or 4,096 for stack. Zero
allows no growth. Largest glibc usable increases were 208 bytes at
peak, 96 retained and 32 after drop, leaving 304, 416 and 480 bytes
respectively. Only the cubic fiber stack increased, from 26,984 to
27,032 bytes, charging 48 of 1,349 bytes and leaving 1,301.

Half of a 1 MiB heap allowance and half of the 2 MiB thread stack
must remain free. Usable heap peaked at 242,280 bytes and stack at
57,016. The byte watermark covers worker startup through return,
excluding pthread teardown. No scan was censored. Unwritten stack
space can escape detection. These fixture limits exclude concurrency,
RSS and allocator metadata. Separate refusal and retry tests do not
establish a memory bound for arbitrary input or solver recovery.

Two series of six alternating pairs on logical CPU 12 of a shared
Xeon E5-2680 v2 matched checksums. Each warmed raw timing covered
500 exports excluding drop. Translated pair medians decreased 6.71%
and 6.69%. The mapped branch took 4.89% and 5.19% longer. Across 23
benchmark cases median changes ranged from −3.92% to +8.21% and
−3.85% to +3.86%. Selected replay rose 8.21% then fell 0.03%.
Topology rejection took 3.32% and 3.86% longer.

Nightly Hypercurve and HyperBREP monomorphization estimates fell
from 1,802,447 to 1,801,756 and 981,644 to 980,504. Instantiations
fell by 22 and 91. Object text changed by −4,020 and −21,586 bytes,
data by −2,288 and +24. Stable development section totals changed
by +4,064 bytes for spline replay, −4,048 for archive limits and
+4,112 for selected archive. No shipped image was measured.

### Checked planar archive rows (26 December 2026)

**Keep for failure handling.** The [planar archive audit](rustdoc-audit.md#planar-archive-controls-and-knots-26-december-2026)
reproduced 11 allocator aborts on `e03bacead`. The same refusals
now yield numeric exhaustion and allow exact retry. Revisit the
extra cost on short rational spans and parallels before extending
the encoder to further coefficient tables.

Eight process pairs on x86-64 Linux matched allocation, reallocation,
requested and allocator-usable maxima across eight models. A raw save
of the 256-control spline still requested 49,688 bytes in four
allocations, retaining 49,680 until drop. All saves released their
increments on drop. Four fresh worker pairs per fixture matched peak
and retained heap, post-drop increments and stack high water through
construction, save, JSON, validation and re-encoding. The largest stack
measurement was 51,568 bytes on a 2 MiB thread. Cold runs retained
up to 42,904 requested bytes after drop. Repeat increments were zero.

The initial six alternating pairs overlapped compilation. Raw export
medians rose by 0.61–50.08%. A repeat with 24 pairs ranged from
−0.08% to +13.55%. A further 24 pairs measured 5,000 warm raw saves
per fixture on CPU 12, excluding output drop. The reversed parallel
was slower in every longer pair. This is a correctness change with a
measured time cost.

| Raw save | Parent median ns | Checked median ns |
| --- | ---: | ---: |
| Rational semicircle | 548.5 | 576.3 |
| Clamped semicircle | 682.2 | 687.6 |
| Periodic NURBS | 888.6 | 947.2 |
| Reversed parallel | 677.0 | 774.3 |
| Chord from arc | 8,368.9 | 8,287.6 |
| Chord from parallel | 8,911.4 | 8,857.4 |
| 256-control spline | 18,504.0 | 18,517.3 |
| Reversed restriction | 3,475.5 | 3,411.5 |

Across two series of six pairs, all 23 archive benchmark checksums
matched. Median changes ranged from −5.54% to +9.13% and from −1.46%
to +6.64%. The largest relative increases in both series were degree
rejections. The second series measured 1.98–2.60% slower encoding in
`selected_archive`. The nightly monomorphization estimate fell from
981,861 to 981,644 and instantiations from 29,521 to 29,474. Library
object text grew by 6,176 bytes and data by 824. Stable development
binary section totals fell by 16,388, 8,204 and 16,404 bytes for
spline replay, archive limits and selected archive. No shipped image
was measured.

### Checked native archive tables (26 December 2026)

**Keep.** On `7a4c29dce`, the public cuboid export aborted on an
eight-byte allocation refusal. The [archive audit](rustdoc-audit.md#native-archive-tables-and-retry-26-december-2026)
covers the typed failure and successful retry. Revisit the planar
definition buffers and selected replay costs when changing these paths.

Eight process pairs measured the raw save alone on x86-64 Linux.
The table uses requested bytes. Cumulative requests include growth.
The peak includes temporary storage and the result. All three models
released the entire increment on drop.

| Solid | Reallocations before → after | Cumulative before → after | Peak before → after | Retained before → after |
| --- | ---: | ---: | ---: | ---: |
| Unit cube | 6 → 0 | 43,920 → 25,872 | 29,808 → 25,872 | 29,192 → 25,256 |
| Two through-holes | 12 → 0 | 168,464 → 74,960 | 103,664 → 74,960 | 101,448 → 72,744 |
| One enclosed void | 9 → 0 | 90,584 → 51,704 | 59,576 → 51,704 | 58,360 → 50,488 |

Four fresh worker pairs per fixture constructed each of 11 models,
saved raw and JSON forms, validated and re-encoded, retained the inputs
and outputs together, then dropped them and repeated the sequence.
The first cold through-hole comparison found 35,400 versus 35,432
allocator-usable bytes after drop. Requested bytes matched at 32,032.
Across those and 64 further alternating pairs, both builds had median
35,384 and maximum 35,432 usable bytes after drop. The cold requested
peak fell from 1,012,042 to 954,634. No combined maximum increased
for the measured heap counters or worker stack. The largest fill scan
was 54,776 bytes on a 2 MiB stack in both builds. Process RSS and
other stacks were outside this probe.

Two series of six alternating pairs timed 500 warm raw saves per
fixture per process. Median time fell 13.57–15.84% and 10.14–13.00%
respectively for the four solids. Build activity differed between
series. All three archive benchmarks retained their checksums.
Selected rational trim replay took 4.88% and 0.31% longer at the
median. The archive limits decode/encode case took 4.80% and 1.03%
longer. These observations do not establish a general replay speedup.

Nightly monomorphized cost rose from 981,692 to 981,861 while
instantiations fell from 29,611 to 29,521. Release library object
text fell by 42,800 bytes. Stable section totals changed by +8,252,
−16 and +4,116 bytes in the spline replay, archive limits and selected
archive development binaries. No shipped image was measured.

### Native sweep replay and source tables (26 December 2026)

**Keep.** HyperBREP checks growth of shared definition tables, equation
rows, model curves and topology lists. It reuses the decoded curve table
and transfers fresh direct spline buffers between validation passes.
The [replay audit](rustdoc-audit.md#native-sweep-replay-and-source-tables-26-december-2026)
records the refusal, retry, dispatch and exact comparison evidence against
`a5da5618f`. Recheck cuboid validation, encoding and library size when
extending checked storage to the remaining archive tables.

**Rejected retaining every buffer unchanged.** The first implementation
kept spare JSON capacity. For a NURBS extrusion this increased the cold
worker's requested peak from 709,728 to 721,920 bytes and retained bytes
from 516,368 to 528,560. The revolution also retained 12,192 extra bytes.
The final implementation moves a full array directly and reserves the
live length before moving elements from an oversized array.

Four process pairs per model measured construction, raw save, JSON,
validation, re-encoding, simultaneous retention and drop twice on a
2 MiB worker. All eight fixtures matched or improved on the parent for
peak, retained and post-drop requested and allocator-usable bytes.
Maximum worker stack by fill scan fell from 37,104 to 37,080 bytes.
All four direct 256-control sweeps requested 49,152 fewer bytes over
each pass. Eight further process pairs measured individual calls.
Cloning and validating a prepared NURBS extrusion fell from 127,944
to 66,408 requested bytes. Allocator rounding still varied. During
Bézier extrusion replay after two validations the returned JSON used
131,080 versus 135,152 usable bytes for 131,072 requested in both builds.
Both cleared on drop. Process RSS and other stacks were outside the probe.

Two series of six alternating pairs used Rust 1.95 on x86-64 Linux,
pinned to CPU 12 on a shared host. Validation alone took 52.10–54.41%
less time on prepared direct spline sweeps and 49.59–52.09% less after
fresh parsing. The repeat put the freshly parsed NURBS extrusion at
38.79 µs against 80.97 µs. Parsing and drop were outside the timer.
The affine profile showed no comparable improvement. Cuboid validation
after parsing rose 2.43% and 1.95%, losing all twelve pairs.

The three `selected_archive` encoding rows took 2.54–4.00% more time
in the first series and 0.67–1.35% more in the repeat. The four replay
rows improved by 0.93–3.30%. Spline replay with re-encoding ranged from
−0.93% to +1.06% initially and −0.65% to −0.01% in the repeat. Prepared
injectivity rose 3.5 ns in both. The 36 benchmark pairs matched on
metadata and checksums. The 200 certified `successive_operations` rows
matched on geometry and allocation columns. That chain excludes HyperBREP.

Nightly monomorphization estimates rose 981,057 to 981,692 while
instantiations fell 29,655 to 29,611. Release library object text grew
46,685 bytes. Stable section totals for the three development binaries
fell 28 bytes for spline replay, 4,072 for archive limits and 28 for
selected archives. No shipped image was measured.

### Checked spatial archive storage (26 December 2026)

**Keep.** HyperBREP now reports refused spatial storage and supports
retry while writing control nets directly from borrowed definitions.
The [audit](rustdoc-audit.md#spatial-archive-storage-and-replay-26-december-2026)
records the scope, regressions and matched bytes and dispatch against
`352f02138`. Revisit the small selected replay slowdowns when reviewing
profile reconstruction.

On x86-64 Linux with Rust 1.95, six alternating pairs pinned to CPU 12
timed 500 warmed `to_raw` calls per sample including drop. Median time
fell 37.00–43.71% on seven spline fixtures and 13.17% on a cuboid.
Each fixture improved in all six pairs. The fixtures covered 256
controls, nested sweep profiles, 16 × 16 nets and a tensor image.
The 256-control NURBS fell from 58.83 to 37.06 µs.

The same serial runs put full spline replay with re-encoding at
−1.16% to +0.62%. Selected trims cost 0.34–0.62% more, consistent with
+0.23–0.58% across ten earlier paired samples. In `selected_archive`,
native and selected encoding took 1.79% and 2.04% less time and
16-cut encoding took 0.32% more. The four replay rows took 1.46–2.62%
more time. They decode and check models without calling the changed
encoder. Raw JSON decode and encode cost 1.03% more and degree rejection
rose from 1,171.5 to 1,241 ns. These too bypass the spatial encoder.
The initial run overlapped compilation. Neither it nor the repeats
establish a general end-to-end speedup. Checksums matched, as did
metadata across all 66 harness pairs. The 200 certified rows of
`successive_operations` matched on geometry and allocation columns.
That target does not depend on HyperBREP.

Across eight fresh process pairs the cold NURBS save went from six
allocation calls to five, 98,836 to 61,732 requested bytes and 98,516
to 61,732 peak live requested bytes. During rational Bézier replay
after two saves, peak allocator-usable bytes rose 457,136 to 465,056
while peak requested fell 448,864 to 448,624. The returned JSON used
131,072 requested bytes in both builds and 131,080 versus 135,152
usable bytes. Both deltas cleared on drop.

Four further process pairs per fixture measured construction, save,
checked reload, re-encoding, concurrent retention and cleanup twice on
a 2 MiB worker. Peak and retained requested and usable bytes fell on
each fixture. Maximum requested peak fell 732,136 to 728,104 and usable
peak fell 763,704 to 759,672. Maximum observed worker stack remained
37,104 bytes by fill scan. These samples exclude other stacks and
process RSS and establish no universal resource bound.

Nightly estimated monomorphized size rose 980,715 to 981,057 while
instantiations fell 29,724 to 29,655. Release library object text fell
15,541 bytes. Stable development binary section totals rose 16,392,
12,264 and 20,496 bytes for `spline_replay_cost`, `archive_limits` and
`selected_archive` respectively. No shipped image was measured.

### Spatial parameters and cached projections (26 December 2026)

**Keep.** The [parameter audit](rustdoc-audit.md#spatial-parameter-ownership-and-directed-endpoints-26-december-2026)
covers the API and exact comparison witnesses against `bf8b564e1`.
Borrow native projections on read. Build authored projections on demand.
Fetch each STEP endpoint only when its candidate is reached.

The first implementation copied each cached projection. Warm comparison
of 1,000 independent weighted images took 1.393 ms against 1.278 ms in
an 18-sample repeat. With borrowing, a fresh paired repeat gave 1.247 ms
against 1.320 ms. Archive cases in that repeat were 1.04–2.73% slower
and affine round trips were 1.83% slower. The six-sample
serial run showed 4.08% faster weighted comparisons, archive rows
0.73–2.18% slower and a 3.52% increase on the 13 µs prepared
injectivity row. Serial retained-parameter rows ranged from −0.59% to
+0.10%. These shared-host samples do not establish a general speedup.
Checksums and archive metadata matched. The 200 certified
`successive_operations` rows matched on geometry and reported allocator
columns. That target's dependency tree excludes HyperBREP.
Six cone exchange samples per build gave a median of 3.533 s against
3.604 s with the same certified receipt. The measured workload made
180 fewer allocation requests and requested 11,520 fewer bytes.

Across three fresh processes per fixture, requested heap peaks matched
at 25,624 bytes for selected affine evaluation, 35,736 for reversal,
132,293 for a selected edge split and 409,791 for split and replay.
Request counts and requested live bytes before and after drop matched
on both passes. Maximum usable heap in replay rose by 16 bytes to
421,096. Maximum observed worker stack fell from 39,000 to 38,984 bytes
on a 2 MiB stack. These measurements omit allocator internals and do
not bound process memory or arbitrary chains.

Nightly monomorphization estimates changed by −2,411 in HyperBREP and
+663 in I/O. Release library object text changed by −40,514 and +876
bytes respectively. The eager STEP endpoint pair cost an additional
1,636 I/O text bytes in the trial. Development binary section totals
fell by 16,404, 4,092, 4,084, 4,104, 16,364 and 36,848 bytes for
spline replay, retained points, retained parameters, selected topology,
selected archives and cone exchange. Rust source grew by 73 lines,
including tests and documentation. No shipped image was measured.
Recheck archive timings and the I/O increase with linked consumers at
phase close.

### Selected spatial points and vectors (26 December 2026)

Keep [checked image and vector allocation](rustdoc-audit.md#selected-spatial-points-and-vectors-26-december-2026).
On x86-64 Linux with Rust 1.95.0, shared curve points requested
128 bytes instead of 136, planes 32 instead of 48 and rational
images 128 instead of 144 across two earlier allocations. A cold
projection cache and each new retained vector requested eight extra
bytes. Clones of joint, normalized, native and planar vectors saved
2,736, 5,064, 840 and 392 bytes respectively. Normalizing the joint
partial saved 22 requests and 2,728 bytes.

Maximum observed bytes over three fresh release processes per case
include the source, selection, point, derivatives or partials, clones,
affine transport, repeated exact queries and cleanup. Surface cases
also normalize and form a cross product. Retained output was measured
before drop. Each worker repeated the chain, with the same savings
in requested bytes on its second pass. Residual bytes after drop and
reallocation counts were unchanged.

| Chain | Peak requested, parent → current | Retained, parent → current | Stack watermark, parent → current |
| --- | ---: | ---: | ---: |
| Native quadratic | 52,118 → 51,286 | 43,867 → 43,035 | 45,816 → 45,864 |
| Lifted quadratic | 42,048 → 41,656 | 35,504 → 35,112 | 45,624 → 45,624 |
| Plane | 18,232 → 18,200 | 17,288 → 17,256 | 16,304 → 16,304 |
| Bilinear patch | 147,152 → 133,832 | 108,280 → 94,960 | 22,224 → 21,872 |

For these four single-worker probes, `memory.py` checks positive
growth against `5e586ae6d` separately for each chain and pass.
The smaller of 5% of each original value and 512 bytes for heap
or 4,096 bytes for stack applies to incremental and cumulative growth.
Only the native stack incurred a charge, 48 bytes (0.105%), leaving
2,242 whole bytes under the tighter limit. All other charges were
zero. Required headroom was half the 2 MiB thread stack and half
a 1 MiB heap allowance. The largest current glibc usable heap peak
was 140,520 bytes. The byte watermark covers worker startup through
both calls, excluding final pthread teardown. Unwritten space may
escape measurement. These are fixture limits for one selected
quintic root and at most four controls. Concurrent calls, allocator
metadata and whole-process memory remain outside this account.

Six alternating runs per revision on a Xeon E5-2680 v2 gave matching
checksums and metadata for all 15 workloads. Spline medians ranged
from 0.47% faster to 0.43% slower. The 100 eight-replay batches
took 1,538 ms, up from 1,534 ms. Point medians ranged from 1.89%
faster for shared identity to 1.55% slower for an authored line.
Development text shrank by 8,900 bytes for spline replay and grew
by 5,600 bytes for retained points. These samples establish neither
a general throughput change nor shipped binary size.

### Spatial curve ownership and parameter maps (26 December 2026)

Keep the [fallible curve owners and lazy witnesses](rustdoc-audit.md#spatial-curve-ownership-and-parameter-maps-26-december-2026).
They allow recovery from refused storage and keep visit evidence
across rotation trims. With Rust 1.95.0 on x86-64 Linux, a `Curve3`
handle shrank from 16 bytes to 8. Each of ten measured constructors
made one fewer allocation. The shared definition request grew from
1,032 bytes to 1,040. Eliminating the eager 16-byte witness saved
eight bytes overall on native and affine curves. Four other retained
evaluators used the remaining eight bytes, keeping total requests
unchanged. Constructing and trimming a fresh circle requested 2,088
bytes in three calls, down from 2,096 in four. Its first restriction
installs an eight-byte witness shared by later restrictions.

Compared six runs per revision on a Xeon E5-2680 v2. All 15 workloads
retained their checksums and archive metadata. The first series
overlapped other jobs and showed a marked timing shift within the
parent runs. Repeated after those jobs finished, reversing the order.
Median elapsed time rose 0.79–1.04% across seven spline replay cases.
The 100 batches of eight replays rose from 1,523 to 1,536 ms.
Prepared injectivity fell 1.86%. Seven point workloads ranged from
5.03% faster for shared identity to 1.38% slower for a fresh line
carrier. Development text grew by 2,256 bytes for spline replay and
shrank by 4,140 bytes for retained points. Neither series measures
peak heap, shipped size or general throughput.

### Prism reconstruction and shared surfaces (26 December 2026)

Keep [checked prism dispatch and fallible surface construction](rustdoc-audit.md#prism-reconstruction-and-shared-surfaces-26-december-2026).
They prevent two false successes and nine process aborts on storage
refusal. On x86-64 Linux with Rust 1.95.0 and a Xeon E5-2680 v2,
each measured surface owner requested 920 bytes, down from 928.

All four prism and eleven coplanar cases retained their certified
receipts. Median elapsed time over three paired prism runs increased
1.8–2.9%. In one coplanar pair per case, elapsed time increased
1.3–11.5%. Axial torus reconstruction rose from 2,674 to 2,981 ms.
The similarity matrix rose from 33,966 to 35,513 ms. These pinned
runs shared a host with concurrent builds. Repeat under controlled
load before attributing the slowdown. Cumulative requested bytes
fell by 288–25,672 per measured workload. Median allocation counts
changed by +1 for equal heights and −5 for covering cylinders, with
no other change in the paired comparison. Counts can vary across runs.
Development harness text shrank by 72 bytes for prisms and 216 bytes
for coplanar cases. Each data section grew by 192 bytes. Peak memory
and shipped binary size remain unmeasured.

### Collinear segment storage (26 December 2026)

Keep the [fixed endpoint collection](rustdoc-audit.md#collinear-segment-storage-26-december-2026).
Refusing the four-reference reservation aborted both parent classifiers.
The replacement compacts a prefix of the four candidates, preserving
comparison order and the qualification of later comparisons.

| Median ns per call | Strict parent | Strict current | Approximation permitted, parent | Approximation permitted, current |
| --- | ---: | ---: | ---: | ---: |
| Planar overlap | 1,034 | 1,006 | 1,033 | 1,006 |
| Spatial overlap | 1,405 | 1,363 | 1,406 | 1,362 |
| Planar reversed first segment | 1,014 | 979 | 1,014 | 978 |
| Spatial reversed first segment | 1,389 | 1,346 | 1,390 | 1,346 |
| Projected shared edge | 8,203 | 8,172 | 8,198 | 8,160 |

Each warmed call above saved one 32-byte request on x86-64 Linux.
The first strict spatial window still retained 176 bytes in both builds.
Two local frames grew by 16 bytes. The largest observed stack watermark
for each complete call family held steady or fell. Scalar storage and
arbitrary input depth remain outside this measurement.

Across 200 certified steps of `successive_operations`, requested bytes
fell by 17,792 in 556 fewer calls. Per-step peak growth was unchanged.
The Hyperlimit release object lost 373 text bytes and gained 24 data
bytes. The predicate and successive-operation development executables
shrank by 1,384 and 936 file bytes. The [audit](rustdoc-audit.md#collinear-segment-storage-26-december-2026)
records the timing protocol and its limits.

### Coplanar contact reports (26 December 2026)

Keep the [qualified projection and triangle reports](rustdoc-audit.md#coplanar-contact-reports-26-december-2026).
The ordered edge prefix fits in nine inline slots. For one reversed
common edge the direct and spatial calls each went from two allocations
to one, requesting 32 bytes instead of 41 per call in warmed windows
of 128 iterations. The projected report shrank from 32 to 20 bytes
and the enclosing spatial report from 48 to 31 on x86-64 Linux.

| Median ns per call | Strict parent | Strict current | Approximation permitted, parent | Approximation permitted, current |
| --- | ---: | ---: | ---: | ---: |
| YZ projection after two zeros | 1,116 | 406 | 1,116 | 406 |
| Projected shared edge | 8,345 | 8,604 | 8,316 | 8,590 |
| Spatial shared edge | 14,577 | 14,524 | 14,577 | 14,502 |

Each median covers 90 batches of 500 calls over six pinned release
runs per build against `8e06d5aa8`. Inputs were small integers.
The direct report took slightly longer while retaining qualification
and reducing storage. Only the candidate could assert the direct
receipts. The development probe grew by 3,120 file bytes. These
measurements provide no general speedup or bound on symbolic work.
Recheck the direct cost when reviewing collinear segment scratch.

### Planar turns and projected area (26 December 2026)

Keep [the turn order and exact magnitude change](rustdoc-audit.md#planar-turns-and-projected-area-26-december-2026).
Four rational comparisons distinguish equal, opposite and different
directions with a checked receipt. The earlier Boolean exposed only
the less-than answer. Calling `Real::abs` on a clockwise rectangle's
signed area also eliminates an unnecessary policy comparison.

In a pinned x86-64 Linux release probe against `c957d7dfa`, median
nanoseconds per four comparisons went from 2,088 to 2,082 under
`STRICT` and 2,079 to 2,082 under `APPROXIMATE_512`. The rectangle
magnitude went from 1,178 to 1,141 and 1,179 to 1,142 respectively.
The new magnitude construction is policy independent. Those two
measurements repeat it alongside the corresponding turn workloads.
Each median covers 150 batches of 2,000 iterations. Variation between
runs exceeded several differences. Only the final turn probe could
check certainty. No general timing advantage is established.

Both builds recorded zero allocator calls in warmed 128-iteration
windows on these small integers. The development executable grew
by 3,176 file bytes. Symbolic evaluation can still allocate and
the probe gives no shipped size bound. Recheck the comparison costs
when changing the planar determinant or receipt aggregation.

### Projected division receipts (26 December 2026)

Keep [the denominator decision](rustdoc-audit.md#projected-division-receipts-26-december-2026)
on scalar errors and projected constructions. A terminal refusal can
occur for a strictly positive denominator. Compare the same rational
values against `4a0af0337` on x86-64 Linux. The parent could verify the
successful reciprocal receipt. Only the new version can verify it on
the returned projected ratios and spatial point.

Under each policy, three release windows of 64 calls each agreed across
versions. The reciprocal, second-axis fallback and line ratio recorded
zero allocation requests. The first strict spatial window retained
456 bytes after a single warmup. It requested 38,240 bytes in 514
allocations and peaked at 1,048 bytes above its initial live balance.
All subsequent spatial windows requested 37,888 bytes in 512 allocations,
peaked at 592 bytes and returned to their starting balance. The counters
exclude allocator overhead and provide no bound for symbolic inputs.

The development probe grew by 6,256 file bytes. The predicate benchmark
grew by 49,064 bytes with additional assertions, a collapse row and
source replay. No shipped size or comparative timing claim follows.
Recheck the spatial expression and decision costs when the adjacent
plane-event API carries its own receipts.

### Directional support buffers (26 December 2026)

Keep the [checked Hyperlimit reservations](rustdoc-audit.md#directional-support-buffers-26-december-2026).
A refused slab or scratch buffer used to abort the process. Refresh can
now return the storage need after restoring the original witnesses.
The two closed plane queries share a temporary copy of the carrier rows.

Against `da8f17dd5`, a warmed 13-axis release probe measured 64 complete
iterations per policy on x86-64 Linux. Both policies gave these counts.
Requested bytes include full resize destinations. Peak growth excludes
allocator internals. The plane row includes classification and replay
against the source. Every window returned to its starting live balance.

| Work per iteration | Requests including resizes | Requested bytes | Peak growth in bytes |
| --- | ---: | ---: | ---: |
| Witnessed construction | 3 → 1 | 11,872 → 5,512 | 6,784 → 5,512 |
| Clone, extend, rebuild | 7 → 7 | 29,704 → 29,704 | 12,424 → 12,424 |
| Plane report and replay | 8 → 5 | 41,088 → 25,536 | 20,352 → 15,168 |

Both revisions ran the same certified six-axis Criterion fixtures on CPU 5.
Two runs per revision used 40 samples each, a one-second warmup and
three seconds of measurement. The plane report with local replay took
30.13–30.40 µs on the parent and 27.15–27.17 µs here. The box rows cost
slightly more. Projection went from 11.78 to 11.82–11.83 µs, and the box
report with local replay from 12.16–12.23 to 12.33–12.44 µs. These are
ranges of point estimates on this host. The release probe grew by 1,184
bytes and the matched benchmark by 80 bytes. Both are development binaries.
Recheck box cost and retained capacity for early separation at phase close.

### Mechanical profile receipts (26 December 2026)

Keep [one entry point per profile](rustdoc-audit.md#mechanical-profile-receipts-26-december-2026).
The public functions accept exact conversions and return the certainty of
the entire profile construction. Each family shares its validation and
geometry across scalar input types.

A release caller used integers, binary64, owned and borrowed exact values
with both policies. Putting the sampling loops in generic functions produced
four copies of each rack and airfoil loop. Moving them behind conversion
reduced the probe from 25,015,720 to 24,812,736 bytes. The parent
`19bb948a9` required caller conversions for the same explicit policies.
Its probe was 5,256 bytes smaller than the final one, with 3,104 fewer
text bytes. The final binary contains one definition of each of the five
geometry routines plus the specialized conversion code.

The release shared objects shrank by 464 bytes with curve and tracing
and 496 bytes with the feature pipeline. The profile, feature and
successive-operation benchmark executables shrank by 2,264, 1,160
and 488 bytes respectively. These are local build sizes.

The table gives median microseconds per construction on CPU 6. Ten
process pairs alternated order with two warmups and seven timed samples
per process, three calls per sample. All counts and checksums matched.

| Profile | Parent | Final |
| --- | ---: | ---: |
| Involute gear | 5,365.08 | 5,351.77 |
| Cycloidal gear | 4,972.39 | 4,967.45 |
| Straight-flank rack | 86.66 | 85.69 |
| Cycloidal rack | 551.10 | 551.22 |
| NACA airfoil | 2,852.24 | 2,879.36 |

All ranges overlap. In one successive-operations run per revision,
all 200 steps agreed on allocation calls, bytes requested and peak
growth. Total step time went from 132.82 to 135.39 seconds on different
cores under concurrent load. These measurements do not establish
a speedup or timing equivalence. Recheck input specialization and
airfoil cost when migrating the other sampled constructors.

### Revolution wall storage (26 December 2026)

Keep [checked ring reservations and implicit angular indices](rustdoc-audit.md#revolution-wall-storage-26-december-2026).
The two adjacent row starts suffice even at an axis fan. Removing the
per-vertex index buffers also removes a refusal point. The remaining
wall buffers report their required element counts on allocation failure.

The native release probe revolved a side-two square touching the axis
and dropped each certified mesh. It counted allocation and reallocation
requests after one warmup with `curve,dispatch-trace` enabled and trace
recording off. The table compares medians against `278d6db80` over eight
process pairs on CPU 6, alternating order. Each time is the per-call mean
within a process, in microseconds. Request reductions agree under both
policies. Bytes sum requested sizes, including reallocation targets.

| Turn and intervals | Calls per batch | Fewer requests per call | Fewer bytes per call | STRICT µs before → after | APPROXIMATE_512 µs before → after |
| --- | ---: | ---: | ---: | ---: | ---: |
| +360°, 4 | 220 | 12 | 3,620 | 34.39 → 31.32 | 34.72 → 31.58 |
| −270°, 3 | 140 | 11 | 3,140 | 47.40 → 44.48 | 48.09 → 45.04 |
| +360°, 32 | 10 | 18 | 31,396 | 3,529.88 → 3,512.29 | 3,521.76 → 3,514.95 |

The 32-interval ranges overlap. These observations on a shared host
do not establish a general speedup or a bound on peak memory. The raw
WASM image shrank by 3,778 bytes and the Node image by 3,723. The
native release shared object shrank by 1,936 bytes and the development
probe by 18,032. The intermediate Rust library archive grew by 69,982
bytes including metadata. Recheck large mixed profiles and validation
storage when changing downstream mesh ownership.

### Sweep and twist reservations (26 December 2026)

Keep the [fallible reservations](rustdoc-audit.md#sweep-and-twist-reservations-26-december-2026)
for the sweep tables, twist sections and shared mesh emitter.
The empty twist validates its parameters and table size without
creating any sections. A refused buffer can now be retried in the
same process.

The native probe counted allocations and reallocations after one
warmup using the debug build with curve and tracing enabled. The
counter ran outside trace recording. The table gives reductions per
call for a unit square unless the source is empty. Byte counts sum
requests and do not measure peak or retained memory.

| Input | Fewer requests | Fewer bytes requested |
| --- | ---: | ---: |
| Eight-section closed sweep | 1 | 576 |
| Seven-section open sweep | 1 | 864 |
| 15 intervals, zero twist, constant scale or taper to apex | 2 | 2,880 |
| Empty, 15 intervals, 90° twist, STRICT | 633 | 43,488 |
| Same empty case, APPROXIMATE_512 | 628 | 42,608 |
| Triangulation or signed straight extrusion | 0 | 0 |

Two runs each alternated eight pairs of Node processes pinned to one
CPU. Both used the wasm profile and generated bindings, warmed each
case 16 times and compared median elapsed times. Timings include
construction, certainty, sampling and projection flags, vertex and
triangle counts, and release of the returned objects. Each process
ran STRICT first. Compare each policy only with itself.

| Case and calls per process | STRICT, first / repeat | APPROXIMATE_512, first / repeat |
| --- | ---: | ---: |
| Closed sweep, 40 | −1.00% / +0.03% | +2.25% / +1.27% |
| Constant scale and zero twist, 100 | −3.59% / −2.94% | −1.19% / −1.10% |
| Empty 90° twist, 500 | −93.24% / −93.22% | −96.09% / −96.19% |

The closed sweep took longer under the approximate policy in both
comparisons with its parent. Both policies certified all timed cases.
Only the empty fixture shows a large repeatable saving. The raw WASM
module decreased from 14,995,014 to 14,986,955 bytes. The generated
Node module decreased from 13,548,642 to 13,540,522 WASM bytes.

### Unit directions for rotation (26 December 2026)

Keep [unit directions for rotation](rustdoc-audit.md#unit-directions-for-rotation-26-december-2026).
The type enforces the length assumption behind the identity shortcut
and lets a sweep reuse each normalized chord or bisector. The comparison
uses the same checked normalization and scalar retry on the parent.

Each run alternated eight pairs of local release processes pinned to
one CPU, without optional features. Each process checked exact outputs
on every iteration. The turn aligns positive X with the direction of
`(4, 0, 3)`. Percentages compare median elapsed times.

| Operation | 2,000 calls | 10,000 calls | Allocation requests per 10,000 calls in both revisions |
| --- | ---: | ---: | ---: |
| Normalize | −0.01% | +0.43% | 0 |
| Align X with X | −22.60% | +0.32% | 0 |
| Turn with prebuilt directions | −1.88% | −5.61% | 1,440,029 totaling 94,721,864 bytes |
| Normalize and turn | −1.93% | −6.39% | 1,440,000 totaling 94,720,000 bytes |

The identity result varied substantially between runs. These timings
do not establish a speedup. Requested bytes do not measure peak memory.
Hyperlattice object text grew from 969,516 to 970,962 bytes with 1,120
data bytes in both. The 10,000-call development executable grew from
6,442,760 to 6,443,816 bytes. Neither measurement estimates shipped
image size.

### Affine frames and dot products (26 December 2026)

Keep the [frame dot-product operations](rustdoc-audit.md#affine-frames-and-dot-products-26-december-2026).
They apply to arbitrary axes. Callers with orthonormality evidence
still have a direct inverse and fused product. Other callers use the
matrix solver for inversion or right division. Both dot-product paths
share the three negated column products that translate the origin.

The comparison uses two runs of eight alternating process pairs on
one pinned CPU, with local release builds and no optional features.
Each median covers 20,000 completed calls per process, including
clones and exact output assertions. The first three cases use a
translated quarter turn. The last case exercises ordinary inversion
on a translated shear in both revisions.

| Operation | Median change, first run | Median change, repeat | Allocations per call in both |
| --- | ---: | ---: | ---: |
| Forward matrix | +1.20% | +1.85% | 0 |
| Frame dot products | −0.13% | +1.16% | 0 |
| Fused product | +0.28% | −0.14% | 4 totaling 704 bytes |
| General shear inverse | +1.86% | +1.59% | 1 of 176 bytes |

Relative to `e3f63dff6`, the forward and general inverse medians
rose in both runs. Their release object instruction bytes matched
before relocation. These samples do not isolate the cause or show
a speedup. Hyperlattice object text fell by 1,191 bytes to 969,516
with data unchanged at 1,120 bytes. The development executable
shrank by 1,040 bytes. Recheck the timing differences in linked
modeling workloads and measure symbolic frame costs at the next review.

### Signed row selection and permutation proofs (26 December 2026)

Keep the [checked permutation](rustdoc-audit.md#signed-row-selection-and-permutation-proofs-26-december-2026).
One four-index scan excludes singular selectors from inverse and right
division. Forward selection still allows repeated coordinates. Reserving
batch storage before selection makes allocation refusal recoverable.

The table compares local release builds without optional features against
`5eb23a579`. Each median covers eight alternating process pairs pinned to
one CPU. Each process checked 20,000 results per case for the row order
`[+Y, -X, +W, -Z]`, with the proof prepared once outside the timed loop.

| Operation | Parent ms | Current ms | Allocation requests per call in both |
| --- | ---: | ---: | ---: |
| Inverse | 13.569 | 13.480 | 0 |
| Right division | 26.415 | 26.334 | 0 |
| One vector | 3.967 | 3.976 | 0 |
| Sixteen vectors | 61.759 | 61.570 | 1 of 3,072 bytes |

Ranges overlapped in every case. The first implementation using
`rows.map` and individual pushes raised median division and batch times
by 8.5% and 15.8%. Inlining four selections and extending the reserved
vector removed that measured penalty. Hyperlattice object text grew
by 254 bytes to 970,707. Data stayed at 1,120 bytes. The development
probe grew by 2,656 bytes on disk. These observations cover small
integers on one host. Recheck one-shot validation, symbolic costs and
linked size on constrained targets at the next review.

### Triangular shape checks (26 December 2026)

Keep the [triangular shape checks](rustdoc-audit.md#triangular-shape-checks-26-december-2026).
They prevent a named substitution formula from silently dropping
entries. Ordinary 3×3 and 4×4 inputs add three and six cheap zero
checks respectively. Unresolved entries can incur exact rational
reduction. The general solver retains its existing dispatch.

Eight alternating pairs of local release processes compared
`1c3e5eeb0` and the new code without optional features. Each batch
ran 2,000 repetitions of ordinary and checked inversion and both
right divisions, including cloning and exact output assertions.
The inputs used a unit diagonal and one corner entry of 3. No
allocation or reallocation was observed within the warmed batches.

| Matrix and triangle | Parent median | Current median |
| --- | ---: | ---: |
| 3×3 upper | 10.415 ms | 10.266 ms |
| 3×3 lower | 10.392 ms | 10.319 ms |
| 4×4 upper | 19.618 ms | 19.836 ms |
| 4×4 lower | 19.808 ms | 20.040 ms |

Timing ranges overlapped in all four comparisons. The Hyperlattice
object text grew from 967,172 to 970,453 bytes. The linked development
probe grew from 6,321,752 to 6,418,008 bytes. These measurements
cover the rational fixture and local binaries. They establish no
performance bound for symbolic reduction or deployed size budget.
Recheck linkage on constrained targets and measure repeated unresolved
symbolic checks at the next review.

### Dimension projection and blueprint export (26 December 2026)

Keep the [checked drawing path](rustdoc-audit.md#dimension-projection-and-blueprint-export-26-december-2026).
It distinguishes unresolved projections from visible strokes, skips
inapplicable labels and rejects infinite display spans. Glyph layout
borrows its samples. SVG converts each drawable endpoint once and
inserts the header after writing the body, moving the line bytes.

Ten alternating process pairs compared release builds with only
`hershey-text` against `5dc39b31f`. Each warmed the same 3–4–5
measurement with an offset of (−4, 3, 0), checked the exact main
stroke, compared each drawing to its local reference and compared
the 19-stroke SVG bytes across builds. Calls and requested bytes
include reallocations and exclude peak and retained memory.

| Timed batch | Parent median | Current median | Allocation calls | Requested bytes |
| --- | ---: | ---: | ---: | ---: |
| 100 annotations | 8.382 ms | 7.346 ms | 22,701 → 22,301 | 3,587,676 → 3,011,676 |
| 1,000 SVG exports | 11.601 ms | 9.711 ms | 28,000 → 10,000 | 6,246,000 → 5,220,000 |

The unoptimized SVG probe was slower with and without text. These
timings cover one warm fixture. The release development probe grew
from 9,179,248 to 9,200,952 bytes and the local release shared
library from 2,956,256 to 2,956,496 bytes. The shared library size
does not isolate Rust callers of the changed API. Revisit header
insertion cost on larger drawings and compare deployed targets
before drawing broader performance conclusions.

### Symbolic frame orientation (26 December 2026)

Keep the [certified seed preference](rustdoc-audit.md#symbolic-frame-orientation-26-december-2026).
It prevents a change in roll after refinement on the witnessed
directions. Six alternating process pairs compared the same checked
frame outputs on `265885dea` and the new implementation. Each process
primed its inputs and checked both vectors on every call. Times are
median milliseconds per batch on a shared host. The allocator counts
include reallocations and exclude stack use and retained memory.

| Direction | Pairs | Parent ms | Current ms | Parent calls | Current calls | Parent requested bytes | Current requested bytes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| X | 1,000 | 1.617 | 1.614 | 0 | 0 | 0 | 0 |
| Z | 1,000 | 1.530 | 1.517 | 0 | 0 | 0 | 0 |
| (0, 3, 4) | 1,000 | 2.809 | 2.868 | 11,000 | 11,000 | 328,000 | 328,000 |
| Nearly X, leading π | 20 | 1.886 | 1.557 | 12,580 | 10,906 | 714,480 | 638,224 |
| (e, π, 0) | 20 | 0.260 | 0.331 | 2,020 | 2,540 | 155,040 | 182,400 |
| (π, π, 0) | 20 | 0.187 | 0.200 | 1,460 | 1,460 | 108,800 | 108,800 |

The first design formed the normalized square unconditionally on
these symbolic cases. It requested 259,200 bytes on (e, π, 0) and
306,400 on the tie. Checking the original coordinates first reduced
both. The ordinary symbolic case still costs more than on the parent.
Release object text grew by 7,283 bytes and the linked development
client gained 12,040 text bytes. These sizes do not measure shipped
applications. Revisit the ordinary case and code size at phase close.
The measurements support no general throughput claim.

### Axis frames and assembly failures (26 December 2026)

Keep the [rational tangent and strict dimension checks](rustdoc-audit.md#axis-frames-and-assembly-failures-26-december-2026).
The mixed-axis witness retains its roll after refinement. Symbolic
directions can also avoid a failed second normalization. A release
Hyperlattice object and a linked development client each gained 1,496
text bytes against `8977b2d53`. The three rational workloads kept
their allocation counts. Six alternating samples of 1,000 exact pairs
gave parent and current medians of 1.607 and 1.605 ms for X, 1.518
and 1.502 ms for Z, and 2.803 and 2.816 ms for (0, 3, 4). These
shared-host observations establish no speed ranking.

Keeping the first nonzero displacement component by reference saved
one allocation and 192 requested bytes per strict dimension on both
debug fixtures, a negative axial displacement and a 3-4-5 diagonal.
All endpoint, offset and length assertions passed. Requested bytes
exclude retained memory and stack use. Revisit code size and seed
stability across multiple symbolic coordinates at the next phase review.

### Borrowed contour splits and pre-release APIs (26 December 2026)

Keep [borrowed split traversal](rustdoc-audit.md#borrowed-contour-splits-and-pre-release-apis-26-december-2026).
On the rectangular crossing fixture, counting ten visits used three
allocations for either flattened row on `292c6a814`. Traversal now
borrows the original entries. The debug probe observed zero requests
for each indexed checksum, saving 1,568 requested bytes for parameters
and 1,792 for markers per traversal. All thirteen other workloads kept
their request counts and bytes. Sixty comparisons matched on values,
certainty and complete dispatch snapshots across STRICT and
APPROXIMATE_512.

Thirty alternating process pairs on CPU 13 gave these median times
in nanoseconds. Both programs checked counts before measuring.
The time for each count includes policy entry and receipt handling.

| Workload | STRICT parent | STRICT current | APPROXIMATE_512 parent | APPROXIMATE_512 current |
| --- | ---: | ---: | ---: | ---: |
| Count parameters | 454 | 15 | 484 | 15 |
| Count markers | 573 | 15 | 601 | 15 |
| Construct map | 717 | 725 | 735 | 729 |
| Construct markers | 992 | 981 | 994 | 973 |
| Construct fragments | 2,197 | 2,157 | 2,233 | 2,169 |

Other median paired changes ranged from −4.09% to +1.92%.
The linked development probe's text fell from 4,345,855 to 4,321,087
bytes. Debug test text grew from 72,601,736 to 72,629,024 bytes.
These measurements include the linked stack changes and exclude
shipped images. No peak-memory, general speedup or stack-wide
performance claim follows. Recheck long charts and displaced preview
chords before specializing traversal or retaining new proof caches.

### Contour ordering and split evidence (26 December 2026)

Keep the [checked sort and split paths](rustdoc-audit.md#contour-ordering-and-split-evidence-26-december-2026).
Parent `b71440bdb` panicked on a partial order and an unaddressable
split table. The added checks cost most on small splits. Revisit
endpoint row initialization and the cost of work checks on short bins
without removing rollback or retry evidence.

The release probe reused the 64-edge stars, 128-edge polygons and
indexed batch from [the sweep measurements](#sweep-and-winding-storage-26-december-2026).
For two crossing squares it copied and readmitted two events, built
markers and a split map on the first square, and constructed all six
fragments from the retained events. Each process checked the certified
answers, warmed each query ten times and timed 10, 30, 30, 1,000,
1,000, 1,000 and 500 calls respectively, including result destruction.

The table shows medians in ns per call and median paired changes for
60 groups on CPU 13. Each group ran the parent, retained change and
an alternative in one of the six possible orders. Builds and tests
ran concurrently. Two earlier 30-pair runs alternated the parent and
retained change. Marker cost rose by 21–24% in those runs. Split map
cost rose by 3–5%, smaller than in the three-way run. Absolute times
varied substantially with system load.

| Case | STRICT before → after | Change | APPROXIMATE_512 before → after | Change |
| --- | ---: | ---: | ---: | ---: |
| Stars | 199,408 → 199,369 | −0.01% | 857,111 → 873,051 | +1.90% |
| Polygons | 18,903 → 17,708 | −6.37% | 535,984 → 532,489 | −0.78% |
| Indexed batch | 351,207 → 349,809 | −0.37% | 353,836 → 352,879 | −0.23% |
| Event admission | 822 → 823 | −0.13% | 824 → 824 | −0.10% |
| Markers | 810 → 969 | +19.42% | 807 → 976 | +21.02% |
| Map | 635 → 713 | +12.56% | 645 → 725 | +12.68% |
| Split | 1,993 → 2,204 | +10.75% | 1,990 → 2,192 | +10.43% |

Rejected two individual pushes in place of extending each row with its
endpoint pair. In the same groups they saved 1.07–2.32% on markers
and 1.80–1.90% on the split, while maps took 0.29–0.94% longer and
the indexed batch took 2.25–2.47% longer. The batch does not construct
markers, so differences of this size may reflect executable layout
or measurement variation. The alternative offers no clear overall win.

Across 13 debug workloads, three measurements per policy, allocation
requests and byte totals matched the parent. Marker and map measurement
included flattening. Each used 11 requests, for 2,976 and 2,496 bytes
respectively. The complete split used nine for 2,192 bytes. The
67-key rational ordering fallback used two for 1,072 bytes. These
measurements exclude peak memory and the cost of incomplete operations.
Release probe text grew from 4,309,567 to 4,339,587 bytes. The
alternative measured 4,338,451. Debug test probe text grew from
72,407,960 to 72,593,540 bytes including regressions. Neither probe
measures a shipped application.

### Sweep and winding storage (26 December 2026)

Keep the [checked event and index storage](rustdoc-audit.md#sweep-and-winding-storage-26-december-2026).
Parent `fa487fbcc` bypassed refusal checks on these paths. Revisit
the cost of coincident contours, especially the per-overlap box and
work checks. Retain the single-event shortcut. It still validates the
parameter and returns a checked reference row.

The release probe used exact conversions of rounded vertices for two
64-edge stars (46 point events) and two 128-edge polygons (two point
events). It also classified a vertex, center and exterior witness on
the first polygon, intersected a square with itself (four overlaps),
and selected one event on the first edge of a crossing square. STRICT
can use the dyadic path for both polygon pairs. Each process checked the certified answer, warmed each case
ten times and measured 10, 30, 30, 100 and 5,000 calls respectively,
including result destruction. Selection reused a constructed event set.
Two runs each alternated execution order across 30 process pairs on
CPU 13 during other builds. Columns report second-run medians in ns
per call and median paired changes in each run.

| Case | STRICT before → after | Changes | APPROXIMATE_512 before → after | Changes |
| --- | ---: | ---: | ---: | ---: |
| Stars | 378,169 → 377,741 | −0.61%, −0.60% | 1,612,496 → 1,617,327 | +0.30%, +0.85% |
| Polygons | 29,688 → 30,039 | +1.52%, +1.87% | 1,083,534 → 1,076,680 | −0.82%, −0.88% |
| Indexed batch | 670,144 → 672,484 | +0.96%, +0.40% | 682,395 → 684,040 | +0.02%, +0.20% |
| Coincident square | 67,722 → 70,388 | +5.29%, +4.33% | 59,588 → 62,884 | +4.94%, +5.48% |
| Single selection | 176 → 148 | −17.25%, −15.76% | 177 → 148 | −16.93%, −17.71% |

In debug measurements the first checked sort requested two allocations
and 232 bytes for one event and its release times rose by 24–30%.
Deferring the sorting row until a second match reduced the parent's
one request for 224 bytes to one for 8 bytes. Reusing the permutation
reduced the indexed batch from 788 requests for 184,158 bytes to 783
for 183,166 under both policies. Under APPROXIMATE_512 the stars went
from 6,111 requests for 253,968 bytes to 6,105 for 252,464 and the
polygons from 1,534 for 119,936 to 1,529 for 118,944. Other request
totals held across the eight cases. Counts exclude deallocation and
do not measure peak memory.

Release probe text grew from 4,241,427 to 4,251,055 bytes. The debug
test probe grew from 72,233,680 to 72,366,596 text bytes including new
tests. Both are development artifacts. These results establish neither
a shipped size bound nor a general performance guarantee.

### Native query filters (26 December 2026)

Keep the [resource failure and retry corrections](rustdoc-audit.md#native-query-filters-26-december-2026).
Parent `bad33ce9e` could return an answer after refusing a box.
The largest measured cost is on two small crossing rectangles.
Revisit repeated work checks around warm queries while retaining
cancellation, refusal and retry coverage.

Each release process used a four-edge square and a second rectangle
crossing two edges. A single query classifies one interior point.
The batch classifies an interior, boundary and exterior point.
The contact query excludes the square's legal junctions. The pair
query constructs both intersection events and counts the point hits.
Each case had 100 warmups and 1,000 certified calls including result
destruction. Two runs used 30 alternating process pairs each on CPU 13.
The table gives the second run's medians in ns per call and the
median paired changes in the first and second runs.

| Case | STRICT before → after | Changes | APPROXIMATE_512 before → after | Changes |
| --- | ---: | ---: | ---: | ---: |
| Single | 1,417 → 1,484 | +4.39%, +4.93% | 1,433 → 1,492 | +3.67%, +4.15% |
| Batch | 10,120 → 10,223 | +1.75%, +1.07% | 10,120 → 10,261 | +1.77%, +1.51% |
| Contacts | 8,198 → 8,314 | +0.55%, +1.28% | 8,235 → 8,363 | +0.39%, +1.18% |
| Pair | 3,294 → 3,571 | +9.15%, +8.50% | 6,302 → 6,740 | +7.00%, +6.97% |

The release development probe's text grew from 4,243,495 to
4,261,247 bytes. The instrumented debug test executable, including
new regressions, grew from 72,124,564 to 72,235,804 text bytes.
These are development artifacts. Concurrent builds and other tests
can affect the timings. No shipped size or general throughput
conclusion follows.

On both policies the square contact scan dropped the temporary
vector of borrowed boxes. Warm debug allocation requests fell
from 14 to 13 and requested bytes from 1,152 to 1,120. The other
seven workloads matched the parent across three repeats per policy.
All 32 successful observations matched on the recorded result,
certainty and dispatch trace. The pair probes compare counts.
Permanent tests check source indices and coordinates separately.

### Finite support bounds (26 December 2026)

Keep the [refusal and retry fixes](rustdoc-audit.md#finite-support-bounds-26-december-2026).
The parent `1278a5e42` could publish a box after a denied reservation.
The new checks cost time on repeated queries. Measure opportunities
to reduce repeated work checks and rational temporaries without
changing failure order or weakening the corner and subdivision tests.

Compared release builds on CPU 13 with 30 alternating process pairs,
then repeated the experiment. Each policy and fixture gets 100 warmups
and 1,000 certified queries including result destruction. Fresh runs
use separately constructed inputs prepared outside the timer. Warm runs
reuse one input per case across queries and policies. The fixtures
are (2t,t²) over [0,1], its left parallel at distance −2, a quadratic
with weights 1, −1/2, 1 requiring one bisection and the unit quarter
circle. Columns give repeat medians in ns per query and the paired
median time changes for the first and repeat runs.

| Input and query | STRICT before → after | Changes | APPROXIMATE_512 before → after | Changes |
| --- | --- | --- | --- | --- |
| Fresh parabola | 1,010 → 968 | −4.27%, −4.39% | 810 → 795 | −4.41%, −3.71% |
| Fresh parallel | 1,676 → 1,564 | −7.17%, −6.57% | 1,385 → 1,315 | −5.26%, −5.33% |
| Fresh mixed net | 32,753 → 34,831 | +4.28%, +6.30% | 31,793 → 33,859 | +5.18%, +6.52% |
| Fresh arc | 4,055 → 4,121 | +1.95%, +1.81% | 4,059 → 4,164 | +2.66%, +2.57% |
| Warm parabola | 402 → 419 | +4.26%, +4.20% | 402 → 418 | +4.06%, +3.97% |
| Warm parallel | 885 → 940 | +5.40%, +5.75% | 892 → 932 | +5.09%, +4.45% |
| Warm mixed net | 6,163 → 6,627 | +6.68%, +6.65% | 6,132 → 6,605 | +7.01%, +6.89% |
| Warm arc | 2,951 → 3,296 | +11.15%, +11.48% | 2,956 → 3,313 | +12.38%, +11.62% |

A separate debug probe compared two successive calls on six supports
under both policies. Fresh processes with the same successful workload
gave 24 identical boxes, certainty receipts and full dispatch traces.
All 36 warm allocation counts and requested byte totals matched.
The trimmed hull and retained quarter circle each requested 208 bytes
in two requests. The mixed net requested 3,712 bytes in 31 requests.
Interleaving refused queries changed later arithmetic cache paths
in ten traces. The revised code stops before work done by the parent
on those refusals. All subsequent successful boxes and receipts
still matched. These probes do not establish peak memory or whole
model performance.

Development text grew from 14,657,415 to 14,662,159 bytes in the
warm release probe, from 14,673,071 to 14,677,815 in the fresh probe
and from 72,007,212 to 72,093,744 in the debug probe with tests.
The Rust change adds 572 net lines including fixtures. Shipped image
size and instruction counts remain unmeasured. Recheck on long
mixed-weight nets and repeated contact queries at the next phase review.

### Retained samples and native ownership (26 December 2026)

Keep the checked reservations and the distinction between geometric
declines and resource failures. Compare `351842cbf` to the
[audited change](rustdoc-audit.md#retained-samples-and-native-ownership-26-december-2026)
on the even-odd triangle (0,0), (10,0), (0,10) with a triangular hole
(1,1), (3,1), (1,3). Both finite projections use tolerance 0.01.
For each run, alternate process order in 30 pairs pinned to CPU 13.
Each process warms each query 100 times, then times 1,000 certified
completions including result destruction. The table gives medians
in microseconds on the repeat with fewer concurrent jobs and paired
median time changes for both runs, first during builds then on repeat.

| Query | STRICT before → after | Paired changes | APPROXIMATE_512 before → after | Paired changes |
| --- | --- | --- | --- | --- |
| Boundary profiles | 44.88 → 44.39 | +1.52%, −1.23% | 49.86 → 49.52 | +1.70%, −0.72% |
| Material components | 45.25 → 45.01 | +1.95%, −0.50% | 49.91 → 49.80 | +1.77%, −0.48% |
| Display profiles | 58.96 → 57.97 | −0.15%, −1.73% | 64.02 → 63.36 | +0.35%, −1.14% |
| Native ownership with finite vertices | 59.14 → 58.12 | −0.24%, −1.91% | 64.11 → 63.24 | +0.40%, −1.47% |

The timing direction changed on several paths. These runs do not
establish a general speedup. In the debug probe, allocating exactly
one profile saved 216 requested bytes for grouping, single-component
extraction and native ownership with finite vertices under both
policies. Grouping held at 180 and 198 allocation requests respectively,
falling from 12,754 to 12,538 bytes and 14,626 to 14,410 bytes.
The other measured allocation totals were unchanged. Counts stop
before destruction. All 28 successful results, four native-view
declines, certainty receipts and dispatch traces matched the parent.
Interrupted results are recorded separately.

Development text grew from 17,231,779 to 17,233,067 bytes for the
release probe and from 71,974,696 to 72,056,524 bytes for the debug
probe including the tests. Peak memory and shipped size remain open.
Recheck costs on multiple components, curved material and large hole
counts before extrapolating. The 512-material PCB regression checks
ownership without a paired cost comparison.

### Display parameters and profile ownership (26 December 2026)

Keep the checked restrictions and shared profile assembly. Release
measurements compare `c8e7367eb` with the
[audited revision](rustdoc-audit.md#display-parameters-and-profile-ownership-26-december-2026).
The even-odd region has vertices (0,0), (10,0), (0,10) and a triangular
hole with vertices (1,1), (3,1), (1,3). The display tolerance is 0.01.
Each of 30 alternating process pairs on CPU 13 ran 100 warmups then
1,000 complete calls including certification and drop. The table gives
median microseconds per call and median paired changes during other builds.

| Public query | STRICT before → after | APPROXIMATE_512 before → after |
| --- | --- | --- |
| Finite profiles | 60.50 → 59.32 (−1.9%) | 65.10 → 64.78 (−1.0%) |
| Native ownership | 60.34 → 59.39 (−1.7%) | 64.92 → 64.64 (−0.5%) |
| Finite curve paths | 5.43 → 5.10 (−6.4%) | 5.56 → 5.12 (−8.0%) |
| Sampled modeling contours | 11.94 → 11.75 (−2.1%) | 11.98 → 11.73 (−2.4%) |

In the debug probe the same straight rings used a tolerance of 32.
Both profile methods moved each sampled vertex list into its owner.
Requests and cumulative requested bytes per call fell from 219 / 15,258
to 217 / 14,858 under STRICT and from 237 / 17,130 to 235 / 16,730
under APPROXIMATE_512. Modeling held at 108 requests and fell from
5,736 to 5,568 bytes. Internal cubic queries retained 29 / 6,928 for
the representative, 84 / 7,288 for the chord and 24 / 6,688 for path
assembly. Allocation counts exclude destruction. All six queries
matched the parent on successful outputs, certification and dispatch
in fresh processes. After injected failures 12 of 24 traces changed
in rational arithmetic reuse. The parent could continue past the
failed reservation, so those retries have different cache histories.

Development text rose from 16,880,751 to 16,888,787 bytes for the
release probe and from 71,593,416 to 71,950,744 bytes for the debug
probe including regression tests. Shipped size and peak memory remain
unmeasured. Small timing changes need confirmation on a quiet host.
Revisit selected endpoints, large hole counts and projected nesting
separately before generalizing these results.

### Affine measurements and chord bounds (26 December 2026)

Keep the failure checks and borrowed controls. On `e470cb37d` a refused
affine table hid an available integral or changed the subdivision.
The [audit](rustdoc-audit.md#affine-measurements-and-chord-bounds-26-december-2026)
gives exact expectations for (2t,t²) on the unit interval. Both policies
certified all four successful queries, cold and warm. Outputs and
dispatch counts matched the parent across all 16 comparisons.

The debug probe counted allocation requests and cumulative requested
bytes for one call. Each pair of counts repeated four times under
both policies. The warm source already has its projected controls.

| Query | Cold requests / bytes, before → after | Warm requests / bytes, before → after |
| --- | --- | --- |
| Area | 6 / 504 → 4 / 336 | 1 / 24 → 0 / 0 |
| Area and first moments | 18 / 2,904 → 14 / 2,256 | 13 / 2,424 → 10 / 1,920 |
| Certified segmentation | 7 / 400 → 6 / 376 | 3 / 64 → 2 / 40 |
| Finite polyline | 12 / 664 → 11 / 640 | 8 / 328 → 7 / 304 |

Warm release medians below are nanoseconds per public call on CPU 13.
Each of 30 alternating process pairs ran 100 warmups then 2,000
calls per query and policy, including certification, materialization
and drop. The chord tolerance was one. This repeat ran alongside
integration tests. Percentages are medians of paired changes.

| Query | STRICT before → after | APPROXIMATE_512 before → after |
| --- | --- | --- |
| Area | 547 → 603 (+10.4%) | 546 → 603 (+10.4%) |
| Area and first moments | 11,392 → 11,296 (−0.7%) | 11,384 → 11,315 (−0.6%) |
| Certified segmentation | 1,831 → 2,052 (+12.7%) | 1,833 → 2,009 (+9.4%) |
| Finite polyline | 2,823 → 3,227 (+14.6%) | 2,859 → 3,220 (+12.8%) |

The first run during builds also showed slower area and chord calls
(+10.8% to +13.8%). The small change in moments reversed direction.
Development text grew from 71,463,848 to 71,527,968 bytes in the debug
test and from 14,970,707 to 14,993,251 in the release probe. An isolated
inlining trial improved area relative to the parent but kept both chord
regressions and raised release probe text to 15,242,667 bytes. Left it
out. Revisit the work checks and vertex growth costs with larger nets
and multi-chord paths. These probes measure neither peak memory nor
shipped size.

### Selected signs and affine points (26 December 2026)

Keep the checked polynomial table, affine controls, weights and point
owners. Refusing any of these allocations could abort the process on
`0c514e570`. The [audit](rustdoc-audit.md#selected-signs-and-affine-points-26-december-2026)
records which requests were tested and where the guarantees end.

The first comparison covers sign and point handling before the
line reduction change. The fiber selects u = α on (u−α)(u+1)² = 0
with α positive and 2α² = 1. The sign query includes four explicit high zero coefficients.
Both point queries build (1+3t, 4−2t). Times are median microseconds
per 20 warm release calls including drop, over 30 alternating process
pairs on CPU 13 during other builds. Requests and cumulative bytes
per call stayed the same in both revisions under both policies.

| Query | STRICT | APPROXIMATE_512 | Requests | Bytes requested |
| --- | ---: | ---: | ---: | ---: |
| Sign of 2u²−1 | 640.75 → 630.63 | 621.28 → 618.67 | 239 | 15,212 |
| Point at t = −2 | 114.12 → 112.22 | 111.32 → 108.76 | 38 | 2,560 |
| Point at t = u | 43.58 → 44.73 | 42.75 → 43.62 | 13 | 1,960 |

The selected point took longer in both samples. Its bounds were
inspected outside the timed calls. Recheck on an idle machine when
extending refusal handling to other point consumers. Development test
executable text grew from 46,588,227 to 46,633,419 bytes. This probe
does not measure peak memory or shipped artifact size.

A separate native debug comparison covers the complete production
change. For (2t,0) on [0,1], a clamped quadratic NURBS and the same
rational Bézier span both retained the exact ordered line, certified
receipt and dispatch trace. Reading weights and controls directly
removed temporary arrays. Each count held for four trials per policy.

| Reduction | Cold requests | Cold bytes | Warm requests | Warm bytes |
| --- | ---: | ---: | ---: | ---: |
| NURBS | 5 → 4 | 480 → 336 | 0 → 0 | 0 → 0 |
| Rational Bézier | 9 → 6 | 736 → 544 | 4 → 2 | 256 → 208 |

### Retained rational queries (26 December 2026)

Keep the [fallible inspection path](../MIGRATIONS.md#retained-rational-queries-2026-12-26).
The [audit](rustdoc-audit.md#retained-rational-queries-26-december-2026)
reproduced process aborts on refused storage and a successful copy
after work was denied. The checked path preserves the original
denominator and reports failure to archive writers.

The release probe against `10a30bad6` evaluates a = (1+y³)/(2y⁴−y−1)
at y³ = 1/2. Reversal reads 1−a. The last row builds the quotient,
converts it to a parameter, recovers its recipe and compares it with 2.
Times are median microseconds per 20 warm calls including drop in
30 alternating process pairs on CPU 13 during other builds. Requests
and cumulative bytes per call agreed across three warm samples and
both policies.

| Query | STRICT | APPROXIMATE_512 | Requests | Bytes requested |
| --- | ---: | ---: | ---: | ---: |
| Read a | 10.34 → 12.35 | 10.26 → 11.94 | 4 → 4 | 480 → 480 |
| Read 1−a | 23.46 → 22.81 | 23.00 → 22.21 | 6 → 4 | 744 → 528 |
| a+a | 1,114.05 → 1,094.09 | 1,094.89 → 1,087.02 | 276 → 276 | 11,624 → 11,616 |
| (a+a)/a | 3,997.89 → 4,005.31 | 4,033.07 → 3,968.90 | 1,052 → 1,052 | 41,648 → 41,632 |
| Recover and compare | 28,043.64 → 28,472.08 | 27,999.69 → 28,565.62 | 9,403 → 9,403 | 451,432 → 451,400 |

Direct reads and the full comparison took longer in both samples.
Recheck these paths on an idle machine when extending storage checks
to other selected scalars. Reversal avoids a numerator copy.
The development test executable's text grew from 46,490,335 to
46,598,863 bytes. These probes establish neither a general speedup
nor a bound on peak memory or shipped binary size.

### Polynomial identity certificates (26 December 2026)

Keep the [checked queries](../MIGRATIONS.md#polynomial-identity-certificates-2026-12-26).
A refused grid could abort the parent or give the same Boolean
as a failed divisibility proof. The [audit](rustdoc-audit.md#polynomial-identity-certificates-26-december-2026)
records the regressions and remaining limits.

The release comparison with `fbe2d9b2f` uses F = y − x⁶ on [−1,1]
and the image (x, y + F). Times are median microseconds per five
warm calls including drop over 30 alternating process pairs on CPU
13 during other builds. Requests and cumulative bytes are for the
third warm call under either policy.

| Query | STRICT | APPROXIMATE_512 | Requests | Bytes requested |
| --- | ---: | ---: | ---: | ---: |
| F on source | 5.62 → 4.59 | 5.02 → 4.08 | 8 → 6 | 912 → 624 |
| Same parameterization | 109.70 → 117.27 | 109.88 → 117.35 | 200 → 196 | 14,088 → 13,728 |
| F on image | 2661.44 → 2686.24 | 2653.13 → 2670.04 | 407 → 405 | 56,088 → 55,800 |
| F + 1 on image | 2655.10 → 2678.00 | 2666.45 → 2674.82 | 413 → 411 | 56,304 → 56,016 |

All eight Boolean projections and certainty receipts matched. Avoiding
the unused quotient removed one rational addition assignment and one
zero construction per case, with a second zero saved for the two-axis
comparison. Temporary rational counts fell by the corresponding zero
counts. All other recorded paths matched. The development probe lost
28,892 text bytes. These measurements cover the identity changes
before the separate selected-query and column checks. They establish
no general speed, peak-memory or shipped-size bound. Revisit the cost
of checked coordinate copies in the two-axis comparison at release.

### Guarded rational charts (26 December 2026)

Keep the checked chart queries, Jacobian rows and guarded affine
proof. On the symmetric sextic fixture the parent could neither
prove the orientation nor apply the reflection twice. See the
[audit](rustdoc-audit.md#guarded-rational-charts-26-december-2026)
and [migration](../MIGRATIONS.md#guarded-rational-charts-2026-12-26).

The release comparison with `bbec264ce` uses the one-sided box
`[0,1] × [−1,2]` for orientation so both builds complete. The two
views and the puncture census use the full graph of y = x⁶ on
[−1,1]. All eight output, certainty and dispatch records matched.
Times are median microseconds for five warm calls including drop,
over 30 alternating process pairs pinned to CPU 13 during other
builds. The repeat gave the same directions. Requests and cumulative
bytes are for the third warm call per policy.

| Query | STRICT | APPROXIMATE_512 | Requests | Bytes requested |
| --- | ---: | ---: | ---: | ---: |
| Orientation | 1080.16 → 1086.84 | 1044.78 → 1035.33 | 473 → 432 | 42,640 → 39,328 |
| Affine view | 24.29 → 23.93 | 23.89 → 23.37 | 28 → 25 | 3,768 → 2,664 |
| Similarity view | 26.69 → 26.31 | 24.19 → 23.28 | 28 → 25 | 3,768 → 2,664 |
| Two punctures | 3758.26 → 3873.98 | 3641.22 → 3748.59 | 4,966 → 4,966 | 256,624 → 256,624 |

Revisit the extra time for checked puncture lists and reuse of
affine proofs in chained box queries at the next release. The
development probe gained 9,884 text bytes including tests. The
comparison excludes later test-only edits and establishes no
shipped-size, peak-memory or general performance bound.

### Polynomial sections and vertical events (26 December 2026)

Keep the residual event selector and checked graph and polynomial
rows. The parent rejected a valid diagonal endpoint at a whole
column. It also aborted or lost the storage diagnosis on refused
proof rows. The [audit](rustdoc-audit.md#polynomial-sections-and-vertical-events-26-december-2026)
records the reproductions and the [caller changes](../MIGRATIONS.md#polynomial-sections-and-vertical-events-2026-12-26)
describe the checked arithmetic.

All eight completed release outputs and dispatch traces matched
`7214c309e`. Times below are median microseconds for **five** warm
calls including drop over 30 alternating process pairs on CPU 13
after the heavy builds. Allocation counts and cumulative requested
bytes are per call and agreed across policies.

| Input on y = x⁶ | STRICT | APPROXIMATE_512 | Requests | Bytes requested |
| --- | ---: | ---: | ---: | ---: |
| Import one slab | 229.07 → 233.28 | 226.08 → 231.58 | 299 → 299 | 20,362 → 20,338 |
| Roots of x⁴(x² − 1) | 340.94 → 322.80 | 325.70 → 319.12 | 208 → 204 | 13,312 → 12,440 |
| Apply two affine images | 155.72 → 159.67 | 153.02 → 158.51 | 167 → 166 | 13,088 → 12,656 |
| Prove the image constant | 130.12 → 153.60 | 127.80 → 139.23 | 207 → 207 | 16,968 → 16,968 |

An earlier run during compilation was slower overall with the same
direction of change in every pair. Revisit derivative scratch storage
and quotient construction at the next release. The development
test executable gained 212,368 text bytes including new regressions.
These measurements establish no shipped-size or peak-memory bound.

### Component division and interpolation (26 December 2026)

Keep the checked component, cofactor and interpolation rows. Refusal
stops the proof before it can publish partial coefficients or try a
different factor. Callers with exhaustive matches need to handle
[four new status cases](../MIGRATIONS.md#component-division-and-interpolation-2026-12-26).

The [audit](rustdoc-audit.md#component-division-and-interpolation-26-december-2026)
compares ten completed release fixtures with `002f12cb2`. Every
report and dispatch trace matched. Each call made 4 to 13 fewer
allocation requests. Peak and retained heap stayed level or fell.
The largest peak reduction came from the topology GCD, from 2,592
to 2,112 bytes. The development probe's text shrank by 23,764 bytes.

Median time for three calls fell from 13.31 to 10.88 µs for that
GCD. The lift rose from 33.20 to 34.81 µs and the three tensor
fixtures rose by 2.43 to 6.75 µs. Retain the explicit failure
diagnosis and revisit tensor scratch reuse at the next release.
These small cases establish neither a general speedup nor a bound
on scalar storage.

### Integer polynomial determinants (26 December 2026)

Reserve the coefficient rows of each integer polynomial product and
exact division. Move the spent pivot and consume the cross difference
as the dividend. Preserve the symbolic resultant on success and stop
on a refused reservation. This adds a public status for callers to
handle in [exhaustive matches](../MIGRATIONS.md#integer-polynomial-determinants-2026-12-26).

The [audit record](rustdoc-audit.md#integer-polynomial-determinants-26-december-2026)
compares the same release probe with `32d5acd56`. All six completed
reports and dispatch traces matched, including the square of the
selected cube root of two under both policies. The first four probes
use the policy-independent bivariate entry point. Times are medians
in microseconds for **three** warm operations including result drop,
over 30 alternating process pairs pinned to CPU 13. Allocation
figures are for one call, with the first of three measured calls
shown for the dense system. They cover only the calling thread.

| Projection | Requests before → after | Requested bytes | Peak additional live bytes | µs per three calls |
| --- | ---: | ---: | ---: | ---: |
| Equal quadratics | 90 → 77 | 8,600 → 7,368 | 3,696 → 3,112 | 61.20 → 54.24 |
| Quadratic and linear | 147 → 120 | 9,072 → 7,712 | 4,640 → 4,336 | 52.44 → 38.73 |
| Dense quintics | 27,368 → 26,289 | 462,560 → 416,096 | 52,912 → 48,896 | 8,699.31 → 6,168.77 |
| Identical equations | 24 → 23 | 6,096 → 6,048 | 3,600 → 3,600 | 80.51 → 78.66 |
| Polynomial image, strict | 134 → 119 | 5,760 → 5,248 | 2,944 → 2,744 | 52.21 → 46.31 |
| Polynomial image, approximate 512 | 134 → 119 | 5,760 → 5,248 | 2,944 → 2,744 | 46.38 → 41.47 |

The development probe's linked text, data and BSS totaled 3,695,697
bytes, down from 3,707,977. Concurrent local checks can affect the
timings. Recheck large sparse degree gaps and individual integer
magnitudes before extending the cost claim beyond these fixtures.
The measurements exclude allocator overhead, shipped binaries and
the rest of a modeling chain.

### Selected inverse storage (26 December 2026)

Retain the separate storage error during inverse reconstruction,
integer replay, caching and multiplication. Carry the two Bézout
coefficient rows through prime-field elimination. Consuming each
quotient term directly removes a row allocation per division. Share
the checked integer convolution with bivariate subresultants and
consume the residual during the exact divisibility check.

The [six release comparisons](rustdoc-audit.md#selected-inverse-storage-26-december-2026)
matched outputs and dispatch traces at the measured boundary. For
the local inverse of x − 1 at x¹¹ = 2 the calling thread requested
20,187 bytes in 390 allocations, down from 22,539 in 429. Peak
additional live memory fell from 5,624 to 4,960 bytes. Recursive
division under each policy fell from 39,264 bytes in 619 requests
to 36,624 in 576. Its peak stayed at 6,952 bytes. These counts
exclude allocator overhead. Linked text, data and BSS for the
development probe fell from 4,519,050 to 4,514,970 bytes.

Revisit the choice of two full degree-sized rows for large sparse
moduli when the degree gap is wide or the first image is a nonunit.
Measure magnitudes and shared storage separately before extending
any memory guarantee beyond the checked rows.

### Modular coprimality and selected fiber rows (25 December 2026)

Keep fallible coefficient storage and the explicit public failure.
Borrow the input rows and reuse the same two evaluation buffers at
every interpolation point. In the integer recurrence, consume each
pseudo-remainder coefficient as exact division scratch. Avoid
arbitrary-precision remainders for word-sized magnitudes and skip
exponentiation when the denominator residue is one.

The [audit](rustdoc-audit.md#modular-coprimality-and-selected-fiber-rows-25-december-2026)
compares completed release calls at both policies. On the common
root of x¹⁰ − 1 and x⁷ − 1, allocation requests fell from 860 to
472 and requested bytes from 35,488 to 18,944. For the two disjoint
seventh-degree fibers those figures fell from 170 to 54 and from
12,104 to 4,448 bytes. Peak additional live bytes fell by 1,352
and 1,824 respectively. These are calling-thread measurements
without allocator overhead. The development probe decreased from
3,793,989 to 3,777,597 bytes across text, data and BSS. The longer
modular and square-free probe grew from 3,154,761 to 3,154,769.

Recheck the modular filter on long sequences of inconclusive
samples and separately measure large integer magnitudes before
extending the storage guarantee.

### Selected fiber images and quotient proofs (25 December 2026)

Keep the strict proof of divisibility for a sign at an admitted
fiber root. It uses the same long division as the quotient API.
On `(t² − u⁶)/(t + u³)` the caller needs only a zero remainder.
Skipping quotient assembly took 7 allocations and 936 requested
bytes versus 10 and 1,416 for the full quotient. Peak additional
live bytes fell by 480. The full quotient retained its original
counts. Both paths require an exact nonzero divisor for success.

In three calling-thread samples per policy, the common-root count
requested 744 fewer bytes and the saturated projection requested
528 fewer bytes. Their peak additional live bytes fell by 192 and
zero respectively. The development probe grew from 4,240,521 to
4,252,813 bytes across text, data and BSS. These samples describe
specific operations and exclude other threads and allocator overhead.

The [audit](rustdoc-audit.md#selected-fiber-images-and-quotient-proofs-25-december-2026)
records the comparisons and dispatch change. Recheck long divisions
with many nonzero quotient rows and the cost of failed proofs before
extending the shortcut.

### Selected fiber relations and minors (25 December 2026)

Keep checked fiber tables and the distinct storage outcome. The
[regressions](rustdoc-audit.md#selected-fiber-relations-and-minors-25-december-2026)
cover determinant fallback, coefficient order and exact retry.
The first checked implementation added 23 allocations and 1,704
requested bytes to each quintic norm. Borrowing coefficients during
addition reduced that traffic. At order zero use the complete
Sylvester matrix directly. For positive orders build the common
minor columns once.

Each time in µs is the median elapsed time for three completed calls
including destruction over 30 alternating release pairs on CPU 13.
Compare `88b489130` to the retained implementation. The last two
operations have no policy argument. Each was repeated in both loops.
Heap changes are per call through return on the constructing thread.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local quintic image | 292.5 → 283.5 | 284.9 → 276.7 | -62 | -2,424 | -144 |
| Global degree-15 image | 325.5 → 316.5 | 321.4 → 312.7 | -62 | -2,424 | -144 |
| Degree-13 image relation | 102.3 → 98.6 | 100.3 → 98.5 | -13 | -1,296 | -480 |
| Foreign double component | 1,087.1 → 1,055.1 | 1,091.6 → 1,058.2 | -73 | -11,352 | -144 |
| Rational image relation | 67.9 → 66.2 | 67.6 → 66.0 | -5 | -1,272 | -384 |
| Diagonal deflation | 54.8 → 54.3 | 54.9 → 54.2 | 0 | 0 | 0 |
| Order-zero subresultant | 90.6 → 79.9 | 95.4 → 80.6 | -49 | -5,256 | -4,224 |
| First-axis projection | 42.9 → 42.3 | 43.1 → 46.7 | 0 | 0 | 0 |

Of the 16 elapsed medians, 1 rose. All reports and dispatch traces
matched the parent within each profile. The development probe lost
19,512 bytes of text, 64 of data and 896 of BSS. Shipped sizes were
unmeasured. These small shared-host samples establish no general
speed change. Recheck larger positive orders and denominator clearing
before changing the matrix representation further.

### Hypersolve analysis and norm storage (25 December 2026)

Keep recoverable analysis tables and quotient matrices. Reuse
the integer determinant input and borrow jointly scaled rows.
The [regressions](rustdoc-audit.md#hypersolve-analysis-and-norm-storage-25-december-2026)
check both allocation refusal and exact retry. Report and dispatch
trace text matched `db7bc010b` within each profile for all 18 inputs.

Times in µs compare medians of 24 alternating release pairs on
CPU 13. Each measurement includes three calls and destruction of
their results. Heap columns give candidate minus parent per call
on the constructing thread through return. Retained bytes did
not change. Each policy had three heap samples.

Hyperpath times use thread CPU time. Some schedules return
unresolved contacts.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Single support crossing | 593.7 → 593.7 | 578.8 → 568.5 | -32 | -1,936 | 0 |
| Shuffled horizontal cuts | 1,518.5 → 1,509.9 | 1,515.5 → 1,494.6 | -64 | -3,872 | 0 |
| Cubic inverse visits | 2,118.1 → 2,143.6 | 2,030.3 → 2,050.8 | 0 | 0 | 0 |
| Reversed cubic clip | 2,028.9 → 2,049.1 | 2,023.4 → 2,053.1 | 0 | 0 | 0 |
| Two directed cubic clips | 3,942.3 → 3,973.4 | 3,877.7 → 3,929.9 | 0 | 0 | 0 |
| Retracing conic | 736.4 → 731.2 | 728.8 → 726.8 | 0 | 0 | 0 |
| Reversed conic clip | 730.9 → 727.5 | 728.4 → 727.1 | 0 | 0 | 0 |
| Conic with shared line endpoint | 1,295.6 → 1,296.9 | 1,293.9 → 1,290.7 | 0 | 0 | 0 |
| Cubic through mixed scheduler | 2,315.4 → 2,339.4 | 2,318.1 → 2,336.3 | 0 | 0 | 0 |
| Conic through mixed scheduler | 1,073.2 → 1,067.0 | 1,073.6 → 1,065.9 | 0 | 0 | 0 |

Hypersolve times use elapsed time. Both loops use the same
policy-independent calls for tensor elimination, fiber projection
and allocating analysis. Only the polynomial image, rational
image and sign controls select a policy or mode.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Square of ∛2 | 45.2 → 42.8 | 38.3 → 35.7 | -16 | -968 | -840 |
| x²/(1+x) at ∛2 | 158.0 → 149.0 | 146.7 → 140.5 | -19 | -960 | −864 to −736 |
| Integral tensor | 31.4 → 22.7 | 30.4 → 21.2 | -21 | -1,752 | -1,784 |
| Radical tensor | 32.0 → 30.4 | 30.1 → 28.9 | -1 | -896 | -800 |
| Integral fiber | 28.1 → 23.0 | 28.2 → 22.5 | -21 | -1,728 | -1,752 |
| Radical fiber | 24.9 → 24.1 | 24.7 → 23.9 | -1 | -904 | -808 |
| Allocating analysis | 17.8 → 17.7 | 17.2 → 16.8 | 0 | 0 | 0 |
| Two-root sign | 217.9 → 219.8 | 206.9 → 208.3 | 0 | 0 | 0 |

Of the 20 Hyperpath CPU medians, 10 rose. Of the 16 Hypersolve
elapsed medians, 2 rose. The archive includes individual samples
and separate Hyperpath wall times. These small shared-host runs
establish no general speed change. The Hyperpath development
probe gained 184 bytes of text and 208 of data and lost 400 of
BSS. The solver probe lost 16,900 bytes of text and gained 208
of data and 320 of BSS. Shipped sizes were unmeasured.

Recheck the slower inputs on a quiet host. Follow allocations
inside polynomial products and determinant pivots before extending
the storage guarantee to these operations.

### Hyperpath algebraic sequence storage (25 December 2026)

Keep typed reservation failures for cubic and conic visit reports.
Group integer indices by source and find stored pair orders by
binary search. Reserve the full inverse batch before cloning roots.
The [refusal tests](rustdoc-audit.md#hyperpath-algebraic-sequence-storage-25-december-2026)
exercise both contact and schedule storage. Report and dispatch trace
text matched `8d59bf973` within each profile across both policies.
Some schedules retain unresolved contacts.

Each time is the median thread CPU time in µs for three arrangements,
including result destruction, across 24 alternating release pairs
on CPU 13. The allocation columns give changes per arrangement
on the constructing thread through return. All three heap samples
for each policy gave the same deltas.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Single support crossing | 599 → 593 | 580 → 578 | -9 | -4,216 | -48 |
| Shuffled horizontal cuts | 1,541 → 1,518 | 1,516 → 1,516 | -23 | -15,128 | -2,144 |
| Cubic inverse visits | 2,125 → 2,123 | 2,043 → 2,035 | -13 | -10,544 | -720 |
| Reversed cubic clip | 2,045 → 2,040 | 2,059 → 2,026 | -13 | -10,544 | -720 |
| Two directed cubic clips | 3,961 → 3,948 | 3,905 → 3,897 | -23 | -21,720 | -1,752 |
| Retracing conic | 743 → 738 | 736 → 730 | -11 | -7,624 | -1,032 |
| Reversed conic clip | 738 → 732 | 737 → 731 | -11 | -7,624 | -1,032 |
| Conic with shared line endpoint | 1,302 → 1,303 | 1,301 → 1,295 | -3 | -4,064 | 0 |
| Cubic through mixed scheduler | 2,336 → 2,327 | 2,341 → 2,325 | -13 | -10,544 | -720 |
| Conic through mixed scheduler | 1,077 → 1,075 | 1,075 → 1,078 | -11 | -7,624 | -1,032 |

Two of twenty thread CPU medians rose. The quick atlas used a
single measurement for eight parent and six candidate points.
All 16 points completed on both revisions. The archive preserves
the timing distributions and the per-point sampling modes.

The development probe gained 43,372 bytes of text, 64 bytes of
data and 1,632 bytes of BSS. Shipped sizes were unmeasured.
Keep the explicit failures and lower allocation traffic. Revisit
elapsed time and retained capacity on larger, sparse source groups
and on inputs with many undecided envelopes.

### Hyperpath mixed family storage (25 December 2026)

Keep checked reservations for mixed line/Bézier visits, fragment
lists, solver tables and source copies. Reuse ordered rows and
scan borrowed controls. The [refusal tests](rustdoc-audit.md#hyperpath-mixed-family-storage-25-december-2026)
check the failure path independently. All ten completed controls
matched `e748b024e` in report and dispatch trace text under both
policies within each profile. Some reports retain unresolved
events and algebraic candidates.

Each time is the median thread CPU time in µs for 20 arrangements,
including result destruction, across 24 alternating release pairs
on CPU 13. The allocation columns give changes per arrangement
on the constructing thread through return. All three heap samples
for each policy gave the same deltas.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Quadratic crossing | 745 → 740 | 744 → 739 | -8 | -5,328 | -3,328 |
| Cubic crossing | 1,082 → 1,078 | 1,079 → 1,076 | -8 | -5,536 | -3,520 |
| Weight-two conic crossing | 922 → 930 | 927 → 935 | -8 | -5,344 | -3,312 |
| Linear quadratic overlap | 1,181 → 1,153 | 1,177 → 1,160 | -8 | -5,600 | -3,888 |
| Two quadratic contacts | 3,457 → 3,428 | 3,432 → 3,402 | -8 | -3,664 | -1,664 |
| Three disjoint pairs | 594 → 589 | 595 → 587 | -12 | -7,136 | -4,672 |
| Three families on one line | 5,957 → 5,946 | 5,922 → 5,909 | -26 | -18,608 | -10,160 |
| Cubic support root | 3,782 → 3,785 | 3,796 → 3,757 | -6 | -8,024 | -5,984 |
| Cubic inverse visits | 13,864 → 13,761 | 13,787 → 13,690 | -6 | -9,264 | -6,144 |
| Retracing conic beyond peak | 2,220 → 2,239 | 2,220 → 2,238 | -6 | -8,792 | -5,672 |

Five of twenty CPU medians rose, including both weight-two conic
crossings. Retain the checks for recoverable failure. The archive
includes elapsed samples and separate quick atlas sweeps.

The development probe gained 14,292 bytes of text, 40 bytes of data
and 2,040 bytes of BSS. Shipped sizes were unmeasured. Recheck
timing on an idle host and revisit algebraic evidence allocation
before claiming an end-to-end resource bound.

### Hyperpath line arrangement storage (25 December 2026)

Keep checked growth for line visits, pair events and graph entries.
Reserve the known fragment and twin counts and scan endpoint coordinates
by reference. [Refusal tests](rustdoc-audit.md#hyperpath-line-arrangement-storage-25-december-2026)
exercise recovery. All completed reports and dispatch traces matched
`a284b5f92` in debug and release, including the primitive cache state
that changed when an intermediate version moved overlap endpoints.

Each time is the median thread CPU time in µs for 20 arrangements,
including result destruction, across 24 alternating release pairs
on CPU 13. The allocation columns give changes per arrangement
on the constructing thread through return. All three heap samples
for each policy gave the same deltas.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| One diagonal | 147 → 150 | 150 → 149 | -2 | -2,872 | -2,808 |
| Crossing diagonals | 908 → 913 | 909 → 914 | -2 | -240 | -48 |
| Square with both diagonals | 2,958 → 2,986 | 2,956 → 2,983 | -4 | -4,240 | -48 |
| Three overlapping lines | 1,264 → 1,290 | 1,266 → 1,280 | -3 | -6,984 | -2,856 |
| Four lines through the origin | 1,968 → 1,990 | 1,985 → 2,008 | -3 | -4,032 | 0 |
| Three by three grid | 2,697 → 2,734 | 2,712 → 2,746 | -5 | -15,312 | -3,696 |
| Overlaps with a circle | 2,540 → 2,509 | 2,508 → 2,485 | -2 | -18,552 | -7,832 |

Eleven of the fourteen CPU medians rose, including the strict overlap
case by about 2%. Keep the extra checks for recoverable failure. The
archive also includes the elapsed samples and quick atlas sweeps.

The development probe lost 5,028 bytes of text and gained 136 bytes
of data and 792 bytes of BSS. Shipped sizes were unmeasured. Recheck
timing on an idle host and follow allocations inside stable sorting,
scalar predicates and individual family schedules.

### Hyperpath subdivision storage (25 December 2026)

Keep checked reservations for splits, curved graphs and mixed
separation evidence. Stream control data into the scalar facts
scan and reuse retained family inputs. The [refusal tests](rustdoc-audit.md#hyperpath-subdivision-storage-25-december-2026)
check failures and retries. Completed controls matched `7819a210b`
in report and dispatch trace text within debug and release.

Each time is the median thread CPU time in µs for 20 arrangements,
including result destruction, across 24 alternating release pairs
on CPU 13. The allocation columns give changes per arrangement
on the constructing thread through return. All three heap samples
for each policy gave the same deltas.

| Input | STRICT | APPROXIMATE_512 | Calls | Requested bytes | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Two quadratic caps | 12,079 → 11,991 | 12,745 → 12,547 | -5 | -368 | -112 |
| Closed cubic in two parts | 32,397 → 31,635 | 33,239 → 32,129 | -5 | -1,512 | -1,320 |
| Two unit-weight conics | 15,726 → 15,818 | 16,536 → 16,316 | -5 | -464 | -112 |
| Closed cubic in 16 parts | 320,425 → 313,923 | 320,393 → 312,873 | -15 | -9,096 | -328 |
| Full circle | 820 → 776 | 820 → 777 | -5 | -2,824 | -2,728 |
| Circle with diameter cut | 4,097 → 3,997 | 4,104 → 3,981 | -14 | -2,472 | -1,864 |
| Disjoint quadratic and cubic | 4,530 → 4,489 | 4,571 → 4,427 | -6 | -1,296 | 0 |

Concurrent builds produced large elapsed-time swings. In the
separate wall-clock run the strict quadratic median rose from
13,382 to 19,657 µs. The archive retains both timing series.
No speedup claim. The development probe gained 6,608 bytes of
text and 1,648 of BSS and shed 64 of data. Shipped sizes were
unmeasured. Recheck timing on an idle host and review remaining
line and family-specific allocations before broader resource claims.

### Hyperpath cubic rays (25 December 2026)

Keep the selected-root comparison for a cubic ray whose initial
isolator cannot decide clipping, boundary membership or multiplicity.
The [regressions](rustdoc-audit.md#hyperpath-cubic-rays-25-december-2026)
include a hole that was previously uncertain. Each median is in µs
for 20 complete arrangements after warmup. The first four rows use
24 alternating release pairs on CPU 13 against `d72909b78`. Only
the new implementation decided the final case, measured 24 times.

| Input | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: |
| Cubic and chord | 4,240 → 4,242 | 4,143 → 4,149 |
| Lens alone | 7,592 → 7,442 | 7,602 → 7,461 |
| Lens at x = 2 | 17,075 → 16,927 | 17,062 → 16,889 |
| Exterior lens at x = 2.38111 | 16,463 → 16,297 | 16,433 → 16,263 |
| Nested lens at x = 2.38110 | 17,869 | 17,849 |

Control reports and dispatch traces matched byte for byte as debug
text within each profile. Release allocation counts, bytes requested,
net and peak live changes matched through return on the constructing
thread. The new case requested 274,378 bytes across 4,149 allocations
and peaked at 45,563 bytes on that measure. The outer loop alone
had a slightly higher median under both policies. The development
probe gained 118,480 bytes of text, 1,328 of data and 3,072 of BSS.
Shipped sizes were unmeasured. Revisit the cost of repeated selected
comparisons when profiling large nested walks.

### Hyperpath selected domains (25 December 2026)

Keep selected-root clipping and affine projection of a certified
coordinate. The [regressions](rustdoc-audit.md#hyperpath-selected-domains-25-december-2026)
distinguish the crossing from two neighboring misses and retain
irrational endpoint hits in both directions. Medians below are in
µs for 20 complete schedules after warmup. The first four rows
compare 24 alternating release pairs on CPU 13 against `24f0b53c3`.
The final three show 24 samples of newly retained visits. The older
schedules omitted those visits and cannot serve as timing controls.

| Input | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: |
| Cubic crossing | 3,839 → 3,831 | 3,687 → 3,674 |
| Nearby crossings | 8,586 → 8,593 | 8,601 → 8,578 |
| Cubic axial inverses | 13,292 → 13,225 | 13,096 → 13,073 |
| Conic axial inverses | 6,055 → 6,004 | 6,020 → 5,964 |
| Narrow horizontal cut | 6,328 | 6,294 |
| Horizontal segment of length √5 | 4,079 | 4,053 |
| Endpoint at 3√2/2 | 13,793 | 13,720 |

The controls matched in report and dispatch trace text within each
profile. Release allocation counts, bytes requested and net and peak
live bytes matched on the constructing thread through return. The
three new cases peaked at 34,531, 25,816 and 42,664 bytes respectively
on that measure. The strict nearby median rose by 7 µs. No speedup
claim. The development probe gained 12,432 bytes of text and 200 of
data and shed 344 of BSS. Shipped sizes were unmeasured. Revisit
repeated comparison work across domains when profiling tight clips.

### Hyperpath line contacts (25 December 2026)

Keep the typed refusals and size each visit row from the isolated
root count. See the [contact regressions](rustdoc-audit.md#hyperpath-line-contacts-25-december-2026).
On `ce0ad99a0` and the change, the same release probe produced
byte-identical debug text for the reports and dispatch traces under
both policies. Each median covers 24 alternating pairs on CPU 13.
One sample builds and drops 20 schedules after a warmup.

| Input | STRICT µs before → after | APPROXIMATE_512 µs before → after | Bytes saved per schedule |
| --- | ---: | ---: | ---: |
| Cubic crossing | 4,229 → 4,218 | 4,096 → 4,043 | 2,472 |
| Two nearby crossings | 9,462 → 9,433 | 9,487 → 9,414 | 4,944 |
| Cubic axial inverses | 14,486 → 14,534 | 14,348 → 14,379 | 320 |
| Conic axial inverses | 6,638 → 6,658 | 6,576 → 6,601 | 960 |

The same reduction applied to requested, net live and peak live
bytes on the constructing thread through return. Allocation counts
matched. Axial medians rose by less than 0.4% with overlapping
ranges. No speedup claim. The development probe grew by 6,948 bytes
of text, 152 of data and 1,096 of BSS. Shipped sizes were unmeasured.
Revisit axial costs and unguarded schedule buffers at phase close.

### Rational map retry (23 December 2026)

Keep the checked point and rational map rows. A failed reduction on
`6d4204206` could disable a valid map for later selections. A refused
derivative or point equation could abort the process. See the
[cache and retry regressions](rustdoc-audit.md#rational-map-retry-23-december-2026).

On the positive sixth root of two, the same instrumented release
test measured 12 paths under STRICT and APPROXIMATE_512. Reports,
policies and dispatch trace text matched byte for byte. The table
shows medians for 50 completed calls in µs from 32 alternating pairs
on CPU 13. The last column shows the reduction in allocation calls
and requested bytes per construction.

| Map | STRICT before → after | APPROXIMATE_512 before → after | Calls and bytes saved |
| --- | ---: | ---: | ---: |
| Cancel x⁴+1 from (1+x²)(1+x⁴)/(1+x⁴) | 12,327 → 12,309 | 12,118 → 12,132 | 2 and 80 |
| Same, prepared and warm | 7,364 → 7,330 | 7,391 → 7,353 | 0 and 0 |
| Reduce x¹²−3 modulo x⁶−2 | 444 → 460 | 445 → 465 | 3 and 136 |
| (1+x⁵)/(1+x⁴) | 8,193 → 8,315 | 8,158 → 8,273 | 4 and 216 |

Revisit the slower source reduction and degree-five quotient when
profiling determinant and map scratch. In the same run, the eight
controls included both faster and slower medians. The warm square
over one took 5,874 → 5,843 µs under STRICT. No measured maximum
net live or peak live byte count increased. The probe counts heap
requests on the constructing thread until the result is available,
excluding allocator overhead, stack, prior retained inputs and
concurrent work. Cold threads may duplicate preparation. No bound
on global work or memory follows. The instrumented development
binary grew from 7,107,880 to 7,114,936 bytes. Shipped artifact
sizes were outside this comparison.

### Selected image storage (23 December 2026)

Hypersolve now stops image construction when a checked proof or map
row cannot be reserved. Hyperpath preserves work and storage blockers
when a cubic ray needs an image. See the
[regressions and limits](rustdoc-audit.md#selected-image-storage-23-december-2026).
Keep the failure distinctions. Revisit the small constant case when
reviewing polynomial copies and scalar allocation.

Compared the production solver changes with `efd71ea54` using the
same instrumented release test on both revisions. For the positive
sixth root of two, square, direct and cached square over one, shared
product, 3 − x, 1 + x⁶, (1 − x)² and x²/(1 + x) gave matching report,
policy and dispatch trace text under both policies. The development
test executable changed from 7,042,144 to 7,035,824 bytes. The
probe covers neither shipped binaries nor the Hyperpath caller.

In 32 alternating pairs on CPU 13, median time for 50 constant
images rose from 46.62 to 51.37 µs under STRICT and from 36.81 to
42.13 µs under APPROXIMATE_512. An earlier 16 pairs showed the
same direction. A separate trial with two pushes did not recover
the cost. The strict affine case moved from 228.81 to 229.03 µs.
The other medians were lower, including strict squares from 5.10
to 5.08 ms per 50. These small differences give no general speed
guarantee.

The thread-local allocation probe measured calls, requested bytes,
net live bytes at return and peak live bytes during construction.
Square, shared product and (1 − x)² saved one 136-byte allocation
each. The decreasing affine map saved one 40-byte request and 64
peak bytes. No observed maximum retained or peak total increased.
These warm measurements exclude allocator overhead, stacks, other
threads and the lifetime of cached inputs. They give no global
memory bound.

### Selected root isolation storage (23 December 2026)

Keep the [classified root proofs and projection checks](rustdoc-audit.md#selected-root-isolation-storage-23-december-2026).
In instrumented x86-64 Linux release tests, five complete queries
under STRICT and APPROXIMATE_512 matched `bdfeabf94` byte for byte
in their output, policy and dispatch records. The queries included
projection of (t² − 1)³, elimination of x from t² − x with 2x² = 1,
quadratic guides with both certificates, reversed range filtering
and uniqueness for √2 x⁶ − 1. The last query needs Bernstein
variation because the derivative vanishes at the lower bound.

The table shows allocation calls, cumulative requested bytes and
peak live bytes above entry for each warmed query, including its
output. Range rows vary with cache state. Retained byte counts
matched for corresponding observations.

| Query | Calls before → after | Requested bytes | Peak bytes |
| --- | --- | --- | --- |
| Repeated factors | 203 → 200 | 8,632 → 8,200 | 3,456 → 3,112 |
| Selected source | 76 → 73 | 4,544 → 4,208 | 1,672 → 1,424 |
| Guides | 121 → 111 | 6,640 → 6,232 | 4,408 → 4,064 |
| Range | 214/217 → 213/216 | 10,384/10,912 → 10,288/10,816 | 2,480/2,720 unchanged |
| Uniqueness | 101 → 99 | 6,192 → 5,904 | 2,072 unchanged |

Nine alternating pairs on CPU 13 showed a slower median for the
range query. For 50 completions, STRICT rose from 1.897 to 1.924 ms
and APPROXIMATE_512 from 1.881 to 1.930 ms. After the release
builds finished, another 60 alternating pairs gave 1.849 → 1.902 ms
and 1.817 → 1.905 ms respectively. The other four medians fell
under both policies. Treat these as observations for the stated
fixtures. The reversed range costs roughly 1–2 µs more per query.
Keep the work checks to prevent a denied envelope from authorizing
general isolation. Profile that cost again with longer root lists
at release review.

The instrumented development executable measured 56,005,432 →
55,950,136 bytes. The candidate preceded the new Hypercurve
unit tests. Both binaries included the probe and the parent also
contained a filtered reproduction test. This comparison establishes neither
shipped size nor an application speedup. Scalar payloads, shared
proof owners and integer arithmetic still allocate independently.

### Tensor quotient storage (23 December 2026)

Keep the [classified remainder and selected proofs](rustdoc-audit.md#tensor-quotient-storage-23-december-2026).
On x86-64 Linux, the 13 direct cases and two chains matched
`60bc8c6c6` byte for byte in all 30 certified output and dispatch
records under STRICT and APPROXIMATE_512. The chains recovered
√2 through its positive sixth root and projected the tagged
diagonal. They also checked the defining equations.

Use a checked copy for a symbolic row and borrow an unchanged
rational row. Reuse the integer remainder and tensor fiber storage.
Across three repetitions per policy no measured request count,
requested bytes, peak or retained heap increased. Retained bytes
matched. The table excludes prebuilt operands and allocator overhead.
Counts include reallocations.

| Probe | Requests before → after | Requested bytes before → after | Peak live bytes before → after |
| --- | ---: | ---: | ---: |
| Degree ten modulo x² − 2 | 97 → 92 | 2,984 → 2,600 | 1,680 → 1,496 |
| Middle axis of 3 × 5 × 2 | 304 → 280 | 10,032 → 7,608 | 2,816 → 2,616 |
| Unchanged independent copy | 3 → 3 | 296 → 296 | 296 → 152 |
| Two point witnesses | 6 → 4 | 536 → 328 | 488 → 328 |
| One selected root | 117 → 114 | 5,104 → 4,808 | 3,184 → 2,896 |
| Scalar sign | 1 → 0 | 48 → 0 | 48 → 0 |

Across 50 alternating pinned pairs of 100 calls, the mean of
the two policy medians fell by 15.6 percent on the middle axis
and 37.6 percent on scalar signs. The independent unchanged copy
rose from 348 to 384 ns and the zero grid rose by 1.6 percent.
Revisit the unchanged-copy cost if common in a consumer. Both
development probes grew in GNU size totals, by 8,180 and
12,280 bytes. Concurrent builds and finite cases limit inference.
There is no shipped size or general speed claim.

**[Stack exception](../admission.md#bounded-memory-growth-exceptions).**
The unbudgeted standalone probes now link the solver work frames
so an active cancellation can stop a query before publication.
The parent returned a positive scalar inside a cancelled scope
until the outer scope discarded it. The new query declines there
and the same input succeeds on retry. ELF thread-local storage
grew by 40 bytes including alignment. The empty policy wrapper
grew from 6,632 to 6,696 bytes. With the work frames already
linked, 180 isolated calls per revision on each of four sign
cases used 24 to 64 fewer bytes.

Use one fresh 2 MiB thread per call. The byte sentinel ends 512
bytes below the wrapper stack pointer. Measure from the thread
stack top through startup, query and return. No reading was
censored. Across six and 72 runs per policy plus 180 isolated
trials on the mixed and sign cases, the direct solver maximum
fell from 9,856 to 9,792 bytes. The wrapped maximum remained
9,920. Image recovery fell from 17,880 to 17,816 and tagged
projection from 10,688 to 10,656 in six runs per policy.

For each policy on this target, fix the program baseline at
`60bc8c6c6` for these new worker accounts. Incremental and
cumulative caps coincide. Charge the full alignment step to
each standalone worker that newly links the frames, including
the scalar change from 6,656 to 6,696 bytes. The separate
cancellation worker constructs the scalar, signs twice, cancels,
retries with a fresh token, signs again and drops the inputs.
The first of 64 runs used 7,176 → 7,112 bytes. Charge the full
increase in the other 63 without offsetting it against that drop.

| Worker | Absolute and relative caps | Charge | Remaining bytes |
| --- | --- | ---: | ---: |
| Newly linked work frames | 64 bytes and 1 percent of 6,632 | 64 | 0 |
| Cancellation lifecycle with frames already linked | 128 bytes and 2 percent of 6,920 | 128 | 0 |

Require at least 2,080,768 bytes free of 2 MiB for those workers
(16 KiB maximum use). The deeper two chains have a 32 KiB ceiling
and no growth allowance. No positive temporary or retained heap
growth is admitted. On 16 new threads the cancellation lifecycle
peaked at 752 → 704 requested live bytes, retaining at most 608
for runtime state. Second calls peaked at 144 → 96 and retained
zero additional bytes. First and warm calls each saved five
requests and 240 bytes. These are allocation requests, excluding
allocator metadata and process RSS. Preserve prior charges on
other workloads. Recheck for changes to work frames, concurrency,
target or policy dispatch.

### Tensor layout storage (23 December 2026)

Keep the [checked tensor operations](rustdoc-audit.md#tensor-layout-storage-23-december-2026).
Compared with `39798d60d` on x86-64 Linux. Thirteen direct probes
used a 3 × 4 × 5 grid, a smaller coefficient grid, a ragged
bivariate input and an independent variable. Two further probes
checked the tagged diagonal and √2 → 2^(1/12) → √2. Under STRICT
and APPROXIMATE_512 all 30 certified output and dispatch records
matched the parent byte for byte.

Block shifts and shared row-major strides removed repeated index
vectors. In three runs per policy the four changed allocation
profiles were as follows. Counts include allocation and
reallocation requests. Peak bytes exclude prebuilt operands,
allocator overhead and other process memory.

| Probe | Allocations before → after | Requested bytes before → after | Peak live bytes before → after |
| --- | ---: | ---: | ---: |
| Positive shift | 4 → 2 | 5,112 → 5,064 | 5,112 → 5,064 |
| Diagonal | 72 → 12 | 3,184 → 1,744 | 1,768 → 1,744 |
| Affine | 216 → 36 | 7,840 → 3,520 | 2,968 → 2,920 |
| Packing | 71 → 3 | 7,464 → 5,824 | 5,832 → 5,824 |

Packing retained 5,792 instead of 5,808 bytes because the shape
now reserves the final rank directly. All other retained byte
counts matched. The two deeper chains had equal requested and
peak bytes across three repetitions after a reference call.

The first implementation increased the stack watermark by up to
128 bytes. Keep the checked copy inline, pass the stride buffer
into grid setup and separate input ownership from elimination.
The last change removed a 32-byte increase in image recovery.
Use fresh 2 MiB threads with a byte sentinel to 512 bytes below
the wrapper stack pointer. Measurements include thread startup,
the query and return. All readings were uncensored.

The initial comparison (six runs per policy) flagged 120 extra
bytes on the bivariate lift. With 72 runs per policy that difference reversed, both in
the solver and under the policy wrapper. Across both samples the
bivariate peaks matched at 6,984 and 7,240 bytes respectively.
A separate 180 runs per revision on each isolated grid, lift and
independent-axis operation matched throughout. Across all direct
probes the largest observed peak fell from 8,200 to 8,184 bytes
in the solver and from 8,456 to 8,440 under the wrapper.
Image recovery and tagged projection matched at 17,880 and
10,688 bytes in six runs per policy.

In 50 alternating pinned pairs of 100 calls per case, the mean
of the two policy medians fell by 12.8 to 34.0 percent across
the four rows above. Other probes ranged from 4.1 percent lower
to 1.8 percent higher. Builds were running concurrently. Both
development probes shrank by 8,200 bytes in GNU size totals.
These measurements cover the stated inputs only. No shipped
size, general speed or unbounded resource claim follows.

### Independent axis projection (23 December 2026)

Keep the [classified projection and refusal propagation](rustdoc-audit.md#independent-axis-projection-23-december-2026).
Compared with `601465e73` on x86-64 Linux. Eight direct probes
cover a unit axis, scalar result, first, middle and final axes,
a wider tensor, and early and late dependence. Two downstream
probes check a tagged diagonal and √2 → 2^(1/12) → √2. All 20
certified results and dispatch snapshots matched under STRICT
and APPROXIMATE_512. The direct workload includes an owned input
copy on both sides, a checked projection and a materialized result.

The first version reused the old shape. It retained an extra eight
bytes after success and skipped a recorded zero construction.
A compact replacement restored both counts but used 80 more
stack bytes. Keep the scalar proof and output construction in
separate frames and initialize the compact coefficient row with
one exact zero. Retained heap matched in all 60 comparisons.

| Case | Fewer allocations | Fewer requested bytes | Fewer peak live bytes |
| --- | ---: | ---: | ---: |
| Unit | 129 | 7,224 | 112 |
| Scalar | 3 | 24 | 16 |
| First | 29 | 464 | 32 |
| Middle | 121 | 2,904 | 48 |
| Last | 105 | 1,680 | 32 |
| Wide | 561 | 13,464 | 48 |
| Early dependence | 6 | 144 | 24 |
| Late dependence | 30 | 720 | 24 |
| Image chain | 21 | 336 | 0 |
| Tagged diagonal | 11 | 264 | 0 |

The peak across fresh 2 MiB stacks fell from 6,752 to 6,640 bytes
under the curve policy wrapper. With only the solver it fell
from 6,480 to 6,432 bytes. Each workload used six runs for each
policy label. The solver alone uses strict signs in both runs.
All watermarks were uncensored. These are direct projection
measurements, excluding the deeper image and tag chains.

In 50 alternating pinned pairs of 100 calls per case, the mean
of the two policy medians fell by 11.9 to 56.2 percent. A nine-pair
run also improved on each case. These local probes ran alongside
builds. They establish no general speed ratio. GNU size reported
development text growth of 500 bytes for the trace probe and
504 bytes for timing. Total text, data and BSS grew by 20 and
4,088 bytes respectively. No shipped binary size or whole-program
performance claim. Recheck at phase close or the next release.

### Quadratic norm storage (23 December 2026)

Keep the [typed refusal and retry paths](rustdoc-audit.md#quadratic-norm-storage-23-december-2026).
Compared against `44ae00346` on x86-64 Linux. Seven release probes
eliminated x from yᵈ + c + bx modulo 2x² − 4 with a stored
trailing zero, for d from 1 to 40. An eighth replayed the repeated
diagonal fiber. Two more checked the tagged diagonal and the chain
√2 → 2^(1/12) → √2. All 20 certified outputs and dispatch snapshots
matched across STRICT and APPROXIMATE_512.

An intermediate normalization retained the padded capacity and
added 16 peak heap bytes on the five nonconstant x cases. Reserving
only the certified prefix removed that increase. Retained bytes
matched in all 60 final comparisons. Savings per call follow.

| Case | Fewer allocations | Fewer requested bytes | Fewer peak live bytes |
| --- | ---: | ---: | ---: |
| Linear in x | 5 | 456 | 32 |
| Constant in x | 3 | 440 | 56 |
| Repeated fiber | 4 | 264 | 0 |
| Tagged projection | 4 | 400 | 8 |
| Image and inverse projection | 8 | 2,304 | 24 |

For the first eight workloads, six fresh 2 MiB threads per policy
gave maximum observed stack use 80 bytes lower for each norm and
64 lower for replay. The direct probe’s text fell by 1,536 bytes.
The sum of text, data and BSS stayed at 4,125,626 bytes. These
are development binaries. After nine alternating pairs, a second
run of 50 pairs timed 100 calls per case and policy per sample.
Averaging the two policy medians, the degree-one case moved from
2,779 to 2,519 ns, degree 40 from 25,565 to 25,509 ns and replay
from 95,892 to 94,494 ns. Small timing differences varied between
runs. These observations cover the fixtures only.

### Circle frame storage (23 December 2026)

Keep the [checked tensor rows](rustdoc-audit.md#circle-frame-storage-23-december-2026)
for recoverable allocation failure. Compared with `fd7aad83c` on
x86-64 Linux. Release probes cover three scales, two sums or
differences and the two extracted shared frame constructions. All 14
certified results and dispatch snapshots agreed across STRICT and
APPROXIMATE_512. Retained bytes matched in all 42 heap comparisons.
The padded difference removed one allocation and 56 requested
bytes. Each pair of center maps removed eight allocations and 448
requested bytes. Peak live bytes fell by 56 in each of those three
cases. The other four heap profiles matched.

The first implementation added 32 to 112 stack bytes to standalone
operations. Copying the shape once before the branches and preserving
its already validated coefficient count put their peaks 16 to 48
bytes below the parent. Both frame peaks fell from 10,380 to 10,204
bytes on 2 MiB threads. The direct development executable grew by
2,904 text bytes, 96 data bytes and 1,088 zero-initialized bytes.

Timing includes construction and checks of the exact tensor outputs
on one CPU. Each entry gives the mean of the two policy medians in
ns per call, 100 calls per batch, alternating revisions. The first
nine pairs and the next 50 overlapped other builds.

| Operation | Parent | Current | Repeat parent | Repeat current |
| --- | ---: | ---: | ---: | ---: |
| Unit scale | 178 | 183 | 178 | 182 |
| Zero scale | 188 | 193 | 245 | 249 |
| Negative scale | 190 | 189 | 208 | 208 |
| Equal-shape sum | 242 | 243 | 277 | 267 |
| Padded difference | 671 | 674 | 693 | 697 |
| Rotation and reflection | 8,033 | 7,833 | 7,934 | 7,782 |
| Scaled maps | 7,858 | 7,622 | 7,839 | 7,599 |

Revisit the small zero and unit scale and padded difference costs
at the next release. These are tensor measurements. They establish
neither the cost of a complete intersection nor shipped sizes.

### Frame relation proofs (23 December 2026)

Keep the [classified relation and order queries](rustdoc-audit.md#frame-relation-proofs-23-december-2026)
to distinguish refused proofs from absent certificates. Compared with
`d4972ca91` on x86-64 Linux. The release probes matched all 14
certified results and full dispatch snapshots under STRICT and
APPROXIMATE_512. All 42 heap profiles agreed on allocation count,
allocated bytes, peak and retained bytes.

The first relation wrapper increased measured stack peaks by
48 to 160 bytes. Inlining it put the four peaks 160 to 272 bytes
below the parent on 2 MiB threads. All three order peaks matched.
The direct development executable grew by 3,984 text bytes, 32
data bytes and 80 bytes of zero-initialized storage.

The table gives means of the two policy medians in ns per call,
100 calls per batch on one CPU, alternating revisions. The first
nine pairs and the next 50 overlapped other checks.

| Query | Parent | Current | Repeat parent | Repeat current |
| --- | ---: | ---: | ---: | ---: |
| Identical selection | 202 | 241 | 201 | 240 |
| Scale by two | 36,296 | 36,839 | 36,249 | 36,758 |
| Identity across degrees | 51,847 | 52,086 | 51,799 | 51,915 |
| No relation found | 15,393 | 15,368 | 15,280 | 15,350 |
| Equal roots | 51,416 | 51,743 | 51,291 | 51,526 |
| Separated roots | 727 | 727 | 731 | 726 |
| Overlapping brackets | 15,179 | 15,196 | 15,071 | 15,134 |

The identical-selection path now checks the work scope and replays
local evidence. Revisit the cost of that validation at the next
release. These probes cover individual queries only. No claim about
whole models or shipped size.

### Affine tensor basis (23 December 2026)

Keep the [classified basis](rustdoc-audit.md#affine-tensor-basis-23-december-2026)
for explicit refusal and retry. Compare with `03132f9a7` on x86-64
Linux. Release probes under both policies matched all 14 certified
results and full dispatch snapshots. The vectors (a,0) and (0,2a),
a⁶ = 2 and a positive, saved four allocations and 864 requested bytes
per call. Peak live heap above entry fell from 16,360 to 15,496 bytes.
Return-time deltas matched. All four counters matched on the other
six cases. These are requested bytes without allocator overhead.

An iterator version added 304 stack bytes on the standalone bases.
Borrowing two slices and appending the source inside the copy helper
reduced the increment to 176. Keeping that helper out of line put
all four basis maxima 16 bytes below the parent on 2 MiB probe
threads. The three vector maxima fell by 720 bytes each. The direct
development executable grew by 4,016 text and 64 data bytes.

Measured 100 calls per batch, alternating revisions on one CPU.
Numbers are means of the two policy medians in ns per completed call.
The first nine pairs overlapped builds. Another 50 pairs ran under
lighter load.

| Case | Busy parent | Busy current | Repeat parent | Repeat current |
| --- | ---: | ---: | ---: | ---: |
| Empty input | 61 | 74 | 37 | 45 |
| Two constants | 687 | 753 | 380 | 409 |
| Shared axis | 65,440 | 69,112 | 37,230 | 38,924 |
| Mixed roots | 100,778 | 104,521 | 57,980 | 59,061 |
| Point vectors | 1,371 | 1,406 | 851 | 853 |
| One point vector | 2,063 | 2,105 | 1,166 | 1,144 |
| Two root vectors | 312,035 | 316,799 | 183,868 | 184,096 |

The standalone query pays for checked storage and work polling.
Revisit the empty and constant paths and shared-axis cost at the
next release. No general speed or shipped size claim.

### Semicircle signs (23 December 2026)

Keep the [contact and order changes](rustdoc-audit.md#semicircle-signs-23-december-2026).
Strict sign decisions now preserve a refused comparison. Optional
specializations check the work scope before trying another proof.

Against `b5b47392e`, debug probes on x86-64 Linux matched the four
dispatch snapshots and selected outputs for a finite tangent and an
externally tangent pair under both policies. All 20 batches of 20
warmed calls matched in allocation traffic. Per line section the
caller requested 41,318 bytes in 697 calls. Per circle pair it
requested 6,364 bytes in 53 calls. Median times per call ranged
from 1.28 to 1.30 ms and 164 to 170 µs across both revisions.
These concurrent development runs support no speed claim.

The instrumented test executable grew by 4,796 text bytes and
536 data bytes. The probes include the test allocator and precede
the watchdog and profile-specific test edits. They measure neither
peak memory nor shipped sizes. The allocator checks for a single
comparison layout in the library test binary. The additional check
can affect benchmark overhead.

### Selected signs and quarter turns (23 December 2026)

Keep the [strict comparison and rotation change](rustdoc-audit.md#selected-signs-and-quarter-turns-23-december-2026).
It prevents a refused proof from becoming an order, sign or unit
scale and preserves the stop through radial products and contact
selection. It adds a cancellation poll on structural paths.

Compare the archived patch with `7bed37b13` in x86-64 Linux release
builds. All 16 report and dispatch snapshots matched under `STRICT`
and `APPROXIMATE_512`. The quarter-turn comparison measures the
original ordered scalar checks against the typed rotation query,
ending before geometric materialization. The original axial case
used 84 exact rational comparisons in debug and 74 in release,
with ten primitive normalizations in both. The regression checks
each profile independently.

All three heap samples per case and policy matched in sequence.
A warmed strict sign of the repeated cube root used 142 requests,
7,099 requested bytes and 2,747 peak bytes above baseline. Scalar
order used 277 / 12,270 / 4,123, and the axial rotation used
308 / 11,856 / 1,848. Structural identity and selected zero
allocated nothing. The first strict sign and scalar order each
retained 176 bytes in the first policy. The measurements exclude
allocator overhead and process memory.

A separate mask wrapper initially cost 16 stack bytes for structural
identity and selected zero. Inlining the projection restored the
7,616 and 7,152 byte peaks. Axial rotation fell from 12,768 to
12,752, identity by common root from 13,200 to 13,184 and reflection
from 11,384 to 11,368. No case or policy increased its measured
peak. Six fresh sequential workers per case used 2 MiB pthread
stacks and a byte sentinel. The first 4,096-byte probe margin
censored two cases. Remeasured both builds with a 512-byte margin
below the wrapper stack pointer. Worker startup, query and return
are included. Parent inputs and post-join processing are excluded.

With compilation finished, 128 alternating process pairs on CPU 13
used 100 calls per sample. The sum of policy medians in ns per
call rose from 136.8 to 147.4 for selected zero, 587.8 to 591.8
for structural identity and 7,417.9 to 7,492.2 for reflection.
The zero case was 7.8 percent slower, consistent with the new poll
on a short path. The 24- and 64-pair runs during compilation also
showed increases of 7.86 and 7.82 percent. Retain the stop before
structural publication and recheck long runs of axial contacts.
The other sums were 31,422.6 → 30,274.3 for strict sign,
31,289.4 → 30,176.7 for policy sign, 60,491.9 → 58,241.9 for
order, 39,980.9 → 39,413.0 for common-root identity and
100,325.6 → 98,816.6 for the rotation. These are focused
observations without a general speed claim.

GNU size section totals changed from 4,527,227 to 4,527,223 bytes
for allocation tracing and 4,502,586 to 4,502,598 for timing.
These are development probes. Measure shipped clients and longer
contact chains separately before generalizing.

### Shared root proof storage (23 December 2026)

Keep the [checked proof rows](rustdoc-audit.md#shared-root-proof-storage-23-december-2026).
A refused proof used to abort a process, disappear into another
comparison or allow a foreign generator into a field. The new
regressions require failure before publication and exact retry.

Compared `dbeda777a` with the archived patch on x86-64 Linux in
release mode. The six comparison cases covered shared roots,
a changed constraint index, repeated factors, translation, disjoint
isolators and refinement. Under `STRICT` and `APPROXIMATE_512`, three
warmed calls per case matched the parent in allocation count, bytes
requested, peak live increase and live bytes with the result held.
Translation varied across calls and matched in sequence. For
doubling, the four values went from 144 / 6,584 / 3,000 / 320 to
143 / 6,488 / 2,904 / 320. For reflection they went from
138 / 6,384 / 2,512 / 0 to 137 / 6,288 / 2,416 / 0. The two
candidate slots save a heap request. These totals exclude allocator
overhead and RSS. All 16 certified Debug reports and dispatch traces
matched byte for byte.

The first layout increased the affine stack peak by 528 bytes.
Keep coefficient inference in a separate frame and inline the
candidate check and common-root count where profitable. Measured
worker depth with a byte sentinel on a 2 MiB pthread, including
startup, the query and return, excluding parent input preparation
and post-join processing. No sample was censored. For each case
and policy, 12 fresh processes each launched 12 sequential workers
and a second series used three. The disjoint comparison under
`APPROXIMATE_512` rose from 15,112 to 15,144 in the first series
and fell from 15,160 to 15,096 in the second. Across both series
the peak for each case and policy fell. Each affine peak changed
from 11,304 to 11,176 bytes and refinement from 18,768 to 18,752.
These observations do not bound other inputs or stack layouts.

On CPU 13, 128 alternating process pairs used 100 calls per sample
after compilation. The sum of policy medians in ns per call went
from 73,683.0 to 74,271.3 for doubling, 73,798.7 to 74,245.0 for
reflection, 193,768.1 to 194,373.4 for translation and 48,009.4
to 47,403.6 for refinement. Across the eight cases the changes
ranged from −1.26 to +0.80 percent. An earlier 24-pair series
during other work ranged from −1.31 to +0.58 percent. These
short runs establish no speedup.

GNU size section totals changed from 4,375,675 to 4,375,679 bytes
for the allocation probe and 4,342,846 to 4,342,850 for timing.
These development binaries leave shipped-client sizes unmeasured.
Recheck generated affine chains and wide coefficient rows when
extending the remaining optional consumers.

### Rational Horner storage (23 December 2026)

Keep the [rational Horner change](rustdoc-audit.md#rational-horner-storage-23-december-2026).
A refused coefficient buffer used to abort an exact root comparison
before its checked Sturm allocation. Replaying borrowed coefficients
removes that request. This does not bound wide integer arithmetic.

Compare `b4ae2db0d` with the archived patch in release mode on x86-64
Linux. On three warmed calls per case under each of `STRICT` and
`APPROXIMATE_512`, the seven scalar workloads each saved one allocation
of eight bytes per input coefficient. For x⁶−2x at −2/3, requests
fell from 8 to 7, total bytes from 208 to 152 and peak live bytes
above baseline from 192 to 136. Padding to 257 terms gave the same
final totals, down from 2,208 requested and 2,192 peak. Both cases
retained 120 bytes through the result. A 65-term zero row went from
520 requested bytes to zero. Two refinement steps on (0,2] went
from 100 requests and 3,808 bytes to 97 and 3,648, with the same
1,840 peak and zero retained. These are requested heap bytes,
excluding allocator overhead, process memory and stack.

The rejected draft repeated class and reduction checks. Its padded
and zero cases cost 31.3 and 16.3 percent more in 24 alternating
process pairs. For the retained version, 128 alternating pairs on
CPU 13 used 100 calls per sample. The sums of the two policy medians
in ns per call were 1,027.9 → 1,051.5 for degree six, 2,459.0 →
2,498.6 padded, 447.4 → 403.0 all zero and 14,207.9 → 14,217.6
for refinement. The four remaining rows varied by less than one
percent. A separately linked scalar probe measured a 7.32 percent
padded increase. The 24-pair run under build load measured a
2.28 percent decrease. These short samples establish no speedup.

Ten alternating process pairs per six-step `successive_operations`
workload matched per-step certification, manifold and representation
summaries. Total requested bytes, largest per-step peak growth and
allocation calls matched at 3,389,117 / 180,562 / 19,465 for the
extruded L and 991,544,155 / 1,242,659 / 18,934,182 for the revolved
ring. Median total step, validation and drop time in ms was
19.623 → 19.593 and 2,720.941 → 2,788.028 respectively. The ring
was 2.47 percent slower. Neither chain entered the two instrumented
rational routines in a separate build. A positive control reached
both. The timing difference remains unexplained. Recheck the ring
and larger generated polynomial workloads at the next review.

GNU size section totals in bytes changed from 3,826,618 to 3,830,714
for timing, 3,847,139 to 3,851,235 for allocation tracing and
19,277,591 to 19,285,799 for the chain benchmark. These are development
artifacts. Shipped-client costs remain unmeasured.

### Root refinement storage (23 December 2026)

Hypersolve distinguishes refused proof storage during root refinement
and in consumers of that evidence. See the [audit](rustdoc-audit.md#root-refinement-storage-23-december-2026)
for the affected reports and failure witnesses. The repeated-root
path moves the original polynomial out of the Sturm sequence and
releases intermediate rows before exact division. A tensor image
keeps references to active source roots instead of cloning both
the source list and its first root.

On x86-64 Linux, compare `18c6ab5a2` with the archived patch.
Each release probe requested at most two bisections under both
`STRICT` and `APPROXIMATE_512`. The reports, certainty checks and
recorded dispatch traces agreed for all eight calls. For (x²−2)²
on (0,2], requests fell from 82 to 81, requested bytes from
3,848 to 3,608 and peak live bytes above the starting level from
2,544 to 1,800. The other three cases had identical per-call allocation
totals. The first two strict
endpoint runs retained 632 and 104 bytes respectively on both
revisions. These are requested heap bytes through report creation,
excluding allocator overhead, stack and process memory.

Over 24 alternating process pairs on CPU 13 with 100 calls per
sample, the sums of the two policy medians in ns per call were
31,105.8 → 30,446.7 for the repeated root, 38,777.2 → 38,676.3
for x²(x−1)², 23,922.3 → 23,473.3 for x⁶−2 and 3,339.9 → 3,226.3
for x²−2. Concurrent builds and the short samples limit timing
interpretation. The timing executable grew from 3,810,242 to
3,814,326 bytes and the allocation probe from 3,830,763 to
3,834,863 bytes by GNU size section totals. Both are development
artifacts. Recheck shipped clients, field and tensor workload costs
and larger compositions before generalizing these measurements.

### Axis and root census storage (23 December 2026)

Keep the [axis factor and root census changes](rustdoc-audit.md#axis-and-root-census-storage-23-december-2026).
They preserve storage refusal through polynomial extraction, proof
and replay. A modular GCD no longer materializes a discarded quotient.
The first implementation retained both prime images until reconstruction.
That raised the rational case's peak by 88 bytes. The accepted version
releases the divisor before reconstruction and the image before exact
verification.

Against `e7784aa97`, the warmed x¹⁰ + 1 axis query went from 557
requests for 32,176 bytes to 529 for 31,008. Additional peak live heap
fell from 4,024 to 3,936 bytes. For x¹⁰ + √2, checking the rational
rows before field fallback cost six extra requests and 560 more bytes
in total. Peak stayed at 3,304 bytes and retained output at 240.
Revisit that cost on broader field inputs. Whole-line isolation of
x¹⁰ − 1 fell from 222 requests to 196, with 1,312 bytes retained
instead of 1,616. Census replay fell from 127 to 115 requests at
the same peak and retained heap.

The direct release probe's text decreased from 4,025,646 to 4,012,894
bytes. Sums of the two policy medians moved by −2.57 percent for
the rational case, −0.09 percent for the field case, −2.71 percent
for isolation and −2.36 percent for replay across 24 alternating
pairs during concurrent builds. Treat the timings as local observations.
These development executables establish neither shipped sizes nor
a stack, end-to-end memory or runtime guarantee.

### Sturm proof storage (23 December 2026)

Keep [fallible Sturm proof storage](rustdoc-audit.md#sturm-proof-storage-23-december-2026).
It lets sweep and parameter callers distinguish a refused row from
an unresolved sign. The integer chain emits completed rows as it
goes. Successive Taylor derivatives reuse the first derivative row.

Against `ab8ca5016`, the degree-12 product with roots 1 through 12
needed 1,160 allocations requesting 44,864 bytes on a warmed count,
down from 1,265 and 48,608. Peak additional requested heap stayed
at 20,120 bytes. The direct release probe's text fell from 3,487,726
to 3,481,174 bytes. These are development probes. No shipped size
or time guarantee follows. Timings mixed during concurrent builds.
Under lighter load all six sampled degrees took less time.
Recheck field-heavy and clustered workloads when extending refusal
reporting into isolation and selection. Scalar allocations, shared
owners and total work remain outside this change.

### Bernstein output storage (23 December 2026)

Keep the [shared scalar expansion and checked spatial callers](rustdoc-audit.md#bernstein-output-storage-23-december-2026).
The output doubles as the forward difference table above degree 32.
The new writer can also reuse an existing vector. The original
allocating entry point remains available.

Against `c7a3776ca`, both policies gave identical exact results,
certification and dispatch traces at degrees 0, 1, 2, 4, 16, 32,
33, 34, 48, 80 and 128 for the i(i − 1) controls. Six paired
samples per degree agreed. Through degree 32 allocation measurements
were unchanged. Above it the allocating entry point saved one
allocation and 48(n + 1) requested and peak bytes per call on this
host. That is 1,632 bytes at degree 33 and 6,192 at degree 128.
Retained bytes were unchanged. The tensor expansion also reuses
the first-axis row table and its individual vectors across components.

Over 24 alternating pairs on CPU 13 the sums of the two per-policy
median times changed by −0.82% to +0.37% above degree 32. A second
24 pairs on CPU 23 gave −0.45% to −0.30%. Through degree 32 the
two runs spanned −3.86% to +0.51%. The first Criterion polynomial
measurements varied from 1.79 to 2.36 µs on the new build. Reversing
the initial order gave 1.88–1.89 to 1.77 µs for the polynomial
quadratic control case and 3.87–3.88 to 3.82–3.83 µs for the
rational quadratic. The polynomial quadratic uses its own expansion.
Small timing changes are sensitive to build layout and concurrent
work. The repeat suppressed automatic report writes.

All 14 HyperBREP case and policy pairs preserved volume, archive
bytes, certification, dispatch and allocation measurements. The
seven cases include clipped sweeps and analytic intervals. Their
median time changes spanned −1.82% to +1.24% on the first pass
and −2.23% to +0.68% on repeat. All 128 kernel checksum rows
matched. In 16 alternating pairs the six-step extruded L profile
from `successive_operations` took a median 20.35 ms on both builds.
Geometry summaries, allocation counts and rounded memory agreed.

GNU text fell by 4,060 bytes in the solver allocation probe, 744 in
the spatial allocation probe and 7,696 in the root benchmark. Linked
text attributed to HyperBREP fell by 4,560–4,867 bytes across three
probes. These are development binaries. Recheck scalar allocation
and dispatch after changes to basis or root isolation storage.

### Recursive coefficient lifts (28 December 2026)

Keep the [typed coefficient lifts](rustdoc-audit.md#recursive-coefficient-lifts-28-december-2026).
The rational weight and squared speed can both be constant. Failure
to reserve either row says nothing about whether an exact contact
exists. The projective image also needs fallible storage for its
leading term. Four unchanged fixtures covering tangent signs, trimmed
chords, fixed distances and circle overlap had identical dispatch
records against `beca2d42b` under both policies.

In the six-step `successive_operations` extruded L profile control,
all 60 alternating pairs retained the same certified checks, geometry,
3,382,267 allocated bytes and 19,426 allocation calls per chain.
Median chain times moved from 33.24 to 33.41 ms over the first
20 pairs and 33.52 to 34.09 ms over the next 40 on CPU 3 during
concurrent builds. This polygon control does not measure recursive
lift cost. GNU text for this development client grew from 19,072,238
to 19,076,594 bytes. Shipped size and a timing bound for deep
coefficient towers remain unmeasured. Revisit the extra work checks
when measuring those towers.

### Shared point sources and degree scans (29 December 2026)

Keep the [alignment and degree fixes](rustdoc-audit.part-6.md#shared-point-sources-and-degree-scans-29-december-2026).
Refusing a degree list at `a51ddce20` could abort evaluation.
A constant quotient could erase a qualified selection and
alignment could finish after exhaustion.

On x86-64 the warmed direct quotient and sign probe used two
fewer allocations and 96 fewer requested bytes. With a retained
rational map, the savings were three and 128 bytes. Signs,
dispatch counts and rational trace statistics matched under
both policies. The dense target degree scan also allocates
nothing. Scalar arithmetic can still allocate independently.

Median times for the six-step extruded L profile in
`successive_operations` changed by +0.28%, −0.12% and +0.02%
in 120, 240 and 480 alternating pairs. All retained the same
certified output statistics, per-step peak growth and 3,377,227
bytes in 19,300 allocations. Two opposite-order runs of the
Bézier region suite completed all 18 cases with matching reported
checksums. Algebraic ray classification went from 275.616 to
150.089 µs and from 196.805 to 150.235 µs per iteration during
concurrent builds. The variation precludes a speed claim.

Development client text decreased by 3,712 bytes for the chain
and 6,296 for the region suite. The region executable shrank by
12,152 bytes. Shipped size and end-to-end peak memory remain
unmeasured. Revisit if scalar storage or the recursive field's
power tables change.

### Shared point projections (29 December 2026)

Keep [checked composition and selection replay](rustdoc-audit.part-6.md#shared-point-projections-29-december-2026).
At `9e563a1a1` an unavailable grid could abort or yield an angular
cut via another chart. Projecting a displaced chord or a rotated
circle contact could also discard the original qualification.

On x86-64 the dot product and circle discriminant each saved one
128-byte allocation for a pair of forms. Successful projection,
subtraction and displacement requests were unchanged. These are
differences between warmed probes including result formatting.
All five pairs of results, dispatch counts and rational statistics
agreed under both policies on unqualified inputs.

Median six-step times for the extruded L profile in
`successive_operations` increased by 0.36%, 0.51%, 0.74% and
0.19% over 120, 240, 480 and 240 alternating pairs. Another
240 pairs with a two-byte longer output path on both builds
gave +0.49% and two extra live bytes at entry. All versions
retained the same certified output statistics, peak growth
per step and 3,377,227 bytes in 19,300 allocation calls.
In the Bézier region suite, algebraic ray classification changed
from 152.426 to 153.308 µs and from 149.170 to 223.282 µs
in reverse run order during parallel builds. A further run
after compilation went from 148.042 to 151.703 µs. All runs
completed all 18 cases with matching checksums where reported.
Neither suite isolates projection arithmetic. The consistent
increase in median chain time merits follow-up.

GNU text decreased by 3,812 bytes for the development chain and
4,696 for the region benchmark. The region executable shrank
by 7,656 bytes. Shipped size and whole-operation peak memory
remain unmeasured. Revisit on changes to common-field alignment
or point storage.

### Prepared semicircle rays (29 December 2026)

Keep the [range receipt and fixed endpoint pair](rustdoc-audit.part-6.md#prepared-semicircle-rays-29-december-2026).
For the mapped quadrant after a concentric offset, refusing the
former endpoint vector aborted the process. Preparing that same ray
on x86-64 now requests 336 bytes in two allocations, down from 368
in three at `b353adbfd`. Both directions and policies retained all
31 dispatch counts and the rational statistics on a successful
crossing. Prepared queries now check work and range qualification.
A failed projection reservation prevents a chord retry.

In three sets of 120, 240 and 480 alternating pairs, median times
for the six-step extruded L profile in `successive_operations`
changed by −0.60%, −1.48% and −0.78%. All certified output checks
and the 3,377,227 bytes in 19,300 allocation calls per chain agreed.
The separate Bézier region benchmark completed both ways around.
Its algebraic ray row went from 242.424 to 150.330 µs with concurrent
builds and from 147.483 to 149.007 µs in the reverse run. Neither
benchmark isolates the selected semicircle. No speedup is inferred.

GNU text for the two development clients changed by +36 and +60
bytes respectively. Initialized data decreased by 48 in each.
The Bézier region executable grew by 776 bytes. Shipped size and
peak memory remain unmeasured. Revisit when comparing repeated
prepared rays across mixed boundary families.

### Winding splits and interrupted scans (29 December 2026)

Keep the [winding fixes](rustdoc-audit.part-6.md#winding-cancellation-and-major-arcs-29-december-2026)
for correct containment, resource reporting and cancellation.
The prepared contour now owns one right-edge order for both the
general scan and line ranks. Cancelling growth at the first vertex
candidate on 4,096 repeated edges took one box test instead of 3,073.
Boundary and winding scans each stopped at the first cancelled
ordinal. A single predicate, allocation or standard sort can still
run to completion between checks.

For the square [0,2]² traversed repeatedly, a warm batch of center,
vertex and exterior points requested the following storage under
both policies. The four-edge case already used just one order.

| Edges | Allocation calls before → after | Requested bytes before → after |
| ---: | ---: | ---: |
| 4 | 25 → 25 | 5,080 → 5,080 |
| 8 | 58 → 57 | 10,976 → 10,912 |
| 128 | 786 → 785 | 184,120 → 183,096 |
| 4,096 | 24,599 → 24,598 | 5,902,008 → 5,869,240 |

These are thread-local requests on x86-64. The removed permutation
occupied one machine word per edge. The measurement excludes input
construction and does not give peak live memory.

Release pairs on a shared host alternated order on a fixed CPU.
Every 64-point batch cycled through (1,1), (2,1), (3,1) and checked
all answers. Positive changes mean slower completion. The first
version polled through the general publication check. The final
version also corrects arc winding and checks the active-scope flag
inline before calling that check in hot loops. The timings cannot
isolate an individual edit.

| Completed work | First version, 96 pairs | Final, 96 pairs | Final repeat, 160 pairs |
| --- | ---: | ---: | ---: |
| 500 four-edge contour batches | +4.29% | +5.57% | +6.91% |
| 500 four-edge region batches | +4.10% | +8.03% | +7.96% |
| 300 eight-edge contour batches | +1.63% | +2.61% | +3.65% |
| 40 batches on 128 edges | +4.96% | +1.86% | +2.37% |
| Two batches on 4,096 edges | +5.61% | +0.73% | +1.38% |

These median paired changes show a cost on small inputs. Revisit
unscoped traversal while keeping the cancellation witnesses.
For 5,000 summaries of a 16-line string the final paired change
was −0.04%. Six successive extruded L cuts took +3.09%, +2.83%,
+2.93% and +0.35% across 120, 240, 480 and 240 pairs respectively.
The cuts retained certification, manifold status, counts, peak
growth, initial live bytes and 3,377,227 requested bytes in 19,300
calls. The development executable gained 4,036 bytes of text,
lost 120 bytes of initialized data and gained 184 bytes of BSS.
No shipped binary size or general speed improvement is claimed.

### Point batch output and shared errors (29 December 2026)

Keep the [checked result buffers](rustdoc-audit.part-6.md#point-batch-results-and-refusals-29-december-2026)
for correctness. Five allocation failures used to abort the process.
The caller now receives one shared error without needing storage for
a repeated error. A contour still reports independent point failures
in place.

On the square [0,2]² the warmed 37-point mixed-location traversal
requested 6,514 → 6,440 bytes in 26 → 25 calls for the contour and
5,370 → 5,333 bytes in 26 calls for the region. Empty queries had
no requests. Both policies kept identical successful locations and
dispatch snapshots. The byte counts measure allocator traffic on the
calling thread. They exclude peak live memory and input construction.

Alternating release pairs ran on a shared host with a fixed CPU per
series. The first two rows check all 64 results on every iteration,
cycling through (1,1), (2,1) and (3,1). Positive differences mean
slower completion.

| Completed workload | Pairs | Median time before → after (ms) | Median paired change |
| --- | ---: | ---: | ---: |
| 500 contour batches | 96 | 30.584 → 30.750 | +0.75% |
| 500 region batches | 96 | 34.397 → 34.796 | +1.36% |
| 5,000 summaries of a 16-line string | 96 | 111.234 → 111.895 | +1.21% |
| Six successive extruded L cuts | 120 | 34.826 → 35.332 | +1.90% |
| Same cuts, repeat | 240 | 19.989 → 20.395 | +1.69% |
| Same cuts, longer repeat | 480 | 32.947 → 33.505 | +2.09% |
| Same cuts, rebuilt at the parent path | 240 | 19.757 → 19.830 | +0.09% |

The two revised cut executables were byte-identical. Every listed
cut series retained certification, manifold status, counts, peak
growth, initial live bytes and 3,377,227 bytes in 19,300 requests.
An extra 240 pairs used longer log filenames. Initial live memory
grew by exactly the extra two and three bytes in the respective
paths. Repeating with equal-length names removed the difference.
The development benchmark lost 3,164 bytes of text and 1,040 of
BSS and gained 128 of initialized data. These results do not
establish a speedup, a cause for the timing differences or a change
in shipped binary size. Revisit the cost of work polling and batch
preparation when changing the index.

### Native summary refusal and region borrowing (29 December 2026)

The [square and hole tests](rustdoc-audit.part-6.md#native-summary-refusals-and-contour-borrowing-29-december-2026)
show why this change is retained. Refusal used to abort or publish
a partial summary as a success. It now blocks the operation. Borrowing
the two native contour slices removes two pointer allocations from
each measured two-contour region query on x86-64.

Compared with `f0270ed2d`, the warmed debug summary of a square
with one hole went from 49 requests for 4,752 bytes to 47 for
4,736. Bounds, direct point classification, prepared classification
and a one-point batch each saved the same 16 bytes. Separate
square string and contour queries stayed at 21 requests for
2,144 bytes each. The recorded values and dispatch traces matched
under both policies.

The shared-host release measurements below use alternating pairs
pinned to a CPU per series. Positive changes indicate slower completion.

| Workload | Pairs | Median time change | Median within-pair change |
| --- | ---: | ---: | ---: |
| 5,000 summaries of a 16-line string | 96 | +1.68% | +1.80% |
| Same summaries, repeat | 160 | +1.51% | +1.55% |
| Six successive extruded L cuts | 120 | +2.67% | +2.21% |
| Same cuts, repeat | 240 | +0.81% | +1.00% |
| Same cuts, longer repeat | 480 | +1.48% | +1.17% |

The cuts kept identical certification, manifold status, counts,
peak growth, live storage and 3,377,227 bytes in 19,300 requests.
The development benchmark lost 1,296 bytes of text and gained
1,280 bytes of BSS. These timings include the entire public calls.
They do not isolate a cause or measure the size of a shipped binary.
Recheck both slowdowns when revisiting the prepared winding index
and batch results. Raw data and the comparison scripts are in
`docs/evidence/2026-12-29-box-facts`.

### Cold quadratic endpoints and structural facts (29 December 2026)

The [endpoint regression](rustdoc-audit.part-6.md#cold-quadratic-endpoints-and-structural-facts-29-december-2026)
now returns a storage failure on the first refused point allocation
and succeeds on retry. Retain this resource fix. Revisit the cost of
scanning borrowed coordinates when changing diagnostic box collection.

Compared release builds against `77c731512` on the same shared x86-64
host. The table gives changes in median elapsed time for alternating
pairs pinned to one CPU. Each sample constructs 5,000 rational tangent
and derivative pairs, reads 500 quadratic and cubic summary pairs and
summarizes a 16-line curve 100 times (5,000 in the longer run).

| Completed workload | 120 pairs | 480 pairs | 96 longer pairs |
| --- | ---: | ---: | ---: |
| Vector constructors | −67.91% | −58.64% | −58.77% |
| Bézier summaries | −6.27% | −1.46% | −4.32% |
| Line string summaries | +1.03% | +2.30% | +0.91% |

The longer line sample rose from 103.859 to 104.803 ms. Its median
within-pair change was +0.85%. The isolated two-segment scalar scan
dropped from three requests for 296 bytes to zero. The public line
workload also computes bounding boxes.

For six successive extruded L cuts, median total times changed by
−0.31%, −0.46% and −0.37% over 120, 240 and 480 pairs. The respective
median within-pair changes were −0.25%, −0.32% and −0.38%. All six
steps retained their certification, manifold result, output counts,
peak growth and live storage. Allocation fell from 3,382,267 bytes in
19,426 requests to 3,377,227 bytes in 19,300 requests, all at step two.
The development benchmark grew by 400 bytes of text and 16 bytes
overall. These samples establish neither shipped binary size nor a
general speedup. See `docs/evidence/2026-12-29-cold-tangents` for
the measured inputs, outputs, scripts and raw pairs.

### Retained tangent evidence (29 December 2026)

Keep [checked tangent storage](rustdoc-audit.part-6.md#retained-tangent-evidence-29-december-2026).
On x86-64, sharing the reversed coordinate pair required 664
bytes across three requests including the two point equations,
down from 672. Reusing roots already held by arithmetic reports
saved four requests and 6,128 bytes on the second-order comparison
and seven requests and 19,848 bytes on the third-order comparison.
Both policy passes gave the same differences. Determinant, dot,
squared length and turn traffic stayed fixed. Debug thread counts
exclude input construction and measure requests, not peak memory.

For the six certified extruded L cuts in `successive_operations`,
all non-timing columns matched, including 3,382,267 requested
bytes across 19,426 calls. Median times changed by −2.16%,
−2.23% and −1.22% over 120, 240 and 480 alternating pairs.
Median paired changes were −2.06%, −1.73% and −1.69%.
Concurrent builds and different cores affected absolute times.
No general speedup follows from this workload.

Benchmark text grew from 19,200,806 to 19,212,858 bytes and
total sections from 19,605,326 to 19,617,602. This development
executable includes the new resource failure paths. Check shipped
targets in the next coordinated size comparison. Revisit when
changing coordinate storage, derivative histories or projection.

### Shared field certificates (29 December 2026)

Keep [fallible ownership of roots and residues](rustdoc-audit.part-6.md#shared-field-certificates-29-december-2026).
Twelve parent queries aborted under a refused owner allocation.
All twelve now report unavailable storage. Hypersolve needs
strong references only. On this x86-64 host each shared root
requested 240 bytes instead of 248 and each shared residue 56
instead of 64. The debug request counts stayed fixed. Creating
a field, embedding a constant, adding, subtracting and raising
√2 to powers 0, 1, 2, 3 and 7 each saved eight requested bytes.
Reopening and signing were unchanged on both passes. These
thread-local samples exclude setup and do not measure peak use.

Over 240 alternating release pairs of 500 chains each, median
time moved from 4.0223 to 4.0208 ms (−0.04%, median paired
change −0.24%). Each chain constructs x = √2, retains x³,
reopens it, then certifies x(x³−x) = 2 and its positive sign.
The six certified extruded L cuts in `successive_operations`
matched on every non-timing column including 3,382,267 bytes
in 19,426 requests. For 120, 240 and 480 alternating pairs,
median changes were −3.84%, −3.79% and −2.29% (median paired
changes −3.86%, −3.69% and −2.86%). The shared host ran other
builds. These results do not establish a general speedup.

Benchmark text changed from 19,204,718 to 19,200,806 bytes
and the section total from 19,609,414 to 19,605,326. Recheck
shipped artifact sizes in the next coordinated comparison.

### Selected-field certificates and residues (29 December 2026)

Keep [fallible field storage](rustdoc-audit.part-6.md#selected-field-certificates-and-residues-29-december-2026).
Fourteen field probes and four quotient probes aborted
`9fb7da368`. The same requests now report unavailable storage.
A borrowed factor stays borrowed until a square replaces it.
At the positive square root of two, each power with exponent
0, 1, 2, 3 or 7 avoided one 96-byte numerator copy on both
passes. Initial construction, reopening, constant embedding,
addition, subtraction and sign retained their request counts
and sizes. Reusing the cached sign required no allocation.
These debug measurements count requested bytes on the calling
thread, excluding fixture setup. They do not establish peak use.

The six certified extruded L cuts in `successive_operations`
agreed in every non-timing column, including 3,382,267 bytes
in 19,426 requests. For 120, 240 and 480 alternating pairs,
the respective changes in median time were −1.10%, −1.79% and
+0.31%. Median paired changes were −1.26%, −1.54% and +0.24%.
The last batch ran faster overall and the edited binary was
slower in 311 of 480 pairs. The direction changed across runs
on this shared host. No speedup or timing parity claim follows.
Benchmark text changed from 19,205,346 to 19,204,718 bytes and
the section total from 19,609,418 to 19,609,414. These development
measurements leave shipped size and isolated field latency open.
Recheck in the next coordinated comparison.

### Ordered-field coefficient ownership (29 December 2026)

Keep [fallible field copies](rustdoc-audit.md#ordered-field-coefficient-ownership-29-december-2026).
A refused residue could abort a public root count on `e717a910d`.
The solver now returns an explicit storage failure and permits an
exact retry. A single field method covers root work and elimination.
Nonempty row copies reserve space before retaining their entries.
A positive modulus leader can be borrowed, and local deflation
moves the consumed leading coefficient.

For the six certified extruded L profile cuts in `successive_operations`,
all non-timing columns agreed, including 3,382,267 bytes in 19,426 calls.
Summed step medians rose by 0.50%, 0.17% and 0.49% in 120, 240 and
480 alternating pairs during other builds. Median paired changes
were +0.15%, +0.15% and +0.22%. Keep the failure fix for correctness
and revisit the small slowdown under isolated load. This chain
does not isolate field-copy latency. The development executable’s
text fell from 19,211,450 to 19,205,346 bytes and its section total
from 19,617,618 to 19,609,418. Shipped size remains unmeasured.

### Ordered-field resultant storage (29 December 2026)

Keep [checked resultant storage](rustdoc-audit.md#ordered-field-resultant-storage-29-december-2026).
Seven isolated allocation failures aborted `d8b745e8e`. Six now
return storage errors and moving a constant row into exponentiation
eliminates the seventh request. Cancellation while allocating the
final singleton now withholds a zero result. The existing Bézout
refusal still reports storage exhaustion.

The first table gives changes in one warmed call with a deliberately
128-byte-aligned scalar wrapper. This isolates the allocator trigger
from unrelated scalar allocations. The field uses exact rational
arithmetic and both policies gave identical deltas. All 16 dispatch
traces and arithmetic counts matched. These are cumulative requests
on x86-64. Alignment affects the sizes.

| Completed elimination | Requests | Requested bytes |
| --- | ---: | ---: |
| Two empty inputs | 0 | 0 |
| (2+x)² by the constant rule | −1 | −256 |
| y²−x against y−2 | −3 | −768 |
| y²−x against y²−1 | 0 | −512 |
| y²−x against y³−1 | 0 | −1,536 |
| Perturb absent constant on a zero first input | 0 | −256 |
| (y²−x)(y−2) against y−2+z | −6 | −4,160 |
| y−x against y−x+z | −7 | −4,288 |

Repeating the previous Hypercurve fixtures with native selected
points gave 16 matching traces and certified receipts. Each policy
gave these changes. Peak and retained memory remain unmeasured.

| Completed operation | Requests | Requested bytes |
| --- | ---: | ---: |
| Lift, combination or evaluation alone | 0 | 0 |
| Chord crossing | −22 | −1,656 |
| Folded abscissa with either field | −15 | −792 |
| Folded abscissa with a removable pole | −21 | −1,152 |
| Ordinate level | −15 | −1,104 |

All six extruded L cuts in `successive_operations` matched on
every non-timing field including 3,382,267 bytes in 19,426 calls.
Median summed step times during concurrent builds were 61.345 to
52.065 ms across 120 alternating pairs on CPU 3 and 37.674 to
37.703 ms across 240 pairs on CPU 4. With builds and tests
finished, 480 pairs on CPU 4 gave 21.662 to 21.646 ms. Median
within-pair changes were −4.82%, −0.15% and −0.09% respectively.
The small repeat difference does not establish a speedup.
The development benchmark's text fell from 19,219,882 to
19,211,450 bytes and its section total from 19,625,794 to
19,617,618. Revisit timing in the next coordinated comparison.
These measurements leave shipped binary sizes and the latency
of individual resultant calls open.

### Mapped polynomial sections (29 December 2026)

Keep the [checked mapped sections](rustdoc-audit.md#mapped-polynomial-sections-29-december-2026).
Four isolated refusals that aborted `0be24fc7d` now return typed
errors. Reusing the owned ordinate difference avoids copying its
selected field. Reserving the exact row sizes reduces unused slots.
All 16 dispatch traces matched the parent with certified receipts.

Changes below are for one warm call on x86-64. The deltas agreed
under both policies. These cumulative requests exclude peak and
retained memory measurements.

| Completed operation | Allocation requests | Requested bytes |
| --- | ---: | ---: |
| Constant lift or evaluation of three copies of 1+x⁶ | 0 | 0 |
| Combine three ragged polynomials | 0 | −312 |
| Cross y=x with x+y=1 | −4 | −960 |
| Either coordinate level of (t²,t) | 0 | −792 |
| Abscissa section with the original 1+2t guard | 0 | −1,128 |
| Abscissa section through an independent cubic field | 0 | −792 |

The six extruded L cuts in `successive_operations` matched on all
non-timing fields, including 3,382,267 bytes across 19,426 calls.
Alternating release pairs used equal-length output paths. During
compilation, median summed step times rose from 31.422 to 32.182 ms
over 120 pairs on CPU 3 and from 31.462 to 35.545 ms over 240
pairs on CPU 4. The median within-pair changes were +2.38% and
+3.46%. After compilation, 480 more pairs on CPU 4 gave 21.567
and 21.656 ms. The edited binary took longer in 395 pairs, with
a median paired change of +0.42%. A default integration test was
still active. Retain the typed failure behavior and revisit the
observed slowdown in the next coordinated comparison. These cuts
do not isolate time spent on mapped polynomial sections.
The development benchmark's text grew from 19,216,882 to
19,219,882 bytes and its section total from 19,621,706 to
19,625,794. This leaves shipped binary sizes unmeasured.

### Polynomial chord and circle sections (29 December 2026)

Keep the [checked section rows](rustdoc-audit.md#polynomial-chord-and-circle-sections-29-december-2026).
The parent aborted on refusals of a chord product, an axis
restriction and a circle power table. The first revision allocated
a new row per product. For substituting x = 1+2t and y = 2+3t
in y²−x it took 192 calls and 9,824 requested bytes. Reusing
each owned row cut both totals and preserved the addition order.

The table shows changes from `1959b509e` for one warm call on
x86-64. Both policies gave the same deltas. Each of 14 separate
dispatch recordings matched and produced a certified receipt.

| Completed operation | Allocation requests | Requested bytes |
| --- | ---: | ---: |
| Multiply a full three-term row by 1+2t | 0 | +144 |
| Complete y²−x substitution | −4 | −1,152 |
| Vertical crossing of y = x | −23 | −1,680 |
| Endpoint contact or proved separation | 0 | 0 |
| Circle chart coefficients of 2y−1 | −3 | −504 |
| Both charts and one seam tangency | −6 | −1,008 |

The counter charges a resize at its full new size. The isolated
product grew from three to six slots where the old algorithm
allocated four new slots alongside the input. Revisit this trade
for chains of full high-degree rows. These data measure cumulative
requests. Peak and retained memory remain unmeasured.

All six extruded L cuts in `successive_operations` matched on
every non-timing field including 3,382,267 bytes in 19,426 calls.
During concurrent builds, median summed step times increased
from 36.469 to 36.532 ms over 120 alternating release pairs and
from 32.926 to 33.355 ms over 240 pairs. After compilation, a
480-pair repeat on the second pinned CPU gave 21.604 to 21.594 ms.
All three runs used the same inputs and equal-length output paths.
The changes in medians were +0.17%, +1.30% and −0.05% respectively.
These runs do not establish a speedup or a general latency bound.
The development benchmark's text decreased from 19,218,222 to
19,216,882 bytes and its section total from 19,621,718 to
19,621,706. This measurement excludes shipped binaries.

### Joint polynomial point owners (29 December 2026)

Keep the [fallible point and map owners](rustdoc-audit.md#joint-polynomial-point-owners-29-december-2026).
The parent aborted on refusal of the joint recipe, the point
itself or an axis grid. Each allocation now carries one strong count.
On x86-64 each retained translation adds two such owners. Keeping
all 128 prefixes took 65,552 live requested bytes, down from
67,600 in the same 1,153 blocks. At 512 prefixes the totals
were 262,160 and 270,352 in 4,609 blocks. Translation requests,
weight dispatch and native SVG sizes at 4, 8 and 16 spans matched.

Warm requests fell by 16 bytes for a coordinate pair or its
translated image, 24 for replay of that image and eight each
for native construction, axis extraction and affine projection.
Counts matched throughout. Bounds on the pair, image and native
point, affine order and circle residual also matched in bytes.
These observations count allocator requests around each call.
Separate runs under both policies matched all 22 certified
dispatch snapshots against `9a3e917a1`.

In `successive_operations`, all six extruded L cuts matched on
every non-timing field including 3,382,267 bytes in 19,426 calls.
Alternating release builds on pinned CPUs gave median summed
step times of 35.021 to 34.520 ms over 120 pairs and 36.023 to
35.531 ms over 240 pairs. Concurrent builds and tests limit
timing conclusions. The development benchmark's text fell
from 19,220,062 to 19,218,222 bytes and its section total from
19,625,798 to 19,621,718. Shipped size and peak memory remain
unmeasured here.

### Selected root and fiber rows (29 December 2026)

Keep the [checked buffers and retries](rustdoc-audit.md#selected-root-and-fiber-rows-29-december-2026).
The parent aborted on a refused second root recipe. A refused
projective coefficient tensor could trigger fallback as if the
fiber had no usable projective root. Both failures now preserve
the storage reason. Borrowing coefficient recipes, joining private
rows in place and reusing a column reduce temporary allocation.

Warm x86-64 requests before and after the changes are shown as
calls / bytes. Runs used the same policy order. Each dispatch
trace was recorded separately from its allocation measurement.

| Completed query | Strict before | Strict after | Approximate 512 before | Approximate 512 after |
| --- | ---: | ---: | ---: | ---: |
| Two guarded roots | 7,546 / 468,648 | 7,509 / 466,920 | 7,537 / 467,880 | 7,500 / 466,152 |
| Two points on the ragged fiber | 2,514 / 169,600 | 2,511 / 168,848 | 2,514 / 169,600 | 2,511 / 168,848 |
| Unit left chord displacement | 6,711 / 421,596 | 6,690 / 420,756 | 6,704 / 420,724 | 6,683 / 419,884 |

All six dispatch snapshots matched with certified receipts.
The six extruded L cuts in `successive_operations` matched on
all non-timing columns including 3,382,267 bytes in 19,426 calls.
Median paired changes in summed step time were −0.68% and
−0.55% across 120 and 240 pairs with other jobs running. The
development benchmark's text shrank from 19,229,650 to 19,220,062
bytes. These fixture measurements establish neither a general
speedup nor a bound on peak memory or shipped binary size.
Recheck allocation traffic when changing shared point ownership.

### Recursive quadratic projection (29 December 2026)

Keep the [typed failures and borrowed input](rustdoc-audit.md#recursive-quadratic-projection-29-december-2026).
On `21bab3aa3`, projection could return a tensor inside a cancelled scope.
Replaying a negative denominator could report a construction failure
for a refused coefficient row. Projection, coefficient arithmetic and
replay now retain the reason, and callers can retry the original row.

Projecting t − 1, t − (1 + √2) and t − (1 + √2 + √3) saved one
16-byte request per two-entry input on x86-64. The strict runs now
request 144, 7,896 and 40,728 bytes in 5, 115 and 587 calls. Under
`APPROXIMATE_512` the counts were 144, 7,576 and 38,536 bytes in 5,
111 and 559 calls. Both builds ran the policies in the same order.
All six coefficient lists, signs, approximation counts and dispatch
snapshots matched. Allocation counts exclude tracing.

The six certified extruded L cuts agreed on the non-timing fields,
including 3,382,267 allocated bytes in 19,426 calls. Median paired
changes in summed step time were +1.10% and +1.21% for 120 and 240
pairs during compilation, then −0.38% for 480 pairs with compilers
idle. Other tests ran concurrently. A separate 480-pair run with
a one-byte longer output path added one live byte at every step
entry in both builds. The paired change there was −0.13%. These
results establish no consistent timing advantage. Development
benchmark text grew from 19,172,402 to 19,229,602 bytes and the
section sum from 19,576,650 to 19,633,994 bytes. No shipped image
was measured. Revisit deep tower costs, path allocations and
isolated timings at phase close.

### Tensor lifts and radical arithmetic (29 December 2026)

Keep the [typed arithmetic failures](rustdoc-audit.md#tensor-lifts-and-radical-arithmetic-29-december-2026).
On `709397ab2`, refusing a 13-entry dimension vector aborted both
dense batch operations. A trivariate lift and its square lost the
storage reason and could publish after cancellation. One shared
chord expression now carries either the retained offset speed or
the selected pair radical under the signed contact root.

For the horizontal unit-circle query, all 13 coefficient tensors and
dispatch snapshots matched in each of four cases. In degree 1 then
degree 12 the strict runs requested 259,992 and 540,096 bytes in
4,036 and 3,976 calls. The approximate policy requested 248,600 and
536,824 bytes in 3,914 and 3,939 calls. Both builds used the same
order with warm scalar state. These are allocation requests per
construction, excluding trace collection and assertions.

The six certified extruded L cuts agreed in all non-timing fields,
including 3,382,267 bytes in 19,426 calls. Over 120 and 240 alternating
pairs the median paired changes in summed step time were −0.48% and
−0.31%. The two changes in sample medians were −2.01% and −0.35%.
Concurrent tests and builds limit timing conclusions. Development
benchmark text grew from 19,114,306 to 19,172,402 bytes and the section
sum from 19,519,306 to 19,576,650 bytes. No shipped image was measured.
At phase close, measure deeper recursive projections, peak storage
during norm construction and isolated execution time.

### Trivariate reductions and binary images (29 December 2026)

Keep the [checked reductions, substitutions and resultants](rustdoc-audit.md#trivariate-reductions-and-binary-images-29-december-2026).
On `f64cec50e`, refusing a defining row, Pascal table or either
resultant initializer could abort the process. A later refused grid
could lose the failure and let another sign proof win.

Successful sum and product signs requested 36,000 bytes in 417 calls
and 10,312 bytes in 39 calls respectively on both builds. Projecting
the selected fourth power to 1/2 requested 10,972 bytes in 199 calls
under strict policy and 9,436 bytes in 181 calls under the approximate
policy. Compare each case with its parent in the same order, since
scalar caches can warm. These totals exclude tracing and assertions.
The four traces and both constraint resultant traces matched.

All six certified extruded L cuts retained the same non-timing fields
and requested 3,382,267 bytes in 19,426 calls. With concurrent jobs,
median paired changes in summed step time were −1.59% and −1.12%
over 120 and 240 alternating pairs. The separate sample medians moved
by −1.13% and +6.25%. Timing is inconclusive. Development benchmark
text grew from 19,111,806 to 19,114,306 bytes and the section sum
from 19,515,206 to 19,519,306 bytes. No shipped image was measured.
At phase close, remeasure deeper projections and higher-degree
substitutions with isolated timing.

### Tuple remainders and trivariate grids (28 December 2026)

Keep the [checked shape and coefficient paths](rustdoc-audit.md#tuple-remainders-and-trivariate-grids-28-december-2026).
On `acac9c4a0`, refusing a three-axis shape aborted the process.
Refusing a division fiber could silently exclude a circle contact.
All four successful frame traces match the parent. In query order,
the initial strict and approximate imports respectively requested
19,248 bytes in 294 calls and 16,616 bytes in 261 calls on each
build. Reusing the field requested 8,296 bytes in 114 calls under
either policy. Counts exclude tracing and result assertions. Shared
scalar state can warm between policies. These observations compare
revisions within each case.

The six certified extruded L cuts retained the same non-timing
columns and requested 3,382,267 bytes in 19,426 calls. With other
jobs running, median paired step-time sums changed by +0.14% and
+0.23% over 120 and 240 alternating pairs. The development benchmark
gained 4,584 bytes of text and 4,088 bytes across sections. No
shipped image was measured. This downstream control cannot establish
the cost of arbitrary frame imports. At phase close, reassess the
cost of repeated tuple checks on deeper field chains.

### Recursive coefficient transport (28 December 2026)

Keep the [typed failures and retries](rustdoc-audit.md#recursive-coefficient-transport-28-december-2026).
On `e75cf2221`, refusing either of two 13-term rows hid the reason
a known coefficient map failed. After the fix, all twelve refusals
reach callers as storage failures. The six successful dispatch traces
match under strict and approximate policies.

With other builds stopped, the median paired time per completed map
increased 2.68–4.40% across six cases (60 alternating pairs of 200
maps each). The six-step extruded L benchmark increased 0.13% over
240 pairs with unchanged allocation totals of 3,382,267 bytes in
19,426 calls. This chain supplies a downstream control. The isolated
probe exercises the changed paths directly. Text grew 1,200 bytes
for the probe and 268 for the chain. Total section sizes changed by
zero and −4 bytes respectively. Both binaries are development targets.
No shipped size or general performance conclusion follows.

Revisit the cost with a shared tensor index calculation. Two
experimental index changes recovered some time on this repeated-axis
fixture. Check permutations, empty axis lists, padding and unequal
axis lengths before adopting either. Keep the work and storage checks.

### Squared speeds in joined fields (28 December 2026)

Keep [checked rebasing over selected sources](rustdoc-audit.md#squared-speeds-in-joined-fields-28-december-2026).
At `6fa61fe96` a refused remainder could publish the unreduced
field, decline a merge or report unavailable arithmetic. The three
callers now share one operation. It consumes the mapped speed
directly. For the 13-term target probe this removed four debug
allocation requests and 704 bytes under each policy. The merge
stayed at 837 requests and 41,496 bytes. Both comparisons include
copying the returned speed for inspection. Successful dispatch
traces matched. These counts do not measure peak memory.

On CPU 7 each optimized sample completed 200 joins after 20
warmups, embedded √2 into the field joined with ∛2 and verified
its sign and square. Across 60 alternating process pairs the
median paired changes for the padded first and second speeds
were +0.26% and +0.14% under STRICT and +0.23% and +0.18% under
APPROXIMATE_512. Retain the small measured cost for typed failure
and retry. This fixture does not bound a general tower.

All six extruded L cuts retained certified results, 3,382,267
allocated bytes and 19,426 calls per chain. On CPU 3 the median
sum of step times rose 0.79% in 120 alternating pairs during
builds and 0.40% in 240 subsequent pairs (19.59 to 19.67 ms).
The edited build was slower in 184 of the latter pairs. A separate
build with all four entry markers present completed the same cuts
without calling any of the changed operations. The slowdown in
this polygon control remains unexplained.
GNU text for the development benchmark fell from 19,111,362 to
19,106,954 bytes and rose from 7,617,482 to 7,617,602 for the
solver probe. Shipped sizes remain unmeasured. Revisit with
value transport and the earlier polygon slowdown.

### Radical input reductions (28 December 2026)

Keep [typed sign failures](rustdoc-audit.md#radical-input-reductions-28-december-2026).
Of 151 injected row failures, 15 terminated the parent process and
110 lost the storage reason. Copying and reducing each tensor before
the next input preserves the first failure and the original decision
order. The same 22 debug chord queries requested identical bytes and
allocation counts on both builds. This does not measure peak memory.

Each optimized CPU 7 sample checked 200 completed signs after 20
warmups. The positive root of x⁷ − 2 makes the 17-entry inputs reduce
to constants with seven stored coefficients. With 60 alternating
pairs after compilation, median paired time changes under STRICT
were −0.96% for one root, −1.34% for two and −1.56% given a projected
zero. Under APPROXIMATE_512 they were −1.23%, −0.39% and −1.73%.
An earlier 60 pairs during builds ranged from −1.47% to −0.29%.
These small differences on padded inputs establish no general speedup.

All six extruded L cuts retained their certified checks, outcomes,
3,382,267 allocated bytes and 19,426 calls per chain. Median summed
step time on CPU 3 moved from 35.72 to 34.84 ms for 120 alternating
pairs during builds and 21.81 to 21.68 ms for 240 pairs afterwards.
This comparison uses the immediately preceding revision. It cannot
resolve the earlier slowdown in the polygon control. GNU text fell
from 19,114,114 to 19,111,362 bytes for the development benchmark
and from 7,609,678 to 7,606,454 for the solver probe. Shipped size
remains unmeasured. Revisit when changing shared reduction interfaces.

### Chord sheet selection (28 December 2026)

Keep [checked chord selection](rustdoc-audit.md#chord-sheet-selection-28-december-2026).
Refusing a direct result, combined guide row, source copy or a
second candidate list aborted the parent process. Reusing the
ordered candidate list and assembling the frame once remove those
copies. The shared face test keeps the same strict refinement order.
All 30 captured result and dispatch records matched under the two
policies, including eight near-tangent contact queries.

On x86-64 Linux the warm debug probe with five fixed sources went
from 71,132 bytes in 1,445 allocation requests to 64,724 in 1,441
under either policy. The selected secant saved 2,232 requested bytes
and the two-speed conjugate filter saved 144. Totals include resizes.
Peak use is unmeasured. The five-source and unrestricted line results
retain capacity four instead of three for two visits. Revisit spare
capacity on large projections with few retained visits.

For six extruded L cuts, every step kept the same certified output
and checks. Each chain requested 3,382,267 bytes in 19,426 calls.
Median summed step time on CPU 3 moved from 19.82 to 20.06 ms in
120 alternating pairs during builds and 21.63 to 21.97 ms in 240
pairs afterwards. Rebuilding in the parent directory and
target gave 19.65 to 19.85 ms in 240 pairs and 21.66 to 21.90 ms
in another 240 with the original output filename length. A five-byte
change in filename length affected only starting live bytes on both
builds. This polygon workload measures downstream cost outside the
affected radical queries. Track the repeatable 1.03–1.56% increase
and profile the linked benchmark before assigning a cause.
Keep the resource fixes for correctness.
GNU text for the development benchmark moved from 19,119,338 to
19,114,114 bytes in both edited builds. Shipped size and
end-to-end radical throughput remain unmeasured.

### Dense enclosure failures (28 December 2026)

Keep [typed enclosure failures](rustdoc-audit.md#dense-enclosure-failures-28-december-2026)
and the single candidate row. On `e2b6db8cb` a refused five-root
copy aborted, and a refused source interval could still yield a
positive sign, a quotient or a crossing. A cancelled evaluation could
publish its bounds. These outcomes break the resource contract.

On x86-64 Linux, the debug five-source exclusion probe requested
24,368 and 24,192 bytes in 302 and 301 calls on the parent. Both
edited runs requested 18,056 bytes in 286 calls. The full certificate
and dispatch trace matched under both policies. These totals count
allocation requests, including resizes. They do not measure peak or
retained storage. The returned source vector can retain one spare
slot for the target.

Each optimized timing sample checked 500 enclosures after 50 warmups.
At x = 2 the sum of powers zero through eight is 511. Adding √4, √9
and their product gives 522. Median paired time changes for those two
queries were +3.27% and +1.84% on CPU 7 (100 alternating pairs), then
+1.60% and +1.01% on CPU 3 (200 pairs). A further 240 pairs on CPU 7
after the builds gave +1.78% and +1.02%. Track the repeated cost.
Profile source replay and interval publication before optimizing.
Preserve cancellation polling and the strict decision order.

For 120 alternating pairs of six extruded L cuts, median summed step
time went from 19.922 to 19.738 ms. Every certified step matched,
including 3,382,267 bytes requested in 19,426 calls per chain.
Text, data and BSS together grew four bytes for the chain benchmark
and 4,108 bytes for the enclosure probe. Shipped size is unmeasured.

### Tensor image replay (28 December 2026)

Keep the checked linear export, cancellation checks and typed source
replay. On `02c781a55`, a refused output row aborted the process,
a cancelled copy still produced an image, and valid but unresolved
point equations could be reported as invalid. The
[audit](rustdoc-audit.md#tensor-image-replay-28-december-2026)
also covers refused relation and interval buffers upstream of projection.

For y = x and y = x² at 2 and √2 on x86-64, eight debug probes matched
the parent’s completed reports, dispatch traces and allocation totals.
The tagged √2 case requested 40,304 bytes in 562 calls. Refining the
dense square requested 9,320 bytes in 222 calls. These are cumulative
requests in each measured call. They do not bound the scalar heap.

Two Criterion runs per build on CPU 10 covered four tensor images and
three tagged projections. Tagged opposite-conjugate cubic estimates
were 558–560 µs before and 560–562 µs after. The image of two cubic
conjugates varied from 311–317 µs to 314–342 µs. The second edited
estimate had a 321–370 µs interval. Padded sums of four roots ranged
from 4.25–4.46 ms before and 4.08–4.24 ms after. Other builds ran
concurrently. Certification benchmark text, data and BSS together
grew 4,096 bytes. Repeating the cubic case on CPU 7 in both orders
with 60 samples per run gave 305.74 and 322.70 µs before and 303.57
and 306.24 µs after. The slowdown did not repeat consistently.

Across 120 alternating pairs on CPU 3, the six certified extruded L
cuts matched at every step, including 3,382,267 requested bytes in
19,426 calls per chain. Median summed step time went from 20.126 to
19.919 ms. The benchmark grew 4,092 bytes. These development binaries
do not establish shipped size or resolve the earlier timing variation.

### Sampled tensor norms (28 December 2026)

On `43031255c` a refused workspace could abort the process and
cancellation after the initial charge could publish a tensor. The
[audit](rustdoc-audit.md#sampled-tensor-norms-28-december-2026)
covers failure and retry tests. Reuse the power table, fiber and
coordinates across a grid. Within each interpolation line, update
the falling factorial in place. Keep nominal powers for undecided
zeros. The grid size still grows with the product of the retained
extents. A single coefficient operation can delay cancellation.

Ten debug comparisons on x86-64 preserved completed reports and
dispatch traces. Allocations and requested bytes fell from 127 and
32,056 to 78 and 11,672 on the padded grid, and from 1,773 and
138,432 to 1,151 and 77,680 on the wide probe. These totals do
not measure peak memory.

In two Criterion runs per build on CPU 10, compact grid estimates
went from 16.05–16.17 to 15.41–15.79 µs, padded grid from 200.5–201.2
to 191.4–193.0 µs. Padded direct norms stayed near 23 µs. Direct
norms on compact input varied from 2.28 to 2.41 µs after the change,
against 2.38–2.39 µs before. The initial CPU 3 run during compilation
varied widely.

Six certified extruded L profile cuts kept the same shape, 19,426
allocations and 3,382,267 requested bytes. Median total times rose
from 19.61 to 19.88 ms on CPU 3 and 21.64 to 21.93 ms on CPU 10
(120 alternating pairs each). Rebuilding in the parent directory
gave a byte-identical edited executable and 21.72 to 22.00 ms on CPU
3. An instrumented run entered neither tensor elimination nor tagged
projection. The roughly 1.3% slowdown remains unexplained. Retain the
fixes for the process aborts and incorrect failure reports. Check
code layout and shipped consumers before drawing broader conclusions.
Combined text, data and BSS grew 20 bytes for the certification
executable and 16 for successive operations, both development targets.

### Resultant pair schedules (28 December 2026)

Keep one outcome with its evidence per pair. On `b283b750e` a refused
report vector aborted the process, and replacing a classified row
could leave an error counted as coprime. The
[audit](rustdoc-audit.md#resultant-pair-schedules-28-december-2026)
covers both failures and cancellation. A count query now scans the
current outcomes. Repeated queries cost linear time each. Callers
processing many pairs can accumulate statistics in their own pass.

On x86-64 the debug client measured 392 to 336 bytes per report slot.
Two pairs requested 3,776 to 3,664 bytes in 31 allocations, six pairs
6,720 to 6,384 bytes in 52 allocations. Empty batches requested none.
All three runs preserved the normalized proof fields and full dispatch
traces. The final Criterion workload includes all three summary counts
and checks them. In two runs per build on CPU 3, point estimates were
6.707–6.713 µs before and 6.674–6.775 µs after. Earlier timings omitted
the new summary scans and cannot establish equivalent cost.

The development certification executable grew 12,256 bytes in combined
text, data and BSS. The successive-operations executable shrank 12 bytes.
Its six certified extruded L profile steps kept the same output shape,
19,426 allocations and 3,382,267 requested bytes across 120 alternating
pairs. Median totals were 35.02 and 35.06 ms. This downstream check
does not call the scheduler. Revisit repeated queries on long schedules
and measure shipped consumers before drawing broader conclusions.

### Sylvester workspaces and signed minors (28 December 2026)

Keep checked elimination rows and borrowed pivots. On `d23c9e8fb`
the [allocation witnesses](rustdoc-audit.md#sylvester-workspaces-and-signed-minors-28-december-2026)
aborted before a caller could retry. Compare exact reports and full
dispatch snapshots before looking at allocation requests. Both matched
on four cases. In the debug client the cubic resultant went from
53 calls and 5,136 requested bytes to 49 and 4,176. The row-scaled
determinant went from 43 and 1,968 to 41 and 1,656. The common-factor
chain went from 12 and 1,520 to 11 and 1,472. A coprime chain stayed
at 15 and 2,240. These counts exclude tracing and input construction.

Two runs per build on CPU 3 gave Criterion point estimates of 0.957–1.596
to 0.819–0.951 µs for the small determinant and 3.103–3.158 to
2.737–2.803 µs for the resultant. The signed remainder chain overlapped
at 2.537–2.592 and 2.541–2.569 µs. The Hypersolve certification
development executable grew four bytes in combined text, data and BSS.

The successive-operations development executable shrank by 12,284
bytes on that measure. For 120 alternating pairs of extruded L profile
cuts, the six certified steps retained their shape, 19,426 calls and
3,382,267 requested bytes. Median totals went from 37.47 to 37.05 ms.
Concurrent builds and the spread between repeated runs limit timing
conclusions. Recheck larger systems, scalar payload costs and shipped
artifacts separately.

### Quotient norms and sampled images (28 December 2026)

Keep the [image corrections](rustdoc-audit.md#quotient-norms-and-sampled-images-28-december-2026).
Restoring one scale across all samples recovers a lost root on a
nonmonic source. A refused row now stops the image proof. Reuse one
remainder per multiplication matrix, overwrite the two enclosure
matrices during localization and reuse a relation row between samples.

Compared with `db1c37ca1`, the debug probe for three cached
selections of `1−t` at the two roots of `9t²−9t+2` used 157
calling-thread allocations for 12,713 bytes, down from 166 for
13,433 bytes. Three unbounded selections stayed at 150 for
9,720 bytes. Each of eight repeats under both policies agreed.
All four dispatch traces matched. These probes measure completed
ordinary selections. The previously incorrect sample has no
equivalent baseline for timing.

The development `successive_operations` executable grew by 4,104
bytes across text, data and BSS. All six certified extruded L cuts
preserved recorded mesh counts, 19,426 allocator calls and 3,382,267
requested bytes. Median totals rose from 32.71 to 33.10 ms over
60 alternating pairs and from 33.80 to 34.46 ms over 120 pairs.
The three-digit output suffix increased live bytes at entry by
one on both builds. With a fixed suffix width, 120 pairs on each
of two CPUs gave 33.16 to 33.47 ms and 19.59 to 19.66 ms. Revisit
these small increases on a quiet host. The probe had concurrent
work and establishes neither timing parity nor shipped size.

### Prepared rational maps (28 December 2026)

Keep the [ownership and cache changes](rustdoc-audit.md#prepared-rational-maps-28-december-2026).
A map takes three owned rows. A chart uses the source row as its
cache key. Refused isolation leaves the root inventory available for
retry. A different defining equation needs its own image proof.

Each debug query applied `1−t` at the two roots of `9t²−9t+2` and
again at the first root. All four dispatch traces matched `6eee49e00`.
Each of eight repetitions under each policy saved the following
calling-thread allocations through construction and selection.

| Path | Fewer requests | Fewer bytes |
| --- | ---: | ---: |
| Cached unit chart | 3 | 608 |
| Three unbounded images using borrowed rows | 9 | 864 |

The median of four Criterion slope estimates for a warm nonlinear
solver transform moved from 5.910 to 5.873 µs. Individual estimates
overlapped. The certification benchmark gained 12 bytes across
text, data and BSS combined. The development `successive_operations`
binary shrank by 4,096 bytes on that measure. The six certified steps
retained their output and allocation counters including 19,426 calls
and 3,382,267 bytes requested. Parent and revised median totals were
34.36 and 34.48 ms over 20 alternating pairs, 33.13 and 33.05 ms over
40 and 33.28 and 33.27 ms over 100. Concurrent work affected timings.
No general speed, peak memory or shipped size claim follows.

### Selector events (28 December 2026)

Keep the [selector changes](rustdoc-audit.md#selector-events-28-december-2026).
A failed event reservation now stops partitioning. A strict storage
failure survives a preview request. Borrowing the authored coefficients
removes two allocations per rational chart in both measured selectors.
All 14 dispatch traces matched `4bc89ff20`. The table covers eight
completed calls per case and policy on the calling thread.

| Certified result | Fewer requests per call | Fewer bytes per call |
| --- | ---: | ---: |
| `u = t²` with `t > 1/2`, including the excluded pair | 2 | 192 |
| Isolated square contact of `u = −(2t−1)²/(1+t)` | 2 | 240 |
| Crossing, free endpoint, coincident ranges, seam and transposed square graph | 0 | 0 |

The development `successive_operations` executable gained 1,412 text
and 2,784 BSS bytes and lost 112 data bytes. All six certified steps
kept their output and memory counters, including 19,426 allocation
calls and 3,382,267 requested bytes. Parent and edited median totals
were 33.08 and 33.35 ms over 20 alternating pairs, 32.97 and 33.23 ms
over 40, and 34.02 and 34.24 ms over 100. The edited totals were
0.62–0.80% higher under concurrent load. This change fixes a failure
contract. Shipped size, peak selector memory and general performance
remain unqualified.

### Parameter component ownership (28 December 2026)

Keep the [component changes](rustdoc-audit.md#parameter-component-ownership-28-december-2026).
An oriented overlap now has one fallible owner from mixed discovery
through replay. Splitting visits by branch at construction removes the
concatenation and split index. Extraction borrows the original equations
until it has a quotient. The dispatch counts matched `7d555132c` for
all five cases under both policies. The table shows the reduction in
requested allocations per completed debug query, repeated eight times
per case and policy.

| Certified output | Fewer calls | Fewer requested bytes |
| --- | ---: | ---: |
| Transverse crossing | 3 | 48 |
| Free parameter at an endpoint | 3 | 48 |
| Coincident unit ranges | 3 | 248 |
| Single turn seam | 0 | 0 |
| Extract, evaluate and transpose `u = t²`, then recover `t` | 15 | 1,712 |

The overlap trace lost one 216-byte request and two 16-byte requests.
The 208-byte final owner remains. This resolves the extra range copy in
[parallel intersection evidence](#parallel-intersection-evidence-28-december-2026).
The probe measures calling-thread traffic through materialization.

The development `successive_operations` binary shrank by 7,608 text,
232 data and 384 BSS bytes. All six steps retained their certified
output and memory counters including 19,426 calls and 3,382,267 requested
bytes. Parent and revised medians were 19.88 and 19.70 ms over 20
alternating pairs and 19.89 and 19.69 ms over 40 more under concurrent
load. Shipped size, per-query peak memory and speed remain unqualified.

### Parallel intersection evidence (28 December 2026)

Keep [parallel intersection evidence](rustdoc-audit.md#parallel-intersection-evidence-28-december-2026)
together. A point family can coexist with unresolved projections, and
an allocation refusal must reach the caller. Empty lists need no shared
owner. The mixed kernel copies a nonempty candidate overlap into a
fallibly allocated result slice. Revisit that copy when the candidate
system itself uses fallible storage.

Against `ba16910ae`, the eight dispatch snapshots matched. Each change
below held for all eight debug materializations per policy. Positive
values mean extra allocation traffic on the calling thread.

| Certified output | Change in calls | Change in requested bytes |
| --- | ---: | ---: |
| Transverse crossing | −1 | −24 |
| Constant partner at the endpoint | −3 | −48 |
| Coincident unit ranges | −2 | +160 |
| Closed turn seam | −1 | −24 |

The development `successive_operations` binary grew by 20,572 text
bytes, with data down 24 and BSS down 72. Its six certified steps
retained their output and memory counters, including 19,426 calls
and 3,382,267 requested bytes. The parent and revised median totals
were 20.03 and 19.94 ms in 20 alternating pairs, then 20.02 and
19.97 ms in 40 more under concurrent load. These observations do
not establish a speed change, a peak bound for the individual queries
or the impact on shipped binaries.

### Parallel contact replay (28 December 2026)

Keep the [contact replay changes](rustdoc-audit.md#parallel-contact-replay-28-december-2026).
Preserving a storage refusal avoids starting another geometric proof.
Clip the support list in place, retain seam aliases without a temporary
list and use the existing fallible turn numerator. Against `7df478572`
all ten dispatch traces matched. Each row gives the reduction per
completed query across eight debug repetitions under each policy.

| Certified output | Fewer allocation calls | Fewer requested bytes |
| --- | ---: | ---: |
| Both arch crossings | 2 | 194 |
| Later crossing only | 2 | 194 |
| Authored span and incident ray | 2 | 58 |
| Retained circle endpoint | 1 | 16 |
| Closed secant and seam alias | 6 | 676 |

The probe counts the calling thread through materialization. Validation
and tracing run outside the measurement. The counts establish neither
peak usage nor speed. Recheck the cost of retaining spare capacity when
clipping long lists. The two-hit test gives no bound for that case.

GNU text of the development chain grew from 19,092,014 to 19,110,834
bytes. Data fell from 401,880 to 401,864 bytes and BSS from 4,984 to
2,552. All six extruded L steps matched on reported geometry,
certification, allocation traffic (19,426 calls and 3,382,267 bytes),
live bytes and peak growth. Median totals were 35.65 and 35.73 ms in
20 alternating pairs and 35.71 and 35.82 ms in 40 more (+0.22% and
+0.29%). Earlier builds before the ray fix measured +1.09% and +1.12%.
These controls ran under concurrent load. Revisit code growth when
measuring shipped callers.

### Chord contact lists (28 December 2026)

Keep the [fallible contact lists and coefficient lifts](rustdoc-audit.md#chord-contact-lists-28-december-2026).
A reservation failure must reach the caller even when it interrupts
an optional monotonicity proof. Moving coefficients directly into the
field row also avoids building two temporary real polynomials.

Against `7c2d7795f`, each of eight debug queries per policy on the
extended chart saved two allocation requests and 336 requested bytes.
The last seven went from 817 calls and 56,210 bytes to 815 and 55,874.
Unit-chart counts matched throughout (191 calls and 8,630 bytes after
the first sample). Both roots, points, signs, certification and all
four dispatch traces matched. The probe counted the calling thread
through result materialization. It measures neither peak nor speed.

GNU text for the development chain grew from 19,079,742 to 19,092,014
bytes, data from 401,696 to 401,880 and BSS fell from 5,152 to 4,984.
Across six steps, reported geometry, certification, allocation requests
(19,426 calls and 3,382,267 bytes), live bytes and peak growth matched.
Medians under concurrent load were 37.14 and 37.25 ms in 20 alternating
pairs and 36.02 and 36.05 ms in 40 more (+0.29% and +0.09%). Recheck
size as other callers adopt the lift. This control does not establish
a speed change or a shipped binary cost.

### Analytic parallel crossings (28 December 2026)

Keep the [independent tangent evidence](rustdoc-audit.md#analytic-parallel-crossings-28-december-2026).
A line contact can carry the sign already computed by the parallel
solver, including zero for a crossing. This saves the Boolean caller
from repeating the tangent proof and prevents a false transverse
certificate. A supplied crossing without derivative evidence leaves
the sign absent. The solver borrows the optional known parameter.
Root, kind and contact lists can now report storage refusal. Revisit
sharing the dot sign too if repeated same-side proofs are costly.

Against `80941b598`, development chain text went from 19,081,066
to 19,079,742 bytes. GNU data was unchanged and BSS grew from 3,808
to 5,152 bytes. All six steps of the extruded L profile matched in
certification, reported geometry, allocation traffic, calls, live
bytes and peak growth. Medians were 19.47 and 19.55 ms in 20
alternating pairs and 19.43 and 19.51 ms in 40 more (+0.41% and
+0.42%). Other checks ran concurrently. This polygon control does
not measure the analytic contact path or establish a speed change.

### Tangents at odd crossings (28 December 2026)

Keep the separate [derivative proof](rustdoc-audit.md#recursive-coefficient-lifts-28-december-2026).
A triple root formerly supplied a false transversality certificate.
Even contacts and crossings of degree at most two use the existing
evidence. Higher-degree crossings share one derivative per line
query. The new proof needs temporary real coefficients and can
report unavailable storage. Reconsider sharing the signed polynomial
with root isolation if high-degree workloads warrant it.

The combined build retained the same four dispatch traces as
`beca2d42b`. GNU text in the development chain client reached
19,081,066 bytes. A first comparison found four extra live bytes
before each step. Holding the executable fixed and adding four
characters to the raw output path reproduced all four bytes.
Changing just the executable name did not affect the measurement.

With equal-length output paths, all six steps matched in geometry,
certification, allocation counts, traffic, live bytes and peak growth.
Median parent and combined times were 19.50 and 19.42 ms over
20 alternating pairs and 19.51 and 19.39 ms over 40 more.
Compare within each run only. Background load varied between
runs and the polygon control cannot measure tangent proof cost.

### Recursive polynomial storage (28 December 2026)

Keep the [fallible coefficient rows and Bernstein controls](rustdoc-audit.md#recursive-polynomial-storage-and-sign-proofs-28-december-2026).
The regression cases used to abort on allocator refusal. Arithmetic
still visits pairs in the original order. An owned term now absorbs
its scale in place. The chord system can move the X tangent into the
Y chart after its last use.

On CPU 3, 20 alternating pairs of optimized clients checked exact
coefficients and field identity. Warm allocator traffic per call
includes the result. Peak growth measures live requested bytes above
the batch entry value. First calls are recorded separately and can
share process state with earlier cases. Counts repeated across pairs.

| Operation | Allocations | Requested bytes | Peak growth (bytes) | Median warm time (µs) |
| --- | ---: | ---: | ---: | ---: |
| Six-term square | 231 → 229 | 18,848 → 18,712 | 5,608 → 5,568 | 28.447 → 28.464 |
| Padded difference | 86 → 86 | 7,976 → 7,976 | 3,336 → 3,336 | 11.515 → 11.630 |
| Eleven unit products | 3 → 1 | 224 → 88 | 192 → 88 | 0.810 → 0.702 |
| Pullback of x²+y² | 207 → 205 | 17,000 → 16,808 | 4,680 → 4,568 | 25.613 → 25.839 |
| Positive factor projection | 8 → 8 | 984 → 984 | 808 → 808 | 1.883 → 1.886 |

The six-step extruded L profile agreed on certified outputs, shape
and allocation counters. During concurrent builds, 20 paired runs
gave median summed step times of 33.875 and 35.549 ms. After compilation,
40 more pairs gave 19.577 and 19.560 ms. Each run allocated 3,382,267
bytes across 19,426 calls over the six steps. Nine fiber cases matched
on output across 16 pairs. The sum of median times for 32 iterations
per case moved from 78.60 to 78.29 ms. The samples include other
activity on the host and do not establish a general timing change.

GNU text fell by 724 bytes in the row client and grew by 4,280 in
`successive_operations`. The matching row and composition symbols
in the client fell from 15,872 to 14,938 bytes including local
instances, while global text symbols in that set grew from 12,345
to 12,859 bytes. These development clients do not establish shipped
image size. Recheck larger nested products when field reduction
starts returning its own storage and division diagnostics.

### Shared quadratic zero proofs (28 December 2026)

Keep the [shared sibling traversal](rustdoc-audit.md#shared-quadratic-zeros-and-enclosure-work-28-december-2026).
A stored zero at depth 22 has 23 distinct values and 4,194,304 paths
to the base. The structural query now needs four scalar zero checks
for this rank-zero base. Each independent copy still requires its own
proof. The stored-rational test makes no scalar zero-status queries.
The successful proof reuses only an identical sibling. Distinct
branches that share deeper descendants may still repeat work.

On CPU 3, 12 alternating release pairs checked the result and counted
allocator traffic around each predicate. Neither predicate allocated
in either build. At depth 22 the cold stored and structural medians
went from 49.02 and 66.29 ms to below 1 µs each. Warm medians also
fell below 1 µs. These short final samples establish no precise ratio.
The work-count regression uses both policies and depths 1 through 22.

Seven field embeddings under both policies preserved complete traces,
exact identities, certainty, allocation traffic and peak growth.
In 24 longer alternating pairs the native two-speed case rose from
5.01 to 5.09 µs under strict policy and 4.99 to 5.11 µs with the
approximate terminal permitted. It uses no extension. The other six
medians fell under each policy. Reject the inline variant tested in
16 more rounds. It increased the long probe's GNU text by 1,872 bytes
over the retained version and slowed both four-level matches.
Revisit the native case when changing speed scaling or generator creation.

The six-step extruded L profile in `successive_operations` matched on
every certified row, size and allocation counter across 20 alternating
pairs. Median summed step time moved from 19.78 to 19.85 ms. Nine
algebraic fiber cases matched on outputs and the sum of the median
32-iteration times moved from 78.78 to 78.82 ms in 16 pairs.
GNU text changed by +96 bytes for the isolated zero client, +64 for
the embedding client, +368 for the operation chain and −4, +164 and
+12 for the fiber, dispatch and certification benchmarks respectively.
The two zero methods and their traversal instances grew by 22 bytes
in the zero client and chain. These are development artifacts. No
shipped-image measurement or general speedup is claimed.

### Collinear run storage (23 December 2026)

Keep the [checked open and cyclic run tables](rustdoc-audit.md#collinear-run-storage-23-december-2026).
The cyclic buffer now has one slot per surviving run. All ten
case and policy combinations reproduced the expected segments,
certification and complete dispatch traces. The 30 paired allocation
samples agreed on calls. For the five-edge and 259-edge contours,
requested, peak and retained bytes each fell by 48 and 12,240
respectively. Both outputs keep four directed sides. Open runs
and reverse cancellation had unchanged allocation measurements.

On CPU 13 over 20 alternating pairs, sums of per-policy median
times rose by 0.26–0.67% for open and cyclic merging and 1.62%
for reverse cancellation. The linked allocation probe lost 260
bytes of GNU text. In the root `successive_operations` extruded L
profile chain, two runs per build agreed on geometry summaries,
allocator calls and rounded memory. The six certified steps totaled
21.7 and 21.3 ms before, 21.5 and 21.3 ms after. Linked benchmark
text fell by 11,272 bytes. These are development binaries.

Relative to `f65271fda`, combining both changes reproduced all
14 HyperBREP archive, volume, certainty and trace results. A split
requested 848 fewer bytes and touching or overlapping unions each
requested 816 fewer bytes. Of these savings, 768 bytes per case
came after the preceding HyperBREP change. No other case changed
its requested bytes relative to that change.

With most other work complete, 20 alternating pairs on CPU 19
gave combined increases of 0.97% for split, 1.09% for touching,
0.13% for a gap, 1.49% for overlap, 0.97% for cylinder, 0.86%
for cone and 0.20% for prism. The earlier run during other checks
ranged from −0.02% to +1.70%. These paired timings do not isolate
the cost of the planar changes. Recheck both the open stack and
the sweep callers when the solver storage paths change.

### Clipped sweep storage (23 December 2026)

Keep the [checked section and component storage](rustdoc-audit.md#clipped-sweep-storage-23-december-2026).
A failed reservation can now stop a cut or reunion before any
partial model escapes. The shared import loop consumes each source
in order and accepts fixed pairs without an extra heap table.

Against `f65271fda`, all seven operations gave identical archive
bytes, exact volumes, certified results and complete dispatch traces
under both policies. Reimport reproduced the bytes. All 128 kernel
checksum rows matched. Each row below reports a change per completed
operation, identical across six allocation samples. Calls include
growth. Retained requested bytes were unchanged.

| Fixture | Calls | Bytes requested | Peak growth in bytes |
| --- | ---: | ---: | ---: |
| Split a perforated sweep | −1 | −80 | −32 |
| Touching or overlapping sweep union | 0 | −48 | 0 |
| Separated sweep union | −1 | −80 | 0 |
| Prism difference | 0 | 0 | 0 |
| Cylinder difference | −1 | −32 | 0 |
| Cone frustum difference | −1 | −32 | −32 |

In 12 rotating rounds on CPU 19 the split, touching union and
overlap took 1.54–1.77% longer with the shared loop, 4.63–5.52%
longer with a generic loop per iterator type and 6.61–7.25% longer
with heap pairs. These are sums of per-policy medians, four
operations per sample. The subsequent 16-pair and 20-pair runs
overlapped compilation and disagreed even on the sign for the split.
After compilation and most integration tests finished, 20 alternating
pairs on CPU 19 still showed increases of 2.03% for split, 1.86%
for touching, 1.01% for a gap, 2.65% for overlap, 1.90% for cylinder,
1.65% for cone and 0.85% for prism. The timing cost remains open.

GNU text in the linked allocation probe grew by 36,780 bytes.
Distinct linked text attributed to HyperBREP grew by 28,201–28,733
bytes across the allocation, timing and kernel probes. These are
development binaries. Recheck sweep and curved primitive timing
and import code size after changes to assembly or compiler layout.
Retain the explicit refusal paths in future comparisons.

### Sweep interval storage (23 December 2026)

Keep the [shared wall proof and checked connector tables](rustdoc-audit.md#sweep-interval-storage-23-december-2026).
The storage checks cover direct shell recognition and reconstruction
on load. A branch or disconnected cycle defeats a connector match.
Storage refusal propagates as an error. The chart scan borrows
endpoints, preserves comparison order and needs no visit table for
a single interval.

Against `5cacc89ef`, the five unit-square sweeps, one cylinder and
one three-section loft gave identical archives, exact volumes,
certification and dispatch traces for construction and validation
under both policies. All 128 kernel checksum rows matched. Each of
six allocation samples per case and operation gave the following
change in requests, including growth. Neither peak nor retained
requested bytes changed.

| Fixture | Calls | Bytes |
| --- | ---: | ---: |
| Dipping, affine, weighted or quartic sweep | −52 | −8,056 |
| Radius-two cylinder | −72 | −24,624 |
| Stationary straight sweep or mixed loft | 0 | 0 |

For each case sum the four median operation times by stage and
policy. On CPU 19 twelve alternating pairs of four operations gave
16–27% shorter sweep times, including 24% on the unchanged straight
path. A repeat on CPU 23 with 24 pairs and reversed initial order
gave only 0.14–1.42% shorter times. In 24 pairs of 16 operations
the cylinder changed by −0.02% and the loft by +0.54%.

A separate executable timed the first operation and then 32 more
in each process. Eight pairs on CPU 22 and twelve on CPU 23 gave
7.08–9.40% longer first calls. Creating byte-identical copies in
reverse order on tmpfs and repeating twelve pairs on CPU 23 gave
10.69–12.27% shorter first calls. Subsequent calls were 0.31–1.73%
shorter across those runs. The kernel curved sweep and moving taper
took 842–846 and 693–694 µs against 853–857 and 700–709 µs. The
linear sweep took 781–783 against 768–774 µs. Compilation and
tests ran concurrently. No reliable startup or general speed claim
follows from these development measurements.

GNU text fell by 3,620–21,084 bytes in the kernel and four probes
listed in `end-sizes.log`. Text at distinct addresses identified
by HyperBREP symbol names grew by 10,495–22,373 bytes. The latter
excludes inlined and stripped code without matching names. Recheck
cold latency, split walls, larger cap groups and linked client size
at the next release.

### Sweep frame storage (23 December 2026)

Keep the [sweep progress and frame checks](rustdoc-audit.md#sweep-frame-storage-23-december-2026).
A refused array now gives a typed failure. Reuse one numerator buffer
and borrow the connector curves and tensor walls during admission.

Measured against `e28c5473b` with Rust 1.95.0 on Linux x86-64 in
release mode with all HyperBREP features. A unit square follows a
cubic with a dipping control polygon, a straight cubic with an
isolated stop, a weighted quadratic, a quadratic with affine height
or a moving frame with quartic area. Each delta held across three
warm samples under each ambient policy.

| Sweep | Build requests | Build bytes | Replay requests | Replay bytes |
| --- | ---: | ---: | ---: | ---: |
| Dipping | −170 | −30,880 | −169 | −30,640 |
| Stationary | −42 | −11,104 | −40 | −10,624 |
| Weighted, affine or quartic | −136 | −22,816 | −136 | −22,816 |

The allocator counts requested sizes including growth. Peak and
retained live bytes relative to each entry baseline were unchanged.
Measurements end with the returned model alive and exclude stack,
allocator overhead and subsequent validation queries. All 20
comparisons matched byte for byte on archives, exact volumes,
certification and dispatch. All 128 kernel checksum rows agreed.

The timing probes use the system allocator. For each case sum the
median times across both stages and policies. Twelve alternating
pairs of four operations on CPU 19 gave increases from 0.04% to 2.19%.
Eight alternating pairs on CPU 22 used fresh processes. First-call
changes ranged from −1.11% to +2.18%. Subsequent 32-call samples
fell by 1.03% to 3.16%. The kernel's curved sweep took 851–859 µs
against 870 µs and its moving taper 701–702 µs against 709–714 µs
in two runs each. Compilation and tests ran concurrently. No general
latency improvement follows.

GNU text grew by 5,232 bytes in the allocation probe, 3,816 in the
short timing probe, 4,600 in the fresh-process probe and 1,284 in
the kernel benchmark. Text identified by linked HyperBREP symbol
names grew by 2,792–3,307 bytes. That measure misses stripped and
inlined code without matching names. These development executables
measure the cost of the added failure paths together with the
simplification. Recheck with higher degrees, split connectors and
linked clients at the next release.

### Tensor lattice storage (23 December 2026)

Keep the [shared tensor grid check](rustdoc-audit.md#tensor-lattice-storage-23-december-2026).
Borrowing controls and weights avoids exporting the entire net for each
carrier test. Check storage for each row and column coordinate array.

Measured the change from `016974aa7` on Linux x86-64 with Rust 1.95.0,
release mode and all HyperBREP features. Each area query used two rows,
unit or nonuniform rank-one weights and an original or reloaded sheet.
The differences below held in all 12 paired observations per shape
and weight choice across both policies. Two spline cases had varying
absolute allocation counts. The paired differences stayed fixed.

| Surface | Columns | Requests | Requested bytes | Peak live bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Bézier | 3 | −36 | −7,632 | −1,392 | 0 |
| Bézier | 8 | −37 | −19,296 | −3,264 | 0 |
| NURBS | 3 | −48 | −10,512 | −1,872 | 0 |
| NURBS | 8 | −49 | −25,056 | −4,224 | 0 |

Counts include growth. Peak and retained bytes are changes from
live requested storage at query entry, through return with the exact
area alive. They exclude fixture construction, replay, serialization,
allocator overhead and stack. The 32 outputs matched byte for byte on
JSON, certainty, area and complete dispatch traces.

Twelve alternating pairs on CPU 19 used 128 calls per timing sample
with the system allocator. For each shape and weight choice the sum
of median times across policies and origins fell by 28.18% to 47.31%.
Two kernel runs per revision put the paired separable area query at
38.33–38.62 µs against 54.94–95.25 µs. Cap revalidation and measurement
took 472.79–476.49 µs against 471.73–477.16 µs. Concurrent builds and
tests limit interpretation. Recheck at the next release with multispan
grids and partial trims.

All 128 kernel checksums, seven selected archive checksums and four
prism receipts agreed. GNU text fell by 19,280 bytes in each area
probe, 18,116 in the kernel benchmark, 22,168 in the archive benchmark
and 17,688 in the prism benchmark. Linked text attributed by symbol
name to HyperBREP fell by 4,977–6,702 bytes across these development
executables. This attribution excludes inlined code without a matching
symbol. No shipped binary size or general speed claim follows.

### Revolution proof storage (23 December 2026)

Keep the [checked revolution tables](rustdoc-audit.md#revolution-proof-storage-23-december-2026)
for typed refusal during construction and replay. Sort surface IDs with
their original positions once. Reuse that order for retained charts.
Four native angular quarters need one byte of coverage per meridian
interval. The more general retained grid keeps its rectangle sweep.

With Rust 1.95.0 on Linux x86-64, compare `ea512c244` and the checked
implementation in release mode with all HyperBREP features. Each row
shows the change per operation. The deltas held across three warm
samples each for build and reload under both ambient policies.

| Profile | Requests | Requested bytes | Peak live bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Retained normal parallel | −10 | −544 | −160 | 0 |
| Quadratic spline | −9 | −1,364 | −8 | −8 |
| Rectangle | −8 | −1,068 | 0 | 0 |
| Rectangle with one cavity | −48 | −6,408 | −80 | 0 |
| Rectangle with two cavities | −72 | −9,612 | −80 | 0 |
| Rectangle with five cavities | −144 | −19,224 | −80 | 0 |

The allocator counts requested layouts including growth. Peak and
retention use the live baseline before each operation and exclude
allocator overhead, stack, fixture setup and later serialization.
The 24 paired outputs agreed byte for byte on native archives,
certification, dispatch traces and measurement outcomes. Both builds
reported unsupported volume for the retained parallel.

Twelve alternating pairs on CPU 19 used the system allocator and
four operations per sample. For each profile, summing median times
for both stages and both policies gave changes of −0.65% to −0.45%.
In two runs of the broader kernel benchmark per revision the coaxial
cavity timings were slightly higher, 9.06–9.12 ms against 8.94–8.97 ms.
Concurrent tests and builds limit interpretation. No speedup claim.
All 128 checksum observations agreed. GNU text decreased by 11,408
bytes in the allocation probe, 10,684 in the timing probe and 3,588
in the kernel benchmark. These are development executables. Recheck
at the next release with many planar caps and large retained grids.

### Bivariate sign replay (23 December 2026)

Keep the [fallible sign and remainder paths](rustdoc-audit.md#bivariate-sign-replay-23-december-2026).
On independent positive roots x² = y³ = 1/2, the full pivot row
of (2x²−1)(1+y) now needs no copy. Its warm release query saved
one 96-byte request compared with `522d80ada`. A short pivot row
still needs padding. Each test ran the same sequence of queries
on the same roots in each build, with STRICT before APPROXIMATE_512.

| Query | STRICT requests | STRICT bytes | APPROXIMATE_512 requests | APPROXIMATE_512 bytes |
| --- | ---: | ---: | ---: | ---: |
| Full pivot row | 1,364 → 1,363 | 89,588 → 89,492 | 1,319 → 1,318 | 84,980 → 84,884 |
| Padded pivot row | 1,333 | 87,956 | 1,333 | 87,956 |
| Two remainders | 2,011 | 128,664 | 1,996 | 126,744 |
| First axis | 1,053 | 64,876 | 1,052 | 64,700 |
| Second axis | 1,382 | 80,696 | 1,382 | 80,696 |
| Diagonal x − x | 865 | 54,824 | 865 | 54,824 |

Each sign was certified zero. All twelve dispatch snapshots matched.
These are per-thread request counts from the existing test allocator.
Shared state can differ between successive policies. Separately, the
public cubic crossing, cubic loop, line crossing and both disk offset
directions preserved recorded outputs, traces and heap measurements.
Every line allocation refusal recovered on retry in each policy
and build.

GNU size totals for linked development probes changed from 15,794,604
to 15,794,592 bytes for cubics, 15,741,344 to 15,741,348 for lines
and 19,120,852 to 19,129,028 for disks. Revisit row padding and
transpose storage on larger grids. Shipped sizes, elapsed time and
peak live storage for the private sign queries remain unmeasured.

### Rational tangent certificates (23 December 2026)

Keep the [strict determinant check](rustdoc-audit.md#rational-tangent-certificates-23-december-2026).
The parent `56b0cb8a9` falsely certified a crossing for a tangent
quartic. Under both policies the corrected report retains zero.
For the independent crossing (t², t³) against (u², 1 − u³),
2t³ = 1 gives determinant −12t³ = −6. Only the negative sign
changed in that report. The extra proof changed 12 of 53 dispatch
paths, including exact rational multiplication from 200 to 476
calls. The archived trace assertions cover both policies.

| Warm release query | Requests | Requested bytes | Extra peak bytes | Net live bytes |
| --- | ---: | ---: | ---: | ---: |
| Cubic crossing | 2,273 → 2,295 | 145,910 → 151,062 | 30,298 → 32,538 | 27,320 → 27,144 |
| Cubic loop | 644 | 37,892 | 5,880 | 2,176 |
| Rational line crossing | 12 | 2,624 | 2,096 | 560 |

The cubic probe gained 23 requests and lost one 176-byte request.
Denying each new request in isolation returned `StorageUnavailable`
for the rational pair. All 46 retries recovered the certified
report. The loop, line and two disk controls preserved their
recorded outputs, traces and heap counts. All 12 line requests
recovered on retry in each build and policy.

GNU size totals for the linked development probes grew from
15,786,392 to 15,794,604 bytes for cubics, 15,733,148 to 15,741,344
for lines and 19,112,644 to 19,120,852 for disks. Revisit numerator
reuse for repeated projections. Shipped sizes, elapsed time and
costs on higher-degree inputs remain unmeasured.

### Rational projection replay (23 December 2026)

Keep fallible fixed projections, borrowed reports, symmetric root
reuse and [qualified endpoint admission](rustdoc-audit.md#rational-projection-replay-23-december-2026).
Compared with `4f13ad57a` under both policies, the completed release
queries gave the following allocator counts. Single values were unchanged.

| Warm query | Requests | Requested bytes | Extra peak bytes | Net live bytes |
| --- | ---: | ---: | ---: | ---: |
| Cubics (t², t³) and (u², 1 − u³) | 2,271 → 2,273 | 145,798 → 145,910 | 30,282 → 30,298 | 27,320 |
| Cubic loop at 1/4 and 3/4 | 645 → 644 | 37,988 → 37,892 | 5,976 → 5,880 | 2,176 |
| Rational line crossing | 12 | 2,624 | 2,096 | 560 |

The cubic pair adds two 56-byte requests. Refusing either returns
`StorageUnavailable` with both families. Each retry and all 12
line-crossing retries recovered the complete certified report.
Report bytes and dispatch traces matched. Both disk offset directions
preserved SVG bytes, dispatch traces and measured heap counts.

GNU size totals for the development clients changed from 15,790,488
to 15,786,392 bytes for cubics, 15,741,340 to 15,733,148 for lines
and 19,116,736 to 19,112,644 for disks. Revisit fixed-array transfer
on larger span tables. Elapsed time and shipped sizes remain unmeasured.

### Intersection report storage (23 December 2026)

Keep fallible report and topology construction. In the
[allocation sweep](rustdoc-audit.md#intersection-report-storage-23-december-2026)
a warmed rational crossing recovered from every single refusal under
both policies. On `ab638a8ff` 15 of 17 refusals aborted per policy.
Moving the evidence vectors into one shared owner avoids copying
each into a separate shared slice.

| Completed release query | Requests | Requested bytes | Extra peak bytes | Net live bytes |
| --- | ---: | ---: | ---: | ---: |
| Crossing, either policy | 17 → 12 | 6,112 → 2,624 | 4,160 → 2,096 | 584 → 560 |
| Radius-two disk +1, either | 834 | 84,540 | 19,098 | 16,440 |
| Disk −1, strict | 20,217 → 20,037 | 1,917,280 → 1,904,832 | 225,408 → 224,640 | 83,704 |
| Disk −1, approximate policy | 20,604 → 20,424 | 1,948,912 → 1,936,464 | 212,904 → 212,136 | 84,208 |

Single values were unchanged. The development crossing client grew
from 15,704,476 to 15,741,340 bytes and the disk client from
19,075,784 to 19,116,736 (GNU size, text + data + bss). No elapsed
time or shipped image claim. Recheck retained vector capacity on
larger overlap and path workloads at the next review.

### Rational contact storage (23 December 2026)

[Contact publication and retry](rustdoc-audit.md#rational-contact-storage-23-december-2026)
replace the abort on a refused shared contact with a typed blocker.
The paired release clients compare `6acadf99a` with the repaired
code under both policies. Each completed crossing used 17 allocation
requests and retained 584 bytes. Replacing the two-count owner with
a single strong count reduced the contact request from 136 to 128
bytes, total requested bytes from 6,120 to 6,112 and peak live growth
from 4,168 to 4,160 bytes. The failed attempt retained zero bytes.
The meter counts requested heap sizes and excludes allocator metadata
and stack space.

Crossing reports and dispatch traces agreed. Radius-two disk offsets
at +1 and −1 preserved dispatch traces, SVG bytes and all four heap
measurements from the preceding entry. Reimport and further offset
checks passed on each result. Development client text, data and BSS
together fell from 15,712,672 to 15,704,476 bytes for the crossing
and from 19,088,076 to 19,075,784 for the disk. These probes leave
elapsed time, shipped size and longer batch workloads unmeasured.
Revisit outer result ownership and incomplete replay at the next review.

### Retained circle incidence (23 December 2026)

Keep the [complete visit and refusal checks](rustdoc-audit.md#retained-circle-incidence-23-december-2026).
Against `b53b2dedf`, the first squared-distance guard added 36
exact rational product sums on strict disk erosion. Reusing immediate
coordinate signs or exact rational inequality before that guard restored
the original dispatch counts. Final traces matched on all four point
queries and both disk offsets under both policies. Disk SVG bytes agreed.
Reimport preserved the bytes, and the original and reloaded regions
passed membership checks before and after another offset.

Warm release probes count calls, requested bytes, peak live growth and
retained bytes on the same inputs. The meter excludes allocator overhead
and stack space.

| Query | Calls | Requested bytes | Peak growth | Retained |
| --- | ---: | ---: | ---: | ---: |
| Quarter-circle start or end | 2 → 1 | 96 → 48 | 96 → 48 | 0 |
| Quarter-circle (3/5,4/5) | 6 → 5 | 392 → 344 | 344 → 296 | 176 |
| Outside sweep (−1,0) | 0 | 0 | 0 | 0 |
| Radius-two disk +1 | 834 | 84,540 | 19,098 | 16,440 |
| Disk −1, strict | 20,221 → 20,217 | 1,917,568 → 1,917,280 | 225,408 | 83,704 |
| Disk −1, approximate 512 | 20,608 → 20,604 | 1,949,200 → 1,948,912 | 212,904 | 84,208 |

Development text, data and BSS together grew from 15,339,932 to
15,352,208 bytes for membership and from 19,083,968 to 19,088,076
for disk replay. Shipped size and elapsed performance remain unmeasured.
Revisit the shared contact and cache allocations at the next review.

### Circular chart storage (23 December 2026)

**Keep for recoverable failure.** The [chart constructors](rustdoc-audit.md#circular-chart-storage-23-december-2026)
reported storage refusal and retried in 64 chart cases and 72 disk
offset cases that aborted on `5c9e1459c`. Both policies preserved
dispatch traces, disk SVG bytes, point locations and the next offset
after replay. A full circle released all temporary storage at each
of 11 refusals across 256 repetitions per request. A clone could
then retry and outlive the original.

On Linux x86-64 the point, circle and equation allocations each shrank
by eight bytes. The chart measurements use a fresh arc with warmed
small scalars. Counts include replacements. Peak is requested heap
above entry and retained is the net increase at return, both in bytes.

| Operation | Requests | Requested bytes | Peak | Retained |
| --- | ---: | ---: | ---: | ---: |
| Quarter turn | 5 | 808 → 784 | 808 → 784 | 792 → 768 |
| Semicircle | 7 | 1,328 → 1,288 | 1,328 → 1,288 | 1,304 → 1,264 |
| Three quarters | 9 | 1,848 → 1,792 | 1,848 → 1,792 | 1,816 → 1,760 |
| Full circle | 11 | 2,368 → 2,296 | 2,368 → 2,296 | 2,328 → 2,256 |
| Disk +1, both policies | 834 | 84,732 → 84,540 | 19,258 → 19,098 | 16,600 → 16,440 |
| Disk −1, strict | 20,221 | 1,942,664 → 1,917,568 | 228,288 → 225,408 | 83,864 → 83,704 |
| Disk −1, approximate 512 | 20,608 | 1,977,432 → 1,949,200 | 215,528 → 212,904 | 84,368 → 84,208 |

The arc benchmark agreed on checksums. For 12 alternating pairs on
CPU 4 with 301 iterations, median cold promotion of 64 semicircles
went from 745.796 to 741.436 µs and sparse intersection from 193.363
to 185.157 µs. Region containment on 64 touching disks (128 semicircles)
slowed from 2,381.615 to 2,504.089 µs. The chain-only run measured
+3.28% and eight shorter pairs on CPU 13 measured +4.27%. Recheck
containment and the 6.193 → 6.384 ns structural facts replay at the
next review. Recovery takes priority over these costs.

A separate metered containment probe matched traces at one, eight and
64 disks under both policies. At 64 disks, 10,593 requests used 996,760
→ 940,760 bytes, with peak 2,264 → 2,152 and zero retained. This probe
did not reproduce the timing increase. Its instrumentation and client
differ. The cause remains open.

Development text, data and BSS totals changed from 4,386,372 to
4,398,644 bytes for the chart probe, 19,022,524 to 19,083,968 for
the disk probe and 17,106,803 to 17,160,055 for the benchmark.
Shipped size remains unmeasured here.

### Rational shared storage (23 December 2026)

**Keep for recoverable failure.** The [rational span and lineage owners](rustdoc-audit.md#rational-shared-storage-23-december-2026)
now let callers report refused storage and retry all eight disk cases
that aborted on `e634b4a2a`. This capability takes priority over the
cold evaluation regression below. Recheck that cost at the next review.

On Linux x86-64, release traces, native SVG bytes, classifications and
the next offset after replay agreed. Request counts for the first round
offset stayed fixed. Each owner shrank by eight bytes (eight of each
on dilation and 366 of each on erosion). Peak is requested heap above
entry and retained is the net increase on return, both in bytes.

| Policy | Distance | Requests | Requested bytes | Peak | Retained |
| --- | ---: | ---: | ---: | ---: | ---: |
| Both | +1 | 834 | 84,860 → 84,732 | 19,258 | 16,600 |
| Strict | −1 | 20,221 | 1,948,520 → 1,942,664 | 228,480 → 228,288 | 83,864 |
| Approximate 512 | −1 | 20,608 | 1,983,288 → 1,977,432 | 215,720 → 215,528 | 84,368 |

Across 256 refusals and retries per owner the warmed line client held
5,580 live requested bytes at each checkpoint. It checked clone sharing,
survival of children after source drop and thread and unwind traits.

The strict rational benchmark used 12 alternating pairs pinned to each
listed CPU. Medians are microseconds per iteration over 301 iterations
for 64 controls and 10,001 for four. All checksums agreed.

| Controls | CPU | Cold evaluation | Cached evaluation | Exact split |
| ---: | ---: | ---: | ---: | ---: |
| 64 | 13 | 1,103.942 → 1,132.889 | 26.098 → 25.736 | 1,387.078 → 1,373.786 |
| 64 | 4 | 1,103.024 → 1,139.100 | 26.132 → 25.705 | 1,388.750 → 1,374.313 |
| 4 | 13 | 7.465 → 7.281 | 1.667 → 1.451 | 7.021 → 6.802 |

Cold evaluation with 64 controls slowed 2.6–3.3%. A separate CPU 13
probe timed construction with destruction (10.415 → 10.314 µs) and
the first query alone (1,072.802 → 1,082.551 µs). The exact point and
trace agreed. These separate timings leave the cause open.

Development text, data and BSS totals grew from 19,014,344 to 19,022,524
bytes for the disk client and 15,263,455 to 15,267,559 for the bench.
Shipped size and other workloads remain unmeasured here.

### Offset polynomial products (23 December 2026)

**Keep.** The [new product difference](rustdoc-audit.md#offset-polynomial-products-23-december-2026)
reuses one product buffer for the result. On the radius-two disk,
each policy recovered from all six individual product refusals in
the first tangent and turn calculation, plus the later Bernstein
refusal. All seven reported the rational quadratic and allowed a
retry on the same disk. The parent `4ffecb8af` aborted on all nine
product and difference rows. The 72-byte shared lineage allocation
still aborts both builds in either offset direction.

The Linux x86-64 release client preserved dispatch counts, native
SVG bytes, point classifications and subsequent dilation after
replay. Requested heap bytes and counts cover the first round offset.
The peak above entry and the net retained bytes stayed unchanged.

| Policy | Distance | Requests | Requested bytes | Peak | Retained |
| --- | ---: | ---: | ---: | ---: | ---: |
| Both | +1 | 846 → 834 | 87,164 → 84,860 | 19,258 | 16,600 |
| Strict | −1 | 20,253 → 20,221 | 1,953,896 → 1,948,520 | 228,480 | 83,864 |
| Approximate 512 | −1 | 20,640 → 20,608 | 1,988,664 → 1,983,288 | 215,720 | 84,368 |

The development client's text, data and BSS total increased by 4,096
bytes to 19,014,344. This comparison establishes neither shipped
size nor runtime performance.

### Offset tangent refusals (23 December 2026)

**Keep.** The [offset checks](rustdoc-audit.md#offset-tangent-refusals-23-december-2026)
cover a radius-two disk with round offsets of +1 and −1.
On `d08e9df2f`, denying the 24, 144 or 432 bytes needed to promote
a quadratic during erosion caused a panic. Each failure now blocks
the offset and allows exact retry on the same disk. Neither those
failures nor the two 1,856-byte span reservations imply a line.
Refusal of a Bernstein row during dilation identifies the rational
quadratic. Both builds still abort on the 72-byte shared allocation
and on three 192-byte polynomial rows. Counts refer to this Linux
x86-64 release build.

Each successful offset retained the expected disk membership and
radius through native SVG replay and a further dilation. SVG bytes,
dispatch traces and allocation sequences matched the parent for each
policy and distance. The heap columns give requested bytes for the
first offset, including the peak above entry and net retained bytes.

| Policy | Distance | Dispatch rows | Requests | Requested | Peak | Retained |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Strict | +1 | 43 | 846 | 87,164 | 19,258 | 16,600 |
| Approximate 512 | +1 | 43 | 846 | 87,164 | 19,258 | 16,600 |
| Strict | −1 | 145 | 20,253 | 1,953,896 | 228,480 | 83,864 |
| Approximate 512 | −1 | 140 | 20,640 | 1,988,664 | 215,720 | 84,368 |

The development client’s text, data and BSS total rose by four bytes
to 19,010,248. No shipped size or timing claim follows from this probe.

### Tangent proof storage (23 December 2026)

**Keep recoverable tangent and curvature proofs.** In the
[regressions](rustdoc-audit.md#tangent-proof-storage-23-december-2026)
each policy exercises a rational quadratic’s three promoted rows and
24 allocations during construction of two tangent parabolic lobes.
On `cb1733cf9` the constructor panicked on the first three. The region
client aborted on the ray table, the winding links and the two
derivative outputs. The remaining 20 refusals produced successful
geometry despite a missing curvature proof. All 27 now report storage
failure and allow exact retry on the same inputs. The separate
72-byte shared lineage allocation still aborts both builds. The
recovery claim covers only the measured buffers.

The Linux x86-64 all-feature release client ran under `STRICT` and
`APPROXIMATE_512`. Both certified construction and preserved exact
point classifications through native SVG replay. The SVG bytes and
73 dispatch rows matched the parent for each policy. A warm region
call removed one allocation and 480 requested bytes by sharing the
sector links and reserving just two derivative slots per ray.

| Policy | Requests | Requested bytes | Peak over entry | Retained |
| --- | ---: | ---: | ---: | ---: |
| Strict | 1,843 → 1,842 | 173,546 → 173,066 | 35,292 | 3,392 |
| Approximate 512 | 1,971 → 1,970 | 178,326 → 177,846 | 33,580 | 3,392 |

**[Stack exception](../admission.md#bounded-memory-growth-exceptions).**
For each policy and each new worker below, allow at most 32 bytes
and 0.1% of the parent watermark per change. Allow up to 64 bytes
and 0.2% of that fixed baseline cumulatively. These represent two
16-byte alignment steps to carry blockers through the complete call,
with room for one more such change. Charge 32 bytes to each row,
leaving 32. The single 2 MiB worker must stay within 64 KiB and
leave at least 1,984 KiB free. A byte sentinel below the wrapper’s
4 KiB guard measured writes from the thread stack top, including
thread startup. All samples were uncensored. Inputs were prepared
before entering the worker.

| Worker | Parent bytes | Current bytes | Growth | Headroom bytes |
| --- | ---: | ---: | ---: | ---: |
| Return region and construct parallel, first and warm | 35,308 | 35,340 | 0.091% | 2,061,812 |
| Construct, export, reload, check and drop | 40,940 | 40,972 | 0.078% | 2,056,180 |

Rebuilt the [native fragment client](#native-fragment-storage-23-december-2026)
and repeated the line, Bézier and NURBS point and derivative probes.
The exact comparison differed on warm Bézier derivatives alone.
Under each policy all three runs fell from 41,760 to 41,744 bytes.
The other 54 samples matched, including the warm NURBS derivative
at 41,960 bytes. All earlier charges stand. The warm NURBS derivative
has no remaining cumulative stack allowance for growth.

No increase in requested peak, retained heap, request count or
total requested bytes is admitted for the measured successful region
and replay calls. The complete replay worker saved two allocations
and 960 requested bytes. Peak and retained bytes stayed at 98,200 and
30,856. A separate glibc warm run measured usable peaks of 36,664 →
36,568 and 35,320 → 35,320 bytes, with 3,400 retained. Total usable
bytes rose by 376 under strict and fell by 872 under approximate.

For the new retry workloads allow 64 KiB stack, 256 KiB requested
peak, 64 KiB retained and 2 MiB total requests. The parent has no
completed refusal and retry for a percentage comparison. The 48
region retries including replay used 40,972 stack bytes, at most
12,043 allocations, 1,083,455 requested bytes, 98,200 peak and 30,856
retained. Process RSS high water was 15,144–15,660 KiB. Six conic
retries including endpoint evaluation used at most 10,952 stack
bytes, 44 allocations, 4,448 requested bytes, 2,960 peak and 120
retained. These are single-worker observations on the specified inputs.

In 12 alternating pinned pairs of 120 warm region and parallel
constructions, median microseconds per pair of operations rose from
730.9 to 735.4 under strict and from 771.7 to 774.2 under approximate.
Timed loops dropped the outputs and excluded replay. The plain and
metered development executables grew by 8,220 and 8,192 bytes across
text, data and BSS. No shipped image was measured. Recheck the small
timing changes, stack and linked size at the next review.

### Native fragment storage (23 December 2026)

**Keep checked native promotion for recoverable storage failure.**
The [regressions](rustdoc-audit.md#native-fragment-storage-23-december-2026)
exercise the same selected line, weighted quadratic and single-span
NURBS queries as [native control projection](#native-control-projection-22-december-2026).
On `613afcf83` a one-shot allocation refusal aborted 52 cold and 28
warm runs. All 80 now report storage refusal and permit exact retry.
Both builds still recover from all 68 earlier projection refusals.
These are process runs across two policies, including repeated calls
at the same source site.

Both policies certified the signed plane comparisons and the selected
second derivatives after two affine maps. Traces, returned value
views and native edge bytes matched, including fresh-process replay
in both directions. Reallocation counts the full new size.

| Warm query | Requests | Requested bytes | Peak bytes above entry | Retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Line point | 86 | 4,944 → 4,920 | 3,752 → 3,728 | 0 |
| Bézier point | 93 | 5,816 → 5,792 | 4,472 → 4,448 | 0 |
| NURBS point | 123 | 12,512 → 11,264 | 10,704 → 9,456 | 0 |
| Bézier derivative | 551 | 29,451 → 29,427 | 11,923 → 11,899 | 848 |
| NURBS derivative | 4,811 | 242,697 → 241,449 | 35,129 → 33,881 | 5,288 |
| Replayed NURBS derivative | 4,833 | 244,049 → 242,801 | 35,129 → 33,881 | 5,288 |

**[Stack exception](../admission.md#bounded-memory-growth-exceptions).**
For this Linux x86-64 all-feature release client, one 2 MiB worker
returns the selected derivative and comparison. The scope includes
the runtime, the complete derivative calculation and both transforms.
Input preparation and subsequent result checks are outside this
boundary. A byte sentinel below a 4 KiB guard measured the deepest
observed write from stack top. Three fresh processes per policy
gave identical uncensored samples on separate first and warm threads.
The NURBS point watermark fell from 18,920 to 16,936 bytes. The
other point watermarks were unchanged.

Allow 32 bytes and 0.1% of the previous watermark per step, 64 bytes
and 0.2% of the fixed `7f52d7e94` baseline cumulatively for each
derivative row and policy. These caps allow up to two aligned
16-byte steps per change, subject to the cumulative limit. Keep
the 64 KiB total limit and at least 1,984 KiB free. The largest
observed use leaves 2,054,808 bytes free. Checking the previous
warm results separately from the maximum revealed an existing
48-byte charge in the warm NURBS row. Both policies now use its
entire absolute allowance.

| Derivative | Baseline | Parent | Current | Added | Cumulative | Bytes left |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Bézier first | 42,328 | 42,328 | 42,344 | 16 | 16 | 48 |
| Bézier warm | 41,760 | 41,760 | 41,760 | 0 | 0 | 64 |
| NURBS first | 42,328 | 42,328 | 42,344 | 16 | 16 | 48 |
| NURBS warm | 41,896 | 41,944 | 41,960 | 16 | 64 | 0 |

Allow zero growth in successful requested heap peak, retained bytes,
request count and total requested bytes for these calls. All qualify.
Warm peak and retained use each stay under 64 KiB and requests under
512 KiB. The separate end-to-end worker includes checks and result
destruction. On 48 cold and warm refusals with same-thread retry
it used at most 42,712 stack bytes, 372,891 peak requested heap
bytes over entry and 109,890 retained bytes. The limits for this
new workload are 128 KiB stack, 2 MiB peak and 128 KiB retained.
The parent abort has no usable percentage baseline. The largest
request count was 11,930. A separate glibc run found up to 384,640
peak usable bytes and 117,512 retained. On the successful cold
Bézier derivative, usable peak and retained each rose by 48 bytes
even though requested bytes fell. Process high-water RSS in the
retry runs ranged from 11,216 to 12,208 KiB. These observations do
not bound other inputs, platforms or concurrent calls.

Both development executables grew by 824 text bytes and shrank
by eight bytes across text, data and BSS. No shipped image was
measured. The table gives median microseconds per completed call
on a pinned core. First calls used 16 alternating pairs. Warm runs
used 14 pairs of batches of 1,600, 700, 400, 120 and 55 calls in
row-group order. Timed loops dropped results. Exact checks ran
outside the timer.

| Query and policy | First call | Warm | Warm with heap meter |
| --- | ---: | ---: | ---: |
| Line point STRICT | 146.27 → 149.22 | 15.78 → 16.09 | 16.64 → 16.29 |
| Line point APPROXIMATE_512 | 147.44 → 151.69 | 15.72 → 16.17 | 16.67 → 16.45 |
| Bézier point STRICT | 165.65 → 166.19 | 18.12 → 18.83 | 18.31 → 18.69 |
| Bézier point APPROXIMATE_512 | 165.44 → 173.23 | 18.03 → 18.88 | 18.28 → 18.59 |
| NURBS point STRICT | 209.60 → 194.84 | 36.78 → 36.31 | 35.14 → 34.22 |
| NURBS point APPROXIMATE_512 | 207.91 → 194.26 | 36.79 → 36.48 | 35.21 → 34.37 |
| Bézier derivative STRICT | 1,152.34 → 1,133.61 | 123.88 → 123.70 | 123.00 → 123.54 |
| Bézier derivative APPROXIMATE_512 | 1,247.32 → 1,270.90 | 123.73 → 123.34 | 123.03 → 123.36 |
| NURBS derivative STRICT | 1,358.32 → 1,334.15 | 756.54 → 736.87 | 850.88 → 844.56 |
| NURBS derivative APPROXIMATE_512 | 1,363.46 → 1,332.82 | 742.22 → 733.45 | 853.14 → 844.63 |

After compilation, two pinned cores showed a repeatable cost in
the plain warm client. Line points took about 2–3% longer and
Bézier points 4–5% longer. The heap meter reversed the line result.
Warm NURBS points and derivatives were generally faster. Keep
the typed refusal and exact retry. Recheck single-span promotion
and linked client costs at the next review. These timings do not
isolate a cause or establish a general speedup.

### Planar control storage (22 December 2026)

**Keep checked homogeneous lifting and span construction.** The
[regressions](rustdoc-audit.md#planar-control-storage-22-december-2026)
retain the original selected line, Bézier and NURBS workload. Of
26 Linux release denials that aborted on `7f52d7e94`, 20 now give
a storage diagnostic and permit exact retry. Six allocation sites
across the two policies disappeared. The prior 68 denials of native
projection buffers still recover on both builds.

Reused the preceding client and charts. The signed plane comparisons,
affine derivative bounds, certification, traces and native edge bytes
matched under STRICT and APPROXIMATE_512, including fresh-process
replay in both directions. Comparing the full debug strings exposed
two lazy weight lists absent from each NURBS derivative result.
Verified exactly those two cache differences in the extracted spans
and byte equality of the remaining text. The rational evaluator
caches still contain the original weights.

For each NURBS query the new build moves three homogeneous controls
and six knots into the extraction and borrows three weights for the
native conic. Each row gives the warm request count, cumulative
requested bytes and peak bytes above entry. Retained bytes were
unchanged. Reallocation counts the new size.

| NURBS query | Requests | Requested bytes | Peak bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Point, authored or replayed | 126 → 123 | 13,376 → 12,512 | 10,848 → 10,704 | 0 |
| Derivative | 4,814 → 4,811 | 243,561 → 242,697 | 35,273 → 35,129 | 5,288 |
| Replayed derivative | 4,836 → 4,833 | 244,913 → 244,049 | 35,273 → 35,129 | 5,288 |

The line and Bézier rows retained their previous allocation counts
and bytes. The largest observed stack watermark for each case on
fresh 2 MiB threads was unchanged. The plain development client grew
by 696 text bytes and 40 bytes across text, data and BSS. The
metered client grew by 672 text bytes and shrank by 16 bytes across
the three sections. These measurements cover the probes only.

Median microseconds per completed operation on one pinned core
follow. First calls used 16 alternating pairs of fresh processes
after constructing the inputs. Warm calls used 14 alternating pairs
with batches of 1,600, 700, 400, 120 and 55 respectively. The
instrumented client tracks allocations on every operation. Both
clients verify exact results outside the timed loop.

| Query and policy | First call | Warm | Warm with heap meter |
| --- | ---: | ---: | ---: |
| Line point STRICT | 153.26 → 147.65 | 14.34 → 14.23 | 16.51 → 16.42 |
| Line point APPROXIMATE_512 | 151.07 → 143.46 | 14.35 → 14.28 | 16.53 → 16.46 |
| Bézier point STRICT | 172.52 → 164.69 | 16.49 → 16.26 | 18.72 → 18.34 |
| Bézier point APPROXIMATE_512 | 170.15 → 160.16 | 16.49 → 16.36 | 18.78 → 18.31 |
| NURBS point STRICT | 209.05 → 211.25 | 34.81 → 33.07 | 37.82 → 35.62 |
| NURBS point APPROXIMATE_512 | 206.88 → 206.60 | 34.59 → 32.85 | 37.52 → 35.71 |
| Bézier derivative STRICT | 1,125.01 → 1,126.81 | 109.91 → 111.91 | 122.80 → 123.35 |
| Bézier derivative APPROXIMATE_512 | 1,118.21 → 1,121.02 | 109.59 → 111.89 | 122.33 → 123.22 |
| NURBS derivative STRICT | 1,213.03 → 1,221.40 | 734.02 → 740.01 | 844.77 → 849.02 |
| NURBS derivative APPROXIMATE_512 | 1,216.31 → 1,207.07 | 733.33 → 741.01 | 844.93 → 847.61 |

Warm plain NURBS point queries improved in all 14 pairs per policy
on core 18 and in a repeat on core 7. Median paired reductions were
4.93% and 5.17% on core 18 and 4.48% and 4.30% on core 7, in policy
order. Both derivative queries slowed in all plain pairs on both
cores. Median paired increases ranged from 1.65% to 2.09% for Bézier
and from 0.75% to 1.03% for NURBS. Metered results varied more,
especially on core 7. Retain typed recovery and the smaller NURBS
working set. Revisit the derivative regression at the next review.
The probes do not isolate its cause or establish a general speedup.

### Native control projection (22 December 2026)

**Keep checked reservations for projected arrays.** The
[regressions](rustdoc-audit.md#native-control-projection-22-december-2026)
cover refused controls, weights and knots. These Linux release clients
compare one selected point with a plane, or evaluate a selected second
derivative, apply two affine maps and compare its x coordinate with an
exact bound. Separate checks verify the other bound and both normal
equations. Both policies certified all queries. Traces and result
views matched between the parent and revision. Replayed edges retained
identical native bytes, 1,885 for the line, 2,454 for the Bézier and
3,416 for the NURBS.

The following warm allocation counts and sizes agreed on both builds
and policies. Requested bytes include each reallocation at its new size.
Peak and retained bytes are above warm entry. The stack column is the
largest observed watermark on fresh 2 MiB threads, including runtime
overhead. Three processes per policy ran a first and repeated operation
on separate threads. The watermarks also matched across builds.

| Query | Requests | Requested bytes | Peak bytes | Retained bytes | Stack bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Line point | 86 | 4,944 | 3,752 | 0 | 16,176 |
| Bézier point | 93 | 5,816 | 4,472 | 0 | 17,496 |
| NURBS point | 126 | 13,376 | 10,848 | 0 | 18,920 |
| Bézier derivative | 551 | 29,451 | 11,923 | 848 | 42,328 |
| NURBS derivative | 4,814 | 243,561 | 35,273 | 5,288 | 42,328 |

After native replay the NURBS derivative took 4,836 requests for
244,913 bytes in both builds. The other columns remained unchanged
in the heap measurements. The plain development client grew by 1,960
text bytes and 4,056 bytes across text, data and BSS. The metered
client grew by 1,960 and 4,120 bytes respectively. These figures
do not measure a shipped binary.

Median microseconds per operation on one pinned core follow. A first
call follows input preparation in a fresh process, with 16 alternating
pairs. Warm runs used 14 alternating pairs and batches of 1,600, 700,
400, 120 and 55 operations respectively. Each warm loop includes
dropping the returned value. Exact result checks ran outside the timer.

| Query and policy | First call | Warm | Warm with heap meter |
| --- | ---: | ---: | ---: |
| Line point STRICT | 197.80 → 193.78 | 15.06 → 14.57 | 16.47 → 16.77 |
| Line point APPROXIMATE_512 | 174.47 → 180.21 | 15.05 → 14.62 | 16.44 → 16.64 |
| Bézier point STRICT | 205.87 → 202.45 | 17.12 → 16.67 | 19.17 → 19.23 |
| Bézier point APPROXIMATE_512 | 204.69 → 202.82 | 16.97 → 16.79 | 18.81 → 18.97 |
| NURBS point STRICT | 250.39 → 246.21 | 34.39 → 34.88 | 37.56 → 37.79 |
| NURBS point APPROXIMATE_512 | 245.83 → 250.45 | 34.83 → 35.19 | 37.00 → 36.92 |
| Bézier derivative STRICT | 1,330.67 → 1,327.49 | 111.04 → 109.70 | 123.21 → 122.39 |
| Bézier derivative APPROXIMATE_512 | 1,323.50 → 1,328.76 | 111.84 → 109.90 | 123.20 → 122.31 |
| NURBS derivative STRICT | 1,410.87 → 1,403.35 | 746.50 → 733.46 | 861.13 → 861.72 |
| NURBS derivative APPROXIMATE_512 | 1,392.18 → 1,382.34 | 747.27 → 734.38 | 865.76 → 861.29 |

The plain warm NURBS point query was slower in 12 of 14 pairs for
each policy. Median paired increases were 1.25% under STRICT and
2.47% under APPROXIMATE_512. Warm derivative comparisons improved
in most pairs. The meter changed the direction of some point timings.
Retain the recoverable failures and revisit the NURBS point cost
alongside the open homogeneous and span storage work. The measurements
do not establish a general speedup or a total resource bound.

### Selected vector queries (22 December 2026)

**Keep borrowed coordinates and checked copies of inherited divisors.**
The [regressions](rustdoc-audit.md#selected-vector-queries-22-december-2026)
cover signs, denominator guards and refusal. The release client evaluates
the partials of (−3u, 4u, v) at u³ = 1/2, v = 1/2. It compares the
normalized u direction with the original by dot product, checks its
squared length, crosses it with the original and normalized v directions,
normalizes the u partial, transforms the unit direction and constructs
the surface normal. The affine map doubles x, reflects z and translates
the origin. The resulting vector is (−6, 4, 0)/5 with squared length
52/25. The normal and both cross products are (4, 3, 0)/5.

STRICT and APPROXIMATE_512 matched the parent on exact checks, full
dispatch traces and debug output. Both policies gave the same allocation
counts and sizes. Requested bytes include each reallocation at its new
size. Peak and live bytes are relative to warm entry. Both builds
retained the same live bytes at return. The stack column gives the
largest observed watermark across three processes with two fresh 2 MiB
threads per process, including runtime overhead.

| Operation | Requests | Requested bytes | Peak bytes | Live bytes | Stack bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Dot comparison | 27,516 → 27,409 | 1,745,376 → 1,730,424 | 76,792 → 61,840 | 0 | 17,248 → 17,136 |
| Squared length | 22,861 → 22,830 | 1,414,112 → 1,409,480 | 38,520 → 36,000 | 0 | 16,384 → 16,272 |
| Cross, one divisor | 20,643 → 20,598 | 1,278,960 → 1,273,848 | 45,912 → 38,688 | 33,864 | 17,392 → 17,168 |
| Cross, two divisors | 22,954 → 22,887 | 1,428,496 → 1,419,112 | 54,856 → 45,472 | 42,808 | 17,392 → 17,168 |
| Normalization | 16,016 → 15,995 | 987,920 → 985,400 | 33,248 → 28,208 | 19,352 | 16,624 → 16,512 |
| Affine image | 34,077 | 2,070,984 | 22,608 → 20,928 | 16,104 | 22,976 → 20,640 |
| Surface normal | 52,792 → 52,634 | 3,316,528 → 3,292,768 | 118,376 → 98,576 | 78,776 | 18,960 → 18,896 |

The initial version used more stack in four cases. Separating native
matrix composition and direction ownership, releasing the first two
terms before the third and borrowing the dot operands brought all
seven below their parent watermarks. The plain development client
shrank by 7,108 text bytes and 8,180 bytes across text, data and BSS.
The metered client shrank by 7,092 and 8,196 bytes respectively.
These sizes describe the clients only.

Median microseconds per warm operation on one pinned core follow.
Each policy used 14 alternating process pairs. Each process ran
15 operations except for 23 normalizations, ten affine images or
seven surface normals. Timing includes dropping the completed result.
Independent exact checks ran outside the timing loop.

| Operation | Plain STRICT | Plain APPROXIMATE_512 | Metered STRICT | Metered APPROXIMATE_512 |
| --- | ---: | ---: | ---: | ---: |
| Dot comparison | 2,960.9 → 3,131.0 | 2,994.8 → 3,059.3 | 3,378.5 → 3,514.6 | 3,414.5 → 3,492.8 |
| Squared length | 2,146.8 → 2,192.7 | 2,038.6 → 2,160.4 | 2,493.8 → 2,594.3 | 2,488.1 → 2,595.5 |
| Cross, one divisor | 1,810.2 → 1,863.3 | 1,799.3 → 1,864.2 | 2,242.6 → 2,330.5 | 2,246.2 → 2,338.4 |
| Cross, two divisors | 2,065.8 → 2,126.4 | 1,880.6 → 1,925.1 | 2,539.5 → 2,662.1 | 2,560.4 → 2,639.7 |
| Normalization | 1,240.4 → 1,274.4 | 1,245.4 → 1,286.4 | 1,715.0 → 1,793.3 | 1,748.7 → 1,790.7 |
| Affine image | 2,559.2 → 2,626.9 | 2,542.9 → 2,612.3 | 3,561.0 → 3,700.6 | 3,596.4 → 3,719.3 |
| Surface normal | 4,317.8 → 4,459.4 | 4,368.3 → 4,458.9 | 5,998.7 → 6,122.9 | 5,889.7 → 6,130.0 |

Every warm median rose in both clients. A longer plain run with 16
alternating pairs and triple batches gave median paired increases
of 1.96% to 3.50% across the 14 case and policy combinations. The
largest was the STRICT dot comparison. A separate first-call client
used a fresh process for each operation after preparing the same inputs.
Across 16 pairs the median paired changes ranged from −2.77% to −0.29%.
Its text shrank by 7,108 bytes and its combined sections by 4,084 bytes.
The clients differ in code layout as well as warmup, so these results
do not isolate a cause.

Keep the recoverable failure behavior. Revisit the measured warm
slowdown on repeated selected queries at the next review. The results
apply to this fixture, build and machine.

### Rational form storage (22 December 2026)

**Keep checked copies and borrowed arithmetic inputs.**
The [regressions](rustdoc-audit.md#rational-form-storage-22-december-2026)
cover pole exclusion and retry. The release client completed arithmetic
and built a retained scalar. It then checked the value and original
operands. Debug views and full dispatch traces matched the parent under
STRICT and APPROXIMATE_512. Both policies gave the same counts and heap
sizes. Reallocation counts at the requested new size. The peak and live
columns measure bytes above warm entry.

| Operation | Requests | Requested bytes | Peak bytes | Live bytes |
| --- | ---: | ---: | ---: | ---: |
| Shared sum | 4,667 → 4,655 | 233,948 → 232,508 | 18,844 → 18,364 | 4,608 |
| Self division | 8,958 → 8,946 | 430,688 → 428,912 | 22,248 → 21,432 | 5,280 |
| Sum with an exact point ratio | 4,535 → 4,522 | 224,800 → 223,528 | 21,340 → 20,812 | 4,568 |

The largest observed stack watermark on separate 2 MiB threads fell
from 16,008 to 15,832 bytes in each case. This includes runtime overhead.
The plain development client grew by 10,084 text bytes and 8,180 bytes
across text, data and BSS. The metered client grew by 10,152 and 8,200
bytes respectively. These are development binaries. No shipped size
claim follows.

Median microseconds per warm operation on one pinned core follow.
The plain and metered runs used 20 alternating process pairs with
110 sums or 55 divisions per process. The longer plain run used 24
pairs and three times as many operations per process.

| Operation and policy | Plain | Metered | Longer plain run |
| --- | ---: | ---: | ---: |
| Sum STRICT | 358.6 → 363.3 | 503.9 → 501.4 | 322.4 → 324.2 |
| Sum APPROXIMATE_512 | 359.8 → 359.5 | 499.9 → 500.7 | 324.9 → 326.4 |
| Division STRICT | 677.4 → 681.2 | 949.4 → 952.9 | 607.2 → 614.8 |
| Division APPROXIMATE_512 | 676.9 → 683.0 | 946.1 → 951.7 | 610.6 → 613.0 |
| Aligned sum STRICT | 340.4 → 345.0 | 434.5 → 434.2 | 305.5 → 308.8 |
| Aligned sum APPROXIMATE_512 | 340.1 → 342.2 | 434.1 → 434.4 | 306.3 → 308.0 |

All six longer plain medians rose. Median paired increases ranged
from 0.45% to 1.27%, largest for the aligned sum under STRICT.
Retain the typed failure behavior and revisit the copy overhead at
the next review. These are local client observations, with no claim
of a speedup or a bound on arbitrary degrees.

### Selected surface storage (22 December 2026)

**Keep the checked coefficient tables and last-use moves.**
The [selected point tests](rustdoc-audit.md#selected-surface-storage-22-december-2026)
cover projection, partials and recovery. Both predicate policies
gave the same allocation totals on the measured release clients.
Reallocations count at their requested new size. Peak and retained
bytes are increases above warm entry.

| Surface | Requests | Cumulative requested bytes | Peak live increase | Retained increase |
| --- | ---: | ---: | ---: | ---: |
| Bézier | 28,285 → 28,273 | 1,666,008 → 1,664,328 | 23,808 → 22,968 | 10,872 |
| NURBS | 28,781 → 28,721 | 1,701,264 → 1,695,264 | 23,984 → 23,144 | 11,048 |
| Line extrusion | 9,145 | 551,576 | 9,952 | 936 |

On x86-64 Linux the first version added 16 stack bytes for both
patches and 192 for extrusion. Isolating the sweep calculation
reduced extrusion use from the parent's 17,680 to 17,632 bytes.
Two versions of the component closure still added 112 and 80
bytes on the patches. Inlining the single-use partials method
with a numerator closure reduced patch use from 19,056 to 18,672.
Three processes per policy each ran cold and warm queries on
separate 2 MiB workers. The deepest changed byte excludes input
preparation, postconditions and disposal.

Twelve alternating process pairs per policy on CPU 18 timed
12 Bézier, 10 NURBS or 15 extrusion queries each after warmup.
Each query includes point evaluation, x comparison, both partials,
certification, checking the comparison and source, and drop.
Native replay runs separately. Both clients link dispatch support.
Values are median milliseconds per query, parent then revised.

| Surface and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Bézier STRICT | 2.438 → 2.437 | 3.401 → 3.406 |
| Bézier APPROXIMATE_512 | 2.434 → 2.432 | 3.404 → 3.403 |
| NURBS STRICT | 2.621 → 2.607 | 3.595 → 3.585 |
| NURBS APPROXIMATE_512 | 2.611 → 2.599 | 3.601 → 3.584 |
| Extrusion STRICT | 0.759 → 0.769 | 1.075 → 1.075 |
| Extrusion APPROXIMATE_512 | 0.757 → 0.766 | 1.078 → 1.075 |

The short unmetered extrusion medians rose 1.3% and 1.2%.
A repeat with 24 process pairs of 120 warm queries gave
0.755 → 0.751 ms under STRICT and 0.7557 → 0.7561 under
APPROXIMATE_512. The median paired ratios were 0.998 in
both cases. The longer runs did not reproduce the initial
increase consistently. The metered strict Bézier median rose
0.15%. Treat the timings as focused observations.

For the first query after construction, 24 unmetered process
pairs per case and policy gave the following medians in ms.
The timer excludes process startup and input setup.

| Surface | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: |
| Bézier | 2.924 → 2.773 | 2.953 → 2.739 |
| NURBS | 3.105 → 2.951 | 3.100 → 2.955 |
| Extrusion | 0.992 → 0.943 | 0.994 → 0.943 |

The development client without
the allocator probe lost 4,584 text bytes and 8,184 bytes across
text, data and BSS. The metered client lost 4,520 and 4,088 bytes
respectively. Shipped binaries were outside this measurement.

### Tensor section storage (22 December 2026)

**Keep the local reservation checks and shared projections.**
The [regressions](rustdoc-audit.md#tensor-section-storage-22-december-2026)
require complete section results after retry. Both predicate policies
gave the same requested heap sizes for these release clients.
Reallocations count at the requested new size. Peak and retained
changes are relative to warm entry.

| Query | Requests | Cumulative requested bytes | Peak live increase | Retained increase |
| --- | ---: | ---: | ---: | ---: |
| Secant | 69,440 → 69,438 | 3,247,082 → 3,247,010 | 145,400 → 143,816 | 52,600 |
| Sphere | 14,640 | 806,957 → 806,525 | 51,328 | 39,136 → 38,704 |
| Plane | 1,151 | 147,538 | 36,712 | 19,432 |

On x86-64 Linux the first version increased measured worker stack
usage by 368 bytes for the sphere and 336 for the plane. Keeping
the vertical fallback in its own frame brought both below the
parent. Secant use fell from 33,672 to 33,352 bytes, sphere from
25,832 to 25,080 and plane from 28,240 to 27,472. Three processes
per policy each ran a cold and repeated query on separate 2 MiB
workers sharing inputs. The deepest changed byte excludes setup,
verification and disposal. These cases do not bound fallback depth.

Twelve alternating process pairs per policy on CPU 18 timed two
secants, one sphere or three plane sections per process after
warmup. Timings include certification, output checks and drop.
Native verification runs separately. Both clients linked dispatch
support. Values are median milliseconds per query, parent then revised.

| Query and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Secant STRICT | 8.287 → 8.277 | 9.282 → 9.133 |
| Secant APPROXIMATE_512 | 8.251 → 8.248 | 9.257 → 9.165 |
| Sphere STRICT | 2.590 → 2.576 | 2.701 → 2.679 |
| Sphere APPROXIMATE_512 | 2.604 → 2.566 | 2.700 → 2.678 |
| Plane STRICT | 0.594 → 0.595 | 0.622 → 0.623 |
| Plane APPROXIMATE_512 | 0.590 → 0.588 | 0.626 → 0.618 |

The strict plane median rose 0.1% without the probe and 0.2%
with it. Other medians fell by up to 1.6%. These short runs give
no general speed guarantee. Both development clients grew by 4,144 text bytes
and 4,064 bytes across text, data and BSS. Shipped artifacts were
outside this measurement.

### Tensor image inverses (22 December 2026)

**Keep the checked tables and shared tensor displacement.** The
[regressions](rustdoc-audit.md#tensor-image-inverses-22-december-2026)
preserve the reason for a failed span comparison and exercise retry
after refusal of local storage. Reusing the coefficient scratch line
and releasing the original coordinate grids before intersection
reduced allocation traffic in both policies.

| Query | Requests | Cumulative requested bytes | Peak live increase | Retained increase |
| --- | ---: | ---: | ---: | ---: |
| Folded patch | 5,756 → 5,727 | 354,098 → 351,498 | 54,136 → 52,624 | 9,880 |
| Selected point | 100,493 → 100,433 | 5,762,860 → 5,755,228 | 71,979 | 5,328 |
| Model transform | 289 → 229 | 42,824 → 34,736 | 22,664 → 22,208 | 22,664 → 22,208 |

On Linux x86-64 an early version used 96 extra stack bytes for both
inverse queries. Borrowing the coefficients in place left a 16-byte
increase on the fold. Moving expansion into the shared displacement
calculation brought that peak from 27,768 to 27,672 bytes relative to
the parent. The selected query fell from 51,584 to 51,568 and the model
transform from 17,888 to 17,088. Three processes per policy each ran
two queries in separate 2 MiB workers with shared inputs. Changed-byte
measurements exclude setup, postconditions and final drop.

Twelve alternating release process pairs per policy on CPU 18 timed
25 folded queries, two selected queries or 150 transforms per process
after warmup. Each query includes certification, the result count
check and drop. Both clients linked dispatch support. Values are
median milliseconds per query, parent then revised.

| Query and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Fold STRICT | 1.231 → 1.215 | 1.246 → 1.242 |
| Fold APPROXIMATE_512 | 1.113 → 1.102 | 1.243 → 1.238 |
| Selected STRICT | 9.682 → 9.570 | 12.139 → 12.147 |
| Selected APPROXIMATE_512 | 9.702 → 9.605 | 12.150 → 12.150 |
| Transform STRICT | 0.190 → 0.189 | 0.200 → 0.196 |
| Transform APPROXIMATE_512 | 0.191 → 0.189 | 0.200 → 0.195 |

Uninstrumented medians fell by 0.7% to 1.3%. The metered selected
query rose slightly under STRICT. These timings give no general
speed guarantee. With and without the probe the development client
lost 5,488 text bytes and 4,096 bytes across text, data and BSS.
Shipped binaries were outside this measurement.

### Selected root proposals (22 December 2026)

**Keep the shared search and checked storage.** Invalid comparisons
now stop [scalar recovery](rustdoc-audit.md#selected-root-proposals-22-december-2026).
The two conic queries went from 118 direct candidate allocations
that aborted on refusal to 20 that returned exhaustion and allowed
retry. These counts cover the selected allocation sites only.

Both policies gave the same heap measurements. The last two columns
give unchanged live byte increases relative to query entry, at the
peak and with the completed result retained.

| Query | Requests | Cumulative requested bytes | Peak | Retained |
| --- | ---: | ---: | ---: | ---: |
| Folded line | 8,841 | 926,707 | 80,817 | 6,144 |
| Cubic face | 223,323 → 223,317 | 13,926,454 → 13,925,494 | 277,144 | 76,432 |
| Cube-root contact | 3,465 → 3,460 | 205,171 → 204,211 | 42,803 | 22,544 |
| Quartic contacts | 51,111 → 51,067 | 3,030,876 → 3,021,084 | 67,987 | 35,168 |

An early build added 16 stack bytes for the cube-root contact.
Keeping the conic recovery call separate removed that increase.
On Linux x86-64 the first public queries used 40,988 → 40,924
bytes for the cube root and 47,400 → 47,320 for the quartic.
The line and cubic stayed at 47,868 and 54,776. Three runs per
policy measured changed bytes on a 2 MiB worker stack, excluding
construction, assertions and result drop. These observations do
not bound other inputs or builds.

After compilation, 14 alternating release process pairs on CPU 18
each timed four warm face queries or twelve warm conic queries
including the output kind or count check and drop. Both clients
linked dispatch support. Values are median milliseconds per query.

| Query and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Line STRICT | 3.596 → 3.608 | 3.457 → 3.457 |
| Line APPROXIMATE_512 | 3.267 → 3.270 | 3.465 → 3.465 |
| Cubic face STRICT | 37.240 → 37.475 | 42.272 → 42.000 |
| Cubic face APPROXIMATE_512 | 37.284 → 37.640 | 42.265 → 41.928 |
| Cube root STRICT | 0.766 → 0.751 | 0.731 → 0.729 |
| Cube root APPROXIMATE_512 | 0.723 → 0.708 | 0.731 → 0.729 |
| Quartic STRICT | 9.367 → 8.852 | 10.113 → 10.132 |
| Quartic APPROXIMATE_512 | 8.930 → 8.812 | 10.138 → 10.122 |

With the system allocator, the conic medians fell and the cubic
face medians rose by 0.6% and 1.1%. With the probe, both cubic medians
fell and the quartic changes were mixed. The results do not
establish a general speedup.

The development face and conic clients grew by
11,688 and 19,772 text bytes respectively, or 12,248 and 20,476
bytes across text, data and BSS. With the allocator probe, text
grew by 11,624 and 19,788 bytes and totals by 8,152 and 20,492.
Shipped image sizes were outside this measurement.

### Revolution sheet storage (22 December 2026)

**Keep the checked preparation and shared carrier table.** The
[face queries](rustdoc-audit.md#revolution-sheet-storage-22-december-2026)
now report the sampled storage failures and allow exact retry. The
folded line saved 15 requests and 13,151 cumulative bytes. The cubic
saved 21 requests and 8,074 bytes. Peak live growth fell by 96 bytes
in both cases, to 80,817 and 277,144 bytes. Live deltas with the result
retained stayed at 6,144 and 76,432 bytes respectively in both policies.

Ten alternating release process pairs on CPU 18 each ran two warm
public queries, including the trim assertion and drop. The table
gives median milliseconds per query, parent then revised. Both
clients linked dispatch support and shared the host with other work.

| Profile and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Line STRICT | 5.763 → 5.768 | 5.979 → 6.002 |
| Line APPROXIMATE_512 | 5.767 → 5.820 | 5.825 → 5.825 |
| Cubic STRICT | 71.153 → 72.235 | 76.462 → 77.410 |
| Cubic APPROXIMATE_512 | 41.737 → 39.018 | 75.474 → 75.753 |

The unmetered development client grew by 18,084 text bytes and the
metered one by 18,148. Both grew by 20,484 total bytes. Repeat the
strict cubic measurement on an isolated host before attributing its
1.5% increase. Shipped size and other profile families remain unmeasured.

### Coaxial profile storage (22 December 2026)

**Keep the borrowed profiles and checked buffers.** The
[full-turn cut](rustdoc-audit.md#coaxial-profile-storage-22-december-2026)
eliminated redundant copies of complete meridians. Every sampled
refusal permitted a successful retry. The two-solid split saved eight requests,
2,112 cumulative bytes and 1,080 peak live bytes. The reversed cutter
with a cavity saved 13 requests, 3,104 cumulative bytes and 1,296
peak live bytes. Live deltas with the output retained were unchanged
at 407,478 and 520,691 bytes, respectively, in both policies.

Ten alternating release process pairs on CPU 18 each ran five warm
public differences, including component count and drop. The table gives
median milliseconds per query, parent then revised. Both clients linked
dispatch support. Builds and other tests shared the host.

| Cutter and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Forward STRICT | 14.550 → 14.267 | 15.059 → 15.009 |
| Forward APPROXIMATE_512 | 14.308 → 13.975 | 15.103 → 14.933 |
| Reversed STRICT | 18.769 → 18.323 | 19.892 → 19.783 |
| Reversed APPROXIMATE_512 | 19.074 → 18.869 | 20.456 → 20.208 |

The unmetered development client lost 23,876 text and 24,564 total
bytes. The metered client lost 3,608 text and 4,152 total bytes.
These observations cover the two completed cases. Shipped size and
other profile families remain unmeasured.

### Ray face clipping (22 December 2026)

**Keep the checked reservations.** [HyperBREP generator clips](rustdoc-audit.md#ray-face-clipping-22-december-2026)
survived 144 allocator refusals that aborted the parent. Each warm
public graph used 40 fewer requests and 1,216 fewer cumulative bytes
in both policies. Peak live growth stayed at 115,208 bytes forward
and fell from 99,096 to 99,080 in reverse. Live deltas with the graph
retained stayed at 57,344 and 57,520 bytes. These numbers cover the
seam fixture in the admission record.

Ten alternating pairs of six release queries per process on CPU 18
included fragment counting and drop. The table gives median milliseconds
per query, parent then revised. Both clients linked tracing support.

| Order and policy | Without allocator probe | With allocator probe |
| --- | ---: | ---: |
| Forward STRICT | 41.125 → 41.214 | 45.944 → 46.121 |
| Forward APPROXIMATE_512 | 41.033 → 41.048 | 45.747 → 45.713 |
| Reverse STRICT | 40.872 → 40.881 | 45.437 → 45.412 |
| Reverse APPROXIMATE_512 | 40.791 → 40.887 | 45.549 → 45.346 |

Without the probe, medians rose by 0.02–0.24%. Repeat on an isolated
host before attributing the difference. Text and total size stayed
constant for that client. The metered client lost 5,032 text and
4,120 total bytes. Shipped impact remains unmeasured.

**Tensor follow-up.** The same record includes an independent
default-feature run without tracing or allocator instrumentation for
`eabb3a13a` → `87f7d2542`. All six outputs matched in each policy.
Across eight alternating pairs the median increases in STRICT and
APPROXIMATE_512 respectively were 0.12% and 0.78% for the sheet,
1.78% and 1.50% for the bump, 2.74% and 1.90% for the clipped ramp,
1.11% and 0.94% with a hole, 1.84% and 0.57% for the circle and
1.21% and 1.88% for the ellipse. The ramp was slower in eight and
seven pairs. The client lost 5,608 text and 8,200 total bytes.
Other builds shared the host. Investigate the ramp first.

### Tensor graph integrals (22 December 2026)

**Keep and revisit latency.** [HyperBREP tensor integration](rustdoc-audit.md#tensor-graph-integrals-22-december-2026)
preserves denied work and undecided directions. Every one of 52
allocator denials that aborted the parent now permits a typed
failure and successful retry. The completed queries match all
dispatch counts, receipts, results and native bytes.

Changes from `eabb3a13a` for one warm query include reallocations.
Retained payload stayed fixed. Time columns report the percentage
change in median elapsed time across eight alternating pairs per
policy. Both policies wrap strict measurement.

| Model | Requests | Requested bytes | Peak live bytes | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Sheet | −18 | −1,344 | −64 | +1.45% | +0.57% |
| Bump | −31 | −3,600 | −600 | +2.50% | +2.24% |
| Clipped ramp | −13 | −2,088 | −336 | +0.32% | +1.23% |
| Holed cap | −21 | −17,808 | 0 | +1.01% | +0.75% |
| Circular caps | −59 | −36,048 | 0 | +0.99% | +0.72% |
| Stretched caps | −59 | −36,048 | 0 | +1.14% | +1.18% |

The table uses the repeat without metering on CPU 18 after the builds.
The first two runs overlapped compilation and tests. In the repeat
the final client took longer in six to eight pairs per row and policy.
Check the default build without tracing and profile the short queries,
especially the quadratic bump. Keep fallible reservations and the
original scalar dispatch in any optimization.

The unmetered development client gained 4,908 text bytes and 4,092
total bytes. The metered client lost 8,056 text bytes and 8,168 total
bytes. Both link tracing support. These are shared-host measurements
of development clients. Shipped impact remains unmeasured.

### Tensor cap measurement (22 December 2026)

**Keep.** [HyperBREP tensor caps](rustdoc-audit.md#tensor-cap-measurement-22-december-2026)
preserve denied planar work and check trim and cap reservations.
Each of 48 public allocation failures that aborted the parent now
returns a typed error and permits the same exact query to succeed
on retry. The six successful controls retained receipts, dispatch
counts and archive bytes under both policies.

Changes from `05b548c06` for one warm query include reallocation
requests. Retained payload stayed fixed. The time columns give
percentage changes in median time over eight alternating pairs
without the allocation meter. Both policies wrap strict queries.

| Model | Requests | Requested bytes | Peak live bytes | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Sheet | 0 | −72 | −72 | +0.21% | +0.78% |
| Bump | −1 | −168 | −72 | +0.20% | −1.00% |
| Clipped ramp | −1 | −456 | −360 | +0.56% | +0.22% |
| Holed cap | −1 | −456 | −360 | −0.28% | −0.21% |
| Circular caps | +10 | +632 | −72 | −0.81% | −0.12% |
| Stretched caps | +10 | +632 | −72 | −0.80% | −0.90% |

With the meter enabled all twelve medians rose by 0.17% to 1.28%.
Recheck the short queries and the ten extra requests on the two
four-cap models when revisiting the polynomial tables. The plain
development client lost 2,004 text bytes and 4,084 bytes overall.
The metered client lost 92 text bytes and 4,092 bytes overall.
These shared-host probes establish neither shipped size nor a
general speed change.

### Mixed site projections (22 December 2026)

Keep the new separation proof for [mixed planar meshes](rustdoc-audit.md#mixed-site-projections-22-december-2026).
The formerly undecided disjoint record now returns a certified
result. It has no matched STRICT timing. For completed controls,
compare `db74e843f` and the retained implementation on Linux x86-64,
Rust 1.95, all Hypertri features. Times are warm medians in ns
from twelve alternating release process pairs pinned to CPU 18.
Each operation includes heap metering, comparison of output and
certainty, and drop. Requests include reallocations. Peak is
additional live heap in bytes above the warm baseline.

The 34-site hull has outer sites (0, 0), (40, 0), (0, 40), thirty
sites at (i, 1/3) for i from 1 through 30 and a last site (√2, 3).
The rotated order moves the last site to the front. The rational
control replaces √2 with 3/2. All returned faces and certainty
matched each baseline. Both orders used fewer orientation decisions,
56,294 → 32,453 and 71,395 → 47,267 respectively. Rational controls
retained the entire dispatch trace.

| Case | Requests before → after | Peak before → after | Median ns before → after |
| --- | ---: | ---: | ---: |
| Mixed STRICT | 137,004 → 132,135 | 15,959 → 16,983 | 31,774,169 → 26,846,480 |
| Mixed APPROXIMATE_512 | 137,004 → 132,135 | 15,959 → 16,983 | 31,796,140 → 26,842,285 |
| Rotated STRICT | 443,226 → 432,492 | 13,330 → 13,330 | 78,468,793 → 71,864,466 |
| Rotated APPROXIMATE_512 | 443,226 → 432,492 | 13,330 → 13,330 | 78,299,940 → 71,644,049 |
| Rational STRICT | 175 → 175 | 14,151 → 14,151 | 4,600,544 → 4,522,263 |
| Rational APPROXIMATE_512 | 175 → 175 | 14,151 → 14,151 | 4,596,516 → 4,520,946 |
| Wide triangle STRICT | 13 → 13 | 203 → 203 | 2,500.4 → 2,537.4 |
| Runtime triangle STRICT | 12 → 12 | 688 → 688 | 2,061.0 → 2,066.1 |
| Lifted triangle STRICT | 9 → 9 | 640 → 640 | 1,103.3 → 1,118.5 |

The table uses 16 bytes per slot and can now grow past an unavailable
coordinate. The mixed hull retained 1,024 more peak bytes on both
cold and warm calls. Its first call fell from 137,858 to 132,989
requests. With the rotated order the first call fell from 443,910
to 433,176 at the same extra peak of 80,650 bytes. Required table
allocation is fallible. Revisit retained capacity for sparse inputs.

A common min/max helper for triangle and segment ranges raised
the STRICT rational hull median from 4.598 to 4.620 ms. Kept
direct endpoint comparisons for segments. For points, ordinary
inequality would treat missing coordinates as distinct. The
ordered comparison retains the tie and missing-axis tests.
The wide and lifted STRICT triangles slowed in eleven and ten
pairs respectively. Recheck short inputs when changing table
construction. On this shared host the larger hulls improved in
all twelve pairs under both policies.

Development meter text grew by 1,600 bytes, data stayed fixed
and BSS fell by 1,616 bytes. The small validation client gained
four total bytes with all features and with CDT plus tracing.
These probes do not establish shipped size or a general speedup.

### Subnormal dyadic bounds (22 December 2026)

Kept borrowed subnormal rounding and adjacent bounds for stored
dyadics. Kept elimination of a line product with a proved zero
multiplier. See the [audit](rustdoc-audit.md#subnormal-dyadic-bounds-22-december-2026)
for evidence of exactness, declines and remaining resource limits.

The baseline is `53cd67c35`. Each row uses twelve alternating
pairs of release processes on CPU 18 of a shared Linux x86-64
host with Rust 1.95. The client includes all Hypertri features,
heap accounting, output comparison and drop. Times are warm
medians in ns per completed call. Requests include reallocations.
Peak is additional live heap in bytes above the warm baseline.
Hull rows use STRICT unless marked. The input x in the third
site of (0, 0), (1, 0), (x, 1) changes without changing the
unit determinant. One unit means 2^-1074. The wide input
is (5 × 2^4096 + 1) / 2^5171, just above 2.5 units.

| Case | Requests before → after | Peak before → after | Median ns before → after |
| --- | ---: | ---: | ---: |
| Round one unit | 4 → 0 | 288 → 0 | 447.5 → 22.0 |
| Round 1.5 units | 6 → 0 | 560 → 0 | 615.6 → 16.0 |
| Round wide input | 7 → 0 | 3,264 → 0 | 1,383.6 → 17.6 |
| Exact one unit | 1 → 0 | 8 → 0 | 134.5 → 25.9 |
| Enclose one unit | 1 → 0 | 8 → 0 | 130.4 → 18.1 |
| Hull with one unit | 54 → 26 | 867 → 867 | 8,320.6 → 5,050.5 |
| Hull with 1.5 units | 77 → 29 | 867 → 867 | 11,147.0 → 5,297.7 |
| Hull with wide input | 85 → 29 | 3,467 → 3,307 | 18,279.6 → 5,720.7 |
| Same wide input, APPROXIMATE_512 | 85 → 29 | 3,467 → 3,307 | 18,188.3 → 5,689.2 |
| Projected vertical line | 0 → 0 | 0 → 0 | 91.8 → 72.0 |
| Projected diagonal line | 0 → 0 | 0 → 0 | 106.2 → 111.9 |
| Paired diagonal queries | 0 → 0 | 0 → 0 | 197.8 → 197.5 |

The diagonal single query slowed in eleven pairs. Recheck the
cost of testing both direction radii when revisiting line filters.
All 14 geometry rows retained certified output and dispatch.
For the wide input the first hull call fell from 93 to 37 requests
and from 5,211 to 5,051 extra peak bytes. The mixed 34-site hull
still needs 137,004 warm requests. Timings for newly available
bounds have no matched successful baseline.

Rejected the first combined path, forced inlining and a split
rounding branch. On a wide normal input, enclosure medians rose
from 25.4 to 28.8, 25.8 to 28.2 and 25.3 to 29.0 ns respectively.
Keeping the normal routine and reusing exact word scaling for
bounds gave 26.3 to 25.6 ns. That trial still showed small
increases in nearest conversion from 13.5 to 13.8 ns for the
wide normal and 6.6 to 6.8 ns for a word. The final paired
client measured 24.4 to 24.5 and 12.0 to 11.9 ns. Host load
varied. The development meter gained 1,368 text and eight data
bytes and lost 1,384 BSS bytes. No general timing or shipped
size claim follows.

### Flagged rational projections (22 December 2026)

Retain direct rounding of borrowed rational coordinates with an
attached stop flag. The [audit](rustdoc-audit.md#flagged-rational-projections-22-december-2026)
records wrong answers and a debug panic on `7f2917aa8`.
Scalar trace changes are intentional. Zero and tiny ratios bypass
graph work. An attached 1/3 can reuse the rational binary64 path.
The bare ratio, binary32 midpoint and all 14 line and triangulation
rows matched first and warm heap counts, output and dispatch across
revisions. Both policies retained certified geometry.

Warm medians in ns per completed call include result comparison
and drop. Twelve alternating process pairs ran on CPU 18 with
Rust 1.95 on shared x86-64 Linux. The release client meters heap
requests with all Hypertri features. Peak bytes are extra live heap
above the warm baseline. Rows use STRICT unless marked.

| Case | Requests before → after | Peak bytes before → after | Median ns before → after |
| --- | ---: | ---: | ---: |
| Binary32 zero | 1 → 0 | 72 → 0 | 117.8 → 7.4 |
| Binary32 −2⁻¹²⁰⁰ | 4 → 0 | 144 → 0 | 570.6 → 72.3 |
| Binary32 1/3, unset flag | 5 → 0 | 56 → 0 | 335.4 → 49.3 |
| Binary32 1/3, bare | 0 → 0 | 0 → 0 | 50.7 → 49.5 |
| Binary32 midpoint above one | 5 → 5 | 56 → 56 | 344.6 → 349.1 |
| Line | 0 → 0 | 0 → 0 | 88.5 → 88.3 |
| Wide triangle | 13 → 13 | 203 → 203 | 2,583.3 → 2,570.2 |
| Closed triangle, unset flag | 12 → 12 | 688 → 688 | 2,137.0 → 2,084.6 |
| Binary64 triangle | 9 → 9 | 640 → 640 | 1,093.0 → 1,102.9 |
| Binary64 triangle, APPROXIMATE_512 | 9 → 9 | 640 → 640 | 1,090.2 → 1,099.0 |
| Mixed hull | 137,004 → 137,004 | 15,959 → 15,959 | 32,198,988.5 → 31,799,566.0 |
| Mixed hull, APPROXIMATE_512 | 137,004 → 137,004 | 15,959 → 15,959 | 32,092,570.0 → 31,892,618.5 |

The lifted triangle slowed in nine and eight pairs respectively.
Recheck this cost when changing import. The stopped third had
an incorrect parent result and is excluded from timing. The
development client's text shrank by 312 bytes and BSS grew by
320. No shipped size or general speed claim follows.

With the stop flag set, the compacted triangle lost ten scalar
requests that aborted on refusal. Each policy now has 12 typed
failures with successful retries. The wide triangle has 13.
Importing two binary64 values of 0.1 still has three typed table
failures and six aborts per policy in scalar construction. These
persist on both revisions. Total work and memory remain unbounded.

The 34-site mixed hull needed 137,858 first-call requests and
82,591 extra peak bytes. Of 137,004 warm requests, the innermost
Hypertri frame was `edge_proper_crossing_sides` for 96,184 and
`predicates::orient2` for 29,594. A symbolic site prevents
`rounded_sites` from returning the complete rational table.
Check certified per-site exclusions before changing this path.

### Constraint corridor storage (22 December 2026)

Keep [protected walk recovery and fallible storage](rustdoc-audit.md#constraint-corridor-storage-22-december-2026).
The two eight-site graphs and five original lattice graphs now
produce certified meshes. The parent rejected those inputs.
On a protected retry each zero turn can require a linear search
for another visit to the same site. The direct attempt does
no such search. The public builder can still examine quadratically
many endpoint pairs, with additional crossing and predicate work.
Refused local edits leave the live incidence intact. The caller
discards the entire working mesh on a later batch failure.

Linux x86-64, Rust 1.95.0, release, STRICT. Heap measurements
use all features, count resizes and include the returned faces.
Times use just the `cdt` feature and the system allocator. Each
warm median covers 12 alternating process pairs on CPU 18,
including result comparison and drop. Input preparation is excluded.

| Input | Allocation requests | Peak additional bytes | ns per call |
| --- | ---: | ---: | ---: |
| Three sites | 13 → 13 | 203 → 203 | 1,028.0 → 1,006.4 |
| Square and center | 28 → 27 | 853 → 669 | 7,832.0 → 7,918.7 |
| Protected square diagonal | 33 → 32 | 1,040 → 800 | 4,518.8 → 4,716.1 |
| Protected octagon diagonal | 51 → 48 | 1,992 → 1,750 | 14,034.6 → 14,354.1 |
| Ten interior sites in a triangle | 59 → 58 | 4,512 → 4,464 | 162,067.2 → 161,222.4 |
| 64-site grid with one constraint | 746 → 687 | 24,144 → 23,344 | 4,012,761.8 → 4,004,243.8 |
| Delaunay octagon with a constraint | 66 → 66 | 4,126 → 4,126 | 31,093.1 → 30,858.6 |

The square diagonal took longer in 11 of 12 pairs under each
policy. Its APPROXIMATE_512 median rose from 4,549.1 to 4,742.4 ns.
The STRICT octagon took longer in all 12 pairs. Retain the
correctness improvement and revisit short flips and direct
corridors when changing the queue or patch scratch. The metered
all-feature grid also showed a warm increase from 4,081,613.8
to 4,129,190.0 ns. Its first-call median fell from 4,200,569.5
to 4,163,374.0 ns. Other jobs shared the host.

The newly completed 64-site cases with 18 and 25 constraints
used 406 and 397 requests, peaking at 23,464 and 23,176 extra
bytes. Warm all-feature STRICT medians were 4,128,406.8 and
4,034,069.5 ns. The initial inline topology added a resident
stack page on a flip. Borrowing the tables removed that increase.
In the final 26 paired controls no calibrated page count rose.
The orientation-only octagon dropped from one 4 KiB page to
below resolution under each policy on both calls. The metered,
serialization and CDT-only clients gained 5,948, 5,916 and
3,640 text bytes. These are development clients. Shipped sizes
and general performance remain unmeasured.

### Incremental Delaunay storage (22 December 2026)

Keep [fallible insertion and validation](rustdoc-audit.md#incremental-delaunay-storage-22-december-2026).
Borrow the retained sites, reuse the face and adjacency buffers
and use one spatial permutation. Keep the same tie order. Rebuild
incidences on each walk. Total work can still be quadratic or
higher, including predicate cost and hull retries.

Rust 1.95.0, Linux x86-64, release Hypertri with all features.
Parent and current STRICT measurements for certified results follow.
Heap counts include resizes and exclude input setup. Times are warm
median nanoseconds per call across 12 alternating process pairs on
CPU 18, including equality with the priming call and output drop.

| Input | Allocation requests | Peak additional bytes | ns per call |
| --- | ---: | ---: | ---: |
| Square with center, caller order | 90 → 57 | 4,193 → 3,274 | 18,851.1 → 16,519.5 |
| Square with center, spatial order | 90 → 57 | 4,193 → 3,634 | 18,304.4 → 16,200.5 |
| Validate the four-face fan | 14 → 11 | 640 → 640 | 2,841.6 → 2,701.0 |
| Shallow hull with retry, caller order | 202 → 143 | 7,177 → 6,226 | 34,034.6 → 27,875.9 |
| 64-site parabola, caller order | 782 → 215 | 43,247 → 30,758 | 308,572.8 → 261,966.5 |
| 64-site parabola, spatial order | 798 → 222 | 43,247 → 32,390 | 377,758.4 → 330,217.6 |
| Runtime CDT on that boundary | 643 → 67 | 37,719 → 26,862 | 415,538.0 → 372,261.6 |

For the 64-site spatial call the STRICT first-call median after
setup fell from 457,687 to 395,196 ns. The warm APPROXIMATE_512
median fell from 377,617.9 to 328,909.1 ns. Individual pairs varied.
Four of twelve cold approximate spatial hull retries took longer.
Other jobs shared the host. The allocation and serialization
clients added 536 and 512 text bytes. The larger schedule client
lost 888. These are development probes. Shipped size and general
performance remain unmeasured. Recheck when changing adjacency
retention, scalar caching or the insertion order.

### Planar triangulation storage (22 December 2026)

Keep the [fallible planar buffers](rustdoc-audit.md#planar-triangulation-storage-22-december-2026).
Move the lifted sites into the triangulator and preserve separate
source and planar constraints. The initial transfer kept 48 extra
bytes of spare capacity for one diagonal. The final fast path
copies a split table only when it has spare capacity, restoring
464 retained bytes on that fixture. The four containment candidates
use fixed indices. Cycle extraction replaces per-site vectors and
repeated membership scans with two neighbor slots per site.

Rust 1.95.0 on Linux x86-64, release Hypertri with all features.
Each pair shows parent and current results for a completed STRICT
call. Heap totals exclude fixture setup. Times are median nanoseconds
per call in 12 alternating process pairs on CPU 18, including
comparison with the warm result and dropping the output.

| Input | Allocation requests | Peak additional bytes | ns per call |
| --- | ---: | ---: | ---: |
| Binary64 square, Delaunay | 8 → 3 | 816 → 448 | 3,727.6 → 2,936.8 |
| Binary64 square, one diagonal | 18 → 10 | 1,056 → 608 | 5,684.1 → 4,628.2 |
| Binary64 square, crossing diagonals | 119 → 111 | 5,505 → 5,121 | 29,533.8 → 28,032.2 |
| Binary64 boundary with one hole | 83 → 63 | 3,936 → 3,168 | 27,881.5 → 25,689.4 |
| Runtime CDT, repeated closing site | 19 → 12 | 992 → 992 | 4,427.5 → 3,865.0 |
| Binary64 parabola, 64 sites, spatial | 803 → 798 | 49,391 → 43,247 | 393,787.7 → 385,842.5 |

Under APPROXIMATE_512 the Delaunay square took 3,742.7 and
2,929.2 ns. Both calls were certified. The 64-site runtime CDT
was slower in five of twelve pairs under this policy. Recheck
long inputs on an idle host at release. Other checks shared
this machine. The general, cycle and serialization probes lost
4,508, 4,436 and 4,412 bytes of text respectively. These are
development artifacts. Shipped size and general performance
remain unmeasured.

### Even-odd report replay (22 December 2026)

Keep [qualified replay](rustdoc-audit.md#even-odd-report-replay-22-december-2026)
and the shared-height check. The added work detects inconsistent
records before invoking geometric predicates and allows indexed
replay without copying coordinates. In 30 source comparisons the
original result and dispatch counts matched the compatibility path.
The new call matched its dispatch counts and distinguished eight
unresolved and four approximate decisions. Both policies rejected
all five additional forged records per policy. Another 30 warm
report and compatibility probes matched the parent's values, traces,
allocation requests, peak and retention. Integer replay allocated
nothing. Scalar work remains unbounded locally.

Linux x86-64, Rust 1.95.0, optimized probes with all Hypertri
features. Each cell gives median nanoseconds per direct call under
STRICT and APPROXIMATE_512 respectively. Each of 18 process triples
on CPU 18 used one of six balanced execution orders. Every iteration
checked its expected output. The qualified column checks the fresh
certainty and stage as well.

| Walk and query | Parent | Compatibility | Qualified |
| --- | ---: | ---: | ---: |
| Square interior | 294.6 / 294.3 | 333.9 / 334.1 | 331.8 / 331.4 |
| First edge boundary | 305.1 / 305.2 | 312.3 / 312.9 | 313.4 / 313.6 |
| Different query | 294.9 / 294.3 | 334.8 / 334.9 | 324.9 / 324.8 |
| 130 positions | 8,104.0 / 8,063.4 | 8,780.6 / 8,783.6 | 8,772.3 / 8,693.4 |

Revisit the direct-call slowdown at release. In exploratory builds
inlining helped the compatibility method but slowed the qualified
call. Reusing the turn iterator or separately scanning adjacent
pairs did not improve the qualified interior or long cases.
Retain the single validation pass. The direct timing binary's
text grew by 1,048 bytes for compatibility and another 948 for
the qualified probe. The heap probe grew by 1,064 bytes. These
are development measurements. Shipped size, indexed throughput
and general symbolic performance remain unmeasured.

### Ring turn receipts (22 December 2026)

Keep the [qualified ring view](rustdoc-audit.md#ring-turn-receipts-22-december-2026).
The atlas now records the weakest turn certainty and the highest
stage reached. All 33 measured final resource rows carried an
Exact note. The 26 binary64 and rational rows had depth two and
the seven symbolic rows depth three. One symbolic row reached the
timing ceiling before measurement and five were skipped. On the
parent another rational row reached the ceiling. The 32 shared
measurements agreed on heap requests, bytes, peak, retention and
residue. The warm closed integer triangle report allocated nothing.

Rust 1.95.0, Linux x86-64, optimized probes, all Hypertri features.
The columns show nanoseconds per strict call, medians from twelve
process triples in balanced order on CPU 18. Every timed iteration
compares the full result with its expected value. The first two
columns use the original summaries. The third retains qualification,
including independent area and turn decisions for reports.

| Walk and query | Parent | Current summary | Qualified |
| --- | ---: | ---: | ---: |
| Rectangle, turns | 181.4 | 178.6 | 186.2 |
| Rectangle, reversed indexed turns | 198.3 | 189.2 | 195.4 |
| Rectangle, report | 828.2 | 826.4 | 824.0 |
| 130 positions, turns | 22,880.5 | 22,521.7 | 22,441.3 |
| 130 positions, report | 38,612.2 | 38,182.4 | 38,087.4 |
| Opposing turns, report | 987.6 | 1,045.2 | 965.3 |
| Refined triangle, turns | 26,014.2 | 26,470.5 | 27,425.5 |
| Refined triangle, report | 40,114.3 | 40,959.5 | 42,620.6 |

Under APPROXIMATE_512 the opposing-turn report took 986.6, 1,045.7
and 965.3 ns respectively. The refined report took 40,156.0,
40,998.9 and 42,587.9 ns. Recheck both regressions at release
and when revisiting symbolic orientation. The original modulo
loop cost more on small integer turns with the new bookkeeping.
Inlining increased code size. Carrying two vertices helped some
turn scans but increased some full-report times. The retained
edge iterator shares one wrap rule between both scans and improved
the long and reversed integer cases in these probes.

Development text grew by 2,064 bytes in the trace probe, 2,012
in the timing probe calling the old API and 13,960 in the debug
atlas. The qualified timing probe adds 1,956 bytes relative to
the revised summary probe. The two final timing binaries matched
the corresponding experimental builds byte for byte. Small samples,
link layout and the different result types limit comparisons.
Shipped size and general speed remain unmeasured.

### Wide rational product storage (22 December 2026)

Keep the [running rational subtotals](rustdoc-audit.md#wide-rational-product-storage-22-december-2026).
This removes the live product table and its allocation failure.
An increasing denominator can require repeated multiplication of
both totals. Recheck long walks with growing coefficient widths
when revisiting the reducer or at release.

Rust 1.95.0 on Linux x86-64 with all Hypertri features. The heap
probe counts warm requests including reallocations. Peak is the
increase in live requested bytes over the input baseline. These
figures exclude allocator overhead, internal realloc copies, stack
and tracing. The scalar calls retained zero additional bytes.
The four-site example gave the same changes under both policies.

| Input | Requests before → after | Total bytes before → after | Peak bytes before → after |
| --- | ---: | ---: | ---: |
| Two cancelling wide products | 11 → 10 | 416 → 224 | 304 → 144 |
| 4,096 cancelling wide products | 14,352 → 14,341 | 704,520 → 311,496 | 229,472 → 216 |
| Mixed small fractions | 1,034 → 962 | 59,664 → 22,904 | 14,536 → 472 |
| Large odd denominators | 1,266 → 1,138 | 190,000 → 119,048 | 15,760 → 2,432 |
| Increasing powers of two | 2,897 → 2,059 | 209,256 → 99,632 | 36,472 → 840 |
| Wide XY area | 9 → 8 | 352 → 160 | 280 → 112 |
| Wide Earcut | 35 → 34 | 1,340 → 1,148 | 312 → 228 |

Optimized system allocator probes checked every result. The
medians below use 24 process triples on CPU 18 in balanced order.
The middle version owned the first two pairs inside the iterator.
The retained version borrows them for both passes. Its timing
binaries matched the final rebuild byte for byte.

| Nanoseconds per call | Parent | Owned | Borrowed |
| --- | ---: | ---: | ---: |
| 131 native products | 2,319.7 | 2,404.3 | 2,296.6 |
| Two cancelling wide products | 380.9 | 331.8 | 330.3 |
| 4,096 cancelling wide products | 597,485.5 | 485,106.8 | 468,152.0 |
| Large odd denominators | 515,090.5 | 417,460.6 | 421,348.5 |
| Reversed closed rectangle, strict | 231.0 | 235.3 | 181.4 |
| Reversed fractional ring, strict | 422.3 | 428.5 | 374.0 |
| Reversed wide ring, strict | 1,598.9 | 1,392.2 | 1,293.4 |
| Reversed wide ring, approximate policy | 1,596.7 | 1,390.3 | 1,296.3 |

The reversed wide timing case has different coordinates from
the storage fixture. Symbolic cases retained their allocations
and traces. Timing differences near parity on the triangle and
sparse 130-site walk are inconclusive.

The indexed ring probe's reducer reserved 1,144, 1,160 and 776
local stack bytes respectively. An earlier separate wide function
added a nested frame. These are individual prologues. Whole-call
stack use remains unmeasured. Development probe text changed
by −348 bytes for scalar timing, +592 with allocation tracking,
−1,136 for indexed timing, −876 for ring decisions and −676 for
mixed consumers. These probes do not measure shipped size or
establish general performance bounds.

### Projected area and ring reports (22 December 2026)

Keep the [checked ring storage and borrowed projection](rustdoc-audit.md#projected-ring-area-and-even-odd-reports-22-december-2026).
The callers gain typed storage diagnostics and reject inconsistent
reports. Explicit reports still reserve the full walk before testing
a boundary. Replay compares visited edges without allocating a second
report. Reconsider the cost of report construction and how often a
boundary stops traversal when revisiting that reservation or at release.

Rust 1.95.0 on Linux x86-64, optimized probes with all Hypertri features.
The table measures warm successful requests, including reallocations,
outside trace recording. Bytes exclude inputs, stack and allocator
overhead. The same changes occurred under both policies.

| Call | Requests before → after | Total bytes before → after | Peak live increase before → after |
| --- | ---: | ---: | ---: |
| 130-site XY projection | 1 → 0 | 12,480 → 0 | 12,480 → 0 |
| Four-site wide projection | 10 → 9 | 736 → 352 | 664 → 280 |
| Projected pi triangle | 28 → 25 | 2,646 → 2,208 | 1,672 → 1,336 |
| Direct pi triangle | 27 → 25 | 2,358 → 2,208 | 1,384 → 1,336 |
| Earcut pi triangle | 324 → 322 | 26,201 → 26,051 | 1,408 → 1,360 |
| Square report | 1 → 1 | 64 → 64 | 64 → 64 |
| Square replay | 1 → 0 | 64 → 0 | 64 → 0 |

The 32 alternating process pairs on CPU 18 gave these medians in
nanoseconds per call including equality with the warm result. The
two columns use STRICT and APPROXIMATE_512 respectively.

| Call | Strict before → after | Approximate before → after |
| --- | ---: | ---: |
| Square projection | 457.6 → 232.7 | 457.9 → 232.3 |
| 130-site projection | 9,157.6 → 1,576.7 | 9,154.0 → 1,576.9 |
| Direct pi triangle | 7,286.4 → 7,057.7 | 7,304.3 → 7,056.2 |
| Square location | 275.0 → 277.0 | 276.6 → 277.7 |
| Square report | 343.5 → 349.3 | 343.3 → 348.7 |
| Square replay | 363.1 → 300.2 | 362.4 → 300.0 |

Report construction took longer in 32 strict and 31 approximate
pairs. Keep the checked refusal path despite this cost. The earlier
12 pairs showed higher median cost on the symbolic case under both
policies. Concurrent builds and these small samples limit timing
claims. Development probe text sizes changed by −5,636 bytes
(mixed cases), −6,496 (ring), −1,060 (parity) and −14,604 (Earcut).
Shipped sizes and general workload performance remain unmeasured.

### Rational ring area (22 December 2026)

Keep the [borrowed walk and shared rational reducer](rustdoc-audit.md#rational-ring-area-without-native-term-buffers-22-december-2026).
Refusing temporary storage during an ordinary integer winding
decision previously aborted the caller. The native reducer uses
constant auxiliary space. The wide reducer still stores live terms.

Optimized Linux x86-64 probes with Rust 1.95.0 and all Hypertri
features measured the same heap changes under both policies.
Inputs, dispatch recording, stack and allocator overhead are
excluded. The table shows requested bytes including reallocations.

| Warm call | Requests before → after | Total bytes before → after | Peak live increase before → after |
| --- | ---: | ---: | ---: |
| Direct triangle area sign | 4 → 0 | 132 → 0 | 132 → 0 |
| Reversed 130-site area sign | 10 → 0 | 8,744 → 0 | 6,728 → 0 |
| Wide four-site area sign | 42 → 30 | 1,200 → 1,088 | 792 → 544 |
| Earcut with two collinear repairs | 13 → 9 | 551 → 411 | 180 → 152 |
| Earcut with a rectangular hole | 17 → 7 | 1,672 → 808 | 808 → 808 |
| Earcut with two holes | 168 → 153 | 8,592 → 7,296 | 1,344 → 1,344 |

All 20 HyperBREP cap runs saved ten requests and 864 cumulative
bytes on both first and warm calls. Peak and retained bytes stayed
equal. The development triangulation probe grew by 2,776 file bytes
and 1,792 text bytes. The ring probe grew by 2,072 and 1,124
respectively. These probes do not measure shipped artifacts.

Reject the initial wide schedule. Its warm indexed four-site
median rose from 1,649 to 1,893 ns under strict policy. Skipping
identity scaling brought it to 1,610 ns against 1,632 in the
trial and 1,695 against 1,655 during parallel builds. Under the
approximate policy those final builds measured 1,703 against
1,686 ns. Each comparison used 12 alternating process pairs.

After the builds, 32 alternating pairs measured 1,631 → 1,635 ns
under strict policy and 1,660 → 1,635 under approximate policy for
the same wide walk. These samples do not establish a wide-case
speedup. The translated 130-site walk with many live products
measured 15,682 → 8,290 and 15,718 → 8,291 ns respectively.
All timings include checking the exact receipt and exclude input
construction. They describe the warm reversed-index fixtures.

Recheck wide denominators, iterator costs and consumer storage on
changes to product scheduling or ring traversal and at release.

### Earcut storage and borrowed ring queries (22 December 2026)

Keep the [checked buffers and borrowed parity walk](rustdoc-audit.md#earcut-storage-and-borrowed-ring-queries-22-december-2026)
for recoverable polygon allocation and removal of unwanted report
storage. Reject the first directed hash set. Its five-site apex
case raised peak requested bytes from 304 to 360. Sorted directed
uses with face positions reduced that peak to 288 and preserved
duplicate rejection order.

On Linux x86-64 with Rust 1.95.0 and all Hypertri features, each
row had the same result under both policies. The first optimized
pair and four alternating repeats matched on triangle indices,
winding or diagnostics, certainty and complete warm dispatch traces.
Each call retained the same bytes through return. Counts include
reallocation. Peaks exclude inputs, allocator overhead and stack.

| Warm operation | Requests before → after | Peak live bytes before → after |
| --- | ---: | ---: |
| Rectangular hole | 21 → 17 | 1,424 → 808 |
| Collinear exterior and hole | 40 → 26 | 1,432 → 832 |
| Two holes | 200 → 168 | 2,648 → 1,344 |
| Two collinear repairs | 15 → 13 | 496 → 180 |
| Clockwise simple ring | 24 → 23 | 536 → 312 |
| Clockwise ring with apex | 12 → 11 | 304 → 288 |
| 130-site rectangle | 39 → 17 | 5,408 → 3,120 |

For both caps of the reloaded perforated prism, warm unrefined
HyperBREP peaks fell by 616 bytes for exact and one-segment meshes
and by 816 bytes for two segments. Refined peaks and all first-call
peaks stayed equal. The optimized development triangulation probe
fell by 10,176 file bytes and 7,724 GNU text bytes. The separate
membership probe fell by 1,040 file bytes and 872 text bytes, with
48 more data bytes and 832 more BSS bytes. No shipped-size or
timing claim. Recheck after incidence, report or polygon storage
changes and at the next release.

### Trimmed face mesh storage (22 December 2026)

Keep the [checked mesh reservations](rustdoc-audit.md#trimmed-face-mesh-storage-22-december-2026)
for recoverable allocation failure and isolated scalar caches.
Dropping the point copy and flat indices after triangulation reduced
peak live requested bytes. All 20 cases retained the parent’s request
sequence on warm calls. Counts, total requested bytes and net retained
bytes matched on both first and warm calls. Five pairs per case
included four alternating repeats with the optimized public probe
on Linux x86-64, Rust 1.95.0, all features.

| Mesh of either perforated cap | First peak bytes saved | Warm peak bytes before | Warm peak bytes after |
| --- | ---: | ---: | ---: |
| Exact or one segment per edge, no refinement | 960 | 3,080 | 2,968 |
| Two segments, no refinement | 1,920 | 6,152 | 5,048 |
| Two segments, one refinement | 1,920 | 16,520 | 14,600 |
| Three segments, two refinements | 3,072 | 85,496 | 82,424 |

Peaks are above the live baseline of the call through the returned
mesh, excluding stack and allocator overhead. GNU text for the
development probe fell by 7,852 bytes to 25,291,589. Data grew by
eight bytes and BSS fell by 296. No shipped-size or timing claim.
Recheck at the next release or when scalar caches, triangle storage
or subdivision change.

### Convex shell storage (22 December 2026)

Keep the [checked convex proofs](rustdoc-audit.md#convex-shell-storage-22-december-2026)
for typed failure and reuse of represented points. On Linux x86-64
with Rust 1.95.0 and all features, five alternating pairs per box
and policy gave the same requested heap counts in every pair. The
warm ordinary proof fell from 38 requests to 27 and from 576 to
520 peak live bytes. The warm partitioned proof fell from 1,243
requests to 1,242 and from 4,432 to 2,256 peak live bytes.
First calls saved the same peak bytes. Neither proof retained
additional bytes. Measurements exclude the staged input, allocator
overhead and stack.

For the partitioned box, admitting and finishing a staged shell
requested 5,944 fewer bytes in total, as did decoding and validating
the archive. Peak and retained bytes stayed equal at each stage.
The ordinary box takes the prism path and both stages matched.
The optimized development test probe used identical test sources.
GNU text decreased by 27,696 bytes to 37,551,786, data grew by
2,016 and BSS decreased by 2,976. No shipped-size or timing claim.
Recheck at the next release or after changes to plane grouping
or point storage.

### Cavity proof storage (22 December 2026)

Keep [checked cavity proof storage](rustdoc-audit.md#cavity-proof-storage-22-december-2026)
for typed refusal and retry. Reject the first retention strategy.
Reserving every inward meridian before reconstructing the first one
increased peak live requests by 56 bytes in the one- and five-cavity
construction probes. Checking growth when appending a proved profile
preserved the parent's measured peak and retained bytes.

On Linux x86-64 with Rust 1.95.0 and all features, compare
`c1176caa1` with the revision using checked growth. The development
probe builds spherical, planar and revolved solids with zero, one,
two and five cavities and reloads their native archives. Under strict
and approximate ambient policies the 48 completed comparisons matched
on certification, ordered serialization, volume and dispatch traces.
The builders enforce strict topology in both scopes.

For all 144 warm allocator samples, the live peak above the starting
baseline and the bytes retained with the returned model matched.
Two planar cavities requested 576 fewer bytes in total. Five requested
2,016 fewer bytes and avoided one growth call. Other rows matched.
These figures count requested layouts, including reallocation sizes.
They exclude allocator overhead, stack and the cost of the prepared
inputs. The curved-prism projection has a separate refusal and dispatch
test outside this heap comparison.

For each family and count, sum the four median times for construction
and reload under both policies over twelve alternating pairs pinned
to CPU 19. The measured changes ranged from −0.79% to +0.63% with
concurrent validation on this host. No speedup claim. The counting
probe's GNU text size grew by 1,112 bytes to 25,011,097. The timing
probe also grew by 1,112 text bytes. Neither is a shipped artifact.
Revisit the table lifetimes at the next release or when changing
meridian reconstruction or prism chart storage.

### Linear quotient storage (22 December 2026)

Keep [caller-provided storage for synthetic division](rustdoc-audit.md#linear-quotient-storage-22-december-2026).
It lets the curve kernels report the refusal of a quotient buffer
before publishing roots or contacts. The fixed quadratic line kernel
uses two stack slots. Other kernels reserve each quotient separately.
Compared with `7a713c157`, the Linux x86-64 development probe's text
grew from 5,727,489 to 5,733,709 bytes (+6,220). The probe did not
measure shipped images or completion times.

For xⁿ(2x−1), isolate on [0,1] and classify both roots. On both
policies the two builds matched on all four calls per n, including
the first. Selected repeat measurements from the counting allocator
follow. Requested bytes include growth through reallocation.

| n | Allocations | Reallocations | Requested bytes | Peak additional live bytes |
| --- | --- | --- | --- | --- |
| 1 | 91 | 3 | 4,030 | 1,464 |
| 8 | 127 | 3 | 9,814 | 1,464 |
| 32 | 199 | 3 | 64,534 | 3,314 |

The measured repeats retained 98 bytes with the result live and
zero after dropping it. Construction, tracing and the lifetime of
the input polynomial were outside these windows. Revisit reuse of
the coefficient vector at the next release or when the polynomial
storage contract changes. An in-place strategy would also need to
account for capacity retained after repeated deflations.

### Mixed angle projection (22 December 2026)

Keep [signed coordinate reuse](rustdoc-audit.md#mixed-angle-projection-22-december-2026).
It proves additional exact reflected sums at the existing atom,
work and coefficient limits. Relative to `cbd5d16b3`, GNU size
reported 5,984 more text bytes in the Linux x86-64 development
heap probe (2,694,311 to 2,700,295). Shipped sizes and completion
times were unmeasured.

Each query projects seven plus n sines and their full-turn
reflections. The first s angles have a √2 factor. Both revisions
certified the following cases on each of three calls after startup.
Allocation counts exclude reallocations. Requested bytes include
reallocation growth.

| n | s | Allocations before → after | Requested bytes | Peak live growth in bytes |
| --- | --- | --- | --- | --- |
| 8 | 8 | 2,829 → 1,589 | 129,621 → 86,373 | 24,048 → 22,160 |
| 15 | 8 | 6,033 → 3,337 | 293,584 → 169,248 | 35,102 → 33,214 |
| 15 | 15 | 8,651 → 4,261 | 351,094 → 201,131 | 48,912 → 47,024 |
| 16 | 0 | 3,415 → 3,415 | 175,100 → 175,100 | 29,560 → 29,560 |

At n = 16 and s = 1, 8 and 16, only the new proof completed.
The three queries requested 173,282, 182,569 and 218,257 bytes
respectively. Peaks were 29,794, 35,357 and 48,034 bytes. Each
repeat returned to its starting heap usage after dropping the
result. Initial calls were measured separately and can retain
state. Inputs stayed alive throughout each group of four calls.
Revisit multi-term scans and temporary quotient copies at the
next release or change to the recognition limits.

### Rational angle reflections (22 December 2026)

Keep the [signed projection](rustdoc-audit.md#rational-angle-reflections-22-december-2026).
It completes strict checks for the mirrored latitude fixtures and
preserves compact rational angle kernels. Relative to `8b3b66f07`,
linked text in the x86-64 Linux development probe grew by 16,660
bytes (3,046,802 to 3,063,462). Shipped image sizes were unmeasured.

On three repetitions after startup, both revisions certified the
two coordinates at τ − 1 using three allocations, 152 requested
bytes, 144 peak bytes and no residue. At τ + t for t = 1/3, 6/7,
8 and 1 both certified the two coordinates without allocating.

For τ − t at 1/3, 6/7 and 8, only the new proof completed. The two
comparisons requested 85,169, 97,281 and 108,783 bytes respectively.
Peak live growth was 2,637, 2,637 and 4,282 bytes. Input objects
remained live with 576, 576 and 1,200 bytes of growth after dropping
the results. These figures exclude construction and final input
destruction. The prior undecided runs provide no comparable completion
time. Revisit the charged pair scan for many distinct coordinates
at the next release or change to the recognition limits.

### Prism cap storage and replay (22 December 2026)

Keep the [checked cap and connector tables](rustdoc-audit.md#prism-cap-storage-and-replay-22-december-2026).
Tests and process-level refusals distinguish exhaustion during
construction from exhaustion while rebuilding validation evidence.
The compact incidence map avoids allocating a list for each edge.
Reuse the outgoing table for traversal. Keep plane group growth
in its own frame. An earlier version increased measured stack by
48 bytes on two small lofts.

Compared with `a35a0cd0a` on Linux x86-64, all 16 construction
workloads matched serialized models, exact checks and warm dispatch
traces under STRICT and APPROXIMATE_512. Probes counted allocator
requests during construction with the result alive. Peak and retained
requested bytes matched. Calls fell by 565 for a through-hole prism
(36,548 fewer requested bytes), 176 for a cavity (9,448 bytes) and
37,292 for a nine-section scaling loft (2,456,112 bytes). Revolution
was unchanged. Cylinder JSON load and validation saved 157 calls and
8,960 requested bytes, with matching archives and traces. Across 16
runs per build per workload on a 2 MiB worker stack, maximum observed
use fell by 16 bytes on two-section translating and scaling lofts
and matched elsewhere. Some nine-section readings varied in both
builds. These 512 readings cover the STRICT probe with fixture setup
and drop. They do not bound general stack use.

Six alternating pairs with 32 samples each gave a median change of
−1.52% across 32 construction and drop medians (−8.93% to −0.09%).
Two concurrent pairs with exchanged cores kept all 66 kernel checksums
and nine similarity results and receipts. Kernel median changes were
−0.74% and +0.49%, similarity +14.73% and +0.91%.
Two serial pairs on one core with reversed order preserved the
same results. Their kernel medians changed by +0.13% and −0.30%
(range −6.52% to +7.98%), similarity by −0.81% and −0.42%.
The two spline loft cases took 1.12–2.64% longer in both serial
runs. Homothetic loft took 5.61–6.52% less time and cylinder
1.04–1.49% less. These cases include measurement and classification.
Host load varied. No general timing improvement is established.

Direct probes gained 340–688 text bytes and 105–188 disassembled
instructions while losing 2,024–2,376 file bytes. Kernel and similarity
each lost 1,060 text bytes and 196 instructions in direct builds.
Cargo bench files shrank by 4,144 and 4,128 bytes respectively.
All are development executables. Shipped binary size remains unmeasured.

Declined eager reservation of loft edge sets. In a separate debug
experiment it saved 7, 25 and 94 calls on valid three-, nine- and
32-section lofts without changing peak bytes. Identical caps still
declined without allocation. A duplicate wall added 20 peak bytes
with eager reservation and a skipped level at 32 sections raised
the observed peak from 15,456–16,732 to 17,832 bytes.

### Loft section storage and replay (22 December 2026)

Keep the [checked profile and span tables](rustdoc-audit.md#loft-section-storage-and-replay-22-december-2026).
The parent aborted on selected refusals. The new paths report
numeric exhaustion through the builder or replay error and allow
retry. Borrowing the cap frame and wall corners also avoids
copying complete supports during recognition.

The Linux x86-64 release comparison against `f9c539cd0` matched
native bytes and dispatch counts for 16 inputs in both enclosing
policies. Savings per construction agreed on first and repeated
calls. Each row lists section counts in the order measured.
Bytes are requested sizes summed over the call, excluding allocator
overhead, validation by the probe and serialization.

| Input | Sections | Fewer allocation calls | Fewer requested bytes |
| --- | --- | ---: | ---: |
| Translation | 2, 3, 9 | 82, 533, 1,852 | 3,864, 25,380, 88,644 |
| Quarter turns | 2, 3, 9 | 102, 240, 839 | 6,968, 16,092, 59,388 |
| Alternating scales | 2, 3, 9 | 138, 761, 25,168 | 6,480, 35,988, 1,164,660 |
| Translation and turns | 4, 9 | 296, 743 | 18,444, 46,204 |
| Cavity | — | 95 | 3,900 |
| Prism | — | 167 | 7,680 |
| Sweep | — | 24 | 1,332 |
| Revolution | — | 0 | 240 |
| Cylinder | — | 41 | 1,836 |

Net live bytes at return were unchanged with the model still live.
Peak growth fell 88 bytes for nine turning sections and 72 bytes
for revolution. Other peaks were unchanged. On a strict 2 MiB
worker including input preparation and drop, the deepest modified
stack position fell by up to 4,176 bytes or stayed unchanged.

The first four paired runs of 32 warm constructions with drop
per input and policy gave a median change of −1.52% across 32
rows (−9.95% to +9.77%). Six more pairs gave −1.40% (−10.43%
to +0.92%). The largest initial slowdown was the second policy
on nine scaling sections. On repeat, revolution was slowest
relative to the parent. Other validation was running concurrently.

All 66 Cargo kernel checksums and nine similarity outcomes and
receipts matched in two runs on exchanged cores. Kernel median
times changed by −0.22% and −0.84%, similarity by −0.11% and
−0.72%. The three loft construction, measurement and classification
cases took 1.81–2.98% less time. Individual kernel cases ranged
from −37.37% to +4.00%. Recheck under controlled load before
making a general speed claim.

Net Rust source grew by 229 lines including tests and documentation.
The three probes gained 4,112–4,224 text bytes, 523–530 disassembled
instructions and 1,016–1,136 file bytes. Kernel gained 3,820 text
bytes and 856 file bytes. Similarity lost 4,232 text bytes and
8,608 file bytes under Cargo (8,632 file bytes with direct linkage).
Direct builds gained 477 kernel instructions and lost 1,211 similarity
instructions. These are development executables. Shipped binary
size remains unmeasured here.

### Model transform storage and sweep evidence (22 December 2026)

Keep [checked arena transport](rustdoc-audit.md#model-transform-storage-and-sweep-evidence-22-december-2026).
The parent aborted on selected allocation refusals. Failed table
reservations now return typed errors and leave the source reusable.
The optimized Linux x86-64 comparison against `08c91ef9b` matched
certified results, native bytes and predicate counts across 50
model and map combinations under both enclosing policies.

Savings in allocation calls and bytes were the same on first
and repeated transforms. Peak and retained growth count live
requested bytes relative to entry, with the result still alive.
These measurements exclude allocator overhead and RSS.

| Workload | Calls | Requested | Peak | Retained |
| --- | ---: | ---: | ---: | ---: |
| Sphere | 0 | 16,128 | 16,128 | 16,128 |
| Cylinder or frustum under a similarity | 3 | 16,944 | 16,176 | 16,176 |
| Axially stretched cylinder with or without reflection | 58 | 31,552 | 30,784 | 16,176 |
| Torus | 5 | 18,304 | 16,128 | 16,128 |
| Polygon or path prism, curve sweep | 7 | 18,552 | 16,280 | 16,280 |
| Loft | 7 | 19,192 | 16,920 | 16,920 |
| Cavity | 7 | 18,536 | 16,264 | 16,264 |
| Polygon, contour or path revolution | 8 | 21,296 | 16,272 | 16,272 |

Including input construction left all 100 observed stack peaks
unchanged. On a worker given an existing model, the first version
added up to 512 bytes. Separating final arena publication from
carrier and proof transport reduced every observed peak by
1,328–4,576 bytes against the parent. These are fixture measurements
with a 2 MiB stack.

Net Rust source grew by 553 lines including tests and documentation.
The four optimized probes lost 18,628–18,668 text bytes, 3,822
disassembled instructions and 26,192–26,544 file bytes each.
The directly linked kernel and similarity benchmarks gained 20,560
and 20,556 text bytes respectively, each adding 3,487 instructions
and 18,592 file bytes. These are development executables. No shipped
image was measured.

Four and twelve alternating pairs of 32 warm transforms with drop
gave median changes across the 100 policy rows of −4.01% and −4.04%.
The longer series ranged from −14.54% to +5.52%. Its two slower
rows were reflected spheres in the second policy position. With
512 samples per process, both maps and policies took 6.59–7.67%
less time. Changing policy order on that longer loop also favored
the candidate. Keep the short-run discrepancy open.

All 64 kernel checksums and nine similarity outcomes and receipts
matched. Similarity allocation counts and requested bytes fell in
every case. Concurrent direct runs during validation had kernel
median changes of −36.15% and +0.96% and similarity changes of
+0.76% and +0.82%. With less load, exchanging cores gave +0.59%
and +0.38% for kernel and +0.28% and +0.69% for similarity.
NURBS patch construction in the full kernel benchmark was
13.74–14.60% slower in this pair. Running the patch loops
alone on one CPU gave a 1.30% lower median for NURBS and a
0.51% lower median for rational Bézier. Both full Cargo benchmark
runs also gave lower NURBS times (−0.61% and −1.26%).
Cargo's two extra chordal cases brought the kernel total to 66.
All matched, with median changes of −0.15% and +0.19%. Similarity
medians changed by −0.60% and −0.19%.
The Cargo kernel and similarity executables grew by 18,640 and
18,600 file bytes respectively. Retain the explicit failure and
retry contract. Recheck the timing variability at phase close
before drawing conclusions about speed.

### Shell storage and contour orientation (22 December 2026)

Keep [checked shell construction](rustdoc-audit.md#shell-storage-and-contour-orientation-22-december-2026)
and preserve the authored fill rule through planar reversal. Against
`e16ce931b` on optimized Linux x86-64 with all features, eleven
public workloads retained native bytes, certified completion and
predicate counts under both enclosing policies. One lower-level
scalar count now follows arena order in place of random hash order.

Savings in calls, requested bytes, peak live growth and retained
growth with the result alive were the same on first and repeated
construction. Values exclude allocator overhead, stack and RSS.

| Workload | Calls | Requested | Peak | Retained |
| --- | ---: | ---: | ---: | ---: |
| Cylinder | 2 | 32 | 0 | 0 |
| Frustum | 4 | 232 | 1,696 | 0 |
| Torus | 3 | 240 | 2,688 | 0 |
| Prism with hole | 26 | 600 | 40 | 40 |
| Path with hole | 11 | 372 | 12 | 0 |
| Loft | 3 | 80 | 1,784 | 24 |
| Sweep | 5 | 120 | 32 | 32 |
| Enclosed cavity | 126 | 6,928 | 88 | 48 |
| Polygon revolution | 54 | 17,260 | 12 | 12 |
| Contour revolution | 56 | 17,428 | 180 | 12 |
| Path revolution | 56 | 17,284 | 36 | 12 |

The first path version added 372 bytes to the peak. Release its
normalized paths before final validation. An intermediate version
also added 208, 128 and 16 stack bytes for the frustum, torus and
loft. Separating face staging from validation reduced those peaks
by 2,944, 2,640 and 1,888 bytes against the parent. No measured
stack peak grew. A byte sentinel below the Linux worker harness
covered input setup, both policies, construction and drop in three
fresh processes per case. The largest observed extent was 51,944
bytes on a 2 MiB thread. This measures touched bytes for these
inputs and excludes the parent thread.

Native model or trim bytes and traces matched on 23 additional
cases. A batch saved 30 calls and 592 requested bytes. Union,
difference and intersection saved 10, 20 and 10 calls respectively.
The 112 contact traces and 224 allocation rows matched. Linked
text grew by 108 to 29,940 bytes across eleven development probes,
20,108 bytes for the kernel benchmark and 25,076 bytes for analytic
similarity. Recheck on shipped workloads.

Across 22 constructor and policy comparisons with 128 samples per
revision, the median change was −0.79% and −1.08% on two cores.
All 64 kernel and nine analytic checksums or result records matched
on each paired run. Kernel medians changed by −0.23% and −0.06%
during compilation. Repeating on the same two cores gave −42.42%
and −0.50% while tests were active. A different pair with fewer
active tests gave −0.60% and +0.30%, with individual changes
from −7.05% to +12.48%. Analytic medians on the last pair were
−0.12% and −0.84%. The large variation limits timing conclusions.

### Borrowed solid proofs and native contour copies (22 December 2026)

Keep [checked proof transfer](rustdoc-audit.md#borrowed-solid-proofs-and-native-contour-copies-22-december-2026).
The parent aborted at 20 selected allocation sites in public
edits. A refused proof array now returns a typed error and the
original model supports retry. Reserve native contour segments in
Hypercurve so the copy retains its proof state and shared evidence.

Compared with `51cd3bcee` on optimized Linux x86-64 with all features
under both enclosing policies. Eleven complete edit workloads had
identical native bytes, dispatch traces, allocation counts, requested
bytes, peak live growth and retained growth. Five changed request
order because the checked collector reads the first element before
reserving. Allocation sizes matched as multisets. Across 23 other
workloads, native model or trim bytes and dispatch traces matched.
One transformed subset saved 1,312 requested, peak and retained
bytes. Other allocation metrics and 112 contact traces matched.
Growth is relative to entry, excluding RSS, allocator overhead and
stack.

The first checked version returned the entire proof bundle through
a temporary result. Staging directly reduced the combined stack
adjustments in the copy and transfer prologues from 21,840 to
14,096 bytes. The original copy used 13,720 bytes. These figures
describe specific instructions in the timing probe, excluding
saves, deeper calls and runtime stack measurements. Linked text
grew by 1,516 to 34,316 bytes across twelve development probes and
by 30,604 and 31,124 bytes in the kernel and analytic similarity
benchmarks.

After other jobs finished, 1,024 samples per revision, model and
policy gave a median change of +0.83% across the 22 edit timings.
The range was −1.15% to +3.07%. The spherical cavity medians ranged from 8,295 to
8,593 nanoseconds across policies and revisions. Recheck
small edits and graph cap copies on the release targets.
All 64 kernel checksums and nine analytic outcomes and receipts
matched. The initial kernel median changed by +21.46% during
compilation. Paired runs with exchanged cores after the tests
gave −0.34% and −0.27% for the kernel, −0.38% and +0.57% for
analytic similarity. Treat these as local observations.

### Certified wire charts and wall corners (22 December 2026)

Keep [original line restrictions](rustdoc-audit.md#certified-wire-charts-and-wall-corners-22-december-2026)
in HyperBREP. Validating a certified loop no longer replaces a
collapsed endpoint with the next start or loses split lineage.
Eliminating replacement also removes a scan of every staged use per
line. Reserve seven fresh incidence tables from full replay counts.
Create four shared scalar corners per extrusion wall at construction.

Compared with `71154706b` on Linux x86-64, optimized with all features
under both enclosing policies. Complete native bytes matched.
Peak and retained columns measure growth relative to entry, with
the result live at return. Positive numbers are savings. Counts
exclude allocator overhead, stack and RSS.

| Operation | Allocation calls | Requested bytes | Peak bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Multi-body union | 204 | 44,160 | 1,920 | 960 |
| Difference | 570 | 138,432 | 22,052 | 2,880 |
| Intersection | 312 | 77,568 | 18,432 | 1,920 |
| Stitch | 36 | 11,136 | 1,744 | 1,744 |
| Face partition, first call | −449 | 31,160 | 96 | 96 |
| Face partition, warm | −359 | 44,696 | 12,600 | 12,600 |
| Box subdivision | 39 | 17,056 | 9,328 | 6,064 |
| Cylinder subdivision | 28 | 13,576 | 5,888 | 4,432 |
| Torus subdivision | 51 | 53,312 | 22,544 | 19,232 |

The other 15 workloads matched on these measures. The first
line retention patch increased first-call partition retention by
2,328 bytes. Exact reservation addressed this. Wall corner sharing
removed remaining increases in all three box Booleans. Warm
extrusions at 4, 16, 64 and 128 sides saved at least 5,520 requested
bytes and 928 retained bytes per side. The 128-side case saved
722,520 requested bytes. Median elapsed time fell by 3.91% to
7.52% across these extrusions and by 1.58% to 5.17% across the
box operations. Partition changed by less than 0.15%. Revisit
allocation counts on longer chains of mixed face partitions.

The scalar traces changed with chart preservation and sharing.
Every measured Hyperlimit path count matched. The 64 kernel
checksums and nine analytic similarity results and receipts
matched. The clipped void matrix saved 8,272,512 requested bytes.
Linked text for ten probes changed by −3,568 to +392 bytes.
Each benchmark saved 2,800 bytes of text. These are development
binaries. Across 22 constructor comparisons the median change was
+0.62% with allocation counting and +0.19% without it. The
paired kernel median changed by −36.36% and +0.02% on the first
two runs during other work. After compilation finished, repeating
with the same core exchange gave −0.69% and −0.55%. Treat these
as local timings. Recheck on the release workloads.

### Topology incidence and certified line wires (22 December 2026)

Keep [checked carrier staging and atomic wire construction](rustdoc-audit.md#topology-incidence-and-certified-line-wires-22-december-2026).
A refusal now leaves every reverse link intact, even at the second
endpoint. A malformed final chord leaves the previous carriers in
place. Skip replacement storage for mixed or shared charts. Store
completed handles in the checked scratch array. An intermediate
version storing full line segments increased requested bytes in
eight of 23 workloads.

Compared with `254fc69f6` on Linux x86-64, optimized HyperBREP with
all features under both enclosing policies. Native outputs and warm
dispatch traces matched. For each call, requested bytes fell by
768 for multi-body union, 2,688 for difference, 1,536 for intersection,
352 for stitching, 640 for partition and 160, 80 and 160 for box,
cylinder and torus subdivision. Stitching saved one allocation and
partition saved two. The other 15 workloads matched. Extruding
4, 16, 64 and 128 consecutive integer points on the parabola
closed by a chord saved 96 requested bytes per side. Verified
the complete archives and height-three volumes. Peak live and
retained growth matched in these observations. Replacements can
keep old and new curves live together during staging. These
measurements exclude allocator overhead, stack and RSS.

Across ten development probes, linked text changed by −16 to
+3,380 bytes. The two benchmark binaries grew by 2,104 bytes of
text each. All 64 kernel checksums and nine analytic similarity
outcomes and receipts matched. Similarity saved 101,216 requested
bytes across the clipped void matrix and ten requests on selected
cycles. Recheck staging costs at release. The median of 22 warm
timing changes was −1.71% with counting, +2.18% without counting
and +1.55% when reversing run order on another core. That repeat
ranged from +0.93% to +4.77%, highest for the small sphere.
The first kernel runs varied substantially with concurrent work.
The paired median changed by +67.92%, then by +0.59% with cores
exchanged. After the other builds finished, repeating these two
comparisons gave +0.17% and +0.38%.
Treat the small constructor slowdown as an open cost of the
checked failure paths. Separate the cost of growth checks from
chart sharing and reconstruction on longer profiles.

### Topology builder ownership and proof tables (22 December 2026)

Keep [checked topology admission and commit](rustdoc-audit.md#topology-builder-ownership-and-proof-tables-22-december-2026).
Reserve the record and its ownership or proof slot before claiming
children. Reuse the face duplicate set during connectivity checks.
Move each reusable proof into its final slot. Allocate one slot per
solid for each family and one owner per use, wire and face.

Savings below compare the first two completed calls with `787af3960`
on x86-64 Linux. Each row agreed under both policies. The probes
measure requested heap bytes with the complete model live. Peak
and retained growth exclude stack, allocator overhead and RSS.

| Fixture | Fewer requests | Fewer requested bytes | Lower peak bytes | Fewer retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Sphere | 4 | 18,164 | 19,097 | 18,084 |
| Hollow sphere, construction or replay | 8 | 18,368 | 19,321 | 18,080 |
| Two extrusions | 78 | 15,776 | 13,058 | 12,144 |
| Two stitched NURBS patches | 17 | 732 | 40 | 16 |
| 65 coincident sheet faces | 193 | 144,636 | 40 | 1,512 |
| Clipped box difference | 272 | 43,576 | 22,362 | 6,360 |
| Retained graph partition | 184 | 82,496 | 18,128 | 36,160 |

All ten development probes shrank, by 824 to 19,968 bytes.
Shipped size remains unmeasured. Native models, trim records and
warmed dispatch traces matched. The sheet benchmark includes all
65 faces sharing four edges. During concurrent builds its warm
medians rose 8.41% and 46.09% over 16 alternating process pairs.
With 24 pairs after compilation they fell 7.06% and 7.18% on CPU 18.
Without the allocation wrapper on CPU 19 they fell 9.26% and 9.35%.
The uninstrumented single Bézier timings ranged from 6.05% faster
to 7.23% slower. Repeat on isolated cores before claiming speedups.

For translation of 2, 8 and 32 disjoint prisms, compared one selected
body, all selected bodies and the backing model alone. Each selection
added exactly one allocation of four bytes per selected ID to the same
model transform. Under strict policy the 32-prism medians across 33
warm calls were 2.299, 2.297 and 2.293 ms respectively. The one-body
case still transported all 32 prisms. Verified each selected index,
volume and three point locations, and matched native model bytes across
the three calls. The cost comparison held under both policies and
on both revisions. It does not explain the earlier timing difference
between versions of the two-prism fixture.

The 64 kernel workloads retained their checksums and all nine
similarity workloads retained their receipts. Median kernel timing
changes were +19.76% during compilation, −0.62% when paired across
CPUs 17 and 18, and +1.32% with cores exchanged. Six alternating
pairs on CPU 17 gave median changes of +0.21% for the cuboid,
−4.97% for the cylinder, −10.02% for the sphere, −2.95% for the
frustum and −3.66% for the torus. The paired quartiles for the
cuboid, cylinder and torus crossed zero. Keep separate timing of
admission and queries open, particularly on these three primitives.

### Constructor selections and tensor boundaries (22 December 2026)

Keep [checked body and sheet publication](rustdoc-audit.md#constructor-selections-and-tensor-boundaries-22-december-2026).
Move the tensor net into its surface and copy just the perimeter.
Borrow controls and weights to compare complete boundaries. Reuse
the matched edge slot when assigning traversal. On x86-64 Linux,
the first two calls under each policy saved the following amounts.

| Open sheet | Fewer allocations | Fewer requested bytes | Fewer peak bytes |
| --- | ---: | ---: | ---: |
| Rational Bézier | 8 | 1,808 | 1,232 |
| Clamped NURBS | 10 | 2,288 | 1,712 |
| Two Bézier patches | 18 | 6,544 | 1,744 |
| Two NURBS patches | 24 | 7,888 | 1,744 |

Each rectangle used two rows of three controls. The second
patch scaled every weight by three. Retained bytes with the model
live after consuming the selection stayed equal. The sphere, batch
extrusion and two transforms had unchanged allocation counts and
bytes. Native models and warmed dispatch traces matched the parent.
The construction probe shrank by 43,688 bytes. Nine other development
executables shrank by 5,144 to 8,624 bytes. Shipped size, stack
and RSS remain unmeasured.

Warm medians from 16 alternating process pairs on CPU 17 ranged
from 0.72% faster to 2.16% slower. With 24 pairs on CPU 18 and the
allocator wrapper installed, the two NURBS patches took 1.56–1.59%
longer. Without the wrapper the difference fell to 0.25–0.26% and
paired quartiles crossed zero. Translation of one selected prism
in a two-prism model remained 1.24–1.48% slower without the wrapper.
Recheck this cost across larger selections. These probes include
whole-model transport, selection publication and destruction.

The nine similarity cases retained their receipts. The profile
family case saved 20 allocations and 5,600 requested bytes. All 64
kernel cases kept their checksums. The median of their individual
timing changes was +0.06%. The first five primitive workloads took
8.85–14.59% longer in that run. On six alternating
pairs of the same binaries the median changes were −2.45% for
the cuboid, +1.43% for the cylinder, +0.64% for the sphere,
+1.63% for the frustum and +3.58% for the torus. Revisit the
cylinder, frustum and torus with separate construction, measurement
and classification timings. Their paired quartiles remained positive.
Keep the new typed storage failures and track this cost as open.
Other checks overlapped the initial runs. These observations do
not establish a general speed or memory bound.

### Boolean components and planar conics (22 December 2026)

Keep [checked component and conic storage](rustdoc-audit.md#boolean-components-and-planar-conics-22-december-2026).
Stream union inputs, reuse buffers between successive cuts and
append pair results directly. Borrow rational span nets while joining
the clipped sections. The x86-64 Linux comparisons below use one box
and two separated cutters, a four-quarter sphere section and a second
sphere cut through a box edge.

| Fixture | Fewer allocations | Fewer requested bytes | Fewer peak bytes | Fewer retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Union | 1 | 48 | 48 | 0 |
| Intersection | 2 | 32 | 0 | 0 |
| Difference | 4 | 144 | 0 | 0 |
| Four quarters | 14 | 6,352 | 0 | 1,344 |
| Edge section | 8 | 3,104 | 0 | 768 |

Both policies, both graph operand orders and the first two calls
agreed on each saving. Model archives, graph trim records and warm
dispatch traces matched. The native circle section and the previous
disjoint union, partition, stitching, contact and split fixtures
showed no change in these allocation columns.

On CPU 17, warm medians over 16 alternating process pairs during
compilation ranged from 35.80% faster to 4.03% slower. A repeat
after the release tests used 24 pairs, with 384 timings per Boolean
operation and policy and 120 per graph, policy and order. Median
times fell 0.69–1.05% on the box operations and 0.10–0.33% on
the graphs. Several paired graph ranges crossed zero. Other checks
were running in both trials. Treat these as observations only.

The multi-body development executable shrank by 1,584 bytes and
the four-quarter probe by 4,520. The edge split probe grew by 64
bytes. Six other development probes shrank by 312 to 5,136 bytes.
Shipped size, stack and RSS remain unmeasured. Revisit temporary
component capacity after a large split followed by removal, and
the cubic join search on faces with many disconnected trims.

### Solid transfer storage (22 December 2026)

Keep [checked solid transfer](rustdoc-audit.md#solid-transfer-storage-22-december-2026).
One source-indexed table per record family serves both reachability
and relocation. A staged wire takes the caller’s directed uses by move.
Selection still requires space proportional to the source arena.

Measured the following savings per call on x86-64 Linux. Timing
columns give the percent change in median elapsed time. Negative
values mean faster completion on these fixtures.

| Operation | Fewer requests | Fewer requested bytes | Strict % | Approximate 512 % |
| --- | ---: | ---: | ---: | ---: |
| Disjoint box union | 60 | 2,504 | −4.20 | −4.09 |
| Cuboid edge split | 23 | 1,576 | −1.64 | −1.44 |
| Cylinder edge split | 21 | 1,368 | −1.10 | −0.93 |
| Torus edge split | 42 | 5,136 | −1.83 | −1.71 |

The first two calls agreed on the allocation savings under both
policies. Peak and retained net growth matched. The sphere and box
partition saved 93 requests, 5,656 requested bytes and 64 peak bytes.
The NURBS prism stitch saved six requests and 96 bytes. Neither changed
retained growth. Serialized models and warmed dispatch traces matched.
Sixteen alternating pairs on CPU 17 yielded 256 timings per policy
and fixture during other checks. These timings give no general bound.

The union and split development executables shrank by 5,496 and 3,248
bytes respectively. Four related probes shrank by 1,752 to 2,128 bytes.
Shipped size, stack and RSS remain unmeasured. Revisit sparse selections
on large arenas and mixed curves where an initial line can reserve
scratch space for a full wire before the first nonlinear segment.

### Edge subdivision storage (22 December 2026)

Keep [checked subdivision](rustdoc-audit.md#edge-subdivision-storage-22-december-2026).
The split stages four record families and the affected cycles,
preserving the original slots and directed uses through full replay.
Each row reports reductions per completed split. The final columns
show median elapsed changes in percent under STRICT and APPROXIMATE_512.

| Fixture | Fewer requests | Fewer requested bytes | Lower peak net bytes | STRICT | APPROXIMATE_512 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Cuboid | 64 | 20,625 | 14,257 | −10.05 | −20.99 |
| Cylinder | 64 | 20,601 | 14,233 | −4.40 | −4.12 |
| Torus | 112 | 41,601 | 26,241 | −1.92 | −1.25 |

First and second calls agreed on the reductions with unchanged
retained net growth. Volumes, serialized models and warm dispatch
traces matched on both policies. Sixteen alternating pairs on CPU 17
gave 256 timings per policy and fixture during other checks. These
samples establish no general speed bound. A sphere and box partition
saved 134 requests and 42,882 bytes with unchanged peak and retained
growth. The contained NURBS prism stitching measurements matched.

The development split executable shrank by 39,744 bytes. Partition,
stitch, graph and contact executables grew by 5,128, 5,112, 824 and
464 bytes respectively. Shipped size, stack and RSS remain unmeasured.
Revisit the sparse wire search on high incidence sheets and measure
the remaining record copies and builder replay independently.

### Retraced edge visits (22 December 2026)

Keep [complete visit checks](rustdoc-audit.md#retraced-edge-visits-22-december-2026)
for stitching and distinct split witnesses for attachment. In the
contained prism with a weighted quadratic NURBS edge, the exact
volume stayed 48. Model archives matched on both policies. Finding
additional preimages raised warm exact rational comparisons from
1,601 to 1,671. The first and second calls each added 108 allocation
requests and 29,248 requested bytes. Peak and net requested growth
matched. The development stitch executable grew by 3,720 bytes.

During concurrent builds, alternating pairs on CPU 17 gave median
changes of +3.30% and +26.32% over eight warm samples per policy,
then −22.67% and −19.82% over 64. After compilation, 128 samples
per policy gave −0.26% and −0.10%. These results support no speed
claim. Shipped size, stack and RSS remain unmeasured. Reconsider
the cost with a reusable proof of injectivity for complete spline
charts. A matching parameter alone cannot establish uniqueness.

### Selected contact ownership (22 December 2026)

Keep [checked attachment](rustdoc-audit.md#selected-contact-ownership-22-december-2026).
For two spherical sections partitioning a box, both policies saved
12 requests and 8,832 requested bytes per partition. Peak and net
requested growth matched. In two alternating process pairs with
other checks running, eight samples per policy gave median changes
of −0.89% and −0.68% on CPU 17. These samples support no general
speed claim. Remeasure on faces with many incident uses.

Reject the trial that formatted the full contact on a length
invariant failure. It pulled in debug formatting and grew the
development partition probe by 524,432 bytes. Matching the
one-element box conversion explicitly reduced growth to 352 bytes.
The graph probe shrank by 120 bytes and the contact probe grew by
128. Shipped size, stack and total resident memory remain unmeasured.

### Boundary contact parameters (22 December 2026)

Keep [checked boundary lists](rustdoc-audit.md#boundary-contact-parameters-22-december-2026)
for typed failure and retry. On the sphere and box each successful
graph requested 672 fewer bytes. Four single-visit lists each requested
56 bytes instead of 224. Both policies and operand orders preserved
the number of calls, peak and net requested growth. Across 60 samples
per combination during concurrent builds the median changes ranged
from +0.15% to +0.39%. After the builds, 120 samples each gave
+0.18% to +0.38%. The release graph and curve contact probes
shrank by 336 and 152 bytes. These are development images. Shipped
size, stack and total resident memory remain unmeasured. Revisit if
clips with many visits change the reservation strategy.

### Decimal input power table (22 December 2026)

Keep the [fallible power table](rustdoc-audit.md#decimal-input-power-table-22-december-2026)
for Hyperreal. Refusing the table now permits a typed failure and
retry. The 8,192-digit integer took 135 allocation requests for
56,488 bytes, down from 138 for 60,144. Peak requested storage
fell from 18,040 to 16,112 bytes on Linux x86-64. At 131,073
digits, calls went from 10,473 to 10,410 and peak bytes fell from
408,104 to 380,976. The 32-bit WASI case with 8,193 digits took
418 requests for 92,545 bytes, down from 421 for 96,073.

Reject the trial that also constructed a fresh base ten per power.
Four warmed probes each requested 32 bytes for that base instead
of eight. Both rounds of the OBJ drill chain added 13,792 bytes.
Restoring the shared radix matched the parent on all four probes
and all 140 step allocation counts, traffic and peak growth values.
The five chains requested 127,809,908 bytes in 1,166,656 calls
per round. Step totals moved from 437.03 to 434.41 ms and from
435.74 to 436.52 ms. Contact median changes ranged from −2.59%
to +0.43% relative to `0d0befad8`.

With concurrent builds, Criterion measured about 201 to 205
microseconds for 10,240 digits and 577–580 to 573 for 20,480.
After compilation, 36 batches per input on one CPU gave median
changes of +0.38% and −0.52% respectively. Across six lengths
from 8,191 to 65,537 digits the range was −1.03% to +0.38%.
Retain for failure handling and allocation savings. Revisit lookup
costs if the splitting rule changes.

Rust grew by 131 lines including 108 test and example lines.
The release simple calculator shrank by 5,728 bytes to 2,754,752.
Named rational arithmetic symbols shrank by 316 bytes, excluding
inlined code. Static disassembly decreased by 864 instruction lines
across the image. The scalar, chain, contact, plane and kernel
development binaries shrank by 5,608, 5,704, 256, 232 and 232
bytes. Native and WASI allocation probes shrank by 5,568 and 4,986.

### Rational decimal display (22 December 2026)

Keep [streaming alternate display](rustdoc-audit.md#rational-decimal-display-22-december-2026)
for Hyperreal. On this Linux x86-64 host, a canonical seventh with
32 places now prints to a fixed buffer under allocation refusal.
The parent aborted. This adds a completion guarantee for bounded
magnitudes without changing the exact digit sequence. Wider output
can still require storage.

In fresh processes the negative seventh saved 133 requests for
1,654 bytes. With denominator `2^4096 - 1` and numerator one less
in magnitude, 1,000 digits went from 6,005 requests for 2,084,081
bytes to two for 1,536 bytes. Peak additional requested storage
fell from 2,608 to 1,536 bytes. The 32-bit WASI probe confirmed
the same call counts on both inputs. The existing 32-place
Criterion benchmark including string output went from 5.89 and
5.79 microseconds to 0.89 and 0.81. Across eleven fixed-buffer
inputs, each median over twelve warmed batches decreased. Builds
overlapped some measurements.

The five successive-operation chains requested 127,809,908 bytes in
1,166,656 calls on each revision. Step totals went from 438.05 to
437.82 ms and from 436.29 to 435.29 ms. Median changes for the 56
contact batches ranged from −4.02% to +1.22%. The earlier crossing
slowdown relative to the revision before the denominator changes
remains open.

Against `4760d8306`, Rust grew by 173 lines including 130 test and
example lines. The optional simple calculator grew by 1,768 bytes
to 2,760,648 (+0.064%). Named rational arithmetic symbols grew by
328 bytes, all in Display. Static disassembly grew by 324 instruction
lines across the image. These counts exclude attribution of inlined
code and make no claim about executed instructions. Reassess the
size cost with the next display change. The scalar benchmark and
native and WASI display probes shrank by 400, 2,144 and 687 bytes.
The chain, contact, plane, kernel and generated-input probes grew
by 168, 88, 168, 136 and 1,560 bytes respectively.

### Rational denominator queries (22 December 2026)

Keep the [direct magnitude and decimal checks](rustdoc-audit.md#rational-denominator-queries-22-december-2026)
to prevent cold allocation failures on canonical integer queries
and on decimal decisions whose odd denominator part fits a word.
On this Linux x86-64 host the first query for a negative reciprocal
of `2^4096` saved 4,104 requests for 1,066,192 bytes. With `5^240`
it went from 248 requests for 9,648 bytes to ten for 456 bytes.
Warmed medians across twelve batches went from 2.72 ms to 140 ns
and 62.8 to 1.36 microseconds respectively. The dyadic batches had
only eight iterations. In a repeat of the five Criterion cases, both
runs gave lower point estimates for detailed facts on zero, one,
negative and tiny exact inputs. Cold dyadic facts were mixed
(105.42 and 104.61 ns before, 105.18 ns twice after).

Across 112 contact results the peak growth stayed at 47,443 bytes.
Calls went from 66,221 to 66,220. After builds finished, the median
change across 56 contact timings was +0.14%. Perpendicular line
crossings took 8.30–8.94% longer under both policies and operand
orders. A second all-feature probe with 10,000 calls per batch
reproduced a 6.88–7.63% slowdown. Varying only text section order
across five linker seeds shifted the pooled crossing difference
from −10.77% to +10.35%. With default features,
crossings took 3.86–4.83% longer and line/circle changes stayed
within 0.23% in either direction. The default probe shrank by
12,896 bytes.
Concurrent builds affected some samples. Recheck line crossings
on the deployment build before drawing a general timing conclusion.

The five composition chains requested the same 127,809,908 bytes
in 1,166,656 calls. Summed step times went from 441.4 to 437.4 ms
and from 437.0 to 437.3 ms. The optional simple calculator shrank
from 2,763,120 to 2,758,904 bytes. Named rational arithmetic symbols
fell from 409,332 to 405,175 bytes, excluding inlined code. The
scalar, chain, contact, plane and kernel development executables
shrank by 4,064, 14,624, 14,368, 16,296 and 18,072 bytes respectively.

### Unary cache storage (22 December 2026)

Keep [typed cache entries](rustdoc-audit.md#unary-cache-storage-22-december-2026)
to avoid allocating a dummy zero during optional retention. On this
Linux x86-64 host, the rational handle, payload, linear entry and cache
remained 8, 88, 24 and 176 bytes respectively. First shared negation
or reciprocal of 65 in a fresh process dropped from seven requests
for 584 bytes to five for 472 bytes. All measured contact allocation
records matched. The five composition chains still requested
127,809,908 bytes in 1,166,656 calls per run.

With 24 batches per case, median time per fresh shared operand
including construction and drop went from 497 to 476 ns for negation
and 488 to 478 ns for the reciprocal. Retained medians rounded to
22.8 and 41.0 ns on both versions. The existing owned and retained
scalar microbenchmarks gave mixed results. Contact batch medians
ranged from 6.90% faster to 1.41% slower. Concurrent builds and
run-to-run variation limit timing conclusions. Recheck retained
lookup costs when changing the slot schedule.

The release Hyperreal calculator with the simple feature shrank
by 2,144 bytes. Its rational arithmetic symbols identified by name
shrank by 1,666 bytes in aggregate. This count excludes inlined
copies in other symbols. The chain, kernel, contact, plane and
scalar development executables shrank by 4,368, 6,208, 5,488,
6,000 and 3,520 bytes respectively. Other shipped targets, stack
and whole-process peak memory remain unmeasured.

### Signed integer negation (22 December 2026)

Keep [reuse of published opposites](rustdoc-audit.md#signed-integer-negation-22-december-2026)
and direct unit checks. With both signs present, fresh negation
of ±2 and ±64 went from eight requests for 592 bytes to zero.
The first version inlined the fallback and grew the contact
probe by 57,352 bytes. Sharing that fallback preserved the
intermediate traces and allocation counts. Direct unit checks
then removed a cold comparison allocation from negation. A
later independent user can still initialize that constant.

Across 112 contact calls, requests fell from 67,034 to 66,221,
bytes from 4,861,120 to 4,780,528 and maximum measured live
growth from 47,915 to 47,443 bytes. First calls on one coincident
arc pair and one line against a lifted cubic each added 176 bytes.
Monitor these cache effects when changing retention. Across 56
policy and operand orders, median batch time fell by 3.3–15.2%
in this run, with 24 samples each. The strict reversed endpoint
touch took 9.642 ms per 4,000 calls against 11.371 ms on the parent.
Scalar microbenchmarks measured 28.2–28.3 ns for owned cold negation
and 19.4–19.5 ns for retained negation, against 31.6–32.0 ns
and 23.0 ns respectively. These host samples include concurrent
build activity.

In each five-chain run, step allocation traffic fell by 12,168 bytes
and 141 calls. The chain, kernel, contact and plane development
executables shrank by 237,744, 290,352, 231,040 and 270,984 bytes
respectively. Shipped size, stack and whole-process peak memory
remain unmeasured.

### Spatial contact storage (22 December 2026)

Keep [checked contact assembly](rustdoc-audit.md#spatial-contact-storage-22-december-2026)
for recoverable refusals on lines, conics and plane crossings. Across
112 calls, requests fell from 67,114 to 67,034, traffic from 4,898,880
to 4,861,120 bytes and maximum tracked live growth from 48,131 to
47,915 bytes. Final net growth matched for each call. A first trial
paired each coincident cut with a flag in a new array. That raised
peak growth by 29 bytes in the mixed case. Sorting the original row
in place and using separate flags restored its peak and saved 192
requested bytes per call.

The short pinned runs showed a +1.23% median change in median batch
time. Longer runs showed +1.52%, ranging from +0.17% to +18.29%
over 56 combinations of pair, order and policy, 24 samples each.
The largest change was a strict endpoint touch with the second line
first, from 9.555 to 11.302 ms for 4,000 calls. Direct reservation,
inlining the shared array helper and a separate single-point helper
gave mixed results against a directly compiled control. Keep the
shared helper and remeasure small result construction separately
when reviewing scalar storage. The release kernel and contact probes
grew by 296 and 1,168 bytes. The plane test shrank by 440 bytes.
These are development artifacts. Shipped size, stack and whole-process
memory remain unmeasured.

### Rational projection storage (22 December 2026)

Keep the [borrowed nets and checked projection buffers](rustdoc-audit.md#rational-projection-storage-22-december-2026)
to preserve typed refusal and retry. In 96 public contact calls,
allocation requests fell from 25,405 to 24,817 and requested bytes
from 2,270,096 to 2,104,592. Maximum tracked live growth fell from
20,384 to 19,472 bytes. End-of-call net growth matched for each call.

For 48 combinations of policy, family, contact and operand order,
the median change in median batch time was −0.72% across 24 samples
per revision and combination. The range was −33.97% to +0.56%.
The largest savings came from early rejection of collinear nets.
The strict planar Bézier pair with the quadratic first rose from
0.854 to 0.858 ms per five calls. These short pinned samples on a
shared host establish no general speedup. Repeat with longer nets
and a separate plane lifting workload when revisiting control caches.

The release kernel benchmark, plane test and contact probe grew
by 1,864, 4,544 and 472 bytes respectively. These are development
artifacts. Shipped size and total memory remain unmeasured.

### Homogeneous control storage (22 December 2026)

Keep [checked rational control storage](rustdoc-audit.md#homogeneous-control-storage-22-december-2026)
for retryable evaluation and subdivision. Across 56 calls, allocation
requests fell from 3,186 to 3,038 and traffic from 566,208 to 504,000
bytes. Maximum tracked live growth stayed at 9,224 bytes. The first
trial kept two full scratch rows during quotient projection, raising
the cold Bézier third derivative peak from 9,096 to 10,056 bytes.
Returning only the homogeneous derivatives reduced it to 8,904.
No final case increased requested bytes or peak growth.

Initial timings overlapped compilation. The median relative change
across 28 cases was 26.57% slower. Repeated after the builds on the
same CPU with alternating starting order and 36 samples per revision
per case. Each sample completed 1,000 warm calls. The median change
was then 1.33% faster. Bézier tensor partials took 6.61% to 6.62%
less time. Bézier curve splits took 2.45% to 2.97% more time and
curve point evaluations took 0.89% to 1.53% more across both families.
Keep the recoverable failure behavior and remeasure these small
cases alongside larger degrees at the next curve workspace change.

The release kernel benchmark shrank by 9,776 bytes, the plane test
by 10,288 and the control probe by 12,680. These are development
artifacts. Shipped size and total scalar memory remain unmeasured.

### Cartesian batch storage (22 December 2026)

Keep [checked point batches and tensor copies](rustdoc-audit.md#cartesian-batch-storage-22-december-2026)
to make refused workspaces and output buffers recoverable. Overwrite
the owned embedding in input order. Borrowed homogeneous inputs still
require a separate result. Across five matrix schedules and seven
nonempty lengths the Cartesian calls requested 144 to 61,584 fewer
bytes. Empty calls made no requests. For 64 points under identity,
peak tracked growth fell from 36,816 to 21,504 bytes. Each of the
32 translated profile observations saved 144 bytes at peak and on
return. The 16 direct iso-curve observations were unchanged.

In six pinned release samples per revision, median times for 3,000
batches of 64 Cartesian points fell 27.31% under identity and rose
0.61% under affine diagonal scaling with offsets. The other three
Cartesian schedules and all five borrowed schedules fell 0.95% to
3.03%. Across 18 samples per case, translated profile medians fell
0.61% to 3.70%. Direct iso-curve medians ranged from 1.10% lower
to 1.56% higher. Other builds ran concurrently. Repeat the mixed
timings when changing these schedules.

The release kernel benchmark grew by 20,936 bytes, the plane test
by 20,728 and the batch and section probes by 19,560 and 20,968.
These are development artifacts. Shipped sizes remain unmeasured.
Revisit the two storage modes if a smaller implementation preserves
the typed refusals, trace counts and allocation savings.

### Opposite unit differences (22 December 2026)

Keep [signed integer reuse and fallible arithmetic cache publication](rustdoc-audit.md#opposite-unit-differences-22-december-2026)
for the translated tensor case that aborted twice under allocator
refusal. A warm unit difference now makes zero requests, down from
three totaling 120 bytes. In 32 translated profile calls, requests
fell from 527 to 401 and traffic from 218,160 to 209,040 bytes.
The maximum observed heap growth stayed at 6,896 bytes. Ordinary
arithmetic can populate the signed pool and reuse later sums. New
entries persist for the process lifetime.

On the measured host, median warm subtraction fell from 118 to 36 ns
and from 94 to 38 ns in reverse. The general benchmarks were mixed.
Two follow-up estimates for borrowed real subtraction rose from
56.66–56.67 to 56.90–57.04 ns. Owned irrational subtraction moved
from 312.58–314.22 to 314.02–315.47 ns. Recheck these rows at phase
close. The selected composition chains saved 16,320 requested bytes
per run. Their step times were 730 and 439 ms before, 663 and 441 ms
after. No uniform speedup or instruction count is established.

The release Hyperreal CLI shrank 320 bytes with `simple`. The
all-feature diagnostic build grew 136 bytes. Text shrank 220 and
136 bytes respectively. Development binaries for borrowed operations,
successive operations, the BREP kernel and plane sections shrank
104, 176, 208 and 208 bytes. The direct and tensor allocation probes
shrank 224 and 256 bytes. The intermediate debug test binary grew
10,560 bytes before the final zero-size fixture. Net Rust source
grew 138 lines including comments and tests. Revisit the cache cost
when required scalar storage gains a fallible construction path.

### Tensor control storage (22 December 2026)

Keep [checked grid and iso-curve storage](rustdoc-audit.md#tensor-control-storage-22-december-2026)
for recoverable allocation refusal. A temporary column for spline
extraction added 168 peak bytes in four measurements even after
early release. Borrowing only the active controls instead saved
408 peak bytes in those cases against `bb7eddf74`. Across 48
curve and profile observations, 32 used fewer cumulative bytes
and 24 used fewer peak bytes. None increased. The range probe
saved 6–160 requests per portfolio with peak and retained bytes
unchanged.

Single-CPU medians varied. Of four iso-curve cases, the Bézier
v curve rose from 46.480 to 46.518 microseconds. A reversed
operand order on a spline profile rose from 19.399 to 19.434.
The other ten cases fell. In the repeated range benchmark the
shared polynomial and rational cases rose by 0.007 and 0.002
milliseconds per portfolio. Recheck with more samples when
changing spline evaluation or grid conversion.

The release kernel and range benchmarks shrank by 14,928 and
6,432 bytes. The plane test binary shrank by 11,880 bytes and
the two allocation probes by 18,184 and 6,440. The debug test
binary grew by 67,184 bytes. These are development artifacts.
Scalar storage remains a separate limit. The profile probe
reproduced an abort when refusing an eight-byte request inside
rational subtraction.

### Bilinear plane sections (22 December 2026)

Keep the [checked section buffers](rustdoc-audit.md#bilinear-plane-sections-22-december-2026)
and borrowed net. Against `5d0fc5316`, a refused pair of points
now gives a recoverable error. Across 104 observations the queries
saved 1–9 requests, 8–2,432 cumulative bytes and 8–1,472 peak
bytes with equal retained storage. An earlier version reserved
a fifth cut even at an endpoint pole and added 40 peak bytes
in eight observations. Reserve that slot only when the denominator
changes sign strictly across the interval.

The full kernel timings varied with CPU assignment. On one CPU
the repeat medians for containment fell from 1.283 to 1.235
microseconds and the native NURBS section from 105.92 to 100.94.
Neither measured containment case allocated. Recheck these paths
when changing ruling recognition or nested curve construction.

The release kernel benchmark grew by 13,752 bytes, the plane
integration client by 14,064 and the section observer by 13,264.
Two graph and Boolean probes grew by 14,088 and 14,096 bytes.
The debug unit test binary grew by 103,704 bytes. These figures
cover development artifacts only. Scalar allocations, stack use
and general performance remain unbounded by this experiment.

### Planar query storage (22 December 2026)

Keep the [checked planar buffers](rustdoc-audit.md#planar-query-storage-22-december-2026)
for recovery from an allocator refusal and for the explicit
error on an absent planar exterior. Against `7d98f26e7` the
two-cube selection saved 33 requests and 1,584 requested bytes.
Stitching the intersection saved 66 and 3,168. Measured peak
and retained bytes matched across six graph cases and the
coplanar union. Two release clients and the kernel benchmark
shrank by 8,304, 8,296 and 8,288 bytes respectively. The debug
test binary grew by 52,880 bytes. These are development builds.

Timing was mixed. In the single-CPU repeat of four bilinear
workloads, containment rose from 1.286 to 1.352 microseconds
per call and native NURBS section evaluation rose from 103.63
to 104.96. Containment exits before the changed cut insertion.
The measurements do not isolate a cause. Recheck with a fixed
four-entry sign array in the plane test and compare both the
full kernel and the individual queries. No speedup claim.

### Planar vertex witnesses (22 December 2026)

Keep the [vertex search and planar section checks](rustdoc-audit.md#planar-vertex-witnesses-22-december-2026).
They recover proofs that depended on hash iteration and make a
refused grid insertion recoverable. Compared with `01c5bf5b9`,
the holed square section saved one allocation and 248 requested
bytes in all 24 measured calls. The first timing run during
builds gave 580.20 → 644.73 µs. Repeating after most builds
finished gave 395.89 → 394.14 µs, pooling eight batches of
300 sections over both policies.

| Warm public operation | Previous median (ms) | Current median (ms) |
| --- | ---: | ---: |
| Overlapping cube graph | 2.040 | 2.049 |
| First operand planar partition | 5.817 | 5.772 |
| Second operand partition | 6.096 | 6.036 |
| First operand selection | 12.641 | 12.589 |
| Stitch intersection | 26.869 | 26.744 |
| Stitch union with coplanar caps | 107.300 | 106.364 |
| Sphere latitude partition | 0.184 | 0.186 |

The table uses the final run after the release tests, with 24
five-call batches per row on CPU 16. Two earlier runs during
other jobs varied widely. Their union medians were 176.91 →
109.23 and 109.01 → 111.06 ms. Two kernel runs with swapped
CPU assignments gave union times of 112.55 → 110.27 and
139.95 → 149.17 ms, with all 66 checksums unchanged both
times. These timings cannot establish a general speed change.

The graph client matched allocation counts and requested,
peak and retained bytes across 12 paired cases. For the
separate union client the peak above entry was 1,631,250
bytes with 186,813 retained on both revisions. Cumulative
requests fell by about 60 KB. Independent hash states can
change the work. Matched-state dispatch and replay checks
covered five initializations under both policies.

Release development binaries grew by 10,296 bytes for the
graph client, 10,224 for the union client and 10,272 for
the kernel benchmark. The debug unit executable grew by
91,376 bytes. Revisit shipped size and the cost of large
vertex sets when reviewing the remaining hash allocations.

### Spatial visit storage (22 December 2026)

Keep [checked spatial visits and cuts](rustdoc-audit.md#spatial-visit-storage-22-december-2026).
Refusing a line result now permits recovery. In the 28 paired
cases the interior circle and rotation queries each saved one
48-byte request under both ambient policies. Other request
counts and totals matched `8c024b45e`. All net and peak requested
bytes above warm entry matched. These figures exclude stack
and allocator overhead. Median process peaks across four runs
were 12,140 KiB for both inverse clients and 20,350 → 20,304
KiB for the graph client including replay.

| Warm inverse | Previous median (µs) | Current median (µs) |
| --- | ---: | ---: |
| Circle seam | 7.195 | 7.291 |
| Circle antipode | 11.027 | 11.260 |
| Rotation seam | 21.696 | 21.359 |
| Rotation antipode | 24.705 | 24.231 |
| Line | 0.977 | 0.959 |
| Translation | 0.980 | 0.959 |
| Quadratic arch | 83.119 | 81.879 |
| Mixed spline | 31.273 | 31.326 |

The table pools 24 batches of 2,000 calls on CPU 17 across
both policies, including destruction. The circle antipode was
slower even with fewer allocations. Review that path on larger
sets of distinct charts. Earlier CPU 14 runs overlapped other
builds and showed larger variation. In five-call batches there
the median intersection stitch took 48.73 → 49.20 ms.

Two paired kernel runs with the CPU assignments swapped showed
union stitching at 113.87 → 120.55 and 109.80 → 117.80 ms.
The extracted workload on one CPU gave median process CPU
time of 111.67 → 110.83 ms per call in eight batches of 12
per revision, including startup, graph construction and volume.
This leaves the wall-time difference unresolved. All 66
benchmark checksums matched in both pairs. With matched hash
state the union returned identical native bytes and dispatch
counts across five paired runs under both policies.

Release development executables grew by 3,800 bytes for the
graph client, 5,320 for the inverse client and 3,816 for the
kernel benchmark. The debug unit executable grew by 146,544
bytes. Recheck shipped size and repeat the union timings on a
quiet host before drawing broader conclusions.

### Face witness storage (22 December 2026)

Keep [checked face probes](rustdoc-audit.md#face-witness-storage-22-december-2026).
The parent process aborted when the allocator refused the whole
sphere witness. The new path reports exhaustion and allows a retry.
Taking the first spatial point directly from the completed pairs
also removes an intermediate collection in planar containment.

| Warm public call | Previous median (µs) | Current median (µs) |
| --- | ---: | ---: |
| Overlapping cubes, first operand selection | 12,563.01 | 12,559.73 |
| Overlapping cubes, intersection stitch | 26,777.56 | 26,803.07 |
| Identical cubes, first selection | 6,695.62 | 6,630.90 |
| Identical cubes, second selection | 6,694.18 | 6,616.00 |
| Identical cylinders, first selection | 30,326.13 | 30,225.27 |
| Identical cylinders, second selection | 30,382.97 | 30,221.89 |
| Nested spheres, outer selection | 6.50 | 6.65 |
| Nested spheres, inner selection | 6.85 | 6.88 |

Medians pool 24 batches on one CPU across both ambient policies.
Batches include five calls and result destruction. Sphere rows
use the longer repeat with 2,000 calls per batch. The initial
five-call medians rose from 6.24 to 6.38 µs and from 6.46 to
6.64 µs. Revisit the small sphere cost when profiling repeated
whole-face selection. The single paired kernel benchmark on two
cores measured 14.12 → 14.19 ms for planar selection and
109.90 → 110.14 ms for stitch union. Concurrent build activity
limits timing comparisons.

Across 24 cases allocation counts, cumulative requested bytes and
net bytes retained on return matched `cd3a2c417`. Peak requested
bytes above the warmed entry level fell from 560 to 392 in all four
nested sphere cases and matched elsewhere. These counts exclude
stack and allocator overhead. Median peak process memory over four
runs per revision, including construction and replay, changed from
20,284 to 20,522 KiB for graph calls and 19,754 to 19,768 KiB for
ownership. The ranges overlapped in both comparisons.

Release development executables grew by 9,136 bytes for the graph
caller, 8,656 for ownership and 11,240 for the kernel benchmark.
The debug unit executable grew by 56,912 bytes. Check shipped
size and measure many-hole witness searches before extending
these observations beyond the measured fixtures.

### Periodic clip storage (22 December 2026)

Keep the [checked interval and lift buffers](rustdoc-audit.md#periodic-clip-storage-22-december-2026).
The first implementation saved 48 requests on a cylinder and slab
but added 480 peak live bytes with the cylinder first. Reserve one
slot for the initial interval. Grow only when more pieces survive.
This saved 40 requests and 30,272 cumulative bytes in either order
relative to `591b4f78c`, with unchanged live peaks. The trade is
one additional growth step for fragmented lists.

| Warm public call | Previous median (µs) | Current median (µs) | Change in requested bytes |
| --- | ---: | ---: | ---: |
| Cylinder then slab | 10,871.01 | 10,917.15 | −30,272 |
| Slab then cylinder | 10,860.72 | 10,912.63 | −30,272 |
| Cylinder partition, first operand | 22,833.55 | 22,847.73 | −1,600 |
| Cylinder partition, second operand | 22,639.55 | 22,643.19 | −1,600 |
| Frustum then box | 46,976.16 | 46,743.78 | −768 |
| Box then frustum | 46,710.40 | 46,482.39 | −768 |
| Cube pair graph | 2,009.04 | 2,035.67 | −384 |
| First cube planar partition | 5,694.11 | 5,825.79 | 0 |
| Second cube partition | 5,950.92 | 6,082.35 | 0 |
| Cube intersection face selection | 12,328.59 | 12,550.33 | 0 |
| Unit cube stitch | 26,282.43 | 26,724.50 | 0 |
| Sphere then box | 30,993.88 | 30,957.95 | 0 |
| Box then sphere | 31,096.65 | 30,931.29 | 0 |
| Sphere latitude | 184.33 | 184.40 | 0 |
| Sphere sectors, first operand | 267.59 | 265.60 | 0 |
| Sphere sectors, second operand | 269.95 | 265.97 | 0 |

Medians pool 24 batches of five calls per row on one CPU across
both ambient policies. Checks and replay run outside the timers.
The initial run overlapped compilation. The table uses the
repeat after compilation finished. Cylinder and slab medians
rose by 0.4–0.5%. Both cube partition medians rose by about
2.2% even with unchanged allocation counts. Keep the explicit
failure paths and investigate those costs in the partition
review. The measurements show no general speed improvement.

Across 32 calls, peak and final net requested bytes above the
warmed entry level matched the baseline with results still live.
The allocator counts exclude stack space and allocator overhead.
Median Linux process peaks over four runs changed from 33,190 to
33,126 KiB for clips, 20,068 to 19,918 for cylinder partitions
and 20,294 to 20,320 for graphs. Both sphere sector medians were
18,748 KiB. These include construction and output verification.

The development release callers grew by 18,584 bytes for clips,
17,696 for cylinder partitions and 17,704 each for graph and
sphere sector tests. The debug unit executable grew by 151,760
bytes. Recheck shipped size and measure many disjoint spans
before extending this strategy to other interval tables.

### Circle trace refusals (22 December 2026)

Keep the [checked groups and trim comparisons](rustdoc-audit.md#circle-trace-refusals-22-december-2026).
Both grouping passes reuse the input vector. Joining four conical
sectors into a sphere latitude requested 130,351 bytes in 620
allocations, down from 139,135 in 623 at `d2fb8e53c`. Both operand
orders and both ambient policies gave the same reduction. The
six graph and six clipping controls had unchanged allocation totals.

| Warm public call | Previous median (µs) | Current median (µs) |
| --- | ---: | ---: |
| Four sectors, sphere first | 272.24 | 270.14 |
| Four sectors, sphere second | 272.67 | 270.66 |
| Two spheres, one latitude | 181.70 | 184.44 |
| Stitch unit cube | 26,876.33 | 26,675.68 |

Each median pools 24 groups of five calls across both policies
on one CPU. Output checks and archive replay ran separately.
Ranges overlapped in each comparison. The four-sector process
peak had a median of 18,688 KiB across four runs per revision.
The graph caller rose from 20,122 to 20,364 KiB and the clipping
caller fell from 33,544 to 32,986 KiB. These whole-process peaks
include startup, replay and the allocator. They cannot isolate
the retained capacity of a particular vector.

The release development executables changed by −1,560 bytes for
sectors, −1,496 for graphs and +48 for clips. The debug unit test
executable grew by 59,624 bytes. Recheck shipped size at release.
Measure many disjoint groups and heavily duplicated cuts before
changing the quadratic search or the capacity retained after joining.

### Boolean graph refusals (22 December 2026)

Keep the [graph changes](rustdoc-audit.md#boolean-graph-refusals-22-december-2026).
The partitioner checks sparse face rows and reuses the input buffer
after comparing chart images. The graph reads shell faces directly
and reserves one bound per face. The two release development callers
shrank by 1,104 and 608 bytes relative to `bac74a6ba`. The all-feature
debug unit executable grew 67,752 bytes with the new regressions.
Recheck shipped size at release.

| Warm public call | Previous median (µs) | Current median (µs) | Change in requested bytes |
| --- | ---: | ---: | ---: |
| Cube pair graph | 2,038.64 | 2,021.89 | −3,600 |
| First cube, planar | 5,827.44 | 5,771.45 | −240 |
| Second cube, full | 6,082.95 | 6,035.45 | −240 |
| First cube, selection | 12,509.61 | 12,451.82 | −2,276 |
| Unit cube stitch | 26,633.94 | 26,512.66 | −4,552 |
| Second sphere, latitude | 184.67 | 182.21 | −1,688 |

Each median pools 24 groups of five completed calls on one CPU
across both ambient policies. The kernel uses strict predicates.
Checks of counts, topology and replay ran outside the timed calls.
Byte deltas are for the warm strict call. They measure requests,
excluding peak memory and retained allocator capacity. The clipping
controls for a sphere, cylinder and frustum also requested fewer
bytes in both orders. No general speedup is inferred.

Across four runs per binary the median process peak changed from
19,960 to 20,082 KiB for the graph caller and from 33,762 to
33,462 KiB for clipping. These Linux measurements include startup,
both policies, output checks and replay. The observed ranges overlap
for each pair. They cannot isolate the live size of a graph table.

The row search is logarithmic. Inserting faces in reverse order
can move a quadratic number of row headers. Measure large,
out-of-order face sets and retained memory before extending this
choice to other tables.

### Planar partition provenance (22 December 2026)

Keep the [line partition fixes](rustdoc-audit.md#planar-partition-provenance-22-december-2026).
Eight additional line networks complete in both directions under
both ambient policies. The straight, crossing, bridge and rim
controls retained their archive bytes relative to `3521c79cc`.
The linked development caller grew 8,328 bytes and the all-feature
unit executable grew 132,664 bytes. Recheck linked size at release.

| Warm edit | Previous median (µs) | Current median (µs) | Change in requested bytes |
| --- | ---: | ---: | ---: |
| Straight | 387.57 | 382.15 | −128 |
| Crossing | 1,134.83 | 1,118.01 | −272 |
| Two bridges | 614.81 | 608.81 | −1,432 |
| Three bridges | 1,114.29 | 1,098.81 | −5,808 |

Each median pools 48 groups of 20 validated edits pinned to one CPU
after the builds finished. During concurrent compilation the two
bridge medians were 659.13 and 859.98 µs, in the opposite order.
Serialization and replay ran separately. Byte deltas cover the
forward strict call. Peak memory and a general speedup remain
unmeasured. A failed attachment can require planning again from the
source. Four cuts followed by four rays required 8,766 allocation
requests totaling 1,784,052 bytes for the warm forward strict edit.

The new plane proof computes one normal and checks two endpoints
per bridge. Recording that proof independently accounts for all
66 and 92 additional dispatch events on the two bridge workloads.
Straight and crossing counts matched. The rim control matched when
run first in each process. Running the newly supported interior loop
first changed subsequent rational cache paths. The ownership test
pins strict rational comparison counts for each direction separately.

### Branched surface partitions (22 December 2026)

Keep the [interior junction changes](rustdoc-audit.md#branched-surface-partitions-22-december-2026).
Six new partitions succeeded under both ambient policies and
directions. The 28 previously successful comparisons retained
certified results, archive bytes and dispatch counts. Relative
to `6d72b7f15`, the linked development client shrank by 3,224
bytes and the all-feature unit executable grew by 86,936 bytes.
Reusing trace indices reduced requested bytes on the inner, rim
and subdivided diamonds by 10,760, 16,528 and 24,872 respectively
in the forward strict run. The four-spoke example requested
523,100 bytes across 2,956 allocations. Peak use remains unmeasured.

| Warm edit | Previous median (µs) | Current median (µs) |
| --- | ---: | ---: |
| Straight | 380.68 | 383.84 |
| Crossing | 1,114.52 | 1,126.55 |
| Two bridges | 608.09 | 616.13 |
| Three bridges | 1,093.31 | 1,116.81 |

Each median pools 48 groups of 20 validated edits pinned to one
CPU during concurrent builds. Serialization and replay ran separately.
Recheck the higher medians and linked size at the next release.
Measure longer branched paths separately as the searches repeat
and snapshots retain successive model revisions.

### Boundary junction loops (22 December 2026)

Keep the [boundary junction change](rustdoc-audit.md#boundary-junction-loops-22-december-2026).
Against `24ecaa4c2`, both directions of the four-side and eight-piece
rim cuts now complete under both ambient policies. A separate process
validated all eight archives. The smaller interior diamond retained
the same four archives and dispatch counts. Reusing the current
chain to check prior membership saved two allocations and 40 requested
bytes on each interior diamond. The linked development client grew
624 bytes and the all-feature unit executable grew 35,032 bytes.

The straight, crossing, two-bridge and three-bridge edits kept all
16 archive and dispatch records. Their median times in microseconds
changed from 382.76 to 378.80, 1,117.15 to 1,114.43, 605.14 to
609.12 and 1,093.19 to 1,096.33. The preceding bridge study's
sampling method applies. Timing varied substantially during concurrent builds,
particularly in the last pair. Recheck bridge cost
and linked size at the next release.

### Bridge hole preservation (22 December 2026)

Keep the [bridge changes](rustdoc-audit.md#bridge-hole-preservation-22-december-2026).
A new three-hole case completes and accepts a second cut after replay.
Relative to `e90c1f39e`, the linked development caller grew 11,912 bytes
and the all-feature unit executable grew 140,480 bytes. Recheck linked
size at the next release. The original cases had identical dispatch counts,
certified results and native archives under both ambient policies and
both directions. The bridge edits now allocate the list of wires only
for contact or chart lookup and reuse the visited set during compaction.

| Edit | Allocations before / after | Bytes requested before / after | Median µs before / after |
| --- | ---: | ---: | ---: |
| Straight cut | 851 / 851 | 152,560 / 152,560 | 385.08 / 384.70 |
| Crossing cuts | 2,440 / 2,440 | 456,928 / 456,928 | 1,127.82 / 1,119.18 |
| Two bridges | 1,089 / 1,080 | 224,298 / 224,230 | 617.53 / 607.23 |
| Three bridges | 2,105 / 2,091 | 452,661 / 452,477 | 1,119.88 / 1,094.17 |

Four alternating pairs of processes ran on a pinned CPU alongside
builds. Each median pools 48 groups of 20 warm validated cuts over
directions and ambient policies. The edits use strict predicates.
Serialization and replay ran separately. Allocation totals count
requested bytes over the call. Peak storage and a general speedup
remain unmeasured.

### Partition endpoint diagnostics (22 December 2026)

Keep the [partition checks](rustdoc-audit.md#partition-endpoint-diagnostics-22-december-2026).
Compared with `f3728885f`, the linked development caller grew 3,176
bytes and the all-feature unit executable grew 46,184 bytes. On an
eight-by-eight sheet with a square hole, each of three planar edits
kept the same native archive, trace count, dispatch counts, allocation
count and cumulative requested bytes in both directions under both
ambient policies. All 12 results validated after reload. Edits run
strict. Seven targeted allocation refusals on the first cut now return
a typed error and allow a clean retry.

| Edit | Allocations | Requested bytes | Before (µs) | Revised (µs) |
| --- | ---: | ---: | ---: | ---: |
| Straight cut | 851 | 152,560 | 374.59 | 376.74 |
| Two crossing cuts | 2,440 | 456,928 | 1,098.27 | 1,107.34 |
| Two bridges to a hole | 1,089 | 224,298 | 596.14 | 607.00 |

All three observed medians rose. Recheck these costs at the next
release. The table pools both directions and ambient policies over
four pairs of processes on one pinned CPU with concurrent builds.
Each of 48 samples per edit and build timed 20 warm cuts with
validation. Serialization and reimport were checked separately.

### Surface loop proof failures (22 December 2026)

Keep the [surface loop checks](rustdoc-audit.md#surface-loop-proof-failures-22-december-2026).
Compared with `388b5abf7`, the edit consumes the first exact orientation
in either direction and stops on failed work. The release caller
validated and reloaded both halves of each split under both ambient
policies. The edit itself runs strict. All eight native archives matched.

On the planar section of z = x² + y² at z = 1/2, the supplied and reversed
orders respectively saved 278,758 and 887,839 allocations per warm cut
(14,830,650 and 46,416,953 requested bytes). Of 147 recorded dispatch
counts, 102 and 130 decreased. The rest matched. On the cylinder
section of the tensor patch at radius 1/2 all 110 counts, allocation
totals and requested bytes matched. The linked development caller
shrank by 1,536 bytes. Requested bytes measure cumulative traffic.

Two processes per build, in opposite order on one pinned CPU with
concurrent builds, gave these ranges of process medians in milliseconds
across both ambient policies. Each sample timed three completed cuts.
Validation inside the edit was timed. Separate archive checks and
reimport were outside the timer.

| Face and order | Before | Revised |
| --- | ---: | ---: |
| Plane, supplied | 291.22–292.90 | 265.72–271.00 |
| Plane, reversed | 407.69–409.29 | 325.46–333.01 |
| Tensor, supplied | 87.22–157.79 | 88.93–89.32 |
| Tensor, reversed | 126.02–127.44 | 127.76–129.40 |

Recheck the slightly higher reversed tensor times on a quiet host
before drawing a speed conclusion. Retain the refusal and replay
checks independently of these measurements.

### Loop orientation and winding (22 December 2026)

Keep the [winding checks](rustdoc-audit.md#loop-orientation-and-winding-22-december-2026).
Compared with `a6e6a4451`, deferring the source chart list saved one
allocation per orientation query on both cold and warm paths. The
two-edge loops saved 16 requested bytes each and the rectangle saved
32. All remaining request sizes and warm dispatch counts matched under
both policies. The linked release caller grew by 3,152 bytes and the
development test executable by 106,528 bytes.

Eight alternating process pairs on CPU 14 measured four samples of
40 warm calls per case. Median microseconds per call were as follows.

| Clockwise loop | Strict before | Strict after | Approximate policy before | Approximate policy after |
| --- | ---: | ---: | ---: | ---: |
| Quadratic and chord | 250.83 | 248.10 | 255.59 | 251.84 |
| Weighted cubic and chord | 483.33 | 482.58 | 493.43 | 492.63 |
| Rectangle | 39.60 | 38.43 | 42.50 | 41.00 |

All orientations were certified. Other jobs ran concurrently. Revisit
these local measurements when changing winding storage or the shared
source chart proof.

### Path intersection failures (22 December 2026)

Keep the [bounds and split checks](rustdoc-audit.md#path-intersection-failures-22-december-2026).
On a rational diagonal followed by a line bisected by a vertical
cutter, reserving the two split lists by authored length reduced
warm allocation requests from 13,200 to 13,080 cumulative bytes
in the same 88 calls. All dispatch counts matched `3e19b7a40`
under both policies. The linked release probe grew by 984 bytes
and the development test binary by 169,792 bytes.

Two series of eight alternating process pairs on CPU 14 measured
warm topology. Strict medians went from 35.62 to 34.74 and 44.49
to 44.45 microseconds. Approximate-policy medians went from 45.26
to 35.53 and 44.86 to 43.14 microseconds. All results were certified.
Concurrent jobs varied considerably. These timings establish no
general speedup. Revisit when changing cut grouping, nested split
storage or shared report ownership.

### Mapped polynomial point bounds (22 December 2026)

Keep [constant pullback and fallible map traversal](rustdoc-audit.md#mapped-polynomial-point-bounds-22-december-2026).
At depth 32 a translated parabola, its reversed path and a fillet
translated by a selected seventh-degree root produced the same
65,386-byte SVG as `a1bce50f2`. Both policies certified the exact
checks and replay. Stopping substitution at common degree zero
preserves the original weight checks. It avoids 496 redundant
map substitutions when appending these 32 translations.

Two series of eight alternating release process pairs on CPU 14
measured warm export and import. Export went from 4,527,622
allocation requests and 163,821,410 bytes to 510,022 and 28,830,050.
Import went from 88,169 and 4,233,180 to 28,649 and 2,233,308.
These cumulative counts include replacement allocations. Peak
process RSS went from 15,816 to 15,848 KiB in the first series
and 16,172 to 15,824 KiB in the second. Median export times were
452.35 and 113.34 ms during concurrent builds, then 366.35 and
110.93 ms on repetition. Median import times were 14.97 and
8.04 ms, then 11.39 and 7.68 ms. Shared host timings describe
this fixture only.

Development binaries grew by 39,576 bytes for the unit tests,
400 for the SVG probe, 416 for finite projection and 536 for
successive operations. The six extruded profile cuts retained
their certified rows and allocation counts. Revisit when changing
nonconstant substitution or the source point representation.

### Native circle and polynomial storage (22 December 2026)

Keep [checked sharing of circle frames, cuts and polynomial charts](rustdoc-audit.md#native-circle-and-polynomial-storage-22-december-2026).
The native SVG writer holds the shared chart while it uses the
topology address. It no longer duplicates the first branch's map
chain and endpoints. The initial chart table allocation fell from
2,260 to 116 bytes on this build.

Eight alternating pairs of Linux release processes on CPU 14
compared `2b4f0390d` with this change. The paths contained a parabola
translated eight times and reversed for the return trip, and a fillet
translated by a selected seventh-degree root. Every run checked the
29,536-byte SVG, exact endpoints, a mapped interior point and chart
sharing after import. Warm export dropped from 439,232 allocations
and 19,889,368 requested bytes to 439,175 and 19,883,960. Import stayed
at 13,481 and 938,622. Counts include replacement allocations and
exclude allocator overhead.

Across process medians of three warm samples, median export took
63.92 and 63.82 ms, median import 3.24 and 3.26 ms. Maximum resident
sizes were 15,468 and 15,456 KiB. These shared host samples support
no general speed or memory claim. The development unit test binary
grew by 43,440 bytes and the release probe shrank by 3,960 bytes.
Neither is shipped. Revisit costs when changing how topology import
rebuilds branches and maps.

### Native point replay storage (22 December 2026)

Keep [fallible point traversal and replay](rustdoc-audit.md#native-point-replay-storage-22-december-2026).
Visit shared points once, schedule children in the pending stack and
borrow the point behind a query. A query pair and a pair of supporting
lines need only two and four references respectively.

On Linux, eight alternating pairs of release processes on CPU 14
exported and imported the same 16 translated chords. Each process
checked every endpoint and identical 15,667-byte SVG output. Compared
with `bb5d0c8cc`, a warm export dropped from 15,454 allocations and
1,120,258 requested bytes to 15,391 and 1,101,578. A warm import stayed
at 116,622 and 5,290,258. Counts include replacement blocks and exclude
allocator overhead. Refusing either of two traversal allocations used
to abort export. Both now return a construction blocker and allow retry.

Medians of the three warm runs per process gave group medians of
6.49 and 5.33 ms for export and 22.73 and 18.42 ms for import.
The maximum process resident size was 12,788 KiB for both groups.
The shared host timings varied considerably. These samples establish
no general speed or memory bound. The development unit test binary
grew by 14,768 bytes and the release probe shrank by 9,208 bytes.
Neither is a shipped artifact. Revisit costs for selected coefficient
recipes and circle tables.

### Directed chord offsets (22 December 2026)

Keep [exact path offsets of coordinate chords](rustdoc-audit.md#directed-chord-offsets-22-december-2026).
The existing line kernel computes the displacement. Retaining the
original chart adds graph records for the support, finite selection
and endpoints. Coordinate leaves now skip the point traversal stack.
The point and support maps check capacity before insertion.

At `cc0a1f25f` the 32-chord spatial probe stopped at the first offset.
It now loads a 22,159-byte archive containing a 10,407-byte graph.
Each of three warm loads with validation requested 168,253 bytes in
669 allocations. The probe counts replacement blocks, excludes export
and allocator overhead, and checks identical JSON after each load.
There is no completed baseline for this case.

On Linux, six alternating process pairs ran ten existing native replay
tests on CPU 14. Median elapsed time was 235.7 ms before and 235.1 ms
after. Maximum resident sizes were 35,240 and 35,508 KiB. These shared
host samples include startup. They establish no general speed or memory
bound. The development test binary grew by 30,320 bytes and the linked
release probe grew by 520 bytes. Neither is a shipped artifact.
Revisit graph overhead with longer paths and shared selected endpoints.

### Native graph admission (21 December 2026)

Keep [typed inspection failures](rustdoc-audit.md#native-graph-admission-21-december-2026).
The first metadata pass borrows the decoded string for inspection.
The second pass still owns the archived text for proof replay.

On a 20,495-byte archive of the reversed final offset of a 32-line
path lifted into the plane, each of three warm retries parsed and
validated identical geometry and re-encoded the original bytes.
Requested allocation during loading and validation fell from 129,485
bytes in 500 calls at `27c82bdba` to 110,333 in 499 calls. The
difference matches one copy of the 19,152-byte graph string. The
probe counts replacement blocks and excludes export and allocator
overhead. It establishes no general heap bound.

Six alternating process pairs ran the all-feature release
`archive_limits` benchmark pinned to CPU 17 on Linux. All eight
checksums, allocation counts and requested bytes matched. Median
cuboid decode and re-encode took 459.3 and 457.1 µs per iteration.
Record, geometry and topology refusals took 0.45%, 3.04% and 5.23%
longer respectively. The other four refusals took 0.31% to 6.07%
less time. This development executable grew by 7,440 bytes on disk
and 7,852 bytes in text. These observations establish no general
speed or shipped size change.

### Native offset replay (21 December 2026)

Keep [checked graph storage and homogeneous circle replay](rustdoc-audit.md#native-offset-replay-21-december-2026).
Inspection and strict replay now use the same decoded bytes. The
construction reader builds the path directly while resolving references.
The supporting chord of an untrimmed line is independent of cache state.

The replay probe used the reversed last offset of 128 consecutive
lines. In three runs under each policy, the baseline at `aa11be9f5`
made 1,600 allocations and 28 reallocations per replay. The revised
reader made 1,598 and 18 respectively. Requested bytes fell from
252,966 to 215,271. Peak live bytes above entry remained 208,783.
Both held 151,752 additional bytes at return and left no positive
balance after drop. The allocator measures requested sizes for this
fixture. It excludes allocator overhead.

Six alternating Linux process pairs ran ten existing circle and
fidelity tests. During concurrent builds the median elapsed times
were 381.2 and 431.4 ms. Repeating after the builds gave 233.3 and 237.3 ms.
Maximum RSS in the repeat was 35,360 and 35,420 KiB respectively. Including
eight new regressions, the all-feature development test executable
grew by 66,952 bytes on disk and 74,900 bytes in text. These measurements
support no general speed or shipped size conclusion.

### Verified path offset receipts (21 December 2026)

Keep the [checked vector growth and leaf totals](rustdoc-audit.md#verified-path-offset-receipts-21-december-2026).
The builder reserves room for a complete fitted run before attaching
its receipts. An exact component requires one slot. Separate shared
objects and scalar allocations remain outside these checks.

Six pairs of fresh Linux processes alternated revisions and ran the
same seven offset and replay tests serially. Median elapsed time was
258.2 ms at `1c0c9e9b9` and 257.3 ms after the change. Maximum RSS was
33,596 and 33,280 KiB respectively. Including nine new tests, the
all-feature development test executable grew by 144,952 bytes on disk
and 102,480 bytes in text. Concurrent builds limit the timing comparison.
These measurements establish no general performance or shipped size claim.

### Retained parallel offset runs (21 December 2026)

Keep the [checked cusp and span lists](rustdoc-audit.md#retained-parallel-offset-runs-21-december-2026).
The builder now reuses the preceding selected endpoint. This removes
the array of cloned cuts and the optional point array. The final
fragments still carry their own selected endpoints. Work and storage
refusals stop composition before a partial run can escape.

Six pairs of fresh Linux processes alternated revisions and ran seven
existing offset tests serially. Median elapsed time was 189.5 ms at
`e973d8177` and 190.6 ms after the change. Maximum RSS was 40,040 and
39,688 KiB respectively. The all-feature development test executable
grew by 80,200 bytes on disk and 60,752 bytes in text including five
new regressions. Builds ran concurrently. These observations support
no general speed, memory or shipped size conclusion.

### Regular offset storage (21 December 2026)

Keep the [fallible control and span lists](rustdoc-audit.md#regular-offset-storage-21-december-2026).
The regular offset builder retains the existing analytic fallback for
geometric declines. A refused rational construction stops before the
fallback. The open and closed collectors check spare capacity before
requesting growth for a whole source run.

Six pairs of fresh Linux processes alternated revisions and ran the
same seven named tests serially. Median elapsed time was 353 ms at
`4cc2fad08` and 346 ms after the change. Maximum RSS was 41,040 and
41,344 KiB respectively. The all-feature development test executable
grew by 154,176 bytes on disk and 114,508 bytes in text, including eight
new tests. Concurrent builds limit the comparison. No shipped size or
speed claim.

### Stationary offset branches (21 December 2026)

Keep the [strict branch join](rustdoc-audit.md#stationary-offset-branches-21-december-2026)
and fallible partition buffers. Only the first and last intervals of
each branch supply endpoint directions. Constructing them on demand
removes the temporary list of every interval. The two direction checks
still run in traversal order, including on a branch with one interval.

Six pairs of fresh Linux processes alternated revisions and ran the
same seven named tests serially. Median elapsed time was 339 ms at
`d5b4f0cd9` and 324 ms after the change. Maximum RSS was 37,140 and
37,272 KiB respectively. The all-feature development test executable
grew by 45,960 bytes on disk and 34,216 bytes in text, including six
new tests. Concurrent builds limit the comparison. No shipped size or
speed claim.

### Selected circle tangent directions (21 December 2026)

Keep the [matched contact point](rustdoc-audit.md#selected-circle-tangent-directions-21-december-2026)
for the direction test. It supplies the radius of a selected circle
endpoint without a general coordinate projection. The cross and dot
predicates still check the contact independently.

Six pairs of fresh Linux processes alternated revisions and ran the
same eight named tests serially. Median elapsed time was 953 ms at
`937367863` and 962 ms after the change. Maximum RSS was 46,100 and
47,000 KiB respectively. The all-feature development test executable
grew by 33,344 bytes on disk and 24,760 bytes in text, including the
two new tests. The revised concentric case recomputes the expected
points for stronger assertions. That extra arithmetic and concurrent
builds limit the timing comparison. No shipped size or speed claim.

### Quadratic point incidence (21 December 2026)

Keep the [shared residual decisions and fallible root lists](rustdoc-audit.md#quadratic-point-incidence-21-december-2026).
Both families replay the two candidate lists in order without building
their union. The rational derivative check reuses the original list.
Direct quadratic candidates and Bernstein basis conversion use fixed
arrays. Rejected a local quotient formula that removed one recorded
zero constructor under each policy. Keep shared synthetic division and
review its temporary vector in Hypersolve.

The initial test filters ran 21 baseline cases and 28 revised cases.
For a matched comparison, six pairs of fresh Linux processes alternated
the order of the revisions and ran the same 21 named tests serially.
Median elapsed time was 820 ms at `346c58dc1` and 810 ms after the
change. Maximum RSS was 33,748 and 33,836 KiB respectively. Concurrent
builds limit these measurements. The all-feature development test
executable grew by 83,728 bytes on disk and 56,868 bytes in text,
including the seven regressions. No shipped size or speed claim.

### Polynomial ray contacts (21 December 2026)

Keep the [fallible line solver and refusal propagation](rustdoc-audit.md#polynomial-ray-contacts-21-december-2026).
The solver reserves control sides, signed distances or projections and
the isolated contact list before filling them. The hull and direction
tests retain their predicate order. Revisit these allocations when
reviewing the fixed-size quadratic root paths.

Three fresh Linux processes per revision ran the same 19 tests serially.
Median elapsed time was 1,159 ms at `1516d7d93` and 1,012 ms after the
change. Maximum RSS was 40,916 and 40,708 KiB respectively. Concurrent
builds and short runs limit the comparison. The all-feature development
test executable grew by 57,168 bytes on disk and 38,740 bytes in text,
including both regressions. No shipped size or speed claim.

### Retained tangencies and span pairs (21 December 2026)

Keep the [fallible tangent recovery and paired diagnostics](rustdoc-audit.md#retained-tangencies-and-span-pairs-21-december-2026).
The circle now appends proved matches directly to one fallible list.
Both consumers reserve a separate table of roots and multiplicities.
Revisit the table if the incidence solver accepts borrowed witnesses.

Three Linux processes per revision ran the same ten tests sequentially.
Median elapsed time was 906 ms at `3b501e163` and 869 ms after the change.
Maximum process RSS was 41,108 and 40,844 KiB respectively. Other checks
ran concurrently. These observations include the test harness and do
not establish a performance trend. The all-feature development test
executable grew by 63,976 bytes on disk and 47,884 text bytes including
the conic work checks and four new tests. Shipped size and heap traffic
per query remain unmeasured.

### Parallel and circle contacts (21 December 2026)

Keep the [resource checks in circle incidence and inverse replay](rustdoc-audit.md#parallel-and-circle-contacts-21-december-2026).
They distinguish an unavailable geometric proof from a refused calculation
before trying the next chart. Revisit them if the lower solvers separate
these outcomes in their return types. The contact buffers use fallible
reservations with the same initial slot counts.

Three fresh Linux processes per revision ran nine existing tests in
sequence, including exceptional inverse fibers, tangency, finite arc
selection and Boolean pair replay. Median elapsed time was 893 ms at
`df34acd1d` and 878 ms after the change. Maximum process RSS was 42,292
and 41,168 KiB respectively. These samples include the test harness and
concurrent validation and do not establish a trend.
The all-feature development test executable grew by 95,648 bytes on disk
and 72,644 text bytes, including both new regressions. Shipped size and
heap allocations per query were not measured.

### Evaluation on authored restrictions (21 December 2026)

Keep the [shared range checks](rustdoc-audit.md#evaluation-on-authored-restrictions-21-december-2026).
They preserve cancellation across stored endpoint hits and identify
failed derivative range checks as evaluation. Revisit the outer check
if every comparison and endpoint lookup carries the original signal.

On Linux x86-64 the development probe replayed exact SVG for two cyclic
splines and their twice-trimmed reversed images. It repeated rational
point, seam and derivative queries 128 times, then evaluated a symbolic
interior parameter. Three fresh runs per build and policy matched certified
outputs, SVG bytes, dispatch and heap counts. `STRICT` used 53,212 allocations,
1,251 reallocations and a 285,304-byte peak. `APPROXIMATE_512` used 53,297,
1,257 and 285,704 respectively. Median elapsed time rose from 305.93 to
315.37 ms under strict evaluation and changed from 314.14 to 313.98 ms
under the approximate policy. These shared-host timings establish no
speed improvement.

The probe grew by 9,104 bytes. Four unchanged integration executables
grew by 3,984 to 9,080 bytes. The 256-control NURBS benchmark grew by
856 bytes and verified 50 cached midpoints in each build. These sizes
apply only to development executables.

### Spline parameter cancellation (21 December 2026)

Keep the [original parameter checks](rustdoc-audit.md#spline-parameter-cancellation-21-december-2026)
around point and derivative evaluation. An interrupted comparison can
lose its cause and a reduced parameter can lose the original signal.
Revisit the outer checks if scalar comparisons acquire cancellation
receipts that survive parameter changes.

The Linux x86-64 development probe replayed cyclic quadratic polynomial
and weighted splines through exact SVG, checked 128 sets of rational
points, derivatives and seam visits per curve, then compared ordinary
and wrapped symbolic points and jets. Three fresh runs per build and
policy matched exact SVG bytes, dispatch counts and heap requests.
`STRICT` used 20,829 allocations, 575 reallocations and a 144,176-byte
peak. `APPROXIMATE_512` used 20,914, 581 and 144,576 respectively.
Median times changed from 118.48 to 117.74 ms and from 120.77 to
120.38 ms. Concurrent builds limit timing comparisons.

The 256-control NURBS benchmark verified all 50 cached midpoints
against homogeneous de Boor evaluation in both builds. Its executable
grew by 9,704 bytes and the probe by 24,424 bytes. Three unchanged
integration executables grew by 4,112 to 11,776 bytes. Development
measurements establish neither shipped size nor a speed improvement.

### Planar proof refusals (21 December 2026)

Keep the [planar query guard](rustdoc-audit.md#planar-proof-refusals-21-december-2026).
Once a query exhausts work or storage, another successful witness must
not replace its diagnostic. Recheck the guard if Hypercurve changes
how it represents geometric uncertainty or resource refusals.

The Linux x86-64 development probe selected cylinder faces for
intersection with a box, partitioned the cylinder in both operand
positions and replayed both archives. Volume remained `16π`. Three
fresh runs per revision and ambient policy matched in archive bytes,
dispatch counts, 914,957 allocations, 7,834 reallocations and 1,975,527
peak live requested bytes. Median elapsed seconds changed from 2.118
to 2.113 under `STRICT` and 2.116 to 2.114 under `APPROXIMATE_512`.
Concurrent tests limit timing comparisons. The probe grew by 5,152
bytes and the unchanged `periodic_cylinder` and `face_charts` test
executables by 5,480 and 5,488 bytes. These development measurements
do not establish shipped size or throughput.

### Cylinder support refusals (21 December 2026)

Keep the [resource check](rustdoc-audit.md#periodic-chart-holes-and-cylinder-supports-21-december-2026)
when extending axial traces. A refused UV bound or trim must stop the
partition even when a shorter trace would complete it. Recheck the
other optional planar proofs when their failure contracts change.

The Linux x86-64 development probe cut a radius-two, height-four
cylinder with a box at `x = 1`. Each fresh process built both graphs,
partitioned the cylinder in each operand position, checked four edits,
serialized, validated and re-encoded each model, and checked volume
`16π`. Under both ambient policies the strict partitions retained
identical archive bytes per operand, dispatch counts, 644,804 allocations,
5,975 reallocations and a peak of 1,388,003 requested live bytes.
Residue after releasing the two strings was 113,704 bytes with tracing
enabled. Three interleaved runs per build gave median elapsed times
of 1.562 to 1.568 seconds under `STRICT` and 1.548 to 1.547 seconds
under `APPROXIMATE_512`. Concurrent builds and tracing limit timing
interpretation.

The unoptimized probe grew from 70,187,568 to 70,190,248 bytes.
The axial cut, periodic cylinder and face chart test executables grew
by 2,640, 2,576 and 2,960 bytes respectively with the same fixtures
in each build. These are development artifacts. No release size or
throughput conclusion follows.

### Constant spans and tensor overlaps (21 December 2026)

Keep the [point components and knot checks](rustdoc-audit.md#constant-spans-and-tensor-overlaps-21-december-2026).
When a common rational support has constant graph abscissa, Hypercurve
checks the homogeneous residuals and stores one parameter product per
matching span. HyperBREP evaluates both ends of each positive-length
spline overlap before merging. Revisit shared endpoint work on long
continuous knot sequences while preserving the one-sided error cases.

Three single-threaded runs per Linux development harness gave these
median elapsed times and maximum process RSS. The comparison uses
the same two existing tests in each pair. The additional cases had
no successful baseline.

| Workload | Before, ms | After, ms | Before, KiB | After, KiB |
| --- | ---: | ---: | ---: | ---: |
| Spline charts and other circle branches | 53.48 | 52.61 | 19,080 | 19,044 |
| Cone generator and knot refusal | 122.80 | 122.14 | 28,908 | 28,900 |
| Two constant-span regressions | — | 31.26 | — | 17,376 |
| Three tensor regressions | — | 931.60 | — | 30,228 |

The planar test executable grew by 8,576 bytes and the spatial one by
48,416 bytes. These include test changes and one extra spatial case.
Builds ran concurrently. These observations establish neither a speed
improvement nor a shipped size or memory bound.

### Hypercurve crossings on shared arcs (21 December 2026)

Keep the [ordered crossing checks](rustdoc-audit.md#crossings-on-shared-arcs-21-december-2026).
The rational solver removes the certified parameter correspondence
before projecting the remaining equations. The parallel solver stages
the isolated parameter pairs for replay. Revisit the extra projection
when the finite-domain solver can reuse that evidence across trims.

The Linux development test binaries at `52244f537` and after the fix
included the same 2,933 tests. Five unchanged cases covering retained
branches, self-intersections and oriented parallel domains ran in
3.13 s and 3.17 s respectively (median of three fresh processes each).
Maximum observed RSS was 34,388 and 34,136 KiB. All four new cases
failed before the change. Together they took 3.91 s after it, with
33,892 KiB peak RSS. These samples include the harness and concurrent
build activity. They establish no speed or memory trend.

The revised test executable grew by 11,080 bytes on disk, including
7,008 additional text bytes. Build paths differed. Per-query heap
usage and shipped size remain unmeasured.

### Hypercurve parallel intersection retries (21 December 2026)

Keep the [resource checks before fallback](rustdoc-audit.md#parallel-component-retries-21-december-2026).
They prevent a second method from masking a denied attempt and use
the existing classification and pair error paths. Revisit them if
the lower kernels separate optional geometry from resource errors.

Three fresh Linux processes per revision ran the same tests for
rationalized circle overlap, finite parallel components and exterior
zero offsets in sequence. Median elapsed time went from 11.46 s at
`7916362dd` to 11.51 s. Maximum observed process RSS went from
43,020 to 42,832 KiB. These samples include harness startup and
assertions and do not establish a performance trend. The all-feature
development test executable grew by 77,936 bytes on disk, including
51,912 additional text bytes and two new tests. Shipped size and
heap cost per query remain unmeasured.

### Hypercurve region pair refusals (21 December 2026)

Keep the [shared refusal check](rustdoc-audit.md#folded-charts-and-region-pair-refusals-21-december-2026)
before either consumer interprets the pair. It visits the reported
blockers once and allocates no collection. Reconsider the scan if the
pair kernels come to guarantee resource failures only in the error channel.

The Linux development probe built and replayed one folded face, cut
it in both orders and checked the resulting regions and carriers.
The table gives median milliseconds across three fresh processes and
peak live heap bytes above entry. The baseline used the pair kernels
from `128cf5a9f`. Approximate callers required a certified result.

| Gap covered | Caller | Before (ms) | After (ms) | Peak bytes both |
| --- | --- | ---: | ---: | ---: |
| None | Strict | 1,432.00 | 1,432.87 | 615,672 |
| None | Approximate 512 | 1,450.49 | 1,451.62 | 619,536 |
| Half | Strict | 1,098.60 | 1,064.64 | 663,896 |
| Half | Approximate 512 | 1,098.21 | 1,092.20 | 666,752 |
| All | Strict | 859.85 | 868.24 | 563,921 |
| All | Approximate 512 | 868.86 | 858.06 | 564,937 |

Within each row, dispatch counts and heap observations matched across
all six processes. The probe grew by 2,496 bytes on disk, including
1,492 more text bytes. These samples include the test assertions and
archive write. They give no timing bound for blocked pairs or shipped
size estimate.

### HyperBREP radial turns (21 December 2026)

Keep [selected turn recovery](rustdoc-audit.md#hyperbrep-radial-turns-21-december-2026)
for coplanar revolution faces. Only a missing scalar cut triggers the
factor search. Reconsider sharing the factorization across several
selected roots of one span as larger profiles are measured.

The Linux development probe intersected a replayed quarter turn with
a perforated plane. Each strict sample used a fresh process and includes
the returned contact. Heap values are peak live bytes above entry.

| Profile | `c869914ba` (ms) | After (ms) | Peak bytes after | Refinements after |
| --- | ---: | ---: | ---: | ---: |
| Line | 55.80 | 55.74 | 136,346 | 0 |
| Linear NURBS | 79.44 | 78.84 | 139,962 | 0 |
| Cubic with rational turns | 116.24 | 117.20 | 208,154 | 30 |
| Cubic with quadratic turns | refused | 408.69 | 402,408 | 70 |
| Weighted cubic with quadratic turns | refused | 463.31 | 429,296 | 148 |

The two refusals reported
`UnrepresentableParameter`. The other three retained their allocation,
solver work and dispatch counts. The probe executable grew from
67,990,048 to 68,009,384 bytes. Single samples on a shared host cannot
establish a speed trend, a memory bound or shipped size.

### Hypercircuit exchange deadline (21 December 2026)

Keep a common deadline for request, reply, diagnostics and child exit.
Unix uses nonblocking pipes with the already locked `rustix` package.
This removes three blocking workers from each exchange. Other platforms
check for worker completion before joining. Review cancellation on those
platforms when native subprocess fixtures are available.

The Linux development probe launched a shell, copied an exact-limit
reply before consuming stdin and checked the returned package against
the source. Each row compares 20 completed calls per revision with
`94a427585`. Padding adds the indicated bytes to each direction.

| Padding | Median ms before | Median ms after | Peak requested bytes before | Peak requested bytes after |
| --- | ---: | ---: | ---: | ---: |
| None | 5.48 | 2.56 | 1,981 | 1,960 |
| 256 KiB | 24.61 | 22.02 | 1,050,168 | 1,049,816 |

Both cases retained 1,207 requested bytes with the reply and zero
after drop. The development probe shrank from 7,541,848 to 7,495,664
bytes. Timing includes process scheduling. Heap counts exclude the
child, pipe buffers and thread stacks. Shipped size and release timing
remain unmeasured.

### Hyperpath stationary cubic returns (21 December 2026)

Keep the extra splits. At `110afe4b0` the mixed scheduler published
one cubic edge even when a cubic reached a shared corner at both
an endpoint and an interior turn. For 3t(bt−a)², the return at
a/b needs both the peak and the matching limits of all coincident
traversals. The previous timings below describe incomplete graphs.

| Return | Cubic spans | Previous µs | Complete µs | Previous peak bytes | Complete peak bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1/2 | 4 | 73 | 288 | 16,120 | 21,872 |
| 3/4 | 3 | 69 | 243 | 16,120 | 18,040 |
| 4/5 | 5 | 80 | 1,497 | 16,456 | 57,788 |

The last case needs two radical parameters. Retained live requests
rose from 10,104 to 47,800 bytes. Review expression reuse on these
spans as mixed schedules grow. A cubic with the same two stationary
abscissas but a strictly increasing ordinate still took 24 rational
comparisons and two point comparisons. Its medians were 46.740 and
46.695 µs. Dispatch and heap records matched for all 34 unaffected
policy and fixture combinations. The linked development probe grew
by 34,032 bytes.

The `2026-12-21-stationary-returns` evidence includes the full reports'
construction and teardown counters, cold observations, and 56 strict
repeat timings per side across eight alternating runs. Times measure
construction through return. Peaks are additional requested heap
bytes on the measurement host.

### Hyperpath repeated corner visits (21 December 2026)

Keep the repeated corner evidence. At `b84d01ac1` two closed cubics
yielded only the first of four endpoint turns. Reversing a cubic
could also make a schedule fail when the first turn became undecidable.
The mixed scheduler now retains both the undecided turn and the
certified witness on the other ray. It still refuses the pair if no
turn is certified.

The initial implementation added eight bytes per temporary fragment.
Deriving the input family from the fragment tag removed that growth.
The public pair stayed at 72 bytes on this host. The linked development
probe shrank by 2,720 bytes. Dispatch matched for all 22 unaffected
cases across both policies. The two-loop schedule used 13 additional
rational comparisons and the same 15 point comparisons. On the
near-antiparallel forward case, recording the second turn raised
allocation calls from 5,102 to 6,269 with peak live requests still
at 42,289 bytes.

An initial strict timing for 32 separated fragments rose from 605 to
667 µs. Eight further alternating runs yielded medians of 519 and
516 µs over 56 repeat samples per revision. The two loops took 2.756
and 2.750 ms. For the reversed near-antiparallel pair, a 0.832 ms
refusal became a 1.357 ms schedule with two faces. The
`2026-12-21-repeated-corners` records include the initial layout,
cold observations and repeat runs. Recheck turn costs in longer
schedules with many symbolic endpoints.

### Hyperpath quadratic boundary separation (21 December 2026)

Keep the endpoint test for quadratic fragments on opposite sides
of a shared box boundary. At `7564ebe3e` the mixed scheduler stopped
at the first cap pair or diamond corner. A unit-weight lens now
returns both faces. The near-unit lens retains two walks with blocked
integrals. The smaller diamond retains both undecided area signs.

| Strict fixture | Prior refusal, ms | New schedule, ms | Prior peak bytes | New peak bytes |
| --- | ---: | ---: | ---: | ---: |
| Unit lens | 0.233 | 0.400 | 14,408 | 20,888 |
| Near-unit lens | 1.109 | 1.349 | 19,384 | 29,564 |
| Diamond at 2⁻²⁰⁰ plus a hidden perturbation | 1.723 | 3.413 | 37,960 | 61,800 |
| Diamond at 2⁻³⁶⁰ plus a hidden perturbation | 1.498 | 3.690 | 28,376 | 48,514 |

The `2026-12-21-quadratic-boundary` records retain cold samples and
14 repeat measurements per side in the final two isolated runs.
Medians include construction of the returned report. Peaks measure
additional live requested heap bytes. The class grew from one byte
to five on this host. The full record stayed at 72 bytes and the
linked development probe grew by 504 bytes.

Running siblings after a newly completed lens changed cached rational
dispatch. In separate processes, gap, corner, sibling and cubic refusal
traces matched on both policies. The interior tangency still fails
separation after eight extra rational comparisons. Recheck cache
effects in longer mixed schedules.

### Hyperpath quadratic contacts (21 December 2026)

Keep exact symbolic chord roots, the weighted gap test and the
positive-ratio fallback for conic extrema. At `d56117a47`, even a chord
through both endpoints could lose its visits when the weight was
1 + 2⁻²⁰⁴⁸ behind a trigonometric identity. The mixed scheduler could
then refuse the envelope. It now returns both visits, the exact extrema
and two walks blocked on area. This partial schedule took 1.404 ms
under strict policy and reached 57,364 additional live heap bytes.
The previous refusal took 0.634 ms and reached 44,992 bytes.

The initial shortcut also bypassed rational arithmetic. A later
polynomial secant then needed 27 allocations instead of ten. Restricting
the shortcut to symbolic coefficients restored the dispatch traces and
allocation records for all 12 ordinary chord and secant cases across
both policies. A noisy first timing round prompted eight further paired
runs. Their strict medians were 7,577 and 7,254.5 ns for the polynomial
secant and 487,192 and 488,717 ns for mixed secant scheduling. A
potential touch at the peak still returns `Unknown` after five additional
rational comparisons. The linked development probe grew by 20,176 bytes.

The `2026-12-21-conic-contacts` records retain both rejected attempts,
the final runs and separate cold observations. Repeat medians use
56 calls per version and case after the first call of each process
sequence. Heap figures count requested layouts on one Linux host.
Recheck symbolic input costs and the separate curve-pair admission
limits at release.

### Native ownership (21 December 2026)

Keep the [ownership fixes](../../bindings/README.md#native-ownership).
At `248ccc488`, temporary Python scalar owners could die before a native
polygon call and TypeScript could route live handles to another loader.

With pre-existing real coordinates held live in both versions, the two
run medians for constructing and dropping a Python triangle region were
17,711 and 17,143 ns before, then 23,417 and 23,067 ns with retained
borrows. Packing 64 XYZ rows peaked at 31,209 and 89,625 Python-traced
bytes respectively. A slotted view reduced the first proposal's peak
of 157,209 bytes. Revisit large arrays at release.

In the ES2020 build, creating and releasing one scalar through a counting
loader took 13 ns before and 43 ns afterward in both runs. JavaScript
grew from 17,176 to 18,422 bytes. The first implementation used two
compiler-generated weak maps and took over 900 ns. Storing the token
directly on the wrapper broke cleanup of frozen objects. Keep shared
disposal state for aliases.

A Go caller querying real cube bounds and immediately freeing all
coordinates used one 48-byte Go allocation per query through either
cleanup path. Transferring coordinates to longer-lived owners can have
different costs. The shared library was unchanged between measurements.
The `2026-12-21-native-ownership` records cover one Linux host, exclude
native allocations and use a stand-in TypeScript loader.

### Native integer inputs and Go diagnostics (21 December 2026)

Keep the [checked conversions](../../bindings/README.md#counts-and-integer-inputs)
and same-thread status handling. At `3879a38fe`, unsigned conversion
could turn an invalid count into a small valid one. Python could publish
empty geometry for a cube of width 2^128. Go could copy stale error text.

With the same 23,153,432-byte release shared object, median times for
constructing a zero-radius three-segment circle, querying empty bounds
and freeing the result changed from 757 to 786.5 ns in C++, 1,649 to
1,768.5 ns in Go and 18,182 to 18,274 ns in Python. Go retained three
allocations and 72 bytes per call pair in its own heap. The C++ probe
stayed at 17,544 bytes and the Go benchmark grew by 560 bytes.
Python integer round trips took 5,112.5 and 4,838 ns respectively.
One triangular face with buffer export took 75,741.5 and 79,186.5 ns.
Median Python-traced peak over ten face calls grew from 1,784 to
2,369.5 bytes. The checked path passes native-width length arguments.

The TypeScript facade flattened 100 triangle rows into a recording
loader in 15,656 and 9,358 ns respectively. Emitted JavaScript grew by
733 bytes. This excludes native work. These are ten-sample timing
observations per version on one shared host, with two peak samples.
They give no general latency or total-memory bound. Recheck large face
lists and the scheduling cost of concurrent calls at release. The
`2026-12-21-native-integers` evidence includes both measurement rounds.

### Faceted STEP coordinates with rational proofs (21 December 2026)

Keep the [shared geometric conversion](../../crates/hyperbrep-io/PERFORMANCE.md#certified-coordinates-in-faceted-export-21-december-2026).
At `3f32b2588` only the advanced writer could encode a cube with
width `(√3 + √2)(√3 − √2)`. The faceted writer now borrows stored
ratios and asks for a proof when one is missing. For this cube the
proof path requested 28,253 bytes versus 17,149 with stored coordinates.
Both had 7,898 bytes of peak live growth and zero residue after drop.
The width limit applies to the ratio and does not bound proof work.

All 14 existing benchmark cases retained their allocation counts and
requested bytes. Median time ratios ranged from 1.004464 to 1.054733
unoptimized and 0.971944 to 1.024162 with just the exchange crate
optimized. Linked text grew by 3,276 and 1,980 bytes for the unoptimized
faceted and advanced benches, by 2,304 and 408 bytes with the crate
optimized, and by 2,956 bytes for the unoptimized cube probe. Production
Rust grew by 11 lines. These are development images. Recheck common
stored-coordinate paths and recognition costs on larger expressions
at release or when the scalar proof changes.

### Signed quarter turns on split conics (21 December 2026)

Keep the [bounded scalar proof](rustdoc-audit.md#signed-quarter-turns-on-split-conics-21-december-2026).
At `8a2bcb4d6`, none of the four split circle and ellipse fixtures
could publish both edges with their original seam. All four now
validate in a fresh process. The additional pair search spends the
existing work allowance only after direct projection declines.

For a common completed query, invert the start point of a radius-five
circle spanning a full turn from √2 radians. Both revisions returned two
visits. Each of three warm calls made 3,418 → 2,664 allocations and
92 → 78 reallocations. Requested bytes fell from 193,033 to 145,393
and peak live growth from 8,170 to 8,051 bytes. Both held 112 bytes
until drop and left zero residue. At zero radians both requested 1,600
bytes with 360 bytes of peak growth.

Rust 1.95 on x86-64 Linux, unoptimized development probe. Linked text
grew by 12,000 bytes. These measurements cover allocator requests and
the probe image only. Recheck pair search costs on expressions with
many unrelated angles at release or when changing the proof budget.

### Segmented revolution angular storage (21 December 2026)

Keep the [checked reservation and empty result](rustdoc-audit.md#segmented-revolution-and-buffer-refusal-21-december-2026).
At `5d4207385`, refusing the angular table aborted both revolution
operations, even on an empty region. Empty inputs now skip the table
after validation. Nonempty inputs reserve once and report a failed
request with its element count.

Rust 1.95, x86-64 Linux, unoptimized development probe with dispatch
tracing compiled in. Each row gives the median of three repeated calls
per policy and operation after warmup, with tracing off. The probe
retained the output through measurement and checked release after drop.
Requested bytes include growth, peak bytes count live growth above
the starting level, and neither measures RSS.

| Profile and sweep | Allocation calls before → after | Requested bytes before → after | Peak bytes before → after |
| --- | ---: | ---: | ---: |
| Empty, 270°, 128 segments | 7,651 → 9 | 444,144 → 432 | 117,920 → 288 |
| Square, −270°, 9 segments | 2,862 → 2,860 | 184,150 → 183,574 | 20,731 → 20,155 |
| Square, 360°, 12 segments | 2,863 → 2,861 | 179,880 → 179,496 | 22,977 → 22,593 |

Median retained bytes stayed at 144, 4,272 and 5,040 respectively.
The four Rust implementation files grew by 1,058 bytes including tests
and comments. The linked development probe shrank by 4,576 bytes,
with 2,264 fewer text bytes and 403 fewer static disassembly rows
including padding. No shipped-size, executed-instruction or latency
claim. Recheck at release and when extending fallible allocation to
profile rows, wall triangles or cap assembly.

### Hyperpack exact search placements (20 December 2026)

Keep the [complete layout](rustdoc-audit.part-5.md#hyperpack-exact-search-placements-and-replay-20-december-2026)
for subsequent verification and snapshot export. On x86-64 Linux
with Rust 1.100.0, the report occupies 312 bytes, up from 288 at
`b3c742c2c`. The solver transfers the existing placement vector to
the caller. The previous report dropped it on success. The two
library files grew by 939 source bytes including documentation.

| Fixed fixture | Additional bytes held with report | Peak live requests on first call, both revisions |
| --- | ---: | ---: |
| Empty inventory | 0 | 120 |
| Two adjacent unit cubes | 678 | 2,672 |
| Twelve unit cubes in a row | 3,806 | 50,264 |
| Three boxes requiring axis separation | 513 | 4,375 |
| Same three boxes with a three-node limit | 0 | 4,375 |
| Two 2 × 2 × 1 boxes in a 3 × 3 × 1 bin | 0 | 2,644 |

The all-feature development probe kept the inputs alive, measured
one cold call and two repeats per process, and sampled again after
dropping each report. Allocation and resize counts, bytes requested,
peaks and post-drop balances matched at each step. The extra live
bytes in the table are the retained output, including spare capacity,
ids and coordinate storage. The matched probe’s text section grew
by 1,576 bytes and data by 32 bytes. These are development measurements.
Stack, instruction counts and deployment capacity remain unmeasured.
No uniform memory or timing bound follows. Revisit storage at the
next release if consumers hold many successful reports concurrently.

### Hypercircuit Shockley current replay (20 December 2026)

Keep the [stable current calculation](rustdoc-audit.part-5.md#hypercircuit-shockley-current-replay-20-december-2026).
A single grounded diode with unit scales and half damping reaches
±2⁻ⁿ after one Newton proposal. Each row covers ten solves per sign
including AC promotion of the converged reports. Two fresh processes
per revision gave the same counts on x86-64 Linux with Rust 1.100.0.
Requests include reallocations. Compare costs only for the two rows
where the parent also completed all 20 solves.

| n | Completed before | Completed after | Requests before | Requests after | Bytes before | Bytes after |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 64 | 20 | 20 | 4,763 | 2,784 | 359,664 | 293,616 |
| 256 | 20 | 20 | 5,027 | 2,572 | 376,896 | 279,592 |
| 1024 | 0 | 20 | — | 2,672 | — | 291,944 |
| 4096 | 0 | 20 | — | 2,572 | — | 285,352 |
| 16384 | 0 | 20 | — | 2,572 | — | 303,784 |

Each incomplete attempt returned `UnknownResidual`. Development
executable text grew from 3,983,821 to 3,987,733 bytes. This leaves
runtime, peak memory and shipped size open. At phase close, recheck
the shared cutoff on networks with opposing currents and multiple
exponential sources.

### Hypercircuit pulse timing and exponential ramps (20 December 2026)

Keep the [timing checks and stable ramp](rustdoc-audit.part-5.md#hypercircuit-pulse-timing-and-exponential-ramps-20-december-2026).
A simplified cycle index can lose a clock's stop signal. A rise of
1 − exp(−2⁻¹⁰²⁴) previously lost its positive sign at precision −16.
At the next phase close, review whether Hyperreal can retain the sign
and the small residual with fewer allocations across circuit laws.

Two fresh processes per revision ran 20 evaluations and rational
enclosures per input on x86-64 Linux. The unit rise has elapsed fraction
2⁻ⁿ and the enclosure request uses exponent −2n − 8. Counts include
reallocations. Both runs gave these totals for each group of 20.

| n | Requests before | Requests after | Bytes requested before | Bytes requested after |
| --- | ---: | ---: | ---: | ---: |
| 1 | 629 | 709 | 24,456 | 40,616 |
| 64 | 724 | 824 | 31,824 | 46,864 |
| 1024 | 764 | 864 | 116,424 | 114,664 |
| 2048 | 764 | 864 | 206,152 | 186,472 |
| 4096 | 764 | 864 | 385,608 | 330,088 |

The separate mixed-signal probe retained the same session fingerprint
and 19,151 requests for 1,514,661 bytes. Its development executable
text grew from 4,843,967 to 4,852,019 bytes. These measurements leave
peak memory, runtime and shipped binary size open.

### HyperBREP independent polar charts (20 December 2026)

Keep the [polar coverage proof](rustdoc-audit.part-5.md#hyperbrep-independent-polar-charts-20-december-2026).
It admits complete spherical caps and latitude bands across changes of
frame without replacing their authored trims. The three production files
grew by 53 lines and 1,816 bytes including Rustdoc. Different surface IDs
can require additional exact comparisons and copies of frame data. Review
those costs for longer band chains and distinct spheres sharing a rim at
the next phase close.

On x86-64 Linux the development replay executable grew from 79,699,144
to 79,705,960 bytes and its text from 45,840,910 to 45,845,050 bytes.
Three fresh processes per revision constructed and replayed a split
sphere, a banded sphere and a cylinder intersection in their original
frames under both policies. All 18 archive, volume and dispatch outputs
matched, with certified receipts. Median elapsed time went from 0.908 s
to 0.924 s and median process peak RSS from 36,396 to 36,652 KiB. The
short development runs shared a host with builds. They establish neither
a performance trend nor a bound on shipped code or memory.

### HyperBREP coaxial walls and torus multiplicity (20 December 2026)

Keep the [periodic shell changes](rustdoc-audit.part-5.md#hyperbrep-periodic-wall-frames-and-repeated-torus-sheets-20-december-2026).
They recover valid coaxial shells whose walls use different frames
and diagnose overlapping torus sheets at the first repeated open cell.
The six production files grew by 71 lines and 3,183 bytes including
Rustdoc. The union proof can check a chart twice, first to partition
the walls by height and again to certify the selected rectangles.
Revisit this cost on finely subdivided walls at the next phase review.

On x86-64 Linux the development replay executable went from 79,484,832
to 79,476,240 bytes, with text from 45,744,390 to 45,740,930 bytes.
Three fresh processes per revision built and replayed eight original
common-frame shells under each of two policies. All 48 archive, volume
and dispatch outputs matched and both policies certified the results.
Median wall time was 15.082 s before and 14.938 s after. Median peak
process RSS was 36,972 and 36,608 KiB respectively. These shared-host
observations cover the common cases only. They establish no speedup,
memory bound or release size effect.

### Hypercurve straight butt strokes (20 December 2026)

Keep the [direct rectangle proof](rustdoc-audit.part-5.md#straight-butt-stroke-regularization-20-december-2026).
For a directed nonzero segment with certified positive half-width,
the constructed traversal already proves a simple filled-left
rectangle. Reusing it preserves the four sources and avoids unary
arrangement. Round ends still use their existing construction.
The production change adds 19 lines and 834 bytes including the proof.

The x86-64 Linux development board executable went from 47,537,464
to 47,532,544 bytes. Text decreased from 36,592,314 to 36,590,910 bytes.
Static disassembly rows with mnemonics increased by 36 to 6,448,165.
These are development measurements. They do not bound shipped code,
executed instructions, stack use or total memory.

Compared with the preceding exact stroke implementation, six alternating
fresh processes per revision loaded 768 disjoint tracks split equally
among horizontal, 3–4–5 and unit diagonal directions and measured every
area. Median elapsed time fell from 724.34 to 191.80 ms. Median process
peak RSS fell from 27,046 to 21,812 KiB. For 768 unit diagonals alone,
a single run on each revision took 1,846 then 510 ms.

The two-board gate took 129.964 then 111.853 s, with process peak RSS
420,980 then 407,960 KiB. The 213 displayed diagnostic headers matched.
Concurrent work and host load varied. Recheck the margin against the
120 s gate with large oblique boards at the next release or phase close.

### HyperDRC decimal straight tracks (20 December 2026)

Keep the [exact butt stroke](rustdoc-audit.part-5.md#kicad-track-bodies-and-inherited-usb-limits-20-december-2026).
A translated 0.11 mm track used to violate a 0.11 mm threshold and a
unit diagonal had too little area. The importer now pays for native
offsets and their proofs. The four HyperDRC production sources grew
by six lines and 129 bytes including docs.

On x86-64 Linux the release development fixture executable grew from
47,484,520 to 47,537,352 bytes. GNU size reported 36,538,514 then
36,592,206 text bytes. Static objdump rows with mnemonics increased
from 6,437,714 to 6,448,104. These counts do not measure executed
instructions or shipped binaries.

Six alternating fresh processes per revision loaded 768 disjoint tracks
in equal numbers of horizontal, 3–4–5 and 45° directions. They measured
each native area and kept the board alive. The median elapsed time was
252 then 1,317 ms, with median process peak RSS of 23,980 then 26,940 KiB.
In separate single-direction runs the extra time concentrated in the
irrational normal. The original runs used rounded bodies. These costs
compare different source fidelity under concurrent host work.

Both revisions exceeded the 120 s two-board limit. Reconsider redundant
arrangement work for proved rectangular boundaries at phase close and
measure the complete gate on an idle host. Keep the source precision,
diagnostics, thresholds and next-operation evidence.

### Hyperpath unresolved walks (17 December 2026)

Retain the [walk evidence](rustdoc-audit.md#hyperpath-unresolved-walks-17-december-2026)
to prevent a hole from becoming material when the enclosing conic lacks
an integral. On x86-64 Linux the graph grew from 120 to 144 bytes. The
vector is empty until a walk fails. Its records refer to existing directed
edges and keep the exact sum alive if only the sign comparison failed.
The number of records cannot exceed the directed edge count. Expression
storage depends on the retained scalar graphs.

Compared with `3329f0b18`, the development measurement binary grew from
8,667,736 to 8,673,600 bytes. The complete two-lens case had identical
requested heap metrics in six calls per policy. Its median time over
the last five calls was 3.70 then 3.65 ms under strict policy and 3.69
then 3.62 ms under the permissive policy. Other jobs ran concurrently.
The incomplete lens and small diamond previously lost evidence. Both
now request one extra 256-byte allocation. Retaining the diamond sums
increased peak live requests by up to 5,096 bytes and retained requests
by up to 10,248 bytes. After result destruction the measured balances
matched the parent. All six dispatch comparisons agreed.

The measurements concern one serial Linux test process per revision,
including construction of the arrangement report from four prepared
curves. They establish no speedup, stack limit or deployed memory bound.
Recheck the cost of retaining exact sums on long walks and large sets
of unresolved components at the next phase or release review.

### Hyperreal repeated quotients (17 December 2026)

Retain [indexed quotient recovery](rustdoc-audit.md#hyperreal-repeated-quotients-17-december-2026).
It recovers twelve exact HyperBREP plane-image comparisons after replay.
The preceding strategies retain their order. When native projection
has spent its node allowance, the optional recovery can spend another
8,192 work charges across indexing and projection. It retains at most
512 distinct recipe keys while building the index, one representative
per visited address and up to 512 completed projections during proof.
These counts do not bound the total bytes used by coefficients or caches.

On Linux x86-64 the development plane-section test executable grew
from 74,442,312 to 74,489,872 bytes relative to `086e5ff35`. Two
fresh processes per revision ran six rational cuts and both image
checks through affine replay, first under `STRICT` and then under
`APPROXIMATE_512`. All outcomes were certified. The twelve archive
hashes agreed. After excluding the first run per policy and process,
the ten-run medians were 93.71 and 92.85 ms before and after the
change under strict policy, and 93.28 and 92.82 ms under the second
policy. Peak process RSS ranged from 25,492 to 25,796 KiB before
and 25,532 to 26,204 KiB after. Other checks ran concurrently.
These controls measure previously completing cuts. They establish
neither a speedup nor a shipped-size or peak-memory bound. Revisit
the extra work and storage with larger replayed expression graphs.

### HyperBREP bilinear graph cuts (17 December 2026)

Retain [direct affine clipping](rustdoc-audit.md#hyperbrep-bilinear-graph-cuts-17-december-2026).
The irrational section that needed 19,545,014 bytes on `064a2a499`
now needs 305,028 bytes and replays within the default limits. Forming
the quadratic controls in homogeneous coordinates also avoids a
division followed by multiplication on the middle control. No
persistent cache or archive format change was needed.

On Linux x86-64, two fresh development test processes per revision
each ran six rational sections, including both image checks, archive
round trips and affine transport. Each process ran strict and then
approximate policy, with one initial batch and five warm batches per
policy. All results were certified and all twelve archive hashes
matched. Median warm time per batch went from 114.49 to 93.56 ms
under `STRICT` and from 114.06 to 93.40 ms under `APPROXIMATE_512`.
Peak process RSS was 31,008–31,316 KiB before and 25,732–25,776 KiB
after. The matched test executable shrank by 14,304 bytes. These are
focused development measurements during other builds. Shipped size,
allocation totals and release performance remain unmeasured. Review
larger coefficient fields and replay of transformed curves at phase close.

### Hypercircuit schematic source history (17 December 2026)

Retain [the provenance changes](rustdoc-audit.md#hypercircuit-schematic-source-history-17-december-2026).
Each inline symbol now keeps its definition site independently of
its placement. Automatic wire allocation retains a 128-bit counter
per design and skips live collisions. Source-aware validation indexes
endpoint findings as they occur. The index grows with the number of
such findings. Looking up each target still scans the history.
Review that cost on large invalid drawings at phase close.

Compared all-feature Linux x86-64 development builds with `3f393e6d7`.
The replay materialized a two-layer board under each policy, then
built and validated a separate 128-resistor drawing with incremental
signal connections and one batch ground connection. Its 254 wire
IDs, semantic JSON and all 1,539 existing source entries matched.
Both complete maps survived separate JSON round trips. The revised
map grew from 225,372 to 245,358 bytes for 128 definition records.
Both policies preserved certified board output and full dispatch counts.

| Policy | Events | Requests before / after | Requested bytes before / after | Elapsed ms before / after |
| --- | ---: | ---: | ---: | ---: |
| STRICT | 106,873 | 129,832 / 130,472 | 19,256,606 / 19,468,354 | 402.41–451.72 / 404.84–425.72 |
| APPROXIMATE_512 | 119,339 | 131,340 / 131,980 | 19,382,822 / 19,594,570 | 407.60–453.06 / 411.59–412.92 |

Ranges cover three alternating process pairs, each timing one warm
replay per policy. Trace runs were separate. Totals include
reallocations and serialization. The development probe's linked text
grew from 43,891,200 to 43,923,176 bytes and the corresponding library
archive from 148,338,660 to 148,497,982 bytes. Peak memory, shipped
size and performance on other drawings remain unmeasured.

### Hypercircuit cycle search (17 December 2026)

Retain [the shared count search](rustdoc-audit.md#hypercircuit-cycle-search-17-december-2026).
The exact ceiling for large rational requests removes a scan that
could span the full native count range. Symbolic requests can still
require one comparison per count. The bit-width cutoff chooses an
algorithm. Review that crossover and the cost of polling for longer
successful paths at phase close. Neither the cycle cap nor checked
buffer reservations bound whole-board work or memory.

Compared Linux x86-64 development builds against `50c870c8f`. The
two-layer materialization and coupled tuning replay preserved certified
results, four digests and full dispatch counts. Both routes grew from
six to ten, retained zero skew and satisfied the same request after
application and native JSON reload. The separate capacity fixture
required 4,096 cycles on a six-unit route. Both builds proved
`NoEligibleSpan` without publishing a route. This measures rejection.

| Workload | Dispatch events before / after | Requests before / after | Requested bytes before / after | Elapsed ms before / after |
| --- | ---: | ---: | ---: | ---: |
| Pair, STRICT | 129,352 / 129,352 | 36,084 / 36,072 | 4,569,385 / 4,541,049 | 111.16–129.38 / 110.40–122.95 |
| Pair, APPROXIMATE_512 | 141,818 / 141,818 | 37,592 / 37,580 | 4,695,601 / 4,667,265 | 118.44–131.15 / 120.11–132.29 |
| Capacity rejection | 65,803 / 358 | 57,068 / 189 | 3,909,313 / 41,121 | 33.53–37.52 / 0.47–1.22 |

Ranges cover one warm replay per process in three alternating pairs
for the completed workload and eight for rejection. Traces ran
separately. Requests include reallocations. Bytes are cumulative.
The paired probe's linked text grew from 43,886,736 to 43,916,892
bytes and the development library archive grew from 148,136,956
to 148,338,532 bytes. No claim about peak memory, shipped size or
general latency follows from these development samples.

### Hypercircuit tuning and placement anchors (17 December 2026)

Retain [the stricter checks](rustdoc-audit.md#hypercircuit-tuning-and-placement-anchors-17-december-2026).
Admission preserves missing proofs and refuses incomplete pin centroids.
Standalone tuning now checks the selected request and route identities
before publishing a proposal. A phase group can reuse board validation
for its members. Anchor checks scan the placement, footprint and binding
tables. Checking all pad references and earlier mappings for duplicates
can take quadratic work for a large fanout. Review indexing and the
timing spread at phase close.

Two Linux x86-64 development comparisons used the same two-layer
materialization and a separate coupled pair. The pair reached lengths
ten and ten from six and six, with exact zero skew. After applying both
routes, replay before and after native JSON reload found both targets
satisfied. The first comparison used `562bd3f6f` and the final change.
The second added two distance rules and placement resolution to both
runs and compared the intermediate tuning correction with the final
change. Within each comparison, certified outputs, source and document
digests, dispatch counts and allocation totals including reallocations
matched under both policies.

| Replay | Policy | Events | Requests | Requested bytes | Elapsed ms before / after |
| --- | --- | ---: | ---: | ---: | ---: |
| Pair | STRICT | 129,352 | 36,084 | 4,569,385 | 109.90–125.52 / 109.78–123.69 |
| Pair | APPROXIMATE_512 | 141,818 | 37,592 | 4,695,601 | 117.32–131.08 / 117.11–129.74 |
| With anchors | STRICT | 130,188 | 36,667 | 4,634,899 | 112.19–113.38 / 112.79–124.80 |
| With anchors | APPROXIMATE_512 | 142,654 | 38,175 | 4,761,115 | 119.45–121.03 / 120.81–133.04 |

Three alternating process pairs each measured a warm replay per policy
after builds finished. Separate runs supplied dispatch counts. Eleven
additional pairs with anchors gave median times of 112.20 / 114.23 ms
and 119.95 / 121.09 ms respectively. Ranges overlapped. The evidence
archive also retains concurrent samples and a failed comparison where
both builds used the anchor input. Rebuilding separately restored the
intended comparison.

Development rlib size rose from 147,866,818 to 148,136,828 bytes.
Linked text grew from 43,852,628 to 43,886,736 bytes for the first
comparison and from 43,930,180 to 43,936,376 for the second.
Peak memory, stack, release performance and shipped sizes remain open.

### Hypercircuit layout dimensions (17 December 2026)

Keep the [dimension checks](rustdoc-audit.md#hypercircuit-layout-dimensions-17-december-2026).
They preserve strict predicate failures and prevent a new class from
inheriting broken geometry after a direct edit. Checks poll solver work
around each decision. A failed ancestor constraint can require another
class resolution to check values surviving overrides. Revisit that cost
on long inheritance chains at phase close.

The Linux x86-64 all-feature development replay compared `966efc6e8`
with the correction. It included a named style, inherited class, two
conductors and one via. Both revisions matched on certified receipts,
document and source-map digests, two pad positions, drill and land
bounds, five copper features, six process features and every recorded
dispatch count. Allocation counts include reallocation.

| Policy | Events | Requests | Bytes requested | Elapsed ms before / after |
| --- | ---: | ---: | ---: | ---: |
| STRICT | 99,473 | 31,607 | 3,762,260 | 86.97–97.57 / 88.06–97.38 |
| APPROXIMATE_512 | 111,939 | 33,115 | 3,888,476 | 94.10–105.77 / 95.29–104.91 |

Three alternating process pairs measured one warm replay per policy
after builds finished. Separate runs supplied dispatch counts. During
concurrent builds the same comparison gave 120.62–183.99 / 107.72–181.82
ms and 137.31–200.11 / 111.33–150.89 ms respectively. Both comparisons
had overlapping ranges. Development rlib size rose from 147,722,356
to 147,867,690 bytes and linked probe text from 43,582,968 to
43,619,296 bytes. Peak memory, stack, release performance and shipped
sizes remain unmeasured.

### Hypercircuit live handle checks (17 December 2026)

Keep the [checks after direct edits](rustdoc-audit.md#hypercircuit-handles-and-module-bindings-17-december-2026).
Uniqueness can require a full list scan. Ancestor checks scan classes
per parent and track visited identities. An unrelated broken graph can
require a second layout validation restricted to the candidate's class
lineage. Binding a child now indexes both local net and port tables.
Review the cost for long chains and wide interfaces at phase close.

Compared with `105ebe996` on Linux x86-64, the all-feature development
probe built a bus and reversed slice, port, inherited class, resistor
and route. It connected the pins, compiled a bound child and checked
its flattened net. The root design also completed native JSON replay
and board materialization. Both revisions matched on semantic and
source-map digests, certified receipts, two pad positions, three copper
features, four process features, exact bounds and dispatch counts.

| Policy | Events | Requests before / after | Bytes requested before / after | Elapsed ms before / after |
| --- | ---: | ---: | ---: | ---: |
| STRICT | 56,624 | 17,067 / 17,078 | 1,982,754 / 1,984,631 | 53.93–54.96 / 52.64–56.38 |
| APPROXIMATE_512 | 62,622 | 17,968 / 17,979 | 2,060,250 / 2,062,127 | 58.01–58.38 / 55.66–59.11 |

Three alternating process pairs each measured one warm replay per
policy. Counts include reallocation. Dispatch came from separate runs.
The development rlib grew from 147,502,350 to 147,720,652 bytes and
linked probe text from 43,503,728 to 43,557,404 bytes. Timing ranges
overlapped during concurrent builds. Peak memory, stack, release
performance and shipped sizes remain unmeasured.

### Hypercircuit route validation and reusable parts (17 December 2026)

Retain the [live key checks and route refusals](rustdoc-audit.md#hypercircuit-reusable-parts-and-route-proofs-17-december-2026).
A lookup may scan a whole definition list to exclude duplicate keys.
The builder compares the current set of pin names with the snapshot
before publishing the same set on the instance handle. Route admission
polls solver work around ordered checks. Revisit large libraries and
long segment chains at phase close.

The Linux x86-64 development replay on `24c7a0db3` and the correction
instantiated a reusable two-pad resistor, added a two-segment route,
connected both pins, checked the design, serialized and reloaded it,
then materialized the board. Both revisions retained matching semantic
document and authoring trace digests, certified certainty, three copper
features, four process features, exact horizontal bounds and complete
layer aggregates. Three alternating processes per revision measured one
warm case per policy. Allocation requests include reallocations. A
separate recording matched all dispatch counts.

| Policy | Events | Requests before / after | Bytes requested before / after | Elapsed ms before / after |
| --- | ---: | ---: | ---: | ---: |
| STRICT | 56,420 | 15,676 / 15,677 | 1,806,909 / 1,806,957 | 49.19–53.81 / 52.59–54.88 |
| APPROXIMATE_512 | 62,418 | 16,577 / 16,578 | 1,884,405 / 1,884,453 | 53.87–58.16 / 56.89–58.00 |

The all-feature development rlib grew from 221,722,640 to 222,029,794
bytes. Probe text grew from 42,171,680 to 42,191,584 bytes. Both timing
ranges overlap under concurrent builds. These observations give no
release timing, shipped size, stack or peak memory guarantee.

### HyperBREP extrusion generators (17 December 2026)

Keep the [per-visit trims and selected cuts](rustdoc-audit.md#hyperbrep-extrusion-generators-17-december-2026).
A face query stores one additional profile parameter per generator.
It avoids recovering parameters from ambiguous anchors and clips
both charts for each visit. A selected line restriction needs a
certified planar image. Review repeated chart clipping and the cost
of overlapping generators at phase close.

On Linux x86-64 the development face chart test binary with identical
tests occupied 80,555,808 bytes on `ada05ed8d` and 80,525,696 after
the corrections. Two processes per revision ran the shifted anchors
case, including fixture construction, validation, replay and both
operand orders. Parent user time was 66–70 ms with 33,400–33,600 KiB
peak resident. The new path took 86–88 ms with 33,664–33,824 KiB
peak resident. The repeated anchor, NURBS and selected endpoint tests
peaked at 33,592, 34,216 and 34,896 KiB respectively on the new path.
These small development runs suggest a cost for the shifted case.
They give no release performance, allocation or stack bound.

### HyperBREP revolution trims (17 December 2026)

Keep the [axis and fold corrections](rustdoc-audit.md#hyperbrep-revolution-trims-17-december-2026).
One pass over the outer chart bounds the possible axis visits. Without
a retained witness, a profile inverse may still be needed. Planar
projection checks every meridian against each strip between adjacent
levels. A rational span of degree `n` uses a degree `2n` squared-radius
quotient. Each additional regular sheet can require another planar
union. Review the cost of multiple knots, holes and folds at phase close.

The parent lost contacts and canceled material. It supplies no matched
completion measurement. The Linux x86-64 development face chart test
executable occupied 80,365,680 bytes. Two processes each constructed and
reloaded four profiles and tested cancellation and both operand orders.
They peaked at 36,240 and 36,276 KiB resident including the harness.
These figures establish no release size, stack or allocation bound.

### HyperBREP polar trims (17 December 2026)

Keep the [closed point test](rustdoc-audit.md#hyperbrep-polar-trims-17-december-2026).
A latitude circuit needs a pass over its pcurves for cap recognition.
The two-wire case uses the band admission proof. A collapsed longitude
on a closed chart loop can require one planar intersection per outer
edge. Review repeated queries on highly subdivided rims at phase close.

The parent rejected a tangent hemisphere query and used boundary
points as interior witnesses on a spherical rectangle. There is no
matched cost comparison for these failed operations. The Linux x86-64
development test image was 79,800,056 bytes. Two processes running the
96 cap and band queries with construction and replay peaked at 35,336
and 35,388 KiB resident. The four reversed-cap queries including
construction peaked at 24,208 and 24,456 KiB. These measurements include
the harness. They establish no allocation, stack or release size bound.

### HyperBREP sweep reunion (17 December 2026)

Keep the [interval operation](rustdoc-audit.md#hyperbrep-sweep-reunion-17-december-2026)
for two restrictions of the same translation sweep. The parent failed
to reunite the cut pieces. The specialization compares complete motion
and material cycles before constructing a result. Pairing many holes
can take quadratic work. At phase close, review whether those comparisons
or repeated frame reductions warrant shared proof data.

The unit-square sweep with `z = (t + t²)/2` occupied 41,698 native JSON
bytes. The first working reconstruction copied canceled radicals into
the walls. Reuniting the middle with the ends gave 290,988 bytes, or
1,965,016 with operands swapped. Reducing derived frame and profile
coordinates first gave 41,717 and 41,707 bytes. These are development
variants of the new operation. The final no-default-feature consumer
reproduced the smaller sizes and per-order digests in two processes.
The orders represent equal sets but can choose different frames.

A separate Linux x86-64 development consumer applied nonuniform scaling,
reunited both ways and checked native replay and exact differences.
Its executable occupied 83,044,816 bytes. One process peaked at
37,948 KiB resident including construction and verification. See
`fkbefore`, `fkafter`, `fkstorage`, `fkoutside` and `fkmeasure` in the
linked evidence. No shipped-size, allocation or timing comparison.

### Hypercurve area and first moments (17 December 2026)

Keep the [measurement repairs](rustdoc-audit.md#hypercurve-area-and-first-moments-17-december-2026)
for finite chart admission, work refusal and exact large coefficients.
Eight regressions reproduce on `af7ef5f0d`. Only compare costs where
both revisions complete the same strict query. The previously rejected
degree-23 and degree-72 integrals have no successful parent baseline.

The Linux x86-64 `bezier_region` measurement benchmark ran on CPU 2
with default features. After four warmup processes, six rounds each
ran parent, repaired, repaired, parent. Each process completed 20,000
calls per row. Medians include checking each cached square area.
The cubic checks its final value outside the timer.

| Strict query | Parent ns/call | Repaired ns/call | Change |
| --- | ---: | ---: | ---: |
| Cached square area | 85.024 | 88.685 | +4.31% |
| Cubic area | 731.877 | 764.224 | +4.42% |
| Cubic area and first moments | 31,917.817 | 32,187.207 | +0.84% |

The development benchmark executable changed from 20,789,816 to
20,704,016 bytes. Its text section fell by 46,528 bytes. The four Rust
files grew by 500 lines including documentation and tests. The shared
host timings do not isolate the cost of the checks. Shipped images,
instruction counts and peak memory were unmeasured. See `dzwarm` and
`dzstats` in the linked evidence. At the next coordinated release or
phase close, reconsider repeated work checks while retaining the refusal,
cache and retry witnesses.

### Cancellable rational arithmetic (16 December 2026)

Keep the [protected-owner repair](rustdoc-audit.md#cancellable-rational-arithmetic-and-protected-owners-16-december-2026)
for cancellation correctness. Compare `47d8e8a73` and the repair on
native Linux with optimized all-feature Hypercurve. All nine final
processes passed six one-second cancellations of the same stalled
filleted elliptic stroke. Of 18 warm attempts, 17 retained
24 bytes and one retained 664 bytes. Each peak was 1,322,944 bytes
above the corresponding attempt's baseline.
Earlier runs could retain over one percent. Incremental warm peaks
were often about 1.08 MB before the repair, after the earlier attempts
had already increased the baseline by several hundred kilobytes.

A separate single-threaded client clips two joined lines through a
rectangle with a hole and checks both connected groups, provenance,
contacts, exact endpoints and certified receipts. Each mode ran seven
alternating pairs, with a fresh process per mode and revision. The
table reports parent / repaired median milliseconds per 100 warm
completions. The first series ran alongside other work.

| Mode | Policy | Concurrent load | Second series |
| --- | --- | ---: | ---: |
| Ordinary | Strict | 54.18 / 54.29 | 40.96 / 40.49 |
| Ordinary | Approximate | 46.32 / 48.74 | 36.75 / 36.59 |
| Cancellable | Strict | 46.88 / 51.80 | 37.03 / 41.00 |
| Cancellable | Approximate | 47.06 / 52.72 | 37.16 / 41.02 |

For both policies a separate fresh process per case measured the
cancellable lifetime from before fixture construction through dropping
all inputs. Peak requested heap fell from 62,888 to 55,120 bytes and
remaining heap from 20,896 to 8,328 bytes. The extra peak above the
warmed baseline rose from 31,576 to 35,224 bytes. Per 100 warm calls,
requests rose from 97,700 to 125,100 and requested bytes from
13,694,400 to 15,401,600. Warm dispatch events rose from 3,315 to
3,438 per call because protected slots no longer keep new arithmetic
results. Ordinary counts and heap measurements matched. Development
executables measured 25,241,976 and 25,245,680 bytes. This probe
measures requested heap, excluding allocator overhead. It gives no
shipped size or general memory guarantee. Revisit temporary reuse
without publishing partial work at the next release review.

### HyperDRC production artifacts (16 December 2026)

Keep the [artifact review changes](rustdoc-audit.md#hyperdrc-production-artifacts-16-december-2026).
The Linux development probe compared `4d22e2d62` with the change. Each
sequence ran centroid diagnostics and the package review on 257 placement
and 257 fitted BOM rows. Equivalent whole-turn rotations must agree.
The only finding must identify R1 and R257 at the same point. Inputs
were built before timing. Reports were checked and dropped inside it.

An intermediate version took 275.874 ms against 251.397 ms per five
sequences. The final version shares each populated row's lowercase
descriptions across package checks. Lifecycle text stays confined to
the procurement checks that consume it. Only positive substring matches
need the extra token-boundary check. The table uses the new paired run.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five sequences | 276.769 | 251.627 |
| Allocations / reallocations | 57,597 / 2,158 | 46,004 / 2,158 |
| Requested bytes with growth | 2,493,767 | 2,426,965 |
| Peak live bytes | 887,251 | 887,243 |
| Held / after drop, bytes | 10,788 / 9,648 | 10,788 / 9,648 |
| Maximum process RSS, KiB | 12,444 | 12,444 |
| Probe executable, bytes | 11,521,824 | 11,581,896 |

Each run on a Xeon E5-2680 v2 used a warmup pair followed by seven pairs
of fresh processes in alternating order. One separate sequence per build
measured heap through drop. Peak RSS includes startup. The larger probe
is a development executable. The paired sample does not establish a general speed change.
Neither the release binary nor adversarial exponents are timing claims.

### HyperDRC Gerber metadata (16 December 2026)

Keep the [source-order parser](rustdoc-audit.md#hyperdrc-gerber-metadata-16-december-2026).
A single scan now associates an operation with the definitions and
coordinate format available at its position. It borrows multiline macro
bodies from the decoded input until storing the declaration. Definition
lookups can still be quadratic with many distinct names.

An initial version rescanned raw fields and took 88.479 ms per five
reports against 70.929 ms on the parent. Scanning ASCII delimiters
and taking the first spelling of each axis in one backward pass removed
that slowdown on this fixture. A separate regression covers an empty
first axis, a repeated axis and an invalid UTF-8 byte.

The Linux development probe compared `2b2a3bb1f` with the change.
Each report on the common supported input contained 1,000 moves, 1,000
linear strokes and 1,000 flashes using a single aperture. Checks cover
units, part, absence of issues, lines, raw axes, grid, operation kinds,
aperture codes and the interpolation event count.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five sequences | 71.441 | 47.695 |
| Allocations / reallocations | 9,019 / 27 | 9,018 / 27 |
| Requested bytes with growth | 652,098 | 652,090 |
| Peak live bytes | 627,762 | 627,762 |
| Held / after drop, bytes | 627,754 / 280 | 627,754 / 280 |
| Maximum process RSS, KiB | 12,584 | 12,584 |
| Probe executable, bytes | 9,957,032 | 9,918,248 |

The Xeon E5-2680 v2 ran one warmup pair and seven alternating pairs of
fresh processes. Each sequence parses, checks and drops one report.
The time excludes input generation. Peak RSS includes startup.
Allocation measurements cover one separate sequence through drop.
The paired sample does not establish a general speed change.
The sample excludes geometry loading, malformed streams, large macro
libraries and shipped release images.

### HyperDRC boundary distances (16 December 2026)

Keep the [boundary search changes](rustdoc-audit.md#hyperdrc-boundary-distances-16-december-2026).
The search can now use a later certified witness after an unresolved
comparison. A search that previously stopped at the first undecided
edge may visit the remaining candidates. Missing finite bounds can
require every pair. The new work buys a definite answer when possible.

The Linux development probe compared `c9239f7d6` with the revision.
A 256 by 8 mm board held 32 groups of two square pads and one drill.
Alternate groups separated the pad boundaries by 1 or 1.25 mm.
The 1 mm limit gave 16 missing returns, 16 drill keepout warnings
and 32 connector warnings. Each sequence checked all three reports,
including names, layers, ordered markers and empty polygon lists.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five sequences | 84.038 | 84.234 |
| Allocations / reallocations | 4,893 / 99 | 4,893 / 99 |
| Requested bytes with growth | 375,108 | 375,108 |
| Peak live bytes | 76,882 | 76,882 |
| Held / after drop, bytes | 68,872 / 30,408 | 68,872 / 30,408 |
| Maximum process RSS, KiB | 19,004 | 19,252 |
| Probe executable, bytes | 50,979,392 | 50,988,800 |

The Xeon E5-2680 v2 ran a warmup pair followed by seven alternating
pairs of fresh processes. Timing covers the three checks, report
assertions and drop with the input already built. The heap measurement
covers one separate sequence through drop. RSS includes startup.
Heap counts and sizes matched. Median time increased by 0.196 ms per
five sequences, peak process RSS by 248 KiB and development executable
size by 9,408 bytes. This sample does not establish a general timing
change or a bound on process memory.
The probe excludes release binaries, symbolic ties and denial paths.
The regression suite checks those mathematical and work-limit cases
separately from the ordinary timing sample.

### HyperDRC board neighbors and edges (16 December 2026)

Keep the [board review changes](rustdoc-audit.md#hyperdrc-board-neighbors-and-edges-16-december-2026).
A failed marker no longer erases independent warnings. Proved stitches
and rejected components need no finite drawing. The point checks share
ground selection and the edge checks share a native component filter
with the trace junction check.

The Linux development probe compared `8f2c331c7` with the revised code.
Eight square via features straddled a 32 by 8 mm board at four-millimeter
pitch. Alternating positions had a ground via at the 0.5 mm search
limit. Copies without ground supplied ordinary and high-voltage nets.
Each sequence checked all ten rule outputs, including layers, ordered
locations, polygon counts, holes and areas for 53 findings in total.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five sequences | 585.528 | 549.242 |
| Allocations / reallocations | 69,381 / 763 | 69,118 / 759 |
| Requested bytes with growth | 8,362,446 | 8,338,164 |
| Peak live bytes | 194,932 | 194,174 |
| Held / after drop, bytes | 83,536 / 38,600 | 82,026 / 38,600 |
| Maximum process RSS, KiB | 21,232 | 21,196 |
| Probe executable, bytes | 52,631,432 | 52,339,312 |

The Xeon E5-2680 v2 ran a warmup pair and seven alternating pairs
of fresh processes. Timing includes report checks and drop with boards
already built. A separate heap sample covers one sequence through drop.
RSS includes process startup. The first wording increased live report
storage by 162 bytes. Shorter diagnostics were measured again above.
The paired sample does not establish a general speed change.
This sample excludes release builds, failed predicates, large fields
and the extra results retained on partially blocked boards.

### HyperDRC copper boundary angles (16 December 2026)

Keep the [native angle review](rustdoc-audit.md#hyperdrc-copper-boundary-angles-16-december-2026).
The copper screen can now distinguish an undecided comparison from
a clear ring. It preserves repeated hits and measures tangents before
any projection. The layer and board checks share the unsigned angle
calculation.

The Linux development probe compared `dbd11df55` with the final code.
Each review examined 64 copies of one seven-sided dyadic profile with
a V tip at (4, 2). A 30-degree limit required one grouped warning with
64 ordered locations and no polygons. Both versions produced the same
rule, layer and locations. The message now refers to boundary angles.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five reviews | 631.615 | 356.225 |
| Allocations / reallocations | 112,809 / 529 | 59,030 / 529 |
| Requested bytes with growth | 5,866,927 | 3,356,597 |
| Peak live bytes | 26,200 | 12,336 |
| Held / after drop, bytes | 7,978 / 6,520 | 7,712 / 5,584 |
| Maximum process RSS, KiB | 19,344 | 19,248 |
| Probe executable, bytes | 50,869,256 | 50,597,512 |

After one warmup pair the Xeon E5-2680 v2 ran seven alternating pairs
of fresh processes. Timing includes checking and dropping each report
with the input already constructed. The heap probe measured one separate
review through drop. RSS includes startup. Release binaries, arbitrary
curve degrees, stationary derivatives and refusal paths need separate
measurement.

### HyperDRC native board queries (16 December 2026)

Keep the [six board checks](rustdoc-audit.md#hyperdrc-native-board-queries-16-december-2026).
Native geometry determines eligibility before report projection. Independent
failures stay local and an exhausted review cannot publish a clean result.

Each Linux development probe loaded 96 tracks arranged in 32 triples.
One sequence held three complete reports with 32 warnings each, checked
rule identifiers, markers and polygon expectations, then dropped them.
The geometry probe compared spacing, ground coverage and junctions at
`156c10e9d` with the final code. The contact probe compared via, edge
and drill checks after the geometry changes with the final code. It
used a track outline, one via per triple and 32 board drills.

| Measurement | Geometry before | Geometry after | Contacts before | Contacts after |
| --- | ---: | ---: | ---: | ---: |
| Median ms per five sequences | 395.813 | 228.144 | 124.819 | 127.983 |
| Allocations / reallocations | 24,982 / 689 | 12,987 / 744 | 12,815 / 252 | 12,815 / 252 |
| Requested bytes with growth | 3,497,520 | 1,738,116 | 690,401 | 690,401 |
| Peak live bytes | 123,850 | 109,142 | 104,360 | 104,360 |
| Held / after drop, bytes | 105,208 / 23,224 | 88,720 / 7,248 | 85,240 / 27,032 | 85,240 / 27,032 |
| Maximum process RSS, KiB | 21,212 | 20,812 | 20,304 | 20,644 |
| Probe executable, bytes | 53,642,120 | 53,780,736 | 52,969,472 | 53,011,920 |

Timing on a Xeon E5-2680 v2 used seven alternating process pairs
after a warmup pair. Heap gauges used one separate sequence with the
board retained. RSS includes startup. The contact median increased by
2.5% with identical allocation gauges. Retain the extra failure handling
for the reproduced marker loss and shared denial. Revisit that cost and
both larger development probes on dense boards and in release builds.
These probes exclude parsing and cases with corrected results.

### HyperDRC land contacts and KiCad inputs (16 December 2026)

Keep the [land review changes](rustdoc-audit.md#hyperdrc-land-contacts-and-kicad-inputs-16-december-2026).
Native bounds keep markers out of contact selection. The area test
precedes projection and independent pairs survive a local refusal.
Dense layouts can still require every eligible pair.

The Linux development probe compared `b6440a87a` to the final code
on a Xeon E5-2680 v2. It loaded 96 KiCad tracks and used the first
track in each triple as the coincident pad, via and segment geometry.
Each sequence held 32 via-in-pad and 64 teardrop warnings, checked
their identifiers, layers, locations, component counts, areas and
absence of holes, then dropped both reports.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five sequences | 115.477 | 114.795 |
| Allocations / reallocations | 4,986 / 641 | 5,111 / 641 |
| Requested bytes with growth | 354,408 | 379,816 |
| Peak live bytes | 102,078 | 101,688 |
| Held / after drop, bytes | 82,608 / 1,936 | 82,608 / 1,936 |
| Maximum process RSS, KiB | 20,084 | 19,708 |
| Probe executable, bytes | 53,491,320 | 53,433,240 |

Seven alternating pairs of fresh processes after a warmup pair gave
medians within 1% of each other. A separate sequence measured heap use
from its starting balance through report drop with the board retained.
Peak live memory fell by 390 bytes while requested bytes rose by
25,408. Revisit temporary allocation on dense fields and disconnected
overlaps. RSS can include launcher costs. These probes exclude parsing
time, release binaries and cases that used to lose independent reports.

### HyperDRC board clearance (16 December 2026)

Keep the [clearance corrections](rustdoc-audit.md#hyperdrc-board-clearance-16-december-2026).
They preserve filtered contact and independent findings. The native
index selects named spacing sources before searching, keeping all
neighbors available. Dense or unknown boxes can require quadratic work.

The Linux development probe compared `81948466a` with the final patch on
a Xeon E5-2680 v2. Each sequence checks all markers and layers on 32
same-layer and 32 registration findings from 96 tracks, plus one panel
hit using the first track as artwork on a copy with 95 tracks. All three
result sets remain live together until verified.

| Measurement | Before | After |
| --- | ---: | ---: |
| Median ms per five sequences | 311.162 | 296.001 |
| Allocations / reallocations | 17,772 / 278 | 17,122 / 485 |
| Requested bytes with growth | 2,864,968 | 2,897,559 |
| Peak live bytes | 63,961 | 66,997 |
| Held / after drop, bytes | 32,699 / 0 | 32,699 / 0 |
| Maximum process RSS, KiB | 20,084 | 20,184 |
| Probe executable, bytes | 53,669,912 | 53,662,024 |

Seven alternating pairs of fresh processes after a warmup pair gave
a 4.9% lower median. A separate sequence measured heap use from its
starting balance through result drop. Peak live bytes increased by
3,036 and requested bytes rose by 32,591. Revisit candidate vector
growth on dense layouts and large polygons. RSS can include launcher
costs. This comparison excludes parsing time, blocked reviews, release
binaries and inputs for which the previous checks missed findings.

### HyperDRC board pairs and net layers (16 December 2026)

Keep the [board corrections](rustdoc-audit.md#hyperdrc-board-pairs-and-net-layers-16-december-2026).
The checks borrow grouped features and request markers only for warnings.
Spacing uses native enclosures before the closed-gap test. The exact
nearest fallback still has quadratic worst-case pair count.

Linux development probes used a Xeon E5-2680 v2. Both relabeled two
loaded KiCad segment shapes. The pair probe compared `2dc285cb6` to
the final patch on 32 groups. Three checks produced one missing mate,
one via imbalance and 31 loose gaps. The net probe compared the
intermediate pair patch to the final patch on 64 two-layer nets.
Four checks produced 160 warnings. Each sequence held the complete
results through verification and then dropped them.

| Measurement | Pairs before | Pairs after | Nets before | Nets after |
| --- | ---: | ---: | ---: | ---: |
| Median ms per 20 sequences | 280.355 | 245.476 | 208.480 | 215.753 |
| Allocations / reallocations | 2,889 / 48 | 2,107 / 48 | 3,628 / 188 | 3,244 / 192 |
| Requested bytes with growth | 279,860 | 159,376 | 259,040 | 215,024 |
| Peak live bytes | 30,080 | 26,328 | 115,656 | 110,308 |
| Held / after drop, bytes | 21,655 / 1,040 | 21,643 / 1,040 | 113,312 / 0 | 108,192 / 0 |
| Maximum process RSS, KiB | 19,668 | 19,536 | 19,100 | 18,940 |
| Probe executable, bytes | 53,124,160 | 53,119,352 | 52,698,200 | 52,653,528 |

After a warmup pair, seven alternating pairs of fresh processes gave
a 12.4% lower median for pair checks and a 3.5% higher median for net
inventories. Heap figures use one separate sequence relative to its
starting balance. RSS can include launcher costs. Revisit grouping
and validation on boards with larger power nets. These probes exclude
file parsing time, mixed-net clearance and release binaries.

### HyperDRC stackup and via checks (16 December 2026)

Keep the [readiness corrections](rustdoc-audit.md#hyperdrc-stackup-and-via-checks-16-december-2026).
Required capability comparisons now pass through the fallible scalar
gateway. Class selection retains definite matches and tracks incomplete
groups so other checks can still report findings. The extra membership
state depends on the number of affected class and net combinations.

A Linux development probe compared `cf8890bcb` with the retained patch on
a Xeon E5-2680 v2. Each call checked four copper and three dielectric
layers against `prototype-fab` without board input. Both versions returned
the same six ordered warnings. The timed loop checked and dropped them.

| Measurement | Parent | Retained |
| --- | ---: | ---: |
| Median ms per 100 reports | 39.477 | 43.192 |
| New allocations / reallocations per report | 240 / 7 | 240 / 14 |
| Requested bytes including growth | 12,112 | 12,090 |
| Peak / held / after drop, bytes above baseline | 6,366 / 4,542 / 1,440 | 6,366 / 4,542 / 1,440 |
| Maximum process RSS, KiB | 12,584 | 12,584 |
| Development probe executable, bytes | 10,837,792 | 10,887,800 |

The median rose 9.4% over seven alternating pairs after one warmup
pair. The heap sample used a separate single call. RSS may include
launcher costs. This probe excludes board grouping, via geometry and
release binaries. Revisit diagnostic formatting and repeated limit checks
when profiling larger stacks. Preserve the denial and retry cases.

### HyperDRC net rules and impedance (16 December 2026)

Keep iterative net-class expansion and the
[impedance corrections](rustdoc-audit.md#hyperdrc-net-rules-and-impedance-16-december-2026).
The traversal labels cyclic groups before importing defaults, replacing
recursive cloning and stack scans with explicit heap storage. Classes
without parent links need no graph. This also bounds call stack depth
on user-provided inheritance chains.

The development probe compared `f571aeb18` with the retained changes.
Each call resolved a 128-class chain in reverse dependency order plus
a competing parent and a child. It required one `max_layer_count` conflict
and dropped the materialized report. No board was supplied. Measurements
cover inheritance and report construction, excluding impedance arithmetic.

| Measurement | Parent | Retained |
| --- | ---: | ---: |
| Median ms per 100 reports | 117.047 | 72.137 |
| Allocations per cold call | 1,966 | 811 |
| Reallocations | 6 | 11 |
| Requested bytes | 233,708 | 129,045 |
| Peak requested bytes | 225,918 | 128,480 |
| Development probe bytes | 51,215,440 | 51,147,728 |

Both returned 1,221 live bytes and left zero after drop. Seven fresh
process pairs alternated order after one warmup pair on x86-64 Linux,
Xeon E5-2680 v2, debug information off. Maximum RSS was 12,444 KiB
in both groups and may include launcher cost. Other builds were running
on the host. Recheck dense graphs, cyclic groups and board workloads
before extrapolating beyond this chain.

### HyperDRC sidecar tables (16 December 2026)

Keep the source lines and column disambiguation described in the
[audit](rustdoc-audit.md#hyperdrc-sidecar-tables-16-december-2026).
A development probe compared `ced9f5c2e`, the corrected parser
with growable rows, and the retained parser with fixed-length rows
and header keys. Each call parsed a 257-row table through both
diagnostics and readiness and required no parser issues and exactly
one placement warning for R1 and R257. The two placements use integer
and ratio spellings. Timing includes constructing and dropping the
results. The separate CLI witness exercises the additional cases.

| Measurement | Parent | Growable | Retained |
| --- | ---: | ---: | ---: |
| Median ms for ten calls | 173.366 | 172.557 | 171.985 |
| Allocations per cold call | 20,977 | 20,732 | 20,699 |
| Reallocations | 604 | 536 | 1,062 |
| Requested bytes | 1,278,801 | 1,265,689 | 1,256,919 |
| Peak requested bytes | 534,807 | 538,935 | 528,639 |
| Development probe bytes | 11,511,840 | 11,523,592 | 11,538,024 |

All three held 10,620 bytes at return and 9,480 after drop.
Fixed-length storage costs additional reallocations but recovered
the peak increase from keeping source lines on this input. The
retained build also avoids a second lowercase string during header
normalization. Measurements cover each complete build. They do not
isolate the effect of individual changes.

Seven fresh process sets alternated order after one warmup set on
x86-64 Linux, Xeon E5-2680 v2, debug information off. Maximum RSS
was 12,768 KiB in each group and may reflect the launcher. The
small timing spread does not establish a speed change. Recheck
wide and ragged inputs before generalizing the allocation result.

### Hypercurve retained boundary bounds (16 December 2026)

Retain the denominator proof on the selected range and the checks for
refused work. If merging boxes consumes a terminal comparison, form
the exact extremum with the absolute difference. This can retain
larger expressions on repeated near-coincidences. The [audit](rustdoc-audit.md#hypercurve-retained-boundary-bounds-16-december-2026)
separates that case from the ordinary workload.

Compared `af0ddc6bc` with the corrected build. Each iteration checks
empty bounds and the exact corners (0, −2) and (4, 2) of a two-arc
quadratic lens, verifies the certainty receipt and drops the result.
Region construction is outside the measurement. Both policies share
the region, strict first. These inputs exercise neither a projective
pole nor a terminal comparison.

On x86-64 Linux (Xeon E5-2680 v2), seven fresh process pairs
alternated order after a warmup pair. Development builds had debug
information disabled. Median milliseconds per 250 iterations changed
from 18.293 to 18.304 under `STRICT` and from 18.084 to 17.984 under
`APPROXIMATE_512`. These small differences do not establish a speed
change. The probe executable grew from 46,012,800 to 46,023,320 bytes.
Maximum process RSS rose from 17,616 to 17,704 KiB and can include
the launcher footprint.

The one-iteration allocation probe gave identical counts and requested
bytes on both revisions. Strict used 30 allocations and two reallocations,
2,896 bytes in total, 1,264 at peak, 696 at return and 472 after drop.
The second policy used 17 allocations and two reallocations, 1,672 bytes
in total, 792 at peak, 224 at return and zero after drop. These local
measurements leave expression growth on repeated terminal comparisons
and mixed-weight denominator proof costs unmeasured.

### Hypercurve polynomial arc length (16 December 2026)

Keep the reachability proof, checked leaf count and cooperative work
checks. The [audit](rustdoc-audit.md#hypercurve-polynomial-arc-length-16-december-2026)
records the independent length tests. The common case on `99d321646`
and the fix uses a retraced quadratic and a constant-speed cubic.
Each iteration checks the quadratic's total at depth two, the cubic's
quarter prefix at depth one and both inverse spans at length 3/4 with
one level of metric refinement. Both spans must equal the singleton
1/4 with the correct right witness. Timings include certification and
dropping all four outputs. Input curves and target values are reused.

Seven fresh process pairs alternated build order on a Xeon E5-2680 v2
under x86-64 Linux after one warmup pair. Development profile medians
for 250 certified iterations rose from 155.169 to 158.634 ms under
`STRICT` and from 152.634 to 156.184 ms under `APPROXIMATE_512`.
Peak RSS of 12,844 KiB for both builds may include a launcher floor.

The development probe grew from 7,344,784 to 7,389,024 bytes. With
the counting allocator and a single iteration, strict allocations fell
from 541 to 538 and requested bytes from 29,696 to 29,616. Peak live
bytes stayed at 14,816 and 14,488 remained after drop. The subsequent
`APPROXIMATE_512` run went from 243 to 240 allocations and 13,608 to
13,528 requested bytes. Peak stayed at 2,688 with 2,304 remaining.
All four runs had 11 reallocations. Inputs are outside these intervals
and the second policy inherits process state.

In a separate stress run, a helper requested cancellation after at
least 4,096 process allocations. Five pairs per policy alternated
depths 16 and 63. All 20 attempts stopped with cancellation and then
certified the same target at depth one with fresh tokens. On the
8 MiB private stack, extent above empty calibration was 53,248 and
118,784 bytes respectively at 4 KiB resolution. The largest incremental
heap peaks were 26,080 and 63,168 bytes. The first pair left 11,672
and 18,088 additional bytes after drop. The last 13 attempts left
zero incremental bytes. Figures include helper and cache effects.

These samples give no general stack, heap or time guarantee. Revisit
costs for longer searches and symbolic inputs, including expression
growth and release artifact size. Depth 63 here exercised cancellation
before completion.

### Hypercurve structural facts and interpolation (16 December 2026)

Retain the direction proofs and denied-work checks described in the
[audit](rustdoc-audit.md#hypercurve-structural-facts-and-interpolation-16-december-2026).
Compare `1ec5be846` with the corrected build on the common certified
case. Each iteration checks a vertical line, constructs a quadratic
through a midpoint at a supplied parameter and a Hermite cubic, then
checks controls, tangent evidence, masks, polynomial and conic point
queries and both polynomial boxes. Line and conic inputs are reused.
Timing includes the certainty check and output drop.

Seven fresh process pairs alternated build order after one warmup
pair on a Xeon E5-2680 v2 running x86-64 Linux. Median milliseconds for
250 iterations in the unoptimized development profile rose from 64.151
to 65.061 under `STRICT` and 62.139 to 63.685 under `APPROXIMATE_512`.
The probe grew from 7,461,040 to 7,491,208 bytes. The 12,468 KiB RSS
peak in both builds may reflect the launcher.

A separate one-iteration allocation probe matched across revisions.
Both policies ran in one process, strict first. The strict run made
92 allocations requesting 6,544 bytes with 3,944 peak, 2,728 live at
return and 1,944 remaining after drop. The second run made 59 allocations
requesting 4,600 bytes with 2,000 peak, 784 live and zero remaining.
Neither reallocated. Cache state differs between policies. Recheck
release timings and shipped sizes before drawing broader conclusions,
especially for repeated cheap queries where polling may dominate.

### Hypercurve translation obstacles and Hyperpack replay (16 December 2026)

Keep the [vertex sources and work checks](rustdoc-audit.md#hypercurve-translation-obstacles-and-hyperpack-replay-16-december-2026).
Each surviving obstacle vertex retains two original indices. The vector
requests room for at most the sum of the normalized vertex counts. The
merge streams outgoing edges and materializes each point by subtraction.
Hyperpack moves the result into its pair cache.

Two right triangles with legs (4, 3) and (2, 1) produced the expected
six ordered vertices, area 17 and certified interior and contact
classifications under both policies. The Linux x86-64 development
executable grew from 8,544,384 to 8,559,976 bytes with debug info off.
Across seven alternating fresh-process pairs after a warm-up pair,
median elapsed time for 250 constructions, checks and drops on reused
inputs went from 78.95 to 79.19 ms under STRICT and 79.26 to 79.35 ms
under APPROXIMATE_512. Both versions reported 12,864 KiB peak RSS
including process startup. That common floor obscures small differences.

The obstacle itself grew from 80 to 96 bytes before the index allocation.
In a separate Hyperpack development example, built from isolated revisions,
the cache and replay result together retained less requested heap on the
tested touching unit squares. The totals include all pairs and the report.
The same inputs were used for three calls per size. Both warm calls agreed.

| Squares | Pairs | Warm allocations | Resizes | Requested bytes | Peak live bytes | Retained bytes |
| --- | --- | --- | --- | --- | --- | --- |
| 2 | 1 | 128 → 119 | 2 → 0 | 12,598 → 11,734 | 6,240 → 6,184 | 4,824 → 4,768 |
| 8 | 28 | 2,898 → 2,646 | 56 → 0 | 233,720 → 205,480 | 46,744 → 41,128 | 45,328 → 39,712 |

Warm drops left zero incremental bytes. First-call peaks for the two
sizes went from 7,816 to 7,616 and 48,008 to 42,392 bytes. These include
cache initialization. Private stack depth was 28,672 bytes in both builds
above empty calibration on an 8 MiB mapping at 4 KiB resolution. The
probe excludes input creation and the caller stack. Its binary grew
from 8,845,424 to 8,860,648 bytes. The figures establish no release
memory bound. Recheck larger polygons and nonparallel edges where
source index storage grows with the number of surviving vertices.

### HyperDRC Excellon import and comparisons (16 December 2026)

Keep the [drill import and comparison fixes](rustdoc-audit.md#hyperdrc-excellon-import-and-comparisons-16-december-2026).
Sorting borrowed hits under STRICT and assigning equal holes a shared
rank costs more on this workload. It preserves multiplicity and separates
nearby holes even when a rounded key would collide. The importer also
recovers five previously mis-scaled KiCad cases.

On Linux x86-64 the development CLI with debug info disabled went from
116,186,600 to 116,177,576 bytes. Two metric files with the same 1,000
hits in opposite order produced the same duplicate warning ID and
coverage. Seven alternating fresh-process pairs after one warm-up per
binary took a median 88.89 and 98.93 ms including startup, parsing,
readiness and JSON output. Median peak RSS rose from 29,148 to 29,756 KiB
and the largest observations were 29,660 and 30,108 KiB. These figures
apply only to this development workload. Recheck larger packages and
symbolic comparison failures before optimizing the sort or retry.

### HyperDRC KiCad rule precedence (16 December 2026)

Keep the [project rule priority and ownership checks](rustdoc-audit.md#hyperdrc-kicad-rule-precedence-16-december-2026).
The scanner borrows literal names and stores deletion spans. Standalone
output combined with merging now pays for file identity checks. The
development CLI grew from 116,169,168 to 116,196,040 bytes on Linux
x86-64 with debug info disabled. The new direct dependency was already
in the workspace lock.

Seven alternating fresh-process pairs after one warm-up each merged 1,000
unrelated project hole-size rules with the six defaults. Both versions
retained the custom text and emitted 57,565 bytes. The generated bytes
agreed after removing the custom segment. Median elapsed time went from
14.98 to 14.81 ms and median peak RSS from 35,208 to 35,568 KiB. The
largest observed peaks were 36,212 and 36,008 KiB. This short CLI probe
includes startup, board loading, drill-spacing and I/O. It establishes
neither a speedup nor a release memory bound. Recheck with larger decks
and simultaneous standalone output before optimizing the merge.

### HyperDRC review drawings and companions (16 December 2026)

Keep [checked review rendering](rustdoc-audit.md#hyperdrc-review-drawings-and-companions-16-december-2026).
Seven formats share a finite geometry check and five drawing formats
share active bounds. Marker merge tokenizes the board and retains the
layer table, adding temporary storage relative to substring search.
Reconsider retaining source spans from initial board import at phase close.

On one KiCad board with two small pads, the CLI emitted one active
finding with two polygon rings and two locations. The revised DXF
used 937 bytes, PDF 1,041, Gerber 627, keepout 635, Excellon 322,
standalone markers 1,568, merged board 1,483, GenCAD 579 and XML
1,286. The original 667-byte DXF failed to load. The development CLI
used 116,169,168 bytes on x86-64 Linux. These are artifact sizes only.
No matched timing, peak memory or release size claim.

### HyperDRC report evidence (16 December 2026)

Keep [occurrence and coverage preservation](rustdoc-audit.md#hyperdrc-report-evidence-16-december-2026).
Reports store additional evidence and SQLite indexes a nonunique display
key. The Arrow and Parquet writers hold the complete batch in memory.
Revisit batching at phase close for reports near the signed UTF-8 offset
limit. A file format change would require reader compatibility checks.

For one KiCad input with two repeated cutout checks and four active
occurrences, the x86-64 Linux CLI wrote 9,746 bytes of Arrow IPC, 9,280
bytes of Parquet and a 40,960-byte SQLite database after migration.
The development executable used by the integration tests was 116,078,328
bytes. These are absolute output sizes. Earlier SQLite output omitted two
occurrences. No matched timing, peak memory or shipped size claim.

### HyperBREP clipped sweep replay (16 December 2026)

Keep the [strict retry](rustdoc-audit.md#hyperbrep-clipped-sweep-replay-16-december-2026).
A replayed wall query previously returned an unresolved predicate.
The retry temporarily rebuilds path and contour data. Review reuse of
these reductions for repeated point queries at phase close.

Three x86-64 Linux processes pinned to CPU 8 read the original archive.
Each checked one left-wall query followed by five more, then one material
query followed by five more. Median warm times per query were 29.11 ms
on the wall and 4.08 ms in material. The five wall queries requested
65,094,690–65,112,330 bytes over 882,379–882,694 allocation and
reallocation calls. The material batch requested 8,007,040 bytes in
135,125 calls. The development executable was 30,981,440 bytes.
No peak-memory or shipped-size measurement. The 66 kernel workloads
matched prior checksums. Concurrent jobs and different classification
outcomes preclude a speed comparison.

### HyperBREP face witnesses (16 December 2026)

Keep the [face selection repair](rustdoc-audit.md#hyperbrep-face-witnesses-16-december-2026).
Clipping follows a failed finite search. It can require a fresh UV region
and storage for all retained intervals. Revisit region reuse at phase
close. The parent failed before it could stitch the thin annulus.

Three x86-64 Linux processes pinned to CPU 8 ran the public test once
and then three times each. The median warm time was 216.24 ms per test
including both seams, construction, checks, replay and cutter selection.
Each three-run batch requested 224,570,255 bytes in 3,006,655 allocations
and reallocations. The development client was 32,930,088 bytes. Peak
memory and shipped size remain unmeasured.

All 66 kernel benchmark receipts matched the original implementation.
The existing planar selection case took 13.20 → 12.75 ms per iteration
over 250 iterations. Concurrent builds and one batch per revision
preclude a speed claim. This case need not enter the new fallback.

### HyperBREP face charts (16 December 2026)

Keep the [sphere partition fix](rustdoc-audit.md#hyperbrep-face-charts-16-december-2026).
A full turn now requires matching certified latitude maps on the edited
face. Keep the opposite incidences on the original graph. Revisit costs
for many-sector partitions at phase close.

| Test body, both operand orders | Median ms per warm run | Requests per three runs | Requested bytes per three runs |
| --- | ---: | ---: | ---: |
| Plane chart availability and materialization | 66.62 | 1,038,992 | 56,852,806 |
| Mirrored partition, native validation and queries | 24.72 | 276,666 | 20,888,103 |

Three x86-64 Linux processes pinned to CPU 8 ran each workflow once
then three times. The 32,821,368-byte development client counts allocation
and reallocation requests, including test checks. Peak memory and shipped
size remain unmeasured. The parent could neither compile the availability
call nor validate the mirrored archive.

All 66 kernel benchmark checksums matched `aa2db30c2`. The existing
sphere conic trim graph took 33.10 → 33.15 ms per iteration and the
planar partition took 6.27 → 6.18 ms over 250 iterations each. Neither
case exercises mirrored replay. Concurrent builds and one timed batch
per revision preclude a speed claim.

### HyperBREP Boolean products (16 December 2026)

Keep [disk product recognition and mixed trim evidence](rustdoc-audit.md#hyperbrep-boolean-products-16-december-2026).
The parallel cylinder fallback can avoid graph construction after a
failed local slab reduction. It still builds both local models. Revisit
that cost at phase close before considering any dispatch change.

| Test body | Median ms per warm run | Requests per three runs | Requested bytes per three runs |
| --- | ---: | ---: | ---: |
| Containment and continuation | 57.13 | 360,228 | 55,091,484 |
| Separation and removal | 55.96 | 384,370 | 55,367,891 |
| Contact and union refusal | 15.08 | 98,691 | 14,302,137 |
| Protrusion refusal | 7.51 | 50,580 | 6,601,899 |

Three x86-64 Linux processes pinned to CPU 8 each ran the four tests
in order, once then three times each. Times include construction,
assertions, any replay and subsequent operations. The 34,460,464-byte
development client counts allocations and reallocations. Requested
bytes measure cumulative demand. Peak memory and shipped size remain
unmeasured. The parent failed these tests.

All four existing prism benchmark receipts matched `9a9e99a55`. One
timed repetition after warmup took 137 → 155 ms for same height,
5,102 → 5,154 ms for covering cylinders, 765 → 764 ms for bores and
47 → 48 ms for the annulus. Per case, allocation counts changed by
−4 to +1 and requested bytes by −296 to +584. Concurrent builds and
single observations preclude conclusions about timing regressions.

### HyperBREP construction (16 December 2026)

Keep the [construction changes](rustdoc-audit.md#hyperbrep-construction-16-december-2026).
They admit complete circles and prove positive sections through thin
lofts and sweeps. Revisit basis conversion and Sturm costs on larger
frames at phase close. The existing work counters omit those costs.

| Completed workflow | First call µs before → after | Warm µs before → after | Requests per six warm calls | Requested bytes per six warm calls |
| --- | ---: | ---: | ---: | ---: |
| Circular path extrusion | 1,867 → 1,903 | 1,056 → 1,059 | 9,318 | 2,068,572 |
| Quarter-turn loft | 2,913 → 2,984 | 2,122 → 2,137 | 21,294 | 6,386,772 |
| Sheared sweep | 3,709 → 3,714 | 2,864 → 2,867 | 26,970 | 7,762,596 |

The x86-64 Linux client built each solid, saved and revalidated it,
compared the native bytes and checked both volumes. Medians use fifteen
alternating process pairs on CPU 8 after builds. Time ranges overlapped.
An earlier series during builds showed a larger first-call difference
for path extrusion (2,058 → 2,257 µs). Allocation requests and cumulative
bytes matched in both series. The three archives matched byte for byte
against `d882b4ead` in separate checks. The development client grew from
31,545,728 to 31,567,712 file bytes. GNU `size` showed 16,492 more text
bytes, 112 more data bytes and 192 fewer BSS bytes. These measurements
exclude shipped artifacts and peak memory.

The parent rejected the following inputs. Times and allocations describe
only successful construction, replay and volume checks after the change.

| Newly admitted fixture | Warm median µs | Requests per six warm calls | Requested bytes per six warm calls |
| --- | ---: | ---: | ---: |
| Single-arc contour extrusion | 847 | 7,889 | 1,682,164 |
| Single-arc meridian | 3,744 | 60,666 | 6,200,292 |
| Three-section loft | 3,539 | 36,096 | 10,428,324 |
| Sweep with quadratic area | 2,574 | 25,614 | 6,870,036 |
| Sweep with quartic area | 2,985 | 28,968 | 7,813,428 |

### HyperBREP periodic shell validation (16 December 2026)

Keep the [shell checks](rustdoc-audit.md#hyperbrep-periodic-shell-validation-16-december-2026).
A spherical cap requires the entire trim. Revisit reuse of its validated
direction at phase close. The lens costs six additional allocation requests
and 240 cumulative bytes per call. Its warm median increased by 0.9%.

| Completed workflow | First call µs before → after | Warm µs before → after | Requests per six warm calls | Requested bytes per six warm calls |
| --- | ---: | ---: | ---: | ---: |
| Cylinder with spherical cavity | 5,415 → 5,378 | 3,878 → 3,868 | 54,301 | 9,144,098 |
| Four-column ring torus | 3,583 → 3,535 | 2,782 → 2,779 | 54,264 | 5,697,300 |
| Lens of two unit spheres | 2,587 → 2,582 | 1,788 → 1,804 | 33,024 → 33,060 | 3,788,334 → 3,789,774 |

The same x86-64 Linux release client ran fifteen alternating process pairs
per fixture against `03c7dc2cb` and the change on CPU 8. Medians include
construction, result materialization, native round trip and volume check.
The three archives matched byte for byte in separate runs. Times overlap
across builds. The development client fell from 33,683,040 to 33,673,128
file bytes. GNU `size` reported 2,220 fewer text bytes, 728 fewer data
bytes and 2,952 more BSS bytes. Peak memory and shipped size are unmeasured.

Four workflows previously failed. Warm medians for successful completion
were 6,099 µs for the shifted cylinder cavity, 5,993 µs for the opposed
frame cavity, 758 µs for the one-face ring and 1,885 µs for the two-column
ring with both periods shifted. Revisit grid storage as partition counts
grow. A split at both seams can quadruple the rectangle count.

### HyperBREP revolution and sphere sections (16 December 2026)

Keep the [additional section results](rustdoc-audit.md#hyperbrep-revolution-and-sphere-sections-16-december-2026).
Compare with `650c9aff6` on x86-64 Linux, release mode, CPU 8. The first
three rows return the same kinds of complete results. The last four
replace errors. Timings there measure the cost of new capabilities.
Reconsider the cost of the single latitude case at phase close. Its warm
median rose by 3.6% in this run and 3.7% in an earlier eleven-pair run.

| Section | Cold µs before → after | Warm µs before → after | Calls per warm batch | Batch requests before → after | Batch bytes before → after |
| --- | ---: | ---: | ---: | ---: | ---: |
| One latitude | 62.88 → 66.18 | 11.58 → 12.00 | 500 | 9,515 → 9,515 | 3,132,960 → 3,132,960 |
| One axis contact | 39.83 → 40.14 | 5.98 → 5.98 | 500 | 5,500 → 5,500 | 1,828,000 → 1,828,000 |
| Aligned sphere and torus | 499.51 → 474.67 | 193.69 → 195.20 | 150 | 167,422 → 167,422 | 11,629,208 → 11,629,208 |
| Axis point and two latitudes | 157.60 → 153.00 | 33.66 → 34.94 | 100 | 4,715 → 4,915 | 2,280,160 → 2,301,760 |
| Coplanar annulus | 12.09 → 12.38 | 1.60 → 1.63 | 500 | 500 → 500 | 464,000 → 464,000 |
| Selected axis contact | 512.38 → 703.41 | 104.58 → 185.56 | 60 | 25,501 → 57,361 | 2,051,876 → 3,138,116 |
| Tilted sphere poles | 8.72 → 177.33 | 1.00 → 33.29 | 150 | 0 → 13,200 | 0 → 1,507,200 |

Times are median microseconds per intersection across fifteen alternating
process pairs. Cold measures the first intersection after fixture setup.
Warm batches follow one untimed call per case. Requests count reallocations
at replacement sizes. The development client grew by 2,520 file bytes
and 2,236 text bytes. The probes do not establish a time bound, peak
memory use or shipped size.

### HyperBREP bilinear plane sections (16 December 2026)

Keep the [section corrections](rustdoc-audit.md#hyperbrep-bilinear-plane-sections-16-december-2026).
The mixed cases pay for one more spatial component and an exact
membership test. Checking containment also avoided a failed fallback.
Reconsider sharing boundary roots with planar trimming at phase close.
The trim alone omits isolated contacts.

Measured against `38bd50995` in release mode on x86-64 Linux, CPU 8,
with other work on the host. Rows give totals for one query per fixture,
averaged over five calls after warmup. Request counts include reallocations
at their replacement sizes. Times are medians over alternating process
pairs. The first nine bilinear pairs had wide timing ranges. The table
uses a second run of fifteen pairs for that grid and nine pairs for
the translated graphs. Both runs are archived.

| Section group | Cases | Requests before → after | Cumulative bytes before → after | Median µs before → after |
| --- | ---: | ---: | ---: | ---: |
| Opposite corners | 16 | 80 → 80 | 16,256 → 11,648 | 54.3 → 53.8 |
| Other one-sided hulls | 104 | 2,952.4 → 2,952.4 | 942,774.4 → 942,774.4 | 1,303.3 → 1,276.6 |
| Other mixed signs | 168 | 11,558.4 → 11,558.4 | 2,183,518.4 → 2,183,518.4 | 6,255.8 → 6,281.7 |
| Corner and graph, previously incomplete | 32 | 3,121.8 → 3,362.4 | 409,972.8 → 448,990.4 | 1,745.8 → 1,947.4 |
| Containment, one former failure | 4 | 61 → 51 | 17,048 → 13,984 | 42.2 → 20.6 |
| Translated graph entering once | 4 | 6,138.4 → 6,138.4 | 734,502.4 → 734,502.4 | 2,429.3 → 2,423.0 |
| Translated graph crossing both limits | 4 | 5,603.8 → 5,603.8 | 745,644.8 → 745,644.8 | 2,246.1 → 2,253.0 |
| Interior control on a limit | 4 | 6,122.2 → 6,122.2 | 731,955.2 → 731,955.2 | 2,386.8 → 2,394.0 |

The last row initially required 6,222 requests and 759,680 bytes.
Counting sign transitions after an outward shift avoids that extra
solve. Twelve quadratic cases that previously lost the origin required
29,830 → 32,338.6 requests and 2,923,112 → 3,143,374.4 bytes. Changed
outcomes cannot establish a speedup. On unchanged groups the largest
observed median increase was 0.41%. The bilinear development client grew
by 23,872 file bytes and 21,840 text bytes. These samples measure neither
peak memory nor shipped size and give no general time bound.

### HyperBREP native archive admission (15 December 2026)

Keep the [archive corrections](rustdoc-audit.md#hyperbrep-archive-records-and-topology-indices-15-december-2026).
Counting the curve embedded in a sweep origin enforces the record quota.
Checked topology conversions retain the original invalid index. Reserving
the decoded list length once removed three extra allocation requests
(80 bytes) per split cuboid in the first fallible collection implementation.

Against `4159b7e50` on x86-64 Linux, each of ten alternating release
process pairs ran on CPU 39 with other work on the host. Each row gives
median milliseconds per 100 certified decode, validation, re-encoding
and geometry checks after one warmup. Both revisions requested the same
cumulative allocation totals, including replacement sizes on reallocation.

| Fixture | Outer policy | Median ms before → after | Calls | Bytes requested |
| --- | --- | ---: | ---: | ---: |
| Split cuboid | `STRICT` | 142.479 → 142.567 | 259,700 | 52,547,200 |
| Split cuboid | `APPROXIMATE_512` | 142.800 → 142.796 | 259,700 | 52,547,200 |
| Translation and rotation | `STRICT` | 18.552 → 18.943 | 47,300 | 5,814,500 |
| Translation and rotation | `APPROXIMATE_512` | 18.445 → 18.855 | 47,300 | 5,814,500 |

The two sweeps took 2.1–2.2% longer in these samples. Recheck this
workload at phase close, preserving the quota and failure ordering.
The development probe shrank by 12,592 file bytes and 8,956 text bytes.
The corresponding reductions for `selected_archive`, `selected_solids`
and `archive_limits` were 17,536/13,176, 15,088/11,736 and 12,800/10,488
bytes. These measurements establish neither peak memory nor shipped size
or a general timing bound.

### HyperBREP spatial contact derivatives (15 December 2026)

Keep the [contact corrections](rustdoc-audit.md#spatial-contact-derivatives-15-december-2026).
Reusing the torus section comparison restores a lost square. A planar
transform now preserves resource failures. Only an unsupported graph
derivative can request the additional implicit tangent proof on the
changed polynomial paths. Reconsider the extra rational image if the
differential API gains a direct residual derivative in a regular chart.

The x86-64 Linux release probe crossed a selected planar trim in both
orders, checked equatorial torus roots before and after native replay,
and intersected generated tensor branches with transverse and tangent
planes. Four alternating process pairs per policy produced 60 warm
samples per revision and policy. Both revisions and policies certified
the same expectations, the same 2,464 JSON bytes for the archived arc
and identical counts on 194 dispatch paths (1,293,752 calls). Warm
allocation and reallocation calls peaked at 1,411,320, requested live
bytes at 1,067,042 and post-drop bytes at 406,810 with a reference
retained in both builds.

| Outer policy | Median warm ms before → after | Maximum process RSS KiB before → after |
| --- | ---: | ---: |
| `STRICT` | 189.358 → 191.156 | 18,708 → 18,684 |
| `APPROXIMATE_512` | 188.676 → 190.363 | 18,356 → 18,728 |

The development probe shrank by 8,404 text bytes and 19,600 file bytes.
Timings include allocator instrumentation and concurrent builds.
These measurements establish neither a speed gain nor a shipped size change.

A separate cold run per policy completed the three cylinder loop tests
at graph turns in 4.285 and 4.264 seconds respectively, including
construction and the fixture assertions. Both needed 39,836,509 allocation
and reallocation calls and peaked at 3,516,546 requested bytes.
The parent failed these queries and supplies no completion timing.
Neither probe bounds total solver work, heap use or cancellation latency.

### HyperBREP projective patch incidence (15 December 2026)

Keep the [plane incidence proof](../../crates/hyperbrep/src/geometry.rs)
before computing the inverse chart. It eliminates
[12 false edge admissions](rustdoc-audit.md#projective-patch-incidence-15-december-2026).
Each weighted spatial control must have zero normal residual.
The predicate reuses the normal already needed for nondegeneracy.

On x86-64 Linux the release probe staged two valid planar edges,
checked the Bézier and nonunit NURBS charts, serialized both,
reloaded the records, checked the bytes and validated both images
again. Both policies retained the same certified 10,709 bytes. Four
alternating process pairs gave 60 warm samples per policy and
revision. Median milliseconds changed from 0.680 to 0.681 under
`STRICT` and 0.677 to 0.682 under `APPROXIMATE_512`. Maximum warm
allocations stayed at 1,019, peak requested bytes at 114,586 and
post-drop requested bytes at 41,314 with a reference retained.
Maximum RSS was 10,932 then 10,620 KiB. The probe grew by 2,940
text bytes and 3,288 file bytes.

The four validations check three controls each. Across every pair
the added twelve dot products and comparisons raised recorded
dispatch totals from 8,127 to 8,283. All eight changed path counts
are checked in the evidence archive. The extra work closes an
incidence gap. Timings include allocation tracking and concurrent
builds. No speed or shipped binary size claim follows.

### HyperBREP endpoint and chart failures (15 December 2026)

Keep the [geometry diagnostics](../../crates/hyperbrep/src/topology/helpers.rs)
when a [proof stops](rustdoc-audit.md#edge-and-chart-diagnostics-15-december-2026).
An endpoint can be off the line and still have a refused coordinate
comparison. The builder now stops at the refusal. A blocked
projection likewise preserves its planar operation and reason.

On x86-64 Linux the two-cavity edit and replay from the following
entry returned the same certified 102,149 bytes and volume 952.
For four alternating process pairs per policy, 60 warm samples
per revision gave median milliseconds of 22.407 → 22.477 under
`STRICT` and 22.235 → 22.425 under `APPROXIMATE_512`.
Across both policies the maximum warm allocation count stayed at
54,685, peak requested bytes at 1,066,068 and post-drop requested
bytes at 192,218 with one reference retained. Maximum process RSS
rose from 15,148 to 15,404 KiB. Probe text shrank by 1,548 bytes
and its file by 1,960 bytes. Concurrent builds and varying dispatch
totals on both revisions preclude a speed or dispatch equivalence
claim. These measurements describe a successful staging workload.
They do not measure failure latency or shipped artifacts.

### HyperBREP prism cavity admission (15 December 2026)

Keep the [edge projection and cavity checks](../../crates/hyperbrep/src/topology/validation/shell.rs)
for [tilted and crossing cavities](rustdoc-audit.md#prism-cavity-admission-15-december-2026).
A single projected upper rim admitted invalid solids. Use every
projected edge and check pairs in space. A strict gap between exact
rational boxes eliminates a pair before face intersection. The full
test still handles touching boxes and unavailable bounds.

The common x86-64 Linux release workload built a box with two
cavities, sheared one cavity and replaced one exterior wall with
an affine Bézier patch. Each run serialized the model, revalidated
and reserialized it and checked volume 952 twice. Both policies
gave the same certified 102,149 bytes on both revisions. The
newly supported point queries were tested separately. Four pairs
of processes per policy alternated revision order with 60 warm
samples per revision and policy, including allocation counting.

| Caller policy | Parent median ms | Current median ms | Current range ms |
| --- | ---: | ---: | ---: |
| `STRICT` | 32.322 | 22.264 | 22.134–22.485 |
| `APPROXIMATE_512` | 32.079 | 22.237 | 21.968–22.454 |

Warm allocation calls fell from 75,500 to 54,685. Peak requested
live bytes fell from 1,070,268 to 1,066,068. Maximum process RSS
was 15,468 and 15,412 KiB respectively. The development executable
grew by 22,568 bytes including 16,340 bytes of text. Dispatch totals
ranged from 430,104 to 430,132 on the parent and 290,412 to 290,424
here. Counts varied across processes on both revisions in word-sized
rational comparisons and retained non-dyadic facts. Builds ran
concurrently. These are observations for one completed model.
Shipped size and costs for many overlapping cavity boxes remain
unmeasured. Revisit the quadratic pair traversal on those models.

### HyperBREP tensor graphs with planar rims (15 December 2026)

Keep the [graph orientation proof](../../crates/hyperbrep/src/topology/validation/tensor_graph.rs)
for [straight and spline rims](rustdoc-audit.md#tensor-graphs-with-planar-rims-15-december-2026).
The graph certificate now checks every top normal. Reuse that result
for exterior admission, avoiding a second reconstruction.

The Linux x86-64 release comparison used the quadratic Bézier rim
supported on both revisions. Each sample built the graph, serialized
it, revalidated it, compared bytes and checked volume and three
centerline queries on both models. Four alternating process pairs
per caller policy gave 60 warm samples per revision with allocation
counters enabled. Both produced the same certified 18,444-byte archive.

| Policy | Parent median ms | Current median ms | Current range ms |
| --- | ---: | ---: | ---: |
| `STRICT` | 28.617 | 19.786 | 19.680–21.559 |
| `APPROXIMATE_512` | 28.613 | 19.717 | 19.554–19.931 |

Recorded dispatches fell from 348,328 to 237,410 and warm allocation
calls from 116,488 to 81,092. Peak live requested bytes fell from
327,959 to 327,487. Maximum process RSS rose from 16,932 to 17,076
KiB. The development executable grew 33,080 bytes including 22,080
bytes of text. Concurrent builds limit timing and RSS comparisons.
These observations cover one replay workload. Shipped size remains
unmeasured. Revisit repeated comparisons on highly fragmented rims.

### HyperBREP sweep trims and orientation (15 December 2026)

Keep the [connector restrictions](../../crates/hyperbrep/src/topology/validation/sweep.rs)
and use positive section motion for orientation.
[Trimmed replay](rustdoc-audit.md#sweep-trims-and-orientation-15-december-2026)
previously doubled volume or failed admission. The comparison uses
a full source sweep completed correctly on both revisions.

A Linux x86-64 release probe swept a 10 × 2 rectangle with section
map `(x, y − 2tx + 2t(1−t), 4t)`. It reflected x, doubled all lengths,
serialized and validated the result. It checked volumes 80 and 640
and three mid-height locations before transport, after transport
and after replay. Four alternating process pairs per policy yielded
60 warm samples per revision with allocation counters enabled.

| Policy | Parent median ms | Current median ms | Current range ms |
| --- | ---: | ---: | ---: |
| `STRICT` | 3.702 | 3.621 | 3.253–5.381 |
| `APPROXIMATE_512` | 3.703 | 3.473 | 3.260–3.722 |

Both revisions produced identical certified 41,931-byte archives.
Reusing the orientation proof changed total dispatches from 51,371
to 49,633 and warm allocation calls from 5,714 to 5,501. Peak live
requested bytes fell from 607,881 to 604,249. Maximum process RSS
was 12,184 and 12,032 KiB respectively. The development executable
grew 56 bytes including a 520-byte increase in text. Concurrent
builds and scheduling limit timing and RSS comparisons. Shipped
sizes and general work bounds remain unmeasured. Revisit interval
grouping and wall matching on fragmented trims.

### HyperBREP loft shell orientation (15 December 2026)

Keep the [section determinant](../../crates/hyperbrep/src/topology/validation/shell.rs).
A [quarter turn](rustdoc-audit.md#loft-shell-orientation-15-december-2026)
exposed both false rejection and false admission with vertex fans.
The comparison uses a clockwise twist that already completed correctly.

The x86-64 Linux release probe built three centered 10 × 2 rectangles
at heights 0, 3 and 6, with a clockwise quarter turn per span.
It reflected x and doubled all lengths, serialized and validated
the image, and checked volumes 80 and 640 and three classifications
on the intermediate ring of each model. Four alternating process
pairs per policy gave 60 warm samples per revision with allocation
counters active.

| Policy | Parent median ms | Current median ms | Current range ms |
| --- | ---: | ---: | ---: |
| `STRICT` | 3.906 | 3.826 | 3.772–4.617 |
| `APPROXIMATE_512` | 3.909 | 3.821 | 3.775–4.514 |

All four certified outputs agreed byte for byte (61,552 bytes).
The changed orientation proof reduced recorded dispatches from
45,141 to 43,553 and warm allocation calls from 7,211 to 6,992.
Peak requested live bytes fell from 742,313 to 737,449. Maximum
process RSS was 12,164 and 12,172 KiB respectively. The development
probe grew 600 bytes, including 240 text bytes. Scheduling and
concurrent compilation limit timing and RSS comparisons. Shipped
sizes and general work bounds remain unmeasured. Revisit the cost
of ring grouping for lofts with many intermediate sections.

### HyperBREP circular revolution area (15 December 2026)

Keep the [circle plane checks](../../crates/hyperbrep/src/topology/measure.rs)
and the [axis separation proof](../../crates/hyperbrep/src/geometry.rs).
The [horizontal arc](rustdoc-audit.md#circular-revolution-area-15-december-2026)
formerly returned an incorrect area. Comparing costs on a meridian
keeps completion and the measured set fixed across revisions.

A Linux x86-64 release probe revolved a unit quarter circle in the
xz plane centered at (4, 0, 0) about z by π/2. It reflected x, doubled
all lengths, serialized and validated the image, and checked the
original area `(π/2)(2π + 1)` and fourfold image area before and after
replay. Four alternating process pairs per policy each yielded 60
warm measurements per revision with allocation counters enabled.

| Policy | Parent median ms | Current median ms | Current range ms |
| --- | ---: | ---: | ---: |
| `STRICT` | 1.385 | 1.349 | 1.341–1.389 |
| `APPROXIMATE_512` | 1.389 | 1.353 | 1.342–1.397 |

Both revisions emitted identical certified 13,125-byte archives.
The new clearance and measurement decisions changed total dispatches
from 11,908 to 11,679. Warm allocation calls fell from 3,908 to 3,863
and peak live requested bytes from 129,042 to 128,898. Maximum process
RSS was 10,868 and 10,816 KiB respectively. The development executable
grew 13,240 bytes including 10,208 text bytes. Concurrent builds and
uncontrolled scheduling limit the timing comparison. Revisit the
cost of contact analysis on near-axis trims. Shipped size and general
work bounds remain unmeasured.

### HyperBREP chart ownership during edits (15 December 2026)

Keep the [staged ownership check](../../crates/hyperbrep/src/topology/edit/transaction.rs).
[Replaying the edit](rustdoc-audit.md#chart-ownership-during-edits-15-december-2026)
after transport now succeeds for a cylinder whose cap and wall trade
edge uses and supports. The parent could complete the same model by
committing first. The two orders validate at different scales.

A Linux x86-64 release probe built the radius-two, height-three cylinder,
exchanged the cap and wall, reflected x and doubled all lengths. It saved
and validated the result, checked exact volume 96π and three radial
locations on both models and compared both serializations. Four process
runs per policy and order gave 60 warm samples each. The order of the
outer two runs alternated around the current commit-first control.
The timings include allocation counters and concurrent build activity.

| Revision and order | `STRICT` median ms | `APPROXIMATE_512` median ms | Dispatches | Warm allocation calls | Peak live bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Parent, commit first | 6.589 | 6.188 | 61,670 | 15,860 | 605,417 |
| Current, commit first | 6.546 | 6.566 | 61,670 | 15,860 | 605,417 |
| Current, transform first | 6.850 | 6.841 | 63,534 | 16,833 | 636,345 |

All three produced identical certified 40,306-byte archives. Dispatch
breakdowns matched across revisions for commit first. The newly working
order incurred 973 additional warm allocation calls and 30,928 more
live bytes at peak than commit first. Peak process RSS ranged up to
13,844 KiB. The development probe grew 7,032 bytes including 4,584
more text bytes. Shipped size remains unmeasured.

A separate control replaced records in place without moving owners.
Both revisions matched all 63,534 dispatches, 16,845 warm allocations
and the 636,345-byte peak for transformation before commit. Revisit
scratch storage on large boundary exchanges and the cost of revalidating
retired prism proofs before nonsimilar maps. These fixtures give no
upper bound for either cost.

### HyperBREP shell incidence and ray retries (15 December 2026)

Keep the [shared vertex check](../../crates/hyperbrep/src/topology/validation/shell.rs)
and [bounded direction sequence](../../crates/hyperbrep/src/topology/validation/planar.rs).
The [regressions](rustdoc-audit.md#solid-vertex-links-and-planar-rays-15-december-2026)
distinguish a pinched solid from a valid solid whose first four rays
all hit edges. Revisit the cost of repeated face classification on
large degenerate cases and preserve the line-contact diagnostic.

A Linux x86-64 release probe built an outer cube of side four with
a concentric cubic cavity of side two, saved and validated its archive,
checked volume 56 and five point locations on each model, then checked
both serializations. Both revisions returned the same certified
67,840 bytes and identical dispatch counts under both ambient policies.
Four alternating process pairs per policy yielded 60 warm samples
per revision. Timing includes allocation counting and concurrent
build activity. This fixture exercises incidence and ordinary rays.

| Ambient policy | Parent median (ms) | Current median (ms) | Current range (ms) |
| --- | ---: | ---: | ---: |
| `STRICT` | 19.959 | 19.570 | 19.403–20.110 |
| `APPROXIMATE_512` | 19.905 | 19.606 | 19.439–20.042 |

Maximum warm allocation and reallocation calls fell from 42,194 to
42,158. Peak requested live bytes stayed at 844,488, including the
retained reference text. Peak process RSS across both policies fell
from 14,416 to 14,108 KiB. Probe text shrank by 29,096 bytes and data
by 216 bytes. BSS grew by 664 bytes. The development executable shrank
by 29,328 bytes. Shipped binaries and worst-case memory remain unmeasured.

### HyperBREP full-turn meridian checks (15 December 2026)

Keep the [shared native profile checks](../../crates/hyperbrep/src/topology/profile.rs).
The [archive regressions](rustdoc-audit.md#full-turn-meridian-admission-and-replay-15-december-2026)
cover two axis contacts and two self-contacts missed on `ae480a380`,
and a positive clearance incorrectly rejected by the constructor.
Revisit repeated span checks if the builder can transport a proof for
the exact same spatial trims. Preserve independent admission on reload.

#### Quadratic annulus cost

One Linux x86-64 all-feature release consumer builds the four-sided
profile with middle radius control 1, saves the solid, validates it
from bytes, checks exact volume and point locations and serializes
it again. Both policies produced the same certified 101,471 bytes
on both builds. Each row summarizes 60 warm timings in alternating
process order with allocation counting active and concurrent builds.
The process also retained its first reference output for comparison.
The measurements do not establish a general speed change.

| Ambient policy | Parent median (ms) | New median (ms) | New range (ms) |
| --- | ---: | ---: | ---: |
| `STRICT` | 10.935 | 11.139 | 10.072–11.314 |
| `APPROXIMATE_512` | 10.988 | 10.708 | 10.069–13.971 |

The same probe executable grew by 1,940 bytes of text, lost 56 bytes
of data and gained 2,184 bytes of BSS. Its file size fell from 31,653,920
to 31,651,232 bytes. This development probe measures no shipped binary.
Exact rational box comparisons rose from one to three as the builder
and archive validator checked span pairs again.

#### Memory review

The separate memory probe used one 2 MiB thread. Three fresh processes
per policy and workload each completed eight iterations, including
cleanup. Track requested bytes and allocator usable size separately.
The Linux stack probe marks the worker stack below its entry frame,
then scans touched bytes after return. It includes the Rust thread
entry, operation, output and cleanup, excludes the launching thread
and leaves the top 4 KiB below the wrapper's stack pointer unpainted.
Resolution is one byte. No scan reached a censoring boundary.

Use a 64 MiB resident review budget with 16 MiB free. Cap both heap
peaks at 1 MiB and both post-drop totals and stack at 256 KiB each.
The new checks can hold temporary curves and a pair report and nest
one more solver call. They add no persistent model field. Limit
individual and cumulative growth to the tighter of 16 KiB or 2% of
1 MiB per heap peak, 2 KiB or 0.25% of 1 MiB at each retention point,
16 KiB or 1% of one stack and 4 MiB or 6.25% of process capacity for
RSS. First charge for this workload against `ae480a380`, in bytes.
Output and cleanup rows measure live memory after serialization and
after dropping the returned text respectively.

| Measure | Strict added / total / left | Approximate added / total / left |
| --- | ---: | ---: |
| Requested peak | 1,856 / 1,856 / 14,528 | 1,856 / 1,856 / 14,528 |
| Usable peak | 1,768 / 1,768 / 14,616 | 1,784 / 1,784 / 14,600 |
| Requested after output | 0 / 0 / 2,048 | 0 / 0 / 2,048 |
| Usable after output | 0 / 0 / 2,048 | 0 / 0 / 2,048 |
| Requested after cleanup | 0 / 0 / 2,048 | 0 / 0 / 2,048 |
| Usable after cleanup | 0 / 0 / 2,048 | 0 / 0 / 2,048 |
| Touched stack | 5,880 / 5,880 / 10,504 | 5,880 / 5,880 / 10,504 |
| Peak RSS | 573,440 / 573,440 / 3,620,864 | 204,800 / 204,800 / 3,989,504 |

Maxima across policies follow in bytes. Counts refer to the busiest
iteration. The new 10⁻¹² clearance workload has no completed parent
baseline. Apply the same total caps. Its 101,602-byte output is included.

| Workload | Requested peak | Usable peak | Requested after cleanup | Stack | Peak RSS | Allocations / resizes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Regular parent | 661,907 | 685,568 | 18,858 | 41,072 | 17,461,248 | 25,555 / 168 |
| Regular current | 663,763 | 687,352 | 18,858 | 46,952 | 18,026,496 | 25,853 / 168 |
| Near-axis current | 673,864 | 700,248 | 17,535 | 56,312 | 17,731,584 | 27,485 / 178 |

### Hypercurve selected contacts (15 December 2026)

Keep the exact [support root count](../../crates/hypercurve/src/bezier_offset/cusp_semicircle/chord_kernel.rs)
and the [finite projection scope](../../crates/hypercurve/src/bezier_offset/selected_fiber.rs).
Recheck near tangencies, nested projections and qualified replay
when changing these paths. The guide missed one of two rational
contacts. Recovering it can require full affine isolation. Each active
qualified projection retains up to three shared fiber references
on its thread until return or unwinding. It copies no equations.
New terminal decisions remain disabled during strict comparisons.
The zero radical identity also recovers a finite circular overlap.

Production Rust including docs grew by 212 lines. The all-feature
HyperDRC release CLI linked with the test dependencies on Linux
x86-64 grew from 46,918,208 to 46,923,664 bytes (0.012%). GNU size
reported text up 4,412 bytes, data up 256 and BSS down 632.
The board workloads exercise downstream compatibility. They cannot
measure the additional solver work on the new geometric fixtures.

Compared with `3605521d6` using one CLI run per build. These runs
overlapped other work and do not establish a performance trend.
CPArti and HVP109A reports matched byte for byte at 520,280 and
380,378 bytes respectively. The development allocation and stack
probes grew from 27,979,184 and 27,989,632 bytes to 27,984,584
and 27,995,104 bytes.

| Board | Wall seconds | CPU seconds | Copper neck seconds | Peak RSS (KiB) |
| --- | ---: | ---: | ---: | ---: |
| CPArti | 17.466 → 27.242 | 20.336 → 30.113 | 2.030 → 1.976 | 279,716 → 279,672 |
| HVP109A | 88.678 → 75.867 | 262.777 → 212.170 | 68.243 → 55.621 | 364,444 → 371,036 |

Keep the [previous memory limits](feature-tradeoffs.md#memory-for-the-seven-added-completions)
including relative caps and headroom. Charge each increase against
the available balance in bytes. Both layers matched the earlier
output on cold and warm runs. All 26 stack readings were uncensored.

| Board | Lifetime peak | Review peak | After report drop | After board drop | Allocations | Reallocations |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| CPArti | 218,886,047 | 186,971,424 | 183,093,820 | 1,592,822 | 44,456,225 | 1,435,826 |
| HVP109A | 225,654,972 | 225,654,972 | 164,251,048 | 1,448,320 | 2,103,674,048 | 84,879,840 |

For caller, largest worker and combined stacks respectively,
CPArti reached 63,960, 60,168 and 244,464 bytes and
HVP109A reached 76,848, 76,544 and 302,992 bytes.

| Measure | CPArti added / total / left | HVP109A added / total / left |
| --- | ---: | ---: |
| Lifetime peak | 49 / 49 / 4,194,255 | 0 / 12,649,662 / 8,321,858 |
| Review peak | 230,001 / 230,001 / 66,878,863 | 0 / 74,133,987 / 9,752,093 |
| After report drop | 0 / 120 / 33,554,312 | 1,090 / 36,072,272 / 4,822,192 |
| After board drop | 0 / 224 / 392,992 | 1,065 / 348,039 / 45,177 |
| CLI peak RSS | 0 / 3,391,488 / 130,826,240 | 6,750,208 / 126,795,776 / 7,421,952 |
| Caller stack | 0 / 4,752 / 1,392 | 0 / 19,607 / 19,305 |
| Concurrent stacks | 144 / 185,256 / 11,352 | 8,776 / 242,295 / 85,385 |

### Hypercurve round joins at radius collapse (15 December 2026)

Keep the nonzero radial turn proof in the [join solver](../../crates/hypercurve/src/bezier_region/offset_joins.rs).
Recheck stack depth and completion time when changing circular joins,
Boolean subtraction or the number of concurrent copper profiles.
Neither the span storage nor the worker count changed. Distinct offset
ends with a missing tangent previously stopped the walk. This change
lets the arrangement and downstream checks consume the resulting arcs.

Compared with `b0bc7a19e` on Linux x86-64. These all-feature HyperDRC
release runs used the same four checks as the profile review below.
The table records a single CLI run per build under concurrent load.
CPU includes user and system time across workers.

| Board | Wall seconds | CPU seconds | Copper neck seconds | Peak RSS (KiB) |
| --- | ---: | ---: | ---: | ---: |
| CPArti | 16.244 → 17.100 | 18.049 → 18.916 | 1.429 → 1.459 | 280,988 → 280,288 |
| HVP109A | 58.518 → 76.364 | 146.555 → 207.167 | 38.570 → 55.911 | 369,732 → 369,252 |

CPArti delivered identical 520,280-byte reports. HVP109A did more
work. Seven failures disappeared, the front warning grew from 542
to 921 polygons, and 200 other entries matched. Subtraction alone
took 0.30 to 13.15 seconds per recovered profile in a separate
seven-profile probe. The CLI grew from 46,917,344 to 46,918,320 bytes
in the paired builds. The final test build also enabled development
dependencies and measured 46,918,208 bytes.

Production Rust grew by 94 lines in Hypercurve and 23 in HyperDRC including
item docs. In the paired CLI builds GNU size reported text up 1,016
bytes (0.0028%), data unchanged and BSS down 960. The file grew by
0.0021%. Development allocation and stack probes grew to 27,979,184
and 27,989,632 bytes.

#### Memory for the seven added completions

Use the same one-board lifetime, four participants, process capacity,
headroom and instrumentation as the [profile review](#hyperdrc-profile-width-and-independent-failures-15-december-2026).
The probes again ran both layers cold and warm including JSON output
and cleanup. All corresponding cold and warm bytes agreed. All 26
thread measurements were uncensored. Requested heap excludes allocator
overhead. CLI RSS measures resident pages separately.

| Board | Lifetime peak | Review peak | After report drop | After board drop | Allocations | Reallocations |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| CPArti | 218,885,998 | 186,741,423 | 183,094,210 | 1,593,341 | 44,456,233 | 1,435,826 |
| HVP109A | 229,256,147 | 229,256,147 | 164,249,958 | 1,447,255 | 2,103,677,424 | 84,879,840 |

The unchanged CPArti workload stays under its previous caps. Caller,
worker and combined stack measurements were 63,960, 60,120 and
244,320 bytes. The earlier HVP109A review stopped before subtraction
on seven profiles. Completing those calls exceeds its growth budgets
for peak and retained heap and stack, including the 64 KiB per-thread
threshold. Keep those limits for the earlier workload.

For the new HVP109A work allow up to 4 MiB of additional peak heap per
concurrent profile and 1 MiB of additional retention after report drop
per recovered profile, applied in aggregate. This budgets temporary
Boolean work by concurrency and surviving exact data by input count.
Keep the overall limits of 224 MiB peak requested heap, 208 MiB after
report drop and 2 MiB after cleanup. The 512 MiB process budget still
requires 128 MiB free. Keep the previous cleanup and RSS growth caps.

The deepest HVP109A caller and worker touched 80,304 and 76,512 bytes
respectively, with a combined bound from observed maxima of 294,216.
Reserve an additional 32 KiB per participant for the deeper Boolean
calls. Cap usage at 96 KiB per thread and 384 KiB combined, leaving
at least 1,952 KiB in each 2 MiB task.

The following review limits apply only to these fixtures on this host.
Use the tighter of each pair. Percentages refer to 512 MiB for memory
and one 2 MiB stack for stack use. Measure positive increments from
`b0bc7a19e` and carry all charges since `87f7df255` in bytes. For
unchanged allowances each increment must fit within the previous
balance. CPArti keeps all prior caps.

| Measure | Added HVP109A allowance | HVP109A cumulative cap | CPArti added / total / left | HVP109A added / total / left |
| --- | ---: | ---: | ---: | ---: |
| Lifetime peak | 16 MiB and 3.125% | 20 MiB and 4.125% | 0 / 0 / 4,194,304 | 9,728,296 / 12,649,662 / 8,321,858 |
| Review peak | 16 MiB and 3.125% | 80 MiB and 15.625% | 0 / 0 / 67,108,864 | 9,728,296 / 74,133,987 / 9,752,093 |
| After report drop | 7 MiB and 1.375% | 39 MiB and 7.625% | 120 / 120 / 33,554,312 | 5,455,904 / 36,071,182 / 4,823,282 |
| After board drop | Unchanged | 384 KiB and 0.08% | 224 / 224 / 392,992 | 40,400 / 346,974 / 46,242 |
| CLI peak RSS | Unchanged | 128 MiB and 25% | 0 / 3,391,488 / 130,826,240 | 0 / 120,045,568 / 14,172,160 |
| Caller stack | 32 KiB and 1.6% | 38 KiB and 1.9% | 48 / 4,752 / 1,392 | 16,344 / 19,607 / 19,305 |
| Concurrent stacks | 128 KiB and 6.25% | 320 KiB and 16.25% | 48 / 185,112 / 11,496 | 46,568 / 233,519 / 94,161 |

### HyperDRC profile width and independent failures (15 December 2026)

Keep the [indexed findings](../MIGRATIONS.md#hyperdrc-width-and-apparent-text-height-2026-12-15)
and bounded copper concurrency. Review the worker limit at the next
release and after changes to offset support. A single blocked opening
used to suppress every successful warning on the same layer. Continuing
the review increases work. Active solver limits still select serial
execution. Up to three additional workers share a queue with the caller.
The queue holds one output slot per profile until ordered reduction.

All-feature release CLI on Linux x86-64 compared with `87f7df255`.
Each run loads the board, checks layer sanity, board outline, minimum
copper neck at 0.0762 mm and drill spacing, and writes the text report.

| Board | Seconds | Neck seconds | Peak RSS (KiB) | Active findings |
| --- | ---: | ---: | ---: | ---: |
| CPArti | 17.772 → 18.347 | 3.021 → 1.754 | 278,244 → 281,556 | 12 → 12 |
| HVP109A | 63.394 → 56.710 | 44.144 → 37.085 | 258,100 → 361,468 | 201 → 208 |

Single observations under concurrent load. On HVP109A the new workload
keeps a 542-polygon warning alongside seven failed front copper profiles.
Both reports matched byte for byte across the new scheduler with CPU
affinities of one through four. The corresponding HVP109A neck times
were 113.099, 65.127, 45.033 and 57.670 seconds. Peak RSS ranged from
257,744 to 375,332 KiB. These observations do not establish a speedup
on every host or exact completion of the blocked offsets.

The Linux smoke timer reads only the calling thread's CPU clock.
A separate `wait4` run collecting user plus system time across threads
measured 18.344 → 18.808 CPU seconds for CPArti and 67.519 → 144.116 for
HVP109A. The shipped CLI grew from 46,875,312 to 46,917,024 bytes.
The development allocation probe grew from 27,889,992 to 27,977,992
bytes and the stack probe from 27,920,328 to 27,988,480.

The probes load each board once, aggregate front and back copper,
run the neck rule twice on each, serialize findings to JSON, drop
outputs and release the layers and board. Cold and warm bytes agree.
CPArti and back HVP109A also match the parent. The table compares
requested Rust heap bytes including the loaded model. The middle row
for each board restricts the revised implementation to one CPU.

| Board and path | Lifetime peak | Review peak | After last report drop | After board drop |
| --- | ---: | ---: | ---: | ---: |
| CPArti parent | 218,886,000 | 208,308,008 | 202,930,780 | 1,649,399 |
| CPArti serial | 218,885,999 | 184,941,335 | 183,104,227 | 1,603,254 |
| CPArti four | 218,885,998 | 186,827,111 | 183,094,090 | 1,593,117 |
| HVP109A parent | 216,606,485 | 155,122,160 | 128,178,776 | 1,100,281 |
| HVP109A serial | 216,603,676 | 184,021,095 | 158,785,455 | 1,397,648 |
| HVP109A four | 219,527,851 | 219,527,851 | 158,794,054 | 1,406,855 |

Counting successful allocation and reallocation calls separately,
CPArti changed from 105,167,494 and 1,749,821 to 44,456,232 and
1,435,826. HVP109A changed from 591,489,182 and 32,023,765 to
1,383,286,202 and 51,354,366. Requested bytes exclude allocator
overhead. RSS includes resident memory outside these allocations.
The probes and CLI cover different consumers.

The stack probe paints the unused portion of each 2 MiB pthread
stack before Rust entry, reserving 4 KiB below the wrapper's stack
pointer. It reads the deepest changed byte at return. The outer
launcher and later thread teardown are excluded. No sample hit the
paint boundary. Untouched frame space and coincident marker bytes
can escape detection. CPArti caller use rose from 59,208 to 63,912
bytes and HVP109A from 60,697 to 63,960. The largest workers used
60,120 and 61,240 bytes respectively. The caller plus the three
largest workers gives conservative sums of observed usage of
244,272 and 247,648 bytes.

For this Linux host (264,086,792 KiB RAM), qualify one board review
at a time within a 512 MiB process allowance, including 128 MiB
of RSS headroom. Limit measured lifetime requested heap to 224 MiB,
after-report retention to 208 MiB and post-cleanup retention to
2 MiB. Allow at most 64 KiB touched on each of four 2 MiB stacks,
leaving at least 1,984 KiB per stack. Reserve 6 MiB extra virtual
stack space for the three workers. These are review thresholds for
these fixtures on this host. They impose no new runtime limit.

First charges for this worker change relative to `87f7df255` are
both incremental and cumulative. Keep prior feature accounts separate.
Apply both caps in each row. Percentages use the 512 MiB process
allowance for memory and a 2 MiB task stack for stack use. For
HVP109A the parent stopped early, so this account charges the added
work as well as scheduling. Charge positive growth only, in bytes.

| Measure | Absolute and relative cap | CPArti charge / left | HVP109A charge / left |
| --- | ---: | ---: | ---: |
| Lifetime peak | 4 MiB and 1% | 0 / 4,194,304 | 2,921,366 / 1,272,938 |
| Review peak | 64 MiB and 12.5% | 0 / 67,108,864 | 64,405,691 / 2,703,173 |
| After report drop | 32 MiB and 6.25% | 0 / 33,554,432 | 30,615,278 / 2,939,154 |
| After board drop | 384 KiB and 0.08% | 0 / 393,216 | 306,574 / 86,642 |
| CLI peak RSS¹ | 128 MiB and 25% | 3,391,488 / 130,826,240 | 120,045,568 / 14,172,160 |
| Caller stack | 6 KiB and 0.3% | 4,704 / 1,440 | 3,263 / 2,881 |
| Concurrent stacks | 192 KiB and 10% | 185,064 / 11,544 | 186,951 / 9,657 |

¹ Maximum across the recorded CLI runs per revision, including CPU affinity trials.

Use the smaller cap for remaining bytes. Compare peak and retained
levels independently. Do not add them together. Recheck the account
on any further increase. This evidence covers the measured boards
and two passes only. Simultaneous callers, deeper exact expressions
and different allocators need fresh measurements.

### HyperDRC decimal outlines and Boolean preparation (15 December 2026)

Keep exact ring admission, rational endpoint indexing and strict
per-operand preparation. A rounded gap can change the filled set.
The original walk also matters to contact and recess checks. Revisit
cost on small drawings, retained query storage and the remaining
HVP109A front copper offset refusal at the next coordinated release.

Compared with `75a913df2` on Linux x86-64. The probe shuffles
straight edges of integer squares and reverses alternate edges.
Each group includes board loading, native area, self-contact checks
and projection. Nine alternating release pairs ran on CPU 17
alongside builds and tests. Each measured group retained its results.
All areas matched the independent square formula, all traversals
passed the contact check and all 24,729 output bytes matched.

| Edges × loads | Previous median (ms) | Current median (ms) |
| --- | ---: | ---: |
| 4 × 48 | 6.734 | 7.377 |
| 32 × 12 | 3.996 | 4.181 |
| 128 × 3 | 5.512 | 3.392 |
| 512 × 1 | 21.887 | 7.391 |

Median process peak RSS was 16,944 KiB in both runs. `Polygon`
remained 104 bytes. The release CLI grew from 46,807,728 to
46,875,312 bytes. The development probe grew from 27,718,680 to
27,820,640 bytes. The endpoint index uses linear storage and drops
after stitching. Hashing and comparing large rational values still
depend on their bit sizes.

The first decimal implementation exceeded both release board
limits. It completed more custom-pad work before an unsupported
offset. Reusing native winding and box evidence in one strict
Boolean context removed repeated preparation. The comparison below
uses that first decimal implementation and the final CLI, each
running the same four checks. It also includes the intervening
Gerber role correction. Both boards are KiCad inputs.

| Board | Elapsed seconds | Peak RSS (KiB) | Copper-neck seconds |
| --- | ---: | ---: | ---: |
| CPArti | 20.268 → 17.929 | 275,748 → 275,464 | 5.180 → 3.032 |
| HVP109A | 178.842 → 64.687 | 252,184 → 252,980 | 158.993 → 44.926 |

Each cell is a single observation under concurrent load. Both
reports matched byte for byte across the change. The 201 HVP109A
findings still include a geometry uncertainty. These are report
completion times. They establish neither exact opening of every
pad nor a total memory or latency bound.

### HyperDRC straight strokes and KiCad artwork (15 December 2026)

Keep native perpendicular strokes and decimal placement for the
[regressions in the audit](rustdoc-audit.md). The source now determines
positive area and threshold crossings even when the drawing collapses.
Revisit irrational line offsets and large-board track completion at
the next release. A trial with native round caps used 228.891 worker
seconds against the 120 s board gate. The admitted noncoincident
track path retains the finite butt rectangle.

Compared with `c12a8c8ef` on Linux x86-64 using nine alternating
release pairs on CPU 17 alongside builds and tests. Median times in
milliseconds include construction, individual profile assembly,
native area and checked projection. Each row retains all profiles
in that group until timing ends. Straight outputs intentionally
change. All 160,210 bytes of area text, projected bounds and drawing
coordinates matched for the four sampled groups combined.

| Work per group | Before (ms) | After (ms) |
| --- | ---: | ---: |
| 72 horizontal strips | 8.488 | 8.230 |
| 72 strips along (3, 4) | 14.641 | 14.981 |
| 72 strips along (1, 1) | 14.560 | 158.189 |
| 72 strips along (1.2345, 0.91827) | 14.848 | 229.292 |
| 12 disks with 64 vertices | 6.282 | 6.217 |
| 12 rounded pads with 16 steps per corner | 32.169 | 31.851 |
| 12 arcs with 24 chords | 57.593 | 57.374 |
| 12 two-span cubics with 12 chords per span | 57.895 | 57.949 |

Median process peak RSS rose from 17,108 to 17,428 KiB for the
straight groups and from 23,452 to 23,804 KiB for the sampled groups.
`Polygon` remained 104 bytes. The shipped CLI grew from 46,764,544
to 46,807,728 bytes and the sampling probe from 26,755,280 to
27,007,536 bytes. These observations do not bound allocation or stack
use. In a separate trial, computing native normals on every sampled
chord took 1,472 ms for arcs and 1,468 ms for cubics against 96 ms
each. Retain the finite sampling contract with native recovery for
vanishing norms, nonfinite corners and collapsed edges. Neither path
certifies fidelity to an unsampled curve.

### HyperDRC sampling and report failures (15 December 2026)

Keep checked reservation and explicit report failures. A rounded pad
reserves space for the closing vertex as well as the four inclusive
corner ranges. Stroke constructors retain the preceding point and
reserve one possible polygon per interval over all spans. This avoids
a separate sample array but can reserve unused capacity when chords
collapse. Revisit sparse output and memory use on long paths at the
next release. The [audit](rustdoc-audit.md) records failure controls.

Compared with `ae7149909` in nine alternating release pairs on CPU
17 during concurrent builds. Each row times twelve constructions
including individual profile assembly, native area and checked
projection. Outside the timers, the probe compared the area text,
projected extrema and drawing vertex bytes for all 600 outputs per
process. All 160,210 bytes matched.

| Workload | Earlier median ms | Current median ms |
| --- | ---: | ---: |
| Disk with 64 samples | 6.077 | 6.182 |
| Rotated rounded pad with 16 steps per corner | 32.250 | 32.050 |
| Clockwise arc with 24 chords | 57.159 | 57.221 |
| Two cubic spans with 12 chords each | 57.649 | 57.604 |

Median process peak RSS went from 23,416 to 23,492 KiB. Polygon
size stayed at 104 bytes on this host. The release CLI decreased
from 46,788,336 to 46,764,424 bytes. The development probe decreased
from 26,755,336 to 26,755,240 bytes. These measurements establish
neither a speedup nor a total allocation limit.

### HyperDRC outline contacts and recesses (15 December 2026)

Keep the original traversal for line rings and use native curves on
generated profiles. Regularization can erase a repeated visit. The
[audit](rustdoc-audit.md) records the changed findings. Revisit the
quadratic pair checks and the cost of retaining placed outlines on
large boards at the next release.

Compared with `5f4b5c245` on 64 visits to a square and 16 to a disk
with 64 display segments. Contact and sanity review each add one bow
tie. Each process timed the three passes in table order, including
finding construction. Setup and final serialization were outside
the timers. The complete reports matched across revisions (1,341 bytes).

| Review | Median ms, seven pairs | Median ms, 21 pairs on CPU 17 |
| --- | ---: | ---: |
| Self-contact | 0.216 → 0.454 | 0.211 → 0.439 |
| Reflex joins | 56.017 → 0.342 | 55.821 → 0.330 |
| Layer sanity | 0.735 → 0.763 | 0.692 → 0.752 |

Concurrent builds could affect timings. Median peak process RSS
was unchanged within each series at 16,076 and 16,188 KiB respectively.
On this host `Polygon<f64>` grew from 88 to 104 bytes. Placed line
profiles additionally share the original rings and retain a composed
placement. The shipped release CLI grew from 46,755,888 to 46,788,336
bytes and the development probe from 26,956,832 to 27,034,464 bytes.

### HyperDRC copper density (15 December 2026)

Keep regularized area and native clipping. Grid scheduling skips
gaps between boxes and rejects a complete grid when even a full
cell cannot clear the cutoff. Revisit the cost of partial cuts on
complex pours at the next release. The [audit](rustdoc-audit.md)
records which earlier results changed.

Compared with `5fca1c17f` on 64 disjoint unit-width strips of height
four against one 256 by 4 rectangle. All runs serialized identical
findings (31,498 bytes). Each process reviewed total area, then
64 windows with ratio four against a limit of three, then the same
windows against a limit of four. Timers include finding construction.
Fixture creation and final JSON serialization are outside the timers.

| Median elapsed ms | Seven pairs before | After | 21 pairs on CPU 17 before | After |
| --- | ---: | ---: | ---: | ---: |
| Whole layer | 0.240 | 0.241 | 0.264 | 0.254 |
| 64 local warnings | 10.642 | 1.744 | 11.845 | 1.931 |
| Repeated local review at equality | 1.722 | 0.670 | 1.899 | 0.747 |

A separate 160,000-cell case exposed unnecessary grid traversal.
Single release samples took 50.5 ms on the base and 370.9 ms in
the initial implementation. The repeated base took 87.4 ms.
Excluding the entire grid after source
validation took 0.037 ms in the final sample. These diagnostic
samples do not establish a speed ratio. A first 21-pair run during
concurrent builds had a mid-series shift in timings (17.353 and
1.785 ms local medians). Retained those samples and repeated the
pinned run after Cargo finished. The CPU was shared.
The rectangle timings do not predict the cost of native curve clipping.

Median peak process RSS matched within each series at 16,224
and 16,172 KiB respectively. The shipped CLI changed from 46,767,176
to 46,756,088 bytes (-11,088), with a text change of -11,460 bytes.
The development probe changed from 26,965,160 to 26,841,776 bytes (-123,384).

### HyperDRC layer sanity (15 December 2026)

Keep native selection and source-specific refusals. A profile outside
the display range can now be excluded by its measurements without
blocking unrelated findings. Revisit the cost of whole-layer comparisons
on fragmented artwork at the next release. The [audit](rustdoc-audit.md)
covers corrected outcomes, including repeated input names.

The matched workload against `66dbc0b2c` uses 64 groups of four
rectangles. Each group contains a threshold-sized feature, a larger
thin strip and two copies of a square. The joined fill covers 296 mm².
The overlap report includes 280 mm² after the strict component cutoff.
All runs serialized identical findings (29,958 bytes). Timers include
finding construction and exclude fixture assembly and final JSON encoding.

| Median elapsed ms | Seven pairs before | After | 21 pairs on CPU 17 before | After |
| --- | ---: | ---: | ---: | ---: |
| Tiny and skinny features | 1.474 | 1.479 | 1.486 | 1.468 |
| Repeated islands | 2.069 | 1.988 | 2.087 | 1.996 |
| General sanity and matching layers | 4.328 | 4.468 | 4.333 | 4.387 |

The first version remeasured selected area and copied retained rings.
It took 1.582 ms for the two feature checks on CPU 17 against 1.489 ms
in that comparison. Reusing the native selection removed most of that
cost. Whole-layer review remained 1.2–3.2% slower in the final sample.
Other work ran concurrently. These measurements cannot separate
individual costs or predict performance for general curves.

Median process peak RSS matched within each final series at 16,076
and 16,404 KiB respectively. The shipped CLI grew from 46,759,472
to 46,766,984 bytes (+7,512), including 5,700 extra text bytes. The
development probe grew from 27,107,168 to 27,171,200 bytes (+64,032).
Retain the increase for the additional capability and diagnostic scope.

### HyperDRC board contours (15 December 2026)

Keep native containment and separate duplicate screening. The former
distinguishes holes, material islands and narrow exterior slivers. The
latter can now report a proved duplicate outside display range. Review
the quadratic storage for deeply nested profiles at the next release.
See the [audit](rustdoc-audit.md) for failures and coverage.

Against `48bb0389b`, matched release processes serialized the same
7,798 bytes of findings. The probe checked one rectangular board with
16 windows for nesting, 16 single-window boards against the same copper
strip for intrusion, and 16 repeated pairs for duplicates. Every window
intersection had unit area. Each group includes finding construction.
Input assembly and the final serialization are outside the group timers.

| Median elapsed ms | Seven pairs before | After | 21 pairs on CPU 17 before | After |
| --- | ---: | ---: | ---: | ---: |
| Nesting | 2.240 | 0.133 | 2.237 | 0.124 |
| Cutout clearance | 6.762 | 4.886 | 6.765 | 4.876 |
| Duplicates | 0.586 | 0.416 | 0.584 | 0.417 |

Median process peak RSS was unchanged within each series at 16,076
and 16,244 KiB respectively. Other work ran concurrently. This sample
does not measure general curve performance or peak allocation by rule.
The shipped CLI grew from 46,725,408 to 46,759,504 bytes (+34,096)
with 18,108 additional text bytes. The development probe grew from
27,294,944 to 27,367,768 bytes (+72,824). Retain that cost for the
additional cases and independent findings.

### HyperDRC electrical test records (15 December 2026)

Keep the field parser, file-specific registration and independent
diagnostics. Revisit the cost of repeated per-board registration on
large multi-board packages at the next release. See the
[audit](rustdoc-audit.md) for the corrected cases.

Compared with `5429da117` using the same release compiler, flags and
dependencies. The matched workload had 2,048 headerless records with
32 nets, 256 references, pins, explicit side and mask hints and
six-digit implied coordinates and diameters. Each process parsed once,
rendered 50 review companions from that report, then ran three complete
parse, review and serialization cycles. All 56 processes produced the
same 1,217,232 bytes of JSON containing the debug representation of the
report and the review string.

| Median | Before | After | Before on CPU 17 | After on CPU 17 |
| --- | ---: | ---: | ---: | ---: |
| Parse (ms) | 6.580 | 5.361 | 6.538 | 5.341 |
| 50 reviews (ms) | 8.702 | 5.552 | 8.740 | 5.638 |
| Three complete cycles (ms) | 38.386 | 35.029 | 39.164 | 35.536 |
| Peak RSS (KiB) | 18,932 | 18,932 | 18,984 | 18,984 |

Seven alternating pairs ran without affinity and 21 pairs on CPU 17.
Other jobs shared the machine. Peak RSS covers the whole process.
These observations do not measure fixed-column registration or bound
memory use. The shipped CLI grew from 46,692,432 to 46,724,912 bytes
(+32,480), including 18,636 additional text bytes. The development
probe grew from 10,798,632 to 10,814,584 bytes (+15,952). The added
capability justifies retaining the larger images.

### HyperDRC paired layer intersections (15 December 2026)

Keep component-local net evidence, native area filtering and complete
signed clearance neighborhoods. The [audit](rustdoc-audit.md) records
the corrected failures separately. Recheck the linked size and board
inset cost at the next coordinated release.

Compared with `a1ac0c73f` under the same release compiler and flags.
A 30 by 30 grid of unit squares at pitch five accompanied four local
one-by-half openings aligned to four unit pads. Four indexed reviews
tested exposure, mask band, legend overlap and legend clearance. The
copper pair used the four pads twice, first without IPC-D-356 and then
with four interior GND points and 100 remote VCC points. Three edge
checks compared a unit square with a centered 0.75 by 0.5 board. All
margins were one eighth. The groups ran in order with shared owners.
Each run produced nine identical findings and 5,863 bytes of JSON.

| Median | Before | After | Before on CPU 17 | After on CPU 17 |
| --- | ---: | ---: | ---: | ---: |
| Indexed reviews (ms) | 25.314 | 22.322 | 25.024 | 22.294 |
| Copper overlaps (ms) | 0.439 | 0.214 | 0.439 | 0.211 |
| Board insets (ms) | 7.225 | 7.285 | 7.216 | 7.275 |
| Peak RSS (KiB) | 35,228 | 34,932 | 34,988 | 34,964 |

Seven alternating pairs used ordinary scheduling and 21 used CPU 17
on a shared host. Times include finding construction and exclude setup
and JSON serialization. Peak RSS covers each process lifetime.
The release CLI shrank from 46,714,984 to 46,692,432 bytes. Linked
text fell from 36,000,417 to 35,998,065 bytes. The development probe
grew from 27,318,992 to 27,460,368 bytes. The sparse and copper groups
were faster on these inputs. Small changes in inset time and memory
need confirmation on an isolated host.

### HyperDRC opening dimensions, ratios and spacing (15 December 2026)

Keep native measurements and independent failures on all nine opening
checks. A negative cutoff cannot turn empty material into a qualifying
opening or copper denominator. Spacing reuses successful offsets per
source. Each neighborhood walk encloses the common radius once, and
generated report components reuse the native area decision. See the
[audit](rustdoc-audit.md) for regressions and evidence.

The release comparison against `dfc2bebfc` used the same compiler,
flags and dependencies. A sparse 30 by 30 grid at five-unit pitch
supplied unit squares. Four additional pairs of one-by-half openings
had one-eighth gaps. Four unit pads aligned with the first opening
in each pair. A separate one-by-eighth strip exercised sliver review.
Each run produced the same 45 findings and 45,810 bytes of JSON.
Seven alternating pairs used ordinary scheduling. Another 21 pairs
used CPU 17. The groups ran in order with shared inputs. Times include
finding construction. Peak RSS includes setup and serialization.

| Median | Before | After | Before on CPU 17 | After on CPU 17 |
| --- | ---: | ---: | ---: | ---: |
| Dimensions and slivers (ms) | 9.329 | 10.217 | 9.279 | 8.765 |
| Ratios and relief (ms) | 24.494 | 27.088 | 24.405 | 23.471 |
| Spacing and keepout (ms) | 155.981 | 159.118 | 155.076 | 153.532 |
| Peak RSS (KiB) | 36,016 | 35,960 | 36,200 | 36,224 |

Before sharing the radius and area decisions, the 21-pair spacing
median rose from 156.235 to 160.806 ms on CPU 17. The final pinned and
unpinned comparisons moved in opposite directions. The release CLI
grew from 46,681,336 to 46,714,928 bytes, including a linked text
increase from 35,991,093 to 36,000,417 bytes. The sparse probe grew
from 27,339,712 to 27,365,032 bytes.

A row of six openings at the same one-eighth gap exercised reuse with
two neighbors. All runs matched 16 findings and 31,798 bytes of JSON.
In seven pairs on CPU 17 median paste, mask and keepout times changed
from 163.538, 69.004 and 44.107 ms to 166.343, 78.398 and 78.401 ms.
Elapsed and process times fell sharply partway through that series.
In 21 additional pairs on the same CPU the medians changed from
92.124, 43.797 and 43.824 ms to 92.262, 43.324 and 43.372 ms.
Median peak RSS was unchanged within each series. Recheck timings
on an isolated host and revisit linked size at release. These observations
support the functional change without establishing a general speed gain.

### HyperDRC paste and mask coverage (15 December 2026)

Seven checks now subtract native material components. Joining copper
before erosion preserves interior seams. Filtering each remainder by
native area before projection allows checks beyond the display range.
The index uses outward enclosures and retains candidates with unknown
bounds. See the [audit](rustdoc-audit.md) for the separate failure
cases and local evidence.

Seven alternating release pairs against `0017a7bd0` used the same
compiler, flags and dependencies. The cover consisted of a distant
30 by 30 grid of unit squares at five-unit pitch and eight local
unit squares centered on two-by-one subjects. Each rule reported
16 remaining strips. All runs returned identical 12,630-byte JSON.
The first group measured paste and mask coverage and paste alignment.
The second used the aggregate with zero margin for overhang and mask
expansion. The third used the feature APIs with one multi-component
cover and a positive margin of one eighth. The groups ran in order
on shared inputs, so later timings include cache reuse.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Coverage and alignment (ms) | 22.260 | 20.344 |
| Zero margins (ms) | 24.250 | 10.747 |
| Positive margins (ms) | 33.442 | 25.274 |
| Probe peak RSS (KiB) | 34,660 | 34,148 |
| Development probe (bytes) | 27,282,640 | 27,247,688 |
| Release CLI (bytes) | 46,652,288 | 46,680,560 |
| CLI linked text (bytes) | 35,957,897 | 35,991,093 |

In 21 more pairs on CPU 17, median times changed from 19.443 to
19.206 ms, 22.123 to 10.069 ms and 31.715 to 24.145 ms respectively.
Median process peak RSS changed from 34,668 to 34,440 KiB. Timings
include finding construction. Peak RSS includes input construction and
serialization. Both series used a shared host. The CLI grew by 28,272
bytes. Recheck linked size and measure multi-feature erosion and dense
overlap separately at release.

### HyperDRC native stencil profiles and drill placement (15 December 2026)

Retain the native profile walk to avoid projecting unrelated copper
and paste. A report coordinate outside binary64 can no longer suppress
other apertures. Tombstone review computes each pad's coverage only
after finding a geometrically eligible pair. KiCad import retains
native via centers and pad drill offsets outside the display range.
See the [audit](rustdoc-audit.md) for regressions and archive details.

Seven alternating release pairs against `e5b176eeb` used the same
compiler, dependencies and flags. Two separate 30 by 30 fields of
unit squares at five-unit pitch supplied sparse copper and paste.
Eight additional copper pairs had equal two-by-half-unit pads three
units apart. Only the first pad in each pair carried paste, with a
quarter-unit plated drill centered on that pad. All five rules
returned eight warnings each, with identical 34,048 bytes of JSON.
Timings include finding construction. Peak RSS includes input
construction and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Area and aspect ratios (ms) | 8.058 | 7.708 |
| Windowpanes and via exposure (ms) | 62.645 | 40.024 |
| Tombstone imbalance (ms) | 10.935 | 7.814 |
| Probe peak RSS (KiB) | 48,884 | 48,508 |
| Development probe (bytes) | 27,042,336 | 27,081,944 |
| Release CLI (bytes) | 46,584,136 | 46,652,288 |
| CLI linked text (bytes) | 35,925,121 | 35,957,897 |

In 21 additional pairs on CPU 17, median times changed from 7.548
to 7.077 ms for ratios, 59.992 to 38.272 ms for windowpanes and vias,
and 9.781 to 6.463 ms for tombstone imbalance. Median peak RSS rose
from 48,744 to 48,832 KiB. The direction of the memory change varied
between series. The CLI grew by 68,152 bytes. Both series shared
the host with other work. These measurements cover ordinary sparse
inputs built directly in memory. Recheck dense and generated profiles,
import time and binary growth at release.

### HyperDRC copper connectivity and isolation (15 December 2026)

A single source can contain several disjoint copper islands. Counting
features missed those islands and could hide an unanchored zone.
Retain the cost of validating each owner and separating its material
components. Single-loop sources borrow the feature directly after
regularization. The [audit](rustdoc-audit.md) records the failures,
native drill and short decisions, and evidence location.

Against `7d299a9a1`, seven alternating release pairs used the same
compiler and dependencies. The board had 900 isolated unit pads on
one net at five-unit pitch and eight groups, each with a zone, a
coincident differential pad, a switch pad two units away and a
two-unit diameter mechanical hole centered on the zone. Connectivity
covers islands, orphaned zones and differential returns. Isolation
covers shorts and drill cuts. Power covers switch and inductor
keepouts. All 65 findings, including the 900 markers in the island
warning, matched across 41,014 bytes of JSON. Timings include finding
construction. Peak RSS includes board setup and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Connectivity (ms) | 4.468 | 5.280 |
| Isolation (ms) | 31.428 | 32.276 |
| Power (ms) | 54.542 | 42.044 |
| Probe peak RSS (KiB) | 19,216 | 19,860 |
| Development probe (bytes) | 27,379,800 | 27,525,536 |
| Release CLI (bytes) | 46,557,992 | 46,584,136 |
| CLI linked text (bytes) | 35,908,365 | 35,925,121 |

In 21 further pairs pinned to CPU 17 the medians changed from 7.932
to 9.434 ms for connectivity, 51.495 to 53.316 ms for isolation and
97.433 to 71.437 ms for power. Peak RSS rose from 19,232 to 19,940 KiB.
Both series shared the host with other work. The initial version
requested component lists even for one loop. Its seven-pair connectivity
median rose from 4.216 to 5.504 ms and RSS from 19,108 to 19,928 KiB.
The initial CLI was 46,456,240 bytes. The final CLI grew by 26,144
bytes over the base. Recheck this cost and the extra memory on crowded
boards and multiply connected zones at release. This probe exercises
ordinary single-loop sources only.

### HyperDRC copper spacing and return evidence (15 December 2026)

Retain local failure reporting and native copper selection. The earlier
checks could discard both neighbors of a failed pair, report an absent
protector after a refused comparison or project a distant input zone
before deciding whether the zone was needed. Seven spacing checks now
reuse one expansion per eligible source. See the [audit](rustdoc-audit.md)
for the failure cases and local archive reference.

Against `b1fcdf3e7`, seven alternating release pairs used the same
dependencies and compiler. The probe placed 900 remote GPIO pads on
a five-unit grid and four neighbors around each of six sources. The
signal group exercised both RF spacing rules, sensitive spacing and
mixed partition. The safety group exercised voltage, protective earth
and surge spacing. After adding 900 ground pads, the last group ran
RF fence, sensitive return, ESD return and high-speed return proximity.
All 24 findings matched byte for byte across the 11,187 bytes of JSON.
These times include finding construction. Peak RSS includes setup,
adding the ground field and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Four signal checks (ms) | 27.306 | 28.064 |
| Three safety checks (ms) | 16.586 | 17.166 |
| Four fence and return checks (ms) | 6.353 | 6.614 |
| Probe peak RSS (KiB) | 25,912 | 26,440 |
| Development probe (bytes) | 27,425,728 | 27,409,456 |
| Release CLI (bytes) | 46,635,360 | 46,557,992 |
| CLI linked text (bytes) | 35,991,353 | 35,908,365 |

Another 21 pairs on CPU 17 gave medians of 25.676 to 26.040 ms for
signal, 15.771 to 16.293 ms for safety and 6.027 to 6.052 ms for
returns. Median peak RSS rose from 25,932 to 26,452 KiB. Both series
shared the host with other work. The release CLI shrank by 77,368
bytes. Recheck indexing costs, temporary candidate storage and peak
memory on larger crowded boards at release. The probe does not
measure split-plane subtraction or edge reviews.

### HyperDRC fixture access and dense pads (15 December 2026)

Keep independent findings for separate layers, vias, drills, probe
queries and nets. On `a95359d7f` an unreportable RESET marker hid both
missing-net warnings for GND and VCC. The new CLI regression requires
all three findings and an uncertain receipt. The shared offset gateway
also validates the source and budget on zero-distance reuse.

Seven alternating release pairs on Linux used the same dependency
artifacts. Each process built 900 unit pads on a five-unit grid and
eight adjacent RESET pads, 900 probes and 450 pairs of nonplated holes.
Fixture coverage, accessibility and copper clearance emitted 8, 8 and
16 warnings. Drill review emitted eight. Local registration, escape,
mask and via spacing emitted one each. All 44 findings matched byte
for byte across the 17,314 bytes of JSON in every trial. Timings cover
the checks through finding construction. The dense group also includes
adding a single via. Peak RSS includes setup and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Three fixture checks (ms) | 10.547 | 8.756 |
| Mouse-bite review (ms) | 1.622 | 1.662 |
| Four dense-pad checks (ms) | 8.890 | 8.927 |
| Probe peak RSS (KiB) | 19,820 | 19,812 |
| Development probe (bytes) | 27,517,952 | 27,531,136 |
| Release CLI (bytes) | 46,609,400 | 46,635,360 |
| CLI linked text (bytes) | 35,975,793 | 35,991,353 |

Another 21 pairs pinned to CPU 17 gave medians of 10.864 to 8.902 ms
for fixtures, 1.629 to 1.668 ms for drills and 9.158 to 9.149 ms for
dense pads. Median peak RSS went from 19,820 to 19,828 KiB. The host
was shared during both series. Fixture review reused validated probe
radii. Drill review retained possible neighbors and was slower in
both series. The release CLI grew by 25,960 bytes. Recheck drill
cost and retained memory on large crowded rows at release. These
trials do not measure the separate zero-offset correction.

### HyperDRC assembly and registration (15 December 2026)

Keep the shared native eligibility test and shape-based scheduling.
On `63662835c` the KiCad CLI accepted a square just below 0.5 as a
fiducial, hiding a shortfall. Missing decisions could also change
tooling counts or remove independent assembly findings.

Seven paired Linux release trials used the same dependencies. Each
fresh process constructed 900 unit squares on a grid and eight touching
unit neighbors. The neighbors carried USB names for component spacing
and coating review, then lost their nets for optical review. All three
checks used a unit gap or offset and produced eight findings apiece.
The 11,740 bytes of combined JSON matched in every run. Timings include
finding construction. Peak RSS includes setup and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Component spacing (ms) | 3.256 | 3.009 |
| Coating keepout (ms) | 14.286 | 15.490 |
| Optical keepout (ms) | 12.883 | 13.226 |
| Probe peak RSS (KiB) | 18,584 | 18,640 |
| Development probe (bytes) | 27,293,240 | 27,334,848 |
| Release CLI (bytes) | 46,650,312 | 46,609,400 |
| CLI linked text (bytes) | 36,004,213 | 35,975,793 |

The release CLI shrank by 40,912 bytes. The development probe grew by
41,608 bytes. Measurements on the shared host varied. Another 21 pairs
pinned to CPU 17 gave medians of 4.494 to 4.596 ms for spacing, 22.437
to 23.069 ms for coating and 19.789 to 20.316 ms for optical review.
Peak RSS medians were 18,480 and 18,800 KiB. Pinning did not reserve
that core. Both final series showed slower keepouts. The initial series
before restoring scalar traces is also archived. Recheck keepout cost
and memory on an isolated host with sparse and dense boards at release.

### HyperDRC point spread and thermal review (15 December 2026)

Keep the shared fallible hull and rotating calipers. On `877bcce90`,
an undecided coordinate comparison could panic during sorting. A failed
thermal marker could erase neighboring warnings. Both now have regression
tests. Closed envelope filters also retain vias whose authored centers
and copper occupy different locations.

Seven paired trials used the same Linux release dependencies. Each
process measured three complete calls with a limit of one million board
units. The hardware inputs were a 30 by 30 grid and the 160 integer
points `(x, x²)` starting at zero. A single power zone covered a 20 by
20 via field. All 5,667 bytes of the three combined findings matched in
every trial. Timings include finding construction. Peak RSS includes
model setup and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Hardware grid (ms) | 2.052 | 0.948 |
| Convex hardware field (ms) | 11.036 | 0.469 |
| Thermal via field (ms) | 2.701 | 2.341 |
| Probe peak RSS (KiB) | 16,076 | 16,076 |
| Development probe (bytes) | 26,888,688 | 26,914,168 |
| Release CLI (bytes) | 46,724,176 | 46,650,312 |
| CLI linked text (bytes) | 36,085,497 | 36,004,213 |

The release CLI shrank by 73,864 bytes. The probe grew by 25,480
bytes. The host also ran builds and tests. These timings cover small
integer inputs. Check large algebraic coordinates, oversized queries
and the development binary size again at the next release.

### HyperDRC disk review and radius bounds (15 December 2026)

Keep the native disk queries and rule-specific contact decisions. On
`760bc4ada` a unit zone could yield a full disk warning above the
actual overlap threshold. An unreportable drill could erase unrelated
findings. A search radius of `1e400` could abort the CLI's underlying
checks. These inputs now have regression coverage.

Seven paired trials linked the base and revised HyperDRC libraries
against the same Linux release dependencies. Each fresh process used
900 front-layer unit squares and 120 holes, switching copper kind and
plating for the relevant checks. Each check reported 20 full squares.
All 61,991 bytes of the combined JSON matched in every trial. Timings
include finding construction. Peak RSS includes setup and serialization.

| Median or linked size | Before | After |
| --- | ---: | ---: |
| Component-hole (ms) | 79.791 | 79.992 |
| Thermal-mechanical (ms) | 78.785 | 80.628 |
| Mounting-hole copper (ms) | 132.335 | 78.841 |
| Plane clearance (ms) | 125.973 | 79.012 |
| Press-fit (ms) | 78.476 | 79.161 |
| Selective wave solder (ms) | 78.687 | 79.300 |
| Probe peak RSS (KiB) | 17,272 | 17,212 |
| Development probe (bytes) | 27,143,576 | 27,040,928 |
| Release CLI (bytes) | 46,700,680 | 46,724,176 |
| CLI linked text (bytes) | 36,065,001 | 36,085,497 |

The CLI grew by 23,496 bytes. The shared host also ran builds and
tests during measurement. These medians describe only this sparse
workload. Recheck the thermal timing, dense fallback cost and linked
growth at the next release.

### HyperDRC drill scheduling and failure reporting (15 December 2026)

Keep the native copper index and closed axis separation test. On
`5d730da3e` a large finite radius could abort clearance or gold-finger
review. An overflowing sum could also discard a unit pad contained
in a keepout. The revised checks retain candidates when a bound is
unavailable. Independent holes and pairs keep their own findings.

Seven paired Linux release trials used 900 unit front pads and 120
drills. Each check produced 20 findings. JSON for both complete sets
matched byte for byte. The table gives medians. Times cover the
checks including finding construction. Peak RSS includes board setup
and JSON serialization. Runs used fresh processes on a shared host.

| Measurement | Before | After |
| --- | ---: | ---: |
| Clearance (ms) | 80.133 | 80.486 |
| Gold-finger review (ms) | 2.167 | 2.058 |
| Probe peak RSS (KiB) | 16,916 | 17,212 |
| Development probe (bytes) | 26,984,840 | 27,047,112 |
| Shipped CLI (bytes) | 46,716,040 | 46,700,680 |
| CLI linked text (bytes) | 36,091,865 | 36,065,001 |

A first version used bucket membership alone to schedule intersection.
It took 128.033 ms for clearance compared with 78.769 ms on the base in
a separate series. Rejecting certified axis gaps avoids that work even
in a coarse cell. Revisit probe memory and dense candidate costs at
the next release. These timings cover ordinary completed reviews only.

### HyperDRC native union and rectangular outlines (15 December 2026)

Keep the strict topology checks, native rectangle proof and reduction
of overlapping rows. On `2e507c327` a diamond could hide a drill outside
the board. A rectangle now needs a hole-free four-line native boundary.
A covering rectangle also lets aggregation retain its source directly.
The panel fixture sends two contours to arrangement from 1,001 inputs
and retains each authored occurrence for reporting.

| Measurement | Before | After |
| --- | ---: | ---: |
| CPArti CLI wall time (s) | 77.594 | 27.267 |
| CPArti peak RSS (KiB) | 868,052 | 277,304 |
| HVP109A CLI wall time (s) | 46.707 | 47.457 |
| HVP109A peak RSS (KiB) | 251,956 | 255,356 |
| Shipped release CLI (bytes) | 46,733,056 | 46,716,040 |
| Linked text (bytes) | 36,094,889 | 36,091,865 |

Each observation used one fresh Linux process on a shared host. The
all-feature CLI ran the same four checks and emitted byte-identical
JSON per board, including all three HVP109A width uncertainties.
CPArti has covering rectangles on three layers. HVP109A exercises
the fallback. The separate CPArti layer construction probe took
47.467 s before and 0.501 s after. Revisit the extra rectangle tests
and temporary storage for unmergeable inputs at the next release.

### HyperDRC converter output and provenance (15 December 2026)

Keep the bounded diagnostic capture and pre-conversion source inventory.
A Linux fixture wrote 16 MiB to stderr then 16 MiB to stdout. Three
fresh development processes per revision ran the same conversion and
version probe. Compared with `4a4b6c100`, the complete debug rendering
of the returned evidence matched byte for byte. The fixture had one
stable input file and one existing output file. It measures pipe handling
and inventory work without a real board export.

| Measurement | Before | After |
| --- | ---: | ---: |
| Parent process peak RSS (KiB) | 34,632–35,192 | 2,792–2,852 |
| Elapsed time (ms) | 34.44–36.16 | 23.36–25.06 |
| Development library archive (bytes) | 93,255,670 | 93,614,854 |
| Summed object text (bytes) | 10,541,361 | 10,556,805 |
| Linked probe text (bytes) | 3,956,999 | 4,007,869 |

An extra reader thread drains stderr while the caller reads stdout.
The parent measurement includes its resident pages and excludes child
processes. The diagnostic limit leaves input file size, inventory size,
process duration and worker memory unrestricted. Revisit the thread
cost for short commands at the next coordinated release. Shipped size
and real converter throughput remain unmeasured.

### Hypercircuit pad admission and source diagnostics (15 December 2026)

Retain board and portable pad checks and the builder diagnostics.
A two-pad resistor went through authoring, semantic serialization,
reload and layer aggregation against `bae6f5979`. Both revisions produced
certified materialization, matching document and source map digests,
two lands, four process features and complete layer unions. Each build
used three development processes with one measured warm run per case.
Allocation requests include reallocations. The counts and requested
bytes were unchanged.

| Policy | Requests / bytes | Dispatch events before / after | Elapsed ms before / after |
| --- | ---: | ---: | ---: |
| STRICT | 4,812 / 643,673 | 13,164 / 13,174 | 13.39–23.51 / 13.24–13.32 |
| APPROXIMATE_512 | 4,992 / 662,393 | 15,450 / 15,460 | 14.16–24.78 / 14.06–14.17 |

The ten additional events were zero constructions for positive dimension
checks. The all-feature development rlib grew from 222,044,294 to
222,279,482 bytes. Summed object text grew from 24,865,972 to
24,889,712 bytes and linked probe text from 41,354,520 to 41,375,852.
Concurrent checks increased timing noise. These samples establish no
speedup and leave release performance, shipped size, peak memory and
large-board scaling open. Revisit repeated pattern validation at the
next coordinated release. See the [audit](rustdoc-audit.md) for scope.

### Native manufacturing profile admission (15 December 2026)

Retain strict validation before native readiness. Previously a release
could verify with a contradictory stackup. Against `e72203140`, the
two-layer via and mask check from the process image review retained the
same coverage bytes, clean status and allocation requests across two
development runs per build under STRICT and APPROXIMATE_512.

| Case | Requests / bytes in either build | Dispatch events before | After |
| --- | ---: | ---: | ---: |
| Feature-only, either policy | 2,079 / 333,849 | 10,864 | 10,897 |
| Aggregated, STRICT | 98,837 / 6,196,154 | 200,216 | 200,249 |
| Aggregated, APPROXIMATE_512 | 98,787 / 6,187,354 | 200,206 | 200,239 |

Warm elapsed times were 8.6–9.3 ms before and 8.6–10.3 ms after for
feature-only runs, 132.6–133.1 ms and 131.0–134.3 ms for aggregates.
Summed development object text grew from 10,512,620 to 10,518,150
bytes in HyperDRC and from 24,857,980 to 24,863,812 in Hypercircuit.
Linked probe text grew from 36,059,236 to 36,079,716 bytes.
These samples leave peak memory, release speed and shipped size open.
Revisit the cost of repeated admission on large check plans at the
next coordinated release. See the [audit](rustdoc-audit.md) for scope.

### Hypercircuit process image coverage (15 December 2026)

Keep the populated roles and source receipts in the native handoff.
Compare `5eb487945` with the corrected all-feature development build
on x86_64 Linux. The warmed via fixture includes materialization,
handoff, minimum mask opening, coverage serialization and drop.
Each cell gives allocation requests including reallocations and
requested bytes. Two processes per build agreed on all counts.

| Case | Before | After |
| --- | ---: | ---: |
| Feature-only, either policy | 2,076 / 333,750 | 2,079 / 333,849 |
| Aggregated, STRICT | 98,833 / 6,195,888 | 98,837 / 6,196,154 |
| Aggregated, APPROXIMATE_512 | 98,783 / 6,187,088 | 98,787 / 6,187,354 |

The aggregated cases retained their coverage bytes. Elapsed time
ranged from 142.0–144.1 ms before and 146.5–147.5 ms after across
the four runs per build. The feature-only case now reports uncertainty.
Development rlib bytes grew from 220,103,496 to 221,951,788, summed
object text from 24,755,422 to 24,855,274 and probe text from
35,800,796 to 36,058,116. Revisit map storage and repeated scans
at the next coordinated release. These samples leave peak memory,
shipped size and release performance open. The [audit](rustdoc-audit.md)
records the matched dispatch counts and fixture results.

### Hypercircuit zone fill and stackup review (15 December 2026)

Keep centered hatch strips and board-clipped radial spokes. The earlier
hatched fixture missed material and therefore measured a different workload.
One development run per build on x86_64 Linux with `geometry` gave these
elapsed times for `declarative_board_materializes_source_addressable_copper_and_drills`.

| Phase | `a462e21e3` | Corrected |
| --- | ---: | ---: |
| Materialize | 0.81 s | 2.54 s |
| Stackup | 9.41 s | 31.49 s |
| Stackup with slot | 9.53 s | 31.48 s |

A separate instrumented run took 31.43 s for the first stackup. The
rear copper drill took 0.86 s. About 27 s elapsed from the start of
rear copper extrusion through assembly return, including positioning.
Revisit triangulation and mesh validation at the next coordinated release.
Compare identical corrected profiles and preserve every represented cut.

The allocation probe used a separate two-layer via fixture. Each cell gives
requests including reallocations and requested bytes after warm-up. Two
processes per build repeated each measurement. The full case includes
materialization, aggregation, stackup, glTF serialization and drop.

| Case | `a462e21e3` | Corrected |
| --- | ---: | ---: |
| Feature-only, either policy | 1,871 / 306,441 | 1,871 / 306,441 |
| Full, STRICT | 512,777 / 39,107,162 | 509,764 / 38,988,306 |
| Full, APPROXIMATE_512 | 512,813 / 39,108,986 | 509,800 / 38,990,130 |

The development rlib grew from 103,933,496 to 104,134,562 bytes, summed
object text from 12,269,243 to 12,310,328 bytes and linked probe text
from 34,898,179 to 35,032,199 bytes. The changed layer elevations affect
scene bytes. These probes leave release performance, peak memory and
shipped size open. See the [audit](rustdoc-audit.md) for dispatch counts.

### Hypercircuit fabrication export and replay (15 December 2026)

Keep checked rounding, aggregate validation and unique inventory paths.
Recheck the cost of the ordered indexes on multilayer production boards
at the next coordinated release. The development probe exported a
two-layer board with a via, front mask and nonplated slot, verified its
inventory and dropped the package. Both builds produced matching SHA-256
digests of the manifest including payload digests in all four cases.

Each cell gives allocation requests including reallocations and requested
bytes after warm-up. Two processes per build repeated the counts. The
policy labels refer to materialization before measurement.

| Source units and policy | `a64d187ba` | Retained |
| --- | ---: | ---: |
| Millimetres, STRICT | 261,441 / 15,423,332 | 261,440 / 15,422,843 |
| Mils, STRICT | 42,063 / 2,462,481 | 42,064 / 2,462,017 |
| Millimetres, APPROXIMATE_512 | 261,401 / 15,416,292 | 261,400 / 15,415,803 |
| Mils, APPROXIMATE_512 | 42,063 / 2,462,481 | 42,064 / 2,462,017 |

On x86_64 Linux with `geometry` the development rlib grew from
103,324,500 to 103,927,264 bytes. Summed object text grew from
12,149,530 to 12,267,532 bytes and linked probe text from 32,353,983
to 32,538,443. These figures exclude DRC parsing and leave elapsed
time, peak memory and shipped size open. See the [audit](rustdoc-audit.md)
for the separate all-feature dispatch measurements.

### Hypercircuit KiCad schematic projection (15 December 2026)

Keep the coordinate conversions verified by KiCad netlists. Reconstruct
wire anchors from rounded placement and pin values, and check coincident
endpoint bindings. Sort free endpoints once by net and exact position
before assembling runs. Traverse child files using an explicit stack
and borrow the parsed trees. Recheck projection overhead and label
incidence on large books at the next coordinated release.

Two fresh development processes per build exported each fixture and
imported the resulting file or package. Counts include reallocations
and replay assertions after a warm-up. Each cell gives allocation
requests and requested bytes. The baseline produced incorrect native
connections on the rotated fixture even though its own reader could
recover the original drawing.

| Drawing | `073006107` | Retained |
| --- | ---: | ---: |
| Automatic divider | 5,328 / 292,698 | 5,085 / 290,854 |
| Rotated asymmetric pins | 1,976 / 103,887 | 2,029 / 117,863 |
| Linked sheets | 5,714 / 284,530 | 3,874 / 219,032 |
| Bent wire with 64 segments | 54,636 / 1,621,511 | 16,455 / 951,464 |

On x86_64 Linux without default features the development rlib moved
from 43,298,896 to 43,814,308 bytes, summed object text from 5,138,316
to 5,180,198 and linked probe text from 5,992,789 to 6,065,147. See
the [audit](rustdoc-audit.md) for changed dispatch counts and external
consumer checks. These measurements leave elapsed time, peak memory
and shipped sizes open.

### Hypercircuit schematic SVG (15 December 2026)

Keep one fixed decimal token per receipt and stream vertex lists into
the SVG. This avoids allocating a second copy for each coordinate.
Choose arc flags and radius from the source triple before projecting
the result. The arc case now includes additional arithmetic and a
radius receipt. Review token storage and viewport costs again with
large multipart drawings at the next coordinated release.

Two fresh development processes per build rendered each drawing again
after a warm-up. Counts include reallocations and comparison against
that build's warm-up output. Each row gives requests and requested bytes.
The drawing fixtures share one driver, one receiver and one wire before
splitting the hierarchy. The old renderer lost precision and could
select the wrong arc. These measurements compare implementation costs
across a correctness change.

| Drawing | `76de0d20c` | Retained |
| --- | ---: | ---: |
| Flat | 477 / 26,137 | 437 / 27,864 |
| Large decimal coordinate | 485 / 26,283 | 445 / 28,000 |
| Major arc | 441 / 25,187 | 443 / 28,496 |
| Two linked sheets | 804 / 57,875 | 757 / 57,959 |

On x86_64 Linux without default features the development rlib grew
from 43,188,288 to 43,296,368 bytes, summed object text from 5,127,868
to 5,137,510 and linked probe text from 4,813,841 to 4,926,838. The
[audit](rustdoc-audit.md) records the all-feature dispatch comparison.
These probes leave elapsed time, peak storage and shipped sizes unmeasured.

### Hypercircuit module mounting (15 December 2026)

Use opposite stack positions for reflected layers and classify the
rotation of an unoriented axis once per direction set. Store one rear
layer map per composition that needs it. Checking a reflected via
span visits each land because the physical stack can permute its IDs.

Two fresh processes per build gave these counts on a one-conductor
module with a placement group, line, arc, cubic and local rules.
Each case repeats composition, compares the whole result to a warm-up
and lowers each route through Hyperpath. The counts include assertions
and reallocations. Both builds use the same Hyperpath dependency with
the new error formatting.

| Occurrences | `797e0918e` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| One front | 1,104 / 127,852 | 1,078 / 126,556 |
| One rear | 1,109 / 128,324 | 1,085 / 127,100 |
| Rear and front | 1,682 / 184,771 | 1,632 / 182,251 |
| One rear at 90 degrees | 2,656 / 196,284 | 2,469 / 187,900 |

On x86_64 Linux the layout-only development rlib moved from 92,063,826
to 92,058,710 bytes, summed object text from 10,895,434 to 10,936,819
and linked probe text from 8,157,723 to 8,205,075. See the
[audit](rustdoc-audit.md) for the independent multilayer regression
cases and predicate counts. Measure deep-stack cost, peak storage
and shipped images separately before drawing broader conclusions.

### Hypercircuit LCEDA mapping 6 (15 December 2026)

Retain exact unit conversion and single decimal rounding through JSON
serialization. The slotted pad and rotated pin fixture uses the new
editor identifiers. Each build reads its own archive, which grew from
13,035 to 13,040 bytes. Both fresh development processes per build
gave the same counts, including reallocations and assertions after setup.

| Completed operation | `069a437fe` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Repeat export and compare bytes | 3,762 / 320,035 | 3,235 / 291,653 |
| Apply PCB records | 3,204 / 235,042 | 3,211 / 235,097 |
| Apply schematic records | 1,610 / 134,468 | 1,617 / 134,523 |
| Import both views, export and replay | 13,414 / 1,060,103 | 12,915 / 1,031,941 |

The x86_64 Linux development rlib grew from 197,452,672 to 200,257,462
bytes, summed object text from 22,141,023 to 22,474,065 and linked
probe text from 32,182,257 to 32,565,205. Revisit raw field encoding
and generic writer instantiations with deployed size and large-board
peak memory measurements. The [audit](rustdoc-audit.md) records the
dispatch comparison. This fixture excludes geometry-only migration
and gives no runtime estimate.

### Hypercircuit LCEDA mapping 5 (15 December 2026)

Keep complete stored ZIP checks, exact input tokens, conductor identity
and placed wire endpoints. Import borrows member payloads. Checking
decoded keys and retaining raw scalar tokens require additional allocations.
On the slotted pad and rotated pin fixture, two fresh
development processes per revision agreed on the following counts.

| Completed operation | `7125de2cb` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Repeat export and compare bytes | 3,761 / 319,097 | 3,762 / 320,035 |
| Apply PCB records | 3,132 / 247,008 | 3,204 / 235,042 |
| Apply schematic records | 1,547 / 146,956 | 1,610 / 134,468 |
| Import both views, export and replay | 13,143 / 1,108,073 | 13,414 / 1,060,103 |

Counts include reallocations and assertions, excluding initial fixture
and archive construction. The fixture grew from 13,008 to 13,035 bytes
with the explicit land selection and corrected pin. On x86_64 Linux
the development rlib went from 197,544,356 to 197,441,888 bytes,
summed object text from 22,093,031 to 22,138,746 and linked probe text
from 32,096,837 to 32,182,001. Measure peak memory on large archives
and deployed binary size separately. See the [audit](rustdoc-audit.md)
for the probes and dispatch traces.

### Hypercircuit KiCad footprint coordinates (15 December 2026)

Keep the explicit conversions between native placements and KiCad's
side-adjusted offsets and board-relative pad angles. Preserve the
native scalar display in the export receipt. The edit and reimport
probe now converts the pad angle at each file boundary.

| Completed fixture | `84da2ed4a` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Board export | 895 / 53,185 | 895 / 53,186 |
| Edit and reimport | 5,348 / 272,662 | 5,356 / 273,288 |
| Stackup and rule replay | 6,051 / 318,268 | 6,051 / 318,278 |
| Composite class import | 3,169 / 178,712 | 3,169 / 178,717 |

Two fresh development processes per revision agreed on allocations,
including reallocations, setup and checks. On x86_64 Linux the standalone
rlib went from 92,030,180 to 92,016,782 bytes. Summed object text went
from 10,896,015 to 10,896,596 and linked probe text from 31,282,797
to 31,285,181. The six Easyduino imports require fewer distinct patterns
when differently rotated instances recover identical local definitions.
Measure large libraries, peak memory and deployed size separately before
release. See the [audit](rustdoc-audit.md) for the matched probes.

### Hypercircuit rear copper placement (15 December 2026)

Keep stack-order reflection and explicit failure on absent local conductors.
The lookup scans conductors without building a per-placement map. The
four layout probes below made identical allocation requests and produced
identical dispatch traces before (`49b851102`) and after this change.

| Completed fixture | Requests | Requested bytes | Dispatch events |
| --- | ---: | ---: | ---: |
| Board export | 895 | 53,185 | 404 |
| Edit and reimport | 5,348 | 272,662 | 1,463 |
| Stackup and rule replay | 6,051 | 318,268 | 1,576 |
| Composite class import | 3,169 | 178,712 | 927 |

Two fresh development processes per revision agreed on allocations,
including reallocations, fixture setup and checks on x86_64 Linux.
Standalone rlib bytes went from 92,026,854 to 92,022,276, summed object
text from 10,893,024 to 10,894,341 and linked probe text from 31,276,557
to 31,282,477. These probes exercise existing board workflows. Measure
large stacks with many rear placements and deployed size at release.
See the [audit](rustdoc-audit.md) for separate rear-layer regressions.

### KiCad copper selection and export diagnostics (15 December 2026)

Keep unique copper declarations, checked feature references, selected
drilled lands and typed failure evidence. Both sidecars now consume one
resolved net-class list. Review-board output reports name changes and
policy omissions even when no custom rule can express the constraint.

| Completed Hypercircuit fixture | `32db95a52` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Board export | 895 / 53,233 | 895 / 53,185 |
| Edit and reimport | 5,364 / 273,364 | 5,348 / 272,662 |
| Stackup and rule replay | 6,087 / 321,062 | 6,051 / 318,268 |
| Composite class import | 3,187 / 180,109 | 3,169 / 178,712 |

Two fresh development processes on each side agreed with matched layout
dependencies on x86_64 Linux. Counts include fixture setup, checks and
reallocations. Standalone rlib bytes changed from 92,065,158 to
92,021,510 and summed object text from 10,892,445 to 10,891,344.
Linked probe text grew from 31,253,261 to 31,276,301 bytes. The
inline import report, export report and export error remained 824,
168 and 48 bytes respectively. These measurements cover the four
development probes only. Recheck deployed size, large layer maps,
overlapping HyperDRC masks and repeated placements at release.
See the [audit](rustdoc-audit.md) for replay inputs.

### KiCad connection identity and shared syntax reader (15 December 2026)

Keep checked net identity, logical pad numbering and a reader which
builds lists directly. An intermediate version moved text out of a
token vector and distinguished quoted names. On this host that widened
each token from 24 to 32 bytes. The three import workloads requested
370,836, 426,278 and 245,229 bytes with that version. Removing the
token vector reduced both requests and total requested bytes on those
workloads. Export alone requested 32 more bytes than the baseline.

| Completed fixture | `5c6ca7db9` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Board export | 895 / 53,201 | 895 / 53,233 |
| Edit and reimport | 5,932 / 348,949 | 5,364 / 273,364 |
| Stackup and rule replay | 6,697 / 402,703 | 6,087 / 321,062 |
| Composite class import | 3,485 / 230,217 | 3,187 / 180,109 |

Two fresh processes per revision gave the same counts with matched
layout dependencies and flags on x86_64 Linux, rustc 1.100.0. Counts
include setup, checks and reallocations. The standalone development
rlib grew from 91,584,686 to 92,060,894 bytes, summed object text
from 10,813,392 to 10,890,709 bytes and probe text from 31,163,001
to 31,252,941 bytes. Inline export error size grew from 40 to 48
bytes. Import and export reports remained 824 and 168 bytes.
These samples do not establish peak memory, timing or deployed size.
Recheck nested input, heavy pin sharing and large layer counts at the
next coordinated release. See the [audit](rustdoc-audit.md) for the
command and sample record.

### Checked KiCad decimal output and project import (15 December 2026)

Keep direct fixed-point rounding, original project number tokens and
duplicate-key rejection. Hyperreal reuses its certified enclosure search.
A checked u128 scale and product handle small operands. Wider inputs
use arbitrary-precision division. On the four fixtures below, always
using the wide path took 1,509, 7,060, 7,925 and 4,159 allocation or
reallocation requests. Keep the word path for its lower cost.

Two fresh processes per revision ran the same completed fixtures on
x86_64 Linux with rustc 1.100.0 and matched layout dependencies.
Counts include setup, checks and requested bytes. Separate all-feature
runs compared dispatch rows. Only rational retained-facts non-dyadic
hits changed, disappearing from the last three cases after removing
binary floating conversion. These probes exercise ordinary inputs
with preserved outputs. The precision failures have separate tests.

| Fixture | `79eadfca7` requests / bytes | Retained requests / bytes | Dispatch events |
| --- | ---: | ---: | ---: |
| Board export | 960 / 53,962 | 895 / 53,201 | 404 → 404 |
| Edit and reimport | 6,052 / 350,351 | 5,932 / 348,949 | 1,465 → 1,463 |
| Stackup and rule replay | 6,925 / 417,971 | 6,697 / 402,703 | 1,583 → 1,576 |
| Composite class import | 3,616 / 239,324 | 3,485 / 230,217 | 933 → 927 |

Standalone development Hypercircuit rlib bytes rose from 90,634,616
to 91,579,902 and summed object text from 10,751,530 to 10,811,797.
Probe text rose from 31,098,081 to 31,162,745 bytes. Import and export
reports stayed at 824 and 168 inline bytes. The export error stayed at
40 bytes. These probes used the same updated Hyperreal dependency on
both sides. They measure neither dependency build cost nor peak memory,
elapsed time or shipped binary size. Revisit large project trees and
high precision output at the next coordinated release. See the
[project audit](rustdoc-audit.md) for the raw evidence.

### Hypercircuit KiCad outline admission (15 December 2026)

Keep the explicit chain failures and strict sweep check. Endpoints alone
can give a two-arc exterior zero polygonal area. For mixed outlines the
importer now compares actual minimum X values. Junction detection scans
the remaining edges even after the first match. Revisit the quadratic
scan on large unordered boards, preserving exact endpoint equality.

Two fresh processes per revision ran the same completed fixtures with
`interchange` on x86_64 Linux, rustc 1.100.0. Counts include setup,
assertions, allocation and reallocation requests and requested bytes.
The last column gives all-feature dispatch events before and after.

| Fixture | `8e4019a6c` requests / bytes | Retained requests / bytes | Dispatch events |
| --- | ---: | ---: | ---: |
| Rectangle edit and reimport | 1,736 / 106,626 | 1,740 / 106,764 | 578 → 578 |
| Placed rear rectangle | 928 / 58,049 | 928 / 58,049 | 630 → 630 |
| Rejected rectangle cases | 1,403 / 83,854 | 1,403 / 83,854 | 516 → 516 |
| Short arc inside rectangle | 706 / 45,931 | 730 / 47,639 | 670 → 710 |

Only the short arc changed dispatch rows. Its supporting circle extends
past the board. The added predicates exclude the western extremum from
the selected sweep. Development rlib bytes grew from 128,061,354 to
128,100,700 and summed object text from 21,418,824 to 21,426,907.
Probe text grew from 31,493,081 to 31,534,517 bytes. Inline report,
error and omission sizes stayed at 824, 56 and 72 bytes. Failures can
now retain the validators' existing vectors. These observations do
not measure peak memory, elapsed time or shipped sizes. See the
[KiCad import audit](rustdoc-audit.md) for raw evidence.

### Hypercircuit editor replay and placement checks (15 December 2026)

Keep history validation at both deserialization boundaries and check
the positions driven by changed anchors. Direct deserialization now
checks the semantic document. Board attachment now resolves placement
constraints. These two paths consume additional exact comparisons.

Two fresh processes per revision ran all six completed fixtures with
`interchange` on x86_64 Linux, rustc 1.100.0. Counts include setup,
assertions, allocation and reallocation requests and requested bytes.
The last column gives all-feature dispatch totals before and after.

| Fixture | `5b28b8e22` requests / bytes | Retained requests / bytes | Dispatch events |
| --- | ---: | ---: | ---: |
| Route undo, save and redo | 2,433 / 399,325 | 2,449 / 399,437 | 554 / 554 |
| Structural copper | 920 / 150,588 | 920 / 150,588 | 337 / 337 |
| Structural placement | 1,649 / 222,232 | 1,649 / 222,232 | 706 / 706 |
| Board attachment and replay | 1,273 / 215,841 | 1,378 / 232,515 | 350 / 383 |
| Concurrent field edits | 515 / 70,981 | 515 / 70,981 | 280 / 280 |
| Branch, compact and reload through both readers | 19,316 / 3,554,208 | 20,380 / 3,609,796 | 2,642 / 2,730 |

The four unchanged totals have identical dispatch rows. The two increases
cover borrowed dyadic comparisons and structural sign and fact queries.
The development rlib grew from 127,765,220 to 128,061,354 bytes and
summed object text from 21,365,477 to 21,418,824 bytes. Probe text grew
from 44,603,873 to 44,672,145 bytes. The inline sizes of `DesignHistory`,
`EditAddress` and `EditReplayReport` stayed at 2,496, 32 and 88 bytes.
These samples do not measure timing, peak memory or shipped artifact size.
Revisit identity cloning on long histories and lookups along large relative
placement chains. See [the editor audit](rustdoc-audit.md) for raw evidence.

### Hypercircuit native validation evidence (15 December 2026)

Keep the first failing validator's findings, event positions and scheduling
failure, and refuse to discard arc qualification. Semantic, edit and history
errors grew from 32, 48 and 48 inline bytes to 48, 56 and 56 respectively.
Preserving historical symbol geometry may store each distinct drawing in
each retained layout. The loader buffers the document and has no aggregate
work or memory budget.

Two fresh processes per build ran the same interchange fixtures on x86_64
Linux with rustc 1.100.0. Development counts include setup, assertions,
allocations and reallocations. Bytes are requested sizes. The all-feature
builds also agreed on every recorded dispatch row for these fixtures.

| Fixture | `31c124ba4` requests / bytes | Retained requests / bytes | Dispatch events |
| --- | ---: | ---: | ---: |
| Semantic round trip | 863 / 145,700 | 863 / 145,700 | 240 |
| v8 migration | 2,359 / 320,318 | 2,359 / 320,318 | 354 |
| v19 symbol promotion | 798 / 93,722 | 800 / 93,833 | 14 |
| Authored event trace | 950 / 164,235 | 950 / 164,235 | 243 |
| Mixed board and route spans, including a bad radius | 13,755 / 2,514,764 | 13,747 / 2,508,620 | 3,035 |
| New history round trip | 869 / 148,237 | 869 / 148,237 | 242 |

Development rlib bytes fell from 127,902,004 to 127,765,220. Summed object
text rose from 21,364,682 to 21,365,477 bytes. Probe text rose from
39,421,321 to 39,431,197 bytes. The samples do not establish peak memory,
timing or shipped size. Revisit drawing sharing on long histories with
many layouts. See the native replay entry in [the audit](rustdoc-audit.md)
for the probes and source revisions.

### Hypercircuit electrical evidence (15 December 2026)

Keep local validation and occurrence-specific regulator identities.
The local checks now retain graph failures. The hierarchy path reuses
validation performed during flattening. It borrows endpoint identifiers
until reporting findings and sorts sources only for reported conflicts.
`SupplySource` grew from 96 to 152 inline bytes. `ErcIssue` stayed at 56
and `CopperTraceErcIssue` at 272.

Two fresh processes per revision ran identical default development
fixtures including setup and assertions on x86_64 Linux, rustc 1.100.0.
Counts include reallocation requests and their requested sizes.

| Fixture | `68d8f647a` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Local driver conflict | 76 / 5,645 | 87 / 7,641 |
| Local power input and source | 50 / 3,995 | 66 / 6,873 |
| Local severity overrides | 71 / 5,832 | 101 / 10,815 |
| Global supply source counts | 571 / 64,685 | 507 / 53,726 |
| Required role interface | 90 / 10,572 | 71 / 7,600 |
| Root aliases sharing a source | 219 / 24,076 | 189 / 19,860 |

The development library archive grew by 456,252 bytes, summed object
text by 66,206 and probe text by 77,208. These figures include the
accompanying documentation and diagnostics. No timing, peak memory or
shipped binary claim. At release review measure repeated checks on large
unchanged graphs and allocation of deep regulator paths. The local archive
holds samples and commands in `docs/evidence/2026-12-15-hypercircuit-erc`.

### Hypercircuit hierarchy and connection identity (15 December 2026)

Keep the root alias map, collision checks and explicit traversal stacks.
They prevent accidental connections, preserve the source of a terminal
and permit deep acyclic graphs without one call frame per scope. The
builder moves pending child instances and completed maps. The hierarchy
report grew from 344 to 368 inline bytes and the error from 32 to 40.
The bundle error stayed at 120 bytes with boxed local diagnostics.

Two fresh processes per revision ran the same default development
fixtures and assertions on x86_64 Linux with rustc 1.100.0. Counts
include setup, flattening, and the downstream checks in each fixture.

| Fixture | `5d5741818` requests / bytes | Retained requests / bytes |
| --- | ---: | ---: |
| Two loads and MNA assembly | 465 / 42,184 | 434 / 41,240 |
| Default and overridden parameters through solve and replay | 704 / 42,085 | 668 / 41,102 |
| Forwarded resistance through a wrapper | 510 / 34,257 | 478 / 33,490 |
| Two ground aliases joined by intent | 133 / 13,832 | 109 / 10,915 |

The library archive grew by 615,392 bytes, summed object text by
118,878 bytes and development probe text by 148,360 bytes. The comparison
includes the accompanying intent, validation and diagnostic changes.
No timing, peak memory or shipped binary claim. At release review, measure
wide repeated definitions and retained full paths in deep graphs. Commands
and samples are in `docs/evidence/2026-12-15-hypercircuit-hierarchy` in
the local archive.

### Hypercircuit DC evidence for small-signal AC (15 December 2026)

Keep the solver-issued acceptance record. A converged report now retains
the candidate, unknown order, nonlinear laws, linear stamps, tolerances,
iteration count and exact-zero qualification for AC reuse. The new tests
reject stale equations, edited public candidates and relabeled iteration
limits. Removing the record would leave public flags as evidence.

Two fresh default dev processes per revision checked the same successful
fixtures on x86_64 Linux with rustc 1.100.0. Counts include fixture
construction, Newton, promotion, the requested sweep and assertions
where applicable. The initial implementation cloned more solver state
and kept the accepted device laws in maps. The retained version uses
sorted slices, moves intermediate candidates and checks DC stamps once
per immutable sweep.

| Fixture | Baseline requests / bytes | Initial requests / bytes | Retained requests / bytes |
| --- | ---: | ---: | ---: |
| Linear RC, two frequencies | 282 / 26,932 | 282 / 26,932 | 282 / 26,932 |
| Common-source MOSFET, two frequencies | 1,023 / 131,506 | 1,152 / 144,257 | 1,058 / 134,918 |
| Shockley, one frequency | 4,067 / 233,404 | 4,127 / 240,284 | 4,094 / 236,365 |

Relative to `12a754b15`, the two Newton report types and the AC point
each grew by eight inline bytes. The library archive grew by 439,522
bytes, summed object text by 80,149 bytes and development probe text by
89,988 bytes. The size comparison includes the accompanying admission
and diagnostic changes. No peak memory, timing or shipped-size claim.
At release review, check longer transient histories where each accepted
endpoint retains its own equations. Evidence and commands are under
`docs/evidence/2026-12-15-hypercircuit-ac-bias` in the local archive.

### Hyperphysics streaming native mass integration (13 December 2026)

Retain one-facet-at-a-time integration on a native mass cache miss. An
index-only pass preserves the existing invalid-input precedence. The
oriented facet list and native mesh share one moment accumulator. Recheck
the extra index traversal if the native carrier gains reusable index facts.

Compared release builds against `6aaa96621` using the Hyperphysics
`perf_atlas` example with `--quick --resources --filter 'mass properties
(Hypermesh, cached)'`. Both builds completed 21 matching points on Linux
x86-64. At 23,232 triangles the integer-lattice case's measured peak
heap growth fell from 14,163,064 to 7,288 bytes. The rational case at that
size fell from 14,158,608 to 2,832 bytes. Retained heap deltas and reported
output shapes agreed on every completed point. Both builds hit the
single-call ceiling on the 49,152-triangle integer case. These are
operation-local heap deltas with source geometry already prepared.
The release example binaries were 5,046,384 and 5,059,136 bytes respectively.
They are development artifacts. Shipped binary size and repeatable timing
differences were outside this measurement.

### Hyperbrep grouped face partition records (13 December 2026)

Retain the shared edit record for each closed loop and boundary bridge cycle.
All members of a group have the same descendant faces and edge list. Each
member keeps its own input position and attachment evidence. The public
member accessor uses the position recorded during assembly.

On a 12-by-8 planar face with two 2-by-2 holes, compared a three-piece
triangular loop and three bridges joining the outer wire through both
holes. On `cc3ae6182`, each edit retained three separately allocated
three-edge arrays. Each now retains one. Both revisions produced
byte-identical native JSON for each fixture, including after validated
reload. This counts the distinct edge arrays in the live result. Overall
heap use, timing and binary size were outside the measurement. Recheck
sharing when changing per-trace topology or wire compaction.

### Hyperreal power-of-two rational weights (13 December 2026)

Retain the exact binary-scale flag from the rational magnitude comparison.
For a power-of-two weight the three-term sum can shift the coefficient’s
unsigned magnitude and restore the product sign. This preserves truncation
toward zero and avoids materializing a signed copy of the weight numerator.

The optimized `out_of_range_rational_weight_contributes_to_the_sum`
fixture constructs the weight 2^(2³¹), consumes its product with a small
coefficient and requires an integer sample of one at grid 16. Once the
wide exponent fix admitted this workload, general rational scaling reached
1,315,556 KiB peak child RSS. The shift implementation reached 267,448 KiB
on the same host with the same expected result. Each figure is from one
invocation of the prebuilt Cargo test. Recheck this fixture if rational
storage or weighted-sum scaling changes. Ordinary-weight performance and
shipped binary size were outside this measurement.

### Signed voxel chunks in the VTM viewer (12 December 2026)

The viewer previously skipped occupied chunks outside its nonnegative local
frame. The model now selects tiles from occupied signed keys and meshes
neighbors across tile boundaries. An ordered set stores one origin per
occupied tile. Local-frame callers can still stream their tile origins.
Both paths use the same occupancy masks and face extraction.

A Linux release probe used a four-by-two-by-three chunk frame at depth six,
with asymmetric cleared cells and five requested resolutions. The baseline
viewer mesher at `dc7751da8`, the current local traversal and the signed
model produced identical 72,840 bytes of positions, normals and indices.
The extreme-address fixture visits two occupied tiles even when their
chunk coordinates span the full signed 32-bit range. Positions in the
display mesh retain binary32 precision. Reconsider the temporary ordered
set if dense models show a measured tile-scheduling cost.

### Hyperspatial shared receipt inspection (12 December 2026)

Retain the depth-first ancestry iterator and indexed debug representation.
They preserve independent observations and repeated parent roles. On
`159316841`, ten rounds of using the same receipt in both parent positions
expanded a graph of 13 nodes into 4,095 visits. An absent-source lookup now
visits 13 nodes. Formatting the full graph emits 1,495 bytes, down from
568,220. A single observation formats to 167 bytes, down from 171.

The native optimized probe constructed the graph before measurement and
materialized and dropped the full diagnostic string on each call. The
repository allocation-window counter measured peak requested live bytes.
Time is the mean of 100 separate warmed calls with counting disabled.

| Fixture and operation | Previous ns/call | Current ns/call | Previous peak bytes | Current peak bytes |
| --- | ---: | ---: | ---: | ---: |
| One observation, absent input | 4 | 14 | 0 | 0 |
| Shared history, absent input | 17,199 | 1,076 | 0 | 416 |
| One observation, full debug string | 743 | 814 | 256 | 372 |
| Shared history, full debug string | 1,869,581 | 8,059 | 1,048,576 | 2,464 |

These fixtures contain no local scalar decisions. Revisit allocation and
formatting cost for wide histories and large decision payloads at release.
On this native build, production evidence source grew by 71 lines. The
all-feature development replay executable grew by 11,744 file bytes,
4,776 GNU size text bytes and 774 statically disassembled instructions.
No shipped image or dynamic instruction count was measured. Construction
and scalar dispatch are outside the traversal and formatting measurements.


### Hypersdf native box, cylinder and capsule gradients (12 December 2026)

Retain the four point rules and the shared box projection, face residuals
and cylinder residuals. At `30a8ec59e` none of these queries produced a vector.
At (3,4,5) the classification benchmark checks certification and all three
components of each returned report. The two box fixtures select the positive
z face, the cylinder selects its positive cap and the capsule returns (6,8,0).
Native optimized Criterion intervals were 899.7–900.3 ns for the box, 1.058–1.062 µs for the rounded box, 769–778 ns for
the cylinder and 924–935 ns for the capsule. Each had 20 samples, 250 ms
warm-up and a one-second measurement window during concurrent builds.
These timings measure newly completed queries. Peak allocation, linked size
and relative cost on symbolic workloads remain unmeasured. Revisit when the
scalar absolute-value representation or strict branch scheduler changes.

### STEP missing-reference provenance (12 December 2026)

Retain the borrowed syntax token through typed lookup. After an absent ID
lookup the decoder finds the token’s owning record by binary search over
source-ordered entity spans. The previous search could visit unrelated
references and return the wrong byte position. Deferred loop resolution
retains one pointer per edge target in its ordering buffer.

Compared with `d174278a6`, the optimized native advanced-import benchmark
matched all five serialized model digests and all six allocation-call and
requested-byte totals. Across 100 imports of the box with pcurves, both
versions requested 82,855,500 bytes in 298,700 allocation calls. The
alternate-sense refusal matched across 1,000 iterations. These counters
measure cumulative requests. Peak memory, linked size and isolated timing
deltas were unmeasured. Revisit if the Part 21 syntax arena or loop ordering
storage changes.

### STEP writer rational width admission (12 December 2026)

Retain the borrowed width check before decimal and direction encoding.
At `5bf219519`, reading canonical parts could perform a reduction before
testing the allowance and let a 98-bit component through a 97-bit limit.
Both writers now refuse the original components even after a cached reduction.
With 98 bits, the generated scale produces the same representation identifier
and bytes as the integer 3 and reimports with the expected volume and face.

On the optimized native export workload a 2,965-byte box took 69.5 µs per
iteration over 1,000 iterations and the 63,172-byte, 32-body selection took
2.00 ms over 30 iterations. Both include full output materialization.
Relative timing, peak memory and linked-size deltas were unmeasured.
Reassess the cost if the scalar storage or the writer admission policy changes.

### Native torus point gradients (11 December 2026)

Retain the Hypersdf quartic derivative. The native point query at `54c5c1ca7`
returned Unsupported for an admitted regular torus and for the degenerate
center circle. The Z-axis benchmark fixes squared radii (25,4) and point
(3,4,5). Each iteration constructs the report and checks certification and
all three derivative components (252,336,1420). Optimized Criterion sampled
1.0612–1.0618 µs with 20 samples, a one-second measurement window and
250 ms warm-up during concurrent builds. This is the cost of the newly
completed query. Allocation and linked-size deltas were unmeasured.
Revisit alongside the remaining piecewise primitive derivatives.

### Hypersdf affine and unary point derivatives (11 December 2026)

Retain exact gradient transport through a stored inverse frame and the four
unary chain rules. On `956e08098` the sheared sphere and regular unary
fixtures returned no gradient. The sheared plane now supplies four exact
Hermite terms to its dual contour cell. These are gains in completed work.

In the optimized native `classification` benchmark, the coordinate swap
at (3,4,5) took 4.94–4.96 µs and the positive square root of x² at that
point took 1.3065–1.3071 µs (Criterion estimates, 20 samples, one second of
measurement after 250 ms of warm-up). Each iteration constructs the full
point report and checks its certification and vector. This run shared the
machine with other builds. Memory, linked size and a relative speed change
were unmeasured. Revisit the costs with the next differential capability.

### Closed-edge check after a terminal sample sign (11 December 2026)

Retain a local indication of sign certainty in each Surface Nets sample
row. Certified opposite membership proves the raw zero lies on the edge.
Only edges incident to a qualified sign need another predicate. The four
membership states occupy the same one-byte row as the previous Boolean on
the tested native target. The existing sign table owns those rows.

Compared against `482bfc4d6` on positive unit grids of 17³ samples under
both policies. With x, y and z ranging from −8 to 8, the scalar fields were
3x−5 and 4(x²+y²+z²)−101. Both revisions emitted identical exact coordinate
and triangle rows, certified receipts and sampled provenance. The plane had
256 positions and 450 triangles, the sphere 488 and 972. Each timing sums
five complete extractions after one warm-up. Nine paired release observations
alternated revision order on one x86_64 core. Fixture comparisons ran
outside the timer.

| Field | Policy | Parent median (ms) | Updated median (ms) |
| --- | --- | ---: | ---: |
| Plane | STRICT | 12.963 | 12.378 |
| Plane | APPROXIMATE_512 | 12.895 | 12.450 |
| Sphere | STRICT | 31.567 | 31.163 |
| Sphere | APPROXIMATE_512 | 30.991 | 30.418 |

These timings cover the certified-sign path. A terminal sign can require
closed-interval comparisons and their scalar refinement before the next
cell mean can be emitted.

### Surface Nets placement and table reservations (11 December 2026)

Retain the signed world-orientation check, typed table reservations and
direct vector mean of cell crossings. The parent could publish a closed,
inward-facing cube when one sampling axis descended. The modeling fixture
now checks the exact signed contribution of all twelve faces. The mean
consumes the same crossings in the same order. Using vector rows directly
removes the centroid helper’s intermediate per-cell vector allocation.

Compared x86_64 release extraction with `435ba2c9b` on positive, unit-spaced
17³ grids for the plane 3x − 5 and the field 4(x² + y² + z²) − 101.
Seven alternating core-pinned observations per revision each completed
three standalone extractions. The checks include the receipt, active-cell
count and sampled-source evidence, all plane coordinates and triangle
normals, or indexed closure for the sphere fixture. All serialized exact
coordinates and triangle rows matched across revisions under both policies.
The plane emitted 256 vertices and 450 triangles, the sphere 488 and 972.

| Workload | Policy | Parent / updated median (ms) | Parent / updated fresh allocations | Parent / updated resizes | Parent / updated peak additional bytes |
| --- | --- | ---: | ---: | ---: | ---: |
| Plane | STRICT | 8.848 / 8.741 | 4,728 / 3,960 | 87 / 57 | 139,672 / 136,393 |
| Plane | APPROXIMATE_512 | 8.860 / 8.744 | 4,728 / 3,960 | 87 / 57 | 139,672 / 136,393 |
| Sphere | STRICT | 21.773 / 21.598 | 26,558 / 25,094 | 96 / 66 | 520,368 / 517,089 |
| Sphere | APPROXIMATE_512 | 21.822 / 21.588 | 26,558 / 25,094 | 96 / 66 | 520,368 / 517,089 |

Requested live bytes after the three outputs were dropped matched the
parent (zero incremental bytes on the plane, 43,216 on the sphere).
The figures include fixture checks. Recheck both fields at the next
coordinated release.

### Horizontal section storage and translated crossings (11 December 2026)

Retain fallible growth for section tables and the plane-relative reciprocal
fallback. A triangle straddling π by e·2⁻¹⁵³⁶ now completes under both
policies with a certified exact midpoint. A one-third crossing also
survives conversion to a directed planar wire.

Compared the x86_64 release build with `47d259899` on 64 disjoint
square contours, with and without an attached open edge per square. Each
observation materialized 20 sections and checked every directed segment,
source triangle, exact endpoint, cycle, wire and local certainty. Seven
alternating observations per revision were pinned to one core. Reported
times include those checks. Fresh allocations, resizes and peak live bytes
above the prepared-input baseline matched across revisions and policies.
Both workloads returned to their starting requested byte count.

| Workload | Policy | Parent median (ms) | Updated median (ms) | Fresh allocations | Resizes | Peak additional bytes |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Squares | STRICT | 19.873 | 19.730 | 47,640 | 1,600 | 267,596 |
| Squares | APPROXIMATE_512 | 19.846 | 19.700 | 47,640 | 1,600 | 267,596 |
| Squares with wires | STRICT | 26.183 | 25.924 | 60,460 | 3,020 | 427,596 |
| Squares with wires | APPROXIMATE_512 | 26.216 | 25.958 | 60,460 | 3,020 | 427,596 |

These runs measure on-plane edges. The translated crossing has a separate
completion regression. Recheck both shapes at the next coordinated release.

### Mesh point retry and branched sections (11 December 2026)

Retain the point-index rollback and fallible closure tables for retry after
storage refusal. Retain the directed walk that preserves a filled section
when an attached open branch ends. The 6,144-triangle release box union
matched `4cea6261e` in every heap-probe counter under both policies, with
20 vertices, 36 triangles and certified results in both input modes.
Incremental peaks were 11,989,508 bytes with primed views and 12,688,812
bytes with raw views.

A separate x86_64 release probe built 64 disjoint square pyramid sides and
sliced through their base vertices. Every run checked the 256 directed
segments, original triangle indices, exact endpoints, 64 closed cycles,
empty remaining outputs and certified receipt. Times below are median
milliseconds for 25 complete sections over seven alternating, core-pinned
observations per revision. The radical fixture translated every x coordinate
by the same exact square root of two. These observations cover closed cycles
without branches. Recheck section costs on the mixed open and closed case at
the next coordinated release.

| Coordinates | Policy | Parent (ms) | Updated (ms) |
| --- | --- | ---: | ---: |
| Integer | STRICT | 20.994 | 21.158 |
| Integer | APPROXIMATE_512 | 20.994 | 21.121 |
| Translated | STRICT | 29.104 | 30.127 |
| Translated | APPROXIMATE_512 | 29.420 | 30.099 |

### Polygon-soup reservations (11 December 2026)

Retain fallible storage preparation for source polygons, operand facts,
vertex marks and winding transitions. On a 32-bit target, repeated views
can exceed the combined polygon storage limit with small input buffers.
The public Boolean and standalone soup tests cover this case. Native
fault injection exercises an addressable refusal and retry at each table.

Compared with `f79a38cad`, the release heap probe produced the same
certified 20 vertices and 36 triangles on the 6,144-triangle box union
with both policies. All reported allocator counters matched. With primed
native views the Boolean made 80,425 fresh allocations and peaked
11,989,508 requested bytes above its input baseline. With raw views the
figures were 99,601 and 12,688,812 bytes. These x86_64 Linux observations
cover the measured Boolean interval. Recheck both ownership modes at
the next coordinated release.

### GPU output reservations (11 December 2026)

Retain lower-bound sizing for automatic exact triangle streams and fallible
reservations for required exact, split and interleaved output tables.
Compared with `646d44cf3` on x86_64 Linux, an iterator yielding one
triangle with upper hint 16,128 retained four slots in each vector, down
from 48,384. Combined inline capacity dropped from 14,128,128 bytes to
1,168 bytes for 288-byte exact vertices and four-byte indices. The three
initialized rows were identical. Both versions used a 40-byte GPU error type.

In nine alternating pinned-core release runs on 16,128 triangles, median
time for 16 exact materializations was 158.1 ms before and 157.2 ms after.
Eight pairs of binary32 split and interleaved projections took 169.6 ms
before and 163.1 ms after. These measurements include constructing and
dropping owned outputs. Recheck loose-hint capacity, typed allocation
failure, and ordinary output cost at the next coordinated release.

### Hypermesh surface cell compaction (11 December 2026)

Retain in-place labeling of the cell forest. Union keeps the smaller root,
so a forward scan reads the final cell ID directly from each nonroot's
parent. It returns the original parent allocation. Creation preserves a
refused reservation as a typed error, and numbering still follows least
member order.

Compared compaction against `07e125852` using the two revisions' Rust
implementations on x86_64 Linux in an optimized single-threaded executable.
A counting allocator measured requests during finalization. For 131,072 nodes,
the parent made one 524,288-byte request and the revision made zero requests.
This held for a descending chain, 257 interleaved descending chains and
131,072 singleton components. Every returned label was checked against the
node index modulo the expected component count. The measurement covers
compaction scratch only. Total process memory was outside this measurement.

The native release harness also completed 64 successive unions of the same
overlapping cubes per process. It materialized the batch on each call and
reported 36 triangles on the last call. A separate strict run of the immediate
consumer on each revision reported 20 vertices, 36 triangles and certified
certainty. Eleven measured pairs alternated launch order on one pinned CPU
after a warm-up pair. Times include process startup.

| Input views | Parent median [range], ms | Revised median [range], ms |
| --- | ---: | ---: |
| Native owners | 37.781 [37.618–38.714] | 37.961 [37.667–46.304] |
| Bare slices | 43.672 [43.470–43.965] | 43.295 [43.103–43.747] |

The ranges overlap for each workload. The default-feature native release
development binaries changed from 3,286,936 to 3,285,704 bytes for
`immediate`, from 3,286,168 to 3,284,920 for `native_repeat`, and from
3,286,088 to 3,284,848 for `retention`. These are file sizes from the two
builds, including build-path effects.

### Hypermesh Boolean output and crease replay (11 December 2026)

Retain native reservation diagnostics when building an output's truth tables,
boundary certificate, compact rows and support evidence. A later Boolean on a
certified mesh with symbolic positions now reads the original triangle slice
when collecting crease partners. This removes one temporary array of three
native indices per triangle. The 40-triangle hexagonal-hole result saves a
960-byte requested array on x86_64. This is the payload of that array alone.

Compared release builds before and after the change on one pinned Linux CPU.
The fixture drills an 8-by-8-by-4 block, materializes it, repeats the same cut
on the result, and materializes it again. Both revisions verified 32 triangles,
16 corners and volume 224 for the rectangular hole. For the hexagonal hole
they verified closure, all 20 exact corners and the 40 oriented triangle
rows after resolving indices against those corners. The raw indices can
change when the repeated operation compacts its vertices.

| Two-cut chain | Parent median [range], ms | Revised median [range], ms |
| --- | ---: | ---: |
| Rectangular hole | 4.413 [4.401–4.437] | 4.409 [4.400–4.428] |
| Hexagonal hole with square-root coordinates | 191.981 [188.382–246.269] | 187.435 [186.456–201.294] |

Eleven pairs alternated launch order. Each process checked the geometry before
timing eight complete chains with their strict receipts. The ranges overlap
on both fixtures. Revisit higher-valence crease tables and larger result
batches separately.

### Hypermesh split polygon working storage (11 December 2026)

Keep exact counts of emitted edges before allocating each half of a straddling
polygon. Coplanar overlay uses the same transition rule for its retained half.
The count pass reads signs already decided by the clip. Building the fragment
directly also avoids cloning the original cycle and bounds before replacing them.

The x86_64 Linux release fixture takes a strict 4-by-4 square, cuts at x=2,
and materializes both four-corner halves with their two-entry winding rows.
Both revisions checked the exact vertices and checked certainty and winding
during timing. Fifteen paired runs alternated order on one pinned CPU, with
64 warm-ups and 1,024 measured clips per process.

| Revision | Median ns/clip [range] | Requested edge-plane slots, both halves | Edge-plane payload bytes |
| --- | ---: | ---: | ---: |
| `3222b25ea` | 30,513 [29,992–31,291] | 12 | 2,304 |
| Exact counts and direct construction | 28,854 [28,521–29,286] | 8 | 1,536 |

Payload bytes use the measured 192-byte native plane and the two reservation
counts. Separate instrumented system-allocator builds measured one complete
clip after the exact-coordinate check. Allocation and reallocation calls fell from 57 to 55,
requested bytes from 9,444 to 8,100, and peak live heap bytes above the
pre-clip baseline from 3,672 to 2,904. Both builds retained 1,152 bytes for
the two returned vertex lists and returned to baseline after dropping them.
Revisit the extra count pass on larger cycles and deep overlay chains.

### Hypermesh straight-through boundary selections (11 December 2026)

At `ffb94547c`, the two incident edge lines of a straight-through corner
on a valid convex quad did not determine its position. Keep the authored
point and its outgoing edge together with the supporting planes. The usual
owned plane cycle and compact source triangle retain their previous storage.
A quad has at most one such selection. Each cut can copy it to a closed
fragment when a source interval retains that endpoint.

Compared native release builds on x86_64 Linux with rustc 1.100.0. The
strict fixture constructs a square on z=x+2y with xy corners (0,0), (4,0),
(4,4), (0,4), splits it at x=1, and materializes the four vertices of the
right fragment. The subdivision fixture replaces (4,4) with a point (2,0)
between (0,0) and (4,0) in boundary order. Each process checked all expected
corners before timing. Each iteration checked construction, clipping and
materialization receipts. Fifteen pairs of alternating runs on one pinned
CPU measured 1,024 completed operations per case under the system allocator.

| Fixture | Median [range], ns/operation | Allocation/reallocation calls | Requested bytes | Peak live bytes above baseline | Retained vertex result | After drop |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Parent square | 19,956 [19,821–20,465] | 55 | 11,100 | 6,888 | 576 | 0 |
| Revised square | 20,259 [20,089–20,969] | 55 | 11,100 | 6,888 | 576 | 0 |
| Revised subdivided triangle | 18,177 [18,041–19,074] | 39 | 9,740 | 6,360 | 576 | 0 |

Allocation counters ran in separate builds over the same completed operation.
The square median rose 303 ns. Its measured allocation counts and bytes
matched. The subdivided case has different geometry, and the parent failed
the endpoint contract. Its revised timing records completion on this fixture.
Revisit larger polygon cycles and symbolic clipping separately.

### Hypermesh authored quad validation (11 December 2026)

Retain the fourth-corner incidence check and reject inconsistent turns.
At `5d53df7fb` a certified skew quad returned different coordinates from
its retained and reconstructed fourth vertex. The turn test reuses the sign
already consumed to construct each edge.

Compared release constructor calls on x86_64 Linux, rustc 1.100.0, against
`5d53df7fb`. Both binaries used the same scalar dependencies. Each warmed
up with the ordered square corners (0,0), (4,0), (4,4), (0,4), checked all
reconstructed endpoints, and measured 4,096 constructions and drops per
case. Each measured result had four vertices and certified certainty.
Eleven paired process runs alternated revision order on one pinned CPU.

| Support | Parent median [range], ns/quad | Revised median [range], ns/quad |
| --- | ---: | ---: |
| z=0 | 4,676 [4,605–4,771] | 5,233 [5,184–5,558] |
| z=x+2y | 5,889 [5,806–6,048] | 6,582 [6,517–6,951] |

These rational fixtures cost about 12% more with incidence validation.
Revisit the cost if a caller already has a reusable proof for the fourth
corner. The timing excludes clipping and symbolic refinement.

### Hypermesh signed homogeneous polygon membership (11 December 2026)

Keep the stored weight sign fast path. Comparing that sign with each edge
numerator decides finite affine sidedness without a division. The integer
triangle dispatch fixture requires four rational plane classifications and
zero scalar sign fallbacks for an interior point at each tested scale.

Compared release builds against `370568f56` using the same positive-weight
queries on the triangle (0,0), (13,2), (3,17). Each process warmed up once
and ran 4,096 queries per case. Fifteen runs per revision alternated on one
pinned CPU. Every run returned the expected certified result.

| Query | Parent median [range], ns/query | Revised median [range], ns/query |
| --- | ---: | ---: |
| Closed, interior point (4,4) | 860 [854–921] | 862 [855–948] |
| Strict, interior point (4,4) | 859 [854–919] | 863 [854–946] |
| Strict, vertex (13,2) | 483 [481–525] | 485 [483–526] |

The median changes were 2–4 ns on these stored integer weights. Symbolic
weight refinement and larger polygons fall outside this measurement.

### Hypermesh one-sided coplanar contacts (11 December 2026)

Keep the source names of isolated contacts and coincident intervals through
later cuts. At `f9ebc640f` a contained triangle touching the interior of an
outer edge could leave its adjacent face without the subdivision point.
The new fixtures check the adjacent triangles and constraints, both source
names of a shared tip, and a strict symbolic gap after a shared translation.

On x86_64 Linux with rustc 1.100.0, compared the release Hypermesh atlas
against `f9ebc640f` with the workspace lock and release profile. All 34
`near-coincident faces` rows completed with matching output shapes. The 17
three-axis cube offsets matched in allocation count, reallocations and total
requested bytes. Each x-only offset, with four coplanar face pairs, used 20
additional allocations, one additional reallocation and 4,616 additional
requested bytes over the lifetime of the union. Peak and retained heap,
cleanup residue and page-measured stack matched in all rows. These are quick
resource samples for the strict rational fixture. Revisit allocation traffic
on larger coplanar grids. They establish no cost bound for symbolic inputs.

### Hypermesh polygon bounds and clipping (11 December 2026)

Keep source-relative polygon extrema and their selection receipt. The
public hierarchy once accepted a replaced box and promoted approximate
union extrema to certified query results. Six local vertex indices and a
receipt bit fit in two bytes for triangles and quads. Strict replay scans
immutable source geometry when a primitive selection was qualified. A
cross-policy pair query can visit the Cartesian product. Only qualified
primitive boxes require polygon snapshots. Clipping at an existing corner
now preserves its source identity and its new incident lines without
publishing a duplicate vertex.

Compared with `7decd9984` on x86_64 Linux, release builds of the
`hypermesh` atlas with `--quick --resources` completed the same ten sphere
sizes from 24 to 16,128 triangles for `polygon bvh build`, `bvh pair query`
and `bvh box query`. The polygon build made five allocations at each size
on both revisions. Peak and retained heap, node counts and cleanup residue
matched throughout. Moving node materialization out of recursive partition
frames reduced the build’s maximum page-measured stack from 16,384 to
4,096 bytes. The pair and box query heap and stack measurements matched.
The 34 `near-coincident faces` union sweep rows retained the same output
shape, retained heap and stack. X-only offsets took 32–56 fewer allocations
and four fewer reallocations per row. Three-axis offsets kept the same
allocation counts. These measurements cover the ordinary rational sphere
and cube workloads; the symbolic regressions establish completion and
certainty on their own fixtures. Revisit strict replay cost when a workload
requires many qualified primitive boxes. The focused raw samples were
temporary under the workspace retention policy.

### Hypermesh convex certification of shared Boolean rows (30 November 2026)

Keep referenced-position compaction in the public convexity check. At
`7f036c75b`, a tetrahedral root in a two-root Boolean could be rejected
because the other root's points lay outside its face planes. Both roots now
certify and can feed a further solid sum. The Minkowski decomposition already
compacts each operand and calls the dense certification path directly.

A release client certified the outward axis tetrahedron with intercepts 2
under STRICT. After one warm call, each process required 2,000 further
certified completions on the same owner. Nine process runs per revision,
alternating order, used rustc 1.100.0 and the workspace dependency versions.
Median time per call increased from 6.903 to 7.009 µs. The respective
process means ranged from 6.802 to 7.038 µs and 6.968 to 7.083 µs. Linked
development clients measured 3,028,616 and 3,028,232 bytes. These measurements
cover the dense four-vertex fixture. The added index scan requests one
temporary `usize` per stored position. A sparse public input additionally
copies its referenced coordinates and remaps its triangle indices. Revisit
that cost if sparse shared arenas dominate a measured workload.

### HyperBRep planar boundary contact (30 November 2026)

Compared the public face-pair query against `29c004c60` on a planar tensor
square and a bounded plane face. Four process runs per revision each
performed seven batches of 20 calls. The matched release clients retained
the complete pair report through each call. Median batch times per call
on x86-64 Linux with rustc 1.100.0 were as follows.

| Plane trim relative to the square | Previous | With boundary incidence |
| --- | ---: | ---: |
| One shared edge | Incorrectly disjoint | 923.92 µs |
| One shared corner | Incorrectly disjoint | 680.80 µs |
| Disjoint triangle with overlapping boxes | 643.46 µs | 699.51 µs |
| Positive-area overlap | 991.97 µs | 987.19 µs |

The development client grew from 25,910,624 to 25,927,128 bytes. Retain
the extra boundary work for empty area intersections. It distinguishes
a genuinely separated pair from a lower-dimensional contact and keeps the
point parameters and overlap correspondences available to downstream users.

### HyperBRep contained-face plane verification (30 November 2026)

Compared the direct public partition against `3bcbb3259` on a square
Bézier sheet, cut into two equal rectangles. The release clients verified
both areas and retained each complete partition through the timing loop.
Four process runs per revision used seven batches of 50 warm calls each.
Median batch time per call was 689.23 µs before and 688.45 µs after.
The newline-terminated native result JSON had the same SHA-256 digest
`d86947a773743104d634056a36a30772d6d5c037b519a82aa256c0f5bc1c4ca5`.
Linked development clients measured 27,137,568 and 27,130,864 bytes.

Retain the containment check. The direct call now inspects the tensor
control net and checks the recovered plane before attempting a partition.
The timings describe this four-control fixture. Larger nets and expensive
scalar comparisons can increase the cost of verification.

### HyperBRep model bounds over face interiors (30 November 2026)

Compared the first public bounds query on independent identity-transformed
revisions with `11d54e480`. The release client checked exact corners for a
2 × 4 × 6 cuboid and a radius-three sphere. For a biquadratic sheet it
checked that the box includes the center height of 5. Each of four
alternating trials per revision used seven timing batches on a Xeon
E5-2680 v2 with rustc 1.100.0. Heap and stack came from separate resource
runs with the returned box retained.

| Model | Previous | With face interiors | Peak heap bytes before / after | Observed stack bytes before / after |
| --- | --- | --- | ---: | ---: |
| Cuboid | 9.95 µs | 9.89 µs | 0 / 0 | 8,192 / 8,192 |
| Sphere | 1.07 µs | 1.38 µs | 0 / 612 | 4,096 / 8,192 |
| Bowed sheet | Excluded the center | 5.72 µs | 0 / 2,340 | 8,192 / 8,192 |

The revised sphere query allocated 612 bytes in three allocations. The
sheet used four allocations and two reallocations totaling 2,916 bytes.
Both resource samples retained 288 bytes. The development client grew
from 25,808,624 to 25,808,760 bytes. Retain the complete face enclosure.
A missed interior extremum allowed a solid Boolean to certify a false
empty result. Conservative support boxes may reduce separation opportunities.
Revisit the single-sphere cost when changing support-bound caching.

### Hyperlattice shared-scale coordinate masks (30 November 2026)

Compared the two borrowed views and owned vector together at `c49fb8af7`
and with dimension validation. The release client used exact integers with
only the final lane nonzero, cloned the owned input, and checked the masks
and agreement of the vector packets. Medians are from four alternating
trials per revision, seven batches each, on a Xeon E5-2680 v2 with rustc
1.100.0. Warm resource observations ran separately.

| Coordinates | Previous | With validation | Observed stack bytes, both versions |
| ---: | --- | --- | ---: |
| 3 | 791 ns | 701 ns | 0 |
| 128 | 24.21 µs | 21.84 µs | 36,864 |
| 129 | Incorrectly returned a packet | 3.75 µs, all three declined | 28,672 |

Both versions allocated zero heap bytes on these inputs. The linked
development probe changed from 2,167,056 to 2,155,720 bytes. Retain
the shared mask calculation to prevent an oversized packet certifying
aliased coordinates. The limit belongs to the packet representation.

### Cartesian dyadic midpoint partition (30 November 2026)

Compared the public four-axis `bisect_axis(0)` at `443f4f1fe` with the
direct scalar partition on x86-64 Linux (Xeon E5-2680 v2, rustc 1.100.0,
release mode). The first interval was [0, 3]. The remaining lanes were
[9, 11], [−5/8, 1/2] and {1}. Each client checked both complete children
against literal endpoints before measurement and retained them through
the heap reading. Four alternating trials per revision each used seven
timing batches. Warm resource measurements ran separately.

| Measure | Previous | Direct scalar partition |
| --- | ---: | ---: |
| Median elapsed per call | 2.64 µs | 1.15 µs |
| Scalar work units | 111 | 44 |
| Allocations / total bytes | 29 / 232 | 15 / 120 |
| Peak / retained heap bytes | 136 / 120 | 120 / 120 |
| Observed stack bytes | 4,096 | 4,096 |
| Linked development probe bytes | 709,680 | 699,752 |

Keep the scalar delegation. It removes the translated intervals used
to recover a midpoint already available in Hyperinterval. The separate
atlas adapter now retains its returned value in a box and includes that
storage in its measurements. The native partition client above measures the library entry point directly.

### Hypertri circuit validation and candidate storage (30 November 2026)

Compared with `9b508a1f7` on x86-64 Linux, rustc 1.100.0, release mode.
The client retained the strict verdict or complete oracle complex. Times
are medians of four alternating trials per revision, seven batches per
trial. Peak heap was measured in separate warm resource runs.

| Workload | Previous | Revised | Peak heap bytes before / after |
| --- | --- | --- | --- |
| Legal square diagonal, certified flip report | 7.39 µs | 8.40 µs | 872 / 872 |
| One triangle replaced by three on a square | Incorrectly accepted | Rejected, 4.27 µs | 864 / 864 |
| 18 collinear sites in 3D, 3,060 candidates, certified empty cell list | 8.08 ms | 7.91 ms | 197,096 / 3,056 |

The valid flip gained 20 allocations to check the additional incidence
and affine minors. The collinear oracle removed 3,061 allocations and ten
reallocations, retaining the same 3,024 bytes of point data. The linked
development probe grew from 2,735,592 to 2,738,064 bytes. Retain the
additional local proof and the reusable index buffer. All candidate
predicates still run on the collinear fixture. Cospherical accepted cells
can still require combinatorial output storage.

### Hyperpack bounded cuboid feasibility (30 November 2026)

The face-origin search at `d6017d541` rejected a feasible arrangement of
three boxes. The revised solver can spend its remaining nodes on pairwise
axis separations. Each search branch keeps its ordering choices on an
explicit stack and materializes only its current earliest layout.

A release client on x86-64 (Xeon E5-2680 v2, rustc 1.100.0, default features)
called the public solver with integer dimensions, a 12-item ceiling and
500 nodes. Each timing point is the median across four alternating trials
per revision, each with seven timed batches. Separate
warm resource calls retain the returned report through the heap reading.

| Fixture | Previous decision and time | Revised decision and time | Nodes before / after | Peak heap bytes before / after |
| --- | --- | --- | ---: | ---: |
| Twelve 2 × 2 × 1 boxes in 24 × 2 × 2 | Feasible, 228.3 µs | Feasible, 234.1 µs | 13 / 13 | 44,168 / 43,976 |
| 2 × 2, 1 × 3 and 3 × 1 in 4 × 3, all unit height | Incorrectly infeasible, 9.7 µs | Feasible, 27.5 µs | 3 / 10 | 3,341 / 3,293 |
| Two 3 × 2 × 1 boxes in 4 × 3 × 1 | Infeasible by corner rejection, 3.6 µs | Infeasible by separation proof, 10.4 µs | 2 / 9 | 1,763 / 1,732 |

The first row completes the same geometric task and tests 140 candidate
origins on both revisions. The other two rows change the decision or its
proof. Total bytes requested rose from 46,184 to 47,590 on the row,
3,941 to 13,689 on the three-box fixture, and 1,763 to 6,640 on the
incompatible pair. Measured stack stayed at 12,288, 4,096 and 4,096 bytes
respectively. The linked development client changed from 4,643,224 to
4,623,200 bytes. Shipped image sizes were unmeasured. Retain the complete
branch argument and remeasure difficult negative instances at the next
coordinated release.

### Hypercurve finite similarities, reflected arcs and SVG replay (30 November 2026)

Finite similarity admission now decides the absolute tolerance comparisons
on the exact binary input values. Matching signed columns admit a short
proof. Other matrices use Hyperreal's rational signed-product sums. A
reflected arc carries its negated bulge, and SVG replay checks the bulge
against the recorded center and traversal.

The same optimized development client ran twice per revision on x86-64
(Xeon E5-2680 v2, Hypercurve with `svg`, rustc 1.100.0). Trials used 2,000
constructor calls, 1,000 contour transforms or 500 full stroke imports.
The table gives median nanoseconds per call across ten trials per revision.
Both constructors included translation by (7, −11) and tolerance 10⁻⁹.

| Operation | `aced5a61c` | Revised |
| --- | ---: | ---: |
| Construct identity linear part | 1,212 | 1,221.5 |
| Construct near-identity with off-diagonal 10⁻¹² | 4,958.5 | 7,364.5 |
| Translate a half disk with its signed bulge | 1,903 | 1,907.5 |
| Import its native semicircular stroke | 35,746.5 | 36,996.5 |

An intermediate general-rational implementation took 25,852.5 ns for
the perturbed matrix in a separate run. The final development client was
25,325,784 bytes, up from 25,297,864. Heap, stack and shipped image sizes
were unmeasured. Retain the exact admission and replay checks. Review the
perturbed-matrix cost again at the next coordinated release.

### Hypercurve contour junctions on closed-boundary operations (29 November 2026)

A native contour retains its junction evidence through conversion and cache
reads. On a 4-by-2 rectangle the release client checked area 8 and a complete
skeleton of six nodes, five arcs and maximum time 1. The same client used
both the checked ring constructor and a copy through the unchecked constructor.
Two processes per revision ran five trials each on x86-64 (Xeon E5-2680 v2,
rustc 1.100.0, default features). Each trial timed 100,000 warm area reads
and 500 graph constructions. The table gives median nanoseconds per call.

| Construction and operation | `62beca5c4` | Revised |
| --- | ---: | ---: |
| Checked, cached signed area | 41.5 | 44 |
| Unchecked, cached signed area | 41.5 | 44 |
| Checked, complete skeleton | 25,221.5 | 25,319.5 |
| Unchecked, complete skeleton | 25,151.5 | 25,135 |

`Contour2` occupied 56 bytes on native x86-64 before and after. The revised
WASI layout occupied 28 bytes. The native development client grew from
5,816,072 to 5,818,776 bytes. Heap peaks and shipped binary sizes are
unmeasured. Retain the junction evidence for correct strict and provisional
replay and revisit the warm area cost at the next coordinated release.

### Hyperspatial spherical inverse latitude replay (29 November 2026)

On `d5305b844`, a fresh spherical inverse with normalized northing 1,024
lost the defining relation after rebuilding the geodetic position. The
strict comparison of its reprojected northing with 3,079 at scale 3 and
false northing 7 was undecided. The unit-ratio inverse-isometric construction
now preserves this relation, including at normalized northings ±10^320.

The existing `crates/hyperspatial/benches/mercator.rs` workflow prepares a
Web Mercator point, projects, reimports, inverts, consumes ECEF/local
coordinates and checks displayed values and certainty. Two release processes
per revision each completed five trials of 100 evaluations on native x86-64
with rustc 1.100.0. The median trial cost per evaluation was 1,178 µs before
and 878 µs after. Both development clients used the same benchmark source
and dependencies. Their executable sizes were 3,067,936 and 3,043,728 bytes.

The release atlas measured fresh spherical inverse batches with its default
seed and a single instrumented call after warmup. Coordinates were displayed
and the exact output with evidence stayed alive through heap measurement.
The table shows the first integer-metre point.

| Measure | Previous | Revised |
| --- | ---: | ---: |
| Requested heap peak (bytes) | 4,048 | 6,912 |
| Retained heap (bytes) | 3,824 | 2,128 |
| Residue after drop (bytes) | 0 | 0 |
| Allocations / reallocations | 312 / 10 | 1,563 / 24 |
| Stack high-water reading (bytes) | 8,192 | 12,288 |

This was the only matched point with a larger peak or stack reading in
the 31 completed pairs. The matched power-of-two batches reached 1,024
points for integer and binary64 metres and 256 for forward-converted inputs.
The largest revised peak among them was 2,183,680 requested bytes. The
single-call quick harness used a 1 GiB heap ceiling and a 1 GiB alternate
stack reservation. These are development measurements. Deployment headroom,
concurrent peak and total process RSS were not measured. Keep the shared
inverse law for its exact replay capability. Revisit small-batch allocation
cost at the next release review.

### HyperSDF interval comparison evidence (29 November 2026)

A public field enclosure carries the successful comparisons that selected
its bounds. A query-local pair records certainty and escalation. Shared
affine extrema calculations also preserve the reason for a failed comparison.
Fourteen integer interval fixtures use the same Hyperlimit comparison counts
as revision `83defa6ad`. Seven semantic witnesses failed on that revision.

The existing optimized Criterion cell-interval fixtures gave the following
median times on this host. Both executables used the default features,
20 samples, 0.2 s warmup and a 0.4 s measurement target per case.

| Field | Previous (ns) | Revised (ns) |
| --- | ---: | ---: |
| aabb | 1518 | 1673 |
| affine | 2162 | 2279 |
| arithmetic | 2812 | 2839 |
| capsule | 1856 | 1760 |
| cylinder | 1595 | 1522 |
| linear vector | 925 | 973 |
| rounded aabb | 3902 | 3496 |
| slab | 1092 | 1125 |
| sphere | 1737 | 1443 |
| sqrt | 981 | 1055 |
| torus | 2528 | 2427 |

These measurements cover ordinary rational cells and include report
construction. Reconsider the cost on mixed algebraic and nested workloads
at the next release. Heap, stack and shipped binary sizes were unmeasured.

### Exact reciprocal closure at the compact pi-exponent boundary (28 November 2026)

- **Capability:** admitted exponent -32768 now supports reciprocal construction,
  subsequent exact multiplication and fresh-process native replay, including
  rational scales and radical/exponential factors. Ordinary test stacks complete
  the fixtures that previously aborted or panicked.
- **Representation:** the pi^32768 computable graph measures 16 distinct nodes and
  depth 16. The previous recipe was a left-associated chain with a fresh pi leaf
  per factor; that source-derived description is not a baseline heap measurement.
  The u8-sized graph construction is retained and checked structurally.
- **Memory/performance:** graph shape is measured; heap bytes, stack bytes and
  timing on the same completed workload are not. No general speedup is claimed.
  Laurent exponent storage widens privately to i32; recognition caps stay fixed.
- **Code/binary size:** not measured under the owner's session check waiver.
  This is a correctness/composition repair, not a behavior-preserving refactor.
- **Evidence:** permanent `reciprocal_exponent_boundary` integration tests, private
  graph/relation tests, downstream policy tests and the reciprocal repair section
  of [the Rustdoc audit](rustdoc-audit.md).
- **Reconsider:** at the next release or when signed pi certificates, native
  expression replay, or the general bounded recognizers change. Keep the original
  boundary inputs and exact output-as-input obligations in every replacement.

### Adaptive Taylor order continuation (22 November 2026)

- **Capability:** none new; the adaptive controller continues the previous
  order's prepared stages instead of re-deriving them.
- **Performance:** controller instructions −3.45%; Van der Pol maximum order 8
  −8.16%.
- **Memory:** prepared programs share their stage prefix.
- **Code size:** development artifacts within the then-current caps.
- **Evidence:** `docs/evidence/2026-11-22-interval-adaptive-order-continuation`.
- **Reconsider:** if order preparation moves into Hypersolve or caches
  across fields.

### Exact work-budget receipts (23 November 2026)

- **Capability:** exact `u64` limits and observations on 32-bit targets.
- **Performance:** unchanged on the success path; denial receipts decode
  through accessors.
- **Memory:** receipt and `Option` sizes unchanged on every target.
- **Code size:** shipped Interface WASM −929 B final, −935 B raw; development
  Hypersolve library tests +10,952 B in the default profile (−8,224 B with
  one codegen unit).
- **Evidence:** `docs/evidence/2026-11-23-interval-work-budget-receipt`.
- **Reconsider:** if `BudgetExceeded` gains kinds or fields; the packed
  layout must still keep 16 bytes on 32-bit targets.

### Correlated flow rounding (23 November 2026)

- **Capability:** nonlinear correlated horizons that previously stopped after
  two steps with `SizeExhausted` now complete or reach the work budget.
- **Performance:** rotation probe 1.12 s → 0.43 s at noise cap 2.
- **Memory:** coefficient sizes bounded by the policy grid instead of growing
  per step.
- **Code size:** development `flow_noise` named text +2,904 B.
- **Evidence:** `docs/evidence/2026-11-23-interval-flow-noise-rounding`.
- **Reconsider:** with general nonlinear remainder arithmetic, which may own
  the rounding.

### Relative noise-column cutoff (23 November 2026)

- **Capability:** caps of 32 and 64 noise columns complete instead of
  exhausting budgets.
- **Performance:** rotation at cap 16 1.95 s → 0.40 s with equal widths.
- **Memory:** retained columns drop from 16 to at most 4 in rotation.
- **Code size:** development `flow_noise` named text +1,814 B.
- **Evidence:** `docs/evidence/2026-11-23-interval-flow-noise-rounding`.
- **Reconsider:** when adaptive column strategies beyond a fixed relative
  cutoff are evaluated.

### Exact positive integer interval powers (24 November 2026)

- **Capability:** none new; identical results through a shorter path.
- **Performance:** long correlated rotation −15.0% instructions over 8 steps
  and −12.5% over 64.
- **Memory:** avoids the extended-interval and two-component intermediates of
  the general rational-power path.
- **Code size:** shipped Interface WASM images byte-identical; development
  Hyperdynamics artifacts about +1,350 B named text; several Hypersolve
  benches shrink by up to 7.3 KB.
- **Evidence:** `docs/evidence/2026-11-24-interval-positive-power`.
- **Reconsider:** if Hyperinterval's general rational power gains its own
  integer fast path, which would make this one redundant.

### Interval Taylor-mode remainder recurrences (25 November 2026)

- **Capability:** tighter high-order Taylor remainders (1/(1+x) on
  [-1/4, 1/4] at order 6: 2e26 → 1.2e-3); models whose generated partials
  failed with a zero-containing enclosure now build.
- **Performance:** transcendental and rational model builds 4.7–34% faster;
  tiny polynomial builds paid a fixed 1–3 µs (+3% to +8%), removed by the
  next entry.
- **Memory:** dense series per reached node, up to the remainder degree.
- **Code size:** development artifacts only; no shipped image enables Taylor
  features.
- **Evidence:** `docs/evidence/2026-11-25-interval-taylor-recurrence`.
- **Reconsider:** if centered or mean-value forms are added for the degree-zero
  images, or if sparse series would pay off on many variables.

### Exact Taylor coefficients from the same recurrences (26 November 2026)

- **Capability:** none new; identical coefficients, remainders and images.
  The generated partial formulas remain available on request and as the
  fallback.
- **Performance:** model construction 3–49% faster at order 2 and 66–99.8%
  faster at order 8 (rational conic coordinate 170 ms → 0.32 ms); polynomial
  re-differentiation −23% to −45%.
- **Memory:** models no longer retain the generated formula program, about
  42,000 nodes at order 8 for that conic; they keep the request list.
- **Code size:** development Taylor benches and the `flow_noise` example
  +32–42 KB `.text` (a second monomorphization over exact `Real`); no
  shipped image enables Taylor features.
- **Evidence:** `docs/evidence/2026-11-26-interval-taylor-exact-recurrence`.
- **Reconsider:** if hyperreal gains cheaper exact series arithmetic, or if the
  formula fallback is proved unreachable and can be removed.

### Opt-in Taylor-mode ODE step coefficients (26 November 2026)

- **Capability:** `ExpressionProgram::ode_taylor_coefficients` in Hypersolve;
  `FlowTaylorCoefficients::Recurrence` in Hyperdynamics (opt-in).
- **Performance:** validated-dynamics corpus 11–37% faster on nontrivial
  fields; constant and turnaround fields 3–6% slower; widths equal to
  2.3e-11 relative, or narrower (5% on a transcendental quotient field).
- **Memory:** per-step dense univariate series per reached node, up to the
  remainder degree; no retained formula change.
- **Code size:** not measured separately; no shipped image enables Taylor
  features.
- **Evidence:** `docs/evidence/2026-11-26-interval-ode-taylor-recurrence`.
- **Decision (26 November 2026):** made the default, including adaptive and
  QR programs, under the owner's fluid-API, CAD/CAM/Sim-first guidance.
- **Reconsider:** drop the formula evaluation path if the recurrence is never
  unavailable in practice.


### Mean-value remainder for order-one Taylor models (27 November 2026)

- **Capability:** `TaylorRemainder::MeanValue` in Hypersolve
  (`taylor_model_with`), opt-in for affine-noise evolution in Hyperdynamics
  (`FlowNoiseEvolutionOptions::remainder`).
- **Performance:** validated-dynamics comparison, median of reuse runs:
  - `oscillator_long` 701 ms to 328 ms (2.1×);
  - `riccati_long` 16.4 ms to 10.1 ms (point) and 20.1 ms to 11.6 ms (box);
  - Cartesian cases unchanged.
  - The profile had put 60% of `taylor_model` in second-order bounds over
    every noise column.
- **Widths:** long-case endpoints are identical for the oscillator, a linear
  field where both remainders vanish. They are +0.01% (point) and +0.14%
  (box) for Riccati. All are within the comparison's limits.
- **Code size:** one enum, one constructor branch, and two test files.
- **Nonlinear survey (27 November):** five two-state fields to t = 2, with
  step cap 1/16, flow order 3 and default noise options, release build:

  | Field | Speedup | Width change |
  | --- | --- | --- |
  | Van der Pol | 3.6× | +1.1–1.3% |
  | cubic pendulum | 3.1× | +0.1–0.2% |
  | Lotka-Volterra | 3.4× | +1.4% |
  | quadratic shear | 2.9× | +0.3–0.5% |
  | Van der Pol, 16x wider box | 3.4× | +20–25% |

- **Adaptive form (27 November):** this was the owner's choice. It keeps
  the mean-value form when its width is at most 1/16 of the polynomial range,
  and otherwise intersects it with the Lagrange bound. On the same survey:
  - Van der Pol 3.1×, pendulum 2.8×, Lotka-Volterra 3.5× and shear 2.5×
    faster, with widths +0.1–1.4%;
  - the wide Van der Pol box gives identical widths at 1.04× cost.

  The validated-dynamics long tier matches the mean-value timings, and all
  20 records validate. `Adaptive` is the noise-evolution default since 27
  November.
- **Earlier decision (superseded):** opt-in, with `Lagrange` as the default. The cost of
  `MeanValue` grows with box width: it is negligible for narrow, point-like
  states and about 20% for wide boxes. Pinned noise traces and fixtures are
  unchanged.
- **Reconsider:** make `MeanValue` the noise-evolution default after a wider
  nonlinear width survey (two-rate, shear and pendulum cases). Deriving the
  remaining regularity cost (about 25% of the old build) from the same
  enclosure is the next step.

### Exact torus cell ranges in Hypersdf (27 November 2026)

- **Capability:** `classify_cell` now certifies torus cells inside, and
  certifies them outside down to a gap of at least 2^-40. Before, every cell
  just outside the surface was `Boundary`, and none were certified inside.
- **Method:** F(u, a) = (u + a + c)^2 - 4 R^2 u is convex in the exact
  radial and axial ranges u and a. A ring torus takes three evaluations: the
  maximum is on edge a = a1 and the minimum on edge a = a0. Other tori use
  the cheap two-term bound when it already excludes zero, and otherwise the
  corners and edge stationary points.
- **Effect:** on the 16^3 atlas torus grid, boundary cells go from 1,488 to
  472 and inside cells from 0 to 96. Whole-grid classification takes the
  same time at 8^3, 1.13x at 16^3 and 1.2x at 24^3. Callers that subdivide
  boundary cells do fewer of them.
- **Code size:** one exact-range function and three tests.
- **Reconsider:** when another non-monotone primitive (capsule, rounded box)
  shows the same dependency loss in the atlas.

### Cache retention from protected rationals (27 November 2026)

- The Hyperphysics spring atlas previously retained about its peak heap after
  releasing the caller's values. The revised policy restricts cache links
  from protected owners, including successors of interned rationals.
- **Retention rule.** A protected owner can install a strong link to an
  already protected value or to a fresh result with at most 64 bits in each
  magnitude. The result acquires protection before publication. Small
  successors can form chains. The rule limits each new target’s magnitudes
  and supplies no upper bound on total retained bytes or graph depth.
- **Memory:** a 1024-step exact spring integration that starts from interned
  states leaves 2.4 KB and then 1.9 KB on two runs, and nothing more after
  that. It used to leave 3.8 MB per run; the pinned amount grew about n^1.75
  with the step count.
- **Performance:**
  - Hyperreal rational micro benchmarks: 151 benchmarks, two alternating
    passes per side, geometric mean 1.0001 (neutral). The largest slowdown on
    a reachable path is `exact_rational_sparse_homogeneous_plane_intersection3`
    at +4.6%. `rational_clone_pair` at +13% is code layout: it clones large
    non-interned values and never reaches the changed code.
  - The spring probe is about 25% faster (65 ms to 46–50 ms).
  - The pinned Hypersolve dispatch traces (polynomial import, Jacobian rules)
    are unchanged.
  - Hypercurve's warm degree-257 rational Bezier evaluation at 1/2 uses 2,569
    temporary rationals instead of 2,567. Its two lost hits were multi-word
    products cached across calls on the interned parameter 1/2, which is the
    retention this change removes. The pinned count was rebaselined on 28
    November. Hypercurve's workflow runs only on pushes to main, so this was
    found only after the merge.
- **Rejected designs:**
  - Sealing every slot on interned values lost warm hits:
    `rational_matmul_8` +5%, `tanh_rational_one` +10%, and the polynomial
    dispatch count went from 11 to 15 events.
  - Keeping only interned results lost the warm retained inverse, negation,
    product and square-reduction hits in the Jacobian trace.
- **Code size:** one fact bit, which narrows the dyadic shift cache from 23
  to 22 bits; one predicate on the five cold retention paths; two retention
  tests in the original change. A subsequent lifetime regression follows 58
  small successors, checks that the first 65-bit product expires, and releases
  the local root. [Rational cache audit](rustdoc-audit.md#hyperreal-rational-ingress-square-sizing-and-protected-caches-29-november-2026)
- **Reconsider:** if pooled values become per-thread or reclaimable, or if
  cached results gain a weak-only mode.

### QR frame proposal backoff (25 November 2026)

- **Capability:** none new; a cheaper frame-proposal schedule.
- **Performance:** probe corpus 1.0–5.1× faster; perf-atlas QR integrate
  sweep reaches one more horizon per series before the quick-mode ceiling.
- **Widths:** identical endpoint diameters in 11 of 12 probe runs; 4% wider in
  the sheared order-3 pendulum, where a proposal won one window later.
- **Code size:** all-feature release perf atlas +11,456 B text, including the
  new series.
- **Evidence:** `docs/evidence/2026-11-25-interval-qr-proposal-backoff`.
- **Decision (26 November 2026):** `Backoff { maximum_interval: 16 }` is the
  default under the owner's fluid-API, CAD/CAM/Sim-first guidance; serialized
  options without the field keep `EveryWindow`.
- **Reconsider:** with adaptive intervals or cost-predicted proposals.

### Borrowed polynomial intervals at selected roots (3 December 2026)

Hypersolve can enclose an existing scalar tensor when the allocator refuses a
second coefficient buffer. The interval evaluator shares its row-major Horner
kernel with the image-tensor API. That API still checks the trailing unit axis.
The regression in `crates/hypersolve/tests/tensor_sign_storage.rs` refuses any
allocation as large as the 258 stored coefficients after constructing the inputs.

On this x86-64 host, the before/after release probe evaluated
1 + 2x + 3y on the [1,2] isolators for √2 and √3 using a 2 × 129 tensor.
The radical case added √4, √9 and their product. Measurements start after
warming each query. The probe used the same checkout path, release profile,
`serde,dispatch-trace` features and perf-atlas counting allocator on both builds.

| Completed query | Allocations before → after | Allocated bytes before → after | Peak additional bytes before → after | Live delta after drop, both |
| --- | ---: | ---: | ---: | ---: |
| Polynomial | 9 → 7 | 12,840 → 432 | 12,840 → 432 | 0 |
| Polynomial at coefficient precision −32 | 9 → 7 | 12,840 → 432 | 12,840 → 432 | 0 |
| Two positive radicals at precision −32 | 54 → 42 | 15,440 → 2,672 | 12,840 → 1,120 | 768 |

The radical query also made four reallocations in each build. Serialized
endpoints, complete arithmetic dispatch counts and rational trace statistics
matched for each query. The development probe executable shrank from
3,460,712 to 3,458,072 bytes. Its text fell by 2,012 bytes, initialized data
fell by 16 and BSS grew by 2,048. These are measurements of this fixture and
executable. Revisit if tensor layout, selected-root validation or interval
evaluation order changes.
