# Comparison harness in CSGRS

The active harness and complete tracked archive were imported from
[`timschmidt/exactcore-hyper-comparison`](https://github.com/timschmidt/exactcore-hyper-comparison)
at `1e3b1f7a8114b6bcf5078c31706719b054d87d46`.
[`integration/provenance.json`](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/comparisons/integration/provenance.json) identifies every
adapted upstream file. The accompanying tree inventory records every upstream
path, executable mode, Git object ID, and the SHA-256/size of each LFS payload.
Licenses and notices remain with their original sources.

The historical `audits/` tree and the `integration/` import inventory are
immutable evidence. Both live in the
[evidence repository](../../docs/evidence-archive.md) at their original paths,
together with copies of the historical verification scripts. The
[import check](#verify-the-original-import) needs both repositories and
three excluded packages. The script self-tests run here.
The archived corpus's scripts, absolute paths,
dependency links, and recorded results describe their original environment.
Read the corresponding record before running a historical campaign. New runs
belong in a separate output directory and must identify the current source,
oracle, compiler, flags, inputs, and limitations. An integrity check does not
revalidate a numerical or performance claim.

Frozen `.github` directories are excluded from Git-aware workflow discovery
while remaining explicitly tracked and hash-checked by the import inventory.
They are historical source data; the monorepo's active workflows remain subject
to the full security audit.

## Reproduce current checks

The [validation record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/comparisons/integration/validation/manifest.json) retains command
outputs for the original import, including 78 passing native tests, 19 existing ignored
tests, and 480 successful Criterion fixture executions in `--test` mode.
These smoke executions supply no new comparative timing claim. The external
oracle's [source/header hashes](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/comparisons/integration/exactcore-inputs.json) identify the
inputs used in this run.

This harness has its own workspace and lockfile because it requires a native
C++ exactCorelib oracle. It is excluded from the default Rust workspace so a
normal geometry-crate build does not require that external toolchain. Hyper
dependencies resolve to the sibling crates in this monorepo.

Install a C++ compiler, GMP/MPFR development headers, and the separately licensed
exactCorelib source. Set `EXACTCORE_ROOT` to its `trunk` directory; the default is
`../../../exactCorelib-main/trunk` relative to this directory. From
`crates/comparisons`:

```sh
python3 -B scripts/test-verify-import.py
python3 -B scripts/test-consolidate-audits.py
cargo fmt -- --check
cargo clippy --locked --all-features --all-targets -- -D warnings
cargo test --locked --all-features -- --test-threads=1
cargo bench --locked --features curve,mesh,path -- --test
```

Keep the native test runner serialized: the historical oracle has a documented
concurrent deallocation failure. The `memory-profile` feature remains separate
from timed Criterion measurements. Existing ignored tests are retained known
contract differences or failures; they do not count as passing comparisons.

## Reproducing the CORE report

[CORE_BUG_REPORT.md](CORE_BUG_REPORT.md) can be forwarded as one file.
To repeat the probes, extract the C++ block in a scratch directory,
then follow its Bash instructions. With the path to the saved report
in `REPORT`, this command extracts the test program.

```bash
awk '/^```cpp$/{copy=1; next} /^```$/{copy=0} copy' "$REPORT" >core.cpp
```

For each new upstream finding, keep its ID stable, add a direct
native example when safe, and record the tested revision, toolchain,
expected result and actual result. Keep source-only concerns and
contract questions distinct. Record any later successful retest
beside the affected ID with its revision. Adapter errors and timing
mismatches belong in the comparison records.

## Real expressions

Use [`real`](src/real.rs) on small rational literals with one native
test thread. `Unary::Root(n)` carries its degree. Integer powers take
a base and signed exponent. CORE builds a product with work growing
with the absolute exponent, which must fit a signed C++ long.
There is no work limit. Zero to power zero gives one.

The projection calls publish one finite binary64 value on success.
They reject invalid real domains (−2), malformed input or other
caught exceptions (−4), caught allocation failure (−5) and nonfinite
results (−7). Null output or invalid projection and rounding selectors
give −1. The sign call reserves −1 for a negative answer and returns
−2 for an invalid selector. Native termination remains possible.
A fraction as small as 10⁻⁴⁰⁰ projects to zero but retains a nonzero
sign. The oracle accepts zero signs only with a rational witness.
It refuses CORE's unwitnessed zero for ln(1 + 10⁻⁴⁰⁰⁰) with −3.

The pinned CORE fails to reduce some arccosine arguments. For
1/2 < |x| ≤ 1, the oracle computes `u = (1 − |x|)/2` exactly before
constructing the expression. With `t = 2 asin(sqrt(u))`, the
principal angle is t for positive x and π − t for negative x.
The cosine double-angle identity gives cos(t) = |x| and t lies
in [0, π/3). The exact zero at +1 is handled first. See the
[bounded regression](tests/scalars.rs) and the independent
[CORE probes E1 and E2](CORE_BUG_REPORT.md#arithmetic).

The [29 real cases](src/real_benchmark.rs) use unary input 1/3
(including the fifth root), binary inputs 7/3 and 5/11 and the
seventh power of 7/3. Constants have no operands. All three paths
check each of the 26 projections against a 256-bit MPFR reference
rounded to binary64, allowing absolute error at most
`2e-12 * max(1, abs(target))`. CORE uses `doubleValue` and Hyper
uses `to_f64_lossy`. Caching and host shortcuts remain possible.
This tolerance gives no exactness guarantee. The arccosine case
at 1/3 passes through CORE directly and retains the family warning.

The other cases require the positive sign of sin(1/3), floor 2 and
ceiling 3 for 7/3. The one-shot rounding path includes decimal
transport. Retained loops compare native integers. The sign key
remains `real.sin_sign`. The other keys now end in `.checked`.
In archived projection runs only the one-shot CORE path requested
binary64. The analyzers mark these adapter pairs as historical
mismatches and retained pairs as construction proxies.

## Rational arithmetic

[The Rust oracle](src/rational.rs) accepts small GMP base-zero
fractions. [Both native paths](cpp/rational_inputs.h) check parse
status and a nonzero denominator before normalization. For example,
`6/-9` becomes −2/3. Taking the reciprocal of that value exposes a
difference between the two paths.

- The text query normalizes again before formatting. It returns
  `-3/2`. The [round-trip test](tests/scalars.rs) compares the
  result with zero, checks the two parts, multiplies by the source
  and inverts it again.
- The retained CORE loop checks the raw fraction against a canonical
  target. CORE gives 3 over −2 and reports a positive sign. The
  [negative witness](src/rational_benchmark.rs) requires a failed
  iteration even on retry. The [CORE report](CORE_BUG_REPORT.md#arithmetic)
  reproduces this directly under Q1. It also compares string
  construction with assignment under Q2.

The [nine checked cases](../../docs/MIGRATIONS.md#rational-comparison-queries-2026-12-28)
use the original positive left operand 123456789/1000003. That
choice exercises the positive absolute-value branch and produces
a valid reciprocal. The four binary cases and comparison use
−987654321/1000033 on the right. The parts case checks both
integer magnitudes and the sign. The order case checks trichotomy.
The other cases check completed rational results. Hyper can retain
arithmetic results between iterations. The memory worker's quick
selection includes the product.

The [storage tests](tests/oracle_storage.rs) exercise each Rust
reservation and [native refusals](tests/native_allocations.cpp).
A refused comparison is distinct from invalid input and from all
three orderings. These checks do not cover GMP process termination.

## Cartesian complex arithmetic

[The oracle](src/complex.rs) takes rational pairs in real, imaginary
order. For example, dividing (8, 10) by (0, −2) gives (−5, 4).
A valid zero divisor gives −3. An invalid fraction such as `1/0`
gives −4 even in the divisor. The adapter checks the operation
selector before parsing and publishes both outputs together.

[Both native paths](cpp/complex_inputs.h) call CORE's Cartesian
operators. Addition and subtraction use compound assignment on
fresh components. With default reference counting, the binary
operators would mutate a shared copy. If detaching that copy
throws, CORE drops one reference too early. See A1 in the
[upstream report](CORE_BUG_REPORT.md). The [allocation tests](tests/native_allocations.cpp)
exercise refused allocations in the one-shot queries and retry on
the same retained addition and subtraction fixtures. These checks
cover throwing C++ allocations. GMP failures can terminate the
process. The rest of CORE may also use shared copies.

The [fixture table](src/complex_benchmark.rs) records reduced
fractions for all five [checked workloads](../../docs/MIGRATIONS.md#cartesian-complex-arithmetic-2026-12-28).
For a product of (a, b) and (c, d), expect (ac − bd, ad + bc).
For a quotient, divide (ac + bd, bc − ad) by c² + d².
The one-shot adapter compares canonical text. Retained CORE
compares rational values and Hyper checks exact rational normal
forms. Neither input preparation nor fraction parsing occurs
inside the retained loops. Quick memory mode includes the product.

The squared norm a² + b² is an adapter calculation in both the
archived and current runs. CORE's modulus would take a square
root. For (1, 1) that would change the rational 2 to √2.
The [linear tests](tests/linear_algebra.rs) also check a conjugate
pair, signed denominators and recovery after invalid divisors.
Polar functions are outside the Cartesian comparison. Z1 and Z2
in the report exercise them directly.

## Linear projections

Use [the linear module](src/linear.rs) for small, serial differential
fixtures. Vector lengths and square orders cross the C boundary as
`size_t`. The signed native entry count limits a square to order
46,340 on a 32-bit `int` platform. Augmented elimination needs a
square of twice the order, lowering the limit to 23,170. These
limits protect indexing. Memory and arithmetic can run out much sooner.

[Both native tiers](cpp/linear_inputs.h) construct rational components
from signed integers. The one-shot tier projects the result to binary64.
For example, the determinant of [9007199254740995] loses a unit.
[The C interface](cpp/exactcore_oracle.h) requires callers to discard
outputs on any failure, including a nonfinite projection. Rust returns
only complete results. [Storage tests](tests/oracle_storage.rs) exercise
refused reservations and [native failures](tests/native_allocations.cpp)
followed by retry. Native aborts remain outside the status contract.

In [the linear tests](tests/linear_algebra.rs),
`pivoted_observations_cannot_decide_singularity` checks an invertible
signed permutation. Both native routines report zero. The augmented
routine returns a nonzero block. The exact determinant is one and both inverse products
give the identity. The ignored equality test for the standalone
determinant still fails on this same input. For the singular square
[[1, 2], [2, 4]], the zero block also differs from the true adjugate
[[4, −2], [−2, 1]].

## Vector and matrix output checks

[The table](src/linear_benchmark.rs) supplies all three paths
with the same signed integer operands and expected entries.
Use the [new IDs](../../docs/MIGRATIONS.md#vector-and-matrix-output-checks-2026-12-28)
in Criterion and the memory worker. Quick mode includes
`vector3.cross_projection`.

- For sums and differences, compare corresponding entries in
  storage order. The spatial cross product is left × right.
  Its expected components are −3, 74 and 61.
- Read squares in row order. For AB, entry (i,j) uses row i of
  A and column j of B. Transpose reads only A. The determinant
  probes require 28 for order three and 267 for order four.
  Both remain `divergent-family` because the [pivot counterexample](#linear-projections)
  survives outside these two inputs.

Every call checks the entire binary64 projection against exactly
representable integers. Missing, nonfinite or unequal entries fail
the run. The one-shot adapter includes conversion and output
transfer. The retained native and Hyper loops build exact inputs
once and inspect each fresh result in place. Their costs include
the checks. Agreement on these samples cannot establish a rounding
rule for larger inputs.

The [native constructor](cpp/exactcore_bench.h) copies two to four
entries per vector or nine or sixteen per square. Only transpose
and determinant omit the second operand. Supply one target per
output entry, including one for a determinant. The one-shot
[spatial cross product](cpp/exactcore_oracle.h) requires count 3.
The caller must provide the declared storage. A pointer and count
cannot establish the actual allocation length.

For the archived arrays, the one-shot CORE call projected the
result while Hyper returned a native object. Retained comparisons
ended at objects on both sides. The [reporting rules](scripts/measurement-status.mjs)
mark the adapter pairs `historical-mismatch` and the retained and
memory pairs `historical-proxy`. The old determinant runs also
had these boundaries. Their pivot limitation takes precedence
in the report label.

## Signed measures and circle queries

The [determinant adapter](src/determinants.rs) accepts three XY
points or four XYZ points in order. For the circle test, append the
query XY pair to the defining triangle. CORE lifts each integer
before subtraction. Sign queries return −1, 0 or +1 on success.
`determinant2_projection` observes det(B−A, C−A), twice the signed
area. `determinant3_projection` observes det(A−D, B−D, C−D), six
times signed volume. Both convert the final expression to binary64.
Use the orientation queries for signs.

A positive planar turn places an inside point on the positive side
of the oriented circle. Reversing the defining points negates the
answer. A cocircular query returns zero. If the first three points
are collinear, including a repeated point, planar orientation returns
zero and the circle query fails with −3. The native three-point
constructor exits the process on this input. The adapter checks the
same orientation before construction. Both failures and valid
retries are covered by the [planar tests](tests/geometry_2d.rs).

The [C interface](cpp/exactcore_oracle.h) needs six, eight or twelve
signed coordinates as appropriate. Null pointers or a wrong count
give −2. Caught exceptions give −4, caught allocation failures −5
and nonfinite projections −7. Only status zero publishes a projected
value. These checks supply no general allocator or process isolation.

| Archived ID | Current ID | Required observation |
| --- | --- | ---: |
| `vector2.wedge` | `vector2.wedge_projection` | 61 |
| `geometry2.orientation` | `geometry2.orientation.checked` | +1 |
| `geometry2.area` | `geometry2.determinant_projection` | 215 |
| `geometry2.incircle` | `geometry2.incircle.checked` | +1 |
| `geometry3.orientation` | `geometry3.orientation.checked` | −1 |
| `geometry3.volume` | `geometry3.determinant_projection` | −4146 |

Every iteration checks its result. The [Rust fixtures](src/determinant_benchmark.rs)
require exact or filtered certainty on the three signs. Both native
tiers use the planar determinant with A at the origin for the wedge.
The retained circle fixture keeps the points and constructs the circle
in each iteration. Its defining triple is checked at setup. The one-shot
guard runs on every call. Both spatial paths use the signed determinant
directly. The three binary64 targets are exactly representable.

The archived wedge, area and volume runs projected only the one-shot
CORE result. Retained measurements stopped at native objects. The old
retained circle fixture also constructed its circle before timing.
Keep the archived measurements separate when comparing results.

## Vector scalar projections

The pinned CORE header declares two competing `dotProduct` templates.
With GCC, a call on `VectorT<BigRat>` is ambiguous. Instantiating
`VectorT<Expr>::norm()` also fails at its internal dot product.
The [adapter](cpp/linear_inputs.h) composes rational products and
sums explicitly. These rows measure adapted operations.

The dot product accepts equally sized slices up to the signed native
`int` limit. Norms accept up to `u32::MAX` components. Both return
zero on empty input. For a norm, the adapter accumulates squares in
one rational and constructs one square root expression. The earlier
chain of additions crashed on 65,536 ones with a 2 MiB stack. The
[regression](tests/linear_algebra.rs) requires a projected norm of
256. Arithmetic and allocation costs still depend on the input.

The [fixture table](src/vector_benchmark.rs) supplies prefixes of
(3, −4, 5, −6) and (7, 11, −13, 17). Select the dimension with
`vector2.`, `vector3.` or `vector4.`.

| Suffix | Two components | Three components | Four components |
| --- | ---: | ---: | ---: |
| `dot_projection` | −23 | −88 | −190 |
| `norm_projection` | 5 | √50 | √86 |

Each iteration includes conversion to binary64 and checks the result.
Integer targets require equality. For each irrational norm, the closed
range includes the nearest binary64 value and its two immediate
neighbors. These bounds apply only to these fixtures. The direct
CORE path also constructs the input. Retained native and Hyper runs
lift it once. A failed check stops the retained native loop with −2
or panics in the Rust runner.

Archived `dot` and `norm` IDs measured a projection only on the
one-shot CORE path. Rust stopped at a real object. The retained CORE
loop stopped at a rational dot product or a square root expression.
The [analyzers](scripts/measurement-status.mjs) mark the old adapter
pairs `historical-mismatch` and the retained pairs `historical-proxy`.
Keep those results separate from the six current measurements.

## Verified inverse products

For input A, let d and B denote the scalar and block from augmented
Bareiss elimination. The [one-shot query](src/linear.rs) keeps both
binary64 projections for diagnosis. It reports the result of a
separate rational check in `inverse_check`.

- `ZeroDivisor` skips division. Both the invertible permutation above
  and the singular square reach this outcome.
- `FailedIdentity` rejects X = B/d. For [[0, 1], [2, 3]], CORE gives
  d = 3 and AB = 2I. A difference of one can disappear in binary64
  when the divisor is 2⁵³. Both tests use the unrounded operands.
- `Verified` means AX = XA = I. This includes the empty identity.
  Swapping the first two columns of the order-three identity still
  gives a verified inverse even though CORE reports +1 for determinant −1.

Only the last outcome establishes invertibility. Neither failure
proves singularity. The adapter projects d and the unscaled B before
checking the rational products. If either projection overflows, the
call returns −7 without a report. A unit upper bidiagonal matrix of
order 18 with superdiagonal 2⁶¹ has d = 1 but its top right inverse
entry is −2¹⁰³⁷. Even a successful check applies only to the original
rationals. On the scalar input 2⁵³+3 the projected divisor loses one.

`matrix3.inverse_products` and `matrix4.inverse_products` use
[fixed inputs](src/matrix_benchmark.rs) with determinants 28 and
267. Every iteration in both libraries requires an inverse and
both exact identity products. Timings include these checks, the
Hyper input clone and, for the one-shot CORE adapter, transfer of
the raw projections. The retained constructor copies the integer
input once. A failed native check stops the retained loop with −2.
The family remains divergent on column pivots.

Archived `matrix3.inverse` and `matrix4.inverse` runs measured
different outputs. Hyper attempted inversion without checking the
result. CORE stopped at the scalar and unscaled block. Exclude those
rows from comparisons of completed inversions.

## Decimal results

The one-shot oracle formats integers and fractions with CORE's decimal
conversion after checking its signed buffer length. A failed stream
insertion can leave a plausible prefix, so the adapter avoids stream
formatting. [The C receiver](cpp/exactcore_oracle.h) borrows complete
byte ranges from the same query. For `rational::parts` they hold the
numerator and denominator. For `complex::binary` they hold the real
and imaginary parts. All other decimal queries supply one range.

The [Rust adapter](src/text.rs) validates each range, reserves the
reported length, and returns the owned strings only after a successful
call with the requested number of components. Work and memory in
CORE and GMP still depend on the input. Native process aborts cannot
be caught as Rust errors.

[The storage suite](tests/oracle_storage.rs) compiles and runs
[a separate executable](tests/native_allocations.cpp) with the package's
C++ compiler and oracle archive. It injects allocation failures during
formatting without changing the allocator in the Rust process.
[The scalar tests](tests/scalars.rs) round-trip a 65,536-digit result
through reciprocal, decomposition and multiplication.

## Empty-circle triples

`empty_circle_triples` borrows the interleaved coordinates of a slice of
`[i64; 2]`. The [native scan](cpp/empty_circle_complex.h) lifts each
integer exactly, rejects collinear triples and tests strict interior
membership using the orientation and incircle signs. A zero incircle
determinant keeps the tie. Indices identify input occurrences, including
distinct sites with equal coordinates.

The one-shot C entry point `ec_empty_circle_triples` returns a status.
It lends a nonempty result to the receiver once, with the total number
of **indices**. The receiver must copy them before returning. No pointer
survives the call. The Rust receiver checks for complete triples and
reserves their exact count. A failure drops the private result. An empty
answer needs no receiver call or Rust allocation. Both the native list
and Rust copy are live during a successful transfer. The retained
benchmark checks its native list directly.

See [the C declaration](cpp/exactcore_oracle.h) for argument and status
rules. Native exception handling cannot recover from a process abort.
The [allocation tests](tests/oracle_storage.rs) inject Rust
allocation refusals. The [index tests](tests/triangulation.rs) cover
duplicate occurrences, full-range integer coordinates and the distinction
between cocircular triples and a tie-broken triangulation. With A, B, C
counterclockwise, the order A, B, C, A gives two positive turns. Moving
the duplicate A before C gives one positive and one negative turn.
The native scan keeps both triples in each case.

## Verify the original import

From `crates/comparisons` in the CSGRS checkout, pass a local clone of
the evidence repository to the [replay script](scripts/replay-import.sh).

```sh
bash scripts/replay-import.sh /path/to/csgrs-evidence
```

The script reads the comparison sources from CSGRS commit
`dcaad2168134fdb25dba2ec6c5418dabd30812a4` and the historical archive and
inventory from evidence commit `b20000e377626a41b6ff8e6f87aee2b20ebd7865`.
Both commits must be available locally. It uses a temporary Git index and
working tree with symlink support. Allow about 4 GiB of temporary space.
It uses curl to download five LFS payloads and the three comparison
[package archives](../../docs/evidence-archive.md#excluded-third-party-archives).
For offline use, pass a second directory containing all eight files
under their original base names. No package is added to either checkout.

The current verifier checks every inventory entry in that temporary tree,
including 13 recorded source adaptations. It checks the payload bytes
on disk and the original Git blobs, LFS pointers and executable bits in
the index. The resulting report must match the archived staged report
byte for byte. The script removes its temporary directory on exit.
For an already reconstructed import, run
`python3 -B scripts/verify-import.py --root /path/to/complete-import --staged`.
Neither checkout alone is a complete import. The separate
[legacy migration check](#historical-manifest-discrepancy) uses a different
manifest. Its `--git-modes` option checks the executable bit Git retains
while preserving the content checks.

## Memory scaling checks

The [worker](src/bin/memory_sweep.rs) uses Linux `/proc/self/status` and
`/proc/self/smaps_rollup`. Missing fields, unexpected units and byte
overflow fail the sample. These readings include allocator metadata,
process startup and the packed coordinates generated before the baseline.
The allocator counters track requested payloads. Each phase resets traffic
and carries the preceding live bytes into its starting peak. A resize
contributes its entire destination size to traffic.

The parent checks that each worker returned one row for the requested
library, workload, mode, case count, repetitions and total work. It checks
the checksum against that request and requires decimal integers with
magnitudes that fit in `u64`. Only `operation_live_delta_bytes` may be
negative. It stages the TSV beside the destination only after every
worker succeeds. A failed write preserves the previous report.
Publication uses the shared
[`write_snapshot`](../perf-atlas/src/benchmark_report.rs) helper, which
follows existing file symlinks and preserves target permissions. The
parent mirrors the completed file to stdout after publication.

Pass the original names to `--workloads`. The TSV adds `.checked` to each
scaling workload so archived and checked rows stay separate. Both runners
validate each case at every repetition. Rust requires certified decisions.
Both factories reject a line with identical endpoints, even in a position
that expects an on-line query. The native adapter lifts the full signed
64-bit coordinates through decimal strings when `long` is too narrow.

| Selector | Repeating Rust classes | Native observations |
| --- | --- | --- |
| `line-point` | On, left, right | Directed side 0, −1, 1 |
| `triangle-point` | Interior, edge, exterior | Closed containment true, true, false |
| `triangle-pair` | Noncoplanar intersection, disjoint | Intersection dimension 1, −1 |

The scaling checksum counts completed Rust queries. CORE sums containment
flags or adds two to each side or dimension before summing. The archived
Rust checksum gave one to every decision and two to every unknown, so
it could miss a wrong or approximate answer. Fixed catalog rows store
repetitions as their checksum. The analyzer independently checks the
single streaming case for each fixed operation. For generated rows the
worker, parent and analyzer check the traversal count or the native sum,
restarting the cycle at every repetition and including the last partial
cycle. No checksum proves geometric equivalence.

Streaming consumes each answer immediately. Materialization retains every
Rust outcome or native integer through the last query. Both release the
vector before sampling operation memory. The peak includes that storage.
The [analyzer](scripts/analyze-memory.mjs) requires unique pairs with
matching work counts. It reports a per-result peak difference only when
the largest streaming and materialized samples use the same size and
repetition count. A materialized-only run still supplies the full paired
table. Peak differences also reflect temporary storage and cache behavior.

Keep every column from the worker TSV header exactly once. Column order can
change. Counts, byte totals and checksums must be decimal integers within
JavaScript’s safe integer range. Only `operation_live_delta_bytes` can be
negative. Each phase peak must cover both the carried and final live
payloads. The analyzer rejects unrepresentable operation traffic and
recomputes peak growth, ephemeral peak, live change and residual storage
from the phase counters before reporting a pair. These checks establish
internal consistency only. A worker can still measure the wrong operation.

## Checked geometry workloads

Use a fresh results directory. Append `.checked` to each archived `curve.*`,
`mesh.*` and `path.*` ID and to these six `geometry2` operations
when selecting current workloads.

- `line_intersection`, `circle_line`, `circle_segment`
- `circle_point_distance`, `circle_circle_distance`, `point_distance`

These 27 replacements retain the Rust inputs before both timing and
allocation measurement. The old timed loops built some queries, cloned
segments for dispatch, embedded a vertex, or constructed the horizontal
path or second circle during each iteration. The old memory workers
retained those inputs. The current Rust closures and retained CORE loops
include result checks in each iteration. The one-shot adapter also pays
for conversion and native construction. Keep the archived measurements
separate even where the input coordinates agree.

| Rust fixtures | What each run checks | Limits of the comparison |
| --- | --- | --- |
| [Planar](src/planar_benchmark.rs) | Intersection at (13,2), disjoint line and segment on y = 7, point distance 5, signed distance √218 − 5 and exterior disk gap √305 − 12 | CORE clamps line secancy and tangency to zero. A disk gap of zero also covers overlap and containment. |
| [Curve](src/curve_benchmark.rs) | Strict segment predicates, endpoint contact at parameters 1 and 5/8 through both dispatch paths, length √173 and supporting-circle relations | CORE encodes left as −1. The native segment query gives dimension, while line construction uses infinite supports. Neither supplies the Rust parameters. |
| [Mesh](src/mesh_benchmark.rs) | Certified plane incidence and triangle membership, closed and strict results at a vertex, transverse segment from (4,4,0) to (9,4,0) and the other polygon index | CORE tests nonempty contact. The known unsafe coplanar clipping case stays excluded. |
| [Path](src/path_benchmark.rs) | Reversal, lengths, directed order, full-circle membership, two diameter crossings and circle separation | The native axis test supplies no length. Betweenness establishes order only for the selected sites. A negative minimum distance excess allows [zero, one or two crossings](tests/paths.rs). |

Also select `triangulation.delaunay_complex.checked` for the six-site
planar fixture. This 28th replacement adds result checks to all three
timing paths and both memory workers. The one-shot and retained native
adapters must return exactly five empty-circle triples, one for each
hull edge with interior site 5. The [Rust runner](src/planar_benchmark.rs)
checks the same original indices in lexicographic enumeration order,
the dimension, retained sites and certified predicate receipt. The two
implementations return different carriers, so the comparison remains
adapted. Results for the retired unsuffixed ID remain historical.

The circle adapter now imports both radii as exact integers. Previously
a radius of 2⁵³ + 1 rounded down by one before subtraction, so a point one
unit inside could appear incident. Only the one-shot metric result crosses
the bridge as binary64. The small irrational projections use the differential
tests' relative allowance of 2 × 10⁻¹² with a scale floor of one. Retained
runs check exact length equations. The Rust gap calculation requires a
certified sign before clamping. Approximate and unresolved signs abort
the run. The [report labels](scripts/measurement-status.mjs) apply the
same family qualifications to old and new IDs.

## Checked point distances

The [six distance fixtures](src/distance_benchmark.rs) below use fresh
IDs for both Criterion and the memory sweep. All line and segment
supports start at the origin. The segment cases require an interior
foot. The point case measures from the origin. The three points
(0,0,0), (13,0,0) and (0,17,0) define the plane z = 0.

| Current ID | Other endpoint | Query | Exact squared distance |
| --- | --- | --- | ---: |
| `geometry2.line_point_distance.checked` | (13,2) | (3,17) | 46225/173 |
| `geometry2.segment_point_distance.checked` | (13,2) | (3,17) | 46225/173 |
| `geometry3.point_distance.checked` | — | (3,4,12) | 169 |
| `geometry3.line_point_distance.checked` | (13,2,1) | (3,17,−2) | 47507/174 |
| `geometry3.segment_point_distance.checked` | (13,2,1) | (3,17,−2) | 47507/174 |
| `geometry3.plane_point_distance.checked` | — | (3,4,12) | 144 |

The projection parameters are 73/173 in the plane and 71/174 in
space. Subtract the squared parallel component from the squared
query norm to get 298 − 73²/173 and 302 − 71²/174. The Rust segment
fixtures require both strict bounds on each invocation. Distances
to endpoints and collapsed supports have separate differential tests.

Both retained runners prepare inputs once and check the positive root
and its exact square on each call. A mismatch stops Rust by assertion
or gives native run status −2. Zero repetitions check nothing. The
one-shot adapter builds the support and returns a rounded binary64
value. Its expected bits follow from squaring the two adjacent rounding
midpoints with integer arithmetic. Agreement verifies this projection
only. The analyzer marks that comparison `adapted`.

Unqualified historical IDs could stop at expression construction.
The old timed Rust point and plane queries also built inputs inside
the loop. The analyzer labels the archived retained and memory cases
`historical-proxy` and the one-shot comparisons `historical-mismatch`.
Keep these costs separate from checked measurements.

## Polynomial arithmetic and elimination

The [polynomial oracle](src/polynomial.rs) accepts nonempty
integer coefficients in ascending order. Supply `[0]` for zero.
The adapter trims trailing zeros before univariate construction.
An empty input or a dense bivariate grid of the wrong shape gives
−1. In a grid with `y_count` columns, `i * y_count + j` holds the
coefficient of xⁱ yʲ. Use `Eliminate::X` to retain y and
`Eliminate::Y` to retain x. Both input grids have the same shape.

Degree queries return `Degree::ZeroPolynomial` or `Degree::Finite(n)`
on success. For a linear input the adapter reads the polynomial
mutated by CORE's square-free operation. Its return value purports
to be a GCD and has the wrong degree on that input. Null pointers
and invalid selectors give −1, caught native exceptions −4 and
caught allocation failures −5. Unrepresentable array extents,
input degree products in composition or elimination and the
corresponding discriminant product give −6. These checks do not
bound intermediate sizes, recursion or coefficient growth.
CORE leaks allocations during pseudo-division. Keep runs small
and use separate workers for allocation measurements.

[Direct CORE probes R3–R6 and F1](CORE_BUG_REPORT.md#arithmetic)
cover skipped reduction, recursive crashes, leaks, the linear GCD
error, signed overflow and integer bound conversion.
The [adapter tests](tests/polynomial.rs)
require a zero remainder and resultant and a degree-one GCD for
x² − 1 and x − 1, including padded encodings. The adapter preserves
CORE's other resultant and discriminant discrepancies.

The [retained native loop](cpp/exactcore_bench.cpp) keeps the
operands and evaluation sites used by the selected workload.
For example, counting roots retains one cubic. A sum at seven
retains the cubic, its quadratic factor and the site. Comparing
live payloads requires a fresh worker per measurement. The
[setup test](src/bin/memory_sweep.rs) uses zero iterations to
separate retained inputs from arithmetic. Running an operation
can still leak memory after all inputs have been released.
The [standalone probes](CORE_BUG_REPORT.md#arithmetic) include
GCD, Sturm counting and bivariate elimination.

These 12 replacements use the same [Rust closures](src/polynomial_benchmark.rs)
for timing and allocation measurements. Each path checks the scalar or degree
inside the loop. The adapter also converts values to decimal text for
evaluation and resultant queries. A check at one point establishes that
projection alone. Use fresh output directories to keep archived measurements
separate.

Let p = (x−1)(x−2)(x−3) and q = (x−1)(x−2). The first ten rows use the
`polynomial.` prefix. The last two use `bivariate.`.

| Archived suffix | Current suffix | Checked result |
| --- | --- | --- |
| `evaluate` | `horner_at_7` | p(7) = 120 |
| `binary_0` | `sum_at_7` | (p+q)(7) = 150 |
| `binary_1` | `difference_at_7` | (p−q)(7) = 90 |
| `binary_2` | `product_at_7` | (pq)(7) = 3,600 |
| `binary_3` | `monic_remainder_at_7` | The remainder of p modulo x²+1 is 10x, giving 70 |
| `binary_4` | `composition_at_7` | p(q(7)) = 29 × 28 × 27 = 21,924 |
| `derivative` | `second_derivative_at_7` | Differentiate p twice and evaluate 6x−12 at 7 to get 30 |
| `resultant` | `shared_factor_resultant` | Res(p,q) = 0 because q divides p |
| `gcd` | `gcd_degree` | The last nonzero chain member and the native GCD both have degree 2 |
| `square_free` | `square_free_degree` | Removing one copy of x+2 from (x−1)(x+2)² leaves degree 2 |
| `evaluate` | `difference_at_3_7` | u−t = 4 at (t,u) = (3,7) |
| `resultant` | `eliminate_second_at_7` | Eliminate u from u−t and u+t−1, then evaluate 2t−1 at t = 7 to get 13 |

The archived Rust arithmetic and composition probes combined values at
the site. CORE formed polynomial coefficients before evaluation. Both
implementations now form coefficients. The old Rust derivative probe
evaluated a prewritten derivative. The old GCD and square-free probes
observed a whole signed chain or an optional polynomial without checking
the degree. The square-free input already had simple roots. A shared
factor still masks known sign and magnitude discrepancies in CORE's
univariate resultant, so that family remains qualified.

The archived remainder was zero, which hid the sign of the first
Hypersolve row. The current monic case negates that row. Hypersolve
computes the entire chain even for this first-row observation. The same
chain gives a GCD degree without constructing a normalized GCD. Both
comparisons use adaptations and carry a divergent-family warning
because of the native padding defect. For nonmonic divisors the reduction scales can also
differ. For example, dividing 2x²+1 by 2x gives 1 in CORE and −2 in the
signed chain. The [one-shot adapter](cpp/exactcore_oracle.cpp) trims
trailing zeros on the divisor and rejects a zero divisor with status −3.

The archived bivariate Rust loop stopped at an unchecked report. The
one-shot native adapter rebuilt both inputs, while the retained CORE
routine reduced both inputs in place. Replaying the latter yielded 13
once and zero thereafter. The current retained loop copies both inputs
inside each iteration. The Rust loop requires successful elimination with
the requested parameter before evaluating the coefficients. The
[regressions](tests/polynomial.rs) exercise repeated calls across batches,
padded divisors, the original divisible pair and nonzero remainders.

The [one-shot adapter](src/polynomial.rs) reads the coefficient of
xⁱyʲ at `i * y_count + j`. For elimination it builds CORE rows indexed
by the eliminated power, with a polynomial in the retained variable
in each row. Both axes call `resY`. For x this constructs the transposed
grid directly, avoiding the degree array leaked by `resX`. Removing
high zero coefficients within a row keeps every power in place and
avoids contracting a padded zero. See [R10 and R11](CORE_BUG_REPORT.md#bivariate-storage).
The native allocation regression covers elimination against zero.
Nontrivial reductions can still leak as reported in R4.

The [signed resultant test](tests/polynomial.rs) eliminates u from
`((v−1)u + v+1)²` and `vu + 6`. The Sylvester determinant is
`(6(v−1) − v(v+1))² = (v−2)²(v−3)²`. Swapping the two inputs keeps
its sign because their degrees in u multiply to two. Swapping the
axes changes the comparison. When retaining the second axis,
Hypersolve negates both equations, multiplying each of the three
Sylvester rows by −1. The native adapter preserves both equations.
Check the full signed coefficient vector in Rust and the native values
at six sites, including the degree drops at v = 0 and v = 1. The
fixed timing case retains the first axis and still expects 13.

In R7, CORE loses missing powers in a bivariate pseudo-quotient.
The comparison exposes the resultant only. For the tested monic
cubics f with f(0) = 1 and divisor y, the leading quotient
coefficient survives and Res(f,y) = −1. The regression checks
both argument orders and both elimination axes, along with the
complete constant coefficient row from Hypersolve. It makes no
claim about general agreement on sparse inputs.

## Unary sign and cubic workloads

Use a fresh output directory for these five replacements. Each invocation
checks the answer, including the retained C++ loop and Rust memory worker.
The August archives retain the original inputs, timings and classifications.

| Archived ID | Current ID | What changed |
| --- | --- | --- |
| `real.sign` | `real.sin_sign` | Require a positive sign for sin(1/3). The one-shot adapter formerly tested a binary64 projection. Retained CORE already called its sign routine. |
| `polynomial.discriminant` | `polynomial.cubic_discriminant` | Require 4. The old Rust path returned the derivative resultant −4. |
| `polynomial.root_count` | `polynomial.sturm_total` | Count all three distinct real roots by Sturm variations. Rust previously returned a full isolation report. |
| `polynomial.root_count_interval` | `polynomial.sturm_closed_1_2` | Count both endpoints of [1,2] and exclude 3. The archived native interval [0,4] contained all roots. Rust ignored the bounds. |
| `polynomial.root_isolation` | `polynomial.isolate_cubic` | Check three ordered isolators against 1, 2 and 3. The Rust report and retained CORE intervals use their native endpoints. The one-shot bridge returns binary64 projections. |

The [sign adapter](cpp/exactcore_oracle.cpp) first handles rational
arguments that give an exact zero. Checking before construction also
avoids the stall reproduced for acos(1). CORE can assert a conditional zero at
its refinement limit. The adapter returns −3 for a zero without such a
witness and −2 on an invalid selector or domain. The [real queries](#real-expressions)
distinguish caught allocation failures (−5) from other exceptions (−4).
The pinned library asserted zero for
ln(1 + 10⁻⁴⁰⁰⁰). Its warning goes to a local diagnostic file, so the
regression runs in an isolated temporary directory. The API supplies no
general termination or certainty guarantee for transcendental signs.

The [Rust cubic cases](src/cubic_benchmark.rs) use ascending coefficients
of p = (x−1)(x−2)(x−3). Rust differentiates p and computes
−Res(p,p′)/lc(p). CORE's `disc` proxy returns 4 on this input. For 2p
it returns 128 instead of 64, and for x³−2 it returns −18 instead of −108.
Retain the family warning even when the fixed case passes.

CORE computes a Cauchy bound for total counts. Rust uses the known bound
12 for this fixed monic polynomial. For closed counts Rust adds the
lower endpoint when it is a root to the Sturm count on (a,b]. Singleton
intervals need only the endpoint check. Isolation remains an adapted
comparison because the input representations and delivered evidence differ.
The [one-shot oracle](src/polynomial.rs) accepts signed 64-bit bounds. It
constructs them through CORE integers because the native long constructor
can round away low bits. Counts distinguish infinitely many roots from
failure. On a singleton the zero polynomial has exactly one root.

`polynomial::root_interval_projections` rounds each endpoint to binary64.
Projected containment alone cannot certify the original isolators. For
x⁴−2(10⁹x−1)² the middle two roots even yield identical projected
pairs. The [Sturm tests](tests/polynomial.rs) retain both observations.
The [storage tests](tests/oracle_storage.rs) cover refusal and retry.
The native intervals remain live while the bridge fills the Rust vector.
The prepared benchmark checks the original CORE intervals directly.

## Planar line and segment observations

The [planar](tests/geometry_2d.rs) and [spatial](tests/geometry_3d.rs)
predicate comparisons require exact or certified filtered decisions.
The [mesh cases](tests/meshes.rs) check the receipt for each construction
and query before comparing its value. The shared comparison helpers panic
on an approximate result, even if its value agrees with CORE.

The [Rust adapter](src/lines.rs) takes exactly the XY pairs needed
by each query. The [C contract](cpp/exactcore_oracle.h) checks the
integer count and selector before reading. The [retained constructor](cpp/exactcore_bench.h)
requires those same counts. Axis tests use four integers, point queries
and strict betweenness use six, and pairs use eight. Padding fails setup.
The [29 relation cases](src/relation_benchmark.rs) now prepare only the
required sites and supports in both libraries. Use fresh memory results
for fixture costs even where the measured predicate and ID are unchanged. Measurements still
require small, serial inputs. A caught exception fails the query.
The adapter cannot recover from a native process abort.

The [curve tests](tests/curves.rs) distinguish an infinite-line crossing
from contact on the two closed segments. The adapter owns the line
intersection and uses `Segment2d::intersects` for the segment dimension.
Calling either native `Segment2d::intersection` constructor on a rejected
crossing can [leak the point](CORE_BUG_REPORT.md#rejected-segment-intersections).
For reversed overlaps the exact curve witness pairs each endpoint with
its parameter on each source, even when the second range descends.

For proper lines, the object returned by `Line2d::intersection`
distinguishes coincidence from disjoint parallel supports. Only a
point produces a pair of binary64 observations. CORE's separate
dimension predicate checks parallelism first and gives −1 for both
cases. Its member orientation uses −1 for left and 1 for right.

[The planar tests](tests/geometry_2d.rs) also place (1, 0) strictly
inside the closed segment from (0, 0) to (3, 0). Giving the singleton
as either operand makes CORE report dimension one. Hyperlimit
classifies endpoint contact. Two identical singleton segments also
have just one common point. Preserve their zero lengths when
interpreting equality. [The curve tests](tests/curves.rs) check that
CORE accepts singleton membership while Hypercurve rejects construction.

For lines spanning the signed 64-bit axes, projecting an exact zero
from the midpoint of CORE's relative enclosure produced 2⁻¹³⁶. The
adapter now refines ambiguous coordinates at 192 bits of absolute
precision. For integer supports, each coordinate has a denominator
dividing the magnitude of the two-direction determinant. Each
direction component has magnitude below 2⁶⁴, so the determinant
magnitude is below 2¹²⁹. An enclosure strictly inside (−2⁻¹²⁹, 2⁻¹²⁹)
can contain only zero among these rational values. An ambiguous
enclosure outside this bound gives −8. The adapter writes neither
coordinate until both succeed. Finite nonzero projections can still
lose information, as shown by the distinct lines x = 2⁵³ and x = 2⁵³+1.

## Spatial comparison queries

Use [spatial](src/spatial.rs) for incidence, side and intersection
dimension and [metrics](src/metrics.rs) for binary64 distance samples.
Pass integer XYZ triples in order. A line needs two distinct points.
A plane needs three points whose exact cross product is nonzero.
For example, the XY vectors (M,M−1) and (M−1,M−2) with M = 2⁶³ − 1
give a negative unit normal along Z. Converting first to binary64
would lose that plane. Both one-shot and retained queries check each
requested support. They accept only the coordinate count for the query.

The adapter asks for intersection **dimension**. Constructing the actual
intersection of a plane with a line in it can terminate CORE. The
[direct probe](CORE_BUG_REPORT.md#spatial-reversal-and-plane-intersections)
also covers a contained singleton and loss of an endpoint on reversal.
The relation fixtures do not call either native construction.

Three old distance calls terminated the process on division by zero.
The [regressions](tests/geometry_3d.rs) use (3,4,12) twice and the
origin as query. Line distance now fails with status −3. Closed segment
distance uses the sole endpoint and returns 13. The third input uses
the origin, (1,2,3) and (2,4,6) for a plane. Both distance and incidence
return −3. Distances follow the [same enclosure and error
rules](#planar-metrics) as planar projections. Prepared benchmark
distance fixtures use fixed proper supports and [check the positive
root](#checked-point-distances) directly.

Keep dimension observations separate from geometric expectations.
For (1,0,0) as a singleton inside the closed segment from the origin
to (3,0,0), the only common point has dimension zero. Hyperlimit
classifies endpoint contact in either order. CORE reports dimension
one in both orders, for equal singletons and for a singleton in the
XY plane. It also reports −1 for identical planes and 2 for the XY
and YZ planes through the origin. The active tests preserve those
observations alongside the ignored plane equality checks. Do not
use these comparisons to certify topology.

## Planar metrics

The [metric adapter](src/metrics.rs) borrows consecutive integer XY
pairs. Circle queries take the center first. Point-to-support queries
take the two endpoints first. Each radius is an ordinary nonnegative
integer. A zero radius selects the center alone.

A repeated line endpoint leaves the direction undefined. The pinned
CORE implementation divides by zero for this input and also for a
singleton segment, whose distance routine projects onto that line.
The adapter rejects a collapsed line and uses point distance for a
singleton segment. Treat the latter as an adapted comparison.
The line gap sign is zero for crossing and tangency. The segment
excess sign compares minimum distance with radius, so −1 admits
zero, one or two boundary hits. Only the disk gap projection clamps
negative separation to zero. Point excess retains its sign.

For M = 2⁶³ − 1, place the centers at (0,0) and (M,1) with radii
M − 1 and 1. The gap is 1 / (√(M² + 1) + M). Its nearest binary64
value is 2⁻⁶⁴. The original native conversion returned 1.125 times
this value and reversing the radii gave 1.0625 times the value.
The [C++ adapter](cpp/exactcore_oracle.cpp) now compares nearest-even
roundings of both endpoints of CORE's 64-bit relative enclosure.
If they differ, an exact sign test can establish zero. Otherwise
it requests 256 bits of absolute precision. Remaining disagreement
gives status −8. A failed projection leaves the output untouched.
Even an agreed binary64 value loses information. Compute topology
from the exact predicates.

[Metric regressions](tests/geometry_2d.rs) cover the two orders,
integer ties, signed inputs and collapsed supports. The
[allocation probe](tests/native_allocations.cpp) checks failure
and retry. Run native calls serially. Precision requests impose no
total work or memory bound.

## Line, segment and plane workloads

The August campaigns and the current suite each include 29 discrete
betweenness, line, segment and plane queries. The current IDs are listed
in the [shared fixture table](src/relation_benchmark.rs) in the order of
the operation numbers below. Both report generators qualify older IDs.

| Archived ID | What the Rust path measured | Qualification |
| --- | --- | --- |
| `geometry2.between` | Last point against the segment between the first two. CORE tested the middle point instead. | historical-mismatch |
| `geometry2.line_relation_0` through `_4` | Point classification or a wedge and orientation pair | historical-proxy |
| `geometry2.line_relation_5` and `_6` | Axis direction by coordinate equality | divergent-family |
| `geometry2.segment_relation_0` through `_3` | Point or intersection class, or a wedge | historical-proxy |
| `geometry3.line_relation_0` through `_4` | Segment classification, squared cross product or orientation | historical-proxy |
| `geometry3.segment_relation_0` through `_3` | Point or intersection class, or orientation | historical-proxy |
| `geometry3.plane_relation_0` through `_7` | Different point and segment coordinates, or a single plane value in place of a second plane | historical-mismatch |

The old betweenness triple (0,0), (13,2), (6,1) is noncollinear. Both
orders fail the strict test. The new triple (0,0), (6,1), (12,2) puts the
query strictly between the endpoints. Exchanging the last two points
changes the answer.

The old second plane contained (4,5,−2), (4,5,19) and (0,0,7). It crosses
z = 0 along a line through the origin. The pinned oracle returned dimension
2 because it misclassified those planes as coincident. The current
plane-pair dimension case uses x = 4 against z = 0. Both paths return
1 for the common line. The ignored regression retains the original inputs.

A proxy can compute a useful intermediate or even a richer classification.
Its timing does not establish the cost of obtaining the named answer.
The old totals include these rows. The new cases check each final result,
including the reversed CORE line-side convention, and still carry the
known family limitations for planar lines and spatial planes. Use separate
output directories for the two generations of measurements.

## Spatial triangle observations

The [Rust queries](src/triangles.rs) preserve CORE's Booleans as
observations. Supply integer XYZ triples in A through F order. A
triangle needs a nonzero exact normal. The strict interior call
requires coplanar D even in builds that disable native assertions.
The containment call exposes CORE's response to an off-plane query.
A line needs two different points. A closed segment may be a singleton.

The [direct and retained calls](cpp/triangle_query.h) now prepare
only the requested operands. The direct path repeats validation
each time. The retained path validates once at construction.
Malformed arguments give −2. Invalid supports and off-plane strict
queries give −3. An exception gives −4 and caught allocation failure
gives −5. Retained constructors return null on failure.

**Unsafe clipping.** For triangle pairs, CORE tests edges of ABC
against DEF. Two vertices of ABC in the plane of DEF suffice to
enter the unsafe polygon clipper, even when the third vertex lies
outside that plane. The adapter checks all three edge possibilities
and returns −9 before the native call. This directional check follows
the native operand order. The memory sweep's separate dimension
operation clips coplanar triangles and refuses coincident support
planes during setup. A refusal says nothing about intersection.

**Known false hits.** Translate the unit right triangle with legs on
the positive X and Y axes from z = 0 to z = 1. Translate (2,2,0)
with it. The point stays outside since 2 + 2 > 1. CORE takes the
triangle normal (0,0,1) as a viewpoint in absolute coordinates.
After translation all three orientation tests vanish. Both closed
and strict queries then report a hit. The [tests](tests/geometry_3d.rs)
also cover an edge extension, disjoint dimension −1 interpreted as
true and off-plane containment.

A line parallel to an edge can also report a hit while entirely
outside the triangle plane. In the plane, the line y = x and the
segment from (−1,−1) to (5,5) both cut the triangle with vertices
(0,0), (6,0), (0,6) from (0,0) to (3,3). Both Boolean queries miss
that interval. The [standalone reproducer](CORE_BUG_REPORT.md#parallel-and-coplanar-triangle-cuts)
includes parallel directions, nearby crossings and a disjoint control.

Run small comparisons serially. Both native triangle-pair overloads
can lose allocated intersection objects. On the named Boolean pair,
eight direct calls left 101,440 tracked payload bytes live after
cache release. Eight retained iterations left 62,840 bytes after
fixture teardown and cache release. The parent produced the same
residuals. The [scaling report](MEMORY_BENCHMARK_REPORT.md) measures
the distinct dimension operation. Use isolated workers to bound the
lifetime of leaked native state.

## Spatial triangle workloads

The August 2026 latency and memory campaigns used the numbered IDs
`geometry3.triangle_relation_0` through `_6`. They shared triangle
A = (0,0,0), B = (13,0,0), C = (0,17,0) and points D = (3,4,−2),
E = (3,4,19), F = (19,19,3). Hyper classified D as off-plane for all
four point queries. The pinned oracle returned true for both containment
and strict interior when called with D outside the required plane.
For the line query, the archived Hyper runner tested the finite segment.
Both happened to hit. Treat rows 1, 3 and 5 as historical mismatches.
The published aggregate numbers still include those rows.

The current IDs below use the prefix `geometry3.triangle_`. The
[shared fixture](src/triangle_benchmark.rs) returns just ABC and D for
point queries. Linear queries add E and the triangle pair also adds F.
Only D varies. Each path now checks the indicated answer during measurement. This changes
the measured work even when the coordinates are unchanged.

| Old index | Current suffix | D | Expected | Geometric reason |
| --- | --- | --- | --- | --- |
| 0 | `is_coplanar` | (3,4,−2) | false | The plane has z = 0 |
| 1 | `contains` | (3,0,0) | true | Closed edge AB |
| 2 | `on_edge` | (0,4,0) | true | Finite edge AC |
| 3 | `inside` | (3,4,0) | true | Both coordinates positive and 17x + 13y = 103 < 221 |
| 4 | `intersects_segment` | (3,4,−2) | true | DE crosses at (3,4,0) |
| 5 | `intersects_line` | (3,4,2) | true | The hit lies behind D in the direction away from E |
| 6 | `intersects_triangle` | (3,4,−2) | true | Edge DE of DEF pierces ABC |

For the last row, AB has y = 0 and all of DEF has y ≥ 4. CORE reports
dimension −1 for AB against DEF and immediately returns true because it
uses that dimension as a Boolean. The same shortcut occurs for
`mesh.triangle_triangle_intersection.checked`, where AB has y ≤ 2 and
DEF has y = 4. In both fixtures DE really crosses ABC, but the native
Boolean returns before testing that edge. Agreement on these inputs
cannot validate the native algorithm. Keep the
`divergent-family` qualification on the named cases. The separate mesh
and scaling fixtures have their own inputs. Use a fresh Criterion directory
to avoid combining retired and current IDs in a single campaign.

## Historical manifest discrepancy

The older `audits/migration.json` covers 38,302 archived files. One of its
digests, for `workspace/EXACTCORELIB_AUDIT_PROGRESS.md`, differs from the file
in the pinned upstream commit. Both are retained unchanged. The provenance
record includes the expected and actual digests; the new import verifier checks
the pinned Git tree independently. Consequently the legacy
`consolidate-audits.py verify --archive-only --git-modes` still diagnoses this
pre-existing discrepancy. No other content or executable-bit discrepancy was
found in that legacy manifest.

The stack's [admission protocol](../../docs/admission.md) applies to new harness
work. The [properties ledger](../../docs/properties-status.json) tracks the
remaining exhaustive testing, archive revalidation, coverage, directed fuzzing,
formal proofs, and paper requirements.
