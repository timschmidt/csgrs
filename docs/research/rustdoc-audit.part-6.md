# Rustdoc audit records from 29 December 2026

[Return to the main audit](rustdoc-audit.md#trivariate-reductions-and-binary-images-29-december-2026)

## Trivariate reductions and binary images (29 December 2026)

On `f64cec50e94b6c7d7e44ecc3727d2cf2ed8e33ef`, checked P4, P6,
P8–P11, P18–P20 and P35–P37 for finite ragged power tensors,
selected real roots, exact arithmetic images and projection onto
a free output. The [migration](../MIGRATIONS.md#trivariate-reductions-and-binary-images-2026-12-29)
covers five Hypersolve entry points and their callers.

### Failures and acceptance witnesses

- Refusing the four-scalar power relation or thirteen-row Pascal
  table aborted the solver. The linear Horner initializer and first
  quadratic row also aborted (192, 312, 48 and 528 bytes respectively
  on this host). Check row reservations, copies, products and work
  status before publishing. Preserve invalid shapes, zero leading
  coefficients and unresolved division as separate outcomes.
- After refusing the output grid for z¹² at (2,3,5) and (2,3,6),
  Hypercurve lost the sum and product witnesses. Refusing the
  subsequent specialization also produced absence. The affine path
  returned positive after the refusal. A stopped slope proof for
  x−z at the same positive root of 2x²−1 lost the work failure.
  Propagate these failures through sign selection. An ordinary
  missing witness still permits another proof.
- Six solver tests cover the four aborts, later refusals, stopped
  work and retries. Reduce 1+x⁶ modulo x⁴−1 to 1+x². Check every
  coefficient of (x+y)¹² and (xy)¹², including stored zeros. For
  2x²=1 check 2(1+2t)²−(3+4t)² and all 21 coefficients of
  4(P+1)²−2 for P=1+⋯+t¹⁰. Resultant zeros still need incidence
  checks in the original equations.
- Three curve tests exercise image grids, later sign proofs and
  selected equations. For x positive with 2x⁴=1, reduce z−x⁴
  to z−1/2 with z free and to zero with z selected at 1/2.
  Deny equation, tensor and power rows independently. The bounded
  projection with degree ceiling two recovers just 1/2 on retry
  under both policies. Keep the original tensor for triple replay
  and consume the owned one for a pair. A failed reduction cannot
  trigger dense continuation or an approximate terminal.

### Review and qualification

Read all 4,204 lines of the three files identified in
`whole-files.txt` on the patched tree.

- `crates/hypercurve/src/bezier_offset/multivariate_sign.rs`
  (1,521 lines). Followed the zero shortcut, box filters, affine and
  binary image proofs, candidate order, linear endpoint signs,
  repeated cubic roots and exact division. Checked the eight-corner
  test for multi-affine boxes, Bernstein fallback, content removal,
  selected relations, symbolic attempts at eight bisections,
  factor depth, dense continuation and the policy receipt at
  terminal zero. Followed rank-four specialization into this path.
- `crates/hypersolve/tests/trivariate_arithmetic.rs` (1,551).
  Checked the rational grid bounds, ragged convolution, axis
  permutations, common factors and compositions. The reduction
  fixture has degrees (3,2,3). Assert them and retain four nodes
  on each free axis and both defining roots on the reduced axis.
- `crates/hypersolve/tests/exact_factoring.rs` (1,132).
  Checked trial limits, square roots, fourth-fiber rejection,
  product identities, constraint formulas, Taylor derivatives,
  anchor scaling and Pascal overflow. Bound the irrational square
  root's support before comparing at three points, check both
  bilinear degrees and enforce slice length and Taylor row bounds.
  Other files received review of affected paths only.

Hypersolve passed 4,273 runs across 18 test targets and doctests
in default and all-feature debug and all-feature release. Hypercurve
passed the same 169 selected tests in each configuration and 42
default and all-feature doctest runs. Matched expanded tests against
discovery for five solver targets and the two curve harnesses
(3,584 all features and 3,482 default). Both crates passed
all-target all-feature Clippy. Successful traces matched for four
curve queries and both constraint formulas. See the
[cost record](feature-tradeoffs.md#trivariate-reductions-and-binary-images-29-december-2026)
for traffic and downstream timing limits.

Built public and private docs with warnings denied under default
and all features. Checked links, fields, visible derived members
and 32 rendered pages. Paired hidden inventories still require
the generated index for compiler-supplied
`Eq::assert_fields_are_eq` (137 each for default and dispatch,
145 all features). Verified those annotated pages and links.
Formatting passed. Among 104,426 parsed declarations, found
102,605 literal docs, 1,818 inner module docs and three README
inclusions. Checked all 1,265 block-local declarations and 115
integration digests. Updated 59 locations among 4,931 local
interval candidates. Full CI was waived. Other builds and
whole-file reviews remain open.

Scalar payloads and earlier tensor construction remain outside
these reservation checks. In the patched tree, refusing the
coordinate lift in `selected_radial_rational_system` still gave
`Unsupported` between successful calls. The ordinary harness
reproduced it for the 13-entry x coordinate of (−2+4t¹²,0)
and the first 25-entry square row under both policies
(`exposed.sh`). This is a local issue. Verified the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against saved `e9b4e4af` failures and controls. No new upstream
run or finding.

Local evidence branch `rustdoc-trivariate-images-20261229` at
`2795d85352f0c0205f549d460d584b63d76f4f12` retains `docs/evidence/2026-12-29-trivariate-images`
(133 files, 762,888 bytes, digest `cccec89dc3072f72dff0ff5560a50e703f9d7e58c4240f382b0b2d61e1839c52`).

## Tensor lifts and radical arithmetic (29 December 2026)

At `709397ab21f46e1593f2f06f5b89cc218ba811aa`, checked the
Hypersolve coefficient kernels and their Hypercurve consumers against
P4, P6, P8–P11, P18–P20 and P35–P37. The domain here is finite
three-axis power grids, dense coefficients on aligned selected axes,
one or two formal square roots and the corresponding circle and
chord systems. See the [caller changes](../MIGRATIONS.md#tensor-lifts-and-radical-arithmetic-2026-12-29)
and [cost record](feature-tradeoffs.md#tensor-lifts-and-radical-arithmetic-29-december-2026).

### Denial, cancellation and retry

- For (−2+4t¹²,0), the parent returned `None` for a denied
  13-entry lift or 25-entry square row and supplied both tensors
  after cancellation. In the selected radial circle query the
  refusals gave `Unsupported` under both policies. The new
  `trivariate_lift_and_product_refusal` checks ragged padding,
  bivariate embedding, a cancelling determinant with nominal
  extents and every coefficient of 4−16t¹²+16t²⁴. Stopped work
  must also block scale, addition and weighted summation.
- In `radial_target_lift_and_square_retry` the circle comes from
  two independent selected quadratic sources. Count the matching
  allocations in the completed prefix before refusing each target
  row. Require `StorageUnavailable` and retry against the same
  sources. Check the chosen branch, both incidence components
  and the projection by substituting t¹² into the degree-one case,
  including each intervening zero. The respective rational product
  counts stay at 3,029 and 76,784. In separate warm runs each of
  the four complete traces and all 13 tensors per case matched.
- The original dense weighted sum and signed product aborted
  in separate processes on a refused 104-byte extent row.
  `dense_radical_batch_extents` exercises both checked reservations
  at rank 13. A coefficient limit must still give
  `BudgetExhausted` with a growth receipt. Check the weighted
  coefficients and square independently on retry.
  `radical_weight_rows_refusal` denies each list of weighted
  references. `output_relation_refusal` reduces (1+x²)t to 3t
  modulo x²−2 after a refused row and checks cancellation with
  no sources.

Keep the first arithmetic reason at typed boundaries, including
native speed validation, chord coordinates, tangent projections
and free-output reductions. The shared nested expression keeps
the speed or pair root inside the signed contact radical.
Conjugate zeros remain candidates pending selected-sheet replay.
The inherent dense operations still have optional results. A
failed aligned dense operation can be classified by the work
scope only after its shape and inputs have been checked.

### Whole-file review

Reviewed 2,167 lines across five files. Paths, lengths and hashes
are in `whole-files.txt`. Other files received affected-path review.

- `crates/hypersolve/src/classification.rs` preserves reasons on
  conversion and early return. Pairing completed outcomes gives
  precedence to work, storage and unsupported input in that order.
  The ordering projection requires approximate terminals disabled.
- `crates/hypersolve/src/radical_expression.rs` separates checked
  copies from arithmetic. Followed the mixed terms in multiplication
  and squaring, the second norm and the final source reductions.
  Omitting an absent generator avoids a redundant square. A
  vanishing radicand factor cannot simply be divided out.
- `crates/hypersolve/src/tensor_support.rs` packs the output power
  fastest. Repeated embedding indices add exponents and accumulate
  coefficients. A missing power yields a zero grid whereas a
  scalar has no last axis. Tuple and output reductions share strict
  division and check work even on identity paths.
- `crates/hypersolve/src/selected_polynomial_field/definition/replay.rs`
  uses only the admitted prefix. Rechecked native isolators,
  nonnegative speed squares, positive extension radicands, shared
  field authority and the original denominators. Even unused nodes
  precede output publication. Negative denominators still depend
  on optional native scaling.
- `crates/hypercurve/src/bezier_offset/conversion_tests/chord_tangents.rs`
  checks the two secant contacts, reversal, cancellation and
  neighboring signs, double roots, coefficient limits, refused
  endpoint queries, radial adjacency and qualification from either
  operand.

### Qualification

Hypersolve passed 1,485 all-feature debug, 1,450 default debug and
1,485 all-feature release cases including doctests across 22 test
targets and documentation. Hypercurve passed 233 all-feature debug,
232 default debug and 233 all-feature release selections plus 42
doctest runs. The extra all-feature case checks projection dispatch.
Ran the sole ignored driver separately in release. The independently
selected oblique chord cap retained one loop after the first bevel
offset. The second produced eight fragments both directly and from
the prebuilt first result. These counts check completion only.
Matched discovery with expansions for five solver targets and
3,585 all-feature and 3,483 default curve tests.

Both crates passed all-feature all-target Clippy and default and
all-feature public and private Rustdoc with warnings denied.
Checked fields, links, derived members and 36 rendered pages.
The crate-specific checks passed for solver public exports and
curve private pages in both configurations, plus all-feature
curve exports, test helpers and expanded registrations.
Hidden inventories required annotations for 137 compiler
`Eq::assert_fields_are_eq` methods each in default and dispatch
and 145 with all features. Verified the generated pages and anchors.
Formatting passed. Resolved 104,427 parsed declarations as 102,606
literal docs, 1,818 inner module docs and three README inclusions.
Checked 1,265 local declarations and 115 integration digests.
Refreshed 89 locations among 4,931 local interval candidates.
Other configurations and manual reviews remain open. Full CI
was waived.

A separate scratch observation on 3−2t+t² with no source axes
(`nextprobe.sh`) found that the single-component recursive
projection still returned a tensor after cancellation. The
enclosing scope rejected the result. A refused three-scalar
packing row returned `None`. Both ordinary retries preserved
the coefficients and field. The Hypercurve crossing path in
`recursive_projective_polynomial_parameters_with_crossing`
maps projection absence to `Unsupported`. This remains open.

The new failures belong to this stack. Checked the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) against
the saved `e9b4e4af` evidence, including all 20 serial IDs,
40 failed assertions, four controls and the separate R7 probes.
No upstream rerun or new upstream finding.

Local evidence branch `rustdoc-tensor-lifts-20261229` at
`e72fa84d05718becd48fb7a8289871e2b2910842` retains `docs/evidence/2026-12-29-tensor-lifts`
(133 files, 702,875 bytes, digest `a41afc067a4effc66869d6a55e65e9f5a7017d9d948dbca8c74d1ae32ced4043`).

## Recursive quadratic projection (29 December 2026)

Audited recursive coefficient arithmetic, projection, replay and
the Hypercurve callers on `21bab3aa322c0aff839c4c8f29a939375f41c9fd`.
P4, P6, P8–P11, P18–P20 and P35–P37 apply to finite ascending
coefficient rows in a common tower with a selected base, up to two
base speeds and successive positive square roots. See the
[caller changes](../MIGRATIONS.md#recursive-quadratic-projection-2026-12-29)
and [cost record](feature-tradeoffs.md#recursive-quadratic-projection-29-december-2026).

### Refusal, cancellation and retry

- On 3−2t+t² the parent lost the reason for a refused packing row.
  A cancelled call returned a tensor to its caller inside the work
  scope even though the outer scope rejected the result. Test both
  entry cancellation and cancellation during packing. Include
  identity lifts and scaling by one. Retry the original borrowed
  row and require all coefficients and the original field.
- In the mixed norm of t−√2, refuse each of four product, scaling
  and difference buffers. Require t²−2 on retry. The selected sheet
  must still be checked. In Hypercurve the parallel expression
  t+√2 has the same norm and the other root. Check the empty
  cache after refusal and work denial on both cold and warm paths.
  The parameter tests retain the positive solution of 2t²−1 and
  its complement after refusal, isolation and chart transfer.
- For t−1 with zero, one and two additional subtracted generators
  √2 and √3, check the three candidate rows and selected signs
  under both policies. Rational multiplication counts were
  0, 5 and 21. No terminal approximation occurred. Saved traces
  matched across revisions. Borrowing the two inputs saved one
  16-byte reservation per case.
- An incompatible embedding may decline. A refused copy cannot.
  Test this distinction and work denial before publishing an
  image. Replaying 3/(−2) on the parent reported
  `ConstructionUnavailable` when either sign reversal lost its
  last coefficient buffer. Both policies now require
  `StorageUnavailable`, followed by the exact relation 2x+3 = 0.
- Preserve uncertainty through curve decisions, including the
  rational diameter path. An intermediate build converted work
  exhaustion there into a curve error. The existing
  `recursive_rational_diameter_requires_live_work` caught it.
  Rechecked the corrected decision directly and in the matrix.

### Whole-file review

Reviewed 3,147 lines in the ten files below. `whole-files.txt`
records their hashes. Other touched files received affected-path
review only.

- `crates/hypersolve/src/classification.rs` preserves solver
  reasons at decision boundaries. Rechecked both the early
  returns and the priority for combined uncertainties.
- `crates/hypersolve/src/recursive_quadratic_field/polynomial.rs`
  checks common ownership and the powers of each homogeneous
  coordinate. At zero weight only the highest form contributes.
- `crates/hypersolve/src/recursive_quadratic_field/projective_scalar.rs`
  validates a positive denominator before enclosure and ordering.
  A local quotient can remain valid even when there is no inverse
  modulo the entire source polynomial.
- `crates/hypersolve/src/selected_polynomial_field/normalize.rs`
  and `crates/hypersolve/src/selected_polynomial_field/definition/replay.rs`
  retain the denominator sign and propagate scaling failures.
  Traced source authority, defining relations, extension choices
  and replay of the admitted prefix before output publication.
- `crates/hypersolve/tests/tensor_sign_storage/selected_rows.rs`
  covers selected and recursive row failures, local inverse
  normalization, stopped work, replay and retry.
  `crates/hypersolve/tests/recursive_polynomial_substitution.rs`
  and `crates/hypersolve/tests/surface_polynomial_maps.rs`
  exercise cubic and nested radical substitutions, isolation of
  a resulting contact, Bernstein identities, spline spans and
  evaluation with a shared denominator.
- `crates/hypercurve/src/storage.rs` distinguishes proof errors
  from declined decisions and checks reservations before writes.
  `crates/hypercurve/src/bezier_offset/polynomial_field.rs`
  imports native roots, selected fibers and recursive quotients.
  A separate observation below covers the remaining axis loss.

### Qualification

Hypersolve passed 1,494 all-feature debug, 1,458 default debug
and 1,494 all-feature release cases including doctests. Hypercurve
passed 405 all-feature debug, 404 default debug and 405 all-feature
release selections plus 42 doctest runs. Compared expanded tests
with discovery for six solver targets and all 3,586 all-feature
and 3,484 default curve tests. Ran the three ignored drivers in
release. The five oblique chord cap modes completed with checksums
1, 1, 8, 8 and 1. Those are completion checks only.

The K06 center import diagnostic passed. The separate comparison
test **failed** after 3,952.62 seconds for the two-test run.
Fourteen cases certified agreement. The general route reached
the unchanged 120-second deadline above and below the ellipse
center under both policies. The kernel certified all four.
Matching and repeated samples have no such deadline. The two
initial general calls on the center line took 115.288 and
115.381 seconds. The completed contact counts and certainty
and the four incomplete case labels match the
[16 December diagnostic](rustdoc-audit.md#hypercurve-k06-contact-benchmark-16-december-2026).
No different points were reported. The incomplete cases remain
open and are excluded from the completion count.

All-feature all-target Clippy and default and all-feature public
and private Rustdoc passed for both crates with warnings denied.
Checked rendered links, fields, exports and 50 page hashes.
Raw inventories exposed compiler-generated
`Eq::assert_fields_are_eq` without prose, 137 each in default
and dispatch and 145 with all features. Verified annotations
and anchors separately. Formatting passed. The source inventory
counted 102,612 literal comments, 1,818 inner module docs and
three included READMEs on 104,433 declarations. Verified 1,265
block-local declarations and 115 integration hashes. Updated
157 locations among 4,931 local interval candidates. Manual
review and other configurations remain open. Full CI was waived.

In a scratch export, refusing the two coefficients of the axis
for the positive solution of 2t² = 1 reached
`selected_field_bezier` as `Unsupported` under both policies
(`nextaxis.sh`). Both retries were positive. This loss occurs
before the typed recursive import.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the saved `e9b4e4af` runs, including the 20 serial IDs,
40 failed checks, four controls and the separate R7 results.
No upstream rerun or new upstream finding.

Local evidence branch `rustdoc-recursive-projection-20261229` at
`b703dc210e6c57fd02e04270ff6504253479c2c6` retains `docs/evidence/2026-12-29-recursive-projection`
(141 files, 1,011,499 bytes, digest `833e523c7431dcf7c01593cbe4d22ae98acc4053e35d12daea37d464bc705e5a`).

## Selected native root import (29 December 2026)

At `a77057cd900b832ae5d8b5be58bfeccecc116472`, Hypercurve imported the positive
root of 2t²−1 into a selected polynomial field by constructing
the rank-one tensor [0, 1]. This fixed shape has one valid axis
and nonempty coefficients. A failed reservation cannot indicate
an unsupported geometric input. P6, P8–P11, P19–P20 and P35–P37
require an explicit reason and a retryable source.

The [projection observation](#recursive-quadratic-projection-29-december-2026)
reached `Unsupported` under both policies. Isolated the import
after source selection so the test can refuse the one-word extent
and the two-scalar coefficient row directly. Counting all prior
one-word allocations through selection was unstable as caches
warmed. The first test with the old conversion in the isolated
import failed with `Uncertain(Unsupported)`. The wider pre-fix
selection had 83 passes and that one failure.

`selected_axis_import_refusal` now requires `StorageUnavailable`
for each row and `BudgetExhausted` for stopped work. Check the
defining equation and the sign separately under both policies
after importing the same base again and after returning through
the parameter entry point. The typed conversion is specific to
the fixed axis. An arbitrary axis call can still have an invalid
rank, axis index or coefficient row.

### Whole-file review

Rechecked 726 lines in three files. The last three hashes in
`axisverify.log` identify the reviewed source.

- `crates/hypercurve/src/bezier_offset/polynomial_field.rs` keeps
  the root attached to the native field. Traced the singleton
  import into both fiber coordinates and the scalar fallback
  after projective promotion. Only successful paired values
  populate the selected fiber cache.
- `crates/hypercurve/src/selected_field.rs` evaluates rows by
  Horner steps, checks the original denominator, joins values
  in operand order and gives stopped work precedence at the
  curve boundary. The optional constructor adapter maps absence
  to unsupported input, which made it unsuitable here.
- `crates/hypercurve/src/polynomial_point/selected_root.rs`
  checks every coefficient query including trailing zeros.
  A singleton selector must agree with both bounds and satisfy a
  nonzero equation. Both empty and explicit zero substitutions
  pass through chart validation before reporting a component.
  Candidate and coefficient copies still need a storage review.

### Qualification

The focused groups passed 84 all-feature debug, 83 default debug
and 84 all-feature release tests. Repeated the broader projection
selections on the same binaries. The 406, 405 and 406 passing
cases respectively include all prior cases and the new refusal
test. The focused and broader groups overlap. Also checked the
field adapter and zero chart tests in all three builds, 42 release
doctest runs, the analytic contact region Boolean, center imports
and all five oblique chord cap driver modes. The separate K06
route comparison belongs to the preceding projection build.

Hypercurve all-target all-feature Clippy and public and private
Rustdoc passed with warnings denied. Checked the new private
page in both configurations and verified fields, links, exports,
derived members and discovery against all 3,587 all-feature and
3,485 default expanded tests. Formatting and the source scan
passed. Of 104,435 declarations, 102,614 had literal comments,
1,818 had inner module docs and three included READMEs. All
1,265 block-local declarations had docs. Checked 115 integration
digests and the unchanged 4,931 local interval candidates. Full
CI was waived. This is a local import fix with no upstream CORE
finding.

Local evidence branch `rustdoc-native-axis-20261229` at
`3fdde5cce385f12c3aca15fdbd4ead240165289f` retains `docs/evidence/2026-12-29-native-axis`
(56 files, 395,609 bytes, digest `bb3a6b9435cfcf2a6a378ed53d0740a9b96d0e41015a4f14badb17fe5bd336e2`).

## Selected root and fiber rows (29 December 2026)

Hypercurve owns the conversion from source-bound queries to
selected field values and back to retained point recipes. Reviewed
`5e32d4a4b3c857bfa5b61807735fe1920fb8f274` under P4, P6, P8–P11,
P18–P20 and P35–P37. Inputs include ascending coefficient queries,
ragged bivariate fibers over a selected abscissa, exact singletons,
open isolators and chords whose endpoints can occupy different
fields. Each denominator guard applies even to a trailing zero.

At (2,3), use the seven coefficients −3, 0, 3, 0, 0, 0, 0,
each divided by the source ordinate. The equation reduces to
t²−1 on [−2,2]. Refusing the second seven-query recipe aborted
the parent process on a 504-byte allocation. The same allocator
probe now returns an intersection blocker with
`StorageUnavailable` (`red.log` and `recovery.log`).
The regression also refuses the field row, isolation copy and
point output, interrupts publication and retries on the same
sources. Both signed solutions must survive replay. Another
fixture puts 0/(x−2) last and requires a pole on that same
source, including on reconstruction.

Also reproduced a distinct loss in the optional projective import.
For u = α with 2α² = 1, α positive, padded the equation to thirteen
x rows. Both policies reported a refused temporary column but
returned `Ok(None)` on refusal of the tensor copy (`nextaxis.log`).
The test with the required outcome failed before the correction.
A positive ordinate degree guarantees a nonempty column. The
rank-one tensor on axis zero has exactly its length, so no
shape or product overflow can explain a failed construction.
Both refusals now return `StorageUnavailable`, leave the local
and global caches cold and permit retry. The retry checks
2u²−1 = 0, u > 0 and reuse of the successful owner.

### Whole-file review

Reviewed 3,788 lines in ten files under `crates/hypercurve/src/`.
`whole-files.txt` records their hashes.

- `curve_point/rational.rs` borrows a guarded recipe for field
  evaluation. Checked copies own both grids and share the operand
  history. `polynomial_point/joint.rs` uses the same operation to
  recover a complete root definition.
- `polynomial_point/selected_root.rs` evaluates each query before
  joining its field to the prefix. Isolation takes a private copy.
  Reconstruction moves its owned row. A candidate borrows the
  common values and copies them only to adjoin a generator.
  The positive root of t²−2 exercises this latter copy.
- `selected_field.rs` reuses one column for successive powers of
  y, padding missing entries in x order and keeping high zeros.
  `bezier_offset/polynomial_field.rs` and
  `polynomial_point/selected_fiber.rs` use that specialization.
  Checked y³ = x at x = 1/2 on the native route and y² = 2x over
  the selected query 1/2. The latter mixes an interval and an exact
  selector. Invalid later selectors cannot publish an earlier point.
- `polynomial_point/known_fiber.rs` embeds the ordinate first and
  transports its working polynomial in place before counting
  distinct roots. A failed embedding discards the mixed row.
- `bezier_offset/algebraic_chord/selected_points.rs` aligns four
  coordinate pairs in a fixed array in the original join order.
  Checked the positive speed 5 for direction (3,4) and the crossing
  of y = x with y = 2−x. Refusals leave the affected cache cold.
  A later denial must also block reuse of a successful entry.
- `curve_point/definition.rs` keeps a traversal-local memo for
  shared sources. Each entry keeps the original point alive as well
  as the validated result. Checked the coordinate owner and the
  separate encoder lookup in `svg/exact/graph/points.rs`. The
  checked-source path skips predecessor replay, with the current
  selector and guard checks still required.
- `test_support.rs` shares the storage and dispatch assertions.
  Both policies exercise the paired roots, ragged query fiber and
  displaced endpoint. The extra irrational generator test runs
  under strict predicates.

Scoped checks cover the helper move in `bezier_offset.rs`, the
projective import in `bezier_offset/selected_fiber.rs` and its new
test in `bezier_offset/selected_fiber/budget_tests.rs`. The storage checks
cover these buffers and the selected intersection cache owner.
Shared joint point owners and scalar internals still have separate
allocation requirements. No public signature changed.

### Checks and limits

The eight new regressions run in both feature configurations.
The final Hypercurve filters passed 287 tests with all features
in debug and release and 283 in default debug. Each filter
selected three ignored drivers. The release analytic contact
region Boolean and K06 center import drivers passed separately.
The rejected K06 alternative route comparison was not repeated.
Its earlier deadline outcomes remain in the
[projection record](#recursive-quadratic-projection-29-december-2026).
The first integration run started before the chord owner change
and was stopped. The final 37 release integration targets passed
401 tests with all features and 310 with default features. The default
build excludes the SVG-only `fiber_point_incidence` and
`svg_selected_replay` suites.
The three csgrs SVG polynomial replay tests passed. Each Hypercurve
doctest configuration passed 16 examples and five compile-fail
cases. The owner waived full CI.

All-feature all-target Hypercurve Clippy, formatting and both
public and private documentation builds passed. Checked fields,
links, derived members and exports. For hidden items the raw
checker still flags only compiler-generated Eq assertions.
Verified their indexed companion pages on both sides of the
Hypercurve and Hypersolve boundary. Hypercurve had 40 default,
45 all-feature and 40 dispatch entries. Hypersolve had 97, 100
and 97. An extra check looked for a test body in the
test-helper Rustdoc JSON. That build includes the helpers but
omits the harness functions. Checked the eight functions in
both compiler expansions and test lists, with the two shared
helpers in JSON. All 3,595 all-feature and 3,493 default
discovered tests had docs.

The repository scan found 102,629 literal comments among 104,450
declarations. Checked the remaining 1,818 inner module comments
and three included READMEs separately. All 1,265 block-local
declarations had comments. Verified 115 integration digests
and refreshed the changed interval locations among 4,931 local
candidates, preserving the historical and external suffix.
The first ledger check caught a stale digest after the cost
entry changed. Rechecked its figures, updated the integration
register and verified all 115 hashes again. The repository budget
and 104 integrity tests passed on retry. These counts do not
establish a repository-wide semantic audit.

The [cost record](feature-tradeoffs.md#selected-root-and-fiber-rows-29-december-2026)
compares six certified dispatch snapshots and 360 paired runs
of the six extruded L cuts. Early samples preceded the column
correction. The benchmark rejected an existing output filename
on restart. Moved those samples aside and ran both series again
using fresh files.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived `e9b4e4af` evidence. The 20 serial IDs,
40 failed checks, four controls and separate R7 results agree.
No upstream run or new CORE defect was involved.

Local evidence branch `rustdoc-selected-root-rows-20261229` at
`a895f028a6b254cc71460600cc68e7b9e0618d2d` retains `docs/evidence/2026-12-29-selected-root-rows`
(131 files, 794,918 bytes, digest `7b420f616f23d9daa6681281e926dbc6da6c712a7e38ad4b5a9ba043f616cffa`).

## Joint polynomial point owners (29 December 2026)

Hypercurve owns the selected point, its defining queries and the
chain of rational maps applied to it. Reviewed
`9a3e917a18900cf485452a1c949a983a66ed1728` under P4, P6, P8–P11,
P14, P18–P20 and P35–P37. The domain here includes a pair of
guarded bivariate queries from different sources, selected roots
and ordinates, native fibers and finite maps whose denominators
are proved nonzero on the selected point. An enclosure can still
straddle a pole and require refinement.

Select x from (2,3) and y from (5,7). On the parent, refusing
the 392-byte joint recipe, the 80-byte point or the 48-byte
x-grid allocation aborted three independent processes. The
same probes with the revised owner layouts returned
`StorageUnavailable` and exited normally (`direct.log`,
`finalrecovery.log`). Joint bounds also discarded field errors
at the classification boundary. They now use the point error
mapping shared with refined native fibers and construct both
box corners fallibly. The shared map chain still releases
unique ancestors iteratively, stopping at a shared prefix.
Circle and chord callers borrow the original rational queries
until their checked copies are retained.

Seven new tests exercise refusal, cancellation, reuse, enclosure
and replay. They check (2,7), its translated image (3,7), the
affine value 20, a zero circle residual, both solutions of
y² = 1 over x = 2 and a line image satisfying (x−1)³ = 4
and y = 1. An identity quotient with denominator 1+x checks
both stages of rational box evaluation on [1,2] × [2,3].
An initial test required a singleton too early. It now asserts
the first dyadic enclosure and the singleton after two refinements.
A chord constructor bypassed the native line path, so that
fixture now evaluates a native line. The old weak observer
failed to compile with the new owner. Its replacement checks
shared identity, the owner count before and after dropping the
refinement, and successful exclusive recovery of the original.

Reviewed all 3,137 lines across seven files.

- `crates/hypercurve/src/polynomial_point.rs`
- `crates/hypercurve/src/polynomial_point/joint.rs`
- `crates/hypercurve/src/polynomial_point/storage_tests.rs`
- `crates/hypercurve/src/storage.rs`
- `crates/hypercurve/src/rational_map.rs`
- `crates/hypercurve/src/polynomial_curve_selected_chord.rs`
- `crates/hypercurve/src/polynomial_curve_selected_circle.rs`

`whole-files.txt` identifies those versions. The chord section
substitutes both affine coordinates by Horner evaluation, tests
branch incidence and leaves active chord clipping to
`polynomial_curve_chord.rs`. A shared line and isolated endpoint
contacts on a different component require separate outcomes.
The circle section clears powers of 1+t² on [−1,1]. Only the
right chart owns seam endpoints. Checked tangency through a
similarity and the reuse of selected center dependencies.
`curve_corner_cuts.rs` retains interior cuts for a positive
trim and blocks extension of a finite polynomial branch.
Earlier coefficient buffers and result vectors in these section
solvers still have unchecked allocations.

In the other nine Rust files in `paths.txt`, reviewed the affected
constructors, callers, failure conversions, docs and lifetime test.
Updated the interval candidates for this change and preserved all 3,526
historical and external rows. The 115 integration digests match.

The tracked Rust scan found 102,643 literal docs in 104,464
declarations. Checked the other 1,818 module declarations
against inner docs and three inclusions against their READMEs.
All 1,265 local declarations had docs. Default and all-feature
Hypercurve public and private Rustdoc passed with warnings denied,
including link, field and derived-method checks. Expanded test
membership matched 3,500 default and 3,602 all-feature tests.
Paired hidden-item runs with Hypersolve covered defaults, all
features and dispatch tracing. Each raw derived-method check
returned 1 solely for generated `Eq::assert_fields_are_eq`.
The companion indexes cover all 137, 145 and 137 respective
occurrences. These inventories do not establish semantic coverage.

Formatting, Hypercurve all-target all-feature Clippy, 32 focused
tests and 21 doctests in each feature configuration passed.
Filtered library runs passed 372 default debug and 377 each
in all-feature debug and release. Two ignored drivers passed
separately in release for analytic contact Booleans and K06
center imports. The historical K06 route comparison was omitted.
The 44 Hypercurve release integration targets passed 474 cases
with all features and 361 with defaults. Four targets require SVG
and ran only in the first group. All three downstream csgrs
polynomial SVG replay tests passed.
The [tradeoff entry](feature-tradeoffs.md#joint-polynomial-point-owners-29-december-2026)
records 22 matching certified dispatch traces, retained heap
requests and the six-cut comparisons. Full CI was waived for
this session. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the saved `e9b4e4af` runs for 20 serial IDs,
40 failed checks, four controls and the separate R7 results.
This check used the archived runs. There was no new CORE finding.

Local evidence branch `rustdoc-joint-points-20261229` at
`e6a8fa22141769b4e116df11bfba125f93381309` retains `docs/evidence/2026-12-29-joint-points`
(105 files, 729,928 bytes, digest `681871dc68fa5eb5acb2a8effa4f9fdf95a68db52ff05f7547540755c77e086c`).

## Polynomial chord and circle sections (29 December 2026)

Hypercurve owns the coefficient rows, selected root queries and
contact lists used to intersect an implicit graph with a finite
chord or a circle. Reviewed `1959b509e0176dc790bb65b99b58a63851839f7f`
under P4–P6, P8–P11, P14–P20 and P35–P37. Inputs retain the
selected branch and its endpoint fields, original pole guards and
active source domain. The circle path requires a positive radius
and a certified similarity view. Whole chart components still
need an overlap solver.

Three independent processes on the parent aborted on refused allocations
in the section solvers. The probes in `parentrows.log` and
`finalrows.log` isolate each request. The regression tests retry on the same
sources. All three refusals now block implicit polynomial
evaluation with `StorageUnavailable` and return control to the caller.

- A three-term row multiplied by 1+2t requested a 288-byte output.
  The solver now extends its owned row before replacing any entry.
  The scratch allocator also refuses the revised resize request.
  Checked the ascending result 1,4,7,6 and a zero slope with its
  trailing slot retained. For x = 1+2t and y = 2+3t, the coefficients
  of y²−x are 3,10,9. Each Horner row starts fallibly. The first
  nonempty row transfers its buffer to the result.
- Restricting 2y−1−2x⁶ to y = 0 requested 336 bytes. A probe around
  the whole operation first hit a different allocation of the same size.
  The decisive comparison arms the allocator just around the
  restriction. A failed optional proof must stop the section.
  A retry separates the graph from y = −1. On y = x, a vertical
  chord through the origin and a horizontal chord starting at
  (1,1) exercise opposite crossing signs and two publication paths.
- The circle identity table requested 48 bytes before the first
  product. The table now reserves degree plus one slots, including
  degree zero. Valid rank-three chart operations have matching axes
  and nonempty inputs. After checking for exhausted work, a missing
  tensor indicates unavailable shape or coefficient storage.
  The existing coefficient-bit refusal still reports the work limit.
  On y = 1/2 the cleared equation −1+2t−t² gives a repeated seam
  root at 1. A refused or cancelled contact cannot publish an empty
  answer. The retry checks the unique point (0,1/2) through replay.

### Section review and remaining scope

Reviewed 2,480 lines across five files. `whole-files.txt` records
the reviewed versions.

- `crates/hypercurve/src/polynomial_curve_selected_chord.rs`
  preserves ragged coordinate and derivative grids and borrows
  the original affine coefficients throughout Horner substitution.
  The previous high product is added on the left in ascending order.
- `crates/hypercurve/src/polynomial_curve_selected_circle.rs`
  checks power tables, each center-coordinate grid and both chart
  results. Only the right chart owns the common seam. Retained
  numerators and denominators keep their original row structure.
- `crates/hypercurve/src/polynomial_curve_chord.rs` chooses world,
  source or selected supports inside the strict predicate pass.
  Checked clipping before nonlinear inverse transport, singleton
  incidence and orientation under traversal and operand exchange.
- `crates/hypercurve/src/polynomial_curve_mapped_chord.rs` keeps
  zero-resultant evidence per axis and immutable request. Projection
  gaps and the checked simple-root slab determine component membership.
  Mapped coefficient grids, derivatives, copies and section growth
  still have unchecked allocations.
- `crates/hypercurve/src/polynomial_curve_mapped_components.rs`
  checks the selected factor and revalidates each potential pole
  on the active source. A constant image with deleted parameters
  keeps open ends at those holes.

In `crates/hypercurve/src/polynomial_curve.rs`, reviewed the new
storage check and its callers, the two-axis fallback, constant-image
dispatch and resource propagation. Scope excludes a general storage
guarantee for scalar payloads, point internals and elimination.
Updated the three shifted interval candidates and preserved the
3,526 historical and external rows. All 115 integration digests match.

### Section verification

Formatting, all-feature all-target Hypercurve Clippy and 31 focused
tests passed. The filtered library suites passed 122 default debug
and 123 each in all-feature debug and release. Two K06 cases were
ignored in those suites. Ran the center imports and the long
analytic contact Boolean driver separately in release. The historical
K06 route comparison was omitted. Full CI was waived for this session.
The 49 release integration targets passed 507 cases with all
features and 371 with defaults. Six targets require SVG and
ran only with all features. All three downstream csgrs replay
tests passed. The parent and edited builds produced identical
SVG bytes for a cut chord, a chamfer path and a trimmed branch
(18,721, 27,220 and 21,444 bytes respectively). Each document
passed geometry and deterministic re-export checks in a fresh
receiver. The archive keeps one copy of each. An initial export
check looked for an outdated scratch filename. After correcting
the verifier it matched both compiled lists and expansions.
See the [tradeoff entry](feature-tradeoffs.md#polynomial-chord-and-circle-sections-29-december-2026)
for dispatch, allocation, size and timing comparisons.

The tracked declaration scan found 102,651 literal docs in 104,472
declarations. Verified the 1,818 inner module docs and three README
inclusions separately. All 1,265 block-local declarations had docs.
Hypercurve default and all-feature public and private Rustdoc passed
with warnings denied, including field, derived-method and link checks.
Each configuration passed 21 doctests. Expansion matched 3,507 and
3,609 documented compiled tests respectively, including all seven
new regressions. In paired hidden-item runs with Hypersolve, the raw
derived checks returned 1 only for compiler-generated
`Eq::assert_fields_are_eq`. Matched all 137 default, 145 all-feature
and 137 dispatch entries to companion indexes. Semantic review
remains separate from inventory coverage.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived `e9b4e4af` probes. The 20 serial IDs, 40 failed
checks, four controls and separate R7 outcomes agree. This review
added no upstream finding and used the existing C++ runs.

Local evidence branch `rustdoc-section-rows-20261229` at
`42af08071c7e10d7b4058d1c538cf1d492baac50` retains `docs/evidence/2026-12-29-section-rows`
(112 files, 946,321 bytes, digest `f44380047ae918e49cdb0b488cc588f996f30c02185a5a4cb885dfe55402147d`).

## Mapped polynomial sections (29 December 2026)

At `0be24fc7da88c7b82709716d4b7a548095f4d58c`, Hypercurve owns
the pullback of a selected line through retained rational maps
and the exact point owners used to construct coordinate levels.
Reviewed under P4–P6, P8–P11, P14–P20 and P35–P37. The source
is a selected simple graph on its active interval. Its image may
fold. A coordinate level can meet several source parameters,
contain a component or contain no admissible image. The caller
checks both coordinates before accepting a point preimage.

Four isolated allocator refusals on x86-64 terminated the parent
with status 134. In `finalrows.log` all four children return
`StorageUnavailable` for the implicit polynomial family. No
recovery depends on catching an abort.

| Refused request | Bytes | Reported operation |
| --- | ---: | --- |
| One outer row of a lifted real constant | 24 | Evaluation |
| Four empty rows in a selected linear combination | 96 | Evaluation |
| Seven rows in a copied numerator | 168 | Evaluation |
| First point owner of a vertical chord support | 104 | Intersection |

### Mapped section review

Checked the changes against the preceding file review and verified
the unchanged text against the parent hashes. The five files in
`whole-files.txt` cover 2,070 lines including the new tests.

- `crates/hypercurve/src/polynomial_curve_selected_chord.rs`
  shares the checked constant lift with the mapped path. The
  selected point supplies the field even for zero coefficients.
- `crates/hypercurve/src/polynomial_curve_mapped_chord.rs`
  reserves both levels of each ragged grid and moves the finished
  ordinate difference into the line. Checked products, partials
  and copies preserve coefficient order. A work or storage error
  in optional tangent classification still stops publication.
- `crates/hypercurve/src/polynomial_curve_mapped_components.rs`
  retains its original component and pole tests. A zero ordinary
  resultant belongs to one axis of one immutable request. It
  cannot by itself establish membership in the common component.
- `crates/hypercurve/src/polynomial_curve_chord.rs` uses the
  directed coordinate support in both world and source charts.
  Refusing either owner leaves both selected endpoints reusable.
  The tests check both directions from the algebraic ordinate
  satisfying y³ = 1/2 and the rational ordinate 2.
- `crates/hypercurve/src/polynomial_curve_mapped_chord_tests.rs`
  checks the stored zero in 3(x+y)+3(2xy−x)+3 and the empty row.
  It distinguishes numerator refusal during evaluation from a
  later refusal in rational query construction. At the crossing
  of y=x with x+y=1, cancellation discards the contact. A retry
  recovers the negative determinant sign and the exact midpoint.

For (t²,t), x=1/4 selects ±1/2. An original denominator 1+2t
removes only the negative root. A separate selected field
supplying x=1/2 gives both signs of the ordinate with square 1/2
after replay. For (1/2,t/2), the x level is common. A failure
solving y=1/4 blocks the request and a fresh retry returns t=1/2.

Reviewed the affected portions of
`crates/hypercurve/src/polynomial_curve.rs` and
`crates/hypercurve/src/segment.rs`. Both axis callers now use
`Axis2`. Only an unsupported first section permits trying the
other axis. Shared point construction checks work and retains
the ordinary line validation. The three shifted interval records
preserve the historical and external suffix. All 115 integration
digests match. Coverage here excludes general allocation safety
inside scalar operations, selected coefficient clones and solver
workspaces.

### Mapped section verification

Formatting, all-target all-feature Hypercurve Clippy, six focused
regressions and filtered library runs passed. The latter ran 126
default debug and 127 each in all-feature debug and release.
Five manual drivers were ignored in those suites. Ran the K06
center import separately in release. The 49 integration targets
passed 507 all-feature and 371 default release tests. Six targets
have no default cases. Three downstream SVG tests passed. Three
fresh-process chamfer documents matched the parent byte for byte.
See the [tradeoff entry](feature-tradeoffs.md#mapped-polynomial-sections-29-december-2026)
for dispatch, storage, development size and timing measurements.
The owner waived the full CI matrix for this session.

Of 104,485 parsed declarations, 102,664 had literal docs.
Resolved 1,818 inner module docs and three README inclusions.
All 1,265 local declarations had docs. Hypercurve public and
private Rustdoc with warnings denied passed under default and all
features, including field, link and derived-method checks. Each
configuration passed 21 doctests. Expansion matched every compiled
test, 3,513 default and 3,615 all-feature. Paired hidden-item
runs with Hypersolve returned raw status 1 only for generated
`Eq::assert_fields_are_eq` members. Verified their companion
entries for 137 default, 145 all-feature and 137 dispatch members.
Repository-wide semantic review remains open.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived upstream runs at `e9b4e4af`. The 20 IDs,
40 failed serial checks, four controls and separate R7 outcomes
agree. No upstream code ran in this pass. The four allocation
failures above belong to Hypercurve.

Local evidence branch `rustdoc-mapped-sections-20261229` at
`4ace3490d864b243c17f0edf16eaf7d893e5a9ca` retains `docs/evidence/2026-12-29-mapped-sections`
(106 files, 713,220 bytes, digest `da2b5158313026a511918105067b30115aa1ac55d76e24c7d293b0d0f9894f0a`).

## Ordered-field resultant storage (29 December 2026)

Reviewed `d8b745e8e722abdd620a07b6c7d377c6e6100925` under P4–P6,
P8–P11, P14–P20 and P35–P37. Hypersolve owns the ascending rows,
matrix entries, formal perturbation and publication checks for
bivariate elimination over a supplied ordered field. The field
owns copies of individual coefficients and their defining relations.
The input may be ragged, empty or identically zero. A zero
eliminant alone proves neither common real support nor absence
of isolated contacts. Consumers still validate the original
branch, poles and domains.

### Refusal and retry

The isolated parent processes in `original.log` distinguish
coefficient rows from scalar storage using a 128-byte-aligned
fixture. Seven failed requests aborted the process. The same
Bézout refusal already returned a typed storage failure. On the
edited build in `fixedrows.log`, six formerly fatal requests
return `StorageUnavailable`. The two-entry constant power row
moves directly into exponentiation and its old copy request
stays unspent. The tests check that absence separately from a
real refusal inside exponentiation.

| Input | Exact evidence on retry |
| --- | --- |
| Two empty equations | One zero coefficient and one field operation |
| 2+x, y²+1 | (2+x)² with coefficients 4,4,1 |
| y²−x against y−2, y²−1 or y³−1 | 4−x, (1−x)² or 1−x³ with the original determinant sign |
| Zero first input and absent second constant | The formal resultant vanishes identically |
| (y²−x)(y−2) against y−2+z | First surviving power 1, coefficient 4−x |
| y−x against y−x+z | First surviving power 1, coefficient 1 |

The parent also returned an ordinary zero when cancellation
arrived during the last singleton allocation in `beforecancel.log`.
The fixed solver checks work before returning the completed row.
The caller sees `BudgetExhausted`, the shared receipt identifies
cancellation and the same inputs succeed on retry.

### Resultant review

The six files in `whole-files.txt` cover 1,947 lines including
the previously reviewed mapped solver and its tests. Rechecked
the edits against their consumers and the archived parent.

- `crates/hypersolve/src/ordered_field_resultant.rs` retains
  the constant and linear identities. Horner substitution moves
  its leading coefficient. Convolution visits products in the
  original order. The first nonempty row initializes a contiguous
  prefix and each subsequent row extends it by one power.
  Bézout and Sylvester still share the pivot-free determinant.
  Repeated Sylvester entries and unmatched addends use checked
  coefficient copies.
- `crates/hypersolve/src/ordered_field_resultant/bounded.rs`
  keeps arithmetic and sign allowances separate from copying.
  The nominal Sylvester size still controls admission on the
  shortcuts. A field refusal preserves its original diagnostic.
- `crates/hypersolve/src/ordered_field_resultant/pencil.rs`
  checks singleton rows, the missing constant, nested polynomial
  copies and retained powers of z. One base counter covers the
  perturbation including the final scan.
- `crates/hypersolve/tests/tensor_sign_storage/resultants.rs`
  exercises both policies. The exact operation counts and
  rational dispatch paths match the independently run parent.
- `crates/hypercurve/src/polynomial_curve_mapped_chord.rs`
  uses the selected rational form's fallible copy. The numerator
  and denominator retain every stored term and share the
  immutable operand history.
- `crates/hypercurve/src/polynomial_curve_mapped_chord_tests.rs`
  refuses each grid in two inputs over a selected cubic point.
  Copying the guarded coefficient (1+2x)y/(1+2x) retains both
  grids. The construction failure reaches the caller intact.
  The retried linear pair gives exactly z under both policies.

The [migration](../MIGRATIONS.md#ordered-field-resultant-storage-2026-12-29)
updates field implementations and generic bounds directly.
Reviewed the changed implementations in
`crates/hypersolve/src/recursive_quadratic_field.rs` and
`crates/hypersolve/src/selected_polynomial_field.rs` for shared
handle ownership, together with the affected test contexts in
`crates/hypersolve/tests/ordered_field_resultant.rs`,
`crates/hypersolve/tests/ordered_field_resultants.rs` and
the refusal harness in `crates/hypersolve/tests/tensor_sign_storage.rs`.
The solver cannot bound arbitrary scalar or caller allocations.

### Verification of resultant storage

Formatting and all-target all-feature Clippy passed for both
crates. The solver suites passed 306 default debug, 327 all-feature
debug and 327 all-feature release cases. Hypercurve passed 73
default and 74 all-feature filtered library tests. The first
all-feature integration build preceded the last publication check.
Repeated all 49 targets on the final source with 507 passes.
Default release passed 371 cases across the same targets, six
without enabled tests. The three root SVG cases passed and three
fresh-process chamfer documents matched the parent byte for byte.
See the [tradeoff entry](feature-tradeoffs.md#ordered-field-resultant-storage-29-december-2026)
for 32 trace comparisons, traffic, timings and development size.
The owner waived full CI for this session.

The tracked scan found 102,697 literal docs in 104,518 parsed
declarations. Verified 1,818 inner module docs, three README
inclusions, 1,265 local declarations and all 115 integration
digests. The interval inventory remained unchanged.
Default and all-feature public and private Rustdoc passed with
warnings denied, including link, field and derived-method checks.
Each configuration passed 39 Hypersolve and 21 Hypercurve
doctests. Expansion matched both compiled Hypercurve test lists
(3,514 and 3,616) and all six affected Hypersolve integration
lists. Paired hidden-item checks returned raw status 1 only for
generated `Eq::assert_fields_are_eq` members. Verified companion
entries for all 137 default, 145 all-feature and 137 dispatch
instances. These inventories leave repository-wide semantic
review open.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived C++ runs at `e9b4e4af`. All 20 serial IDs,
40 failed checks, four controls and separate R7 results agree.
No upstream finding was added. The allocation and cancellation
regressions above are local to the Rust stack.

Local evidence branch `rustdoc-resultant-storage-20261229` at
`674d9792b31c58d81faa0c47fd3b59eff6fde157` retains `docs/evidence/2026-12-29-resultant-storage`
(118 files, 903,514 bytes, digest `ed066409f4f7fc4b51bbfeebf91adaf5813737566412d0df58c3074e59e14bd0`).

## Ordered-field coefficient ownership (29 December 2026)

Reviewed `e717a910d0da5b437535fd7a097807e5b8c7d05b` under P4–P6,
P8–P11, P14–P20 and P35–P37. Hypersolve owns coefficient
retention during exact polynomial reduction, selected signs,
Sturm counts, Bernstein subdivision and isolation. Each field
owns its dependencies and the storage inside one coefficient.
The missing witness was a nested reservation failure after the
outer coefficient row had already been reserved.

### Reproduction and repair

On the parent, count the distinct roots of `u⁶−1` in `(−2,2)`
at retained `√2`. Refusing the final singleton real row aborted
the process with a 48-byte allocation failure. The regression in
`crates/hypersolve/tests/tensor_sign_storage.rs` now requires
`StorageUnavailable`, no count, then exactly two roots with
exact certainty on retry under both policies. It also pins the
primitive scaling and scalar constructor counts.

Separate processes exercised a local quotient with numerator
`1+x+x²` and denominator `1+x` at the positive cube root of two.
Seven denials aborted the parent during constant embedding, sum,
product, scaling or synthetic division. The two mixed addition
controls already failed explicitly at the first matching request.
All nine now return storage errors and complete a retry in the
same field under both policies. These private probes use scratch
source exports. The public count needs no private entry point.

Moved `copy_coefficient` to `OrderedFieldPolynomialContext`.
Updated every context and caller, including Hypercurve's mapped
chord and scalar fixtures, and removed the separate resultant
trait. See [the migration](../MIGRATIONS.md#ordered-field-coefficient-ownership-2026-12-29).
The root and sign APIs no longer require generic cloning.
Checked copies retain the selected numerator and explicit
denominator or implicit unit without a sign query. This includes
the zero entries of the derivative product, prepared chain rows,
both remainder schedules and pending split values. A refused
copy stops the proof and discards provisional results.
No total allocation guarantee follows for scalar expressions,
reference-counted objects or other field operations.

Read all of `crates/hypersolve/src/ordered_field_roots/complete.rs`,
`crates/hypersolve/src/root_sign/endpoints.rs` and
`crates/hypersolve/src/root_sign/prepared.rs`. Reviewed the
affected definitions, field implementations, call sites and tests
in the remaining paths in `paths.txt`. New tests in
`crates/hypersolve/tests/ordered_field_sturm_reuse.rs` refuse
each observed copy in turn, then retry against independent
polynomial, sign and root expectations. The interval inventory
now contains 4,933 local candidates, preserving 3,526 historical
and external records.

### Acceptance evidence

The 14 local field and two public count traces and results
agreed with the parent. Eleven additional comparisons matched
for field endpoints, selected signs and vanishing, isolation,
quotient, GCD and both remainder schedules with both modulus
signs. Three fresh-process SVG exports matched byte for byte.
See [the tradeoff entry](feature-tradeoffs.md#ordered-field-coefficient-ownership-29-december-2026)
for the small timing increases, identical allocation traffic and
development size. This change repairs explicit failure handling.
The timings do not establish a speedup or performance parity.

Formatting and all-target, all-feature Clippy passed for the
affected code. Focused Hypersolve checks passed 705 tests with
all features in each of debug and release and 680 with defaults
in debug. Hypercurve passed 248 and 242 filtered unit tests.
Fourteen release integration targets passed 185 and 101 tests
respectively. The default configuration ran zero cases for
`fiber_point_incidence`, `svg_selected_replay` and
`svg_chord_replay`. All three ran with all features. Three
downstream csgrs polynomial SVG replay checks passed. Full CI
was waived for this session.

The scan identified 102,715 literal docs among 104,536 parsed
declarations. Verified 1,818 module interiors, three README
inclusions, 1,271 local declarations and 115 integration digests.
Default and all-feature private and public Rustdoc, field,
derived-method and link checks passed, as did 120 doctests.
Expanded test inventories matched both library test lists
(3,616 and 3,514 Hypercurve, 740 and 730 Hypersolve) and five
Hypersolve integration targets in each configuration. Raw
hidden-item checks reported only generated
`Eq::assert_fields_are_eq` members. Verified companion entries
for 137 default, 145 all-feature and 137 dispatch instances.
These checks leave repository-wide semantic review open.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived upstream probes at `e9b4e4af`. The 20 serial
IDs, 40 failed checks, four controls and separate R7 tally agree.
No new C++ run or upstream finding. The failures here arose in
Rust coefficient storage.

Local evidence branch `rustdoc-field-copies-20261229` at
`d16b67f58634c39d0dabf73d00bd6571b405f816` retains `docs/evidence/2026-12-29-field-copies`
(110 files, 915,747 bytes, digest `1d16eb0e3585d81411fa9089985c014f79b75539186d97a9c524dab611633599`).

## Selected-field certificates and residues (29 December 2026)

Reviewed `9fb7da368606bb87be7448f57e96b83fedcdf288` for P4–P6,
P8–P11, P14–P20 and P35–P37. Hypersolve owns the selected
root, working modulus, quotient residues and sign proofs.
Hypercurve owns the operands retained for a later tangent
comparison and the mapping to an uncertain decision.

### Storage and retry

Denying one allocation per process aborted 14 parent queries.
They exercised field creation, reopening, a constant, addition,
subtraction, positive and zero powers, affine transport, empty
input, sign keys and table growth, and older residues after
modulus reduction. Each now reports `StorageUnavailable`.
For example, dividing x by itself at the positive root of
x(x²−2) removes the unselected factor x. An earlier x² still
reduces to 2. Refusing a copy during sign or final reduction
must leave the saved value usable. Finalization consumes the
field, so a retry can require reopening that value.

For 1/1 and 0/(1+u) modulo u²−2, denying each of the final
eight singleton rows in turn aborted four parent processes
during padding and unit export. The other twelve were controls.
All sixteen now return a storage failure with empty coefficient
rows under both policies. Retries give exactly 1 and 0 with
unit denominators. The proportionality check allocates a
shared zero only if a shorter series needs padding.

Changed `AlgebraicField::from_value` and `AlgebraicField::constant`
and [migrated callers](../MIGRATIONS.md#selected-field-certificates-and-residues-2026-12-29).
A failed sign insertion publishes no entry. Power validates
the operand even at exponent zero and borrows the initial
factor. The first square supplies an owned replacement.

Both new Hypercurve tests missed their intended reservations
on the parent. With v = (1, 3t²) at 4t³ = π, denying the box
for a dot product, the operand table or any of four coordinate
rows now stops evaluation with a storage reason. Both policies
recover a positive squared speed. The saved scalar keeps its
sign in a reopened field. These repairs cover the identified
storage sites. Scalar internals, nested payload clones and
shared ownership blocks remain separate work.

Read all of
`crates/hypersolve/tests/tensor_sign_storage/field_residues.rs`
and `crates/hypercurve/src/bezier_tangent_order/work_tests.rs`.
Reviewed affected paths in
`crates/hypersolve/src/algebraic_fiber.rs`,
`crates/hypersolve/src/algebraic_fiber/tests.rs`,
`crates/hypersolve/tests/tensor_sign_storage.rs` and
`crates/hypercurve/src/bezier_tangent_order.rs`, including
selected-field consumers and the public reduction boundary.
The interval inventory records 4,936 local candidates and
preserves 3,526 historical and external records.

### Acceptance evidence

Fourteen field, four quotient and four tangent comparisons
matched the parent in successful results and dispatch traces.
Three fresh-process SVG exports were byte-identical. The
[tradeoff entry](feature-tradeoffs.md#selected-field-certificates-and-residues-29-december-2026)
records one fewer allocation per tested power, stable model
allocation totals and mixed timing results.

Formatting, all-target all-feature Clippy for both crates and
the locked Hypersolve vertical component fuzz target check
passed. Focused Hypersolve suites passed 552 cases with all
features in both debug and release and 531 with defaults in
debug. Hypercurve passed 231 and 226 filtered unit tests.
Fifteen release integration targets passed 186 and 102 tests.
Three targets (`fiber_point_incidence`, `svg_selected_replay`
and `svg_chord_replay`) ran only with all features. Three
downstream csgrs polynomial SVG replay tests passed. Full CI
was waived for this session.

Of 104,549 parsed declarations, 102,728 had literal docs.
Checked 1,818 module interiors, three README inclusions,
1,271 local declarations and 115 integration digests. Both
crates passed default and all-feature public and private
Rustdoc, link, field and derived-method checks and 120
doctests. Expanded tests matched the all-feature and default
lists for Hypercurve (3,618 and 3,516), Hypersolve (740 and
730) and `tensor_sign_storage` (306 and 285). Raw hidden-item
checks exited 1 only for generated `Eq::assert_fields_are_eq`.
Matched companion entries for 137 default, 145 all-feature
and 137 dispatch instances. Repository-wide semantic review
remains open.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived evidence at `e9b4e4af`. All 20 serial IDs,
40 failures, four controls and the separate R7 results (three
failures and five passes) agree. The new storage faults belong
to the Rust stack. No new C++ probe was run.

Local evidence branch `rustdoc-field-residues-20261229` at
`9a2bb4e1ced89b3491535f27370b17e3421b0878` retains `docs/evidence/2026-12-29-field-residues`
(116 files, 959,808 bytes, digest `9d954690736ec1e29aa545ae3630ab09931d387f1edbc448a4a1bca33a3c4441`).

## Shared field certificates (29 December 2026)

Checked `b85674fa284e373345988489d049079c160a39a1` for P4–P6,
P8–P11, P14–P20 and P35–P37. Hypersolve owns the original
presentation, retained substitutions, immutable quotient rows
and latest root of a finished value. Rejecting storage for an
owner must stop the operation even after its arithmetic and
coefficient reservations succeeded.

### Evidence and recovery

A first matching allocation aborted ten parent processes.
Division and conversion of a foreign generator first requested
scratch of the same layout and already handled that denial.
Counting each layout on a separate successful call, then
denying the last match, aborted all twelve parent processes.
The revised calls report `StorageUnavailable` for both schedules.
Retained results and dispatch traces matched across revisions
for all twelve successful queries on each schedule. Counting
before tracing changed the affine transport trace on both builds.
Four Hypercurve squared speed and scalar comparisons at 4t³ = π
also matched under strict and approximate policies.

The private owners use `triomphe::Arc::try_new`. There are
no weak handles. Newly computed rows are reduced before
sharing them. A saved value that still fits the modulus keeps
its owner. Finishing after removing an unselected factor can
require two new owners, one for the reduced quotient and one
for the shorter root. Failure consumes the batch. A caller
can reopen the saved value and replay the calculation. A
refused transport key cannot publish an identity or affine
substitution. The arithmetic tests include √8 = 2√2 and
x² = 2 at the positive root of x(x²−2). Scalar internals
and allocations in unrelated consumers remain outside this
owner check. Public signatures are unchanged.

Reviewed all of `crates/hypersolve/Cargo.toml` and
`crates/hypersolve/tests/tensor_sign_storage/field_residues.rs`.
Checked field ownership, equality, transport, arithmetic and
finalization in `crates/hypersolve/src/algebraic_fiber.rs`,
the allocation harness and cache layout in
`crates/hypersolve/tests/tensor_sign_storage.rs`, and error
propagation through bivariate topology, selected polynomial
replay and tangent sign consumers. The interval inventory has
4,938 local candidates and preserves 3,526 external and
historical entries.

### Dependency and validation scope

Compared all 19 affected locks. Each gains the Hypersolve
edge to triomphe 0.1.17 with defaults disabled. Six also
gain the package. No other package or edge changed. Checked
580 packages, 1,692 edges and 552 registry archive checksums
in the workspace. Eighteen frozen graphs resolved, including
the two with archived Alumina siblings. The OpenSCAD worker
requires external siblings. On both revisions SynapsCAD
`a63c4c95f` required Hyperlimit ^0.4.1 where this tree
supplies 0.5.0. The 801-package comparison used the recorded
path and version edits only in a temporary SynapsCAD checkout
with openscad-rs `c0d92e6ea`. The unmodified worker remains
unverified.

Formatting, all-feature all-target Clippy for both crates and
the locked vertical component fuzz target check passed. Focused
Hypersolve suites passed 556 cases with all features in debug
and release and 535 with defaults in debug. Four README tests
passed in each configuration. WASI Preview 1 passed eleven
storage and three field tests. Hypercurve passed 231 and 226
filtered unit tests. Fifteen release integration targets
passed 186 and 102 tests. The default configuration ran zero
cases for `fiber_point_incidence`, `svg_selected_replay` and
`svg_chord_replay`. All three ran with all features. Three
downstream csgrs SVG tests passed. Three fresh-process SVG
exports matched byte for byte. See the
[allocation and timing comparison](feature-tradeoffs.md#shared-field-certificates-29-december-2026)
for the direct field chain and six extruded profile cuts.
The session waiver applies to full CI.

The inventory found 102,739 literal docs in 104,560 parsed
declarations. Verified 1,818 inner module docs, three README
inclusions, 1,271 block-local declarations and 115 integration
digests. Both crates passed private and public default and
all-feature Rustdoc, link, field and derived-method checks
and 120 doctests. The storage test target also passed private
item and field checks. Expanded test lists matched Hypercurve
(3,618 and 3,516), Hypersolve (740 and 730) and the storage
target (310 and 289). Raw hidden-item checks exited 1 only
for generated `Eq::assert_fields_are_eq` members. Verified
companion entries for 137 default, 145 all-feature and 137
dispatch instances. Repository-wide semantic review remains open.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived C++ probes at `e9b4e4af`. The 20 IDs,
40 failures, four controls and separate R7 results (three
failures and five passes) agree. No fresh C++ probe or new
upstream finding. The shared owner failures belong to Rust.

Local evidence branch `rustdoc-field-shares-20261229` at
`fecb621e9ea53790a687e775a53de1bffb0e1b61` retains `docs/evidence/2026-12-29-field-shares`
(138 files, 1,099,808 bytes, digest `21a559b1f4aa9d07f7fe773bbc3795f3c915291da0273c4d83fddd7a78345743`).

## Retained tangent evidence (29 December 2026)

Checked `50f0bea8c86420fc1c94b485b6a719373cde84e3` for P4–P6,
P8–P11, P14–P20 and P35–P37. Hypercurve retains oriented
endpoint and derivative evidence for arrangement walks.
Hypersolve owns the independent copy of a selected root. Its
public `copy_represented_root` preserves the polynomial, selector,
isolator, validation status and message even when validation
failed. Copying does not revalidate the source. The crate-private
tangent constructor and its callers now handle storage refusal
directly.

### Reproduction and limits

Eight separate parent processes aborted when denied the pair
for a reversed vector, copies of a first power and a reported
root, a diagnostic, three product histories or an enclosure
message. The revised queries either propagate storage refusal
or avoid the request. A first probe wrongly expected no matching
row during the entire sign query. Verified borrowing at extraction
and pointer identity after moving the history, then independently
denied both matching sign workspaces. The full ten probes passed.
Fourteen successful tangent observations matched the parent,
including dispatch traces under both policies.

On a reversed quadratic the third derivative vanishes exactly.
Five more parent processes aborted on the second coordinate row,
shared zero pair, derivative box or stored algebraic or native
derivative copy. The edited operations preserve storage uncertainty.
Connectivity alone isolated both endpoint boxes, which also
aborted on the parent. Both now report refusal. The two runs
matched on ten successful observations including endpoint
evidence and reversal. The parallel build logs shared a JSON
destination. Recovered the completed parent executable before
replacement and recorded its digest and 3,619-test inventory
in `replayred.log`. Run the two isolated scripts serially.
Permanent cases also cover direct projection errors, cancellation,
retry, zero vectors, retained messages, a curvature difference
of −3 and a third-order tie.

**Open scalar failure.** The first eight-byte denial during
tangent evaluation still aborts on both builds. The fresh-process
`endpoint` trace reaches `vector_zero_status` while squaring
a component, then `Rational::small_integer` and `BigUint::one`
during cold cache initialization. This precedes the endpoint
boxes. See `replayred.log` and `isolatedgreen.log`. The checks
here cover the identified owners and rows. They do not bound
nested source, parameter, point or scalar storage.

### Review and qualification

Reviewed all of `crates/hypercurve/src/bezier_arrangement/contact_order.rs`,
`crates/hypercurve/src/bezier_arrangement/work_tests.rs` and
`crates/hypercurve/src/bezier_tangent_order/work_tests.rs`.
Checked promotion, oriented endpoints, stored derivatives and
projection errors in `crates/hypercurve/src/bezier_arrangement.rs`,
scalar evidence, arithmetic histories, signs and diagnostics in
`crates/hypercurve/src/bezier_tangent_order.rs`, direct callers
in `crates/hypercurve/src/tangent_order_tests.rs` and the copy
contract in `crates/hypersolve/src/represented_root.rs`.
The interval inventory preserves 4,938 local candidates and
3,526 historical and external rows.

Formatting, all-target all-feature Clippy for both crates and
the vertical component fuzz build check passed. The same 140
Hypercurve unit cases passed with defaults, all features and
all features on WASI Preview 1. Hypersolve passed 461 and 439
focused cases with all features and defaults. Twelve Hypercurve
release targets passed 170 and 131 cases respectively. The
default build ran zero cases in `svg_arrangement_errors`,
`svg_chord_replay` and `svg_region_replay`. Repeated the full
all-feature selection after the endpoint edits. Three downstream
csgrs SVG tests passed. Three fresh-process exports matched the
parent byte for byte. See the [timing and allocation measurements](feature-tradeoffs.md#retained-tangent-evidence-29-december-2026).
The session waiver applies to full CI.

The scan counted 102,765 literal docs among 104,586 parsed
declarations. Verified 1,818 inner module docs, three README
inclusions, all 1,274 block-local declarations and 115 integration
digests. Default and all-feature public and private Rustdoc,
field, derived member and link checks passed for both crates,
as did 120 doctests. Expanded test lists matched Hypercurve
(3,626 and 3,524), Hypersolve (740 and 730) and tensor storage
(310 and 289). Raw hidden-item checks failed only for generated
`Eq::assert_fields_are_eq` entries. Verified companion docs for
137 default, 145 all-feature and 137 dispatch entries.
Repository-wide line-by-line review remains open.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived C++ probes at `e9b4e4af`. The 20 IDs, 40 failed
checks, four controls and separate R7 results (three failures,
five passes) agree. No new upstream finding or fresh C++ run.

Local evidence branch `rustdoc-tangent-owners-20261229` at
`e39a91c5336c861ce00bed06e7fa109f20ebf421` retains `docs/evidence/2026-12-29-tangent-owners`
(125 files, 998,636 bytes, digest `0734788a23e82b4add7a0f4a66a86d9d3a14de0da44f0eaaa9540235bc3a2a3d`).

## Cold quadratic endpoints and structural facts (29 December 2026)

Checked `77c731512403929c25e148b6d1934dc1362499ec` for P1–P6,
P8–P11, P14–P20 and P35–P37. Hyperreal owns integer reuse.
Hypercurve owns zero evidence for derivatives, acceleration
and structural snapshots. Counts describe scalar occurrences
in the scanned representation. A missing proof of zero leaves
that component unknown unless there is a nonzero proof.

### From an abort to a recoverable endpoint refusal

Reproduced the [cold endpoint failure](#retained-tangent-evidence-29-december-2026)
in a new Linux process. The first refused eight-byte allocation
aborted while forming a squared norm. Removing that allocation
exposed another in two minus one. Reusing the unit then exposed
negation in the quadratic's second difference. The three traces
are in `red.log`, `tangent.log` and `unit.log`.

* When both components expose rationals, read their zero flags.
  The sum of two real squares vanishes exactly when both terms
  vanish. A symbolic component retains the original norm test
  and component order.
* After canonicalization, `Rational::subtract_one` reuses the
  shared one for positive two. `two_minus_one` checks storage
  identity, unreduced 6/3 before and after reuse, the temporary
  count and neighboring fractions of both signs.
* For rational endpoint velocities the derivative is affine
  in the unit parameter, so its end value minus its start value
  gives constant acceleration. Other velocities keep the
  Bernstein expression. On the straight quadratic the real
  rational product count falls from twelve to four. Both policies
  preserve the recorded endpoint data and the other four
  snapshots per policy including their dispatch traces.

`quadratic_endpoint_storage` checks the first refusal and retry
under both policies, zero acceleration and the independent
curved result (−12, −8). Linux starts this test in a fresh
process to exclude unrelated cache warming. The recorded refusal
now reaches the checked endpoint owner and returns
`StorageUnavailable`. Arbitrary scalar allocation, nested
sources and parameter copies remain outside this demonstration.

### Structural summaries and the next failure

The parent aborted on refused temporary lists of 32, 56 and
48 bytes in the two-segment, bulged arc and quadratic scans.
Borrowed segment traversal now visits dependencies first, then
exact-set facts in the same order. Local arrays cover the
bounded arc and Bernstein inputs. The twelve original summary
values and all eight mixed-symbolic, segment, arc and polynomial
traces matched. The fraction, arc and segment fixtures now make
zero requests. The first quadratic still allocates 144 bytes
in three requests. The repeat allocates nothing.

`rational_vector_storage` checks both derivative carriers,
`repeated_segment_storage` counts 3,072 coordinates with 1,792
zeros and `bernstein_control_storage` checks both degrees.
See the [timing and storage results](feature-tradeoffs.md#cold-quadratic-endpoints-and-structural-facts-29-december-2026)
including a 0.91% slowdown for the longer line string sample.

A separate square probe in `observed.log` still aborts when
refusing the 64-byte segment box row of a curve string or
contour, or the 16-byte contour box row of a one-contour region
view. In `crates/hypercurve/src/prepared.rs` these infallible
diagnostic paths also collapse unavailable proofs and resource
errors into missing observations. This finding covers the
summary builders. In `lostwork.log`, refusing the preceding
eight-byte reference list also aborts in `LineArcRegion2::as_view`
in `crates/hypercurve/src/region.rs`. After denied refinement
the string and contour returned zero available boxes and all
three summaries reported no complete box. The prepared segment
bounds returned `BudgetExhausted`. A retry recovered all four
boxes and the three complete unions. These probes call the
native summaries directly. They do not establish that the
outer `CurveRegion2` policy wrapper loses work errors.

### Review and qualification

Reviewed all of `crates/hypercurve/src/facts.rs` and refreshed
the whole-file review of `crates/hypercurve/src/bezier_arrangement/work_tests.rs`.
Checked the changed tangent and derivative constructors in
`crates/hypercurve/src/bezier.rs` and `crates/hypercurve/src/curve.rs`,
velocity use in `crates/hypercurve/src/bezier_arrangement.rs`,
the separate dependency and exact-set scans described in
`crates/hypercurve/src/curve_string.rs` and the test counter in
`crates/hypercurve/src/bezier_offset.rs`
and `crates/hypercurve/src/bezier_offset/k06_selected_field_bench.rs`.
Rechecked unit reuse and arithmetic tests in
`crates/hyperreal/src/rational/arithmetic/construction.rs` and
`crates/hyperreal/src/rational/arithmetic/tests.rs`, the rational
queries and operator callers, `crates/hyperreal/src/real/arithmetic/facts.rs`
and the set traversal in `crates/hyperreal/src/real/exact_set.rs`.

Formatting and both crates' all-feature all-target Clippy passed.
The same 144 Hypercurve cases passed with defaults, all features,
release all features and WASI Preview 1 all features. Also passed
29 dispatch and storage cases, 236 all-feature and 204 default
Hyperreal cases, 297 Hyperlimit and 443 Hypersolve cases.
Thirteen release integration targets passed 191 Hypercurve
cases with all features and 152 with defaults. The default
build ran no cases in `svg_arrangement_errors`, `svg_chord_replay`
or `svg_region_replay`. Three additional curve-string and contour
caller cases passed under each configuration. Three downstream
csgrs SVG cases passed and three exports matched the parent
byte for byte. The owner's session waiver applies to full CI.

The inventory found 102,766 literal docs among 104,587 parsed
declarations, 1,818 module docs, three README inclusions and
all 1,274 block-local docs. Verified 115 review digests, 4,938
local interval candidates and 3,526 external or historical rows.
Verified the corrected `CurveString2` description on the public
re-export and both private pages plus the public module
redirect in both builds.
Default and all-feature private and public Rustdoc, field,
derived member and link checks passed with 127 doctests.
Expanded test membership matched Hypercurve (3,528 and 3,630)
and Hyperreal (1,111 and 1,235). Verified companion documentation
for all raw hidden-item failures, each an automatically generated
`Eq::assert_fields_are_eq` (61 default, 75 all features, 70
dispatch). Whole-repository semantic review continues.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived C++ probes at `e9b4e4af`. The 20 IDs, 40 failed
checks, four controls and separate R7 results (three failures,
five passes) agree. No new upstream finding or fresh C++ run.

Local evidence branch `rustdoc-cold-tangents-20261229` at
`858c94fa338425040bfd42df062014225a18d62c` retains `docs/evidence/2026-12-29-cold-tangents`
(151 files, 1,094,055 bytes, digest `f063d755a7309b30e86d032c04756249c96ebcc51035a62d77284c3e386505f6`).

## Native summary refusals and contour borrowing (29 December 2026)

Checked `f0270ed2d6d8c3cfa3e9981398047443584c3811` for P6,
P8–P11, P12–P20 and P35–P37. Hypercurve owns the native line
and arc bounds used to summarize a path, contour or regularized
region with material and hole roles. These summaries describe
the stored segments. They do not validate connections, decide
point inclusion or certify that a region is empty.

### Refusal and ordinary missing bounds

Reproduced all four [square failures](#cold-quadratic-endpoints-and-structural-facts-29-december-2026).
The first two aborted on 64-byte segment rows, the third on a
16-byte contour row and the fourth on an eight-byte list of
contour references. Prior work denial produced zero available
boxes on both the string and the contour. The native region
reported no whole box. A separate test refused point owners in a
square with a hole. The public region API still returned success
after refusal, even at the last corner of the final union.

The [migration](../MIGRATIONS.md#structural-facts-for-native-paths-2026-12-29)
makes the string and contour methods return
`ExactCurveResult<CurveStringFacts>`. The contour delegates to
its stored string. Reused the checked segment row and box union
from prepared classification. Segment bounds precede unions,
each contour precedes the next and material precedes holes.
A geometric decline can leave a missing entry. A later decided
box still counts and a later resource failure still blocks the
operation. Work is checked on entry and before publication.
The public region API keeps its existing result type and
policy route. Empty regions can succeed without a box.

All callers of the internal `RegionView2` borrowed both role
slices from one `LineArcRegion2`. Removed the reference lists
and the view. Native bounds, direct point queries, prepared
batch classification and Boolean location use the same slices.
The summary still needs the contour row and one segment row at
a time. Scalar storage and total cancellation latency during
the dependency and exact-set scans remain separate concerns.

### Regression evidence and open work

`square_summaries` refuses the segment row and twenty corner
owners for each path API. `perforated_summary` checks all 44
owners, contour and segment reservations, interrupted work,
cancellation accounting and retry under both policies.
`partial_geometry_only` exercises an arc cardinal point and
an unresolved trigonometric zero followed by a decided line.
`borrowed_contours` checks the removed pointer layout, a
refused contour row and empty-region work denial.
`native_summary_dispatch` pins scalar scans, region bounds and
direct and prepared point containment. All sixteen successful
snapshots and their traces matched the parent. See the
[measurements](feature-tradeoffs.md#native-summary-refusal-and-region-borrowing-29-december-2026)
for two fewer allocations in the two-contour queries and the
slower line and successive-operation samples.

The separate `batches.log` witness uses 37 copies of (1,1) in
the square [0,2]². Refusing the 74-byte classification row
aborted both public point batches. This happened on ordinary
success and when preparing a repeated error after segment row
refusal. The contour also aborted on its 1,480-byte public
result row. No separate 37-byte region output request occurred
on this build. The batch output problem remains open.

### Review and qualification

Reviewed all of `crates/hypercurve/src/region.rs` and
`crates/hypercurve/src/prepared/summary_tests.rs`. Rechecked the
changed scans and bounds in `crates/hypercurve/src/facts.rs`,
`crates/hypercurve/src/bbox.rs` and `crates/hypercurve/src/prepared.rs`,
the summary and batch consumers in `crates/hypercurve/src/curve_string.rs`,
`crates/hypercurve/src/contour.rs`, `crates/hypercurve/src/bezier_region.rs`
and `crates/hypercurve/src/curve_region_boolean/fragment_location.rs`.
Updated and exercised all four affected calls in
`crates/hypercurve/tests/exact_structural_facts.rs`,
`crates/hypercurve/tests/hypercurve_curve_string.rs` and
`crates/hypercurve/tests/hypercurve_contour.rs`.

Formatting, all-feature all-target Hypercurve Clippy, 92
all-feature and 88 default focused unit cases passed. WASI
Preview 1 passed the same 91 applicable cases, excluding only
the 64-bit signed depth test. Twelve release targets passed
213 and 190 cases respectively. The default SVG region replay
target ran zero tests. Three downstream SVG replays and two
csgrs storage cases passed. Full CI was waived for this session.

Public and private Rustdoc builds, fields, links, derived members,
42 doctests and expanded test membership (3,635 all features,
3,532 default) passed. Checked all three rendered signatures.
Hidden-item checks reported only generated
`Eq::assert_fields_are_eq` entries. Verified the companion pages
for 45 all-feature, 40 default and 40 dispatch entries.
The source scan found 102,757 literal docs in 104,579 declarations,
1,819 inner module docs and three README inclusions. Verified
1,274 block-local declarations, 115 review digests, 4,938 local
interval candidates and 3,526 external or historical records.
These checks leave the broader semantic audit open.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived C++ probes at `e9b4e4af`. The 20 IDs, 40 failed
checks, four controls and separate R7 results (three failures,
five passes) agree. No new upstream finding or fresh C++ run.

Local evidence branch `rustdoc-box-facts-20261229` at
`9334bf5fd240aad94fc814270a5fbbc2c3c48e01` retains `docs/evidence/2026-12-29-box-facts`
(127 files, 662,425 bytes, digest `071284e22f12eed7032ab178273528135d98dbfc7394556e13bb6ca7414122e8`).

## Point batch results and refusals (29 December 2026)

On `3e012359184631bdf6294c80cd1653570ce7a3cd`, checked P4, P6,
P8–P11, P14, P19–P20 and P35–P37 for finite point slices.
Hypercurve owns shared index preparation, independent contour
decisions and complete region membership. The [migration](../MIGRATIONS.md#contour-and-region-point-batches-2026-12-29)
and [guide](../../crates/hypercurve/README.md) describe both public
contracts.

### Evidence and changes

Reproduced the [five aborts](#native-summary-refusals-and-contour-borrowing-29-december-2026)
in separate processes with 37 copies of (1,1) in [0,2]².
Both methods aborted on a 74-byte intermediate row after successful
preparation and again when asked to repeat a preparation error.
The contour also aborted on its 1,480-byte output. The parent
made no separate 37-byte region output request. All six revised
processes exited successfully. Both output refusals now return
`StorageUnavailable` at `Classification`. Neither method requests
the intermediate layout in either preparation case.

A contour checks connections even on empty input. The outer
result covers admission, preparation, output and shared work.
A local boundary lookup can still fail without losing a later
inside result. The region prepares a single row of final locations
and returns it only on complete success. It retains the first
geometric uncertainty while continuing the scan for errors or
resource refusal. Both paths keep their existing ordering of
native and retained predicates.

Reviewed all of `crates/hypercurve/src/native_region_tests/batch_tests.rs`.
It covers the original layout, preparation refusal, work denial
on empty and nonempty slices, cancellation at output reservation
and retry. The 37-point mixed-location test pins 12 orientations
and 113 contour or 163 region box decisions. The eight successful
location and trace snapshots match the parent under both policies.
The [tradeoff record](feature-tradeoffs.md#point-batch-output-and-shared-errors-29-december-2026)
includes lower requested bytes and slower direct batch measurements.

Rechecked the batch paths and callers in
`crates/hypercurve/src/contour.rs`,
`crates/hypercurve/src/bezier_region.rs`,
`crates/hypercurve/src/native_region_tests.rs`,
`crates/hypercurve/src/native_region_tests/filter_tests.rs`,
`crates/hypercurve/src/events/storage_tests.rs`,
`crates/hypercurve/tests/hypercurve_contour.rs` and
`crates/hypercurve/benches/containment.rs`. Checked connection
validation, workspace reservation, work scopes, boundary candidates,
retained point fallbacks, polynomial ray refusal and qualified
membership consumers. These partial reviews give no new whole-file
credit for those modules.

### Qualification

Formatting, all-feature all-target Hypercurve Clippy, 108 all-feature,
103 default and 107 WASI focused unit tests passed. The WASI set
omits the 64-bit depth fixture. Eight optimized integration targets
passed 129 all-feature and 106 default cases. SVG replay has no
default cases. Also passed four README tests and 21 doctests per
configuration, the containment benchmark, three downstream SVG
tests and two downstream storage tests. Full CI was waived.

Checked both signatures in public and private HTML, links, fields
and removal of the private contour batch adapter. Matched expanded
Rustdoc to 3,637 all-feature and 3,533 default test descriptors.
Raw hidden-item checks reported only `Eq::assert_fields_are_eq`
without prose. Verified the generated companion entries for all
45 all-feature, 40 default and 40 dispatch cases.
The source inventory found 102,759 literal docs in 104,582
declarations, 1,820 inner module docs and three README inclusions.
Checked 1,274 block-local declarations, 115 integration digests,
4,938 local interval candidates and 3,526 historical or external
records. Repository-wide semantic coverage remains open.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with archived probes at `e9b4e4af` across 20 serial
IDs, 40 failed checks, four controls and the separate R7 results
(three failures and five passes). No new upstream issue or C++ run.

Local evidence branch `rustdoc-point-batches-20261229` at
`774a166458088e48ac792925707f6371c04b094e` retains `docs/evidence/2026-12-29-point-batches`
(126 files, 685,671 bytes, digest `d7aa6f09418b9dbd494b4ee75326504c4cd7f7d4575f05ded59497f4a5a07561`).

## Winding cancellation and major arcs (29 December 2026)

Checked `0d54ca6091d85949f105fbcc6f6d41fd7f175f78` for P4, P6,
P8–P11, P14, P18–P20 and P35–P37. Hypercurve owns native winding
and its use by scalar, prepared and regularized region queries.
The [migration](../MIGRATIONS.md#winding-of-long-circular-arcs-2026-12-29)
identifies saved decisions to recompute.

### Exact crossings and refusal

The counterclockwise arc from (3,4) to (4,3) about the origin
closed by a straight chord bounds the part of the radius-five
disk with x+y ≤ 7. At (4,−2), the squared distance is 20 and
x+y is 2. The parent reported winding zero instead of one.
Its split at half the piecewise rational parameter left a sweep
greater than π for the second minor-arc predicate. Native charts
of a major arc or a full circle begin with two quarter turns.
Borrow the endpoint of the second chart. Both resulting sweeps
now satisfy the half-turn bound in either direction.

The original point, reversed traversal, antipode, endpoints and an
exterior point pass scalar, batch and filled queries. Seven disk
and chord fixtures check the signed answer off both supports on
the integer grid [−5,5]². Separate cold 270° and 360° fixtures
refuse each point or span table on each of three public query paths
under both policies. All 24 refusals produced `Ordering` on the
parent. They now give `StorageUnavailable` and permit retry. The
prepared batch preserves a later exterior point.

Cold and warm quarter-circle and semicircle traces match the
parent. For the three-quarter turn, the new antipode changed
six orientation calls from five word-rational and one certified
real filter to three of each on the four test points. Cold full
circles also skip the former representative evaluation. All four
fixtures preserved the recorded locations and warm allocation
totals. The incorrect seven-fixture grid result is checked separately.

### Cancellation and index storage

At 4,096 edges, cancellation during first candidate growth still
allowed 3,073 box tests. Private boundary and winding scans
returned decisions after visiting all 4,096 ordinals. The outer
query detected cancellation. The new interval walk stops after
one box test. Each cancelled scan consumes one ordinal. Check
work before crossings and during rejected rank runs. Preparation
interrupted at the direction buffer skips all three rank rows.
The same contour still winds 1,024 times around its center.

The right-edge permutation now serves both the line and general
winding paths. Refuse all 12 remaining edge-length rows at eight
edges and all 15 at 128 edges. The layout count and inverse ranks
independently check removal of the copy. Eight successful line
snapshots including dispatch counts match the parent. See the
[measurements](feature-tradeoffs.md#winding-splits-and-interrupted-scans-29-december-2026)
for storage savings, polling limits and slower batch timings.

### Review and checks

Reviewed `crates/hypercurve/src/prepared.rs` and both new files
`crates/hypercurve/src/prepared/winding_tests.rs` and
`crates/hypercurve/src/contour/arc_winding_tests.rs`. Checked the
affected chart construction in `crates/hypercurve/src/arc_bezier.rs`,
the winding and query paths in `crates/hypercurve/src/contour.rs`,
scope checks in `crates/hypercurve/src/policy.rs`, the interval
tree and certified sort in `crates/hypercurve/src/events.rs`
and table refusals in `crates/hypercurve/src/events/storage_tests.rs`.
These targeted reads do not give additional whole-file credit.

Formatting and all-target all-feature Hypercurve Clippy passed.
Focused unit tests passed 156 all-feature, 150 default and 155 WASI
cases. WASI omits the 64-bit depth fixture. Nine release integration
targets passed 195 all-feature and 172 default cases, with no default
SVG replay cases. The containment benchmark, 21 doctests per build,
three downstream SVG and two downstream storage tests passed.
Full CI was waived.

Checked public and private pages, links, fields, new helper docs,
removal of the duplicate order field and expanded descriptions for
3,644 all-feature and 3,539 default tests. Raw hidden-item checks
reported only `Eq::assert_fields_are_eq` without prose. Verified
the companion entries for 45 all-feature, 40 default and 40 dispatch
cases. Source checks counted 102,769 literal docs in 104,594
declarations, 1,822 inner module docs and three README inclusions.
Verified 1,274 block-local declarations, 115 integration digests,
4,939 local interval candidates and 3,526 external or historical
records. The repository-wide semantic review remains open.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived C++ probes at `e9b4e4af`. All 20 serial IDs,
40 failed checks, four controls and separate R7 results (three
failures and five passes) agree. No new upstream finding or C++ run.

Local evidence branch `rustdoc-winding-index-20261229` at
`c0e2b0b6b132e39d6f9bdbcd9016abad24504710` retains `docs/evidence/2026-12-29-winding-index`
(186 files, 1,112,344 bytes, digest `f6e73eb4c976028b86e62cfaecf9ac5504f66255a1f7792949df4d8ba4acf4f5`).

## Prepared semicircle rays (29 December 2026)

Reproduced on `b353adbfd5b4fbb65f8bd1c020f0bf1580b25fa6`.
Hypercurve owns the selected arc, proof replay and winding
dispatch under P4, P6, P8–P11, P14, P18–P20 and P37. These
evaluators serve retained region point location and side queries.
The changes are internal. There is no caller migration.

### Range qualification and endpoint storage

The selected range can depend on a qualified decision even with
exact endpoints and center. Previously an evaluator prepared from
such a range admitted a strict query and could report certified
endpoint signs or winding in another observation. The prepared
ray now carries the qualification. Both preparation and use check
compatibility, work and terminal permission. Chords use the same
admission helper. A strict caller receives the incompatible-policy
error. A forced strict pass inside an approximate request declines
the qualified dependency.

The rational chart starts at (1,0) on the upper unit semicircle.
An upward ray from the center has winding +1. From (0,1) in
direction (3,−1), omitting the origin leaves the second crossing
at (3/5,4/5). A clockwise right semicircle based on a chord normal
has winding −1 for an eastward ray from the center. Reversal
negates these crossings. The constructors restrict both families
to a subrange of one half-turn. Neither of these consumers splits
a major arc at a representative point.

Refusing the first one-element real projection row on the upper
semicircle used to return both signs by falling through to the
chord comparison. It now returns `StorageUnavailable`. Both
policies retry to the exact pair (+,−). Separately, refusal of the
32-byte vector used for two transported endpoints aborted a
child process with status 134. Preparation now returns the two
points directly. Center and endpoint predicate order is unchanged
on each path. The [measurements](feature-tradeoffs.md#prepared-semicircle-rays-29-december-2026)
include traces under both policies and both traversal directions.

### Review and checks

Read all of
`crates/hypercurve/src/bezier_offset/cusp_semicircle/point_ray.rs`
and
`crates/hypercurve/src/bezier_offset/conversion_tests/arc_ray_replay.rs`.
Reviewed the affected ranges of the parent type, fragment
construction and winding, policy, test helpers, adjacent replay
fixtures and region consumers. Other files remain partial.
Checked the private field and eight evaluator methods in both HTML
builds, the field and function descriptions in the inventories,
and the six regression cases in both expanded test lists.

The six final tests fail on the parent. Native runs passed 139
default and 140 all-feature cases. WASI originally exposed
unscoped terminal consumption in ten sequences. An independent
normal witness disappeared and exact rectangle queries inherited
a qualification. Raw kernels retain decisions for dependent
construction on the same thread. The tests now observe and check
each qualified call in its own operation. All ten pairs passed
separately, and the full set of 140 passed in a single WASI
process. No production observation was reset to clear a test.

Both native configurations also passed seven circle composition
and nine chord tests. The optimized all-feature run passed all
22 including the six regressions. Seven release integration targets
passed 89 default and 112 all-feature cases. Five downstream
modeling cases covered SVG replay and storage propagation.
Formatting, all-target all-feature Hypercurve Clippy with warnings
denied and 21 doctests in each configuration passed. Full CI was
waived.

All 1,274 block-local declarations had literal prose. Among
104,605 parsed declarations, 102,780 had literal prose, 1,822
used module documentation and three included READMEs.
Expanded membership matched 3,544 default and 3,649 all-feature
tests. Private and public links and generated method pages passed
in both modes. With hidden items included, raw Rustdoc still
omits prose for 40 default, 40 dispatch-only and 45 all-feature
compiler-generated equality checks. Verified each annotated
companion entry. These inventories do not establish a full
semantic review. Refreshed interval locations and retained all
3,526 historical and external rows.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived C++ results at `e9b4e4af`. All 20 serial IDs,
40 failures, four controls and the separate R7 results (three
failures and five passes) agree. No new CORE finding or C++ run.

Local evidence branch `rustdoc-arc-rays-20261229` at
`f84be7207f738827771fc28bac0cf90fbc0de86f` retains `docs/evidence/2026-12-29-arc-rays`
(157 files, 676,906 bytes, digest `7c302b525dabac8d74e400d4bceea23bb71a7fe90cbf6f9501f7280d340c6195`).

## Shared point projections (29 December 2026)

Reproduced on `9e563a1a1261dee023737fe40e3fb43035b6d8f9`.
Hypersolve owns polynomial substitution. Hypercurve owns
the shared selection, quotient guards, angular inversion and
certainty receipt under P6, P8–P11, P14, P18–P20 and P37.
See the [caller changes](../MIGRATIONS.md#fallible-bivariate-composition-2026-12-29)
and [measurements](feature-tradeoffs.md#shared-point-projections-29-december-2026).

### Reservations and guards

Substitute (x³,y³) into 1+s²+t². Refusing the final seven-row
table used to abort the solver process. The reservation error
now reaches the caller. Refusing the last seven-coefficient row
also fails explicitly. Retry yields 1+x⁶+y⁶ with both intervening
zero runs. Empty inputs and missing coefficients keep their
previous meaning. All callers use the fallible signature.

In three separate child processes, refusing a two-row affine
table, a seven-term difference and a pair of dot product operands
aborted at 48, 336 and 128 bytes respectively. The first two now
return `StorageUnavailable` and the pair no longer allocates.
The new grids preserve common roots and denominator guards.
For example, (2/x)/(3/y) retains both exclusions as 2y²/(3xy).
The degree-twelve dot product checks every coefficient of twice
the square of 1+2y+…+7y⁶. The circle test uses distance five
with radii three and two. Both policies distinguish refusal
from a proved zero and test the retry. These checks concern
the named reservations. Scalar payloads, source clones and
other temporary structures can require additional storage.

An incident north pole on the upper unit circle could still
produce a mapped cut after displacement storage failed.
Resource failures now stop inversion. Retry yields the exact
half parameter. The earlier ray and cut tests still refuse the
original row as well as the new checked copies. The derivative
test checks the public storage diagnostic after cancellation of
the center in the differential formula.

### Evidence through projection

The eastward chord at y=1 displaced left by two has y=3.
For the normal contact with t positive and 2t²=1, rotation,
scaling and translation give (4−3t,1+t). Its projection x+3y
equals seven independently of t. Both queries returned
`Certified` on the parent despite qualified constructions.
Replay the displacement and its support or the selected cut
before eliminating those coordinates. Both regressions check
qualification, denied work, strict withdrawal and a fresh retry.

On WASI, comparing a selected inverse with its original root
could affect a later independent incident cut on the same
thread. One of 14 isolated sequences failed. The inverse test
now checks the comparison's own receipt in an observation.
All 14 pairs passed, as did all 167 selected tests in one
process. Production observation semantics were unchanged.

### Review and checks

Read all of `crates/hypercurve/src/bezier_offset/rational_form/arithmetic.rs`,
`crates/hypercurve/src/bezier_offset/rational_form/grid_tests.rs` and
`crates/hypercurve/src/bezier_offset/cusp_semicircle/differentials.rs` in Hypercurve.
Reviewed affected ranges of the point forms, chord and incident
kernels, circle inversion, conversion cases, solver composition
and all direct callers. Other files remain partial. Checked the
solver signature in both public and private HTML configurations,
the projection helpers in JSON and the new regression names
against compiled tests and expanded declarations.

Native Hypercurve passed 163 default and 167 all-feature cases,
with 37 optimized cases including mapped cuts under similarities,
repeated offsets and selected circle components. Hypersolve
passed 29 default, 30 all-feature and 22 WASI cases. Seven
release integration targets passed 89 default and 112 all-feature
cases, plus five downstream SVG and storage tests. Formatting,
all-feature all-target Clippy with warnings denied for both
crates and 60 doctests per configuration passed. Full CI was waived.

Of 104,618 parsed declarations, 102,791 had literal prose,
1,824 used module documentation and three included READMEs.
All 1,274 block-local declarations had literal prose. Expanded
test membership matched both configurations for Hypercurve
(3,552 and 3,657), Hypersolve (730 and 740) and three solver
integration binaries (308 and 329 combined). Public and private
links and generated method checks passed. Including hidden items,
raw Rustdoc omits prose on compiler-generated equality checks.
Verified every annotated entry for Hypercurve (40 default,
40 dispatch-only, 45 all features) and Hypersolve (97, 97, 100).
These inventories do not establish a full semantic review.
Refreshed interval locations and preserved 3,526 historical and
external rows.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived C++ results at `e9b4e4af`. All 20 serial IDs,
40 failures, four controls and the separate R7 results (three
failures and five passes) agree. No new CORE finding or C++ run.

Local evidence branch `rustdoc-point-projections-20261229` at
`4e3b31af13665fdd93c6f94e5446971fae463a46` retains `docs/evidence/2026-12-29-point-projections`
(168 files, 923,125 bytes, digest `4a79d0f816ce6b739529696a3ae4d8672fc6c613dd82272dae4a1a18cd0f178d`).

## Shared point sources and degree scans (29 December 2026)

Reproduced on `a51ddce203c4088cbf8853e285804901e97faf0a`.
Hypercurve owns common point queries, retained map replay and
the dense circle–chord chart. Hypersolve owns the active degree
of a bivariate grid and power arithmetic in the recursive field.
P6, P8–P11, P14, P18–P20 and P37 apply. The signatures are
unchanged. See [recomputation guidance](../MIGRATIONS.md#fallible-bivariate-composition-2026-12-29)
and [measurements](feature-tradeoffs.md#shared-point-sources-and-degree-scans-29-december-2026).

### Constant operands

Intersect x=0 with y=1 under a qualified observation. The zero
projection at that crossing equals the zero projection at the
origin. Removing the first point as a constant produced an
incorrect `Certified` receipt. The same failure occurred moving
a constant three from a qualified second crossing into the
first point's field. Both numerator and denominator must be
constant for this shortcut. Validate the departing point before
replacing it. The other point remains in the resulting recipe.
An identity shortcut retaining both operands already preserved
qualification when subtracting a displaced chord endpoint from
itself. Keep that test alongside the two failures.

Denied work could still return an aligned pair on the parent.
Check shared work at pullback and alignment boundaries including
identity, represented constants and joined fields. The witnesses
cover strict withdrawal, work denial and retry. A strict pass
cannot use a qualified crossing just because its projected value
is constant.

### Homogeneous degrees

At (2,3), P = 1+2y+3y²+4y³+xy gives 148. The map (P,1)/(−y)
takes the point to (−148/3,−1/3). The quotient P/(−y) therefore
gives −148/3 on the source and 458/9 on its image. Compare by
nonzero weights and exact cross products. Both components of
the quotient and all three homogeneous map components need the
same degree within each evaluation.

Refusing a 32-byte degree list aborted three separate processes
on the parent. The quotient and coordinate map now reuse the
solver's active total degree in a running maximum. Unknown
coefficients count toward the bound. Evaluate coordinates in
order and stop at the first failure. The dense line chart uses
a different convention. Keep the largest stored target degree
among all four radical components of every expression, including
zero padding. A missing target axis still prevents this proof.
Both degree scans now require zero allocation.

The cubic and padded forms preserve the arithmetic traces under
both policies. Multiplying both map numerators and the weight
by x³ at these nonzero abscissas also preserves the quotient.
This fixture independently refuses all six seven-entry power
tables for the quotient and all fifteen for the mapped query,
then retries. Four-word allocation probes also reached
`num_bigint` during scalar addition on native and WASI.
Those refusals can still abort. Archive both traces separately
from the checked degree and power table work. No general
allocation guarantee follows.

### Review and checks

Read all of `crates/hypercurve/src/bezier_offset/rational_form.rs`,
`crates/hypercurve/src/bezier_offset/rational_form/grid_tests.rs`
and `crates/hypercurve/src/rational_map.rs`. Reviewed affected
ranges of recursive point import, chord incidence, the dense
degree helper, selected crossings and displacement tests. Other
files remain partial. Checked public and private output for
scalar point evaluation and retained images, private helper
documentation and seven expanded regressions.

Across two overlapping groups, 230 distinct default tests
passed and 236 passed with all features on both native and
WASI. The optimized selection passed 81 cases. Seven release
integration targets passed 89 default and 112 all-feature
cases, plus five downstream storage and SVG cases. Formatting,
all-feature all-target Hypercurve Clippy with warnings denied
and 21 doctests per configuration passed. Full CI was waived.

Of 104,628 parsed declarations, 102,801 had literal prose,
1,824 used module documentation and three included READMEs.
All 1,274 block-local declarations had literal prose. Expanded
membership matched 3,559 default and 3,664 all-feature tests.
Public and private links and generated method checks passed.
Raw hidden-item Rustdoc omits prose for 40 default, 40 dispatch
and 45 all-feature compiler-generated equality checks. Verified
the annotated companions for each. The inventories do not
establish full semantic coverage. Refreshed interval locations
and preserved 3,526 historical and external rows.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived C++ results at `e9b4e4af`. All 20 serial IDs,
40 failures, four controls and the separate R7 results (three
failures and five passes) agree. No new CORE finding or C++ run.

Local evidence branch `rustdoc-point-sources-20261229` at
`853dbd1f7de9931db1a4b4628c8a0a98b30c1830` retains `docs/evidence/2026-12-29-point-sources`
(229 files, 916,729 bytes, digest `7526111c222e50a6e750a3533d44f6c7565c727bc9b6da48a5950664763729f8`).

## Single-digit storage and wide quotients (29 December 2026)

On `24c1e413a0fee06127dc0e3a5a3c98755ba61174`, checked P1, P4,
P6, P8–P10, P18–P20 and P35–P37 for reduced rational word
results, positive wide GCD operands, decimal formatting and the
recursive evaluation of finite rational maps.

- Followed integer-plus-fraction sums in
  `crates/hyperreal/src/rational/arithmetic/ops.rs` into
  `crates/hyperreal/src/rational/arithmetic/aggregate_products.rs`.
  Checked reduction preconditions, signs, denominator guards,
  pooled results and both integer conversions against
  `crates/hyperreal/src/rational/arithmetic/construction.rs` and
  `crates/hyperreal/src/rational/arithmetic/representation.rs`.
  On the cubic from the preceding entry, denying one matching
  allocation in `biguint_from_word` aborted on native Linux
  (32 bytes) and WASI (16 bytes). The locked backend now stores
  a single digit inline. Followed both sources and all three
  power tables per polynomial in
  `crates/hypercurve/src/bezier_offset/rational_form/grid_tests.rs`.
  Both policies reject each of seven direct and 17 image
  reservations with `StorageUnavailable`. Retry preserves
  −148/3 and 458/9, denominator signs and 13 and 39 products.
  Replayed the earlier Sturm and repeated-root owner refusals.
  Both already passed on this parent. Multiple digits, carries
  and shared scalar owners still permit infallible allocation.
- Reviewed the head bounds, both directions of adjusted division,
  the initial alignment remainder and Euclidean step in
  `aggregate_products.rs`. Checked the exact multiplication and
  stop rules in both half-GCD branches. The new acceptance cases
  in `crates/hyperreal/src/rational/arithmetic/tests.rs` construct
  96 dividend identities through 262,144 divisor bits, including
  exact multiples, neighboring residues and the last certifiable
  quotient for a half-divisor remainder. A failed certificate
  retains ordinary division. The [three builds and six cuts](feature-tradeoffs.md#single-digit-storage-and-wide-quotients-29-december-2026)
  show the wide GCD recovery and downstream slowdown separately.
- Rechecked the locked digit width, multiplication cutoffs,
  normalization before recursive division and decimal output in
  `crates/hyperreal/src/rational/arithmetic/algorithm_dispatch.rs`.
  Preserved old input sizes, added normalized carry and crossover
  cases and checked exact remainder parts and trace counts.
  Reviewed the import in `crates/hyperreal/src/rational/arithmetic.rs`,
  manifest, all 35 affected lockfile graphs, verification pin and
  cached checksum. Cargo resolved 34, including both external
  Alumina fixtures through local checkouts. The OpenSCAD corpus
  lacked sibling `openscad-rs` and `synaps-cad` sources.
  See the [migration](../MIGRATIONS.md#single-digit-storage-and-dispatch-traces-2026-12-29).
- Checked the changed constructors, closures, names and catalogue
  rows in `crates/hyperreal/benches/scalar_micro.rs` and
  `crates/hyperreal/benches/gmp_api.rs`. The public API coverage
  test exposed two unmeasured methods. Both now run against
  exactly representable MPFR inputs with preflight checks.
  The cubic at 3/4 has sign negative and the midpoint 1+2⁻⁵³
  rounds to one. All 659 fixed registrations matched the five
  [catalogue sections](../../crates/hyperreal/benchmarks.md#scalar_micro).
  The benchmark comparison concerns those inputs only.

Passed 1,651 Hyperreal release tests with four ignored, 1,232
all-feature and 1,108 default debug unit tests with four ignored
per configuration, and 46 and 39 doctests. Hypercurve passed
199 all-feature and 194 default native selections, 21 additional
root owner checks and 199 WASI selections. Passed 311 Hypersolve
storage tests, six Hyperinterval and 297 Hyperlimit unit tests and
five csgrs replay and storage tests. Formatting and both crates'
all-feature, all-target Clippy passed. Full workflows were waived.

Checked public and private Rustdoc, fields, links and generated
methods. Matched the expanded 1,112 and 1,236 Hyperreal and
3,559 and 3,664 Hypercurve default and all-feature test names.
The two changed benchmark inventories have no missing declarations.
Raw hidden Hyperreal pages omit prose for 21 default, 30 dispatch
and 30 all-feature compiler equality checks. Verified the annotated
companions in each configuration. Of 104,632 parsed declarations
102,805 have literal prose, 1,824 use inner module documentation
and three include READMEs. All 1,274 block-local declarations have
literal prose. Refreshed interval locations and checked all 115
integration digests. These counts do not establish complete semantic
review of every file.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with archived results for 20 serial IDs, 40 failed
checks, four controls and the separate R7 run with three failures
and five passes. No new C++ run or CORE finding.

Local evidence branch `rustdoc-word-storage-20261229` at
`6694c6d97ec0ba808107f48f914537dfd4ea5cfc` retains `docs/evidence/2026-12-29-word-storage`
(165 files, 874,856 bytes, digest `2f8b888372e3237c1e769ee941637263498931dfc491f5c7722a6c1e9cc92e25`).

## Checked homogeneous coordinates (29 December 2026)

Reviewed P1, P4, P6, P8–P11, P21 and P35–P37 on
`de15ca390f661bc62a8c7b913ff9c6d2049efb77`. Reproduced the
[storage change](#single-digit-storage-and-wide-quotients-29-december-2026)
cost against `24c1e413a`. In 80 preliminary rounds the parent
took 3.94% longer by median paired change for the six extruded L
cuts. The 2D conversion accounted for 14,318 of 112,039 sampled
instruction addresses on the parent. These samples include
unattributed addresses and asynchronous interruptions. They guided
the choice of probe and do not apportion the timing difference.

### Rational views and conversion bounds

In `crates/hyperreal/src/real/arithmetic/linear_algebra.rs`, followed
the homogeneous point conversions into the 2D query, prepared line,
prepared plane and checked three-row determinant. Traced the
rational views through `real/arithmetic/representation.rs`,
`rational/arithmetic/construction.rs` and
`rational/arithmetic/queries_conversion.rs`. Checked the word
filters and fallbacks in `crates/hyperlimit/src/predicates/orient.rs`.

The filters accept structurally rational coordinates. Retrieve all
views before any reduction. On each axis, borrow the reduced parts
once and check the denominator before moving to the next axis.
A lazy reduction can allocate and cache its result. Preserve each
product of positive denominators, the sign of each numerator and
the existing order of checked products. Overflow declines the
specialization even when cancellation or a smaller common scale
could yield a representable result.

The least significant digit has weight one. A second digit has
weight 2⁶⁴ and must be below 2⁶³. A third significant digit already
exceeds the allowed magnitude. These cases exhaust the nonnegative
integers, including zero with no digits. The input magnitude
bound excludes −2¹²⁷. Applying a valid negative sign before
checked scaling still allows a product of −2¹²⁷.

Added two regressions in `crates/hyperreal/src/real/arithmetic/tests.rs`.
Both pass against the parent. They cover magnitude, scale and weight
boundaries, symbolic rejection, lazy common factors, exact points,
reuse and early exit. The determinant records one successful word
dispatch and none on overflow. The WASI probe also checks public
query eligibility and determinant signs around powers of two through
bit 126, including the signed minimum as a product and direct input.

### Composition and checks

See the [timing and size comparison](feature-tradeoffs.md#checked-homogeneous-coordinates-29-december-2026)
for the two final series of 240 rounds. In separate release builds
with dispatch tracing, replayed the six cuts through
`tests/support/successive_operations.rs` under `STRICT` and
`APPROXIMATE_512`. For each build and policy, checked the exact
volume against the independent box oracle, certification and paired
edges at each step. Compared the exact rational coordinates of
240 vertices, 480 oriented triangle index triples, construction
evidence, coordinate complexity, six rational statistics records and
720 dispatch rows byte for byte. All four snapshots matched,
including 26,917 planar and 160 spatial word-filter hits. These
diagnostic snapshots do not establish general interchange fidelity.

- Hyperreal release all-feature tests passed 1,653 cases. Debug
  default and all-feature libraries passed 1,109 and 1,234, with
  39 and 46 doctests. Each library run omitted the four ignored
  billion-bit stress cases. All-target all-feature Hyperreal Clippy
  and workspace formatting passed.
- Native Hypercurve rational forms and root owners passed 12 and 21,
  Hypersolve tensor storage 311, Hyperinterval 6 and Hyperlimit 297.
  The 199 WASI curve cases and the native cases include the cold
  recursive allocation refusal.
- Nightly public and private Hyperreal pages and inventories passed
  with default and all features. Checked all-feature test JSON and
  534 fields. The initial expanded-test check ran before the default
  binary existed. The rerun matched all 1,113 default and 1,238
  all-feature test names. Raw hidden pages lacked prose for 21
  default and 30 each dispatch and all-feature
  `Eq::assert_fields_are_eq` members. Verified the annotated
  companions for all three configurations.
- Of 104,635 parsed declarations, 102,808 have literal documentation,
  1,824 use module prose and three include READMEs. All 1,274
  block-local declarations have literal documentation. The interval
  inventory stayed unchanged. Verified all 115 integration digests.
  These checks leave the wider semantic audit open.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still matches the archived reproducer, 20 serial IDs, 40 failed
checks, four controls and the separate R7 results. No new upstream
run or finding.

Local evidence branch `rustdoc-small-cost-20261229` at
`8c07d7017cecc822a16f5985ab1cb1cb8a1208d2` retains `docs/evidence/2026-12-29-small-cost`
(141 files, 1,516,488 bytes, digest `79bdde060c3129d2415fab17dce42ae5a88a2a6a202a02fa308a05cbb93d91b4`).

## Native selected-fiber ownership (29 December 2026)

Reviewed P14–P20 and P35–P37 against
`de0eac560acf1cd4f72c7b402cb4ac8c246da198`. A selected fiber
keeps the equation in two parameters, the retained base root
and an isolator for a root over that base. Its users must be able
to refine, compare, transform and reconstruct that selection
without dropping the defining relation or the consumed policy.

### Selection and sharing

On the parent the four new owner tests missed the intended
reservations. A separate release process returned a null allocation
for the actual 104-byte incidence owner and aborted with status 134.
The same injection for the revised 96-byte owner returned
`Err(StorageUnavailable)` and the test exited normally. The probe
accounts for the different reference count headers. It covers one
allocation on this host.

In `bezier_offset/selected_fiber.rs` use checked shared storage
for the authority, alternate proofs, isolator and affine form.
The constructors and affine attachment return `CurveResult`.
Updated all callers including splitting, affine projection, chord
and semicircle construction. Refinement replaces the isolator and
shares proof slots. Attaching a canonical affine definition to a
clone detaches only its root record. Pointer equality can establish
reuse of a receipt. Independently allocated roots still have to be
comparable by value.

Replayed 0 and 1 of u² − u over the positive root of 2t² − 1.
Refusal of the second set of proof slots or cancellation at the
second root discarded the batch. Retry checked the shared authority,
independent proof slots, isolators and strict ordering. The affine
case preserves the original handle across refusal of either owner.
Other cases retry refinement, both translations, a finite interval
and a ray. Two existing tests caught an intermediate change from
budget uncertainty to an outer error on cancellation. Poll after
reserving the list, before constructing any roots.

### Projection and contact evidence

In `cusp_semicircle/parallel_kernel.rs` the parent returned a
decided absence of diagonal candidates on denied work. Preserve
the refusal through diagonal substitution, sign evaluation,
construction and insertion. On retry the residual 4u − 1 gives
1/4, then the diagonal gives the positive root of 2t² − 1.
An inconclusive geometric proof still permits full isolation.

In `selected_fiber.rs` a checked chart row exposed a second
problem. After comparison against the first candidate failed for
storage, the scan accepted a later zero. Stop on a resource
failure before another candidate, chart or global fallback.
The new test checks that the cache stays cold. Replay signed
denominators and keep the independent exact coefficient fallback
for a genuinely inconclusive chart. Reviewed the work checks
around cached and cold projective points in `parallel/point.rs`.

In `cusp_semicircle/rational_kernel.rs` reserve retained roots,
component boundaries including both ends, distinct and covered
entries, the shared map and contact and overlap lists. Exercise
coverage, map and publication refusals on the rational quarter
circle and reuse the result. Individual mapped parameters in
`cusp_semicircle.rs`, cloned source data and scalar payloads
can still allocate independently. This review does not bound
the complete operation.

### Replay scopes and checks

On one WASI thread a qualified coordinate or tangent replay in
`selected_parallel_normal_circle_keeps_contacts_when_center_refines_to_exact`
affected the next independent rational contact. The latter passed
alone. Of five preceding fixtures only this pair failed on both
the parent and the revision. The new native assertion saw the
retained policy change from `STRICT` to `APPROXIMATE_512`.
Observe each replay separately and check its certainty and the surrounding context. Preserve the
strict rejection of qualified input and the original contact,
orientation and reversal assertions.

- Native debug passed 142 default and 149 all-feature tests before
  the fixture edit. Repeated the pair in both builds. Release
  passed all 163 selected tests including the long analytic region
  Boolean, both before and after the edit. The corresponding
  parent suite passed 158. Final WASI release passed 149 on one
  thread. The debug and WASI runs leave the long Boolean ignored.
  The archive distinguishes the earlier stopped runs and a parent
  suite attempt which selected the deliberately aborting scratch
  probe. The corrected suites exclude only the two scratch probes.
- Passed 17 projection consumer checks, 14 polynomial query fiber
  tests and 21 doctests. The 311 tensor tests checked the dependency
  before the Hypercurve edits. Formatting, all-feature library
  and test Clippy with warnings denied, 15 Rustdoc tooling tests
  and 14 interval inventory tests passed.
- The [tradeoff ledger](feature-tradeoffs.md#native-selected-fiber-ownership-29-december-2026)
  records both release timing series. The owner probe requested
  104 fewer bytes per cycle with the same 47 requests. Both builds
  were slower. Dispatch counts, rational statistics and certified
  outcomes matched under both policies. The six-cut control matched
  on 240 exact positions, 480 oriented triangles, six results and
  receipts, paired edges, volume oracles and 720 dispatch records.
  These are diagnostic snapshots, with no native serialization claim.
- Checked nightly default and all-feature public and private
  Hypercurve documentation and links. The raw hidden pages lacked
  descriptions for 40 default, 40 dispatch and 45 all-feature
  `Eq::assert_fields_are_eq` methods. Verified the corresponding
  annotated companions. Checked 3,473 fields in all-feature test
  JSON and the expanded tests, 3,564 default and 3,669 all-feature.
- Of 104,640 parsed declarations, 102,813 have literal documentation,
  1,824 use module prose and three include READMEs. All 1,274
  block-local declarations have literal prose. Refreshed 105 local
  interval candidates and verified all 115 integration digests.
  The wider semantic review remains open.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived C++ and Bash reproducer, 20 serial IDs,
40 failures, four controls and the separate R7 results. No new
upstream run or finding.

Local evidence branch `rustdoc-native-fiber-20261229` at
`5853b142e48abf3a5819b5fa12cc60a1cbba9584` retains `docs/evidence/2026-12-29-native-fiber`
(205 files, 911,543 bytes, digest `9f43c224ff304f3bf6131769a960f581d56eda66b00cf13ff07659d25dc86fff`).

## Selected circle policy and contact transport (29 December 2026)

Reviewed P8–P9, P14–P20 and P35–P37 against
`219af55acbf1bd3150f536819f9217873c1a3490`. The affected
paths are in Hypercurve's `bezier_offset/cusp_semicircle.rs`,
its pair and parallel kernels, the corresponding carriers in
`bezier_offset.rs` and the half selectors used by
`bezier_region/corner_edit.rs` and `curve_corner_chain.rs`.
The [cost record](feature-tradeoffs.md#selected-circle-policy-and-contact-transport-29-december-2026)
covers the shared pair and its reflected image.

### Frame receipts and chart choice

Four parent paths reported `Certified` despite a qualified
center. Five more tests missed the intended storage refusal.
An independent pair control passed. Recheck both frames before
taking a shortcut for coincident halves or comparing radii.
A strict pair query rejects a qualified frame with
`IncompatiblePredicatePolicy`. Shared chart comparison has a
classification channel and can return `Uncertain(Unsupported)`.
A permitted replay inherits `Approximate512Consumed`. A refused
chart comparison stops the edit, including before a fallback
to independent inversion. Keep the operation and circular arc
family on both fillet and chamfer errors.

On the counterclockwise unit half about (3, −2), left distances
0, 1 and 3/2 give signed radii 1, collapse and −1/2. Scales
0 and −2 collapse or reverse the radial vector. All consume
the defining evidence. Check equal and opposite charts,
both operand orders and separate concentric supports as well.
A new signed radius invalidates the parallel equations.

### Allocation and transport

A pair correspondence and a selected two-normal parameter map
now use checked shared ownership. A parameter selected over
the center field can require a further extension. Preserve its
defining relation through reflection. For the transverse visit
at 1/2 the point (−1/2, 0) goes to (1/2, 0) and the tangent
cross sign reverses. Exercise contact list growth, owner
refusal, transform and retry. Check diagonal and incident
candidate storage before publishing the visit list.

Each of the five similarity lists reserves space and checks
for cancellation before installing a new image. Complete
dependencies can remain for retry. A chord can return
`Uncertain(StorageUnavailable)` or `Uncertain(BudgetExhausted)`.
The other image builders report `StorageUnavailable` or a
projection blocked by `BudgetExhausted`. With a null allocation
for the pair owner alone the parent aborted and the revised
probe returned the storage error.

The inverse cache still needs weak references to individual
mapped parameters. An expired cut must be reclaimable without
a cycle. The two checked owners do not require weak references.
Individual contacts, circle and frame storage and scalar payloads
remain outside this allocation result.

### Shared-thread regressions and checks

The first serial WASI run failed at an independent retained-side
query that passed alone. Pairing it with each of 126 predecessors
identified two unscoped qualified cuts and one comparison fixture.
On the partial pair, equality at 3/4 (1/4 on reversal) consumes
the terminal only under provisional policy. The next serial run
passed that case and failed at a warm frame. Only a reflected
generated half triggered this among 136 predecessors. All four
new surrounding-policy assertions failed on the parent natively.
Scope the transforms, cuts and comparisons, verify the receipts
and check restoration to strict evidence.

- Release passed 326 native selections including the 315 distinct
  parent cases and 11 additions. After the test edits, reran the
  37 tests in both affected modules in release. The final serial
  WASI selection passed 147 tests. Default and all-feature debug
  each passed 140. Seven downstream suites passed 91 tests and
  the documentation suites passed 21. Formatting and all-feature
  Hypercurve library and test Clippy passed.
- Verified public and private default and all-feature documentation,
  including 15 rendered entries in each private build. In the hidden
  inventories only `Eq::assert_fields_are_eq` lacked raw prose
  (40 default, 40 dispatch, 45 all-feature). Verified the annotated
  companions. Checked 3,473 fields in test JSON. A stale expansion
  correctly failed on a shifted declaration. Regenerated both and
  matched 3,575 default and 3,680 all-feature test registrations.
- Of 104,655 parsed declarations, 102,828 have literal documentation,
  1,824 use module prose and three include READMEs. All 1,274
  block-local declarations have literal prose. Refreshed 53 local
  interval candidates and verified 115 integration digests. The
  repository-wide semantic review remains open.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived C++ and Bash reproducer, 20 serial IDs,
40 failures, four controls and separate R7 results. No new
upstream run or finding.

Local evidence branch `rustdoc-mapped-contacts-20261229` at
`02cf1c266661b6a6aae34130a948bd7fcc1ed061` retains `docs/evidence/2026-12-29-mapped-contacts`
(177 files, 731,549 bytes, digest `30ac2d1a6d08e8fed3f3ad4386a3174afa50a93d95d37009c9ddd539617256db`).

## Selected circle inverse cache (29 December 2026)

Reviewed Hypercurve's map-local parameter facts against
`4dd082a1661afafe7b567c5cc7abe767d038153e` for P8–P10,
P14–P20 and P35–P37. The entry type lives in
`crates/hypercurve/src/bezier_offset.rs`. Its readers, writers,
selected-fiber replay and shared publication step are in
`bezier_offset/cusp_semicircle.rs`. Traced the diameter sign in
`represented.rs`, the scalar projections in `cusp_overlap.rs`,
the rational contact map in `cusp_semicircle/rational_kernel.rs`
and the four scalar inverse sites in `bezier_offset.rs`.

### Cache evidence and refusal

The parameter map owns a mutex-protected list. Lookups scan in
insertion order using the parameter's own equality in that chart.
Scalar absence differs from a miss. Brackets distinguish location
and policy, prefer greater depth and favor certified evidence at
equal depth. A weak inverse can expire while its key and receipt
remain available to reconstruct the correspondence. No entry
count, eviction or byte budget bounds this list.

All six parent checks failed. Five missed checked allocations.
The sixth lost a refused three-coefficient substitution when
reversing the key √(1/2). A non-scalar cut may have no reversed
key. Failure to construct an available key now propagates to
the inverse caller. Reuse the same reserve and cancellation
check for the five similarity lists and the parameter list.
Box represented coordinates, qualified scalar results and
refinement brackets through checked storage. A refused box or
list returns `StorageUnavailable`. Cancellation at growth can
leave spare capacity and reports a projection blocked by
`BudgetExhausted`. Neither installs the pending entry.

For the inward unit parallel of a radius-two quarter,
t = 1/3 maps to the semicircle coordinate 1/4. Check the
dyadic bracket after two steps, reuse at one, then refine to
five. Repeat scalar projection after a refused qualified box.
Test live and expired inverse replay and a reversed key through
the original map. Four concurrent native writers using both
policies leave one certified inverse. A denied replacement
preserves it. The WASI fallback exercises serial reuse.
The [cost record](feature-tradeoffs.md#selected-circle-inverse-cache-29-december-2026)
includes isolated allocator refusal and the replay workload.

The weak reference still relies on the original shared owner
of each mapped cut. This change checks cache publication only.
It does not make construction of that owner, scalar clones,
the map itself or the entire operation fallible under memory
pressure.

### Checks

- Passed 153 selected cases each in default and all-feature debug
  and all-feature WASI release. Native release passed 237 including
  the parent's 231 and all six additions. Seven downstream suites
  passed 91 tests and the documentation suites passed 21. Formatting
  and all-feature Hypercurve library and test Clippy passed.
- Verified public and private default and all-feature Rustdoc and
  13 rendered cache descriptions per private configuration. Raw
  hidden output lacked only the compiler's
  `Eq::assert_fields_are_eq` prose (40 default, 40 dispatch and
  45 all-feature). Verified annotated companions, 3,473 fields
  in all-feature test JSON and the expanded test inventories
  (3,581 default and 3,686 all-feature).
- Of 104,661 parsed declarations, 102,834 have literal documentation,
  1,824 use module prose and three include READMEs. All 1,274
  block-local declarations have literal prose. Refreshed 71 local
  interval candidates and verified 115 integration digests.
  The broader semantic audit remains open.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived C++ and Bash reproducer, serial failures
and controls and the separate R7 results. No new upstream run
or finding.

Local evidence branch `rustdoc-inverse-cache-20261229` at
`721b05999156be4110eda7fe82e72607c41ab02f` retains `docs/evidence/2026-12-29-inverse-cache`
(115 files, 555,714 bytes, digest `5bd5fed21c51d570a2b86ec5a0a624e7eec74045783e57a0b10b6039f753b271`).

## Selected circle contact maps (29 December 2026)

Reviewed the shared equations behind selected semicircle cuts
in Hypercurve against `c4f73922434e236cec0bb6786ec5963f375522c2`
for P8–P9, P14–P20 and P35–P37. This review follows the contact
map constructors into their consumers and tests. It covers
parts of eleven files.

A solved contact needs a correspondence to recover an angular
cut from a visit on another curve. The parent allocated four
kinds of these maps with infallible `Arc::new`. The new tests
on that tree missed all four typed owner reservations. In a
separate release process, refusing the actual 240-byte parallel
map request aborted the parent. The revised 232-byte request
returned `StorageUnavailable` and a retry succeeded.

- Use Hypercurve's checked sharing and poll work around
  publication. The chord constructor and reduced parallel
  builder now return `CurveResult`. Cancellation during this
  allocation reaches the error channel as projection budget
  exhaustion and the work receipt records cancellation. In
  particular the reduced parallel path previously used a
  final classification poll. Propagate the construction error
  before returning a decided map.
- Preserve finite chord clipping versus extension, normal
  sheet selection, the rational line reduction's populated
  cache and both frame dependencies in a circle pair. Keep
  the recursive pair field lazy. Compared the equation arguments
  at all twelve rational and four pair sites in source order.
  The map pointers still accelerate identity tests. Rebuilt
  maps have independent storage and can replay equivalent cuts.
- The individual cuts still use weak references in inverse
  caches. A strong reference there could keep the map alive
  through its own cache. The locked `triomphe` has no weak
  handle and the standard `Arc::try_new` probe failed with
  E0658 on Rust 1.95 and stable. Individual cut allocation
  remains open, along with storage inside nested payloads.

Four existing tests under both policies now refuse the
corresponding owner, cancel during allocation, then retry on
the same operands. The finite vertical chord through the
selected center meets the radius-two half at height two.
The rational line at x = 1/2 cuts the upper unit half at
y = √3/2. A non-PH normal parallel touches at source zero
and angular midpoint. The two translated unit halves retain
opposite orders about their midpoints at the same upper
intersection. The tests still consume the contacts after retry.

Verification on this patch

- Formatting and all-feature Hypercurve Clippy for the library
  and tests passed with warnings denied. The same 158 tests
  passed in default and all-feature native builds and release
  WASI. The same 243 release tests including ignored fixtures
  and a separate nonrational chamfer replay passed on the
  parent and revision. Seven downstream Hypercurve suites
  passed 91 checks and both doctest groups passed 21.
- Both policies certified the [four-map workload](feature-tradeoffs.md#selected-circle-contact-maps-29-december-2026)
  with matching dispatch counts and rational statistics.
  The six-cut output, receipt and trace diagnostics matched
  byte for byte across both revisions and policies. These
  comparisons cover the fixtures and their formatted records.
- Verified public and private Rustdoc, JSON, links, derived
  members and six descriptions per private build under default
  and all features. The hidden builds lacked only compiler
  `Eq::assert_fields_are_eq` prose (40 default, 40 dispatch,
  45 all-feature). Verified annotated companions, all 3,473
  fields in the all-feature test JSON and expanded test
  membership (3,581 default, 3,686 all-feature).
- Of 104,665 declarations parsed across the repository,
  102,838 have literal documentation, 1,824 use module prose
  and three include READMEs. All 1,274 block-local declarations
  have literal prose. Updated 71 local interval candidates and
  verified 115 integration digests. Whole-file review continues.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived failures, controls, R7 results and reproducer
syntax. No new upstream run or finding.

Local evidence branch `rustdoc-contact-storage-20261229` at
`2720ad793836ec75ee52930ddafe239f8a4bdd21` retains `docs/evidence/2026-12-29-contact-storage`
(123 files, 537,355 bytes, digest `940ea34db1872f5f93e1fcba4132f01c9b5a3309135bafead560dafacd2c6e87`).

## Exact control net inputs (29 December 2026)

On `9aa3a3d30f88541ce6574afbaad57d56f1421bbf` the three exact
control net constructors validated display counts they never
used. Their short forms discarded the explicit outcome. The
[caller migration](../MIGRATIONS.md#exact-control-nets-and-construction-receipts-2026-12-29)
keeps one function per operation. Choose a context once and
inspect the geometry and certainty together. Sampling belongs
to a subsequent finite projection. Reviewed P6, P8–P9, P14–P20
and P35–P37.

### Contracts and regressions

- `bezier_path` uses the two through four controls directly for
  a line, quadratic or cubic. Larger nets retain unit weights.
  `bezier_region` consumes the path receipt before checking
  coincident endpoints and admitting an even-odd boundary.
  `bspline_path` keeps its native knot chart. Clamping
  `index - degree` to the closed span interval gives the two
  repeated ends and simple interior knots. No normalization to
  the unit interval occurs.
- Refusing a seven-point buffer, seven weights, eleven knots,
  the third point or the one-curve list aborted five separate
  parent processes. Tests check each control point as well
  as the arrays. Dynamic buffers use the checked modeling
  reservation. Native conversion checks coordinate, lineage,
  curve and path storage. Errors retain their cause and work
  exhaustion remains distinct. Nested arithmetic, spline
  validation and region admission have separate storage paths.
  These probes do not establish a total allocation bound.
- The chart allocation test failed intermittently on the
  parent. Three of 100 instrumented parallel runs intercepted
  an unrelated 176-byte allocation before the semicircle point
  list. The same test body now has a separate executable. All
  100 launches passed, including every cold refusal, endpoint
  check, retry through a clone and allocation-free cache read.

### Whole-file review

- `crates/hypercurve/src/point.rs` and
  `crates/hypercurve/src/point/equality_tests.rs`. The new array
  conversion consumes x then y. Coordinate ownership differs
  from the inexpensive positive equality proof. The symbolic
  zero case needs the geometric coincidence predicate. Checked
  radical arithmetic, warmed intervals, cancellation, concurrent
  readers and the sequential WebAssembly path.
- `crates/hypercurve/src/native_storage_tests.rs`. Traced
  single-curve admission, multi-span lift failures, the repeated
  knot, circular charts and complement cells, quadratic
  promotion, ring and pair publication. A refused path owner
  carries no individual family. The native chart and list
  failures identify the line. The spline derivative fixture
  accounts for the right chart's width of four.
- `tests/exact_path_failures.rs` and
  `tests/circular_chart_storage.rs`. Checked native errors,
  midpoint identities, the clamped four-span knot vector and
  reversal, cubic area 27/20, membership, composition and the
  certified empty retrace. Compared the chart test with its
  parent body in `tests/storage_failures.rs`.
- `fuzz/fuzz_targets/fuzz_curve_shape_catalog.rs` and
  `fuzz/fuzz_targets/support/curve_profiles.rs`. Tag 27 formerly
  always ended at the open-boundary error. Keep that rejection
  and close a second net. Its curve is
  `3t(1-t)((1-t)P + tQ)`, a linear image of a simple loop.
  The absolute Green integral is `3|det(P,Q)|/20`. A singular
  image regularizes to empty. Tag 28 checks the admitted spline
  degree. Both check strict receipts. Finite coordinates and mesh
  postconditions alone do not establish analytic fidelity.
- `scripts/test-csgrs-rustdoc.py`. Checked guide references,
  export names and summaries, conditional bindings and the
  new signature checks. The old checker passed on the parent.
  The new one found three obsolete arguments, three missing
  receipts and three duplicate exports on those same pages.

The constructor, test and export sections in
`src/curve/native.rs`, `src/curve/mod.rs`,
`crates/hypercurve/src/curve.rs` and the caller changes in
`examples/readme_renders.rs`, `benchmarks/rust/feature_pipeline.rs`,
`benchmarks/rust/profile_primitives.rs`, `tests/storage_failures.rs`,
`tests/exact_profile_sweeps.rs` and `tests/hilbert_trimming.rs`
receive partial review here.

### Checks

- All 98 release cases in the five csgrs integration suites
  passed with dispatch tracing. The 54 applicable cases also
  passed without tracing. Both selected library tests and six
  csgrs doctests passed. Hypercurve passed 21 doctests and the
  same 32 selected tests natively and on wasm32-wasip1.
- Checked formatting, targeted Clippy with warnings denied,
  both benchmark callers, the README example and the fuzz
  binary. Replayed 16 fixed inputs across the two tags. Three
  sanitizer helpers were unavailable. No sanitizer or fuzz
  campaign coverage claimed.
- Verified public and private Rustdoc, links and JSON for
  csgrs curve and default plus Hypercurve default and all
  features. Checked 22 selected rendered descriptions.
  The all-feature hidden build had 45 compiler Eq markers.
  Matched all 3,688 expanded Hypercurve tests and all 98
  integration tests to documented registrations.
- The source inventory found literal comments on 102,845 of
  104,673 declarations, including all 1,274 block locals.
  The remainder use 1,825 inner comments and three README
  inclusions. Updated 13 interval records, checked 115 review
  digests and ran 15 registration and 14 interval fixtures.
  The inventories do not establish semantic coverage.
- The parent and revision matched on both policies for the
  construction snapshots, dispatch counts and six-cut chain.
  See [timings and sizes](feature-tradeoffs.md#exact-control-net-inputs-29-december-2026).
  The clamped cubic constructor took 7.70% longer in the
  paired comparison. Four alternative loops cost more.
  No full CI, native serialization or shipped size claim.

### Open native storage failure

A separate direct construction of a clamped cubic with seven
controls succeeded and then aborted under refusal of the
first 304-byte request on this target. See `owner.sh`.
`crates/hypercurve/src/polynomial_spline.rs` still uses
`Arc::new` for the 288-byte `PolynomialSplineData2` after
endpoint validation. The observed size fits that owner and
both reference counts. Confirm the boundary with a typed
refusal and cover unclamped and periodic retry.

Rechecked the [earlier HyperDRC migration](rustdoc-audit.md#native-drc-check-inputs-27-december-2026)
against current exports and the Hypercircuit feature calls.
The seven grid wrappers remain absent and both feature checks
take six inputs. Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived observations and reproducer. No new
upstream run or finding.

Local evidence branch `rustdoc-spline-inputs-20261229` at
`c3bf4750451cd30da4968c2c8cf80d4af78121e9` retains `docs/evidence/2026-12-29-spline-inputs`
(155 files, 545,189 bytes, digest `f05cfeb55d57d0dd8604e84c37283b615763459781cfadd027832fe07b7cfc97`).

## Native polynomial spline storage (29 December 2026)

On `f82278331092f3bf9b2406d36282320b6ca30d26` an ordinary
clamped cubic constructed successfully. Refusing its first
304-byte request aborted the process. The [input audit](#exact-control-net-inputs-29-december-2026)
preserves that run. The native regression missed its typed
hook on the same constructor. Reviewed P6, P8–P10, P14–P20
and P35–P37 for the finite and periodic polynomial source.

### Whole-file review

- `crates/hypercurve/src/polynomial_spline.rs`. Followed both
  input forms through ordering, clamping, endpoint extraction,
  the periodic seam and cache seeding. The source, endpoints
  and both caches now use one checked shared allocation.
  No weak handles refer to it. The operation polls shared work
  before allocating and after successful seam validation.
  A storage refusal blocks construction with the polynomial
  family intact. A stop before publication drops the candidate.
  The owner can also be reached through reversal, similarity,
  knot insertion and polynomial reconstruction after a split.
- Checked the active knot interval, including the extra
  periodic controls and exterior breaks. Source comparison
  ignores derived caches. At a joint, automatic point selection
  requires agreement. Positive derivative orders also require
  matching positions and jets. At a seam the left jet belongs
  to the final span. The right jet belongs to the first.
  Derivative order k scales by the inverse span width to power
  k. Checked direct and wrapped parameter signals, explicit
  sides, terminal policy replay, retained extraction and
  homogeneous edits with the unit-weight check on return.
- `crates/hypercurve/src/polynomial_spline/api_tests.rs`.
  Checked symbolic ordering, repeated knots, discontinuities,
  shared extraction, derivatives up to order four, parameter
  reversal, trims, periodic and finite children, layout and
  evaluation errors. Two descriptions promised checks that
  were absent. Added the two exact linear tangents and the
  two cubic insertions with the entire refined knot vector.
  The quadratic on [0,2] has coordinates `(2t, 4t - 2t²)`.
  Checked its new controls, split point and trimmed endpoints
  directly alongside the comparisons with source evaluation.

### Regression and checks

The new test refuses the typed owner and cancels at that
allocation on both policies. It checks the budget cause,
certified retry, exact controls and knots, endpoints, wrap
and evaluation after dropping the first handle. It refuses
the reversed owner and verifies attribution and reflected
evaluation on retry. Clamped, unclamped and periodic examples
share four input points. A separate allocator probe returned
`StorageUnavailable` at 296 bytes and successfully retried
the original seven-control cubic.

- Passed 62 selected native tests and the same 61 portable
  cases on wasm32-wasip1. The additional native test checks
  64-bit layout. Passed 21 doctests, 58 release path and
  storage tests, the allocator probe, formatting and all-feature
  Hypercurve library and test Clippy with warnings denied.
- Verified default and all-feature public and private Rustdoc,
  JSON, links and six descriptions per build. Verified the
  hidden all-feature annotated index after identifying the 45
  compiler Eq markers. Matched all 3,689 expanded test names
  to documented registrations. Checked 3,473 test-build fields.
  The source inventory counted 102,846 literal comments across
  104,674 declarations, including all 1,274 block locals. The
  remainder use 1,825 inner comments and three README inclusions.
  Passed 15 registration and 14 interval fixtures. Rechecked
  115 integration digests. No interval row changed.
- The two policies matched the parent on construction records,
  dispatch, rational statistics and six-cut diagnostics.
  See [two timing series](feature-tradeoffs.md#native-polynomial-spline-storage-29-december-2026).
  No full CI, native serialization or peak memory claim.
  The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  still matches the archived checks. No new upstream run.

### Remaining storage work

Reversal, transform and the unit-weight NURBS bridge still
copy some vectors infallibly. Check temporary and returned
point owners too. Rational span conversion and derivative
scaling still collect vectors without checked reservation.
The shared source fix does not cover these paths.

Local evidence branch `rustdoc-spline-storage-20261229` at
`f9a79f539235b301769895a4fd0dab3a7a2064ff` retains `docs/evidence/2026-12-29-spline-storage`
(100 files, 411,240 bytes, digest `74fe729be0f0b5c60967a8b3474c7db0fb9d6c177715881dcad4c0cb7aa7fbe0`).

## Polynomial spline edits (29 December 2026)

On `a8b47250f1c54c1223abdd8fce60c439bb64d322` four reservation
regressions missed their hooks and a degree-elevated line
lost its directed image on conversion. Reviewed P6, P8–P10,
P14–P20 and P35–P37 for polynomial spline consumers.

### Whole-file review

- `crates/hypercurve/src/transform.rs`. Traced finite inputs,
  Gram conditions and determinant sign through the binary64
  and real constructors. Checked the orientation choice and
  midpoint reconstruction, scale, composition and inverse.
  The rational and symbolic point paths share the coordinate
  calculation. The checked spline caller can now reserve its
  own image point. Reviewed segment bulge, retained circles,
  string and region consumers and the file's tests.
- `crates/hypercurve/src/polynomial_spline/storage_tests.rs`.
  Six tests cover denied rows, cancellation, partially built
  control nets, cold derivative caches, knot editing, directed
  spans and a composed edit under both policies. Retry uses
  the same source.

### Consumers revisited

Reversal and reflection reserve controls and knots. The
unit-weight NURBS bridge labels failures with the calling
edit and checks returned points. The shared subcurve converter
preserves the line witness from `(5,1)` to `(1,7)`. The next
constant span has no such witness. Their velocities are
`(-2,3)` and zero. A single velocity uses a checked singleton.
Higher derivatives reuse the evaluator's row, scale in place
and check work before returning. Reviewed the affected paths
in `polynomial_spline.rs`, `point.rs` and `curve.rs`.
The public point transform still allocates infallibly.

### Evidence

- Seven independent release refusals on the parent aborted
  reversal, reflection, homogeneous lift, span collection,
  velocity, point construction or affine restoration. The
  first span probe missed an eight-byte request because the
  old collector reserved four slots. Refusing 32 bytes
  reproduced the abort. Each corresponding revised request
  returned `StorageUnavailable` with the polynomial family
  and operation intact. All seven retries passed.
- Reverse `(2t, 4t − 2t²)` on `[0,2]`, then apply
  `(2y + 5, 2x − 2)`. Inserting and splitting at 1 gives
  control nets `(5,6), (9,4), (9,2)` and
  `(9,2), (9,0), (5,−2)`. The first three derivatives there
  are `(0,−4), (−8,0), (0,0)`. Both policies certified the
  chain with rational dispatch counts `(0,145)` on each
  revision. Geometry, derivative, certainty and dispatch
  records matched byte for byte, as did the six-cut records
  for each policy. The [measurements](feature-tradeoffs.md#polynomial-spline-edits-29-december-2026)
  include a repeated 2.4–2.5% cold slowdown.
- Passed 92 selected native tests, 91 on WASI (the remaining
  layout test requires 64 bits), 21 doctests and 58 downstream
  release tests. Workspace formatting and Hypercurve all-feature
  library and test Clippy passed with warnings denied.
  Default and all-feature public and private Rustdoc passed
  field, link and rendered checks. Paired annotation verified
  the 45 compiler-generated hidden equality members.
- Matched 3,695 expanded tests and 3,473 local test-build
  fields. Rechecked expanded registration and JSON after
  quoting the chart interval. Passed 15 registration and
  14 interval fixtures. The source inventory counted 1,274
  documented block locals and 102,855 literal descriptions
  among 104,684 parsed declarations. Inner docs and README
  inclusions accounted for the other 1,826 and three.
  These counts do not certify whole-repository review.
- No full CI, native replay, peak memory or shipped size
  claim. Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against 40 archived failures and four controls plus three
  R7 failures and five passes. No new upstream run.

### Open findings

The parent `adjacent.sh` probe inserts knot 1 into an existing
unit-weight NURBS. Refusing the first 504-byte request or
either of the first two 48-byte requests aborted separately
on this host. Inspect the shared owner, single-knot input,
retained cache key and nested subdivision copies. Request
sizes alone cannot establish the allocation sites.

The same probe passed the exact identity with off-diagonal
`sin(e+1) − sin(e)cos(1) − cos(e)sin(1)` to
`Similarity2::try_from_real_affine`. The sine addition law
gives zero, yet strict validation returned
`InvalidSimilarityTransform`. Preserve undecided predicates
separately from proved shear and anisotropy. Trace unchecked
curve-string and line-arc contour storage as well.

Local evidence branch `rustdoc-spline-edits-20261229` at
`c45ab39fd4c0964eb1efe18f43c4aa7326fd3dec` retains `docs/evidence/2026-12-29-spline-edits`
(108 files, 465,492 bytes, digest `a9fe431986c355eeccc38741354cdff2b3a75b5d4dba66fa2fef839bd5d1e139`).

## NURBS knot edits (29 December 2026)

On `aa2d1887440963496966e0bfd330c969bc30f07e` refusing either
of the first two 48-byte allocations or the first 504-byte
allocation during single-knot insertion aborted the release
process. Five new unit tests missed reservations on that
revision. Reviewed P6, P8–P10, P14–P20 and P35–P37 for
Hypercurve's homogeneous rational B-spline editing paths.

### Whole-file review

- `crates/hypercurve/src/nurbs.rs`. Traced affine, homogeneous
  and periodic input through endpoint projection, seam
  validation, decomposition, native promotion, side selection
  and wrapped evaluation. Reviewed insertion, inverse
  insertion, degree elevation and continuity recovery, trim,
  clamping, reversal, transform, jet scaling, error mapping,
  layout and sharing tests. The 488-byte source on this host
  now has a single checked count and a 496-byte allocation.
  Shared work is checked around publication and seam validation.
  The two identical classification helpers now share one implementation.
- `crates/hypercurve/src/nurbs/insertion_tests.rs`. Covered
  cold requests, owner refusal and cancellation, cache growth,
  retry through a clone, both child nets, removal proof and
  dispatch under strict and approximate policies.
- `crates/hypercurve/src/policy/budget_tests.rs`. Followed
  construction, optional decisions, nested denials, promotion
  and refinement limits, warm replay, bounded dispatch and
  strict versus approximate results. Refusing storage for an
  invalid input or provisional entry leaves the key retryable.
  A consumed terminal still qualifies the observation even
  when the cache cannot store its result.

### Callers and evidence

- `bspline.rs` borrows the requested batch. An empty or
  saturated batch no longer clones the entire net. The
  public caller reuses the existing source. The updated
  `nurbs/api_tests.rs` ownership test checks both live handle
  counts and consumes the last handle to recover and drop
  the source. The cache cannot keep it alive through a cycle.
- Inverse refinement reserves the coarse net and replays a
  borrowed single knot. `policy.rs` checks cache growth and
  boxes. The subdivision scan keeps the bounds of one
  contiguous run in source order and blocks on unresolved
  order. Multiplicity equal to degree shares a control.
  One more occurrence retains separate one-sided controls.
  Both children must finish before the pair can escape.
- For weights `1,2,1` on controls `(0,0), (2,4), (4,0)` and
  chart `[0,2]`, both children meet at `(2,8/3)`. The first
  child at `1/2` gives `(14/11,24/11)`. Inverse refinement
  recovers every homogeneous control and knot. The reflected
  unit-weight chain keeps the parent's rational dispatch
  counts `(0,133)` and certified derivatives. Geometry,
  certainty and trace records matched under both policies,
  including downstream cuts. See the [paired measurements](feature-tradeoffs.md#nurbs-knot-edits-29-december-2026).
- `tests/storage_failures.rs` measures the actual owner layout,
  denies request, control, knot and source storage and checks
  the error chain through the modeling layer. Successful
  retry uses the same source. A second single-knot request
  buffer would fail the allocation count check.

### Remaining scalar failures

The archived `sweep.rs` and `sweep.sh` isolate one refused
allocation per process on the original clamped quadratic.
The broader test still aborts inside scalar arithmetic.

| Operation | Parent aborts | Revised aborts | Revised typed refusals with retry |
| --- | ---: | ---: | ---: |
| Insert knot 1 | 8 | 4 | 7 |
| Remove inserted knot 1 | 12 | 7 | 8 |
| Split at 1 | 18 | 5 | 17 |

The 16 remaining aborts request 104 bytes each. Parent stacks
include Hyperreal's small integer and dyadic pools and fresh
fraction construction in `subtract_one` during forward and
inverse blending. The point owner can have the same layout.
Keep the original isolated processes and stack witnesses.
A separate 176-byte refusal in `retain_linear` allowed correct
removal on both revisions and tripped the probe's blanket
error expectation. That cache is optional.

Audit elevated span storage and clamped assembly, full-domain
trim under denied work, weight materialization, reversal,
similarity and derivative rows next. The symbolic identity
still returned `InvalidSimilarityTransform` on the parent.

### Verification

- Passed 171 selected native tests, 169 on WASI (two layout
  tests require 64 bits), 21 doctests and 59 release consumer
  tests. Workspace formatting, all-feature Hypercurve library
  and test Clippy and release storage-test Clippy passed.
  Both Clippy runs denied warnings.
- Default and all-feature public and private Rustdoc passed
  field, link and rendered checks. Paired annotation verified
  all 45 hidden equality members. Matched 3,701 expanded tests
  and checked 3,473 local fields. Added the missing local
  cache-slot description, then rechecked expanded registration,
  JSON, native regressions and source inventory.
- Passed 15 registration and 14 interval fixtures. Updated
  four interval line references. Counted 1,275 documented
  block locals and 102,865 literal descriptions among 104,694
  parsed declarations. Inner docs account for 1,826 and
  README inclusions for three. Manual review remains open.
- The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  still matches 40 archived failures and four controls plus
  three R7 failures and five passes. No new CORE run. No full
  CI, native serialization, peak memory or shipped size claim.

Local evidence branch `rustdoc-nurbs-insertion-20261229` at
`823e86cbea613bf4e33561a817f250b982fa6893` retains `docs/evidence/2026-12-29-nurbs-insertion`
(120 files, 551,149 bytes, digest `a039f1383882450e76a3e1c9eaf493e14b12db233a5b20003e858156475c2bfc`).

## Rational midpoint complement (29 December 2026)

On `0583a4302c459dcda3cfdd1ea80835b24056bbba`, an exact
`1 − 1/2` built and negated an intermediate negative half.
Refusing its allocation could abort a NURBS edit. In Hyperreal
`rational/arithmetic/ops.rs`, the existing exact positive-half
predicate now identifies the unique fixed point of `1 − x`
after zero identities and lazy reduction. Share the canonical
operand, record one logical temporary and add no cache link.
The guard uses integer data only. Both ordinary and transient
subtraction retain the direction of every other difference.
No caller, policy or public type changed (P1, P3–6, P8–10,
P14–20 and P35–37).

Reviewed the changed lines of that kernel,
`rational/arithmetic/retention_tests.rs` and
`examples/allocation_profile.rs` against the construction,
query and retention paths, Real subtraction, homogeneous
blending and inverse knot refinement. This supplements prior
file reviews. The new ownership and allocation assertions
failed on the parent. The independent BigRational checks cover
`63/127`, `64/127`, negative half, reversal, negation and weak
release. Unreduced `5/10` requires one reduction on first use
and none on reuse. The allocator example checks shared storage without
new allocations for Rational, transient Rational and Real.

### Allocation refusal and exact replay

Each child process refused one successive request during
insertion at 1, its inverse or subdivision. The quadratic
has controls (0,0), (2,4), (4,0), unit weights and knots
`[0,0,0,2,2,2]`. Every typed storage failure identified the
operation and family, mapped to resource unavailability and
allowed retry. The counts exclude the first unrefused success.

| Operation | Requests before → after | Aborts before → after | Typed failures after |
| --- | ---: | ---: | ---: |
| Insert | 11 → 9 | 4 → 2 | 7 |
| Remove | 16 → 10 | 7 → 1 | 8 |
| Subdivide | 22 → 19 | 5 → 2 | 17 |

One further removal denial in each version skipped the optional
176-byte linear memo and recovered the original curve exactly.
The exploratory harness expected an error there and exited 101.
Five 104-byte aborts remain. Insertion and subdivision each
initialize a small dyadic and a small integer. Inverse blending
still allocates for `3 − 1`. Archived stacks distinguish these
sites from checked owners of equal size. Ungated `Arc::try_new`
failed with E0658 on Rust 1.95, 1.100, the installed nightly
and an isolated 1.101 trial. No toolchain requirement changed.

Under STRICT and APPROXIMATE_512, the spline probe matched
12 path records, two jets, two receipts, 52 dispatch rows
and two rational snapshots. Native SVG export and exact import
of source, insertion and both split halves matched under each
policy. Six successive cuts retained all positions, triangle
indices, exact volume checks, paired edges and construction
evidence. The first cut reused more sums and products.
See [cost and rejected integer reuse](feature-tradeoffs.md#rational-midpoint-complement-29-december-2026)
for changed counts and measurements.

### Checks on the retained change

- All-feature and default Hyperreal library runs passed
  1,236 and 1,110 tests with four ignored in each. Doctests
  passed 46 and 39. Release tests passed 1,655 with four
  ignored. The two focused tests and allocator example also
  passed on Rust 1.95. Hypercurve passed 301 selected units
  and 39 integrations. Hyperinterval and Hyperlimit passed
  303 library tests together. The three root release storage
  and failure suites passed 59 tests.
- Warning-denied all-target, all-feature Clippy passed for
  Hyperreal and Hypercurve. Default and all-feature public
  and private Hyperreal docs passed field, generated member,
  link and public API checks. The separate paired default,
  all-feature and dispatch runs exposed 21, 30 and 30 raw
  compiler Eq marker gaps. All annotated pages and indexes
  verified. Expanded inventories matched 1,114 and 1,240
  registered tests and the example's single test.
- Formatting, 15 registration tests, 14 interval tests,
  115 integration digests and 1,275 block-local declarations
  checked. Of 104,696 parsed declarations, 102,867 had literal
  docs. The remainder used 1,826 inner docs and three README
  inclusions. These counts do not certify all configurations.
- The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  matched the archived 40 failures, four controls and R7's
  three failures and five passes. No new CORE run or full CI.

Local evidence branch `rustdoc-rational-owners-20261229` at
`e30a66d48f8c616811a9f1f327d4d06fe014e894` retains `docs/evidence/2026-12-29-rational-owners`
(255 files, 1,507,987 bytes, digest `ca1357f0299f5f0c081b8d8980b806832ad4a09110387feba941415a23050c94`).

## Strict similarity admission (29 December 2026)

On `e4e202d3a`, let `z = sin(e+1) - sin(e) cos(1) - cos(e) sin(1)`.
The addition formula makes this zero. The strict scalar oracle
could not prove the sign, and Hypercurve rejected the identity
with columns `(1,0), (z,1)` as invalid. A rational identity also
succeeded after the enclosing work scope had refused a charge.
Both regression assertions failed on the parent.

Reviewed the following changes and their immediate callers for
P6, P8–10, P12–20, P30 and P35–37.

- Hypercurve `transform.rs`, `error.rs` and `policy.rs` keep the
  strict sign order for squared length difference, dot product and
  determinant. A proved violation suffices even with another sign
  unknown. Otherwise an unresolved proof carries `RealSign`.
  Shared work denial blocks publication and a fresh retry can succeed.
  [Caller changes](../MIGRATIONS.md#exact-similarity-admission-2026-12-29)
  also cover the finite adapter's exact recertification.
- `polynomial_curve_pair_charts.rs` propagates failure even for
  the identity chart. `bezier_region.rs` caches the full decision
  for the current transform. Required paths retain the family and
  reason. A disproved similarity still leaves a similarity-only
  family unsupported under that affine map. In `svg.rs`, independent
  affine proofs remain available after a geometric decline. Work
  refusal stops the operation. Reviewed the native point, fidelity
  and polynomial readers and tested reclassification during replay.
- HyperBRep `error.rs` and csgrs `src/errors.rs` preserve the
  distinction between an undecided sign and exhaustion. Regressions
  include root candidates, storage failures, cached refusals,
  contradictory signs, reflection and retry.
- Separately, `tests/exact_path_failures.rs` failed on both revisions
  with 213 Hyperlimit dispatches in debug. Instrumenting an isolated
  copy located two five-comparison checks of canonical linear
  witnesses in Hypersolve. Require exactly 131 rational comparisons
  with debug assertions and 121 without. Both retain eight orientation
  filters and 74 structural signs. No production dispatch change
  was needed for this discrepancy.

Evidence on this cut follows.

- Under STRICT and APPROXIMATE_512, the parent and revision agreed
  on all 625 integer linear parts with entries from −2 to 2.
  A signed quarter-turn oracle admitted 48 per policy. Checked
  orientation, squared scale, point images, all rejection types and
  exact dispatch records. A reflected, scaled quadratic NURBS after
  knot insertion survived native SVG replay and a second transform
  with certified start `(11,10)`. All four documents matched byte
  for byte. No performance or universal closure claim.
- Hypercurve passed 92 selected units, 220 integration cases
  and 21 doctests. After both SVG suites passed in release,
  stopped duplicate debug runs. Region replay passed all 23
  in debug separately. Parallel replay completed 12 of 13
  in debug. The four-source case passed in release only. HyperBRep passed 46 focused tests. csgrs passed
  60 per profile and 22 additional debug SVG adapter tests. All 13 selected WASI tests passed. Scoped Clippy
  with warnings denied and workspace formatting passed.
- Public and private docs, field and link checks covered Hypercurve
  default and all features, HyperBRep all features and csgrs with
  curve and dispatch tracing. Of 1,707 derived Hypercurve methods,
  the raw private check flagged 45 compiler `Eq::assert_fields_are_eq`
  entries. Verified the annotated output and generated index.
  Expanded registrations matched 3,707 Hypercurve, 796 HyperBRep
  and 59 root tests. Test JSON had no missing declarations, re-exports
  or authored implementation members. Derived members are a
  separate inventory.
- All 1,275 local declarations had literal docs. Of 104,706 parsed
  declarations, 102,877 had literal docs, 1,826 used inner module
  docs and three included a README. All 115 integration digests matched.
  Refreshed four interval candidate locations and retained 3,526
  historical and external rows. Inventories do not establish a
  line-by-line review of other files or configurations.
- The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  matched its archived source, 40 failures, four controls and R7's
  three failures and five passes. No new CORE execution or full CI.

Separate open witness in `followup.rs`. Translating a seven-line
`CurveString2` succeeded until a one-shot refusal of the 336-byte
segment buffer on this host. Both revisions aborted (exit 134).
Check the output vector and material and hole contour buffers
before claiming storage closure.

Local evidence branch `rustdoc-similarity-20261229` at
`7644c45757af3890910d86988554dfb5b746e95c` retains `docs/evidence/2026-12-29-similarity`
(112 files, 434,259 bytes, digest `43fe044b531c18a4869468d5290bce05deb53d193d48e62ce7a771cff086a634`).

## Native transform storage (29 December 2026)

On `cab120c6c`, refusing the 336-byte output buffer for seven
translated lines aborted a process on this host. A separate
refusal while building a contour table for a transformed region
returned a two-loop success. The backtrace passed through
`certified_line_image_region` and `transform_affine_raw`.
The two storage errors have different owners.

Reviewed changed functions and immediate callers for P6, P8–10,
P12–20, P30 and P35–37.

- In Hypercurve `transform.rs`, validate the original string before
  reserving its segment array. Reserve material and hole contour
  arrays separately, dropping unpublished results on failure.
  `region.rs` transfers the owned arrays to admission, removing
  the sole caller's two deep copies and the borrowing helper.
- In `bezier_region.rs`, native path reconstruction now uses
  fallible segment and contour buffers. A geometric decline may
  still leave the exact retained representation usable. The
  native similarity check and the affine image's line cache now
  propagate resource refusals before publication.
- Regressions in `transform.rs` and
  `bezier_region/tests/loop_roles.rs` exercise the initial square
  view, failed caches, both contour roles, per-path segments,
  reflection and retry. Checked a material interior, hole interior
  and both boundaries. `tests/storage_failures.rs` denies the real
  output layout once and checks every endpoint on retry.

Results on this cut follow.

- Fresh builds of parent and revision reproduced the abort and
  then returned `StorageUnavailable` with successful retry.
  Under STRICT and APPROXIMATE_512 a reflected square with a
  square hole retained identical dispatch records, certification
  and native SVG bytes across revisions. Checked exact locations
  after replay and a second reflection. These checks cover the
  named buffers and fixtures only.
- Hypercurve passed 51 selected units, 234 distinct integration
  cases and 21 doctests. The two longer SVG suites ran in release.
  The 68 additional contour, stroke, affine, admission and SVG
  cases ran in both profiles. HyperBRep passed 46 focused tests. csgrs passed
  61 per profile and 22 debug SVG adapter tests. All 18 selected
  WASI cases passed. Workspace formatting and scoped warning-denied
  Clippy passed.
- Hypercurve default and all-feature public and private docs,
  links and fields passed. The raw all-feature private check
  identified 45 compiler `Eq::assert_fields_are_eq` entries among
  1,707 derived methods. Verified generated pages and index.
  Expanded registration matched 3,711 Hypercurve and 52 root
  storage tests. Test JSON had no missing authored items.
- All 1,275 block-local declarations had literal docs. Of 104,711
  parsed declarations, 102,882 had literal docs, 1,826 used inner
  module docs and three included a README. All 115 integration
  digests matched. Six interval locations moved. The inventory
  leaves the manual review of other scopes open.
- Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived evidence. No new CORE execution or full CI.

Local evidence branch `rustdoc-transform-storage-20261229` at
`1b6f236f4209bccdc2f0a3cb07a4f774bf307d8a` retains `docs/evidence/2026-12-29-transform-storage`
(109 files, 319,417 bytes, digest `3cfc5e038a58eba8f090a89e2e3b2ee4d9277655ba626ab228faf97c39aeb952`).

## Curve string storage and sweep (29 December 2026)

On `01f603e23`, five independent processes aborted when the
allocator refused one matching request. Linking and extending
needed seven segment slots, bridging and trimming needed eight,
and growing the contact list needed eight event slots after a
partial result. The first trim probe missed the request by
targeting seven slots. Reproduced all five with the corrected
probe. On the revision each returned `StorageUnavailable` and
a retry on the original inputs matched its complete control.

Reviewed changed functions and immediate callers for P6, P8–10,
P12–20, P30 and P35–37.

- In Hypercurve `curve_string.rs`, reserve segment buffers and
  write reversed traversal directly into the destination. Drop
  the unused connector index. Keep visits in source order and
  borrow the sole usable trim hit. Repeated hits, overlaps and
  undecided relations still block ambiguous trims. Resource
  failures stop the query before publishing contacts.
- In the sparse sweep each interval records the opposite start
  count at entry. At exit the starts added since entry give all
  overlaps for which that interval opened first. Starts precede
  ends on ties. Restore original pair order before dispatch.
  Compared against inclusive integer inequalities on 64 by 65
  boxes, including point intervals. Checked dense and missing
  bounds, allocation refusals, cancellation and retry.
- In `bezier_region.rs` and `curve_region_boolean.rs`, propagate
  segment and contour storage failures during native retention.
  `native_region_tests.rs` covers both traversals of two
  semicircles. `tests/storage_failures.rs` exercises the five
  allocator failures and checks 49, 190 and 769 box comparisons
  for 7, 64 and 257 segments per input under both policies.

Results on this cut follow.

- Across revisions, exact contact records, dispatch and rational
  counts and certification matched under STRICT and APPROXIMATE_512.
  In three warm debug iterations with 1,024 segments per input,
  requested bytes fell from 443,304 to 295,848 for reversed links
  and from 4,681,608 to 4,385,880 for intersections. Peak live
  deltas fell from 147,456 to 98,304 for links and stayed at
  1,028,968 for intersections. Both operations ended at zero
  live delta. These measurements cover these fixtures only.
- Hypercurve passed 31 selected units, 157 integration cases and
  21 doctests. All 22 selected WASI cases passed. csgrs passed
  64 tests per profile and 22 debug SVG adapter cases. Workspace
  formatting and scoped warning-denied Clippy passed.
- Hypercurve default and all-feature public and private docs,
  links and fields passed. Of 1,707 derived methods, the raw
  private check flagged 45 compiler `Eq::assert_fields_are_eq`
  entries. Verified generated pages and index. Expanded
  registration matched 3,714 Hypercurve and 55 root storage
  tests. Test JSON showed no missing authored items.
- All 1,275 block-local declarations had literal docs. Of 104,715
  parsed declarations, 102,886 had literal docs, 1,826 used inner
  module docs and three included a README. All 115 integration
  digests matched. Updated 19 interval locations. Manual review
  of other scopes and allocation inside segments remains open.
- Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived evidence. No new CORE execution or full CI.

Local evidence branch `rustdoc-string-storage-20261229` at
`5237e4b877240e60cdadc78b4d90bb01435e7237` retains `docs/evidence/2026-12-29-string-storage`
(82 files, 345,243 bytes, digest `d376a017bb53201ce07062eb728a9db9d5627b59710ee7843d307a9fbea40eca`).

## Native reversal and offset history (29 December 2026)

On `712a1ebda`, Linux aborted in six isolated allocation refusals.
The first zero offset needed a 32-byte chord and 72-byte history.
Reversing a line offset by three needed a 32-byte reversed chord,
104-byte scalar negation and 72-byte replacement history. Reversing
a unit quarter circle needed 352 bytes for directed facts. The
probe refused one request per process. All six exited 134 on the
parent and zero on the revision. The revised line reversal made
no requests. The other three cases reported storage failure and
succeeded on retry.

Reviewed line restrictions, parallel supports, arc construction
and reversal in `crates/hypercurve/src/segment.rs`, their quadratic
images in `bezier.rs` and the affected consumers in Hypercurve,
Hyperbrep and csgrs (P4, P6, P8–P10, P12–P20, P30, P35–P37).
A line now retains the first directed offset chord and signed
distance. Reversing toggles traversal relative to this chord.
A later trim can acquire a different chord, so its direction
is tracked separately. The first offset of a reversed restriction
still orients the source to traversal. On a cold zero offset,
copying the line too early lost the newly initialized shared
chord. The new test failed on the intermediate implementation
and passed after delaying the copy.

A reversed arc needs new directed facts. Reserve those fallibly,
carry certified sweep information and preserve the incident conic.
Corner extensions retain the circle but change the sweep. Ring
assembly now stops on a refused buffer or edge. The evolving
skeleton and tensor measurement paths distinguish storage errors
from invalid radii. A quadratic transports its line evidence or
reports the failure. A proved point collapse under a singular
affine map can still return the three transformed controls.
The [migration](../MIGRATIONS.md#native-reversal-and-affine-line-evidence-2026-12-29)
covers all three public return changes. Callers migrated directly.

- The two policies gave the same certified endpoints as the
  parent. On the segment from (0,0) to (6,0), offset left by
  three, reverse, offset by zero then two, reverse and offset
  by minus one. The reversed intermediate lies at y = 1 and
  the final segment equals the input. The quarter circle
  survives double reversal. Keeping the first frame changes
  arithmetic dispatch. Same-basis additions fell from 14 to
  13 and subtractions rose from 12 to 13. Three direct
  structural sign resolutions remain. The regression checks
  these counts. The archive includes rational counters.
- For 128 warm debug iterations under each policy through
  drop, line reversal fell from 256 allocations requesting
  13,312 bytes to zero. Reversal followed by an offset fell
  from 640 to 384 allocations and 49,152 to 34,816 bytes.
  Arc reversal kept 128 allocations, each 344 bytes instead
  of 352. All final live deltas were zero. These fixtures
  establish neither throughput nor a general allocation bound.
- A wider fillet selection passed 131 of 132 tests. Both
  the parent and the native patch reported a false Boolean
  `StorageUnavailable` when comparing a reversed spline fillet
  with its reference region. Traced overlap ordering to the
  parallel normal frame in
  `crates/hypercurve/src/bezier_offset/cusp_semicircle/frames.rs`.
  On this unit-weight line, the constant coordinate has an
  empty derivative row.
  The frame now embeds this zero directly in its selected
  field. The dense constructor requires a nonempty axis.
  Speed is already proved positive, so failure to store its
  nonempty tensor must propagate. The new test in
  `crates/hypercurve/src/bezier_offset/conversion_tests.rs`
  failed before the repair. Under both policies it now refuses
  the root row, retries, proves the denominators positive and
  checks C = P + 2N and C − N for horizontal and vertical
  lines. The original nonlinear fillet case passes including
  the certified empty XOR.
- Formatting and warning-denied Clippy passed for Hypercurve
  and Hyperbrep with all features and targets and for the
  selected csgrs library and tests. Before the frame repair,
  82 focused debug and 194 optimized integration tests passed.
  Two duplicate debug processes were interrupted after the
  outstanding tests passed in release. Those runs had 99 of
  101 unit and 21 of 22 fragment passes. Neither counted as
  a completed debug suite.
- After the frame repair, 27 selected debug tests and a
  three-test debug run including the original failure passed,
  as did 159 optimized units, 224 optimized integration tests,
  61 WASI tests, 21 doctests, 74 Hyperbrep tests, 74 csgrs
  tests in both debug and release and 22 SVG tests. Selections
  overlap. Clean patch replay reproduced the allocation probes,
  traces and counts.
- Warning-denied default and all-feature public and private docs
  passed for Hypercurve and Hyperbrep. Checked fields, links,
  generated members and test JSON. The raw paired Hypercurve
  inventory had 45 compiler `Eq::assert_fields_are_eq` entries.
  The generated index passed. Expansion matched registration
  across 12 binaries including 3,723 Hypercurve and 798 Hyperbrep
  unit tests. All 1,275 block-local declarations had literal
  docs. Of 104,732 parsed declarations, 102,903 had literal
  docs, 1,826 used inner module docs and three included a README.
  All 115 integration digests matched. Refreshed 66 interval
  locations. Repository-wide manual review remains open.
- A separate arc from (1,0) to (4,0) with bulge 7/11 reverses
  twice correctly. Refusing the first allocation during reversal
  still aborts at 104 bytes. Negating just the cloned bulge
  independently reproduces the abort. Track this in Hyperreal
  alongside the earlier scalar failures. Signed bulge comparison,
  initial quadratic line promotion and tangent contact storage
  also need follow-up. Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived logs. No new CORE run or full CI.

Local evidence branch `rustdoc-reversal-20261229` at
`93ddbb8c2df1a9e22073062f4534e425b6b2ff8b` retains `docs/evidence/2026-12-29-reversal`
(218 files, 819,738 bytes, digest `c93cab069277162077fdc399c804eb57c7a6083e4a5e9933be5a7fd8b1263e40`).

## Signed bulge views (29 December 2026)

On `c10730028` a directed arc with endpoints (1,0) and (4,0)
and bulge 7/11 reversed twice successfully. On Linux the first
allocation refusal during reversal aborted at 104 bytes. Comparing
its closed arc-and-chord boundary with an independently authored
opposite traversal also aborted at 104 bytes. A third process
reproduced the same failure negating the cloned coefficient alone.
The latter remains open in Hyperreal (P1–P6, P8–P10, P12–P20,
P30, P35–P37).

Reviewed `crates/hyperreal/src/real/arithmetic/comparison.rs`,
`crates/hyperreal/src/real/exact_set.rs` and
`crates/hyperreal/src/real/immediate_equality_tests.rs` throughout.
Compared the new view with scalar negation, the existing basis
and opposite-scale query, rational retention and the set scan in
`crates/hyperreal/src/real/arithmetic/facts.rs`. Negating a
`SignedRealRef` exchanges variants. Its source keeps its sign.
Reading the directed value borrows a direct source or constructs
an owned inverse. The latter can allocate. Equality follows the
same structural test as the signed coefficients, including the
shared basis requirement. A failed comparison leaves possible
mathematical equality open. Inspection can still canonicalize
lazy ratios or traverse symbolic graphs.

Sign and signed-unit counts follow traversal. Zero status,
signed-power-of-two eligibility, denominator buckets, maximum
storage and dependency masks follow the original representation.
The test checks the individual and combined summaries and all
ordered comparisons of 18 views, including both views of zero,
a 522-bit scale and symbolic near cancellation.

Reviewed `crates/hypercurve/src/bulge.rs`, the directed arc
paths in `crates/hypercurve/src/segment.rs` and the affected
callers. Arc equality, reversed boundary comparison, reflections,
concentric offsets, aggregate facts and the editor projection
consume the sign. Signed area and native SVG metadata use the
directed coefficient. Native replay validates it against the
support and sweep and can store it directly. The
[migration](../MIGRATIONS.md#directed-arc-bulges-2026-12-29)
covers both library exports, owned materialization and inference
for empty iterators.

- Under both policies tested minor, semicircular and major arcs
  against independently constructed opposites. Checked repeated
  reflection and reversal, signed areas, string and arc facts,
  parallel composition and a second reversal after exact replay.
  The reversed 7/11 arc and authored opposite gave identical
  metadata. Re-encoding the decoded path preserved those bytes.
- Reapplied the patch to an archived parent tree. Comparing
  the closed boundaries needed no allocation. Refusal of the
  directed arc owner returned `StorageUnavailable` and retry
  succeeded. The permanent test in `tests/storage_failures.rs`
  also checks 13/17 and rejects an extra allocation. Explicit
  scalar negation still exited 134. In the parent trace the
  first policy made one temporary and the second recorded one
  rational negation. The revised first and repeat reversals
  recorded neither under both policies. For 128 warm debug
  reversals through drop each policy on both revisions kept
  128 allocations, 44,032 requested bytes, 344 peak additional
  bytes and zero live delta. No throughput or general bound
  follows from this measurement.
- Formatting and warning-denied Clippy passed for the affected
  libraries and targets, selected csgrs targets and the editor
  on Linux and browser WASM. Passed 341 broader Hyperreal tests,
  68 doctests and, in debug and release, 64 Hypercurve units,
  157 Hypercurve integration tests, 66 csgrs tests and 87 native
  editor tests. Selections overlap. The direct Hyperreal WASI
  test build hit the GMP test dependency's cross-compilation
  guard. On WASI 64 Hypercurve tests and the same signed scalar
  matrix as a downstream test passed. Browser validation covered
  compilation and docs only.
- Verified default and all-feature private and public Rustdoc
  for both libraries. Corrected the export summary paragraph and
  repeated the page checks after source positions stabilized.
  The raw paired runs identified 30 Hyperreal and 45 Hypercurve
  compiler `Eq::assert_fields_are_eq` entries. The generated
  member index and annotated pages passed. Checked private
  editor links on both targets. Expansion matched registration
  across six binaries, including 1,241 Hyperreal, 3,726 Hypercurve
  and 87 editor tests. All 1,275 block-local declarations and
  102,921 of 104,750 parsed declarations had literal docs.
  Another 1,826 used inner module docs and three included a
  README. All 115 integration digests matched. Updated seven
  interval locations. A ledger reference for each of 3,562 Rust
  files does not establish complete manual review.
- Isolated two further allocation failures in
  `crates/hypercurve/src/bezier.rs`. After warming midpoint
  arithmetic on (0,0) to (2,0), refusing the 72-byte quadratic
  line owner aborted. With two tangent parabolas at the line
  ends, refusing the separate 136-byte contact slice also
  aborted. Both controls passed. The contact fixture was
  exposed only in the scratch copy. Follow caller storage in
  `crates/hypercurve/src/bezier_region/offset_joins.rs` and
  `crates/hypercurve/src/curve_corner_cuts.rs`. Rechecked the
  [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived evidence. No new CORE run or full CI.

Local evidence branch `rustdoc-bulge-20261229` at
`7677bcf0c219213c97d61e1efba65c5d85ff99c1` retains `docs/evidence/2026-12-29-bulge`
(155 files, 561,818 bytes, digest `f9a1dbb8c946bf9e6755fad03542e1f8524e0c87527a117d2eefd66b0aa9d796`).

## Quadratic promotion and subdivision (29 December 2026)

On `d7b97a013` the line from (0,0) to (2,0) promoted to a
quadratic with control (1,0). After warming midpoint arithmetic,
refusing its 72-byte proof owner aborted the process on x86-64 Linux.
With tangent zero-distance parabola offsets at both ends, refusing
the 136-byte contact slice also exited 134. A midpoint split of the
promoted line returned both children even when either proof owner
was denied. The fallback rebuilt controls without the unavailable
evidence (P4, P6, P8–P10, P12–P20, P30, P35–P37).

Reviewed the affine proof, endpoint contacts and cache in
`crates/hypercurve/src/bezier.rs`, quadratic restriction and
subdivision in `crates/hypercurve/src/bezier_split.rs`, and the
affected caller paths in the archived file list. The
[migration](../MIGRATIONS.md#quadratic-line-promotion-and-subdivision-2026-12-29)
changes both quadratic entry points to return `CurveResult`.
Checked the example on an extrapolated split at two. The controls
still follow de Casteljau. A split at zero or one keeps the original
line on the noncollapsed side. A negative parameter scale changes
the directed tangent relation. An unresolved direction requires
a fresh chord check and cannot certify directed contacts.

- The line and optional contact slice share one fallible construction
  path. Checked actual allocation refusal and retry on a clean parent
  with the patch applied. Both process aborts now yield
  `StorageUnavailable`. Neither child escapes a denied split.
  `tests/storage_failures.rs` refuses the line owner during promotion
  and on either side of a split. Hypercurve also refuses contact
  workspace, shared contacts, line support and proof storage.
- Checked contextual errors, budget denial and successful reuse in
  the affected cache, degree-one spline spans, chamfer extension,
  miter joins and Boolean line runs. A denied second leg leaves the
  original prefix intact. Retained-loop classification distinguishes
  refused carrier storage from an unavailable geometric shortcut.
  Checked reversal, offset and tangent relations on the survivors.
- For each policy, 128 warm debug iterations promoted (0,0) to (8,4)
  and split an earlier promotion at one half. Checked exact controls,
  endpoints and certification. The recorded operation summaries and
  temporary counts matched the parent. Both builds made 1,920
  allocations for 166,912 requested bytes, 992 peak additional bytes
  and zero live delta through drop. The unit test fixes the dispatch
  counts for this fixture. These measurements give no general
  throughput or memory bound.
- Formatting and warning-denied Clippy passed for Hypercurve and
  selected csgrs targets. Passed 78 focused tests on Linux and WASI,
  50 further Linux units, 22 doctests and 67 downstream tests in
  both debug and release. The overlapping release selection passed
  119 Hypercurve unit tests and 251 integrations, including the three
  normally ignored stroke regressions. Ran each of the two affected
  editing benchmark workloads once.
- Verified default and all-feature public and private Rustdoc. The
  all-feature run checked 3,452 fields, 4,168 private pages and 601
  public pages. The raw paired run flagged 45 compiler-generated
  `Eq::assert_fields_are_eq` entries. Verified the generated member
  index and annotated pages. Checked the editing benchmark inventory
  and matched 3,885 documented tests to registrations in six binaries.
  All 1,275 block-local declarations and 102,930 of 104,759 parsed
  declarations had literal docs. Another 1,826 had module docs inside
  the child and three included a README. Verified 115 integration
  digests and refreshed 89 interval entries. This is a partial
  semantic review.
- Scalar arithmetic still has separate allocation limits. Review the
  separate algebraic chord contact owners in
  `crates/hypercurve/src/bezier_offset/algebraic_chord.rs` and the
  transformed contact list in `crates/hypercurve/src/bezier_region.rs`.
  Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived failures, controls and leak records. No new CORE
  run or full CI.

Local evidence branch `rustdoc-promotion-20261229` at
`f2820736bcafce168ef615964590e51b8f6d2db1` retains `docs/evidence/2026-12-29-promotion`
(127 files, 378,081 bytes, digest `54a263ff521545c35af53a16317984d1cbdc402291ad38b3a690ced08fe0cc54`).

## Algebraic chord storage and contacts (29 December 2026)

On `b2394694f` two exact zero-distance parabolic parallels have
horizontal limiting tangents at (0,0) and (2,0). In separate
processes the chord between those points constructed normally.
Refusing storage for its contact slice or a private copy of a shared
chord aborted. So did denial during reversal and forward collinear
merge. After moving point construction outside the refusal window,
the 88-byte chord record itself aborted during construction,
restriction and merge on x86-64 Linux. The initial probes that
included point construction also reached a 104-byte refusal.
These sizes describe individual allocations on this build.

Two directly observed losses of incidence had the same symptom.
An axis-aligned quadratic with a tangent witness yielded a Boolean
carrier with no contacts. A cached reflection of a chord tangent
at (0,1) also returned an empty list. The region caller had been
adding contacts to its own copy after caching. Added both failures
as tests alongside storage, traversal and retry cases (P4, P6,
P8–P10, P12–P20, P30, P35–P37).

Reviewed the chord data and selected parameter records in
`crates/hypercurve/src/bezier_offset.rs`, their builders, cuts,
joins, reversals and transforms in
`crates/hypercurve/src/bezier_offset/algebraic_chord.rs`, the
native chord replay module and the affected paths in the archived
file list. Checked their Boolean, intersection, offset, fillet and
point-order consumers. The point-ordered support can extend past
the original segment. Only a certified interior cut gets that
additional fact. A reversed cut negates a retained unit tangent
and changes the monotone coordinate direction. A refused proof
cannot publish a different cut.

- Shared chord records, tangents, interior parameters and contact
  slices use fallible storage. The Boolean axis shortcut shares
  the promoted line's original contacts. Similarity transport
  transforms them before cache insertion, including on a supporting
  chord. A general affine map carries no such similarity guarantee.
  Checked both policies, merged contacts, reverse and double reverse,
  exterior cuts of the (3/5,4/5) direction, a reflected parallel,
  denied work and miter rollback. The real allocator test in
  `tests/storage_failures.rs` denies the first chord record in
  public construction and reversal, verifies the operation and
  storage blocker, then retries.
- Reapplied the patch to a clean parent. The six chord fixtures
  passed ten targeted denials and retries. Over 128 warm debug
  iterations of all six cases through drop, both policies retained
  certified results and identical operation summaries. Allocation
  calls changed from 28,032 to 27,904, reallocations from 128 to
  zero, requested bytes from 3,122,176 to 3,022,848, and peak
  additional live bytes from 3,688 to 3,616. Both live deltas
  were zero. This is a fixture measurement only.
- Formatting and warning-denied Clippy passed for all Hypercurve
  targets with all features and the selected csgrs targets. Passed
  112 focused Hypercurve cases on Linux with default and all features
  and on WASI with all features, 22 doctests and 68 downstream tests in debug
  and release. The overlapping Hypercurve release selection passed
  447 unit tests including all 143 selected names, and 265
  integrations across nine binaries.
- Default and all-feature public and private Rustdoc passed.
  The all-feature run checked 3,452 fields, 4,168 private pages and
  601 public pages. The raw hidden-item check flagged 45 compiler
  `Eq::assert_fields_are_eq` methods. Verified the generated member
  index and annotated pages. All 3,804 test registrations matched
  documented source across three binaries. All 1,275 block locals
  and 102,940 of 104,769 parsed declarations had literal docs.
  Another 1,826 used inner module docs and three included a README.
  Verified 115 integration digests and refreshed 123 interval
  entries. Manual review remains partial.
- On the revised code, the first public chord refusal returned
  the typed blocker. Continuing past it in `Curve2::try_line` and
  `Curve2::reversed` reached three further aborts in each operation.
  Refusal indices one, two and three targeted 328, 56 and 552 bytes
  respectively. Follow the shared fragment, boxed restricted
  carrier and curve record in `crates/hypercurve/src/curve.rs`.
  Scalar allocation limits are separate. Rechecked the
  [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived evidence. No new CORE run or full CI.

Local evidence branch `rustdoc-chords-20261229` at
`b2e3807d918cd66d6ac37270895297e8a2f2f2b4` retains `docs/evidence/2026-12-29-chords`
(113 files, 387,357 bytes, digest `5a35b29d63ee752fde15f331eb4cbf32426957939e98799611a8f5d2ea8b71f6`).

## Retained curve owners (29 December 2026)

On `d6a2c6447`, warmed public construction of the line from (0,0)
to (2,0) and reversal each survived refusal of the chord record.
Denying any one of the next three allocations aborted the process.
On x86-64 Linux these were the 328-byte shared fragment, 56-byte
boxed carrier and 552-byte public owner. In a separate probe, refusing
three coefficient slots for the image of (2t²,4t²) at the positive
root of 2t² = 1 returned Boundary. The witness was present.

Reviewed all of `crates/hypercurve/src/curve_point/endpoint.rs`,
`crates/hypercurve/src/svg/exact/graph/points/tests.rs` and
`crates/hypercurve/src/bezier_offset/algebraic_chord/point_replay.rs`.
Reviewed the affected sections and callers in the archived path list,
including curve construction, selected subdivision, boundary views,
corner trimming, native point references, spatial conversion and
contour checks (P4, P6, P8–P10, P12–P20, P30, P35–P37).

- The retained carrier owns the fragment and both strict projection
  slots together. The endpoint tag selects a slot without allocating.
  The graph distinguishes start and end even when both share storage.
  Independent owners still compare by the selector and definition.
  Tested detached points after dropping the curve, strict projection,
  separate graph references and replay. The image test now distinguishes
  storage refusal from an absent witness and retries to (1,2).
- The [two fallible views](../MIGRATIONS.md#retained-boundary-and-point-views-2026-12-29)
  propagate failure to their callers. A boundary loop publishes only
  a complete curve slice and checks work on cache hits. A missing
  point-ordered line definition remains a successful absence.
  Hyperbrep tests the chord kind directly when it needs no line.
- Reapplied the patch to a fresh parent. Each 80, 368 and 552-byte
  allocation could be refused separately in both operations. All
  six returned StorageUnavailable with the expected operation. Four
  later controls succeeded. The allocator regressions in
  `tests/storage_failures.rs` check retry, reversal, endpoint
  identity and allocation-free parallel endpoint selection.
  In both policies, 128 debug repetitions through drop retained
  certified results, equal dispatch summaries and zero net live
  bytes. Construction without projection fell from four requests
  to three per line and from three to two per parallel. See the
  [measurements and rejected layouts](feature-tradeoffs.md#retained-curve-owners-29-december-2026).
  A single detached point keeps both projection slots alive.
- Formatting, targeted warning-denied Clippy, the migration example,
  eight all-feature all-target package checks and the README example
  check passed. Passed 46 focused Linux cases with all features,
  45 each with defaults and on WASI, 27 additional point and graph
  tests, 22 doctests and 69 downstream tests in each of debug and
  release. Also passed 26 contour cases and the selected UI test.
  Overlapping release runs passed 164 selected Hypercurve unit
  tests, 457 integrations across 19 binaries (15 existing ignores),
  33 more polynomial cases and 78 Hyperbrep and Hyperbrep-io tests.
- Default and all-feature public and private Hypercurve Rustdoc
  passed. The latter checked 3,450 fields, 4,169 private pages
  and 601 public pages. The raw hidden-item check flagged 45
  compiler `Eq::assert_fields_are_eq` methods. Verified generated
  members and annotated pages separately. Checked private docs
  for Hyperbrep, Hyperdrc and its perf_atlas example. All 4,254
  registrations in 18 binaries matched documented tests. The
  repository scan found literal docs on 1,275 of 1,275 block
  locals and 102,958 of 104,787 declarations. Another 1,826 used
  inner module docs and three included a README. Verified 115
  integration digests and refreshed 153 interval rows. Manual
  review remains partial.
- A separate public probe on the revised build used the left normal
  of (0,0) to (3,4), distance 5 and translation (2,−1). Replaying
  `CurvePointDefinition2::ChordDisplacement` reported refusal of
  the 192-byte memo but aborted at the 320-byte record. Supplying
  (7,11) as origin also exposed a 32-byte abort. With zero work
  and a denied refinement, the inner definition export reported
  Unsupported while the enclosing budget reported BudgetExceeded.
  These remain open. Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived evidence. No new upstream run or full CI.

Local evidence branch `rustdoc-curve-owners-20261229` at
`c7f832fb5b0d92cd52acae54bb560ac7c72354f8` retains `docs/evidence/2026-12-29-curve-owners`
(219 files, 854,547 bytes, digest `24c046bcaef2c91707b1a1b7fdc89e1421cdf9ccf58e1921295c08754e0fd106`).

## Chord displacement replay (29 December 2026)

On `bde775e30`, the previous public probe denied allocations while
replaying a displacement along the left normal of (0,0) to (3,4).
For distance 5 the normal step is (−4,3). Adding (2,−1) gives
(−2,2) from the start and (5,13) from the independent origin (7,11).
Refusal of the replay memo was typed. Denying the displacement
record with either origin or the separate explicit origin aborted
the process. Denying one root refinement inside a zero work budget
made strict definition export report Unsupported. Reproduced the
latter with the new regression on the parent.

Reviewed `crates/hypercurve/src/curve_point/definition.rs`,
`crates/hypercurve/src/bezier_offset/algebraic_chord/point_replay.rs`,
`crates/hypercurve/src/bezier_offset/algebraic_chord/point_replay/tests.rs`,
`crates/hypercurve/src/bezier_offset/conversion_tests/displacement_replay.rs`
and `crates/hypercurve/src/bezier_offset/similarity_point.rs`.
Checked the affected sections of the remaining paths in the archive,
including construction in `crates/hypercurve/src/bezier_offset/algebraic_chord/points.rs`,
support recognition, normalized frames, graph identity, qualified
sources and transformed contact origins. The public comparison
validates both images before taking the shared-storage shortcut
(P4, P6, P8–P10, P12–P20, P30, P35–P37).

- A single checked displacement record serves both chord endpoints
  or retains one explicit origin. The selected endpoint stays in
  the handle. A shared recipe alone cannot identify the
  selected point. Translation can reuse the origin. A reflection
  changes the sign of a left-normal distance and preserves the
  tangent distance. Checked positive and negative steps, failed
  origin and record reservations, a cached reflection, qualified
  dependencies and the exact coordinates on retry.
- Both chord intersection and displacement exports distinguish an
  exhausted scope from inadmissible evidence. A denied translation
  also carries its resource failure. A strict export still declines
  a qualified construction. The public probe returned the expected
  blockers in all five refusal windows and passed seven controls.
  The allocator test retries each failed replay. See the
  [completed allocation windows](feature-tradeoffs.md#chord-displacement-replay-29-december-2026)
  for the normal and tangent cases through strict export, replay,
  exact comparison and drop.
- Formatting, warning-denied Clippy for all Hypercurve targets
  and selected csgrs targets, five all-feature library checks
  and 22 doctests passed. The Linux all-feature unit selections
  passed 250 distinct tests. The same 151 focused tests passed
  with Linux defaults and on WASI. Both debug and optimized
  downstream runs passed eight mixed modeling cases and 62
  storage cases. Seven Hypercurve release suites passed
  188 tests with 12 existing ignores.
- Default and all-feature public and private Hypercurve Rustdoc
  passed. Checked the rendered failure and selector descriptions.
  The all-feature run checked 3,450 fields, 4,169 private pages
  and 601 public pages. Raw hidden-item docs flagged 45 generated
  `Eq::assert_fields_are_eq` methods. The annotated pages and
  generated index passed separately. Verified 3,812 documented
  registrations across three binaries. The scan found literal
  documentation on all 1,275 block locals and 102,961 of 104,790
  declarations. Another 1,826 used inner docs and three included a
  README. Verified 115 integration digests and refreshed 35 interval
  rows. Repository-wide manual review remains in progress.
- On the revised build, replaying a reflection of (7,11) across
  the y axis reached a 384-byte abort after the memo. Intersecting
  (0,0)–(2,0) with (1,−1)–(1,1) survived refusals of the memo
  and both chord records, then aborted on a 112-byte request.
  Both probes used x86-64 Linux. Check the similarity and chord
  pair owners separately. Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against the archived probes. No new upstream run or full CI.

Local evidence branch `rustdoc-displacements-20261229` at
`011c8a51733461b1700dc7709a2ab9eb8761c6d7` retains `docs/evidence/2026-12-29-displacements`
(97 files, 433,435 bytes, digest `e2efabf5706a1029601bc28539a4a8cb99d4b296063b5546a5ecbb006e4c5f10`).

## Similarity and intersection replay (29 December 2026)

On `e2884bcda`, strict definition replay aborted on the 384-byte
image of (7,11) reflected across the y axis and the 112-byte
intersection of (0,0)–(2,0) with (1,−1)–(1,1). Denials of the
memo and the two supporting chords already returned typed errors.
Reproduced both aborts in separate x86-64 Linux processes.

Reviewed `crates/hypercurve/src/bezier_offset/similarity_point.rs`,
`crates/hypercurve/src/bezier_offset/algebraic_chord/selected_points.rs`
and `crates/hypercurve/src/bezier_offset/cusp_semicircle/differentials.rs`.
Revisited the changed sections of point replay, chord construction,
projection caches, miter joins, selected polynomial graphs, angular
incidence, derivatives and their consumers. The archive lists all
33 affected Rust paths (P4, P6, P8–P10, P12–P20, P30, P35–P37).

- Similarities retain the consumed policy and compose through
  compatible ancestors. Both image and support intersection
  records now check storage before publication. A denied pair of
  projective lines leaves the cache empty. Retrying proves that
  the origin lies right of the oriented line y = 1. A failed
  translation preserves this proof on the original pair.
- The public probe returned six storage errors and passed six
  controls in each build. Replayed (−7,11), (1,0) and the oblique
  crossing (2,2) beyond both finite segments. Denied each selected
  graph endpoint and each of two circle derivative images. Verified
  the reflected traversal and derivative vectors (6,8)/5 and (28,4)/5
  after retry. The [allocation measurements](feature-tradeoffs.md#similarity-and-intersection-replay-29-december-2026)
  include strict replay, export, another replay and drop under both
  policies.
- On the parent and the intermediate build, two tests sharing a
  WASI thread exposed a missing observation boundary. After replay
  of a qualified similarity, a transverse algebraic crossing returned
  Unsupported under the provisional policy. Each test now scopes
  its own receipt. The crossing starts with an explicitly qualified
  parent and requires certified inner results under both policies.
- Formatting, warning-denied Hypercurve all-target and selected
  csgrs Clippy, five all-feature library checks and 22 doctests
  passed. Passed 277 distinct all-feature Linux units, including
  109 also passed together on WASI. The default selection passed
  107. The 24 release suites passed 427 tests with 12 existing
  ignores. Debug and optimized csgrs each passed eight mixed
  modeling cases and 63 storage cases.
- Default and all-feature public and private Hypercurve Rustdoc
  passed. Verified 22 rendered method descriptions across the
  builds. The all-feature run checked 3,450 fields, 4,169 private
  pages and 601 public pages. Raw hidden-item docs flagged 45
  generated `Eq::assert_fields_are_eq` methods. Annotated pages
  and the generated index passed separately. Verified 3,816 documented
  registrations in three binaries. Literal docs covered all 1,275
  block locals and 102,965 of 104,794 declarations. Another 1,826
  used inner docs and three included a README. Matched 115 integration
  digests and refreshed 80 interval rows. Manual review continues.
- The oblique crossing still exposes Hyperreal aborts. Three
  72-byte denials reached computable nodes during square root
  construction. Two warmed 104-byte denials reached rational
  subtraction during tangent classification. Cold probes aborted
  on seven of the first eight matching requests. Layout alone
  cannot isolate the intersection owner. Kept the allocator traces
  and a type-specific retry test. Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived probes. No new upstream run or full CI.

Local evidence branch `rustdoc-point-replay-20261229` at
`9e19a6261f1ac2a17753b3eefd44ed1443bb713d` retains `docs/evidence/2026-12-29-point-replay`
(196 files, 777,469 bytes, digest `41f628fc627eaef35fc5bf37d2fc5e5213325150fccf6f26ab9e625c237cf7e0`).

## Transient unit differences (29 December 2026)

On `55bfa4f76` a refused 104-byte rational aborted both inverse
interpolation at 3 − 1 and tangent classification at 1 − 3.
Reproduced the failures with the new root tests in separate
Linux x86-64 release processes. The scalar ownership tests
and allocation profile failed on the same kernels.

Reviewed the changed lines and callers for P1, P3–P6, P8–P10,
P14–P20 and P35–P37. In
`crates/hyperreal/src/rational/arithmetic/ops.rs` canonicalize
marked operands before checking for an existing signed integer
result of magnitude 2 through 64. Within transient arithmetic
either direction can share that result. A miss uses the existing
exact path. Zero, opposite units and the fixed half retain their
special cases. Count one logical temporary on a hit.
`crates/hyperreal/src/rational/arithmetic/retention_tests.rs`
checks independent fraction differences in both orders for
−66 through 66 and wider inputs, weak source release, ordinary
ownership and repeated marked ±15/5 normalization.
`crates/hyperreal/examples/allocation_profile.rs` checks cold
privacy and warm allocation counts through both scalar layers.

In `crates/hypercurve/src/bspline.rs` only the inverse blend
residual enters that scope. In
`crates/hypercurve/src/bezier_offset/algebraic_chord.rs`
the interval translation uses it only for two nonzero rational
coordinate bounds. Leaving zero in the caller's mode allows
repeated negation to share storage. See the
[tradeoffs](feature-tradeoffs.md#transient-unit-differences-29-december-2026)
for timing costs and two rejected changes.

- Extended `tests/storage_failures.rs` to deny every request on
  removal of the inserted knot 1 from the quadratic through
  controls (0,0), (2,4), (4,0) with unit weights on [0,2].
  Ten requests became eight. All eight denials returned typed
  storage errors and retries recovered the source. The old
  optional memo denial allowed exact success. Insertion and
  subdivision each still abort twice at indices 5 and 6.
- For the supporting lines through (0,0)–(1,1) and (3,1)–(4,0)
  check the refused final owner, retry and replay at (2,2).
  One fresh process per request found 15 aborts in 30 cold
  requests and four in ten warm, down from 17 in 32 and six
  in twelve. Four 72-byte computable nodes remain exposed
  even warm. Refusing eleven 104-byte rational allocations also
  aborted cold replay. Successful warm replay under
  both policies preserved trace counts and eight SVG files.
  The spline chains retained exact paths, transformed jets and
  certainty. Each six-cut snapshot matched all 240 points,
  480 triangles, six results and 720 dispatch rows. All 20
  lifetime samples matched, including first peak 325,381 bytes
  and warm peak 343,309.
- Passed five focused scalar checks on Rust 1.95 and 1.100,
  Hyperreal default and all-feature debug units (1,112 and
  1,239) and doctests (40 and 47), and 1,658 release tests.
  Four large tests stayed ignored per unit suite. Passed 356
  targeted Hypercurve units, 39 integration tests, 22 doctests,
  six Hyperinterval and 297 Hyperlimit units, and 81 root tests
  in both profiles. Passed formatting and affected warning-denied
  Clippy. Three Hypercurve units passed on WASI. GMP blocked
  Hyperreal's WASI test build. A direct WASI library probe checked
  266 directed differences through Rational and Real.
- Checked default and all-feature public and private docs,
  including 463/536 Hyperreal fields and 3,316/3,450 Hypercurve
  fields. Link scans passed. Separate raw paired builds still
  lack prose for compiler-generated `Eq::assert_fields_are_eq`
  markers (21/30/30 Hyperreal default/all/tracing, 45 Hypercurve
  all). Supplementary member checks passed separately. Verified
  6,177 documented test registrations across six binaries.
  All 1,275 block locals and 102,969 of 104,798 declarations
  had literal docs. Another 1,826 used inner docs and three
  included a README. Matched 115 integration digests, refreshed
  six interval rows and passed 14 inventory checks. The inventory
  does not establish complete line review.
- Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against the archived 40 failures and four controls across
  20 IDs, separate R7 run and leak evidence. No new upstream
  run or full CI.

Local evidence branch `rustdoc-scalar-replay-20261229` at
`c8a5a93c3a5a97ff931f159ea1710f2863c6a9b6` retains `docs/evidence/2026-12-29-scalar-replay`
(287 files, 1,599,246 bytes, digest `d349649354b70157ab392d7f636bd9358095b3bb2dc94ce0ab55002441c63307`).

## Spline assembly and weight iteration (29 December 2026)

On `78a85300b` the first weight read after quadratic insertion
aborted on a refused 192-byte allocation. The shared carrier also
kept a second copy of authored weights. Denied full-domain trim
could return a certified identity. The allocation traps for spline
assembly, reversal and spatial lifting missed their requests.
Reproduced six failing Hypercurve tests, a Hyperbrep reservation
failure and the public weight-read abort before accepting the fixes.

Reviewed the changed code and its consumers for P14–P20, P30
and P35–P37. The [migration](../MIGRATIONS.md#nurbs-weight-iteration-2026-12-29)
replaces the NURBS weight slice directly. See the
[storage and timing measurements](feature-tradeoffs.md#spline-assembly-and-weight-iteration-29-december-2026).

- In `crates/hypercurve/src/bspline.rs` the homogeneous net owns
  the weights. In `crates/hypercurve/src/nurbs.rs` the iterator
  borrows each weight without requiring finite projection. The
  shared span list and its temporary row are checked. Clamping
  and degree elevation reserve the continuous net of n·d + 1
  controls and n·d + d + 2 knots for n spans of degree d. Each
  full-multiplicity joint requires another control and knot.
  Check growth as those joints are reached. Elevation alone
  verifies shared endpoints, retains periodicity and records
  the continuity-restoring removals. Reversal, transformation
  and derivative rows also propagate allocation failures.
- Full-range subdivision checks denied work before returning
  the shared handle here and in
  `crates/hypercurve/src/polynomial_spline.rs`. Reviewed the
  tests in `crates/hypercurve/src/nurbs/insertion_tests.rs`,
  `crates/hypercurve/src/nurbs/api_tests.rs`,
  `crates/hypercurve/tests/hypercurve_nurbs_interpolation.rs`,
  `crates/hypercurve/tests/hypercurve_open_path_compositions.rs`
  and `tests/storage_failures.rs`. Covered cancellation before
  span publication, retry, discontinuous limits, original
  parameter derivatives and zero weights. The new assembly
  test retains 35 exact rational multiplications under both
  policies. The earlier edit chain retains 133.
- In `crates/hyperbrep/src/construction.rs` spatial extrusion,
  planar lifting and revolution reserve the required output rows.
  Revolution validates the common sign before materializing
  positive weights. In `crates/hyperbrep/src/geometry.rs` reverse
  weights with their controls and keep the negative tests that
  change one control on a NURBS graph. Reviewed row refusals
  and exact retries in
  `crates/hyperbrep/src/construction/tests/publication.rs`.

Each Linux x86-64 debug refusal below used a new process, warmed
the operation on a separate curve, then denied one request on a
fresh unit-weight quadratic with uniform knots 0 through 6 and
controls (0,0), (2,4), (4,4), (6,0). The weight read followed
reversal. Both first-derivative sweeps also had two optional memo
denials with exact success. Every returning denial allowed retry.

| Request | Allocations before → after | Aborts before → after | Final typed errors |
| --- | ---: | ---: | ---: |
| Read weights | 1 → 0 | 1 → 0 | 0 |
| First derivative at 3 | 12 → 12 | 4 → 2 | 8 |
| Clamp [2,4] | 7 → 5 | 4 → 0 | 5 |
| Elevate to degree 3 | 34 → 31 | 13 → 5 | 26 |
| Reverse | 21 → 21 | 4 → 2 | 19 |
| Map (x,y) to (2y + 5, 2x − 2) | 20 → 20 | 3 → 1 | 19 |

The ten remaining aborts were 104-byte Hyperreal rational owners.
Eight reached subtraction of one, one addition of one and one
word-sized addition or subtraction. Four aborts occurred in
homogeneous interpolation during elevation and one in inverse
interpolation. Two reached knot insertion for endpoint extraction
and one reached knot reversal. The last two occurred in power
basis conversion and evaluation. In separate cold release sweeps,
insertion and subdivision still aborted on dyadic and integer
initialization. Removal returned typed errors on all eight refusals.

- Certified paths, jets, receipts, rational summaries and all
  60 dispatch rows matched on the extended chain. All 14 native
  SVG round trips matched byte for byte. Each six-cut snapshot
  matched 240 points, 480 triangles, six results and 720 dispatch
  rows under STRICT and APPROXIMATE_512.
- Passed 116 Hypercurve units each with default and all features,
  21 targeted WASI units, 34 Hyperbrep all-feature units and
  three default units. Passed 82 root tests in debug and release,
  39 SVG, cancellation and interpolation tests, 22 Hypercurve
  and nine Hyperbrep doctests and the migration example.
  The release open-path suite passed 20 tests including all
  three fresh-process NURBS replays and retained 13 ignores.
  Stopped the duplicate debug suite after 16 open-path passes.
  Stopped an extra full Hypercurve debug unit run after ten
  minutes in the offset tests with 1,128 passes and five ignored.
  Formatting and affected warning-denied Clippy passed.
- Default and all-feature public and private builds passed with
  3,315/3,449 Hypercurve fields and 1,626/1,655 Hyperbrep fields.
  Checked 36 rendered entries. Separate paired inventories retain
  45 and 38 raw `Eq::assert_fields_are_eq` prose gaps in compiler
  markers. The supplementary member index and annotated builds
  passed. Rustdoc JSON omits test functions. Checked their expanded
  bodies and 4,666 documented registrations in six binaries.
- All 1,275 block locals and 102,976 of 104,805 declarations
  had literal docs. Another 1,826 used inner docs and three
  included a README. Checked 115 integration digests, refreshed
  seven interval rows and passed 14 inventory tests. Rechecked
  the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived outputs. No new upstream run, full CI or
  repository-wide manual completion claim.

Two follow-up probes failed in scratch copies of the changed code.
On a rational Bézier net with weights (1, 0, 1), the first
`RationalBezier2::weights` read aborted on a refused 144-byte
allocation. The denominator (1 − t)² + t² stays positive even
though the middle control has no affine image. The control
read returned the exact three weights with storage available.

On a finite net with weights (1, 3, 2), refusing the affine row
or any one of its three point owners produced
`ConstructionError::UnsupportedPlanarProfile` in all 24 cases.
Extrusion, plane lifting and revolution each succeeded on retry
for both NURBS and rational Bézier inputs. The public
`affine_control_points` views erase the internal projection
failure. Preserve that cause at the call sites. The archive
contains `projection.patch` and `bezier_weights.rs` for these
open failures.

Local evidence branch `rustdoc-knot-audit-20261229` at
`9b9223c2016e26a9372439f878b8872c0a2b4c0e` retains `docs/evidence/2026-12-29-knot-audit`
(227 files, 1,282,360 bytes, digest `1d77659b349511f27f87f7c97c799f5bd9deaf5f5936d3b9df4ed4341654076a`).

## Affine control views and Bernstein weights (29 December 2026)

On `fcd32187f`, the first `RationalBezier2::weights` read aborted
in a fresh process when the allocator refused 144 bytes. The net
((0,0,1), (1,2,0), (2,0,1)) has no complete affine row, yet its
denominator (1 − t)² + t² is positive and its midpoint is (2,2).
On ((2,0,1), (12,3,3), (6,4,2)), refusing the projection row or
one of its three point owners produced
`ConstructionError::UnsupportedPlanarProfile` in all 24 cases.
Plane lifting, extrusion and revolution each succeeded on retry
for both rational Bézier and NURBS inputs.

For P14–P20, P30 and P35–P37, reviewed homogeneous controls,
strict projection, storage failure and downstream use. The
[migration](../MIGRATIONS.md#affine-control-points-and-bernstein-weights-2026-12-29)
changes both affine views to `ExactCurveResult<Option<&[Point2]>>`.
Authored or projected finite rows yield a borrowed slice.
A proved zero weight yields `Ok(None)`. An unresolved weight,
cancellation, budget exhaustion or storage refusal retains the
family, classification operation and reason in a blocked error.
The regressions cover retry and cached reads. The rational
Bézier weight iterator borrows the original Bernstein weights
in either direction, including zeros. The specialized quadratic
keeps its fixed array.

Reviewed scalar coordinate matching for the unit-weight
quadratic midpoint, endpoint comparisons and derivative
differences in control order. Optional predicate paths can
decline a geometric specialization while preserving resource
failures. The monotonicity regression checks a failed projection
before fallback. The performance example keeps the zero weight
in the 201-bit case and withholds a blocked NURBS shape.

Hyperbrep reserves owned rows, pairs reversed weights with their
controls and reuses the revolution denominator row for the
numerator. Checked the joint normalization of weights (1,3,1)
and knots (0,0,1,2,2), halfpoints 3/2 and 5/2, analytic
validation and Boolean consumers. The spatial regressions
require the blocked planar curve cause through geometry, build
and construction errors. Updated the callers directly.

Reviewed source, example and regression paths follow.

- `crates/hyperbrep/src/boolean_kernel.rs`
- `crates/hyperbrep/src/construction.rs`
- `crates/hyperbrep/src/construction/tests/publication.rs`
- `crates/hyperbrep/src/geometry.rs`
- `crates/hyperbrep/src/geometry/bilinear.rs`
- `crates/hyperbrep/src/geometry/curve_revolution.rs`
- `crates/hyperbrep/src/geometry/tests/control_storage.rs`
- `crates/hyperbrep/src/persistence/tests.rs`
- `crates/hyperbrep/src/topology/validation/analytic_image.rs`
- `crates/hypercurve/examples/perf_atlas.rs`
- `crates/hypercurve/src/bezier.rs`
- `crates/hypercurve/src/bezier_fit/tests.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord/chord_kernel.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord/rational_kernel.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/rational_kernel.rs`
- `crates/hypercurve/src/bezier_split.rs`
- `crates/hypercurve/src/bspline/decomposition_tests.rs`
- `crates/hypercurve/src/curve.rs`
- `crates/hypercurve/src/nurbs.rs`
- `crates/hypercurve/src/nurbs/api_tests.rs`
- `crates/hypercurve/src/point.rs`
- `crates/hypercurve/src/polynomial_spline/api_tests.rs`
- `crates/hypercurve/src/rational_bezier_general.rs`
- `crates/hypercurve/src/rational_bezier_general/intersections.rs`
- `crates/hypercurve/src/rational_bezier_tests.rs`
- `crates/hypercurve/src/svg.rs`
- `crates/hypercurve/tests/hypercurve_bezier_fit_offset.rs`
- `crates/hypercurve/tests/hypercurve_curve_range.rs`
- `crates/hypercurve/tests/hypercurve_nurbs_interpolation.rs`
- `crates/hypercurve/tests/hypercurve_path_closure.rs`
- `crates/hypercurve/tests/hypercurve_rational_bezier.rs`
- `crates/hypercurve/tests/hypercurve_svg.rs`
- `crates/hypercurve/tests/support/retained_bezier_images.rs`
- `tests/storage_failures.rs`

Root cases passed in debug and release (83 each). Default and
all-feature counts were 163 and 164 for Hypercurve and 53 and 56
for Hyperbrep. Also passed 120 release integration cases, 25
debug rational cases, four guide cases, 31 doctests and the
migration example. Eight example cases passed natively and on
WASI. WASI also passed 17 unit cases and the dispatch chain.
Both policies retain 30 exact comparisons, 98 structural signs
and 45 rational dot products on the pinned chain. Formatting
and affected Clippy checks passed with warnings denied.

All 26 SVG exports and exact round trips matched the parent byte
for byte. The elevation, reversal and split probe matched 104
dispatch rows, ten path records and both rational summaries.
It saved five allocations and 1,296 requested and peak live
bytes per chain. Six cuts retained 240 points, 480 triangles,
six certified outcomes, 720 dispatch rows and 15,482 allocations.
See [measurements](feature-tradeoffs.md#affine-control-views-and-bernstein-weights-29-december-2026)
for scope and timing limits.

Public and private documentation and eight link checks passed.
Field checks covered 3,314 and 3,448 Hypercurve fields and
1,626 and 1,655 Hyperbrep fields across default and all features.
Inspected 26 rendered entries and 84 private example pages.
Tracked compiler-generated hidden `Eq::assert_fields_are_eq`
markers separately (45 and 38). Repeated expansion and JSON
collection with all test harnesses after the selected targets
omitted the unit harness. Verified 4,769 registered tests across
12 binaries and 1,276 block locals. The inventory classified
102,984 literal docs, 1,826 inner docs and three README inclusions.
Checked 115 tracked digests and refreshed 31 interval locations.
These counts leave the repository-wide manual review open.

Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived runs. The 20 serial IDs account for 40 failures
and four controls. R7 retains three failures, five controls and
leak evidence. No fresh CORE run or new upstream finding.

Review the infallible collection and shared allocation in
`RationalBezier2::reversed` and both point allocations in
`LineSeg2::point_at` next. These are inspection leads.
The earlier cold and warm scalar allocation failures remain open.

Local evidence branch `rustdoc-affine-views-20261229` at
`64efcabc494605aa49b505e908df6739b9d1dded` retains `docs/evidence/2026-12-29-affine-views`
(207 files, 959,004 bytes, digest `accbc1296e37c01e0bdcaad39e57cbd43be2e701d3969bdacdcc403598b510de`).

## Control reversal and native publication (29 December 2026)

On `8c1c924a7`, seven fresh child processes aborted when storage
was refused on x86-64 Linux. Reversing a weighted quadratic needed
432 bytes for the homogeneous row, 456 for the span and 24 for a
previously populated affine view. Evaluating a horizontal line at
one half built two 104-byte point owners. Reversing a native line
and publishing a prepared span each needed a 552-byte curve owner.
The archived `denial.rs` selects each request independently.

For P14–P20, P30 and P35–P37, reviewed the changed operations and
call sites below. The [migration](../MIGRATIONS.md#fallible-reversal-line-evaluation-and-native-spans-2026-12-29)
covers the four changed return types. All callers move directly.

- Reverse homogeneous controls and the source interval together.
  Carry an existing affine row in reverse order. An interior
  weight of zero requires no division. Comparing a reversed row
  can borrow the original controls. Cancellation or storage
  refusal propagates through materialized subcurves and parallels.
  Reversing a parallel also changes the sign of the distance.
- Evaluate the whole supporting line, preserving either constant
  coordinate. Use one checked result point. Exact comparisons of
  computed coordinates need no point owner. Segment queries retain
  their bounded domain. Hypercircuit clamps the projection to the
  closed segment and forwards resource failures to clearance search.
- On a native curve with established lineage, check publication
  during reversal, span construction, transform, trimming and
  subdivision. Failure on the second child drops the first.
  Hyperbrep reserves the complete row for periodic profile pieces
  and releases any unpublished prefix on failure.

Changed Rust sources, including the standalone comparison and fuzz targets:

- `crates/comparisons/tests/curves.rs`
- `crates/hyperbrep/src/boolean_kernel.rs`
- `crates/hyperbrep/src/boolean_kernel/witnesses.rs`
- `crates/hyperbrep/src/construction.rs`
- `crates/hyperbrep/src/construction/tests/publication.rs`
- `crates/hyperbrep/src/topology/mod.rs`
- `crates/hyperbrep/src/topology/profile.rs`
- `crates/hypercircuit/src/layout/board_boundary.rs`
- `crates/hypercurve/fuzz/fuzz_targets/hyperreal_representations.rs`
- `crates/hypercurve/src/arc_bezier.rs`
- `crates/hypercurve/src/bezier.rs`
- `crates/hypercurve/src/bezier_fit/tests.rs`
- `crates/hypercurve/src/bezier_moment.rs`
- `crates/hypercurve/src/bezier_offset.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests/manual_offsets.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests/pair_radial_replay.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/chord_kernel.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/parallel_kernel.rs`
- `crates/hypercurve/src/bezier_offset/parallel.rs`
- `crates/hypercurve/src/bezier_offset/parallel/circular_incidence_tests.rs`
- `crates/hypercurve/src/bezier_offset/parallel_components.rs`
- `crates/hypercurve/src/bezier_offset/parallel_pair_sets.rs`
- `crates/hypercurve/src/bezier_offset/regression_tests.rs`
- `crates/hypercurve/src/bezier_region/native_fragments.rs`
- `crates/hypercurve/src/bezier_region/tests.rs`
- `crates/hypercurve/src/bezier_split.rs`
- `crates/hypercurve/src/curve.rs`
- `crates/hypercurve/src/curve_corner_chain.rs`
- `crates/hypercurve/src/curve_corner_cuts.rs`
- `crates/hypercurve/src/curve_corner_domain.rs`
- `crates/hypercurve/src/curve_fillet_centers.rs`
- `crates/hypercurve/src/curve_intersection.rs`
- `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
- `crates/hypercurve/src/curve_region_boolean/pair_kernels.rs`
- `crates/hypercurve/src/curve_region_boolean/regularization.rs`
- `crates/hypercurve/src/curve_string.rs`
- `crates/hypercurve/src/curve_subdivision/tests.rs`
- `crates/hypercurve/src/curve_support.rs`
- `crates/hypercurve/src/curve_support_intersection.rs`
- `crates/hypercurve/src/finite_projection.rs`
- `crates/hypercurve/src/fragment.rs`
- `crates/hypercurve/src/intersect.rs`
- `crates/hypercurve/src/interval_ranges/tests.rs`
- `crates/hypercurve/src/lib.rs`
- `crates/hypercurve/src/offset.rs`
- `crates/hypercurve/src/parallel_kernel_tests.rs`
- `crates/hypercurve/src/point.rs`
- `crates/hypercurve/src/rational_bezier_general.rs`
- `crates/hypercurve/src/rational_bezier_general/circle_incidence_tests.rs`
- `crates/hypercurve/src/rational_bezier_general/intersections.rs`
- `crates/hypercurve/src/rational_bezier_tests.rs`
- `crates/hypercurve/src/region_pipeline_tests.rs`
- `crates/hypercurve/src/segment.rs`
- `crates/hypercurve/src/svg.rs`
- `crates/hypercurve/src/svg/exact/graph/fidelity.rs`
- `crates/hypercurve/tests/hypercurve_bezier_fit_offset.rs`
- `crates/hypercurve/tests/hypercurve_curve_intersection.rs`
- `crates/hypercurve/tests/hypercurve_geo_regressions.rs`
- `crates/hypercurve/tests/hypercurve_rational_bezier.rs`
- `crates/hypercurve/tests/line_constant_coordinates.rs`
- `crates/hypercurve/tests/parallel_fidelity.rs`
- `crates/hypercurve/tests/parameter_charts.rs`
- `tests/downstream_exact_inputs.rs`
- `tests/storage_failures.rs`

The allocation regressions in `tests/storage_failures.rs` check
typed operation and family where available, source reuse, retry,
extrapolation and the single point allocation. The two policies
retain 14 exact-rational multiplications, six exact polynomial
evaluations, seven same-basis additions and zero approximation
events on the projective and line fixture. Tests also
cover denied and cancelled work, algebraic subdivision and signed
derivative transport, four periodic charts, and the board projection
at both endpoints, outside and inside the segment.

Focused validation passed on the following overlapping scopes:

- 156 Hypercurve tests in debug and release. Default and all-feature
  selections each passed 89 Hypercurve and 11 Hyperbrep unit tests.
  The release integration selection passed 195 tests. Five root
  suites passed 95 tests each in debug and release. WASI passed 13.
- Hypercircuit passed the projection regression and 75 board and
  layout tests. All Hypercurve fuzz binaries compiled. Checked all
  targets of Hyperdrc, Hyperbrep IO, Hyperpack and Hypergraphics.
  The 8 enabled curve comparison tests passed. The two intentionally
  ignored divergences failed separately as documented. CORE clamps
  disk gaps at zero and permits singleton segments.
- Formatting and scoped Clippy with warnings denied passed.
  Cargo still reported unused manifest dependencies for
  `doc-image-embed` and, in the restricted feature set, `hashbrown`.
  Full CI was waived for this session. No toolchain change was needed.
- Four guide tests, 31 doctests and the migration example passed.
  Default and all-feature private field inventories checked
  3,314 and 3,448 Hypercurve fields and 1,626 and 1,655 Hyperbrep
  fields. Public and private link and derived-method checks passed
  in both configurations. Inspected 42 rendered method entries. Built
  private documentation for board layout, the fuzz target and the
  curve comparison crate.
- Expanded test inventories matched 4,862 documented registrations
  in 13 binaries. JSON checks distinguish compiler-derived members
  from authored items. The source scan found literal documentation
  for 102,996 of 104,825 declarations. Resolved 1,826 external
  modules through inner documentation and three README inclusions.
  All 1,276 block-local declarations had literal documentation.
  Rechecked 115 integration digests. Fourteen interval inventory
  tests passed. Refreshed local candidate positions while retaining
  3,526 historical and external rows. These inventories cannot
  establish semantic review across all configurations.

The [measurements](feature-tradeoffs.md#control-reversal-and-native-publication-29-december-2026)
include two independent timing series per workload. The small chain
cost about 0.6% more time and saved 208 requested bytes. Six cuts
saved 416 requested bytes. Matched the parent on 26 exact SVG
round trips, 48 cold dispatch rows, 108 chain trace rows, ten path
records and two rational traces. Under each policy, compared all
240 points, 480 triangles, six result records and 720 dispatch rows
from the six cuts. These samples do not prove general closure.

Rebuilt the [CORE reproducer](../../crates/comparisons/CORE_BUG_REPORT.md)
at `e9b4e4af` with GCC 14.2 and temporary MPFR headers. All 44
serial and eight quotient observations matched the archived outputs.
The separate leak, termination, timeout and compiler probes were
checked against the archive. No new upstream defect was inferred.

**Open allocation failures.** The separate `remaining.rs` probes
still abort on the first 104-byte request for `-Real::one()`.
After warming that value, cubic parallel reversal aborts on
288- and 88-byte owners and initial line wrapping through
`Curve2::from` aborts on 120- and 552-byte owners. Skipping
those requests allows the controls to finish. Keep these distinct
from reversal of an already published native curve. Earlier scalar
failures in knot insertion and subdivision also remain open.

Local evidence branch `rustdoc-control-reversal-20261229` at
`fe42862442df6a54543a1d03a6b414f8f9fe29c0` retains `docs/evidence/2026-12-29-control-reversal`
(258 files, 1,057,605 bytes, digest `947f735833e5c84653a4f735a24798e67ceaf1ce613cbf9dc96ab441503dcabc`).

## Signed units and small rational owners (29 December 2026)

On `0070734f9`, refusing the first 104-byte owner for
`-Real::one()` aborted a fresh process. The same request preceded
two other allocations in both cubic parallel reversal and native
line construction. Separately, refusals 5 and 6 (zero based) in
both quadratic NURBS insertion and subdivision aborted. The
backtraces in `editframes.log` reach the first reduced dyadic
one half during division and integer three in the dot product.

For P1–P6, P14–P20 and P35–P37, reviewed the following changes
through the exact scalar, cache and spline consumers.

- Store canonical zero and the two units in three static payloads.
  Keep ordinary signed integers of magnitude 2 through 64 and
  reciprocal powers of two through exponent 63 in write-once
  slots. These pools serve eligible construction paths. Transient
  arithmetic can reuse a published slot and skips a cold one.
  Wide limbs, other pooled fractions and optional caches can
  still allocate. The general table pairs adjacent denominators.
  For an even denominator only odd numerators can be reduced.
- A single aligned pointer carries a static borrow or one standard
  strong or weak count. Set the low bit only for static storage.
  Preserve provenance when clearing it. Dereference dynamic weak
  targets only after successful upgrade. Reconstitute the standard
  owner before checking uniqueness or extracting limbs. Address
  identity remains a shortcut. The exact signed ratio determines
  equality. Tests cover all admitted signed keys, weak expiration,
  cross-thread handoff, mutable exclusion and the table byte limit.
- On Miri, `psm` omits the assembly stack switch even on Linux.
  The measurement code now reports unavailable stack depth there.
  The interpreter test checks one callback and its unchanged result.
  Native Linux probing still runs in the ordinary suite.

Changed Rust sources reviewed in this pass

- `crates/hyperreal/src/rational/arithmetic.rs`
- `crates/hyperreal/src/rational/arithmetic/comparison.rs`
- `crates/hyperreal/src/rational/arithmetic/construction.rs`
- `crates/hyperreal/src/rational/arithmetic/format_parse.rs`
- `crates/hyperreal/src/rational/arithmetic/ops.rs`
- `crates/hyperreal/src/rational/arithmetic/ownership.rs`
- `crates/hyperreal/src/rational/arithmetic/queries_conversion.rs`
- `crates/hyperreal/src/rational/arithmetic/representation.rs`
- `crates/hyperreal/src/rational/arithmetic/retention_tests.rs`
- `crates/hyperreal/src/rational/arithmetic/tests.rs`
- `crates/hyperreal/src/real/arithmetic/add_sub.rs`
- `crates/hyperreal/src/real/arithmetic/representation.rs`
- `crates/perf-atlas/src/stack.rs`
- `tests/scalar_identities.rs`
- `tests/storage_failures.rs`

**Allocation witnesses.** The separate identity test binary denies
the first allocation while constructing and negating units. It
also checks first publication of both signs of the inline integers
and reciprocal powers fitting one native limb. The original
failure and its positive allocator control are retained.
The maintained spline test now selects every request in addition
to the layout-specific denials. Fresh child processes in debug
and release each returned `StorageUnavailable` at all seven
insertion, eight removal and seventeen subdivision requests.
They retained the operation and family, mapped the resource
failure and succeeded on retry. Each first out-of-range denial
completed without a refused request.

**Validation.** On Linux x86-64, Hyperreal passed 1,244 all-feature
and 1,117 default debug unit tests, 1,663 all-feature release unit
and integration tests, and 47 and 40 doctests respectively. Four
existing cases requiring more than two billion bits stayed ignored
in each applicable run. The rational README example, allocation
profile test, perf-atlas suite, formatting and targeted Clippy
with warnings denied passed. The six root targets passed 97 tests
in each profile. Hyperlimit passed 297 tests and the selected
Hypersolve, Hypercurve and Hyperbrep runs passed 177, 89 and 11.
Seven owner and layout tests passed on Rust 1.95. Miri with strict
provenance passed nine cases each with the default alias model
and Tree Borrows, plus the separate stack test. These checks
exercise the unsafe conversions on specific paths.

WASI passed thirteen downstream tests. The root Cargo test graph
could not compile `wait-timeout` 0.2.1 on this target. Compiling
the same identity test directly with the WASI Hyperreal library
and host macro dependencies passed both tests under Node.

**Documentation.** Hyperreal default and all-feature Rustdoc
checked 465 and 538 fields, 717 and 788 private pages, and 112
and 139 public pages. Links and derived method checks passed.
Checked the rendered identity, pool, strong and weak owner entries
and the [rational guide](../../crates/hyperreal/src/rational/README.md).
Built both perf-atlas views with all features. Test JSON field
checks passed for the four affected targets. Macro expansion and
registration matched 1,248 Hyperreal, 33 perf-atlas, two scalar
and 70 storage tests. The repository scan found literal docs for
1,278 block-local declarations and 103,037 of 104,868 parsed
declarations. The remainder resolved to 1,828 inner module docs
and three README inclusions. Verified 115 integration digests.
Refreshed local interval locations and preserved the 3,526-row
suffix. These counts track inventory separately from prose review.

**Cost and limits.** Under each of `STRICT` and `APPROXIMATE_512`
the parent and candidate matched byte for byte across six cuts,
240 points, 480 triangles, results, evidence, scalar statistics
and 720 dispatch rows. The [tradeoff record](feature-tradeoffs.md#signed-units-and-small-rational-owners-29-december-2026)
covers both 120-pair timing runs and the slower scalar paths.
The 15 one-minus-operand cases matched results, traces and
allocation counts in the standalone driver. Discarded timing
runs inside the test harness because unrelated allocations
entered the counters. This change extends completion under
allocation refusal. No general speed or allocation bound follows.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still matches the archived source, 40 serial failures, four
controls and separate quotient checks. No new CORE defect emerged.
Fresh probes still abort at 288 and 88 bytes in cubic parallel
reversal and at 120 and 552 bytes in initial native line wrapping,
even after warming the negative unit. Keep those open separately
from the successful cold spline fixture and from other warm edits.

Local evidence branch `rustdoc-signed-unit-20261229` at
`52c913b80a8d2431d455b08e56ef1ed8abbf872a` retains `docs/evidence/2026-12-29-signed-unit`
(213 files, 1,151,073 bytes, digest `773b619ae4afdc96eb94fff3370280f15f2e18bdc7c6aeb08c2fd7171c1b651f`).

## Analytic parallel owners (29 December 2026)

At `b21339e09`, a cubic with controls (0,0), (1,2), (3,2),
(4,0) and signed distance one aborted on reversal when a child
process refused the first 288-byte request or the next 88-byte
request. Warming the negative unit made no difference. The
parent probe and the new allocator regression use the same
geometry. The cause was allocation of the source proofs and
signed parallel in Hypercurve.

**Contract and review.** For P14–P20, P30 and P35–P37, reviewed
the affected definitions, error paths and callers in the files
below. The [migration](../MIGRATIONS.md#fallible-analytic-parallel-construction-2026-12-29)
covers the changed `BezierParallel2::from_source` result. Callers
consume that result directly.

- Keep the polynomial or homogeneous rational source, signed
  left-normal distance and one-word clone-shared handle. A new
  distance shares source evidence and gets its own PH result.
  Reversal negates distance. Reflection also changes its sign.
  Both split children must be retained before returning either.
  Regularity and finite point checks still belong to consumers.
- Use the existing fallible storage layer for both records.
  When a selected rational fiber needs an analytic carrier, lift
  it at zero distance through the same helper for offsets, fillets,
  chamfers and projection. Reading the signed distance alone
  requires no lift. Distinguish missing endpoint correspondence
  from refused storage. SVG and B-rep replay retain the failure.
- Previously a circle's equation cache held a weak key for the
  target allocation. The fallible shared owner has no weak count.
  The target and cache now share a lazily allocated identity
  token. Its lifetime prevents reuse while the key is cached.
  Retaining it does not retain the parallel. A refused token
  leaves the prior entry intact. Work, frame policy, effective
  terminal permission and regularity checks remain independent.

- `crates/hyperbrep/src/persistence/parallel.rs`
- `crates/hyperbrep/src/persistence/planar_points.rs`
- `crates/hyperbrep/src/persistence/tests.rs`
- `crates/hyperbrep/tests/support/parallel_pcurve_archive.rs`
- `crates/hypercurve/src/bezier_offset.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests/normal_location.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests/pair_radial_replay.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/centers.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/fragment.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/rational_kernel.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/replay.rs`
- `crates/hypercurve/src/bezier_offset/parallel.rs`
- `crates/hypercurve/src/bezier_offset/parallel/circular_incidence_tests.rs`
- `crates/hypercurve/src/bezier_offset/parallel/rational_kernel.rs`
- `crates/hypercurve/src/bezier_offset/parallel_construction.rs`
- `crates/hypercurve/src/bezier_offset/regression_tests.rs`
- `crates/hypercurve/src/bezier_region.rs`
- `crates/hypercurve/src/bezier_region/offset_spans.rs`
- `crates/hypercurve/src/bezier_region/tests.rs`
- `crates/hypercurve/src/bezier_split.rs`
- `crates/hypercurve/src/curve.rs`
- `crates/hypercurve/src/curve_corner_chain.rs`
- `crates/hypercurve/src/curve_corner_cuts.rs`
- `crates/hypercurve/src/curve_evaluation.rs`
- `crates/hypercurve/src/curve_fillet.rs`
- `crates/hypercurve/src/curve_fillet_centers.rs`
- `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
- `crates/hypercurve/src/curve_region_boolean/certified_successor_tests/chord_shortcuts.rs`
- `crates/hypercurve/src/curve_subdivision/tests.rs`
- `crates/hypercurve/src/curve_support.rs`
- `crates/hypercurve/src/finite_projection.rs`
- `crates/hypercurve/src/rational_bezier_general/circle_incidence_tests.rs`
- `crates/hypercurve/src/svg/exact/graph.rs`
- `crates/hypercurve/src/svg/exact/graph/circle_certificate_tests.rs`
- `crates/hypercurve/src/svg/exact/graph/selected_rational.rs`
- `crates/hypercurve/tests/hypercurve_bezier_fit_offset.rs`
- `tests/storage_failures.rs`

**Regressions.** Actual refusal of each owner during construction
and reversal returns `StorageUnavailable`. Fresh release probes
confirmed both layouts and successful retry before and after
warming the negative unit. At the midpoint the source ordinate is
3/2 and the normal is (0,1), so the displaced point is (2,5/2).
Checked both endpoints, double reversal, both halves, restriction,
reflection to (−2,5/2) and return to zero distance. Targeted
faults cover each split child, a new distance, cache replacement
and exact SVG import. Reimport after refusal kept the reversed
signed support and allowed another reversal. Tests distinguish a
clone from an independently allocated equal target and verify
key release. The composition test pins seven arithmetic paths
under both policies and requires certified completion.

**Validation.** On x86-64 Linux the selected all-feature runs
passed 89 Hypercurve and 19 Hyperbrep tests, including selected
circle fillets, repeated offsets, contact replay and archive
recovery. The default runs passed 12 and two respectively.
Release integration passed 119 Hypercurve and eight Hyperbrep
tests. Six root targets passed 99 tests in each profile. The
WASI run passed 21 tests including all three new kernel tests.
Formatting and targeted Clippy with warnings denied passed.

Public and private docs built for both default and all-feature
libraries. Field, derived-method and link checks passed.
Hypercurve checked 3,315 and 3,449 fields and Hyperbrep 1,626
and 1,655. Inspected rendered parallel definitions and failures,
including private source reuse. The guide's four tests, 22
Hypercurve doctests, nine Hyperbrep doctests and the new migration
example passed. Across six test targets the JSON checks passed
and all 4,703 registrations matched expanded documentation.
The repository inventory found 1,278 documented local items and
103,044 literal docs among 104,875 parsed declarations. The rest
resolve to 1,828 inner module docs and three README inclusions.
Verified all 115 integration digests and refreshed the changed
interval locations. Inventory and line review remain separate.

**Cost and open work.** The [tradeoff record](feature-tradeoffs.md#analytic-parallel-owners-29-december-2026)
includes four paired timing series, slower composition paths,
shared-distance storage and development text sizes. Compared
with the parent, the cubic chain matched the ten source and
distance records, both certified receipts, both rational
summaries and 76 dispatch rows. Each six-cut policy snapshot
matched byte for byte across 240 points, 480 triangles, six
results and 720 dispatch rows. The allocation probes cover
the stated paths only. Other scalar and proof allocations
can still abort. `nativeframes.log` confirms initial line
wrapping through `Curve2::new` still aborts when refusing
the 120-byte lineage root or 552-byte curve owner. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived source, 40 serial failures, four controls
and separate quotient checks. No new upstream defect emerged.

Local evidence branch `rustdoc-parallel-owners-20261229` at
`87848ceeaec6cdba3c9a0a9f8fb11648198a9329` retains `docs/evidence/2026-12-29-parallel-owners`
(143 files, 750,156 bytes, digest `a4fb512e6d1b86d00dda10bfb591a328188eccad7144f1c234704a968d38fca5`).

## Native curve owners and similarity maps (29 December 2026)

On `7827a3a67` a child process wrapping the line from (0,0) to
(4,0) aborted on refusal of either the 120-byte chart root or
the 552-byte curve. Both cold and warm runs completed when the
allocator allowed both requests. A separate child with the
new native constructor reproduced an abort on the 360-byte map
for translation by (3,4) of the segment (0,1)–(4,1).

**Contract and review.** Hypercurve owns native parameter identity,
exact incidence and whole-result publication under P14–P20, P30
and P35–P37. Reviewed the conversions, affected operations and
caller changes listed below. See the [migration](../MIGRATIONS.md#native-curves-retain-their-chart-fallibly-2026-12-29)
for value, iterator and spline construction.

- `TryFrom<CurveGeometry2>` reserves the original parameter root
  before the immutable curve. Each native span delegates to it.
  Directed segments retain their line or arc. Existing decomposed
  spans still publish through their own lineage. The old native
  constructor and import helper are gone. The four spline paths
  retain their validation certainty and family on promotion.
- Each native similarity records one shared map, composing with
  the previous map when present. A refused map blocks transformation
  before publication. Reversal and exact subdivision keep sharing the
  original parameter evidence. Existing retained equality and image
  correspondence checks still compare the represented maps.
- Propagate failure through evaluation, intersection, corner
  preparation and reconstruction, certified parallel construction,
  path and region admission, finite projection and SVG replay.
  The SVG writer accepts native data directly. A borrowed candidate
  or a temporary source no longer needs its own parameter chart to
  be serialized. Affine fragment diagnostics use the existing family
  lookup. SVG path parsing reports a blocked quadratic after the
  first line if storage for the second span is refused.
- Hyperbrep, STEP, circuit materialization, board boundaries, DRC,
  Hilbert paths and font outlines consume the result in their
  existing error domains. The editor keeps the diagnostic text.
  Fixture builders explicitly require storage where the test,
  fuzz or benchmark assumes a completed construction. Clippy also
  reproduced two stale mutable-key expectations on the parent.
  Removed those expectations and retained the cache invariant on
  the exact artifact number. No ordering rule changed.

**Reviewed scope.** Entries identify files with changed Rust items
or call sites. The list records this conversion review separately
from the repository inventory and prior source audits.

- `crates/hyperbrep-io/src/step/advanced/faces.rs`
- `crates/hyperbrep-io/src/step/advanced/pcurves.rs`
- `crates/hyperbrep-io/src/step/faceted.rs`
- `crates/hyperbrep-io/src/step/write/advanced/geometry_tests.rs`
- `crates/hyperbrep-io/tests/support/prism_export.rs`
- `crates/hyperbrep-io/tests/support/region_extrusion.rs`
- `crates/hyperbrep-io/tests/support/spline_exchange.rs`
- `crates/hyperbrep/benches/kernel.rs`
- `crates/hyperbrep/benches/selected_archive.rs`
- `crates/hyperbrep/benches/spline_replay_cost.rs`
- `crates/hyperbrep/examples/path_extrusion.rs`
- `crates/hyperbrep/examples/perf_atlas.rs`
- `crates/hyperbrep/examples/planar_face.rs`
- `crates/hyperbrep/fuzz/fuzz_targets/analytic_solid_roundtrip.rs`
- `crates/hyperbrep/fuzz/fuzz_targets/model_builder.rs`
- `crates/hyperbrep/fuzz/fuzz_targets/topology_edit_roundtrip.rs`
- `crates/hyperbrep/src/boolean_kernel.rs`
- `crates/hyperbrep/src/boolean_kernel/periodic.rs`
- `crates/hyperbrep/src/boolean_kernel/revolution.rs`
- `crates/hyperbrep/src/boolean_kernel/seam_tests.rs`
- `crates/hyperbrep/src/boolean_kernel/witnesses.rs`
- `crates/hyperbrep/src/construction.rs`
- `crates/hyperbrep/src/construction/loft.rs`
- `crates/hyperbrep/src/construction/revolution.rs`
- `crates/hyperbrep/src/construction/tests/publication.rs`
- `crates/hyperbrep/src/construction/tests/revolution_trim.rs`
- `crates/hyperbrep/src/error/refusals.rs`
- `crates/hyperbrep/src/geometry.rs`
- `crates/hyperbrep/src/geometry/bilinear.rs`
- `crates/hyperbrep/src/geometry/curve_curve.rs`
- `crates/hyperbrep/src/geometry/curve_extrusion.rs`
- `crates/hyperbrep/src/geometry/curve_implicit.rs`
- `crates/hyperbrep/src/geometry/curve_plane.rs`
- `crates/hyperbrep/src/geometry/curve_revolution.rs`
- `crates/hyperbrep/src/geometry/implicit_tensor.rs`
- `crates/hyperbrep/src/geometry/location.rs`
- `crates/hyperbrep/src/geometry/pcurve.rs`
- `crates/hyperbrep/src/geometry/periodic_charts.rs`
- `crates/hyperbrep/src/geometry/plane_tensor.rs`
- `crates/hyperbrep/src/geometry/point.rs`
- `crates/hyperbrep/src/geometry/point_queries.rs`
- `crates/hyperbrep/src/geometry/selected_pcurves.rs`
- `crates/hyperbrep/src/geometry/spline.rs`
- `crates/hyperbrep/src/geometry/tensor_image_location.rs`
- `crates/hyperbrep/src/geometry/tests/contact_storage.rs`
- `crates/hyperbrep/src/geometry/tests/control_storage.rs`
- `crates/hyperbrep/src/geometry/tests/curve_storage.rs`
- `crates/hyperbrep/src/geometry/vector/storage.rs`
- `crates/hyperbrep/src/persistence.rs`
- `crates/hyperbrep/src/persistence/selection.rs`
- `crates/hyperbrep/src/persistence/tests.rs`
- `crates/hyperbrep/src/topology/edit/boundary/tests.rs`
- `crates/hyperbrep/src/topology/edit/edge.rs`
- `crates/hyperbrep/src/topology/edit/face.rs`
- `crates/hyperbrep/src/topology/edit/surface_loop.rs`
- `crates/hyperbrep/src/topology/helpers.rs`
- `crates/hyperbrep/src/topology/measure.rs`
- `crates/hyperbrep/src/topology/mod.rs`
- `crates/hyperbrep/src/topology/profile.rs`
- `crates/hyperbrep/src/topology/query.rs`
- `crates/hyperbrep/src/topology/tests.rs`
- `crates/hyperbrep/src/topology/tests/planar.rs`
- `crates/hyperbrep/src/topology/transfer/proofs.rs`
- `crates/hyperbrep/src/topology/transform/tests.rs`
- `crates/hyperbrep/src/topology/validation/image/tests.rs`
- `crates/hyperbrep/src/topology/validation/prism.rs`
- `crates/hyperbrep/src/topology/validation/prism_topology.rs`
- `crates/hyperbrep/src/topology/validation/retained_revolution.rs`
- `crates/hyperbrep/src/topology/validation/revolution.rs`
- `crates/hyperbrep/src/topology/validation/revolution/tests.rs`
- `crates/hyperbrep/src/topology/validation/sphere.rs`
- `crates/hyperbrep/src/topology/validation/tensor.rs`
- `crates/hyperbrep/src/topology/validation/tensor_graph.rs`
- `crates/hyperbrep/src/topology/validation/wire_tests.rs`
- `crates/hyperbrep/src/topology/wire_geometry.rs`
- `crates/hyperbrep/tests/archive_limits.rs`
- `crates/hyperbrep/tests/archive_structure.rs`
- `crates/hyperbrep/tests/chord_displacement_archive.rs`
- `crates/hyperbrep/tests/curve_curve_contacts.rs`
- `crates/hyperbrep/tests/face_charts.rs`
- `crates/hyperbrep/tests/face_charts/folds.rs`
- `crates/hyperbrep/tests/native_revolution.rs`
- `crates/hyperbrep/tests/ownership.rs`
- `crates/hyperbrep/tests/periodic_torus.rs`
- `crates/hyperbrep/tests/profile_construction.rs`
- `crates/hyperbrep/tests/region_extrusion.rs`
- `crates/hyperbrep/tests/retained_parameters.rs`
- `crates/hyperbrep/tests/retained_region_extrusion.rs`
- `crates/hyperbrep/tests/selected_query_archive.rs`
- `crates/hyperbrep/tests/selected_topology.rs`
- `crates/hyperbrep/tests/spatial_parameter_components.rs`
- `crates/hyperbrep/tests/spline_replay.rs`
- `crates/hyperbrep/tests/support/affine_curve_images.rs`
- `crates/hyperbrep/tests/support/angular_images.rs`
- `crates/hyperbrep/tests/support/closed_cone.rs`
- `crates/hyperbrep/tests/support/closed_cylinder.rs`
- `crates/hyperbrep/tests/support/coaxial_procedural.rs`
- `crates/hyperbrep/tests/support/cone_continuation.rs`
- `crates/hyperbrep/tests/support/edge_image_queries.rs`
- `crates/hyperbrep/tests/support/edge_images.rs`
- `crates/hyperbrep/tests/support/measurement_admission.rs`
- `crates/hyperbrep/tests/support/parallel_pcurve_archive.rs`
- `crates/hyperbrep/tests/support/parallel_profile_extrusion.rs`
- `crates/hyperbrep/tests/support/pcurve_parameters.rs`
- `crates/hyperbrep/tests/support/periodic_cylinder.rs`
- `crates/hyperbrep/tests/support/plane_contacts.rs`
- `crates/hyperbrep/tests/support/procedural_revolution.rs`
- `crates/hyperbrep/tests/support/sectors.rs`
- `crates/hyperbrep/tests/support/selected_planar_images.rs`
- `crates/hyperbrep/tests/support/selected_procedural_profiles.rs`
- `crates/hyperbrep/tests/support/selected_profile_source.rs`
- `crates/hyperbrep/tests/support/selected_revolution.rs`
- `crates/hyperbrep/tests/support/selected_surface_patches.rs`
- `crates/hyperbrep/tests/support/similarity.rs`
- `crates/hyperbrep/tests/support/stationary_straight_sweeps.rs`
- `crates/hyperbrep/tests/tensor_face_splits.rs`
- `crates/hyperbrep/tests/tensor_graph_solids.rs`
- `crates/hyperbrep/tests/tensor_image_contacts.rs`
- `crates/hyperbrep/tests/tensor_image_selected_locations.rs`
- `crates/hyperbrep/tests/tensor_image_validation.rs`
- `crates/hyperbrep/tests/work_budget.rs`
- `crates/hypercircuit/src/layout/board_boundary.rs`
- `crates/hypercircuit/src/materialize.rs`
- `crates/hypercurve/benches/arc.rs`
- `crates/hypercurve/benches/bezier_algebraic_parameter.rs`
- `crates/hypercurve/benches/bezier_rational_overlap.rs`
- `crates/hypercurve/benches/bezier_region.rs`
- `crates/hypercurve/benches/bezier_split_materialization.rs`
- `crates/hypercurve/benches/bezier_tangent_order.rs`
- `crates/hypercurve/benches/bspline.rs`
- `crates/hypercurve/benches/common/pathological.rs`
- `crates/hypercurve/benches/curve_path.rs`
- `crates/hypercurve/benches/curve_region_boolean_batch.rs`
- `crates/hypercurve/benches/dispatch_trace.rs`
- `crates/hypercurve/benches/editing.rs`
- `crates/hypercurve/benches/finite_projection.rs`
- `crates/hypercurve/benches/offset.rs`
- `crates/hypercurve/benches/rational_bezier.rs`
- `crates/hypercurve/benches/straight_skeleton.rs`
- `crates/hypercurve/benchmarks/comparative.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/corner_scenes.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry/retained.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry/retained/tests.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/torture_scene.rs`
- `crates/hypercurve/examples/perf_atlas.rs`
- `crates/hypercurve/fuzz/fuzz_targets/bezier_algebraic_image.rs`
- `crates/hypercurve/fuzz/fuzz_targets/bezier_arrangement.rs`
- `crates/hypercurve/fuzz/fuzz_targets/bezier_region.rs`
- `crates/hypercurve/fuzz/fuzz_targets/bezier_split_materialization.rs`
- `crates/hypercurve/fuzz/fuzz_targets/bezier_tangent_order.rs`
- `crates/hypercurve/fuzz/fuzz_targets/bspline.rs`
- `crates/hypercurve/fuzz/fuzz_targets/curve_self_intersection.rs`
- `crates/hypercurve/fuzz/fuzz_targets/curve_string_editing.rs`
- `crates/hypercurve/fuzz/fuzz_targets/straight_skeleton.rs`
- `crates/hypercurve/src/algebraic_image_tests.rs`
- `crates/hypercurve/src/bezier.rs`
- `crates/hypercurve/src/bezier_flatten.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/replay.rs`
- `crates/hypercurve/src/bezier_offset/parallel_construction.rs`
- `crates/hypercurve/src/bezier_offset/parallel_construction/tests.rs`
- `crates/hypercurve/src/bezier_region.rs`
- `crates/hypercurve/src/bezier_region/offset_spans.rs`
- `crates/hypercurve/src/bezier_region/tests.rs`
- `crates/hypercurve/src/bezier_region/tests/tangent_joins.rs`
- `crates/hypercurve/src/bezier_retained_measure.rs`
- `crates/hypercurve/src/bezier_split.rs`
- `crates/hypercurve/src/bspline/decomposition_tests.rs`
- `crates/hypercurve/src/curve.rs`
- `crates/hypercurve/src/curve_box_containment.rs`
- `crates/hypercurve/src/curve_corner_chain.rs`
- `crates/hypercurve/src/curve_corner_cuts.rs`
- `crates/hypercurve/src/curve_corner_cuts/storage_tests.rs`
- `crates/hypercurve/src/curve_corner_domain.rs`
- `crates/hypercurve/src/curve_corner_reconstruction.rs`
- `crates/hypercurve/src/curve_corner_reconstruction/tests.rs`
- `crates/hypercurve/src/curve_evaluation.rs`
- `crates/hypercurve/src/curve_fillet.rs`
- `crates/hypercurve/src/curve_intersection.rs`
- `crates/hypercurve/src/curve_path_intersection.rs`
- `crates/hypercurve/src/curve_region_boolean.rs`
- `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
- `crates/hypercurve/src/curve_region_boolean/oblique_probe_tests.rs`
- `crates/hypercurve/src/curve_region_boolean/pair_kernels.rs`
- `crates/hypercurve/src/curve_region_boolean/sector_tests.rs`
- `crates/hypercurve/src/curve_region_trim.rs`
- `crates/hypercurve/src/curve_region_trim/replay_tests.rs`
- `crates/hypercurve/src/curve_scalar_chart.rs`
- `crates/hypercurve/src/curve_subdivision/tests.rs`
- `crates/hypercurve/src/curve_support.rs`
- `crates/hypercurve/src/curve_support_intersection.rs`
- `crates/hypercurve/src/curve_support_intersection/endpoint_admission_tests.rs`
- `crates/hypercurve/src/finite_projection.rs`
- `crates/hypercurve/src/lib.rs`
- `crates/hypercurve/src/native_storage_tests.rs`
- `crates/hypercurve/src/nurbs/api_tests.rs`
- `crates/hypercurve/src/policy/tests.rs`
- `crates/hypercurve/src/polynomial_curve_section.rs`
- `crates/hypercurve/src/polynomial_point/storage_tests.rs`
- `crates/hypercurve/src/polynomial_spline/api_tests.rs`
- `crates/hypercurve/src/rational_bezier_general.rs`
- `crates/hypercurve/src/rational_bezier_general/circle_incidence_tests.rs`
- `crates/hypercurve/src/rational_bezier_tests.rs`
- `crates/hypercurve/src/region_pipeline_tests.rs`
- `crates/hypercurve/src/straight_skeleton/tests.rs`
- `crates/hypercurve/src/svg.rs`
- `crates/hypercurve/src/svg/exact.rs`
- `crates/hypercurve/src/svg/exact/graph.rs`
- `crates/hypercurve/src/svg/exact/graph/circle_certificate_tests.rs`
- `crates/hypercurve/src/svg/exact/graph/fidelity.rs`
- `crates/hypercurve/src/svg/exact/graph/fidelity/tests.rs`
- `crates/hypercurve/src/svg/exact/graph/points.rs`
- `crates/hypercurve/src/svg/exact/graph/retained_bezier_tests.rs`
- `crates/hypercurve/src/test_support.rs`
- `crates/hypercurve/tests/bbox_initial_pair.rs`
- `crates/hypercurve/tests/cancellation_release.rs`
- `crates/hypercurve/tests/curve_box_containment.rs`
- `crates/hypercurve/tests/curve_carrier_traits.rs`
- `crates/hypercurve/tests/curve_injectivity.rs`
- `crates/hypercurve/tests/disappearance_chains.rs`
- `crates/hypercurve/tests/hypercurve_analytic_parallel_region.rs`
- `crates/hypercurve/tests/hypercurve_arc_bezier.rs`
- `crates/hypercurve/tests/hypercurve_bezier_evaluation.rs`
- `crates/hypercurve/tests/hypercurve_bezier_fit_offset.rs`
- `crates/hypercurve/tests/hypercurve_composed_workloads.rs`
- `crates/hypercurve/tests/hypercurve_curve.rs`
- `crates/hypercurve/tests/hypercurve_curve_intersection.rs`
- `crates/hypercurve/tests/hypercurve_curve_point.rs`
- `crates/hypercurve/tests/hypercurve_curve_range.rs`
- `crates/hypercurve/tests/hypercurve_curve_region_boolean.rs`
- `crates/hypercurve/tests/hypercurve_curve_region_boolean_fuzz.rs`
- `crates/hypercurve/tests/hypercurve_curve_region_promotion.rs`
- `crates/hypercurve/tests/hypercurve_curve_region_stroke.rs`
- `crates/hypercurve/tests/hypercurve_curve_string.rs`
- `crates/hypercurve/tests/hypercurve_derivative_completeness.rs`
- `crates/hypercurve/tests/hypercurve_exact_closure.rs`
- `crates/hypercurve/tests/hypercurve_open_path_compositions.rs`
- `crates/hypercurve/tests/hypercurve_path_closure.rs`
- `crates/hypercurve/tests/hypercurve_pcb_boolean_regressions.rs`
- `crates/hypercurve/tests/hypercurve_rational_bezier.rs`
- `crates/hypercurve/tests/hypercurve_stationary_fillets.rs`
- `crates/hypercurve/tests/hypercurve_svg.rs`
- `crates/hypercurve/tests/line_constant_coordinates.rs`
- `crates/hypercurve/tests/modeling_sampling.rs`
- `crates/hypercurve/tests/native_curve_images.rs`
- `crates/hypercurve/tests/native_linear_stroke.rs`
- `crates/hypercurve/tests/native_linear_stroke_contracts.rs`
- `crates/hypercurve/tests/parabola_offset_identities.rs`
- `crates/hypercurve/tests/parallel_fidelity.rs`
- `crates/hypercurve/tests/parameter_charts.rs`
- `crates/hypercurve/tests/parameter_component_construction.rs`
- `crates/hypercurve/tests/parameter_component_transport.rs`
- `crates/hypercurve/tests/path_orientation.rs`
- `crates/hypercurve/tests/polynomial_algebraic_similarities.rs`
- `crates/hypercurve/tests/polynomial_boundary_components.rs`
- `crates/hypercurve/tests/polynomial_closure_composition.rs`
- `crates/hypercurve/tests/polynomial_generated_lines.rs`
- `crates/hypercurve/tests/polynomial_multiplicities.rs`
- `crates/hypercurve/tests/polynomial_pair_charts.rs`
- `crates/hypercurve/tests/polynomial_point_locations.rs`
- `crates/hypercurve/tests/polynomial_probe_contacts.rs`
- `crates/hypercurve/tests/polynomial_projection.rs`
- `crates/hypercurve/tests/polynomial_query_fibers.rs`
- `crates/hypercurve/tests/polynomial_rational_sections.rs`
- `crates/hypercurve/tests/polynomial_region_admission.rs`
- `crates/hypercurve/tests/polynomial_selected_abscissas.rs`
- `crates/hypercurve/tests/polynomial_vertical_components.rs`
- `crates/hypercurve/tests/qualified_closure.rs`
- `crates/hypercurve/tests/qualified_region_queries.rs`
- `crates/hypercurve/tests/rational_box_containment.rs`
- `crates/hypercurve/tests/rational_circle_line.rs`
- `crates/hypercurve/tests/rational_image_locations.rs`
- `crates/hypercurve/tests/rational_point_images.rs`
- `crates/hypercurve/tests/rational_query_guards.rs`
- `crates/hypercurve/tests/ray_filter_extreme_coordinates.rs`
- `crates/hypercurve/tests/repeated_offset_identities.rs`
- `crates/hypercurve/tests/selected_coefficient_roots.rs`
- `crates/hypercurve/tests/selected_point_definitions.rs`
- `crates/hypercurve/tests/selected_polynomial_points.rs`
- `crates/hypercurve/tests/selected_query_derivatives.rs`
- `crates/hypercurve/tests/selected_rational_locations.rs`
- `crates/hypercurve/tests/similarity_policy_closure.rs`
- `crates/hypercurve/tests/span_parameter_transport.rs`
- `crates/hypercurve/tests/spline_cancellation.rs`
- `crates/hypercurve/tests/straight_skeleton_circular_pairs.rs`
- `crates/hypercurve/tests/straight_skeleton_radicals.rs`
- `crates/hypercurve/tests/support/implicit_map_components.rs`
- `crates/hypercurve/tests/support/joint_form_arithmetic.rs`
- `crates/hypercurve/tests/support/point_affine_forms.rs`
- `crates/hypercurve/tests/support/polynomial_line_fixtures.rs`
- `crates/hypercurve/tests/support/polynomial_sections.rs`
- `crates/hypercurve/tests/support/rational_point_forms.rs`
- `crates/hypercurve/tests/support/retained_bezier_images.rs`
- `crates/hypercurve/tests/support/semicircle.rs`
- `crates/hypercurve/tests/svg_chord_replay.rs`
- `crates/hypercurve/tests/svg_circle_replay.rs`
- `crates/hypercurve/tests/svg_decimal_ingress.rs`
- `crates/hypercurve/tests/svg_parallel_replay.rs`
- `crates/hypercurve/tests/svg_region_replay.rs`
- `crates/hypercurve/tests/svg_selected_replay.rs`
- `crates/hypercurve/tests/tangent_relations.rs`
- `crates/hypercurve/tests/work_budget.rs`
- `crates/hyperdrc/src/checks/artifacts.rs`
- `crates/hyperdrc/src/checks/artifacts/placement.rs`
- `crates/hyperdrc/src/checks/distance/native_regressions.rs`
- `crates/hyperdrc/src/checks/layer/contour_regressions.rs`
- `crates/hyperdrc/src/geometry/affine_regressions.rs`
- `crates/hyperdrc/src/geometry/primitives.rs`
- `crates/hyperdrc/src/geometry/types/tests.rs`
- `crates/hyperdrc/src/region/area_regressions.rs`
- `crates/hyperdrc/src/region/handoff_regressions.rs`
- `crates/hyperdrc/src/region/projection_regressions.rs`
- `crates/hyperdrc/tests/native_aggregation.rs`
- `crates/hypergraphics/examples/perf_atlas.rs`
- `crates/hypergraphics/src/scene.rs`
- `src/curve/native.rs`
- `src/curve/truetype.rs`
- `tests/downstream_profiles.rs`
- `tests/qualified_region_queries.rs`
- `tests/receipt_composition.rs`
- `tests/storage_failures.rs`
- `tests/svg_region_replay.rs`
- `tests/svg_selected_replay.rs`

**Acceptance evidence.** Selections overlap. Counts refer to
the named configurations and targets.

- The native storage suite rejects the chart root and shared curve,
  including periodic and nonperiodic polynomial splines and NURBS
  under both policies. Retrying a directed line keeps the exact
  midpoint and traversal on reversal and split. The native map
  regression rejects both first and composed translations, retries
  and consumes each image. The allocator probe now returns a
  transformation blocker for the line on the 352-byte request.
- The root selections passed 100 tests in debug and release.
  The real allocator refused the first and second requests on
  successive line builds, then allowed a retry with no third
  request. The 229 focused tests cover 121 Hypercurve and 11
  Hyperbrep unit cases, 79 curve, spline and SVG integration cases
  and 18 profile, region and spline replay cases. Another 62 checks
  covered STEP, circuit layout, DRC and graphics. The editor passed
  22 retained-source tests. WASI passed 26 tests. Both affected fuzz
  workspaces compiled. No fuzz campaign was run.
- The README, doctests and migration examples passed 38 checks.
  Default and all-feature public and private Rustdoc for Hypercurve
  and Hyperbrep passed field, derived method and link checks.
  The test views cover seven libraries and 109 changed integration
  roots. The expanded Hypercurve test crate exposes 15 explicit
  `TryFrom` implementations for `Curve2` and no infallible `From`
  implementation. The repository inventory covered 3,564 Rust
  files, 1,278 block-local declarations and 104,888 parsed
  declarations. Of these, 103,057 had literal documentation.
  The remainder resolved to 1,828 inner module comments and three
  README inclusions. Rechecked 115 integration digests. Refreshed
  152 local interval inventory rows with the same candidate count.
  These inventories do not establish a complete semantic audit.
- Workspace all-target checks, formatting and affected Clippy with
  warnings denied passed. Cargo reported unused dependencies for
  `doc-image-embed` and `csgrs-wasm-docs` during ordinary compilation.
  Both appear under `cfg(doc)`. The session waiver covers full CI.
- [Timing and memory](feature-tradeoffs.md#native-curve-owners-and-similarity-maps-29-december-2026)
  include a slower short line chain and a smaller live map. Direct
  endpoints, certainty, rational statistics and 52 dispatch rows
  matched. The six-cut snapshot matched byte for byte for each
  policy, including 240 points, 480 triangles and 720 dispatch rows.
  The release comparison preceded the last two comment-only doctest
  corrections. Scalar arithmetic, fidelity receipts and replay steps
  still contain infallible allocations.
- The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  matches the archived reproducer, 40 serial failures, four controls
  and separate quotient checks. These new failures belong to the
  local chart implementation. No upstream finding was added.

Local evidence branch `rustdoc-native-owners-20261229` at
`42e55843f4a5858be441a7fa17cd9465e49dba10` retains `docs/evidence/2026-12-29-native-owners`
(195 files, 1,810,444 bytes, digest `84aac88e219426ce80946c2b2614aa8ffa2ee34f93b06d39a90900d13aa0fb4c`).

## Parallel fidelity and mapped line owners (29 December 2026)

**Reproduction.** On `363fec4dd` generated the left parallel at
distance 1 of the directed line (0,0)–(4,0), then exercised reversal,
midpoint subdivision, translation and the ordered image query. One
refused allocation per fresh Linux process stopped 13 of 38 trials
with an abort. The sweep includes one success beyond the last
allocation of each of the five operations. The revised sweep had
12 fewer aborts. Each repaired site returned a storage blocker
with the operation and the source family when available.

**Review.** Hypercurve owns the path definition, selection,
per-span evidence, edit history and native replay. For P14–P20,
P30 and P35–P37, followed the checked owners from exact and fitted
parallel construction into both children of a native split, reversal,
image transport, fragment publication and graph decoding. A refusal
before source selection belongs to the path. Later failures name the
affected family. Tested refusal on the last fitted span after a line,
then checked the complete partition, leaf count and source parameters
on retry. A failed replay leaves the encoded data available to retry.
The [caller migration](../MIGRATIONS.md#reading-parallel-image-maps-can-fail-2026-12-29)
keeps map order, coalescing and the distinction between no maps and
a refused list. No compatibility entry point or wire change.

The first concrete shared source caused nightly to overflow its
default trait recursion limit on `NativeBezierFragment2`. Applied
the existing exhaustive field check to the construction handle and
index in `ParallelFidelitySource2`. Checked its expansion and the
consumer with warnings denied, including both public fidelity views.
The four point failures traced to translated and transformed line
endpoints. Checked those owners and carried fallible point mapping
through trimmed supports, curve strings, quadratic controls and
rational affine rows. No change to sign order, singular-map rules,
scalar precision or the stored bound.

Reviewed the changed declarations, surrounding contracts, callers
and regressions in these files. The list identifies the scope of
the changes, without claiming a fresh full-file read of every entry.

- `crates/hypercurve/src/bezier.rs`
- `crates/hypercurve/src/bezier_offset/parallel_construction.rs`
- `crates/hypercurve/src/bezier_offset/parallel_construction/tests.rs`
- `crates/hypercurve/src/curve.rs`
- `crates/hypercurve/src/curve_fidelity.rs`
- `crates/hypercurve/src/curve_subdivision.rs`
- `crates/hypercurve/src/native_storage_tests.rs`
- `crates/hypercurve/src/offset.rs`
- `crates/hypercurve/src/rational_bezier_general.rs`
- `crates/hypercurve/src/segment.rs`
- `crates/hypercurve/src/svg.rs`
- `crates/hypercurve/src/svg/exact/graph.rs`
- `crates/hypercurve/src/svg/exact/graph/fidelity.rs`
- `crates/hypercurve/src/svg/exact/graph/fidelity/tests.rs`
- `crates/hypercurve/src/svg/exact/native_fidelity.rs`
- `crates/hypercurve/src/transform.rs`
- `crates/hypercurve/tests/curve_carrier_traits.rs`
- `crates/hypercurve/tests/parallel_fidelity.rs`
- `tests/storage_failures.rs`

**Verification.** The checks below overlap. They include strict
and approximate predicates, exact recovery of the selected source,
replay in a fresh process and cancellation followed by retry.

- The final focused all-feature run passed 76 Hypercurve unit tests,
  six consumer tests, twelve parallel fidelity tests and six trait
  doctests. Default selections passed 58 unit and twelve integration
  tests. The broader runs included 203 Hypercurve and eleven Hyperbrep
  unit tests plus 113 Hypercurve integration tests.
  All 50 selected Hyperbrep archive, extrusion and image tests passed.
  The root selection passed 102 tests, including real allocator
  refusal and dispatch assertions. WASI passed 19 tests.
- Formatting, diff checks, selected Clippy with warnings denied and
  the workspace all-feature all-target check passed. Cargo repeated
  the two unused documentation dependency warnings on the workspace
  check. Full CI was waived.
- Across 3,564 tracked Rust files, 103,054 of 104,885 parsed items
  had literal docs. Resolved the rest to 1,828 inner module docs and
  three included READMEs. All 1,278 block-local declarations had
  literal docs. Rechecked 115 integration digests. The interval
  inventory adds the private root-chart range helper and preserves
  existing review records.
- Default and all-feature Hypercurve Rustdoc passed public and private
  builds, field, derived-method and local-link checks. Test JSON and
  expanded source covered the Hypercurve and root libraries, carrier
  traits, parallel fidelity and storage tests. Compared all-feature
  Hypercurve registration and the selected 75-test root storage
  binary with their respective expansions. The all-feature storage
  expansion includes one additional test. These inventories are
  separate from semantic review.
- [Timing and memory](feature-tradeoffs.md#parallel-fidelity-and-mapped-line-owners-29-december-2026)
  include the paired slowdown on a short edited chain, smaller live
  allocations and four six-cut comparisons. Both policy snapshots
  matched their parent byte for byte.
- The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  still matches the archived reproducer, 40 serial failures, four
  controls and separate quotient checks. No new upstream failure
  was identified. The remaining abort is local. Refusing request
  four (zero-based) of a fresh split still terminates in
  `Rational::negation_after_miss` while `LineSeg2::try_new` checks
  the length of the first trimmed chord. All ten requests in the
  warmed split sweep returned typed refusals. The warm path does
  not establish cold allocation safety.

Local evidence branch `rustdoc-fidelity-owners-20261229` at
`3c0312c75df688f8ce1b51d4f4a51c0abc50f1fd` retains `docs/evidence/2026-12-29-fidelity-owners`
(147 files, 732,178 bytes, digest `6ab50313905a637d5daa553927e6f6c5aed7c590af1a1d8273499b80020b31b5`).

## Signed small fractions and cold negation (29 December 2026)

**Reproduction.** On `1bc9ded87`, construct a unit left parallel of
(0,0) to (4,0), then split at one half. In a fresh process, denying
the fifth request aborted on the 104-byte negative two needed in
line validation. Negating a shared 7/11 or 13/17 also aborted,
even after explicitly computing its opposite. Refusing the
88-byte box for 23/32 during exact float conversion aborted.

**Review.** Hyperreal owns the exact signed ratio and persistent
arithmetic evidence (P1–P6, P8–P10, P14–P20, P35–P37). Reviewed
these changes through both Real and Hypercurve consumers.

- The integer and fraction constructors and the negation lookup
  now share the signed slot index. A fraction key requires nonzero
  sign and magnitude, denominator above one and caller-proved
  reduction. Unit dyadics keep their exponent rows. Other reduced
  pairs with each component through 20 get inline storage. Larger
  pooled ratios keep their packed rows with compact boxed owners.
  The [rational guide](../../crates/hyperreal/src/rational/README.md)
  distinguishes publication, optional storage and private allocation.
- A published payload keeps the same protected-owner rules. A lost
  race drops the candidate and reads the winner. If a box cannot
  be installed and there is no winner, construction can still use
  private storage. That storage can itself fail. The static size
  bound excludes dynamic payloads, limbs and retained graphs.
- Zero, lazy values, units, existing negative links and exclusive
  mutation retain their respective paths. After a miss, negation
  can borrow the other sign or initialize its inline slot. It never
  publishes a cold slot during transient arithmetic. The shared
  opposite has no backlink to the private source. Unpooled line
  distances and bulges still exercise reversal without a new
  coefficient, even when the small ratios have already been seen.

Changed Rust sources reviewed in this pass

- `crates/hyperreal/examples/allocation_profile.rs`
- `crates/hyperreal/src/rational/arithmetic/aggregate_products.rs`
- `crates/hyperreal/src/rational/arithmetic/construction.rs`
- `crates/hyperreal/src/rational/arithmetic/ops.rs`
- `crates/hyperreal/src/rational/arithmetic/representation.rs`
- `crates/hyperreal/src/rational/arithmetic/retention_tests.rs`
- `tests/scalar_identities.rs`
- `tests/storage_failures.rs`

**Evidence.** The selections overlap. A typed refusal, an optional
cache miss and a successful run without a refusal are counted
separately.

- Replayed the three failing tests on the parent. The new tests
  verify exact signs, owner reuse, typed subdivision refusal and
  retry, child incidence, source fidelity and retry after a refused
  box. In 36 fresh line processes the 31 refusals produced 28
  typed storage errors and three successful optional misses. The
  five terminal runs succeeded. The parent had 38 runs and one
  abort. In 33 fresh scalar processes, aborts fell from 27 to one.
  All eleven warmed and eleven transient calls with published
  opposites passed. Negating a shared 31/29 before its opposite
  exists still aborts if the required private owner is refused.
- Checked all 470 signed reduced fractions in the inline rectangle
  with independently constructed sources under allocation refusal
  in native release and WASI. The key test also checks warm opposite
  reuse for every admitted integer and fraction. Three retention
  tests passed under each of Miri's default and tree borrow models.
  The table size assertion passed with default and all features
  on x86-64 and wasm32-wasip1. WASI used 91,808 of 96,768 bytes.
- Native Hyperreal default and all-feature library, all-feature
  integration, example and documentation runs recorded 2,851
  passes and 8 ignored instances across configurations. Root library
  and selected integration tests passed 74 and 105 tests. The two
  optimized allocator binaries passed 80 tests. Hypercurve passed
  54 unit and 18 integration tests. WASI passed four scalar and
  19 curve tests. Direct WASI Cargo tests for Hyperreal and the
  root hit GMP cross-compilation and wait-timeout respectively.
  Linked the scalar tests against the WASI library with rustc.
- Formatting, targeted warning-denied Clippy, and the workspace
  all-feature all-target check passed. Cargo repeated the two
  unused documentation dependency warnings. Full CI was waived.
  Rechecked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived results. No new upstream run or CORE finding.
- Default and all-feature public and private Hyperreal docs
  passed field, derived-method and link checks. Checked 467 and
  540 fields and inspected the rendered pool and negation contracts.
  Test JSON, macro expansion and registration covered 1,249
  Hyperreal tests, the allocation example, 74 root library tests
  and 80 allocator tests. Of 104,902 parsed items across 3,564
  Rust files, 103,071 had literal docs. The remainder used 1,828
  inner module docs and three included READMEs. All 1,280 block
  locals had literal docs. Checked 115 integration digests and
  14 interval inventory tests. The inventory was unchanged.
  These scans do not establish repository-wide manual completion.

**Costs and limits.** Exact positions, triangle indices, volumes,
evidence and certified outcomes matched across six successive cuts
under both policies. The scalar dispatch changes are intentional.
In the warm line chain, four integer and two fraction lookups
replace six retained negatives. Across the cuts, temporary rationals
fell from 16,324 to 16,282 and 20 cold inline negatives were
published. All changed dispatch counts belonged to Hyperreal's
rational layer. See the [timings and allocation measurements](feature-tradeoffs.md#signed-small-fractions-and-cold-negation-29-december-2026).
The warmed spline sweep matched the parent across 95 runs, including
ten aborts on private rational owners. Those edits and the cold boxed
case remain open.

Local evidence branch `rustdoc-signed-rationals-20261229` at
`6bf5bc92641ecd48c4159730814da8e06cb252d8` retains `docs/evidence/2026-12-29-signed-rationals`
(188 files, 861,017 bytes, digest `7ce41123ffb27ac4462c941194615dccc82736d14e566ba1c706bc4570d08dee`).

## Unit arithmetic and exact spline edits (29 December 2026)

**Reproduction.** On `58a22b352`, use the unit-weight quadratic
with control net (0,0), (2,4), (4,4), (6,0) with knots
0 through 6. The active domain is [2,4]. The exact coordinates
are x = 2t − 3 and y = 4 − 2(t − 3)². With one refused request
per process, both the cold release and warmed debug sweeps
aborted ten times on 104-byte rational owners. Two failures
came from the first derivative, five from degree elevation, two
from reversal and one from reflection. The parent also failed
the new allocation profile assertion and the root retry test.

**Review.** Reviewed the changed paths below and their callers
for P1–P6, P8–P10, P14–P20, P30 and P35–P37. Public signatures
and modeling policies are unchanged.

- `crates/hypercurve/src/bspline.rs`
- `crates/hypercurve/src/nurbs.rs`
- `crates/hypercurve/src/nurbs/insertion_tests.rs`
- `crates/hyperreal/examples/allocation_profile.rs`
- `crates/hyperreal/src/rational/arithmetic/ops.rs`
- `crates/hyperreal/src/rational/arithmetic/ownership.rs`
- `crates/hyperreal/src/rational/arithmetic/retention_tests.rs`
- `tests/storage_failures.rs`

For reduced n/d with positive d, gcd(d − n,d) = gcd(n,d).
Hyperreal can form a checked complement directly, preserving
the sign even beyond one. Keep the shared half, the wide
fallback and ordinary private integer ownership. The first
candidate still aborted on 1 − 4 without a published −3.
The scalar profile now starts with that case. Checked both
orders of addition, signed interval boundaries, dynamic owner
expiration, overflow, lazy reduction and dispatch. The payload
query reads the existing permanent tag. A borrowed result
does not publish a new arithmetic link.

In Hypercurve the knot difference helper scopes subtraction
only for integer values translated by −1. Reversal and
homogeneous insertion use it before validation or blending.
The inverse blend uses the signed product reducer for rational
coordinates. A cold 11/6 can then occupy its inline slot.
Symbolic coordinates keep ordered multiplication and transient
subtraction. A mixed square-root fixture checks both paths.
The assembly dispatch assertion caught a change from 35 to
32 ordinary products. Both policies now require 32 ordinary
products, three exact product differences and the same total
of 35, with zero rational comparisons and no approximation.
See [ownership, timing and size tradeoffs](feature-tradeoffs.md#unit-arithmetic-and-exact-spline-edits-29-december-2026).

**Verification.**

- In isolated processes the cold release sweep refused 84
  requests and the warmed debug sweep 80. Each yielded 77
  typed storage blockers. Seven and three optional denials
  respectively allowed exact success. All retries passed.
  Root tests check the family and operation, midpoint derivative,
  cubic control net, knots, traversal, transformed endpoints
  and source reuse. Required refusal counts by operation were
  8 for evaluation, 5 for clamping, 26 for elevation and 19
  each for reversal and transformation.
- Compared all five native SVG documents per policy against
  the parent and across policies. Fresh receivers checked the
  exact curves, split at 3 and recovered the mapped midpoint
  and endpoints. Five optimized open-path tests passed, including
  generated trims and both fillet replay policies. Three open
  stroke tests stayed ignored. Stopped an earlier debug run on
  the superseded candidate during child imports.
- Compared line and spline controls, knots, endpoints and
  certainty. Six successive cuts matched 240 positions, 480
  triangle rows, exact volumes, construction evidence and
  certified outcomes across revisions and policies. Only
  rational dispatch rows changed for those cuts. The new
  counters saw 11 published shifts and 24 checked complements.
  Logical temporaries rose from 16,282 to 16,290.
- Hyperreal passed 1,119 default and 1,247 all-feature units
  with four large cases ignored per suite, the allocation
  profile, 58 tests across nine integration targets and 47
  doctests. Both aliasing models passed the two new tests in
  Miri. Hypercurve passed 249 selected all-feature units, 34
  integration tests and 23 selected default units. Passed 74
  root units and 106 integration tests, including all 77
  storage tests. Optimized runs passed the same 77 and four
  scalar identities. WASI passed the isolated retry test,
  26 spline cases and separate dispatch runs.
- Passed formatting, targeted Clippy with warnings denied,
  workspace all-feature all-target checking with two existing
  manifest warnings, and public and private default and
  all-feature Rustdoc for both crates. Checked local fields,
  derived members, rendered text and links. Matched expanded
  registrations for 1,251 Hyperreal, 3,767 Hypercurve, 74 root,
  77 storage and one allocation profile test. Across 3,564
  Rust files, 103,077 of 104,908 parsed declarations and all
  1,280 block locals had literal docs. The rest used 1,828
  inner module docs and three included READMEs. Verified 115
  integration digests and 14 interval inventory tests and
  refreshed three locations. These counts do not establish
  complete manual review. Full CI was waived.

**Limits.** Cold private owners, wide values and transient
misses can still allocate. The separate oblique supporting-line
crossing at (2,2) still aborted ten times in 24 cold requests
and four times in ten warm requests on both revisions. The
cold 104-byte sites were four square-factor outputs and two
inverses. Four 72-byte computable nodes in the two square
roots still failed warm. The traces enter Hyperreal from
`strict_common_retained_line_unit_tangent`. Rechecked the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls. No new CORE
finding or upstream run.

Local evidence branch `rustdoc-unit-shifts-20261229` at
`c5fe694abe7a4da66a06723f5b55f545e60a3fd5` retains `docs/evidence/2026-12-29-unit-shifts`
(464 files, 2,062,407 bytes, digest `0ee749bb842ef3ed39f030b6b27e6f60ab1c730ca0638551ae63dc48d17133d1`).

## Oblique line tangents (29 December 2026)

**Reproduction.** On `66f5bc340`, replay the supporting lines
(0,0) to (1,1) and (3,1) to (4,0). Both infinite lines meet at
(2,2), at parameters 2 and −1 outside the finite chords. Recovering
their tangents allocated two nodes for each principal root of 2.
Cold replay also needed four square-factor outputs and two
reciprocals. Refusing those allocations individually aborted ten
cold and four warm processes in debug and release builds.

**Review.** Reviewed these changes and the affected scalar,
tangent, side and replay paths for P1–P6, P8–P10, P14–P20, P30
and P35–P37.

- `crates/hypercurve/src/bezier_offset.rs`
- `crates/hypercurve/src/offset.rs`
- `crates/hyperreal/src/computable/node/approximation_queries.rs`
- `crates/hyperreal/src/rational/arithmetic/construction.rs`
- `crates/hyperreal/src/rational/arithmetic/retention_tests.rs`
- `crates/hyperreal/src/rational/arithmetic/squares_powers.rs`
- `crates/hyperreal/src/real/arithmetic/elementary_functions.rs`
- `crates/hyperreal/src/real/arithmetic/facts.rs`
- `crates/hyperreal/src/real/arithmetic/linear_algebra.rs`
- `crates/hyperreal/src/real/arithmetic/representation.rs`
- `crates/hyperreal/src/real/arithmetic/tests.rs`
- `tests/storage_failures.rs`

Hyperreal owns the rational scale, radical certificate and
computable basis. For a permanent signed integer, extraction
uses the existing bounded factor kernel and the integer pool.
The residual carries the sign. An existing retained reciprocal
takes precedence over borrowing a signed unit fraction.
Neither path requires a new reciprocal link.

`Real::normalize2` computes one self dot, its principal root and
two ordered divisions. An extracted rational radical can stay
in the exact class and scale. `Real::sqrt` keeps its existing
graph policy. Deferring only the initial graph moved refusals
into cloning. Preserving the absent graph across clones still
left 32 failed structural queries per sweep. The direct query
now transports the rational magnitude through the same square
root bound as a retained node. For a positive radicand of binary
exponent k this gives floor(k/2). The scale carries the sign and
can weaken exponent exactness. Opaque payloads, materialized
caches and attached cancellation flags keep their existing rules.

Hypercurve uses the shared operation for exact endpoints,
oriented retained coefficients and the general offset case.
Existing axis and diagonal proofs still take precedence. Reviewed
[caller and serialization effects](../MIGRATIONS.md#unit-directions-can-retain-just-the-radical-certificate-2026-12-29)
and [measured tradeoffs](feature-tradeoffs.md#oblique-line-tangents-29-december-2026).

**Verification.**

- Cold replay now has 11 requests. Refusing the memo gives a
  construction blocker. Refusing any tangent, chord or crossing
  owner gives a line evaluation blocker. Five optional denials
  allow exact success. The six required requests remain warm.
  The regression checks family, operation, storage reason, exact
  retry, further definition replay and the first unused index.
  Optimized native replay and the warm WASI witness passed.
- Under STRICT and APPROXIMATE_512, the exterior round trip
  removed four computable constructions and replaced 32 graph
  fact queries with 32 direct radical queries. Temporary rational
  counts rose from 744 to 752. Reflection and axial controls
  matched. The isolated fresh-process SVGs matched byte for byte
  across both policies and revisions. Recovered both oriented
  supports and split at the exact location of (1,1). The first
  probe supplied a unit-chart parameter to a different carrier
  and correctly failed. The receiver now locates the midpoint
  on the reloaded curve before subdivision.
- Six successive cuts matched all 240 position records, 480
  triangles, volumes, topology checks and certainty receipts.
  The only dispatch additions were two pooled extractions.
  Temporary rational counts rose from 16,290 to 16,294. Among
  20 scalar allocation rows the PiSqrt row saved five requests
  and 664 retained bytes over 64 iterations. Captured six
  scalar timings. The cut slowdown remains open.
- Passed 1,251 all-feature and 1,122 default Hyperreal units,
  58 integration cases, one profile test and 47 doctests.
  Four multi-billion-bit tests remained ignored per unit run.
  All four new tests passed both Miri aliasing models. The
  dispatch test checks direct extraction separately before
  populating the retained slot, avoiding dependence on test order.
  Passed 155 focused Hypercurve units and 82 integration cases.
  The 13 parallel SVG tests passed optimized. Stopped the
  duplicate unoptimized process after eight minutes in the last
  overlap case. The other nine integration suites passed in
  debug builds.
  Passed 74 root units and 106 integration cases including all
  77 storage tests.
- Passed formatting, affected Clippy with warnings denied and
  workspace all-feature all-target checking. The manifest still
  warns about unused csgrs-wasm-docs and doc-image-embed.
  Checked default and all-feature private and public Rustdoc,
  fields, derived methods and links for both crates. Matched
  JSON and expanded test roots with 1,255 Hyperreal, 3,767
  Hypercurve, 74 root, 77 storage and one profile registration.
  Across 3,564 Rust files, 103,085 of 104,916 parsed declarations
  and all 1,281 block locals have literal docs. The rest use
  1,828 inner module docs and three included READMEs. Verified
  115 integration digests and 14 inventory tests and refreshed
  37 interval rows. These inventories do not establish full
  semantic coverage. Full CI was waived.

**Limits.** Replace the y coordinates 1 by m in both chords,
giving (2,2m). Release refusal sweeps also passed at m = 2.
At 3, 4, 5 and 7 two 104-byte failures remain cold and warm.
The m = 3 traces enter transient interval subtraction from
`admitted_tangent_side`. Of the 129 integers from −64 to 64
published one at a time before warm replay, only −2 removed
both failures at each of the four slopes. At m = 8 the
squared length is 65 and 30 cold and 29 warm refusals still
abort on rational owners. This fix gives no general allocation
bound for normalization, enclosures or point replay. Rechecked the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls. No new CORE
finding or upstream run.

Local evidence branch `rustdoc-oblique-tangents-20261229` at
`df43c7a4d47fa57c90cbe6862e614a7327a02189` retains `docs/evidence/2026-12-29-oblique-tangents`
(200 files, 840,632 bytes, digest `3c06729e22c8c7b73a5f8bbf9580c2ccc7c8dbf9db34d357ad116aff179dd7d3`).

## Transient integer publication (29 December 2026)

**Reproduction.** On `9ffefd016`, replay the supporting lines
of (0,0) to (1,m) and (3,m) to (4,0). For nonzero m the
intersection is (2,2m) at parameters 2 and −1, outside both
chords. Refusing one allocation per process at slopes ±3
through ±7 produced two 104-byte aborts per slope both cold
and warm. With m = 3, the new regression aborted on cold
request 9. Warm requests 5 and 6 both reached
`Rational::from_reduced_word_sum` through
`admitted_tangent_side`. Translating the two endpoints of
the singleton x interval computed 1 − 3 twice. A cold −2
needed a private owner each time.

**Review.** Reviewed the affected rational construction,
retention, cancellation, interval and replay paths for
P1–P6, P8–P10, P14–P20, P30 and P35–P37.

- `crates/hypercurve/src/bezier_offset/algebraic_chord.rs`
- `crates/hypercurve/src/bspline.rs`
- `crates/hyperdrc/src/report.rs`
- `crates/hyperreal/benches/gmp_api.rs`
- `crates/hyperreal/examples/allocation_profile.rs`
- `crates/hyperreal/src/lib.rs`
- `crates/hyperreal/src/rational/arithmetic/construction.rs`
- `crates/hyperreal/src/rational/arithmetic/ops.rs`
- `crates/hyperreal/src/rational/arithmetic/queries_conversion.rs`
- `crates/hyperreal/src/rational/arithmetic/representation.rs`
- `crates/hyperreal/src/rational/arithmetic/retention_tests.rs`
- `crates/hypersolve/src/work_budget.rs`
- `tests/scalar_identities.rs`
- `tests/storage_failures.rs`

Hyperreal owns pool admission. `TransientArithmetic::InternIntegers`
allows initialization of the existing 126 fixed signed integer
slots with magnitudes 2 through 64. `ReuseOnly` takes precedence
in either nesting order. Neither mode publishes cold fractions
or adds arithmetic links to protected operands. Private operands
can retain results. Unwinding restores the previous thread mode.
The selected mode does not propagate to a new thread.

Migrated every caller of the former callback. Cancellable work,
report accumulation and spline construction retain reuse-only
behavior. Only nonzero rational chord bounds opt into integer
publication in production. The symbolic and zero paths keep the
enclosing mode and predicate order. The boundary test then found
that adding one to −2 created a private −1. Recognize the
reduced magnitude two for both signs and return the shared unit.

**Evidence.** On x86-64 Linux, with each allocation refused
in turn at all 14 signed slopes of magnitude 1 through 7,
the cold sweep returned 14 construction and 70 line storage
blockers plus 103 exact successes. The warm sweep returned
the same blockers and needed no optional allocations.
Checked the operation, family, exact point, retry and definition
replay. The isolated optimized test passed, as did the warm
WASI test. A separate child entered the Hypersolve cancellation
scope in both nesting orders and checked private storage,
cancellation and subsequent publication. The scalar tests cover
unit shifts from −66 through 66, both pool boundaries, nesting,
unwind and dispatch. Three slot tests passed under each of two
Miri aliasing models.

The SVG probe covered both signs through magnitude 8 under
`STRICT` and `APPROXIMATE_512`. Parent and updated files matched
byte for byte. A fresh reader recovered the four source points
and (2,2m), reproduced the file and split the resulting line
at (1,m). The isolated slope-3 round trip constructed the
point twice through its definition and checked both points.
Per round trip rational multiplication counts fell from 172
to 168 and word results from 118 to 114. The other operation
summaries matched. Running the reflection and axis cases first
removed the allocation difference. See the
[tradeoff ledger](feature-tradeoffs.md#transient-integer-publication-29-december-2026)
for costs. Both policies matched the parent over six successive
cuts including 240 vertices, 480 triangles, exact volumes, paired
edges, certainty, 736 dispatch keys and 16,294 temporary rationals.

- Hyperreal passed 1,253 all-feature and 1,124 default unit
  tests, 58 integration tests, the allocation example and 48
  doctests. Four large tests stayed ignored in each unit run.
  The transient GMP benchmark passed its test invocation.
- Hypercurve passed 246 selected units and 78 integration
  tests. Hypersolve passed 27 budget tests and one doctest,
  HyperDRC 28 report tests. The root passed 74 units and 107
  integration tests counting the final five scalar identities
  and 77 storage tests once.
- Workspace formatting, targeted Clippy with warnings denied
  and workspace all-feature all-target checking passed. Cargo
  retained the two manifest warnings for `csgrs-wasm-docs`
  and `doc-image-embed`.
- Built public and private default and all-feature documentation
  for Hyperreal, Hypersolve, Hypercurve and HyperDRC. The first
  HyperDRC build lacked defining trait links on 17 methods.
  Building the locked Clap dependency first resolved them.
  All 16 views passed the derived and link checks across 23,026
  page visits. Checked nine test, example and benchmark roots
  through JSON, field checks and expansion. All 8,383 registered
  tests in eight harnesses had documentation. Inspected the
  Criterion expansion separately.
- Across 3,564 tracked Rust files, 1,285 of 1,285 block-local
  declarations and 103,100 of 104,931 parsed declarations had
  literal documentation. Resolved the remaining 1,828 inner
  module docs and three included READMEs. Matched 115 integration
  digests. Passed 14 interval inventory tests and moved ten
  local candidate rows. Retained historical and external records.
  The two Alumina repositories were unavailable. Semantic review
  across the repository continues. Full CI was waived.

**Limits.** At m = ±8 the squared length is 65. Denying private
rational storage still aborted 26 cold and 25 warm processes
per slope, down from 30 and 29. Warm stacks include squared
length, square-factor extraction, inversion and scaling.
No general allocation bound follows from the small integer
results. Rechecked the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls. No new CORE
finding or upstream run.

Local evidence branch `rustdoc-interval-differences-20261229` at
`7c1fed8d135c9862b2ce45805f44b0d5bae03ed3` retains `docs/evidence/2026-12-29-interval-differences`
(253 files, 944,366 bytes, digest `4425469c66c71dfa70511be100748722caf7fced4d9a481fee5b3889242a75a7`).

## Rational chord directions (29 December 2026)

**Reproduction.** On `c467dbbac`, the lines from (0,0) to
(1,m) and (3,m) to (4,0) meet at (2,2m) for nonzero m.
The parameters 2 and −1 require the infinite supports. At
each of m = ±8, a single refused allocation during definition
replay aborted 26 fresh and 25 primed processes. The optimized
regression reproduced the 104-byte abort on cold request 1.
The squared length 65 exceeds the small integer pool.

Deferring normalization alone left four aborts in coincidence
and segment admission. Comparing immediate coordinates eliminated
those squares. At slope 65, forming the direction itself still
allocated for 0 − 65. Retaining the two points avoids that
subtraction until a metric consumer needs the components.

**Review.** Reviewed rational direction, line admission,
coincidence, support incidence, replay, refusal and dispatch
paths for P1–P6, P8–P10, P14–P20, P30 and P35–P37.

- `crates/hypercurve/src/bezier_offset.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord/replay.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord/tangent.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests/chord_builders.rs`
- `crates/hypercurve/src/curve_point.rs`
- `crates/hypercurve/src/point.rs`
- `crates/hypercurve/src/segment.rs`
- `crates/hyperreal/src/real/arithmetic/linear_algebra.rs`
- `crates/hyperreal/src/real/arithmetic/tests.rs`
- `tests/exact_path_failures.rs`
- `tests/storage_failures.rs`

Hyperreal compares the two left normals after positive
homogeneous scaling. Rotating both displacements preserves
their determinant. A zero sign includes degenerate inputs.
Either product or the difference overflowing declines the
filter. Tests cover unrelated denominators, reversal, parallel
and zero directions, overflow before cancellation and the
representable negative limit.

Hypercurve retains both points for oblique rational directions
when both differences are proved nonzero and the inputs carry
no cancellation signal. Translation preserves direction.
Side tests use the current endpoints because translation changes
the line constant. Reversal swaps the original pair and drops
the old unit cache. Metric consumers normalize on demand. A
refused optional cache keeps the computed result available
and allows a later publication. Checked work denial, reversal,
translation, incidence and retry under both policies. Wider
or undecided coordinate comparisons retain the distance path.

**Evidence.** The optimized regression covers both signs of
1 through 8, 64, 65 and 1000. Each fresh and primed run now
requires six requests. Refusing each in turn yields one
construction blocker and five line evaluation blockers.
Checked exact retry and replay after each refusal. The warm
WASI regression passed. A debug probe before the final trace
changes covered 133 signed slopes in both states. A separate
test refuses the first allocation during Cartesian coincidence
and line construction, including equal and cardinal inputs.

For both signs through magnitude 8 under `STRICT` and
`APPROXIMATE_512`, the SVG bytes matched the parent. A fresh
reader checked the four source points and (2,2m), reproduced
the file and split the resulting line at (1,m). Snapshots of
six successive cuts matched in all 240 vertices, 480 triangles,
volumes, paired edges and certainty. See the
[tradeoff ledger](feature-tradeoffs.md#rational-chord-directions-29-december-2026)
for memory, size and timing.

This resource correction changes dispatch. On the six cuts,
234 direct endpoint proofs replace 468 differences and 234
squared lengths. Temporary rationals fell from 16,294 to 15,565.
The offset fixtures pin three admissions and seven remaining
subtractions. Parallel fidelity pins five admissions, 15
subtractions and eight product sums after two additional
point comparisons. Ring recovery still checks 17 orientations,
now 13 general and four checked rational decisions, with 31
or 63 endpoint proofs. The control net trace checks three
additional admissions. Debug and optimized ring and parallel
probes matched. See the [trace migration](../MIGRATIONS.md#trace-rational-line-decisions-directly-2026-12-29).

- Hyperreal passed 1,254 all-feature units with four ignored,
  eight default determinant tests and 48 doctests. Hypercurve
  passed 342 selected units and 78 integration tests. The root
  passed 74 units and 108 integration tests including 78
  storage tests.
- Workspace formatting, targeted Clippy with warnings denied
  and all-feature all-target workspace checking passed. Cargo
  retained manifest warnings for `csgrs-wasm-docs` and
  `doc-image-embed`.
- Documented the missing tuple field on `ChordTangent2::Unit`.
  The public and private default and all-feature views of
  Hyperreal and Hypercurve passed link and derived checks
  across 10,855 page visits. Checked five test roots through
  JSON, fields and expansion. All 5,186 registered tests
  had documentation.
- Across 3,564 tracked Rust files, all 1,285 block-local
  declarations and 103,116 of 104,947 parsed declarations
  had literal docs. Resolved 1,828 inner module docs and
  three included READMEs. Matched 115 integration digests
  and passed 14 interval inventory tests. Moved 46 local
  candidate rows and preserved historical and external
  records. The two Alumina trees were unavailable. Semantic
  review continues. Full CI was waived.

**Limits.** Metric normalization, private rational arithmetic
and wider fallbacks can still abort under storage refusal.
These finite results give no general allocation bound. The
earlier successive-cut slowdown remains open. Rechecked the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls. No new CORE
finding or upstream run.

Local evidence branch `rustdoc-private-ratios-20261229` at
`7210a89cdb98af40fc3fb86b2ecebf38a88a0bf5` retains `docs/evidence/2026-12-29-private-ratios`
(279 files, 1,296,529 bytes, digest `4dcf8ade0f871444f4fb2de0fdae7dec5ae65ef5807f69e58db75610c69187e7`).

## Weighted tangent signs (29 December 2026)

**Reproduction.** At `2266ecd73`, a dot query on displacements
(1,8) and (2,3) created a metric owner. The dot is 26, the
cross is −13 and weights (2/3,1/3) cancel exactly. Neither
√65 nor √13 is needed for any of these signs. The first fix
avoided normalization but left the two vector callers forming
coefficients before admission. With work denied, the turn and
weighted queries for anchor (65,3) still requested 1,080 bytes
across nine allocations.

**Review.** Checked scalar filters, directed traversal, work
admission, sign consumption, cancellation and the regression
fixtures for P1–P6, P8–P10, P14–P20, P30 and P35–P37.

- `crates/hypercurve/src/bezier_offset.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord/tangent.rs`
- `crates/hypercurve/src/bezier_offset/conversion_tests/chord_builders.rs`
- `crates/hyperreal/src/real/arithmetic/linear_algebra.rs`
- `crates/hyperreal/src/real/arithmetic/tests.rs`

Hyperreal owns the checked integer proof. Left normals rotate
both directions equally. The positive homogeneous weights and
both lengths multiply the cross and dot by a common positive
factor. Clearing rational coefficient denominators therefore
preserves the weighted sign. A zero coefficient skips that term.
For projection onto (a,b), use the vertical unit vector as the
second direction with weights (a,b). Out-of-range intermediates
decline the filter. Compared all 20,000 small rational triangles
with direct affine arithmetic. Covered zero scales, unrelated
denominators, negative limits, overflow before cancellation,
overflow on scaling and addition, and a symbolic coefficient.

Hypercurve admits the traversal before vector arithmetic. The
chord-first turn against (65,3) is −517. For the anchor-first
relation used in angular ordering the turn is +517, the dot is
89 and weights (89,−517) give zero. Test both query orders,
denial and retry, reversal, zero input, cardinal partners,
symbolic fallback and the subsequent warm query. Require zero
requests in the selected sign windows under both policies.
The [trace notes](../MIGRATIONS.md#account-for-weighted-tangent-proofs-2026-12-29)
identify the new decisions. Tests pin the exact path counts and
exclude approximation. See the [costs](feature-tradeoffs.md#weighted-tangent-signs-29-december-2026)
for separate sign and metric measurements.

**Evidence.** All six cut snapshots matched the parent under
`STRICT` and `APPROXIMATE_512`, including 240 vertices, 480
triangles, paired edges, volumes, certainty, statistics and
742 dispatch rows. Native SVG bytes matched for slopes ±1
through ±8. Separate readers checked all four defining points,
the exterior crossing, re-export and exact subdivision.

- Hyperreal passed 1,254 all-feature units, eight default
  determinant tests and 48 doctests. Four multi-billion-bit
  unit cases stayed ignored.
- Hypercurve passed 523 selected units and 114 integration
  tests. The three ignored stroke cases passed separately on
  both optimized revisions. The focused 14 tests also passed
  on default native and all-feature WASI builds. The root
  passed 74 units and 108 integration tests.
- Workspace formatting, targeted Clippy with warnings denied
  and all-feature all-target workspace checking passed. Cargo
  retained manifest warnings for `csgrs-wasm-docs` and
  `doc-image-embed`.
- Checked public and private default and all-feature
  documentation for both libraries. Derived methods and links
  passed across 10,855 page visits. Verified the three library
  test roots through JSON, fields and expansion. Ordinary
  Rustdoc JSON omits test harness functions. Checked the two
  new registrations directly in the expansion. All 5,102
  registered tests had docs.
- Across 3,564 tracked Rust files, all 1,285 block-local
  declarations and 103,124 of 104,955 parsed declarations
  had literal docs. Resolved the remaining 1,828 inner module
  docs and three included READMEs. Matched 115 integration
  digests and passed 14 interval inventory tests. Moved eight
  local candidate rows and retained historical and external
  records. Both Alumina trees were unavailable. Repository-wide
  semantic review continues. Full CI was waived.

**Limits.** Converting lazy rational coordinates can allocate.
Private scalar storage for metric normalization and wider
fallbacks can still abort on refusal. These observations do
not bound total work or memory. Rechecked the
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls. No new CORE
finding or upstream run.

Local evidence branch `rustdoc-metric-chords-20261229` at
`52f7ef94971eda2afff07fa3c99bc5bceb1f4cdb` retains `docs/evidence/2026-12-29-metric-chords`
(207 files, 744,999 bytes, digest `5c11f884ab286e0ebc28e612a5d61afd7949613b9191442ddbdb77e84b11c5cd`).

## Planar point classification (29 December 2026)

**Owner and witnesses.** At `08c1fe42c` the modeling query
constructed a shared point infallibly. Refusing the 104-byte
coordinate owner on x86-64 Linux aborted the process with
status 134. Independently, after denying one algebraic promotion
in a zero budget, the model reported `ResourceExhausted`.
The host JavaScript wrapper returned a successful `Uncertain`
status with reason `BudgetExhausted` under both policies.
Hypercurve already distinguished these results. The defects
were in modeling and the binding (P5–P6, P8–P9, P14–P20,
P30 and P35–P37).

**Migration.** The A02 review correctly observed a one-to-one
mapping of completed locations. That mapping left two other
questions open. The short forms discarded the receipt and
the contextual binding interpreted native blockers separately.
[Callers now select one policy](../MIGRATIONS.md#classify-planar-points-with-a-receipt-2026-12-29).
The native query converts X then Y, requests a fallible point
owner and returns a location with certainty. The binding uses
that same result. Only undecided predicates become `Uncertain`.
A boundary retains certainty even though the JavaScript value
is absent. A mesh surface still produces a decided false.

**Review scope.** Reviewed changed declarations, tests and
their relevant consumers. No whole-file credit for untouched
sections of larger modules.

- `src/curve/native.rs` and `src/curve/mod.rs` expose
  `classify_xy` and the native location enum. Checked direct
  coordinate conversion, inherited empty topology, error
  conversion and receipt composition. Checked glyph witnesses
  in `src/curve/truetype.rs`.
- In `src/wasm/curve_js.rs`, `src/wasm/context_js.rs` and
  `src/wasm/mesh_js.rs`, traced completed locations and
  solid Booleans to the returned status, value and receipt.
  Traced resource failures to the exception boundary. The
  zero-budget regression inspects the adapter immediately
  before exception creation on the host. No allocator or
  budget injection in Node is claimed.
- Checked strict material locations in
  `crates/hypercircuit/src/materialize.rs`,
  `crates/hypercircuit/tests/materialize.rs` and
  `crates/hypercircuit/tests/fabrication.rs`, including
  holes, selected sectors and copper zones.
- Checked a rational boundary and binary64 points on either
  side of it, invalid axes, allocation refusal, retry
  and qualification in `tests/planar_operation_failures.rs`,
  `tests/storage_failures.rs`, `tests/geometry_context.rs`,
  `tests/qualified_region_queries.rs`, `tests/receipt_composition.rs`
  and `tests/wasm_certainty.rs`. Removed the infallible
  result adapters for planar, sliced and sampled fixtures,
  including `tests/sampled_profile_failures.rs`.
- Traced classifications through `tests/curve_metaball_failures.rs`,
  `tests/curve_metaball_workloads.rs`, `tests/downstream_profiles.rs`,
  `tests/support/downstream_workloads.rs`, `tests/exact_path_failures.rs`,
  `tests/gear_airfoil_failures.rs`, `tests/slice_projection_contract.rs`
  and `tests/text_contracts.rs`. Point witnesses supplement area,
  topology and composition checks. They cannot prove equality
  of arbitrary regions.
- Updated `readme.md`, `bindings/js/WASM.md` and
  `docs/MIGRATIONS.md`. Reviewed status handling, wrapper
  ownership and removed names in `tests/wasm/geometry_certainty.cjs`,
  `tests/wasm/geometry_certainty.ts` and `tests/wasm/io_contracts.cjs`.

**Verification.**

- Passed 334 csgrs all-feature tests, seven doctests, 210
  Hypercircuit tests and 13 optimized csgrs metaball tests.
  The optimized run superseded a stopped debug run. It kept
  the 25-by-25 ring, 24-by-24 renderer and 48-by-48 benchmark
  fixtures. Generated Node bindings, assertion scripts, 49
  Node test cases and TypeScript clients passed.
- Workspace all-feature all-target check and focused Clippy
  with warnings denied passed. Cargo still reports two
  unused dependencies during ordinary compilation.
  `csgrs-wasm-docs` and `doc-image-embed` run under `cfg(doc)`.
  Formatting and patch checks passed. Full CI was waived.
- Checked default and all-feature public and private Rustdoc
  for both libraries and the csgrs WASM feature separately.
  Across configurations the checks covered 7,721 page visits,
  7,791 fields, 11,337 derived methods and 592 derived
  associated types. Inspected the query pages and checked
  18 test roots through JSON and expansion. All 557 registered
  tests had documentation.
- Across 3,564 tracked Rust files the source scanner found
  literal documentation on 1,285 of 1,285 block-local items
  and 103,114 of 104,944 parsed declarations. Resolved 1,827
  inner module docs and three included READMEs. Matched 115
  integration digests. Passed 14 interval inventory tests and
  moved four local candidate rows, preserving historical and
  external records. Semantic review continues.

**Limits.** The allocation witness covers the shared point
owner. Other scalar and predicate allocations can still fail
outside that boundary. No general work bound, performance
comparison or complete operation coverage is claimed.
Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls. Neither
regression belongs to CORE. No new upstream run.

Local evidence branch `rustdoc-native-api-20261229` at
`0b6d4c801cf8ed980ec38fe36e6d7e5bb313efc1` retains `docs/evidence/2026-12-29-native-api`
(98 files, 393,804 bytes, digest `4e4c7e6610114c9c128cdfb51dd48825c23f9669ce5d905f6a1a5a51462f76a4`).

## Planar transforms and bounds (29 December 2026)

**Owner and witness.** At `ad2a709d7`, refusing the 192-byte
loop table of a reflected square aborted the x86-64 Linux process
with status 134. Hypercurve owned the reservation. The modeling,
scalar and WASM APIs also offered paths that lost the separate
certainty receipt. These findings concern P5–P6, P8–P9, P14–P20,
P30, P35–P37 and P39.

**Changes and review.** Checked the affected declarations,
decision paths and callers across 45 Rust files. Untouched
sections of large modules retain their previous audit status.

- In `crates/hypercurve/src/bezier_region.rs`, reserve the
  loop table, fragment rows and arrangement source rows through
  the fallible storage layer. Reflect canonical walks in place,
  reversing traversal and the corresponding source order.
  `point.rs` and `bezier.rs` share the affine point image.
  Affine cubic and rational quadratic control refusals retain
  the support family. In `bezier_region/tests.rs` checked
  refusal, retry, independent control coordinates and both
  determinant signs. `tests/storage_failures.rs` checks the
  original process failure through the public API.
- [Migrate planar callers](../MIGRATIONS.md#carry-receipts-through-planar-transforms-and-bounds-2026-12-29)
  to one operation with a final context. In `src/curve/native.rs`,
  `src/curve/mod.rs`, `src/adapter/curve.rs` and
  `src/adapter/mod.rs`, checked ordered conversion, weight,
  plane preservation, singularity, scalar export and empty bounds.
  In `src/context.rs` and `src/errors.rs`, certified extraction
  rejects actual terminal use, including qualified absence.
  `tests/qualified_region_queries.rs` carries a qualified map
  through a bounds query and an independent certified step.
  Reviewed rejection, exact composition and policy changes in
  `tests/adapter_curve_failures.rs`, `tests/bounds_failures.rs`,
  `tests/geometry_context.rs`, `tests/planar_operation_failures.rs`
  and `tests/receipt_composition.rs`.
- Checked strict publication in `crates/csgrs-ffi/src/lib.rs`
  and `crates/hypercircuit/src/fabrication.rs`. Followed
  profile transforms in `crates/hypercircuit/src/materialize.rs`,
  `crates/hypercircuit/tests/fabrication.rs`, `src/io/gerber.rs`,
  `tests/gerber_import.rs` and `tests/gerber_export.rs`.
- In `src/wasm/curve_js.rs` and `src/wasm/mod.rs` checked the
  common region outcome, consumption and optional bounds. Reviewed
  `tests/wasm_certainty.rs`, `tests/wasm/geometry_certainty.cjs`,
  `tests/wasm/geometry_certainty.ts`, `tests/wasm/reservation_failure.cjs`
  and `bindings/js/WASM.md`. The generated region class has no
  paired transform methods. The mesh surface is unchanged.
- Traced exact outputs through `tests/adversarial_deep.rs`,
  `tests/downstream_profiles.rs`, `tests/enclosure_workflows.rs`,
  `tests/exact_path_failures.rs`, `tests/exact_profile_sweeps.rs`,
  `tests/gear_airfoil_failures.rs`, `tests/hilbert_trimming.rs`,
  `tests/rounded_rectangle_fidelity.rs`, `tests/sampled_profile_failures.rs`,
  `tests/slice_projection_contract.rs`, `tests/support/successive_operations.rs`
  and `tests/text_contracts.rs`. Reviewed strict inputs in
  `examples/extrude.rs`, `examples/perf_atlas.rs`,
  `examples/readme_renders.rs`, `benchmarks/rust/feature_pipeline.rs`,
  `benchmarks/rust/profile_primitives.rs` and
  `benchmarks/size-harness/src/bin/raster.rs`.

**Checks and limits.**

- Passed 473 all-feature csgrs tests across the library and
  20 integration targets, seven doctests, 210 Hypercircuit
  tests and 14 FFI unit tests. Hypercurve passed 134 selected
  all-feature tests, 21 additional selections and three default
  affine tests. Counts can overlap. Also exercised two successive
  operations fixtures, eight atlas tests and reduced-feature
  storage, transform and query targets.
- The optimized sweep with curve, STL, OBJ and dispatch tracing
  completed all 576 matrix rows and 31 other tests. Stopped the
  duplicate all-feature debug sweep. No debug sweep pass claimed.
  Passed 39 FFI consumer programs, 17 Go tests, 49 generated
  binding Node cases, TypeScript checks and both guide examples.
- Workspace all-feature all-target check, selected Clippy with
  warnings denied, isolated raster checks and formatting passed.
  Cargo still reports two manifest warnings for the documentation
  dependencies `doc-image-embed` and `csgrs-wasm-docs`.
  Full CI was waived.
- Checked public and private Rustdoc for csgrs, Hypercurve and
  Hypercircuit with default and all features, csgrs with WASM
  alone and the FFI library with defaults. Counted 17,224 page
  visits, 14,677 fields, 17,399 derived methods and 592 derived associated
  types across those configurations. Verified rendered matrix
  decision order in both views. Checked expanded tests against
  binary registrations for 28 roots. All 4,526 tests had docs.
- Scanned 3,564 Rust files. Literal documentation covered all
  1,285 block-local items and 103,106 of 104,936 declarations.
  Resolved 1,827 inner module docs and three included READMEs.
  Verified 115 integration digests and 14 interval inventory
  tests. Preserved historical and external inventory records.
  Presence checks do not establish full semantic review.

Other point constructors, scalar storage and similarity paths
still need review. These checks establish neither a total work
bound nor a performance comparison. The allocation failure was
local to Hypercurve. Verified the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against 40 archived failures and four controls without rerunning CORE.

Local evidence branch `rustdoc-planar-map-20261229` at
`0ba5b2cbca4d9e688f1f8131c3772d29f298cdbf` retains `docs/evidence/2026-12-29-planar-map`
(134 files, 562,260 bytes, digest `716aa494f820f3af05f2436d290b291995a37d5930012ad7c091202b32cd2f12`).

## Scalar construction and planar Booleans (29 December 2026)

**Owners and parent witnesses.** At `5b39cf864`, a scalar
union of a provisionally collapsed positive cap and a disjoint
square failed under strict decisions. Inside a provisional
callback it returned bare geometry. Only the enclosing callback
reported the consumed terminal. Independently, refusing the
four-point binary64 polygon input table in the ABI (64 bytes)
or the promoted scalar table (384 bytes) aborted the process
on x86-64 Linux. The C profile assignment also constructed
raw arrays before checking a null destination. Inspection of
the ownership transfer established the leak risk. No leaked
byte count was measured. These are modeling and boundary
issues under P5–P6, P8–P9, P17–P20, P25–P26 and P30.

**Review and migration.** The [caller guide](../MIGRATIONS.md#select-planar-booleans-and-scalar-construction-policy-2026-12-29)
covers the pre-release change. Checked the affected declarations
and consumers in the following files. Larger modules retain
their prior review status outside these passages.

- `src/curve/native.rs` and `src/curve/mod.rs` expose
  `curve::boolean` and the native `BooleanOp`. Checked the
  policy bridge against Hypercurve's scope suspension, replay
  checks before empty identities, regularization and difference
  order. Each result remains a native region inside its receipt.
- In `src/adapter/curve.rs` reviewed constructors, Boolean
  selection, native ownership, scalar inputs, transforms,
  bounds, mesh operations and finite profile export. One method
  takes the selection, other operand and policy. The row mapper
  reserves storage before promoting a polygon or exporting a
  material, hole or vertex table. In `src/adapter/mod.rs`
  composed square and bounds receipts.
- Checked `src/wasm/curve_js.rs` and
  `tests/wasm/geometry_certainty.cjs` against generated bindings.
  Left-only, shared and right-only strips distinguish all four
  selections under both policies. JavaScript keeps its named
  operations and consumes the result handle explicitly.
- In `crates/csgrs-ffi/src/lib.rs`, the [header](../../crates/csgrs-ffi/include/csgrs.h)
  and [ABI guide](../../crates/csgrs-ffi/README.md), checked
  strict publication for all four families. Validate the profile
  destination first, then reserve flattened arrays before
  transferring real handles. Checked both polygon reservations,
  both empty offset tables, output sentinels and retry in
  `crates/csgrs-ffi/tests/region_storage.rs`. That integration
  test calls the public C signatures because Rust exports name
  private family types. In `tests/ffi/curve_operation_failures.c`
  checked null precedence, diagnostic lifetime, exterior and hole
  offsets, closed edge order and corners after freeing the source.
- `tests/adapter_curve_failures.rs`,
  `tests/curve_constructor_failures.rs`,
  `tests/planar_operation_failures.rs`,
  `tests/qualified_region_queries.rs` and
  `tests/storage_failures.rs` cover typed causes, all scalar
  families, dimension collapse, exact cell membership, empty
  reuse and both operand orders. The original provisional
  failure is now a strict, approximate, strict sequence.
  Refusal and retry also cover both projected integer rings.

**Evidence.** The final storage counts supersede earlier runs.

- Passed 243 all-feature csgrs tests, seven doctests, 127
  reduced-feature integration tests, 14 FFI library tests and
  two ABI allocation tests. The integer cut in `readme.md`
  compiled and ran. Passed 39 C, C++ and Python programs,
  17 Go tests, 49 Node cases, the extended geometry script
  and TypeScript checks.
- Passed the all-feature all-target workspace check, focused
  Clippy with warnings denied, formatting and patch checks.
  Cargo still warns about the two documentation-only dependencies
  during normal builds. Full CI was waived.
- Checked csgrs default, all features and WASM alone, plus
  default FFI Rustdoc. Across both HTML views and the private
  inventories this covered 4,680 page visits, 1,566 fields,
  3,117 derived methods and 592 associated types. Checked
  all 72 generated region entry points in both views and
  matched 259 documented tests across eight expanded roots
  against binary registrations.
- Scanned 3,565 Rust files. All 1,285 block-local items and
  103,113 of 104,944 parsed declarations had literal docs.
  Resolved 1,828 inner module docs and three included READMEs.
  Verified 115 integration digests and 14 interval tests.
  Preserved external and historical inventory records. The
  repository-wide semantic review remains open.

**Limits.** Certified local decisions do not guarantee that
a sampled export represents the original exact source. Scalar
internals, ABI boxes and diagnostic formatting can still
allocate outside these checked tables. No total resource bound
or performance comparison is claimed. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No upstream
rerun or new CORE finding.

Local evidence branch `rustdoc-scalar-booleans-20261229` at
`5739dd7d464b0f06b910fcaa23b5fdebe18b2622` retains `docs/evidence/2026-12-29-scalar-booleans`
(100 files, 356,246 bytes, digest `a1ed8a505dd42f7899112e4831fce038a42a94fba06c548bb1af424299678287`).

## Native and WebAssembly shape receipts (29 December 2026)

**Parent witness and domain.** At `b448123f3` the new
`tests/curve_constructor_failures.rs` square regression failed
to compile. The short constructor accepted no policy and
returned a bare region. A separate policy-taking call required
native scalars. P5–P6, P8–P9, P17–P20, P25–P26 and P30 apply
to scalar import, ring admission, generated polygonal outlines,
empty results and subsequent use. The [migration guide](../MIGRATIONS.md#carry-native-shape-receipts-into-the-next-operation-2026-12-29)
covers the source and binding changes.

**Review.** Checked the changed declarations and their uses in
52 Rust files. Existing reviews outside these passages retain
their own scope.

- In `src/curve/native.rs` and `src/curve/mod.rs` consolidated
  17 pairs of constructors. Each now takes a final policy and
  returns the region and its local decision certainty together.
  Checked exact input order, validation before empty shortcuts,
  native ring cache reuse, shoulder equality, tangent endpoints,
  sample extrema, full turns, power domains and straight closing
  edges. `polygon_points` passes its selected policy through
  the checked coordinate table into `polygon`.
- Followed import and receipt handling in `src/session.rs`,
  `src/adapter/curve.rs`, `src/io/gerber.rs` and `src/solid.rs`.
  Checked all ten changed constructors in `src/wasm/curve_js.rs`
  with generated clients. The [JS guide](../../bindings/js/WASM.md)
  explains the policy flag and consuming result handle. Checked
  strict extraction in the FFI fixture and Hypercircuit's
  `crates/hypercircuit/src/drc.rs` boundary handoff.
- Reviewed affected Hypercircuit, HyperDRC, example, benchmark,
  fuzz and integration calls, including negative cases and
  existing policy loops. The catalog checks every successful
  strict construction and retains the cubic area and B-spline
  degree witnesses. The evidence patch identifies each passage.
  The source inventory reconciled 103,097 literal declarations,
  1,828 inner docs and three included READMEs. All 1,285 block
  locals and 115 integration digests passed. Refreshed eight
  interval candidates without changing historical review rows.

**Checks.** Under strict, approximate and strict policy in order,
the undecided width fails, produces a qualified empty region,
then fails again. A strict union with empty retains the middle
receipt. In separate cold threads the 17 paired constructors
gave identical native SVG bytes, local receipts and dispatch
rows on the 34 completed parent and edited fixtures.
These fixtures exercise certified successes under both policies.

- Passed 436 all-feature library and integration tests, seven
  doctests, two successive-operation checks, eight atlas tests
  and 138 focused cases with tracing. Passed 576 optimized
  revolution rows and 31 other profile sweep tests. Both
  README examples and 62 fixed catalog inputs passed.
- Passed 227 Hypercircuit tests, 61 selected HyperDRC tests,
  16 FFI tests, 39 C/C++ programs, Python and Go clients,
  TypeScript checks and real Node bindings. The generated
  shape callers checked both policies and certified collapse.
- Passed workspace all-target all-feature checking, affected
  Clippy with warnings denied, formatting and isolated checks
  of the composed harness and four fuzz drivers. Cargo flags
  two documentation macros as unused during ordinary builds.
  Both run under `cfg(doc)`. Checked 13,337 rendered pages
  across eight library configurations. Building the locked
  Clap docs first resolved 17 initially unlinked HyperDRC
  methods. Checked 44 additional JSON and expansion roots
  and matched 3,196 documented test registrations across
  31 targets. Counts include repeated views. The owner waived
  the full workflow matrix.

**Limits.** The separate OpenSCAD worker lacks sibling sources
in this checkout. With temporary openscad-rs `c0d92e6ea` and
SynapsCAD `a63c4c95f`, adjusted sibling paths and Hyperlimit
version, the evaluator failed to compile with 39 API errors.
None of the three inspected SynapsCAD branch tips supplied
the required `PartEvidence` and `ShapeFailure` in the compiler.
All 13 isolated SVG and OBJ controls from
`scripts/openscad-corpus/src/main.rs` passed, including the
reflected hole. Full evaluator integration remains unverified.
No sampling fidelity, total allocation bound, speed comparison
or repository-wide semantic closure is claimed. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 40 failures and four controls. No new
CORE finding or upstream rerun.

Local evidence branch `rustdoc-planar-shapes-20261229` at
`769edf7c50ccf6627147caaea40ecb9a55c734c6` retains `docs/evidence/2026-12-29-planar-shapes`
(145 files, 737,851 bytes, digest `dcf4e686e80c77ec28049e774c221360ed6d6473a2398ad055d84102a36c8b50`).

## Hilbert clipping, text and planar metaballs (30 December 2026)

**Parent witness and domain.** At `e7f70d7d9` the qualified
empty square regression in `tests/hilbert_trimming.rs` could
not compile. The short clipping names took no policy and
returned bare vectors. P5–P6, P8–P9, P17–P20, P25–P26 and
P30 apply to scalar import, selected trim evidence, glyph
construction, sampled contours, inherited certainty and typed
failures. The [migration guide](../MIGRATIONS.md#keep-clipping-text-and-planar-field-receipts-2026-12-30)
covers all five source changes.

**Review.** Reviewed the affected declarations, tests and
callers in 15 Rust files. The archived patch identifies each
passage. Other code retains its previous review scope.

- In `src/curve/native.rs` and `src/curve/mod.rs`, each of
  `hilbert_paths`, `hilbert_strings`, `truetype_text`,
  `hershey_strings` and `metaballs` now takes a final
  `GeometryContext` and returns a decision receipt with its
  geometry. Checked scalar conversion order, bounds, retained
  parameters and contacts, string endpoint requirements,
  exact promotion of parser outputs, stroke reflection and
  whitespace advances. Checked the strict dimension label
  caller in `src/parts/dimension.rs` and selected text policy
  in `crates/hypercircuit/src/materialize.rs`.
- In `src/curve/metaballs.rs` reused the checked table
  reservation from `src/solid.rs`. Reviewed normalized samples,
  exact grid positions and indexed errors. Hypersdf validates
  and samples strictly. The chosen policy covers extraction.
  Certainty for the adopted chords gives no continuous field
  error bound.
- Checked certified extraction in `examples/perf_atlas.rs`,
  `examples/readme_renders.rs`, `benchmarks/rust/feature_pipeline.rs`
  and `benchmarks/rust/profile_primitives.rs`. Reviewed invalid
  scalar precedence in `tests/text_contracts.rs`, grid validation
  and policy retry in `tests/bounds_failures.rs` and both views
  of qualified empty clipping. A strict child succeeds locally
  but neither combined result permits certified extraction.
- In `tests/storage_failures.rs`, refused the Hilbert line
  reservation and each of four field tables separately and
  required successful retries. The first draft expected capacity
  exhaustion on allocation refusal. Corrected the assertion to
  `ResourceUnavailable` after checking `src/errors.rs`.
  In `tests/curve_metaball_failures.rs` pinned the 25 by 25 ring
  to 76 outer fragments and 12 around one hole. Independent
  rational enclosures decide all 625 signs with no ambiguous
  diagonal. The nine central exterior nodes are separated from
  the 432 exterior nodes touching the outer component by 184
  interior nodes. Retained both original resolutions in
  `tests/curve_metaball_workloads.rs`.

**Checks.** In fresh threads, one case per constructor under
each policy matched parent SVG bytes, local receipts and
dispatch counts. Ran the README clipping example. Passed 277
all-feature csgrs tests including doctests, 147 reduced-feature
tests and 14 release metaball tests. Superseded two earlier
debug runs after the ring assertions changed. Both final debug
runs left that case to release. Reran the bounds and clipping
targets in both profiles after their final edits. Passed 166
Hypercircuit library tests, three materialization tests and
the fabrication test for pad and artwork intent.

- Passed formatting, all-feature all-target workspace checking
  and focused Clippy with warnings denied. Cargo reports two
  unused dependencies for documentation macros under ordinary
  compilation. Checked default and all-feature public and
  private HTML and JSON for both libraries. Counts across views
  include 6,283 linked pages, 7,397 fields, 10,261 derived
  methods and 296 associated types. Checked 15 development
  roots and matched all 483 documented registrations across
  12 executables.
- Reconciled 103,094 literal declarations, 1,828 inner docs
  and three README inclusions. Checked all 1,285 block locals,
  115 integration digests and 14 interval inventory tests.
  Refreshed the local candidates and preserved historical
  decisions and both unavailable Alumina sibling inventories.

**Limits.** No total memory or work bound, performance comparison,
continuous contour guarantee or full semantic audit is inferred.
The owner waived the full workflow matrix. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 40 failures and four controls. No new
CORE finding or upstream rerun.

Local evidence branch `rustdoc-clip-text-20261230` at
`9266928012d568742c0a60be3f391b643d8b6768` retains `docs/evidence/2026-12-30-clip-text`
(84 files, 396,822 bytes, digest `c877a072c763bf982e75a537874c4351a0b81fb35950b85b9e0dc5d8d59389cb`).

## Raster tracing and cell ownership (30 December 2026)

**Parent witness and domain.** On `8e4c71056` a one-pixel
image aborted the test process when the allocator refused
the first 64-byte edge buffer. The public corner-contact
witness also failed to compile. The old constructor dropped
trace counts and accepted no context. P5–P6, P8–P9, P19–P20,
P25–P26, P30 and P35–P36 apply to an already decoded
grayscale raster, an inclusive byte threshold, closed unit
cells and subsequent native operations. The [migration guide](../MIGRATIONS.md#keep-raster-trace-counts-and-certainty-2026-12-30)
covers callers and failure handling.

**Review.** Reviewed the raster module and affected passages
in its callers, diagnostics and tests. Other passages retain
their prior review scope.

- `src/curve/image.rs` owns the single constructor and trace
  report. `src/curve/mod.rs` exports both. Removed the wrapper
  in `src/curve/native.rs`. Choose policy once and return the
  trace with its local certainty. Counts concern the selected
  cells, unit edges and walks before regularization. Width
  zero no longer visits each empty row. Hypercurve still owns
  line validity, area and filled-region admission.
- A checked index sorted by origin then emitter position
  preserves seed and tie order without per-corner tree nodes.
  Keep only turns in one reusable buffer. Exposed unit edges
  cannot reverse, and a straight join at closure removes the
  redundant seed. Checked workspace and segment growth use
  `src/solid.rs`. Checked Cartesian owners retain their cause.
  In `src/errors.rs` kept open-corner coordinates and separated
  zero area, unavailable area and undecided orientation.
- Reviewed the two strict extractions in
  `benchmarks/rust/feature_pipeline.rs` and
  `examples/readme_renders.rs`. The isolated consumer in
  `benchmarks/size-harness/src/bin/raster.rs` combines the
  trace and bounds receipts before certified extraction.
- In `tests/storage_failures.rs` refused the five workspace
  requests preceding the first point and all eight directed
  endpoint owners for one pixel under both policies. Verified
  typed failure and successful retry. The rectangle unit test
  now checks four final segments as well as ten exposed edges.
  In `tests/raster_cells.rs` reviewed every declaration. For
  each of 512 selections under both policies, cancel opposite
  cell edges independently and compare each directed unit edge
  with the expanded straight boundaries. Also checked a pinched
  ring through difference, an island within a hole, extreme
  empty dimensions and zero threshold.

**Rejected change.** Sharing consecutive endpoint owners
changed exact SVG bytes and dispatch counts on all 1,022
nonempty cases. The single-cell regression saw 47 one
constructions instead of 51. Restoring independent owners
with fallible allocation matched all 1,024 original graphs and
dispatch vectors in fresh threads with certified decisions.

**Checks.** Passed 222 csgrs all-feature tests including seven
doctests, 89 reduced-feature tests, the README example and
the original 64 by 64 feature benchmark in development mode.
Built the rendering example and the isolated release consumer.
Checked the consumer for WASM and ran its native Clippy.
Passed formatting, all-target all-feature workspace checking
and focused Clippy with warnings denied. Cargo still flags two
documentation macro dependencies outside documentation builds.
[Allocation and size measurements](feature-tradeoffs.md#raster-trace-receipts-and-checked-workspaces-30-december-2026)
include a 16 KiB smaller peak requested-byte increase on the
32 by 32 harness and a 16,552-byte larger native development
artifact. Timing ranges overlap.

- The initial JSON audit caught missing documentation on both
  named exports. After documenting them, checked 2,792 linked
  pages, 1,050 fields, 1,842 derived methods and 296 associated
  types across default and all-feature public and private views.
  Verified the README signature and report methods. Checked
  seven development roots and all 215 registered tests in
  four executables against their stable expansions.
- Reconciled 103,094 literal declarations, 1,828 inner docs,
  three README inclusions, 1,285 block locals and 115 integration
  digests. Refreshed three interval candidates and passed 14
  inventory tests. Two unavailable Alumina sibling inventories
  retain their earlier records. The scope check caught a stale
  tradeoff review digest after recording the measurements.
  Rechecked the figures and refreshed the digest.

**Limits.** Exactness applies to the cells. Native arrangement
work and scalar allocations remain outside a total resource
bound. File references and item counts do not prove complete
semantic review. The owner waived the full workflow matrix. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 40 failures and four controls. No new
CORE finding or upstream rerun.

Local evidence branch `rustdoc-raster-20261230` at
`2b8eb4b68a95946b12b5e0bec5aa9e59c30e963b` retains `docs/evidence/2026-12-30-raster`
(108 files, 824,362 bytes, digest `78a7d859e63be51348b45863596967c486fa7aac6c6548e1f058e5ab753e7e51`).

## Profile storage and sweep handles (30 December 2026)

**Witnesses and scope.** On `1bceba6d0` the exact ring import
missed a requested point-owner refusal. Under a 64 MiB WASM
linear memory ceiling a dense ring with 1,048,576 rows and
a sweep with 4,194,304 handles trapped. JavaScript import
silently dropped a third ordinate. A throwing field and an
invalid handle escaped as ordinary host errors. P5–P6, P8–P9,
P19–P20 and P30 apply to construction, finite projection,
storage failures and subsequent modeling. See the
[caller migration](../MIGRATIONS.md#project-planar-profiles-and-sweep-point-handles-2026-12-30).

**Review.** Reviewed the affected declarations, bodies,
exports, callers and regression witnesses in these files.
This entry leaves unrelated passages at their previous
review status.

- `benchmarks/rust/feature_pipeline.rs`
- `crates/hypercircuit/src/materialize.rs`
- `crates/hypercurve/src/finite_projection_chart_tests.rs`
- `crates/hypercurve/src/reconstruct.rs`
- `crates/hyperdrc/src/region/projection.rs`
- `examples/extrude.rs`
- `examples/perf_atlas.rs`
- `examples/readme_renders.rs`
- `fuzz/fuzz_targets/fuzz_curve_extrude_revolve_sweep.rs`
- `fuzz/fuzz_targets/support/curve_profiles.rs`
- `src/adapter/curve.rs`
- `src/curve/mod.rs`
- `src/curve/native.rs`
- `src/wasm/curve_js.rs`
- `tests/adapter_curve_failures.rs`
- `tests/adversarial_extrusions.rs`
- `tests/exact_profile_sweeps.rs`
- `tests/mixed_modeling_profiles.rs`
- `tests/storage_failures.rs`
- `tests/sweep_frames.rs`

- Hypercurve now acquires each open chord endpoint and each
  retained closed vertex through fallible Cartesian storage.
  Preserve independent endpoint owners. Only the finite open
  import skips zero-length lines. Exact rings remove one
  repeated closing row and reject other known zero edges.
  Refuse every owner of a triangle or two-edge path, then
  verify directed edges and exact area on retry. A refusal
  during hole construction blocks the whole profile. Retry
  recovers one hole and area 22 under both policies.
- Migrated callers to `curve::finite_profiles` and `curve::sweep`
  without aliases. The adapter keeps its outcome through
  scalar conversion. Strict callers require certification.
  Finite projection retains native grouping, samples curves
  and converts line vertices too. Sweep validates its path
  before empty-region handling and joins sections with
  triangle bands. Neither a receipt nor paired edges prove
  embedding or fidelity to a prior analytic source.
- Read JS profile arrays into checked tables and other
  iterables incrementally. Require exactly two finite
  binary64 coordinates. Adopt each ring as a new polygon.
  Retain the policy across contours and final ownership.
  Export independent JS arrays. The generated declarations
  describe input and output records. The Rust WASM sweep
  takes the JS array directly, reserves before transfer,
  then consumes live handles in order. The first candidate
  leaked an error on a throwing proxy length. The final
  code reads lengths through Reflect and validates the
  count before conversion. See the [binding guide](../../bindings/js/WASM.md#profiles-and-sweep-handles)
  and [linked sizes](feature-tradeoffs.md#checked-profile-and-sweep-import-30-december-2026).
- The projection dispatch test also failed on the unedited
  parent. In both policies, cold and warm, rational endpoint
  checks displaced exactly 50 squared distances. Bypassing
  just that shortcut in an isolated parent restored the
  original 60 product sums. Assert 50 direct, 10 product
  sums and the original combined 60 with the original
  divisions, orientation, sign and geometry assertions.
  Production dispatch is unchanged.

**Checks.** Workspace all-feature all-target check, targeted
Clippy including wasm32, isolated fuzz driver checks and
formatting passed. Cargo still warns about the two
documentation dependencies on the parent and candidate.

- Passed 75 Hypercurve tests, 111 root unit tests, six
  integration targets (116 tests), eight atlas tests,
  seven doctests, 166 Hypercircuit unit and three materialization
  tests, and 60 HyperDRC cases. The release profile target
  passed 31 other tests and every one of 576 matrix rows.
- Generated Node and TypeScript checks passed, including
  dense and sparse refusals, retry, proxy lengths, prefix
  ownership, XY traversal, hole membership and a subsequent
  sweep. Compared the same parent and candidate probes.
- Checked default and all-feature public and private views
  of csgrs, Hypercurve, Hypercircuit and HyperDRC plus the
  csgrs wasm feature on the host. Across those builds checked
  21,877 pages, 17,583 fields, 19,968 derived methods
  and 592 associated types. Reviewed 21 development
  expansions and inventories. Rebuilt the formatted sweep
  target after the first comparison detected stale lines.
  Matched 6,671 documented registrations in 13 executables.
- Reconciled 103,095 literal declarations, 1,828 inner docs,
  three README inclusions, 1,285 block locals and 115 integration
  digests. Updated four interval candidate locations and
  passed 14 inventory tests. Two unavailable Alumina sibling
  inventories retain their prior records.

**Limits.** Host allocation, iterator work and scalar storage
remain outside the checked table reservations. The owner
waived the full workflow matrix. Item coverage cannot establish
repository-wide semantic review. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 40 failures and four controls. No new
CORE finding or upstream rerun.

Local evidence branch `rustdoc-profile-storage-20261230` at
`48e2b18660333845c52de6a5bcc4d6a953279fae` retains `docs/evidence/2026-12-30-profile-storage`
(123 files, 545,952 bytes, digest `bab94dcf573b557650c9bc5df92dae845d74bd9e2f3e98df46f6af48b8932330`).

## Indexed mesh arrays and planar triangulation (30 December 2026)

**Parent witnesses.** On `74455a200` the generated JS binding
silently admitted a fractional triangle index, a wrapped index
of 2^32 and coerced coordinates. A shadowed length omitted a
vertex and a detached buffer leaked a TypeError. At 64 MiB of
WASM linear memory, 1,048,576 point rows, 8,388,608 triangle rows
and 3,145,728 triangle rows each trapped in a fresh process.
P5–P6, P8–P9, P19–P20 and P30 govern raw coordinate adoption,
native triangulation, projection, certainty and failure.

**Reviewed scope.** Reviewed the new array module throughout,
and affected bodies, declarations, exports and consumers in
the remaining paths. Other passages retain their prior scope.

- `benchmarks/rust/feature_pipeline.rs`
- `examples/basic2d_shapes_and_offsetting.rs`
- `examples/perf_atlas.rs`
- `fuzz/fuzz_targets/fuzz_curve_polygon_triangulate.rs`
- `fuzz/fuzz_targets/fuzz_curve_shape_catalog.rs`
- `fuzz/fuzz_targets/fuzz_gerber_import.rs`
- `fuzz/fuzz_targets/fuzz_svg_import.rs`
- `src/curve/mod.rs`
- `src/curve/native.rs`
- `src/wasm/arrays.rs`
- `src/wasm/curve_js.rs`
- `src/wasm/mesh_js.rs`
- `src/wasm/mod.rs`
- `tests/curve_constructor_failures.rs`
- `tests/exact_linear_modeling.rs`
- `tests/mixed_modeling_profiles.rs`

- Migrated all current callers to `curve::triangulate`.
  The flat surface retains operation certainty and mesh
  construction history. Nonlinear profiles can require
  sampling. Strict consumers in the pipeline and example
  require certification. The example also uses strict
  ring and keyhole Booleans. Its principal-policy offsets
  and final STL files supply no independent history.
- Import through intrinsic typed view checks, including
  cross-realm subarrays. Inspect both table shapes and
  reserve both native vectors before conversion. Promote
  finite binary64 coordinates exactly. Reject indices
  outside the current position count. The mesh starts with
  untracked history. This permits open or degenerate faces.
  See the [caller migration](../MIGRATIONS.md#triangulate-profiles-and-exchange-indexed-arrays-2026-12-30).
- Check native triple counts, byte sizes, allocations and
  index ranges before publishing the requested channels.
  Single-channel readers no longer produce every array.
  Spatial normals combine projected unit directions with
  equal face weights. Proved zero directions contribute
  nothing. Propagate scalar and index failures. Planar rows
  use +Z. Native receipts precede projection. Coordinates
  can round or become NaN. See [display semantics](../../bindings/js/WASM.md#indexed-mesh-arrays)
  and [measured tradeoffs](feature-tradeoffs.md#checked-indexed-mesh-arrays-30-december-2026).
  Checked ordered rows and unit normals independently before
  comparing the three channel digests on a 512-vertex fan.
  Import was slower on this fixture.

**Remaining storage failure.** The two largest probes now
throw `resource_unavailable` and permit retry. The 3,145,728-face
probe still traps after the row buffers fit. In separate native
processes refusing a second allocation for 31 positions
(4,480 bytes) or 79 triangles (1,912 bytes) aborted the
unchanged Hypermesh constructor. In an isolated prototype
shared vectors adopted both allocations and passed 18
fact-identity tests after slice and fixture corrections.
The prototype is archived separately. It requires caller,
retained-capacity, performance and lifetime checks before
admission. Scalar internals, host allocations and final
mesh ownership remain outside the checked reservations.

**Checks.** Passed workspace all-feature all-target checking,
targeted Clippy including wasm32 and four isolated fuzz
drivers, formatting, 114 root unit tests, 34 integration
tests, eight atlas tests and seven doctests. Ran the strict
example to six binary STL outputs. Generated bindings passed
55 Node tests plus standalone scripts and TypeScript checks.
The parent and candidate report the same two unused
documentation dependencies.

- Checked 3,957 linked pages,
  1,440 fields, 2,914 derived methods
  and 592 associated types across
  default, all-feature and wasm public and private host builds.
  Checked 14 development inventories and expansions and
  156 documented registrations across six executables.
- Reconciled 103,109 literal declarations, 1,829 inner docs,
  three README inclusions, 1,285 block locals and 115
  integration digests. Passed 14 interval inventory tests.
  Local candidates were unchanged. Two unavailable Alumina
  siblings retain their earlier records.

The owner waived the full workflow matrix. These counts
cannot establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-mesh-arrays-20261230` at
`a1b33d0536e011eda56d6ea7600ad38ba95d0feb` retains `docs/evidence/2026-12-30-mesh-arrays`
(109 files, 396,812 bytes, digest `96d9d2b04c784994352126ca2fbde70bf5898adb9ef7694bdb18b8ec88b180c2`).

## Shared mesh rows (30 December 2026)

**Failure and ownership.** At `ffcebfc5d`, publishing 31 positions or
79 triangles into a second bulk allocation aborted when the allocator
refused 4,480 or 1,912 bytes respectively. Under 64 MiB of WASM memory
a valid raw table of 3,145,728 repeated faces fit the checked reservation
and trapped while moving into shared storage. P4–P6, P9–P10, P19–P21,
P30 and P35–P36 apply to native mesh ownership, cache keys, Boolean
publication and downstream consumers. These repeated faces carry no
closed-surface claim.

Hypermesh now adopts exact-capacity vectors as boxed rows with separate
shared headers. Each empty borrow retains the address of its own owner.
A weak identity can detach without moving the payload. Cache reuse still
requires the owner, even at the same row address. New fixtures refuse
the old copies, exchange empty views, check weak detachment against warm
bounds and verify that two Boolean results keep the input allocation.
The WASM regression checks both refused exports, reuses the handle and
retries after release. See [caller updates](../MIGRATIONS.md#share-indexed-mesh-rows-2026-12-30).
Excess capacity, shared headers, scalar storage, construction facts and
host arrays can still require unchecked allocations.

**Review scope.** Reviewed the complete new row module and new tests.
Reviewed the changed construction, borrow, fact retention, cache key,
public type, slice access and mutation sites in the remaining files
and the affected import and export contracts. Unchanged passages retain
their earlier review scope.

- `crates/hypermesh/fuzz/fuzz_targets/boolean_hyperreal_representations.rs`
- `crates/hypermesh/src/lib.rs`
- `crates/hypermesh/src/mesh.rs`
- `crates/hypermesh/src/mesh/concatenation.rs`
- `crates/hypermesh/src/mesh/fact_identity_tests.rs`
- `crates/hypermesh/src/mesh/rows.rs`
- `crates/hypermesh/src/output.rs`
- `crates/hypermesh/src/polygon.rs`
- `crates/hypermesh/src/surface_arrangement.rs`
- `crates/hyperphysics/src/mass.rs`
- `crates/hyperphysics/tests/mass_cache.rs`
- `src/adapter/mesh.rs`
- `src/io/gltf.rs`
- `src/io/ply.rs`
- `src/io/stl.rs`
- `src/solid/cache/storage.rs`
- `src/wasm/arrays.rs`
- `src/wasm/mesh_js.rs`
- `tests/amf_projection_contracts.rs`
- `tests/bounds_failures.rs`
- `tests/containment_inputs.rs`
- `tests/empty_composition.rs`
- `tests/export_projection_contracts.rs`
- `tests/gltf_empty_composition.rs`
- `tests/interchange_failures.rs`
- `tests/ply_projection_contracts.rs`
- `tests/slice_projection_contract.rs`
- `tests/storage_failures.rs`
- `tests/transform_failures.rs`

**Evidence.** Under both policies the overlapping-cube single union
and four-root program matched their parent geometry, sources, evidence,
certainty and recorded dispatch, including 132 candidate intersections
each. Three display channel digests matched. All 64 successive steps
per run matched their recorded outcome, manifold and complexity fields.
The pinned cube union conversion estimates were 370–372 ns before and
354–356 ns after. Longer chain timings overlapped. See the
[allocation and size tradeoffs](feature-tradeoffs.md#shared-mesh-rows-30-december-2026).
Native requested heap includes one boxed mesh and releases every tracked
byte at the end of each measured lifetime. Inline mesh and cold facts
each shrank by 16 bytes on this host. These probes do not bound total
allocator, stack or process memory.

**Checks.** Workspace all-feature all-target checking, affected Clippy
including WASM, both fuzz manifests, formatting and diff checks passed.
Cargo emitted two existing optional dependency warnings. Passed 785
registered and documented native tests, nine doctests, 39 FFI programs,
55 Node tests, separate refusal and certainty scripts and TypeScript
checks. The initial compile checks caught missed slice callers, fixed
before the successful runs.

Across 14 private and public host views for csgrs, Hypermesh and
Hyperphysics, checked 5,976 linked pages, 3,218 fields, 5,181 derived
methods and 592 associated types. Inspected the rendered row API and
checked 26 development expansions and JSON inventories. The source scan
found 103,120 literal declarations out of 104,953. The rest resolve to
1,830 inner module docs and three README inclusions. All 1,285 local
declarations and 115 integration digests passed. Fourteen interval
tests passed. Updated the local inventory and retained existing external
records for the two unavailable Alumina siblings.

The owner waived the full workflow matrix. These counts
cannot establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-mesh-ownership-20261230` at
`acc295f892cef30c237fc03795e890cf9d0809d8` retains `docs/evidence/2026-12-30-mesh-ownership`
(184 files, 788,472 bytes, digest `c39949d18dcc735c505bf49ea8fbd9db5db524b1f6a321fce8c1bd384015119f`).

## PCB profile storage (30 December 2026)

**Parent witnesses.** On `d89433ce4`, isolated refusals of the
centerline, direction, promoted vertex, swept joint and placed polygon
buffers aborted five processes. The binary64 outline reservation
returned text. A failed courtyard union also lost its typed cause,
and a rejected body could be reported as an empty envelope. P5–P6,
P8–P10, P19–P20, P30 and P35–P36 apply to this Hypercircuit adapter
and its Gerber and DRC consumers.

Keepouts and placed polygons now prepare exact coordinate pairs once
and require certified polygon admission. Check all courtyard profiles
before a strict union. A partial set cannot become the envelope. A
usable body leaves the failed courtyard visible. See the
[handoff guidance](../../crates/hypercircuit/docs/manufacturing-release.md#readiness-evidence).

Projected routes check the centerline, subdivision stack, endpoints,
directions and promoted outline. One fallback table serves the rectangles
and sixteen-sided joints. A storage failure cannot select a geometric
retry. The typed error retains the table and its reservation cause.
Scalar storage, diagnostic strings, receipt and report tables still have
unchecked costs. The projection describes adopted binary64 geometry
and gives no global bound relative to the source.

**Review scope.** Reviewed the new storage fixtures throughout and the
changed declarations, tests, allocation paths and error consumers in
the other files. Unchanged passages retain their earlier review scope.

- `crates/hypercircuit/src/drc.rs`
- `crates/hypercircuit/src/fabrication.rs`
- `crates/hypercircuit/src/lib.rs`
- `crates/hypercircuit/src/materialize.rs`
- `crates/hypercircuit/src/materialize/projection.rs`
- `crates/hypercircuit/src/materialize/storage_tests.rs`

**Evidence.** Refusal, overflow, cancellation and retry fixtures cover
both policies for the projected stroke and quarter turn. A 38-row
outline merges into 26 edges with both axial tips. The former binary64
layout now reaches a separate native region reservation. Denial there
retains the construction blocker. The Gerber fixture issues no success
receipt on failure and emits one exact grid chord on retry. The curved
fabrication example passed its CAM round trip with three files and two
cubic projections. Paired builds matched ordered exact straight-edge
boundary starts, certification and recorded dispatch on every probe.
See [allocation and timing measurements](feature-tradeoffs.md#pcb-profile-storage-30-december-2026).

Passed 175 unit tests, 53 integration tests and one doctest. Matched
all 228 registrations against expanded documentation. Six storage tests
also passed with geometry alone. Checked Clippy for all targets with all
features and for library and tests with geometry alone. Eight default,
geometry, DRC and all-feature public and private views checked
7,860 linked pages, 14,264 fields and 17,386 derived methods.
Checked five development inventories and expansions. The source scan
found 103,141 of 104,976 literal declarations. The remaining entries
resolve to 1,832 inner module docs and three README inclusions. All
1,285 locals, 115 integration digests, 14 interval tests and formatting
passed. Preserved the two unavailable external Alumina inventories.

The owner waived the full workflow matrix. These counts
cannot establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-circuit-points-20261230` at
`a3e94885bf61cc5f9a36e22f3dcd6cc9a9968086` retains `docs/evidence/2026-12-30-circuit-points`
(115 files, 404,313 bytes, digest `c3e9c054c6302aef79bf81c0d31374f3837fa9fbc19c75515cb83918a8d17957`).

## ABI ownership and guarded display rounding (30 December 2026)

**Parent witnesses.** On `b2086e5c3` the Rust client could not call
`csgrs_curve_region_f64_square` because the public signature exposed
a private associated type. Seven forced owner allocation failures
and two adapter table refusals aborted separate processes. With
a unit cube, null destinations returned a pointer error after
constructing indexed or graphics output. The allocation probe saw
24 and 216 additional live scalar-sized allocations respectively.
The mesh and region adapters, C publication boundary and primitive
views are covered by P5–P6, P9, P19–P20, P30 and P35–P36.

**Ownership.** Borrow writable slots as potentially uninitialized storage.
Validate mesh destinations before acquiring output owners. Reserve
host and ABI tables, keep incomplete coordinate groups boxed and
let the pending table release completed rows on failure or unwind.
Only completed descriptors transfer ownership. The message writer
checks each escaped fragment and uses static fallback text if refused.
Refusing the message buffer preserves the original status.
Generated signatures now name concrete layouts. The matrix reader
imports all sixteen coefficients in row order without dynamic tables.
Shared graphics rows adopt their vectors. See the
[caller changes](../MIGRATIONS.md#consume-mesh-rows-and-checked-abi-exports-2026-12-30).

Scalar internals, cache entries, shared headers, nested formatters
and geometry algorithms can still allocate without recovery. Neither
the staged output nor successful local certification proves source
fidelity. All exported region profiles still pass through binary64.

**Projection.** The original and adapter-only builds both failed
the full sphere comparison. One normal gave 0.9637554084744295 and
0.9637554084744294 through different paths. A single approximation
at the destination grid need not round to the nearest neighbor.
Borrowed generic projections now share the owned guard schedule.
Directed MPFR enclosures resolved both formats for the sines of
integers 1 through 128. Fresh binary32 first failed at 5 before the
fix. The regression exercises both conversion orders and finer
prior refinement. Both sphere precisions agreed across all 48,384
corners in two final runs. The unresolved even-neighbor choice,
symbolic shortcuts and interrupted evaluation still limit the
lossy contract. Use the proved rounding path when required.

**Review scope.** Reviewed the new ABI modules throughout and the
changed declarations, expansions, callers and regression fixtures
in the remaining files. The numeric catalog now distinguishes
checked word filters and shared radical normalization from GMP
operations. The independent integer tests exercise cancellation,
overflow and declined coefficients. The 3-4-5 vector and zero
vector check exact normalization and rejection. Unchanged sections
retain their earlier review scope.

- `benchmarks/rust/adapter_graphics_export.rs`
- `crates/csgrs-ffi/src/diagnostic.rs`
- `crates/csgrs-ffi/src/lib.rs`
- `crates/csgrs-ffi/src/publication.rs`
- `crates/csgrs-ffi/src/publication_tests.rs`
- `crates/csgrs-ffi/tests/region_storage.rs`
- `crates/hyperreal/src/real/convert.rs`
- `crates/hyperreal/tests/gmp_api_coverage.rs`
- `src/adapter/curve.rs`
- `src/adapter/mesh.rs`
- `src/adapter/mod.rs`
- `tests/native_boundary_failures.rs`
- `tests/storage_failures.rs`

**Validation.** All nine ABI probes returned the expected status
and left the scalar-layout allocation count unchanged. These counts
exclude reallocations and are specific to the fixture. Tests cover
unchanged slots, rollback, retried exports and caller release.
All 176 C symbols matched. Checked the public and private Rust
declarations, a linked Rust client, 39 C, C++ and Python programs
and nine Go tests. See [costs and limitations](feature-tradeoffs.md#abi-ownership-and-guarded-display-rounding-30-december-2026).

Passed 21 ABI tests, 219 modeling tests, 55 doctests and 160
conversion checks across four configurations. The all-feature Hyperreal run
had one failure in the original GMP catalog. The corrected target
passed all 14 tests. Counting that replacement once gives 1,672
passes and four ignored high-memory tests across the library, CLI
and 69 integration targets.
Workspace checking covered all targets and features. Clippy passed
with denied warnings for the changed crates and separately for the
ABI defaults. Cargo reported two manifest warnings for dependencies
used by `cfg(doc)`. Seven library configurations with both public
and private HTML and nine development inventories checked
6,833 pages, 4,175 fields, 4,275 derived methods and 296 associated
types. Matched 1,513 test registrations with expanded documentation.
The source inventory counted 103,167 literal declarations out of
105,006 and resolved 1,836 inner module docs and three README
inclusions. All 1,284 locals, 115 integration digests, 14 interval
tests and formatting passed. Retained the two unavailable external
Alumina inventories.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-abi-handles-20261230` at
`0e0215adc9cb672d4d6985c397d9108b7d5ee61f` retains `docs/evidence/2026-12-30-abi-handles`
(165 files, 3,004,889 bytes, digest `047198c692ddcb2eb177c3b30c8775662d767fc2f7d15d07a44e14162e9a1bc7`).

## Graphics cancellation and cache ownership (30 December 2026)

**Parent witnesses.** On `13ae9d284` an interrupted coordinate
`sin(9)` on a triangle parallel to the yz plane produced a successful
display mesh with x = 0. Clearing the flag returned the cached zero
again. A stateful custom adapter with binary64 output could reject a
value on its second call, yet the cache supplied the first success.
In separate processes, refusing either 32-byte shared header, the
16-byte erased box or 192-byte cache storage aborted the process.
These observations concern projection, evidence reuse, explicit failure
and bounded publication (P4–P6, P9–P10, P19–P20, P30, P35–P36).

**Reviewed paths.** Traced source identities, stop observation,
conversion, storage and caller behavior through the following changes.
Review in larger files covers the affected items and their consumers.

- `benchmarks/rust/adapter_graphics_export.rs`
- `crates/csgrs-ffi/src/lib.rs`
- `crates/csgrs-ffi/src/publication_tests.rs`
- `crates/hypermesh/src/gpu.rs`
- `crates/hypermesh/src/mesh/rows.rs`
- `crates/hyperreal/src/real/arithmetic/representation.rs`
- `crates/hyperreal/tests/gmp_api_coverage.rs`
- `src/adapter/mesh.rs`
- `src/adapter/mesh/graphics.rs`
- `src/adapter/scalar.rs`
- `src/errors.rs`
- `tests/native_boundary_failures.rs`
- `tests/storage_failures.rs`

**Cancellation.** Hyperreal exposes the current flag. Hypermesh checks
source coordinates around normal construction after validating indices.
A stop retains the triangle and scalar cause. Split and interleaved
float projections check each lane before and after conversion, keeping
the vertex and attribute distinct from nonfinite output. Float adapters
preserve the scalar cause. The C boundary leaves the slot untouched and
returns status 6 with a diagnostic. Tests include failure priority,
a stop during conversion and a cleared retry with x = 0.4121184852417566.
Observation is cooperative. A pulse between reads or a signal already
lost from a definition can escape observation. Float output remains lossy.

**Ownership and reuse.** The [caller migration](../MIGRATIONS.md#handle-interrupted-graphics-and-shared-rows-2026-12-30)
adopts checked shared headers for the two fixed graphics tables. Native
weak identity keys stay intact. Either 24-byte header refusal returned
a typed single-owner allocation error and allowed retry. The cache now
holds eight inline slots in insertion order. A hit needs both immutable
source identities and the built-in adapter. Custom adapters convert
each time. Even a clear attached position signal prevents retention.
Tests cover edits, eviction, repeated conversion and failed publication.
There is no bound on bytes per entry or recovery guarantee for arbitrary
nested scalar allocations or caller edits.

**Cost.** The [paired measurements](feature-tradeoffs.md#graphics-cancellation-and-cache-ownership-30-december-2026)
record faster hits, slower misses, one fewer allocation per miss,
larger thread-local storage and larger release artifacts. The sphere
benchmark checked equal displayed rows at both precisions. It cannot
certify source geometry.

**Checks.** Across nine harnesses 1,849 registered tests matched
documented expansions, 1,845 passed and four high-memory tests stayed
ignored. All 57 doctests passed. Release clients passed in Rust, 39
C/C++/Python programs and nine Go tests. All 176 symbols agreed with
both Rustdoc views. Workspace all-target all-feature checking and
targeted Clippy passed with two existing Cargo manifest warnings for
documentation dependencies. Ten configurations of the four affected
crates yielded 8,933 public and private pages with no broken local links,
6,376 field checks, 5,724 derived methods and 296 associated types,
including repeated configurations. The source inventory counted
103,200 literal docs among 105,040 declarations, 1,837 inner module docs
and three README inclusions. All 1,290 block locals, 115 integration
digests, 14 interval tests and formatting passed.

All six lockfiles add only the root edge to the existing triomphe
0.1.17. Locked metadata passed for the workspace, size harness and
fuzz manifest. Two Alumina manifests and the OpenSCAD corpus lack
local sibling dependencies. The inventory preserves external records.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-graphics-cache-20261230` at
`25711daae0201ca0fbd83c543ad154adfa7eceb8` retains `docs/evidence/2026-12-30-graphics-cache`
(223 files, 1,068,582 bytes, digest `f6d0d3cc4400409db456e93c112dc01a6544c1b5be3e321e5ed5e30aeea1b9a0`).

## Scalar projection and rounding stops (30 December 2026)

**Parent witnesses.** On `284e8f03e`, borrowed binary64 display of
`2^1023 * exp(-746)` and `2^-1075 * exp(709)` gave zero, while the
respective checked results were 9.332587370492159e-17 and
2.0302163951398385e-16. The same loss affected signed rational
powers of two and ten and a scaled exponential divided by pi.
A stop on sin(9) could yield a successful zero or a prior approximation
depending on warm state. Checked rounding reported exhaustion for an
asserted flag even when the precision schedule sufficed on retry.

**Review.** Traced primitive storage and publication, shared enclosure
search, the decimal renderers, failure markers and caller expectations
(P4–P6, P9–P10, P30, P35–P36). The paths below include the tests.
Review in larger files covers the affected items and their consumers.

- `crates/hypercircuit/src/materialize/projection.rs`
- `crates/hypercircuit/tests/autoroute.rs`
- `crates/hypercircuit/tests/preview.rs`
- `crates/hyperdrc/tests/diagnostic_formatting.rs`
- `crates/hyperreal/src/real/arithmetic/decimal.rs`
- `crates/hyperreal/src/real/arithmetic/representation.rs`
- `crates/hyperreal/src/real/arithmetic/scientific.rs`
- `crates/hyperreal/src/real/convert.rs`
- `crates/hyperreal/tests/checked_decimal.rs`
- `crates/hyperreal/tests/checked_scientific.rs`

**Projection.** If a scale, radicand or exponential leaves the normal
range during a shortcut, Hyperreal can evaluate the complete folded
expression before narrowing. Tests bracket scaled exponentials, powers
and pi factors with directed MPFR operations. Elementary inequalities
fix the expected subnormal bits of signed pi, e and sqrt(2) multiples.
Separate probes retained genuine underflow down to exponent −1,000,000,000.
The [measurements](feature-tradeoffs.md#scalar-projection-and-rounding-stops-30-december-2026)
include extra work and allocation for the rescued normal result.
Host arithmetic and the terminal guard-bit rule still offer no general
nearest-rounding proof. An unresolved sign can still yield positive zero.

**Cancellation.** The [migration](../MIGRATIONS.md#handle-interrupted-scalar-rounding-2026-12-30)
distinguishes a refused optional projection, a cancelled checked result
and a genuine search limit. Borrowed views poll before cache use and
after uncached work. Checked rounding validates requests first, uses
stored rationals directly and guards the remaining search with the
integer rounder's signal checks. A controlled stop inside the endpoint
callback covers both success and failure. Keep the flag set through
return. A pulse or a signal lost before attachment can escape observation.
Owned primitive conversions and ordinary formatting retain their separate
limitations. No total-work or allocation bound follows from the floor.

**Evidence.** Passed 1,322 Hyperreal tests including four high-memory
tests run individually, plus 324 executions across four cache builds.
The broader downstream selections passed 375 Hypercircuit and 582 root,
mesh and ABI tests, with changed callers rechecked. All 61 selected
doctests passed. The first debug DRC run entered release timing cases.
Stopped that harness after the worker exceeded its release limit. The
split run passed 2,459 debug unit tests, 64 integrations and all three
original performance tests in the workflow's release profile.

Workspace all-target all-feature checking and targeted Clippy passed,
with two existing Cargo warnings for documentation dependencies.
Eleven library configurations yielded 16,755 pages with no broken local
links. The inventories checked 27,040 fields including development views
and 25,560 derived methods across repeated configurations. All 1,565 registrations in the seven affected harnesses
matched documented expansions. The source inventory resolved 103,205
literal docs among 105,045 declarations, 1,837 inner module docs and
three README inclusions. All 1,290 block locals, 115 integration digests,
14 interval tests and formatting passed.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-scalar-stops-20261230` at
`3ebecb33da8eb8707c85301f731319649c5b3854` retains `docs/evidence/2026-12-30-scalar-stops`
(139 files, 822,737 bytes, digest `f898eb8ce870f90751b74ac282914ff09236590d722f9728ce08cd96452fce9b`).

## Checked decimal storage (30 December 2026)

**Parent witnesses.** On `516bd2876`, one-shot refusal of each of eight
byte allocations aborted separate release processes. Scientific zero at
17 places used an 18-byte padding string. For `1/8` at six places, scientific
output allocated one and two bytes for ratio lengths and seven for
rounded digits. Rounding `9.9999` to three scientific places used five
bytes before normalizing the carry. Adaptive `1/8` at six places used six
bytes. Fixed `1/8` at 52 places used 52 bytes and a 71-digit integer of
nines used 72 bytes. Refusal of the old 38-byte scientific output buffer
already returned `Problem::Exhausted` and allowed retry.

**Scope.** Hyperreal owns checked text for rational storage and the two
rational endpoints in the shared rounding search. Reviewed the following
sources for P4–P6, P9–P10, P30 and P35–P36, including the new private
module, actual allocator hooks and downstream formatting boundaries.

- `crates/hyperreal/src/real/arithmetic.rs`
- `crates/hyperreal/src/real/arithmetic/decimal.rs`
- `crates/hyperreal/src/real/arithmetic/decimal_digits.rs`
- `crates/hyperreal/src/real/arithmetic/scientific.rs`
- `crates/hyperreal/tests/checked_decimal.rs`

The digit writer reserves one output and, for wide magnitudes, a table
of powers. A rejected reservation returns `Problem::Exhausted`. The eight
removed layouts now yield the required strings. The tests also deny
each actual output and a three-entry table, then retry the same value.
Canonical reduction, big-integer limbs and nested evaluations still
have infallible allocations. The input guards do not cap total work.

**Numerical review.** The initial scientific scale comes from exact
decimal lengths. Bounds on the binary logarithm conversion leave at
most one separating decade per component within four million bits.
An integer comparison resolves it, splitting powers over one million.
The initial scale limit still applies before a downward correction.
Both word and wide paths round exact quotients to nearest with ties
to even. A full-width scientific carry drops one zero and advances
the exponent. Fixed output preserves a negative rounded zero.
The stack conversion carries each binary limb across up to eight
19-digit chunks. Wider splits pad the full remainder even when zero.
The enclosing request guards, endpoint agreement, cancellation order
and adaptive notation window are unchanged. No geometry decisions
or public names moved.

**Evidence.** Seven release boundary cases covered both exponent
limits, a correction to `1e-1000001`, and ratios with components beyond
a million decimal digits. An independent Python integer calculation
matched 5,508 strings over 1,836 cases with varying
precision. All 21 complete texts agreed in twelve alternating release
pairs. The [tradeoffs](feature-tradeoffs.md#checked-decimal-storage-30-december-2026)
include slower short fixed calls and fewer allocations for wide output.

The all-feature Hyperreal run passed 1,328 tests including four
individually bounded high-memory cases, plus 48 doctests. Four cache
configurations passed 124 further integration cases. Another 132 tests
passed across Gerber, fabrication, schematic, diagnostic, rule export
and GenCAD consumers. Workspace all-feature all-target checking and
targeted Clippy passed with the two existing unused Cargo dependency
warnings. Formatting, 14 interval inventory tests and 115 integration
digests passed. The interval inventory was unchanged.

Seven public/private library pairs checked 6,034 pages with no local
link errors. Repeated views checked 3,910 fields including test views
and 3,791 derived methods. All 1,294 registrations in the three
reviewed harnesses matched documented expansions. Source scanning
resolved 103,222 literal docs among 105,063 declarations, 1,838 inner
module docs, three README inclusions and all 1,290 block locals.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-checked-digits-20261230` at
`9b195c4507e8f007e56f7d0d493c736bef6e2278` retains `docs/evidence/2026-12-30-checked-digits`
(107 files, 511,397 bytes, digest `25950f85a54ccbad9f4ffc1c243eb887d1f9c3d96f8b149d399619035e651b2f`).

## Explicit binary projections (30 December 2026)

**Parent witnesses.** On `93b82e38f`, consuming a stopped `sin(9)`
or `sin(-9)` with `From<Real>` returned zero at both widths.
For each sign, binary32 conversion of the exact magnitude
`1 + 2^-24 + 2^-220` returned the unit value. Binary64 did the
same at `1 + 2^-53 + 2^-220`. Both are strictly above their
respective midpoint. The guarded fallback selected the even
neighbor after exhausting its guard bits. The editor retried
declined projections through the consuming path, allowing zero
or infinity to enter control data.

**Scope.** Hyperreal owns rounding, signal checks and the normal
quantile seed. Hypercurve owns projection errors and its editor
owns displayed controls. Reviewed these changed files for P4–P6,
P9–P10, P30 and P35–P36, including benchmark closures, the retained
path consumer and the mesh volume oracle.

- `crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry/retained/tests.rs`
- `crates/hypercurve/src/finite_projection.rs`
- `crates/hypercurve/src/lib.rs`
- `crates/hyperreal/benches/adversarial_library.rs`
- `crates/hyperreal/benches/gmp_api.rs`
- `crates/hyperreal/src/real/arithmetic/elementary_functions.rs`
- `crates/hyperreal/src/real/arithmetic/scientific.rs`
- `crates/hyperreal/src/real/convert.rs`
- `crates/hyperreal/src/real/tests.rs`
- `crates/hyperreal/src/simple.rs`
- `crates/hyperreal/tests/checked_scientific.rs`
- `crates/hyperreal/tests/numeric_roundtrip_formats.rs`
- `crates/hyperreal/tests/numerical_cross_reference.rs`
- `tests/mesh_boolean_context.rs`

**Contract.** The [caller migration](../MIGRATIONS.md#choose-a-binary-projection-explicitly-2026-12-30)
removes both implicit exports. Compile-fail examples guard their absence.
Each checked method borrows the operand. Binary32 compares the bits
from direct rational rounding on both sides of a certified enclosure.
The quotient remainder decides ties on the target grid, including
subnormals and the first overflowing midpoint. After zero exclusion,
overflow on the same side is contiguous, so agreement on two overflow
outcomes proves range failure. A single overflowing endpoint cannot.
Checked projection retains signed underflow and reports uncertainty,
exhaustion, cancellation and range failures. Precision floors bound
requests only. Lossy display still permits unresolved signs to show zero.

The quantile seed uses a finite lossy estimate and projects the exact
complement for the upper half. Domain checks on the retained operand
still decide admission. A stopped projection can no longer supply a
numeric seed. Hypercurve distinguishes a stopped symbolic display
from range failure. The editor propagates both through controls,
weights, native segments and intersections. Three Bézier sampling
paths share one parameter loop. The final sample can refuse the
whole span, and a cleared flag permits retry. An estimated bulge
from displayed angles still has finite-precision limitations.

**Evidence.** Both displaced midpoints now select the farther neighbor
for each sign. Stopped symbolic projections return cancellation or
decline, even on warm inputs. Five quantile constructions retained
their complete serialized graphs and eight quantile dispatch rows.
The [release pairs](feature-tradeoffs.md#explicit-binary-projections-30-december-2026)
record the stronger rounding contract and extra cost on symbolic inputs.
The initial numeric API inventory refused an unbenchmarked binary32
method. Adding paired Hyperreal and MPFR conversions 2⁻⁹⁰ above a
binary32 midpoint restored coverage. Both widths passed their smoke
checks. The adversarial collection ran with report writes disabled.

Hyperreal passed 1,375 tests including four separately bounded cases,
51 doctests and 140 cache repetitions. Hypercurve passed 33 finite
projection tests and 22 doctests. All four mesh Boolean context
tests passed. The editor passed all 89 original tests. After sharing
the Bézier loop, 89 tests passed including the new late refusal.
The earlier 512-case arc-only property was not repeated. Workspace
all-feature all-target checking, scoped Clippy, native and wasm32 editor
Clippy and both formatting checks passed. Cargo reported two existing
unused documentation dependencies.

Seven Hyperreal and two Hypercurve public/private pairs plus the private
editor build yielded 15,315 pages with no local link errors.
Repeated inventories checked 14,343 fields including development
views and 9,678 derived methods. All 5,178 registrations in seven
harnesses matched documented expansions. The source inventory resolved
103,220 literal docs among 105,061 parsed declarations, 1,838 inner
module docs and three README inclusions. All 1,284 block locals,
115 integration digests and 14 interval inventory tests passed.
The additional lexical candidate is the projection range test.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-binary-views-20261230` at
`49d257b6bfd1939ff93e7458569147e166b1914a` retains `docs/evidence/2026-12-30-binary-views`
(120 files, 486,666 bytes, digest `0deffec35c32fe4c4bf0910e971d82a32a6a9e69440b5d10c06477e83732b461`).

## Symbolic binary32 narrowing (30 December 2026)

**Parent witnesses.** On `cb2b09452` the first binary32 display of
`exp(69.31471811559917394075)` had bits `71800000`. With both cache
features, reading binary64 changed the next binary32 result to
`71800001`. Six exponential inputs of both signs covered both
directions of error, signed zero changing to the smallest subnormal
and overflow changing to the largest finite value. The corresponding
host binary64 proposals could miss the rounding boundary by many ULPs.
Separately, fine prior sampling of a sine just below twice the smallest
normal caused a factor-of-two error in both widths. The negative
sine of one scaled by `2^-1076` lost its sign on binary64 underflow.

**Scope.** Hyperreal owns guarded primitive packing, cross-width reuse
and bounded graph enclosures (P4–P6, P9, P10, P30, P35–P37).
Reviewed the changed methods and tests, the binary64 proposal sources,
cache ranking, graph filters, sign and magnitude queries, interval
arithmetic and downstream projection calls.

- `crates/hyperreal/src/computable/node/structural_analysis.rs`
- `crates/hyperreal/src/real/convert.rs`
- `crates/hyperreal/tests/checked_scientific.rs`

**Contract.** A nearest-even binary64 view of a stored rational can
support narrowing when both neighbors agree. A symbolic proposal
has no such error bound. With a wide entry, try up to 32 visits to
the retained graph and enclose its outer rational scale separately.
An interval strictly on one side of zero whose endpoints select the
same binary32 bits establishes that rounding throughout by monotonicity.
Check interruption before accepting. Missing graphs, unsupported forms,
zero crossings and disagreement fall through to guarded evaluation.
The binary64 entry keeps priority. This bounds filter visits only.
The lossy fallback can still pick the even neighbor at the last guard
or display zero for an unresolved sign. Use checked rounding for proof.

On the minimum grid the count of least subnormals equals the unsigned
encoding through twice the smallest normal. The upper bits can encode
exponent two after a carry. Retain them and preserve a resolved negative
sign even when binary64 magnitude search stops. Directed MPFR bounds,
the sine deficit bound, both read orders, clones, stop and retry guard
the changes. The three original regressions failed before the fix.
See [measured mixed-width costs](feature-tradeoffs.md#symbolic-binary32-narrowing-30-december-2026)
for the remaining slowdown, including sine and square root.

**Checks.** Passed 1,379 Hyperreal tests including four separately
bounded runs, 51 doctests, 156 cache configuration repetitions and
165 downstream tests across Hyperlimit, Hyperlattice, Hyperspatial,
Hypermesh GPU export and csgrs adapter failures. Workspace all-target
all-feature checking, Hyperreal Clippy with warnings denied and
workspace formatting passed. Cargo reported two existing unused
documentation dependencies.

Seven public/private Rustdoc pairs checked 6,034 pages without
local link errors. Repeated inventory checks covered 3,907 fields
including test views and 3,791 derived methods. Both harnesses
matched all 1,288 registrations to documented expansions. The source
scan found 103,225 literal docs in 105,066 declarations, 1,838 inner
module docs and three README inclusions. All 1,284 block locals,
115 integration digests and 14 interval tests passed. The scaled
enclosure helper adds one lexical interval candidate.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-symbolic-narrowing-20261230` at
`1328069d30c67e065945a6478fac266ed827ce84` retains `docs/evidence/2026-12-30-symbolic-narrowing`
(118 files, 457,298 bytes, digest `c92a33c9387a0f7fd0b6b1e55bc136053dfb4a6135b5d580f6e4b711991ce6bf`).

## Circular display controls (30 December 2026)

**Parent witnesses.** On `38321df3b`, translating a unit circle by
`2^60` made the displayed left radius vanish. A clockwise quarter
turn to the top acquired bulge −2.414 instead of −0.414. Recovering
a center-defined major arc with bulge `2^60` produced about
`1.63e16` instead of `1.15e18`. A full circle received just one
control span. Each regression failed through the editor fixture.
Further tests exposed overflow of the diameter and squared bulge,
premature halving of a subnormal coefficient and the loss of a
visible half-unit sagitta between coincident display positions.

**Scope.** Hypercurve owns support validation, sweep selection
and the signed finite coefficient. Its editor owns display cuts,
samples, serialization and plot suppression (P1, P6, P10, P14–P16,
P19, P29, P30, P35–P37). Reviewed the changed items, retained and
reversed bulges, both import routes, snapshot reuse, display sampling
and screen conversion.

- `crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry/retained/tests.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/plotting.rs`
- `crates/hypercurve/src/finite_projection.rs`

**Contract.** A retained coefficient carries its traversal sign.
Otherwise strict predicates validate the circle and select the sweep.
For positive magnitude θ, the oriented radius cross product times
two divided by squared chord gives `q = cot(θ/2)`. The positive
solution of `b² + 2qb = 1` is the unsigned bulge. With lossless
binary64 inputs and suitable range, the minor magnitude is the
chord divided by the sum of diameter and twice the center-to-chord
distance. The major magnitude is its reciprocal. The shortcut
selects no branch. Both routes yield lossy controls. Zero, wrong
sign, overflow, interruption and unresolved classification are
failures. Only a full turn gives `Ok(None)`.

The editor shows a full turn as two semicircles. If distinct
endpoints round together, a visible exact sweep midpoint can still
separate two spans. Tests check both directions, both control
formats and retention of the original one-edge path. JSON replay
of the dyadic circle authors two arcs with the original center,
radius and direction. This does not prove fidelity after arbitrary
display edits or serialization. See the [control and plot migration](../MIGRATIONS.md#project-circular-controls-from-the-source-arc-2026-12-30).

Chord-relative sampling retains small signed sagittas and emits
the given terminal point. The old plot test expected a radius of
`1e300` to overflow when squared. That fixture now checks direction,
normalized radius and a complete screen path. A true `1e310`
sagitta on the same chord must suppress the whole item including
a compound fill. Independent 180-digit bisection compared 4,268
samples on 1,067 arcs at four steps. Sampling remains a bounded
display preview with no general error or topology certificate.
The [release probes](feature-tradeoffs.md#circular-display-controls-30-december-2026)
record extra work for recovery without a stored bulge.

**Checks.** Passed 58 all-feature Hypercurve tests, 46 default-feature
tests, 22 doctests and 98 editor tests including randomized contour
slices. Workspace all-target all-feature checking, focused Clippy,
both formatting checks, native and wasm32 editor Clippy and the
wasm32 debug build passed. Cargo reported two existing unused
documentation dependencies. No Trunk bundle or browser session.

Default and all-feature Hypercurve public/private builds plus native
and wasm32 editor private builds checked 9,494 pages without local
link errors. Repeated checks covered 10,432 fields including test views and
5,887 derived methods. Both harnesses matched all 3,876 registrations
to documentation. The source inventory found 103,238 literal docs in
105,079 declarations, 1,838 inner module docs and three README
inclusions. All 1,284 block locals, 115 integration digests and 14
interval tests passed. The coefficient range test adds one lexical
candidate.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-arc-projection-20261230` at
`0cb54fa6d8cad22dd8407e977d427256e0ccbdc9` retains `docs/evidence/2026-12-30-arc-projection`
(128 files, 397,021 bytes, digest `bbafbb6985778d8320f4cacfb5284c694177adeea109e8452c2110d8b9719846`).

## Editor weights (30 December 2026)

**Parent witnesses.** On `1cecb3388` the editor projected the weights
of a rational quadratic independently. Multiplying `(1, 2, 1)` by
2⁻¹²⁰⁰ left the exact path usable in memory but stored three zeros.
Plotting then failed on the first zero weight. Multiplying by 2¹²⁰⁰
overflowed. Rounding the middle weight of `(1, −1 + 2⁻⁶⁰, 1)`
introduced a zero at the midpoint. Conversely, the triple
`(1, −1 − 2⁻⁵³, 1 + 2⁻⁵²)` rounds to a finite chart despite
two interior denominator zeros.

**Review boundary.** Read the changed declarations, controls,
construction and restore paths and their consumers under P6,
P14–15, P29–30 and P35–36. The touched Rust paths are

- `crates/hypercurve/examples/hypercurve_ui/src/corner_scenes.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry/retained/tests.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/main.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/scenes.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/torture_scene.rs`
- `crates/hypercurve/src/error.rs`
- `crates/hypercurve/src/finite_projection.rs`

**Projection.** `RationalQuadraticBezier2::finite_display_weights`
reuses the common-sign certificate or checks the unit denominator.
Opposite endpoint signs imply a root. When only the middle sign
differs, a finite chart needs `w₀w₂ > w₁²`. Recheck this after exact
dyadic import of the projected mixed triple. Range recovery divides
by one positive magnitude and can use the top binary64 exponent for
wide ratios. This preserves the projective definition before rounding.
A failed scale is no impossibility proof. Keep denominator zeros in
the original distinct from a lost weight sign or zero introduced by
rounding. Propagate blocked signs, observed stops and work refusal.

The editor keeps the native path for unchanged handles. The serialized
controls reauthor a lossy curve. A finite denominator supplies no
topology or pointwise error guarantee. Both wire lists, the closure
and hole flags, all weights and the nonoptional scene controls must be
present. Removed the unused layout decoder and confined URL restore
to browser and test builds. The complete compressed fixture agrees
field by field with the original layout after making its controls
explicit, including nine rational quadratics. See the
[migration](../MIGRATIONS.md#project-rational-quadratic-weights-together-2026-12-30)
and [measured costs](feature-tradeoffs.md#editor-weights-30-december-2026).

**Evidence.** The independent signed-quadratic minimum check found
3,732 finite charts and 6,636 denominator zeros across six scales.
Twelve symbolic cases used π, √2 and sin(1) with both signs and
exponents ±1200. The regressions cover both policies, denial and
retry, signed mixed triples, subnormals, midpoint samples, exact
path reuse, JSON reload and missing fields. Hypercurve passed
46 focused default and 49 all-feature tests, plus 22 doctests.
All 101 editor tests passed. All-target all-feature workspace
checking, focused Hypercurve Clippy, native and wasm32 editor Clippy,
both formatting checks and the wasm32 debug build passed. Cargo
repeated two existing documentation dependency warnings. No Trunk
bundle or interactive browser session.

Hypercurve public and private builds under default and all features
and private builds of the native and browser editor checked
9,474 pages without local link errors. Repeated checks covered
10,432 fields including test views and 5,887 derived methods.
Both harnesses matched all 3,882 test registrations to documentation.
The source inventory found 103,247 literal docs in 105,088
declarations, 1,838 inner module docs and three README inclusions.
All 1,284 block locals, 115 integration digests and 14 interval tests
passed. Three interval rows moved without a change to the candidates.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-editor-weights-20261230` at
`33d150d25328f4b4ab4a32ec40aa7782aa1ecdf0` retains `docs/evidence/2026-12-30-editor-weights`
(95 files, 333,162 bytes, digest `6833431c8af15875d5e3a6ace4a6e7a27fee47edf0acf6e6e8b030ebce2b66f2`).

## Editor admission (30 December 2026)

**Parent witnesses.** On `f462d3880` the Boolean and multi-offset
editors parsed JSON through a generic map, discarding earlier
values for repeated fields. A closed record with a missing edge
passed shared scene restoration, including in a hole. The JSON
editor accepted a rational cap with weights `(1, −4, 16)`.
Its denominator `(1 − 5t)²` vanishes between preview samples.
An infinite handle became JSON null without a draft error.

**Review boundary.** Reviewed editor layouts, table and JSON
publication, control lifting, retained paths, scene initialization,
shared inputs, generated envelopes and their consumers for P6,
P14–15, P19, P29–30 and P35–36 in the following paths.

- `crates/hypercurve/examples/hypercurve_ui/src/editor.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/scenes.rs`

**Admission.** Decode typed envelopes directly. A failed Apply keeps
the current scene and both drafts. Check the internal joins of
explicit primitives, compare the exact endpoints of every claimed
closed path and use the kernel’s rational chart proof. Bulge vertices
use the native open or cyclic importer. The single offset layout
accepts open wires. Boolean and multi-offset editors require closed
wires. Fixed layouts edit only the visible prefix. A compound
operand may be empty. Validate both role lists and count their
handles together before lifting that operand for URL exchange.

Fresh validation uses the stored controls even when an in-memory
path is available. An unchanged table can still retain an exact
endpoint at 1 + 2⁻⁶⁰. JSON reauthors it at one. Interactive dragging
can leave an invalid live draft. Share now checks it before copying a
link. Wire checks do not establish simple region topology, operation
completion or finite screen coordinates. The URL size and handle
limits do not bound all work. See the [migration](../MIGRATIONS.md#validate-editor-drafts-and-shared-scenes-before-applying-them-2026-12-30)
and [paired measurements](feature-tradeoffs.md#editor-admission-30-december-2026).

**Evidence.** All 112 editor tests passed, including 11 new
regressions and the arc-heavy slicing property. The 12 native
development pairs reproduced identical scene JSON. Both formatting
checks, native and wasm32 all-target editor Clippy and the debug
wasm32 build passed. No Trunk deployment or browser interaction.
Private Rustdoc builds checked 389 pages without local link errors.
The test view checked 194 fields. Inspected the expanded duplicate
field diagnostics and both serialization methods for each envelope
in both rendered targets. All 112 test registrations matched docs.

The repository inventory found 103,272 literal documentation sites
in 105,113 declarations, 1,838 inner module docs and three README
inclusions. All 1,284 block locals, 115 integration digests and 14
interval tests passed.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-editor-admission-20261230` at
`f3a6c5431dc750a0b02c4094b75fd751f50bce04` retains `docs/evidence/2026-12-30-editor-admission`
(86 files, 382,949 bytes, digest `a11ef5347ae4ea5a7aa56ce7ded712becf322174a1452f60a08ee18f32501d70`).

## Editor drag (30 December 2026)

**Parent witnesses.** On `924885b96`, editing a seam moved
an unrelated cubic control at the same position. Moving a joint
at a crossing also moved the open wire’s ends. Headless egui
frames reproduced a second failure. A horizontal move of 32
points across a 512-point plot should move the handle by one
sixteenth of the horizontal span. With bounds ±10¹⁰⁰ it wrote
infinity and NaN. With bounds ±10⁻¹⁰⁰ the handle stayed put.

**Review boundary.** Reviewed the new drag module throughout,
the four scene callers, table and display consumers, handle
iteration, exact segment lifting, joint replacement and affected
tests for P6, P14–15, P19, P29–30 and P35–37.

- `crates/hypercurve/examples/hypercurve_ui/src/editor.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/geometry/retained/tests.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/plotting.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/scenes.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/scenes/drag.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/torture_scene.rs`

**Edit contract.** Hit test visible handles at the primary press
in operand, role, loop and slot order. Pan from the original
bounds on a miss. Scale total displacement by the signed axis
spans in binary64. This is editor arithmetic. Later exact
operations consume the stored binary values.

A matching endpoint is shared only across its incident joint,
including a closed seam. A draft can remain incomplete until
Apply. A live drag on an admitted wire stages both affected
spans and checks their exact constructions before either write.
The rational weights and parameter domain stay fixed. A rejected
move leaves the previous wire and reports the error. The next
move still uses the gesture origin. Wire admission gives no
simplicity or region guarantee. The share path rechecks all
records. See the [migration](../MIGRATIONS.md#edit-only-incident-hypercurve-handles-2026-12-30)
and [paired measurements](feature-tradeoffs.md#editor-drag-30-december-2026).

**Evidence.** All 120 native editor tests passed including eight
new regressions and arc-heavy slicing. The final focused run
passed 19 tests. Both formatting checks, native and wasm32
all-target editor Clippy and the wasm32 debug build passed.
No browser session or deployment. Private docs checked 385
pages without local link errors. Matched 120 test registrations and
checked 198 fields in the test view. Reviewed rendered drag
and geometry methods on both targets. Checked the expanded default for capture and error.
Twelve direct native pairs reproduced identical wire JSON.
The two preliminary libtest data sets had inconsistent retained
allocations and are archived separately.

The repository inventory found 103,289 literal documentation
sites in 105,131 declarations, 1,839 inner module docs and
three README inclusions. All 1,284 block locals, 115 integration
digests and 14 interval tests passed.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-editor-drag-20261230` at
`700164a67466611630b2c15acf9e50340df91b7c` retains `docs/evidence/2026-12-30-editor-drag`
(90 files, 322,281 bytes, digest `43feee967386c7d2ccd3f1b15d58a550f799efa36ff4e7c2f54606357b67809d`).

## Editor plot coordinates (30 December 2026)

**Parent witnesses.** On `6d32e0a7a` a vertical unit segment
at x = 2⁶⁰ and a lone marker at (−10¹⁵⁰, 10¹⁵⁰) produced
zero-width viewports. Both hit the egui plot transform assertion
in headless frames. A triangle with edge lengths 2⁻¹⁰⁷⁴ along
the axes gave infinite slopes. The editor owns this projection
boundary under P6, P29–30 and P35–37.

**Review boundary.** Reviewed these files throughout. The evidence
record includes source digests and lengths in `whole-files.txt`.

- `crates/hypercurve/examples/hypercurve_ui/src/plotting.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/scenes/drag.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/main.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/theme.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/app.rs`
- `crates/demo-support/web.rs`

The native entry point configures the event loop. The browser
loads the canvas, reports startup failure and schedules teardown
after a lost WebGL context. Both create the same app and choose
the scene palette from the current egui style. Reviewed the
affected callers separately in the following modules.

- `crates/hypercurve/examples/hypercurve_ui/src/corner_scenes.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/scenes.rs`
- `crates/hypercurve/examples/hypercurve_ui/src/torture_scene.rs`

**Projection.** Collect visible samples and independent markers
before fitting the four editable views. Center a constant axis
if the ordinary padding would vanish or midpoint arithmetic
would overflow. Inspect extrema before subtracting opposite
limits and apply one power of two to both axes near the exponent
limits. A relative floor protects the aspect calculation for
mixed spans. Keep manual units per plot and use the previous
transform and units together for picking. Invert the captured
conversion on edits and keep stationary components verbatim.

The sampled display may still lose small features to underflow
or screen rounding. Fitting changes no stored geometry. It gives
no new topology or exactness guarantee. The fixed corner and
stress views retain their own labels and model-unit bounds.
See the [migration](../MIGRATIONS.md#share-display-coordinates-across-hypercurve-plot-layers-2026-12-30)
and [measurements](feature-tradeoffs.md#editor-plot-coordinates-30-december-2026).

**Evidence.** All 127 editor tests passed, including seven new
regressions and arc-heavy slicing. Verified 127 registrations,
both formatting checks, native and wasm32 all-target editor
Clippy, a debug wasm32 build and 387 private Rustdoc pages
without local link errors. No browser session or deployment.
Twelve matched native pairs reproduced wire JSON, frame shape
counts and paint hashes on the ordinary workloads.

| Compiler view | Declarations | Trait members | Derived members | Fields |
| --- | --- | --- | --- | --- |
| Native binary | 509 | 23 | 80 | 171 |
| wasm32 binary | 583 | 23 | 100 | 198 |
| Native test | 630 | 23 | 103 | 199 |

Both binaries omit the dedicated retained test file. The test
inventory covers all 12 editor Rust sources. The shared URL
module appears in the test and browser views, and browser
startup appears in wasm32. Only derived members lacked individual
prose. Checked expanded plot equality, cloning, debug formatting
and defaults and both rendered targets.

The repository inventory found 103,292 literal documentation
sites in 105,134 declarations, 1,839 inner module docs and
three README inclusions. All 1,284 block locals, 115 integration
digests and 14 interval tests passed.

The owner waived the full workflow matrix. These counts
do not establish repository-wide semantic review. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches 40 archived failures and four controls. No new CORE
finding or upstream rerun.

Local evidence branch `rustdoc-editor-plot-20261230` at
`1589e6ae4116ff447578933b34789d9c846494eb` retains `docs/evidence/2026-12-30-editor-plot`
(114 files, 318,945 bytes, digest `085ec26471769e654deb9dc35a3a227ab47753776506daea908c53bc333c71f1`).

## Review versions and resultant admission (30 December 2026)

Under P6 and P37, reviewed the scope scanner, its isolated Git
fixtures, Hypersolve's ordered-field elimination and the coefficient
storage tests throughout. Reviewed the Hypercurve mapped chord
consumer and Hyperlimit checklist along the affected paths only.

- Whole-file SHA-256 `scripts/rustdoc_scope.py` `95389f74ae261a97010c5ac67e39bfbb8eb8c48e3118779312ca36e9dbdca2ff`
- Whole-file SHA-256 `scripts/test-rustdoc-scope.py` `e995612929a7f6f135c31019dbe651faff0a27014755ddd2fff42aea8f3d2164`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant.rs` `82b34a8c626dbaeeef64271002216af338d2d4fe905cad203fba09ef1c58a590`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant/bounded.rs` `46af8fc597df896a74d37ac120946795c0b4d6020af5fd0890c2ebccc4f68473`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant/pencil.rs` `a9cd80d01ebfbbdf00398d7400e9e735d372579b7bcda8c97895e313f625f166`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/resultants.rs` `5ae312ee81e1cb1dc8ca856ed8ff05c79fae5a34fa18fe67f00fb4d746fd48f5`

### Reference integrity

At `37268aed0` the primary ledger could be a link or have a redirected
parent. A ledger temporarily replaced during file hashing could produce
a successful inventory with inconsistent hashes even after the original
was restored. The same issue affected indexed supplements. All sources
now use the same regular-file rule and tracked observations must agree.
An explicitly named external ledger stays outside the tracked inventory.

The shared Git reader now rejects truncated, empty and aliased records
and duplicate or incompatible stages. Real conflicts keep distinct
stages. The checklist still requires a regular stage-zero source and
retains its separate nonignored untracked inputs. Nine new scope tests
exercise these boundaries, version changes, exact paths, ordinary
locators, fenced examples and moving observations.

### Resultant admission

The engine orients ascending ragged rows, validates supplied terms by
unit scaling and trims by exact sign. The retained polynomial keeps
its magnitude across the constant and linear identities, equal-degree
Bézout determinant and unequal-degree Sylvester determinant. Field
copy failures remain distinct from solver storage refusal. Embeddings,
arithmetic and sign probes count toward the local limit. A storage-only
copy may fail without using a slot. The shared work scope can still
refuse an attempt. None of these counters measures complete heap use.

The ordinary degree check skips matrix admission when either input is
zero. Perturbing the second equation adds a formal constant in the
eliminated variable. This can change admission even if the solver
needs no matrix. For `F = 3(y−1)²(y−x)`, an ordinary zero second
operand yields `[0]` with a zero matrix allowance. With the perturbation,
`Res_y(F,z) = z³` needs nine nominal entries. With `P = 2(y−1)`,
`Res_y(F,P+z) = 3z²(2x−2+z)` needs sixteen. Both policies rejected
one fewer entry in each case and returned the exact first surviving
term on retry. A zero first operand still gives no surviving term.
Hypercurve uses these projections to select candidates, with separate
domain, component and original-equation checks.

### Historical whole-file versions

Checked the complete archive manifest records for 22 earlier review
batches and matched their `whole-files.txt` lists to the corresponding
review notes. The 91 records below describe 69 paths. At `37268aed0`,
45 paths still matched a recorded version, including 44 Rust files.
The four Rust reads above leave 20 changed paths in this group. These
historical entries retain the scope and limits of the linked reviews.
They do not imply another read today. Other batches remain to reconcile.

[Recursive coefficient transport (28 December 2026)](rustdoc-audit.md#recursive-coefficient-transport-28-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/selected_field.rs` `5aae183987c95fcc6780549f36eb709abecf0f1d11f9e9ba82afda54d397a1c0`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/selected_rows.rs` `930449fb78378a72879a8dd2af3c674f533a7d80bdb9a4f55a3db3f6f912ee3b`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/inverse.rs` `1c229adfd646f6a0c1a42717c1dc21d2bf05084ba5c34b9613f36dd2faf1cd5e`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/normalize.rs` `f7a10233a45352134caf56b100c26355fa377cd30f6e77dd1921ba6455426537`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/witness.rs` `9069903766c3ad96e7059c4fd1f8610fc1707bd7975eb7b6bf0a73ee3a8b4a10`

[Tuple remainders and trivariate grids (28 December 2026)](rustdoc-audit.md#tuple-remainders-and-trivariate-grids-28-december-2026)

- Whole-file SHA-256 `crates/hypersolve/src/tensor_support.rs` `5986c6bb598337960e80048c85c6c2454a4a7d3e964a5808feebcf7b66ff38af`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/cusp_contact.rs` `31f4701991c7e85088b83336a88a304ccbcf764fde78b7a049390d5e6ee56805`
- Whole-file SHA-256 `crates/hypersolve/src/trivariate_arithmetic.rs` `be416596f6e7bcc91caf37ef49a2097569e8441ee5d46f9f7ff7adc3e9cf8b0b`

[Prepared semicircle rays (29 December 2026)](#prepared-semicircle-rays-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/point_ray.rs` `9b5fff67d96e6f0d3deca344d6681ff64d50e8f1527ce89f03fc6eb5209c38f2`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/arc_ray_replay.rs` `97fe8613b4e7bc0ba3c84c8281af9cb198386ac49b8928d88aaa3ca8dcf68211`

[Native summary refusals and contour borrowing (29 December 2026)](#native-summary-refusals-and-contour-borrowing-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/region.rs` `f73defc6f8a3ffcdf9d5af097f34b49cda8b8504d125ec5973a4df3d393c0ef9`
- Whole-file SHA-256 `crates/hypercurve/src/prepared/summary_tests.rs` `8e655c71cd34c98d4e8674bb2a9b3d60e2e287e1a7aa83ffb56cfa874e9943e9`

[Cold quadratic endpoints and structural facts (29 December 2026)](#cold-quadratic-endpoints-and-structural-facts-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/facts.rs` `9c698f73874c4171dfaa9743f75cf181df0a0bf99b12ecc38dfe5bedf4761738`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_arrangement/work_tests.rs` `a073e55aede258e2014a8ed086b0604f22368d24a97003eb0e7220d22c2e7af0`

[Ordered-field coefficient ownership (29 December 2026)](#ordered-field-coefficient-ownership-29-december-2026)

- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_roots/complete.rs` `f7b8e9e575e5a454c12b309e9f9c54765491aa9b506f77ad80c420b7f1764f1f`
- Whole-file SHA-256 `crates/hypersolve/src/root_sign/endpoints.rs` `5c6854e3a2c541092e0b981072019ff275be3b15084d1cb0fd4f6c57aa3b7f43`
- Whole-file SHA-256 `crates/hypersolve/src/root_sign/prepared.rs` `8daef07cc7a8c600c610e2291d702b2b967ee3c1cbb3c9eab9bf8daca3bb83b1`

[Selected-field certificates and residues (29 December 2026)](#selected-field-certificates-and-residues-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_tangent_order/work_tests.rs` `e2143eb99682c35ccd141ad3fca994fc94d3301636c25f0ca7d5560a66f8406b`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/field_residues.rs` `189ba1a03712ba92861c04565b1af3567245e4a2c675ead0c27f9ae2daa1dda7`

[Shared field certificates (29 December 2026)](#shared-field-certificates-29-december-2026)

- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/field_residues.rs` `fea2623db99d116ce6c397373f6ebc548e315c5dd3d3913bdaafeeae444f9f25`
- Whole-file SHA-256 `crates/hypersolve/Cargo.toml` `6e17516c201ad55d8d8158551e394c09b18576a67e9ac9dfc7451c0bd314794c`

[Joint polynomial point owners (29 December 2026)](#joint-polynomial-point-owners-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point.rs` `67f2f9fedf8709474d2c6470facd7b2f206ecdc04d1eb01590f33ce12e2d2ba9`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/joint.rs` `c528c376567133496d2e187479600964ee63570f4f5cc95e38f77e56efdbe228`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/storage_tests.rs` `53a8ed2e81c8bb0602ba1bc57b2844f1078b935d6f01ce9468cae71a0f276000`
- Whole-file SHA-256 `crates/hypercurve/src/storage.rs` `0662283de66c232a993fc8d61456e6fab22997534a5ce24430bc71c07141111c`
- Whole-file SHA-256 `crates/hypercurve/src/rational_map.rs` `874d05903c9d727992014d4d858eb3f0c21b2b1cb7c32b53ebe49c642ef058b2`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_selected_chord.rs` `ddadc9375c62216fad08c2c29a92950c2042ad1abde263c299560e32d51fe3f2`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_selected_circle.rs` `8c9751ad2f153754fc2be31e4dddb5d5a137665588774bebd1f2b6fb6739ca85`

[Mapped polynomial sections (29 December 2026)](#mapped-polynomial-sections-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord.rs` `4d382589808e120bd4b04ac97ee9d86e875048aaccdc5ecd7a3e0f5517d3f623`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord_tests.rs` `a25519d9fdd82cc82f9484bf8af58928416a70837388d3076fd0334a7d61029f`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_selected_chord.rs` `88b3d0f94d707ff9a342485464d51c8811d095e666c9814dede8882c2b9dbd60`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_chord.rs` `e01d8468cf4c0d71e01022759549fb7bcbd97d24eb545d47429ef8f0f63c1ce4`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_components.rs` `e7ef5d432f5dd164e37a1be06c99b62ec4fb65acf3acb270f86a285f30bd0014`

[Point batch results and refusals (29 December 2026)](#point-batch-results-and-refusals-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/native_region_tests/batch_tests.rs` `29f632064a2e981ff4e7512557e828e69908690b24f44c678b7c5b557ccfa943`

[Shared point projections (29 December 2026)](#shared-point-projections-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/rational_form/arithmetic.rs` `303ea22edec572a1e0bdaaf9d1604ff1ffcf5979c227970be0303e3dab6eed87`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/rational_form/grid_tests.rs` `e43c36e958ae8f7cbf3afb983eceac7d42ff84a9f9b5155ec6a0863b3f9ab069`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/differentials.rs` `8437c96f00d795c11143ed98bbc304ddac9868d6e1f3335d321f5cf6015114be`

[Shared point sources and degree scans (29 December 2026)](#shared-point-sources-and-degree-scans-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/rational_form.rs` `9b721d51494e581b7c27c27bdd858d269c7c478cf224936da950d551cdfe40e8`
- Whole-file SHA-256 `crates/hypercurve/src/rational_map.rs` `71a427fb8b43b329971edced1bc0ae0a17ebbc1b52abbf01b3b54d77ccd78731`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/rational_form/grid_tests.rs` `7ff8a4d9c474fa9c2244f26480b11703493a4da9b99900089cd713ed715ca621`

[Recursive quadratic projection (29 December 2026)](#recursive-quadratic-projection-29-december-2026)

- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/polynomial.rs` `4c791a92449a5b50703e343a0f05f19cc5804d6d385faea836cf2c060049f4f9`
- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/projective_scalar.rs` `6e123d45a90abd590837ef469bfe31b7f01a604b62e21ee57ba8f2917ee4ab2e`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/selected_rows.rs` `5fab85ceb0b71a6646fa43209ac167b0fda0d1639faf249c1217b55096ffaecc`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition/replay.rs` `d91b2a2d709d978a44a69af35fe9fcf09ff22533ba8b1459be14b8eb70168e23`
- Whole-file SHA-256 `crates/hypersolve/src/classification.rs` `0bed8ea2bc2b866d3b3187814837fcfb606207b8dc398226544b72d5800719a2`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/normalize.rs` `520958f24c8daadcb6770509af9f9106760f4d2bd4ca7e5b2f470e56c8269148`
- Whole-file SHA-256 `crates/hypercurve/src/storage.rs` `046a0f41c828644e6fe0115fc2d530c86939cec4cc2553e3de2ee5fe239c59f3`
- Whole-file SHA-256 `crates/hypersolve/tests/surface_polynomial_maps.rs` `28a3e83cc340aa0ceb3d1c7c88fbf4e039c777e33791c673d415cdf4f19bc881`
- Whole-file SHA-256 `crates/hypersolve/tests/recursive_polynomial_substitution.rs` `43b8ca0667c2c02296acca43899e8d89b21f4da9024430cf86174390e5a2d145`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/polynomial_field.rs` `69c7117b49bf745b650b0646ad5d013d5e5d359c871f045b568e86196ec1848e`

[Ordered-field resultant storage (29 December 2026)](#ordered-field-resultant-storage-29-december-2026)

- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant.rs` `b7127e13fd9642fd745e5a3396a76c5d3cdfc9844bf060a67df63f09153417b5`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant/pencil.rs` `23227934ac9d914271066d7d32c03bc42ed42f65c2824ad27bf71c3a02e67166`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant/bounded.rs` `9ee997229217c925a02c5c70d4a982ccea7eade1aeda4a36b8a115f4bf69ab95`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/resultants.rs` `25f74235191652171f01607275126a85418bb878d11bd631c08e1f78e787f3e5`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord_tests.rs` `605e8e77472356d199714f75d1a0f1ef0b945a5a1f69daada58eb18b3fe51edd`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord.rs` `d166f8254f3bc0b8135116799382b9a67691be37448bd2d6d6b4e862cd59fa96`

[Polynomial chord and circle sections (29 December 2026)](#polynomial-chord-and-circle-sections-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_selected_chord.rs` `996fb8fe7d626677f117aa129bf52dacfd468739fdbcd915ff125e90acfe72f7`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_selected_circle.rs` `f0026ee0d7251989a6711cbec5b1925d4270b917235633cbc3bd34b69b0ecdf8`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord.rs` `fdc8e04205eadc84bbedc2fa962559fad1271fc46a1ec601c6d26378e2fbce7a`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_components.rs` `e7ef5d432f5dd164e37a1be06c99b62ec4fb65acf3acb270f86a285f30bd0014`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_chord.rs` `bc776a457973c4df28f7838adcc95cde0ae6024ffae68ee9d3c610cd9b22b7a8`

[Selected root and fiber rows (29 December 2026)](#selected-root-and-fiber-rows-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/selected_points.rs` `1026f5f0c5f67d730d40b83d03c5cd09322d691a9f4467186998b755a1688c46`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/polynomial_field.rs` `86e6f6526675ff663b9d0906284d8b5ed0041f506fd56ed3fdab33e99c0779f3`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/rational.rs` `60b44317de45027f9aa5548c331630cbf57cc165d101a390090b37df4b064d4b`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/joint.rs` `e1fa44a5e4992f0dd6d070399e799ffa61ce73521b5cb349dffbc3c367276b32`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/known_fiber.rs` `f30a257c24e5f88c6eaab0435ad9834f50e46e98a7f9be9106e0825d4d1cfae4`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/selected_fiber.rs` `011a32df6cb15ee194359ab84969b63718f3ba33255fad67b2a4c6684784ded0`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/selected_root.rs` `d27ee12a6690420e950c8d67f3163cffbb12c7ea9c9c92b8b11c6bbec3767e1e`
- Whole-file SHA-256 `crates/hypercurve/src/selected_field.rs` `5b7c13801ea43d65805113d8642127f31637490dac185d37848fac8b47954dbc`
- Whole-file SHA-256 `crates/hypercurve/src/test_support.rs` `1e5c9399916237790b6e455c7f6181965c8c2a62df010569fa6703b8a76be5e4`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/definition.rs` `24e004ae6868a2fa745e903b15295aa7a1689849c4ef7798c105b91de69d7811`

[Retained tangent evidence (29 December 2026)](#retained-tangent-evidence-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_arrangement/work_tests.rs` `493c6ac16454b560442d0384a8e15fd924142c6c5a6546e2f78d52959063a60f`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_arrangement/contact_order.rs` `965194e8093cc9737f7dedf6bd97aa744038cdb3a7802a1f48268b2479076745`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_tangent_order/work_tests.rs` `ce991482d63d5bb723e129d004e439a7796c438ff2cbbab89ef5993acab7f290`

[Tensor lifts and radical arithmetic (29 December 2026)](#tensor-lifts-and-radical-arithmetic-29-december-2026)

- Whole-file SHA-256 `crates/hypersolve/src/classification.rs` `2240389508b530eb18660a33bfc163bb797f55bc9328806b2c8abaf739446720`
- Whole-file SHA-256 `crates/hypersolve/src/radical_expression.rs` `b5be43501e798c0420b4b08f6075b3f4dc7916e6a6efdb7a12d5a684d346f115`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/chord_tangents.rs` `fcee0306466a679d728524481b52900cfb4290a807e2f298b8b8de7955217098`
- Whole-file SHA-256 `crates/hypersolve/src/tensor_support.rs` `3256f8eb22b7426877f779e51d559cd3d4d2fb89b2f08634119aa61241b50d99`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition/replay.rs` `f5069da31e4f09f9609b475c06baeb0385a18a7001968879edec35bb8d954ff3`

[Trivariate reductions and binary images (29 December 2026)](#trivariate-reductions-and-binary-images-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/multivariate_sign.rs` `11ed17801297524321e210da916c5b8f6862a4b8dd32a7752ba3d708366b8010`
- Whole-file SHA-256 `crates/hypersolve/tests/trivariate_arithmetic.rs` `10fe802d5b1b805509ff1d5e71958d32dc8bb44b84ee1209c35de26cfbb8c781`
- Whole-file SHA-256 `crates/hypersolve/tests/exact_factoring.rs` `5268e877322f2918388e06547d581c4c5a0d7df6e365a0c2695819ea65f871eb`

[Winding cancellation and major arcs (29 December 2026)](#winding-cancellation-and-major-arcs-29-december-2026)

- Whole-file SHA-256 `crates/hypercurve/src/prepared/winding_tests.rs` `140cd398d20e6fd5334b5f70c5b3fcbb20d8fc5c11e72a93f7f3cef3bc507170`
- Whole-file SHA-256 `crates/hypercurve/src/contour/arc_winding_tests.rs` `7b58ae1d1849691518e6680e80a8b46800039992266eb2e3536e379469fbf872`
- Whole-file SHA-256 `crates/hypercurve/src/prepared.rs` `f1f878214a411b5191fbccc5ed15fc36cc8fc9aa4f4e3611297009593fdcce21`

[Editor plot coordinates (30 December 2026)](#editor-plot-coordinates-30-december-2026)

- Whole-file SHA-256 `crates/hypercurve/examples/hypercurve_ui/src/plotting.rs` `7614f4abceafc42a4c4907d2cde6cd379bb3f1dea0b273f95e2a4faeb3343438`
- Whole-file SHA-256 `crates/hypercurve/examples/hypercurve_ui/src/scenes/drag.rs` `5029082f1572f40edfc0a533070e11ddaaf33763ed413ed331ef0490b081a2f0`
- Whole-file SHA-256 `crates/hypercurve/examples/hypercurve_ui/src/main.rs` `76967dedeb27af5090df8b8140726a58b43c90f9e5ad12974df63edf26f21741`
- Whole-file SHA-256 `crates/hypercurve/examples/hypercurve_ui/src/theme.rs` `fa7de57994b5bf29caec570e639bbe0e418b8b973e11ade37967c413ffb17230`
- Whole-file SHA-256 `crates/hypercurve/examples/hypercurve_ui/src/app.rs` `c8b7a015b4e2fe288bfb0c98a8b5952e5ad224853f360d2ca991a37defdd1ad1`
- Whole-file SHA-256 `crates/demo-support/web.rs` `26082c84701e9c26bba480847215deac52c4d3abd9c07336c7181cba821ad39d`

### Checks and remaining scope

Verified 97 digest locators, all 22 historical links and all 3,653
pending Rust and Cargo rows in the separate Hyperlimit checklist.
The snapshot included 5,312 tracked paths, all present. Every one of
the 3,575 Rust paths had a literal reference. Only 48 had matching
digest bullets, 20 had older bytes only and 3,507 had no such bullet.
The last group includes earlier reviews in other formats. No coverage
percentage follows from these counts. The separate integration register
matched all 115 digests.

The parser found literal documentation on 103,293 of 105,135
declarations. The other 1,842 resolved to 1,839 documented child
modules and three README inclusions. All 1,284 block locals had
literal documentation. Checked Hypersolve's rendered public re-exports,
private definitions, generated members and local links under both
library configurations. The two test views checked 15 fields each.

| Hypersolve library | Public pages | Private pages | Fields | Public derived methods | Private derived methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Default | 1,011 | 2,264 | 2,053 | 1,229 | 1,430 |
| All features | 1,098 | 2,424 | 2,306 | 1,358 | 1,664 |

Both ordered-field integration suites (16 and 11) and the 312 storage
tests passed with tracing. All four resultant storage cases passed
under default features too. A filename filter selected zero Hypercurve
tests. Rerunning with the six registered mapped chord names passed all
six. Corrected a local test inventory wrapper and repeated both views.
Workspace formatting, focused storage Clippy with warnings denied,
repository budget, evidence, properties, field and all 26 scope tests
passed. The owner waived the complete workflow matrix.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) still
matches the archived 40 failures and four controls. No new CORE
finding or upstream rerun. Repository-wide semantic review remains open.

Local evidence branch `rustdoc-review-scope-20261230` at
`724caeab6fea251bbeb7466d35796a72536edaaa` retains `docs/evidence/2026-12-30-review-scope`
(55 files, 766,491 bytes, digest `7b784627ca5ea5549245b761f565869a88b6c0b2c8abb5eabea7ad0a08b6abe0`).

## Stationary graph contacts (30 December 2026)

On `b22447da9` the existing ten mapped and selected chord tests passed.
Three new witnesses failed. The image `(t³, t⁴)` of the diagonal crosses
an upward vertical line at zero with positive sign. Both the native
line and selected chord paths certified tangency. A trim of `(t², t³)`
ending at zero also lost its one-sided direction.

### Direction and incidence

Hypercurve owns the selected source, retained maps and traversal
(P6, P14–P20). A zero determinant at a stationary parameter cannot
distinguish these examples from a true vertical tangent. For a smooth
source equation F, let δ differentiate along `(Fy, −Fx)`. For each
coordinate N/W, its velocity numerator is `A = W δN − N δW`. At a point
where every lower velocity term vanishes, the next derivative is
`δ^r A / W²`. The product rule cancels the remaining terms there.
Use the original nonzero weights and selected point.

On the smooth local component, a numerator that does not vanish
identically has order at most `deg(F) deg(A)` by Bézout. Components
away from this point do not affect the local order. The larger of
the two bounds suffices to detect a constant germ. The first nonzero
image order is `r + 1`. An odd order follows the direction of increasing
source abscissa. An even order changes direction, so the active endpoint
has to select a side. An interior turn, a constant germ or a singular
source gradient leaves the direct direction request unsupported.

Both mapped section paths retain the nonzero determinant decision.
At zero on a regular graph chart they query that direction in image
coordinates. A missing direction can leave incidence complete with
unknown sign. Storage refusal and cancellation still block publication.
A smooth vertical event can use the open slab orientation in the
direction API. The mapped section paths can still lack signs where
Fy vanishes. This leaves singular limits, other rational span
consumers and general retracing open. Polling between orders and
checking grid reservations do not bound total work or coefficient growth.

### Review extent

Read the branch carrier and its selection, restrictions, source
recovery, map guards and section paths. Followed the differential
recurrence, similarity and general chord substitutions, overlap and
contact publication, refusal hooks, multiplicity and replay fixtures.
Rechecked four changed historical records and added three new versions.

- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve.rs` `2948e81dd99be12c905abca97962896f1ada0114405ecc5b91a7e1e88bdc6e59`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_selected_chord.rs` `058273b7b4cffd7f84b3d88de2ded2abdaf92b9be1aaef569d90e1f334ad612f`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord.rs` `5641e7e439f527c3052efb5fb1f6b8d2ba023e8ff4a25b730a38876c30471534`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord_tests.rs` `a60fff5c0e626d9a465e775c9c8a86c80a2bda6153392dfd11ad470c8b1da89b`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_differential.rs` `7b21db47bff3a7371237023d7ebc16833af84ad36666a7ff82e7cbfbadff2f34`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_multiplicities.rs` `91e3b834a7a9d6a0978bbeae30c6a2a9a5e2733dcaf65416722a23f2ef25487d`
- Whole-file SHA-256 `crates/hypercurve/src/test_support.rs` `1ad390dea2cd2a478a695eab1de936381eefe8748536359de6d186db6739438f`

The line-component regression and root export received focused checks.
The source-line documentation now distinguishes even root multiplicity
from tangency. On `y² − x² = 0` all four graph halves retain the
horizontal section's node with unknown sign. The export paragraph check
also caught merged prose at `finite_display_scalar`. A paragraph break
restores separate summary and definition text.

### Evidence and limits

* 90 filtered Hypercurve unit tests and 54 tests in six integration
  targets passed. Coverage includes both policies, operand order,
  reversal, genuine tangency, trimmed turns, constant images, interrupted
  seventh-order direction recovery and successful retry.
* Fresh-process replay of `(t⁵,t⁶)/(t−2)` on the repeated diagonal
  preserved multiplicity and denominator. The first four derivatives
  vanish, the fifth is `(−60,0)`, the upward cut has negative sign
  and exact re-export matches the input.
* Nightly default and all-feature public/private builds passed with
  warnings denied. Link checks covered 494/3,818 and 603/4,172 pages.
  Checked 3,317 and 3,451 fields, 638/2,264 and 671/2,314 generated
  method appearances, both export summaries and all six rendered branch
  pages. Expanded tests had documentation on 3,786/3,786 library tests
  and 10/10 and 6/6 in the two changed integration targets.
* Formatting, targeted Clippy with warnings denied and the all-feature
  test build passed. The source scan counted 1,284/1,284 block locals
  and 103,302/105,144 literal declarations. The rest resolved to 1,839
  inner module docs and three README inclusions. All 115 registered
  digests matched after recording the [development measurements](feature-tradeoffs.md#stationary-graph-contacts-30-december-2026).
  The additional direction proof increased ordinary tangency cost.
* The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  matched its archived 40 failures and four controls. No new CORE
  issue or upstream rerun. Full workflows were waived. Semantic review
  of the repository remains open.

Local evidence branch `rustdoc-chord-sections-20261230` at
`2da51d67e3b50c75cb0f7af0abc2fcf07369b7b5` retains `docs/evidence/2026-12-30-chord-sections`
(99 files, 250,546 bytes, digest `c96058720fde638cac385f2c3c04f54fa43af1095890842532f03a06df28e7ce`).

## Selected point replay (30 December 2026)

On `7a23caf75`, all 17 existing polynomial point tests passed. A new
refusal test missed the final coordinate allocation in rational replay.
Another missed the owner of a deferred point. Checking the latter alone
still left each projection report unchecked, and a separate refusal
caught that gap. Hypercurve owns these allocations and the decision to
publish a point, cache it or retain an exact expression (P6, P14–P20,
P35–P37).

### Selector and source identity

A polynomial point keeps the fiber or the two field elements with their
joint recipe. Mapped views share the preceding rational maps. The live
storage key identifies a reusable view during export. Equality of values
still requires exact predicates. For a known ordinate the rank check
removes its repeated factor only in the temporary counting polynomial.
The source equation and guards survive, including the inputs to a
coefficient whose value vanishes.

For `y(y−1)` at `x = 2`, both a native parameter and a retained query
reject `(−1,1)` because the upper bound is a root. Both reject `(−1,2)`
because it contains two distinct roots. On `(−1,1/2)` a declared count
of two fails the native precondition. The query recomputes the count.
The checked singleton gives `(2,0)` and exports count one in both paths.
The new test consumes that export again. An exact selector requires
equal bounds at a root of a nonzero specialization. Coefficient queries
join their fields before selection and also recompute the count. Updated
the public and private descriptions of these existing rules.

### Replay and refusal

* For `(2t²,4t²)/1`, scalar `t = 1/2` gives `(1/2,1)`. The positive
  root of `2t² − 1` keeps one expression for `(1,2)`. The scalar path
  checks coordinate storage. Completed projections, joint formulas
  and deferred sources share one fallible point constructor. Production
  callers propagate failure directly and fixtures unwrap expected success.
  Neither a refused projection nor a cancelled resolution fills the
  corresponding point cache.
* Under both policies the comparison and product counts for these
  replays are `(0,7)` and `(2,0)`. Deferred construction uses `(2,0)`.
  Resolving a fresh point uses `(18,10)`. After refusal and cancellation
  the point cell remains empty but lower-level work is reusable. The
  successful retry uses `(18,4)`. A subsequent lookup shares its result.
* An axis transform of `N/D` keeps `D` and replaces the numerator by
  `scale N + offset D`. Check both rows and the affine record. A solver
  storage or budget refusal used to look like a missing projection.
  Propagate it even if a candidate remains. An ordinary projection
  decline still permits the joint expression over the source parameter.
  The tests distinguish these outcomes, preserve the source at `(1,2)`
  after obtaining `(5,−5)` and retain the original pole guard through
  successive affine maps.
* For the semicircle at scalar chart argument zero, four early refusals
  could pass while missing the unchecked argument. Before the fix the
  third checked allocation belonged to the image and had no family.
  The chart now checks `(value,0)` as circular arc evaluation. The
  regression covers both chart points, the argument, its image and
  two derivative images. Retrying yields `(6,8)/5` and `(28,4)/5`.
  Cancelling the center algebraically preserves inherited qualification.
  Scalar internals, incident radial storage and other constructions
  remain separate resource questions.

### Review scope

Read all 6,618 lines of the following 16 files. Nine replace changed
versions, four confirm earlier identical versions and three add first
explicit digests. This includes the storage and retry fixtures, endpoint
images, selected chord normalization, cusp contact order, oblique tangent
signs and ray replay. Reviewed the affected constructors and consumers in
the larger image, offset and conversion modules and traced the relevant
Hypersolve selection and refinement paths. Those partial reads carry no
whole-file claim.

- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point.rs` `67f2f9fedf8709474d2c6470facd7b2f206ecdc04d1eb01590f33ce12e2d2ba9`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/selected_fiber.rs` `792aefd1ea9972b14e3d30306ed43e5a3b826d7e860dc4578e9d2efd811ce5cd`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/selected_root.rs` `c84e57798ec75c213dcc3da70c8090018faf91d3bb6fa39ed55ab87a9cedcbcb`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/storage_tests.rs` `d9290be191a1abeb4303478788dbd62ad510bb4625a18458b2242842df13aa6a`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/known_fiber.rs` `f30a257c24e5f88c6eaab0435ad9834f50e46e98a7f9be9106e0825d4d1cfae4`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point/joint.rs` `c528c376567133496d2e187479600964ee63570f4f5cc95e38f77e56efdbe228`
- Whole-file SHA-256 `crates/hypercurve/src/selected_field.rs` `5b7c13801ea43d65805113d8642127f31637490dac185d37848fac8b47954dbc`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/definition.rs` `26fa2df095f4db0e5581b124d0fbf917a165e07af6e0ed8bb092ae0f091b2366`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_algebraic_image/quotient_tests.rs` `d17c19109b4dcc6b4824676d73b53a2509a1f74c7f137d4d8f5b716373c9a372`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/chord_tangents.rs` `a6decbe2d2df914b84f74acfe3c00203f310dff8cdea3279ab1b00af5b14e619`
- Whole-file SHA-256 `crates/hypercurve/src/endpoint_image_tests.rs` `d8b1164da45ce7f461f19506ec44440df9ce11b033d5a4a7bc4d484dd343992c`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/selected_points.rs` `42b07372750016ef7d6769bf9dab0fdd51ee124105986702976bb83c3b786d62`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/arc_ray_replay.rs` `aa72b3f29b5dc90dcbe73e12233d9e6f5bc346de382c0ba4c1164b7ba99a5d2f`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/cusp_contact.rs` `b1bbd16b90b5b108b42f2b73ba5ddc778fa777fbbbf6801376494a74a148169f`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/differentials.rs` `34e42e30188e5a47d6ce5ef6edc1ea307ffdaa03bbaefd499cd3b2bc3cc940db`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/incident_point.rs` `1a2f3f47bed1dcf1b928bc755f7516e22ae3b69f6f3fc3082a7e885780d727f8`

### Checks and limits

* The final focused run passed 100 tests. Four derivative storage tests
  and seven circle integration tests also passed. These counts overlap.
  The default feature run also passed the eight replay, projection and
  selector cases. Both caller runs passed 124 tests with two release
  diagnostics ignored. The first used the point fix and the optimized
  run also included projection changes.
  All 199 tests across 15 integration targets passed at development
  optimization level 1 with the circle fix. These included fresh-process
  native SVG replay, shared sources, reversals and subsequent operations.
  Both earlier unoptimized integration runs passed the same 199 tests.
* The K06 release comparison is tracked separately from this
  caller check. The [prior comparison](rustdoc-audit.md#hypercurve-k06-contact-benchmark-16-december-2026)
  left four ellipse cases incomplete. No K06 closure claim.
* Nightly public and private documentation passed with warnings denied.
  Default and all-feature link checks covered 494/3,818 and 603/4,172
  pages. Checked 3,317 and 3,451 fields, 638/2,264 and 671/2,314 derived
  method appearances, both public export summaries and all six rendered
  point definition pages. The all-feature test build passed. The expanded
  library had 3,792/3,792 documented tests, with 8/8 coefficient root,
  14/14 query fiber and 16/16 SVG point replay tests in separate targets.
* Formatting and targeted Clippy with warnings denied passed. The source
  scan counted 1,284/1,284 locals and 103,310/105,152 literal declarations.
  The remainder resolved to 1,839 inner module comments and three README
  inclusions. All 115 registered hashes matched. The [paired probes](feature-tradeoffs.md#selected-point-replay-30-december-2026)
  measured eight fewer retained bytes per selected point and 24,584
  additional bytes in the linked development probe.
* The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) matched
  its archived reproducer, 40 failed checks and four controls. No new
  upstream finding or rerun. Full workflow checks were waived. Repository
  semantic coverage remains open.

## Squared radius and region facts (30 December 2026)

Hypercurve owns the interpretation of the primitive facts exposed to
schedulers (P3, P12–P14). The old segment field named the radius even
though its value came from the stored squared radius. Updating callers
first produced four missing-field errors. The [new field](../MIGRATIONS.md#use-the-squared-radius-in-hypercurve-segment-facts-2026-12-30)
is `radius_squared_exact_rational` on both the segment and the arc.
The line case still supplies false and the arc copies the same cached
bit as before. No alias, new predicate, square root or format change.
Debug output for a segment snapshot uses the new field name.

* A circle about the origin through `(1,1)` has squared radius 2.
  Both snapshots set the flag. A line and the arc with bulge π clear
  it. A clear bit cannot establish irrationality. A segment scan counts
  repeated endpoints twice, includes a stored bulge with its traversal
  sign and excludes line supports. Bernstein edge and determinant masks
  describe controls, so a constant ordinate can coexist with retracing.
* The native region query scans material before holes. It can exclude
  a contour with a proved box miss. Otherwise the contour's fill rule
  determines membership and its role supplies the sign. A boundary hit
  stops the scan. A previous unresolved predicate also stops it. The
  region summary requires native lowering and preserves work refusal
  even when a bound would exclude the point.
* Read the following 1,517 lines in full. Checked the callers in
  `segment.rs`, `prepared.rs` and `bezier_region.rs` at the relevant
  entry points. This closes two more changed versions and adds one
  first explicit digest.

- Whole-file SHA-256 `crates/hypercurve/src/facts.rs` `c673b5c767a900208a78d5959f2e97d226077d3b5b2930d579a85c4522b489da`
- Whole-file SHA-256 `crates/hypercurve/src/region.rs` `595185831bfd219d45fb3126292e5f889fb513b6d73c0b013bc32d312ff1a1fd`
- Whole-file SHA-256 `crates/hypercurve/tests/exact_structural_facts.rs` `7fc73c50b5c8831c858d6df4f8f544bbbc97ae6fd9ca7b53fca48094848b4ef4`

The 21 structural facts tests passed with default features and with
`dispatch-trace,svg`. Eight focused library tests passed, including
hole and island roles, depth and retained storage. The expanded test
target had 21/21 documented tests and two documented fields. Repeated
the Rustdoc, source, integration digest, formatting and Clippy checks
above. The rendered field checks covered 12 public and private pages
across both feature configurations. No Rust caller uses the old field.

Local evidence branch `rustdoc-fiber-identity-20261230` at
`98f1b39564fdf153d53f80753fc1f7e771ef26a5` retains `docs/evidence/2026-12-30-fiber-identity`
(178 files, 582,801 bytes, digest `dacf0b285a29e577ebe9419c1fef4b6d5be6596a79a20b4a7808c4f5e5a12bcb`).

## Stopped sign and tensor queries (30 December 2026)

On `49addb962`, the initial inventory found five Rust files with a
different digest. Read all five and reviewed the edits through the final
5,114 lines below. The callers and storage tests were checked at the
affected sites. P3, P6, P14, P20 and P35–P37 apply. The [migration](../MIGRATIONS.md#preserve-stopped-work-in-hypersolve-trivariate-maps-2026-12-30)
and [measurements](feature-tradeoffs.md#stopped-sign-and-tensor-queries-30-december-2026)
cover the public errors and cost.

### When a sign can be reused

A rational image must validate the weight before substituting its
numerators. Structural identity can spare a join. Replacing an expression
by a constant must still account for its guards. For example, storing
`(2/x)/(3/y)` as `2y²/(3xy)` keeps both excluded axes. The grid test
checks those axes and the opposite signs at (4,5) and (4,−5).
Negative weights also matter when lifting an odd total degree. Checked
the recursive image with values −148/3 and 458/9, the power tables,
workspace refusals and fresh retries. For a second contact on a circle
the displacement from A is `−2((A−C)·D)D/(D·D)` for nonzero D. The
positive denominator preserves sign. A discriminant alone cannot
choose a branch or establish membership on a trimmed arc.

A sign entry belongs to one policy scope, shared point storage and an
equal query polynomial. The two failing probes cancelled after dispatch
while copying the key or growing the table. Both published a positive
answer for x²+y²−1 at (1,2). The scope now reserves the slot and checks
work before insertion. Under both policies the tests require the
cancellation receipt, no entry, then a positive retry and reuse. The
exact value is 4. The first dispatch count probe expected seven products.
The packed evaluation used three. The regression pins zero comparisons
and three products on retry, then zero of each on the hit.

### Which axes carry coefficients

An empty factor multiplied by 2xyz used to produce a zero tensor.
The partner supplied enough extent for the shape calculation. Require
a stored scalar in each factor before combining extents, even in a
signed sum. A stored zero is valid. Missing rows inside a populated
tensor still represent zero. Dense conversion pads the box with the
last index varying fastest. Slices retain the order of the remaining
axes. Restriction can reverse or collapse an interval.

The dense conversion and all six axis maps accepted a stopped scope.
They now check work during traversal and before returning a constructed
answer. The six public maps expose `PolynomialProofError`. A declined
optional map, failed allocation and stopped calculation remain distinct.
The failed blanket conversion experiment made unrelated classification
calls ambiguous. Hypercurve now projects the reason only at classification
sites and propagates the error directly elsewhere. Tests distinguish
storage refusals, denied work and cancellation during allocation,
including the reusable restriction column. Fresh retries must succeed.

Read the division and factor checks through complete reconstruction.
A raw quotient alone gives no divisibility proof. Search limits on
multi-affine candidates can leave a factor undiscovered. Checked the
grid identities, six permutations, padded powers, repeated factors
and the roots 1/2 and −3 of 2t²+5t−3. The unchanged surface tests
also exercise degree 80, unequal knot spans, the squared similarity
scale 25 and the homogeneous lift W²+3XY+2Y². Its values at (2,3,5)
and (2,3,0) are 61 and 36. A requested lift to degree one fails.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/rational_form.rs` `233be8d6a7fdcc32049e68f4a36fe4171fdcef513ca81ecb938e3a29bd363878`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/rational_form/grid_tests.rs` `9b11e0280dc34a7519f5538e6a2112a9d08d4a742bea60c2f92f7c664fa46303`
- Whole-file SHA-256 `crates/hypersolve/src/trivariate_arithmetic.rs` `37cec1a8de714d2c6f138bc9dadcd639e0f5d2eb0b12a8df36191e951e9ef165`
- Whole-file SHA-256 `crates/hypersolve/tests/trivariate_arithmetic.rs` `1759e96bc49c6df35059a2a7153f26c359900f1411141745d8816f5820749149`
- Whole-file SHA-256 `crates/hypersolve/tests/surface_polynomial_maps.rs` `43d3b715ed2476691b33332d6f8a13d8b9330e45815c3912eae8facbb264f281`

### Sign consumers after the migration

The caller migration changed a sixth previously recorded version.
Read all 1,521 lines of the multivariate sign module and followed its
result through the chord denominator sign and the oblique cusp
discriminant. The six-file total is 6,635 lines. The first five are
listed in the archived whole-file table. Its patch also covers this
sixth digest against the parent.

Affine substitution now propagates the proof error. Specializing the
first represented axis maps its reason into the sign classification.
The remaining two selectors stay in axis order. For isolated selectors,
a zero linear resultant needs opposite endpoint signs to select the
right conjugate unless the slope vanishes and the constant decides.
After eight bisections the symbolic path can replay the original
cubic before reducing selected powers. It verifies a repeated candidate
by dividing twice. A proved zero factor suffices even if the other
sign is unavailable. The 24-split ceiling limits this search only.
A completed but inconclusive refinement can use the qualified policy
terminal. A denied substitution cannot.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/multivariate_sign.rs` `96dd734adfcd09309e4fec94b7575118415266fa8dfafb34ac55aa44a5ed911e`

### Evidence and limits

* Passed 53 default-feature tests across both crates. With tracing,
  Hypersolve passed 4 surface, 24 trivariate and 10 storage cases.
  Hypercurve passed 13 sign and grid cases plus 26 tests across four
  integration targets with tracing and SVG. The level-one optimized
  caller selection passed 90. Selections overlap.
* Both crates passed library and test Clippy with warnings denied
  and the selected features. Workspace formatting passed. Nightly
  public and private docs passed with warnings denied at defaults and
  all features, including fields, links, exports, derived methods and
  the rendered map signatures. All-feature test checking and expansion
  found documentation on all 3,793 Hypercurve and 740 Hypersolve
  library tests and on 24, 4 and 312 tests in the three Hypersolve
  integration targets.
* The source inventory found 1,284 documented local declarations.
  Of 105,157 parsed declarations, 103,315 had literal docs, 1,839
  had inner docs and three included READMEs. All 115 integration
  digests matched. These inventories cannot establish semantic coverage.
  Full workflows were waived. The separate K06 comparison targets the
  earlier point ownership change.
* Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
  against archived evidence, including 40 failures, four controls and
  the R7 leak records. No new CORE case or upstream rerun.

Local evidence branch `rustdoc-joint-form-review-20261230` at
`29c89d8562ca670b80fd1b9e8abdaae790044895` retains
`docs/evidence/2026-12-30-joint-form-review` (84 files, 285,951 bytes,
digest `decdcce4dba70d1500805203a2212defbea77b65ed5a32e95c324d6b4a22053d`).

## Allocation probes after unwinding (30 December 2026)

Hypercurve's test helpers own refusal and cancellation injection for
proof storage (P6, P35–P37). At `c2becc5af`, a caught panic before a
plain allocation left both the refusal and counting probes armed in
separate runs. A second probe could also replace the outer request.
After protecting the allocator, two more red tests showed that the box
fixture could still deny the next query or change its target from
the upper corner to the lower one.

* The workspace guard now borrows the test thread's active slot.
  It clears that slot on unwind and returns any unused request on
  success. A second request for the same occupied slot panics after
  restoring the original. Separate slots cooperate so the box can
  select a corner before arming its exact allocator layout. The row
  probe matches plain allocations only. The benchmark also counts
  zeroed allocations and resizes. Checked successful retries, the
  outer skip, the exact prefix count and the original workspace test.
  The four new regressions require panic unwinding.
* Reviewed collection reservation and owner publication through the
  rational grid helpers. Reserving vector slots cannot cover storage
  inside an element. A rejected extension leaves the destination
  unchanged. The proof collector checks work even for an empty row.
* Checked closed box inclusion and overlap, strict extrema, optional
  envelopes and preview comparisons. Arc bounds include cardinal
  extrema on the sweep. A geometric decline can use a conservative
  circle envelope that also covers unverified endpoints. A refused
  corner blocks publication. The new retry checks (1,2) and (3,4)
  as the exact bounds of (1,4) and (3,2).
* Read both K06 contact routes through their comparison and timing
  loops. Agreement checks a unique counterpart in each direction
  with both point predicates. It does not compare tangent evidence.
  The initial watchdog excludes point comparison and timed samples.
  Corrected comments about trace repetitions and line intercepts.
  No changes to geometry, deadlines, benchmark samples or public APIs.

Read the following 2,712 lines in full. The workspace guard replaces
a recorded version. The other two files gain explicit versions here.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/k06_selected_field_bench.rs` `c7f193dbf9b7e99b2678c7c29ccdd867e91a6edda5cc508be41f0013908700fc`
- Whole-file SHA-256 `crates/hypercurve/src/bbox.rs` `d3b94ae1751ee6a2dc27b03231f4296f710104e739ae0455df53a7f115a28c77`
- Whole-file SHA-256 `crates/hypercurve/src/storage.rs` `c8ac6bc1d41b7cb6443db9d92c205758484a853f653598043609c31141ebb884`

Default and traced SVG runs each passed 31 focused tests and skipped
the two ignored release drivers. The optimized selection passed 137
tests, including the 124 names from the caller scan. These selections
overlap. Hypercurve library and test Clippy and workspace formatting
passed. Nightly public and private docs passed with warnings denied
at defaults and all features, including links, exports, derived methods
and fields. The all-feature test build passed with 3,474 local fields
and 3,797/3,797 documented test registrations. The reviewed source
check now covers all three files.

The source scan found 103,321 literal docs in 105,163 declarations,
1,839 inner docs, three README inclusions and 1,284 documented locals.
All 115 integration digests matched. Full workflows were waived.
The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) matched
archived evidence, including 40 failures, four controls and R7.
No new upstream finding or rerun.

Local evidence branch `rustdoc-allocation-scopes-20261230` at
`163b8f298b44000e58bc269f50feb9bea0628edc` retains
`docs/evidence/2026-12-30-allocation-scopes` (56 files, 144,567 bytes,
digest `5fb89c8ad9d04c53157062be5af6ad37053840174d0b36181898e7a45399b645`).

## Main integration review history (30 December 2026)

Reconciled the [incoming reviews](rustdoc-audit.md#main-integration-and-expanded-repair-scope-28-november-2026)
against the [source register](rustdoc-integration-status.json) at
`0711f449c`. The bullets below index the existing authored-file reviews.
They do not assert a fresh read of these 77,502 lines. Each path retains
the feature, generated-code and testing limits in its `generated_scope`.
In particular, the Perf Atlas records distinguish authored code from
derived methods, thread-local expansion and generated test harnesses.

**Review identity.** Compared the first parent of `a67cb483f` with
the merge tree. Excluding the ledger and the register itself leaves
115 incoming paths. Checked each merge digest directly. The previous
per-entry test accepted empty input, an omission, duplication, a
replacement, an incorrect merge digest and a missing pending path.
The new test pins the sorted path and merge-digest pairs. Reordering
and reopening a review still pass. A wrong current digest still fails.
All 27 scope tests passed. This change concerns audit evidence under
P35–P37. It changes no Rust source or geometry. Full workflows were waived.

**Historical check.** Read 980 register snapshots on the first-parent
history. Matched all 233 completed Rust path and digest pairs at the
commits recording them. Checked the 146 commits that touched these
68 sources between the merge and the checkpoint. Five changes preceded
corresponding register updates. The later confirmations at `b2a80ce85`,
`d757024ad` and `70bfb733f` cover the recorded versions only. An
intermediate edit does not inherit its predecessor's review. All 68
current sources match the last completed records. Only 18 still match
their first completed versions. This recovers 68 explicit Rust digests
in the scope scan, bringing the count to 145 of 3,575. Absence of a
digest still does not establish absence of a historical review.

Local evidence branch `rustdoc-integration-history-20261230` at
`84aa0f968697e9abdf7588476290de11eac796bd` retains
`docs/evidence/2026-12-30-integration-history` (22 files, 83,189 bytes,
digest `d07c34e72807b3fe169732221d4ac0f85f5494d305947b0844d3eee52b8ecbb8`).
The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) still
matches the archived 40 failures, four controls and R7 leak evidence.
No new upstream case or rerun.

- Whole-file SHA-256 `crates/hyperbrep-io/examples/perf_atlas.rs` `a86ebcbfcf5aff8c18fea83b5a95990d5274230f1dd8c3d696ba0c2c7f95bfc2`
- Whole-file SHA-256 `crates/hyperbrep/examples/perf_atlas.rs` `9fb34fc39457a27dceb3fe4e7f589bde5998300a515be7abcaf658a130c7a96f`
- Whole-file SHA-256 `crates/hypercircuit/examples/perf_atlas.rs` `98457815a39705d8619cc76593a87aa7e5451947923ab41a2f94ce7a0a50defb`
- Whole-file SHA-256 `crates/hypercurve/examples/perf_atlas.rs` `d5787266df805fc292db100d2fab93ec78f18debfa16d4a85165a61cc80fabd7`
- Whole-file SHA-256 `crates/hypercurve/src/interval_ranges/tests.rs` `b573e7f7af2717811dea2e4e6224992835a3c4cdfbc38ea43ce8b03999b2fe75`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton.rs` `bb1d78fa098f0201ff654b340fedf9cc260776343b99ee1db5297d9d7b0f5337`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/line_builders.rs` `da686a1f421bbc15d7842a1701632d6a53af7385e017c461982475765745c7fe`
- Whole-file SHA-256 `crates/hypercurve/tests/straight_skeleton_radicals.rs` `f20e4a34c12c24dbf260570d338125d09412585a54958ec88f00b9fff9f1bdad`
- Whole-file SHA-256 `crates/hyperdrc/examples/perf_atlas.rs` `ee8b156cbd8cdf98b1f86b260b07cd0459693408f37194d7fef3144c35ede74e`
- Whole-file SHA-256 `crates/hyperdynamics/benches/flow_noise_evolution.rs` `051f81cc4e766cabe2bdd69e4949e57a0afb58425f67c6f623487b890f7cf051`
- Whole-file SHA-256 `crates/hyperdynamics/examples/flow_noise.rs` `f9d2da3ccb9a0bd1ed692d983c8141ed71b4a955929e0f75e3485244a5030e4a`
- Whole-file SHA-256 `crates/hyperdynamics/examples/flow_noise_evolution.rs` `2ae65dd11c0a9253d2daf5f03e9a7cf5bf720079ef47ecbb21d0c7ce1fa4e321`
- Whole-file SHA-256 `crates/hyperdynamics/examples/perf_atlas.rs` `8d1d9b85ff6b8461888e9d49100800174ac672162c0ac5a6c410b9f150ddac23`
- Whole-file SHA-256 `crates/hyperdynamics/src/field.rs` `ea9afdc69a8fbb807585ea6ce7d778bd07043a139cc69c132b78ba3e979f00d5`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/qr_evolution.rs` `0fc0e667530bd9f67ce0dcd079f83e4eb81ad756cf17ef99f3d53eac950add5c`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow.rs` `a97d1964df6aec059a19745e38d4e54d1144a43095f5ecab8caa65ee2dab5333`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/noise.rs` `b38a55da730e8003eb681714a9345212a84d02f53737e28c773ce65631bdaaa8`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/noise/evolution.rs` `bb8478f70c3ea554593e12b6eb967f55c3258853959275387bbdcb91759e4695`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/orders.rs` `e66a17dcada66cf2da2e83a7d7ce57bc83206f2ad8d9ffabeeefae11c3655662`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_recurrence.rs` `b371b86ec183ac665c1862af9f17464fbcd670bf98b8abe504e53984904bffb8`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_evolution.rs` `8f732f021e0dfbbf9a044ef8ce9747dffabc8352acbc7b6385b8b378a38f0466`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_witness.rs` `2a34df13b68ca6a1971eb4817934f80abb728da6aaa8b6f8a309e8ad4e370f3a`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_sensitivity.rs` `a34a0c35164af4cc0a6d6a9aa4afc559182f2cb3b11db52107f761b3b2b37adb`
- Whole-file SHA-256 `crates/hyperdynamics/tests/qr_evolution.rs` `0c67c62374e49a80e7ce558561f40d39efbcb2253952813db635524754d83084`
- Whole-file SHA-256 `crates/hyperevolution/examples/perf_atlas.rs` `3617d944defab6c5f194d342ec7f49c814b96704beedee841f9ec89d68dfa600`
- Whole-file SHA-256 `crates/hypergraphics/examples/perf_atlas.rs` `12c2ec9f7d9a33218fe407c9b0ca367627b7a974b522c4f0711122256e389d2f`
- Whole-file SHA-256 `crates/hyperinterval/examples/perf_atlas.rs` `d2c10a04210200599b0d0e6b26e3d75f8a823240d8c8259181f9831a66c86cac`
- Whole-file SHA-256 `crates/hyperlattice-interval/examples/perf_atlas.rs` `28aedf30dbebcbf49439fe59b3ab4365310b54cf9b584c467d79725f46fd4cdc`
- Whole-file SHA-256 `crates/hyperlattice/examples/perf_atlas.rs` `5f2751cb10894ebf79d866201612f80644274f5e1e498d2d289cbfca050b7da7`
- Whole-file SHA-256 `crates/hyperlimit/examples/perf_atlas.rs` `e8e4d8406dcc5c20108657c5e7b29fb463741b9ab2ce9a7bce87803fe422c794`
- Whole-file SHA-256 `crates/hypermesh/examples/perf_atlas.rs` `10b3db989b45d949b5ab47307e1ec29a13c08c8c781bcb87068ded88f1f5eff7`
- Whole-file SHA-256 `crates/hyperpack/examples/perf_atlas.rs` `2f9133b4e50335461a925d0006b77108d3511862fa3c23336f64b68526ae2532`
- Whole-file SHA-256 `crates/hyperparts/examples/perf_atlas.rs` `8798408afe9f72e490bb2859de9d7bd9335f7cf126a3af1ef7949ff626498889`
- Whole-file SHA-256 `crates/hyperpath/examples/perf_atlas.rs` `a9bb58c507d796ec4cd664bc5a9fa34e32d41a3f16fad03a75f867365d3be8b3`
- Whole-file SHA-256 `crates/hyperphysics/examples/perf_atlas.rs` `e620cf8baf3894d65fc3cd7f19a7fafc819f493b64ae936727515fe7dcefb5a5`
- Whole-file SHA-256 `crates/hyperreal/examples/perf_atlas.rs` `fc95acfaeb8575aef075d2d07ecaef898539063445003a5c38c56905bfa384b4`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/construction.rs` `baed30eec6bf46bcc34c0e226472c9811dc9e1e628f5aded9bafca915e2d188d`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/ops.rs` `d8515d144584a4bd1c9feb08d61fb54dda70db1328af76557ecc70a5e349e46a`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/representation.rs` `a590bbc0d566e1349ebb824f3df2ce0d47ee4b955b461e5dd1fc256861829ce6`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/retention_tests.rs` `c285c38c2966f00170f65ae33b38305c683ae45537b7c3ba826fab0881e1fa63`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/squares_powers.rs` `ce479ff9365916a6859fa97022caa30cac4fdf4da04a050c6c3839f852906197`
- Whole-file SHA-256 `crates/hypersdf/examples/perf_atlas.rs` `bfd643a5d9f4e7722b11e37adf338b740e0dbd540c7d9db8c9958d8e6acb55dc`
- Whole-file SHA-256 `crates/hypersdf/src/interval.rs` `7fdf90d103e7d8c2024a7d22b5de16c7b2322cb6dfbb8d675410e907751d7c55`
- Whole-file SHA-256 `crates/hypersdf/tests/torus_enclosure.rs` `459f66b5d1d1718044f41859655a17abdc70f3f5bdc6d70a9bfc078ff7091080`
- Whole-file SHA-256 `crates/hypersolve/benches/support/benchmark_report.rs` `56167e10ce11862f71c71b78cf43b49ee791561a78624d6a04e5ab05a473967e`
- Whole-file SHA-256 `crates/hypersolve/benches/taylor_composition.rs` `437f9a93bb6dc9e42953972d59c048ef6ed3468b1a3c507d93fa444d8dd5da39`
- Whole-file SHA-256 `crates/hypersolve/benches/taylor_model_orders.rs` `390922ec984bbab24b036a23860abd0a1cb071cf898aafa45bcd63d459aa0159`
- Whole-file SHA-256 `crates/hypersolve/benches/taylor_polynomial.rs` `c3423aa2ca1b5377b4a5b451f0f3daca97e48dcb35ea4adb4386686d7c1c1afc`
- Whole-file SHA-256 `crates/hypersolve/examples/perf_atlas.rs` `64938b791f301dc483d7ed8ce8f1a7fdb947043be73fc3029e7abddef4ce2ed6`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `53f240fc04eaf9fd706b90ec429384396e9c2e9775b6191718b29b28a282b930`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor.rs` `bc73f2f7d5925913afcae72965c1db4e552a07b635985ff230274a7529289602`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model.rs` `e3df117e2bfc37461046af9d3c771fdae665639bd506c8f82939fe61c4d14fd4`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/affine.rs` `690911207150d9957e1bf5c671ea0b1849792f56efc46395b06632284588c3e9`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial.rs` `ad3be09bdb0c95df2c2d8728f8b1bf113a32918e3b99728fdb9d4d4a8c8d371d`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/composition.rs` `a522c2438a604116af8391664bc15d2718ac592f27e440420ed14170e65f18b6`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/recurrence.rs` `d357237a059f4d68a1d3b35e802363e10e44b6e52c04f9c74494aae906058dd0`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_mean_value.rs` `ca4a2f03271b9166ade0eca518479943d2d4d44baa31ffea5c87bc8785503c93`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_model.rs` `468c8f4ebeb2444e12df2f724928c4324afdb8aaf7547a99b7cc4e25b854aa52`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_ode.rs` `61ae10c39aef10f26b3b1e13b9b92344ec12f38d4b2dfceaf152a4bcb6a2dc41`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_recurrence.rs` `6a8d585a1e9b205c6644580f1aacedf34778e9f12470c25923c39da565d4092a`
- Whole-file SHA-256 `crates/hyperspatial/examples/perf_atlas.rs` `710810c604d76c55fbec758ee2fa54ff97b5a4d3cdffe184f8a214328c78ede9`
- Whole-file SHA-256 `crates/hypertri/examples/perf_atlas.rs` `335daa0362ebe06cf34dd7d620952ba29d3c529b0ab31652961153995809775b`
- Whole-file SHA-256 `crates/hypervoxel/examples/perf_atlas.rs` `26992dc68563e6e605f390d6962434812d868742b6591c222f7dd4f93e004d6a`
- Whole-file SHA-256 `crates/perf-atlas/src/lib.rs` `53948493e9797b281004825baaca90ef86be418079939660481ac7e7f71fdb85`
- Whole-file SHA-256 `crates/perf-atlas/src/memory.rs` `5d0e64fa1c8734d798c75a616c004360e89ded6a56119553931deb5e7ee23049`
- Whole-file SHA-256 `crates/perf-atlas/src/stack.rs` `dcca3fefcdf12957b48dc220db7eb42b39742afaa3e5ce67909c16dd05045211`
- Whole-file SHA-256 `crates/perf-atlas/tests/resources.rs` `830a7f4c08c84dc51928ad919ddbcd28cd1db8583cad1376487337d418a67df1`
- Whole-file SHA-256 `examples/perf_atlas.rs` `63a5a6c80fe1266b1876440e3b3aa48d5b635e416b55fca186ac5de07938691a`

Read all 559 lines of the updated scope test and traced the index,
reference and digest checks into the scanner. The isolated fixtures
cover linked worktrees, changing ledgers, malformed paths and worktree
edits. The manifest check includes nested and excluded packages.
The new register check uses merge bytes as a fixed historical baseline.
The existing check still compares current review digests separately.

- Whole-file SHA-256 `scripts/test-rustdoc-scope.py` `19c2ee7770312c697f0af5c1a2e7ee440e860b58c509c4d322cbbd93cb510eec`

## Perf Atlas outcome diagnostics (30 December 2026)

Perf Atlas owns callback completion, diagnostic selection and resource
reporting (P6, P8–P9, P35–P37). At `a12f323a4` a failed tuple or vector
could take a diagnostic from an earlier success. A test member that
rejects failure queries after success panicked. The corrected traversal
rechecks each member's stable completion status and takes the first
available reason from a failure, skipping silent failures. This can
add status calls on the error path. No change to success notes, shape
aggregation, timing policy or geometry dispatch. Pair, vector and nested
witnesses include failures without reasons. The writer must retain
`error` and `invalid` in timing and resource modes and a false completion
bit in the resource record.

Read all 2,762 lines of the following versions. Followed the first
timed callback, warm-up, fresh resource measurement, ceiling stops,
result destruction and JSON output. Reviewed affected test sites in
the benchmark report, Criterion reader and binary reader and retained
fuzz module separately. Those site checks give no whole-file credit.

- Whole-file SHA-256 `crates/perf-atlas/src/memory.rs` `5a0b3d6cebfefd1494788aba5cf4dcd19549ee670b98dba896ceed5226ee56ed`
- Whole-file SHA-256 `crates/perf-atlas/src/stack.rs` `7a7d72658dc5d37c4f43b1b2c3885c457f3bf1500274f6d2e55c1c4b33937a90`
- Whole-file SHA-256 `crates/perf-atlas/tests/resources.rs` `8af47e33d370295683ebe697cdb9c573658f36df2b0688a5462a8e2c98296ba3`
- Whole-file SHA-256 `crates/perf-atlas/tests/support/mod.rs` `dc14498dd553e41592da1917f6e6294e5454d260c7c02d671876aecfacccac6a`
- Whole-file SHA-256 `crates/perf-atlas/tests/ceiling_outcome.rs` `35315538d8dd11f31614705af70ecb08fc7d16dc45a6b3c1ce25b5037f796c5e`
- Whole-file SHA-256 `crates/perf-atlas/tests/residue_windows.rs` `ae0a25476a3fe80474e7a549e9a88b8677c0fef1649a64c6247daa262e1a0151`
- Whole-file SHA-256 `crates/perf-atlas/tests/success_notes.rs` `77160a4d350e03b8e33b1f3a32ed6ae711da1ab4718d39ca959f472e4bd92285`
- Whole-file SHA-256 `crates/perf-atlas/tests/time_ceiling.rs` `789756493e85f0d43d8adbf919e569c8559783613f0637838b29da4ecd2f31c8`
- Whole-file SHA-256 `crates/perf-atlas/src/lib.rs` `658c0d8c16c08bb6b5ff54beb598735caf8a080e9e55c350adceb4a8f855f216`

- Heap counters measure changes during active windows. Live bytes at
  return clamp to zero. Residue adds the signed drop change before
  clamping and excludes intervening diagnostic work. The retained
  buffer witness checks 4,096, 2,048 and zero bytes. Reviewed the
  generated thread-local key and storage lifetime, four allocator
  entry points, Mark and Heap derives, including equality of all five
  counters, and the 16 unconditional success implementations.
- Native stack probing estimates touched pages relative to the baseline
  and excludes the guard. Unsupported probes preserve the callback and
  report absent depth. Five focused Miri tests exercised that fallback,
  residue and composite failures with isolation disabled for host file
  access. They cannot validate native stack page residency.
- All five report test binaries and all-feature library tests exposed
  temporary directory failures on WASI. The tests now reserve unique
  paths under a writable preopen and check report cleanup. Library
  tests share a directory helper. With paths repaired the intentional
  panics aborted WASI execution. Panic recovery assertions run on
  unwinding targets. Ordinary returned errors run on both targets.

Linux and wasm32-wasip1 at minimal and all features passed 111 test
executions including host doctests. Node supplied a writable preopen.
Optimized all-feature Linux passed 43 tests. All four host feature
sets and all-feature WASI passed all-target Clippy with warnings denied.
All 23 workspace Atlas examples compiled with all features. Ten renderer
tests and workspace formatting passed.

Nightly public and private docs with warnings denied and test builds
covered all four target and feature pairs. Checked 550 link pages,
222 derived entries, 784 field checks and 107/107 registrations against
expanded harnesses across 24 binaries. Counts include repeated views.
The repository inventory found 103,325 literal docs in 105,172 parsed
declarations, 1,844 inner docs and three README inclusions. All 1,284
block locals and 115 integration hashes matched. Full workflows were
waived. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matched archived evidence including 40 failures, four controls and R7.
No new upstream case or live rerun.

Local evidence branch `rustdoc-atlas-probes-20261230` at
`796e6b020751343a5843d1e79c91f7e691b5ed70` retains
`docs/evidence/2026-12-30-atlas-probes` (116 files, 488,724 bytes,
digest `e63ec6ba12e75b74d848f38f738623c5cebccc723635e53b3ee9f40e3619fd50`).

## Torus and Taylor test harnesses (30 December 2026)

Reread all 400 lines of these integration fixtures and checked their
generated code. Both replace existing versions. No kernel changes.

- Whole-file SHA-256 `crates/hypersdf/tests/torus_enclosure.rs` `2a8360a54e3b2d033ce31e66a1c6817bf1d2554af6d503717cc9cfdc5859cf60`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_recurrence.rs` `01d98b50f763d417eb77e602da0d37ff93428b7cf858c30956c4bd90a50529e2`

Two missing acceptance checks at `b7de8a411` concerned certainty and
composition (P9, P17, P19, P30).

- Hypersdf classification can retain a location independently of
  certification. Require certified evidence on all the ring and spindle
  queries, including the point intervals and the offset. The ring
  report must retain sign equivalence. For squared radial coordinate
  u and axial square a the ring polynomial is (u + a + 15)² − 64u.
  It increases with a on the fixture. The minimum at (17, 0) and maximum
  at (37, 1) give −64 and 441. The spindle test at u = 1 instead needs
  the axial stationary point at a = 9 between positive endpoint values.
- Hyperdynamics paired accepted segments by index. Equal lengths alone
  cannot show that coefficients refer to the same time spans. Require
  strictly advancing contiguous segments from zero to 1/4, consumption
  of each method's own previous endpoint, agreement of both time bounds
  and the reported final box. Keep coefficient, remainder, endpoint
  overlap and width assertions for rotation, quadratic and time-dependent
  growth and the guarded quotient. The two schemes can give different
  valid boxes. Overlap alone cannot certify either method.

Each test generates a descriptor with name, source span, integration
kind, no expected panic and no ignore flag. Its static wrapper invokes
the named function and passes the result to libtest. The generated main
passes all descriptor references to libtest and returns its exit code.
The test listings matched all 24 registrations across eight builds.
Checked the structural equality marker and generated discriminant
comparison for Widths. This compares the two width rules by variant.
The inherited eq prose rendered on all four private enum pages. Raw
JSON lists that member without local prose. Raw private Rustdoc excludes
test functions. Checked 72 raw pages and 96 supplemental pages with the
test attributes removed in disposable copies. Compared the rendered test
prose to source. Used original builds for expansion, listing and execution.

Linux and wasm32-wasip1 at minimal applicable and all features passed
31 native and 30 direct guest tests, including adjacent Taylor evolution
cases. An initial direct guest attempt to launch child processes aborted.
With the repository conformance driver a native parent compared reports
and budgets from two fresh WASI guests. Verified both receipts. Node
reported experimental WASI support. The two reviewed targets passed
Clippy with warnings denied in each configuration. Workspace formatting,
1,284 block locals and 115 integration hashes passed. Literal docs covered
103,325 of 105,172 parsed declarations with 1,844 inner docs and three
README inclusions. Full workflows were waived. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) still matches
archived results. No upstream rerun or additional case.

Local evidence branch `rustdoc-torus-recurrence-20261230` at
`59683115a27b2e11201ac01943fdc5485af5822c` retains
`docs/evidence/2026-12-30-torus-recurrence` (62 files, 155,677 bytes,
digest `4ecaa7e816f2549a59564b68ac993d5be5b5fdc939dfcfcd604786ae42c0f2e0`).

## K06 release recheck (30 December 2026)

The two ignored Hypercurve release diagnostics passed in 5,798.36 s.
The already running executable used the point changes committed as
`7b91d601d8f175fe64d7cd3ee8f03dbe6f87c817`. Verified the full
diff from `7a23caf75` against the archived point-only patch. The release
result predates later cancellation and allocation probe changes. The
four focused controls passed at `c2becc5af` both at defaults and with
SVG and tracing. The two release diagnostics were ignored in those
control runs.

The [16 December traced run](rustdoc-audit.md#hypercurve-k06-contact-benchmark-16-december-2026)
certified 14 of 18 cases. The four shifted ellipse cases were incomplete.
The recheck with `dispatch-trace` certified 18 of 18 with the same
120 s initial allowance per route. Strict and approximate-512 policies
both yielded these counts from two full-circle sections per line.

| Fixture | Center | Above | Below |
| --- | ---: | ---: | ---: |
| Square-root center | 1 | 2 | 0 |
| Cubic cusp | 1 | 1 | 1 |
| Ellipse cusp | 1 | 0 | 2 |

The general route took 82.712, 94.859 and 95.945 s on the three initial
strict ellipse calls and 82.967, 94.876 and 95.807 s under the other
policy. The largest printed initial kernel time was 0.014 s. The
watchdog excludes setup, exact matching and repeats. Each timed point
list also had to match the initial certified kernel contacts, with
one-to-one correspondence in both directions and agreement of both
equality predicates. Only positions were compared. Half selection
borrows the kernel predicate. Parameters, tangent signs, general curve
closure and a bound on total work remain outside this comparison.

Tracing used one cold sample per route. The slow general ellipse calls
had no warm samples. General cold allocation totals for these six calls
ranged from 166,476,241,252 to 174,490,997,780 requested bytes per call.
These totals include repeated allocation and do not measure peak memory.
All 18 paired trace lists matched across policies, while only eight of
36 matched between revisions. This shared-host observation cannot
attribute the change in completion to a particular edit (P36–P37).

[Hypercurve performance](../../crates/hypercurve/PERFORMANCE.md#agreement)
previously described all three cases as symmetric shifts of the center
line. Verified all nine source tuples at `88bdf6e16`, `7b91d601d` and
`509513dee`. Only the cusp fixtures add and subtract 154/1024. The
square-root intercepts are −241/1024, 1 and −1. The checkpoint regression
failed before the exact table and all five checks passed afterward.
Read the 142-line script including its decimal median, overlap,
context ratio and heap checks. Reviewed the K06 section separately.
Full workflows were waived.

- Whole-file SHA-256 `scripts/test-hypercurve-checkpoints.py` `6efe72e181981780ac08d77c4c7572c5e801073c714b1a0bfb87b6fff620ab97`

Local evidence branch `rustdoc-k06-recheck-20261230` at
`6a9b5c2f626de3f598016a0bb24d0ba81430d0e7` retains
`docs/evidence/2026-12-30-k06-recheck` (16 files, 73,343 bytes,
digest `092de3be8aa53cba398360693dc52b4a9724dfcf7cb26d50186ef3a29f8e4b19`).

## Tangent storage and evaluation guards (30 December 2026)

Hypercurve owns derivative construction, proof storage and evaluation
(P6, P8–P9, P17–P20, P30, P35–P37). At `98dede2a9`, nine focused
tests exposed unchecked storage or a refusal at the wrong operation.
Three further tests on the same parent exposed the native derivative
list and two optional predicates that lost resource failures.

- A scalar tangent projection needs a checked point. At 1/2, scaling
  `(t,1)` by −2 gives `(−1,−2)`. A retained expression keeps the selected
  parameter, both numerator rows and the original denominator. Reversing
  twice restores the definition. Refusing a row or shared owner cannot
  select an alternate proof. Interrupting a second derivative leaves no
  new partial jet in the cache. Previously completed prefixes survive
  failed extensions.
- Native, cyclic and retained charts reserve the final vector list.
  The mapped chart multiplies order k by its scale to power k. At 1/4
  in the chart `(2t²,4t²)` with scale two the first two derivatives are
  `(2,4)` and `(16,32)`. The graph `y = x⁶` at 1 gives `(1,6)` and
  `(0,30)`. A refused joint point box blocks the result.
- At the positive root of `2t² = 1` on `(t,t²)`, the left offset by
  four has speed ratio `1 − 8/(3√3) < 0`. The direction has negative
  components. The exact magnitude remains unavailable through the
  coordinate view. A zero ratio still represents the zero vector.
- Both incident radial components travel together. A failed similarity
  leaves no cached transformed parameter. After scaling by two and
  translating by `(3,−1)`, the selected chart argument still lies
  strictly between 3/4 and 1 by `2t⁷ = 1`. Cancelling the center in
  circle derivatives preserves inherited qualification.
- On the line `x = 1/2`, the ordinate u of the selected point satisfying
  `2u³ = 1` recovers the original point by incidence. A refused grid
  stops replay. A denied base parameter during a unit-range proof stops
  denominator validation even for positive weights. Exterior parameters
  and mathematical declines still permit a polynomial denominator proof.
  Both line and weight shortcuts use the same checked membership test.

Read all 5,636 lines of the following versions. Four replace earlier
digests and five are new. In the six other changed Rust files, reviewed
only the affected constructors, methods, callers and tests.

- Whole-file SHA-256 `crates/hypercurve/src/curve_vector.rs` `a1956b6ff4bd89d74644779aa525ca98fd429f6c7cb43cf24d06687d54d03cd2`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_differential.rs` `3e8b848b45bba628e351b144a42334fc777c3348c4ebb900789c6777b5b1ee79`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/incident_point.rs` `eee77cfe6f0f7e7a17612e5b09528359372b561b1ad35dd1e9240e32e787c248`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/differentials.rs` `4823124bf186f7c785ebff1d763899b277d571c71a979744843e19e57239e1bc`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_algebraic_image/quotient_tests.rs` `22e37d2cac1beafa1df1dafb7a8d3c7c5b5f892446d4acfb08e7e6c0968af873`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_algebraic_image/budget_tests.rs` `494c2edcef9912f636b0a4ea1a9d18ca8108f040b8fda572536db83e925abd9f`
- Whole-file SHA-256 `crates/hypercurve/src/selected_query_scalar.rs` `9e40edfa410cce34d366081e18bdbe7226c33fa9f0f1f53eb2db5313826a23f3`
- Whole-file SHA-256 `crates/hypercurve/src/curve_evaluation.rs` `b391daf330933765730e9a741ad589cab7592dbd54cc11f597d02247802e02dc`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_tests.rs` `1df33739b25c5ceddcfa18e1a3055aafcfa74c14dbc3e7afdaed8128bdcc4fa5`

### Checks and limits

The first test inventory and source scan rejected an undocumented vector
test module. The expanded test check now requires five additional source
files. Removing their registration paths or their module prose in memory
failed as expected. Default and all-feature public and private Rustdoc
passed with warnings denied. The all-feature test inventory covered
3,807 registrations and 3,474 fields. The library inventories covered
3,317 and 3,451 fields. Derived method pages, introductions, exports,
private helpers and links passed. Of 105,186 parsed declarations,
103,339 had literal prose, 1,844 led to inner module docs and three
included READMEs. All 1,284 block locals and 115 integration digests
passed. These checks measure presence and consistency. Semantic review
continues.

Linux passed 135 default, 140 traced with SVG and 143 all-feature unit
tests plus 152 tests across ten integration targets. Selections overlap.
A first WASI run caught a host-only layout coincidence. A trace showed
the 56-byte request belonged to the shared base parameter. The test
now refuses that type directly on a cold selection under each policy.
19 focused WASI tests passed using Node's experimental runner.
Formatting and traced SVG Clippy for the library and tests passed.
The owner waived full workflows. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) still matches
the archived reproducer and controls including R7. No new upstream
finding or rerun.

The [development probe](feature-tradeoffs.md#checked-tangent-storage-30-december-2026)
retained 16 fewer bytes per derivative pair on this host. The incident
pair uses the same strong-only ownership strategy. The outer angular
cut still needs a weak inverse for cycle-free replay. Stable Rust 1.100
rejected `std::sync::Arc::try_new` with E0658. This batch does not
establish fallible storage for the outer cut, chord translations,
arbitrary scalar internals or the whole operation graph.

Local evidence branch `rustdoc-tangent-storage-20261230` at
`a85508f66bbe82b5cf0e03bcc4cfd2c65f19c128` retains
`docs/evidence/2026-12-30-tangent-storage` (130 files, 620,072 bytes,
digest `13c6bb1b98cc09290b12b3772bf0c153368da771a37602f4b1991e5b943e7493`).

## Chord endpoints and affine forms (30 December 2026)

Hypercurve owns exact endpoint transport and reconstruction (P6,
P8–P9, P17–P20, P30, P35–P37). At `479ed998b` translation could
succeed after a refusal constructing the source power basis. A second
lookup silently retried the same work. Two other tests missed the
intended reservations on represented and selected coordinates. Two
more failures during the audit exposed unchecked point creation for
constant forms and level lines.

- Retained rational rows are borrowed together. Distinct projected
  denominators decline the shared chart. Failure to build a deferred
  basis travels through the fallible accessor. Chord transport reads
  the chart once, checks copies and arithmetic rows, and retains
  the selected parameter and denominator. Diagonal coordinate
  transformations also check the represented root copy.
- At the positive root of `2t² = 1`, `(3t²,3)/(1+t²)` gives `(1,2)`.
  Translation by `(2,−3)`, scaling by −2 about `(1,−1)` and the map
  `(x+2y+3,−x+y−1)` give `(3,−1)`, `(1,−7)` and `(8,0)`. Check all
  seven slots in each row, including trailing zeros, then rebuild
  the point from its definition. Refuse the 7, 9 and 13 matching
  reservations individually, cancel during the third copy and retry
  under each policy. Also refuse each of the three cold source rows
  for `(2t,t²)`. Translation still gives `(2+√2,−5/2)` on retry.
- Refusing the second represented point leaves the source chord
  usable. For a selected displacement `(1−2t,2+2t)`, the exact
  comparisons against `x = 1` and `y = 2` give less and greater.
  Both comparisons and the constant image `(7,0)` stop if the
  required represented pair is unavailable.
- Separate parent and revised probes on Linux x86-64 agreed on
  cumulative allocation requests and bytes per warm map in both
  policies (9 and 2,832, 11 and 3,504, 15 and 4,848 respectively).
  All three traces gave two exact rational comparisons and no
  approximation events. The tests pin those counts and 14, 30
  and 42 exact rational products. This measures only these cases.

Reviewed all 1,423 lines of the first four files below. For the last
four, verified the parent bytes against prior whole-file records and
reviewed each changed line and its context. The other nine changed
Rust files have partial review only.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/endpoint_tests.rs` `1658d0f1d5800e5419edb8134d912f35905d2dd3888e8b79fcb8ad9394144ab8`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/endpoint_transform.rs` `f71504eb77fc4310517aeab7f91439a87271ac5e23880cfa5fb7ef5c9fb6549c`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/affine_form.rs` `130515bd01e19f2135fee02efe1a18f27b86fce24de53041fc6997df9bf7df1f`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/normal_replay.rs` `fb26ff7e5240c4e748af77c4ba9ce7920b134f3893b7732e37aba7b038511264`
- Whole-file SHA-256 `crates/hypercurve/src/curve_evaluation.rs` `89ea63455378320910d0e9fd6de352185a9ac9ab86f843a0d73d1688e867be48`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/definition.rs` `6135070ace5da99ac473f41e0fd52235e1a506ffca8ae65d9e2620424bca9b6d`
- Whole-file SHA-256 `crates/hypercurve/src/endpoint_image_tests.rs` `810ddf4189c8af48912588c7a84ee1a7e3ad96b06f7dc4250e0d3026712ad333`
- Whole-file SHA-256 `crates/hypercurve/src/selected_query_scalar.rs` `6f3f36311bc90090b6c0a6d4adde7ba7b5efb6a906c3559493f6811ccce80377`

### Checks and limits

Default and all-feature public and private Hypercurve documentation
passed with warnings denied. Library inventories checked 3,317 and
3,451 fields. The all-feature test inventory checked 3,812
registrations and 3,474 fields. Derived pages, public exports,
private helpers and links passed. Removing either test source path
or any of the four module descriptions in memory failed as expected.
Of 105,196 parsed declarations, 103,347 had literal prose, 1,846 led
to inner module documentation and three included READMEs. All 1,284
block locals and 115 integration digests passed.

Linux passed 147 selected unit tests in each of the default, traced
SVG and all-feature builds, plus 202 tests across 16 integration targets. Node's
experimental WASI runner passed 21 focused tests. Selections overlap.
Formatting and traced SVG Clippy for the library and tests passed.
Full workflows were waived. The
[CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) still
matches the archived cases and controls including R7. No new
upstream finding or rerun.

The optional strict line certificate still discards a basis error.
The affine recipe simplifier can retain the current expression when
a pullback fails. Review these paths and the fallback from recursive
to selected chord projection for lost resource failures. Deferred
cusp and parallel translations and the weak angular inverse still
need separate owner checks. This checkpoint establishes neither
universal fallibility nor full semantic Rustdoc coverage.

Local evidence branch `rustdoc-chord-endpoints-20261230` at
`ca86b5eb69fb06094f7f01f36ea3efd27ee0c63d` retains
`docs/evidence/2026-12-30-chord-endpoints` (67 files, 255,632 bytes,
digest `3939b46c4b1f9b5e6b0ac4776313304a8eed9e8140cad6b3751de8c029e82de8`).

## Recursive parameter identities (30 December 2026)

Hypercurve owns exact affine queries, recursive selections and the
evidence needed to reuse them (P6, P8–P9, P17–P20, P30, P35–P37).
At `412485358` a refused power basis left a lifted expression in
place. A refused recursive projection could still yield a decided
parameter via the selected chord path. Two more parent tests missed
the intended reservations for the midpoint and chart. Later tests
caught unchecked scalar storage and cancellation during construction
of the final view, insertion of equality evidence and publication of
a crossing list.

- Affine reduction now propagates failures. It keeps the input when
  the reduction is inapplicable. For `t = x/2` at `(1,2)`, lift to
  `(2t,t²)` at zero offset. Refuse each of three cold rows. Retry
  recovers the original point and coefficients. The chord from
  `(1/2,∛(1/2))` to `(2,2)` meets the horizontal at `y = 3/2`.
  Both the internal query and public parameter call stop on refused
  projective storage. Retry returns exactly that height.
- Recursive parameters use checked shared storage for the view,
  chart, polynomial, projection, refinement state and construction
  identity. A shared view detaches before its recipe changes. A
  fresh view can keep its allocation. The original selection retains
  its evidence. Applying `1−t` twice to the positive root of `2t² = 1`
  recovers the same polynomial selection. The [allocation probe](feature-tradeoffs.md#recursive-parameter-identities-30-december-2026)
  records the separate `2−3t` example and trace counts.
- Cancellation after reserving proof storage can leave spare capacity.
  The larger positive root of `8t⁴−8t²+1` has no cached native equality
  after a refused or cancelled insertion. Retry proves and retains it.
  Check scalar and parameter lists for `2t−1`, `t²−t`, `(2t−1)²` and
  `−3+16t−16t²`. The unit roots in order are `[1/2]`, `[0,1]`,
  `[1/2]` and `[1/4,3/4]`. A cancelled crossing must be retried.

Read the first twelve files below in full (3,137 lines). Checked the
last against the previous whole-file digest and reviewed its changes
in context. The other ten changed Rust files received partial review.
The public tests cover selected cubic coordinates, tiny perturbations,
signed parallel distance and repeated visits to a node. The fiber
image uses `x² = 2`, `y³ = x` and `z = x+y` with positive selections,
checking the relation `z⁶−6z⁴−18 = 0`, inverse chart and definition.
Displacement and SVG tests distinguish a nonzero `2⁻¹¹⁰⁰` component
from zero, require child-process evidence of replay and exercise
reflection, cusp cuts, poles, changed references and subsequent
region operations.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/affine_recipes.rs` `031b1ad2ccaaa1268b8f3e77ea725ca790b0882980e6e778300d7b0b1d582a95`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/recursive_identity.rs` `4fac96312197f3c7a5a65a4c13614b2429167d45a3696b7cb5f30137536a7655`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/parallel_point.rs` `bfd038dca114dc423b7f06619f82a0f3e60dcc635fdb64d298a69c902676cdb3`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/displacement_replay.rs` `92a44345781f221c71d3b5fa0002785645fa746c1e3e198e33ca92dd2f5cb02d`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/affine.rs` `2f4d4f7f84da009f95745b2758b53855953236891f033f433a8624a8af330d3f`
- Whole-file SHA-256 `crates/hypercurve/tests/point_affine_forms.rs` `fc9491ef8421fe5dd9cbfd57c82df29acff7c5c357a4b068e0d239a86fcfee15`
- Whole-file SHA-256 `crates/hypercurve/tests/support/point_affine_forms.rs` `d70069bb4424aa40f9de19316a5fe9e9f8031c1065926d9ee256b472fb35cf90`
- Whole-file SHA-256 `crates/hypercurve/tests/selected_fiber_images.rs` `2eeeba3e70133c69a8b5c29377d073677275b08d3a6d51c04faaf72d99437b43`
- Whole-file SHA-256 `crates/hypercurve/tests/support/selected_fiber_images.rs` `9b66017a73f48db0b40ccf117a95c54b86f8f5a6a6291d68d7533f73e0048015`
- Whole-file SHA-256 `crates/hypercurve/tests/zero_chord_displacements.rs` `412ee04ddff1333d18248b4e3c50625a4ad5165cd07388e9af1359ccb91a928e`
- Whole-file SHA-256 `crates/hypercurve/tests/support/svg_replay.rs` `0f76b924790f073931df1bf68d0e5fdf380f1c4e8f3deb32f205c6ea64ac1392`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_parallel_replay.rs` `a4f5ab05b83430087e3ba7a728b0b1c8dbafe29eec9de1b9984b707a03a39ac1`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/affine_form.rs` `eaa24316556cf7bc7a84d417f442ecd40fea45e2513b95f7c75e568fbb7539b3`

### Checks and limits

Default and all-feature public and private Hypercurve documentation
passed with warnings denied. Library inventories checked 3,317 and
3,451 fields. The all-feature test inventory checked 3,821
registrations and 3,474 fields. Four integration inventories checked
23 registrations. Derived pages, links, public exports and private
helpers passed. The negative checks rejected three missing source
paths and five undocumented modules. Of 105,210 parsed declarations,
103,359 had literal prose, 1,848 led to inner module documentation and
three included READMEs. All 1,284 block locals and 115 integration
digests passed.

Linux passed 167 default, 168 traced SVG and 168 all-feature unit
tests, 275 tests across 24 integration targets, ten all-feature
integration tests and 15 downstream Hyperbrep tests. Node's
experimental WASI runner passed 42 focused tests. Selections overlap.
All eight reproduced failures now pass on host and guest. Formatting
and traced SVG Clippy for the library and tests passed. Full workflows
were waived. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived cases and controls including R7. No new CORE
finding or upstream rerun.

The optional strict line proof still drops a basis error in
`strict_retained_affine_line_coefficients`. Deferred cusp and
parallel translations and the weak angular inverse need separate
owner review. This pass does not establish total resource bounds
or full semantic coverage.

Local evidence branch `rustdoc-affine-recipes-20261230` at
`77f0668ada1d6dd1cad5fea019aa117570f13015` retains
`docs/evidence/2026-12-30-affine-recipes` (102 files, 491,865 bytes,
digest `2869e0ae80c86449955c081e9274c372cefa59240110d5d3083b1a867d60cb75`).

## Strict chord support and scalar charts (30 December 2026)

Hypercurve owns selected coordinate evidence, directed supports and
finite scalar charts (P6, P8–P9, P17–P20, P30, P35–P37). At
`8c6927c92`, a refused Bernstein conversion looked like an absent
line certificate. The public chart reported `Unsupported`. An axis
probe could instead return the other endpoint's height, and a tangent
probe could retry and publish a direction. Bounds also lost refused
point storage. Three further regressions exposed a second projection
after a refused row, an unchecked singleton point and a represented
line shortcut that ignored denied work.

- Propagate failures through the optional coordinate, coefficient
  and line proofs. A genuine geometric decline still permits another
  proof. Preserve the order of axis, field and ancestry tests.
  Scalar charts, Boolean pairs, regularization, fillets, cusp and
  rational contacts and replay consume the checked results directly.
  Use the original finite domain for membership.
- Select the positive root of `2t² = 1` on two independent segments
  with displacement `(4,3)` starting at `(0,0)` and `(8,6)`.
  Check `3x−4y = 0`, traversal in both directions, the unit vector
  `(4/5,3/5)` and the original endpoints after chart conversion.
  Moving just the second segment up one unit defeats the common
  support proof. A separate horizontal case has height seven.
- Refuse each of six cold coefficient rows. Cancellation at each
  row blocks the public chart. Refuse all 32 enclosure point requests
  and both support points independently, then the enclosing chart
  endpoints. Check the distinct errors and exact retries. A constant
  source selects the singleton `(1,2)`. The native and selected
  support shortcuts both stop in an exhausted scope.
- Six warm support calls per build on Linux x86-64 requested 56
  allocations or resizes totaling 10,672 bytes each on both builds.
  The two policies each supplied three observations. Separate traced
  calls certified the same directed line with zero exact rational
  comparisons, four exact rational products and no approximation.
  The test pins these dispatch counts. The development probe covers
  this proof only. It measures neither latency nor peak live memory.
- The scale test now checks both zero and an unresolved sign in
  strict and provisional calls. Both give certified diagnostics.
  Only zero gives an invalid Bézier range. The unresolved sign gives
  a `RealSign` blocker.

Read the first seventeen files below (3,261 lines). Verified the
parent digest of the last and reviewed its changes in context.
Nineteen other changed Rust files received partial review. The
reviews include transported chord tangents, replayed origins,
coincident line visits, reversed charts, poles and repeated trims.
Hyperbrep's selected image and parameter tests exercise the planar
chart through spatial lifts, translation, validated reloads, invalid
references and retry after promotion denial. The surface and parallel
archive entries cover their test registrations only.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/support.rs` `5440d3206a52f747a32a21fa209e2d88fcdd21761732ee52140720dc03c97a10`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/support_tests.rs` `0efe9e0f9dfc96f74d581bbaed02e8530f250e2e4f2dc52cca87301f1a5a0e13`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/replay.rs` `9aecca60cf87457d2ef58bb05df6fc11f861722fe77361243534094e21886979`
- Whole-file SHA-256 `crates/hypercurve/src/curve_scalar_chart.rs` `9d2f88372a21155f042fa63281efdac31428cc5cde46da5a2c9a7afa8abeda54`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/point_replay.rs` `51c6f27c58023f8e31e7aef05eb7cc12321a50a573f08e9aa0033e6f0a147630`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/point_replay/tests.rs` `c97d200dff68eb0b6122d9fb218eccd6ce1e6bde6d21084339794e376420ded4`
- Whole-file SHA-256 `crates/hypercurve/tests/line_constant_coordinates.rs` `707ddbaca3ceac8b3a17945d7eb7b82aca64a4ff0eacfd060a4243cce3574b5e`
- Whole-file SHA-256 `crates/hypercurve/tests/line_fragment_orientation.rs` `48d8ff03c86732f32f87d418e649bba5bec904c6bd361cda70c8f8db14f97265`
- Whole-file SHA-256 `crates/hypercurve/tests/rational_circle_line.rs` `eef4490039a2d45f834c2f3133ff7368472d8a584c43e87dc1b6723cbd48a0e9`
- Whole-file SHA-256 `crates/hypercurve/tests/parameter_charts.rs` `eea7f2701a4f5d3889aa0b5aff6a855144ff81748103c0ccae590a8e6faa1a26`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_curve_range.rs` `2a90b455f75cc34db294ccb9f1749cd513c2946a1d2153eba88be16b741b64ae`
- Whole-file SHA-256 `crates/hyperbrep/tests/pcurve_parameters.rs` `c9697946492eaf04ac7f0bb4264356e702437ec7b80c2f76a11db70645e2a838`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/pcurve_parameters.rs` `a6356236126de8307ff44d2df04d9e5833e47767c53d7faa4d28ec58dff8b02a`
- Whole-file SHA-256 `crates/hyperbrep/tests/selected_fiber_images.rs` `8ba61a0b6fb084f48a771443fd7a4699d92ec9e11fc4e6da17b21ae9b9231213`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/selected_fiber_images.rs` `a4fdf0cdc0dfc88723c1661144142da61f04fdad927eee73658a7ea6f5a073ed`
- Whole-file SHA-256 `crates/hyperbrep/tests/surface_evaluation.rs` `db0792c733ed018b7070579d3bd6701250b47256d1c18ee322c6370b61e0dda4`
- Whole-file SHA-256 `crates/hyperbrep/tests/parallel_pcurve_archive.rs` `76561d9efc1c47425c059c177639488ffd65eb9dfbb0bfb198d3e9deba80d2f8`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/displacement_replay.rs` `3b17013e04d16fb161102e3a7acdfe8e3e9dae400854f6999cf79fdb1b497cee`

### Checks and limits

Default and all-feature public and private Hypercurve documentation
passed with warnings denied. Library inventories checked 3,317 and
3,451 fields. The all-feature test inventory checked 3,831
registrations and 3,474 fields. Five Hypercurve and four Hyperbrep
integration inventories checked 20 and 15 registrations respectively.
Derived methods, links, public exports and private helpers passed.
Removing three registration paths and five module descriptions in
memory produced the expected failures. Of 105,229 parsed declarations,
103,376 had literal prose, 1,850 led to inner module documentation
and three included READMEs. All 1,284 block locals and 115 integration
digests passed.

Linux passed 197 default, 198 traced SVG and 198 all-feature unit
tests, 268 tests across 21 integration targets, 20 all-feature
integration tests and the downstream checks. Hyperbrep passed its
15 tests on both stable and nightly.
The initial Node WASI run caught an unscoped qualified refusal in
the new displacement assertion. The following trimmed-origin test
passed alone and failed with that predecessor. The corrected test scopes the
refusal, checks its receipt and asserts restoration. All 39 guest tests then
passed together, including all eight reproduced support failures.
The runner uses Node's experimental WASI API. Selections overlap.
Formatting and traced SVG Clippy for the library and tests passed.
Full workflows were waived. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still matches the archived cases and controls including R7. No new
upstream finding or rerun.

Other optional point and direction queries still return a bare
`Option`. In particular, check consumers of the algebraic image's
`exact_point` and the chord's `strict_axis_direction` separately.
The checked paths here do not establish a total allocation bound
or full semantic coverage.

Local evidence branch `rustdoc-chord-support-20261230` at
`589d4a6950224d695c9d102cb95c1b9adfc63bb7` retains
`docs/evidence/2026-12-30-chord-support` (104 files, 487,740 bytes,
digest `9566f5990694796d35a3764431ce3729efe8cfad7f4c9644f36e5c916356fc6e`).

## Axis proofs and selected point projections (30 December 2026)

Hypercurve owns strict cardinal evidence and standalone scalar
witnesses for selected rational Bézier images (P6, P8–P10, P17–P20,
P30, P36). Missing coordinates permit a different representation.
Storage or work refusal must stop the query. On the merged parent a
refused power row still yielded the interior point `(7, 21/4)`.
Two other queries reported unsupported geometry. During migration a
derived circle comparison still returned a completed inequality after
its center projection failed.

- Keep stored directions and the bounded-pass rule. Propagate refusal
  through strict direction recovery, representative construction and
  side tests. Preserve the source direction failure before inspecting
  a child's endpoints. The parent's storage-error control already
  passed. Its classification branch now observes resource denial too.
- Check the optional scalar pair in native endpoints, chart evaluation,
  chord normalization, circle transport, intersection and corner edits.
  A shared fillet projection reports blocked storage with the operation
  and family. A failed derived center or translation precludes a
  fallback comparison. Update callers directly.
- Select the positive root of `2t² = 1` on horizontal, diagonal and
  constant sources. After refusal, retry with the same inputs. Verify
  the left side above height seven, the child's positive x direction,
  `3x = 4y` with `3 < x < 10` on the diagonal, and the constant pair
  `(4,7)` in native and fillet paths. The transformed unit circle has
  center `(4,1)` and radius squared four. Refuse each point owner
  separately before checking separation from `(9,0)`.
- On Linux x86-64 each warm horizontal side query used nine allocation
  or resize requests totaling 672 bytes on both builds. Three samples
  per policy and build. Separate certified calls counted zero rational
  comparisons, four rational products and zero approximation events.
  The regression pins the counts. No latency or peak memory claim.
- The SVG rectangle documentation called `1e-400` subnormal.
  Binary64 rounds that value to zero. Keep it and add `5e-324`, which
  rounds to the least positive subnormal. Compare exact regions with
  independently constructed rational rectangles before and after
  native replay and check deterministic export under both policies.
- Keep the original line starting above the parabola root and the
  short line straddling it. Add the missing upper endpoint cases
  at x = 1/4. Moving the end from 2⁻⁸⁰ below y = 1/2 to the root and
  then 2⁻⁸⁰ beyond it changes a miss into a terminal contact and then
  a split of both operands. Check the exact line parameter and replay.

Verified the first three parent digests below and reviewed each change
in context. Read the next 24 files (4,550 lines) including selected
fibers, polynomial topology, Boolean membership, thread receipts,
display sampling, SVG validation and fresh-process replay fixtures.
The polynomial integration entry covers its registrations. The
separate graph fixtures cover the two circle branches, singular
incidence, restrictions, forged roots and budget recovery. Section
helpers cover quintic fibers, contacts transported by similarities,
reversed trims and overlap correspondence. The benchmark generator
remains a separate review. Fourteen other edited Rust files received
partial review.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/support_tests.rs` `9aa21e4d1a0be4fd6c570eed75908c014d59534777dc899284ed8a6a8e1d9f6b`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_algebraic_image/quotient_tests.rs` `39fc12e0594118513070a3279f1c6d84405d2132a9c2021bebe401401ae2a066`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/normal_replay.rs` `c96b8af575e4fc95ab7d555d65376cc227997ce1b1034d2ae9a35c1c5f105b1d`
- Whole-file SHA-256 `crates/hypercurve/tests/point_equality_contract.rs` `1beb2f7085a75e153bce231bfe31dea6ceb8c1f1d3fc7487364e2c42e7605ec2`
- Whole-file SHA-256 `crates/hypercurve/tests/joint_form_arithmetic.rs` `d16ac57e1544f4fc605503fbd68cd7485e98bca8d66d8f8aa8787f28cd7ddb6a`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_empty_axis.rs` `d193837eaba5cb757528545b6dcffdeb9461f654541ae051f018cd67cd33eac3`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_hidden_path_admission.rs` `871659e7730aad345000a8cd5dfeb9f8dc90c7c91cb9deddf1dcac30b0bf7bc8`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_arrangement_errors.rs` `22dc82843bd242926aff3fdc2bc8c76f9d9fe66e04188e87285bc5b1e379a726`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_curves.rs` `e26437fc00c102e188cbb3aa43747eb14e15383952bdfb7aff9a43fd4847d0a3`
- Whole-file SHA-256 `crates/hypercurve/tests/modeling_sampling.rs` `218fb18dc04ece505a5899f3386d20de6ed5f08e4c6d30b21c68f0ca9782d259`
- Whole-file SHA-256 `crates/hypercurve/tests/support/joint_form_arithmetic.rs` `a186f38a3335aaf37826fab06ce0b3c82cb937011a34635b40f6581b0a899790`
- Whole-file SHA-256 `crates/hypercurve/tests/support/mod.rs` `e99173a8b94997e93e30d6731e5a6ba157edcedbebcf80485944075871ed9b9a`
- Whole-file SHA-256 `crates/hypercurve/tests/support/scalars.rs` `40342c656dccad6df9a04167582d184ed984a5b9e30e13f81c389fbd357a5a7b`
- Whole-file SHA-256 `crates/hypercurve/tests/support/polynomial_line_fixtures.rs` `e75cd20deb64560604eefe4c725f8547a8a1bba086539935885e8985defaa97c`
- Whole-file SHA-256 `crates/hypercurve/tests/support/semicircle.rs` `3927a0d0e072eb92410d771c2e44cc5bd7cc093360b177a60ff191f25c7459d0`
- Whole-file SHA-256 `crates/hypercurve/tests/support/cube_point.rs` `e29447cb998e53c19eb41594a3de01e2e465fd3ff4bffd5c2a4abef54174869e`
- Whole-file SHA-256 `crates/hypercurve/tests/support/boolean_membership.rs` `718eb990268ffdb40175b40a2090894c8707079129ede177241fc8c1aeac76fe`
- Whole-file SHA-256 `crates/hypercurve/tests/support/polynomial_graph.rs` `1515d26fff7e5d448de8cc08ebfb73be171657d80b1bfb3d004b5144dae2d90a`
- Whole-file SHA-256 `crates/hypercurve/tests/support/translated_line.rs` `875a841a31aeeb8975cdff308b54870595042c1c049a16485015ed70f346e150`
- Whole-file SHA-256 `crates/hypercurve/tests/support/boolean_results.rs` `ebd251eb5d0b03eba6c970aceca2e225f59bd717886ac093733f793bbb440dda`
- Whole-file SHA-256 `crates/hypercurve/tests/support/polynomial_pair_fixtures.rs` `00f4dd31ba279db11b29ed3da185359f1d4605eb92cdb1bf0d427bce8db2a25d`
- Whole-file SHA-256 `crates/hypercurve/tests/support/svg_ingress.rs` `140a2148b5e32ecc79ee3678a8e92241f3df477b081674540573d57b0101dc54`
- Whole-file SHA-256 `crates/hypercurve/tests/curve_carrier_traits.rs` `2660b2dcd5ade7430b4a5a13d01ef1a28b525d29d6df3085fff4d6ad79fc1dfa`
- Whole-file SHA-256 `crates/hypercurve/tests/pathological_benchmark_fixture.rs` `86c8f62e470e8b4e5ea131b3e88bd018760dae6bbf964a08daefeaf7b2e81e5e`
- Whole-file SHA-256 `crates/hypercurve/tests/support/polynomial_curves.rs` `e7d340f8693c3631f6f843840fd692c33dddf042720b2403ca4895465d39030f`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_rectangle_ingress.rs` `882df1713f6c8c6c4c1d8d16a1223e4f45a7cbaf0871b53f2990350bceb2828f`
- Whole-file SHA-256 `crates/hypercurve/tests/support/polynomial_sections.rs` `051f2bdafad81a63ccb647838bf5d5826e08e4d11f87365648d708fe0d8ab11e`

### Checks and limits

Default and all-feature public and private Hypercurve docs passed
with warnings denied. Checked 3,317 and 3,451 library fields and
3,474 test fields. All 3,836 registered unit tests had descriptions.
Derived methods, links, exports, private helpers and fourteen
integration inventories passed. Removing six registration paths and
eight module descriptions in memory failed as expected. Of 105,234
parsed declarations, 103,381 had literal prose, 1,850 led to inner
module documentation and three included READMEs. All 1,284 block
locals and 115 integration digests passed.

On Linux, 306 tests across 28 stable integration targets passed.
Nightly ran 38 tests in seven targets and one selected case in each
of seven other targets. The revised SVG rectangle target passed all
ten tests and the revised polynomial target passed all twenty on
stable and nightly. Hyperbrep passed 15 tests across
four targets. Linux passed 242 default, 244 traced SVG and 244 all-feature unit
cases. The optimized traced run also passed 244. The focused serial
run passed 43. Node's experimental WASI runner passed all 59
selected tests together, including all four reproduced failures.
WASI also passed 53 integration cases across nine targets. Its
single-threaded build omits worker transfer and subprocess checks.
Selections overlap. Formatting and traced SVG Clippy for library
and tests passed. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived failures, controls and R7 split. No new
upstream observation or fresh CORE run. Checked ownership at these
boundaries does not establish a total memory bound or completion
of the repository audit.

Local evidence branch `rustdoc-axis-queries-20261230` at
`43470ff32c0ab4ad83f15b18534309365a4c42c6` retains
`docs/evidence/2026-12-30-axis-queries` (117 files, 612,631 bytes,
digest `b05e1a4df3bef10db3d2b92552744cac7a9653dfe3e3b5e9e8a540cc69d3cd53`).

## Chord witnesses and arc offsets (30 December 2026)

Hypercurve owns the Cartesian points used to construct a retained
chord witness, its intersection or displacement box and the endpoint
of a concentric arc (P6, P8–P10, P17–P20, P30, P36). Once a query
requests such a point, storage refusal must stop it. On the parent,
all ten regression tests missed the requested reservation. The test
harness detected the unchecked allocation. No system allocation
failure was induced.

- Use checked points for the normalized direction frame, scalar
  comparison target, support witness, transverse probe, exterior probe
  and materialized crossing. Use the ordered extrema constructor
  for cardinal, determinant, translated, displaced and transformed
  enclosures. Preserve the center projection failure. Failed boxes
  remain retryable.
- Two selected endpoints on `3x = 4y` admit a separating x of seven.
  Check the witness `(7,21/4)` and the horizontal witness `(6,7)`.
  Cross the segment from `(0,0)` to `(8,6)` at x = 4 and y = 3
  in both directions. Check the Cartesian result and both determinant
  corners. Reversing the horizontal boundary flips the sign of the
  exterior probe. Check the translated origin with and without the
  length-five left offset and the enclosure of `(4−2t,1+2t)` for
  the selected positive root of `2t²=1`.
- A radius-two semicircle centered at `(3,4)` changes to radius
  one or three according to traversal. Refuse each endpoint at
  the arc and segment entry points and check the offset blocker
  and exact retry. Both scaled endpoints use the fallible helper.
- Linux x86-64 measured three warm interior queries per policy and
  revision. Both builds used 130 allocation or resize requests for
  23,080 bytes on the first strict sample and 128 for 22,728 bytes
  on each remaining sample. Separate certified calls counted zero
  rational comparisons, 23 rational products and no approximation
  events. The regression pins those counts. No latency, peak memory
  or general allocation bound follows from this probe.

Verified both prior digests for the support and normal tests and
reviewed their changes. Read 21 further files (5,539 lines) covering
direction proofs, point identity, lazy endpoints, rational images,
chart restriction, qualified crossings, primitive offsets, exact box
extrema, circle contacts, retained Bézier images, signed quotients,
stroke reconstruction and repeated offsets of a PH cubic and parabola.
The two large algebraic chord modules received partial review.
The point review identified a separate unchecked rational image owner
and a map enclosure error converted to predicate uncertainty. Follow
those paths with their own refusal cases.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/support_tests.rs` `941df20b4fa9f8bbf946a0a90a56b88a6dc6d033cba9ed480be9fb4eab5532c8`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/normal_replay.rs` `0e68101c122cc1ece9c07412174ada36a8aa5f5e7fd6d52f33f15e3458f102a2`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/chord_pair_replay.rs` `17cd57909e8ee80c29b7bb511a28fc48e0c0540980dfc97be80e804914ed9ecd`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/algebraic_chord/support_tests/interior.rs` `88bc4cd5f99cf141a6b6592172a4a491fd87fc9c259209151eb8069259ca0442`
- Whole-file SHA-256 `crates/hypercurve/src/direction.rs` `af20be16a50bbe006d6a4d09f2a0ac7cedd7dde7c62f6cdbaba8c25c02b7dc1f`
- Whole-file SHA-256 `crates/hypercurve/src/offset.rs` `c2da683e5cac00e6014923c225b099a4d4236973101b940e56bf5a3174f8db74`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point.rs` `259eda79882dbb04376c2dd4235ac3698ed1a778f2ac1c02f1e5fa7e40891a62`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/endpoint.rs` `d19bee099e4932cd3af4d63e9602a75be75741d858bbef5454931d144984fed3`
- Whole-file SHA-256 `crates/hypercurve/tests/bbox_initial_pair.rs` `4bc33b1019032656a543334bf2495feba16ba1dd661e84872e08efdb02c7b731`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_bbox.rs` `a3207d5e72dd4e4d1704810c33f292b89b5af66ce4e92f860d8a0e25e0bf14a4`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_circle_predicates.rs` `67f3c640a20b103a4b7ee85d215fd279bd6797427896c5addf3abc287926fb67`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_curve_point.rs` `f062f95610ac260d5a18337463bdefba3dc44ab1bb6f2bade25ab0121517b373`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_offset.rs` `a72ed2180dfdd78563e9fddfd5ceb4a21a5dbd8e9ff3d73bc7a7408e4353645d`
- Whole-file SHA-256 `crates/hypercurve/tests/repeated_offset_identities.rs` `d7e0d8f6f6f0c1fb6d10fcb275c663341bf008c123ea4405df781d59a254c81c`
- Whole-file SHA-256 `crates/hypercurve/tests/parabola_offset_identities.rs` `5ba20d278fdbed17e049834aeb8e6908b767ef0d7590d7b03c1d112c68fe39da`
- Whole-file SHA-256 `crates/hypercurve/tests/tangent_relations.rs` `7c113004d760a52fe5f8c151a63e29a47af40b268dbc839aad6970cf27171e25`
- Whole-file SHA-256 `crates/hypercurve/tests/retained_bezier_images.rs` `d89a1991058960ef2632acda1f7ee131396edd8159437e4d5ef04c53f2201b22`
- Whole-file SHA-256 `crates/hypercurve/tests/rational_point_forms.rs` `488f6a66ae82526e3ba91d72f19326a393104d9c050abdd7aa5ab3c0cf8ba113`
- Whole-file SHA-256 `crates/hypercurve/tests/support/retained_bezier_images.rs` `81589c2927cebad50e9b1bbdf7e832a4a114b70d3eac1ca285154b4f7b6935b4`
- Whole-file SHA-256 `crates/hypercurve/tests/support/rational_point_forms.rs` `b731e2764e785c9b3cdd7f132c1310e0019bed430940e3496b072edac276fea4`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/rational_image.rs` `10cdc3de6ea562adc0ac6ea71f1628e21f9a26b37fe724d5225bb1bad3b6b60d`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/lazy_endpoint.rs` `886f7af283315e725466302cded63d36e82b5fb1e8b8dc546a67dac5a869f8d5`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/support_restriction.rs` `11a2dd0ff7552a3fe90c00d28ed7c59184d673c86d11fd3d39d18dd44473e626`

### Checks and limits

Hypercurve public and private builds passed with warnings denied in
default and all-feature configurations. Derived methods, exports,
links, 3,317 and 3,451 library fields, 3,474 unit fields, all 3,846
unit registrations and ten integration inventories passed. Two
overlapping inventory runs shared a temporary Cargo output file and
failed to parse it. The serial rerun passed. Removing seven registration
paths and eleven module descriptions in memory triggered the expected
failures. Of 105,247 parsed declarations, 103,393 had literal prose,
1,851 led to inner module docs and three included READMEs. All 1,284
block locals and 115 integration digests passed.

Linux passed 299 default, 301 traced SVG and 301 all-feature unit
cases, the arc doctest, 306 stable cases across 28 integration targets,
and 57 cases across ten targets on both stable and nightly. Hyperbrep
passed 15 cases across four targets. Node's experimental WASI runner
passed 118 unit cases and 47 integration cases across six targets.
Selections overlap. Formatting and traced SVG Clippy for library and
tests passed. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-chord-interior-20261230` at
`b98d423d56eff3d27687cd5e5f0e7e8d268ed2d6` retains
`docs/evidence/2026-12-30-chord-interior` (94 files, 329,535 bytes,
digest `249a94d9b6ad762e659cc8a4467ecd2d240c7a35ee1a4cbf1d33b2bf1662dd50`).

## Rational image owners and enclosures (30 December 2026)

Hypercurve owns rational images of selected points and their box
refinement (P6, P8–P10, P17–P20, P30, P36). An enclosure can straddle
a pole even after proving the selected point has nonzero weight.
That geometric uncertainty permits refinement. Refusal to store a
corner must stop the query.

On the parent the test hook missed the shared image allocation.
For two identity images of `(α,0)` where `α > 0` and `2α⁷ = 1`, refusing
the first map corner after twelve guard and source requests returned
success with x in `[7/8,15/16]`. The tighter enclosure contains the
root but concealed the refusal.

- Reserve the image owner after copying the map. Check for cancellation
  before publishing the point. Preserve resource failures from the
  denominator proof and share the enclosure error handling with
  polynomial points. Keep the original source, policy and replay tag.
- Under both policies interrupt construction at the first and second
  image, retry and check coincidence. A clone shares the replay key.
  A fresh definition reconstructs the same point under a distinct key.
  Refuse each of sixteen point reservations individually, including
  both corners of each map. The retry returns `[3/4,1] × {0}`.
- Three warm Linux x86-64 samples per policy and revision used 2,697
  allocation or resize requests each. Requested bytes changed from
  203,960 to 203,944. Separate certified calls preserved zero rational
  comparisons, 446 rational products and zero approximation events.
  This measures two identity images and their enclosure only.
- The flat quartic `y = 1 − (2t − 1)⁴` has a unique maximum. Both
  `t = 1/2 ± 2⁻⁵²` give `y = 1 − 2⁻²⁰⁴`, above the inset top
  `1 − 2⁻²⁰⁰`. Corrected the witness description and checked these
  two nonstationary parameters separately from the peak returned by
  the extrema search.

Verified five prior whole-file digests and reviewed those changes.
Read seven more integration files (3,148 lines). Cases include a
seventh-root parabola mapped to a circle with independent Bernstein
controls, excluded divisors after replay and subdivision, repeated
map construction and sign counts, periodic and knotted extrema,
ordered polynomial events separated by powers of two, secant error
versus source fidelity and incidence at nodes and cusps.

- Whole-file SHA-256 `crates/hypercurve/src/curve_point.rs` `16350660b5f750f1967ef4d7914fc8bc8a1483edd6d3e9a9fa631710a545aaff`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/rational_image.rs` `a9d40606b2c2d4a22c6bf6cafa0679f8ea9c9ba48bb171c3ecf292f2e676bc36`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/definition.rs` `6490d1a54266da2315ac259e1f63044e1272f963644452a51cfcfb1b16cd3629`
- Whole-file SHA-256 `crates/hypercurve/src/rational_map.rs` `d8394ab184e04e6588f644f78a98c0e21695237f50783004226717b5266ebef6`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_point.rs` `9f42b7d4219928efcb87edf5a8a41e4a24f56bc7a2151e198237fefbc8724e67`
- Whole-file SHA-256 `crates/hypercurve/tests/rational_point_images.rs` `319bf9848d0d28c1d140459149f3fc8589fe039bc086f4e43bd7831edf699e1f`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_map_sharing.rs` `2100abe8d590ce9b102823971304e6453a8f3cf9521d70dddac87ae29bc2fbc3`
- Whole-file SHA-256 `crates/hypercurve/tests/rational_query_guards.rs` `a48c296fcee2427e702b5aec9c513287bfeddd394c9f3f1fb0564ca31399cc00`
- Whole-file SHA-256 `crates/hypercurve/tests/rational_box_containment.rs` `2ef8b2ba2aa18bab2d62c53ac7ce8ba59cef6c6a6a04fe8604153a04995bfe6a`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_point_order.rs` `fd858e01b9bd29eb894d389414c9c5424996894f63ac2033706b77bdf5108419`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_projection.rs` `bd7a89c98438b39c9aaf98476e0765c674e951f38557e62fcad55d3175773c7b`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_point_locations.rs` `5ea644bd4d60498412036ba05ad24a9f682c2583e629f829bdaa4d4158bce7d7`

### Checks and limits

Hypercurve public and private Rustdoc passed with warnings denied
under default and all features. Reusing old output directories
prevented pairing. Rebuilt in fresh directories and repeated both
declaration checks against the new inventories (12,567 and 13,202).
Links, exports, derived methods, 3,317 and 3,451 library fields,
3,474 unit fields, 3,848 unit registrations and twelve integration
inventories passed. Removing five test paths and six module descriptions
in memory triggered the expected failures. Literal prose covered
103,396 of 105,250 parsed declarations. Inner module docs accounted
for 1,851 and included READMEs for three. All 1,284 block locals and
115 integration digests passed.

Linux passed 346 default, 349 traced SVG and 349 all-feature unit
cases. Stable passed 172 cases across 17 integration targets and
repeated 11 after the quartic edit. Nightly passed 81 cases across
twelve targets. Hyperbrep passed 15 cases across four targets.
Formatting and traced SVG Clippy for library and tests passed.
Selections overlap. Full workflows were waived.

Node WASI preview 1 passed 151 unit cases and 60 integration cases.
Two more replay tests cannot launch their own child here because
`current_exe` is unsupported. Both passed on Linux. For WASI, a
temporary producer wrote each document to a file and Node started
the unmodified receiver in a fresh process. Both receivers verified
the geometry and printed the required receipt. This checks the
replay independently of the unsupported launch step.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-rational-boxes-20261230` at
`8629da577ba1dd9b24ac82d69af9ded0881700e3` retains
`docs/evidence/2026-12-30-rational-boxes` (90 files, 295,348 bytes,
digest `ecc9b9e8802d1f39f249d91b2f0ff7c3de435dd6771e90114bff06db5aa7bab6`).

## Selected circles and region bounds (30 December 2026)

Hypercurve owns the selected frame, the angular restriction and
the conservative enclosures consumed by intersections and regions
(P6, P8–P10, P17–P20, P30, P36). A reader must accept the qualifications
on both the frame and the restriction. An optional box can be too
coarse to establish disjointness. A refused allocation or cancelled
query must stop before reporting an empty intersection.

### Reproduction and repair

On the parent, bounding a parallel source could return a certified
box despite an inherited 512-bit decision. With an exact unit circle
centered at `(3,−2)` and two qualified complementary half ranges,
a support scan, a retained region scan and public `bounds()` each
reported fresh certification. The source shortcut now consumes the
frame policy and fragment callers supply the reader's context.
Tests require the box from `(2,−3)` to `(4,−1)` with inherited
qualification and refusal under strict reading. Both direct test
callers of the changed fragment method now provide the context.

Refusing the first source corner on the parent produced a tighter
successful box. The scalar cover and ray missed reservations. Both
the chord and rational contact queries could publish empty results
after refusal. Reused checked box expansion, guarded optional
separation and checked ray endpoint, controls and weights. The
tests cover a negative signed radius on a parallel of `(2t,0)`,
a disjoint chord at y = 8, a forward ray reaching x = 28, cancellation
during weight allocation and retries under both policies. Three warm
samples per policy before and after on x86-64 each measured 20
requests, 2,080 bytes, two exact rational products, zero exact rational
comparisons and zero approximation events for the two covers and
the disjoint chord together. This only characterizes that query.

The ordered regional extrema and endpoint interval corners also
missed reservations. The accumulator now constructs both checked
corners and reserves the tag before changing its counts or bounds.
Refusals at eight point requests preserve the prefix. A new retry
check first compared symbolic extrema structurally. Independent
evaluations need not share that representation. Each successful
scan now checks x = 0 and 6 and certified ordinate intervals at
precision −700 containing −2⁻⁶⁴⁰ and 2 + 2⁻⁶⁴⁰, separated from
the corresponding half-gap thresholds.

Followed the previous question about `endpoint.validate_image`
through selected fibers, endpoints, parallels and similarities to
the rational map guard. The resource refusals traced there already
return classified uncertainty before the generic error conversion.
The broader projection and allocation review remains open.

### Source review

Checked the prior whole-file record for `bbox.rs` and reviewed the
change in visibility of the checked point constructor. Read 12 more
files (8,593 lines). Traced center projection and radial residuals,
pole-free trimmed domains, chart reversal, affine derivatives of
`(t²−1,t³−t)`, mixed control nets, extrema and tag provenance.
Checked capsule hole area terms, SVG replay with a seventh-root
circle, secant and displaced witnesses, stale references and byte
limits. Checked stationary fillets against one-sided tangents,
the independent unit arc ending at `(−3/5,−1/5)`, reversal,
irrational similarities, reconstruction and subsequent offsets.

Corrected two disappearance descriptions and added exact checks.
At clearance two, the dumbbell leaves two segments on the axis with
`2 + √3 ≤ |x| ≤ 4` before regularization. Disks at `|x| = 15/4`
fit the original cavity and the dilated material contains both
centers. The ellipse's inward offset at distance 1/2 reaches
`(±3/2,0)`. Checked those boundary points and excluded the original
vertices from the eroded region. For strokes, checked both reversals
of a collinear Bézier. Corrected the distinction between the polynomial
homogeneous hodograph and rational Cartesian derivative. A fast
test checks both coordinates and derivatives at 1/2 and 2/3 after
the chart change `t = u / (2 − u)`.

For path closure checked spline knot jumps, quarter-span values,
both major-arc chamfer contacts, repeated finite chord setbacks and
a rational chart whose pole lies outside its retained interval.
The elevated semicircle fixture previously reused the elevation
routine's output. It now derives all 13 controls from the degree-12
Bernstein coefficients of `1−2t`, `2t(1−t)` and `1−2t(1−t)`,
compares every control and rebuilds independently. The extended
parabola at `(6/5,36/25)` touches the fillet. Its other contact
with the counterclockwise arc is `(15229/45370,303089/226850)`.
Checked both ends on the same piece in each path traversal. The
additional midpoint probes alone cannot certify a complete sweep.

- Whole-file SHA-256 `crates/hypercurve/src/bbox.rs` `cf3750ac4ecaa61e68648d47e9ea1cd718f300fd4836cc620ccb2abfddfa58a2`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/cusp_center.rs` `df463d1c82f350d390d5a12e6961306c9c38153faa9f7e895f1d3a0a12e32251`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/circle_residual.rs` `4b749b8ff488d1c78e2306bb45f6789fe5c333e250e9b7f15b079fd2c3686224`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/centers.rs` `208e15c9ae9d7fde8bcc9ac55499d89f9fa954844fe352189e587411826baa9a`
- Whole-file SHA-256 `crates/hypercurve/src/curve_support.rs` `5e2018f99348c2e65150893936b8c2f30e2b99408a67d523cb7b12f190a0df45`
- Whole-file SHA-256 `crates/hypercurve/src/curve_support/bounds_tests.rs` `ee805edae11f46fc9e97d83233431ce4a590569f4641a346f0fa72b0cecc4299`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_retained_measure.rs` `1d82c5e40d4d6aa2cd71dbb93aa58f40de034807c4f21a01e5e492e3aa232d11`
- Whole-file SHA-256 `crates/hypercurve/tests/contour_area_normal_form.rs` `93a70bd5d1556b001cc0d8c173c6a96f36103a4a965e1473c0321ce94746e7d5`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_circle_replay.rs` `535c759e7eafbcbad03c34cb6e1e523aec20c14f09a1a5fab46d0bd566dcc49b`
- Whole-file SHA-256 `crates/hypercurve/tests/disappearance_chains.rs` `5fb198468d1a94efb493e9595bcf92089c780624514f4fd1acd1a15f7c8d6593`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_curve_region_stroke.rs` `14063953507c60d8bea067fa30b038e13eeb791395affa4b3da9a729fca752a1`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_stationary_fillets.rs` `178142cf68c3bacaac60f3995797c4d1d7ce03fee6fa2f2c4cff94f41365fec8`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_path_closure.rs` `849be2b4f3c1df8e99fcf2a807f994fa8acb5b4a9cf53e529898d7ce1738326d`

### Checks and limits

Hypercurve default and all-feature public and private Rustdoc
passed with warnings denied, including links, derived methods,
exports, 12,567 and 13,202 declarations and 3,317 and 3,451 fields.
Checked 3,474 unit fields, 3,855 unit registrations and 100 tests
across eight integration inventories. Removing four test paths
and eight module descriptions in memory triggered the expected
failures. The repository scan found literal docs on 103,406 of
105,260 parsed declarations and all 1,284 block locals. Inner docs
accounted for 1,851 module declarations and included READMEs for
three. All 115 tracked integration digests matched.

Linux passed 149 default, 150 traced SVG and 150 all-feature
unit cases. An intermediate optimized run passed 179 cases with
three ignored. Release passed 172 cases across twelve targets
including the long strokes. Repeated the edited targets with 11
disappearance, 20 stroke and 13 path closure passes. Hyperbrep passed 15 cases
across four downstream targets. Node WASI preview 1 passed 148
unit and 37 integration cases, with three strokes ignored and
three filtered in the integration selection. Formatting and
traced SVG Clippy for the library and tests passed. Selections
overlap. Full workflows were waived.

The larger traced SVG release selection passed all 261 cases.
Stopped two supplemental debug runs to limit duplicate work.
Native had reported 207 passes in 900 seconds and WASI 136 in
787 seconds. Both logs end in SIGTERM. Neither is a completed
selection. The second command in the native script did not run.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-circle-boxes-20261230` at
`afec589709fa6942c57bc49997727d650573e65d` retains
`docs/evidence/2026-12-30-circle-boxes` (146 files, 542,146 bytes,
digest `ff21c1879e7e6859dc42e0610996ded428f56f9c5d429e1499be66dcd6ea81b3`).

## Recursive point witnesses and radial orientation (30 December 2026)

Hypercurve owns projection and reuse of a selected point with a
certified positive homogeneous denominator (P6, P8–P10, P17–P20,
P30, P36). Missing scalar witnesses may require the original field
and interval refinement. Denied work or storage must stop the query.

### Reproduction and repair

The parent missed reservations for a warm parallel point, scalar
and selected-root box corners and a paired radial center. A cardinal
displacement could return `Decided(None)` after refusal. Updated
the recursive point method and its callers to distinguish a missing
witness from a blocked projection. Both enclosure paths use checked
ordered extrema. The scalar path divides the two numerators using
one inverse and needs no intermediate point. The paired center also
uses checked storage. Endpoint projection preserves the resource
reason across the error and classification channels.

Checking the corners alone still allowed an inward diameter to
return `Left` after storage refusal. The refinement loop and its
caller now stop on resource failure. For the radius 1/2 support
centered at (1/2,−√3/2), the selected contact on y = −1 has x
strictly between 0 and 1. Tested both sides by probing at those
two abscissas. Denying any of the four contact and center corners
must block the answer. Retrying must recover the expected side
under either policy. Other checks cover a paired center at (0,−1),
the translated endpoint at (0,2), denied work on warm witnesses
and a cube root without scalar witnesses.

For a warm projection and singleton enclosure at (1,1), three
samples per policy on x86-64 went from four requests and 416 bytes
to three and 312. Both runs had four exact rational products, zero
exact rational comparisons, one scalar bounds dispatch and no
approximation events. The regression pins the rational counts.
This measurement covers only those two calls.

### Source review

Verified four prior file hashes and rechecked the edits. Read five
more files (3,602 lines), including the extracted recursive bounds
tests. Checked nested radical enclosures, positive weights hidden
by cancellation, signed homogeneous scales, support root replay and
finite clipping. On the arch with y = −2 + 16t(1−t), clipping at
x ≥ 0 retains t = 3/4 and excludes t = 1/4 for either traversal.

WASI exposed an order dependency on both the parent and the edited
tree. Replaying a qualified candidate before the arch left the
raw kernel's receipt active on the same thread. A native combined
probe also reached a decided result via two recursive dispatches
and missed the expected finite clipping path. The fixture now
checks the system's qualification in its own observation. Each
rational clipping query requires a fresh certified receipt.
A same-thread regression nests both operations inside a qualified
caller and checks the original dispatch count and geometry.

For selected chords checked the cubic endpoint relation, orientation
under reversal, the double root and the node, separation on the
whole branch and signed radical displacements. Checked SVG source
references, malformed selectors, poles, byte limits and subsequent
edits. Corrected the explanation of the map (x,y) ↦ (2y+3,2x+1).
Its linear part scales the dot product by four and the cross product
by minus four. A transformed left normal points right relative to
the translated origin. Both displaced endpoints lie left of the
transformed source line. The replay test checks each sign separately
before checking the chamfer setbacks.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/centers.rs` `6b6bb4287d4bf9a2cbee36746bdb44834c0c1fc86ebd6a94b1dd1d21b22f0f6f`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/chord_pair_replay.rs` `84a02fa07da827f24ff60ddfafdea0b187610cc85e747ec2c55dd4102bd5e197`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/parallel_point.rs` `f9f99e686435b56445ecc4089a503b3e7b9b427742c26fe5a979a2ebf2450108`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/displacement_replay.rs` `6b229446eb269b7699f056c866e355536e8a6196a4d7c7f55925ff5d8b5a75d4`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/recursive_bounds.rs` `2fb8f3ef418cf2b8b255e9124d6a08c710c37dcb0bfad8308587efd329ebd713`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/side_replay.rs` `e6bb5b321fc92bcf31f7c10bb43fce07e4e67e25a7b4000d948b453691b422e2`
- Whole-file SHA-256 `crates/hypercurve/tests/selected_chord_displacements.rs` `a1357042646f950c1788efd338e27b73d640d4b51fab36896bba2a599724c652`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_chord_replay.rs` `58a0f0e5599318bc1d59f3d6e01d2462fc3492e36fb6f8b9c0d5dd6d298eb353`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_selected_chords.rs` `998bdcfffdb0782b495f7bbc84bc87d83e6d76d235167abb4303dfd8a2864af6`

### Checks and limits

Hypercurve public and private Rustdoc passed with warnings denied
for default and all features. Checked links, derived methods, exports,
12,568 and 13,203 declarations, 3,317 and 3,451 fields, 3,474 unit
fields, 3,860 registered unit tests and 102 integration tests across
eleven binaries. Removing one test source and three module descriptions
in memory triggered all four expected failures. The repository scan
found literal documentation on 103,414 of 105,269 parsed declarations
and all 1,284 block locals. Inner docs accounted for 1,852 modules
and included READMEs for three. All 115 tracked integration digests
matched. These inventories do not establish semantic coverage.

Linux passed 249 units each with default, traced SVG and all features,
102 release integration cases and 15 downstream Hyperbrep cases.
Repeated the seven selected displacement cases after extending the
reflection checks. Node WASI preview 1 passed 143 unit cases and 23
integration cases before the SVG suite required a child process.
WASI rejected that launch as unsupported. Five displacement cases
passed without SVG on WASI. Linux exercised fresh processes. Counts
overlap. Formatting and traced SVG library and test Clippy passed.
Full workflows were waived. The initial patch comparison assumed
the wrong parent test setup. Replayed the recorded patch order and
verified the resulting files against the staged changes.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-point-witnesses-20261230` at
`3181956ecffcb275478536d7f8054887867344d9` retains
`docs/evidence/2026-12-30-point-witnesses` (118 files, 453,636 bytes,
digest `6c05ce7f99f03de46a8ae8389b2cd1ae0fe06e07a9a0473344e5123ff0dd54f1`).

## Polynomial evaluation and subdivision (30 December 2026)

Hypercurve owns polynomial point storage and failure propagation
through interpolation, restriction, topology and analytic parallels
(P6, P8–P10, P17–P20, P30, P36). The parameter can lie outside the
unit interval. Incidence and trimming still need the domain and
branch of the selected piece.

### Reproduction and repair

Nine refusal tests missed their intended reservations on the parent.
They cover extrema, contact, subcurve evaluation, cold translation,
quadratic and cubic cuts, a parallel at positive distance, midpoint
interpolation and Hermite interpolation. The parent passed the 84
selected existing cases before the probes.

Both polynomial `point_at` methods now return `CurveResult<Point2>`.
Cubic `split_at_exact` returns a result containing both children,
as for quadratics. Updated the callers and exercised the
[migration example](../MIGRATIONS.md) at a cubic summit. The raw
point constructors, translation and interpolation conveniences
remain infallible. The checked operations reserve storage for
published points and check work before returning. No work scope
here bounds every allocation in the scalar expressions.

Rational inputs retain the Horner or Bernstein products. Other
inputs use coordinate pairs for the de Casteljau intermediates.
Subdivision shares the cut and checks three new points for a
quadratic and five for a cubic. Denying each in turn must leave
the source usable. Checked both control polygons and evaluated
the children at their midpoints. Solving for the quadratic control
and constructing both cubic controls also check storage. Tests
recover the original constraints and endpoint derivatives on retry.

The affine subcurve query keeps the general rational continuation
separate from evaluation on the unit span. Traced this distinction
through bounds, splines, regions and native fragments. Checked
point incidence, extrema and dyadic search for refusal before
publishing candidates. The cold parallel tests translate (1,1)
to (4,−1) and the stationary zero-distance result (2,0) to (5,−2)
without demanding a normal at the stationary point. Public allocator
tests also check the operation and family on the error.

### Evaluation evidence

For k equal to 2 or 3, the arch is (kt,2kt(1−t)). Checked the
coordinates and certainty under both policies for t = 1/2 and
t = √2. On x86-64, three warm measurements per policy gave one
request for 104 bytes at the rational midpoint before and after.
At √2 the quadratic changed from 16 requests for 1,248 bytes to
14 for 1,040 and the cubic from 38 for 2,928 to 33 for 2,408.
Separate traces gave zero exact rational comparisons, eight exact
rational products at the midpoint and zero at √2, with no approximate
events. Regression tests pin the rational counts. The evaluation
benchmark completed. Overlap of independent enclosures in the
benchmark alone proves neither exact equality nor a speedup.

### Source review

Matched three prior digests and reviewed the edits to retained
measure, parallel points and structural facts. Read seven additional
files (4,460 lines). Checked positive equality evidence against
shared storage and fresh coincidence decisions, including cancellation,
large and small scales and concurrent readers. Reviewed endpoint
tangent order, transform preconditions, directed fragments and
promotion of a line. For topology checked the constant-coordinate
case, derivative roots near the boundary, contact sides and the
remaining root at 1/4 after deflating 3/4. The 511 interior probes
k/512 cannot find 1/3. The tests distinguish a decided bound from
a symbolic query that could remain uncertain.

Reviewed the quadratic and cubic evaluations, exterior parameters,
weighted and spline segments, depth retry and benchmark controls.
The two quarter-parameter fixtures also have positive roots
(√793−19)/18 and (√3−1)/2 from the residual quadratic factors.
Only the following versions receive whole-file credit.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_retained_measure.rs` `7d6647e8dca5feb8a3d239318ae0d9ab9e2868e86cec89637ee4b03bf8a270e4`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/parallel_point.rs` `a9eb337861f2b89255446851e92730e35a30b6d0d1b7c22002ec1bfa9cbd0fbe`
- Whole-file SHA-256 `crates/hypercurve/tests/exact_structural_facts.rs` `260857a48cb2a99366cdc7c5e0717de3bb445800e1cc80ae676f93a81add8052`
- Whole-file SHA-256 `crates/hypercurve/src/point.rs` `f1d11333613ca168abb7d6d1579e7844c22c5a6870fd3a05b45dc2cd23efd817`
- Whole-file SHA-256 `crates/hypercurve/src/point/equality_tests.rs` `f095ac99ecb548f269c3fa745f965af381bcc916d09526e04f1fa9d12ad59bdc`
- Whole-file SHA-256 `crates/hypercurve/src/bezier.rs` `5cd9348b743068261fb599677cc276dbad657804deb2ba73faba6cb90c94e296`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_topology.rs` `32d852f3b025e26d6f54087631f995131e26c5f2073bc37598e7000c748030d5`
- Whole-file SHA-256 `crates/hypercurve/src/bezier/evaluation_tests.rs` `06c102b4705fc2358f8c7b64a8bd14f4c2ff51e1074d0aefd3ebdbb8ef7513f8`
- Whole-file SHA-256 `crates/hypercurve/tests/hypercurve_bezier_evaluation.rs` `d76cbff0d84dab6d9a15ed9dd5516feb0f142234fd285323914b75665ced76b1`
- Whole-file SHA-256 `crates/hypercurve/benches/bezier_evaluation.rs` `7a3ab9d84f731e3286613e16f0403d6447112c3a9441ed426ac01b6a7918bc4e`

### Checks and limits

Default and all-feature public and private Hypercurve Rustdoc
passed with warnings denied. Checked links, exports, derived
methods, 12,571 and 13,206 declarations, 3,317 and 3,451 fields,
3,474 test fields, 3,870 unit registrations and 116 integration
registrations. The checker initially conflated two modules named
`point.rs`. It now matches paths relative to `src`. Removing two
test sources and six module descriptions in memory triggered the
expected diagnostics, including both point modules separately.

Across the repository 103,430 of 105,286 parsed declarations and
all 1,284 block locals had literal docs. Inner docs accounted for
1,853 modules and included READMEs for three. All 115 tracked
integration digests matched after reviewing the changed guide.
These counts are separate from the whole-file review.

Linux passed 280 default units, 285 traced SVG units, 285 all-feature
units, 22 traced SVG doctests, 116 release cases in six integration
binaries and three allocator tests. Node WASI preview 1 passed 59
unit cases with its experimental runtime warning. Counts overlap.
Formatting, all-feature all-target Hypercurve Clippy, WASM UI
Clippy, native UI, fuzz binaries and selected downstream all-target
checks passed. Cargo warned about the root doc-only dependency
`doc-image-embed`. Full workflows were waived. Regenerated paired
docs in fresh directories and removed a measurement probe from
the disposable example tree before retrying. Verified all six
patches against the parent and the final one against staged files.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-source-evaluation-20261230` at
`0abecad9956c6b614d2ef6da5c6f8455911ba445` retains
`docs/evidence/2026-12-30-source-evaluation` (123 files, 516,733 bytes,
digest `54b5c69879b3824379133837e91a1455438ce5bab40a9ced5bbe167cb54270de`).

## Polynomial lengths and prefix sums (30 December 2026)

Hypercurve owns the bounds on polynomial traversal length, inverse
brackets and oriented Green integrals (P6, P8–P10, P17–P20, P30,
P36). Denied work or storage must stop the measurement without
publishing a prefix or turning a failed comparison into evidence.
Open segments contribute signed integrals. Closing a path, assigning
its material and dividing by total area require separate decisions.

### Control storage and arithmetic

The parent passed 114 selected tests and missed all five new point
refusals. These covered bisection, prefix length, affine speed,
signed area and first moments. Each de Casteljau step now overwrites
one row of coordinate pairs from left to right, preserving each
unread pair. Only points retained on the requested edges need owners.
Three new quadratic or five new cubic controls suffice for both
halves with one shared cut. A prefix takes two or three. Refused
comparison storage blocks even the affine inverse shortcut.

Checked depth-two refinement on x = 4t(1−t) and 6t(1−t), which
turn at one half and have lengths two and three. Refused every
control through both branches and verified exact retries under
both policies. Reviewed the chord and polygon inequalities, power
of two index bound, strict interval order, stationary and reversed
traversals and the need for a right endpoint that actually proves
reachability. Subdivision still takes exponential time in depth.
The work polls do not bound scalar growth or charge root work
for every leaf.

For three calls per policy on x86-64, the following are request
counts and bytes for one call after initialization. All six samples
for each query are in the archive. The first strict sample included
extra requests for the two whole lengths and the signed integral.

| Query | Parent | Repaired | Exact rational products |
| --- | --- | --- | --- |
| Quadratic depth two | 41 / 2448 | 15 / 1560 | 0 |
| Cubic depth two | 55 / 3800 | 23 / 2392 | 0 |
| Cubic half prefix, depth one | 37 / 2688 | 15 / 1632 | 24 |
| Quadratic inverse search | 15 / 728 | 3 / 312 | 16 |
| Affine cubic inverse | 5 / 304 | 2 / 208 | 8 |
| Cubic signed half prefix | 19 / 1336 | 7 / 728 | 26 |
| Quadratic half prefix moments | 27 / 3240 | 18 / 2896 | 78 |

The separate traces had zero exact rational comparisons and zero
approximation events. Tests pin those counts and the products above.
This measures allocation traffic for these calls only.

The public allocator probe also exposed a separate unresolved
Hyperreal issue. On the folded cubic with x controls (0,2,2,0),
refusing the third 104-byte allocation at alignment eight reached
`Rational::add_one` during midpoint addition. An infallible scalar
allocation aborted the test process. The backtrace and original
probe remain in the archive. The allocator matches layouts and
cannot distinguish this payload from a point. Kept the folded
source in typed point refusal tests. For real allocator refusal
used (0,2,0,2), whose interior rows contain only ones. This checks
the three and five actual point requests without intercepting
scalar arithmetic. The point fix does not resolve scalar allocation
failure.

### Cumulative tables

The parent missed initial and growth reservations and accepted an
empty cubic table and a range query after work exhaustion. Both
`from_contributions` constructors now return `CurveResult<Self>`.
The segment constructors accumulate directly in the checked table.
The length hint plus the initial zero must fit. Iterators of unknown
length can grow fallibly. Tests cover overflow before iteration,
refusal during growth, cancellation before fetching the next item,
empty tables, invalid ranges and retry. On x = 1 the line from
y = 0 to 2 contributes (1,1,0). Reversing its image with a different
degree and speed cancels all three integrals. Checked the
[migration](../MIGRATIONS.md) and both rendered signatures.

### Independent comparisons and fixtures

WASI put a later angular replay after a rational moment comparison
on the same thread. The comparison used the approximate terminal
without a local observation, so a subsequent exact object lost
strict replay eligibility. Eight pairs reproduced this independently.
The native parent also failed a minimized angle-addition zero test.
The comparison now records a scoped receipt and explicitly accepts
its unverified ordering for the fixture. An enclosing query still
inherits the qualification. The regression checks the enclosing
receipt and the policy before and after the comparison.

The benchmark unwrapped a refused native edge owner during rectangle
construction. The shared rectangular fixture now propagates errors,
as do the other native curve conversions in this benchmark. Refused
each of the four edges before retrying the original rectangle.
Checked the lens integral, retained cuts, hole and shared edge
examples, checksums, policy adapters and invocation modes. Integrated
the cubic Green forms independently at t = 1 and t = 3/4 and
checked the two polynomial half-prefix fixtures. A timing row or
checksum alone cannot certify the geometry.

Reviewed eight files (2,489 lines), including test macros, allocator
selection and reset on unwind. Changes elsewhere, including the
rational integration tests and the root failure suite, receive no
whole-file credit here.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_metric.rs` `bc2a9341fda2832b0717abdadb802839e612f2d42f0db32b3f1f5449434abab0`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_metric/storage_tests.rs` `8fc6c6741c68793b475d5dcfbfee9825915fbd015f4127fdb5d8a366c469d00a`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment/prefix.rs` `a2313a7d2f9a4de9bd9039bac927e3c9d5d78bdffb8cb2176fd78c938da31b6d`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment/prefix/tests.rs` `8ba7528385f0261bf5e08908a9441a7ef3050bbf2abf08bce140b2b5edcaf8d7`
- Whole-file SHA-256 `crates/hypercurve/benches/bezier_region.rs` `79dd7587cba3f162fbad289a9b1453bc7be9ca044a9bc283f33d4a4c0a05516a`
- Whole-file SHA-256 `crates/hypercurve/tests/support/rectangle_path.rs` `bee9725bc25bb4d323e02018a63f90a27853732015e6c214fab0a3b532bdeb6d`
- Whole-file SHA-256 `crates/hypermesh/src/test_allocation.rs` `1dc75ae63d26827915c4fa6037c476219ef2b33cf8b064e32bb88f2824ea0a46`
- Whole-file SHA-256 `crates/hypercurve/src/test_macros.rs` `e67abadc8e6a83bc0061bed2e7c8d1b9e86005a9612692689cf3f76a7bd8106a`

### Checks and limits

Default and all-feature Hypercurve Rustdoc passed with warnings
denied for public and private HTML. Checked links, exports, derived
methods, 12,573 and 13,208 declarations, 3,317 and 3,451 fields,
3,474 unit fields, 3,883 unit registrations and 87 root storage
registrations. Removing three registration sources and four module
descriptions triggered all seven expected diagnostics. Standalone
benchmark Rustdoc omitted its library dependency. Replaying the
benchmark compiler arguments produced a private inventory of 47
declarations and two fields. The repository scan found 103,447
literal descriptions across 105,308 parsed declarations, 1,858
inner module descriptions, three included READMEs and 1,284 of
1,284 documented block locals. All 115 integration digests matched.

Linux passed 123 default, 127 traced SVG and 127 all-feature
units and 22 doctests. Three public allocation tests passed
on both stable and nightly. Four release binaries passed 88 cases before
the last test and benchmark edits. The final benchmark completed
18 workloads. Node WASI preview 1 passed 127 units and all eight
isolated pairs with its experimental runtime warning. Counts
overlap. Formatting and all-feature all-target Hypercurve Clippy
passed after correcting a missing test import and early iterator
cloning. Verified nine patches against the parent and the final
one against staged files. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-metric-control-storage-20261230` at
`7117c35d734670840025524da354978705b6c370` retains
`docs/evidence/2026-12-30-metric-control-storage` (110 files, 577,321 bytes,
digest `5b5ae09e7795ced0a50380f5e1878831d4205b2acc54e9662f5b9b946ca1a260`).

## Rational shifts and square factors (30 December 2026)

On `42975752ab257a047fe9b4ddf8fc9c7e6b8a276e`, Hyperreal owns
exact rational shifts and square factors. Hypercurve consumes
them in polynomial lengths (P1, P4, P6, P8–P10, P17–P20, P35–P37).
The [original metric witness](#polynomial-lengths-and-prefix-sums-30-december-2026)
and the new public test both aborted on allocation refusal.

### Reproduction and repair

For x controls (0, 2, 2, 0) at y = 0 the cubic 6t(1−t) has a
single turning point at t = 1/2. Its first half has length 3/2
and its total variation is 3. The third request matching the point
layout on x86-64 Linux reached an infallible 104-byte rational owner
while adding one and two. Tracing without refusal counted 18 matching
requests for the first full query and six for its prefix. Repeating
both gave eight and six. Unit shifts and square extraction accounted
for the extra requests. Both passes now show just the five and three
point requests.

- An ordinary permanent integer can initialize its successor in
  the existing signed slots. Ordinary integer subtraction retains
  private differences outside the identity cases.
- For a permanent fraction, use the checked word sum. With d > 1
  and gcd(n,d) = 1, gcd(n ± d,d) = 1, including across a sign
  change. Only eligible results can share a slot. Both transient
  modes still forbid publishing cold fractions.
- When both magnitudes of a permanent fraction are squares, their
  positive integer roots remain coprime. Reuse the reduced root
  and signed unit where possible. Partial extraction still
  rationalizes the residual denominator. Checked both signs, a
  denominator of 2^62, out-of-pool numerators and independent
  private operands against BigRational.

Refused the next allocation regardless of layout around the
scalar sequence. For both the fold and the monotone stationary
cubic, refused each point and checked the exact retry and absence
of another matching request. Checked prefix family, operation and
storage reason, both cumulative tables and the two traced shifts
and one factor pair. No change to geometric predicate order.
Private payloads, multiword limbs and cold fallback storage can
still abort. The [tradeoff entry](feature-tradeoffs.md#rational-shifts-and-square-factors-30-december-2026)
records request traffic and lifetime limits.

### Source and rendering review

Reviewed 16 file versions (6,314 lines). For the three current
arithmetic records on the parent, reviewed every changed line
against the recorded versions. Read the other 13 files in full.
The root storage suite receives credit only for its changed test.
Checked tagged permanent borrows, dynamic strong and weak counts,
unique mutation, cache key expiration and thread transfer. Reviewed
the facade and included arithmetic fragments' wiring, the ten
expanded integer ingress and export pairs, finite float decoding,
signed zero, subnormals and nonfinite rejection. The replay corpus
checks JSON and CBOR and exports the original value. Its integer
cases widen before conversion. The MPFR fixtures check directed
endpoints on an integer grid and register thread-local teardown.

The public summary check caught a missing paragraph break that
merged a line-capacity note into `TransientArithmetic`. Moved
the capacity note to the rational module. Checked both rendered
summaries, documented mixed-fraction display and its separate
reader, and distinguished scientific display's stop marker from
the checked API's cancellation error. The trace macro regression
requires lexical order with tracing and no argument evaluation
without it. Updated the four affected integration records.

- Whole-file SHA-256 `crates/hyperreal/src/lib.rs` `35d5928795c8a5486e8a7ba089cd97f02c323ef4802d62fc43d0808ee4a2c3fd`
- Whole-file SHA-256 `crates/hyperreal/src/problem.rs` `3c37b16e1f94a30e80e1c30dcfe0987dde44bf01c6e6dffed2d12f8833db428c`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic.rs` `174263a5e1cfecb8912d4e5e1681e78a83a4dd366ce9ff48a992b7fc3d39772c`
- Whole-file SHA-256 `crates/hyperreal/src/rational/mod.rs` `d5f6b15f68937ed73f4e5521e4509fc7c446a98c7f41b2af09672f7904b4f793`
- Whole-file SHA-256 `crates/hyperreal/src/rational/parse.rs` `46a183f8789db211d97e1f3bdd285a5f1662efe88413a1952033b73e39762201`
- Whole-file SHA-256 `crates/hyperreal/src/trace.rs` `bdb8184e2c5a718ee3916fb5d82b0deae08be2566fc0f607d36dbf117283f4bc`
- Whole-file SHA-256 `crates/hyperreal/tests/support/mpfr.rs` `40f4fbc2f8fff952ba2f508435bb7867100ac9cdcc65a8797db1856e71a418cc`
- Whole-file SHA-256 `crates/hyperreal/tests/support/mpfr_enclosure.rs` `5b861efd2a7d6f755818b5614474008af83ed30e33579f4492f8dff8c761b915`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/ownership.rs` `027a9d1bff306b61d56897cb6a8c8386bf72e11635d2a9c66a354750dd3fe9f7`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/squares_powers.rs` `6500bcf16311c39b462316a28fe292d97cf01dabd284693935358ed13d5c065d`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/ops.rs` `25b28c6eceef7916e6f6eaaea1e274184078bec3d15453ef08f7c78ca7af97d3`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/retention_tests.rs` `337f4d2fb110ef08095cd6ced2fa4fbfb1b5badb560a64e804a0d332ab201260`
- Whole-file SHA-256 `tests/scalar_identities.rs` `0f3f3fb473a063640e5ed686e6164abda30257b14f530a5dfd2444d828d8bda0`
- Whole-file SHA-256 `crates/hyperreal/src/rational/arithmetic/as_ref.rs` `ef672d0d8231fea65a124406c5ce596a2a68fd7c816d3cadbf9928c229b799dd`
- Whole-file SHA-256 `crates/hyperreal/src/rational/convert.rs` `3cee02b7d8dfe1c1f6f08152303b17c750f484f3183bace72d35b270bb11bb95`
- Whole-file SHA-256 `crates/hyperreal/tests/numeric_roundtrip_formats.rs` `f9c40f7207bd805b6df31ba869a27ed3bbb2af6bff1e46ec8caed02cbfbc68a3`

### Checks and limits

Hyperreal default and all-feature public and private Rustdoc
passed with warnings denied. Checked 2,956 and 3,264 declarations,
468 and 541 fields, derived methods, links and exports. A repeat
with occupied inventory directories was rejected. Fresh outputs
passed. Nightly checked 1,267 unit registrations, 87 storage,
six scalar identity and ten numeric replay registrations. The
repository scan counted 103,451 literal descriptions across
105,312 parsed declarations, 1,858 inner module descriptions,
three included READMEs and all 1,284 block locals. The first
integration check flagged the tradeoff entry. All 115 digests
matched after recording that review.

Linux passed 1,134 default and 1,192 traced Hyperreal units
(four ignored each), 46 all-feature nightly cases, 52 scientific,
public numeric and rational oracle tests, ten replay tests on
each toolchain, 52 doctests and one allocation profile test.
Stable passed the 87 storage and six scalar identity tests.
Nightly repeated four focused cases. Linux and Node WASI preview 1
each passed 127 Hypercurve units. WASI emitted its experimental
runtime warning. Counts overlap. Formatting and all-feature
all-target Hyperreal and Hypercurve Clippy passed. A diagnostic
script initially missed the loop-local fixture. Repeating the
original standalone fixture on both revisions verified the
allocation counts. Checked five patches against the parent
and the final patch against staged bytes. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and R7 split. No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-scalar-midpoint-20261230` at
`78b36a4dfa740aae5ad2a4df5eaaf4e00c37dd20` retains
`docs/evidence/2026-12-30-scalar-midpoint` (97 files, 457,365 bytes,
digest `82472d430c9cfe5a423acfff507a1b5e2b11931678d67d9931a6bf91f570005f`).

## Rational moment storage (30 December 2026)

On `74f5bcb2f4e1175f180453fb7eba47b6efb6d83c`, Hypercurve owns
the oriented area and first moments of each finite Bézier segment
(P1, P4, P6, P8–P10, P17–P20, P30, P35–P37). For supported weights
all three integrals must complete together. Unavailable primitives,
undecided signs and storage errors have different meanings.
A failed query must leave the source usable.

Four tests on the parent missed reservations in reciprocal storage
and quadratic and factored systems. A separate public test aborted
on a refused 192-byte request for the conic x = y = 2t²/(1+t²).
The initial four-request test overlooked matching coefficient rows.
One stable run reused the parent binary and is excluded. With a
fresh Hypercurve build, five refusals returned storage errors and
the sixth aborted. On this host four Real values take the same
space as eight vector headers. The permanent test refuses four
derivative rows, two basis products, two basis lists and two row
tables. It checks for extra requests and retries against area zero
and moments 1/6 and −1/6 from integrating along the unit diagonal.

Use the existing checked power-basis product and product difference.
Reserve division and Laurent rows, factors, basis lists, augmented
rows and output before filling. Borrow the normalized pivot during
elimination in the original row order. Keep each completed reciprocal
power available across a refused extension. Reject invalid recurrence
multipliers before growing the table. Tests check cancellation during
table publication, row assembly and solution allocation, a row swap,
a singular basis, repeated cubic factors and a quartic resolvent.

### Measurements and scope

Each row compares warm development request counts and total requested
bytes on x86-64 Linux. The columns include temporary storage and
resizes. Three samples per policy followed a preliminary evaluation.
The first strict sample included extra requests. The other five
agreed on each revision. Separate dispatch runs preserved the listed
exact rational products with no approximation events in either mode.

| Integrand on [0,1] | Integral | Parent requests / bytes | Revised requests / bytes | Products |
| --- | --- | ---: | ---: | ---: |
| (1−t²)/(1+t²)² | 1/2 | 26 / 4,848 | 18 / 3,504 | 79 |
| (1−5t²)/(1+t²)⁴ | 1/8 | 56 / 14,256 | 40 / 9,936 | 471 |
| (1−2t³)/(1+t+t³)² | 1/3 | 926 / 60,696 | 913 / 57,672 | 285 |
| 1/((1+t)⁴)² | 127/896 | 220 / 38,344 | 212 / 34,888 | 761 |
| (1−5t²)/((1+t²)²)² | 1/8 | 133 / 24,944 | 120 / 20,480 | 629 |

Rows two and five integrate the same function but can produce
different expressions. An initial structural comparison failed on
the repeated factor. Both measured revisions require certified
equality to the independent integral, including the exact 1/8 from
the endpoints of t/(1+t²)³. These probes establish neither a general
performance bound nor a comparison of latency, peak storage or linked
sizes. No extension of the supported weight families or change to the
public modeling API.

A separate Hypersolve probe squared 1+t² and verified all five
coefficients. Refusing the unit row, first product or second product
in separate processes still aborted (48, 144 or 240 bytes). This
affects the shared `polynomial_power` used by the cubic and factored
reductions. The public conic regression uses direct products.
Scalar allocation and arithmetic failure paths also need review.

Reviewed all 4,073 lines of the following versions, including the
coefficient and pole assumptions, cache reuse, public consumers,
subdivision, reconstruction and the difference between strict
assertions and tests allowing terminal comparison. Reviewed only the
added public refusal case in `tests/storage_failures.rs`.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment.rs` `c0e29ace747e91a4d50b92e64c885b9ece81ecf183e1068e69b85ae485d8e105`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment/cache.rs` `383238d25a186ead58ac39a097af1d0b06419b9408e84d2d0c24feca79b3bbbc`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment/system.rs` `c89c276c7adce87ee9f4dfe01cc7e447926deb83c92bf78d218356bfa6378f1e`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment/storage_tests.rs` `4175295b4658ef6608b494e4a39ed89e9c8452f71f57fe9cc93be67d72f6b5c3`

### Checks and limits

Hypercurve default and all-feature public and private Rustdoc
passed with warnings denied. Checked 12,575 and 13,210 declarations,
3,317 and 3,451 fields, public and private derived methods, exports
and links. Reusing an occupied inventory directory failed as expected.
The test build covered 3,474 fields and all 3,895 registrations.
Removing the four module descriptions and the three test sources
in memory was detected. Checked all 88 storage test registrations.
The repository scan found 103,465 literal descriptions in 105,329
declarations, 1,861 inner module descriptions and three included
READMEs. All 1,284 local declarations and 115 integration digests
matched. These inventories do not replace whole-file review.

Linux passed 139 focused default and 144 traced SVG units, 144
all-feature nightly units, 22 doctests, 54 fit and offset tests,
88 public storage tests and four focused nightly storage cases.
Node WASI preview 1 passed the same 144 traced cases with the
experimental runtime warning. Counts overlap. Formatting,
all-feature all-target Hypercurve Clippy and storage test Clippy
passed. Fixed intermediate test access to private cache fields
and a shadowed product name. Verified eight patches against the
parent and the final patch against staged bytes. Full workflows
were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-rational-moments-20261230` at
`01e5cb955a3c6527079879f38839f74d0c463f62` retains
`docs/evidence/2026-12-30-rational-moments` (118 files, 377,542 bytes,
digest `ba3603d7ccabc80d21c219604df40e1df6e6200a18de8fa1732f5e94ab8482c3`).

## Single polynomial powers (30 December 2026)

On `5bfd97d4d9e91909ac89f283b417b9100e75163e`, Hypersolve owns
single powers of ascending coefficient rows. Hypercurve uses them
in integral reduction, offset cusp equations and recursive projective
queries (P1, P4, P6, P8–P10, P17–P20, P30, P35–P37).
A refused power cannot become a geometric decision.

The [moment probe](#rational-moment-storage-30-december-2026)
reproduced three aborts when squaring 1+t². Two new public tests
also aborted against that kernel on x86-64 Linux. The cubic unit
diagonal with weights 1, 2, 4, 8 needs thirteen coefficients for
(1+t)¹² (624 bytes). The √2 left offset of (t,t²) needs seven
for (1+4t²)³ (336 bytes). Each original input now survives the
refusal. Retry requires the exact area and first moments 0, 1/6,
−1/6, or a regular source and the unique cusp at t = 1/2.

`polynomial_power` returns `Result<Vec<Real>, TryReserveError>`.
All sixteen calls were updated in place. Reuse the checked unit
row and left-major product. For nonempty input of length m and
exponent k, the full length is 1 + k(m−1) even with high zeros.
Check that layout before starting. Keep the unit for exponent
zero. Positive powers of the empty polynomial return an empty
row immediately. Constants can still require one step per power.
No total work or scalar allocation bound follows.

Permanent tests deny all three row widths, recover the five
coefficients of (1+t²)², require the twelve exact rational
multiplications without approximation, preserve explicit high
zeros and distinguish an empty power from a capacity overflow.
The five rational integral traces still pass under both policies.
The other coefficient and grid functions with unchecked allocation
remain open. Their documentation now describes padding, allocation
and the available checked operations.

Reviewed the complete bivariate arithmetic file and updated the
[previous moment review](#rational-moment-storage-30-december-2026)
against every changed line. Reviewed the remaining caller and test
changes in context without counting those files as complete.

- Whole-file SHA-256 `crates/hypersolve/src/bivariate_arithmetic.rs` `89c6860fde8943b913506e7b124ffea5beb14d5a857f7fd7453cb1f3e2b93b93`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment.rs` `a3fb07337022cdab650ebfc2e9bfdabfe62b1879683cadf31c43c259a1ccc59d`

### Checks and limits

Default and all-feature public and private Rustdoc passed with
warnings denied for Hypersolve and Hypercurve. Checked 6,441 and
7,109 Hypersolve declarations, 12,575 and 13,210 Hypercurve
declarations, fields, derived methods, links and exports. Nightly
checked 740 and 3,895 unit registrations and 313 tensor and 90 public
storage tests. Across the repository, 103,468 of 105,332 parsed
declarations had literal documentation, 1,861 used inner module
documentation and three included READMEs. All 1,284 block locals
and 115 integration digests matched.

Linux passed 143 focused default and 148 traced Hypercurve units,
eight Hypersolve units, 13 default and 15 traced tensor cases,
61 doctests, 90 storage cases and all 54 release fit and offset
tests. Nightly repeated 148 and eight units, 15 tensor cases and
three public regressions. Node WASI preview 1 passed 148 and eight
units with the experimental runtime warning. Counts overlap.
Formatting and Clippy passed for the affected targets, including
all features and targets in both libraries. The tested checkout
matched all 5,329 staged paths except the preceding two audit
ledgers and archive index. Verified the patch against its parent
and all seven tested file digests. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-single-polynomial-power-20261230` at
`441cf17df87a94b2773d84c090dbe6caeaca6a5d` retains
`docs/evidence/2026-12-30-single-polynomial-power` (81 files, 242,620 bytes,
digest `d85ad56855c41afaf3faca639aa3b24b808ebdcf1ea4594b2d48b49a73ceb307`).

## Parallel cusp equations (30 December 2026)

On `87fb3e16ab0cba9294a4e2e0de21655e5c50b3c7`, Hypercurve owns
the offset equations, source selection, caches and failure channels
(P1, P4, P6, P8–P10, P17–P20, P30, P35–P37). The
[power check](#single-polynomial-powers-30-december-2026) handled
the first seven-slot row for the left parallel of (t,t²) at distance
√2. Refusing the next 336-byte allocation aborted the process while
subtracting S³ from K². The public storage test now denies each
allocation in turn. Both return a classification blocker for storage.
The same carrier then isolates just t = 1/2 on the unit range.

### Equations and selection

With H the tangent numerator over W², form S = Hₓ² + Hᵧ² and
K = d W² (H′ₓ Hᵧ − H′ᵧ Hₓ). On a regular source the squared
equation requires K < 0 to select the cusp sheet. Retain the source
pole guard, ordered event roots and one-sided scale tests. A
positive curvature term can exclude a cusp even when the squared
equation vanishes identically. A quadratic shortcut with constant
negative K and an empty speed row has no solution because its target
speed squared is positive. The bounded derivative proof can decline
an equality while preserving the exact expression. A resource
refusal blocks the derivative. An angle-addition zero forces this
path in the test. A simpler radical was resolved before allocation.

The shared power rows preserve high zeros, coefficient order and
asymmetric padding. The recursive caller removes structural zeros
before substitution. For the supplied degree n, clearing Dⁿ P(N/D)
retains each denominator factor. With N = 1+2t and D = t−1 the
padded cubic for u²−1 has an extra zero at t = 1. The cleared equation
cannot admit that pole. Squared frame equations still require the
positive radical and a selected source root. The tests reject each
row of a five-by-three frame equation and the two-column parameter
map, then check the coefficients or the selected value.

Source speed and distance-specific PH offsets now use separate
fallible shared owners. Refusing the former leaves both caches empty.
Refusing the latter preserves a completed speed proof for retry.
For (3t−t³,3t²) the four six-slot product and numerator reservations
can each fail before publishing an offset. Retry verifies speed
3+3t², both displaced endpoints and degree five. The retained-run
regression exposed an early error escaping the classification channel.
It now also refuses partition and output tables by element type in
both directions, preserving the earlier assertions.

The [measured tradeoff](feature-tradeoffs.md#parallel-cusp-equations-30-december-2026)
differs by axis. On (t,t²) at unit distance both policies and axes
retained S = [1,0,4], K = [−2,0], residual [3,0,−12,0,−48,0,−64],
45 exact rational multiplications, 41 zero constructions and no
approximation event. The warm first axis requested 96 more bytes
and the second requested 192 fewer. This probe cannot establish
throughput, peak memory or a universal resource bound.

Reviewed parallel construction and its tests, the cusp equations,
power rows, PH recognition and materialization, and quotient products
through the Leibniz recurrence. Reconciled the [moment review](#single-polynomial-powers-30-december-2026)
with the moved helpers. The other caller edits were reviewed locally.
The remaining algebraic cusp frame products and owners, unrelated
translation paths and exact scalar allocations still need separate
checks.

- Whole-file SHA-256 `crates/hypercurve/src/bezier_moment.rs` `3c27a6624d102e17580ea4e1eda9369c04dca952e0bcb536969527809fc9ac9b`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/parallel_construction.rs` `e9f19a8689924bc830a03cfae34f44a90edc38b58d18646b3d61276e404508ba`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/parallel_construction/tests.rs` `87fb6638153ddc388ceba8a645b7351f601a9cf64ee6e49a69f484f8598a9bfa`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_power.rs` `47ad39510f133984f7802d5576df930ff4a874e3614d2af44733cbc6416090a2`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/parallel_construction/cusp.rs` `72e7e9f39bef64b1dd7d5c6fc0897687d914382a80abd37e370055c5cf7ec1e1`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/parallel/pythagorean_hodograph.rs` `b76eac92d67e72eb4caeda6c30a8486ad7727a85b680b2f3990059f1cbfa3cbe`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_algebraic_image/quotient.rs` `e26607af17022871e1411602ad5ba627ce5137a6a232eac236c07a599c96cadd`

### Checks and limits

Default and all-feature Hypercurve public and private Rustdoc passed
with warnings denied. Checked 12,583 and 13,218 declarations, fields,
derived members, links and exports. Nightly checked 3,904 unit and 90
public storage registrations. Negative controls removed three test
sources and six module descriptions in memory. Across the repository
103,484 of 105,350 parsed declarations had literal documentation,
1,863 used inner module docs and three included READMEs. All 1,284
block-local declarations and 115 integration digests matched.

Linux passed 128 default units, 129 traced units, 29 related
predicate and projection cases, 22 doctests and 90 public storage
tests. Nightly repeated 129 units and three public regressions.
Node WASI preview 1 passed 129 units with its experimental runtime
warning. Release passed 54 fit and offset tests, four parabola
identities, two repeated-offset identities, three cusp-region cases
and 13 SVG replay cases including fresh-process use. Counts overlap.
Formatting, Hypercurve all-feature all-target Clippy and public
storage Clippy passed. Replayed six patches against the parent and
verified the 19 tested source and script digests. Full workflows
were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-cusp-equations-20261230` at
`89e95750360ea972a87c297ae4668af2311a2482` retains
`docs/evidence/2026-12-30-cusp-equations` (98 files, 412,773 bytes,
digest `a3835007b57ef0255a977ac612447a77aec9999e3a044faf930ff7c6e087882a`).

## Selected circle frames (30 December 2026)

On `03d7e5260b5fdb5d22fb2cd55e584521bea0b949`, Hypercurve owns
the frame, chart, evidence and operation failure channels (P1, P4,
P6, P8–P10, P17–P20, P30, P35–P37). Take the positive root of
t²−1/3, center (0,0), normal (1,0), unit weight and distance one.
Refusing the first one-slot Real row during reduction returned a
successful point with the retained expression. The caller treated
a resource failure as permission to skip coordinate reduction.

### Failure and retry

The one-root frame now reserves the rows for the center plus normal
and quarter-turn terms before reducing the three homogeneous
coordinates. A refused reduction propagates. A proved zero weight
remains a topology error. Only a non-resource decline can retain the
certified expression. The regression refuses each of 14 construction
and copy rows and the next three reservations separately. It checks
denied work, the selected equation and the exact point (1,0) on retry.
The tangent case recovers (3,4) over unit weight. Both policies run
the same checks.

Reversal negates the signed radius and switches traversal. The
complement keeps traversal. Each new half shares the frame and owns
an empty equation cache. A refused shared owner now reaches the
construction, incidence, corner or fillet caller. Retrying a reflected
direct frame with x′ = 5−2x and y′ = 2y−7 checks both diameter
endpoints, signed radius −2 and the retained selection. The parallel
and chord normal cases deny their inner owners separately. The
test-only cusp constructor still requires positive squared speed,
negative signed curvature polynomial and a vanishing residual.

### Review boundaries

Reviewed the represented and recursive circle frames, the extracted
rational frame and the new storage tests. Reconciled the checked
power rows, storage conversions, incident point chart choice and
three earlier conversion test files with their preceding reviews.
Other caller changes received local review only. The recursive
affine substitution keeps descending Horner order and propagates
row failures. Retrieving the field base can still build an unchecked
extension list. Individual scalar allocations remain separate.

The numerator probe evaluated the displacement of (2+3t,0) by
five times (1,0). Before and after the change the result was
[7,3] and [0]. Across both policies the warm calls each requested
four allocations totaling 240 bytes. Separate traces counted two
exact rational multiplications, two zero constructions and no
approximation event. These figures cover the numerator pair alone.
They give no bound on reduction, peak memory or operation latency.

- Whole-file SHA-256 `crates/hypercurve/src/storage.rs` `0867092fba12d5f3fc0b0c54efd8540165872a1be25abfaf8655e964d660afef`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/frames.rs` `75008d8de420ea586e26defb7f1313dc5a61cbe751528dac9e17318cc58eed71`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/rational_frame.rs` `3ed690e9bbc6affc87fb820f233403ff8f7a9699551d02beaa931eaee9399da5`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/frame_storage.rs` `896d540a1ae77b635c0a7399981daad949397e0d6f081eac8253ad7c7dff883c`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/chord_tangents.rs` `2c8f68a4f8074a6f7514875a7305f7e09ed878d6a367b1ca52a98c5a4b7548d1`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/cusp_center.rs` `7092fd5dfcdf798eb4d9fc18e63eb97a134895cf1d0efe648385072fa87aae09`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/circle_residual.rs` `6c030945433030d88cc4d08aa120ade839797d4f3edb21395dc831bd8510fd3e`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/incident_point.rs` `fd3768cab86afb371f2fd798eef94430412a3ed83163a978e8277ba46038be55`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_power.rs` `5733b06182bc2611964bc9e9a6f468fd89d0cc5e32e2802ed1b2e9d3bfd93fb5`

### Checks and limits

Default and all-feature Hypercurve public and private Rustdoc passed
with warnings denied. Checked 12,587 and 13,222 declarations, fields,
derived members, exports and links. Nightly checked 3,909 registered
tests. Negative controls removed two test sources and three module
descriptions in memory. Across the repository 103,492 of 105,360
parsed declarations had literal documentation, 1,865 used inner
module docs and three included READMEs. All 1,284 block-local
declarations and 115 integration digests matched.

Linux passed 143 default and 147 traced unit tests, 13 additional
geometry tests, 22 doctests and 90 public storage tests. Nightly
and Node WASI preview 1 each passed 147 units. Node emitted its
experimental runtime warning. Release passed 13 analytic region,
34 stationary fillet and 11 SVG circle replay cases including
fresh-process replay and subsequent Boolean use. Counts overlap.
Formatting and Hypercurve all-feature all-target Clippy passed.
Replayed both patches on the parent and verified 30 tested file
digests. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-cusp-frames-20261230` at
`f745775b20f010173fecab43da649d55df655134` retains
`docs/evidence/2026-12-30-cusp-frames` (68 files, 291,027 bytes,
digest `15fa7ce19edc923c9ac11f6b8fbafc4da5d389f8348ce8cae271c81499e20bc0`).

## Quadratic field paths (30 December 2026)

At `66881008b0fc55a8c0d8abe71f10121e07fce0af` Hypersolve owns
the path of positive generators above a selected tuple with two speed
radicals (P1, P4, P6, P8–P10, P30, P35–P37). Adjoin √2, √3, √5
and √7 over the real cube root of two with unit speeds. Refusing
32 bytes during `extension_embeddings_to_equivalent_tower` against
the field itself aborted the process on x86-64 Linux. The former
combined getter grew a vector even when only the base was used.

### Contract and replay

The [migration](../MIGRATIONS.md#inspect-or-replay-a-recursive-quadratic-field-2026-12-30)
separates borrowing and counting from ordered replay. Each extension
has a single immutable shared parent. Following parents to the base
recovers the original handle and counts each adjoined level exactly
once. Reversing the collected handles restores parent-before-child
order. Lookup performs no equality or sign decision. Joining still
scans candidate generators from the oldest forward and requires
proved equality on the selected sheet before reuse.

The new tests deny all allocations for metadata at depths zero to
four. They refuse each nonempty path, both sides of equivalent
embedding, the candidate path and the paths used by three kinds of
transport. They cancel at reservation and retry, check all four
parent identities and require the independently constructed √2 to
map to the original first generator under both policies. The
[layout observations](feature-tradeoffs.md#quadratic-field-paths-30-december-2026)
cover depths one through seven. No total memory or throughput claim.
Creating a base, extension or shared coefficient still uses
infallible shared allocation. Path checks cannot guarantee recovery
from those separate allocations.

### Review boundaries

Reviewed the extracted tower logic, new rejection tests, native
source evidence, source-union tests and shared quadratic fixtures.
The fixture review distinguishes dense coefficient rows from sparse
input, half-open selection from exact witnesses, shared policy counters
from scalar signs, and structural zeros from unresolved identities.
Reviewed independent-source Hypercurve tests through the two-field
cubic contact, blocked joins, speed remainders and the equal-axis
reduction x¹² = x⁵/2 for x⁷ = 1/2. In Hypersolve the corresponding
test selects x⁷ = 2 and checks 2x⁵. Reconciled the two previously
reviewed cusp files with the borrowing changes. Other callers
received local review only.

- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/tower.rs` `7541fbfa38df06745dd46f11e390e27b75fa2fc949d482e2440803c7eba9900f`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/tower_paths.rs` `85fd0461baaf3a90fc00cea472290b12244ec3c615bbd676d2b954faa578779d`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/native_base.rs` `4c454c5d65663f861137a9293a8fabac17f360c5aa811ff1d18c0b951376bd8f`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/source_union.rs` `7cf304159bb1beb80ef0f5c5d3e19e89d43ff9d786b554d788134947f5651933`
- Whole-file SHA-256 `crates/hypersolve/tests/support/recursive_quadratic.rs` `2091a4d2f9a075fce8001c42988cdb99536221361fe4fc92a57fd69c8cc74d6e`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/independent_sources.rs` `47219175f9f172baa4aecf375ce8d786f97697e520f375be7a03bf7788725fe2`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/conversion_tests/cusp_contact.rs` `99858a84de0ce0af3339741589da45a0ee4c437f8ec9b18eabc4d4144b3a3671`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/frames.rs` `457d584c94d2be08b389ed1cfab1de669b17ae617fa7ecf4641aae0e66d5f6ee`

### Checks and limits

Default and all-feature public and private Rustdoc passed with
warnings denied. Checked 6,444 and 7,112 Hypersolve declarations,
12,587 and 13,222 Hypercurve declarations, fields, derived members,
exports and links. Verified eight public and ten private-view tower
methods in both configurations. Nightly matched 492 solver integration
and 3,909 Hypercurve unit registrations. In-memory deletion of the
independent-source registration and its module docs failed the guards.
Across the repository 103,501 of 105,371 parsed declarations had literal
documentation, 1,867 used inner module docs and three included READMEs.
All 1,284 block-local declarations and 115 integration digests matched.

Linux passed 468 default and 492 all-feature Hypersolve integration
tests, 38 traced Hypercurve units and 39 solver and 22 curve doctests.
Nightly repeated the 492 and 38 tests. Node WASI preview 1 passed
51 solver and 38 curve tests with its experimental runtime warning.
Release passed 13 analytic region, 34 stationary fillet, 11 circle
and 13 parallel SVG replay tests including fresh-process reuse.
Counts overlap. Formatting and all-feature all-target Clippy passed
for the affected crates. Both patches replayed on the parent and 29
tested file digests matched. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-field-paths-20261230` at
`f80b12e03c2903e68deef81e92dda830072980d5` retains
`docs/evidence/2026-12-30-field-paths` (97 files, 495,601 bytes,
digest `f3435ea022ad3dca4cbd96a8c87962ce5062ce94307888f4e79cec7f4281d6fa`).

## Recursive quadratic owners (30 December 2026)

Hypersolve owns the selected base, positive radical extensions
and coefficient coordinates (P1, P4, P6, P8–P10, P30, P35–P37).
At `3b52ed445c57c766edc23198e105303e67f47a8c`, build an empty
source tuple with two unit speeds, extend by √2 and form 0 + 1√2.
With all inputs built, refusing the single allocation at each stage
aborted three separate processes on x86-64 Linux. The requests were
200, 40 and 272 bytes. The initial probe accidentally required a
source axis. The corrected probe uses rank-zero singleton tensors.

### Construction and failure

The [migration](../MIGRATIONS.md#propagate-recursive-quadratic-construction-failures-2026-12-30)
changes native shared handles and returns typed errors from extension
and element construction and scale normalization. Each owner is built
with a checked allocation between work polls. A stop after allocation
drops the unpublished handle. A base still verifies local evidence
against the input order. The caller proves positivity before extending.
Both coordinates of a + b√r must belong to the same immediate parent.
Only an unsupported image can decline in an optional field search.
Hypercurve preserves topology errors for required but incompatible
extensions and propagates resource failures through its existing proof
channels.

Normalization traverses retained then radical coefficients once per
shared value, rebuilds in the same order and replaces the tuple only
after success. Denying either rebuilt value leaves every original
handle in place. Other tests cancel inside each owner allocation,
deny generator and lift coefficients, and stop join and rebase before
publication. Retrying under both policies proves a positive generator
with square two without calling the deferring authority.
[Allocation measurements](feature-tradeoffs.md#recursive-quadratic-owners-30-december-2026)
exclude scalar setup and checks. Selected polynomial wrappers still
allocate separately with `Arc::new`. Scalar internals, recursive stack
space and total work remain outside these allocation guarantees.

### Review boundaries

Reviewed the extracted constructors and scale normalization, refusal
fixtures and selected definition export. Export tags distinguish
field, scalar and native allocation identities within one traversal.
Parent-first dependencies use earlier record indices. Replay checks
parent identity and the positive sheet before building an extension.
Reconciled the five previously reviewed files below with changes to
tower operations, replay, fixtures, handle identity and the exact
normalization error. Other edits received local review only.

- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/owners.rs` `e28f500ae0fb26a977ed295513339285b69ce781dffac41fd6ff886845cfbfff`
- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/normalize.rs` `c078a7b372c738548f006fe468e4c9da85468616e708d09185d8eddf43261568`
- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/tower.rs` `1848e92c3917bb43c183f990737f1dfd1857be54151337a162f9103b5fe04419`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition/encode.rs` `378ada51a9b0eeaba9a4cfc08efd67073f0951f5b97b4dd7ff8148c41df0ab20`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition/replay.rs` `0ed04bcc86c6b7e5a0f0553d53c8d11b2a838db537999233ba1539abe45c50d6`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/field_owners.rs` `fb06b583b64721d44064920bcebf66e4245912ee6b0407a72a8abb849776d209`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/tower_paths.rs` `8f3a17875ca1f1c90d5e9f6a262dc61d5ee82d030d3cc130ef4cdfd4961e6b10`
- Whole-file SHA-256 `crates/hypersolve/tests/support/recursive_quadratic.rs` `8351f325ee0e59cb872da5b6fc5dc4718fc69094cafe837de96d4207103bfa0f`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/selected_rows.rs` `1340ddd18068c1e00bf6e4435c6b91c28d70bba6a75eaaec1166cd6adfe89bfc`

### Checks and limits

Default and all-feature public and private Rustdoc passed with
warnings denied. Checked 6,447 and 7,115 Hypersolve declarations,
12,587 and 13,222 Hypercurve declarations, fields, derived members,
exports and links. Verified the seven construction and normalization
methods in each view. Nightly matched 496 solver and 3,909 curve
test registrations. Removing the independent-source registration or
its module documentation in memory failed the guards. Across the
repository 103,510 of 105,383 parsed declarations had literal docs,
1,870 used inner module docs and three included READMEs. All 1,284
block-local declarations and 115 integration digests matched.

Linux passed 542 default and 566 all-feature Hypersolve integration
tests, 78 traced Hypercurve units and 39 solver and 22 curve doctests.
Nightly repeated 496 solver and 78 curve tests. Node WASI preview 1
passed 72 solver and 78 curve tests with its experimental runtime
warning. Release passed 13 analytic region, 34 stationary fillet,
11 circle and 13 parallel SVG replay tests including fresh-process
reuse. Counts overlap. Formatting and all-feature all-target Clippy
passed for both crates. Both patches replayed on the parent and 26
tested file digests matched. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-field-owners-20261230` at
`e03944b60466857b13d2873f058b06ca5419221f` retains
`docs/evidence/2026-12-30-field-owners` (99 files, 551,415 bytes,
digest `6795e7b713097b26814b4b19e959547cf6269f3b93be6bb2b4de5fa2ea7337df`).

## Selected polynomial owners (30 December 2026)

At `f6e3f145157f92f3ac73ebf51bb5431b6b8ee1d7` Hypersolve owns
field selection, projective values and ordered coefficient contexts
(P1, P4, P6, P8–P10, P30, P35–P37). Start with an empty source tuple
and two unit speeds. Wrap the field, embed two, select x³ = 2 in
(1, 2), construct the generator and normalize (6, −12) in the
native and cubic fields. Refusing the final shared allocation at
each stage aborted six processes on x86-64 Linux. The initial cubic
probe missed because the first selection made one more request.
Counting only matches for the measured final layout reproduced all six.

### Construction and failure

The [migration](../MIGRATIONS.md#import-a-native-field-into-a-selected-polynomial-field-2026-12-30)
makes native import fallible. Both field layers share checked
allocation and work polls. Selection retains the lifted equation
and singleton proof even when it can use a lower-degree relation.
Quotient coordinates still require a positive denominator at the
selection. Normalization multiplies by the product of the other
denominators and rescales the entire parent row together. It binds
the reduced coordinates directly to their field. Independently
normalizing each replacement could lose the common scale.

Tests reject allocations during construction, join, normalization
and replay. Exporting the original and failed tuples together
checks that both entries still name their original nodes. Subsequent
operations verify the positive cubic root and zero residual, embedded
equality and normalized values 1 and −2. The first measurement
harness mistakenly expected normalized entries immediately after
a refusal. The corrected probe checks a successful retry.
[Allocation counts and requested bytes](feature-tradeoffs.md#selected-polynomial-owners-30-december-2026)
cover three runs of each operation per policy. They exclude
assertions and give no bound on scalar internals or total work.

After denial of one root refinement in a zero budget, the parent
still returned successful same-field lift, zero addition, unit
multiplication, retained join embedding and structural zero separation.
Both ordered contexts also copied a coefficient. The native separated
sign already stopped. Polling before the lift shortcut and both
copies now propagates the recorded denial on all these paths.
A fresh zero budget permits the same uncharged operations.

### Review boundaries

Reviewed selected field representation, strict sign dispatch,
arithmetic, local reduction, root validation, ordered-field adaptation,
joins, interval filters and the new owner regressions. The filter
uses the positive denominator proof for the final numerator only.
Parent coefficients require full quotients. Memo keys refer to live
nodes in one graph and refined keys include the step count. A join
can use the parent generator only after correspondence or selector
and equation checks.

Reviewed definition storage tests and the independent normalization
oracles, including a negative local denominator, repeated roots and
perturbations by 2⁻¹⁰⁰. Reconciled twelve previously reviewed files
with their deltas. Ten source-free unit-speed fixtures now share
one fresh constructor and six local classification checks use the
existing test helper. Other touched files received local review.
No new CORE behavior was inferred from solver failures.

- Whole-file SHA-256 `crates/hypersolve/src/classification.rs` `0267d273d60d5785d9d2b04322afc940cdb4bb3c5bd268da7270377c091cc873`
- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/owners.rs` `4c578e0a1d7b918e2b23fe4a2c42a1ace5e74b8eb8a8a0ec991e52d064429533`
- Whole-file SHA-256 `crates/hypersolve/src/recursive_quadratic_field/normalize.rs` `73a5ae8fb6909014170ef18766c9e4b06787cab92797a63cd28b50e4153324d2`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field.rs` `4a8b924bd95554bfc39e823cf63df7bdda5c2523c4e148d664c5a7566407f727`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/join.rs` `272481b192cd9a98f6e378c4f212fb6220f9ea9da945db15c93a858114a96154`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/normalize.rs` `cef0e467733c38dd3febfdcbc86192d833ac876b4f6fe4ffc6ab2f407de8c3dc`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition/replay.rs` `ea4b0b780c292c7c8fdd73eeae17825ce062ddb0333a9a58cd3af41423c0df8a`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition/encode.rs` `f521ec2165d81b9bcc8f92b4db710eef3c8c1c7dec5d9ab9bd871e616560392e`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/polynomial_field.rs` `16ac6bcc8fd96de4d4968ccbc263a0485ef5bce4246e983735a3d794b321c1bc`
- Whole-file SHA-256 `crates/hypersolve/tests/support/recursive_quadratic.rs` `44cc3995fdf5f775af4113270304e35d8f9a1eff93216c29dff14dcbf536031f`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/field_owners.rs` `c1d628e4067c80165e60becf096b3a576d396ff394cc36f95b7e59c773573f16`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/native_base.rs` `ec13f593857558b4b0ea1c576212c32920d7c20fb0148be4f83de587c1d2940b`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/selected_rows.rs` `f22db796af93bc46a02d5af41577a11b1a4b2cff8cbee1a963969437e684ec62`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/source_union.rs` `4589457f597a4d6c5bc9f29d1f1c1d91480b0fb627970b4b7f052e06c6af756c`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/definitions.rs` `f7fdaf91f10393e2582a2524184be2f223e9f0bf81d477ac6cf4cdd6155d2499`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/selected_owners.rs` `16fde7f8c96633eeb831cff6c5888b9b073c3257e5e8f9529baa587d7e2efcda`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_normalization.rs` `3fb89597189f8cff1ad0b813107bdf1781f5121f7ece7191107fcf0a5f71789d`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/filter.rs` `98b3da6bded33655aa5133dadef0f081461fe809b0b5a6e245c729cb3896845d`

### Checks and limits

Default and all-feature public and private Rustdoc passed with
warnings denied. Checked 6,449 and 7,117 Hypersolve declarations,
12,587 and 13,222 Hypercurve declarations, fields, derived members,
exports and links. All four views show the full import result and
error type. The first inspection expected an alias in private pages.
Nightly matched 594 solver and 3,909 curve test registrations.
Removing the independent-source registration or module documentation
in memory failed the guards. Across the repository 103,508 of 105,382
parsed declarations had literal docs, 1,871 used inner module docs
and three included READMEs. All 1,284 block-local declarations and
115 integration digests matched.

Linux passed 581 default and 605 all-feature Hypersolve integration
tests, 87 traced Hypercurve units and 39 solver and 22 curve doctests.
Nightly repeated 594 solver and 87 curve tests. Node WASI preview 1
passed 81 solver and 87 curve tests with its experimental runtime
warning. Release passed 13 analytic region, 34 stationary fillet,
11 circle and 13 parallel SVG replay tests including fresh-process
reuse. Counts overlap. Formatting and all-feature all-target Clippy
passed for both crates. Four patches replayed on the parent and 33
tested file digests matched. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-selected-owners-20261230` at
`92870b7ebceec1815457d688bd75e15dc5e133d0` retains
`docs/evidence/2026-12-30-selected-owners` (136 files, 822,227 bytes,
digest `94d9b5a84e8bd12d5cea17d12ef3e032a468e0eb5094645df3ef916c4518b16f`).

## Retained query cancellation (30 December 2026)

Hypercurve owns publication of rational point forms, their selected
queries and ordinary Bézier projections. Hypersolve owns the closed
enclosure and retained field value (P1, P4, P6, P8–P10, P30, P35–P37).
At `026a7708d17cdec04840e8e2ce01c97f7643187d` evaluate 1/4 at
(0,1), reverse the unit chart, then bisect twice. Deny a refinement
before reading the wide and singleton queries. The original value,
both guarded recipes and both singleton projections still succeeded.
Native parameter reuse also succeeded. Wider bounds reported
`Unsupported`, allowing a fallback. The complemented field calculation
and enclosure refinement already reported exhaustion. Cancellation
during a copy or while installing the two operands of a sum could
still leave a successful inner result. The outer work scope reported
cancellation in each case.

The query now checks work before and after recipe construction.
The chart delegates to that check. Both orientations observe stopped
work when retrieving a field element. The internal singleton projection
needs no policy argument or independent curve error. It returns
`Unsupported` for wider bounds only while work permits a decision.
The selected scalar dispatcher and parallel center consumer use it
directly. Form copies and classified queries check work, scaling
reuses the checked copy and a sum checks publication after retaining
its operands. No support or public signature changed.

`stopped_query_reuse` checks both policies, both orientations, empty
reflection caches after denial, final row cancellation, zero-unit
retry, direct field residuals and dispatch. `interrupted_form_publication`
uses y³ = 1/2. The original quotient is −3/2 and its sum with itself
is −3. Both operands retain the exclusion at y = 1. Tests inspect
inner blockers and the outer cancellation receipt separately.
[Allocation and dispatch measurements](feature-tradeoffs.md#retained-query-cancellation-30-december-2026)
distinguish a fresh call from a retry following the premature work.

Reviewed all 4,227 lines in the twelve versions below. Traced
strict dyadic expansion, endpoint admission, midpoint bisection,
the native and selected interval conventions, ordered references
and graph limits. The replay fixtures check denominator rejection,
unused invalid nodes, the 2⁻¹⁶⁰ gap and the clipped elliptic contact
with displacement length 1/64 and both components negative. The
test JSON adapter checks native scalars and tensor dimensions but
can panic on malformed fixtures. Production replay validates the
relations. Reviewed mixed comparisons, chart reversal, chord support
selection, center projection, guarded arithmetic and retry.
Rechecked the previously recorded inverse and witness paths without
counting them again.

- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/bounds.rs` `fc4c4f664d680d488122f61411f960a372595a9a5b587b9a364ff299e7f33907`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field/definition.rs` `eba2b9504b7e4b0c91b9e53790e688d8c754bfd3d58d5553cfca302a82c01c1d`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_bounds.rs` `d4f01697dc9eb454a8aee267d4931daf71ffaa1244014aeb4b7823c4d20be549`
- Whole-file SHA-256 `crates/hypercurve/src/selected_query_scalar.rs` `97385a8686f481defc3c6851ecd4d86b2bc4325b8c87e40ad1c0faee9ece1a38`
- Whole-file SHA-256 `crates/hypercurve/src/selected_scalar.rs` `2f43e63a443dd7bd0d715ab7bf37eb6c771204db5c62fc47fa54f427fc2d3eb0`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/rational.rs` `a891cd70eb1273fe0054b2befc18b1dae5c09b121c022477b5f1861b37481066`
- Whole-file SHA-256 `crates/hypercurve/src/curve_point/rational/arithmetic.rs` `046432649eae07b845d2dc670bcae709c0181556de283033fc0d85a5276ae453`
- Whole-file SHA-256 `crates/hypercurve/src/curve_scalar_chart.rs` `55170e7b5ffd6405931fa29924a504a5c9cbcdafb64577ec709efee12faeb077`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/cusp_semicircle/centers.rs` `fe5111eefcfe8b5ac3a2a1ca4e31bc3f619e6f5a7227cf8f557e222ba9750247`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_replay.rs` `09fe637970d068b92b73d4ef11610f3aef13d7c96c64bf70ccc932634fd19694`
- Whole-file SHA-256 `crates/hypersolve/tests/support/selected_polynomial_replay.rs` `4ea39bd99b0ba979abb80d129b5a030cd1737ba097acedad50d1cb04d393ba3b`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_binary.rs` `1c129f6f497fecbcd1b51c7470077ae782b3037455d6db5e3412a3d2eef3c76a`

### Checks and limits

Default and all-feature public and private Rustdoc passed with
warnings denied. Checked 6,449 and 7,117 Hypersolve declarations,
12,587 and 13,222 Hypercurve declarations, fields, derived methods,
exports and links. Nightly matched 594 solver and 3,911 curve test
registrations. Removing the rational form tests or any of the three
newly checked module descriptions in memory failed the guards.
Across the repository 103,510 of 105,384 parsed declarations had
literal docs, 1,871 used inner module docs and three included READMEs.
All 1,284 block-local declarations and 115 integration digests matched.

Linux passed 581 default and 605 all-feature Hypersolve integration
tests, 17 default and 105 traced Hypercurve units, 39 solver and 22
curve doctests. Nightly repeated 594 solver and 105 curve tests.
Node WASI preview 1 passed 88 solver and 105 curve tests with its
experimental runtime warning. A separate native parent sent a
148-node graph to a WASI child which verified the 45th power and
selected a further cube root. Release passed 13 analytic region,
34 stationary fillet, 11 circle and 13 parallel SVG replay tests.
Counts overlap. Formatting and all-feature all-target Clippy passed
for both crates. Three patches replayed and nine candidate file
digests matched. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-selected-bounds-20261230` at
`c606dfdd43b903bf5911c35fcc71846cf0a05a92` retains
`docs/evidence/2026-12-30-selected-bounds` (92 files, 499,082 bytes,
digest `d61e0ecd0495e1ea617f0f2e59f164d0235bd3d4b55a5d99b551d31e67d96199`).

## Selected polynomial discovery and replay (30 December 2026)

Hypersolve owns the root selectors and the evidence required by
its fresh-process tests (P1, P4, P6, P8–P10, P30, P35–P37).
At `6e68239ad750ac8642b8f3124835ddd971e18623`, a driver ran
one real child per request and checked its libtest success before
altering stdout. Ten parents accepted duplicate evidence. The vertical
component suite also accepted a negated confirmation. Six program
suites rejected the single-threaded harness prefix. The coordinate
test and three Taylor tests accepted matching bare markers with no
graph, model or work data.

Use the same case for the exact filter and optional libtest prefix.
Require one matching record and a successful exit. Compare fixed
confirmations in full. For the four comparisons above, reconstruct
the expected record locally and require both children to match it.
A common test covers missing data, changed work and a different model.
Another rejects negated and extended confirmations. These records
check replay within a run. Debug formatting has no interchange
contract and deterministic agreement alone cannot prove a model.

Reviewed 20 current files (9,886 lines), carrying forward unchanged
lines in five previously matched files after checking their diffs.
The selected fixtures distinguish repeated factors from distinct
roots, closed discovery bounds from open selection, and approximate
policy from an approximate answer. They check a gap of 2⁻¹⁶⁰, the
degree-51 and degree-63 consequences of dependent extensions, opposite
roots, joins, denominators, enclosure retry and exact elliptic contact.
Shared integer lifts and strict selection retain both original power
schedules. Three fixtures now call the complete Sturm helper directly.

Vertical tests check content times residual, boundary ownership,
multiplicity and left and right incidence at nodes, cusps and isolated
points. Program fixtures check binding order, singular operands,
Jacobian columns, inverse evidence and graph cutoffs. The affine case
distinguishes duplicate residuals from reflected reciprocals differing
by 8/15 at 1/4. Polynomial and composition tests retain discarded
squares, cross terms, source domains and the distinction between an
empty box and the zero-dimensional unit.

- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_root_discovery.rs` `3f9b069d9a0a53f6cf0754679d42580d37ea354d5a2fd64109a69fd05d4ff426`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_replay.rs` `ae8640632003ffe9085533f3d81a93f50a292a358d8101967da215458d1b3553`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_vertical_components.rs` `cd245221f25837c36145d1b89d76f7d92ba0ed2349cd32bebcaf1524f094a6ab`
- Whole-file SHA-256 `crates/hypersolve/tests/program_composition.rs` `3f84bf930948e4c6a70c3fcea3352b1677e5855f5ebda473f92300f74f48a1a2`
- Whole-file SHA-256 `crates/hypersolve/tests/program_coordinates.rs` `9e03f24613d4d8b8276ed1b6c2f97a942d877626475f375ab2836db121b3cfe2`
- Whole-file SHA-256 `crates/hypersolve/tests/program_jacobian.rs` `47f27d1815e16c84c19cf0a47151ed4d97375631bff49df740709104f2f6c606`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_affine.rs` `58e068aa25c0e0a3640e3d0b7a1c4db38c852eb094c1cbad65c9118597724071`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_composition.rs` `0ab29649dd9697d10ba797d0f17aa5d7cd197d05e61d7a99a82a817289b2449b`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_model.rs` `9a8f55ac461e5ac51d78bbd925b587bee6c779441fb97f41744e09ef6445e0c3`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_polynomial.rs` `dd692542abe92a88f2a7a8ba187cc837007cdaef62574b21634b9d368d95111e`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_record.rs` `de4277e295925a0c22a12eb253f2a50a96500e4b9447046cdf9a14c412b3d5ff`
- Whole-file SHA-256 `crates/hypersolve/tests/support/recursive_quadratic.rs` `30bb8870da1048cdb86c861fefc2474d06ef55ea0d0fa0c8bac9501d7787ff81`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_normalization.rs` `fb75d59cb2f38d1f6e0560840c6e500fe6cfc00259bc5dace36dc7c297ed0338`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_fields.rs` `fb9d27459b7620076751437e0dd6305127dc8a7f3527b1e4d5e3ef4f21d948d8`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_joins.rs` `bb29e01fa260100ce3008689ac56a04eaef94392ef9a72a0f9a88204b33c1350`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_bounds.rs` `0bda088398c9748f9c10823fe9ebf89040e080a6b8a2446b89d99322ee0bc4a4`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_chamfer_enclosure.rs` `a2adf10aeaa150f4bb4288d61e1d4f620381effa308faa51291070582aa5c5f1`
- Whole-file SHA-256 `crates/hypersolve/tests/expression_program.rs` `84e84945fe400946dc22f95f4faf979f9b780e11922c9f324a901d0bf52d9635`
- Whole-file SHA-256 `crates/hypersolve/tests/support/bivariate_vertical_components.rs` `fe9cfdee35a9c69e985298abddfcecc942a8c443b48ffcceb98b445d0764c5ca`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_comparison.rs` `8807a7cf233a65f519ef122d943773c0aaadc12945234c091cf568767fc685d2`

### Checks and limits

The ten parents accepted 20 valid runs and rejected all 15 malformed
cases after the fix. Eleven native parents checked 23 WASI children
under Node preview 1, plus 13 direct guest tests. Nine isolated
selected-polynomial fixtures had byte-identical dispatch snapshots.
The 16 affected development test binaries totalled 157,580,752 bytes
before and 157,658,144 after, with 141 and 146 passing registrations.
No shipped code changed. No performance claim.

Linux passed 1,375 default and 1,496 all-feature checks across the
library, 28 integration targets and doctests. Nightly matched and ran
717 documented integration registrations. Two temporary documentation
deletions failed at the expected locations. Counts overlap. Formatting,
Hypersolve all-target all-feature Clippy and both feature sets of
public and private Rustdoc passed with warnings denied. Checked 6,449
and 7,117 library declarations, derived methods, fields and links.
Of 105,405 parsed repository declarations, 103,517 had literal docs,
1,885 used inner module docs and three included READMEs. All 1,298
block-local declarations and 115 integration digests matched after
updating the Taylor model review. The patch replayed and all 20
candidate digests matched. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-root-discovery-20261230` at
`0cf198a915984ee2dfb9a3834b2f3ca91c4a8b4a` retains
`docs/evidence/2026-12-30-root-discovery` (72 files, 300,809 bytes,
digest `76113528d5cbb3dfe466837375bc8901997a665d843b2882c0f7902b73969b97`).

## Ordered-field work denials (30 December 2026)

Hypersolve owns the direct polynomial queries and isolation reports
(P4–P6, P8–P10, P20, P35–P37). At
`282c25c72d77505815034358339c1fa8ea308f29` the outer work
scope rejected cancellation, but eight direct calls within the scope
returned ordinary answers or declines. A last sign callback could
cancel and still return a positive sign or a count of zero. Empty
polynomial evaluation skipped both production adapters entirely.

Require `OrderedFieldPolynomialContext::work_error` in all 22 contexts.
A direct query polls at entry and before returning an answer or
decline. Polls consume no units. Callback errors pass through unchanged.
The enclosing scope keeps the original denial. A fresh zero-unit scope
can still prove the sign of an empty row. Isolation retains its report
and subdivision count. Check the work state after degree determination
before preparing a Sturm chain or building a Bernstein tableau. A stop
yields no partial intervals. These checks do not bound latency within
a callback or long reduction.

Reviewed 11 current files (8,525 lines), carrying forward unchanged
lines in eight matched versions after checking their diffs. Other
changed adapters received method and caller review only. Root counts
require nonroot endpoints. Selected-root signs rely on the caller's
certified singleton. Vanishing can decide a zero predicate or constant
gcd without validating endpoints. Reviewed positive normalization,
repeated factors, variation counts, dyadic and Newton filters, tuple
substitution, chain ownership and retry. Tests include opposite
conjugates, a foreign root in a wider bracket, a narrow nested radical
and a signed residual scaled by 2⁻⁴⁰⁹⁶.

- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_roots.rs` `426ae9170c2a98def0b7d5688ee8ba13be49a3a90e0e990a24919c9eab691d2f`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_roots/complete.rs` `bc44c9c2fd654664def654466b5cacf5e4d98a818d49445ac4fb4c9a72154a08`
- Whole-file SHA-256 `crates/hypersolve/src/root_sign.rs` `0f1e4fb64cd2a8e86fa865b725773ff018628ce146d06140a32afc49ab8e96aa`
- Whole-file SHA-256 `crates/hypersolve/src/root_sign/endpoints.rs` `b026a6c75f4314ff38d6e4ea464a78bf5369ad8545a3633b02ba74d3b1690630`
- Whole-file SHA-256 `crates/hypersolve/tests/ordered_field_sturm_reuse.rs` `39fd8ae4e1615013e9120aa39f9ef178d119f2c25fe62a7022cc031e8e6b3c18`
- Whole-file SHA-256 `crates/hypersolve/src/selected_polynomial_field.rs` `b917e239b9de168697773f687131ea449340bdc68666120a87db2ae50eb297b6`
- Whole-file SHA-256 `crates/hypercurve/src/polynomial_curve_mapped_chord.rs` `26610be1f3eaee8d2d6d6e31faeeadd3f4396cb1c17172348b0baf9e78cc5d5f`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant/bounded.rs` `dff61996ce35ee722779e16642b09d339dd0d467cdcdfa6e2e1414d4c75bc954`
- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant/pencil.rs` `0924f871cea9a5f0f5d2434fe200e19dfa05daabc23f3320c99e4f6df70995ad`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/resultants.rs` `e146b8a99db0d81eb94550ef3975cd095a2047102ca3e6cdcb724000688535c0`
- Whole-file SHA-256 `crates/hypersolve/tests/selected_polynomial_root_discovery.rs` `05a42a9cb14ebe91fc2b0a4a2963aa53e39f5883c01ab253b336f0893eb6c7c5`

### Checks and limits

Five regression tests failed on the parent and passed after the
change. A stopped batch avoided 21 copies and one chain preparation.
Stopping on the first sign of x²−2 on [1,2] avoided 20 copies and
one preparation. Uninterrupted results, counts and recorded dispatch
matched. The [tradeoff entry](feature-tradeoffs.md#ordered-field-work-denials-30-december-2026)
records test executable sizes and measurement limits.

Linux passed 1,496 default and 1,532 all-feature Hypersolve tests
across the library, 23 integration targets and doctests. Hypercurve
passed 156 focused and documentation tests across both configurations.
Node ran 73 WASI Preview 1 tests. Counts overlap. Formatting and
all-target all-feature Clippy passed for the affected code. Both
crates passed default and all-feature public and private Rustdoc
with warnings denied, link, field and derived method checks. All
eight query links and both public adapters exposed the work error.
Expanded test sources documented all 23 method declarations, 740
and 3,911 library registrations and 382 tests in five integrations.
Deleting each new regression's documentation separately triggered
three expected failures.

Of 105,442 parsed repository declarations, 103,554 had literal docs,
1,885 used inner module docs and three included READMEs. All 1,304
block-local declarations and 115 integration digests matched after
reviewing the migration and tradeoff entries. Patch replay matched
19 candidate files. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-sturm-reuse-20261230` at
`212f2424b6184023738a870d1a67672da8816105` retains
`docs/evidence/2026-12-30-sturm-reuse` (78 files, 328,113 bytes,
digest `413a2cd948ff60570148a5d2e04ac0f73ade52db32a9856fecb9ddd199f2cf00`).

## Ordered-field resultant cancellation (30 December 2026)

Hypersolve owns field callback ordering, exact coefficient scales
and shared work receipts (P4–P6, P8–P10, P20, P35–P37). At
`eda6b49af19ce07fd6469b04b3f85a8f48282309`, a field that
cancelled on its fourth call while eliminating y against zero could
still be asked for a fifth operation. Its refusal then masked the
cancellation inside the scope. Poll after padding, after degree
scans, before adding a product to an existing coefficient and before
embedding a zero after final trimming. An error from the cancelling
call itself still propagates unchanged. The outer receipt remains
a separate observation.

The direct regression tries every charged call on both axes of
four small grid pairs and retries with the same field. A separate
sweep includes storage copies, two additional grid pairs, bounded
elimination and formal perturbation. Of 18,367 cancellation positions,
440 entered a later callback on the parent and none did after the
change. All 440 were in direct calls, including 417 on one Sylvester
case. The [tradeoff entry](feature-tradeoffs.md#ordered-field-resultant-cancellation-30-december-2026)
records matching completed results, counts and dispatch on 24 cases
and the development binary sizes. No bound on a single callback or
elapsed-time improvement follows.

Reviewed 11 files (5,559 lines), including a fresh read of the
previously recorded direct engine. Checked scale, operand order,
repeated factors, ragged grids, perturbation order, tensor norm
composition and the distinction between an empty determinant and
a common-factor proof. In the bounded fixture t⁵+t−1 selects the
real root of t³+t²−1. The degree-five extension in the other suite
uses t⁵+5t+5. Reversing its two dependent square-root isolators
passed the old test. Now the selected generator must also be positive.

Reviewed packed coefficient denials, parent ownership, restoration,
cross-thread cancellation, retained arithmetic and the consumer
tests. A cancellation request must fit a native word. Both coefficient
counts retain the full 64-bit range. Hypercurve checks the three
cubic contacts against the half parameter and two roots of 7t²−7t+1,
including path ownership. Five disjoint sign changes exhaust the
quintic degree. Hyperbrep's deliberate unwind aborted the WASI process.
Retain the original test with unwinding and check the same charged
parent, child and retry behavior after a domain error on both targets.

- Whole-file SHA-256 `crates/hypersolve/src/ordered_field_resultant.rs` `c5941a41179030c7e41a167a4ba9501408450ac86c027fe62d660e541b75c234`
- Whole-file SHA-256 `crates/hypersolve/tests/ordered_field_resultant.rs` `28d4cd9e5ad587a1dee4df983b7e9cda03bbe5f27541d7ae1f5ebe89111b1eb5`
- Whole-file SHA-256 `crates/hypersolve/tests/ordered_field_resultants.rs` `080bd03357d9d88b266f5daf4345c6e3f251c7a2463c41aac0b09ef077892469`
- Whole-file SHA-256 `crates/hypersolve/src/work_budget.rs` `774bb60de6f52d312aa930194e7d1e8a2d6c012abfbc19d786ce00418f2c27ac`
- Whole-file SHA-256 `crates/hypersolve/src/work_budget/tests.rs` `50bc365ba0878639d5019bcf0f1fe0ba0535ae8b39808ccd0e5b082f14ea0bc6`
- Whole-file SHA-256 `crates/hypersolve/tests/resultant_zero_pair.rs` `1c129d570058e31d131882daac9bee080be20dac630b7f74fe0dac71e4ed794d`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_resultant_contract.rs` `fb1207eb136875ccbb6cef538365131b5e9ccbed72e93e80726b708e617d5233`
- Whole-file SHA-256 `crates/hypersolve/tests/cancellation_retention.rs` `5548f0abd51954c249584171457cbdfd6e7c6ebf2b727449bc39d008b59b8026`
- Whole-file SHA-256 `crates/hypersolve/tests/coefficient_bit_budget.rs` `7fbf0372033e6f0fa9ec1c69459d67ae4022d7ed58a63480f70c98874190617d`
- Whole-file SHA-256 `crates/hypercurve/tests/work_budget.rs` `62cd4db10d5977de3b6265fd4f463e2982171a51af600b93b3e9a28ca470c0ba`
- Whole-file SHA-256 `crates/hyperbrep/tests/work_budget.rs` `85988e7ad78cb5688d23119e28534ff2248783379e09e90202e272c28c828b42`

### Checks and limits

On Linux the default and all-feature solver suites passed 1,155
and 1,187 tests across the library, seven integrations and doctests.
After the receipt documentation and fixture edits, 174 focused
and documentation tests passed across both configurations, including
four further integration suites. Hypercurve passed 156 downstream
checks. Stable work-budget suites passed 12 Hypercurve and 10
Hyperbrep tests. WASI Preview 1 passed 91 checks including the two
consumer suites with 11 and nine tests. Counts overlap. Formatting,
all-feature all-target Clippy for Hypersolve and Hypercurve and
targeted Clippy for both consumer tests passed.

Default and all-feature solver public and private Rustdoc passed
with warnings denied, including field, derived method, link and
rendered receipt checks. Nightly documented 740 solver library tests,
377 in seven integration targets and 22 in the two consumer targets.
The first parallel inventory attempt shared a temporary JSON list.
The combined run used one list at a time and separate consumer
directories. Six temporary documentation deletions were detected.

Of 105,447 parsed declarations, 103,559 had literal docs, 1,885 used
inner module docs and three included READMEs. All 1,304 block-local
declarations and 115 integration digests matched. The staged patch
replayed against ten candidate files. Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-elimination-20261230` at
`c679ae8db7bcac45f69953a8c85aa8f99cf468e0` retains
`docs/evidence/2026-12-30-elimination` (98 files, 462,868 bytes,
digest `841a5f22189298ed1ff2536edad833a7002667f05f9335c9278501db5650f298`).

## Native univariate elimination (30 December 2026)

Hypersolve owns the signed determinant, pseudo-remainder chain
and integer multiplication columns. Hypercurve owns the decision
to try component extraction. The affected properties are P4–P6,
P8–P10, P20 and P35–P37. At
`6254b65d5c78ad16daf149947c03ad15850c3a67`, five of six
cancelled direct calls returned values inside the scope. Only
the matrix resultant rejected the request, with a nested
determinant error. A wrapper discarding those values at scope
exit could hide this behavior.

Direct callers now receive the first work denial for scalar,
power, matrix and signed remainder paths. The checks charge no
units. The [migration](../MIGRATIONS.md#propagate-univariate-elimination-stops-2026-12-30)
covers both enums. The rational sample checks the scope before
switching from integer to scalar elimination. Curve grids report
budget exhaustion and keep the sampled error. Tensor elimination
uses its existing budget report. Image proofs still consult the
enclosing receipt. A poll cannot interrupt one scalar operation.

For the source 2x²−1 and relation 8 padded to degree one, both
diagonal entries are 16. At four bits the parent accepted the
compact relation and rejected the explicitly padded row. Both now
request five bits, stop without a matrix and succeed at five.
Only instrumented integer columns carry this check.

The pair u+√2 and u+1 forces an exact chain after modular
filtering. The parent returned a definite negative when the
step list was refused and when work was cancelled. The probe
now distinguishes storage and budget failures. A fresh retry
still proves the sample coprime. Two zero fibers can still
defer the decision to another sample. A negative sample alone
does not exclude a component.

### Review boundary

Read 4,278 lines across seven files, including a refreshed zero-pair
suite. Checked the signed scale of scalar and quotient-ring samples,
degree trimming, unresolved powers, schedule summaries, dense and
sparse pivot evidence, residual certainty, and retained equations
with repeated poles. The fixtures hide a positive power of two
with a trigonometric identity and check endpoint ownership with
rational Sturm counts or quadratic root sums. Where the fixture
supplies a minimal polynomial, its derivation remains an assumption.
The additional tests and caller edits in larger files received
focused review only.

- Whole-file SHA-256 `crates/hypersolve/src/resultant.rs` `5d993ff9e869bd4800c31031ecf4fd99e3d40357e4f524710281f3b184bd4297`
- Whole-file SHA-256 `crates/hypersolve/tests/resultant_zero_pair.rs` `c9cc5eddf130b93f218784df80b2d0a084eab12da9835a59ab1cee4cf4fb6899`
- Whole-file SHA-256 `crates/hypersolve/tests/bareiss_singularity.rs` `9258820e065bb3ca11de092ae5f00183199119e6e41aa62e746b6b8b821325e2`
- Whole-file SHA-256 `crates/hypersolve/tests/sparse_bareiss_evidence.rs` `3e189789c76945e1bf4788a86fde8440b038c98532c4c0ad0b8b1248dc268c9b`
- Whole-file SHA-256 `crates/hypersolve/tests/retained_rational_images.rs` `83991733cc7842fdb0763183a8acff66af2fc3a05ac9ef7ba7993be41cf0a294`
- Whole-file SHA-256 `crates/hypersolve/tests/support/represented_roots.rs` `6c0d415756a0d8746781f8d5f7c5237b1fdf1f6c02b65788bbeaee98fc1435d2`
- Whole-file SHA-256 `crates/hypersolve/tests/support/hidden_positive.rs` `beb7606182c150840ea7f202577df55d974388b490d42cdbc40ecff69873d403`

### Checks and limits

The default and all-feature solver suites passed 1,149 and 1,181
tests across the library, ten integrations and doctests. Separate
represented-root runs passed 83 and 84. Hypercurve passed 152
downstream checks. WASI Preview 1 passed 177 checks including
cancellation during reservation. Counts overlap. Formatting and
all-target all-feature Clippy passed for the affected crates.
Eight pairs retained identical reports, work usage and arithmetic
dispatch counts with a common probe. Its development executable
grew by 7,872 bytes. Shipped size and runtime were unmeasured.

Default and all-feature public and private Rustdoc passed with
warnings denied for both crates. Checked derived methods, fields,
links, both rendered error variants and the private diagonal and
component pages. Nightly expansion matched documentation to all
742 solver and 3,912 curve library tests and 438 registrations
across six integration targets. Only 49 filtered curve library
tests ran on nightly.

Of 105,459 parsed declarations, 103,571 had literal docs, 1,885
used inner module docs and three included READMEs. All 1,304
block-local declarations and 115 integration digests matched.
The staged patch replayed against all ten candidate files.
Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-native-resultants-20261230` at
`119413641834f8a4c4ca066f5c56f621903358a4` retains
`docs/evidence/2026-12-30-native-resultants` (82 files, 444,344 bytes,
digest `c5dd90544b95c6ab6e257e8accc830ab1e5ab99fed3f49e5310a383d5bfb968d`).

## Fixed-rank elimination grids (30 December 2026)

Hypersolve owns the coefficient grids for trivariate and
quadrivariate constraint resultants, their signed minors and the
two-polynomial trivariate minors. The affected properties are
P4–P6, P8–P10, P20 and P35–P37. On
`8d71487a3e91bc487d68c3ab01b43b2a9d74850a` five isolated
allocation refusals aborted their processes. Of eleven calls
cancelled during allocation, eight published results and three
reported determinant errors inside the work scope.

Constraint copies, terminal rows, canonical zero, sample grids,
fiber and power rows now use fallible reservations. Normalize the
constraint in its checked copy. Poll between samples and Newton
orders, after fiber work and before publication. A stopped grid
reports `BudgetExhausted` without a polynomial or coefficient
prefix. Refused storage reports `StorageUnavailable`. Keep nested
determinant details where available. The shared interpolation
failure propagates to bivariate, lift and component callers and
integer-node interpolation. These checks cannot interrupt one
scalar operation or guarantee fallible allocation inside it.

For z²+tz+1+δt, z² and tz witness both input degrees. With δ a
strictly undecided zero, the norm modulo z and the constant
coefficient of the first minor against z² have undecided t degree.
Four paths misreported division failure after interpolation. All
five now return `UndecidedCoefficient` and no output.

### Review boundary

Read 3,342 lines across ten files. Checked interpolation, fixed
budgets, component and lift failures, Hypercurve offset budget
tests and selected algebraic fibers. Reviewed only the affected
paths in the larger resultant and storage harness files. For
(v−t)² against v²−2, retries check (t²−2)² and 2tv−t²−2,
including missing powers and retained axis order. The tests also
cover degree padding, terminal ties and zero inputs.

For z−u³ on the two sheets of αu²=1, replacing both output
coefficients with zero passed the previous root replay. Require
exactly two coefficients and an equal nonzero leading coefficient
on both sheets alongside the original substitution checks.
The zero mutation now fails.

- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/interpolation.rs` `c2f78383a602ecdded46fff25c79f6c1493e26ee5e8203c7dfb2c31442cba544`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/tests/fixed_budget.rs` `9873bcc680c6a23b1f4274d802f43eef7fdd16aefbf1e31e1165302608902d65`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/tests/coefficient_evidence.rs` `6f4ea81ce09a3e9d30ec93e41c4435927f23a64d3228aab560f2ec2e81783883`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/components.rs` `c7bcb8e730d8d23e4f9df141470b4530fa210d7fab442770eed5b1a7a11db303`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/elimination_grids.rs` `22c2bf8fb965ff10a98ad6f5fb1ecf0a77ee8f8392fa41fc9263822ce2769f14`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/tests/budget.rs` `a1b364f6d4e692db82097b8c718d7017fd4f106117454a56878cbaadf79598e3`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/tests/lift_budget.rs` `40ceab482bfe432629a87a696e456b7cb04ebc9325fa4ab6e2f51ab4475c5e60`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/tests/component_budget.rs` `381447af116ab137e64e1751cc732db8719be5b8ad25842ea9911d67b80b1eaa`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/budget_tests.rs` `c19ea9c6a3cad3a5d80b85a145b1f889c593489b660f4911d47c9d70ad29a9e3`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_fiber/subresultant.rs` `e0c1eb9c11732a9e4c5620c1ce8f34edf307ae2ccd97125b29f22f51a8b6755c`

### Checks and limits

The five isolated refusals now return storage errors. All eleven
direct stops returned budget exhaustion. A separate sweep cancelled
at each observed ordinary allocation in eleven warm calls. On the
parent, 524 of 1,211 stops published results and 387 returned other
errors. All 1,204 stops on the candidate reported exhaustion with
empty output. Each case recovered its original report after the
sweep. This counts allocation calls in these runs, excluding
reallocations. All 22 uninterrupted reports and dispatch traces
matched. One immediate norm retry after cancellation recorded 14
first observations instead of 13 with the same exact result.
See the [measurement limits](feature-tradeoffs.md#fixed-rank-elimination-grids-30-december-2026).

Default and all-feature solver runs passed 1,126 and 1,158 tests
across the library, eight integrations and doctests. After the
scale assertion changed, 97 focused tests passed again in each
configuration. Hypercurve passed 106 downstream checks and seven
budget tests in each configuration. WASI Preview 1 passed 109.
Counts overlap. Formatting and all-target all-feature Clippy passed
for the affected crates.

Default and all-feature public and private Rustdoc passed with
warnings denied for both crates. Checked links, fields, derived
methods and rendered contracts for all five operations, integer
nodes and zero status. Nightly expansion matched documentation to
743 solver and 3,912 curve library tests and 333 storage integration
tests. Ran the storage suite, focused solver tests and seven curve
budget tests on nightly.

Of 105,474 parsed declarations, 103,586 had literal docs, 1,885
used inner module docs and three included READMEs. All 1,304
block-local declarations and 115 integration digests matched.
The staged patch replayed against all nine candidate files.
Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-elimination-grids-20261230` at
`5e4c6f40e0a6040ab825bbb9e179b3c5625182e8` retains
`docs/evidence/2026-12-30-elimination-grids` (106 files, 397,113 bytes,
digest `4026a0ef489c127822701638212dbd26fb9a92e2e4e44414f66f9eaa3f0974e9`).

## Bivariate projection and parameter recovery (30 December 2026)

Hypersolve owns the power rows, degree witnesses and Sylvester
minors. Hypercurve retains completed lift reports for subsequent
pair checks. The affected properties are P4–P6, P8–P10, P20 and
P35–P37. On `c093362b06ef4dbca3b0caf81b42ce84d6aa7204`,
padding u−t and u−1 with zero quadratic terms returned success
without either map. Padding just one equation lost one map and
changed the signed cofactors of the other. For u²−t and u²−1,
zero cubic terms changed the first minor from t−1 to zero.

The matrix builders infer degrees from slice lengths. Restrict
both specialized rows to the certified degrees after rejecting
degree drops. The two columns now recover (−1,−1) and (t,1)
under every padding combination on either axis. The regression
for tu−1 and tu−2 shows why nullity one needs a finite common
root. At t=0 the resultant −t vanishes and both denominators
vanish. The projection alone cannot establish an affine pair.

The parent also reported interpolation failure when a leading
cofactor or minor coefficient remained undecided after successful
arithmetic. Both paths now report `UndecidedCoefficient` without
maps, factors or residuals. Work stops, including nested cofactor
denials, now report `BudgetExhausted`. Preserve the inner error
when available so a determinant failure stays distinguishable.
Hypercurve excludes both budget and storage refusals from its
lift cache. Poll at sample boundaries and before publication.
A poll cannot interrupt a scalar operation or guarantee immediate
cancellation inside a grid allocation or long division.

The two coordinate differences and the homogeneous cross products
use checked grids before degree admission. Each homogeneous
equation accumulates both products directly in one grid. Check
the canonical zero row and the copy of an authored zero residual
as well. All six separate probes that aborted the parent now
return `StorageUnavailable`. Scalar payloads allocate separately.

### Review boundary

Read 3,453 lines in eleven files, including two refreshed suites.
Checked rational and implicit factor recovery, content removal,
cofactor signs, residual division, domain guards, expression
bindings, quotient derivatives and budget retry. The topology
fixtures check clipped strips, algebraic events, empty fibers,
singular and repeated supports, closed boundary contacts and
incidence. Their diagnostic JSON omits configuration, vertical
components and multiplicity records. The larger resultant,
unit test and allocator files and the Hypercurve caller received
focused review only.

- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/projection.rs` `eac4eeab82d3342c6af41f73bc08e73294819e094464a9cfb99406114d34f73a`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/elimination_grids.rs` `2d2aaf747f863dc5c8d883ad8b784a8fb450fa4ad83742091ba7bdba0caf2ad1`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/tests/coefficient_evidence.rs` `65c41cc83b7c8aff96e5b8310f099a04dd9144c10de96245e329fc711c3e9beb`
- Whole-file SHA-256 `crates/hypersolve/src/curve_resultant/component.rs` `99e2f430490e60a75fc6bc0418af670ec08c5acf8b4902842248077b5a3228c9`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_empty_axis.rs` `24a892a41f34ddbd0ce70adeef1a151d8ed1021b89645f479eaa09d61134992d`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_gcd.rs` `952894e8340742530fc5bd47c376c87d8c0e2e13174aaf9771c8649cb3885bdd`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_topology.rs` `48bfff0835d4ac26b453eb416a957ce0576a61925ea428d88c921d6c99eb563f`
- Whole-file SHA-256 `crates/hypersolve/tests/support/bivariate_topology.rs` `5a979abb35e43119396860e88a219114e724d816a0a8e4ede74df91b77b26eb5`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_expression.rs` `58075d6c23be6407ba5819070b20833fe54659cc2cffeb5d633418bc67ef1293`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_boundary_components.rs` `776ccd1b67dab91db4e3eb5bb54f44ef2829f26f6ad2c6195fa54c422039450a`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_multiplicities.rs` `46563d46a1d06ffe0fe643ad76f4453f04462eee6c150ce7fb6e78c59e752f41`

### Checks and limits

Injecting cancellation at each ordinary allocation in twelve
warm calls found 110 published results and 276 other errors in
755 stops on the parent. All 627 injections on the candidate
reported budget exhaustion. Every case recovered its original
report on retry. The sweep excludes reallocations. Eighteen
unaffected cold and warm reports and dispatch traces matched.
The six affected lift reports matched the unpadded result.
See the [cost record](feature-tradeoffs.md#bivariate-projection-and-parameter-recovery-30-december-2026).

Default and all-feature solver runs passed 1,157 and 1,194
tests across the library, eleven integration targets and doctests.
Hypercurve passed 418 downstream tests. WASI Preview 1 passed
113. Counts overlap. The first zero-residual test expected [1]
for the denominator. The parent and the transposition rule both
give [1,0]. The corrected fixture checks that full row.
Formatting and all-target all-feature Clippy passed for both crates.

Default and all-feature public and private Rustdoc passed with
warnings denied for both crates. Checked fields, derived methods,
links and rendered projection contracts. Nightly expansion matched
documentation to 747 solver and 3,912 curve library tests and 384
registrations across seven solver integrations. Ran the seven
integrations, 95 focused solver tests and 182 curve tests on nightly.

Of 105,487 parsed declarations, 103,599 had literal docs, 1,885
used inner module docs and three included READMEs. All 1,304
block-local declarations and 115 integration digests matched.
The staged patch replayed against all nine candidate files.
Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-projection-equations-20261230` at
`8ade33bfa803506c0aabfe0098ec143056a6f48b` retains
`docs/evidence/2026-12-30-projection-equations` (116 files, 453,861 bytes,
digest `d0caa916072bb56cf1e5994dddf71e8e332f5e60dccb8dc5b104ffc64006ee76`).

## Axis factors and root exclusion (30 December 2026)

Hypersolve owns common polynomial content, exact division and
closed-interval root exclusion. Hypercurve checks selected
parameter pairs. The affected properties are P4–P6, P8–P10,
P20 and P35–P37. On `234d90d0f6b59b9345035139a21987d98835ffaa`
the outer scope could report cancellation while the direct
operation inside that scope published a primitive or reduced
pair, a decision to keep both equations, or a monic divisor.
All three new cancellation tests failed on that revision.

Check the work receipt when consuming a polynomial row and
before publishing either axis. Discard the factors and both
quotients on exhaustion. Ordinary arithmetic declines can still
lead to a projective retry, which must restore both original
scales. Refused storage remains distinct. Check every GCD exit,
including zero operands, constant results, trial division and
normalization. Polling leaves individual arithmetic operations
and polynomial divisions uninterrupted.

For p = (t−2)(u+3) the system p, 2p reduces to 1, 2 on the unit
square. A closed box meeting t=2 or u=−3 must retain the original
system. Ordered singleton intervals are valid. Reversing either
interval prevents removal. Equal strict Sturm variations suffice
only at two nonroot endpoints. The double interior root of
(2t−1)² blocks removal despite equal endpoint signs. The tests
also check t¹⁰+√2, both independent supports and the residuals
after exact division.

A separate regression distinguishes the original equation x²y,
the geometric support xy and the nonvertical graph y. The
previous accessor description overlooked vertical reduction
when the residual graph has no repeated factor. The new test
checks both incident half-branches and the retained exponent.

Hypercurve accepts the padded cubic fixture at x³=y=1/2 and
rejects y=0. For xy=1 and xy=2 the two maps have poles at
x=0. Direct map matching returns boundary uncertainty and
replaying both original equations rejects (0,0). Both policies
passed without changing the adapter.

### Review boundary

Read 3,595 lines across nine files, including the two previously
recorded vertical test files. Reviewed rational and implicit
component recovery, monic GCDs, repeated powers, vertical
content, event isolation, ordered slabs, separator counts,
root memberships, fresh-process reconstruction and restriction.
Checked the two-axis benchmark setup, cached lifts, sign replay,
allocation injection and retry. The larger resultant, allocator,
Hypercurve replay and Hyperbrep tensor files received focused
review only.

- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/axis_factors.rs` `f6752662cea50f7855a211d63f8ce9fac54717ad3e0e5958e8a74518cdadfea2`
- Whole-file SHA-256 `crates/hypersolve/src/bivariate_components.rs` `db7f21c6c737ddc04795da05b1cfa89d5d7014b94915afc2b242b22653560317`
- Whole-file SHA-256 `crates/hypersolve/src/bivariate_topology/multiplicity.rs` `63265bb4e75e673ed137a1744d2adae31dbf024f6bdb405920a9edff3460fe78`
- Whole-file SHA-256 `crates/hypersolve/src/bivariate_topology/vertical.rs` `a5a8d14c1db8eb09d9746448c4ba9fb05651737322e11271885ecd01fe63338c`
- Whole-file SHA-256 `crates/hypersolve/src/bivariate_topology.rs` `09c93dba97fecf17129d5f15d4b8e5118be5c324a9895642d2f6f7ce6690d331`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_offset/bivariate_replay/budget_tests.rs` `90e773f72f768f0de7a8fbc3ba8bfe9517b559568a2a10bcdd767d9569eeedd3`
- Whole-file SHA-256 `crates/hypersolve/benches/support/components.rs` `494f08d5c0a79fbe0a6b275f53fab2dacbc68e9461a3da1187f077d9449ca2e9`
- Whole-file SHA-256 `crates/hypersolve/tests/support/bivariate_vertical_components.rs` `9eb6a8ddc7e5581e4cadabb0118fe738116c9252738a661216419544ed1ae289`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_vertical_components.rs` `cd245221f25837c36145d1b89d76f7d92ba0ed2349cd32bebcaf1524f094a6ab`

### Checks and limits

The sweep injected cancellation at each ordinary allocation
in thirteen warm calls. Of 1,318 delivered stops the parent
published 1,020 answers. All 276 stops in the higher-level
component control and 22 in the coprime GCD already returned
budget exhaustion. Every candidate stop returned budget
exhaustion. All retries and the 26 uninterrupted cold and warm
reports and arithmetic traces matched. The sweep excludes
reallocations. See the [cost record](feature-tradeoffs.md#axis-factors-and-root-exclusion-30-december-2026).

Default and all-feature Hypersolve runs passed 1,160 and 1,197
tests across the library, eleven integrations and doctests.
Reran both affected targets after adding the vertical and
interval assertions. WASI Preview 1 passed 102 tests. Hypercurve
passed 482 downstream tests and Hyperbrep passed nine tensor
tests. All six Criterion cases passed in test mode on stable
and nightly. Counts overlap. Formatting and all-target
all-feature Clippy passed for Hypersolve and Hypercurve.

Default and all-feature public and private Rustdoc passed with
warnings denied for both crates. Checked rendered contracts,
fields, derived methods and links. Nightly expansion matched
747 solver and 3,913 curve library registrations and 349 across
two solver integrations. Ran those integrations, 97 solver and
214 curve tests on nightly. The certification benchmark inventory
covered 128 declarations and one named re-export.

Of 105,499 parsed declarations, 103,611 had literal docs, 1,885
used inner module docs and three included READMEs. All 1,304
block-local declarations and 115 integration digests matched.
The staged patch replayed against all nine candidate files.
Full workflows were waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-axis-factors-20261230` at
`c9664d30e7c99b8f857b97d2d62421eeda5a2c52` retains
`docs/evidence/2026-12-30-axis-factors` (112 files, 381,844 bytes,
digest `950faf4fa7c71473d164b48e9256fa5daf48f220dc2a0f0218332490d92178ea`).

## Single-span NURBS plane sections (30 December 2026)

Hyperbrep owns plane dispatch, native knot coordinates, spatial
images, pcurves and publication. Hypersolve decomposes the plane
pullback. Hypercurve retains selected branches, including exchanged
vertical charts. The affected properties are P4–P6, P8–P10, P20,
P24, P26, P30 and P35–P37.

On `36a2342fd67fe3c52cb58063a5301353d64dbbbb`, native
`UnsupportedIntersection` prevented a single clamped span from
reaching its polynomial solver. All three public regressions
failed. Direct decomposition of an identically zero residual
returned `ZeroPolynomial`. Refusing the 5,760-byte allocation for
four branches aborted the child with status 134.

Translated and bilinear paths still run first. On a capability
decline for a single span, strict one-sided homogeneous heights
exclude the plane. All-zero heights prove containment. Otherwise
the existing solver requires an injective plane projection on
the entire knot rectangle and complete decomposition under its
default limits. A zero polynomial there covers the bounded patch.
An unavailable projection retains the original diagnosis. The
fallback checks the active solver stop before and after the
attempt and reserves the branch table before publishing. The
refused table now returns numeric exhaustion. Retry recovers
all four branches. This adds no general multi-span solver or
completion guarantee for folded projections.

### Acceptance witnesses

The public tests use `s=(u−2)/2` and `t=(v+3)/4`. For the graph
of (2s−1)(2t−1), each of four simple arms meets the center and
one distinct boundary endpoint. The loop meets u=3 at v=−2
and v=0. Separate tests verify an isolated center, a disjoint
patch, containment in both orders, a folded projection, zero
work, active cancellation and successful retries. With homogeneous
height (2s−1)² and weight 1+s the vertical component has exponent
two. Checked both pcurves, trimming, reversal, image certificates,
affine transport, fresh-process native validation, swapped
operands and a transverse cut of the restored curve.

The parent replay helper accepted multiple confirmations.
The empty section test interpreted a filename as JSON. Actual
child processes now reject duplicated or conflicting confirmations
and accept a single identified response on both file and stdin
transfers. Removed the inline environment document convention
from that test. No library interchange format changed.

### Review boundary

Read 4,140 lines across eleven files. Reviewed clamped basis
expansion, control hulls, implicit equations, isolated points,
vertical factors and residual crossings, chart containment,
strict nested work, allocation refusals, retry and child replay.
The large geometry dispatcher and the parent plane test support
module received focused review only.

- Whole-file SHA-256 `crates/hyperbrep/src/geometry/plane_tensor.rs` `36fade8db4b99834dc04fed47c784e60b0bb6742e0d52467791817ba1cfdf56c`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/implicit_tensor.rs` `41ce615f6eea4f077d2fd196438ad8321ea66f35eecd642d84ccef2317693f4f`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/surface_point/rational.rs` `766b4016ae4c7a11dec36ae58adc2acada764dbb786aef8c8235dea5a4f4ebd8`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/single_span_sections.rs` `d8c5a7fc6a560433d1ac3fccec360473ad0d1c4fa4ad65ad4285ccda7a576178`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/tensor_fixture.rs` `1bccfe02a0a45c6b95002b4e4c10b28cef3062b0bcbfd543fe4e38b7502f078d`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/model_replay.rs` `838c4a807b4fcfcbcb7ef4a4789b53458997b1aebcf99e04774b670506a37796`
- Whole-file SHA-256 `crates/hyperbrep/tests/plane_tensor_sections.rs` `01eb3b829f2c24d64de13fa523dbff2f95d7c8b096e3411cbdd8b5462ac628f9`
- Whole-file SHA-256 `crates/hyperbrep/tests/empty_plane_sections.rs` `45824e25da00b2d30d361ae46dfbffe76f186944feed30486ab080bfae73db42`
- Whole-file SHA-256 `crates/hyperbrep/src/context.rs` `1ccd22fad8c60f242e0305e4dc954eb3c661e306541ca18939efea795501d310`
- Whole-file SHA-256 `crates/hyperbrep/src/reservation.rs` `a3063a81f9e73e962240d846b38526b2118722a836b0d115d1e29ae4ae359b1e`
- Whole-file SHA-256 `crates/hyperbrep/src/reservation/buffer.rs` `d224410372edc713bf79a69682467a9d9694d5120333ffe04c568ce317f74fb0`

### Checks and limits

On six shifted unit-weight biquadratic graphs the public probe
changed 24 unsupported results into completed sections across
two calls under each outer policy. All 20 previously successful
direct summaries, work counts and traces matched. The isolated
point has its own coordinate assertion in the public test.
The crossing used 16 refinements and ten promotions, the double
ruling five and eleven, the loop 109 and two, the isolated
point five and two. Both hull decisions used zero of either
unit. The common development executable grew 2,240 bytes.
No timing, peak memory or shipped size comparison.

During development the default and all-feature Hyperbrep
selections passed 206 and 296 tests. After the last regression
the corresponding library selections passed 113 and 120 tests,
plus nine doctests each. The final section reruns passed 45 tests.
WASI Preview 1 passed 17 in-process tests with Node's experimental
runner. Hyperbrep IO passed 23 unit and exchange tests. Counts
overlap. Formatting and all-target all-feature Hyperbrep Clippy
passed. Full workflows were waived.

Public and private Hyperbrep Rustdoc passed with warnings denied
at default and all features. Checked fields, derived methods,
links and 18 rendered pages. Nightly expansion matched 804
library tests and 36 integration registrations. Both integration
suites and the 120 selected library tests passed on nightly.
Of 105,515 parsed declarations, 103,627 had literal docs, 1,885
used inner module docs and three included READMEs. All 1,303
block-local declarations and 115 integration digests matched.
The staged patch replayed against all nine candidate files.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-tensor-sections-20261230` at
`194fdd74b14a74d4f29b352ee066a6d000fcade5` retains
`docs/evidence/2026-12-30-tensor-sections` (126 files, 385,440 bytes,
digest `661e9c34361d3b3c552bd2b5370c4d77079b6d6a318332ab4fa0a63aeaa55b46`).

## Translated profile sections (30 December 2026)

Hyperbrep owns the native ruling graph, its chart, the section
and the pcurves on both surfaces. Hypercurve supplies the closed
region trim. The affected properties are P4–P6, P8–P10, P20,
P24, P26, P30 and P35–P37.

On `1421d1a3b48811cdbe8c3f2e4942be9e738c77bc` both new
public regressions failed with `UnsupportedIntersection`.
Four private regressions also failed. Independent refusal of
224 bytes for the carriers, 16 for the joined graph pieces
or 32 for the elevated controls aborted the parent in three
separate processes. Each now reports numeric exhaustion and
the same materialization succeeds on retry.

### Scope of the empty result

For a translated profile `P(t) + r D`, a plane with normal
`n` through `A` determines `r = n · (A − P(t)) / (n · D)`
when the denominator is nonzero. The graph retains the profile
coordinate and cannot collapse in UV. Positive weights and the
admitted interior knot multiplicities give continuity across
spans. A visit strictly between ruling limits therefore contains
a parameter interval, even at a knot or a domain endpoint.
The closed trim includes boundary overlaps of positive length.
Every remaining isolated visit must meet a ruling limit.

After checking both limits and excluding images already covered
by traces or other points, empty tables now certify a miss.
The clip checks stopped solver work before publishing the result.
The graph, validation, rectangle, interval, fragment and isolated
point tables use checked reservations. Scalar storage, boxes and
downstream allocations remain outside this local guarantee.
The argument requires the recognized transverse translation
and decided predicates. It adds no general multi-span decomposition.

### Acceptance witnesses

On the first span [2,4] in local parameter t the nearer boundary
height is `gap + (2t−1)² / (1+2t(1−t))`. The second span [4,7]
stays at `gap+1`. The ruling chart is [−2,7]. With zero gap
the unique contact has y = 1 and z = 0, with x = 0 or 1 according
to the reflection. At a gap of 10⁻¹² the control hull still
straddles the plane but the entire patch misses it. Both operand
orders, axis orders and reflections passed under both outer
policies. A quarter-unit gap survived fresh-process replay and
affine transport.

The private cases cover joined spans, separate isolated endpoints
beside a trace, independent graph validation, refused buffers,
cancellation, zero work and retry. The empty case locks dispatch
counts and checks for zero approximation events. The interior
circle regression now checks both simple branches, their endpoints,
midpoints and correspondence on both surfaces.

### Review boundary

Read 7,147 lines across thirteen files, including the revised
empty-section suite. Reviewed plane contacts, weighted spans,
native tensor charts, pcurve materialization, cache publication,
iso-curve storage, differential tests and section consumers.
The large geometry dispatcher received focused review only.

- Whole-file SHA-256 `crates/hyperbrep/src/geometry/curve_plane.rs` `2c184378ce9fffc6e3a85bab6289c4c5a0f9f808a04270bb4d17c5e9ecc160c2`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/pcurve.rs` `f8d24b8b040f6eef03ea17e6dbc0f900568f481aab995f448d9283341bf0cba6`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/pcurve/tests.rs` `9bff6590ca1a94ebdb567b5c83ea540dfa393b088384e00f827c3085e361bbee`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/tensor.rs` `9d826078adb102f4839d9097521f9cca91fca7366b007aaf3ebcfdc022df953e`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/rational_span.rs` `7e6374e68204805300ac926c0fbf7aca0512dc38f8d472484b8c6e539e7e53e5`
- Whole-file SHA-256 `crates/hyperbrep/src/cache.rs` `afb6ef157e16f4652f209235dae0a7d2cc9401833ecd950877898f1c21a0e62a`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/tests/iso_storage.rs` `fcd7ebb135577f059db5f1a9b5e8f724987c0b898815277d6f77f9c3f887256c`
- Whole-file SHA-256 `crates/hyperbrep/tests/empty_plane_sections.rs` `8bba2ecf7c79d75f73502bb02196ffac49147323c4b0169d693a26fee8252391`
- Whole-file SHA-256 `crates/hyperbrep/tests/plane_contacts.rs` `c3598698b064037c9e6be04154cf8cabd738f175d568a710d27b6db396c03218`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/plane_contacts.rs` `1629d705279a457de00b4501f3cfe0527d62adb9f6915320e07dbc7a6074d8de`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/plane_tensor_sections.rs` `eb52067134e167c0ea6935700c3b2462c788cec266c71c51107150f3fa04842b`
- Whole-file SHA-256 `crates/hyperbrep/tests/surface_differentials.rs` `09e9bfba3a343a94075bc081adce39a67b85410b1ebcd4baecd48886ef944b1e`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/surface_differentials.rs` `45c1dfdf419dc88b2677ea343cbcd25fbd31d902f5561f53bb6ed871ad4ffd8e`

### Checks and limits

Across six cases repeated under each outer policy, all 24 work
and dispatch records matched. Four unsupported results became
empty sections. Only the tangent needed a refinement. No case
used a promotion. A separate probe of the 20 previous successes
serialized identical models including both materialized pcurves
where present. The calling thread made 21,729 requests on each
revision. Total requested bytes fell from 3,556,584 to 3,550,184
counting each reallocation at its new size. The common development
executable shrank by 20,880 bytes on x86-64 Linux. No timing,
peak memory or shipped size conclusion.

The broader default and all-feature Hyperbrep selections passed
274 and 284 tests during development. Final selections passed
159 and 171 library tests plus nine doctests each, 22 focused
public tests and 28 tensor and face-split tests. Hyperbrep IO
passed 23 unit and exchange tests. WASI Preview 1 passed 24
in-process tests on Node's experimental runner. Counts overlap.
Formatting and all-target all-feature Hyperbrep Clippy passed.
Full workflows were waived.

Public and private Hyperbrep Rustdoc passed with warnings denied
at default and all features. Checked fields, derived methods,
links and 24 rendered pages. Nightly expansion matched 808
library tests and 59 integration registrations. Final nightly
selections passed 171 library and 13 integration tests.
Of 105,525 parsed declarations, 103,636 had literal docs,
1,886 used inner module docs and three included READMEs.
All 1,303 block-local declarations and 115 integration digests
matched. The staged patch replayed against ten candidate files.
Verified the two new capability records and their test references.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-ruling-seams-20261230` at
`e4d5dd25ede3d9021608969e55ee7a817a32ae6a` retains
`docs/evidence/2026-12-30-ruling-seams` (117 files, 333,580 bytes,
digest `104a7b1b8093055f3f1e2c09c9f7ac0310189aff1ab898b6a89a7fb0af57d606`).

## Selected section charts (30 December 2026)

Hyperbrep owns both affine charts and the contact rows on a
surface intersection. Hypercurve owns exact source restriction,
selected parameter transport and directed planar endpoints.
The affected properties are P4–P6, P8–P10, P15, P17–P20,
P24, P26–P27, P30 and P35–P37.

On `49a7a4dc9240dadd8dbddc836d431b7a1c69d5a4`,
both new public tests and six private cases failed. A cubic
section could be evaluated at the selected root of `2t³ = 1`.
Both materialization tests stopped at `UnrepresentableParameter`.
Three more chart cases failed on lines or shifted knots. An
already cancelled graph returned the representation error and
two tests found unchecked storage. Separate allocator probes
aborted on a 16-byte control row and on 280-byte contact copies
during reversal, represented subdivision and selected restriction.

### Affine charts and boundary evidence

For spatial parameter s and native carrier parameter u, the
same source parameter satisfies `a u + b = m s + c`. The image
of the cut interval uses `u = (m s + c − b) / a`. The inverse
uses `s = (a u + b − c) / m`. Only known slopes divide.
The directed endpoint check also composes any chart change
needed on reversal. Projection preserves native line, rational
Bézier and NURBS parameters. A translated graph keeps its
span map or joins adjacent spans before applying the selected
limits. The latter can require building the entire profile.
Arbitrary spatial subdivision, angular selected sweeps and
general face admission remain separate problems.

On the extrusion of `(t³,t,0)` cut by `z = x`, the two UV
images are `(t,t³)` and `(t³,t)`. The tests cover the lower
cut at 1/4, midpoint parameter 1/2 and selected upper cut.
Both directions and both cubic families produce eight pcurves.
A fresh process checks their endpoint images, interior and byte
replay. The private cases also cover a reflected trim of the
single interval [2,10], selected limits on and across unequal
spans, stopped work and retry. Updated the support matrix to
reflect the passing two-branch interior-circle regression.

A nonempty contact row now has one checked shared owner. Cloning
or reversing a trace reuses its rows. Trimming drops evidence
at each replaced end independently. The rejection tests cover
all four owner slots, both iso controls, weights and knots.
Refusing the control row now yields numeric exhaustion. None
of the three former contact-copy requests occurs on the probe.
An owner can retain spare capacity. No global resource bound.

### Review boundary

Read 5,495 lines across sixteen files, including the revised
pcurve implementation. Reviewed spatial parameter ownership,
inverse component transport, contact merging, boundary coverage,
selected and periodic charts, plane generators, axial cuts and
replayed parallel curves. The parent geometry and Boolean
dispatchers and the seam test module received focused review only.

- Whole-file SHA-256 `crates/hyperbrep/tests/pcurve_evaluation.rs` `02d3188fb0779c39cdbe8d8624b49c8f0ebc99ea03dc65a6878ac30709fe56fe`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/pcurve_evaluation.rs` `16625997eaa0f2742816b74e1eec765cf98c5385ea7055a6d8284b352c7e1c99`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/pcurve.rs` `aeb642a69ffd3d1e5efa41264d3efaf289441b7ec79212af0672723896cfc8ac`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/selected_pcurves.rs` `82cc5ea6c2a2326fdcb5658a4604292469b2b84980d19444fceb305069f96f93`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/axial_lines.rs` `1c8b88d8e29d9333500b5790b2570e297bb4ffeb421b53912e8d75d278a044c2`
- Whole-file SHA-256 `crates/hyperbrep/src/boolean_kernel/intervals.rs` `3a53f2b1c609d1303d1b088812ea3f2e0ac5343e85ed3afa96d20ad9d4939026`
- Whole-file SHA-256 `crates/hyperbrep/src/parameter.rs` `6c8808af1e8cb99230d324f7a807e2a6ae6c1616e016db8bf3cb167e81002dde`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/spline.rs` `e2f5520afb72363b9010658795d4f87e57d99e50f451e16f318f5b9861c4483c`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/boundary.rs` `a0f6448dad2aaff1e5f7cba3d0f5d1af8fb6fbfc0626d2e55fad083ed38f3679`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/parameter_components.rs` `07c767fbdf2812a375c2a835144f0729d9b33bca56e9073a3ddb87d8a8f4e48e`
- Whole-file SHA-256 `crates/hyperbrep/tests/axial_cuts.rs` `71942421aab03b8b9a01eb3ca41107f035e1e6a8a6c656fe68d2b78ed83658c3`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/axial_cuts.rs` `e78e6e50b695c358908b1cb038ef53b370cca62edcc57a82717adbcc7faf080a`
- Whole-file SHA-256 `crates/hyperbrep/tests/axial_shells.rs` `0e3c02fe65f750c61161a2c77bed722a7fcea69dd0fa71abef06bbebfbc6db8c`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/axial_shells.rs` `0922480fe2092a004a084fd56c589990e4b9c666a70f8cba4fe27abaf2652886`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/closed_cylinder.rs` `18e048838a9cc623bb0fae31f300291f818d5bedbcbe52199d277f68278012db`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/parallel_pcurve_archive.rs` `99ece39e7dcadce813c4d7efe719b394e1e4a728ea7b5e8e087f4c2588b77778`

### Checks and limits

The common harness repeated five workloads twice under each
outer policy. A development version constructed an extra unit
scalar and temporary rational in the iso case. The regression
locks the original 13 unit constructions. All 20 final records
matched on serialized outputs, solver work and full dispatch
snapshots. The cylinder–cuboid graph and partition of both
operands used 96 refinements and zero promotions per run.
Including contact attachment and serialization of both partitioned
models, each run requested 39,456 fewer bytes in 48 fewer calls.
The other cases started with existing traces or charts. Across
all 20 records the thread-local count fell from 212,358 to 212,118
requests and from 33,669,592 to 33,498,328 requested bytes.
Reallocations count at the new size. The x86-64 Linux development
executable grew by 28,176 bytes. No timing, peak or shipped size
conclusion.

During development the broader default and all-feature selections
passed 314 and 318 tests. Later runs passed 249 and 252 library
tests plus nine doctests each and 21 and 35 integration tests.
Another 54 affected integration cases passed. Hyperbrep IO passed
23 unit and exchange tests. After adding the shifted single-span
case all 19 selected chart tests passed at default, all features
and nightly. WASI Preview 1 passed 31 in-process tests under
Node's experimental runner. Counts overlap. Formatting and
all-target all-feature Hyperbrep Clippy passed. Full CI was waived.

Public and private Hyperbrep Rustdoc passed with warnings denied
at default and all features. Checked fields, derived methods,
links and 28 rendered pages. Corrected an interval parsed as
a broken link in a test helper. Nightly expansion matched 814
library and 29 integration registrations across five suites.
Of 105,545 parsed declarations, 103,656 had literal docs, 1,886
used inner module docs and three included READMEs. All 1,303
block-local declarations and 115 integration digests matched.
Verified the capability increment and replayed the staged patch
against all twelve candidate files.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-pcurve-charts-20261230` at
`9bcee5aee9477b10acd1f0409e9934659d3dec06` retains
`docs/evidence/2026-12-30-pcurve-charts` (108 files, 597,946 bytes,
digest `699b0db65ab19dd40ba10e5d907d67fcc14a990fc5d77f295ada398e54ab68f4`).

## Shared face partition records (30 December 2026)

Hyperbrep owns the per-face arrangement, the revisions on each side
of an edit and the record shared by its members. The affected
properties are P4–P6, P8–P10, P15, P17–P20, P24, P26–P27, P30 and
P35–P37. The geometric domain is unchanged.

On `b31fa723190cbd83c187604b1f2a58341b314b38`, after successful
geometric edits, refusing the next allocation at each shared owner
aborted three separate test processes. The open chain requested 152
bytes, the closed loop 80 and the bridge cycle 104. Two strengthened
regressions also failed to find checked reservations. The same three
injections now return numeric exhaustion, preserve the serialized
source and permit another edit in the same process.

### Source and revision ownership

A complete boundary proof keeps the original curve and the revision
owning its directed uses. A surface partition orders the remaining
traces, matches exact endpoints and splits later cuts at earlier
intersections. The planar adapter can reorder segments before boundary
discovery. Use the retained source index to recover caller positions.
For a graph this index addresses a prepared per-face list. The graph
can extend or combine supports before assigning those positions.

Each grouped edit now uses checked shared storage. The public cap
regression refuses the crosscut record, the enclosed triangle record
after the crosscut and the final revision table. Retry verifies both
shared records, individual edges, opposite uses, the covered side and
the intermediate revision. The three-bridge sheet also checks both
incidence maps, the boundary index, the two directed walks and the
shared record. Compaction retires one crossed hole. The untouched
Bézier cap survives replay and another cut in its owning descendant.

The planner borrows existing wire paths until both descendants are
ready. It checks growth as it collects incidences, chart data and
paths. Each bridge's directed use doubles as a visit marker. The slot
must be filled on both walks before the pair can enter the result.
Model copying, arena growth, cache rebuilding, replacement lists and
nested geometric operations remain separate allocation paths.

### Review boundary

Read 7,750 lines in twelve files covering graph partitioning, planar
fallback, path search, retained attachments, orientation and winding,
revision-bound edits and their regression fixtures. The parent
geometry and Boolean modules received focused pointer assertion
review only. The transaction API checks reference ownership before
staging. Its four list conversions still collect IDs infallibly.

- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/partition.rs` `e1fe22f01c280a35894b1aeb9b92dfbfa996e6f390609864b40b4c82a7900bc1`
- Whole-file SHA-256 `crates/hyperbrep/src/boolean_kernel/partition.rs` `8acb17d008d6f3efa39513a7a609e074657e7b7545f418ee12ea1d189c38bf23`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/boundary/tests.rs` `6c5bb8052821bcd1e09127c7d0429b67dcc20a5430285c9ea4436600d17884c4`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/results.rs` `f11d4696885f4306cf70b2049437ff14ccde53fb4b27e388cccff86bb8308a58`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/mod.rs` `ef37a291bddca02df12001f5beeb26b27b800ef177a025b0d92c018bde6f2541`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/partition/planar.rs` `b4895cfc2ae6edf38fc867506d6fb327450f2b3b46b9bbbe7b8bc3efaecd6cef`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/partition/chains.rs` `2cbba98fb12c34505d998fa7905c216d7982ef1511847c7b8295922943b13334`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/transaction.rs` `1fa2c64e6a7fa5328e0f340a7070b631c20a3927d336ffe6b9f828a2d98b6e2d`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/attachment.rs` `0d73dc508db5aa2f0bca19af98143e06848ebfdaa0ba7da0e80b17ba1bfec611`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/changes.rs` `774148d44b27fbd90dd385242e06eed840a6f74d92a7a21899f2a4351f4ac22d`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface_loop.rs` `31697ec9a722d30e31cdf8305d1e51b19ae5f5fb821e8d0ac256e5505b306fcd`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/edits.rs` `4e792ab483aa0eb0ae88fcb503ada3433f13800518fbdc4de6e43bb87120ff0c`

### Checks and limits

Matched 16 parent and candidate records, two runs per outer policy
for each of the three edits and a cylinder–cuboid graph with both
partitions. Edit predicates stay strict. Serialized models, grouped
edit details, dispatch and solver work matched. Each graph run used
96 refinements. Each direct edit used zero. No promotions occurred.
Allocation requests fell from 227,499 to 227,427 and requested bytes
from 37,615,024 to 37,611,936 including reallocations at the new
size. Each shared allocation saved eight bytes. The bridge fixture
saved 18 requests and 756 bytes per run overall. The instrumented
x86-64 Linux test executable grew by 48,416 bytes. No timing, peak
memory or shipped size claim.

Default and all-feature runs each passed 147 filtered library tests,
nine doctests and 53 integration tests. Hyperbrep IO passed 23 unit
and exchange tests. Nightly passed 147 library and 35 integration
tests. WASI Preview 1 passed 39 tests under Node's experimental
runner. Counts overlap. Formatting and all-target all-feature
Hyperbrep Clippy passed. Full CI was waived.

Public and private Hyperbrep Rustdoc passed with warnings denied at
default and all features. Checked fields, derived methods, links
and 30 rendered pages. Nightly expansion matched all 814 library
and 35 selected integration registrations. Of 105,545 parsed
declarations, 103,656 had literal docs, 1,886 used inner module
docs and three included READMEs. All 1,303 block-local declarations
and 115 integration review digests matched. Checked the capability
increment and replayed the patch against all thirteen candidate files.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-face-partitions-20261230` at
`a2c2d541e6bdb5968b94506fc3b80ca21dfd0912` retains
`docs/evidence/2026-12-30-face-partitions` (72 files, 305,532 bytes,
digest `5282007913c62d34f52a94bb0b2307132479f9332d3c8f63b61b617e73040110`).

## Edit revisions (30 December 2026)

Hyperbrep owns revision identity, staged incidence and proof lifetime.
The affected properties are P4–P6, P8–P10, P15, P17–P20, P26–P27,
P30 and P35–P37. These changes preserve the accepted model domain.

On `eaca3611b7256c9953ea87ce2da8073a463e20f7`, six isolated
processes aborted on allocator refusal. The four ordered lists
requested 16, 8, 56 and 8 bytes for directed uses, inner wires, faces
and cavity shells respectively. The contour tables for a translated
wire edit and a face split requested 448 and 480 bytes. Four new
library regressions also failed against the parent.

### Staging, invalidation and retry

Check each borrowed entity against the source revision, including the
last member of a list. A foreign reference takes precedence over a
pending reservation failure. Once ownership is established, a refused
ID buffer returns `EditError::Geometry` with numeric exhaustion. The
earlier translation survives. The cap test rotates a traversal, swaps
two hole slots and rotates the shell's faces. Reflection then reverses
the edited traversal. The replay retains that order, volume 920 and
the tested material and void locations. Reordering two internal
cavities leaves material below them and volume 952.

All eleven fixed-slot replacements clear bounds and contour entries
in place after invalidating construction proofs. The test warms every
slot of a box and checks both invalidation and the table address.
Splits that change the face count check the new table before using
the descendants. Refusal returns `TopologyEditError::Geometry` with
numeric exhaustion. Retrying the diagonal of an eight-unit square
gives two uses of one shared edge and two areas of 32. The six
allocator probes now finish normally. The fixed-size reset makes
no second request and the other five retry after typed failure.

A trace already on a boundary is a valid coverage witness but cannot
split the face by itself. Its diagnostic previously blamed vertex
adjacency even for the curve API. The regression checks the shared
degeneracy variant and its more general message. For chart transport,
the reflection constant is twice the axis coordinate. After reversing
traversal the same directed unit segment becomes −1 to 0 on the plane
and 0 to 1 on the rational Bézier patch. The test checks both images.

### Review boundary

Reviewed 21 file versions totaling 12,926 lines, including the
changes against previously reviewed partition, loop and test files.
Traced builder keys and generated references through model publication,
proof invalidation, chart owner refresh, reflection and transported
solid certificates. Checked hole assignment, cap and whole-sphere
assembly, validation causes and the tests for replay, derived lifetime,
graph operations and split lineage. The planar validation investigation
covered the shared vertex search only. Copies of the shared arena,
path assembly, record growth, validation reports and nested geometry
still have separate allocation paths.

- Whole-file SHA-256 `crates/hyperbrep/src/ownership/edits.rs` `c75d19c99fb549755a470b0d748c4e8b78ccce64b8e3fd251a67b6b0119e6385`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/transaction.rs` `2caeeeacaa7c6223710d62b30f6d447501d3edf04629d361a15f85eff17b4667`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/mod.rs` `14e23655af3f3b1188e1529836316b6a056e048415c22b7a0c60f055b7a1a243`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/references.rs` `f89dfd98a9ffbaa41655a6cd9a50a7b75baf0232ecdb02c84a27fed98054d9da`
- Whole-file SHA-256 `crates/hyperbrep/tests/ownership.rs` `4ce2fd9798673a80b3a8b77822f369a8b269084fd51aff1161a19986e46177ef`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transform.rs` `e432be5f2a50e4532be61e1ff4a94ed2e08a47fcbfde382d8c1732e2fd4bcee0`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transform/affine_prisms.rs` `76123bf4eee5db7472171c0107bf3a3a3d60013f8a01e60fb9d7f896421a6742`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transform/tests.rs` `51a82dbbe6bfc4181ad5c7a89ab049d4d28f4f4c1fdec5271eb8c0f66362c8d0`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transform/proofs.rs` `a827f7312362351b7a6e5e5d8223148b4d3910e897d19442b3a5f2c413362597`
- Whole-file SHA-256 `crates/hyperbrep/tests/reflected_charts.rs` `4431ea84f10cd1910bd62cdf911df7df034efd4a0c7f75a752d22b4eca34037a`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/ids.rs` `5f7c219bfe884163f2820c7330731b2a46216bfde7461ba964f8b7950657e50b`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/model.rs` `9713beaf89e009b2f1c04235e68f8386877c5629744ce5cb41414bf9fb444670`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/staging.rs` `82260548e404ee3c9b503b37fe1d1e26ef7701587e0b0e9797181fe17f3fddc6`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/error.rs` `12dfd52b8549438680186d16164329d5002962089010ab06443f24b0fd245d04`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/boundary/tests.rs` `5c867f3592601c369508e46820cd4aba05c43bb9bdcfc76ede71225e6dad2ab5`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/partition.rs` `47fc1ab326a17c62bbbfbd887e54f1fdbea7861bb065f9b4fecb9dcae7fc1c0d`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface_loop.rs` `d0d3d817034988e3addc45bacd4a6bbba1a7dd5ff3b08436a5f78b96367f5723`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/transform.rs` `748759f5e2b5e0feb86193a4ed2c0e589a3c8ce9fd2b5cf197f4c993e0313653`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/face.rs` `8d72bb58c6b0930ebf74db6fa6472cb7770597a679fc3675dfd1d32925125042`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface.rs` `778719a5526ca3bb2aacbbe67e0063fbe47f6886f897dacbb566462e3e7ff5c9`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/mod.rs` `926d01443921cb9181ca467b0a1b8eb0ede354ef0991829afe08a59cc2676cfb`

### Checks and limits

Compared 20 paired runs across the two ambient policies, two repeats
per policy for each list and one split fixture. Internal predicates
remain strict. All runs certified, serialized identically across
revisions and replayed with zero recorded refinements or promotions.
All 16 replacement traces matched. For the through-hole split the
exact rational comparison counts were 10,305, 10,283, 10,275 and
10,296 on the parent and 10,300, 10,300, 10,286 and 10,268 after
the change. All other counters matched. In eight separately instrumented
splits per revision, the shared vertex search iterated a hash-set
intersection until a witness succeeded. It accounted for 599 to 627
comparisons. Exactly 9,686 comparisons remained in each run. The
production search and predicate order are unchanged.

Allocation requests fell from 747,263 to 747,243 and requested
bytes from 122,789,136 to 122,779,536, counting reallocations at
the new size. The instrumented x86-64 Linux development test binary
grew by 149,352 bytes including new tests. No timing, peak memory
or shipped size claim.

Default and all-feature runs passed 101 and 102 filtered library
tests, nine doctests each and 63 and 74 integration tests respectively.
Hyperbrep IO passed 23 unit and exchange tests. Nightly passed 102
library and 41 integration tests. Both all-feature ownership runs also
passed a nested Linux address-limit test. WASI Preview 1 passed 25
tests with Node's experimental runner. Counts overlap. Formatting
and all-target all-feature Hyperbrep Clippy passed. Full CI was waived.

Public and private Hyperbrep Rustdoc passed with warnings denied for
default and all features. Checked fields, derived methods, links and
38 rendered pages. Nightly expansion matched all 818 library and
41 selected integration registrations. Of 105,553 parsed declarations,
103,664 had literal docs, 1,886 used inner module docs and three
included READMEs. All 1,303 block-local declarations and 115 integration
review digests matched. Validated the capability increment and replayed
the patch against all eighteen candidate files.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-edit-revisions-20261230` at
`299fc153a4ce26808db919738c4fdb971840a3cf` retains
`docs/evidence/2026-12-30-edit-revisions` (101 files, 692,280 bytes,
digest `c3a424b34436f1f6d83c835b228800b2de2ab3a2ebe651cacf9c2e22c82fce42`).

## Spherical latitude edits (30 December 2026)

Hyperbrep owns the directed wires and shell proofs for a latitude
split. The affected properties are P4–P6, P8–P10, P15, P17–P20,
P26–P27, P30 and P35–P37. The domain here is a full polar cap or
a full spherical strip bounded by constant latitudes.

### Failure and correction

On `7114e9243de32c37ba23ac6052eb9b848be63c14` both equator
cuts through a radius-five sphere between z = −4 and z = 3
failed with `ClosedFaceSplitNotInMaterial`. One model retained
the entire sphere and the other was the solid between two disks.
The splitter rejected a face with an inner wire before checking
the latitude. In the second model, allowing the split alone still
left a degenerate volume diagnostic on reload. A subdivided bore
was reported inward. One disk plus a cap failed the volume check
and a finite cylinder with one disk and a cap was unsupported.
A second sphere with reversed poles also supplied a decreasing
longitude that produced `InvalidSphericalTrim` in a cap edit.

Check both bounds and keep the lower part in the original face
slot. Use the pcurve direction and face orientation together to
assign the two directed uses of each new edge. The band keeps
both original rims across the two descendants. The test checks
wire identity, incidence, areas 40π and 30π, exclusion on both
sides, unchanged source serialization and a further cut at z = 1.
A separate process validates an archive, reflects it and cuts
again at z = −3. Other cases use a mirrored chart and an inward
cavity.

A live edit can transfer an existing solid proof. Reload must
recover it from the faces. Order validated full turns in a common
polar frame, exchanging and negating bounds for opposite axes.
Require identical centers and radii and exact adjacency. Recover
the two exterior rims or match one end to a single cap before
checking the disk and cylinder constraints. The one-band case
needs no ordering table. Insertion can take quadratic comparisons
and linear temporary storage. Refused growth leaves the table
empty for retry in the test. Both a gap and an overlap of
10⁻¹² fail the adjacency check.

Replayed volumes in units of π/3 are 500 for the whole sphere,
434 between disks, 486 above one disk, 196 for the finite cylinder
with one cap, 256 for the bore and 580 for the union. Tests also
check disk and rim locations, the material side on the cylinder
axis, reversed shell order and an independently reversed pole.
The connected strip proof leaves separate cap groups and lenses
outside this extension. Arena copying, half-edge buffers, cylinder
groups and nested allocations remain separate resource paths.

### Review boundary

Reviewed ten versions totaling 6,475 lines. This includes changes to
two previously reviewed edit files and a reread of the unchanged
replay helper. Traced the public cut through pcurve materialization,
subdivision, chart orientation and shell recognition. Checked
transfer of shell evidence against reconstruction from raw records,
edge pairing, vertex fans, connectivity and strict cavity nesting.
The builder and wire validator were consulted for their call paths
and receive no whole-file credit here.

- Whole-file SHA-256 `crates/hyperbrep/tests/spherical_wall_frames.rs` `e50b917e02441e534b520be82c4ba96ed9356cda546d4d3b99bd7987d4dc763f`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/sphere.rs` `a1365afaf294defe942ef924714dd09d7743a291663fdd87bc626850b1d81cb0`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface.rs` `d6b00e9349b2fc0eae4c23a10bea99be6584f302d2cc6fcc23db2fe1f9b3bc12`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/changes.rs` `1ccd1c6d2fdb1b67f86be6e9e7c45ee4660fee3cd170fc65744d5b5e1c3e1973`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/sphere_cylinder.rs` `1907f9fc97e7e9bdb84772b7baf2c055f12af3e8309f4ee18195a112a9957343`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/model_replay.rs` `838c4a807b4fcfcbcb7ef4a4789b53458997b1aebcf99e04774b670506a37796`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transfer.rs` `be0109e6b6f9e6083266ea777cc4cb9c6fce78f7ed94d81e7a3b15714be9a889`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transfer/proofs.rs` `e1be6b130548ea910374a925b3e9a75ef74905ca58f04107946331672faa110e`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/mod.rs` `0704aa4e37f4413f4c070fb84440977eee79833df889df8d7f6ced2c6cce29a9`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/shell.rs` `b7053e9aceb5389ef836c558c960131b2aabb3cd143ef4291cc6a2a3b141c44d`

### Checks and limits

Under each ambient policy, ran two repetitions of four controls
and the new equator cut with strict internal evaluation. The 16
completed controls matched in serialized geometry, volume, solver
work, dispatch and allocation requests. Both revisions requested
7,438,624 bytes in 36,331 calls. Each of the four newly completed
cuts requested 465,073 bytes in 2,453 calls through serialization,
reload and volume, including instrumentation. All successful runs
recorded zero refinements and promotions. The dispatch test pins
600 certified real orderings and 275 exact rational comparisons.
The instrumented x86-64 Linux development test binary grew by
130,064 bytes including tests. No timing, peak memory or shipped
size claim.

Default and all-feature runs passed 99 and 102 selected library
tests, nine doctests each and 54 and 67 integration tests respectively.
Separate all-feature runs passed 22 transfer and validation tests,
ten axial shell tests and 23 Hyperbrep IO tests. Nightly passed
102 library and 52 integration tests. Both all-feature ownership
runs also passed a nested Linux address-limit test. WASI Preview 1
passed 18 tests with Node's experimental runner. Counts overlap.
Formatting and all-target all-feature Hyperbrep Clippy passed.
Full CI was waived.

Default and all-feature public and private Hyperbrep Rustdoc passed
with warnings denied. Checked fields, derived methods, links and
30 rendered pages. Nightly expansion matched 819 library tests and
52 selected integration registrations. Of 105,576 parsed declarations,
103,687 had literal docs, 1,886 used inner module docs and three
included READMEs. All 1,303 block-local declarations and 115
integration review digests matched. Checked the capability increment
and reapplied the candidate patch to all nine files.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-latitude-edits-20261230` at
`cacd4297e3c4beebfd335169d1458d52313822fc` retains
`docs/evidence/2026-12-30-latitude-edits` (109 files, 314,164 bytes,
digest `fcb1a7c3cfab5ea91cca1f6ccdeb49f5265fcf0655ab90de98cdee224a2edff2`).

## Polar regions (30 December 2026)

Hyperbrep owns the reconstruction of spherical and cylindrical
shells after exact latitude edits. The affected properties are
P4–P6, P8–P10, P15, P17–P20, P26–P27, P30 and P35–P37.

### Reproductions and correction

On `3e7e64f7cfc7ee8706eace5386efe65de3cb107b` the first
interior latitude cut of a lens survived as a live edit. Native
validation then returned `DegenerateShellVolume`. Dividing a
spherical end of a cylinder or an inward end left by subtracting
the sphere gave `UnsupportedSolidShell` on reload. The separate
probe reproduced the volume failure for union and oriented
difference of the balls as well.

The old sphere pair test required two faces. Now group the bands
on strictly intersecting spheres by common support in compatible
polar charts. On a cylinder joining opposite ends of one sphere,
use the hemisphere of the lower wire in a common frame to propose
the group. In both cases require one cap per group, the same
material orientation throughout, exact support and pole agreement
and adjacent latitude intervals all the way to the exterior rim.
Retain the original closed incidence, pole membership, wall
multiplicity, disk and height checks. Cylinder minus sphere can
use inward bands together with an inward cap. The axis of the
chart determines the lower and upper rims of a band, independent
of the orientation of its material.

With radius five and centers six apart, the common circle has
radius four. Each cap of height two contributes 52π/3. The tests
cut both operands successively and recover volumes 104π/3, 896π/3
and 396π/3 for intersection, union and difference. They check
membership on both sides of the shared rim and on the rim itself.
A fresh receiver reloads the lens, reflects it, cuts the other side
and checks volume and axial poles after a second reload. A coaxial
cylinder of radius four and height twelve intersects the ball in
a cylinder of height six with two spherical ends. The reloaded
intersection has volume 392π/3. The two remaining components of
the cylinder total 184π/3. The cases include independently shifted
wall frames, exchanged poles and reversed shell order.

### Review boundary

Reviewed twelve file versions totaling 5,619 lines. This includes
three updates against earlier reviews and a reread of the one-wall
certificate. Followed the private face records through the borrowed
face API, cap grouping, exact chart rectangle tests, period shifts,
the multiplicity sweep and the public cylinder fixtures. Traced
the relevant builder, volume and point query branches separately.
Longitude normalization accepts a common lift with a gap and keeps
both copies of a duplicated half turn after rebasing. The sweep
and full-width check still determine wall coverage. The new test
checks refusal of the split buffer before retry.

The partition uses one checked face ID per participant. Interval
ordering still requires up to quadratic comparisons and linear
scratch space. Refusing the ID table gives numeric exhaustion.
A reversed band or a third sphere cannot supply the two-region
proof. Restoring the source admits the same lens on retry. This
does not bound arena copies, scalar storage or whole-operation
work. General patch networks and nonlatitude subdivisions remain
outside the demonstrated cases.

- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/sphere.rs` `8777125b4f2583645285d3e769539bb4f95d8a3b21d8f3a280aaf3a9565ac82e`
- Whole-file SHA-256 `crates/hyperbrep/tests/spherical_wall_frames.rs` `a3449082f858d683011ffaa88f5c7fbde57616b039a6c2f51bd67d462d40d68d`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/sphere_cylinder.rs` `1907f9fc97e7e9bdb84772b7baf2c055f12af3e8309f4ee18195a112a9957343`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/cylinder.rs` `8a85d8d1877b18c9acd22efbc4afb953d5e32923f9e67f7467d4897e9ad33998`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/records.rs` `d784c4103ffdea03ff2050ab17a72e15ec1a141c20f79baab54a62844822532d`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/references.rs` `f7eb2ed90fb8559810783afb113c25b5f469d40f10c8136faf2edf26c9c056da`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/chart.rs` `273a9c96923b6732f5dd1905452bcb186f70416e927ee1ae48e6ef31d3b299dc`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/periodic_rectangles.rs` `224b625cdece6d1ceec2790db5572e8d09239fde5bc8283d92b6ef878e53b190`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/rectangular_cover.rs` `cc79a7601835a36936bcc8a1c6658cc84db373f66f844c62e9d6ac9989c148d3`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/rectangular_cover_tests.rs` `0630562f403ca485843ca05dda9246faf824fdfeb1998bd08b8faf1b9f76bef7`
- Whole-file SHA-256 `crates/hyperbrep/tests/periodic_cylinder.rs` `7a4cd52b886942129a003ba4e4fff3d4c165d623e7c6e74cfddc394792bbc8c3`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/periodic_cylinder.rs` `7b385a257daf0c098f7cbd28fbf6a1e837eb5c37b8241a603f5ab6910aae0de6`

### Checks and limits

The parent and candidate each ran four controls twice under
each ambient policy. All 16 matched in serialized geometry, total
volume, dispatch, solver work and allocation requests. Each revision
requested 11,696,128 bytes in 59,041 calls. All 20 previously failing
runs now completed through replay and volume, requesting 17,670,364
bytes in 100,428 calls. The strict context recorded no refinements or
promotions. The lens test pins 649 certified real orderings and 244
exact rational comparisons. The instrumented x86-64 Linux development
test binary grew by 32,352 bytes including tests. No timing, peak
memory or shipped size claim.

Stable default and all features passed 136 and 140 selected library
tests, nine doctests each and 64 and 77 integration tests. Hyperbrep
IO passed 23 downstream tests. After adding the longitude test and
replacing its unnecessary clone with a borrowed slice, reran nine
library tests per configuration and both affected integration suites
with 31 and 34 passes. Nightly passed 141 library and 67 integration
tests, with nine library cases repeated on the final expansion.
Both all-feature ownership runs passed a nested Linux address-limit
test. WASI Preview 1 passed 31 tests under Node's experimental runner.
Counts overlap. Formatting and all-target all-feature Hyperbrep
Clippy passed. Full CI was waived.

Public and private Hyperbrep Rustdoc passed with warnings denied
for default and all features. Checked derived methods, fields, links
and 24 rendered pages. Nightly expansion matched 821 library and
67 integration tests. Of 105,591 parsed declarations, 103,702 had
literal docs, 1,886 used inner module docs and three included READMEs.
All 1,303 block-local declarations and 115 integration review digests
matched. Verified the capability increment and reapplied all ten
candidate files against the parent.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-polar-groups-20261230` at
`856f7e785f7f4429c089cc35e4193e6845f6253d` retains
`docs/evidence/2026-12-30-polar-groups` (109 files, 513,016 bytes,
digest `d89c93a424b06efb63ef939d4ca2fee2b1538199b4f7a31f775ca1a3f126dcc8`).

## Surface proof ownership and rim coverage (30 December 2026)

Hyperbrep owns the association between an exact intersection and
its two operand charts. The edit layer proves coverage in the chart
and validates the spatial image on the receiving face. Checked P4–P6,
P8–P10, P15, P17–P20, P26–P27, P30 and P35–P37.

### Reproductions and regression tests

On `5c99934ea2ff682e0381c1952acc8c58f88c985c` a radius-five
sphere centered at (1,0,0) supplied an equator for the origin
sphere's band between z = −4 and 3. A single cut published an
invalid revision because the operand flag bypassed the receiving
surface's image check. Separately, the same band's own rim gave
`FaceSplitTraceNotInSingleRegion` after a quarter turn and a
whole turn of chart displacement. See `red.patch` and `red.log`.

- `retained_rim_on_foreign_sphere` requires a validation report
  containing `EdgeUseSupportMismatch` for that cut and for a
  quarter-turned frame on the original sphere. The latter changes
  correspondence while preserving the circle. Both operand orders
  and traversal directions reject the single and partition edits.
  An independently replayed matching carrier passes. The successful
  cut preserves exact area, volume and selected point classifications.
- `retained_rim_in_shifted_charts` checks both rims, both pole
  directions and a further million turns of signed displacement.
  The three trace intervals have lengths ¼, ½ and ¼. The first
  and last visit the same use. The test checks all six directed
  boundary parameters and a reversed half trace. The archive stays
  identical and a single coincident cut gives `DegenerateFaceSplit`.

### Implementation and review

The surface solver attaches immutable source charts after restoring
operand order. Face clipping can create additional traces, so the
graph binds those proofs before publication. Restrictions and reversal
keep the binding. A joined latitude inherits it only from fragments
sharing a proved chart. Single cuts, chains, loops and bridges reuse
a proof on that same carrier. Other carriers go through the spatial
validator. An allocation comparison alone never rejects geometry.
Meridian extension initially lost its source and increased the
partition count from 1,848 to 1,880. Binding the generated meridian
to the cylinder restored the existing assertion under both policies.

The geometry layer now supplies the same bounded period enumeration
to clipping and boundary coverage. It examines at most three candidate
turns per axis before excluding point-only contacts on a varying
coordinate. A closed chart polygon has equal end longitudes and
keeps the ordinary comparison. For a latitude, a distinct initial
ordinate rules out a positive overlap. An undecided angular equality
can still admit a proof using sine on [−π/2, π/2]. Equal heights
there imply equal ordinates, so horizontal projection preserves
each local range. Terminal refusals propagate. Spatial image validation
remains mandatory after complete boundary coverage. Overlap storage
grows with the number of witnesses and insertion ordering can take
quadratic comparisons. There is no general periodic polygon claim.

Reviewed the two periodic modules, including refusal and retry,
and reconciled changes to the six previously reviewed files below
with their recorded parent versions. Traced solver, chart and face
pair producers in `geometry.rs` and `boolean_kernel.rs` separately.
Those two larger files still need complete review. For
`unique_surface_traces`, Hypercurve's intersection evidence builder
converts resource failures in pair blockers to errors before an
incomplete chart report can reach the comparison. The consumer
propagates those errors. No failure reproduced on that path.

- Whole-file SHA-256 `crates/hyperbrep/tests/spherical_wall_frames.rs` `947be826e900bb2de089c8d5270ecc599fa57226281a4d76cb7d52aaa484db25`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/changes.rs` `ca71fab0cd13e590acd155b7a5e864ad6454fe4d7a1059cb4c29cf87401cd865`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface.rs` `278fe03aaa4df05077c24877c3182b8e4448e81c360ce39a9d240953d903221d`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface_loop.rs` `eca37f3ab9e6bc72c68ec91f0f8c0bbbe9766ecd7a1c744d79156211524734c4`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/partition.rs` `59dddc3160911d030d67851866bdc778590e6e3a0b313337cd138813a68c12b2`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/boundary.rs` `3260d2c295ece7ca57ef2abd695c8e81a4d11968893897eb3a2100d0334cd3d7`
- Whole-file SHA-256 `crates/hyperbrep/src/boolean_kernel/periodic.rs` `86fe6c46263f849beee45c272ccc70d7e9e0c9aa4e7c4ab38a58ea910404be5a`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/periodic_charts.rs` `9923ca26b4f9f687149aba798ac621dee76e1bc3706642e67680a65dcffeb112`

### Checks and limits

On x86-64 Linux, nine controls ran twice under each ambient policy
in a strict operation context. All 36 matched in serialized geometry,
volume and recorded solver work. All had zero refinements and promotions.
Dispatch matched on 32. Each of four difference runs required one
additional certified real ordering to exclude a different latitude.
The test pins 648 certified and 241 rational comparisons there and
keeps the lens at 649 and 244. The 36 cases requested 29,377,308
bytes in 159,593 calls, up 10,816 bytes and 124 calls. The trace grew
by 16 bytes to 1,392 and can extend the lifetime of both surfaces.
The instrumented development test binary grew by 114,984 bytes.
See the [tradeoff record](feature-tradeoffs.md#surface-proof-ownership-and-rim-coverage-30-december-2026).
No timing, peak memory or shipped size claim.

Stable default and all features passed 275 and 280 selected library
tests, nine doctests each and 66 and 80 integration checks. Hyperbrep
IO passed 23 downstream tests. Nightly passed 280 library tests before
the last meridian correction, then 70 integration checks and 76
affected library tests on the final source. The all-feature ownership
counts include a nested Linux address-limit process. WASI Preview 1
passed 27 tests under Node's experimental runner. Counts overlap.
Formatting and all-target all-feature Hyperbrep Clippy passed. Full
CI was waived.

Public and private Rustdoc passed with warnings denied for default
and all features. Checked links, fields, derived methods and 24
rendered pages. Nightly expansion matched 821 library and 69
integration tests. Of 105,600 parsed declarations, 103,711 had
literal docs, 1,886 used inner module docs and three included READMEs.
All 1,303 block-local declarations and 115 integration review digests
matched. Verified the capability increment and reapplied all fourteen
candidate files against the parent.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-rim-proof-20261230` at
`2fc82a2a256ffeb9934da9a6c742fcb6582e4e8d` retains
`docs/evidence/2026-12-30-rim-proof` (115 files, 676,188 bytes,
digest `730b98e514345920a722b9302b673b284c0951099bc0fac72f4b8b1cdfdabbe8`).

## Checked closed cuts (30 December 2026)

Hyperbrep's topology edit layer owns the two directed cycles created
by a closed cut. The builder owns validation before publication.
Reviewed P4–P6, P8–P10, P15, P17–P20, P26–P27, P30 and P35–P37.

### Reproduction and repair

On `3438e024f4a028bd8c99c5a7abf4a43509e63148` a sphere's first
equatorial cut missed the checked reservation for two spatial
curves. Refusing that layout found no reservation. Refusing space
for four directed uses reached only the later validating builder.
See `early.patch` and `red.patch`. These are deterministic refusal
tests. Neither requires the system allocator to run out of memory.

Whole spheres, additional latitudes and interior loops now share a
subdivision path. Restrict the two charts with their directed
parameter maps. Reserve the affected tables and nested lists,
borrow the unchanged supports and solids and replay through the
builder. Edge subdivision uses the same replay with sparse wire
replacements. This avoids cloning a complete mutable arena and
then reconstructing its reverse links and caches a second time.
An interior loop invalidates the outer nesting proof. Validate
that outer loop and both new cycles before retaining their proofs.
The first ordinary wire bounds the new hole. Latitude slots keep
forward then reverse order even when the lower region needs the
reverse wire.

- `closed_cut_storage_retry` distinguishes 13 staging refusals from
  a separate builder refusal, checks unchanged source bytes and
  compares exact volume after retry and native replay.
- `closed_cut_separates_existing_holes` checks both traversals of
  a degree-six rational Bézier loop in a square with two holes.
  It checks refusal of wire storage, the actual hole IDs on both
  descendants and combined area 392 after replay.
- Two missing composition witnesses already passed on the parent.
  For the root α of t⁵ + t − 1 in (0,1),
  `selected_edge_repeated_subdivision` cuts at α, α/2 and (1+α)/2
  with native replay between edits, checks both use maps on the
  descendants and retains volume 24. `shifted_cap_after_edge_subdivision`
  changes a cap chart and tests both pole directions. Split a rim
  edge at one third, replay, cut at the equator, replay and split
  another edge there. The band must recognize its z = 3 boundary
  before another cut at z = 1. Check volume 500π/3, area 100π,
  selected point locations and stable archives.
- The wider run exposed a stale expectation on the parent.
  `staging_original_chart_dispatch` expected seven rational and
  two zero constructors. Hypercurve has proved distinct rational
  endpoints directly since `2266ecd73`. The test now requires
  three such proofs and exactly zero rational, zero and one
  constructor calls under each policy. Applying only
  `admission.patch` to the parent passes. The collapsed line
  regressions still require rejection before claiming any use.

### Review scope

Read the correspondence, edge split, wire geometry and planar
test modules and two integration entry points. Checked inverse
coordinate selection, directions and shared pcurve slots, seam
coalescing, injectivity and the planar witness and retry cases.
Traced the associated consumers and reconciled the other five
files with their previous whole-file reviews. The integration
entry points do not confer credit on separate support modules.

- Whole-file SHA-256 `crates/hyperbrep/tests/spherical_wall_frames.rs` `dc2e30108a5580de330e63ee7678a6f1bf26a654795108cb69efa9b2ba85910d`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/edge.rs` `c5f27ca53b5ffa282d1b178b0acebcdd851e0f17a7489e9980d92929ea1a2eb5`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/correspondence.rs` `0f600530468e589fe77d897d9bca17d9f54c7b7a7322c8d12c2f56d8c577f00c`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface.rs` `90ff77dc51cdcfba88ddb3e27a49573fcbf0c4721a74eda943b6c2b74586f56a`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/transfer.rs` `690dd6b0e406fc542bb8a5f8f5eb047c657d672305ea81c565851e8b36282b73`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/wire_geometry.rs` `a89e4959ff98f3938624d85abb6a7f734a9709f5eb01f7650a747c59626dc6fb`
- Whole-file SHA-256 `crates/hyperbrep/tests/body_sets.rs` `03d5cbe0228f9d9ff7ca5f7ba827f2b3878bf0c641a5da3af4a505ca498b2728`
- Whole-file SHA-256 `crates/hyperbrep/tests/analytic_similarity.rs` `54a2c0c72d6e52526840a4abf8b15a964b3fbe5897b01bb94a1dd229b3ba0ac4`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/boundary/tests.rs` `8cbf225d2a360c5e1eef96eb32aa7afe23cd43f512c7f1c9142c636dc2af8351`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/changes.rs` `510d31f37eb0eacfcb23b0a10cbef80798a8ded0562798cc22a62a58cdc03634`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/tests/planar.rs` `7b94b5c8ae2d7d72d6026ea8616045866a9713d8ac99adb89c8bb0de991cdc54`

### Checks and limits

All 44 x86-64 Linux runs matched the parent in native JSON, volume,
recorded work and dispatch. Each of 11 cases ran twice under each
ambient policy with strict operations. No refinements or promotions
were recorded. `closed_cut_dispatch` pins 233 certified and 152
rational comparisons for the equator and 185 and 1,151 for the
plane. The 28 cuts requested 479,488 fewer bytes in 1,328 fewer
calls. The 16 unedited controls were unchanged. The instrumented
test grew 47,232 bytes. See the [tradeoff record](feature-tradeoffs.md#checked-closed-cuts-30-december-2026).
Carrier and scalar clones and final arena ownership still have
separate allocation costs. No global allocation bound, peak memory,
timing or shipped size claim.

Stable default and all features passed 166 and 172 selected library
tests, nine doctests each and 96 and 111 integration checks. Hyperbrep
IO passed 23 downstream tests. Nightly passed 172 library and 111
integration checks. All-feature totals include the nested Linux
address-limit process. The separate planar runs passed 19 default
and 20 all-feature tests. WASI Preview 1 passed 31 checks under
Node's experimental runner. Counts overlap. Formatting and all-target
all-feature Hyperbrep Clippy passed. Full CI was waived.

Public and private Rustdoc passed with warnings denied for default
and all features. Checked links, fields, derived methods and 16
rendered pages. Nightly expansion matched 824 library and 110
integration tests. Of 105,626 parsed declarations, 103,737 had
literal docs, 1,886 used inner module docs and three included READMEs.
All 1,303 block-local declarations and 115 integration review digests
matched. Verified the capability increment and reapplied the thirteen
candidate files against the parent.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-subdivision-20261230` at
`a72d7a1cc3da5b7d6b1f9393e198f7a21a8e7218` retains
`docs/evidence/2026-12-30-subdivision` (113 files, 675,589 bytes,
digest `e512ad2f7fb1919d7a012dc661962c804b6ef123347bc7cdd54ca67e463fff2a`).

## Selected boundary attachments (30 December 2026)

Hyperbrep's topology edit layer locates a spatial endpoint on a
trimmed edge and owns the resulting wire paths. The builder checks
the proposed incidences and constructs the new contour cache.
Reviewed P4–P6, P8–P10, P15, P17–P20, P26–P27, P30 and P35–P37.

### Reproduction and repair

On `47f065799410cb035325359c9f2b8f09a35f58b9`, subdivide the
bottom edge of a two-unit square at the unique unit root of
32t⁵ − 2t − 1. Reload and cut vertically at x = 1. Locating the
endpoint failed with `Geometry(UnrepresentableParameter)`. A bridge
to a similarly trimmed hole failed the same way. The carrier inverse
found a usable parameter, but testing it against a selected bound
required an unnecessary conversion to a scalar. See `red.patch`
and `selected.patch`.

Keep the candidate as a `Parameter` through ordering and attachment
on both the outer wire and hole paths. Compare in the original
chart. An independent bound can still exclude a candidate when
the outer search lacks the other comparison. Propagate required
decision failures and resource errors. This leaves component-valued
inverses and unsupported angular splits explicit.

- `selected_trim_accepts_crosscuts` tests x = 1 and 3/2 in both
  directions. Check the containing edge, endpoint, two new uses,
  retained selected vertex and chart correspondences through
  replay. The two area pairs must be (2, 2) and (1, 3).
- `selected_hole_accepts_bridges` divides an eight-unit square
  through a 4 × 2 hole at y = 4. Check both orders, selected vertex
  incidence and two hole-free faces of area 28 each.
- `selected_crosscut_retry` checks the zero work limit, unchanged
  source bytes and successful retry. `open_cut_dispatch` pins 273
  and 463 rational comparisons under both ambient policies on the
  parent and candidate.

### Checked storage

On the parent, refusal of the one-element edge ID reservation
found no such check. `OpenCut` now distinguishes an inferred chord,
a supplied line and a chain with junctions. The callers supply
one of these directly. Both open and closed paths use `FaceCut`
to stage changed tables, keeping the original model immutable.
Reverse only the returning cut pieces. Use the subdivision's
wire images for hole assignment, preserving the existing plane
projection and the charts on new pieces. Validate changed nesting
before retaining proofs. Preserve shell order and transferable
solid evidence. This avoids cloning the full model and its caches.

`open_cut_storage_retry` forces twelve staging failures, verifies
the original archive each time and checks both directed uses on
retry. The crossing tests also exercise the newly encountered
face ID and curve reservations before later failures. The builder
now owns contour cache allocation. `split_cache_growth_retry`
requires a validation report with exactly one numeric exhaustion
finding where the old edit returned a direct geometry error.
Staging exhaustion remains a direct geometry error.

### Review scope

Read or reconciled 25 whole files (10,530 lines) with the previous
versions. Checked selected trim ordering, ownership and edit
details, pcurve inverses, analytic edge images, wrong radii and
phases, the benchmark's reuse controls, seam and axial cuts,
symbolic full turns and disconnected shells. Followed the fresh
process receipt from archive transfer through verification.
The closed-cylinder fixture now propagates both fallible chart
conversions. Exercised its callers without forcing an internal
conversion failure. Only the affected wire query was reviewed in
`query.rs`. That file has no new whole-file credit.

- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/face.rs` `2cd98dbe97f43a27d0747ee9b5cedb4c1ec65aa34698aee6b793abb720974fd9`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/attachment.rs` `0d118edd2ca2696d1a5db983d4ee586044d771f29c1583eeed989fd35d5e6b83`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/changes.rs` `60728708f5c83b123dccadb0e44f59748324386cafbbdfc85f319113895e308c`
- Whole-file SHA-256 `crates/hyperbrep/tests/selected_topology.rs` `136a367b0b4cb6ad26c209d47295e23d976214af2541a087d09044e53bd04ed4`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/boundary/tests.rs` `6b654b4a824b13f0e83fe9e8aaa7c079841b625398104c66a391742b4c2eaf4e`
- Whole-file SHA-256 `crates/hyperbrep/src/parameter.rs` `6c8808af1e8cb99230d324f7a807e2a6ae6c1616e016db8bf3cb167e81002dde`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/mod.rs` `e13c6f94568c1bbd2c90ad0747a21fe0b8e575a107f5b35e2764fd710fcb4cde`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface.rs` `b412d9aae6dce392266b0e07c5bc8c3a7c5c00260614e11582a94eb824dbf5dd`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/wire_geometry.rs` `8357bc6f86d261f2b721381fac5362b7ee7cd15fc8d1e8847d40b2cd536d3db7`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/cut.rs` `5575f28839c1935b02cbef174a69896f7e9ba040b449884fd6733f70c0fa800b`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/edit/surface_loop.rs` `4f5248100f51f6f33d2805e4c18c0e1a552477011874eb02c482c6084b79629d`
- Whole-file SHA-256 `crates/hyperbrep/tests/edge_images.rs` `a8407b7aa4e822cb92bbd905ad4fbfa67676707b10498a25b5a10d2225d2ea44`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/edge_image_queries.rs` `c2bf831e6c4b78663bb0828135cf366658020b0a45775166b83fe31bc2e1b68f`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/edge_images.rs` `d4a3656556709af1473fefac885013c40782c9a4f4a76998e058d3b4a5a569f1`
- Whole-file SHA-256 `crates/hyperbrep/benches/edge_images.rs` `3530e2d76c147880a4d6b915c00c6641411c8cf7b03955ffe9e568310456ccdd`
- Whole-file SHA-256 `crates/hyperbrep/tests/seam_cuts.rs` `63646df06855162e7097db97b9694e3868a86ea25d9941c588b8987a50561d2e`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/seam_cuts.rs` `b450bbb49df8269b003aaf376d3dbf5d0a51b729295b3878c1c52b48e54e65fb`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/closed_cylinder.rs` `02dfa02a6869f81bd6b158804fe0c723cb6f9ee3b3ee4aec0c8f3557f9f491e0`
- Whole-file SHA-256 `crates/hyperbrep/tests/axial_shells.rs` `0e3c02fe65f750c61161a2c77bed722a7fcea69dd0fa71abef06bbebfbc6db8c`
- Whole-file SHA-256 `crates/hyperbrep/tests/axial_cuts.rs` `71942421aab03b8b9a01eb3ca41107f035e1e6a8a6c656fe68d2b78ed83658c3`
- Whole-file SHA-256 `crates/hyperbrep/tests/closed_edges.rs` `d26ab25f5724ba02ae04b50ce0cb644a77b8ac2cdfbf94e0438ba5d88da1141c`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/axial_shells.rs` `0922480fe2092a004a084fd56c589990e4b9c666a70f8cba4fe27abaf2652886`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/axial_cuts.rs` `e78e6e50b695c358908b1cb038ef53b370cca62edcc57a82717adbcc7faf080a`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/closed_edge_sets.rs` `cb7fa73ed6351f0317b0e0587d20c4810c5782088cc4ad50d5a63d9660bfbc11`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/model_replay.rs` `838c4a807b4fcfcbcb7ef4a4789b53458997b1aebcf99e04774b670506a37796`

### Checks and limits

On x86-64 Linux, run each of six cuts twice under each ambient
policy using strict operations. The 20 previously completed cases
matched in native bytes, areas, dispatch and recorded work. They
requested 159,344 fewer bytes in 1,100 fewer calls. The selected
case went from four refusals to four completions with identical
native bytes. Each used four refinements and no promotions. The
first used 511 rational comparisons and the next three used 509
each on the shared source. See the [tradeoff record](feature-tradeoffs.md#selected-boundary-attachments-30-december-2026).
Carrier clones and final shared allocations have separate costs.
No global allocation bound, peak memory, timing or shipped size claim.

Stable default and all features passed 104 and 107 selected library
tests, nine doctests each and 110 and 126 integration checks.
Hyperbrep IO passed 23 downstream tests. Nightly passed 107 library
and 126 integration checks. All-feature counts include one nested
Linux address-limit process. The additional closed-edge, axial
and seam runs passed 31 checks on stable and the first three suites
passed 25 on nightly. WASI Preview 1 passed 26 checks under Node.
Counts overlap. Ran the three edge image benchmark controls in
the test profile. Formatting and all-target all-feature Hyperbrep
Clippy passed. Full CI was waived.

Public and private Rustdoc passed with warnings denied for default
and all features. Checked links, fields, derived methods and twelve
rendered pages. Nightly expansion matched 825 library and 150
integration tests. Of 105,657 parsed declarations, 103,767 had
literal docs, 1,887 used inner module docs and three included READMEs.
All 1,303 block-local declarations and 115 integration review digests
matched. Verified the capability increment and reapplied the sixteen
candidate files against the parent.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-attachment-20261230` at
`5f427ec19288aa15ac1d73def3b7f6d0a02b7cc7` retains
`docs/evidence/2026-12-30-attachment` (118 files, 312,753 bytes,
digest `69d1c43d2494b62732f1197d47e9de5194a5ac83fe98cf907e868e0c5fccfe94`).

## Selected sections and vertical products (30 December 2026)

Hyperbrep's topology query layer owns the cross sections used for
point location and the vertical product proof consumed by solid
Booleans. Reviewed P4–P6, P8–P10, P15, P17–P20, P26–P27, P30 and
P35–P37 on `595b577f68c17d8270b9f9481db7bbdcdf45afda`.

### Cylinder proof after subdivision

Split a radius-two, height-three cylinder's axial edge at the
unique root of 32t⁵ − 2t − 1 in [0, 1]. Intersect with a box
covering its positive x half. The parent failed with
`FallbackFailed`, reporting `UnsupportedOperand` on the optimized
path and `Geometry(UnsupportedParameterLocation)` on the graph
path. A selected vertex required a prism proof despite the intact
cylinder certificate. See `red.patch`.

When the prism proof is absent at a selected vertex, consult the
intact cylinder certificate. Require zero horizontal axis components
and distinct world heights. Order the two values of origin.z + axis.z v
and retain one exact circular turn as the disk boundary. Propagate
failed decisions and allocation errors. This does not recover
tilted products or extend the proof to cylinders with voids.

- `selected_cylinder_axial_boolean` checks intersection and difference
  before and after subdivision, after reload and after reflection
  z ↦ 9 − z followed by reload. Reload each result and check one
  solid of volume 6π, the cut plane and the retained and removed sides.
- `vertical_disk_storage_retry` excludes a horizontal axis and refuses
  each disk array in turn. Retry at origin (3, 4, 8) with a downward
  axis and v in [1, 5]. Check [3, 7] and three footprint locations.

### Sweep and graph queries

The sweep x = 3t², z = 3(t + t³) reaches z = 3 at a selected
parameter with 1 < x < 2. The first reservation test exercised
earlier plane intersection buffers. Tracing those reservations
and refusing the second point row exposed unchecked projection
on the parent. See `trace.patch` and `refusal.patch`. Borrow the
spatial net and check both projected controls and copied weights.
`selected_sweep_projection_retry` checks five exhaustion paths,
the inside and outside probes and 56 rational comparisons on retry.

For a tensor graph keep the first cap order and track multiplicity
and disagreement. Finish applicable comparisons in their original
order, including the tensor unless strictly capped. Only a single
cap disagreeing with the tensor over the footprint interior gives
the intervening wall. Conflicting caps or a missing height remain
unsupported. `graph_height_dispatch` pins 201, 2 and 168 rational
comparisons on the tensor, plane and wall of a reloaded union.

### Review scope

Read or reconciled 20 whole files (11,919 lines). Followed sweep
progress, borrowed references, checked storage, graph validation,
publication, selected profiles, archive readers and benchmark
controls. Corrected the stationary sweep explanation and paired
the stopped path x = 2t(1 − t), z = t² with an admitted path
z = (t + t²)/2 having the same lateral excursion. Check its
section at z = 3/8. Removed the stale archive version in the
fixture description and verified supporting line rejection and
record limits. Corrected the description of the polynomial graph
y = −x², a parabola, and checked the trimmed volume 112/15.

- Whole-file SHA-256 `crates/hyperbrep/src/topology/query.rs` `a53921d416e9ad496ecb651f6f3440584f2c853695d3a3473f937a2041e8a872`
- Whole-file SHA-256 `crates/hyperbrep/tests/selected_topology.rs` `e7a9c16b0582d01067c64edcab1d28c05b25f873474c238d605269dfa0aaae8a`
- Whole-file SHA-256 `crates/hyperbrep/tests/monotone_sweeps.rs` `aa315ce830e464dfd6765840d3cf4c58825d1738680f394d807b262888b1acfb`
- Whole-file SHA-256 `crates/hyperbrep/src/ownership/references.rs` `15fee33462b67e8933b6928ef290cac664fe0402c559a6fbbd485e7b45ddd279`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/sweep_progress.rs` `bda917d1363f469c7dc39663d37aa16e347acdb9ee832ffd5a4042357b9b150f`
- Whole-file SHA-256 `crates/hyperbrep/src/reservation.rs` `a3063a81f9e73e962240d846b38526b2118722a836b0d115d1e29ae4ae359b1e`
- Whole-file SHA-256 `crates/hyperbrep/src/reservation/buffer.rs` `d224410372edc713bf79a69682467a9d9694d5120333ffe04c568ce317f74fb0`
- Whole-file SHA-256 `crates/hyperbrep/src/construction/tests/publication/sweep.rs` `904a1a6ae3234912fa8ea3337bbb42407867f9fba53a6d27b6ab54cf5e3d688a`
- Whole-file SHA-256 `crates/hyperbrep/src/topology/validation/tensor_graph.rs` `8b08f73ecd00fed45baa1269f79da1696cb89209afaf6d83f7be6399797a4252`
- Whole-file SHA-256 `crates/hyperbrep/benches/selected_topology.rs` `bf4affb39f5971cbfe60f483995d664708d9972b1d7910d10121630d4f510ff7`
- Whole-file SHA-256 `crates/hyperbrep/benches/closed_edges.rs` `281157694eac87dce8d3159a275ebc1d75cb8a2299a2c9da9c67bf03af2fe572`
- Whole-file SHA-256 `crates/hyperbrep/benches/seam_cuts.rs` `bc075a4e32629d199d7519a0469260544ea6d689f846885fb5ee2bdc39ac33f1`
- Whole-file SHA-256 `crates/hyperbrep/tests/selected_procedural_profiles.rs` `d2021add14abd700edd1f20c84fc3255a929a0f86ac557a21d1d4b4d1130119d`
- Whole-file SHA-256 `crates/hyperbrep/tests/stationary_straight_sweeps.rs` `9b998f637771ec53d6861430913e4ed7a2561ecb3ae4eaf4f782aab2512652ca`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/stationary_straight_sweeps.rs` `bfb2cc8e69d83a517071a4c3e65e8ff28bf179297d19bbfcb26fa8112e82cd58`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/selected_procedural_profiles.rs` `8158fc4a6146f694b58734b5193a5fda8c13da35c9e5b429deb4860f16221318`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/archive_graph.rs` `00caf175dc6b2730ee5d0cab4314c3a67f4ce8ba0bd4881a44854b0598e1ce6f`
- Whole-file SHA-256 `crates/hyperbrep/tests/supporting_line_archive.rs` `530c1eac114e35057c6a7b320987d9e2b932896b74c51ab33190a38ad5e5aca3`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/supporting_line_archive.rs` `0f5ce0b1d79815540a828a27ba43f0c70ad28823582fff44eb34a8fd932ea80a`
- Whole-file SHA-256 `crates/hyperbrep/tests/tensor_graph_solids.rs` `a2fcfd52b9f5fc15fb2b47be57c65e9160b89f65c2ed4d2b67d229465db315a2`

### Checks and limits

On x86-64 Linux, repeat each strict query twice under each of
STRICT and APPROXIMATE_512. The 12 sweep classifications matched
in location, dispatch and recorded work, saving 6,912 requested
bytes across 12 calls eliminated. Four cap controls matched.
The 12 graph queries also matched in native bytes and saved 96
requested bytes in 12 calls. See the [tradeoff record](feature-tradeoffs.md#selected-sections-and-vertical-products-30-december-2026)
for instrumented test sizes. No peak, timing or shipped size claim.

Four selected cylinder failures became completions with identical
output, 16,915 requests for 3,613,992 bytes in total and no
refinements or promotions. Exclude failures from cost comparisons.
On the represented cylinder control the native output and volume
matched. Each run made 487 certified comparisons and either 1,581
(first) or 1,249 (subsequent) rational comparisons. In two fresh
processes even the parent recorded 86 and 71 retained differences
for the same second query. Full dispatch and cost equivalence for
this control remain unverified.

The primary stable runs passed 335 default and 369 all-feature
checks, including nine doctests each and 23 downstream IO tests
in the latter. Nightly passed 337 checks. Additional runs covered
stationary paths, supporting lines and polynomial trims. WASI
Preview 1 under Node passed 25 checks plus seven stationary checks.
Counts overlap. Ran three benchmark targets in the test profile.
Formatting and Hyperbrep all-target all-feature Clippy passed.
Full CI was waived.

Public and private Rustdoc passed with warnings denied for default
and all features. Checked links, fields, derived methods and twelve
rendered pages. Nightly expansion matched 827 library and 159
integration tests. Of 105,662 parsed declarations, 103,772 had
literal docs, 1,887 used inner module docs and three included READMEs.
All 1,303 block-local declarations and 115 integration review digests
matched. Verified the capability increment and reapplied the eleven
candidate files against the parent.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-query-20261230` at
`8429fd619b1a5f14ea6390eaf17878a5f6e5aae4` retains
`docs/evidence/2026-12-30-query` (144 files, 648,465 bytes,
digest `3eccecd2a8505e1038ccf04ba6d672a088d232998aad1f4ec3b728cd222ff5b3`).

## Confirmed native replay and range traces (30 December 2026)

Reviewed Hyperbrep's replay workers, native tensor range adapter and
consumers, and Hypercurve's rational Bézier range adapter and consumers
against P4–P6, P8–P10, P15, P17–P20, P26–P27, P30 and P35–P38 on
`8bbd26d078cb668568e65c0fc80f9aae1df53129`. Changes affect test
authority, examples, benchmarks and documentation. The library
algorithms and arithmetic dispatch order are unchanged.

### Cold receivers

On the parent, seven deliberately unmatched exact test filters in
four integration targets left all six parent tests green. The Linux
address space test also passed with no worker. Require a successful
exit and exactly one matching confirmation after validation. Identify
archives separately even when they use the same test. All eight
omissions now fail. Tests also cover wrong and duplicate confirmations
and a failing worker that already printed the expected line.

Use standard input for produced models. Check replay and canonical
serialization separately from the mathematical witnesses. These include
the selected quintic parameter mapped by (t⁴, t⁶, t²) to the edge
parameter t², both face uses of an inverse split, a further affine
split, and the mixed parameter set [0, 1/3] ∪ {1} with reversal.
For nonlinear caps, check the selected quartic 4y⁴ + 68y² − 31 = 0,
material at |y| = 3/4 and a transverse recut recovering the unit-volume
lower box. Both differences must be empty. Union the empty self-difference
with the recovered box. The Linux chordal test checks typed
refusal under its 256 MiB limit and an eight-triangle retry.

### Arithmetic witnesses

Rebuilt the original surface fixtures at `e5c4e01f9` and reproduced
them at `0583a4302`. The next commit `e4e202d3a` shares the owner
of one half for 1 − 1/2. It reproduces the parent's four complete
snapshots and fails the old pin. For each revision and build in the
archive, compare six fresh processes per cold or warm history and
per baseline, preparation, post-conversion exhaustion or cancellation.
Each worker exercises both policies. Serial libtest also hid the first
policy behind its progress prefix. Print a separate line and run the
worker serially. Require both complete rows.

The certified point and partials are (1/2, 1, 1/4), (1, 0, 1/2)
and (0, 2, 1/2). Across word operations and retained results the
fixture uses nine sums, two differences and six products. Eight exact
rational comparisons remain. Temporary counts in strict and approximate
policy order went from 103/100 to 95/90 cold and 94/93 to 85/83 warm.
The first policy observes one fewer first use after preparation or
late exhaustion. The four exact snapshots retain this distinction.
The final capture matches the parent byte for byte.

On the same adjacent revisions, the degree-257 curve at t = 1/2
used 2,569 then 2,568 temporaries under both policies. Retained
products went from four to five, word products from two to one and
cached small dyadic results from three to two. All other trace fields
matched. Pin those paths, 256 reductions and 751 GCDs. Require the
certified point (1/2, 2⁻²⁵⁷) and identical complete traces before
and after preparation. Serial replay now requires a unique proof
line from each process.

### Range consumers

The examples and their integration tests share each binary's entry
point. Verify all coordinates and partials on the sixteen surface
cells. Check projection refusal at zero through nine work units
and exact consumption at ten. The curve example checks four cells.
The curve benchmark printed six timings at zero iterations and
accepted zero samples. Reject both before warmup and check the full
sixteen reports before comparing pairs. The regression script
exercises both failures and a six-row positive control.

Hypercurve checks a structural limit of 15n + 3 entries for n
homogeneous controls. The check reserves no vector capacity. The
uncached input columns and graph definition still use infallible
vector operations. There is no total heap bound or general typed
allocation guarantee here.

- Whole-file SHA-256 `crates/hyperbrep/tests/tensor_graph_solids.rs` `812f94b988c5d389bfa5a61a29291f0d05df3b1024bc05e28aeed3957950222e`
- Whole-file SHA-256 `crates/hyperbrep/tests/tensor_image_selected_locations.rs` `6acc1cafe69c56a35c6b8dddd0e1358b05b565667dc116499379d7d458bd4ed7`
- Whole-file SHA-256 `crates/hyperbrep/tests/tensor_face_splits.rs` `1d125e3b2b20b1131d2690da038e5fa6af53c05e9d82c20a035fe66f5c4785b9`
- Whole-file SHA-256 `crates/hyperbrep/tests/spatial_parameter_components.rs` `0a8b7d772a70307569b57bf3758273fd349289d99cdb056c86ec537c0e66f942`
- Whole-file SHA-256 `crates/hyperbrep/tests/ownership.rs` `4e1ceed3db2e5d110612c40bcacdf2d4a24788c03931c2fefa88e7cc0c56808c`
- Whole-file SHA-256 `crates/hyperbrep/tests/plane_tensor_sections.rs` `f0ae8f4e55722e0026280deafd91daffffcf8b5be82019caa8bd55034a94fbb3`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/model_replay.rs` `7f43530a4a12f1fe6f784e33a3986e6634b124a489f836bbfb416faf60a9d80b`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/child_receipt.rs` `c5ee2b465bdb4da9bab0ff5a3516a788bfb0ba5d2093aeb0da63ccaf55b1ea01`
- Whole-file SHA-256 `crates/hyperbrep/tests/support/native_model.rs` `743ebdde9fbf3ecdfd04c58268e1241bb0d1ec5217b3cb4034888f4a6a93dfff`
- Whole-file SHA-256 `crates/hyperbrep/tests/empty_plane_sections.rs` `8bba2ecf7c79d75f73502bb02196ffac49147323c4b0169d693a26fee8252391`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/interval_ranges.rs` `f35aa4baca9b87e105253357ee1f7849245f8216d26afc54fa47ab806c27a9ef`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/interval_ranges/tests.rs` `41dc60401b3909eb9f758a5db7ce928e7a0d5d5e06c4291c56e6e3d6794832a0`
- Whole-file SHA-256 `crates/hyperbrep/tests/interval_ranges.rs` `98cdc671064ffebe53df7c44c5f4c54fb0503999ffc6cf4f6820f2806dc26b39`
- Whole-file SHA-256 `crates/hyperbrep/examples/surface_ranges.rs` `071fc87315c30638cef4547df6fd06a0cccb099f0c551af96fc318fd9ccab819`
- Whole-file SHA-256 `crates/hyperbrep/tests/surface_ranges_example.rs` `9de0790d52afc83c5fd1248ce8813e36434fdb6f13f3ec0da0d976dacbc6e44c`
- Whole-file SHA-256 `crates/hyperbrep/benches/support/surface_ranges.rs` `8c1cab3f47826c386741f88206983a075ac5a618312b0374ce9da469f25d673d`
- Whole-file SHA-256 `crates/hyperbrep/benches/surface_ranges.rs` `52deb195360e3de95e64c9206251e7ca4a00af227e07f297289fff5acbc4f1d8`
- Whole-file SHA-256 `crates/hypercurve/src/interval_ranges.rs` `58f3729fef70e345da478b4851914bbbd164654e5fa28f0b44c7ec3f6f536e2f`
- Whole-file SHA-256 `crates/hypercurve/src/interval_ranges/tests.rs` `4dcd92a80675625f50b1605ff93d8c8a9ea1e9ca1491d1153fca6980db43ae85`
- Whole-file SHA-256 `crates/hypercurve/examples/interval_ranges.rs` `a77e4b78126cc030b3c26e8576e5b922561d99ff84fb5ab15aba88e0b24f1f99`
- Whole-file SHA-256 `crates/hypercurve/tests/interval_ranges_example.rs` `49dcd72a9f1344a68c49992287c2ef4801a9e0d8ad289ffc15f78f2114e08709`
- Whole-file SHA-256 `crates/hypercurve/benches/interval_ranges.rs` `05f15f76b294b90137bbdda703c660031c3b91bf8f8a0bb423aa9423de4aee4f`

### Checks and limits

On x86-64 Linux, Hyperbrep passed 220 stable all-feature checks
and three separate nonlinear tests, 77 default checks and 85 nightly
integration checks. The final trace runs each passed eight checks.
The surface range and example integrations passed 13 checks on each
native toolchain. Hypercurve passed all 13 range tests and its
example on both. Repeated the downstream range checks. WASI Preview 1
under Node passed twelve surface checks and the curve example.
The threaded surface case ran natively. Counts overlap. Ran both
benchmarks in the test profile, including the six cold surface
variants. No timing or memory improvement claimed.

Both crates passed all-target all-feature Clippy and warnings-denied
public and private all-feature Rustdoc. Also checked Hyperbrep default
docs. Checked links in the libraries, examples, benchmarks and selected
integrations. Nightly expansion matched 827 Hyperbrep library tests
and 125 integration tests. Hypercurve matched
3,913 library tests and one integration test.
Formatting, review digests for 115 files and patch replay passed.
Of 105,675 parsed declarations, 103,775 had literal docs, 1,897
used inner module docs and three included READMEs. All 1,299
block-local declarations had docs. The 22 whole-file records above
include six revisits. Full CI was waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-tensor-replay-20261230` at
`9e8401607016c0d5a059f74a4243d5efe86ede77` retains
`docs/evidence/2026-12-30-tensor-replay` (197 files, 815,967 bytes,
digest `11373ba1838ea11ec8a8903faab760d299a592a95e92597972d1c309de758b30`).

## Curve storage and replay (30 December 2026)

### Range preparation and line strokes

Hypercurve owns conversion, graph assembly and line boundary staging.
Under P4, P6, P8–P10, P15, P17–P20, P26–P27, P30 and P35–P38,
the regressions force a reservation failure before publication and
retry on the same geometry. Two range tests and one line test missed
the injected reservation on the previous implementations.

- Range preparation borrows an existing native power basis. A cold
  query uses the same fallible conversion without populating the
  native cache. Refusal of an input column or power row retains the
  projection's storage reason. A refused definition vector reports
  `Source(CurveError::StorageUnavailable)`. Three Horner chains use
  at most `3(3n - 2)` nodes for n controls. One parameter and two
  divisions bring the reservation to `9n - 3` nodes, plus one symbol
  and two output indices. The `15n + 3` entry preflight and graph
  charges remain in force.
- The quadratic reuses each input row. The cubic checks all six rows.
  The graph cases cover warm and cold cache identity, output indices
  and exact midpoint coordinates and tangents. Cancelling at the last
  input or after graph reservations prevents publication. Retry
  recovers the coordinate and derivative ranges on the unit interval.
  This covers adapter vectors only. Scalar payloads, solver validation
  and differentiation still need independent storage analysis.
- For a positive-width line, four oriented edges and one contour
  now use checked storage. Refusal identifies the line offset.
  The right side runs forward and the left side backward. Only the
  existing butt rectangle can take the direct topology proof.
  Square caps follow the general path. Under STRICT and APPROXIMATE_512
  both refusals retry on a length-five segment with unit half-width.
  The single loop encloses area 10 with butt caps and 10 + π with
  round caps. Native replay of the diagonal also checks an empty
  path and wire inventory, stable bytes and the reversed operand.

### Replay evidence

The parent accepted a prefixed boundary confirmation and two copies
of a native SVG confirmation. An inherited rotation index alone
also restricted both policy runs to case 1. The shared test
launcher now requires successful exit and exactly one complete
`verified ` line matching the expected receiver. Real subprocesses
exercise an unmatched filter, wrong name, suffix match, duplicate,
conflict, failure after printing and success. Ordinary SVG ingress
also checks libtest's one passing test. The receiver requires both
document and index for a selected rotation. The unselected run
confirmed cases 0 through 4 twice each.

The boundary test sends the source on stdin. The receiver checks
`y² = 4` on the square from −2 to 2 on each axis, both components,
one complete transverse contact per component at x = 0 and the
restriction from the unit root of `t⁵ + t² + 5t − 5` to 1.
All 24 callers of the old SVG support module use the shared replay
module directly. The change left the public signatures intact.

### Cost on x86-64 Linux

Across both policies, the 12 warmed range queries retained identical
certification, remaining graph work and dispatch traces. The 192
cell records matched for parameters, coordinates and tangents.
These are savings per shared preparation and sixteen cells, measured
with the Rust global allocator. Independent preparation saved sixteen
times each entry. The residual after dropping reports was unchanged.

| Source | Fewer requests | Fewer requested bytes | Lower peak live bytes | Fewer live bytes with reports |
| --- | ---: | ---: | ---: | ---: |
| (2t, t²) | 4 | 1,792 | 400 | 400 |
| (t, 1)/(1 + t) | 3 | 688 | 64 | 64 |
| (t, t⁸) | 6 | 8,416 | 2,416 | 2,416 |

For 12 line workloads across three directions, two caps and both
policies, area, native bytes, empty XOR after import, certification,
traces and all five allocation counters matched. The measurements
exclude setup, stack, allocator overhead and foreign allocations.
Discarded the first timing comparison because both executables
had the same digest. Separate build directories gave distinct
executables. Across six workloads, debug median times rose by
0.4–0.9% (12 samples per revision, four queries each, shared host).
No speed or shipped-size conclusion follows. See the
[development sizes](feature-tradeoffs.md#curve-storage-and-replay-30-december-2026).

### Reviewed files

The 20 versions below cover 8,888 lines. Eleven replace prior
records at the same path, including eight reconciled against
previously reviewed caller digests and the exact migration diff.
The removed SVG helper loses one current match. Other caller edits
and the power basis change in `rational_bezier_general.rs` receive
only partial review.

- Whole-file SHA-256 `crates/hypercurve/tests/rational_point_images.rs` `06fe9de4829fb54d953215564176ad3c3eeed11f2f44751c9a13bef9fb269e74`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_parallel_replay.rs` `3b37e9ad41a0ca5727b475ea7b96da94b490f7aab0bb98a22df12c7c8723db5f`
- Whole-file SHA-256 `crates/hypercurve/tests/zero_chord_displacements.rs` `c643eb6bceea08d89f8843f6a0867b475498484d00a98cdd5fa620a30bf4b965`
- Whole-file SHA-256 `crates/hypercurve/tests/selected_chord_displacements.rs` `9ac44321cdc0df4d0813a7b5a333600a829a34213b66add0d04f192a1469b650`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_chord_replay.rs` `4dbe7495d65f00ec9de3bbb50c7f92224bde27204374c90d79f2f0840547d59c`
- Whole-file SHA-256 `crates/hypercurve/tests/rational_query_guards.rs` `5078b248550dff39bd7fcd5a8bfb4ff3fc2abd0f3be72b615f852857db2a6d03`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_multiplicities.rs` `1fe86ee457915eaf3f7265323b03c075c03589236f26cd3ef987ada5e96dff58`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_circle_replay.rs` `79c57f3de378c06ae20a5b797b78a87cad1f51a6204ba560b275a77965b55c21`
- Whole-file SHA-256 `crates/hypercurve/tests/polynomial_boundary_components.rs` `9e3bdd7c12ab861363ddefd8b220997c10179da4fefed00ebcfccb3d62ed041a`
- Whole-file SHA-256 `crates/hypercurve/tests/support/replay.rs` `fca2fd2914d24f11f0de2a841560bdc8ec7d6962748d876a5c70472f66f922f8`
- Whole-file SHA-256 `crates/hypercurve/tests/support/child.rs` `02a6617ede2b90d2c5dc958899c94ea3e50a3d82df3008c06cd7590e2106b6f5`
- Whole-file SHA-256 `crates/hypercurve/tests/replay_receipts.rs` `3866a1b133f529906261f4e877f20c435d1402b28bcc4f05df175242e44538ea`
- Whole-file SHA-256 `crates/hypercurve/tests/support/svg_ingress.rs` `6bbdf16a6275d6d883b8e4a8bf0fc6a599b73731f5f09d5c6dd8349114812ca8`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_decimal_ingress.rs` `dfd97ea41132483537149a2eba78201da3a812eb87f9d6c1e7899586e443f187`
- Whole-file SHA-256 `crates/hypercurve/tests/svg_paint_ingress.rs` `da661a40204587f1e5f78bd25859f786af5681547cacefecaec67df242a0c108`
- Whole-file SHA-256 `crates/hypercurve/src/interval_ranges.rs` `2145db215727f394e97523710122ebc12b2aad1a45f2be448250e891f4ba5b03`
- Whole-file SHA-256 `crates/hypercurve/src/interval_ranges/tests.rs` `11684713952dc5e046f917320b27abf3c00f9a25e71b96878787d99797691c2d`
- Whole-file SHA-256 `crates/hypercurve/tests/native_linear_stroke.rs` `d7ce0c83b0ec2b8bfd3a19733ca3a563f8e000c419827bc651cf6d8dcd15cd72`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_region/linear_stroke.rs` `13ebc7ecf670d09c8c5a3ce187c0fd462992051fde8a633e43811e7a0a5418a6`
- Whole-file SHA-256 `crates/hypercurve/tests/native_linear_stroke_contracts.rs` `ff16346c9e4beec291597406c323fc1e2edf3b960978ff4c0273d37aec4b00c9`

### Checks and limits

Hypercurve passed 34 focused stable all-feature checks, 22 default
checks and 33 nightly checks. Hyperbrep passed 18 downstream checks.
The five boundary, receipt and SVG integration targets passed 46
checks on stable and nightly. The WASI Preview 1 runs passed 12 range,
example and boundary checks, 16 storage and line checks and 38 SVG
checks using Node's experimental runner. Fresh subprocesses require
a native host. Selections overlap.

The final release run passed all 46 selected receiver cases in 28
targets, including generated NURBS trims and both fillet policies.
The four release stroke, boundary and decimal suites passed 37
checks and the parallel suite passed 13. Two earlier broad debug runs
were stopped after edits. After the release passes, the superseded
stable and nightly debug selections were stopped with three NURBS
cases and the parallel family case still pending per toolchain.
Those partial runs are excluded.

All-feature Clippy for all Hypercurve targets, formatting and the
range benchmark smoke test passed. The paired Rustdoc guard rejected
a stale output directory. A fresh warnings-denied public and private
build checked 3,451 fields, 671 public and 2,315 private derived
methods, and links on 603 public and 4,194 private pages.
Default and interval-ranges builds also passed public and private
checks, including 3,317 and 3,326 fields respectively.
Nightly expansion matched 3,917 library tests and 389 integration
tests in 29 targets, counting the line target once.
Of 105,691 parsed declarations, 103,787 had literal docs, 1,901
used inner module docs and three included READMEs. All 1,297
block-local declarations, 115 review digests and patch replay passed.
Full CI was waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-curve-storage-20261230` at
`0d7a7746c90fbe9d41687e54e47f4f13939a6c55` retains
`docs/evidence/2026-12-30-curve-storage` (137 files, 447,210 bytes,
digest `2efdb440a2c204b5d2c14a55b34c9ed9c735e9580f6554ec6b40e169230b0c2f`).

## Expression graph validation (30 December 2026)

### Contract and regressions

Hypersolve owns flat definitions, ordered binding and derivative
columns. P4–P6, P8–P10, P17–P20, P26–P27, P30 and P35–P38
apply to validation, replay and consumption. The parent could publish
a program after cancellation during its last allocation. Its ordered
maps, growing vectors and shared owners also had infallible allocation
paths. The failing publication case is retained in the allocator
sweep, including the empty definition.

- Validate each binding in input order. Scan up to two slots
  directly. For larger lists a fallible hash table answers lookups. No iteration order determines a slot or diagnostic.
  Requested Jacobian columns still charge a complete source binding
  scan per distinct identifier. Check duplicate and unbound errors
  at exact work boundaries.
- A single reference-counted allocation stores the consumed definition
  and a slot for each node. The unpublished owner is unique while
  validation writes those indices. A charge precedes every slot write,
  so an insufficient remaining work count cannot overrun a short
  allocation. Poll again before returning the owner. Source clones
  share it, including names, unreachable nodes and output multiplicity.
- Tree import, point and dyadic traversal reserve stack growth before
  scheduling children. Push right before left to evaluate left first.
  Keep per-edge and per-root use counts so the last use moves a value.
  Flat graph rows, labels, derivative imports and owners propagate
  `ExpressionError::StorageUnavailable`. The curve and surface adapters
  preserve that cause. Configured work, entry limits and cancellation
  remain separate. See the [migration](../MIGRATIONS.md#handle-expression-graph-storage-refusal-2026-12-30).
- Withhold each allocation, then separately cancel at each ordinal,
  for empty and named graphs, a growing addition tree, repeated
  outputs, reordered partials, no columns, a nonempty dyadic zero box
  and an empty product. Verify retry with exact values and guards.
  The sweeps isolate graph allocation. The fixed local derivative
  templates still build boxed expressions. Scalar payloads, interval
  arithmetic and other adapters have their own limits.

### Dispatch and replay

The parent failed the frozen Jacobian trace. Rebuilt `8d07a1ff8`,
which passed its original fixture. Its graph and Jacobian modules,
compiled with the current expression and scalar dependencies, reproduced
the parent's current trace. The differences from November are confined
to rational dispatch and temporary rational counts. The full fixture
now requires the parent trace exactly, including 55 paths for STRICT
and 48 for APPROXIMATE_512. No exclusions or ranges were added.
Repeated original, parent, control and final processes preserved both
21,307-byte rows of source, derivative graph, values and certainty
receipts. Each policy used 2,691 graph units. Both candidate traces
matched the parent byte for byte.

WASI Preview 1 refused both native 128 KiB thread requests. Keep
the original conformance diagnostics and native worker tests. The
same test bodies now run directly as well. Verified both direct cases
with the guest stack pointer initially at 131,072 bytes, including
20,000 negations, 128 shared squarings, output values, derivative
size limits and iterative input cleanup. Four all-feature suites
passed 35 direct WASI checks. Two native worker cases matched their
guest capability failures. Three native parents received five matching
records from four fresh WASI calls.

### Measured costs

On x86-64 Linux the four Horner degrees 1, 8, 32 and 128 evaluate
to degree + 1 at one, with derivative degree × (degree + 1) / 2.
An early version increased peak storage while retaining import stacks
during validation. The retained version releases them first and fills
the shared slots directly. The debug degree-128 measurements below
compare completed operations with the parent. The allocator counts
successful requests including resizes at the full new size, excluding
stack, initialization, allocator overhead and foreign memory.

| Operation | Fewer requests | Fewer requested bytes | Lower peak live bytes | Fewer live bytes with output |
| --- | ---: | ---: | ---: | ---: |
| Compile | 12 | 32,888 | 8,424 | 24 |
| Replay including definition clone | 11 | 32,872 | 16,552 | 24 |
| Evaluate | 2 | 24 | 0 | 0 |
| Build Jacobian | 1,546 | 115,696 | 12,528 | 48 |

All 16 measurements returned to the starting live byte count after
drop. Across six alternating process pairs the instrumented
debug median time ratios ranged from 0.758 to 1.190. Optimized
ratios ranged from 0.559 to 1.123. At degree 128, compilation
took 12.3% longer and evaluation took 2.1% longer. Replay took
9.6% less time and Jacobian construction took 14.7% less.
An earlier version used a hash table even for unary and binary
templates. Its optimized compilation ratio was 1.265 at degree
128. Timings include instrumentation and destruction on a shared
host. These measurements give no general speed guarantee.
See the [development sizes](feature-tradeoffs.md#expression-graph-validation-30-december-2026).

### Reviewed files

The 18 records cover 6,792 lines including six revisits. Confirmed
earlier digests and checked the exact accessor replacements in the
two Taylor modules, the documentation-only curve change and the
formatted deep fixture bodies against their original closures.
The parent allocator harness received only a module registration
and has no new whole-file record.

- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `b92f01b0a4c5de262e215990b95543084dc3b573a6b8b96801f8720b2941016e`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/jacobian.rs` `d298b3c226ac0d3b5ad2edfcd23b0d589863b0a3cdad870228cd1195021dbab4`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/dyadic.rs` `26e4db37a7659fb62bd69610b2e582d3dd9c29915be3033028ddcc624db248ff`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/dyadic/regularity.rs` `0f198233f07f13ccaf813f409c141810ca2a486f7d26b2eeb0847c5986889671`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/expressions.rs` `8c9a3a508ecfd7f7d3bf24899a296e6f54c3b992bc6b9c5de954cf6abbfaacbe`
- Whole-file SHA-256 `crates/hypersolve/tests/support/jacobian_trace.rs` `b98c523b9c34a9b1d362d0c9f97f14839454a02080f15a45f93f74962bb28025`
- Whole-file SHA-256 `crates/hypersolve/tests/program_jacobian_trace.rs` `7cc86b5237116b5a3b0b796cf22b7bd03b18f3a4cf8e202c4d961380034c5083`
- Whole-file SHA-256 `crates/hypersolve/examples/owned_program.rs` `f13404808628fb68860d3ca2359aa560c5eab2b8cc6aec61cb20a156ab041e30`
- Whole-file SHA-256 `crates/hypersolve/examples/enclosed_program.rs` `d5eb1c1efa334fe11fd14e837a43db95462b5b0cf000e9432f79e95428cd29a8`
- Whole-file SHA-256 `crates/hypersolve/benches/expression_program.rs` `7a4156cc6f4997e9550e1e6388e28ea6e40834d085f9528a3f96b73a825df200`
- Whole-file SHA-256 `crates/hypercurve/src/interval_ranges.rs` `250e2c3ec22b6ee023b74cc63ed59d8373602328a10bfb3b53cce5014ac4b609`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial.rs` `abb77b915511b8b275768b9fd9fe3253c22e16a55b0822a16d3836b910b290bc`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/recurrence.rs` `c6ffa5336432a5b4995aceefef3265fe5d525b60b20a7e2aafd11d4977f51691`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/composition.rs` `1af75c008e2c0c79f3ec6ae72be21f10fb00038ad0484f6ffe00b8eb74a6a1ce`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/proposal.rs` `cd479c2eb4ca18e396179df412c366f72069a75126b10c918598adc7cc0df001`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/coordinates.rs` `d268074d427c22cd22ccf61838dada6369e14908a4d33911a95929956686c948`
- Whole-file SHA-256 `crates/hypersolve/tests/expression_program.rs` `85fc52c5e8ce38ac3c5bc4761468c17f48d255f3cf209988102bf5d7f6a486c6`
- Whole-file SHA-256 `crates/hypersolve/tests/program_jacobian.rs` `384538592e61d16baadd808e4567dc72e7fd970323eb8e0f4de970d98f568339`

### Checks and limits

Hypersolve passed 186 all-feature integration checks on stable
and nightly, including six allocation tests. The final release
selections passed 46 checks. Both oscillator examples and all
12 benchmark smoke cases passed. The interval-program WASI
selection included the six allocation tests.
With expression-program alone, 23 stable checks passed. Downstream
checks passed in Hypercurve (17), Hyperbrep (18) and Hypersdf (35).

All-feature Hypersolve Clippy for all targets, Hypercurve library
Clippy, formatting and seven conformance reader tests passed.
Public and private warnings-denied Rustdoc checked 2,307 Hypersolve
fields and 3,451 Hypercurve fields. Derived methods and links passed
on 1,098 public and 2,446 private solver pages and 603 public and
4,194 private curve pages. With expression-program alone, checked
2,103 fields and links on 1,029 public and 2,315 private pages.
Nightly expansion matched 747 solver library tests and 528 integration
registrations across 23 targets. Of 105,708 parsed declarations,
103,804 had literal docs, 1,901 used inner module docs and three
included READMEs. All 1,297 block-local declarations, 115 integration
digests and patch replay passed. Full CI was waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matches the archived 20 serial issue IDs, 40 failing checks, four
controls and the R7 split of three failures and five passes. No new
CORE observation or fresh upstream run.

Local evidence branch `rustdoc-graph-validation-20261230` at
`ad526dfc8de7354820c3bdadba1a63779ba39fb4` retains
`docs/evidence/2026-12-30-graph-validation` (165 files, 1,125,399 bytes,
digest `d9899998ac122653fdd67717ca76bb59d416d4e50b24d10032473f36d239a13e`).

## Expression composition and coordinate storage (30 December 2026)

### Failure and scope

Hypersolve owns variable substitution, the transformed node maps,
coordinate evidence and the finite primitive schedule. P4–P6,
P8–P10, P17–P20, P26–P27, P30 and P35–P37 apply. On
`bb1c11f68`, rejecting the first allocation aborted six separate
processes. These included composition, affine parameter change,
primitive preparation, chart admission, transition and QR. All six
now run in the [allocator tests](../../crates/hypersolve/tests/tensor_sign_storage/adapters.rs).
Each counts its allocations, refuses each one, requests cancellation
at each one separately and checks a successful retry against exact
expectations. Proposal estimation also has its own sweep. The nested
errors must expose the graph diagnostic through `source()`.

The QR test initializes the scalar reciprocal before the sweep.
An observation run measured 41 requests on the first call and 38
on subsequent calls. Priming only the square root still gave 41.
Priming the reciprocal removed the first-use difference. The test
uses a fresh source and chart with small integers and counts requests
dynamically. No graph allocation is exempted. Scalar payloads,
arithmetic and predicate internals, primitive projections and boxed
derivative rules have separate allocation behavior.

### Preserved behavior

- Reuse validated binding slots in caller order. The short search
  and hash lookup agree on variable order. Copy each diagnostic name
  fallibly. For a remapped operation use the already generated operand
  indices. Keep the entire inner guard prefix even if an outer input
  is repeated or ignored. Carry the parameter change or chart with
  its immutable node correspondence.
- Reuse column storage for exact product sums. Preserve row and
  column order for inverse checks, positive QR norms and reconstruction.
  The strict inverse proof still covers each entry of the product.
  Keep the original chart pair in a transition. Retain separate
  failures for an incompatible source, bad inverse, undecided sign,
  exhaustion, cancellation and [storage refusal](../MIGRATIONS.md#handle-expression-graph-storage-refusal-2026-12-30).
- Reserve the primitive traversal stack before scheduling both
  children. Visit left first, evaluate shared nodes once and keep
  unreachable guards dormant. Estimates establish no exact claim.
  Release traversal storage before sharing the schedule.
- The [two-policy regression](../../crates/hypersolve/tests/program_adapter_trace.rs)
  covers a translated shear, rotated frame, transport, input change,
  composition, primitive estimates and exact signs. At (2,3) the
  transformed field gives (4,4), the composed outputs (26,10)
  and the transported point (26/5,−18/5). Two fresh processes per
  version matched the parent's two 13,416-byte records of definitions,
  values and receipts. Each policy spent 1,318 graph units. The
  fixture requires every count on 33 STRICT and 28 APPROXIMATE_512
  dispatch paths. An intermediate initializer constructed a zero
  per row, adding one zero and one temporary rational per policy.
  Restored one construction per matrix. The test runs in a separate
  binary to isolate shared rational state.

### Cost and boundaries

On x86-64 Linux, optimized paired probes used sparse, descending
named bindings with two occurrences per output. Widths 1, 4, 16
and 128 covered reversed composition, affine substitution, primitive
preparation, evaluation and preparation with only one reachable
variable out of 21 times the width. The first three widths also
covered exact identity charts, QR and transitions. Checked completed
values and proof counts before measuring. Each of 29 cases gave
identical allocation counts in two runs per version. All returned
to their starting live bytes on drop. None increased requests,
requested bytes, peak or retained live bytes in the final comparison.
The first implementation increased some peaks. Releasing traversal
and column storage earlier, packing the node map with the chart
and changing initial reservations removed those increases.

| Operation | Width | Fewer requests | Fewer requested bytes | Lower peak live bytes | Fewer retained bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Compose | 128 | 16 | 33,568 | 1,024 | 0 |
| Affine parameter change | 128 | 14 | 6,200 | 1,024 | 24 |
| Prepare estimates | 128 | 254 | 10,168 | 16 | 8 |
| Estimate | 128 | 0 | 0 | 0 | 0 |
| Admit coordinates | 16 | 273 | 197,888 | 1,400 | 16 |
| QR | 16 | 528 | 393,760 | 296 | 48 |
| Transition | 16 | 257 | 195,992 | 768 | 56 |

Six alternating process pairs on one CPU gave median time ratios
of 0.312–1.222. Inlining the reservation and copy helpers reduced
the observed width-128 composition ratio from 1.179 to 1.093.
At that width, affine substitution and estimation took 22.2% and
15.3% longer. Timings include instrumentation and destruction.
Allocation traffic counts each resize at its new size and excludes
stack, allocator overhead and setup. Chart and QR inputs include
their request copies. These are shared-host development measurements.
See [development sizes](feature-tradeoffs.md#expression-composition-and-coordinate-storage-30-december-2026).

Hyperdynamics retains the original chart errors and strict proofs.
Its state copies, shared field owners and enclosure rows still have
infallible allocations. The graph change does not cover those calls.

### Review records

The 18 Rust files cover 5,131 lines. Six revisit previous versions.
Rechecked the Jacobian copy site and allocator registration against
the previously reviewed files. The other records include chart
construction and transport, mathematical controls, proposal limits,
the test harness additions and the new dispatch fixture driver.

- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `3547024767f727f107e588fb552068b45620f488bf5ccdf943b1b4d4fb4bc2af`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/affine.rs` `bd7ca67a22f520eb7eb59575800bcfeef3cba62d519fac33a5991aca9641728b`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/composition.rs` `045538630c32b1f039b8634a74b5aded208353b3d33db7478c8d88bd0f9edebe`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/coordinates.rs` `bc4e96030d3bdb940963b27c78883b5ec73727e27a1065400c3d76ee0acaf464`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/coordinates/qr.rs` `c244c1ad2ff8d53e3193d2e7d3c16a12d5ee20af1b1cc1d3e7b785109d291e8e`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/coordinates/transition.rs` `0296e01918aac0aedaec263cb4d06b57e79ceb9edeedc4541db6ab8748ea77c1`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/proposal.rs` `dd0e3afa215ce11395dec238f097f557b6d62d8bea699971be83595562cba6b1`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/jacobian.rs` `ab68a6f5e5bb595144926dedef96646d50b4ae30b34b0794d27af3f9fd726bd2`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/expressions.rs` `a99668041dee6b41fb8d51ccbd69afc6a5ca6bb64d4330fd21eb3aee8ecb4d1a`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/adapters.rs` `1df249202be5f2b10efb36135304db1c00101fcaa0fc9be9e00c31a836de67e3`
- Whole-file SHA-256 `crates/hypersolve/tests/program_adapter_trace.rs` `0d42750ea2f58b9f4fe2ac212c3e76f267154bac0f0594d0491994341172856b`
- Whole-file SHA-256 `crates/hypersolve/tests/program_affine.rs` `0187d5354af2c6d8381e280e04e33570eb0db3b810bc1c305627df34ffa453a6`
- Whole-file SHA-256 `crates/hypersolve/tests/program_qr_coordinates.rs` `ccbaa8a73cffadf8bdc87da003fe947a800c076c14694af9794068a5363b5e73`
- Whole-file SHA-256 `crates/hypersolve/tests/program_coordinate_transition.rs` `321a9cb52f842b303d7003ba58ed8e3f45fb376dd39bb497e40c959317984923`
- Whole-file SHA-256 `crates/hypersolve/tests/program_float_proposal.rs` `64ee0521aafb69ed4bbb11de879f711a753de2532cffd15692627e5ff3050dd9`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates.rs` `c79d9262d0726f5d4205d3ebc110a07b279368244caa241d1356e74178854aee`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/qr.rs` `e5d2f3896d8edc1abb3f13a12a74375437d66e051165156ddfd46c702bb2b3db`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/transition.rs` `dda1c82d33f8990e197bb023c5a509fadfb9c1bc0d1aaeaafd284bb52a767adb`

The two fixture rows retain 26 zero constructions each, with
107 and 85 temporary rationals in the recorded policy order.
The second run reuses scalar state from the first.

- Whole-file SHA-256 `crates/hypersolve/tests/support/adapter_trace.txt` `93adf4aa0cbaa359e863456b101fbf42a9287f332a24f8c908e6fd29271481a3`

### Checks and limits

Stable and nightly each passed 193 all-feature solver integration
checks, including 12 allocator cases. Stable also passed 36 checks
over five individual feature selections. Optimized selections passed
47. WASI Preview 1 passed 34 direct and 12 allocation checks. Two
native parents verified three fresh guest invocations. Both solver
examples, 86 Hyperdynamics tests, 35 Hypersdf tests and 12 benchmark
smoke cases each in Hypersolve and Hyperdynamics passed. Formatting,
solver Clippy for all targets with all features and five focused
configurations passed. Full CI was waived.

Warnings-denied public and private Rustdoc, derived methods, fields
and links passed. The all-feature solver had 2,305 fields and
1,098 public and 2,451 private pages. The expression, coordinate,
transition, QR and proposal subset had 2,160 fields and 1,049 and
2,352 pages. Hyperdynamics had 416 fields and 140 and 198 pages.
Nightly expansion matched 747 solver library and 535 integration
test registrations across 24 integration targets. The source scan
found 103,821 literal docs among 105,725 parsed declarations. The
other 1,904 used inner module docs (1,901) or included READMEs (3).
All 1,297 block-local declarations, 115 integration digests and
the staged patch replay passed.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-expression-composition-20261230` at
`9d9dd6d1f303fd8b94f2a3a41fc655c18aee761e` retains
`docs/evidence/2026-12-30-expression-composition` (168 files, 1,048,387 bytes,
digest `26d8c279ba4ca84fedc5bf3e29e43610e9ccc51a96b38ad2ea721ca96406cc15`).

## Field and evolution storage (30 December 2026)

**Reproduction.** On `386ee3ca3` with the new integration target
alone, ten isolated cases aborted on allocation refusal. They
covered ordinary and zero-output field construction, dyadic inputs,
rational clocks, state charts, QR association, native attempt
records, physical and chart segment buffers and the RK stage table.
An invalid RK4 time also requested storage to construct its error.
The independent column-order and first-collision controls passed.
Hyperdynamics owns these adapter choices (P4–P6, P8–P10, P17–P20,
P26–P27, P30, P35–P37). No change to the differential equation,
exact arithmetic, solver regularity checks or certification policy.

**Bindings and evidence.** Validate the time slot and ordered
state IDs before regenerating the Jacobian. Short lists scan the
previous entries directly. The wider membership set reserves
before insertion and never supplies the iteration order. Every
binding costs a scan of all inputs. The validated time slot makes
the divisor positive when capping the reservation by remaining
work. Clocks and charts reuse the validated transformed graph with
the original time and state order. Private shared owners use
fallible construction. Public source identity still includes the
exact expression definition and coordinate interpretation.

Read state partials from the disjoint output slots indexed by
the solver. Move the values into rows once, with the source prefix
kept separate for Picard verification. The temporary vacated
slots cannot escape. The nonsymmetric map `(z,x,x)` checks the
repeated output, unused input and order independently. The
zero-dimensional state retains a time binding. An empty factor
remains a separate empty evaluation.

**Publication.** Reserve an attempt before invoking the verifier.
If the accepted index cannot be stored, retain the verified call
without advancing the prefix. The clock exposes only mapped
segments. A fixed chart exposes its original-coordinate boxes
only after the complete transport. RK4 keeps up to four sampled
stages. A refused bounds buffer leaves the samples and estimated
endpoint available without producing a proposal. Returning a
failure needs no separate owner. A local Clippy expectation on
`propose` documents that trade. Cloning a failure can copy its
payload. The [migration notes](../MIGRATIONS.md#handle-field-storage-refusal-2026-12-30)
describe how to read the reports.

Thread-local injection refused and cancelled each observed request
on small time-only graphs, including sparse state order, named time
and shared outputs. For later phases with unrelated scalar work,
the tests target the last matching buffer layout and verify the
precise report stage, prefix and retry. These checks use this
allocator and compiler. They do not cover all allocation sites,
scalar payloads or boxed derivative rules. Entry and work limits
do not bound heap bytes.

**Dispatch.** The original manual shear trace failed in debug
and release on the parent. The Taylor convolution negates 1/4.
A separate instrumented parent showed cold inline publication of
−1/4 and a first arithmetic observation for each sign. The warm
traversal reuses the pooled opposite, with one first observation
and 814 temporary rationals instead of 815. Extended the complete
ordered fixture for the signed pool path introduced in
`58a22b352` in `crates/hyperdynamics/tests/fixtures/flow_noise_trace.txt` and
pinned the second exact snapshot in
`crates/hyperdynamics/tests/fixtures/flow_noise_warm_trace.txt`.
The original and changed field implementations gave identical
cold traces. Both steps require certification and both traversals
recover the initial square. All three construction trace, work
and serialized source comparisons also matched byte for byte.

**Costs.** The [feature record](feature-tradeoffs.md#field-and-evolution-storage-30-december-2026)
covers the larger inline errors and development image. A warmed
counting allocator measured construction, image, Jacobian,
clock, valid RK4 proposal and invalid time at widths 0, 1, 2,
8 and 16. All 30 comparisons had nonincreasing heap requests,
requested bytes, peak live increase and retained bytes. Dropping
each result restored the prior live count. At width 16 the image
and Jacobian each saved three requests and 3,096 requested bytes.
Median Jacobian time there fell 6.9%, while construction took
2.1% longer. Six alternating release pairs ran on CPU 8 with
6,000 calls per process below width 16 and 1,200 there. Shorter
exploratory runs varied more. These are local measurements on
reversed coordinate maps, with no claims about general workload
speed, stack high-water marks or shipped artifacts.

### Review records

Read 4,189 lines across 15 files including four previously
reviewed paths. The dependency review covers the optional field
edge and its three lockfile entries only.

- Whole-file SHA-256 `crates/hyperdynamics/src/field.rs` `9c644479d3b5f8cf7947192c7c41dce3721b4219d7d030a5fc52ea1e94468adb`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/clock.rs` `a6eda47a79bdee9df042523f374ad1ceced41370d79bd7cfbea7bb21878dd718`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/proposal.rs` `1b0315ae1e8df09c0c432440993fa6f7181e45d19e315ae404a9a8a5398c85bb`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates.rs` `deb48adf1019e2228632cbce660377d34d19820984341a674136766b4985f1f1`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/qr.rs` `6053b8894642e7d31f4488e18d175f0c91f6473398023efbe0ade0562e16fc11`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/evolution.rs` `4aa336024a3a9304d6bef65a63a8fdb58fc717b6153519c75fa9398cc150416c`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/evolution.rs` `943556319dcb4bcfd3324045f901d8dfd12cbc53e8b6e95a0dc24e055d25860b`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/picard.rs` `7ad0b28b31cc6b2bcc5a02f60dc206e0247fe777697ef976204f82fcdee3e96c`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/budget_adapter.rs` `e2878b49c40b46152720fc341178be44a4cb6e08c6d9fbb11e641f3584d784da`
- Whole-file SHA-256 `crates/hyperdynamics/src/lib.rs` `ea7f2b5e8b22a5bd0dfcff1c5c8039b2905a2154f826aa04d8008ca2aeb27016`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_storage.rs` `aeee07dc554777c25b1b4ef6015c18c918304b6c35f529b6e1d092ea3f207524`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_construction_trace.rs` `3c2508c2360bb2d23ce7f6f648d04accb0992aa8489004b8768dfa1eb5fd76c9`
- Whole-file SHA-256 `crates/hyperdynamics/tests/native_evolution_trace.rs` `3059852b68b58e7b8ca656f3d61000acbf148fb8653f05eb6175a9a773ed44d8`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_trace.rs` `ee1bc3baddd9b28ee1f453e670511a7cfbfb0a00783622114e12ab89c1ae8d4a`
- Whole-file SHA-256 `crates/hyperdynamics/examples/flow_noise.rs` `f9d2da3ccb9a0bd1ed692d983c8141ed71b4a955929e0f75e3485244a5030e4a`

### Checks and limits

Stable and nightly each passed 231 all-feature integration
tests across 24 targets. Nightly matched all 231 expanded test
registrations. The library had an empty libtest list and empty
expanded entry point, checked separately because the descriptor
checker requires a nonempty suite. There were no doctests.
The examples passed 11 checks including the ten also registered
by the all-feature test command. Field-only selections passed
26 cases, including eight allocation and order checks. The
flow-noise and tracing subset passed both snapshots in one case.
Release selections passed 92 cases plus the manual trace and
43 benchmark smoke cases. All 13 storage tests passed in release,
on nightly and on WASI. WASI covered 228 direct tests and 21
fresh replay cases, with one native thread and two native platform
checks. Hyperphysics passed 11 certified-flow tests. The validated
dynamics and fuzz manifests checked. Formatting and Hyperdynamics
Clippy passed for all features and targets and six focused selections.

Warnings-denied public and private Rustdoc passed with all features
and field alone. Field and derived checks covered 415 all-feature
fields and 266 public and 300 private derived methods. Link checks
covered 140 public and 199 private pages, or 35 and 46 with field
alone. Default private Rustdoc also built. The source scan found
103,855 literal docs among 105,759 declarations. The other 1,904
used inner module docs (1,901) or included READMEs (3).
All 1,298 block-local declarations passed after documenting the
test's local state alias. All 115 integration digests and staged
patch replay passed. Full workflows waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-field-storage-20261230` at
`b22e024cb685e579e2eff4cbee7df363b24cd307` retains
`docs/evidence/2026-12-30-field-storage` (119 files, 537,614 bytes,
digest `e258c0da16df89ec0afbf78709661f04f7747e2a06f49e3126835d0de9129a09`).

## Chart transport and replay (30 December 2026)

### Parent failures and regression tests

On `26b372532` the four new Hyperdynamics storage cases aborted
in separate processes with status 134. Refusing 24 bytes in
`direct_transport` reached integer scaling for a point on the
identity chart. The other three cases refused 4,128 bytes for
QR windows, 1,328 for Taylor history and 1,824 for affine history.
These sizes describe this build. The tests derive their layouts
from the types. They verify diagnosed stops, retained evidence,
the exact prefix and successful retries on a stationary field.

Reserve each QR predictor row and the separate factorization
input fallibly. The selected predictor survives interrupted
factorization. Reserve each window and projected pair before
publication and check cancellation after reservation. A completed
proposal alone cannot select the second window. Refusing the
retained branch's projection leaves the first half certified.
Taylor and affine refinements reserve their history before
native search. Refusing an accepted index leaves the completed
refinement inspectable with no new segment. These checks cover
individual buffers. Scalar payloads, nested exact graphs and
total heap remain outside the guarantee.

Both replay tests failed on the parent because incomplete settings
were accepted. QR now requires a schedule and an explicit optional
order. Affine requests and evolution require the remainder, rounding
and optional cutoff. Tests remove each key separately and round-trip
complete choices including explicit absence. Constructor defaults
remain available. See [caller changes](../MIGRATIONS.md#record-qr-and-affine-noise-choices-2026-12-30).

### Exact conversion and cost

The parent requested 56 bytes in three calls converting one to
the grid with exponent −64. For stored denominator 2^k, the grid
index of n/2^k at exponent p is n times 2^(-p-k). It is integral
when n is zero or its trailing zero count covers max(0,p+k).
When k fits a signed 32-bit exponent, Hyperinterval can normalize
the exact point directly after the same operand, width and work
reservations. Directed quotient rounding remains for other values.
Two-endpoint conversion still computes both bounds on one grid.
The new test checks four points at three precisions each, zero
allocation requests, exact work, one missing bit and one missing
work unit. It includes a negative fraction and the −4096 grid.

Across 18 optimized workloads on this host, repeated allocator
measurements agreed. No count, traffic, peak or retained value
increased. Every result returned to baseline after drop. Eight
order-one QR windows for x' = 1 from zero to one saved 990 of
5,596 requests, 18,480 bytes of traffic and 64 peak bytes.
Picard saved 462 requests and 8,624 bytes of traffic. Six QR
pairs matched serialized settings, endpoints, scalar and graph
work and every dispatch count. The first comparison mixed these
receipts with changed allocation rows. Separate checks compared
every allocation row to its own repeated measurement and all
receipts across revisions. The fixed and QR benchmark endpoints
also matched exactly on constant, rotation uncertainty and tilted
equilibrium inputs.

Six alternating pairs on CPU 8 of a shared Xeon E5-2680 v2 gave
9.4% lower median time for eight Taylor windows, 10.9% lower
for Picard and 24.2% lower for direct transport. Rounding −3/8
to integer bounds took 204 versus 182 ns and rounding 1/3
at exponent −64 took 449.5 versus 439 ns. The optimized
`coordinates` development example grew by 4,084 combined text,
data and BSS bytes and 3,880 on disk. These are local measurements
on short runs. General speed, stack and shipped sizes are unmeasured.

### Review records

The 25 files below span 10,542 lines. Fifteen paths gain their
first current record. For previously credited files the review
includes the recorded parent plus review of changed sections and
their consumers, including the affine settings and both replay
suites. The unchanged transition definition was checked again.

- Whole-file SHA-256 `crates/hyperdynamics/src/field.rs` `ba22185eaa0c489e52e62ae354dba8cc055bed12ad2ccc6d6f2aef63f34038bd`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/clock.rs` `d74e740297b6a3d2797e3f14a231a6ce9aa23fafd762549ef48841d8b7f1679d`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/evolution.rs` `b44014d7a87dbf80ac6ab01a5fcd8505412ebf070fb83c7461ee1560535a9866`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/transition.rs` `dda1c82d33f8990e197bb023c5a509fadfb9c1bc0d1aaeaafd284bb52a767adb`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/coordinates/qr_evolution.rs` `577dcac7713f386b6ecf47bfcbdd6afd11a5098abb5f7f7e521840c994d27989`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/evolution.rs` `fd0ce75d3688c86c4c2866af91ac94a276a2ec939c7dad24afe7539a0aa05074`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/noise/evolution.rs` `6166eacba1a3e3efa2f1e6a7f6e2cf8d25d09c009c96c18de3da82bfe7395726`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/noise.rs` `fe8487fb1c6861613d36d65a04b31a9ebef8de0d9c6651ac6045dfa98918bc66`
- Whole-file SHA-256 `crates/hyperinterval/src/dyadic.rs` `e624c26f53bf19e5ce4a55bd30bc83149fd97bdbe99250a59329eb6330593280`
- Whole-file SHA-256 `crates/hyperdynamics/tests/qr_evolution.rs` `ed16927ef6ff5ca721d8bf112a9593ebb55a02eaa50be94367e5729c2538ad59`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_evolution.rs` `b5a1622b47e11a8ec32291af15de2feee8853a1d171545fd5ef5eb65c665642b`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_storage.rs` `826c71927554ca339b34cec635de3963fb7030ead5e25e490d2a2eee43dc1b66`
- Whole-file SHA-256 `crates/hyperinterval/tests/rational_conversion.rs` `21dd4caab7474d4da220084df22d0dd218a14ede7e5aaaf3a87194847cfbd53a`
- Whole-file SHA-256 `crates/hyperinterval/tests/dyadic_point_storage.rs` `dd7d8e9c13b68a524b2a0eba0d16adc1037a72ae475c505c03dd3d867077d2a1`
- Whole-file SHA-256 `crates/hyperlattice-interval/conformance/allocations.rs` `89ef8352bb799180888de9b3b96a23ef05568d627a638612c1d8ba7654997162`
- Whole-file SHA-256 `crates/hyperdynamics/benches/coordinate_transition.rs` `e72bce2d3949cfcca6d7e2e6100bfd08a596e1fe8a1c5658332c59fd1099a07a`
- Whole-file SHA-256 `crates/hyperdynamics/benches/qr_evolution.rs` `8efb4084670ba2ba6a56a701ca902fb266bc91c8ccfd6542894a62f18b73b39a`
- Whole-file SHA-256 `crates/hyperdynamics/benches/qr_coordinates.rs` `96d6c5f2fcd7020341cbae749685f097148e65d49c9a1cb1479b6d6e40aa4a02`
- Whole-file SHA-256 `crates/hyperinterval/src/rational_admission.rs` `ffc8ff887b46297ed40b47f1cfbf11fb4a1a8e33e3e2f0aa2c7b51a478fa90cc`
- Whole-file SHA-256 `crates/hyperinterval/tests/rational_admission.rs` `0a755f3ffc4017108fb1b5266c8c57a06d417c80a79899afbc30af7d3cfd91c7`
- Whole-file SHA-256 `crates/hyperinterval/src/dyadic_quotient_tests.rs` `e6cf7ab0b9103964d01754a0a0e59058c73f62a78889a2b7c69c21d116b6dec6`
- Whole-file SHA-256 `crates/hyperinterval/src/dyadic_order.rs` `925447185055da1d3833d88d51c04ee2755d27a0b353b4fc4b921f153df84424`
- Whole-file SHA-256 `crates/hyperinterval/src/dyadic_affine.rs` `90dd1b5cd8bd8dc2f2e7ed19b435ff21dff230ef85434ea60b56ff7cf5ba7e2b`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/flow_oracles.rs` `74aaff271da7557719290755fb1332cbe2bfc26b7039623445605a7c32e5bac5`
- Whole-file SHA-256 `crates/hyperdynamics/benches/support/iterations.rs` `4c0f99db3711a8a8df781df7856666f3c5bf74b17fa32457dbe34d1e59e988a2`

### Checks and limits

Stable and nightly passed 235 Hyperdynamics cases in 24 integration
targets. The empty library list matched the empty expanded entry
point. Example tests passed 11 cases, ten also registered in the
all-feature command. No doctests ran for Hyperdynamics. Field,
flow-noise tracing, QR with Serde and affine evolution with Serde
passed their selected tests. Optimized checks passed 129 cases
and 43 benchmark smoke cases. The dynamics platform run passed
232 direct WASI tests and 21 fresh replay cases plus one native
thread test and two native platform tests. Hyperphysics passed
11 certified-flow cases. The validated dynamics and fuzz
manifests checked.

Hyperinterval passed 350 optimized cases, 24 doctests and four
focused cases. The dyadic library checked alone. Nightly expanded
test lists matched the selected targets, including five scalar
suites with 28 passing cases. A separate WASI consumer passed
eight scalar checks using the original allocation, conversion
and admission tests. It excludes unrelated native dependencies.

Formatting and warnings-denied Clippy passed for both owners
with all features and targets and focused configurations.
All-feature public and private Rustdoc and link checks covered
140 and 198 Hyperdynamics pages and 56 and 219 Hyperinterval
pages. Field checks covered 415 and 57 fields respectively.
Public and private derived method checks covered 266 and 300
in Hyperdynamics and 65 and 158 in Hyperinterval. Source scanning
found literal documentation for 103,864 of 105,769 declarations.
The remainder used inner module docs (1,902) and included READMEs
(3). All 1,300 block-local declarations and 115 integration
digests passed, as did staged patch replay. Full workflows waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-chart-transport-20261230` at
`db2f56f05522d2b0facbdb9efb9e61016138af15` retains
`docs/evidence/2026-12-30-chart-transport` (87 files, 516,629 bytes,
digest `47599e70530cf94cc4be968b8ea60891a725e4c6db4ac1232a0939255c2e2bf5`).

## Taylor storage and sensitivity (30 December 2026)

### Reproductions and contracts

On `060142c75` five isolated storage tests aborted with status 134.
The failed requests were 80 bytes for Taylor stages, 160 for
restriction, 288 for paired contributions, 1,888 for adaptive
history and 24 for sensitivity. These are host observations.
The tests derive their layouts from types. A trace after the
first table fixes still reached reciprocal division on a fine
grid. The regression covers the original consumer as well as
the smaller Hyperinterval case.

Hyperdynamics reserves stage, prefix and coefficient storage
fallibly, with request counts bounded by available work and
entries. Equal-order restriction shares stages. Shorter programs
keep the required remainder stage. Endpoint and path contributions
reserve both slots before either append. A rejected step can
retain a coefficient without a completed pair. The adaptive
controller reserves search and refinement records before running
them. A quality pass survives failure to store an accepted index,
without extending the certified prefix. Sensitivity borrows
windows, checks step counts and grows series storage on demand.
A failed derivation publishes no matrices. The source can be
used again.

Hypersolve's `copy_definition` charges one unit per variable,
node and output, preserving names, bindings and guard order.
The test spends exactly that budget, checks one fewer entry
and one fewer work unit, then corrupts a copy and verifies the
source still evaluates to [3, 1]. Jacobian and coefficient
construction share initial graph copying. Sparse requests,
traversal tasks and derivative lookup tables use fallible storage.
Hash lookup does not select traversal order. These changes cover
particular buffers. Scalar payloads, boxed derivative rules,
nested Taylor models and total heap require separate evaluation.

Nine parent fresh-process tests failed under `RUST_TEST_THREADS=1`.
Libtest can prefix a child's first record with its test name.
Hyperdynamics and Hyperphysics now require a successful child and
one marked record, accepting the exact case prefix or a bare
record through Hypersolve's shared parser. The file-based noise
and physics cases require explicit confirmations. Existing payload
and file checks remain. A mixed build caught an older WASI guest
missing its confirmation. The final run rebuilt the guest.

### Exact division and measured costs

For [a,b] times 2^e divided by ±2^f, the exact endpoints are
[a,b] or [−b,−a] times 2^(e−f). When the exponent difference
fits and is at least the requested grid exponent, Hyperinterval
can avoid constructing grid indices. The four original endpoint
reservations still run in order. Five small numerator intervals
crossed with both signs of eight and grids −3, −64 and −4096
check exact values, width, work and zero allocation requests.
Larger mantissas can still allocate. On the parent the first
failing fine-grid check used 12 requests and 6,176 bytes.

All 18 optimized pairs matched in dispatch traces and Debug
output including remaining work. This compares recorded values,
without establishing serialized proof equivalence. Allocation
measurements repeated exactly. Requests, traffic, peak live
and retained bytes never increased. Each result returned to
baseline after drop. For x' = 2t, x(0) = 0 to time one,
four-segment sensitivity fell from 59 to nine requests and
saved 944 bytes of traffic. The adaptive run fell from 3,032
to 2,732 requests and saved 7,856 bytes of traffic.

Six alternating pairs on CPU 8 of a shared Xeon E5-2680 v2 gave
36.1% less median time for that sensitivity, 1.4% more for
adaptive evolution and 15.9% more for order-four preparation
despite 3,448 fewer peak bytes. Orders one and two took 15.4%
and 14.2% longer. The earlier run before sharing task scheduling
also showed slower preparation. Division of 3 by −8 at −4096
took 94.4% less time and 1/3 at −64 took 7.4% more. See the
[tradeoff entry](feature-tradeoffs.md#taylor-storage-and-sensitivity-30-december-2026)
for development binary sizes. General speed, stack and shipped
size effects remain unmeasured.

### Review records

The 28 files below span 13,534 lines. Fourteen gain a current
record. For earlier records the review combines the recorded
parent and the changed sections with their consumers. The shared
replay parser was checked again. Other replay callers received
review of their changed sections only and earn no whole-file
credit here.

- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow.rs` `1dc5366e7b7f113a32f61c896ab479a32424a166f2a1ba0676633e3acad04c42`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/orders.rs` `3f95ad16f88471f4167dce3e77103faee1aaf1debc7c433ed9296e59d9939830`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor_flow/adaptive.rs` `6ff97c881c0d0eaa56efb30268bb5dcb610fb028bacad75697c866bcd63f4bf1`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/sensitivity.rs` `9839ebb004822b7a0c557ed18a0b37ee1bfbde6cf9dc6d5f0c3b455c48647b74`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/taylor.rs` `67ef562ef7158f3c928110111a443d7db36cfef2aa77eb00f3d80849133222d1`
- Whole-file SHA-256 `crates/hyperdynamics/src/field.rs` `86e28c914c92ac72299588c6708ab889bd16e389a8279a68c59bcdad85bcae54`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_storage.rs` `36df77ee1b35e4df68c9957f5b365eec44dfd6f853cf491e0014549a14bdd5c3`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `68e540237c2ccc6f4138621244299495fa0820e25ca79d1d7ce66fd4c425a3e5`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor.rs` `6d481d755e337441ba5517a899088c36555ce1eebdffe0d58a5e9b83523f2ce9`
- Whole-file SHA-256 `crates/hypersolve/tests/program_coefficients.rs` `cb4bbfea9a1d366fa5715a850fb973caf24b6e70374bc5fe94d57ad9f7825d08`
- Whole-file SHA-256 `crates/hyperinterval/src/dyadic.rs` `febdd1660c72c24d0619f80268eea9f3d81feaf7b273451ac36e88c41a384a0b`
- Whole-file SHA-256 `crates/hyperinterval/tests/dyadic_point_storage.rs` `247fa4c30ad5cd77f1186248ca7d6a515a94124003749467ff84992bec5027b5`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/jacobian.rs` `2a4a89c235abafc785e51958d1494f50d4f46fc89ec91cae77328732e4a29e33`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/taylor_stages.rs` `40b2acc3df252833653231cdce271823426350f01f502d91c142e742d240fbd1`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_orders.rs` `38f01e81a83b73009d5cb74ac80e122e4b2a8ef206dbb96ffa35f89c18e3dd02`
- Whole-file SHA-256 `crates/hyperdynamics/examples/taylor_model.rs` `804ee7c9ab99fdd1eca4084276fad4c9bf3b34788de833e65c4931c86fb3485b`
- Whole-file SHA-256 `crates/hyperdynamics/examples/taylor_orders.rs` `372adddab439734787e6e30ac163c3baa046aa153b65d8fdb3d090b1653e7497`
- Whole-file SHA-256 `crates/hyperdynamics/examples/taylor_affine.rs` `e9905667b0bf21b54d1e498d335cc91254396cea388e60e78320f320e8ac9ec5`
- Whole-file SHA-256 `crates/hyperdynamics/examples/taylor_noise.rs` `8f81c26cef99a7cce8be89eddabe2a99d03a53706d9e7988811de7283e24a983`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_noise.rs` `da48c24c1d4a580a4b8adf86db019e5b4527e95a65de3cd4d61a9b310daf2950`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_polynomial.rs` `124c4ffbef75bf629ae981b7905d9c312485b28e754ebf04079d6c3601858596`
- Whole-file SHA-256 `crates/hyperdynamics/benches/taylor_orders.rs` `66239ea09ecad30517c793bca34974c9b2c67c2de631ffa3522ae621e9ca29c7`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/replay.rs` `29d66e745e3601a86b931921723651452711d6af9995d4a46de86ff714ebcc1f`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_record.rs` `de4277e295925a0c22a12eb253f2a50a96500e4b9447046cdf9a14c412b3d5ff`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_witness.rs` `4bc7cc3cccadb53363ea50fdd2332621f0194a6def8d78826fec34b9b63378a0`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_sensitivity.rs` `9e174a6b8468a49a75e989e8598d49c74e460a85f353c8561e1f4b441f191b52`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_evolution.rs` `4d2c11c269e477240a995eae6c04a90fb93d51f671511fff4d7f6e4492469c54`
- Whole-file SHA-256 `crates/hyperdynamics/tests/qr_evolution.rs` `214001bda37d051ae1924ea29f82fdc5648baa9e450a66b890ec187aaf89665c`

### Checks and limits

Stable and nightly passed 240 Hyperdynamics integration cases in
24 targets. The empty library test list matched its expanded
entry point. Focused feature builds passed, as did example tests
and five example executions. Optimized checks passed 129 tests
and 43 benchmark smokes. Hyperphysics passed 11 certified-flow
cases. The validated dynamics and fuzz manifests checked.
The platform run passed 237 direct WASI tests, 21 fresh WASI
replays, one native thread test and two native platform tests.
All 21 fresh native cases passed under single-thread execution.

Hypersolve passed 213 checks across 20 all-feature test targets,
two focused targets and doctest runs. Hyperinterval passed 350
optimized cases, 24 doctests, four focused cases and eight
standalone WASI checks. Nightly expansion and test-list checks
covered the 24 dynamics suites, five solver suites, four interval
suites and certified flow. Counts overlap between configurations.

Formatting and warnings-denied Clippy passed for the three owners
with all targets and features and focused configurations, plus
the downstream physics tests. All-feature Rustdoc checks passed
with the following local fields, public and private page counts,
and derived methods checked on each surface.

| Crate | Fields | Public pages | Private build pages | Public methods | Private build methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Hyperdynamics | 416 | 140 | 198 | 266 | 300 |
| Hypersolve | 2,305 | 1,098 | 2,451 | 1,359 | 1,667 |
| Hyperinterval | 57 | 56 | 219 | 65 | 158 |

The source scan found literal documentation for 103,875 of
105,780 declarations. The remainder used inner module docs
(1,902) and included READMEs (3). All 1,300 block-local
declarations, 115 integration digests and staged patch replay
passed. Full workflows waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-taylor-storage-20261230` at
`e0b21204ac23eb46cf896f678d1575bb02490910` retains
`docs/evidence/2026-12-30-taylor-storage` (132 files, 728,731 bytes,
digest `a9f5a54ccc484b2de0b4f859be6cb17b84fef1142a4e0b5979f5de0a03ff206a`).

## Taylor model tables and derivative lookups (30 December 2026)

### Reproduction and changes

On `6d25bfa57`, two isolated Hyperdynamics storage tests exited
134. For a centered order-two model of a time field on [-1, 1],
refusing one byte for dependency visitation aborted construction.
A degree-zero ODE recurrence aborted on 72 bytes for the initial
column. After the table changes, an additional 104-byte refusal
traced to building the exact unit from a big integer. The exact
backend now uses the rational unit in the same Real constructor.
Sizes are local observations. The regressions select requests by
allocation sequence or type layout.

Hypersolve owns sparse requests, traversal, degree ranges, convolution
splits, recurrence rows and image tables (P4–P6, P8–P10, P30,
P35–P37). Reserve before growth, share completed requests and rows
fallibly, and propagate storage refusal through the existing error
chain. Only the eligible domain failures select formula fallback
or an unavailable ODE recurrence. The graph charges still cover
logical frontiers and dense entries. General scalar payloads, boxed
local rules, affine and polynomial paths and total heap bounds need
separate checks.

Dependencies are sorted before use. Within each degree, extending
nondecreasing axis lists preserves descending lexicographic order of
the dense powers. Removing the last axis gives each child one parent.
The recurrence searches that degree's range and keeps axis zero
fastest in the ordered sums. An independent Cartesian enumeration
checks all powers through degree four in zero to four dimensions,
then compares every ordered split against pairwise sums. The
degree-six bivariate limit remains 210 splits, rejected at 209.
Derivative tasks reuse a drained stack. The first 32 memo entries
use a reverse scan. A larger table reserves space before taking
them. Lookup order never defines node or output order.

The storage harness interrupts every allocation in centered construction,
subdomain evaluation and the six-state identity field's 42 partials,
checking refusal, cancellation and successful retry. Assertions include
the source identity, cubic omitted request, exact image, zero remainder,
time column and full state Jacobian. The degree-zero ODE case retries
from the original lane. A separate coefficient test repeats five of
36 requests across promotion and checks the node list and output mapping.

The performance atlas reported depth eight for two constant-field
steps retaining one nonconstant term each. The report now takes the
largest retained count excluding the identity. Zero terms and no steps
give depth zero. The first correction exposed a rejected identity on
a zero-duration run. The atlas requires an end matrix for the whole
horizon and checks identity for all five sources. The example also
documents the default allowance of 256 integration segments.

### Local measurements

Six alternating release pairs on CPU 8 compare completed calls with
the parent. All 25 dispatch and Debug records, including remaining
budgets, matched byte for byte. In two allocation runs per version
no measured request count, requested bytes, peak or retained bytes
increased. Residual bytes after drop were zero. The table gives
changes in medians and allocation counts for selected cases.

| Case | Time | Requests | Peak bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: |
| Prepare order four | −17.6% | −18 | 0 | 0 |
| Prepare rotation order four | −12.0% | −66 | −88 | 0 |
| Bivariate product and sum, order eight | −34.0% | −1,652 | −13,760 | −6,080 |
| Four recurrence steps | −1.9% | −160 | −5,072 | −4,544 |
| Four adaptive steps | −2.9% | −312 | −14,160 | −13,632 |
| Sensitivity over four steps | +3.3% | 0 | 0 | 0 |

Development binary sizes are split out in the
[tradeoff ledger](feature-tradeoffs.md#taylor-model-tables-and-derivative-lookups-30-december-2026).
These samples establish neither universal speedups nor shipped binary
sizes or native serialization equality.

### Reviewed files

The 32 versions cover 12,387 lines. Sixteen lacked a matching parent
record. For revisits the earlier whole-file digest and the intervening
edits were checked. The review includes the storage and replay harnesses,
benchmark inputs and assertions, examples, reachability policy and
coordinate generators, and their fuzz entry points. Building the fuzz
targets provides no claim about fuzz campaign coverage.

- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model.rs` `22160e2014785f146ecbec4659443dcf03355502ae16d6188b64ee4741a03637`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/recurrence.rs` `fbe694c05380d9d0e7b408fb0b90db791f9c1332c708106816384a13c31a451c`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor.rs` `923ab117232221ff50efad1d8f105bdbfe8eae4c49012be3cc133a00e009c602`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `847f4193bb92b676552df1e9905d6c8f6b2a2a83d331db63220406912e0b315d`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_storage.rs` `33d6b95c078355a1b7422f5cdb8d82ac67b6281f67767c8ed1c11bdb705cea83`
- Whole-file SHA-256 `crates/hypersolve/tests/program_coefficients.rs` `4b7b69abd35240370c500f012c95874ccf11369d2823344a23984f2f48906702`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_model.rs` `9a8f55ac461e5ac51d78bbd925b587bee6c779441fb97f41744e09ef6445e0c3`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_mean_value.rs` `ca4a2f03271b9166ade0eca518479943d2d4d44baa31ffea5c87bc8785503c93`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_recurrence.rs` `6a8d585a1e9b205c6644580f1aacedf34778e9f12470c25923c39da565d4092a`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_ode.rs` `61ae10c39aef10f26b3b1e13b9b92344ec12f38d4b2dfceaf152a4bcb6a2dc41`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_model.rs` `4845df2b8da5f4f982a7092664d1d4ee06157f99f3f0804cb3a972e261bd97df`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_recurrence.rs` `01d98b50f763d417eb77e602da0d37ff93428b7cf858c30956c4bd90a50529e2`
- Whole-file SHA-256 `crates/hypersolve/benches/taylor_model_orders.rs` `390922ec984bbab24b036a23860abd0a1cb071cf898aafa45bcd63d459aa0159`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_comparison.rs` `8807a7cf233a65f519ef122d943773c0aaadc12945234c091cf568767fc685d2`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_binary.rs` `1c129f6f497fecbcd1b51c7470077ae782b3037455d6db5e3412a3d2eef3c76a`
- Whole-file SHA-256 `crates/hypersolve/tests/support/replay_record.rs` `de4277e295925a0c22a12eb253f2a50a96500e4b9447046cdf9a14c412b3d5ff`
- Whole-file SHA-256 `crates/hyperdynamics/benches/taylor_flow.rs` `0a877c2995053ee0a921d4df149d6867cc143de549d198c864d58ccdad8f3dd3`
- Whole-file SHA-256 `crates/hyperdynamics/benches/taylor_evolution.rs` `fed9c66aef3be5026eca7481b856f4c3c48a171ae177ac3c93a18ccc331cf824`
- Whole-file SHA-256 `crates/hyperdynamics/benches/adaptive_taylor.rs` `869e17477454b588467c1ee9c31814ca84c2a17c988edc259cc1086b40393bf1`
- Whole-file SHA-256 `crates/hyperdynamics/examples/perf_atlas.rs` `6a41cd8e302d6c593630146a42ca9223c85e3b0987f4ddcce095f6949892ba28`
- Whole-file SHA-256 `crates/hyperdynamics/examples/perf_atlas/report.rs` `ce6132eefaeac009d9c5c6fd51a2b9e1bc570dc09e9f36b6e3d765ff11cc6686`
- Whole-file SHA-256 `crates/hyperdynamics/examples/flow_sensitivity.rs` `85e626081512d8041f211ee1375e4b84c26ce2dfe5bf34d1817916ed431cfc48`
- Whole-file SHA-256 `crates/hyperdynamics/examples/expression_field.rs` `e8da41fccc6d55fb28f2afbdaa9c017538ab798c3e7271197697afbced3c80b3`
- Whole-file SHA-256 `crates/hyperdynamics/examples/rk_proposal.rs` `a117ce128164cc048af434e88f8adf6c84861f0dec5f7b438020f21ad0142779`
- Whole-file SHA-256 `crates/hyperdynamics/examples/reachability.rs` `f7fc850c3657c7993ba526ee13a862ce0b241c860489f0a5aca066ecf1063e7a`
- Whole-file SHA-256 `crates/hyperdynamics/examples/coordinates.rs` `18c21aedb08d054870e1d8ac86d10789ff81f703ce75ad11ed98372277873d28`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/reachability_policy.rs` `a733e359bb47fc283785b571f1b1374898d2afcc56e60b0f079be86cabf6930a`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/coordinate_change.rs` `c8ed0a4ba77fd4d15b226bf9591961c56530924dd37643d9d0b58d050766f799`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/exponential_oracle.rs` `7530fea4e22d3e8c724c466958e1b81d6f72abe52bd3027fb816b20325f10390`
- Whole-file SHA-256 `crates/hyperdynamics/tests/reachability_policy.rs` `d80dd3e78fda96c238f96f50682d6c55c8279193756a90eb7170f926662e064a`
- Whole-file SHA-256 `crates/hyperdynamics/fuzz/fuzz_targets/coordinate_change.rs` `ccf23c501acbf45f2ad23c6e4db1b3649979a67d5f62cadb43c9c694bac8b405`
- Whole-file SHA-256 `crates/hyperdynamics/fuzz/fuzz_targets/reachability_policy.rs` `2886306b6eccb794ee99b0646536644d17b6e53d70128005ad9cd47c62612d90`

### Checks and limits

The archived stable run passed 584 tests across 78 summaries, nightly
159 across 16 and release 297 across 35. Release also produced 86
successful benchmark cases. The final examples supersede the earlier
atlas inventory and passed 13 tests each on nightly, stable and release.
These counts overlap. The checks include the focused solver suites,
dynamics integrations, feature subsets, doctests, certified physics
flow, validated dynamics and fuzz builds. Expanded test inventories
were checked for ten solver suites, six dynamics suites and two examples.

The rebuilt dynamics comparison passed 242 direct WASI tests, 21
fresh WASI replay cases and three native-only tests. For the solver,
91 direct tests passed and 12 fresh child records matched across four
native parents. Formatting and warnings-denied Clippy passed for both
owners including all targets and features and focused selections.
All-feature public and private Rustdoc checks passed.

| Crate | Fields | Public pages | Private build pages | Public methods | Private build methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Hyperdynamics | 416 | 140 | 198 | 266 | 300 |
| Hypersolve | 2,310 | 1,098 | 2,456 | 1,359 | 1,667 |

Literal docs covered 103,901 of 105,806 parsed declarations. The
others had 1,902 inner module docs and three included READMEs.
All 1,300 block-local declarations, 115 integration digests and
staged patch replay passed. Full workflows waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-taylor-frontier-20261230` at
`fd6ffaf0ff7efefa90be1fe870424263ae0e3ad5` retains
`docs/evidence/2026-12-30-taylor-frontier` (116 files, 502,902 bytes,
digest `a718c4f820945fbc3933795fdcba02f92448c78429e17a369b2105dde58865a7`).

## Reachability history and endpoint transport (30 December 2026)

### Reproduction and changes

At `1cf656aac` the original reachability, policy and storage suites
passed 41 tests. Two new isolated allocator refusals aborted on a
1,184-byte request for the root partition, on both an identity
and a positive horizon. A separate stationary two-leaf cover
completed with a 151-entry limit despite retaining 152 records.

Hyperdynamics owns cover admission and outward continuation
(P4–P6, P8–P10, P30, P35–P37). Reserve the root, attempts, accepted
indices and each native report before use. Reserve both children
and the pending sibling before committing a split. Process the
root, lower child and retries directly. Only deferred upper children
need stack slots. Search contiguous attempts of the current cell
for the completed parent duration. Poll cancellation after allocation.
The uncapped first proposal spans the horizon, so reserve a single
initial report there. Subsequent growth remains amortized.

Count retained cells, pending and accepted indices, cell attempts,
prefix invocations and nested native attempts and segment indices
against one graph entry limit. Both scheduled children count at a
split. Preserve a native proof that crosses the limit and stop
before carrying its endpoint. An intermediate combined failure
at 48 entries hid a refused native segment index behind size
exhaustion. Inspect the terminal native cause first. The regression
also checks the same limit with storage available.

The exact stationary boundary is three cells, three cell attempts,
48 triples of invocation, native attempt and segment index, and
two accepted indices. At 150 the sixteenth proof of the last cell
is visible with no transfer. At 151 all transfers succeed but the
last index fails. Neither stop exposes the union. At 152 the boxes
are exactly [0,1] and [1,2]. Proof access makes zero dispatches.
Storage tests exercise refusal, cancellation and retry through
identity, two and eight leaves with parent, attempt and endpoint
checks. The tighter limit can stop previously undercounted requests.
It bounds admission of history records. Scalar payloads, total work,
the full heap and the size of a returned diagnostic remain separate.

Eight suites now use one degree-explicit exponential reference.
For rational t in [0,d+2), bound the tail by the first omitted
term divided by 1−t/(d+2). Backward Horner evaluation checks six
inputs at degrees 6, 8, 10, 12, 16, 24 and 32. Preserve each
fixture's degree and local domain. Compare the parent's report
and remaining budgets to fresh replay and retain invalid-input
checks. The rational-time test now proves that the integer part
of 2^512 + 1/3 needs 513 bits.

### Whole-file review

Read the following 34 versions (15,754 lines), including 24 Rust
files, five of them revisits. Followed chart validation, error
chains, step and horizon evidence, floating-point mode restoration
and exact dyadic subdivision. Reviewed the Hyperdynamics manifests,
package text, licenses, trace fixtures and fuzz configuration.
Compared the 47 lockfile package versions with frozen Cargo metadata
and registry checksums with cached archives. All 79 Rust paths
and ten other tracked paths in Hyperdynamics now have current
whole-file records. Configuration and expansion checks below have
their own scope.

- Whole-file SHA-256 `crates/hyperdynamics/src/field/reachability.rs` `b0e30e7f7449396a62785be2d094bb8aa04cb426a051a4b8321ac262ce8f9db2`
- Whole-file SHA-256 `crates/hyperdynamics/src/field/reachability/transport.rs` `e7be52deb4538047cb0cbf478d4d2bf824191606657ce0039266a90cc1d9408c`
- Whole-file SHA-256 `crates/hyperdynamics/tests/reachability.rs` `367599ca13bba9c3cbd2534a8eda604e3a4934522e65f4ae74b52fad6ae15268`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_storage.rs` `e569e22df347772c43ecd3d97a9dec52fae2300a83480c4d89787c5b7b0cd052`
- Whole-file SHA-256 `crates/hyperdynamics/tests/error_sources.rs` `68f4ab778774a1a5765f9d95852fd4991e775564785a2488a46d4c94dabdbe35`
- Whole-file SHA-256 `crates/hyperdynamics/tests/evolution.rs` `309905523623b70dc3325839655a4acdfc965b238f7ecbc966dbc2692e61c192`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/exponential_oracle.rs` `e9188caf9472cc96389faca38301a395c6d2a63eac479e3214e22145e6730a98`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_evolution.rs` `85c3e8cb2dc92cf63e6e5dc212db202fa8975bdc0e363008caebc2a41f18ffc8`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_flow.rs` `bfe64964ca71776565da674d06e52152d571868124fe437b64598c681a8b1297`
- Whole-file SHA-256 `crates/hyperdynamics/tests/rk_proposal.rs` `5f532964644f98e353ef16c6d764de155748fec85a761689485c0c4c600218f9`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_noise_witness.rs` `16f18c715ae3da7dca1f6399954d7a77f3f5774a67ec9281bad2f0a926546dda`
- Whole-file SHA-256 `crates/hyperdynamics/tests/flow_sensitivity.rs` `3f192ebccdfcd2dd950d6ac3e02b765c43b6df939214d7c86336c2799326aae5`
- Whole-file SHA-256 `crates/hyperdynamics/tests/adaptive_taylor.rs` `41cc0d6e264a840818d39f94e95a03fea9db26422db4dc2d44ca44a64ee0f986`
- Whole-file SHA-256 `crates/hyperdynamics/tests/support/replay.rs` `29d66e745e3601a86b931921723651452711d6af9995d4a46de86ff714ebcc1f`
- Whole-file SHA-256 `crates/hyperinterval/tests/support/mxcsr_mode.rs` `55fe5de76d853dc2de5fb288ca6892c8d997f7adedd0dcfbeb18ce48ad4e5d75`
- Whole-file SHA-256 `crates/hyperlattice-interval/src/subdivision.rs` `32df235c722ac3c1546fa77ec4537aaacfd55e4e81cd9aa537141a445243e058`
- Whole-file SHA-256 `crates/hyperinterval/tests/support/mxcsr.rs` `8f94f0085b416a4adabb0378fb63983ceb6eb76561d45bdf624cb047e7eb5ed1`
- Whole-file SHA-256 `crates/hyperlattice-interval/tests/dyadic_subdivision.rs` `79b2dba0b83220b750a5e966e455b4e1ef339107f586215093484934a1771101`
- Whole-file SHA-256 `crates/hyperdynamics/tests/expression_field.rs` `1e973f6c3c120f90da5649880016b0761bb455d96512fcf2aab127a2cafcf59f`
- Whole-file SHA-256 `crates/hyperdynamics/tests/rational_time.rs` `f98c6c13a00be805279e2acfe22e5f258f302a06caff06752a05cf5ce71e5d77`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_coordinates.rs` `285ce153e435cb4ea9f31edc62bc10c789116a93f62f422e5974bafebf252b95`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_coordinates/qr.rs` `b6df7a32fe9fe81182283f26f8b603af200a47cf9c71d53daf285848d8e41b92`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_coordinates/transition.rs` `e79dceb917073a1e1485ab89f123c4d412e70314edb34417281cafa4d3b42101`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_coordinates/whole_horizon.rs` `8b093157acebe20cf125598049eeae28f8ce2986bcbe8d6ee3ab7472a5455f6b`
- Whole-file SHA-256 `crates/hyperdynamics/CHANGELOG.md` `021e16e7230acbab9901ccb059e8d22f8c54387debff7b728d2988993d27f58c`
- Whole-file SHA-256 `crates/hyperdynamics/Cargo.toml` `7162a273c2de5fd3aca7bf2c8486eebee36a7cd6d8b4873a5e5fd416844881c0`
- Whole-file SHA-256 `crates/hyperdynamics/LICENSE-APACHE` `cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30`
- Whole-file SHA-256 `crates/hyperdynamics/LICENSE-MIT` `1bd6f730e72e7a1e04a3d4c28001efc23869d953c2d35a19f53935f6e55bd335`
- Whole-file SHA-256 `crates/hyperdynamics/README.md` `b19d97cfc8971769c6b6e279ade2f0b77ad22d51640155f5cdd28cdd9df89fa1`
- Whole-file SHA-256 `crates/hyperdynamics/fuzz/Cargo.lock` `eed225eda133c963c0a167f3af3e09aa73aa04769094b8cbe8ea532a034f511d`
- Whole-file SHA-256 `crates/hyperdynamics/fuzz/Cargo.toml` `03d0329724a00e71fca38bf897918c854fe3b4219444c32a0e18692051caf434`
- Whole-file SHA-256 `crates/hyperdynamics/fuzz/README.md` `83ab531eb42aac6e8c7c65cc7f61fa1b4e88add1d9c052ac7487446ebc35087e`
- Whole-file SHA-256 `crates/hyperdynamics/tests/fixtures/flow_noise_trace.txt` `4d03706002d67586465cd61755096d39d9db6b43d18b0abe4fd4113419a36cf0`
- Whole-file SHA-256 `crates/hyperdynamics/tests/fixtures/flow_noise_warm_trace.txt` `8dab3d8736a4b9780ab668d47bebe4a304570250a169e95c28e4c12bfc297197`

### Checks and limits

The stable run passed 359 tests across 49 harnesses, including
249 all-feature library and integration tests, examples, doctests,
feature subsets and 11 certified-flow downstream tests. Checked
the validated dynamics and fuzz manifests and ran the reachability
example. Formatting and warnings-denied Clippy passed for the
affected targets. Four interval and lattice suites passed 40 tests.
The release run passed 163 tests in twelve suites and eight
Taylor evolution benchmark smoke cases. Rechecked rational time
on stable, release and nightly after its last assertion. The
coordinates and serde shear regression and package file listing
passed. WASI passed 248 direct tests and 21 fresh replay cases
alongside three native checks. Seed 20261118 completed 10,000
reachability policy fuzz inputs on nightly.

Public and private nightly Rustdoc passed 418 field checks,
140 and 199 linked pages, and 266 and 300 derived methods
respectively. Checked expanded inventories against executable
listings in fifteen test suites, with 163 and 50 tests passing
in two batches. Across the repository 103,919 of 105,824 parsed
declarations have literal docs. The others have 1,902 inner module
docs and three included READMEs. All 1,300 block-local declarations,
115 integration digests and staged patch replay passed. This
inventory cannot establish semantic coverage. Full workflows waived.

### Cost on this host

Compared ten completed requests, including empty, identity and
time refinement. Full debug records, dispatch counts and remaining
budgets matched in each pair. Allocation measurements repeated
exactly with zero residual bytes after drop. An earlier version
increased peak storage on some requests. Retained the single initial
slot adjustment after remeasurement. Six alternating release pairs
on CPU 8 under shared load gave these median changes.

| Case | Time | Requests | Allocated bytes | Peak bytes | Retained bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| 32 stationary leaves | −31.4% | −1 | −96,776 | −95,919 | −96,768 |
| 16 leaves, 16 prefixes per cell | −3.7% | −2 | −72 | −32 | 0 |
| Five attempts, x′ = t | −2.6% | −1 | −1,544 | −687 | −1,536 |

Development text, data and BSS together changed by −4,116 bytes
for the example and +4,092 for the probe. File lengths changed by
−1,672 and −1,264 bytes respectively. These are local measurements
of the selected workloads. They do not establish a general speedup,
serialization equality or shipped binary size.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-reachability-20261230` at
`e8df6309d8bacf785d260206c3921d3149ffa1d8` retains
`docs/evidence/2026-12-30-reachability` (119 files, 666,676 bytes,
digest `be9630a1f635d3196e79922c06e915579739c75898413ca17ef89a00490f6f1c`).

## Taylor projections and bivariate bindings (30 December 2026)

### Reproduction and changes

At `f1808e225` the selected Taylor and dynamics baseline passed 124
tests. Four new isolated allocator tests aborted on 144, 608, 96 and
144 byte requests in affine grouping, noise selection, residual
projection and the empty query. Three more aborted on 16 byte power
copies during polynomial, composition and join queries. Bivariate
compilation aborted on an eight byte binding even with zero outputs.
Fixing only that copy exposed a 32 byte output allocation failure.
The owning layer is Hypersolve's expression program, including the
quotient compiler used by Hyperbrep (P4–P6, P8–P10, P30, P35–P37).

Affine grouping now indexes borrowed sparse powers with the existing
short and hashed memo. It reserves a lower bound from the terms per
source output, capped by the stage's entry and work limits. The
translation group exists even for a map with zero inputs on a
nonempty domain. Source order determines coefficient placement and
canonical power order determines projection. Map composition and
residual projection reuse scratch space across coefficient columns.
Noise ranking keeps its tie order and work charge,
evicting the weakest entry before inserting into a full ranking.
Refused table storage propagates through `TaylorAffineError::Taylor`
and `TaylorError::Expression` to `ExpressionError::StorageUnavailable`.

The regression projects `(2x+2y+z+3,x+y)` along `(1,-2)`. The answer
depends only on `z+3`. Coverage includes the indexed path at order 33,
different capacities, duplicate residuals and empty inputs. The added
noise dispatch counts also pass on the parent. Polynomial queries now
borrow the retained powers and reserve parameter and result rows
fallibly. Nonuniform point queries and empty subboxes exercise raw,
composed and nested joined models. These changes leave polynomial
construction, shared owner allocation, scalar payloads and the cost
of recursively consuming or dropping long histories open for review.

The bivariate builder copies both axes fallibly and reserves output
slots after building the common denominator, bounded by remaining
work. Each output pays its existing charge before insertion. Tests
interrupt allocations and work, retry with the retained inputs and
check empty output and nine ragged numerators, binding order and
the denominator guard. The mixed radical fixture has bidegree
`(34,3)` and total degree 37. At `(2,2)` the guarded quotient must
equal `(2^37 sqrt(2) + 3)/3` by strict comparison.

### Whole-file review

These 21 versions cover 9,747 lines. Matching explicit digests now
include the Hypersolve expression program root and its source tree,
the `program_*.rs` integration tests and the `taylor_*.rs` benches.
This records source review for those paths. Expanded configurations
were checked separately as described below.

- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/affine.rs` `d90c7ea626def3fe4e692df2a1afe77401dce479f2db062427d4a0cf8a02b89e`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/affine/noise.rs` `e07b2d285004e86562cf3c6ec5129142650b9cd56453eab0efd5a5b84b7e82b9`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial.rs` `9c93a8ba94870fe3da6d9f496630d42b3f1626ae3e86202dbb2dd7959bbc28d1`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/combination.rs` `89e6a699ce05062037b102848734a609405d77feb08e0dbdbe6cb01fd9650fec`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/composition.rs` `a522c2438a604116af8391664bc15d2718ac592f27e440420ed14170e65f18b6`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_noise.rs` `2332cc9080307a211af0d1641185bafebff682129e8d45218acf35c320477fa4`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_affine.rs` `58e068aa25c0e0a3640e3d0b7a1c4db38c852eb094c1cbad65c9118597724071`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_polynomial.rs` `dd692542abe92a88f2a7a8ba187cc837007cdaef62574b21634b9d368d95111e`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_combination.rs` `0449045d852ba2d777bf49786daf77d0fb6a6c065508840c5b3e630c56c70449`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_composition.rs` `0ab29649dd9697d10ba797d0f17aa5d7cd197d05e61d7a99a82a817289b2449b`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/expressions.rs` `3b4e7dffb9e39a861e80b4eb63e997dd298382efdf0e5fc1386608094acbbcdf`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/adapters.rs` `fd632b5a507aedf9885015be7a05fc3e32b9ecaaa963597ad423740b6b4b931a`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor.rs` `add6636e76243f4a51d350d00cdf3899b4c32ca5cd22071aae702638c261ce2e`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model.rs` `5e7c50a89491853447114aeb0ee7812fe98808672d9d626744b931474965f798`
- Whole-file SHA-256 `crates/hypersolve/benches/taylor_noise.rs` `44853366fe1160017e28ce35f62f9386834ab461a53aaf15312d91c5322ee4f2`
- Whole-file SHA-256 `crates/hypersolve/benches/taylor_combination.rs` `52886efd852899898b96877d688818643a0dad4b13bb74cb52bf9a80166db41e`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/bivariate.rs` `c6c4279cb80ec636569244925c04bf5c06a025e0f591ddcc2fbf5375b29c2791`
- Whole-file SHA-256 `crates/hypersolve/tests/bivariate_expression.rs` `e096d438a2ceef9dcbfd297c18c538356fa2ca40a589d45f12dfe16ee3869ab8`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/dyadic/matrix.rs` `672e48156b39a89944eb5e712f73fafc31471ab578cb39f262dc4bf5ec8b03f2`
- Whole-file SHA-256 `crates/hypersolve/tests/jacobian_matrix.rs` `9f02705bf5c490da84f7da7c2acdf54f501f17eedbea9755267fada21a48d681`
- Whole-file SHA-256 `crates/hyperbrep/src/geometry/interval_ranges.rs` `55715365a4aae1a3278c1740313e380723f3ab787f2b6c0c5c030787243ce531`

### Checks and limits

The stable Taylor run passed 1,415 tests across 47 harnesses including
feature subsets, doctests, Hyperdynamics and certified flow. Checked
the validated consumer and ran the affine, noise and flow examples.
The dispatch rerun passed 384 tests. Release passed 461 tests and
24 benchmark smoke cases. The later quotient run passed 394 tests,
including 363 storage tests, six quotient tests, seven matrix tests,
one reduced-feature storage case and 17 Hyperbrep interval range tests.
All five reduced-feature quotient tests passed separately. Ran the
surface range example. Formatting and warnings-denied Clippy passed
for the affected scopes. Counts overlap across configurations.

WASI passed 105 direct solver tests with 12 fresh replay records
across four parents. The 21 expression storage cases passed on both
WASI and native. Hyperdynamics passed 248 direct WASI tests, 21
fresh replay cases and three native checks. The separate Taylor
runs preceded the independent bivariate change.

Nightly public and private Hypersolve Rustdoc passed with 2,310
fields, 1,359 and 1,667 derived methods and 1,098 and 2,456 linked
pages respectively. Expanded test inventories matched the listings.
The Taylor run passed 458 tests across eleven harnesses and the
quotient, matrix and storage rerun passed 376. Hyperbrep private
docs built with interval ranges. The repository scan counted
1,300 of 1,300 block locals and 103,940 of 105,845 declarations
with literal documentation. The other declarations resolved to
1,902 inner module records and three README inclusions. All 115
integration hashes matched after updating the tradeoff entry.
These checks leave full repository review and feature coverage open.

### Paired release measurements

On an Intel Xeon E5-2680 v2 with Rust 1.100.0, compared 35 affine,
composition and noise cases, 16 polynomial queries and five quotient
graphs. Debug records of results, remaining budgets and dispatch
matched across each pair. Two allocation runs agreed on each side.
No measured request count, cumulative bytes, peak or retained bytes
increased. Each result released its measured storage on drop.
Six alternating pairs per case on CPU 8 gave the following changes
in median time. The first run covered Taylor only. Both runs used
a shared host. The last three columns give repeatable allocation
differences from the parent, in requests and bytes.

| Case | First | Repeat | Requests | Peak | Retained |
| --- | ---: | ---: | ---: | ---: | ---: |
| Affine order 64 | −4.7% | −3.8% | −9 | −7,112 | −10,056 |
| Nested query order 1 | +5.1% | +5.5% | −3 | −360 | −72 |
| Nested query order 16 | −10.7% | −10.2% | −78 | −360 | −72 |
| Empty quotient list | — | +3.7% | 0 | 0 | 0 |
| Nine quotients | — | −0.1% | −2 | −56 | −56 |
| 64 quotients | — | +3.5% | −4 | 0 | 0 |

The median across case changes was −1.3% in the first run and
about −1.5% across the expanded run. The order-16 composition
query fell 11.6% and 10.6% respectively. The nested query used
29 requests at each measured order. Combined development text,
data and BSS changed by −4,112, −4,084, zero and +12 bytes for
the noise example, affine, query and quotient probes respectively.
File lengths changed by −6,440, −7,784, −992 and +2,576 bytes.
The probes establish neither a general speedup nor a total resource
bound, serialized equality or shipped binary size.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-terms-20261230` at
`3efd216551d548dfa9761c2e07e3e140a940853c` retains
`docs/evidence/2026-12-30-terms` (160 files, 813,436 bytes,
digest `c0f8bd0bda3a6dd9cfd74c51ab90d27f2ad1d6dab8ca51f25c3ee5ed97b44b39`).

## Polynomial histories and local derivatives (30 December 2026)

### Reproduction and changes

At `d084a56af` the clean release baseline passed 395 tests. With only
the new tests, six isolated processes aborted on refused allocations.
The first four needed 16 bytes for the polynomial owner, four for a
composition binding, 32 for join slots and 72 for the image center
in apply. Product Jacobian construction and the second normalized
coefficient of a square each needed a 48-byte derivative box.
The first table fix exposed the same box through apply. After fixing
the graph path, the square still aborted on a 104-byte rational owner
for the divisor 2!.

Hypersolve owns these storage and derivative paths under P1–P6,
P8–P10, P30 and P35–P37. The regression tests interrupt the observed
allocation sequence on the integer fixtures and check typed storage
failure, cancellation and a successful retry. Polynomial errors retain
the Taylor and expression causes through `StorageUnavailable`.
A failed operation must leave the source and earlier evidence usable.

Polynomial construction now groups terms by output, accumulates one
row at a time and reuses power merge scratch. Small sorted tables
accept ordered appends directly. Interleaved insertion can switch to a
fallible index at 32 entries. Distinct keys return to canonical order
before bounding. Addition follows encounter order, including terms
that cancel exactly. The order-seven product regression checks all
36 retained and 84 discarded keys, the enclosure [−2, 4] for the
expanded square and nine exact point boxes. The two pure squares each
range over [0, 1] and the mixed term over [−2, 2].

Shared owners now cover polynomial values, histories, stages and
generated certificates. Composition retains the supplied handle.
The [migration](../MIGRATIONS.md#inspect-retained-taylor-certificates-2026-12-30)
describes read-only `TaylorPolynomialTerms` and the borrowed
`model_map` result. Callers use these interfaces directly.

Local derivatives use borrowed formulas and the graph importer.
The first attempt preserved result bytes but changed dispatch.
Sharing the symbolic arithmetic simplifications restored the original
predicate order. The local rule test checks graphs and remaining work
against symbolic derivatives in 26 operand cases including both signed
power boundaries. Machine-sized factorials use the integer rational
constructor. Larger factors still use exact big integers. These tests
leave scalar allocation, caller-owned expression trees and arbitrary
join depth open.

### Source review

The evidence records 9,565 lines in 20 reviewed Rust files,
including symbolic and Hyperdynamics consumers. Whole-file versions
track the reviewed sources separately from generated documentation.

- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial.rs` `2c796ab8fb65c276a8fd2347b287bc17d62f58ddf3906f883db5c8b100bf414d`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/combination.rs` `40f03cf7b49691c37a8337f8506e11ecbd0035633fbdd21b5a3fc6a725b3700a`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/composition.rs` `deb12f4f8aacf4b158224cfa0739ef64d87a7f3063b31092af688a0a12128d55`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_polynomial.rs` `7d735cae67496840152de7f25d9d67ffde9c1534f905c0c8170f9c22e8c1f708`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_combination.rs` `c9f4966021a1ab96218fb5e7c5bc19a7e213e6c6a5ba3acf46e84891a3f3b389`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_composition.rs` `04a6786490a8cf322c7a69dcd217ce040f4e4bc20d9287d8f916cdeadba89fdf`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/adapters.rs` `24444b8bd7d082afa6a6d7a40605b35d7332281ec20470d2f75d1f76ded24782`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/terms.rs` `65c2512283ec73de800c2c5a76601edbcd0348fdf9aaec7f1f03d5370f3664cd`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor.rs` `b555cbae3b2da70f7fb09c50b9d9d76a7f5cb370df7b39f37a8e3852f34be3eb`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model.rs` `1141f382cee55a132db4af7609efe59755bde7c0d09a5296e16c5ba4f2b36ef7`
- Whole-file SHA-256 `crates/hyperdynamics/tests/field_taylor_polynomial.rs` `124c4ffbef75bf629ae981b7905d9c312485b28e754ebf04079d6c3601858596`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/expressions.rs` `b1748d61bd636d143bbfe24d14bfd498a060acc15f2ef90f68402f6fea6fd0dc`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `40817c422979586a9d38fb1291246246d0463242ba67f99bb4c06a4f1a00e158`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/jacobian.rs` `df41358e9a53f0e7947e57720a3637e66c9729b4eef47e5d5bfd680c2e856dd8`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/jacobian/local.rs` `6fe21b869deb51c7a0517286f7935f82c88cb042d11dc36695b80f3fb060c6a8`
- Whole-file SHA-256 `crates/hypersolve/tests/program_jacobian_trace.rs` `7cc86b5237116b5a3b0b796cf22b7bd03b18f3a4cf8e202c4d961380034c5083`
- Whole-file SHA-256 `crates/hypersolve/tests/support/jacobian_trace.rs` `b98c523b9c34a9b1d362d0c9f97f14839454a02080f15a45f93f74962bb28025`
- Whole-file SHA-256 `crates/hypersolve/src/symbolic.rs` `299b23705e7a936cc3dd894e198ec535b646721f7be16d1add58a9deaf2e5a36`
- Whole-file SHA-256 `crates/hypersolve/tests/symbolic_power_boundary.rs` `2d43b90b71ae3c489b48196fdcc376ab3a4a137c46bd53bb9b79e09969c440df`
- Whole-file SHA-256 `crates/hypersolve/tests/symbolic_inequality_jacobian.rs` `3c69f9160c38fa1485292518cc0b239707c4a88c1e5dff5d6e9b8c2af2a22c3c`

### Checks and limits

Stable passed 1,535 test executions in 46 harnesses including 749
Hypersolve library tests, 370 storage tests, feature subsets, doctests,
Hyperdynamics and certified flow. All-feature all-target Hypersolve
Clippy denied warnings. The validated consumer check passed. Twelve
more harnesses passed 92 tests across Hypercurve, Hyperbrep, Hypersdf,
Hypercircuit and no-default-feature symbolic cases. Release passed 495
tests in 18 harnesses and 18 benchmark smoke cases. Counts overlap.
The owner waived full CI. No toolchain change was needed.

Nightly all-feature public and private docs passed with warnings
denied. Checks covered 2,322 fields, 1,361 public-build and 1,672
private-build derived methods and 1,098 and 2,463 pages respectively
with zero link errors. Fifteen expanded integration suites passed 488
tests. Rendered checks covered the term and model accessors and the
private formula, owner and accumulator. All 115 integration digests
matched. The inventory found documentation on all 1,300 block-local
items. Of 105,905 parsed declarations, 103,998 had literal comments,
1,904 used inner docs and three used README files.

Solver WASI passed 112 direct tests and five parent cases with 13
fresh children and matching records. The native thread control and
28 graph storage tests on each of host and guest passed. Dynamics
passed 248 direct WASI tests, 21 fresh replay cases, one native
thread test and two native platform tests.

### Paired measurements

On Rust 1.100.0, Xeon E5-2680 v2, CPU 8, the release probe compared
construction, point query and drop on identity, square, composition,
apply, join and nested join. The seventh case built and evaluated
the second normalized coefficient of a square. Each used parameters
1, 2, 8, 16 and 33. All 35 result, budget and dispatch records
matched. The separate derivative probe matched both STRICT and
APPROXIMATE_512 trace fixtures and 42,668 bytes of serialized
definitions, values and certainty records.

Two allocation runs agreed on each side. Requests, cumulative bytes,
peak additional bytes and retained bytes never increased. The live
delta after drop was zero throughout. At order 33 composition went
from 198,945 requests to 14,425, from 14,080,291 cumulative bytes
to 2,375,155, from 2,293,692 peak bytes to 1,649,612 and from
2,274,020 retained bytes to 1,627,460. These figures exclude allocator
overhead and the prepared inputs.

Each timing run alternated six pairs. The median across per-case
changes was −6.7% (−25.2% to −1.4%), then −1.7% (−58.4% to +34.3%)
with concurrent builds and −7.3% (−24.9% to −0.7%) after they finished.
The order-one identity took 34.3% longer under load and 2.5% less
time on the last run. Development text, data and BSS grew by 8,200
bytes for the query probe and shrank by 8,200 for the derivative
probe. File sizes changed by +24,528 and −7,912 bytes respectively.
No general speed, shipped size or total memory guarantee follows.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-history-20261230` at
`d1deb1bf149006aa3723320064adeca4ecc38953` retains
`docs/evidence/2026-12-30-history` (115 files, 1,108,533 bytes,
digest `b6b11459162ca3910b9e7aa32263cd83fad0745e0ac0f160d6c4911f03e59b77`).

## Nested Taylor joins and fuzz inputs (30 December 2026)

### Failure witnesses and repair

At `32a7583f5` the release Taylor and storage baseline passed 403 tests.
Adding the small-stack cases exposed three process aborts on 128 KiB
native threads. A one-row identity nested in 256 zero-row receivers
overflowed during construction and query traversal. Two empty-product
cases with 4,096 additional joins isolated formatting and final release.
The initial sink skipped formatting. The string test forced it and
reproduced the third overflow. These are Hypersolve P6, P30 and P35–P37
witnesses for finite certified histories.

Queries now suspend the receiver and visit each projected operand
in order. The first suspension stays inline. Additional frames use
fallible storage. A join preserves the receiver's rows and intersects
the appended polynomial plus its residual with the child's result.
Empty boxes keep their arity and avoid child evaluation. A nonempty
zero-dimensional box with no outputs still visits both occurrences
of a repeated operand. The separate depth limit and retry procedure
are in the [migration](../MIGRATIONS.md#budget-nested-taylor-joins-2026-12-30).
A suspended query counts as one entry. Its tables still have stage
checks. Aggregate live memory across stages and scalar work remain open.

Maps, compositions and joins now carry mutually exclusive evidence.
The final owner releases nested generated operands iteratively, using
the storage of each detached range to link pending histories. Debug
summarizes the source, stage count and range. The retained graph remains
inspectable through the model accessors. The new tests check the 255
and 256 entry boundary, exact work and one unit short, original pointer
identity, cancellation and allocation refusal at each observed request
on the integer fixture, retry and zero allocation during branch release.
A separate stress probe released four branches simultaneously on
128 KiB threads for 32 rounds. Each round restored the original source
reference count. This covers join depth. It gives no arbitrary scalar
stack or general concurrency bound.

### Input replay and source review

The 69 Hypersolve fuzz entry files use nine source forms. The archive
reconstructs each file byte for byte from its header, module, input
type and body. Reviewed the individual descriptions, module paths,
typed array decoders, short-input branches, optional tails, custom
callbacks and generated driver contracts against the locked packages.
The new docs include minimum lengths, ignored bytes and default values.
For example a four-byte pair of signed words passes the length check,
then the array decoder replaces the second word from an empty tail.
A fifth byte supplies only its low byte. The registry tests preserve
both signed and unsigned examples. Actual debug-file output and
normal execution agreed with the expected paths on nine fixed packets
across three binaries. This was deterministic replay.

The 86 listed versions cover 5,370 lines, including the revised Taylor
code, the entry files, registry, benchmark and selected assertion bodies.
Other support modules still need whole-file review. Generated item and
packet checks are separate from those source reviews.

- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial.rs` `e4562de6c6fa4704b165679628edebc2a4a73fbeee57b405057fdee8b7af89bc`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/combination.rs` `c3676114c8951798b959f58ce4c7ae67bfc01d97ab9c7c7dc9a35476859bd570`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/composition.rs` `fc942b43c5105fdc3048e4b9f03a0f4af0f7267e985171be3e955b2c13496394`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/query.rs` `deba14e51577b4a38f7563dbab52ce29c70750eb53ae803e94c9bf96a3c35e35`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program/taylor/model/polynomial/history.rs` `1270699bfea828cc7dae5577b396af361e241e924cfe1859a82ada2d9e72b6f1`
- Whole-file SHA-256 `crates/hypersolve/tests/program_taylor_combination.rs` `f87eb2a3e19565d41a9ed0e033120fefafa5bc06c6935fbf9f52c21fbff66d9c`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/adapters.rs` `ca80ee0fa9b44a611b52f2d1e95e697d91bf899ebe568c24211a914c78850f65`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/active_set_quadratic_regeneration.rs` `7f92e49b109d39385cdef45b5d44c6ab8d29bf82e4ee646581af350b920c3469`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_binary.rs` `8179682cd2dbf4c8803aa8366e7a6b200e2991d2eb34c1c014357a40b02c20df`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_difference_comparison.rs` `dd7844d58d167957cd1a92afc8b82e6c425c4606c892836f4053f906d181f930`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_mobius.rs` `5504f21e298bc754a519d78f484a5420f96418816aec8839bff8d9f66df25c4c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_polynomial_image.rs` `614e1cd61483ff125a81fa8e07ba432606baadd80e09c5d745c00cca3be198ff`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_rational_image.rs` `3bcc5378973eb607709dbf79b50aa53cd7a9fe9c8e5cc82ee5534418d36a39d4`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/bivariate_vertical_components.rs` `9d019f2adffb411986f0e04cf3a90124af2541f9e298e708c1330608c0e80f7b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/curve_resultant.rs` `d30bb12d7f5e6f780d9d4f5875592dd9452defc011d0ec5dc7d13b492951fa27`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/curve_substitution.rs` `4aaf1a773ca32425015f9e7b1e6e4e7a6b1f43b803471c2475a882c08306595f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/dense_bareiss_multi_rhs.rs` `c7662398e799ab7e893c2d09070304f760ff4179a4bc3ca5d97bff31a82acebc`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/failed_constraint_minimal_removals.rs` `8c559172700e51f6989ac65fee7b8f1936ce91d326cc0bbddc1f3775478d1b60`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/hyperreal_representations.rs` `2c0dccf7402a32c8e5f45b6d9af5126c19c7ec7ea955e3ddd753ab9aa4446013`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/jacobian_matrix.rs` `2351e0cd78cd812057da60f4c0f2c371ed332b0d7f541551f9a3e51f6d0e5a6b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/modified_newton_bounded_quadratic_seed.rs` `865a13cfc6524e6cbdf6543e19931c28a954668e6ce4e2d347f2ba9a444b6a97`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/modified_newton_bounded_substitution_seed.rs` `34a0a63131b13187a2c152aff0c113ecd5a0e2b9fab7f95bd384a809f9e473a7`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_arc_tangent.rs` `7662e9ceb1c9092d9833174e3b9579e499b087e3688f077d827f33292bc01e72`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_cubic_second_order.rs` `34b66ab2e9e52ade7002d40257761155ed369ef0c7454093d7428bff7c7bc6e1`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_cubic_tangent.rs` `3895974e9211300935093171cb99d1f1de19c3890e4d97f3d623f2fe4491cd74`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_line_tangent.rs` `e0e293f3282d68b0b2089defab37c375667e8ec606b7e01443e0dd8d6f77ac44`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_circle_circle_tangent.rs` `416d9b2e04904c2defa78dd476c3b20cf5084153bd0513cc08370d7c5cd498d4`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_concentric.rs` `511fbdfb8bdf7b58b212ea74645c479790c72e1e3dcd6bd9b15669f596a4187e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_cubic_cubic_c2.rs` `c6ef2114500f01c348c466d0f73e4b3dc9a68e76d44658d2a51122dd0872dc80`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_cubic_cubic_g2.rs` `b4f6feaa7193db37498f195545fa00a5afa9e2d67f9013c330b04e3172a72570`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_cubic_cubic_tangent.rs` `f9d45b30f6e3d4bd62c178bee913b0b19ea73118242a9f824191c8f613a7ba6f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_cubic_line_tangent.rs` `fbdd34abb4c6cb94c5c6aabb918c33272ea7bd1b8b3fb6cd5bfeba42b9c3903e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_failed_constraints.rs` `7be7422de731be5d105b57541fb27bd074be20fe0126753ea2842ed1b2ed84ca`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_line_arc_length.rs` `d12e81663b5fccb1f3b9339a35cf80a0a771cdd800e019ab09badb74778c4b36`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_line_arc_sweep_length.rs` `bd6b3ac5d7b094858c160786a1ccad85d9924d4c7c69f0e0a4ab330c9f5c2b82`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_oriented_angle.rs` `5c27e955b72c2b1e1769cbd739680d983b344522c98663fe4f919a3ecbab5394`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_point_line_incidence.rs` `f066ff7d69ae563992cf810e5359e2830b41ac3378cc012c7f32c31b1e63032c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_point_on_arc.rs` `39a4049752baacb0bd337c9f81776ca9d48a89000ca314af60bda3b4ad8315e6`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_point_on_cubic.rs` `e7fbf599cd29ec6168276a32bc730a2510d04223a52831c819b92ea155b3a762`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_arc_cubic_curve_second_order_contact.rs` `aca8e27fc1eadee0afae46417acb3198b3f2f6dce9ada01cb2f06acde3242c63`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_arc_cubic_curve_tangent.rs` `952472766882e2bd8d488a8d24da9c6c89ce8c69b3636cea011b749f5e44a3bc`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_arc_line_tangent.rs` `365c557fd1457c879d49731f974e3281a895b571816cf6e0f13ce4e266db9c08`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_cubic_curve_c2.rs` `e9383cc67426fcc16f50d097ddd6360efbf074b532b3eec21f806756a88032aa`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_cubic_curve_g2.rs` `09709423a5ddbcc6b0d568c4bf7f569d6f6886eb926b2e1f8066eb7240adde96`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_cubic_curve_tangent.rs` `62769a902a044993ba5637d163c6805c1b0f63dd50db3886c5fcc03a5372bc0b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_line_tangent.rs` `6da61ecd6bff6e564d16e03d0c2304f9a4d00ceb5f3e0a43c70862c5338a8eef`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_line_tangent.rs` `724e1f8f0e05f8a914702ae2be07871013f9bd2474120b5ba10f37c6d509d5c8`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_distance.rs` `965ec991ce768ade91bb8bb3996dce7cb9fbe5000a72d5f5e790759ff90ed7c5`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_distance_range.rs` `36d53273f228ab2c840daf3e8b0df24de17c1314d32f70d8d583b36b4a66b630`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_equal_length.rs` `ee76129ad807c06e834520fd9f7b104395fb5d7b3b8d4fc32ccf2013bb5ca7e8`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_equal_point_distance_point_line_distance.rs` `99bdd789e192da937496f953cc2598042f61366a415a35d79f9343f96059ccbe`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_equal_point_line_distances.rs` `1c9a06a585442377404bd37adb411aa1c119a2fc54485a37b39932f1f9b994b0`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_equal_point_point_distances.rs` `359ebd0a3540c6bd51fa661ecd67a7b65cc634dabc52d2b7b0ea6301fd1697f8`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_length_difference.rs` `1eef5be59fa2dd2370486263fc82e05e363c97fa5988929f683b81f85bdcb791`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_length_point_line_distance.rs` `837efa7af489da723edd43abdff3d34046a16c1b263828ba9b0707ea379be18d`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_length_ratio.rs` `7dbe55bae4b9aa441acac05741951da578ad999e11906bfc5b9ab4077c0cb5a8`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_arc_sweep_length.rs` `931923be3d165476c847ee0786877086ed298832eec89bc6ad1766bdc9f3c0cd`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_circle_tangent.rs` `cc29bfb84655d6e13759eba845a79c427a0014c0fc762d93105e81dbb306e12f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_length_range.rs` `ec866c48f68b5a10834a7f0b7111043447c8587553d6dbaa7bf463b61597a56b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_orientation.rs` `a4be984082aee598b1d954fa45e5da833bd0c4659f181bff84398eb52857d498`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_radius_equality.rs` `360d273d61dc50ac6257071f67a8a85f8da46bc9636d170e68c1fcaf981a407f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_symmetry.rs` `55628fd15759326008d4694f4b0ecbe04d7af10201b36c762e2d4cb74d2be25b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_oriented_angle.rs` `27e3f46a50b6dc19e002614327acf12b691a1943cbacc5fd65b22dc89354db95`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_concentric.rs` `5dcec034bb55c98554d5fd5d776a5c0706bac2d61927e953649318b80d1388d0`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_distance_difference.rs` `a5ca8b10adc6f4a2a4d3fe7b0c2d4e00e1210766542e8abbff64b12093adaf7a`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_distance_ratio.rs` `0b99b7ed9f795e7ef823c3c7a34aae78b3ae0844ae025d6e3da113a2952b9b0b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_line_distance.rs` `c7e1c57aa1ba5aa08d4520a3c5458b907eae90f22040ec85317ec19fafce4ff9`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_line_distance_range.rs` `5ab39a0db13f695bbf3d51c3e50c1762072ba19127504b1ac7db2d1bd1293f7b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_line_radius_equality.rs` `fd7e0843c104b3962f55c31a5f9fcb00c50b397b09d727ffe13ee05c6adb5f1c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_on_arc.rs` `b7c2f4bacb448d49af341d944ca6bf137d4e8fbfa8ba77702fb059f449c00e9e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_on_circle.rs` `591164d78c109ce1a586289bda379fee5a5076100ea638d86d59f0607399eca4`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_on_cubic.rs` `ea0a78f11e611706ff4377292e9354b6848a7e0af424ebe160c171a6485588b7`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_on_cubic_curve.rs` `fe65a0a498b10575e0bba5555f26bf588547f7f6a2da5ee2f3ac12550007e4e8`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_point_radius_equality.rs` `dc91763f9ead3f3caa41dec30e235f5f80073ba1308924973b76d34fb36b400e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_workplane_symmetry.rs` `5400af5bead4d51160cd98505296fa779d20d4bc38013ceae51d2ea0058913b3`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sparse_pattern_preserving_bareiss.rs` `77e3e6ca797f7bbe008cb2c2055d00141185cfa09ad96544d38fa69c276de75a`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/mod.rs` `0784d0ea17cb89f060f3a3fcdc53eed3464ed23b8a5e7710417f0152cf8fd849`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/jacobian_matrix.rs` `1c3a8a17c858ab3244c46d7b79c93300a7987c11e61a1c8ae13ff1bbded602ec`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/vertical_components.rs` `dab08934317e98e7fea25b8e370ce069331e13ec99c2ec7f9cf59d82bd9e0e13`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/projected_cubic_g2.rs` `79759f54febf4bef25760c5191435d437535f1436e1668940c97208b35d2529c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/active_set_quadratic_regeneration.rs` `1c28d7eeeb2453c3bc4bb6e6988286697b3ab9c2cd10acccfc2b856dc5447d1e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/algebraic_difference_comparison.rs` `36420f296c60bdd0adbcfd04fce15c7b6bcb96d2e12316c9ed8bc9366c475c31`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/dense_bareiss_multi_rhs.rs` `36ce5ffa20fa6804a2119ce4d1eb00cb59275705c44d1451b379411b9f987c48`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sparse_pattern_preserving_bareiss.rs` `6642b214f0bef1663bbed38af316498218e165be82763f1a4491150f7a183c83`
- Whole-file SHA-256 `crates/hypersolve/tests/retained_fuzz_registry.rs` `312341ef7b12a90fe62f24840634bb70c2037da6934ec9e32759cd818032335c`
- Whole-file SHA-256 `crates/hypersolve/benches/retained_fuzz.rs` `a58dbf0536f58248faa5cd99ca8ae255fd492dd94d62641db3c2a9808ffe17f2`

### Checks and limits

Stable passed 1,950 executions in 50 harnesses including repeated
storage and Taylor runs, all 749 Hypersolve library tests, Hyperdynamics
and certified flow. The validated consumer build passed. Release passed
500 tests and 18 benchmark smoke cases plus both expression examples.
The registry separately passed five tests and exercised all registered
callbacks in each of two release feature configurations. All-target
all-feature Hypersolve Clippy, the three minimal Taylor library variants,
the fuzz binaries and formatting passed. Stable provided Clippy because
the installed nightly lacked that component. The owner waived full CI.

Nightly checked public and private Hypersolve Rustdoc, 2,330 fields,
1,360 and 1,670 derived methods and 1,098 and 2,468 pages respectively
with zero link errors. Private docs also built for the three Taylor
feature subsets. Fifteen expanded suites passed 493 tests. The registry
passed five more with matching registrations. Cargo's direct benchmark
documentation attempts lacked the selector or development dependencies.
The successful private benchmark and registry checks used the real
compiler arguments. The fuzz manifest passed all 69 private HTML and
JSON comparisons. Two derived methods on the representation input
were verified separately in the binary, benchmark and test views.
Rendered checks included all 69 added input contracts. All 115
integration digests matched. The inventory found 1,300 documented
block-local items and 104,027 literal comments among 105,936 parsed
declarations. The other declarations used 1,906 inner docs and three
README inclusions.

Solver WASI passed 97 direct tests and four parent cases with 12
matching fresh replay records plus 29 graph storage tests on both
guest and host. Dynamics passed 248 direct WASI cases, 21 fresh
replays, one native thread case and two native platform cases.

### Matched cost

On Rust 1.100.0 and Xeon E5-2680 v2 CPU 8, the same 35 release cases
as the preceding entry matched by public proof inspection, ranges,
budgets and dispatch. The proof probe visits generated operands and
product evidence independently of the changed Debug representation.
Each allocation sample covers construction, point query and release
or the separate coefficient control. Prepared handles and allocator
overhead are excluded. Two samples agreed on each build.

The initial implementation retained 24 more bytes per model and made
one extra request in the nested case. Combining the stage kinds and
keeping the first suspension inline removed both increases. A separate
release link still cost eight peak bytes in some cases. Reusing the
released image storage removed that increase. The final models retained
eight fewer bytes each. Nested joins saved five requests and 528
cumulative bytes. No measured case increased requests, cumulative
bytes, peak or retention. All live deltas after release were zero.
Deeper query stacks can allocate beyond these shallow measurements.

Across six alternating pairs per run, median time changed by −0.1%
under load (−2.4% to +4.7%) and −4.5% after builds (−9.3% to +1.7%).
Order 33 composition took 4.7% longer in the first run and 0.5%
less time in the second. Development text, data and BSS grew by
8,208 bytes in total and the executable grew by 9,208 bytes. The
measurements establish no general speed or shipped size guarantee.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-joins-20261230` at
`3ebb731572bc886332947bfb25d966beac681e2e` retains
`docs/evidence/2026-12-30-joins` (126 files, 999,536 bytes,
digest `a81acf232ec20efd2be05dcc9114c5ee174bf1fbd7b72e4c9e162bdb23aebfe5`).

## Hypersolve packet assertions (30 December 2026)

### Reproduced failures and missing checks

On `18d2bf49d` all 69 benchmark callbacks passed a sample of 4,624
packets. A complete 15 × 15 × 4 arithmetic grid found one false
rejection. Bytes `0e 08 00` select √16 + √25. The first midpoint of
(2, 16] is the exact sum 9. The binary fuzz target asserted absence
of a witness and exited 77. Both new registry regressions also failed
on the original callback. The fault belonged to the test.

The callback now checks the selected value against an independently
derived polynomial and the existing test oracle for local validity,
containment and distinct-root ownership. A rational factor with a
known simple root may be reducible. The fixture derives the identity,
while the oracle checks divisibility and signs. The midpoint case
requires the point witness. The other completed cases still check
the observed interval-only representation.

For 2 ≤ a ≤ 16 and 17 ≤ b ≤ 31, both signs of √b − √a lie in
(−7, 7]. The extra positive difference belongs to the sum interval
exactly when b − a − 4 > 4√a. Equality at the excluded lower
endpoint leaves the sum isolated. The grid expects 105 additions
and all 225 subtractions to report non-isolating intervals. The 120
other sums, 225 products and 225 quotients must transform. Polynomial
point images must retain their integer witness. Rational point images
must certify a vanishing denominator or retain the quotient. For the
separate positive image y = (1 + √2)/(k − 3√2), k from 11 to 26,
the quadratic follows from ky − 1 = (3y + 1)√2. Its other root is negative.

Replacing a proved incidence violation with a bounded unknown and
adjusting the counters let four original negatives pass. The revised
planar and projected callbacks rejected all four mutations, including
collapsed directions. The shared check now verifies the exact row
count, expected violation indices, all other proofs and report totals.
The tests include a diameter shift that restores one circle or
acceleration equation while other rows remain violated. Projection
can collapse spatial directions even when the heights differ.

The Hyperreal pair check also accepted √2 and a rational endpoint of
its enclosure despite certified inequality. That regression now
requires rejection. Only two inconclusive queries allow an overlap
check. Overlap alone leaves equality open.

### Whole-file review

The 85 versions below cover 8,080 lines. They include 63 remaining
support files, 19 revised fuzz adapters, the registry module and
its integration tests, and the shared represented-root oracle.
The callbacks cover finite arithmetic and policy decisions, elimination,
solver diagnostics, projected constraints and planar contact. Seed
convergence and compatible enclosures remain limited observations.
The registry tests exercise the locked decoder, including its final
word replacement. These records complete the current Hypersolve fuzz
Rust source inventory. The production solver needs separate review.

- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/algebraic_binary.rs` `2845e6e634f4a074c86f63f03ce4da213304e60a6f5361754bc830930c179820`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/algebraic_mobius.rs` `781a2df1f20466afd806991d5383b3fa38748fa8437a83484772e079c473a02e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/algebraic_polynomial_image.rs` `5e72014e2d4dd3a41d1281defd464f7b0b98ce4fb66a797cdec0f26ae21b5a39`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/algebraic_rational_image.rs` `a3f7ffd8520aa6c044a9f8b0e2d8a2839a2b01d4a5a5667ce61d3bf721475558`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/curve_resultant.rs` `30e8fbb8f48744e1cf4002559d42b6e4c8c51edcb77eff3b0dac41b5f7708554`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/curve_substitution.rs` `2b35e2141a07759e3d478e25ad27a0404e54f0e36149456c6866488ee07439c9`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/failed_constraint_minimal_removals.rs` `675a7010fdab728c60a3efca0ffa820174cb749297d17b7d39d16bca2a8e076d`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/hyperreal_representations.rs` `099c3ed4da814275a8a930540000e32eca7404507a152103142fc25c5942d1ed`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/modified_newton_bounded_quadratic_seed.rs` `86cbe7bb7715a97360557b52d5568593daac2683fe16a1c42dc9b51045e1028d`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/modified_newton_bounded_substitution_seed.rs` `b510107aa805ff24a3d911e281d0bb52117c7cf521a335d78db40ba51a9369ac`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_arc_arc_tangent.rs` `2031a451e918f25e48e9812fe2ce65d0e4054704c960ac1065381c35d663eef5`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_arc_cubic_second_order.rs` `f4ccd75b4e443772c8dc7aee33fcb7aeda0f0ab4bc362d3ba5a8bbf4fff3aacc`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_arc_cubic_tangent.rs` `2d241e4b4f47595ce260b8006e063e3171665719f2623e8474bd00c5b737e444`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_arc_line_tangent.rs` `c11f8b41599446d89cae32098adc4640d87e42fc1867633ea4d6ec1a62a0ee7e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_circle_circle_tangent.rs` `eea4c381edc2d9992c2fe3d351ab8f248e7a8584cd55e80f0b7531391384b7df`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_concentric.rs` `b59daebf4cd98f5f1b23e6fb0e6f39662bc820d4865f6cbc0a2fe41034f5ed86`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_cubic_cubic_c2.rs` `60b5287606e0e45a6a0e94abf8023b78e73aaa3624ead095107df2d55ef95074`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_cubic_cubic_g2.rs` `41d2b68e8370be587a17a551dcb669df0396cfe70a9f807d3bf78be44821f7fd`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_cubic_cubic_tangent.rs` `423b7fa1d2022fd77e4331c14a9c8adc5d0b815a424199dceb3d3b27f61701e3`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_cubic_line_tangent.rs` `c92719197bbf999fa22c478cc8334ef2c99d09ca084d6c4c45b231f406512f7e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_failed_constraints.rs` `d306d55b510c5ddd13d1e1e699e73469f2f14ba2327b019255ddb84e564118aa`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_line_arc_length.rs` `e065d0b2dcd05d72b970bc3c00a33cc13a50172b6aec37c2621383cac5f3db3c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_line_arc_sweep_length.rs` `e58627d88ccf38c91d57fa5a09612af48b0c60a6c442305df7389658135af99c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_oriented_angle.rs` `3235a775d4ffb80640e2b0bf654ef3ba1b486e09f14e97fc8483692ac5a2c544`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_point_line_incidence.rs` `78088b4abec7e072a0dd9b412c340b9c5e714ab0a34c8b5350556e820cdceb4f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_point_on_arc.rs` `4ef3563dd7ffe6d8fd90cd4755988185eaf6a463fd09a58bf371e2e49c7f33fc`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_point_on_cubic.rs` `80d7bcc5290f43c73d7b328e3819df132f1237bd9cac661955bef6a59c116bc4`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_arc_cubic_curve_second_order_contact.rs` `44060453674896289c9812b1ced661ac2c45495bcc89976fe586d49f3523adfb`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_arc_cubic_curve_tangent.rs` `2cc6b6dc7417f7a9d6c4db457cb7ee3107c5e0ec1c5dcade9677835afd6902a3`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_arc_line_tangent.rs` `b3eacf58cf27ccbd9c5db1875efc9bcf1be40447b0fb449b506de6a688b1ed4b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_cubic_curve_cubic_curve_c2.rs` `2cfed03dc087e5ec9ebbb9249ac5f6665b7017522d0b493d0e5cd0e980ce83e6`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_cubic_curve_cubic_curve_tangent.rs` `0c0317585f981c1f9f965a61b67aa7ced3c7bdf0717dabed5dfeafd968791118`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_cubic_curve_line_tangent.rs` `ff1fcd92a75cdd34307c4706c32d1a8621293c7c4e3cde9c8e32138da19af37b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_cubic_line_tangent.rs` `700aa67a58b8ae2016f70a5f14977d6997167f600f0aa9faf3f3f267ee068ef9`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_distance.rs` `d286a75a9d8bbbbfb0ab5334eb633423f26105b9f19ef5222795f5dd2f26b575`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_distance_range.rs` `e0ec39bdee1f58b4a51585568cb0250d17dcbdc1f315b58582b1742daf672860`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_equal_length.rs` `f5ac47fd4a63475d117506b142bcc6b2b6175a8862af8119728f7b364091e699`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_equal_point_distance_point_line_distance.rs` `fe805c6445b19dc6d53a8af2e308da032c6c3ab5b452cc427ffa5991b4668c54`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_equal_point_line_distances.rs` `27b373538e2fcff7eb481397480d2175f928929fc92fdf45666a310d5d71a52c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_equal_point_point_distances.rs` `51826f4860cce248ccdf41ee54fed20d338d9e327ab42924c9d410b6daef696a`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_length_difference.rs` `78cd540e25661f5f19790cfabd76ed6541ede13194bd34d60e67d3697c3b9cb5`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_length_point_line_distance.rs` `15bcdaf21105517626e8d750286858da8c62506632c7e0d54341ba8569e58172`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_length_ratio.rs` `90bd28580410d8da6c0870bc2ea3249c2761907535a3e04980f03633368e8c04`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_line_arc_sweep_length.rs` `249e07f30ad5abc34b76aa19fab84e0d85333fe9851e12276547cfd0e9ba0031`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_line_circle_tangent.rs` `1947ff1a03c6c0c6ff6d08e44adea150c552be50f78300773c97d54095d2238c`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_line_length_range.rs` `8aee5b579d655cc2e5a9770b056678712b31c5042f1cfbbac0b87c6dc5233b03`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_line_orientation.rs` `38c215e3ba73a0bdf12503aac0c2e7f28d32685dd2ae15c9b85e53410d15146b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_line_radius_equality.rs` `724751b190bb861d299c31113c07dfdc0a37dbe610eec9fd37333eae640f840f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_line_symmetry.rs` `5494dc9fef7c166055d696bdcf1c99ed170ec81d0a5ada43cb54e364148e9b39`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_oriented_angle.rs` `c2cd1f193cd436b03d2869a8388c995b5e15d62a5b8803ed60afab02b3d5e3ec`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_concentric.rs` `36f1f2f12ab4ad2941279a16b93433bf95339f7a5cb900420fb9259907e8a86f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_distance_difference.rs` `c9abed185b1bc07c92e20f9af8dda41aadee4c09bacbd44a8ec4724c1348eec5`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_distance_ratio.rs` `fbd76d45a90d0b24c859386392f7c4123a9028758513a2a5c108f18440945a46`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_line_distance.rs` `6b9f53c23c129468794fdeadb92cf55c97ddb67acdec75d022a370a3cae42ce1`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_line_distance_range.rs` `226c46fe0cfca15d35cef284fe5061cf02633e34a39180903dcdb56ae7399f43`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_line_radius_equality.rs` `2fb682228dc3e1da4db48d1b2c366984b1291ad409d89716b5d443cc0e2856cb`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_on_arc.rs` `bf70b9393894fc2f5d10d6dae5663442aeecef76d8e3262b4cea77c4b5a6b553`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_on_circle.rs` `2c0614c07a2bbd1da4bb4d3de762babb9672449e4f9256ad82eb47a9ce9d0312`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_on_cubic.rs` `73e4d3b65031e18fcf07203e62a9df981b1b1bf63e919da048fad0cefec76517`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_on_cubic_curve.rs` `c2538977b0247d2549aac656b8a419bfca877039ae52ec28418a62d7aa94d977`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_projected_point_radius_equality.rs` `e68f11a6cb2e3c7e15a060e412531779d5f4e16049d07d1da7e963e4fd719d66`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_replay.rs` `a89ef4b79f81c844dcf9eedf4027809d864eb137cf7acacb8fb2f41a88d4ae7f`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_workplane_symmetry.rs` `e3f85101a7d9e2367de580d56eb6eecd442893909cfed1452eb3a000e19a8907`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/mod.rs` `c7dac4feb7f010d8a2352f5a1205d776ef19cb6f9562182ce1f64ddb6f508298`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_binary.rs` `c1ee9fadde0856beab0adaf96030722385184ac9f5d95ff0da6c566e994ee93b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_rational_image.rs` `fba4a6dec065e9a915af57eacc11c4073fc9c0d8c7fe794ac2144d3fe94b1116`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_polynomial_image.rs` `169b52725e43d147cf0656f4e744139ece7d676181fa7be096b9546a21d5ed47`
- Whole-file SHA-256 `crates/hypersolve/tests/retained_fuzz_registry.rs` `3456bced6208ce7c4b867deed7acdc7f3859593235310bd39f47e9c10f5d1e7b`
- Whole-file SHA-256 `crates/hypersolve/tests/support/represented_roots.rs` `c3bf0fde97f283d746fc59ed2575a771fbfb8e6a9ad4d339918354c2ab494ed7`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_arc_tangent.rs` `44880322ccddd416b6460449b68506948845d7acd8be839388efedeb0630ba4e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_cubic_second_order.rs` `278bb4adbdeb38d691cdfce6bddf3b8055452964cabb35be1579c2bd0ea74a83`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_cubic_tangent.rs` `51453320c8a8809e1a61d79229299f53ae65efef0816130af8e71ed8c271c208`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_arc_line_tangent.rs` `97b77f41b0aa0f256145fdbe9f4cf6edd77e6bf4f2f5ee8bb78e9d825dc1f039`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_oriented_angle.rs` `43858ea079ea709e8511fb40c28aef4818b8db4c8aa0aa4b052df7185d6345e8`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_point_line_incidence.rs` `2c78be56455aeb2c8259c5463ed00a6f6ba9ef024211aebfa46f672bcf64303a`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_arc_cubic_curve_second_order_contact.rs` `f461da102a6313a10f3f5269cf6eac4ab771ac5c2d7e4cca0495b9ef3cd13fcf`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_arc_cubic_curve_tangent.rs` `9b24f8f2385f5d699b0fc9ffea82afce472a52f3a151481f4abf9029aec3cbd5`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_arc_line_tangent.rs` `8c53fe83a425baa2023a5682fbdd4702f9e47a9c76cd1334ab60ebfda3a6a4cd`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_cubic_curve_c2.rs` `590c7dc163a93aec68ddc735abb15155f19a78342ea8ffb062e93e96262f8929`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_cubic_curve_tangent.rs` `219127e5604f8f01ef58c6769ffd0b0804381857ecb5d6a13499f7160cfa8421`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_curve_line_tangent.rs` `15aeb6b315d266b6ad29a7f842a48fb1c5fdee60dfc8d8decc9cb8efcaa3917e`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_cubic_line_tangent.rs` `edfbf90f3804a17bc64a1fe64bfb67e442447ba645f57a35c13b07633d7e72af`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_orientation.rs` `3096d3bccf6fb42f14925e841cbebd49081e0b0312bd9d2d17f51f04670d7357`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_projected_line_symmetry.rs` `4f52ccf69d75baa53e10c367f64e95123c34c29d9a8313ae4ffcbfcdceabbfba`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/sketch_workplane_symmetry.rs` `33a7fa771edf7eb354a4380c1f0d601e623fb83dc3593376f0eb066156760075`

### Checks and limits

Stable passed 568 executions in eight all-feature consumers of the
shared test support, 13 registry tests with all features, 120 tests
without default features and 13 with interval-lattice alone. Nightly
and stable WASI each passed 97 registry and represented-root tests.
These configurations overlap. The release registry, benchmark smoke,
4,624-packet sample and mutation checks passed after the final edit.
Additional release checks included 235 polynomial and 235 rational
packets, 312 Hyperreal packets and 2,688 arc calls with repeated modes.
Six debug binaries replayed 24 fixed files without sanitizer instrumentation.
There was no open-ended fuzz campaign. The development benchmark grew
73,048 bytes on disk and 57,428 bytes across text, data and BSS. Timings
include stronger assertions. No library performance claim follows.

Workspace and fuzz formatting passed. Targeted Clippy passed with
warnings denied after consolidating two signed-word encoders. The
full CI matrix was waived. Private Rustdoc covered all 69 binaries,
both selected test harnesses and the benchmark. Expanded harness
documentation matched the 97 registered tests. Paired visible HTML
and JSON resolved 66 derived methods. Mixing hidden JSON with ordinary
HTML had missed compiler field checks. Paired hidden builds still
reported ten raw `Eq::assert_fields_are_eq` gaps for two types across
five views. Verified the separate generated-member index and annotated
pages for those ten signatures. They remain separate from direct prose.

The source scan counted 104,021 literal declarations, 1,925 modules
with inner documentation and three README inclusions. All 1,300 block
locals and 115 integration digests passed. Inventory counts do not
establish a complete semantic audit.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-packets-20261230` at
`77d6b92501ab2a85c9609f621d47c0c7512826c7` retains
`docs/evidence/2026-12-30-packets` (111 files, 389,465 bytes,
digest `38b8f3870e76983f7e763eb9dd8537dac7e1107afa8056679093b9fb73bbd6ab`).

## Binary image endpoint ownership (30 December 2026)

### Reproduced errors

On `4aae683c2` all 31 existing binary unit tests and 493 selected
integration executions passed in release mode. Six of seven new
endpoint tests failed in both profiles. For x(x−1) on (0,1] the
selected root is 1. Subtracting it from zero or multiplying it by −1
returned 0. For (x−1)(x−2) on (1,2] the reciprocal returned 1 instead
of 1/2. Two explicit lower witnesses of 0 on [0,2] for x(x−3) gave
a sum of 3. An included zero times a negative interior root produced
a positive product. Two negative partitions selecting −1 and −2
reported a nonisolating image for their product. Increasing addition
was the control.

The error was in Hypersolve binary image selection under P6, P8–P9
and P35–P37. The transform applied the source partition convention
to the ordered image bounds. A decreasing operation can put the
selected upper endpoint at the minimum. Dropping it could leave one
different resultant root whose local evidence validated.

### Whole-file review

Read nine files comprising 7,770 lines. Traced source validation,
square-free reduction, removal of unused divisor zeros, resultant
sign and interpolation, guarded interval arithmetic, promotion and
publication. The public example now exercises a reversed partition.
The binary transform uses closed image bounds. When the lower bound
vanishes and another candidate competes, the refiner asks for a
source proof. Nonzero products and quotients, sums and differences
can reach the minimum only at a corner. Check the witnessed value
or included upper bound against the minimum and replay unwitnessed
endpoint incidence on the reduced equations. Zero can annihilate an
interior operand. The admitted sign test handles that case.

A selected minimum becomes a point. A proved exclusion leaves the
ordinary half-open count. Unknown selection blocks publication.
In `crates/hypersolve/src/root_isolation.rs` reviewed the affected
counting, refinement, endpoint sign and enclosure paths only. The
source unit count remains an upstream requirement. The binary tests
cover signed factors, degree restrictions, refused storage, lazy
selection and an inconclusive proof. The integration tests use the
independent Sturm oracle and represented arithmetic. The reciprocal
survived denial, cancellation and retry with one promotion and no
bisections. Its image 1/2 made 2y−1 vanish even with a shared numerator
factor, mapped to −2 under 1/(y−1) and to zero under 4y²−1.

Reviewed polynomial image storage and degree gates, constant relations,
affine transport, interpolation, derivative bounds and interval Horner
selection. Followed rational denominator admission through target
pruning, batch sharing, retained reductions, branch checks, elimination,
component fallback and failed copies. Checked the fixture equations,
conjugates, stale evidence, cache publication, nested work budgets,
concurrent cold calls and retries.

Two rational fixtures used x²−2. Reduction turns x²−3x+10 into
12−3x before nonlinear elimination. Kept those cases and added
(2x−1)(x²−2) to retain the quadratic denominator. For numerator 1+kx
with k in {0,1}, the selected image satisfies (12y−1)² = 2(3y+k)²
and lies above (4+2k)/35, the image of 1/2. Both policies retained
the eliminant. For k=0 a warm replay required refinement and spent
zero promotions.

- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary.rs` `91dc119ce85fca435d1851ab415dc76473015ae970e9872b7bf501b0071b8a76`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary/tests.rs` `f46f6c43ad8d424994c31f28904cdc99dc16e416d1dac83770a200a7cf762216`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary/zero_factor_tests.rs` `2c256d23b92a5daf184277b53864b0612024ca326f41075dbd25071821c8cff3`
- Whole-file SHA-256 `crates/hypersolve/tests/binary_image_ownership.rs` `99e9a6ff2333b4b36fb92cb85d1fe8cbf09f77434862c86b26bc7cdeb0999b01`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_polynomial_image.rs` `dbed17e480eea3e63ca86f75cd639f6ec8d8cc7bd5fb2effd849a0341330dc89`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_polynomial_image/tests.rs` `9132ff7b7a770744d3627c8cf1bcbfcde2f11034f679ed132a5f47bc2a67e609`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_rational_image.rs` `2cbc58cd269cc307e1e14f243728cb3c5eb121545185257ed8e8b91fed3e6541`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_rational_image/tests.rs` `d755806cde7ff80da06247228d38e29e80fa3f8cd38cfad0d113d56d42440acc`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_rational_image/budget_tests.rs` `6579776d61851a35acc903c5937c949ca94d0a7c8f73138661453813ff986632`

### Checks and limits

Across 392 signed grid cases the parent had six correct selections,
two incorrect products of zero and 356 nonisolating images. The
candidate had 62 correct selections, no incorrect selections and
302 nonisolating images. Both issued 28 divisor guard refusals.
This grid counts policies separately. The remaining refusals do
not establish closure. The permanent tests require all 28 attained
product and quotient minima per policy and reject a foreign minimum
when an upper corner lacks source incidence.

The [tradeoff entry](feature-tradeoffs.md#binary-image-endpoint-ownership-30-december-2026)
records matched dispatch and allocator observations. The reversed
difference and reciprocal now require two and three more rational
comparisons respectively. Their old outputs were wrong. Six alternating
pairs of release runs on the six previously correct probes per policy
gave median time changes from −2.19% to +1.13% during other builds.

Stable passed 750 unit tests, 503 selected integration executions,
40 doctests, 93 no-default-feature executions and warnings-denied
Clippy on the library and tests. Release passed 32 binary tests and
503 integration executions. Node WASI passed 94. Hypercurve passed
12 binary relation and multivariate sign tests plus 42 algebraic
parameter and similarity cases. After strengthening the test-only
nonlinear cases, repeated the 750 units, ten endpoint tests, the
binary doctest, Clippy and 94 release image tests. Formatting passed.

Nightly public and private builds checked 2,330 fields, 1,360 public
and 1,670 private derived methods and 1,098 and 2,470 linked pages.
The paired checker refused reused inventory output. A clean target
passed. Expanded test documentation matched all 750 library and ten
endpoint tests. The workspace scan found 104,036 literal declarations,
1,926 modules with inner documentation and three README inclusions.
All 1,300 block locals and 115 integration digests passed. These
inventories do not establish whole-repository semantic coverage.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still agrees with the archived 20 issue IDs, 40 failures, four
controls and the R7 split of three failures and five passes.
No new CORE observation or fresh upstream run.

Local evidence branch `rustdoc-images-20261230` at
`15778e5d9ed08b73c7154424be94f0ec15640a5e` retains
`docs/evidence/2026-12-30-images` (92 files, 437,050 bytes,
digest `9fa60975628c282188fab082990a532537776070291e0bff99cd8dd31e134da5`).

## Sturm isolation and point replay (30 December 2026)

### Reproduced failures

On `3753350c1` the 56 root isolation unit tests and 565 focused
integration tests passed in release. Two further tests independently
aborted on a 256 KiB thread stack. One separated the three roots of
x(x² − 2⁻²⁰⁴⁸). The other bisected the bracket for 3x − 1 a further
1,024 times. Each bisection retained another native frame.

The parent also returned `ReplayRejected` for a point satisfying
x = 0 alongside either an unresolved sign or an invalid square root.
Both nested reports recorded zero violations. These are Hypersolve
resource and evidence failures under P6, P8–P9 and P35–P37.

### Whole-file review

Read five files comprising 8,246 lines. Traced expression extraction,
multiplicity, monic normalization, exact rational Horner bounds,
Descartes reflection, Bernstein variation and subdivision, Sturm
endpoint signs, distinct counts, image selection, optional refinement
and replay. Checked point and ball decisions, normalized inequalities,
soft constraints and proposal-only evidence against the summary
queries. Reviewed the affected exports and allocation fixtures in
part. The latter two files receive no whole-file credit.

- Whole-file SHA-256 `crates/hypersolve/src/root_isolation.rs` `37da081d3b23f95c4cbc92dfd16f40fe39c93f691660623f1b2002f78eab84b6`
- Whole-file SHA-256 `crates/hypersolve/src/root_isolation_monic_tests.rs` `a007093f7fd6f231423de47add859f9fe55dd881e1bbdb8ba5ad0e88e6c329e0`
- Whole-file SHA-256 `crates/hypersolve/src/interval_migration/root_isolation.rs` `987acedd870d460bafd4c5a87f85777c2263fc77bf108f436deea0c0a4a49d5f`
- Whole-file SHA-256 `crates/hypersolve/tests/root_isolation_depth.rs` `45d56b569fd748c966148401beee929732e36715d57167b9baa858b9af613421`
- Whole-file SHA-256 `crates/hypersolve/src/certification.rs` `3ecbb2c3a4385e28ad54d3728625497bd71fcd3d47f7ee55d3e0b51b00c20a6a`

### Checks and limits

The iterative traversal visits left roots, the midpoint and right
roots in order. Each deferred right cell owns a distinct future output.
The nearest cell stays inline and older cells use checked storage.
Denying the last of 2,051 splits withholds the whole row. Retry selects
−2⁻¹⁰²⁴, zero and 2⁻¹⁰²⁴, including independent polynomial and interval
checks. The non-dyadic singleton contracts to width 2⁻¹⁰²² and replays
as 1/3. Storage refusal at two simultaneous siblings gives no intervals.
Both policies retain 42 exact rational comparisons on that input and
24 for Descartes on x¹⁰ − 1. The degree-ten test counts two full rows.

The [new replay API](../MIGRATIONS.md#replay-exact-point-proposals-2026-12-30)
accepts exact nonrational proposals and checks for a current binding
key. Tests distinguish absent points and keys, a radical, an empty
active set, mixed violation and domain failure, and unresolved signs.
A point proposal carries source indices without authenticating them.
These tests give no general bound on expression depth, scalar memory,
coefficient growth or candidate report allocation.

All 18 parent and candidate release report and dispatch snapshots
matched on nine workloads under each policy. The
[tradeoff entry](feature-tradeoffs.md#sturm-isolation-and-point-replay-30-december-2026)
records allocation changes and sample timings. All measured calls
returned to zero live heap delta after drop. The probe measures
allocator requests and development binary sizes only.

Stable ran 753 library tests, 569 integration tests, 41 doctests and
85 no-default integration tests. Release ran 59 isolation unit and
569 integration tests. Formatting, all-feature Hypersolve library
and test Clippy with warnings denied and 42 Hypercurve tests passed.
Nightly matched documentation for 753 library and 375 integration
tests and ran 434 tests. Public and private builds passed 2,330 field
checks, 1,360 public and 1,670 private derived method checks, and
links on 1,097 public and 2,470 private pages. Inspected the rendered
replay function, status enums and configuration. A preliminary WASI
count included the native-only 64-bit word test. The final comparison
checked every name and ran all 374 applicable tests successfully.
The workspace scan found 104,047 literal declarations, 1,927 modules
with inner documentation and three README inclusions. All 1,300 block
locals and 115 prior integration hashes matched. Full CI was waived.

### CORE

Matched 85 pinned inputs and supplied the missing MPFR development
files in scratch. The polynomial and cubic consumers passed 31 tests.
Running the four ignored comparisons separately reproduced all four
known discrepancies. The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
now includes a standalone R9 probe. The derivative resultant of x³ − 2
was −18 instead of 108, even before discriminant normalization.
All 52 serial and quotient outcomes matched the archive at `e9b4e4af`.
F1 again counted zero roots through the rounded long and one through
BigInt. The R9 results are separate from the earlier totals.

Local evidence branch `rustdoc-isolation-20261230` at
`6211c483f25f97aaf16157a9c139df2bbd18f297` retains
`docs/evidence/2026-12-30-isolation` (86 files, 362,128 bytes,
digest `a13d598b594e3727b33fb7d427f07beed9dbbe640599c2beea9c5f8eabf94b97`).

## Guarded root equations and borrowed traversal (30 December 2026)

### Reproduced failures

On `b0ffdd816`, 628 release checks passed. Additional tests showed
that Hypersolve erased the base restriction of a zeroth power.
It accepted 0⁰ − 1 as identically zero and retained the forbidden
double root of x²(x − 2)x⁰. Point replay rejects the input at zero.
These are P6 and P8–P9 failures at the expression to equation boundary.

Four release queries on right spines of depth 2,048 aborted with
stack overflow on 256 KiB threads. They covered a numerator, a constant
denominator, point replay and analysis through to root selection.
Fixing the first three still left the analysis failure reproducible.
Two extreme power probes also hit the two-second timeout under a
512 MiB address-space limit. One requested an impossible dense row.
The other needed only a constant coefficient. These resource failures
concern P35–P37.

### Whole-file review

Checked 16 current versions spanning 12,893 lines. Reused the earlier
whole-file readings of root isolation and expression programs after
matching the parent hashes and reviewing the changes. Traced expression
inputs and names, binding failures, structural degree, scalar dispatch,
analysis tables, affine and quadratic extraction, independent rational
convolution, guard proofs, controls, replay and dense projections.
The changes in algebraic root representation and the storage fixture
were reviewed in part and receive no whole-file credit.

- Whole-file SHA-256 `crates/hypersolve/src/root_isolation.rs` `b77995ea502d4b89bb40b422c3bc6ef05f397c9a98ead27207dc907b1772cddb`
- Whole-file SHA-256 `crates/hypersolve/src/symbolic.rs` `4d614287fc57b367c21607c81b8521197864cd11cc17671958ab7c5d1ba15eef`
- Whole-file SHA-256 `crates/hypersolve/src/symbolic/traversal.rs` `589353f3491d240bc3a2ac7775093ceeb0b720100171de99379fd170c679283e`
- Whole-file SHA-256 `crates/hypersolve/src/expression_program.rs` `1ac01c2e63f45a60ed248733c15c8969e2f13619e92f5324568b0f064f775ba9`
- Whole-file SHA-256 `crates/hypersolve/src/root_isolation/extraction.rs` `709c61c3d7ddea40913fd83fc6a0ffa6a7e6f1a2749d94d91f8ed54229baf729`
- Whole-file SHA-256 `crates/hypersolve/tests/guarded_root_equations.rs` `a67f9457d82bf9e58f0e10768c2b49c1814b7be41ba6f64fadfbd0a0371bd317`
- Whole-file SHA-256 `crates/hypersolve/tests/root_isolation_depth.rs` `388e3b8bfcfac61ae1373699df20d2d365ce9aba2d977da1171919921991896c`
- Whole-file SHA-256 `crates/hypersolve/src/affine.rs` `a8e672caf6ec6f07c6e68c0a7f01d751fe81b28e0251be2bd7420aeb59d3d605`
- Whole-file SHA-256 `crates/hypersolve/src/polynomial.rs` `56ecdc8cba097724f840cd41da3a44e13a0a2c2a3280f130e08b636aab8c6e09`
- Whole-file SHA-256 `crates/hypersolve/tests/symbolic_power_boundary.rs` `2d43b90b71ae3c489b48196fdcc376ab3a4a137c46bd53bb9b79e09969c440df`
- Whole-file SHA-256 `crates/hypersolve/tests/analyzed_replay_bindings.rs` `3b627fdcd97814139edb2e649e5846f4f514e6b9a8f35564777a071a49623e60`
- Whole-file SHA-256 `crates/hypersolve/tests/quadratic_extraction.rs` `a5e2fe6f1a24182cd8cee2df16afb7eb67451dae50a724ec3dada0c8170dbc31`
- Whole-file SHA-256 `crates/hypersolve/src/polynomial/expansion.rs` `18d27145cbb142bc35f52f5a81fb7af68defb033ef7e03b17aed15a67bef274a`
- Whole-file SHA-256 `crates/hypersolve/src/analysis.rs` `3249b6e2e0a615338bd9b9bc8e81bbd540ec12f034b2cdb4f1b64e2e7227f801`
- Whole-file SHA-256 `crates/hypersolve/src/eval.rs` `04752b187484f8d7fe04bde39e81c8c0c027b370e4fc8392f9934b4dca6ad945`
- Whole-file SHA-256 `crates/hypersolve/src/model.rs` `04a13ea3f4c0612320d12014c33c060758f4710f17aee2d4349be10af77bb0dc`

### Checks and limits

Check zeroth powers with certified predicates under both policies.
Carry a nonconstant base with real zeros until the entire equation is
expanded. Divide out the full common factor repeatedly. Doing this
inside x·x⁰ before subtracting one would change a valid root into an
identity. The quotient preserves multiplicity at permitted real roots.
An identically zero residual with an excluded point cannot be a
whole-line polynomial identity. Tests cover this refusal, inconclusive
signs, stale interval reports, repeated and nested exclusions, Bernstein
controls and all 125 combinations of two planted factors and one
exclusion per policy. Dense powers preflight the coefficient layout.
Zero and unit constants retain their exact values or parity even at
the largest signed exponent.

Point replay visits the left operand first. Coefficient extraction
checks division by a constant before visiting the numerator. Both
analysis entry points now accept the deep rows. Tests carry the
results through projection, root isolation and represented-root replay.
The first eight pending entries stay inline. Refusing traversal
storage or an unbound label copy exercises failure and retry. Checked
analysis can still allocate dependency sets independently. Optional
forms can decline extraction on a refused stack. Certification still
groups expression storage failures with other evaluation errors.
Cloning, destroying, simplifying and differentiating owned trees can
still recurse. The deep fixture dismantles its input iteratively.
Addressable expansions, scalar arithmetic and proof work have no new
total bound.

Stable passed 754 unit tests, 690 tests in 25 integration targets,
41 doctests and 102 no-default tests. Formatting and all-feature
Hypersolve library and test Clippy passed. Release passed 60 isolation
unit tests and the 690 integration tests. After adding private field
comments the 388 tests in the three changed targets passed again in
release. Nightly passed 448 checks. WASI passed 387 with only the
64-bit Sturm word test absent. Hypercurve passed 42 and Hyperphysics
passed seven downstream checks.

Private inventory caught four undocumented fields on pending operations.
After correction, 2,337 library fields and 2,341 unit-build fields
passed. Public and private checks found no broken links in 1,097 and
2,470 pages and no errors among 1,360 and 1,670 derived methods.
Checked the rendered field roles, expression errors and equation docs.
The expanded inventories matched 754 unit tests and 388 integration
tests. Workspace scans found 1,300 documented block locals and
104,090 literal descriptions in 106,024 declarations. The remaining
1,931 module declarations and three README inclusions resolved to
documentation. These inventories do not establish semantic coverage.
All 115 integration hashes matched after updating the graph review.

### Release observations

The paired probe matched the reports and full dispatch snapshots
in 16 cases per pass. Analysis and evaluation use no policy argument.
For x·x⁰ the corrected result has no roots. For x(x² + 1)⁰ the same
root now requires a proof that the base has no zeros. Exact rational
comparisons changed from 10 to 8 and from 10 to 18 respectively.
Regression tests pin those counts and selected scalar paths.

Across the 32 unchanged cases, six alternating pairs on CPU 8 yielded
changes of −0.88% to +47.71% in median time, with a median change of
+4.48%. Shallow point evaluation went from 153 to 226 ns in the first
pass. At depth 64, replay added 3,584 peak live heap bytes. Analysis
rose from 54,985 to 58,057 bytes and denominator isolation from 944 to
3,728 bytes. All measured live deltas returned to zero after drop.
These counts exclude stack and allocator overhead. The development
probe grew from 3,305,940 to 3,342,804 bytes across text, data and BSS.
These are correctness and completion changes with measured costs.
Shipped size and the full benchmark matrix remain unmeasured.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matched the archived serial checks for 20 IDs with 40 failures and
four controls. Checked the separate R7 results and all five R9 rows
against the prior evidence. No new upstream run or finding.

Local evidence branch `rustdoc-extraction-20261230` at
`73d720b5699ead3b249376d48acea64c2745b5c2` retains
`docs/evidence/2026-12-30-extraction` (110 files, 542,198 bytes,
digest `a072223894ac07801330594e210117bdc0d53ba6a79aa11fec026a5aa2595616`).

## Typed replay failures and retained evidence (30 December 2026)

### Reproduced failures

On `be518f130`, all 22 selected release binding, residual and
failed-constraint checks passed. Refusing the allocation for a missing
symbol's label returned a formatted domain failure in both candidate
and active-set replay. Refusing a 42-byte variable name in direct affine
evaluation aborted the process. Three additional tests showed that a
removed candidate, a replaced audit row and an inconsistent mask could
leave a stale verdict. These concern P6, P8–P9 and P35–P37 at the
boundary between evaluation and its reports.

After making affine binding storage fallible, denial at source row 1
with an inactive prefix produced `NonAffineRow` and `NonQuadraticRow`
on valid inputs. Both Krawczyk solvers now retain the storage failure
and original row index. Permanent tests cover denial and retry, including
a diagnostic label, a column table, both box paths, a batch, an active
update, residual balls under both policies and failed-row diagnostics.
A negative square root in isolated-root replay retains the scalar error.

### Evidence and review

The affine path reserves the binding table before filling it and reuses
those references in source order for wide sums. Candidate and audit
rows preserve the evaluation error. A failed evaluation establishes
neither a sign nor a violation. Ball replay rebuilds counts from the
updated rows. Batch acceptance requires an actual retained candidate
with consistent diagnostics and successful replay. The active-set
queries inspect current statuses, and each proposed flag must agree
with the corresponding audit and update. These checks cannot validate
an edited source or authenticate a fabricated receipt.

Reviewed the solver reports, propagation through sketch and root
consumers, active and rejected branches, symbol labels and binding
order, row ownership, interval assertions and the schedule tests and
fuzz drivers. For previously reviewed versions, checked the changes
against the recorded source. The interval implementation, crate root,
storage harness, smoke and residual property suites received targeted
review only.

- Whole-file SHA-256 `crates/hypersolve/src/active_set.rs` `dfffe0c29ed3a556fbd803ab27bb948bfa04dd6ecd79612042445dd9ff7347ca`
- Whole-file SHA-256 `crates/hypersolve/src/batch.rs` `087085851482f72d8bb958562d9f3acf7f186914f477fdac2b73980773e3e177`
- Whole-file SHA-256 `crates/hypersolve/src/certification.rs` `e145aed551b7a323d9b1791a7b3bdaee1499ca5a80269f5208fbc4fc7552f2f9`
- Whole-file SHA-256 `crates/hypersolve/src/failed_constraints.rs` `3c8b7b572c6f7b935de0ff644031e6b6955f264b60ba7c992d844211347b8a1d`
- Whole-file SHA-256 `crates/hypersolve/src/root_isolation.rs` `b28b8e848f0c9730aed3acf42120f270dc1285a7f71a9f13953ea4579de23ae9`
- Whole-file SHA-256 `crates/hypersolve/tests/residual_certainty.rs` `4aa7a1c39de5ad54b1d69e2d734d7709cac330f00552f4bb55cd34576aa2d4db`
- Whole-file SHA-256 `crates/hypersolve/tests/analyzed_replay_bindings.rs` `7f0984540fdd417a1d746dd6fa853d7f43e7f6df97e9a9190cdbf936f9de1709`
- Whole-file SHA-256 `crates/hyperpath/tests/support/schedule_equivalence.rs` `ab5ae38ec44723213e4f32e0d888856c261006ebffcb37d537a8b752ddf7cc28`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/sketch_replay.rs` `83d14eebaa7cc9004ee5b3388dacdfdce421b86e74535b5e10dc850ea93a5a8f`
- Whole-file SHA-256 `crates/hypersolve/tests/failed_constraint_evidence.rs` `26bda5320106198a1b83fc7a1b1be74bc9279d2d2619f71f74bce1ad3966a241`
- Whole-file SHA-256 `crates/hyperpath/tests/schedule_equivalence.rs` `6384766d00caf3a41dbe6eb92dc73d9405086bb6361b96d973f34dfd8ffd4b98`
- Whole-file SHA-256 `crates/hyperpath/fuzz/fuzz_targets/schedule_equivalence.rs` `2d4e1d7adaa7c4854868ad55ecb6476931043bb938835287aba81087a51c111b`
- Whole-file SHA-256 `crates/hypersolve/src/affine.rs` `5fea75d7ec2d225d825524a7f06c068b98694da8a2bd11a023ce092353fe2d19`
- Whole-file SHA-256 `crates/hypersolve/src/symbolic.rs` `ff355d9fed8dd35e675438d2a7079a130dbc2d4190c45be4f01eb1ace9585783`
- Whole-file SHA-256 `crates/hypersolve/src/sketch_failed_constraints.rs` `82f38c645e878ab2b408513cf6ce1765cf89551f16401903b0c8a9f5d84a59f7`
- Whole-file SHA-256 `crates/hypersolve/tests/active_quadratic_assignments.rs` `994b3290e98a8655765b572e76c8f14d0e1340a77f3fc215574c331b8aa1cc29`
- Whole-file SHA-256 `crates/hyperpath/tests/jerk_schedule_certainty.rs` `feddc81f02b242207c28a079455262378e043d4ae1d9e0f28ac482954eaebd7e`
- Whole-file SHA-256 `crates/hyperpath/tests/feed_schedule_certainty.rs` `f5c9bead8587884085d710a96cdd6930fed494a403c543e7bd7d70cd0368fd2b`
- Whole-file SHA-256 `crates/hypersolve/src/sketch_fixtures.rs` `bc1bf0c5d3845255892beb1bcf1d5d0f15131478766411a0d1c165b6b7cbab39`
- Whole-file SHA-256 `crates/hypersolve/tests/interval_box_coverage.rs` `0f0e393938d2230ca50785d9e76521175a278413afd6fca465b288d623373c75`
- Whole-file SHA-256 `crates/hypersolve/tests/quadratic_affine_box.rs` `8d50887ec344cf25b87a7ab18e2055dc43af32228c614ba887208eb0a36d0bed`

### Checks and limits

Stable Hypersolve passed 754 unit tests, 1,020 tests across 31
all-feature integration binaries, 41 doctests and 26 executions with
default features disabled. Formatting and all-feature library and test
Clippy passed with warnings denied. A missed name comparison in
`quadratic_affine_box` surfaced in Clippy and was corrected before the
repeat. Release and nightly each passed 443 selected tests, including
that two-test binary. WASI passed 405 across four suites. The only
host-only case there was `sturm_word_temporaries`.

Hyperpath passed 20 schedule checks in each of the default and nightly
all-feature runs. Hyperphysics passed seven residual checks, Hypercircuit
nine unit tests and Hyperdynamics eight storage tests after enabling
`field`. The default field binary had selected none. Checked Hypersdf,
Hypercurve, all 69 Hypersolve fuzz binaries and the Hyperpath schedule
driver. No new fuzz campaign or full workflow matrix ran.

All-feature public and private nightly Hypersolve documentation passed
with warnings denied. Link checks covered 1,097 and 2,470 pages.
Derived checks covered 1,360 and 1,670 methods. Checked 2,338 local
fields and 2,342 in the unit view, selected rendered signatures, test
expansions and test lists. The repository scan found 1,300 documented
block locals and literal docs on 104,104 of 106,038 declarations.
The other sites used 1,931 inner module docs and three included READMEs.
These inventories do not establish semantic review.

### Release measurements

Four copies each of x and x³ exercise satisfaction, violation, missing
bindings, active updates, a batch and a zero-radius ball. Of the eight
cases only the ball consumes a policy. In both passes the complete
dispatch traces matched and debug reports matched after accounting
for the typed errors and renamed fields. No serialization equivalence
is inferred. Label interchange cases cover absent, empty and Unicode
names.

On x86-64 the candidate, audit, update and failed-constraint rows
remained 112, 112, 64 and 304 bytes. The two status enums grew from
24 to 32 bytes. The satisfied point report requested 972 bytes
(previously 1,068). Missing-binding replay dropped from 3,272 to
1,080 requested bytes and from 2,105 to 1,044 peak live bytes.
All measured reports released their allocations on drop. Report
buffers, name snapshots and scalar internals can still allocate
infallibly.

Across six alternating rounds on CPU 8, changes in median time for
cases with bindings ranged from −4.59% to +0.53%. Missing-binding
cases took 67.79% to 76.79% less time. The development probe grew
from 3,277,272 to 3,281,344 bytes across text, data and BSS. These
measurements do not bound other workloads or shipped binaries.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
matched archived evidence for 20 IDs, 40 failures and four controls.
Checked the separate R7 results and five R9 rows. No new upstream
run or finding.

Local evidence branch `rustdoc-certification-20261230` at
`bb7fd16ee6043025b4f5adf55c96ed5a1bcca732` retains
`docs/evidence/2026-12-30-certification` (157 files, 675,585 bytes,
digest `74bee14498b4a53ed7afcd0766f9be5e42e233b2921a5314f16848519d852392`).

## Domain preflight and representation checks (30 December 2026)

### Reproduced failures

Four release domain tests passed at `b23efdc33`. A right spine of 2,048
subtractions above a radical and division overflowed a 256 KiB stack
during preflight. The test dismantles the tree iteratively after the
query. Refusing the 40-byte report label aborted a separate process.
A missing-symbol copy refusal yielded a formatted storage error and
retry lost the symbol label. Strict undecided comparisons also lost
their refinement request. P6, P8–P9 and P35–P37 apply to the original
active expressions, diagnostics and policy receipts.

The representation test accepted π² as the recipe for π. The public
kind agreed and the check matched the prefix of `PiPow`. Replacing the
same input now fails the inventory test. All 22 intended recipes passed
after restoration. Tests, fuzz replay and benchmarks share those fixed
recipes and check entire diagnostic tags. The tags are diagnostic text,
not a stable interchange format. The inventory samples the expected
classes and cannot detect every possible new private variant.

### Implementation and review

Hypersolve walks borrowed nodes with a checked ancestor stack. It
materializes paths only for checked operands, retaining left-to-right
postorder and the original indices across inactive constraints. The
completed operand carries the full predicate outcome. A failed operand
retains its expression error and later checks continue. Report or
traversal storage refusal stops the attempt before publication.
Regressions cover stack spill, check buffer, path and label denial,
retry, nested guards, exact dispatch and strict policy transitions.

Reviewed the domain walker, public reports and errors, shared stack
and label changes, solver and depth witnesses, scalar recipes,
test and fuzz consumers, representation benchmark, registry, decoder,
and guide tests. Checked changed versions against prior whole-file
reviews where available. The crate root, certification and dispatch
benchmarks, storage harness, smoke and residual properties received
targeted review only.

- Whole-file SHA-256 `crates/hypersolve/src/domain_certification.rs` `9fa8ca0c36adab451473ff8a02c961204dbd79431907b53e257131c7f63fa379`
- Whole-file SHA-256 `crates/hypersolve/src/domain_certification/tests.rs` `412a7a7f98b0a9b23de85c895d1d26faa1d6ab86717721f29f09428beabf93aa`
- Whole-file SHA-256 `crates/hypersolve/src/solver_contract_tests.rs` `0be37c3eab3ff6143bc8c4f6b28a566f85f846c2f46f57056013df0f18af9053`
- Whole-file SHA-256 `crates/hypersolve/src/symbolic/traversal.rs` `e4f9ea6e86172dbff4e416c90ea44cf3176ab3200f710060e6b3ea470d50accc`
- Whole-file SHA-256 `crates/hypersolve/src/symbolic.rs` `5b326c45c89f07f4911e49658c0e75a103a1f4bdb69bf0062ff8dd1fc205e249`
- Whole-file SHA-256 `crates/hypersolve/tests/root_isolation_depth.rs` `e5affa35e4ab988e164e9edbf479cb53e4779e9927b46744d5903a6100390fec`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/hyperreal_representations.rs` `c77bac3792e4caf4c50ea0977cd7fbc3a3b340b16c1d28f64412b8d9c3c27358`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/hyperreal_representations.rs` `2c0dccf7402a32c8e5f45b6d9af5126c19c7ec7ea955e3ddd753ab9aa4446013`
- Whole-file SHA-256 `crates/hypersolve/tests/real_representations.rs` `b98881ef08041cc0853b65a7dd8f0bf9f27ad12d2adaa1f9f40d851588156834`
- Whole-file SHA-256 `crates/hypersolve/tests/support/real_cases.rs` `bca6ed2cb9577c3e7a741d28d30498d687fb15d75cd9829b1850edfc8b600db7`
- Whole-file SHA-256 `crates/hypersolve/benches/representations.rs` `2447b7c0909ce43d4f153f46f8fcc80806404b756f8ca98f770e75ebb931db19`
- Whole-file SHA-256 `crates/hypersolve/tests/retained_fuzz_registry.rs` `3456bced6208ce7c4b867deed7acdc7f3859593235310bd39f47e9c10f5d1e7b`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/mod.rs` `c7dac4feb7f010d8a2352f5a1205d776ef19cb6f9562182ce1f64ddb6f508298`
- Whole-file SHA-256 `crates/hypersolve/tests/readme.rs` `16a5f199a6ed5c74f2f0ecb0a41efa411090de0b090659ec468b891a8f17005d`

### Checks and limits

Stable passed 755 all-feature library tests, 41 doctests and seven
selected library tests without default features. The final eight
all-feature integration suites passed 775 tests including the
README checks. The six representation tests also passed with default
features disabled. Formatting and Clippy with warnings denied passed
for the affected library, tests and three benches.

Across the final versions, release and nightly each passed seven
focused unit tests, nine depth tests, 380 storage tests, six
representation tests and 14 registry tests. A shared target reused
the five-test representation binary on the first release rerun.
Rebuilt in the verified source root and confirmed the new test ran.
WASI passed nine depth tests, 379 storage tests and six representation
tests. Only `sturm_word_temporaries` was host-only in those suites.
Checked all 69 fuzz binaries and exercised the empty representation
packet. All 22 representation benchmark cases ran in test mode.
Dispatch publication checks passed. No full CI or fuzz campaign ran.

Public and private nightly Hypersolve docs passed with warnings denied.
Checked 1,098 and 2,474 pages for links and 1,363 and 1,674 derived
methods. Checked 2,338 library fields, 2,342 in the unit view, selected
rendered pages, expanded tests and the representation driver. Direct
benchmark Rustdoc missed development dependencies. Using the compiler's
dependency arguments produced private inventories and field checks
for all three affected benches. The repository scan found literal
docs for 1,300 block locals and 104,116 of 106,053 declarations. The
other sites used 1,934 module docs and three README inclusions.
Inventory counts alone do not establish semantic coverage.

### Release measurements

On the 16-row fixture, ten-sample Criterion runs estimated 90.52 µs
before and 45.16 µs after. The separate allocator probe measured
66,256 versus 35,248 requested bytes and 22,509 versus 20,368 bytes
of peak live heap. For one guard under 128 subtractions, peak live
heap fell from 100,659 to 3,305 bytes. All seven fixtures under both
policies returned to zero net bytes after drop. Full dispatch traces
matched. The report comparison required the new typed errors and
exact receipts for the same operands, paths, decisions and counters.

In six alternating rounds on CPU 8 the median time fell on every
fixture. Changes for cases without evaluation errors ranged from
−94.49% to −19.60%. The development probe grew from 2,982,368 to
2,982,376 bytes across text, data and BSS. No shipped binary or
general performance guarantee follows. Deeply nested guards can
still require quadratic path storage and repeated operand work.
Scalar allocations and recursive destruction remain separate risks.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against archived results for 20 IDs with 40 failures and four controls,
plus the separate R7 and R9 observations. No new upstream run or finding.

Local evidence branch `rustdoc-domain-20261230` at
`cd9fc4c41773b4242e3d3ce9f4b519699422b003` retains
`docs/evidence/2026-12-30-domain` (110 files, 315,782 bytes,
digest `dde460e2bd226317a8fdf7874dac7e1cff3c333d7052ccf65f97cd048199a5a7`).

## Separating independent algebraic images (30 December 2026)

### Reproduced failures

At `3583d3172`, Hypersolve's binary resultant could list multiple
real candidates in the arithmetic enclosure even when each source
selected one root. Under P6, P8, P9 and P35–P37 the source selections
determine the intended value. The regression first reproduced the
refusal of −3 + −3 and an undecided arithmetic report for √2 − √3
with both positive roots isolated in (1,8]. The initial correction
still refused −3 divided by the root of x(x−1) in (0,1].

For each integer a from −3 through 3, use (a−1,a] on
(x−a+1)(x−a). Across all ordered pairs, four operations and both
policies the parent produced 62 correct selections, 302 nonisolating
results and 28 divisor refusals. The new grid verifies 378 exact
point witnesses and 14 refusals for selected zero. All 62 prior
successes remain correct. The retained radical workload now requires
all 900 operation and radicand combinations to succeed under each
policy. The oracle checks a defining factor, containment and unique
selection. Squaring the negative difference checks 5−2√6 and the
first image retains the left operand's identifiers.

### Implementation and review

Reuse the resultant when its first count fails to select one
candidate. Narrow each source using its own equation or validated
witness. Count both ends of the new image because a reversal can
attain its minimum. Recounting a source with two owned roots still
fails. Before division the linear pole refiner can separately prove
a closed divisor interval away from zero. Its private selector and
equation now use checked reservations in both consumers.

Divisor separation and subsequent source contraction each allow
eight rounds of eight bisections per active source. A separated image
allows two bisections. With upper bounds 8 and 2²⁰, subtraction used
one promotion and 18 and 50 refinement units respectively. With
2⁹⁰ the fixture still reports `NonIsolatingImageInterval` after 128
source bisections. A budget of 127 reports exhaustion. Tests cover
early and late denial, cancellation, refused selector and proof rows,
fresh retry and exact dispatch counts. These bounds do not control
scalar storage, total work or arbitrary separation. The reduced degree
product must still be at most nine.

Reviewed nine complete files (5,774 lines), including the binary
constructor, endpoint and zero-factor tests, Möbius substitution,
generated tests, storage probes, independent oracle and fuzz driver.
In `algebraic.rs` the review covered the independent consumer and
selector copy paths only. No whole-file credit for that caller.

- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary.rs` `b22db3539a1d0abd41c181989eb6d4ac5400b19fdeb7ac5124a86723185fa4bf`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary/tests.rs` `e9f4201590da46a0aa21ba7c80dcb6f2514cf31c708562bfb1a8646514da456a`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary/zero_factor_tests.rs` `9207c85fdf45e5611986fa074a16f6f91613d6899cdf2bf1e265bdff71b27f8b`
- Whole-file SHA-256 `crates/hypersolve/tests/binary_image_ownership.rs` `3aeaea155a5db414f6b5ad0660bc14e79adbeb907e6bd0ca5308eeae0dc3f378`
- Whole-file SHA-256 `crates/hypersolve/tests/support/represented_roots.rs` `c3bf0fde97f283d746fc59ed2575a771fbfb8e6a9ad4d339918354c2ab494ed7`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/support/algebraic_binary.rs` `2cc4630852623d2efe06df356d59187158594393e7f5afc8fbc897f439c3ea46`
- Whole-file SHA-256 `crates/hypersolve/fuzz/fuzz_targets/algebraic_binary.rs` `95d3965e503456601ac6d089ac8f8e556c5a33584b743fa5dc60d88a64824297`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/mobius.rs` `541bafc56a218f2ec92f66dd2c7e6376c3d090bb41a62bfede90b489a303a0bb`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_mobius.rs` `cec7bcd1e5e370a97c10b2082392943901068779724d6bbdf6dd6ebd19394d9d`

### Checks and limits

Stable passed 755 all-feature unit tests, 585 integrations across ten
suites, 41 doctests and 97 integrations without default features.
Formatting and Hypersolve all-feature library and test Clippy passed
with warnings denied. Cargo rejected the initial release test filters
before dispatch. The corrected run passed 56 units and all 585
integrations. Hypercurve passed 12 relation and sign units and 42
Bézier and polynomial integrations. All Hypersolve fuzz binaries
checked and the binary driver's private JSON passed 11 field checks.

Nightly verified documentation on all 755 unit tests and 409 tests
across three integration binaries. It ran 56 units and those 409
integrations. Release WASI under Node passed all 14 ownership and
380 applicable storage tests. Only `sturm_word_temporaries` was host
only. Public and private Rustdoc passed with warnings denied, 2,338
local field checks, 1,363 and 1,674 derived method checks and no link
errors on 1,098 and 2,476 pages respectively.

The source inventory found 1,300 of 1,300 documented block locals
and 104,124 literal docs in 106,061 declarations. The remaining
1,934 module bodies and three included READMEs supply their own
documentation. The automated checks do not establish full semantic
coverage. Full CI was waived.

### Release measurements

Six alternating samples on CPU 8 used 256 calls each after eight
warmups, with report destruction. On eight already successful cases
per policy, reports, dispatch snapshots and allocation records matched
the parent exactly. Median time changes ranged from −4.55% to −0.59%.
These local probes do not establish a general speedup. The development
probe grew from 3,182,336 to 3,190,524 bytes across text, data and BSS.

For the new difference with upper bound 8, median time was 89.69 to
89.90 µs across policies and peak live heap growth was 2,920 bytes.
At 2²⁰ the medians were 156.80 and 156.99 µs with 3,352 bytes peak
growth. The measured heap deltas returned to zero after report drop.
There is no matching completed parent workload for those differences.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived 20 IDs with 40 failures and four controls, plus
R7 and R9. No new upstream run or finding.

Local evidence branch `rustdoc-box-20261230` at
`5c2fef24bfe571b2f0685a58612734d0b9d3fb80` retains
`docs/evidence/2026-12-30-box` (76 files, 393,977 bytes,
digest `fcba2af0ba234d6a1fd0d8650fea19a9f41c798d4b3785e5c73b20a4240ffc35`).

## Adaptive root separation and square storage (31 December 2026)

### Reproduced failures and independent expectations

At `6eef2f931`, four new Hypersolve tests failed in debug and release.
The previous 14 ownership tests passed. P6, P8–P10 and P35–P37 require
the selected value and its evidence to survive composition or a typed
failure to reach the caller. The regressions exercise both policies.

- For δ = 2⁻¹⁸⁰, subtract the positive roots of x²−2 and x²−(2+δ)
  in both orders. The first enclosure retained competing roots. Check
  the signs and values using ±δ/(√2+√(2+δ)) and isolate a root of
  z⁴−(8+2δ)z²+δ². Each direction takes 514 bisections and one promotion.
  Arithmetic consumes the result and difference comparison recovers
  the order even with zero outer refinement rounds.
- On x(x²−2) in (0,2¹⁰⁰], the foreign lower root blocked reflection
  and division. Test negation, affine reflection and its inverse, then
  verify both reciprocal constructors independently against 2y²−1
  and √2/2 on the original selection.
- On x(x−2) in (−1,1/2], zero lies two thirds of the way across.
  Bisection can never hit it. The parent requested refinement with
  a zero budget. When the constant term is zero, consult the admitted
  sign before trying to exclude a pole. Binary division now guards
  the denominator and arithmetic certifies zero without refinement.
- In a separate release regression, refusing a 144-byte allocation
  during squaring aborted the process. A fixed three-element array
  supplies x² to the checked polynomial path. Refusal now reports
  `StorageUnavailable` before promotion and publishes no image.
  Retry squares the positive sixth root of two to the cube root of two.

### Separation and limits

Keep eight initial batches of eight steps per active source. When
coefficients, endpoints and any witness have stored rational values,
double cumulative depth up to the largest representable power of two.
Linear pole exclusion also requires rational denominator coefficients.
An excluded boundary root or a foreign pole has positive distance from
the selected root. Once the denominator is separated, the arithmetic
enclosures shrink to the image by continuity. The fixed nonconstant
resultant has finitely many distinct roots. Reuse it and count again
after narrowing. This argument assumes valid selections and decisive
predicates. Symbolic inputs retain the short limit. General unary
enclosures still use their own limit. The binary degree product after
reduction remains bounded by nine.

The √2−√3 fixture with upper bound 2⁹⁰ reaches 258 refinement units.
The former refusal at 128 now requests another step, giving typed
exhaustion under that cap. Tests retain short budgets, late denial,
cancellation, retry, dispatch counts and refused proof storage.
The old Möbius refusal test also detected a new success. For the
dyadic r immediately below √2 at resolution 2⁻²⁰⁴⁸, check that
1/(√2−r) selects the unique positive root of (r²−2)y²+2ry+1 by an
independent Sturm count. The rational fixture exhausts at a cap of
64 and succeeds after 4,096 steps on retry. With symbolic upper bound
√3 the unresolved pole still returns `DenominatorMayVanish`.

Reviewed eight whole files (9,710 lines) including the arithmetic,
binary and Möbius constructors, interval migration, ownership,
storage and evidence tests and the hidden positive helper. The
additional changes to `algebraic/tests.rs` and `tensor_sign_storage.rs`
have partial review only. Corrected the README's account of relation
errors and the separate refinement schedules.

- Whole-file SHA-256 `crates/hypersolve/src/algebraic_binary.rs` `dd71f38c3be183eba083bedc6659b805d6558febb77bc9be7eba6f707d417287`
- Whole-file SHA-256 `crates/hypersolve/tests/binary_image_ownership.rs` `297e43b4c9d607c1e3925c049605a9934569c041487f93ebd132d17628b82427`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_mobius.rs` `ed8557505bec0287aa0c1bf89f5de32dc8f4bc6c103d3d51213b7a9ebe656483`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic.rs` `5ce195acfafd20cb3fc6648edef37d6aa5bfbf937f402f6608f4ae0b32fa9dd3`
- Whole-file SHA-256 `crates/hypersolve/src/interval_migration/algebraic.rs` `5da1be0e9debe14af80af2b00e7053eae7e27120599b4c9835d30f3d5470b2a1`
- Whole-file SHA-256 `crates/hypersolve/tests/tensor_sign_storage/mobius.rs` `a24f79fadb8f471445dac6337c4d730fdbdc5dc24d7eed37de8d812be0233927`
- Whole-file SHA-256 `crates/hypersolve/tests/algebraic_value_evidence.rs` `f2f3ec5392b8c3a9d6fd6ece54cb09bdd1074b9cb5e546ab4d40c762ab52a5dd`
- Whole-file SHA-256 `crates/hypersolve/tests/support/hidden_positive.rs` `beb7606182c150840ea7f202577df55d974388b490d42cdbc40ecff69873d403`

### Checks and limits

Stable passed 756 all-feature units, 590 integrations across ten
suites, 41 doctests and 122 integrations without default features.
Formatting and all-feature Hypersolve library and test Clippy passed
with warnings denied. All four README tests and their Clippy check
passed after the final guide edit. Release passed 127 units and 590
integrations. Hypercurve passed 17 relation, sign and parameter
units and 42 integrations. All Hypersolve fuzz binaries checked and
the binary driver's private JSON passed 11 field checks.

Nightly checked documentation on all 756 units and 435 tests across
four integration binaries. It ran 127 units and the 435 integrations.
Release WASI under Node passed 18 ownership, 21 evidence and 381
storage tests. Only `sturm_word_temporaries` was host only. Public
and private Rustdoc passed with warnings denied, 2,338 local field
checks, 1,363 and 1,674 derived method checks and no link errors on
1,098 and 2,478 pages respectively.

The inventory found literal docs on 1,300 of 1,300 block locals and
104,132 of 106,069 declarations. The remaining 1,934 module bodies and
three included READMEs supply documentation. Full semantic review
remains open. Full CI was waived.

### Release measurements

The signed grid retained all 378 exact values and 14 guarded zero
divisors. Across both policies the 16 binary and eight arithmetic
reports and dispatch traces matched. Only square allocation changed.
It took 212 requests instead of 213, 20,004 bytes instead of 20,148
and peak live growth of 6,720 bytes instead of 6,864. Six alternating
samples on CPU 8 used 256 calls after eight warmups with report drop.
Median changes ranged from −4.84% to +0.28% for binary cases and
−3.52% to −0.77% for arithmetic after removing an unused scratch
import. The first arithmetic series is also archived. Development
text, data and BSS totaled 3,190,524 bytes on both binary probes
and fell from 3,321,592 to 3,317,500 on the arithmetic probe.

On CPU 9, five individual calls including report drop yielded these
medians. Peak live growth uses three separate measurements after
eight warmups. Coefficient and endpoint sizes are maxima over rational
numerator and denominator bits. No comparable completed parent timing
exists for these fixtures.

| Case | Promotions | Bisections | Coefficient / endpoint bits | Peak bytes | Strict µs | Approximate 512 µs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Wide subtraction | 1 | 258 | 4 / 130 | 9,576 | 543.92 | 535.84 |
| Close subtraction | 1 | 514 | 364 / 258 | 9,744 | 1,088.77 | 1,071.62 |
| Negation | 0 | 128 | 2 / 39 | 3,544 | 163.61 | 162.89 |
| Möbius pole | 0 | 4,096 | 4,095 / 4,097 | 21,080 | 20,005.15 | 19,889.82 |

After one metered warmup, the initial strict wide and pole samples
still showed 280 and 1,312 bytes of live growth after drop. All 24
later measurements returned to zero. These samples do not bound
total work, scalar storage, stack, RSS or shipped artifact size.

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived 20 IDs with 40 failures and four controls, plus
R7 and R9. No new upstream run or finding.

Local evidence branch `rustdoc-adaptive-20261231` at
`bb35155cc3ee8805a39e43d87af2ea5276c45c3a` retains
`docs/evidence/2026-12-31-adaptive` (103 files, 480,863 bytes,
digest `5fefa7ca1f6cc6f4351943983baf524813f4163972ce9cf98e08d7be8fa121df`).

## Unary images and rational map storage (31 December 2026)

### Failures and scope

At `dbff7823b`, Hypersolve stopped after 64 bisections even for
decidable rational selections. P6, P8–P11 and P35–P37 require exact
selection, preservation of the authored domain and typed refusals.

- At √2, q(x) = x²−2+2⁻¹⁶⁰ has value 2⁻¹⁶⁰. The parent could not
  exclude zero. A batch now proves 1/q = 2¹⁶⁰ and q/q = 1 in 256
  shared steps. Replacing q by x²−2 certifies the pole even for q/q.
- On x(x²−2) the two images (2¹⁰⁰x²+x)/(1+x²) select opposite
  branches of (3y−2¹⁰¹)² = 2. The parent failed the numerator after
  a direct refusal. One promotion now suffices. Retry after 64 steps
  and reuse the retained equation without another promotion. Verify
  each selection with a closed form and an independent Sturm count.
- Extend the fourth-root Pell tensor fixture to the direct polynomial
  and rational constructors. The parent failed polynomial isolation.
  Check the same quartic and exact value under both policies, with
  denial at 511 bisections and success at 512 on the polynomial path.
- Refusing the refined domain (408 bytes) or retained source reduction
  (200 bytes) aborted separate debug processes. Reserve each owner
  with a checked single-entry row. Retry in the next batch component
  or on the same map after `StorageUnavailable`.

Interval Horner bounds contract to the selected value. A nonzero
denominator stays separated on a sufficiently small neighborhood.
The original denominator is checked before cancellation or reduction.
A reduced quotient can use the original branch if it cannot prove
continuity on the current box. For rational selections double cumulative
depth after eight short batches. Beyond those batches, image selection
requires a finite enclosure and a decided count. Distinct roots of the
nonconstant eliminant have positive separation. The missing-enclosure
test stops at 64 steps. Symbolic bounds keep the short limit. Degree
limits, machine depth, storage and explicit work limits still apply.

### Review

Reconciled the three solver modules with their previously reviewed
parent hashes and checked all changed paths and callers. Reviewed
point replay, interval arithmetic, projection budgets, native image
fixtures and the Hypercurve fuzz drivers and policy helpers below.
Corrected the strict interior condition for a Bézier root. Removed
three forwarding functions and updated nine calls without changing
predicate order or assertions. The ordinary integration helpers with
similar names retain distinct certainty behavior. Only the changed
tests in `represented_roots.rs` and `tensor_sign_storage.rs` were
reviewed in those two large integration files.

- Whole-file SHA-256 `crates/hypersolve/src/algebraic_polynomial_image.rs` `ae5ebfbb51472560a97a2a0f50d9aef641941b058228e1eb6b7b9c1c46f3b2e0`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_rational_image.rs` `304cdf30a97de9e40f5815417fd5f8703985a4dbade895e8240a6915671620b7`
- Whole-file SHA-256 `crates/hypersolve/src/root_isolation.rs` `f1fd474a39ea30f320af97eaae3260640c921a435181c0e777033672dbf08745`
- Whole-file SHA-256 `crates/hypersolve/tests/exact_value_root.rs` `58c0be8a4f0123edbbc0a9ae57c997397dd52a91a9dc8dd4156eecb7b241b4c7`
- Whole-file SHA-256 `crates/hypersolve/tests/real_interval_migration_contract.rs` `1d8568200d9ed03ba78f56512e031eadd4bc8fa1203287e948b5f8ba86ae6908`
- Whole-file SHA-256 `crates/hypersolve/src/algebraic_fiber/tests/projection_budget.rs` `bbe06b003d629c457d923bfd8827f65660ba3a8ffee6e27ca2ac684b6e75318e`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/support.rs` `670bb295e1b1110f9df2f0306381874dc2af993a6f82fc536c67ac2c1fd01242`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/bezier_algebraic_image.rs` `c04994b552a02d70500ec0599ce796149f6228c819bf96a779b6a5ccafd52d0f`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/bezier_algebraic_parameter.rs` `192d6f61a8c7b54fe4fc1ab205eae5f50bb958494800cd23e3f75288a08a0fb9`
- Whole-file SHA-256 `crates/hypercurve/tests/retained_bezier_images.rs` `d89a1991058960ef2632acda1f7ee131396edd8159437e4d5ef04c53f2201b22`
- Whole-file SHA-256 `crates/hypercurve/tests/support/retained_bezier_images.rs` `f3529a9a8439ea8e3d172f6402e3e0feaaaa2ea321d1f7701af230fa32be14a0`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/bezier_arrangement.rs` `e2dda7be55bdca7273441ebcb3193dac85e0bfcaddd5e8e12e2c9177169c76a7`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/bezier_split_materialization.rs` `49191677986695a29b2517535cd12c48daeffe372e08b308e914f2e27734f15f`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/curve_self_intersection.rs` `ff350939e1950e498caff05c72c752c5b1e988c41b60d41814faf3c486671cf6`
- Whole-file SHA-256 `crates/hypercurve/fuzz/fuzz_targets/straight_skeleton.rs` `b0be005578f7c3e427183e6f83b7e23e85da5d0f6cf498a9ca1e23865149aa47`

### Checks and limits

Stable passed 757 Hypersolve units, 607 integrations across twelve
suites, 41 doctests and 124 integrations without defaults. Release
passed 127 units and 607 integrations. Nightly checked documentation
on all 757 units and 497 tests in five integration binaries, running
127 units and all 497 integrations. Release WASI passed 482 tests
under Node. Only `sturm_word_temporaries` was host only in those
four suites. Public and private Rustdoc with warnings denied passed
2,338 local field checks, 1,363 and 1,674 derived method checks and
link checks on 1,098 and 2,479 pages.

Hypercurve passed 37 units and 46 integrations. The 35 parameter
and retained-image cases passed again after the fixture edit. Both
fuzz manifests checked all binaries. Six private Hypercurve driver
inventories passed and 15 fixed inputs passed before and after the
caller changes. The five debug binaries lost nine forwarding symbols.
Their combined text, data and BSS changes ranged from −16 to +16
bytes per binary. This was fixed replay only. Formatting, the four
README tests and warnings-denied Clippy passed for the solver library
and tests, retained-image test and five changed driver binaries.

Source inventory found literal documentation on 1,301 of 1,301 block
locals and 104,136 of 106,073 declarations. The other 1,934 modules
and three README includes supply documentation separately. Semantic
coverage remains open. Full CI was waived.

### Release measurements

Six matched cases per policy retained identical reports, dispatch,
work and allocation samples. After eight warmups, alternating pairs
timed 256 calls including report drop. The median of the twelve
relative median changes was +2.44% for six pairs on CPU 8. With 24
pairs each it was +2.08% on CPU 8 and +2.12% on CPU 9. Warm map reuse
slowed by 3.96% to 5.28% in the longer runs. The development probe
grew from 3,551,024 to 3,571,496 bytes across text, data and BSS.

Seven individual calls on CPU 9 gave these medians. The matched parent
could not complete these cases. All measured heap deltas returned to
zero after drop. No stack, process memory or shipped size claim.

| Fixture | Promotions | Bisections | Peak live growth in bytes | Strict µs | Approximate 512 µs |
| --- | ---: | ---: | ---: | ---: | ---: |
| Inverse of q | 0 | 256 | 5,064 | 438.13 | 431.90 |
| Positive quotient | 1 | 128 | 16,104 | 2,128.98 | 2,132.62 |
| Pell polynomial | 1 | 512 | 28,408 | 2,483.27 | 2,495.55 |

Checked the [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
against the archived 20 IDs with 40 failures and four controls, plus
R7 and R9. No new upstream run or finding.

Local evidence branch `rustdoc-unary-20261231` at
`0bc4db3da4554b817a2dc4e9fb940a304d2eae70` retains
`docs/evidence/2026-12-31-unary` (102 files, 464,183 bytes,
digest `6eddfaea219ac73c42a5ab3a308f516ea6db2d499866172ab44e4ac7f7a314b2`).

## Native curve views and skeleton work limits (31 December 2026)

### What failed at `b19fb9baa`

After a denied root refinement, both native views could still return
a stored line. On the triangle (0,0), (4,0), (0,4), neither public
skeleton schedule nor any of the four contour predictions propagated
the required refusal. The regressions inspect the inner results before
the enclosing receipt masks them. Refusing the path's 144-byte row of
three segments separately aborted the parent process. These are
Hypercurve publication and allocation errors under P6, P8–P11,
P17–P20 and P35–P37.

### Source and proof boundaries

Reviewed five complete files (1,560 lines) and the changes to the
five public contour methods in `straight_skeleton.rs`. The prior
[whole-file review](rustdoc-integration-status.json) covers the rest of
that file. Removing exactly the five guards and their documentation
reproduced every other non-whitespace character of the recorded parent.
Examined relevant work, policy, storage, error and downstream code
without crediting additional whole files.

- `curve_native_image.rs` borrows stored geometry. Otherwise a strict
  oriented segment proof takes priority. Only an unsupported proof
  permits recovery of a single represented Bezier. Taking ownership
  can clone a borrowed carrier. The source keeps the parameter chart.
- `curve_native_segment.rs` checks complete traversal, including
  retained ranges and circular chart seams. A support fit alone cannot
  certify a simple traversal. Both views use the same strict callback,
  check active work on entry and before publishing success, and keep
  the affected family on a native-topology blocker.
- `bezier_region/native_fragments.rs` distinguishes missing scalar
  endpoints from uncertain decisions. Affine substitution precedes
  reversal. A cubic selector without a represented scalar still has
  no such image. The selected-root witnesses remain with the source.
- `tests/native_curve_images.rs` checks identity of borrowed geometry
  and recovery of the reversed middle half from (4,3) to (0,3).
  Under both policies, a fresh zero budget suffices without charges.
  The two views together make eight structural sign calls on initial
  recovery, zero on reuse and two rational line admissions on each
  pair of recoveries. The parent release probe passes the initial
  counts before failing the denial check.
- `straight_skeleton/path.rs` reserves one checked segment per edge
  and polls at each edge. Refusal returns an unattributed storage
  blocker. Cancellation at reservation preserves the outer cause.
  The same path then yields four nodes, three arcs and one incenter
  at (r,r) at time r = 4−2√2. Strict comparison checks the value
  across expression forms. Both public schedules and the four
  predictions poll work around construction. The triangle takes
  24 Hyperlimit calls through either schedule and 4, 4, 4 and 25
  through the trajectory, local, splice and global queries.

The contour scheduler still allocates unchecked support and trajectory
rows, local prediction flags and an input line row. Splice and global
prediction also collect vectors. The checked path row does not provide
a total memory budget. The graph can still report a
geometric blocker. See the [caller guidance](../MIGRATIONS.md#handle-work-refusal-in-native-views-and-skeleton-queries-2026-12-31).

### Cost and separate solver experiment

The release probe compared ten completed queries under both policies
on CPUs 8 and 9. Each comparison used 16 alternating pairs after eight
warm calls per batch. Debug renderings, dispatch snapshots and allocator
measurements matched byte for byte. The stored line needed no allocation.
The reversed restriction needed one 24-byte allocation per view. The path
made 413 requests for 36,272 bytes, with 8,176 peak incremental live bytes,
1,960 retained and zero net after drop. These are requested heap bytes
in a warmed process. The probe does not measure stack or process RSS.

Deferring the family lookup until a work scope is active cut the stored
borrow median to 21 ns from 35–36 ns in the first guarded build.
The parent took 15 ns. Copying a segment rose from 50–51 to 58–59 ns.
The reversed image and segment took 0.906–0.919 and 0.890–0.894 times
their parent times respectively. The two triangle schedules took
0.973–0.980 times the parent. Local prediction rose 2.3–3.7%.
All ratios are paired medians. The development probe grew from
16,638,389 to 16,646,597 bytes by GNU size. No shipped-size claim.

Separately, repeated the [unary probe](#unary-images-and-rational-map-storage-31-december-2026)
on its two revisions. Over 24 alternating pairs per policy and CPU,
warm map calls took 4.6–5.5% longer. Swapped only the two checked box
changes between revisions in disposable builds. Pooling both policies
within each CPU, checked storage changed warmed time by factors of
0.987–0.988 with the earlier refinement code and 1.031–1.033 with
the newer code. All four ordinary traces and allocation reports agreed.
Keeping the box helper out of line on the new revision added 1.0–2.1%
to warmed medians. No solver edit retained. These experiments show
interaction between builds without isolating an instruction-level cause.
The unchecked variants cannot handle the original refusals.

### Checks and limits

Stable all-feature runs passed 78 focused unit tests, 46 integration
tests, 22 doctests and focused Clippy with warnings denied. The
no-default build passed 18 checks and the release build passed 92.
Nightly repeated the 124 unit and integration cases. WASI passed
45 integration tests. The host also ran concurrent cancellation,
excluded on the single-threaded guest. Seven Hyperbrep edge and affine
image tests and two Hypercircuit panel tests passed. Counts overlap.

Public and private Rustdoc passed with warnings denied. Checked 3,451
fields, 671 derived methods on 239 public pages and 2,315 on 993 private
pages. Links passed across 603 public and 4,194 private pages. Expanded
checks covered 3,919 unit tests and 46 integration tests. The source
scan found literal documentation on 1,301 local declarations and
104,140 of 106,077 parsed items. Inner module docs account for 1,934 more
and README inclusions for three. All 115 integration digests matched.
These inventories do not establish semantic coverage. Full CI was waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md) matches
the archived 20 serial IDs, 40 failures, four controls and the separate
R7 and R9 evidence. No new upstream finding or run.

Local evidence branch `rustdoc-map-20261231` at
`816e2970b56abfcecd611f16c441a761ba039f30` retains
`docs/evidence/2026-12-31-map` (140 files, 611,997 bytes,
digest `fe69bc04e61bab88fd18081b990f55820e9b5ef94c5ba5cb50a2cd879f14b3c6`).

- Whole-file SHA-256 `crates/hypercurve/src/curve_native_image.rs` `3c475c8d8153a9b7377ecfe1662013395250fa10b005ce385cdffbd1c292cf75`
- Whole-file SHA-256 `crates/hypercurve/src/bezier_region/native_fragments.rs` `4abb28be93b8defd62637288209a99cedd43a054c94ba7337b3bde2de78d6fe9`
- Whole-file SHA-256 `crates/hypercurve/src/curve_native_segment.rs` `a2daa7f9ff7b48b8dbde94075a39a14e363333cc8d7aa651687006334009b5db`
- Whole-file SHA-256 `crates/hypercurve/tests/native_curve_images.rs` `c4d963ba5bbae9019e104ebe9750eb5a703f86b7e49cbf68822d64c0be1faf22`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/path.rs` `9e7549213921c877059156d5789088adcd81d4b767b293a0af222b2dc08f0dc6`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton.rs` `ed92c8af409b5249e865b9bcb33388381823fb36955b99d9e38fb1ad7a722195`

## Skeleton workspaces and conic branches (31 December 2026)

### Reproduction and scope

At `4df18c507` the focused 78 unit and 20 integration tests passed.
The missing Hypercurve contract was recoverable storage failure in
straight skeleton construction and prediction on finite line and
circular contours (P6, P8–P11, P17–P20 and P35–P37). Returning no
event, an uncertain predicate or a partial graph would change what
the caller learns about the geometry.

Returning null for a single allocation aborted each isolated parent
process on this x86-64 host. The triangle needed 432 bytes for oriented
supports, 1,416 for trajectories, 24 for line references, 456 for
moving lines and three for turn flags. Two smooth semicircles needed
144 bytes for vanish events. The circular cap needed a 440-byte conic
branch. Refusing the sector's
432-byte triple also aborted. Its original collector requested
only one row with this layout. The new exact reservation for
three initial supports now uses that layout too. The sector test
therefore skips the first matching request. Four growth probes on the parent missed the checked
append path for a local event, a splice, a squeeze and a projected
line split.

### Source review

Read eleven complete files (3,908 lines) and the changed sections
and callers in `straight_skeleton.rs`. Its unchanged text retains
the [parent review](rustdoc-integration-status.json). Applying and
reversing the archived patch checked the source against that parent.
Reviewed only affected parts of `straight_skeleton/tests.rs` and
supporting allocation and policy code. They receive no new file credit.

- `initial.rs` builds the oriented equations, source records, time-zero
  nodes and cyclic index row in source order. The predecessor of edge
  zero is the last edge. The shared node starts the outgoing edge.
  Trial splices copy the node template and records, build an independent
  cycle and reserve space for the possible new node and support before
  the transition. Contact triples use checked storage in the requested
  order, including the bubble and convex schedules.
- `smooth_circle.rs` checks the centers, orientation and angular
  progress before treating a closed arc chain as one circle. Repeated
  traversal must not become a single sweep. A fresh traversal of the
  same arc references replaces a temporary vector. The local queue
  still emits one vanish event per source edge.
- `trajectory.rs` distinguishes straight traces, seams and conic
  branches. Eliminating time between two circles depends on center
  separation and the difference of signed radii. Equal radii with
  distinct centers can select a bisector without an affine clock.
  The graph now checks ownership of conic branches and the outer
  generated bisector provenance before publishing an arc.
- `pair_tracking.rs` solves full carriers at a fixed time. The signed
  coordinate along a line or side of the center line selects the
  curved branch. At a departing tangency two choices require a hint.
  A persistent seam uses the recorded point and live radius at its
  start time. The scheduler still has to check finite edges.
- `tangency.rs` orders future contacts before any pending collapse.
  A new splice at zero radius has an outgoing sign from its derivative.
  A source at its apex needs a collapse transition. A terminal pair of
  circles must also pass the side test for both directed junctions.
- `support_events.rs` eliminates the common quadratic terms of two
  moving circles. Independent spatial equations give affine position
  in time. A remaining line or circle determines isolated times.
  Parallel equations can fix one time, exclude contact or leave a
  continuous family. A proved expired pair can exclude a future
  contact even when another comparison is unresolved.
- `event_nodes.rs` and its tests distinguish equal time and point from
  separation in either coordinate or time. They exercise a later
  identity witness after an undecided comparison, a separation of
  `1e-200`, equivalent symbolic coordinates and accumulated incidence.
  `ridge.rs` requires opposed normals, `c₁ + c₂ + 2t = 0` and both
  endpoint incidences at the ridge time. After a collapse, a positive
  dot product of the endpoint displacements locates overlap on the
  same ray. Squared lengths select the shorter side or remove both.
- `straight_skeleton_circular_pairs.rs` checks orientation reversal,
  selected lens and crescent arcs, complementary material, unequal
  radii, terminal geometry and single versus repeated sweeps. The two
  hyperbolic branches at time one must reach `(1/2, ±√15/2)`.
- `tests/workspaces.rs` tests both policies. Refusal must survive
  nested scheduling as `StorageUnavailable`. With a cancellation
  token the inner query must report `BudgetExhausted` and the outer
  receipt must identify cancellation. Retries check the complete
  ordered result. For the radius-five cap on the chord `y = 3`, deny
  each conic owner separately. On retry both traces satisfy
  `x² + 16y − 64 = 0` and reach `(0,4)` at time one. Points
  `(±2,15/4)` on the respective branches have time `3/4`.

### Measurements and limits

Deferring all trial state changed the zero constructor counts from
14 to 11 on the triangle splice query and from 127 to 121 on the
notch squeeze. Temporary rational counts fell by the same amounts.
The new assertions failed on both. Keeping the source
nodes and copying them restored those counts. The tests also pin
predicate counts. Fixed arrays of three supports increased the local
reservations in the predictor, bubble and convex routines by 336,
384 and 336 bytes. We kept checked heap rows instead.

Compared 16 warmed queries under STRICT and APPROXIMATE_512 against
the parent. All 32 Debug outputs and dispatch snapshots matched.
No serialized format changed. The release probes measure completed
calls through output drop. No measured request count, requested bytes
or peak live bytes increased. With the result held, live bytes matched
in every pair and the net change after release was zero. The notch
squeeze went from 852 requests to 847 and from 8,696 to 7,544 peak
bytes. Two splice trials on the bubble contour went from 13,928 to
13,288 peak bytes. The three local stack reservations were 808, 824
and 1,144 bytes versus 1,048, 1,064 and 1,336 on the parent. These
prologues cannot bound whole-call stack use or allocator overhead.

Each quiet comparison used 16 alternating pairs per CPU (8 and 9)
and policy. The range of paired median ratios was 0.912–0.920 on cap
events, 0.979–0.988 on the sector graph and 0.976–0.980 on the bubble
graph. Triangle path and contour schedules ranged from 0.970 to 1.005.
Smooth semicircle prediction rose from 740–744 to 924–932 ns. Cap
trajectory prediction rose from 5,256–5,316 to 5,555–5,573 ns. Keep
the recoverable failures and cancellation checks and investigate
both regressions. GNU size totals for the two development executables
went from 16,130,489 to 16,318,905 and from 5,124,473 to 5,140,861
bytes. These measurements do not establish shipped code size.

The scheduler still has unchecked allocations in adjacency maps and
sets, scalar and nested provenance clones, pair and triple solvers,
event and collapse lists, ridge arcs and later cycle updates. Some
inner loops have no work poll. These checks establish neither total
resource accounting nor closure of mixed skeleton operations.

### Validation

Stable all-feature checks passed 85 selected unit tests, 46 integration
tests and 22 doctests. Clippy passed with warnings denied on the
library and five integration targets. Without defaults, 83 unit and 20
integration tests passed. Release passed 85 unit and 20 integration
tests. Nightly passed 85 unit and 46 integration tests and checked
the expanded declarations for all 3,926 unit and 46 integration tests.
WASI passed 45 with the concurrent cancellation test confined to the
host. The skeleton fuzz target replayed 24 fixed inputs covering four
line fixtures at scales 1, 8 and 16 in both directions.

Public and private Rustdoc passed with warnings denied. Checked
3,451 fields, 671 derived methods on 239 public pages and 2,315 on
993 private pages. Links passed across 603 public and 4,199 private
pages. Formatting passed. Literal docs cover 1,301 block locals and
104,160 of 106,099 parsed declarations. Inner docs account for 1,936
and README inclusions for three. All 115 integration digests matched.
These inventories do not certify semantic coverage. Full CI was waived.

The [CORE report](../../crates/comparisons/CORE_BUG_REPORT.md)
still matches the archived 20 serial IDs, 40 failures, four controls
and separate R7 and R9 records. No new upstream run or finding.

Local evidence branch `rustdoc-wave-20261231` at
`0efb7f84c54f98ece875581ec49298e19586cd0b` retains
`docs/evidence/2026-12-31-wave` (153 files, 697,696 bytes,
digest `490f1cd122d0079a4e69b6b4540930e59201fed2aaea71957c9199ec11edb9ef`).

- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/workspaces.rs` `f23de5eb9deea978c7904d33463d79b28c7f61fd213fb807cf9ea7965e756721`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/smooth_circle.rs` `9d5586bd81cffd869e85cf97700e79b2fb53a9536357f335639d25b81712d0c1`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/trajectory.rs` `c1e31c6d434ec22334c9ac5e2c4ec54503e915d46c6ee4333f5f40a505e7906e`
- Whole-file SHA-256 `crates/hypercurve/tests/straight_skeleton_circular_pairs.rs` `ed818839934f63e6282e05aefaf22350e45dc10f79a16683395f6732cbaa7d88`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/initial.rs` `29b674975ed45ecc4bf1b7fbf50385c6173c9bf15a38cec949b0b1a85c2deb69`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/event_nodes.rs` `066926d6e7488ef6b668b719f3045fb21efb454dee83d1e865a3fdcaf95f73bd`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/event_nodes/tests.rs` `8f80203be78594d5a31107e7458a7a1dbde82a76895f8012cdba5603a459cc85`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/ridge.rs` `70fc74ab5d9a7c2c738ea7099579daadafcd32c36b83df42185ded1ec3514b90`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/pair_tracking.rs` `356073f12e634fab802d86459cb143210be96061ec27c1b4418664e0ae9cd96f`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tangency.rs` `d5cc431a1dce0a0e5f7d234e26750f32a4280f04fa1530c3ef4b02d47b64e77a`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/support_events.rs` `dc8930bc08f993a5641c74993b22c276ed0fa166348994ae7ba2934962c8a949`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton.rs` `6d538008050383f74fa2a6f866a6ac3b62b605f548adf9f4b0fbb6e5cfd59228`

## Moving support contacts and skeleton tests (31 December 2026)

### Scope and evidence of failure

Reviewed the 65 tests and shared fixtures in the original
`straight_skeleton/tests.rs` and followed their private and public
consumers. The 17 versions below comprise nine newly reviewed files
and eight updates to previously reviewed files. The earlier reviews carry over
only for unchanged sections. P6, P8–P11, P17–P20 and P35–P37 govern
exact branch identity, order, failure and evidence for finite moving
lines and circles. The owner is Hypercurve's support solver. Its
callers need every admissible point or an explicit failure.

On `20eb658d4`, 83 skeleton tests passed. Denying 8, 16, 16 and 56
bytes in isolated runs aborted line intersection, two-circle
intersection, parallel-line triple contact and line tangency. A fifth
probe missed the circle tangency growth hook. Eight tests using
typed hooks missed the intended reservations, including public reflex
splice and notch squeeze queries. The archive retains both reproductions.

### Changes and limits

Pair tracking now checks point construction and reserves either one or
two slots before publishing a result. Branch selection keeps one match
and rejects a second as degenerate. Tangencies and three-support events
check growth, roots, timed contacts and point ownership. Two existing
linear equations can be borrowed. Other cases reserve the two cone
differences together. The solver keeps the existing predicate sequence,
strict future comparison and geometric blockers. Storage refusal leaves
no partial contact list. Public predictions propagate the existing
`StorageUnavailable` reason.

The initial support, vertex trajectory, smooth circle validation,
multiple-turn fallback and vanish loops poll work at the same places.
The inactive path checks for a scope. An active scope still checks
exhaustion before each item. Cancelling at reservation of the trajectory
or vanish row tests the inner error before the outer evaluation reports
cancellation. Event clusters, later cycle and ridge growth, nested
provenance copies and scalar allocation remain open. This work gives
no whole-operation memory bound.

### Regression review

- Six new tests exercise both policies. They recover the moving-axis
  intersection, both radius-five circle points `(3, ±4)`, both
  parallel-line contacts `(2, ±3)` at time 2, the line tangency and
  both circle tangencies at times 2 and 6. The triple at `x = y = t`
  admits only `√2 − 1` from `t² + 2t − 1 = 0`. The public splice and
  squeeze fixtures check refusal and recovery through their callers.
- The eight modules separate admission, trajectories, circular edges,
  splices, simultaneous events, polygons, finite contacts and full
  carriers. The move preserved all 65 bodies before strengthening.
  A second check retained every original test name and checked the
  normalized statements in order. No repository script or workflow
  selected the old test paths. Shared helpers use the existing test
  scalar constructor.
- Four tests gained assertions. Compare reduced paths against full native
  graphs and check the square collapse. Require the rectangle ridge from
  `(1,1)` to `(3,1)` at time 1. For the bubble, both contacts use
  `2t = 1 + 2/√365` and the correct signed side normal. In the mixed
  polygon, compare both child states, nodes and arcs through time `17/2`
  after the split at `(87/4,7/4)`. An initial assertion that all
  completed cycles empty their supports failed. Terminal line pairs
  can remain as ridges. The regression compares the scheduled result
  with explicit splitting and completion, retaining the independent
  contact and time checks.
- The other fixtures distinguish finite sweeps from supporting circles,
  collapse from expiry, a seam from a new vertex and a transition
  fixture from a feasible wavefront. They include the near-collapse
  sweep at `1 − 2⁻⁴⁰`, delayed conic starts, detached disks, reversed
  contours and shared versus distinct simultaneous nodes.

### Completion and cost

On the recorded Xeon host, compare 16 alternating release pairs per CPU
and policy after eight warmups. The 11 main and five contact cases under
`STRICT` and `APPROXIMATE_512` matched all 32 parent Debug outputs and
full dispatch snapshots with certified evaluations. Retained bytes
matched and live deltas returned to zero after drop. No interchange
format changed. These probes did not test file serialization.

For the notch squeeze, allocation requests fell from 847 to 833,
requested bytes from 88,984 to 86,424 and peak live bytes from 7,544
to 7,160. Bubble graph construction used 3,587 requests instead of
3,597 and peaked at 21,712 bytes instead of 22,096. The sector
graph and both sector and bubble local predictions each saved one
request. Other measured allocation counts matched the parent.

The first comparison reproduced the previous smooth event slowdown
of 25.0–26.6% against `4df18c507` and a 4.2–6.8% conic trajectory
slowdown. Changing the common work poll helped the ring but slowed
triangle splice prediction by 2.6–4.1%. Checking just the contact
storage gave mixed results including 2.3–2.7% slower reflex prediction.
Keep the five local polls. Relative to `20eb658d4`, paired median
times on the quiet repeat fell 5.4–8.3% for the ring, 8.8–9.6% for
conic trajectories and 1.4–2.2% for the squeeze. Cap event times rose
3.1–4.6% and local triangle events rose 0.8–1.8%. Against `4df18c507`
directly, the ring still took 14.8–17.6% longer and conic trajectories
took 4.2–5.6% less time.

The additional contact sample varied between runs. Sector local events
ranged from 0.3% faster to 1.1% slower initially and took 4.2–4.6%
longer on the quiet repeat. Bubble splice times rose 0.8–2.4% and
3.0–4.1% respectively. Both full graphs stayed within 1.2% by these
medians. The archive separates ten incomplete lines from the complete
repeat after a missing scratch executable. GNU size totals fell from
16,318,905 to 16,134,585 bytes and from 5,140,861 to 5,128,581 bytes.
These measurements cover development probes. They establish neither
shipped size nor a speed guarantee for arbitrary contours.

### Checks and retained evidence

- Stable all features passed 110 focused units, 46 integration tests
  in five suites, 22 doctests and focused Clippy with warnings denied.
  No default features passed 89 units and 20 integration tests. Release
  passed 110 units and 20 integration tests. Nightly passed the same
  focused 156 as stable before doctests. WASI passed 45 integrations,
  excluding the host thread case. The fuzz target replayed 24 fixed
  inputs covering four shapes, three scales and both traversals.
- Warning-denied Rustdoc checked 3,451 fields, links on 603 public and
  4,201 private pages, and 671 public and 2,315 private derived methods.
  Nightly checked 3,474 fields and 3,932 documented unit tests plus
  five expanded integration targets. Formatting and all 115 registered
  digests passed. The scanner found 1,301 documented local declarations
  and 104,168 literal docs among 106,115 declarations. The remaining
  1,944 inner module docs and three included READMEs were resolved
  separately. Inventories alone confer no review credit.
- Reconciled the CORE report with its archived source and results,
  including 20 serial IDs, 40 failed checks, four controls, the R7
  quotient probe and five R9 rows. No new upstream run or finding.
  Full workflows remain waived. The toolchains were unchanged.

Local evidence branch `rustdoc-polls-20261231` at
`9614ef098885db04e18c3bb5a17fdece3c17edac` retains
`docs/evidence/2026-12-31-polls` (121 files, 913,413 bytes,
digest `4fafceaf63e7449d5ddc2b1673499a0ed4db62acaa99e304e075c5f9e7b02c42`).

- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests.rs` `d94203040f9cbc004fd29fd3f572c4fe1c6a298528a3c9a0aa06dfdc2d388ab3`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/workspaces.rs` `be018c4c666afbe81bc6ecbc3fbdcc486e01633d2602c4ab7ad454740ace36c1`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/pair_tracking.rs` `517b55cc847e06c0857071174d5e128e07a296c187833451c7618530ca2a2315`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tangency.rs` `7b4c2ba630005c724bfacf526efdab93536212009f00ea5e58debbbf6ac5bddd`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/support_events.rs` `122573e88b68645738908b24139464f6fa4b32a1a33ba9ab4496a94dd3d41f25`
- Whole-file SHA-256 `crates/hypercurve/src/storage.rs` `0e6547fa310c8a07b6b7899b4a9de290ebbf5735e74a43862cf2d47ce2e8bd05`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/admission.rs` `570706d8a8ee5f576023e03f5a35e75113c7e25d222add2389a63c9647c9306f`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/carriers.rs` `14914ba78ae757bf24d6b49e2ff681bb5931aaaaa95add53b724623727ba8aeb`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/circular_edges.rs` `72ba046a3dec458700c06612b878ac29f1abfa26cb5f7a559d4a19ab736d41cf`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/contacts.rs` `4a1f29dd456eb083aeffda9fc4ba3fd0b27497262de73ef78d11133bb8e75f6b`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/polygons.rs` `277ca008fbac4204e4f1795184fc2eeadf53fb9c22e71d9caa1fd264b1dd3a64`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/simultaneous.rs` `533cee6689cfe352bb0e5f4f0d8e3eb65ad15a104e81733df7503681d1568569`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/splices.rs` `6366bb9d492924708c93b7330ff3ccb5433bf661e72498aa35fa8e09b038236f`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/tests/trajectories.rs` `2cb185569f987ed33380575825da4593d89f10961744b9ccae9d83c9a16ae462`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton.rs` `f40529ef85e09ee3edc6a420ddbdb2a041e988b3ca1a845d6676558fce5ce8b7`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/smooth_circle.rs` `4f11712306ef76218a48c399bf9af44163fb03edccfed0dacc80be533a63f42f`
- Whole-file SHA-256 `crates/hypercurve/src/straight_skeleton/initial.rs` `1d1b33eb7368a30d069fd80f863639f1afcaa3f290c2ef729716b77aca0236ce`
