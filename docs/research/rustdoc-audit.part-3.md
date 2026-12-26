# Rustdoc audit records from 13 to 15 December 2026

[Return to the main audit](rustdoc-audit.md#mid-december-review-records)

## Hyperreal logarithm cancellation, inverse latitude and arithmetic fixtures (2026-12-13)

Reviewed `crates/hyperreal/src/real/arithmetic/isometric_latitude.rs` and
`crates/hyperreal/src/real/arithmetic/tests.rs` in full from `f0051d4fa`.
The arithmetic fixture review covered the exact rational sign oracles, the
binary64 normalization reference and its constants, the enclosure checks,
the polynomial root witnesses and the feature-gated size and dispatch assertions.
The 3D orientation underflow regression now also computes the positive
determinant sign from the original twelve exact binary64 coordinates.

Traced the axis-ratio domain check through
`crates/hyperreal/src/real/arithmetic/elementary_functions.rs` and the
retained inverse through scalar enclosure refinement and ellipsoidal
Mercator. On the base revision, setting the stop flag on a rational axis of
3/5 after constructing the inverse of 3/7 still yielded a latitude enclosure.
The specialized logarithm had discarded the flag. The logarithm now transfers
the operand's flag to its result after the existing domain and class dispatch.
The arithmetic regression covers nine inputs across rational, radical, rational
power, exponential and generic paths, including a separate handle to a shared
constant. The public regression in
`crates/hyperreal/tests/inverse_isometric_latitude.rs` compares the resumed
latitude with independent MPFR bisection. A second regression checks exhaustion
at the equator when the axis sign is unresolved and successful exact-zero
retry after finer sign certification.

The following source blobs match their recorded revision byte for byte. For
the first fourteen files the revision contains the earlier whole-file review.
For the last file the whole-file review was at `ef4f1b601`. Reviewed its
subsequent change at `29bd9d158`, which checks the cyclotomic field-degree
boundary and oversized turn orders that previously produced an exact zero.

| Source | Matching revision |
| --- | --- |
| `crates/hyperreal/src/computable/node/acos_complement_range_tests.rs` | `d4fdb6004` |
| `crates/hyperreal/src/computable/node/asinh_range_tests.rs` | `d4fdb6004` |
| `crates/hyperreal/src/computable/node/atan_range_tests.rs` | `d4fdb6004` |
| `crates/hyperreal/src/computable/node/atanh_rational_range_tests.rs` | `d4fdb6004` |
| `crates/hyperreal/src/computable/node/imported_domain_tests.rs` | `c0b743b16` |
| `crates/hyperreal/src/computable/node/representation.rs` | `6dd7c602c` |
| `crates/hyperreal/src/computable/node/ring_native_domain.rs` | `9755fa1c6` |
| `crates/hyperreal/src/computable/node/ring_native_projection.rs` | `9755fa1c6` |
| `crates/hyperreal/src/computable/node/ring_native_sign_tests.rs` | `9755fa1c6` |
| `crates/hyperreal/src/computable/node/ring_native_reduction.rs` | `75dba5e1f` |
| `crates/hyperreal/src/computable/node/ring_native_relations.rs` | `75dba5e1f` |
| `crates/hyperreal/src/computable/node/ring_polynomial_tests.rs` | `852ea34c7` |
| `crates/hyperreal/src/computable/node/trig_range_proof_tests.rs` | `6f9a86819` |
| `crates/hyperreal/src/real/arithmetic/pi_laurent_compaction.rs` | `8db2f15ca` |
| `crates/hyperreal/src/computable/node/cyclotomic_zero_tests.rs` | `29bd9d158` |

Native all-feature runs passed 118 selected scalar library tests (including
all 58 arithmetic fixture tests), 11 inverse-latitude integration tests and
nine downstream Mercator and isometric-dispatch tests. The logarithm stop-flag
unit test also passed with default features disabled. A standalone consumer
in that configuration passed on native and WASI Preview 1. It
checks cancellation and retry against the independent angle atan(3/4), and
the equatorial axis-sign exhaustion and retry. Private all-feature Hyperreal
HTML and Clippy for the library and test targets passed with warnings denied.
Workspace formatting and all 19 audit-script tests passed.

Macro expansion retained documentation on all 66 authored arithmetic fixture
functions and eight local constants, and registered all 58 tests. The inverse
latitude integration target retained documentation on all 15 authored functions
and registered all 11 tests. Private Rustdoc JSON contains prose for the
inverse method and its impl, the public logarithm and its positive-domain helper.

The scope inventory now finds an exact ledger reference for all 301 tracked
Hyperreal Rust paths and 2,859 of 3,213 Rust paths repository-wide. The count
includes partial reviews. Per-item and configuration review remains open.

## Hyperpath board containment and clearance evidence (2026-12-13)

Reviewed `crates/hyperpath/src/pcb_circular_board.rs`,
`crates/hyperpath/src/pcb_obround_board.rs` and
`crates/hyperpath/src/pcb_shared.rs` in full. Checked the rectangular,
convex and orthogonal board reports in `crates/hyperpath/src/pcb.rs`,
including contour admission, segment contact classification and the units of
the optional margin. These P8, P9 and P19 checks concern straight traces
and the existing nonnegative PCB spacing domain.

On `f5da70db4`, ordering two almost equidistant endpoints could prevent a
disk from certifying that both endpoints were inside. A capsule stopped at an
undecided endpoint even when the other was outside. A rectangular pad with an
undecided left margin lost its proved negative bottom margin. Convex and
orthogonal boards also lost independent endpoint violations. The public
cases in `crates/hyperpath/tests/pcb_clearance_certainty.rs` use the known
2⁻²⁰⁴⁸ residual and both predicate policies. Disk and capsule checks now share
the signed erosion and squared-distance rule. Rectangular reports return the
first proved violating margin in their existing traversal order. Unresolved
conditions still prevent a clear result.

Three orthogonal-board witnesses previously returned `CertifiedClear` at
zero clearance. A trace covering an entire edge violated the same positive-length
overlap rule as a partial overlap. A chord joining opposite walls of a notch
had both endpoints on the contour and an exterior open interval. Subdividing
a pair of walls could also change a proper crossing into two pairwise endpoint
touches. The contour admits only nonzero axial edges. At a boundary contact
strictly inside an axial trace, the contour either crosses the trace or shares
a positive-length interval with it. The checker now distinguishes a contact
at a trace endpoint from one inside the trace. After excluding open-segment
contacts, the open chord lies in a single component of the boundary complement.
If neither endpoint certifies the interior, the exact midpoint distinguishes
material from exterior. The midpoint carries that inference only together
with the contact checks. Tests retain interior chords, isolated endpoint
contacts, both traversal directions, quarter-turns and reversed winding.

Reviewed `crates/hyperpath/fuzz/fuzz_targets/pcb_circular_board.rs` and
`crates/hyperpath/fuzz/fuzz_targets/pcb_obround_board.rs`, including input
decoding, negative shape admission and the known roomy boards. Previously
their arbitrary trace and pad queries checked only for a decided status.
`crates/hyperpath/fuzz/fuzz_targets/support/pcb_board.rs` independently
minimizes the integer squared-distance quadratic over the closed spine.
It uses the projection numerator and clears the positive interior denominator.
A collapsed spine gives the disk case. The signed-byte coordinates bound
all intermediate products within i64. Reviewed the two fixture builders and
sign, approximation and unknown-fact assertions in
`crates/hyperpath/tests/dispatch_trace.rs`.

The following unchanged files match the source blobs of the earlier PCB
review at `0692ec650` exactly. Their repository-relative paths restore the
scope inventory's links to that review.

- `crates/hyperpath/src/swept.rs`
- `crates/hyperpath/src/pcb_convex_pad.rs`
- `crates/hyperpath/src/pcb_orthogonal_pad.rs`
- `crates/hyperpath/src/pcb_obround_pad.rs`
- `crates/hyperpath/src/pcb_oriented.rs`
- `crates/hyperpath/src/specctra/rule_audit.rs`

Ran the final clearance suite on the archived Hyperpath sources from
`f5da70db4` with the current dependencies and test file. All eleven existing
tests passed and all eight new tests failed. With the repairs, all nineteen
passed with default features disabled, with all native features and on WASI
Preview 1. The U-board interval oracle checks all 3,150 horizontal and
vertical intervals in its finite grid. It includes the notch floor, lobes,
exterior and subdivided walls. All 66 PCB path-primitive cases passed.
The dispatch test and five via-fabrication cases passed on native and WASI.
The two disk and capsule fuzz binaries replayed 518 and 519 fixed inputs
respectively, including integer tangencies, collapsed spines, impossible
allowances and random signed-byte coordinates. These were ordinary executable
replays. No sanitizer or coverage-guided exploration claim follows from them.

Private all-feature Rustdoc JSON contained prose for all 48 authored named
declarations in the disk, capsule and shared helper modules. Their twelve
derived trait members have no separate prose. Checked the changed convex and
orthogonal methods and the contact helper in the same output. Expanded both
test targets. All 25 top-level authored functions retained prose and all 20
tests had libtest descriptors. Each expanded fuzz binary retained prose on its
five authored functions. The upstream macro also generated a fuzzer
initialization entry point, a byte-input callback and a private target-body wrapper.
Only its initialization entry point carries separate prose. The scope inventory
references 2,872 of 3,214 tracked Rust files, including partial reviews.

Both all-feature Hypercircuit non-circular-pad autoroute tests passed.
Private Hyperpath HTML, Clippy for the library and affected native test
targets, and Clippy for both nested fuzz binaries passed with warnings denied.
Workspace and fuzz-target formatting and all 19 audit-script tests passed.

## Hyperpath Specctra labels, empty documents and trace clearance (2026-12-13)

Reviewed `crates/hyperpath/src/specctra.rs` and
`crates/hyperpath/src/specctra_syntax.rs` from the raw record fields and
canonical writers through tokenization, envelope traversal, grid conversion
and route construction. The grid records preserve source units and a
denominator. Parsing checks integer ranges, required fields, rule dimensions
and alias bindings. Geometric import separately checks the domains of the
lowered objects. Text geometry import returns traces, vias and arcs. The
record reader retains the accompanying names, rules and keepouts.

On `7b0566aa4`, a quoted parenthesis could serve as a structural delimiter.
The writer could emit nonempty net and layer names that its own reader
rejected. All six writers emitted a route group for empty input, but the
reader rejected this group. The lexer now represents a delimiter separately
from borrowed and escape-decoded atom text. Envelope scanning tracks open
metadata lists and the presence of an explicit route list. It accepts empty
route lists, preserves record order within each family, and rejects metadata
without a route list. It allocates a token sequence and retained output.
The nesting counter bounds stack use for envelope traversal independently of
input depth. Input size, output size and total work have no configured limit.

The arc record importer previously accepted a negative width hidden below the
terminal comparison precision. Both caller policies now require a certified
nonnegative sign before direct or batch import publishes the width. The
original arc carries its existing endpoint and sweep receipts into the route.

Traced the pair report from
`crates/hyperpath/src/specctra/rule_audit.rs` into
`crates/hyperpath/src/pcb.rs` and the distance predicates in
`crates/hyperpath/src/pcb_shared.rs`. For different nets on one layer,
two traces of widths two and four with parallel centerlines three units apart
were incorrectly certified clear at zero required spacing. Their closed
copper sweeps touch. An exact axial gap now distinguishes contact from a
positive spacing shortfall. After proving general straight centerlines
disjoint, the checker can use the minimum of the four endpoint-to-segment
squared distances. It preserves the centerline intersection receipt and only
publishes an axial gap when one has been established. The rotated and end-cap
fixtures have independent 3–4–5 distance expectations, including reversal,
a point segment and swapped operands. An unresolved copper-contact decision
remains unknown under both policies.

Reviewed all four Specctra fuzz targets. The text target now checks exact
replay of arbitrary nonempty UTF-8 labels. The trace-pair oracle and the
parallel-grid property in `crates/hyperpath/tests/path_primitives.rs`
independently test twice the centerline gap against the sum of the full
widths before considering the required spacing.

- `crates/hyperpath/fuzz/fuzz_targets/specctra_route_text.rs` checks mixed records, names, path expansion and the text import entry points.
- `crates/hyperpath/fuzz/fuzz_targets/specctra_route_rules.rs` checks rule scope, signed dimensions, zero denominators and valid grid replay.
- `crates/hyperpath/fuzz/fuzz_targets/specctra_route_rule_audit.rs` checks a selected minimum width on a common integer grid.
- `crates/hyperpath/fuzz/fuzz_targets/specctra_trace_rule_clearance.rs` covers scoped exemptions, closed contact and positive spacing for parallel traces.

The ten cases in `crates/hyperpath/tests/specctra_interchange.rs` exercise
the public parser, writer, importer and rule reports. On the archived starting
source nine failed and the unresolved-contact control passed. The updated
suite preserves typed unknown outcomes and validates the corrected behavior.

All four all-feature native integration suites passed (474 cases), as did
the tokenizer unit test, the ten interchange cases with default features
disabled, and the two downstream Hypercircuit layout tests exercising
Hyperpath. The dispatch, PCB certainty and interchange suites also passed
on WASI Preview 1 (30 cases). The four fuzz binaries each replayed 566 fixed
inputs, for 2,264 executions. These runs cover the selected inputs without
measuring fuzz coverage. All 17 selected Criterion cases ran in test mode.
Expansion checks located the regression tests and the generated entry points
in each of the four fuzz binaries.

Scoped Clippy and private HTML and JSON Rustdoc builds passed with warnings
denied. Across the two Specctra source files, Rustdoc JSON attached docs to
all 246 declarations, the authored trait implementation member and all 11
named re-exports. The field checker covered 100 fields. The compiler also
emitted 61 derived trait members without individual docs. Workspace and
nested fuzz formatting passed, as did all 19 audit-script tests. The ledger
references 2,879 of 3,215 tracked Rust files, including partial reviews.
Repository-wide semantic review remains open.

## Spatial triangle witnesses and their consumers (2026-12-13)

On `443e5d0b7`, strict point/triangle classification refused a triangle
with winding normal `(-h, 0, 1)` when the sign of `h` needed refinement.
A second case lost a proved negative edge when another edge was undecided.
A retained strict refusal also prevented the permissive policy from using
its terminal on a genuinely unresolved degeneracy. The three kernel tests
failed on the archived revision. They cover fresh and retained normals, both
policies, vertex incidence, exterior, off-plane and qualified coplanarity.
The full sign tuple remains available with its original receipt. A coarse
location needs only the normal's zero test and the edge evidence sufficient
for that location. A negative edge does not remove a qualification inherited
from the supporting plane (P4, P6, P8, P19).

In `crates/hyperlimit/src/predicates/triangle.rs`, checked the ordered
normal construction, full sign accessor, equality witness, receipt reduction
and its use by callers with an existing orientation. Traced the strict
point-equality conjunction in `crates/hyperlimit/src/predicates/order.rs`.
Reviewed the corresponding report fields and strict decisions in
`crates/hyperphysics/src/shape.rs`. Physics publishes all three oriented
edge signs for coplanar, nondegenerate triangles. Each required sign now
carries its operand, refinement need and stopping stage on refusal. Segment
reports classify the start and end separately and use their original side
proofs to distinguish touches. Both endpoints on the plane still require
a separate nonzero-normal proof. The two domain tests in
`crates/hyperphysics/tests/parameter_domains.rs` failed on the starting
source. The translated endpoint control in
`crates/hyperphysics/tests/shape_queries.rs` passed there as well as on the
updated source. It checks the retained displacement on the sole changing
axis without assuming scalar normalization. The diagnostic change is in
`docs/MIGRATIONS.md`.

Followed both uses of the point classifier in
`crates/hypermesh/src/mesh.rs` (closed surface membership) and
`crates/hypervoxel/src/triangle_mesh.rs` (strict first-vertex preflight).
The tilted triangle failed preflight on the starting source. After the
kernel repair, its z extrema still caused a scalar-order refusal even
though its origin belonged to the closed query cell. Another test puts
the lower face of a closed box just below z=0 and the upper face at z=1/2.
Ordering the first facet can fail, but the upper face proves contact.
Reversing the facet order must preserve the classification. Direct surface
and prepared solid paths now accept a proved contained vertex after an
order refusal. Both retain the first order error when no facet proves
contact. The prepared report records earlier unresolved rows alongside the
final boundary result. A prepared solid still requires exact extrema at
construction. These are scoped predicate and consumer reviews in
`crates/hypervoxel/src/triangle_solid.rs` and
`crates/hypervoxel/tests/triangle_mesh_voxelization.rs`.

Reviewed both root fuzz binaries below, their generated entry points and
their public mesh consumers. A four-zero-byte cube input reproduced a
36-versus-8 assertion in the old GPU harness. The independent native
regression checks the outward normal and source position at every one of
the 36 corners in `tests/native_boundary_failures.rs`. A zero-height cylinder
then exposed an unexpected panic in the old polygon-soup assertion. The
native test and fuzz target now require an empty GPU export, the typed
nonempty-soup error at operand zero, and successful canonical empty union.

- `fuzz/fuzz_targets/fuzz_mesh_hypermesh_adapter.rs` admits eight primitive families, checks exact render rows in triangle-corner order and reuses the mesh as strict polygon soup when nonempty. The directed-edge oracle rejects a reversed face even when every undirected edge still occurs twice.
- `fuzz/fuzz_targets/fuzz_mesh_polyhedron_constructor.rs` uses cyclic signed words, a bounded binary64 conversion, and candidate faces with deliberately invalid indices. Successful meshes must retain every input position in order and use valid triangle indices. Source face admission permits open surfaces.
- `fuzz/fuzz_targets/support/sampled_field.rs` supplies the shared ±100 decoder and finite-coordinate checks. The polyhedron target keeps its distinct ±1000 input domain.

All-feature native checks passed for Hyperlimit (419 tests including doctests)
and Hyperphysics (136). The two affected physics suites also passed with the
default features disabled (22). The Hypermesh subdivision and symbolic-plane
suites passed all ten tests, and the separate all-feature Hypervoxel surface,
solid and Hypermesh-adapter suites passed all 21. WASI Preview 1 executed
the spatial triangle suite (31), both physics suites (22) and the three
voxel preflight and facet-order cases. The physics benchmark ran its 10,000
shape queries in test profile. No cost comparison was made.

The attributed native boundary suite passed all 11 cases. Standalone
libFuzzer binaries replayed 25 primitive inputs and 164 polyhedron inputs.
These runs include a reversed face on each admitted closed primitive,
the zero-height cylinder, a valid indexed face, and repeated and missing
indices. They measure fixed-input behavior without sanitizer instrumentation.

Scoped Clippy with warnings denied passed for both full root-workspace
crate target sets (Hyperlimit and Hyperphysics), the Hypervoxel library and
triangle voxelization suite, the native adapter regression target and both
fuzz binaries. The private HTML builds, workspace and affected standalone
formatting checks, and all 19 audit-script tests passed.

Private Rustdoc JSON contains prose for all 535 declarations in the four
changed library modules, including all 265 fields. The 144 derived trait
members carry no separate attached prose. The standalone Hypervoxel workspace
emitted its existing manifest warnings for unused workspace settings and
redundant package homepages. The final scope scan references 2,883 of 3,215
tracked Rust files. This includes partial reviews and open work references.

## Planar triangles, tetrahedra and curve fuzz targets (2026-12-14)

At `0107bccb0` four new tests failed. A planar point with x = 2 and an
unresolved representation of y = 0 lies beyond the unit triangle's
x + y = 1 edge. The strict classifier declined to decide. The analogous
unit tetrahedron query failed, as did Hypertri's planar classification.
Separately, reusing a strict refusal for a zero planar turn prevented
the approximate policy from reaching the qualified degenerate result
available on a fresh call.

In `crates/hyperlimit/src/predicates/triangle.rs`, the oriented base and
one opposite side now suffice to exclude the query (P4, P8, P9, P11).
Signs are evaluated in edge or vertex-replacement order. The strongest
opposing witness wins, with the first retained on ties. Spatial triangle
classification uses the same selection after the existing plane checks.
With no opposing side, an unresolved sign still blocks a boundary or
interior decision. Tests exercise both windings, unresolved signs on
either side of the witness, retained and fact-assisted calls, and an
approximate base that must qualify the exclusion. A strict caller still
receives a supplied refusal. A policy permitting the terminal retries
the turn. The retained sign API still trusts its source association.

Reviewed the corresponding evaluator and containment wrapper in
`crates/hypertri/src/predicate_evaluator.rs` and
`crates/hypertri/src/predicates.rs`. A collinearity lookup alone leaves
the receipt unchanged. A point beyond B on line AB can be excluded by
BC, while a point between A and B consumes the zero on AB. Tests check
both policies, an already qualified evaluator and caller-supplied CDT
facts. Dispatch tracing counts four orientations for a fresh query and
three for a retained turn on both interior and exterior integer cases.

Reviewed all five root curve fuzz binaries and the two shared helpers.

- `fuzz/fuzz_targets/fuzz_curve_polygon_triangulate.rs` checks certified strict output, valid unique nondegenerate triangles and exact zero Z on successful polygon triangulation.
- `fuzz/fuzz_targets/fuzz_curve_boolean_pair.rs` combines a rectangle with a translated sampled polygon under each regularized Boolean. The X translation shares a byte with the segment count.
- `fuzz/fuzz_targets/fuzz_curve_shape_catalog.rs` reaches 31 constructor cases. The B-spline path stops after finite projection. Region consumers can succeed or decline independently.
- `fuzz/fuzz_targets/support/curve_input.rs` preserves the cyclic signed words, binary64 scaling and distinct ±100 and ±1,000 bounds. `fuzz/fuzz_targets/support/curve_profiles.rs` checks material and hole coordinates on finite export.
- `fuzz/fuzz_targets/fuzz_curve_extrude_revolve_sweep.rs` previously passed a substitute empty mesh to validation on errors. It now requires the typed zero-Z error, checks all eight translated prism corners and local certainty for nonzero extrusion, and requires nonempty rectangular lofts. Rejected sweeps, revolutions and twisted extrusions end the case (P6).
- `fuzz/fuzz_targets/fuzz_curve_revolve_solid.rs` requires certified regularized output with balanced edge multiplicities. The cap ray now requires a decided height comparison. Projected edge hits still skip the winding assertion. One ray cannot establish global winding.

The sweep replay found a debug panic in `src/curve/native.rs`. The 2 × 1
rectangle swept along (0,0,0), (0,0,2), (1,0,2) places three distinct
corners of a first-band triangle at y = 1 on x + z = 2. The strict
nondegeneracy assertion ran before validation. In release builds the
same emitter silently skipped faces with repeated indices. The index
builder now retains every requested face. Surface, closed-mesh and
regularized revolution consumers validate under their own policies.
The explicit apex and revolution-axis construction rules still omit
their intended collapses. The redundant strict Boolean probe in
`src/hyper_math.rs` had no other caller.

`tests/sweep_frames.rs` retains the right-angle failure under both policies.
The native validator test checks that a repeated corner cannot become
an allowed empty triangle list. `tests/adversarial_extrusions.rs` checks
zero displacement in Z, valid extrusion of an empty region and the eight
exact corners of a downward oblique prism.

The root library suite also reproduced an existing category mismatch.
The sweep helper returned `InvalidInput` for a scalar zero divisor after
direction admission. In `src/errors.rs`, `ScalarInvariant` carries the
construction step, policy and scalar source as a geometry failure (P6,
P30). The regression checks the retained source as well as the category.
This is a direct diagnostic test. It does not establish a path that can
trigger the contradiction. Ordinary scalar division by zero still maps
to invalid input in `tests/scalar_certificate_failures.rs`.

Separate all-feature native suites passed for Hyperlimit (423) and Hypertri
(257), including doctests. The joint invocation warned about colliding
`write_benchmarks_md` example names. Separate invocations passed without
that warning. Earcut alone and CDT alone passed six evaluator cases each.
WASI Preview 1 passed 35 triangle-module and ten evaluator tests. Criterion
test mode exercised retained line and planar and spatial triangle queries
without measuring performance.

Private Rustdoc JSON for the three predicate and evaluator files shows
131 documented declarations, including 23 fields, and one documented
re-export. The 21 derived trait members have no separate prose. The five
fuzz inventories have prose on all 43 emitted declarations counted per
binary, including repeated shared helpers. Reviewed the macro expansions
separately. The generated input entry can write the bytes to a configured
debug file and return before the target executes. Otherwise it invokes
the target and translates its corpus result.

The root package with the curve feature passed 83 library tests and
32 integration tests across the scalar certificate, curve adapter,
constructor, adversarial extrusion and sweep frame suites. Four focused
root regressions also passed with package debug assertions disabled.
After stopping the pre-fix profile suite, the post-fix run passed 29
`tests/exact_profile_sweeps.rs` tests with `CSGRS_R20_CASE=104`.
The other 575 matrix rows and
`full_revolution_regularizes_signed_material_without_phase_loss` were
outside this focused rerun.

Standalone libFuzzer binaries replayed 13 polygon, 68 catalog, 18 Boolean,
37 solid construction and 144 regularized revolution inputs. Four signed
359-degree cases exceeded the initial 50-second per-input timeout and
completed in the rerun with a 300-second limit. These runs checked fixed
inputs without sanitizer instrumentation. A successful replay can include
an expected rejection or a skipped optional check.

The root private inventory contains prose for all 262 declarations and 15
trait implementation members in the three changed library files, including
48 fields. The 29 derived members have no separate prose. Private HTML
builds passed for the affected libraries and five standalone fuzz targets.
Clippy with warnings denied passed for all targets in the two predicate
and triangulation packages, the root library and affected sweep, extrusion
and scalar certificate tests, and the five fuzz binaries. Workspace and
standalone formatting, diff checks and all 19 audit-script tests passed.
The scope scan references 2,890 of 3,217 Rust files. That count includes
partial reviews and open items. It cannot establish repository-wide coverage.

## Spatial triangle comparisons and native adapter boundaries (2026-12-14)

Reviewed the standalone comparison harness at `21e002fc8` for P6, P8, P9
and P35–P37. The owning layer is benchmark registration, input validation and
reporting. No geometry kernel or external oracle code changed. Read the
following Rust sources through their fixture construction, dispatch and
result handling.

- `crates/comparisons/build.rs` and `crates/comparisons/src/lib.rs`
- `crates/comparisons/src/operation_catalog.rs` and
  `crates/comparisons/src/triangle_benchmark.rs`
- `crates/comparisons/benches/comparable.rs` and
  `crates/comparisons/src/memory_operations.rs`

Partial follow-through covered the quick catalog and worker calls in
`crates/comparisons/src/bin/memory_sweep.rs`, the changed cases in
`crates/comparisons/tests/geometry_3d.rs` and
`crates/comparisons/tests/coverage_manifest.rs`, the existing active witness
in `crates/comparisons/tests/paths.rs`, the C++ bridge and the two report
generators. Private Rustdoc now explains the native selectors, text buffers,
status conventions, conversions and retained object lifetime. The native
build previously watched the source files and only one local header.
Its emitted rebuild directives now include the entire local C++ directory.

### Reproduced comparisons

The archived point D = (3,4,−2) is outside the plane z = 0. A direct replay
of operations 0 through 6 returned 0, 1, 0, 1, 1, 1, 1. The pinned oracle
accepted the off-plane containment and interior queries. For operation 5
the old Rust runner tested a segment in both measurement paths. Moving D
to (3,4,2) left both endpoints above the plane. The native segment missed
and the line hit, while the new retained ID initially failed construction.
The shared fixtures and their exact expectations are listed in the
[comparison guide](../../crates/comparisons/INTEGRATION.md#spatial-triangle-workloads).

Kept seven named workloads with checked results for both native paths and
certified Rust predicates. Tests pin the coordinates, operation codes and
answers under both policies. They cover reversal, a disjoint line, a wrong
native expectation, approximate and unresolved predicates, and rejection
of retired IDs. Report tests caught the initial matched label on the new
IDs. Both analyzers flag historical rows 1, 3 and 5 separately. The
published numbers remain unchanged and do not measure the new workloads.

The memory fixture constructor accepted `vector2.cross` before failing in
dispatch. It now rejects noncatalog names before constructing inputs.
The path manifest still required an ignored test after the contained
segment became a passing three-case regression. It now requires the named
active test and preserves the divergent status and other ignored witnesses.

The C++ vector and matrix constructors take a first-element address and use
signed dimensions. Missing boundary cases now exercise empty sums, products
and shapes in Rust, signed dimension limits and invalid grids. Square sizes
use integer square root. Bivariate arrays require positive axes and checked
products before native access. These test adapters retain their assertion
contract for malformed shapes. A binary64 sign observation can lose a small
nonzero value and the legacy betweenness wrapper maps a caught exception to
false. Neither is sufficient evidence for a certified decision.

### Checks and limits

Used Rust 1.100.0, g++ 14.2.0 and exactCorelib
`e9b4e4af404e657d74741d0e1e6fb18ab19e0838` with all 85 input hashes
verified. Serialized all-feature tests passed 90 cases with 18 existing
ignored. Without memory instrumentation the mesh-feature library, manifest
and spatial suites passed 23 with four ignored. Both Node report tests
passed. The isolated sweep ran 14 workers across seven pairs with two
iterations each. The comparable and mesh targets passed 432 Criterion
test-mode executions in the dev profile, including 21 spatial triangle
executions. No latency, allocation improvement or general equivalence is
claimed.

The original Criterion expansion left two of 20 declarations undocumented.
The explicit entry points preserve the expanded call sequence and the 432
execution records matched before and after that edit. Cargo's benchmark
Rustdoc invocation omitted Criterion and the harness library. Direct
Rustdoc with Cargo's compiled dependencies produced private HTML and JSON.
The build script and benchmark now have prose on all four and 20 emitted
declarations respectively. The all-feature library inventory found prose on
232 declarations, three named re-exports and two handwritten trait members.
Eighteen derived members lack individual prose. These counts exclude test
configurations. Inspected rendered entries for the build, benchmark, triangle
fixtures, sign observation and retained operation.

Private library and worker HTML, all-target all-feature Clippy with warnings
denied, both formatting checks, diff checks and 19 audit-script tests passed.
The scope scan references 2,895 of 3,218 Rust files including partial reviews.
The repository-wide audit remains open.

## Checked line, segment and plane comparisons (2026-12-14)

### Review scope

Reviewed the standalone comparison harness under P6, P8, P9 and P35–P37.
The inputs here are fixed integer XY and XYZ points, nonzero directions and
proper planes. Read the following files through their setup, predicate calls,
result checks and generated entry points where applicable.

- `crates/comparisons/src/relation_benchmark.rs`
- `crates/comparisons/benches/support/mod.rs`
- `crates/comparisons/benches/curves.rs`
- `crates/comparisons/benches/meshes.rs`
- `crates/comparisons/benches/paths.rs`
- `crates/comparisons/tests/geometry_2d.rs`
- `crates/comparisons/tests/curves.rs`

Revisited the affected sections of `crates/comparisons/benches/comparable.rs`,
`crates/comparisons/src/lib.rs`, `crates/comparisons/src/triangle_benchmark.rs`,
`crates/comparisons/src/memory_operations.rs`,
`crates/comparisons/src/operation_catalog.rs`,
`crates/comparisons/tests/coverage_manifest.rs`,
`crates/comparisons/tests/geometry_3d.rs`,
`crates/comparisons/tests/meshes.rs` and `crates/comparisons/tests/paths.rs`.
Traced the C++ constructors, native statuses, manifest and archival report
labels through both analyzers. No shipped kernel or external source changed.

### Reproductions and regression witnesses

CORE tests the middle point for strict betweenness. The old Rust benchmark
tested the last one. Both returned false on the noncollinear archived
triple. The native probe returned false, true and false on the archive,
the new collinear triple and its reordered control. The named fixture
initially failed construction. All 29 named cases now share coordinates
and an authored answer across both measurement paths. The Rust checks
require certified decisions under either policy. Cases separate an
extension from a closed segment, partial overlap from equality, and
coplanarity from a common point. The retained bridge checks lengths and
results, including −1 for a disjoint pair. Tests reject a short input,
a wrong expected dimension and retired names.

The old plane workloads used different coordinates across adapters. The
pinned native implementation also returned dimension 2 for two planes
intersecting in a line through the origin. Preserved the original and
reduced witnesses in the known-divergence test and checked the original
answer on the Rust side. The new x = 4 and z = 0 planes share a line.
The line DE meets z = 0 outside the segment DE. See the
[fixture guide](../../crates/comparisons/INTEGRATION.md#line-segment-and-plane-workloads).
Report tests reproduced unqualified historical rows. Both analyzers now
identify mismatches and intermediate computations separately and retain
the family warnings on current planar lines and spatial planes. Archived
measurements are unchanged.

The Boolean betweenness adapter now fails explicitly on an exception or
unknown code. Tests exercise the decoder and compare raw native results
against the allowed answers. An endpoint regression initially reported
equality after conversion through binary64 changed 2^53 + 1 to 2^53.
The path and curve comparisons now pass the authored integers directly
and check exact coordinates. Curve tests reconstruct intersections from
both parameterizations, including overlap endpoints, and check tangent
and secant points and their order.

### Checks and limits

Used Rust 1.100.0, g++ 14.2.0, Node 24.21.0 and exactCorelib
`e9b4e4af404e657d74741d0e1e6fb18ab19e0838` with 85 input hashes verified.
Serialized all-feature comparison tests passed 97 with 18 ignored. The
library, manifest and two geometry suites without memory instrumentation
passed 39 with seven ignored. Both Node tests and 19 audit-script tests
passed. Ran all four Criterion targets in dev test mode with curve, mesh
and path enabled. The 480 passing registrations matched in order across
the timing helper extraction. The expanded registration and summary calls
matched after normalizing whitespace and Criterion paths. The memory
sweep ran 320 isolated workers for 160 pairs at two repetitions and the
analyzer read the output. These runs establish execution only. No timing,
allocation or dispatch equivalence is claimed.

Private Cargo HTML, all-feature all-target comparison Clippy with warnings
denied, workspace and comparison formatting and diff checks passed. Private
library JSON exposed seven missing tuple-field comments. After correction
it found prose on 279 declarations, five named re-exports and two handwritten
trait members. The 22 derived members lack individual prose. Direct private
Rustdoc with Cargo's compiled dependencies produced HTML and JSON for all
four benchmarks and six integration targets. The comparable, curve, mesh
and path benchmarks have 23, 10, 12 and 12 documented declarations, including
shared support in each build. The six test targets have prose on 54 emitted
declarations. Rustdoc omits test functions. Inspected expanded property-test
documentation and rendered pages for the inputs, relation, shared timing
helper and semicircle fixture. The scope scan references 2,902 of 3,220
Rust files including partial reviews. The repository-wide audit remains open.

## Unary signs, cubic comparisons and remaining comparison tests (2026-12-14)

### Scope and witnesses

Applied P6, P8, P9 and P35–P37 to the standalone comparison harness.
Read `crates/comparisons/tests/scalars.rs`,
`crates/comparisons/tests/linear_algebra.rs`,
`crates/comparisons/tests/triangulation.rs` and the new
`crates/comparisons/src/cubic_benchmark.rs` throughout. Revisited the
affected cases in `crates/comparisons/tests/polynomial.rs` and
`crates/comparisons/tests/coverage_manifest.rs`, their adapters in
`crates/comparisons/src/lib.rs`, `crates/comparisons/benches/comparable.rs`,
`crates/comparisons/src/memory_operations.rs` and
`crates/comparisons/src/operation_catalog.rs`, the native bridge and the
two analyzers. Traced the rational division and normalization paths, Sturm
ownership, matrix inversion, triangulation construction and validation
receipts. The changes are confined to comparison and audit material.

The one-shot sign test initially returned 0 for the negation of 10⁻⁴⁰⁰.
Testing the CORE expression directly recovered −1 but exposed a second
issue. The native library logged a conditional zero for sin(0) and for
ln(1 + 10⁻⁴⁰⁰⁰). The latter is positive. A standalone probe returned 1
for the smaller exponent 400 and 0 for 4000. With explicit zero witnesses
it returns 1 and −3 respectively. The second status is a refusal. The
regression isolates the diagnostic file in a temporary child directory.
The exact zero controls also stalled at acos(5/5). After stopping the
running test, a separate process for each operation reproduced the stall
on selector 13. Both value and sign paths recognize exact rational zeros
before expression construction and check root degree first. This does
not establish general termination or transcendental sign certification.

The scalar suite now checks signed reduced parts and zero-divisor errors
including 0/0. It distinguishes exact text from numerical projections and
names the invalid domains exercised only on Hyperreal. The matrix cases
now check both inverse products exactly and require the zero-divisor error
on singular integer fixtures. The planar complex and triangulation checks
require separate certified construction and validation receipts. Repeated
faces can no longer disappear during canonical set insertion. Controls
exercise reversed duplicate faces and invalid duplicate sites.

### Cubic workloads and archival labels

On (x−1)(x−2)(x−3) the legacy native disc proxy returned 4 while the
Rust derivative resultant was −4. Scaling the input by two gave native
128 and standard discriminant 64. The retained x³−2 case gave native −18
and standard −108. The new Rust runner differentiates, applies the cubic
sign and divides by the leading coefficient. The pinned native discrepancy
remains explicit. The timed case checks 4 in both adapters and Rust.

Both archived Rust counts returned an isolation report. The current
Sturm queries count three real roots using the known Cauchy bound and
two on [1,2] with both endpoints included. Tests cover singletons and
the old [0,4] bounds. Isolation separately checks the expected root of
each interval. Both policies passed. The one-shot bridge still projects
bounds to binary64. Report tests initially failed on the archived labels.
The [comparison guide](../../crates/comparisons/INTEGRATION.md#unary-sign-and-cubic-workloads)
records the five replacements and distinguishes the one-shot sign probe
from the retained implementation. The original measurements remain intact.

### Checks and limits

Used Rust 1.100.0, g++ 14.2.0, Node 24.21.0 and exactCorelib
`e9b4e4af404e657d74741d0e1e6fb18ab19e0838`. Verified all 85 recorded
native inputs. Serialized all-feature comparison tests passed 107 with
18 ignored. Without memory instrumentation the library and five affected
integration suites passed 60 with six ignored. Both Node report tests and
19 audit-script tests passed. The four dev-profile Criterion targets
completed 480 smoke executions. The memory sweep completed 320 isolated
workers for 160 pairs at two repetitions and the analyzer read the result.
No comparative performance, allocation or dispatch claim follows.

Private Rustdoc first interpreted two interval labels as unresolved links.
After marking the intervals as code, private HTML for the library and
worker and private JSON for the library built with warnings denied.
The library inventory found prose on all 287 declarations, five named
re-exports and two handwritten trait members. The 22 derived members
lack individual prose. Direct private Rustdoc using Cargo's compiled
dependencies found all 22 declarations documented in the comparable
benchmark and 50 in the five integration targets. Separately checked the
expanded bodies of 50 tests for attached prose, including the generated
property cases. Reviewed rendered entries for the closed count, expression
sign, fraction parser, matrix check, cell collection and polynomial runner.
Comparison Clippy for all targets and features with warnings denied, both
formatting checks and diff checks passed. Full CI was waived for this
session.

The scope scan references 2,906 of 3,221 Rust files. All comparison Rust
sources now have ledger entries, including partial reviews. These counts
leave the repository-wide review and configuration audit open.

## Checked geometry comparisons (2026-12-14)

### Scope and witnesses

At `541b7c9d9`, the comparison adapters, retained runners and report
generators owned the P6, P8, P9 and P35–P37 checks for fixed integer
geometry. Reviewed the four new modules in full.

- `crates/comparisons/src/planar_benchmark.rs`
- `crates/comparisons/src/curve_benchmark.rs`
- `crates/comparisons/src/mesh_benchmark.rs`
- `crates/comparisons/src/path_benchmark.rs`

Followed the registrations through all four Criterion targets, shared
support, operation catalog, Rust memory dispatch and both native adapters.
Rechecked the affected geometry and coverage tests, the quick operation
list and both analyzers. The worker review remains partial. No geometry
kernel or upstream source changed.

With radius 2⁵³ + 1 the one-shot adapter returned [0, 1, 2, 2, 2] for two
point distances and three disk gaps that must be [−1, 0, 1, 1, 0]. Both
radii now enter CORE as exact integer expressions. Only the final distance
is projected. Native line intersections now release their owned result
even when coordinate conversion throws. The retained check reads the point
while it is live.

The catalog regression found zero of the required 27 replacements before
the changes. The new `.checked` fixtures retain Rust inputs consistently
and test each result. The old disk clamp silently selected zero on an
unresolved comparison. Tests cover all signs, refusal, terminal zero,
a negative root and NaN projection. Structural equality alone rejected
the unreduced square of √305. The test now proves the positive branch
and a zero square residual by radical reduction. Both dimensions of
segment distance require decided projection comparisons in the timing
and allocation loops.

The directed segment contact at (13,2) requires parameters 1 and 5/8
through direct and generic dispatch. The mesh witness checks both ends
of the transverse segment, the other polygon index and certified receipts.
The full-circle path requires both diameter hits. The retained native
segment metric reports penetration alone. Both report tests failed before
the shared qualifications were applied to archived and current IDs.
See the [fixture guide](../../crates/comparisons/INTEGRATION.md#checked-geometry-workloads)
for the setup and evidence differences.

### Checks and limits

Used the preceding toolchain and verified all 85 recorded native inputs.
Serialized comparison tests passed 118 with 18 ignored across all features
and 64 with eight ignored for the library and five integration targets
without memory instrumentation. The four Criterion targets passed 480
dev-profile smoke calls. The analyzer read all 160 pairs from 320 isolated
workers at two repetitions. It flagged ten adapted and eight divergent
families among the replacements. Both Node tests and 19 audit-script tests
passed. Comparison Clippy across all features and targets with warnings
denied, both formatting checks and diff checks passed. Full CI was waived.
These runs establish no comparative timing or memory claim.

Private HTML built with warnings denied under default and all features.
Private all-feature library JSON showed prose on 324 of 324 declarations,
five named re-exports and two handwritten trait members. The 22 derived
members have no individual prose. Direct private HTML and JSON covered
49 declarations across the four benchmark builds including repeated
support and 42 across the five integration targets. Checked expanded
test bodies separately. The worker still has 144 declarations and four
handwritten trait members without prose, plus 19 derived members.

The scope scan references 2,910 of 3,225 Rust files including partial
reviews. Repository-wide and configuration coverage remain open.

## Memory sweep worker and scaling reports (2026-12-14)

### Source review and regressions

Completed the line-by-line review of
`crates/comparisons/src/bin/memory_sweep.rs` at `c6ccd8399` and after
the changes. Followed the native hooks, packed records and ownership in
`crates/comparisons/cpp/exactcore_memory.cpp` and its header through the
worker and `crates/comparisons/scripts/analyze-memory.mjs`. The owning
comparison layer applies P6, P8, P9 and P35–P37 to the three translated
integer case families, their repetitions and the Linux measurements.

Three new tests failed before correction. A left turn in the first
on-line slot passed as a decision. Duplicate sizes 4 and 04 produced
the same measurement key. A field marked bytes was multiplied by 1024.
The report regression also reproduced a crash on a valid materialized-only
selection. A six-case replay showed that the old Rust checksum was twelve
for every family at two repetitions, irrespective of the geometry.

Each case now checks its class and Rust receipt before contributing to the
result. The streaming and retained-output loops use the same Rust checks.
The native side tests its own orientation convention, closed containment
and intersection dimension. Scaling TSV labels add `.checked` while
the command selectors stay unchanged. The analyzer separates historical
and current rows, checks work counts and duplicate keys, and skips output
differences across unequal configurations. Checksums remain local
observations. See the [measurement definitions](../../crates/comparisons/INTEGRATION.md#memory-scaling-checks).

Packed extents and batch capacities are checked before use. The C++ run
boundary catches allocation and execution exceptions and publishes the
checksum only on success. A Rust owner releases the native handle on
sampling and execution errors as well as normal teardown. Regressions
exercise both modes, missing and overflowing process readings, malformed
records, terminal and unknown receipts, a wrong native result and an
overflowing reservation followed by successful reuse. A separate failed
worker with two cases and u64::MAX repetitions left no report.

### Checks and limits

Serialized comparison tests passed 125 with 18 ignored across all features.
All 11 worker tests also passed with the default test scheduler. The
dev-profile grid completed 392 isolated workers for 196 pairs, including
all 160 fixed operations, at two repetitions. The analyzer read the grid
in summary, Markdown and JSON formats and reported all three families
on a separate materialized-only quick grid. All three Node tests and
19 audit-script tests passed. Comparison Clippy across all targets and
features with warnings denied, both formatting checks and diff checks
passed. Full CI was waived.

Private Rustdoc with warnings denied and a separate JSON inventory first
exposed three undocumented tuple fields, then confirmed prose on all
154 emitted worker declarations and five handwritten trait members.
Inspected the expanded 11 worker tests and rendered fixture fields,
native ownership, allocator, snapshot and case validation entries.
The 19 derived trait members have no individual prose. This finishes the
worker source review only. The earlier repository scope totals remain
unchanged. The phase counters assume traffic fits u64, and process samples
are successive Linux readings. Batch reservation checks supply no global
resource bound. No allocation, latency or geometric closure claim follows.

## Polynomial comparison projections and replay (2026-12-14)

Reviewed all of `crates/comparisons/src/polynomial_benchmark.rs` and the
affected catalog, Criterion, memory, bridge, native and reporting paths.
Under P1, P6 and P35–P37 the two sides must perform the advertised work
and check the observed result on every repetition. See the
[fixture equations and ID migration](../../crates/comparisons/INTEGRATION.md#polynomial-arithmetic-and-elimination)
for all twelve replacements. The original Rust loops combined point values,
evaluated a written-out derivative or accepted unchecked intermediate
structures. The new closures form coefficients and differentiate the source,
require completed elimination and check the scalar or degree. The divisible
remainder case survives in tests. A nonzero monic example exposes the
signed chain's opposite sign, and a nonmonic example separates its scale
from CORE's. The GCD and remainder probes still compute full chains.

The original polynomial and manifest targets passed 20 with four ignored.
The new zero-divisor test terminated the original native adapter with
SIGSEGV. It now checks refusal, padded inputs and subsequent reuse.
A one-iteration smoke run missed a second failure exposed by the two-pass
manifest. A direct retained CORE probe returned 13, 0, 0, 0 as elimination
mutated its arguments. Each iteration now copies the two source polynomials.
Tests exercise both repeated iterations and successive batches, including
preservation of the selected parameter. Report tests distinguish the
historical one-shot proxy from the mutated retained case.

### Checks and limits

Verified the 85 pinned exactCorelib inputs at
`e9b4e4af404e657d74741d0e1e6fb18ab19e0838`. Serialized locked comparison
tests passed 134 with 18 existing ignores across all features and 54 with
four ignores for the library, polynomial and manifest targets under
`curve,mesh,path`. All 480 dev-profile Criterion smoke cases and 320
isolated allocation workers (160 operation pairs, three repetitions)
completed. All three Node report tests and 19 audit-script tests passed,
as did all-feature all-target Clippy with warnings denied, comparison and
workspace formatting and diff checks. Full CI was waived. These checks
establish neither performance nor equality of unobserved coefficients.

Private HTML and JSON builds with warnings denied covered 344 library
declarations, five named re-exports, two handwritten implementation members,
23 comparable declarations and 11 declarations each in the polynomial
and manifest targets. The 22 generated library trait members still lack
individual prose. Checked the rendered polynomial functions and expanded
test bodies (30 library, 23 polynomial, seven manifest), including the
ignored discrepancy cases. The staged inventory references 2,911 of 3,226
Rust files including partial reviews. References alone do not establish
coverage.

## Root fuzz inputs, failures and receipts (2026-12-14)

Reviewed the nine remaining root targets below and the shared code in
`fuzz/src/lib.rs`, `fuzz/src/input.rs`, `fuzz/src/program.rs` and
`fuzz/src/export.rs`. The unpublished library replaces the previous
support modules for cyclic curve input, sampled fields and strict mesh
validation. It also makes the harness regressions runnable with
`cargo test --locked --manifest-path fuzz/Cargo.toml --lib`.
The affected contracts are exact fixture ingress after explicit decoding,
typed refusal, predicate certainty and failure promotion (P1, P6, P8–P9,
P35–P37). No shipped geometry API changes here.

- `fuzz/fuzz_targets/fuzz_mesh_bytecode.rs` checks published positions and indices before later operations can consume them. On the original stack logic a malformed right operand made opcode 8 publish the left mesh. The test covers all four operations with both empty and nonempty left operands. A refusal consumes the operands and produces nothing. A successful cube difference leaves a canonical empty operand for another union. The twelve-entry limit does not bound geometric work.
- `fuzz/fuzz_targets/fuzz_mesh_boolean_pair.rs` preserves the separate small-ratio grammar and rational floor. A positive rectangular extrusion must succeed with certified predicates. Substituting empty geometry would change the requested Boolean. A regression checks all eight corners at the smallest width and height.
- `fuzz/fuzz_targets/fuzz_mesh_primitive_catalog.rs` checks the four context-aware constructors' local receipts and requires any consumed terminal to remain in the mesh history. A strict validation receipt cannot recover lost source fidelity.
- `fuzz/fuzz_targets/fuzz_transform_matrix.rs` constructs the matrix directly from a sixteen-element row-major array. A projective transform can decline. Check the face count, indices and finite coordinates of successes.
- `fuzz/fuzz_targets/fuzz_dxf_import.rs` and `fuzz/fuzz_targets/fuzz_obj_import.rs` check index bounds and structural finiteness after raw DXF or lossy UTF-8 OBJ admission.
- `fuzz/fuzz_targets/fuzz_gerber_import.rs` and `fuzz/fuzz_targets/fuzz_svg_import.rs` check certified strict triangulation, unique nondegenerate geometry and zero Z when both import and triangulation succeed. These checks leave metadata and source fidelity open.
- `fuzz/fuzz_targets/fuzz_export_names.rs` failed on empty input because its OBJ generator comment disagreed with both the writer and the serialization tests. Check the complete header and name, accepted streams, typed metadata refusals and STL record counts. AMF now exercises names with a known unit as well as the same bytes in both fields.

Revisited the earlier `fuzz/fuzz_targets/fuzz_part_blueprint.rs` record.
The seven bytes `1234567` reproduced the bounds panic in the second part.
Only complete six-byte records now reach the constructor. The regression
checks every length from zero through 84 and the twelve-part cap. Another
test checks cursor advancement, scaling and all four cyclic decoder bounds.
The separate polygon decoder still uses billionths.

### Checks and limits

All six library regressions and 20 root tests in `mesh_boolean_context`,
`obj_export_failures` and `export_projection_contracts` passed. All 19
locked binaries built and checked. The package passed formatting and
all-target Clippy with warnings denied. Direct dev-profile replay passed
151 fixed inputs, including blueprint lengths zero through 78. A clean
return can include a rejected input. This was neither a sanitizer campaign
nor proof that all constructors complete. Full CI was waived.

Private HTML and JSON builds with warnings denied covered 20 library
declarations and 41 declarations across the 19 binaries, counting shared
modules per build. The binaries disable Cargo docs, so their checks used
Cargo's compiler arguments directly. Reviewed the expanded tests and
libfuzzer-sys 0.4.12 entry points. In each anonymous constant the documented
initializer invokes the runtime. The input function either writes a
requested debug representation and returns or maps the non-inlined target
body's corpus result to the driver code. These last two dependency-generated
functions lack individual Rustdoc and are absent from the JSON totals.

The staged scope inventory references 2,921 of 3,227 Rust files including
partial records. The 306 without references span Hyperpath (18), Hyperdrc
(131), Hyperbrep (63), Hypercircuit (49) and Hypercurve (45). This inventory
does not establish complete review of any crate.

## Hyperpath detour contact and length replay (2026-12-14)

P6, P8, P9, P19, P30 and P35 apply to the routing and PCB checks below.
On `24f34a976` the existing meander cases passed, yet zero extension
returned a route through a closed obstacle. A reversed rectangle and
an unresolved order also shared the invalid-bounds error. In
`crates/hyperpath/src/routing.rs` reviewed obstacle validation, side
selection, subdivision, zero and positive construction and length replay.
Both zero branches now check the original segment once. A clear diagonal
survives unchanged. A diagonal through a corner blocks, while overlapping
bounding boxes alone cannot prove contact. The rectangle test reuses the
segment distance in `crates/hyperpath/src/pcb.rs`. A proved reversal of
either axis still invalidates the rectangle.

Read `crates/hyperpath/src/routing/orthogonal_keepout.rs` in full. Traced
area, edge admission, simplicity, half-open ray crossings and closed
boundary intersection through the shared PCB predicates. The rectangle
with x ranging from e to π and y from 1 to 2 previously failed edge
validation in both the router and the pad constructor. In
`crates/hyperpath/src/pcb_orthogonal_pad.rs`, a missing structural
degeneracy fact now triggers a certified endpoint comparison. Both
windings block the preferred run and preserve the six-unit alternative.
The pad contact is a short. See `crates/hyperpath/tests/pcb_clearance_certainty.rs`
for both policies, retained point and diagonal cases, invalid input,
unresolved decisions and boundary contact. Validation still compares
quadratically many edge pairs and uses linear edge storage.

Two failures in `crates/hyperpath/tests/offset_domain.rs` reproduced a
negative extension certifying 4 to 3 and a four-unit replacement walk
certifying a target of 6. Replay now checks the extension sign and
remeasures the retained axial segments in all three carriers. These
rows certify length alone. See the [migration guide](../MIGRATIONS.md)
for the report changes. The warm integer rectangle fixture in
`crates/hyperpath/tests/dispatch_trace.rs` retained 2,562 dispatch events,
715 predicate events, 674 sign or zero queries and zero approximations or
unknown facts under both policies before and after the shared edge checks.

Read the following targets, their shared checkers and
`crates/hyperpath/tests/support/routing_inputs.rs` and
`crates/hyperpath/tests/routing_replay.rs` in full. The integration tests
invoke the fuzz checks directly.

| Fuzz entry and shared code | Regression and independent expectation |
| --- | --- |
| `crates/hyperpath/fuzz/fuzz_targets/routing_feed.rs` and `crates/hyperpath/tests/support/routing_feed.rs` | Eight zero bytes previously demanded a violation at equality. Unit jerk and quarter time reach both unit caps. Raising either violates both. |
| `crates/hyperpath/fuzz/fuzz_targets/routing_keepout.rs` and `crates/hyperpath/tests/support/routing_keepout.rs` | Compare every preferred window with the closed diameter at x = 5 by clearing denominators. Check the selected side, zero-extension tangency, emitted length and certification. |
| `crates/hyperpath/fuzz/fuzz_targets/pcb_orthogonal_pad.rs` and `crates/hyperpath/tests/support/pcb_orthogonal_pad.rs` | Sixteen zero bytes with offsets 4 and 10 set to 1 and 6 exposed a half-unit shift. Both pad representations now use the same bounds and must match the integer gap to the swept trace. |

Reproduced the stale diagonal rule expectation in an isolated baseline
build of `crates/hyperpath/examples/perf_atlas.rs`. Squared separation 2
exceeds (4/5 + 3/5)². The regression checks certified clearance, a violation
at 7/10, layer exclusion and unresolved spacing just above √2 − 4/5.
Partial review of `crates/hyperpath/fuzz/fuzz_targets/bezier_arrangement.rs`
covered the helpers, entry and six singleton slice calls flagged by Clippy.
The retained collapsed-line and conic seed passed before and after.

Native Hyperpath passed 566 default and 570 all-feature tests. Hypercircuit
with layout passed 19 layout tests and the routing corpus. The dev-profile
`path_predicates` benchmark completed 194 smoke cases. Workspace and detached
formatting, Hyperpath all-target all-feature Clippy and detached all-bin check
and Clippy passed with Clippy warnings denied. Direct debug replay passed
202 feed, 151 keepout and 211 pad inputs. These runs establish neither
sustained sanitizer coverage nor a performance comparison.

Private Rustdoc with warnings denied covered 470 of 470 declarations in
the four library files above in default and all-feature JSON. All 46
named routing and PCB re-exports resolve to documented targets. The
161 derived members lack separate prose. Inspected rendered all-feature
docs for both edge validators, retained contact, errors and length replay.
Direct private builds for the four test targets and atlas covered 105
declarations and four handwritten trait members. One derived member lacks
prose. Reviewed 50 expanded test entries. The four fuzz builds covered
33 declarations counting shared modules per build. Their dependency's
anonymous-constant wrappers have the same two missing comments as the
root fuzz targets above.

The staged inventory references 2,931 of 3,232 Rust files including partial
reviews. The remaining 301 unreferenced paths span Hyperpath (13), Hyperdrc
(131), Hyperbrep (63), Hypercircuit (49) and Hypercurve (45).

## Audit volumes and inventory stability (2026-12-14)

At `226f7ae13` the ledger had 51 bytes left under the individual file
budget. The [first volume](rustdoc-audit.part-1.md) preserves the November
records from the Hyperlattice projective carriers through the entry before
the base-ten logarithm repair. Compared that block byte for byte. Verified
that the split retained all 4,624 path and reference-kind pairs counting
repetitions. Existing inbound heading links still target the main file.

The previous inventory missed indexed volumes. The new tests in
`scripts/test-rustdoc-scope.py` failed on omitted references and on an
indexed volume replaced by a symlink. Reviewed sibling selection, reference
locations, hashes and changed-source refusal in `scripts/rustdoc_scope.py`.
All 14 scope checks passed, including a mid-scan replacement. The repository
budget script passed on the staged split. Moving a record grants no new
semantic review credit.

## Hyperpath Bézier contacts, cell walks and ray parity (2026-12-14)

P6, P8, P9, P16–P19 and P35 apply to finite line contacts and the
fragment graph. The 124 existing Bézier cases selected in
`path_primitives` passed on `226f7ae13`. All ten new initial cases in
`crates/hyperpath/tests/bezier_cells.rs` failed on that source.
The [migration guide](../MIGRATIONS.md) records caller-visible changes.

Read `crates/hyperpath/src/mixed_bezier_arrangement.rs` in full. Reviewed
point and parameter deduplication, overlap replay, error indices, source
restrictions and graph publication. A quadratic with ordinate 4(2t−1)²
meets y = 1 twice at one point when x is constant. Previously the first
visit erased the other. The line now has one interior breakpoint and the
curve retains both quarter visits. Unit weights and degree elevation
preserve the same distinction. An unresolved coefficient previously
permitted a false overlap, and an unresolved discriminant yielded false
separation. The axial fallback must prove all three Bernstein controls
are on the support. Both policies require certified comparisons. A
line/quadratic unknown excludes the shared graph even after line merging.

Reviewed incidence, duplicate edges, direction order, face walks,
representatives, ray decisions and area replay in
`crates/hyperpath/src/curve_cell.rs`. The doubled integral coefficients
for a quadratic in control-pair order (01, 02, 12) are (2, 1, 2)/3.
Integrating the homogeneous determinant over W² also gives doubled area
directly. The old formula could cancel a translated cap entirely. Checked
the exact cap integral 128/3, both traversals, translations, lens subdivision
and replay, and strict triangle bounds on the atan and log branches.
A closed cubic with independent control displacements u and v has signed
double area 3 det(u,v)/10. The unsplit graph lost that loop. A stationary
cubic with coincident first three controls now departs along the final
difference. Bridges still cancel in the integral.

Reproduced an outer lens classified as a hole because its interior probe
fell in a large child. For simple disjoint or nested walks, an enclosing
walk must both contain the probe and have greater area. Tests cover both
input orders and a probe on the child's boundary. Three private regressions
also reproduced lost full-circle seam parity, hidden line-boundary incidence
and the coincident ordinate equation reported as root-free. The ray path
now distinguishes unresolved and coincident cases from misses. A fourth
case checks ownership and boundary refusal at a tangent.

Completed the fixed and input-dependent checks in
`crates/hyperpath/fuzz/fuzz_targets/bezier_arrangement.rs`, including the
nine fixed fixture groups, and read the new integration target and
`crates/hyperpath/tests/support/bezier_inputs.rs`. The original all-zero
seed passed. A closed cubic disproved the unconditional empty-face check.
A returning conic disproved the two-edge assumption and a stationary
inflection failed outgoing order. Retained those bytes plus a prefix loop
under `crates/hyperpath/fuzz/seeds/bezier_arrangement`. The checker uses
integer Bernstein evaluation, homogeneous endpoint equality and the cubic
determinant identity. The integration target replays the seeds and sweeps
72 directed splits. A temporary probe passed 700 generated inputs. Direct
debug execution of the complete fuzz binary passed the five seeds and
two additional retracing fixtures. No sustained sanitizer run was made.

Private HTML and both default and all-feature JSON builds with warnings
denied covered 69/69 mixed quadratic and 189/189 cell declarations. The
69 derived members in these modules lack separate prose. Inspected the
rendered area, role, direction, root and arrangement entries. The following
reviews remain partial. Counts are documented declarations over declarations
in each of the two JSON builds.

| Source | Reviewed paths | Count |
| --- | --- | --- |
| `crates/hyperpath/src/bezier_arrangement.rs` | Public policy boundaries, direct contact roots, support fallback and distinct images | 180/285 |
| `crates/hyperpath/src/mixed_conic_arrangement.rs` | Pair dispatch, visits and promotion handoff | 119/191 |
| `crates/hyperpath/src/mixed_cubic_arrangement.rs` | Pair dispatch, overlap and support-root handoff | 182/290 |
| `crates/hyperpath/src/mixed_curve_arrangement.rs` | Merged line, quadratic extrema, envelope and graph handoff | 112/187 |

Direct private builds covered 16/16 declarations in the new integration
target, 23/23 in the fuzz binary and 11/11 in
`crates/hyperpath/tests/path_primitives.rs`. Reviewed the latter's macros,
fixture helpers and affected area tests. Expansion showed comments on all
14 new tests and only 14 of 444 path primitive tests. Review the other 430
and generated cases individually. The fuzz expansion retains the documented
initializer and two dependency-generated functions without individual prose.

Locked native Hyperpath tests passed 584 default and 588 all-feature cases.
The dev-profile `path_predicates` bench passed 194 smoke cases. Hypercircuit
with layout passed 19 layout tests and the routing corpus. Workspace and
detached formatting, all-feature all-target Hyperpath Clippy, detached
all-bin check and Clippy passed with Clippy warnings denied. The scope,
field and repository budget checks passed. No timing, storage bound, WASI
or general curve-arrangement completeness claim follows from these checks.

The staged ledger references 2,938 of 3,234 tracked Rust files including
partial reviews. The 296 unreferenced files span Hyperpath (8), Hyperdrc
(131), Hyperbrep (63), Hypercircuit (49) and Hypercurve (45).

## Hyperpath conic spans and mixed corner directions (2026-12-14)

Reviewed all of `crates/hyperpath/src/mixed_conic_arrangement.rs` and
`crates/hyperpath/src/mixed_curve_arrangement.rs`. Traced the support
predicates, solver isolation, native promotions, source ordering, envelopes,
fragment restrictions, pair acceptance and graph consumers. The acceptance
witnesses cover P6, P8–P9, P16–P19 and P37. Reproduced the following on
`0a845fc68` before the corresponding repairs. Permanent tests in
`crates/hyperpath/tests/bezier_cells.rs` use both public policies.

| Witness | Observed failure and corrected expectation |
| --- | --- |
| x = 16t(1−t), line from −5 to 3 | The curve sequence included indices 0 and 1 for roots −1/4 and 5/4. Retain all four candidates and their order evidence. Only indices 2 and 3 define the three spans. Check reversed and entirely exterior lines and the mixed copy. |
| Stationary shared corner | Mixed admission returned `UndecidablePointEquality`. A quadratic leaving southwest turns clockwise to a cubic leaving north at second order and counterclockwise to one leaving east at third order. Reverse the controls, check a zero-weight conic and refuse a constant piece. |
| x = 24t(1−t), line ending at 9/2 | The axial cubic predicate returned `OnePoint` from 0 and `Disjoint` from 2. Both have two inverse visits at 9/2 and an interior peak of 6. Retain the visits and leave traversal unresolved. Verify separation beyond 6 and contact at the peak on the reflected curve. |
| Derivative ±3(1−2t)² | The control signs alone incorrectly reported a reversal. Compare the squared middle derivative control to the product of the end controls to admit an isolated stationary point. |
| y = t³ against y = 1/2 and a retraced conic against [1,3] | Both linked successors without every split. Withhold successors, walks and roles while retaining native incidence. At height 1/8 the cubic promotes t = 1/2 and still links both charts. |

Rechecked `crates/hyperpath/src/curve_cell.rs` at the shared stationary
direction, graph modes and successor boundary. Reviewed the cubic support
and derivative paths in `crates/hyperpath/src/bezier_arrangement.rs`
and the event census, native promotions and graph handoff in
`crates/hyperpath/src/mixed_cubic_arrangement.rs`. Both files remain
partial. The close-root control with roots 0, 1/4096 and 2 already kept the
first two visits distinct. The isolator subdivides again when a boundary
is a root. Individual overlap promotions still cannot establish the branch
itinerary. Same-source sibling admission checks provenance only. Walks
with unavailable areas can still be absent from linked mixed graphs.

Default and all-feature private HTML and JSON builds passed with warnings
denied. Inspected rendered spans, restriction, corner and direction rules,
cubic derivative and promotion requirements and walk modes. Counts in
both builds were 192/192 conic, 186/186 mixed, 191/191 cell, 186/286
direct and 217/291 cubic declarations. The 152 derived members across
the first three have no separate prose. Direct test-target builds covered
16/16 declarations including shared helpers and 11/11 in
`crates/hyperpath/tests/path_primitives.rs`. Reviewed the affected
mixed-family, conic and cubic examples and added 24 test comments.
Expansion showed comments on all 21 Bézier cell tests and 38 of 444
path primitive tests.

Hyperpath passed 591 default and 595 all-feature tests. Hypercircuit
passed 19 layout cases and the routing corpus. All 194 dev-profile
`path_predicates` smoke cases and five fixed Bézier fuzz seeds passed.
Workspace and detached formatting, Hyperpath all-feature all-target
Clippy and detached all-bin check and Clippy passed with Clippy warnings
denied. Verbose detached compilation also printed third-party num crate
warnings. The scope, field and repository budget checks passed. These
checks give no timing comparison or sustained fuzzing evidence.

## Hyperpath selected contact parameters (2026-12-14)

Reviewed all of `crates/hyperpath/src/mixed_cubic_arrangement.rs` and
`crates/hyperpath/src/bezier_arrangement/roots.rs`. Traced isolation,
coordinate images, projection and clipping in
`crates/hyperpath/src/bezier_arrangement.rs` and rechecked ordering in
`crates/hyperpath/src/mixed_conic_arrangement.rs`. The direct file remains
partial. P6, P8–P9, P16–P19 and P37 require certified visit order, source
identity, explicit uncertainty and recoverable exhaustion. Six new cases
in `crates/hyperpath/tests/bezier_cells.rs` failed on `35049f4a1`.
The regression suite exercises both policies.

| Inputs | Required evidence |
| --- | --- |
| y = t³ against 1/2 + 2⁻²⁰ and two copies of 1/2 | Distinguish both strict pairs and the equal selections. Only the tie should block the cubic sequence. |
| Horizontal translates separated by 2⁻²⁰ | Order projected visits along the line and invert that order on reversal. Keep interval-only cuts out of native fragments. |
| A reversed short segment on x = t³ | Establish opposite line and cubic orders even with overlapping initial isolators. |
| A short segment on x = 16t(1−t) | Order the inverse visits as 0, 2, 3, 1 and include the extremum at 4. |
| (3t, ±t³) cut at t = 1/d | The original endpoint cut failed already at d = 3. Check interior and endpoint cuts at 3, 67 and 1009, local midpoint evaluation, linked incidence and mixed replay. |
| Inverse boundaries with denominator 67 | Recover both conic visits 1/67 and 66/67 and both cubic cuts 1/67 and 2/67. Leave unresolved traversal unlinked. |

For a primitive integer leading magnitude q, any rational root r has
integer qr. Test candidates in the selected half-open interval and replay
the equation before constructing an image. Up to 256 extra bisections
can narrow the search. The small-denominator fallback preserves the
1/3 visit with a factor containing 2³⁰⁰. This cap does not bound coefficient
growth or guarantee recovery of every rational visit. Root comparisons
can prove strict order or equality without a native point. No approximation
or guessed equality supplies a split.

A seventh regression exhausted a 64-refinement retry during development
because promotion repeated an unsuccessful witness search for 2t³ = 1.
With the second search removed a zero budget denies isolation and the retry
reports a represented root without successors. The large-coefficient case
is the eighth test and guards previously supported behavior.

Both private HTML and JSON builds with warnings denied showed 288/288
cubic declarations, 6/6 in the root module, 192/192 conic and 210/286
direct. The cubic derives supplied 102 members without separate prose.
Inspected rendered root recovery, comparisons, reports, inverse equations
and restriction formulas. Direct test-target builds showed 16/16
declarations including shared helpers and 11/11 in
`crates/hyperpath/tests/path_primitives.rs`. Reviewed eight more cubic
contact tests there. Expansion showed 29/29 documented Bézier cell tests
and 46/444 path primitive tests.

Hyperpath passed 599 default and 603 all-feature tests. All 194
`path_predicates` dev-profile smoke cases and five fixed Bézier fuzz
seeds passed. Hypercircuit passed 19 layout tests and the routing corpus.
Workspace and detached formatting, Hyperpath all-feature all-target
Clippy, detached all-bin check and Clippy, scope, field and repository
budget checks passed. Clippy denied warnings. Verbose detached compilation
printed third-party num warnings. No timing or sustained fuzzing claim.

## Hyperpath direct contacts and re-export coverage (2026-12-14)

Completed the source review of `crates/hyperpath/src/bezier_arrangement.rs`
across this and the preceding contact reviews. Checked subdivision,
homogeneous restriction, scalar projections, inverse equations, clipping,
multiplicity, sorting and graph error transport. Reused the derivative
kernels from `crates/hyperpath/src/mixed_bezier_arrangement.rs`,
`crates/hyperpath/src/mixed_cubic_arrangement.rs` and
`crates/hyperpath/src/mixed_conic_arrangement.rs` at the direct predicate
layer. P6, P8–P9 and P16–P19 apply to certified finite contacts and
event-driven subdivision. The 47 existing overlap tests in
`crates/hyperpath/tests/path_primitives.rs` passed on `48c00d584`.
New witnesses in `crates/hyperpath/tests/bezier_cells.rs` cover both policies.

| Input | Reproduced failure and acceptance witness |
| --- | --- |
| Vertical turnaround, degree elevation and cusp | Quadratic and cubic predicates reported tangency from a double root. At a stationary double root the second-order normal component is nonzero. Check the one point at t = 1/2 against horizontal and diagonal segments and retain the quadratic split. |
| Zero-weight conic against a transverse line | Both endpoint derivatives vanish. A double root previously produced a false tangent. Require one contact at the correct endpoint. |
| Zero-weight conic on x = y | A weight in the projection denominator gave an unknown result. Project affine coordinates before weighting. Recover visits at 1/3 and 2/3 in both segment directions, middle homogeneous weight 4/9, mixed replay, singleton contact and separation. |
| One curve and zero or two event lists | All three APIs used `EmptyInput`. Retain both counts in `EventCountMismatch` and preserve the empty-source error. |
| Point segment at the arch maximum | During validation all three families called this a tangent to the cached horizontal support. Require a nonzero segment direction for tangency and keep the midpoint visit. |
| Conic derivative coefficients | The field was described as standard Bernstein controls. Preserve its tested values. Convert the two outer coefficients by doubling them and check the quotient rule at weights 0, 1 and 2. |

The first five new tests failed before implementation. The point-segment
test failed on the first revision of the fix. The seventh guards coefficient
meaning. Direct predicates still require certified decisions. The three
direct sort routines receive at most two visits, preflight both parameters
and repeat the comparison during sorting. No changed decision was reproduced.
This review does not establish a general traversal for reversing overlaps.

Reviewed `crates/hyperpath/src/lib.rs` and checked the public paths against
their local targets. The original root had 490 named re-exports without
attached prose. Reviewed and documented the inlined re-exports from
`crates/hyperpath/src/cam.rs`, `crates/hyperpath/src/pcb.rs`,
`crates/hyperpath/src/routing.rs` and `crates/hyperpath/src/specctra.rs`.
Grouped use documentation appeared three times on each of 11 inlined
Specctra pages. Separate summaries removed the repetition. The crate guide
now includes an executable stationary-contact example.

Run `python3 scripts/test-hyperpath-rustdoc.py <private-json> <html-directory>`
with the JSON file and the directory containing the library index from
matching builds. Save the HTML before generating JSON in the same target
directory. The test caught 547 missing re-export summaries and 11 repeated
introductions before the changes. It passed with default and all-feature
private builds and all-feature public HTML. Inspected the rendered contacts,
projection, homogeneous derivative basis, subdivision, crate guide and
inlined summaries. These checks rely on the current Rustdoc page layout.

Both native private inventories recorded attached prose for 3,341/3,341
declarations, 4/4 handwritten trait implementation members and 558/558
named re-exports. The compiler supplied 1,086 derived members without
separate prose. The direct arrangement file accounts for 294 declarations.
An all-feature test configuration showed 3,348 declarations and all 12
expanded library tests documented. Direct builds of the Bézier cell and
path primitive targets found 16/16 and 11/11 declarations respectively,
including helpers. Expanded test functions had prose on 36/36 and 71/444.
Reviewed 25 additional contact and subdivision tests including four
property tests whose expanded comments use doc attributes.

Locked native Hyperpath tests passed 607 default and 611 all-feature cases.
Private HTML and JSON and public HTML builds denied warnings. Hypercircuit
with layout passed 19 layout cases and the routing corpus. The dev-profile
`path_predicates` bench passed 194 smoke cases and the detached Bézier
target executed five fixed seeds. Workspace and detached formatting,
Hyperpath all-feature all-target Clippy, detached all-bin check and Clippy,
scope, field and repository budget checks passed. Clippy denied warnings.
Verbose detached compilation still emitted third-party num warnings.
No timing, sustained fuzzing, cross-platform or complete repository claim.

## Hyperpath pad, fabrication and translation replays (2026-12-14)

Reviewed the six remaining detached fuzz entry points and the shared
checkers below. P6, P8–P9 and P35–P37 apply to these strict test
expectations. All changes are in test and documentation paths. The
production library and its dispatch order are unchanged.

| Entry point | Shared checker | Independent expectation |
| --- | --- | --- |
| `crates/hyperpath/fuzz/fuzz_targets/pcb_convex_pad.rs` | `crates/hyperpath/tests/support/pcb_convex_pad.rs` | Extreme diamond coordinate plus radius and spacing, then vertical separation from a rectangle |
| `crates/hyperpath/fuzz/fuzz_targets/pcb_obround_pad.rs` | `crates/hyperpath/tests/support/pcb_obround_pad.rs` | Extreme spine coordinate plus disk radius, then the round limit at coincident endpoints |
| `crates/hyperpath/fuzz/fuzz_targets/pcb_oriented_rect_pad.rs` | `crates/hyperpath/tests/support/pcb_oriented_rect_pad.rs` | Bound all corners by half the diagonal, then use coordinate gaps to a finite sweep in the identity frame |
| `crates/hyperpath/fuzz/fuzz_targets/pcb_rounded_rect_pad.rs` | `crates/hyperpath/tests/support/pcb_rounded_rect_pad.rs` | Distance to the inset rectangle, sharp and circular limits and a point outside the disk |
| `crates/hyperpath/fuzz/fuzz_targets/pcb_via_fabrication.rs` | `crates/hyperpath/tests/support/pcb_via_fabrication.rs` | Inclusive stack span, transition class and permission, retained drill, integer ring and thickness bounds and rejection precedence |
| `crates/hyperpath/fuzz/fuzz_targets/hyperreal_representations.rs` | `crates/hyperpath/tests/support/hyperreal_representations.rs` | Four edges of squared length s² and two opposite walks with doubled areas ±2s² across all 64 pairs of translation kinds |

On `2982f29b5`, each pad decoder overflowed in debug builds with 18 bytes
of 255. The minimized inputs set the layer byte to 255 and the switch
to one, leaving all other bytes zero. The zero-based indices were (3, 4),
(0, 6), (5, 6) and (5, 6) in table order. The layer now advances after
reduction. In the circular limit the old integer division gave radius
two at diameter five. With zero spacing a point trace at (8/5, 2) relative
to the center produced a short on the rounded square and clear on the
disk. Require the exact half and check the point just beyond the 3–4–5
direction for all 64 diameters.

`crates/hyperpath/tests/pcb_replay.rs` retains these inputs and runs
12,288 stack cases. The old checker discarded all fabrication errors.
Require the outside-stack error exactly when the upper layer exceeds
the last layer and a full report otherwise. Check unspecified intent,
zero drills and equality at both fabrication limits. Reviewed
`crates/hyperpath/tests/support/pad_inputs.rs` for layer and net
exemptions, closed contact and doubled distances. For general oblique
probes the checks establish participation and decidability only.

The original equality helper accepted sin(1) and sin(1) + 2⁻⁶⁰⁰
despite a certified inequality because their enclosures at precision
−512 overlapped. Strict ordering resolves this pair and all 35 comparisons
left undecided by the original bounded equality check on the side-two
squares. `crates/hyperpath/tests/representation_replay.rs` retains the
overlap, the strict order, the original translation matrix and its
largest reversed variant. The target now consumes two optional bytes.
The replay commands are in `crates/hyperpath/fuzz/README.md`.

Reviewed the signed-byte conversion in
`crates/hyperpath/tests/support/routing_inputs.rs` and its reuse in
`crates/hyperpath/tests/support/bezier_inputs.rs` and
`crates/hyperpath/tests/support/pcb_orthogonal_pad.rs`. The common
fixture module is public within the standalone binaries that use only
part of it, including `crates/hyperpath/fuzz/fuzz_targets/routing_feed.rs`
and `crates/hyperpath/fuzz/fuzz_targets/routing_keepout.rs`.

Private HTML and JSON used the Cargo compiler inputs directly for the
detached binaries and test crates. All 75 named declarations across the
six targets and 51 across the four other affected fuzz binaries carried
prose. The two new and two affected integration binaries had 59/59 named
declarations and 45/45 documented tests in expanded source under default
and all features. Counts repeat shared modules per binary. The external
libFuzzer macro places three functions in an anonymous constant outside
these counts. Reviewed initialization, debug-file diversion, forwarding
of input bytes and corpus status conversion. Only the initializer carries
its own generated prose.

Hyperpath passed 613 tests with defaults and 617 with all features,
including doctests. Detached executables passed all 128 length and order
inputs, 518 inputs per pad and fabrication target, and six each for
Bézier, orthogonal pad, feed and keepout. These were fixed runs without
a coverage-guided campaign. Private default and all-feature library docs,
public all-feature docs and the library Rustdoc regression check passed.
Workspace and detached formatting, Hyperpath all-target all-feature
Clippy, detached all-bin check and Clippy, scope, field and repository
budget checks passed. Clippy and Rustdoc denied warnings. Verbose Cargo
logs included third-party dependency warnings. The owner waived full CI.

## Hyperpath benchmark acceptance and primitive derivatives (2026-12-14)

Reviewed all 194 closures and their inputs in
`crates/hyperpath/benches/path_predicates.rs` at `2d13ac7af`.
P8–P9 and P35–P37 apply at the measurement boundary. The original
Criterion smoke run passed 194 cases. A separate run that captured each
return value found no outer error but did find two violated PH endpoint
rows, a rejected via and partial algebraic decisions. A Criterion success
alone could not distinguish those cases from certified completion.

The runner now checks one result per selected label outside the timing
loop. It keeps setup and output projections in their respective original
locations. The checks can warm caches. A timing does not prove that every
subsequent iteration would pass its check. The shared registration and
exact fixture constructors live in
`crates/hyperpath/benches/path_predicates/mod.rs`. The measured integer
constructor still goes through `Rational::new`, including for zero and one.
Reviewed the Criterion macros and replaced their entry points with a
documented main that uses the configured runner for the final summary.
`crates/hyperpath/tests/path_benchmarks.rs` replays every closure, checks
label uniqueness and requires the expected workload count.

| Reviewed workload file | Checks on the selected fixtures |
| --- | --- |
| `crates/hyperpath/benches/path_predicates/lines.rs` | Crossing and overlap pairs, retained edges, two doubled triangle areas, line and arc cells and oriented tangent constraints |
| `crates/hyperpath/benches/path_predicates/bezier.rs` | Exact midpoints and derivatives, tangent contacts, analytic conic face classes, material and hole depth, reversed spans, algebraic images, order, extrema, promotion, PH lengths and smoothing |
| `crates/hyperpath/benches/path_predicates/arcs.rs` | Sweep class, trimmed contacts, support-circle relation, nested loop roles, tangents, length bounds and outward offset |
| `crates/hyperpath/benches/path_predicates/pcb.rs` | Clear and shorted copper, board containment, overlapping layer spans, drill and fabrication reports |
| `crates/hyperpath/benches/path_predicates/routing.rs` | Length and time constraints, profile selection, schedule and ramp certificates, selected sides and emitted detour lengths |
| `crates/hyperpath/benches/path_predicates/specctra.rs` | Exact grid scaling, mixed and batched round trips, session envelope records and scoped width and clearance audits |
| `crates/hyperpath/benches/path_predicates/cam.rs` | Offset coordinates, termination reasons, links, support and intersection bounds, removed and remaining area |

The PH generator 1 + t gives terminal point (7/3, 0). Preserved the
old (7, 3) case and require exactly the two endpoint violations. Added
the correct endpoint and require eight certified rows. Restoring the
bad endpoint in a scratch copy failed the new acceptance assertion.
The plated drill from layer zero to two was blind on four layers and
the thickness exceeded six diameters. The three-layer control reaches
both surfaces and meets the thickness bound exactly. Recorded both label
changes and the command lines in `crates/hyperpath/PERFORMANCE.md`.
Reviewed the historical measurements as context without repeating those
performance trials.

Several labels replay the same whole arrangement. The retraced conic
has four ordered parameter visits and two blocked ties on the line.
The monotone cubic has three inverse roots per boundary, one in range.
The three-crossing cubic promotes 1/5, 1/2 and 4/5 on both sources.
Check the opposite interior extrema and two bounded cells. These checks
preserve the evidence contract even where the direct class is unknown.
They do not prove a universal split algorithm or isolate a stage cost.

Reviewed 19 fixed and ten generated tests in
`crates/hyperpath/tests/path_primitives.rs` for Bézier interpolation,
hodographs, constant controls, parameter and weight errors, polynomial
PH integration, inverse-length constraints, feed replay and G1 smoothing.
Included zero middle weight in the conic derivative generator, the final
quartic derivative and both endpoints and derivatives of a quintic.
The constant PH smoothing generator now requires eight rows. Expanded
source has prose on 100/444 tests, up from 71. This file remains partial.

Default and all-feature private HTML and JSON passed with warnings denied.
Using the Cargo compiler arguments for the benchmark and integration
targets, the respective named counts were 36/36 for the benchmark,
37/37 for the replay and 11/11 for the primitive harness. Counts repeat
the shared module. Both runner impls and their methods carry prose. Checked
the rendered conic replay and the expanded benchmark main and test bodies
separately. The library documentation regression passed on private builds
in both configurations and on public all-feature HTML.

Hyperpath passed 614 default and 618 all-feature tests including doctests,
plus 196 dev-profile Criterion smoke cases per configuration. Separate
local captures under the default configuration matched types and debug
output on every original input. With the same unoptimized dependency
artifacts and stripped debug information, the local benchmark executable
grew from 32,552,224 to 35,105,392 bytes. This development cost covers
validation and two additional cases. No production code, release size or
statistical timing claim. Workspace formatting, all-feature all-target
Hyperpath Clippy with warnings denied, scope, field and repository budget
checks passed. Verbose Cargo logs included dependency warnings. Full CI
remains waived for this session.

## Hyperpath tangent order and shared ray vertices (2026-12-14)

P6, P8, P9 and P16–P19 apply to certified local order and containment on
fully split native fragments. On `5dd6ae491` all 444 primitive and eight
line/arc contact tests passed. New cases in
`crates/hyperpath/tests/line_arc_contact.rs` reproduced missing walks for
two externally tangent circles, a false hole at a semicircle pole and
missed holes at mixed vertices. Before changing the angular comparator,
internal tangency also lost the crescent and disk, and the bounded walk
included half of an exterior tangent segment.

Reviewed the outgoing order and horizontal ray paths in
`crates/hyperpath/src/curve_cell.rs` and the full new
`crates/hyperpath/src/curve_cell/departure.rs`. Each pair contributes to
the ranks once, preserving source order on coincident local images.
The first four ranks fit on the stack. Larger vertices use linear
temporary storage. Work remains quadratic in the number of departures,
apart from scalar decisions. In a common tangent frame the quadratic
graph coefficient orders signed curvature. Curvature alone failed the
new cubic and rational conic order cases in
`crates/hyperpath/tests/bezier_cells.rs`. For regular departures the
remaining coefficients through degree nine distinguish separate supports
of degree at most three by the plane intersection multiplicity bound.
Stationary cubic cusps use the two terms in the inverse graph. The tests
exercise different speeds, either direction, third and fourth order,
same-side cusps and uncertified separation under both policies.

Line, circular and polynomial or rational Bézier crossings now count
each incident side below the ray. A full turn retains both sides of its
seam. Closed-domain hits must preserve boundary and uncertainty before
parity selection. For a represented cubic root the isolator alone cannot
establish endpoint equality. Tests check the witness ordinate as well
as the depth and role. The graph still relies on its supplied splits.
Equal local germs do not by themselves determine overlap ownership.
See `docs/MIGRATIONS.md` and `crates/hyperpath/CHANGELOG.md`.

Reviewed 38 fixed and 12 generated cases in
`crates/hyperpath/tests/path_primitives.rs` covering line and arc splits,
face walks, nested disks, sweep selection, incidence, support relations,
contacts and radial offsets. Require both boundaries of every generated
positive overlap, endpoint contact between complementary semicircles,
uncertified status for policy-qualified endpoint equality, signed
tangents and exact replay of an outward then inward local radial offset.
The expanded inventory rose from 100 to 150 documented tests out of 444.

Private HTML and JSON passed with warnings denied in both feature
configurations. The named counts excluding derived trait members were
196/196 for the cell module and 17/17 for the departure module. The
library documentation regression also passed against public all-feature
HTML. Reused Cargo compiler inputs for private test HTML, JSON and
expansion in both configurations. The contact, Bézier and primitive
harnesses had 6/6, 17/17 and 11/11 named items respectively. Expanded
test bodies had 14/14, 41/41 and 150/444 respectively.

Hyperpath passed 625 default and 629 all-feature tests including doctests
and 196 dev-profile Criterion smoke cases in each configuration. Repeated
both 444-test primitive runs after the last offset assertions. Detached
fuzz formatting, checks, Clippy and builds passed. Replayed four fixed
inputs on each of the line, line/arc, arc and Bézier arrangement targets
and five stored Bézier inputs. These are smoke checks without timing
or fuzz coverage claims.

Retained the topology fixes. Rejected stable ordering by tangent alone
and by curvature alone because both lost observable geometry or order.
Replaying the same default unoptimized library command and dependencies
on the base and edited sources with rustc 1.100.0, x86_64 Linux and
debug info stripped gave 15,073,822 and 15,167,904 bytes for the rlib.
GNU size reported summed object text of 2,696,563 and 2,714,097 bytes.
This development archive includes metadata and unlinked objects. No
release binary size, allocation or throughput result was measured.

## Hypercircuit route carriers and terminal tree metrics (2026-12-14)

P6, P19, P26 and P37 apply to the distinction between exact route
handoff, projected copper, format omissions and reported metrics. Read
`crates/hypercircuit/src/routing.rs` and
`crates/hypercircuit/tests/curved_routing.rs` in full. Documented
placement and layer mapping, class and keepout omissions, via matching
and defaults, candidate conversion, error payloads and metric limits.
The adapter retains arcs and cubic Béziers. It generates new identifiers
and separate single-segment routes grouped by family. Checked the
associated width validation in `crates/hypercircuit/src/layout.rs` and
projection records in `crates/hypercircuit/src/materialize.rs`.
The mixed-route test checks each restored segment and net, layer and
width, followed by another routing handoff. It distinguishes exact
semantic JSON replay from the two projection tolerances carried into
the fabrication manifest and the different board export omissions.

Reviewed the fixture helpers, straight quality cases and paired tuning
replay in `crates/hypercircuit/tests/autoroute.rs`. The terminal minimum
spanning tree is a reference metric. A four-spoke route joining one net
has length 12, below the terminal tree length 3√18. A regression preserves
negative excess and stretch below one. Measurement status alone cannot
certify connectivity or clearance. The existing public field name
`euclidean_mst_lower_bound` remains for compatibility. This pass changed
the routing documentation and tests only.

The layout configuration passed 19 layout, two layout module, one
routing corpus and three selected autoroute cases. The curved-route
harness has no tests with layout alone. Both ran with geometry,
interchange and lceda enabled. Private HTML and JSON for the two test
targets had 3/3 named items for curved routing and 6/6 for autoroute.
Expanded coverage is 2/2 and 5/41 respectively. Autoroute remains partial.

### Checks and limits

Hypercircuit private library HTML and JSON passed with warnings denied
for layout and for geometry, interchange and lceda together. In each
build the routing module had 106/106 named items with prose excluding
derived trait members. Workspace formatting, all-feature all-target
Hyperpath Clippy and Hypercircuit library, autoroute and curved routing
Clippy with the three features passed. Clippy denied warnings. Verbose
test logs included third-party dependency warnings. Full CI remains
waived for this session.

The scope check detected the changed migration guide. Verified the
previous digest against the base and the new text against the regressions
before updating `docs/research/rustdoc-integration-status.json`.
All 14 scope and seven field checks and the repository budget passed.
The inventory found 287 of 3,254 tracked Rust files without an exact
ledger reference. A reference alone does not establish complete review.

## Hypercircuit route lengths and expansion limits (2026-12-14)

### Reproduction and retained corrections

On `24b8940c9` the two existing quality cases passed. Three new cases
failed. An exhausted segment root disappeared from the report even when
a preceding segment had been measured. The report could say `Complete`
without a length. A route record with no segments could also supply zero
for an unrouted net. Direct norm and line tests reproduced the scalar
failure independently. These are P6, P8, P9 and P35 witnesses.

Let t = 2⁻¹⁵⁰⁰ and U = sin²(θ) + cos²(θ) for θ = 1/10000 degree.
The exact displacement U + t − 1 is t. Squaring it before recovering
that identity can exhaust the sign check even though strict endpoint
ordering succeeds. In
`crates/hyperreal/src/real/arithmetic/linear_algebra.rs`, retain the
known-zero and dot-product paths. On exhaustion try proving both original
components rational. Clear their common denominator and restore the
positive scale outside the radical. An observed operand stop blocks the
retry. This is a limited recovery with no aggregate resource guarantee.
`crates/hyperreal/src/real/arithmetic/tests.rs` checks signed 3–4–5
legs, zero components, stop and retry, and one recovery dispatch.

In `crates/hyperpath/src/segment.rs` both directions of the diagonal
give t√2 under both policies without axis promotion.
`crates/hypercircuit/src/routing.rs` keeps the ordinary distance
calculation for straight segments and terminal-tree edges. Both can
retry an exhausted root through the scalar norm. A second leg of πt
still defeats this recovery. Retain the route, zero-based segment and
scalar cause, leave dependent totals absent and keep independent net
and tree measurements. An unmeasurable net takes precedence over a
missing one. The record count still includes empty routes. Connectivity,
clearance and a positive divisor for stretch remain separate questions.

Both search loops in `crates/hypercircuit/src/autoroute.rs` reported
17 expansions at a limit of 16. The extra state was removed from the
queue but refused before the target test. Charge only admitted states
after rejecting stale costs. Check per-pass, total and peak counts on
single and paired barriers, including two failed nets for one joint
refusal. Replay each successful crossing at its measured allowance and
with one fewer state. The last permitted target succeeds. The shorter
run publishes no solution. This counts admitted states only. Queue
storage, stale entries and geometric work are outside this count.

### Review and verification

Finished the review of `crates/hypercircuit/tests/autoroute.rs` across
grid refinement, visibility, congestion replay, class and via inheritance,
tuning and clearance, pad envelopes, pairs, materialization and semantic
interchange. The ordinary visibility and diagonal cases now also check
√45 and 6√2. With layout alone and then with drc, interchange and lceda,
private test HTML and JSON and compiler expansion cover 10/10 named
items and 45/45 and 48/48 test bodies respectively. Both library builds
have 110/110 in routing and 181/471 in autoroute, excluding derived trait
members. The latter review covers the changed searches and accounting
only. All-feature private inventories show 165/165 in linear algebra
and 46/46 in segment. These counts exclude the separate test expansions.

Default and all-feature library runs passed 1,024 and 1,129 Hyperreal
tests and 13 Hyperpath tests each. Three existing multi-billion-bit
Hyperreal tests remained ignored in each run. Hypercircuit passed the
layout autoroute, layout, layout module and corpus suites (45, 19, 2, 1)
and the richer autoroute and curved routing suites (48, 2). Workspace
formatting, private Cargo docs with warnings denied, the Hyperpath
HTML/JSON regression and warnings-denied Clippy passed. Clippy covered
the all-feature Hyperreal and Hyperpath libraries and tests and the
Hypercircuit library, autoroute, curved routing and routing bench with
drc, interchange and lceda. Verbose Cargo logs included third-party
warnings. The owner's full CI waiver applies.

The dev routing benchmark completed all three cases with exact quality
measurements. The parallel bus, crossings and visibility fanout retained
lengths 504, 40 and 3√197 with 516, 597 and 36 admitted states. For a
local size check, compiled the base and edited library sources against
the same dependencies with the layout test build's rustc 1.100.0
x86_64 Linux arguments, incremental and debuginfo off. GNU size summed
rlib object text in bytes as follows.

| Library | Base | Edited |
| --- | ---: | ---: |
| Hyperreal | 3,213,357 | 3,217,290 |
| Hyperpath | 2,714,555 | 2,714,902 |
| Hypercircuit | 10,344,170 | 10,345,508 |

Keep the corrections for exact recovery and accurate reports. The
measurements describe local development artifacts only. No speedup or
release size claim follows.

Checked the changes in `crates/hyperreal/CHANGELOG.md`,
`crates/hyperpath/CHANGELOG.md`, `crates/hypercircuit/CHANGELOG.md` and
`docs/MIGRATIONS.md` against the fixtures. Updated the reviewed digests
in `docs/research/rustdoc-integration-status.json` after confirming
both previous hashes against the base. The complete all-feature Hyperpath
test run passed 630 cases including seven doctests. All 14 scope and
seven field checks and the repository budget passed. Of 3,254 tracked
Rust sources, 287 still lack an exact ledger reference. Referenced files
also require individual review before any coverage claim.

## Hypercircuit negotiated meshes and physical access (2026-12-14)

### Scope and witnesses

Reviewed `crates/hypercircuit/src/autoroute.rs` from policy admission
through grid construction, refinement, terminal matching, single and
paired search, congestion, pin probes, obstacle predicates, evidence and
Hyperpath emission. Checked the displacement calculation shared with
`crates/hypercircuit/src/routing.rs` and the new public regressions in
`crates/hypercircuit/tests/autoroute.rs`. The four existing grid tests
passed on `88a6517b7`. This batch keeps the following P5, P6, P8, P19
and P35 corrections.

- Repeated placement, pad, terminal and contour coordinates consumed
  temporary halo capacity. Eleven distinct coordinates on each axis
  failed at a limit of eleven. Compact repeated coordinates before
  rejecting the mesh and check the active layered count before retaining
  a local mask beyond its allowance. The one-layer fixture now admits
  121 nodes and rejects an axis cap of ten. Five overlapping refinement
  boxes on two layers give 242 active nodes, refusing 240 and fitting 256.
- The first heuristic on a 96-pitch trip returned an indeterminate
  search failure with a 16-state allowance. After the incremental
  count reaches its bound, certify the quotient ceiling. The two
  48-pitch moves take three admitted states and agree with the
  larger-allowance solution. Queue costs saturate. Direct snapping
  checks cover a fractional distant edge and an index beyond u64.
- An undecided sine identity was reported as invalid policy. Unknown
  coordinate order also panicked in the failed-net envelope and a
  refused pitch comparison silently dropped a refinement proposal.
  Preserve the undecided result through dimension and spacing checks,
  axis generation, envelope construction, snapping and pair expansion.
  Retain invalid policy for a negative clearance.
- A tiny diagonal panicked during pair length measurement. Reuse the
  planar length recovery from the route-quality pass for moves,
  estimates and pair lengths. The rational legs recover 2⁻¹⁵⁰⁰√2.
  A leg involving π still leaves the measurement undecided. A separate
  two-node case previously assigned an arbitrary direction to an
  unresolved diagonal. Retain uncertainty when that edge is needed.
- A trace wholly inside a prohibited polygon escaped an edge-only test.
  Check the filled keepout for trace sweeps and placement probes. All
  sixteen enclosed probes are blocked. A back-layer strip ending at
  x = 5/4 also missed a diameter-two via centered at x = 2. Check
  the land against copper restrictions on each incident conductor.
- The segment from zero to (π + 1)·2¹⁰⁰⁰⁰ along X missed an escape
  neighborhood centered at one. The internal crossing parameter was
  too close to an endpoint to certify its range. If such a crossing
  remains unresolved and no other hit suffices, test the closed diamond
  with the existing region predicate. The fixture checks both traversals,
  interior contact, exact tangency and a miss.

The mesh and expansion limits do not bound total queue memory, temporary
feature inventories or nested geometry work. Visibility truncates by
distance before obstacle checks. Pair translation and equal via counts
do not certify arbitrary pair clearance. The inter-route clearance pass
compares planar edges on the same conductor and skips retained partners.
A completed proposal still needs independent board-level validation.

### Verification and cost

Private HTML and JSON with warnings denied in layout and in drc,
interchange and lceda together have 471/471 named items in autoroute,
111/111 in routing and 10/10 in the autoroute harness, excluding derived
trait members. Checked rendered grid, error, escape and norm documentation
in both builds. Expanded test bodies have prose on 51/51 and 54/54
integration cases and 8/8 grid unit tests. The library-wide expansion
has 24/26 and 43/66. Those remaining tests are outside the router.

Layout passed 26 library, 51 autoroute, 19 layout, two layout module,
nine placement and one routing corpus case. With drc, interchange and
lceda, 66 library, 54 autoroute, two curved routing and ten placement
cases passed. Verbose Cargo logs included third-party dependency warnings.

Using rustc 1.100.0 on x86_64 Linux with the same layout test dependencies,
incremental and debuginfo off, summed dev rlib object text grew from
10,345,508 to 10,362,923 bytes. The archive grew from 56,686,586 to
56,750,828 bytes. These local sizes include the added decisions and
diagnostics. They do not establish release binary size or a speedup.

The dev routing benchmark reproduced the preceding batch’s three exact
lengths (504, 40 and 3√197) and expansion counts (516, 597 and 36)
on the bus, crossings and fanout cases. The scope and field suites passed
14 and seven tests. The repository budget passed. The inventory still
finds 287 Rust sources without an exact ledger reference out of 3,254.

Workspace formatting, private Cargo docs and focused Clippy passed.
Rustdoc and Clippy denied warnings.
Clippy covered the Hypercircuit library, autoroute, curved routing,
placement and the routing bench under drc, interchange and lceda.
Checked the entries in `crates/hypercircuit/CHANGELOG.md` and
`docs/MIGRATIONS.md` against the fixtures and refreshed the migration
digest in `docs/research/rustdoc-integration-status.json` after checking
the previous digest against the base. Full CI remains waived for this
session.

## Hypercircuit exchange, release identities and test access (2026-12-15)

### Authored review and failures

Read all of `crates/hypercircuit/src/intelligent_exchange.rs` and
`crates/hypercircuit/src/test_intent.rs`. Reviewed the remaining library
test bodies in `crates/hypercircuit/src/materialize.rs`,
`crates/hypercircuit/src/drc.rs`, `crates/hypercircuit/src/fabrication.rs`
and `crates/hypercircuit/src/kicad_import.rs` against the participating
constructors, policy receipts, geometry operations, handoff and token
conversions. The physical access fixture now checks a blank frame ID and
recovery at the origin in addition to the missing position.

Kept eleven new regressions under P6, P19, P30 and P35. The original
66 library and 54 autoroute tests passed on `9eb4b6b30`. Seven new
exchange cases failed before changing the adapter, two more panicked
before changing the catalog and release code, and the two target tests
failed before changing qualified identities.

- Exchange verification admitted blank media labels and reversed
  descriptors. A publicly edited release digest could pass verification
  and panic in manifest hashing. Verify canonical order, metadata and
  exact payloads before issuing a digest. Reuse the field validation in
  `crates/hypercircuit/src/package.rs`. Preserve the portable path cause
  for error-chain consumers.
- The IPC-2581 inspector accepted an unused default namespace on a root
  bound to a different namespace, references in attribute values and
  trailing CDATA. Check the actual declaration and inspect attributes at
  every depth. The inspection copies the caller’s schema identity. XSD
  validation and process isolation remain caller responsibilities.
  The subprocess timeout covers direct child polling. Descendants that
  retain pipes can delay worker joins after the child exits.
- Rechecked `crates/hypercircuit/src/release_artifact.rs` and the core,
  envelope, signing and integrity paths in
  `crates/hypercircuit/src/manufacturing_release.rs`. Clearing a digest
  value panicked in both catalog hashing and bundle verification. Check
  catalog ordering and SHA-256 syntax before encoding and preserve the
  artifact path. Core encoding failures retain the JSON error. Checked
  propagation through `crates/hypercircuit/src/bin/hypercircuit.rs`,
  `crates/hypercircuit/tests/cli.rs` and
  `crates/hypercircuit/tests/workflow.rs`, including repair and replay.
- HyperDRC reported physical access to net `A/net:B` on `board` from a
  claim for net `B` on `board/net:A`. Pin identities had the same
  ambiguity. Moved the nonterminal component encoding from
  `crates/hypercircuit/src/panel.rs` into
  `crates/hypercircuit/src/identity.rs`. Reuse it for circuit, instance
  and scan chain names. Ordinary segments borrow their original text.
  The colliding claim now gives Missing with no claim ID, and the
  corrected target gives Accessible with TP1. This checks matching
  independently of circuit-library resolution and fault coverage.

Checked `crates/hypercircuit/CHANGELOG.md` and `docs/MIGRATIONS.md`
against the caller changes. Verified the previous migration digest
before updating `docs/research/rustdoc-integration-status.json`.

### Verification and cost

With drc, interchange and lceda, expanded library test bodies have
documentation on 76/76, up from 43/66. Layout has 27/27, up from 24/26.
Private HTML and JSON with warnings denied show 107/107 named items
in intelligent exchange, 95/95 in test intent, 48/48 in release
artifact, 189/189 in manufacturing release, 167/167 in package,
193/193 in identity and 139/139 in panel, excluding derived trait
members. Inspected rendered package, subprocess, target, catalog and
core contracts. Remaining partial counts include 283/412 in materialize,
127/172 in drc, 162/214 in fabrication and 61/136 in KiCad import.
These counts measure attached prose separately from the reading above.

On x86_64 Linux with rustc 1.100.0, identical combined-feature dev
dependencies, no incremental compilation and no debuginfo, summed
rlib object text grew from 23,381,970 to 23,392,114 bytes. The archive
grew from 140,145,824 to 140,319,262 bytes. Digest issuance now checks
the exchange payloads again. This is additional work proportional to
the file bytes. These observations establish no speed or shipped binary
size claim.

The combined build passed 208 tests across the library and the
autoroute, CLI, fabrication, intent, interchange, layout, lceda,
materialize, package, release workflow and workflow targets. This
includes the pinned ZIP and signature replay. Layout passed 27 library
tests and interchange passed 43 with 43/43 documented expanded bodies.
A standalone Rust consumer linked against the local combined build
round-tripped the catalog and package identity through a child process,
rejected a blank label on reply and checked the escaped target spelling.
It did not exercise published packages or an official manufacturing adapter.

Workspace formatting, private Cargo docs and focused Clippy passed.
Clippy included the combined library, binary and eleven integration
targets. Clippy and Rustdoc denied warnings. Verbose Cargo builds
reported third-party warnings. The scope and field suites passed 14
and seven tests, and the repository budget passed. The inventory
finds 284 of 3,254 Rust sources without an exact ledger reference.
Full CI remains waived for this session.

## Hypercircuit handoff and native HyperDRC readiness (2026-12-15)

Read the production handoff and its regression cases in
`crates/hypercircuit/src/drc.rs`, including layer projection,
material evidence, role bindings, process checks and coverage.
Read `crates/hyperdrc/src/authoring_intent.rs` and
`crates/hyperdrc/src/test_intent.rs` through the checks and test
modules. Revisited the callers and helpers below for the affected
paths. These narrower reviews leave other consumers open.

The original combined build on 907bbcaf1 passed 76 library tests
and 54 autoroute tests. Twelve new regressions and two extended
fixtures reproduced the following failures before their fixes
(P6, P8, P19, P30, P35–P37).

- Changing a net class parent after materialization panicked. The
  handoff now retains the resolution error and the independent pair
  rules. Slots lost unspecified plating. They now retain both the
  release blocker and the geometry for cutter checks.
- Mask and paste selection followed layer numbers or the first
  available image. Check physical stackup order. A bare outer layer
  under aggregation has an exact empty cover. Missing or ambiguous
  support for an applicable comparison can block coverage. The
  readiness predicate now includes that count. Release also checks
  handoff omissions independently.
- Replayed six keepout scopes in `crates/hypercircuit/tests/autoroute.rs`.
  In `crates/hypercircuit/src/layout.rs`, an explicit empty copper
  selection covers nothing. Validate its polygon and omit the native
  rule to avoid activating HyperDRC's wildcard. Traced the inactive
  obstacle through `crates/hypercircuit/src/routing.rs` and
  `crates/hypercircuit/src/tscircuit_routing.rs`. The native all-feature
  rule had missed component envelopes. It now checks both faces.
- The same inch point with a negative X axis now reaches board space at
  (127/50, 127/25) mm or (100, 200) mil. The mirrored quarter-turn
  fixture in `crates/hypercircuit/src/panel/tests.rs` checks
  (373/25, 873/50) mm and the scaled probe diameter. Traced the exact
  conversion through `crates/hypercircuit/src/coordinates.rs`,
  `crates/hypercircuit/src/fabrication.rs`, `crates/hypercircuit/src/panel.rs`
  and `crates/hypercircuit/src/workflow.rs`. The direct handoff assumes
  millimetres. The workflow supplies the fabrication input unit.
- In `crates/hypercircuit/src/test_intent.rs`, an unresolved sign
  from the sine addition identity perturbed by 10^-700 retains the
  strict refinement request and stage. Zero is invalid. Local failures
  withhold the physical location. Generated scan claims avoid reserved
  authored IDs even when an access uses the full generated spelling.
  Native matching selects the first accepted claim. A location alone
  establishes neither probe clearance nor fault coverage.
- The native slot check silently passed an unresolved cutter comparison.
  A refused anchor comparison counted as excess separation. Preserve
  attributed geometry uncertainty and accept an independent in-range
  anchor unless work has been denied. Reuse the scalar midpoint in
  `crates/hyperdrc/src/kicad.rs` before display projection. Equal
  maximum finite binary64 endpoints previously produced infinity.

Private HTML and JSON with warnings denied show 177/177 named
items in the handoff, 101/101 in Hypercircuit test intent, 57/57 in
coordinates, 139/139 in panel, 59/59 in workflow, 111/111 in routing
and 84/84 and 46/46 in native authoring and test intent respectively.
These counts exclude derived trait members. Inspected rendered handoff,
keepout, probe and coverage contracts. Expanded test bodies have prose
on 83/83 combined Hypercircuit library tests, 56/56 autoroute tests,
27/27 layout library tests and the nine tests in the two reviewed
HyperDRC modules. Many other native tests still lack prose.

On x86_64 Linux with rustc 1.100.0, matching combined dev dependencies,
incremental compilation off and no debuginfo, summed object text grew
from 23,392,114 to 23,405,237 bytes for Hypercircuit and 10,503,801 to
10,506,916 for HyperDRC. Archive sizes grew from 140,320,398 to
140,373,502 and 59,446,350 to 59,457,248 bytes respectively. The claim
ID set uses additional space proportional to the names. These development
measurements establish no shipped size or timing claim.

With drc, interchange and lceda, 218 Hypercircuit tests passed across
the library, autoroute, board boundary receipts, CLI, fabrication,
intent, interchange, layout, materialize, release workflow and workflow.
Layout also passed 27 library and 52 autoroute cases. The native
authoring, test intent, readiness, exact math and KiCad filters passed
42 cases. Workspace formatting, private Cargo docs and focused Clippy
passed. Clippy checked the combined Hypercircuit targets and the native
HyperDRC library and tests. Rustdoc and Clippy denied warnings. Verbose
Cargo logs include third-party warnings. A separate Rust consumer
linked against the local combined libraries matched the public probe
diagnostic and verified the first matching physical claim, a duplicate
requirement and recovery when a located claim came first. This exercised
local artifacts only.

The scope and field suites passed 14 and seven tests respectively.
The repository budget passed. Of 3,254 tracked Rust sources, 281 still
lack an exact ledger reference. Full CI remains waived.

## Hypercircuit stitching spans and SimpleRouteJson (2026-12-15)

Read `crates/hypercircuit/src/stitching.rs`,
`crates/hypercircuit/src/tscircuit_routing.rs` and
`crates/hypercircuit/examples/tscircuit_router_handoff.rs` through
the grid, import, export and replay paths. Revisited conductor admission
in `crates/hypercircuit/src/layout.rs`, adjacent-layer transitions in
`crates/hypercircuit/src/autoroute.rs`, exact displacement recovery and
via restoration in `crates/hypercircuit/src/routing.rs` and land emission
in `crates/hypercircuit/src/materialize.rs`. These last reviews cover the
named paths only. P6, P8, P19, P30 and P35–P37 govern failure and evidence
at these boundaries.

Three new cases in `crates/hypercircuit/tests/stitching.rs` failed
on c498da033. The grid produced vias through absent conductors and
ignored selected copper layers. Apply the same inclusive span check
to authored vias, via styles, stitching and imported vias. The shared
keepout predicate selects a via whenever any of its lands is restricted.
A four-conductor fixture checks span 0 through 2, a restriction on
each layer, a disjoint layer, empty and non-copper scopes and the
surviving land inventory after strict materialization. At radius one
and edge clearance one, distance one rejects and distance two passes.
A missing layer stops before examining a center.

Added nine tests in `crates/hypercircuit/tests/autoroute.rs`. Eight
reproduced failures before the fixes. The ninth checks typed refusal
and its error source. Reused `crates/hypercircuit/tests/support/symbolic.rs`
for the strict sign fixture.

- Binary64 parsing merged 1 with 1.000000000000000001 and deleted
  the connecting wire. Enable serde_json's raw_value feature in
  `crates/hypercircuit/Cargo.toml` and parse the original numeric
  tokens into Hyperreal. Preserve exponent spelling, negative zero and
  trailing zeros in the receipt. A quoted number remains invalid.
- A second via overwrote the preceding exit without checking its
  center or layer. Validate each transition using exact equality.
  Reject ambiguous layer aliases and gaps in a returned span.
- Decimal output could remove positive widths and collapse board
  bounds. Check the emitted values and preserve the serialized number
  spellings. The board of width 0.001 fails at two decimal places and
  succeeds at three. Missing placement patterns now return errors.
  A crossing walk through all four corners now records boxing.
- A diagonal with two rational displacements of 2^-1500 previously
  returned an untyped exhausted length. Use the routing norm recovery
  and compute the angle before projection. The direction is 45 degrees
  even though binary64 cannot carry the legs. The second fixture with
  one leg scaled by pi preserves the original scalar exhaustion and
  identifies the failed segment. A refused width order retains the
  Hyperlimit stage and request separately from a proved zero.
- The example placed a ground line over the signal. Its assertion on
  the three ground segments failed before the detour. The corrected
  example checks every endpoint, appends four routes and validates
  the layout. A separate Rust consumer linked to the local layout
  build retained a 10^-30 displacement, shared endpoint and original
  exponent token through import, then appended the candidate and
  exported six obstacles. Neither check ran an external router.
  Projection still has no guarantee of preserved clearance.

Private HTML and JSON under layout alone and with drc, interchange and
lceda show 123/123 named items in ts-circuit routing, 68/68 in stitching,
471/471 in autoroute and 440/596 in layout, excluding derived members.
The example has 2/2. Inspected rendered import, dimension, via scope and
grid contracts. Expanded bodies carried documentation on 83/83 combined
library tests, 65/65 autoroute, 19/19 stitching, 2/2 curved routing and
the routing corpus test. Layout alone had 27/27 library, 61/61 autoroute
and 1/1 corpus bodies. Counts measure attached documentation separately
from the source reads.

With rustc 1.100.0 on x86_64 Linux, matching combined dev dependencies
including raw_value, incremental compilation off and no debuginfo, the
summed object text in the Hypercircuit rlib grew from 23,405,237 to
23,458,303 bytes. Archive size grew from 140,372,470 to 140,586,104
bytes. These isolate the crate sources and exclude the dependency
feature's own size. Import keeps borrowed raw values and parses each
record list separately. The conductor check now visits intermediate
indices. No timing or shipped size improvement is claimed.

The combined library, autoroute, curved routing, layout, materialize,
release workflow, routing corpus, stitching and workflow targets passed
212 tests. After rebuilding the handoff from the exact layout used for
each metric test, all 65 combined autoroute cases passed again. Layout
alone passed 89 library, autoroute and corpus tests. The example passed.
Workspace formatting, private Cargo docs and Clippy on the combined
targets and example passed. Rustdoc and Clippy denied warnings.
Verbose Cargo builds emitted third-party warnings. The scope and field
suites passed 14 and seven tests. The repository budget passed. The
inventory finds 280 of 3,254 Rust sources without an exact ledger
reference. Full CI remains waived for this session.

## Hypercircuit layout, placement and class resolution (2026-12-15)

Against `67656a57a`, read `crates/hypercircuit/src/layout.rs`,
`crates/hypercircuit/src/placement.rs` and
`crates/hypercircuit/tests/placement.rs`, including the constraint,
score, board, envelope and policy helpers. Checked the relevant paths
in `crates/hypercircuit/src/predicate.rs`,
`crates/hypercircuit/src/authoring.rs`,
`crates/hypercircuit/src/autoroute.rs`,
`crates/hypercircuit/src/routing.rs` and
`crates/hypercircuit/tests/autoroute.rs`. Traced release, mapped
pad centers, named via precedence and class handoff. Recorded public
diagnostic changes in `crates/hypercircuit/CHANGELOG.md` and
`docs/MIGRATIONS.md`. Updated the migration digest in
`docs/research/rustdoc-integration-status.json`.

Retained corrections under P6, P8, P19, P30 and P35–P37, with 13 new
tests across placement and autorouting.

- On 256 KiB native thread stacks, the 256-class cycle and the
  1,024-instance relative chain both aborted before the change.
  Iterate parent paths and resolve from the root back to each leaf.
  Check every class lineage after repairing the cycle and the exact
  accumulated displacement in the placement chain. Reject synthetic
  coordinates downstream of cyclic drivers. Keep the affected authored
  positions and skip checks that would consume a nonexistent origin.
- An unresolved equality gave a false alignment violation and the
  direct pin audit reported an invalid policy. Keep the constraint or
  field, refinement request and last decision stage. A later proved
  mismatch suffices for a conjunction and one equal angle establishes
  membership. The regression also checks inclusive region and distance
  limits, structural refusals through search and unresolved satisfaction
  through release. The search policy's own sign checks still name the
  field without the refinement detail.
- An empty polygon pad panicked. Unordered courtyard vertices allowed
  a smaller body to replace the selected envelope. Reject malformed
  fallback dimensions and stop bounding that component on an undecided
  extremum. The regressions cover all three envelope sources. Disjoint
  angle or side choices used to traverse a grid that could never spend a
  candidate, even reporting an irrelevant grid comparison failure.
  Stop after the original trial when there is no orientation to try.
- Routing emitted a width of one under an inherited minimum of two.
  Emit the larger width for complete rules while preserving declarations.
  Validation admitted an inherited drill of two inside a land of one.
  Check the resolved pair when no named style takes precedence. Keep
  equality admissible here. A separate symbolic fixture checks both
  undecided orders with positive dimensions.

Private HTML and JSON with layout alone and with drc, interchange and
lceda show 609/609 named items in layout, 157/157 in placement, 115/115
in routing, 471/471 in autoroute and 17/17 in predicate, excluding
derived members. Inspected rendered constraint, envelope, resolution
and routing contracts. Expanded test bodies have documentation on
27/27 and 83/83 library tests, 18/18 and 19/19 placement tests, and
65/65 and 69/69 autoroute tests respectively. Two combined library
proptests use generated doc attributes, verified in the expansion.
These counts measure attachment separately from semantic review.

On x86_64 Linux, Xeon E5-2680 v2, rustc 1.100.0, locked combined
dev dependencies, no incremental compilation or debuginfo, summed
object text grew from 23,458,303 to 23,490,611 bytes and rlib size
from 140,586,224 to 140,757,544 bytes. For completed 256-class chains
with every lineage and inherited plane flag checked, allocation requests
fell from 100,518 to 33,967 and requested bytes from 4,350,018 to
2,593,395. A single class went from 10 to 8 requests but from 998 to
1,004 bytes. Returned lineage storage remains quadratic for a chain.
No timing, peak memory or shipped binary improvement is claimed.

Locked Hypercircuit tests passed for layout alone (144 across library,
placement, autoroute, layout, layout module and authoring) and combined
(269 with CLI, interchange, workflow, release workflow, materialization
and stitching added). Clippy denied warnings for both selections and the
default library. Private Cargo docs with combined features and direct
private Rustdoc builds denied warnings. Verbose Cargo logs include
third-party warnings. Workspace formatting, the 14 scope and seven
field tests and the repository budget passed. Of 3,254 Rust paths, 279
still lack an exact ledger reference. Full CI remains waived.

The compact local evidence record on `rustdoc-layout-20261215` in
csgrs-evidence is commit `ceca481c071b65602042041bd46c4dbb2d0d7509`.
Verified its 16 files (46,718 bytes) separately with
`scripts/evidence_archive.py`. Its digest in `docs/evidence-archive.tsv` is
`483c6a0d3f25379ffac0e58d0313b8680e92d7e9596d3711f20769be071c52da`.
The evidence repository was not published.

## Hypercircuit placement transforms and length tuning (2026-12-15)

Against `1f8f74053`, read `crates/hypercircuit/src/route_constraints.rs`
through the length, phase, synthesis, clearance, zone and polygon helpers.
Rechecked the changes and their consumers in `crates/hypercircuit/src/layout.rs`,
`crates/hypercircuit/src/placement.rs`, `crates/hypercircuit/src/autoroute.rs`,
`crates/hypercircuit/tests/placement.rs` and `crates/hypercircuit/tests/autoroute.rs`.
Recorded the diagnostic and phase member changes in
`crates/hypercircuit/CHANGELOG.md` and `docs/MIGRATIONS.md` and refreshed
the latter's review in `docs/research/rustdoc-integration-status.json`.

Retained nine regressions under P6, P8, P19, P30 and P35–P37.

- After a flip or half-turn, search rebuilt a peer at its authored
  orientation. The pad at (8,5) reverted to (10,5) and the valid
  two-unit distance to (6,5) failed. Use the current transform and
  substitute only the trial component. Exercise locked, movable and
  grid trials and check the applied board independently.
- A later symbolic angle or the next grid extent could defeat a
  completed search. Generate orientations on demand, retaining the
  grid prefix for reuse. A separating axis can settle clearance even
  when another axis is unresolved. Preserve the first trial failure
  for a component, including the rule or peer and comparison details,
  or the board query error for a flat box. Search remains greedy.
- The original six-unit route accepted vertical turns in a horizontal
  channel. Keep that routed geometry as a rejection test, including
  uncertainty and retry. Check each generated leg against the same
  net selector and closed-region contact predicate as routing. A
  single forbidden contact rejects a phase group with the failed
  member available for diagnosis. No group replacement survives.
- A leg from (2,4) to (3,4) left the tuning polygon between 17/8
  and 19/8 despite legal ends and midpoint. After excluding proper
  crossings, split at incident polygon vertices and check one exact
  point per open interval of constant membership. Exercise both
  windings and a legal collinear overlap. Scratch storage is linear
  in the vertex count. Insertion and repeated point classification
  can take quadratic work per leg.

Read, documented and ran the following examples with layout alone and
with drc, interchange and lceda. The two runs produced identical stdout
and identical negotiated routing replay HTML and SVG.

- `crates/hypercircuit/examples/advanced_routing.rs` keeps the channel
  and extends the board and route so a later front span can take two
  cycles. Check both vias, the retained back span, length 12 to 16 and
  replay without another change.
- `crates/hypercircuit/examples/phase_tuning.rs` checks exact length
  ten on both nets and zero skew.
- `crates/hypercircuit/examples/layout_module.rs` checks the front and
  mirrored back placements at (6,3) and (19,3).
- `crates/hypercircuit/examples/parameterized_module.rs` checks both
  override sources, conductance 3/4 and zero output voltage.
- `crates/hypercircuit/examples/fluent_design.rs` checks the fixed
  origin and exact five-volt result on replay.

Private HTML and JSON inventories in the two configurations found
174/174 and 178/178 named items documented in route constraints,
611/611 in layout, 169/169 in placement, 471/471 in autoroute, 17/17
in predicate and 16/16 across the examples, excluding derived members.
Inspected the rendered search, orientation, tuning and polygon contracts.
Expanded test bodies have docs on 27/27 and 83/83 library tests,
24/24 and 25/25 placement tests and 68/68 and 72/72 autoroute tests.
Verified the two generated proptest doc attributes separately.

Locked tests passed for layout (153) and the combined features (286)
across the library, placement, layout, layout module, authoring and
autoroute, with CLI, curved outlines, interchange, materialization,
release workflow, stitching and workflow added in the combined run.
Clippy denied warnings for both selections including examples and the
default library. Private Cargo docs and direct Rustdoc denied warnings.
Verbose Cargo test logs include third-party warnings. Workspace
formatting, 14 scope tests, seven field tests and repository budget
passed. Full CI remains waived. Of 3,254 Rust paths, 274 still lack
an exact ledger reference. References alone do not certify coverage.

On x86_64 Linux, Xeon E5-2680 v2, rustc 1.100.0, combined locked dev
builds without incremental compilation or debuginfo, summed object text
grew from 23,490,611 to 23,559,765 bytes and rlib size from 140,757,432
to 141,007,454. The locked two-trial probe required exactly one flip
and checked every returned placement. With 128 literal rotations both
runs went from 1,743 allocation requests and 283,521 bytes to 1,344
and 166,212. With one angle the second call went from 1,351 and
162,562 to 1,344 and 160,116. No timing, peak memory or shipped
binary improvement is claimed.

The local csgrs-evidence branch `rustdoc-tuning-20261215` retains
commit `75eaeff1428218d7aa268cedc5ba30f4ef16b84c`. Verified the
15 files (55,115 bytes) separately with `scripts/evidence_archive.py`.
The digest in `docs/evidence-archive.tsv` is
`58faa0bb73d1be59e330ccb571f843f259bff51ea41f5922e56ee0a459c6f128`.
The evidence repository was not published.

## Hypercircuit ordering, agenda replay and scalar diagnostics (2026-12-15)

Against `fc1dc8454` read `crates/hypercircuit/src/event_simulation.rs`,
`crates/hypercircuit/src/behavior.rs`, `crates/hypercircuit/tests/event_simulation.rs`,
`crates/hypercircuit/tests/behavior.rs` and `crates/hypercircuit/tests/simulation.rs`
in full. Rechecked `crates/hypercircuit/tests/event_interchange.rs`,
`crates/hypercircuit/src/predicate.rs` and the relevant consumers in
`crates/hypercircuit/src/autoroute.rs` and `crates/hypercircuit/src/simulation.rs`.
Reviewed the scalar formatting changes and their surrounding representation
contracts in `crates/hyperreal/src/real/arithmetic/representation.rs` and
`crates/hyperreal/src/computable/node/representation.rs` and the new test in
`crates/hyperreal/tests/real_representations.rs`. The migration guide and
both changelogs record the diagnostic and interchange changes.

### Decisions and witnesses

Retained corrections under P4, P6, P8, P10, P19, P30 and P35–P37.

- Axis sorting moved an inverted pair despite an unresolved comparison.
  Region ordering used Y after an unresolved X. Single and paired visibility
  sorts and queue replay also substituted equality while setting an error
  flag. A fallible stable merge now orders indices before permuting values.
  It stops on refusal and uses two linear index buffers for unordered input.
  This changes the comparison schedule of the affected sorts. No new
  comparison authority is introduced. Tests cover every refusal position on
  repeated-key inputs through length 40, stable ties, original ordering on
  failure and one-neighbor visibility caps.
- A restored agenda accepted an already used next ID, delivery before
  a higher-priority event canceled later, a forged replacement cause
  and a changed bulk tally. Replay checks strict allocation order, text,
  payloads, links, pending keys, clock, phase and removal priority. Each
  skipped event would have to leave later or survive to the snapshot.
  Replay checks both cases against the preceding delivery or final clock.
  Disjoint ranges of schedule records supply the bulk count. Histories
  with bulk calls require those ranges for admission. A bare counter
  cannot reconstruct the original calls. Initial time, intermediate
  clock advances and external claims remain outside the recorded history.
- A reversed public breakpoint schedule returned the later instant.
  Validate the name and full sequence at lookup and report undecided
  order separately. Check a failed merge and replacement followed by a
  successful retry. Keep typed scheduling failures accessible through
  `BehaviorError::source`. Exercise queue selection and task completion.
- A restored stochastic stream accepted changed generator state. Recompute
  each ID, raw word and dyadic value and the final state before exposing
  the stream. Keep the seed-zero word and continued second draw as tests.
  A label remains caller input.
- Reading a floating projection of an unchanged timestamp changed both
  agenda and session fingerprints. Distinct opaque clocks produced the
  same input string. Use the `{:-?}` scalar debug form to retain exact
  recipes without caches, facts or stop flags. Preserve ordinary debug
  snapshots. Verify named and opaque values through nested containers,
  including a signaled operand. The v2 diagnostic uses a corrected
  64-bit multiplier with fixed vectors for both seeds. The separate
  LCEDA identity algorithm is unchanged. The fingerprint is diagnostic,
  version-specific and potentially expensive on shared expression graphs.
- The source-override test supplied no competing scalar. Tests keep that case
  and add a conflicting seven-ampere input. Also check both nonlinear
  residual maxima against the configured tolerances at all four endpoints.

### Qualification and cost

Locked Hypercircuit runs passed with default features (37 tests),
layout (178), drc, interchange, lceda and behavior-async (286), and
the matched three-feature placement and event probe configuration (44).
After correcting the multiplier, reran the library, behavior, event
simulation and simulation targets, plus event interchange where enabled
(38 default, 67 layout, 130 combined). Hyperreal passed seven default representation tests
and 17 representation and payload tests with serde, both primitive
cache features and dispatch tracing. Clippy denied warnings on affected
libraries, tests and the circuit routing and agenda benches. Private
Cargo docs, direct private Rustdoc, workspace formatting, 14 scope
tests, seven field tests and the repository budget passed. Verbose
Cargo logs contain third-party warnings. Full CI remains waived.

Private HTML and JSON inventories excluding derived trait members give
245/245 event items and 45/45 behavior items by default and with layout,
247/247 and 57/57 in the combined build. Predicate has 11/11 by default
and 18/18 with layout. Autoroute has 472/472 when enabled. Hyperreal's
two representation files have 52/52 and 94/94 by default and 62/62
and 113/113 with the tested features. Inspected rendered replay, stream,
mailbox, ordering and scalar debug contracts. Checked expanded tests,
including two generated proptest doc attributes and a documented
expected panic. Of 3,254 Rust paths, 269 still lack an exact ledger
reference. A reference can describe a partial review.

On x86_64 Linux, Xeon E5-2680 v2, rustc 1.100.0, locked combined
dev dependencies without incremental compilation or debuginfo,
summed object text changed from 23,559,765 to 23,492,417 bytes in
Hypercircuit and from 4,239,426 to 4,248,245 in Hyperreal. The
corresponding rlibs changed from 141,007,678 to 141,043,580 bytes
and from 22,072,894 to 22,154,786.

Two runs of the 100,000-event probe checked every pending key against
the expected time, ID and eventual delivery. Replay requested 44,917,242
bytes versus 128,514,602, with the same 316,668 allocations. Trace
admission added one 64-byte allocation. Shuffled 1,024-event replay
went from 3,245 requests and 1,503,858 bytes to 3,247 and 474,442.
Verification of 8,192 draws went from 106,508 requests and 6,176,288
bytes to 73,728 and 3,735,552. All three routing corpus boards retained
their expansion counts (516, 597, 36), complete quality reports and
valid applied layouts. Full debug output for routing and quality
matched byte for byte across revisions. Any-angle routing went from
880,815 requests and 57,417,850 bytes to 880,852 and 57,268,954.
The other two allocation counts and totals were unchanged. These
probes measure requested bytes, without timing or peak memory claims.


The local `csgrs-evidence` branch `rustdoc-agenda-20261215` retains
commit `5a1e3d5edb70c1d28db336cfc2381b6734899cc9`. Verified the
23 files (94,071 bytes) with `scripts/evidence_archive.py`. The digest
in `docs/evidence-archive.tsv` is
`d1f25aec14b3e193e1e6db64ded1d28034a57bd458451c68353cfbd58e2de9d2`.
The evidence repository remains local.

## Hypercircuit transient sessions and step admission (2026-12-15)

Read all of `crates/hypercircuit/src/simulation.rs` and
`crates/hypercircuit/examples/mixed_signal_session.rs` on `2922ea8c8`
and reviewed the changes against the agenda, runtime, model validation
and solver consumers. Rechecked `crates/hypercircuit/src/behavior.rs`,
`crates/hypercircuit/tests/behavior.rs`,
`crates/hypercircuit/examples/diode_transient.rs` and the affected
fixtures and assertions in `crates/hypercircuit/tests/simulation.rs`.
Checked the private helper and tuple field docs, including the count or
minimum-step bound inside `TransientSessionStatus::Bounded`. The
changelog and migration guide describe the caller-visible changes.

### Admission and replay

Retained corrections under P4–P6, P8, P11, P19, P30 and P35–P37.

- Both runtime loops consumed and applied one event beyond the callback
  cap. One loop now checks the cap before each delivery and dispatches
  before selecting the next event. The pending event survives for retry
  or cancellation, even at the stop. Check the exact source, causal link,
  pending and delivered counts, logic state and analog sample count.
  An older mailbox selection keeps its own cause and time. A delayed
  emission still has to pass the live clock.
- A failed final handler left the run certified. Keep the first failed
  dispatch ID and error in the audit and diagnostic fingerprint, and
  block certification even after further progress. Test the original
  agenda error and wrapped solver causes through `Error::source`. The
  summary still trusts its public input. It cannot authenticate effects
  outside the session or prove that a callback met its specification.
- A canceled scope consumed an event without a solve. Cancellation in
  the last callback allowed an immediately certified report. Check the
  active solver scope at entry, endpoint commitment, delivery and return.
  A fresh scope can complete the remaining work or confirm a finished
  delta cycle. Committed effects remain in the history. There is no
  rollback or aggregate bound on callback work, queue growth or memory.
- Clock drift left an accepted decision without a sample. Check clock
  and delivery count, and publish endpoint evidence together. Distinguish
  a running session from an accepted-step stop and unresolved targets
  from proved range violations. Test external delivery at an unchanged
  clock and a new delivery after completion. The mutable agenda remains
  a trusted scheduling interface. Matching counts and clock cannot
  establish that an entire replacement agenda has the same history.
- A one-quarter pause made the next unit proposal invalid. Use the
  solver's own proposal across session steps. Restore fixed spacing and
  floor adaptive proposals at the configured minimum before clipping.
  Check both paths at a one-eighth breakpoint against the exact voltage
  of a unit-current unit capacitor. Compare the complete batch and
  incremental reports. Integration error remains separate from discrete
  residual replay and from nonlinear tolerance acceptance.

### Checks and cost

The locked test runs passed 94 default, 97 behavior-async and 184
interchange, behavior-async and dispatch-trace executions. These include
linear and nonlinear solves, event delivery and AC. The combined build
also exercised authoring, event interchange, dispatch and interchange.
Clippy denied warnings on these targets and the mixed-signal and diode
examples, plus the combined performance atlas. A concurrent intermediate
Clippy build saw the test change while still using the old field type.
Reran the three configurations on the final sources. Verbose Cargo logs
included dependency warnings and unused manifest dependencies in an
intermediate library build. Workspace formatting, private Cargo docs,
14 scope tests, seven field tests and the repository budget passed.
Full workflow verification remains waived.

Private HTML and JSON inventories, excluding derived trait members,
gave 318/318 simulation items by default and 320/320 in both extended
builds. Checked the rendered session, callback, cancellation, progress,
audit and example pages. The example had 7/7 items. The ordinary test
target inventories gave 13/13 simulation and 2/2 behavior items. Checked
expanded test bodies separately, 30 and two by default, 31 and four
with asynchronous behavior. The diode example replayed four samples
and only the first had exact-zero residuals. The mixed-signal example
checked one and three volts, event times, cause, phase and logic level.

Two fresh processes per revision ran the same checked mixed-signal
example through audit construction. The fingerprint stayed
`28104ea32a9194761ce0e2fb62b4829f`. Allocation requests went from 404
to 402 and requested bytes from 58,872 to 57,080. Inline failure storage
grew the session from 1,280 to 1,368 bytes and the audit report from
440 to 520. Retained boxed storage instead, giving 1,296 and 448 bytes
with allocation on failure. On x86_64 Linux, Xeon E5-2680 v2, rustc
1.100.0, behavior-async dev builds without incremental compilation or
debuginfo, summed object text went from 4,892,829 to 4,919,174 bytes,
rlib size from 26,754,752 to 26,933,444 and probe text from 4,758,643
to 4,773,075. These measurements do not establish timing, peak memory
or shipped binary size.

Verified 19 files (61,018 bytes) with `scripts/evidence_archive.py` on
local evidence branch `rustdoc-transient-20261215` at commit
`6068ba484f957c095f72bf466644117b5adb8cad`. The digest recorded in
`docs/evidence-archive.tsv` is
`52493c3a93aa499a570365e544cd520a33d00733d70a56d053520b4f3b01f310`.

## Hypercircuit model, waveform and manual stamp admission (2026-12-15)

Read the entire declarations, validation and assembly surface in
`crates/hypercircuit/src/model.rs` and the complete fixtures in
`crates/hypercircuit/tests/declarative.rs` and
`crates/hypercircuit/tests/authoring.rs`. Rechecked affected paths in
`crates/hypercircuit/src/simulation.rs`,
`crates/hypercircuit/src/mna.rs`, `crates/hypercircuit/src/error.rs`,
`crates/hypercircuit/tests/simulation.rs` and the shared identity in
`crates/hypercircuit/tests/support/symbolic.rs`. Reviewed builder
diagnostics, typed handles, live lookups, connection preflight and
source attribution in `crates/hypercircuit/src/authoring.rs`. This is
partial coverage of the builder. Checked consumers in hierarchy,
nonlinear solving, replay and scalar floor decisions. Updated the crate
changelog, migration instructions and migration review digest.

P6, P8, P11, P19, P30 and P35 apply to exact timing, passive signs,
retained connectivity and the cause exposed by each consumer. On
`cf2b56c0c` eight initial regressions failed. A strict refusal could
become invalid timing, an invalid rail limit or an invalid run policy.
Source lowering omitted the evaluation cause and pulse cycle failure
lost the scalar problem. Removing the live model after obtaining a
handle made both wiring and stimulus attachment panic. Further fixtures
exposed missing error chaining, an undecided reactive coefficient
classified as invalid and a missing nonlinear voltage read as zero.

Structural admission, direct evaluation and breakpoint lookup now share
timing checks. Preserved the distinction between a proved violation,
an undecided comparison and failure of a checked scalar operation. The
pulse floor case exhausts its decision schedule. The symbolic sine
identity exercises strict refusal even though the mathematical value
is zero. Controls cover four waveform families, competing scalar source
values, repaired inputs, linear and diode steps, policy bounds, sessions,
rail and passive signs, declaration locations and unchanged state after
failed edits. Direct nonlinear terminal lookup distinguishes an absent
node from ground and a present zero. The candidate shape guard uses
the existing MNA error. No claim that a public Newton run produced a
malformed candidate.

Named ground passed graph validation but failed manual assembly with
`MissingNet`. Exercised all five stamp families together. The controlled
source draws no input current, the supply imposes four volts and the
output satisfies `5 Vout + 4 = 15 - 1`. Checked two volts, four volts,
zero branch current and accepted residual replay. Missing references in
standalone assembly, conflicting ground markers, a repeated ground name
as a voltage unknown and duplicate pin edits still fail explicitly.
Checked the independence of manual stamps from pin bindings and both
resistor conductances under a shared part definition.

Focused locked tests passed 127 by default, 174 with `layout` and 223
with `interchange,behavior-async,dispatch-trace`. Included library tests,
simulation, behavior, event simulation, MNA and replay shape, nonlinear,
AC, MOSFET, declarative, hierarchy, interface and README. Added authoring
with layout, dispatch and both interchange suites in the combined run.
Focused Clippy with warnings denied passed in all three configurations
including mixed-signal and diode examples and the layout performance
example where applicable. Both default examples ran. The four diode
samples replayed and only the first had exact-zero residuals. Formatting,
diff checks, scope and field regressions and repository budget checks
passed. Full workflow verification remains waived.

Private Cargo documentation passed with warnings denied in the combined
build. Direct private HTML and JSON with Cargo flags gave 342/342 model,
58/58 MNA and 21/21 circuit error items across all three configurations.
Simulation gave 337/337 by default and with layout, 339/339 combined.
Builder coverage reached 435/684 with layout and 440/689 combined.
Excluded derived trait members. Checked rendered ground, pin, timing,
lowering, migration and builder diagnostics and inspected generated
circuit, waveform and stamp serialization fields. Ordinary items in
simulation, declarative and enabled authoring test targets gave 14/14,
2/2 and 3/3 respectively. Expanded test functions had comments on all
38, six and 17 with layout, 39, six and 18 combined, and 38 and six
by default. Checked the new expanded library test in each build.

For P36 and P37, two fresh processes per revision checked 100 iterations
per waveform family of validation, sampling, breakpoint and run policy
checks plus the mixed-signal example through audit construction. Both
revisions requested 19,151 allocations or reallocations and 1,514,661
bytes with session fingerprint `28104ea32a9194761ce0e2fb62b4829f`.
On x86_64 Linux, Xeon E5-2680 v2, rustc 1.100.0, default dev builds
without incremental compilation or debuginfo, `DeviceLoweringIssue`
grew from 48 to 56 bytes. Validation issue and linear step error stayed
at 128 and 48. Summed object text went from 4,844,709 to 4,867,300
bytes, rlib from 26,679,084 to 26,769,276 and probe text from 4,787,371
to 4,814,111. These figures do not establish peak memory, timing or
shipped size.

Verified 25 files (85,407 bytes) with `scripts/evidence_archive.py`
on local evidence branch `rustdoc-waveform-20261215` at
`e3573e67fb573f9bf747df6b604320d37922de01`. The digest recorded in
`docs/evidence-archive.tsv` is
`6269a745d0658adbd0a0fb3709123f764ca94e99481083624504ae1b08bd5f98`.

## AC bias, exact transistor laws and solver admission (2026-12-15)

Read all authored items and fixtures in `crates/hypercircuit/src/ac.rs`,
`crates/hypercircuit/src/mosfet.rs`, `crates/hypercircuit/tests/ac.rs`
and `crates/hypercircuit/tests/mosfet.rs`. This extends the earlier
partial checks of replay shape and example consumers. Rechecked
affected graph, solver, binding and error paths in
`crates/hypercircuit/src/nonlinear.rs`,
`crates/hypercircuit/src/simulation.rs`,
`crates/hypercircuit/src/mna.rs` and `crates/hypercircuit/src/error.rs`.
Checked the shared symbolic fixture, DC and small-signal examples,
piecewise re-exports, graph validation, strict predicates, work receipts
and Hyperreal's structural equality contract.

### Failures and retained changes

P6, P8, P11, P19, P30 and P35 apply to source and device admission,
true-law replay and the transfer of evidence to the next solver. All
13 initial adversarial cases failed at `12a754b15`. Removing diode
history or truncating the public MOSFET candidate caused panics.
MOSFET promotion accepted empty history and a replaced bias candidate.
Keeping the same names while changing the load also passed AC
admission. An omitted positional terminal let a later pin change roles.
Complex replay ignored an existing denial. Separate regressions cover
unresolved graph checks, frequency, passive signs, MOSFET coefficients
and damping, and duplicate standalone transistor IDs. A further direct
phasor division fixture reproduced loss of the scalar error source.

On convergence the solvers retain the accepted state, order, replay
qualification, attempt count, tolerances and equations. AC promotion
compares the public final evidence to this private state, preserving
the distinction between tolerance acceptance and exact-zero replay.
The public history remains editable. Earlier attempts are not
replayed or authenticated by promotion. Numeric agreement of two
edited public candidate copies cannot authorize a different bias.
An iteration-limit report cannot be promoted by changing the status.

A complete biased AC pass checks the current nonlinear laws, terminal
bindings and time-zero linear stamps. The linear equation check is
shared across one immutable sweep. Matching preserves declaration
reordering and uses structural scalar equality. Two algebraically
equivalent descriptions can require a fresh DC solve. Partial reports
may contain stamps and always require inspection of issues. The
two-ohm load fixture rejects the old point and checks four volts and
gain −2 after solving again. Additional controls include a changed DC
drive, a refused waveform sample, changed junction scale, changed gate
binding, modulation at pinch-off, a singular affine proposal, denied
complex work followed by retry and exact scalar error chaining.
The ground-duplication control checks all three issues, including the
second ground marker and the independent unresolved rail.

Explicit work checks cover entry, pivot search, replay and publication
of complex solves. They do not establish a total-work or memory bound
on scalar arithmetic. Empty sweeps still do no validation. Callers
constructing Newton reports with literals must migrate to solver
outputs. Updated the changelog and `docs/MIGRATIONS.md` accordingly.

### Checks and costs

Focused locked tests passed 147 by default, 194 with `layout` and
243 with `interchange,behavior-async,dispatch-trace`. Included library
tests, AC, MOSFET, nonlinear, simulation, behavior, event simulation,
MNA, replay shape, declarative, hierarchy, interface and README. Added
authoring under layout and dispatch trace and both interchange suites
in the combined build. The four combined examples reproduced the RC
response, 9/2 drain bias and 1/2 drain current, gain −1 at both test
frequencies and four replayed diode endpoints, one exactly zero.
Focused Clippy with warnings denied passed across those configurations.
Workspace formatting, diff checks, scope and field regressions and
repository budget checks passed. Full workflow verification is waived.

Combined private Cargo documentation passed with warnings denied.
Direct private HTML and JSON using each build's Cargo arguments gave
200/200 AC, 92/92 MOSFET, 123/123 nonlinear, 58/58 MNA, 23/23 circuit
error and 338/338 simulation items (340/340 combined). Counts exclude
derived trait members. Checked the rendered promotion, tolerance, work,
lookup, law and scalar migration pages. The ordinary test inventories
gave 9/9 AC and 4/4 MOSFET items. Checked expanded top-level test
comments separately, 17 and 10 by default, 18 and 10 with layout,
18 and 11 combined. Checked the expanded phasor and terminal unit tests
and local stamp ordering helper in each configuration.

For P36 and P37, kept the private evidence and replaced the first
map-based version with sorted device slices. Moved intermediate states
and stopped cloning the iteration history at the limit. See
`docs/research/feature-tradeoffs.md` for the before, initial and final
allocation probes and development sizes. The retained MOSFET and diode
fixtures requested 3,412 and 2,961 additional bytes respectively
compared with the baseline. The linear RC probe was unchanged. No
speedup, peak memory or shipped binary claim.

Verified 22 files (193,909 bytes) with `scripts/evidence_archive.py`
on local evidence branch `rustdoc-ac-bias-20261215` at
`e133d946d1bdc01643ee3b502409f3d793d0c485`. The digest recorded in
`docs/evidence-archive.tsv` is
`08855a96e9168494d0cac37364e8aee50e7fec15d0a0171472aea7182221a4b0`.

## Hypercircuit hierarchy, intent and bundle connections (2026-12-15)

Read all authored items in `crates/hypercircuit/src/hierarchy.rs`,
`crates/hypercircuit/src/interface.rs`, `crates/hypercircuit/src/intent.rs`,
`crates/hypercircuit/tests/hierarchy.rs`, `crates/hypercircuit/tests/interface.rs`,
`crates/hypercircuit/tests/intent.rs`, `crates/hypercircuit/tests/coppertrace_erc.rs`
and `crates/hypercircuit/examples/hierarchical_schematic.rs`. Rechecked
the shared net and port passes in `crates/hypercircuit/src/model.rs`,
the scope spelling in `crates/hypercircuit/src/identity.rs` and
`crates/hypercircuit/src/layout_module.rs`, composition in
`crates/hypercircuit/tests/layout_module.rs` and unresolved validation
in `crates/hypercircuit/src/simulation.rs`. Followed root alias resolution
in the ERC supply check. The rest of the ERC implementation remains
a separate review.

### Reproductions and admission

P6, P8, P11, P19, P30 and P35 apply to every local definition, parameter
target, optional or connected boundary, global declaration and authoring
reference. Fourteen focused cases failed against `5d5741818`. Forwarding
to an absent child and binding through a duplicate parent panicked.
Direct checks also reproduced an accidental short, phantom unused
globals, split root aliases, dropped ground, lost scalar uncertainty,
missing cancellation, stale model pins, inconsistent source coordinates
and partial or invalid wiring. Two additional failures exposed a root
stamp capturing a generated component name and an optional boundary
losing its signal shape at a global join.

Retained 22 new tests. Check the full library before flattening. Restrict
global allocation and ground propagation to actual occurrences. Preserve
root and child identity maps and use them for terminals and ERC. Encode
path segments consistently in circuit and layout composition. Check joined
signal types before removing child ports. Preserve unresolved local and
global numerical checks. Bind a bundle only after validating the proposed
and existing ports together. Other unbound child ports remain available
for incremental construction. The whole library still requires validation
after wiring. Caller changes are in `docs/MIGRATIONS.md`.

Cycle detection and expansion use explicit stacks. Checked a 300-edge
chain and a closed cycle on a 256 KiB thread stack. A pre-cancelled
attempt returns the work receipt and a fresh attempt succeeds. Expansion
polls between occurrences. Repeated fanout can still grow exponentially
and retained path length can grow quadratically on a chain. No total
work or heap cap is established. The editor-coordinate checks cannot
verify source contents. Role assignment cannot certify physical behavior.

### Configuration and cost evidence

Focused locked tests passed with 132 default, 186 layout and 239
interchange, behavior-async and dispatch-trace tests, with no skips.
Covered library tests, hierarchy, bundle, intent, ERC, CopperTrace ERC,
declarative, DC and event simulation, MNA, schematic and README.
Layout added composition, project and authoring. Combined added dispatch,
interchange, event interchange, project manifest and CopperTrace examples.
Clippy passed with warnings denied for those targets and the applicable
examples. Workspace format and combined private Cargo docs passed.
The four combined examples ran. The two KiCad files were written under
the temporary directory and the example imported the in-memory strings.
The owner waived the complete CI matrix for this session.

Private HTML and JSON using Cargo arguments and warnings denied gave
133/133 hierarchy, 158/158 interface and 253/253 intent items in all
three configurations, excluding derived trait members. The first pass
caught nine undocumented intent variants even though their payloads
had comments. Checked rendered names, failure causes, private traversal,
span and bundle methods. Test inventories gave 11/11 hierarchy, 6/6
interface, 2/2 intent and 3/3 CopperTrace ERC, plus 7/7 layout module
when enabled. The schematic example gave 3/3. Separately checked
expanded top-level test comments for 22 hierarchy tests (23 combined),
11 interface, five intent, three CopperTrace ERC and three layout module
(four combined). Reviewed generated serialization fields and missing
and duplicate field handling on subcircuit instances, bundle libraries
and intent. Omitted parameter overrides still default to an empty list.

P36 and P37 measurements are in `docs/research/feature-tradeoffs.md`.
The same four completed default fixtures requested fewer allocation
bytes while the report, library and development probe grew. No runtime,
peak memory or shipped binary conclusion.

Verified 22 files (92,687 bytes) on local evidence branch
`rustdoc-hierarchy-20261215` at `78e46e45e7e79589e38c6d6c74327259e1fd0272`.
The digest in `docs/evidence-archive.tsv` is
`a0a57d3cae8b233c5e3bae04ce2f23a012d7de2a06b53c8fff048f7bfee4f69c`.

## Hypercircuit electrical admission and release (2026-12-15)

Read all of `crates/hypercircuit/src/lib.rs`, `crates/hypercircuit/src/erc.rs`,
`crates/hypercircuit/tests/erc.rs` and
`crates/hypercircuit/tests/coppertrace_examples.rs`. Rechecked
`crates/hypercircuit/src/intent.rs`, `crates/hypercircuit/src/workflow.rs`
and `crates/hypercircuit/tests/coppertrace_erc.rs`. Followed the affected
assembly input checks in `crates/hypercircuit/src/assembly.rs`, local
endpoint projection in `crates/hypercircuit/src/drc.rs`, check and BOM
commands in `crates/hypercircuit/src/bin/hypercircuit.rs` and their
regressions in `crates/hypercircuit/tests/cli.rs` and
`crates/hypercircuit/tests/workflow.rs`. The last set covers the changes
and their consumers. The root export review does not replace line review
of every exported definition.

### Reproductions and admission

P6, P8, P11, P19, P30 and P35 cover flat graphs with incomplete model
or pin evidence, repeated definitions, named supplies, required role
bindings and release of native documents. Fourteen library regressions
failed on `68d8f647a`. A graph could lose validation errors and pass an
ignoring rule deck. A ground port could excuse a power input even on a
signal. Different regulator subjects and occurrences could collapse into
one source, an unused definition could contribute one, and pin bindings
could evade type and source checks. The CLI checks with and without
a PCB both returned success on the same unsourced VCC. Two
further failures showed that a removed ground port lost its obligation
and that a child could ground a declared supply. A physical handoff with
local and foreign VCC terminals assigned a local net name to the foreign
binding on the original revision.

Retained 23 additional tests. Local validation and unexpanded children
block regardless of severity overrides. The hierarchy check validates
once through elaboration and reuses the resulting flat graph. Count
physical sources first, then regulator contracts only in their absence.
Check each terminal against the actual connected net. Preserve the
assignment subject, occurrence path and selected net through native
replay. A role cannot satisfy the generic power-input pin check.
Current-sense checks inspect declared dimensions on resolved evidence.
They cannot certify part performance, numeric ratings or analog behavior.

Native release combines both electrical reports. A root-only board
still cannot place unexpanded children. Use the composed project for
physical modules. Assembly conversion retains the first failing stage
and its full diagnostics. The earlier optional constructor remains
available. See `docs/MIGRATIONS.md` and `crates/hypercircuit/CHANGELOG.md`.
P36 and P37 samples in `docs/research/feature-tradeoffs.md` show higher
local allocation requests, lower requests in three hierarchy fixtures
and larger development artifacts. No runtime, peak memory or shipped
size claim. Expansion has no total work or heap limit.

### Configuration and documentation evidence

Focused locked runs passed 108 default, 146 layout, 189 interchange
with behavior-async and dispatch-trace, and 253 with drc added. Covered
library, ERC, CopperTrace ERC, hierarchy, intent, interface, README and
simulation. Layout added project and layout module. Interchange added
native replay, CopperTrace examples and dispatch counts. DRC added
binary, CLI, workflow and manufacturing release. After tightening the
source and net assertions, repeated all four CopperTrace targets
(17, 17, 18, 18) and the expanded 12-test workflow including the new
foreign terminal case. No failed or ignored tests in these runs.
Clippy passed with warnings denied on those targets and separately
with drc alone. Workspace formatting and the default and all-features
crate doctest passed. The owner waived the full CI matrix.

The first default inventory found 314 named re-exports with no attached
prose. Documented the groups and checked all exposed paths with
`scripts/test-hypercircuit-rustdoc.py`. The four configurations and all
features gave 314, 585, 656, 760 and 773 names. Checked the inlined
external scalar, local target descriptions and rendered root entries.
Disposable copies with a missing summary, missing target description
or missing rendered entry each failed the check.

Private HTML and JSON with warnings denied gave 138/138 ERC and 257/257
intent items in each inventory. All features gave 775/775 root, 168/168
assembly, 174/174 DRC and 62/62 workflow items, excluding derived trait
members. Inspected rendered source evidence, admission, report fields
and private occurrence resolution. Checked generated serialization
implementations for subcircuit instances, bundle libraries and intent.
Test inventories gave 4/4 ERC, 6/6 CopperTrace ERC and 7/7 CopperTrace
example items. Separately checked expanded test comments on 7 default
ERC tests (8 with layout), 17 CopperTrace tests (18 with interchange)
and three example tests. The revised workflow gave 9/9 inventory items
and 12/12 expanded tests.

### Outstanding library documentation

The wider all-feature private inventory found 8,767 of 10,163 named
items documented across 58 source paths after excluding derived trait
members. The 1,396 remaining gaps include 842 fields and 474 functions.
File references elsewhere in this ledger can cover particular fixes or
previous reviews. They do not establish a clean inventory. Retained each
source location in the archive's `allinventory`. Recheck each group
against the implementation and consumers.

| Source under `crates/hypercircuit/src` | Missing | Source | Missing |
| --- | ---: | --- | ---: |
| `authoring.rs` | 249 | `kicad_schematic.rs` | 152 |
| `schematic.rs` | 136 | `materialize.rs` | 129 |
| `edit.rs` | 123 | `lceda.rs` | 115 |
| `interchange.rs` | 81 | `kicad_import.rs` | 75 |
| `preview.rs` | 71 | `kicad_library.rs` | 70 |
| `kicad.rs` | 68 | `fabrication.rs` | 51 |
| `layout_module.rs` | 47 | `schematic_auto.rs` | 22 |
| `legacy_csgrs.rs` | 7 | | |

Verified 46 files (243,126 bytes) on local evidence branch
`rustdoc-erc-20261215` at `293c66d05fd05b00345966c9978690dfbfdfd212`.
The digest recorded in `docs/evidence-archive.tsv` is
`92d80a614e6ac229f46f1604d13d7b0e388e59f0655d1b6179bbce5ef7c8bd7f`.

## Hypercircuit native replay and editor evidence (2026-12-15)

Read `crates/hypercircuit/src/interchange.rs`,
`crates/hypercircuit/src/interchange/json.rs` and
`crates/hypercircuit/tests/edit.rs` throughout. Rechecked the affected
fixtures and tests in `crates/hypercircuit/tests/interchange.rs` and
the guard in `scripts/test-hypercircuit-rustdoc.py`. Reviewed the batch,
placement, error chain, history and migration paths in
`crates/hypercircuit/src/edit.rs`. The remaining edit arms and helpers
still need line review. Traced the affected consumers and constructors
in `crates/hypercircuit/src/layout.rs`,
`crates/hypercircuit/src/layout/board_boundary.rs`,
`crates/hypercircuit/src/simulation.rs`,
`crates/hypercircuit/src/event_simulation.rs`,
`crates/hypercircuit/src/schematic.rs`,
`crates/hypercircuit/src/manufacturing_release.rs`,
`crates/hypercircuit/src/bin/hypercircuit.rs`,
`crates/hyperpath/src/arc.rs` and `crates/hyperpath/src/segment.rs`.

### Reproductions and retained behavior

All 14 native and three editor regression witnesses failed against
`31c124ba4`. Keep the original reproducers in the evidence archive and
the strengthened typed assertions in the regular suites (P6, P8, P11,
P19, P30 and P35).

- Both checked JSON loaders reject duplicate decoded keys before
  migration. Exact points and the shared board and route segment codec
  reject foreign fields. Strict reconstruction checks line and arc
  definitions. A qualified route arc previously lost its
  qualification on write. Checked saving now reports the segment and its
  three construction receipts for routes, cutouts and the exterior. A positive control covers both
  sweeps, both policies, exact cubic controls, joins, stable bytes and
  rejection of an inconsistent radius.
- Legacy drawings retain unit identity, dimensions and pins across
  forward and inverse edits. The width sequence 10, 7, 10 survives undo,
  save, reload and redo. Only schematic edit payloads undergo promotion.
  Malformed symbols fail decoding and mixed drawing selectors and model
  declarations fail explicitly. A history upgrade uses current instance
  models and cannot infer missing historical models.
- Retain nested document failures, offending circuit IDs, indexed event
  issues and scheduling failures. The transient check shares the solver's
  strict decision sequence. Keep unresolved placement comparisons
  separate from proved conflicts and return the placement findings.
  Clearing pending checks for a removed board prevents a panic and
  preserves undo and redo.

Checked interchange still buffers the tree without a total work or
memory bound. Direct Serde decoding bypasses semantic validation.
Scalar and geometric constructor failures during decoding still cross
the public boundary as `Json(String)`. Follow that remaining P30 gap
and the cost of copying migrated drawings into retained layouts.

### Focused verification and remaining coverage

Default, interchange and all-feature runs passed 44, 281 and 413 tests
respectively, with overlapping targets. Both interchange configurations
also passed their doctests, private Cargo docs with warnings denied and
the final 33-test interchange rerun. Focused Clippy with warnings denied
and workspace formatting passed. The owner waived the full workflow matrix.

Private Rustdoc JSON and HTML checked 314, 653 and 773 root re-exports
respectively. For both native configurations the two interchange files
covered 157/157 and 16/16 items. Editor and interchange test files covered
13/13 and 3/3 emitted items plus 39/39 and 33/33 expanded test functions.
Inspected generated Serde implementations for the document, history,
point and segment. Checked rendered private descriptions and confirmed
that removing `visit_map` documentation in a copy fails the guard.

All-feature inventory covered 8,889 of 10,182 items in 59 library files
excluding derived trait members. Of 1,293 gaps in 14 files, 101 are in
`edit.rs`. The archived inventory gives locations. These totals measure
emitted documentation separately from reading and exclude other targets.

Six before and after fixtures agreed on every recorded dispatch row.
The mixed span regression pins 48 strict structural sign queries and
zero approximation events. See [the tradeoff entry](feature-tradeoffs.md)
for the allocation and size samples and [migrations](../MIGRATIONS.md)
for the public error changes. No shipped performance claim follows.

Verified 33 files (290,222 bytes) on local evidence branch
`rustdoc-interchange-20261215` at `13ed7cc853f49d13299166eed3fed9f2bd504920`.
The digest recorded in `docs/evidence-archive.tsv` is
`ccc2dc64b834cfe1b758fa49716b759a41a1dba462652f5cb779ab4f50f155f6`.

## Hypercircuit reversible edits and revision evidence (2026-12-15)

Read `crates/hypercircuit/src/edit.rs` throughout, including the
identity, address, application and inverse arms, and all of
`crates/hypercircuit/src/edit/replay.rs`. Rechecked
`crates/hypercircuit/examples/semantic_edit.rs` and the changed cases in
`crates/hypercircuit/tests/edit.rs`. Traced the shared validation and
relative driver paths in `crates/hypercircuit/src/layout.rs` and the
legacy drawing round trip in `crates/hypercircuit/tests/interchange.rs`.
Extended `scripts/test-hypercircuit-rustdoc.py` to enforce coverage of
the editor files and named public paths under interchange.

### Reproductions and retained behavior

Nine regressions failed against `5b28b8e22`. A relabeled centerline
write allowed an earlier route width to overwrite the committed one.
Both readers now check contiguous nonempty writes, the retained original
commit at its revision, inverse address order and direction, and the
latest operation against the corresponding stack tips. Version-one
migration initializes the retained base before validation. A control
exercises duplicate batch names and repeated writes through compaction,
branching, reload and further stale edits (P6, P19, P30, P35).

Checking these relationships cannot authenticate historical values or
recover edited objects from an abandoned redo branch. An explicit index
selects a gap in the candidate at replay time. Address conflicts alone
do not establish commutativity of arbitrary ordered list operations.

A whole PCB attachment previously bypassed fixed placement agreement.
Changing a relative anchor could leave direct or transitive dependents
at inconsistent authored positions. Check all placements on attachment
and append affected descendants to the original comparison order for
placement edits. The batch must supply the actual moves. Regressions
check rejection without mutation, successful joint motion, independent
rebasing and subsequent undo and redo (P8, P11, P19).

### Verification and remaining work

Focused interchange and all-feature runs passed 201 and 270 tests
respectively, including all 49 editor tests. Both builds passed Clippy,
private Cargo Rustdoc with warnings denied and one doctest each.
Workspace formatting passed. The owner waived the full workflow matrix.
Six development probes retained the same completed outcomes. Checking
board attachment and direct history decoding increased work in two
fixtures. See [tradeoffs](feature-tradeoffs.md) and
[migrations](../MIGRATIONS.md).

Private JSON and HTML checked 653 and 773 root re-exports respectively.
Both builds documented 627/627 editor and 16/16 replay items, 14/14
emitted editor test items, 49/49 expanded tests and 2/2 example items.
Reviewed generated field order and decoding of the stored history and
the validation call in direct deserialization. A remote derive generated
an undocumented method. The explicit reader replaces it. Removing
`paired` documentation in a copy failed the guard. All-feature coverage
is 9,007/10,199 across 60 library files excluding derived trait members.
The remaining 1,192 gaps span 13 files. These counts measure emitted
items separately from source review.

The example applied width 3/2, undid it, persisted and redid it at
revision three. Reimport and repeat preserved the width, endpoints and
directed corner cycle. KiCad edge emission rotated the starting corner.
A missing route, zero denominator and zero width each refused output.
Following the route parser and contour stitcher in
`crates/hypercircuit/src/kicad_import.rs` exposed a separate open issue.
Adding one disconnected line to the rectangle from
`crates/hypercircuit/tests/curved_outline.rs` produced four extra numeric
fields but unchanged layout and omissions. Retain `outline.rs` for the
importer audit. Reject or explicitly account for discarded contour chains.

Verified 38 files (247,849 bytes) on local evidence branch
`rustdoc-editor-20261215` at `bf4ff5b049b435427ffe597a6742c56806194df9`.
The digest recorded in `docs/evidence-archive.tsv` is
`2817595d45a7fee81fd3858da6d1f02149df12308950561ef155e28f2223cd21`.

## Hypercircuit KiCad board import and curved perimeters (2026-12-15)

Read all of `crates/hypercircuit/src/kicad_import.rs` including numeric
and omission records, layers, board and footprint graphics, models, pads,
copper, companion rules, validation and the internal test. Traced endpoint
and sweep handling through `crates/hyperpath/src/segment.rs`,
`crates/hyperpath/src/arc.rs` and
`crates/hypercircuit/src/layout/board_boundary.rs`. Checked affected cases
in `crates/hypercircuit/tests/curved_outline.rs`, the project fixture in
`crates/hypercircuit/tests/layout.rs`, the native comparison in
`crates/hypercircuit/tests/easyduino.rs` and the public importer paths in
`crates/hypercircuit/src/lib.rs`. The layout gate in
`scripts/test-hypercircuit-rustdoc.py` now requires all five importer
exports and item documentation throughout the file.

### Failure evidence and contract

At `8e4019a6c`, a disconnected line beside a valid rectangle added
four numeric records without changing layout or omissions. Two
semicircles with a square cutout exchanged material and hole roles.
An empty footprint library name panicked. All three initial tests
failed. Retained five tests cover those failures and related cases.

For P6, P8, P17–P20 and P30, every supported loose line and arc must
participate in a closed chain. Reject an open end, extra neighbours at
a junction including the closing vertex, collapsed lines, collinear
arcs and two-line retraces. Tests check the typed error and exact board
or footprint source location, including a reversed continuation. Empty
explicit references and library names fail parsing. Distinguish an
undecided thickness sign from nonpositive thickness and retain both
validation issue lists. See `docs/MIGRATIONS.md`.

For one exterior with strictly interior holes, the smallest X is on the
exterior. Each line attains its minimum at an endpoint. On a circular
arc the only additional candidate is the western pole when it belongs
to the selected sweep. Check that incidence with Hyperpath. Tests check
a circle with collinear anchors, including center, radius, traversal and
hole corners, and a short arc whose full circle would reverse the result.
Keep the earlier stable anchor order for cutouts. Import alone does
not certify simple loops, nesting or disjointness. Unsupported primitives
can still be omissions. The edge search remains quadratic.

### Focused verification

Passed 67 layout, 201 interchange and 273 all-feature test executions
plus the pinned Easyduino comparison of all six source projects, native
documents and serialization hashes. Reran all ten interchange outline
tests after strengthening diagnostics. Passed scoped Clippy with warnings
denied, private documentation in all three configurations, interchange
and all-feature doctests and workspace formatting. External dependencies emitted warnings in
verbose test logs. The session waiver
excludes full workflow verification. The `semantic_edit` example
refused the open board without output. On the valid board it preserved
the edited width through undo, redo and a second export. The starting
corner rotated on replay.

Private JSON and HTML verified all 146 importer items in each build.
Checked 585, 653 and 773 root exports respectively. Deleting the
private exterior helper's description in a scratch inventory failed the
gate. Inspected rendered public and private items, the expanded numeric
unit test and 10 and 13 expanded outline tests. Excluding generated trait
members, the all-feature library inventory has 9,092 documented items
of 10,209 across 60 source files. The remaining 1,117 gaps span 12 files.
These counts do not measure whole-repository review progress.

Four development probes compared the same completed cases. Only
the short sweep changed dispatch rows, from 670 to 710 events.
See `docs/research/feature-tradeoffs.md` for allocations and sizes.

### Open importer issues

A separate retained `project.rs` probe found `0.1234567890123456789010`
in project JSON became `0.12345678901234568` in both the audit input
and the resulting width. An escaped duplicate width key silently won.
Check the exact JSON boundary, conflicting rule assignments, duplicate
net codes and layer names, repeated pin bindings, generated name
collisions, drill offsets, substituted pad shapes and omitted zone
polygons. These are outside the board contour repair.

Verified 46 files (281,612 bytes) on local evidence branch
`rustdoc-kicad-20261215` at `ea850dc934cf91053090bb4e4889038b99b6ff66`.
The digest recorded in `docs/evidence-archive.tsv` is
`d7be78e1dc232f5e4b6f7ca528cb3e3b42060bbee99221d364144313440af74a`.

## KiCad decimal interchange and project rules (2026-12-15)

Read `crates/hypercircuit/src/kicad.rs` throughout, including emission
of stackup, board, pad, via, zone, drawing and companion records.
Rechecked dimension and rule handling in
`crates/hypercircuit/src/kicad_import.rs`. Moved the unique-key reader
from `crates/hypercircuit/src/interchange/json.rs` to
`crates/hypercircuit/src/json.rs` and reviewed the entire reader. Traced
its use in `crates/hypercircuit/src/interchange.rs`,
`crates/hypercircuit/src/edit.rs` and `crates/hypercircuit/src/lib.rs`.
Checked the layout gate in `crates/hypercircuit/Cargo.toml`, the KiCad
cases in `crates/hypercircuit/tests/layout.rs` and the file consumer
`crates/hypercircuit/examples/kicad_roundtrip.rs`.
Read `crates/hyperreal/src/real/arithmetic/decimal.rs`,
`crates/hyperreal/src/real/arithmetic/scientific.rs` and
`crates/hyperreal/tests/checked_decimal.rs` in full. Scope here follows
P1, P6, P9, P30 and P35–P37.

### Reproductions and retained changes

On `79eadfca7`, the original project probe changed
`0.1234567890123456789010` to `0.12345678901234568` and accepted
a repeated key spelled with a Unicode escape. Four integration cases
failed on that revision. In addition to those two failures, export
changed an exact rational to `0.1234567890123456773699` at 22 places
and a generated rule for another net overwrote a quarter-millimetre
clearance with one millimetre.

Net settings versions 3 through 5 now reserve the four supported
dimension tokens for exact parsing. Raw JSON strings keep their
quotes and cannot masquerade as numbers. The reader follows the
class path so a net named `track_width` still resolves normally.
The writer preserves projected tokens in project JSON. A rule with
a different net set from a populated class produces an omission and
cannot override its bounds. A reordered equal set remains applicable.
Six layout tests cover these cases, request exhaustion and retry.

`Real::try_fixed_decimal` uses the checked enclosure search with a
constant number of digits after the decimal point. Direct rational
rounding uses integer quotient and remainder. When a scale, operand
or product exceeds `u128`, rounding uses arbitrary-precision division.
Comparing a word remainder with its complement avoids overflow and
resolves exact halves by quotient parity. Three permanent scalar tests
exercise carries, large parts, tiny inputs, computable enclosures,
aborts and retries. A separate Python Fraction oracle agreed on
7,605 exact inputs. The KiCad writer uses a refinement floor of
`-4096` and returns the scalar error on refusal. This does not bound
total work or certify topology after decimal rounding.

### Focused evidence

Passed 30 Hyperreal cases in each of default and all-feature builds,
and 77 layout, 201 interchange and 281 all-feature Hypercircuit test
executions. All six Easyduino imports retained native fixture equality
and serialized digests. The file consumer produced identical project
and custom rule bytes on second export and refused an escaped duplicate
without creating files. Scoped Clippy, private docs, selected doctests
and workspace formatting passed. Verbose Cargo builds also displayed
third-party warnings. The owner's full workflow waiver remains in effect.

`scripts/test-hypercircuit-rustdoc.py` now requires the shared reader,
importer, exporter and all twelve KiCad board paths under layout.
Checked 585, 653 and 773 root exports, all 135 writer and 146 importer
items, and 17 shared JSON items under layout or 18 with interchange.
A scratch deletion of the project number helper's description failed
the gate. Inspected rendered private pages, both generated project
serializers, the numeric unit test, 25 expanded layout tests and the
round-trip example. Hyperreal private inventory covered all 8 decimal
and 11 scientific items outside derived members. The all-feature
Hypercircuit library inventory now covers 9,174 of 10,223 items outside
derived members, with 1,049 gaps in 11 source files. These measurements
are separate from whole-file review.

The first rounding implementation added allocations on small boards.
The retained word path reduced requests on all four completed probes.
Development object text and probe text grew. See
`docs/research/feature-tradeoffs.md` for allocations, dispatch and sizes.

### Open findings

A separate `nets.rs` probe on the retained build showed that reversing
duplicate code declarations changes the net assigned to a segment.
A conflicting code and name selected the code. Two pads for the same
logical pin on different nets kept only the first binding. Check these
against valid unconnected pads and KiCad name-only references. Also
trace the writer's slot saturation above 32 conductors, the front copper
fallback for missing indices, unreported class intent when no rule is
emitted, and validation and arc midpoint failure detail. These cases
remain outside the decimal and companion repair.

Verified 56 files (343,600 bytes) on local evidence branch
`rustdoc-project-20261215` at `b5ebe23f0d61fadc26ae0f772034a4228eb1ba4f`.
The digest recorded in `docs/evidence-archive.tsv` is
`04ca461377dfb05952943e4cf0ba825eeef03333443cfef7bda7279868535af6`.

## KiCad net, pad and symbol identity (2026-12-15)

Read `crates/hypercircuit/src/kicad_library.rs` throughout, from options,
inheritance and unit assembly through pin kinds, nominal extents, artwork,
drills, model transforms and validation. Rechecked all of
`crates/hypercircuit/src/sexp.rs` and `crates/hypercircuit/tests/kicad_library.rs`.
Followed connections in `crates/hypercircuit/src/kicad_import.rs` and
`crates/hypercircuit/src/kicad.rs` through the pad mappings and validation
in `crates/hypercircuit/src/layout.rs`, the cases in
`crates/hypercircuit/tests/layout.rs` and both file consumers
`crates/hypercircuit/examples/kicad_roundtrip.rs` and
`crates/hypercircuit/examples/kicad_library_import.rs`. The shared syntax
also feeds `crates/hypercircuit/src/kicad_schematic.rs`.
Scope follows P6, P19, P30 and P35–P37.

### Failure evidence and retained behavior

The original probe on `5c6ca7db9` selected different route nets when
two declarations were reversed. A contradictory name was ignored and
only the first pad determined the net on a repeated pin. All nine
original board regressions failed on that source. Quoted numeric names
selected codes or disappeared, shared physical pads became separate
pins on export and an existing `1#2` could collide with a generated
identifier. The same collision and duplicate top-level symbol overwrite
failed two standalone library tests.

The board reader indexes codes and names before resolving features.
A positive code and name must agree in both directions, including
inline pairs. Quoted numbers remain names. Zero is unconnected.
Unresolved codes on retained features, conflicting zone labels and
inconsistent bindings on a shared pin now fail explicitly. Mapped
pads export under their logical numbers. A distinct physical identity
is reported. Ambiguous projection fails before publication. Board
and library readers share the collision check, and the library reader
rejects repeated top-level names. See `docs/MIGRATIONS.md`.

The shared reader constructs lists as it scans the source. A separate
enumeration compared every input of length zero through six over eight
characters including quotes, delimiters, whitespace, escapes and Unicode.
All 299,593 acceptance decisions and 67,102 accepted decoded forests
agreed. On 19,504 multiply malformed inputs the earlier unmatched close
now takes precedence over a later unterminated quote. This comparison
deliberately checks the decoded values and tree, with separate regressions
for bare codes and quoted names. Downstream traversal, cloning and drop
can still recurse. There is no import-wide resource bound.

### Focused evidence

The retained suite adds 11 board tests, two syntax tests and two
library tests. Default, layout, interchange and all-feature runs passed
16, 90, 216 and 296 selected test executions. Both installed KiCad
library pairs were present. The six pinned Easyduino projects retained
native fixture equality and serialized digests. The file examples
replayed a shared pin twice, produced a portable part and refused a
net conflict and duplicate symbol without creating output. Scoped
Clippy, private docs, selected doctests, workspace formatting, audit
scripts and repository budget checks passed. Full workflows remain
waived by the owner.

`scripts/test-hypercircuit-rustdoc.py` now checks the shared parser and
the standalone library reader including its five public paths. Verified
314, 585, 653 and 773 root exports across the four builds. Private
inventories covered 17 parser items by default, 18 with layout, 143
writer and 156 board reader items and all 123 standalone reader items.
Removing individual descriptions for `parse_many`, `net_parts` and
`DuplicateSymbol` failed the gate in scratch JSON. Checked rendered
pages, expanded parser and board unit tests, 36 layout and five library
test functions and both examples. The all-feature library count is
9,258 of 10,237 items outside derived members. The remaining 979 gaps
span ten sources. Item counts remain separate from whole-file review.

The completed development probes kept identical dispatch rows on
all four fixtures (404, 1,463, 1,576 and 927 events). Direct parsing reduced allocation requests and
requested bytes on each import probe. Export requested 32 more bytes
and probe text grew. See `docs/research/feature-tradeoffs.md`.

### Open findings

The archived `next.py` probe on this build assigned slot 30 twice for
33 conductors and emitted a pad on unknown index 7 as front copper.
A class without an emitted rule lost its signal-integrity notice.
A strict undecided library fallback and proven zero both returned
`InvalidOptions`. The library mask `F&B.Cu` included the configured
inner layer. Recheck these at their owning layers. Also follow missing
or ambiguous symbol unit and property records, repeated pin kinds,
text rotation truncation, unnumbered pad placeholders, drill offsets,
nominal extents, malformed optional fields and typed validation through
portable part construction. The importer's checks establish reference
consistency within this subset. Physical copper connectivity needs a separate check.

Verified 55 files (386,873 bytes) on local evidence branch
`rustdoc-nets-20261215` at `2889026728e59c6bc2e9baf7bfc10caca04d3413`.
The digest in `docs/evidence-archive.tsv` is
`5085c513800e57f4ca2b8cdf0fca0a2bbca0c89e40c17be46978742043662584`.

## KiCad copper selection and export diagnostics (2026-12-15)

Rechecked the writer and board and library readers in
`crates/hypercircuit/src/kicad.rs`, `crates/hypercircuit/src/kicad_import.rs`
and `crates/hypercircuit/src/kicad_library.rs`. Followed layer tables,
routing indices, stackup names, pad and artwork references, sidecars,
option comparisons and portable part errors through
`crates/hypercircuit/tests/layout.rs` and
`crates/hypercircuit/tests/kicad_library.rs`. Read the loader and inline
fixtures in `crates/hyperdrc/src/kicad.rs` and the three test modules
`crates/hyperdrc/src/kicad/native_circle_tests.rs`,
`crates/hyperdrc/src/kicad/rectangle_tests.rs` and
`crates/hyperdrc/src/kicad/pad_primitive_tests.rs`. Traced graphics and pad
calls into the child modules. Separate work remains on those implementation
files. Scope follows P6, P19, P30 and P35–P37.

### Failure evidence and changes

Reproduced all five findings from the preceding entry on `32db95a52`.
The writer reused slot 30 for a 33rd conductor, projected a missing pad
index to front copper and omitted signal-integrity policy without a
custom rule. The library reader assigned an inner land to `F&B.Cu`
and gave the same error for undecided and proven zero stroke widths.
Eight board and two library cases failed before repair. Two independent
HyperDRC tests found a literal `*In.Cu` layer and six lands from three
overlapping selectors. Keep the original probes alongside the thirteen
new tests, including the missing-pin error chain.

The [KiCad layer vocabulary](https://dev-docs.kicad.org/en/file-formats/sexpr-intro/index.html)
and [selector definitions](https://docs.kicad.org/doxygen/pcb__io__kicad__sexpr__parser_8cpp_source.html)
guide the review format. A single writer table assigns up to 32 conductors
by physical order and reports canonical renamings. Unknown routing
indices on exported pads and artwork fail. A drill retains the selected
lands. The reader checks distinct copper slots and names independently
of stack order. Readers distinguish all, inner and outer masks.
HyperDRC deduplicates by first occurrence. Its fallback when the
declarations are absent remains specific to that loader.

Both review sidecars use one resolved class list. All classes report
inherited, via-style and signal-integrity losses before rule filtering.
Circuit and layout failures preserve issue lists. Strict library
comparisons report field, need and stage, and the package error survives
portable part validation. See [migrations](../MIGRATIONS.md).

### Focused evidence

The layout, interchange and all-feature selections passed 98, 227 and
307 checks respectively. A separate test matched all six pinned
Easyduino imports. KiCad CLI 9.0.2 read the four- and 32-conductor
outputs. Both reimported with the selected outer lands. Four Gerber
plots confirmed a front and back pad flash with neither inner layer
flashed. Export rejected 33 before writing. DRC reported a dangling
track and clipped reference on each synthetic board. These probes
exercise file consumption and layer identity only.

Private inventories counted 153 writer, 156 board reader and 131 library
reader items. The three gates checked 585, 653 and 773 root re-exports.
Three individual missing descriptions in scratch JSON each failed the
gate. Checked rendered HTML and expanded tests including 44 layout and
eight library cases. The Hypercircuit all-feature source inventory
counts 9,276 of 10,255 items outside derived members, leaving 979
gaps. HyperDRC test-configuration Rustdoc counted 36 loader items and
two per test file. Expansion checked all 46 test functions across
these files separately. Focused strict Clippy and private docs passed
in both crates. Hypercircuit doctests passed in both affected builds.
The owner waived full CI for this session.

All four matched Hypercircuit development probes retained identical
dispatch rows (404, 1,463, 1,576 and 927 events). Requested bytes
declined in each and the standalone probe's linked text grew 23,040
bytes. See [feature tradeoffs](feature-tradeoffs.md).

### Open findings

The 50 focused HyperDRC loader tests passed. The broad debug baseline
passed 80 checks before interruption after 505 CPU seconds on the
complex project test. The release KiCad selection passed 82 checks
and failed the unchanged 120-second smoke assertion at 149.649389443
worker seconds. The same release fixture on `32db95a52` took 147.614127513
worker seconds. Both boards completed on both revisions with 12 and 201
active findings respectively and no waivers. Compared the
old and new expansion functions directly on 20,515 CPArti and 10,312
HVP109A layer expressions. All ordered selections agreed. Profile the
layer sanity and minimum neck checks separately. These runs establish
neither a performance pass nor a reliable timing delta.

The separate `rear.py` probe places a front-local pad on the back.
Routing chose the rear index on a two-layer board while KiCad plotted
the pad at (5, 5) on front copper. With conductor IDs 0, 2, 3, 1
routing selected 3 for the same pad. Trace placement across
`crates/hypercircuit/src/routing.rs`, `crates/hypercircuit/src/autoroute.rs`,
`crates/hypercircuit/src/route_constraints.rs`,
`crates/hypercircuit/src/tscircuit_routing.rs` and
`crates/hypercircuit/src/materialize.rs`. Reconcile board-space KiCad
references with reusable patterns and pinned native fixtures before
changing the stored convention. Also check custom artwork names,
arc midpoint failures, via spans, slot proxies, missing positions and
the different rotation conventions for finite graphics and native pads.

Verified 64 files (345,055 bytes) on local evidence branch
`rustdoc-layers-20261215` at `e7875d36ba54de5ca7477a082f16e4999454b1b1`.
The digest in `docs/evidence-archive.tsv` is
`2de376f6b949519718ec8ab6e77ab21889c68bb4eed74defb6675fc15e381dd4`.

## Hypercircuit rear copper placement and manufacturing fixtures (2026-12-15)

Reproduced the centered rear pad discrepancy on `49b851102`. KiCad
CLI 9.0.2 plotted the (5, 5) land on front copper. With conductors
0, 2, 3, 1 the routing adapter chose 3 instead of 1. Five layout
tests and two routing tests failed before the change. The acceptance
domain is a validated stack with distinct conductor IDs and references
from either side of a reusable pattern. Preserve physical identity,
report an absent ID and keep the conductor selection through later
operations (P6, P19, P29–P30 and P35–P37).

- In `crates/hypercircuit/src/layout.rs` the stack owns reflection.
  Reversing conductor positions twice restores every ID, including an
  odd stack's middle conductor. Nonconductors have no position in this
  permutation. A missing ID cannot turn into conductor zero. Checked
  terminal and fixed obstacle lowering, phase collisions and external
  obstacles in `crates/hypercircuit/src/routing.rs`,
  `crates/hypercircuit/src/autoroute.rs`,
  `crates/hypercircuit/src/route_constraints.rs` and
  `crates/hypercircuit/src/tscircuit_routing.rs`. Structural validation
  alone still allows a portable pattern with an unresolved reference.
- Reviewed placed copper and process roles in
  `crates/hypercircuit/src/materialize.rs`, pad and artwork emission in
  `crates/hypercircuit/src/kicad.rs` and board-to-local pad conversion
  before pattern reuse in `crates/hypercircuit/src/kicad_import.rs`.
  This review covers the affected paths. Materialization still has
  117 undocumented authored items in the all-feature inventory.
  See `docs/MIGRATIONS.md` for recovery from older imports.
- Reviewed `crates/hypercircuit/src/preview.rs` throughout, including
  iteration selection, layer and transition filters, conflicts, source
  attributes, replay storage, finite projections, bounds and XML.
  The log's fractional precision does not round subsequent drawing
  arithmetic. A finite input projection cannot rule out later overflow.
  Layout validation rejects coincident endpoints in board contours.
  Circular routes have a separate full-circle rendering path.
- In `crates/hypercircuit/tests/layout.rs` and
  `crates/hypercircuit/tests/autoroute.rs` the eleven retained regressions
  exercise sparse and single-layer IDs, both sides, explicit failures,
  KiCad reuse and replay, visible pads, routed and unbound obstacles,
  phase tuning and placement under both materialization policies.
  Independent Gerber plots from two and four layers each contain the
  (5, 5) flash once on the rear and nowhere else.
- Reviewed `crates/hypercircuit/tests/materialize.rs` and
  `crates/hypercircuit/tests/fabrication.rs` throughout. Distinguished
  feature identity from layer completion, 3D drill evidence from glTF
  projection and file integrity from independent CAM parsing. The rear
  process fixture now requires both copper features on the back.
  The font tests distinguish an omitted text policy, a rejected face
  and a missing glyph on a valid face. Reviewed the exact source
  contours and explicit 0.01 mm chord policy in
  `crates/hypercircuit/examples/curved_fabrication.rs`. Running it
  produced three files in memory and two recorded cubic projections.

### Easyduino snapshot review

In `crates/hypercircuit/tests/fixtures/easyduino/`, checked the original
KiCad board selectors for Nano J2 pads 1–6 and RP2040 TP5, TP6 and TP7
pad 1. Each names `B.Cu` on a rear instance. Changed just nine bytes
across both native files, keeping historical scalar spellings. Checked
stored and regenerated hashes independently. Each of the nine pads
must materialize exactly once on board ID 3 in
`crates/hypercircuit/tests/easyduino.rs`.

The fast snapshots on the prior native inputs reproduced 228 and 333
findings. The new files contain 227 and 319. Matched the removed front
clearances by evidence ID, layer, location and multiplicity. One was
at (181.8, 95.96), five at (145.1, 107.3), four at (146.45, 107.3)
and five at (147.25, 107.3). Verified all surviving records in order
and all remaining coverage metadata.

The ordinary snapshot still held check version 1 across 960 records.
The new routine test failed at Nano's first check against version 22.
It checks ordered plan identity and policy across both snapshots and
reconciles ordinary finding totals internally. Fast runs omit authored
zones and aggregate images. Their outcomes can differ.

Replayed the selected-board release path in
`crates/hypercircuit/benches/easyduino_full_pipeline.rs` on all six
boards, writing each report's snapshot object to scratch. Compared the
baseline and retained sources with matched release dependencies.
Uno, ESP32, ESP32S3 and STM32F103 matched byte for byte. Nano lost one
net clearance error. RP2040 lost fourteen and its front mask spacing
check went from uncertain to passed. The previous projection failed
the closed finite ring requirement. Checked each remaining field
against the baseline. The older stored snapshot also predates changes
to the CAM and assembly audits. All six assembly audits now pass and
Uno retains one CAM issue. Every board has release blockers and 145
skipped checks. The documented `drc,interchange` build reproduced all
six all-feature snapshot objects byte for byte. Verified array order
and bytes with the benchmark's serializer. The unfiltered single-process
benchmark was not timed or run as a unit.

### Audit checks and open work

Focused layout, interchange and all-feature suites passed 204, 336 and
423 tests respectively. Materialization and fabrication passed five
more in each of geometry and all features. Both doctest runs passed.
The optimized routing corpus and all twelve Easyduino tests passed
across invocations, including Nano's two-policy aggregate. Workspace
formatting, affected Clippy targets and private HTML builds passed
with warnings denied for Clippy and rustdoc. The four matched layout
probes retained all dispatch counts and allocation requests. See
`docs/research/feature-tradeoffs.md` for sizes and limits.

Extended `scripts/test-hypercircuit-rustdoc.py`. Removing the docs for
`placed_layer`, `placed_pad_layers` or `RenderedDrill` separately in
scratch JSON failed the gate. Inspected rendered pages and expanded
tests, including all six generated Easyduino cases. The library inventory
excludes derived trait members. Counts measure prose presence only.

| Configuration | Root re-exports | Documented / emitted authored items |
| --- | ---: | ---: |
| layout | 585 | 6,840 / 7,446 |
| interchange | 653 | 8,170 / 8,776 |
| all features | 773 | 9,368 / 10,264 |

The independent `angleprobe.py` still finds coordinate mismatches.
For local (2, 1) about (5, 5), the native rear position at zero
rotation is (3, 6) and the Gerber flash corresponds to (7, 6).
At 90 degrees native front and rear positions are (4, 7) and (4, 3).
Both plots correspond to (6, 3). All four apertures retain the same
30-degree pad rotation. The conductor tests do not certify these
coordinates. The prior HyperDRC worker-time gate remains unresolved.

Verified 98 files (383,719 bytes) on local evidence branch
`rustdoc-rear-20261215` at `9e91e95e7c82279b59531850d26bad668964c619`.
The digest in `docs/evidence-archive.tsv` is
`d060926a9c445384abca2323aefd6fdcdf3b8a87c2f92bb1c191012a7ade811d`.

## Hypercircuit KiCad coordinate frames and LCEDA archive fixtures (2026-12-15)

Reproduced the placement errors on `84da2ed4a`. The layout and
interchange contract (P6, P19, P29–P30 and P35–P37) requires the same
physical pad on both sides through placement, file projection, reimport
and subsequent consumers. A pad at (2, 1) on a footprint at (5, 5) with
zero turn plotted at (7, 6) on the rear. Both 90° placements plotted
at (6, 3). Five focused assertions failed against the old implementation.

Reviewed the affected paths in `crates/hypercircuit/src/kicad.rs`,
`crates/hypercircuit/src/kicad_import.rs` and
`crates/hypercircuit/src/kicad_library.rs`. The file keeps the board's
numeric X and Y axes. For footprint angle k and absolute pad angle a,
the native placement turn is −k. The local pad turn is k − a on the
front and a − k on the rear. Recover local X by reversing the rear
reflection before comparing patterns. Footprint Edge.Cuts already
include that reflection. Rotate them by −k and translate. The writer
inverts the frame once per occurrence and records the source scalar
before decimal projection. These are targeted reviews of interchange,
not whole-file signoffs.

- `crates/hypercircuit/tests/layout.rs` exercises front and rear file
  tokens, local pattern sharing, fractional, omitted and signed angles,
  custom pad vertices and artwork. `crates/hypercircuit/tests/curved_outline.rs`
  checks the mounted cutout and `crates/hypercircuit/tests/kicad_library.rs`
  covers standalone pad and text angles.
- KiCad CLI 9.0.2 plotted the front and rear centers at (7, 6), (3, 6)
  for zero and (4, 7), (4, 3) for 90°. A 30° local pad gave aperture
  angles 330°, 30°, 240° and 300°. The independent pcbnew reader
  recovered mirrored rear text at (4, 3) with angle 285°. This checks
  placement. Custom copper shape fidelity, glyph rendering and 3D
  models remain separate questions.
- Reviewed `crates/hypercircuit/tests/lceda.rs` and
  `crates/hypercircuit/examples/lceda_pro_export.rs` line by line.
  Both token mutations previously failed an independent ZIP reader
  because the central CRC stayed stale. The test helper locates the
  unique stored payload, updates both checksums and reads every
  entry to completion through the ZIP library before testing semantic
  rejection. All four tests passed. The example ran in scratch and
  unzip validated both archives. This does not establish production
  central-directory validation.

### Easyduino projection and downstream checks

Compared all 228 occurrences and 1,227 placed pads across six pinned
sources. KiCad 9.0.2 cannot read the complete version 10 projects.
The independent placement check used their literal offsets, turns and
faces in placement-only boards with rectangular diagnostic pads.
The maximum absolute axis discrepancy was 0.375048 nm after integer
rounding. Checked 34 footprint outline primitives against exact
source coordinates, including arc radii and direction. Nano and Uno
exteriors changed. The expanded records retained connectivity, pad
identity, dimensions and layers. Restoring local angles reduced stored
patterns from 166 to 130. Kept 15 existing radical spellings.
`crates/hypercircuit/tests/easyduino.rs` now checks individual anchors
and multiplicities in addition to the existing source and snapshot gates.

| Board | Fast findings, old → new | Ordinary findings, old → new |
| --- | ---: | ---: |
| Nano | 227 → 51 | 266 → 231 |
| Uno | 184 → 76 | 847 → 788 |
| ESP32 | 166 → 42 | 911 → 784 |
| ESP32S3 | 459 → 334 | 1,705 → 1,576 |
| RP2040 | 319 → 173 | 1,347 → 1,197 |
| STM32F103 | 456 → 186 | 1,388 → 1,066 |

All six stale fast snapshots failed. Compared finding multiplicities,
severity, evidence, positions and messages on both inputs. Only net
constraint readiness changed there. The detailed differences include
seven additions on Nano and five on STM32F103. A printed clearance
and its threshold can coincide at six places. Inspect diagnostic
precision and repeated evidence IDs separately. Ordinary differences
also include mask checks. Per-board optimized runs with all features
and with `drc,interchange` agreed on all six ordinary snapshots.
Each board retains four release blockers. Uno also retains the profile
Gerber arc radius discrepancy. The two-policy Nano aggregate passed
on the byte-identical scratch candidate and the other eleven release
tests passed on the tracked data. These runs were split by filter.

### Checks and costs

Focused layout, interchange and all-feature suites passed 207, 340
and 427 tests respectively. Clippy, private HTML with warnings denied,
both selected doctest runs and formatting passed. The corresponding
private inventories found 6,848/7,454, 8,178/8,784 and 9,376/10,272
items with prose and 585, 653 and 773 documented root re-exports.
Checked selected declarations, rendered frame and receipt prose,
expanded tests and the LCEDA example separately. Three negative
controls removed frame, angle or projection docs and each failed.
Inventory counts do not establish line-by-line coverage.

For export, edit/reimport, stackup replay and class import, dispatch
events changed from 404, 1,463, 1,576 and 927 to 407, 1,474, 1,588
and 933. Only retained rational negation, rational real construction
and same-basis subtraction increased during the frame conversions.
See `docs/research/feature-tradeoffs.md` for allocation and size
measurements. No speed or peak-memory conclusion follows.

Verified 112 files (406,175 bytes) on local evidence branch
`rustdoc-frame-20261215` at `7449ac09e430f977aa9190fb2f8dd0f060cec9c1`.
The digest in `docs/evidence-archive.tsv` is
`f8c98d4f0980f8a7c3823b9bf5bfee21541895b85593aaae2ca721d1533120a3`.

## Hypercircuit LCEDA and automatic schematic layout (2026-12-15)

Read `crates/hypercircuit/src/lceda.rs` and
`crates/hypercircuit/src/schematic_auto.rs` line by line, including
their imports, projections, private helpers and failure paths. Reviewed
`crates/hypercircuit/tests/schematic.rs` and
`crates/hypercircuit/tests/schematic_auto.rs` in full. Rechecked the
changed tests in `crates/hypercircuit/tests/lceda.rs` and
`crates/hypercircuit/tests/kicad_schematic.rs`. The endpoint and rotation
review in `crates/hypercircuit/src/schematic.rs` and
`crates/hypercircuit/src/kicad_schematic.rs` covers those paths only.

### Acceptance and counterexamples

For P6, P19, P29–P30 and P35–P37, retain source identity, editable
digits and the reason a decision declined. Keep the authoritative
circuit and native definitions through export, edit and reimport.
The domain is a validated baseline, an in-memory uncompressed ordinary
ZIP and the supported record targets. The automatic layout domain
requires six proved positive dimensions and a positive instance limit.
The latter does not constrain the quadratic adjacency of a large net.

- On `7125de2cb` both readers accepted complete local records with the
  entire directory removed. Mapping 5 checks each member once against
  its matching directory entry, verifies both lengths and CRC, and
  checks physical offsets, counts and the complete end record. Tests
  retain reordered directory and comment success. A separate sweep
  rejected 437 truncations in both readers, including every directory
  prefix. Missing and multiple streams remained distinct from a bad ZIP.
- Local conductor 7 at the front of stack 7, 41, 0 emitted editor
  layer 2. Check pads and artwork against layers 1, 21 and 2 on both
  component faces. Preserve actual land selections in an extension
  and expose projections that use a broader editor layer. Unknown
  conductors now fail. Reject contradictory track, zone and via layers
  and differing line widths within one route.
- The import path lost digits from `3.000000000000000000001` and split
  a quoted wire ID at `||`. The retained reader parses a complete header,
  checks decoded keys and preserves raw editable decimals, including
  quoted coordinates and zone vertices. Exactness attaches to the
  imported values. The writer still projects through finite binary64.
- The pin at (−3, −4) mounted at (3, 4) with one clockwise page turn
  emitted (0, 0) instead of (7, 1). Export now uses the schematic
  endpoint transform. SVG and KiCad schematic half turns overflowed
  in signed eight-bit multiplication. Widen degree arithmetic and
  reduce turns before composing symbol and text orientation. The
  KiCad test checks conversion through our reader. Physical page
  axes, library coordinates and mirrored pins need independent checks.
- The shared symbolic zero produced `InvalidPolicy` for a lead and
  `NonFiniteScalar` for a polygon vertex. Regressions check the
  exact Hyperlimit refinement and stage for all six dimensions and
  the vertex coordinate. Proven nonpositive sizes remain invalid.

### Validation and costs

| Feature set | Focused passes | Documented root re-exports | Named items with prose |
| --- | ---: | ---: | ---: |
| No defaults | 25 | 314 | 3,272 / 3,555 |
| `lceda` | 181 | 666 | 8,442 / 9,021 |
| All | 247 | 773 | 9,533 / 10,287 |

Counts overlap across configurations. The isolated LCEDA test target
passed all twelve tests again after adding the two via ends and zone
to the layer checks. Focused Clippy, formatting, private HTML with
warnings denied and doctests passed. The example restored both views
and unzip validated both emitted archives. An initial scratch Rustdoc
run encountered a replaced dependency while Cargo was rebuilding.
Repeated all three inventories against the completed builds.

`scripts/test-hypercircuit-rustdoc.py` now checks automatic layout and
the optional LCEDA module. The private inventories cover 59/59 automatic
layout items without layout, 60/60 with layout and 221/221 LCEDA items
where enabled. The all-feature expansion showed prose on 5 schematic,
10 KiCad schematic, 4 automatic layout and 12 LCEDA tests. Inspected
rendered declarations and required failure after removing four items'
docs separately. Inventory excludes derived trait members.

Matched development probes recorded 880 → 882 events on repeat
export, 1,303 → 1,303 on PCB import, 56 → 56 on drawing import and
3,612 → 3,613 on combined replay. Only rational negation, unit results
and scalar constructor counts changed with the placed pin. See
`docs/research/feature-tradeoffs.md` for allocation and size results.
No speed, peak-memory or general editor interoperability claim follows.

Verified 42 files (213,260 bytes) on local evidence branch
`rustdoc-lceda-20261215` at `ef2c65b889c2d1a3d093fb697e3260851ca01f35`.
The digest in `docs/evidence-archive.tsv` is
`94e0cf01f27649e76fae9290acd943695987a64b007eb5dff5917a606caeb3c5`.

## Hypercircuit decimal output and migration evidence (2026-12-15)

Read `crates/hypercircuit/src/legacy_csgrs.rs`,
`crates/hypercircuit/tests/legacy_csgrs.rs`,
`crates/hypercircuit/examples/multipart_symbol.rs` and
`crates/hypercircuit/tests/release_workflow.rs` in full. Rechecked
the changed paths in `crates/hypercircuit/src/lceda.rs`,
`crates/hypercircuit/src/json.rs`, `crates/hypercircuit/src/identity.rs`,
`crates/hypercircuit/src/package.rs` and
`crates/hypercircuit/tests/lceda.rs`. Followed model resolution evidence
and instance-local pin and net anchors in the materialization and DRC
owners. This review adds no whole-file credit for those two owners.

### Acceptance and counterexamples

For P6, P19, P29–P30 and P35–P37, preserve scalar evidence, reference
identity and explicit migration gaps through these adapters. At
`069a437fe` all 12 existing LCEDA cases passed. Four additional tests
reproduced a two-place `2.675` becoming `2.67`, a lost nested pad
radius spelling, refusal of `1e400` and a pad key collision between
different names. After correcting the writer, replay of a nested pad
dimension still failed at record 14. Extending token selection to
nested objects fixed that failure. Duplicate keys in the surrounding
objects remain invalid.

Mapping 6 uses Hyperreal's nearest-even fixed decimal conversion after
exact unit scaling. The per-value refinement floor of `-4096` gives no
aggregate memory or work bound. Unresolved sign and half-step cases
carry their original scalar causes. Tests cover retry, signed ties,
negative zero, an integer above 2^53, 15 fractional places, area units,
literal unquoted archive numbers and exact reimport of the emitted digits.
ASCII alphanumeric editor keys keep their spelling. Other component and
pad names use the package encoder's full hexadecimal UTF-8 spelling with
a reserved prefix. Net and pad-net keys serialize their nested string
arrays. These checks cover the supported projection and baseline replay.
They cannot guarantee editor acceptance or preservation of topology
after decimal rounding.

The legacy reader and writer accepted incomplete review evidence, and
the writer accepted unsupported headers. Two tests failed on the original
revision. Both checked methods now require a matching omission for each
distinct package aspect, electrical aspect and terminal handle/role pair.
Clearing warnings cannot clear outstanding claims. Additional entries
and duplicate claims survive replay. Direct Serde only decodes the shape.
The check cannot recover claims lost before capture. See
`docs/MIGRATIONS.md` and `crates/hypercircuit/CHANGELOG.md`.

The multipart example previously wrote both outputs over `both.svg`.
The SVG now gains another suffix when necessary. Both renders finish
before writing, but filesystem writes remain separate and assume distinct
regular files. The release tests now check per-instance source digests,
retained model references, termination role, distance and both physical
endpoints at (25, 3). In disposable test
copies, substituting 64 zeros for a digest and V1’s (5, 3) for both R1
anchors passed both original assertions and failed both revised tests
against the same all-feature library.

### Checks and limits

Focused Hypercircuit tests and doctests passed as follows. Counts overlap
between configurations. Each row also passed targeted Clippy and private
library Rustdoc with warnings denied.

| Features | Focused tests | Doctests | Root re-exports |
| --- | ---: | ---: | ---: |
| No default features | 8 | 1 | 314 |
| Geometry | 110 | 1 | 646 |
| Interchange | 201 | 1 | 653 |
| LCEDA | 245 | 1 | 666 |
| All | 325 | 1 | 773 |

The all-feature total includes a separate run of the nine release
workflow tests. Repeated the 18 LCEDA tests and their Clippy checks in
both enabled configurations after pinning the mapping version and key
spellings. Workspace formatting, scope, field, archive and repository
budget checks passed. KiCad plotted the multipart schematic. Default,
`.svg` and `.SVG` paths produced byte-identical schematics and matching
companion drawings. Both LCEDA demonstration archives passed `unzip -t`.

`scripts/test-hypercircuit-rustdoc.py` now covers identity, package
and the geometry-gated legacy module. Private inventories showed
40/40 legacy, 227/227 LCEDA, 21/21 JSON, 194/194 identity and 166/166
package items with all features. Checked rendered HTML, test helpers
and prose on all 18 LCEDA, 5 legacy, 9 release and 1 example tests in
expanded sources. Removing six declarations’ docs one at a time failed
the check each time. The all-feature library inventory counted 9,553
documented items out of 10,300 excluding derived trait members. Remaining
gaps are authoring (249), KiCad schematic (150), schematic (133),
materialization (117), fabrication (51) and layout module (47).
A file reference in this ledger alone does not establish coverage.

The four paired development traces agreed entry by entry. Repeat
export recorded 882 events, PCB import 1,303, drawing import 56 and
combined replay 3,613. See `docs/research/feature-tradeoffs.md` for the
matched allocation and size observations. No speed or peak-memory
claim follows. The separate release HyperDRC worker-time failure
remains open. No full CI rerun or remote push was attempted.

Verified 56 files (348,074 bytes) on local evidence branch
`rustdoc-decimal-20261215` at `32fc4f50e3baadc411b82a2ab5d84f72fcfbdb59`.
The digest in `docs/evidence-archive.tsv` is
`5c717c7920d429e370b99d8e75a6efb559fcd25c7812171eefcc5d296d21513f`.

## Hypercircuit reusable PCB module mounting (2026-12-15)

Read `crates/hypercircuit/src/layout_module.rs`,
`crates/hypercircuit/tests/layout_module.rs` and
`crates/hypercircuit/examples/layout_module.rs` in full. Traced the
circuit scope maps and recursive project transforms in
`crates/hypercircuit/src/hierarchy.rs` and `crates/hypercircuit/src/project.rs`.
Checked conductor order, mask and span semantics, directions and validation
in `crates/hypercircuit/src/layout.rs`, the signed angle rule in
`crates/hypercircuit/src/coordinates.rs` and the consumers of hatch and
stitching policies. Rechecked the segment constructors in
`crates/hyperpath/src/segment.rs` and `crates/hyperpath/src/arc.rs`,
including the arc error type and approximate incidence fixture. This
entry adds whole-file credit only for the module, its test and example.

### Reproduction and contract

For P6, P19, P30 and P35–P37, assembly owns the mapping of validated
module-local placement and copper intent into one ordinary flat board.
The root stack defines physical conductor order. A footprint keeps its
local geometry and its final placement carries the mounted face. Other
module copper must move to the corresponding board layers directly.
Only representable, strictly reconstructed route geometry can be published.

At `797e0918e` the three layout-only tests passed. Four new cases
failed. A rear route remained on conductor 0 instead of 3, a blind via
was accepted even though its reflected lands were 1 and 7, the hatch
angle stayed at 20 degrees instead of 70 and the complement of four
named directions was retained under a 30 degree turn. A symbolic zero
angle also returned the same direction error as an unsupported turn.
A line reconstruction refusal identified only its route.

The stack now supplies one shared pairing for footprints and modules.
Composition indexes the rear permutation on first use. Map routes, zones,
keepout selections, via styles, escape and direction policies through
the same permutation. Exchange surface mask treatments, including those
on generated-via policies. Check all lands in each reflected span.
Injectivity and equal interval cardinality establish contiguity even
when the physical and numeric orders differ. Rotate hatch axes and
reapply stitching and thermal policies in the board frame. The original
assembly remains necessary for local constraint replay.

Classify a direction set using the linear rotation only. Its axes are
unoriented modulo 180 degrees. A proper nonempty selection of the five
direction families requires a multiple of 45 degrees. The full
set is invariant. Keep the precise refusal stage and requested refinement.
Retain the original line or arc cause and segment index through
`LayoutCompositionError`. Check the per-occurrence solve in release
builds too. A flat structural check leaves physical clearance, board
containment, stitching completion and manufacturing readiness to their
respective consumers. See `docs/MIGRATIONS.md`.

### Validation and costs

Focused tests passed with layout (222) and all features (386), including
10 and 12 module tests respectively. Counts overlap. Checked mirrored
and unmirrored siblings, asymmetric masks, sparse and permuted stacks,
Hyperpath lowering, exact refusal and retry, a qualified full turn,
native assembly replay and flat semantic replay. The two-layer example
checked the mounted copper alongside placement and direction.
Hyperpath passed 22 default explicit circular arc cases and 10 all-feature
explicit arc arrangement and cell cases. Targeted Clippy, private Rustdoc with warnings denied,
Hypercircuit doctests, workspace formatting, scope, field, evidence
archive and repository budget checks passed.

Both private inventories show prose for 140/140 layout module items,
615/615 layout items, eight test declarations and three example items.
Checked all expanded tests, the trait method and 14 generated identity
methods. `scripts/test-hypercircuit-rustdoc.py` now requires the module
and its nine re-exports. Five independent missing-doc controls failed
as expected. The all-feature library inventory counts 9,628/10,328
authored items with prose. The remaining 700 are in authoring, KiCad
schematic, schematic, materialization and fabrication. Both Hyperpath
private inventories passed their library check with 193/193 arc items.
The initial combined dependency build used Hyperpath defaults. Checked
Hyperpath’s own complete features directly as well. Cargo replaced
the HTML during JSON generation. Saved the JSON separately, regenerated
HTML and passed the paired check.

The four one-conductor probes produced identical native document bytes
between revisions and decoded to their respective inputs. All-feature
dispatch counts for a front placement, rear placement, both together
and a 90 degree rear placement changed from 1,642 / 1,696 / 3,192 / 1,818
to 1,442 / 1,488 / 2,784 / 1,602. The new direction decision avoids
reconstructing translated displacement vectors for each selection.
See `docs/research/feature-tradeoffs.md` for the allocation and development
size measurements. These fixtures do not measure elapsed performance
or large stacks. The independent release HyperDRC timing failure remains
open. Full CI and remote push were outside this batch.

Verified 40 files (208,192 bytes) on local evidence branch
`rustdoc-modules-20261215` at `61bfb84a26fe44661d6b182e32547a526eef156f`.
The digest in `docs/evidence-archive.tsv` is
`d0dd28ed027022afffe7322c7f610df6ed1bcef6fef3dbac54c8e23d664c4573`.

## Hypercircuit schematic validation and SVG projection (2026-12-15)

Reviewed `crates/hypercircuit/src/schematic.rs` and
`crates/hypercircuit/tests/schematic.rs` throughout against
`76de0d20c` and the retained edits. Traced the affected comparisons
in `src/predicate.rs`, source lookup in `src/authoring.rs` and the
validation boundaries in `src/kicad_schematic.rs`, `src/interchange.rs`,
`src/package.rs` and `src/lceda.rs`. Those consumers have narrower
review scope here. The owner is the drawing layer. P6, P19, P29, P30
and P35–P37 apply to logical pin bindings, strict drawing predicates
and the finite display of exact points, dimensions and circular arcs.

The original 15 schematic and KiCad tests passed. Six added cases
failed on the same revision. A wire could name an unbound optional
pin, an excessive precision request panicked and two finite extrema
produced an infinite viewBox width. The renderer recorded
`9007199254740994.00` for `9007199254740993.125` at two places and
formatted the SVG separately. It always split an arc into two minor
commands and accepted an interior point lost at the requested precision.
A separate sine-addition identity reproduced the conflation of an
undecided predicate with invalid spacing.

The circuit remains authoritative for a pin's net. Leaving the optional
pin unwired remains valid. Check both coordinate orders for segment
separation so one decided difference suffices. Preserve the strict
refinement need and stage for unresolved dimensions and geometry.
The regression suite checks rejection through SVG, KiCad and native
document admission, positive stroke collapse and finer-precision retry.

Read the SVG token from the page's own receipt. Hyperreal performs
fixed decimal rounding with ties to even and a −4096 refinement floor.
For a three-point arc, the angle at the interior point subtends the
complementary arc. An acute angle selects a major traversal and a
right angle a semicircle. The source cross product selects direction
in the Y-down frame. One endpoint command uses the radius computed
from the chord product and triangle area. Tests include a split where
the first part alone exceeds half a turn. Reject lost orientation
in the display frame. Bounds and decorative offsets still use binary64.
The SVG supplies no topology or glyph enclosure guarantee. The nominal
body rectangle contributes to bounds even when the unit has no graphics.
Review separate KiCad projection and coordinate conventions independently.

Passed 77 focused tests without default features and 301 with all
features. Both configurations passed the selected Clippy targets with
warnings denied, private library docs with warnings denied and one
doctest each. Ran the hierarchical schematic example, Cargo format check,
and the KiCad integration tests with `kicad-cli` 9.0.2 installed.
The no-default build exposed the now layout-only inequality helper.
Checked its callers and gated it with that feature before rerunning.
Development checks also caught an inverted test of the inscribed angle
during implementation and confirmed Hyperreal reports `Exhausted`
for the oversized precision request.

Both private inventories cover all 416 schematic items, four schematic
and six KiCad schematic test declarations. The expansion checks found
prose on 13 and 10 tests respectively. Checked the rendered layout,
diagnostics, membership, arc and projector documentation. The paired
check rejected seven single-item omissions. It passed 314 and 773
documented root exports. The no-default library has 3,441/3,591
authored items documented and the all-feature library has 9,795/10,361.
The remaining 566 all-feature gaps are in authoring (248), KiCad
schematic (150), materialization (117) and fabrication (51).

Four valid native drawings serialized identically across revisions
and rendered after decoding. Independently parsed five SVG pages and
checked the wire vertices, decimal token, arc command and boundary IDs.
All-feature dispatch counts for flat, large decimal, major arc and
linked pages changed from 154 / 155 / 186 / 166 to 154 / 155 / 273 / 166.
The arc now requires source arithmetic. Streaming point lists from the
receipts preserved those counts. See the [tradeoff ledger](feature-tradeoffs.md)
for allocation and development size measurements. These probes do not
establish a performance envelope. Full CI was waived for this session.
The unrelated release HyperDRC timing failure remains open.

Verified 35 files (134,530 bytes) on local evidence branch
`rustdoc-drawing-20261215` at `681c2c0c6b174e6c206339518460c88582b0f3d8`.
The digest in `docs/evidence-archive.tsv` is
`8348937acb0dff85d9ed2ef802693dc5177756814de48c4b17c3b71a96191a45`.

## Hypercircuit KiCad schematic frames and wire incidence (2026-12-15)

Reviewed `crates/hypercircuit/src/kicad_schematic.rs` from file
constants through the UUID and formatting helpers at `073006107` and
after editing. Reviewed the affected KiCad consumer tests in
`crates/hypercircuit/tests/kicad_schematic.rs`, including the installed
CLI checks. The original native one-turn export is retained in
`crates/hypercircuit/tests/fixtures/legacy-divider.kicad_sch`. Checked
the shared page order and local point transform in `src/schematic.rs`,
fallible ordering in `src/predicate.rs`, S-expression token access and
the relevant decimal parsing and formatting paths in Hyperreal.
The adapter owns P6, P19, P29, P30 and P35–P37 for this boundary.

The original 23 tests across the two schematic targets passed. Nine
additional tests failed. KiCad CLI 9.0.2 found no connection between
the intended pins in any of the four asymmetric placements. Reversing
library Y and the vertical pin directions in isolation joined the wrong
pair at odd quarter turns. Reversing placement rotation as well gave
exactly U1 pin 2 and U2 pin 1 in all four XML netlists. The final
independent checks verified the four placements and two-sheet book
each have exactly this one multi-pin net. The permanent CLI checks
run when the tool can start. The token and replay tests do not require it.

The new library frame marker distinguishes Y-up geometry and native
counterclockwise angles from the legacy drawing convention. A legacy
file reimports with a receipt and upgrades on export. Verify external
edits to unmarked or stripped definitions before relying on this
interpretation. A mirror cannot be represented by a turn. A multipart
instance uses its first placement index for the complete book. Native
references no longer restart on each page. Reject duplicate package
names, repeated child placements, contradictory link names or pin
identities, and flat reads of files with child sheets. A depth-first
stack now borrows parsed roots during book discovery.

Round directly from Real at zero through twelve fractional digits,
with nearest-even rounding and a −4096 refinement floor. Compose the
rounded offset and origin when emitting a wire on a pin. At two places
`40.015` and `4.015` give `44.04` on the projected pin even though
the original sum rounds to `44.03`. Reject collapsed wire segments and
required positive dimensions lost to rounding. Preserve strict pin
lead and box comparison refusals and the underlying page error.
The new symbolic tests check the nested error chain and unresolved
lead. File projection cannot certify editor quantization, arbitrary
wire intersections or the absence of newly coincident features.

Check all coincident typed endpoint bindings for agreement. The old
reader kept distinct decimal junctions separate on the tested pair.
It nevertheless rebuilt a display-string index for each join. The
retained implementation uses strict coordinate ordering once per
page and joins degree-two free ends without another sort. Both builds
passed the close decimal, reversed chain, branch and cycle cases.
The long fixture checks all 63 intermediate points and both typed
ends after 64 segments. Label incidence still scans listed vertices.

Focused checks passed without default features (91 tests) and with
all features (315 tests). Both passed selected Clippy targets and
private docs with warnings denied and one doctest each. Ran the KiCad
example through export and reimport, and the workspace format check.
Private inventories show 288/288 adapter items and 416/416 drawing
items, eight and four test declarations respectively and documentation
on 24 and 13 expanded tests. Inspected HTML for errors, frame receipts,
both book and page helpers, joining and pin lengths. Seven negative
controls each detected the removed documentation. The paired checks
covered 314 and 773 documented root exports. The library inventory
has 3,625/3,625 authored items without default features and
9,979/10,395 with all features. The 416 remaining gaps are in
authoring (248), fabrication (51) and materialization (117).
These counts do not establish repository-wide or semantic coverage.

All-feature dispatch events for the automatic divider, rotated
asymmetric divider, linked sheets and long wire changed from
1,469 / 216 / 412 / 23,263 to 1,618 / 283 / 443 / 7,457. The
[tradeoff ledger](feature-tradeoffs.md) records both allocation
increases and reductions. The changed native contract and these
development probes do not establish a speed comparison. Full CI
was waived. The separate release HyperDRC timing failure remains open.

Verified 36 files (137,080 bytes) on local evidence branch
`rustdoc-kisch-20261215` at `6dcd93850f1be033492c1abfb1da134a1fe5748e`.
The digest in `docs/evidence-archive.tsv` is
`6135307d35c99e7c909be0b4d075a823d64ab9c2f5a6a33031b4cb8cc1e33510`.

## Hypercircuit fabrication projections and CAM replay (15 December 2026)

Reviewed `crates/hypercircuit/src/fabrication.rs` and the changed
`crates/hypercircuit/tests/fabrication.rs` against `a64d187ba`.
Traced the materializer's union and projection paths, stackup, placement
transforms, csgrs Gerber projection and HyperDRC consumers. The contract
covers an unchanged layout and its aggregated report, the emitted
manufacturing files and replay of externally supplied package bytes
(P6, P19, P29–30 and P35–37).

- The baseline accepted duplicate paths and inventory rows, inconsistent
  summaries, incomplete aggregates and collisions with reserved filenames.
  Match one image per populated layer or process role with the source
  count and reject blockers. Reject missing mapped pads. Check the
  retained inventory against the member names, roles, digests and summary.
- Reproduced clean CAM reports on a bare manifest, missing point table,
  contradictory units and repeated job rows. Require one profile and job,
  check the board and payload attributes, and reconcile ordered electrical
  records with their table and count. The tests restore canonical JSON
  and recompute altered payload digests to isolate semantic failures.
- The old writer emitted eleven-digit magnitudes, a zero tool and a
  collapsed slot. It disagreed across formats at a decimal tie and
  accepted an undecided symbolic zero. Round directly to six places,
  ties to even, and preserve scalar causes through `Error::source`.
  Check field width after carry and group tools by emitted width.
  See [migration notes](../MIGRATIONS.md) for regeneration and enum changes.

Keep the materialization report for certainty. Matching counts do not
prove the supplied unions came from the given board. Copper and process
images still pass through the separate csgrs linearization and binary64
encoder. The CAM checks do not prove set preservation, drill placement
or production readiness. The manufacturing files remain projections.

### Checks and limits

With `--features geometry` and `--all-features` respectively, warnings-denied
private HTML and JSON found 164/164 and 230/230 authored fabrication items,
5/5 and 6/6 integration support items and documentation on all 13 and 17
expanded fabrication tests. The paired guard checked 646 and 773 root
re-exports. Inspected six rendered pages. Seven single-item documentation
deletions failed the guard. Across the all-feature library 10,046/10,411
authored items have documentation. The remaining gaps are materialization
(117) and authoring (248). This inventory excludes derived trait members.

The focused Cargo selections passed 118 and 284 tests before the last
test additions. Final fabrication runs passed 13 and 17 tests. The
all-feature selection covered curved outlines, routing, stitching, project,
release, workflow and dispatch consumers. The curved example reported
two projections. Both configurations passed focused Clippy with warnings
denied, private Cargo docs and one doctest each. Workspace formatting,
the scope and field fixtures, repository budget and evidence tests passed.

The four packages in the [tradeoff ledger](feature-tradeoffs.md) retained
matching manifest digests. All-feature scalar dispatch totals moved from
486,583 / 77,466 / 486,573 / 77,466 to 486,579 / 77,454 / 486,569 / 77,454
with checked rounding. No production performance claim. Full CI was
waived. The unrelated release HyperDRC timing failure remains open.

Verified 37 files (180,723 bytes) on local evidence branch
`rustdoc-fabrication-20261215` at `77d543efe4cd7d6dcb8ef041f3fbce411806f1c8`.
The digest in `docs/evidence-archive.tsv` is
`6ae62890a668e96ac1665a78539c4f0e5796b299eef07c28480e72b7f14c17c2`.

## Hypercircuit materialization and stackup review (15 December 2026)

Audited `crates/hypercircuit/src/materialize.rs` through its test module
from `a462e21e3`. Followed the changed aggregate checks into
`crates/hypercircuit/src/fabrication.rs` and the changed fixtures in
`crates/hypercircuit/tests/fabrication.rs`. The domain is a validated
circuit and matching PCB layout, an explicit predicate policy, and the
resulting board-space profiles and review meshes. Reproduced failures
before retaining the corrections (P6, P8–9, P19, P29–30 and P35–37).

- csgrs rectangles start at their minimum corner. The old hatch placement
  left half a zone uncovered and the thermal clip displaced the spokes.
  Center each strip before applying its transform. Pair opposite rays
  only for even counts. Check complete two- and four-spoke regions and a
  stripe by exact symmetric difference. Check three-spoke direction and
  gaps separately. Clip against the substrate intersection even when
  the authored zone contains the spoke bounds. The smaller cutout case
  already passed. The larger one reproduced copper inside the cutout.
  Retain both. Include stitching vias in the thermal drill lookup.
- Use distances to a finite chord segment for cubic subdivision. Preserve
  the original extreme-coordinate test and add a collinear reversal.
  Reject a binary64 arc step that previously became a single chord and
  check recovery with a representable request. Chord targets do not bound
  stroke, tessellation or file encoding error.
- Collect per-layer count mismatches once per image family. Reject them
  for fabrication. Skip affected copper or mask solids in the preview
  with explicit omissions. Preserve predicate qualification through
  glTF. A dangling placement now reports a missing pattern instead of
  panicking. Keep layer order and compute elevations from the back plane
  so mounted models agree with physical faces. Check both mesh planes
  for each layer and verify omitted layers still occupy their thickness.

A separate DRC probe with one front opening found `MinimumMaskOpening`
reported clean, zero blocking coverage for a disabled, removed or
blocked process image. Only the blocked case recorded a handoff omission.
This remains open in `crates/hypercircuit/src/drc.rs`. The fabrication
and 3D checks above do not establish DRC coverage.

### Checks and limits

The `geometry` and all-feature runs passed 127 and 310 selected tests
before the last added cases. Both new thermal cases passed in each
configuration. The final fabrication suites passed 17 and 21 tests.
The curved fabrication and review bundle examples ran. An independent
binary32 decoder checked every vertex elevation and all six triangle
counts in the review scene, including two resolved OBJ models. The bare
rear conductor produced the expected omission. Both configurations
passed warnings-denied Clippy and private Rustdoc, plus one doctest
each. Workspace formatting, field and scope fixtures, budget and
archive tests passed.

Private HTML and JSON checked 416/416 materialization items under each
configuration. Test builds covered 419/419, plus all 16 expanded test
functions. The paired guard checked 646 and 773 root re-exports. Seven
single-item documentation deletions failed and six rendered items were
inspected. The all-feature library now documents 10,167 of 10,415
authored items. All 248 remaining gaps are in `authoring.rs`.

On a separate via board the all-feature dispatch totals for feature-only
materialization stayed at 10,741 under both policies. Including layer
aggregation, stackup and glTF, STRICT moved from 2,818,067 to 2,821,108
and APPROXIMATE_512 from 2,818,723 to 2,821,764. The [tradeoff
ledger](feature-tradeoffs.md) records size, allocation and timing costs.
Earlier missing copper made the old hatched extrusion cheaper. These
development runs establish no release performance envelope. Full CI
was waived. The unrelated release HyperDRC timing failure remains open.

Verified 54 files (213,015 bytes) on local evidence branch
`rustdoc-materialize-20261215` at `7423079166f35b7590560350518a7172457c3a9d`.
The digest in `docs/evidence-archive.tsv` is
`28e1fc27d6b07c09ac6dabffd0f50e60a27b75fd4b0d73820ce308d9fe258b95`.

## Hypercircuit process coverage and inherited certainty (15 December 2026)

Reproduced the false clean opening check at `5eb487945` with a
single front via opening. Rechecked the handoff, readiness runner
and release consumers in `crates/hypercircuit/src/drc.rs`,
`crates/hyperdrc/src/readiness.rs`, `crates/hypercircuit/src/workflow.rs`
and `crates/hypercircuit/src/manufacturing_release.rs`. The adapter
owns the distinction between absent intent and missing aggregates
for a matching layout and materialization (P6, P8–9, P19, P30,
P35–37).

- Preserve populated roles across feature-only materialization. Reuse
  the image inventory checks in `crates/hypercircuit/src/materialize.rs`.
  Exclude blocked or conflicting unions. A standalone aggregate with
  no source inventory can still yield a diagnostic finding. Its mismatch
  blocks certification. Source counts alone cannot prove equal images.
- Evaluate available faces before reporting an unavailable prerequisite.
  A missing mask does not prevent checking the size of an opening on
  the other face. A missing copper surface affects paste overhang and
  mask expansion. Overlap needs both process roles on the same face.
  An edge check with artwork needs the board outline.
- Keep policy permission and consumed certainty separate on both public
  carriers. A synthetic qualified input retains its receipt even through
  an empty selection. This exercises receipt transport only. Review
  source process omissions separately for intent that produced no feature.
- Five red tests in the handoff and `crates/hypercircuit/tests/fabrication.rs`
  now pass. Added a sixth for receipt transport and strengthened the
  existing bare-surface paste case. See [migration notes](../MIGRATIONS.md)
  for struct literals and changed results.

Replayed the six feature-only boards in `crates/hypercircuit/tests/easyduino.rs`
at both revisions. Counted features by role independently of the adapter.
All boards have front and back openings and front paste. None has legend
features. In each of the six `fast-drc` snapshots, starting from the
previous bytes, changed only four mask dispositions and paste overhang
from passed to uncertain and added their reasons. Verified the resulting
bytes against regenerated output. All 862 findings and 228 omissions
matched in order. The ordinary release snapshots and manifest are unchanged.

### Checks and open findings

Passed 121 selected tests with `drc`, 215 with all features and
11 additional Easyduino tests, including the six snapshots with updates
disabled. Excluded the full Nano pour. Passed one doctest per build,
the curved fabrication example, workspace formatting, focused Clippy
and private Rustdoc with warnings denied, field and scope fixtures,
repository budget and archive tests. Full CI was waived. The separate
release HyperDRC worker timing failure remains open.

The private HTML and JSON checks covered 181/181 handoff items and
188/188 in test builds, with docs on all 22 expanded handoff tests
and 24 expanded fabrication tests per configuration. Added the module
and 13 public paths to `scripts/test-hypercircuit-rustdoc.py`. Checked
668 and 773 root re-exports. Four rendered pages were inspected and
all nine negative controls detected removed documentation. The
all-feature library inventory reports 10,174/10,422 authored items.
All 248 remaining gaps are in `authoring.rs`.

On the via fixture, feature-only dispatch stayed at 10,864 under
both policies. Aggregated STRICT stayed at 200,216 events and
APPROXIMATE_512 at 200,206. The full dispatch summaries matched.
See [tradeoff measurements](feature-tradeoffs.md) for development
costs and limits.

A separate probe of `crates/hyperdrc/src/capability.rs` found that
the native adapter accepted a blank profile ID or notice, wrong schema,
zero mask dam and absent enforcement map despite validation failures.
All five serialized and passed the spacing check. The profile validator
itself accepted empty and blank enforcement entries and the unresolved
zero `ln(e) + ln(pi) - ln(e*pi)` as a positive mask dam. The strict
comparison requested real refinement. No digest encoding failure was
reproduced. Profile admission and digest error handling remain open.

Verified 41 files (172,578 bytes) on local evidence branch
`rustdoc-drc-process-20261215` at `8da5be815d5f2284a077392e46aa37e2cfa8d489`.
The digest in `docs/evidence-archive.tsv` is
`54099cb54459ead2e5b8d6fa351defe4da936d549f9088a70b8c1cffaaa68092`.

## Native manufacturing profile admission (15 December 2026)

At `e72203140` a via-board spacing check passed with eight bad
profiles, including an unresolved logarithmic zero. Six profile
mutations independently yielded clean releases and verifiable bundles.
A consistently substituted `sha256:bad` survived bundle creation.
Four new capability tests failed before the fix. These cases concern
admission of mutable profile data and release evidence under P6,
P8–P9, P19, P30 and P35–P37.

Reviewed `crates/hyperdrc/src/capability.rs` and
`crates/hyperdrc/src/lib.rs` through their test modules. Traced
strict scalar comparisons, profile overrides, enforcement, canonical
serialization, PCB owner construction, retained source failures,
bounds, component caches and finite projections into their callers.
The root review includes re-exports, timer clocks and fixture wrappers.
It does not extend to every re-export target or out-of-line module.

Admission now preserves field identities, refinement needs, decision
stages and budget receipts. It checks all 18 optional process limits,
enforcement structure and supplied stackup bounds. The validator
permits external check IDs. The runner must separately establish
which checks actually ran. The digest remains independent of admission.
Seven new tests cover enforcement, unresolved positivity, inconsistent
and sparse ranges, equality, denied work, cancellation, retry and
digest independence.

Rechecked the changed paths in `crates/hypercircuit/src/drc.rs`,
`crates/hypercircuit/src/lib.rs`, `crates/hypercircuit/src/workflow.rs`
and `crates/hypercircuit/src/manufacturing_release.rs`. Both native
entry points now validate before consuming a plan. Five new tests
exercise an eleven-fault matrix, empty and selected plans, work denial,
the encoding error wrapper, release error sources and replay with
restored valid evidence. The codec test injects an error. No natural
serialization failure was reproduced. Without the original profile,
a well-formed but stale digest repeated throughout a bundle cannot be
detected from that digest alone. See [migration notes](../MIGRATIONS.md).

Reviewed the migrated calls in `crates/hypercircuit/tests/fabrication.rs`,
`crates/hypercircuit/tests/workflow.rs`,
`crates/hypercircuit/tests/curved_outline.rs`,
`crates/hypercircuit/tests/easyduino.rs`,
`crates/hypercircuit/tests/materialize.rs`,
`crates/hypercircuit/tests/placement.rs`,
`crates/hypercircuit/tests/release_workflow.rs`,
`crates/hypercircuit/examples/easyduino_native/mod.rs`,
`crates/hypercircuit/examples/easyduino_fixture_generator.rs` and
`crates/hypercircuit/benches/easyduino_full_pipeline.rs`.

Private Rustdoc JSON counted 78/78 capability and 73/73 root entries
in the library and 79/79 and 81/81 in the test build, excluding
derived trait members. Checked nine rendered capability exports,
the field-path expansion and twelve expanded tests across the two files.
With hidden items included, the library inventory counted 2,365/4,189
entries in 114 files. Existing hidden modules include `app.rs`
(5/400), `cli.rs` (286/291) and `process_lifecycle.rs` (7/18).
This is an inventory, with the omitted modules still open for review.

`scripts/test-hypercircuit-rustdoc.py` now guards the workflow and
bundle sources and release exports. The DRC and all-feature builds
passed 669 and 774 root exports. The selected readiness and release
modules passed 259/259 and 450/450 unit-build entries respectively.
Inspected 24 expanded DRC tests in each build, nine bundle tests and
101 all-feature integration tests including six generated board cases.
Fourteen removed comments and five removed export cases were detected
in disposable inventories. All 248 remaining all-feature library
gaps were in `crates/hypercircuit/src/authoring.rs`.

Passed 111 selected HyperDRC tests and three doctests. Hypercircuit
passed 149 selected tests with DRC and 277 with all features, two
doctest runs and eleven Easyduino tests including six unchanged
board snapshots. The separate Nano example completed. The full Nano
pour was excluded. Overlapping reruns are recorded separately.
Formatting, scoped Clippy and private documentation with warnings
denied passed. The full workflow matrix was waived. The outstanding
KiCad timing failure was outside these runs.

The matched development probe added 33 dispatch events per case
including 30 zero constructions. Both materialization policies retained
coverage bytes, release status and allocation counts for this fixture.
See [tradeoff measurements](feature-tradeoffs.md) for limits.

Verified 51 files (346,666 bytes) on local evidence branch
`rustdoc-capability-20261215` at `8a4c49302e8f4fd078718474154471095ec82160`.
The digest in `docs/evidence-archive.tsv` is
`fca075c2d1744c54c4d6851d37a265490e2a37effce305578fca6b9f1a73d788`.

## Hypercircuit authoring and pad admission (15 December 2026)

Reviewed `crates/hypercircuit/src/authoring.rs` through the final
builder and diagnostic paths. Traced handle ownership, snapshots after
direct edits, reusable and inline definitions, generated identifiers,
pin and bus membership, strict comparisons, candidate validation,
atomic edits and call-site provenance. Reviewed the changed paths in
`crates/hypercircuit/src/layout.rs`, `src/package.rs`, `src/placement.rs`,
`src/routing.rs`, `src/materialize.rs`, `src/layout_module.rs`,
`src/kicad.rs`, `src/lceda.rs` and the root exports. Rechecked the KiCad
library test and the affected authoring, layout, placement, interchange
and LCEDA witnesses. This entry covers P6, P8–P11, P19, P25–P27, P30
and P35–P37.

At `bae6f5979` the private all-feature inventory reproduced the
248 missing authoring entries by line and name (441 of 689 documented).
Ten authoring probes failed, including the initial seven run with layout.
A separate collision probe accepted an occupied placed-symbol ID.
A rounded land of radius zero failed with `InvalidPolygon`. Retained
11 authoring regressions in `crates/hypercircuit/tests/authoring.rs`,
four in `crates/hypercircuit/tests/layout.rs` and the square-corner
Boolean in `crates/hypercircuit/src/materialize.rs`.

Reject blank reusable names and colliding generated records before
publishing state. Preserve mutation sources through root renames and
the original line, via and placement refusals. The common pad check
tests positive land and drill dimensions, polygon arity and corner
radius bounds. Unresolved strict comparisons and denied work remain
distinct from proved defects. Cancellation permits a later retry.
Each board checks all selected pad, artwork and keepout conductors,
including unplaced patterns. Portable parts have no board stack.
See [migration notes](../MIGRATIONS.md) for public errors and limits.
Polygon topology, drill containment and physical clearances still need
separate evidence.

The placement regression caught the loss of affected instance IDs.
An early sign check raised the mixed-span count from 48 to 80. Strict
borrowed order restored 48. The LCEDA regression caught a missing
conductor reduced to a generic design error. A KiCad wildcard selected
two layers on a one-layer board. The strengthened fixture checks the
exact missing layer, then all original success assertions with the
two-layer stack and with front-only import on one layer. Neither
installed KiCad fixture took its missing-file exit.

| Hypercircuit configuration | Library files | Library items with docs / emitted | Unit build | Root re-exports |
| --- | ---: | ---: | ---: | ---: |
| Default | 24 | 3,625 / 3,625 | 3,628 / 3,628 | 314 |
| Layout | 44 | 7,608 / 7,608 | 7,621 / 7,621 | 588 |
| Interchange | 52 | 8,942 / 8,942 | 8,960 / 8,960 | 656 |
| LCEDA | 53 | 9,183 / 9,183 | 9,201 / 9,201 | 669 |
| All features | 60 | 10,493 / 10,493 | 10,523 / 10,523 | 777 |

The private Rustdoc JSON counts exclude derived trait members.
Authoring has 689 documented items with layout and 694 with interchange
or all features. `scripts/test-hypercircuit-rustdoc.py` now checks
all emitted local source paths alongside explicit module and export
requirements. Under layout and all features the guard rejected each of
12 comment deletions, five removed exports, an undocumented helper in
a new module and a missing source. Checked six rendered passages per
build. Checked expanded comments for authoring and layout (27 and 57
tests with layout, 29 and 57 with interchange, 29 and 59 with all
features), plus nine KiCad library and 18 LCEDA tests with all features.
These checks leave unexpanded configurations, generated and local items
absent from the inventories and other targets open.

Focused library and integration runs passed 590 tests with all
features and 239 with layout. The separate default and interchange
runs passed 12 and 183. Reruns including the extra collision case
passed 121 with layout, 148 with interchange and 219 with all features.
The LCEDA feature run passed 71. Easyduino passed 11 tests
including the six stored DRC snapshots. These checks materialize
individual features with zones removed and aggregation disabled.
The separate full Nano aggregate in the debug build was stopped
at a five-minute wall limit for this review. Its result remains open.
No stored snapshots were updated. Both layout and all features passed
all-target Clippy with warnings denied, private library documentation
with warnings denied and one doctest each. The fluent example and
workspace formatting passed. No full workflow run under the session
waiver.

The two-pad replay retained semantic and source map digests,
certified policy receipts, exact anchors and horizontal bounds,
complete process images and allocation counts. The dispatch delta was
ten extra zero constructions per case. See the
[tradeoff measurements](feature-tradeoffs.md) for timing and size.

Verified 93 files (341,658 bytes) on local evidence branch
`rustdoc-authoring-20261215` at `aa1f9fdfafb4fa3aec2dc0a5d73e88c42822c790`.
The digest in `docs/evidence-archive.tsv` is
`85007e8be35bd822e419e94db691ad2680876d1c85a78d84b04c32c065463798`.

## HyperDRC conversion and child ownership (15 December 2026)

Reviewed `crates/hyperdrc/src/conversion.rs` and
`crates/hyperdrc/src/process_lifecycle.rs` through their test modules.
Reviewed `crates/hyperdrc/src/main.rs`, `crates/hyperdrc/examples/basic.rs`
and `crates/hyperdrc/tests/readme.rs`. The example supplies dispositions
for two selected checks without examining a real board. Traced converter
flags, CLI signal policy, input selection, output discovery, transformation
context and DRC report diagnostics. These are partial reviews of the
CLI parser and application. The changes concern P6, P19, P27, P30 and
P35–P37 at the boundary between tool execution and source evidence.

Six new regressions failed at `4a4b6c100`. KiCad DRC accepted code 15
by parsing the printed status. A converter that modified its own source
produced a fingerprint of the modified data. A missing source and broken
links could disappear from inventories. Empty arguments disappeared from
the displayed command. A worker ignoring termination survived guard
cancellation. Now use the OS status, admit 5 only on the DRC path,
capture the source fingerprint before output creation and preserve
argument boundaries in the display. Reject incomplete inventories and
detect directory cycles while preserving sibling aliases.

The process module is visible in public documentation. Unix cancellation
forcibly stops the dedicated group. Installation retains the first OS
error and guard cleanup clears only its own registration. In a Linux
subreaper fixture the CLI rejected status 15 and exited with statuses
143, 129, 130 and 131 on TERM, HUP, INT and QUIT. Both converter and
worker were killed in each case. This left four empty archive workspaces
in the disposable directory. Direct CLI cleanup on immediate exit,
workers leaving the group and concurrent registrations need separate
consideration. The CLI uses one converter at a time. A successful wait
can still be delayed by descendants holding pipes open. See
[migration notes](../MIGRATIONS.md) for evidence and output limits.

The new tests also exercise signal exit, all fourteen KiCad stages,
unsupported file entries, large simultaneous streams, full public capture
and bounded prefix capture. All 45 selected library tests, two README
tests, three doctests, the basic example, CLI help, all-target Clippy,
private and public library docs with warnings denied, and formatting
passed. The two converter modules account for 71/71 and 18/18
documented non-derived library items, 73/73 and 19/19 in unit builds,
and 27 and three documented expanded tests respectively. Checked the
binary and example (two entries each), README target (three entries and
two expanded tests), eight rendered passages and nine comment removals
per library build. Including hidden items, the whole library inventory
is 2,406/4,186, excluding derived members. The hidden application and
CLI account for 5/400 and 286/291. Attached prose can still be a
placeholder. This inventory does not establish semantic review.

Matched diagnostic output, input hash, version and manifest evidence
for the same large streams. See [measurements](feature-tradeoffs.md).
Verified 26 files (63,682 bytes) on local evidence branch
`rustdoc-conversion-20261215` at `5596f4647736bab19219405629f4cb63be2fb36c`.
The record digest is
`c0c8a83e86b7b0d7199d446319623d6bc3e001adcd798f87d710b376401fc490`.

## HyperDRC archive workspace ownership (15 December 2026)

Reviewed `crates/hyperdrc/src/package_archive.rs` through its tests,
including extension dispatch, ZIP path normalization, TAR member
selection, extraction ownership and layer discovery. At `fa49cc0c5`
an empty request created a directory. After a valid ZIP and a malformed
TAR the extraction returned an error with the first package still on
disk. The former existence check and recursive directory creation also
allowed simultaneous callers to claim the same workspace.

For P6 and P35–P37, skip allocation on an empty request and create the
private directory exclusively before writing members. Register the owner
before any subsequent fallible steps. The same best-effort drop applies
to partial and successful batches. Retain the original 1,001 candidate
names and retry only collisions. On Unix request owner-only access.
The four new tests cover empty requests, partial failure and retry,
overlapping owners and an occupied dangling symlink.

Repeated the converter-only CLI interruption fixture from the preceding
entry. All four signals now leave zero archive workspaces. The CLI also
left none after a failed batch followed by a successful retry with ZIP,
TAR, TGZ and TAR.GZ inputs. Three Linux runs of 16 simultaneous extractions
verified distinct roots, retained bytes and complete removal. These
results cover normal return and converter interruption without archives.
An immediate exit during actual extraction or while holding extracted
inputs still bypasses destructors. Removal errors cannot be reported
by drop. Duplicate or skipped members, source-path lifetime in reports
and aggregate extraction limits require further review.

Passed 52 selected library tests, two README tests, three doctests,
CLI help, the basic example, all-target Clippy and public and private
library documentation with warnings denied, plus workspace formatting.
The archive module had 19/19 and 22/22 documented non-derived entries
in library and unit builds. Checked seven expanded tests, three rendered
passages and six deleted-comment controls per build. Including hidden
items the library has prose on 2,417/4,186 non-derived entries. These
counts do not establish crate-wide semantic coverage. The session waiver
applies to full workflow checks for both HyperDRC entries.

Verified 19 files (39,963 bytes) on local evidence branch
`rustdoc-workspace-20261215` at `a06c2e0590cd0e3d3e0ab0c8c480ea08646bc3f5`.
The record digest is
`88a10faf5786bc4eb82aefa21011bfdefd7f0c76f8ae5e612a623c35bdb3b19e`.

## HyperDRC CLI, exact rule input and deferred coverage (15 December 2026)

Reviewed the authored declarations and tests in
`crates/hyperdrc/src/cli.rs` and `crates/hyperdrc/src/scalar.rs` on
`4086d617e` and the retained sources. Traced option use through layer
loading, inference, validation, check dispatch, rule resolution and report
writers. Reviewed the public entry points in `crates/hyperdrc/src/app.rs`
and reexports in `crates/hyperdrc/src/lib.rs`. Both CLI and application
modules now appear in public Rustdoc. The application review is partial.
In `crates/hyperdrc/src/config.rs` reviewed the input type, loader and
threshold precedence. Checked the scalar adapter in
`crates/hyperdrc/src/assembly_policy.rs` and
`crates/hyperdrc/src/constraint_policy.rs`. These policy and configuration
reviews remain partial.

### Reproductions and decisions

- P6, P19, P30 and P35. JSON rule loading rounded
  `0.10000000000000001` to one tenth. A one-unit KiCad rectangle
  incorrectly passed a JSON width minimum of `1.00000000000000001`.
  The same command-line value failed the check as required. Enabled
  `serde_json` raw tokens in `crates/hyperdrc/Cargo.toml` and passed
  numeric spellings to the shared exact parser. Kept null distinct from
  zero, rejected nonnumeric tokens and tested wide integers, underflow,
  nested thresholds and CLI override precedence. Both input paths now
  report the narrow pad. An override of one passes. Reader input owns
  one raw token per parse. Loading still reads the entire file. A
  preconstructed JSON value cannot recover discarded digits.
- P6 and P37. The CLI accepted `1/3` but diagnosed `1/0` as an invalid
  decimal. Preserve the public string error type and include the scalar
  failure category and supported forms. Parsing retains the original
  spelling for a second parse during rule resolution. The generic CLI
  diagnostic still cannot be downcast to the scalar error.
- P9, P19 and P35. The file runner reported waiver governance as passed
  with zero findings alongside five active governance warnings. Complete
  each ordered record from the single post-match audit. Verify a waiver
  targeting its own missing-owner warning, a repeated check around an
  inapplicable native check, and an empty waiver set. The JSON comparison
  changed only governance status and finding count for the original case.
  The shared readiness algorithm and schema are unchanged.
- P37. Generated help contained 76 field and 167 variant placeholders.
  Checked the revised descriptions of all 100 arguments, 163 checks,
  eight report formats, two backends and four dialect choices. Verified
  round trips, the 141-entry selection fixture and the 160-check default
  plan excluding three legacy names. Check descriptions identify inferred
  roles and readiness proxies. A file check can run an empty input loop
  and appear as passed. Review applicability separately. The optional
  STRICT scalar helpers can return false for both opposite relations when
  ordering is unavailable. Follow consumers requiring a decision, including
  the final threshold comparisons in copper width readiness.

### Evidence and limits

Passed 108 selected library tests, 92 integration tests across five targets,
two README tests, three doctests, the basic example, CLI help, all-target
Clippy, both library documentation builds with warnings denied and
workspace formatting. The session waiver applies to full workflow checks.
The earlier release KiCad timing failure remains open.

Inspected expanded Clap value, command and argument implementations.
Checked field identities and types on both parse and update paths, 12 CLI
and six scalar test expansions, both new application tests and 11 rendered
passages. Fourteen removed comments per build were detected. Private
and hidden Rustdoc JSON excluding derived trait members recorded 291/291
and 292/292 CLI entries, 19/19 and 20/20 scalar entries, 9/400 and 9/427
application entries, and 2,427/4,187 and 2,501/4,643 library-wide entries
in ordinary and unit configurations respectively. Reviewed the local
deserialization fixture separately. The inventory omits test functions
and local items and counts placeholders elsewhere as attached prose.

P36. Six alternating process pairs per control gave byte-identical JSON
for equal, above-threshold, fractional and default-plan inputs. The Linux
development executable grew from 114,739,184 to 114,869,640 bytes.
The retained launch times and peak RSS samples cover development builds
on a shared host. No shipped size or speed conclusion follows.

Verified 37 files (90,150 bytes) on local evidence branch
`rustdoc-hyperdrc-cli-20261215` at `c92bc0cb88c8dbcb863a85f66816c4299c059429`.
The record digest is
`221feaf0f879817c94d3772b196f7e37b7bb6b1f922c1ac6eba54916fef4f0e9`.

## HyperDRC file applicability and coverage (15 December 2026)

On `52b944864` a release-notes-only input reported 154 passes in the
160-check default plan. A paste layer with no copper partner, two pairs
without a common copper index, and an edge check on a board without
Edge.Cuts also passed. Three new tests reproduced these cases. The first
fix misclassified the outline sanity check's direct warning. A second
fixture demonstrated that a valid front pair concealed a missing back
pair. Retained both controls and an Excellon-only job.

### Reviewed scope and decisions

Reviewed `crates/hyperdrc/src/readiness.rs` and
`crates/hyperdrc/src/app/coverage.rs` including status reasons, the
ordered runner, provenance, test expansions and aggregation. Reviewed
file dispatch, both board clearance helpers, Gerber role selection,
pair and index validation, layer loading and the text output path in
`crates/hyperdrc/src/app.rs`. The rest of that file remains partial.
Updated `crates/hyperdrc/src/cli.rs`, `crates/hyperdrc/README.md` and
`crates/hyperdrc/CHANGELOG.md`. Traced native blocking-count consumers in
`crates/hypercircuit/src/drc.rs` and `crates/hypercircuit/src/workflow.rs`.
The shared execution algorithm, record schema and native adapter are unchanged.

- P6, P9, P19 and P30. The file adapter now records which dispatches
  received targets independently of finding count. An empty loop yields
  no pass. A check that inspects a board may find zero relevant features.
  Direct diagnostics count toward the selection. The runner retains
  geometry uncertainty even if the adapter reports completion.
- An absent target can be inapplicable. Partial inferred pairs, missing
  partners in paste-to-mask joins, unavailable via evidence for selected
  paste and missing required outlines can make coverage uncertain.
  Explicit pairs define their own scope. Invalid pairs still fail.
  One Excellon drill allows aspect review. A second makes spacing
  applicable. Without an outline the drill clearance remains uncertain.
- P35 and P37. The notes-only run now has 157 inapplicable records, two
  failed content checks and one completed governance audit. The text
  summary reports gaps. JSON includes each reason. Process exit still
  follows run errors and active findings, so automation requiring
  conclusive coverage must inspect records separately. An explained skip
  is inconclusive and nonblocking under the existing shared policy.
- Applicability describes supplied targets. It does not establish parsing
  completeness, correct role inference, feature-level eligibility or
  certification of a manufacturing process. The shared runner relies on
  an append-only callback. An error can leave earlier findings in the
  sink. A successful callback that shortens it can panic during slicing.

### Evidence

All 163 selections and 184 calls into checks remained in source order.
Compared argument lists after normalizing whitespace, trailing commas
and the output sink. P36 comparisons across seven CLI fixtures used
four alternating process pairs each. Within-build JSON was byte stable.
Only prior pass statuses and associated reasons changed across builds.
Finding geometry, ordering, counts and diagnostics matched. Verified
six invalid pairs fail before publication. The Linux development CLI
grew from 114,869,640 to 114,917,728 bytes. Launch timings and peak RSS
are shared-host development samples. No release performance conclusion
or dynamic trace equivalence is inferred.

Passed 258 focused library tests, 92 integration tests, two README
tests and three doctests. Checked the basic example, CLI help, Cargo
package file list, all-target Clippy, public and private library docs
with warnings denied and workspace formatting. The session waiver
applies to full workflows. The earlier release timing failure remains open.

The first private inventory found the three disposition reason fields
undocumented. Documented them and reran the checks. Including hidden items
and excluding derived trait members, the ordinary and unit inventories
showed 47/47 and 48/48 for readiness, 17/17 for the coverage module in
both configurations, and 49/400 and 50/427 in the application file.
Library totals were 2,490/4,204 and 2,566/4,660. Checked eight rendered
passages and 19 deleted-comment controls per build, including each reason
field. Attached prose counts include placeholders elsewhere.

Verified 30 files (85,003 bytes) on local evidence branch
`rustdoc-hyperdrc-coverage-20261215` at `a4d697d81abdd7d424b5874de70bf08e9d73ecfe`.
The record digest is
`a7bf5ee81b661ea27a2486f76166452f492b1ae122fd4dc49696d5d5433d2c57`.

## HyperDRC layer evidence and copper width (15 December 2026)

On `0a3936997`, filtering a single front pad to `B.Cu` produced passes
for width and net intent. A copper-only Gerber passed mask and legend
checks. Two front masks led the automatic legend checks to use copper
and issue two findings. The board width and high-current checks both
reported a definite shortfall when STRICT could not order a unit span
against one plus an unresolved trigonometric zero. A failed projection
of the middle of three anchors replaced the entire result with a single
board-level uncertainty. Two test-only patches each reproduced five
failures, exercising each width check first in turn.

### Reviewed scope and decisions

Reviewed all of `crates/hyperdrc/src/checks/measurements.rs`, covering
drill proxies, open and closed point predicates, existential decisions,
native bounds and distance, finite report output and the material
contour chord proxy. Traced the strict guards, comparison and native
contour selection through `crates/hyperdrc/src/region/operations.rs`,
`crates/hyperdrc/src/checks/distance/native.rs` and
`crates/hypercurve/src/bezier_region.rs`. A declined line/arc view
permits the envelope fallback. A failed construction does not.
Reviewed both width functions, witness, layer and power filters,
ten width tests and supporting fixtures in
`crates/hyperdrc/src/checks/board.rs`. Other consumers remain partial.

Reviewed `crates/hyperdrc/src/app/coverage.rs` and revisited the
individual layer and pairing paths, direct and cached selections and
regressions in `crates/hyperdrc/src/app.rs`. Updated the corresponding
options in `crates/hyperdrc/src/cli.rs`, the filter field in
`crates/hyperdrc/src/config.rs`, `crates/hyperdrc/README.md` and
`crates/hyperdrc/CHANGELOG.md`. The shared execution schema, geometry
uncertainty mapping and native adapter are unchanged.

- P6, P8, P9, P19 and P30. Compare the shorter axis-aligned envelope
  span to zero and then to the threshold. Require a strict ordering
  before reporting a narrow feature. Equality passes. An undecided
  comparison or failed report anchor produces a layer-specific refusal
  and leaves other findings in order. The tests use both ordinary and
  approximate preview callers, retry with an exact limit and check
  finite anchors on either side of an unprojectable one. The envelope
  cannot certify local neck width or current capacity.
- P35 and P37. The file adapter checks the requested copper names
  against populated layers on each board when a check consumes the
  filter. It reports the first missing board/name pair, keeping findings
  from matched layers. A declared empty layer can cause the same
  uncertainty as a typo. The check does not validate the source layer
  table. Direct board queries still filter features by name.
- Automatic standalone fallback uses unrecognized artwork without
  individual role assignments. Pair lists remain independently scoped.
  Automatic legend pairing requires an unambiguous same-side mask if
  present. Copper remains eligible where there is no same-side mask.
  The all-pairs overlap default remains unchanged. Generic artwork
  still requires human review of the selected role.

### Evidence

P36 comparisons used four alternating process pairs on each of 18 CLI
fixtures. JSON was byte stable within each build. Verified the expected
coverage changes and removal of the two wrong-blocker findings, with
all other fields preserved. Six malformed pairs failed before reporting.
The Linux development CLI grew from 114,905,224 to 114,931,040 bytes.
Source checks retained 163 selections, 184 check calls and 99 direct
or cached copper selections in order. These are static counts. Shared
host samples do not establish release cost or dynamic trace equivalence.

Passed 340 focused library tests, 92 integration tests, two README
tests and three doctests. Checked the basic example, CLI help, package
list, workspace formatting, all-target Clippy and public and private
library docs with warnings denied. The owner's full-workflow waiver
applies. The prior release timing failure remains open.

Including hidden items and excluding derived trait members, the ordinary
and unit inventories each showed 15/15 for measurements and 20/20 for
application coverage. Board showed 36/96 and 41/110. Application showed
48/399 and 49/426. Library totals were 2,504/4,207 and 2,585/4,663.
Checked the expanded width and file coverage tests, 12 rendered passages
and 34 deleted-comment controls per inventory. Counts elsewhere include
placeholders. Full semantic review remains open.

Verified 29 files (127,730 bytes) on local evidence branch
`rustdoc-hyperdrc-layers-20261215` at `034215ce76337bf922ac3229bb5b10731bc8b2a4`.
The record digest is
`7e8b0fc7dab7a13f8749c8a89f2f9aca516f69d8b0b89a803686fe75f96bfe6d`.

## HyperDRC differential pairs and net constraints (15 December 2026)

On `c81bd6cb9` a 4 mm segment paired with a 2 mm segment passed a
1 mm skew limit configured only on the positive or only on the negative
side. Adding a length limit to the opposite class changed the result.
Two matching positive classes produced 6 mm skew and repeated the
positive anchor. A `1e400` pair search radius panicked during projection.
Two test patches each reproduced six failures. Separate spacing tests
reproduced panics ordering clearance and pair search thresholds.

### Reviewed scope and decisions

Reviewed `crates/hyperdrc/src/checks/differential.rs`,
`crates/hyperdrc/src/checks/differential/vias.rs`,
`crates/hyperdrc/src/checks/net_scope.rs` and
`crates/hyperdrc/src/checks/spatial/envelope.rs` throughout. Traced
the native region index in `crates/hyperdrc/src/checks/spatial.rs`,
net width, length, pair spacing and clearance in
`crates/hyperdrc/src/checks/constraints.rs` and their configuration in
`crates/hyperdrc/src/constraint_policy.rs`. Updated the check index,
crate README and changelog. Review of the larger files remains partial.

- P6, P9, P19 and P30. Positive contributions, minima and rule limits
  require checked decisions. A missing segment measurement blocks the
  affected aggregate. The inferred checks request warning coordinates
  only when needed and keep independent findings. Width uses the smaller
  axis-aligned span. The length proxy uses the longest material endpoint
  chord or, without a line or arc view, the larger span. Neither measures
  local constrictions or electrical delay. Via checks compare centers.
- P35 and P37. Inferred names use conventional suffixes. Configured
  classes use the named pair and role. A matching skew rule on either
  role needs both sides. Use the smallest applicable maximum. Count each
  source ordinal once per pair and role, keeping distinct coincident
  features. Region windows use closed anchor tests. A proved exclusion
  can resolve an undecided edge and another window can prove inclusion.
  The first star splits independent prefix and suffix tests, which can
  overlap. Later stars are literal.
- Search uses outward native enclosures. When the larger scheduling
  threshold is undecided, a sum of nonnegative radii bounds both.
  Missing bounds or an unprojectable radius retain candidates. A
  separate comparison decides the rule. Inferred pair spacing includes
  equality and measures boundary distance even for nested regions.
  Wide shared cells initially retained a provably separated neighbor.
  The regression now also checks later candidates against exact closed
  overlaps at several scales.
- Consolidated 21 refinement denial setups from 20 files into test
  support in `crates/hyperdrc/src/lib.rs`. Verified all 43 prior calls,
  retaining three typed assertions and strengthening 18 setups to
  require the same typed refusal. This check covers the fixture edits
  only. The other test modules retain their existing review status.

### Evidence

P36 comparisons used four alternating process pairs for each of 11 CLI
fixtures. JSON was stable per build and agreed across builds for seven
controls. Checked coverage status, counts, anchors and skew in the four
corrected cases. The Linux development CLI grew from 114,918,984 to
115,222,792 bytes. On 102 sparse segments the first native search raised
mean logged spacing time from 3 to 15 ms. After rejecting separated
closed boxes with outward sums, 12 new alternating pairs averaged 2.9
and 2.0 ms for spacing, 119.0 and 117.2 ms including process launch.
Outputs matched byte for byte. Rounded development timings on a shared
host cannot establish release performance or dispatch equivalence.

Passed 904 focused library tests, 92 integration tests, two README
tests and three doctests. Checked the basic example, CLI help, package
list, workspace formatting, all-target Clippy and public and private
library docs with warnings denied. The owner's full-workflow waiver
applies. The earlier KiCad release timing failure remains open.

Including hidden items and excluding derived trait members, ordinary
and unit inventories showed 22/22 and 27/27 for differential, 11/11
each for vias, 15/15 and 17/17 for net scope and 12/12 each for the
envelope index. Documented two initially missed named re-exports.
Checked 29 expanded differential tests and six scope tests, nine
rendered passages and 33 deleted-comment controls per inventory.
Library totals were 2,594/4,184 and 2,681/4,629. Attached prose counts
elsewhere include placeholders. Full semantic review remains open.

Verified 41 files (377,913 bytes) on local evidence branch
`rustdoc-hyperdrc-pairs-20261215` at `fdfccb3f940de237fbcea8dd2bb882f80e0cdeb0`.
The record digest is
`c7455c924e3d06e5e3b741a45eea9e0d9b70368e65acd419b6eb3c6447130287`.

## HyperDRC power support and teardrop evidence (15 December 2026)

On `1ac60599e` both power searches panicked on a `1e400` mm radius.
The CLI accepted that exact net clearance and then exited 101 on either
check. Power entry and teardrop checks treated undecided unit width
comparisons as definite shortfalls. Unavailable support could produce
both uncertainty and an absence warning. A failed report anchor lost
the other two warnings in a three-feature query. The first test patch
reproduced eight failures. A second pass exposed unnecessary queries
for disabled pad rules and segments without applicable lands.

### Reviewed scope and decisions

Reviewed all of `crates/hyperdrc/src/checks/power_integrity.rs` and
`crates/hyperdrc/tests/power_integrity.rs`. Reviewed teardrop selection,
overlaps, seven tests and fixtures in `crates/hyperdrc/src/checks/board.rs`.
Rechecked its shared width, layer and net selection helpers. Traced
`crates/hyperdrc/src/app.rs` dispatch, `crates/hyperdrc/src/cli.rs`
check descriptions and report filtering in
`crates/hyperdrc/src/geometry/violations.rs`. These files remain partial.
Updated `crates/hyperdrc/src/checks/README.md`,
`crates/hyperdrc/README.md` and `crates/hyperdrc/CHANGELOG.md`.

- P6, P9, P19 and P30. Schedule by native shape enclosures, keeping
  candidates on unavailable bounds or an oversized radius. Test ground
  return and same-net support by closed boundary distance. A proved
  alternative settles existence after an undecided candidate. Without
  a witness, retain the failure on the affected layer. A proved
  nonpositive entry threshold or zero required vias disables warnings.
  Ground exclusions take precedence over power hints. Net names and
  envelope widths cannot certify electrical behavior.
- Check same-layer, same-net teardrop candidates before ordering
  the positive segment width. Require a strict shortfall and a strict
  component area excess. Project locations only for reportable overlap.
  A failed intersection, area decision or anchor leaves neighboring
  findings in order. The report still uses projected output coordinates.
- P35. Added eleven unit tests and one CLI test. Cases include threshold
  equality, nested boundaries, distant copper, overlapping power and
  ground hints, preview callers, failed geometry, warmed queries under
  denial and retry. Checked unchanged bodies of 249 board tests and
  nine power tests, the shared selector bodies and the width predicate
  sequence. The CLI fixture exercises both radii and both sides of
  one via. The package list excludes integration tests.

### Evidence

P36 comparisons used four alternating pairs per KiCad fixture. All eight
ordinary fixtures had byte-identical JSON across both builds. For the
100-pad sparse case, mean development process time was 129.2 and
125.0 ms, with peak child RSS of 39,560 and 39,208 KiB. The Linux CLI
grew from 115,210,280 to 115,239,912 bytes. Shared-host measurements
do not establish release performance or dynamic dispatch counts. At
`1e400`, the revised CLI completed with zero entry warnings and one
return warning for the back layer. The old panics exclude a matched
timing comparison on that input.

Passed 964 focused library tests, 93 integration tests, two README tests
and three doctests. Checked the basic example, CLI help, package list,
workspace formatting, all-target Clippy, the new integration target's
Clippy pass and both public and private library docs with warnings
denied. The owner's full-workflow waiver applies. The earlier KiCad
release timing failure remains open.

Including hidden items and excluding derived trait members, the ordinary
and unit inventories showed 4/4 and 12/12 for power integrity, 38/97
and 44/112 for board, and 2,597/4,174 and 2,693/4,622 overall. The
integration inventory showed 1/1. Checked all 17 expanded power tests,
seven teardrop tests, the expanded CLI regression, six rendered passages
and 12 ordinary and 20 unit deleted-comment controls. The first expansion
needed Cargo's binary path for the integration fixture. The retained
inventory recovers it from the compiler invocation. Counts elsewhere
include placeholders. Full semantic review remains open.

Verified 35 files (222,539 bytes) on local evidence branch
`rustdoc-hyperdrc-power-20261215` at `1254e257f7d8819cd256fee41d23e80846b0e079`.
The record digest is
`4c83cff4df9f50ef934a5f9cea9d657d33679e34a566e08db4f2aac21890a409`.

## HyperDRC native widths and shared region views (15 December 2026)

On `f634f57e3` four new width witnesses failed. A wide display ring
concealed a thin exact rectangle. Long edges excused complete removal
of a diamond of width `4/√5` at a 1.9 limit. A chord view missed disk
diameter equality, and the shortcut could accept a comparison without
an order. Two more failures reproduced separate component and projection
work when cold owners were cloned across layers. An intermediate chord
bound missed width equality on a 2.25 by 2 capsule. The original copper
timer also passed in 0.00 seconds with required archives and no extractor.

### Reviewed scope and decisions

Reviewed all of `crates/hyperdrc/src/checks/layer/width.rs` and
`crates/hyperdrc/src/geometry/violations.rs`. In
`crates/hyperdrc/src/checks/layer.rs` reviewed copper and legend width
screening, minimum bounding dimensions, their fixtures and the timing
helper. Reviewed the fixture catalog, extraction, failures and smoke
dispatch in `crates/hyperdrc/src/app.rs`. Traced the component and
projection caches through `crates/hyperdrc/src/lib.rs`,
`crates/hyperdrc/src/region/projection.rs`,
`crates/hyperdrc/src/region/projection_regressions.rs` and
`crates/hyperdrc/src/region/handoff_regressions.rs`. Followed their
callers through `crates/hyperdrc/src/geometry.rs`,
`crates/hyperdrc/src/geometry/region.rs` and
`crates/hyperdrc/src/kicad/model.rs`. This adds only partial review
of those files. Updated `crates/hyperdrc/src/checks/README.md` and
`crates/hyperdrc/CHANGELOG.md`.

- P6, P11, P16 and P19. Require one native material contour without
  holes for the convex shortcut. Use the exact disk diameter or prove
  one consistent tangent revolution, checking joins and arc direction.
  For smooth convex boundaries, twice the least arc radius is a lower
  bound by integrating the normal displacement over half a turn.
  Inscribed chord widths supply a second sufficient bound. A declined
  proof leaves the existing checks available. Remove the report-ring
  edge and area tolerance exemption. Count native boundary fragments
  for the 256-fragment copper opening gate. A retained candidate still
  requires review. These checks work per supplied profile and can
  receive overlapping authored inputs. They do not prove a minimum
  local width for the combined fill.
- P4, P9, P10 and P30. Share successful component and report views
  across clones while retaining occurrence order, independent diagnostics
  and current budget checks. Replacement detaches the changed owner.
  A failed projection leaves its report cell unset. Concurrent cold
  requests can duplicate work. No persistent board cache was added.
- P35. Added seven width tests and two clone tests. The new fixture
  regression runs the actual copper timer with extraction unavailable.
  The timer now shares the smoke board catalog and extraction checks,
  and owns a temporary directory that also cleans up on unwind. Only
  missing optional archives can skip. Both board names, selected copper
  layers, 60 second check interval and 120 second smoke limit remain.

### Evidence

P36 and P37. Ran the required-archive KiCad release smoke test on both
boards. Linux worker time was 151.936 seconds before, 133.159 seconds
after the geometry changes and 132.906 seconds with the shared fixture
loader. All three runs exceeded 120 seconds. Gerber smoke and front/back copper timing passed.
The latter excludes parsing and aggregation and discards findings.
A separate baseline probe spent 48.261 and 10.027 seconds aggregating
the two boards. A per-feature probe completed CPArti and was stopped
during HVP109A after expensive later pads. That probe continues past
the normal layer failure and does not establish smoke completion.

The release CLI with JSON and findings allowed produced byte-identical
reports before and after. CPArti retained 12 active findings, HVP109A
201 including three uncertain copper differences on B.Cu, F.Cu and
In1.Cu. An initial comparison glob also picked up a transient timer
file after both boards completed. Repeated with the two explicit paths.
Wall seconds were 89.087 and 53.240 before, 78.098 and 46.929 on the
repeat. Peak RSS in KiB changed from 865,024 and 255,288 to 864,976
and 255,544. The release executable grew from 46,638,520 to 46,733,056
bytes. Kept the extra code for the corrected decisions and shared views.
These are shared-host observations with warm filesystem caches. No
universal speedup or geometric completion claim follows.

Passed 976 selected unit tests, 106 downstream tests including native
aggregation and memory, the power CLI test, two README tests, three
doctests, example and help runs, formatting, all-feature all-target
HyperDRC Clippy, public and private Rustdoc with warnings denied, package
listing and diff checks. Rustdoc initially overflowed inferring the
feature grid's unwind traits through the shared views. Raised only the
documentation recursion limit to 256 and checked both rendered traits.
Full workflow validation remains waived for this session.

Including hidden items and excluding derived trait members, ordinary
and unit inventories showed 11/11 in the new width module, 5/5 and
7/7 in violations, 13/13 in projection, 56/140 and 58/145 in layer
and 2,612/4,174 and 2,723/4,621 overall for HyperDRC. Checked the
expanded 13 width, 14 projection and three fixture tests, four rendered
passages and 61 deleted-comment controls. Counts include placeholders
elsewhere. Repository-wide semantic review remains open.

Verified 65 files (212,981 bytes) on local evidence branch
`rustdoc-hyperdrc-width-20261215` at `317a5a6af2dcefe00224126fb9949431a88996eb`.
The record digest is
`bcf2ae355be6f29db3ef2eea3b2849488a006e8999e5f7f6a2aed3e6e802884f`.

## HyperDRC native unions and rectangular outlines (15 December 2026)

On `2e507c327` four aggregation regressions and three outline regressions
failed. Union with empty material lost a split boundary definition.
Aggregation rebuilt a covering rectangle. An approximate admission
that collapsed a positive cap of height `2^-1024` could pass strict
emptiness and board aggregation. The outline shortcut accepted a diamond,
a disk with a square report and a rectangle with distinct X extrema
rounding to the same binary64 value. The diamond hid a drill outside
the board. The existing Boolean gateway guard also caught a direct
teardrop intersection.

### Reviewed scope and decisions

Reviewed all of `crates/hyperdrc/src/checks/outline.rs`,
`crates/hyperdrc/src/geometry/rectangle.rs`,
`crates/hyperdrc/src/geometry/region.rs`,
`crates/hyperdrc/src/kicad/model.rs`,
`crates/hyperdrc/src/region/operations.rs`,
`crates/hyperdrc/tests/native_aggregation.rs` and
`crates/hyperdrc/tests/native_aggregation_memory.rs`.
Reviewed the owner checks in `crates/hyperdrc/src/lib.rs`, geometry
exports in `crates/hyperdrc/src/geometry.rs`, the intersection gateway
and guard in `crates/hyperdrc/src/checks/mod.rs` and teardrop consumers
in `crates/hyperdrc/src/checks/board.rs`. Followed panel and drill
callers in `crates/hyperdrc/src/checks/mechanical.rs` and
`crates/hyperdrc/src/checks/drill.rs`. Those reviews remain partial.

For P4, P6, P9–P11, P13, P16, P19–P20, P30 and P35–P37, PCB decisions
require strict admission even before empty and repeated-owner identities.
Native export checks construction and work limits and carries inherited
qualification into the caller's policy. The regressions cover empty and
nonempty qualified results, selected and excluded layers, policy changes,
denial, retry, holes, a protruding disk and a strip extending `2^-56`
beyond a proposed cover. Report occurrences remain in source order.

A single hole-free loop of four alternating nonzero horizontal and
vertical lines proves a rectangle. Outline culling also requires lossless
finite extrema. Aggregation can reuse a rectangle containing every
certified envelope. When all nonempty inputs are rectangles, consecutive
boxes spanning the same closed interval on one axis can merge if their
other intervals meet. Each merge removes one pending box. Hypercurve
regularizes the remaining contours. Gaps, missing corners and uncertain
comparisons cannot justify merging. The teardrop regression now checks
the failed operation and anchor label alongside both independent findings.

### Evidence and limits

The original panel fixture was still running after four minutes
in release mode. Its timer covers only the check after construction.
We stopped superseded runs while that case was outstanding. New
controls require two arrangement inputs from 1,001 rectangles and check
exact area, membership, detached material, report order and a gap of
`2^-53`. The original panel check and two
construction tests then took 1.31 s together in debug. The allocation
test observed 13,092 and 32,636 retained requested bytes for 16 and 64
inputs. An initial parallel dense pad timer failure passed in isolation,
in the six-thread debug selection and in release.

In the preceding record the required KiCad smoke worker took 132.906 s.
The unchanged 120 s limit passed in release and in a separate run
lasting 77.26 s including harness overhead. The two release CLI reports
matched the base bytes with 12 and 201 findings. Three HVP109A width
differences remain uncertain. CPArti aggregation dropped from 47.467 s
to 0.501 s in separate sampled processes. Three layers had covering
zones. In2.Cu had a protruding feature. Boundary counts matched on all
five layers. The [tradeoff ledger](feature-tradeoffs.md) includes both
complete CLI observations and the higher HVP109A time and RSS. These
are shared-host observations for the named inputs.

Passed 1,081 selected debug tests, 24 aggregation and memory tests,
two README tests, three doctests, example and help runs. The all-feature
HyperDRC release suite passed 1,655 library tests, 119 integration
tests, five performance atlas example tests and three doctests. All
three required fixture timers passed.
Six Hypercircuit Easyduino snapshots and the check plan passed. Also
passed all-target HyperDRC Clippy, public and private Rustdoc with
warnings denied, formatting, package listing and diff checks. Full
workspace workflows remain waived for this session.

With hidden items included and derived trait members excluded, ordinary
and unit inventories recorded 2,628/4,179 and 2,744/4,626 for HyperDRC.
The five fully reviewed source files had no missing items. Both
integration files recorded 10/10. Checked expanded comments on 23
aggregation tests, the allocation test, two region tests, eight outline
tests, 14 projection tests, the gateway and teardrop regressions and
two README tests. Six rendered passages and 43 comment removal controls
passed. Counts elsewhere include placeholders and partial reviews.

Verified 69 files (435,545 bytes) on local evidence branch
`rustdoc-hyperdrc-aggregate-20261215` at `ef7d5fbf7cf6f1bc6759bb6c27fd966ec4803e50`.
The record digest is
`92cb92b8b657c1b3050c76d850466b5acbcc55741993d45b4209bba2cce39537`.

## HyperDRC drill checks and spatial queries (15 December 2026)

On `5d730da3e` eleven new checks failed. A finite native radius of
`1e400` caused both drill clearance and gold-finger review to panic
through the CLI. A center at `1e308` and clearance of `1.1e308`
projected separately, but adding the bounds lost an enclosed unit pad.
Further controls exposed lost findings in drill spacing, plating and
table comparisons. During revision a plated slot exemption skipped a
later comparison and a coarse grid cell admitted a detached candidate.
The permanent suite adds 19 unit tests and one CLI test.

Reviewed the following files through their private helpers and tests
under P4–P6, P8–P11, P13, P16, P19, P20, P30 and P35–P37.

- `crates/hyperdrc/src/checks/drill.rs`
- `crates/hyperdrc/src/checks/drill/plating.rs`
- `crates/hyperdrc/src/checks/drill_native_regressions.rs`
- `crates/hyperdrc/src/checks/spatial.rs`
- `crates/hyperdrc/src/checks/spatial/drill.rs`
- `crates/hyperdrc/src/checks/spatial/envelope.rs`
- `crates/hyperdrc/tests/drill_clearance.rs`

Partial review covered the gold-finger check and its consumers in
`crates/hyperdrc/src/checks/board.rs`, exports in
`crates/hyperdrc/src/checks/mod.rs`, drill radius and distances in
`crates/hyperdrc/src/checks/measurements.rs` and
`crates/hyperdrc/src/checks/distance/native.rs`, the shared index in
`crates/hyperdrc/src/checks/assembly/testpoint.rs`, dispatch in
`crates/hyperdrc/src/app.rs` and checked evaluation in
`crates/hyperdrc/src/region/operations.rs`.

Both keepouts use validated native radii. The index retains candidates
without usable bounds and rejects proved axis gaps while retaining
tangency. Report markers require finite coordinates only for hits.
Gold-finger contact includes equality. Clearance requires a regularized
component above the minimum area. The nominal ring estimate uses the
nearest eligible copper anchor and an equal-area circle. It cannot
establish containment. Unresolved ordering and threshold comparisons
remain explicit. Independent hits survive local failures. Exhaustion
of the shared evaluation budget still rejects the overall result.

The all-feature HyperDRC release suite passed 1,801 tests including
the mandatory complex fixtures and three doctests. The subsequent CLI
test passed separately in debug and release. Also passed 424 selected
debug tests, seven downstream Hypercircuit checks, the README tests,
basic example, CLI help, package listing, workspace formatting,
all-target all-feature HyperDRC Clippy and warning-denied public and
private Rustdoc. The owner waived full workspace validation. Seven
paired trials produced identical finding JSON on the ordinary board.
See [feature tradeoffs](feature-tradeoffs.md) for timings and memory.

The library inventories recorded 2,681/4,181 ordinary and 2,819/4,630
unit items with comments, including hidden items and excluding derived
trait members. The seven fully reviewed files had no missing items in
their applicable inventories. Checked expanded comments for 10 drill,
40 drill regression and 12 spatial tests, the CLI regression, gateway
and teardrop tests and two README tests. Ten rendered passages and
116 comment removal controls passed. Other files remain open.

Verified 50 files (585,322 bytes) on local evidence branch
`rustdoc-hyperdrc-drill-20261215` at `96879df8c933ec19f7603073207c5a95371d6382`.
The record digest is
`57f063bb270e70b3b516441138a130de7789fea769aefe18992168d9512519ec`.

## HyperDRC disk reviews and edge bands (15 December 2026)

On `760bc4ada` all 14 initial regressions failed. Eight check modules
assumed every native search radius had a finite binary64 projection.
A remote hole could require a marker even without a hit. One missing
pad marker could erase neighboring findings. Mechanical sorting
panicked on an undecided diameter order. The baseline CLI reported
a disk of projected area 3.140174967645764 for a unit zone at an area
cutoff of one. At 0.99 both builds reported the unit square. At one
the revised CLI correctly reported no overlap above the cutoff.
With net clearance `2.5e399`, RF review at four times that distance
changed from CLI exit 101 to one unit-area finding on F.Cu.

Reviewed these files through their private items and applicable tests
under P4–P6, P8–P11, P13, P16, P19, P20, P30 and P35–P37.

- `crates/hyperdrc/src/checks/drill/keepout.rs`
- `crates/hyperdrc/src/checks/drill_native_regressions/keepout.rs`
- `crates/hyperdrc/src/checks/mechanical/bonding.rs`
- `crates/hyperdrc/src/checks/outline.rs`
- `crates/hyperdrc/tests/drill_clearance.rs`

Partial review covered disk callers, layer and net selection, native
radius consumers and boundary culling in
`crates/hyperdrc/src/checks/assembly.rs`,
`crates/hyperdrc/src/checks/board.rs`,
`crates/hyperdrc/src/checks/thermal.rs`,
`crates/hyperdrc/src/checks/mechanical.rs`,
`crates/hyperdrc/src/checks/return_path.rs`,
`crates/hyperdrc/src/checks/safety.rs`,
`crates/hyperdrc/src/checks/rf.rs` and
`crates/hyperdrc/src/checks/signal.rs`. Rechecked the shared drill
gateway in `crates/hyperdrc/src/checks/drill.rs`, enclosure conversion
in `crates/hyperdrc/src/region/projection.rs` and zone parsing in
`crates/hyperdrc/src/kicad.rs`. Checked the RF rule's CLI multiplier
in `crates/hyperdrc/src/app.rs`.

Strict rectangle rejection is sound with a certified upper margin.
Each side uses a single rounded sum or difference. A representable
bound strictly beyond that rounded result also clears the exact
threshold by monotonicity. Equality stays eligible. The old conversion
assumed finite representability. Native upper enclosures now disable
finite rejection on refusal. Outside corners use independent axis gaps.

Plane and press-fit warnings require an intersection component strictly
above the area limit. Component, thermal and solder review retain
boundary contact. Mounting review also checks a second distance band.
A follow-up test caught a signed shrink applied twice in scheduling.
The query now covers the entire disk. Another failure isolated a lost
warning on either side of an unreportable bonding marker. Unresolved
display ordering falls back to source order. Per-hole and per-pair
failures keep attribution. Shared budget exhaustion rejects the review.
The permanent suite adds 21 unit tests and one CLI regression.

HyperDRC passed 1,824 all-feature release tests with the mandatory
complex fixtures, 514 selected debug tests, both CLI cases, both README
tests, three doctests, warning-denied public and private Rustdoc and
all-feature all-target Clippy. Workspace formatting and seven downstream
Hypercircuit checks passed. An initial test assumed a tight one-ulp
enclosure for non-dyadic rationals. The implemented bound encloses
leading words and can be wider. The corrected test checks the exact
decimal against the lifted upper endpoint and tightness for a separate
representable dyadic. The owner waived full workspace checks.
[Seven paired trials](feature-tradeoffs.md) matched all 120 ordinary
findings byte for byte. The linked release CLI grew by 23,496 bytes.

Library Rustdoc inventories recorded 2,702/4,187 ordinary and
2,847/4,643 unit items with comments, including hidden items and
excluding derived trait members. The five reviewed files had no gaps
in the applicable inventories. Checked 91 expanded unit test comments
in drill, spatial and outline modules plus two gateway and teardrop
controls, both CLI tests and two README tests. Eight rendered passages
and 66 comment deletion controls passed. The library audit remains open.

Verified 39 files (289,614 bytes) on local evidence branch
`rustdoc-hyperdrc-disk-20261215` at `0829398e52c917c517753c46b45a5e1dba6c2cd8`.
The record digest is
`9f5a8f6d1cd7712b1abdecea34f85696f71ed46009f6103562ccadd8446f1b0f`.

## HyperDRC point spread and thermal checks (15 December 2026)

On `877bcce90` all 11 existing spread and distribution tests passed.
All 17 new cases reproduced defects. Undecided X or Y order could
panic. Missing turn or threshold decisions could produce warnings.
Even passing fields could require a finite marker. A single unusable
anchor or region could erase independent thermal findings. These changes
cover P4–P6, P8–P11, P13, P16, P19, P30 and P35–P37 for the retained
board model.

Reviewed these files through their private helpers and applicable tests.

- `crates/hyperdrc/src/checks/spread.rs`
- `crates/hyperdrc/src/checks/thermal.rs`
- `crates/hyperdrc/src/checks/thermal/vias.rs`
- `crates/hyperdrc/src/checks/thermal/copper_area.rs`
- `crates/hyperdrc/src/checks/measurements.rs`
- `crates/hyperdrc/src/checks/drill_native_regressions/spread.rs`

Rechecked the shared fallible merge caller in
`crates/hyperdrc/src/checks/drill/keepout.rs`, native enclosures in
`crates/hyperdrc/src/checks/spatial.rs` and
`crates/hyperdrc/src/checks/spatial/envelope.rs` and test registration in
`crates/hyperdrc/src/checks/drill_native_regressions.rs`. Partial review
of `crates/hyperdrc/src/checks/mechanical.rs` covered hardware eligibility
and distribution. Checked layer and net selection in
`crates/hyperdrc/src/checks/board.rs` and the CLI multipliers in
`crates/hyperdrc/src/app.rs`.

Both distribution rules use one strict monotone hull and rotating
calipers. Signed area changes advance the opposite support. Parallel
edges require checking both ends for deterministic tied witnesses.
Tests compare all 512 subsets of a three by three grid with independent
integer distances and repeat with reversal and duplication. Further
cases cover algebraic coordinates, superrange translations, unknown
support and distance orders, tied markers, detached anchors, shared
denial and retry. The suite adds 23 tests. The KiCad CLI accepted a
quarter-unit via spread at equality and warned for a clearance just
above one sixteenth. Both releases agreed on all four CLI cases.

The first thermal correction missed two existing sparse-field time
limits. The grid retained every via on oversized queries. Outward axis
filters now remove certified gaps before exact membership. The first
release run also caught a board-source receipt changed to a layer in
`crates/hyperdrc/src/checks/fixture_access_regressions/certification.rs`.
Restored board attribution for the copper-area proxy and checked both
independent warning markers and their layers in the new regression.
No existing assertion or time limit changed.

HyperDRC passed 1,847 all-feature release tests with mandatory complex
fixtures, 588 selected debug tests, two CLI tests, two README tests,
three doctests, warning-denied public and private Rustdoc and all-target
all-feature Clippy. Workspace formatting and seven downstream Hypercircuit
checks passed. The owner waived full workspace checks. In
[seven paired trials](feature-tradeoffs.md), all three findings matched
byte for byte. The convex hardware fixture median fell from 11.036 to
0.469 ms. The linked CLI shrank by 73,864 bytes.

Library inventories including private and hidden items and excluding
derived trait members found comments on 2,723/4,184 ordinary items and
2,882/4,645 unit items. The six reviewed files had no applicable gaps.
Checked 55 expanded tests across spread, thermal and spatial modules,
the Boolean gateway guard, both CLI and both README tests. Eight public
and 13 private rendered passages and 105 comment removal controls passed.
These checks leave the wider library audit open.

Verified 43 files (323,349 bytes) on local evidence branch
`rustdoc-hyperdrc-spread-20261215` at `d6fe0ee9a47dbbb26685f35259e5c13c025c1a68`.
The record digest is
`490e7db72b4e7611d233832ad6f1c06364e4df6093f4f83d5bb4d2f758fa0ef5`.

## HyperDRC assembly and registration (15 December 2026)

On `63662835c` the 73 selected tests passed. The KiCad CLI treated an
unnamed square of side `0.4999999999999999999999999999` as a second
target, hiding the missing fiducial. Independent rational comparisons
also found both orientations just below the aspect limit misclassified.
Eleven of the first twelve new unit cases failed on that revision.
The optical versus coating contact control already passed.

Reviewed these files line by line for native decisions, failure scope,
source attribution and reporting under P4–P6, P8–P11, P13, P16, P19,
P30 and P35–P37.

- `crates/hyperdrc/src/checks/assembly.rs`
- `crates/hyperdrc/src/checks/assembly/registration.rs`
- `crates/hyperdrc/src/checks/assembly/pairs.rs`
- `crates/hyperdrc/src/checks/assembly/keepout.rs`
- `crates/hyperdrc/src/checks/dense_pad/cluster.rs`
- `crates/hyperdrc/src/checks/dense_cluster_regressions.rs`
- `crates/hyperdrc/src/checks/dense_cluster_regressions/assembly.rs`
- `crates/hyperdrc/tests/fiducial.rs`
- `crates/hyperdrc/tests/diagnostic_formatting.rs`

Rechecked the eligibility predicate and consumers in
`crates/hyperdrc/src/checks/measurements.rs`,
`crates/hyperdrc/src/checks/dense_pad.rs` and
`crates/hyperdrc/src/checks/dense_pad/spacing.rs`, net hints in
`crates/hyperdrc/src/checks/board.rs` and drill selection in
`crates/hyperdrc/src/checks/drill/keepout.rs`. Followed shared failure
handling in `crates/hyperdrc/src/checks/mod.rs` and
`crates/hyperdrc/src/checks/thermal.rs` and rule registration in
`crates/hyperdrc/src/app.rs`. These focused checks leave the remaining
callers and the rest of the library open.

Both consumers now compare native spans with the inclusive interval
[0.5, 2.5] and require each span to reach three quarters of the other.
A proved exclusion settles the decision even if another comparison
failed. Unresolved roles or tooling diameters cannot certify a count.
The pair checks stream candidates from outward bounds. Optical review
includes contact. Coating requires overlap above the area filter.
Passing geometry needs no projected marker. Local failures preserve
independent findings while denial of shared work rejects the batch.

Added 16 unit tests and an eight-case CLI test. All seven independent
KiCad probes now agree with the rational expectations. The first release
run caught dropped scalar diagnostics. Restored them and expanded the
trace test from four to nine rules. Diagnostic field names and progress
counters changed with pair traversal. Public check paths remain stable.

HyperDRC passed 1,864 all-feature release tests with mandatory complex
fixtures, 511 selected debug tests, four integration tests, three
doctests, warning-denied public and private Rustdoc and all-feature
all-target Clippy. Workspace formatting and seven downstream Hypercircuit
checks passed. The owner waived full workspace checks. Both
[paired series](feature-tradeoffs.md) matched all 24 findings byte for
byte. Keepout medians and peak RSS rose in both series on the shared
host. The release CLI shrank by 40,912 bytes.

Inventories including private and hidden items and excluding derived
trait members found comments on 2,773/4,190 ordinary library items and
2,971/4,657 unit items. The nine reviewed files had no applicable gaps.
Checked 98 expanded assembly, thermal and cluster tests including 12
macro expansions, the Boolean gateway guard and four integration tests.
Eleven public and 15 private rendered passages and 143 comment removal
controls passed. These counts do not establish full library coverage.

Verified 43 files (327,327 bytes) on local evidence branch
`rustdoc-hyperdrc-assembly-20261215` at `fbc37e0bec0b70beb53d9c4edbb1afef31b18231`.
The record digest is
`8a43d8f9c8e7ab91f35b402a8389ab073cdb09508ee1b46d02530c50df3591ce`.

## HyperDRC fixture access and dense pads (15 December 2026)

Reviewed these files through private helpers, fixtures and generated
point-consumer tests under P4–P6, P8–P11, P13, P16, P19, P30 and
P35–P37. The check gateway review includes the declarations and
re-exports here. Each child module needs its own review.

- `crates/hyperdrc/src/checks/mod.rs`
- `crates/hyperdrc/src/checks/assembly/mouse_bite.rs`
- `crates/hyperdrc/src/checks/assembly/testpoint.rs`
- `crates/hyperdrc/src/checks/assembly/testpoint/access.rs`
- `crates/hyperdrc/src/checks/assembly/testpoint/probe.rs`
- `crates/hyperdrc/src/checks/dense_pad.rs`
- `crates/hyperdrc/src/checks/dense_pad/cluster.rs`
- `crates/hyperdrc/src/checks/dense_pad/spacing.rs`
- `crates/hyperdrc/src/checks/dense_pad/tests.rs`
- `crates/hyperdrc/src/checks/fixture_access_regressions.rs`
- `crates/hyperdrc/src/checks/fixture_access_regressions/certification.rs`
- `crates/hyperdrc/src/checks/point_consumer_regressions.rs`
- `crates/hyperdrc/tests/fixture_coverage.rs`

Rechecked mixed-layer witnesses in
`crates/hyperdrc/src/checks/dense_cluster_regressions.rs`, the common
selector in `crates/hyperdrc/src/checks/board.rs`, point and circle
scheduling in `crates/hyperdrc/src/checks/spatial.rs` and
`crates/hyperdrc/src/checks/spatial/drill.rs` and thresholds in
`crates/hyperdrc/src/checks/measurements.rs` and
`crates/hyperdrc/src/checks/distance/native.rs`. Traced dispatch through
`crates/hyperdrc/src/app.rs` and the first uncertainty and finding
count in `crates/hyperdrc/src/readiness.rs`. Followed validation in
`crates/hyperdrc/src/lib.rs` and `crates/hyperdrc/src/region/operations.rs`
with the offset controls in
`crates/hyperdrc/src/region/operation_regressions.rs`. These were
focused checks.

On `a95359d7f` 152 selected tests passed. All eleven new mixed cases
lost independent warnings on a required local refusal. The KiCad CLI
lost both GND and VCC warnings when the RESET anchor was at `1e400`.
The regression requires the two finite markers in order, the board
projection error, a count of three and an uncertain coverage receipt.

A failed dense-pad role now blocks the affected layer's mean. Failed
via and probe pairs retain independent warnings. Fixture spacing uses
validated declared radii with one slot per original record. A rejected
diameter leaves metadata and other probe pairs intact. The first drill
revision misused possible neighbors as proved shortfalls. Two more tests
caught that error. An unresolved diameter can now prevent an isolation
claim without supplying a positive pitch witness. Consecutive identical
unlocated drill failures share one diagnostic. Shared denial still
rejects the review. Public check paths and runner version 22 are
unchanged. Recompute earlier reports to obtain the corrected findings.

Two additional controls caught the identity-offset gateway returning
success on a failed source and under shared denial. Zero distance now
uses guarded native evaluation before cloning. Retry checks the empty
identity, layer name, area and empty symmetric difference. The permanent
suite adds 17 unit tests and one CLI test.

HyperDRC passed 1,881 release tests with mandatory complex fixtures
plus the new CLI test separately, 824 focused debug tests, five debug
integration tests, three doctests, all-feature all-target Clippy and
warning-denied public and private Rustdoc. Formatting and seven
downstream Hypercircuit checks passed. Full workspace checks remain
waived by the owner. All 44 ordinary findings matched across
[28 paired release trials](feature-tradeoffs.md). Both series showed
faster combined fixture checks and slower drill review on this shared
host. The release CLI grew by 25,960 bytes.

Including hidden and private items and excluding derived trait members,
ordinary library coverage was 2,811/4,194 and unit coverage 3,066/4,661.
No selected file had an applicable gap. Verified comments for 166
expanded unit tests including 33 macro cases, the CLI case and two
README tests. Checked eight public and 17 private rendered passages
and 235 single-comment removal controls. The temporary expansion scan
initially missed comments after the test attribute. It now accepts
either order and checks the number of test attributes in each file.
The wider audit remains open.

Verified 50 files (420,392 bytes) on local evidence branch
`rustdoc-hyperdrc-fixture-20261215` at `337d4fc3db1f77bdd91c1d2046bf0b57f51314c8`.
The record digest is
`6e49efff0c2942a96e5ecb135ab5081e179816d28993324b06957b757161cd61`.

## HyperDRC copper spacing, guards and returns (15 December 2026)

Reviewed all 14 public checks and their private implementations,
fixtures and tests in these sources. The relevant properties were
P4–P6, P8–P11, P13, P16, P19, P30 and P35–P37. Rechecked the shared
gateways and the previous dense-pad and fixture cases.

- `crates/hyperdrc/src/checks/rf.rs`
- `crates/hyperdrc/src/checks/rf/fence.rs`
- `crates/hyperdrc/src/checks/signal.rs`
- `crates/hyperdrc/src/checks/safety.rs`
- `crates/hyperdrc/src/checks/return_path.rs`
- `crates/hyperdrc/src/checks/copper_pairs.rs`
- `crates/hyperdrc/src/checks/copper_fixtures.rs`
- `crates/hyperdrc/src/checks/mod.rs`
- `crates/hyperdrc/src/checks/dense_pad/spacing.rs`
- `crates/hyperdrc/src/checks/fixture_access_regressions.rs`
- `crates/hyperdrc/src/checks/fixture_access_regressions/copper.rs`
- `crates/hyperdrc/tests/copper_review.rs`

Focused checks included role selection and contact in
`crates/hyperdrc/src/checks/board.rs` and `crates/hyperdrc/src/checks/assembly.rs`,
the native grids in `crates/hyperdrc/src/checks/spatial.rs`, thresholds
in `crates/hyperdrc/src/checks/distance/native.rs` and
`crates/hyperdrc/src/checks/measurements.rs`, and reporting through
`crates/hyperdrc/src/geometry/violations.rs`, `crates/hyperdrc/src/app.rs`
and `crates/hyperdrc/src/readiness.rs`. The broader review of these
consumers continues.

On `b1fcdf3e7` all 62 prior cases passed. Ten new cases failed.
The old scan missed a nested direct intersection. It now descends
through check modules, restricts set exceptions to reviewed calls
and paths and keeps the root gateways separate. This lexical check
cannot establish error propagation. A refused area comparison inside
the dense-pad callback now has an independent test with two surviving
via warnings. Seven rules share the checked overlap report, retain
the closed boundary fallback and expand once per eligible source.
RF and high-voltage checks retain pair ordering. Antenna review remains
directional and requires proof before disabling a nonpositive limit.

An unresolved ESD radius comparison had produced a missing-protection
warning. A ground or protection witness can settle the placement
review even after an undecided candidate. The predicate uses the
authored anchors, excludes self and retains an unresolved result if
no witness succeeds. Shared denial invalidates even an empty review.
The CLI regression places the second RF feed at `1e400`. The earlier
report contained one projection error. Both finite warnings now
survive in order with the identical error and uncertain receipt.

Split-plane review tried to project a distant input zone and could
omit undecided ground coverage. Selection and subtraction
now retain native regions. The regression exercises an uncovered
half-unit area, a remote native circle and an incomplete zone set
on one of two layers. Separation of two boundaries cannot certify
disconnected islands. Proximity review no longer labels a distance
from a pruned set as a global minimum. Public paths and shared runner
version 22 are unchanged. Recompute previous reports after updating.

A paired comparison caught an intermediate change to fixed decimal
thresholds. The regression includes a positive sub-micro radius.
The [final measurements](feature-tradeoffs.md) matched 24 ordinary
findings byte for byte across 28 pairs. Both series measured higher
median times and peak RSS on the shared host. The release CLI shrank
by 77,368 bytes.

The suite adds 17 unit tests and one CLI regression. The first release
run lost the library artifact during a concurrent rebuild and two
doctests failed to compile. The final all-feature release run passed
1,900 tests including mandatory complex fixtures and doctests.
Also passed 841 selected debug tests, five integration cases, three
warning-denied doctests, public and private Rustdoc, all-target Clippy,
workspace formatting and seven downstream Hypercircuit tests. The
owner waived full workspace validation.

The first private inventory caught the undocumented fence re-export.
Including hidden items and excluding derived trait members, the final
library inventory was 2,853/4,196 and unit inventory 3,136/4,669.
All selected items had documentation. Verified 97 expanded unit
tests, the CLI regression and two README tests. Checked 14 public and
eight private rendered passages and 213 single-comment removal controls.
These counts describe this review and do not establish repository
coverage.

Verified 46 files (407,451 bytes) on local evidence branch
`rustdoc-hyperdrc-copper-20261215` at `eb3c48f8ef21b1b9c88d7e0ce91ffb2607c695bd`.
The record digest is
`40e09fb3e3e000d97693afc553ad5eacbe6c03cb6f61d00cb44fb84a913bf7d6`.

## HyperDRC connectivity, isolation and power (15 December 2026)

Reviewed the seven public checks, private implementations and tests
in the following files. The relevant contracts are P4–P6, P8–P11,
P13, P16–P20, P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/board/connectivity.rs`
- `crates/hyperdrc/src/checks/continuity.rs`
- `crates/hyperdrc/src/checks/power.rs`
- `crates/hyperdrc/src/checks/fixture_access_regressions/copper/continuity.rs`
- `crates/hyperdrc/tests/copper_review.rs`

Rechecked contact, labels and the twelve related tests in
`crates/hyperdrc/src/checks/board.rs`. Traced the shared paths through
`crates/hyperdrc/src/checks/copper_pairs.rs`,
`crates/hyperdrc/src/checks/drill/keepout.rs`,
`crates/hyperdrc/src/checks/spatial.rs`,
`crates/hyperdrc/src/checks/measurements.rs` and
`crates/hyperdrc/src/checks/fixture_access_regressions/copper.rs`.
Focused checks included regularization and components in
`crates/hyperdrc/src/lib.rs`, `crates/hyperdrc/src/region/operations.rs`
and `crates/hyperdrc/src/region/projection.rs` and reporting through
`crates/hyperdrc/src/kicad/model.rs`, `crates/hyperdrc/src/app.rs` and
`crates/hyperdrc/src/readiness.rs`.

On `7d299a9a1` all 45 selected existing cases passed. Sixteen new
cases failed. One zone could conceal disjoint material. The graph
now validates each owner, omits empty material and separates native
components including islands nested in holes. Only undecided edges
crossing the final component boundary can block a count. Markers for
split sources use box centers, which can coincide or lie in holes.
An anchor on one zone component cannot settle another. A later proved
anchor or ground contact can resolve an earlier failed comparison.

Short and drill checks retain native candidates. A remote circle
outside report range no longer masks an ordinary short. An unplated
disk of diameter `1e400` covers the unit trace and yields the expected
unit-area cut. Both checks require two finite anchors for nonempty
overlap even when no displayed polygon survives. The two directional
power checks share the native pair scan and keep separate ground and
disable rules. All seven checks reject shared work denial on an empty
board. A warm decomposition survives denial and a fresh retry gives
the same island report.

The CLI regression puts an unreportable anchor on the middle of
three nets. The identical error and uncertain coverage reason now
appear alongside the two independent island warnings. Public paths
and runner version 22 are unchanged. Recompute earlier reports.
The [measurements](feature-tradeoffs.md) matched 65 ordinary findings
byte for byte across 28 pairs. Both series measured slower connectivity
and isolation and faster power checks. Peak RSS increased and the
release CLI grew by 26,144 bytes.

Added 19 unit tests and one CLI test. Clippy detected the large
split variant and the nested Boolean guard rejected direct operations
in the new fixtures. Boxed the split owner and used the checked
fixture helpers. The final all-feature release run passed 1,920 tests
including mandatory complex fixtures and doctests. Also passed 909
selected debug tests, seven integration cases, three warning-denied
doctests, public and private Rustdoc, all-target Clippy, workspace
formatting and seven downstream Hypercircuit tests. The owner waived
full workspace validation.

The initial inventory caught two undocumented tuple fields. Including
hidden items and excluding derived trait members, the final library
inventory was 2,877/4,202 and unit inventory 3,176/4,679. All selected
items had documentation. Verified 74 expanded unit tests, two CLI
tests, two README tests, seven public and eleven private rendered
passages and 290 single-comment removal controls. These counts leave
other HyperDRC items and repository coverage open.

Verified 50 files (491,854 bytes) on local evidence branch
`rustdoc-hyperdrc-connectivity-20261215` at `5c7b2459b8d30dd8852d8ca9200aa52620c58773`.
The record digest is
`ad94373c723ff5629582c8ce7f17bb8f47fa9719ae078a4f783de660551fac1d`.

## HyperDRC stencil and native drill coordinates (15 December 2026)

Reviewed the five public stencil checks, private helpers, fixtures and
tests under P4–P6, P8–P11, P13, P16–P20, P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/stencil.rs`
- `crates/hyperdrc/src/checks/stencil/tests.rs`
- `crates/hyperdrc/src/checks/stencil_point_regressions.rs`
- `crates/hyperdrc/src/checks/stencil/profiles.rs`
- `crates/hyperdrc/src/region/projection.rs`
- `crates/hyperdrc/src/kicad/native_circle_tests.rs`
- `crates/hyperdrc/tests/stencil_review.rs`

Rechecked source token parsing, lands, drills and footprint placement
in `crates/hyperdrc/src/kicad.rs`. Focused reads included shared review
and disk construction in `crates/hyperdrc/src/checks/mod.rs` and
`crates/hyperdrc/src/checks/drill.rs`, layer selection in
`crates/hyperdrc/src/checks/board.rs`, the native grids in
`crates/hyperdrc/src/checks/spatial.rs` and the measurement helpers in
`crates/hyperdrc/src/checks/measurements.rs`. Traced source aggregation,
report areas and coverage through `crates/hyperdrc/src/geometry/region.rs`,
`crates/hyperdrc/src/geometry/violations.rs`, `crates/hyperdrc/src/lib.rs`,
`crates/hyperdrc/src/region/operations.rs`, `crates/hyperdrc/src/app.rs`
and `crates/hyperdrc/src/readiness.rs`.

On `e5b176eeb` the 30 existing stencil tests passed. All 13 initial
regressions failed. An irrelevant native circle at `1e400` blocked
measurements because the old walk projected all rings first. The new
walk preserves authored order, duplicate profiles, samples and native
component identity. Two different sampling counts on the same disk
both clear the native 3.13 area gate. An unreportable required shape,
undecided gate or failed via anchor retains both neighboring warnings.
Shared work denial still blocks the batch, including empty inputs.
Checked cold, warm, denied, retry and replaced geometry.

An empty paste layer could trigger a single-opening warning at a
negative ratio limit. Require exactly one physical opening after
filtering positive overlaps. The count uses full apertures so a hole
in copper cannot split an opening. Coverage uses the regularized union
of clipped material. Tombstone review now requests coverage only after
center and area eligibility. Each pad has one attempt in the local
review. Via matching preserves the first eligible plated drill and
the 0.05 mm search floor. An undecided earlier match blocks that via.
The no-match warning identifies the copper proxy.

An end-to-end comparison then exposed a skipped via. The importer
required finite coordinates for native lands and used a zero offset
when a valid pad drill offset exceeded binary64 range. Two import
regressions and the CLI test failed before the loader fix. The stored
Gerber and KiCad case uses a center at `1e400` and a drill diameter
of `4e400`. The base reported two ordinary warnings. The final release
retained both unchanged and added the missing marker failure between
them. The coverage reason matches that failure. Malformed fields,
finite graphics and slot approximations still have separate limitations.
Public paths and check version 22 remain unchanged. Recompute earlier
reports.

Added 20 unit tests and one CLI regression. All 30 original stencil
test bodies matched the base ignoring whitespace. The first debug filter
missed the root area and bounds modules. The corrected run passed 114
cases. Final checks passed 1,941 all-feature release tests including
required complex fixtures and doctests, 1,033 selected debug tests,
eight integration tests, three warning-denied doctests, seven downstream
Hypercircuit tests, public and private Rustdoc, all-target Clippy and
workspace formatting. The owner waived full workspace validation.
The [measurements](feature-tradeoffs.md) matched 40 ordinary findings
across 28 release pairs. Timings decreased in all three groups on the
shared host. Peak RSS changed in both directions. The CLI grew by
68,152 bytes.

Including hidden items and excluding derived trait members, HyperDRC
library coverage was 2,917/4,239 and unit coverage 3,234/4,721.
All selected declarations had documentation. Checked 48 expanded
stencil tests, seven native circle and placement tests, one CLI test,
208 single-comment removal controls, seven public and fourteen private
rendered passages. The rest of the crate remains in scope.

Verified 62 files (778,895 bytes) on local evidence branch
`rustdoc-hyperdrc-stencil-20261215` at `b4a9f87f0a79f0b4d47b116c7f3e23a194af1e95`.
The record digest is
`432df75599e7a1ffbd16d2875d9c1896dcb5eddd6c23461f04b330db901fc0a1`.

## HyperDRC paste and mask coverage (15 December 2026)

Reviewed the seven public entry points, helper types, native subtraction,
report assembly and ten new regressions in these files under P4–P6,
P8–P11, P13, P16–P20, P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/layer/coverage.rs`
- `crates/hyperdrc/src/checks/layer/coverage_regressions.rs`

Reviewed the old component and indexed difference paths, re-exports,
19 original coverage tests and their region fixtures in
`crates/hyperdrc/src/checks/layer.rs`. Traced the callers in
`crates/hyperdrc/src/app.rs` and `crates/hypercircuit/src/drc.rs`
through the shared gateways, source aggregation, projection, area
and native spatial index. Updated `crates/hyperdrc/src/checks/README.md`
and `crates/hyperdrc/docs/design-readiness-plan.md`. These targeted
reads leave the rest of the layer module and consumers in scope.

The 97 prior cases passed on `0017a7bd0`. Five of six initial controls
failed. Eroding touching lands separately created a false gap across
their seam. A refused sign comparison could act as zero tolerance.
A covered disk at `1e400` still required projection. An ineligible
disk could block a report and a required projection failure suppressed
both independent shapes. The shared budget and retry control already
passed. The first implementation did not compile until the closure
borrowed a separate copy of the layer references.

Require a certified margin direction. The feature forms continue to
use just the supplied features, including the empty list. Join them
before erosion since the offset disk may straddle a seam.
Dilation distributes
over unions, so cache only the offsets actually needed. Keep unknown
boxes eligible. Subtract covers from each regularized subject component
and measure its individual remaining pieces. Removing material cannot
join distinct components. Record local failures beside the grouped
finding and invalidate the batch on shared exhaustion. Additional
controls check the area-seven frame and hole, per-piece equality,
invalid covers with empty subjects and feature selection.

All 134 original inline test bodies and seven public signatures matched
the base apart from the unused parameter prefix. The five CLI checks
on shifted four-by-one flashes yielded four warnings and one error.
With a negative quarter-unit tolerance the unsupported area was
`4 − 2.75 × 0.5 = 2.625`. Both reports matched the base byte for byte.
The [sparse release comparison](feature-tradeoffs.md) matched all
seven findings across 28 pairs. The release CLI grew by 28,272 bytes.
Check version 22 remains unchanged. Recompute affected earlier reports.

Passed 1,951 HyperDRC all-feature release cases with required complex
fixtures, 1,043 selected debug tests, eight integration cases, three
warning-denied doctests, seven downstream Hypercircuit cases, all-target
Clippy, public and private Rustdoc and workspace formatting. The owner
waived full workspace validation.

Including hidden items and excluding derived trait members, library
coverage was 2,936/4,247 and unit coverage 3,257/4,732. The two selected
files had documentation on all 21 library and 24 unit declarations.
Checked 29 expanded test functions separately, 45 individual comment
removals and seven public and four private rendered passages.

Verified 48 files (400,455 bytes) on local evidence branch
`rustdoc-hyperdrc-margins-20261215` at `5e2b1e6b4397c84e38e0aa2acf99327d9d7fffe3`.
The record digest is
`e9fbada8da48912b0e0075097dc6e726d2da06042edbe3bbe3a9adcac2b8e2d4`.

## HyperDRC paste and mask opening reviews (15 December 2026)

Reviewed nine public rules, their private measurement, selection and
reporting helpers and 18 new regressions under P4–P6, P8–P11, P13,
P16–P20, P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/layer/openings.rs`
- `crates/hyperdrc/src/checks/layer/spacing.rs`
- `crates/hyperdrc/src/checks/layer/opening_regressions.rs`

Reviewed the original paths, re-exports, shared helpers and 23 inline
tests in `crates/hyperdrc/src/checks/layer.rs`. Followed the fixture
in `crates/hyperdrc/src/checks/layer/coverage_regressions.rs`,
material projection in `crates/hyperdrc/src/checks/layer/coverage.rs`
and `crates/hyperdrc/src/geometry/violations.rs`, overlap selection in
`crates/hyperdrc/src/checks/mod.rs` and native indexing in
`crates/hyperdrc/src/checks/spatial.rs`,
`crates/hyperdrc/src/checks/spatial/envelope.rs` and
`crates/hyperdrc/src/checks/stencil.rs`.

Traced profile ownership, offsets, area and bounds through
`crates/hyperdrc/src/region/projection.rs`,
`crates/hyperdrc/src/region/operations.rs`,
`crates/hyperdrc/src/geometry/types.rs`,
`crates/hyperdrc/src/geometry/circle.rs`,
`crates/hyperdrc/src/geometry/primitives.rs`,
`crates/hyperdrc/src/region/area_regressions.rs` and
`crates/hyperdrc/src/region/bounds_regressions.rs`. Checked consumers in
`crates/hyperdrc/src/app.rs`, `crates/hypercircuit/src/drc.rs` and
`crates/hyperdrc/benches/parser_geometry_smoke.rs`. Updated
`crates/hyperdrc/src/checks/README.md` and
`crates/hyperdrc/docs/design-readiness-plan.md`. These targeted reads
leave other rules and consumers in scope.

The 97 existing cases passed on `dfc2bebfc`. Ten initial regressions
failed. Projecting whole layers required unnecessary markers at
`1e400` and suppressed independent findings. A triangle with known
area one half still needed unavailable bounds below the cutoff.
A negative cutoff allowed tangency to select a whole opening.
A later control and a separate probe on the base found that both
ratios could divide by zero on a zero-radius disk with retained
vertices. Both now skip empty copper.

Measure the shorter native axis span, allowing equality. Gate on
native area before requiring display coordinates. The disk control
distinguishes native area from a coarse display polygon at 3.13.
A square of side `1e200` requires finite display area only when
reported. A local failure preserves independent profile or pair
findings in source order. Failed profile enumeration or a denied
shared scope can block the whole review. Tests cover denial after
reuse, disabled checks and retry.

For each eligible pad, require material overlap above the strict area
threshold, then divide the area of the full union of qualifying openings
by the pad area. Ratio limits include equality. For positive annular
relief subtract nearby joined openings from the round pad expansion.
A nonpositive ring disables the rule. Sliver review erodes and regrows
at half width before the short-span fallback.

Paste spacing checks each subject against its joined neighbors with
signed half spacing. Erosion can span a seam between two neighbors.
The regression retains a central quarter unit of area. Mask spacing
reports a warning at half spacing and keepout an error at full distance,
once per pair on the earlier index. Tangency alone yields no finding.
Keep candidates with unknown bounds unless another axis proves separation.
Cache successful offsets and enclose the common radius once per walk.

All nine public signatures and 134 original inline test bodies matched
the base. The nine CLI reviews yielded 11 warnings and one error in
31,842 bytes of identical JSON. Both [release comparisons](feature-tradeoffs.md)
matched across 28 pairs each. Timing results were mixed and the release
CLI grew by 33,592 bytes. Check version 22 remains unchanged. Recompute
affected earlier reports.

An intermediate helper extraction accidentally matched a test helper.
Formatting and the downstream build caught the syntax error. Restored
the original helper and reran checks. Passed 1,969 HyperDRC all-feature
release cases with required complex fixtures, 1,120 selected debug cases,
eight integration cases, three doctests, seven downstream Hypercircuit
cases, all-target Clippy, public and private Rustdoc and workspace
formatting. The owner waived full workspace validation.

Including hidden items and excluding derived trait members, library
coverage was 2,986/4,296 and unit coverage 3,311/4,785. The seven selected
library files had 161/161 documented declarations. Including the two
regression files gave 176/176 in the test build. Checked six additional
helpers in both builds, 349 individual comment removals across the two
inventories, 51 expanded tests and nine public and 14 private passages
in rendered Rustdoc.

Verified 80 files (1,141,033 bytes) on local evidence branch
`rustdoc-hyperdrc-openings-20261215` at `85c4eeb4b2e07c2a4441a34ee365d0a5ea6e262d`.
The record digest is
`e8c257c4ac06e6cf0a19618aecc0300cdeba37f6988d51cd94dbae4b6cf30036`.

## HyperDRC paired material and IPC-D-356 evidence (15 December 2026)

Reviewed all items in the two intersection modules, the shared coverage
and board inset code, the regression suite and CLI test file. The
contract covers native filled layers under P4–P6, P8–P11, P13, P16–P20,
P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/layer/copper.rs`
- `crates/hyperdrc/src/checks/layer/intersections.rs`
- `crates/hyperdrc/src/checks/layer/coverage.rs`
- `crates/hyperdrc/src/checks/layer/pair_regressions.rs`
- `crates/hyperdrc/tests/copper_review.rs`

Reviewed the previous Boolean paths, re-exports, report grouping and
22 original inline tests in `crates/hyperdrc/src/checks/layer.rs`.
Checked fixture sharing in `crates/hyperdrc/src/checks/layer/coverage_regressions.rs`,
the Boolean gateways in `crates/hyperdrc/src/checks/mod.rs` and native
enclosures, closed contacts and fallback handling in
`crates/hyperdrc/src/checks/spatial.rs`,
`crates/hyperdrc/src/checks/spatial/envelope.rs` and
`crates/hyperdrc/src/checks/bounds_regressions.rs`. Traced regularized
component extraction, native ownership, signed offsets and finite reports
through `crates/hypercurve/src/bezier_region.rs`,
`crates/hyperdrc/src/region/projection.rs`,
`crates/hyperdrc/src/region/operations.rs`,
`crates/hyperdrc/src/geometry/region.rs` and
`crates/hyperdrc/src/geometry/violations.rs`. Followed point labels and
positions from `crates/hyperdrc/src/ipc356.rs` into
`crates/hyperdrc/src/app.rs`, the finding fields in
`crates/hyperdrc/src/report.rs` and the process checks in
`crates/hypercircuit/src/drc.rs`. These targeted reads leave other
checks and the full parser and report reviews open. Updated
`crates/hyperdrc/docs/design-readiness-plan.md` and
`crates/hyperdrc/src/checks/README.md`.

On `a1ac0c73f`, 31 existing tests passed and all nine new controls
failed. A negative clearance pruned a blocker across an internal seam
even though every radius-half disk centered on the legend needed both
strips. The resulting overlap has area 1/16. The index now reaches the
absolute offset distance for either sign. Join relevant profiles before
offsetting. Remove every original opening from the mask band. Nonpositive
band width is empty after input validation.

Authored repetition had doubled a unit of vulnerable copper. Touching
area-four strips missed a cutoff of seven. Intersect regularized subject
components independently since removing material cannot connect them.
Apply the strict gate to each resulting component. Use the existing
coverage subtraction for signed board insets. Preserve holes, omit
unneeded projections at `1e400` and retain independent findings if a
required report fails. Shared denial rejects even a warm review. Retry
restores the original serialized findings.

IPC-D-356 evidence previously crossed disconnected overlaps, even from
a component excluded at the area threshold. Classify strictly interior
points against each qualifying native component and group only identical
sets of trimmed nonempty net names. An unresolved classification blocks
its own component. Two unit flashes with one interior GND point originally
produced one area-two warning. The CLI regression now requires a warning
at the origin and an error two units away, with distinct evidence IDs.
One name cannot prove electrical connectivity. Check implementation
version 22 remains unchanged. Recompute affected reports and review old
waivers against the new grouping.

Both ordinary CLI comparisons matched the base byte for byte (12,439
and 1,988 bytes). All 134 original inline test bodies and 16 signatures
in the reviewed modules matched the base. The
[paired release measurements](feature-tradeoffs.md) compare only
workloads with identical materialized findings.

Passed 1,986 HyperDRC all-feature release cases with required complex
fixtures and 1,151 selected debug tests before documenting the two
remaining private tuple fields. Final checks passed 218 focused tests
in each profile, nine CLI integration cases, three doctests, seven
downstream Hypercircuit cases, all-target Clippy, public and private
Rustdoc with warnings denied and workspace formatting. The owner waived
full workspace validation.

Including hidden items and excluding derived trait members, library
coverage was 3,010/4,304 and unit coverage 3,341/4,798. Selected paths
had 86/86 library, 100/100 unit and 2/2 integration declarations covered.
Checked nine additional declarations in both library inventories, 206
individual comment removals in total, 51 expanded tests and nine public
and 11 private passages in rendered Rustdoc.

Verified 75 files (675,641 bytes) on local evidence branch
`rustdoc-hyperdrc-intersections-20261215` at `af015ed6fa0ea1c86b846f39164c9f91f0c8e7f1`.
The record digest is
`4a1c6d84fd5160acc711fd41e71e8be25e9d0edfa48576057dfe6572251b249f`.

## HyperDRC IPC-D-356 records and board registration (15 December 2026)

Reviewed every declaration in the following files for P1, P4–P6,
P8–P11, P29–P30 and P35–P37. The parser owns numeric fields, file units,
source order and diagnostics. Board checks own native proximity,
annotation, comparison and local refusals. The application owns file
association and registration. The review companion owns display tokens.

- `crates/hyperdrc/src/ipc356.rs`
- `crates/hyperdrc/src/ipc356/records.rs`
- `crates/hyperdrc/src/ipc356/regressions.rs`
- `crates/hyperdrc/src/ipc356_review.rs`
- `crates/hyperdrc/src/checks/board/ipc.rs`
- `crates/hyperdrc/src/checks/ipc_native_regressions.rs`
- `crates/hyperdrc/src/app/ipc.rs`
- `crates/hyperdrc/tests/ipc356_import.rs`

Rechecked the changed overlap witness in
`crates/hyperdrc/src/checks/layer/pair_regressions.rs` and the native
trimmed-label contract in `crates/hyperdrc/src/checks/layer/copper.rs`.
Traced CLI inputs, diagnostics, check dispatch and registration through
`crates/hyperdrc/src/app.rs`, `crates/hyperdrc/src/kicad.rs`,
`crates/hyperdrc/src/sexp.rs`, `crates/hyperdrc/src/geometry/source_units.rs`,
`crates/hyperdrc/src/checks/assembly/testpoint.rs` and
`crates/hyperdrc/src/checks/drill.rs`. Traced scalar admission, extrema
and uncertainty through `crates/hyperdrc/src/scalar.rs`,
`crates/hyperreal/src/real/arithmetic/format_parse.rs`,
`crates/hyperlimit/src/predicates/order.rs`,
`crates/hyperdrc/src/region/operations.rs` and
`crates/hyperdrc/src/checks/mod.rs`. Checked the sidecar writer in
`crates/hypercircuit/src/fabrication.rs` and the consumer fixtures in
`crates/hypercircuit/tests/fabrication.rs`. These are targeted reads.

On `5429da117`, 67 existing cases passed and all ten new parser and
annotation regressions failed. The parser consumed parts of names as
measurements, filled missing identifiers from coordinates, accepted bad
numeric fields and misread KiCad export units. Preserve the minimized
`XY` and slash examples from `crates/hyperdrc/proptest-regressions/ipc356.txt`.
The original component fixture has three real pins. Preserve that row,
assert its absent pin and exact center, and require four pin records on
the fully specified companion input. Generated cases check exact scaled
values. The other 52 original test bodies, nine public signatures and
59 public parser fields matched under the archived comparison.
[Migration guidance](../MIGRATIONS.md) covers both new diagnostic variants.

KiCad 9.0.2 regenerated `crates/hyperdrc/tests/fixtures/ipc356/offset.d356`
byte for byte from `crates/hyperdrc/tests/fixtures/ipc356/offset.kicad_pcb`.
The base gave four missing-center warnings with and without pad 2.
After the parser correction alone all four board tests still failed.
The final CLI gave zero warnings on the complete board, exactly one
at (2.54, −5.08) after deleting pad 2 and a mismatch at (25.4, 12.7)
after changing its neighbor's hole diameter. The second board's zero
origin leaves four missing points because one unnamed record lands on
pad 2. A damaged file exposed four additional accepted rows during
review. All five damaged rows now yield separate diagnostics.

Five further regressions exposed lost independent findings, merged
decoded labels and omitted overlap findings. The CLI now protects
significant bytes before native trimming. The ordinary one-flash
report still matched all 1,988 bytes. The [paired measurements](feature-tradeoffs.md)
cover ordinary loose inputs. See the [input limits](../../crates/hyperdrc/docs/design-readiness-plan.md#ipc-d-356-inputs)
for quantization, file association, coordinate frames and replay limits.
The implementation cannot establish original labels or registration
from an arbitrary CUST 0 declaration. Version 22 alone cannot identify
affected artifacts.

The initial repair passed 2,007 all-feature release cases with complex
fixtures required, 1,243 selected debug tests and 13 integration cases.
After strengthening the fixed fields and adding two CLI tests, passed
2,009 release cases with the same fixture requirement, 136 focused
debug tests, 15 CLI integration tests, three doctests and 32
downstream Hypercircuit tests. Workspace formatting, all-target
HyperDRC Clippy and both public and private Rustdoc passed with
warnings denied for Clippy and Rustdoc. Verbose Cargo output includes
dependency warnings. The owner waived the full workspace checks.

Including hidden items and excluding derived trait members, the
HyperDRC library inventory reached 3,072/4,324 and its unit configuration
3,417/4,820. Selected paths including the overlap regression file had
160/160, 177/177 and 5/5 integration declarations. Verified all 77
expanded tests including two proptest functions. Removing each emitted
comment in turn exposed all 353 expected gaps, including five further
application and KiCad functions in both inventories and one test helper.
Checked eight private and eight public rendered passages.

Verified 83 files (1,068,073 bytes) on local evidence branch
`rustdoc-hyperdrc-ipc356-20261215` at `20f7f7399b59f2152facdc29278ab534df1b074e`.
The record digest is
`b226a3372b20feb3d448ddda9c0549d3f16044a23eac5dbca4de52d0f98d89e5`.

## HyperDRC board contours and cutout clearance (15 December 2026)

Reviewed all declarations and tests in these files for P1, P4–P6,
P8–P11, P13, P16–P20, P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/layer/cutouts.rs`
- `crates/hyperdrc/src/checks/layer/duplicates.rs`
- `crates/hyperdrc/src/checks/layer/cutout_regressions.rs`
- `crates/hyperdrc/tests/board_cutouts.rs`

In `crates/hyperdrc/src/checks/layer.rs` reviewed the replaced contour
and overlap code, common area and box gates, material reporting, retained
island caller, fixture helpers and 18 related tests. Checked the Gerber
and KiCad call sites in `crates/hyperdrc/src/app.rs` through selection,
native profiles, boundary paths, report shapes and finding identity.
Both large files remain partial. All 24 directly declared public layer
functions retain their signatures and paths. The grid parameter is now
explicitly unused on native reviews. Of 134 original test bodies, one
shared-edge test now checks nesting through the public rule and retains
its duplicate assertion. The two-sided area threshold test is unchanged.

At `48bb0389b` ten added unit cases and both CLI tests failed.
Projecting before containment lost authored and generated holes.
An overlap ratio admitted a protrusion. Equal box centers merged
distinct cuts. A failed subject could disappear behind an empty outline.
The replacement keeps source profiles distinct, fills each normalized
boundary independently and tests inclusion in both directions. Certified
rectangles use opposite corners. Other cases require an empty native
difference. Equal sets contribute once. Each window excludes its
immediate islands before any round offset. An ambiguous parent is
a blocking geometry finding. This is an outline interpretation for
manufacturing review. It does not alter the source region's fill rule.

Subsequent tests caught two more failures. A duplicate pair beyond
display range lost its warning. Two positive clearance bands clipping
the same copper polygon shared a waiver identifier. Duplicate review
now projects optional markers after the native comparison. Multiple
windows and polygon-free findings use the source contour index. See
the [migration](../MIGRATIONS.md#hyperdrc-board-contours-2026-12-15)
for report and waiver changes. Required markers and shapes still
need finite output. Boundary-only contact uses the line and arc
distance contract. Neither review recovers precision already lost
during graphics import.

The concentric KiCad case changed from a single 64 mm² intrusion to
48 and 4 mm², with one island hole in the first polygon and three
nested markers. All 2,713 bytes of the ordinary CLI output matched.
Additional debug and release probes each checked 96 permutations
and repetitions of two boards through depth five. Independent integer
side lengths gave areas 563, 20, 4 and 9 mm², with two, one, zero and
zero holes. Checks also cover a slot between tested corners, native
round cutouts, sub-display clearance gaps, signed thresholds,
projection warming, ambiguous parents, shared denial and retry.
See the [matched performance and size results](feature-tradeoffs.md#hyperdrc-board-contours-15-december-2026).

After the last identity change,
`HYPERDRC_REQUIRE_COMPLEX_FIXTURES=1 cargo test --locked -p hyperdrc --release --all-features -vv -- --test-threads=6`
passed 2,031 cases. Also passed 405 selected
debug cases, 17 integration cases, three doctests and 32 downstream
Hypercircuit cases. Workspace formatting, HyperDRC all-target Clippy
and public and private Rustdoc passed, with warnings denied on Clippy
and Rustdoc. Verbose test logs include dependency warnings.
The archived `runs` file records exact commands. The owner waived
the full workspace checks.

Including hidden declarations and excluding derived trait members,
the HyperDRC library inventory reached 3,098/4,335 and the unit
configuration 3,448/4,836. The four reviewed files account for
25/25 library, 30/30 unit and 2/2 integration declarations across
those configurations. Checked 40 expanded tests separately. Removing
one emitted comment at a time exposed 57 expected gaps in those files
and eight more in the selected functions and constant across the two
larger files. Verified five private and six public rendered passages.

Verified 75 files (899,795 bytes) on local evidence branch
`rustdoc-hyperdrc-cutouts-20261215` at `02166aa3f92adc89206b89d15729574f0069528b`.
The record digest is
`15c9504d4bc5f582f009b6f0aeb6c113b084c0d66d4f4dadcd31210a484ea586`.

## HyperDRC native layer sanity and duplicate reports (15 December 2026)

Reviewed every declaration and test in the following files for P1,
P4–P6, P8–P11, P13, P16–P20, P29–P30 and P35–P37.

- `crates/hyperdrc/src/checks/layer/sanity.rs`
- `crates/hyperdrc/src/checks/layer/duplicates.rs`
- `crates/hyperdrc/src/checks/layer/sanity_regressions.rs`
- `crates/hyperdrc/src/checks/layer_order_regressions.rs`
- `crates/hyperdrc/src/geometry/violations.rs`
- `crates/hyperdrc/tests/layer_sanity.rs`

In `crates/hyperdrc/src/checks/layer.rs` reviewed the former rules,
feature and duplicate helpers and 16 inline tests. In
`crates/hyperdrc/src/checks/spatial.rs` checked the layer polygon
grid and its native enclosure input. Traced Gerber and board copper
selection in `crates/hyperdrc/src/app.rs`, the report boundary in
`crates/hyperdrc/src/geometry.rs`, native source validation, projection,
strict evaluation and finding identity. These are partial reviews.
The 20 public signatures across the affected layer files are unchanged,
as are 153 pre-existing test bodies in the layer, order and grid modules.

Ten of eleven new cases failed at `66dbc0b2c`. Projecting entire
inputs before deciding whether individual profiles, layers and
intersection components qualified made a disk at 10^400 block a
local feature and an unrelated duplicate pair. Disabled rules accepted
failed construction. A refused upper limit discarded existing empty
and missing-bounds warnings. Feature checks now use native integrals
and extents. The area cutoff is inclusive for tiny features and
exclusive for skinny features, repeated islands and whole layers.
Explicit ring inspection still requires a finite report. The report
area measures displayed rings, including their holes. A failed local
measurement or projection remains blocking alongside independent
findings. Shared denial still rejects a warmed batch and permits retry.

Further cases reproduced colliding refusal IDs for different layers
and repeated profiles, then colliding failure and duplicate IDs for
equal layer labels. Source subjects now preserve profile positions
or names with caller order within ties. See the
[migration](../MIGRATIONS.md#hyperdrc-layer-sanity-reports-2026-12-15).
The exact overlap threshold test initially expected decimal text.
The existing formatter renders the same percentage as a mixed
fraction. Both sides of the box and coverage gates are tested, as
are width differences below display resolution. The KiCad command
reported four findings and matched all 4,268 ordinary JSON bytes.
The [timing and size comparison](feature-tradeoffs.md#hyperdrc-layer-sanity-15-december-2026)
includes the cost of the whole-layer review and the avoided second
integral for selected features.

An early concurrent release rebuild removed the previous library
during two doctests. Discarded that run for qualification. A fresh
`HYPERDRC_REQUIRE_COMPLEX_FIXTURES=1 cargo test --locked -p hyperdrc --release --all-features -vv -- --test-threads=6`
passed all 2,051 cases including doctests. After rustfmt moved one
documented import, passed 47 focused release cases, 434
selected debug cases, 41 integration cases, three doctests and 32
downstream Hypercircuit tests. Workspace formatting, HyperDRC
all-target Clippy and public and private Rustdoc passed with warnings
denied on Clippy and Rustdoc. Verbose test output includes dependency
warnings. The archive's `runs` file records commands. The owner waived
the full workspace checks.

Inventory with hidden items and without derived trait members reached
3,122/4,348 in the HyperDRC library and 3,481/4,853 in its unit
configuration. Selected files had 41/41 library, 51/51 unit and 1/1
integration declarations. Checked 43 expanded tests separately.
Removing comments individually exposed 93 selected gaps and ten
additional grid method gaps. Rustdoc JSON omitted the private
`finite_shape` re-export. Verified its comment directly in both
compiler expansions and checked the absence control. Verified seven
private and six public rendered passages.

Verified 86 files (1,085,098 bytes) on local evidence branch
`rustdoc-hyperdrc-layer-sanity-20261215` at `70baf42529642407f41ac5ef2c1c83dd0d0c7df1`.
The record digest is
`4226f56f68d2b0dc97eefbbca1e3fe65a1ceb17c961b88f2121e13fcf4a22b07`.

## HyperDRC copper area and density (15 December 2026)

Reviewed every declaration and test in `crates/hyperdrc/src/checks/layer/density.rs`,
`crates/hyperdrc/src/checks/layer/density_regressions.rs` and
`crates/hyperdrc/tests/copper_density.rs` for P1, P4–P6, P8–P11,
P13, P16–P20, P29–P30 and P35–P37. Reviewed the former implementation
and four existing cases in `crates/hyperdrc/src/checks/layer.rs` and the
shared box measure in `crates/hyperdrc/src/checks/layer/duplicates.rs`.
Traced selection, window sizing and coverage through `crates/hyperdrc/src/app.rs`,
`crates/hyperdrc/src/cli.rs`, `crates/hyperdrc/src/kicad/model.rs` and
`crates/hyperdrc/src/readiness.rs`. Checked the component, rectangle,
intersection, projection, integer rounding and report consumers along
these paths. These larger files remain partial reviews. All 17 public
signatures across the parent, duplicates and density files and all
134 parent test bodies match `5fca1c17f`.

The seven existing focused cases passed on the base. Seven of eight
new library cases failed there. Duplicate and overlapping flashes hid
warnings, a frame filled its own void under box weighting, and a zero
cutoff lost a partial window. A square-unit threshold distorted the
dimensionless ratio. An unavailable report blocked two equal disks and
an unknown threshold produced a warning. The KiCad command missed a
local ratio of four despite reporting that same global ratio. A separate
probe confirmed that a negative cutoff admitted an empty denominator.
Retained 18 unit tests and one shipped-command regression, including
both placements of a triangle whose shifted reference produced an
additional valid warning. The command checks omission of empty locations.

The grid now merges ordered component box ranges and integrates disjoint
native material. A whole component contributes once. Only proven filled
rectangles use partial box overlap. Other cuts require a native Boolean.
The maintained cases include a disk bisected into two areas of π/2, a
single empty cell in a square frame, ratio equality, exact half gaps,
display failure across a gap of 10^400, shared denial, policy changes
and retry. Uncertified grid construction blocks the batch. A failed
clip or report blocks the individual window. Dense grids and complex
intersections can still be expensive. See [the tradeoff ledger](feature-tradeoffs.md)
and [the migration](../MIGRATIONS.md).

All-feature release with required complex fixtures passed 2,068 tests
before the final exclusion of grids entirely below or at the area
cutoff. After that shortcut and two additional regressions, 303
focused release tests, 452 debug tests, 42 command and integration
tests, three doctests, seven Easyduino cases and 25 fabrication cases
passed. Public and private documentation with warnings denied,
all-target HyperDRC Clippy with warnings denied and workspace formatting
passed. The owner waived full workspace checks.

Private and hidden item inventories excluding derived trait members
reached 3,141/4,356 library and 3,503/4,864 unit declarations. The
selected sources reached 19/19, 22/22 and 1/1 respectively for library,
unit and command targets. Checked 23 expanded tests, both re-export
expansions, five private passages and five public passages. Removing
each selected comment exposed 42 inventory gaps plus four for the CLI
field and shared box helper across both library configurations.

Verified 87 files (662,460 bytes) on local evidence branch
`rustdoc-hyperdrc-density-20261215` at `05fea2595a874cfdec62428830c6b88e5486cf58`.
The record digest is
`71d5cd900b385bbcc0d0f66404b7bca947d551b331c2ecbb257f03fdbe9a28bb`.

## HyperDRC outline contacts and recesses (15 December 2026)

Reviewed `crates/hyperdrc/src/geometry/types.rs`,
`crates/hyperdrc/src/geometry/primitives.rs`,
`crates/hyperdrc/src/checks/layer/contours.rs`,
`crates/hyperdrc/src/checks/layer/contour_regressions.rs` and
`crates/hyperdrc/tests/outline_contours.rs` line by line for
P1, P4–P6, P8–P11, P13, P16–P20, P29–P30 and P35–P37.
Rechecked the affected functions in `crates/hyperdrc/src/checks/layer/sanity.rs`
and `crates/hyperdrc/src/checks/layer/width.rs`. Reviewed the old
screens, marker helpers and related tests in `crates/hyperdrc/src/checks/layer.rs`.
Traced profile retention, projection, placement, shared work refusal,
reporting, event filtering and KiCad dispatch. The larger parent,
parser, application and kernel files remain partial reviews. All 134
parent test bodies and 38 public signatures across the checked files
match `5f4b5c245` after ignoring whitespace, doc lines and the underscore
on unused grid parameters.

On the base 21 focused tests passed, then eight new unit cases and
one KiCad case failed. A narrow V was missed, as were a touch on a
distant edge and an adjacent retrace. Display crossings could condemn
simple generated geometry. Reviewing regularized loops alone still
failed six cases in the first draft. The independent source probe found
one, two and two events on a bow tie, point touch and retrace. Their
fills had two, two and one simple loops respectively, all without
self-contact. One draft test had already discarded its source.
The replacement translates the input by 10²⁰ until the preview collapses.
A separate generated control tests the two resulting simple faces.

Keep original binary line rings through rigid placement and transport
markers with the composed transform. Use native loops for generated
profiles. Inspect each ring separately, including holes. Retain ordinary
endpoint connectivity, nonadjacent touches, tangencies and overlaps as
distinct cases. Lines and arcs use contour events. Other curves need
self and pair replay with matching endpoint parameters to excuse a
join. Blocked replay or missing report coordinates produces uncertainty.
Layer sanity independently checks finite display contours. Local errors
preserve independent findings. Shared work denial blocks the review.

The old angle formula detected shallow reflex turns through 60°.
Preserve that warning and also catch reflex openings through 60°.
Orient by each ring's signed area. At a reflex join compare the squared
cross product with three times the squared dot product, including
equality. A negative dot selects a sharp opening. A positive dot selects
a shallow turn. Zero area and stationary or reversing joins cannot give
a clean verdict. The 17 unit regressions include exact surd equality,
neighboring binary values, a closing retrace, repeated placement,
a quadratic, a distant disk, local failure and retry. The CLI now
marks only the tip at (4, 2) in the V fixture. A separate touching V
triggers both checks. The square report matches the base byte for byte.

The first exact pass took over seven milliseconds for display sanity
on the small matched workload. Strict separation of nonadjacent boxes
can clear finite rings with at least four nonzero edges. A retrace would
put the shorter edge's far endpoint on the other edge, forcing a
nonadjacent contact. Keep all candidates on the kernel path. The
[feature ledger](feature-tradeoffs.md) records increased contact cost
and polygon storage, cheaper corner review and image sizes. Pair counts
can still be quadratic. These checks cannot recover lost import data,
certify tool clearance or classify contacts between separate rings.

Passed 2,088 all-feature HyperDRC release tests including doctests
with complex fixtures required, 604 focused debug and 43 integration
tests. The inventory exposed three undocumented trait methods. After
adding their comments, 275 focused debug tests, the CLI regression,
three doctests, seven Easyduino and 25 fabrication tests passed.
Public and private documentation, all-target HyperDRC Clippy with
warnings denied and workspace formatting passed. Verbose dependency
warnings are archived. The owner waived full workspace checks.

Private and hidden inventories excluding derived trait members reached
3,216/4,388 library and 3,583/4,901 unit declarations. Selected files
reached 131/131 library, 136/136 unit and 1/1 command declarations.
Removing each selected comment independently exposed all 268 gaps
and six more across the three parent helpers in both builds. Verified
35 expanded tests, both re-export expansions, six private passages
and seven public passages.

Verified 87 files (830,945 bytes) on local evidence branch
`rustdoc-hyperdrc-contours-20261215` at `56bfbf3baa3b704ed7d93aceda45d865c69569d9`.
The record digest is
`269d890630e7f58d188d374e5972960e5de52acd7fa4dab77c927660cedbb71f`.

## HyperDRC sampling and signed area (15 December 2026)

Reviewed `crates/hyperdrc/src/geometry/pad.rs`,
`crates/hyperdrc/src/geometry/pad/report.rs`,
`crates/hyperdrc/src/geometry/pad_regressions.rs`,
`crates/hyperdrc/src/geometry/circle.rs`,
`crates/hyperdrc/src/geometry/affine_regressions.rs`,
`crates/hyperdrc/src/geometry/types/tests.rs`,
`crates/hyperdrc/src/geometry/sampling_regressions.rs`,
`crates/hyperdrc/src/kicad/graphic_primitives.rs`,
`crates/hyperdrc/src/kicad/custom_pad.rs` and
`crates/hyperdrc/src/kicad/text.rs` line by line. Reviewed allocation,
ring evidence, handoff and publication in
`crates/hyperdrc/src/geometry/primitives.rs`,
`crates/hyperdrc/src/geometry/types.rs`,
`crates/hyperdrc/src/geometry/region.rs`,
`crates/hyperdrc/src/geometry/violations.rs`,
`crates/hyperdrc/src/region/projection.rs` and
`crates/hyperdrc/src/checks/layer/sanity.rs`. Traced the corresponding
paths in `crates/hyperdrc/src/geometry.rs`, `crates/hyperdrc/src/lib.rs`,
`crates/hyperdrc/src/kicad.rs` and `crates/hyperdrc/src/kicad/pads.rs`.
These parent and loader reviews remain partial. P1, P4–P6, P8–P11,
P13, P16–P20, P29–P30 and P35–P37 apply.

On `ae7149909` the 42 existing focused cases passed. The first eight
added tests failed. Five exposed count or vector layout panics on
extreme segment requests. Invalid and unavailable drawings returned
zero signed area or a successful shape without vertices. A further
mixed case showed that one nonfinite drawing could erase all source
identities and an earlier sampling failure by reprojecting their
union. An external Rust consumer linked to the workspace release
artifacts reproduced an empty sweep and four apparently valid strokes
from a two-span path whose second span overflowed.

Check inclusive counts, corner and span products and vector reservation
before sampling. A failed circle or rounded pad drawing leaves the
native region, bounds and subsequent Booleans available. Keep original
profiles and any report failure across placement and assembly. Require
drawings only after native selection. For sampled strokes, reserve
possible outputs and evaluate adjacent vertices in source order.
Rejected storage and nonfinite samples yield one failed polygon in
the existing vector API. The checked consumer now rejects both paths.

`LineString::signed_area` returns a checked STRICT sum over exact dyadic
vertices with implicit closure. Signed traversal and regularized
material area are separate measurements. The binary64 exterior
convenience now gives NaN on failure. Rounding can still underflow.
The 17 new tests include cancellation, reversal, subnormals, overflow,
work denial and retry, uncertain readiness, mixed profiles and XOR
against an ordinary disk. All 38 prior public function signatures
checked across the touched files remain, and source comparisons from
the first test onward preserve 113 existing test attributes and bodies.
See [migration guidance](../MIGRATIONS.md) for caller effects and the
[tradeoff ledger](feature-tradeoffs.md) for the nine paired runs,
memory and sizes. Reservation checks cannot guard against system
overcommit or bound later native allocations or evaluation time.

The all-feature release run with complex fixtures required passed
2,105 tests including doctests. Passed 621 debug and 115 integration
tests. After four missing module comments, 125 focused cases passed.
After the final KiCad doc changes, 126 debug, 76 integration and three
doctests passed, with warnings denied for public and private docs
and all-target HyperDRC Clippy. Workspace formatting, seven Easyduino
cases and 25 fabrication tests passed. Verbose dependency warnings
are archived. The owner waived full workspace checks.

Private and hidden inventories excluding derived trait members reached
3,253/4,398 library and 3,632/4,914 unit declarations. The selected
sources reached 184/184 and 199/199. Removing each selected comment
independently exposed all 383 expected gaps plus six for the three changed parent items
in both builds. Checked 68 expanded tests,
nine private passages and seven public passages. Custom graphics use
finite chords and estimated text rectangles without a certified
containment guarantee. Corrected that claim in the parser documentation.

Verified 71 files (816,658 bytes) on local evidence branch
`rustdoc-hyperdrc-sampling-20261215` at `939ae6b4f8bd81b67d27024fab2dc5ab88227ff1`.
The record digest is
`02af7be9d530459bde7c9af5e633966ce5c7eced02328751dce848cd69fbc8de`.

## HyperDRC straight strokes and KiCad graphics (15 December 2026)

Reviewed `crates/hyperdrc/src/geometry/primitives.rs`,
`crates/hyperdrc/src/geometry/stroke_regressions.rs`,
`crates/hyperdrc/src/kicad/graphic_regressions.rs`,
`crates/hyperdrc/src/kicad/graphic_primitives.rs`,
`crates/hyperdrc/src/kicad/custom_pad.rs`,
`crates/hyperdrc/src/kicad/footprint_graphics.rs`,
`crates/hyperdrc/src/kicad/graphics.rs`, `crates/hyperdrc/src/kicad/pads.rs`
and `crates/hyperdrc/src/kicad/tracks.rs` line by line. Followed the
affected paths in `crates/hyperdrc/src/kicad.rs`,
`crates/hyperdrc/src/kicad/native_circle_tests.rs`,
`crates/hyperdrc/src/kicad/pad_primitive_tests.rs`,
`crates/hyperdrc/src/kicad/rectangle_tests.rs`,
`crates/hyperdrc/src/geometry.rs` and
`crates/hyperdrc/src/checks/differential.rs`. The owning contracts are
P1/P3/P6/P8, P12/P15/P17/P19, P24–P26, P29 and P35–P37.

On `c12a8c8ef` all eleven initial tests failed. Squaring a binary64
displacement lost small chords or overflowed. A half-width could
disappear, a diagonal moved off its exact side and a denied construction
could escape the guard. Projected source circles lost radius or
incidence. Footprint placement could lose a valid line, overflow the
midpoint or discard a failed curve through the exterior-length filter.

For distinct finite points and positive width use Hypercurve's native
butt stroke. Perpendicular offsets of half the width give area equal
to length times width. Probe the extreme bounds, a diagonal side in
both directions, a subsequent transform, drawing order and retry.
Project corners separately. Keep the finite sampling contract for
arc and cubic chords with native recovery for a vanished norm, a
nonfinite corner or a collapsed side. Four tiny adjacent cubic chords
now survive. Ordinary samples matched across all 600 checked profiles.
See the [cost record](feature-tradeoffs.md) for the rejected all-native
sampling trial and the retained cost of irrational straight normals.

Use decimal line inputs for custom pads and footprint copper. Derive
circle radii from the source squared distance. Filled disks remain
measurable outside the drawing range. Hollow circles use finite chord
screens and keep an error on an unprojectable positive radius.
Apply the same KiCad angle sign as pad centers to local footprint
geometry and anchors. Checked quarter turns on both outer layers,
custom-pad placement, malformed placement on copper and silkscreen,
and mixed valid and failed profiles through aggregation. A separate
release consumer reproduced the lost line and missing chords and
checked the new midpoint, area and count.

The first release run passed 1,974 unit tests and exposed one old
expectation. The original binary64 widths differ by
`3602879701896397/72057594037927936`, strictly greater than decimal
`0.05`. Require both warnings on the original fixture and just the
shortfall at exact equality. The other 107 checked test bodies
matched after accounting for eight new placement result unwraps.
The nine compared public function signatures match with the default
polygon parameter expanded.

Final all-feature release tests passed 2,122 cases including the
required complex fixtures and doctests. Passed 667 selected debug,
115 integration, 46 focused and three warnings-denied doctests.
Counts overlap. Public and private docs, all-target HyperDRC Clippy
with warnings denied, workspace formatting, seven downstream Easyduino
and 25 fabrication cases passed. The owner waived full workspace
checks. Verbose dependency warnings are recorded separately.

The private and hidden inventories excluding derived trait members
reached 3,306/4,407 library and 3,689/4,927 unit declarations. The
selected files reached 163/163 and 179/179. Individual comment removal
detected all 342 omissions. Checked 94 expanded tests, eleven private
passages and three public passages. The inventory includes the
differential module and excludes the geometry parent. It does not
establish whole-crate coverage.

A separate round-cap track trial failed the 120 s board gate at
228.891 worker seconds. Retain the checked finite body for distinct
track endpoints. Board line stitching still relies on projected
vertices for final construction, and an undecided endpoint comparison
can select the independent stroke fallback. Some skipped primitives
can still trigger a size rectangle. Local polygons, text and sampled
curves retain finite limitations. No general source-fidelity guarantee
or total work bound follows.

Verified 72 files (1,050,063 bytes) on local evidence branch
`rustdoc-hyperdrc-strokes-20261215` at `d662a448a89014e244ba930c0bed5426f0214384`.
The record digest is
`b2bec47de27e44fb236c56910317aa8ec6b2f810a06a2bc46e20cda98739707e`.

## HyperDRC decimal outlines and Gerber roles (15 December 2026)

Reviewed `crates/hyperdrc/src/geometry.rs` including the property
tests and `crates/hyperdrc/src/geometry/source_units.rs` line by
line. Rechecked `crates/hyperdrc/src/kicad/graphics.rs`,
`crates/hyperdrc/src/kicad/graphic_primitives.rs`,
`crates/hyperdrc/src/kicad/custom_pad.rs`,
`crates/hyperdrc/src/kicad/footprint_graphics.rs` and
`crates/hyperdrc/src/kicad/graphic_regressions.rs` in full.
Followed the affected paths in `crates/hyperdrc/src/kicad.rs`,
`crates/hyperdrc/src/geometry/types.rs`,
`crates/hyperdrc/src/checks/layer/contours.rs`,
`crates/hyperdrc/src/checks/measurements.rs`,
`crates/hyperdrc/src/region/projection.rs`,
`crates/hyperdrc/src/app.rs`, `crates/hyperdrc/src/io.rs` and
`crates/hyperdrc/src/checks/manifest.rs`. The Boolean investigation
covered the changed paths in `crates/hypercurve/src/bezier_region.rs`,
`crates/hypercurve/src/curve_region_boolean.rs` and
`crates/hypercurve/src/curve_region_boolean/fragment_location.rs`.
These are partial reviews outside the first seven files.

### Regression evidence

The parent was `75a913df2a8619ec63964c735019bb7bceaf814a`.
Replaying each cumulative patch
in a fresh index reproduced its tree. Checks started with 86 local
tests and three release copper tests on the parent.

- Eleven new tests failed before fixes. Decimal grids count written
  places after exponent shifts. A fraction supplies its written
  denominator. Overflow, inconsistent public fields and unavailable
  resolution cannot invent a dyadic source. Only compatible grids
  combine by checked least common multiple. The source value remains
  independent of the scheduling hint.
- Native polygons keep the original traversal for contact and
  recess review across placement. The filled region uses nonzero
  winding. Rational endpoint keys let reversed and shuffled straight
  edges join without comparing drawings. A closed prefix with an
  unused branch leaves its entire component as strips. A separate
  closed component still contributes material. The tests cover a
  sub-display gap, independent loops, coincident projections, exact
  area, Boolean reuse, denial and retry. The first index version
  failed Clippy's mutable-key check. Immutable rational components
  replaced the scalar keys.
- Five more cases caught a custom rectangle falling back to the pad
  size. Malformed supported pairs or vertices now retain construction
  failure or reject required footprint copper. Three or more points
  are still required. The zone path reads each `polygon` independently
  on one layer, without reconstructing pours.
- The first release run had 1,989 passes and three failures. A temporary
  directory containing `outlines` altered check selection. The same
  binary distinguished a neutral directory, `board-outline` and
  `top_copper`. Four additional tests plus the previous fallback case
  failed before filename isolation and paste suffix alignment. All
  three directory probes then passed. X2 roles remain authoritative
  where recognized.

### Repeated Boolean classification

The two board gates took 201.900 worker seconds and 169.216 seconds
of timed neck work against 120 and 60. In HVP109A the first expensive
custom pad previously stopped the front layer at a failed difference.
Decimal import let that opening finish and exposed subsequent pads.
On the 157-vertex report for pad index 63, 1,529 of 2,568 sampled
stacks included contour box construction. These are inclusive samples
from one diagnostic run.

The Boolean context now prepares the existing native line and arc
query once per operand for strict unbounded fragment witnesses. Native
admission and policy validation still precede use. Bounded predicate
passes, active work scopes and other policies take the original
one-point path. Native refusal can still reach retained winding.
This adds operation-local storage proportional to prepared contours
and their indexes. No persistent result or uncertainty cache was added.
A trace regression checks two preparations across repeated witnesses
and none in the approximate context. It distinguishes both operands
and checks budgeted calls before and after warming.

The [timings and sizes](feature-tradeoffs.md) include small-input
regressions. CPArti and HVP109A reports matched the first decimal
implementation byte for byte after preparation. HVP109A now returns
neck findings on B.Cu and In1.Cu. F.Cu still stops at a typed
unsupported line offset on custom pad index 65. A time gate includes
that refusal. It cannot certify the geometry of the whole layer.

### Verification and remaining scope

The all-feature HyperDRC release run passed 2,142 tests including
the required complex project fixtures and doctests. Also passed
798 selected debug tests, 115 integration cases, three doctests,
127 Hypercurve dispatch-trace tests, seven Hypercurve doctests,
seven Easyduino and 25 fabrication tests. Counts overlap.
Both crates built all-feature private and public docs with warnings
denied. Clippy passed for HyperDRC all features and targets and for
Hypercurve library and tests with dispatch tracing. Workspace
formatting passed. The owner waived full CI. Verbose dependency
warnings are recorded separately.

The HyperDRC private and hidden inventories, excluding derived
trait members, found 3,368/4,422 documented library items and
3,764/4,942 in the unit configuration. The selected sources
reached 296/296 and 310/310. Removing each comment independently
reproduced its gap. Checked 121 expanded tests, including 59 in
the geometry facade, plus four new Gerber tests. The separate
Gerber declaration check identified generated `fmt`, `clone`
and `eq` members of `GerberRole`. Checked 14 private and six
public passages in rendered pages. A whitespace-normalized source
comparison found 148 unchanged public function signatures and
227 existing test bodies in the changed files, accounting for two
private test renames. Added 21 tests. Other declarations, targets
and feature combinations still require review.

Verified 105 files (1,327,886 bytes) on local evidence branch
`rustdoc-hyperdrc-outlines-20261215` at `c235810b3e573d8c3d6f69187630795654f9065f`.
The record digest is
`6033817f85b2dc432c87aae366e287d3fdb9fb814dfe82aebf75fef7c0b90363`.

## HyperDRC width, apparent height and indexed failures (15 December 2026)

Reviewed against `87f7df255` for P6, P8, P9, P14, P19, P20 and P30.
The boundary is a layer of retained profiles or native material
components. Individual profiles can overlap. Width screening cannot
certify the minimum neck in the union. Apparent height measures the
larger native axis extent. No glyphs are reconstructed.

The whole-file review covered the three files below, including the
moved implementations and the tests of their shared assumptions.

- `crates/hyperdrc/src/checks/layer/width.rs`
- `crates/hyperdrc/src/checks/layer/width_regressions.rs`
- `crates/hyperdrc/src/geometry/violations.rs`

Reviewed the affected paths in the following files. These entries
alone confer no whole-file credit.

- `crates/hyperdrc/src/checks/layer.rs`, exports, callers and existing
  convex, opening and complex project tests. The inventory still found
  five undocumented functions plus the test module.
- `crates/hyperdrc/src/checks/layer/openings.rs` and
  `crates/hyperdrc/src/checks/measurements.rs`, signed round opening,
  material thresholds and removal of redundant measurement wrappers.
- `crates/hyperdrc/src/geometry.rs`, `crates/hyperdrc/src/geometry/types.rs`
  and `crates/hyperdrc/src/geometry/types/tests.rs`, polygon measurements
  and the route from native profiles to report shapes.
- `crates/hyperdrc/src/region/area_regressions.rs` and
  `crates/hyperdrc/src/region/bounds_regressions.rs`, direct area and
  bounds assertions after wrapper removal.
- `crates/hyperdrc/src/report.rs`, violation construction, subject and
  index changes, identity inputs and subsequent context binding.
  Check optional field ties when reviewing subject ordering.

### Reproduction and acceptance

Five new regressions failed on the parent. A unit disk outside the
drawing range prevented a clear decision or area exclusion. A local
measurement or projection error suppressed independently reportable
neighbors. Apparent height also lost source positions. Native profiles
now reach the strict screen before a drawing is requested. Failures keep
the source index and refresh both identities. An enumeration failure
or shared solver denial still invalidates the entire review. See the
[migration notes](../MIGRATIONS.md#hyperdrc-width-and-apparent-text-height-2026-12-15).

The denial control already passed. Added cold, warm, cancellation and
retry checks across the worker threshold with 78 known rectangles
and two remote disks, plus serial dispatch checks for work and
coefficient limits. A ninth regression reproduced an overclaim on
a 1,152 square unit sawtooth. Retention for complexity now labels a
skipped opening. The 256-fragment limit and original diamond test stand.

At 0.0762 mm on HVP109A, the original front copper result was one
unindexed error. Replaying 1,778 individual profiles located seven
refusals. All seven eroded at −0.0381 mm and failed during dilation.
The revised layer retains seven distinct errors plus 542 polygons
in one warning. The check remains inconclusive. The archive includes
the individual outcomes, phase probes, report hashes and the
[resource comparison](feature-tradeoffs.md#hyperdrc-profile-width-and-independent-failures-15-december-2026).

For zone 1772, scaling coordinates and distances by 10,000 preserved
the refusal. The full 11 points and the four at positions 0, 2, 3, 5
both reproduce it. The trace reaches a round join with distinct ends
and a missing tangent after a span collapses. A scratch branch using
the certified source turn and distance sign returned geometry in both
cases. That experiment did not certify the selected arc or the filled
result. It made no change to Hypercurve. Retain both witnesses for
geometric acceptance and recheck the six pads separately.

### Verification and limits

The initial debug filter also selected a timed gate and was stopped
after 23 passes. A narrower parent run passed 46 tests. The intermediate
lint found unused forwarding helpers and a needless borrow. A mechanical
edit then broke two unrelated multipolygon calls. Restoring those calls
gave 117 focused passes. The archive records each stage as a cumulative
patch and tree. Final code checks used tree
`b86dc3d17612e678a2edb06d509f89dbd415c276`.

- All-feature HyperDRC release passed 2,151 tests including required
  complex fixtures. The 60 s wall gate covers the copper checks.
  The Linux 120 s KiCad gate counts the calling thread, excluding
  spawned workers. Separate process measurements include them.
- Debug passed 816 library tests and 115 integration tests. Three
  doctests passed, along with all-target HyperDRC Clippy at denied
  warnings, workspace format, private and public docs at denied warnings.
  Seven selected EasyDuino and 25 fabrication tests passed in release
  with HyperCircuit `drc,interchange`. Verbose builds show dependency
  warnings. The owner waived the full workflow matrix for this session.
- The selected files exposed 178 library and 202 test-configuration
  declarations in private Rustdoc JSON excluding derived trait members.
  Removing documentation one item at a time detected every omission.
  The separate expansion scan found docs on all 92 selected ordinary
  tests. Checked four private and two public rendered passages.
  The wider library inventory still reports 3,381 of 4,435 documented,
  and 3,782 of 4,960 with test configuration. These counts do not
  establish semantic review or repository coverage.
- The changed Rust files retained 40 public function signatures and
  245 existing test bodies under whitespace and doc normalization,
  accounting for calls redirected to the same area and bounds methods.

Verified 119 files (1,044,359 bytes) on local evidence branch
`rustdoc-hyperdrc-widths-20261215` at `3881e49f1002c830def37b822a0c353dd8bb9a60`.
The record digest is
`414e641390e2d78df4f36e8f5bc3313094dd5a514ab4f6c255142e5a9c9c9768`.

## Outer round joins after circular collapse (15 December 2026)

Reproduced on `b0bc7a19e` and checked source tree `0c7b1234a33780cf19e3da50348ac9f7d155e9f0`.
Hypercurve owns the region construction under P12–P20. HyperDRC
consumes the opening and filters the area of the removed material.

### Scope and argument

- Reviewed `crates/hypercurve/tests/hypercurve_offset.rs` throughout,
  including the primitive collapse blocker, zero parallel and second cut.
  Reviewed the four added witness rows of
  `crates/hypercurve/qualification/capabilities.json`.
- In `crates/hypercurve/src/bezier_region.rs` followed public offset
  selection, the direct walk, band construction and fallback. In
  `crates/hypercurve/src/bezier_region/offset_spans.rs` checked tangent
  omission in the native, retained and selected circular constructions
  and traced the shared join dispatch.
- In `crates/hypercurve/src/bezier_region/offset_joins.rs` reviewed
  the early band, contact and turn helpers and the exact round join.
  Later contact solvers still need review. At a shared vertex each
  offset radius is the same signed multiple of its source unit normal.
  Their cross product is the source tangent cross product times the
  squared distance. At a nonzero outer turn this selects the minor arc
  even when a circular parallel has shrunk to its center. Equal ends
  already meet. A missing tangent with no such certificate still
  cannot select a sweep in the boundary walk.
- In `crates/hyperdrc/src/checks/layer.rs` reviewed production checks,
  the timed project helper and nine previously undocumented tests.
  This is a partial review of the test module.

### Exact and downstream witnesses

The notch dilation, complementary hole erosion, full HVP109A zone
1772 and four-vertex reduction all returned `Unsupported` on the parent.
Each now completes with certified results under both policies.
An independent boundary supplies the two radius-five joins centered
at (±3, −4). XOR is empty for both authored orientations and for the
frame erosion. The zone tests check opening inclusions, incidence,
winding of the arcs, radii and topology. A residual radius of 10⁻¹²
survives. Cancellation and fresh retry retain the complete expected
set. Dispatch distinguishes two radial joins and four ordinary joins.

For HVP109A front copper at width 0.0762 mm, checked profiles 65,
226, 227, 228, 229, 305 and 1772 separately. Each opening contained
the erosion and lay within the source. Reuniting the loss with the
opening gave empty XOR with the original. The respective losses had
77, 75, 43, 79, 21, 77 and 9 components with two lines, one clockwise
radius-0.0381 arc and no hole. Rational area enclosures at 80 fractional
bits put just two below 10⁻⁹ mm², component 9 of 226 and 38 of 227.
The timed fixture now requires one warning with 542 + 381 − 2 polygons.
The CLI comparison and the separate memory allowance for this
additional work are in the [tradeoff ledger](feature-tradeoffs.md#hypercurve-round-joins-at-radius-collapse-15-december-2026).

### Verification and limits

- All ten offset tests passed in debug. Seven release integration
  targets with dispatch tracing passed 148 tests and the three ignored
  stroke cases passed on explicit replay. All 22 matrix driver tests
  passed. All four new witnesses passed in separate all-feature release
  processes with stable inputs.
- The broader release unit filter passed 874 tests, skipped four
  marked cases and failed three in `crates/hypercurve/src/bezier_offset/conversion_tests.rs`.
  Independent parent builds reproduced all three. The selected circle
  overlap returned a degenerate projection. Finite clipping refused
  previously qualified endpoints. Removing a vertical factor now gives
  the exact exterior root 3 where an older test still required a
  degenerate projection. These failures are separate from the region
  join. Keep all three in the next acceptance run.
- HyperDRC passed 262 debug layer tests and 31 release integration
  tests. Under concurrent probes and builds the first required-fixture
  release run passed 287 tests and exceeded the 60 s copper check by
  1.057 s. The unchanged check passed alone and all 288 tests passed
  together on repeat. Parsing and aggregation are outside the timer.
  These runs establish little timing margin. Linking an earlier stage
  probe against changing build artifacts failed. The parent CLI and
  direct red tests supply the parent observations.
- Workspace formatting, targeted Clippy and public and private Rustdoc
  with warnings denied passed. Verbose Cargo logs also contained upstream
  dependency warnings. Compared 65 public function signatures and
  145 existing ordinary test bodies across the five Rust files.
- Hypercurve private JSON reported 8,987 of 12,537 documented, including
  185 of 307 in the region module, 100 of 100 in offset spans and 23 of
  57 in offset joins. The offset integration target had 8 of 8 and
  10 of 10 expanded tests. Checked eight rendered passages and 28
  individual omission controls. Layer coverage reached 70 of 70,
  75 of 75 under test configuration and 134 of 134 expanded tests,
  up from 125. Eleven omission controls detected every deletion.
  These inventories exclude synthesized items and cannot establish
  complete semantic coverage.

Verified 108 files (512,893 bytes) on local evidence branch
`rustdoc-hypercurve-collapsed-joins-20261215` at `d26fd5cecdd0d6e32185e76e83c144b33b59e73b`.
The record digest is
`64007d53ebc577e435dd5958e5f061f20207b99b876719e7f1244b9476383c1a`.

## Selected boundaries, circle components and near tangency (15 December 2026)

The parent `3605521d6` carries the three reproduced unit failures from
the preceding review. The final solver tree is `5f15b0bed86d9b2802539e1cfc1a2a95f602cb55`.
Tree `69fcf99cde434f91a364007afad2bef44aa454bc` adds eleven test documentation lines only.

### Exact witnesses

- On the selected base s = √(1/2), (s − 2)(u − 3) has exactly
  one root u = 3. A foreign vertical factor had once defeated
  elimination. The earlier regression still expected a degenerate
  projection after the solver began dividing out that factor.
  Both projection schedules must now return exactly 3 on [2, 4]
  in either orientation and no roots on [4, 5].
- In the positive-dimensional parallel replay the squared relation
  A² S − B² vanishes identically. If A also vanishes identically,
  B vanishes there too. Continue through the regular interior
  sample and selected angular tests. A degenerate projection still
  declines. The zero-distance quarter and displaced radius-two
  quarter retain the selected boundaries and inverse endpoint maps.
- A new control failed to select 1/2 in the interval with ends
  α/2 and (α + 1)/2 for α = √(1/2). These endpoints had already
  consumed a terminal. The first repair still refused the root
  of u − α in the same interval. The projection now records the
  qualification of both finite boundaries and, when needed, the
  candidates’ shared fiber before strict comparisons. A synchronous
  thread-local scope holds at most three shared references per
  nesting level. Shared ownership identifies a previously charged
  construction. Root order and equality still need mathematical
  evidence. The tests cover fresh observations, unrelated inputs,
  strict refusal, nested calls, unwinding and replay after clipping.
- A horizontal chord offset from the diameter to y = (n² − 1)/(n² + 1)
  meets the upper unit semicircle at x = ±2n/(n² + 1). At n = 10⁷
  the floating guide yielded just one hit. Require disjoint guide
  isolators and the exact discriminant count after checking the original
  radical sheet. A shortfall triggers complete affine isolation. A
  remaining discrepancy is a topology error. Both traversal directions
  and policies now give two certified points with opposite nonzero
  cross signs, also checked at n = 10.

### Review scope and evidence

- `crates/hypercurve/src/bezier_offset/selected_fiber.rs` and
  `crates/hypercurve/src/bezier_offset/fiber_sign.rs`, authority
  admission, strict replay, selected root signs, finite clipping
  and vertical content. P8, P9, P14 and P19.
- `crates/hypercurve/src/bezier_offset/selected_dense.rs`, projection,
  candidate boxes, cached center schedules, isolation and quadratic
  guidance. Checked use in `crates/hypercurve/src/bezier_offset/cusp_semicircle/chord_kernel.rs`
  from the support discriminant through the authored root filter
  and handoff to the finite contact map. P15–P18.
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/parallel_kernel.rs`,
  selected and represented contact paths, the one-field map and
  positive-dimensional replay. The larger kernels received scoped review.
- `crates/hypercurve/src/bezier_offset/selected_fiber/budget_tests.rs`
  and `crates/hypercurve/src/bezier_offset/conversion_tests.rs`, the
  new and updated witnesses, quarter-arc helpers, macro and generated
  public Boolean cases. Existing named test bodies match after doc
  and whitespace removal except the strengthened exterior projection.

Private JSON with dispatch tracing reached 9,022 of 12,546 library
items after removing synthesized trait members. Selected fiber, fiber
sign, dense projection and parallel kernel have 53/53, 46/46, 28/28
and 26/26 respectively. Chord kernel remains 34/51. Checked 75
one-item deletions across two configurations and ten rendered passages.
Test configuration reached 9,447/13,400. Matching the expanded names
against the executable found 14/14 documented selected fiber budget
tests, 92/660 ordinary active conversion tests and 8/8 generated
cases, previously 0/8. Five benchmark drivers were inactive. Neither
a file reference nor an inventory count establishes complete review.

Final runs passed 39 debug cases, 897 release unit cases, 77 release
integration cases, 69 SVG-enabled replay and fiber tests and all 288
downstream release checks. The unit filter kept four existing ignores
and omitted the lengthy degree-fifteen projection already run on the
join tree. After the final doc edit, nine debug tests and all 69 SVG and
fiber tests in release mode passed. The 13 SVG cases together took
1,113.12 seconds in debug and 109.52 seconds in release. All six
reproduced failure names passed in both final solver logs. Workspace
formatting, public and private Rustdoc, and Clippy for the library
and tests passed with warnings denied where applicable. See the
[consumer measurements](feature-tradeoffs.md#hypercurve-selected-contacts-15-december-2026).

Verified 83 files (639,437 bytes) on local evidence branch
`rustdoc-hypercurve-selected-contacts-20261215` at `a379cde7f6e614c91585d8ac373f094362b5e0ab`.
The record digest is
`05166387984d783fb4017db3f98fca70786fed6fd25a9207defba00dde1ed233`.
