# HyperBREP Exact Support Matrix

R24's named native planar-image receipt pilot preserves source fidelity through
restriction/reversal and native save/reload, with metadata admission before
scalar decoding. It adds no filled-solid or spatial error-bound claim. The
[Hypercurve owner record](../../hypercurve/PERFORMANCE.md#r24-per-output-parallel-fidelity-2026-11-04)
owns its measured qualification; other consumers remain open.

This matrix describes certified behavior in the current clean-break API.
“Unsupported” means the operation returns a structured error; it never means
that sampled or tolerance-based geometry is substituted.

The updated [acceptance contract](../../../docs/admission.md) applies to
completed workflows, beyond individual rows in this matrix. Numerical
certainty, topology validity and fidelity to a source are distinct claims.
The [integration record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-upstream-integration/README.md)
retains current checks and open composition/delivery gates; no whole-stack or
released-package qualification is inferred from the carrier inventory.

## Partial wire intersections

Native wire simplicity examines curve pairs in assembled path order.
An overlap or an extra visit invalidates a pair. For neighbors the
parameters must identify their shared traversal endpoint, or both
seams of a two-piece loop. A proved visit elsewhere invalidates that
pair even if another span is unresolved. A matching seam alone leaves
an incomplete pair unresolved. Between distinct wires, any proved
contact in the path report rules out disjointness.

A retained surface trace needs complete interval coverage and spatial
image validation to count as an existing boundary. Isolated contacts
cannot establish coverage. See the [mixed span tests](../../../docs/research/rustdoc-audit.md#hyperbrep-wire-contact-diagnostics-22-december-2026).

## Periodic shell validation

| Geometry | Certified cases | Limits |
| --- | --- | --- |
| Finite cylinder | Independently shifted longitude bands and coincident wall frames, including an opposed axis, translated origin and T-junction. Subtract a strictly interior sphere and replay the cavity. | Different charts must describe the same cylinder and cover each required wall exactly once. |
| Coaxial sphere and cylinder | One or two intersection latitudes, with coincident wall charts that can differ in origin, phase, whole turns and axis direction. Replay intersection, union and both differences, including two disjoint ends. | Requires the exact latitude, pole and disk tests for the selected shell. The two spherical caps can use opposite polar directions on the same axis line. |
| Intersecting spheres | Replay a lens, union or difference after dividing one or both caps into full-turn bands and a polar face. | One sphere per region, with a common rim and strictly intersecting supports. Only the removed sphere has inward faces. |
| Ring torus | One face with two closed seam edges, unequal columns and independent whole turns on either axis. A half ring can use one 180° column and two disks. | Rectangular patches in the same parameterization. Gaps fail. A repeated open cell gives `SelfIntersectingSolidShell`. The constructor still produces its usual grid. |
| Partitioned sphere | Two complete polar caps, optionally separated by latitude bands. Each chart can shift longitude and swap poles. Outward shells and strictly contained reversed cavities replay. | All faces must lie on one sphere with a common polar axis line. Bands must cover the interval between caps exactly once. |
| Spherical cap | One complete, consistently directed latitude loop strictly between the poles. | A regular spherical chart rectangle remains a patch. Its first edge cannot certify a cap. |

The [coverage proof](ARCHITECTURE.md#coverage-in-periodic-charts) preserves
the stored charts and shared edges. See the [regressions and limits](../../../docs/research/rustdoc-audit.md#hyperbrep-periodic-shell-validation-16-december-2026)
for the tested partitions, replay and downstream operations. The
[wall and torus tests](../../../docs/research/rustdoc-audit.part-5.md#hyperbrep-periodic-wall-frames-and-repeated-torus-sheets-20-december-2026)
cover changes of reference chart and repeated sheets. The
[polar chart tests](../../../docs/research/rustdoc-audit.part-5.md#hyperbrep-independent-polar-charts-20-december-2026)
also cover a shared rim on distinct spheres, reflection and subtraction.

## Circular revolution patch area

A circular profile whose closed bounding ball misses the axis is
clear for every retained trim. If separation is unproved, contact
analysis still covers the retained interval. A profile can be clear
of the axis without being a meridian.

On a rectangular revolution face with scalar trim bounds, the meridian
integral requires the circle plane to contain the axis and the radial
direction to stay fixed. For a perpendicular plane and strictly monotone
radius, the area is half the swept angle times the absolute change in
squared radius. Stationary endpoints are allowed. Oblique, parallel
offset, radially folded and constant-radius flat cases lack a supported
area formula. See the [area and clearance controls](../../../docs/research/rustdoc-audit.md#circular-revolution-area-15-december-2026).

## Transforming a staged model

An edit can exchange face boundaries or wire traversals before a
reflection or axial scaling. At chart transport each wire needs one
face and each edge use needs one wire. Missing or duplicated owners
give a repairable validation error. A chart shared across different
coordinate maps splits in use order. An unused pcurve follows the
zero-pivot reflection and has no axial scale.

A nonsimilarity can require fresh validation of an edited cylinder
prism before conversion to an extrusion. The circular profile must
still admit the map. The [edit and replay tests](../../../docs/research/rustdoc-audit.md#chart-ownership-during-edits-15-december-2026)
cover a doubled axial length and reflected similarities.

## Solid vertex links and planar point queries

Each solid shell, including a cavity, requires two opposite uses per
edge and a single circular link at every incident vertex. This check
also applies to proof transfer and native replay. A sheet can remain
open. Geometric embedding, orientation and cavity placement still
require their own proofs.

After checking the boundary, the planar classifier retries rays that
hit a trim. For a closed straight shell with E edges, at most 2E + 1
additional directions suffice if all predicates decide. A curved trim
has no such guarantee. See the [pinched prism and valid
control](../../../docs/research/rustdoc-audit.md#solid-vertex-links-and-planar-rays-15-december-2026).

## Full-turn profile admission

A positive lower bound on radius proves axis clearance. When a path's
control hull reaches the axis, the builder can still certify a positive
starting radius and exclude contact over the entire meridian. The finite
axis segment extends beyond both axial bounds. A blocked intersection
cannot establish clearance.

Native solid replay checks the actual meridian trims. A simple closed
sequence of lines and arcs uses the contour test. For native spline and
Bézier paths, each fragment needs an injective coordinate and complete
pairwise contact tests that allow only the designated seams. The retained
planar-image path uses the arrangement's simple-loop test. Signed area
alone cannot certify an embedded shell. See the [annular replay and
Boolean witnesses](../../../docs/research/rustdoc-audit.md#full-turn-meridian-admission-and-replay-15-december-2026).

## Angular chart selection

For a native circular or elliptic arc spanning one turn, a match at either
endpoint proves both seam visits. The inverse uses the chart period when
direct coordinate comparison at the other endpoint is undecided. The
[inverse and crossing tests](../tests/retained_parameters.rs) cover both
traversals at √2 radians and distinguish a circular arc short of a turn by
10⁻⁸⁰ radians. [Closed-edge replay](../tests/closed_edges.rs) preserves the
full carrier when splitting its edge.

Splitting the curve itself creates shorter charts. At √2 radians, both
charts recover the original seam even when range reduction stores sine in
one expression and cosine in another. Hyperreal can certify their signed
relation when the argument sum or difference is an exact multiple of π/2.
This proof has finite work and coefficient limits. At √2 + 10⁻¹⁵⁰⁰ radians
the [full-turn inverse](../src/geometry/periodic_tests.rs) can still use
the period. A shorter chart without a coordinate proof can still return
an unresolved predicate or numeric exhaustion.

An axial plane/cylinder intersection can retain an unwrapped longitude on
either side of a meridian when the radial x coordinate proves the half-plane.
The same construction gives a canonical cone longitude through π. Selecting a
longitude in `[0, 2π)` still needs a strict comparison at the positive x-axis
cut. A principal angle in `(−π, π]` needs that comparison at the negative
x-axis cut. Incidence and face-trim decisions retain their own proof requirements.
The [audit and regression cases](../../../docs/research/rustdoc-audit.md#angular-charts-for-axial-lines-and-conical-revolutions-2026-12-13)
cover the cylinder trace, the cone inverse and the principal-angle decisions.

For volume, the radial first moment of the outer profile less those of
the cavities is multiplied by 2π. [Construction tests](../src/construction.rs)
cover square-free and repeated-root cubic weights, several quartic
factorizations and a degree-nine weight (1 + t)⁹. The last example
reparameterizes the same polynomial image by 2t/(1 + t). These examples
do not imply support for arbitrary weight polynomials.

## Integrated continuation qualification (2026-11-05)

The [integration admission](../../../docs/research/brep-continuation-2026-11-05.md)
qualifies code `0136c20c9ec1237f84362f49b35a6db2811a0db5` on the maintained
finite corpus. Default/all-feature BRep records 847/856 successful test/doctest
harness reports, including replay subprocesses;
MSRV downstream IO passes 127. All 280 local workflow/Clippy commands qualify
with actual revisions and complete unchanged owner/dependency source proofs.
The existing 18-package stable/MSRV consumer pipeline passes; BRep/IO remain
outside that release set. This supersedes earlier open pre-push notes for this
checkpoint without changing their historical validation scopes.

General selected tensor sections retain their original source projection;
rational native iso sections retain their specialized pcurves and multiplicity.
Planar face splits retain supplied exact chords after the original topology
preconditions, so selected boundary vertices need no scalar coordinate view.
The original nonlinear recut checks material, exact 2^-60 roof separations,
cold/fresh native replay, another cut, independent prism set differences,
volume one and empty recovery. The same fixture executes on zero-import WASM
with the default stack and reciprocal native replay; it does not qualify a
public ABI or every WASM workflow.

The rejected sign-index experiment is removed. Fifteen exact ordinary cost
workloads retain matching receipts, independent assertions and adverse
measurements. Shared-target source-attribution failures remain explicit;
final owner builds use private targets. No statistical speedup, universal
closure or total work/heap/cancellation bound is established. At that checkpoint,
proper mixed spatial inverse loci and punctured selected implicit branches
still block; the spatial extension below supersedes the former for retained
planar/tensor images. General modeling, runtime fuzz/coverage and release remain open. See the
existing [implementation ledger](IMPLEMENTATION_STATUS.json) for the increment.

## Spatial parameter components (2026-11-07)

The [scoped admission](../../../docs/research/spatial-parameter-components-2026-11-07.md)
extends retained planar/tensor images and their affine images to proper
continuous and mixed point preimages. `CurveParameterLocation::Components`
reuses Hypercurve's source-span components, exact charts and endpoint inclusion.
Its `contains` query preserves complete membership. `Curve3::point_at_component`
consumes an explicit source germ through the original Hypercurve source and
surface evaluator; it recomputes the current image after validating the chart.
Ordinary parameter-only evaluation retains its ambiguous-knot error.

The original selected-point fixture now returns exactly `[0,1/3] union {1}`.
Restriction, reversal, selected parameters, reflected nonuniform affine maps,
discontinuous one-sided germs and native replay consume these results. Finite
contact/topology consumers that cannot assemble continuous components return
a typed blocker. That checkpoint leaves direct spatial NURBS mixed loci open;
the native increment below extends them. Punctured selected implicit branches
remain open. No general algebraic inverse or solid-operation
closure is inferred. Scoped owner/downstream checks pass; a new full pre-push
qualification is still required before this increment is published.

## Native NURBS components and selected point sources (2026-11-07)

The [native admission](../../../docs/research/native-nurbs-components-2026-11-07.md)
extends positive-weight native spatial NURBS to complete interval/finite point
loci within the existing finite Bézier inverse authority. Exact native charts
retain constant intervals, isolated selected roots and both knot germs.
`point_at_component` validates the chart and retains the original NURBS/global
parameter for selected points. Checked component construction is parameter
metadata; it grants no independent incidence certificate.

Independent degree-one, weighted quadratic and degree-six witnesses consume
restriction, reversal, reflected affine transport and cold native replay.
All seven maintained functions execute on zero-import/default-stack WASM;
reciprocal native/WASM and fresh-process replay also validate the generated
point's original source/global parameter. Final Hypercurve records 3,180
successful harness reports and 37 existing ignores; BRep 869, IO 127 and MSRV
BRep/IO 996. Stable/MSRV strict Clippy, docs, WASM/fuzz checks pass. The final
15-case ordinary campaign completes with matching receipts and retains an
adverse 1.1683 descriptive timing ratio; concurrent validation prevents a
statistical performance admission. Full new pre-push and release qualification
remain separate. All work packages stay open or in progress.

## Exchange

[HyperBRep IO](../../hyperbrep-io/README.md) parses/writes the bounded Part 21
HEADER/DATA subset with exact numeric lexemes, simple/complex instances, typed
parameters, aggregates, original encoded string tokens and multiple DATA sections.
Unknown records and unresolved references remain addressable by source IDs.
Native tests and an executed WASM probe cover deep input, round trips and limits.
Syntax success alone confers no geometry authority. The typed STEP layer now
adds checked standard headers, decoded text, exact unit graphs, selected
faceted import, planar straight-edge advanced import with 3D/pcurve source
parameter maps, direct circular edges and supplied analytic pcurves on
planes/cylinders/ring tori, and exact faceted or selected analytic export. Circular source maps retain
independent angle units, sense and phase; full edges and seam uses remain distinct.
Holes and selected body occurrences are accounted for; unsupported records
remain in the source exchange. Import uses native strict validation without
implicit healing or tolerance welding. See the
[mapping contract](../../hyperbrep-io/docs/STEP_MAPPING.md),
[dependency decision](../../hyperbrep-io/docs/PARSER_REVIEW.md) and
[advanced-import evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-advanced/README.md).
Complete EXPRESS/AP conformance, whole-document/product traversal, assemblies,
general periodic seams, other analytic/spline exchange, void and remaining analytic export
and approximate export remain open. The
[circular import evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-circles/README.md) exercises
native edits, replay and Boolean/empty continuation separately from an
independent floating-point reader.

`write_advanced` preserves explicit native vertex/edge identity, every directed
use and face bound, orientation, and selected occurrence for plane/cylinder/ring-torus
solids with line/circle edges. Reports retain native sources, exact emitted
curve parameter intervals and UV chart maps. Native pcurves/history are not
serialized by this direct-curve exchange encoding. Decimal and homogeneous
direction representability, unsupported families and limits fail typed.
The [analytic-export evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-step-analytic-export/README.md)
includes independent graph checks, oblique/radical frames, split/reflection,
holes, units, near-coincidence, native replay, Boolean/empty continuation,
OCCT reading and real WASM execution. The subsequent
[native similarity evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-analytic-similarity/README.md)
retains the original frame failure and completes physical cylinder scaling,
reflection, exact unit export/reimport, native replay and Boolean continuation.
Unit selection itself does not transform the source geometry.

## Operation resources

`OperationContext` shares explicit refinement and promotion allowances across
a synchronous batch and its nested BREP/Hypercurve/Hypersolve calls. It returns
typed resource exhaustion and admitted usage while retaining strict predicate
authority. This is partial solver-work accounting: scalar precision, complete
geometry work, memory, deadlines, cancellation and worker allocations are not
covered. See the [operation-scope contract](ARCHITECTURE.md#operation-scopes).

During [edge admission](../../../docs/research/rustdoc-audit.md#edge-and-chart-diagnostics-15-december-2026), a refused endpoint
comparison reaches the builder as a geometry error. The enclosing
budget receipt distinguishes cancellation from denied refinement.
A represented vertex can still supply an inverse proof after ordinary
uncertainty. Normalizing a rational Bézier image to a single bilinear
NURBS span preserves a blocked homogeneous endpoint projection.
This check uses the existing scalar sign evidence and can succeed
after refinement.

## Planar polynomial branch prerequisite

Hypercurve consumes complete admitted rational bivariate zero-set graphs as
native branches and separate isolated points. Branches retain selected source
endpoints and ordered fiber identity through evaluation, subdivision, reversal
and similarity; bounds conservatively enclose the full source rectangle.
Correlated point definitions replay through the existing selected-fiber owner.
The BRep archive accepts these definitions in retained-chord endpoints, charges
both equation degrees and coefficient/row entries, and rejects forged singletons.
See the [finite branch evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-polynomial-branches/README.md).
Mixed affine coordinates now remain selected in the same algebraic field and
carry replayable point/form recipes. Existing BRep scalar charts and planar
spatial images consume them through complete edge validation, transforms and
deterministic native archive replay; see the
[image evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-selected-fiber-images/README.md).
This does not supply general rational planar/spatial maps, branch derivatives,
filled arrangements, tensor-surface images, both section charts or whole
implicit-branch archives. The plane section solver also handles the
[biquadratic interior loop](../tests/support/plane_tensor_sections.rs).
The regression checks both semicircles, their common endpoints and
their images on both operands without a boundary seed.

Materialized pcurve correspondence now accepts retained `CurveParameter2`
values and returns spatial `Parameter` values, with strict domain membership.
Selected retained/iso mappings preserve restrictions, reversal and checked
archive replay; selected iso carriers use degree-one splines in the original
chart. Represented iso carriers retain native lines. Angular selected interior
queries still fail typed when their coordinates are unavailable. The complete
section evaluator and selected angular/procedural surface images remain open boundaries.
See the [parameter-map evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-selected-pcurve-maps/README.md).

For [selected cuts in an affine chart](../../../docs/research/rustdoc-audit.part-6.md#selected-section-charts-30-december-2026),
`SurfaceIntersectionPcurve::materialize` keeps the full native plane
projection or transverse ruling graph and restricts its source.
This covers lines, positive-weight rational Béziers and clamped NURBS
when the carrier, order and chart maps are certified. A multi-span
graph joins at represented profile knots before applying selected
limits. Its construction can still require every source span.
A restricted pcurve determines UV coordinates on one operand.
It does not establish that the spatial curve can be split at the
same parameter or that a face contains the trace. Angular sweep
materialization still requires represented spatial bounds.

Retained pcurve `point_at` accepts `Parameter` and returns
`hypercurve::CurvePoint2`, preserving selected UV images. Native rational
sections/projections, retained/iso charts and admitted planar-lift similarity
charts support exact queries and point-graph replay. The face classifier accepts
these images directly; periodic coordinate arithmetic explicitly requests a
stored view. Selected angular and general procedural non-similarity projections
remain typed blockers. `Surface::point_at` consumes joint UV points and
retains plane, rational tensor, native rational-profile extrusion and
fixed-angle cylinder and cone images.
See the [evaluation evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-pcurve-evaluation/README.md).

`Surface::point_at(&hypercurve::CurvePoint2)` returns `GeometricPoint3`.
Represented inputs preserve all nine surface evaluators. Selected plane images
retain the source surface and joint UV authority, with exact affine queries,
conservative source bounds, transforms, translation/rotation origins and archive
replay. Finite and lower-bounded domains are checked before representation
dispatch. Periodic axes retain their unbounded real semantics. Angles
without a scalar view and general procedural images can still block
evaluation. Bounds retain the planar owner's representation
limits. See the [surface evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-surface-evaluation/README.md).

Selected joint rational-query points and source-bound rational parameters retain
both original selections and denominator guards in native point/pcurve archives.
The [query archive witnesses](../tests/selected_query_archive.rs) cover a line
with independent cubic-root endpoints, a rational parabola restriction, cold
replay, re-export and further split/replay. Input admission counts nested query
sources and all stored polynomial rows/coefficients before scalar decoding.
These entries extend [the version-17 record grammar](SELECTED_ARCHIVE.md);
qualification and remaining derivative/region gaps are recorded in the linked
[Hypercurve execution ledger](../../hypercurve/FUTURE_WORK.md). They do not
establish general spatial intersection or solid closure.

## Spatial curve carriers

For planar and tensor images, `Curve3::split_at` keeps both halves in the
source chart if either original endpoint lacks a scalar view. With two
stored scalar endpoints it rebases each half to the unit interval.
`subcurve` can cut a proper unit-parameterized piece from either kind of
domain when both new bounds are represented. `restrict_source` keeps the
existing chart and accepts selected cuts. Each operation still requires
exact ordering and a supported source restriction. The
[section tests](../../../docs/research/rustdoc-audit.md#hyperbrep-section-charts-21-december-2026)
exercise a selected cylinder branch in both directions.

Procedural analytic-parallel pcurves replay quadratic/cubic/homogeneous rational
sources, signed distance, selected parameters and traversal. The spatial
`PlanarImage` carrier retains that source in an injective affine plane frame.
Represented endpoint intervals use a unit spatial chart; selected intervals
retain a signed source chart with exact `ParameterRange` endpoints. Native scalar
queries and inverse location reuse the planar owner. Selected point queries
retain that owner's evidence for exact affine comparisons, conservative bounds,
transforms and native replay; absence of scalar coordinates is an unavailable
view. See the [selected-image admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-planar-images/README.md).

| Family | Evaluate / derivatives | Bounds | Parameter location | Reverse / split | Persistence |
| --- | --- | --- | --- | --- | --- |
| Affine image | Source-supported exact point/derivative mapped by a certified invertible matrix | Conservative image of source bounds | Source query in inverse coordinates; original typed limitations | Source domain/restriction semantics | Exact source and matrix, archive 12 |
| Planar image | Represented or retained selected point, including selected finite-domain endpoints; owner-supported represented-parameter derivatives (first order for analytic parallels) | Conservative lifted finite source or point bound | Plane membership plus exact source inverse query and chart filtering | Exact represented restriction / reversal; selected topology edge split | Exact for admitted pcurve sources, source charts and selected points/trims |
| Tensor image | Represented or selected UV source point through the retained positive-weight rational Bézier tensor (joint rational surface image); first derivatives at represented UV points and tangents; higher orders and selected derivatives typed | Tensor control hull | [Coordinate pullbacks and joint preimages](#tensor-image-inverses) for admitted rational, spline and selected polynomial UV sources. Continuous components require coverage of all three coordinates. Unsupported source inverses remain typed | Exact source restriction / reversal; topology edge split; [scalar endpoint recovery](#selected-root-proposals) when comparison with the selected UV point succeeds; open face splits on the tensor face, including radical endpoints; bridge cycles of restricted sections between the outer boundary and generated holes (`FaceRef::split_by_surface_curves`); open chains of sections between two outer-boundary points (`FaceRef::split_by_surface_curve_chain`) split the face through new junction vertices; closed chains of sections (`FaceRef::split_by_surface_curve_loop`) become an inner wire plus an enclosed face, oriented by exact area or, for implicit branches, by the exact signed ray crossings of a proposed interior grid point; whole-definition edge-image proof against a pcurve on an equal tensor or one with a proved unit-U reflection and exact source-chart reversal transport (selected endpoints need no scalar view) | Inline tensor controls and weights with the admitted pcurve source, archive 16 |
| Translation of retained point | Authored parameter retains the original point; constant first derivative | Conservative union of endpoint bounds | Verified source shifts and endpoints for selected points, or a varying scalar coordinate checked in 3D | Exact reversal and authored-parameter split | Exact retained origin and authored displacement |
| Rotation of retained point | Authored angle retains source. Positive-order derivatives require stored origin coordinates. | Conservative full-orbit enclosure | Certified endpoints including selected points. Interior visits require stored origin and query coordinates. | Exact reversal and authored-angle split | Exact origin, axis and angular chart |
| Finite line | Exact, arbitrary positive derivative order | Exact | Certified | Exact | Exact |
| Circular arc | Exact angle semantics | Conservative exact | Certified, including seams | Exact | Exact |
| Elliptic arc | Exact angle semantics | Conservative exact | Certified | Exact | Exact |
| Rational Bézier | Homogeneous exact | Positive-weight control hull | Certified algebraic decomposition | Exact | Exact |
| Finite nonperiodic NURBS | Homogeneous de Boor / arbitrary derivatives | Positive-weight control hull | Certified Bézier-span decomposition | Exact knot insertion | Exact |

Planar-image archive sources include lines, circular arcs, quadratic/cubic
polynomials, rational quadratic/general Beziers, NURBS, analytic parallels and
admitted source restrictions. Polynomial B-spline source archives remain typed
unsupported; builders retain their existing exact NURBS promotion. Version 10
stores explicit source-chart coefficients and retained point definitions. Finite plane
contacts delegate to the planar owner after proving finiteness on the consumed
source interval, including represented restrictions of signed-weight sources.
General carrier intersections, independently selected axial translation parameters, closed planar-image
edges, general revolution certificates, and canonical ordering of unlike
procedural sources remain typed frontiers. Extrusion inverse queries are exact
when the retained source plane is transverse to the extrusion direction.
No STEP family or general metric integration is added.

`Curve3::parameters_of` accepts authored or retained `GeometricPoint3` inputs
and returns `Parameter` values, including selected algebraic roots without a
stored `Real` view. Native lines check all three support equations and their
finite domains for selected inputs. Planar images use exact plane incidence,
joint affine projection and Hypercurve's complete inverse; affine images
transport the retained query through the inverse transform. Other selected
input families without complete inverses report `UnsupportedParameterLocation`. Native rational Bézier and NURBS inverses also accept retained
joint queries without coordinate materialization. Hypercurve isolates roots
over that query's selected coefficient field and checks both original planar
equations, denominator guards and exact active domains; the spatial consumer
then certifies all three coordinates at each selected root. For a native Bézier
span, another coordinate plane can supply the inverse when a projected control
comparison or planar root query is undecided. NURBS queries
preserve authored knot charts and deduplicate isolated seam parameters. A
preimage containing a whole span of a partly constant native NURBS uses
`CurveParameterLocation::Components`. It retains closed span intervals and
isolated visits in their source charts. A wholly constant curve returns
`EntireDomain` for its image point and `None` for a proved distinct point.

For represented line queries, a certified nonzero direction coordinate
provides the candidate parameter. Any proved mismatch on the other coordinates
excludes the point. For retained line queries the analogous witness is a nonzero
normal residual evaluated on the original selected point. Circle and ellipse inverses can use a certified half-plane
to recover the phase modulo a turn. A coordinate too small to represent in
binary64 still contributes to that phase. Unresolved incidence or finite-chart
membership remains a typed failure.

Recovered selected native spline parameters support edge splitting, cold and
fresh-process replay, inverse location after reload and another split. The
degree-elevated affine tensor cube with a quintic-trimmed native spline edge
also completes graph stitching, cold replay and a further Boolean cut, with
both directed differences against an independently specified half cube empty.
This does not complete arbitrary curve pairs or every retained source inverse.

TensorImage inverses now consume joint selected queries through
`Curve2::rational_image_point_locations`, retaining the tensor, original UV
source, and source/spatial parameter map. Native span substitution and selected
branch coefficient-field sections share planar incidence authority. Every
candidate is checked on the full spatial image; matching two coordinates is
insufficient. Spline knots and distinct visits survive projection and reversal.
Zero coordinate pullbacks mean containment and do not invalidate the query.
The original paraboloid section supports inverse location, a split of both
incident face uses, cold/fresh-process replay, another selected split and
reflected affine replay. Exact tensor row/weight reversal and UV/source chart
transport prove the reflected whole image, with changed interiors and wrong
parameter laws rejected independently of endpoint agreement.

Rational-map queries preserve source and map poles even when factors cancel.
Native circular charts keep all visits and shared seams. Discontinuous spline
knots retain both source charts even when their parameter and mapped point
agree; only proved equal original UV seam points are merged. A proved constant
image returns the entire domain only with nonzero-denominator coverage.
`CurvePointLocations2::Components` now retains proper continuous and mixed
preimages on native rational spans, with the original source span chart and
exact endpoint inclusion. `CurveParameterSet2` supplies each component closure;
open ends retain original source/map denominator zeros, including canceled
factors and selected algebraic roots. Ordinary native point queries share this
authority. `Curve2::intersect_point_locations` consumes complete results from
the same unchanged source atlas, preserving one-sided knot germs rather than
intersecting authored scalar values alone. Finite-only callers explicitly reject
continuous results; existence-only callers consume their nonempty membership.
This is an additive public enum variant with updated exhaustive consumers, not
a parallel inverse interface. Native archive version 17 is unchanged.

TensorImage inversion intersects complete projection loci before transporting
finite candidates to the spatial chart and validating the original three
coordinates. The preserved quadratic tensor/spline witness now recovers exactly
`{0, 1/3, 2/3, 1}`, although every planar projection has an interval component;
restriction, reversal and reflected affine-image queries consume its result.
The original planar spline witness yields `[0,1] union {5/2}`. Denominator
punctures, algebraic restriction endpoints and discontinuous germ intersection
have independent exact expectations. These are scoped completion claims,
subject to the linked increment's fixed-source validation receipts.

Proper continuous/mixed spatial inverse results on retained planar/tensor
images now use `CurveParameterLocation::Components`, with exact affine chart
transport, source germs and endpoint inclusion. Complete tensor projection loci
must cover all three coordinates before publishing a continuous component.
Positive-weight native spatial NURBS now assemble partially constant spans and
finite visits through their existing exact span inverse authority. Lower-level
unsupported incidence still propagates. Punctured constant images of selected implicit branches,
unresolved shared components, other procedural UV sources and general
arrangement/solid reconstruction remain open. No general algebraic inverse or
total work/heap/cancellation bound is claimed.

`Curve3::point_at(&Parameter)` returns `GeometricPoint3`, retaining selected
images for lines, rational Béziers, finite NURBS and planar images. It supports strict
coincidence/coordinate/linear-form comparisons, conservative enclosures and certified
invertible affine transforms. NURBS selectors stay in their authored knot
chart. Planar images retain the source point and evaluate their frame's affine
forms through Hypercurve. Scalar parameters expose stored coordinates for
authored carriers; retained translation/rotation origins can keep selected
source images even at scalar parameters. Independently selected conic/rotation
angular evaluation returns `UnsupportedSelectedEvaluation`.

Native coefficient derivatives/subdivision still require stored
parameters/coordinates. `Curve3::domain`, closed surface domains and contact-pcurve
domains use `ParameterRange`; coefficient consumers request fallible represented
views. Archive version 12 retains selected geometry graphs, correlated point
definitions and straight translations of retained origins. Topology vertices and edge trims retain selected
images and parameters; affine pcurve transfers and exact edge splits preserve
them. A remaining scalar-only path returns `UnrepresentableParameter` or
`UnrepresentablePoint`. Selected sheet fixtures, cuboid edge subdivisions and
cylinder axial subdivisions independently replay. General selected solid
recertification and complete resource bounds for decoding remain open. See the
[archive contract](SELECTED_ARCHIVE.md). See the
[parameter contract](ARCHITECTURE.md#retained-inverse-parameters) and
[spatial point contract](ARCHITECTURE.md#retained-spatial-points).

Circle, ellipse and nondegenerate retained rotation edges, including their
invertible affine images, may retain one vertex at both endpoints when
their exact interval spans one full period. The vertex lists that edge once.
Incident edge uses and parameter endpoints remain distinct. Single-edge
circular caps and a cylinder with one periodic side face validate,
subdivide and replay. Standalone closed ellipse and retained rotation edges
subdivide and replay. Ellipse/plane pcurve-image admission remains open.
Other closed curve families return
`UnsupportedClosedEdge`. See the [closed-edge contract](ARCHITECTURE.md#closed-edges-and-periodic-seam-uses)
and [evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-closed-edges/README.md).

Retained rotations preserve their point source, unit axis and signed angular chart.
Similarities and reflections transport that chart. Other invertible affine
maps retain the original rotation in an affine image. The
[inverse fixtures](../tests/selected_revolution.rs) cover both seam visits
after selected-point replay and an interior query under reversal and shear.
General selected interior inverses, independent selected angular parameters,
derivatives without origin coordinates and general intersections remain open.
Selected revolution patches prove complete boundary images and axis clearance.
Global embedding and solid interior need separate proofs. See the
[finite qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-revolution/README.md).

### Tensor image inverses

For a spatial point with stored coordinates, pull back X−xW, Y−yW
and Z−zW through the positive-weight patch. Isolate the zero set
of one polynomial and check the other two at the same selected UV.
If the source shares a branch, discard that coordinate's tentative
visits and try another. A refused span pair or a proved undefined
predicate must reach the caller even in a report with an overlap.
An unresolved shared component alone can permit another coordinate.

For a selected point or an unsupported scalar route, the source
can supply complete preimages under xy, xz and yz projections.
An unsupported projection can yield to another. Intersect the
available preimages, map finite candidates back into the spatial
chart, and check each against the original point. Continuous
components need complete projections covering all three axes.
The whole-domain result on this route requires all three pairs
to certify the entire source. A missing proof can leave the query
unsupported. Distinct visits to the same point remain distinct.

[Storage and retry tests](../../../docs/research/rustdoc-audit.md#tensor-image-inverses-22-december-2026)
cover the local coefficient tables, projection copies, visit and
component lists and transformed control and weight nets.
The transform keeps the UV source and signed chart even under a
reflection. Coefficient arithmetic inside Hypersolve, planar queries,
scalar storage and shared carrier allocation have separate limits.

### Selected root proposals

For a selected polynomial endpoint on a tensor patch, first recover
one UV coordinate. It may already have a scalar value, match 0 or 1,
or match a root of the projection resultant of F and its derivative
in the other coordinate. Substitute that value into F. Test the other
coordinate against 0, 1 and roots of the specialized polynomial.

The [shared search](../../../docs/research/rustdoc-audit.md#selected-root-proposals-22-december-2026)
also serves planar lifts, iso-lines, conic contacts and radial turns.
It tries proved zeros and bounded rational roots first. It can then
propose linear and quadratic solutions, pure cube roots, real Cardano
forms, shifted biquadratics and Ferrari splits with a rational resolvent
root. Above degree four, it tries rational quadratic factors by
interpolating signed divisors at 0, 1 and −1. The common denominator
must fit within 10⁹, the scaled calculations within signed 128-bit
arithmetic and each sample magnitude between 1 and 10⁶. Exact division
must succeed before the search continues on the quotient.

Only proved equality with the selected coordinate or parameter accepts
a proposal. An undecided comparison can leave the scalar view unavailable.
Missing proposals cannot exclude a contact. Invalid comparisons and
refused candidate tables stop the query. Solver and scalar allocations
have separate limits.

## Surface carriers

For [inverse charts on planar bilinear patches](../../../docs/research/rustdoc-audit.md#projective-patch-incidence-15-december-2026),
a spatial rational Bézier must lie in the plane of the patch.
Every spatial control must pass that exact test before projection.
The fractional-linear inverse requires a parallelogram of controls
and nonconstant positive rank-one weights. It preserves the native
chart for a single degree-one NURBS span in each direction.
Correspondence and containment of the retained UV trace are separate
checks. An unresolved plane test remains an explicit predicate error.

With `interval-ranges`, positive-weight native rational Bézier tensors also
admit source-bound coordinate and both-UV-partial enclosure attempts over
finite dyadic parameter boxes. The retained C1 certificate can project to a
native spatial `Aabb` for certified exclusion. Canonical empty boxes, generated
algebraic subdivisions, reflected nonuniform affine images and checked native
replay are exercised. This adds no rank, trimmed-face membership, intersection
completeness or solid-topology claim. Other surface families return a typed
unsupported diagnostic; denominator overestimation can refuse certification
even for a valid positive-weight patch. See the
[contract](SURFACE_INTERVAL_RANGES.md) and the existing
[implementation record](IMPLEMENTATION_STATUS.json) for qualification scope.

| Family | Domain / evaluation / partials | Bounds | Supported topology image proof | Transform | Persistence |
| --- | --- | --- | --- | --- | --- |
| Plane | Exact | Unbounded | Line, circular arc, rational Bezier/NURBS and retained planar-image agreement | Affine | Exact |
| Cylinder | Periodic `u`, unbounded `v` | Unbounded | Axial line and constant-`v` circle | Certified similarity / reflection | Exact |
| Sphere | Periodic longitude, closed latitude | Exact cube | Complete closed-surface face without seam/pole edges | Certified similarity / reflection | Exact |
| Cone | Periodic `u`, lower-bounded `v` | Unbounded | Generator and constant-`v` circle away from apex | Certified similarity / reflection | Exact |
| Ring torus | Periodic `u` and `v` | Exact cube | Both constant-parameter circle families | Certified similarity / reflection | Exact |
| Linear extrusion | Profile domain × unbounded | Unbounded | Line/circle/ellipse/rational Bézier/NURBS/planar-image profile and extrusion direction | Family-preserving | Exact |
| Revolution | Periodic × profile domain | Conservative exact | Native meridians/latitudes; coordinate charts also retain selected planar-image meridians and rotation origins with complete axis clearance | Certified similarity / reflection | Exact |
| Tensor rational Bézier | Closed × closed | Control hull | Exact iso-boundary rational Bézier curves and subintervals | Affine | Exact |
| Tensor NURBS | Active closed domains | Control hull | Exact iso-boundary NURBS curves and subintervals | Affine | Exact |


`partials_at` and `normal_at` take a joint Hypercurve UV point. First partials
and unit normals are exact spatial vectors with optional stored coordinates.
Selected planes, positive-weight rational tensors and native/admitted retained
profile extrusions are supported. Cylinders accept selected heights and cones
accept selected slant distances at scalar longitude. Unavailable angular or
profile fields remain blockers. NURBS preserve native knot ownership,
including nonsmooth internal knots and the closed final endpoint. The derivative
at a nonsmooth knot is the owned span's derivative, not a two-sided limit.

For [selected cylinder heights](../../../docs/research/rustdoc-audit.part-6.md#selected-cylinder-heights-31-december-2026),
the point retains the original UV and cylinder. At longitude u the ruling
is S(u, 0) + v Z, with Z the unit axis. Both partials are independent of
height. A similarity with scale s maps v to s v. Reflection also maps u
to −u, preserving the angular lift across the seam. The inverse of a
translation sweep checks candidate parameters by exact coincidence.

For [selected cone rulings](../../../docs/research/rustdoc-audit.part-6.md#selected-cone-rulings-31-december-2026),
v is nonnegative distance from the apex A along the unit generator
D(u). At scalar longitude u, the retained point is A + v D(u).
The partials are v D′(u) and D(u). At zero distance the angular
partial vanishes and the normal is singular. Similarities scale v
and reflection negates the lifted angle. A translation of the apex
can supply a candidate sweep parameter subject to the same incidence
check as a cylinder.

After a selected edge split, the frustum proof and side area query
can join adjacent restrictions of the same directed source line.
The resulting segments must still tile the chart rectangle for shell
admission. Every original use and parameter map stays in the model.
The [seam regression](../tests/closed_cones.rs) checks both lifts,
cold validation, exact measures and Boolean identities on one frustum.

For a [selected rational surface point](../../../docs/research/rustdoc-audit.md#selected-surface-storage-22-december-2026),
retain the UV selection and the original nonzero weight W.
A component X/W has partial (X′W−XW′)/W² in the selected
chart. The two NURBS partials use the original knot units.
An extruded line, rational Bézier or NURBS profile uses the
homogeneous displacement vW times the sweep direction.
The v partial is the direction itself.

Refusal of a local basis copy, weight grid, plane projection
or coefficient table returns numeric exhaustion. The same
applies to the constant forms that represent a Cartesian
direction in a mixed dot product. Scalar and solver storage,
shared owners and copies inside Hypercurve have separate limits.

Shared-field spatial cross/dot/length/equality and normalization queries retain
positive root branches. Parallel-offset unit normals and zero-dot comparisons
can discard a proved positive speed factor; full radical derivative magnitudes
and their chain-rule consumers remain unsupported. `apply_direction` consumes
admitted UV derivatives, with explicit pcurve/spatial parameter correspondence.
The complete circle, cubic and projective fixtures supply both consumers.
Zero vectors, rank-deficient surfaces, invalid UV domains and unavailable field
joins remain distinct failures. See the [finite acceptance record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-surface-differentials/README.md).
These queries do not complete singular germs, trim arrangements or curved-solid
Booleans. That increment retained the then-current native archive version 14.

Extrusion-face measurement is exact for line profiles, circles swept normal to
their plane, and complete rectangular trims of planar rational Bézier/NURBS
profiles with certified transverse-monotone positive-weight controls. Other
variable-speed profile areas remain explicit unsupported measurements.
Affine-image rational Bézier/NURBS tensor faces with exact line boundaries may
also remain native inside a certified prism shell. A derived canonical plane
is used only as shell evidence; coplanarity without the complete affine
control-lattice proof is not accepted.

Analytic similarities certify `AᵀA = s²I`, `s > 0`, and transport lengths
separately from angular/profile parameters. Cylinder/cone axial pcurves require
straight native source support (including retained selected restrictions);
nonlinear axial images return `UnsupportedTransform`. Shared face charts may
require separate pcurve records. Plane and spline carriers retain their affine
domain. General nonuniform analytic promotion remains open. See the
[metric/chart contract](ARCHITECTURE.md#analytic-similarity-transport).

## Standard builders and solid queries

`Model::bounds` encloses all canonical vertices, complete spatial curves,
and faces in the revision, including sheet faces. Finite trims on planes,
cylinders, cones and extrusions attain Cartesian extrema on their boundary.
Faces on other supported carriers use a conservative full-support enclosure.
A Bézier or NURBS control hull can extend beyond the face. Unused surface
definitions do not enlarge the result. Empty contributing geometry returns
`Ok(None)`. Strict coordinate comparison failures propagate and may be retried.

[Tensor graph admission](../../../docs/research/rustdoc-audit.part-6.md#tensor-graph-shell-storage-31-december-2026)
checks reservations for face IDs, holes, caps, section overlaps,
normalized intervals and interior witness vertices. A refusal stops
the build with numeric exhaustion. Native validation wraps the build
error. Retry from the original archive. This check covers the proof
buffers only. Nested geometry and arithmetic have separate costs.

[Tensor graph integrals](../../../docs/research/rustdoc-audit.md#tensor-graph-integrals-22-december-2026)
check the frame coefficient copies, powers, polynomial compositions and
angular moments used by the oriented boundary integrals. An undecided
basis length or arc sweep propagates. A missing sweep representation
can leave measurement unavailable. Height classification keeps the first
preimage and completes the remaining intersection checks. These guarantees
exclude allocations internal to scalar, solver and curve operations.

[Tensor cap measurement](../../../docs/research/rustdoc-audit.md#tensor-cap-measurement-22-december-2026)
uses closed outer and hole paths. A missing area formula or unsupported
loop conversion can leave another exact integral available. Invalid seams,
refused storage and denied planar work stop the query. The graph trim rows,
loop lists and cap segment tables use fallible reservations. Scalar arithmetic
and polynomial integration have separate storage requirements.

[Planar rims](../../../docs/research/rustdoc-audit.md#tensor-graphs-with-planar-rims-15-december-2026) can enclose a solid between a plane
and a graph even when every vertex lies on the plane. The graph
must have positive height over the profile interior. A section
on the boundary may span multiple closed overlaps when their
parameter intervals tile the whole section. Native straight edges
can follow degree-elevated Bézier and multi-span NURBS iso-curves
with certified affine speed and constant weights. Collinearity
and endpoint agreement alone do not certify the correspondence.

A biquadratic graph with all boundary heights equal to one reaches height
five at its center. Its intersection with the block above the rim at
z ∈ [2,3] returns the entire block. The whole-sheet fixture checks a sphere
with no edges and a separate unused surface across native replay.

| Builder | Native topology | Exact face area | Exact volume | Exact point classification | Supported transform / persistence |
| --- | --- | --- | --- | --- | --- |
| `cuboid` | Shared line edges / planes | Yes | Yes | Yes | Affine / exact |
| `extrude` / `extrude_region(s)` | Line prisms, holes, components | Yes | Yes | Yes | Affine / exact |
| `extrude_with_voids` | Nested inward line-prism shells | Yes | Yes | Yes | Affine / exact |
| `extrude_contour(_regions)` | Native line/arc caps and plane/cylinder sides | Yes | Yes | Yes | Family-preserving / exact |
| `extrude_curve_region` | Normalized `CurveRegion2` material components and holes, retaining native line/arc images and the original component proof; empty material gives empty bodies | Exact for native line/normal-circle sides; persistent fallback families retain their measurement restrictions | Exact certified component area × height when represented; otherwise explicit unsupported query | Exact height interval and retained material-region test | Family-preserving / exact |
| `extrude_path(_region(s))` | Native `CurvePath2` caps and one exact side per persistent path curve (native lines/circles specialize to planes/cylinders); through-holes share one genus shell | Exact for line, normal-circle, and certified transverse-monotone planar rational Bézier/NURBS sides; other variable-speed sides unsupported | Exact Hypercurve outer-minus-hole area × height when represented; otherwise explicit unsupported query | Exact height interval and `CurvePath2` material-region test | Family-preserving / exact |
| `cylinder` | Circular caps and one cylinder carrier | Yes | `pi*r²*h` | Analytic | Certified similarity / exact |
| `sphere` | One boundaryless closed-surface face | `4*pi*r²` | `4*pi*r³/3` | Analytic radial test | Certified similarity / exact |
| `sphere_with_voids` | Complete outer and inward spherical faces | Yes | Exact sphere subtraction | Analytic radial test | Certified similarity / exact |
| `cone_frustum` | Circular caps and one cone carrier | Yes | Truncated-cone formula | Analytic | Certified similarity / exact |
| `torus` | 4×4 periodic native-circle grid | Yes | `2*pi²*R*r²` | Analytic implicit test | Certified similarity / exact |
| Authored tensor-graph solids (`ModelBuilder`) | Positive-weight rational Bézier top faces on one tensor, one planar base (holes allowed; points over a hole are outside), planar walls parallel to the base's inward normal, and optional planar caps (holes allowed) parallel to the base strictly above it (every top faces along the inward normal, so their regions tile the base); admitted when the top is certified a graph strictly above the base (exact positivity of its height polynomial on the unit square, by Bernstein coefficients or an empty complete zero set, and a certified injective base projection), or (with or without caps) when the projection is certified injective and the top is certified above the base over the base profile only (every complete plane/tensor section runs along the profile boundary or never meets it and lies outside, and an interior profile point has positive height) | Not claimed | Exact for polynomial tops whose face is trimmed by UV segments: `|det(u, v, d)|` times the exact Green's-theorem boundary integral of `c |d(a, b)/d(u, v)|`; capped graphs add each cap's height times its exact cap-frame area (holes subtracted) carried to base coordinates by the exact frame Jacobian; circular trims (polynomial branches of circles under similarity views, with certified endpoints) integrate exactly through native arc views, both for cap areas and for the tensor Green integral, and caps bounded by affine images of such arcs (elliptical trims under one exact affine view) measure in the source chart scaled by |det|; polynomial-graph trims (c y + G(x) = 0 or c x + G(y) = 0 with constant c) under exact affine views integrate as polynomials in their source graph parameter, for both the tensor Green integral and exact cap Green sums (a trigonometric polynomial in the arc angle, from the exact directed sweep and endpoint cosines and sines); rational tops, other curved trims and caps without an exact area are typed | Exact: base-profile location, then the height against 0 and against the cap height strictly inside a cap region or the graph at the selected preimage outside every cap; on a cap boundary only a comparison that agrees with every adjacent top is decided, except that inside the profile a point on exactly one cap's boundary between that cap and the graph lies on the joining wall (radical seam points through polynomial-branch cap boundaries are typed) | Affine (certificate frame and top transformed) / exact cold replay; Booleans whose results stay tensor-graph solids (for example intersection and difference with a cuboid cutting the top along an iso section and the walls along lines that end on their Bézier edges, or intersection with a slab whose plane cuts the top in curved arcs, leaving planar caps, and union and difference with a block piercing the top, leaving a raised cap with step walls or a pocket floor, also when the block's frames are stretched nonuniformly or mirrored so plane pcurves carry non-similarity affine maps, and intersection, difference and union with a block sharing the base and every wall: coincident walls trace each other's curved edges, wall traces along the tensor boundary are recognized as boundary, and repeated traces are proved and dropped, keeping the authored native edge form so it stitches to the operand edge it repeats; a shared-wall block whose top cuts the tensor in curved arcs ending on the walls also intersects and unites exactly, its selected wall contacts certified in the mapped section's source chart, and one cutting a closed section inside the top leaves a holed cap or a holed tensor face) are exact, including chains that reuse a Boolean result (also after cold replay) as the next operand; other result shells remain typed |
| `revolve` / `revolve_region` | Four periodic cells per off-axis polygon edge; inward cavity shells | Exact line-profile integral | Exact first-moment theorem with hole subtraction | Exact radial/profile test | Certified similarity / exact |
| `revolve_contour` / `revolve_contour_region` | Four periodic cells per native line/arc profile segment; inward line/arc cavity shells | Exact line/circular-arc profile integral | Exact contour x-first-moment theorem with hole subtraction | Exact radial/line-arc profile test | Certified similarity / exact |
| `revolve_path` / `revolve_path_region` | Four periodic cells per exact `CurvePath2` carrier; retained Bézier/B-spline/NURBS and supported procedural meridians with selected latitudes, exact clamped knot-span partition of single periodic spline carriers, and curved cavity shells | Line/arc and certified monotone rational line-image faces exact; general curved spline faces explicitly unsupported | Exact when the radial first moment is available, including polynomial-equivalent, rational-quadratic, exact degree-elevated conic, arbitrary-degree at-most-quadratic-weight and nonuniform rational line-image cases. [Tested higher-degree examples](#full-turn-profile-admission) include cubic, quartic and split degree-nine weights. Other integrals can return `UnsupportedMeasurement` | Exact radial/curved-path test | Certified similarity / exact |
| `revolve_curve_region` | Unified region winding/holes; one solid per material component; canonical empty stays empty; native line/arc fast path and retained procedural/selected profiles | Existing per-family measurements only | Existing moments when available; unsupported integrals do not prevent solid admission | Exact radial/profile classification including cavities | Certified similarity / exact |
| `sweep` / `sweep_region` | Exact affine image of a polygonal linear-path sweep | Yes | Exact determinant-scaled prism volume | Exact inverse-frame profile test | Affine / exact |
| `sweep_curve` / `sweep_curve_region` | Fixed-frame polygon/holes and positive-weight rational Bézier path; regular positive progress retains tensor sides. Strictly increasing straight images also admit isolated stationary parameters through planes, canonical lines and authored rational pcurve correspondences | Caps for tensor sides; all planar faces for the stationary straight-image path | Exact material-region area × signed plane progress | Existing affine/regular inversion, or canonical prism membership for straight images; original pcurve inverse remains selected when needed | Affine / exact |
| `sweep_moving_frame` / `sweep_moving_frame_region` | Explicit shared-weight rational Bézier origin/axis frame / native tensor sides and inner cap wires; constant axes also use the straight-image certificate | Caps for tensor sides; all planar faces for the stationary straight-image path | Exact material-region area × signed plane progress × integrated frame-area law | Exact moving inverse-frame profile test or canonical prism membership | Affine / exact |
| `loft` | Two or more corresponding sections; each span positive homothetic or exact convex interpolation / planar or bilinear tensor sides with explicit C⁰ rings | Homothetic sides only | Exact piecewise-integrated quadratic section area | Exact span/section test | Affine / exact |
| `planar_face` | One exact `CurvePath2` outer loop plus disjoint holes in an authored plane, including supported selected procedural/source-restriction endpoints / open shell | Exact Hypercurve signed region area × plane-frame Jacobian when represented; otherwise explicit unsupported query | N/A | N/A | Affine / exact |
| `extrusion_patch` | One finite rectangular exact extrusion face, including selected profile domains with retained connector origins and authored sweep bounds / open shell | Line, normal-circle, and transverse-monotone planar rational Bézier/NURBS profiles exact; other variable-speed profiles unsupported | N/A | N/A | Family-preserving / exact |
| `revolution_patch` | One sub-period, completely axis-clear rectangular revolution face / open shell, including supported selected meridian endpoints | Line, circular-arc, and certified monotone rational Bézier/NURBS line-image profiles exact; other curved spline profiles unsupported | N/A | N/A | Certified similarity / exact |
| `rational_bezier_patch` | One trimmed exact tensor patch / open shell | Exact for a constant-weight affine Bernstein lattice under any validated trim, or the complete affine image under separable positive weights; general curved patches unsupported | N/A | N/A | Affine / exact |
| `nurbs_patch` | One trimmed exact tensor patch / open shell | Exact for a constant-weight affine Greville lattice under any validated trim, or the complete native-domain affine image under separable positive weights; general curved patches unsupported | N/A | N/A | Affine / exact |
| `tensor_patch_shell` | Multiple exact rational Bézier/NURBS patches; projectively identical boundaries identity-stitched | Per-face exact for the same affine tensor families | N/A | N/A | Affine / exact |

Retained path boundaries use Hypercurve's source-bound `Curve2::native_image`
view for complete oriented native geometry. Its line/arc path preserves the
`native_segment` traversal proof; selected Bezier spans use exact subcurve
substitution when their endpoints have proved scalar views. Source ranges require
range and traversal evidence; source fitting or endpoint sampling is insufficient.
BREP then validates the complete path and uses the native image's parameter chart.
The [retained-profile evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-native-boundary-images/README.md)
covers the mixed parabola/chord profile, reversal, affine maps, holes/components,
planar faces, cold replay and further native cuts/restoration. The live extrusion
retains its original region. Native geometry replay does not persist the full
authoring boundary graph. The selected parabola difference/XOR and affine
fixtures now have exact areas, native extrusion, edits and repeated slab
composition; see the [selected-profile record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/README.md).
The original nonlinear parallel cap now extrudes and replays with its full
procedural arch and quadratic closing segments. Authored paths and planar faces
share admission; holes/components, represented edge splits, nonuniform reflected
affine maps, exact near-boundary queries, empty identities and repeated supported
same-profile slab cuts consume the result. General selected-field integrals
remain unsupported. The
[spline exchange increment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-spline-exchange/README.md)
adds exact clamped rational B-spline edge and linear-extrusion STEP exchange for
the admitted profiles. Independent authored records retain weights, knots,
interior trims, nonunit source charts and units. Imported solids validate, replay
and continue through the same supported global-z cuts/restoration. Native point
location supports oblique transverse charts; it does not alone admit general
oblique solid modeling. Whole-edge proofs remain mandatory. General spline
surfaces, arbitrary wall pcurves and ambiguous or unrepresented trims are open.

The [measurement admission increment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-measurement-admission/README.md)
admits native rational prisms with no represented area integral. Complete planar
topology and winding prove orientation; paired caps and transverse translation
prove shell orientation. Positive material uses a simple outer loop and strictly
contained, disjoint holes. Degree-five Bezier/NURBS profiles cover reversal,
holes/components, affine images, split/replay, empty identities and repeated
same-profile slab cuts. An independent STEP fixture covers both source directions
and metre/mm units. The path extrusion front doors and `planar_face` consume the
same orientation proof; explicit outside-hole inputs still fail. Volume and unavailable cap-area queries stay explicitly
unsupported. Metric-evaluation errors still propagate; general certified
integration, deferred metric computation and selected non-native spatial
boundaries remain open. No stored trusted orientation or fabricated volume
replaces cold validation.

Full cones remain absent until the apex singularity has a topological
representation rather than degenerate tolerance sewing.

[Curved sweep admission](../../../docs/research/rustdoc-audit.md#sweep-trims-and-orientation-15-december-2026) recovers the selected
spatial connector interval and the corresponding wall interval
independently. Each chain must tile its own range without gaps or
overlap. A restricted trajectory drives the progress proof, volume
and point queries. Positive progress from the reversed base and
positive section area establish orientation even for sheared walls.
Grouped walls still need a common longitudinal chart interval.

[Clipped sweep replay](ARCHITECTURE.md#clipped-sweep-replay) covers the
quadratic trajectory `x = t²`, `z = (t + t²)/2` cut to `1/4 ≤ z ≤ 3/4`.
At half height the left wall of the unit square lies at `(3 − √5)/2`.
Both walls and points `10⁻²⁴` to either side classify after native replay
and reflection. Exact reduction can still decline on other expressions.

[Common translation sweeps](ARCHITECTURE.md#common-translation-sweeps)
support regularized interval Booleans when the wall trims have linear
pcurves and both solids prove the same fixed polygonal section and motion
in one strictly advancing chart. The
[reunion tests](../tests/monotone_sweeps.rs) cover the quadratic sweep
above and its affine-height counterpart, including both operand orders.
They also exercise a through-hole, positive gaps, touching caps and
overlapping trims after replay. General intersections between curved
walls remain outside this reduction.

One full circular arc can bound a disk in either direction. The contour
and path builders support extrusion, including circular through-holes,
and revolution at strictly positive radius. One closed meridian supplies
four quarter-turn faces. A profile touching the axis still fails. Batch
extrusions validate each outer loop and its holes independently. Solids
follow input order and may overlap across tuples.

Moving-frame curved sweeps are supported through explicitly authored
`RationalBezierSweepFrame` data. Origin and both axes share one positive
rational Bézier weight vector; complete Bernstein identities must prove
parallel section planes and affine strictly positive plane progress; non-affine
monotone progress is admitted only with constant axes. A
nonuniform rational frame must preserve oriented section area exactly; a
frame with equal weights may have a varying strictly positive polynomial
area law. Its exact integral uses the mean of the Bernstein coefficients.
Negative interior controls require an exact discriminant or Sturm proof.
The Sturm work and coefficient growth lie outside the solver's refinement
and promotion counters. This admits exact authored
shear and taper while rejecting folds, uncertified rational area change,
inferred Frenet transport, and sampled frame decisions.
`sweep_curve` and `sweep_curve_region` remain the simpler fixed-frame special
case. Their plane progress `h = N/W` may be non-affine when `N'W - NW'` is
proven positive on the closed domain: by nonnegative degree `2d - 1` Bernstein
coefficients with positive ends, or else by an exact Sturm count with no root.
Classification then locates a point's section by the path's unique exact
plane contact. Straight images additionally admit isolated stationary
parameters, including `z = t²` and interior zeros: nonnegative progress
derivative and distinct endpoints prove strict increase. Regular planes and
canonical spatial lines carry their image; two shared rational pcurves retain
the authored progress and selected inverse through coordinate correspondences.
Backtracking, lateral stationary paths and varying-frame stationary paths keep
`NonMonotoneSweepPath`. Region holes are exact inner cap wires joined by reversed material-side
tensor or planar walls in one genus shell, not detached voids.
The [R21 record](../PERFORMANCE.md#r21-stationary-straight-sweep-images-2026-11-04)
separates native/WASM completion, replay and triangulation from the still
unbounded Sturm/coefficient work. It does not complete general guided sweeps.
Multi-section lofts expose
identity-shared C⁰ section rings and make no stronger continuity claim.
Non-homothetic spans are accepted only when the corresponding endpoint
polygons and their complete linear interpolation pass the exact
strict-convexity certificate. A negative mixed turn coefficient can pass
when both endpoints are positive and the discriminant is negative.
An interior double root still fails. The [construction regressions](../../../docs/research/rustdoc-audit.md#hyperbrep-construction-16-december-2026)
include thin positive sections, exact collapse and folds.

The reversed lower cap and positive integrated section area fix
the sign convention for [loft admission](../../../docs/research/rustdoc-audit.md#loft-shell-orientation-15-december-2026). The signed
frame determinant must be positive. An arbitrary diagonal through
a bilinear wall can give the wrong sign. A reflection transports
the boundary winding together with the geometry. Volume then uses
the magnitude of the transported determinant.

## Intersections

### Tensor section storage

For line and implicit sections of positive-weight rational Bézier
patches, the homogeneous displacement is X−pW. The two planes
through a line give separate equations. Their isolated common
zeros need a finite line parameter and a contact classification.
A carrier equation can have both isolated zeros and branches.
For example, the unit sphere centered at (0,0,1) meets z=x²+y²
at the origin and on the circle z=1. A tensor-image curve on a
double cone still needs clipping to the native nappe.

A [refused local reservation](../../../docs/research/rustdoc-audit.md#tensor-section-storage-22-december-2026)
for a projection copy, axis cut, branch list, isolated point or
contact buffer returns numeric exhaustion before publication.
Solver, scalar and shared carrier storage have separate limits.

When a planar report supplies candidate contacts, a resource
failure on any span takes precedence. An explicit undefined
predicate also prevents switching projection. A shared component
alone can permit a different projection. A complete path report
containing a parameter interval paired with one point counts as a
contact between curved revolution boundaries.

### Pair outcomes

[Spatial contact classification](../../../docs/research/rustdoc-audit.md#spatial-contact-derivatives-15-december-2026)
uses the original supporting equation. At a smooth turn of an implicit
UV branch, a regular local tangent can classify a tensor-image cut even
when the retained graph parameter has no finite velocity. For the two
cylinders x² + y² = 1 and y² + z² = 2, x = 0 cuts both loops simply.
The planes y = ±1 and z = ±1 touch them at repeated roots. A singular
branch or collapsed image still needs separate evidence.

A planar image needs a certified similarity between the two plane
frames to transform its source. A solver refusal during that operation
preserves the underlying Hypercurve blocker in `GeometryError::PlanarCurve`.

| Pair | Exact outcomes |
| --- | --- |
| Finite line / plane | None, point, contained |
| Finite line / finite line (curve/curve) | `Curve3::intersect_curve`: crossing point, none for skew or parallel offset lines, collinear coincident range in both charts, or a single touching point |
| Finite line / positive-weight rational Bézier or NURBS (curve/curve, either order) | Complete isolated incidences: the curve's affine image in the line's normal plane is located at the origin by Hypercurve, and the line parameter is read from a second affine image at the same selected curve parameter. Curves lying along the line and other family pairs fail typed |
| Coplanar lines, positive-weight rational Bézier or NURBS curves and planar images (curve/curve) | Both curves are projected exactly into a common plane frame (a planar image's own frame, or three noncollinear controls); Hypercurve's complete planar intersection returns points with selected parameters on both curves, coincident ranges in both charts, or mixed components. Planar images whose frames differ by a non-similarity, collapsed-span components and noncoplanar non-line pairs fail typed |
| Finite line / planar image across its plane (curve/curve) | The line's single plane crossing is located exactly on the planar source; none when it misses |
| Finite line / circular or elliptic arc (curve/curve, either order) | A coplanar line solves one exact quadratic in its parameter; a line crossing the arc's plane meets it at most at its crossing. Arc parameters, including seam visits, come from the arc's exact point location (for example π/6 and 5π/6 exactly) |
| Circular or elliptic arc / positive-weight rational Bézier or NURBS (curve/curve, either order) | A coplanar curve's contacts are the complete roots of the exact Bernstein numerator ry^2 a^2 + rx^2 b^2 - rx^2 ry^2 W^2 (per NURBS span); otherwise its complete plane contacts are checked on the arc. Arc angles need scalar contact points: a selected coplanar contact is certified as an exact radical parameter among the numerator's exact root candidates (zero and rational roots, quadratic radicals, decided cube-root and Cardano forms, quartic radicals) by exact comparison, undecided candidates certifying nothing, and its arc angle is located without re-deciding membership in the conic it provably lies on; other selected contacts, and curves lying along the conic, fail typed |
| Circular or elliptic arc pairs other than two circles (curve/curve) | The first conic is covered exactly by four rational quadratic quarter spans (weights 1, 1, 2) and each span uses the conic/rational route; contacts are located on the first arc from scalar points and quarter joints are merged exactly. Closed arcs report both seam visits. Quartic-root contacts with radical forms (shifted biquadratic or rational Ferrari resolvent) are certified exactly; other contacts without scalar points and coincident conics fail typed |
| Circular arc / circular arc (curve/curve) | Common points lie on the radical line (coplanar circles) or on the intersection line of the planes; that line meets the first circle in an exact quadratic and candidates are kept only on the second. Both arc parameters, including seam visits, are exact. Arcs of one circle return exact coincident ranges in both charts (boundaries at either arc's endpoints, intervals tested at exact midpoints, ranges paired by equal angular length) and touching points |
| Tensor-image curve / tensor-image curve on the same exact tensor (curve/curve) | Hypercurve's complete planar intersection of the UV sources, mapped through both source charts: points with selected parameters, coincident ranges and components. Curves on different tensors, and reflected (exchanged-chart) sources against unmapped ones, fail typed |
| Noncoplanar positive-weight rational Bézier or NURBS pairs (curve/curve) | Complete isolated incidences: an exact linear projection keeping both charts gives every candidate pair through Hypercurve, and exact spatial coincidence keeps only true incidences. Projections where the images collapse, share a component or overlap are replaced by another direction; persistent overlaps fail typed |
| Planar image / noncoplanar positive-weight rational Bézier or NURBS (curve/curve, either order) | The rational curve's complete plane contacts are matched on the planar source through one exact planar intersection of the source with the curve's plane-frame projection, taking the contacts whose curve parameter equals each plane contact; selected crossings need no scalar view. When that planar intersection has overlaps or components, point location is used and selected crossings fail typed |
| Positive-weight rational Bézier / plane | Complete finite isolated contacts with retained selected parameters and original-source point images; none or contained |
| Finite positive-weight NURBS / plane | Authored-knot contacts, maximal coincident ranges, mixed components, none or contained; shared joints deduplicated without merging distinct visits |
| Planar image / plane | Owner-supported complete finite point/range contacts after bounds prove the consumed source interval; selected points retain the original planar authority and spatial frame |
| Circular or elliptic arc / plane | None, simple/tangent points with represented seam parameters, contained |
| Circular arc / sphere | None, simple/tangent points with represented seam parameters, contained |
| Transverse circular arc / cylinder | None, simple/tangent points with represented seam parameters, contained |
| Transverse circular arc / cone | Upper-nappe none, simple/tangent points with represented seam parameters, contained |
| Transverse circular arc / torus | Both radial sections, simple or repeated contacts and containment. At either extreme height the radial factors coincide. All isolated contacts there are repeated, including both visits at a full-turn seam |
| Plane / plane | None, coincident, unbounded line |
| Finite line / sphere | None, tangent/simple points |
| Finite line / cylinder | None, tangent/simple points |
| Finite line / cone | None, tangent/simple points, generator overlap; lower nappe rejected |
| Finite line / positive-weight rational Bézier tensor | Complete isolated contacts: two plane pullbacks through the line are decomposed on the unit square and their branches intersected; each line parameter is a source-bound rational form at the selected UV point. Tangency is the exact vanishing of the pullback Jacobian `W^2 (n1 x n2)·(S_u x S_v)`. Independent plane pairs are retried only on polynomial-topology blockers. Lines in a tensor's plane (coincident ranges) and remaining vertical/repeated components fail typed |
| Finite line / ring torus | Complete simple/repeated isolated contacts from the homogeneous quartic; irrational roots stay selected parameters with original-line point images; never contained |
| Positive-weight rational Bézier or NURBS / sphere, cylinder or ring torus | Complete isolated contacts from the exact Bernstein numerator of the homogenized carrier equation, with selected parameters, original-source point images and first-derivative classification; authored NURBS knot parameters; none, contained, or contained spans as maximal ranges |
| Positive-weight rational Bézier or NURBS / cone | The same double-cone numerator with roots on the opposite nappe rejected; contained spans with nonnegative axial Bernstein coefficients are contained, nonpositive spans keep only apex `Boundary` contacts, and spans crossing the apex fail with a typed unsupported relation |
| Plane / sphere | None, tangent point, full circle; authored-axis transverse circles retain exact pcurves on both carriers |
| Sphere / sphere | None, coincident, tangent point, full circle |
| Plane / cylinder | Perpendicular circle; oblique ellipse; axial-parallel none, tangent line, or two lines, with exact native affine axial correspondence and authored-periodic trim transfer |
| Plane / cone | Transverse lower none, apex point, or upper circle; axis-containing two lower-bounded upper-nappe generator rays with exact affine pcurves on both operands |
| Plane / torus | Axis-transverse none, tangent circle, or two latitude circles; axis-containing two meridian circles; parallel-to-axis outer point tangency or strict separation |
| Line, positive-weight rational Bézier or NURBS / extrusion of a line, rational Bézier or NURBS profile | Projection along the extrusion direction preserves both charts; Hypercurve's complete planar incidence returns simple/repeated contacts with selected parameters, maximal coincident ranges, mixed components, none or contained. Curves parallel to the direction are contained or disjoint. Spline contacts classify both sides of authored joints; an undecidable tangent cross sign or a profile parallel to the direction fails typed |
| Line, positive-weight rational Bézier or NURBS / full revolution of a line, rational Bézier or NURBS profile | The exact quotient map to (squared axis distance, height) doubles span degree without changing either chart; Hypercurve's complete planar incidence returns simple/repeated contacts with selected parameters, coincident ranges, none or contained, for profiles on either side of or crossing the axis. Latitude-circle curve spans are contained or disjoint; latitude-circle profile spans and undecidable tangent cross signs fail typed |
| Sphere, cylinder, cone or ring torus / positive-weight rational Bézier tensor | Complete UV decomposition of the pulled-back homogeneous carrier equation on the unit square: none, isolated points, retained branches as tensor-image curves with the UV pcurve and defining exponent, mixed components, or tensor containment. Pullback components of constant u, which the topology's projection reports as vertical, are decomposed in the exchanged UV chart and reflected back exactly. Requires an injective coordinate-plane projection certificate for the tensor; cone hulls strictly below the apex miss, hulls crossing the apex plane fail typed. Angular pcurves on the analytic carrier are typed unavailable, not fitted |
| Tensor-image curve / plane, sphere, cylinder, cone or ring torus | The surface equation pulled back through the curve's tensor is decomposed on the unit square; Hypercurve intersects the UV source with every branch and locates isolated points, returning simple/repeated contacts with selected parameters in the curve's chart, coincident ranges, none or contained. Cone roots on the opposite nappe are rejected. Vertical pullback components are decomposed in the exchanged chart, but Hypercurve's curve/curve intersection does not yet accept the resulting mapped branches, so such cuts, repeated/boundary components, uncertified tangencies and apex-crossing contained tensors fail typed |
| Unit-square zero sets with vertical line components (tensor sections, tensor-image contacts, tensor-image point location, line/tensor contacts) | Tried first for every vertical component, falling back to the swapped-chart decomposition: Hypersolve's exact axis-content extraction splits the pullback into a pure-`u` factor, pure-`v` factor and primitive remainder. Pure-`u` components become exact chords `u = r` over its roots in [0, 1]; the others decompose natively. Branches of different parts are split at their exact Hypercurve crossings and isolated points on another part are dropped. Pure-`u` roots without a scalar view (for example u = cbrt(1/4)) and crossings Hypercurve cannot decide fail typed |
| Plane / extrusion surface | Transverse native line/rational Bézier/NURBS curve; parallel none or lifted profile-contact lines |
| Plane / revolution surface | A plane normal to the axis can miss, contain the revolution or meet it in an axis point, charted circles or both. Shared NURBS knots retain their authored parameter |
| Ring torus / sphere centered on its axis | Zero, one tangent or two latitude circles for any sphere pole direction. Matching or mirrored frames give both pcurves |
| Coaxial revolution / revolution surface | Line/rational Bézier/NURBS meridians in certified positive-radius axial half-planes reduce to exact Hypercurve contacts; represented contacts lift to latitude circles, equal or reversed complete meridians are coincident, and equal/mirrored angular frames retain both native pcurves |
| Parallel cylinder / cylinder | None, coincident, tangent line, or two axial lines |
| Nonparallel cylinder / cylinder; cylinder / off-axis sphere; cylinder / off-axis or tilted ring torus | The common points lie in an exactly bounded cylinder height range, covered by an exact atlas of ten rational quadratic tensor patches (rational seam points and weights from half-angle tangents 0, ±5/12, ±3/4, ±4/3, ±12/5, ∞); each patch is sectioned completely. The result is the complete set of exact tensor-image pieces and isolated points, with no operand pcurves claimed and with pieces meeting at atlas seams that are not physical vertices. The pieces depend on which cylinder is charted. Beyond the ordinary dyadic height trials, sphere and torus sections bound rows around the projected center. Transverse cylinders bound the squared reach using the axis cross product. The large-height sphere fixtures cover separation and seam tangency |
| Ring torus / off-axis sphere; ring torus / non-coaxial cone | The torus is the tensor product of two rational circles; sixteen rational biquadratic patches from the coarse exact atlas (half-angle tangents 0, ±4/3, ∞) are sectioned completely after exact box pruning against bounded carriers. Exact tensor-image pieces with no operand pcurves, as for the cylinder atlas; cone patches crossing the apex plane fail typed. The next row covers torus/torus pairs |
| Ring torus / ring torus | Coaxial pairs keep the meridian-circle route. Pairs in any relative position are the exact empty result when an exact certificate separates them: separated bounding balls (radius R + r), one ball outside the other's slab |n . (p - c)| <= r, or one ball inside the other's central hole of radius R - r. Other non-coaxial pairs (including parallel off-axis ones and touching bounds) are sectioned through the coarse torus atlas against the other torus's exact equation: complete exact pieces. Seam points are merged only between patches whose closed images can meet (shared edge or corner, from the atlas's arc adjacency) and only at the corresponding UV boundaries; distinct selected points are first separated along a generic direction. Measured release envelope: about 1.7 s for the off-axis equal (3, 1) pair (formerly about 150 s) and a few seconds for the other witnessed overlapping pairs |
| Cone / off-axis sphere | Common points have axial distance at most an exact rational bound; ten rational patches, quadratic along the fine exact arcs and linear in axial distance from the apex, are sectioned completely. Exact tensor-image pieces with no operand pcurves; a sphere through the apex is refused typed because the atlas apex row collapses, and a sphere wholly below the apex plane is a complete empty result |
| Coaxial cylinder / cone | One exact circle; authored-frame-aligned carriers retain cylinder height and cone slant pcurves |
| Coaxial sphere / cylinder | None, tangent circle, or two circles; authored-frame-aligned circles retain both exact pcurves |
| Coaxial sphere / cone | None, isolated apex point, one tangent/secant circle, or two circles; authored-frame-aligned circles retain sphere latitude and cone slant pcurves |
| Plane / linear-extrusion rational Bézier tensor patch | None, one native rational Bézier iso-curve or containment of the whole translated patch |
| Plane / degree-1-v linear-extrusion NURBS tensor patch | None, one native NURBS iso-curve or containment of the whole translated patch |
| Plane / one-axis-linear rational Bézier translation tensor | Native rational Bézier graphs with exact parameter correspondence. Clipping can also yield isolated contacts |
| Plane / degree-1 translation-axis NURBS tensor | Native NURBS graphs with exact parameter correspondence. Clipping can also yield isolated contacts |
| Plane / positive-weight `2×2` rational Bézier tensor | Empty, isolated corner points, boundary or factorized iso-lines, bounded rational-quartic branches separated at poles, a branch plus an isolated corner, or complete containment |
| Plane / positive-weight degree-one `2×2` NURBS tensor | The same bilinear outcomes, with every retained line or rational pcurve mapped exactly into the authored active knot domains |
| Plane / general positive-weight rational Bézier tensor | Complete UV decomposition of the plane pullback, including vertical components. Vertical chords u = r are published as the tensor's exact iso-curves with native iso-segment tensor pcurves and plane pcurves projected from their weighted controls. Branches of a polynomial in v alone (exactly certified constant) whose plane projection folds keep the branch (and its repeated-factor multiplicity) as tensor pcurve and tensor-image spatial curve, with the exact projected iso-curve as plane pcurve. For other branches, when the plane's own projection is certified injective on the unit square, sections are planar images with both exact pcurves; when it folds the tensor but a coordinate-plane projection certifies the tensor injective, sections are tensor images with the tensor pcurve retained and the plane pcurve unavailable (not fitted). Otherwise typed |
| Plane / single clamped positive-weight NURBS span after a native solver declines | Strictly one-sided control heights certify a miss. All-zero heights certify containment. Further decomposition requires a certified injective projection into the plane chart across the active rectangle and completion within the solver limits. Isolated points and branches retain their exact images. See the [single-span regressions](../../../docs/research/rustdoc-audit.part-6.md#single-span-nurbs-plane-sections-30-december-2026) |

The [bilinear regression cases](../../../docs/research/rustdoc-audit.md#hyperbrep-bilinear-plane-sections-16-december-2026)
include an isolated corner alongside a rational section on either patch
family. The mixed result retains the curve's native chart. Opposite
corners with the same spatial image contribute one isolated point.

For a [pole-free bilinear section](../../../docs/research/rustdoc-audit.md#hyperbrep-bilinear-graph-cuts-17-december-2026)
with mixed corner signs, the two affine edge equations determine the
closed interval in the free coordinate. The quadratic chart and quartic
spatial curve use the same unit parameter. A whole edge instead belongs
to the one-sided or factored cases. An irrational crossing can coexist
with that edge. Exact construction still requires decided scalar signs
and division. Archive admission and whole-image proof after replay are
separate checks.

[Repeated control expressions](../../../docs/research/rustdoc-audit.md#hyperreal-repeated-quotients-17-december-2026)
now pass both image checks on three unit-weight height nets with
`a = ∛2`, `⁵√2`, `⁷√2` or `π−2`. The fixtures cover cold replay and
replay after a nonsingular affine transform. Hyperreal's optional
comparison proof indexes up to 512 distinct arithmetic recipes. Indexing
and projection share 8,192 work charges. Larger or different expressions
can still leave a predicate undecided.

For a [translated profile](../../../docs/research/rustdoc-audit.part-6.md#translated-profile-sections-30-december-2026)
cut transversely to the rulings, the plane determines one ruling
fraction at each profile parameter. Clip its graph to the closed
knot rectangle. A miss requires both an empty interval list and
the absence of isolated contacts. Mixed signs among the control
heights alone cannot distinguish a near miss from tangency.
Clipping checks both ruling boundaries for
isolated points, including repeated roots and contacts at spline knots.
For `S(u,v) = (u,v,u + v − 2v²)` on the unit square the plane `z = 0`
selects the origin and the graph `u = 2v² − v` for `1/2 ≤ v ≤ 1`.
Restricting a retained interval still requires representable scalar cuts.
A folded trace can revisit a contact at another parameter. Only spatially
distinct isolated points accompany the traces.

The rational tensor surfaces `S(u,v)=(u,v,v)` and `S(u,v)=(u,v,v-1)` on
`[0,1]^2` now retain their complete horizontal boundary section with `z=0`.
The original boundary blocker fixture remains as a positive witness: both
pcurves, restriction/reversal, whole-image validation, native save/reload,
affine transport/revalidation and a further transverse plane contact complete.
Materialized retained pcurves use their directed parameter endpoints when
forming the affine spatial correspondence. This also fixes reversal of an
already admitted rational source restriction. Rational map definitions that
prove an exact similarity reuse Hypercurve line sections while retaining their
original guards, so the replayed section remains intersectable. The
[implementation record](IMPLEMENTATION_STATUS.json) links the shared solver
qualification. Repeated finite-fiber sources retain defining exponents.
R06 additionally admits rational vertical sections as selected exchanged native
charts. The original vertical tensor-section fixture now completes both
pcurves, whole-image validation, restriction/reversal, native save/reload,
affine transport/revalidation and a further transverse plane cut. A squared
vertical section also reconstructs its defining power in a fresh process.
Hypercurve owns chart pullback and the sufficient polynomial identity proof;
BRep retains its spatial/pcurve correspondence check. See the
[owner qualification](../../hypercurve/PERFORMANCE.md#r06-native-vertical-charts-2026-11-04).
General coefficient fields, complete mixed-chart intersections and trimmed
arrangements remain open.

`CurveSurfacePoint` exposes `Parameter`, `GeometricPoint3` and
`CurveSurfaceContactKind::{Simple, Repeated, Boundary}`. The first two kinds
classify the first derivative of the contact equation, including both sides
of native spline joints; a repeated odd root can still cross. They are not
integer multiplicities or a global smoothness guarantee. `Boundary` denotes
a singleton clipped from coincident support, such as an upper-cone apex.
`Overlap` uses `ParameterRange`; `Components` exposes normalized isolated
contacts and closed ranges, whose endpoints belong to the ranges. Missing
root, derivative, finite-range or transport evidence returns a typed error;
partial contact sets are not successful complete intersections. The
[contact admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-retained-plane-contacts/README.md)
records exact replay, downstream split/solid use and the deliberate API break.
Closed overlap endpoints must have usable original-source point images on the
plane. A planar spline's full-multiplicity joint with ambiguous one-sided images
retains the owner's `Boundary` blocker; interior contacts and finite subcurves
away from that joint still succeed. Explicit one-sided parameter and open-range
carriers remain separate work.

After containment, `Surface::planar_pcurve` and the shared retained mapping
materializer accept planar images whose source frame projects through a
certified Hypercurve similarity. They preserve the consumed source interval
and signed map to spatial parameters, including reversed and nonunit charts.
General non-similarity procedural projections retain the owner's typed
`InvalidSimilarityTransform` construction failure.

Transverse plane/extrusion intersections apply the exact affine projection
along the authored extrusion direction; named conics whose projection needs a
new normalized carrier remain unsupported. Parallel extrusion directions lift
supported exact profile/plane point contacts into unbounded lines and reject
two-dimensional overlaps explicitly. Their line origins and revolution latitude
coefficients still need represented scalar views; selected plane contacts alone
do not extend those surface-result carriers. Paired finite curves retain
their exact model-space `Curve3` plus an evaluable pcurve on each operand. The intersection
graph clips line and rational-Bézier extrusion sections and generator lines in
both trimmed parameter regions, retains Hypercurve's top-level source ranges,
and materializes the matching exact spatial subcurves. Parallel cuts
keep a separate displacement chart for every isolated profile visit.
Two visits can have identical spatial anchors or overlap along one
ruling. Clipping needs a represented profile parameter and an available
face region. A selected cut of a native line with a certified plane
projection can retain the current unit chart as a planar image. The
[generator tests](../../../docs/research/rustdoc-audit.md#hyperbrep-extrusion-generators-17-december-2026)
check repeated visits, nonunit displacement, spline knots and selected
cutter endpoints. NURBS extrusion
sections are decomposed at their exact knot spans into rational-Bézier pcurve
graphs; each local trim range maps affinely back to the authoritative NURBS
parameter interval. `boolean::intersect_faces` exposes this carrier-and-trim
operation directly for any two validated faces, including rational Bézier and
NURBS patches in open shells. It returns `None` only for certified broad-phase
or carrier disjointness; unsupported carrier pairs and supported relations with
their trim evidence remain explicit. Each `FacePairTrim::SurfaceCurveFragments`
entry retains a spatial `Curve3` with a shared parameter domain for its
available pcurves. A spherical circle clipped on a plane can lack a
sphere chart. Check `SurfaceIntersectionPcurve::is_available` separately
for each operand. Materializing an absent chart fails with
`UnsupportedIntersection`. A present chart can still lack a single
native representation.

On the sphere and paraboloid fixture, the isolated point accompanies
curves with just the tensor map in either operand order. A boundaryless
face can take the entire spatial interval. Clipping against a face region
requires usable carriers in that face's chart. On the unequal perpendicular
cylinders, both maps from the internal atlas to the authored charts are
absent. The spatial loops support further plane cuts, while face-pair
trimming treats the atlas result as unsupported.

Exact affine composition reconciles unit-domain rational Bézier fragments with
native-domain NURBS fragments.
Authored-axis transverse plane/revolution intersections instead solve the
exact finite profile/plane relation and orbit each isolated positive-radius
profile point into one spatial circle. The planar pcurve is its native exact
projection and the revolution pcurve is `(angle, constant-profile-parameter)`.
Repeated axis visits contribute one spatial point, possibly beside
circles. The point can retain a selected root without scalar coordinates.
A selected off-axis point without those coordinates still fails with
`UnrepresentablePoint`. The entire profile in the plane gives
`ContainedSurface` on the revolution operand. Partial intervals and
distinct profile visits to one positive radius remain unsupported.
For an axis point on a trimmed face with affine chart edges, any
profile visit in the outer wire's closed profile range suffices. The
cutting plane's trim must also contain the axis point. The carrier
retains a selected witness even when the point trim reports coordinates.

For a coplanar sweep bounded by meridians and latitudes, the planar
image is the union of sheets split at radial turns and chart levels.
This counts doubly covered material once. The
[face tests](../../../docs/research/rustdoc-audit.md#hyperbrep-revolution-trims-17-december-2026)
cover line, circle, rational Bézier and NURBS examples. The
[carrier relation](../../../docs/research/rustdoc-audit.md#hyperbrep-revolution-and-sphere-sections-16-december-2026)
alone cannot guarantee a trim. Constant-radius spans and unsupported
projections can leave `FacePairTrim::NotAvailable`. A required radial
cut without a scalar view can block subdivision with
`UnrepresentableParameter`.

For a rational span with squared radius `N/D`, an isolated turn can
have a high-degree equation even when its parameter is quadratic.
After direct reconstruction declines, common factors with `D` and
`N` can expose a linear or quadratic equation. A factor shared with
`N` can itself give an axis crossing. Each proposed scalar must match
the original selected root before transport into the profile chart.
On these newly admitted charts a projected meridian can use a proved
oriented segment image for planar union. The spatial edge keeps its
native parameterization. The [radial turn tests](../../../docs/research/rustdoc-audit.md#hyperbrep-radial-turns-21-december-2026)
cover an axis crossing and repeated sheets clipped by a perforated
plane, including weighted cubic profiles and reversed traversal.

A hole in the revolution chart excludes only the parameter pairs
inside its wire. A returning sheet can cover the same planar points.
The [folded chart tests](../../../docs/research/rustdoc-audit.md#folded-charts-and-region-pair-refusals-21-december-2026)
use a stepped outer wire and a single inner wire. They trace a line
through the remaining gap and check boundary contact when the cutter
exactly fills the opening. Read paired parameters on the reported
planar carriers in operand order.

The [two-hole test](../tests/face_charts/folds.rs) uses a folded radial
profile on explicitly assembled faces spanning one, one and a half,
or one and three-quarter turns. Both holes cross the positive x ray.
Only the overlap of their radial gaps survives, and an additional
angular visit can cover part or all of that overlap. This exercises
coplanar projection. The rectangular `revolution_patch` constructor
still requires a sweep strictly shorter than one turn.

The [coplanar sheet tests](../../../docs/research/rustdoc-audit.md#revolution-sheet-storage-22-december-2026)
check a profile with two recovered turns. Refused radial cut, side,
edge or projected curve storage fails the entire face query with
numeric exhaustion. When joining the sheets, a failed carrier or
candidate pair reservation retains the planar Boolean storage blocker.
A union of just the earlier sheets cannot stand in for the image.

Coaxial revolution/revolution intersections project each supported meridian
into a common exact `(radius, axial-height)` frame after proving every affine
control lies in one strictly positive radial half-plane. Hypercurve then owns
the complete line/rational-Bézier/NURBS contact calculation. Each contact with
two represented authored parameters lifts without fitting to a full spatial
latitude circle. Equal or reversed complete projected meridians publish
coincidence; partial overlaps, noncoaxial axes, profiles crossing the axis,
and incomplete contact evidence remain explicit unsupported relations.
Algebraic-only contact parameters return `UnrepresentableParameter` instead
of sampling. Equal radial frames retain `(angle, first-profile-parameter)` and
`(angle, second-profile-parameter)` pcurves; counteroriented axes use the exact
`tau-angle` map. A rotated radial frame still retains the exact spatial circle
but does not publish a discontinuous seam-crossing modulo-angle pcurve.
Authored-frame-aligned coaxial sphere/cylinder circles use constant-latitude
and constant-height pcurves directly. The graph clips them across the four
native cylinder patches and exactly coalesces adjacent common-support
fragments before partitioning the boundaryless sphere; both partitioned
operands retain certified volume and byte-identical persistence.
Coaxial sphere/cone intersections solve one exact quadratic in the cone's
native nonnegative slant parameter. Matching frames and frames that
preserve the zero ray while reversing the other two axes retain sphere
latitude and cone slant pcurves. A four-sector frustum can clip a circle
to four quarters. Joining for sphere partition requires a full turn
with one certified longitude law, including its sign and offset.
[Native replay](../../../docs/research/rustdoc-audit.md#hyperbrep-face-charts-16-december-2026)
checks the reversed frame in both operand orders. A sphere passing through the apex can
produce both an isolated apex point and a positive-radius circle.
`SurfaceSurfaceIntersection::Components` keeps the apex and either a
circle with its two charts or a spatial circle without them, depending
on the frame correspondence.
Coaxial cylinder/cone intersections use the same native cone coordinate
directly: the unique positive slant is
`cylinder_radius / sin(semi_angle)`. Matching authored frames retain the
cylinder height and cone slant pcurves on the common full circle. Bounded
cylinder and frustum faces clip that carrier into four exact quarter-circle
fragments; skew axes or offset center lines remain explicit unsupported
relations.
An axis-containing plane/ring-torus pair returns two native minor-radius
meridian circles. Their exact planar circular pcurves and constant-longitude
torus pcurves share the spatial curve domain. The graph clips an oblique
axial cutter across all four periodic torus latitude cells per circle and
partitions both torus and planar operands exactly. Parallel-to-axis planes
retain the exact outer point tangency at `major_radius + minor_radius` and are
certified disjoint when strictly farther away; interior offset and general
oblique torus sections remain explicit unsupported quartic cases. An
axis-containing cuboid cutter publishes either selected half-torus through
standard intersection or torus-minus-cutter difference. The closed
longitude-region certificate proves both meridian disks, exactly half of the
periodic longitude cells, complete latitude coverage, exact `pi²*R*r²`
volume, `2*pi²*R*r + 2*pi*r²` boundary area, halfspace-aware point
classification, operand reversal, rigid/reflection transforms, untrusted
replay, and exclusion from the whole-torus optimization profile.

For a positive-weight `2×2` rational Bézier tensor, the homogeneous plane
numerator is a scalar bilinear Bernstein polynomial. HyperBREP solves it as
`(u(v),v)` or `(u,v(u))` when one linear denominator has a certified strict
sign over the unit interval. Degree elevation yields an exact positive-weight
rational-quadratic pcurve. Homogeneous substitution carries every authored
surface weight into an exact rational-quartic spatial curve whose five controls
and weights are derived without fitting. A strict one-sided weighted
plane-value control hull proves disjointness; a complete zero hull is a
two-dimensional overlap and returns `ContainedSurface` naming the complete
bounded tensor operand. It is not conflated with equal complete carriers.
Face-pair enumeration retains this exact carrier relation, projects the
contained face's oriented exact boundary into plane parameters, and intersects
the resulting `CurveRegion2` with the bounded plane face. Full, partial,
and holed area overlaps retain `SurfaceRegion` evidence. If the common
area is empty, complete boundary intersection in the plane chart
distinguishes `PlanarBoundaryContact` from `NoContact`. The former
retains paired point parameters and positive-length overlap ranges.
This check also applies to coincident plane faces when both split-trace
lists are empty and the first interior witness is outside the other face.
Unavailable clipping and unresolved decisions remain explicit. Exact difference
proves complete contained-face coverage. Certified
straight images of represented contained boundaries transfer to deterministic
support-line partitions on the plane operand; a completely covered contained
operand needs no partition. A
sign-definite hull with zero controls exactly returns its one/multiple corner
points or boundary iso-lines. Mixed sections are clipped in UV through the
same exact tensor rectangle path used by translation graphs before the
retained graph is composed spatially. Therefore an off-domain denominator
pole cannot suppress a valid represented fragment. A retained denominator
pole partitions its graph axis together with exact contacts against solved
coordinates zero and one;
constant-sign cells inside the tensor rectangle become separate exact
rational-quadratic/rational-quartic branches. A common numerator/denominator
root factors exactly into one or two native iso-lines, including crossing
relations consumable by multi-curve face partitioning.
Degree-one `2×2` NURBS tensors use this same homogeneous carrier proof. Their
unit-domain solution pcurves are transformed exactly into the authored active
knot rectangle before publication; topology agreement normalizes those native
coordinates back to the homogeneous carrier and rejects any control forgery.

For a tensor iso-section, the two controls on the linear axis must have exactly
equal weights and one exact common control translation; every profile control
must have the same plane value. For a translation tensor linear in either
parameter axis, a transverse plane instead projects the native opposite-axis
profile along that translation and retains the surface pcurve as the exact
rational graph `(u(v), v)` or `(u, v(u))`. Positive weights and the
Bernstein/B-spline convex-hull property certify either that every graph control
lies in the bounded translation-axis domain or that the complete carrier is
outside it. Mixed graph hulls are clipped exactly against the tensor rectangle:
represented roots retain one or more exact fragments, while algebraic roots
that cannot enter `Real` remain explicit. Remaining unsupported work includes
oblique cone sections, non-axial torus quartics, inverse-pcurve partition and
stitching on partially clipped tensor operands, and the rest of the
analytic/spline pair matrix.

The direct `partition_contained_face_by_plane_region` operation proves the
complete Bézier or NURBS control net lies in the cutter's plane before
transferring any boundary. Opposite plane orientations and shifted chart
origins are valid. A parallel offset or a bowed tensor with a planar rim
returns `Ok(None)`. Straight cutter edges can partition along their full
supporting lines. An output face can therefore extend beyond the finite
cutter. The graph path reuses its existing carrier-containment proof.

## Booleans

Nonlinear rational images of selected polynomial branches now intersect lines
and generated chords with a certified world support by pulling the support
through the complete retained map chain and final similarity. Source-branch
selection validates candidate contacts, including isolated pullback zeros;
original denominator guards remain authoritative. Equal map chains transport
pair intersections and simple-loop orientation only with an injectivity proof
on one rectangle containing the participating source domains. Separate local
injectivity proofs cannot establish complete image incidence. Distinct affine
charts have a resultant-candidate path with exact validation on both original
branches; tangent signs on that path remain unclassified.
Source-chart recovery selects endpoint fibers from the retained parameter and
original branch/event incidence; an equivalent arrangement endpoint from
another world definition is not treated as an inverse-map certificate.

Generated chords whose supporting line has selected coefficients now have an
isolated-contact path through nonlinear rational image maps. Hypersolve computes
the actual bivariate resultant over the caller's retained coefficient field,
including its sign and coefficient factors, without primitive-element
projection. Hypercurve selects candidate source abscissas and validates the
original branch, active range, mapped line equation and denominator guards.
The quintic-coefficient witness checks exact relations, both operand parameters,
reversal, reflection, a negative rational denominator, finite-chord exclusion,
policy transitions and an exhausted attempt followed by a larger-budget retry.
A zero resultant still needs continuous-component correspondences and returns
an explicit unsupported outcome; its safety regression is not overlap completion.

Intersections of generated supporting lines also retain queries in their
endpoint-selected fields. Signs and rational/affine queries preserve successful
recursive paths and their affine source identities before trying the new field
fallback. Native-line parameters can consume that evidence
after the existing recursive-field path is unavailable. Only successful field
values are cached, with source/policy and ambient exhaustion checks on reuse;
the four original endpoint definitions remain replay authority. A native model
containing the new selected pcurve replays in a fresh process, intersects a
native line, splits, and replays again. This pcurve test is separate from solid
admission. The resultant's defaults limit coefficient-context calls to 1,000,000
and entries per square matrix to 262,144; neither limit bounds arithmetic inside
a coefficient call, total work, expression growth, heap bytes or cancellation.
The field cache adds retained state; no cost improvement is claimed.

An inverse query whose source abscissa depends on a selected ordinate now
falls back to the existing joint selected-query field when the univariate
pullback is unsupported. It verifies the original equation, ordinate rank and
complete fiber census before returning a reusable parameter. The regression
swaps `(1/2, a)`, where `a^5+a=1/2`, onto `y=x^5+x`, then checks evaluation,
reversal, replay and rejection of the shifted curve without materializing `a`.

The nonuniform tensor graph `x=-1+3u-u²`, `y=2v-1`,
`z=(2u-1)²+(2v-1)²`, intersected with `z <= 1/2`, now produces
an exact cap with nonlinear section pcurves, validates its solid, classifies
the independently derived probes, and replays natively in a fresh process. The regression
`nonlinear_tensor_caps_support_transverse_recuts` now executes the full subsequent
`x <= 0` cut in the ordinary suite, including native replay and another cut. The subsequent selected-trim
increment carries clipping bounds, boundary parameters, joint UV contacts and
spatial point images without requiring scalar views. Native line clipping stays
the first path; selected contacts use retained common line charts on both planes.
The cap has a curved hole: its `x=0` line cut retains two outer intervals, whose
inner ends satisfy `4y^4+68y^2-31=0` with opposite signs. They replay in a fresh
process and accept another plane intersection and source subdivision. A separate
selected-contact regression splits both incident edge uses and replays their
validated model.

Foreign selected points on nonlinear polynomial images now use coordinate-level
pullbacks through the existing selected-coefficient resultant. The original
branch, range and both world coordinates validate candidates; a continuous
vertical level falls back to the horizontal level. The regression locates the
independently constructed `(a+a^2,a^2)`, `a^5+a=1`, on the image of `y=x^2`
without requiring a matching construction graph or native coordinates.

Polynomial plane/tensor sections can retain both pcurves even when the plane
projection folds elsewhere in the UV rectangle. The already-certified injective
tensor remains the spatial authority; its selected pullback zero set proves
that the rational plane pcurve lifts to the same whole spatial curve. No
injectivity claim is made for the ambient two-dimensional plane map. The
nonuniform section at `x=0` verifies both images, the selected height relation,
native replay and a further `z=1/2` intersection.

Retained boundary contacts now attach the two intervals as bridges between
outer and hole wires without scalar endpoints. The cap partitions into two
validated faces: independent planar winding checks retain opposite material
sides, exclude the original hole, and classify both bridge intervals as shared
boundary. Each bridge has opposite uses on the two descendants. Fresh-process
replay reconstructs the same partition and repeats those checks. Shell
orientation uses the existing exact graph certificate plus explicit tensor
normal directions; a volume integral is not required for this proof.

A parameter-preserving rational line view now shares the polynomial line-section
authority, including nonlinear image branches. Evaluation reuses the native
line's validated affine-form point relation. Merely collinear rational spans
retain their original nonlinear parameter correspondences. Regressions exercise
both orders, reversal, exact quintic contacts, selected subdivision, repeated
intersection and native replay.

Missing boundary-contact records no longer require scalar endpoint coordinates.
Attachment evaluates the original operand pcurve, checks its spatial lift on
the target surface, asks Hypercurve for all boundary preimages, and transports
them through the validated canonical edge correspondence. Native straight-line
inverse queries retain selected point fields and check the original support
equation and finite domain. A mismatched target surface is an explicit invalid
image, with no edited model published.

Uncrossed finite traces can form an unbranched open chain after supporting lines
partition the face. The original complete pcurve-pair contacts supply adjacency;
an atomic chain edit retains selected interior junctions and shares its result
receipt across members. Branches are not resolved by choosing an arbitrary path.
Only strictly interior junctions join this census; an existing boundary junction
delimits separate edits. The two-chord boundary-junction regression retains three
distinct material descendants and checks their separate interior witnesses and
native replay. Traces with interior contacts are not deferred as uncrossed chains.
Endpoint incidences with another trace's interior also remain in the census:
when that support cut creates a boundary through a junction, the pieces attach
separately. A three-trace regression preserves four independently selected
material descendants and native replay, as the prior separate-split control does.
Point-ordered line reversal transports its order-dual chart through pcurve
materialization and edge-use correspondence. Selected supporting-line chart
equality is distinct from equality of images in different UV frames.

Boolean atomization and reconstruction retain `GeometricPoint3` endpoints,
selected `Parameter` cuts and `ParameterRange` edge trims. Exact point equality
merges known incident parameter recipes. Independent native-line, rational
Bézier, NURBS and retained planar preimages keep their original joint fields. Copying a selected edge
retains its support chart; merging edges requires a whole-image affine chart
proof plus exact transport of both active-domain endpoints. Edge-use maps
compose that proved transport. Allocation identity only reuses immutable support
storage and never defines geometric equality.
Flat non-native faces with selected trims or retained spatial images lacking a
complete plane projection retain their original surface chart and supporting
curves. Scalar trim domains can still have selected endpoint coordinates.
A canonical support plane does not establish the UV transport needed to reuse
those pcurves. A cold-valid quintic lens reproduces the wrong world image under
that replacement; preserving its tensor definition supports replay and another
split. The degree-elevated affine tensor cube also completes its original full
graph stitch, replay and another Boolean cut against an independent half cube.

Cold replay re-establishes native-line images across intersecting plane frames
by comparing their complete affine world functions. A retained tensor section
on a plane pulls the plane equation through its original polynomial branch and
all rational maps, checks exact divisibility, and compares the complete projected
image and parameter correspondence. Original denominator guards remain admitted.
A mapped polynomial graph whose image has a nonconstant affine coordinate in
its source abscissa is injective even if the surrounding plane map folds; this
single-branch proof does not establish an invertible shared chart for other
branches. Wrong interior images, wrong planes/charts, and retracing maps retain
explicit rejection or unsupported outcomes.

The original transverse recut now passes reconstruction, independently derived
material and boundary probes (including exact 2^-60 roof separations), cold and
fresh-process native replay, and a further `z <= -1/2` cut. That result agrees
with the independently specified rectangular prism in both exact set differences,
has volume one, and supports native replay and empty-result recovery. The
original cap/hole/quartic fixtures remain intact. Earlier attachment, stitching,
image-agreement and self-incidence failures remain archived. Cap volume
measurement, general solid reconstruction and preimage enumeration, continuous
pullbacks, distinct nonlinear charts, arbitrary algebraic operation closure and
complete work/heap/cancellation bounds remain open. Qualification and measured
completion scope are recorded in [the implementation ledger](IMPLEMENTATION_STATUS.json).

Native archive version 17 adds a checked `PointOnChord` selector retaining the
defining oriented chord and joint selected point. Replay rechecks complete
incidence and finite-domain membership. Typed backward references and logical
dependency-depth admission cover both dependencies. The documented 16-to-17
migration changes only the version discriminator in the three cone fixtures;
earlier formats are rejected. See [the archive contract](SELECTED_ARCHIVE.md).

Flat rational Bézier faces (equal weights, coplanar controls) with curved
parameterizations have exact face area when the plane Jacobian is certified
of one strict sign on the whole patch: the Green integral of that Jacobian
over the face's straight, circular or polynomial-graph trims, carried by the
plane frame's area element; patches with Jacobians of undecided or changing
sign stay typed.

General multi-trace face partitions (`FaceRef::split_by_surface_curves`, also
used by Booleans) set aside uncrossed traces that chain end to end into closed
loops, arrange the remaining traces, and split each loop into the unique
descendant whose material admits it (ambiguity and absence stay typed). Selected
endpoints and interior crossings keep exact parameters; supported retained
planar/tensor sources subdivide in their original charts. Native represented
intervals keep their existing rebasing. Chain matching and contact attachment
can retain geometric points when an independent coordinate view is unavailable;
remaining scalar-only topology consumers stay explicit blockers.

[Transactional edits](../../../docs/research/rustdoc-audit.part-6.md#edit-revisions-30-december-2026) check all source
references before reserving a list of edge uses, holes, faces or cavity
shells. A foreign reference or a failed reservation leaves prior edits
available for retry. Replacements clear the existing contour slots.
A face split that needs more slots reports numeric exhaustion on
refusal and publishes no descendant. Copying and growing the arena can
allocate separately.

Each open chain, enclosed loop or bridge cycle has one
[shared edit record](../../../docs/research/rustdoc-audit.part-6.md#shared-face-partition-records-30-december-2026).
A member keeps its source index and the revisions on either side of the
edit. Refusal of the shared record or of bridge incidence, index or path
storage returns numeric exhaustion. The source face remains available
for retry even after earlier cuts were staged. Arena growth, model
copying, cache rebuilding and nested geometry can allocate separately.

Several plane-section traces over one plane frame with structurally distinct
mapped sources keep caller order in face partitions (overlaps still fail
explicitly), and selected planar-image ends are certified in the branch's own
chart and carried through the exact similarity view; the four corner arcs of
the bump top cut by z = 5/4 partition the unit cap into four corners and a
centre that replay cold.

Plane sections of tensors whose plane projection is an exact similarity keep
mapped-branch plane pcurves that Hypercurve now intersects, locates and
classifies through their similarity view; planar-image curve ends with selected
coordinates are certified exactly from the branch's defining polynomial
carried into the plane chart, so closed section loops split planar faces into
a ring and a disk that replay cold.

Planar faces whose boundaries contain generated or spline edges (no line/arc
contour) take part in Boolean face-pair graphs: their regions are the exact
non-zero fill of their boundary curve paths, and line traces are cut at their
exact contacts with each boundary curve. The native segment clipper still uses
scalar parameters; plane-pair processing falls back to retained line charts and
the shared exact region trimmer for selected contacts. Boundary records retain
selected UV/spatial points and original source parameters, while proved native
views remain useful accelerators. Face interior witnesses skip
boundary vertices without scalar views (every candidate is proved inside); a
tensor image of an iso-line validates on a plane through its exact iso-curve's
spline image proof; tensor-graph volume accepts straight polynomial-branch
trims with certified endpoints.

The [axial-shell evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/README.md) completes the three original
partial-depth cylinder cuts and covering reversed difference. Eight rationally
rotated/reflected workflows verify independent measures, incidence, thin-layer
and event classification, cold replay, repeated cuts, reconstruction, transverse
cuts, empty recovery and STEP reimport. Scale and +/-100-turn closed periodic
seams have additional continuation controls. All 24 original prism cases now
return native results; one diagonal result still rejects an unencodable STEP
vertex. These counts do not certify arbitrary combinations.

Admission requires whole-band lateral coverage, unit section winding, exact cap
transitions, shared contact topology and one connected cycle per vertex link.
A retained frame/height/region certificate owns volume and point classification.
Separate void shells and general non-axial curved embedding remain outside this
proof. Native line/circle extrusion sides publish planes/cylinders, deliberately
changing native/STEP bytes; exact finite extrusion promotion preserves supported
prism shears. Generic rational profiles retain their extrusion carrier.
Coincident-cylinder ownership retains the source UV and exact chart transition;
conflicting material sides return `CoincidentOwnershipAmbiguous`.

Public `union`, `intersection`, `difference` and `symmetric_difference` consume
two `&BodySet` operands and return `BodySet`. Empty identities retain the
surviving selection; complete subtraction produces canonical empty. Each
selection denotes the regularized union of its bodies, including overlapping
inputs. Intersection distributes over both selections, subtraction applies
every cutter successively, and native union normalization merges overlapping
results. Only selected solid subgraphs are copied when collecting components;
source curves, parameters, certificates and voids remain attached.

The [composition record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-body-set/admission.md) covers the
native domain and its tests. The earlier
[compiler reproduction](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-upstream-integration/empty-operand.log)
is historical. General mixed-surface closure, shared expression arrangements,
durable provenance receipts and complete work/memory/cancellation bounds remain
open. An unsupported constituent operation fails the complete Boolean; no
partial selection is published as success. XOR currently composes two directed
differences and their union, with the same intermediate support limits.

`boolean::{union, intersection, difference}` has a native line/arc global-z
prism route. Its profile Boolean uses the overlapping z slab for intersection,
identical slabs for union, and a covering cutter slab for directed difference.
Other routes retain their separate domains. Certified right-prism outputs with
parallel axes can continue in a common orthonormal chart after transforms or
replay; skew/nonparallel prisms are not admitted by that shortcut.

Cold global-z prism queries also consume admitted complete cap-path certificates
when native line/arc projection is unsupported. After the earlier Boolean routes
fail with incompatible slabs, a common-profile rule proves empty symmetric
difference of the complete filled profiles, including holes. Union then merges
touching/overlapping finite z intervals or retains two disjoint solids; difference
can leave zero, one or two finite products. Exact 1/10^12 residual layers remain
distinct. This completes the retained mixed-profile cut/restoration workflow;
matching outer contours or bounds cannot substitute for profile equality.
For different profiles, an empty exact material intersection also proves that
subtraction is unchanged. Union may retain both original solids only when each
profile has one material component and the exact planar union has two; shared
faces that connect material require stitching. General unequal-profile stepped
shells and arbitrary oblique products remain outside this interval rule.
See the [preceding proof and continuation review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-native-boundary-images/review.md)
and the [selected-profile product proofs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-profile-extrusion/proofs.md).

Parallel and antiparallel analytic cylinders are reduced through a certified
orthonormal cylinder-local frame, so the same exact line/arc region kernel is
available at arbitrary model orientation. Coaxial equal-radius cylinders also
regularize axial intervals directly: intersection, spanning union, retained
difference, two-component interior cuts, separated unions, and cap contact are
all exact.

For intact parallel cylinders in unequal slabs, align the second axial
interval with the first, reversing it for opposite axes. A union can
retain the wider cylinder when its interval contains the other interval
and the squared transverse axis distance is at most `(R-r)²`. A strict
axial gap or squared distance greater than `(R+r)²` permits separate
components. Equality at external contact suffices for unchanged
regularized difference. Shared caps and tangent walls can still block
union. A certified vertical disk product survives intermediate wall
seams. With represented vertices use the upper cap as the footprint.
After a [selected axial split](../../../docs/research/rustdoc-audit.part-6.md#selected-sections-and-vertical-products-30-december-2026)
the intact cylinder certificate can supply the full disk and signed cap
heights directly. This needs an exactly vertical axis and excludes
spherical cuts and separate cavities. The [Boolean tests](../../../docs/research/rustdoc-audit.md#hyperbrep-boolean-products-16-december-2026)
include opposed frames, replay and offsets of 10⁻¹² from contact.

Coincident truncated cones with the same apex, axis, and semi-angle regularize
their exact slant-parameter intervals at arbitrary orientation. The result may
be empty, one spanning/retained frustum, two disconnected frustums after an
interior cut, or a separated multi-solid union.

An axis-containing planar cutter intersects a cone carrier in two explicit
lower-bounded generator rays. Exact ray pcurves partition a bounded frustum and
the cutter without inverse fitting. Standard intersection and complementary
frustum-minus-cutter difference publish either longitudinal half-frustum with
three conical cells, two half-caps, and one axial planar face. A closed region
certificate supplies exact half-volume, conical-plus-planar area, halfspace
classification, rigid/reflection transforms, untrusted replay, and exclusion
from the whole-frustum optimization profile.

[Generator ray clipping](../../../docs/research/rustdoc-audit.md#ray-face-clipping-22-december-2026)
retains each incident face pair and both parameter curves when a generator
lies on a quarter-face seam. A refused source path, interval or fragment
buffer ends the query with numeric exhaustion. An empty list of positive
spans alone cannot exclude isolated contacts.

Geometrically identical ring tori support union, intersection, and difference
even when their periodic frames use opposite axis directions.

[Coaxial profile storage](../../../docs/research/rustdoc-audit.md#coaxial-profile-storage-22-december-2026)
uses the cached full-turn certificates and borrows grouped boundaries
from the planar result. A refused profile, cavity or component table
fails the entire operation. Native contour copies retain the planar
storage reason. Allocations inside curve and scalar operations have
separate limits.

Coaxial full-turn revolutions reduce exactly to their radial/axial Hypercurve
regions after proving a common axis line. Native polygonal carriers keep their
existing path; native arcs/NURBS, analytic parallels and Boolean-selected
profiles retain their source curves and parameter identities. Union,
intersection, difference and XOR reconstruct and independently admit connected,
disconnected, holed and empty results. Opposite axis directions, shifted axial
origins and common similarities/reflections are supported. Profiles must have
strictly positive radius, and the owning curve kernel must certify the region
operation. This does not admit partial turns, singular axis contacts or general
noncoaxial surface intersections. The
[coaxial qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-coaxial-procedural/README.md)
records exact set oracles, repeated composition, native replay and the remaining
resource and delivery gates.

A bounded authored-axis slab can also clip one polygonal revolution through
the retained graph. Each transverse plane/profile contact is clipped across
the four periodic revolution patches with both pcurves intact. Revolution
descendants certify complete quarter-angle by represented-profile parameter
grids, and each selected planar annulus certifies two complete concentric
circle boundaries plus its effective axial normal. Standard intersection in
either operand order therefore publishes the exact retained profile band with
native area, first-moment volume, radial/profile classification, and
byte-identical untrusted replay.

Outputs may be empty, connected, disconnected, or holed. Native arcs are
retained for lenses, annuli, and later Boolean operands. Hypercurve owns planar
regularization and material/hole roles; HyperBREP owns exact extrusion and
solid validation.

For any current single-solid analytic family, a strictly separated certified
model AABB proves the non-contact Boolean directly: intersection is empty,
difference retains the first model, and union appends both complete topology
closures into one newly validated model. Touching boxes do not take this path.

Sphere/sphere Booleans additionally support equality, strict containment, and
strict partial overlap. Contained difference authors an exact inward
complete-sphere void shell. Partial overlap authors two periodic spherical-cap
faces stitched across four identity-shared intersection-circle edges, with
exact cap area, lens volume, classification, transform, and persistence
certificates. At external tangency, regularized intersection is empty and
difference retains the first sphere; point-contact union remains unsupported.
At internal tangency, union/intersection select the outer/inner operand and
inner-minus-outer is empty; outer-minus-inner remains unsupported because its
touching cavity boundary is non-manifold.

An authored-axis transverse plane/sphere circle retains a planar angular-sweep
pcurve and the exact constant-latitude sphere pcurve. The first such cut of a
boundaryless whole sphere authors two complementary periodic cap faces only
when the trim requires them. Sphere/halfspace intersection then selects one
cap and one planar disk and certifies the exact axial segment for analytic
volume, point classification, rigid/reflection transforms, operand reversal,
and persistence. A second latitude turns only the containing cap into a
periodic two-loop spherical-band face; sphere/slab intersection selects that
face with two planar disks and carries the same exact query, symmetry,
transform, and persistence guarantees without a longitude seam.

[Further latitude cuts](../../../docs/research/rustdoc-audit.part-6.md#spherical-latitude-edits-30-december-2026) divide a cap or
a full band strictly between its limits. The first face retains the lower
part in the face chart for either longitude direction. Native replay
checks that successive bands on one sphere meet exactly, including
when polar axes reverse. This covers whole spheres, a strip between
disks, a coaxial bore or two outward cylinder walls, and a polar region
closed by a disk or one finite coaxial wall and disk.

[Open cuts](../../../docs/research/rustdoc-audit.part-6.md#selected-boundary-attachments-30-december-2026) can attach a spatial line endpoint
to either side of a selected trim on a planar outer wire or hole.
The carrier inverse and parameter ordering must resolve a unique
attachment. A selected trim alone no longer requires scalar conversion.
The two resulting paths and their hole assignments must pass
validation. Refused staging buffers abort the cut. Only replay builds
the new contour cache, so its storage failure is a validation finding.

[Closed cuts](../../../docs/research/rustdoc-audit.part-6.md#checked-closed-cuts-30-december-2026) split a whole sphere, a supported
spherical cap or band, or a trimmed face with a single interior loop.
The two new edges have opposite uses on the descendant faces.
An ordinary interior loop transfers enclosed holes to the new face.
A refused topology buffer aborts the edit before publication. A
failure during validation returns the builder report. The unchanged
source can be retried. Scalar and carrier allocations remain separate.

[Retained latitude traces](../../../docs/research/rustdoc-audit.part-6.md#surface-proof-ownership-and-rim-coverage-30-december-2026) can coincide with a rim
even when their longitude seams differ. A partition preserves the
directed overlap intervals, including both pieces of an edge split by
the seam. A single cut reports a degenerate split. Both paths require
the spatial image on the actual carrier. A matching latitude alone
cannot transfer a proof to a translated sphere or a rotated frame.
Replaying an equivalent chart requires fresh image validation.

[Subdivided polar regions](../../../docs/research/rustdoc-audit.part-6.md#polar-regions-30-december-2026) also replay on
strictly intersecting sphere pairs and coaxial cylinder ends. For a
lens, union or oriented difference, each band must belong to the
same sphere as its cap and have the same material orientation.
For a cylinder between two spherical ends, the two groups lie on
opposite sides of the equator. Subtracting the sphere from the
cylinder can instead leave separate solids with inward spherical ends.
Each region must have one polar cap and an unbroken chain of full
turns to its exterior rim. The wall must still cover the required
cylinder exactly once.

An authored-frame-aligned coaxial sphere/cylinder intersection similarly
selects two periodic spherical caps and the central four-patch cylindrical
band. Certification proves complete cylinder parameter-cell coverage, a common
axis and center line, opposite sphere latitudes, and exact agreement of both
circle radii and heights. The standard API then exposes exact face area,
`4*pi*(R³-h³)/3` volume, radial-and-spherical point classification, operand
reversal, rigid/reflection transforms, and persistence.
The complementary sphere-minus-cylinder result selects the single periodic
two-loop spherical band and reverses the same cylinder cells into an inward
band. The closed genus-one shell retains exact total face area and
`4*pi*h³/3` volume, complementary radial-and-spherical classification,
rigid/reflection transforms, and persistence. Here
`h = sqrt(R²-cylinder_radius²)`.
The opposite cylinder-minus-sphere difference is also exact when the finite
cylinder caps lie strictly beyond both sphere poles. It returns two
disconnected native components, each certified from a forward cylinder band,
one planar cap, and one reversed spherical cap. Exact volume subtracts the
spherical cap integral from the cylinder interval; point classification,
face area, rigid/reflection transforms, and persistence retain that spherical
exclusion. Mixed results never advertise the plain-cylinder optimization
profile. For a radius-2 cylinder on `[-4,4]` minus a concentric radius-3
sphere, total area is `(76-20*sqrt(5))*pi` and total volume is
`(20*sqrt(5)-12)*pi/3`.
The regularized union of that same finite cylinder and sphere is one connected
native shell: the central two-loop spherical band, complete lower and upper
cylinder grids, and both planar caps. Its exact query certificate uses a
closed sphere-region variant for finite-cylinder union, suppresses carrier
boundaries that lie strictly inside the other operand, and is excluded from
plain sphere/cylinder/prism optimization profiles. For the radius-3 sphere and
radius-2 cylinder on `[-4,4]`, exact boundary area is
`(40+4*sqrt(5))*pi` and exact volume is `(96+20*sqrt(5))*pi/3`, with
operand reversal, rigid/reflection transforms, and persistence.
Strict sphere/finite-cylinder containment is also regularized without
fabricating a carrier intersection. Union retains the outer operand,
intersection retains the inner operand, inner-minus-outer is empty, and
outer-minus-inner retains one native reversed cross-family void shell.
Containment is certified from exact radial and axial clearances, not sampled
points. A radius-3 sphere minus a centered radius-1 cylinder on `[-1,1]` has
area `42*pi` and volume `34*pi`; a radius-2 cylinder on `[-2,2]` minus a
centered radius-1 sphere has area `28*pi` and volume `44*pi/3`. Both mixed
voids retain exact classification, rigid/reflection transforms, persistence,
operand-order symmetry for union/intersection, and no false primitive profile.
These strict predicates are evaluated before carrier intersection and include
the exact cylinder-axis offset, so off-axis contained pairs have the same
operation matrix even though general off-axis sphere/cylinder surface
intersection remains unsupported. Equality does not enter the fast path;
off-axis tangency remains explicit unsupported evidence.
Finite coaxial cylinders that cross exactly one sphere/cylinder latitude also
regularize natively. For a radius-3 sphere and radius-2 cylinder on `[-4,0]`,
intersection volume is `(54-10*sqrt(5))*pi/3`, union volume is
`(102+10*sqrt(5))*pi/3`, sphere-minus-cylinder volume is
`(54+10*sqrt(5))*pi/3`, and cylinder-minus-sphere volume is
`(10*sqrt(5)-6)*pi/3`. The respective exact areas are
`(22-2*sqrt(5))*pi`, `(38+2*sqrt(5))*pi`,
`(22+10*sqrt(5))*pi`, and `(38-10*sqrt(5))*pi`. The mixed results retain
exact classification, operand symmetry, rigid/reflection transforms,
persistence, and primitive-profile isolation.

`boolean::intersection_graph` now builds the common retained face-pair graph
for any validated solids. It computes each certified face bound once, rejects
only strictly separated AABBs, retains exact supported complete-carrier
intersections and coincidence, counts exact carrier-disjoint survivors, and
keeps unsupported carrier pairs explicit. Transverse plane/plane carrier lines
are additionally projected into both faces' exact pcurve regions, clipped by
Hypercurve, and lifted back into exact `Curve3` fragments. A lack of
positive-length trim interior and an unresolved trim decision have separate
evidence. With mixed components, missing explicit points and no surviving
curve interval can still mean an isolated touch. `NoCurveInterior` retains
that distinction. The point list does not enumerate isolated touches
introduced by clipping curves.
When both faces are boundaryless complete carriers, the graph certifies the
entire exact relation directly; sphere/sphere circles and tangent points take
this route without inventing seam topology.
Exact isolated carrier points are also classified against planar face trims
when the opposite face is planar or boundaryless. A tangent point outside the
trim is retained as certified `NoContact`, not silently promoted to a BREP
intersection.
The point inverse extends across plane, cylinder, sphere, cone, and torus
parameterizations and replays every candidate through exact surface
evaluation before it may affect trim topology. Full circle and ellipse
carriers against planar/boundaryless face pairs are decomposed into exact
rational quadratics, clipped through Hypercurve's complete material/hole
region, and lifted as exact spatial rational Bézier fragments.
The Cartesian face count must fit `usize`. Overflow returns the numeric
`OutOfRange` error before enumeration. This does not bound total work.
Graph instrumentation retains candidate, broad-phase rejection, exact
carrier-disjoint, exact-intersection, unsupported, clipped-fragment, and
unresolved-trim counts without requiring callers to reconstruct them.
The graph delegates each surviving candidate to `boolean::intersect_faces`;
callers working with open shells or individual patches can invoke that same
exact operation without constructing a placeholder solid.

Exact rational Bézier and NURBS tensor iso-curves can split their owning
trimmed face through `FaceRef::split_by_surface_curve`; the validator
certifies an interior homogeneous iso-curve or a boundary subrange rather than
trusting endpoint agreement. A complete rational-Bézier or NURBS graph section
on a translation tensor linear in either axis has the same topology path.
Weighted bilinear rational-Bézier sections extend it by recomposing the
complete rational-quadratic pcurve into the expected weighted rational-quartic
spatial control net. Exact pole-separated branches use the same construction
proof on their bounded graph interval; factorized and sign-definite boundary
relations retain native iso-curves. Validation reconstructs every spatial and pcurve
homogeneous control, retains the NURBS degree, knots, and native parameter
domain, proves
curved-loop pairwise simplicity, derives orientation from its monotone graph
and the selected translation-axis domain side, and persists the exact graph
pcurve through untrusted format version 5 replay. Multi-span graphs retain one
exact degree-elevated NURBS pcurve assembled from certified rational knot spans.
Partially trimmed graph sections with represented roots use the same path,
including same-boundary two-edge descendant faces. All fragments can be
applied in one call through `FaceRef::split_by_surface_curves`; an explicit
`SurfaceIntersectionOperand` selects the retained pcurve, exact unordered
endpoint sorting removes caller-order dependence, and each fragment must
belong to exactly one current descendant. Certified intersections between
materialized operand pcurves atomize represented transverse crossings and
reuse one shared crossing vertex; positive-length overlap and unresolved
algebraic contact are explicit errors. A wholly interior closed curve authors
two canonical shared edge halves, one inner wire on the surrounding material
face, and one outer wire on the enclosed descendant. Nested loops, mixed
boundary-attached traces, exact hole transfer, and caller order/direction
invariance use the same descendant arrangement. General conic clipping against
other nonplanar bounded faces and general curved regularization remain open.

## Local topology editing

`EdgeRef::split` splits a canonical edge and every incident use at an exact
interior `Parameter`. `ParameterRange` stores selected trim endpoints and
vertices store `GeometricPoint3`. Line/rational Bézier/NURBS/planar-image carriers can
retain nonmaterialized selected cuts with affine pcurve correspondence;
native angular conics still require represented parameters. Line and native circular pcurves are retained,
forward/reversed uses remain ordered, typed IDs for the first half are stable,
and the result is fully revalidated. The active prism, cylinder, frustum, and
torus solid certificates accept exact edge subdivisions rather than depending
on primitive edge counts. Angular correspondences split circular pcurves
directly in retained root sweep space; nested edits do not round-trip through
rational-Bézier parameters or accumulate equivalent expression trees.

Selected parallel-cap splits retain the complete planar source and parameter
mapping, replay without scalar endpoint reconstruction, and continue through
supported same-profile slab cuts and reunion. The [selected-image admission](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-planar-images/README.md)
records the finite domain and its independent set checks. The
[selected procedural-profile extension](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-selected-procedural-profiles/README.md)
also constructs finite planar-image carriers with selected chart endpoints and
extrudes normalized selected procedural regions. It retains correlated UV
corners and coordinate correspondences on extrusion sides. Straight cross-cap
chains admit authored axial splits alongside selected profile splits, cold
replay, affine reflection/shear, holes/components and repeated supported slab
operations. General selected surface fields and arbitrary curved Boolean
closure remain open; exact native persistence does not establish STEP encoding.

Selected source restrictions preserve their parameter charts through repeated
splits and affine transforms, including reflection. Validation checks actual
affine endpoint mappings and retains the source's complete image/wire proofs
under exact subdivision. Arbitrary edits invalidate those proofs. Cuboid and
cylinder selected splits retain classification and volume certificates;
the [qualification cases](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-topology/README.md)
also exercise rational and NURBS profile sheets. Native archive regressions
now replay those selected sheet boundaries, reflected rational planar trims,
and further splits without scalar reconstruction. Independent selected solid
replay additionally covers every cuboid edge alone or together, shear/reflection,
and one/all cylinder axial cuts. Replayed solids classify points, return exact
volume and can split and reload again. This uses reconstructed geometric proofs,
not archived solid flags; see the [evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-selected-solids/README.md).
General selected surface/contact validation remains unsupported.

Planar rational Bezier, rational quadratic and single-/multi-span NURBS
boundaries also replay native cuts followed by two selected cuts and reflection.
Complete image agreement is checked on the mapped trim interval; NURBS pcurves
may use a different affine knot chart, including negative spatial direction.
Multi-span reassembly requires a complete Hypercurve injectivity certificate,
not merely individually injective spans. Five successive selected cuboid cuts
retain one root through reload and exact solid queries. See the
[composition qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-spline-replay/README.md).

`FaceRef::split` splits a trimmed planar face along an exact line chord
between nonadjacent outer-boundary vertices. It authors one identity-shared
edge with opposite uses, retains the first face and outer-wire IDs, reassigns
holes by certified contour classification, updates the owning shell, and
revalidates globally. Cap-region certificates accept the resulting internal
face boundaries for line/arc prisms and native cylinders.

`FaceRef::split_by_curve` is the intersection-driven planar entry point.
For an exact straight `Curve3` fragment, each endpoint either reuses a
mathematically equal outer-boundary vertex or locates its unique represented
parameter on a canonical boundary edge and invokes `split_edge`. It then uses
the same identity-stitched face split and complete revalidation path. Whole
closed surfaces, nonplanar carriers, curved traces, and inner-wire endpoints
remain explicit unsupported cases.

`FaceRef::split_by_curves` exact-orders straight traces by canonicalized
endpoints and rejects duplicates and positive-length overlaps. Every later
trace is split at its exact finite intersections with earlier traces. Attaching
those arranged segments splits already-shared internal edges, so all incident
faces reuse one topological intersection vertex. `FacePartition` records final
descendants and one `FaceTracePartitionRef` per canonical source trace, including
its exact `Curve3` segments and corresponding local splits. Results are
byte-identical across caller order and curve direction, including several
traces concurrent at one point.

`SolidIntersectionGraph::{partition_first_faces, partition_second_faces}`
groups retained straight and surface-curve fragments by stable source
`FaceId`, combines planar supports with exact retained pcurves, and drives the
validated mixed arrangement path for either operand. Plane/extrusion line
trims retain exact pcurves on both operands. A known carrier relation without a
transferable face-local curve returns `FacePartitionUnsupported`; unresolved
trim evidence remains unresolved rather than being skipped. The narrower
`partition_{first,second}_planar_faces` methods remain available only as
explicit line-only operations.

Perpendicular plane/cylinder cuts use the same retained path rather than the
older planar-conic-only trim. The spatial latitude circle is authoritative;
the plane pcurve retains native angular-sweep correspondence and the cylinder
pcurve is the exact line `(u, constant-v)`. Quarter traces from the four native
cylinder patches coalesce into one closed planar loop, while side descendants
are certified by exact rectangular parameter-grid coverage. Axial slab
intersection is therefore supported through graph partition, all-face
selection, native curved stitching, rigid orientation, reflection, operand
reversal, and persistence.

Transverse plane/cone cuts retain the corresponding conical slant parameter
and use the same planar angular-sweep pcurve. Exact rectangular parameter-grid
coverage recertifies subdivided frustum sides, enabling native frustum/slab
intersection through both operand orders, rigid orientation, reflection, and
persistence. The z-prism specialization now requires certified translation
geometry before using a two-layer cap profile; cone frustums cannot enter that
constant-profile kernel.

Transverse plane/torus cuts retain each concentric latitude as its own exact
support, with a planar angular-sweep pcurve and constant torus-`v` pcurve.
Multiple patch-local chains coalesce independently before nested planar-loop
partitioning. Full-torus certification accepts exact latitude subdivisions by
proving complete periodic parameter-grid coverage. Axial torus-band
certification additionally proves exact latitude-cell coverage against one
authoritative `Real` interval and validates zero, one, or two native annular
cap groups. Standard torus/slab intersection therefore stitches exact central
bands and one-cap bands that close at a natural torus extremum, with analytic
volume, point classification, rigid/reflection transforms, and persistence.

Transverse plane/revolution cuts use the same authoritative spatial-circle
transfer without assuming an analytic radius law. The revolution pcurve
retains the exact profile root, side descendants tile only their represented
profile interval, and stitched planar annuli reconstruct the radial cap
segments in the certified Hypercurve profile. Normalized finite line edges are
accepted through an exact affine edge-domain/profile-domain proof, so
selection and stitching do not require the source meridian carrier to be
copied wholesale.

Closed rational-Bézier curve sweeps and translated prism shells retain their
exact solid certificate after
cap-edge subdivision, coplanar cap-face partition, and rational-tensor
side-face partition. Certification groups current coplanar caps, cancels their
internal edges, groups lateral descendants only across identity-shared
nonstandard partition edges on equivalent supports, and certifies the external
translated-shell boundary without confusing periodic seam patches. Tensor
sweeps additionally prove each side group's pcurve boundary tiles one common
exact tensor rectangle. Subdivided connector chains must tile both the
complete retained spatial subcurve and the same active tensor path interval;
homogeneous side-support restriction then reconstructs the common translated
subpath/profile directly from the resulting BREP. Exact transverse
plane-clipped sweep intersections therefore survive selection, stitching,
reflection, operand reversal, and persistence.

Full graph partitioning can extend a cylinder meridian to meet both
rims before clipping it to the face. If the chart bounds or the clipped
intervals are geometrically undecided, partitioning can still try the
original trace. A work or storage refusal at either step stops the
partition with `BooleanError::Geometry`. An exact query preserves the
original blocker in `GeometryError::PlanarCurve`. A classification that
supplies only a reason uses `GeometryError::PlanarClassificationUnresolved`.
The graph remains available for retry.

The [planar proof tests](../../../docs/research/rustdoc-audit.md#planar-proof-refusals-21-december-2026)
also cover witness bounds and membership, periodic lifts, clipped native
spans, pcurve side tests, arc sweep and chord endpoint incidence. These
queries propagate work and storage refusals before trying another proof
or returning an inapplicable split. Geometric uncertainty can still
permit a fallback. The tests substitute actual Hypercurve blockers after
successful queries and retry with the same inputs.

When comparing candidate parameters, a cancelled or exhausted scalar
operation also stops the scan. Both a direct planar construction failure
and a contextual planar error preserve the scalar diagnostic. The
candidate tests replay cancellation from a wrapped periodic spline,
then clear its signal and evaluate the same parameter again.

`SolidIntersectionGraph::{select_first_faces, select_second_faces}` retains
both immutable operand snapshots, applies all transferable partitions,
constructs certified parameter-interior witnesses from each descendant's
native pcurve region, and classifies those witnesses against the opposite
solid. The [face witness tests](../../../docs/research/rustdoc-audit.md#hyperbrep-face-witnesses-16-december-2026)
cover thin circular and square frames missed by the dyadic grid. A clipped
UV section supplies additional candidates, each checked against the outer
path and every hole. Boundary probes use the pcurve's retained interval,
including nonunit NURBS knot domains. A single section need not find
material on every valid face. Unavailable witnesses and failed clipping
remain explicit errors. Boundaryless faces use a canonical exact point
from the surface domain. `BooleanOperation` maps the resulting inside/outside evidence to
`Keep`, `KeepReversed`, or `Discard`, and `FaceSelection` accounts for every
face rather than carrying a skipped-nonplane list. Coincident planar boundaries
are overpartitioned by exact straight support arrangements and resolved from
the two oriented material sides. Cone/torus faces with exactly equal parameterizations and affine iso-boundaries
also retain finite boundary traces through native partitioning. Coincident cylinders additionally retain complete angular/axial chart transitions
and authored-periodic trim ownership. Other curved coincidence remains a typed
unsupported boundary; the completed workflow domain
is specified below.

`SolidIntersectionGraph::stitch_selected_faces` transfers the selected
faces into one new arena. It preserves source-local edge identity for every
curve family, atomizes selected edges at every represented exact opposite
endpoint, and matches cross-operand edges only when endpoints and the complete
restricted `Curve3` representation agree exactly (up to certified reversal).
It remaps differing exact edge domains, reverses pcurves for difference, finds
connected components, and publishes only fully revalidated shells.

Whole-sphere faces and intact analytic/tensor shells now transfer directly;
disjoint torus unions exercise native circular edges without a planar
fallback. Transfer regularization also proves when a rational Bézier is an
affinely parameterized line and when a complete rational-Bézier/NURBS tensor
control net is planar. Those carriers are replaced by canonical lines and
planes, with exact projected face pcurves and rebuilt affine parameter
correspondence. A curved fixed-frame sweep clipped by transverse world planes
therefore regularizes to and publishes its exact planar cuboid result through
the same selected-face API.

Planar prism-family results and arbitrary closed straight-planar outer shells
remain end-to-end supported, including strictly contained inward components
republished as exact planar void shells. Convex polyhedra use an
oriented-half-space fast certificate. General concave shells use exact
pairwise coincident-region, boundary-segment, and transverse-line material
checks; contacts without the corresponding shared topological edge or vertex
produce `SelfIntersectingSolidShell`. Outer/void and void/void pairs
additionally require exact non-contact, strict containment, and non-nesting.
For [separate planar cavities](../../../docs/research/rustdoc-audit.md#prism-cavity-admission-15-december-2026) in a translated
prism with horizontal single-loop line and circular-arc caps, strict
containment requires a positive cap gap and clearance of every edge
projected along the actual generators. Cavity pairs require strict
spatial separation, even with disjoint top and bottom contours.
The planar contact test can use certified straight spline edges and
tensor planes in a common spatial frame. Point queries using stored
trims require a native plane or a proved affine parameter chart.
General curved cavities still require a separate family certificate.

Selected curved shells outside the retained analytic/sweep/loft certificates,
or outside an exact canonical reduction to one of them, remain the general
curved-shell self-intersection boundary.

## Derived adapters

With `--features tessellation`,
`tessellation::triangulate_planar_face` exactly triangulates validated
line-bounded planar faces, including holes, through HyperTRI. It returns copied
exact parameter/model-space vertices and oriented triangle indices.

`tessellation::approximate_face_chordally` is a separate, visibly lossy API
for any validated face with an explicit finite outer boundary and for
seam-free complete spherical faces. Its explicit
`ChordalApproximationPolicy` uses only integer boundary segments and midpoint
refinement levels; all generated parameters and surface evaluations use
`hyperreal::Real`. `ChordalFaceApproximation` retains parameters beside points
and certifies `ExactAtVerticesOnly`. Chord interiors have no claimed geometric
error bound. Curved pcurve trims and analytic surfaces are supported without
demoting their authoritative carriers. A whole sphere receives only an
artifact-local longitude seam and shared pole vertices; its authoritative
BREP remains seam-free. Other whole periodic faces without explicit finite
trimming, and surface-error-tolerance requests, remain rejected.

## Seam-aligned analytic cut workflows

Strict intersection (both operand orders) and source-minus-cutter complete for
the original radius-5/minor-radius-2 torus axial and longitudinal halves and
radii-5/2, height-6 cone-frustum longitudinal half, using the original 40-unit
cutters. The matrix includes scales 1/1000, 127/5000 and sqrt(2), rotations,
translations and reflections, then shared-edge splitting, reflected rescaling,
exact measurements/classification and independent archive validation.
`FaceTracePartitionRef::boundary()` retains complete line or circular pcurve
boundary coverage instead of producing a zero-area face. Periodic iso traces and full
circular image matching preserve the authored charts and traversal.

See the [native contract](ARCHITECTURE.md#seam-aligned-analytic-cuts) and
[admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-seam-cuts/README.md). The [repeated-composition increment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-curved-coplanar/README.md)
adds recut, canonical-empty subtraction/recovery, and complementary-half union
for these three fixtures, in both applicable orders and six exact similarities.
Native circular overlap receipts retain actual public parameters and source
revisions. Coincident cone/torus charts require exact full parameterization
equality, including when shell faces reference different equal carrier records.
Selected quarter/band workflows are extended below. Nonlinear periodic gluing,
general torus and cone STEP exchange, full provenance/resource admission and work-package
gates remain open.

## Convex analytic sectors and axial bands

The [sector increment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-sector-cuts/README.md) completes five
original quarter/band cases and thirty exact similarity configurations. The
corpus checks 175 nonempty Boolean continuation outputs and 35 canonical empty
results, including both applicable operand orders, complementary reconstruction,
exact independent volume/area and point tables, opposite paired edge uses,
untrusted replay, subdivision and reflected rescaling. It retains the original
40-unit cutters and includes 1e-12 classification offsets.

Native annular line partitions preserve input trace identities and model
revisions; a bridge that crosses a hole is rejected. Mixed straight/circular
traces coalesce only with complete connected-interval evidence. Clipping retains
the native spatial/UV correspondence, including nonlinear angular charts and
distinct endpoint identities at a periodic seam.

The admitted cone/torus shell proof requires a complete multiplicity-one native
UV grid inside at most two axis-containing planes and two axial bounds. It
proves the entire angular and axial occupancy, with planar completion justified
by that restricted arrangement. See [the architecture](ARCHITECTURE.md#analytic-sector-and-band-continuation).
This finite corpus does not establish arbitrary-angle or general Boolean
closure. The historical increment retained typed `UnsupportedSurface` controls.
The ring-torus exchange extension below admits its exactly representable torus
cases; cones retain typed unsupported diagnostics and same-context supported-
cylinder recovery. Broader release and resource gates remain open.

## Oblique torus bands and distant conic charts

The [periodic-parameter increment](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-oblique-cuts/README.md)
checks circle/ellipse inverse queries and plane contacts on seven charts through
+/-10^12 turns, including reversal, restriction, both complete-period seam
identities and an exact 1e-12 seam gap. Boolean atomization lifts retained native
preimages into the target angular interval; clipping reuses contacts only on a
certified equal complete parameterization.

A 45-degree relative half cut of the original torus continues into an axial
band, subtraction and complementary reconstruction in both orders. Identity,
reflected 1/1000 scale and reflected sqrt(2) scale exercise 18 nonempty outputs
and three canonical empty results, with exact independent measures/classification,
paired incidence, subdivision, transformed replay and full archive checks.
Four torus STEP attempts now reach exact scalar-encoding checks and return
`NonRational` with body/entity diagnostics; supported same-context cylinder export
recovers. Those irrational boundary values are not rounded for exchange.

The historical nine-fixture diagnostic retained cylinder, cone and torus
continuation blockers. The current 81-slot rerun has 81 native results; see the
[reviewed frontier](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-continuation/continuation-frontier.json).
The three formerly undecided cone workflows now have independent full-size
analytic and repeated-composition acceptance.
Both formerly exhausted rationally rotated torus union orders now complete
and have independent repeated native composition tests.
Its successful body counts are not independent set proofs. The two newly
completed rational-sector slots have separate full-size exact composition probes.
General oblique closure, further torus/cone STEP domains, complete provenance/resource admission
and release gates remain open.

## Ring-torus STEP continuation

`Surface::toroidal_geometry()` exposes a borrowed exact frame and radii.
Selected advanced exchange admits ring tori with circular latitude/meridian
boundaries whose geometry has the existing exact finite-decimal encoding.
Both UV axes use angular units and preserve distinct 0/tau seams. Supplied
pcurves retain independent source scales/offsets and require native whole-image
admission. Positive horn/spindle tori and loops needing additional periodic
subdivision return explicit unsupported outcomes. General toroidal trace
families remain outside the declared exchange domain.

The [acceptance record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-torus-exchange/README.md) covers whole
tori, reflected/rational frames, metre/millimetre units, half/quarter recuts,
empty continuation, complementary reconstruction and an R=10, r=5 rational
axial band. Four native subdivision/archive cycles retain independent exact
measures before STEP exchange. Exact near-coincidence, malformed source maps,
both seams and exhausted import limits have rejection/recovery controls.
The necessary shared scalar inverse-angle certificate and retained native
contact/image facts have separate baseline regressions; neither changes policy
nor promotes approximate data. This domain does not establish arbitrary torus
Booleans, general STEP conformance or release/resource admission.


## Rationally rotated torus reconstruction

The original R=5,r=2 torus and 40-unit cutter rotated by exact (3/5,4/5)
produce complementary halves that reconstruct in both union orders, including
from separately reloaded operands. Two further edge-split/reload/recut/
remainder/reunion/empty-recovery cycles retain independent exact volume/area,
paired incidence and fifteen point expectations with 1/10^12 boundary offsets.
Cold replay occurs before live-object semantic queries.

Shared Hyperreal certified rounding and bounded same-function congruence
repair the reproduced chart-boundary and endpoint-incidence failures. BREP's
strict validation remains authoritative. The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-curved-continuation/README.md)
retains every original failure, unchanged existing receipt, repeated-growth
observation and adverse cost. This finite domain does not establish arbitrary
torus Boolean closure or whole-operation resource bounds. The later cone domain
is documented separately below.


## Rationally rotated cone continuation

The radius-5 to radius-2, height-6 cone frustum and a 40-unit cutter rotated by
exact (3/5,4/5) complete the axial band and complementary reconstruction in
both operand orders. Each workflow runs two edge-split/archive-reload/recut/
reunion/empty-recovery cycles. Exact independent volume and area, sixteen point
expectations with 1/10^12 offsets, and paired edge incidence remain required on
live and cold-replayed states.

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-continuation/README.md) binds
Hyperreal's shared exact relations and Hypercurve's retained circle/overlap
witnesses to this finite domain. The original partition, native incidence
capture, overlap trim and complete workflows are separate regressions. No
topology epsilon, display chord, scalar formula in BREP or serialized proof
privilege is introduced.

The [expanded endpoint check](../../../docs/research/rustdoc-audit.part-6.md#signed-arctangent-half-angles-31-december-2026)
proves that the stored terminal point in `cone-circle-point-query.json` is
`(−√5, 2√5)`. The signed half angle is `(atan(3/4) − π/2)/2`. Its sine is
negative and its cosine is positive. Both policies certify the coordinates,
their product and their linear relation before the planar coincidence check.
The serialized expressions survive these comparisons unchanged. General
expanded coordinates and cone Boolean closure remain open. The conical
LINE-revolution STEP qualification below covers exchange separately.

## Exact conical LINE exchange

`ConicalRevolution::from_line` retains and recognizes the exact source generator
and unit axis. `ConeBranch` is relative to the apex parameter, independently of
the sign of authored V. The chart maps source angle/line parameter to native
angle/slant distance, exposes orientation, and proves point inversion away
from the apex. Skew, parallel, perpendicular, off-carrier, singular and undecided
inputs retain typed outcomes. `Surface::conical_geometry` borrows the native
frame and semi-angle.

HyperBRep IO reads and writes the selected `SURFACE_OF_REVOLUTION`/`LINE`/
`AXIS1_PLACEMENT` subset, including supplied line pcurves and exact native-to-source
face maps. Native recognition owns the proof; IO owns units, source IDs and
encoding. A finite cap anchor can encode the original height-7 cone whose apex
Z=35/3 is not a finite decimal. Neither angles nor split vertices are rounded.
One periodic conical side face and independently lifted rectangular partitions
pass native admission only with exact whole-edge images, closed orientation,
cap agreement and complete single coverage.

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/README.md) covers the
original full-size 5-to-2 height-6 frustum, the exact (3/5,4/5)-rotated 40-unit
cutter, halves, band/remainder, both reunion orders, recuts, empty recovery and
cold archives. Further groups cover independent manual LINE inputs, source
direction/parameter reversals, declared units, supplied pcurves, similarities,
reflections and typed failures. The [public example](../../hyperbrep-io/examples/cone_step.rs)
performs ten complete exchanges and subsequent native operations.

Direct `CONICAL_SURFACE`, B-spline generators, arbitrary cone trims, apex-ending
solids and broad revolution exchange remain open. Irrational subdivision
vertices can be valid natively while unencodable in this exact STEP subset.
Total-work/heap/cancellation admission, general Boolean closure and actual
package/binding release remain separate gates.

Full procedural revolutions require a simple profile with strictly positive
radial bounds, a common meridian plane, and exact similarity projection into its
radial/axial chart. Ordinary cold admission proves rectangular multiplicity-one
coverage of each complete source domain through one turn and reconstructs the
closed profile. Selected point comparisons also establish cavity nesting. This
is a product-shell proof; arbitrary curved-shell admission, general revolution
Booleans and procedural STEP encoding remain open. See the
[finite qualification](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-18-procedural-revolution/README.md).

## Rational surface points and affine curve images

`Surface::point_at` admits selected joint UV points on positive-weight rational
Bézier and finite NURBS tensor patches, and extrusions of native line/Bézier/NURBS
profiles. The source surface and entire UV point remain replay authority.
`geometry/surface_point/rational.rs` derives homogeneous coordinate polynomials;
Hypercurve's `CurvePointRationalForm2` evaluates their signs, comparisons and
bounds in the retained joint field. Original denominators are checked before
any cancellation. Hypersolve owns Bernstein and original-knot B-spline basis
conversion and homogeneous recursive-field evaluation. NURBS span ownership is
right-sided at internal knots and includes the final endpoint. Basis conversion
uses an explicit -512 precision floor and preserves undecided/invalid statuses.

Derived coefficient maps are immutable and point-owned. The point retains its
source surface, with no back reference or global cache. Transforms rebuild the
maps from the transformed source and unchanged UV selector. Bounds are exact
conservative enclosures, not promised-width approximations or topology proofs.
Selected angular surfaces and general retained procedural extrusion profiles
remain unsupported. Full section restrictions and branch/event graphs remain
open independently of point evaluation.

`Curve3::affine_image` retains any spatial source under a certified nonsingular
affine matrix. Its `AffineImage` family has a borrowed `affine_geometry` view;
repeated images compose matrices instead of wrapper chains. Evaluation,
derivatives, bounds, inverse location, reversal and restriction delegate to the
source with its typed limitations. Regular angular closed edges remain regular
under the invertible map. General transforms of retained rotations use this
carrier when their native metric path is unavailable. Native conic model transforms keep their existing
metric restriction until complete face-image and replay proofs are available.
Coefficient-only and unsupported surface-intersection algorithms remain typed
blockers; an affine image is not mislabeled as a circle or rotation.

Archive 12 stores the complete source curve and matrix and admits nested source
metadata before decoding scalars. Rational surface maps are recomputed from
source definitions during replay. Versions through 11 are deliberately rejected,
without an adapter. Source-path native/WASM consumers and preserved complete
workflows are recorded in the [admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-19-rational-surface-evaluation/README.md). Installed
distributions, full release/push gates and complete BRep modeling remain open.


### Shared native point/chord dependencies

Version 15 interns repeated point and generated-chord definitions with typed
backward references. It preserves original root selectors and denominator
guards, and rejects cycles, forward references and wrong node kinds. The
selected-definition dependency-depth limit is independent of JSON nesting and
runs before scalar decoding. Small-stack replay/export/drop and larger-budget
retry witnesses cover the reproduced flat-graph overflow; the limit does not
bound every geometry graph, total work or native stack use. The measured wire
sizes, resource units and explicit version migration are in the
[archive contract](SELECTED_ARCHIVE.md); qualification belongs to the existing
[implementation ledger](IMPLEMENTATION_STATUS.json). Oblique selected-chord
displacement replay also continues through independently derived incidence,
splitting, a second native replay and finite projection under strict and
approximate policies without changing the exact source.

### Native archive record and index checks

In version 17 a translation or rotation origin can embed a spatial curve.
The [record allowance](SELECTED_ARCHIVE.md#input-admission) includes that
curve and its nested sources. Validation keeps the original host index
when rejecting references too large for the compact topology slots.
The [archive regressions](../../../docs/research/rustdoc-audit.md#hyperbrep-archive-records-and-topology-indices-15-december-2026)
exercise both origins and all nine referenced arena families.
