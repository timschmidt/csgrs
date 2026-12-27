# Rustdoc audit records from 17 and 18 December 2026

[Return to the main audit](rustdoc-audit.md#december-library-and-fixture-reviews)

## Hypertri collinear sites (17 December 2026)

Reviewed `crates/hypertri/src/cdt.rs` through the embedded tests against
`b82ef50aeedf6890b0b346ecd0b2e04b0b426733`. Traced the builders through
site validation, orientation, diagonal selection, insertion schedules, constraint
recovery, legalization, certification and finite binary64 adapters. Corrected
the order contract on protected pairs. Planarization can reverse even an
unsplit edge. The preplanarized hull path preserves the supplied direction in
the new sloping and vertical controls on the parent.

For P6, P8, P19 and P37, the parent rejected four distinct collinear sites
between successful three and five site cases. Reuse all four degenerate
outer-triangle decisions to retain the ordered point table and return no
faces, including on an empty constraint list. Preserve the predicate receipt.
An actual protected segment still requires incident triangles. The parent
probes for sizes two through seven record both constrained refusals.
`crates/hypertri/tests/adversarial.rs` checks horizontal, vertical and oblique
cases under both policies and schedules, protection, edge order and finite
binary64. `crates/hypertri/tests/predicate_policy.rs` checks a qualified
terminal decision. `crates/comparisons/tests/triangulation.rs` adds the
vertical dyadic case to the external checks.

Hidden all-feature library JSON lost all 59 declaration gaps in this file.
The remaining 95 declarations and two implementation members are in
`crates/hypertri/src/cdt_insert.rs`. Expanded library registrations cover
74/87 with CDT and 135/148 with all features. All 13 gaps are there as well.
The two edited integration targets cover 11/11 and 4/4, then 42/42 and 8/8.
The rendered checks matched 86 derived methods on 30 pages and 261 on 64.
The separate all-feature hidden inventory retains 299 derived member gaps.

Hypertri passed 9 default, 110 CDT and 261 all-feature tests, private docs
and all-target Clippy with warnings denied. Hypermesh passed four selected
tests and an all-target check. The external comparison passed seven cases
with the existing duplicate-site discrepancy ignored. Its Clippy and format
checks passed. Both fuzz binaries built, passed Clippy and executed three
fixed inputs each without sanitizer hooks. Workspace formatting, 115 review
hashes, 14 scope tests, five registration checks and staged patch replay
passed. Full workflow checks were waived for this session.

Local evidence branch `rustdoc-collinear-sites-20261217` at
`3ba87f9adb00d2fc4a7009081d9267f846e26d7c` retains `docs/evidence/2026-12-17-collinear-sites`
(51 files, 1,179,769 bytes, digest `cfae6c0766faf3787f18f189e7a0f1ddcfec97692ba77d0df832942f6073075c`).

## Hypertri protected chords (17 December 2026)

Reviewed all of `crates/hypertri/src/cdt_insert.rs` against
`0f04ad3268a63d0bed3edb23a27d01c276195810`, including split-site ordering, endpoint
fan traversal, corridor construction, ear selection, site reinsertion, patch
staging, adjacency updates, both legalization schedules and the embedded tests.
Traced the callers and hull checks in `crates/hypertri/src/cdt.rs` and
`crates/hypertri/src/cdt_validate.rs`.

For P6, P8, P19 and P37 a valid segment can traverse both faces of a
previously protected edge without crossing it. The side walk then goes from
A to B and back to A. Removing B as a straight-chain site allowed an ear
to cover it. Later insertion recovered the site while losing its chord.
The seven-face fixture on the parent had zero owners of the protected
chord instead of two. A second fixture using the public hull builder
rejected a valid graph at final validation.

Preserve protected turns of this form during the cavity retry. Recheck
protected chain edges before committing the retried patch. Keep the direct
path's existing predicate sequence. Both regressions now pass in both
target directions and policies. They check shared edge ownership, face
counts, certification and, for the internal walk, adjacency against a
fresh construction. The public fixture also reverses the earlier chord.
An additional integer sweep in the archive found 94 missing-edge refusals
among 252 strict requests on the parent. The same requests passed under
both policies after the fix, all 504 with nine faces and two owners of
both protected edges. This is a finite family of hull fans.

Private and hidden JSON for the library and test configuration show no
remaining handwritten declaration or implementation member gaps under
CDT and all features. The change covers 95 declarations, both iterator
members, test helpers and 13 previously undescribed tests. Expanded library
registrations cover 89/89 and 150/150. Rendered derived checks cover 86
methods on 30 pages and 261 on 64. Hidden JSON has 102 and 299 derived
members without local prose, including 16 and 38 compiler-generated
`assert_fields_are_eq` methods absent from the visible inventory.

Hypertri passed 112 CDT and 263 all-feature tests, private Rustdoc and
all-target Clippy with warnings denied. Hypermesh passed four selected
tests and its all-target check. The external triangulation comparison
passed seven with the existing duplicate-site disagreement ignored.
Comparison Clippy, both fuzz builds and Clippy, six fixed executions
without sanitizer hooks, formatting, 115 review hashes, 14 scope tests,
five registration checks and staged replay passed. Unrelated workflow
checks were waived.

Local evidence branch `rustdoc-protected-chords-20261217` at
`4fc64c20d342642b9a1b025eee09bdf38f862f1f` retains `docs/evidence/2026-12-17-protected-chords`
(49 files, 1,024,560 bytes, digest `b98ac5ff59bc15c38f4f6587f4fafbfe6675a291a99b0f2bc16748096a4e2df2`).

## Hypermesh predicate decisions (17 December 2026)

Reviewed `crates/hypermesh/src/predicate.rs` against
`e157f40a83367aadfb95eb5a47aa66b376733c8d` including the tests and the plane
filter cache. Traced storage identity, rational query construction and
filter fallback into Hyperreal, with consumers in
`crates/hypermesh/src/context.rs`, `crates/hypermesh/src/polygon.rs`,
`crates/hypermesh/src/point_interner.rs` and
`crates/hypermesh/src/intersection.rs`. Documented retained coefficient
ownership, negative cache entries, the 8,192-entry limit, matching immutable
query requirement and the sign of the supplied homogeneous representative.

Three new P6, P8 and P9 tests passed on the parent implementation.
Coordinate equality returns `PredicateUndecided` when no mismatch settles
an unresolved comparison. The old prose named `UnknownClassification`.
A later mismatch can disprove equality, and an approximation already
consumed stays in the receipt. A strict plane probe can decline before
the required policy decision. The public raw homogeneous form evaluates
zero weight including the null tuple independently of point validity.
The public HTML check verified those plane contracts and the scalar
ordering diagnostic. No production behavior changed.

Default and all-feature hidden library inventories each close 36
declarations and one implementation member. Remaining counts are 340
declarations and 79 named imports elsewhere. All 316 visible derived
methods on 126 pages have rendered prose. The 339 hidden-inventory
derived member gaps include 23 hidden equality assertions. Expanded
registrations cover 175/270 and 178/273 library tests with no gaps in
this module, and all 15 and 16 predicate policy tests respectively.

The complete default and all-feature Hypermesh test commands passed
422 and 428 tests respectively. Each skipped nine existing manual
stress or external-fixture checks. The corpus migration check verified
41 names in five harnesses.
Public and private Rustdoc, Clippy across all targets, the no-default
check, formatting, 115 integration hashes, 14 scope tests, five
registration checks and staged replay passed. Full workflow checks
were waived.

Local evidence branch `rustdoc-mesh-decisions-20261217` at
`42397cb659cb53fc151ae7a4b0f2ec1deb7242ad` retains `docs/evidence/2026-12-17-mesh-decisions`
(35 files, 2,062,725 bytes, digest `51ab27743fbf5a9ff0556e9dfa81ea2e5566aead09a7705d0c252180da84cf5b`).

## Hypermesh planar reduction storage (17 December 2026)

Reviewed `crates/hypermesh/src/surface_reduction.rs` against
`83cfabd904783d17600e09a85778e19aba53d41c`, including the tests. Traced face-pair facts into the
arrangement, class reuse, oriented fans, crease selection, strict
Hypertri retriangulation, source-row selection, coordinate sharing and
publication of the retained support table. Documented all 30 remaining
library declarations here, the test helpers and 12 existing regressions.

For P6 and resource reporting, four allocator-injection tests failed on
the parent with count errors for ordinary face, vertex, fan and projection
requests. Route eleven required reservation sites through the existing
vector and table helpers. Preserve the original cause and operation for
addressable refusals. Check both class arrays, initial incidence tables,
fan and key buffers, projection and fresh retries. Other allocations
remain outside those explicit reservations. Optional sharing still
declines on scratch refusal, tested at all three allocations and on retry.

Three distinct symbolic ordinates in one window required three strict
proof attempts, contradicting the one-attempt claim. The implementation
allows two per site. The class order test now varies the actual union
order alongside sorted graph inputs. The repeated golden-ratio unions
add certified empty symmetric differences after reuse and reconstruction
to the existing oriented support, signed-volume and invalidation checks.

The default and all-feature suites passed 331 and 336 tests across the
library and six integration targets. Expanded library registrations cover
193/276 and 196/279, with no gaps in this module. Both private inventories
retain 310 declaration and 79 import gaps elsewhere. The rendered checks
cover 316 derived methods on 126 pages. Private docs, both all-target
Clippy runs, 41 migration names in five harnesses, downstream csgrs library
and Hypermesh fuzz bin checks, formatting, 115 review hashes, 14 scope
tests, five registration checks and staged replay passed. The builds used
a concurrent snapshot with the same edited sources. Only evidence records
from the preceding batch were added separately.

Local evidence branch `rustdoc-plane-storage-20261217` at
`d28974249383cb1ac652dd98b08e5e662dae6489` retains `docs/evidence/2026-12-17-plane-storage`
(31 files, 2,083,388 bytes, digest `450ad93d9ebf88d94bc59dd07c2b65e46246e576fe788521bf7a96cf783d7e4b`).

## Hypermesh public re-exports (17 December 2026)

Reviewed `crates/hypermesh/src/lib.rs` and the point hierarchy export
in `crates/hypermesh/src/bvh.rs` against `70169cec45b35c434720978f15b4cf38cf3d1c29`.
Checked the roles against the defining modules. Split grouped exports
to describe each role individually, including predicate receipts,
construction history, oriented boundary records, display projections,
sampling limits, winding transitions and shared Boolean roots. The
root also documents the crate-visible trace macro import. This review
covers the re-exports, separate from full source review of their targets.

Public Rustdoc JSON had local import prose on 4/83 items before and
83/83 afterwards in default and all-feature builds. In each pair all
1,786 item records matched after excluding spans and import docs.
All local path IDs and the multiset of 1,263 path descriptions matched.
The hidden library inventories retain 310 declaration gaps elsewhere and
339 derived members without local prose. All 316 visible derived methods
on 126 defining pages passed the rendered checks.

Both configurations passed public and private Rustdoc, all-target Clippy
and two doctests each. Formatting, 115 review hashes, 14 scope tests,
five registration checks and staged replay passed. The builds used
matching Rust sources with preceding evidence entries recorded separately.
Full workflow checks were waived.

The optimized all-feature competitive test for dense crossing-grid
exhaustion passed under both policies in 55.21 seconds.

Local evidence branch `rustdoc-mesh-exports-20261217` at
`1aa3e4c450a4cae944277f3b2062950fa6c84875` retains `docs/evidence/2026-12-17-mesh-exports`
(20 files, 922,654 bytes, digest `59e13b83cd7c6678c525b1850b2e749bdd6111b0f17a953fc17b84a0d0b5b7dc`).

## Hypermesh intersection graph (17 December 2026)

Reviewed the compact graph in `crates/hypermesh/src/intersection.rs`
from the event tags through builder finalization, lines 294–1241 of
`3b24c722bb9cde67bed8275a7bd75d0d9765f018`. Traced the exact interner, source-pair facts, row decoding
and constraint insertion in `crates/hypermesh/src/surface_arrangement.rs`.
Covered the test constructors and 15 existing graph regressions.
The remaining intersection algorithms need separate review.

Four P6 tests reproduced count overflow for ordinary refused allocations.
The graph builder now preserves the operation label and native reservation
error at eleven sites. The tests cover both plane lists, radial growth
past the triangle estimate, both graph seeds, all five cut reservations
and both final tables. Retry recovers original point recipes, reciprocal
contacts, deduplicated facts and empty rows. The tag test now also checks
the last legal index and precise failure for the reserved one. These
results apply to the explicit reservations in the builder.

Both hidden library inventories closed 86 declarations and retain 224
declaration gaps elsewhere and 339 derived members. Rendered checks passed
for 316 derived methods on 126 pages. Expanded registrations cover
212/280 default and 215/283 all-feature library tests. With six integration
targets, the runs passed 335 and 340 tests. Both private Rustdoc
and all-target Clippy builds, 41 migration names, downstream csgrs library
and Hypermesh fuzz bin checks, 115 review hashes, 14 scope tests, five
registration checks, formatting and staged replay passed. Builds used
matching Rust sources while preceding evidence edits were recorded
separately. Full workflow checks were waived.

Local evidence branch `rustdoc-mesh-graph-20261217` at
`153d40978f244eebe047788acb799b45b7dcde2a` retains `docs/evidence/2026-12-17-mesh-graph`
(35 files, 1,868,593 bytes, digest `246459b986edc08951223cb926086146d246f7a8f16e5fc3c08c78322fa9af82`).

## Hypermesh polygon intersection work buffers (17 December 2026)

Reviewed the public contact payloads, materialized vertex rows, embedded
input groups, pair dispatch, source feature tests, coplanar matrices and
candidate reduction in `crates/hypermesh/src/intersection.rs` against
`bbed8929774f8ba536cbd0e2d26fa0abc0be7b7a`. The vertex arena through coplanar materialization covers
lines 1658–2793 of that revision. Traced retained identities, plane
queries and hierarchy traversal into the arrangement. The public docs
now distinguish endpoint order from orientation, identify the second
polygon’s caller-supplied label and describe the separate certainty
receipt. Nonparallel slicing and deferred comparison remain separate.

For P6 three fault tests reproduced count errors on ordinary requests.
All eight explicit reservations now use the shared helpers, and the
directed-edge count uses checked multiplication. The witnesses require
the native error source and operation, then retry to recover the vertex
row, the reversed-edge adjacency or both endpoints of the common edge.
The candidate test prepares the other three buffers before targeting
the candidate layout because a point-query allocation can match it.
The certified shared segment keeps its descending discovery order.

Hidden library scans closed 66 declarations, leaving 158 and 339 derived
members without local prose. The rendered checks passed for 316 derived
methods on 126 pages. Expanded test inventories cover 226/283 default
and 229/286 all-feature library registrations. The library and seven
integration targets passed 346 and 351 tests respectively.
Both public and private Rustdoc builds, both all-target Clippy checks,
41 migration names, csgrs library and Hypermesh fuzz bin checks, 115
review hashes, 14 scope tests, five registration checks, formatting
and staged replay passed. Full workflow checks were waived.

Local evidence branch `rustdoc-pair-scratch-20261217` at
`efae4a55cdc7606defe7e72ab0dae4f297ebf891` retains `docs/evidence/2026-12-17-pair-scratch`
(35 files, 1,770,658 bytes, digest `25e7919887bd4269e8c9eebc70c64bd979cd18c4a5284aa343fd578db0c36a0a`).

## Hypermesh deferred polygon crossings (17 December 2026)

Reviewed the remaining portions of `crates/hypermesh/src/intersection.rs`
against `7ead6fde4ce5ee274b022528573efe793517150a` including the pair entry points, forward and reverse
support tests, affine and deferred extrema, enclosure filters, ratio
comparison, construction selection, crease intersection, fallback and
test fixtures. Together with the graph and coplanar reviews this covers
the file. Checked the diagnostic through `crates/hypermesh/src/error.rs`,
`src/errors.rs` and `tests/scalar_certificate_failures.rs`.

For P6, the parent discarded a dyadic division failure and reported no
scalar source. The new `SegmentPlaneScalar` error preserves the Hyperreal
problem for both interpolation paths. Internal tests distinguish zero
and unresolved denominators and check a valid midpoint. These negative
tests inject divisors directly. They do not exhibit a valid crossing
with a zero denominator. All four modeling tests passed, including
source-chain and category checks for ten scalar problems.

For P8 and P9, asserting the position in the earlier synthetic ratio
test failed because its two endpoint placeholders were the origin.
Retained that ordering fixture and added genuine crossings at x = 1
with affine and ratio inputs in all four combinations. Check strict
refusal, qualified equality and the actual selected position. The
axis test also checks an explicitly inconclusive first component and
a certified later component under both policies.

Both library inventories close 82 declarations, leaving 76 in
`crates/hypermesh/src/surface_arrangement.rs` and 339 derived members
without local prose. All 316 visible derived methods on 126 pages passed
the rendered checks. Expanded tests cover 246/285 and 249/288 with
no remaining registration or handwritten item gaps in the reviewed file.
The library and seven integration targets passed 348 default and
353 all-feature tests. Public and private Rustdoc, all-target
Clippy, 41 migration names, downstream csgrs Clippy and private docs,
Hypermesh fuzz bin checks, 115 review hashes, 14 scope tests, five
registration checks, formatting and staged replay passed. Full workflow
checks were waived.

Local evidence branch `rustdoc-crossing-scalars-20261217` at
`498c4a0c43bbd81f8455aaaafa483af426464e40` retains `docs/evidence/2026-12-17-crossing-scalars`
(41 files, 1,683,376 bytes, digest `b210a433de9e1da6a6676daeea848d081a50b54896ea71da9e87a2375c96c6b3`).

## Hypermesh source incidences and corefinement storage (17 December 2026)

Reviewed arrangement point identities, plane incidences, source triangle
rows and constraint transfer in `crates/hypermesh/src/surface_arrangement.rs`
against `b62e8add6657bbadb12a81199dced0a3bb062000`, through line 544 and from 2906 through the end of
`boundary_line_for_segment`. Traced graph points and source classes across
the preceding intersection and reduction reviews. Per-face splitting,
radial cells, winding propagation and output remain separate.

For P6, the parent returned three capacity errors on ordinary refused
allocations and aborted on a refused 112-byte allocation for a face cut.
The abort repeated after a clean package build. Reserve face contacts
and constraints before appending, including both rows of an overlay.
Preserve the native refusal at the incidence, transfer and result row
reservations. This does not cover all allocations in subdivision.

Six focused tests passed. Retries recover source incidence, face and
test-only offsets, source triangles, propagated contacts and the same
cut on both faces. A point contact stays isolated. A contradictory
plane class supplies no vertex or edge evidence. Hidden inventories
close 35 declarations and leave 41 elsewhere in this module plus 339
derived members. All 316 visible derived methods on 126 pages passed
rendered checks. Expanded registration coverage reached 255/291 and
258/294. The library and seven integration targets passed 354
default and 359 all-feature tests. Public and private Rustdoc, both
all-target Clippy runs, 41 migration names, csgrs library and Hypermesh
fuzz bin checks, 115 review hashes, 14 scope tests, five registration
checks, formatting and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-support-incidence-20261217` at
`140ffdcb2d29596ae9ed46496ccae623efdc31f5` retains `docs/evidence/2026-12-17-support-incidence`
(37 files, 1,598,141 bytes, digest `a53dde45fbcae35d7043ced5e0365d33131c2a38aff5b723581d596793a4e480`).

## Hypermesh facet assembly and winding rows (17 December 2026)

Reviewed lines 963–1637 of `crates/hypermesh/src/surface_arrangement.rs`
at `065fdab7aa1e669210fe7600c612ae8f141c8971` for P6, P21 and P22. The inputs are a corefined
triangle table indexed by source face, coincident sheets, and cell
windings in operand order. Reproduced an out-of-bounds slice for a
malformed triangle range, an accepted absent winding cell on a
cancelled stack, and a 32-bit row-end addition panic at the largest
compact ID. These are internal malformed inputs. Check all row bounds
before slicing or cancelling sides. Two refused buffers lost their
native causes and refusing 32 bytes for radial edges aborted the
parent process. Use fallible growth and preserve the allocation cause
at the eleven facet and edge reservations under review.

All six new tests passed on Linux and wasm32-wasip1, including retries
that recover the two tetrahedron winding labels and all eight source
contributions of two coincident shells. The workspace WASI test build
remains blocked by `wait-timeout`. The 32-bit reproducer and passing
tests used the actual library source in a separate Cargo harness with
reduced dev dependencies and Node's experimental WASI runner.

Seven library declarations closed, leaving 34 and 339 derived members
in the hidden inventory. Rendered checks passed for 316 methods on 126
pages. Unit registration coverage reached 268/297 default and 271/300
all features. The library and seven integration targets passed 360
and 365 tests respectively. Public and private Rustdoc, all-target
Clippy, 41 migration names, csgrs library and Hypermesh fuzz bin checks,
115 review hashes, 14 scope tests, five registration checks, formatting
and staged replay passed. Full workflows were waived. General radial
ordering, winding propagation and per-face subdivision remain separate.

Local evidence branch `rustdoc-facet-cells-20261217` at
`0bc4086cce9315dcd1953cc7a1e6bf5abf60ca77` retains `docs/evidence/2026-12-17-facet-cells`
(51 files, 1,595,027 bytes, digest `dc931b24b70fffb1c6f82c45f6d2940327eea83202b8b8bc1b851dfccbd84526`).

## Hypermesh radial rings and layer continuity (17 December 2026)

Reviewed lines 1652–2380 of `crates/hypermesh/src/surface_arrangement.rs`
at `df09dc84a9e67798a29efbfe9b6bc8d57de309cc` for P6, P21 and P22. Traced the transverse
shortcut, the general half-turn order, the sign of the projected dot
product, checked contribution rows, and joins between coincident
layers. Inspected the existing two-frame permutation comparison, the
27³ rational dot checks, the component balance counterexample and
interface selection through materialization.

An empty internal edge group panicked while fetching its reference
ray. Refusing either scratch table lost the allocator diagnostic.
The parent had already joined four pairs of sides on the second
refusal. Check for an empty ring and reserve both tables before the
first join. Two new tests passed. The refusal test checks all eight
parents before reusing the same partition and scratch. It checks
sheet order, both layer boundaries and three independently expected
cell labels. Later topology failures still require discarding the
local partition.

Fourteen library declarations closed, leaving 20 and 339 derived
members in the hidden inventory. All 316 visible methods on 126
pages passed rendered checks. Expanded unit registration coverage
reached 277/299 default and 280/302 all features. The library and
seven integration targets passed 362 and 367 tests respectively.
Public and private Rustdoc, all-target Clippy, 41 migration names,
csgrs library and Hypermesh fuzz bin checks, 115 review hashes,
14 scope tests, five registration checks, formatting and staged
replay passed. Full workflows were waived. Cell winding and per-face
subdivision remain separate.

Local evidence branch `rustdoc-radial-rings-20261217` at
`93e986c5d22835100c25c066e6ef47b1204503c1` retains `docs/evidence/2026-12-17-radial-rings`
(38 files, 1,540,213 bytes, digest `3b1d40b3fffde5f3c24fc06bfe019b2212f31fa2bf3662b16ee61b8ece4ebf2c`).

## Hypermesh cell winding and compact source queries (17 December 2026)

Reviewed lines 2427–3020 of `crates/hypermesh/src/surface_arrangement.rs`
at `276b094ba837cef571205c42cafedafb35395281`, the compact query in
`crates/hypermesh/src/bvh.rs` and their consumers for P6, P21
and P22. Followed the choice of seed, isolation of failed directions,
source triangle crossings and signed transitions through nested,
transverse and disjoint components. Checked selection through the
seven-root program and the 40-operand materialization fixture.

Refusing space for incidence heads, the component queue, the seed
winding or the compact traversal stack aborted four native parent
runs. Reserve incidence, traversal, winding, visitation and compact
hit storage fallibly. Pass the ordered compact hit table directly to
the seed ray without a second candidate allocation. The public
callback query is unchanged. Retries recover the sorted 20-face list
under both compact traversal and strict replay, the selected component
of a 19-operand vector, and the tetrahedron’s two absolute winding
rows. Nine focused native tests and 17 tests in the isolated WASI
harness from the facet review passed. The latter still excludes
workspace dev dependencies that require `wait-timeout`.

Ten library declarations closed, leaving ten and 339 derived members
in the hidden inventory. Rendered checks passed on 316 methods across
126 pages. Unit registration coverage reached 292/303 default and
295/306 all features. The library and seven integration targets
passed 366 and 371 tests respectively. Public and private Rustdoc,
all-target Clippy, 41 migration names, csgrs library and Hypermesh
fuzz bin checks, 115 review hashes, 14 scope tests, five registration
checks, formatting and staged replay passed. Full workflows were
waived. Per-face subdivision remains separate.

Local evidence branch `rustdoc-cell-windings-20261217` at
`62980d8aed8e444756291ebb25c73367fc5dc525` retains `docs/evidence/2026-12-17-cell-windings`
(43 files, 1,544,536 bytes, digest `1b538d44ea34b60b7fddd21a6158570a565f79251824002937260c112314097b`).

## Hypermesh face charts, constraints and library coverage (17 December 2026)

Reviewed lines 3578–4691 of `crates/hypermesh/src/surface_arrangement.rs`
at `a998cc75df565cea1774b89eb2db065fe12c6e16` for P6, P21, P22 and P37. Traced crossing
construction, the retained line and point schedules, sorted subedges,
projection and lifting, collinear facts, constrained triangulation and
restoration of the source winding. Checked chart selection in planar
reduction and the modeling error chain.

Six new tests reproduced a lost scalar cause, two invalid table or
chart accesses, a process abort on a 12-byte triangle allocation,
a stray anonymous line and a half-inserted endpoint pair. The malformed
charts and truncated coordinate table are internal inputs. A failed lift
now preserves the actual Hyperreal problem in `TriangulationScalar`.
The tests exercise all three valid charts, zero and unresolved divisors,
unchanged triangle order and retry on both new and existing lines.

Both library builds now document 1,699/1,699 declarations, 41/41
non-derived trait members and 83/83 named re-exports. Private test
builds cover 1,848/1,848 declarations, 45/45 such members and all 83
re-exports. All 309 default and 312 all-feature unit registrations
have attached prose. Typed inventories still distinguish 339 library
and 340 test derived members without direct prose. Rendered checks
passed on 316 methods across 126 library pages and 317 across 127
test pages. The remaining 23 per build are compiler Eq internals.

The library and seven integration targets passed 372 default and
377 all-feature tests plus two doctests each. All 23 focused checks
passed in the isolated WASI harness described in the facet review.
Four modeling tests passed, including ten scalar problems through
the triangulation wrapper. Public and private Rustdoc, all-target
Clippy, 41 migration names, csgrs Clippy and private docs, Hypermesh
fuzz bin checks, 115 review hashes, 14 scope tests, five registration
checks, formatting and staged replay passed. Full workflows were
waived. This inventory does not establish coverage of every feature
subset, standalone target or file.

Local evidence branch `rustdoc-face-projection-20261217` at
`bf1240e4034499ebb24623f47b05729b9fcc6673` retains `docs/evidence/2026-12-17-face-projection`
(46 files, 1,538,648 bytes, digest `4fffe4297c8a1004984a8a616f29e6c7c875b783f94ae2deedb0d84f8e01e9db`).

## Voxelis exports and VTM flag semantics (17 December 2026)

Reviewed the re-exports in `crates/hypervoxel/voxelis/src/lib.rs`,
`crates/hypervoxel/voxelis/src/core/mod.rs` and
`crates/hypervoxel/voxelis/src/spatial/mod.rs` at
`6868dd605b278687f1b3cff32f7b8a5f82ea0c2a`. Traced the generated operations in
`crates/hypervoxel/voxelis/src/io/flags.rs` through bitflags 2.11.1
and the VTM import and export paths. Two tests added to
`crates/hypervoxel/voxelis/tests/vtm.rs` pin the existing behavior
before and after documentation changes (P35, P37). They cover all
65,536 header words, big-endian conversion, strict, retaining and
truncating construction, formatting, set operations and the difference
between looking up DEFAULT and iterating COMPRESSED.

Each configuration gained docs for 32 named re-exports. Public
Rustdoc indices match after accounting for source spans, the edited
prose, links and linked path descriptors, and item ID changes.
The private and hidden library scan counts direct attachments below.
The documented glob in the interner is separate.

| Features | Declarations | Non-derived trait members | Named exports | Rendered derived methods |
| --- | ---: | ---: | ---: | ---: |
| None | 413/413 | 62/62 | 36/36 | 26 |
| Default | 431/431 | 110/110 | 36/36 | 26 |
| VTM alone | 499/500 | 82/100 | 38/38 | 32 |
| Default and VTM | 517/518 | 130/148 | 38/38 | 32 |
| All | 563/564 | 130/148 | 39/39 | 37 |

The macro emits a private field and 18 trait members without direct
prose in VTM builds. The public and private Flags pages now explain
those items together. They remain direct coverage gaps. Derived members
are also counted separately from direct coverage.

Public and private docs, rendered checks, all-target Clippy and
30 or 31 doctests passed in each build. Library and integration
runs passed 53 tests without features and 144 with default and VTM.
The VTM target also passed five tests with VTM alone and nine with
all features. The evidence retains an initial failed check against
HTML removed by JSON generation and the successful rebuilds. Both
format checks, 115 review hashes, 14 scope tests, five registration
tests and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-voxel-flags-20261217` at
`9b14d7bb5a19d8d99ae55ea9234041977eb7d3fb` retains `docs/evidence/2026-12-17-voxel-flags`
(56 files, 1,122,254 bytes, digest `ff506d8e4564cd49307fb1c8a207a0e34ea76e17fe212e69dc05af75e601aa28`).

## Voxelis VTM record and command errors (17 December 2026)

Reviewed the P6, P35 and P37 boundary at `220069b7aa943e3456f149d591c29aa38b066703` in
`crates/hypervoxel/voxelis/src/io/import.rs`, the VTM writer in
`crates/hypervoxel/voxelis/src/io/export.rs`, the shared checks in
`crates/hypervoxel/voxelis/src/io/mod.rs`, the flag contract in
`crates/hypervoxel/voxelis/src/io/flags.rs`, node capacity in
`crates/hypervoxel/voxelis/src/interner/mod.rs` and the graph parser
and installer in `crates/hypervoxel/voxelis/src/world/payload.rs`.
Checked both command callers in `crates/hypervoxel/vtm-export/src/main.rs`
and `crates/hypervoxel/vtm-viewer/src/main.rs` and the three READMEs.

Both parent commands panicked on six corruptions apiece. The same
inputs returned InvalidData on both rebuilt binaries, preserving
the OBJ destination. A valid empty record then exported successfully.
The writer previously accepted NaN placement. It now checks the
placement before opening the file. The existing path APIs retain
panic behavior. The new stream reader propagates errors and accepts an
optional decoded byte cap. Neither command sets the cap. Decoder state,
maps and other host allocations fall outside the node pool budget.

Five regressions in `crates/hypervoxel/voxelis/tests/vtm.rs` cover
header and payload errors, every truncated prefix of two fixtures,
maximum declared length, a one-byte reader, a following record, exact
size limits, invalid placement and recovery with a second node slot.
`crates/hypervoxel/vtm-export/tests/input.rs` and
`crates/hypervoxel/vtm-viewer/tests/input.rs` check process failure
before output or graphics startup. Both passed with default features,
without defaults and with all features. The viewer's three unit tests
passed in the latter two builds. ALSA development files were unpacked
locally to link the installed runtime. No desktop session was tested.

Voxelis passed 53 tests plus 30 doctests without features, 149 plus
31 with defaults and VTM, and five and 14 VTM tests respectively
with VTM alone and all features, plus 31 doctests each. The 14 also
passed in release with VTM and memory statistics. Five legacy adapter
tests and two voxelizer command tests passed. Public and private
library docs, rendered method checks, tool private docs, all-target
Clippy, formatting, staged replay, 115 review hashes and 19 audit tests
passed. Full workflows were waived.

All seven new VTM library declarations have attached prose. The 19
bitflags gaps remain. Expanded test inventories found documentation on
both new command tests, 14/14 VTM registrations and 59/91 Voxelis
unit registrations. All 32 uncovered tests, their module and a helper
are in the voxel tree file.

Local evidence branch `rustdoc-vtm-reader-20261217` at
`21f6f3f5f1436583953d981d3abcd436a7f05338` retains `docs/evidence/2026-12-17-vtm-reader`
(59 files, 1,264,860 bytes, digest `625734a721d7d018b01c5cbf3416cc58994346699665d68396ce633f291487ee`).

## Voxel tree write regression on 32-bit hosts (17 December 2026)

Reviewed lines 761–1886 of
`crates/hypervoxel/voxelis/src/spatial/voxtree.rs` at
`7e36af171ed0dead335bfacadb30d92acc1a505e`, tracing point reads, batch masks, uniform
collapse, ownership and dirty state (P35, P37). The two checkerboards
use different domains. Direct edits leave odd sites empty and the
batch alternates two occupied materials. Both gradient fixtures leave
the x = 0 plane empty. Five shared constants now describe the original
depth, budget and materials. The zero-depth and exceptional fill cases
keep their own values.

On wasm32-wasip1 the parent could not build its tests because Criterion
enabled Rayon. With just that benchmark feature removed for WASI the
seed-17 test failed. SmallRng selected a different sequence and produced
no unchanged write. The fixed Xoshiro256++ generator reproduced every
one of the original 1,000 native tuples on both targets. Write 384
must repeat material 188 at (14, 14, 27) from write 13. The test
checks the full list of unchanged writes, root identity, reference count,
dirty state and dense readback. The independent random run remains.

Reviewed the development dependencies in
`crates/hypervoxel/voxelis/Cargo.toml` and all 649 resolved records
against `crates/hypervoxel/Cargo.lock`. The only new package is
rand_xoshiro 0.7.0. Its cached archive checksum matches both lockfiles.
Native Criterion retains Rayon. All 34 voxel tree tests passed on
WASI under Node's experimental runner and the benchmark compiled there.

Both default plus VTM and all-feature unit builds now document the same
91/91 registered tests, up from 59/91, and the tree module and helper.
The VTM build passed 149 unit and integration tests, 31 doctests and
34 rendered method checks on 16 pages. The all-feature replay ran only
the random direct edit case, with verbose tracing discarded at stdout.
Private docs, both all-target Clippy runs, root and nested formatting,
115 review hashes, 19 audit tests and staged replay passed.
Full workflows were waived.

Local evidence branch `rustdoc-tree-tests-20261217` at
`a9e7da9d88e6ce64c15db71e23004a35b7248985` retains `docs/evidence/2026-12-17-tree-tests`
(41 files, 877,998 bytes, digest `a6551dc3a5ac1c3d6fd227e9f1601083177c39b42b3abf289997313a6bd968c1`).

## WebAssembly descriptors and array ownership (17 December 2026)

Reproduced the generated binding gaps at `db8a6d6004189c24aac4d6239752023462fb6a74` for
P6 and P37. Reviewed the 16 exported types in
`src/wasm/context_js.rs`, `src/wasm/curve_js.rs`,
`src/wasm/matrix_js.rs`, `src/wasm/mesh_js.rs`, `src/wasm/plane_js.rs`,
`src/wasm/point_js.rs` and `src/wasm/vector_js.rs` against the
wasm-bindgen 0.2.126 generator, descriptor, conversion and slice code.
`src/wasm/struct_abi.md` explains class references, transfer of ownership
and failure after partial consumption. `src/wasm/enum_abi.md` explains
numeric discriminants and casting before tag matching. Both describe
the two descriptor hooks and array representations. The test in
`src/wasm/mod.rs` checks the types and function signatures without
invoking JavaScript imports on the host.

All 16 owner sections rendered on public WASM pages and on both sets
of private pages. The independent comparison matched 364 conversion
records per build. All 8,365 native all-feature and 5,184 wasm32
items matched their parent indices after accounting for spans, the
included text and Rustdoc indentation. The direct derived checker still
reports 64 methods without prose out of 541 native and 486 WASM.
32 vector ABI associated types also lack direct text. These generated
items remain visible in the reports.

A timestamp-preserving copy initially reused the parent build. Forced
a fresh optimized compilation before exercising five JavaScript programs,
four TypeScript checks and three compiled TypeScript clients. The generated
JavaScript and both declaration files were byte-identical. Of 13,629,214
bytes in the processed WASM file, 23 differed. Each was a source line
in a data segment, verified against the same source statement at its
old and new locations.

All ten host binding tests passed. All 71 registered tests in that
configuration have prose. Native and WASM Clippy, Rustdoc builds,
formatting, 115 review hashes, 30 audit tests and staged replay passed.
The whole workflow suite was waived.

Local evidence branch `rustdoc-wasm-descriptors-20261217` at
`3b73e9b07ec3547282c990482804eeb3b05e66e5` retains `docs/evidence/2026-12-17-wasm-descriptors`
(50 files, 1,046,533 bytes, digest `8b6f3730e5ca84270a3d1a468f3592f96dfd871a03fdbae49cf9244f61f77363`).

## Packaged csgrs documentation (17 December 2026)

At `e91c74b62ae83682f6323e25462e8e799b81e5b0` the include list in `Cargo.toml` omitted
`docs/csg.png`, which the documentation macro in `src/lib.rs` reads
relative to the manifest. Workspace Rustdoc had the image. Documenting
the extracted csgrs archive panicked in the macro (P35, P37). The
corrected package list adds only that file. The packaged library with
WASM enabled rendered the 205,211 original PNG bytes and all 16 binding
conversion sections.

Reviewed the unpacking, consumer resolution and Rustdoc checks in
`scripts/release-check.sh` and the procedure in `docs/RELEASE.md`.
The new regression builds public csgrs docs from the external consumer
after its lockfile and package paths have been verified. The command
failed against the original archive with the same missing-image panic.
On the corrected archive it passed on Rust 1.100.0 and 1.95.0. Both
landing pages embedded the original image. Both release documentation
fixtures passed with ambient flags isolated.

Packaged all 21 release crates with package build verification disabled
for this focused run. The offline consumer initially lacked a compatible
js-sys resolution. Normal resolution succeeded and all 21 local
dependencies resolved from the unpacked packages. Both tests used
the new lockfile. Shell syntax, formatting, 115 review hashes,
19 audit tests and staged replay passed. The full release harness,
hosted documentation and waived workflows were outside this run.

Local evidence branch `rustdoc-packaged-image-20261217` at
`cb0efa69bd1759ecbef8727625faf212af3e44b1` retains `docs/evidence/2026-12-17-packaged-image`
(30 files, 841,127 bytes, digest `28e8a1191d22392b4a2fd0659dc7557f1ec310d0f66c41027a6cad285d58fbd2`).

## csgrs modeling and assembly exports (17 December 2026)

Compared against `0f852563ef0b62e8c18f609e646022a63fddf173` for P37.
Reviewed the export declarations in `src/lib.rs`, `src/adapter/mod.rs`,
`src/curve/mod.rs`, `src/parts/mod.rs`, `src/solid.rs` and
`src/solid/cache.rs`. Checked their roles against definitions and
consumers, including the two distinct certainty types, finite adapter
outputs, sampling diagnostics, step counts, visibility evidence and
drawing limits. Documented the private cache glob at source. Rustdoc
omits that import from the inventory.

The new `scripts/test-csgrs-rustdoc.py` reproduced 100 missing named
export summaries, the uncovered curve glob and the missing inline
`PCB_MIGRATION.md` reference. The module now directs PCB authors to
the layout feature of Hypercircuit. The checker covers authored items,
export summaries, inline Markdown guide filenames and introductions
on inlined parts pages. It passed with all, default and minimal features.
The three configurations respectively have 102/102, 98/98 and 88/88
documented named exports. Direct text remains absent on 711, 331 and
248 derived members. Those are tracked separately.

All six public and hidden item indices matched after excluding spans,
including coordinates in feature traces, and the edited documentation.
Local path IDs and all path description multisets matched. Public and
private Rustdoc, library Clippy, five doctests per configuration and
30 selected all-feature unit tests passed. Formatting, 115 integration
hashes, 19 audit tests and staged patch replay passed. Full workflows
were waived.

Local evidence branch `rustdoc-csgrs-exports-20261217` at
`c5cbbad61e5f09bc130e985ecb86e951b4d19bf3` retains `docs/evidence/2026-12-17-csgrs-exports`
(31 files, 1,489,804 bytes, digest `8506145c5c962c6c7a9c9485d213eb494264ecf7c5df685c77659dfe27ced488`).

## Assembly quantity errors (17 December 2026)

At `b565756e8df74b201908c0fab6f56f927c82eb05` the November BOM findings
reproduced with positive `u64` counts in a valid two-level tree.
A parent count of two and child count of `u64::MAX` dropped a part
or showed zero steps. Two lines with the same key and quantities
`u64::MAX` and one produced a saturated flat row. The manual panicked
on addition with overflow checking and printed zero with checking off.

Reviewed the count path in `src/parts/assembly.rs`, the collection and
grouping in `src/parts/bom.rs`, table generation in `src/parts/manual.rs`
and exports in `src/parts/mod.rs` for P6, P25 and P30. The BOM and
manual now return `Result` with the existing assembly error type.
Count failures stop both reports before drawing callbacks. The project-wide
quantity follows at most one table length of stored parent links.
Zero counts and the tested replacements with missing or cyclic links
fail explicitly. Column, row and flat addition use the same checked
operation. This does not establish whole-tree integrity or bound
recursive traversal, callback work or allocations.

Updated `examples/assembly_manual.rs` and `docs/MIGRATIONS.md` for
the source change. Kept the existing report assertions. Three added
tests exercise both reporters, including the largest representable
total, merged and separate columns, callback exclusion, invalid links,
hidden lines and retry. A separate public example compared 729 count
triples against `u128` arithmetic. It matched 160 complete reports and
manual rows, 450 product errors and 119 sum errors with contributor IDs.

Minimal builds passed the 20 parts tests with overflow checking both
on and off, all 36 library tests and 36/36 registered test descriptions.
The two SVGs and Markdown from the minimal example matched the parent
byte for byte. The all-feature example and 22 parts tests passed.
Both configurations passed library and example Clippy, five doctests
each, public and private Rustdoc and the export regression. The hidden
inventories retain 248 and 711 direct derived gaps respectively.
The example runner fixture, formatting, 115 review hashes, 19 audit
tests and staged replay passed. Full workflow checks were waived.

Local evidence branch `rustdoc-assembly-counts-20261217` at
`54eb8f755eef6cc535160e0ece48586ec85ae147` retains `docs/evidence/2026-12-17-assembly-counts`
(25 files, 927,342 bytes, digest `c0fb22d3843996824af4c8a25977195f301064264afc0be800157c601bd0cfbe`).

## Assembly traversal and links (17 December 2026)

Reviewed link creation, pose traversal and bill collection in
`src/parts/assembly.rs` and `src/parts/bom.rs` at
`bf0fc1287f8cade8581f26d383ec9ff4056985fe` (P6, P19, P25, P30).
The copies preceded only that revision’s evidence rows. Reproduced
duplicate placements after inserting a cloned step and complete loss
of reachable geometry after replacing nodes, both without blockers.
On a 512 KiB Linux thread stack the old pose traversal aborted at
256 nested steps. At 1,024 both pose and bill processes aborted.

Both paths now use an explicit depth-first walk with parent, repeat
and whole-tree reachability checks. Rejected insertions leave the
table unchanged. Pose errors keep usable branches and pass blockers
on to the blueprint. Bill errors prevent row publication. The selected
exploded subtree still ignores its incoming placement. Documented
the caller impact in `docs/MIGRATIONS.md`. The work list, visited flags
and ancestor stacks require heap space. No general work, allocation
or process-stack guarantee is established.

The two deep processes completed on the original stack. Four new
tests cover cloned branches, unreachable nodes, a selected cycle and
a 1,024-step merged path with a counted leaf. Compared the complete
debug records for bills and manuals across 256 merge masks plus nine
poses on one tree. The 2,533,663 bytes matched the parent. The minimal
example’s Markdown and SVGs also matched byte for byte.

Minimal and attributed plus Hershey builds passed public and private
Rustdoc, export tests, Clippy, five doctests each and the manual example.
The minimal build passed all 40 library tests and 40/40 expanded
test documentation checks. The second build passed 26 parts tests.
Direct derived gaps remain at 248 and 265 respectively. Example
runner, formatting, 115 review hashes, 19 audit tests and staged replay
passed. Full workflows were waived.

Local evidence branch `rustdoc-assembly-links-20261217` at
`4e2ee066c93707fdb2f03bd3e76d68327e3c7d53` retains `docs/evidence/2026-12-17-assembly-links`
(29 files, 793,182 bytes, digest `9dc54d7f0c2a31d5ae83a498f033056c5991a13381cd4b0853c92eb3e28736fa`).

## Scalar and Cartesian interval exports (17 December 2026)

Reviewed exports in `crates/hyperinterval/src/lib.rs`,
`crates/hyperinterval/src/bounds.rs`,
`crates/hyperlattice-interval/src/lib.rs` and
`crates/hyperlattice-interval/src/affine.rs` against
`cf90bf52efc4038236b4f535fffa1780c410601a` for P37. Checked scalar and
Cartesian definitions including generated proposal, enclosure,
width and centered forms. Distinguished endpoint grids from integer
sets, enclosure authority from finite estimates and retained affine
parameters from Cartesian projection. Documented both crate-local
macro imports, which are absent from the JSON export counts.

With all features, direct summaries went from zero to 27/27 and
16/16. The two Cartesian forwarding imports have separate descriptions
at the outer and inner boundaries. Default and fixed builds also
covered every named export. All 12 public and hidden indices matched
apart from spans, including feature trace coordinates, and import docs.
Local path IDs and all path multisets matched. Each inlined page retained
the original introduction after the new summaries. The all-feature
hidden inventories still show 111 and 44 direct derived gaps.

All three configurations passed public and private Rustdoc, library
Clippy and respectively 32, 10 and 16 doctests for all, default and
fixed features. Rust 1.88 private builds passed with defaults and
with fixed support. Selected all-feature suites passed 24 scalar,
40 Cartesian and seven downstream Hyperlattice tests. Hyperlattice
private docs, formatting, 115 hashes, 19 audit tests and staged replay
passed. The source copies preceded only the last evidence rows.
Full workflow checks were waived.

Local evidence branch `rustdoc-interval-exports-20261217` at
`0ccfc2142aeaf4c45be9463fda552f952cec964a` retains `docs/evidence/2026-12-17-interval-exports`
(44 files, 947,222 bytes, digest `965f031c51bb2059fb93bd200816d52659c50ce2d71f87eca443b1abf7de7b90`).

## Hyperlattice exports (17 December 2026)

Reviewed the bindings in `crates/hyperlattice/src/lib.rs`,
`crates/hyperlattice/src/matrix/mod.rs`,
`crates/hyperlattice/src/error.rs` and
`crates/hyperlattice/src/trace.rs` against
`640effe16d2e8ca0bf74c496570bada4e962083d` for P37. Checked the scalar,
Cartesian, projective and arithmetic roles against definitions and
uses. Distinguished scheduling facts from geometric decisions,
point maps from enclosures and homogeneous intersection expressions
from proofs of a unique finite answer. Covered internal macro and
kernel forwarding in source separately from emitted imports.

The default named export inventory went from 0/83 to 83/83. Both
interval-only and all-feature inventories went from 1/99 to 99/99,
retaining the existing interval module alias prose. All six public
and hidden JSON indices matched after excluding spans, including
feature trace locations, and import docs. Local path IDs and path
description multisets matched. All 74 default and 89 inlined pages
in each interval build retained their original introductions. Direct
derived gaps remain at 133, 133 and 135 respectively.

All three builds passed library Clippy and public and private Rustdoc.
The all-feature build passed private documentation on Rust 1.95.0,
two doctests, 47 integration tests and 16 focused unit tests.
Hyperlimit passed five homogeneous and three point equality checks
and private Rustdoc. Formatting, 115 review hashes, 19 audit tests
and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-lattice-exports-20261217` at
`42b65fc285ecad10f623a078f422070d90aa8db3` retains `docs/evidence/2026-12-17-lattice-exports`
(33 files, 929,070 bytes, digest `9b6cb88316631ca8b7ff92364db0bc1293788660f5563dd2f461ca4b26b800df`).

## Hyperreal exports and inlined introductions (17 December 2026)

Reviewed the bindings in `crates/hyperreal/src/lib.rs`,
`crates/hyperreal/src/computable/mod.rs`,
`crates/hyperreal/src/rational/mod.rs` and
`crates/hyperreal/src/real/mod.rs` at
`73e0a4350532a54d963feacb7d81fd7674108a8c` for P37. Checked decision
certificates, structural facts, retained line quotients and filters,
precision, cooperative interruption, integer rounding and replay.
The private implementation aliases were inspected at source.

The all-feature inventory moved from 1/62 to 62/62 named exports.
Default and Serde builds each moved from 1/61 to 61/61. Both wildcard
exports have descriptions. The existing forwarding sentence for
`ScientificCase` appeared three times in the same rendered paragraph.
The first edit removed the repetitions but left inner documentation
in the public summaries. The new `scripts/test-hyperreal-rustdoc.py`
rejected both earlier builds in all three configurations. Explicit
paragraph breaks isolate 55, 54 and 54 root summaries respectively.
Checked the prior introductory text remained in the final pages with
the two surplus copies removed.

All six JSON indices matched after excluding spans, including
locations embedded in feature traces, and import docs. Local path IDs
and all path description multisets matched. Direct derived gaps remain
at 337, 249 and 274 respectively. Public and private Rustdoc, library
Clippy, 44 all-feature doctests and 40 integration tests passed, plus
the precision tests’ four child runs. Twenty downstream Hyperlattice
tests and private docs passed. Formatting, 115 review hashes, 19 audit
tests and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-real-exports-20261217` at
`3af5be22eb2c6553fb105988d8df43e3023a4524` retains `docs/evidence/2026-12-17-real-exports`
(62 files, 2,262,800 bytes, digest `12531f3e7bfefc3a0cabfaf6bbfd2b0f89a6c4fd3e244bc384b175374de4b9c2`).

## Inlined interval, lattice and modeling summaries (17 December 2026)

Rechecked P37 at `ff00ee5f789cc7d9b4383fad0b7ab2b3199d3f01` in
`crates/hyperinterval/src/lib.rs`, `crates/hyperlattice-interval/src/lib.rs`,
`crates/hyperlattice/src/lib.rs`, `src/lib.rs`, `src/adapter/mod.rs`,
`src/io/svg.rs`, `src/parts/mod.rs` and `src/solid.rs`. Rustdoc joined
each export sentence to the next forwarding or definition paragraph.
Inserted paragraph breaks on 27, 13, 89 and 67 inlined pages respectively
across the four crates. All 196 failed the initial comparison and passed
afterwards. The item descriptions retained their complete text, allowing
for whitespace. Private JSON indices matched after removing source
positions, including those in feature traces, and exactly one added
newline on each affected binding. Local path IDs and all path description
multisets matched.

Reviewed the shared check in `scripts/check_rustdoc_html.py` and its
callers in `scripts/test-csgrs-rustdoc.py` and
`scripts/test-hyperreal-rustdoc.py`. The comparison covers prose with
inline code and allows smart apostrophes as rendered on the SVG page.
`scripts/test-rustdoc-fields.py` now checks joined and separated paragraphs.
Direct module links and wildcard bindings need separate review.

All-feature public and private docs, library Clippy and 39 doctests
passed. Reran the rendered checks on all-feature Hyperreal and minimal
csgrs as well. Formatting, 115 review hashes, 31 audit tests and staged
replay passed. Full workflows were waived. Generated member gaps remain
as recorded in the preceding crate reviews.

Local evidence branch `rustdoc-inline-summaries-20261217` at
`95e28c1e4edbe482a18bd9ee9468e2e740c4b798` retains `docs/evidence/2026-12-17-inline-summaries`
(29 files, 680,243 bytes, digest `3af73b7df7570af6c596230b5cf875ef40e6e22a7ab2eba7b456e68e1837147f`).

## Individual curve export descriptions (17 December 2026)

At `f14b32f2079970303a87695bcf9cede7c246fdc7`, the `src/curve/mod.rs` glob
prefixed all 93 inlined descriptions with a sentence about constructors,
even for mesh translation, bounds and membership. Rechecked public
definitions in `src/curve/native.rs` against their exported names, feature
guards and documentation under P37. Replaced the glob with documented
bindings grouped by purpose. The summaries distinguish sampled outlines,
retained paths, decision receipts, finite projection, mesh validation
and solid regularization. Construction algorithms are unchanged.

The new `scripts/test-csgrs-rustdoc.py` checks require each public native
definition to have its own binding to the same Rustdoc ID, a unique
summary and a matching rendered introduction. The original glob failed
for all 93 names with all or default features and 86 with only curve.
Those configurations and the minimal build now pass. Every public HTML
path matched and the original HTML following the shared prefix survived
byte for byte. All eight public and private JSON comparisons matched
after expanding the old glob, accounting for its private module wrapper
in the public view, the new imports, module prose, locations and ID
renumbering. Matched path descriptors one to one, including repeated
external paths.

Public and private docs and library Clippy passed in all four builds.
The all-feature run passed five doctests and 23 native curve tests.
Formatting, 115 review hashes, 19 audit tests and staged replay passed.
Direct derived member gaps remain at 711, 331, 257 and 248 respectively.
Full workflows were waived.

Local evidence branch `rustdoc-curve-exports-20261217` at
`5cbd255230a5f22153da3ba12ce4b900c18d3850` retains `docs/evidence/2026-12-17-curve-exports`
(46 files, 1,587,093 bytes, digest `a72abb1e0df2ad48b1fb12fb2f4b6f4c5ed0075ae8b046a69883df95bccb1666`).

## STEP syntax, import and export bindings (17 December 2026)

Rechecked the P37 exchange documentation at
`43e9f0769d6183494a87902daa22da929771b80d`. Reviewed
`crates/hyperbrep-io/src/part21/mod.rs`,
`crates/hyperbrep-io/src/step/mod.rs`,
`crates/hyperbrep-io/src/step/write/mod.rs` and
`crates/hyperbrep-io/src/step/write/advanced/mod.rs` against the number
limits, source mappings, units, selected body reports, entity allocation
and oriented wire traversal. The private inventory moved from zero to
64 documented named bindings plus the advanced report glob. The 142
direct derived member gaps are unchanged.

Added repeatable module selection to `scripts/check_rustdoc_html.py`.
The original five Part 21 and 41 STEP introductions failed comparison.
The revised public summaries, metadata, page paths and retained definition
HTML passed. Both JSON indices matched apart from import docs and source
locations. Local path IDs and all path description multisets matched.

Public and private docs, all-target Clippy and all 145 package tests
including four doctests passed. Stopped a redundant draft test run.
The package reused compilation across prose edits, so forced a fresh
build of the revised sources for Clippy, doctests and 54 focused tests.
Formatting, 115 review hashes, 31 audit tests and staged replay passed.
Full workflows were waived.

Local evidence branch `rustdoc-step-exports-20261217` at
`3ebeda0d19a37a095a5d6d7f40bbfaa43e0787aa` retains `docs/evidence/2026-12-17-step-exports`
(25 files, 803,327 bytes, digest `2550aa582d4b09f0fd68530e9f0c9df37d1e49774a6ad00a315bf71591519a88`).

## Hyperspatial public export contracts (17 December 2026)

Revisited `crates/hyperspatial/src/lib.rs` at `7e4c23c3db1db8f3c07b1a9450a92d996f2ff506`
for P37. Reviewed the root bindings against evidence propagation, checkpoint
charging, atomic batches, prepared anchor identity, inverse conventions,
Mercator chart boundaries and UTM selection. In particular, numerical
certainty and coordinate accuracy are separate, poles require explicit
handling and the spherical transverse chart does not implement the full
ellipsoidal UTM projection.

All 40 named exports lacked local documentation in both native builds.
The rendered summary check failed on all 80 instances and now passes.
Both sets of HTML retained every original description and page path.
Four native Rustdoc JSON comparisons matched after excluding location
data and import documentation. Local path IDs and path description
multisets matched. Native and wasm32-unknown-unknown public and private
docs passed with default and all features. Each final private inventory
still reports 86 direct derived member gaps.

Native all-target Clippy, eight doctests and 73 library and selected
integration tests passed per configuration, including independent
projection oracles. Formatting, 115 review hashes, 19 audit tests and
staged replay passed. Broader representation workloads and full workflows
were outside the focused checks under the session waiver.

Local evidence branch `rustdoc-spatial-exports-20261217` at
`b567e2892ddc5aa17e1aee5de1624ac0aeff8b0a` retains `docs/evidence/2026-12-17-spatial-exports`
(28 files, 808,079 bytes, digest `ccc4bd7f0f1c4294c4ee4bfdfba5d11830d0a521ce915160072ff2fbb83f8a08`).

## Hypergraphics export and render boundaries (17 December 2026)

Rechecked P29 and P37 in `crates/hypergraphics/src/lib.rs`,
`crates/hypergraphics/src/geometry.rs` and
`crates/hypergraphics/src/render.rs` at `70a9ce4073775454127d925bbe1ff3f1f6b5de06`.
The previous review checked the linked definitions. The bindings
themselves lacked prose on 38 exports in each exact configuration
and nine in the renderer alone. Added summaries and checked every
local link target plus the 12 inlined pages per exact configuration.

The description of `RenderVertex64` assumed every instance came from
a lossy projection. Direct construction takes finite binary64 inputs.
The new regression compares their bits through construction and XYZ/RGB
conversion for negative zero, a value just above one and the largest
finite value. It does not exercise a live GPU.

All six public and private JSON inventories matched after excluding
locations, edited prose and aligning the alphabetized camera imports
by source. All public page paths and the inlined definition bodies
matched. The 47 direct derived gaps in both exact builds and 25 in
the renderer remain. Native all-target Clippy, public and private docs
and package tests passed with all features (40), defaults (39) and
no defaults (17). Formatting, 115 review hashes, 19 audit tests and
staged replay passed. Full workflows were waived. The separate camera
domain review is investigating terminal comparison qualification.

Local evidence branch `rustdoc-graphics-exports-20261217` at
`daef3e19b91c612e1f889c038ac758def59407fe` retains `docs/evidence/2026-12-17-graphics-exports`
(37 files, 691,648 bytes, digest `41ef3e1d588b61f36c2736cb608bf65f937ffc3e75d26e90ebb08749ce7bdd0b`).

## Camera order at the approximate terminal (17 December 2026)

Reproduced on `62829069e701c3e7e2c81c226ac1c6409f86d297` in
`crates/hypergraphics/src/camera.rs`. By sine addition,
`sin(e + 1) - sin(e) cos(1) - cos(e) sin(1) + 2^-1074`
is positive. With the selected expression order Hyperlimit could not
certify the comparison against zero. Its authorized terminal reported
approximate equality. The camera discarded that qualification and
returned `InvalidCameraParameter` for zoom, near distance in both
projection calls, far distance one such increment above near, and a
field of view one increment below π. The strict probes all reported
indeterminate order.

For P6, P8, P9 and P29 the shared comparison now requires certified
order before deciding a strict domain condition. Any terminal result
returns `IndeterminatePredicate` with the comparison site, refinement
need and actual stage. This applies even if a terminal were to yield a
nonzero sign. No approximate decision enters camera state. Binary64
checks remain separate. The regression checks failed mutation, both
order policies, strict retry, exact rejection and valid zoom. Updated
`crates/hypergraphics/src/error.rs`, `crates/hypergraphics/README.md`,
`crates/hypergraphics/CHANGELOG.md` and `docs/MIGRATIONS.md` for callers.

All-target Clippy and public and private docs passed in three builds.
Package tests passed with all features (41), defaults (40) and the
renderer alone (17), plus seven example tests. The downstream Hypermesh
UI passed twelve tests and three separately enabled software EGL tests.
Private inventories retained 47, 47 and 25 direct derived gaps. Formatting,
115 review hashes, 19 audit tests and staged replay passed. Full workflows
were waived.

Local evidence branch `rustdoc-camera-order-20261217` at
`db9192df5bdfdf08619ddec80807296671b59ce2` retains `docs/evidence/2026-12-17-camera-order`
(22 files, 660,007 bytes, digest `0c55bafb504f524638253262f87f8650d741ff7a742bea4053e1ca70f6e03c55`).

## Hyperevolution search and replay exports (17 December 2026)

Rechecked `crates/hyperevolution/src/lib.rs` at
`f1d933ca73559e683180c211544f848e327eabc5` for P37. Checked the public
names against replay ownership, cache labels, surrogate qualification,
fitness comparison, candidate identity, pair counting and the limits of
tree validation. Evaluation has a separate division diagnostic under
review. Both native configurations lacked all 56 export descriptions.
All now have attached summaries. Checked the 55 linked definitions
and the inlined scalar description in each build.

All four JSON indices matched after removing positions and import
documentation. Local path IDs, all path description multisets and
rendered page paths matched. Both builds still have 160 direct derived
member gaps. Public and private docs, all-target Clippy, 40 all-feature
and 39 default tests including doctests passed. Formatting, 115 review
hashes, 19 audit tests and staged replay passed. Full workflows were
waived.

Local evidence branch `rustdoc-evolution-exports-20261217` at
`8cbae0c39ebd313159aadc545d8f7256e83a2016` retains `docs/evidence/2026-12-17-evolution-exports`
(26 files, 751,584 bytes, digest `96e170aafe8dc9afcbb87a9c1747fef38aff4e5ce663ff205d5406f921d6c459`).

## Hyperevolution division diagnostics (17 December 2026)

At `2242d89f252d7f3fb7a4a972fa4e64aa56124602` the shared evaluator in
`crates/hyperevolution/src/gp.rs` discarded the scalar error in both
dense and sparse calls. Reproduced four `UnsupportedDivision` results
using an explicit zero and the sine addition identity for e and 1.
Hyperreal left the latter zero unresolved at its division sign limit.

For P6 and P37 evaluation now maps a proved zero to `DivisionByZero`
and retains every other scalar cause in `DivisionFailed` and through
`Error::source`. Exhaustive matches need the new variant. Kept the
deprecated diagnostic for one release. Updated `docs/MIGRATIONS.md`,
`crates/hyperevolution/README.md` and `crates/hyperevolution/CHANGELOG.md`.
The regression in `crates/hyperevolution/tests/fitness.rs` checks both
divisors, a zero numerator, nested propagation, missing input precedence,
batch isolation and a successful retry.

All-feature and default tests passed (41 and 40), along with all-target
Clippy, public and private documentation and the fuzz manifest check.
Both private inventories still report 160 direct derived member gaps.
WASI passed 33 tests under Node. Formatting, 115 review hashes, 19
audit tests and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-gp-division-20261217` at
`3bcc58a4474b3923226b982d4e1d97455852cd11` retains `docs/evidence/2026-12-17-gp-division`
(19 files, 675,012 bytes, digest `848532ad8f1c467f4b23681d2bc62430145ae3ff40b1cb06a7c3f741ef1a07de`).

## Fitness interval admission in exact search (17 December 2026)

At `9718cc8a4ed49eaf3d7096cbdf51f4df1dd942e6` both Hyperevolution selectors
returned a winner for a sole accepted interval with reversed endpoints
or unresolved endpoint order. On an empty genome hill climbing reported
a local optimum with one scan or budget exhaustion with zero scans.
The recorded probe used [1, 0] and a symbolic zero from sine addition.

For P6, P9 and P37 reviewed `crates/hyperevolution/src/fitness.rs`,
`crates/hyperevolution/src/search.rs` and `crates/hyperevolution/src/lib.rs`.
Selection checks a sole interval after identity and replay checks.
Interval comparisons retain reversed bounds for search while the public
`compare_total` continues to report unknown order in that case. Mixed
families remain incomparable. Hill climbing checks the starting interval
even when no neighbor can be visited. Accepted history records replay,
which alone cannot certify an enclosure. First improvement may still
take a certified later move. Best improvement cannot bypass a malformed
eligible interval. Updated `crates/hyperevolution/README.md`,
`crates/hyperevolution/CHANGELOG.md` and `docs/MIGRATIONS.md`. Exhaustive
matches on both search enums need `InvalidIntervalBounds`.

The new cases in `crates/hyperevolution/tests/fitness.rs` include a
dispatch count check. Discarded the original shared-target baseline
after observing library reuse. The isolated baseline counted five
rational comparisons for two separated intervals and zero for one
entry. The revised paths use five and one respectively. Default and
all-feature tests passed (43 and 45) plus 37 under WASI. All-target
Clippy, public and private documentation, 56 export checks in both
builds, fuzz Clippy and 256 instrumented runs passed. Both private
inventories still report 160 direct derived member gaps. The benchmark
completed four workloads. No comparative performance claim. Formatting,
115 review hashes, 19 audit tests and staged replay passed. Full
workflows were waived.

Local evidence branch `rustdoc-fitness-bounds-20261217` at
`6365aed8f660c8d1cdff382792494711064677e0` retains `docs/evidence/2026-12-17-fitness-bounds`
(31 files, 725,296 bytes, digest `c029e83e12d6da7ac789f3fc01d772d949b6eaa79b3f602e811068a6fe31aa86`).

## Hyperparts root exports (17 December 2026)

Reviewed the 143 bindings in `crates/hyperparts/src/lib.rs` at
`f93735f5b6e3b0c43b0b5de4674e983dada28e02` for P37. Checked the generated
identifier types, source and assertion records, imported pin roles,
voltage checks, geometry authority, physical readiness, manufacturing
claims, family ranking and evidence passed to other domains. The
domain-specific query structs express requests. The graph evaluates
the constraints of `PartQuery`. The width of the ranking accumulator
needs a boundary check.

The original inventories found no attached summaries on these bindings.
Both builds now pass the 142 definition link checks and the inlined
scalar introduction check. Four public and private JSON comparisons
matched excluding locations and import documentation. Local path IDs,
all path description multisets and rendered page paths matched. Both
private inventories retain 524 direct derived member gaps.

All-target Clippy, public and private docs, 50 all-feature and 48
default tests including the doctest passed. Formatting, 115 review
hashes, 19 audit tests and staged replay passed. Full workflows were
waived.

Local evidence branch `rustdoc-parts-exports-20261217` at
`f97135a8c503f2e74e32fa07a4c86198f8a7b5db` retains `docs/evidence/2026-12-17-parts-exports`
(26 files, 1,187,528 bytes, digest `ee00e4bed7ef862b6b6da2cc469334ea653903e1fadbf5420b313cd56bff26b1`).

## Hyperparts query score range (17 December 2026)

At `b939f074f942f93b6b829104ba42de5e44c138a1`, adding ten points to the
score of 214,748,364 prior name matches overflowed the signed 32-bit
result. Reproduced in a public score calculation and by seeding the
actual accumulator in `crates/hyperparts/src/graph.rs` with that prefix.
The probes avoided allocating the full query and its evidence.

For P6 and P37 `QueryCandidate::rank` in `crates/hyperparts/src/query.rs`
now uses `isize`. Each constraint occupies at least ten bytes on the
tested targets and contributes at most ten points. A constraint vector
is limited to `isize::MAX` bytes. The test in
`crates/hyperparts/tests/part_graph.rs` checks the maximum possible
vector length against the observed weight, repeated matches, retained
notes and family ID order. With the same seed both families now score
2,147,483,650. This bound concerns score arithmetic only. Evidence
storage still scales with the query and result size.

Updated `crates/hyperparts/README.md`, `crates/hyperparts/CHANGELOG.md`
and `docs/MIGRATIONS.md` for explicit integer conversions and query
scope. All-feature and default tests passed (51 and 49), plus four
example tests, the quick start and 48 WASI tests. Both public and
private docs and all-target Clippy passed. Both private inventories
still have 524 direct derived member gaps. The fuzz package ignores its
lockfile. After a locked check failed without it, generated a temporary
lock offline and passed the locked check and fuzz Clippy. The benchmark
completed eight workloads without a comparative claim. Formatting,
115 review hashes, 19 audit tests and staged replay passed. Full
workflows were waived.

Local evidence branch `rustdoc-query-rank-20261217` at
`c45da3dbd84cda04f46665b5229b66f4f337a993` retains `docs/evidence/2026-12-17-query-rank`
(28 files, 850,157 bytes, digest `e70dd7e0a73f259bad2f545b3cf88c92092537007597b41046e66358d161b900`).

## Hyperphysics root bindings (17 December 2026)

Rechecked `crates/hyperphysics/src/lib.rs` at
`bbb00ff3eb96e7f69ee608a02630ce1538aab900` under P37. Matched the root
names to their owning reports and consumers, including caller-supplied
mesh closure and winding, unnormalized plane numerators, GJK limits and
partial evidence, material scope, velocity-first Euler replay, single
fluid snapshots, field and thermal models, cure margins and the
distinction between a residual and a strict inequality certificate.

Both native configurations lacked 110 of 113 attached summaries.
The two inlined types also shared a paragraph with their definitions.
All 113 passed the final checks in each build. Checked that only a
paragraph break changed in each inlined introduction. Rustfmt sorted
six property bindings. After translating those import IDs and order,
four JSON indices matched apart from source positions and import
documentation. Local path IDs, path description multisets and HTML
page paths matched. Two draft comparison scripts failed on the order
change and a variable collision. The archived normalized check passed.

All-target Clippy, public and private docs, 136 all-feature tests and
123 default tests passed. Private inventories still show 355 and 344
direct derived member gaps respectively. Formatting, 115 review hashes,
19 audit tests and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-physics-exports-20261217` at
`cfaa1af038d9864995e7ef824dd0097d92fc4270` retains `docs/evidence/2026-12-17-physics-exports`
(30 files, 1,070,608 bytes, digest `9a400b5b8cc363587bdc9eb29b1eb22e4382e7c43253c8ca23d18eb606e1edd5`).

## Hypersdf field and preview exports (17 December 2026)

On `cb6364000d1280de46c0da6afc816c70e3c6352f`, reviewed the root in
`crates/hypersdf/src/lib.rs` with re-exports in
`crates/hypersdf/src/enclosure.rs` and
`crates/hypersdf/src/hypervoxel_adapter.rs` for P37. Traced primitive
and symbolic fields, independent metric and predicate status, unnormalized
normal directions, loss during sampling, edge uniqueness, contour proposals,
native cover semantics and transport into a voxel frame. The public
mutation boundary of contour readiness needs further checks.

All 330 binding instances lacked summaries. The rendered introduction
guard failed on 312 pages. It now passes, including the second layer of
docs on voxel enclosures and the separate subdivision pages. Checked
the linked root entries as well. Retained HTML bodies and page paths
matched. All eight public and private JSON indices matched after mapping
the import order change in the combined build and excluding source
locations and import documentation. Local path IDs and all path
description multisets matched.

| Features | Documented bindings | Direct derived member gaps | Tests passed |
| --- | ---: | ---: | ---: |
| Default | 74 | 237 | 178 |
| Voxel adapter | 76 | 237 | 187 |
| Enclosure program | 85 | 254 | 212 |
| All | 95 | 264 | 244 |

All four builds passed all-target Clippy and public and private docs.
WASI passed 114 tests across the library, adversarial and torus targets.
Release csgrs diagnostics passed all five metaball and nine SDF/TPMS
tests. Stopped the redundant debug run in the fifth metaball test
after both release targets passed.
Formatting, 115 review hashes, 19 audit tests and staged replay passed.
Full workflows were waived.

Local evidence branch `rustdoc-sdf-exports-20261217` at
`99832d73fe38daa3f0dc94377c6d21530bc2b07a` retains `docs/evidence/2026-12-17-sdf-exports`
(46 files, 1,567,698 bytes, digest `95900eee17f7bc90c69ce6242b501696450ae93b1e0f8e5f6389c1d29215ebbc`).

## Contour validation inputs (17 December 2026)

On `ceb869b8d0e3cdcfa14992fdbeafbc822d93fd1e`, eight edited Hypersdf reports
passed the validation handoff. These included sampled signs, a finite
difference projection and an unresolved sphere inside a single cell
after clearing top-level diagnostics. Exact plane reports still passed
after dropping the cell, normal, candidate, Hermite term or root parameter.

For P6, P8, P9, P19 and P37 reviewed `crates/hypersdf/src/dual_contour.rs`
and `crates/hypersdf/src/gradient_contour.rs`. Gradient proposals always
require further work. Dual readiness now scans sample and cell records
and forward grid edges. It checks retained nonzero signs, dimensions,
indices, local status and constraint correspondence in construction
order. It compares structural copies without new numerical decisions.
It cannot certify that a caller supplied true values or prove mesh
topology. Authentication after edits still requires source replay.
Updated `crates/hypersdf/README.md` and `crates/hypersdf/CHANGELOG.md`.

`crates/hypersdf/tests/contour_evidence.rs` retains the eight regressions,
invalid addresses and summaries, and a plane with nine distinct edges
serving sixteen constraints. A complete term from another cell fails.
Default and all-feature tests passed (181 and 247), plus 125 WASI tests.
All-target and fuzz Clippy passed, as did 256 instrumented runs per
contour target. Public and private docs passed with 237 and 264 direct
derived member gaps respectively in the default and all-feature
inventories. Formatting, 115 review hashes, 19 audit tests and staged
replay passed. Full workflows were waived.

Local evidence branch `rustdoc-contour-admission-20261217` at
`cedf31f15001218fb83fe3b27323176105c7f42b` retains `docs/evidence/2026-12-17-contour-admission`
(21 files, 769,737 bytes, digest `286f6a1c60c825687fdaae82806352fb204ea1b8a9ff930e0032e308c912885a`).

## Finite preview storage (17 December 2026)

At `c2c6bb8e4c89b300d8dc4c32b4ee0224bb67b91d` a public Hypersdf sample
containing NaN passed its structural check. A declared binary32
sample could also store an arbitrary binary64 number. Reviewed
`crates/hypersdf/src/sampling.rs` and the mesh, contour and csgrs
diagnostic consumers under P6, P9, P19 and P37. The pass that counts
missing values now also requires finite present values and lossless
binary32 round trips for widened binary32 rows. It does not recompute
strict signs from approximations.

`crates/hypersdf/tests/adversarial.rs` checks NaN, both infinities,
finite range and precision loss, subnormals, missing data and
the smallest positive binary64 number. Lowering the last to binary32
yields zero while the point stays exact and its sign count positive.
Corrected `crates/hypersdf/README.md` and `crates/hypersdf/CHANGELOG.md`.
The guide also separates field CSG at a tangency from regularization and
allows interval widening. The existing tangent-spheres case checks the
boundary. A new check in `crates/hypersdf/tests/readme.rs` caught the
missing enclosure feature row.

Default and all-feature runs passed (184 and 250) with both examples,
130 WASI tests and 21 release csgrs SDF diagnostics. Both all-target
Clippy runs, public and private docs and fuzz Clippy passed. Private
inventories retain 237 and 264 derived member gaps respectively.
Ran 256 instrumented inputs per contour target and the fixed scalar
representation matrix. Formatting, 115 review hashes, 19 audit tests
and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-preview-storage-20261217` at
`621d19cf9c1a0aa0709f5a3579d7d48229f263fe` retains `docs/evidence/2026-12-17-preview-storage`
(23 files, 771,037 bytes, digest `a5f27354dae57ae73fc7907d85445b78431d24923d4ecab4a21e013d02600779`).

## Hypersdf adversarial test coverage (17 December 2026)

At `0c650026f5ed656987f2a16a94399148aa26e375`, only seven of the 53 expanded
bodies in `crates/hypersdf/tests/adversarial.rs` had descriptions.
The crate and two integer constructors lacked direct prose. For P9,
P19 and P37 read the 22 generated cases and 31 fixed checks, including
the strict and terminal controls in
`crates/hypersdf/tests/support/uncertainty.rs`. Added independent
expectations for the arithmetic and affine fields, squared residuals,
gradient and normal vectors, exact and projected plane centers, shifted
intervals and grid order. Kept the comparisons with scalar queries.

The same names now have 53/53 documented bodies in both default and
combined builds. Confirmed all 11 in
`crates/hypersdf/tests/contour_evidence.rs` and all three in
`crates/hypersdf/tests/readme.rs` as well. All three private harness
inventories have direct prose throughout. Each native run passed
67 tests and all-target Clippy. WASI passed 130 cases including these
three suites. Formatting, 115 review hashes, 19 audit tests and staged
replay passed. Full workflows were waived.

Local evidence branch `rustdoc-sdf-adversarial-20261217` at
`7e4226319bc4c5503c017f89ae08d8315bbd2ef8` retains `docs/evidence/2026-12-17-sdf-adversarial`
(41 files, 569,859 bytes, digest `9f275826751a55b9ec979e09318aac61293c61b5fadc074926686b16de4fda36`).

## Dual contour grid steps (17 December 2026)

At `f524316520f973e3a249856f20f99dc2dfa8e330` a grid collapsed along y
reported four exact edge crossings for the plane x = 1 with only
two distinct positions. It had no blockers and passed validation
readiness. For P6, P8, P9, P19 and P37 reviewed
`crates/hypersdf/src/dual_contour.rs`, `crates/hypersdf/src/sdf.rs`
and the index direction in `crates/hypersdf/src/lib.rs`.

With a retained field on a complete grid large enough for cells,
record the first step lacking a nonzero proof after the existing
queries. Recheck the mutable step at handoff. Structural nonzero
knowledge suffices, with strict comparison for unknowns. Preserve
axis, refinement request and stage for undecided steps. Retain
descending grids and positive pitches below binary32 range. Updated
`crates/hypersdf/README.md`, `crates/hypersdf/CHANGELOG.md` and
`docs/MIGRATIONS.md`. Exhaustive blocker matches need
`ZeroGridStep` and `UndecidedGridStep`.

`crates/hypersdf/tests/contour_evidence.rs` covers all three cases.
`crates/hypersdf/tests/dispatch_trace.rs` counts three structural
nonzero checks at integer handoff and one nonzero then one zero on
collapse, without a numerical comparison. All 20 expanded tests
and their ordinary private harness items have direct descriptions.
Default and all-feature tests passed (187 and 254), with 139 WASI
tests. Both all-target Clippy runs, public and private docs, 74 and
95 export checks, fuzz Clippy and 256 instrumented runs per contour
target passed. The 238 and 265 direct derived member gaps include
one extra compiler-generated `Eq::assert_fields_are_eq` for the
blocker payloads. Formatting, 115 review hashes, 19 audit tests
and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-contour-grid-step-20261217` at
`e2f853d739fdda883800c75a3d3dc73f0fdef14e` retains `docs/evidence/2026-12-17-contour-grid-step`
(35 files, 858,657 bytes, digest `206ce616c985506f0106ad2c1dfe7d81d5c325813acbb2c8e2c13b60461006f0`).

## Hypervoxel export introductions (17 December 2026)

At `d87f746fbd85399c0c598b81015f97c04e0368d1`, revisited the flat vocabulary in
`crates/hypervoxel/src/lib.rs` against the earlier carrier, query and
scheduler reviews. P37 covers every individual export in the combined
build. Checked address levels, sparse and compressed storage, material
and field lookup, integer paths, half-space and triangle intake, prepared
parity schedules, boundary policy and output qualifications. The signed
distance adapter uses signed storage for a nearest-site distance, zero
at occupied sites. Direct tests of that convention remain to add.

| Build | Named exports | Direct derived member gaps | Tests passed |
| --- | ---: | ---: | ---: |
| Default | 172 | 584 | 145 |
| Hypermesh adapter | 173 | 584 | 150 |
| Interval enclosure | 173 | 586 | 150 |
| Legacy Voxelis | 174 | 584 | 150 |
| All | 176 | 586 | 161 |

All 868 binding instances lacked summaries and failed the rendered
introduction check. Attached and rendered summaries now pass. Compared
every public page body for these bindings after removing the added
paragraph, and every page path. Ten public and private JSON indexes
matched apart from source positions and import documentation. Local
path IDs and all path description multisets matched.

All five builds passed all-target Clippy, public and private docs.
Cargo emitted existing warnings about unused workspace entries and
duplicate homepage URLs. WASI passed 59 tests and downstream Hypersdf
passed 23 voxel adapter tests. Workspace and nested formatting, 115
review hashes, 19 audit tests and staged replay passed. Full workflows
were waived.

Local evidence branch `rustdoc-voxel-exports-20261217` at
`d4c0e9ef100d414b1baf192f28e63d6e22c8e7f6` retains `docs/evidence/2026-12-17-voxel-exports`
(51 files, 3,034,779 bytes, digest `76cc3868a5834b1620bbc635054d9d648137d995edec06a2b67b4ff2bf88e109`).

## Hypervoxel workspace metadata and guide (17 December 2026)

Cargo 1.100 rejected the all-feature check with build warnings denied
at `4456314e84c18f1a0f63a9ce8a3adcafb4b5899e`. The feature-table test also
failed for interval enclosures. For P37, removed unused dependency
aliases and unconsumed package defaults from
`crates/hypervoxel/Cargo.toml`. Removed the homepage duplicating the
repository in `crates/hypervoxel/voxelis/Cargo.toml` and
`crates/hypervoxel/voxelis-memory/Cargo.toml`. All 649 frozen package
records, nine workspace members and the resolution matched after
normalizing checkout roots and those two homepage values. The nested
lockfile matched byte for byte.

Reviewed `crates/hypervoxel/README.md` against the optional exports and
`crates/hypervoxel/src/voxelis_adapter.rs`. Legacy byte import maps
nonzero values to material IDs. The caller retains any sampling history.
In `crates/hypervoxel/src/distance.rs` the signed preview stores
distance to a site in a signed integer. Even at the center of a filled
block the sample is zero. `crates/hypervoxel/tests/cell_evidence.rs`
now checks interior and exterior values, no sites and a qualified
site outside the query. `crates/hypervoxel/tests/readme.rs` checks
the four optional feature rows.

The Cargo warning regression passed, as did 163 all-feature tests,
11 default regressions, 38 WASI tests, all-target Clippy and both
documented examples. All 11 expanded tests and their private harness
declarations have prose. Hypervoxel public and private docs passed
in both configurations with 584 default and 586 combined direct
derived member gaps. Private docs for both Voxelis libraries passed.
Formatting, 115 review hashes, 19 audit tests and staged replay
passed. Full workflows were waived.

Local evidence branch `rustdoc-voxel-manifests-20261217` at
`5abd1d316ff8c1d1748308c34c77c5f4c1951c9c` retains `docs/evidence/2026-12-17-voxel-manifests`
(29 files, 876,968 bytes, digest `7963de74749e6a2fbe28281454499c08c159b3c7c98adfa2f7c54971230d0984`).

## Hyperlimit predicate re-exports (17 December 2026)

At `3d42b29c647cc7c10e814b64c6e3c46e856388b7`, P8, P9 and P37 apply to the
policy aliases in `crates/hyperlimit/src/lib.rs` and their intermediate
imports. Reviewed the sign conventions, ordered inputs, squared and
ordinary radii, conservative support tests, caller-associated evidence
and report paths that lose certainty. Revisited the binding chains in
`crates/hyperlimit/src/orient.rs`, `crates/hyperlimit/src/plane.rs`,
`crates/hyperlimit/src/geometry/mod.rs`,
`crates/hyperlimit/src/geometry/homogeneous.rs` and
`crates/hyperlimit/src/geometry/point.rs`. Included the internal recorder
in `crates/hyperlimit/src/trace.rs`. Rustdoc repeated the glob summary in
`crates/hyperlimit/src/batch.rs` three times per parallel function body.
Each now has one copy in its own paragraph. The legacy support constructor
also separates its summary from its defining text.

| Build | Binding count | Missing before | Root introductions checked | Tests passed |
| --- | ---: | ---: | ---: | ---: |
| Default | 379 | 376 | 303 | 406 |
| No defaults | 379 | 376 | 303 | 406 |
| All | 392 | 388 | 315 | 423 |

The 1,140 missing binding summaries and 909 failed introductions now pass.
Checked metadata, defining text, links and public page paths. Six public
and private JSON indexes agreed after accounting for import documentation,
source positions and import order and IDs. Each build still reports 348
derived members without direct prose. All three passed all-target Clippy
and public and private docs. WASI passed 281 tests with the private policy
panic test ignored. Hypersdf passed 58 downstream tests. Formatting,
115 review hashes, 19 audit tests and staged replay passed. Full workflows
were waived. The convex boundary limitations remain separate findings.

Local evidence branch `rustdoc-limit-exports-20261217` at
`f342c902ad43f73625f89f009bdf218bc9083ae1` retains `docs/evidence/2026-12-17-limit-exports`
(37 files, 2,248,613 bytes, digest `ac1e7fce294762691229595eb0ed25c234821fefd44f3004d5fbe59bd6e71b13`).

## Convex boundary witnesses (17 December 2026)

At `86d14b289da1536ce9234f222f2c0867a9595e77`, reproduced the repeated closing
point and constant plane limitations from the earlier convex review.
A third test obtained Exact/Structural Boundary at the origin when the
normal's zero status was unresolved. The same problem occurred for a
zero projection axis in a general support slab. Four regressions failed.

For P8, P9 and P11, a tight affine inequality contributes boundary
contact only when its linear part is nonzero. A nonconstant tight
inequality excludes points arbitrarily close to the query. With finitely
many strict nonconstant inequalities a sufficiently small open ball
still satisfies them. Satisfied constants have no effect. An ordered
convex polygon with nonzero area uses the same argument for its directed
edges. Empty lists retain the established Degenerate result.

Reviewed `crates/hyperlimit/src/predicates/convex.rs` and the point path
in `crates/hyperlimit/src/predicates/dop.rs` against
`crates/hyperlimit/src/classify.rs`. Reused coordinate equality and
receipt conjunction. An unresolved collapse check can be superseded by
a nonconstant contact or exclusion. A required unresolved check propagates.
The dispatch test requires zero endpoint checks at the ordinary square
center and one with an explicit closure or two incident edges at a corner.
Box projection contact remains a separate conservative relation.

Extended the interval oracle in `crates/hyperlimit/tests/adversarial_props.rs`
and checked explicit and point-built bounds in
`crates/hyperlimit/tests/support_dop.rs`. All four regressions now pass.
Native all-feature, default and no-default suites passed 428, 410 and
410 tests respectively, with all-target Clippy and public and private
docs. All 309 expanded tests have prose. Each library build still has
348 derived member gaps. WASI passed 321 with one panic test ignored.
Hypersdf passed 58 downstream tests. The invariant fuzzer ran 256 cases
and the convex Criterion workload passed in test mode. No timing claim.
Formatting, 115 review hashes, 19 audit tests and staged replay passed.
Full workflows were waived.

Local evidence branch `rustdoc-convex-boundaries-20261217` at
`6e7ff13c5f8097ce75d9a8dabb5993afd6565e53` retains `docs/evidence/2026-12-17-convex-boundaries`
(46 files, 1,224,430 bytes, digest `fbebcd5090f2fdff1ea40a4ca4ca220cfc304b39a215c6a07ee4664fc6159132`).

## Hypersolve expression program exports (17 December 2026)

At `2f0b6ea1dd98fac6f27df6947e6cc53606655afd`, P9, P19 and P37 apply to the
public graph and enclosure bindings in `crates/hypersolve/src/expression_program.rs`.
Checked original output guards, inverse and QR evidence, estimate failures,
Jacobian regularity and matrix order. Reviewed the intermediate bindings
in `crates/hypersolve/src/expression_program/coordinates.rs`,
`crates/hypersolve/src/expression_program/dyadic.rs`,
`crates/hypersolve/src/expression_program/taylor.rs`,
`crates/hypersolve/src/expression_program/taylor/model.rs`,
`crates/hypersolve/src/expression_program/taylor/model/affine.rs` and
`crates/hypersolve/src/expression_program/taylor/model/polynomial.rs`
against parameter matching, exact coefficients, residual identity,
empty products and replay. Both names of the shared range type remain.

| Features | Binding instances | Public pages | Derived member gaps | Tests passed |
| --- | ---: | ---: | ---: | ---: |
| expression-program | 5 | 5 | 1,484 | 747 |
| taylor-combination and qr-coordinates | 68 | 33 | 1,550 | 853 |
| All | 84 | 40 | 1,593 | 898 |

All 157 attachment and 78 introduction failures now pass. Compared
public descriptions, defining bodies, page paths and six public and private
JSON indexes. Only binding prose, source positions and import ordering
and IDs changed. The remaining 584 named gaps are outside these modules.
Each build passed public and private docs, all-target Clippy, library,
program integration and doc tests. WASI passed 40 tests and Hyperdynamics
passed 60. Formatting, 115 review hashes, 19 audit tests and staged replay
passed. Full workflows were waived.

Local evidence branch `rustdoc-solve-exports-20261217` at
`9d42adae421f0280823e19bde560a2db0e65c54d` retains `docs/evidence/2026-12-17-solve-exports`
(40 files, 5,853,730 bytes, digest `7a7ae3256d438c95fd3a4ae5a6131d1a5f1540521b892300ecbe5971b22f6839`).

## Hypersolve field and root bindings (17 December 2026)

At `f0f79e077111a2feff6bcbcb6ccb857ad26886fc`, the crate overview described an
iterative skeleton. Updated `crates/hypersolve/src/lib.rs` to distinguish
solving, proposal, candidate and domain checks, selected roots and
synchronous accounting. For P8, P9, P19 and P37 reviewed the root sign
aliases, the internal chain and endpoint exports in
`crates/hypersolve/src/root_sign.rs`, and the subresultant path through
`crates/hypersolve/src/integer_interpolation.rs` and
`crates/hypersolve/src/algebraic_fiber.rs`. Checked count failure versus
zero, singleton preconditions, endpoint ownership and retained coefficients.

The related imports in `crates/hypersolve/src/bivariate_topology.rs`,
`crates/hypersolve/src/curve_substitution.rs`,
`crates/hypersolve/src/ordered_field_resultant.rs`,
`crates/hypersolve/src/ordered_field_roots.rs`,
`crates/hypersolve/src/recursive_quadratic_field.rs` and
`crates/hypersolve/src/selected_polynomial_field.rs` cover vertical
content, multiplicity, basis order, projection, work limits and field replay.
Rustdoc displays a module link for the represented-root glob. Checked both
the overview and glob links and 44 documented public targets. The glob
description itself is present in JSON.

Default and combined builds each failed 34 attachments and 40 inlined
introductions before the change. Both now pass. Compared page paths and
defining bodies, the 12 overview links and four JSON indexes excluding
source positions, overview and binding prose. Each still has 551 named
gaps. Derived gaps are 1,455 and 1,593. Public and private docs, all-target
Clippy and 866 and 874 library, selected integration and doc tests passed.
WASI passed 67 cases. Hypercurve passed 40 with default features. The
fiber incidence target ran zero tests there and passed 56 with SVG enabled,
including fresh-process replay and further operations. Formatting,
115 review hashes, 19 audit tests and staged replay passed. Full workflows
were waived.

Local evidence branch `rustdoc-solve-fields-20261217` at
`87e965d258a10432618e0878821b4268d518e764` retains `docs/evidence/2026-12-17-solve-fields`
(32 files, 3,533,611 bytes, digest `82b9857a3d2517b9400fc4e8c2f564caec85f8ca086f692c1198b7af83c845d4`).

## Hypersolve root exports and quick start (17 December 2026)

At `bfc40ae02bf3964a8deefb58d70c762a48a389c8` all 551 linked root exports in
`crates/hypersolve/src/lib.rs` had documented destinations and no
binding descriptions. Reviewed these paths for P8, P9, P19 and P37.
Covered work and cancellation, proposal and residual checks, sparse
replay, sketch builders and diagnostics, exact algebraic systems,
selected parameters, enclosures and failure evidence. Added source
and JSON descriptions. Rustdoc links to the definitions from the
index. Reviewed the eight aliased modules in
`crates/hypersolve/src/sketch_builders.rs` and updated their summaries.

`scripts/test-hypersolve-rustdoc.py` rejected 551 missing descriptions
in each base configuration and passes on both updated builds. It also
rejected a wrong sketch link and a missing page. Checked the public
import paths through intermediate modules. Extended
`scripts/check_rustdoc_html.py` and `scripts/test-rustdoc-fields.py`
to compare linked code spans by visible text. Both builds preserved
551 destinations and 543 definition bodies. Checked the eight rendered
module introductions and compared four JSON indexes excluding positions
and the intended prose. All 594 default and 678 combined imports have
descriptions. The inventories still report 1,455 and 1,593 generated
trait members without local prose.

The existing test in `crates/hypersolve/tests/readme.rs` failed on
the base and both initial test runs. Restored the two Rustdoc comments
from `crates/hypersolve/examples/basic.rs` to the marked example in
`crates/hypersolve/README.md`. Updated its review hash. Both example
runs passed. Default library, 26 integration targets and doctests passed
869 cases. The full all-feature package passed 2,024. Also passed
39 WASI and 28 downstream Hypercurve cases, public and private docs,
all-target Clippy in both builds, formatting, 32 audit tests, 115
review hashes and staged patch replay. Full workflows were waived.

Local evidence branch `rustdoc-solve-aliases-20261217` at
`24c2a29e3cacc29b6b899566fcfd680217844655` retains `docs/evidence/2026-12-17-solve-aliases`
(44 files, 4,070,160 bytes, digest `0b2a276490a61a7c55cd59b0fdcfa54c95237f321bfedc4cf8e8038db64badbf`).

## Library recheck and offset export summaries (17 December 2026)

At `248b6da2aa63e7f70344294f603c1d81551098fa` frozen metadata across 76 manifests
and 44 workspaces found 1,489 targets. The two additional integration
tests since the previous library inventory are the VTM CLI input checks.
Used Rust 1.100.0, Linux x86-64 and wasm32-unknown-unknown for the eight
standalone WASM libraries. The two Alumina clients and their WASM
consumers need the sibling directory named csgrs. Corrected the scratch
path collision. The external Alumina atomic deprecation remains.

All 45 libraries built private HTML and private JSON both with and
without hidden items in each feature selection. Checked direct text
and separately checked rendered methods in ordinary private HTML.

| Selection | Declarations | Named exports | Non-derived trait members | Documented globs | Rendered derived methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Default | 52,858/52,859 | 3,913/3,913 | 1,675/1,693 | 5/37 | 10,796/10,796 |
| All features | 63,330/63,331 | 4,624/4,624 | 2,311/2,329 | 6/38 | 13,724/13,788 |

The 19 declaration and implementation gaps come from bitflags at
`crates/hypervoxel/voxelis/src/io/flags.rs`. The generated WASM
conversions in csgrs retain 64 method and 32 associated type gaps among
364 inspected signatures. Owner documentation remains separate. Including
hidden items, the two inventories record 11,627 and 15,020 derived member
gaps. All 3,416 Rust files have ledger locators. This does not establish
line-by-line coverage. The 18 marked snippets with QUICKSTART constants
matched their runnable sources.

P37. `scripts/check_rustdoc_items.py` could return success with only
unnamed export gaps. Both new cases in `scripts/test-rustdoc-fields.py`
failed before the change. Text and JSON modes now signal these gaps,
keeping anonymous counts separate. The common diagnostics also serve
`scripts/test-csgrs-rustdoc.py`, `scripts/test-hyperreal-rustdoc.py`
and `scripts/test-hypersolve-rustdoc.py`. All six client runs passed.

For P14, P17 and P19 reviewed the two globs in
`crates/hypercurve/src/bezier_offset.rs` and eleven exports in
`crates/hypercurve/src/lib.rs`. Distinguished candidate fitting,
distance verification, singularity classification and exact hodograph
construction. The other 30 base glob gaps concern HyperDRC and HyperBREP.
`scripts/test-hypercurve-rustdoc.py` caught eleven joined introductions
in each base build. Verified corrected summaries, definition bodies,
page paths and four compiler indexes allowing for spans and intended
prose. Direct test Rustdoc lacked proptest. Using Cargo’s test compiler
arguments passed helper checks and 2,834 and 2,900 registered descriptions.

Hypercurve Clippy and 71 default and 77 all-feature release cases passed
across three integration targets and doctests. Stopped duplicate debug
after 52 passes with the stationary hodograph reoffset still running.
That case passed in both release builds. Formatting, 33 audit tests,
115 review hashes and staged replay passed. Full workflows were waived.

Local evidence branch `rustdoc-library-recheck-20261217` at
`3492eff04e58cc846d894fc76f2cf63f664098ff` retains `docs/evidence/2026-12-17-library-recheck`
(68 files, 1,524,705 bytes, digest `4bfab43ed8fe315ded359cb46642d2aa25f4fd3342e588fca5ab3dbf89ce9970`).

## HyperDRC check bindings and Boolean review (17 December 2026)

At `4870d1602f2f8d209f9538cdcf4c52dc9bcc824c`, checked P6, P19, P30 and P37.
In `crates/hyperdrc/src/checks/mod.rs`, documented 17 module globs
and replaced three globs from private modules with 11 named summaries.
Separated the forwarded stackup text in
`crates/hyperdrc/src/checks/constraints.rs`.
`scripts/test-hyperdrc-rustdoc.py` rejected 20 undocumented globs and
11 missing named bindings in each original build. Checked the forwarded
IDs including stackup, the public pages and their introductions, both
public path sets and 28,123 unaffected private records in each final
build. Checked 2,382 expanded test registrations. The private test
inventory found no missing text except 788 derived members.

The original Boolean audit failed on
`crates/hyperdrc/src/checks/mechanical.rs`. Routed the mounting disk
and cutout fixture through the check gateways. The production subtraction
already returned uncertainty. The shared helper preserves it for the
existing board review and the new test checks attribution and retry.
This exposed a second failure. The audit still expected an obsolete
`bom_known_refs` operand in `crates/hyperdrc/src/checks/artifacts.rs`.
Reviewed the six reference-set loops. Match their headers once each and
reject duplicate, bare, stale and wrong-path uses. Removed stale exceptions,
including one from the pair-layer checks.

Stopped the early unoptimized run after the smoke test exceeded its CPU
budget with two timing cases outstanding. Under high concurrency the
prepared-boundary debug and dense-pad release checks exceeded elapsed
limits. Both passed individually in release. One eight-thread debug run
failed to launch a temporary test converter. The message omitted the OS
cause. Four-thread retries passed 2,379 debug library cases excluding the
three project timers, all 2,549 all-feature release cases including all
timers and 26 additional default integration cases. No timing threshold
changed. Clippy, formatting, 115 review hashes, 19 audit tests and staged
replay passed. Full workflows were waived.

Local evidence branch `rustdoc-drc-globs-20261217` at
`15798b1c844e6b3a3f951fb0cef0d534d5f724f4` retains `docs/evidence/2026-12-17-drc-globs`
(60 files, 2,152,862 bytes, digest `a4b2ead24fda5085984eb5addcdcc74a14f5c067e462502e512f5cdc74c335d5`).

## HyperBREP revision ownership and topology bindings (17 December 2026)

Compared with `16fefd9652d5ee25d677f9fb59e71a48ce0a6d70` for P6, P19, P35 and P37.
In `crates/hyperbrep/src/lib.rs` replaced the ownership glob with
44 named exports. Traced the four selections and carriers, split and
partition reports, staged edits, generated builder keys and borrowed
references back to the revision that owns them. Reviewed
`crates/hyperbrep/src/ownership/mod.rs` with
`crates/hyperbrep/src/ownership/changes.rs`,
`crates/hyperbrep/src/ownership/edits.rs`,
`crates/hyperbrep/src/ownership/references.rs` and
`crates/hyperbrep/src/ownership/staging.rs`. Distinguished selection
from backing storage and scoped key lookup from diagnostic indexing.

Described the nine remaining glob imports including the internal paths
in `crates/hyperbrep/src/topology/mod.rs` and
`crates/hyperbrep/src/topology/edit/mod.rs`. Separated topology,
correspondence and Boolean forwarding text from the defining prose.
`scripts/test-hyperbrep-rustdoc.py` with `--inventory` found ten
undocumented globs, 44 missing named bindings and 30 joined introductions
in each original build. Eight introductions still failed after the first
pass. Verified all 74 final pages, unchanged definition bodies, page
sets and path inventories, and compared 25,112 and 25,769 private
records outside the root bindings after normalizing IDs, spans and
the added glob prose.

A first corrected pass reused cached test binaries. Forced compilation
of both crates before recording 32 default and 36 all-feature cases
including doctests, with a fresh-process child counted separately in
the logs. The STEP consumer passed 26 tests. Both documentation views,
Clippy, formatting, 115 integration hashes, 19 audit tests and staged
replay passed. The independent HyperDRC fix did not affect these inputs.
Full workflows were waived.

Local evidence branch `rustdoc-brep-globs-20261217` at
`8157e21aeec3a16d4f8d33fa6a5c30b50ced86f1` retains `docs/evidence/2026-12-17-brep-globs`
(25 files, 575,462 bytes, digest `7b0913aa4f66e57bfb1d6d3c79d88732219809cc9acae6d79cc0b86a6e222859`).

## Library test inventories and isolated converter fixtures (17 December 2026)

At `49f555e38af888669dee00b4b92474d76f33fb49`, checked P6, P30 and P37 on the test
surface. The HyperDRC launch failure initially resisted 100 ordinary
and 160 CPU-constrained conversion runs. A scratch probe holding sibling
forks before exec reproduced the same spawn failure with Linux error
26, text file busy. This identifies a real race. The initial run lacked
the OS cause, so the two failures cannot be identified conclusively.

In `crates/hyperdrc/src/conversion.rs` only the shell child opens the
fixture for writing. Its script and destination are separate arguments.
The writer exits before probing. Verified distinct immediate version
responses in eight concurrent directories. Reviewed the launch and
capture path in `crates/hyperdrc/src/process_lifecycle.rs`. Two failure
tests left an output directory and failed when the current directory
had a file named `out`. Isolated these and four PID-based fixtures with
owned temporary directories. No production changes.

An initial check reused the instrumented stress binary. Forced a fresh
build and checked its listing. All 32 conversion and lifecycle cases
passed in both feature selections. The reserved file remained unchanged
through 50 further 29-case passes. The final scheduling probe passed
11 runs. Verified the rendered helper, 5,150 non-derived items per
configuration, 2,383 registered names against the all-feature executable,
Clippy, formatting, 115 integration hashes and 19 audit tests.

For all 45 library targets used Cargo's individual package test
configurations and dev dependencies. Inspected private hidden-inclusive
Rustdoc JSON and matched descriptor populations to the expanded libtest
entry points. The eight standalone WASM targets use wasm32-unknown-unknown,
the others Linux x86-64. Corrected the Alumina path collision in scratch.
Its external atomic deprecation remains.

| Features | Documented registrations | Documented non-derived items | Documented unnamed exports | Empty harnesses |
| --- | ---: | ---: | ---: | ---: |
| Default | 8,429/8,429 | 59,815/59,815 | 33/33 | 14 |
| All | 8,935/8,935 | 73,052/73,071 | 34/34 | 13 |

The 19 direct gaps in the all-feature count are generated in
`crates/hypervoxel/voxelis/src/io/flags.rs`. The individual default
voxelis test configuration excludes that module. Derived members remain
a separate population. Empty harnesses require an explicit empty entry
point and no descriptors. These are inventories, not a review of every
item or an execution of every registered test. Full workflows were waived.

Local evidence branch `rustdoc-harness-audit-20261217` at
`0ed14ab0938f6408712a279858c6989b0079a340` retains `docs/evidence/2026-12-17-harness-audit`
(71 files, 3,101,006 bytes, digest `a9471ea47ea0ca61811cb49ed04868b21f13e3a773794db515e31b5212ac100c`).

## Integration summaries, exports and registrations (18 December 2026)

At `11b097daa9839f7353f89be14abcedcd1c1d15ae`, inspected private hidden-inclusive
test Rustdoc and expanded harnesses for P37. Used individual package
features. The three comparisons targets require explicit features.
Counted an empty harness only with an empty libtest entry point and no
descriptors, including 71 expansions with trailing comments. Corrected
the scratch wrapper to preserve jobserver descriptors and recognize
dep-info records, then forced fresh compilation of changed targets.

* Both feature selections rejected the square bounds as a link in
  `crates/hypercurve/tests/hypercurve_contour.rs`. Quoted the bounds.
  Added five missing Hyperreal elliptic test introductions and documented
  22 named exports in ten `crates/hyperinterval/tests/support` oracle files.
* In 31 harnesses, crate gates before the summary left disabled builds
  without crate documentation. Verified all 31 failures with the gate
  off and all 31 corrections under the same condition. Added a regression
  to `scripts/test-rustdoc-tests.py`. Checked the original bytes and the
  exact movements, including one formula quoted for Rustdoc, before
  updating eight digests in `docs/research/rustdoc-integration-status.json`.
* Matched registered names and multiplicities before and after in 46
  affected targets, 277 default and 395 all-feature registrations.
  These targets now have direct descriptions for every registration
  and non-derived item in both inventories.

| Features | Targets | Empty | Documented registrations | Documented non-derived items |
| --- | ---: | ---: | ---: | ---: |
| Default | 884 | 147 | 6,983/7,187 | 11,870/11,958 |
| All | 887 | 0 | 8,419/8,623 | 13,202/13,290 |

The remaining 204 registration and 88 non-derived item gaps are in the
three Hypercurve suites for curves, intersections and region promotion.
Derived members are separate. This inventory combines fresh affected
reports with unchanged baseline reports. It does not establish semantic
review of the full population.

Passed 59 default and 128 all-feature release cases in the first 15
targets, 111 all-feature debug cases in 12 targets and 153 release
cases in 19 targets with the relevant features, plus both ignored solids
cases run separately. Formatting, 115 review hashes and 20 audit tests
passed. No production changes. Full workflows were waived.

Local evidence branch `rustdoc-integration-recheck-20261218` at
`a542744b6985b8b71f836282b1f585a32324c076` retains `docs/evidence/2026-12-18-integration-recheck`
(65 files, 2,994,837 bytes, digest `3cb3a8c1c054c711556807c7ad5c90a7bbf4274c190ec2f90412eefe9c0d685b`).

## Hypercurve evaluation and corner fixtures (18 December 2026)

At `ec7132596befb48384f4e6b7013ea1d919cf2c86`, reviewed
`crates/hypercurve/tests/hypercurve_curve.rs` through the final
selected-derivative case. P12–P20 and P37. Distinguished direct
coordinates from selected locations, seam and knot behavior, isolated
and continuous fillet solutions, extension cells, exact contacts and
qualified no-solution outcomes. The mixed chain exercises eight families.
The pair matrix uses seven straight carriers in 49 ordered pairs.
Corrected both test names and the chain helper names to match that scope.
Quoted a knot interval to avoid interpreting it as a link.

The expanded test check failed at 7/49 before editing. In default and
all-feature release builds 49/49 registrations match the executable
and have descriptions, including both property tests. Private
hidden-inclusive Rustdoc JSON moved from 25/35 to 35/35 non-derived
items including support. The derived support formatter remains separate.
Verified unchanged assertions after accounting for names and formatting.
All 49 cases passed in each build. Clippy with warnings denied, formatting,
115 review digests and 20 audit checks passed. No production changes.
Full workflows were waived.

Local evidence branch `rustdoc-curve-fixtures-20261218` at
`3acef620130556dac8a13fe4d8e5c53da1816466` retains `docs/evidence/2026-12-18-curve-fixtures`
(29 files, 774,770 bytes, digest `5b167c1e02c79bdbef82a8c500656c8f64178672d04e315b1a1dee93e43e856d`).

## Hypercurve contacts and source correspondence (18 December 2026)

At `98b2af5e3150a8dc7633dd5a6bbfabee1fbd2822`, reviewed all of
`crates/hypercurve/tests/hypercurve_curve_intersection.rs` for
P12–P20 and P37. Recorded which fixtures compare both parameter charts,
recover contacts on split pieces, distinguish a shared component from
isolated parameter pairs or check only completion, area or counts.
The four finite parallel charts include one whose native pole lies
outside the retained domain. The test verifies the tangent cross sign
when present. Corrected its success message to report the certified
contact and location replay that every successful case actually checks.

The irrational point query for (√2, 2) on (2t, 4t²) previously checked
only cardinality. Retained that check and required a certified comparison
to √(1/2), certified evaluation and certified coincidence under both
policies. Used the shared receipt assertion after an initial compile
failure from an unimported certainty type.

Both Linux x86-64 release configurations went from 9/65 to 65/65
documented registrations and from 28/57 to 57/57 documented non-derived
items in private hidden-inclusive Rustdoc. The support formatter is
derived. Compared the expanded registrations with both executable lists.
All 65 cases passed in each configuration, including the 64-case finite
chart test. The existing 32-bit path-pair overflow case was reviewed but
is outside these builds. Clippy with warnings denied, formatting, 115
integration digests and 20 audit tests passed. Full workflows were waived.

Local evidence branch `rustdoc-curve-intersections-20261218` at
`543d5b3fe0a7185362d1e6a659c8e15574d06297` retains `docs/evidence/2026-12-18-curve-intersections`
(29 files, 797,372 bytes, digest `f0ca2f3bac0c9fd1de2d5ef09281cdb655923baea0250a40d52761032b9b7ce5`).

## Hypercurve region promotion and nodal visits (18 December 2026)

At `cfeef5b581c1e24bb61196195bf14bfeaa80bf9a`, reviewed
`crates/hypercurve/tests/hypercurve_curve_region_promotion.rs`
for P12–P20 and P37. Covered authored winding, boundary reconstruction,
contact and collapse events, selected endpoints, repeated edits, policy
receipts and explicit finite output. Distinguished area or probe checks
from independent constructions compared by symmetric difference.
Named rectangle and arc helpers for what they recognize. Adjusted six
test names to reflect their fixtures and assertions, including erosion
past first contact and terminal use without a dispatch count.

The cubic fixture's comment assigned polynomial parameters to both
charts. For weights 1, 2, 4, 8, substituting `t = 2s/(1+s)` into
`8t² − 8t + 1` gives numerator `17s² − 14s + 1`. Using the old roots
for both charts failed at the first rational visit. A new regression
checks both distinct ordered pairs of parameter values against the
respective radicals, with certified evaluation back at the origin under
both policies. No production changes.

In each feature configuration, registered descriptions moved from 2/108
to 109/109. All earlier cases remain registered after accounting for the
renames. Private hidden-inclusive Rustdoc went from 28/77 to 77/77
non-derived items. The shared support formatter is derived. Documented
six additional functions local to test bodies by inspection. These do
not appear in that count. All 109 cases passed in both release builds.
Clippy with warnings denied, formatting, 115 review hashes and 20 audit
checks passed. Full workflows were waived.

Replaced just these three rows per configuration in the integration
inventory with the new release reports. Matched every root source
digest. The combined default inventory now has direct documentation on
7,188/7,188 registrations and 11,958/11,958 non-derived items across
884 targets. The all-feature inventory has 8,624/8,624 and 13,290/13,290
across 887 targets. This comparison combines reports across revisions.
It does not cover items omitted by expansion or Rustdoc, or demonstrate
that every test ran.

Local evidence branch `rustdoc-curve-promotion-20261218` at
`592b776eaeca34552f1593c16dfdaf66474f570e` retains `docs/evidence/2026-12-18-curve-promotion`
(34 files, 1,369,154 bytes, digest `40588a8a3815afdab3a03553a050739237673269173edbbd5a54f8e9b2904bcb`).

## Auxiliary targets and Criterion entry points (18 December 2026)

At `07b5443a3c35aae0927cead220bea06ab7c454bd`, surveyed all 557 Cargo binaries, examples,
benches and build scripts for P35 and P37. Replayed compiler flags for
private hidden-inclusive Rustdoc and expansion, separating libtest
invocations from other targets, including custom benchmark runners.
Refreshed cached targets and resolved the two unlocked fuzz workspaces
in scratch directories. These are workspace feature selections.

| Features | Non-libtest roots | Documented non-derived | Libtest roots | Documented non-derived | Documented registrations |
| --- | ---: | ---: | ---: | ---: | ---: |
| Default | 424 | 9,299/9,348 | 47 | 2,850/2,854 | 237/237 |
| All | 556 | 12,170/12,223 | 62 | 3,844/3,848 | 302/302 |

These counts precede the edits below. Default omissions besides the
blocked worker have explicit feature requirements. SynapsCAD
`a63c4c9` lacks the worker's evidence and failure interfaces. Even
after local dependency and call-site adaptations in a disposable copy,
`scripts/openscad-corpus/src/main.rs` could not compile. No dependency
substitution enters the counts. The syntax inventory parsed 3,416
tracked Rust files separately, locating 135 block-local declarations
without direct prose in 44 files, including three tuple slots. It does
not expand macros or resolve out-of-line module documentation.

Reviewed Criterion's expansions in the Hyperreal `borrowed_ops`,
`float_convert`, `library_perf`, `numerical_micro`, `real_representations`
and `scalar_micro` benchmarks, Hyperlattice `regression_sentinels`,
Hypervoxel `grid_frame` and Voxelis `voxtree_bench`. Used the explicit
runner pattern already in the other suites, retaining the per-group
runner, registration sequence and separate final summary. Documented
the two shared catalogue exports in
`crates/hyperreal/benches/support/bench_docs.rs` for six consumers.
`scripts/test-criterion-rustdoc.py` rejected the earlier inventories.
Afterwards all 294 default and 334 all-feature non-derived items in
the affected targets had direct prose. Five derived members per
configuration are separate. The outstanding non-derived inventory
gaps are 19 items in the HyperDRC parser benchmark and four generated
Bevy members in each viewer configuration.

All nine release registration lists matched byte for byte and all
1,596 listed cases passed in smoke mode. Used all features except for
the Voxelis listing and smoke run, where default features avoided
reference-count dumps. Stopped the initial traced listing and removed
its output. Compared normalized runner bodies in both configurations.
No timing or binary-size claim. Targeted warning-denied Clippy, formatting,
14 field tests, 115 review hashes and 20 audit tests passed. Full
workflows were waived. The catalogue still needs registration checks
for stale and omitted rows.

Local evidence branch `rustdoc-aux-targets-20261218` at
`fb30d6f4e8ec3874a95268d45a7576cb6a81ed23` retains `docs/evidence/2026-12-18-aux-targets`
(108 files, 3,397,130 bytes, digest `4495f3ddc9a4147f4ff01a9154cb7e1f09ac257a01c23a676b5495c4f26fead6`).

## Hyperreal catalogue registration and historical rows (18 December 2026)

At `f1465823b7711cce2431a1e65d78ed8cacb8bd21`, compared Criterion's actual unfiltered
registrations with the published tables and with fresh output from the
per-binary writers. P35 and P37 apply. The new regression
`scripts/test-hyperreal-catalogue.py` found the same 44 discrepancies
in both reports. Eleven outdated names each had an unmatched registration
and an unmatched row. Another 22 registrations lacked rows entirely.

* In `crates/hyperreal/benches/numerical_micro.rs`, restored eleven
  bounded sign-query IDs. Corrected descriptions of outer precision
  floors, warmup, optional signs and intervals. No dispatch or
  successful certification is established by those timing calls.
* In `crates/hyperreal/benches/library_perf.rs`, added the reciprocal
  power case and corrected the descriptions of large powers and the
  errors accepted by inverse-function cases.
* In `crates/hyperreal/benches/scalar_micro.rs`, added ten detailed
  fact queries, ten lossy exports and the root of 18 exp(2). Corrected
  prewarming and multiplication selector descriptions. Distinct input
  seeds limit comparisons at the same bit width.

In `crates/hyperreal/benchmarks.md`, preserved all existing measured
pairs. For the 33 newly matched IDs, copied historical means and
intervals from the full results table by unique ID. The aggregate
report remained byte-identical. Historical bounds have no verified
confidence level. No new timings were collected.

All 658 fixed cases, including the borrowed operations and float
conversion controls, now match in both catalogues. A duplicate row was
rejected. Release listings were byte-identical under `simple` before
and after and all 658 smoke cases passed. Dynamic promotions remain
outside the fixed catalogue test. Eight private Rustdoc inventories
and targeted Clippy passed across applicable default, simple and all
features. All 18 focused metadata and writer tests passed, along with
formatting, 115 review hashes and 20 audit tests. Full workflows were waived.

Local evidence branch `rustdoc-benchmark-catalogues-20261218` at
`e34fdf2db61cafe417320e0d9354c4f3dc262be9` retains `docs/evidence/2026-12-18-benchmark-catalogues`
(47 files, 993,263 bytes, digest `18bb881a0e77c886656c3f23def04cba7f8c52d99e8d7e40b10f9b1e5db73ce1`).

## OpenSCAD worker and comparison receipts (18 December 2026)

At `de68acd2625110ed3c08c71f1cadce6cfacab370`, reviewed
`scripts/openscad-corpus/src/main.rs` including the scene variants,
phase sidecar, union, strict comparisons, continuation, entry point
and tests. P6, P8, P9, P19 and P37 apply to adoption of emitted models.
The source scan changed from 0/30 to 35/35 declarations with literal
prose including two local constants. This is a syntax count.

The SVG importer accepted a misplaced document type declaration inside
the root by deleting its bytes before parsing. Limit the pinned exporter
exception to a parser-detected prolog declaration and keep document
entities disabled. The old importer failed the new regression. Also
checked the reflected holed square against an independent polygon
difference by certified XOR and rejected geometry-free OBJ and extra
vertex coordinates.

Checked `scripts/openscad-corpus/native.py` against the worker protocol
and `scripts/openscad-corpus/verify_geometry.py`. Reproduced contradictory
claims of represented-set comparison despite failed resolution, missing or
incompatible references, or absent mesh union or OBJ import certainty.
The collector now validates those conditions before crediting equality
or difference. The internal classifier takes the adopted reference path.
Added negative and positive controls to `scripts/openscad-corpus/test_protocol.py`.
The missing hardcoded timer previously produced exit 127 after launch.
`scripts/openscad-corpus/reference.py` now resolves the external timer on
PATH and records the exact launch command. Updated
`scripts/openscad-corpus/run.py` and `scripts/openscad-corpus/README.md`
for the prerequisite.

All 33 protocol and manifest tests passed with a checksum-verified
GNU time in scratch space. The unmodified import functions and error
helpers extracted from the final worker passed 13 Rust tests including
the original nine. The isolated build passed private HTML and JSON,
13/13 expanded test descriptions, listing parity and Clippy. Direct
worker formatting, workspace formatting, 115 integration hashes and
20 audit tests passed. The full worker build and private Rustdoc remain
blocked by the external evaluator interfaces recorded in the auxiliary
audit. The extraction does not exercise evaluation or the whole corpus.
Full workflows were waived.

Local evidence branch `rustdoc-corpus-reference-20261218` at
`d319a0712813a9c24f9979e766c69aaf193443ff` retains `docs/evidence/2026-12-18-corpus-reference`
(39 files, 687,851 bytes, digest `b8712d45732e0ed8377143a501f94b9c86e93121237c1c144e13ecfa806924f2`).

## HyperDRC parser and geometry benchmark (18 December 2026)

At `b5060d98237539978d9bfd782ef3a8c71a50e5bb`, reviewed all of
`crates/hyperdrc/benches/parser_geometry_smoke.rs` and its entry in
`crates/hyperdrc/benches/README.md`. Followed the fixture contracts
in `crates/hyperdrc/src/geometry/primitives.rs`,
`crates/hyperdrc/src/geometry/rectangle.rs`,
`crates/hyperdrc/src/geometry/region.rs`,
`crates/hyperdrc/src/kicad.rs` and
`crates/hyperdrc/src/checks/board/ipc.rs`. P6 and P37 apply to
fixture failure and interpretation of smoke timings. The 171 labelled
workloads include deliberate parser errors. Most results are discarded.
The sum excludes printing and setup outside timed closures. Five
fixture loops also shrink with debug assertions.

The benchmark overwrote and removed a pre-existing KiCad board named
for its process ID. Reproduced this in an isolated directory with
`scripts/test-hyperdrc-fixture-workspace.py`. Adopted the temporary
directory pattern from `crates/hyperdrc/benches/fixture_smoke.rs`.
Setup and checked removal remain outside the timer. All three workspace
tests passed, including the POSIX regression with the original filename.

Both debug executions emitted the same ordered labels. Checked each
duration appears once in the sum, the rounded totals agree within
display precision and the nominal loop counts match their labels.
The debug runs do not measure release throughput or certify the
reports. Private HTML and JSON passed with default and all features.
HyperDRC has no feature switches. Source and Rustdoc inventories
went from 0/19 to 19/19 documented. Corrected a private link in
the module prose after starting the runs. Expansion, Clippy with
warnings denied, workspace formatting, 115 integration hashes and
20 audit tests passed. Full workflows were waived.

Local evidence branch `rustdoc-drc-benchmark-20261218` at
`dc783bdaa3240c73da973e86f44ad6e063f085a1` retains `docs/evidence/2026-12-18-drc-benchmark`
(44 files, 716,491 bytes, digest `85690881f1cf3bb0048f1056a140d8c52f2e765ecefab0897bd03f13d6f50409`).

## HyperBREP kernel and revision fixtures (18 December 2026)

At `1691e16b16bcf1975be6636ca697cedaa7880a5b`, reviewed
`crates/hyperbrep/benches/kernel.rs` and
`crates/hyperbrep/tests/ownership.rs` throughout. Traced directed
arc incidence in `crates/hypercurve/src/segment.rs`, comparison
receipts in `crates/hyperlimit/src/predicate.rs`, chordal fidelity
in `crates/hyperbrep/src/meshing.rs`, and key, traversal and graph
ownership in `crates/hyperbrep/src/ownership/references.rs`,
`crates/hyperbrep/src/ownership/edits.rs`,
`crates/hyperbrep/src/ownership/changes.rs` and
`crates/hyperbrep/src/ownership/boolean.rs`. P6, P8, P9, P19 and
P37 apply to failure visibility, certification and retained revisions.

The parent benchmark ran to completion with a zero classification
checksum after moving the first interior probe to (99, 0, 0).
That scratch mutation now fails immediately with Outside versus Inside.
Require the expected classifications and nonempty overlap directly.
Thirty strict area and volume comparisons require certified equality
and print the full outcome on refusal. Check both chordal source
relations, nonempty triangles, split and trace counts and the two
solids promised by three Boolean fixtures. Corrected the reversed
semicircle descriptions and tested their top and bottom incidences.
The revolution benchmark label changed from
`analytic_kernel/line_arc_profile_revolution_build_measure_classify` to
`analytic_kernel/two_semicircle_revolution_build_measure_classify`.
The source profile has two arcs and no line.

All 64 default and 66 all-feature release cases matched the original
iteration counts and checksums after the label correction. Two
attempts reused stale binaries across scratch copies. Excluded those
attempts and required fresh Cargo artifacts for the repeats.
These are fixture checks, with no performance or global geometry claim.
The source inventory went from 5/30 to 31/31 documented declarations,
including all 25 local counts. Private Rustdoc reports only 6/6.
Compiler expansion includes 24 local counts by default and 25 with
tessellation.

The ownership tests now check all retained triangle keys and their
connections, individual hash insertions, the typed foreign endpoint,
both split uses, and six exact clipped segments for the offset box
pair. All 7 default and 11 all-feature release tests passed including
the Linux allocation retry in the latter. Both inventories showed
16/16 named items plus complete expanded test descriptions matching
the lists. Private HTML, JSON, Clippy with warnings denied, workspace
formatting, 115 integration hashes and 20 audit tests passed. Full
workflows were waived.

Local evidence branch `rustdoc-brep-kernel-20261218` at
`7c6c3cbbc9fb2763a24be87ecace69aef3496eec` retains `docs/evidence/2026-12-18-brep-kernel`
(52 files, 717,840 bytes, digest `1c97ea4ae5710bbbb2bd258f91ee6566777919616078e3e2b06ec440e400bb4b`).

## Block-local documentation inventory (18 December 2026)

At `5e4da3eb1064e04b6a2d2519cb7e6466e052af32`, a private Rustdoc build omitted all 25
local benchmark constants documented in the preceding entry. P37
requires accounting separately for this source surface. Reviewed
`scripts/coverage-lines/Cargo.toml`, `scripts/coverage-lines/README.md`,
`scripts/coverage-lines/src/main.rs` and the new
`scripts/coverage-lines/src/rustdoc_locals.rs`. The standalone package
already supplies the necessary parser. Its default executable is
unchanged. The [local declaration command](../../scripts/coverage-lines/README.md#documentation-inside-rust-blocks)
accepts a NUL-delimited path list. It reports declarations needing
review even in inactive configurations. It does not expand macros,
interpret computed documentation or review meaning.

On 3,417 tracked Rust paths the command returned 1 with 1,134/1,243
literal descriptions. Matched all 109 gaps by path, line, name and
multiplicity to the earlier visitor on the parent. The 42 affected
files include 62 gaps in Hypercurve, 42 in HyperDRC, three in Hypermesh
and one each in Hyperinterval and Hypercircuit. The selected worker,
benchmark and tool sources passed 27/27. This is a separate source
inventory with open gaps.

The initial derived default had no attached prose. The documented
file-scope initializer replaces it. Private HTML and JSON passed,
with 34/34 named items in the ordinary scanner and 36/36 with test
configuration, including the generated visitor methods. All four
expanded tests had descriptions and matched the executable list.
Passed the four scanner tests, four reporter tests, native LLVM
runner, Clippy with warnings denied, both formatting checks,
115 integration hashes and 20 audit tests. Full workflows were waived.

Local evidence branch `rustdoc-local-docs-20261218` at
`6649d46052d0877cad7d57c9cd1b6cb95dd9ee87` retains `docs/evidence/2026-12-18-local-docs`
(34 files, 662,940 bytes, digest `2bf1222b626028d699309951d66eb2fcb783904b8c3641e585b624ba9fc6f3dc`).

## HyperDRC local declarations (18 December 2026)

At `ec30b84ee61114dd88e0e412cea9bb33b2af869d` the source check covered 31 of 73 block-local
declarations. Reviewed the 42 omissions, their enclosing functions
in the 22 files in the patch and the attribution paths in
`crates/hyperdrc/src/checks/mod.rs` (P6, P8, P9, P37). Documented
38 rule identifiers, the panel profile source, two subprocess controls
and the fallback test clock origin. Each rule appeared in both the
compiled CLI help and the checks catalogue. Ordinary findings can use
the rule directly. A blocked query reports `geometry-uncertainty`
and names the requested rule in its message. The source check now
passes 73/73. This patch adds only Rustdoc to those files.

All-feature private HTML and JSON builds passed. All 4,579 ordinary
and 5,150 test-configuration non-derived named items had documentation.
The corresponding 781 and 788 generated trait members still lack
direct text. All 2,383 expanded tests had descriptions and matched
the release executable list. Passed 2,545 release tests including
the board timers, Clippy with warnings denied, workspace formatting,
115 integration hashes and 20 audit tests. Full workflows were waived.
The non-Linux, non-Android clock branch was read but not run.

An isolated pre-edit probe also found that the corrupt archive test
passed after deleting an unrelated marker under a reused process ID.
That test workspace defect needs a separate regression and fix.

Local evidence branch `rustdoc-drc-locals-20261218` at
`1a26c344cca972351527674baa884960b5774411` retains `docs/evidence/2026-12-18-drc-locals`
(25 files, 991,690 bytes, digest `4a75758bf63a3d24ae43e32a93b338d9088f8e9233341a086dc625f380274388`).

## HyperDRC fixture ownership and package-only smoke tests (18 December 2026)

At `0e0ad8fe5638c168531e6385a5704500dad7ada4` the real libtest and KiCad integration binaries
removed all ten pre-existing markers under isolated temporary roots.
Both smoke tests also leaked their extraction roots on forced extractor
failure. Reviewed the affected fixture creation, use and cleanup in
the 13 Rust files in the patch, the ownership runner
`scripts/test-hyperdrc-fixture-workspace.py` and the test commands in
`crates/hyperdrc/docs/testing.md` (P6, P35, P37). Reused the existing
temporary directory dependency in 72 test locations. Removed two
sequence counters and PID and clock based naming. Normal cleanup
remains inside the smoke limits. Drop also handles unwinding. This
does not cover abrupt process termination. No production paths changed.

The Gerber test still failed on an absent optional archive after the
ownership fix. Reproduced by moving only the ZIP in the scratch copy.
Count every declared outline as completed or explicitly missing under
the optional policy. Require a nonempty Gerber catalogue. Exercise
the empty archive directory in the isolated optional child. Retried
with the scratch ZIP absent. An empty requirement value failed as
required, while an unset variable allowed the skip. Restored both
archives byte for byte and required them in the all-feature release
run. Passed 2,545 tests and five doctests including all three timing
checks. No limits or board inputs changed.

All five workspace tests passed on Linux, including the 12 new
subcases. Private HTML and JSON, Clippy with warnings denied,
71/71 local descriptions, 115 integration hashes, 20 audit tests
and workspace formatting passed. All 2,383 library, 33 pad and
39 track registrations matched documented expansions. All 4,579
ordinary and 5,148 test non-derived named items had documentation.
The 781 and 788 derived members still lack direct prose.
Full workflows were waived.

Local evidence branch `rustdoc-fixture-isolation-20261218` at
`94cad5d416aead51e410dbaba7f97a3d89220db7` retains `docs/evidence/2026-12-18-fixture-isolation`
(36 files, 1,079,728 bytes, digest `9826433c11a710cb24061f74e41318b66d19ab96124e21ce3b2e16c6ef9e4ae5`).

## Bézier multiplicity and sign uncertainty (18 December 2026)

At `ffbc9bc2037752bc424f577220fbc21a6d60a5f3` reviewed `simple_root_classifications`,
the nonrational Bernstein interval adapter and their local declarations
in `crates/hypercurve/src/bezier_parameter.rs`. Traced the shared sign
and work checks and the use of simplicity in conic contacts, rational
parameters and parallel intersections (P5, P6, P8, P9, P11, P35).
The local inventory now covers 20/20 in the file, including the 17
omissions in the shared GCD evidence and the ordered field adapter.

Two regressions failed on the parent. At a represented zero from the
angle addition identity, STRICT could not determine the residual sign
of `t(t−1)` and rejected the parameter as invalid. Preserve that
uncertainty while deciding the independent root at one. An approximate
terminal retains its qualification, the strict retry remains undecided
and one half is still invalid. Under denied work the literal zero of
`t(2t²−1)` was reported simple while the algebraic member was blocked.
Return one budget refusal per parameter and allow a fresh retry.
The first revision used the projection gateway and returned a single
error. The final reservation uses the fallible storage helper directly,
leaving the error channel available if storage itself is refused.
No allocator failure was induced.

All seven focused tests passed. The same 189 parameter, rational
curve and offset tests passed in all-feature debug and default release
builds. Five all-feature release integration targets passed 79 tests.
Ran the parameter benchmark as a smoke check without a speed claim.
Private HTML and JSON passed with all features. All 2,902 expanded
test registrations matched the executable list and had descriptions.
All 13,339 ordinary and 14,344 test non-derived items had documentation.
The corresponding 1,718 and 1,721 derived members lack direct prose.
Passed library Clippy with warnings denied, formatting, 115 integration
hashes and 20 audit tests. Full workflows were waived.

Local evidence branch `rustdoc-curve-locals-20261218` at
`bb121b399884a631f0a3a593a7d864245e54dc66` retains `docs/evidence/2026-12-18-curve-locals`
(30 files, 898,749 bytes, digest `912190771bdb17e7daf0e60f457181d5080bb9c367822c44b0b3fab83ccecb6e`).

## Manual offset workload completion (18 December 2026)

At `bca7802cc7a986351cd00323f0d611b1c7c5c4b3` reviewed the affected helpers and five ignored
drivers in `crates/hypercurve/src/bezier_offset/conversion_tests.rs`
and the extracted `crates/hypercurve/src/bezier_offset/conversion_tests/manual_offsets.rs`
(P6, P8, P9, P35–P37). All three remaining local declarations have
descriptions. Each driver retains its test name and mode settings.

With a successful preflight and warmup followed by two zero counts,
all five isolated timing loops printed complete. Seven disabled
prebuilt controls counted a missing fixture as present. Require every
sample to match the nonzero preflight count and require an input for
those controls. Two tests exercise eight sample sequences and both
fixture states. Incomplete can mean failed construction, empty output
or inconsistent counts. The workloads expect nonempty results.
Neither a count nor a cancelling XOR proves correctness of a region.

Four all-feature release tests passed, including both regressions.
All 58 modes reproduced the original completion and checksum in
order with one preflight, no warmup and one timed call. No speed
or cross-representation equivalence claim. All 2,902 test names were
preserved. All 2,904 expanded registrations matched the executable
list and had descriptions. Private all-feature HTML and JSON passed.
All 13,339 ordinary and 14,355 test non-derived items had prose.
The respective 1,718 and 1,721 derived members lack direct text.
Passed library and test Clippy with warnings denied, formatting,
115 integration hashes and 20 audit tests. Full workflows waived.

Local evidence branch `rustdoc-curve-local-offset-20261218` at
`335e37117e0022928370834ce5b166b1f64377fe` retains `docs/evidence/2026-12-18-curve-local-offset`
(34 files, 1,242,670 bytes, digest `687b8e477fa7de469a122e068442aec7e1067be01c95d281ef4f974e38f69ec0`).

## Displaced chord projection and offset kernel bounds (18 December 2026)

At `81c30db0c9620c66d1deec6e13b14badee01fd35` reviewed the local declarations and their use
in the following Hypercurve offset kernels (P5, P6, P8, P9, P12–P20).

- `crates/hypercurve/src/bezier_offset/algebraic_chord/parallel_kernel.rs`
- `crates/hypercurve/src/bezier_offset/algebraic_chord/points.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/chord_kernel.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/parallel_kernel.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/parameters.rs`
- `crates/hypercurve/src/bezier_offset/cusp_semicircle/rational_kernel.rs`
- `crates/hypercurve/src/bezier_offset/parallel/point.rs`
- `crates/hypercurve/src/bezier_offset/selected_dense.rs`

The one-radical projection fallback accepted a finite endpoint as
the only circle contact. Isolated its candidate selection behind
`project_displaced_chord_parameters`. For the upper unit semicircle
and the chord `(1−2u,2u) + (0,−u)/√1` the original selection returned
zero alone. The selected equation is `u(5u−4) = 0`. The second root
4/5 must survive and the conjugate root 4/13 must be rejected.
This reproduces the defect in the fallback. It does not demonstrate
that an end-to-end dispatch declines the earlier quadratic solver
for this example.

Use the direct bracket for a strict sign change. Strict convexity
of squared distance on a nonconstant line also settles two boundary
ends or a boundary and an interior end. With a boundary and an
exterior end, enumerate and replay the full projection. Reuse
the original dense system for subsequent half-plane clipping.
The regression checks eight cases under each policy including
reversal, a diameter, a radius and its full support, tangency and
a transverse crossing. Debug and release passed with all features.
All 119 selected release tests and 67 tests in nine integration
targets passed, including fresh-process replay and subsequent edits.

The nine files went from 0/26 to 26/26 local descriptions.
All-feature private HTML and JSON passed. All 2,905 expanded test
registrations matched the executable list and had descriptions.
All 13,340 ordinary and 14,356 test non-derived items had prose.
The corresponding 1,718 and 1,721 derived members lack direct text.
Passed library and test Clippy, formatting, 115 integration digests
and 20 audit tests. Full workflows waived.

Local evidence branch `rustdoc-offset-kernels-20261218` at
`293ade50340ba9e6802e4cb63f61753ca9486d10` retains `docs/evidence/2026-12-18-offset-kernels`
(29 files, 882,998 bytes, digest `539e48b510959944621d776caad740d2e6144a5cb5d26f7b4e2cc4f468fab4e8`).

## Region evidence and parameter fixtures (18 December 2026)

At `0a6e5a54f3989bf0b1453a8b13d4b49aca74a700` traced the shared strict empty region,
ordered role certificates, line endpoint substitution and the round
erosion strip limit in `crates/hypercurve/src/bezier_region.rs`.
Reviewed candidate packing in `crates/hypercurve/src/events.rs`
and the affected fixtures in `crates/hypercurve/src/bezier_region/tests.rs`,
`crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`,
`crates/hypercurve/src/nurbs/api_tests.rs` and
`crates/hypercurve/src/rational_bezier_general.rs` (P8, P9, P12–P20).
Use the shared certainty assertion during self-crossing region reentry
and require certified construction and both certified classifications
for the signed rectangles. One test import replaces two local aliases
for the rational correspondence. Production behavior is unchanged.

The six files went from 11/25 to 22/22 local descriptions. All 114
selected all-feature release tests passed. Private HTML and expanded
JSON passed with warnings denied. All 2,905 test registrations matched
the executable names and had descriptions. All 13,340 ordinary and
14,356 test non-derived items had prose. The corresponding 1,718
and 1,721 derived members still lack direct text. Passed library and
test Clippy, formatting, 115 integration digests and 20 inventory
tests. Full workflows waived.

Local evidence branch `rustdoc-region-locals-20261218` at
`cc3ed0ae738da8defeb4aba304724a07bb2bf8bc` retains `docs/evidence/2026-12-18-region-locals`
(19 files, 843,162 bytes, digest `f10242ae7935d139a30d1016ed0996022c74240934ba64531f7894b34c1edee4`).

## Block-local documentation in workspace CI (18 December 2026)

At `087504544b504ec121c86531dd6db1924f0e374f` traced route strokes and layer identity in
`crates/hypercircuit/src/preview.rs`, dyadic wire validation in
`crates/hyperinterval/tests/split_division.rs` and contribution
row validation, batched truth tables and crossing grids in
`crates/hypermesh/src/surface_arrangement.rs`. These three files
went from 4/9 to 9/9 documented local declarations.

Added the tracked-source check to `.github/workflows/workspace.yml`
(P35, P37). Ran the actual shell step locally with pipe failure
propagation. It returned 1 on the five omissions and 0 after the
edits. Across 3,418 Rust paths all 1,235 block-local declarations
visited by the parser have literal descriptions. This includes
conditional branches and excludes macro bodies, generated members,
imports and local variable bindings. Semantic review remains separate.

Passed 82 surface arrangement tests, eight all-feature and six dyadic
division tests, two preview tests and three negotiated routing tests.
Private HTML, focused Clippy with warnings denied, strict pedantic
zizmor, formatting, 115 integration digests and 20 inventory tests
passed. Hosted CI was not run. Full workflows waived.

Local evidence branch `rustdoc-last-locals-20261218` at
`108384f46f5144d7f77a59477976b5bb74e702c7` retains `docs/evidence/2026-12-18-last-locals`
(18 files, 668,307 bytes, digest `b4fba09f46f2b0a301e6d06e434b2c09038707e9e19f6c699a98914ca042e1c3`).

## Model mesh registration and VTM command arguments (18 December 2026)

At `cb205620360d49fd907e2bef6c3dc7f2c9f5d660` reviewed `crates/hypervoxel/vtm-viewer/src/main.rs`,
`crates/hypervoxel/vtm-viewer/tests/input.rs` and
`crates/hypervoxel/vtm-viewer/README.md` (P6, P28–P30, P35).
The parent ignored a fourth positional argument and attempted to load
the file. The new process test saw the invalid model marker instead
of usage. Reject extra arguments before opening the model.

The single rendered entity covers all occupied chunks. Renamed its
private marker from `Chunk` to `ModelMesh`. Reviewed Bevy 0.16.1's
generated component implementation and trait defaults. Specify
table storage and mutable queries directly and inherit registration
and clone behavior. A headless registration test passed on both
versions, checking zero size, table storage, mutability, no required
components and default cloning. The existing startup test still
checks the combined mesh, signed chunk placement and shared face.

The parent had four undocumented emitted members among 16 items.
Private HTML and JSON passed with 15/15 items without defaults,
15/15 with defaults and 16/16 with all features. Each configuration
passed four unit tests and two process tests with matching expanded
descriptions, plus all-target Clippy. Used scratch ALSA development
files linked to the installed runtime. No desktop graphics session
was exercised. Passed formatting, 115 integration digests and 20
inventory tests. Full workflows waived.

Local evidence branch `rustdoc-model-mesh-20261218` at
`9e36fe8b7c49166695df76e00afbee1317fb11ba` retains `docs/evidence/2026-12-18-model-mesh`
(28 files, 623,387 bytes, digest `b1a3b10598e9383aee6f35f814dd6597033c63d046c3c94692ba080cbc36707b`).

## Staged evidence retention checks (18 December 2026)

At `1bff49084f459db8f9e06d45c6993a0665929780` reviewed `scripts/check-repository-budget.sh`,
the retention instructions in `docs/evidence-archive.md` and the
budget job in `.github/workflows/rust.yml` (P6, P37, retention budget).
Four regressions failed in `scripts/test-repository-budget.py`.
The old command accepted nested evidence under a crate, extended
the board exemption to a path with a trailing space, returned success
for an unavailable object and counted one file in an empty index.

Use Git's indexed sizes directly, check descendants of the crate
evidence roots and preserve whitespace when comparing the single
exempt path. The 4 MiB file limit and 256 MiB aggregate limit
are unchanged. Five isolated Git tests passed and now run in CI.
The staged total before this entry agreed with a separate recursive
Git tree listing at 5,066 paths and 174,798,883 bytes. Passed
ShellCheck, strict pedantic zizmor, formatting, 115 integration
digests and 20 audit tests. Hosted CI was not run. Full workflows
waived.

Local evidence branch `rustdoc-budget-guard-20261218` at
`fac63e931f2e0fa40cd7ec5bd5055ce502d91ef0` retains `docs/evidence/2026-12-18-budget-guard`
(16 files, 497,137 bytes, digest `148c08b4faae7b98d395e916a7f2146c25123dc3f3c2be7e5c808805730a3525`).

## Paired benchmark reports (18 December 2026)

At `4cf986705b32dac48786caf6a7bed2611c28b7a9` reviewed `scripts/compare-cache-probe.py`,
`scripts/compare-criterion-probe.py`, `scripts/compare-curve-budget-probe.py`
and their mesh, expression and Bézier producers (P35–P37). Reproduced
29 failing subcases in eight CLI tests. The cache script could replace
its CSV or even an input executable, the curve script could invalidate
an earlier report and normalize raw log bytes, and the Criterion
script accepted repeated identities and incomplete or inconsistent
measurements.

Require fresh outputs, positive timings and distinct workload records.
Cross-check Criterion means against the retained sample ratios and
compare actual sample sizes across runs, preserving group overrides.
`scripts/probe_support.py` shares affinity, executable fingerprints at
both ends and exclusive finite JSON report creation. This detects
persistent executable changes. It cannot certify intermediate file
contents or prevent an interrupted process leaving partial artifacts.

`scripts/test-comparison-probes.py` passed and runs in
`.github/workflows/rust.yml`. Ten existing benchmark-driver tests
passed. Ran each probe before and after with the same real executable
on both sides. Verified four 10,000-construction rows at 5,280,000
triangles each, two 30-observation expression measurements, and both
sets of 11 curve counts and evidence strings. These are reporting
checks only. No speed, geometry or certainty inference. Passed
formatting, strict pedantic zizmor, 115 integration digests and
20 audit tests. Full workflows waived.

Local evidence branch `rustdoc-probe-reports-20261218` at
`ca7b77e2f3c50270c8f79e24cb94b3f34b74fe66` retains `docs/evidence/2026-12-18-probe-reports`
(29 files, 671,875 bytes, digest `a6bca60621dab76e4946caa01f251a5cea5ca6ccee421dac36ba54dc37c6ab58`).

## Geometry test runners (18 December 2026)

At `351ecb206a6c92e03108fe8d7adf0cf3f5fc494a` compared `adversarial.txt`, `scripts/adversarial.sh`,
`scripts/adversarial-medium.sh`, `scripts/adversarial-long.sh`,
`fuzz/Cargo.toml` and the actual integration targets (P6, P35–P37).
The base driver omitted `fuzz_curve_revolve_solid`. Nonpositive or
misparsed duration arguments could remove the intended time limit.
The long preset mistook a rustup proxy for Miri, skipped a requested
campaign on missing tooling and selected Linux without enabling a
sanitizer. Twelve cases failed on the parent.

Run the missing target, validate the signed integer seconds, keep
locked dependency selections, check component availability and enable
nightly AddressSanitizer with either Cargo flag encoding. Distinguish
ordinary root checks from the separate opt-in full-resolution control.
Six isolated tests in `scripts/test-adversarial-drivers.py` passed
and run in `.github/workflows/rust.yml`.

Passed 13 root and 69 Hyperspatial tests, both feature checks, the
medium suite including five doctests through the long preset, and compilation of all 19 root
targets. Six tests in the focused Linux nightly AddressSanitizer build
passed and the executable contains `__asan_init`. Neither cargo-fuzz
nor the Miri component was installed. Their command selection was
exercised with stand-ins only. No campaign, full sanitizer sweep or
external control run is claimed. Passed ShellCheck, strict pedantic
zizmor, formatting, 115 integration digests and 20 audit tests.
Full workflows waived.

Local evidence branch `rustdoc-geometry-drivers-20261218` at
`772115b535285195b8375e45663d19567e5933fb` retains `docs/evidence/2026-12-18-geometry-drivers`
(22 files, 561,792 bytes, digest `81f1b537515ff2b1d180b3610ddc6ba27f973ca780991b9532ca5757f96ef812`).

## Interval scan and split Jacobian fixtures (18 December 2026)

At `15a1346d2e09b5359ff634617e76eca11fe57319` checked `scripts/interval_inventory.py` and
`scripts/test-interval-inventory.py` against sections 7 and 12 of
`docs/INTERVAL_REFACTOR_PLAN.md` (P35–P37). A fresh scan missed six
functions in `crates/hypersolve/src/jacobian_tests.rs` loaded by
`crates/hypersolve/src/jacobian.rs`. Three regressions failed for the
split test module, a package below a directory named tests and
provisional roles inferred from directory names. Use the nearest
manifest and package-relative source paths for these checks.

Refreshed `interval-inventory.tsv` twice with clean Alumina Interface
`ef5061183e4ccb741bb0e85fda253d1921232170` and firmware
`9c874b2b8f9e10e7ab7fcbe6fe3d325add525fb7`. Both scans produced
identical bytes with 7,589 lexical candidates and all 439 historical
reviews in order. Compared to a fresh parent scan, the six Jacobian
declarations are the only addition, with no removed rows. The earlier
checked-in snapshot also needed line and membership updates. All
external records matched. This scan does not certify body review or
cover macro expansions. Passed eleven scanner tests, six Jacobian
unit tests with dispatch tracing, formatting, 115 integration digests
and 20 audit tests. Full workflows waived.

Local evidence branch `rustdoc-interval-scanner-20261218` at
`dd76494b32ebf4af0f55daaee0e1b412d6dcb588` retains `docs/evidence/2026-12-18-interval-scanner`
(18 files, 4,705,177 bytes, digest `d79e5d286f2fb86b4588a4c86ccd3797283a45694a8cc2333845bc61aa089911`).

## Conic scale diagnostics (18 December 2026)

At `800c8ea19510d6fa7c4d5457bb555e9483f8cd5c` traced `crates/hyperbrep/src/geometry/transform.rs`
through `crates/hyperbrep/src/geometry.rs`, model transforms and
the plane-projection consumer (P4, P6, P8, P14, P30). The earlier
30 radical cancellations through 2⁻⁴⁰⁹⁶ on `38bd50995` all admitted
the strict sign and square root. They did not exhaust refinement.
A different input reproduces lost evidence. With t = 10⁻²⁰⁰⁰, use
diagonal factors 2, 2 and 2 + exp(π + 2t) − exp(π + t). Orientation
is positive. Comparing the last squared length with four returned
`PredicateUnresolved` (RealRefinement, Undecided). The curve and public
model returned `UnsupportedTransform` after rejecting the nonunit plane.
Separately, injecting a cached exhaustion into the original helper
returned success on unit axes. That checks the cache boundary only.

Retain the scale diagnostic if plane isometry is disproved. Propagate
terminal failures before the fallback. Keep independent isometry success
for an unresolved normal and for internal projections that collapse
the unused axis. No broader transform support is claimed. Regressions
cover circles and ellipses, strict and provisional callers, cached
retry, unchanged source bytes, validated native replay and subsequent
uniform scaling. Thirteen focused tests passed in debug and release,
and 52 release integrations passed across six suites.

All-feature Clippy on the library, private HTML and JSON passed.
The expanded harness has 443/443 documented registrations. All
5,216 ordinary and 5,374 test nonderived items had direct prose.
841 derived members in each inventory lacked direct text. Passed
formatting, 115 integration digests and 20 audit tests. Full
workflows waived.

Local evidence branch `rustdoc-arc-scale-20261218` at
`c85edd65b3859dda179924c7a77279f6d80197f6` retains `docs/evidence/2026-12-18-arc-scale`
(23 files, 580,365 bytes, digest `b9b3c3f8eedfb3f113e182d8d45e2672ec6139e31b1f86afdd9ddf21fdce747e`).

## Native strict float instruction coverage (18 December 2026)

At `765c12651d675526d9295bf4efd47d87ea1ad9e3` checked `scripts/check_interval_float_codegen.py`
against `crates/hyperinterval/conformance/float_cost.rs` and the
native target gates (P1, P35–P37). Rust 1.88 on x86_64 GNU emitted
two instances each of `Bounds<T>::hull` and `Bounds<T>::signs`.
Indexing disassembly by demangled name dropped both earlier bodies.
Eight cases in `scripts/test-interval-float-codegen.py` failed on
the parent, including forbidden arithmetic in the overwritten bodies.

Record every selected body with its address and instruction count,
parse GNU instruction rows with variable spacing, recognize named
comparison predicates and reject empty or undecoded records. Pin
Cargo to the target being checked and require an empty destination.
Nine regression tests passed and run in `.github/workflows/hyperinterval.yml`.
Compared the updated parser on byte-identical binaries first, then
ran the final explicit-target builds. Verified all 71, 72 and 71
selected bodies on 1.88.0, 1.95.0 and stable respectively. No
listed forbidden mnemonic appeared. Both widths passed all 16
MXCSR modes per toolchain. AArch64 used synthetic transcripts only.
Inspection is limited to the selected emitted blocks and opcode
patterns. Passed strict pedantic zizmor, formatting,
115 integration digests and 20 audit tests. Full workflows waived.

Local evidence branch `rustdoc-strict-float-codegen-20261218` at
`4f8cd32cba31580df2a604e6352f984fa79db561` retains `docs/evidence/2026-12-18-strict-float-codegen`
(25 files, 8,433,725 bytes, digest `c6390f9bff3de41e0a551053450daf034502c3901d348fd77fc9570e1b2e9b44`).

## Native interval test coverage validation (18 December 2026)

At `a32fd914278ba78cd5d5108136227ea708598d76` revisited `scripts/interval_coverage.py` and
`crates/hyperinterval/scripts/coverage.py` (P35–P37). The old
aggregation could replace an uncovered file with a duplicate record
or allow one inflated counter to conceal another file's gap. It also
permitted a missing `crates/hyperlattice-interval/src/lib.rs`
record despite executable arithmetic and error handling in that root.
Eight cases failed on the parent.

Reject duplicate file records, invalid counters and stale test
exclusions. Only the module-only Hyperinterval and Hyperdynamics
roots may lack records. Eight tests in
`scripts/test-interval-coverage.py` passed and run in
`.github/workflows/hyperinterval.yml`.

Both native all-feature runs passed 672 tests. All three coverage
commands exited 1 on both revisions for incomplete execution coverage.
Every file summary and production total matched using the same test
executables. Branch counts were unmeasured.

| Package | Lines | Regions | Functions |
| --- | ---: | ---: | ---: |
| Hyperlattice interval | 1,385/1,412 | 1,348/1,444 | 270/270 |
| Hyperdynamics | 5,070/5,473 | 4,689/5,641 | 593/665 |
| Hyperinterval | 5,177/5,209 | 6,675/7,133 | 552/552 |

The execution gaps remain open. No change to Rust sources or
coverage thresholds. Passed strict pedantic zizmor, formatting,
115 integration digests and 20 audit tests. Full workflows waived.

Local evidence branch `rustdoc-interval-metrics-20261218` at
`135cd2949d84e1e82a0f03bf65c0667fa1867396` retains `docs/evidence/2026-12-18-interval-metrics`
(25 files, 2,982,330 bytes, digest `42241652f6f96a5a29299251801f5126b8d22bdbc1f3c9e58baf86c8f73fe0ce`).

## Packaged smoke executable selection (18 December 2026)

At `8d84d618ec2b0d4a81ec1ce7228eab63af0cc069` reviewed `scripts/release-consumer-artifacts.py`,
`scripts/test-release-consumer-artifacts.py` and the Cargo message and
NUL-delimited path boundaries in `scripts/release-check.sh` (P35–P37).
A real Cargo test build of a bin has the same name, manifest and
target kind as the program. The parent accepted the test runner as
the application. Nine controls exposed that substitution, failed or
incomplete build streams, repeated completion, out-of-order results,
ambiguous paths, embedded separators and invalid request lists.

Require distinct names and output paths, a non-test profile and a
single successful completion after the selected artifacts. Emit no
paths for a failed selection. Preserved warm-build execution in
request order and rejection of missing, stale and foreign artifacts.
The fixture passed on Rust 1.88.0, 1.95.0 and stable. Passed release
script syntax, formatting, 115 integration digests and 20 audit tests.
Full workflows and the complete package build were waived. This
fixture exercises local Cargo output and does not qualify a release.

Local evidence branch `rustdoc-smoke-artifacts-20261218` at
`745216f23b2d276aaa79498075eac935a3c4736d` retains `docs/evidence/2026-12-18-smoke-artifacts`
(18 files, 492,278 bytes, digest `88330787b2adf2aead30373a4058d0c97173d3c13c5bbc932a85e1c2e8c12c50`).

## Package cache ownership and compiler layouts (18 December 2026)

At `2f45d5e24c225e7d1c2d229fd78808cfe1132f57` reviewed `scripts/release-package-cache.sh`,
`scripts/test-release-package-cache.sh` and package preparation in
`scripts/release-check.sh` (P35–P37). The parent removed 13 unrelated
entries in the fixture, including a marker through a directory link.
A first prefix correction left three nested package builds in place.
Cargo 1.100 stores fingerprints and outputs together under a package
and hash. The older tested versions use separate directories.

Check each directory down to the package before any removal, including
the consumer and FFI profiles. Limit build removal to the requested
package and a Cargo hash, and restrict dependency file extensions.
The release target remains a dedicated, idle tree during cleanup.
The regression checks sibling names, retained files, links, both
layouts and the actual fingerprints of a packaged dependency.

Rust 1.88.0, 1.95.0 and stable rebuilt a library and build script.
The linked release target retained its package marker. On 1.95.0 and
stable the stale registry control failed on the new symbol and a
fresh verification home passed. ShellCheck, formatting, 115 integration
digests and 20 audit tests passed. Full workflows and complete release
packaging were waived.

Local evidence branch `rustdoc-release-cache-20261218` at
`6a4091f69ea034b42fec3610a9526041ae953d56` retains `docs/evidence/2026-12-18-release-cache`
(18 files, 504,382 bytes, digest `fcf6eba736f00476a5ac0235462715cbf12a87271101e06447d15c374390f6c0`).

## Corpus inputs and reference handoff (18 December 2026)

At `8ac619d4c28cbadbcf5b53265d1918aa6e0e0123` reviewed `scripts/openscad-corpus/run.py`,
`scripts/openscad-corpus/reference.py`, `scripts/openscad-corpus/native.py`
and `scripts/openscad-corpus/README.md` (P30, P33–P37). Reproduced
ambiguous JSON accepted as agreement, source metadata copied into
outcomes, malformed manifest errors and native startup on cancelled
or inconsistent reports. Require unique JSON fields and finite numeric
values throughout. Transfer only path and digest from each manifest
entry. Pair every outcome from a completed reference collection with
its original source before creating native output. Preserve reported
failures. Promoted 27 failing subcases into
`scripts/openscad-corpus/test_manifest.py` and
`scripts/openscad-corpus/test_protocol.py`. All 39 tests passed with
a checksum-verified GNU time in scratch space.

Checked all 524 names and digest formats in
`scripts/openscad-corpus/corpus.json`. Compared
`scripts/openscad-corpus/controls/cube.scad` and
`scripts/openscad-corpus/controls/square.scad` with
`scripts/openscad-corpus/controls/cube.obj.fixture` and
`scripts/openscad-corpus/controls/square.svg.fixture`.
Checked oriented edges and face areas before and after subdivision
and opposite planar windings. A two-source pinned Git fixture with
stand-in processes retained both native failures.

Checked workspace dependencies, local versions, lock references,
registry checksum syntax and ignored products in
`scripts/openscad-corpus/Cargo.toml`, `scripts/openscad-corpus/Cargo.lock`,
`scripts/openscad-corpus/.gitignore`, `scripts/validated-dynamics/Cargo.toml`,
`scripts/validated-dynamics/Cargo.lock` and `scripts/validated-dynamics/.gitignore`.
Locked offline dynamics metadata passed. The missing sibling openscad-rs
and synaps-cad trees prevent full worker verification and comparison
with original pinned files. No source conformance claim. Formatting,
115 integration hashes and 20 audit tests passed. Full workflows waived.

Local evidence branch `rustdoc-corpus-inputs-20261218` at
`42138247428b50172645aaffb77f5b97a1c98b60` retains `docs/evidence/2026-12-18-corpus-inputs`
(20 files, 577,148 bytes, digest `46e4e696502607ab5f58cc3cc25ca330cc6a25d486c28a0c4eb256b1301b2d45`).

## Outline area messages and copper markers (18 December 2026)

At `f003c7585ac065f09c579166327744dc8ff6ec4c` traced `crates/hyperdrc/src/checks/layer.rs`
through native polygon area, retained profiles, the finite report
and the application dispatch (P9, P19, P29–P30, P35–P37).
Two overlapping KiCad rectangles gave a disconnection warning
at one square millimeter and a missing closed area warning at four.
The rule counts profiles whose native area exceeds a strict threshold.
Neither conclusion follows from that count. Corrected both messages,
`crates/hyperdrc/src/cli.rs`, `crates/hyperdrc/src/checks/README.md`
and `crates/hyperdrc/docs/design-readiness-plan.md`. Kept the checks,
severity, IDs and geometry. Compared every other JSON finding field
on the original overlapping inputs. Regressions cover repetition,
overlap, shared edges, equality, smaller closed area and failed input.

Traced the copper checks through `crates/hyperdrc/src/checks/layer/contours.rs`,
`crates/hyperdrc/src/checks/board/traces.rs` and
`crates/hyperdrc/src/checks/measurements.rs`. Both propagate refused
angle decisions and required projection failures on this revision.
Added a regression in `crates/hyperdrc/src/checks/layer/contour_regressions.rs`
for a V placed at 10^400. The qualifying remote tip gives a blocking
ring diagnostic with no substitute location. The local tip still
reports (4, 2). Neither tip needs a projection at ten degrees.

Discarded a stale 43-test rerun and corrected a test type ambiguity
before observing two message failures. Passed 85 focused tests,
seven downstream tests, strict Clippy, private Rustdoc and
2,387/2,387 expanded test descriptions. The ordinary and test builds
have 4,579 and 5,148 nonderived items with direct documentation.
781 and 788 generated trait members respectively still lack direct text.
Formatting, 115 integration hashes and 20 audit tests passed.
Full workflows waived.

Local evidence branch `rustdoc-outline-diagnostics-20261218` at
`147f548be7766786ef1542c0fd0bb663d6f48e45` retains `docs/evidence/2026-12-18-outline-diagnostics`
(31 files, 783,817 bytes, digest `80ef9637abb6d830af7c9dce89ee194f06436c725276b6f55aafb1e9aed22b33`).

## Native FFI regression programs (18 December 2026)

At `ffa63ddfb30d9967006932df3e09c58c93d4e35a` reviewed all 12 groups of real consumers (P28,
P30, P35–P37). The FFI workflow checked header syntax and Rust tests
without running these programs. Of 36 programs, the three Boolean
consumers still expected a predicate failure after an inverse pair of
13° rotations. The parent returned a cube for union and intersection
and empty geometry for difference and XOR. Preserved that input with
success assertions and retained all four typed failure checks using
the independently reproduced binary64 triple 13.1, 0.5, −(13.1 + 0.5).
This is a current decision limit. A future exact proof should promote
that case to a positive control and preserve undecided transport.

Shared the C buffer, support plane and signed volume checks through
`tests/ffi/mesh_checks.h`. C++ and Python continue nonempty results
through XOR with the cube. Also reviewed empty composition with invalid
operands, bounds, error recovery, null outputs, construction evidence,
exact integer extrusion, planar transforms and revolutions, polyhedra,
normal export and ownership in these files.

- `tests/ffi/boolean_failures.c`, `tests/ffi/boolean_failures.cpp`, `tests/ffi/boolean_failures.py`
- `tests/ffi/bounds_failures.c`, `tests/ffi/bounds_failures.cpp`, `tests/ffi/bounds_failures.py`
- `tests/ffi/construction_evidence.c`, `tests/ffi/construction_evidence.cpp`, `tests/ffi/construction_evidence.py`
- `tests/ffi/curve_constructor_failures.c`, `tests/ffi/curve_constructor_failures.cpp`, `tests/ffi/curve_constructor_failures.py`
- `tests/ffi/curve_operation_failures.c`, `tests/ffi/curve_operation_failures.cpp`, `tests/ffi/curve_operation_failures.py`
- `tests/ffi/empty_composition.c`, `tests/ffi/empty_composition.cpp`, `tests/ffi/empty_composition.py`
- `tests/ffi/exact_linear_modeling.c`, `tests/ffi/exact_linear_modeling.cpp`, `tests/ffi/exact_linear_modeling.py`
- `tests/ffi/native_boundary_failures.c`, `tests/ffi/native_boundary_failures.cpp`, `tests/ffi/native_boundary_failures.py`
- `tests/ffi/planar_operation_failures.c`, `tests/ffi/planar_operation_failures.cpp`, `tests/ffi/planar_operation_failures.py`
- `tests/ffi/polyhedral_construction.c`, `tests/ffi/polyhedral_construction.cpp`, `tests/ffi/polyhedral_construction.py`
- `tests/ffi/primitive_failures.c`, `tests/ffi/primitive_failures.cpp`, `tests/ffi/primitive_failures.py`
- `tests/ffi/transform_failures.c`, `tests/ffi/transform_failures.cpp`, `tests/ffi/transform_failures.py`

Added `scripts/test-ffi-consumers.py` to `.github/workflows/csgrs-ffi.yml`
and documented it in `crates/csgrs-ffi/README.md`. Include the C++ header
from a translation unit to avoid the standalone pragma warning.
All 36 programs passed twice against the Cargo-selected Linux shared
object, including after a rebuild. Deliberate assertion failures in all
three languages stopped the runner and left no temporary products.
Passed the three header checks, 14 FFI unit tests, release Clippy,
private Rustdoc, Zizmor, formatting, 115 integration hashes and 20
audit tests. Full workflows waived. No hosted CI or cross-platform
claim.

Local evidence branch `rustdoc-ffi-acceptance-20261218` at
`adc03f5071097ae2814bd739c53d9bcdda94f194` retains `docs/evidence/2026-12-18-ffi-acceptance`
(26 files, 523,115 bytes, digest `8d7148908aa250dfee8661b639fc00c9843fcfbeb872c564b929be08ec10f6b1`).

## Library workflow triggers and Rustdoc tests (18 December 2026)

At `c54226b4ed51c410dee13b93773ba2a0e5e8e180` checked the path filters for all ten Hyper crate
workflows against Cargo's activated host libraries (P35–P37). Both
push and pull request lists omitted Hyperinterval for
`.github/workflows/hypercurve.yml`, Hyperreal for
`.github/workflows/hyperinterval.yml` and the full Hyperlattice
Interval crate for `.github/workflows/hypersolve.yml`. Kept the WASI
runner covered and extended the three lists. The regression in
`scripts/test-workflow-paths.py` failed six times before the fix.
It checks explicit positive path lists for all-feature normal and
build dependencies. It does not model branch filters, target-specific
configurations, development edges or arbitrary YAML syntax.

Reviewed the same filters and jobs in `.github/workflows/hypergraphics.yml`,
`.github/workflows/hyperlattice.yml`, `.github/workflows/hypermesh.yml`,
`.github/workflows/hyperreal.yml`, `.github/workflows/hyperspatial.yml`,
`.github/workflows/hypertri.yml` and `.github/workflows/hyperdynamics.yml`.
Checked the three demo roots and manual deployment condition in
`.github/workflows/pages.yml`. Cross-checked the selected paths against
parsed YAML and checked shell syntax. No deployments attempted.

Added the expanded registration and gated summary regressions to
`.github/workflows/workspace.yml` using nightly for that step. The
workspace now also runs all-feature tests for the shared development
dependency perf-atlas, separately from the manual sweep. Passed 38 atlas
tests, six nightly Rustdoc tests, 14 field and 14 scope tests, the
new path guard, formatting and 115 integration digests. Offline Zizmor
reported no findings. Hosted execution and full workflows waived.

Local evidence branch `rustdoc-ci-coverage-20261218` at
`c859295fc74bae10e50d61957e4300cdcee09663` retains `docs/evidence/2026-12-18-ci-coverage`
(16 files, 501,138 bytes, digest `7aff1da04a08f2c24c16ae5df0b32f554db059f413266bd2ac8b6e904d829660`).

## HyperSpatial sanitizer campaign evidence (18 December 2026)

At `87aa0e424892b3fb989807c8c03e2c7413dbe3fa` reviewed `crates/hyperspatial/scripts/fuzz-smoke.py`
and `crates/hyperspatial/scripts/test_fuzz_smoke.py` against the locked
libFuzzer driver and six-byte target adapters (P33, P35–P38).
Reproduced 23 failing subcases. Require a single ordered initialization,
completion and matching driver total. Record the actual seed and check
explicit seeds, unique targets, integer flag ranges and directed input
lengths. Include Hyperlimit and local manifests in source hashes.
All eight tests passed. A simulated comparison of all thirteen workflow
targets preserved every unique initial case and duration. The real
nightly ASan normal-offset run with cargo-fuzz 0.13.2 took 45 input files
and advanced from 55 to 118 executions. Runs can include short inputs
that skip geometry. This does not establish geometric coverage.

Reviewed `crates/hyperspatial/scripts/source-consumer.py` and passed its
eight offline README consumers. Checked the four feature selections of
`crates/hyperspatial/scripts/representation-checks.sh` with Cargo tree
and checked shell syntax and ShellCheck. Passed four directed tests,
seven function coverage tests, 20 scope and registration tests, formatting
and 115 integration digests. Remaining sanitizer targets, complete
representation runs and full workflows waived. No Rust changes.

Local evidence branch `rustdoc-spatial-campaigns-20261218` at
`ce89230ecef99efbb64b73f6e20dceafe28537c2` retains `docs/evidence/2026-12-18-spatial-campaigns`
(24 files, 577,248 bytes, digest `5733048c38352ceca4f4799197dca8880222ddffa4327fd247684081401ce0f3`).

## KiCad graphic width validation (18 December 2026)

At `99f09476d2820dcb45c8cc7de83b57ddd4d90766` passed 23 existing graphics tests and
reproduced four failures through `crates/hyperdrc/src/kicad/graphic_regressions.rs`
(P6, P26, P29–P30). Invalid widths could become ordinary default-width
copper, vanish from the profile or pass a board minimum. Traced selection
and checked aggregation from `crates/hyperdrc/src/kicad.rs` through
`crates/hyperdrc/src/kicad/graphic_primitives.rs`,
`crates/hyperdrc/src/kicad/footprint_graphics.rs`,
`crates/hyperdrc/src/kicad/custom_pad.rs` and
`crates/hyperdrc/src/kicad/graphics.rs`. Updated
`crates/hyperdrc/src/kicad/README.md` including the limitations of
text estimates and finite sampling.

Retained direct-field precedence and defaults for absent widths. Check
arity, uniqueness at the selected level, scalar parsing and sign before
clamping or sampling. Preserve construction failures on required width
projections, including underflow. Filled disks and fixed-width stitched
lines need no width. The CLI reported an uncertain outline check for
a malformed arc and passed the same arc at 0.3 mm. Chord approximation,
unconsumed widths on skipped geometry and other malformed records remain
outside this result. No speed or total resource claim.

Passed 96 focused and 105 downstream tests, Clippy, formatting, 20 scope
and registration tests, 115 integration digests and all-feature private
HTML and JSON. HyperDRC documented 2,391 of 2,391 registered library tests
and all 4,582 ordinary and 5,151 test nonderived items in these inventories.
781 ordinary and 788 test derived members lack direct text. Full workflows
waived.

Local evidence branch `rustdoc-graphic-widths-20261218` at
`dd4a4eda090569dfea157c5922ea42fe6f4a4527` retains `docs/evidence/2026-12-18-graphic-widths`
(27 files, 797,104 bytes, digest `afaed57528615b64f310e7e8a12f90f8bf582ae506b1f47193e2aa9319469b6d`).

## Underdefined KiCad graphic polygons (18 December 2026)

At `4bc2ddd5a1fffad274bbee65cd9b672809f69728`, three new probes through
`crates/hyperdrc/src/kicad/graphic_regressions.rs` reproduced an
accepted partial board profile, a substituted custom pad and missing
footprint copper (P6, P26, P30). In
`crates/hyperdrc/src/kicad/graphic_primitives.rs` route filled polygons
through the same native ring validation for every length. Keep a failed
source for a stroked path with fewer than two positions. Verified the
area and boundary of a rotated open two-point stroke and exclusion of
artwork confined to noncopper layers. Documented the distinction in
`crates/hyperdrc/src/kicad.rs` and
`crates/hyperdrc/src/kicad/README.md`. The separate rule for short
zone outlines is unchanged. Degenerate strokes and other skipped
custom primitives still require separate review.

The CLI recorded uncertainty for a two-point filled outline and passed
a complete triangle. Passed 99 focused and 105 downstream tests, Clippy,
formatting, 20 scope and registration tests, 115 integration digests
and all-feature private HTML and JSON. HyperDRC documented 2,394 of
2,394 registered library tests and all 4,582 ordinary and 5,151 test
nonderived items in these inventories. 781 ordinary and 788 test derived
members lack direct text. Full workflows waived.

Local evidence branch `rustdoc-short-graphics-20261218` at
`50d2df821912a87938adcbe31ea7997ef5583ae2` retains `docs/evidence/2026-12-18-short-graphics`
(21 files, 763,713 bytes, digest `53a8ab4a345f3c3460c0f4e74c0d22a384e18c80bd3643f1da8b56dc04121cde`).

## Hypersolve external quadratic benchmark (18 December 2026)

At `ad805ee66e73938a1e4de124bf8bee0234600343` the compiler fixture in
`crates/hypersolve/benches/competitors/test-cgal-report.sh` exposed 12
accepted malformed records (P33, P35–P37). A separate negative control
changed the polynomial to x² − 3 and still produced the expected count
of 1,020,000. In `crates/hypersolve/benches/competitors/cgal_quadratic.cpp`
verify two distinct roots squaring to two before timing. The checksum
counts warmup and measured roots. The preflight does not independently
verify every measured solve. The driver
`crates/hypersolve/benches/competitors/run_cgal_quadratic.sh` now checks
one complete record, the workload identifier, count and positive finite
ordered timings before replacing the file. Native CGAL 6.0.1 passed and
the altered equation failed before timing. No performance comparison.

Documented the MPFR link and Python reader in `crates/hypersolve/README.md`,
`crates/hypersolve/benches/support/benchmark_report.rs` and
`crates/hypersolve/benchmarks.md`. Verified the generated row and retained
all previous measurements byte for byte. Reviewed the historical format
of `crates/hypersolve/cgal_quadratic_benchmarks.md` and the separate
`crates/hypersolve/scripts/test-algebraic-fiber-bench.sh` with its real
driver. Passed the report fixtures, ShellCheck, two catalog and four
README tests, example Clippy and private Rustdoc. Rechecked three
integration records after a stale digest failure. All 115 digests,
20 scope and registration tests and formatting passed. Full workflows
waived.

Local evidence branch `rustdoc-quadratic-report-20261218` at
`df900604ff16b2915870b33f0a54253b72f8e1f0` retains `docs/evidence/2026-12-18-quadratic-report`
(30 files, 517,284 bytes, digest `c4407ecdec68cba7b80866a267bd90c78b8ae1f21d2ef664a004ab55ce71751d`).

## Exactness checklist discovery (18 December 2026)

At `5cbd583c811be8308aeea5008b6370df4260771b` reproduced three Git errors and exit zero
from `crates/hyperlimit/scripts/generate_stack_exactness_file_audit.sh`
(P35–P37). It still used pre-integration sibling names. The output
covered 2,713 of 3,494 Rust sources and Cargo manifests. Five fixture
subcases in `scripts/test-rustdoc-scope.py` failed on that implementation.

Kept the shell entry point and replaced the static list with
`scripts/stack_exactness_audit.py` using the Git index reader in
`scripts/rustdoc_scope.py`. Include nonignored untracked input and
check every selected file before emitting Markdown. The current output
matches all 3,418 indexed Rust sources and 76 manifests in the clean
source inventory. Signals agreed on every shared path. A missing
tracked file, a symlink, a newline in a path or invalid text failed
without printing a partial checklist. Use a quiescent checkout.
Directory grouping does not establish package membership or review.

Marked `crates/hyperlimit/STACK_EXACTNESS_POLICY_FILE_AUDIT.md`
as a historical snapshot of `21998ba34`. Checked its original rows
and dispositions for byte preservation. This is not a new policy
review of those files. Passed 16 scope tests, six registration tests,
ShellCheck, formatting and 115 integration digests. Full workflows waived.

Local evidence branch `rustdoc-stack-inventory-20261218` at
`c5ed8aa57d28deadb0ee3992fdd048888481d52c` retains `docs/evidence/2026-12-18-stack-inventory`
(16 files, 546,418 bytes, digest `8cb97a5858beafd93985e68da3ac288d52b45b55d2cfd5807fe9fe3167a73d50`).

## Cache feature labels and Serde inventories (18 December 2026)

At `a4799709a6d04a331b25cffc1fd2f5c82ca3d762` five labels and two published node
counts failed `scripts/test-representation-drivers.py` (P26, P29, P33,
P35–P37). In `crates/hyperreal/src/real/convert.rs` binary64 views
survive without optional features. Either feature allows retaining a
warmed plain rational view on clone in
`crates/hyperreal/src/real/arithmetic/representation.rs`. Report the
Cargo switches used by `crates/hyperreal/scripts/representation_coverage.sh`.
Checked `crates/hyperlimit/scripts/representation_coverage.sh`,
`crates/hyperlattice/scripts/representation_coverage.sh` and
`crates/hypersolve/scripts/representation_coverage.sh` as well.
Captured all 17 invocations and resolved their features with Cargo.
Arguments and cache expectations matched the parent.

Corrected `crates/hyperreal/README.md`, `crates/hyperreal/COVERAGE.md`,
`crates/hypersolve/PERFORMANCE.md` and `crates/hypertri/PERFORMANCE.md`.
Checked the 70 private nodes and 18 shared constants in both Serde tests
and corrected `crates/hyperlimit/README.md` and
`crates/hyperlimit/PERFORMANCE.md`. Added both regressions to
`.github/workflows/workspace.yml`. Passed five cache checks, seven
README tests and 114 Hyperreal executions across the five configurations
in each of two builds (unoptimized and opt-level 1 with assertions and
overflow checks). Other crates' full matrices were not rerun.

Ran one release iteration per row through
`crates/hyperreal/scripts/memory_profile.sh` (20 recipes),
`crates/hyperlattice/scripts/allocation_profile.sh` (88 rows) and
`crates/hypersolve/scripts/allocation_profile.sh` (66 default rows,
36 migration rows with 30 parseable replay reports). Each rejected
zero. These checks establish invocation and output shape only.
ShellCheck, Zizmor, formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-representation-drivers-20261218` at
`dca7fc5d014e2ed3d57cd5741049476143997636` retains `docs/evidence/2026-12-18-representation-drivers`
(33 files, 579,814 bytes, digest `850e33d3da7572a935d8bf1eecd9c1011fc6e9a4e0bcefb8e7f746b438e962db`).

## KiCad text insertion and board angles (18 December 2026)

At `5abe83fd1b0bd9b24583af06ed74e7d38df8438c` all five new tests in
`crates/hyperdrc/src/kicad/graphic_regressions.rs` failed (P6, P26,
P30). The old rectangle rotated about a displaced center, added
the footprint angle to an absolute angle and rounded the anchor.
Checked the [9.0.5 parser](https://github.com/KiCad/kicad-source-mirror/blob/9.0.5/pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp#L3270-L3287)
and [rotation origin](https://github.com/KiCad/kicad-source-mirror/blob/9.0.5/pcbnew/pcb_text.cpp#L319-L328).
In `crates/hyperdrc/src/kicad/text.rs` justify the estimated box about
zero before placing it. In `crates/hyperdrc/src/kicad/pads.rs` and
`crates/hyperdrc/src/kicad/footprint_graphics.rs` retain decimal insertion
and board angle. In `crates/hyperdrc/src/kicad/custom_pad.rs` apply local
rotation before pad placement. Reject malformed placement on selected
boxes. Documented limits in `crates/hyperdrc/src/kicad.rs` and
`crates/hyperdrc/src/kicad/README.md`. No glyph containment guarantee.

Compared complete sets against independent rectangles and checked
boundary positions beyond binary64 range. The CLI passed a containing
outline and reported the expected 2.5 mm² strip and (3, 4) marker on a
crossing. Passed 104 focused and 105 downstream tests, Clippy, formatting,
22 inventory tests, 115 integration digests and all-feature private HTML
and JSON. Documented all 2,399 registered library tests and all 4,582
ordinary and 5,152 test nonderived items. 781 ordinary and 788 test
derived members lack direct text. Full workflows waived.

Local evidence branch `rustdoc-text-anchors-20261218` at
`e2927fc181c1ed1a92dd7a2a26764cdefe5f2333` retains `docs/evidence/2026-12-18-text-anchors`
(23 files, 791,733 bytes, digest `01707711f558a5ab3aac7a5f813e0aedd4f04bf031ed37c1fa4dc8a5aac2ce3f`).

## Cargo artifact identity in size reports (18 December 2026)

At `bdf202e87c6625f32fffa11f35d13d39254928d4` reproduced three stale native reports
with a configured host target and reused output directory (P35–P37).
In `crates/hypermesh/benchmarks/size-harness/measure.sh`,
`crates/hypertri/benchmarks/size-harness/measure.sh` and
`benchmarks/size-harness/measure.sh` check each expected path in the
current successful build before reporting, linking or copying. Share
the Cargo reader in `scripts/release-consumer-artifacts.py`. Added
`scripts/test-size-artifacts.py` to `.github/workflows/workspace.yml`.
Checked fresh and warm builds, stale paths and incomplete or ambiguous
library evidence. Preserved `scripts/test-release-consumer-artifacts.py`.

Updated `crates/hypermesh/benchmarks/size-harness/README.md`,
`crates/hypertri/benchmarks/size-harness/README.md` and
`benchmarks/size-harness/README.md`. Verified all 12 raw hashes from
the native and WASM Hypertri core and Hypermesh default reports.
Executed both native profiles. Checked the root dev shared and static
library outputs and WASM module. Mesh profiles used reduced optimization
and omitted optional tools. These are path checks without a size comparison.
Use isolated target directories. ShellCheck, Zizmor, formatting, 22
inventory tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-size-reports-20261218` at
`91955c8d5fc0fe873dd0e7a268a487fc416f9875` retains `docs/evidence/2026-12-18-size-reports`
(28 files, 548,215 bytes, digest `c367cd626be85c5923ac8f15ac473224981917e3763e31815e1a1933396fa906`).

## Hypercurve cross-stack gate selection (18 December 2026)

At `a370c7241adc9f074806d9cf83a752c1ca1d1e57` traced 36 Cargo invocations under
`crates/hypercurve/scripts/prepared-removal-all-hyper-gate.sh`.
Seventeen directories select the same root workspace. The two
phase-only options together reported success with no work. An aliased
log could overwrite the input evidence. Five subcases in
`scripts/test-prepared-gate.py` failed (P35–P37).

Run each requested phase once at the root and once in Hypervoxel
with locked dependencies. Check output aliases before writing, reject
conflicting phases and keep command failures visible through tee.
Updated `crates/hypercurve/PERFORMANCE.md` and added the regression
suite to `.github/workflows/workspace.yml`. Confirmed membership of
all 23 top-level Hyper crates. Cargo metadata lists 25 and nine packages
with 144 and four explicit benchmark targets, respectively.

The five gate tests, both all-feature dependency inventories, ShellCheck,
Zizmor, formatting, 22 inventory tests and 115 integration digests passed.
Real tests and sentinel benchmarks ran in two miniature workspaces.
No prepared API was removed. No full campaign or performance comparison
was run. First-tier contents still require review. Full workflows waived.

Local evidence branch `rustdoc-prepared-gate-20261218` at
`833ea6cf1b760c7e36dc75cf900afd9586015536` retains `docs/evidence/2026-12-18-prepared-gate`
(23 files, 532,075 bytes, digest `5a152be74aa3c27e269d197008d5be5c3209dd568a166563046f27e18101f12c`).

## WASI test evidence and solver coverage (18 December 2026)

At `be6b954ee67aae34771268f83d323738d5fef6aa` reproduced 26 failures in the initial
conformance reader probes. `crates/hyperinterval/conformance/wasi_libtest.py`
now requires completed Cargo records, distinct executables, a complete
listing and one passing result for every expected case (P26, P35–P37).
Reuse the count parser in `scripts/check_rustdoc_tests.py`. Keep explicit
empty listings for callers that allow them. Documented
`crates/hyperinterval/conformance/wasi-path.py` and added
`crates/hyperinterval/conformance/test_wasi_libtest.py` to
`.github/workflows/workspace.yml`. Covered the shared parser in
`scripts/test-workflow-paths.py`, `.github/workflows/hyperinterval.yml`,
`.github/workflows/hyperdynamics.yml` and `.github/workflows/hypersolve.yml`.

The full solver replay first stopped at the 32-bit degree-overflow test in
`crates/hypersolve/src/modular_gcd.rs` (709 host and 710 guest registrations)
and then at six affine replies against an expected two.
`crates/hyperinterval/conformance/wasi-solver.py` requires the overflow
witness on 32-bit targets. Require two identical native-matched rows per
Lagrange, mean-value and adaptive form from
`crates/hypersolve/tests/program_taylor_affine.rs`. The aborting
guest skipped both panic-based oracle regressions. In
`crates/hypersolve/tests/support/represented_roots.rs` expose excluded
lower endpoints and incorrect root counts as test-only errors. Assert
both exact outcomes in `crates/hypersolve/tests/represented_roots.rs`
and retain the panic checks when unwinding is available. All 78 root
tests now run on WASI. The completed solver run passed 1,981 direct
guest tests, 18 fresh replay cases and seven native platform cases.
All 4,212 Horner dispatch windows matched. Across the eight affected
all-feature harnesses, 181 native tests passed, 181 expanded registrations
and 819 non-derived items have prose. 119 derived members lack direct
prose. Clippy and private HTML and JSON builds passed.

Used Node 24.22.3 with stable Rust. Rust 1.95.0 and stable had identical
Hyperpath inventories (633 tests) and schedule output.
`crates/hyperinterval/conformance/wasi-dynamics.py` passed 203 direct
guest tests, 21 fresh replay cases and three native platform cases.
`crates/hyperinterval/conformance/wasi-tests.py` passed 315 guest,
nine native and five fresh replays with Clang 19 after correcting the
local linker path. This checks the maintained transcripts, not arbitrary
test output. Five reader tests, workflow path checks, Zizmor, formatting,
22 inventory tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-wasi-listings-20261218` at
`c40597de0c8cb5f85fe95e3260b2b584d21bb29d` retains `docs/evidence/2026-12-18-wasi-listings`
(92 files, 1,144,058 bytes, digest `ba39ceb632ca616e1ee7cf33bed0d4e30447f59918e115c3815b7ca9d6312f4e`).

## Alumina Q30 client evidence (18 December 2026)

At `76d5d1032bc9f465dd1206cd4f9c5b3ebc1274a5` reproduced missing and repeated
comparisons, incomplete or inconsistent timing rows, an overwritten
log, missing test-command attribution and a supplementary Unicode
path that failed TOML parsing. In
`crates/hyperinterval/scripts/alumina_conformance.py` require an empty
output directory, both completed test harnesses and all 300 cost rows
in alternating order. Check sample identity, completed work, elapsed
values and checksum agreement across both backends per operation.
Preserve the test command and distinguish validation failure from
process exit. Added `crates/hyperinterval/scripts/test_alumina_conformance.py`
to `.github/workflows/hyperinterval.yml` and updated
`crates/hyperinterval/conformance/README.md` (P26, P35–P37).

Ran `crates/hyperinterval/conformance/alumina_q30.rs` and
`crates/hyperinterval/conformance/fixed_cost.rs` with Rust 1.88.0.
The pre-delegation revision was absent from the first firmware checkout.
The later independent replay below used a second local repository.
Used `7c23c4eddc6ae60a2865822d3cfafb4efab4b4aa` from the available
Alumina checkout. All three comparisons passed. The original and
updated runs matched on every sample identifier, operation count
and checksum. No timing comparison or historical reproduction claimed.
Four client tests, Zizmor, formatting, 22 inventory tests and 115
integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-q30-client-20261218` at
`e7aa1b3e26af169c7943cea521de0ac1c4e4a5b4` retains `docs/evidence/2026-12-18-q30-client`
(21 files, 534,627 bytes, digest `76b21534e10b753c44f9cf57b9a03cc334aff5d1050c8fc0514fe1b023eefa76`).

## WebAssembly interval oracle and workload checks (18 December 2026)

At `d33d34c3e133a819639d0a9417bc27d4f36de6ae`, the guest accepted missing cases, empty and repeated
property or lattice inputs, wrapped ABI arguments and misplaced power
allowances. Two additional controls reproduced reversed inner bounds
and a nonfinite outer bound. In
`crates/hyperinterval/conformance/wasm-float/check.mjs`, validate
the ABI words before conversion, check the per-operation counts,
match unique property queries to operands, require every lattice seed
and dimension once per width and check finite ordered power bounds.
Keep arithmetic endpoint trap probes separate from conversions.
`crates/hyperinterval/conformance/wasm-float/oracle.py` accepted a
negative sample count as zero. Reject it and preserve large replay
seeds as decimal strings. Updated
`crates/hyperinterval/conformance/wasm-float/README.md` and added
`crates/hyperinterval/conformance/wasm-float/test-corpus.mjs` to
`.github/workflows/hyperinterval.yml`. All 16 tests passed, including
zero random samples with seed 9007199254740993. Counts cannot identify
every within-operation substitution (P26, P35–P37).

Reviewed `crates/hyperinterval/conformance/wasm-float/Cargo.toml`,
`crates/hyperinterval/conformance/wasm-float/Cargo.lock` and
`crates/hyperinterval/conformance/wasm-float/src/lib.rs` alongside
`crates/hyperinterval/conformance/wasm-float/instantiate.mjs`,
`crates/hyperinterval/conformance/wasm-float/stack.mjs`,
`crates/hyperinterval/conformance/wasm-float/browser.mjs` and
`crates/hyperinterval/conformance/wasm-float/unqualified.mjs`.
The last is a separate negative control, outside these qualified runs.
Stable Rust with Node 24.22.3 on bare WASM and WASI Preview 1 completed
61,575 arithmetic and 13,866 property checks, 38 traps, 612 chains for
each backend, 172,284 fixed calls, 56 dyadic conversions and four bridge
calls per target. WASI reported 105 guest tests. Chromium 156 matched
the bare arithmetic, layout and dyadic results. The default corpus
was byte-identical. On the same modules, both verifiers produced identical
reports including stack observations. Separate checkout paths produced
different module hashes. No binary-size or timing conclusion. Client
Clippy, codegen checks, Zizmor, formatting, 22 inventory tests and
115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-wasm-oracle-20261218` at
`8b9472b8a18fa94008a4d8043311ef10c6a89ab0` retains `docs/evidence/2026-12-18-wasm-oracle`
(48 files, 2,637,442 bytes, digest `3e167dd68f257a03dd82f9cffde6f0a2fa41ccce140c0ca8464849a9fd811fd7`).

## WASI lattice test listings and authored receipts (18 December 2026)

At `beaf74ad6fd7bcf4e7503e76e019f5fa722606df`, the inline checks in
`scripts/check_interval_wasm.py` accepted eleven damaged records.
They included missing, repeated and failed cases, truncated output,
inflated totals and contradictory source receipts. Match each ordinary
harness to its own guest listing and require a completed test with both
original source payloads for each centered replay. Keep named minima
and distinguish individual empty harnesses from empty selections.
Reused `crates/hyperinterval/conformance/wasi_libtest.py` and added
two regressions to `crates/hyperinterval/conformance/test_wasi_libtest.py`.
Updated `crates/hyperinterval/conformance/README.md`. Checked
`crates/hyperlattice-interval/conformance/run-wasi-test.mjs`,
`crates/hyperlattice-interval/tests/centered_replay.rs`,
`crates/hyperlattice-interval/tests/support/replay.rs` and
`crates/hyperinterval/tests/support/replay_receipt.rs` (P26, P35–P37).

Stable, 1.95.0 and 1.88.0 passed 105 guest cases across 13 selections
each. Rechecked the recorded runs after restoring command names in
diagnostics. The final readers rejected 76 damaged variations. Seven
reader tests, four Q30 tests, workflow path checks, formatting, 22
inventory tests and 115 integration digests passed. Used a temporary
verified WASI standard library for 1.88. The real bridge requires 1.95
and ran on both eligible toolchains. Full workflows waived.

Reviewed `crates/hyperinterval/conformance/wasm-dyadic/README.md`,
`crates/hyperinterval/conformance/wasm-real-bridge/check.mjs`
and `crates/hyperlattice-interval/conformance/primitive-layouts/README.md`.
Checked package versions and sources against locked all-feature
metadata and verified 71 registry checksums counting repetitions in
these standalone clients. Lockfiles include optional packages.

- `crates/hyperinterval/conformance/wasm-dyadic/Cargo.toml` and
  `crates/hyperinterval/conformance/wasm-dyadic/Cargo.lock`
- `crates/hyperinterval/conformance/wasm-real-bridge/Cargo.toml` and
  `crates/hyperinterval/conformance/wasm-real-bridge/Cargo.lock`
- `crates/hyperlattice-interval/conformance/primitive-layouts/Cargo.toml` and
  `crates/hyperlattice-interval/conformance/primitive-layouts/Cargo.lock`
- `crates/hyperlattice-interval/conformance/primitive-layouts/wasm/Cargo.toml` and
  `crates/hyperlattice-interval/conformance/primitive-layouts/wasm/Cargo.lock`
- `crates/hyperlattice-interval/conformance/fixed-wasm/Cargo.toml` and
  `crates/hyperlattice-interval/conformance/fixed-wasm/Cargo.lock`
- `crates/hyperlattice-interval/conformance/centered-wasm/Cargo.toml` and
  `crates/hyperlattice-interval/conformance/centered-wasm/Cargo.lock`

Local evidence branch `rustdoc-lattice-transcripts-20261218` at
`6ecef4f0a261541bae7e89317aad17006133eb35` retains `docs/evidence/2026-12-18-lattice-transcripts`
(45 files, 599,502 bytes, digest `6305d273f3694382582320d9b3359451fffcd99870e84ced972f3143a940dd19`).

## Independent Q30 replay and exact measurement endpoints (18 December 2026)

At `e35044e06201882bf49ef04748963f789fa2b832`, found the historical firmware in a second local
repository. Corrected the earlier availability note. On pre-delegation
`cb92f80c08ba13cb732dd2a3a4ad63ccdee5e1cd`, all three Rust 1.88
differential tests and validation of 300 paired rows passed. No speed
comparison. Used Interface `ef5061183e4ccb741bb0e85fda253d1921232170`
and firmware `2d68e82b7341db7b747b20e4ad1455a4c1113a00` for the
standalone clients below. Reconciled all four lockfiles with Cargo
metadata and checked 196 registry archive checksums counting repetitions.

For P8, P26 and P35–P37, the original `measurement` digest cannot
distinguish colliding endpoint strings or distinguish a digest from
a status sentinel. The new test failed against the original guest.
`crates/hyperinterval/conformance/alumina-measurements/wasm/src/lib.rs`
now also exposes a separate status, signs and reduced magnitudes.
`crates/hyperinterval/conformance/alumina-measurements/wasm/check.mjs`
compares every field to BigInt expectations. Across two instances,
6,030 successful measurements, 48 zero denominators and 2,660 negative
uncertainties retained all 8,738 original return words. All three invalid
requests trapped. Six independent field mutations on each of three
fixtures were rejected with unchanged digests. The test module grew from
958,804 to 960,475 bytes. Updated `crates/hyperinterval/conformance/alumina-measurements/README.md`.
Rust 1.95 private HTML and JSON passed with direct documentation on
all eight guest declarations. Five native tests and both Clippy runs passed.

For the transform client, reviewed the common seed walk in
`crates/hyperlattice-interval/conformance/alumina-foc/src/bin/probe_body.inc`,
the host in `crates/hyperlattice-interval/conformance/alumina-foc/wasm/check.mjs`
and its independent Q30 bounds in
`crates/hyperlattice-interval/conformance/alumina-foc/wasm/oracle.mjs` against
`crates/hyperlattice-interval/conformance/alumina-foc/README.md`. Seven native
tests, Clippy, private HTML and the Thumb check passed. Both Wasm orders
agreed on all 4,391 calls. Four simulated Cortex-M4 states each ran both
cold and warm, 35,128 calls total. No board timing claim.
Four Q30 runner tests, formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

- `crates/hyperinterval/conformance/alumina-measurements/Cargo.toml` and
  `crates/hyperinterval/conformance/alumina-measurements/Cargo.lock`
- `crates/hyperinterval/conformance/alumina-measurements/wasm/Cargo.toml` and
  `crates/hyperinterval/conformance/alumina-measurements/wasm/Cargo.lock`
- `crates/hyperlattice-interval/conformance/alumina-foc/Cargo.toml` and
  `crates/hyperlattice-interval/conformance/alumina-foc/Cargo.lock`
- `crates/hyperlattice-interval/conformance/alumina-foc/wasm/Cargo.toml` and
  `crates/hyperlattice-interval/conformance/alumina-foc/wasm/Cargo.lock`

Local evidence branch `rustdoc-alumina-replay-20261218` at
`014e5557617331f45e645958d58eaffb8dbd37eb` retains `docs/evidence/2026-12-18-alumina-replay`
(44 files, 775,764 bytes, digest `1d6de41cff6eab4de9cd55ac2642a662e29f8e3911f294db817713fde2669cd9`).

## HyperBREP benchmark receipt selection (18 December 2026)

At `65f35d150cdd051183f6b9d267f9864b710c777b`, `crates/hyperbrep/tools/benchmark_receipt.py`
rejected a full default run, overwrote inputs and earlier comparisons,
ignored an indented duplicate and rounded fractional nanoseconds and
the largest Rust duration. The optional `--without-tessellation` mode
checks the guarded pair in `crates/hyperbrep/benches/kernel.rs`
before excluding it. The original default requires every row. Convert
durations exactly and create outputs exclusively. Updated
`crates/hyperbrep/tools/README.md`. All 12 tests in
`crates/hyperbrep/tools/test_benchmark_receipt.py` passed and now
run in `.github/workflows/workspace.yml` (P35–P37).

Fresh release runs matched all 64 default and 66 all-feature case
names, units, iteration counts and checksums from the earlier kernel
record. Both cross-configuration comparisons failed as required.
These checks cover the maintained formatted harness. They cannot
certify geometry or timing equivalence. Zizmor, formatting, 22
inventory tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-brep-receipts-20261218` at
`63786da67bc6c5b501947072d7a66643c5691074` retains `docs/evidence/2026-12-18-brep-receipts`
(32 files, 664,103 bytes, digest `e27d241d80c9aa914b7e44d22cccbc89919e72abbff3ed470431cb44f8d91de3`).

## Explicit private fuzz binaries (18 December 2026)

At `921db048563e9af641017e8d6b5233d2ec66dcfb` checked the fuzz manifests, dependency and
feature selections, target paths and ignore rules below. Compared
all 927 resolved package records and 1,721 edges with Cargo metadata
and 801 registry checksums with cached archives. This checks lock
consistency, not dependency behavior. Hyperlattice and Hyperparts
ignore their fuzz locks. Resolved both offline in scratch and retained
the locks with the evidence.

- `crates/hyperbrep/fuzz/.gitignore`, `crates/hyperbrep/fuzz/Cargo.lock`, `crates/hyperbrep/fuzz/Cargo.toml`
- `crates/hypercurve/fuzz/.gitignore`, `crates/hypercurve/fuzz/Cargo.lock`, `crates/hypercurve/fuzz/Cargo.toml`
- `crates/hyperdynamics/fuzz/Cargo.lock`, `crates/hyperdynamics/fuzz/Cargo.toml`
- `crates/hyperevolution/fuzz/.gitignore`, `crates/hyperevolution/fuzz/Cargo.lock`, `crates/hyperevolution/fuzz/Cargo.toml`
- `crates/hypergraphics/fuzz/.gitignore`, `crates/hypergraphics/fuzz/Cargo.lock`, `crates/hypergraphics/fuzz/Cargo.toml`
- `crates/hyperinterval/fuzz/.gitignore`, `crates/hyperinterval/fuzz/Cargo.lock`, `crates/hyperinterval/fuzz/Cargo.toml`
- `crates/hyperlattice/fuzz/.gitignore`, `crates/hyperlattice/fuzz/Cargo.toml`
- `crates/hyperlimit/fuzz/Cargo.lock`, `crates/hyperlimit/fuzz/Cargo.toml`
- `crates/hypermesh/fuzz/.gitignore`, `crates/hypermesh/fuzz/Cargo.lock`, `crates/hypermesh/fuzz/Cargo.toml`
- `crates/hyperpack/fuzz/.gitignore`, `crates/hyperpack/fuzz/Cargo.lock`, `crates/hyperpack/fuzz/Cargo.toml`
- `crates/hyperparts/fuzz/.gitignore`, `crates/hyperparts/fuzz/Cargo.toml`
- `crates/hyperpath/fuzz/.gitignore`, `crates/hyperpath/fuzz/Cargo.lock`, `crates/hyperpath/fuzz/Cargo.toml`
- `crates/hyperphysics/fuzz/.gitignore`, `crates/hyperphysics/fuzz/Cargo.lock`, `crates/hyperphysics/fuzz/Cargo.toml`
- `crates/hyperreal/fuzz/.gitignore`, `crates/hyperreal/fuzz/Cargo.lock`, `crates/hyperreal/fuzz/Cargo.toml`
- `crates/hypersdf/fuzz/.gitignore`, `crates/hypersdf/fuzz/Cargo.lock`, `crates/hypersdf/fuzz/Cargo.toml`
- `crates/hypersolve/fuzz/.gitignore`, `crates/hypersolve/fuzz/Cargo.lock`, `crates/hypersolve/fuzz/Cargo.toml`
- `crates/hyperspatial/fuzz/.gitignore`, `crates/hyperspatial/fuzz/Cargo.lock`, `crates/hyperspatial/fuzz/Cargo.toml`
- `crates/hypertri/fuzz/.gitignore`, `crates/hypertri/fuzz/Cargo.lock`, `crates/hypertri/fuzz/Cargo.toml`
- `crates/hypervoxel/fuzz/.gitignore`, `crates/hypervoxel/fuzz/Cargo.lock`, `crates/hypervoxel/fuzz/Cargo.toml`
- `fuzz/Cargo.lock`, `fuzz/Cargo.toml`

All 201 binaries opt out of implicit docs. Explicit private Cargo
builds with warnings denied produced all-feature HTML and private
JSON including hidden items. Checked 1,661/1,661 non-derived items
and 201 rendered introductions with `scripts/test-fuzz-rustdoc.py`.
Hyperinterval and Hypersolve also passed with defaults on 78 binaries
and 429/429 non-derived items. Counts include repeated helpers.
114 and 14 derived members respectively lack direct text. Nested
libFuzzer callbacks may be absent from Rustdoc. Six negative probes
failed as expected, including swapped same-name outputs between
Hypercurve and Hyperpath.

`fuzz/README.md` omitted `fuzz_curve_revolve_solid` and grouped
open polyhedron admission with solid closure. Checked the corrected
claims against the mesh predicates and the target bodies. The new
manifest comparison in `scripts/test-adversarial-drivers.py`
reproduced the omission. All seven driver tests passed, along with
formatting, 22 inventory tests and 115 review digests. This P35–P37
review did not run fuzz campaigns. Full workflows waived.

Local evidence branch `rustdoc-fuzz-private-20261218` at
`510783dedfcc6b2860a6e9403aca9aa8aeae0a9f` retains `docs/evidence/2026-12-18-fuzz-private`
(46 files, 758,936 bytes, digest `92324cd363550b59c733f178dc9cb4237470a43870d50a4b6839363257ff71e6`).

## Hyperspatial configured probe selection and campaign guide (18 December 2026)

At `3ab082baad313a9817c4d3aefdffab90014ff6a5`, setting Cargo's build target to the native
triple sent 44 requests from `crates/hyperspatial/scripts/directed.py`
to a stale default example. Extended `scripts/release-consumer-artifacts.py`
to select the non-test example by manifest, target kind and name.
Checked completion and uniqueness before use. Record the path, digest
and configured target. Updated `.github/workflows/hyperspatial.yml`
and `crates/hyperspatial/docs/admission/e1-directed-testing.md`.
The driver completed all 44 normal-offset
and 176 complex atanh observations with the stale file untouched.
Successful selection changes subsequent random draws. Only two
normal-offset inputs matched the failed run. All 44 original inputs
also passed direct replay against the selected executable. Verified 270 source hashes per run, the probe
digest and all selected files (P35–P38). The digest precedes probing
and assumes no concurrent replacement.

Reconciled `crates/hyperspatial/fuzz/README.md` with the adapters,
target list and initial corpus. The previous guide omitted three targets
and two inverse scalar regressions. Added checks in
`crates/hyperspatial/scripts/test_fuzz_smoke.py` and
`crates/hyperspatial/scripts/test_directed.py`. The nightly ASan
complex atanh run used 213 initial files including 37 selected inputs,
advancing from 237 to 13,208 executions. Short inputs may skip geometry.
No coverage or performance claim.

Passed 21 spatial script tests, the Rust example test, fuzz binary
checks, release selection, size and workflow path tests, Zizmor, formatting,
22 inventory tests and 115 review digests. Other sanitizer campaigns and
full workflows waived.

Local evidence branch `rustdoc-spatial-guide-20261218` at
`fca14d24cf12bfe3dbe50e786b8ee31bd6cd7f04` retains `docs/evidence/2026-12-18-spatial-guide`
(38 files, 889,194 bytes, digest `e17e59e70a32eb2728bbb52f0cdcee7ccaf91eb5558f73fc585fd1ca9399e829`).

## Hyperreal directed scalar consistency (18 December 2026)

At `8d179f51e9978f47f59cae524ade3cb04499a62e`, answers and precision stages could be disjoint
while each overlapped the reference. Reproduced in Rust and Python.
`crates/hyperreal/examples/directed_scalar_probe/oracle.rs` now rejects
reversed references before signing and intersects exact closed ranges.
`crates/hyperreal/examples/directed_scalar_probe.rs` checks interval
samples, recognized rationals and cache facts for one shared value.
Tested interruption and retry at both interval precisions. The probe
previously reported exhaustion on abort. Each adaptive response in
`crates/hyperreal/examples/directed_scalar_bench.rs` must retain a
common point through the final step. Validation stays outside the timers.
This detects contradictions without requiring nested intervals or
establishing exact containment (P4, P6, P35–P38).

Checked the independent fraction replay and width schedule in
`crates/hyperreal/fuzz/directed/evidence.py` and
`crates/hyperreal/fuzz/directed/competitive.py`. Added regressions in
`crates/hyperreal/fuzz/directed/test_evidence.py` and
`crates/hyperreal/fuzz/directed/test_competitive.py`. Updated
`crates/hyperreal/fuzz/README.md`. Passed 15 Rust and 35 Python tests.
Across 22 classes, 176 probes, 88 selections and 204 samples on 34
selected inputs replayed successfully. Discarded a comparison that
reused the same binaries. Independently rebuilt parent executables
matched every non-timing field, including raw traces. No performance
or sanitizer qualification claim.

Private HTML and JSON passed on both examples. Direct docs covered
149/149 ordinary and 166/166 test-mode non-derived items and 15/15
expanded test registrations. Each example has ten derived gaps in
both configurations. Passed Clippy, formatting, 22 inventory tests
and 115 review digests. Full workflows waived.

Local evidence branch `rustdoc-directed-evidence-20261218` at
`c263006f3be9557c0db29c064b7e546ca95295e6` retains `docs/evidence/2026-12-18-directed-evidence`
(42 files, 1,132,733 bytes, digest `3b3c8e701027e9907e0e448007b11ecf74f02d2aaa037377aa5d5010754f9e33`).

## Directed scalar process replay (18 December 2026)

At `5d8b35029989effc98f1507082821e8896ca4320`, seven rehashed inconsistent records passed replay
(P35–P38). Reviewed `crates/hyperreal/fuzz/directed/campaign.py`
and `crates/hyperreal/fuzz/directed/competitive.py` from launch to
retained selection and statistics. Both now require the full driver
source inventory and check process identity, command, exit, timing
field, output names and digests. Apply those checks to the initial
listing too. A repeated sample cannot point at a different invocation
even when the measured times agree. The transcript cannot authenticate
the original execution. Documented replay requirements in
`crates/hyperreal/fuzz/README.md`.

Added regressions to `crates/hyperreal/fuzz/directed/test_campaign.py`
and `crates/hyperreal/fuzz/directed/test_competitive.py`.
Reviewed the independent bucket, shuffled case and tie rules in
`crates/hyperreal/fuzz/directed/lexicase.py` against
`crates/hyperreal/fuzz/directed/test_lexicase.py`, including all
729 three-by-two ternary matrices in both orders. All 42 tests passed
and now run in `.github/workflows/hyperreal.yml`. Replayed the actual
listing, 176 probes, 88 selections and 192 samples over 32 selected
inputs. No performance claim. Zizmor, formatting, 22 inventory tests
and 115 review digests passed. Full workflows waived.

Local evidence branch `rustdoc-scalar-replay-20261218` at
`e879120216efe123092e383e9a746d31198d4490` retains `docs/evidence/2026-12-18-scalar-replay`
(19 files, 1,039,892 bytes, digest `1bb8e56fabcc250e6bce5af99cb78de1a864c8cdd48c79f7df59757d2aafbb48`).

## Hyperreal directed query and representation inventory (18 December 2026)

At `72999c978ec735e78b937969bd391e4b216b90a5`, replay accepted four changes to a fresh Rust
response including a missing query paired with a shortened listing.
Checked the six ordered queries and all 22 private labels with their
public kinds against the compiled example, and the merged trace order
and counter domains against `crates/hyperreal/src/dispatch_trace.rs`.
`crates/hyperreal/fuzz/directed/evidence.py` now checks those fields
and both eight-byte inputs. Applied the inventory check at discovery
and replay in `crates/hyperreal/fuzz/directed/campaign.py` and the
input and precision checks to `crates/hyperreal/fuzz/directed/competitive.py`.
Updated `crates/hyperreal/fuzz/README.md`. These checks do not reconstruct
the private implementation or prove that every dispatch event was
recorded (P35–P38).

Added regressions to `crates/hyperreal/fuzz/directed/test_campaign.py`,
`crates/hyperreal/fuzz/directed/test_competitive.py` and
`crates/hyperreal/fuzz/directed/test_evidence.py`. Reproduced 21
failing subcases and two more on the retained input. All 48 tests
passed including the historical mixed-number fixture. The four native
mutations failed as required. Replayed 176 probes, 88 selections and
210 samples over 35 selected inputs. Formatting, 22 inventory tests
and 115 review digests passed. No speed claim. Full workflows waived.

Local evidence branch `rustdoc-scalar-inventory-20261218` at
`59cf8a3e874091c03dfbe6d6e9fd12a77322b320` retains `docs/evidence/2026-12-18-scalar-inventory`
(25 files, 1,107,752 bytes, digest `e0717f3254d6360b8d6a8f50ca0d2c7e50bf7ad0321197dfbc24d19c8d8b38ed`).

## Initial atlas time stops (18 December 2026)

At `e114aa7469e9955bd8db9e30502ddcde3ac24d00`, the grid marked a failed initial call
as successful. The duration survived but the decision and message did
not. Traced both clocks, callback inspection, drops and the separate
heap and stack windows through sweep, fuzz and grid in
`crates/perf-atlas/src/lib.rs` and `crates/perf-atlas/src/stack.rs`.
Stopped warm-ups now retain their own outcome. The timer ends at
callback return and excludes stack setup, scanning and destruction.
This can change sampling near the threshold. Inspected the HTML,
hover data, sparse grid stops, historical outcomes and resource
projection in `scripts/perf-atlas/render.py`. Updated
`scripts/perf-atlas/README.md` and `docs/MIGRATIONS.md`.
No completion or speed claim follows from the duration (P6, P35–P37).

Reproduced the false grid flag and four failing renderer cases.
Reviewed `crates/perf-atlas/tests/time_ceiling.rs` and
`scripts/perf-atlas/test_ceiling_outcome.py`. Rendered both Rust
reports with eight failures and four qualified successes each.
All 14 default and 39 all-feature Rust tests including doctests
passed, as did ten renderer tests. Checked the two rail callbacks in
`crates/hyperparts/examples/perf_atlas.rs` against axes, labels and
completion in `crates/hyperparts/tests/test_atlas_report.py`.
All 39 disjoint and three contact measurements completed on both
trees. Added both Python checks to `.github/workflows/workspace.yml`.
Workflow path and strict zizmor checks passed.

Private HTML and JSON passed with 209/209 default and 357/357
all-feature nonderived library items. Respectively 28 and 42 derived
members lack direct text. Both configurations covered all eight named
integration items and the one expanded test. Saved HTML before JSON
generation and passed the built library and dependency directories
explicitly to integration Rustdoc. Both Wasm library checks, Clippy,
formatting, 22 inventory tests and 115 review hashes passed.
Full workflows waived.

Local evidence branch `rustdoc-atlas-contract-20261218` at
`8678462fa0c2f3d70fd7c93b513aa6f93e121d2c` retains `docs/evidence/2026-12-18-atlas-contract`
(55 files, 804,013 bytes, digest `3a2ac43a28ea9f727051218b67034407682d4724229014b7b6959e0978333a8c`).

## FOC replay schedule and signed returns (18 December 2026)

Reviewed `crates/hyperlattice-interval/conformance/alumina-foc/check-thumb.py`
through target builds, linking, segment and symbol checks, simulated
registers, touched stack observations and CLI output. At
`8f3ba255b64bd822cf17bc8ac1afef902e9ce67f` the simulator accepted a changed call log.
Two repeated calls replaced a wrap control and a range case, a fourth
argument disappeared at register assignment and a digest changed by
2^64 survived truncation. The actual Node output was correct.

Checked `crates/hyperlattice-interval/conformance/alumina-foc/thumb_replay.py`
against `crates/hyperlattice-interval/conformance/alumina-foc/wasm/check.mjs`
and `crates/hyperlattice-interval/conformance/alumina-foc/wasm/lib.rs`. Both complete
sequences, return encodings and repeated observations are checked before
simulation. The independent numerical oracle remains in Node. Updated
`crates/hyperlattice-interval/conformance/alumina-foc/README.md` and
`.github/workflows/hyperlattice.yml`. All four individual changes
were rejected, as was their combination. Seven tests in
`crates/hyperlattice-interval/conformance/alumina-foc/test_thumb_replay.py`
passed under normal and optimized Python (P35–P38).

Rust 1.88.0 and Node 24.22.3 with the same sibling revisions as the
Alumina client review produced identical call logs and linked images
before and after the change. Each full run checked 35,128 simulated
calls. Verified symlink invocation and refusal of an existing output
directory. No physical board or universal stack claim. Formatting,
workflow paths, strict zizmor, 22 inventory tests and 115 review
hashes passed. Full workflows waived.

Local evidence branch `rustdoc-thumb-replay-20261218` at
`f5a48ae888a8fc331808c1954fac1047cbaf3446` retains `docs/evidence/2026-12-18-thumb-replay`
(28 files, 998,640 bytes, digest `10dc2a9bb1fd3dbc95966a5b9c28095612ff1e1b90c2ebca74e76f2e8278e31e`).

## Nested voxel debugger (18 December 2026)

Reviewed `crates/hypervoxel/.vscode/launch.json`,
`crates/hypervoxel/.vscode/settings.json` and
`crates/hypervoxel/.vscode/lldb_formatters.py` at
`5fe0d7fb379b778c394c5e4f6dd153dd17a7aa14`. Four profiles referenced missing targets.
The test selector matched zero of 90 tests. The viewer profiles lacked
usable model paths and the voxelizer lacked two arguments. Retained
the three viewer builds, added file prompts and the full voxelizer
argument sequence, selected both Bevy examples and the two packed
type test modules. Confirmed both type paths and bit layouts against
`crates/hypervoxel/voxelis/src/core/block_id.rs` and
`crates/hypervoxel/voxelis/src/core/traversal_depth.rs`. LLDB 19.1.7
reported spurious warnings on both successful registrations. The
callbacks now check command results and decline unreadable or
wrong-width fields. No geometry changes (P6, P35–P37).

Five checks in `crates/hypervoxel/tests/test_debugger.py`, now in
`.github/workflows/workspace.yml`, and 26 selected Rust tests passed.
LLDB showed the same branch and depth fields without those warnings.
After resolving an isolated ALSA library path, twelve headless viewer,
example and voxelizer tests passed. Voxelized a triangle, read it
back in the viewer and stopped at the application constructor. First
attempt reached a missing display. No interactive editor, GUI or
release viewer validation. Formatting, strict zizmor, workflow paths,
22 inventory tests and 115 review digests passed. Full workflows waived.

Local evidence branch `rustdoc-voxel-debug-20261218` at
`6fde0d624c4b0c130e31099111d5c0bbae632f40` retains `docs/evidence/2026-12-18-voxel-debug`
(42 files, 695,614 bytes, digest `2e57e78662946d4e9c3bec67211f23a1f73e7143b0e48b969352be1875f57c87`).

## Reconstruct the historical comparison import (18 December 2026)

At `dfc851ccff83abad91cfdddccf39428155592370`, the evidence checkout alone had 51
integrity failures including five unmaterialized LFS pointers. Reviewed
`crates/comparisons/scripts/verify-import.py` against the split tree,
staged mode and blob identity, link bytes, materialized payloads and
source adaptations. Added an explicit import root. Reject duplicate
adaptations, noncanonical inventory paths and nonregular adaptations.
Corrected the replay instructions in `crates/comparisons/INTEGRATION.md`.
`crates/comparisons/scripts/replay-import.sh` combines two pinned
Git trees in a disposable index with three excluded packages. Online
and offline runs both matched the original staged report byte for byte
over 74,821 regular files (3,779,236,823 bytes) and 44 links. Confirmed
cleanup after success and missing input. No numerical revalidation
or historical performance claim (P6, P35–P38).

Reviewed selection, dependencies, planning, copy, restart, relative links,
verification and staging in `crates/comparisons/scripts/consolidate-audits.py`.
Two restart tests depended on the umask. Reproduced replacement of
an earlier source before detecting mode drift in a later copy. Validate
original and existing copy modes and link identity before replacement,
and check modes after copying. Migration remains a sequence of file
operations requiring exclusive access. Ran no destructive historical
migration. Archive-only verification retains the one known ledger
digest mismatch.

All eight `crates/comparisons/scripts/test-verify-import.py` tests
and ten `crates/comparisons/scripts/test-consolidate-audits.py` tests
passed under normal and optimized Python with masks 002, 022 and 077.
Added disposable tests to `.github/workflows/workspace.yml`. ShellCheck,
workflow paths, strict zizmor, formatting, 22 inventory tests and 115
review digests passed. Full workflows waived.

Local evidence branch `rustdoc-comparison-integrity-20261218` at
`488ebf90e2b5f449a8401db25e07350b13227e6e` retains `docs/evidence/2026-12-18-comparison-integrity`
(40 files, 537,711 bytes, digest `f4fbc845f221153092bd7685b36b35229371da12037b52570f73fbc5ec5c3d2e`).

## Legacy comparison index verification (18 December 2026)

Reviewed `crates/comparisons/scripts/verify-audit-migration.py`
including the staged reader, syntax selection, Cargo metadata and
archived dependency invocation. At `80423b299b005950a74750756c80a8c85591fb87`, optimized
Python removed the digest and mode checks, a required delimiter read
and a child wait. Reproduced false acceptance of changed staged bytes
and absent Cargo sources, plus failure reading the next blob. Reused
the index reader from `crates/comparisons/scripts/verify-import.py`
and the framed blob reader in `scripts/evidence_archive.py`. Checked
the recorded size as well as the mode and digest (P6, P35–P38).

Added `crates/comparisons/scripts/test-verify-audit-migration.py`
and exercised `scripts/test-evidence-archive.py` and both companion
suites in normal and optimized Python. All 25 tests passed per
configuration. Added checks to `.github/workflows/workspace.yml`.
The complete historical index still fails on the one recorded progress
ledger mismatch. The other 38,301 files matched 23,300 distinct blobs.
No original compatibility links recreated, archived checker executed
or numerical results revalidated. Formatting, strict zizmor, workflow
paths, 22 inventory tests and 115 integration digests passed. Full
workflows waived.

Local evidence branch `rustdoc-migration-index-20261218` at
`19148ea80853e4aee326adea0a29ca86e6ce5027` retains `docs/evidence/2026-12-18-migration-index`
(18 files, 504,633 bytes, digest `58f42a2a1548c5c3561bc9948273cd4e5ab5b6f556101537e0dd7a674375d80f`).

## Hyperreal qualification and proof inputs (18 December 2026)

Reviewed `crates/hyperreal/scripts/check_verification_acceptance.py`,
`crates/hyperreal/scripts/verus_dependencies.py`,
`crates/hyperreal/scripts/verify_verus.py`,
`crates/hyperreal/verification/test_acceptance.py` and
`crates/hyperreal/verification/test_dependency_identity.py` against
`crates/hyperreal/verification/README.md`,
`crates/hyperreal/verification/acceptance.json`,
`crates/hyperreal/verification/toolchain.json` and the workflow.
At `c47b579b3f479d22fc3e293522f5cef8be28bf99` the 210 proof input hashes omitted the
workspace lockfile. A stray local lockfile also took precedence over
the production pins. Reproduced these gaps, stale qualification after
workspace, workload and fixture changes, duplicate fields and noninteger
schema acceptance (P6, P35–P38).

Both inventories now cover the same 411 inputs (344 previously in
qualification), including 42 fuzz seeds and the benchmark dependency.
The proof report also binds the assessment itself. Checked all 412
digests. All 14 acceptance and dependency tests and 48 directed tests
passed in normal and optimized Python. Pinned Verus verified 614 units
with zero errors before and after, covering 95 production contracts
and 119 model theorems. The completion gate still rejects 13 open groups
and pending baseline qualification. No whole-crate proof or empirical
parity claim. Formatting, 22 inventory tests and 115 integration digests
passed. Full workflows waived.

Local evidence branch `rustdoc-verification-inputs-20261218` at
`4fb43e0a1232bcd0728228c3b351e4998685534d` retains `docs/evidence/2026-12-18-verification-inputs`
(23 files, 669,985 bytes, digest `8607412495b3c4258c22e0398ad27354f275b9b45810aeb04d61bc475cd5c719`).

## Hyperreal mutation identity (18 December 2026)

At `78a34609c7a099ffb8d859b7ad36343c104fa3d5`, duplicate mutation sites could reach
Verus in the kernel and structural suites under optimized Python.
Reproduced with `crates/hyperreal/verification/test_acceptance.py`.
One shared guard now requires a unique site and a changed source in
`crates/hyperreal/verification/test_rejections.py`,
`crates/hyperreal/verification/test_bound_rejections.py`,
`crates/hyperreal/verification/test_cache_rejections.py` and
`crates/hyperreal/verification/test_structural_rejections.py`.
Updated `crates/hyperreal/verification/README.md` (P6, P35–P38).

All 16 guard tests passed in normal and optimized Python. In optimized
mode Verus verified the original 614 units with zero errors, then
rejected 97 kernel and theorem mutations, one assumption bypass,
39 bound method, 17 denotation, 19 cache and 21 public carrier
mutations. The 13 open proof groups remain open. Formatting, 22
inventory tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-proof-rejections-20261218` at
`618672dc880b3e963050187c14f2e365e2be0854` retains `docs/evidence/2026-12-18-proof-rejections`
(14 files, 513,571 bytes, digest `5ecdd5ceb868751f5d043ad213ff0f0ce8c80f72274319d13d1a37bb304f0416`).

## Fixed lattice call schedule (18 December 2026)

Rechecked `crates/hyperlattice-interval/conformance/fixed-wasm/check.mjs`
and `crates/hyperlattice-interval/conformance/no_alloc_wasm.rs` with
the interval runner. At `52f5a83090c9f4f32244ea4afc90258ecd245231` the host accepted an empty
input array, repeated inputs, a missing or duplicated depth, the wrong
order and a substituted probe in both bare and WASI builds. Four changes
preserved the published count. Added an independent check of each call
before argument coercion in
`crates/hyperlattice-interval/conformance/fixed-wasm/schedule.mjs`,
tests in `crates/hyperinterval/conformance/wasm-float/test-corpus.mjs`
and usage in `crates/hyperinterval/conformance/README.md` (P6, P35–P38).

Both stable runners rejected all six damaged schedules and completed
172,284 original calls each on unchanged guests. Each ran 61,575
arithmetic cases and 13,866 properties. All 17 Node tests passed.
Digests retain their existing limits. No universal allocation or
termination claim. Formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-fixed-wasm-20261218` at
`b520bac5b7043fc4787ac86e1cea72cbc8ed2871` retains `docs/evidence/2026-12-18-fixed-wasm`
(25 files, 502,766 bytes, digest `320842a72bd51629d97d7bb967cd300572433fa0e00af191746db8933da5ce5b`).

## Criterion evidence integrity (18 December 2026)

Reviewed `crates/comparisons/scripts/analyze-criterion.mjs` and
`crates/comparisons/scripts/measurement-status.mjs` against the four
benchmark targets, shared registration helper and the memory report.
At `a4554bb73f43bd6f31c7916232838ca1a98459cc` the reader overwrote duplicate IDs and ambiguous
Hyper peers, accepted empty or malformed samples and could render
a 95% label regardless of the reported level. Added regression cases
in `crates/comparisons/scripts/test-analyze-criterion.mjs` and
documented the accepted pairs in `crates/comparisons/README.md`.
Recomputed median point estimates from paired samples and checked
Tukey fence order, interval levels and finite ratios (P6, P35–P38).

All 19 Node tests passed. Matched 85 pinned external source hashes
and collected 48 Criterion measurements for 16 operations. For both
native tiers all summary, TSV and Markdown bytes matched the parent.
JSON matched except for generation time. These short samples exercise
the report path only. The analyzer does not authenticate timestamps
or reconstruct bootstrap distributions. Formatting, 22 inventory
tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-criterion-pairs-20261218` at
`1b2efa10c6ae4738726199a61428cba994536979` retains `docs/evidence/2026-12-18-criterion-pairs`
(21 files, 638,833 bytes, digest `21f370392c63b29e3849579ea8a67531877e922d0f0543d707dbd8a80bdd7d98`).

## Delaunay fixture completion (18 December 2026)

At `e854f28e9201ab09ca4e110edc718973826395cc` the six-site benchmark accepted a missing
native triangle in both tiers and an approximate Hypertri receipt.
Reviewed the enumeration in `crates/comparisons/cpp/empty_circle_complex.h`,
its two callers in `crates/comparisons/cpp/exactcore_oracle.cpp` and
`crates/comparisons/cpp/exactcore_bench.cpp`, and the fixture boundary in
`crates/comparisons/cpp/exactcore_bench.h`. Independently checked all
20 triples by integer determinants. Require the five hull edges with
site 5 in the builders' enumeration order and verify Rust dimension,
sites and certainty (P6, P8, P35–P38).

Shared the Rust check in `crates/comparisons/src/planar_benchmark.rs`
between `crates/comparisons/benches/comparable.rs` and
`crates/comparisons/src/memory_operations.rs`. Updated
`crates/comparisons/src/operation_catalog.rs`,
`crates/comparisons/src/bin/memory_sweep.rs` and
`crates/comparisons/scripts/measurement-status.mjs`. The new
`triangulation.delaunay_complex.checked` ID separates the changed
workload from the retired measurements. See
`crates/comparisons/INTEGRATION.md` and `crates/comparisons/README.md`.

The changed smoke runs rejected all three injected faults. Exercised
`crates/comparisons/tests/coverage_manifest.rs`,
`crates/comparisons/tests/triangulation.rs` and
`crates/comparisons/scripts/test-analyze-criterion.mjs`.
Serialized default selections passed 43 with one ignore. All features
passed 139 with 18 ignores including the duplicate-site discrepancy.
All 480 dev Criterion cases, two isolated memory workers, 19 Node
tests and all-feature Clippy passed. No speed or memory comparison.
Private HTML and JSON checks covered both feature selections and the
memory worker where enabled. All counted non-derived items had direct
text. The library and memory worker still show 23 and 19 derived gaps
respectively. Expanded tests matched 44 default and 61 all-feature
registrations. Formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-delaunay-fixtures-20261218` at
`137d08a2ec6842949dcd797bb8fd73f56c6f9015` retains `docs/evidence/2026-12-18-delaunay-fixtures`
(51 files, 701,115 bytes, digest `f0995c09675a44812e5beacc1796bac202c1fe4b5fb2fb32b4b5455336d42bc0`).

## Exact OFF and CGAL volume summaries (18 December 2026)

Reviewed `crates/hypermesh/competitive/cgal-epeck/main.cpp` against
the pinned CGAL 6.0.3 headers and the Rust exporter. At
`140a76bee71a8a5bd1a769548a964cfb1f82cd67`, trailing data and count suffixes passed, a zero
denominator terminated the process, intersecting shells exceeded a
20-second timeout and a finite large exact volume produced invalid
JSON. Require complete counts and records, check rational fields before
conversion and check self-intersection before the volume predicate.
Preserve exact volume strings and distinguish empty geometry from
unavailable volumes. A nonfinite display projection becomes JSON null
(P6, P8, P35–P38). Input validation and summary construction are
outside the Boolean timer and can affect total process cost.

Updated `crates/hypermesh/competitive/cgal-epeck/README.md`,
registered `crates/hypermesh/competitive/cgal-epeck/test_adapter.py`
in `crates/hypermesh/competitive/cgal-epeck/CMakeLists.txt` and
passed all six cases through CTest and optimized Python. Both
`crates/hypermesh/examples/export_cgal_exact_off.rs` tests passed.
Compared the old and new releases on dense coplanar boxes, eight
tetrahedral shells, 64-bit shifts of rational boxes and a 512-bit
dyadic flattening. All 16 exact volumes matched independent formulas.
The flags and mesh counts matched the original output. These checks
do not establish set equality or a new performance comparison.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-cgal-fixture-20261218` at
`15382b5cf80b6ae5717265ed04edbd963fe67fff` retains `docs/evidence/2026-12-18-cgal-fixture`
(40 files, 555,466 bytes, digest `d2cb99a24110f0ef0cbcaec6ee80206bc73edc0253fbca46aca2e647ee0d99e9`).

## Nuxt viewer and published WASM bindings (18 December 2026)

At `2c0d720ce2cc1e9a927d469b2fa66888437267cf`, the installed package lacked the local
curve type, two routes displayed errors, four discarded the draw
indices, home navigation produced a double slash and the old animation
kept running. Reproduced seven application type errors. Checked
`examples/wasm-nuxt4/.gitignore`, `examples/wasm-nuxt4/tsconfig.json`,
`examples/wasm-nuxt4/nuxt.config.ts`, `examples/wasm-nuxt4/app/app.vue`
and the empty `examples/wasm-nuxt4/composables/useWasm.ts`. Checked
the source and integrity fields of all 914 original and 894 revised
locked sources in `examples/wasm-nuxt4/yarn.lock`. No review of
third-party internals beyond the bindings and affected renderer paths.

`examples/wasm-nuxt4/package.json` and
`examples/wasm-nuxt4/composables/useCsgrsJs.ts` use the same published
0.20.1 module for code and types. Checked array layout and indexed
geometry disposal in `examples/wasm-nuxt4/types/index.ts` and
`examples/wasm-nuxt4/components/Viewer.vue`. The sampled disk's
expanded sketch data had 90 corners but referenced only 32. The mesh
export references all 90. Use it for both profile rows and perform
the sweep before placement. Corrected the elapsed time and checked
the route and model definitions in

- `examples/wasm-nuxt4/app/layouts/default.vue`
- `examples/wasm-nuxt4/app/pages/index.vue`
- `examples/wasm-nuxt4/app/pages/primitives.vue`
- `examples/wasm-nuxt4/app/pages/array-boolean.vue`
- `examples/wasm-nuxt4/app/pages/bigger-boolean.vue`
- `examples/wasm-nuxt4/app/pages/curve.vue`
- `examples/wasm-nuxt4/app/pages/animated-booleans.vue`

`examples/wasm-nuxt4/README.md` distinguishes the historical display
model from this checkout (P6, P9, P20). Frozen installation, application
type checking, production build and static generation passed.
`examples/wasm-nuxt4/viewer.test.mjs` passed all six routes in Chromium
on development, production and static servers, including indexed WebGL
draws, framing, wireframe and animation cleanup. This is display evidence
only. Existing Yarn peer and deprecation notices, stale browser data and
the large bundle warning remain. Formatting, 22 inventory tests and
115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-nuxt-example-20261218` at
`36b488d1885a9832f47c6ee041db2587ae8f390a` retains `docs/evidence/2026-12-18-nuxt-example`
(70 files, 660,141 bytes, digest `fbf0124f3bf692fd013979aa8552148439ff1ece8fd9ed3bea9b50a7b6c3901e`).

## Native memory sweep capacity (18 December 2026)

Rechecked `crates/comparisons/cpp/exactcore_memory.h`,
`crates/comparisons/cpp/exactcore_memory.cpp` and the worker boundary
in `crates/comparisons/src/bin/memory_sweep.rs` (P6, P20, P35–P38).
At `bcc06275e41c16e50792a9ca9df1866a4c97f5e4`, the count of native integer outputs could fit
size_t and pass the checksum bound while exceeding vector capacity.
Reproduced status −3 in Rust, C and all three CLI workload families.
Check the vector limit before multiplication. All now report allocation
refusal (−2). Verified unchanged output on failure and reuse of the
same fixture for a smaller materialized run. The C caller also checked
GMP allocation, shrink and release across phase boundaries.

All 11 worker tests passed. Matched work, checksums and allocator
counters across 36 parent and revised samples at sizes 1, 2 and 7 in
both modes. Process readings varied. No timing or memory savings claim.
Private HTML and JSON covered 157 ordinary and 159 test-build
non-derived items directly. Each had 19 derived gaps. Expanded test
inventory, Clippy, formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-native-memory-20261218` at
`f6da59903e23f3ba7958499d3d58349a26f708bc` retains `docs/evidence/2026-12-18-native-memory`
(27 files, 570,331 bytes, digest `139252120f56ede28c509e524eaa1de0e49bb525c1450c052fec45ab329bb4cb`).

## Native scalar input and domain checks (18 December 2026)

Reviewed the declarations in `crates/comparisons/cpp/exactcore_oracle.h`
against `crates/comparisons/cpp/exactcore_oracle.cpp` and the wrappers
in `crates/comparisons/src/lib.rs`. At `145f3e4674019cde009965f1ab476f9fbb1b7603`, the
pinned rational constructor ignored parse failures. Malformed inputs
returned ordinary numbers and a zero denominator caused SIGFPE. All
18 invalid domain probes terminated their individual processes.
Reproduced the Rust failures in `crates/comparisons/tests/scalars.rs`.

Check the base-zero parser status and raw denominator before
canonicalization. Reject invalid roots, logarithms, inverse sine and
cosine, cotangent of zero, division by zero and negative powers of
zero before construction. Reject exponents whose magnitude exceeds
the signed long used by the native product. The existing status or
NaN channels now carry those failures (P6, P35–P38). Large valid
exponents remain outside practical small-fixture use. This does not
certify CORE projections or other native input domains.

C probes returned five text errors, eight failed signs and ten NaNs.
Valid prefixed and signed fractions survived. All 13 scalar tests passed
in both feature sets. Serial comparison suites passed 103 default and
141 all-feature tests with 13 and 18 existing ignores, respectively.
Private HTML, JSON, expanded tests, Clippy, formatting, 22 inventory
tests and 115 integration digests passed. Each library inventory still
has 23 derived gaps. Full workflows waived.

Local evidence branch `rustdoc-oracle-inputs-20261218` at
`3915204d3244a23868200b934913ae578cd23a22` retains `docs/evidence/2026-12-18-oracle-inputs`
(36 files, 610,980 bytes, digest `89d95701ca102a4e4f23c092cffb3b1e800d3d9843d42fe5edd0439961c29495`).

## Feature selection and manifest review (18 December 2026)

At `e698d93f9a84ccddd88ab5ee13f6b83a68eb9c19`, reviewed workspace and feature routing,
target paths, required features, readme paths where declared and
source inclusion for the nine explicit package lists in this group.

- `crates/comparisons/Cargo.toml`
- `crates/hypergraphics/Cargo.toml`
- `crates/hyperinterval/Cargo.toml`
- `crates/hypermesh/Cargo.toml`
- `crates/hypermesh/benchmarks/size-harness/Cargo.toml`
- `crates/hyperpack/Cargo.toml`
- `crates/hyperparts/Cargo.toml`
- `crates/hyperpath/Cargo.toml`
- `crates/hyperreal/Cargo.toml`
- `crates/hyperreal/verification/dependencies/Cargo.toml`
- `crates/hypersdf/Cargo.toml`
- `crates/hypertri/Cargo.toml`
- `crates/hypertri/benchmarks/size-harness/Cargo.toml`
- `crates/hypervoxel/voxelis-bevy/Cargo.toml`
- `crates/hypervoxel/vtm-voxelize/Cargo.toml`

Checked Linux all-feature resolution against `crates/comparisons/Cargo.lock`,
`crates/hyperreal/verification/dependencies/Cargo.lock`,
`crates/hypermesh/benchmarks/size-harness/Cargo.lock` and
`crates/hypertri/benchmarks/size-harness/Cargo.lock`. Six missing
platform archives prevented a fully offline all-platform run. All
123 registry checksums including those six matched across the four
locks. Built private HTML for both size harnesses and the verification
dependency package with minimal and all features, plus minimal
VTM and Voxelis Bevy targets.

Private and hidden Linux library JSON for nine workspace crates
covered minimal, individual features with prerequisites and all
features. All 56 inventories had prose on every non-derived item.
This measures presence, with no claim of every feature combination,
platform or generated member. Repeated all ten Hypertri inventories
after editing `crates/hypertri/src/lib.rs`, `crates/hypertri/src/f64.rs`,
`crates/hypertri/src/runtime.rs` and `crates/hypertri/README.md`.

The original module descriptions omitted the empty adapter surface
and runtime refusal when no polygon algorithm is compiled. Documented
the feature combinations, owned edge facts, requested preference and
actual selection (P6, P8–P9, P35–P38). Public JSON confirmed five
adapter surfaces. The new strict triangle or typed refusal doctest
passed in all six configurations alongside the filtered runtime tests.
Seven Hypertri private HTML builds, formatting, 22 inventory tests and
115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-manifest-docs-20261218` at
`632184192d5e5b498c5dde33f4eb1bbad58a1f3e` retains `docs/evidence/2026-12-18-manifest-docs`
(40 files, 719,565 bytes, digest `5fa68bfa97788b3f01e339c0f6f7c68c9e636e6b0f6a4ec3119995fd7ef0ae04`).

## VTM converter argument and file errors (18 December 2026)

At `8be8f732674f78d5ca3d0ec784f4bdf340b38879`, both converters ignored extra arguments
and panicked on file creation errors. Missing and malformed OBJ files,
root paths and a non-UTF-8 operand also panicked in the voxelizer.
A newline in an OBJ destination name emitted an extra vertex record.

In `crates/hypervoxel/voxelis/src/io/export.rs` the file writers
now return header, compression and I/O errors including failed flushes.
The existing panic wrappers delegate to those writers. OBJ names with
CR or LF are rejected before opening the file. Updated
`crates/hypervoxel/voxelis/tests/vtm.rs`,
`crates/hypervoxel/vtm-export/src/main.rs`,
`crates/hypervoxel/vtm-export/README.md`,
`crates/hypervoxel/vtm-voxelize/src/main.rs` and
`crates/hypervoxel/vtm-voxelize/README.md` for argument admission,
buffered OBJ errors and destination preservation (P6, P35–P38).
Partial writes remain possible. The sampler and graph serializer
retain their grid, resource and invariant panic boundaries.

Twelve CLI failures returned status 1. A native non-UTF-8 source path
succeeded. The relative-index fixture produced byte-identical VTM and
OBJ output to the parent and six oriented squares. The first probe
confused 24 face-local records with eight distinct corners. Checked
multiplicity, normals, winding and shared diagonals on retry.

Passed 200 combined tests including doctests, seven minimal CLI tests,
five VTM-only tests, 21 release tests and five legacy-adapter tests.
Private HTML and JSON checked the changed Rust sources in minimal
(with VTM enabled for Voxelis) and all-feature builds. Expanded lists
covered 54 and 112 test registrations. All-target all-feature Clippy
for Voxelis and both CLIs, formatting, 22 inventory tests and 115
integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-vtm-errors-20261218` at
`69362da211254fa5bd147713d721e726cc42ed40` retains `docs/evidence/2026-12-18-vtm-errors`
(50 files, 607,804 bytes, digest `332d70e3bbe64bfb27342be6cfdf6f413910be7d91159bb8853817ca463e8e78`).

## Comparison witnesses and historical totals (18 December 2026)

At `fd0ff89898be2005846bbad2b5b577738ae3b7f5` the ignored triangle edge, resultant
orientation and constant witnesses reproduced external differences.
The two saved seeds used Proptest’s fallback for integration sources.
Explicit sibling persistence and ordinary tests now exercise the minimized
examples and independent expectations. Strict Hypermesh tests require
certified membership under signed projective weights and separation in
both orders. Linear Sylvester signs and both orders of the quadratic
constant product are checked independently (P6, P8–P9, P35–P38).
External disagreement tests remain intact.

- `crates/comparisons/tests/meshes.rs`,
  `crates/comparisons/tests/meshes.proptest-regressions`,
  `crates/comparisons/tests/polynomial.rs`,
  `crates/comparisons/tests/polynomial.proptest-regressions`.
- `crates/comparisons/tests/coverage_manifest.rs`,
  `crates/comparisons/coverage/comparable-api.tsv`,
  `crates/comparisons/coverage/hyper-crates.tsv`,
  `crates/comparisons/COMPARISON_REPORT.md`. The August headline
  failed at 71 against 70 listed passes. Restored the historical Sturm
  row from the import, separated later changes and corrected the
  description of the independent empty-circle scan.
- `crates/comparisons/BENCHMARK_REPORT.md`,
  `crates/comparisons/RETAINED_BENCHMARK_REPORT.md`,
  `crates/comparisons/MEMORY_BENCHMARK_REPORT.md`,
  `crates/comparisons/MEMORY_SWEEP_RESULTS.md`,
  `crates/comparisons/results/memory-sweep-2026-08-21.tsv`.
  Reconciled the two 160-row ID and status sets and counted interval
  outcomes. Checked 392 archived worker rows, fixture and allocation
  traffic totals and 18 geometry rows at printed precision. This does
  not qualify the historical workload semantics or reproduce timings.
- `crates/comparisons/.gitattributes`, `crates/comparisons/.ignore`,
  `crates/comparisons/.gitignore`, `crates/comparisons/THIRD_PARTY.md`,
  `crates/comparisons/LICENSE-APACHE`, `crates/comparisons/LICENSE-MIT`.
  Checked ignore scope, archive locations and notice boundaries.
  License texts unchanged.

Serial default and all-feature runs passed 106 and 146 with 13 and 18
existing ignores. Checked private HTML and JSON, expanded registrations,
Clippy on the three tests, 19 Node tests, formatting, 22 inventory
tests and 115 integration digests. The library retains 23 derived gaps.
Full workflows waived.

Local evidence branch `rustdoc-comparison-records-20261218` at
`c6336bdfded2d17f6f4b60a64db811ff1236c087` retains `docs/evidence/2026-12-18-comparison-records`
(42 files, 650,560 bytes, digest `b530f58ebf0a6c7132f6651be54b90cf178fe4fce21ed2a365a031ff5e3a5b73`).

## Memory report field validation (18 December 2026)

At `0bef436afb65e7baef4c111baac863db73bdf0a5`, `crates/comparisons/scripts/analyze-memory.mjs`
accepted eight malformed tables including a blank traffic field counted
as zero, an unsafe integer rounded on input and a peak inconsistent
with both endpoints. Replayed with the first two archived streaming
rows. Added `crates/comparisons/scripts/test-analyze-criterion.mjs`
cases and documented the boundary in `crates/comparisons/INTEGRATION.md`.

Require unique, complete worker columns, nonblank workload names and valid modes,
safe decimal counters, representable operation traffic and the four
derived byte totals from `crates/comparisons/src/bin/memory_sweep.rs`
(P6, P35–P38). A negative live-byte change remains valid. All 20
Node tests passed. Archived Markdown and summary were byte-identical.
JSON for 392 rows matched apart from generation time, also with reversed
column order and CRLF after excluding the changed input path.
Internal arithmetic agreement cannot establish worker correctness.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-memory-tables-20261218` at
`c36d918bce9ad7af44487d4fccad8253490dddcc` retains `docs/evidence/2026-12-18-memory-tables`
(14 files, 497,863 bytes, digest `6021b90a3cbfd7a4c46fe82dd7f1c9256b16e0542296ac0f487dc1887c9740a9`).

## Exact contacts and saved offset inputs (18 December 2026)

At `f682595f217a0862bbd411a4601eefb21eb3df2f`, the default integration runner warned about
missing lib.rs or main.rs. The former Bézier target is gone and the
algebraic image tests moved. Connect `crates/hypercurve/tests/hypercurve_bezier.proptest-regressions`
to `crates/hypercurve/tests/hypercurve_bezier_evaluation.rs` and
`crates/hypercurve/tests/hypercurve_bezier_algebraic_image.proptest-regressions`
to `crates/hypercurve/src/algebraic_image_tests.rs`. Select the
siblings `crates/hypercurve/tests/hypercurve_bezier_fit_offset.proptest-regressions`
and `crates/hyperpath/tests/path_primitives.proptest-regressions`
explicitly in `crates/hypercurve/tests/hypercurve_bezier_fit_offset.rs`
and `crates/hyperpath/tests/path_primitives.rs`. Four properties
ran nine inputs with one fresh case each. Keep the five minimized
examples independently because replay regenerates from a seed.

The two quarter-contact properties at `29d66aad6` expected one point.
Their common x forces equal parameters. Factoring the height
differences gives a second interior root on each grid. Require both
points, three pieces per operand, no overlap and certified complete
topology in both orders under both policies. The shared seed file
cannot identify its original failing property. Also check the vertical
quadratic midpoint, negative signed offset endpoints and the unit
quarter arc's expansion and collapse (P8, P12–P20, P35–P38).

Default and all features passed 5 evaluation, 54 fit and offset,
15 selected image and 445 path tests each. Clippy, private Rustdoc,
33 documented declarations across these files per profile and expanded
test inventories passed. Formatting, 22 inventory tests and 115
integration digests passed. Full workflows waived.

Also traced the following binaries into their existing test callers.
`crates/hyperpath/tests/bezier_cells.rs` and
`crates/hyperpath/tests/schedule_equivalence.rs` passed 48 and two
tests respectively per profile. All five curve records provide at
least 18 bytes for the split and all six route records supply one
to six complete spans. Checked endpoint swaps, radii and node caps.
`crates/hyperlattice-interval/tests/shape_replay.rs` passed both
tests with fixed and serde, then with all features. Independent
quarter-unit arithmetic confirmed the prefix overflow at 2,147,483,651,
replayed product overflow at 4,294,967,296, and third-term accumulated
overflow at 2,415,919,104. The wide product has raw bounds [−965, −652].
The malformed matrix places reversed bounds after a null lane.

- `crates/hyperlattice-interval/tests/fixtures/shapes/empty-before-invalid.bin`
- `crates/hyperlattice-interval/tests/fixtures/shapes/prefix-overflow.bin`
- `crates/hyperlattice-interval/tests/fixtures/shapes/replayed-overflow.bin`
- `crates/hyperlattice-interval/tests/fixtures/shapes/replayed-sum-overflow.bin`
- `crates/hyperlattice-interval/tests/fixtures/shapes/wide-quarter-grid.bin`
- `crates/hyperpath/fuzz/seeds/bezier_arrangement/closed_cubic`
- `crates/hyperpath/fuzz/seeds/bezier_arrangement/collapsed_line_and_conic`
- `crates/hyperpath/fuzz/seeds/bezier_arrangement/conic_returns_to_start`
- `crates/hyperpath/fuzz/seeds/bezier_arrangement/cubic_prefix_loop`
- `crates/hyperpath/fuzz/seeds/bezier_arrangement/stationary_cubic`
- `crates/hyperpath/fuzz/seeds/schedule_equivalence/interior_stop`
- `crates/hyperpath/fuzz/seeds/schedule_equivalence/opposing_bounds`
- `crates/hyperpath/fuzz/seeds/schedule_equivalence/radius_limited_turn`
- `crates/hyperpath/fuzz/seeds/schedule_equivalence/rolling_reversal`
- `crates/hyperpath/fuzz/seeds/schedule_equivalence/single_braking_span`
- `crates/hyperpath/fuzz/seeds/schedule_equivalence/six_mixed_spans`

Local evidence branch `rustdoc-curve-seeds-20261218` at
`64e2a907943449dcd5d2ba982f42e3a18008aed1` retains `docs/evidence/2026-12-18-curve-seeds`
(47 files, 1,334,827 bytes, digest `ed68ee721d54883ab75d04fef44b682118370a5e19b6d27ba667910b3adcfab8`).

## Region and fragment counterexamples (18 December 2026)

At `b30fb4e1eb4799e1d555d917db5010c38c764ce3`, the original rectangle target had been
removed. Restore its bounds generator and the two inputs from
`crates/hypercurve/tests/hypercurve_fuzz_invariants.proptest-regressions`
in `crates/hypercurve/tests/hypercurve_curve_region_boolean.rs`.
Check the exact boundary intervals after internal seams cancel,
strict cell membership and reconstruction from XOR and intersection.
In `crates/hypercurve/tests/hypercurve_fragments.rs`, select
`crates/hypercurve/tests/hypercurve_fragments.proptest-regressions`
explicitly and check both minimized arc cases for point events and
splits on the original segment indices in pair and self queries.

Checked saved seeds against the named fixtures in
`crates/hypercurve/tests/hypercurve_adversarial_polygons.rs` and
`crates/hypercurve/tests/hypercurve_composed_workloads.rs` from
`crates/hypercurve/tests/hypercurve_adversarial_polygons.proptest-regressions`
and `crates/hypercurve/tests/hypercurve_composed_workloads.proptest-regressions`.
For the last pair in
`crates/hypercurve/tests/hypercurve_curve_region_boolean_fuzz.proptest-regressions`,
add the missing deterministic test in
`crates/hypercurve/tests/hypercurve_curve_region_boolean_fuzz.rs`.
The weight-half arch peaks at −2/3, below its control on the rectangle.
Check no contacts, the open gap, both rims, empty intersection and
subtraction from both two-component outputs (P6, P8, P12–P20, P35–P38).

Default and all features each passed 41 region and 22 fragment tests
with four fresh cases per property, plus the gap test. Release passed
8 polygon, 4 sequence and 2 Boolean tests with one new case per
property alongside persisted seeds. Clippy and private docs passed.
Expanded tests covered 78/78 per profile. Private JSON recorded 177
documented declarations and 16 derived members without separate prose.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-rectangle-seeds-20261218` at
`524310a5ffa778c028b1a2f0cfe70201e707bedf` retains `docs/evidence/2026-12-18-rectangle-seeds`
(38 files, 610,732 bytes, digest `236b6add9d7d8d389913c1522e749d6ef8bb81a27693996744895d4b959b5538`).

## UI display geometry regressions (18 December 2026)

At `a133f4dacc9d5f47e168ba32c022755a519072f4`, three minimized radial slice cases in
`crates/hypercurve/examples/hypercurve_ui/proptest-regressions/geometry.txt`
already had named tests. In
`crates/hypercurve/examples/hypercurve_ui/src/geometry.rs`, retain
the other three directly. Check the negative offset and the near-line
pentagon with its generated 0.05 distance for surviving simple loops
that reject exact contour and path import. On the skewed thirteen-band
pair require visible open pieces beyond the unsplit edge counts on
both rings in both orders. These are display checks (P8, P9, P19).

All 86 native tests passed including seven inputs for each of three
properties with one fresh case. Clippy, private HTML, 159 documented
declarations in the module and all expanded test registrations passed.
JSON lists 27 derived members without separate prose. Formatting,
22 inventory tests and 115 integration digests passed. Full workflows
waived.

Local evidence branch `rustdoc-ui-seeds-20261218` at
`47fa405b08f5b410ccb45cf211ed011d8ee4fb81` retains `docs/evidence/2026-12-18-ui-seeds`
(19 files, 547,678 bytes, digest `4339dec9175019bcaf51b151975e12a7432a5a9f56cfb3e25be95a9421ee0eaf`).

## Persisted coordinates and rational projections (18 December 2026)

At `2248b4fc6540de5605ee33543fb5370c8f81f49e`, seed replay regenerated different inputs from
the saved reductions. Clarify this in
`crates/hyperdrc/proptest-regressions/README.md`. Retain the
multibyte coordinate from `crates/hyperdrc/proptest-regressions/excellon.txt`
in `crates/hyperdrc/src/excellon.rs`. Check its line, typed rejection,
invalidation of modal position and recovery at a complete hit.
The two names from `crates/hyperdrc/proptest-regressions/ipc356.txt`
remain explicit in `crates/hyperdrc/src/ipc356/regressions.rs`.
The loose-record generator no longer generates slash.

Use −4606/19529 from
`crates/hyperreal/proptest-regressions/real/convert.txt` directly in
`crates/hyperreal/src/real/convert.rs`. Integer division gives
binary32 and binary64 magnitudes rounded up. Check bits in either
cache order and after negation. Reject the cached rounded proposal
as an exact dyadic view (P4, P6, P8, P10, P35–P38).

Both profiles passed 75 parser tests. Hyperreal passed 33/35/39/43
conversion tests for neither, binary32, binary64 and both cache
features, and 43 with all features. Clippy, private docs and expanded
registrations (2,400 HyperDRC and 1,037/1,142 Hyperreal) passed.
The two source files have 172 documented declarations per profile
and 48 derived members without separate prose. Formatting, 22 inventory
tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-parser-rounding-20261218` at
`b1cf27532ffda08567e218f704bd53b5a9d7ecca` retains `docs/evidence/2026-12-18-parser-rounding`
(24 files, 1,157,596 bytes, digest `e798fbf380a947aabfe41052123b1ddc3ff28b4322babc08321df1a299007b29`).

## Historical Hypercurve median audit (18 December 2026)

At `51935e1b784c9713c2935bde57df04bc24856ec2`, the original heap check passed. New cases
in `scripts/test-hypercurve-checkpoints.py` exposed six failures.
Recompute the two July line overlap medians as 8.458 and 2.357 µs,
their percentage changes and speedups, and the August historical
rejection median as 1138.047 ns with its context ratio. A rejection
and a completed operation are different workloads (P35–P38).

Four tests passed. Reinstating any one of the eight old numbers
failed independently. A separate exact rational check found 2,369
matched medians and eight context ratios. Odd samples use their
middle value. Even samples may have a rounded final decimal.
All 3,398 numeric arrays retained their original values. Read the
historical invocation notes in
`crates/hypercurve/benchmarks/baselines/2026-07-31/README.md`
against the comparative and pathological benchmark targets.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-checkpoint-medians-20261218` at
`7edf4b841f79bb48c455ea7695d21ea71f46d38f` retains `docs/evidence/2026-12-18-checkpoint-medians`
(15 files, 529,995 bytes, digest `265f54f09f21de5201af787cf0857e9e566f8c9bfac810b91bf6a3a6cca89765`).

### Reports checked for structure and recorded arithmetic

These references identify the files scanned for duplicate keys,
capture dates where supplied, and matching sample and median fields.
See `checkpoints.tsv` for the scope per file. This review cannot
establish historical measurement provenance or current performance.

- `crates/hypercurve/benchmarks/baselines/2026-07-31/baseline.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-affine-curve-region-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-authoritative-curve-region-boolean-batch.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-authoritative-line-image-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-circular-conic-curve-region-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-closed-curve-path-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-compact-curve-region-carrier.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-curve-intersection-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-curve-region-construction-outcomes.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-curve-region-measurement-outcomes.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-curve-region-mutation-outcomes.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-curve-region-query-outcomes.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-even-multiplicity-fiber-sturm.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-exact-rational-bezier-parallel-carrier.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-finite-projection-outcomes.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-general-pair-curve-region-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-higher-order-edit-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-hypersolve-interpolation-policy-bridge.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-lower-dimensional-boolean-ownership.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-materialized-boundary-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-mixed-line-conic-curve-region-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-multiple-turning-implicit-graphs.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-native-circular-boolean-publication.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-native-curve-topology-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-one-byte-curve-context.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-one-pass-certainty.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-overlap-parameter-correspondence.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-parallel-contact-fiber-replay.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-policy-explicit-curve-region-construction.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-projective-cubic-shared-component.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-rational-parallel-overlap.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-rational-parameter-component.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-regular-implicit-component-cells.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-regular-implicit-parameter-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-repeated-cubic-common-fibers.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-retained-overlap-clipping.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-rootless-axis-saturation.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-specialized-common-fiber.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-spline-construction-interpolation-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-spline-edit-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-spline-evaluation-decomposition-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-spline-subdivision-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-split-quadratic-common-fibers.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-07-31-split-rational-component-residual.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-exact-parallel-similarity-export.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-isolated-branch-zero-partition.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-isolated-singular-implicit-vertices.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-point-image-parameter-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-smooth-implicit-component-cells.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-square-free-implicit-parameter-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-supported-nonrational-parameter-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-01-zero-selected-parameter-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cross-map-cusp-cuts.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-analytic-parallel-intersections.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-arrangement-topology.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-overlap-arrangement.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-parallel-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-parallel-partial-clipping.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-rational-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-region-classification.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-semicircle-overlaps.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-semicircle-pairs.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-subfragment-winding.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-cusp-subfragments.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-parameter-policy-ordering.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-algebraic-partition-exact-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-analytic-parallel-curve-region-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-authoritative-exact-curve-region-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-cyclic-algebraic-offset-seam.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-exact-parallel-pair-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-exact-rational-cross-field-cusp-cuts.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-general-algebraic-cusp-point-images.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-monotone-exact-offset-topology.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-nonlinear-algebraic-region-classification.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-radical-cusp-exact-offset-topology.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-rational-bezier-self-regularization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-rational-image-interval-proof-performance.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-rational-image-map-reuse.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-represented-range-repeated-exact-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-stationary-algebraic-image-intervals.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-02-topology-backed-carrier-aliases.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-affine-distinct-field-winding.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-cusp-pair-overlap-rational-transport.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-distinct-field-algebraic-cusp-winding.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-quadratic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-quartic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-quintic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-repeated-cubic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-septic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-sextic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-square-free-cubic-trivariate-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-exact-trivariate-axis-content.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-independent-algebraic-cusp-winding.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-linear-axis-distinct-field-winding.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-nonlinear-analytic-cusp-map-transport.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-nonlinear-rational-cusp-map-transport.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-resource-bounded-rational-multi-affine-factorization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-selected-root-binary-relations.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-03-selected-root-quotient-reduction.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-04-exact-line-corner-solver.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-04-native-arc-chamfer-solver.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-04-native-arc-fillet-solver.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-04-represented-bezier-corner-incidence.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-04-retained-rational-circle-corner-carriers.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-04-spline-corner-span-promotion.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-algebraic-chord-contact-regularization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-algebraic-curve-region-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-algebraic-curve-region-chamfer.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-axis-aligned-algebraic-chord-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-exact-orthogonal-algebraic-erosion.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-independent-field-algebraic-chord-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-noninjective-algebraic-chord-overlap.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-selected-algebraic-circle-chord-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-selected-algebraic-round-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-05-strict-interior-algebraic-chord-boolean.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-06-correlated-endpoint-reentry-xor-reuse.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-06-shared-chord-circle-ordering.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-06-shared-chord-collinear-reentry.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-06-shared-chord-line-reentry.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-cardinal-convex-reoffset-regularization-bypass.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-cardinal-selected-circle-endpoint-translation.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-correlated-chord-pair-transform-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-correlated-circle-partition-offset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-cusp-chord-boundary-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-derived-circle-incidence-identity.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-general-oblique-cusp-chord-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-mapped-circle-similarity-transport.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-nonendpoint-analytic-parallel-mapped-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-nonendpoint-rational-mapped-cap-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-oblique-tensor-fusion.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-07-retained-selected-circle-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-08-circle-pair-mapped-lens-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-08-nested-chord-mapped-cap-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-08-nonendpoint-analytic-parallel-pair-mapped-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-08-08-retained-oblique-chord-reoffset.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-02-exact-point-payload-alias-reconciliation.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-02-exact-real-algebraic-image-bridge.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-04-authoritative-polynomial-evaluation.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-04-retained-aabb-scheduling.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-04-retained-sign-refinement.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-04-shared-parameter-refinement.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-04-sturm-reconstruction-reuse.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-04-unbounded-sturm-isolation.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-active-radical-projection.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-certified-projective-scalar-bounds.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-dyadic-bernstein-isolation.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-native-affine-offsets.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-native-local-field-signs.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-native-polynomial-kernel.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-native-scalar-api.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-owned-local-field-identities.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-retained-normal-form-sign-proofs.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-05-root-evidence-api.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-angular-query-kernel.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-authored-circle-components.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-certified-contact-replay.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-late-exact-fiber-refinement.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-mapped-circle-policy.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-native-fiber-specialization.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-ordered-field-subdivision.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-06-shared-fiber-seeding.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-07-recursive-transformed-bounds.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-07-retained-chord-affine-kernel.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-08-selected-radial-affine-kernel.json`
- `crates/hypercurve/benchmarks/checkpoints/2026-09-28-exact-composition-replay.json`

## Historical mesh counter arithmetic (18 December 2026)

At `b2140e4aefbf78dc418628467b8a34894d9e6d8a`, new tests in
`scripts/test-hypermesh-checkpoints.py` failed on 16 TOML
and six Markdown percentages. Compute signed change from the two
integer counts, rounding once at the displayed precision. Correct
those percentages only. Both tests now pass on 833 TOML comparisons
and 687 Markdown comparisons. Restoring any one original value in
isolation failed one assertion. No changed fixture or raw count.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-mesh-reports-20261218` at
`e70a3694ec1f22af032e6255f23ca598ce0711bc` retains `docs/evidence/2026-12-18-mesh-reports`
(17 files, 578,644 bytes, digest `5cceb38e5efc8341c3fd0d05e9c2da63b8a72b32b9b2a89d86aa1644da420910`).

### Scope of the paired report review

Checked table parsing and companion Markdown presence across 124
Hypermesh and three Hypertri pairs. Cross-checked 85 dates and four
implementation revision prefixes where those fields were present.
An independent interval check of 1,737 matching deltas and percentages
includes the rounding ranges of printed decimals. This tests internal
agreement only (P35–P38). See `reports.tsv` for digests and changes.
No current performance claim or line-by-line narrative review.

- `crates/hypermesh/benchmarks/baselines/adaptive-crossing-bounds-cache-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/adaptive-crossing-bounds-cache-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/adaptive-output-crossing-sweep-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/adaptive-output-crossing-sweep-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/adaptive-projective-fingerprint-capacity-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/adaptive-projective-fingerprint-capacity-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/adjacency-neighbor-presence-filter-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/adjacency-neighbor-presence-filter-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/cached-crossing-sweep-overlap-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/cached-crossing-sweep-overlap-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/cached-output-crossing-bounds-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/cached-output-crossing-bounds-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/canonical-float-import-reuse-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/canonical-float-import-reuse-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/certified-enclosure-crossing-bounds-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/certified-enclosure-crossing-bounds-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/certified-plane-filter-coefficient-reuse-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/certified-plane-filter-coefficient-reuse-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/certified-rational-orientation-reuse-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/certified-rational-orientation-reuse-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/compact-projective-input-soup-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/compact-projective-input-soup-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/direct-crossing-projection-directions-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/direct-crossing-projection-directions-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/direct-four-term-dyadic-word-probe-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/direct-four-term-dyadic-word-probe-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/dynamic-lehmer-entry-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/dynamic-lehmer-entry-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/established-crossing-sweep-overlap-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/established-crossing-sweep-overlap-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/exact-box-cell-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/exact-box-cell-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/exact-f64-enclosure-output-scheduling-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/exact-f64-enclosure-output-scheduling-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/exact-leading-significand-comparison-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/exact-leading-significand-comparison-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/exact-power-of-two-filter-reciprocal-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/exact-power-of-two-filter-reciprocal-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/exact-shifted-magnitude-prefix-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/exact-shifted-magnitude-prefix-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/exact-word-dyadic-export-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/exact-word-dyadic-export-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/fixed-width-binary-gcd-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/fixed-width-binary-gcd-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/fused-product-sum-sign-planning-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/fused-product-sum-sign-planning-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/in-place-source-polygon-identities-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/in-place-source-polygon-identities-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/inline-first-support-plane-index-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/inline-first-support-plane-index-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/leaf-probe-cache-ownership-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/leaf-probe-cache-ownership-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/left-edge-certified-query-reuse-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/left-edge-certified-query-reuse-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/mesh-carrier-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/mesh-carrier-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/native-position-storage-reuse-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/native-position-storage-reuse-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/normalized-rational-relative-filter-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/normalized-rational-relative-filter-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/one-pass-dyadic-word-totals-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/one-pass-dyadic-word-totals-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/one-time-projective-support-validation-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/one-time-projective-support-validation-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/out-of-line-exact-product-sum-fallback-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/out-of-line-exact-product-sum-fallback-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/output-events-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/output-events-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/packed-projective-adjacency-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/packed-projective-adjacency-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/paired-certified-line-directions-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/paired-certified-line-directions-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/path-complete-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/path-complete-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/point-interner-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/point-interner-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/policy-cache-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/policy-cache-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/policy-complete-boolean-fallbacks-2026-08-03.md` and `crates/hypermesh/benchmarks/baselines/policy-complete-boolean-fallbacks-2026-08-03.toml`
- `crates/hypermesh/benchmarks/baselines/projective-fingerprint-and-dyadic-fixture-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/projective-fingerprint-and-dyadic-fixture-2026-07-31.toml`
- `crates/hypermesh/benchmarks/baselines/retained-dyadic-fact-snapshot-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/retained-dyadic-fact-snapshot-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/reused-dyadic-numerator-width-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/reused-dyadic-numerator-width-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/right-sized-projective-input-buffers-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/right-sized-projective-input-buffers-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/single-snapshot-lossy-dyadic-export-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/single-snapshot-lossy-dyadic-export-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/single-write-polygon-storage-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/single-write-polygon-storage-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/sparse-exact-plane-cofactors-2026-08-01.md` and `crates/hypermesh/benchmarks/baselines/sparse-exact-plane-cofactors-2026-08-01.toml`
- `crates/hypermesh/benchmarks/baselines/trace-cache-spine-2026-07-30.md` and `crates/hypermesh/benchmarks/baselines/trace-cache-spine-2026-07-30.toml`
- `crates/hypermesh/benchmarks/baselines/unified-certified-point-query-carrier-2026-08-02.md` and `crates/hypermesh/benchmarks/baselines/unified-certified-point-query-carrier-2026-08-02.toml`
- `crates/hypermesh/benchmarks/baselines/unsigned-lehmer-matrix-application-2026-07-31.md` and `crates/hypermesh/benchmarks/baselines/unsigned-lehmer-matrix-application-2026-07-31.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase10-inventory.md` and `crates/hypermesh/benchmarks/ember-replacement/phase10-inventory.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-adversarial-symbolic-corpus-bvh-scheduling.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-adversarial-symbolic-corpus-bvh-scheduling.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-bounded-coordinate-dense-coplanar-corpus.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-bounded-coordinate-dense-coplanar-corpus.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-complete-constraint-cavity-corpus.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-complete-constraint-cavity-corpus.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-fixed-topology-wide-rational-corpus.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-fixed-topology-wide-rational-corpus.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-large-mesh-kernel-heap-boundary.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-large-mesh-kernel-heap-boundary.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-path-complete-line-corridors.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-path-complete-line-corridors.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-pathological-high-genus-corpus.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-pathological-high-genus-corpus.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-sparse-multishell-corpus.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-sparse-multishell-corpus.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase11-17-thin-dyadic-near-degenerate-corpus.md` and `crates/hypermesh/benchmarks/ember-replacement/phase11-17-thin-dyadic-near-degenerate-corpus.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-canonical-intersection-recipes.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-canonical-intersection-recipes.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-compact-construction-identities.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-compact-construction-identities.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-compact-intersection-graph.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-compact-intersection-graph.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-compact-polygon-vertex-arena.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-compact-polygon-vertex-arena.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-contiguous-intersection-rows.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-contiguous-intersection-rows.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-interned-exact-intersection-endpoints.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-interned-exact-intersection-endpoints.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase12-shared-exact-intersection-events.md` and `crates/hypermesh/benchmarks/ember-replacement/phase12-shared-exact-intersection-events.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase13-dimension-complete-pairwise-intersections.md` and `crates/hypermesh/benchmarks/ember-replacement/phase13-dimension-complete-pairwise-intersections.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase14-bounded-face-arrangement-core.md` and `crates/hypermesh/benchmarks/ember-replacement/phase14-bounded-face-arrangement-core.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase15-exact-radial-cell-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase15-exact-radial-cell-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase16-atomic-production-cutover.md` and `crates/hypermesh/benchmarks/ember-replacement/phase16-atomic-production-cutover.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase16-direct-arrangement-output.md` and `crates/hypermesh/benchmarks/ember-replacement/phase16-direct-arrangement-output.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-adaptive-exact-first-arrangement-point-interning.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-adaptive-exact-first-arrangement-point-interning.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-affine-wide-edge-planes.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-affine-wide-edge-planes.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-borrowed-coplanar-contact-candidates.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-borrowed-coplanar-contact-candidates.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-borrowed-deferred-affine-endpoints.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-borrowed-deferred-affine-endpoints.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-borrowed-input-exact-face-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-borrowed-input-exact-face-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-canonical-graph-point-transfer.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-canonical-graph-point-transfer.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-canonical-self-pairs-local-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-canonical-self-pairs-local-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-bvh-candidate-envelopes.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-bvh-candidate-envelopes.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-cdt-postcondition-reuse.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-cdt-postcondition-reuse.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-enclosing-prefix-triangle-schedules.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-enclosing-prefix-triangle-schedules.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-lazy-segment-plane-constructions.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-certified-lazy-segment-plane-constructions.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-compact-source-face-work.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-compact-source-face-work.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-current-cgal-small-controls.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-current-cgal-small-controls.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-face-constraint-point-schedules.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-face-constraint-point-schedules.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-linear-arithmetic-code-sharing.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-linear-arithmetic-code-sharing.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-rational-product-sum-scheduling.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-rational-product-sum-scheduling.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-support-line-interval-intersections.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-exact-support-line-interval-intersections.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-first-proof-wide-dyadic-scheduling.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-first-proof-wide-dyadic-scheduling.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-flat-contribution-cell-ownership.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-flat-contribution-cell-ownership.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-flat-face-constraint-schedules.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-flat-face-constraint-schedules.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-flat-face-point-schedules.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-flat-face-point-schedules.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-fused-exact-construction-certified-local-flips.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-fused-exact-construction-certified-local-flips.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-local-simple-cavity-boundary.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-local-simple-cavity-boundary.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-lossless-retained-source-planes.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-lossless-retained-source-planes.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-path-complete-performance-checkpoint.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-path-complete-performance-checkpoint.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-policy-owned-direct-real-ordering.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-policy-owned-direct-real-ordering.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-positive-denominator-crossing-ratios.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-positive-denominator-crossing-ratios.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-primitive-wide-plane-construction.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-primitive-wide-plane-construction.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-constraint-corridor-winding.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-constraint-corridor-winding.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-coplanar-pair-facts.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-coplanar-pair-facts.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-crossing-identities-shared-point-carrier.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-crossing-identities-shared-point-carrier.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-dyadic-comparison-shifts.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-dyadic-comparison-shifts.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-face-line-orientations.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-face-line-orientations.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-mutable-cdt-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-mutable-cdt-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-planar-radial-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-planar-radial-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-point-insertion-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-point-insertion-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-radial-facts-sign-only-predicates.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-radial-facts-sign-only-predicates.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-rational-line-filter-views.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-rational-line-filter-views.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-shared-vertex-support-slices.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-shared-vertex-support-slices.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-bound-extrema.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-bound-extrema.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-face-winding-seeds.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-face-winding-seeds.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-queries-and-contribution-topology.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-queries-and-contribution-topology.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-vertex-cardinality.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-source-vertex-cardinality.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-triangle-orientations.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-triangle-orientations.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-wide-rational-linear-forms.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-retained-wide-rational-linear-forms.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-reused-coplanar-edge-predicate-schedules.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-reused-coplanar-edge-predicate-schedules.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-reused-point-plane-predicate-schedules.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-reused-point-plane-predicate-schedules.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-shared-demand-materialized-source-planes.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-shared-demand-materialized-source-planes.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-shared-exact-source-vertex-cycles.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-shared-exact-source-vertex-cycles.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-support-classification-crossing-schedule.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-support-classification-crossing-schedule.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-topology-only-face-triangulation.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-topology-only-face-triangulation.toml`
- `crates/hypermesh/benchmarks/ember-replacement/phase17-wide-span-certified-filter-scheduling.md` and `crates/hypermesh/benchmarks/ember-replacement/phase17-wide-span-certified-filter-scheduling.toml`
- `crates/hypertri/benchmarks/baselines/cdt-path-completeness-2026-07-31.md` and `crates/hypertri/benchmarks/baselines/cdt-path-completeness-2026-07-31.toml`
- `crates/hypertri/benchmarks/baselines/policy-context-2026-07-30.md` and `crates/hypertri/benchmarks/baselines/policy-context-2026-07-30.toml`
- `crates/hypertri/benchmarks/baselines/sparse-cdt-adjacency-2026-08-03.md` and `crates/hypertri/benchmarks/baselines/sparse-cdt-adjacency-2026-08-03.toml`
