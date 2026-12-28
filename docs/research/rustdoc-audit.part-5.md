# Rustdoc audit records from 20 December 2026

[Return to the main audit](rustdoc-audit.md#december-library-and-fixture-reviews)

## Native arc junctions and the README renderer (20 December 2026)

At `19e6f93d6da0f0d957076dff0276d23dbc30a219`, the renderer's existing two-semicircle
test observed four native starts. The simple loop still contained
all four rational charts. In `crates/hypercurve/src/curve_region_boolean.rs`
require every original carrier and the existing unsplit simple-cycle
proof before transferring junctions. In `crates/hypercurve/src/bezier_region.rs`
use only the certified, coarser authored contour for a strictly
normalized result. Reverse its order and traversal when needed.
Keep the filled-left arrangement and its source indices authoritative.
Reviewed the shared reversal in `crates/hypercurve/src/curve_string.rs`
and certified cache access in `crates/hypercurve/src/policy.rs`.
These are focused change reviews (P8, P12–P19).

Both new `crates/hypercurve/src/native_region_tests.rs` cases
failed on the parent. Checked both policies, the two traversals,
two semicircles versus four authored quarters, membership,
self-XOR and a half-disk with and without a canceled spur.
All 47 native tests, 466 adjacent Hypercurve tests, 81 HyperDRC
checks and two HyperBREP consumers passed. Repeated two long chamfer
checks with optimization. The private HTML and
hidden JSON checks covered the five changed Hypercurve sources
(1,075 and 1,076 documented items, plus 172 derived members per
configuration). Expanded registrations matched 2,840 default and
2,908 all-feature tests. This counts registrations separately from
execution.

The old six-feature example check failed with E0433 and E0425.
`Cargo.toml` now requires both fonts. Updated `examples/README.md`,
`examples/readme_renders.rs` and `scripts/test-run-examples.py`.
The manifest assertion failed first. Both script tests passed.
Rechecked `tests/readme_render_regression.rs` throughout. The ordinary
test decodes all 73 referenced images and checks dimensions and alpha.
Empty, truncated and wrong-sized controls failed separately. A
disposable child verified isolation and cleanup on match and mismatch.
The parent renderer reproduced two differences in three processes.
Removing just the eye tie break from `628ede94d` in a temporary
build recovered both previous PNGs. The displayed vertex sets
matched, with 3 and 10 exchanged diagonals. Refreshed only the
convex hull and Minkowski sum images using the repository renderer.
The new fixture test checks the exact extreme sets (8 and 24),
certified closed meshes, directed edge pairing, 12 and 44 triangles
and outward supports. Hypermesh production code is unchanged.

All 73 PNGs matched byte for byte in debug and optimized runs with
the inherited text-only switch cleared by the test. Verified all
17 table checksums and the file checksum for `asar.ttf` (Asar
Regular 1.003). All seven `tests/text_contracts.rs` cases and
both renderer tests passed in both profiles. Private inventories
matched the example (85 documented items plus two derived) and
integration test (four documented) with two registered tests each
in both feature sets. Targeted Clippy passed.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-render-tests-20261220` at
`b411f6505ce47275155b550169aa2a6f2aa59063` retains `docs/evidence/2026-12-20-render-tests`
(78 files, 1,623,374 bytes, digest `9665363e569f6d483c9a635e8a1283bb3a803ffa88be7747e5bf2cd4040d234a`).

### PNG inventory

Decoded all tracked PNGs and recorded dimensions, channel extrema and
digests in `assets.tsv` and `final-assets.tsv` (P37). The 73 README images are 768 by 768 RGBA.
The other 40 docs images and 12 crate images had no renderer comparison.
Equal bytes for flatten/slice_z, from_image/square and inverse/sphere
do not prove geometric identity. This review covers image data and
references only. No visual or mathematical certification.

- `crates/hypercurve/doc/hypercurve.png`
- `crates/hyperdrc/docs/hyperdrc.png`
- `crates/hyperlattice/doc/hyperlattice.png`
- `crates/hyperlimit/doc/hyperlimit.png`
- `crates/hyperpack/doc/hyperpack.png`
- `crates/hyperparts/doc/hyperparts.png`
- `crates/hyperpath/doc/hyperpath.png`
- `crates/hyperphysics/doc/hyperphysics.png`
- `crates/hyperreal/doc/hyper.png`
- `crates/hypersolve/doc/hypersolve.png`
- `crates/hypertri/doc/hypertri.png`
- `crates/hypervoxel/docs/voxelis_logo.png`
- `docs/airfoil.png`
- `docs/airfoil_naca4.png`
- `docs/arrow_2d.png`
- `docs/arrow_away.png`
- `docs/arrow_to.png`
- `docs/bezier.png`
- `docs/bezier_extruded.png`
- `docs/bezier_path.png`
- `docs/bspline.png`
- `docs/bspline_path.png`
- `docs/circle.png`
- `docs/circle_with_flat.png`
- `docs/circle_with_keyway.png`
- `docs/circle_with_two_flats.png`
- `docs/convex_hull.png`
- `docs/convex_hull_before.png`
- `docs/convex_hull_before_nobackground.png`
- `docs/convex_hull_nobackground.png`
- `docs/crescent.png`
- `docs/csg.png`
- `docs/cube.png`
- `docs/cube_sphere_difference.png`
- `docs/cuboid.png`
- `docs/curve_arrow.png`
- `docs/curve_egg.png`
- `docs/cycloidal_gear.png`
- `docs/cycloidal_rack.png`
- `docs/cylinder.png`
- `docs/d.png`
- `docs/distribute_arc.png`
- `docs/distribute_grid.png`
- `docs/distribute_line.png`
- `docs/distribute_linear.png`
- `docs/double_flat.png`
- `docs/egg.png`
- `docs/egg_outline.png`
- `docs/ellipse.png`
- `docs/ellipsoid.png`
- `docs/extrude.png`
- `docs/extrude_twisted.png`
- `docs/extrude_vector.png`
- `docs/flatten.png`
- `docs/from_image.png`
- `docs/frustum.png`
- `docs/frustum_between.png`
- `docs/frustum_ptp.png`
- `docs/gear_involute.png`
- `docs/gyroid.png`
- `docs/gyroid_surface.png`
- `docs/heart.png`
- `docs/helical_involute_gear.png`
- `docs/hershey_strings.png`
- `docs/hilbert.png`
- `docs/hilbert_curve.png`
- `docs/hilbert_strings.png`
- `docs/icosahedron.png`
- `docs/inverse.png`
- `docs/inverse_sphere.png`
- `docs/involute_gear.png`
- `docs/involute_rack.png`
- `docs/keyhole.png`
- `docs/loft.png`
- `docs/mesh_arrow.png`
- `docs/mesh_egg.png`
- `docs/mesh_teardrop.png`
- `docs/metaballs.png`
- `docs/metaballs_2d.png`
- `docs/metaballs_3d.png`
- `docs/metaballs_nobackground.png`
- `docs/minkowski.png`
- `docs/minkowski_sum.png`
- `docs/ngon.png`
- `docs/octahedron.png`
- `docs/pie_slice.png`
- `docs/polygon.png`
- `docs/polyhedron.png`
- `docs/rectangle.png`
- `docs/regular_ngon.png`
- `docs/reuleaux.png`
- `docs/reuleaux3.png`
- `docs/reuleaux4.png`
- `docs/reuleaux5.png`
- `docs/revolve.png`
- `docs/right_triangle.png`
- `docs/ring.png`
- `docs/rotate_extrude.png`
- `docs/rounded_rectangle.png`
- `docs/schwarz_d.png`
- `docs/schwarz_d_surface.png`
- `docs/schwarz_p.png`
- `docs/schwarz_p_surface.png`
- `docs/schwarzd.png`
- `docs/schwarzp.png`
- `docs/sdf-sphere.png`
- `docs/sdf.png`
- `docs/slice_z.png`
- `docs/sphere.png`
- `docs/spur_gear_cycloid.png`
- `docs/spur_gear_involute.png`
- `docs/square.png`
- `docs/squircle.png`
- `docs/star.png`
- `docs/subdivide_triangles.png`
- `docs/subdivided.png`
- `docs/supershape.png`
- `docs/sweep.png`
- `docs/teardrop.png`
- `docs/teardrop3d.png`
- `docs/teardrop_cylinder.png`
- `docs/text.png`
- `docs/torus.png`
- `docs/trapezoid.png`
- `docs/truetype.png`

## Fixed scalar input replay (20 December 2026)

At `af52cd5fc7b5b65e53d7d24a644cdc1a7f463df7` all four points in the only saved
`real_exact` input coincided. Keep this zero determinant and add a
nonparallel crossing with independent exact expectations (P1, P4,
P37–P38). Read the two denominator rules in
`crates/hyperreal/fuzz/fuzz_targets/real_exact.rs` and the scalar
intersection contracts in `crates/hyperreal/src/real/arithmetic/facts.rs`.
The new `crates/hyperreal/tests/real_representations.rs` witness
requires (5/3, 4/3) and (5/4, 9/8), with binary-input parameters
9/16 and 17/40. Substituting the original input prefix fails.
Reviewed the new entry in `crates/hyperreal/fuzz/README.md` and
tested the exception in `crates/hyperreal/fuzz/.gitignore`.
No change to scalar behavior.

Replayed the 42 original inputs across all six targets. Replayed
all 43 including the new seed with AddressSanitizer. Fixed inputs
only. Checked the 22 rotations, six newline controls and their
literal counterparts, two mixed fractions and the root identity
at degree eight for 1/92 against the retained deterministic tests.
Default and all-feature representation suites passed (8 and 10),
as did their expanded registration inventories and private HTML
and JSON checks (7 and 15 documented named items in the test file).
All-feature Clippy, formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-scalar-seeds-20261220` at
`1b2eb0632211a4917c5566800016251c1cb86dc3` retains `docs/evidence/2026-12-20-scalar-seeds`
(26 files, 571,864 bytes, digest `acc8f211ba722a94a5018d9280c18991cb7f2fe5389171f6743dcdc77ce60c16`).

### Reviewed scalar inputs

- `crates/hyperreal/fuzz/corpus/computable_approximation/seed`
- `crates/hyperreal/fuzz/corpus/rational_arithmetic/seed`
- `crates/hyperreal/fuzz/corpus/real_elementary/fractional_eighth_root_precision`
- `crates/hyperreal/fuzz/corpus/real_elementary/seed`
- `crates/hyperreal/fuzz/corpus/real_exact/crossing`
- `crates/hyperreal/fuzz/corpus/real_exact/seed`
- `crates/hyperreal/fuzz/corpus/string_parsing/decimal`
- `crates/hyperreal/fuzz/corpus/string_parsing/decimal_literal`
- `crates/hyperreal/fuzz/corpus/string_parsing/fraction`
- `crates/hyperreal/fuzz/corpus/string_parsing/fraction_literal`
- `crates/hyperreal/fuzz/corpus/string_parsing/integer`
- `crates/hyperreal/fuzz/corpus/string_parsing/integer_literal`
- `crates/hyperreal/fuzz/corpus/string_parsing/invalid`
- `crates/hyperreal/fuzz/corpus/string_parsing/invalid_literal`
- `crates/hyperreal/fuzz/corpus/string_parsing/scientific`
- `crates/hyperreal/fuzz/corpus/string_parsing/scientific_literal`
- `crates/hyperreal/fuzz/corpus/string_parsing/seed`
- `crates/hyperreal/fuzz/corpus/string_parsing/seed_literal`
- `crates/hyperreal/fuzz/corpus/string_parsing/signed_mixed`
- `crates/hyperreal/fuzz/corpus/string_parsing/wide_mixed`
- `crates/hyperreal/fuzz/corpus/structural_representations/seed`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_00`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_01`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_02`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_03`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_04`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_05`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_06`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_07`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_08`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_09`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_10`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_11`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_12`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_13`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_14`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_15`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_16`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_17`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_18`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_19`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_20`
- `crates/hyperreal/fuzz/corpus/structural_representations/stride_21`

## Scalar replay fixture completeness (20 December 2026)

At `2bfee496f8b6001d4274a1568b4c0cb494afe244`, a missing endpoint, a duplicated
trigonometric row replacing a distinct case and a substituted source
each passed their respective tests. Each mutation now fails. Reviewed
the regression assertions against the retained data (P4, P15, P19,
P37). No production or historical fixture changes.

- `crates/hyperreal/examples/directed_scalar_probe.rs` checks the
  archived recipe input and both interval lengths before comparing
  signed mixed numbers with current fraction output. Independently
  verified that all six historical sample intervals enclose both
  reference endpoints and that six score medians match their samples.
  Checked `crates/hyperreal/examples/directed_scalar_probe/regressions/mixed_number_v2.input.json`,
  `crates/hyperreal/examples/directed_scalar_probe/regressions/mixed_number_v2.response.json`
  and `crates/hyperreal/examples/directed_scalar_probe/regressions/near_pi_v1.json`.
- `crates/hyperreal/tests/serde_atan_pi_anchors.rs` requires each
  combination of denominator, sign, function and composition once in
  `crates/hyperreal/tests/fixtures/atan_pi_anchor_legacy_trig.json` (48 rows).
- `crates/hyperreal/tests/serde_integral_atan_facts.rs` reconstructs
  the source for all 24 native and Real rows of
  `crates/hyperreal/tests/fixtures/integral_atan_legacy_trig.json`.
  The independent signed-root bounds and JSON/CBOR replay remain.

Both feature sets passed the 19 tests across the two examples and
two integration targets. Rechecked the two integral tests after
strengthening source validation. Private HTML, hidden JSON (32 named
items across the three changed files), 14 expanded registrations per
configuration, Clippy, formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-scalar-transport-20261220` at
`fa23af83ecab61c2ca68b0b9f5894237f63313e7` retains `docs/evidence/2026-12-20-scalar-transport`
(28 files, 527,933 bytes, digest `cef0d081bc40b7cfbd8ec8550783c9415e092ccde8d561770b47b8085b5184e5`).

## Historical Hypermesh inputs and five-operation expectations (20 December 2026)

At `8e7ac342fde16a8023f49490cea769a3f4640baa`, transferring one test between the first
two source counts preserved the sum and passed. Pin all eight paths
and counts in `crates/hypermesh/tests/corpus_manifest.rs` (P35–P37).
The original revision named by
`crates/hypermesh/benchmarks/corpus/implementation-test-migration.toml`
was unavailable locally. Preserved that attribution. The parent of
the workspace cutover supplied byte matches for all eight SHA-256
digests and 1,113 standalone test attributes.
`crates/hypermesh/benchmarks/corpus/check_migration.py` now supports
the optional history check described in
`crates/hypermesh/benchmarks/corpus/README.md`. Rejected altered
counts and digests. Both modes found 41 registered tests across
five harnesses for seven mappings. Registration alone cannot
establish behavioral equivalence.

Checked the 59 records in `crates/hypermesh/benchmarks/corpus/fixtures.toml`
for the tested registry constraints. The old manifest suite missed
a reversed face and an altered XOR volume. The new row comparisons
against the generator caught the face change and the independent
volume check caught the second change. Reviewed both inputs
`crates/hypermesh/benchmarks/corpus/exact/overlapping-boxes-left.off`
and `crates/hypermesh/benchmarks/corpus/exact/overlapping-boxes-right.off`.
The tetrahedra row named five operations with only three volumes.
Two checks failed before completing the table. The intersection has
one unit of signed six-volume. Each difference has 63 and XOR has 126.

Decoded three 32-byte seeds against the matching contact boxes and
their analytic volumes. Replayed the four Boolean roots for each
under AddressSanitizer with the existing certified volume oracle.
This was fixed-input replay only.

- `crates/hypermesh/fuzz/seeds/boolean_box_oracle/edge_touching_boxes`
- `crates/hypermesh/fuzz/seeds/boolean_box_oracle/vertex_touching_boxes`
- `crates/hypermesh/fuzz/seeds/boolean_box_oracle/face_tangent_containment_boxes`

Passed 19 manifest tests and expanded documentation checks under
both feature sets. Private HTML and hidden JSON covered four named
items in the harness in each build. The shared competitive corpus,
lower-dimensional contacts, overlapping boxes and both exporter
tests passed. Targeted Clippy, formatting, 22 inventory tests and
115 integration hashes passed. Full workflows waived.

Local evidence branch `rustdoc-mesh-migration-20261220` at
`8f1e2880eca42013cb40f3428a65009c0c895efc` retains `docs/evidence/2026-12-20-mesh-migration`
(33 files, 573,861 bytes, digest `0acf1d73f7b4446159f85eba043641d4afc42769b2dba78eafd6bc141540763b`).

## STEP fixture coverage and placement (20 December 2026)

At `76b931f1e49b8b49da703b0b3b9f55ecef4758ab`, translating all eight source points of
the manual unit-line frustum up one millimetre passed its test.
In `crates/hyperbrep-io/tests/cone_exchange.rs` and
`crates/hyperbrep-io/tests/support/cone_exchange.rs` check each
solid, its topology, area, volume, cap locations, mid-height wall
and both sides before and after export, reimport and native replay.
The translated control classified the original lower cap center as
outside. Both original frusta passed. The fixture guide test in
`crates/hyperbrep-io/tests/step.rs` exposed nine missing links in
`crates/hyperbrep-io/tests/fixtures/README.md`. Added four prism
links plus three frustum and two spline recipes with exact units,
selected representation IDs and expected outcomes. P30, P35–P37.

Compared all 24 STEP fixtures with the local evidence revision
`b20000e377626a41b6ff8e6f87aee2b20ebd7865`. Eighteen matched
archived bytes and six matched SHA-256 digests in archived reader
reports. Checked entity references and test consumers. Recorded
details in `fixtures.json`. The independent reader was not rerun.
The off-carrier cylinder and finite spline generator remain rejection
cases. The rational quintic prism retains its explicit measurement
limitation. No fixture bytes changed.

Twelve baseline suites passed. The four final suites covering the
changes passed 27 tests. Expanded harnesses matched 8 and 12
registrations. Private HTML and hidden JSON checks found 22 and
8 documented items in the respective changed test sources, plus
34 in the benchmark and shared cone source. Clone and Debug each
contribute a derived member in both cone builds. Targeted Clippy,
formatting, 22 inventory tests and 115 integration hashes passed.
Full workflows waived.

Local evidence branch `rustdoc-step-assets-20261220` at
`15571c22b86e383e7675370b284fbd8d0da27190` retains `docs/evidence/2026-12-20-step-assets`
(24 files, 540,609 bytes, digest `4430f79c551c8fd952953458980ea264a10b0f762e36a911c3b6fa0fb1a8699a`).

- `crates/hyperbrep-io/tests/fixtures/cone-finite-bspline.step`
- `crates/hyperbrep-io/tests/fixtures/cone-shifted-unit-line.step`
- `crates/hyperbrep-io/tests/fixtures/cone-unit-line.step`
- `crates/hyperbrep-io/tests/fixtures/exact-cylinder.step`
- `crates/hyperbrep-io/tests/fixtures/faceted-box.step`
- `crates/hyperbrep-io/tests/fixtures/faceted-tetrahedron.step`
- `crates/hyperbrep-io/tests/fixtures/faceted-through-hole.step`
- `crates/hyperbrep-io/tests/fixtures/faceted-two-boxes.step`
- `crates/hyperbrep-io/tests/fixtures/negative-cap-axes.step`
- `crates/hyperbrep-io/tests/fixtures/negative-circle-axes.step`
- `crates/hyperbrep-io/tests/fixtures/negative-cylinder-axis.step`
- `crates/hyperbrep-io/tests/fixtures/oblique-cylinder.step`
- `crates/hyperbrep-io/tests/fixtures/occt-advanced-box-3d.step`
- `crates/hyperbrep-io/tests/fixtures/occt-advanced-box.step`
- `crates/hyperbrep-io/tests/fixtures/occt-advanced-hole.step`
- `crates/hyperbrep-io/tests/fixtures/occt-cylinder-off-carrier.step`
- `crates/hyperbrep-io/tests/fixtures/prism-box-cover.step`
- `crates/hyperbrep-io/tests/fixtures/prism-box-tiny-upper-gap.step`
- `crates/hyperbrep-io/tests/fixtures/prism-ring-cover.step`
- `crates/hyperbrep-io/tests/fixtures/prism-strip-cover.step`
- `crates/hyperbrep-io/tests/fixtures/quintic-extrusion.step`
- `crates/hyperbrep-io/tests/fixtures/radical-frame-cylinder.step`
- `crates/hyperbrep-io/tests/fixtures/spline-extrusion.step`
- `crates/hyperbrep-io/tests/fixtures/supplied-cylinder.step`

## Individual cone archive geometry and range traces (20 December 2026)

At `d1b1272a491752a7cc03ff74aed8f8c48f07eea6` the reunion in
`crates/hyperbrep/tests/closed_cones.rs` accepted the exchanged
`crates/hyperbrep/tests/fixtures/cone-imported-band.json` and
`crates/hyperbrep/tests/fixtures/cone-imported-lower.json`.
The original byte replay also accepted an upper band substituted for
`crates/hyperbrep/tests/fixtures/cone-rational-partition.json`.
Keep the existing checks. In
`crates/hyperbrep/tests/cone_continuation.rs` and
`crates/hyperbrep/tests/support/cone_continuation.rs` separately
require the expected split topology, all four exact vertices of each
section, integrated area and volume, paired edge uses, 16 material
probes and stable bytes. Both substitutions failed. All three originals
passed. Of the 28 vertex records, 26 have directly rational coordinates.
The incidence checks include both computed positions at height one.
The two suites passed 10 tests in each configuration. Expanded
registrations matched 7/7. Default and all-feature private HTML and
hidden JSON covered 25 documented items across the two changed
sources and 24 in the shared benchmark source. Clone and Debug
supply two derived members per build (P19, P30, P35–P37).

Separately reviewed the four snapshots consumed by
`crates/hyperbrep/src/geometry/interval_ranges/tests.rs` (P4, P10).
Preparation changes only the first-observation counter on the strict
line (8 to 7 cold, 6 to 5 warm). The second policy line stays identical
within each pair. All four all-feature range tests passed, including
the eight fresh-process combinations of cold or warm state with
baseline, preparation, exhaustion or cancellation.

- `crates/hyperbrep/src/geometry/interval_ranges/trace-cold-baseline.txt`
- `crates/hyperbrep/src/geometry/interval_ranges/trace-cold-prepare.txt`
- `crates/hyperbrep/src/geometry/interval_ranges/trace-warm-baseline.txt`
- `crates/hyperbrep/src/geometry/interval_ranges/trace-warm-prepare.txt`

Targeted Clippy, formatting, 22 inventory tests and 115 integration
hashes passed. Full workflows waived.

Local evidence branch `rustdoc-cone-replay-20261220` at
`560121c4b33ba03eac4c3b235d50c74ab530c403` retains `docs/evidence/2026-12-20-cone-replay`
(27 files, 525,327 bytes, digest `e31d2191d5a3756e479ad4e7b7778a55b1d4df818256cfb15a0841bb504f3b90`).

## Fixture checkout bytes and ignored paths (20 December 2026)

At `e43cd6960c6c0c1489e8791eec9bc006a800a512` a disposable Git checkout with
`core.autocrlf=true` changed 68 of 93 saved inputs. Each of the
three 32-byte Hypermesh contact cases grew to 33 bytes. The new
`scripts/test-repository-budget.py` test caught all nine synthetic
byte substitutions and the ignored-path conflict. Specify raw bytes
for seeds and LF for text fixtures. Exempt only the retained SVG
and named scalar inputs from their respective ignore rules. New
generated SVGs and unsaved corpus cases remain ignored (P35–P38).

All six repository tests passed. Compared two Git checkout modes
against the 58 retained fuzz inputs, 24 STEP files, four native JSON
fixtures, four surface traces, two OFF files and
`tests/fixtures/selected_circle_source.svg`. No input bytes changed
in Git. All eight `tests/svg_region_replay.rs` cases passed, including
the version-four selected circle, its explicit diameter, exact
fillet contacts and subsequent offsets. The checkout comparison
used Linux Git with both line-ending settings.

Reviewed all 53 tracked attribute and ignore files, including
generated evidence, build products, editor files, fuzz corpora and
size harnesses. Table in `rules.json`. Eight tracked paths still
match editor or local-state rules. They are the empty
`crates/hyperlattice/.codex` and seven Hypervoxel editor files.
Left them tracked. Formatting, 22 inventory tests and 115 integration
hashes passed. Full workflows waived.

Local evidence branch `rustdoc-fixture-checkout-20261220` at
`f067e827414edcd49ac5f98041e54af381179a78` retains `docs/evidence/2026-12-20-fixture-checkout`
(17 files, 533,593 bytes, digest `1a4d5613c73ca1b9fa7a18e2c8a4e7a3c6304f99e79030ff4045f035ea360056`).

- `.gitattributes`
- `.gitignore`
- `benchmarks/results/.gitignore`
- `benchmarks/size-harness/.gitignore`
- `crates/comparisons/.gitattributes`
- `crates/comparisons/.gitignore`
- `crates/csgrs-ffi/.gitignore`
- `crates/hyperbrep-io/tests/fixtures/.gitattributes`
- `crates/hyperbrep/.gitignore`
- `crates/hyperbrep/fuzz/.gitignore`
- `crates/hypercircuit/.gitignore`
- `crates/hypercurve/.gitignore`
- `crates/hypercurve/examples/hypercurve_ui/.gitignore`
- `crates/hypercurve/fuzz/.gitignore`
- `crates/hyperdrc/.gitignore`
- `crates/hyperevolution/.gitignore`
- `crates/hyperevolution/fuzz/.gitignore`
- `crates/hypergraphics/.gitignore`
- `crates/hypergraphics/fuzz/.gitignore`
- `crates/hyperinterval/fuzz/.gitignore`
- `crates/hyperlattice/.gitignore`
- `crates/hyperlattice/fuzz/.gitignore`
- `crates/hyperlimit/.gitignore`
- `crates/hypermesh/.gitignore`
- `crates/hypermesh/benchmarks/size-harness/.gitignore`
- `crates/hypermesh/examples/hypermesh_ui/.gitignore`
- `crates/hypermesh/fuzz/.gitignore`
- `crates/hyperpack/.gitignore`
- `crates/hyperpack/fuzz/.gitignore`
- `crates/hyperparts/.gitignore`
- `crates/hyperparts/fuzz/.gitignore`
- `crates/hyperpath/.gitignore`
- `crates/hyperpath/fuzz/.gitignore`
- `crates/hyperphysics/.gitignore`
- `crates/hyperphysics/fuzz/.gitignore`
- `crates/hyperreal/.gitignore`
- `crates/hyperreal/fuzz/.gitignore`
- `crates/hypersdf/.gitignore`
- `crates/hypersdf/fuzz/.gitignore`
- `crates/hypersolve/.gitignore`
- `crates/hypersolve/fuzz/.gitignore`
- `crates/hyperspatial/fuzz/.gitignore`
- `crates/hypertri/.gitignore`
- `crates/hypertri/benchmarks/size-harness/.gitignore`
- `crates/hypertri/examples/hypertri_ui/.gitignore`
- `crates/hypertri/fuzz/.gitignore`
- `crates/hypervoxel/.gitignore`
- `crates/hypervoxel/.idea/.gitignore`
- `crates/hypervoxel/fuzz/.gitignore`
- `examples/wasm-nuxt4/.gitignore`
- `scripts/openscad-corpus/.gitignore`
- `scripts/validated-dynamics/.gitignore`
- `tests/wasm/.gitignore`

## Hypervoxel IDE source roots (20 December 2026)

At `2994007f1aa1d5836d542cdb71779b4aa874819f`,
`crates/hypervoxel/.idea/modules.xml` named a missing module.
`crates/hypervoxel/.idea/voxelis.iml` used the editor metadata
directory as the content root and referenced removed packages.
Point the project at the tracked module and resolve sources and
the target exclusion from the workspace. Verified the existing
Git mapping in `crates/hypervoxel/.idea/vcs.xml`.

The new `crates/hypervoxel/tests/test_debugger.py` case caught
the missing module, misplaced root and stale source list in turn.
Compared the 22 directories and test flags with the 47 Cargo
targets across nine packages. All six editor checks passed with
and without Python optimization. Static metadata and debugger
tests only. No IDE session or Rust implementation change.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived (P35–P37).

Local evidence branch `rustdoc-voxel-project-20261220` at
`bd6523236637ca54737ce069c2a9fea862e7cb50` retains `docs/evidence/2026-12-20-voxel-project`
(12 files, 498,819 bytes, digest `b8a53db23f1bc64553b6af39f3b6340f2e795197b9723f09d5ca94d2ba806008`).

## Saved performance inputs and shear dispatch (20 December 2026)

At `afb9a925abaa447841b6f0e6199d14da2d011aab` all ten driver tests accepted a duplicated
Hyperlattice row, an incorrect Hyperlimit Criterion name and a
changed Hyperreal seed. New cases in `scripts/test-benchmark-driver.py`
detected all three. Validate unique inputs and labels, durations
in descending order, manifest targets, and the generated rational,
operation and benchmark name for each scalar seed. The historical
logarithm key denotes the logarithm of one plus the square.

Read the three histories and their separate promotion lists. All
3,000 history rows had distinct keys within their respective files
and descending times. Checked 2,974 generated rows and reviewed
the other 26 named computable rows. Differences in historical
timings are expected as the retained lists rotate and take separate
samples. Two lattice cases and 13 scalar cases have different times
in the two files. Another 66 scalar promotions lie outside the
retained history. Kept these records unchanged.

- `crates/hyperlattice/promoted_slow_offenders.txt`
- `crates/hyperlattice/slow_performers.txt`
- `crates/hyperlimit/promoted_slow_offenders.txt`
- `crates/hyperlimit/slow_performers.txt`
- `crates/hyperreal/promoted_slow_offenders.txt`
- `crates/hyperreal/slow_performers.txt`

Temporary Rust entry points ran 200 target/seed pairs and each
of the 100 scalar promotions through both readers. Compared all
400 labels. This is replay and identity evidence only (P35–P38).
All 11 retained-fuzz tests and 12 final driver tests passed.

Also checked `crates/hyperdynamics/tests/fixtures/flow_noise_trace.txt`
against `crates/hyperdynamics/tests/flow_noise_trace.rs` and
`crates/hyperdynamics/examples/flow_noise.rs`. The two certified
opposite shear steps recovered the initial enclosure and reproduced
the complete trace with flow noise and dispatch tracing, then with
all features (P4, P10). Formatting, 22 inventory tests and 115
integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-retained-replay-20261220` at
`32697a3eabe235ee430fef989dd6b044fbc7a306` retains `docs/evidence/2026-12-20-retained-replay`
(19 files, 552,507 bytes, digest `33dc6c2704ba3cf083551c16ca3e277eb73fbe69b20f9d71d4591df44b5dc1ae`).

## Package provenance files (20 December 2026)

At `e6b28456d3e24836a9c911fb42870937b77484d4` Cargo omitted both license texts and
the Wild Pixel Games attribution from seven of the eight bundled
Voxelis members. Reproduced all seven failures in
`crates/hypervoxel/tests/test_debugger.py`. Mirrored the workspace
copies as in voxelis-memory and linked them from
`crates/hypervoxel/README.md`. No license declarations changed.
The check resolves each child manifest, reads the package list and
compares each file with the workspace copy. A changed notice failed
independently. All seven Python tests passed in both interpreter
modes and three Hypervoxel README tests passed.

Compared 34 package lists in both workspaces before and after.
Only the seven identified lists changed. The unpublished perf-atlas
tool still has no packaged license text and Cargo warns about missing
documentation, homepage or repository metadata. This checks packaged
paths and source bytes, without assessing legal sufficiency or
publication readiness (P35–P37). Grouped 65 files by content, checked
Apache terms ignoring whitespace, MIT grant and warranty markers,
the hardware license heading and all nine notice texts. There were
11 distinct byte sequences. Formatting, 22 inventory tests and 115
integration digests passed. Full workflows waived.

- `LICENSE`
- `crates/comparisons/LICENSE-APACHE`
- `crates/comparisons/LICENSE-MIT`
- `crates/csgrs-ffi/LICENSE`
- `crates/hyperbrep-io/LICENSE-APACHE`
- `crates/hyperbrep/LICENSE-APACHE`
- `crates/hypercircuit/LICENSE-APACHE`
- `crates/hypercircuit/tests/fixtures/easyduino/UPSTREAM_LICENSE.txt`
- `crates/hypercurve/LICENSE`
- `crates/hypercurve/LICENSE-APACHE`
- `crates/hyperdrc/LICENSE`
- `crates/hyperdynamics/LICENSE-APACHE`
- `crates/hyperdynamics/LICENSE-MIT`
- `crates/hyperevolution/LICENSE-APACHE`
- `crates/hypergraphics/LICENSE-APACHE`
- `crates/hypergraphics/LICENSE-MIT`
- `crates/hyperinterval/LICENSE-APACHE`
- `crates/hyperinterval/LICENSE-MIT`
- `crates/hyperlattice-interval/LICENSE-APACHE`
- `crates/hyperlattice-interval/LICENSE-MIT`
- `crates/hyperlattice/LICENSE`
- `crates/hyperlimit/LICENSE`
- `crates/hyperlimit/LICENSE-APACHE`
- `crates/hypermesh/LICENSE`
- `crates/hyperpack/LICENSE-APACHE`
- `crates/hyperparts/LICENSE-APACHE`
- `crates/hyperpath/LICENSE-APACHE`
- `crates/hyperphysics/LICENSE`
- `crates/hyperphysics/LICENSE-APACHE`
- `crates/hyperreal/LICENSE-MIT`
- `crates/hyperreal/LICENSE.txt`
- `crates/hypersdf/LICENSE-APACHE`
- `crates/hypersolve/LICENSE`
- `crates/hypersolve/LICENSE-APACHE`
- `crates/hyperspatial/LICENSE`
- `crates/hyperspatial/LICENSE-GEOGRAPHICLIB`
- `crates/hypertri/LICENSE`
- `crates/hypertri/LICENSE-APACHE`
- `crates/hypervoxel/LICENSE-APACHE`
- `crates/hypervoxel/LICENSE-MIT`
- `crates/hypervoxel/NOTICE`
- `crates/hypervoxel/voxelis-bevy/LICENSE-APACHE`
- `crates/hypervoxel/voxelis-bevy/LICENSE-MIT`
- `crates/hypervoxel/voxelis-bevy/NOTICE`
- `crates/hypervoxel/voxelis-math/LICENSE-APACHE`
- `crates/hypervoxel/voxelis-math/LICENSE-MIT`
- `crates/hypervoxel/voxelis-math/NOTICE`
- `crates/hypervoxel/voxelis-memory/LICENSE-APACHE`
- `crates/hypervoxel/voxelis-memory/LICENSE-MIT`
- `crates/hypervoxel/voxelis-memory/NOTICE`
- `crates/hypervoxel/voxelis-voxelize/LICENSE-APACHE`
- `crates/hypervoxel/voxelis-voxelize/LICENSE-MIT`
- `crates/hypervoxel/voxelis-voxelize/NOTICE`
- `crates/hypervoxel/voxelis/LICENSE-APACHE`
- `crates/hypervoxel/voxelis/LICENSE-MIT`
- `crates/hypervoxel/voxelis/NOTICE`
- `crates/hypervoxel/vtm-export/LICENSE-APACHE`
- `crates/hypervoxel/vtm-export/LICENSE-MIT`
- `crates/hypervoxel/vtm-export/NOTICE`
- `crates/hypervoxel/vtm-viewer/LICENSE-APACHE`
- `crates/hypervoxel/vtm-viewer/LICENSE-MIT`
- `crates/hypervoxel/vtm-viewer/NOTICE`
- `crates/hypervoxel/vtm-voxelize/LICENSE-APACHE`
- `crates/hypervoxel/vtm-voxelize/LICENSE-MIT`
- `crates/hypervoxel/vtm-voxelize/NOTICE`

Local evidence branch `rustdoc-package-notices-20261220` at
`4551ffaa383fa69ba130073a23ed301ba5579b1b` retains `docs/evidence/2026-12-20-package-notices`
(17 files, 625,476 bytes, digest `630e3301c7f637d62fb3f8a39bf5ef533ac136d4b5221b32279f23180480f36e`).

## Hyperspatial cost records and commit translations (20 December 2026)

At `7b114977c80d0416fb3ee9cf9f7411291b8a71f0` the retained-input tests missed a short
completion count, duplicate trial, downgraded certainty and misnamed
executable. The new check in `scripts/test-benchmark-driver.py` caught
all four controls. It compares each process with its command and
operation names, trial ordering, positive durations, completion counts
and exact results. The four fresh smoke invocations completed all five
operations. The historical series separately contain 15 rows of 100
completions. No timing comparison or heap bound follows (P35–P37).
All 13 driver tests passed.

- `crates/hyperspatial/benchmarks/2026-10-18-forward-local.csv`
- `crates/hyperspatial/benchmarks/2026-10-18-smoke-resources.json`
- `crates/hyperspatial/benchmarks/2026-10-18-inverse.csv`
- `crates/hyperspatial/benchmarks/2026-10-18-inverse-resources.json`
- `crates/hyperspatial/benchmarks/2026-10-18-mercator-resources.json`
- `crates/hyperspatial/benchmarks/2026-10-18-isometric-resources.json`

Matched the six files to their introducing revisions and all 19
source and lockfile digests there. Both recorded base IDs map to
the respective parent. Clarified that distinction in
`crates/hyperspatial/docs/admission/e2-mercator.md`.
Checked every row in `docs/history-rewrite-2026-10-20.tsv`.
All 2,033 nonzero destinations are reachable, with 218 dropped
entries. Author, committer and message agreed for 1,257 available
originals. The other 994 originals were unavailable.

All 161 pairs in `docs/evidence-lfs-rewrite-2026-11-21.tsv`
matched those metadata fields with reachable replacements. Each
tree difference was the same attributes addition and conversion
of the 134,258,687-byte coverage archive to an LFS pointer.
Verified its size and digest against the original blob. Formatting,
22 inventory tests and 115 integration digests passed. Full workflows
waived.

Local evidence branch `rustdoc-spatial-resources-20261220` at
`28497df85a79b4b6116cc1e481bfd87747c91d92` retains `docs/evidence/2026-12-20-spatial-resources`
(16 files, 516,968 bytes, digest `b3cb62e78e8299ffa650eb478a457baf3810c227e98a043437f8093a90d30cf6`).

## Verifying historical archive snapshots (20 December 2026)

At `19f0cd3598c683c95c032a9079db6a41e0b31299` four commands in `docs/evidence-archive.md`
implicitly compared older archive trees with the growing current index.
The new check in `scripts/test-evidence-archive.py` failed on the
guide. Pin each source manifest alongside its evidence revision,
pass it on standard input and link to the first example from the
duplicate. Four archive tests passed in each Python mode and six
repository budget tests passed (P35–P37).

The partial evidence checkout lacked 164,966 blobs for the larger
published snapshot. Stopped on-demand reads and completed the
object set in a temporary bare repository. With further fetching
disabled the documented pipelines verified 327 research records
(661,053 files) and 435 integration records (848,445 files), each
against the matching historical manifest. Removed the temporary
object cache after verification.

The 436-record local BRep manifest adds just one 1,249-file row
and preserves all four exclusion receipts. Its evidence commit
was unavailable locally and the remote refused that object.
Documented this prerequisite and kept the original verification
separate from the two reproduced runs. Formatting, 22 inventory
tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-historical-manifests-20261220` at
`6cea5475144eb09d1ff45a8e332f11b61dda1d46` retains `docs/evidence/2026-12-20-historical-manifests`
(34 files, 675,290 bytes, digest `4f2aaf14798900bd276a106fe883aae96a0b1a826bef44643e9a840c4025e3b9`).

## Retained Boolean probe retries (20 December 2026)

At `da7def1c58ffc2f756215a334da3d81dacdbaa4e` the sticky work limit often preserved
a refusal. A single simulated storage refusal instead let a subsequent
direction keep an edge or classify a point inside. After refusal at a
retained chord interior an endpoint supplied the inside result.

- `crates/hypercurve/src/curve_region_boolean.rs` stops outer box
  refinement on refusal and checks every pair blocker for work or
  storage failure before considering overlap or geometric blockers.
- `crates/hypercurve/src/curve_region_boolean/regularization.rs` uses
  the shared enclosure and preserves refusal through cusp and exterior
  probes.
- `crates/hypercurve/src/curve_region_boolean/fragment_location.rs`
  checks witnesses, boxes, endpoints, directions and policy retries.
  A geometric ambiguity can still admit another witness.
- `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
  covers both policies, both winding directions on the cusp, a real
  work limit and fresh retry, square probes for filled and parity
  queries, and a later refusal behind an overlap and ordering blocker.
  Single-use test injections model typed errors without exhausting the
  host (P6, P11, P13, P17, P35–P37).

Ten focused tests passed per configuration, with 2,844 default and
2,912 all-feature test descriptions. The four sources had 511 documented
items and 79 derived members per inventory. Private Rustdoc and
all-feature library and test Clippy passed. The eight downstream Hypercurve
suites passed 221 cases, including 109 promotion and 23 SVG replay
cases. Both Boolean batches returned checksum 20 on one debug iteration.
That comparison makes no speed claim. Six HyperBREP extrusion and
three HyperDRC outline and cutout cases passed. Formatting, 22 inventory
tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-regularization-probes-20261220` at
`7d4b5ad6dad6d1f16392dfb72260a68360381366` retains `docs/evidence/2026-12-20-regularization-probes`
(40 files, 1,217,704 bytes, digest `eb19d21e104e42e9f5f45267fd2ba4f73f11ff1b9ab40ea0af6daa21c784d700`).

## Hyperreal empty products (20 December 2026)

Reviewed the October checks and restored the rewritten commit IDs in
`crates/hyperreal/docs/admission-inverse-isometric-latitude.md` and
`crates/hyperreal/verification/2026-10-18-empty-products/README.md`.
Checked the retained blobs and matched every recorded test by name.

- `crates/hyperreal/verification/2026-10-18-empty-products/baseline.log`
- `crates/hyperreal/verification/2026-10-18-empty-products/focused.log`
- `crates/hyperreal/verification/2026-10-18-empty-products/downstream.log`

Discarded a stale result from sharing one target across extractions.
With separate builds on rustc 1.100.0, d2a87c25b failed the positive
factor count assertion (seven passed). On 423b83d8e all nine focused,
19 Hyperlattice and 252 Hyperlimit tests passed. No timing comparison.
For Hyperlattice, rechecked the previously reviewed placeholder in
`crates/hyperlattice/.symbolica-license.example` against the ignored
runtime filename and the environment-first mathbench lookup.

At `0fca4dd3ac2f5e67c94a92858aee93db30aa369f`, returning zero for four empty products
on the prepared shared-denominator path passed all nine tests.
`crates/hyperreal/tests/determinant_product_cancellation.rs` now
catches zero in place of −4. An independent signed-unit sum checks
all 127 patterns through six terms on three Rational and five Real
paths, including the empty sum, ordering and exact recovery (P6, P11).
With default and all features, ten determinant tests, 10 and 11
inverse latitude tests and focused Clippy passed. All ten expanded
tests had descriptions in both configurations. Formatting, 22 inventory
tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-empty-products-20261220` at
`a64d346fca9922ef308058fa4d37d6f69805902a` retains `docs/evidence/2026-12-20-empty-products`
(31 files, 603,114 bytes, digest `bb9b6c6eefa2daadd10423cad8ddd071db217f012da7e7c3c1801f24a24404ef`).

## Hyperreal proof inventory (20 December 2026)

On `d933a3691e1adc385b717b909cdb5235d000016b`, repeating one executable and removing
all obligations in a disposable copy raised the production count to 96
and hid the open groups without changing the 614 verified units.
`crates/hyperreal/scripts/verify_verus.py` now reads the scope within
the source check, rejects duplicate JSON keys and requires nonempty
lists, distinct proof names across both categories, distinct areas and
explicit statuses. Only an exact complete status closes a group.
`crates/hyperreal/verification/test_acceptance.py` caught 20 malformed
cases before verification. The two original changes independently
failed without replacing the last valid report. All 20 acceptance
and five dependency tests passed in normal and optimized Python.

Compared `crates/hyperreal/verification/README.md` and
`crates/hyperreal/verification/scope.json` with two pinned runs.
All 95 executable and 119 model names occur in 390 local details.
Both runs verified 614 units with zero errors and agreed on 413
input digests. The full gate still refused eight partial and five
unverified areas and pending baseline qualification. These checks
cannot establish the completeness of the listed obligations or
production semantics (P6, P35–P38). Formatting, 22 inventory tests
and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-proof-scope-20261220` at
`7a13f91ebe66e0c567baffbd467d56fea6d26824` retains `docs/evidence/2026-12-20-proof-scope`
(24 files, 848,513 bytes, digest `234708b974d4f84a22376a293b1ed04276227bf311f8d3d1e29885d1b1bf8fbd`).

## Hypercurve public region views (20 December 2026)

At `ec8a4c970890de8204e4f0c1661e66b5edbcb946`, reviewed the 134-line
`crates/hypercurve/audit.txt` and 240-line `crates/hypercurve/plan.txt`.
Verified 137 files and 129,700 newlines at 12e64b17d, the original
texts at 3687c2bc5 and 7ae1d1c97 and the old region exports. Identified
the historical scope and directed callers to the current carrier and
borrowed boundaries. These early recommendations do not establish
current implementation coverage. Also checked the two lines in
`crates/hypercurve/examples/hypercurve_ui/Trunk.toml`. The UI uses
unhashed asset names and the HTML takes the public base path from
the Pages build. This static comparison did not run Trunk.

The view description in `crates/hypercurve/src/bezier_region.rs`
mistook the private unsupported result for the public outcome.
The new executable example distinguishes a borrowed empty view
from a parabolic cap with no recognized native view and one retained
boundary. Both outcomes reproduced before the edit. Errors still
propagate (P6, P13, P19). In both configurations the example and
14 qualification tests passed.

Extended `scripts/test-hypercurve-rustdoc.py` to require five region
exports. For each, removing its page and separately clearing its binding
description passed the old checks and failed the new ones per build.
Public pages and private Rustdoc passed. The region source had 312
documented items by default and 313 with all features, plus 33 derived
members each. Formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-region-guidance-20261220` at
`679500d591b0531c161ff64d89f36e64b42fa572` retains `docs/evidence/2026-12-20-region-guidance`
(28 files, 538,842 bytes, digest `a6d9bc75ebaa7e52ac18d57be843f0135318231f9a7f17a78a39f99693197879`).

## KiCad track bodies and inherited USB limits (20 December 2026)

At `33c851e9c9826d3d79ae020f4a6d81b633acb54c` the two USB classes shadowed
11 shared constraints each. Removing those copies preserved the
expanded example, but editing the shared minimum to 0.11 mm then
rejected only the translated 0.11 mm track. The finite corners also
underestimated a diagonal area. The loader now keeps exact decimal
points and width for distinct admitted endpoints. It uses the existing
native stroke with perpendicular ends. It still rejects a failed finite
projection, retains disks at coincident endpoints and omits validated
zero width. This does not add round ends or make a box span a general
width measurement (P6, P8, P13, P17, P26, P29, P35–P37).

The regression exercises both USB selectors. Native bounds, area and
boundary checks cover translation, reversal and rational and irrational
normals through individual and aggregate copper under both policies.
The example CLI retained all 16 findings across 160 checks. Two archive
inventories checked 99 and 9 members, including the intended board
selections. Both large-board runs matched the parent on 213 diagnostic
headers, including displayed aggregate areas. The 120 s limit failed
at 166.151 s on the parent and 275.744 and 215.586 s on the candidate.
The mixed 768-track comparison and cost of exact diagonals are recorded
in the feature ledger. No speed or complete geometry equivalence claim.

Check version 23 changes 1,920 version fields across the two EasyDuino
plans. Eighteen source and native digests and the semantic counts match
the pinned manifest. The manufacturing ZIP changed 160 versions and
dependent digests alone. Verified its 21 catalog entries, lengths and
hashes, schema bytes and top-level and core required keys. This checks
the envelope and fixture, without a general JSON Schema validation claim.
All 14 workflow and nine manufacturing unit tests passed.

Reviewed code, guidance and structured evidence include these paths.
Board and archive data received inventory, integrity and consumer checks.

- `crates/hyperdrc/examples/hyperdrc-config.json`
- `crates/hyperdrc/examples/README.md`
- `crates/hyperdrc/tests/readme.rs`
- `crates/hyperdrc/docs/README.md`
- `crates/hyperdrc/src/kicad/tracks.rs`
- `crates/hyperdrc/src/kicad.rs`
- `crates/hyperdrc/src/kicad/README.md`
- `crates/hyperdrc/README.md`
- `crates/hyperdrc/src/readiness.rs`
- `crates/hyperdrc/src/geometry/primitives.rs`
- `crates/hyperdrc/tests/kicad_track_failures.rs`
- `docs/MIGRATIONS.md`
- `crates/hypercircuit/tests/fixtures/easyduino/ordinary-release.json`
- `crates/hypercircuit/tests/fixtures/easyduino/fast-drc/esp32.json`
- `crates/hypercircuit/tests/fixtures/easyduino/fast-drc/esp32s3.json`
- `crates/hypercircuit/tests/fixtures/easyduino/fast-drc/nano.json`
- `crates/hypercircuit/tests/fixtures/easyduino/fast-drc/rp2040.json`
- `crates/hypercircuit/tests/fixtures/easyduino/fast-drc/stm32f103.json`
- `crates/hypercircuit/tests/fixtures/easyduino/fast-drc/uno.json`
- `crates/hypercircuit/tests/fixtures/easyduino/README.md`
- `crates/hypercircuit/tests/fixtures/manufacturing-release/release-board-v1.zip`
- `crates/hyperdrc/src/geometry/README.md`
- `docs/research/feature-tradeoffs.md`
- `crates/hyperdrc/docs/CPArti FPGA dev board.zip`
- `crates/hyperdrc/docs/HVP109A.zip`
- `crates/hyperdrc/tests/fixtures/native-circle-via.kicad_pcb`
- `crates/hypercircuit/schemas/manufacturing-release-v1.schema.json`
- `crates/hypercircuit/tests/fixtures/easyduino/native/nano.hypercircuit.json`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/nano/board.kicad_pcb`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/nano/board.kicad_pro`
- `crates/hypercircuit/tests/fixtures/easyduino/native/uno.hypercircuit.json`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/uno/board.kicad_pcb`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/uno/board.kicad_pro`
- `crates/hypercircuit/tests/fixtures/easyduino/native/esp32.hypercircuit.json`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/esp32/board.kicad_pcb`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/esp32/board.kicad_pro`
- `crates/hypercircuit/tests/fixtures/easyduino/native/esp32s3.hypercircuit.json`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/esp32s3/board.kicad_pcb`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/esp32s3/board.kicad_pro`
- `crates/hypercircuit/tests/fixtures/easyduino/native/rp2040.hypercircuit.json`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/rp2040/board.kicad_pcb`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/rp2040/board.kicad_pro`
- `crates/hypercircuit/tests/fixtures/easyduino/native/stm32f103.hypercircuit.json`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/stm32f103/board.kicad_pcb`
- `crates/hypercircuit/tests/fixtures/easyduino/upstream/stm32f103/board.kicad_pro`

The initial 127 integration and 318 filtered library cases passed.
After adding the irrational case, all 41 track tests passed in release
and debug. The final private docs and expansion inventory found 134
authored items and 37 derived members in four production modules, with
all 44 affected test descriptions present. Clippy passed for the
library and tests. The 12 EasyDuino integrations passed in release.
The unfiltered pipeline compared all six ordinary release reports
in 1,887.55 s with no typed terminations. Each board still has four or
five blockers. Formatting, 22 inventory tests and 115 integration digests
passed. Full workflows waived.

Local evidence branch `rustdoc-drc-example-20261220` at
`9bdafb8b9a2f80edcf778f5d950d8939e1974980` retains `docs/evidence/2026-12-20-drc-example`
(99 files, 6,049,609 bytes, digest `fdae74fbf5ba10a6f90b18c2c545db992fd43ec3f5ed6c31dc3159acc7c860da`).

## Exact rational overflow at the finite export boundary (20 December 2026)

At `f16971ea6877cab5d16e7fee982e8679439b74e0` a rational exactly halfway from
binary64 MAX to the next power of two could export as finite. The
rational owner already declined this value. The generic estimate
truncated it on retry. With an attached idle cancellation flag the
binary32 tie could also saturate (P1, P3, P4, P6, P26, P29, P35–P37).

- `crates/hyperreal/src/real/convert.rs` preserves nearest-even
  overflow for the unit basis, keeping the tiny-exponent fallback
  and existing abort handling. `docs/MIGRATIONS.md` records the change.
- `crates/hyperreal/tests/real_representations.rs` covers both signs,
  MAX, the midpoint and neighbors, subnormal ties, repeated reads and
  structural facts with and without the flag.
- `crates/hyperreal/structural_facts.txt` separates the proposal from
  current storage, accessors and cache behavior.

Five feature selections passed 36/38/42/46/46 library and 9/9/9/9/11
integration cases, plus four rounding cases, 20 acceptance tests, Clippy
and private docs. The default and full inventories found descriptions for
33 conversion items and all 9 and 11 tests. Both pinned verifier gates
reported 614 units and zero errors. Thirteen groups remain open and
baseline qualification is pending. These subproofs do not cover rounding.

Downstream passes include 20 Hyperlattice library cases, a disposable
point export regression and 21 vector cases, 258 Hyperlimit tests,
15 Hypercurve projection tests and 45 HyperDRC cases on final inputs. Formatting,
22 inventory tests and 115 integration digests passed. Full workflows
waived.

Local evidence branch `rustdoc-primitive-facts-20261220` at
`6b210b21fe34863f69e3eee8d55a231b166135e0` retains `docs/evidence/2026-12-20-primitive-facts`
(37 files, 882,966 bytes, digest `cf34d120d835e4936e42ff96d37b07cea51cca346f9be5efee3eabfb8befcd86`).

## Straight butt stroke regularization (20 December 2026)

At `98610be5e9cb2e52f3307c923bf457e7c333ece5` an exact strip still prepared
a unary arrangement after constructing its corners. With a unit
diagonal and a half-width of 11/200 the construction recorded 4,356
dispatch events. It now records 604, including a single certificate.
Seven diagnostic inputs each retained graph provenance.

`crates/hypercurve/src/bezier_region/linear_stroke.rs` uses the
positive dimensions in the directed source frame. The checked path runs
along the right side, crosses the end, returns along the left side and
closes at the start. The resulting rectangle has no crossings or seams.
Publish filled-left topology with the four source indices and retain
the normal work and policy checks. Round caps, edge preview and consumed
approximation still take the general route (P4, P6, P10, P13, P15–P17,
P35–P37).

`crates/hypercurve/tests/native_linear_stroke.rs` checks one direct
certificate and no Boolean carrier preparations per qualifying stroke.
Across both policies it checks exact corner coordinates, sources,
roles, reconstruction and symmetric difference against a reversed
stroke. A fresh process replays a diagonal through native SVG and
consumes it again. Default and full private docs and expansions found
all 9 and 10 test descriptions and both production items.


Both stroke suites passed in both configurations. The three ignored
cusp cases passed separately in release. All-feature Boolean, replay,
qualified query, dispatch, budget checks and focused Clippy passed.
HyperDRC passed 106 release integration cases and 318 selected library
tests. The board fixture exceeded its 120 s limit on the parent at
129.964 s. It passed twice after the change at 111.853 and 109.112 s.
The first comparison matched 213 diagnostic headers. Six alternating
runs per revision on 768 strokes gave median elapsed times of 724 and
192 ms. See `docs/research/feature-tradeoffs.md` for memory, code
size, and limits on comparing times under variable load.

Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-stroke-certificate-20261220` at
`1acdddfc00c8798b44d446feafd92c936ea74d52` retains `docs/evidence/2026-12-20-stroke-certificate`
(42 files, 3,337,090 bytes, digest `84ee85cd4defa679b45896d5068fbcbe9d80ed4c522f812b32e12abe40a8534f`).

## Array export and Hyperlattice guidance (20 December 2026)

The temporary point test now has a permanent successor in
`crates/hyperlattice/tests/vector.rs`. With the conversion file from
`da7def1c58ffc2f756215a334da3d81dacdbaa4e` it exported the negative
binary64 midpoint as a finite array. At `55cc74db1b9323cef6249050a5891968e9c9aee7`
the same check passes for both signs.
Binary32 and binary64 point and vector views reject the tie and accept
the adjacent integer toward zero, with or without an attached idle
flag (P1, P3, P4, P6, P26, P29, P35–P37).

`crates/hyperlattice/README.md` distinguishes finite views, rounding
and missing results. Reviewed the usage guide against the crate and
its consumers. Checked the runnable quick start, local targets and
anchors, the empty default and nine feature rows. Verified the setup
order against `crates/hyperlattice/benches/mathbench.rs`, the ignored
local file rule and the placeholder in
`crates/hyperlattice/.symbolica-license.example`. No licensing call
was needed.

Checked retained data separately from current operations.

- `crates/hyperlattice/api_dispatch_trace.md` has 98 paths across four
  workloads. Excluding the marker reconciled the dependency totals.
- `crates/hyperlattice/dispatch_trace.md` has 222 kernel records and
  11,630 dispatch rows. All 593 dispatch totals reconciled.
- `crates/hyperlattice/benchmarks.md` now identifies its four-target
  snapshot and three further current suites. All 2,060 table lines
  stayed byte-identical, including 1,754 distinct Criterion entries.
  Two writer tests passed and two disposable regenerations without
  timing data listed seven suites with identical bytes. This supplies
  no timing or historical confidence-interval validation.

Default and full runs passed 44 and 46 selected integration cases
plus the quick start and all-feature Clippy. Private docs and expanded
test checks found 497 documented point and vector items in each build,
63 and 65 derived members and all 24 descriptions in the two targets.
Formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-finite-array-exports-20261220` at
`b2051976fc2cae98913f0deb8838971077176bcc` retains `docs/evidence/2026-12-20-finite-array-exports`
(34 files, 574,603 bytes, digest `39671bc0e683ffba34ec1e8a085b50a7e6847b2019361b1b20ffabff8e20b302`).

## Release quick-start sources (20 December 2026)

At `a59db7175b6c6267cb5ed7b11cd77b39f1f89fbd` three README blocks became consumer
binaries without introductions or function documentation. The two
fixed-point programs also declared undocumented local aliases.

- `crates/hyperinterval/README.md` explains the Q30 scale and checks
  for mixed signs, squaring and reversed endpoints.
- `crates/hyperlattice-interval/README.md` gives the unit grid and
  extrema of each successive image. Reviewed its feature selection,
  retained affine definitions, Cartesian limitations and
  `crates/hyperlattice-interval/CHANGELOG.md` against the manifest,
  examples and named test targets.
- `crates/hyperdynamics/README.md` explains the field identity and
  reuse of the end enclosure and budget over two horizons.

`scripts/release-check.sh` now sends the extracted programs to
`scripts/check-release-quickstarts.py`. The check reuses the outer
attribute pattern from `scripts/check_rustdoc_tests.py` and covers
introductions and simple function and alias declarations. Its scope
excludes arbitrary syntax and macro expansion (P35–P37).

All 20 extracted programs passed this source check. Omitting their
introductions or function comments failed 40 controls and both local
alias omissions were detected. The three changed programs differed
only in documentation and spacing. They built and ran against local
dependencies with the release features, with private docs and Clippy.
Two rectangular replay tests, both fixed examples and six Rustdoc
checker tests passed. Formatting, 22 inventory tests and 115 integration
digests passed. The package release workflow was waived.

Local evidence branch `rustdoc-release-snippets-20261220` at
`82cc174db2e1ec0beced562c565b5743fd580da5` retains `docs/evidence/2026-12-20-release-snippets`
(16 files, 500,527 bytes, digest `5621cfc26b551ae0bd23175c14c0f70e0e72d8d7e0081eb2da2cbcd00b0d6b4d`).

## Cartesian interval retries and replay (20 December 2026)

At `56cc24ae01e0565a4585937b1c29572a50da3206` the all-feature Hyperlattice interval
execution check missed empty vector scaling and empty scalar width.
Under `crates/hyperlattice-interval/tests/` reviewed and extended
the following tests (P1, P3, P6, P11, P35–P37).

- `cartesian.rs` and `widths.rs` distinguish empty operands and
  the zero-dimensional unit product at zero work.
- `dyadic_subdivision.rs`, `norms.rs`, `widths.rs`, `affine.rs`,
  `affine_chain.rs` and `centered_affine.rs` check every smaller
  work allowance for selected splits, reductions, projections and
  restrictions. Even a disjoint restriction retains a copied center.
- `affine_chain_replay.rs` exercises every shorter JSON sink and
  input prefix, exact-length retry and consumption of both maps.

All 115 instrumented tests passed. Both coverage commands exited 1.
Lines rose from 1,385 to 1,387 of 1,412 and regions from 1,348 to
1,366 of 1,444. All 270 functions executed. Branches were unmeasured.
No complete source row shows zero hits in the final text report.
The summary still counts missed lines and regions, including error
paths around repeated scalar validation. Their reachability remains
under review. No production or threshold change.

Private docs, 64 expanded test descriptions across eight targets,
26 dyadic and three fixed replay cases with Serde, focused Clippy,
formatting, 22 inventory tests and 115 integration digests passed.
Full workflows waived.

Local evidence branch `rustdoc-cartesian-coverage-20261220` at
`eb497f214575b940d9b95037f5e87510e68a52bc` retains `docs/evidence/2026-12-20-cartesian-coverage`
(50 files, 2,505,533 bytes, digest `16d1dbe9846a1172f40ca97079200fdc5bdf149052f018019cd8acf57ad770b6`).

## Hyperpath route import and stationary parameters (20 December 2026)

At `adab491010dd3b89c7d20c879c8550e593ae0042` the guide implied same-net spacing
was always checked and aliases survived route import. Reviewed
`crates/hyperpath/README.md` against the package inventory, record
parser, import, pair checks, rule audit and PH APIs (P6, P8, P9, P11,
P17, P19). Clarified the scalar and normal assumptions in
`crates/hyperpath/resources.txt`. The reading list remains historical.
No external bibliography verification.

- `crates/hyperpath/tests/readme.rs` reads the actual five-wire
  fixture. Retained records include aliases, raw grid values, a keepout
  and a rule. Both policies exempt same-net and cross-layer pairs,
  report contact at zero required spacing, accept a unit gap at equality
  and reject it under the retained two-unit rule.
- `crates/hyperpath/tests/ph_certainty.rs` exercises speeds
  `(2t-1)^2` and `(2t-1)^4` on the unit interval. Both vanish
  at the midpoint. Both policies retained the exact endpoints, speed
  coefficients, total and partial lengths, and accepted the supplied
  midpoint during inverse-length replay.

Both examples ran. Eight focused tests, their expanded descriptions, private
docs and library export checks passed in each configuration. The 64
selected all-feature primitive tests, focused Clippy, formatting,
22 inventory tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-path-documentation-20261220` at
`b411dd18eca63eb8ea997f64d2de0801f8da8952` retains `docs/evidence/2026-12-20-path-documentation`
(36 files, 554,862 bytes, digest `e7cda8c6592d71a2403007b1c84fbd1414dde992cbec71e34d304eaef60ee570`).

## Manuscript data and reproduction (20 December 2026)

At `99cb58ce18d2ab13e7a6487d91a7ad90695bbd14` the manuscript referred to a
preparation helper tied to the original workspace. Rechecked the
arithmetic and rendering instructions in `docs/paper/README.md`
and the reproduction and results sections of
`docs/paper/hyper-stack.tex`. Both TeX files, including
`docs/paper/results.tex`, matched the archived third render sources.
This was a partial review of the scientific text (P35–P37).

`docs/paper/check_tables.py` reads the pinned E46 and E51 archives
from a local evidence clone. It checks selected member digests and
recorded terminal outcomes, then uses decimal times to compute all
ten small-batch rows and three grouped rows. Both overlapping library
runs matched their separate entries. All 476 process records passed.
The check rejected altered medians, positive pair counts, ignored
counts, missing and duplicate rows, an uncertain receipt, interrupted
process and missing phases. The original geometry binaries were not
rerun.

Both guide commands passed. The final nine-page render resolved ten
citation keys and three cross-references. Two underfull bibliography
paragraphs remain at lines 496–500 and 507–513. No overfull boxes or
missing characters were reported. Formatting, 22 inventory tests and
115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-manuscript-tables-20261220` at
`0bb4ab59d742953a6bf9f50dfb5e4f01740022d5` retains `docs/evidence/2026-12-20-manuscript-tables`
(24 files, 581,281 bytes, digest `7ddd3baab5fe7d07441cef40d9c7715cfa7405ff9b89ba9571a4f0c79eb67c7e`).

## Scalar tangent witnesses for Boolean cusp decisions (20 December 2026)

At `147af30b98b58043dc0be0114ba822f09f148d74` an optional vector query returned the
cached second derivative (0, 4) after denied work. It could also turn a
refused source projection into a missing vector. This reproduces the
helper failure separately from the enclosing operation's budget check.

In `crates/hypercurve/src/bezier_algebraic_image.rs` the private
query now returns a classified optional vector, checks the active
scope and preserves the source promotion result. In
`crates/hypercurve/src/curve_region_boolean/regularization.rs`
the cusp decision consumes both the point and vector witnesses without
hiding a refusal from either. Absent coordinates still permit a
selected-field proof (P6, P11, P14, P17, P35–P37).

`crates/hypercurve/src/bezier_algebraic_image/quotient_tests.rs`
checks an irrational first derivative with one scalar witness, a
fully represented second derivative and joint projection of retained
expressions at rational and irrational parameters. Both policies
preserve denial and fresh retry.

Seventeen focused cases per configuration passed. Private Rustdoc
counted 206 documented items and 32 derived members in the three
files per inventory. All 2,846 default and 2,914 full test registrations
had descriptions. Strict all-feature library and test Clippy passed.
Downstream checks passed three cusp promotion, 41 Boolean, 11 work
budget, one circular SVG replay and seven internal cusp cases,
including another offset of a split parallel. Formatting, 22 inventory
tests and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-tangent-witness-20261220` at
`2063b0dc3ef00b4090339228ece1057b3ea6ab50` retains `docs/evidence/2026-12-20-tangent-witness`
(20 files, 1,103,067 bytes, digest `d87670a917e4065b5ca9561074ed9c9a94e2f28f4fa992490da6eea3d664474e`).

## Boolean scheduling boxes and fragment rejection (20 December 2026)

At `5f4ed25c733cd1f5481b18b4c7f51d3b1b2eba02` after a single simulated storage
refusal the ordinary pair filter, unary sweep and binary sweep all
continued. The fragment classifier also reported separation using
another refinement. None of the cases needed an actual host allocation
failure (P6, P11, P13, P17, P35–P37).

In `crates/hypercurve/src/curve_region_boolean.rs`, a refusal
during sweep preparation names the carrier. The two-level pair test
instead retains both families. The operand envelope in
`crates/hypercurve/src/curve_region_boolean/fragment_location.rs`
stops before installing a partial union or trying a new proof.
Geometric uncertainty still admits refinement and the general kernel.

`crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
covers one pair, both sweeps at the 256-pair threshold and disjoint
squares with failure on either side. Both policies check the reason,
cache state and a new successful attempt. The cases exercise typed
work and storage refusals, with a geometric decline as a control.

All six focused cases passed. Both configurations passed eight
library tests each. All 2,850 default and 2,918 all-feature
test registrations have documentation. Each affected private
inventory counted 497 documented items and 79 derived items. All-feature Clippy and
private HTML and JSON passed. Downstream checks passed 70 integration
and six library cases, six retained extrusions and three board cases.
Both debug batch paths returned checksum 20 in one iteration. This
checks results only. Formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-carrier-scheduling-20261220` at
`364c757b4e1e94f73fa33a0f6bdab8431941536b` retains `docs/evidence/2026-12-20-carrier-scheduling`
(20 files, 1,150,866 bytes, digest `597be203efde09cad03105debd02356ff65cdf7192dd97ada5845b209ef79527`).

## Boolean ordering on finite chords and cusp semicircles (20 December 2026)

At `f3c7c7e12f0ef01e5c7e988ad2f1242bfed40080` a one-shot storage refusal
during endpoint enclosure led to a finer chord box. The same refusal
during the cusp incidence test led to ordinary parameter ordering.
Both attempts published split pieces (P6, P11, P13, P14, P17,
P35–P37).

In `crates/hypercurve/src/curve_region_boolean.rs` the two endpoint
enclosures, correlated order and strict-interior probe distinguish
a geometric decline from a work or storage refusal. The latter ends
the split. `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
injects the reason at the first enclosure or the incidence proof.
The fixtures use shuffled cuts at x = 1 and 3 on [0,4] and a
semicircle midpoint. Both policies and traversal directions check
the blocker, ordinary fallback and the vertex sequence on retry.
These tests simulate returned refusals, without host allocation failure.

Five focused tests passed. Default and all-feature checks each passed
six library cases, all 2,852 and 2,920 test registrations respectively,
private HTML, JSON and expanded helper checks. Each affected inventory
counted 487 documented and 79 derived items. All-feature Clippy,
78 downstream integration and 11 library cases passed. Both debug
batch paths returned checksum 20 for a single iteration. No timing
claim. Formatting, 22 inventory tests and 115 integration digests
passed. Full workflows waived.

Local evidence branch `rustdoc-carrier-cut-order-20261220` at
`dfd55b239dc0749a9babb2482266066b0c69b737` retains `docs/evidence/2026-12-20-carrier-cut-order`
(18 files, 1,121,103 bytes, digest `08ea2905bc0672fbdae522fbe9f56021c33cdf20035e5f90588f648b27325dd9`).

## Evidence in certified support restriction (20 December 2026)

At `93978a73c17354ce99f19c50840e0ce4cf2afa10` a complete chord, a circle with a
qualified frame and an exact frame cut by a qualified overlap each
returned `Certified` in a new observation. They depend on earlier
`Approximate512Consumed` evidence (P6, P8, P9, P14, P19, P35–P37).

In `crates/hypercurve/src/curve_support.rs` even an unchanged
chord now consumes its source. Partial chords already checked
both cuts and their common support. In
`crates/hypercurve/src/bezier_offset/cusp_semicircle/fragment.rs`
a certified restriction replays the range and both maps before
sharing the original fragment or selecting a subarc. The caller
still proves order and membership. Reversal changes traversal
while preserving the ascending source parameters.

`crates/hypercurve/src/bezier_offset/conversion_tests.rs` registers
`crates/hypercurve/src/bezier_offset/conversion_tests/support_restriction.rs`.
Both directions check retained cuts, incompatible policies, withdrawn
permission, denied work and fresh replay. The quarter-circle chart
maps t = 1/3 to 1/4. Both restrictions at that cut must retain its
qualification even though the frame alone is strict.

Six focused tests passed. Both profiles passed eight library cases,
private HTML and JSON and expanded helper checks. Default and
all-feature registrations had documentation for 2,855/2,855 and
2,923/2,923 tests. The affected private inventories each had 209
documented items and two derived members. All-feature Clippy,
147 integration cases and 102 library tests passed. Both batch paths
gave checksum 20 in one debug iteration, without a performance claim.
Six HyperBREP extrusions, three HyperDRC board cases, formatting,
22 inventory tests and 115 integration digests passed. Full workflows
waived.

Local evidence branch `rustdoc-support-restriction-20261220` at
`67efad0a0bb04bc607860aed3d3e1267df79bafc` retains `docs/evidence/2026-12-20-support-restriction`
(20 files, 1,124,762 bytes, digest `84262d0b671b586432a452516e192e7162d13c9f372ef23dd0b852201269c585`).

## Circular split refusal and affine evaluation (20 December 2026)

At `eaae18574468adf36ede3086170bd50245ec69fe` denying the copy of the four
homogeneous controls during degree reduction did not stop a Boolean
split. On a retraced quartic the first five-slot refusal actually
occurred earlier, during endpoint conversion. A separate arc test
showed loss during injectivity recovery too (P6, P11, P13, P17,
P35–P37). The retained trace identifies the cold endpoint call.

- `crates/hypercurve/src/rational_bezier_general.rs` reserves
  the three Bernstein input rows through the same fallible storage
  layer as conversion. Affine points, tangents and higher derivatives
  preserve the projection reason. The weighted cubic test denies each
  of six reservations in turn and checks that no partial table appears.
  The retry checks the midpoint and derivatives at zero.
- `crates/hypercurve/src/arc_bezier.rs` distinguishes a refused
  injectivity or denominator check from geometric uncertainty before
  reduction. `crates/hypercurve/src/curve_region_boolean.rs` also
  preserves refusal during endpoint evaluation and both forms of
  chart recovery. An unavailable geometric proof can still leave the
  retained curve in use.
- `crates/hypercurve/src/storage.rs` supplies a test-only one-shot
  refusal for a chosen length and occurrence. This simulates a failed
  reservation without host memory pressure.
  `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
  checks the hand-elevated quarter circle at (3/5,4/5) on retry and
  retains the turn through (0,1) between equal endpoints of the
  retraced chart.

Eight focused cases passed. Private HTML, JSON, expansions, all-feature
Clippy and 11 cases per feature selection passed. Test descriptions
covered all 2,857 default and 2,925 all-feature registrations.
The affected private inventories counted 869 and 870 documented
items respectively, with 121 derived items each.

Passed 111 integration and 22 additional library tests in Hypercurve,
six HyperBREP extrusion and three HyperDRC tests. The 22 fragment
tests took 1,871.96 seconds in debug. The 512-case radial stress
property excludes a radius mismatch during intersection and slicing.
It allows other declines. Both one-iteration debug Boolean runs
returned checksum 20, with no performance claim. A whitespace fix
in the refusal helper resolved the first formatting failure.
Formatting, 22 inventory cases and 115 integration review hashes
passed. Full workflows waived.

Local evidence branch `rustdoc-circular-reduction-20261220` at
`4cdb9c00f991609f7839a76b9698801be1423a25` retains `docs/evidence/2026-12-20-circular-reduction`
(34 files, 1,208,277 bytes, digest `e41e0aa9f0a34da02d136081f61a45ad5dbe8d9dd76bc1a6b379a5a0d1790e83`).

## Property and target coverage in the execution ledger (20 December 2026)

At `12e11ca28fee09140256645d9d68b2d484899f4f`, `docs/properties-status.json`
disagreed with 17 of the 39 properties in `properties.md`. Its
14 targets omitted T15–T23 and used older wording for T2, T4 and
T12. The JavaScript and admission results covered narrower requirements.
The ledger retains those verifications against their original text.
The wider targets are in progress. T15–T23 identify review sources
without current verification credit. Dated observations in the source
remain historical (P8, P9, P19, P30, P35–P37, T4, T9).

`scripts/test-properties-ledger.py` compares ordered identifiers,
property paragraphs and targets including wrapped lines. It checks
status and evidence fields and the existence of review sources.
`docs/admission.md` describes the scope and
`.github/workflows/workspace.yml` runs the test. This check cannot
confirm the truth of a reported result or replace the Rustdoc review.

The parent failed 17 property comparisons and the target list check.
Three tests passed in both Python modes. Seven disposable mutations
failed as expected. All 53 prior evidence lists were unchanged.
Private field, scope and expanded test tooling passed 14, 16 and
six tests. Workflow paths, strict pedantic zizmor, formatting and
115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-admission-ledger-20261220` at
`24feeac18fdadffd58e0a9354c0d5a79d7332282` retains `docs/evidence/2026-12-20-admission-ledger`
(22 files, 558,983 bytes, digest `397f940e77d707adcbdfc6b5d3ea0ba758998932b0656ea74144c1a7fba939bd`).

## Evidence destinations for performance and research (20 December 2026)

At `896b7f40e27a458c3941130ecb9d8d30492db936` eight links still named the old
local heading. `PERFORMANCE.md` had two, `crates/hyperreal/PERFORMANCE.md`
one and `docs/research-program.md` five. All now resolve to
[Follow-on records](../evidence-archive.md#follow-on-records).
No measurements were repeated or performance claims changed (P35–P37).

`scripts/test-evidence-archive.py` checks the relative paths and
plain second-level headings and requires the follow-on destination.
Five archive tests passed under both normal and optimized Python.
A supplemental scan found no unmatched fragments among 555 local
inline Markdown heading links. It does not cover every Markdown
construct or external destination. Three ledger tests, formatting,
22 inventory tests and 115 integration digests passed. Full workflows
waived.

Local evidence branch `rustdoc-evidence-links-20261220` at
`719f17532be9e8822593ea3712a8a89d5840619f` retains `docs/evidence/2026-12-20-evidence-links`
(12 files, 497,041 bytes, digest `a3195fd9189b969c7dbcd6d8963182681b11f6f6e689f0f5b396d9bf8eee7fa7`).

## Interval dot initialization and execution counters (20 December 2026)

At `d0d6ca9d7f60e78218463f16f4b749dc51595d44` 25 distinct unexecuted spans
in the all-feature Hyperlattice interval function export pointed at
`?`. The scalar zero in `crates/hyperlattice-interval/src/lib.rs`
can fail even with no input values. The new test in
`crates/hyperlattice-interval/src/tests.rs` supplies invalid fixed
scales 32 and 64 to the private helper. Both return `InvalidScale`
before polling a term. The adjacent valid scales give zero on the
empty iterator (P3, P6, P35–P37).

Both new error instantiations hit the previously missed region.
The other 24 distinct spans involve empty or zero construction,
revalidation or capacity checks. A sealed scalar family validated
on ingress cannot acquire a different fixed scale in a later copy.
Restriction copies the occupied map prefix into an equally sized
chain. This review does not establish unreachability across targets.

All 115 parent tests and 116 revised tests passed. The coverage
commands still exited 1 with 1,387/1,412 lines, 1,366/1,444 regions
and 270/270 functions. Branches were unmeasured by default. Rust
1.100.0 with the unstable branch flag and bootstrap measured 97/108.
Across functions, all 54 source conditions had both outcomes.
At 11 positions each instantiation only took one side of a const
dimension or column choice. Taking the maximum number of outcomes
per position reproduced each file's total. This observation does
not replace the gate. `crates/hyperlattice-interval/README.md`
explains the distinction.

Default, fixed and all-feature Clippy, private HTML and JSON and
2/3/3 expanded test descriptions passed. Each affected inventory
had 39 documented items and four derived members. Passed 13 fixed
consumer tests, nine doctests, eight coverage tool cases, formatting,
22 inventory tests and 115 integration digests. Full workflows waived.

Local evidence branch `rustdoc-cartesian-regions-20261220` at
`a5f476aad4de97c2211e1a7c0f347d4062d27d9b` retains `docs/evidence/2026-12-20-cartesian-regions`
(42 files, 1,795,975 bytes, digest `482ca35efd0cd94a76705d44146f85488c14f1ef731442dd5d551bb6a360912f`).

## Boolean injectivity refusal and self contacts (20 December 2026)

At `d7a2e058325252d3f23c5932bc15b252b0c278a5` refusal of a four-control
workspace during unary discovery installed `false` in the carrier's
injectivity cache. Self-contact scheduling continued despite
`StorageUnavailable` (P4, P6, P11, P13, P17, P35–P37).

The private query in `crates/hypercurve/src/curve_support.rs`
distinguishes a missing injectivity proof from a refusal in domain
containment, Bézier chart recovery or rational component selection.
`crates/hypercurve/src/bezier_split.rs` restricts its lossy convenience
check to tests. `crates/hypercurve/src/curve_support_intersection.rs`
keeps the reason during point admission and polynomial self queries.

In `crates/hypercurve/src/curve_region_boolean.rs` only decided
certificates enter the cache. Discovery, event insertion, vertex
comparison and canonicalization propagate blockers with the carrier
family. `crates/hypercurve/src/curve_region_boolean/pair_kernels.rs`
preserves refusals in overlap and adjacency checks.
`crates/hypercurve/src/curve_region_boolean/regularization.rs`
requires admitted proofs before using a simple loop to select the
material side. This does not certify every upstream axis recognizer.

`crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
checks one-shot storage refusal, a fresh and cached successful
quarter-circle query, cold and warm work denial and the single
self-pair retained for a retracing quadratic under both policies.

The six initial and 17 extended cases passed. Both default and
all-feature runs passed eight focused cases, private HTML, JSON
and expanded test checks. All 2,859 and 2,927 tests had descriptions.
Each seven-file inventory counted 846 documented items and 109
derived members. All-feature Clippy passed.

Passed 163 Hypercurve integration and 40 library tests, six HyperBREP
extrusion and three HyperDRC tests. Both one-iteration debug Boolean
runs returned checksum 20. This checks the workload, with no performance
claim. Formatting, 22 inventory cases and 115 integration review hashes
passed. Full workflows waived.

Local evidence branch `rustdoc-injectivity-replay-20261220` at
`d3d77d8a63340e43603205524ffac5aa164909e3` retains `docs/evidence/2026-12-20-injectivity-replay`
(24 files, 1,260,676 bytes, digest `23c85d9dd36dbbbfbe608b306d0eb9bd74d243cd8f94b98aea35f41ac7de47ab`).

## Public injectivity during cancellation (20 December 2026)

At `3d2f772fb2fe50ce42aaa40daeb638679a6f816b` both a whole curve and a
native span returned `Ok(false)` to a cancelled callback. The outer
budget rejected publication but an inner caller could already have
taken the missing-proof branch (P4, P6, P11, P13, P35–P37).

`crates/hypercurve/src/curve_injectivity.rs` checks work before
querying and before releasing a certificate or a negative result.
Restrictions follow the original source under that check. Refused
evaluator preparation blocks the query. Ordinary lack of a rational
view can still leave the image uncertified. In
`crates/hypercurve/src/curve.rs` a native span uses the same work
checks and the existing family mapping from
`crates/hypercurve/src/curve_support.rs` before rationalization.

`crates/hypercurve/tests/curve_injectivity.rs` cancels inside each
policy callback before and after a successful retry. It checks the
classification operation, original family, inner budget refusal and
outer cancellation. Fresh tokens recover certified answers for an
increasing weighted quadratic and a retracing polynomial quadratic.
The second answer is a missing certificate. This test does not cover
every internal storage refusal in a coordinate or parallel proof.

All five integration cases and six focused library cases passed
under both feature selections. Clippy, private HTML, JSON and
expanded checks passed. Both library inventories had 533 documented
items with 88 derived members. The integration inventory had three
documented items. The expansions covered all 2,859 default and
2,927 all-feature library tests and all five integration tests.

Passed 31 additional integration tests including NURBS fillet contact
replay, 25 library tests, 34 HyperBREP tests and a check of the
spline replay bench. Formatting, 22 inventory tests and 115
integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-public-injectivity-20261220` at
`12aeee6442846c5410d1127aae7a8e2a6bba61ea` retains `docs/evidence/2026-12-20-public-injectivity`
(24 files, 1,133,797 bytes, digest `132f6ec9ff69eb8f1daafc7544bbfc15cac05e24115693aea5eb8a3d67129084`).

## Refused storage while walking retained fragments (20 December 2026)

At `6e939d8bba4dc3fc35e964d890f52031f1cdaa02` neither the two-edge walk
nor indexed adjacency reached a fallible slot reservation. The tests
failed on an unconsumed refusal. They do not require host memory
pressure (P6, P11, P13, P17, P35–P37).

- `crates/hypercurve/src/storage.rs` shares one fallible reservation
  path for exact vector lengths and incremental collection growth.
  A spare vector slot needs no reservation.
- `crates/hypercurve/src/bezier_arrangement.rs` checks reservations
  for endpoint data, candidate maps and buckets, adjacency and chain
  construction. It checks the sum of chain lengths and reserves all
  indices before the final duplicate check. Storage failure remains
  distinct from invalid traversal. This does not account for all
  allocations inside coordinates and tangent evidence.
- `crates/hypercurve/src/bezier_arrangement/work_tests.rs` denies
  each of five two-slot requests, the first outgoing edge and both
  the first vertex table and bucket reservations. It checks order,
  counts and closure on retry with both predicate policies.
- `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
  denies the four-index check for the intersection of two squares.
  The dispatch trace shows a single walk. Retrying the same topology
  gives the four directed line segments of the square [1,2]².

Nine work tests and then ten tests including Boolean reconstruction
passed. Both feature selections passed 16 focused tests and private
HTML, JSON and expanded checks. All-feature Clippy passed.
Descriptions covered 2,862 default and 2,930 all-feature tests.
Each four-file inventory counted 219 documented items and 38 derived
members. Passed 70 Hypercurve library and 70 integration cases,
six HyperBREP extrusion tests and three HyperDRC tests. Both
one-iteration debug Boolean runs returned checksum 20, with no
performance claim. Formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-arrangement-storage-20261220` at
`e7883069a0c4209983df7b364d25e13b0850fa1d` retains `docs/evidence/2026-12-20-arrangement-storage`
(20 files, 1,139,968 bytes, digest `99fcf8036a3c575c60f06b1ed5aa179d87339edc0a20a2869d7b6a64ca3647cf`).

## HyperVoxel target selection and checked examples (20 December 2026)

At `92106d2e5e4ed4db4bd668c69fb5e25ef65bd136` all three commands in
`crates/hypervoxel/fuzz/README.md` used the repository root and
selected the wrong package. The default 19 targets lacked all three
names. The nested package lists six binaries. Reviewed the guide
against each harness. The inventory now distinguishes batch intake
from sampling, cube closure declarations from omitted geometry and
fixed translation pairs from input-driven coordinates (P37).

`scripts/test-adversarial-drivers.py` checks the root invocations,
nested directory and complete target list. The three directory
checks failed before correction. All eight driver tests passed in
normal and optimized Python after the final edit. Locked binary
checks and private HTML and JSON passed for all six. JSON displaced
the HTML pages in the first validation directory. Separate copies
passed the item and rendered introduction checks.

Ran the three examples with nightly and cargo-fuzz 0.13.2 in disposable
directories. All reported nonzero coverage after the initial empty
corpus warning. The address, cube and adapter runs finished 5,658,
45 and 75,470 inputs respectively. A 13-second cube input is recorded
in the log. The 30-second request allowed 33 seconds for that run.
These short campaigns do not establish exhaustive correctness or a
performance bound. Formatting, 22 inventory tests and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-voxel-guide-20261220` at
`2e7fd2267893f772daec3d41e485f38d2d621dbf` retains `docs/evidence/2026-12-20-voxel-guide`
(22 files, 528,817 bytes, digest `8e7fa42795386f7280c377abe40c78ed851cc67a3269b38b3d87711106b34dcd`).

## Fuzz guide working directories (20 December 2026)

At `512066bb98e7e21b458bda21bde988c6f3828737` six guides gave paths
relative to individual crates without naming the starting directory.
From the repository root all six check commands selected the root
package. The corresponding run commands selected that same directory.
`scripts/test-adversarial-drivers.py` now checks the chosen manifest
and target. The initial 12 directory checks failed (P37).

- `crates/hyperevolution/fuzz/README.md` separates the 64 fixed
  pairs from the byte-selected crossover split.
- `crates/hypergraphics/fuzz/README.md`,
  `crates/hyperpack/fuzz/README.md` and
  `crates/hyperphysics/fuzz/README.md` give repository-root commands
  for the scene, packing and physics targets.
- `crates/hyperparts/fuzz/README.md` names both entry points.
  Adding `--locked` to every command failed here on a fresh checkout.
  The ignored lockfile must be generated before locked checks.
  The regression covers that first command.
- `crates/hypersdf/fuzz/README.md` distinguishes the two contour
  targets and the fixed representation matrix.

Nine driver tests passed in both Python modes. Cargo-fuzz 0.13.2
listed all nine binaries. All six check commands, private HTML, JSON
and rendered introductions passed. Package-specific output directories
keep both representation targets distinct. The five members without
direct prose are derived on Hypergraphics' `SceneInput` for decoding,
size hints and debug formatting. This does not inventory all anonymous
callback items. No campaigns were run for these six guides. Three
ledger tests, five evidence tests, formatting, 22 inventory cases and
115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-fuzz-guides-20261220` at
`657b64a9317030b5b0fcd97185fa790744652b9f` retains `docs/evidence/2026-12-20-fuzz-guides`
(33 files, 530,199 bytes, digest `0551ba96f13a3d2a2701f6af32000532edd57af8e60afe3fd390347e72ffa94c`).

## Resource refusals in coordinate proofs (20 December 2026)

At `81ff7864844d25df0b20dd3207458b54865350f2` a refused four-slot power
basis row could still produce an injectivity certificate, a subdivision,
an empty self-contact result or a successful parallel proof. The x and y
coordinates of the mixed-weight cubic both equal t. Each numerator
is t times the positive weight 3 + 48(t − 1/2)². Trying the other
axis could hide a one-shot denial. The Boolean pair regression also
reproduced `Ok(false)` after work denial (P4, P6, P11, P13, P17,
P35–P37).

- `crates/hypercurve/src/rational_bezier_general.rs` separates
  optional axis evidence from required decisions. Refusal stops
  the search before populating root lineage or returning children.
  `crates/hypercurve/src/bezier_split.rs` still requires a decision.
  `crates/hypercurve/src/rational_bezier_general/intersections.rs`
  and `crates/hypercurve/src/rational_bezier_general/parameter_images.rs`
  carry the outcome into self-contact and retained image queries.
- `crates/hypercurve/src/curve.rs`,
  `crates/hypercurve/src/curve_injectivity.rs` and
  `crates/hypercurve/src/curve_rational_location.rs` keep the
  original query when certifying spans and inverting endpoints.
  `crates/hypercurve/src/curve_support.rs` and
  `crates/hypercurve/src/curve_support_intersection.rs` preserve
  the family context of a declined parallel or rational union proof.
- `crates/hypercurve/src/bezier_offset/parallel.rs` checks the
  retained range, source coordinate and, at nonzero distance,
  regularity and interior cusps. See the range controls in
  `crates/hypercurve/src/bezier_offset/conversion_tests.rs`.
  `crates/hypercurve/src/bezier_offset/algebraic_chord/chord_kernel.rs`
  and `crates/hypercurve/src/bezier_algebraic_image.rs` propagate
  refused coordinate evidence.
- `crates/hypercurve/src/curve_region_boolean.rs` and
  `crates/hypercurve/src/curve_region_boolean/pair_kernels.rs`
  distinguish absent scalar endpoints from refused evaluations.
  `crates/hypercurve/src/curve_region_boolean/certified_successor_tests.rs`
  checks both Boolean families under denial and still compares the
  completed shortcuts with full discovery.

All seven focused tests passed after a test compilation fix.
Private HTML, JSON, expansion and Clippy passed. Each feature
selection passed 14 cases. The edited files had 2,178 documented
items by default and 2,180 with all features. Both had 260 derived
members without direct prose. All 2,868 and 2,936 expanded tests
had documentation. Downstream runs passed 138 library tests, 212
Hypercurve integration cases including the NURBS fillet, 40
Hyperbrep cases and three HyperDRC cases. Independent and shared
debug Boolean workloads each returned checksum 20. No timing
claim. Formatting, 22 inventory cases and 115 integration digests
passed. Full workflows waived. Coefficient row storage inside
the Bernstein derivative still requires separate review here.

Local evidence branch `rustdoc-axis-refusal-20261220` at
`7e5fea4de1215ce40b093975a4dc014057e7f9ef` retains `docs/evidence/2026-12-20-axis-refusal`
(24 files, 1,366,595 bytes, digest `ce95b79fb20a053fbe3781c5b3908add7b9b4a3951cc139f0f3a8b527a4f372b`).

## Bernstein derivative storage and retry (20 December 2026)

At `f6a588470ffe5e479b93763ca161b11060114a73` a quadratic turning at
one half bypassed the three-slot reservation entirely. On the
mixed-weight diagonal a six-slot refusal could first surface later
in polynomial construction (P4, P6, P11, P13, P35–P37).

`crates/hypercurve/src/rational_bezier_general.rs` computes
N′W − NW′ for one coordinate N/W. The weighted row, two first
difference rows, product of length 2n and copies for isolation
now use fallible storage. The per-axis cell serializes construction
and keeps only a complete numerator. It can survive a refused
isolation copy. Neither a denied computation nor a missing exact
factor initializes an empty result.

`derivative_rows_retry_after_each_refusal` checks the public
classification and family, the cache state and two exact retries
for the sole turn of (2t − 1)². Under both policies
`derivative_rows_block_before_a_second_component` checks a fresh
product refusal and two warm copy refusals for the derivative
of the diagonal. It verifies denial of cached access, no y fallback
and successful recovery. This covers row slots. Scalar internals
and total isolation memory are separate concerns.

Clippy, private HTML, JSON and expanded checks passed. Both builds
passed 18 focused tests. The source had 336 documented items by
default and 337 with all features, each with 33 derived members
without direct prose. All 2,870 and 2,938 expanded tests had
documentation. Downstream runs passed 135 library and 170 integration
tests in Hypercurve, including the degree-37 section and quintic
endpoints, plus 24 Hyperbrep and three HyperDRC cases. Formatting,
22 inventory cases and 115 integration digests passed. Full
workflows waived.

Local evidence branch `rustdoc-derivative-workspace-20261220` at
`110ca9af97307465643d3c95bf0a6ca3a5edd75c` retains `docs/evidence/2026-12-20-derivative-workspace`
(20 files, 1,151,725 bytes, digest `9d840df8ab594b9d2e1244e3251ad72a62c5164bc4f226d5b8547e75aa8a31b7`).

## Hyperdynamics command paths and private fuzz documentation (20 December 2026)

At `5932e5f3d05e88c8872569d377f91100eee0be0f` the first example in
`crates/hyperdynamics/fuzz/README.md` omitted its working directory.
From the repository root its manifest selected `csgrs-fuzz`.
Both blocks now run from the root and identify the intended package.
`scripts/test-adversarial-drivers.py` reproduces three path mismatches
on the original commands and checks both targets including the run
indented under the Linux linker flags.

Reviewed the separate working directories and target selections in
`crates/hyperlimit/fuzz/README.md`,
`crates/hyperlattice/fuzz/README.md` and
`crates/hyperlattice/fuzz/run_fuzzing.md`. The representation
targets have the same name. Their oracles, inputs and benchmark
recipes differ. Each workspace had separate private HTML and JSON.
All nine binaries passed the rendered and source checks with 120
documented items and 35 derived trait members without direct prose
for formatting, cloning, decoding or size hints. The inventories
omit some helpers inside anonymous constants.

Both Python modes passed nine driver tests. The two Hyperdynamics
commands passed three deterministic tests, and the nested Clippy
check passed. Cargo-fuzz 0.13.2 listed all nine targets. Each
Hyperdynamics target completed 16 development runs from two
eight-byte seeds with compressed debug sections. These smoke tests
do not measure release performance or reproduce a full campaign.
Formatting, three property tests, five evidence tests, 22 inventory
cases and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-dynamics-guide-20261220` at
`51724c1665cd3a7eaa33e83c1c873d4170ffeffd` retains `docs/evidence/2026-12-20-dynamics-guide`
(22 files, 532,690 bytes, digest `ae21da0c850d42d033c4ec20eed66d253266d00eb5b51a5f17fd04d1dd9e776a`).

## Manufacturing release paths and readiness (20 December 2026)

At `0ee32166f1b3790dd068c99f3f1ad666626fe508` the release guide did
not explain how to distinguish a verified bundle with retained
findings from a clean design or a command failure. The existing
CLI suite covered clean ZIP output and a blocked design check.
It lacked a blocked build, read and comparison across transports.

Reviewed `crates/hypercircuit/docs/manufacturing-release.md` against
the CLI and bundle readers. `crates/hypercircuit/src/manufacturing_release.rs`
now explains the ASCII case-insensitive extension rule, archive
limits, signature policy and partial writes on the three path
methods. `crates/hypercircuit/tests/cli.rs` builds a design with
two DRC handoff omissions into a mixed-case ZIP and a directory
named `.zip`. Both build and verify returned 2. Inspection retained
the blockers, comparison reported identical releases and the missing
archive returned 1. No release implementation changed.

Read the ownership split in
`crates/hypercircuit/docs/architecture/manufacturing-boundaries.md`
and all five adjacent decisions.

- `crates/hypercircuit/docs/architecture/decisions/0001-release-content-addressing.md`
  applies to the bundle inventory. Unrelated on-disk directory
  entries are outside the catalog reader's check.
- `crates/hypercircuit/docs/architecture/decisions/0002-canonical-coordinates.md`
  distinguishes exact modeling coordinates from format projections.
- `crates/hypercircuit/docs/architecture/decisions/0003-release-signing.md`
  separates the built-in signature check from organizational trust.
- `crates/hypercircuit/docs/architecture/decisions/0004-domain-ownership.md`
  reserves readiness policy for HyperDRC and control for equipment.
- `crates/hypercircuit/docs/architecture/decisions/0005-licensed-exchange-adapters.md`
  records the adapter boundary. This review checks local documentation
  and implementation constants. It does not certify external format
  conformance or licensing.

The new witness passed before the prose edit. Clippy, 11 workflow
tests and the guide path check passed. The initial inventory lost
its HTML when writing JSON. Separate output copies passed the
release-feature and all-feature inventories with 771 and 787
documented root re-exports. Each build passed nine library and
five CLI tests. Expansion found documentation for all 107 library
and five CLI tests. Private HTML and JSON checks covered 190
documented release items and seven CLI items, with 58 derived
members without direct prose. Formatting, 22 inventory cases
and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-release-paths-20261220` at
`e30a810519015ad052462cdedda3541de568be2c` retains `docs/evidence/2026-12-20-release-paths`
(22 files, 574,223 bytes, digest `624a45b8d17d325cb77b67834e6a6eccf7b8f21d2af6a1ae49153813702a88a1`).

## Scalar boundary tests and native interval target inventory (20 December 2026)

At `7d6ff28a18c8c78d74f669c3a19b4e5d268c78c6` all three coverage runs
included the `perf_atlas` example harness. The comment in
`scripts/interval_coverage.py` excluded examples. The summary now
identifies the kind and name behind every test executable.
`scripts/test-interval-coverage.py` distinguishes a test and an
example with the same name and rejects two identities for one path.
Both Python modes passed ten tests. The sorted executable lists
were unchanged (P6, P35–P37).

Checked the coverage paragraphs and manifest selections in
`crates/hyperinterval/README.md`,
`crates/hyperlattice-interval/README.md` and
`crates/hyperdynamics/README.md`. The reviewed digest in
`docs/research/rustdoc-integration-status.json` follows the last
guide. Each report includes one library and one tested example.
The remaining 58, 24 and 22 executables respectively are integration
tests. Production totals count files under src with the existing
test-module exclusions.

- `crates/hyperinterval/tests/monotone_ingress.rs` checks separate
  canonical fractions near one and two. Comparison pays two linear
  stages before equal endpoints can share an image. Either magnitude
  can distinguish the endpoints. Exp, log and atan preserve directed
  cells and retry at the measured cutoff.
- `crates/hyperinterval/tests/split_division.rs` checks that two
  successful exponentials still need work for normalization. The
  images of zero and one have a gap at unit spacing and meet at
  spacing two. A retry checks membership in the former gap.
- `crates/hyperinterval/tests/translated_real_ball_signal.rs` checks
  both cancellation flags and two radii around √3 − √2. This covers
  forwarding a flag to the displacement. It does not force a signal
  change during refinement.

All 348 scalar, 116 Cartesian and 216 dynamics cases passed. All
three coverage gates still exited 1. Scalar coverage rose from
5,177 to 5,180 of 5,209 lines and 6,675 to 6,679 of 7,133 regions.
All 552 functions executed. The other file counters were unchanged.
Branches were unmeasured. Clippy, private HTML, JSON, 15 and 18
expanded tests under real-ball and all features, formatting, 22
inventory tests and 115 integration digests passed. The three test
sources had ten documented items and two derived members without
direct prose in each JSON inventory. Full workflows waived.

Local evidence branch `rustdoc-interval-boundaries-20261220` at
`b227074f7af4abb670cab500c736b9fb626908e6` retains `docs/evidence/2026-12-20-interval-boundaries`
(66 files, 2,390,657 bytes, digest `45d492182ff1b80678110a618168dad7638b0df9d0d89b6551471e947ab5599c`).

## Hyperdynamics diagnostic provenance (20 December 2026)

At `043cd16aa55c6569d7a014776bb8027a96bec0a7` the all-feature production run missed typed
conversions and source chains used to explain failed enclosures.
Reviewed the new `crates/hyperdynamics/tests/error_sources.rs` and
the changed rejection case in `crates/hyperdynamics/tests/rk_proposal.rs`
against the field, proposal and solver implementations (P6, P30,
P35–P37). Eight tests construct public errors, check downcastable
causes and distinguish local errors from wrappers. These conversions
do not establish reachability from a particular trajectory. The RK4
case separately follows an actual failed native evaluation to its
stored domain error. Six initial test expectations assumed the
Cartesian layer displayed a scalar variant name. Corrected them to
check the scalar message and retained the typed checks.

All 216 parent and 224 final instrumented cases passed. Production
coverage rose from 5,070 to 5,276 of 5,473 lines, 4,689 to 4,933 of
5,641 regions and 593 to 644 of 665 functions. Both gates exited 1.
Branches were unmeasured. Clippy, private HTML, JSON and expanded
tests passed with rk-proposal alone (2 and 14) and all features
(8 and 15). Formatting, 22 inventory regressions and 115 integration
digests passed. Full workflows waived.

Local evidence branch `rustdoc-dynamics-causes-20261220` at
`b838799a9ff8d47958d6c821110d2ac2acea2992` retains `docs/evidence/2026-12-20-dynamics-causes`
(34 files, 1,312,087 bytes, digest `67cf40aa78f4a996bb9a08913279f9cc42ef15489d8219b18c82f1f6781fd56f`).

## Hyperdynamics retained requests and local maps (20 December 2026)

At `7625b6f7b463f32621ab273d512610e131474887` the all-feature run left 17 public accessors
uncalled. Reviewed their implementations and extended these five
consumer tests (P6, P30, P35–P37).

- `crates/hyperdynamics/tests/flow_sensitivity.rs` checks the
  shear derivative I + tJ with J² = 0 on each 1/8 segment. Both the
  local endpoint and the entire local tube restart from the identity.
- `crates/hyperdynamics/tests/flow_noise_evolution.rs` checks both
  shear directions, the retained search and candidate, shared evidence
  and the outer polynomial used in substitution. A stopped request
  for 3/8 reaches 1/4 before resumption.
- `crates/hyperdynamics/tests/field_taylor_model.rs` distinguishes
  physical state order from the polynomial binding order.
- `crates/hyperdynamics/tests/reachability.rs` uses the retained
  policy for the one-short retry.
- `crates/hyperdynamics/tests/rk_proposal.rs` checks the proposer’s
  field identity and compiled source before certification.

Updated two digests in `docs/research/rustdoc-integration-status.json`.
All 65 affected cases passed with Clippy, private HTML, JSON and
expanded test checks. Both instrumented runs passed 224 tests and
exited 1 on incomplete coverage. Lines rose from 5,276 to 5,328 of
5,473, regions from 4,933 to 4,986 of 5,641 and functions from 644
to 661 of 665. All 17 signatures left the uncovered span list.
Branches were unmeasured. Formatting, 22 inventory regressions
and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-dynamics-retention-20261220` at
`c94239090ee67271df6fa074d0e1fb70d231d0f7` retains `docs/evidence/2026-12-20-dynamics-retention`
(36 files, 2,861,766 bytes, digest `5cdceda8f9d64e52b12bf81840542848d0322036d4701c6fa019d364c2fcae7c`).

## RK4 and sensitivity failures before publication (20 December 2026)

At `e78221d194d9120f2786f5e748adbf62e18e3ce3` the production profile missed nonpoint RK4
times, rejection of padded bounds and the inverse chart coefficient
failure in sensitivity (P6, P30, P35–P37). Reviewed the affected
paths and added two cases to `crates/hyperdynamics/tests/rk_proposal.rs`.
An interval in either time slot fails even with an empty initial box.
For the constant field (0, 2) over one unit, a finite relative pad of
binary64 MAX overflows on the second span. The error identifies the
second coordinate and preserves all four finite derivatives and the
first bound. Retrying the stored request with ordinary padding gives
the certified point (0, 2).

In `crates/hyperdynamics/tests/flow_sensitivity.rs` zero scalar
work stops the initial inverse chart conversion. The test checks
the typed cause and source reference count before the measured
budget and retry checks. Updated the reviewed digest in
`docs/research/rustdoc-integration-status.json`.

The 226 instrumented cases passed. Production coverage rose from
5,328 to 5,342 of 5,473 lines, 4,986 to 4,997 of 5,641 regions
and 661 to 663 of 665 functions. The gate still exited 1. The two
remaining functions handle unexpected lane counts in field and
Taylor images. No invalid program was fabricated. Branches were
unmeasured. Clippy, private HTML, JSON and expanded tests passed
with rk-proposal, flow-sensitivity and qr-evolution together (12
and 16 tests) and all features (16 and 17). Formatting, 22 inventory
regressions and 115 integration digests passed. Full workflows waived.

Local evidence branch `rustdoc-dynamics-failures-20261220` at
`6318ae060e983224ba99f99a98fa3d3db3f594c7` retains `docs/evidence/2026-12-20-dynamics-failures`
(32 files, 1,213,508 bytes, digest `c41097a34807fa99f2ce8d0e8189ca31da83e7b703575a49e5cad8a100232bef`).

## HyperBRep surface families and local chart derivatives (20 December 2026)

At `bdcb4272f3bf5c1fb2e1e79e475c40fdf9ae4982` the range guide claimed a runtime diagnostic for
implicit inputs. The public surface family enum has no such variant.
Reviewed `crates/hyperbrep/AGENTS.md`, `crates/hyperbrep/README.md`
and `crates/hyperbrep/docs/SURFACE_INTERVAL_RANGES.md` in full against
the constructors, chart validation, native projections, examples and
`crates/hyperbrep/src/geometry/interval_ranges.rs` (P6, P19, P20,
P30, P37). Corrected the supported domain, chart and budget descriptions.
Historical qualification numbers were not rerun.

In `crates/hyperbrep/tests/interval_ranges.rs` the new cases identify
all eight unsupported carriers. The seven analytic and procedural cases
also check cancellation precedence with zero graph allowance. A clamped
bilinear NURBS and a Bézier tensor use the same net. After a split at
1/4 the right NURBS child rejects u = 0 and keeps the exact split point.
The Bézier child has a unit chart. Its full coordinate and partial ranges
include the local 3/4 factor. The first fixture build incorrectly called
a constructor on the retained point. The test now lifts an authored point.

Both examples, the README doctest and local links passed. Native checks
passed four owner cases including dispatch and cold replay, twelve range
cases and the sixteen-cell example test. WASI passed eleven serial cases
and the example using Node 24.22.2. Worker sharing ran natively. Clippy,
strict private HTML, both public and private page paths and JSON passed.
JSON covered 40 documented adapter items and 11 test items with six
derived members lacking direct prose. The HTML check was corrected for
JSON replacing the library pages and for the two module paths. Expanded
checks found prose on 443 library and 12 integration tests. Formatting,
22 inventory regressions and 115 review digests passed. Full workflows
waived.

Local evidence branch `rustdoc-brep-surface-domain-20261220` at
`7287fb046a0b8c7e5166a6209b49976e9b00a8ce` retains `docs/evidence/2026-12-20-brep-surface-domain`
(32 files, 605,522 bytes, digest `aaf72e33317a177df459acc9e23df08f4cef5bbb79c74193c919dc859d5e77ec`).

## HyperBRep decision and ownership records (20 December 2026)

Reviewed `crates/hyperbrep/docs/architecture/0001-exact-decision-contract.md`
and `crates/hyperbrep/docs/architecture/0002-model-ownership-and-validity.md`
in full (P6, P19, P20, P30, P37). At `efe29913ba1b60b8c443facea614fa9e5289abb4` the comparison
example lacked the required policy argument (E0061). With the strict
policy, π + e and e + π are structurally unequal but compare exactly
equal. The new doctest in `crates/hyperbrep/src/lib.rs` checks certainty
and the corresponding parameter comparison. The separate positive
exponential difference still gives a typed undecided comparison even
inside an ambient provisional call. The strict scope uses
`with_strict_topology`. Recorded the direction and orientation trait
gap separately from the target.

Checked builder publication, key lifetime, face boundaries, operation
scopes and version 17 replay. The keys’ construction scope holds a
weak reference to the published arena. The second record had required
an outer wire for every face and described selected replay as absent.
A doctest on `FaceRef::outer` in
`crates/hyperbrep/src/ownership/references.rs` constructs a sphere,
checks the boundaryless face and repeats the checks after JSON
validation under a new revision identity.

All 37 ownership, selected replay, retained parameter and work budget
integration cases passed, plus the sphere and weak publication unit
tests. Six runnable and two compile-fail doctests passed under both
default and all features. Private HTML and JSON passed with warnings denied.
The two source files had 290 and 292 documented items respectively
by configuration, plus ten derived clone and ten derived formatting
methods without direct prose. Crate-wide ordinary private pages linked
all 781 and 804 derived methods to trait documentation. Matching
hidden-item checks exited 1 with 35 and 37 unmatched compiler-generated
`Eq::assert_fields_are_eq` methods respectively. These remain separate
findings. Focused Clippy, local links, formatting, 22 inventory
regressions and 115 review digests passed. Full workflows waived.

Local evidence branch `rustdoc-brep-decision-contract-20261220` at
`6d5a969bb9d28f1731de4922e9e251e4dc5194c5` retains `docs/evidence/2026-12-20-brep-decision-contract`
(36 files, 569,332 bytes, digest `18975f795c69da310c881297cbe66ab717207c624adc52125dd5225bf7729034`).

## Derived signatures and associated types across 25 libraries (20 December 2026)

At `632b658282b135511df87f523e67a3c5fbced58e` the P37 checker accepted a duplicate
`PartialEq::eq` signature without prose beside a documented one on a
real private Rustdoc page. It also missed bare associated type sections.
`scripts/check_rustdoc_derived.py` now compares the number of matching
signatures and descriptions independently. A reference on the right of
a type definition cannot stand in for the defining link. The checker
ignores summary text and a split “Read more” label. Added regression
cases in `scripts/test-rustdoc-fields.py` and updated the usage notes.

Both private HTML and JSON builds passed with warnings denied for the
25 primary workspace libraries on x86_64 Linux, all features, Rust 1.100.0.
With and without hidden items, direct prose covered 60,807 declarations,
4,456 named re-exports, 33 glob or underscore bindings and 2,154 members
of non-derived trait impls. These counts exclude derived members. They
do not establish semantic review or cover other targets, feature sets
or nested workspaces.

Ordinary private pages without dependency docs had 81 method findings on
4,564 pages. All 17 unlinked HyperDRC methods matched on a separate build
with the locked Clap documentation root, bringing confirmed descriptions
to 13,153 of 13,217 methods. Of 148 derived associated types, 116 had
descriptions. The remaining 64 methods and 32 vector ABI types had linked
signatures without descriptions across 16 WebAssembly exports. Including
hidden items added 994 compiler-generated `Eq::assert_fields_are_eq`
methods without descriptions. The checker still exits 1 for these gaps.
Owner documentation does not count as member prose.

All 19 field and derivation tests passed in ordinary and optimized Python.
The 22 scope and expanded-test regressions, 115 maintained review digests
and workspace formatting passed. Full workflows waived.

Local evidence branch `rustdoc-rustdoc-method-evidence-20261220` at
`e63727408221223f6209afbfd8dd653693d0df2a` retains `docs/evidence/2026-12-20-rustdoc-method-evidence`
(108 files, 1,456,299 bytes, digest `35d801b691611eeee24b0138278e35f1ada5f9dcdb6bfe862f087eb13298e0e0`).

## STEP lookup and scalar limit locations (20 December 2026)

At `51ac5f7b69da4ca4a9120a3dc2c08d24f59a7d18`, four public admission tests failed under
small budgets (P6, P30, P37). A cached unit lookup reported target #9000
at byte zero instead of the reference in #9004 at byte 2498. A scalar
refusal pointed to the start of the uncertainty record. The resolver in
`crates/hyperbrep-io/src/step/decode.rs` now locates these refusals at the
consumed token. Direct visit refusals retain the requested ID at byte
zero. A direct miss after lookup has no referring entity. Updated
`crates/hyperbrep-io/src/step/error.rs` and the ownership and resource
sections of `crates/hyperbrep-io/docs/STEP_MAPPING.md` to distinguish them.

Traced repeated lookups through
`crates/hyperbrep-io/src/step/representation.rs`,
`crates/hyperbrep-io/src/step/faceted.rs` and
`crates/hyperbrep-io/src/step/advanced/mod.rs`.
Retained the original token through
`crates/hyperbrep-io/src/step/advanced/faces.rs`,
`crates/hyperbrep-io/src/step/advanced/pcurves.rs`,
`crates/hyperbrep-io/src/step/advanced/surfaces.rs`,
`crates/hyperbrep-io/src/step/advanced/cone.rs`,
`crates/hyperbrep-io/src/step/advanced/curves.rs`,
`crates/hyperbrep-io/src/step/advanced/circles.rs` and
`crates/hyperbrep-io/src/step/advanced/spline.rs`.
The branch test in `crates/hyperbrep-io/src/step/advanced/cone_tests.rs`
now selects the actual support reference on face #39. The public cases in
`crates/hyperbrep-io/tests/step_admission.rs` cover repeated dispatch,
cache hits, duplicate reference spellings, multibyte text, exact retry
and budget precedence over missing definitions and invalid attributes.

The box, extrusion, supplied cylinder and cone probes retained the same
387 lookup targets in the same order, restoring positions on 28 repeat
visits. Exhausted every visit allowance below first success. Each refusal
matched the successful trace. The four imports completed with 66, 118,
119 and 84 visits respectively. Across the same four imports, all
294 scalar refusals matched numeric token starts and owning entities
from a separate syntax traversal. Retrying at the first sufficient
allowance published each selected body.

Read `crates/hyperbrep-io/docs/PARSER_REVIEW.md` in full. Checked local
syntax against numeric admission, sorted ID validation, binary padding,
writing, header and text decoding. The upstream comparison remains a
historical snapshot and was not rerun. Strengthened
`crates/hyperbrep-io/tests/part21.rs` with both large integer literals,
exact powers of ten and serialized lexemes. A real conversion in
`crates/hyperbrep-io/tests/error_sources.rs` distinguishes the authored
exponent limit from Hyperreal expansion refusal via the standard cause chain.

All 151 native package tests passed including four doctests.
On wasm32-wasip1 with Node 24.21.0, 25 tests passed. The native
64 KiB thread test requires thread creation. Its 20,000-level aggregate
assertions also passed separately on the WASI guest stack. Node marked
WASI experimental. The ordinary private inventories on Linux and WASI
matched, covering 849 declarations, 64 named bindings, one glob and 15
non-derived trait members with direct prose. Both ordinary HTML builds
and the native public and hidden builds passed with warnings denied.
Expanded harnesses matched 33 documented tests. Clippy on all package
targets, formatting, local links, 22 scope regressions and 115 review
hashes passed. Full workflows waived.

With Rust 1.100.0, changing Rustdoc flags in a shared target reused
ordinary HTML, and moving the JSON directory preserved a hard link
overwritten by the next build. Independent copies and fresh HTML
confirmed descriptions on all 134 ordinary derived methods. The eight
hidden `Eq::assert_fields_are_eq` methods had matching signatures without
prose (exit 1). A deliberately mismatched control found zero matching
signatures for those same eight. The usage example now isolates builds.
It passed on Hypercurve with nightly and 1,673 methods.

Local evidence branch `rustdoc-step-limit-sites-20261220` at
`bfe1b397a914adc942bcc17ce74261b724217c7f` retains `docs/evidence/2026-12-20-step-limit-sites`
(62 files, 1,144,752 bytes, digest `a9b2ddfc3c85cc736b64add517cafad9aec3bef2f612695ba5babacf9d408ef4`).

## STEP header and point cache diagnostics, README fixtures (20 December 2026)

At `e06dfdc6a6b13c2a6d45798fcaac7e5c67bd8a45`, five new admission tests reproduced
incorrect byte offsets (P6, P30, P37). A one-shot allocation refusal
for the point cache reported #1 at byte zero. The definition began at
byte 277 after a reference and multibyte text. The importer in
`crates/hyperbrep-io/src/step/geometry.rs` retains the definition site
before consuming its arguments. Retrying the import recovers all eight
vertices, the source IDs and the exact volume of 24/10^9 cubic metres.
See `crates/hyperbrep-io/tests/step_admission.rs`.

Reviewed the header and DATA declaration path through
`crates/hyperbrep-io/src/part21/mod.rs`,
`crates/hyperbrep-io/src/part21/parser.rs` and
`crates/hyperbrep-io/src/part21/writer.rs`. The parser keeps the header
terminator, derives keyword positions from borrowed text and distinguishes
bare DATA from a list. Clone and replay tests in
`crates/hyperbrep-io/tests/part21.rs` cover empty headers, bare DATA,
empty lists and named sections. Five measured x86_64 layouts retained
their sizes. The test-profile syntax benchmark exercised 10,000 entities,
20,000 nested levels and allocation-free input limit refusals. No speed
or peak memory comparison.

Checked `crates/hyperbrep-io/src/step/header.rs` and
`crates/hyperbrep-io/src/step/representation.rs` against missing, repeated
and malformed records, equivalent decoded strings, undeclared schemas
and unsupported imports. The last retain the requested representation
ID and identify the first unsupported literal. Updated diagnostic
contracts in `crates/hyperbrep-io/src/step/error.rs`,
`crates/hyperbrep-io/src/step/mod.rs` and the affected sections of
`crates/hyperbrep-io/docs/STEP_MAPPING.md`.

Reviewed `crates/hyperbrep-io/docs/history/README-2026-11-09.md`.
It matches the README at `69ba87a4eaa46f5ac617c0d469107383769d5fee`
after rebasing links. All four examples ran with the crate's inclusion
layout. A minimal wrapper lost the fixture path. Historical performance
claims were not remeasured. Direct Rustdoc on the previous
`crates/hyperbrep-io/README.md` also failed one example despite passing
Cargo doctests. The live example now reads from the package directory.
`scripts/test-hyperbrep-fixture-rustdoc.py` renders five private roots
and runs the four standalone examples. The original README still fails
under that control. Checked 43 local links and the package file list.

The derived method check missed Clone from
`crates/hypermesh/src/test_allocation.rs` in the admission harness
and three nested or external module probes. Four regressions failed
before correcting `scripts/check_rustdoc_derived.py` to follow Rustdoc
source paths. It rejects ambiguous mappings. The probes, shared helper
and all 21 cases in `scripts/test-rustdoc-fields.py` passed, including
optimized Python for the suite.

All 104 focused native tests passed, including four doctests. Repeated
15 admission cases serially. Rust 1.95 passed 29 integration cases and
both sets of four examples. Node 24.21.0 emitted experimental WASI
warnings. All 31 selected wasm32-wasip1 tests passed. The native
64 KiB thread test was excluded there and its 20,000-level assertions
passed separately on the guest stack. Package Clippy, formatting,
51 Python regressions and 115 integration review hashes passed.

Warning-denied public, private, hidden and WASI private Rustdoc built.
Native and WASI private inventories agreed on 859 declarations,
64 named bindings, one glob and 15 non-derived trait members with
direct documentation. Both ordinary HTML checks found prose on all
136 derived methods across 79 pages. The hidden check still reports
eight compiler-generated `Eq::assert_fields_are_eq` signatures without
prose (exit 1). The three expanded harnesses matched all 36 documented
tests. Full workflows waived.

Local evidence branch `rustdoc-step-header-sites-20261220` at
`6692751ac0fb78c7406f92a28b4454e6c699f5fa` retains `docs/evidence/2026-12-20-step-header-sites`
(73 files, 973,828 bytes, digest `e6c90eb32566912e6dadac510be5e175452ecdf83025bbdfc6eb55fad511de41`).

## HyperBREP archive envelopes and chord locations (20 December 2026)

At `caec450f533702b79ed7c172248b1b57306e00b0`, the public reader interpreted
`[8]` as an unsupported archive. An obsolete record before or after
the version also yielded `UnsupportedVersion(16)` despite a second JSON
value. Two new tests failed. Reviewed
`crates/hyperbrep/src/persistence/admission.rs` under P5, P6, P19, P30
and P37. Metadata admission and version recovery now read the same
single object through the end of input. Recovery skips payloads and
cannot charge the budget again. A complete unknown version still
takes precedence over a record error. If recovery fails, the original
diagnostic survives. Byte, token and nesting limits still run first.

Reviewed `crates/hyperbrep/src/persistence/limits.rs` and
`crates/hyperbrep/src/persistence/admission/shapes/dependency_depth.rs`.
Clarified the resource counters and the affected entry points in
`crates/hyperbrep/src/ownership/mod.rs` and
`crates/hyperbrep/src/persistence.rs`. Traced selected chord references
through the relevant cases of
`crates/hyperbrep/src/persistence/admission/shapes.rs`,
`crates/hyperbrep/src/persistence/selection.rs`,
`crates/hyperbrep/src/persistence/planar_points.rs` and
`crates/hypercurve/src/bezier_split.rs`.

Reviewed `crates/hyperbrep/tests/archive_structure.rs` and
`crates/hyperbrep/tests/support/archive_quota_inputs.rs`. Seven new
tests cover envelope diagnosis and chord replay. An initial attempt
to evaluate the selector on an independent scalar line failed with
a typed chart mismatch, now a regression. In both chord orientations
the matching planar lift takes (1,0) to (2,0,3). Exact coincidence and
stable bytes survived replay. The inline example requires nine records.
Export adds two shared endpoint definitions. A deeper query needs
depth three even with a malformed coordinate. Unused definitions still
reject incorrect indices, an off-line point and points beyond either end.

Reviewed `crates/hyperbrep/docs/SELECTED_ARCHIVE.md` and corrected
the version-17 graph list, validation order, root selection and resource notes,
source sharing and scope of closed circular edges. Checked six local
links and 20 evidence paths in the pinned local Git archive. Historical
measurements and the external algorithm reference were not requalified.

Passed 89 tests in 13 all-feature HyperBREP integration binaries,
11 persistence unit tests, one fresh-process selected face case, eight
doctests, 22 default-feature admission tests and the HyperBRep IO
procedural profile test. The test-profile archive benchmark exercised
native replay and seven typed refusals. Byte, depth and token rejection
reported zero allocation calls. No timing or retained-memory conclusion.
All 30 WASI admission and closed-edge cases passed under Node 24.21.0
with experimental WASI warnings. Focused Clippy, workspace formatting,
22 scope and harness regressions and 115 integration review hashes passed.

Warning-denied public, private, hidden and WASI private documentation
built. The native and WASI private inventories matched on 4,854
declarations, 191 named and nine unnamed re-exports and 170 non-derived
trait members with prose. Both ordinary HTML checks found 804 derived
methods on 343 pages. Hidden HTML still lacks prose on 37 generated
`Eq::assert_fields_are_eq` methods (exit 1). The admission integration
root rendered with its private helpers. Expanded harnesses matched 443
library and 17 integration tests with documentation. Full workflows waived.

Local evidence branch `rustdoc-archive-version-envelope-20261220` at
`8a7145ea0473a8a06c6b76fffe3d0439b4d94eaf` retains `docs/evidence/2026-12-20-archive-version-envelope`
(73 files, 2,686,626 bytes, digest `33fb87acb48f6ebf2a65418c6b542ce46372757772196e5fbc890e506bb38191`).
