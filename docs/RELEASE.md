# Release

This is the release procedure for the crates in this repository, and the
state of the current release. It applies [P37](../properties.md) and the
shipped-user-path rules in [`admission.md`](admission.md#the-shipped-user-path).

## Current release

| Crate | Planned version | Registry version recorded during release preparation | Notes |
| --- | --- | --- | --- |
| `hyperreal` | 0.14.0 | 0.13.0 | breaking |
| `hyperinterval` | 0.1.0 | not verified | first coordinated interval release |
| `hyperlattice-interval` | 0.1.0 | not verified | first coordinated interval release |
| `hyperdynamics` | 0.1.0 | not verified | first coordinated interval release |
| `hyperlattice` | 0.7.0 | 0.6.0 | breaking |
| `hyperlimit` | 0.5.0 | 0.4.0 | breaking |
| `hypertri` | 0.5.0 | 0.4.0 | breaking |
| `hypersolve` | 0.4.0 | 0.3.0 | breaking |
| `hypercurve` | 0.4.0 | 0.3.0 | breaking |
| `hypermesh` | 0.1.0 | — | first release |
| `hyperphysics` | 0.3.0 | 0.2.1 | breaking |
| `hypersdf` | 0.2.0 | — | first release; blocked, see below |
| `csgrs-wasm-docs` | 0.1.0 | not verified | publish before `csgrs` for its optional WebAssembly bindings |
| `csgrs` | 0.23.0 | 0.20.1 | breaking; blocked through `hypersdf` |
| `csgrs-ffi` | 0.1.0 | — | first release; blocked through `csgrs` |
| `hypergraphics` | 0.1.0 | — | first release |
| `hyperevolution` | 0.3.0 | 0.2.0 | breaking |
| `hyperpack` | 0.3.0 | 0.2.0 | breaking |
| `hyperparts` | 0.3.0 | — | first release |
| `hyperpath` | 0.3.0 | 0.2.1 | breaking |
| `hyperdrc` | 0.3.0 | — | first release; blocked through `csgrs` |
| `hypercircuit` | 0.3.0 | 0.2.0 | breaking; blocked through `csgrs` |

`hypervoxel`, `hyperbrep`, `hyperbrep-io` and `hyperspatial` are not part of
this release. Breaking bumps follow `cargo-semver-checks` against the latest
crates.io version; each crate's `CHANGELOG.md` lists the changes.

### Blocker: `hypervoxel` and `voxelis`

crates.io requires every dependency, including optional ones, to be
published. `hypersdf` has an optional `hypervoxel` dependency (its
`hypervoxel-adapter` feature), so `hypersdf` 0.2.0 cannot be published until
`hypervoxel` 0.3.0 is. In turn, `hypervoxel` has an optional dependency on its
vendored `voxelis` 25.5.0 (`voxelis-adapter`), while crates.io has `voxelis`
25.4.0 from its upstream authors. Through `csgrs`'s optional `hypersdf`
dependency, the chain also holds back `csgrs`, `csgrs-ffi`, `hyperdrc` and
`hypercircuit`.

These crates do not share the optional-voxel publication blocker; their other
release checks still apply:
`hyperreal`, `hyperinterval`, `hyperlattice-interval`, `hyperlattice`,
`hyperlimit`, `hypertri`, `hypersolve`, `hyperdynamics`, `hypercurve`, `hypermesh`,
`hyperphysics`, `csgrs-wasm-docs`, `hypergraphics`, `hyperevolution`,
`hyperpack`, `hyperparts` and `hyperpath`.

### Known limitations

The user-facing summary of this release, its accepted trade-offs and the
limitations found by the resource atlases are in
[`RELEASE_NOTES.md`](RELEASE_NOTES.md).

The successive-operations corpus feeds each result into another operation
under `STRICT` and records outcomes, mesh sizes and coordinate growth. Box
chains also check volume against an independent exact oracle. The recorded
costs apply to the named fixtures and revisions. [Successive operations](successive-operations.md)

- **Decidable domain.** `STRICT` decides exact zeros over rationals,
  `sin`/`cos` of rational multiples of pi, and sqrt(2), sqrt(3), sqrt(6),
  within the cyclotomic proof's budgets. Other transcendental or radical
  inputs can end `PredicateUndecided`, a typed outcome. Beyond those budgets
  the bounded ring recognizers decide identities in independent atoms and a
  few built-in relations, among them `sin^2 + cos^2 = 1` for each angle,
  up to degree 12. Booleans of near-coincident rotations composed from two
  such angles, such as binary64 rotations by 13.1 and 17.3 degrees and back,
  can still meet a zero above those bounds
  ([hypermesh future work](../crates/hypermesh/FUTURE_WORK.md#near-coincident-rotations-beyond-the-cyclotomic-domain)). A sweep along a
  general sampled path has exact frames in nested square roots and does not
  compose with a later strict Boolean ([properties.md](../properties.md)
  target 15).
- **Twisted side walls.** For a nonempty result, `curve::extrude_twisted`
  checks for unique nondegenerate faces and oppositely paired geometric edges.
  Vertex links and self-intersections remain unchecked. A thin profile can get
  crossing side walls. For example, the strip `[1, 1 + 2^-20] x [0, 2]` with a 90 degree
  twist in three slices and end scale `(1/2, 2/3)` gives a closed mesh with
  negative signed volume.
- **Opposite revolution loops.** A partial `curve::revolve` turn revolves
  loops on opposite sides of the axis separately, through opposite angular
  ranges. Beyond a half turn, where their mirror images overlap, the result
  is a closed mesh with winding number two there, not an embedded solid. A
  full turn revolves the profile's fold instead and is embedded.
- **Hull rows.** A second strict hull of the same mesh object in one process
  can triangulate coplanar hull faces differently (same set, certified),
  depending on facts cached by the first hull
  ([hypermesh future work](../crates/hypermesh/FUTURE_WORK.md#convex-hulls-of-sampled-spheres)).

## Checks

Run these after the last change, in addition to the
[pre-push verification](../AGENTS.md):

1. `scripts/release-check.sh` packages every released crate and verifies that
   each package builds from its own contents. It then builds a project outside
   the repository that depends on the released versions, resolved only from
   the unpacked packages, and runs:
   - the csgrs user path (`scripts/release-consumer/user_path.rs`) and its
     regression tests. A strict modeling session drills a cube along two axes
     and checks cumulative predicate certainty and exact signed volume. The
     consumer checks geometric edge pairing and one link cycle per rational
     vertex on the modeled surface and the STL and OBJ reimports. It compares
     their coordinates with the source projections and validates each PLY
     corner position, oriented face normal and index. The STL reimport must
     record projected coordinates and missing source history. The OBJ receipt
     certifies the import decisions on the coordinates in the file.
   - every packaged README quick start, extracted from its `quickstart` markers;
     the interval examples check typed scalar rejection, Cartesian composition
     and a certified flow endpoint consumed by a subsequent horizon;
   - C and C++ programs (`scripts/release-consumer/ffi_smoke.c`,
     `bindings_smoke.cpp`) linked against the packaged `csgrs-ffi` static
     library and its shipped header, a Python program through
     `bindings/python`, the Go binding tests in `bindings/go`, and a strict
     `tsc` check of `bindings/js/csgrs.ts`. Node.js runs the compiled
     `tests/ffi/native_counts.ts` and `tests/ffi/native_ownership.ts`
     clients with stand-in loaders to check count validation, argument
     transport, handle disposal and loader replacement. Supply Go and Node.js on
     `PATH`. Without `tsc`, the script runs TypeScript 5.7.3 through `npx`.
     The C, C++ and Python clients drill a centered 4 × 4 through-bore in a
     12-unit cube. They check projected bounds, opposite edge uses and oriented
     patch areas. Each bore wall has area 48 and each perforated cap has area
     128. All three clients also check that the intact cube fails this fixture.

   The consumer also enables Hypercurve's `interval-ranges` feature and runs
   `examples/interval_ranges.rs` copied from its archive. This checks retained
   native source and tangent evidence over four parameter cells, conversion
   to native bounds, and consumption by the native nonoverlap predicate.

   Cargo also runs the seven worked interval examples from the unpacked
   Hyperinterval, Hyperlattice Interval, Hypersolve, Hyperpath and Hyperdynamics
   crates. Each invocation selects the documented features for that example.
   This checks both the target declared in the published manifest and the
   assertions in its shipped source. Cargo builds Hyperinterval's development
   dependencies for example targets. Building their GMP library from source
   on Linux requires a C toolchain, Make and M4. The current-calibration
   example runs in the separate Alumina Firmware workflow. [Worked examples](../INTERVAL_REFACTOR_PROGRESS.md#section-17-worked-interval-examples)

   The check requests each Rust executable by name and runs the path Cargo
   reports for that consumer. A missing required Rust, C or C++ program fails
   the check. Executables left by older releases are ignored.

   Set `CARGO_TARGET_DIR` to choose where to keep reusable release builds.
   Relative paths resolve from the repository root, including when Cargo builds
   an extracted FFI package or the external consumer. The temporary unpacked
   sources and per-example builds are removed when the script exits.

   Before unpacking, it also builds each crate's documentation from the
   workspace with its docs.rs feature settings, per-crate `rustdoc-args` and
   `-D warnings`. Arguments retain their boundaries (including spaces); flags
   cannot leak between crates or be overridden by ambient rustdoc flags. A
   compiled two-crate regression fixture checks these properties on the selected
   compiler. Missing packages and metadata keys that the local helper does not
   implement fail explicitly.

   After unpacking, the script builds the public csgrs library docs
   through the external consumer with its locked dependencies and
   warnings denied. This catches missing archive assets such as the
   embedded landing-page image. The checks run locally. Hosted docs.rs
   targets and toolchains remain separate. Add `--toolchain 1.95.0` to repeat
   everything on the minimum supported compiler. The `release` job of
   `.github/workflows/rust.yml` runs it on stable and on 1.95.0.

   Package verification uses a fresh temporary Cargo home while sharing
   ordinary crates.io caches. Its two-package regression fixture demonstrates
   stale synthetic-registry source after compiler outputs are cleared, then
   requires the changed dependency's new API with the isolated home. This runs
   on the selected compiler; the temporary home is removed when the check exits.
2. `cargo semver-checks check-release -p <crate>` for each crate already on
   crates.io. It needs a release that reads rustdoc JSON v60 or newer
   (0.51.0 or later).
3. `cargo deny --all-features check advisories`. Known: `ttf-parser`
   (`csgrs` `truetype-text`) and `paste` (through `image`) are unmaintained
   with no upgrade; `cgmath` and `smartstring` are development-only.
4. `cargo hack check --locked --each-feature -p <crate>` builds every feature
   of every released crate on its own and with no features.

Until a version is on crates.io, the consumer resolves it from the unpacked
`.crate` files. Those are the files `cargo publish` uploads, but publication
itself, and the crates.io and docs.rs builds, stay unverified until it happens.

## Publishing

Publish in dependency order, waiting for each crate to appear in the index:

1. `hyperreal`, `hyperinterval`, `hyperlattice-interval`, `hyperlattice`,
   `hyperlimit`, `hypertri`, `hypersolve`, `hyperdynamics`,
   `hypercurve`, `hypermesh`, `hyperphysics`, `csgrs-wasm-docs`
2. `hypergraphics`, `hyperevolution`, `hyperpack`, `hyperparts`, `hyperpath`
3. after `hypervoxel` 0.3.0 is on crates.io: `hypersdf`, `csgrs`,
   `csgrs-ffi`, `hyperdrc`, `hypercircuit`

`cargo publish --locked -p <crate>` publishes one crate. Cargo 1.90 and later
can publish several in order with repeated `-p` flags. After each step, check
the crates.io README rendering and the docs.rs build, then tag the release
commit as `<crate>-v<version>`.
