# Release notes (draft): coordinated interval release

Draft of 28 November 2026 for the release in [`RELEASE.md`](RELEASE.md).
Nothing has been published. Versions, the publication order and the open
blocker are in [`RELEASE.md`](RELEASE.md#current-release). Each crate's
`CHANGELOG.md` lists its changes in full. This page is the summary for users.

## Highlights

- **First releases of the interval stack:**
  - `hyperinterval`: dyadic, rational, fixed-point, integer, float-enclosure
    and real-ball intervals with checked operations;
  - `hyperlattice-interval`: interval vectors and matrices;
  - `hyperdynamics`: certified ODE flows.

  They follow the
  [interval refactor plan](INTERVAL_REFACTOR_PLAN.md). Phases 0–12 are
  implemented and locally qualified. Their remaining evidence is listed per
  phase in the status table of
  [`INTERVAL_REFACTOR_PROGRESS.md`](../INTERVAL_REFACTOR_PROGRESS.md#phase-status):
  hosted OS jobs, firmware and hardware-in-the-loop cycles, and coverage and
  consumer gates. Phase 13 is continuing work.
- **Faster certified dynamics:**
  - trajectory and step coefficients come from Taylor-mode recurrences
    instead of generated derivative formulas;
  - QR frame proposals back off;
  - affine-noise evolution chooses its endpoint remainder adaptively. Long
    horizons are 2–3.5× faster from narrow initial boxes.
- **Exact geometry:**
  - strict straight-skeleton construction completes the convex and concave
    regression footprints with several distinct edge-length radicals. The
    wider building and parcel survey is still open;
  - torus cells are certified inside and outside with exact ranges;
  - small rational pools restrict which results their caches retain. A
    protected value can still retain a chain of small successors.
- **Audit tooling:** every crate has performance, memory, stack and
  result-shape atlases ([`scripts/perf-atlas`](../scripts/perf-atlas/README.md)).

## Upgrading

Most crates have breaking changes (see the table in
[`RELEASE.md`](RELEASE.md#current-release)). Behaviour changes that keep the
API but can change results are in [`MIGRATIONS.md`](MIGRATIONS.md). The ones
most likely to affect users:

- **Hyperdynamics defaults:**
  - `FlowTaylorCoefficients::Recurrence`;
  - `QrProposalPolicy::Backoff { maximum_interval: 16 }`;
  - `TaylorRemainder::Adaptive` for affine-noise evolution.

  Each entry in [`MIGRATIONS.md`](MIGRATIONS.md) names the setting that
  reproduces earlier outputs.
- **Exact work-budget receipts** and **Hypersolve domain certainty** change
  error and receipt types.
- **Struct literals** of `FlowNoiseRequest` and `FlowNoiseEvolutionOptions`
  must name the new `remainder` field.

## Accepted trade-offs

Each is measured in the
[feature trade-off ledger](research/feature-tradeoffs.md), which also records
when to reconsider it.

| Change | Gain | Cost |
| --- | --- | --- |
| Adaptive Taylor order continuation | higher orders only where they pay | — |
| Exact work-budget receipts | exact, comparable resource accounting | changed receipt types |
| Correlated flow rounding and relative noise-column cutoff | bounded coefficient growth on long horizons | slightly wider enclosures |
| Interval Taylor-mode remainder recurrences | no derivative-formula swell | — |
| Exact Taylor coefficients from recurrences | order-8 model builds 165 ms → 0.32 ms | — |
| Taylor-mode ODE step coefficients (default) | 11–37% faster steps | widths equal to 2.3e-11 relative |
| QR frame proposal backoff (default) | 1.0–5.1× faster QR evolution | 4% wider in one sheared case |
| Adaptive endpoint remainder (default) | 2.5–3.5× faster from narrow boxes | widths +0.1–1.4% there; identical from wide boxes at 4% extra cost |
| Exact torus cell ranges | inside and outside cells certified | classification of a whole grid 1.0–1.2× |
| Restricted strong links from protected rationals | A 1,024-step spring previously retained 3.8 MB per run. Two runs added 2.4 KB and 1.9 KB respectively, with no further growth observed. | Two extra rational temporaries on the warm degree-257 Bézier fixture |

## Known limitations

The limits recorded in [`RELEASE.md`](RELEASE.md#known-limitations) still
apply. They cover:
- the decidable domain under `STRICT`;
- twisted side walls;
- opposite revolution loops;
- hull rows.

The resource atlases of 27 November
(csgrs-evidence `docs/evidence/2026-11-27-resource-atlas-coverage`) add the
following. Each is ranked and tracked in
[`INTERVAL_REFACTOR_PROGRESS.md`](../INTERVAL_REFACTOR_PROGRESS.md#2026-11-27-atlases-for-every-crate-and-the-first-findings),
and the straight-skeleton items in
[`STRAIGHT_SKELETON_PLAN.md`](../crates/hypercurve/STRAIGHT_SKELETON_PLAN.md).

**Capability and resource limits observed in the atlas.**
- Hyperpath trace clearance decides only axis-aligned pairs. Diagonal traces
  return `Unknown`.
- Hypercircuit:
  - `solve_exact` refuses conductances with square roots;
  - two-stage MOSFET cascades fail DC solution;
  - KiCad schematic round trips fail on mesh netlists of eight or more nodes.
- Hyperbrep:
  - the archive decoder's default limits reject a 1,024-face archive its own
    encoder wrote;
  - the advanced STEP writer refuses revolution surfaces.
- Hypersdf: `Sdf::new` and point queries recurse once per CSG level, about
  1.4–4.7 KiB of stack each, so trees deeper than about 4,000 levels overflow
  an 8 MiB stack.
- Straight skeletons:
  - symmetric polygons with exactly tied event times can end
    `UncertainEventOrdering` under `STRICT`;
  - polygons with holes and weighted skeletons have no API yet.
- csgrs: `gyroid_solid` returns an empty mesh at 16³ while 8³ does not. This
  is under investigation.

**Costs measured on the atlas fixtures.**
- csgrs primitives store exact trigonometric coordinates. A plate with one
  16-segment cylinder hole costs about 1,000× one with a square pocket.
- Hyperbrep union and difference cost 100–300× intersection, and extrusion
  is quadratic in profile vertices.
- Hyperdrc:
  - a rule violation costs about 1,000× a pass;
  - `annular_ring` is O(n²);
  - `paste_aperture_spacing` has no bounding-box prefilter.
- Hypervoxel voxelization visits every cell, with no octree pruning.
- Exact rational simulation state grows each step. Hyperphysics springs grow
  about 30 bits per step; stiff Hypercircuit transients pass 2,000 bits
  within 32 steps.
- Long-horizon certified dynamics remains about 360× slower than CAPD on the
  validated-dynamics oscillator. It is about 12× slower on the short cases
  ([comparison](../scripts/validated-dynamics/README.md)).

## Before publishing

These are the owner's steps, from [`RELEASE.md`](RELEASE.md#publishing):

1. Run the package and consumer checks on the release revision. The
   `release` workflow selects stable and 1.95.0. [Release check](../scripts/release-check.sh)
   - The 21 packages reproduce byte-for-byte across clean checkouts on Rust
     1.95 and 1.99, and the progress log's Phase 14 row records all 34
     required checks passing on both.
   - The 27 November workspace check built documentation with the configured
     crate features and `-D warnings`. Hosted docs.rs builds follow publication.
2. Run `cargo semver-checks`, `cargo deny` and `cargo hack` as listed there.
3. Run the representative application and hardware-in-the-loop tests, including the
   Alumina Firmware current-calibration example.
4. Publish in the documented order.
   - `hypersdf`, `csgrs`, `csgrs-ffi`, `hyperdrc` and `hypercircuit` wait for
     `hypervoxel` 0.3.0, whose `voxelis` dependency differs from crates.io.
