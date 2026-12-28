# Easyduino fixtures

These fixtures pin the six board projects present in the Easyduino repository
at commit `53b14b66d64f25c55f88971c1c1b51656126bd30` (2026-06-28).
The three boards described by the upstream README as 2026 development work are
not repository board projects at that commit and are therefore not fabricated
into placeholder fixtures.

`upstream/` contains the unmodified KiCad PCB and project files. The source is
licensed under CERN-OHL-P-2.0; the upstream license is retained as
`UPSTREAM_LICENSE.txt`. `native/` contains versioned HyperCircuit semantic
documents with the entire supported editable import: nets, generic footprint
models, pads, placements, exact stackup dimensions, routes, vias, zones, and
native net-class policy. Every unsupported or assumed import fact remains in the
runtime `KiCadImportReport`; the integration tests require exact semantic parity
between a fresh import and each native document.

To regenerate native documents in a separate directory and run the
materialization and HyperDRC smoke checks, pass an output directory:

```text
cargo run -p hypercircuit --example easyduino_fixture_generator --features "drc interchange" -- /tmp/easyduino-generated
```

Omitting the directory writes to the tracked `native/` fixtures. The manifest
pins the checked-in bytes with `native_sha256`. Where the current writer emits
the shared `Sqrt2` constant for a historical square-root-of-two expression,
`regenerated_sha256` pins the fresh output separately. The integration test
checks both byte digests and compares the decoded board with the fresh import.

The footprint coordinate correction after `84da2ed4a` converts signed
file angles and rear local offsets. Reusable pattern and model counts
can fall when two orientations now yield the same local data. The
manifest counts pads across distinct retained definitions. The six
boards still place 1,227 pads in all. Routine tests check selected
board-space anchors against exact millimeter values derived from the
source coordinates, including every conductor of two through pads.
The Nano and Uno exterior contours also move with their footprints.
Regenerate both DRC snapshots when reviewing changes to placement.

The 2026-12-15 rear copper correction changed only the local layer ID
from 3 to 0 for Nano J2 pads 1–6 and RP2040 TP5, TP6 and TP7 pad 1.
Each upstream footprint and land selects `B.Cu`. The materialization test
checks that each pad produces exactly one land on physical conductor 3.
The fast snapshots lost one front-layer clearance finding on Nano and
14 on RP2040. All other findings retain their order and identity.
Revision `49b851102` preserves the earlier files and digests.

The routine tests omit authored zones only while materializing. KiCad's cached
filled polygons are derived output, while the editable zone boundary/policy is
retained and parity-tested separately. The full slow path—including authored
zone re-pouring, boolean-unioned CAM layer images, fabrication, CAM audit, and
assembly audit—is intentionally retained as an explicit benchmark. It reports
typed exact-geometry termination per board and continues, so newly solvable
boards become visible without discarding evidence for boards that still reach
an exact blocker:

```text
cargo bench -p hypercircuit --bench easyduino_full_pipeline --features "drc interchange"
```

Set `EASYDUINO_BOARD` to a manifest slug to run a single board.
`EASYDUINO_STAGE` defaults to `release`. Use `materialize` to inspect layer
aggregates, `profile` to time individual stages and DRC checks, or `cam` to
time the fabrication, CAM and assembly path after materialization. In
`profile`, leave `EASYDUINO_CHECK` unset for the default registry, give one
registered check slug, or use `none` to measure the other stages without DRC.
Invalid selections fail before board processing.

The fast runs deliberately disable layer aggregation. All six boards
have mask openings on both faces and front paste apertures. The
2026-12-15 native handoff correction changes four mask checks and
paste overhang from passed to uncertain on each board. The reasons
name the first unavailable face. All 862 findings and all 228 handoff
omissions retain their identities and order. Keep the ordinary release
snapshots separate because those runs request aggregate images.

The routine registry test checks that both snapshots cover the same
ordered check versions, tool and policy. It also compares the sum of
the ordinary per-check counts with the number of reported findings.
Only a full run exercises zone pouring and the manufacturing audits.

The 2026-12-15 refresh covers all six boards at check version 22.
The previous snapshot used version 1. Comparing full runs on both sides
of the rear copper change isolated the same 15 clearance findings as
in the fast run. RP2040 also lost an uncertain front-mask projection
when the three lands moved to the rear. The other four boards matched
the pre-change run byte for byte. Every board retains release blockers.

On 2026-12-20 HyperDRC advanced to check version 23 for exact
straight-track bodies in KiCad imports. The EasyDuino runs use native
HyperCircuit boards. Only the 160 check versions per board in each
plan changed. All six boards still have release blockers.

The 2026-12-27 check version 24 update changes the same 160 fields
per board and plan for KiCad track range and sampled graphics.
The native inputs and recorded finding counts are unchanged.

Check version 26 covers rounded profile and density window areas
and checked storage for copper comparisons. The 2026-12-28 change
updates 160 version fields per board in each plan. The fast reports
were checked by running the fixtures. The ordinary snapshot retains
the earlier run's results.

Check version 25 covers sampled stroke widths and checked report buffers.
The 2026-12-27 update changes only the 160 version fields per board
in each plan. The ordinary snapshot retains the earlier run's results.

Built-in capability profile revision 2 names the default registration
check. The update changes the profile revision and its 161 digest
occurrences per board in each plan. The six regenerated fast reports
also contain 862 finding identities bound to the revised policy.
The ordered checks, physical limits, finding counts and round-trip
results are unchanged.

An unfiltered full-pipeline run compares ordinary `release_report` coverage,
finding counts, typed blockers, and independent round-trip dispositions against
`ordinary-release.json`. Regenerate it only after reviewing an intentional
release-policy or geometry change:

```text
UPDATE_HYPERCIRCUIT_EASYDUINO_RELEASE_SNAPSHOT=1 \
  cargo bench -p hypercircuit --bench easyduino_full_pipeline --features "drc interchange"
```

`manifest.toml` is the completeness ledger. It pins source and native hashes
plus semantic counts so deleting, replacing, or partially importing a board
fails deterministically. `fast-drc/` stores geometry-free, reviewable snapshots
of all 160 shared-runner dispositions and every durable finding identity for
each board. The HyperDRC evidence v2 refresh changes only the 862
`evidence_id` values across six boards. The 517 distinct keys still
form the same occurrence groups. Check implementation version 26
and the ordinary release snapshot are unchanged.

Regenerate the fast snapshots intentionally with

```text
UPDATE_HYPERCIRCUIT_EASYDUINO_SNAPSHOTS=1 \
  cargo test -p hypercircuit --features "drc interchange" --test easyduino
```
