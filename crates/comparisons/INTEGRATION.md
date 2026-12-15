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
together with a copy of the verification scripts. Run
`scripts/verify-import.py` and `scripts/consolidate-audits.py` from
`crates/comparisons` in a checkout of that repository. The script self-tests
run here. The archived corpus's scripts, absolute paths,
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
outputs for the current import: 78 passing native tests, 19 existing ignored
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
python3 scripts/verify-import.py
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

The archive contains five LFS payloads. Fetch those payloads when checking out
the evidence repository; `verify-import.py` rejects a pointer in place of its
full content.
Git retains executable bits but does not retain owner/group permission bits.
The legacy migration verifier's `--git-modes` option checks that portable
contract without relaxing content hashes.
After staging, `python3 scripts/verify-import.py --staged` additionally checks
every imported index blob and mode, including the canonical LFS pointers, so
line-ending or filter transformations cannot silently alter the stored archive.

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

The current IDs below use the prefix `geometry3.triangle_`. Only D varies.
Each path now checks the indicated answer during measurement. This changes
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

The new fixtures exercise ordinary contacts. They do not resolve the external
oracle's beyond-edge containment or disjoint-intersection errors. Keep the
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
