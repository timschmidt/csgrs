# Interface compiler and display repair

On 16 November 2026, Alumina Interface retained commit
`5b532c803af86dd9e3d7a66f3651163fd2f7c68b`. It contains the five Rust files from
the qualified change and a separate update to `docs/INTERVAL-MIGRATION.md`. The
coordinated release qualification exposed fixed-size byte-iterator lints, test
assertion lints and overflowing display midpoint formulas in Alumina Interface.
The repair preserved machine bytes, validation order, failures and original test
assertions. An independent regression checked the exact bits of display wire
bends at coordinates of positive and negative 2^127. Both remained finite.
Owners and pre-change failures are recorded in the archived admission notes
(P6/P28/P29/P31–P33/P36/P37).

Stable and Rust 1.95 workspace tests, strict native/WASM Clippy, formatting,
source policy, 109 release UI tests, native/WASM release builds, WASM validation
and compressed-file checks passed. Both canonical fixture modes produced
byte-identical output. Valid and invalid CLI outcomes matched expectations.
Complete trace comparisons for three affected core workloads agreed. Display
arithmetic and byte views add no scalar-policy dispatch. Original compiler
failures, the rejected slice-view alternative, and initial size-cap failures
remain archived.

The nine-workload campaign completed all 2,496 measured invocations. Stable
packaging used about 1.25% less CPU time. The other paired 95% CPU intervals
included no change. Peak process RSS was unchanged in every matched case.
Production allocation sites and capacities were unchanged on source review.
Native unwind frame summaries matched in all three shipped ELF artifacts. RSS
includes inherited pre-exec memory. These measurements cannot establish
allocation counts, a general peak-stack bound, or performance on arbitrary
inputs.

| Final artifact | File change | Complete emitted-code change |
| --- | ---: | ---: |
| Desktop | +64 B | +64 B |
| Shared library | 0 B (identical) | 0 B |
| Fixture CLI | −16 B | −16 B |
| Raw WASM | +18 B | +18 B |
| Delivered WASM | +17 B | +17 B |
| Gzip | +26 B | — |
| Brotli | −326 B | — |
| UI release test | +2,624 B | +2,480 B |

Both `interface-ui-final-comparison/report.json` and
`interface-core-budget/comparison.json` recorded failed RELRO padding caps. The
supplemental revisions capped the NOBITS alignment section at 4,095 bytes and
left other limits unchanged. The revised reviews in
`interface-ui-revised-size-review.json` and
`interface-core-budget/revised-size-review.json` passed all per-artifact and
section limits in the [cumulative ledger](interval-size-accounts.json). The
Brotli asset left 688,115 bytes beneath its 4 MiB delivery ceiling, exceeding
the 512 KiB minimum. No firmware image or flash partition is affected.

The Rust 1.95 core test compared actual fixed, previous and candidate sources in
one layout. Fixed-to-candidate file/text changes were +352/+176 bytes.
Incremental changes were −48/−48 bytes. Earlier accepted +432/+224 byte charges
remain intact in their original account. Supplemental measurements do not reset
the fixed program baseline or recover previously consumed allowance. At
admission, eight new accounts brought the total to 54. Earlier accounts kept
their accepted charges.

Local csgrs-evidence commit `5bd4de422762a168989711a4e9772ff3fa5b182e` preserves
`docs/evidence/2026-11-16-interval-interface-compiler-display` (608 files,
857,548,059 bytes) with SHA-256
`7f94dd7541f665d233bb8d41494e2a278d38fe3531c79dcebb5a5728c1583395`. It preserves
linked artifacts, build configurations, raw samples, original failures and
source snapshot `0db15b4a749692cac610496ec4f1c1f8bdd73ee0`. At this Stage 92
snapshot, the other validation lanes and all fifteen phases remained open. This
record gives no credit for a full release, push or publication.
