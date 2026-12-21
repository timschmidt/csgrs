# Failed-constraint diagnostic ownership

## Current diagnostic queries

[Hypersolve diagnostics](../../crates/hypersolve/src/failed_constraints.rs)
keep the source row and its certification receipt. A certified zero at a
point or on a residual ball can trigger a redundancy check for an affine
equality or soft constraint. An approximate ball decision stays unresolved.
The [residual tests](../../crates/hypersolve/tests/residual_certainty.rs)
cover both cases, including the ranks after removal.

The generic and [sketch](../../crates/hypersolve/src/sketch_failed_constraints.rs)
reports expose mutable rows and counts. A blocking query looks for a
current blocking status. A redundancy-only answer also requires a nonempty
list and consistent category counts. Removal queries inspect the retained
clearing probes. Pairs require distinct source indices. Sets must be
nonempty, within the current bound and in the increasing source order
produced by the search. A minimal search must retain a clearing set of
the reported size. It discards smaller unsuccessful trials on success.

These queries can scan all retained rows or probes. They neither rerun
the solver nor authenticate edited evidence. A clearing removal can leave
zero active constraints. See the
[public regression tests](../../crates/hypersolve/tests/failed_constraint_evidence.rs).
Recompute the reports after changing the problem or candidate bindings.

## Historical ownership review

At `21aa18c88`, all 826 lines and 33 declarations in
`crates/hypersolve/src/failed_constraints.rs` were reviewed. The module had no
inventory rows. The review mapped all 33 and preserved the previous 1,611
rows. The table describes that historical revision and its partial inventory.

Hypersolve owns these category-5 reports, certificates and provenance under
plan section 7.1 and P6/P8/P9/P19/P20. There is no independent interval endpoint
carrier or generic interval arithmetic to extract. The module consumes exact
point-valued residual certification and affine-rank evidence; it retains source
constraint identities, diagnostic distinctions and the contributing reports.

| Role | Contract retained in Hypersolve |
| --- | --- |
| Status and summary queries | Separate contradiction, candidate violation, redundancy, lossy proposal, domain failure and unresolved evidence. Only redundancy is nonblocking. |
| Existing-report consumer | Compute affine rank, classify failure rows, then consider rank redundancy only for `CertifiedZero` rows; sort by source index. |
| Redundancy probe | Require an active affine equality/soft row, clone the problem, deactivate that source row and compare certified rank reports. |
| Single/pair removal | Replay diagnostics after each deterministic source-row removal; keep whether current blocking rows remain. |
| Bounded set removal | Enumerate increasing-index combinations through the requested cardinality, capped by the blocking-row count. Zero cardinality still produces the original diagnostics. |
| Minimal removal | Search cardinalities in order; retain the first clearing cardinality's probes, or all attempted probes if none clears within the bound. |

Clearing the current candidate's blocking diagnostics is not a global
satisfiability proof or a globally minimal unsatisfiable core. Removal searches
rerun scalar certification from the problem/context with explicit precision
inputs; they do not consume an existing residual-ball report. The supplied-report
entry point does consume such reports, which is where the separately reproduced
approximate-certainty defect matters.

The isolated residual-certainty repair changes only that failure-classification
guard in this module. The lossy-proposal arm remains before the broader unknown
check, preserving its distinct diagnostic status. Original predicate/rank order
is unchanged. See the [certainty review](residual-certification-ownership-review.md)
for the failing public witnesses, candidate qualification and open admission
gates. This inventory change does not adopt the repair.

Reports allocate vectors and cloned names/evidence. Searches clone and reanalyze
problems, enumerate combinations and retain probe lists. Cardinality and scalar
precision bounds are not total-work, allocation, retained-memory, stack or
cancellation budgets. Minimal search can retain lower-cardinality probes while
constructing the next set. No new resource bound is inferred from this audit.
There is no serde derive or exact replay codec here; public report fields are
not independently validated replay proof.

Public reexports, the sketch diagnostic adapter, six maintained smoke tests,
the generated residual-property cases, and certification/dispatch/retained-fuzz
benchmarks are mapped. Prior isolated-candidate owner logs retain their passing
results; this review does not rerun those tests or infer a new timing result.
The native/WASM direct-diagnostic consumer pilot is additional finite evidence,
not qualification of every removal search on every target.

Declaration coverage, source hashes, unchanged unrelated inventory rows and
accepted ledgers, spelling, whitespace, archive identity and repository-budget
checks qualified that documentation change. It left production source, public
APIs, predicate order and resource accounts unchanged. All plan phases
remained open at that stage.

## Historical native and WebAssembly report consumers

The residual-certainty consumer campaign completed fourteen final artifacts
and 16,096 checks across fixed `c9f1f9ac`, current `4192d8c726` and candidate
`aad7409a59`. The fixture and operation/validation sources are copied unchanged
from the earlier resource campaign. All 113 cases and 196 policy configurations
are exercised with reused/rebuilt inputs, cold/eight-call warmup and
absent/passive/active tracing. Added corrected outcomes run only on the candidate;
an incorrect baseline certificate is not treated as completed functionality.

There are 13,744 full report/trace comparisons, including native/WASM equality
and equality across revisions on unchanged contracts. Candidate-only corrected
cases are compared across their candidate artifacts. Traces are nonempty in
5,792 active rows; empty cases remain in the corpus. Independent fixture
assertions validate reports and source identities before producing output.
This is full textual comparison of constructed reports, not an exact replay
codec or a general proof of cross-platform equivalence.

| Final consumer | Candidate file bytes | Cumulative positive file/code charge |
| --- | ---: | ---: |
| Native, tracing absent | 2,749,040 | 0 |
| Native, tracing compiled | 2,905,864 | 0 |
| WASM, tracing absent | 1,727,867 | 310 bytes |
| WASM, tracing compiled | 1,885,704 | 310 bytes |

All original prospective image caps and reserves pass, preserving separate
fixed/current/candidate accounts. Native allocated-section, executable and
named-code accounts have no positive charge. WASM file and code-section growth
both retain their 310-byte charges. These are measured fixture images, not new
accepted accounts for a shared application binary.

WASM modules have zero imports. The largest observed linear-memory size is
1,441,792 bytes after report materialization and explicit output-buffer cleanup,
within the declared 256 MiB capacity/64 MiB reserve. Linear-memory pages do not
measure live allocator payload or imply pages return to the host. Native memory
cap failures from the earlier campaign remain open.

Strict Clippy passed for both feature sets on both targets. Formatting passed.
The isolated worktree returned to the candidate branch. The quiet queue and
its watcher resumed after the build hold. These builds and controls ran under
load. The campaign did not qualify runtime or admit source or resource accounts.
Later records cover the [combined repairs](solver-five-repair-composition.md),
[extracted packages](solver-five-repair-portable-and-packaged.md) and
[cancellation behavior](cancellation-finish-borrow.md#current-publication-behavior).

Frozen evidence: `docs/evidence/2026-11-17-interval-failed-constraint-ownership`, local commit
`3c96ebcb416878a0696f36f4f451d43ac44354f6`; 139 files / 55,660,343 bytes, SHA-256
`ef3852c2547fec0b9019c3f552951d36f88d9819ff6b8244ee49eea74e7b8568`. All prior archive paths and manifest rows are
preserved. The ownership review was frozen separately from the subsequent
residual admission work. No push was part of this qualification.
