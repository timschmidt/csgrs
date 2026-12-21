# Path dynamics: current admission and retirement of pending prototypes

The Phase 11 extraction remains an outstanding implementation requirement.
The unaccepted production migration has been removed from active CSGRS and
Interface worktrees under the owner's explicit authorization to manage,
commit or discard pending changes. Its complete source remains recoverable.
The size exception does not waive the reproduced runtime failures.

## Reproduction and alternative

The 16 November 2026 comparison used `e835617c530fd4f5009d4e6c5bc7af9666b0ecf7`.
The exact 41-path pending extraction and eight-path Interface patch were saved
and verified before changes. Rust 1.95, the repository's locked bench profile,
and the same absolute source path reproduce both original owner executables
byte-for-byte against the earlier layout review. Later solver additions do not
change these artifacts. No unchanged timing or cache-model campaign was repeated.

The shared-error-only alternative was previously stopped on size before matched
runtime qualification. It aliases the dynamics error under the compatibility
name and removes sixteen identity conversions, avoiding report-copy work. This
review applies that exact archived patch, with no inline/outline hints or changes
to arithmetic, predicates, policies, fixtures or workload bodies. Its executable
also reproduces the earlier artifact exactly. All 614 owner tests and
doctests passed at that revision, including fresh-process full reports and
dispatch counts under both policies.

| Final owner artifact | File bytes | `.text` bytes | Defined function-range union |
| --- | ---: | ---: | ---: |
| Baseline | 13,312,600 | 8,118,103 | 8,044,187 |
| Original extraction | 13,304,584 | 8,110,279 | 8,036,358 |
| Shared error | 13,316,848 | 8,117,175 | 8,043,152 |

Function ranges merge aliases/overlaps; six unsized symbols remain disclosed.
These are complete owner-artifact measurements, not a universal downstream cost
bound. Data and BSS sizes are unchanged. The shared-error variant adds 4,248 file
bytes while reducing text and the defined function union.

Before measuring runtime, this review proposed a scoped benchmark-file allowance
of 8,192 bytes AND 0.1%, both incremental and cumulative against the existing fixed
program baseline. This permits two pages rather than one increment while reducing
the default cumulative allowance and percentages. All other artifact and code
caps remain unchanged. **That proposal is not adopted or consumed.** Its purpose
was to qualify an evidence-backed boundary change, not excuse a timing failure.
The existing cumulative account is preserved.

## New matched runtime evidence

Two blocks use ABBA and BAAB order, CPU 0 affinity, ASLR disabled, one executable
path and working directory, a busy warmup, then one-second Criterion warmup,
two-second measurement and 30 samples. No build, test or profile ran during these
measurements. Six cases were selected from the previously published failures
before obtaining current results. There are 48 case runs, 1,440 samples and
45,034,785 measured completed callbacks. This is not the full 194-case campaign.

Ratios below are shared-error mean divided by baseline mean. Adverse separation
requires both candidate lower confidence bounds above both baseline upper bounds
within the block. It is a screening rule, not a family-wise confidence claim or
an allowed regression tolerance.

| Case | ABBA ratio | BAAB ratio | Adverse separation in both |
| --- | ---: | ---: | --- |
| Axis-aligned offset | 0.98278 | 0.98024 | no |
| Quadratic hodograph | 1.00799 | 1.00781 | no; first block only |
| Rectangular-pad clearance | 1.01567 | 1.01366 | yes |
| Additive-bead schedule | 0.99167 | 0.99330 | no |
| 256-record parser | 1.02558 | 1.02810 | yes |
| Exact trace import | 1.02476 | 1.02776 | yes |

The three confirmed failures reject the variant independently of file size.
Favorable cases and the hodograph nonconfirmation remain in the raw record.
No unique hardware cause is established; no arbitrary layout retry or unrelated
parser/mathematical optimization follows. Broader timing, downstream native/WASM,
whole-call stack and complete retention accounting are not claimed for the
rejected candidate.

## Recoverable snapshots and restoration

The campaign used `refs/interval-unaccepted/path-dynamics-20261116` in both repositories.

- CSGRS snapshot `f8dd6e1b251e9377f4010268f1ab00824df77a58` contains all 41 pending paths.
- Interface snapshot `3efb35a56278202270d873fbaa56c7995d8d8807` contains all eight pending paths.

These are explicitly unaccepted snapshots outside active release history.
The archive record below contains `pending-extraction.patch`,
`pending-interface.patch` and `combined-rejected.patch` for recovery even
when a local checkout lacks the snapshot refs. The archive retains the hard
cases and failed measurements.
The independent Interface canonical-digest assertion is separated for its own
qualification; it does not require adopting the production migration.

After restoration, all 599 Hyperpath/Hyperdynamics tests and doctests pass across
25 suites, with no failures or ignored cases. Strict all-feature/all-target
Clippy and workspace formatting pass. The full plan remains active: archiving an
unaccepted extraction does not satisfy its domain-neutral ownership requirement.
No push, publication, full release, browser, HIL or firmware-fit claim is made.


## Independently retained canonical witness

Interface commit `32a59de0d69436427e5b97297c4929fd908bf326` retains only the existing diagonal G1 profile test's
additional 41,795-byte canonical transcript assertion and its original digest
`df893df83e90e6b53452e18586ffcaa2524a021631a395d4a6523be16263669c`.
All prior independent semantic assertions remain. This test does not adopt any
production extraction or replace geometry correctness with a checksum.

All 201 core tests/doctests and 199 configured-release tests pass, as do strict
core Clippy and workspace formatting. Fixed CSGRS c9f1f9ac/current e835617 with
Interface f5341f3 and firmware 2d68e82 yield byte-identical baseline executables.
The candidate final file grows 12,912,864 -> 12,913,296 bytes (+432, 0.00335%);
complete .text grows 9,562,322 -> 9,562,546 bytes (+224, 0.00234%). Both absolute
and percentage caps pass. The stricter code cap applies to all final .text;
there is no named-symbol claim for this stripped artifact. A symbol-preserving
companion changed generated code and is excluded from acceptance measurements.

The new test account leaves 15,952 bytes of cumulative file allowance and 3,872
bytes of cumulative complete-text allowance, subject also to their remaining
percentage caps. All 43 earlier artifact accounts and the fixed program baseline
remain unchanged. No cross-target savings offset this cost.

Raw evidence: `docs/evidence/2026-11-16-interval-path-dynamics-current-admission` in archive commit
`37faadd605bb8742d6feb6e5df543df081d343ad`; registered in
[`docs/evidence-archive.tsv`](../evidence-archive.tsv).

## Lookahead replay and whole-call stack reassessment

On 18 November the 41-file extraction at `f8dd6e1b2` applied cleanly to
`7c3cd54d6`. Both builds passed the new public oracle for forward limits,
final schedules, reversed routes and edited feeds. All 26,406 ordered
certificate rows matched byte-for-byte, including proof sources and
violation signs. The rebased candidate passed 450 all-target/all-feature
Hyperpath tests. Its compatibility entry points emit deprecation warnings.

The native resource probe covers complete two- and six-line calls under
`STRICT` and `APPROXIMATE_512`. Each call constructs the inputs, plans the
schedule, replays it, verifies rejection of an edited feed, and drops its
inputs and outputs. Two stack sentinel patterns and three fresh processes
for each cold and warm case gave 144 processes across the fixed program
baseline, preceding revision and candidate. All used the same release
toolchain, registry versions, physical source path and 2 MiB pthread stack.
The predeclared incremental and cumulative stack limits were 128 bytes and
1% of the respective prior and fixed baselines. Both limits apply.

| Whole-call measurement | Fixed program | Preceding | Extraction |
| --- | ---: | ---: | ---: |
| Stack bytes in each of eight workload groups | 12,232 | 12,232 | 12,552 |
| Peak requested heap, two spans cold / warm, bytes | 27,855 / 20,567 | 27,855 / 20,567 | 27,855 / 20,567 |
| Peak requested heap, six spans cold / warm, bytes | 69,490 / 55,394 | 69,490 / 55,394 | 69,490 / 55,394 |

The extraction adds 320 stack bytes (2.62%) in every group, with 2,074,424
bytes of thread headroom. Requested and allocator-usable peaks, counts,
traffic and post-drop live bytes match across revisions. The cold two-span
run retains 7,776 requested bytes after drop. The warm two-span run retains
632. The corresponding six-span values are 13,968 and 1,632. Group-specific
RSS ranges and all five heap snapshots are archived with the observer.

The public example client shrinks by 3,032 bytes on native and 506 bytes on
WASM with the extraction. Its native exception table grows by 1,776 bytes.
Both native clients and two fresh WASM instances per image executed the
expected planning and rejection checks. A preliminary build changed numeric
dependency versions. The reported comparison pins every registry checksum.
The stack results keep the extraction outside the bounded exception. Timing,
Interface, and firmware qualification of this rebase remain open.
[Commands and per-workload measurements](../evidence-archive.tsv)

## Replaying the specialized solver on WASI Preview 1

The November run used Node.js 24.22.3 and the `wasm32-wasip1` target.
From the workspace root, these commands run the original proof assertions,
compare the native and guest test inventories, and compare the output of the
shipped stopping-bound example. Choose a new output directory for each run.
It holds the seed, case names, individual suite logs and example transcript.

```sh
rustup target add --toolchain 1.95.0 wasm32-wasip1
python3 crates/hyperinterval/conformance/wasi-path.py --toolchain 1.95.0 --output target/path-wasi
```

In November, all 446 cases passed on both targets with Rust 1.95 and 1.99.
On 21 December 2026 the same harness ran 645 cases on each target with Rust
1.95.0 and Node.js 24.22.2, including the new checks for missing motion
evidence. The example produced identical output on both targets. It certified
a join feed of 2 and rejected 4 on replay. These runs exercise Hyperpath.
The proposed extraction still exceeds its measured native stack allowance.
