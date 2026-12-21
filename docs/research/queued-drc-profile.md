# Diagnostic profile of the queued DRC failure

On 17 November 2026 the queued HyperDRC image failed the unchanged 120-second
worker-CPU assertion. This diagnostic does not qualify a timing run or clear
either prior failed replay. Source `955593aa9e25727c8e8cfbd0ab1e599d6a09dd53`,
the executable, the complex board fixtures and the frozen queue matched their
recorded hashes at verification.

The debugger collected 66 samples with up to 31 worker stack frames each. The
sampler waited two seconds after each resume before requesting the next
interrupt. The run finished within its 600-second outer limit. The test process
exited 101 after reporting 132.669405418 seconds of worker CPU. The debugger
exited normally. Instrumentation and external work prevent comparing this time
with the two original failed replays as a performance result.

Inclusive sample counts overlap. Native region admission appeared in 31 samples,
profile aggregation in 26, regularization in 31, candidate scheduling in 15,
intersection preparation in 12, fragment classification in nine and rational GCD
work in 16. These counts indicate where the worker spent time. They cannot
establish exclusive CPU shares or predict an optimization's benefit. Raw stacks
and test output remain available, including the failure.

At that revision the DRC check runner already shared copper-layer construction
through a `OnceCell`. Another board cache is not justified by this profile. The
earlier owner benchmark rejected the borrowed quadratic-promotion refactor. It
was slower in 19 of 20 balanced pairs, with median ratio 1.0170898908727681.
Bounded memory growth does not waive that runtime gate. No production
optimization, predicate reordering, scalar-core restructuring or spatial-index
change follows from this diagnostic.

At verification the original quiet watcher had stopped. The workflow parent was
suspended with 36 commands pending. Queue resumption required fresh review. The
diagnostic left the watcher horizon, command budgets and earlier outcomes
intact. This record admits no source or resource accounts and leaves the
interval-refactor goal open.

Local archive commit `fa3894a4d4ded73fb61c389b1781f8a68453a00d` preserves
`docs/evidence/2026-11-17-interval-queued-drc-profile` (12 files, 200,433 bytes)
with SHA-256 `e02a9ed79f7ff2c116f0156bd5b877d461a76831944f1d86d262f158fafba85a`.
It includes the sampler, raw debugger stream, all samples, source/fixture/image
hashes and independent verification. The archive records the executable's digest
in `qualification/source.json` and omits the executable itself. Its recorded
local path was absent on 21 December 2026. The diagnostic checked fixture
equality during and after sampling, without a fresh pre-run snapshot.
