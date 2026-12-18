# hyperdrc Proptest Regressions

This folder stores persisted regression seeds for `hyperdrc` property tests.
Proptest uses each seed to generate an input with the current strategy.
The minimized example after `# shrinks to` is a comment. Keep a deterministic
test for that example, especially when a generator changes.

## Contents

- [Excellon](excellon.txt) has a multibyte character between the X and Y
  markers. [The coordinate regression](../src/excellon.rs) checks the
  invalid record, the loss of the previous position and recovery at the
  next complete hit.
- [IPC-D-356](ipc356.txt) has the net names `XY` and `/`. The loose-record
  generator now excludes slashes. [The net token regression](../src/ipc356/regressions.rs)
  checks both names and their zero-valued coordinates and diameter.

Run both parser suites from the repository root with
`cargo test -p hyperdrc --lib -- excellon:: ipc356::`.

## Maintenance

Do not hand-edit these files unless you are intentionally pruning or
investigating a stale regression seed. When a property fails, Proptest may append
a seed and the reduced input to these files. Review those updates
like source changes because they represent permanent parser coverage.

Return to the [repository README](../README.md).
