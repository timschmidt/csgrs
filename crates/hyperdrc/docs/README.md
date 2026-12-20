# hyperdrc Docs

This folder contains project-level documentation and visual assets for
`hyperdrc`.

## Documentation Choices

The root README explains the current product shape and how to run it. This
folder holds longer material that would make the root README harder to use:
roadmap context, design-readiness rationale, test coverage expectations, and
assets. When a feature changes project scope, update the root README; when it
changes implementation coverage or future work, update the documents here.

## Contents

- [`design-readiness-plan.md`](design-readiness-plan.md) is the long-form
  roadmap. It tracks implemented checks, supported inputs, remaining data-model
  gaps, researched DFM/DFA backlog items, fixture ideas, reporting plans, IO
  source and sink ideas, and research notes.
- [`testing.md`](testing.md) explains what the current test suites look for and
  how they exercise `hyperdrc` parsers, geometry, checks, reporting, CLI
  behavior, waivers, and conversion paths.
- [`hyperdrc.png`](hyperdrc.png) is the project image used by the root
  [README](../README.md).

## Board fixtures

The [fixture benchmark](../benches/fixture_smoke.rs) loads the root
KiCad boards from [CPArti](CPArti%20FPGA%20dev%20board.zip) and
[HVP109A](HVP109A.zip). It also reads the CPArti Gerber outline.
The benchmark checks ingestion and elapsed time. It permits findings
and incomplete coverage. See the [benchmark guide](../benches/README.md)
for the selected checks.

For a small input with a rule configuration, follow the
[via example](../examples/README.md).

## How This Folder Is Used

The root README stays focused on using and navigating `hyperdrc`. Details that
are too long for that overview belong here. When a design-readiness feature is
implemented, update `design-readiness-plan.md`; when tests are added or a module
changes ownership, update `testing.md` so coverage expectations stay accurate.

Return to the [repository README](../README.md).
