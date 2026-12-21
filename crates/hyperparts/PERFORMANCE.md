# HyperParts performance and reference audit

## Current workloads (2026-12-21)

Run `cargo bench -p hyperparts --bench queries` for the
[fixed-count driver](benches/queries.rs). Each line reports one elapsed
time, its per-iteration average and a checked total. The earlier XOR
checksums canceled identical results in pairs. The new measurements include
assertions, so rerun both revisions with the same driver for comparisons.

- The board fixture connects two 5 V power terminals. All 100,000 decisions
  must be safe. The family-name query must find just that board.
- The interval loop checks the closed bounds [1, 10] and includes debug
  formatting. `debug_bytes` depends on the formatter. The handoff loops
  count certified density reports and electrical reports with no die detail.
- One router declaration matches `part:panel` and still needs review. The
  [graph query](src/graph.rs) tests existence across the graph. All 256
  families therefore match, even with no tool assigned to them. A preflight
  checks candidate order, rank 3 and `ExactMatch` for the constraint. The
  timed loop checks 256 matches per run for 1,000 runs.
- Each of 100,000 [imports](src/eda_intake.rs) includes cloning a normalized
  bundle with two package pins. Expect acceptance, 19 parsed assertions and
  one geometry, two circuit, one route and one fabrication handoff per run.
  The driver checks `is_exact_ready` once outside timing. These checks cover
  the supplied records. They cannot verify an external model, solve the
  circuit or establish that the pin list describes a real SOIC-8.

## Historical measurements

The following medians came from optimized local runs on 2026-07-15.

| Path | Baseline median | Retained median | Result |
|---|---:|---:|---:|
| capability-constrained query over 256 families | 22.948 us | 20.849 us | 9.1% less time |
| representative EDA authoring intake | 11.461 us | 10.979 us | 4.2% less time |

`HasCapabilityTarget` is a graph-global fact. `query_parts` compiles each
such constraint once before visiting families instead of allocating and
rescanning the capability collection for every family. The public
`has_capability_target` API also provides an allocation-free, short-circuiting
existence query when callers do not need the matching records.

The EDA intake pass sizes its output and issue vectors from the input bundle
and no longer constructs a package `Pinout` vector merely to read its length
before dropping it.

An optional `dispatch-trace` regression imports rational and decimal circuit
parameters. It verifies accepted exact intake with zero approximation and
unknown-fact events without coupling the test to a particular internal
rational-representation path.

### Standard empty query evidence

`PartQueryEvidence::default()` replaced the duplicate `empty` constructor.

Serialized baseline/candidate runs measured safe-connection queries at
110 ns before and 104--115 ns after, general part queries at 77 ns before and
80--82 ns after, and capability-target queries at 14 ns throughout. The
generated empty evidence remains the same two empty vectors.

## Reference mapping

### Yap, Towards Exact Geometric Computation

Numeric source strings continue to enter `hyperreal::Real` directly rather
than passing through a primitive float. Unknown, rejected, and lossy fields
remain separate states. The trace regression checks the exact-arithmetic
boundary, while property tests compare imported decimal values with direct
`Real` parsing. No approximate value is promoted to an exact part assertion.

### Nagel and Pederson, SPICE

SPICE combines circuit models with distinct DC, small-signal, and transient
analyses. HyperParts therefore retains topology, nets, model handles, and exact
parameters as `CircuitResidualFactHandoff` records but does not solve or stamp
them. `hypercircuit` remains the numerical owner. Adding a simulator or
interpreting generic EDA records as solved electrical behavior was outside this
crate's evidence boundary and was not attempted.

### tscircuit, Circuit JSON compilation

tscircuit's ordered render phases and typed Circuit JSON intermediate support
the existing pass-oriented import design: source records are normalized first,
then geometry, circuit, route, and fabrication facts leave through separate
typed handoffs. Known bundle cardinalities now size those pass outputs, and
graph-global query constraints are likewise compiled before candidate
evaluation. The crate intentionally consumes normalized records rather than
embedding a React/JS compiler or a general JSON schema implementation.

### KiCad S-expression format

KiCad specifies lowercase tokens, UTF-8 quoted strings, millimeter values,
relative coordinates, and library identifiers with explicit nickname and entry
components. HyperParts preserves imported handles, source text, units, and
provenance but does not claim that its compact footprint expression is a KiCad
parser. A raw S-expression reader belongs in an adapter that can report format
version and unsupported tokens before producing this crate's normalized bundle.

### LibrePCB developer and file-format documentation

LibrePCB separates symbols, components, packages, devices, and other library
elements, and version-tags directory-backed entities so migrations happen
before normal loading. HyperParts' typed package, terminal, aspect, and source
records match that normalized boundary. It does not duplicate LibrePCB's
migration machinery; adapters must preserve element identity and version in
their `SourceRef`/revision evidence.

### EU RoHS and REACH instruments

Both instruments are amended over time, so compliance cannot safely be a
timeless Boolean. `ComplianceClaim` already retains an `AssertionValue` and
source, and also carries an optional `SourceRevision` or consolidation date.
Explicit unknown remains valid when a source was checked but did not establish
the claim. Substance thresholds, exemptions, candidate lists, and legal scope
were deliberately not hard-coded into this catalog crate; those require a
dated authoritative source and application-specific review.

## Considered but not retained

- Reserving every internal `PartVariant` vector from a coarse upper bound
  regressed the representative intake median from 11.127 us to 14.014 us
  (25.9%), so that change was fully removed.
- Secondary capability indexes could reduce repeated scans, but every
  mutation would then need synchronized index maintenance. The measured query
  needed only one graph-global prepass, so no duplicate index was added.
- Raw KiCad, LibrePCB, Circuit JSON, SPICE, RoHS, or REACH interpreters would
  duplicate domain/version owners and could silently invent semantics. The
  retained API remains a provenance-bearing normalized boundary.
