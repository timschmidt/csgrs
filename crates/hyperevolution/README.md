# Hyperevolution

Exact-aware candidate, fitness, archive, and replay carriers for optimization
in the Hyper stack.

Hyperevolution treats evolutionary and stochastic search as proposal
generation. A candidate may be generated or screened cheaply, but acceptance
retains exact fitness evidence and the owning domain’s replay status. The crate
does not own geometry, physics, circuit, packing, or manufacturing truth.

This README describes crate version `0.3.0`.

## Primary types

| Type | Role |
| --- | --- |
| `CandidateId`, `Genome`, `Candidate`, `Population` | Reproducible exact-valued search state |
| `FitnessValue`, `FitnessInterval`, `FitnessReport` | Scalar, lexicographic, Pareto, or interval objectives |
| `FitnessComparison`, `ParetoRelation` | Exact/partial ordering results |
| `Archive` | Replay-gated accepted or non-dominated reports |
| `SelectionReport`, `DiversityReport`, `HillClimbReport` | Deterministic search evidence |
| `GpRealExpr`, `GpValidationReport` | Exact expression tree with input, size and depth diagnostics |
| `FitnessOracle`, `SurrogateScreen` | Explicit black-box and screening interfaces |
| `DomainReplayManifest`, `DomainReplayReport` | Owning-domain replay contract |

## Install

Use Rust 1.95 or newer. To use the unreleased crate from a local checkout,
run `cargo add --path /path/to/csgrs/crates/hyperevolution` in the consuming
project. Run the example from the [workspace root](../../readme.md).

```sh
cargo run -p hyperevolution --example basic
```

There are no default features. `dispatch-trace` enables instrumentation in
Hyperlimit and Hyperreal.

## Quick start

This checked example mutates an exact genome, compares exact fitness, and
archives an accepted replay.

<!-- quickstart:start -->
```rust
//! Mutate the first gene, compare its squared fitness, and archive the accepted child.

use hyperevolution::{
    Archive, Candidate, CandidateId, FitnessComparison, FitnessDirection, FitnessReport, Genome,
    Real, ReplayStatus, mutate_exact_delta,
};

/// Minimize the square of gene zero with one deterministic additive proposal.
fn main() {
    let seed = Candidate {
        id: CandidateId::new("seed").expect("non-empty id"),
        genome: Genome {
            genes: vec![Real::from(2), Real::from(3)],
        },
        proposal_seed: 42,
    };
    let child = mutate_exact_delta(
        &seed,
        0,
        Real::from(-1),
        CandidateId::new("child").expect("non-empty id"),
    )
    .expect("gene 0 exists");

    let evaluate = |candidate: &Candidate| {
        let x = &candidate.genome.genes[0];
        FitnessReport::scalar(candidate.id.clone(), x * x, ReplayStatus::Accepted)
    };
    let before = evaluate(&seed);
    let after = evaluate(&child);
    assert_eq!(
        after
            .value
            .compare_total(&before.value, FitnessDirection::Minimize),
        FitnessComparison::Better,
    );

    let mut archive = Archive::default();
    assert!(archive.insert_replayed(after));
}
```
<!-- quickstart:end -->

## Proposal and replay model

```text
candidate + deterministic seed
              │
 selection / variation / surrogate / oracle
              │
         fitness proposal
              │ owning-domain replay
              │
 accepted / rejected / unknown
              │
            Archive
```

Candidate IDs and fitness-report IDs must agree. A candidate can pass domain
replay while its estimated objective still needs direct evaluation. Mark each
estimate with `FitnessReport::surrogate_stage` so that extracting the score
from an oracle result preserves that distinction.

## API guide

### Identity, fitness, and archives

- `CandidateId::new` creates a nonempty stable identity.
- `Genome`, `Candidate`, and `Population::push` store exact genes and proposal
  seeds.
- `FitnessReport::scalar` is the minimal report constructor.
  `FitnessValue` also represents lexicographic, Pareto, and interval objectives.
- `FitnessValue::{compare_total, compare_pareto}` reports exact ordering,
  partial ordering, or unknown comparison according to `FitnessDirection`.
- `FitnessInterval::{new, has_valid_bounds, compare}` preserves overlap and
  unknown endpoint ordering.
- `Archive::insert_replayed` stores direct scores with accepted replay.
  `insert_non_dominated` also checks Pareto dominance and prunes reports
  dominated by the new entry. Neither method validates interval bounds.
  `reports` borrows the remaining entries in insertion order.

### Deterministic search mechanics

- `select_exact_best` selects from aligned candidate/report pairs.
- `select_tournament_by_indices` replays a caller-supplied tournament schedule;
  it performs no hidden random draw. Both selectors check interval order
  even with only one accepted entry. Reversed endpoints return
  `SelectionError::InvalidIntervalBounds`. An unresolved endpoint check
  returns `SelectionError::UnknownComparison`.
- `mutate_exact_delta` adds the supplied delta to one gene and preserves the
  parent's proposal seed.
- `crossover_one_point` exchanges the suffixes of two equal-length genomes at
  the supplied split. Either endpoint is a valid split.
- `exact_structural_diversity` counts structurally equal pairs, distinct
  equal-length pairs and pairs with different lengths.
- `HillClimbPolicy::{first_improvement, best_improvement}` and
  `hill_climb_exact` run a deterministic search with a limit on neighborhood scans.
  A mismatched evaluator ID returns `CandidateReportMismatch`. An unresolved
  comparison needed to select a move leaves the incumbent in place and returns
  `HillClimbStopReason::UnknownComparison`. An initial interval must have
  certified endpoint order even with zero scans. Reversed bounds that
  block the search yield `HillClimbStopReason::InvalidIntervalBounds`.
  The initial report enters the history only if it is promotable.
- `classify_simulated_annealing_neighbor` checks a positive temperature and a
  cooling ratio in `(0, 1]`. Both scores must be direct. The caller checks
  the incumbent's replay and the classifier checks the neighbor's replay.
  A worse neighbor returns `RequiresProbabilisticProposal`. The caller owns
  any subsequent draw.

### GP, oracles, and surrogate screening

- Build `GpRealExpr` trees with `input(index)`, `constant(real)` and the
  arithmetic operators `+`, `-`, `*`, `/` and unary `-`. For example,
  `GpRealExpr::input(0) / GpRealExpr::input(1)` proposes a quotient.
  `nodes()` visits the root first, then the left and right subtrees.
  `depth()` and `node_count()` take constant time.
- `GpRealExpr::validate` traverses the entire tree, checks input indices and
  constant denominators, and compares the observed size and depth to the
  supplied limits. `eval` evaluates with the supplied input slice. Call
  `validate` separately when admission depends on those limits. Validation
  reports all issues even for an oversized tree. Each divisor is checked
  independently, so nested divisors can repeat scalar work.
- Traversal uses temporary buffers proportional to expression depth.
  Cloning, formatting and dropping the tree also avoid recursive descent.
  The size thresholds do not bound scalar computation or allocation.
- `eval_gp_batch` evaluates a list of expressions against one sparse input
  map. Each expression has its own result in input order, including an error
  for a missing slot. Both evaluators report a proved zero divisor as
  `GpValidationIssue::DivisionByZero`. Other scalar failures retain their
  cause in `DivisionFailed`. In particular, `Problem::UnknownZero` means
  the evaluator could not establish that the divisor was nonzero.
- `FitnessOracle::evaluate` supplies fitness, cost, dependencies, cache key
  and replay hooks. `evaluate_candidate_with_oracle` checks the returned
  candidate ID before exposing the report.
- `SurrogateScreen` returns a `SurrogateScreenReport` with stage and
  `SurrogateDecision`; it can reject or defer a proposal but cannot certify
  domain truth.
- `report.fitness.is_promotable()` requires a direct score and accepted
  replay. Any surrogate stage, including a lossless one, blocks promotion.
  Obtain a new direct evaluation before submitting that proposal again.

### Domain replay

- `domain_replay_manifest` pairs one candidate with one owner and one replay
  target. Its initial cache label depends only on the target text.
- `DomainReplayReport::is_accepted` recognizes an accepted owner report.
  `needs_followup` recognizes an unknown replay status.
- The replay owner checks the candidate, construction dependencies and replay
  context before reusing an evaluation.

Replay targets include solver, curve, mesh, path, packing, DRC, physics, and
circuit owners. Hyperevolution does not reinterpret their reports.

## Guarantees and boundaries

- Genes and supported fitness values use `hyperreal::Real`.
- Scalar and lexicographic objectives have exact total comparison only when
  their values are orderable.
- Pareto and interval objectives preserve incomparability and overlap.
- Selection and variation helpers are deterministic given their explicit
  indices, split, delta, and seed.
- Approximate objectives, black-box evaluation, surrogate models, and
  stochastic choices remain named proposal stages.
- Search acceptance is distinct from domain replay acceptance.

Large optimizer families and probabilistic proposal engines are outside the
current crate; callers may implement them over these report-bearing seams.

## Feature flags

| Feature | Default | Purpose |
| --- | --- | --- |
| `dispatch-trace` | no | Hyperlimit and Hyperreal dispatch instrumentation |

## Validation and performance

```sh
cargo fmt --all -- --check
cargo test --all-targets --all-features
cargo clippy --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --all-features
cargo check --benches --all-features
```

Benchmark definitions and the per-reference performance audit are in
[PERFORMANCE.md](PERFORMANCE.md). Fuzz ownership is documented in
[fuzz/README.md](fuzz/README.md).

## References

- Yap, C. K. “Towards Exact Geometric Computation.” *Computational Geometry*
  7(1–2), 1997.
  [DOI: 10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).
- Moore, R. E., Kearfott, R. B., and Cloud, M. J. *Introduction to Interval
  Analysis*. SIAM, 2009.
  [DOI: 10.1137/1.9780898717716](https://doi.org/10.1137/1.9780898717716).
- Holland, J. H. *Adaptation in Natural and Artificial Systems*. MIT Press,
  1975/1992. [Publisher](https://mitpress.mit.edu/9780262581110/adaptation-in-natural-and-artificial-systems/).
- Kirkpatrick, S., Gelatt, C. D., and Vecchi, M. P. “Optimization by Simulated
  Annealing.” *Science* 220(4598), 1983.
  [DOI: 10.1126/science.220.4598.671](https://doi.org/10.1126/science.220.4598.671).
- Hoos, H. H., and Stützle, T. *Stochastic Local Search: Foundations and
  Applications*. Morgan Kaufmann, 2004.
  [Companion site](https://www.cs.ubc.ca/~hoos/SLS-Book/).
- Koza, J. R. *Genetic Programming*. MIT Press, 1992.
  [Publisher](https://mitpress.mit.edu/9780262527910/genetic-programming/).
- COCO Platform. *BBOB Test Suite*.
  [Official documentation](https://numbbo.github.io/coco/testsuites/bbob).

## Acknowledgements

Hyperevolution builds directly on
[Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal). Domain replay is supplied
by the owning Hyper crates rather than duplicated here. The references above
inform search and evidence design without implying source-code derivation.

## License and contributing

Licensed under Apache-2.0 as declared in [Cargo.toml](Cargo.toml).

Bug reports should include candidates, fitness reports, replay manifest,
policies, explicit seeds/indices, and enabled features. Before proposing a
change, run formatting, focused tests, all targets/features, and strict Clippy.

## Extension protocol

Extensions follow the stack-wide [admission protocol](../../docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
