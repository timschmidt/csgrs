//! Performance atlas for Hyperevolution: exact local search, a genetic
//! algorithm composed from the crate's operators, selection, Pareto archives,
//! diversity, near-tie fitness comparison and typed GP expression genomes.
//!
//! Search varies genome dimension, scan budget, generation count and population
//! size. Selection varies population size, the fitness-gap exponent (gap
//! `2^-k`) and integer input width. GP sweeps vary tree depth, chain length,
//! validation node count and batch size. Series select the objective count,
//! gene and mutation representations, fitness encodings
//! (scalar, lexicographic, interval, Pareto) and GP tree shapes.
//!
//! The search objective is a sphere function `sum (x_i - c_i)^2` evaluated exactly,
//! the typical shape of a calibration or tolerance-fitting residual. With
//! `--resources`, results report their structure: hill climbs give
//! evaluations as `nodes` and accepted steps as `depth`; the GA gives the
//! archive size as `nodes` and the deepest gene expression as `depth`;
//! Pareto archives give their size and fitness-expression depth. Individual GP
//! evaluation reports the input tree size and depth. Batch evaluation checks
//! each display conversion. Scalar shape readers give the maximum counted
//! rational width and omit the shape if graph traversal was truncated.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperevolution --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
use std::collections::HashMap;

use hyperevolution::{
    AnnealingAcceptance, Archive, Candidate, CandidateId, FitnessComparison, FitnessDirection,
    FitnessInterval, FitnessReport, FitnessValue, Genome, GpRealExpr, GpValidationLimits,
    HillClimbPolicy, HillClimbReport, HillClimbStopReason, ParetoRelation, Real, ReplayStatus,
    SimulatedAnnealingPolicy, classify_simulated_annealing_neighbor, crossover_one_point,
    eval_gp_batch, exact_structural_diversity, hill_climb_exact, mutate_exact_delta,
    select_exact_best, select_tournament_by_indices,
};
use hyperreal::Rational;
use perf_atlas::{Atlas, Checked, Outcome, Rng, Shape, Shaped, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// All search and comparison workloads prefer smaller objective values.
const MIN: FitnessDirection = FitnessDirection::Minimize;

/// Embed a signed fixture integer exactly.
fn int(value: i64) -> Real {
    Real::from(value)
}

/// Construct the exact quotient of the numerator and a positive fixture denominator.
fn frac(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Embed a finite binary64 sample with its exact binary value.
fn dyadic(value: f64) -> Real {
    Real::try_from(value).expect("finite input")
}

/// Take the exact principal square root of a nonnegative fixture integer.
fn sqrt(value: i64) -> Real {
    int(value).sqrt().expect("nonnegative radicand")
}

/// `2^-k` as an exact real.
fn pow2_neg(k: u32) -> Real {
    let mut out = Real::one();
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        out = (out / int(1 << step)).expect("nonzero power of two");
        left -= step;
    }
    out
}

/// Construct the replay identifier from a nonempty generated name.
fn id(text: String) -> CandidateId {
    CandidateId::new(text).expect("nonempty id")
}

/// From a small finite sample, use its rounded integer, its exact dyadic value,
/// a rounded ratio on a seeded denominator, or its rounded integer plus √2.
fn scalar(kind: &str, value: f64, rng: &mut Rng) -> Real {
    match kind {
        k if k.starts_with("integer") => int(value.round() as i64),
        k if k.starts_with("binary64") => dyadic(value),
        k if k.starts_with("rational") => {
            let q = rng.range(1 << 10, 1 << 11);
            frac((value * q as f64).round() as i64, q as u64)
        }
        k if k.starts_with("irrational") => int(value.round() as i64) + sqrt(2),
        other => unreachable!("unknown scalar kind {other}"),
    }
}

/// Sum squared coordinate differences for the equal-length gene and target vectors.
fn sphere(genes: &[Real], target: &[Real]) -> Real {
    genes.iter().zip(target).fold(Real::zero(), |sum, (x, c)| {
        let d = x.clone() - c.clone();
        sum + d.clone() * d
    })
}

/// Attach a stable identifier and proposal seed zero to these ordered genes.
fn candidate(name: String, genes: Vec<Real>) -> Candidate {
    Candidate {
        id: id(name),
        genome: Genome { genes },
        proposal_seed: 0,
    }
}

// ------------------------------------------------------------------ shapes

/// Sum graph sizes per scalar and report independent depth and rational-width maxima.
fn reals_shape<'a>(values: impl IntoIterator<Item = &'a Real>) -> Option<Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Sum)
}

/// Select the scalar, ordered components or interval endpoints used to describe a fitness value.
fn value_reals(value: &FitnessValue) -> Vec<&Real> {
    match value {
        FitnessValue::Scalar(v) => vec![v.as_ref()],
        FitnessValue::Lexicographic(v) | FitnessValue::Pareto(v) => v.iter().collect(),
        FitnessValue::Interval(i) => vec![&i.lower, &i.upper],
    }
}

/// Retain the incumbent after scan exhaustion or a scan with no eligible move.
/// Surface refused initial replay, unsupported fitness or unresolved ordering as a failed measurement.
fn climbed(report: HillClimbReport) -> Checked<HillClimbReport> {
    match report.reason {
        HillClimbStopReason::LocalOptimum | HillClimbStopReason::BudgetExhausted => Ok(report),
        other => Err(format!("{other:?}")),
    }
}

/// Report evaluation and accepted-step counts with the maximum final gene width.
fn climb_shape(result: &Checked<HillClimbReport>) -> Option<Shape> {
    let report = result.as_ref().ok()?;
    Some(Shape {
        nodes: report.evaluations as u64,
        depth: report.accepted_steps as u64,
        bits: reals_shape(&report.final_candidate.genome.genes)?.bits,
    })
}

/// Count archived reports and measure their fitness values.
fn archive_shape(result: &Checked<Archive>) -> Option<Shape> {
    let archive = result.as_ref().ok()?;
    Some(Shape {
        nodes: archive.reports().len() as u64,
        ..reals_shape(archive.reports().iter().flat_map(|r| value_reals(&r.value)))?
    })
}

/// Count archived reports and measure the genes in the returned population.
fn ga_shape(result: &Checked<(Vec<Candidate>, Archive)>) -> Option<Shape> {
    let (population, archive) = result.as_ref().ok()?;
    let genes = reals_shape(population.iter().flat_map(|c| &c.genome.genes))?;
    Some(Shape {
        nodes: archive.reports().len() as u64,
        ..genes
    })
}

// -------------------------------------------------------------- hill climb

/// Scan strategies, step lengths and target shifts used on both climb axes.
const CLIMB_KINDS: [&str; 4] = [
    "first improvement, integer step",
    "best improvement, integer step",
    "best improvement, rational step 1/3",
    "best improvement, irrational target (+√2)",
];

/// Fixed starting state, center and scan limit for an exact sphere minimization.
struct Climb {
    /// Candidate scored before the first neighborhood scan.
    start: Candidate,
    /// Minimum of the sphere, with one center coordinate per gene.
    target: Vec<Real>,
    /// Selects the move order, step and maximum number of scans.
    policy: HillClimbPolicy,
}

/// Place gene `i` exactly `distance + i % 3` positive steps below its target.
fn climb(kind: &str, dimension: usize, max_steps: usize, distance: i64) -> Climb {
    let step = if kind.contains("rational step") {
        frac(1, 3)
    } else {
        int(1)
    };
    let target: Vec<Real> = (0..dimension as i64)
        .map(|i| {
            let c = step.clone() * int(distance + i % 3);
            if kind.contains("irrational") {
                c + sqrt(2)
            } else {
                c
            }
        })
        .collect();
    let policy = if kind.starts_with("first") {
        HillClimbPolicy::first_improvement(step, max_steps)
    } else {
        HillClimbPolicy::best_improvement(step, max_steps)
    };
    let genes = if kind.contains("irrational") {
        vec![sqrt(2); dimension]
    } else {
        vec![Real::zero(); dimension]
    };
    Climb {
        start: candidate("start".into(), genes),
        target,
        policy,
    }
}

/// Minimize the sphere with this scan policy, marking each synthetic fitness report replay-accepted.
fn run_climb(c: &Climb) -> Checked<HillClimbReport> {
    let report = hill_climb_exact(c.start.clone(), &c.policy, MIN, |candidate| {
        FitnessReport::scalar(
            candidate.id.clone(),
            sphere(&candidate.genome.genes, &c.target),
            ReplayStatus::Accepted,
        )
    })
    .map_err(|error| error.to_string())?;
    climbed(report)
}

// ---------------------------------------------------------- genetic search

/// Inputs shared across deterministic generational runs of one fixture.
struct Ga {
    /// Initial nonempty generation of positive, equal-length genomes.
    population: Vec<Candidate>,
    /// Center of the minimized sphere, in genome coordinate order.
    target: Vec<Real>,
    /// Magnitude of the single signed mutation applied to each retained child.
    delta: Real,
    /// Number of parent populations to score and replace with their offspring.
    generations: usize,
}

/// Build a nonempty population of equal, positive dimension. Only the binary64
/// series starts from dyadic genes. Other series start from rounded integers.
fn ga_input(
    kind: &str,
    population: usize,
    dimension: usize,
    generations: usize,
    rng: &mut Rng,
) -> Ga {
    let genes = |rng: &mut Rng| -> Vec<Real> {
        (0..dimension)
            .map(|_| {
                scalar(
                    if kind.starts_with("binary64") {
                        "binary64"
                    } else {
                        "integer"
                    },
                    rng.unit() * 20.0 - 10.0,
                    rng,
                )
            })
            .collect()
    };
    let delta = match kind {
        k if k.starts_with("integer") => int(1),
        k if k.starts_with("binary64") => dyadic(0.1),
        k if k.starts_with("rational") => frac(1, 3),
        _ => (sqrt(2) / int(8)).expect("nonzero"),
    };
    Ga {
        population: (0..population)
            .map(|i| candidate(format!("p{i}"), genes(rng)))
            .collect(),
        target: (0..dimension as i64).map(|i| int(i - 3)).collect(),
        delta,
        generations,
    }
}

/// Generational GA from the crate's operators: exact fitness, 3-way
/// tournaments, one-point crossover, one exact-delta mutation per child, and
/// the generation's best kept in a replayed archive. The choice stream is a
/// fixed LCG inside the call.
fn run_ga(g: &Ga) -> Checked<(Vec<Candidate>, Archive)> {
    let n = g.population.len();
    let d = g.population[0].genome.genes.len();
    let mut state = 0x9e37_79b9_7f4a_7c15u64;
    let mut next = move |bound: usize| {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((state >> 33) as usize) % bound.max(1)
    };
    let mut population = g.population.clone();
    let mut archive = Archive::default();
    for generation in 0..g.generations {
        let reports: Vec<FitnessReport> = population
            .iter()
            .map(|c| {
                FitnessReport::scalar(
                    c.id.clone(),
                    sphere(&c.genome.genes, &g.target),
                    ReplayStatus::Accepted,
                )
            })
            .collect();
        let best = select_exact_best(&population, &reports, MIN).map_err(|e| format!("{e:?}"))?;
        archive.insert_replayed(best.fitness);
        let mut children = Vec::with_capacity(n);
        while children.len() < n {
            let mut pick = || {
                let indices = [next(n), next(n), next(n)];
                select_tournament_by_indices(&population, &reports, &indices, MIN)
                    .map(|s| s.candidate)
                    .map_err(|e| format!("{e:?}"))
            };
            let (a, b) = (pick()?, pick()?);
            let k = children.len();
            let (left, right) = crossover_one_point(
                &a,
                &b,
                next(d + 1),
                id(format!("g{generation}c{k}")),
                id(format!("g{generation}c{}", k + 1)),
            )
            .map_err(|e| format!("{e:?}"))?;
            for child in [left, right].into_iter().take(n - children.len()) {
                let sign = if next(2) == 0 { int(1) } else { int(-1) };
                let mutated =
                    mutate_exact_delta(&child, next(d), g.delta.clone() * sign, child.id.clone())
                        .map_err(|e| format!("{e:?}"))?;
                children.push(mutated);
            }
        }
        population = children;
    }
    Ok((population, archive))
}

// ------------------------------------------------------- selection/archive

/// Bind one accepted fitness to each candidate ID in order. Lexicographic ties
/// share eight leading components, and interval endpoints are half-integers.
fn scalar_reports(kind: &str, n: usize, rng: &mut Rng) -> (Vec<Candidate>, Vec<FitnessReport>) {
    let candidates: Vec<Candidate> = (0..n)
        .map(|i| candidate(format!("c{i}"), vec![int(i as i64)]))
        .collect();
    let mut radicand = 2;
    let reports = candidates
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let value = match kind {
                "lexicographic ties (8 equal prefixes)" => {
                    let mut v = vec![int(1); 8];
                    v.push(scalar("rational", rng.unit() * 1000.0, rng));
                    FitnessValue::Lexicographic(v)
                }
                "interval (disjoint)" => {
                    let lo = frac(3 * i as i64 + rng.range(0, 1), 2);
                    FitnessValue::Interval(Box::new(FitnessInterval::new(
                        lo.clone(),
                        lo + frac(1, 2),
                    )))
                }
                "irrational (√n)" => {
                    let n = next_nonsquare(radicand);
                    radicand = n + 1;
                    FitnessValue::Scalar(Box::new(sqrt(n)))
                }
                _ => FitnessValue::Scalar(Box::new(scalar(kind, rng.unit() * 1000.0, rng))),
            };
            FitnessReport {
                candidate: c.id.clone(),
                value,
                replay: ReplayStatus::Accepted,
                surrogate_stage: None,
                evidence: Vec::new(),
            }
        })
        .collect();
    (candidates, reports)
}

/// Build replay-accepted objective vectors on a tradeoff front, a successively
/// improving chain, or independently sampled rational objectives.
fn pareto_reports(kind: &str, n: usize, rng: &mut Rng) -> Vec<FitnessReport> {
    (0..n)
        .map(|i| {
            let t = i as i64;
            let objectives = match kind {
                // Every point is non-dominated: x + y = n.
                "2-objective front" => vec![int(t), int(n as i64 - t)],
                // Each point dominates the previous one.
                "dominated chain" => vec![int(n as i64 - t), int(n as i64 - t)],
                "4-objective random (rational)" => (0..4)
                    .map(|_| scalar("rational", rng.unit() * 100.0, rng))
                    .collect(),
                _ => (0..2)
                    .map(|_| scalar("rational", rng.unit() * 100.0, rng))
                    .collect(),
            };
            FitnessReport {
                candidate: id(format!("p{i}")),
                value: FitnessValue::Pareto(objectives),
                replay: ReplayStatus::Accepted,
                surrogate_stage: None,
                evidence: Vec::new(),
            }
        })
        .collect()
}

/// Build positive-dimensional genomes with independent rational draws, shared
/// genes, or a distinct integer displacement of the final gene.
fn population(kind: &str, n: usize, dimension: usize, rng: &mut Rng) -> Vec<Candidate> {
    let base: Vec<Real> = (0..dimension)
        .map(|_| scalar("rational", rng.unit() * 10.0, rng))
        .collect();
    (0..n)
        .map(|i| {
            let mut genes = match kind {
                "independent rational draws" => (0..dimension)
                    .map(|_| scalar("rational", rng.unit() * 10.0, rng))
                    .collect(),
                _ => base.clone(),
            };
            if kind.starts_with("differ in last gene") {
                let last = genes.len() - 1;
                genes[last] = genes[last].clone() + int(i as i64);
            }
            candidate(format!("c{i}"), genes)
        })
        .collect()
}

// --------------------------------------------------------------------- GP

/// A GP result with its tree's structure, computed outside the timer.
struct Gp {
    /// Evaluated exact value, or the evaluation or display failure.
    value: Checked<Real>,
    /// Longest input expression path, counting the leaf.
    depth: usize,
    /// Total input operator and leaf occurrences.
    nodes: usize,
}

/// Expose the evaluation status and combine input tree and result scalar metrics.
impl Outcome for Gp {
    /// Require both evaluation and display conversion to finish.
    fn succeeded(&self) -> bool {
        self.value.is_ok()
    }
    /// Preserve the first failing stage’s diagnostic.
    fn reason(&self) -> Option<String> {
        self.value.as_ref().err().cloned()
    }
    /// Return tree counts and maximum counted rational width of the evaluated scalar.
    fn shape(&self) -> Option<Shape> {
        let value = self.value.as_ref().ok()?;
        Some(Shape {
            nodes: self.nodes as u64,
            depth: self.depth as u64,
            bits: reals_shape([value])?.bits,
        })
    }
}

/// Keep a positive nonsquare radicand, or advance a perfect square by one.
/// Both callers use integers of at least two.
fn next_nonsquare(n: i64) -> i64 {
    n + i64::from(n.isqrt().pow(2) == n)
}

/// Choose a positive literal from the series named in the tree or chain label.
fn constant(kind: &str, rng: &mut Rng) -> GpRealExpr {
    GpRealExpr::Constant(Box::new(match kind {
        k if k.contains("irrational") => sqrt(next_nonsquare(rng.range(2, 64))),
        // Bound each rational factor between one half and two.
        k if k.contains("rational") => frac(rng.range(64, 128), rng.range(64, 128) as u64),
        _ => int(rng.range(1, 9)),
    }))
}

/// A complete binary tree of `depth` levels over two inputs.
fn balanced(kind: &str, depth: usize, rng: &mut Rng) -> GpRealExpr {
    if depth <= 1 {
        return if rng.coin() {
            GpRealExpr::Input(rng.below(2) as usize)
        } else {
            constant(kind, rng)
        };
    }
    let left = Box::new(balanced(kind, depth - 1, rng));
    let right = Box::new(balanced(kind, depth - 1, rng));
    match rng.below(3) {
        0 => GpRealExpr::Add(left, right),
        1 => GpRealExpr::Sub(left, right),
        _ => GpRealExpr::Mul(left, right),
    }
}

/// Apply `n` operators to input zero. Counting the initial leaf gives depth `n + 1`.
fn chain(kind: &str, n: usize, rng: &mut Rng) -> GpRealExpr {
    let mut expr = GpRealExpr::Input(0);
    for _ in 0..n {
        let mut c = || Box::new(constant(kind, rng));
        expr = match kind {
            k if k.starts_with("add") => GpRealExpr::Add(Box::new(expr), c()),
            k if k.starts_with("mul") => GpRealExpr::Mul(Box::new(expr), c()),
            k if k.starts_with("div") => GpRealExpr::Div(Box::new(expr), c()),
            _ => GpRealExpr::Neg(Box::new(expr)),
        };
    }
    expr
}

/// Bind the two input slots to exact square roots for the irrational series and rational values otherwise.
fn gp_inputs(kind: &str) -> Vec<Real> {
    if kind.contains("irrational") {
        vec![sqrt(3), sqrt(5)]
    } else {
        vec![frac(3, 2), frac(-5, 7)]
    }
}

/// Request the lossy binary64 display view, retaining the exact scalar on success.
fn shown(value: Real) -> Checked<Real> {
    value
        .to_f64_lossy()
        .map(|_| value)
        .ok_or_else(|| "f64 display failed".to_string())
}

/// Evaluate with indexed inputs and require a display conversion. Carry the input
/// tree metrics measured during fixture generation into the resource report.
fn gp_eval(expr: &GpRealExpr, inputs: &[Real], depth: usize, nodes: usize) -> Gp {
    let value = expr
        .eval(inputs)
        .map_err(|e| format!("{e:?}"))
        .and_then(shown);
    Gp {
        value,
        depth,
        nodes,
    }
}

/// Label the original fourteen fixture sizes by the number of operator and leaf occurrences.
fn validation_axis(kind: &str) -> Vec<f64> {
    powers_of_two(1, 14)
        .into_iter()
        .map(|n| match kind {
            "balanced (integer)" => n - 1.0,
            "add chain (integer)" => 2.0 * n + 1.0,
            "nested divisions (rational)" => 2.0 * n + 3.0,
            _ => unreachable!("unknown validation series {kind}"),
        })
        .collect()
}

/// Build the validation tree selected by its series and axis coordinate.
fn validation_tree(kind: &str, n: f64, rng: &mut Rng) -> GpRealExpr {
    let nodes = n as usize;
    match kind {
        "balanced (integer)" => balanced("integer", (nodes + 1).ilog2() as usize, rng),
        "add chain (integer)" => chain(kind, (nodes - 1) / 2, rng),
        "nested divisions (rational)" => {
            // Div(c, Div(c, Div(c, ...))): every divisor is a constant subtree.
            let mut expr = constant("rational", rng);
            for _ in 0..(nodes - 3) / 2 {
                expr = GpRealExpr::Div(Box::new(constant("rational", rng)), Box::new(expr));
            }
            GpRealExpr::Div(Box::new(GpRealExpr::Input(0)), Box::new(expr))
        }
        _ => unreachable!("unknown validation series {kind}"),
    }
}

/// Check the known minimization order and report the observed relation on failure.
fn verify_near_tie(a: &FitnessValue, b: &FitnessValue) -> Checked<()> {
    if matches!(a, FitnessValue::Pareto(_)) {
        match a.compare_pareto(b, MIN) {
            ParetoRelation::Dominates => Ok(()),
            other => Err(format!("{other:?}")),
        }
    } else {
        match a.compare_total(b, MIN) {
            FitnessComparison::Better => Ok(()),
            other => Err(format!("{other:?}")),
        }
    }
}

/// Register the search, selection and GP sweeps and write the requested atlas report.
fn main() {
    let mut atlas = Atlas::from_args("hyperevolution");

    // ---------------------------------------------------------- search

    atlas.operation(
        "search",
        "hill climb by dimension",
        "dimension (genes)",
        "Start 16 to 18 steps below each gene target and allow 32 neighborhood scans. First improvement stops at the first eligible improvement. Best improvement scans the entire neighborhood.",
    );
    for kind in CLIMB_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 8),
            |d, _| climb(kind, d as usize, 32, 16),
            run_climb_shaped,
        );
    }

    atlas.operation(
        "search",
        "hill climb by generations",
        "neighborhood scan limit",
        "Start the four genes 4096, 4097, 4098 and 4096 steps below their targets. Allow up to n neighborhood scans.",
    );
    for kind in CLIMB_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, _| climb(kind, 4, n as usize, 1 << 12),
            run_climb_shaped,
        );
    }

    /// Gene initialization and signed mutation families used by the generation sweep.
    const GA_KINDS: [&str; 4] = [
        "integer genes, integer mutation",
        "binary64 genes, binary64 mutation",
        "rational mutation (1/3)",
        "irrational mutation (√2/8)",
    ];
    atlas.operation(
        "search",
        "genetic algorithm",
        "generations",
        "Generational GA (population 32, 8 genes): exact sphere fitness, 3-way tournaments, one-point crossover, exact-delta mutation and a replayed archive of each generation's best. Irrational mutations make genes growing expressions.",
    );
    for kind in GA_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 8),
            |g, rng| ga_input(kind, 32, 8, g as usize, rng),
            |g| Shaped::new(run_ga(g), ga_shape),
        );
    }
    atlas.grid(
        "rational mutation (1/3)",
        ("population size", &powers_of_two(2, 9)),
        ("generations", &powers_of_two(0, 6)),
        |p, g, rng| ga_input("rational mutation (1/3)", p as usize, 8, g as usize, rng),
        |g| Shaped::new(run_ga(g), ga_shape),
    );

    atlas.operation(
        "selection",
        "exact best selection",
        "population size",
        "Select the exact best of n replayed candidates under each fitness encoding.",
    );
    for kind in [
        "rational",
        "irrational (√n)",
        "lexicographic ties (8 equal prefixes)",
        "interval (disjoint)",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 14),
            |n, rng| scalar_reports(kind, n as usize, rng),
            |(candidates, reports)| {
                select_exact_best(candidates, reports, MIN)
                    .map(|s| s.inspected)
                    .map_err(|e| format!("{e:?}"))
            },
        );
    }

    atlas.operation(
        "selection",
        "Pareto archive insertion",
        "population size",
        "Insert n replayed Pareto reports into a non-dominated archive one by one (a dominating archived report can end an insertion early).",
    );
    for kind in [
        "2-objective front",
        "2-objective random (rational)",
        "dominated chain",
        "4-objective random (rational)",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, rng| pareto_reports(kind, n as usize, rng),
            |reports| {
                let mut archive = Archive::default();
                for report in reports {
                    archive.insert_non_dominated(report.clone(), MIN);
                }
                Shaped::new(Ok(archive), archive_shape)
            },
        );
    }

    atlas.operation(
        "selection",
        "structural diversity",
        "population size",
        "Exact structural diversity of n 16-gene genomes: every pair is compared gene by gene.",
    );
    for kind in [
        "independent rational draws",
        "identical",
        "differ in last gene",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(1, 10),
            |n, rng| population(kind, n as usize, 16, rng),
            |candidates| exact_structural_diversity(candidates).pair_count,
        );
    }
    atlas.grid(
        "differ in last gene",
        ("population size", &powers_of_two(1, 8)),
        ("dimension (genes)", &powers_of_two(0, 8)),
        |n, d, rng| population("differ in last gene", n as usize, d as usize, rng),
        |candidates| exact_structural_diversity(candidates).pair_count,
    );

    let ties: Vec<f64> = (0..=256).step_by(16).map(f64::from).collect();
    atlas.operation(
        "selection",
        "fitness comparison near tie",
        "gap exponent k (gap = 2^-k)",
        "Compare two fitness values 2^-k apart: rational and irrational scalars, a 3-objective Pareto pair with one near-tied objective, and two intervals separated by 2^-k. Unknown comparisons are marked.",
    );
    for kind in [
        "rational scalar",
        "irrational scalar (√2)",
        "Pareto, 3 objectives",
        "interval gap",
    ] {
        atlas.sweep(
            kind,
            &ties,
            |k, _| {
                let eps = pow2_neg(k as u32);
                let base = if kind.starts_with("irrational") {
                    sqrt(2)
                } else {
                    frac(1, 3)
                };
                match kind {
                    "Pareto, 3 objectives" => (
                        FitnessValue::Pareto(vec![int(1), base.clone(), int(3)]),
                        FitnessValue::Pareto(vec![int(1), base + eps, int(3)]),
                    ),
                    "interval gap" => (
                        FitnessValue::Interval(Box::new(FitnessInterval::new(
                            Real::zero(),
                            base.clone(),
                        ))),
                        FitnessValue::Interval(Box::new(FitnessInterval::new(
                            base.clone() + eps,
                            int(2),
                        ))),
                    ),
                    _ => (
                        FitnessValue::Scalar(Box::new(base.clone())),
                        FitnessValue::Scalar(Box::new(base + eps)),
                    ),
                }
            },
            |(a, b)| verify_near_tie(a, b),
        );
    }

    atlas.operation(
        "selection",
        "simulated annealing classification",
        "numerator input bits",
        "Classify a neighbour against the current scalar fitness under a rational cooling schedule, using b-bit numerators and denominators formed by adding one to a max(b, 2)-bit integer before fraction reduction. The fuzz axis bounds the sampled numerator width.",
    );
    let policy = SimulatedAnnealingPolicy {
        initial_temperature: int(100),
        cooling_ratio: frac(95, 100),
    };
    let annealing_input = |bits: u32, rng: &mut Rng| {
        let value = |rng: &mut Rng| -> Real {
            let numerator: Real = rng.decimal(bits).parse().expect("decimal digits");
            let denominator: Real = rng.decimal(bits.max(2)).parse().expect("decimal digits");
            (numerator / (denominator + Real::one())).expect("nonzero")
        };
        (
            FitnessReport::scalar(id("current".into()), value(rng), ReplayStatus::Accepted),
            FitnessReport::scalar(id("neighbour".into()), value(rng), ReplayStatus::Accepted),
        )
    };
    let annealed = |(current, neighbour): &(FitnessReport, FitnessReport)| {
        match classify_simulated_annealing_neighbor(current, neighbour, &policy, MIN) {
            AnnealingAcceptance::AcceptImprovement
            | AnnealingAcceptance::AcceptEqual
            | AnnealingAcceptance::RequiresProbabilisticProposal => Ok(()),
            other => Err(format!("{other:?}")),
        }
    };
    atlas.sweep(
        "rational",
        &powers_of_two(0, 14),
        |b, rng| annealing_input(b as u32, rng),
        annealed,
    );
    atlas.fuzz(
        "rational",
        &powers_of_two(0, 12),
        |b, rng| {
            let bits = rng.range(1, b as i64) as u32;
            annealing_input(bits, rng)
        },
        annealed,
    );

    // -------------------------------------------------------------- GP

    atlas.operation(
        "gp",
        "GP eval by tree depth",
        "tree depth",
        "Evaluate a complete binary GP tree (add/sub/mul, 2^d - 1 nodes) on two inputs and display the result as f64.",
    );
    for kind in [
        "integer constants",
        "rational constants",
        "irrational constants (√c)",
    ] {
        atlas.sweep(
            kind,
            &(1..=16).map(f64::from).collect::<Vec<_>>(),
            |d, rng| {
                let expr = balanced(kind, d as usize, rng);
                let (depth, nodes) = (expr.depth(), expr.node_count());
                (expr, gp_inputs(kind), depth, nodes)
            },
            |(expr, inputs, depth, nodes)| gp_eval(expr, inputs, *depth, *nodes),
        );
    }

    atlas.operation(
        "gp",
        "GP eval by chain length",
        "chain length",
        "Evaluate a left-deep GP chain of n operations (tree depth n + 1) and display the result as f64.",
    );
    for kind in [
        "add chain (integer)",
        "mul chain (rational)",
        "div chain (rational)",
        "neg chain",
    ] {
        atlas.sweep(
            kind,
            // Limit the depth of recursive evaluation and destruction.
            &powers_of_two(0, 13),
            |n, rng| {
                let expr = chain(kind, n as usize, rng);
                let (depth, nodes) = (expr.depth(), expr.node_count());
                (expr, gp_inputs(kind), depth, nodes)
            },
            |(expr, inputs, depth, nodes)| gp_eval(expr, inputs, *depth, *nodes),
        );
    }

    atlas.operation(
        "gp",
        "GP validation",
        "node count",
        "Validate a GP tree against arity, depth and node limits. A division chain folds every divisor's constant value, so nested divisions repeat that work.",
    );
    let limits = GpValidationLimits {
        input_arity: 2,
        max_depth: 1 << 20,
        max_nodes: 1 << 24,
    };
    for kind in [
        "balanced (integer)",
        "add chain (integer)",
        "nested divisions (rational)",
    ] {
        atlas.sweep(
            kind,
            &validation_axis(kind),
            |n, rng| validation_tree(kind, n, rng),
            |expr| {
                let report = expr.validate(limits);
                if report.is_valid() {
                    Ok(())
                } else {
                    Err(format!("{:?}", report.issues))
                }
            },
        );
    }

    atlas.operation(
        "gp",
        "GP batch eval",
        "batch size",
        "Evaluate a batch of n depth-6 GP trees against one input map.",
    );
    for kind in [
        "integer constants",
        "rational constants",
        "irrational constants (√c)",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, rng| {
                let expressions: Vec<GpRealExpr> =
                    (0..n as usize).map(|_| balanced(kind, 6, rng)).collect();
                let inputs: HashMap<usize, Real> =
                    gp_inputs(kind).into_iter().enumerate().collect();
                (expressions, inputs)
            },
            |(expressions, inputs)| {
                eval_gp_batch(expressions, inputs)
                    .into_iter()
                    .map(|r| r.map_err(|e| format!("{e:?}")).and_then(shown))
                    .collect::<Vec<Checked<Real>>>()
            },
        );
    }

    atlas.finish();
}

/// Run the scan and defer measuring its final genes until the resource reader requests them.
fn run_climb_shaped(c: &Climb) -> Shaped<Checked<HillClimbReport>> {
    Shaped::new(run_climb(c), climb_shape)
}

#[cfg(test)]
/// Exercise the fixture contracts used to label and classify measurements.
mod tests {
    use super::*;

    /// First improvement visits the minus and plus moves of gene zero. Best improvement
    /// evaluates both moves for all four genes. Both counts include the initial report.
    #[test]
    fn dimension_fixture_preserves_distances_and_scan_cost() {
        for (kind, evaluations) in [(CLIMB_KINDS[0], 3), (CLIMB_KINDS[1], 9)] {
            let input = climb(kind, 4, 1, 16);
            assert_eq!(input.target, [16, 17, 18, 16].map(Real::from));
            let report = run_climb(&input).unwrap();
            assert_eq!(report.accepted_steps, 1);
            assert_eq!(report.evaluations, evaluations);
        }
    }

    /// Every literal in the irrational series must have an irrational value,
    /// including seeds and candidate indices that previously produced integer roots.
    #[test]
    fn irrational_fixtures_exclude_rational_values() {
        let mut rng = Rng::new(11);
        let expected_roots: Vec<_> = (2..=65)
            .filter(|n| !(2..=8).any(|k| k * k == *n))
            .map(sqrt)
            .collect();
        for _ in 0..256 {
            let GpRealExpr::Constant(value) = constant("irrational constants (√c)", &mut rng)
            else {
                panic!("expected a constant")
            };
            assert!(expected_roots.contains(&value));
            assert!(value.exact_rational_ref().is_none(), "{value:?}");
        }
        let (_, reports) = scalar_reports("irrational (√n)", 64, &mut rng);
        for report in reports {
            let FitnessValue::Scalar(value) = report.value else {
                panic!("expected scalar fitness")
            };
            assert!(value.exact_rational_ref().is_none(), "{value:?}");
        }
    }

    /// With identical zero parents, crossover preserves every gene and each
    /// retained child exposes its single signed mutation directly.
    #[test]
    fn each_retained_child_has_one_exact_mutation() {
        for n in [2, 3] {
            let g = Ga {
                population: (0..n)
                    .map(|i| candidate(format!("p{i}"), vec![int(0); 3]))
                    .collect(),
                target: vec![int(0); 3],
                delta: frac(1, 3),
                generations: 1,
            };
            let (children, archive) = run_ga(&g).unwrap();
            assert_eq!(archive.reports().len(), 1);
            assert_eq!(children.len(), n);
            for (i, c) in children.iter().enumerate() {
                assert_eq!(c.id, id(format!("g0c{i}")));
                let changed: Vec<_> = c.genome.genes.iter().filter(|v| **v != int(0)).collect();
                assert_eq!(changed.len(), 1, "child {i}");
                assert!(changed[0] == &frac(1, 3) || changed[0] == &frac(-1, 3));
            }
        }
    }

    /// Check the recorded coordinates against the GP traversal, including
    /// both the input and the outer division of the nested-divisor workload.
    #[test]
    fn validation_axis_counts_real_tree_nodes() {
        let mut rng = Rng::new(11);
        for kind in [
            "balanced (integer)",
            "add chain (integer)",
            "nested divisions (rational)",
        ] {
            for n in validation_axis(kind).into_iter().take(7) {
                assert_eq!(
                    validation_tree(kind, n, &mut rng).node_count(),
                    n as usize,
                    "{kind}"
                );
            }
        }
    }

    /// A reversed order is a decided failure. Overlapping interval fitness
    /// has no certified total order and must retain that distinct diagnostic.
    #[test]
    fn near_tie_measurement_preserves_comparison_outcomes() {
        let scalar = |n| FitnessValue::Scalar(Box::new(int(n)));
        assert_eq!(verify_near_tie(&scalar(1), &scalar(2)), Ok(()));
        assert_eq!(verify_near_tie(&scalar(2), &scalar(1)), Err("Worse".into()));
        let interval =
            |a, b| FitnessValue::Interval(Box::new(FitnessInterval::new(int(a), int(b))));
        assert_eq!(
            verify_near_tie(&interval(0, 2), &interval(1, 3)),
            Err("Unknown".into())
        );
        let pareto = |a, b| FitnessValue::Pareto(vec![int(a), int(b)]);
        assert_eq!(verify_near_tie(&pareto(0, 1), &pareto(1, 1)), Ok(()));
        assert_eq!(
            verify_near_tie(&pareto(0, 1), &pareto(1, 0)),
            Err("NonDominated".into())
        );
    }
}
