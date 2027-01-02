//! Cross all 64 ordered pairs of eight scalar fixtures. The first byte
//! modulo three selects the split, defaulting to zero on empty input.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hyperevolution::{
    Archive, Candidate, CandidateId, FitnessDirection, FitnessReport, FitnessValue, Genome,
    GpRealExpr, GpValidationLimits, Population, ReplayStatus, SelectionError, SurrogateStage,
    crossover_one_point, domain_replay_manifest, exact_structural_diversity, mutate_exact_delta,
    select_exact_best,
};
use hyperreal::{Rational, Real, StructuralKind};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let values = representative_values();
    let split = usize::from(data.first().copied().unwrap_or(0)) % 3;

    for (left_index, left) in values.iter().enumerate() {
        for (right_index, right) in values.iter().enumerate() {
            let add = GpRealExpr::Add(
                Box::new(GpRealExpr::Constant(Box::new(left.clone()))),
                Box::new(GpRealExpr::Constant(Box::new(right.clone()))),
            );
            let validation = add.validate(GpValidationLimits {
                input_arity: 0,
                max_depth: 3,
                max_nodes: 3,
            });
            assert!(validation.is_valid());
            assert_eq!(add.eval(&[]).expect("constant GP expression"), left + right);

            let left_candidate = candidate("left", left_index, left, right);
            let right_candidate = candidate("right", right_index, right, left);
            let left_report = report(&left_candidate, left.clone());
            let right_report = report(&right_candidate, right.clone());

            let unordered = values_are_not_ordered(left, right);
            let selected = select_exact_best(
                &[left_candidate.clone(), right_candidate.clone()],
                &[left_report.clone(), right_report.clone()],
                FitnessDirection::Minimize,
            );
            match selected {
                Ok(winner) => {
                    // sin(π/5) < sin(1) < ln(3) < √2 < 3/2 < e < π < π²e.
                    let ranks = [4, 6, 5, 3, 2, 0, 7, 1];
                    let (expected, fitness) = if ranks[left_index] <= ranks[right_index] {
                        (&left_candidate, &left_report)
                    } else {
                        (&right_candidate, &right_report)
                    };
                    assert_eq!((&winner.candidate, &winner.fitness), (expected, fitness));
                    assert_eq!(winner.inspected, 2);
                }
                Err(error) => {
                    assert_eq!(error, SelectionError::UnknownComparison);
                    assert!(unordered);
                }
            }

            let child = mutate_exact_delta(
                &left_candidate,
                right_index % 2,
                right.clone(),
                id("mutation", left_index * 8 + right_index),
            )
            .expect("two-gene genome");
            assert_eq!(child.genome.genes.len(), 2);

            let (first, second) = crossover_one_point(
                &left_candidate,
                &right_candidate,
                split,
                id("cross-a", left_index * 8 + right_index),
                id("cross-b", left_index * 8 + right_index),
            )
            .expect("equal arity and bounded split");
            assert_eq!(first.genome.genes.len(), 2);
            assert_eq!(second.genome.genes.len(), 2);

            let diversity =
                exact_structural_diversity(&[left_candidate.clone(), right_candidate.clone()]);
            assert_eq!(diversity.candidate_count, 2);
            assert_eq!(diversity.pair_count, 1);

            let mut population = Population::default();
            population.push(left_candidate.clone());
            population.push(right_candidate);
            assert_eq!(population.candidates.len(), 2);

            let mut archive = Archive::default();
            let mut screened = left_report.clone();
            screened.surrogate_stage = Some(Box::new(SurrogateStage {
                name: "proposal".into(),
                lossy: split != 0,
            }));
            assert!(!archive.insert_replayed(screened));
            assert!(archive.reports().is_empty());
            assert!(archive.insert_replayed(left_report));
            assert_eq!(archive.reports().len(), 1);

            let manifest = domain_replay_manifest(
                left_candidate.id.clone(),
                hyperevolution::DomainReplayTarget::Hyperphysics,
                format!("{left_index}-{right_index}"),
            );
            assert_eq!(manifest.candidate, left_candidate.id);
        }
    }
});

/// Check whether strict minimization leaves these scalar representations unordered.
fn values_are_not_ordered(left: &Real, right: &Real) -> bool {
    FitnessValue::Scalar(Box::new(left.clone())).compare_total(
        &FitnessValue::Scalar(Box::new(right.clone())),
        FitnessDirection::Minimize,
    ) == hyperevolution::FitnessComparison::Unknown
}

/// Combine two exact coordinates with a reproducible ID and seed for this ordered pair.
fn candidate(prefix: &str, index: usize, first: &Real, second: &Real) -> Candidate {
    Candidate {
        id: id(prefix, index),
        genome: Genome {
            genes: vec![first.clone(), second.clone()],
        },
        proposal_seed: index as u64,
    }
}

/// Mark the fixture value accepted for precisely the supplied candidate.
fn report(candidate: &Candidate, value: Real) -> FitnessReport {
    FitnessReport {
        candidate: candidate.id.clone(),
        value: FitnessValue::Scalar(Box::new(value)),
        replay: ReplayStatus::Accepted,
        surrogate_stage: None,
        evidence: Vec::new(),
    }
}

/// Generate a nonempty ID from an operator label and a fixture index.
fn id(prefix: &str, index: usize) -> CandidateId {
    CandidateId::new(format!("{prefix}-{index}")).expect("nonempty id")
}

/// Build and verify one instance of each of the eight expected structural kinds in corpus order.
fn representative_values() -> Vec<Real> {
    let pi_squared = &Real::pi() * &Real::pi();
    let values = vec![
        Real::new(Rational::fraction(3, 2).expect("valid rational")),
        Real::pi(),
        Real::e(),
        Real::new(Rational::new(2)).sqrt().expect("positive"),
        Real::new(Rational::new(3)).ln().expect("positive"),
        Real::new(Rational::fraction(1, 5).expect("valid rational")).sin_pi(),
        pi_squared * Real::e(),
        Real::new(Rational::one()).sin(),
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::LogLike,
            StructuralKind::TrigExact,
            StructuralKind::ProductConstant,
            StructuralKind::ComputableOpaque,
        ]
    );
    values
}
