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
