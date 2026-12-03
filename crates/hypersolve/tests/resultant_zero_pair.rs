//! Distinguish the scalar empty determinant from a common-factor certificate.
use hyperreal::Real;
use hypersolve::UnivariateSubresultantChainError::BothPolynomialsZero;
use hypersolve::{
    UnivariateResultantPairInput, UnivariateResultantPairStatus as Status,
    resultant_univariate_polynomials, schedule_univariate_resultant_pairs,
    subresultant_chain_univariate_polynomials,
};

/// Padded zero inputs have an empty Sylvester determinant and no last nonzero remainder.
#[test]
fn two_zero_polynomials_have_no_last_nonzero_member() {
    let zero = [Real::zero(), Real::zero(), Real::zero()];
    let report = resultant_univariate_polynomials(&zero[..1], &zero, -64).unwrap();
    assert_eq!(report.sylvester_dimension, 0);
    assert_eq!(report.resultant, Real::one());
    assert!(report.determinant.is_none());
    assert_eq!(
        subresultant_chain_univariate_polynomials(&zero[..1], &zero, -64),
        Err(BothPolynomialsZero)
    );
}

/// In one batch, a zero polynomial paired with a unit is coprime, one paired with
/// x−1 retains that factor, and two zeros cannot supply a last nonzero member.
#[test]
fn batch_never_certifies_two_zero_polynomials_as_coprime() {
    let zero = [Real::zero(), Real::zero()];
    let unit = [Real::from(-3)];
    let linear = [Real::from(-1), Real::one()];
    let pairs = [
        (&zero[..], &zero[..1], Status::SubresultantChainError),
        (&unit[..], &zero[..], Status::CertifiedCoprime),
        (&zero[..], &unit[..], Status::CertifiedCoprime),
        (&linear[..], &zero[..], Status::CertifiedCommonFactor),
        (&zero[..], &linear[..], Status::CertifiedCommonFactor),
        (&zero[..0], &zero[..], Status::ResultantError),
    ];
    let inputs = pairs
        .iter()
        .enumerate()
        .map(|(i, (left, right, _))| UnivariateResultantPairInput {
            pair_index: 90 + i,
            left_coefficients: left.to_vec(),
            right_coefficients: right.to_vec(),
        })
        .collect::<Vec<_>>();
    let batch = schedule_univariate_resultant_pairs(&inputs, -64);
    assert_eq!(batch.pairs.len(), inputs.len());
    for ((pair, input), (_, _, status)) in batch.pairs.iter().zip(inputs).zip(pairs) {
        assert_eq!(pair.pair_index, input.pair_index);
        assert_eq!(pair.status, status);
        if status == Status::CertifiedCommonFactor {
            assert_eq!(
                pair.subresultant_chain.as_ref().unwrap().last_nonzero,
                linear
            );
        }
    }
    assert!(batch.pairs[0].subresultant_chain.is_none());
    assert_eq!(batch.pairs[0].subresultant_error, Some(BothPolynomialsZero));
    assert_eq!(
        batch.pairs[0].resultant.as_ref().unwrap().resultant,
        Real::one()
    );
    assert_eq!(batch.certified_coprime_pairs, 2);
    assert_eq!(batch.certified_common_factor_pairs, 2);
    assert_eq!(batch.unresolved_pairs, 2);
    assert!(!batch.all_classified());
}
