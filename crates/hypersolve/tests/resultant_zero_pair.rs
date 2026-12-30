//! Distinguish the scalar empty determinant from a common-factor certificate.
use hyperreal::Real;
use hypersolve::UnivariateSubresultantChainError::BothPolynomialsZero;
use hypersolve::{
    UnivariateResultantError, UnivariateResultantPairInput,
    UnivariateResultantPairOutcome as Outcome, resultant_univariate_polynomials,
    schedule_univariate_resultant_pairs, subresultant_chain_univariate_polynomials,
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
    let rows = [
        (&zero[..], &zero[..1]),
        (&unit[..], &zero[..]),
        (&zero[..], &unit[..]),
        (&linear[..], &zero[..]),
        (&zero[..], &linear[..]),
        (&zero[..0], &zero[..]),
    ];
    let inputs = rows
        .iter()
        .enumerate()
        .map(|(i, (left, right))| UnivariateResultantPairInput {
            pair_index: 90 + i,
            left_coefficients: left.to_vec(),
            right_coefficients: right.to_vec(),
        })
        .collect::<Vec<_>>();
    let batch = schedule_univariate_resultant_pairs(&inputs, -64).unwrap();
    assert_eq!(batch.pairs.len(), inputs.len());
    for (pair, input) in batch.pairs.iter().zip(inputs) {
        assert_eq!(pair.pair_index, input.pair_index);
        match (pair.pair_index, &pair.outcome) {
            (
                90,
                Outcome::SubresultantChainError {
                    resultant,
                    error: BothPolynomialsZero,
                },
            )
            | (91 | 92, Outcome::CertifiedCoprime(resultant)) => {
                assert_eq!(resultant.resultant, Real::one());
                assert_eq!(resultant.sylvester_dimension, 0);
            }
            (93 | 94, Outcome::CertifiedCommonFactor { resultant, chain }) => {
                assert_eq!(resultant.resultant, Real::zero());
                assert_eq!(chain.last_nonzero, linear);
            }
            (95, Outcome::ResultantError(UnivariateResultantError::EmptyPolynomial)) => {}
            _ => panic!("unexpected pair {pair:?}"),
        }
    }
    assert_eq!(batch.certified_coprime_pairs(), 2);
    assert_eq!(batch.certified_common_factor_pairs(), 2);
    assert_eq!(batch.unresolved_pairs(), 2);
    assert!(!batch.all_classified());
}

/// A replacement with the same label and length must invalidate the
/// previous classification. Removing it leaves a valid empty schedule.
#[test]
fn summary_tracks_replaced_evidence() {
    let mut inputs = [UnivariateResultantPairInput {
        pair_index: 4,
        left_coefficients: vec![Real::one()],
        right_coefficients: vec![Real::from(2)],
    }];
    let mut batch = schedule_univariate_resultant_pairs(&inputs, -64).unwrap();
    assert!(batch.all_classified());
    assert_eq!(batch.certified_coprime_pairs(), 1);
    inputs[0].left_coefficients.clear();
    let mut invalid = schedule_univariate_resultant_pairs(&inputs, -64).unwrap();
    batch.pairs[0] = invalid.pairs.remove(0);
    assert!(!batch.all_classified());
    assert_eq!(batch.unresolved_pairs(), 1);
    assert_eq!(batch.certified_coprime_pairs(), 0);
    assert_eq!(batch.certified_common_factor_pairs(), 0);
    batch.pairs.clear();
    assert!(batch.all_classified());
    assert_eq!(
        batch,
        schedule_univariate_resultant_pairs(&[], -64).unwrap()
    );
}

/// Constant inputs bypass matrix work. The schedule must still poll
/// cancellation and retain the enclosing scope's first denial, even
/// for an empty request. A fresh zero-unit budget admits both cases.
#[test]
fn scalar_schedule_checks_the_enclosing_work_scope() {
    use hypersolve::{
        UnivariateResultantScheduleError::WorkDenied,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
        },
    };
    let inputs = [UnivariateResultantPairInput {
        pair_index: 4,
        left_coefficients: vec![Real::one()],
        right_coefficients: vec![Real::from(2)],
    }];
    for pairs in [&inputs[..], &inputs[..0]] {
        let run = || schedule_univariate_resultant_pairs(pairs, -64);
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            let Err(WorkDenied(receipt)) = run() else {
                panic!("missing cancellation receipt")
            };
            assert_eq!(receipt.kind(), WorkKind::Cancellation);
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let exhausted = with_budget(WorkBudget::ZERO, || {
            let first = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert_eq!(run(), Err(WorkDenied(first)));
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = with_budget(WorkBudget::ZERO, run).result.unwrap().unwrap();
        assert_eq!(retry.certified_coprime_pairs(), pairs.len());
        assert!(retry.all_classified());
    }
}

/// The scalar, power and determinant paths must expose the same first denial
/// as the chain, even when the caller inspects them inside the stopped scope.
#[test]
fn direct_eliminations_retain_the_first_denial() {
    use hypersolve::{
        UnivariateResultantError::WorkDenied as ResultantStopped,
        UnivariateSubresultantChainError::WorkDenied as ChainStopped,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
        },
    };
    let unit = [Real::one()];
    let two = [Real::from(2)];
    let square = [-1, 0, 1].map(Real::from);
    let factor = [-1, 1].map(Real::from);
    for (left, right, expected, common) in [
        (&unit[..], &two[..], 1, false),
        (&square[..], &two[..], 4, false),
        (&two[..], &square[..], 4, false),
        (&square[..], &factor[..], 0, true),
    ] {
        let resultant = || resultant_univariate_polynomials(left, right, -64);
        let chain = || subresultant_chain_univariate_polynomials(left, right, -64);
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            let Err(ResultantStopped(first)) = resultant() else {
                panic!("missing direct cancellation receipt")
            };
            assert_eq!(first.kind(), WorkKind::Cancellation);
            assert_eq!(chain(), Err(ChainStopped(first)));
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let exhausted = with_budget(WorkBudget::ZERO, || {
            let first = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert_eq!(resultant(), Err(ResultantStopped(first)));
            assert_eq!(chain(), Err(ChainStopped(first)));
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        with_budget(WorkBudget::ZERO, || {
            assert_eq!(resultant().unwrap().resultant, Real::from(expected));
            assert_eq!(chain().unwrap().has_nonconstant_common_factor, common);
        })
        .result
        .unwrap();
    }
}
