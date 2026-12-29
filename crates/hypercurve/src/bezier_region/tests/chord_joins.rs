//! Evidence required before a region publishes an offset span or a connector.

use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{BezierAlgebraicChord2, PredicatePolicy, evaluate_under};

/// A retained translation from the origin to (1,0) with qualified evidence.
pub(super) fn selected_start() -> CurvePoint2 {
    let transform = crate::Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::one(),
        Real::zero(),
    )
    .unwrap();
    crate::BezierSimilarityPoint2::from_retained_policy(
        p(0, 0).into(),
        transform,
        &CurveContext::APPROXIMATE_512,
    )
    .unwrap()
    .into()
}

/// Append the eastward bevel from (1,0) to (3,0) or a diagonal to (3,1).
/// The supplied axis and distinctness proofs are independent of the cut.
fn join(
    fragments: &mut Vec<BezierSplitFragment2>,
    start: &CurvePoint2,
    diagonal: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    append_exact_algebraic_line_join(
        fragments,
        start,
        &p(3, i32::from(diagonal)).into(),
        (!diagonal).then_some(BezierAlgebraicChordAxisDirection2::PositiveX),
        diagonal.then_some((crate::Axis2::X, true)),
        true,
        [false; 2],
        policy,
    )
}

/// Both directed join shortcuts consume the endpoint even when the
/// coordinate sign and distinctness are known in advance.
#[test]
fn join_replays_selected_endpoint() {
    let point = selected_start();
    let policy = CurveContext::APPROXIMATE_512;
    for diagonal in [false, true] {
        let mut fragments = Vec::new();
        let observation = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            decided_ok(join(&mut fragments, &point, diagonal, &policy))
        });
        assert_eq!(
            observation.certainty(),
            CurveCertainty::Approximate512Consumed
        );
        let [BezierSplitFragment2::AlgebraicChord(chord)] = fragments.as_slice() else {
            panic!("expected one retained connector")
        };
        assert_eq!(chord.policy(), policy);
        assert_eq!(chord.start(), &point);
        assert_eq!(chord.end().coordinates(), Some(&p(3, i32::from(diagonal))));
    }
}

/// Withdrawing permission for the selected cut must leave the output unchanged.
#[test]
fn strict_join_does_not_append() {
    for diagonal in [false, true] {
        let mut fragments = Vec::new();
        let policy = CurveContext::APPROXIMATE_512;
        let point = selected_start();
        assert_eq!(
            policy.strict_predicate_pass(|| join(&mut fragments, &point, diagonal, &policy)),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        );
        assert!(fragments.is_empty());
    }
}

/// A represented join cannot publish a segment once work has been refused.
#[test]
fn join_preserves_denial_then_retries() {
    let mut fragments = Vec::new();
    let start = p(1, 0).into();
    let policy = CurveContext::STRICT;
    after_denial(|| {
        assert_eq!(
            join(&mut fragments, &start, false, &policy),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        );
        assert!(fragments.is_empty());
    });
    decided_ok(join(&mut fragments, &start, false, &policy));
    assert!(matches!(
        fragments.as_slice(),
        [BezierSplitFragment2::Materialized { .. }]
    ));
}

/// A qualified horizontal chord with represented endpoints.
pub(super) fn qualified_chord() -> BezierAlgebraicChord2 {
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        let policy = CurveContext::APPROXIMATE_512;
        policy.observe_approximate_512();
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            p(1, 0).into(),
            p(3, 0).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap()
    })
    .into_unverified()
}

/// The native shortcut shifts a unit to the left and retains the source receipt.
#[test]
fn native_span_replays_chord() {
    let source = qualified_chord();
    let policy = CurveContext::APPROXIMATE_512;
    let build = || exact_offset_span_from_algebraic_chord(&source, &Real::one(), &policy);
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || decided_ok(build()));
    assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
    let span = outcome.into_unverified();
    assert_eq!(span.offset_start.coordinates(), Some(&p(1, 1)));
    assert_eq!(span.offset_end.coordinates(), Some(&p(3, 1)));
    assert!(matches!(
        policy.strict_predicate_pass(build),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    assert!(matches!(
        exact_offset_span_from_algebraic_chord(&source, &Real::one(), &CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Denial precedes the native line offset even when the direction is cardinal.
#[test]
fn native_span_preserves_denial_then_retries() {
    let policy = CurveContext::STRICT;
    let source = decided_ok(BezierAlgebraicChord2::try_new(
        p(1, 0).into(),
        p(3, 0).into(),
        &policy,
    ));
    let build = || exact_offset_span_from_algebraic_chord(&source, &Real::one(), &policy);
    after_denial(|| {
        assert!(matches!(
            build(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    let span = decided_ok(build());
    assert_eq!(span.offset_start.coordinates(), Some(&p(1, 1)));
    assert_eq!(span.offset_end.coordinates(), Some(&p(3, 1)));
}

/// The selected endpoint may also be the end. Exercise both the
/// distinctness shortcut and a full comparison on the same pair.
#[test]
fn join_replays_second_endpoint() {
    let point = selected_start();
    let policy = CurveContext::APPROXIMATE_512;
    for distinct in [true, false] {
        let mut fragments = Vec::new();
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            append_exact_algebraic_line_join(
                &mut fragments,
                &p(-2, 0).into(),
                &point,
                None,
                None,
                distinct,
                [false; 2],
                &policy,
            )
        });
        assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
        decided_ok(result.into_unverified());
        let [BezierSplitFragment2::AlgebraicChord(chord)] = fragments.as_slice() else {
            panic!("expected one selected connector")
        };
        assert_eq!(chord.end(), &point);
        assert_eq!(chord.policy(), policy);
    }
}

/// Equal endpoints need no connector. Even an identity comparison must
/// record the qualified selection and respect a refused work scope.
#[test]
fn coincident_join_produces_no_fragment() {
    let point = selected_start();
    let policy = CurveContext::APPROXIMATE_512;
    let mut fragments = Vec::new();
    let mut append = || {
        append_exact_algebraic_line_join(
            &mut fragments,
            &point,
            &point,
            None,
            None,
            false,
            [false; 2],
            &policy,
        )
    };
    after_denial(|| {
        assert_eq!(
            append(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        );
    });
    let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, append);
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    decided_ok(result.into_unverified());
    assert!(fragments.is_empty());
}
