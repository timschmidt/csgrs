//! Replay original construction evidence even after the cuts have been ordered.

use super::chord_builders::required_replay;
use super::chord_pair_replay::qualified_horizontal;
use super::*;
use crate::test_support::decided_ok;

/// Reuse of the complete interval still relies on the chart's construction.
#[test]
fn certified_restriction_replays_complete_chord() {
    let source = qualified_horizontal();
    let chart = crate::curve_support::CurveSupport2::Line(source.clone());
    let range = CurveParameterRange2::new_validated(
        CurveParameter2::from_algebraic_chord(source.start_parameter()),
        CurveParameter2::from_algebraic_chord(source.end_parameter()),
    );
    for reversed in [false, true] {
        let restrict =
            |policy: &CurveContext| chart.restrict_certified(range.clone(), None, reversed, policy);
        let BezierSplitFragment2::AlgebraicChord(piece) =
            required_replay(|| restrict(&CurveContext::APPROXIMATE_512))
        else {
            panic!("lost chord")
        };
        let expected = if reversed {
            (source.end(), source.start())
        } else {
            (source.start(), source.end())
        };
        assert_eq!((piece.start(), piece.end()), expected);
        assert_eq!(piece.policy(), CurveContext::APPROXIMATE_512);
        assert!(matches!(
            restrict(&CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
    }
}

/// Check traversal separately from the preserved ascending parameter
/// interval, then try to reuse both the result and the inputs strictly.
fn check_circle_range(
    source: &BezierAlgebraicCuspSemicircleFragment2,
    lo: &BezierAlgebraicCuspSemicircleParameter2,
    hi: &BezierAlgebraicCuspSemicircleParameter2,
) {
    let chart = crate::curve_support::CurveSupport2::Circle(source.clone());
    let range = CurveParameterRange2::new_validated(
        CurveParameter2::from_algebraic_cusp(lo.clone()),
        CurveParameter2::from_algebraic_cusp(hi.clone()),
    );
    for reversed in [false, true] {
        let restrict =
            |policy: &CurveContext| chart.restrict_certified(range.clone(), None, reversed, policy);
        let BezierSplitFragment2::AlgebraicCuspSemicircle(piece) =
            required_replay(|| restrict(&CurveContext::APPROXIMATE_512))
        else {
            panic!("lost semicircle")
        };
        assert!(piece.start_parameter().shares_exact_evidence(lo));
        assert!(piece.end_parameter().shares_exact_evidence(hi));
        assert_eq!(piece.is_reversed(), reversed);
        assert!(matches!(
            piece.validate_policy(&CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
        assert!(matches!(
            restrict(&CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
    }
}

/// Neither exact scalar cuts nor a whole-chart shortcut remove a qualified frame.
#[test]
fn certified_restriction_replays_circle_frame() {
    let source = BezierAlgebraicCuspSemicircleFragment2::full(
        super::cusp_center::qualified_center_circle(),
        &CurveContext::APPROXIMATE_512,
    )
    .unwrap();
    for end in [
        source.end_parameter().clone(),
        BezierAlgebraicCuspSemicircleParameter2::Exact(r!(1 / 2)),
    ] {
        check_circle_range(&source, source.start_parameter(), &end);
    }
}

/// The exact frame is independent of the qualified quarter-circle map.
/// Its image of t=1/3 is the interior cut 1/4 in the semicircle chart.
#[test]
fn certified_restriction_replays_mapped_cut() {
    let policy = CurveContext::APPROXIMATE_512;
    let source = BezierAlgebraicCuspSemicircleFragment2::full(
        general_analytic_circle_overlap(&CurveContext::STRICT).0,
        &CurveContext::STRICT,
    )
    .unwrap();
    let overlap = super::overlap_replay::qualified_overlap();
    let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy));
    assert_eq!(decided_ok(cut.scalar_value(&policy)), Some(r!(1 / 4)));
    for (lo, hi) in [
        (source.start_parameter(), &cut),
        (&cut, source.end_parameter()),
    ] {
        check_circle_range(&source, lo, hi);
    }
}
