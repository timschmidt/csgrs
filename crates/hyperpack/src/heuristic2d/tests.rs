//! Strictly unresolved endpoints in ranking and partition updates.
use super::*;

/// An addition-formula residual equal to zero, with no current strict sign proof.
fn opaque_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// Both argument orders must retain the symbolic extremum when a rational operand
/// and its algebraically equivalent symbolic neighbor cannot be strictly ordered.
#[test]
fn extrema_preserve_their_defining_expression() {
    let one = Real::one();
    let other = &one + opaque_zero();
    let mut trace = SheetHeuristicTrace2::default();
    for (a, b) in [(&one, &other), (&other, &one)] {
        assert!(leq(a, b).is_none());
        for extent in [min_exact(a, b, &mut trace), max_exact(a, b, &mut trace)] {
            assert!(extent.exact_rational_ref().is_none());
            assert_eq!(positive(&extent), Some(true));
            assert_eq!(lt(&extent, &Real::from(2)), Some(true));
        }
    }
    let overlap =
        exact_interval_overlap_length(&Real::zero(), &other, &one, &Real::from(2), &mut trace);
    assert!(overlap.exact_rational_ref().is_none());
}

/// Contact length is unresolved when the right wall may coincide, even though
/// contact with the left and bottom walls is certified.
#[test]
fn unresolved_contact_is_distinct_from_an_uncontested_partial_sum() {
    let one = Real::one();
    let item = SheetItem2::new(
        ItemId::new("a").unwrap(),
        Rect2::new(one.clone(), one.clone()).unwrap(),
    );
    let free = FreeRect2 {
        x: Real::zero(),
        y: Real::zero(),
        width: one.clone(),
        height: Real::from(2),
    };
    let mut trace = SheetHeuristicTrace2::default();
    for (width, score) in [
        (&one + opaque_zero(), None),
        (one, Some(Real::from(3))),
        (Real::from(2), Some(Real::from(2))),
    ] {
        let bin = SheetBin2::new(Rect2::new(width, Real::from(2)).unwrap());
        assert_eq!(
            maxrects_contact_score(&bin, &item, &free, &[], &mut trace),
            score
        );
    }
}

/// An unresolved width can omit a shelf tail. A proved zero height still rules it out.
#[test]
fn residual_and_ranking_counters_keep_their_own_evidence() {
    let width = Real::one() + opaque_zero();
    let mut trace = SheetHeuristicTrace2::default();
    let mut free = Vec::new();
    for height in [Real::one(), Real::zero()] {
        push_shelf_remainder(
            &mut free,
            &Real::one(),
            &Real::zero(),
            &width,
            &height,
            &mut trace,
        );
    }
    assert!(free.is_empty());
    assert_eq!(trace.undecided_free_rects, 1);
    assert!(!score_pair_better(
        &Real::one(),
        &width,
        &Real::zero(),
        &Real::one(),
        &mut trace
    ));
    assert_eq!(trace.undecided_score_comparisons, 2);
    assert_eq!(trace.undecided_candidate_fits, 0);
}

/// Unknown collinearity can affect the sum only if the projected overlap may be nonzero.
#[test]
fn projected_separation_settles_an_unresolved_alignment() {
    let mut score = Real::from(3);
    assert_eq!(add_edge_contact(&mut score, None, Real::zero), Some(()));
    assert_eq!(add_edge_contact(&mut score, None, Real::one), None);
    assert_eq!(score, Real::from(3));
}
