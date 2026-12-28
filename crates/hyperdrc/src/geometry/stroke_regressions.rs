//! Exact expectations for straight butt-ended strokes over binary64 input.

use super::{line_polygon, polygon_to_profile, transform_polygon};
use crate::{Scalar, scalar::try_compare};

/// A horizontal unit-width strip has area equal to its length.
#[test]
fn displacement_squares_can_underflow() {
    for x in [f64::from_bits(1), 1e-200] {
        let p = line_polygon([0., 0.], [x, 0.], 1.).unwrap();
        assert_eq!(p.try_area().unwrap(), Scalar::try_from(x).unwrap());
    }
}

/// Subtracting opposite extrema can overflow before either squaring or normalization.
#[test]
fn opposite_extremes_keep_their_full_strip() {
    let x = Scalar::try_from(f64::MAX).unwrap();
    let p = line_polygon([-f64::MAX, 0.], [f64::MAX, 0.], 2.).unwrap();
    assert_eq!(p.try_area().unwrap(), &x * Scalar::from(4));
    assert_eq!(
        p.try_bounds().unwrap(),
        Some([-x.clone(), (-1).into(), x, 1.into()])
    );
}

/// A tiny positive width can disappear from both sides of a finite drawing.
#[test]
fn half_width_escapes_binary64() {
    let tiny = f64::from_bits(1);
    let p = line_polygon([0., 0.], [1., 0.], tiny).unwrap();
    assert_eq!(p.try_area().unwrap(), Scalar::try_from(tiny).unwrap());
}

/// A diagonal has irrational unit normal components. Probe the exact
/// straight side before and after reversal, then transport the stroke.
#[test]
fn diagonal_exact_offsets_and_reversal() {
    let root = Scalar::from(2).sqrt().unwrap();
    let half = crate::scalar::half(&root);
    let a = [0., 0.];
    let b = [2., 2.];
    for (start, end) in [(a, b), (b, a)] {
        let p = line_polygon(start, end, 2.).unwrap();
        assert_eq!(
            try_compare(&p.try_area().unwrap(), &(&root * Scalar::from(4))),
            Ok(std::cmp::Ordering::Equal)
        );
        let profile = polygon_to_profile(p.clone(), None);
        assert_eq!(
            profile.classify_xy(Scalar::one() - &half, Scalar::one() + &half),
            Ok(hypercurve::RegionPointLocation::Boundary)
        );
        let placed = transform_polygon(&p, [4., 2.], 90.);
        assert_eq!(
            try_compare(&placed.try_area().unwrap(), &(&root * Scalar::from(4))),
            Ok(std::cmp::Ordering::Equal)
        );
    }
}

/// Construction in a denied scope must not become usable later.
#[test]
fn denied_stroke_and_fresh_retry() {
    let make = || line_polygon([0., 0.], [3., 4.], 2.).unwrap();
    let mut out = None;
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            out = Some(make());
        },
    );
    assert!(result.result.is_err());
    assert!(out.unwrap().try_area().is_err());
    assert_eq!(make().try_area().unwrap(), Scalar::from(10));
}

/// Keep the display winding and starting corner of horizontal strokes.
#[test]
fn report_starts_on_the_left_and_closes() {
    let p = line_polygon([0., 0.], [3., 0.], 2.).unwrap();
    let coords: Vec<_> = p.exterior().coords().map(|p| [p.x, p.y]).collect();
    assert_eq!(coords, [[0., 1.], [3., 1.], [3., -1.], [0., -1.], [0., 1.]]);
}

/// Distinct chord samples can have a displacement whose square vanishes.
/// Preserve each retained segment even when its normal cannot be drawn.
#[test]
fn sampled_strokes_keep_small_displacements_and_widths() {
    for (x, width) in [(1e-200, 1.), (1e200, 1.), (1., f64::from_bits(1))] {
        let controls = [[0., 0.], [x, 0.], [2. * x, 0.], [3. * x, 0.]];
        let path = super::bezier_line_polygons(&controls, width, 4);
        assert_eq!(path.len(), 4);
        let area = path.iter().fold(Scalar::zero(), |total, part| {
            total + part.try_area().unwrap()
        });
        assert_eq!(
            area,
            Scalar::try_from(3. * x).unwrap() * Scalar::try_from(width).unwrap()
        );
    }
}

/// Check the four dyadic chord areas and all native extents independently.
fn check_chord_width(x: f64, width: f64) {
    let controls = [[0., 0.], [x, 0.], [2. * x, 0.], [3. * x, 0.]];
    let path = super::bezier_line_polygons(&controls, width, 4);
    assert_eq!(path.len(), 4);
    let step = Scalar::try_from(0.75 * x).unwrap();
    let width = Scalar::try_from(width).unwrap();
    let half = crate::scalar::half(&width);
    for (i, strip) in path.iter().enumerate() {
        let left = &step * Scalar::from(i as i32);
        assert_eq!(strip.try_area().unwrap(), &step * &width);
        assert_eq!(
            strip.try_bounds().unwrap(),
            Some([left.clone(), -half.clone(), &left + &step, half.clone()])
        );
    }
}

/// A nonzero subnormal squared length loses relative precision.
#[test]
fn sampled_chords_retain_width_after_gradual_underflow() {
    check_chord_width(1.5 * 2_f64.powi(-537), 2.);
}

/// Half of three units in the last place rounds to two in binary64.
#[test]
fn sampled_chords_retain_odd_subnormal_width() {
    check_chord_width(1., f64::from_bits(3));
}
