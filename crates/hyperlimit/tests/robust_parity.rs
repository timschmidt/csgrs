//! Cross-library sign comparisons on finite binary floating-point coordinates.
//!
//! Hyperlimit converts each supplied f64 to its exact represented binary value;
//! expected signs come from robust, with geometry-predicates and (for 2D) apfp
//! comparisons. Agreement is comparative evidence on these fixtures, not a
//! symbolic proof or a universal certificate. Both policies must return
//! certified signs. Nonfinite floating references invalidate a comparison.
//!
//! Fixed controls include boundaries, near boundaries, and a large-coordinate
//! orientation. Four property tests are configured for 512 cases each, over their
//! stated bounded ranges. Neither exhaustive floating-point coverage nor every
//! underflow/overflow regime is claimed.

#[path = "support/certified.rs"]
mod receipt;
#[path = "support/reference.rs"]
mod reference;

use hyperlimit::{
    Point2, Point3, PredicatePolicy, Sign, incircle2, incircle2_evidence, incircle2_with_evidence,
    insphere3, insphere3_evidence, insphere3_with_evidence, orient2, orient3,
};
use proptest::prelude::*;
use receipt::certified;
use robust::{Coord, Coord3D};

/// Binary imports are rational, so both policies must certify the result.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// Convert the first two f64 entries exactly to a Point2; short/nonfinite input panics.
fn point2(values: &[f64]) -> Point2 {
    Point2::try_from_f64_array([values[0], values[1]]).unwrap()
}

/// Convert the first three f64 entries exactly to a Point3; short/nonfinite input panics.
fn point3(values: &[f64]) -> Point3 {
    Point3::try_from_f64_array([values[0], values[1], values[2]]).unwrap()
}

/// Copy two entries into robust coordinates; the slice must contain at least two values.
fn coord2(values: &[f64]) -> Coord<f64> {
    Coord {
        x: values[0],
        y: values[1],
    }
}

/// Copy three entries into robust coordinates; the slice must contain at least three values.
fn coord3(values: &[f64]) -> Coord3D<f64> {
    Coord3D {
        x: values[0],
        y: values[1],
        z: values[2],
    }
}

/// Copy the first two coordinates for geometry-predicates, requiring a long enough slice.
fn array2(values: &[f64]) -> [f64; 2] {
    [values[0], values[1]]
}

/// Copy the first three coordinates for geometry-predicates, requiring a long enough slice.
fn array3(values: &[f64]) -> [f64; 3] {
    [values[0], values[1], values[2]]
}

/// Copy the first two entries into apfp coordinates without changing their f64 values.
fn apfp_coord2(values: &[f64]) -> apfp::geometry::f64::Coord {
    apfp::geometry::f64::Coord::new(values[0], values[1])
}

/// Read the sign of a finite reference determinant, preserving signed zero
/// as geometric zero. Reject NaN and overflow before comparing with Hyperlimit.
fn robust_sign(value: f64) -> Result<Sign, &'static str> {
    let value = reference::finite_reference(value)?;
    Ok(if value > 0.0 {
        Sign::Positive
    } else if value < 0.0 {
        Sign::Negative
    } else {
        Sign::Zero
    })
}

/// A failed reference must never establish parity with a certified zero.
#[test]
fn nonfinite_reference_has_no_sign() {
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(robust_sign(invalid), Err("nonfinite reference determinant"));
    }
    for zero in [0.0, -0.0] {
        assert_eq!(robust_sign(zero), Ok(Sign::Zero));
    }
}

/// Map clockwise/collinear/counterclockwise apfp labels to negative/zero/positive signs.
fn apfp_sign(value: apfp::geometry::Orientation) -> Sign {
    match value {
        apfp::geometry::Orientation::Clockwise => Sign::Negative,
        apfp::geometry::Orientation::CoLinear => Sign::Zero,
        apfp::geometry::Orientation::CounterClockwise => Sign::Positive,
    }
}

/// Compare fixed planar/spatial orientation and lifted-circle/sphere boundary controls.
///
/// Use robust's sign as the reference, geometry-predicates for all four families,
/// and apfp for the two planar families. Decimal expressions first produce f64
/// values; assertions concern those represented inputs rather than ideal decimals.
/// The large-coordinate case belongs only to the orient2 table.
#[test]
fn adaptive_competitors_agree_on_boundaries_and_near_degeneracies() {
    let orient2_cases = [
        ([0.0, 0.0], [1.0, 1.0], [2.0, 2.0]),
        ([-1.0, -1.0], [1.0, 1.0], [0.25, 0.25 + 1.0e-15]),
        (
            [1.0e100, 1.0e100],
            [1.0e100 + 1.0e85, 1.0e100],
            [1.0e100, 1.0e100 + 1.0e85],
        ),
    ];
    for (a, b, c) in orient2_cases {
        let expected = robust_sign(robust::orient2d(coord2(&a), coord2(&b), coord2(&c)))
            .expect("invalid robust reference");
        assert_eq!(
            robust_sign(geometry_predicates::orient2d(a, b, c)),
            Ok(expected),
        );
        assert_eq!(
            apfp_sign(apfp::geometry::f64::orient2d(
                &apfp_coord2(&a),
                &apfp_coord2(&b),
                &apfp_coord2(&c),
            )),
            expected,
        );
        let [a, b, c] = [a, b, c].map(|row| point2(&row));
        for policy in POLICIES {
            assert_eq!(certified(orient2(&a, &b, &c, policy)), expected);
        }
    }

    let incircle_cases = [
        ([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]),
        ([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0 + 1.0e-15]),
        ([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0 - 1.0e-15]),
    ];
    for (a, b, c, d) in incircle_cases {
        let expected = robust_sign(robust::incircle(
            coord2(&a),
            coord2(&b),
            coord2(&c),
            coord2(&d),
        ))
        .expect("invalid robust reference");
        assert_eq!(
            robust_sign(geometry_predicates::incircle(a, b, c, d)),
            Ok(expected),
        );
        assert_eq!(
            apfp_sign(apfp::geometry::f64::incircle(
                &apfp_coord2(&a),
                &apfp_coord2(&b),
                &apfp_coord2(&c),
                &apfp_coord2(&d),
            )),
            expected,
        );
        let [a, b, c, d] = [a, b, c, d].map(|row| point2(&row));
        let evidence = incircle2_evidence(&a, &b, &c);
        for policy in POLICIES {
            assert_eq!(certified(incircle2(&a, &b, &c, &d, policy)), expected);
            assert_eq!(
                certified(incircle2_with_evidence(&evidence, &d, policy)),
                expected
            );
        }
    }

    let orient3_cases = [
        (
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.25, 0.25, 0.0],
        ),
        (
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.25, 0.25, 1.0e-15],
        ),
    ];
    for (a, b, c, d) in orient3_cases {
        let expected = robust_sign(robust::orient3d(
            coord3(&a),
            coord3(&b),
            coord3(&c),
            coord3(&d),
        ))
        .expect("invalid robust reference");
        assert_eq!(
            robust_sign(geometry_predicates::orient3d(a, b, c, d)),
            Ok(expected),
        );
        let [a, b, c, d] = [a, b, c, d].map(|row| point3(&row));
        for policy in POLICIES {
            assert_eq!(certified(orient3(&a, &b, &c, &d, policy)), expected);
        }
    }

    let sphere = (
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
    );
    for e in [[0.0, -1.0, 0.0], [0.0, -1.0 + 1.0e-15, 0.0]] {
        let (a, b, c, d) = sphere;
        let expected = robust_sign(robust::insphere(
            coord3(&a),
            coord3(&b),
            coord3(&c),
            coord3(&d),
            coord3(&e),
        ))
        .expect("invalid robust reference");
        assert_eq!(
            robust_sign(geometry_predicates::insphere(a, b, c, d, e)),
            Ok(expected),
        );
        let [a, b, c, d, e] = [a, b, c, d, e].map(|row| point3(&row));
        let evidence = insphere3_evidence(&a, &b, &c, &d);
        for policy in POLICIES {
            assert_eq!(certified(insphere3(&a, &b, &c, &d, &e, policy)), expected);
            assert_eq!(
                certified(insphere3_with_evidence(&evidence, &e, policy)),
                expected
            );
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    /// Compare 2D orientation signs across all four libraries for six coordinates in `[-1e6,1e6)`.
    #[test]
    fn orient2d_matches_shewchuk_adaptive_predicate(
        coordinates in prop::collection::vec(-1.0e6_f64..1.0e6, 6)
    ) {
        let a = point2(&coordinates[0..2]);
        let b = point2(&coordinates[2..4]);
        let c = point2(&coordinates[4..6]);
        let expected = robust_sign(robust::orient2d(
            coord2(&coordinates[0..2]),
            coord2(&coordinates[2..4]),
            coord2(&coordinates[4..6]),
        )).expect("invalid robust reference");
        prop_assert_eq!(
            robust_sign(geometry_predicates::orient2d(
                array2(&coordinates[0..2]),
                array2(&coordinates[2..4]),
                array2(&coordinates[4..6]),
            )),
            Ok(expected),
        );
        prop_assert_eq!(
            apfp_sign(apfp::geometry::f64::orient2d(
                &apfp_coord2(&coordinates[0..2]),
                &apfp_coord2(&coordinates[2..4]),
                &apfp_coord2(&coordinates[4..6]),
            )),
            expected,
        );
        for policy in POLICIES {
            prop_assert_eq!(certified(orient2(&a, &b, &c, policy)), expected);
        }
    }

    /// Compare 3D orientation signs with robust and geometry-predicates for twelve coordinates in `[-1e4,1e4)`.
    #[test]
    fn orient3d_matches_shewchuk_adaptive_predicate(
        coordinates in prop::collection::vec(-1.0e4_f64..1.0e4, 12)
    ) {
        let a = point3(&coordinates[0..3]);
        let b = point3(&coordinates[3..6]);
        let c = point3(&coordinates[6..9]);
        let d = point3(&coordinates[9..12]);
        let expected = robust_sign(robust::orient3d(
            coord3(&coordinates[0..3]),
            coord3(&coordinates[3..6]),
            coord3(&coordinates[6..9]),
            coord3(&coordinates[9..12]),
        )).expect("invalid robust reference");
        prop_assert_eq!(
            robust_sign(geometry_predicates::orient3d(
                array3(&coordinates[0..3]),
                array3(&coordinates[3..6]),
                array3(&coordinates[6..9]),
                array3(&coordinates[9..12]),
            )),
            Ok(expected),
        );
        for policy in POLICIES {
            prop_assert_eq!(certified(orient3(&a, &b, &c, &d, policy)), expected);
        }
    }

    /// Compare raw incircle signs across all four libraries for eight coordinates in `[-1e3,1e3)`.
    #[test]
    fn incircle2d_matches_shewchuk_adaptive_predicate(
        coordinates in prop::collection::vec(-1.0e3_f64..1.0e3, 8)
    ) {
        let a = point2(&coordinates[0..2]);
        let b = point2(&coordinates[2..4]);
        let c = point2(&coordinates[4..6]);
        let d = point2(&coordinates[6..8]);
        let expected = robust_sign(robust::incircle(
            coord2(&coordinates[0..2]),
            coord2(&coordinates[2..4]),
            coord2(&coordinates[4..6]),
            coord2(&coordinates[6..8]),
        )).expect("invalid robust reference");
        prop_assert_eq!(
            robust_sign(geometry_predicates::incircle(
                array2(&coordinates[0..2]),
                array2(&coordinates[2..4]),
                array2(&coordinates[4..6]),
                array2(&coordinates[6..8]),
            )),
            Ok(expected),
        );
        prop_assert_eq!(
            apfp_sign(apfp::geometry::f64::incircle(
                &apfp_coord2(&coordinates[0..2]),
                &apfp_coord2(&coordinates[2..4]),
                &apfp_coord2(&coordinates[4..6]),
                &apfp_coord2(&coordinates[6..8]),
            )),
            expected,
        );
        let evidence = incircle2_evidence(&a, &b, &c);
        for policy in POLICIES {
            prop_assert_eq!(certified(incircle2(&a, &b, &c, &d, policy)), expected);
            prop_assert_eq!(certified(incircle2_with_evidence(&evidence, &d, policy)), expected);
        }
    }

    /// Compare raw insphere signs with robust and geometry-predicates for fifteen coordinates in `[-100,100)`.
    #[test]
    fn insphere3d_matches_shewchuk_adaptive_predicate(
        coordinates in prop::collection::vec(-100.0_f64..100.0, 15)
    ) {
        let a = point3(&coordinates[0..3]);
        let b = point3(&coordinates[3..6]);
        let c = point3(&coordinates[6..9]);
        let d = point3(&coordinates[9..12]);
        let e = point3(&coordinates[12..15]);
        let expected = robust_sign(robust::insphere(
            coord3(&coordinates[0..3]),
            coord3(&coordinates[3..6]),
            coord3(&coordinates[6..9]),
            coord3(&coordinates[9..12]),
            coord3(&coordinates[12..15]),
        )).expect("invalid robust reference");
        prop_assert_eq!(
            robust_sign(geometry_predicates::insphere(
                array3(&coordinates[0..3]),
                array3(&coordinates[3..6]),
                array3(&coordinates[6..9]),
                array3(&coordinates[9..12]),
                array3(&coordinates[12..15]),
            )),
            Ok(expected),
        );
        let evidence = insphere3_evidence(&a, &b, &c, &d);
        for policy in POLICIES {
            prop_assert_eq!(certified(insphere3(&a, &b, &c, &d, &e, policy)), expected);
            prop_assert_eq!(certified(insphere3_with_evidence(&evidence, &e, policy)), expected);
        }
    }
}
