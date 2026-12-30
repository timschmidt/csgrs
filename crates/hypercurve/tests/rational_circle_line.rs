//! A straight image may visit an intersection at a nonlinear parameter or
//! several times. Check both authored charts before using their splits.

/// Exact literals and certified public-operation receipts.
#[macro_use]
mod support;

use hypercurve::{Curve2, CurvePoint2, Point2, PredicatePolicy, RationalBezier2, Real};
use std::cmp::Ordering;
use support::IntoCertified;

/// Intersect ((1−t²)/(1+t²), 2t/(1+t²)) with x = 3/5. The only point
/// in this quadrant is (3/5, 4/5) at t = 1/2. Check every preimage of
/// the point on the vertical curve, irrespective of contact enumeration order.
fn check_vertical(ordinates: Vec<Real>, weights: Vec<Real>, expected: &[Real]) {
    let point = CurvePoint2::from(pt!(r!(3 / 5), r!(4 / 5)));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (swapped, reversed) in [(false, false), (true, false), (false, true), (true, true)] {
            let circle = Curve2::try_from(
                RationalBezier2::try_new(
                    vec![pt!(1, 0), pt!(1, 1), pt!(0, 1)],
                    vec![r!(1), r!(1), r!(2)],
                )
                .unwrap(),
            )
            .unwrap();
            let vertical = Curve2::try_from(
                RationalBezier2::try_new(
                    ordinates
                        .iter()
                        .map(|y| pt!(r!(3 / 5), y.clone()))
                        .collect(),
                    weights.clone(),
                )
                .unwrap(),
            )
            .unwrap();
            let vertical = if reversed {
                vertical.reversed().unwrap()
            } else {
                vertical
            };
            let (a, b) = if swapped {
                (&vertical, &circle)
            } else {
                (&circle, &vertical)
            };
            support::under(&policy, || -> hypercurve::ExactCurveResult<()> {
                let result = a.intersect_curve(b)?;
                assert!(result.is_complete(), "{:?}", result.blockers());
                assert!(result.overlaps().is_empty() && result.parameter_components().is_empty());
                assert_eq!(result.contacts().len(), expected.len(), "swapped={swapped}");
                let mut remaining = expected
                    .iter()
                    .map(|u| if reversed { Real::one() - u } else { u.clone() })
                    .collect::<Vec<_>>();
                for contact in result.contacts() {
                    let (arc, line) = if swapped {
                        (contact.second(), contact.first())
                    } else {
                        (contact.first(), contact.second())
                    };
                    assert!(contact.is_certified_transverse());
                    assert!(contact.point().coincides_with(&point)?);
                    let t = arc.parameter()?;
                    assert_eq!(t.compare(&r!(1 / 2).into())?, Ordering::Equal);
                    assert!(circle.point_at(&t)?.coincides_with(&point)?);
                    let u = line.parameter()?;
                    assert!(
                        vertical.point_at(&u)?.coincides_with(&point)?,
                        "wrong line parameter {u:?} swapped={swapped}"
                    );
                    let mut found = None;
                    for (i, want) in remaining.iter().enumerate() {
                        if u.compare(&want.clone().into())? == Ordering::Equal {
                            found = Some(i);
                            break;
                        }
                    }
                    remaining.swap_remove(found.expect("distinct authored visit"));
                }
                assert!(remaining.is_empty());

                // Repeat after circular support recognition. Each distinct
                // source parameter must cut its own curve exactly once.
                let topology = a.intersection_topology(b)?;
                assert!(topology.result().is_complete());
                assert_eq!(topology.result().contacts().len(), expected.len());
                let (arc_pieces, line_pieces) = if swapped {
                    (topology.second(), topology.first())
                } else {
                    (topology.first(), topology.second())
                };
                assert_eq!(arc_pieces.len(), 2);
                assert_eq!(line_pieces.len(), expected.len() + 1);
                for (source, pieces) in [(&circle, arc_pieces), (&vertical, line_pieces)] {
                    assert!(pieces[0].start().coincides_with(&source.start())?);
                    assert!(pieces.last().unwrap().end().coincides_with(&source.end())?);
                    for pair in pieces.windows(2) {
                        assert!(pair[0].end().coincides_with(&point)?);
                        assert!(pair[1].start().coincides_with(&point)?);
                    }
                }
                Ok(())
            })
            .unwrap()
            .into_certified();
        }
    }
}

/// The segment fraction 4/5 maps to the positive square root on y = u².
#[test]
fn quadratic_line_replays_the_selected_root() {
    check_vertical(
        vec![r!(0), r!(0), r!(1)],
        vec![r!(1); 3],
        &[r!(4 / 5).sqrt().unwrap()],
    );
}

/// A degree-one rational chart with weights 1 and 2 has y = 2u/(1+u).
#[test]
fn weighted_line_replays_the_projective_parameter() {
    check_vertical(vec![r!(0), r!(1)], vec![r!(1), r!(2)], &[r!(2 / 3)]);
}

/// The degree-five control net represents 8/5 times the cubic
/// u + (8/3)u(1−u)(1−2u). All controls lie in the endpoint box but
/// the midpoint of the segment has three distinct preimages.
#[test]
fn retraced_line_keeps_each_circle_crossing() {
    check_vertical(
        vec![r!(0), r!(11 / 15), r!(2 / 3), r!(1 / 3), r!(4 / 15), r!(1)]
            .into_iter()
            .map(|y| r!(8 / 5) * y)
            .collect(),
        vec![r!(1); 6],
        &[r!(1 / 4), r!(1 / 2), r!(3 / 4)],
    );
}
