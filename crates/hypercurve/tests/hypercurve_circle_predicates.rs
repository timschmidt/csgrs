//! Exact contact points and source parameters on supporting circles and finite arcs.

/// Shared exact literals and predicate-policy harness.
#[macro_use]
mod support;
use hypercurve::{
    ArcArcIntersection, CircleCircleRelation, CircularArc2, LineArcIntersection,
    LineCircleRelation, LineSeg2, Point2, PredicatePolicy, Real,
};

/// Embed a fixture integer exactly.
fn s(value: i32) -> Real {
    value.into()
}

/// Build a Cartesian point from integer fixture coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Use strict predicates for the supporting-carrier relations.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Construct the counterclockwise upper half of the radius-five circle at the origin.
fn circle_arc() -> CircularArc2 {
    CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap()
}

/// Distinguish three horizontal supporting lines using exact parameters at the tangent or secant contacts.
#[test]
fn supporting_line_circle_relation_classifies_disjoint_tangent_and_secant_cases() {
    let circle = circle_arc();

    let disjoint = LineSeg2::try_new(p(-10, 6), p(10, 6)).unwrap();
    assert!(
        crate::support::under_value(&policy(), || disjoint
            .supporting_line_circle_relation(&circle))
        .unwrap()
        .is_disjoint(),
        "line above the radius-5 circle must be disjoint"
    );

    let tangent = LineSeg2::try_new(p(-10, 5), p(10, 5)).unwrap();
    match crate::support::under_value(&policy(), || {
        tangent.supporting_line_circle_relation(&circle)
    })
    .unwrap()
    {
        LineCircleRelation::Tangent { point, line_param } => {
            assert_eq!(point, p(0, 5));
            assert_eq!(line_param, r!(1 / 2));
        }
        other => panic!("expected tangent relation, got {other:?}"),
    }

    let secant = LineSeg2::try_new(p(-10, 0), p(10, 0)).unwrap();
    match crate::support::under_value(&policy(), || {
        secant.supporting_line_circle_relation(&circle)
    })
    .unwrap()
    {
        LineCircleRelation::Secant {
            first_point,
            first_param,
            second_point,
            second_param,
        } => {
            assert_eq!(first_point, p(-5, 0));
            assert_eq!(first_param, r!(1 / 4));
            assert_eq!(second_point, p(5, 0));
            assert_eq!(second_param, r!(3 / 4));
        }
        other => panic!("expected secant relation, got {other:?}"),
    }
}

/// Retain both endpoint contacts of the upper semicircle and the line parameters from the full circle.
#[test]
fn line_arc_intersection_reuses_supporting_circle_relation_roots() {
    let arc = circle_arc();
    let line = LineSeg2::try_new(p(-10, 0), p(10, 0)).unwrap();
    let relation =
        crate::support::under_value(&policy(), || line.supporting_line_circle_relation(&arc))
            .unwrap();
    let LineCircleRelation::Secant {
        first_param,
        second_param,
        ..
    } = relation
    else {
        panic!("expected line support to meet circle at arc endpoints");
    };

    match crate::support::under_value(&policy(), || line.intersect_arc(&arc)).unwrap() {
        LineArcIntersection::TwoPoints { first, second } => {
            assert_eq!(first.line_param, first_param);
            assert_eq!(first.point, p(-5, 0));
            assert_eq!(second.line_param, second_param);
            assert_eq!(second.point, p(5, 0));
        }
        other => panic!("expected two endpoint hits after finite arc filtering, got {other:?}"),
    }
}

/// Classify equal, separated, externally tangent and crossing circles, checking the exact shared points.
#[test]
fn circle_circle_relation_classifies_coincident_disjoint_tangent_and_secant_cases() {
    let base = circle_arc();
    let same = CircularArc2::try_from_center(p(0, 5), p(0, -5), p(0, 0), false).unwrap();
    assert!(
        crate::support::under_value(&policy(), || base.circle_relation(&same))
            .unwrap()
            .is_coincident(),
        "arcs on the same center and radius must expose coincident full circles"
    );

    let disjoint = CircularArc2::try_from_center(p(17, 0), p(7, 0), p(12, 0), false).unwrap();
    assert!(
        crate::support::under_value(&policy(), || base.circle_relation(&disjoint))
            .unwrap()
            .is_disjoint(),
        "radius-5 circles twelve units apart must be disjoint"
    );

    let tangent = CircularArc2::try_from_center(p(15, 0), p(5, 0), p(10, 0), false).unwrap();
    match crate::support::under_value(&policy(), || base.circle_relation(&tangent)).unwrap() {
        CircleCircleRelation::Tangent { point } => assert_eq!(point, p(5, 0)),
        other => panic!("expected tangent full-circle relation, got {other:?}"),
    }

    let secant = CircularArc2::try_from_center(p(4, -3), p(4, 3), p(8, 0), true).unwrap();
    match crate::support::under_value(&policy(), || base.circle_relation(&secant)).unwrap() {
        CircleCircleRelation::Secant {
            first_point,
            second_point,
        } => {
            assert_eq!(first_point, p(4, 3));
            assert_eq!(second_point, p(4, -3));
        }
        other => panic!("expected secant full-circle relation, got {other:?}"),
    }
}

/// Check that both selected sweeps contain the two supporting-circle contacts in the reported order.
#[test]
fn arc_arc_intersection_reuses_circle_relation_witnesses_before_sweep_filtering() {
    let first = CircularArc2::try_from_center(p(4, 3), p(4, -3), p(0, 0), true).unwrap();
    let second = CircularArc2::try_from_center(p(4, -3), p(4, 3), p(8, 0), true).unwrap();
    let relation =
        crate::support::under_value(&policy(), || first.circle_relation(&second)).unwrap();
    let CircleCircleRelation::Secant {
        first_point,
        second_point,
    } = relation
    else {
        panic!("expected secant circle relation for crossing arcs");
    };

    match crate::support::under_value(&policy(), || first.intersect_arc(&second)).unwrap() {
        ArcArcIntersection::TwoPoints { first, second } => {
            assert_eq!(first.point, first_point);
            assert_eq!(second.point, second_point);
        }
        other => panic!("expected two arc hits from circle witnesses, got {other:?}"),
    }
}

/// Reuse an incident radical endpoint from an earlier cut as the exact zero-parameter secant root.
#[test]
fn line_starting_on_the_circle_away_from_arc_endpoints_deflates_its_exact_root() {
    // The start point is an earlier cut of another line at the same circle,
    // so its coordinates carry their own square root. It is not an arc
    // endpoint. Its certified incidence must yield t = 0 at that stored
    // point, not a new square-root root whose zero cannot be certified.
    let circle = circle_arc();
    let cut = LineSeg2::try_new(p(-10, 1), p(10, 2)).unwrap();
    let LineCircleRelation::Secant {
        second_point: start,
        ..
    } = crate::support::under_value(&policy(), || cut.supporting_line_circle_relation(&circle))
        .unwrap()
    else {
        panic!("the cutting line must cross the circle");
    };
    let line = LineSeg2::try_new(start.clone(), p(-10, 3)).unwrap();
    let relation =
        crate::support::under_value(&policy(), || line.supporting_line_circle_relation(&circle))
            .unwrap();
    let LineCircleRelation::Secant {
        first_point,
        first_param,
        second_point,
        second_param,
    } = relation
    else {
        panic!("expected a secant through the incident start point, got {relation:?}");
    };
    let (point, param) = if first_param.zero_status() == hyperreal::ZeroKnowledge::Zero {
        (first_point, first_param)
    } else {
        (second_point, second_param)
    };
    assert_eq!(param.zero_status(), hyperreal::ZeroKnowledge::Zero);
    assert_eq!(point, start);
}

/// Two nonparallel secants meet at the east endpoint of the upper semicircle.
/// Only the horizontal line's second root and the diagonal's first root coincide.
#[test]
fn concurrent_secants_share_only_the_selected_common_root() {
    let arc = circle_arc();
    let horizontal = LineSeg2::try_new(p(-10, 0), p(10, 0)).unwrap();
    let diagonal = LineSeg2::try_new(p(10, -5), p(-5, 10)).unwrap();
    for context in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let contacts = |line: &LineSeg2| {
            let LineArcIntersection::TwoPoints { first, second } =
                crate::support::under_value(&context, || line.intersect_arc(&arc)).unwrap()
            else {
                panic!("both secant roots lie on the selected sweep")
            };
            [
                (first.point, first.line_param),
                (second.point, second.line_param),
            ]
        };
        let a = contacts(&horizontal);
        let b = contacts(&diagonal);
        assert_eq!(a, [(p(-5, 0), r!(1 / 4)), (p(5, 0), r!(3 / 4))]);
        assert_eq!(b, [(p(5, 0), r!(1 / 3)), (p(0, 5), r!(2 / 3))]);
        for (i, (left, _)) in a.iter().enumerate() {
            for (j, (right, _)) in b.iter().enumerate() {
                assert_eq!(left == right, i == 1 && j == 0);
            }
        }
    }
}
