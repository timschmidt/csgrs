//! Explicit circular sweeps, intersections and offsets.

use super::{Cases, p, r, roles};
use hyperlimit::{PredicatePolicy, compare_reals};
use hyperpath::{
    ArcDirection, ExplicitArcArrangementClass, ExplicitArcIntersectionClass,
    ExplicitArcOverlapClass, ExplicitArcPointClassification, ExplicitArcSweepClass,
    ExplicitArcTangentClass, ExplicitCircleRelationClass, ExplicitCircularArc,
    LineExplicitArcIntersectionClass, OffsetSide, arrange_explicit_arcs, offset_explicit_arc,
};
use hyperreal::Real;

/// Compare support-circle relations with membership on the trimmed arcs.
/// The minor arc has radius five and angle twice arcsin(3/5). Its length
/// lies strictly between its chord of six and seven.
pub(super) fn register(c: &mut impl Cases) {
    c.fallible(
        "explicit_circular_arc_exact_construction",
        || strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw),
        |v| assert_eq!(v.radius(), &r(5)),
    );

    let explicit_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    c.case(
        "explicit_circular_arc_sweep_class_fact",
        || explicit_arc.facts().sweep_class,
        |v| assert_eq!(*v, ExplicitArcSweepClass::LessThanHalfTurn),
    );
    c.case(
        "explicit_circular_arc_point_membership",
        || explicit_arc.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        |v| assert_eq!(*v, ExplicitArcPointClassification::OnArc),
    );

    let explicit_arc_line = strict_segment!(p(-10, 4), p(10, 4));
    c.case(
        "explicit_circular_arc_axis_line_intersection",
        || explicit_arc.intersect_axis_aligned_segment(&explicit_arc_line, PredicatePolicy::STRICT),
        |v| assert_eq!(v.class, LineExplicitArcIntersectionClass::Secant),
    );

    let explicit_arc_general_line = strict_segment!(p(-6, -8), p(6, 8));
    c.case(
        "explicit_circular_arc_general_line_intersection",
        || explicit_arc.intersect_segment(&explicit_arc_general_line, PredicatePolicy::STRICT),
        |v| {
            assert_eq!(
                v.class,
                LineExplicitArcIntersectionClass::OneTransversePoint
            )
        },
    );

    let explicit_arc_subset =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    c.case(
        "explicit_circular_arc_same_circle_overlap",
        || explicit_arc.classify_same_circle_overlap(&explicit_arc_subset, PredicatePolicy::STRICT),
        |v| assert_eq!(v.class, ExplicitArcOverlapClass::FirstCoversSecond),
    );

    let external_tangent_arc =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    c.case(
        "explicit_circular_arc_circle_relation",
        || explicit_arc.classify_circle_relation(&external_tangent_arc, PredicatePolicy::STRICT),
        |v| assert_eq!(v.class, ExplicitCircleRelationClass::ExternallyTangent),
    );

    let tangent_membership_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let tangent_membership_other =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(5, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    c.case(
        "explicit_circular_arc_tangent_intersection",
        || {
            tangent_membership_arc
                .classify_tangent_intersection(&tangent_membership_other, PredicatePolicy::STRICT)
        },
        |v| assert_eq!(v.class, ExplicitArcTangentClass::TangentOnBoth),
    );

    let secant_intersection_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let secant_intersection_other =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(11, 0), ArcDirection::Ccw)
            .unwrap();
    c.case(
        "explicit_circular_arc_secant_intersection",
        || {
            secant_intersection_arc
                .intersect_arc(&secant_intersection_other, PredicatePolicy::STRICT)
        },
        |v| assert_eq!(v.class, ExplicitArcIntersectionClass::TwoPoints),
    );
    c.case(
        "explicit_circular_arc_arrangement_dispatch",
        || {
            secant_intersection_arc
                .arrange_with(&secant_intersection_other, PredicatePolicy::STRICT)
        },
        |v| {
            assert_eq!(
                v.class,
                ExplicitArcArrangementClass::DifferentCircleTwoPoints
            )
        },
    );

    let arc_loop_outer_upper =
        strict_new!(ExplicitCircularArc; p(400, 0), r(400), p(0, 0), p(800, 0), ArcDirection::Cw)
            .unwrap();
    let arc_loop_outer_lower =
        strict_new!(ExplicitCircularArc; p(400, 0), r(400), p(800, 0), p(0, 0), ArcDirection::Cw)
            .unwrap();
    let arc_loop_inner_upper =
        strict_new!(ExplicitCircularArc; p(400, 0), r(200), p(200, 0), p(600, 0), ArcDirection::Cw)
            .unwrap();
    let arc_loop_inner_lower =
        strict_new!(ExplicitCircularArc; p(400, 0), r(200), p(600, 0), p(200, 0), ArcDirection::Cw)
            .unwrap();
    c.fallible(
        "explicit_circular_arc_loop_role_replay",
        || {
            arrange_explicit_arcs(
                &[
                    arc_loop_outer_upper.clone(),
                    arc_loop_outer_lower.clone(),
                    arc_loop_inner_upper.clone(),
                    arc_loop_inner_lower.clone(),
                ],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.loop_roles)
        },
        |v| roles(v, 1, 1, 2),
    );
    c.case(
        "explicit_circular_arc_exact_tangents",
        || (explicit_arc.start_tangent(), explicit_arc.end_tangent()),
        |v| assert_eq!(*v, (p(-4, 3), p(-4, -3))),
    );

    let explicit_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, -4), ArcDirection::Ccw)
            .unwrap();
    c.case(
        "explicit_circular_arc_certified_length",
        || explicit_half.certified_sweep_length(),
        |v| {
            assert_eq!(
                compare_reals(
                    v.as_ref().expect("half-turn length"),
                    &(Real::pi() * r(5)),
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(std::cmp::Ordering::Equal)
            )
        },
    );
    c.case(
        "explicit_circular_arc_analytic_minor_length",
        || explicit_arc.certified_sweep_length(),
        |v| {
            let length = v.as_ref().expect("minor sweep length");
            assert_eq!(
                compare_reals(length, &r(6), PredicatePolicy::STRICT).value(),
                Some(std::cmp::Ordering::Greater)
            );
            assert_eq!(
                compare_reals(length, &r(7), PredicatePolicy::STRICT).value(),
                Some(std::cmp::Ordering::Less)
            )
        },
    );
    c.fallible(
        "explicit_circular_arc_offset_exact",
        || {
            offset_explicit_arc(
                &explicit_arc,
                r(5),
                OffsetSide::Right,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.arc.radius(), &r(10));
            assert_eq!(v.arc.start(), &p(6, 8));
            assert_eq!(v.arc.end(), &p(-6, 8));
            assert!(v.arc.facts().has_certified_endpoints());
        },
    );
}
