//! Family reduction on closed paths and validation of stored circle incidence.

use super::*;
use crate::arc_bezier::rational_bezier_circular_arc;
use crate::{
    CubicBezier2, Curve2, CurveGeometry2, CurvePath2, QuadraticBezier2, RationalBezier2,
    RationalQuadraticBezier2,
};

/// Exercise family admission through closed paths, checking the completed graph for supported
/// reductions and the recorded curve index and family for blockers.
#[test]
fn curve_path_dispatch_preserves_native_families_and_evidence_capabilities() {
    for family in [CurveFamily2::Line, CurveFamily2::CircularArc] {
        assert_eq!(
            family.straight_skeleton_support(),
            StraightSkeletonCurveFamilySupport2::NativeExact
        );
    }
    for family in [
        CurveFamily2::QuadraticBezier,
        CurveFamily2::CubicBezier,
        CurveFamily2::PolynomialBSpline,
        CurveFamily2::AnalyticParallel,
    ] {
        assert_eq!(
            family.straight_skeleton_support(),
            StraightSkeletonCurveFamilySupport2::CertifiedLineImage
        );
    }
    for family in [
        CurveFamily2::RationalQuadraticBezier,
        CurveFamily2::RationalBezier,
        CurveFamily2::Nurbs,
    ] {
        assert_eq!(
            family.straight_skeleton_support(),
            StraightSkeletonCurveFamilySupport2::CertifiedLineOrCircularArc
        );
    }
    let square = contour(&[(0, 0), (4, 0), (4, 4), (0, 4)]);
    let path = CurvePath2::try_new(
        square
            .segments()
            .iter()
            .map(|segment| match segment {
                Segment2::Line(line) => Curve2::try_from(line.clone()).unwrap(),
                Segment2::Arc(arc) => Curve2::try_from(arc.clone()).unwrap(),
            })
            .collect(),
    )
    .unwrap();
    let evidence = path
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);

    let square_graph = evidence.into_skeleton().unwrap();
    let terminal = square_graph.nodes().last().unwrap();
    assert_eq!(terminal.point(), &Point2::from_values(2, 2));
    assert_eq!(terminal.time(), &r(2));

    let line_start = Point2::new(r(0), r(0));
    let line_end = Point2::new(r(4), r(0));
    let line_controls = vec![
        line_start.clone(),
        Point2::new(r(2), r(0)),
        line_end.clone(),
    ];
    for line_image_edge in [
        Curve2::try_from(QuadraticBezier2::new(
            line_start.clone(),
            Point2::new(r(2), r(0)),
            line_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(CubicBezier2::new(
            line_start.clone(),
            Point2::new(r(1), r(0)),
            Point2::new(r(3), r(0)),
            line_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                line_start.clone(),
                Point2::new(r(2), r(0)),
                line_end.clone(),
                r(1),
                r(2),
                r(1),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    line_start.clone(),
                    Point2::new(r(1), r(0)),
                    Point2::new(r(3), r(0)),
                    line_end.clone(),
                ],
                vec![r(1), r(2), r(3), r(1)],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_polynomial_bspline_with_policy(
            2,
            line_controls.clone(),
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value(),
        Curve2::try_nurbs_with_policy(
            2,
            line_controls,
            vec![r(1), r(2), r(1)],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value(),
    ] {
        let family = line_image_edge.family();
        let path = CurvePath2::try_new(vec![
            line_image_edge,
            Curve2::try_from(
                LineSeg2::try_new(Point2::new(r(4), r(0)), Point2::new(r(4), r(4))).unwrap(),
            )
            .unwrap(),
            Curve2::try_from(
                LineSeg2::try_new(Point2::new(r(4), r(4)), Point2::new(r(0), r(4))).unwrap(),
            )
            .unwrap(),
            Curve2::try_from(
                LineSeg2::try_new(Point2::new(r(0), r(4)), Point2::new(r(0), r(0))).unwrap(),
            )
            .unwrap(),
        ])
        .unwrap();
        let evidence = path
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{family:?}: {evidence:?}"
        );
        assert_eq!(evidence.skeleton(), Some(&square_graph));
    }

    let right = Point2::new(r(1), r(0));
    let top = Point2::new(r(0), r(1));
    let center = Point2::new(r(0), r(0));
    let arc =
        CircularArc2::try_from_center(right.clone(), top.clone(), center.clone(), false).unwrap();
    let sector = Contour2::try_new(vec![
        Segment2::Arc(arc.clone()),
        Segment2::Line(LineSeg2::try_new(top.clone(), center.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(center.clone(), right.clone()).unwrap()),
    ])
    .unwrap()
    .straight_skeleton()
    .unwrap()
    .into_skeleton()
    .unwrap();
    let rational_arc = arc
        .rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value()
        .spans()[0]
        .curve()
        .clone();
    let rational_arc_controls = rational_arc
        .control_points()
        .into_iter()
        .cloned()
        .collect::<Vec<_>>();
    let rational_arc_weights = rational_arc
        .weights()
        .into_iter()
        .cloned()
        .collect::<Vec<_>>();
    let general_rational_arc =
        RationalBezier2::try_new(rational_arc_controls.clone(), rational_arc_weights.clone())
            .unwrap();
    let elevated_rational_arc = general_rational_arc.elevated_to_degree(4).unwrap();
    let nurbs_arc = Curve2::try_nurbs_with_policy(
        2,
        rational_arc_controls.clone(),
        rational_arc_weights.clone(),
        vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    for curve in [
        Curve2::try_from(rational_arc).unwrap(),
        Curve2::try_from(general_rational_arc).unwrap(),
        Curve2::try_from(elevated_rational_arc).unwrap(),
        nurbs_arc,
    ] {
        let family = curve.family();
        let degree = match curve.geometry() {
            Some(CurveGeometry2::RationalQuadraticBezier(_)) => 2,
            Some(CurveGeometry2::RationalBezier(curve)) => curve.degree(),
            Some(CurveGeometry2::Nurbs(curve)) => curve.degree(),
            _ => unreachable!(),
        };
        let rational_sector = CurvePath2::try_new(vec![
            curve,
            Curve2::try_from(LineSeg2::try_new(top.clone(), center.clone()).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(center.clone(), right.clone()).unwrap()).unwrap(),
        ])
        .unwrap();
        let evidence = rational_sector
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{family:?} degree {degree}: {evidence:?}"
        );
        assert_eq!(evidence.skeleton(), Some(&sector));
    }
    let noncircular_rational = RationalBezier2::try_new(
        vec![
            Point2::new(r(0), r(0)),
            Point2::new(r(1), r(1)),
            Point2::new(r(2), r(0)),
        ],
        vec![r(1), r(1), r(1)],
    )
    .unwrap();
    assert_eq!(
        rational_bezier_circular_arc(&noncircular_rational, &CurveContext::STRICT).unwrap(),
        Classification::Decided(None)
    );

    let first = Point2::new(r(0), r(0));
    let second = Point2::new(r(2), r(0));
    let unsupported = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            first.clone(),
            Point2::new(r(1), r(1)),
            second.clone(),
        ))
        .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(
            second,
            Point2::new(r(1), r(-1)),
            first,
        ))
        .unwrap(),
    ])
    .unwrap();
    let evidence = unsupported
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.blocker(),
        Some(&StraightSkeletonBlocker2::UnsupportedCurveFamily {
            curve_index: 0,
            family: CurveFamily2::QuadraticBezier,
        })
    );
}

/// The endpoints of the two semicircles lie on the unit circle. Every skeleton
/// entry point must validate the stored radius before making a wavefront claim.
#[test]
fn skeleton_queries_validate_stored_circle_incidence() {
    for radius_squared in [
        r(4),
        r(1) + crate::test_support::terminally_unresolved_zero(),
    ] {
        let arc = |a, b| {
            Segment2::Arc(
                CircularArc2::new_unchecked_with_radius(
                    Point2::new(r(a), r(0)),
                    Point2::new(r(b), r(0)),
                    Point2::new(r(0), r(0)),
                    radius_squared.clone(),
                    false,
                    None,
                )
                .unwrap(),
            )
        };
        let source = Contour2::try_new(vec![arc(1, -1), arc(-1, 1)]).unwrap();
        let errors = [
            source.straight_skeleton_vertex_trajectories().unwrap_err(),
            source.straight_skeleton_splice_events().unwrap_err(),
            source.straight_skeleton_local_arc_events().unwrap_err(),
            source
                .straight_skeleton_global_contact_events()
                .unwrap_err(),
        ];
        if radius_squared == r(4) {
            for error in errors
                .into_iter()
                .chain([source.straight_skeleton().unwrap_err()])
            {
                assert!(matches!(
                    error,
                    crate::ExactCurveError::Invalid {
                        operation: crate::CurveOperation2::StraightSkeleton,
                        cause: crate::CurveError::RadiusMismatch,
                        ..
                    }
                ));
            }
        } else {
            for error in errors {
                let crate::ExactCurveError::Blocked(blocker) = error else {
                    panic!("unresolved circle incidence must retain a blocker")
                };
                assert_eq!(blocker.reason(), crate::UncertaintyReason::RealSign);
            }
            let evidence = source.straight_skeleton().unwrap();
            assert_eq!(evidence.stage(), StraightSkeletonStage2::InputValidation);
            assert!(evidence.skeleton().is_none());
            assert_eq!(
                evidence.blocker(),
                Some(&StraightSkeletonBlocker2::UncertainCurveFamilyReduction {
                    curve_index: 0,
                    family: CurveFamily2::CircularArc,
                    reason: crate::UncertaintyReason::RealSign,
                })
            );
        }
    }
}
