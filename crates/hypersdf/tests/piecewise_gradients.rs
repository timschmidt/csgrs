//! Exact derivatives of the retained box and axial fields, including branch seams.

use hyperlattice::Vector3;
use hyperlimit::{Escalation, Point3, RefinementNeed};
use hyperreal::Real;
use hypersdf::{Sdf, SdfCoordinate, SdfEvidenceStatus, SdfExpr, SdfNormalStatus};

#[path = "support/uncertainty.rs"]
mod uncertainty;

/// Integer world coordinates for translated fields and reversed box corners.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Check the independent component formula and its immediate normal consumer.
fn check(field: &Sdf, point: Point3, expected: [i32; 3]) {
    let gradient = field.gradient_point(&point);
    assert!(gradient.is_certified(), "{point:?}: {gradient:?}");
    assert_eq!(gradient.gradient, Some(Vector3(expected.map(Real::from))));
    let normal = field.normal_point(&point);
    if expected == [0; 3] {
        assert!(normal.evidence.is_certified());
        assert_eq!(normal.normal_status, SdfNormalStatus::ZeroGradient);
        assert!(normal.normal.is_none());
    } else {
        assert!(normal.is_certified_direction());
        assert_eq!(normal.normal, gradient.gradient);
    }
}

/// Check that a failed prerequisite reaches both consumers with its original reason.
fn refused(field: &Sdf, point: Point3, needed: RefinementNeed) {
    let gradient = field.gradient_point(&point);
    let normal = field.normal_point(&point);
    assert_eq!(
        gradient.evidence,
        SdfEvidenceStatus::Unknown {
            needed,
            stage: Escalation::Undecided
        }
    );
    assert!(gradient.gradient.is_none());
    assert!(normal.normal.is_none());
    assert_eq!(normal.evidence, gradient.evidence);
}

/// Select the unique maximal face. A tie between losing residuals is harmless.
#[test]
fn box_faces_and_ties() {
    let field = Sdf::new(SdfExpr::aabb(p(4, -2, 6), p(-4, 2, -6)));
    for (point, derivative) in [
        (p(3, 0, 0), [1, 0, 0]),
        (p(-4, 0, 0), [-1, 0, 0]),
        (p(0, 1, 0), [0, 1, 0]),
        (p(0, -3, 0), [0, -1, 0]),
        (p(0, 0, 8), [0, 0, 1]),
        (p(0, 0, -8), [0, 0, -1]),
    ] {
        check(&field, point, derivative);
    }
    for q in [p(0, 0, 0), p(4, 2, 0), p(5, 3, 0)] {
        refused(&field, q, RefinementNeed::Unsupported);
    }
}

/// Outside the core, the gradient points from the closest core point.
/// Inside it follows the maximal face. At a full-dimensional core face the
/// interior normal derivative and the exterior zero slope disagree.
#[test]
fn rounded_box_uses_both_fields_and_handles_collapsed_cores() {
    let field = Sdf::new(SdfExpr::rounded_aabb(p(3, -4, 5), p(-3, 4, -5), 4.into()));
    check(&field, p(2, 0, 0), [1, 0, 0]);
    check(&field, p(-5, 7, 5), [-4, 6, 0]);
    check(&field, p(4, 5, 7), [2, 2, 4]);
    for point in [p(0, 0, 0), p(3, 0, 0), p(3, 4, 5)] {
        refused(&field, point, RefinementNeed::Unsupported);
    }
    for (a, b, q) in [
        (p(1, -2, -3), p(1, 2, 3), p(1, 2, 3)),
        (p(1, 2, -3), p(1, 2, 3), p(1, 2, 0)),
        (p(1, 2, 3), p(1, 2, 3), p(1, 2, 3)),
    ] {
        let field = Sdf::new(SdfExpr::rounded_aabb(a, b, 0.into()));
        check(&field, q, [0; 3]);
    }
}

/// Rotate the z-axis fixture to each authored axis, keeping the local displacement
/// distinct from its translated world coordinates.
fn rotate(axis: SdfCoordinate, [x, y, z]: [i32; 3]) -> [i32; 3] {
    match axis {
        SdfCoordinate::X => [z, x, y],
        SdfCoordinate::Y => [y, z, x],
        SdfCoordinate::Z => [x, y, z],
    }
}

/// Compare the radial residual with the absolute axial residual. At the
/// axis midpoint the absolute value matters only when its branch is active.
#[test]
fn cylinder_radial_caps_and_rims() {
    for axis in [SdfCoordinate::X, SdfCoordinate::Y, SdfCoordinate::Z] {
        let field = Sdf::new(SdfExpr::cylinder(axis, p(7, -3, 5), 4.into(), 2.into()));
        let point = |delta| {
            let [x, y, z] = rotate(axis, delta);
            p(7 + x, -3 + y, 5 + z)
        };
        for (delta, g) in [
            ([2, -1, 0], [4, -2, 0]),
            ([1, 0, 3], [0, 0, 1]),
            ([0, 0, -3], [0, 0, -1]),
        ] {
            check(&field, point(delta), rotate(axis, g));
        }
        for delta in [[0, 0, 0], [2, 0, 2]] {
            refused(&field, point(delta), RefinementNeed::Unsupported);
        }
        let axis_field = Sdf::new(SdfExpr::cylinder(axis, p(7, -3, 5), 0.into(), 2.into()));
        check(&axis_field, point([0; 3]), [0; 3]);
    }
}

/// Squared segment distance has the same derivative from both sides at each
/// cap join. A zero-length segment reduces to squared point distance.
#[test]
fn capsule_projection_includes_cap_joins_and_zero_length() {
    for axis in [SdfCoordinate::X, SdfCoordinate::Y, SdfCoordinate::Z] {
        let point = |delta| {
            let [x, y, z] = rotate(axis, delta);
            p(7 + x, -3 + y, 5 + z)
        };
        for (half, z, gz) in [
            (2, -4, -4),
            (2, -2, 0),
            (2, 0, 0),
            (2, 2, 0),
            (2, 3, 2),
            (0, -2, -4),
            (0, 3, 6),
        ] {
            let field = Sdf::new(SdfExpr::capsule(axis, p(7, -3, 5), 0.into(), half.into()));
            check(&field, point([2, -1, z]), rotate(axis, [4, -2, gz]));
            check(&field, point([0; 3]), [0; 3]);
        }
    }
}

/// Invalid dimensions and unresolved dimension or branch proofs retain their distinct reports.
#[test]
fn invalid_and_unresolved_prerequisites_reach_normal_queries() {
    use SdfCoordinate::Z;
    let q = p(0, 0, 0);
    let hidden = uncertainty::terminal_zero(Real::zero());
    for (value, reason) in [
        ((-1).into(), RefinementNeed::Unsupported),
        (hidden.clone(), RefinementNeed::RealRefinement),
    ] {
        for expr in [
            SdfExpr::rounded_aabb(q.clone(), p(1, 1, 1), value.clone()),
            SdfExpr::capsule(Z, q.clone(), 1.into(), value.clone()),
            SdfExpr::cylinder(Z, q.clone(), value, 1.into()),
        ] {
            refused(&Sdf::new(expr), q.clone(), reason);
        }
    }
    // The dimensions are valid, but resolving a rim tie would require deciding
    // the hidden zero in the axial displacement.
    let cylinder = Sdf::new(SdfExpr::cylinder(Z, q.clone(), 4.into(), 2.into()));
    refused(
        &cylinder,
        Point3::new(2.into(), 0.into(), Real::from(2) + &hidden),
        RefinementNeed::RealRefinement,
    );

    let corner = Point3::new(hidden.clone(), 1.into(), 1.into());
    for expr in [
        SdfExpr::aabb(q.clone(), corner.clone()),
        SdfExpr::rounded_aabb(q.clone(), corner, 0.into()),
    ] {
        refused(&Sdf::new(expr), q.clone(), RefinementNeed::RealRefinement);
    }
}

/// An undecidable sign at a cap join can still be represented by exact scalar
/// absolute values. The transverse derivative remains usable by a consumer.
#[test]
fn capsule_gradient_at_an_unresolved_axial_join() {
    let hidden = uncertainty::terminal_zero(Real::zero());
    let field = Sdf::new(SdfExpr::capsule(
        SdfCoordinate::Z,
        p(0, 0, 0),
        1.into(),
        1.into(),
    ));
    let point = Point3::new(1.into(), 0.into(), Real::one() + hidden);
    let report = field.gradient_point(&point);
    assert_eq!(
        report.gradient_status,
        hypersdf::SdfGradientStatus::ExactSymbolic
    );
    assert!(report.is_certified());
    let Vector3([x, y, z]) = report.gradient.unwrap();
    assert_eq!(x, Real::from(2));
    assert_eq!(y, Real::zero());
    let [lo, hi] = z.certified_dyadic_interval(-64).unwrap();
    assert!(lo <= hyperreal::Rational::zero() && hi >= hyperreal::Rational::zero());
    assert!(hi - lo < hyperreal::Rational::fraction(1, 1 << 32).unwrap());
}

/// Ordering the transcendental x corners needs refinement. Reusing the result
/// through an offset and an affine shear keeps that receipt in world space.
#[test]
fn world_space_face_derivative_retains_refined_corner_order() {
    let field = Sdf::new(
        SdfExpr::aabb(
            Point3::new(Real::pi(), (-1).into(), (-1).into()),
            Point3::new(Real::e(), 1.into(), 1.into()),
        )
        .offset(1.into())
        .affine_transform(hyperlattice::Matrix4(
            [[1, 1, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]].map(|row| row.map(Real::from)),
        ))
        .unwrap(),
    );
    // Object x = world x − world y, so the +x face pulls back to (1,−1,0).
    check(&field, p(6, 0, 0), [1, -1, 0]);
    let expected = SdfEvidenceStatus::Certified {
        certainty: hyperlimit::Certainty::Exact,
        stage: Escalation::Refined,
    };
    assert_eq!(field.gradient_point(&p(6, 0, 0)).evidence, expected);
    assert_eq!(field.normal_point(&p(6, 0, 0)).evidence, expected);
}

/// An exact endpoint normal on a capsule reaches contour replay independently
/// of whether the nonlinear edge has a unique certified root.
#[test]
fn capsule_endpoint_normal_preserves_edge_root_evidence() {
    use hypersdf::{
        SdfDualEdgeRootEvidence, SdfDualGridEdgeAxis, SdfDualNormalEvidence, SdfPreviewGrid,
        SdfSamplingPrecision,
    };
    let field = Sdf::new(SdfExpr::capsule(
        SdfCoordinate::Z,
        p(0, 0, 0),
        1.into(),
        2.into(),
    ));
    let report = field
        .dual_contouring_report_from_grid(
            SdfPreviewGrid::new(p(1, 0, 0), p(1, 1, 1), [2; 3]),
            SdfSamplingPrecision::F64,
        )
        .unwrap();
    let row = report
        .crossings
        .iter()
        .find(|r| r.axis == SdfDualGridEdgeAxis::X && r.point == Some(p(1, 0, 0)))
        .unwrap();
    assert_eq!(row.normal, Some(Vector3([2.into(), 0.into(), 0.into()])));
    assert_eq!(row.normal_evidence, SdfDualNormalEvidence::ExactSymbolic);
    assert_eq!(
        row.root_evidence,
        SdfDualEdgeRootEvidence::ExactEndpointWithoutUniqueness
    );
    assert!(!row.exact_hermite_ready());
}

/// Projection onto the interior of the segment has zero displacement, including
/// when the axial coordinate is transcendental and strictly inside the segment.
#[test]
fn symbolic_segment_interior_has_certified_zero_normal() {
    let field = Sdf::new(SdfExpr::capsule(
        SdfCoordinate::Z,
        p(0, 0, 0),
        1.into(),
        4.into(),
    ));
    let gap = Real::pi() * Real::from(hyperreal::Rational::fraction(1, 1 << 48).unwrap());
    for t in [Real::pi(), Real::from(4) - &gap, &gap - Real::from(4)] {
        let q = Point3::new(0.into(), 0.into(), t);
        let report = field.normal_point(&q);
        assert!(report.evidence.is_certified(), "{report:?}");
        assert_eq!(report.normal_status, SdfNormalStatus::ZeroGradient);
    }
}
