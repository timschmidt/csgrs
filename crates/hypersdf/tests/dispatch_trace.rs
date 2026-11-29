#![cfg(feature = "dispatch-trace")]
//! Predicate dispatch counts for field point and cell queries.

use hyperlattice::{Matrix4, Vector3};
use hyperlimit::Point3;
use hyperreal::Real;
use hypersdf::{Sdf, SdfExpr};

/// Exact integer fixture scalar.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Integer corner or primitive center.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Confirm native CSG and shear queries complete without terminal approximation.
#[test]
fn exact_point_and_affine_interval_replay_do_not_request_approximation() {
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();

    let csg =
        Sdf::new(SdfExpr::sphere(p(-4, 0, 0), r(25)).union(SdfExpr::sphere(p(4, 0, 0), r(25))));
    let point = csg.classify_point(&p(0, 0, 0));
    assert!(point.is_self_consistent());

    let shear_xy = Matrix4([
        [r(1), r(1), r(0), r(0)],
        [r(0), r(1), r(0), r(0)],
        [r(0), r(0), r(1), r(0)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let affine = Sdf::new(
        SdfExpr::linear(Vector3([r(2), r(-3), r(5)]), r(-7))
            .affine_transform(shear_xy)
            .expect("invertible shear"),
    );
    assert!(
        affine
            .interval_cell(&p(-10, -10, -10), &p(10, 10, 10))
            .is_certified()
    );

    let correlation = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert!(correlation.dispatch_events > 0);
    assert!(correlation.sign_or_zero_query_events > 0);
    assert_eq!(correlation.approximation_events, 0);
    assert_eq!(correlation.unknown_fact_events, 0);
}

/// Exact integer fixtures isolate the endpoint-order, extrema and affine-row
/// comparisons executed during enclosure construction, after field creation.
#[test]
fn interval_reports_preserve_comparison_counts() {
    use hyperreal::dispatch_trace as trace;
    use hypersdf::SdfCoordinate::Z;
    let lo = p(-2, -1, -3);
    let hi = p(1, 2, 1);
    let center = p(0, 0, 0);
    let plane = hyperlimit::Plane3 {
        normal: p(1, 2, 3),
        offset: r(-1),
    };
    let cases = [
        ("coordinate", 1, SdfExpr::x()),
        (
            "linear",
            6,
            SdfExpr::linear(Vector3([r(-1), r(2), r(3)]), r(2)),
        ),
        ("plane", 6, SdfExpr::plane(plane.clone())),
        ("slab", 10, SdfExpr::slab(plane, r(1))),
        ("sphere", 13, SdfExpr::sphere(center.clone(), r(4))),
        ("box", 16, SdfExpr::aabb(p(0, 1, -1), p(1, 0, 1))),
        (
            "rounded",
            49,
            SdfExpr::rounded_aabb(p(0, 1, -1), p(1, 0, 1), r(1)),
        ),
        (
            "cylinder",
            14,
            SdfExpr::cylinder(Z, center.clone(), r(1), r(1)),
        ),
        (
            "capsule",
            14,
            SdfExpr::capsule(Z, center.clone(), r(2), r(1)),
        ),
        (
            "ring torus",
            17,
            SdfExpr::torus(Z, center.clone(), r(4), r(1)),
        ),
        ("spindle torus", 33, SdfExpr::torus(Z, center, r(1), r(4))),
        (
            "csg product",
            13,
            SdfExpr::x()
                .union(SdfExpr::y())
                .mul_expr(SdfExpr::z().intersection(SdfExpr::constant(r(2)))),
        ),
        ("abs root", 5, SdfExpr::y().abs().sqrt()),
        (
            "affine",
            19,
            SdfExpr::x().affine_transform(Matrix4::identity()).unwrap(),
        ),
    ];
    for (name, comparisons, expr) in cases {
        let field = Sdf::new(expr);
        trace::reset();
        let range = trace::with_recording(|| field.interval_cell(&lo, &hi));
        assert!(range.is_certified(), "{name}");
        let snap = trace::take_trace();
        assert_eq!(
            snap.operation_count("hyperlimit", "compare_reals"),
            comparisons,
            "{name}"
        );
        assert_eq!(
            snap.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons,
            "{name}"
        );
    }
}

/// Retaining a strict minimum and its sign requires the same integer
/// comparisons before and after it is consumed by an offset.
#[test]
fn point_evidence_does_not_repeat_scalar_comparisons() {
    use hyperreal::dispatch_trace as trace;
    let origin = p(0, 0, 0);
    let minimum = SdfExpr::constant(r(3)).union(SdfExpr::constant(r(2)));
    for (expr, comparisons) in [(minimum.clone(), 3), (minimum.offset(r(2)), 2)] {
        let field = Sdf::new(expr);
        trace::reset();
        let report = trace::with_recording(|| field.classify_point(&origin));
        assert!(report.evidence.is_certified());
        let snap = trace::take_trace();
        assert_eq!(
            snap.operation_count("hyperlimit", "compare_reals"),
            comparisons
        );
        assert_eq!(
            snap.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
    }
}

/// Three pitch signs precede two cell enclosures, each with one axis order and
/// two endpoint signs. Row assembly and completeness need no scalar comparisons.
#[test]
fn voxel_rows_preserve_cell_query_comparison_counts() {
    use hyperreal::dispatch_trace as trace;
    let field = Sdf::new(SdfExpr::x());
    let grid = hypersdf::SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 1, 1), [2, 1, 1]);
    trace::reset();
    let batch = trace::with_recording(|| field.classify_voxel_grid(grid).unwrap());
    assert!(batch.is_complete());
    let snap = trace::take_trace();
    assert_eq!(snap.operation_count("hyperlimit", "compare_reals"), 9);
    assert_eq!(
        snap.path_count("hyperlimit", "compare_reals", "exact-rational"),
        9
    );
}
