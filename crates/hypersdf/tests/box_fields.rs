//! Opposite-corner regressions for native and preview fields.

use hyperlimit::Point3;
use hyperreal::Real;
use hypersdf::{Sdf, SdfCellLocation, SdfExpr, SdfPointLocation, SdfSamplingPrecision};

/// Exact integer point used by all unit-box witnesses.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Exchange each pair of opposite corner coordinates independently.
fn corners(a: [i32; 3], b: [i32; 3], mask: u8) -> (Point3, Point3) {
    let mut first = a;
    let mut second = b;
    for axis in 0..3 {
        if mask & (1 << axis) != 0 {
            std::mem::swap(&mut first[axis], &mut second[axis]);
        }
    }
    (
        p(first[0], first[1], first[2]),
        p(second[0], second[1], second[2]),
    )
}

/// The unit-box max-face field ranges from -1 to 2 along each positive
/// coordinate ray out to 3. Offsetting by 1 leaves both signs in the cell.
#[test]
fn box_interval_contains_both_signs_in_every_corner_order() {
    for shape_mask in 0..8 {
        let (a, b) = corners([-1; 3], [1; 3], shape_mask);
        let field = SdfExpr::aabb(a, b);
        let shifted = Sdf::new(field.clone().offset(Real::one()));
        let sdf = Sdf::new(field);
        for axis in 0..3 {
            let mut end = [0; 3];
            end[axis] = 3;
            for mask in [0, 7] {
                let (start, end) = corners([0; 3], end, mask);
                let report = sdf.interval_cell(&start, &end);
                assert!(report.is_certified());
                let range = report.interval.unwrap();
                assert_eq!((range.lower, range.upper), ((-1).into(), 2.into()));
                assert_eq!(
                    shifted.classify_cell(&start, &end).location,
                    SdfCellLocation::Boundary
                );
            }
        }
    }
}

/// Inside the rounded core the scalar is the max-face value minus the squared
/// radius. Outside it is squared distance to the core minus the squared radius.
#[test]
fn rounded_box_bounds_enclose_both_field_branches() {
    for mask in 0..8 {
        let (a, b) = corners([-1; 3], [1; 3], mask);
        let field = Sdf::new(SdfExpr::rounded_aabb(a, b, Real::one()));
        for (point, expected) in [
            (p(0, 0, 0), -2),
            (p(1, 0, 0), -1),
            (p(2, 0, 0), 0),
            (p(3, 0, 0), 3),
        ] {
            assert_eq!(field.evaluate_point(&point).unwrap(), Real::from(expected));
        }
        let report = field.interval_cell(&p(3, 0, 0), &p(0, 0, 0));
        assert!(report.is_certified());
        let range = report.interval.unwrap();
        assert_eq!((range.lower, range.upper), ((-2).into(), 3.into()));
    }
}

/// A primitive classifier and its retained scalar must select the same half-spaces.
/// A rounded box at squared radius zero also retains the core's sign.
#[test]
fn authored_corner_order_preserves_box_sign_and_shader() {
    for rounded in [false, true] {
        let field = |mask| {
            let (a, b) = corners([-1, -2, -3], [1, 2, 3], mask);
            Sdf::new(if rounded {
                SdfExpr::rounded_aabb(a, b, Real::zero())
            } else {
                SdfExpr::aabb(a, b)
            })
        };
        let shader = |sdf: &Sdf| {
            sdf.export_glsl_preview("field", SdfSamplingPrecision::F32)
                .source
                .unwrap()
        };
        let reference = shader(&field(0));
        for mask in 0..8 {
            let sdf = field(mask);
            let report = sdf.classify_point(&p(0, 0, 0));
            assert_eq!(report.location, SdfPointLocation::Inside);
            assert_eq!(report.scalar_value, Some((-1).into()));
            assert_eq!(shader(&sdf), reference);
        }
    }
}

/// An axis whose endpoints cannot be strictly ordered must keep its refinement
/// request when used to construct an authoritative scalar or interval.
#[test]
fn uncertain_corner_order_stays_undecided() {
    let hidden = uncertainty::terminal_zero(Real::zero());
    let a = p(0, -1, -1);
    let b = Point3::new(hidden, Real::one(), Real::one());
    for expr in [
        SdfExpr::aabb(a.clone(), b.clone()),
        SdfExpr::rounded_aabb(a, b, Real::one()),
    ] {
        let field = Sdf::new(expr);
        let err = field.evaluate_point(&p(0, 0, 0)).unwrap_err();
        let hypersdf::SdfEvaluationError::Undecided { needed, stage, .. } = err else {
            panic!("undecided corner order expected: {err:?}")
        };
        let expected = hypersdf::SdfEvidenceStatus::Unknown { needed, stage };
        let point = p(0, 0, 0);
        assert_eq!(field.classify_point(&point).evidence, expected);
        let shifted = Sdf::new(field.expr().clone().offset(Real::one()));
        assert_eq!(shifted.classify_point(&point).evidence, expected);
        if let SdfExpr::Primitive(primitive @ hypersdf::SdfPrimitive::RoundedAabb { .. }) =
            field.expr()
        {
            assert_eq!(
                hypersdf::SdfEvidenceStatus::from_outcome(&primitive.classify_point(&point)),
                expected
            );
        }
        let report = field.interval_cell(&point, &p(1, 0, 0));
        assert!(report.interval.is_none());
        assert_eq!(
            report.evidence,
            hypersdf::SdfEvidenceStatus::Unknown { needed, stage }
        );
    }
}

/// Supply a mathematically zero axis extent whose ordering remains undecided under strict policy.
#[path = "support/uncertainty.rs"]
mod uncertainty;
