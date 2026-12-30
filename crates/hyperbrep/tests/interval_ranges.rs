//! Exercise native tensor-surface enclosures, their local derivatives and downstream box exclusion.
#![cfg(feature = "interval-ranges")]
// Proving Send for the worker result traverses retained surface and curve owners.
#![recursion_limit = "256"]

use hyperbrep::{
    Curve3, GeometryError, SurfaceKind, Vector3,
    interval_ranges::{SurfaceRangeEnclosure, SurfaceRangeError},
};
use hyperbrep::{Point3, Surface, interval_ranges::prepare_rational_bezier_surface_ranges};
use hyperinterval::IntervalError;
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperlattice::BoxN;
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, ordered_aabb3s_intersect};
use hyperreal::{Rational, Real};
use hypersolve::expression_program::ExpressionBudget;
use hypersolve::{expression_program::ExpressionError, work_budget::CancellationToken};

/// Give each independent preparation or query a fresh structural budget.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Allow bounded dyadic integer stages and cumulative arithmetic work for one query.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Construct the exact fixture ratio, requiring a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Return the bilinear net for (u, 2v, uv), with rows in increasing v.
fn patch_controls() -> Vec<Vec<Point3>> {
    vec![
        vec![
            Point3::new(0.into(), 0.into(), 0.into()),
            Point3::new(1.into(), 0.into(), 0.into()),
        ],
        vec![
            Point3::new(0.into(), 2.into(), 0.into()),
            Point3::new(1.into(), 2.into(), 1.into()),
        ],
    ]
}
/// Build the bilinear patch (u, 2v, uv) on the closed unit square.
fn patch() -> Surface {
    Surface::rational_bezier(patch_controls(), vec![vec![1.into(); 2]; 2]).unwrap()
}
/// Prepare a fresh patch and enclose its coordinates and both partials on the supplied UV box.
fn enclose(surface: &Surface, domain: &BoxN<DyadicInterval, 2>) -> SurfaceRangeEnclosure {
    prepare_rational_bezier_surface_ranges(surface, &mut graph())
        .unwrap()
        .enclose(domain, -128, &mut graph(), &mut arithmetic())
        .unwrap()
}
/// Require both endpoints of an independent rational range to lie within the dyadic result.
fn contains(range: &DyadicInterval, lower: Rational, upper: Rational) {
    let r = range.to_rational(&mut arithmetic()).unwrap();
    assert!(r.contains_point(&lower), "{r:?} lacks {lower}");
    assert!(r.contains_point(&upper), "{r:?} lacks {upper}");
}
/// Check containment of a singleton and an outward enclosure width of at most 2⁻¹⁰⁰.
fn encloses_rational_point(range: &DyadicInterval, expected: Rational) {
    contains(range, expected.clone(), expected);
    let bounds = range.to_rational(&mut arithmetic()).unwrap();
    let (lo, hi) = bounds.bounds().unwrap();
    let tolerance = d(1, 1, -100).to_rational(&mut arithmetic()).unwrap();
    assert!(
        hi - lo <= *tolerance.bounds().unwrap().0,
        "excessive outward width: {range:?}"
    );
}
/// Evaluate the generated scalar graph in its quadratic field and check the three coordinates and six associated partials against closed forms.
fn exact_values(
    prepared: &hyperbrep::interval_ranges::PreparedRationalBezierSurfaceRanges,
    arguments: [Real; 2],
    coordinates: [Real; 3],
    partials: [[Real; 3]; 2],
) {
    let definition = prepared.program().program().definition();
    // Independent exact oracle: normalize each arithmetic step through the
    // existing scalar quadratic field before comparing against the closed form.
    // Comparing the entire expanded native expression can exceed the scalar
    // recognizer's bounded search; that is not a failed interval certificate.
    use hypersolve::expression_program::{BinaryOperation, ExpressionNode, UnaryOperation};
    let mut nodes: Vec<Real> = Vec::new();
    for node in &definition.nodes {
        let value = match node {
            ExpressionNode::Constant(value) => value.clone(),
            ExpressionNode::Variable(symbol) => arguments[definition
                .variables
                .iter()
                .position(|id| *id == symbol.id)
                .unwrap()]
            .clone(),
            ExpressionNode::Binary {
                operation,
                left,
                right,
            } => match operation {
                BinaryOperation::Add => &nodes[*left] + &nodes[*right],
                BinaryOperation::Sub => &nodes[*left] - &nodes[*right],
                BinaryOperation::Mul => &nodes[*left] * &nodes[*right],
                BinaryOperation::Div => (&nodes[*left] / &nodes[*right]).unwrap(),
            },
            ExpressionNode::Unary {
                operation: UnaryOperation::Neg,
                input,
            } => -nodes[*input].clone(),
            ExpressionNode::Unary {
                operation: UnaryOperation::PowI(exponent),
                input,
            } => nodes[*input].clone().powi((*exponent).into()).unwrap(),
            _ => panic!("unexpected operation in polynomial quotient oracle: {node:?}"),
        };
        let (a, b, d) = value
            .exact_quadratic_normal_form()
            .expect("quadratic fixture node");
        nodes.push(Real::new(a) + Real::new(b) * Real::new(d).sqrt().unwrap());
    }
    let values: Vec<_> = definition
        .outputs
        .iter()
        .map(|&id| nodes[id].clone())
        .collect();
    for (coordinate, expected) in coordinates.iter().enumerate() {
        assert_eq!(
            hyperlimit::compare_reals(&values[coordinate], expected, PredicatePolicy::STRICT)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
        for (axis, partial) in partials.iter().enumerate() {
            let actual = &values[prepared.program().partial_output(coordinate, axis).unwrap()];
            assert_eq!(
                hyperlimit::compare_reals(actual, &partial[coordinate], PredicatePolicy::STRICT)
                    .value(),
                Some(std::cmp::Ordering::Equal),
                "coordinate {coordinate} axis {axis}"
            );
        }
    }
}

/// Build ordered closed dyadic bounds from two mantissas and their common exponent.
fn d(lower: i64, upper: i64, exponent: i32) -> DyadicInterval {
    DyadicInterval::new(lower.into(), upper.into(), exponent).unwrap()
}

/// Check the quotient u/(1+u) and both partial vectors on a full chart and a singleton.
#[test]
fn nonuniform_weights_keep_independent_rational_values_and_partials() {
    // S=(u/(1+u),v,0), with weights [1,2] in each row.
    let source = Surface::rational_bezier(
        vec![
            vec![
                Point3::new(0.into(), 0.into(), 0.into()),
                Point3::new(q(1, 2), 0.into(), 0.into()),
            ],
            vec![
                Point3::new(0.into(), 1.into(), 0.into()),
                Point3::new(q(1, 2), 1.into(), 0.into()),
            ],
        ],
        vec![vec![1.into(), 2.into()]; 2],
    )
    .unwrap();
    let full = enclose(&source, &BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap());
    contains(
        full.coordinates()[0],
        0.into(),
        Rational::from(1) / Rational::from(2),
    );
    contains(full.coordinates()[1], 0.into(), 1.into());
    contains(
        full.partials()[0][0],
        Rational::from(1) / Rational::from(4),
        1.into(),
    );
    let point = enclose(&source, &BoxN::new([d(1, 1, -1), d(1, 1, -2)]).unwrap());
    contains(
        point.coordinates()[0],
        Rational::from(1) / Rational::from(3),
        Rational::from(1) / Rational::from(3),
    );
    assert_eq!(point.coordinates()[1], &d(1, 1, -2));
    contains(
        point.partials()[0][0],
        Rational::from(4) / Rational::from(9),
        Rational::from(4) / Rational::from(9),
    );
    for (range, expected) in point.partials()[1].into_iter().zip([0, 1, 0]) {
        encloses_rational_point(range, expected.into());
    }
    exact_values(
        &prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap(),
        [q(1, 2), q(1, 4)],
        [q(1, 3), q(1, 4), 0.into()],
        [
            [q(4, 9), 0.into(), 0.into()],
            [0.into(), 1.into(), 0.into()],
        ],
    );
}

/// Refuse the full chart when the weight enclosure contains zero, then certify a restricted UV box.
#[test]
fn positive_native_weights_do_not_turn_denominator_overestimation_into_a_pole() {
    // W=1-3u/2+3u²/2 >=5/8. Its whole Horner enclosure crosses zero.
    let source = Surface::rational_bezier(
        (0..2)
            .map(|v| {
                (0..3)
                    .map(|u| Point3::new(q(u, 2), v.into(), 0.into()))
                    .collect()
            })
            .collect(),
        vec![vec![1.into(), q(1, 4), 1.into()]; 2],
    )
    .unwrap();
    let prepared = prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap();
    let error = prepared
        .enclose(
            &BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap(),
            -64,
            &mut graph(),
            &mut arithmetic(),
        )
        .unwrap_err();
    assert!(matches!(
        error,
        SurfaceRangeError::Expression(ExpressionError::Enclosure {
            source: IntervalError::ContainsZero,
            ..
        })
    ));
    assert!(std::error::Error::source(&error).is_some());
    let narrow = prepared
        .enclose(
            &BoxN::new([d(0, 1, -4), d(0, 1, 0)]).unwrap(),
            -64,
            &mut graph(),
            &mut arithmetic(),
        )
        .unwrap();
    // X(1/16)=(u/4+3u²/4)/W=19/934; X is increasing here.
    contains(
        narrow.coordinates()[0],
        0.into(),
        Rational::from(19) / Rational::from(934),
    );
    let retry = prepared
        .enclose(
            &BoxN::new([d(0, 1, -4), d(0, 1, 0)]).unwrap(),
            -64,
            &mut graph(),
            &mut arithmetic(),
        )
        .unwrap();
    assert_eq!(narrow.evidence().values(), retry.evidence().values());
}

/// Check the coordinates and both derivatives of (u,v,uⁿvᵐ) for unequal degrees, including coarse-grid containment and retry.
#[test]
fn asymmetric_arbitrary_degree_tensor_has_exact_independent_midpoint_derivatives() {
    for (n, m) in [(2, 3), (7, 2), (33, 2)] {
        // Bernstein controls of (u,v,u^n v^m); no degree reduction is assumed.
        let controls = (0..=m)
            .map(|j| {
                (0..=n)
                    .map(|i| Point3::new(q(i, n), q(j, m), i32::from(i == n && j == m).into()))
                    .collect()
            })
            .collect();
        let source = Surface::rational_bezier(
            controls,
            vec![vec![1.into(); n as usize + 1]; m as usize + 1],
        )
        .unwrap();
        let domain = BoxN::new([d(1, 1, -1), d(1, 1, -1)]).unwrap();
        let prepared = prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap();
        let report = prepared
            .enclose(&domain, -128, &mut graph(), &mut arithmetic())
            .unwrap();
        assert_eq!(
            report.coordinates(),
            [&d(1, 1, -1), &d(1, 1, -1), &d(1, 1, -n - m)]
        );
        assert_eq!(
            report.partials()[0],
            [&d(1, 1, 0), &d(0, 0, 0), &d(n.into(), n.into(), 1 - n - m)]
        );
        assert_eq!(
            report.partials()[1],
            [&d(0, 0, 0), &d(1, 1, 0), &d(m.into(), m.into(), 1 - n - m)]
        );
        let coarse = prepared
            .enclose(&domain, -16, &mut graph(), &mut arithmetic())
            .unwrap();
        for (fine, coarse) in report
            .evidence()
            .values()
            .iter()
            .zip(coarse.evidence().values())
        {
            assert!(fine.subset_of(coarse, &mut arithmetic()).unwrap());
        }
        assert_eq!(
            report.evidence().values(),
            prepared
                .enclose(&domain, -128, &mut graph(), &mut arithmetic())
                .unwrap()
                .evidence()
                .values()
        );
    }
}

/// Split both axes at √2/2 and check the coordinates and scaled local partials at the end of the retained child chart.
#[test]
fn algebraic_subdivisions_feed_ranges_with_both_chain_rule_factors() {
    let alpha = (Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap();
    let (u_left, _) = patch().split_u_at(&alpha).unwrap();
    let (both_left, _) = u_left.split_v_at(&alpha).unwrap();
    // S(alpha*u,alpha*v)=(alpha*u,2alpha*v,uv/2).
    let report = enclose(&both_left, &BoxN::new([d(1, 1, 0), d(1, 1, 0)]).unwrap());
    for (range, expected) in [
        (
            report.coordinates()[0],
            Rational::from(1) / Rational::from(2),
        ),
        (report.coordinates()[1], Rational::from(2)),
        (
            report.partials()[0][0],
            Rational::from(1) / Rational::from(2),
        ),
        (report.partials()[1][1], Rational::from(2)),
    ] {
        let bounds = range.to_rational(&mut arithmetic()).unwrap();
        let (lo, hi) = bounds.bounds().unwrap();
        assert!(!lo.is_negative());
        assert!(lo * lo <= expected && hi * hi >= expected);
    }
    for range in [
        report.coordinates()[2],
        report.partials()[0][2],
        report.partials()[1][2],
    ] {
        contains(
            range,
            Rational::from(1) / Rational::from(2),
            Rational::from(1) / Rational::from(2),
        );
    }
    encloses_rational_point(report.partials()[0][1], 0.into());
    encloses_rational_point(report.partials()[1][0], 0.into());
    exact_values(
        &prepare_rational_bezier_surface_ranges(&both_left, &mut graph()).unwrap(),
        [1.into(), 1.into()],
        [alpha.clone(), Real::from(2) * &alpha, q(1, 2)],
        [
            [alpha.clone(), 0.into(), q(1, 2)],
            [0.into(), Real::from(2) * &alpha, q(1, 2)],
        ],
    );
}

/// Check C1 enclosures and the singular-normal diagnostic on constant and rank-one patches.
#[test]
fn constant_and_rank_one_patches_have_c1_ranges_without_an_immersion_claim() {
    for rank_one in [false, true] {
        let source = Surface::rational_bezier(
            vec![
                vec![
                    Point3::new(0.into(), 2.into(), 3.into()),
                    Point3::new(i32::from(rank_one).into(), 2.into(), 3.into()),
                ];
                2
            ],
            vec![vec![1.into(); 2]; 2],
        )
        .unwrap();
        let report = enclose(&source, &BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap());
        assert_eq!(
            report.coordinates(),
            [&d(0, i64::from(rank_one), 0), &d(2, 2, 0), &d(3, 3, 0)]
        );
        assert_eq!(
            report.partials()[0],
            [
                &d(i64::from(rank_one), i64::from(rank_one), 0),
                &d(0, 0, 0),
                &d(0, 0, 0)
            ]
        );
        assert_eq!(report.partials()[1], [&d(0, 0, 0); 3]);
        assert!(matches!(
            source.normal_at(&hypercurve::Point2::new(q(1, 2), q(1, 2)).into()),
            Err(GeometryError::SingularSurfaceParameter)
        ));
    }
}

/// Check empty box publication, invalid UV endpoints on either axis and preparation of an unsupported plane.
#[test]
fn empty_outside_and_unsupported_inputs_remain_distinct() {
    let source = patch();
    let prepared = prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap();
    // Cartesian emptiness is canonical even when the other lane is outside UV.
    let empty = BoxN::new([DyadicInterval::empty(), d(9, 10, 0)]).unwrap();
    let report = prepared
        .enclose(&empty, -64, &mut graph(), &mut arithmetic())
        .unwrap();
    assert!(report.parameters().is_empty());
    assert!(
        report
            .evidence()
            .values()
            .iter()
            .all(DyadicInterval::is_empty)
    );
    let mut publication = ExpressionBudget::new(0, 1);
    let mut no_arithmetic = DyadicBudget::new(0, 0);
    let token = CancellationToken::new();
    token.cancel();
    let mut cancelled = ExpressionBudget::new(0, 0);
    cancelled.cancellation = Some(token);
    assert!(matches!(
        report.native_bounds(&mut cancelled, &mut no_arithmetic),
        Err(SurfaceRangeError::Expression(ExpressionError::Cancelled))
    ));
    let projected = report
        .native_bounds(&mut publication, &mut no_arithmetic)
        .unwrap();
    assert!(projected.bounds().is_none());
    assert!(std::ptr::eq(projected.evidence(), &report));
    assert_eq!(publication.remaining_work(), 0);
    assert!(matches!(
        report.native_bounds(&mut ExpressionBudget::new(0, 0), &mut no_arithmetic),
        Err(SurfaceRangeError::Expression(
            ExpressionError::WorkExhausted
        ))
    ));
    for domain in [
        BoxN::new([d(-1, 0, 0), d(0, 1, 0)]).unwrap(),
        BoxN::new([d(0, 1, 0), d(1, 2, 0)]).unwrap(),
    ] {
        assert!(matches!(
            prepared.enclose(&domain, -64, &mut graph(), &mut arithmetic()),
            Err(SurfaceRangeError::Geometry(
                GeometryError::SurfaceParameterOutsideDomain
            ))
        ));
    }
    let plane = Surface::plane(
        Point3::new(0.into(), 0.into(), 0.into()),
        Vector3::new([1.into(), 0.into(), 0.into()]),
        Vector3::new([0.into(), 1.into(), 0.into()]),
    )
    .unwrap();
    assert!(matches!(
        prepare_rational_bezier_surface_ranges(&plane, &mut graph()),
        Err(SurfaceRangeError::UnsupportedSurface(_))
    ));
}

/// Distinguish cancellation from unsupported input before any tensor work is charged.
#[test]
fn unsupported_surface_ranges_identify_the_original_family() {
    let (o, x, y, z) = (Point3::origin(), Vector3::x(), Vector3::y(), Vector3::z());
    let profile = Curve3::line(
        Point3::new(1.into(), 0.into(), 0.into()),
        Point3::new(2.into(), 0.into(), 0.into()),
    )
    .unwrap();
    for (kind, source) in [
        (
            SurfaceKind::Plane,
            Surface::plane(o.clone(), x.clone(), y.clone()),
        ),
        (
            SurfaceKind::Cylinder,
            Surface::cylinder(o.clone(), x.clone(), y.clone(), z.clone(), 1.into()),
        ),
        (
            SurfaceKind::Sphere,
            Surface::sphere(o.clone(), x.clone(), y.clone(), z.clone(), 1.into()),
        ),
        (
            SurfaceKind::Cone,
            Surface::cone(
                o.clone(),
                x.clone(),
                y.clone(),
                z.clone(),
                (Real::pi() / Real::from(4)).unwrap(),
            ),
        ),
        (
            SurfaceKind::Torus,
            Surface::torus(o.clone(), x, y, z.clone(), 2.into(), 1.into()),
        ),
        (
            SurfaceKind::Extrusion,
            Surface::extrusion(profile.clone(), z.clone()),
        ),
        (SurfaceKind::Revolution, Surface::revolution(profile, o, z)),
    ] {
        let source = source.unwrap();
        let mut budget = ExpressionBudget::new(0, 0);
        let error = prepare_rational_bezier_surface_ranges(&source, &mut budget).unwrap_err();
        assert!(matches!(error, SurfaceRangeError::UnsupportedSurface(actual) if actual == kind));
        assert!(std::error::Error::source(&error).is_none());
        let token = CancellationToken::new();
        token.cancel();
        budget.cancellation = Some(token);
        let cancelled = prepare_rational_bezier_surface_ranges(&source, &mut budget).unwrap_err();
        assert!(matches!(
            std::error::Error::source(&cancelled)
                .unwrap()
                .downcast_ref::<ExpressionError>(),
            Some(ExpressionError::Cancelled)
        ));
    }
}

/// The same clamped bilinear net has different child charts after subdivision.
/// Check the native NURBS split boundary and the Bézier child's full range and local derivatives.
#[test]
fn surface_ranges_preserve_the_carrier_and_child_chart() {
    let knots = vec![0.into(), 0.into(), 1.into(), 1.into()];
    let nurbs = Surface::nurbs(
        1,
        1,
        patch_controls(),
        vec![vec![1.into(); 2]; 2],
        knots.clone(),
        knots,
    )
    .unwrap();
    let cut = q(1, 4);
    let (_, right) = nurbs.split_u_at(&cut).unwrap();
    for source in [&nurbs, &right] {
        assert!(matches!(
            prepare_rational_bezier_surface_ranges(source, &mut graph()),
            Err(SurfaceRangeError::UnsupportedSurface(SurfaceKind::Nurbs))
        ));
        let point = source
            .point_at(&hypercurve::Point2::new(cut.clone(), q(1, 2)).into())
            .unwrap();
        for (axis, expected) in [
            (Vector3::x(), cut.clone()),
            (Vector3::y(), 1.into()),
            (Vector3::z(), q(1, 8)),
        ] {
            assert_eq!(
                point.compare_linear_form(&axis, &expected).unwrap(),
                std::cmp::Ordering::Equal
            );
        }
    }
    assert!(matches!(
        right.point_at(&hypercurve::Point2::new(0.into(), q(1, 2)).into()),
        Err(GeometryError::SurfaceParameterOutsideDomain)
    ));

    // Local s in [0,1] maps to u=1/4+3s/4. All extrema occur at corners.
    let (_, child) = patch().split_u_at(&cut).unwrap();
    let report = enclose(&child, &BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap());
    assert_eq!(report.source().kind(), SurfaceKind::RationalBezier);
    assert_eq!(
        report.coordinates(),
        [&d(1, 4, -2), &d(0, 2, 0), &d(0, 1, 0)]
    );
    assert_eq!(
        report.partials()[0],
        [&d(3, 3, -2), &d(0, 0, 0), &d(0, 3, -2)]
    );
    assert_eq!(
        report.partials()[1],
        [&d(0, 0, 0), &d(2, 2, 0), &d(1, 4, -2)]
    );
}

/// Exercise preparation and query cutoffs, distinguish cancellation, and replay the same UV box with fresh budgets.
#[test]
fn resource_failures_and_cancellation_are_typed_and_retryable() {
    let source = patch();
    let mut g = graph();
    let prepared = prepare_rational_bezier_surface_ranges(&source, &mut g).unwrap();
    let work = 100_000_000 - g.remaining_work();
    for limit in [0, 1, work / 2, work - 1] {
        assert!(matches!(
            prepare_rational_bezier_surface_ranges(
                &source,
                &mut ExpressionBudget::new(1_000_000, limit)
            ),
            Err(SurfaceRangeError::Expression(
                ExpressionError::WorkExhausted
            ))
        ));
    }
    assert!(
        prepare_rational_bezier_surface_ranges(
            &source,
            &mut ExpressionBudget::new(1_000_000, work)
        )
        .is_ok()
    );
    assert!(matches!(
        prepare_rational_bezier_surface_ranges(&source, &mut ExpressionBudget::new(1, 100_000_000)),
        Err(SurfaceRangeError::Expression(
            ExpressionError::SizeExhausted
        ))
    ));
    let domain = BoxN::new([d(1, 2, -2), d(2, 3, -2)]).unwrap();
    let mut g = graph();
    let mut a = arithmetic();
    let reference = prepared.enclose(&domain, -64, &mut g, &mut a).unwrap();
    let work = 100_000_000 - g.remaining_work();
    let arithmetic_work = 1_000_000_000_000 - a.remaining_work();
    for limit in 0..work {
        assert!(
            matches!(
                prepared.enclose(
                    &domain,
                    -64,
                    &mut ExpressionBudget::new(1_000_000, limit),
                    &mut arithmetic()
                ),
                Err(SurfaceRangeError::Expression(
                    ExpressionError::WorkExhausted
                ))
            ),
            "work cutoff {limit}"
        );
    }
    let exact = prepared
        .enclose(
            &domain,
            -64,
            &mut ExpressionBudget::new(1_000_000, work),
            &mut DyadicBudget::new(16384, arithmetic_work),
        )
        .unwrap();
    assert_eq!(reference.evidence().values(), exact.evidence().values());
    let failure = prepared
        .enclose(
            &domain,
            -64,
            &mut graph(),
            &mut DyadicBudget::new(16384, arithmetic_work - 1),
        )
        .unwrap_err();
    assert!(matches!(
        failure,
        SurfaceRangeError::Interval(IntervalError::WorkExhausted)
            | SurfaceRangeError::Expression(ExpressionError::Enclosure {
                source: IntervalError::WorkExhausted,
                ..
            })
            | SurfaceRangeError::Expression(ExpressionError::ArgumentEnclosure {
                source: IntervalError::WorkExhausted,
                ..
            })
    ));
    let token = CancellationToken::new();
    token.cancel();
    let mut cancelled = graph();
    cancelled.cancellation = Some(token);
    assert!(matches!(
        prepare_rational_bezier_surface_ranges(&source, &mut cancelled),
        Err(SurfaceRangeError::Expression(ExpressionError::Cancelled))
    ));
    assert!(matches!(
        prepared.enclose(&domain, -64, &mut cancelled, &mut arithmetic()),
        Err(SurfaceRangeError::Expression(ExpressionError::Cancelled))
    ));
    assert!(matches!(
        reference.native_bounds(&mut cancelled, &mut arithmetic()),
        Err(SurfaceRangeError::Expression(ExpressionError::Cancelled))
    ));
    assert_eq!(
        reference.evidence().values(),
        enclose(&source, &domain).evidence().values()
    );
}

/// Check the six-endpoint projection budget and distinguish touching boxes from an exact 2⁻⁸⁰ gap under both policies.
#[test]
fn spatial_exclusion_preserves_touching_candidates_and_tiny_distinct_gaps() {
    let report = enclose(&patch(), &BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap());
    let projected = report
        .native_bounds(&mut graph(), &mut arithmetic())
        .unwrap();
    let mut short = ExpressionBudget::new(5, 0);
    assert!(matches!(
        report.native_bounds(&mut short, &mut DyadicBudget::new(0, 0)),
        Err(SurfaceRangeError::Expression(
            ExpressionError::SizeExhausted
        ))
    ));
    for work in 0..10 {
        assert!(matches!(
            report.native_bounds(&mut ExpressionBudget::new(6, work), &mut arithmetic()),
            Err(SurfaceRangeError::Expression(
                ExpressionError::WorkExhausted
            ))
        ));
    }
    let mut exact = ExpressionBudget::new(6, 10);
    assert_eq!(
        report
            .native_bounds(&mut exact, &mut arithmetic())
            .unwrap()
            .bounds(),
        projected.bounds()
    );
    assert_eq!(exact.remaining_work(), 0);
    let bounds = projected.bounds().unwrap();
    let tiny = Real::from(2).powi((-80).into()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (minimum_x, expected) in [(Real::one(), true), (Real::one() + &tiny, false)] {
            let outcome = ordered_aabb3s_intersect(
                &bounds.mins,
                &bounds.maxs,
                &Point3::new(minimum_x, 0.into(), 0.into()),
                &Point3::new(2.into(), 2.into(), 1.into()),
                policy,
            );
            assert!(
                matches!(outcome,PredicateOutcome::Decided{value,certainty:Certainty::Exact,..} if value==expected)
            );
        }
    }
}

/// Compare serial and concurrent queries on disjoint interiors with independent worker exhaustion and retry.
#[test]
fn immutable_program_sharing_keeps_worker_budgets_and_domain_evidence_separate() {
    let prepared = prepare_rational_bezier_surface_ranges(&patch(), &mut graph()).unwrap();
    let domains = [
        BoxN::new([d(0, 1, -1), d(1, 2, -1)]).unwrap(),
        BoxN::new([d(1, 2, -1), d(0, 1, -1)]).unwrap(),
    ];
    let serial = domains
        .iter()
        .map(|domain| {
            prepared
                .enclose(domain, -64, &mut graph(), &mut arithmetic())
                .unwrap()
        })
        .collect::<Vec<_>>();
    std::thread::scope(|scope| {
        let workers = domains
            .iter()
            .map(|domain| {
                let prepared = &prepared;
                scope.spawn(move || {
                    // Each worker owns an explicit budget; no implicit shared allowance.
                    let mut exhausted = ExpressionBudget::new(1_000_000, 0);
                    assert!(matches!(
                        prepared.enclose(domain, -64, &mut exhausted, &mut arithmetic()),
                        Err(SurfaceRangeError::Expression(
                            ExpressionError::WorkExhausted
                        ))
                    ));
                    prepared
                        .enclose(domain, -64, &mut graph(), &mut arithmetic())
                        .unwrap()
                })
            })
            .collect::<Vec<_>>();
        for ((worker, expected), domain) in workers.into_iter().zip(&serial).zip(&domains) {
            let actual = worker.join().unwrap();
            assert_eq!(actual.parameters(), domain);
            assert_eq!(actual.evidence().values(), expected.evidence().values());
        }
    });
    let report = prepared
        .enclose(&domains[0], -64, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(report.evidence().values(), serial[0].evidence().values());
}

/// Carry exact ranges of (u,2v,uv) on a dyadic rectangle into three-dimensional box exclusion under both policies.
#[test]
fn native_asymmetric_patch_ranges_feed_certified_spatial_exclusion() {
    // Rows increase v, columns increase u: S(u,v) = (u, 2v, uv).
    let surface = patch();
    let mut graph = ExpressionBudget::new(1_000_000, 100_000_000);
    let mut arithmetic = DyadicBudget::new(16384, 1_000_000_000_000);
    let prepared = prepare_rational_bezier_surface_ranges(&surface, &mut graph).unwrap();
    let domain = BoxN::new([d(1, 2, -2), d(2, 3, -2)]).unwrap();
    let report = prepared
        .enclose(&domain, -64, &mut graph, &mut arithmetic)
        .unwrap();
    assert_eq!(report.parameters(), &domain);
    assert_eq!(
        report.coordinates(),
        [&d(1, 2, -2), &d(2, 3, -1), &d(1, 3, -3)]
    );
    assert_eq!(
        report.partials()[0],
        [&d(1, 1, 0), &d(0, 0, 0), &d(2, 3, -2)]
    );
    assert_eq!(
        report.partials()[1],
        [&d(0, 0, 0), &d(2, 2, 0), &d(1, 2, -2)]
    );
    let projected = report.native_bounds(&mut graph, &mut arithmetic).unwrap();
    assert!(std::ptr::eq(projected.evidence(), &report));
    let bounds = projected.bounds().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert!(matches!(
            ordered_aabb3s_intersect(
                &bounds.mins,
                &bounds.maxs,
                &Point3::new(2.into(), 2.into(), 2.into()),
                &Point3::new(3.into(), 3.into(), 3.into()),
                policy,
            ),
            PredicateOutcome::Decided {
                value: false,
                certainty: Certainty::Exact,
                ..
            }
        ));
    }
}
