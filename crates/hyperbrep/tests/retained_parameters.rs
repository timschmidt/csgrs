//! Strict spatial inverse queries, selected parameter transport, and finite-domain membership.

use std::cmp::Ordering;

use hyperbrep::{
    Curve3, CurveParameterLocation, GeometryError, OperationContext, Parameter, Point3, Real,
    WorkBudget, WorkKind,
};

/// Build an exact fixture ratio with a nonzero denominator.
fn rational(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Bernstein coefficients of 32t⁵ − 2t − 1 on the unit chart.
fn quintic_controls() -> Vec<Real> {
    // Bernstein controls of 32t^5 - 2t - 1. Its unique unit-interval root
    // lies strictly between 1/2 and 3/4, and has no stored Real view.
    [-5, -7, -9, -11, -13, 145].map(|n| rational(n, 5)).to_vec()
}

/// Require a finite list of visits to the query point and retain their exact parameter data.
fn parameters(curve: &Curve3, query: &Point3) -> Vec<Parameter> {
    let CurveParameterLocation::Parameters(values) = curve.parameters_of(query).unwrap() else {
        panic!("expected a finite nonempty set of exact parameters");
    };
    values
}

/// Independently certify both strict bounds on one selected parameter.
fn assert_between(parameter: &Parameter, lower: Real, upper: Real) {
    assert_eq!(
        parameter.compare(&Parameter::from(lower)).unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        parameter.compare(&Parameter::from(upper)).unwrap(),
        Ordering::Less
    );
}

/// Recover the selected quintic root along each coordinate and locate it on reversed traversal.
#[test]
fn spatial_queries_retain_selected_roots_in_each_projection() {
    for axis in 0..3 {
        let controls = quintic_controls()
            .into_iter()
            .map(|value| {
                let mut coordinates = [Real::zero(), Real::zero(), Real::zero()];
                coordinates[axis] = value;
                let [x, y, z] = coordinates;
                Point3::new(x, y, z)
            })
            .collect();
        let curve = Curve3::rational_bezier(controls, vec![Real::one(); 6]).unwrap();
        let first = parameters(&curve, &Point3::origin());
        assert_eq!(first.len(), 1);
        assert!(first[0].try_real().is_none());
        assert_between(&first[0], rational(1, 2), rational(3, 4));
        let repeated = parameters(&curve, &Point3::origin());
        assert_eq!(first[0].compare(&repeated[0]).unwrap(), Ordering::Equal);
        assert_eq!(
            first[0].compare(&first[0].clone()).unwrap(),
            Ordering::Equal
        );
        let reversed = parameters(&curve.reversed().unwrap(), &Point3::origin());
        assert_eq!(reversed.len(), 1);
        assert!(reversed[0].try_real().is_none());
        assert_between(&reversed[0], rational(1, 4), rational(1, 2));
    }
}

/// Check the third coordinate at the same projected root for constant and varying positive weights.
#[test]
fn selected_root_incidence_replays_the_remaining_spatial_coordinate() {
    for weights in [vec![Real::one(); 6], (1..=6).map(Real::from).collect()] {
        for shift in [Real::zero(), Real::one(), "1e-1000".parse().unwrap()] {
            let controls = quintic_controls()
                .into_iter()
                .zip(&weights)
                .map(|(coefficient, weight)| {
                    let value = (coefficient / weight).unwrap();
                    Point3::new(value.clone(), Real::zero(), Real::from(2) * value + &shift)
                })
                .collect();
            let curve = Curve3::rational_bezier(controls, weights.clone()).unwrap();
            if shift == Real::zero() {
                let values = parameters(&curve, &Point3::origin());
                assert_eq!(values.len(), 1);
                assert!(values[0].try_real().is_none());
                assert_between(&values[0], rational(1, 2), rational(3, 4));
            } else {
                // The x/y projection still has the same selected root. Its z
                // image differs, including at a separation far below binary64.
                assert!(matches!(
                    curve.parameters_of(Point3::origin()).unwrap(),
                    CurveParameterLocation::None
                ));
            }
        }
    }
}

/// Distinguish both positive roots of the quartic even though they map to the same point.
#[test]
fn repeated_spatial_visits_retain_distinct_algebraic_parameters() {
    // (t² - 1/8)(t² - 1/2) has two distinct positive unit-interval roots.
    let curve = Curve3::rational_bezier(
        [3, 3, -2, -12, 21]
            .map(|n| Point3::new(rational(n, 48), Real::zero(), Real::zero()))
            .to_vec(),
        vec![Real::one(); 5],
    )
    .unwrap();
    let values = parameters(&curve, &Point3::origin());
    assert_eq!(values.len(), 2);
    assert!(
        values
            .iter()
            .all(|parameter| parameter.try_real().is_none())
    );
    assert_between(&values[0], Real::zero(), rational(1, 2));
    assert_between(&values[1], rational(1, 2), Real::one());
    assert_eq!(values[0].compare(&values[1]).unwrap(), Ordering::Less);
}

/// Locate both knot-span roots in authored coordinates and count a shared seam once.
#[test]
fn nurbs_queries_preserve_nonunit_charts_and_deduplicate_seams() {
    let scalar_controls = quintic_controls();
    let controls = scalar_controls
        .iter()
        .chain(scalar_controls.iter().rev().skip(1))
        .map(|x| Point3::new(x.clone(), Real::zero(), Real::zero()))
        .collect();
    let knots = std::iter::repeat_n(Real::from(2), 6)
        .chain(std::iter::repeat_n(Real::from(5), 5))
        .chain(std::iter::repeat_n(Real::from(9), 6))
        .collect();
    let curve = Curve3::nurbs(5, controls, vec![Real::one(); 11], knots).unwrap();
    let values = parameters(&curve, &Point3::origin());
    assert_eq!(values.len(), 2);
    assert!(
        values
            .iter()
            .all(|parameter| parameter.try_real().is_none())
    );
    assert_between(&values[0], rational(7, 2), rational(17, 4));
    assert_between(&values[1], Real::from(6), Real::from(7));
    assert_eq!(values[0].compare(&values[1]).unwrap(), Ordering::Less);

    let seam = parameters(
        &curve,
        &Point3::new(Real::from(29), Real::zero(), Real::zero()),
    );
    assert_eq!(seam.len(), 1);
    assert_eq!(seam[0].try_real(), Some(&Real::from(5)));
}

/// Check interior, endpoints and exterior of a constant NURBS preimage component.
#[test]
fn partly_constant_nurbs_preimages_retain_the_complete_interval() {
    let curve = Curve3::nurbs(
        1,
        vec![
            Point3::origin(),
            Point3::origin(),
            Point3::new(Real::one(), Real::zero(), Real::zero()),
        ],
        vec![Real::one(); 3],
        [0, 0, 1, 2, 2].map(Real::from).to_vec(),
    )
    .unwrap();
    let locus = curve.parameters_of(Point3::origin()).unwrap();
    assert!(matches!(&locus, CurveParameterLocation::Components(_)));
    for value in [Real::zero(), rational(1, 2), Real::one()] {
        assert!(locus.contains(&value.into(), curve.domain()).unwrap());
    }
    for value in [rational(-1, 2), rational(3, 2), Real::from(2)] {
        assert!(!locus.contains(&value.into(), curve.domain()).unwrap());
    }
}

/// Reject zero-budget isolation, then recover the selected quintic root on the same curve.
#[test]
fn retained_inverse_queries_retry_after_a_denied_refinement() {
    let curve = Curve3::rational_bezier(
        quintic_controls()
            .into_iter()
            .map(|x| Point3::new(x, Real::zero(), Real::zero()))
            .collect(),
        vec![Real::one(); 6],
    )
    .unwrap();
    let denied = OperationContext::strict(WorkBudget::ZERO)
        .evaluate(|| curve.parameters_of(Point3::origin()));
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let retry = OperationContext::strict(WorkBudget {
        refinements: 512,
        promotions: 0,
    })
    .evaluate(|| parameters(&curve, &Point3::origin()));
    let values = retry.result.unwrap();
    assert_eq!(values.len(), 1);
    assert!(values[0].try_real().is_none());
    assert!(retry.usage.refinements > 0);
}

/// Keep an undecided strict ordering inside an ambient provisional operation.
#[test]
fn parameter_comparison_rejects_ambient_approximate_equality() {
    let difference = tiny_positive_difference();
    let first = Parameter::from(Real::one());
    let second = Parameter::from(Real::one() + difference);
    assert!(matches!(
        first.compare(&second),
        Err(GeometryError::PredicateUnresolved { .. })
    ));
    let provisional = hypercurve::provisional(|| first.compare(&second));
    assert!(matches!(
        provisional.into_unverified(),
        Err(GeometryError::PredicateUnresolved { .. })
    ));
}

/// A cut at x = 1/2 on the bottom edge x = t² selects a positive irrational
/// parameter. Only the scalar view must fail. Check both trims and the
/// shared cut before and after native replay, preserving the input revision.
#[test]
fn topology_transfer_retains_unmaterialized_cuts_without_changing_the_source() {
    use hyperbrep::{ArchiveLimits, Curve3Kind, RawModel, Vector3, builder};
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2, RationalBezier2};

    let p = Point2::from_values;
    let outer = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(vec![p(0, 0), p(0, 0), p(1, 0)], vec![Real::one(); 3])
                .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(1, 0), p(1, 1)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(1, 1), p(0, 1)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(0, 1), p(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let sheet =
        builder::planar_face(&outer, &[], Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let source_counts = sheet.model().counts();
    let cut = Curve3::line(
        Point3::new(rational(1, 2), Real::zero(), Real::zero()),
        Point3::new(rational(1, 2), Real::one(), Real::zero()),
    )
    .unwrap();
    let before = sheet.model().to_json().unwrap();
    let split = sheet.faces().next().unwrap().split_by_curve(&cut).unwrap();
    let bottom = split.details().start_edge().unwrap();
    let top = split.details().end_edge().unwrap();
    let start = Point3::new(rational(1, 2), Real::zero(), Real::zero()).into();
    let end = Point3::new(rational(1, 2), Real::one(), Real::zero()).into();
    assert!(bottom.vertex().point().coincides_with(&start).unwrap());
    assert!(top.vertex().point().coincides_with(&end).unwrap());
    let json = split.model().to_json().unwrap();
    let replay = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), json);
    for model in [split.model(), &replay] {
        assert_eq!(model.counts().faces, 2);
        assert_eq!(model.counts().edges, 7);
        assert_eq!(model.counts().vertices, 6);
        let chord = model
            .edges()
            .nth(split.details().face().edge().index())
            .unwrap();
        assert_eq!(chord.uses().len(), 2);
        assert!(chord.start().point().coincides_with(&start).unwrap());
        assert!(chord.end().point().coincides_with(&end).unwrap());
        let first = model.edges().nth(bottom.first().index()).unwrap();
        let second = model.edges().nth(bottom.second().index()).unwrap();
        assert_eq!(first.curve().kind(), Curve3Kind::RationalBezier);
        assert_eq!(first.curve().index(), second.curve().index());
        assert_eq!(
            first.domain().represented_end().unwrap_err(),
            GeometryError::UnrepresentableParameter
        );
        assert_eq!(
            second.domain().represented_start().unwrap_err(),
            GeometryError::UnrepresentableParameter
        );
        let t = first.domain().end();
        assert_between(t, rational(1, 2), rational(3, 4));
        assert_eq!(t.compare(second.domain().start()).unwrap(), Ordering::Equal);
        assert!(
            first
                .curve()
                .point_at(t)
                .unwrap()
                .coincides_with(&start)
                .unwrap()
        );
    }
    assert_eq!(sheet.model().to_json().unwrap(), before);
    assert_eq!(sheet.model().counts(), source_counts);
}

/// Locate a joint selected point under line reversal and an affine map, and exclude off-line visits.
#[test]
fn selected_spatial_line_inverses_keep_joint_fields_and_all_coordinates() {
    let controls = quintic_controls()
        .into_iter()
        .map(|x| Point3::new(x, Real::zero(), Real::zero()))
        .collect();
    let selector = Curve3::rational_bezier(controls, vec![Real::one(); 6]).unwrap();
    let alpha = parameters(&selector, &Point3::origin())[0].clone();
    let parameter = Parameter::from(Real::zero());
    let source = Curve3::line(Point3::origin(), Point3::new(2.into(), 1.into(), 3.into())).unwrap();
    let alpha_point = source.point_at(&alpha).unwrap();
    assert!(alpha_point.try_coordinates().is_none());
    let target = Curve3::line(
        Point3::new((-2).into(), (-1).into(), (-3).into()),
        Point3::new(4.into(), 2.into(), 6.into()),
    )
    .unwrap();
    let expected = alpha
        .curve_parameter()
        .affine_image(&rational(1, 3), &rational(1, 3))
        .unwrap();
    for (target, expected) in [
        (target.clone(), expected.clone()),
        (
            target.reversed().unwrap(),
            expected.affine_image(&-Real::one(), &Real::one()).unwrap(),
        ),
    ] {
        let CurveParameterLocation::Parameters(locations) =
            target.parameters_of(&alpha_point).unwrap()
        else {
            panic!("one exact line preimage");
        };
        assert_eq!(locations.len(), 1);
        assert_eq!(
            locations[0].curve_parameter().compare(&expected).unwrap(),
            Ordering::Equal
        );
        assert!(
            target
                .point_at(&locations[0])
                .unwrap()
                .coincides_with(&alpha_point)
                .unwrap()
        );
    }
    for height in [
        Real::one(),
        (Real::one() / Real::from(1_u64 << 60)).unwrap(),
    ] {
        let off = Curve3::line(
            Point3::new(0.into(), 0.into(), height.clone()),
            Point3::new(2.into(), 1.into(), Real::from(3) + height),
        )
        .unwrap()
        .point_at(&alpha)
        .unwrap();
        assert!(matches!(
            target.parameters_of(&off).unwrap(),
            CurveParameterLocation::None
        ));
    }
    let transform = hyperbrep::Matrix4::from_row_major(
        [1, 1, 0, 2, 0, 2, 0, -1, 0, 0, -1, 3, 0, 0, 0, 1].map(Real::from),
    );
    let affine = Curve3::affine_image(target.clone(), transform.clone()).unwrap();
    let projected = alpha_point.transformed(&transform).unwrap();
    assert!(projected.try_coordinates().is_none());
    let CurveParameterLocation::Parameters(locations) = affine.parameters_of(&projected).unwrap()
    else {
        panic!("affine inverse preserves selected fields");
    };
    assert_eq!(locations.len(), 1);
    assert_eq!(
        locations[0].curve_parameter().compare(&expected).unwrap(),
        Ordering::Equal
    );
    assert!(
        affine
            .point_at(&locations[0])
            .unwrap()
            .coincides_with(&projected)
            .unwrap()
    );
    let exterior = Curve3::line(
        Point3::new((-4).into(), (-2).into(), (-6).into()),
        Point3::new((-2).into(), (-1).into(), (-3).into()),
    )
    .unwrap();
    assert!(matches!(
        exterior.parameters_of(&alpha_point).unwrap(),
        CurveParameterLocation::None
    ));
    assert!(
        matches!(source.parameters_of(source.point_at(&parameter).unwrap()).unwrap(),CurveParameterLocation::Parameters(points) if points.len()==1)
    );
}

/// Transport a selected nonlinear preimage through reversal and the authored NURBS knot chart.
#[test]
fn native_spline_inverses_consume_joint_selected_spatial_queries() {
    /// Small binomial coefficient for the fixture degrees up to six, zero for k > n.
    fn choose(n: usize, k: usize) -> i32 {
        if k > n {
            return 0;
        }
        (0..k).fold(1, |v, i| v * (n - i) as i32 / (i + 1) as i32)
    }
    /// Express three monomials as Bernstein controls and shift the z coordinate exactly.
    fn monomials(degree: usize, powers: [usize; 3], shift: Real) -> Curve3 {
        let controls = (0..=degree)
            .map(|i| {
                let [x, y, z] = powers.map(|k| rational(choose(i, k), choose(degree, k)));
                Point3::new(x, y, z + &shift)
            })
            .collect();
        Curve3::rational_bezier(controls, vec![Real::one(); degree + 1]).unwrap()
    }
    let selector = Curve3::rational_bezier(
        quintic_controls()
            .into_iter()
            .map(|x| Point3::new(x, 0.into(), 0.into()))
            .collect(),
        vec![Real::one(); 6],
    )
    .unwrap();
    let alpha = parameters(&selector, &Point3::origin()).remove(0);
    let source = monomials(6, [4, 6, 2], Real::zero());
    let query = source.point_at(&alpha).unwrap();
    assert!(query.try_coordinates().is_none());
    let target = monomials(3, [2, 3, 1], Real::zero());
    let CurveParameterLocation::Parameters(found) = target.parameters_of(&query).unwrap() else {
        panic!("one exact spatial preimage");
    };
    assert_eq!(found.len(), 1);
    assert!(found[0].try_real().is_none());
    assert!(
        target
            .point_at(&found[0])
            .unwrap()
            .coincides_with(&query)
            .unwrap()
    );
    // XY alone is insufficient: the same selected query is off this support.
    let shifted = monomials(3, [2, 3, 1], rational(1, 1 << 30) * rational(1, 1 << 30));
    assert!(matches!(
        shifted.parameters_of(&query).unwrap(),
        CurveParameterLocation::None
    ));
    let reversed = target.reversed().unwrap();
    let CurveParameterLocation::Parameters(back) = reversed.parameters_of(&query).unwrap() else {
        panic!("reversed preimage");
    };
    assert_eq!(
        back[0]
            .compare(
                &found[0]
                    .affine_image(&(-Real::one()), &Real::one())
                    .unwrap()
            )
            .unwrap(),
        Ordering::Equal
    );
    let spline = Curve3::nurbs(
        3,
        (0..=3)
            .map(|i| {
                Point3::new(
                    rational(choose(i, 2), choose(3, 2)),
                    rational(choose(i, 3), choose(3, 3)),
                    rational(i as i32, 3),
                )
            })
            .collect(),
        vec![Real::one(); 4],
        [-2, -2, -2, -2, 4, 4, 4, 4]
            .into_iter()
            .map(Real::from)
            .collect(),
    )
    .unwrap();
    let CurveParameterLocation::Parameters(knots) = spline.parameters_of(&query).unwrap() else {
        panic!("authored knot preimage");
    };
    assert_eq!(
        knots[0]
            .compare(&found[0].affine_image(&6.into(), &(-2).into()).unwrap())
            .unwrap(),
        Ordering::Equal
    );
    assert!(
        spline
            .point_at(&knots[0])
            .unwrap()
            .coincides_with(&query)
            .unwrap()
    );
}

/// A strictly positive exponential difference below binary64 resolution.
fn tiny_positive_difference() -> Real {
    let tiny: Real = "1e-2000".parse().unwrap();
    (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap()
}

/// Preserve strict comparison counts on the same non-cardinal visit through
/// a native circle and a retained orbit under both caller policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn circular_and_rotation_inverse_dispatch_keeps_exact_phase() {
    use hyperbrep::Vector3;
    use hyperreal::dispatch_trace;

    let circle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        5.into(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    let orbit = Curve3::rotation(
        Point3::new(5.into(), 0.into(), 0.into()).into(),
        Point3::origin(),
        Vector3::z(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    let query = Point3::new(3.into(), 4.into(), 0.into());
    let expected = Parameter::from(rational(4, 3).atan().unwrap());
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let result = hypercurve::evaluate_under(policy, || {
            for (curve, count) in [(&circle, 15), (&orbit, 13)] {
                dispatch_trace::reset();
                let visits = dispatch_trace::with_recording(|| parameters(curve, &query));
                let trace = dispatch_trace::take_trace();
                assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), count);
                assert_eq!(visits.len(), 1);
                assert!(visits[0].compare(&expected).unwrap().is_eq());
            }
        });
        assert_eq!(result.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// An unresolved axial comparison cannot admit the query. An independently
/// unequal radius still excludes it, even under an ambient approximate policy.
#[test]
fn rotation_inverse_preserves_uncertainty_unless_radius_excludes_the_point() {
    let orbit = Curve3::rotation(
        Point3::new(1.into(), 0.into(), 0.into()).into(),
        Point3::origin(),
        hyperbrep::Vector3::z(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    let gap = tiny_positive_difference();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            assert!(matches!(
                orbit.parameters_of(Point3::new(0.into(), 1.into(), gap.clone())),
                Err(GeometryError::PredicateUnresolved { .. })
            ));
            assert!(matches!(
                orbit
                    .parameters_of(Point3::new(0.into(), 2.into(), gap.clone()))
                    .unwrap(),
                CurveParameterLocation::None
            ));
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// A nearly vertical segment still has an exact parameter chart on its y coordinate.
#[test]
fn line_inverse_uses_a_certified_coordinate_after_an_unresolved_one() {
    let dx = tiny_positive_difference();
    let curve = Curve3::line(
        Point3::origin(),
        Point3::new(dx.clone(), 1.into(), 0.into()),
    )
    .unwrap();
    let t = rational(1, 2);
    let midpoint = Point3::new(&dx * &t, t.clone(), 0.into());
    let found = parameters(&curve, &midpoint);
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].try_real(), Some(&t));
    let off = Point3::new(0.into(), t.clone(), 1.into());
    assert!(matches!(
        curve.parameters_of(off).unwrap(),
        CurveParameterLocation::None
    ));
    let undecided = Point3::new(0.into(), t, 0.into());
    assert!(matches!(
        curve.parameters_of(undecided),
        Err(GeometryError::PredicateUnresolved { .. })
    ));
}

/// A certified yz inverse supplies the parameter while x still governs spatial incidence.
#[test]
fn bezier_inverse_can_skip_an_undecided_projection() {
    let dx = tiny_positive_difference();
    let curve = Curve3::rational_bezier(
        vec![
            Point3::origin(),
            Point3::new(dx.clone(), 0.into(), 1.into()),
        ],
        vec![Real::one(); 2],
    )
    .unwrap();
    let t = rational(1, 2);
    let midpoint = Point3::new(&dx * &t, 0.into(), t.clone());
    let found = parameters(&curve, &midpoint);
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].try_real(), Some(&t));
    assert_eq!(
        curve.point_at(&found[0]).unwrap().try_coordinates(),
        Some(&midpoint)
    );
    assert!(matches!(
        curve
            .parameters_of(Point3::new(1.into(), 0.into(), t.clone()))
            .unwrap(),
        CurveParameterLocation::None
    ));
    assert!(matches!(
        curve.parameters_of(Point3::new(0.into(), 0.into(), t)),
        Err(GeometryError::PredicateUnresolved { .. })
    ));

    let flat = Curve3::rational_bezier(
        vec![Point3::origin(), Point3::new(dx, 0.into(), 0.into())],
        vec![Real::one(); 2],
    )
    .unwrap();
    assert!(matches!(
        flat.parameters_of(Point3::origin()),
        Err(GeometryError::PredicateUnresolved { .. })
    ));

    let constant =
        Curve3::rational_bezier(vec![Point3::origin(); 2], vec![1.into(), 2.into()]).unwrap();
    assert!(matches!(
        constant.parameters_of(Point3::origin()).unwrap(),
        CurveParameterLocation::EntireDomain
    ));
    assert!(matches!(
        constant
            .parameters_of(Point3::new(0.into(), 0.into(), 1.into()))
            .unwrap(),
        CurveParameterLocation::None
    ));
}

/// A later control certifies a varying NURBS even when the first two controls have undecided order.
#[test]
fn nurbs_constant_check_can_use_a_later_control() {
    let curve = Curve3::nurbs(
        2,
        vec![
            Point3::origin(),
            Point3::new(tiny_positive_difference(), 0.into(), 0.into()),
            Point3::new(0.into(), 0.into(), 1.into()),
        ],
        vec![Real::one(); 3],
        [2, 2, 2, 5, 5, 5].map(Real::from).to_vec(),
    )
    .unwrap();
    // In the unit span z = t², so z = 1 has exactly one visit at the final knot.
    let endpoint = Point3::new(0.into(), 0.into(), 1.into());
    let found = parameters(&curve, &endpoint);
    assert_eq!(found.len(), 1);
    assert_eq!(
        found[0].compare(&Real::from(5).into()).unwrap(),
        Ordering::Equal
    );
    assert!(
        curve
            .point_at(&found[0])
            .unwrap()
            .coincides_with(&endpoint.into())
            .unwrap()
    );
}

/// An exact conic phase on either side of an axis remains distinct from that
/// axis after inverse location, including across the negative-x branch cut.
#[test]
fn conic_inverse_keeps_displacements_that_round_to_zero() {
    use hyperbrep::Vector3;
    use hyperreal::RealSign;

    let half_pi = (Real::pi() / Real::from(2)).unwrap();
    for quarter_turns in 0..4 {
        let axis_phase = Real::from(quarter_turns) * &half_pi;
        for side in [-1, 1] {
            let delta = tiny_positive_difference() * Real::from(side);
            let (sin, cos) = (delta.clone().sin(), delta.cos());
            let (x, y) = match quarter_turns {
                0 => (cos, sin),
                1 => (-sin, cos),
                2 => (-cos, -sin),
                _ => (sin, -cos),
            };
            // Keep the original unit-circle witness and also exercise normalization
            // of unequal ellipse radii. The query is exactly on the chosen conic.
            let (curve, point) = if quarter_turns == 1 {
                (
                    Curve3::circle_arc(
                        Point3::origin(),
                        Vector3::x(),
                        Vector3::y(),
                        Real::one(),
                        &axis_phase - &half_pi,
                        &axis_phase + &half_pi,
                    )
                    .unwrap(),
                    Point3::new(x, y, 0.into()),
                )
            } else {
                (
                    Curve3::ellipse_arc(
                        Point3::origin(),
                        Vector3::x(),
                        Vector3::y(),
                        2.into(),
                        3.into(),
                        &axis_phase - &half_pi,
                        &axis_phase + &half_pi,
                    )
                    .unwrap(),
                    Point3::new(Real::from(2) * x, Real::from(3) * y, 0.into()),
                )
            };
            let found = parameters(&curve, &point);
            assert_eq!(found.len(), 1);
            let difference = found[0].try_real().unwrap() - &axis_phase;
            let expected = if side < 0 {
                RealSign::Negative
            } else {
                RealSign::Positive
            };
            assert_eq!(
                difference.refine_sign_until(-8192),
                Some(expected),
                "axis {quarter_turns}, side {side}"
            );
        }
    }
}

/// Both domain constructors require positive width. Only a retained range
/// can use a quintic endpoint without a scalar view.
#[test]
fn trim_admission_distinguishes_invalid_undecided_and_selected_bounds() {
    use hyperbrep::{ParameterDomain, ParameterRange};
    for end in [Real::zero(), -Real::one()] {
        assert_eq!(
            ParameterDomain::new(Real::zero(), end.clone()).unwrap_err(),
            GeometryError::InvalidParameterDomain
        );
        assert_eq!(
            ParameterRange::new(Real::zero().into(), end.into()).unwrap_err(),
            GeometryError::InvalidParameterDomain
        );
    }
    let tiny = tiny_positive_difference();
    let domain_error = ParameterDomain::new(Real::zero(), tiny.clone()).unwrap_err();
    assert!(matches!(
        domain_error,
        GeometryError::PredicateUnresolved { .. }
    ));
    assert_eq!(
        ParameterRange::new(Real::zero().into(), tiny.into()).unwrap_err(),
        domain_error
    );

    let controls = quintic_controls()
        .into_iter()
        .map(|x| Point3::new(x, 0.into(), 0.into()))
        .collect();
    let curve = Curve3::rational_bezier(controls, vec![Real::one(); 6]).unwrap();
    let root = parameters(&curve, &Point3::origin()).remove(0);
    let range = ParameterRange::new(root.clone(), Real::one().into()).unwrap();
    assert!(range.contains(&root).unwrap());
    assert!(range.contains(&rational(3, 4).into()).unwrap());
    assert!(!range.contains(&rational(1, 2).into()).unwrap());
    assert_eq!(
        range.represented_domain().unwrap_err(),
        GeometryError::UnrepresentableParameter
    );
    assert_eq!(range.represented_end().unwrap(), &Real::one());
    assert!(
        curve
            .point_at(range.start())
            .unwrap()
            .coincides_with(&Point3::origin().into())
            .unwrap()
    );
}

/// A height too small to certify can obstruct vertex or edge incidence on a
/// planar sheet. Preserve that refusal through both spatial cut entry points.
#[test]
fn planar_cut_preserves_undecided_boundary_incidence() {
    use hyperbrep::{TopologyEditError, Vector3, builder};
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2};

    let corners = [(0, 0), (1, 0), (1, 1), (0, 1)];
    let outer = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                let (x, y) = corners[i];
                let (u, v) = corners[(i + 1) % 4];
                Curve2::try_from(
                    LineSeg2::try_new(Point2::from_values(x, y), Point2::from_values(u, v))
                        .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let sheet =
        builder::planar_face(&outer, &[], Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let face = sheet.faces().next().unwrap();
    let before = sheet.model().to_json().unwrap();
    for y in [Real::zero(), rational(1, 2)] {
        let base = Point3::new(Real::zero(), y.clone(), Real::zero());
        let start = Point3::new(Real::zero(), y.clone(), tiny_positive_difference());
        let expected = hyperbrep::GeometricPoint3::from_coordinates(base.clone())
            .coincides_with(&start.clone().into())
            .unwrap_err();
        assert!(matches!(
            expected,
            GeometryError::PredicateUnresolved { .. }
        ));
        let end = Point3::new(Real::one(), rational(3, 4), Real::zero());
        let cut = Curve3::line(start, end.clone()).unwrap();
        let expected = TopologyEditError::Geometry(expected);
        assert_eq!(face.split_by_curve(&cut).unwrap_err(), expected);
        assert_eq!(face.split_by_curves(&[cut]).unwrap_err(), expected);
        let outside = Curve3::line(Point3::new(Real::zero(), y, Real::one()), end.clone()).unwrap();
        assert!(matches!(
            face.split_by_curve(&outside),
            Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { .. })
        ));
        let valid = Curve3::line(base, end).unwrap();
        assert_eq!(
            face.split_by_curves(&[valid])
                .unwrap()
                .details()
                .faces()
                .len(),
            2
        );
    }
    assert_eq!(sheet.model().to_json().unwrap(), before);
}

/// A turn beginning at √2 has two seam visits even when the equivalent
/// trigonometric endpoint expressions cannot be compared directly.
#[test]
fn full_turn_inverse_keeps_both_parameter_pairs_at_a_transverse_crossing() {
    use hyperbrep::{CurveCurveIntersection, Vector3};

    let start = Real::from(2).sqrt().unwrap();
    let end = &start + Real::tau();
    let half = Parameter::from(rational(1, 2));
    for curve in [
        Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            start.clone(),
            end.clone(),
        )
        .unwrap(),
        Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            3.into(),
            start,
            end,
        )
        .unwrap(),
    ] {
        for curve in [curve.clone(), curve.reversed().unwrap()] {
            let expected = [curve.domain().start(), curve.domain().end()];
            for point in [curve.start().unwrap(), curve.end().unwrap()] {
                let visits = parameters(&curve, &point);
                assert_eq!(visits.len(), 2);
                for (visit, endpoint) in visits.iter().zip(expected) {
                    assert_eq!(visit.compare(endpoint).unwrap(), Ordering::Equal);
                }

                let line =
                    Curve3::line(point.clone() - Vector3::z(), point + Vector3::z()).unwrap();
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&curve, &line)
                    } else {
                        (&line, &curve)
                    };
                    let CurveCurveIntersection::Points(hits) =
                        first.intersect_curve(second).unwrap()
                    else {
                        panic!("expected isolated seam visits");
                    };
                    assert_eq!(hits.len(), 2);
                    for (hit, endpoint) in hits.iter().zip(expected) {
                        let (angle, t) = if swapped {
                            (&hit.first, &hit.second)
                        } else {
                            (&hit.second, &hit.first)
                        };
                        assert_eq!(angle.compare(endpoint).unwrap(), Ordering::Equal);
                        assert_eq!(t.compare(&half).unwrap(), Ordering::Equal);
                        assert!(
                            hit.point
                                .coincides_with(&line.point_at(t).unwrap())
                                .unwrap()
                        );
                    }
                }
            }
        }
    }
}

/// A positive angular gap, even below binary64 resolution, separates the endpoints.
#[test]
fn less_than_a_full_turn_keeps_distinct_endpoint_images() {
    use hyperbrep::Vector3;

    let start = Real::from(2).sqrt().unwrap();
    let gap: Real = "1e-80".parse().unwrap();
    let end = &start + (Real::tau() - gap);
    let curve = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        5.into(),
        start,
        end,
    )
    .unwrap();
    for curve in [curve.clone(), curve.reversed().unwrap()] {
        for (point, endpoint) in [
            (curve.start().unwrap(), curve.domain().start()),
            (curve.end().unwrap(), curve.domain().end()),
        ] {
            let visits = parameters(&curve, &point);
            assert_eq!(visits.len(), 1);
            assert_eq!(visits[0].compare(endpoint).unwrap(), Ordering::Equal);
        }
    }
}

/// Splitting a full turn removes the full-period witness on each half.
/// Locate both representations of the original seam on the retained endpoints.
#[test]
fn quarter_turn_reduction_preserves_the_seam_across_curve_splits() {
    use hyperbrep::Vector3;

    let start = Real::from(2).sqrt().unwrap();
    let end = &start + Real::tau();
    let cut = &start + Real::pi();
    for curve in [
        Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            start.clone(),
            end.clone(),
        )
        .unwrap(),
        Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            3.into(),
            start,
            end,
        )
        .unwrap(),
    ] {
        let seam = [curve.start().unwrap(), curve.end().unwrap()];
        for parent in [curve.clone(), curve.reversed().unwrap()] {
            let (left, right) = parent.split_at(&cut).unwrap();
            for (part, endpoint) in [
                (&left, parent.domain().start()),
                (&right, parent.domain().end()),
            ] {
                for point in &seam {
                    let visits = parameters(part, point);
                    assert_eq!(visits.len(), 1);
                    assert_eq!(visits[0].compare(endpoint).unwrap(), Ordering::Equal);
                }
            }
        }
    }
}
