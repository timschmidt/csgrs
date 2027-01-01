//! Circle evidence through native curve graphs and single-path format dispatch.
use super::*;
use crate::{Point2, RationalQuadraticBezier2};

/// Builds an exact integer fixture coordinate.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Positive middle weight for a unit quarter-circle chart.
fn half_sqrt_two() -> Real {
    r!(1 / 2).sqrt().unwrap()
}

/// The quarter of the unit circle from (1, 0) to (0, 1).
fn quarter() -> RationalQuadraticBezier2 {
    RationalQuadraticBezier2::try_new(
        point(1, 0),
        point(1, 1),
        point(0, 1),
        Real::one(),
        half_sqrt_two(),
        Real::one(),
    )
    .unwrap()
}

/// Attaches a certificate without checking it, as a live construction would.
fn with_circle(conic: RationalQuadraticBezier2, center: Point2, radius_squared: Real) -> Curve2 {
    let circle = triomphe::Arc::new(crate::rational_bezier::RationalQuadraticCircle2 {
        center,
        radius_squared,
        tangent_contacts: None,
    });
    Curve2::try_from(conic.with_retained_conic_provenance(
        Some(circle.implicit_coefficients().unwrap()),
        Some(circle),
    ))
    .unwrap()
}

/// Writes and verifies the definition table independently of path version selection.
fn replay(curve: &Curve2) -> SvgResult<Curve2> {
    let mut writer = GraphWriter::new(1_048_576, 256);
    let reference = writer.curve(curve)?;
    let mut input = writer.count.to_be_bytes().to_vec();
    input.extend_from_slice(&writer.writer.bytes);
    let mut reader = ExactReader::new(&input, 1_048_576);
    let definitions = read_definitions(&mut reader, 256, 64)?;
    assert!(reader.is_empty());
    curve_reference(&definitions, reference as usize).cloned()
}

/// Reads the supporting circle without attempting to recognize one from coordinates.
fn retained_circle(curve: &Curve2) -> Option<(Point2, Real)> {
    match curve.geometry() {
        Some(CurveGeometry2::RationalQuadraticBezier(conic)) => conic
            .retained_circular_conic()
            .map(|circle| (circle.center.clone(), circle.radius_squared.clone())),
        Some(CurveGeometry2::RationalBezier(curve)) => curve
            .retained_circular_conic()
            .map(|circle| (circle.center.clone(), circle.radius_squared.clone())),
        _ => None,
    }
}

/// A standalone path must retain the positive circle through native format selection.
#[test]
fn single_path_keeps_circle_evidence() {
    let curve = with_circle(quarter(), point(0, 0), Real::one());
    let path = CurvePath2::try_new(vec![curve]).unwrap();
    let encoded = super::super::encode_path(&path, 1_048_576, 256).unwrap();
    let restored = super::super::decode_path(&encoded, 1_048_576, 256, 64).unwrap();
    assert_eq!(
        retained_circle(&restored.curves()[0]),
        Some((point(0, 0), Real::one()))
    );
}

/// Degree elevation keeps exact homogeneous controls and the same supporting circle.
#[test]
fn general_rational_path_keeps_degree_controls_and_checked_circle() {
    let native = RationalQuadraticBezier2::try_unit_end_weights(
        point(1, 0),
        Point2::new(Real::one(), r!(4 / 3)),
        Point2::new(r!(-7 / 25), r!(24 / 25)),
        r!(3 / 5),
    )
    .unwrap();
    // Reflect the true center across the endpoint chord. Both endpoints
    // satisfy this second circle but the interior of the arc does not.
    for center in [point(0, 0), Point2::new(r!(18 / 25), r!(24 / 25))] {
        let curve = with_circle(native.clone(), center.clone(), Real::one());
        let Some(CurveGeometry2::RationalQuadraticBezier(conic)) = curve.geometry() else {
            unreachable!()
        };
        let general = crate::RationalBezier2::try_from(conic)
            .unwrap()
            .elevated_to_degree(4)
            .unwrap();
        let path = CurvePath2::try_new(vec![general.clone().try_into().unwrap()]).unwrap();
        let encoded = super::super::encode_path(&path, 1_048_576, 256).unwrap();
        let restored = super::super::decode_path(&encoded, 1_048_576, 256, 64);
        if center == point(0, 0) {
            let restored = restored.unwrap();
            let curve = &restored.curves()[0];
            let Some(CurveGeometry2::RationalBezier(actual)) = curve.geometry() else {
                panic!("expected homogeneous chart")
            };
            assert_eq!(
                actual.homogeneous_controls(),
                general.homogeneous_controls()
            );
            assert_eq!(retained_circle(curve), Some((center, Real::one())));
            let midpoint = Point2::new(r!(3 / 5), r!(4 / 5)).into();
            let crate::CurvePointLocations2::Locations(visits) =
                curve.point_locations(&midpoint).unwrap()
            else {
                panic!("expected one visit to the arc midpoint");
            };
            assert_eq!(visits.len(), 1);
            assert_eq!(
                visits[0]
                    .parameter()
                    .unwrap()
                    .compare(&r!(1 / 2).into())
                    .unwrap(),
                std::cmp::Ordering::Equal
            );
        } else {
            assert!(matches!(restored, Err(SvgError::MalformedInput(_))));
        }
    }
}

/// A projective semicircle with its middle control at infinity stays circular
/// when reached through either a point definition or a parallel support.
#[test]
fn nested_sources_keep_the_checked_homogeneous_circle() {
    use crate::{HomogeneousControl2, RationalBezier2};
    let controls = [(1, 0, 1), (0, 1, 0), (-1, 0, 1)]
        .map(|(x, y, w)| HomogeneousControl2::new(Real::from(x), Real::from(y), Real::from(w)));
    let circle = triomphe::Arc::new(crate::rational_bezier::RationalQuadraticCircle2 {
        center: point(0, 0),
        radius_squared: Real::one(),
        tangent_contacts: None,
    });
    let source = RationalBezier2::from_homogeneous_controls(controls.to_vec())
        .unwrap()
        .with_implicit_quadratic_conic(circle.implicit_coefficients().unwrap(), Some(circle));
    let mut graph = GraphWriter::new(1_048_576, 256);
    let point_source = graph.point_source(&source).unwrap();
    let parallel = graph
        .parallel(
            &BezierParallel2::from_source(BezierParallelSource2::Rational(source), r!(1 / 4))
                .unwrap(),
        )
        .unwrap();
    let mut bytes = graph.count.to_be_bytes().to_vec();
    bytes.extend_from_slice(&graph.writer.bytes);
    let mut reader = ExactReader::new(&bytes, 1_048_576);
    let definitions = read_definitions(&mut reader, 256, 64).unwrap();
    let Definition::Parallel(support) = &definitions[parallel as usize] else {
        panic!("expected parallel")
    };
    let BezierParallelSource2::Rational(source) = support.source() else {
        panic!("expected rational source")
    };
    for curve in [
        curve_reference(&definitions, point_source as usize)
            .unwrap()
            .clone(),
        source.clone().try_into().unwrap(),
    ] {
        assert_eq!(retained_circle(&curve), Some((point(0, 0), Real::one())));
        assert!(
            curve
                .point_at(&r!(1 / 2).into())
                .unwrap()
                .coincides_with(&point(0, 1).into())
                .unwrap()
        );
    }
}

/// The strict checker accepts both finite arc traversals and leaves plain conics unannotated.
#[test]
fn replay_rechecks_and_keeps_a_retained_circle() {
    let curve = with_circle(quarter(), point(0, 0), Real::one());
    let restored = replay(&curve).unwrap();
    let (center, radius_squared) = retained_circle(&restored).unwrap();
    assert_eq!(center, point(0, 0));
    assert_eq!(radius_squared, Real::one());

    // The pole-free major arc about (-1, 1) has a negative interior weight.
    let major = RationalQuadraticBezier2::try_new(
        point(-1, 0),
        point(0, 0),
        point(0, 1),
        Real::one(),
        -half_sqrt_two(),
        Real::one(),
    )
    .unwrap();
    let restored = replay(&with_circle(major, point(-1, 1), Real::one())).unwrap();
    assert_eq!(retained_circle(&restored).unwrap().0, point(-1, 1));

    // Without a certificate the native record is unchanged and none appears.
    let restored = replay(&Curve2::try_from(quarter()).unwrap()).unwrap();
    assert!(retained_circle(&restored).is_none());
}

/// Endpoint agreement cannot certify interior incidence or a positive squared radius.
#[test]
fn replay_rejects_a_certificate_the_curve_does_not_satisfy() {
    // Both endpoints lie on the circle of radius 1 about (1, 1), but the
    // weighted interior control does not.
    for (center, radius_squared) in [
        (point(1, 1), Real::one()),
        (point(0, 0), Real::from(2)),
        (point(0, 0), Real::zero()),
        (point(0, 0), -Real::one()),
    ] {
        let curve = with_circle(quarter(), center, radius_squared);
        assert!(matches!(replay(&curve), Err(SvgError::MalformedInput(_))));
    }
}

/// A homogeneous chart for the unit quarter circle retains its support
/// when the offset construction records the source in a native graph.
#[test]
fn homogeneous_circle_fidelity_round_trip() {
    let chart = RationalQuadraticBezier2::try_new(
        point(1, 0),
        point(1, 1),
        point(0, 1),
        r!(1),
        r!(1),
        r!(2),
    )
    .unwrap();
    let source = with_circle(chart, point(0, 0), r!(1));
    let Some(CurveGeometry2::RationalQuadraticBezier(conic)) = source.geometry() else {
        unreachable!()
    };
    let source = Curve2::try_from(crate::RationalBezier2::try_from(conic).unwrap()).unwrap();
    assert_eq!(retained_circle(&source), Some((point(0, 0), r!(1))));
    let path = CurvePath2::try_new(vec![source]).unwrap();
    let options = crate::BezierParallelVerificationOptions::try_new(r!(1 / 20), 12).unwrap();
    let offset = path
        .approximate_parallel_blend2d_certified(r!(1 / 2), &options)
        .unwrap();
    let curve = &offset.path().curves()[0];
    let graph = encode_path(offset.path(), 1_048_576, 256).unwrap();
    let encoded = curve.to_native_parallel_fidelity_definition().unwrap();
    assert_eq!(encoded, graph);
    let shape = Curve2::inspect_native_parallel_fidelity_definition(&encoded, 1_048_576).unwrap();
    assert_eq!(shape.records, 8);
    assert_eq!(shape.dependency_depth, 2);
    let Some(CurveGeometry2::RationalBezier(candidate)) = curve.geometry() else {
        panic!("expected rational offset")
    };
    let controls = candidate.homogeneous_controls().len();
    assert_eq!(shape.geometry_elements, 3 + controls);
    assert_eq!(shape.degree, 2.max(controls - 1));
    let restored =
        Curve2::from_native_parallel_fidelity_definition(&encoded, Default::default()).unwrap();
    let receipt = restored.parallel_fidelity().unwrap();
    assert_eq!(
        retained_circle(receipt.source_curve()),
        Some((point(0, 0), r!(1)))
    );
    assert_eq!(
        receipt.metric(),
        crate::CurveParallelFidelityMetric2::ExactImage
    );
    assert_eq!(receipt.error_bound(), r!(0));
    assert!(
        restored
            .start()
            .coincides_with(&Point2::new(r!(1 / 2), r!(0)).into())
            .unwrap()
    );
    assert!(
        restored
            .end()
            .coincides_with(&Point2::new(r!(0), r!(1 / 2)).into())
            .unwrap()
    );
    assert_eq!(
        restored.to_native_parallel_fidelity_definition().unwrap(),
        encoded
    );

    // The same envelope can carry a false certificate. Change the
    // squared radius of the source while leaving its controls intact.
    let bytes =
        super::super::decode_bytes(encoded.strip_prefix(PREFIX).unwrap(), 1_048_576).unwrap();
    let mut reader = ExactReader::new(&bytes, 1_048_576);
    assert_eq!(reader.take(4).unwrap(), MAGIC);
    assert_eq!(reader.read_len().unwrap(), 4);
    assert_eq!(reader.read_u8().unwrap(), HOMOGENEOUS_CIRCLE);
    reader.read_curve().unwrap();
    assert_eq!(reader.read_point().unwrap(), point(0, 0));
    let mut forged = ExactWriter::new(1_048_576);
    forged.write_bytes(&bytes[..reader.position]).unwrap();
    assert_eq!(reader.read_real().unwrap(), r!(1));
    forged.write_real(&r!(2)).unwrap();
    forged.write_bytes(&bytes[reader.position..]).unwrap();
    let forged = encode_bytes(PREFIX, &forged.bytes).unwrap();
    assert_eq!(
        Curve2::inspect_native_parallel_fidelity_definition(&forged, 1_048_576)
            .unwrap()
            .records,
        8
    );
    assert!(matches!(
        Curve2::from_native_parallel_fidelity_definition(&forged, Default::default()),
        Err(SvgError::MalformedInput(detail)) if detail.contains("circle certificate")
    ));
}

/// Even immediate radius rejection needs live work. Cancellation
/// during sharing of the checked equation must leave the original
/// conic unannotated and eligible for a fresh proof.
#[test]
fn quadratic_certificate_denial() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let source = quarter();
    let query =
        |radius| source.with_checked_circle_certificate(point(0, 0), radius, &CurveContext::STRICT);
    crate::test_support::after_denial(|| {
        for r in [Real::zero(), Real::one()] {
            assert!(matches!(
                query(r),
                Classification::Uncertain(crate::UncertaintyReason::BudgetExhausted)
            ));
        }
    });
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert!(matches!(
            crate::storage::interrupt_owner::<[Real; 6], _>(0, Some(token.clone()), || query(
                Real::one()
            )),
            Classification::Uncertain(crate::UncertaintyReason::BudgetExhausted)
        ));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(source.retained_circular_conic().is_none());
    assert_eq!(query(Real::zero()), Classification::Decided(None));
    let result = crate::test_support::decided(query(Real::one())).unwrap();
    let circle = result.retained_circular_conic().unwrap();
    assert_eq!(circle.center, point(0, 0));
    assert_eq!(circle.radius_squared, Real::one());
    assert!(circle.tangent_contacts.is_none());
}
