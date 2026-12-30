//! Check curve ownership, replay and transfer of exact parameter evidence.
use super::*;

/// Warm and measure the constructor in both ambient policies.
#[cfg(feature = "dispatch-trace")]
fn check_dispatch(kind: Curve3Kind, build: &dyn Fn() -> GeometryResult<Curve3>) {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            assert_eq!(build().unwrap().kind(), kind);
            dispatch_trace::reset();
            let curve = dispatch_trace::with_recording(build).unwrap();
            let trace = dispatch_trace::take_trace();
            let (rational, certified) = match kind {
                Curve3Kind::Line | Curve3Kind::Translation => (1, 0),
                Curve3Kind::RationalBezier | Curve3Kind::AffineImage => (5, 0),
                Curve3Kind::Nurbs => (8, 0),
                Curve3Kind::CircleArc => (5, 1),
                Curve3Kind::EllipseArc => (6, 1),
                Curve3Kind::Rotation => (5, 2),
                Curve3Kind::PlanarImage => (4, 0),
                Curve3Kind::TensorImage => (3, 0),
            };
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                rational
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                certified
            );
            assert_eq!(
                trace.operation_count("hyperlimit", "compare_reals"),
                rational + certified
            );
            assert_eq!(curve.kind(), kind);
        })
        .certified()
        .unwrap();
    }
}

/// Check each family at parameter zero against its defining point.
/// A replay has fresh owner and chart identities, even for equal maps.
#[test]
fn curve_owner_retry() {
    let check = |kind: Curve3Kind,
                 expected: GeometricPoint3,
                 build: &dyn Fn() -> GeometryResult<Curve3>| {
        #[cfg(feature = "dispatch-trace")]
        check_dispatch(kind, build);
        match kind {
            Curve3Kind::AffineImage => exhausted::<AffineCurve3, _>(0, build),
            Curve3Kind::Rotation => exhausted::<RotationCurve3, _>(0, build),
            Curve3Kind::Translation => exhausted::<TranslationCurve3, _>(0, build),
            Curve3Kind::PlanarImage => exhausted::<PlanarCurve3, _>(0, build),
            Curve3Kind::TensorImage => exhausted::<TensorCurve3, _>(0, build),
            Curve3Kind::Line
            | Curve3Kind::RationalBezier
            | Curve3Kind::Nurbs
            | Curve3Kind::CircleArc
            | Curve3Kind::EllipseArc => {}
        }
        exhausted::<Curve3Data, _>(0, build);
        let curve = build().unwrap();
        assert_eq!(curve.kind(), kind);
        let alias = curve.clone();
        assert!(alias.shares_identity(&curve));
        assert!(alias.shares_parameterization(&curve));
        let replay = || Curve3::from_exact_data(curve.exact_data());
        exhausted::<Curve3Data, _>(0, replay);
        let restored = replay().unwrap();
        assert_eq!(restored.kind(), kind);
        assert!(!restored.shares_identity(&curve));
        assert!(!restored.shares_parameterization(&curve));
        for c in [alias, restored] {
            let point = c.point_at(&r(0).into()).unwrap();
            assert!(point.coincides_with(&expected).unwrap(), "{kind:?}");
        }
    };
    let o = Point3::origin;
    let x = Vector3::x;
    let y = Vector3::y;
    let line = || Curve3::line(o(), p(1, 0, 0));
    let weights = || vec![r(1); 2];
    let controls = || vec![p(1, 2, 3), p(3, 4, 5)];
    check(Curve3Kind::Line, o().into(), &line);
    check(Curve3Kind::RationalBezier, p(1, 2, 3).into(), &|| {
        Curve3::rational_bezier(controls(), weights())
    });
    check(Curve3Kind::Nurbs, p(1, 2, 3).into(), &|| {
        Curve3::nurbs(1, controls(), weights(), [0, 0, 2, 2].map(r).into())
    });
    check(Curve3Kind::CircleArc, p(2, 0, 0).into(), &|| {
        Curve3::circle_arc(o(), x(), y(), r(2), r(0), r(1))
    });
    check(Curve3Kind::EllipseArc, p(3, 0, 0).into(), &|| {
        Curve3::ellipse_arc(o(), x(), y(), r(3), r(2), r(0), r(1))
    });
    let source = line().unwrap();
    check(Curve3Kind::AffineImage, p(0, 2, 3).into(), &|| {
        Curve3::affine_image(
            source.clone(),
            Matrix4::affine_translation([0, 2, 3].map(r)),
        )
    });
    let selected = source
        .point_at(&selected_pcurves::selected().into())
        .unwrap();
    assert!(selected.try_coordinates().is_none());
    check(Curve3Kind::Translation, selected.clone(), &|| {
        Curve3::translation(selected.clone(), Vector3::z())
    });
    check(Curve3Kind::Rotation, p(1, 0, 0).into(), &|| {
        Curve3::rotation(p(1, 0, 0).into(), o(), Vector3::z(), r(0), r(1))
    });
    let uv: Curve2 = LineSeg2::try_new(
        CurvePoint2::from_values(0, 0),
        CurvePoint2::from_values(1, 1),
    )
    .unwrap()
    .try_into()
    .unwrap();
    check(Curve3Kind::PlanarImage, p(3, 2, 1).into(), &|| {
        Curve3::planar_image(uv.clone(), p(3, 2, 1), x(), y())
    });
    let patch = paraboloid();
    check(Curve3Kind::TensorImage, p(-1, -1, 2).into(), &|| {
        Curve3::tensor_image(patch.clone(), uv.clone())
    });
}

/// A rotation trim keeps the original angular law, including under a
/// translated affine image. Reversal changes it even on a full orbit.
#[test]
fn rotation_trim_preserves_parameterization() {
    let orbit = Curve3::rotation(
        p(2, 0, 0).into(),
        Point3::origin(),
        Vector3::z(),
        r(0),
        Real::tau(),
    )
    .unwrap();
    let image =
        Curve3::affine_image(orbit.clone(), Matrix4::affine_translation([0, 0, 3].map(r))).unwrap();
    for (source, z) in [(orbit, 0), (image, 3)] {
        let cut = Real::pi();
        let restrict = || source.subcurve(&r(0), &cut);
        exhausted::<(), _>(0, restrict);
        assert!(source.data.parameterization_identity.get().is_none());
        let left = source.split_at(&cut).unwrap().0;
        let trim = restrict().unwrap();
        assert_points_equal(&trim.end().unwrap(), &p(-2, 0, z));
        assert!(left.shares_parameterization(&source));
        assert!(trim.shares_parameterization(&left));
        assert!(!trim.reversed().unwrap().shares_parameterization(&source));
    }
}

/// A late split failure may neither publish half a curve nor sever
/// the shared chart on retry. Revised unit charts require fresh maps.
#[test]
fn split_and_reverse_retry() {
    let points = || vec![p(0, 0, 0), p(2, 0, 0)];
    let weights = || vec![r(1); 2];
    for spline in [false, true] {
        let source = if spline {
            Curve3::nurbs(1, points(), weights(), [2, 2, 6, 6].map(r).into()).unwrap()
        } else {
            Curve3::rational_bezier(points(), weights()).unwrap()
        };
        let reverse = || source.reversed();
        exhausted::<Point3, _>(0, reverse);
        exhausted::<Real, _>(0, reverse);
        if spline {
            exhausted::<Real, _>(1, reverse);
        }
        let reversed = reverse().unwrap();
        assert_points_equal(&reversed.start().unwrap(), &p(2, 0, 0));
        assert_points_equal(&reversed.end().unwrap(), &p(0, 0, 0));
        assert!(!reversed.shares_parameterization(&source));
        let at = if spline { r(4) } else { q(1, 2) };
        let split = || reversed.split_at(&at);
        exhausted::<Curve3Data, _>(1, split);
        if spline {
            exhausted::<(), _>(0, split);
        }
        let (left, right) = split().unwrap();
        assert_points_equal(&left.end().unwrap(), &p(1, 0, 0));
        assert_points_equal(&right.start().unwrap(), &p(1, 0, 0));
        assert_eq!(left.shares_parameterization(&reversed), spline);
        assert_eq!(left.shares_parameterization(&right), spline);
    }
}

/// Refused corner storage leaves only the source box warm. The composed
/// transform must still translate each extreme exactly on retry.
#[test]
fn affine_bounds_retry() {
    let source = Curve3::line(p(-1, 0, 3), p(1, 2, -1)).unwrap();
    let translate =
        |curve| Curve3::affine_image(curve, Matrix4::affine_translation([1, 2, 3].map(r)));
    let first = translate(source.clone()).unwrap();
    let image = translate(first.clone()).unwrap();
    assert!(!image.shares_parameterization(&first));
    assert!(
        image
            .affine_geometry()
            .unwrap()
            .source
            .shares_identity(&source)
    );
    exhausted::<Point3, _>(0, || image.bounds());
    assert!(image.data.bounds.get().is_none());
    assert!(source.data.bounds.get().is_some());
    let bounds = image.bounds().unwrap();
    assert_points_equal(&bounds.mins, &p(1, 4, 5));
    assert_points_equal(&bounds.maxs, &p(3, 6, 9));
}

/// Concurrent first restrictions must agree on one parameter witness.
/// A surviving descendant owns neither the parent nor its cached box.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn concurrent_chart_restrictions() {
    let mut source = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        r(2),
        r(0),
        Real::tau(),
    )
    .unwrap();
    let weak = source.observe_lifetime();
    source.bounds().unwrap();
    let barrier = std::sync::Barrier::new(2);
    let (left, right) = std::thread::scope(|scope| {
        let a = scope.spawn(|| {
            barrier.wait();
            source.subcurve(&r(0), &Real::pi()).unwrap()
        });
        barrier.wait();
        let b = source.subcurve(&Real::pi(), &Real::tau()).unwrap();
        (a.join().unwrap(), b)
    });
    assert!(left.shares_parameterization(&source));
    assert!(right.shares_parameterization(&source));
    drop(source);
    assert!(weak.upgrade().is_none());
    assert!(left.shares_parameterization(&right));
    assert_points_equal(&left.end().unwrap(), &p(-2, 0, 0));
    assert_points_equal(&right.start().unwrap(), &p(-2, 0, 0));
}
