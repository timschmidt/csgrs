//! Independent radial and volume checks for full-turn quadratic profiles.
//! Edit all meridians together to preserve local incidence while challenging
//! the global axis and non-self-intersection proofs.

use hyperbrep::{
    ArchiveLimits, BuildError, ConstructionError, GeometryError, Model, OperationContext,
    PersistenceError, Point3, RawModel, Real, SolidPointLocation, WorkBudget, builder,
};

/// Move the middle control of every matching spatial meridian and its
/// surface together. The end circles and every pcurve stay unchanged.
fn with_middle_radius(source: &str, radius: &Real) -> RawModel {
    let mut data: serde_json::Value = serde_json::from_str(source).unwrap();
    let change = |curve: &mut serde_json::Value| {
        let Some(bezier) = curve.get_mut("RationalBezier") else {
            return false;
        };
        let control = &mut bezier["control_points"][1];
        let [x, y, z]: [Real; 3] = serde_json::from_value(control.clone()).unwrap();
        assert_eq!(&x * &x + &y * &y, Real::one());
        assert_eq!(z, Real::one());
        *control = serde_json::json!([x * radius, y * radius, z]);
        true
    };
    let mut count = 0;
    for curve in data["curves"].as_array_mut().unwrap() {
        count += usize::from(change(curve));
    }
    assert_eq!(count, 4);
    for surface in data["surfaces"].as_array_mut().unwrap() {
        count += usize::from(change(&mut surface["Revolution"]["profile"]));
    }
    assert_eq!(count, 5);
    RawModel::from_json(&data.to_string(), &ArchiveLimits::default()).unwrap()
}

/// Close a quadratic inner wall against the outer radius four.
/// The middle control sets the signed radial extremum halfway up.
fn annulus_profile(b: Real) -> hypercurve::CurvePath2 {
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2, QuadraticBezier2};
    let p = |x, y| Point2::from_values(x, y);
    CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(p(2, 0), p(4, 0)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(4, 0), p(4, 2)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(4, 2), p(2, 2)).unwrap()).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(
            p(2, 2),
            Point2::new(b, Real::one()),
            p(2, 0),
        ))
        .unwrap(),
    ])
    .unwrap()
}

/// Start from a regular solid with four matching meridians and one
/// surface profile so each mutation preserves the shared endpoints.
fn native_annulus_archive() -> String {
    builder::revolve_path(&annulus_profile(Real::one()))
        .unwrap()
        .model()
        .to_json()
        .unwrap()
}

/// At z = 1 the interval of material is [inner, 4]. Integrating
/// π(16 − r²) over the full height gives the volume independently
/// of the profile's signed moments and the order of its edges.
fn check_annulus(model: &Model, inner: &Real) {
    let solid = model.solids().next().unwrap();
    let d = (Real::from(2) - inner) * Real::from(2);
    let expected = Real::from(2)
        * Real::pi()
        * (Real::from(12) + (Real::from(4) * &d / Real::from(3)).unwrap()
            - (Real::from(2) * &d * &d / Real::from(15)).unwrap());
    assert_eq!(
        hyperlimit::compare_reals(
            &solid.volume().unwrap(),
            &expected,
            hyperlimit::PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    for (radius, expected) in [
        (Real::zero(), SolidPointLocation::Outside),
        (inner.clone(), SolidPointLocation::Boundary),
        (
            ((inner + Real::from(4)) / Real::from(2)).unwrap(),
            SolidPointLocation::Inside,
        ),
        (Real::from(4), SolidPointLocation::Boundary),
    ] {
        assert_eq!(
            solid
                .classify_point(&Point3::new(radius, Real::zero(), Real::one()))
                .unwrap(),
            expected
        );
    }
}

/// A positive signed area can hide contact with the outer wall at radius
/// four. For b = 6 the inner wall is tangent. For b = 7 it crosses twice.
#[test]
fn native_revolution_replay_checks_an_interior_self_contact() {
    let source = native_annulus_archive();
    for b in [6, 7] {
        let result = with_middle_radius(&source, &Real::from(b)).validate();
        assert!(
            matches!(
                result,
                Err(PersistenceError::Build(
                    BuildError::SelfIntersectingSolidShell(_)
                ))
            ),
            "radius control {b}, error {:?}",
            result.err()
        );
    }
    let gap: Real = "1e-12".parse().unwrap();
    let near = with_middle_radius(&source, &(Real::from(6) - &gap * Real::from(2)))
        .validate()
        .unwrap();
    check_annulus(&near, &(Real::from(4) - gap));
}

/// Replay must check the whole native profile. The inner quadratic
/// has radius 2 + 2(b − 2)t(1 − t), with minimum 1 + b/2 at t = 1/2.
/// A negative middle control b alone does not prove contact.
#[test]
fn native_revolution_replay_checks_interior_axis_contact() {
    let source = native_annulus_archive();
    for b in [-2, -3] {
        let result = with_middle_radius(&source, &Real::from(b)).validate();
        assert!(
            matches!(
                result,
                Err(PersistenceError::Build(BuildError::Geometry(
                    GeometryError::SingularSurfaceParameter
                )))
            ),
            "radius control {b}, error {:?}",
            result.err()
        );
    }
    let gap: Real = "1e-12".parse().unwrap();
    let valid = with_middle_radius(&source, &(Real::from(-2) + &gap * Real::from(2)))
        .validate()
        .unwrap();
    for model in [
        &valid,
        &RawModel::from_json(&valid.to_json().unwrap(), &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap(),
    ] {
        check_annulus(model, &gap);
        let solid = model.solids().next().unwrap();
        for (radius, expected) in [
            (Real::zero(), SolidPointLocation::Outside),
            (gap.clone(), SolidPointLocation::Boundary),
            (&gap * Real::from(2), SolidPointLocation::Inside),
        ] {
            assert_eq!(
                solid
                    .classify_point(&Point3::new(radius, Real::zero(), Real::one()))
                    .unwrap(),
                expected
            );
        }
    }
}

/// The quadratic's control hull crosses the axis even when its minimum
/// radius is strictly positive. Compare the constructor with the exact
/// formula at mid-height and require replay to retain the same decision.
#[test]
fn native_revolution_distinguishes_clearance_from_control_hull() {
    let gap: Real = "1e-12".parse().unwrap();
    for minimum in [gap.clone(), Real::zero(), -gap.clone()] {
        let b = (&minimum - Real::one()) * Real::from(2);
        let profile = annulus_profile(b);
        for path in [&profile, &profile.reversed().unwrap()] {
            let result = builder::revolve_path(path);
            if minimum != gap {
                assert!(matches!(
                    result,
                    Err(ConstructionError::ProfileCrossesRevolutionAxis)
                ));
                continue;
            }
            let body = result.unwrap();
            let model =
                RawModel::from_json(&body.model().to_json().unwrap(), &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
            check_annulus(&model, &minimum);
            let point = Point3::new(minimum.clone(), Real::zero(), Real::one());
            assert_eq!(
                model
                    .solids()
                    .next()
                    .unwrap()
                    .classify_point(&point)
                    .unwrap(),
                SolidPointLocation::Boundary
            );
        }
    }
}

/// This rational replay uses no charged refinement or promotion. Even
/// so, cancellation must prevent publication and a fresh retry must
/// distinguish the neighboring tangency under either ambient policy.
#[test]
fn native_revolution_replay_recovers_after_denial() {
    let source = native_annulus_archive();
    let gap: Real = "1e-12".parse().unwrap();
    let b = Real::from(-2) + &gap * Real::from(2);
    let raw = with_middle_radius(&source, &b);
    use hypersolve::work_budget::{
        CancellationToken, WorkKind, WorkUsage, with_cancellable_budget,
    };

    let attempt = OperationContext::strict(WorkBudget::ZERO).evaluate(|| raw.validate());
    assert_eq!(attempt.usage, WorkUsage::default());
    check_annulus(&attempt.result.unwrap().unwrap(), &gap);
    let token = CancellationToken::new();
    let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let model = with_middle_radius(&source, &b).validate().unwrap();
        token.cancel();
        model
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            let valid = with_middle_radius(&source, &b).validate().unwrap();
            check_annulus(&valid, &gap);
            assert!(matches!(
                with_middle_radius(&source, &Real::from(-2)).validate(),
                Err(PersistenceError::Build(BuildError::Geometry(
                    GeometryError::SingularSurfaceParameter
                )))
            ));
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// Cut a reloaded narrow annulus at radius three. The outer ring has
/// volume 14π. Reuniting the pieces must recover the complete set.
#[test]
fn native_revolution_after_clearance_proof_accepts_a_coaxial_cut() {
    use hyperbrep::{BodySet, Point2, boolean};
    let gap: Real = "1e-12".parse().unwrap();
    let profile = annulus_profile(Real::from(-2) + &gap * Real::from(2));
    let source = builder::revolve_path(&profile).unwrap();
    let model = RawModel::from_json(
        &source.model().to_json().unwrap(),
        &ArchiveLimits::default(),
    )
    .unwrap()
    .validate()
    .unwrap();
    let original = BodySet::from_solid(model.solids().next().unwrap());
    let tool = builder::revolve(
        &[(3, -1), (5, -1), (5, 3), (3, 3)].map(|(r, z)| Point2::new(r.into(), z.into())),
    )
    .unwrap();
    let ring = boolean::intersection(&original, &tool).unwrap();
    assert_eq!(ring.len(), 1);
    assert_eq!(
        hyperlimit::compare_reals(
            &ring.model().solids().next().unwrap().volume().unwrap(),
            &(Real::from(14) * Real::pi()),
            hyperlimit::PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    let inner = boolean::difference(&original, &tool).unwrap();
    assert_eq!(inner.len(), 1);
    let restored = boolean::union(&ring, &inner).unwrap();
    assert_eq!(restored.len(), 1);
    check_annulus(restored.model(), &gap);
    assert!(
        boolean::symmetric_difference(&restored, &original)
            .unwrap()
            .is_empty()
    );
}

/// The annulus profile triggers one exact box comparison during
/// preflight, again during solid admission and once more on reload.
/// Count those checks on the regular fixture under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn native_revolution_replays_span_separation() {
    use hyperreal::dispatch_trace;

    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        dispatch_trace::reset();
        let receipt = hypercurve::evaluate_under(policy, || {
            let text = dispatch_trace::with_recording(native_annulus_archive);
            let built = dispatch_trace::take_trace();
            let model = dispatch_trace::with_recording(|| {
                RawModel::from_json(&text, &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap()
            });
            let loaded = dispatch_trace::take_trace();
            let count = |trace: &dispatch_trace::TraceSnapshot| {
                trace.path_count(
                    "hyperlimit",
                    "ordered_aabb2s_intersect_coordinates",
                    "exact-rational",
                )
            };
            assert_eq!(count(&built), 2);
            assert_eq!(count(&loaded), 1);
            assert_eq!(model.to_json().unwrap(), text);
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
    }
}
