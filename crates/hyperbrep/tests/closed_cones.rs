//! Check periodic cone charts against a full frustum and recombine separately archived bands
//! of a longitudinal half.

/// Build the same closed frustum with different seam placements and side chart spans.
#[path = "support/closed_cone.rs"]
mod fixture;
use hyperbrep::*;
use hyperlimit::compare_reals;
use std::cmp::Ordering;

/// Require a support mismatch for a side chart one trillionth of a radian short or long, or
/// covering two turns. Check the single-turn control.
#[test]
fn a_closed_spatial_edge_does_not_authorize_missing_or_repeated_angular_coverage() {
    let tiny = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
    for span in [
        Real::tau() - &tiny,
        Real::tau() + &tiny,
        Real::tau() * Real::from(2),
    ] {
        let error = fixture::with_span(Real::zero(), 0, false, span).unwrap_err();
        assert!(
            matches!(error, BuildError::EdgeUseSupportMismatch),
            "{error:?}"
        );
    }
    check(&fixture::build(Real::zero(), 0, false).unwrap());
}

/// Require first-solid volume 78π, total area (29 + 21√5)π and opposite uses at each edge.
/// At height 3, test the axis, the radius-7/2 boundary and points 10⁻¹² to either side.
fn check(model: &Model) {
    let equal = |a: Real, b: Real| {
        assert_eq!(
            compare_reals(&a, &b, STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        )
    };
    equal(
        model.solids().next().unwrap().volume().unwrap(),
        Real::from(78) * Real::pi(),
    );
    equal(
        model
            .faces()
            .map(|f| f.area().unwrap())
            .fold(Real::zero(), |a, b| a + b),
        (Real::from(29) + Real::from(21) * Real::from(5).sqrt().unwrap()) * Real::pi(),
    );
    let tiny = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
    let radius = (Real::from(7) / Real::from(2)).unwrap();
    for (x, expected) in [
        (Real::zero(), SolidPointLocation::Inside),
        (radius.clone(), SolidPointLocation::Boundary),
        (&radius + &tiny, SolidPointLocation::Outside),
        (&radius - &tiny, SolidPointLocation::Inside),
    ] {
        assert_eq!(
            model
                .solids()
                .next()
                .unwrap()
                .classify_point(&Point3::new(x, 0.into(), 3.into()))
                .unwrap(),
            expected
        );
    }
    for edge in model.edges() {
        let uses = edge.uses().collect::<Vec<_>>();
        assert_eq!(uses.len(), 2);
        assert_ne!(uses[0].direction(), uses[1].direction());
    }
}

/// Vary seam angle, chart lift and spatial traversal. Check topology, exact measures,
/// byte-stable replay, Boolean identities with a separately built frustum and union with
/// empty.
#[test]
fn one_periodic_cone_face_preserves_complete_exact_frustum_and_replay() {
    for (angle, turns, reversed) in [
        (Real::zero(), 0, false),
        (
            (Real::from(4) / Real::from(3)).unwrap().atan().unwrap(),
            -2,
            true,
        ),
        (-Real::pi(), 3, false),
    ] {
        let model = fixture::build(angle, turns, reversed).unwrap();
        assert_eq!(
            (
                model.counts().vertices,
                model.counts().edges,
                model.counts().faces
            ),
            (2, 3, 3)
        );
        check(&model);
        let json = model.to_json().unwrap();
        let replay = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), json);
        check(&replay);
        let body = BodySet::from_solid(replay.solids().next().unwrap());
        let canonical = builder::cone_frustum(5.into(), 2.into(), 6.into()).unwrap();
        check(boolean::union(&body, &canonical).unwrap().model());
        check(boolean::intersection(&body, &canonical).unwrap().model());
        assert_eq!(
            boolean::difference(&body, &canonical)
                .unwrap()
                .bodies()
                .count(),
            0
        );
        check(boolean::union(&BodySet::empty(), &body).unwrap().model());
    }
}

/// Revalidate both imported bands, unite them in each order and reload. Require half the
/// frustum volume and half its exterior area plus the 42-unit cut face. Probe both sides and
/// the seam, then subtract the result from itself.
#[test]
fn independently_lifted_cone_bands_reunite_after_cold_archive_replay() {
    let load = |text: &str| {
        let model = RawModel::from_json(text, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        BodySet::from_solid(model.solids().next().unwrap())
    };
    let band = load(include_str!("fixtures/cone-imported-band.json"));
    let lower = load(include_str!("fixtures/cone-imported-lower.json"));
    for (a, b) in [(&band, &lower), (&lower, &band)] {
        let union = boolean::union(a, b).unwrap();
        let replay = load(&union.model().to_json().unwrap());
        let solid = replay.bodies().next().unwrap();
        assert_eq!(
            compare_reals(
                &solid.volume().unwrap(),
                &(Real::from(39) * Real::pi()),
                STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let area = replay
            .model()
            .faces()
            .map(|f| f.area().unwrap())
            .fold(Real::zero(), |a, b| a + b);
        let expected = ((Real::from(29) + Real::from(21) * Real::from(5).sqrt().unwrap())
            * Real::pi()
            / Real::from(2))
        .unwrap()
            + Real::from(42);
        assert_eq!(
            compare_reals(&area, &expected, STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (x, y, expected) in [
            (1, 1, SolidPointLocation::Inside),
            (-1, -1, SolidPointLocation::Outside),
            (0, 0, SolidPointLocation::Boundary),
        ] {
            assert_eq!(
                solid
                    .classify_point(&Point3::new(x.into(), y.into(), 3.into()))
                    .unwrap(),
                expected
            );
        }
        assert_eq!(
            boolean::difference(&replay, &replay)
                .unwrap()
                .bodies()
                .count(),
            0
        );
    }
}

/// Select the same interior position on both seam uses.
#[path = "support/quintic_split.rs"]
mod quintic_split;

/// Recover a quintic edge parameter through the opposite seam maps at
/// longitudes 6π and 8π. Both cone images must equal (5−3t,0,6t).
/// Split there and require exact measures, fresh validation and
/// Boolean identity with an independently built frustum.
#[test]
fn selected_cone_ruling_on_both_seam_lifts() {
    let model = fixture::build(Real::zero(), 3, true).unwrap();
    let archive = model.to_json().unwrap();
    let replay = RawModel::from_json(&archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    let root = quintic_split::parameter();
    for solid in [&model, &replay] {
        let seam = solid
            .edges()
            .find(|edge| edge.curve().kind() == Curve3Kind::Line)
            .unwrap();
        let expected = seam.curve().point_at(&root).unwrap();
        assert_eq!(
            expected.compare_linear_form(&Vector3::new([2.into(), 0.into(), 1.into()]), &10.into()),
            Ok(Ordering::Equal)
        );
        let mut turns = Vec::new();
        for side in seam.uses() {
            let local = side.pcurve_parameter_at(&root).unwrap();
            assert_eq!(
                side.edge_parameter_at(&local).unwrap().compare(&root),
                Ok(Ordering::Equal)
            );
            let uv = side.pcurve().point_at(&local).unwrap();
            assert!(uv.coordinates().is_none());
            let surface = side.wire().face().surface();
            let image = surface.point_at(&uv).unwrap();
            assert!(image.coincides_with(&expected).unwrap());
            let angle = uv.affine_form(1.into(), 0.into(), 0.into());
            // The forward seam runs up the frustum, from far to
            // near in the downward cone frame, on the lower lift.
            let lift = if side.direction() == Direction::Forward {
                3
            } else {
                4
            };
            assert_eq!(
                angle
                    .compare_to_real(&(Real::from(lift) * Real::tau()))
                    .unwrap(),
                Ordering::Equal
            );
            turns.push(lift);
        }
        turns.sort_unstable();
        assert_eq!(turns, [3, 4]);
        let split = seam.split(root.clone()).unwrap();
        check(split.model());
        let encoded = split.model().to_json().unwrap();
        let restored = RawModel::from_json(&encoded, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(restored.to_json().unwrap(), encoded);
        check(&restored);
        assert_eq!(restored.vertices().len(), 3);
        assert!(
            restored
                .vertices()
                .any(|v| v.point().coincides_with(&expected).unwrap())
        );
        let body = BodySet::from_solid(restored.solids().next().unwrap());
        let canonical = builder::cone_frustum(5.into(), 2.into(), 6.into()).unwrap();
        check(boolean::intersection(&body, &canonical).unwrap().model());
        assert_eq!(
            boolean::difference(&body, &canonical)
                .unwrap()
                .bodies()
                .count(),
            0
        );
    }
}

/// Require certified agreement under both policies. Count exact
/// rational comparisons through the split, archive and Boolean queries.
#[cfg(feature = "dispatch-trace")]
#[test]
fn selected_cone_seam_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            dispatch_trace::reset();
            dispatch_trace::with_recording(selected_cone_ruling_on_both_seam_lifts);
            dispatch_trace::take_trace().path_count("hyperlimit", "compare_reals", "exact-rational")
        });
        let count = if cfg!(debug_assertions) { 3050 } else { 3040 };
        assert_eq!(receipt.certified().unwrap(), count);
    }
}
