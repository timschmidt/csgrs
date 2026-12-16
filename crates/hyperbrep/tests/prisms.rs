//! Exact cylinder and annular cuts with replay and further Boolean operations.

/// Share the exact expectations and replay checks with the prisms benchmark.
#[allow(dead_code)]
#[path = "support/prisms.rs"]
mod acceptance;
use acceptance::{equal, p, q};
use hyperbrep::{BodySet, Matrix4, Real, SolidPointLocation, boolean, builder};

/// Verify complementary half-cylinders and recombination with exactly aligned caps.
#[test]
fn circular_region_extrusion_preserves_measurement_and_continuation() {
    acceptance::same_height_cylinder();
}

/// Check four full-height slab placements in three rotations, including near-coincident
/// caps.
#[test]
fn covering_slabs_preserve_exact_circular_composition() {
    acceptance::covering_cylinders();
}

/// Require continued Boolean operations and correct hole membership after drilling and
/// replay.
#[test]
fn covering_bores_preserve_holes_and_repeated_composition() {
    acceptance::covering_bores();
}

/// Check both radial walls and recovery of the full annulus from complementary halves.
#[test]
fn covering_cut_preserves_annular_material() {
    acceptance::annular_cut();
}

/// Preserve thin caps and distinguish touching and separated slabs from cuts through the
/// interior.
#[test]
fn partial_and_nearly_covering_slabs_keep_their_exact_domain() {
    acceptance::slab_boundaries();
}

/// Rotate z to the oblique 3–4–5 direction and keep an orthogonal section frame.
fn tilt() -> Matrix4 {
    Matrix4::from_row_major([
        q(3, 5),
        0.into(),
        q(4, 5),
        0.into(),
        0.into(),
        1.into(),
        0.into(),
        0.into(),
        q(-4, 5),
        0.into(),
        q(3, 5),
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ])
}

/// Place a short unit cylinder in a common frame. When reflected,
/// the top cap becomes its base and the axis points backwards.
fn short_cylinder(x: Real, y: i32, z: Real, reverse: bool, map: &Matrix4) -> BodySet {
    let scale = if reverse { -1 } else { 1 };
    let height = if reverse { z + Real::from(2) } else { z };
    builder::cylinder(1.into(), 2.into())
        .unwrap()
        .transformed(&Matrix4::affine_nonuniform_scale([
            1.into(),
            1.into(),
            scale.into(),
        ]))
        .unwrap()
        .transformed(&Matrix4::affine_translation([x, y.into(), height]))
        .unwrap()
        .transformed(map)
        .unwrap()
}

/// Check the surviving solid and its defining archive independently.
fn check_cylinder(set: &BodySet, map: &Matrix4) {
    assert_eq!(set.len(), 1);
    let cold = acceptance::reload(set.model(), "surviving cylinder");
    for model in [set.model(), &cold] {
        let body = model.solids().next().unwrap();
        equal(&body.volume().unwrap(), &(Real::from(150) * Real::pi()));
        for (point, location) in [
            (p(4, 0, 2), SolidPointLocation::Inside),
            (p(5, 0, 2), SolidPointLocation::Boundary),
            (p(6, 0, 2), SolidPointLocation::Outside),
        ] {
            assert_eq!(
                body.classify_point(&map.transform_point3(&point).unwrap())
                    .unwrap(),
                location
            );
        }
    }
}

/// Distinct disks fit strictly or touch internally. Both height intervals
/// and the complete disks must nest before either union can reuse the larger solid.
#[test]
fn parallel_cylinder_union_recognizes_containment() {
    for map in [Matrix4::identity(), tilt()] {
        let big = builder::cylinder(5.into(), 6.into())
            .unwrap()
            .transformed(&map)
            .unwrap();
        for (x, z, reverse) in [(1, 1, false), (4, 4, true)] {
            let small = short_cylinder(x.into(), 0, z.into(), reverse, &map);
            for (a, b) in [(&big, &small), (&small, &big)] {
                let receipt = hypercurve::evaluate_under(
                    hypercurve::PredicatePolicy::APPROXIMATE_512,
                    || boolean::union(a, b),
                );
                assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
                let joined = receipt.into_unverified().unwrap();
                check_cylinder(&joined, &map);
                assert!(boolean::difference(&small, &joined).unwrap().is_empty());
            }
        }
    }
}

/// Overlapping world bounds can hide a diagonal radial gap or, after
/// tilting, an axial gap. Keep both components and remove the smaller one.
#[test]
fn parallel_cylinders_separate_in_their_own_frame() {
    let delta = q(1, 1_000_000) * q(1, 1_000_000);
    let map = tilt();
    let big = builder::cylinder(5.into(), 6.into())
        .unwrap()
        .transformed(&map)
        .unwrap();
    for (x, y, z) in [
        (5.into(), 5, 1.into()),
        (Real::from(6) + &delta, 0, 1.into()),
        (1.into(), 0, Real::from(6) + &delta),
    ] {
        let small = short_cylinder(x, y, z, true, &map);
        let joined = boolean::union(&big, &small).unwrap();
        assert_eq!(joined.len(), 2);
        let cold = acceptance::reload(joined.model(), "separated cylinders");
        assert_eq!(cold.solids().count(), 2);
        for (solid, v) in cold.solids().zip([150, 2]) {
            equal(&solid.volume().unwrap(), &(Real::from(v) * Real::pi()));
        }
        assert!(boolean::intersection(&big, &small).unwrap().is_empty());
        check_cylinder(&boolean::difference(&joined, &small).unwrap(), &map);
    }
}

/// Wall tangency and a single shared cap remove no regularized volume.
#[test]
fn parallel_cylinder_difference_ignores_contact_only() {
    let map = Matrix4::identity();
    let big = builder::cylinder(5.into(), 6.into()).unwrap();
    for (x, z) in [(6, 1), (1, 6)] {
        let small = short_cylinder(x.into(), 0, z.into(), false, &map);
        check_cylinder(&boolean::difference(&big, &small).unwrap(), &map);
        assert!(matches!(
            boolean::union(&big, &small),
            Err(hyperbrep::BooleanError::IncompatibleExtrusionSlabs)
        ));
    }
}

/// A protruding disk or a protruding cap defeats containment. The
/// unsupported stepped union must retain a diagnostic valid for cylinders.
#[test]
fn partial_cylinder_overlap_is_not_containment() {
    let map = Matrix4::identity();
    let big = builder::cylinder(5.into(), 6.into()).unwrap();
    let delta = q(1, 1_000_000) * q(1, 1_000_000);
    for (x, z) in [
        (Real::from(4) + &delta, 1.into()),
        (1.into(), Real::from(4) + &delta),
    ] {
        let small = short_cylinder(x, 0, z, false, &map);
        let error = boolean::union(&big, &small).unwrap_err();
        assert!(matches!(
            error,
            hyperbrep::BooleanError::IncompatibleExtrusionSlabs
        ));
        assert!(!error.to_string().contains("non-cylinder"), "{error}");
    }
}
