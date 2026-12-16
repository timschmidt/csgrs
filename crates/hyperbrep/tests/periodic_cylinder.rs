//! The solid proof must depend on the covered domain, not the author's patch count.

// Rustdoc follows the fixture builder through nested geometry for auto traits.
#![cfg_attr(doc, recursion_limit = "256")]

#[path = "support/periodic_cylinder.rs"]
mod fixture;
use hyperbrep::*;

/// Check face and edge counts, native replay and warm classification under five angular partitions and three period lifts.
#[test]
fn full_period_seam_and_unequal_side_partitions_survive_replay() {
    for rectangles in [
        vec![[0, 4, 0, 1]],
        vec![[0, 2, 0, 1], [2, 4, 0, 1]],
        vec![[0, 1, 0, 1], [1, 4, 0, 1]],
        vec![[0, 1, 0, 1], [1, 2, 0, 1], [2, 4, 0, 1]],
        vec![[0, 1, 0, 1], [1, 2, 0, 1], [2, 3, 0, 1], [3, 4, 0, 1]],
    ] {
        for turns in [0, -1, 2] {
            let model = fixture::build(&rectangles, 1, turns).unwrap();
            assert_eq!(model.counts().faces, rectangles.len() + 2);
            assert_eq!(model.counts().edges, 8 + rectangles.len());
            for model in [&model, &fixture::replay(&model)] {
                fixture::check(model);
                fixture::check(model); // warm proof caches
            }
        }
    }
}

/// Verify radius-two solid measurements and locations after three mixed angular and axial tilings.
#[test]
fn axial_t_junctions_and_repeated_seams_cover_exactly_once() {
    for rectangles in [
        vec![[0, 4, 0, 1], [0, 4, 1, 2]],
        vec![[0, 1, 0, 2], [1, 4, 0, 1], [1, 4, 1, 2]],
        vec![[0, 2, 0, 1], [2, 4, 0, 2], [0, 1, 1, 2], [1, 2, 1, 2]],
    ] {
        let model = fixture::build(&rectangles, 2, 0).unwrap();
        fixture::check(&model);
        fixture::check(&fixture::replay(&model));
    }
}

/// Split the shared seam, reflect and replay the solid, then compare the original cylinder with the canonical Boolean operand.
#[test]
fn seam_subdivision_reflection_and_boolean_reuse_the_certificate() {
    let model = fixture::build(&[[0, 4, 0, 1]], 1, 0).unwrap();
    let seam = model
        .edges()
        .find(|e| e.curve().kind() == Curve3Kind::Line)
        .unwrap();
    assert_eq!(model.edge_uses().filter(|u| u.edge() == seam).count(), 2);
    let split = seam
        .split((Real::one() / Real::from(2)).unwrap().into())
        .unwrap()
        .into_model();
    assert_eq!(split.counts().edges, 10);
    fixture::check(&fixture::replay(&split));
    let reflected = split
        .transformed(&Matrix4::affine_nonuniform_scale([
            -Real::one(),
            Real::one(),
            Real::one(),
        ]))
        .unwrap();
    fixture::check(&fixture::replay(&reflected));
    let canonical = builder::cylinder(Real::from(2), Real::from(4)).unwrap();
    let a = BodySet::from_solid(model.solids().next().unwrap());
    let b = canonical;
    fixture::check(boolean::union(&a, &b).unwrap().model());
    fixture::check(boolean::intersection(&a, &b).unwrap().model());
    assert_eq!(boolean::difference(&a, &b).unwrap().bodies().count(), 0);
}

/// Reject missing and multiply covered side cells and each independently reversed archived face.
#[test]
fn invalid_side_coverage_and_archived_orientation_are_rejected() {
    for rectangles in [
        vec![[0, 3, 0, 1]],               // missing quarter
        vec![[0, 4, 0, 1], [0, 4, 0, 1]], // double cover
        vec![[0, 2, 0, 1], [1, 3, 0, 1]], // same area, overlap and gap
    ] {
        assert!(fixture::build(&rectangles, 1, 0).is_err());
    }
    let model = fixture::build(&[[0, 4, 0, 1]], 1, 0).unwrap();
    for face in [0, 1, 2] {
        let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
        let old = raw["faces"][face]["orientation"].as_str().unwrap();
        raw["faces"][face]["orientation"] = serde_json::json!(if old == "Forward" {
            "Reversed"
        } else {
            "Forward"
        });
        assert!(
            RawModel::from_json(&raw.to_string(), &ArchiveLimits::default())
                .unwrap()
                .validate()
                .is_err()
        );
    }
}

/// Independent chart turns on the two axial bands leave both seam uses
/// on their original spatial edges. Recheck a split on the shared rim.
#[test]
fn independently_lifted_cylinder_bands() {
    let model = fixture::build_in_charts(&[[0, 4, 0, 1], [0, 4, 1, 2]], 2, |i| {
        (if i == 0 { -101 } else { 307 }, false)
    })
    .unwrap();
    let cold = fixture::replay(&model);
    fixture::check(&cold);
    let rim = cold
        .edges()
        .find(|edge| {
            edge.curve().kind() == Curve3Kind::CircleArc
                && edge.start().point().try_coordinates().unwrap().z == Real::from(2)
        })
        .unwrap();
    let split = rim
        .split(
            (rim.domain().start().try_real().unwrap() + (Real::pi() / Real::from(4)).unwrap())
                .into(),
        )
        .unwrap()
        .into_model();
    fixture::check(&fixture::replay(&split));
}

/// Transport the full rectangle through a quarter-turn phase and a
/// reversed, translated height chart at the axial T-junction.
#[test]
fn cylinder_wall_uses_coincident_frames() {
    let rectangles = [[0, 1, 0, 2], [1, 4, 0, 1], [1, 4, 1, 2]];
    for first in [false, true] {
        let model = fixture::build_in_charts(&rectangles, 2, |i| (i as i32 - 1, (i == 0) == first))
            .unwrap();
        let cold = fixture::replay(&model);
        fixture::check(&cold);
        let cylinder = builder::cylinder(2.into(), 4.into()).unwrap();
        let body = BodySet::from_solid(cold.solids().next().unwrap());
        fixture::check(boolean::intersection(&body, &cylinder).unwrap().model());
        assert_eq!(
            boolean::difference(&body, &cylinder)
                .unwrap()
                .bodies()
                .count(),
            0
        );
    }
}

/// A unit sphere centered halfway up the cylinder removes 4π/3.
/// The Boolean needs a complete cylinder proof even after reloading
/// the differently charted wall.
fn check_cavity(model: &Model) {
    let ball = builder::sphere(1.into())
        .unwrap()
        .transformed(&Matrix4::affine_translation([0.into(), 0.into(), 2.into()]))
        .unwrap();
    let body = BodySet::from_solid(model.solids().next().unwrap());
    let hollow = boolean::difference(&body, &ball).unwrap();
    let replay = fixture::replay(hollow.model());
    let solid = replay.solids().next().unwrap();
    assert_eq!(
        solid.volume().unwrap(),
        (Real::from(44) * Real::pi() / Real::from(3)).unwrap()
    );
    for (z, expected) in [
        (1, SolidPointLocation::Boundary),
        (2, SolidPointLocation::Outside),
    ] {
        assert_eq!(
            solid
                .classify_point(&Point3::new(0.into(), 0.into(), z.into()))
                .unwrap(),
            expected
        );
    }
}

/// Compare the same cavity on a common chart and on two axial bands
/// separated by 408 complete turns in the authored coordinates.
#[test]
fn independently_lifted_cylinder_cavity() {
    for turns in [[0, 0], [-101, 307]] {
        let model =
            fixture::build_in_charts(&[[0, 4, 0, 1], [0, 4, 1, 2]], 2, |i| (turns[i], false))
                .unwrap();
        check_cavity(&fixture::replay(&model));
    }
}

/// A reversed height axis and a phase shift on part of the wall
/// must not hide a strictly contained void.
#[test]
fn reoriented_cylinder_cavity() {
    for first in [false, true] {
        let model = fixture::build_in_charts(&[[0, 1, 0, 2], [1, 4, 0, 1], [1, 4, 1, 2]], 2, |i| {
            (0, (i == 0) == first)
        })
        .unwrap();
        check_cavity(&fixture::replay(&model));
    }
}

/// Tiling the wall at an intermediate height leaves the same disk product.
/// Intersect a shorter coaxial disk, then remove a narrower full-height bore.
#[test]
fn split_cylinder_preserves_disk_product() {
    let small = builder::cylinder(1.into(), 2.into())
        .unwrap()
        .transformed(&Matrix4::affine_translation([0.into(), 0.into(), 1.into()]))
        .unwrap();
    let drill = builder::cylinder(1.into(), 4.into()).unwrap();
    for reverse in [false, true] {
        let source = fixture::build_in_charts(&[[0, 4, 0, 1], [0, 4, 1, 2]], 2, |i| {
            ([-101, 307][i], reverse && i == 1)
        })
        .unwrap();
        let model = fixture::replay(&source);
        let body = BodySet::from_solid(model.solids().next().unwrap());
        let middle = boolean::intersection(&body, &small).unwrap();
        assert_eq!(middle.len(), 1);
        assert_eq!(
            middle.bodies().next().unwrap().volume().unwrap(),
            Real::from(2) * Real::pi()
        );
        fixture::check(boolean::union(&body, &small).unwrap().model());
        let hollow = boolean::difference(&body, &drill).unwrap();
        assert_eq!(hollow.len(), 1);
        let cold = fixture::replay(hollow.model());
        let tube = cold.solids().next().unwrap();
        assert_eq!(tube.volume().unwrap(), Real::from(12) * Real::pi());
        for (x, pos) in [
            (0, SolidPointLocation::Outside),
            (1, SolidPointLocation::Boundary),
            (2, SolidPointLocation::Boundary),
        ] {
            assert_eq!(
                tube.classify_point(&Point3::new(x.into(), 0.into(), 2.into()))
                    .unwrap(),
                pos
            );
        }
        fixture::check(
            boolean::union(&BodySet::from_solid(tube), &drill)
                .unwrap()
                .model(),
        );
    }
}
