//! Check the assembly rules that select or exclude registration targets.

use super::{feature, fiducial, native_rectangle, rectangle, uncertain, unknown_zero};
use crate::checks::assembly::*;
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::scalar::scalar;
use crate::{Scalar, Violation};

/// A half-unit square whose width is supplied independently of its height.
fn candidate(width: Scalar) -> CopperFeature {
    let mut pad = fiducial(0.into());
    pad.region = native_rectangle(width, scalar("0.5"));
    pad
}

/// Place only the chosen records on a board without inferred edges.
fn board(copper: Vec<CopperFeature>) -> BoardModel {
    BoardModel {
        source: "assembly fixture".into(),
        copper,
        drills: vec![],
        board_outline: None,
        panel_features: None,
    }
}

/// Put a named pad with the given square side at the origin.
fn pad(net: &str, width: f64) -> CopperFeature {
    let mut pad = feature(CopperKind::Pad, 0.into(), 0., width);
    pad.net = Some(net.into());
    pad
}

/// A connector drill qualifies for both process screens when plated.
fn hole(diameter: Scalar, plated: bool) -> DrillFeature {
    DrillFeature {
        location: [0.into(), 0.into()],
        diameter,
        plated,
        net: Some("CONN".into()),
    }
}

/// A size just below the cutoff prevents registration even if the
/// outward binary64 enclosure spans the cutoff.
#[test]
fn global_count_observes_native_extents_and_aspect_ratio() {
    let below = scalar("0.5") - scalar("1e-50");
    for (width, height, count) in [
        (below, scalar("0.5"), 1),
        (scalar("0.75") - scalar("1e-50"), 1.into(), 1),
        (scalar("0.75"), 1.into(), 0),
        (scalar("0.8") + unknown_zero(), scalar("0.8"), 0),
    ] {
        let mut target = fiducial(0.into());
        target.region = native_rectangle(width, height);
        let hits = fiducial_readiness(&board(vec![target, fiducial(2.into())]), &[], &0.into());
        assert_eq!(hits.len(), count, "{hits:?}");
        if count == 1 {
            assert_eq!(hits[0].check(), "fiducial-readiness");
            assert_eq!(hits[0].locations(), [[2., 0.]]);
        }
    }
}

/// Include board and sidecar holes in the same pad eligibility test.
fn disk_reviews(model: &BoardModel) -> [Vec<Violation>; 3] {
    let zero = Scalar::zero();
    [
        component_hole_clearance_readiness(model, &[hole(4.into(), false)], &[], &zero, &zero),
        press_fit_keepout_readiness(model, &[], &zero, &zero),
        selective_wave_solder_keepout_readiness(model, &[], &zero, &zero),
    ]
}

/// Excluding the short pad as a fiducial would hide three process hazards.
#[test]
fn undersized_unnamed_pad_stays_a_component() {
    let mut model = board(vec![candidate(scalar("0.5") - scalar("1e-50"))]);
    model.drills.push(hole(4.into(), true));
    for (hits, name) in disk_reviews(&model).into_iter().zip([
        "component-hole-clearance-readiness",
        "press-fit-keepout-readiness",
        "selective-wave-solder-keepout-readiness",
    ]) {
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].check(), name);
        assert_eq!(hits[0].polygons().len(), 1);
    }
}

/// Do not treat an undecided pad as either an ordinary component or
/// a known target. A neighboring named component still requires review.
#[test]
fn failed_pad_classification_keeps_independent_disk_hits() {
    let mut model = board(vec![
        candidate(scalar("0.5") + unknown_zero()),
        pad("A", 1.),
    ]);
    model.drills.push(hole(4.into(), true));
    for hits in disk_reviews(&model) {
        assert_eq!(hits.len(), 2, "{hits:?}");
        uncertain(&hits[..1]);
        assert_eq!(hits[0].layers(), ["F.Cu"]);
        assert_eq!(hits[1].polygons().len(), 1);
    }
}

/// Failure to assign a pad to the target set is local to its layer.
/// It cannot certify a count of zero or one on that layer.
#[test]
fn unresolved_fiducial_count_preserves_other_side() {
    let mut second = fiducial(3.into());
    second.layer = "B.Cu".into();
    let model = board(vec![candidate(scalar("0.5") + unknown_zero()), second]);
    let hits = fiducial_readiness(&model, &[], &1.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    assert_eq!(hits[0].layers(), ["B.Cu"]);
    assert_eq!(hits[0].locations(), [[3., 0.]]);
    uncertain(&hits[1..]);
    assert_eq!(hits[1].layers(), ["F.Cu"]);
    assert_eq!(
        fiducial_readiness(&model, &["B.Cu".into()], &1.into()).len(),
        1
    );
}

/// One undecided width must block all affected selection roles under
/// both outer policies. None of these checks can infer exact eligibility.
#[test]
fn ambiguous_pad_has_no_default_assembly_role() {
    let mut model = board(vec![
        candidate(scalar("0.5") + unknown_zero()),
        pad("USB", 1.),
    ]);
    model.board_outline = Some(rectangle(0., 4.));
    let z = Scalar::zero();
    for policy in [
        crate::PREDICATE_POLICY,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let _ = hypercurve::evaluate_under(policy, || {
            for hits in [
                fiducial_readiness(&model, &[], &z),
                fiducial_keepout_readiness(&model, &[], &z, &z),
                component_edge_clearance_readiness(&model, &[], &z),
                component_spacing_readiness(&model, &[], &1.into(), &z),
                connector_rework_clearance_readiness(&model, &[], &1.into(), &z),
                pad_pair_asymmetry_readiness(&model, &[], &1.into(), &2.into(), &2.into()),
            ] {
                uncertain(&hits);
            }
            uncertain(&conformal_coating_keepout_readiness(
                &board(vec![model.copper[0].clone(), pad("A", 1.)]),
                &[],
                &z,
                &z,
            ));
        });
    }
}

/// An unreportable anchor matters only for an actual intrusion.
#[test]
fn clear_keepouts_do_not_project_an_anchor() {
    let model = board(vec![
        fiducial(scalar("1e400")),
        feature(CopperKind::Pad, 10.into(), 10., 1.),
    ]);
    for check in [
        fiducial_keepout_readiness,
        conformal_coating_keepout_readiness,
    ] {
        assert!(check(&model, &[], &1.into(), &0.into()).is_empty());
    }
}

/// A failed middle marker cannot discard either valid pair. Only
/// the registration target is an optical or coating source.
#[test]
fn optical_and_coating_keepouts_preserve_independent_pairs() {
    let mut model = board(vec![
        fiducial(0.into()),
        pad("A", 1.),
        pad("B", 1.),
        pad("C", 1.),
    ]);
    model.copper[2].location[0] = scalar("1e400");
    for check in [
        fiducial_keepout_readiness,
        conformal_coating_keepout_readiness,
    ] {
        let hits = check(&model, &[], &0.into(), &0.into());
        assert_eq!(hits.len(), 3, "{hits:?}");
        uncertain(&hits[1..2]);
        for i in [0, 2] {
            assert_eq!(hits[i].polygons().len(), 1);
            assert_eq!(hits[i].locations().len(), 2);
        }
    }
}

/// Only optical review accepts exact contact with the keepout boundary.
#[test]
fn touching_optical_boundary_is_not_coating_overlap() {
    let mut target = fiducial(0.into());
    target.region = rectangle(0., 1.);
    let model = board(vec![target, feature(CopperKind::Pad, 1.into(), 1., 1.)]);
    let hits = fiducial_keepout_readiness(&model, &[], &0.into(), &0.into());
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].check(), "fiducial-keepout-readiness");
    assert!(hits[0].polygons().is_empty());
    assert!(conformal_coating_keepout_readiness(&model, &[], &0.into(), &0.into()).is_empty());
}

/// An unreportable third pad must leave each rule's first pair intact.
#[test]
fn spacing_and_asymmetry_keep_independent_pairs() {
    let mut model = board(vec![pad("USB", 1.), pad("A", 0.5), pad("B", 0.5)]);
    model.copper[2].location[0] = scalar("1e400");
    for (hits, n) in [
        (
            component_spacing_readiness(&model, &[], &1.into(), &0.into()),
            3,
        ),
        (
            connector_rework_clearance_readiness(&model, &[], &1.into(), &0.into()),
            2,
        ),
        (
            pad_pair_asymmetry_readiness(&model, &[], &1.into(), &2.into(), &2.into()),
            2,
        ),
    ] {
        assert_eq!(hits.len(), n, "{hits:?}");
        assert_eq!(hits[0].locations().len(), 2);
        for failure in &hits[1..] {
            uncertain(std::slice::from_ref(failure));
        }
    }
}

/// An unreportable edge hit must preserve the visible neighbor in
/// both the component and fiducial reviews.
#[test]
fn outline_reviews_keep_independent_markers() {
    for target in [false, true] {
        let mut model = board(vec![pad("A", 1.), pad("B", 1.)]);
        model.board_outline = Some(rectangle(0., 1.));
        model.copper[1].location[0] = scalar("1e400");
        let check = if target {
            for pad in &mut model.copper {
                pad.net = None;
            }
            fiducial_readiness
        } else {
            component_edge_clearance_readiness
        };
        let hits = check(&model, &[], &1.into());
        assert_eq!(hits.len(), 2, "{hits:?}");
        assert_eq!(hits[0].locations(), [[0., 0.]]);
        uncertain(&hits[1..]);
    }
}

/// A terminal tie on either inclusive limit blocks a tooling count.
/// A known exclusion at the other end still settles ineligibility.
#[test]
fn tooling_count_requires_a_diameter_certificate() {
    let model = board(vec![]);
    for i in [1, 3] {
        let drill = hole(Scalar::from(i) + unknown_zero(), false);
        uncertain(&tooling_hole_readiness(
            &model,
            &[drill],
            &1.into(),
            &3.into(),
            &1.into(),
        ));
    }
    let hits = tooling_hole_readiness(
        &model,
        &[hole(Scalar::one() + unknown_zero(), false)],
        &1.into(),
        &0.into(),
        &1.into(),
    );
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].check(), "tooling-hole-readiness");
    assert!(hits[0].locations().is_empty());
}

/// A denied solver scope blocks even empty registration and pair
/// checks. A later unrestricted query must recover.
#[test]
fn assembly_reviews_reject_denied_work_and_retry() {
    let model = board(vec![]);
    let z = Scalar::zero();
    let run = || {
        [
            fiducial_readiness(&model, &[], &z),
            tooling_hole_readiness(&model, &[], &z, &z, &z),
            component_spacing_readiness(&model, &[], &z, &z),
            connector_rework_clearance_readiness(&model, &[], &z, &z),
            pad_pair_asymmetry_readiness(&model, &[], &z, &z, &z),
            fiducial_keepout_readiness(&model, &[], &z, &z),
            conformal_coating_keepout_readiness(&model, &[], &z, &z),
        ]
    };
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for hits in run() {
                uncertain(&hits);
            }
        },
    );
    assert!(denied.result.is_err());
    let retry = run();
    assert_eq!(retry[1][0].check(), "tooling-hole-readiness");
    assert_eq!(retry.iter().map(Vec::len).sum::<usize>(), 1);
}

/// Dyadic boxes give a quarter-unit gap and area ratio four. The two
/// spacing rules use strict gaps. Area review includes the limiting gap
/// but requires a strict ratio excess. Rework always marks the USB pad first.
#[test]
fn spacing_and_area_equality_have_distinct_rules() {
    let second = feature(CopperKind::Pad, 1.into(), 1., 0.5);
    let model = board(vec![second, pad("USB", 1.)]);
    let gap = scalar("0.25");
    let above = &gap + scalar("1e-50");
    for check in [
        component_spacing_readiness,
        connector_rework_clearance_readiness,
    ] {
        assert!(check(&model, &[], &gap, &scalar("0.5")).is_empty());
        uncertain(&check(
            &model,
            &[],
            &(&gap + unknown_zero()),
            &scalar("0.5"),
        ));
    }
    let components = component_spacing_readiness(&model, &[], &above, &scalar("0.5"));
    assert_eq!(components.len(), 1);
    assert_eq!(components[0].locations(), [[1., 0.], [0., 0.]]);
    let rework = connector_rework_clearance_readiness(&model, &[], &above, &1.into());
    assert_eq!(rework.len(), 1);
    assert_eq!(rework[0].locations(), [[0., 0.], [1., 0.]]);
    let compare =
        |limit: Scalar| pad_pair_asymmetry_readiness(&model, &[], &gap, &limit, &1.into());
    assert!(compare(4.into()).is_empty());
    uncertain(&compare(Scalar::from(4) + unknown_zero()));
    let hits = compare(Scalar::from(4) - scalar("1e-50"));
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].locations(), components[0].locations());
}

/// A third pad with a failed source cannot erase a valid area ratio
/// or license treating an unclassified target as an ordinary component.
#[test]
fn failed_area_does_not_erase_a_valid_pair() {
    let mut invalid = pad("INVALID", 1.);
    invalid.region = invalid
        .region
        .with_exact_construction_error("invalid area source");
    let model = board(vec![pad("A", 1.), invalid, pad("B", 0.5)]);
    let hits = pad_pair_asymmetry_readiness(&model, &[], &1.into(), &2.into(), &1.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    uncertain(&hits[..1]);
    assert_eq!(hits[1].check(), "pad-pair-asymmetry-readiness");
}

/// One unresolved diameter does not cancel independent edge warnings.
/// Both inclusive diameters qualify, with the second supplied by sidecar.
#[test]
fn tooling_edge_reviews_keep_eligible_board_and_sidecar_holes() {
    let mut model = board(vec![]);
    model.board_outline = Some(rectangle(0., 2.));
    model.drills.push(hole(1.into(), false));
    let sidecar = [
        hole(Scalar::one() + unknown_zero(), false),
        hole(2.into(), false),
    ];
    let hits = tooling_hole_readiness(&model, &sidecar, &1.into(), &2.into(), &1.into());
    assert_eq!(hits.len(), 3, "{hits:?}");
    uncertain(&hits[..1]);
    for hit in &hits[1..] {
        assert_eq!(hit.check(), "tooling-hole-readiness");
        assert!(hit.message().unwrap().contains("board edge"));
    }
}

/// A bad neighboring shape between two valid overlaps must not
/// truncate either optical or coating review.
#[test]
fn offset_intersection_failures_preserve_both_neighbors() {
    let mut invalid = pad("INVALID", 1.);
    invalid.region = invalid
        .region
        .with_exact_construction_error("invalid blocker");
    let model = board(vec![
        fiducial(0.into()),
        pad("A", 1.),
        invalid,
        pad("B", 1.),
    ]);
    for check in [
        fiducial_keepout_readiness,
        conformal_coating_keepout_readiness,
    ] {
        let hits = check(&model, &[], &0.into(), &0.into());
        assert_eq!(hits.len(), 3, "{hits:?}");
        uncertain(&hits[1..2]);
        for i in [0, 2] {
            assert_eq!(hits[i].polygons().len(), 1);
        }
    }
}
