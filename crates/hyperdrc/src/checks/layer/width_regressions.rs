//! Native island measurements and the scope of geometry failures.

use super::coverage_regressions::{remote, strip};
use super::{min_copper_neck_width, silkscreen_min_width, silkscreen_text_height_readiness};
use crate::geometry::{polygon_to_profile, regions_to_profile};
use crate::report::Severity;
use crate::{PcbRegion, Scalar, Violation};

/// Each reviewer takes the same layer, minimum linear dimension and area threshold.
type Screen = fn(&str, &PcbRegion, &Scalar, &Scalar) -> Vec<Violation>;

/// Copper and legend width findings aggregate shapes in source order.
const WIDTHS: [(Screen, &str); 2] = [
    (min_copper_neck_width, "minimum-copper-neck-width"),
    (silkscreen_min_width, "silkscreen-min-width"),
];

/// The unit disk beyond binary64 range meets all three thresholds at equality.
#[test]
fn clear_native_profiles_need_no_drawing() {
    let disk = remote();
    for screen in [
        min_copper_neck_width as Screen,
        silkscreen_min_width,
        silkscreen_text_height_readiness,
    ] {
        let findings = screen("clear", &disk, &2.into(), &0.into());
        assert!(findings.is_empty(), "{findings:?}");
    }
}

/// Area excludes the disk before any report marker or ring is requested.
#[test]
fn excluded_remote_profile_needs_no_report() {
    let disk = remote();
    for screen in [
        min_copper_neck_width as Screen,
        silkscreen_min_width,
        silkscreen_text_height_readiness,
    ] {
        let findings = screen("excluded", &disk, &3.into(), &4.into());
        assert!(findings.is_empty(), "{findings:?}");
    }
}

/// Width failures must identify the failed source and leave both
/// independently undersized rectangles in the original order.
fn assert_neighbors(layer: &PcbRegion) {
    for (screen, check) in WIDTHS {
        let findings = screen("mixed", layer, &3.into(), &0.into());
        assert_eq!(findings.len(), 2, "{findings:?}");
        let error = &findings[0];
        assert_eq!(error.check(), "geometry-uncertainty");
        assert_eq!(error.severity(), Severity::Error);
        assert_eq!(error.layers(), ["mixed"]);
        assert_eq!(error.island_index(), Some(1));
        assert!(error.message().unwrap().contains(check));
        assert!(error.polygons().is_empty());
        let warning = &findings[1];
        assert_eq!(warning.check(), check);
        assert_eq!(warning.severity(), Severity::Warning);
        assert_eq!(warning.island_index(), None);
        assert_eq!(warning.total_area(), 12.);
        assert_eq!(warning.polygons().len(), 2);
        assert_eq!(warning.polygons()[0].area, 4.);
        assert_eq!(warning.polygons()[1].area, 8.);
    }
}

/// A required report outside the coordinate range is local to the disk.
#[test]
fn preserve_both_sides_of_a_failed_projection() {
    assert_neighbors(
        &regions_to_profile(&[&strip(-4., 1.), &remote(), &strip(4., 2.)], None).unwrap(),
    );
}

/// The middle triangle has finite drawing coordinates but no certified bounds.
#[test]
fn preserve_both_sides_of_a_failed_measurement() {
    let middle = polygon_to_profile(crate::bounds_regressions::uncertain_bounds_polygon(), None);
    assert_neighbors(
        &regions_to_profile(&[&strip(-4., 1.), &middle, &strip(4., 2.)], None).unwrap(),
    );
}

/// Declining two markers preserves distinct identities and the original
/// indices on either side. Both regular strips have apparent height four.
#[test]
fn text_markers_keep_source_indices_and_errors() {
    let disk = remote();
    let layer = regions_to_profile(&[&strip(-4., 1.), &disk, &disk, &strip(4., 2.)], None).unwrap();
    let hits = silkscreen_text_height_readiness("legend", &layer, &5.into(), &0.into());
    assert_eq!(hits.len(), 4, "{hits:?}");
    for (index, hit) in hits.iter().enumerate() {
        assert_eq!(hit.island_index(), Some(index));
        assert_eq!(hit.layers(), ["legend"]);
    }
    for i in [1, 2] {
        assert_eq!(hits[i].check(), "geometry-uncertainty");
        assert!(hits[i].locations().is_empty());
    }
    assert_ne!(hits[1].id(), hits[2].id());
    assert_ne!(hits[1].evidence_id(), hits[2].evidence_id());
    for (i, x) in [(0, -4.), (3, 4.)] {
        assert_eq!(hits[i].check(), "silkscreen-text-height-readiness");
        assert_eq!(hits[i].locations(), [[x, 0.]]);
    }
}

/// Warm successes cannot escape a denied enclosing budget or poison retry.
#[test]
fn shared_denial_invalidates_the_whole_review() {
    let layer = strip(0., 1.);
    for screen in [
        min_copper_neck_width as Screen,
        silkscreen_min_width,
        silkscreen_text_height_readiness,
    ] {
        let run = || screen("denied", &layer, &5.into(), &0.into());
        let before = run();
        assert_eq!(before.len(), 1);
        assert_eq!(before[0].severity(), Severity::Warning);
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                let hits = run();
                assert_eq!(hits.len(), 1);
                assert_eq!(hits[0].check(), "geometry-uncertainty");
                assert_eq!(hits[0].island_index(), None);
            },
        );
        assert!(denied.result.is_err());
        let after = run();
        assert_eq!(after.len(), 1);
        assert_eq!(before[0].evidence_id(), after[0].evidence_id());
    }
}

/// Mix missing reports and narrow profiles across the worker threshold.
/// Both schedulers must match the independent source positions and areas,
/// including the repeated failed source after a run of valid profiles.
#[test]
fn full_layer_order_survives_worker_and_budget_transitions() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let inputs = (0..80)
        .map(|i| match i {
            3 | 69 => remote(),
            _ => strip(f64::from(i * 4), 1.),
        })
        .collect::<Vec<_>>();
    let layer = regions_to_profile(&inputs.iter().collect::<Vec<_>>(), None).unwrap();
    let run = || min_copper_neck_width("ordered", &layer, &3.into(), &0.into());
    let cold = run();
    let serial = with_budget(WorkBudget::UNLIMITED, run).result.unwrap();
    let cancellation = hypercurve::CancellationToken::new();
    cancellation.cancel();
    let cancelled = hypercurve::evaluate_with_cancellable_budget(
        crate::PREDICATE_POLICY,
        WorkBudget::UNLIMITED,
        &cancellation,
        || {
            let failed = run();
            assert_eq!(failed.len(), 1);
            assert_eq!(failed[0].check(), "geometry-uncertainty");
            assert_eq!(failed[0].island_index(), None);
        },
    );
    assert!(cancelled.result.is_err());
    let retry = run();
    for findings in [&cold, &serial, &retry] {
        assert_eq!(findings.len(), 3, "{findings:?}");
        for (error, index) in findings.iter().zip([3, 69]) {
            assert_eq!(error.check(), "geometry-uncertainty");
            assert_eq!(error.island_index(), Some(index));
        }
        let warning = &findings[2];
        assert_eq!(warning.check(), "minimum-copper-neck-width");
        assert_eq!(warning.total_area(), 312.);
        assert_eq!(warning.polygons().len(), 78);
        for (polygon, i) in warning
            .polygons()
            .iter()
            .zip((0..80).filter(|i| ![3, 69].contains(i)))
        {
            assert_eq!(polygon.area, 4.);
            let min_x = polygon
                .exterior
                .iter()
                .map(|p| p[0])
                .reduce(f64::min)
                .unwrap();
            assert_eq!(min_x, f64::from(i * 4) - 0.5);
        }
        assert_eq!(
            serde_json::to_vec(findings).unwrap(),
            serde_json::to_vec(&cold).unwrap()
        );
    }
}

/// A sawtooth edge exceeds the native fragment cap. The review cannot
/// claim an opening loss when it skipped both offset operations.
#[test]
fn complexity_alone_does_not_certify_opening_loss() {
    let mut points = vec![[0., 0.], [256., 0.]];
    points.extend(
        (0..=256)
            .rev()
            .map(|x| [f64::from(x), 4. + f64::from(x % 2)]),
    );
    let profile = polygon_to_profile(crate::geometry::polygon_from_points(points), None);
    let hits = min_copper_neck_width("dense", &profile, &1.into(), &0.into());
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].check(), "minimum-copper-neck-width");
    assert_eq!(hits[0].severity(), Severity::Warning);
    assert_eq!(hits[0].total_area(), 1152.);
    let message = hits[0].message().unwrap();
    assert!(message.contains("1 island(s)"));
    assert!(message.contains("complexity"));
    assert!(!message.contains("removed"), "{message}");
}
