//! Refuse individual support buffers on integer and symbolic fixtures, then retry against
//! the same inputs. These tests do not inject failures inside scalar arithmetic.

use hyperlimit::{
    Escalation, Plane3, Point3, PredicateOutcome, PredicatePolicy, RefinementNeed, SupportDop3,
    SupportDopAabb3SlabReport, SupportDopAxis3, SupportDopPlaneRelation, SupportDopRelation,
    SupportDopValidationError, SupportSlab3, WitnessedSupportDop3, WitnessedSupportSlab3,
};
use std::alloc::Layout;

/// Share the unresolved symbolic control with the library's policy tests.
#[path = "../src/test_support/terminal.rs"]
mod terminal;
use terminal::terminally_unresolved_zero as terminal_zero;

/// Require a certified decision on each successful integer control.
#[path = "support/certified.rs"]
mod receipt;
/// Restrict the one-shot refusal to this test thread.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

use receipt::certified;
use test_allocation::{refuse, try_refuse};

/// Exercise both policies without granting a qualified result on rational controls.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// Use equal coordinates to make every orthogonal projection equal to the input.
fn diagonal(n: i64) -> Point3 {
    Point3::new(n.into(), n.into(), n.into())
}

/// A failed reservation cannot publish a value or request more scalar precision.
#[track_caller]
fn storage_refusal<T: std::fmt::Debug>(outcome: PredicateOutcome<T>) {
    assert!(
        matches!(
            outcome,
            PredicateOutcome::Unknown {
                needed: RefinementNeed::StorageUnavailable,
                stage: Escalation::Undecided,
            }
        ),
        "{outcome:?}"
    );
}

/// Rejecting an invalid first axis needs no slab storage. A failed raw
/// conversion leaves both source witnesses available for replay.
#[test]
fn slab_reservation_and_conversion_preserve_inputs() {
    let points = [diagonal(-2), diagonal(2)];
    let axes = SupportDopAxis3::kdop26_axes();
    let general = axes.map(SupportDopAxis3::to_point3);
    let witnessed = Some(Layout::array::<WitnessedSupportSlab3>(axes.len()).unwrap());
    let raw = Some(Layout::array::<SupportSlab3>(axes.len()).unwrap());
    for policy in POLICIES {
        let build =
            |axes: &[SupportDopAxis3]| WitnessedSupportDop3::build(&points, axes, None, policy);
        let mut invalid = axes;
        invalid[0] = SupportDopAxis3::new([0; 3]);
        let (result, used) = try_refuse(witnessed, 0, || build(&invalid));
        assert_eq!(used, None);
        assert_eq!(
            certified(result).unwrap_err(),
            SupportDopValidationError::ZeroAxis
        );

        storage_refusal(refuse(witnessed, 0, || build(&axes)));
        let support = certified(build(&axes)).unwrap();
        assert!(refuse(raw, 0, || support.to_support_dop3()).is_err());
        certified(support.replay(&points, policy)).unwrap();
        let converted = support.to_support_dop3().unwrap();
        assert_eq!(converted.source_point_count(), 0);

        let from_points = || SupportDop3::from_points(&general, &points, policy);
        storage_refusal(refuse(raw, 0, from_points));
        let direct = certified(from_points());
        assert_eq!(direct.source_point_count(), 2);
        assert_eq!(direct.slabs(), converted.slabs());
        assert_eq!(direct.slabs()[9].max, hyperreal::Real::from(6));
    }
}

/// Force growth after earlier axes changed. Rebuild a displaced witness
/// or extend both bounds with repeated non-witness indices. The entire
/// original carrier must replay after either refused replacement.
#[test]
fn refused_undo_growth_restores_every_axis() {
    let axes = [SupportDopAxis3::new([1, 0, 0]); 8];
    let points = [diagonal(-2), diagonal(2), diagonal(0), diagonal(1)];
    let mut undo = Vec::<(usize, WitnessedSupportSlab3)>::new();
    undo.try_reserve(1).unwrap();
    let first = Some(Layout::array::<(usize, WitnessedSupportSlab3)>(undo.capacity()).unwrap());
    let growth = Some(Layout::array::<(usize, WitnessedSupportSlab3)>(8).unwrap());
    assert_ne!(first, growth);
    for policy in POLICIES {
        let original =
            certified(WitnessedSupportDop3::build(&points, &axes, None, policy)).unwrap();
        for (indices, lo, hi) in [([0, 1, 0], 0, 1), ([2, 3, 2], 2, 3)] {
            let mut updated = points.clone();
            updated[lo] = diagonal(-4);
            updated[hi] = diagonal(5);
            let mut support = original.clone();
            for layout in [first, growth] {
                storage_refusal(refuse(layout, 0, || {
                    support.refresh(&updated, &indices, policy)
                }));
                assert_eq!(support, original);
                certified(support.replay(&points, policy)).unwrap();
            }

            let report = certified(support.refresh(&updated, &indices, policy)).unwrap();
            assert_eq!(report.changed_vertices, 3);
            assert_eq!(report.axes_unchanged, 0);
            assert_eq!(report.axes_rebuilt, if lo == 0 { 8 } else { 0 });
            assert_eq!(report.axes_extended, if lo == 2 { 8 } else { 0 });
            for slab in &support.slabs {
                assert_eq!((slab.min.vertex, slab.max.vertex), (lo, hi));
                assert_eq!(slab.min.distance, hyperreal::Real::from(-4));
                assert_eq!(slab.max.distance, hyperreal::Real::from(5));
            }
            certified(support.replay(&updated, policy)).unwrap();
        }
        let mut support = original.clone();
        let (result, used) = try_refuse(first, 0, || support.refresh(&points, &[2], policy));
        assert_eq!(used, None);
        assert_eq!(certified(result).unwrap().axes_unchanged, 8);
        assert_eq!(support, original);
    }
}

/// The box wrapper and source replay must preserve the report allocation
/// failure. Both plane sides share one scratch system per classification
/// or local validation, including when replay requests a fresh comparison.
#[test]
fn report_refusals_reach_wrappers_and_source_replay() {
    let axes = SupportDopAxis3::orthogonal_axes().map(SupportDopAxis3::to_point3);
    let points = [diagonal(-2), diagonal(2)];
    let plane = Plane3::new(axes[0].clone(), 0.into());
    let reports = Some(Layout::array::<SupportDopAabb3SlabReport>(3).unwrap());
    let carrier = Some(Layout::array::<Plane3>(6).unwrap());
    let side = Some(Layout::array::<Plane3>(7).unwrap());
    for policy in POLICIES {
        let dop = certified(SupportDop3::from_points(&axes, &points, policy));
        let [min, max] = &points;
        storage_refusal(refuse(reports, 0, || dop.classify_aabb3(min, max, policy)));
        let bounds = certified(dop.classify_aabb3_report(min, max, policy));
        assert_eq!(bounds.relation, SupportDopRelation::ConservativeOverlap);
        let replay = || bounds.replay(Some((&dop, min, max)), policy);
        storage_refusal(refuse(reports, 0, replay));
        certified(replay()).unwrap();

        for buffer in [carrier, side] {
            storage_refusal(refuse(buffer, 0, || dop.classify_plane3(&plane, policy)));
        }
        let (outcome, used) = try_refuse(side, 1, || dop.classify_plane3_report(&plane, policy));
        assert_eq!(used, None);
        let report = certified(outcome);
        assert_eq!(report.relation, SupportDopPlaneRelation::Intersecting);
        assert_eq!(report.slab_halfspaces.len(), 6);
        storage_refusal(refuse(side, 0, || report.replay(None, policy)));
        let replay = || report.replay(Some((&dop, &plane)), policy);
        storage_refusal(refuse(carrier, 0, replay));
        storage_refusal(refuse(side, 1, replay));
        let (result, used) = try_refuse(side, 2, replay);
        assert_eq!(used, None);
        certified(result).unwrap();
    }
}

/// Pin the integer dispatch decisions through build, extension, rebuild,
/// raw conversion and both source replays under each policy.
#[cfg(feature = "dispatch-trace")]
#[test]
fn support_selection_and_replay_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let axes = SupportDopAxis3::orthogonal_axes();
    let general = axes.map(SupportDopAxis3::to_point3);
    let points = [diagonal(-2), diagonal(2), diagonal(0)];
    let updated = [diagonal(-2), diagonal(2), diagonal(4)];
    let plane = Plane3::new(general[0].clone(), 0.into());
    for policy in POLICIES {
        trace::reset();
        trace::with_recording(|| {
            let mut support =
                certified(WitnessedSupportDop3::build(&points, &axes, None, policy)).unwrap();
            certified(support.refresh(&updated, &[2, 2], policy)).unwrap();
            certified(support.refresh(&points, &[2], policy)).unwrap();
            let converted = support.to_support_dop3().unwrap();
            let dop = certified(SupportDop3::from_points(&general, &points, policy));
            assert_eq!(dop.slabs(), converted.slabs());
            let bounds = certified(dop.classify_aabb3_report(&points[0], &points[1], policy));
            certified(bounds.replay(Some((&dop, &points[0], &points[1])), policy)).unwrap();
            let report = certified(dop.classify_plane3_report(&plane, policy));
            certified(report.replay(Some((&dop, &plane)), policy)).unwrap();
        });
        let trace = trace::take_trace();
        for (operation, path, count) in [
            ("support_dop3", "build-from-points", 1),
            ("support_dop3", "project-aabb3", 6),
            ("compare_reals", "exact-rational", 191),
            ("halfspace_feasibility3", "active-set-search", 6),
            ("classify_point_plane", "fixed-real-product-sum", 60),
            ("classify_point_plane", "real-dot", 60),
            ("decide_real_sign", "known-sign", 60),
            ("real", "known-sign", 60),
            ("resolve_real_sign", "structural-real-facts", 60),
            ("real_op", "add-ref", 42),
            ("real_op", "mul-ref", 99),
            ("real_op", "sub-ref", 36),
        ] {
            assert_eq!(
                trace.path_count("hyperlimit", operation, path),
                count,
                "{path}"
            );
        }
        assert_eq!(trace.layer_count("hyperlimit"), 681);
    }
}

/// Only a noncandidate projection changes. Full validation must log each
/// new enclosure even with no reported edits, roll back on growth failure
/// and permit an identical retry with storage available.
#[test]
fn witnessed_enclosure_undo_refusal_allows_retry() {
    let axes = [SupportDopAxis3::new([1, 0, 0]); 8];
    let points = [diagonal(-2), diagonal(0), diagonal(-1)];
    let policy = PredicatePolicy::APPROXIMATE_512;
    let original = certified(WitnessedSupportDop3::build(&points, &axes, None, policy)).unwrap();
    let mut support = original.clone();
    let mut changed = points.clone();
    changed[2].x = terminal_zero();
    let growth = Some(Layout::array::<(usize, WitnessedSupportSlab3)>(8).unwrap());
    storage_refusal(refuse(growth, 0, || support.refresh(&changed, &[], policy)));
    assert_eq!(support, original);
    certified(support.replay(&points, policy)).unwrap();
    let PredicateOutcome::Decided {
        value: Ok(report),
        certainty: hyperlimit::Certainty::Approximate,
        ..
    } = support.refresh(&changed, &[], policy)
    else {
        panic!("expected qualified enclosure rebuild")
    };
    assert_eq!(report.changed_vertices, 0);
    assert_eq!(report.invalidated_witness_axes, 0);
    assert_eq!(report.axes_rebuilt, axes.len());
    assert_eq!(report.axes_unchanged, 0);
    assert!(
        support
            .slabs
            .iter()
            .all(|s| s.to_support_slab3().max_witness.is_none())
    );
    assert_eq!(support.replay(&changed, policy).value(), Some(Ok(())));
}
