//! Exercise rotated-frustum Boolean chains, archived trims and exact contact images.
/// Full-size Boolean, replay and contact witnesses shared with the sector benchmark.
#[allow(dead_code)]
#[path = "support/cone_continuation.rs"]
mod acceptance;
/// Exact fixture coordinates and strict scalar comparisons used by the cone witnesses.
#[allow(dead_code)]
#[path = "support/seam_cuts.rs"]
mod seam;

/// Check the positive half-frustum through an axial cut, split, replay and two reconstruction cycles.
#[test]
fn rationally_rotated_cone_band_continues() {
    acceptance::band();
}

/// Reconstruct the frustum with its positive half as the first union operand.
#[test]
fn rationally_rotated_cone_reconstruction_continues() {
    acceptance::reconstruction(false);
}

/// Reconstruct the same solid with the two union operands exchanged throughout.
#[test]
fn swapped_rationally_rotated_cone_reconstruction_continues() {
    acceptance::reconstruction(true);
}

/// Validate the partitioned positive half, its retained split and byte-identical JSON replay.
#[test]
fn original_rejected_cone_partition_replays_cold() {
    acceptance::original_partition();
}

/// Check each imported half-frustum interval against its own measures and material before reunion.
#[test]
fn imported_cone_sections_keep_their_individual_height_ranges() {
    acceptance::imported_parts();
}

/// Verify that a point on the supporting circle lies outside the captured bounded arc.
#[test]
fn captured_cone_circle_point_query_replays_cold() {
    acceptance::captured_circle_query();
}

/// Check both oriented ends of an overlap against the original sector boundary.
#[test]
fn cone_overlap_contacts_keep_boundary_endpoint_images() {
    acceptance::overlap_contacts();
}

/// Replay the original expression independently under each policy.
/// Count the radical proofs and forbid approximate terminal decisions.
#[test]
fn captured_cone_half_angle_certifies_under_both_policies() {
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let check = || {
            use hyperreal::Real;
            let [_, end, _, _] = acceptance::circle_fixture();
            // The archived angle a = (atan(3/4) − π/2)/2 has cos(2a) = 3/5.
            // The quadrant checks select 5 sin(a) = −√5 and 5 cos(a) = 2√5.
            let root = Real::from(5).sqrt().unwrap();
            let before = serde_json::to_string(&[end.x(), end.y()]).unwrap();
            for (actual, expected) in [
                (end.x().clone(), -&root),
                (end.y().clone(), Real::from(2) * &root),
                (end.x() * end.x(), 5.into()),
                (end.x() * end.y(), (-10).into()),
                (end.x() * Real::from(-2), end.y().clone()),
            ] {
                assert!(matches!(
                    hyperlimit::compare_reals(&actual, &expected, policy),
                    hyperlimit::PredicateOutcome::Decided {
                        value: std::cmp::Ordering::Equal,
                        certainty: hyperlimit::Certainty::Exact,
                        ..
                    }
                ));
            }
            assert!(
                hypercurve::CurvePoint2::from(end.clone())
                    .coincides_with(&hypercurve::Point2::new(-&root, Real::from(2) * root).into())
                    .unwrap()
            );
            assert_eq!(serde_json::to_string(&[end.x(), end.y()]).unwrap(), before);
        };
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            dispatch_trace::with_recording(check);
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "resolve_real_sign_direct", "radical-tower"),
                6
            );
            assert_eq!(
                trace.path_count("hyperlimit", "approximate_real_sign", "decided"),
                0
            );
        }
        #[cfg(not(feature = "dispatch-trace"))]
        check();
    }
}
