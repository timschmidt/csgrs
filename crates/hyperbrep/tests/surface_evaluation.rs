//! Integration tests for selected UV points and their spatial surface images.

#[path = "support/surface_evaluation.rs"]
mod acceptance;

/// Check selected-point incidence through affine maps, sweeps and archive replay.
#[test]
fn joint_plane_images_compose_and_replay() {
    acceptance::joint_plane_images_compose_and_replay();
}

/// Check finite chart endpoints, periodic axes and rejection of damaged source records.
#[test]
fn selected_domains_and_archive_admission() {
    acceptance::selected_domains_and_archive_admission();
}

/// Verify the certainty receipt and retry a solver-limited reconstruction.
#[test]
fn selected_surface_policy_and_recovery() {
    acceptance::selected_surface_policy_and_recovery();
}

#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Evaluate a cylinder at an unwrapped quarter turn and a selected
/// height. Restore the reflected image from its native definition.
#[test]
fn selected_cylinder_ruling_replays() {
    #[cfg(not(target_arch = "wasm32"))]
    model_replay::in_both(
        "selected_cylinder_ruling_replays",
        "HYPERBREP_SELECTED_CYLINDER_RULING",
        acceptance::cylinder_image,
        acceptance::verify_cylinder_image,
    );
    #[cfg(target_arch = "wasm32")]
    acceptance::verify_cylinder_image(&acceptance::cylinder_image());
}

/// Count the rational comparisons for a complete reflected cylinder
/// image, including native replay, inverse lookup and inverse scaling.
#[cfg(feature = "dispatch-trace")]
#[test]
fn cylinder_ruling_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                acceptance::verify_cylinder_image(&acceptance::cylinder_image());
            });
            dispatch_trace::take_trace().path_count("hyperlimit", "compare_reals", "exact-rational")
        });
        assert_eq!(receipt.certified().unwrap(), 1113);
    }
}

/// Recover the reflected cone ruling in a fresh process on native targets.
#[test]
fn selected_cone_ruling_replays() {
    #[cfg(not(target_arch = "wasm32"))]
    model_replay::in_both(
        "selected_cone_ruling_replays",
        "HYPERBREP_SELECTED_CONE_RULING",
        acceptance::cone_image,
        acceptance::verify_cone_image,
    );
    #[cfg(target_arch = "wasm32")]
    acceptance::verify_cone_image(&acceptance::cone_image());
}

/// Count exact comparisons through construction, differentials, reflection,
/// replay, inverse incidence and repeated chart transport.
#[cfg(feature = "dispatch-trace")]
#[test]
fn cone_ruling_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                acceptance::verify_cone_image(&acceptance::cone_image());
            });
            dispatch_trace::take_trace().path_count("hyperlimit", "compare_reals", "exact-rational")
        });
        assert_eq!(receipt.certified().unwrap(), 2726);
    }
}
