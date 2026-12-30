//! Integration cases for plane sections of rational Bézier and NURBS tensor patches.

#[path = "support/model_replay.rs"]
mod model_replay;
/// Exact surface fixtures, image validation and native archive checks.
#[path = "support/plane_tensor_sections.rs"]
mod support;

/// Check the four cardinal points of an interior circle and require the plane intersection to succeed.
#[test]
fn original_full_interior_loop() {
    support::original_full_interior_loop();
}
/// Require both circle branches and verify both surface images after reversal, restriction and archive replay.
#[test]
fn full_loops_and_nonlinear_weighted_images() {
    support::full_loops_and_nonlinear_weighted_images();
}
/// Count the branches of a cubic, cusp and node, then check rational and selected algebraic isolated contacts.
#[test]
fn noncircular_singular_and_isolated_sections() {
    support::noncircular_singular_and_isolated_sections();
}
/// Reject an original denominator zero after cancellation and exercise degree and version guards on native input.
#[test]
fn rational_image_poles_and_replay_guards() {
    support::rational_image_poles_and_replay_guards();
}
/// Exercise a folded projection, retry a denied intersection under both policies and reject an interior image mismatch.
#[test]
fn image_refusal_budget_and_recovery() {
    support::image_refusal_budget_and_recovery();
}

/// Distinguish an isolated center, two concentric loops and the two branches of a radius-10⁻¹² loop.
#[test]
fn disconnected_mixed_and_near_coincident_sections() {
    support::disconnected_mixed_and_near_coincident_sections();
}

/// Check disjoint and contained patches, boundary contacts, repeated horizontal sections and a vertical component.
#[test]
fn empty_contained_boundary_and_solver_frontier() {
    support::empty_contained_boundary_and_solver_frontier();
}

/// Revalidate both images of a double horizontal section and intersect the reloaded edge with a transverse plane.
#[test]
fn repeated_section_native_replay_is_cold() {
    support::repeated_section_native_replay_is_cold();
}

/// Reload a double vertical section, revalidate its two parameter curves and recut it at the exact midpoint.
#[test]
fn vertical_section_native_replay_is_cold() {
    support::vertical_section_native_replay_is_cold();
}

/// A successful libtest exit with an unmatched filter must fail the cold-replay check.
#[test]
#[should_panic(expected = "missing verified selected model HYPERBREP_MISSING_SECTION_RECEIVER")]
fn cold_replay_requires_the_selected_receiver() {
    model_replay::in_child(
        "unregistered_section_receiver",
        "HYPERBREP_MISSING_SECTION_RECEIVER",
        String::new,
        |_| {},
    );
}

/// Carry the exact signed-height root order through ruled-section clipping and operand exchange.
#[test]
fn translated_ruling_factor_order() {
    support::translated_ruling_factor_order();
}

/// Check a shared ruling where the left spline span has double contact and the right span crosses.
#[test]
fn ruling_at_piecewise_knot() {
    support::ruling_at_piecewise_knot();
}

/// Recompute a quartic ruling from native operands and use the returned curve in a second plane cut.
#[test]
fn quartic_ruling_native_replay() {
    support::quartic_ruling_native_replay();
}

/// Evaluate both operands on a double ruling selected by a cubic equation.
#[test]
fn selected_double_ruling() {
    support::selected_double_ruling();
}

/// Verify the selected factor, native knot coordinates and whole-image replay on a NURBS patch.
#[test]
fn shifted_nurbs_double_ruling() {
    support::shifted_nurbs_double_ruling();
}

/// Recompute the shifted-knot ruling from a cold archive and check its spatial and surface images at v = 1.
#[test]
fn shifted_nurbs_double_ruling_cold_replay() {
    support::shifted_nurbs_double_ruling_cold_replay();
}

/// Insert an interior knot and replay the exact ruling on the original spline.
#[test]
fn multi_span_nurbs_double_ruling() {
    support::multi_span_nurbs_double_ruling();
}

/// Exercise both profile axes, different one-sided equations and exact seam ownership.
#[test]
fn piecewise_nurbs_rulings() {
    support::piecewise_nurbs_rulings();
}

/// Keep the isolated corner alongside the rational trace in both operand charts.
#[test]
fn bilinear_corner_and_branch() {
    support::bilinear_corner_and_branch();
}

/// Count a corner as isolated only if its spatial image is off the other branch.
#[test]
fn folded_bilinear_corner() {
    support::folded_bilinear_corner();
}

/// Preserve bounded containment in either operand order for both translation axes.
#[test]
fn contained_translated_nurbs() {
    support::contained_translated_nurbs();
}

/// Distinguish coincident spatial images from two nearby contacts at opposite corners.
#[test]
fn opposite_bilinear_corners() {
    support::opposite_bilinear_corners();
}

/// Keep isolated boundary visits next to translated graphs in both tensor charts.
#[test]
fn clipped_translation_contacts() {
    support::clipped_translation_contacts();
}

/// Recover isolated contacts even when the plane cuts no positive-length fragment.
#[test]
fn translated_point_sections() {
    support::translated_point_sections();
}

/// Merge a spatial revisit on a folded profile and keep a nearby distinct point.
#[test]
fn translated_contact_revisit() {
    support::translated_contact_revisit();
}

/// Retain a single isolated knot contact before a separate translated graph.
#[test]
fn translated_knot_contact() {
    support::translated_knot_contact();
}

/// Clip all three-span linear profiles over four heights against the closed ruling interval.
#[test]
fn translated_linear_profile_grid() {
    support::translated_linear_profile_grid();
}

/// Replay both images of a clipped graph under the default limits and recut it in a fresh process.
#[test]
fn bilinear_radical_cuts() {
    support::bilinear_radical_cuts();
}

/// Distinguish an entire boundary ruling from a second ruling through its interior.
#[test]
fn bilinear_radical_edge() {
    support::bilinear_radical_edge();
}

/// Recheck the clipped graphs whose repeated control expressions lose sharing on replay.
#[test]
fn bilinear_repeated_controls() {
    support::bilinear_repeated_controls();
}

/// Check both arms of a crossing, a loop, containment and isolated contacts on a shifted knot rectangle.
#[test]
fn single_span_section_topology() {
    support::single_span::topology();
}

/// Require an injective projection and a complete work receipt before returning any branches.
#[test]
fn single_span_section_retry() {
    support::single_span::retry();
}

/// Swap operands and recut the double vertical component after cold native replay.
#[test]
fn single_span_section_replay() {
    support::single_span::replay();
}

/// A receiver that confirms twice, even with the same identity, cannot
/// establish which single model was checked. Exercise the actual child output.
#[test]
fn cold_replay_rejects_ambiguous_receipts() {
    /// Carries the identity to print after the expected confirmation.
    const KEY: &str = "HYPERBREP_EXTRA_SECTION_RECEIPT";
    if let Ok(extra) = std::env::var(KEY) {
        model_replay::confirm(KEY);
        model_replay::confirm(&extra);
        return;
    }
    for extra in [KEY, "HYPERBREP_DIFFERENT_SECTION_RECEIPT"] {
        let error = std::panic::catch_unwind(|| {
            model_replay::send("cold_replay_rejects_ambiguous_receipts", KEY, extra, "");
        })
        .expect_err("accepted more than one confirmation");
        assert!(
            error
                .downcast_ref::<String>()
                .is_some_and(|message| message.contains("ambiguous verified selected model"))
        );
    }
}

/// A single confirmation for a different archive and a matching
/// confirmation followed by a worker failure both invalidate replay.
#[test]
fn cold_replay_requires_matching_completion() {
    /// Select a faulty receiver without changing the parent's environment.
    const KEY: &str = "HYPERBREP_SECTION_RECEIVER_CHECK";
    if let Ok(mode) = std::env::var(KEY) {
        if mode == "wrong" {
            model_replay::confirm("HYPERBREP_OTHER_SECTION");
            return;
        }
        model_replay::confirm(KEY);
        panic!("failure after confirmation");
    }
    for (mode, expected) in [
        (
            "wrong",
            "missing verified selected model HYPERBREP_SECTION_RECEIVER_CHECK",
        ),
        ("late", "failure after confirmation"),
    ] {
        let error = std::panic::catch_unwind(|| {
            model_replay::send("cold_replay_requires_matching_completion", KEY, mode, "");
        })
        .expect_err("accepted an invalid completion");
        assert!(
            error
                .downcast_ref::<String>()
                .is_some_and(|message| message.contains(expected))
        );
    }
}
