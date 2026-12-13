//! Verification of exact angular sweep identity on cylindrical edge uses.
#[path = "support/angular_images.rs"]
mod support;

/// Run admission for equivalent inverse-trig spans, perturbed endpoints and extra full turns.
#[test]
fn equivalent_angular_spans_preserve_whole_images_without_merging_turns() {
    support::proofs();
}
