//! Ring-torus exchange, exact source maps and import failure recovery.
/// Authored STEP map fixtures and admission tests.
#[allow(dead_code)]
#[path = "support/torus_input.rs"]
mod input;
/// Whole-torus, half and band modeling continuations.
#[allow(dead_code)]
#[path = "support/torus_exchange.rs"]
mod torus_exchange;

/// Verify whole-ring exchange across reflected frames and output length units.
#[test]
fn native_ring_torus_survives_exact_step_exchange() {
    torus_exchange::whole();
}

/// Keep complementary halves distinct through exchange and reconstruct their union.
#[test]
fn imported_torus_halves_recut_clear_and_reconstruct() {
    torus_exchange::halves_and_reconstruction();
}

/// Replay the rational-height band and retain membership on both sides of its cap.
#[test]
fn rational_torus_band_keeps_exact_measures_and_near_samples() {
    torus_exchange::rational_band();
}

/// Recover the independently authored U and V maps in each unit and traversal convention.
#[test]
fn both_torus_angles_keep_supplied_source_maps_and_units() {
    input::source_maps();
}

/// Check rejection of invalid radii, false periodic matches and malformed maps, followed by a
/// valid import.
#[test]
fn malformed_torus_images_and_decimal_seams_fail_without_repair() {
    input::failures_and_recovery();
}

/// Check import resource identity and successful independent retries.
#[test]
fn torus_import_exhaustion_recovers_without_partial_success() {
    input::admission();
}
