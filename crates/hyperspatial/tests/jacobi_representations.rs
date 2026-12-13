//! Representation and composition fixtures for real Jacobi functions.

/// Shared equation, certainty and spatial composition checks.
#[path = "../dev/jacobi.rs"]
mod jacobi;
/// Positive scalar representatives selected by the first two input bytes.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

/// Exercise every first-family recipe in four parameter and period regimes and both flag settings.
#[test]
fn jacobi_crosses_all_families_regimes_and_warm_states() {
    for family in 0..22 {
        for mode in 0..4 {
            for flags in [0, 5] {
                let data = [family, (family + 7) % 22, 127, 39, mode, flags];
                jacobi::exercise(data).unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
            }
        }
    }
}

/// Compose the real Jacobi norm and dn into geodesy for every ordered recipe pair.
#[test]
fn all_scalar_pairs_produce_consumable_jacobi_values() {
    for first in 0..22 {
        for second in 0..22 {
            let data = [first, second, 2, 2, 0, 0];
            jacobi::exercise(data).unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
        }
    }
}
