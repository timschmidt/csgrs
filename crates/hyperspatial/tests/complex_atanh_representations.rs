//! Representation and composition fixtures for principal complex atanh.

/// Shared equation, certainty and spatial composition checks.
#[path = "../dev/complex_atanh.rs"]
mod complex_atanh;
/// Positive scalar representatives selected by the first two input bytes.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

/// Exercise every ordered pair of the 22 scalar recipes on small complex arguments.
#[test]
fn all_scalar_pairs_consume_atanh_components_in_geodesy() {
    for first in 0..22 {
        for second in 0..22 {
            let data = [first, second, 2, 2, 0, 0];
            complex_atanh::exercise(data).unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
        }
    }
}

/// Exercise every ordered scalar pair on reciprocal complex arguments.
#[test]
fn all_reciprocal_pairs_consume_atanh_components() {
    for first in 0..22 {
        for second in 0..22 {
            let data = [first, second, 2, 2, 1, 0];
            complex_atanh::exercise(data).unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
        }
    }
}

/// Rotate the second recipe and exercise four argument regimes in both flag settings.
#[test]
fn atanh_crosses_all_families_regimes_and_warm_states() {
    for family in 0..22 {
        for mode in 0..4 {
            for flags in [0, 7] {
                let data = [family, (family + 7) % 22, 127, 39, mode, flags];
                complex_atanh::exercise(data).unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
            }
        }
    }
}

/// Even selector bytes exercise the real axis and approach +1 from larger
/// real parts. Negating the argument also approaches −1 from the left.
#[test]
fn atanh_consumes_real_axis_and_outer_cut_approaches() {
    for family in 0..22 {
        for mode in [2, 3] {
            for flags in [0, 7] {
                let data = [family, (family + 7) % 22, 126, 38, mode, flags];
                complex_atanh::exercise(data).unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
            }
        }
    }
}
