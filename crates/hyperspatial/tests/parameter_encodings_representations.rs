//! Exact parameter replay through equatorial ECEF and local frames.

/// Shared six-byte encoding and geodesy assertions.
#[path = "../dev/parameter_encodings.rs"]
mod parameter_encodings;
/// Positive scalar representatives used by the shared workflow.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

#[test]
/// Replay the ordinary chart for all 22×22 ordered representation pairs under two flag settings.
fn all_scalar_pairs_replay_bounded_parameters_into_geodesy() {
    for first in 0..22 {
        for second in 0..22 {
            for flags in [0, 7] {
                let data = [first, second, 2, 2, 0, flags];
                parameter_encodings::exercise(data)
                    .unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
            }
        }
    }
}

#[test]
/// For each family and its shifted partner, cover four chart regimes, the three time endpoints and cold/flagged evaluation.
fn encoded_endpoints_and_near_boundaries_retain_local_receipts() {
    for family in 0..22 {
        for mode in 0..4 {
            for flags in [0, 7] {
                for endpoint in 0..3 {
                    let data = [family, (family + 7) % 22, 127, endpoint, mode, flags];
                    parameter_encodings::exercise(data)
                        .unwrap_or_else(|error| panic!("{data:?}: {error:?}"));
                }
            }
        }
    }
}

/// At m = 1/2 the principal parameter root is +1. All meridian and time
/// fields vanish, so changing only the root sign preserves every residual.
fn principal_fixture() -> [hyperreal::Real; 6] {
    use hyperreal::Real;
    let mut source = std::array::from_fn(|_| Real::zero());
    source[1] = (Real::one() / Real::from(2)).unwrap();
    source[3] = Real::one();
    source
}

/// A coherent zero chart must not replace the selected chart in transit.
#[test]
#[should_panic(expected = "parameter replay changed m")]
fn replay_rejects_another_consistent_chart() {
    let source = principal_fixture();
    let zeros: [hyperreal::Real; 6] = std::array::from_fn(|_| hyperreal::Real::zero());
    let wire = serde_json::to_string(&zeros).unwrap();
    parameter_encodings::replay(&source, &wire);
}

/// Squaring r to recover 1 − m would hide a sign change.
#[test]
#[should_panic(expected = "parameter replay changed r")]
fn replay_rejects_the_other_root() {
    let source = principal_fixture();
    let mut changed = source.clone();
    changed[3] = -hyperreal::Real::one();
    let wire = serde_json::to_string(&changed).unwrap();
    parameter_encodings::replay(&source, &wire);
}
