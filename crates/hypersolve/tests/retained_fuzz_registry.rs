//! Admission checks for deterministic replay of the Hypersolve fuzz registry.
#![cfg(feature = "interval-lattice")]

#[path = "../fuzz/fuzz_targets/support/mod.rs"]
mod cases;

/// Every Cargo fuzz binary has exactly one callback. An invented sketch name used to
/// run a point-distance workload successfully, which could create a spurious timing.
#[test]
fn registered_names_match_cargo_and_reject_unknown_sketches() {
    let targets =
        perf_atlas::retained_fuzz::fuzz_targets_from_manifest(include_str!("../fuzz/Cargo.toml"))
            .unwrap();
    let mut registered = cases::NAMES.to_vec();
    registered.sort_unstable();
    assert_eq!(registered, targets);
    assert!(cases::lookup("sketch_unregistered").is_none());
    for name in targets {
        assert!(cases::lookup(&name).is_some(), "{name}");
    }
}

/// A historical promoted seed retains its byte order through the last sketch selector.
/// Exercise typed integers, a fixed prefix and a prefix with optional trailing bytes.
#[test]
fn seed_seven_replays_the_same_packet_across_input_shapes() {
    let bytes = [
        20, 215, 28, 2, 203, 218, 17, 246, 254, 97, 105, 235, 44, 78, 48, 230, 248, 175, 199, 53,
        248, 47, 205, 157, 255, 48, 233, 186, 95, 71, 29, 120,
    ];
    assert_eq!(cases::seed_packet(7), bytes);
    for name in [
        "curve_substitution",
        "sketch_projected_length_ratio",
        "sketch_point_on_arc",
    ] {
        cases::lookup(name).unwrap()(&bytes);
    }
}

/// Cover all 225 radicand pairs. The old zero-round check reached no
/// ordering assertions on this grid. Fill the tail with the right residue
/// so the typed array decoder reads it again for the last element.
#[test]
fn root_comparison_covers_every_square_root_pair() {
    let compare = cases::lookup("algebraic_difference_comparison").unwrap();
    for left in 0..15 {
        for right in 0..15 {
            let mut packet = [right; 32];
            packet[0] = left;
            compare(&packet);
        }
    }
}
