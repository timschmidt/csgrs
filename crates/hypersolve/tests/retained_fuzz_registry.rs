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

/// The first bisection of (2, 16] lands exactly on √16 + √25 = 9.
/// The original three-byte input decodes to [14, 8, 0] with an empty tail.
#[test]
fn binary_sum_accepts_the_exact_midpoint() {
    let mut packet = [0; 32];
    packet[..3].copy_from_slice(&[14, 8, 0]);
    cases::lookup("algebraic_binary").unwrap()(&packet);
}

/// Cover every operation on each radicand pair, including differences
/// exactly at the excluded lower endpoint of the sum interval.
#[test]
fn binary_images_cover_every_operation_and_square_root_pair() {
    let run = cases::lookup("algebraic_binary").unwrap();
    for left in 0..15 {
        for right in 0..15 {
            for operation in 0..4 {
                let mut packet = [0; 32];
                packet[..4].copy_from_slice(&[left, right, operation, operation]);
                run(&packet);
            }
        }
    }
}

/// Encode a nonempty signed array in little-endian order. Reserve one
/// extra word because the locked decoder replaces the final array element
/// from the remaining bytes. An oversized fixture fails before truncation.
fn signed_packet(words: &[i16]) -> cases::Packet {
    let mut packet = [0; 32];
    let (slots, _) = packet.as_chunks_mut::<2>();
    assert!(!words.is_empty() && words.len() < slots.len());
    for (slot, word) in slots.iter_mut().zip(words.iter().chain(words.last())) {
        *slot = word.to_le_bytes();
    }
    packet
}

/// The last signed coefficient must survive the second read, even
/// when the decoder consumes all 16 available words.
#[test]
fn signed_packet_repeats_the_final_word_without_truncation() {
    let mut words = [0; 15];
    words[0] = i16::MAX;
    words[14] = i16::MIN;
    let packet = signed_packet(&words);
    assert_eq!(&packet[..2], &[255, 127]);
    assert_eq!(&packet[28..], &[0, 128, 0, 128]);
}

/// Select each quadratic denominator and exercise both a vanishing linear
/// denominator and a finite image at positive and negative integer points.
#[test]
fn rational_images_cover_every_quadratic_denominator_and_linear_poles() {
    let run = cases::lookup("algebraic_rational_image").unwrap();
    for x in -15_i16..=15 {
        for constant in [-x, 1] {
            run(&signed_packet(&[x, 1, 2, constant, 1]));
        }
    }
}

/// Map the selected point 3 through zero, constant, linear and quadratic
/// polynomials, including the repeated root of (x − 3)².
#[test]
fn polynomial_images_preserve_exact_points_across_degree_drops() {
    let run = cases::lookup("algebraic_polynomial_image").unwrap();
    for [c, b, a] in [[0, 0, 0], [-7, 0, 0], [-3, 1, 0], [9, -6, 1], [15, 15, -15]] {
        run(&signed_packet(&[3, c, b, a]));
    }
}

/// Exercise each contact and reflection branch with deterministic prefixes.
/// A shift of two at radius one is a full diameter. It restores the second
/// radius equation for two arcs and the acceleration equation for a cubic.
#[test]
fn sketch_contacts_require_the_specific_violated_rows() {
    for (name, modes) in [
        ("sketch_arc_arc_tangent", 7),
        ("sketch_arc_cubic_second_order", 7),
        ("sketch_arc_cubic_tangent", 7),
        ("sketch_arc_line_tangent", 10),
        ("sketch_oriented_angle", 6),
        ("sketch_projected_arc_cubic_curve_second_order_contact", 8),
        ("sketch_projected_arc_cubic_curve_tangent", 7),
        ("sketch_projected_arc_line_tangent", 9),
        ("sketch_projected_cubic_curve_cubic_curve_c2", 4),
        ("sketch_projected_cubic_curve_cubic_curve_tangent", 4),
        ("sketch_projected_cubic_curve_line_tangent", 4),
        ("sketch_projected_cubic_line_tangent", 4),
        ("sketch_workplane_symmetry", 5),
    ] {
        let run = cases::lookup(name).unwrap();
        for mode in 0..modes {
            let mut packet = [0; 32];
            packet[0] = mode;
            run(&packet);
        }
    }
    for name in ["sketch_arc_arc_tangent", "sketch_arc_cubic_second_order"] {
        let run = cases::lookup(name).unwrap();
        for radius in 1..=4 {
            for shift in 1..=7 {
                let mut packet = [0; 32];
                packet[0] = 3;
                packet[5] = radius - 1;
                packet[6] = shift - 1;
                run(&packet);
            }
        }
    }
}

/// Include both axis directions, diagonal and collapsed lines. An off-line
/// displacement vanishes with the direction, leaving only the strict guard.
/// Height changes alone cannot restore a direction in the XY projection.
#[test]
fn sketch_incidence_and_reflection_distinguish_collapsed_directions() {
    let incidence = cases::lookup("sketch_point_line_incidence").unwrap();
    let reflection = cases::lookup("sketch_projected_line_symmetry").unwrap();
    let orientation = cases::lookup("sketch_projected_line_orientation").unwrap();
    for direction in [[7, 7], [7, 8], [8, 7], [8, 8]] {
        let mut packet = [0; 32];
        packet[5..7].copy_from_slice(&direction);
        packet[11..13].copy_from_slice(&direction);
        for mode in 0..6 {
            packet[0] = mode;
            incidence(&packet);
            reflection(&packet);
        }
    }
    let mut vertical = [0; 32];
    vertical[14] = 1;
    vertical[16] = 2;
    orientation(&vertical);
}
