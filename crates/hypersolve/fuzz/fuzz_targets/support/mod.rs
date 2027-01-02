//! Dispatch deterministic input packets to the assertions used by the Hypersolve fuzz binaries.
//! Unknown labels have no callback. Cargo's fuzz manifest defines the active names.

use arbitrary::{Arbitrary, Unstructured};

mod jacobian_matrix;
mod projected_cubic_g2;
#[path = "../../../tests/support/represented_roots.rs"]
mod represented_roots;
mod sketch_range;
mod sketch_replay;
mod vertical_components;

/// Thirty-two bytes cover the longest mandatory sketch prefix (30 bytes) and optional selectors.
pub(crate) type Packet = [u8; 32];

/// Derive a reproducible 64-bit word for a seed and input position using wrapping arithmetic.
fn mix(seed: u64, lane: u64) -> u64 {
    let mut value = seed.wrapping_add(lane.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

/// Expand a persisted seed into portable bytes. The first ten lanes preserve the
/// vertical-component and Jacobian inputs used before the full registry existed.
pub(crate) fn seed_packet(seed: u64) -> Packet {
    std::array::from_fn(|lane| mix(seed, lane as u64) as u8)
}

/// Run one workload on the packet. Its callback owns input interpretation and acceptance assertions.
type Callback = fn(&Packet);

/// Apply libFuzzer's typed-input decoder to a full deterministic packet. For a byte
/// slice this borrows the whole packet. The locked array decoder fills all elements,
/// then replaces the final element from the remaining bytes.
fn decode<'a, T: Arbitrary<'a>>(packet: &'a Packet) -> T {
    assert!(
        packet.len() >= T::size_hint(0).0,
        "insufficient bytes for typed fuzz target"
    );
    T::arbitrary_take_rest(Unstructured::new(packet)).expect("packet must encode the fuzz input")
}

/// Declare modules and their label lookup together, using the same input shapes as
/// the libFuzzer entry points. A required prefix that outgrows the packet fails explicitly.
macro_rules! register_cases {
    (
        typed: [$($typed:ident),* $(,)?],
        prefix: [$($prefix:ident),* $(,)?],
        tail: [$($tail:ident),* $(,)?],
        custom: [$($custom:ident => $run:expr),* $(,)?]
    ) => {
        $(mod $typed;)*
        $(mod $prefix;)*
        $(mod $tail;)*

        /// Labels backed by an executable assertion body, for comparison with Cargo's manifest.
        pub(crate) const NAMES: &[&str] = &[
            $(stringify!($typed),)* $(stringify!($prefix),)* $(stringify!($tail),)* $(stringify!($custom),)*
        ];

        /// Resolve one exact label. A newly registered binary must supply its own workload.
        pub(crate) fn lookup(name: &str) -> Option<Callback> {
            match name {
                $(stringify!($typed) => Some(|p| $typed::check(decode(p))),)*
                $(stringify!($prefix) => Some(|p| $prefix::check(p.first_chunk().expect("fuzz input prefix"))),)*
                $(stringify!($tail) => Some(|p| $tail::check(p.split_first_chunk().expect("fuzz input prefix"))),)*
                $(stringify!($custom) => Some($run),)*
                _ => None,
            }
        }
    };
}

register_cases!(
    typed: [
        active_set_quadratic_regeneration,
        algebraic_binary,
        algebraic_difference_comparison,
        algebraic_mobius,
        algebraic_polynomial_image,
        algebraic_rational_image,
        curve_resultant,
        curve_substitution,
        dense_bareiss_multi_rhs,
        failed_constraint_minimal_removals,
        hyperreal_representations,
        modified_newton_bounded_quadratic_seed,
        modified_newton_bounded_substitution_seed,
        sketch_cubic_cubic_c2,
        sketch_cubic_cubic_g2,
        sketch_cubic_cubic_tangent,
        sketch_cubic_line_tangent,
        sketch_failed_constraints,
        sketch_point_on_cubic,
        sketch_projected_oriented_angle,
        sparse_pattern_preserving_bareiss,
    ],
    prefix: [
        sketch_projected_point_distance_difference,
        sketch_projected_length_ratio,
        sketch_arc_arc_tangent,
        sketch_arc_cubic_second_order,
        sketch_arc_cubic_tangent,
        sketch_arc_line_tangent,
        sketch_circle_circle_tangent,
        sketch_concentric,
        sketch_line_arc_length,
        sketch_line_arc_sweep_length,
        sketch_oriented_angle,
        sketch_point_line_incidence,
        sketch_projected_arc_cubic_curve_second_order_contact,
        sketch_projected_arc_cubic_curve_tangent,
        sketch_projected_arc_line_tangent,
        sketch_projected_cubic_curve_cubic_curve_c2,
        sketch_projected_cubic_curve_cubic_curve_tangent,
        sketch_projected_cubic_curve_line_tangent,
        sketch_projected_cubic_line_tangent,
        sketch_projected_distance,
        sketch_projected_distance_range,
        sketch_projected_equal_point_distance_point_line_distance,
        sketch_projected_equal_point_line_distances,
        sketch_projected_equal_point_point_distances,
        sketch_projected_length_difference,
        sketch_projected_length_point_line_distance,
        sketch_projected_line_arc_sweep_length,
        sketch_projected_line_circle_tangent,
        sketch_projected_line_length_range,
        sketch_projected_line_orientation,
        sketch_projected_line_radius_equality,
        sketch_projected_line_symmetry,
        sketch_projected_point_concentric,
        sketch_projected_point_distance_ratio,
        sketch_projected_point_line_distance,
        sketch_projected_point_line_distance_range,
        sketch_projected_point_line_radius_equality,
        sketch_projected_point_on_circle,
        sketch_projected_point_on_cubic,
        sketch_projected_point_on_cubic_curve,
        sketch_projected_point_radius_equality,
        sketch_workplane_symmetry,
    ],
    tail: [
        sketch_point_on_arc,
        sketch_projected_equal_length,
        sketch_projected_point_on_arc,
    ],
    custom: [
        bivariate_vertical_components => |packet| vertical_components::check(&packet[..10]),
        jacobian_matrix => |packet| jacobian_matrix::check(&packet[..10]),
        sketch_projected_cubic_curve_cubic_curve_g2 => |packet| projected_cubic_g2::check_packet(packet),
    ]
);

#[cfg(test)]
/// Verify the typed decoder independently of the geometric assertions consuming its output.
mod tests {
    /// The same bytes represent a signed little-endian array or the unmodified raw slice.
    #[test]
    fn typed_array_and_raw_packet_match_libfuzzer_wire_values() {
        let mut packet = [0; 32];
        packet[..8].copy_from_slice(&[0x00, 0x80, 0xff, 0xff, 0x78, 0x56, 0x34, 0x12]);
        assert_eq!(super::decode::<[i16; 3]>(&packet), [i16::MIN, -1, 0x1234]);
        assert_eq!(super::decode::<&[u8]>(&packet), packet.as_slice());
    }

    /// At the exact admission length the last element is replaced from an
    /// empty remainder. A partial signed word supplies only its low byte.
    #[test]
    fn minimum_array_packets_and_partial_tails_match_the_locked_decoder() {
        use arbitrary::{Arbitrary, Unstructured};
        assert_eq!(<[i16; 2]>::size_hint(0).0, 4);
        for (tail, last) in [(&[][..], 0), (&[0xff][..], 255), (&[0xfe, 0xff][..], -2)] {
            let bytes = [&[1, 0, 2, 0][..], tail].concat();
            let decoded = <[i16; 2]>::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
            assert_eq!(decoded, [1, last]);
        }
        assert_eq!(<[u8; 2]>::size_hint(0).0, 2);
        for (bytes, last) in [(&[9, 8][..], 0), (&[9, 8, 7][..], 7)] {
            let decoded = <[u8; 2]>::arbitrary_take_rest(Unstructured::new(bytes)).unwrap();
            assert_eq!(decoded, [9, last]);
        }
    }
}
