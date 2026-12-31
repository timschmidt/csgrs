//! Deterministic boundary cases shared with the pad and fabrication fuzz targets.

#[path = "support/pad_decisions.rs"]
mod pad_decisions;
#[path = "support/pad_inputs.rs"]
mod pad_inputs;
#[path = "support/pcb_convex_pad.rs"]
mod pcb_convex_pad;
#[path = "support/pcb_obround_pad.rs"]
mod pcb_obround_pad;
#[path = "support/pcb_oriented_rect_pad.rs"]
mod pcb_oriented_rect_pad;
#[path = "support/pcb_rounded_rect_pad.rs"]
mod pcb_rounded_rect_pad;
#[path = "support/pcb_via_fabrication.rs"]
mod pcb_via_fabrication;
#[path = "support/routing_inputs.rs"]
mod routing_inputs;

/// Each decoder used to increment byte 255 before reducing the layer.
/// Retain the all-255 inputs and triggers with just two nonzero bytes.
#[test]
fn adjacent_layer_wraps_from_seven_to_zero() {
    use hyperpath::TraceLayer;
    assert_eq!(pad_inputs::trace_layer(TraceLayer(7), 1), TraceLayer(0));
    assert_eq!(pad_inputs::trace_layer(TraceLayer(7), 0), TraceLayer(7));
    for (layer, selector, check) in [
        (3, 4, pcb_convex_pad::check as fn(&[u8])),
        (0, 6, pcb_obround_pad::check),
        (5, 6, pcb_oriented_rect_pad::check),
        (5, 6, pcb_rounded_rect_pad::check),
    ] {
        let mut data = [0; 18];
        data[layer] = 255;
        data[selector] = 1;
        check(&data);
        check(&[255; 18]);
    }
}

/// For diameter five, the point (8/5, 2) lies outside the disk but
/// inside the rounded square obtained by truncating its radius to two.
/// Sweep every encoded diameter, including the point limit.
#[test]
fn circular_limit_keeps_half_grid_corner_radii() {
    let mut input = [0; 18];
    for diameter in 0..64 {
        input[14] = diameter;
        pcb_rounded_rect_pad::check(&input);
    }
}

/// Exercise reversed and point segments, same-net exemptions, all eight
/// frame directions, both board extremes and both sides of contact.
#[test]
fn pad_clearance_on_the_signed_byte_grid() {
    for i in 0..=63_u8 {
        let mut input = [0; 18];
        input[0] = i;
        input[1] = 63 - i;
        input[2] = i * 3;
        input[3] = if i & 1 == 0 { 128 } else { 127 };
        input[4] = i;
        input[6] = (i / 8) % 4;
        input[7] = (i / 4) % 4;
        input[8] = 128;
        input[9] = i;
        input[10] = 127;
        input[11] = 63 - i;
        input[12] = i % 5;
        input[13] = i % 7;
        input[14] = i;
        input[15] = if i % 2 == 0 { i / 2 } else { i / 2 + 4 };
        input[16] = i / 2;
        input[17] = if i % 3 == 0 { input[15] } else { i / 2 + 2 };
        pcb_convex_pad::check(&input);
        pcb_obround_pad::check(&input);
        pcb_oriented_rect_pad::check(&input);
        pcb_rounded_rect_pad::check(&input);
    }
}

/// Cover ordered and reversed spans on one through eight layers. Vary
/// plating and transition permissions at equality, below the land limit,
/// above the thickness limit and with an explicit zero drill.
#[test]
fn fabrication_distinguishes_rejection_uncertainty_and_invalid_spans() {
    for layers in 1..=8 {
        for start in 0..8 {
            for end in 0..8 {
                for (land, drill, thickness) in [(5, 3, 6), (4, 3, 6), (5, 3, 7), (5, 0, 6)] {
                    let mut input = [
                        layers - 1,
                        start,
                        end,
                        land,
                        drill,
                        thickness - 1,
                        1,
                        1,
                        0,
                        0,
                    ];
                    for intent in 0..3 {
                        input[8] = intent;
                        for all in 0..2 {
                            input[9] = all;
                            pcb_via_fabrication::check(&input);
                        }
                    }
                }
            }
        }
    }
}
