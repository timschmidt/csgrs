//! Fixed inputs for the routing, feed and orthogonal footprint fuzz targets.

#[path = "support/pcb_orthogonal_pad.rs"]
mod pcb_orthogonal_pad;
#[path = "support/routing_feed.rs"]
mod routing_feed;
#[path = "support/routing_inputs.rs"]
mod routing_inputs;
#[path = "support/routing_keepout.rs"]
mod routing_keepout;

/// Unit jerk over four unit phases reaches both caps exactly. Increasing
/// either the quarter time or the jerk violates both caps.
#[test]
fn unit_jerk_and_phase_duration_reach_both_caps() {
    routing_feed::check(&[0; 8]);
    routing_feed::check(&[0, 0, 0, 0, 0, 0, 1, 0]);
    routing_feed::check(&[0, 0, 0, 0, 0, 0, 0, 1]);
    routing_feed::check(&[255; 8]);
}

/// A pad spanning y = 0..5 touches a width-two trace at y = 6.
/// Integer division of the half-height previously moved the pad down by 1/2.
#[test]
fn half_grid_center_preserves_contact_and_clearance() {
    let mut input = [0; 16];
    input[4] = 1;
    input[10] = 6;
    pcb_orthogonal_pad::check(&input);
    for width in [4, 5] {
        input[3] = width - 4;
        for height in [4, 5] {
            input[4] = height - 4;
            for y in [255, 0, height + 1, height + 2, height + 3] {
                input[10] = y;
                for clearance in 0..=3 {
                    input[14] = clearance;
                    pcb_orthogonal_pad::check(&input);
                }
            }
        }
    }
}

/// Include the shortest first window, a tangent disc and a disc that
/// blocks multiple preferred windows on both sides of the source.
#[test]
fn closed_disc_placement_agrees_with_emitted_length() {
    for side in 0..=1 {
        for input in [[0, 0, 7, 0, side], [0, 19, 7, 19, side], [7, 4, 7, 0, side]] {
            routing_keepout::check(&input);
        }
    }
}
