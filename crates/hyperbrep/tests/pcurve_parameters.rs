//! Exercise the correspondence between a planar surface curve and its spatial edge.

/// Shared construction, archive and parameter-domain witnesses.
#[path = "support/pcurve_parameters.rs"]
mod acceptance;

/// Check the spatial unit chart on both traversals of an exterior Bézier interval.
#[test]
fn exterior_bezier_charts_lift_in_traversal_order() {
    acceptance::exterior_bezier_charts_lift_in_traversal_order();
}

/// Check the endpoint correspondence in both traversals through three validated reloads and a spatial translation.
#[test]
fn selected_pcurve_maps_compose_and_replay() {
    acceptance::selected_pcurve_maps_compose_and_replay();
}

/// Invert affine maps on scalar and selected parameters, reject exterior queries, and distinguish zero-work replay from promotion exhaustion.
#[test]
fn pcurve_maps_check_domains_and_recover_after_exhaustion() {
    acceptance::pcurve_maps_check_domains_and_recover_after_exhaustion();
}
