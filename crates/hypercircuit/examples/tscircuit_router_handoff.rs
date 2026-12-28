//! Export a two-resistor board to ts-circuit `SimpleRouteJson` and restore a
//! local candidate. The structural check leaves physical clearance and
//! electrical connectivity to separate board checks.

use hypercircuit::{
    BoardOutline, Design, Footprint, PcbStackup, Plating, Real, RoutingProblemReport,
    TscircuitRoutingExportOptions, TscircuitRoutingImportOptions, TscircuitRoutingImportReport,
    parts,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;

/// Build two resistor connections and check the candidate’s exact detour
/// before appending it. The example supplies a fixed reply locally.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut design = Design::new(
        "tscircuit-router-handoff",
        BoardOutline::rectangle(Real::from(20), Real::from(10))?,
        PcbStackup::two_layer(
            (Real::from(35) / Real::from(1_000))?,
            (Real::from(153) / Real::from(100))?,
            Some("copper".into()),
            Some("FR4".into()),
        ),
    )?;
    let signal = design.signal("SIGNAL")?;
    let ground = design.ground("GND")?;
    let footprint =
        || Footprint::two_pad_smd(Real::one(), Real::one(), Real::one(), vec![TraceLayer(0)]);
    let left = design.add(
        parts::resistor("R1", Real::from(1_000))
            .footprint(footprint())
            .at(Point2::new(Real::from(5), Real::from(5))),
    )?;
    let right = design.add(
        parts::resistor("R2", Real::from(1_000))
            .footprint(footprint())
            .at(Point2::new(Real::from(15), Real::from(5))),
    )?;
    design.connect(&signal, [left.pin("2")?, right.pin("1")?])?;
    design.connect(&ground, [left.pin("1")?, right.pin("2")?])?;
    let checked = design.finish()?;

    let handoff = RoutingProblemReport::from_layout(&checked.circuit, &checked.layout)?;
    let exported = handoff.export_tscircuit_simple_route_json(
        &checked.layout,
        TscircuitRoutingExportOptions {
            fallback_min_trace_width: Some(Real::one()),
            ..TscircuitRoutingExportOptions::default()
        },
    )?;
    // Inspect the request locally. Give the router exported.json unchanged
    // and import its original reply text so every decimal digit survives.
    let request: serde_json::Value = serde_json::from_str(&exported.json)?;
    let reply = r#"{"traces": [
        {
            "type": "pcb_trace",
            "pcb_trace_id": "SIGNAL",
            "route": [
                {"route_type": "wire", "x": 6, "y": 5, "width": 1, "layer": "F.Cu"},
                {"route_type": "wire", "x": 14, "y": 5, "width": 1, "layer": "F.Cu"}
            ]
        },
        {
            "type": "pcb_trace",
            "pcb_trace_id": "GND",
            "route": [
                {"route_type": "wire", "x": 4, "y": 5, "width": 1, "layer": "F.Cu"},
                {"route_type": "wire", "x": 4, "y": 8, "width": 1, "layer": "F.Cu"},
                {"route_type": "wire", "x": 16, "y": 8, "width": 1, "layer": "F.Cu"},
                {"route_type": "wire", "x": 16, "y": 5, "width": 1, "layer": "F.Cu"}
            ]
        }
    ]}"#;
    let imported = TscircuitRoutingImportReport::from_str(
        &handoff.problem,
        reply,
        TscircuitRoutingImportOptions {
            via_land_diameter: Real::one(),
            via_drill_diameter: (Real::one() / Real::from(2))?,
            via_plating: Plating::Plated,
        },
    )?;
    // The return path must rise clear of the signal before crossing its X range.
    let ground_routes = imported
        .solution
        .routes
        .iter()
        .filter(|route| route.net.as_str() == "GND");
    let expected = [((4, 5), (4, 8)), ((4, 8), (16, 8)), ((16, 8), (16, 5))];
    assert_eq!(ground_routes.clone().count(), expected.len());
    for (route, (start, end)) in ground_routes.zip(expected) {
        let point = |(x, y): (i32, i32)| Point2::new(Real::from(x), Real::from(y));
        assert_eq!(route.segments[0].start(), &point(start));
        assert_eq!(route.segments[0].end(), &point(end));
    }
    let routed = imported.solution.append_to(&checked.layout)?;
    assert!(routed.validate(&checked.circuit).is_valid());

    println!(
        "{} connections, {} obstacles, {} projections, {} omissions -> {} routes",
        request["connections"].as_array().map_or(0, Vec::len),
        request["obstacles"].as_array().map_or(0, Vec::len),
        exported.projections.len(),
        exported.omissions.len(),
        imported.solution.routes.len(),
    );
    Ok(())
}
