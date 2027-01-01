//! Check fixed-grid wire dimensions, via spans and drill intent.

use super::*;

/// Convert tenths to a trace of width 3/5 at y = 1. Export must recover the exact record
/// with its original net and layer.
#[test]
fn specctra_grid_trace_import_preserves_exact_source_grid() {
    let record = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    })
    .unwrap();
    let trace = import_specctra_trace_record(&record, PredicatePolicy::STRICT).unwrap();
    let exported = export_specctra_trace_record(&trace);

    assert_eq!(trace.net(), NetId(7));
    assert_eq!(trace.layer(), TraceLayer(3));
    assert_eq!(exported, record);
    assert_eq!(trace.swept().centerline().start(), &Point2::new(r(0), r(1)));
    assert_eq!(trace.swept().centerline().end(), &Point2::new(r(5), r(1)));
    assert_eq!(
        trace.swept().width(),
        &Real::new(Rational::fraction(3, 5).unwrap())
    );
}

/// A zero grid denominator prevents conversion. A negative width fails the trace import
/// path with its own diagnostic.
#[test]
fn specctra_route_import_rejects_invalid_grid_and_negative_width() {
    let invalid_grid = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 0,
        end_x: 1,
        end_y: 0,
        width: 1,
        grid_denominator: 0,
    })
    .expect_err("zero source grid must be rejected");
    let negative_width = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 0,
        end_x: 1,
        end_y: 0,
        width: -1,
        grid_denominator: 1,
    })
    .and_then(|record| import_specctra_trace_record(&record, PredicatePolicy::STRICT))
    .expect_err("negative trace width must be rejected");

    assert_eq!(invalid_grid, SpecctraImportError::InvalidGrid);
    assert_eq!(
        negative_width,
        SpecctraImportError::Width(hyperpath::DimensionError::Negative)
    );
}

/// Import a nonplated via on layers one through four from tenths. Verify the signed
/// center coordinates, both diameters and drill intent.
#[test]
fn specctra_grid_via_import_preserves_exact_source_grid() {
    let record = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(7),
        start_layer: TraceLayer(1),
        end_layer: TraceLayer(4),
        x: 25,
        y: -50,
        land_diameter: 12,
        drill_diameter: 6,
        drill_intent: ViaDrillIntent::NonPlated,
        grid_denominator: 10,
    })
    .unwrap();
    let via = import_specctra_via_record(&record, PredicatePolicy::STRICT).unwrap();

    assert_eq!(via.net(), NetId(7));
    assert_eq!(via.start_layer(), TraceLayer(1));
    assert_eq!(via.end_layer(), TraceLayer(4));
    assert_eq!(
        via.center(),
        &Point2::new(r(2) + Real::new(Rational::fraction(1, 2).unwrap()), r(-5))
    );
    assert_eq!(
        via.land_diameter(),
        &Real::new(Rational::fraction(6, 5).unwrap())
    );
    assert_eq!(
        via.drill_diameter().unwrap(),
        &Real::new(Rational::fraction(3, 5).unwrap())
    );
    assert_eq!(record.drill_intent, ViaDrillIntent::NonPlated);
    assert_eq!(via.drill_intent(), ViaDrillIntent::NonPlated);
    assert_eq!(hyperpath::export_specctra_via_record(&via), Some(record));
}

/// Check independent import failures for descending layer order and a negative drill
/// diameter.
#[test]
fn specctra_grid_via_import_rejects_invalid_geometry() {
    let reversed = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(1),
        start_layer: TraceLayer(3),
        end_layer: TraceLayer(1),
        x: 0,
        y: 0,
        land_diameter: 10,
        drill_diameter: 4,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 1,
    })
    .and_then(|record| import_specctra_via_record(&record, PredicatePolicy::STRICT))
    .unwrap_err();
    let negative_drill = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(1),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(1),
        x: 0,
        y: 0,
        land_diameter: 10,
        drill_diameter: -4,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 1,
    })
    .and_then(|record| import_specctra_via_record(&record, PredicatePolicy::STRICT))
    .unwrap_err();

    assert_eq!(
        reversed,
        SpecctraImportError::Via(hyperpath::ViaError::ReversedLayerSpan)
    );
    assert_eq!(
        negative_drill,
        SpecctraImportError::Via(hyperpath::ViaError::Drill(
            hyperpath::DimensionError::Negative
        ))
    );
}
