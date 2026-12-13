//! Structural rejection inputs shared by the quota benchmarks and their regression test.

use serde_json::json;

/// Build the three compact record envelopes timed by the archive benchmark.
/// Malformed payloads distinguish structural admission from scalar or index decoding.
pub(super) fn structural_inputs(archive: &serde_json::Value) -> [String; 3] {
    let version = archive["version"].as_u64().unwrap();
    let bad = vec!["not an exact scalar"; 128];
    let spline = json!({"Nurbs": {
        "degree": 300,
        "control_points": [],
        "weights": [],
        "knots": []
    }});
    let pcurve = json!({"RationalBezier": {"homogeneous_controls": bad}});
    let wire = json!({"edge_uses": bad});
    [
        json!({"version": version, "curves": [spline]}),
        json!({"version": version, "pcurves": [pcurve]}),
        json!({"version": version, "wires": [wire]}),
    ]
    .map(|input| input.to_string())
}
