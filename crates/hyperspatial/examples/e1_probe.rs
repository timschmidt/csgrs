//! Isolated native workflow probe for the development lexicase driver.

use std::time::Instant;

use hyperreal::dispatch_trace;
use serde_json::json;

/// Positive scalar certificate fixtures shared by the workflows.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

/// Construct a point from a known ellipsoid foot and normal height, then invert it.
#[path = "../dev/normal_offset.rs"]
mod normal_offset;

/// Exercise the spherical Mercator projection with represented scalar inputs.
#[path = "../dev/mercator.rs"]
mod mercator;

/// Exercise the retained inverse isometric-latitude construction.
#[path = "../dev/inverse_isometric.rs"]
mod inverse_isometric;

/// Exercise ellipsoidal Mercator inputs and inverse projection.
#[path = "../dev/ellipsoidal_mercator.rs"]
mod ellipsoidal_mercator;

/// Exercise transverse chart inputs and their retained coordinate evidence.
#[path = "../dev/transverse_mercator.rs"]
mod transverse_mercator;

/// Exercise elliptic scalar constructions in a spatial workflow.
#[path = "../dev/elliptic.rs"]
mod elliptic;

/// Use the principal complex inverse hyperbolic tangent in equatorial geodesy.
#[path = "../dev/complex_atanh.rs"]
mod complex_atanh;
/// Exercise complex Jacobi components in a spatial workflow.
#[path = "../dev/complex_jacobi.rs"]
mod complex_jacobi;
/// Exercise inverse Legendre integral results in a spatial workflow.
#[path = "../dev/inverse_legendre.rs"]
mod inverse_legendre;
/// Exercise real Jacobi values in a spatial workflow.
#[path = "../dev/jacobi.rs"]
mod jacobi;
/// Exercise Jacobi epsilon values in a spatial workflow.
#[path = "../dev/jacobi_epsilon.rs"]
mod jacobi_epsilon;

/// Replay bounded parameter encodings before ECEF and local-frame composition.
#[path = "../dev/parameter_encodings.rs"]
mod parameter_encodings;

/// Decode the six-byte corpus key written by the directed driver. Each byte
/// requires two ASCII hexadecimal digits, with either case accepted.
fn parse_case(encoded: &str) -> Option<[u8; 6]> {
    if encoded.len() != 12 || !encoded.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return None;
    }
    let mut data = [0; 6];
    for (index, byte) in data.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&encoded[2 * index..2 * index + 2], 16).ok()?;
    }
    Some(data)
}

/// Time one traced workflow after decoding the case. Emit one JSON observation
/// identifying the case and workload (default `normal_offset`) on either
/// terminal. Native errors also write stderr and exit with status 2. Missing
/// or invalid cases, unknown workloads and failed fixture assertions panic.
fn main() {
    let encoded = std::env::args()
        .nth(1)
        .expect("provide a 12-digit hex case");
    let data = parse_case(&encoded).expect("six hexadecimal byte pairs required");
    let workload = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "normal_offset".into());
    dispatch_trace::reset();
    let start = Instant::now();
    let result = dispatch_trace::with_recording(|| match workload.as_str() {
        "normal_offset" => normal_offset::exercise(data),
        "mercator" => mercator::exercise(data),
        "ellipsoidal_mercator" => ellipsoidal_mercator::exercise(data),
        "transverse_mercator" => transverse_mercator::exercise(data),
        "inverse_isometric" => inverse_isometric::exercise(data)
            .map(|(steps, receipt, first, second)| (steps, receipt.depth(), first, second)),
        "elliptic" => elliptic::exercise(data),
        "inverse_legendre" => inverse_legendre::exercise(data),
        "jacobi" => jacobi::exercise(data),
        "complex_jacobi" => complex_jacobi::exercise(data),
        "jacobi_epsilon" => jacobi_epsilon::exercise(data),
        "complex_atanh" => complex_atanh::exercise(data),
        "parameter_encodings" => parameter_encodings::exercise(data),
        _ => panic!("unknown workload {workload}"),
    });
    let evaluation_ns = start.elapsed().as_nanos();
    let trace = dispatch_trace::take();
    let dispatch_count: u64 = trace.iter().map(|row| row.count).sum();
    let paths: Vec<_> = trace
        .iter()
        .map(|row| {
            json!({
                "layer": row.layer, "operation": row.operation, "path": row.path, "count": row.count
            })
        })
        .collect();
    match result {
        Ok((steps, depth, first, second)) => println!(
            "{}",
            json!({
                "status": "certified_completion", "case": encoded, "workload": workload,
                "families": [first, second], "steps": steps, "receipt_depth": depth,
                "evaluation_ns": evaluation_ns, "dispatch_count": dispatch_count, "dispatch": paths
            })
        ),
        Err(error) => {
            eprintln!("{error}");
            println!(
                "{}",
                json!({"status": "native_error", "case": encoded, "workload": workload,
                "error": format!("{error:?}"), "evaluation_ns": evaluation_ns, "dispatch": paths})
            );
            std::process::exit(2);
        }
    }
}

/// Corpus key compatibility with the driver's binary replay files.
#[cfg(test)]
mod tests {
    use super::parse_case;

    /// Accept mixed-case byte pairs and reject signs, separators, non-ASCII
    /// characters and keys of the wrong byte length.
    #[test]
    fn case_keys_decode_exactly_six_hexadecimal_pairs() {
        assert_eq!(parse_case("00aB01CdFe10"), Some([0, 171, 1, 205, 254, 16]));
        for key in [
            "+10000000000",
            "00+100000000",
            "00000000000",
            "0000000000000",
            "0_0000000000",
            "é0000000000",
        ] {
            assert_eq!(parse_case(key), None, "{key:?}");
        }
    }
}
