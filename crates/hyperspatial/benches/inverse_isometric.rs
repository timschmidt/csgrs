//! Cost of the completed exact inverse → ECEF → local-frame workflow.
use std::{hint::black_box, time::Instant};

/// Invert the isometric latitude and verify the ECEF and local results.
#[path = "../dev/inverse_isometric.rs"]
mod inverse_isometric;
/// Positive scalar representatives shared with the integration and fuzz fixtures.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

/// Time the fixed inverse fixture after warm-up. Each counted iteration must
/// produce the exact local receipt advertised by its CSV row.
fn main() {
    let smoke = std::env::args().any(|argument| argument == "--test");
    let iterations = if smoke { 1 } else { 20 };
    let trials = if smoke { 1 } else { 5 };
    let input = [0, 7, 5, 1, 3, 0];
    inverse_isometric::exercise(input).unwrap();
    println!("operation,trial,iterations,elapsed_ns,completed,certainty");
    for trial in 0..trials {
        let start = Instant::now();
        for _ in 0..iterations {
            let (_, receipt, _, _) = black_box(inverse_isometric::exercise(input).unwrap());
            assert_eq!(receipt.certainty(), hyperspatial::Certainty::Exact);
            black_box(receipt.depth());
        }
        println!(
            "inverse_isometric_ecef_local,{trial},{iterations},{},{iterations},Exact",
            start.elapsed().as_nanos()
        );
    }
}
