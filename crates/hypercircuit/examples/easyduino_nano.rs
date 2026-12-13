//! Native HyperCircuit rendition of the Easyduino Arduino Nano board.

mod easyduino_native;

/// Run the feature-level readiness checks on the embedded Arduino Nano layout.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    easyduino_native::run(
        "nano",
        include_str!("../tests/fixtures/easyduino/native/nano.hypercircuit.json"),
    )
}
