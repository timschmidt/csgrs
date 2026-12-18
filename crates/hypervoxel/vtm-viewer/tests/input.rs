//! Check startup failure without a graphics device or display.

/// The package manifest cannot be a VTM model. Report its invalid header
/// before initializing the renderer, even with an explicit scale override.
#[test]
fn invalid_model_precedes_graphics_initialization() {
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_vtm-viewer"))
        .args(["Cargo.toml", "1.5"])
        .output()
        .unwrap();
    let message = String::from_utf8_lossy(&output.stderr);
    assert_eq!(output.status.code(), Some(1), "{message}");
    assert!(message.contains("invalid VTM marker"), "{message}");
}
