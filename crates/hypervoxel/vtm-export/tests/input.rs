//! Input validation at the command boundary before OBJ creation.

/// The manifest has the wrong marker. A destination under a regular file
/// would also fail, so check which error the binary reports first.
#[test]
fn invalid_model_precedes_output_creation() {
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_vtm-export"))
        .args(["Cargo.toml", "Cargo.toml/out.obj"])
        .output()
        .unwrap();
    let message = String::from_utf8_lossy(&output.stderr);
    assert_eq!(output.status.code(), Some(1), "{message}");
    assert!(message.contains("invalid VTM marker"), "{message}");
}
