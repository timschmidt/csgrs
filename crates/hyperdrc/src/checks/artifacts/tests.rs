//! Sidecar fixtures shared by the package review tests.

mod bom;
mod handoff;
mod regressions;
mod tables;
use super::{FileArtifact, TextArtifact, production_artifact_readiness};

/// Keep the supplied source label and text intact for public parser and readiness calls.
fn artifact(path: &str, text: &str) -> TextArtifact {
    TextArtifact {
        path: path.to_string(),
        text: text.to_string(),
    }
}

/// Build drawing evidence from a reported length without creating a file.
fn file(path: &str, byte_len: u64) -> FileArtifact {
    FileArtifact {
        path: path.to_string(),
        byte_len,
    }
}

/// Collect present warning text in emission order for assertions independent of rendering.
fn messages(violations: &[crate::report::Violation]) -> Vec<String> {
    violations
        .iter()
        .filter_map(|violation| violation.message().map(str::to_owned))
        .collect()
}
