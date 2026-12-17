//! Check waiver file boundaries before any finding can be suppressed.

use super::load_waivers;

/// Reject the entire list on a bad entry, identifying its file and key
/// even after successfully reading a narrower selector from another file.
fn reject_key(json: &str, key: &str) {
    let dir = tempfile::tempdir().unwrap();
    let valid = dir.path().join("first.json");
    let typo = dir.path().join("second.json");
    std::fs::write(&valid, r#"{"waivers":[{"id":"one"}]}"#).unwrap();
    std::fs::write(&typo, json).unwrap();
    let error = load_waivers(&[valid, typo.clone()]).unwrap_err();
    let detail = format!("{error:#}");
    assert!(
        detail.contains(&typo.display().to_string())
            && detail.contains("unknown field")
            && detail.contains(key),
        "{detail}"
    );
}

/// A misspelled layer constraint must never become check-wide suppression.
#[test]
fn waiver_import_layer_typo() {
    reject_key(
        r#"{"waivers":[{"check":"copper-width-readiness","layer":["B.Cu"]}]}"#,
        "layer",
    );
}

/// Validate decoded JSON keys, including later entries in one file.
#[test]
fn waiver_import_message_typo() {
    reject_key(
        r#"{"waivers":[{"check":"clearance"},{"check":"trace","message\u005fcontain":"only this"}]}"#,
        "message_contain",
    );
}

/// A singular top-level key is not an intentionally empty list.
#[test]
fn waiver_import_root_typo() {
    reject_key(r#"{"waiver":[{"id":"one"}]}"#, "waiver");
}

/// Empty JSON objects, repeated paths and incomplete review
/// metadata stay admissible. Governance runs after matching.
#[test]
fn waiver_import_order() {
    assert!(load_waivers(&[]).unwrap().is_empty());
    let dir = tempfile::tempdir().unwrap();
    let first = dir.path().join("first.json");
    let second = dir.path().join("second.json");
    let empty = dir.path().join("empty.json");
    std::fs::write(
        &first,
        r#"{"waivers":[{"id":"one"},{"id":"two","layers":["B.Cu"]}]}"#,
    )
    .unwrap();
    std::fs::write(&second, r#"{"waivers":[{"id":"three","owner":"PCB"}]}"#).unwrap();
    std::fs::write(&empty, "{}").unwrap();
    let rows = load_waivers(&[first.clone(), empty, second, first]).unwrap();
    assert_eq!(
        rows.iter()
            .map(|r| r.id.as_deref().unwrap())
            .collect::<Vec<_>>(),
        ["one", "two", "three", "one", "two"]
    );
    assert_eq!(rows[1].layers, ["B.Cu"]);
    assert_eq!(rows[2].owner.as_deref(), Some("PCB"));
    assert!(rows[0].reason.is_none());
}
