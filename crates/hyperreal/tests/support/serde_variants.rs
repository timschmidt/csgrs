//! Check the ordered private tags reported by Serde for unknown variants.

/// Compare the complete, quoted list so a prefix such as `Pi` cannot match
/// `PiPow`. Ignore only the diagnostic prefix and optional JSON location.
/// Changes to Serde's diagnostic format require review of this test helper.
pub(crate) fn assert_inventory(error: &str, names: &[&str], context: &str) {
    let reported = error
        .split_once("expected one of ")
        .expect("serde reports the complete private variant set")
        .1
        .split(" at line ")
        .next()
        .expect("variant list precedes source location");
    let expected = names
        .iter()
        .map(|name| format!("`{name}`"))
        .collect::<Vec<_>>()
        .join(", ");
    assert_eq!(reported, expected, "{context}");
}
