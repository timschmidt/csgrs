//! Completion receipts for single-line interval replay payloads.

/// Report the original single-line payload after reconstruction and all downstream checks pass.
pub(crate) fn confirm(case: &str, payload: &str) {
    println!("HYPERINTERVAL_REPLAYED {case} {payload}");
}

/// Recognize a receipt with or without the inline test label emitted by single-thread libtest.
pub(crate) fn confirmed(stdout: &str, case: &str, payload: &str) -> bool {
    let prefix = format!("test {case} ... ");
    let receipt = format!("HYPERINTERVAL_REPLAYED {case} {payload}");
    stdout
        .lines()
        .any(|line| line.strip_prefix(&prefix).unwrap_or(line) == receipt)
}
