//! Byte decoding and exact candidate expectations for sketch fuzz cases.

use hypersolve::CandidateCertificationReport;

/// Read a signed little-endian 16-bit coordinate. The harness must supply
/// at least two bytes starting at `index`.
pub(super) fn coordinate(data: &[u8], index: usize) -> i64 {
    i64::from(i16::from_le_bytes([data[index], data[index + 1]]))
}

/// Require one certificate per expected active row. The listed zero-based
/// indices must be violated and every other row must be satisfied. Check
/// the report totals too, so an inconclusive or missing row cannot pass
/// as a negative example.
pub(super) fn check_rows(
    report: &CandidateCertificationReport,
    count: usize,
    violations: &[usize],
) {
    assert_eq!(report.rows.len(), count);
    assert_eq!(report.all_satisfied(), violations.is_empty());
    assert_eq!(report.certified_violation_rows, violations.len());
    assert_eq!(report.certified_satisfied_rows, count - violations.len());
    assert_eq!(report.bounded_unknown_rows, 0);
    assert_eq!(report.lossy_adapter_only_rows, 0);
    assert_eq!(report.replay_failure_rows, 0);
    for (i, row) in report.rows.iter().enumerate() {
        if violations.contains(&i) {
            assert!(
                row.status.is_certified_violation(),
                "row {i}: {:?}",
                row.status
            );
        } else {
            assert!(
                row.status.is_certified_satisfied(),
                "row {i}: {:?}",
                row.status
            );
        }
    }
}
