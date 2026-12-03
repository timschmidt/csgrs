//! Byte decoding and exact candidate expectations for sketch fuzz cases.

use hypersolve::CandidateCertificationReport;

/// Read a signed little-endian 16-bit coordinate. The harness must supply
/// at least two bytes starting at `index`.
pub(super) fn coordinate(data: &[u8], index: usize) -> i64 {
    i64::from(i16::from_le_bytes([data[index], data[index + 1]]))
}

/// Require a proof of satisfaction for each unaffected row and a proof of
/// violation at the optional perturbed coordinate or length.
pub(super) fn check_rows(report: &CandidateCertificationReport, violation: Option<usize>) {
    assert_eq!(report.all_satisfied(), violation.is_none());
    assert_eq!(
        report.certified_violation_rows,
        usize::from(violation.is_some())
    );
    for (i, row) in report.rows.iter().enumerate() {
        if Some(i) == violation {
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
