//! Shared pair selection and bounded identity checks for the representation corpus.

use hyperreal::{CertifiedRealEquality, CertifiedRealSign, Real, RealSign};

/// Accept a proof of equality or zero difference. Reject a proof of inequality
/// or a nonzero difference even when the rational enclosures overlap. If both
/// decisions remain unknown at the requested binary precision, disjoint
/// enclosures disprove the fixture identity and overlapping enclosures leave
/// it unresolved. An unavailable enclosure also fails the check.
pub(crate) fn assert_consistent_with_equality(
    left: &Real,
    right: &Real,
    precision: i32,
    context: &str,
) {
    match left.certified_eq_until(right, precision) {
        CertifiedRealEquality::Equal { .. } => return,
        CertifiedRealEquality::NotEqual { certificate } => {
            panic!("{context}: certified inequality ({certificate:?})")
        }
        CertifiedRealEquality::Unknown { .. } => {}
    }
    match (left - right).certified_sign_until(precision) {
        CertifiedRealSign::Known {
            sign: RealSign::Zero,
            ..
        } => return,
        CertifiedRealSign::Known { sign, .. } => panic!("{context}: nonzero difference ({sign:?})"),
        CertifiedRealSign::Unknown { .. } => {}
    }

    let [left_lower, left_upper] = left
        .certified_rational_interval(precision)
        .unwrap_or_else(|| panic!("{context}: missing left enclosure"));
    let [right_lower, right_upper] = right
        .certified_rational_interval(precision)
        .unwrap_or_else(|| panic!("{context}: missing right enclosure"));
    assert!(
        left_lower <= right_upper && right_lower <= left_upper,
        "{context}: disjoint enclosures for expected identity"
    );
}

/// Pair each representative with a cyclic shift of the same inventory. The
/// first byte selects the shift. Empty input selects the diagonal and an
/// empty inventory yields no pairs.
pub(crate) fn rotated_pairs<'a, T>(
    cases: &'a [T],
    data: &[u8],
) -> impl Iterator<Item = (&'a T, &'a T)> {
    let stride = usize::from(data.first().copied().unwrap_or(0)) % cases.len().max(1);
    cases.iter().zip(cases.iter().cycle().skip(stride))
}
