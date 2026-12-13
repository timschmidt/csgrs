//! Small Gregorian date helpers for review and manifest checks.
//!
//! `hyperdrc` only needs day-level comparisons for governance metadata and
//! generated-file tags, so a compact helper avoids adding a wall-clock date
//! dependency to the core DRC binary.

use std::time::{SystemTime, UNIX_EPOCH};

/// Count complete UTC days since 1970-01-01 using the system clock.
/// A clock reading before the epoch returns `None`.
pub fn current_day_number() -> Option<i64> {
    let seconds = SystemTime::now().duration_since(UNIX_EPOCH).ok()?.as_secs();
    Some((seconds / 86_400) as i64)
}

/// Parse exactly four ASCII year digits, two month digits and two day digits
/// separated by hyphens. Return the signed day relative to 1970-01-01.
/// Invalid Gregorian dates, times, whitespace and other spellings return `None`.
pub fn parse_iso_day(value: &str) -> Option<i64> {
    if value.len() != 10 {
        return None;
    }
    let bytes = value.as_bytes();
    if bytes[4] != b'-' || bytes[7] != b'-' {
        return None;
    }

    let year = parse_fixed_digits(&value[0..4])?;
    let month = parse_fixed_digits(&value[5..7])?;
    let day = parse_fixed_digits(&value[8..10])?;
    calendar_day_number(year, month, day)
}

/// Parse the eight ASCII digits of YYYYMMDD on the same proleptic Gregorian
/// calendar as [`parse_iso_day`]. Years 0000 through 9999 are admitted.
pub fn parse_compact_day(value: &str) -> Option<i64> {
    if value.len() != 8 || !value.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    let year = parse_fixed_digits(&value[0..4])?;
    let month = parse_fixed_digits(&value[4..6])?;
    let day = parse_fixed_digits(&value[6..8])?;
    calendar_day_number(year, month, day)
}

/// Check month and day against the given year before converting to an epoch day.
fn calendar_day_number(year: i64, month: i64, day: i64) -> Option<i64> {
    if !(1..=12).contains(&month) || day < 1 || day > days_in_month(year, month) {
        return None;
    }
    Some(days_from_civil(year, month, day))
}

/// Read one caller-delimited ASCII decimal field, rejecting empty or overflowing values.
fn parse_fixed_digits(value: &str) -> Option<i64> {
    value
        .bytes()
        .all(|byte| byte.is_ascii_digit())
        .then(|| value.parse::<i64>().ok())
        .flatten()
}

/// Return a Gregorian month length, or zero for an invalid month number.
fn days_in_month(year: i64, month: i64) -> i64 {
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if is_leap_year(year) => 29,
        2 => 28,
        _ => 0,
    }
}

/// Apply the Gregorian four-year, century and four-century divisibility rules.
fn is_leap_year(year: i64) -> bool {
    year % 4 == 0 && (year % 100 != 0 || year % 400 == 0)
}

/// Map an admitted civil date to a signed Unix day using March-based 400-year eras.
/// Callers have checked the month and day and parsed a four-digit year.
fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    // Convert Gregorian Y-M-D dates to days since the Unix epoch without a
    // date crate.
    let year = year - i64::from(month <= 2);
    let era = if year >= 0 { year } else { year - 399 } / 400;
    let year_of_era = year - era * 400;
    let month_prime = month + if month > 2 { -3 } else { 9 };
    let day_of_year = (153 * month_prime + 2) / 5 + day - 1;
    let day_of_era = year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
    era * 146_097 + day_of_era - 719_468
}

#[cfg(test)]
/// Validate both metadata spellings against the Unix epoch and calendar boundaries.
mod tests {
    use super::{parse_compact_day, parse_iso_day};

    #[test]
    /// Hyphenated and compact forms denote the same ordinary day and leap day.
    fn parses_iso_and_compact_dates_consistently() {
        assert_eq!(parse_iso_day("2026-05-13"), parse_compact_day("20260513"));
        assert_eq!(parse_iso_day("2024-02-29"), parse_compact_day("20240229"));
    }

    /// Anchor the day count at the epoch and check Gregorian century exceptions
    /// independently of the agreement between the two parsers.
    #[test]
    fn calendar_has_the_unix_origin_and_gregorian_centuries() {
        for (iso, compact, day) in [
            ("1969-12-31", "19691231", -1),
            ("1970-01-01", "19700101", 0),
            ("1970-01-02", "19700102", 1),
            ("2000-02-29", "20000229", 11016),
            ("0000-01-01", "00000101", -719528),
            ("9999-12-31", "99991231", 2932896),
        ] {
            assert_eq!(parse_iso_day(iso), Some(day));
            assert_eq!(parse_compact_day(compact), Some(day));
        }
        for (iso, compact) in [("1900-02-29", "19000229"), ("2100-02-29", "21000229")] {
            assert_eq!(parse_iso_day(iso), None);
            assert_eq!(parse_compact_day(compact), None);
        }
    }

    #[test]
    /// Reject a wrong separator and values beyond the ends of February and the year.
    fn rejects_malformed_or_impossible_dates() {
        assert!(parse_iso_day("2026/05/13").is_none());
        assert!(parse_iso_day("2026-02-30").is_none());
        assert!(parse_compact_day("20260230").is_none());
        assert!(parse_compact_day("20261301").is_none());
    }
}
