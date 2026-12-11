//! Decimal timing cells shared by the retained-fuzz and Hyperreal history tables.

/// Format integer nanoseconds so the next history refresh recovers the same value.
/// Use ns below 1,000 and us, ms or s at successive powers of 1,000. Scaled
/// values have at least three fractional digits and as many as nanosecond precision needs.
pub fn format_duration(nanos: u128) -> String {
    let (scale, width, unit) = match nanos {
        0..1_000 => return format!("{nanos} ns"),
        1_000..1_000_000 => (1_000, 3, "us"),
        1_000_000..1_000_000_000 => (1_000_000, 6, "ms"),
        _ => (1_000_000_000, 9, "s"),
    };
    let mut fraction = format!("{:0width$}", nanos % scale);
    while fraction.len() > 3 && fraction.ends_with('0') {
        fraction.pop();
    }
    format!("{}.{fraction} {unit}", nanos / scale)
}

/// Parse a signed decimal exponent. Saturation outside i128 preserves the
/// position of the radix point relative to every digit in an addressable input.
fn exponent(text: &str) -> Option<i128> {
    let digits = text.strip_prefix(['+', '-']).unwrap_or(text);
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    Some(text.parse().unwrap_or_else(|_| {
        if text.starts_with('-') {
            i128::MIN
        } else {
            i128::MAX
        }
    }))
}

/// Read one unsigned decimal number and one ns, us, ms or s unit separated by
/// whitespace. Accept a leading plus, fractional digits and scientific notation.
/// Round to the nearest nanosecond with half ties rounded up. Return `None`
/// for malformed cells or a rounded value outside u128. Parsing uses linear
/// input work and constant scratch space, independent of the exponent magnitude.
pub fn parse_duration_nanos(cell: &str) -> Option<u128> {
    let mut tokens = cell.split_whitespace();
    let number = tokens.next()?;
    let scale = match tokens.next()? {
        "ns" => 0,
        "us" => 3,
        "ms" => 6,
        "s" => 9,
        _ => return None,
    };
    if tokens.next().is_some() {
        return None;
    }
    let number = number.strip_prefix('+').unwrap_or(number);
    let (mantissa, power) = match number.split_once(['e', 'E']) {
        Some((mantissa, power)) => (mantissa, exponent(power)?),
        None => (number, 0),
    };
    let (whole, fraction) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    let mut digits = whole.bytes().chain(fraction.bytes());
    if whole.is_empty() && fraction.is_empty() || !digits.clone().all(|b| b.is_ascii_digit()) {
        return None;
    }
    // Count the digit positions left of the decimal point after scaling to ns.
    let places = power.saturating_add(whole.len() as i128 + scale);
    if places < 0 {
        return Some(0);
    }
    let retained = places.min((whole.len() + fraction.len()) as i128) as usize;
    let nanos = digits.by_ref().take(retained).try_fold(0u128, |n, digit| {
        n.checked_mul(10)?.checked_add(u128::from(digit - b'0'))
    })?;
    if let Some(next) = digits.next() {
        return nanos.checked_add(u128::from(next >= b'5'));
    }
    if nanos == 0 {
        return Some(0);
    }
    let zeros = u32::try_from(places - retained as i128).ok()?;
    nanos.checked_mul(10u128.checked_pow(zeros)?)
}

#[cfg(test)]
/// Exact decimal expectations at rounding, unit and range boundaries.
mod tests {
    use super::*;

    /// Check the persisted spelling across unit transitions and through the last u128 nanosecond.
    #[test]
    fn scaled_cells_round_trip_without_floating_point() {
        for (nanos, cell) in [
            (0, "0 ns"),
            (999, "999 ns"),
            (1_000, "1.000 us"),
            (999_999, "999.999 us"),
            (1_000_000, "1.000 ms"),
            (1_000_010, "1.00001 ms"),
            (999_999_999, "999.999999 ms"),
            (1_000_000_000, "1.000 s"),
            (1_000_000_001, "1.000000001 s"),
            (u128::MAX, "340282366920938463463374607431.768211455 s"),
        ] {
            assert_eq!(format_duration(nanos), cell);
            assert_eq!(parse_duration_nanos(cell), Some(nanos));
        }
    }

    /// Historical decimal and exponent spellings round once in nanoseconds.
    /// Reject a rounded overflow or malformed token even after a very long exponent.
    #[test]
    fn decimal_cells_round_at_the_nanosecond_boundary() {
        for (cell, expected) in [
            (" .0000000005 s ", 1),
            ("+.499999999999999999999 ns", 0),
            ("00051.e-2 ns", 1),
            ("1E+3 us", 1_000_000),
            ("9e-999999999999999999999999999999999999999999 s", 0),
            ("0e999999999999999999999999999999999999999999 ms", 0),
            ("340282366920938463463374607431768211454.5 ns", u128::MAX),
            ("340282366920938463463374607431768211455.49 ns", u128::MAX),
        ] {
            assert_eq!(parse_duration_nanos(cell), Some(expected), "{cell}");
        }
        for cell in [
            ". ns",
            "+ ns",
            "e1 ns",
            "1e ns",
            "1e--2 ns",
            "0x1 ns",
            "1.2.3 ns",
            "3 sec",
            "3",
            "-1 ns",
            "NaN s",
            "infinity ms",
            "1e4 ms x",
            "1e999999999999999999999999999999999999999999x ns",
            "1e999999999999999999999999999999999999999999 ns",
            "340282366920938463463374607431768211455.5 ns",
        ] {
            assert_eq!(parse_duration_nanos(cell), None, "{cell}");
        }
    }
}
