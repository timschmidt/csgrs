//! Decide tight grid bounds for one value from a closed rational enclosure.
use super::bounds;
use rug::Rational;

/// Reasons a reference cannot certify an expected output on the fixture grid.
/// These describe the independent oracle, outside production interval arithmetic.
#[derive(Debug, PartialEq, Eq)]
pub enum GridError {
    /// The supplied arguments or a point bracket are out of order.
    Reversed,
    /// At least one grid floor or ceiling differs across the point bracket.
    Unresolved(
        /// Requested exponent of the binary grid spacing.
        i32,
    ),
}

/// Require the same grid floor and ceiling at both extremes. Monotonicity
/// then fixes both for every possible value, even at negative coordinates.
/// A bracket touching a grid line needs more evidence unless it is a singleton.
/// Return the reason for an inconclusive comparison. Only use materializable
/// grids here, since exact GMP shifts can allocate in proportion to the exponent.
pub fn resolve(
    (lo, hi): (Rational, Rational),
    precision: i32,
) -> Result<(Rational, Rational), GridError> {
    if lo > hi {
        return Err(GridError::Reversed);
    }
    let lower = bounds(lo.clone(), lo, precision);
    let upper = bounds(hi.clone(), hi, precision);
    if lower != upper {
        return Err(GridError::Unresolved(precision));
    }
    Ok(lower)
}
