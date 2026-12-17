//! Exact extrema for decimal coordinates in mechanical and drawing reports.
//!
//! Order source tokens before any units, transforms or geometric interpretation.
//! The scalar parser limits scientific expansion. Total work and memory depend
//! on the file and token sizes without an aggregate budget.

use hyperreal::{Problem, Rational};

/// Compare rational values while retaining the source text for display.
/// This avoids both rounding and expanding scientific notation for output.
#[derive(Clone)]
pub(super) struct Coordinate<'a> {
    /// Signed decimal with optional exponent, borrowed from the file.
    text: &'a str,
    /// Exact ordering key for this token.
    value: Rational,
}

impl<'a> Coordinate<'a> {
    /// Admit finite decimal or scientific literals. Preserve the exact
    /// parser's expansion refusal and reject slash fractions at this boundary.
    pub(super) fn read(text: &'a str) -> Result<Self, Problem> {
        if text.contains('/') {
            return Err(Problem::BadDecimal);
        }
        Ok(Self {
            text,
            value: text.parse()?,
        })
    }

    /// Retain the six-place display for short fixed decimals without
    /// truncating longer spellings or changing an exponent.
    fn display(&self) -> String {
        if self.text.contains(['e', 'E']) {
            return self.text.to_owned();
        }
        let (whole, decimals) = self.text.split_once('.').unwrap_or((self.text, ""));
        format!("{whole}.{decimals:0<6}")
    }
}

/// Componentwise extrema of a nonempty sequence of complete file positions.
/// The caller owns record validation and must withhold incomplete bounds.
pub(super) struct Bounds<'a, const N: usize> {
    /// Smallest source value on each axis in file order.
    min: [Coordinate<'a>; N],
    /// Largest source value on each axis in file order.
    max: [Coordinate<'a>; N],
}

impl<'a, const N: usize> Bounds<'a, N> {
    /// Initialize from the first complete point. Keep the first supplied
    /// spelling at a tie so presentation never decides mathematical order.
    pub(super) fn include(slot: &mut Option<Self>, point: [Coordinate<'a>; N]) {
        if let Some(b) = slot {
            for (axis, coordinate) in point.into_iter().enumerate() {
                if coordinate.value < b.min[axis].value {
                    b.min[axis] = coordinate;
                } else if coordinate.value > b.max[axis].value {
                    b.max[axis] = coordinate;
                }
            }
        } else {
            *slot = Some(Bounds {
                min: point.clone(),
                max: point,
            });
        }
    }

    /// Render both corners without rounding any coordinate.
    pub(super) fn display(&self) -> String {
        format!(
            "{}..{}",
            self.min.each_ref().map(Coordinate::display).join(","),
            self.max.each_ref().map(Coordinate::display).join(",")
        )
    }
}
