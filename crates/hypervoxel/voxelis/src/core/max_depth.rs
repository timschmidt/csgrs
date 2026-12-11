//! Validated maximum depths for voxel trees.

use crate::interner::MAX_ALLOWED_DEPTH;

use super::Lod;

/// Maximum tree depth, always less than the implementation limit.
///
/// # Examples
///
/// ```rust
/// use voxelis::MaxDepth;
///
/// let depth = MaxDepth::new(6);
/// assert_eq!(depth.max(), 6);
/// ```
#[repr(transparent)]
#[derive(Copy, Clone)]
pub struct MaxDepth(
    /// Level of the finest voxel, currently zero through six.
    u8,
);

impl From<MaxDepth> for u8 {
    #[inline]
    /// Recover the admitted level.
    fn from(id: MaxDepth) -> u8 {
        id.0
    }
}

impl TryFrom<u8> for MaxDepth {
    /// Static diagnostic for an unsupported level count.
    type Error = &'static str;

    #[inline]
    /// Admit zero through six and return an error for larger values.
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        if value < MAX_ALLOWED_DEPTH as u8 {
            Ok(Self(value))
        } else {
            Err("Max depth exceeds allowed limit")
        }
    }
}

impl MaxDepth {
    /// Creates a maximum depth.
    ///
    /// # Panics
    ///
    /// Panics if `max >= MAX_ALLOWED_DEPTH`.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use voxelis::MaxDepth;
    ///
    /// let depth = MaxDepth::new(6);
    /// assert_eq!(depth.max(), 6);
    /// ```
    #[must_use]
    #[inline(always)]
    pub const fn new(max: u8) -> Self {
        assert!(
            max < MAX_ALLOWED_DEPTH as u8,
            "Max depth exceeds allowed limit"
        );
        Self(max)
    }

    /// Returns the maximum depth as `u8`.
    ///
    /// # Examples
    ///
    /// ```
    /// use voxelis::MaxDepth;
    ///
    /// let depth = MaxDepth::new(6);
    /// assert_eq!(depth.max(), 6);
    /// ```
    #[must_use]
    #[inline(always)]
    pub const fn max(&self) -> u8 {
        self.0
    }

    /// Returns the maximum depth as a `usize`.
    ///
    /// # Examples
    ///
    /// ```
    /// use voxelis::MaxDepth;
    ///
    /// let depth = MaxDepth::new(6);
    /// assert_eq!(depth.as_usize(), 6usize);
    /// ```
    #[must_use]
    pub const fn as_usize(&self) -> usize {
        self.0 as usize
    }

    /// Subtracts `lod` from this depth, saturating at zero.
    ///
    /// # Examples
    ///
    /// ```
    /// use voxelis::{MaxDepth, Lod};
    ///
    /// let max_depth = MaxDepth::new(6);
    /// let lod = Lod::new(2);
    /// let reduced = max_depth.for_lod(lod);
    /// assert_eq!(reduced.max(), 4);
    /// ```
    #[must_use]
    pub fn for_lod(&self, lod: Lod) -> Self {
        let max = self.0.saturating_sub(lod.lod());
        Self(max)
    }
}

impl std::fmt::Display for MaxDepth {
    /// Print the finest level in decimal.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.max())
    }
}

impl std::fmt::Debug for MaxDepth {
    /// Print the finest level in decimal.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.max())
    }
}

/// Bounds, conversions and saturating coarsening of a fixed tree depth.
#[cfg(test)]
mod tests {
    use super::*;

    /// Preserve a legal six-level tree depth.
    #[test]
    fn test_new() {
        let depth = MaxDepth::new(6);
        assert_eq!(depth.max(), 6);
    }

    /// Enforce the exclusive implementation limit.
    #[test]
    #[should_panic(expected = "Max depth exceeds allowed limit")]
    fn test_max_allowed_depth() {
        let _ = MaxDepth::new(MAX_ALLOWED_DEPTH as u8);
    }

    /// Render the validated number of levels in both formatting modes.
    #[test]
    fn test_display_and_debug() {
        let depth = MaxDepth::new(6);
        assert_eq!(format!("{depth}"), "6");
        assert_eq!(format!("{depth:?}"), "6");
    }

    /// Reject construction at the exclusive upper bound.
    #[test]
    #[should_panic(expected = "Max depth exceeds allowed limit")]
    fn test_new_current_eq_max() {
        let _ = MaxDepth::new(MAX_ALLOWED_DEPTH as u8);
    }

    /// Admit a single-cell root.
    #[test]
    fn test_zero_zero_depth() {
        let depth = MaxDepth::new(0);
        assert_eq!(depth.max(), 0);
    }

    /// Admit the deepest supported level.
    #[test]
    fn test_maximum_valid_depth() {
        let max = MAX_ALLOWED_DEPTH as u8 - 1;
        let depth = MaxDepth::new(max);
        assert_eq!(depth.max(), max);
    }

    /// Preserve an admitted byte through fallible conversion.
    #[test]
    fn test_try_from_ok() {
        let val: u8 = 5;
        let depth = MaxDepth::try_from(val);
        assert!(depth.is_ok());
        assert_eq!(depth.unwrap().max(), 5);
    }

    /// Return the validation error at the excluded limit.
    #[test]
    fn test_try_from_err() {
        let val: u8 = MAX_ALLOWED_DEPTH as u8;
        let depth = MaxDepth::try_from(val);
        assert!(depth.is_err());
    }

    /// Subtract an in-range coarsening offset.
    #[test]
    fn test_for_lod() {
        let max_depth = MaxDepth::new(6);
        let lod = Lod::new(2);
        let reduced = max_depth.for_lod(lod);
        assert_eq!(reduced.max(), 4);
    }

    /// Map an oversized coarsening offset to the single root.
    #[test]
    fn test_for_lod_saturate() {
        let max_depth = MaxDepth::new(2);
        let lod = Lod::new(5);
        let reduced = max_depth.for_lod(lod);
        assert_eq!(reduced.max(), 0);
    }
}
