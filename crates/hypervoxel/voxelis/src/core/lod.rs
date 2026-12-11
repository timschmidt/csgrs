//! Level-of-detail selection for voxel traversal and meshing.
//!
//! `Lod::new(0)` selects full resolution. Each larger value removes one level
//! from the effective tree depth, saturating at depth zero where the consuming
//! API uses [`crate::MaxDepth::for_lod`].

/// Number of levels to omit when selecting a coarser grid. Zero requests full resolution.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Lod(
    /// Unsaturated offset, including values larger than a tree depth.
    u8,
);

impl From<Lod> for u8 {
    #[inline]
    /// Extract the requested offset unchanged.
    fn from(id: Lod) -> u8 {
        id.0
    }
}

impl From<u8> for Lod {
    #[inline]
    /// Preserve the entire byte range.
    fn from(raw: u8) -> Self {
        Self(raw)
    }
}

impl std::fmt::Display for Lod {
    /// Print the requested offset in decimal.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.lod())
    }
}

impl Lod {
    /// Creates a level-of-detail offset.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use voxelis::Lod;
    ///
    /// let lod = Lod::new(3);
    /// assert_eq!(lod.lod(), 3);
    /// ```
    #[must_use]
    #[inline(always)]
    pub const fn new(lod: u8) -> Self {
        Self(lod)
    }

    /// Returns the level of detail as `u8`.
    ///
    /// # Examples
    ///
    /// ```
    /// use voxelis::Lod;
    ///
    /// let lod = Lod::new(2);
    /// assert_eq!(lod.lod(), 2);
    /// ```
    #[must_use]
    #[inline(always)]
    pub const fn lod(&self) -> u8 {
        self.0
    }
}

/// Representation and boundaries of the unsigned coarsening offset.
#[cfg(test)]
mod tests {
    use super::*;

    /// Keep the requested offset before applying it to a depth.
    #[test]
    fn test_new() {
        let lod = Lod::new(5);
        assert_eq!(lod.lod(), 5);
    }

    /// Render the numeric offset in decimal.
    #[test]
    fn test_display() {
        let lod = Lod::new(7);
        assert_eq!(format!("{lod}"), "7");
    }

    /// Recover the exact offset through the integer conversion.
    #[test]
    fn test_roundtrip() {
        let val: u8 = 8;
        let lod = Lod::new(val);
        let back: u8 = lod.into();
        assert_eq!(val, back);
    }

    /// Represent full resolution with offset zero.
    #[test]
    fn test_zero_lod() {
        let lod = Lod::new(0);
        assert_eq!(lod.lod(), 0);
    }

    /// Preserve even offsets larger than every supported tree depth.
    #[test]
    fn test_max_lod() {
        let lod = Lod::new(u8::MAX);
        assert_eq!(lod.lod(), 255);
    }
}
