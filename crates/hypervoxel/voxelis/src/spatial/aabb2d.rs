//! Closed rectangular bounds in the floating-point plane.

use glam::Vec2;

/// Axis-aligned bounds including both corners. An inverted axis represents
/// an empty interval. A NaN bound is invalid and makes point and overlap
/// predicates return false.
#[derive(Debug)]
pub struct Aabb2d {
    /// Inclusive lower coordinate on each axis, stored as supplied.
    pub min: Vec2,
    /// Inclusive upper coordinate on each axis, stored as supplied.
    pub max: Vec2,
}

impl Aabb2d {
    /// Store two corners directly, preserving inverted and degenerate axes.
    pub const fn with_min_max(min: Vec2, max: Vec2) -> Self {
        Self { min, max }
    }

    /// Store the position and the binary32 sum of position and signed size.
    pub fn with_position_and_size(position: Vec2, size: Vec2) -> Self {
        Self {
            min: position,
            max: position + size,
        }
    }

    /// Compute the smallest enclosing axis-aligned box. Empty operands
    /// contribute no points. A NaN-bearing operand propagates its stored
    /// bounds, with the first taking precedence when both are invalid.
    pub fn union(&self, other: &Self) -> Self {
        if self.min.is_nan() || self.max.is_nan() {
            return Self::with_min_max(self.min, self.max);
        }
        if other.min.is_nan() || other.max.is_nan() || !self.ordered() {
            return Self::with_min_max(other.min, other.max);
        }
        if !other.ordered() {
            return Self::with_min_max(self.min, self.max);
        }
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    /// Subtract the stored lower corner from the upper corner componentwise.
    /// Inverted axes retain their signed extent and IEEE subtraction may yield NaN.
    pub fn size(&self) -> Vec2 {
        self.max - self.min
    }

    /// Test inclusive membership along both axes. NaN coordinates fail comparison.
    pub const fn contains(&self, point: Vec2) -> bool {
        point.x >= self.min.x
            && point.x <= self.max.x
            && point.y >= self.min.y
            && point.y <= self.max.y
    }

    /// Test whether both boxes share a point, including edge or corner contact.
    pub const fn intersects(&self, other: &Self) -> bool {
        self.ordered()
            && other.ordered()
            && self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
    }

    /// Both closed coordinate intervals contain at least one value.
    const fn ordered(&self) -> bool {
        self.min.x <= self.max.x && self.min.y <= self.max.y
    }
}
