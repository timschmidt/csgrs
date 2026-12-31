//! Swept path geometry.
//!
//! Sweeping a closed disk along a straight centerline gives a capsule.
//! The full width is its diameter. Coincident endpoints give a disk and
//! zero width retains just the centerline. PCB spacing checks use the
//! original segment and width directly, including the two round end caps.

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign};
use hyperreal::{Real, RealExactSetFacts};

use crate::segment::LinePathSegment;

/// Cached facts for a swept line segment.
#[derive(Clone, Debug, PartialEq)]
pub struct SweptLineSegmentFacts {
    /// Exact-set facts across centerline endpoints and width.
    pub exact: RealExactSetFacts,
    /// Constructed sweeps carry `Some(true)` after proving the width nonnegative.
    pub width_nonnegative: Option<bool>,
}

/// Centerline segment plus exact sweep width.
#[derive(Clone, Debug, PartialEq)]
pub struct SweptLineSegment {
    /// Exact path between the centers of the two end caps.
    centerline: LinePathSegment,
    /// Full sweep diameter, including zero for the bare centerline.
    width: Real,
    /// Facts established when the width and endpoints were admitted.
    facts: SweptLineSegmentFacts,
}

impl SweptLineSegment {
    /// Retain the centerline and its certified nonnegative full width.
    /// A negative sign and an unresolved sign return distinct errors under either policy.
    pub fn new(
        centerline: LinePathSegment,
        width: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, &'static str> {
        let width_nonnegative = match classify_real_sign(&width, policy.certified_only()).value() {
            Some(Sign::Negative) => return Err("swept path width must be nonnegative"),
            Some(Sign::Zero | Sign::Positive) => Some(true),
            None => return Err("swept path width sign is unresolved"),
        };
        let coordinates = [
            &centerline.start().x,
            &centerline.start().y,
            &centerline.end().x,
            &centerline.end().y,
            &width,
        ];
        let facts = SweptLineSegmentFacts {
            exact: Real::exact_set_facts(coordinates),
            width_nonnegative,
        };
        Ok(Self {
            centerline,
            width,
            facts,
        })
    }

    /// Return centerline geometry.
    pub const fn centerline(&self) -> &LinePathSegment {
        &self.centerline
    }

    /// Return exact sweep width.
    pub const fn width(&self) -> &Real {
        &self.width
    }

    /// Return cached facts.
    pub const fn facts(&self) -> &SweptLineSegmentFacts {
        &self.facts
    }

    /// Return the unsigned axial length, including zero for a point.
    /// Diagonals and unresolved endpoint orders give `None`.
    pub fn axis_centerline_length(&self, policy: PredicatePolicy) -> Option<Real> {
        self.centerline.axis_length(policy)
    }
}
