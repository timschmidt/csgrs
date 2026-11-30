//! Exact bulge vertex helpers for line and circular-arc chains.

use hyperreal::Real;

use crate::{CurveResult, Point2, Segment2};

/// One vertex of a line or circular-arc chain. Its bulge is the tangent of
/// one quarter of the signed sweep from this point to the next. Positive
/// bulges traverse counterclockwise and negative bulges traverse clockwise.
#[derive(Clone, Debug, PartialEq)]
pub struct BulgeVertex2 {
    /// Start of the outgoing chord and end of the preceding segment.
    point: Point2,
    /// Zero selects a line. Nonzero magnitudes below, equal to, or above one
    /// select minor, semicircular, or major arcs, respectively.
    bulge: Real,
}

impl BulgeVertex2 {
    /// Store the point and exact outgoing bulge. Segment construction checks
    /// the chord and selects its geometry once the next point is available.
    pub const fn new(point: Point2, bulge: Real) -> Self {
        Self { point, bulge }
    }

    /// Borrow the authored chord endpoint.
    pub const fn point(&self) -> &Point2 {
        &self.point
    }

    /// Borrow the signed bulge retained for the outgoing chord.
    pub const fn bulge(&self) -> &Real {
        &self.bulge
    }

    /// Join this vertex to the point of `next` using this vertex's bulge.
    /// A known zero-length chord gives a construction error. If strict
    /// predicates cannot decide the segment family, this returns
    /// [`AmbiguousBulge`](crate::CurveError::AmbiguousBulge). A circular
    /// segment retains its source bulge.
    ///
    /// ```
    /// use hypercurve::{BulgeVertex2, Point2, Real, Segment2};
    ///
    /// let a = BulgeVertex2::new(Point2::from_values(-2, 0), Real::one());
    /// let b = BulgeVertex2::new(Point2::from_values(2, 0), Real::zero());
    /// let Segment2::Arc(arc) = a.segment_to(&b)? else { panic!("expected a semicircle") };
    /// assert_eq!(arc.center(), &Point2::from_values(0, 0));
    /// assert!(arc.contains_point(&Point2::from_values(0, -2))?);
    /// assert!(matches!(b.segment_to(&a)?, Segment2::Line(_)));
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn segment_to(&self, next: &Self) -> CurveResult<Segment2> {
        Segment2::from_bulge(self.point.clone(), next.point.clone(), self.bulge.clone())
    }
}

#[cfg(test)]
mod tests {
    //! Exercise exact segment-family selection when a bulge needs refinement.
    use super::*;

    /// An unresolved zero still allows a proof of the sign of one plus
    /// that zero. Both signed semicircles must retain the supplied bulge.
    #[test]
    fn bulge_family_uses_available_sign_evidence() {
        let hidden = crate::test_support::terminally_unresolved_zero();
        let end = BulgeVertex2::new(Point2::from_values(1, 0), Real::zero());
        for sign in [-1, 1] {
            let bulge = Real::from(sign) + &hidden;
            let start = BulgeVertex2::new(Point2::from_values(-1, 0), bulge.clone());
            let Segment2::Arc(arc) = start.segment_to(&end).unwrap() else {
                panic!("nonzero bulge requires a circular arc")
            };
            assert_eq!(arc.is_clockwise(), sign < 0);
            assert_eq!(arc.bulge(), Some(&bulge));
        }
        let undecided = BulgeVertex2::new(Point2::from_values(-1, 0), hidden);
        assert_eq!(
            undecided.segment_to(&end),
            Err(crate::CurveError::AmbiguousBulge)
        );
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero = &sine * &sine + &cosine * &cosine - Real::one();
        let straight = BulgeVertex2::new(Point2::from_values(-1, 0), zero);
        let Segment2::Line(line) = straight.segment_to(&end).unwrap() else {
            panic!("a proved zero bulge must produce a line")
        };
        assert_eq!((line.start(), line.end()), (straight.point(), end.point()));
    }
}
