//! Closed balls around exact real centers, with rational radii and certified membership.
use crate::{DyadicBudget, DyadicInterval, IntervalError, RationalInterval};
use hyperreal::{Rational, Real};

/// A certified relation of a queried exact point to a closed real ball.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BallRelation {
    /// The queried point belongs to the ball, including its boundary.
    Contained,
    /// The queried point is strictly outside the ball.
    Excluded,
    /// Current certified bounds do not decide membership.
    Unresolved,
}

/// A symbolic exact center with an exact nonnegative rational radius.
///
/// The center remains authoritative; enclosure conversion never replaces it.
/// This initial carrier deliberately has no general product or quotient:
/// those operations need certified magnitude bounds on the centers first.
#[derive(Clone, Debug)]
pub struct RealBall {
    /// Exact center retained across enclosure requests and affine operations.
    center: Real,
    /// Nonnegative half-width in the same units as the center.
    radius: Rational,
}

impl RealBall {
    /// Retain the exact center without evaluating it. A zero radius gives a
    /// singleton. A negative radius returns [`IntervalError::NegativeRadius`].
    pub fn new(center: Real, radius: Rational) -> Result<Self, IntervalError> {
        if radius.is_negative() {
            return Err(IntervalError::NegativeRadius);
        }
        Ok(Self { center, radius })
    }

    /// The singleton at a symbolic exact center.
    pub fn point(center: Real) -> Self {
        Self {
            center,
            radius: Rational::zero(),
        }
    }

    /// The retained exact center, including Hyperreal's shared construction.
    pub fn center(&self) -> &Real {
        &self.center
    }

    /// The validated nonnegative exact radius.
    pub fn radius(&self) -> &Rational {
        &self.radius
    }

    /// Exact Minkowski sum, with no enclosure or scalar decision.
    pub fn add(&self, other: &Self) -> Self {
        Self {
            center: &self.center + &other.center,
            radius: &self.radius + &other.radius,
        }
    }

    /// The set of all `x - y` with `x` in this ball and `y` in the other.
    /// The center is the difference of the centers. The radii add because the
    /// two points vary independently, even when both arguments are the same ball.
    pub fn sub(&self, other: &Self) -> Self {
        Self {
            center: &self.center - &other.center,
            radius: &self.radius + &other.radius,
        }
    }

    /// Exact affine image `scale * x + offset`, with radius `abs(scale) * radius`.
    pub fn affine(&self, scale: &Rational, offset: &Real) -> Self {
        let magnitude = if scale.is_negative() {
            -scale
        } else {
            scale.clone()
        };
        Self {
            center: Real::from(scale.clone()) * &self.center + offset,
            radius: magnitude * &self.radius,
        }
    }

    /// Rational enclosure from Hyperreal's certified center bounds, expanded by
    /// the exact radius. Precision is center-grid spacing `2^precision`, not a
    /// promise about output width or radius. The radius need not be dyadic.
    ///
    /// Even a rational center is rounded onto this grid before expansion.
    /// For an exact rational singleton independent of the requested grid,
    /// use [`RationalInterval::from_real`] on the center.
    /// An unavailable center enclosure returns [`IntervalError::EnclosureUnavailable`].
    /// Center evaluation and rational expansion have no total work or memory
    /// bound here. Extreme grid shifts can require large allocations.
    ///
    /// ```
    /// use hyperinterval::{RationalInterval, RealBall};
    /// use hyperreal::{Rational, Real};
    ///
    /// let third = Rational::fraction(1, 3)?;
    /// let ball = RealBall::new(Real::from(third.clone()), third.clone())?;
    /// let center = RationalInterval::from_real(ball.center(), -2)?;
    /// assert_eq!(center, RationalInterval::point(third));
    /// // The center lies between 1/4 and 1/2. Expand both sides by 1/3.
    /// let expanded = ball.to_rational(-2)?;
    /// assert_eq!(expanded.into_bounds(),
    ///            Some((Rational::fraction(-1, 12)?, Rational::fraction(5, 6)?)));
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn to_rational(&self, precision: i32) -> Result<RationalInterval, IntervalError> {
        let [lower, upper] = self
            .center
            .certified_dyadic_interval(precision)
            .ok_or(IntervalError::EnclosureUnavailable)?;
        // Validate the external enclosure's order before transporting it.
        let center = RationalInterval::new(lower, upper)?;
        Ok(center.add(&RationalInterval::from_nominal_uncertainty(
            &Rational::zero(),
            &self.radius,
        )?))
    }

    /// Outward dyadic enclosure at grid spacing `2^precision`.
    /// First reserves `|precision| + 1` magnitude bits and the same number of
    /// work units. A refused reservation leaves the counter intact. An admitted
    /// reservation remains charged if the center enclosure is unavailable.
    /// Conversion then rounds the expanded rational endpoints outward using the
    /// remaining budget. Hyperreal center evaluation and rational radius expansion
    /// take place outside that counter.
    ///
    /// ```
    /// use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError, RealBall};
    /// use hyperreal::{Rational, Real};
    /// use std::sync::{Arc, atomic::AtomicBool};
    ///
    /// let mut root = Real::from(2).sqrt().unwrap();
    /// root.abort(Arc::new(AtomicBool::new(true)));
    /// let stopped = RealBall::point(root);
    /// let mut short = DyadicBudget::new(9, 8);
    /// assert_eq!(stopped.to_dyadic(-8, &mut short), Err(IntervalError::WorkExhausted));
    /// assert_eq!(short.remaining_work(), 8);
    /// let mut admitted = DyadicBudget::new(9, 9);
    /// assert_eq!(stopped.to_dyadic(-8, &mut admitted), Err(IntervalError::EnclosureUnavailable));
    /// assert_eq!(admitted.remaining_work(), 0);
    ///
    /// let third = Rational::fraction(1, 3).unwrap();
    /// let ball = RealBall::new(Real::from(third.clone()), third).unwrap();
    /// let mut work = DyadicBudget::new(128, 1_000_000);
    /// let image = ball.to_dyadic(-2, &mut work).unwrap();
    /// // Rounding −1/12 down and 5/6 up to quarters gives [−1/4, 1].
    /// assert_eq!(image, DyadicInterval::new((-1).into(), 4.into(), -2).unwrap());
    /// ```
    pub fn to_dyadic(
        &self,
        precision: i32,
        budget: &mut DyadicBudget,
    ) -> Result<DyadicInterval, IntervalError> {
        budget.reserve(i64::from(precision).unsigned_abs() + 1, 1, false)?;
        self.to_rational(precision)?.to_dyadic(precision, budget)
    }

    /// Classifies exact point membership using a certified bound on
    /// `point - center`. Overlap alone returns `Unresolved`; it cannot certify
    /// either membership or equality. An exact rational displacement resolves
    /// either side of a closed boundary even when it is off the dyadic grid.
    /// Exact rational displacements need no refinement. For symbolic displacement
    /// the caller's two abort flags are inspected before and after enclosure.
    /// A single flag can be forwarded into Hyperreal evaluation. When both
    /// operands have distinct flags, the other flag is observed at the
    /// boundaries and cannot promise immediate interruption. Observed cancellation
    /// or unavailable evaluation returns `EnclosureUnavailable`.
    pub fn classify_point(
        &self,
        point: &Real,
        precision: i32,
    ) -> Result<BallRelation, IntervalError> {
        let mut translated = point - &self.center;
        let allowed = RationalInterval::from_nominal_uncertainty(&Rational::zero(), &self.radius)?;
        if let Some(exact) = translated.exact_rational_ref() {
            return Ok(if allowed.contains_point(exact) {
                BallRelation::Contained
            } else {
                BallRelation::Excluded
            });
        }

        let query_signal = point.abort_signal();
        let center_signal = self.center.abort_signal();
        let cancelled = || {
            [query_signal, center_signal]
                .into_iter()
                .flatten()
                .any(|flag| flag.load(core::sync::atomic::Ordering::Relaxed))
        };
        if cancelled() {
            return Err(IntervalError::EnclosureUnavailable);
        }
        // Keep the translation's inherited signal when its arithmetic path
        // supplied one. Other paths can attach one source flag to the result.
        if translated.abort_signal().is_none()
            && let Some(signal) = query_signal.or(center_signal)
        {
            translated.abort(signal.clone());
        }
        let difference = Self::point(translated).to_rational(precision)?;
        if cancelled() {
            return Err(IntervalError::EnclosureUnavailable);
        }
        Ok(if difference.subset_of(&allowed) {
            BallRelation::Contained
        } else if difference.disjoint(&allowed) {
            BallRelation::Excluded
        } else {
            BallRelation::Unresolved
        })
    }
}
