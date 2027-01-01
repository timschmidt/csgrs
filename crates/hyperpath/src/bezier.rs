//! Exact planar Bézier spans on the closed unit interval.
//!
//! [`QuadraticBezier`] and [`CubicBezier`] use the Bernstein basis directly.
//! [`HigherOrderBezier`] interpolates five or six controls with de Casteljau's
//! algorithm. The degree here is the control count minus one. Degree elevation
//! or repeated controls can represent a polynomial of lower degree.
//!
//! [`RationalQuadraticBezier`] adds a nonnegative middle weight. Its
//! denominator stays positive even at zero weight. All four carriers evaluate
//! positions and unnormalized derivatives at a [`BezierParameter`]. A zero
//! derivative at one parameter need not mean a constant curve.
//!
//! ```
//! use hyperlimit::{Point2, PredicatePolicy};
//! use hyperpath::{BezierParameter, RationalQuadraticBezier};
//!
//! let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
//! let curve = RationalQuadraticBezier::new(
//!     p(0, 0), p(1, 5), p(4, 0), 0.into(), PredicatePolicy::STRICT,
//! )?;
//! // A zero middle weight removes its contribution. At t = 1/3
//! // the two endpoints have weights 4/9 and 1/9 before division.
//! assert_eq!(curve.derivative(BezierParameter::new(0, 1).unwrap())?, p(0, 0));
//! assert_eq!(curve.eval(BezierParameter::new(1, 3).unwrap())?.x,
//!            (hyperreal::Real::from(4) / hyperreal::Real::from(5)).unwrap());
//! # Ok::<(), hyperpath::RationalQuadraticBezierError>(())
//! ```

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign};
use hyperreal::{Problem, Rational, Real, RealExactSetFacts};

/// Exact rational Bézier parameter in the closed interval `[0, 1]`.
///
/// Construction preserves the supplied numerator and denominator. Derived equality
/// compares the stored pair. Convert to [`Real`] to work with its rational value.
///
/// ```
/// use hyperpath::BezierParameter;
/// let half = BezierParameter::new(2, 4).unwrap();
/// assert_eq!((half.numerator(), half.denominator()), (2, 4));
/// assert_eq!(half.to_real(), BezierParameter::new(1, 2).unwrap().to_real());
/// ```
///
/// Only validated pairs can reach evaluation, subdivision and inverse-length replay.
///
/// ```compile_fail,E0451
/// use hyperpath::BezierParameter;
/// let outside = BezierParameter { numerator: 2, denominator: 1 };
/// ```
///
/// ```compile_fail,E0616
/// use hyperpath::BezierParameter;
/// let mut start = BezierParameter::new(0, 1).unwrap();
/// start.denominator = 0;
/// ```
///
/// ```compile_fail,E0616
/// use hyperpath::BezierParameter;
/// let mut end = BezierParameter::new(1, 1).unwrap();
/// end.numerator = 2;
/// ```
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BezierParameter {
    /// Numerator of the parameter.
    numerator: i64,
    /// Positive denominator of the parameter.
    denominator: u64,
}

impl BezierParameter {
    /// Unit-chart origin used to evaluate outgoing endpoint derivatives.
    pub(crate) const START: Self = Self {
        numerator: 0,
        denominator: 1,
    };

    /// Unit-chart terminus used to evaluate incoming endpoint derivatives.
    pub(crate) const END: Self = Self {
        numerator: 1,
        denominator: 1,
    };

    /// Reject a zero denominator first, then a numerator outside
    /// `0..=denominator`. Unreduced pairs are accepted.
    pub const fn new(numerator: i64, denominator: u64) -> Result<Self, BezierParameterError> {
        if denominator == 0 {
            return Err(BezierParameterError::ZeroDenominator);
        }
        if numerator < 0 {
            return Err(BezierParameterError::OutOfRange);
        }
        if numerator as u64 > denominator {
            return Err(BezierParameterError::OutOfRange);
        }
        Ok(Self {
            numerator,
            denominator,
        })
    }

    /// Return the numerator supplied at construction, before fraction reduction.
    pub const fn numerator(self) -> i64 {
        self.numerator
    }

    /// Return the positive denominator supplied at construction, before fraction reduction.
    pub const fn denominator(self) -> u64 {
        self.denominator
    }

    /// Convert the validated pair to its exact rational value.
    pub fn to_real(self) -> Real {
        Real::new(Rational::fraction(self.numerator, self.denominator).unwrap())
    }
}

/// Errors while constructing a Bezier parameter.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierParameterError {
    /// Denominator was zero.
    ZeroDenominator,
    /// Parameter was outside `[0, 1]`.
    OutOfRange,
}

/// Cached facts for a quadratic Bezier.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticBezierFacts {
    /// Exact-set facts across all control point coordinates.
    pub control_exact: RealExactSetFacts,
    /// Squared chord length from start to end.
    pub chord_length_squared: Real,
    /// True when structural equality recognizes one repeated point.
    /// False does not rule out equal values with different representations.
    pub known_degenerate: bool,
}

/// Exact quadratic Bezier path segment.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticBezier {
    /// First Bernstein control and image at parameter zero.
    start: Point2,
    /// Endpoint velocities are twice the successive differences from
    /// the start to this control and from this control to the end.
    control: Point2,
    /// Last Bernstein control and image at parameter one.
    end: Point2,
    /// Construction-time scalar and chord facts for this control polygon.
    facts: QuadraticBezierFacts,
}

/// Cached facts for a rational quadratic Bezier/conic segment.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalQuadraticBezierFacts {
    /// Exact-set facts across all control point coordinates and the middle weight.
    pub exact: RealExactSetFacts,
    /// Squared chord length from start to end.
    pub chord_length_squared: Real,
}

/// A rational quadratic with unit endpoint weights.
///
/// A zero middle weight retains the middle control for inspection but
/// removes its contribution to both position and velocity. For distinct
/// endpoints the image is then a segment with stationary ends.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalQuadraticBezier {
    /// First Bernstein control and image at parameter zero.
    start: Point2,
    /// Each endpoint derivative is twice the weight times its adjacent
    /// control difference. A zero weight makes both derivatives vanish.
    control: Point2,
    /// Last Bernstein control and image at parameter one.
    end: Point2,
    /// Nonnegative homogeneous weight of the interior control.
    control_weight: Real,
    /// Construction-time scalar and chord facts for this control polygon.
    facts: RationalQuadraticBezierFacts,
}

/// Cached facts for a cubic Bezier.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezierFacts {
    /// Exact-set facts across all control point coordinates.
    pub control_exact: RealExactSetFacts,
    /// Squared chord length from start to end.
    pub chord_length_squared: Real,
    /// True when structural equality recognizes one repeated point.
    /// False does not rule out equal values with different representations.
    pub known_degenerate: bool,
}

/// Four Bernstein controls in traversal order. Repeating the first
/// or last control makes the corresponding endpoint stationary.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezier {
    /// First Bernstein control and image at parameter zero.
    start: Point2,
    /// Interior control adjacent to the start.
    control0: Point2,
    /// Interior control adjacent to the end.
    control1: Point2,
    /// Last Bernstein control and image at parameter one.
    end: Point2,
    /// Construction-time scalar and chord facts for this control polygon.
    facts: CubicBezierFacts,
}

/// Cached facts for a higher-order polynomial Bezier.
#[derive(Clone, Debug, PartialEq)]
pub struct HigherOrderBezierFacts {
    /// Exact-set facts across all control point coordinates.
    pub control_exact: RealExactSetFacts,
    /// Bernstein degree from the control count, even for a constant span.
    pub degree: usize,
    /// Squared chord length from start to end.
    pub chord_length_squared: Real,
    /// True when structural equality recognizes one repeated point.
    /// False does not rule out equal values with different representations.
    pub known_degenerate: bool,
}

/// A quartic or quintic span with an owned control polygon.
///
/// Use [`Self::quartic`] or [`Self::quintic`] for fixed arity and
/// [`Self::new`] to validate a vector. Evaluation copies the polygon
/// into scratch space. Derivatives also allocate a polygon of adjacent
/// differences. Allocation failure is outside the degree error contract.
#[derive(Clone, Debug, PartialEq)]
pub struct HigherOrderBezier {
    /// Five or six Bernstein controls in traversal order, including both endpoints.
    control_points: Vec<Point2>,
    /// Construction-time scalar and chord facts for this control polygon.
    facts: HigherOrderBezierFacts,
}

/// Errors while constructing higher-order Beziers.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HigherOrderBezierError {
    /// Degree was not a supported quartic or quintic curve.
    UnsupportedDegree,
}

/// Errors while constructing or evaluating rational quadratic Beziers.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RationalQuadraticBezierError {
    /// The middle weight has a certified negative sign.
    NegativeWeight,
    /// A coordinate division by the positive weight polynomial or its square failed.
    DenominatorFailure(
        /// Scalar refusal from the first failed coordinate, in x then y order.
        Problem,
    ),
    /// The selected predicate policy could not certify the weight sign.
    PredicateUnresolved,
}

impl std::fmt::Display for RationalQuadraticBezierError {
    /// Distinguish weight admission from a failed evaluation or derivative.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NegativeWeight => f.write_str("the middle weight is negative"),
            Self::PredicateUnresolved => f.write_str("the middle weight sign is unresolved"),
            Self::DenominatorFailure(source) => {
                write!(f, "cannot divide a homogeneous coordinate: {source}")
            }
        }
    }
}

impl std::error::Error for RationalQuadraticBezierError {
    /// Expose the division error without inferring a pole from a scalar refusal.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::DenominatorFailure(source) => Some(source),
            Self::NegativeWeight | Self::PredicateUnresolved => None,
        }
    }
}

impl CubicBezier {
    /// Store all four controls, allowing closed loops and stationary endpoints.
    pub fn new(start: Point2, control0: Point2, control1: Point2, end: Point2) -> Self {
        let facts = cubic_bezier_facts(&start, &control0, &control1, &end);
        Self {
            start,
            control0,
            control1,
            end,
            facts,
        }
    }

    /// Return the start control point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Return the first interior control point.
    pub const fn control0(&self) -> &Point2 {
        &self.control0
    }

    /// Return the second interior control point.
    pub const fn control1(&self) -> &Point2 {
        &self.control1
    }

    /// Return the end control point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Borrow the scalar inventory and chord data computed at construction.
    pub const fn facts(&self) -> &CubicBezierFacts {
        &self.facts
    }

    /// Evaluate the cubic Bezier at an exact rational parameter.
    ///
    /// The Bernstein form `(1-t)^3 p0 + 3(1-t)^2t p1 +
    /// 3(1-t)t^2 p2 + t^3 p3` is evaluated directly in `Real`.
    pub fn eval(&self, t: BezierParameter) -> Point2 {
        let t = t.to_real();
        let one_minus_t = Real::one() - t.clone();
        let three = Real::from(3);
        let omt2 = one_minus_t.clone() * one_minus_t.clone();
        let t2 = t.clone() * t.clone();
        let start_weight = omt2.clone() * one_minus_t.clone();
        let control0_weight = three.clone() * omt2 * t.clone();
        let control1_weight = three * one_minus_t * t2.clone();
        let end_weight = t2 * t;
        Point2::new(
            self.start.x.clone() * start_weight.clone()
                + self.control0.x.clone() * control0_weight.clone()
                + self.control1.x.clone() * control1_weight.clone()
                + self.end.x.clone() * end_weight.clone(),
            self.start.y.clone() * start_weight
                + self.control0.y.clone() * control0_weight
                + self.control1.y.clone() * control1_weight
                + self.end.y.clone() * end_weight,
        )
    }

    /// Evaluate the exact cubic hodograph at a rational parameter.
    ///
    /// The derivative is the quadratic Bezier
    /// `3(1-t)^2(p1-p0) + 6(1-t)t(p2-p1) + 3t^2(p3-p2)`.
    /// The returned vector is the velocity at `t`, including zero
    /// at a stationary parameter.
    pub fn derivative(&self, t: BezierParameter) -> Point2 {
        let t = t.to_real();
        let one_minus_t = Real::one() - t.clone();
        let three = Real::from(3);
        let six = Real::from(6);
        let omt2 = one_minus_t.clone() * one_minus_t.clone();
        let t2 = t.clone() * t.clone();
        let start_weight = three.clone() * omt2;
        let middle_weight = six * one_minus_t * t;
        let end_weight = three * t2;
        Point2::new(
            (self.control0.x.clone() - self.start.x.clone()) * start_weight.clone()
                + (self.control1.x.clone() - self.control0.x.clone()) * middle_weight.clone()
                + (self.end.x.clone() - self.control1.x.clone()) * end_weight.clone(),
            (self.control0.y.clone() - self.start.y.clone()) * start_weight
                + (self.control1.y.clone() - self.control0.y.clone()) * middle_weight
                + (self.end.y.clone() - self.control1.y.clone()) * end_weight,
        )
    }

    /// Return the exact squared speed at a rational parameter.
    ///
    /// The dot product avoids taking a square root. A zero value
    /// certifies a stationary parameter only at this sample.
    pub fn speed_squared(&self, t: BezierParameter) -> Real {
        let derivative = self.derivative(t);
        Real::signed_product_sum(
            [true, true],
            [
                [&derivative.x, &derivative.x],
                [&derivative.y, &derivative.y],
            ],
        )
    }
}

impl QuadraticBezier {
    /// Store all three controls, including coincident points and retracing spans.
    pub fn new(start: Point2, control: Point2, end: Point2) -> Self {
        let facts = quadratic_bezier_facts(&start, &control, &end);
        Self {
            start,
            control,
            end,
            facts,
        }
    }

    /// Return the start control point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Return the interior Bernstein control, which may lie off the curve.
    pub const fn control(&self) -> &Point2 {
        &self.control
    }

    /// Return the end control point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Borrow the scalar inventory and chord data computed at construction.
    pub const fn facts(&self) -> &QuadraticBezierFacts {
        &self.facts
    }

    /// Evaluate the Bezier at an exact rational parameter.
    ///
    /// The quadratic Bernstein polynomial is evaluated as
    /// `(1-t)^2 p0 + 2(1-t)t p1 + t^2 p2`, retaining polynomial structure in
    /// `Real`. This is exact for rational `t` and exact control points.
    pub fn eval(&self, t: BezierParameter) -> Point2 {
        let t = t.to_real();
        let one_minus_t = Real::one() - t.clone();
        let two = Real::from(2);
        let start_weight = one_minus_t.clone() * one_minus_t.clone();
        let control_weight = two * one_minus_t * t.clone();
        let end_weight = t.clone() * t;
        Point2::new(
            self.start.x.clone() * start_weight.clone()
                + self.control.x.clone() * control_weight.clone()
                + self.end.x.clone() * end_weight.clone(),
            self.start.y.clone() * start_weight
                + self.control.y.clone() * control_weight
                + self.end.y.clone() * end_weight,
        )
    }

    /// Evaluate the exact quadratic hodograph at a rational parameter.
    ///
    /// The derivative is the linear Bezier
    /// `2(1-t)(p1-p0) + 2t(p2-p1)`. This follows the
    /// predicate-first exact-geometry approach in Yap and preserves the
    /// polynomial derivative used by Farouki-style PH and feed-rate analyses.
    pub fn derivative(&self, t: BezierParameter) -> Point2 {
        let t = t.to_real();
        let one_minus_t = Real::one() - t.clone();
        let two = Real::from(2);
        let start_weight = two.clone() * one_minus_t;
        let end_weight = two * t;
        Point2::new(
            (self.control.x.clone() - self.start.x.clone()) * start_weight.clone()
                + (self.end.x.clone() - self.control.x.clone()) * end_weight.clone(),
            (self.control.y.clone() - self.start.y.clone()) * start_weight
                + (self.end.y.clone() - self.control.y.clone()) * end_weight,
        )
    }

    /// Return the exact squared speed at a rational parameter.
    pub fn speed_squared(&self, t: BezierParameter) -> Real {
        let derivative = self.derivative(t);
        Real::signed_product_sum(
            [true, true],
            [
                [&derivative.x, &derivative.x],
                [&derivative.y, &derivative.y],
            ],
        )
    }
}

impl HigherOrderBezier {
    /// Construct an exact quartic Bezier.
    pub fn quartic(
        start: Point2,
        control0: Point2,
        control1: Point2,
        control2: Point2,
        end: Point2,
    ) -> Self {
        Self::new(vec![start, control0, control1, control2, end])
            .expect("quartic constructor supplies five control points")
    }

    /// Construct an exact quintic Bezier.
    pub fn quintic(
        start: Point2,
        control0: Point2,
        control1: Point2,
        control2: Point2,
        control3: Point2,
        end: Point2,
    ) -> Self {
        Self::new(vec![start, control0, control1, control2, control3, end])
            .expect("quintic constructor supplies six control points")
    }

    /// Take five or six controls in traversal order. Any other length,
    /// including zero, returns [`HigherOrderBezierError::UnsupportedDegree`].
    pub fn new(control_points: Vec<Point2>) -> Result<Self, HigherOrderBezierError> {
        let degree = control_points
            .len()
            .checked_sub(1)
            .ok_or(HigherOrderBezierError::UnsupportedDegree)?;
        if degree != 4 && degree != 5 {
            return Err(HigherOrderBezierError::UnsupportedDegree);
        }
        let facts = higher_order_bezier_facts(&control_points);
        Ok(Self {
            control_points,
            facts,
        })
    }

    /// Return retained control points.
    pub fn control_points(&self) -> &[Point2] {
        &self.control_points
    }

    /// Return the start control point.
    pub fn start(&self) -> &Point2 {
        &self.control_points[0]
    }

    /// Return the end control point.
    pub fn end(&self) -> &Point2 {
        &self.control_points[self.control_points.len() - 1]
    }

    /// Borrow the scalar inventory and chord data computed at construction.
    pub const fn facts(&self) -> &HigherOrderBezierFacts {
        &self.facts
    }

    /// Evaluate the curve at an exact rational parameter.
    ///
    /// De Casteljau interpolation is used instead of expanding Bernstein
    /// coefficients by hand. That keeps the implementation degree-agnostic
    /// for quartic/quintic fixtures while every interpolation remains exact in
    /// `Real`.
    pub fn eval(&self, t: BezierParameter) -> Point2 {
        de_casteljau_point(&self.control_points, t.to_real())
    }

    /// Evaluate the exact hodograph at a rational parameter.
    ///
    /// The derivative of an `n` degree Bezier is the `n - 1` degree Bezier
    /// with control points `n * (p[i + 1] - p[i])`. Evaluate that
    /// polygon at `t` to obtain a single velocity vector.
    pub fn derivative(&self, t: BezierParameter) -> Point2 {
        let degree = Real::from(self.facts.degree as i64);
        let derivative_controls = self
            .control_points
            .windows(2)
            .map(|pair| {
                Point2::new(
                    (pair[1].x.clone() - pair[0].x.clone()) * degree.clone(),
                    (pair[1].y.clone() - pair[0].y.clone()) * degree.clone(),
                )
            })
            .collect::<Vec<_>>();
        de_casteljau_point(&derivative_controls, t.to_real())
    }

    /// Return exact squared speed at a rational parameter.
    pub fn speed_squared(&self, t: BezierParameter) -> Real {
        let derivative = self.derivative(t);
        Real::signed_product_sum(
            [true, true],
            [
                [&derivative.x, &derivative.x],
                [&derivative.y, &derivative.y],
            ],
        )
    }
}

impl RationalQuadraticBezier {
    /// Admit a certified nonnegative middle weight between two unit endpoint weights.
    /// Zero omits the interior control from the numerator. An unresolved sign
    /// under either policy returns [`RationalQuadraticBezierError::PredicateUnresolved`].
    pub fn new(
        start: Point2,
        control: Point2,
        end: Point2,
        control_weight: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, RationalQuadraticBezierError> {
        match classify_real_sign(&control_weight, policy.certified_only()).value() {
            Some(Sign::Negative) => return Err(RationalQuadraticBezierError::NegativeWeight),
            Some(Sign::Zero | Sign::Positive) => {}
            None => return Err(RationalQuadraticBezierError::PredicateUnresolved),
        }
        let facts = rational_quadratic_bezier_facts(&start, &control, &end, &control_weight);
        Ok(Self {
            start,
            control,
            end,
            control_weight,
            facts,
        })
    }

    /// Return the start control point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Return the interior Bernstein control, which may lie off the curve.
    pub const fn control(&self) -> &Point2 {
        &self.control
    }

    /// Return the end control point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Return the exact middle control-point weight.
    pub const fn control_weight(&self) -> &Real {
        &self.control_weight
    }

    /// Borrow the scalar inventory and chord data computed at construction.
    pub const fn facts(&self) -> &RationalQuadraticBezierFacts {
        &self.facts
    }

    /// Evaluate the rational quadratic at an exact rational parameter.
    ///
    /// The denominator `(1-t)^2 + 2(1-t)t*w + t^2` is at least
    /// `(1-t)^2 + t^2 >= 1/2`. If the scalar implementation cannot
    /// divide either coordinate, return [`RationalQuadraticBezierError::DenominatorFailure`].
    pub fn eval(&self, t: BezierParameter) -> Result<Point2, RationalQuadraticBezierError> {
        let t = t.to_real();
        let one_minus_t = Real::one() - t.clone();
        let two = Real::from(2);
        let start_weight = one_minus_t.clone() * one_minus_t.clone();
        let control_weight = two * one_minus_t * t.clone() * self.control_weight.clone();
        let end_weight = t.clone() * t;
        let denominator = start_weight.clone() + control_weight.clone() + end_weight.clone();
        let x = self.start.x.clone() * start_weight.clone()
            + self.control.x.clone() * control_weight.clone()
            + self.end.x.clone() * end_weight.clone();
        let y = self.start.y.clone() * start_weight
            + self.control.y.clone() * control_weight
            + self.end.y.clone() * end_weight;
        Ok(Point2::new(
            (x / denominator.clone()).map_err(RationalQuadraticBezierError::DenominatorFailure)?,
            (y / denominator).map_err(RationalQuadraticBezierError::DenominatorFailure)?,
        ))
    }

    /// Evaluate the exact rational-quadratic derivative at a rational parameter.
    ///
    /// The derivative is computed with the homogeneous quotient rule
    /// `(N'W - NW') / W^2`, where `N` is the weighted control-point numerator
    /// and `W` is the weight polynomial. A failed coordinate division
    /// returns [`RationalQuadraticBezierError::DenominatorFailure`].
    pub fn derivative(&self, t: BezierParameter) -> Result<Point2, RationalQuadraticBezierError> {
        let t = t.to_real();
        let one_minus_t = Real::one() - t.clone();
        let two = Real::from(2);

        let b0 = one_minus_t.clone() * one_minus_t.clone();
        let b1 = two.clone() * one_minus_t.clone() * t.clone() * self.control_weight.clone();
        let b2 = t.clone() * t.clone();
        let w = b0.clone() + b1.clone() + b2.clone();

        let db0 = -two.clone() * one_minus_t;
        let db1 =
            two.clone() * self.control_weight.clone() * (Real::one() - Real::from(2) * t.clone());
        let db2 = two * t;
        let dw = db0.clone() + db1.clone() + db2.clone();

        let nx = self.start.x.clone() * b0.clone()
            + self.control.x.clone() * b1.clone()
            + self.end.x.clone() * b2.clone();
        let ny = self.start.y.clone() * b0 + self.control.y.clone() * b1 + self.end.y.clone() * b2;
        let dnx = self.start.x.clone() * db0.clone()
            + self.control.x.clone() * db1.clone()
            + self.end.x.clone() * db2.clone();
        let dny =
            self.start.y.clone() * db0 + self.control.y.clone() * db1 + self.end.y.clone() * db2;
        let denominator = w.clone() * w.clone();

        Ok(Point2::new(
            ((dnx * w.clone() - nx * dw.clone()) / denominator.clone())
                .map_err(RationalQuadraticBezierError::DenominatorFailure)?,
            ((dny * w - ny * dw) / denominator)
                .map_err(RationalQuadraticBezierError::DenominatorFailure)?,
        ))
    }

    /// Square and sum both velocity components, propagating any
    /// denominator failure from [`Self::derivative`].
    pub fn speed_squared(&self, t: BezierParameter) -> Result<Real, RationalQuadraticBezierError> {
        let derivative = self.derivative(t)?;
        Ok(Real::signed_product_sum(
            [true, true],
            [
                [&derivative.x, &derivative.x],
                [&derivative.y, &derivative.y],
            ],
        ))
    }
}

/// Collect six scalar representations, squared endpoint displacement and adjacent control equality.
fn quadratic_bezier_facts(start: &Point2, control: &Point2, end: &Point2) -> QuadraticBezierFacts {
    let dx = end.x.clone() - start.x.clone();
    let dy = end.y.clone() - start.y.clone();
    QuadraticBezierFacts {
        control_exact: Real::exact_set_facts([
            &start.x, &start.y, &control.x, &control.y, &end.x, &end.y,
        ]),
        chord_length_squared: Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]]),
        known_degenerate: start == control && control == end,
    }
}

/// Collect eight scalar representations, squared endpoint displacement and adjacent control equality.
fn cubic_bezier_facts(
    start: &Point2,
    control0: &Point2,
    control1: &Point2,
    end: &Point2,
) -> CubicBezierFacts {
    let dx = end.x.clone() - start.x.clone();
    let dy = end.y.clone() - start.y.clone();
    CubicBezierFacts {
        control_exact: Real::exact_set_facts([
            &start.x,
            &start.y,
            &control0.x,
            &control0.y,
            &control1.x,
            &control1.y,
            &end.x,
            &end.y,
        ]),
        chord_length_squared: Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]]),
        known_degenerate: start == control0 && control0 == control1 && control1 == end,
    }
}

/// Inspect the admitted control polygon for its degree, scalar storage, chord and adjacent equality.
fn higher_order_bezier_facts(control_points: &[Point2]) -> HigherOrderBezierFacts {
    let start = &control_points[0];
    let end = &control_points[control_points.len() - 1];
    let dx = end.x.clone() - start.x.clone();
    let dy = end.y.clone() - start.y.clone();
    let coordinates = control_points
        .iter()
        .flat_map(|point| [&point.x, &point.y])
        .collect::<Vec<_>>();
    HigherOrderBezierFacts {
        control_exact: Real::exact_set_facts(coordinates),
        degree: control_points.len() - 1,
        chord_length_squared: Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]]),
        known_degenerate: control_points.windows(2).all(|pair| pair[0] == pair[1]),
    }
}

/// Inspect the six control coordinates and middle weight, and compute the unweighted endpoint chord squared.
fn rational_quadratic_bezier_facts(
    start: &Point2,
    control: &Point2,
    end: &Point2,
    control_weight: &Real,
) -> RationalQuadraticBezierFacts {
    let dx = end.x.clone() - start.x.clone();
    let dy = end.y.clone() - start.y.clone();
    RationalQuadraticBezierFacts {
        exact: Real::exact_set_facts([
            &start.x,
            &start.y,
            &control.x,
            &control.y,
            &end.x,
            &end.y,
            control_weight,
        ]),
        chord_length_squared: Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]]),
    }
}

/// Interpolate adjacent controls in a scratch copy of a nonempty polygon until only its image remains.
fn de_casteljau_point(control_points: &[Point2], t: Real) -> Point2 {
    let one_minus_t = Real::one() - t.clone();
    let mut points = control_points.to_vec();
    for level in 1..control_points.len() {
        for index in 0..(control_points.len() - level) {
            points[index] = Point2::new(
                points[index].x.clone() * one_minus_t.clone()
                    + points[index + 1].x.clone() * t.clone(),
                points[index].y.clone() * one_minus_t.clone()
                    + points[index + 1].y.clone() * t.clone(),
            );
        }
    }
    points.remove(0)
}
