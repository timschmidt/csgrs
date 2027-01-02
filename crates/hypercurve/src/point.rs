//! Two-dimensional points backed by [`hyperreal::Real`].

use hyperlimit::Point2 as PredicatePoint;
use hyperreal::{Real, TransientArithmetic, ZeroKnowledge};
use std::fmt;
use triomphe::Arc;

/// Subtract Cartesian or knot coordinates. For an integer translated
/// by −1, reuse the bounded signed integer pool. Point and parameter
/// differences can fill an integer slot. Knot refinement and reflection
/// only read published entries.
/// An enclosing reuse-only scope always wins.
/// Fractions and symbolic values keep the caller's retention mode so
/// an existing arithmetic link remains available.
pub(crate) fn coordinate_difference(
    value: &Real,
    origin: &Real,
    mode: TransientArithmetic,
) -> Real {
    if origin.exact_rational_ref().is_some_and(|q| q.is_one())
        && value.exact_rational_ref().is_some_and(|q| q.is_integer())
    {
        mode.run(|| value - origin)
    } else {
        value - origin
    }
}

/// A two-dimensional point with independently represented [`Real`] coordinates.
///
/// [`CurvePoint2`](crate::CurvePoint2) also retains selected geometric points
/// whose exact meaning does not require independent coordinate materialization.
///
/// Equality proves matching coordinates; `false` can also mean that symbolic
/// equality could not be established. Convert to [`CurvePoint2`](crate::CurvePoint2)
/// and use [`coincides_with`](crate::CurvePoint2::coincides_with) for a fallible
/// geometric comparison.
#[derive(Clone)]
pub struct Point2(
    /// Immutable coordinate allocation shared by clones and retained curve endpoints.
    Arc<PredicatePoint>,
);

/// Move Cartesian coordinates into one shared point without evaluating
/// or rounding either scalar. Clones retain the same coordinate storage.
impl TryFrom<[Real; 2]> for Point2 {
    /// A refused coordinate owner yields [`crate::CurveError::StorageUnavailable`].
    type Error = crate::CurveError;

    /// Take the horizontal coordinate first and release both on failure.
    fn try_from([x, y]: [Real; 2]) -> Result<Self, Self::Error> {
        Self::try_new(x, y)
    }
}

impl fmt::Debug for Point2 {
    /// Display both exact coordinates under their Cartesian axis names.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("Point2")
            .field("x", self.x())
            .field("y", self.y())
            .finish()
    }
}

impl PartialEq for Point2 {
    /// Accept shared storage or coordinatewise scalar proofs in both axes.
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
            || Self::coordinates_match([self.x(), self.y()], [other.x(), other.y()])
    }
}

impl Point2 {
    /// Prove coincidence or separation of two rational points without
    /// constructing a displacement or a squared distance. Both coordinate
    /// pairs must have immediate scalar proofs. An unresolved comparison
    /// leaves the caller's symbolic or wider distance test available.
    pub(crate) fn immediate_equality(&self, other: &Self) -> Option<bool> {
        let horizontal = self.x().immediate_equality(other.x())?;
        let vertical = self.y().immediate_equality(other.y())?;
        Some(horizontal && vertical)
    }

    /// Check x then y using point equality's scalar proofs. Neither
    /// coordinate pair needs a point owner. Unproved equality returns false.
    pub(crate) fn coordinates_match(left: [&Real; 2], right: [&Real; 2]) -> bool {
        /// Consult immediate equality and then the known zero status of the difference.
        fn coordinate_eq(left: &Real, right: &Real) -> bool {
            left.immediate_equality(right)
                .unwrap_or_else(|| (left - right).zero_status() == ZeroKnowledge::Zero)
        }

        coordinate_eq(left[0], right[0]) && coordinate_eq(left[1], right[1])
    }
}

#[cfg(test)]
mod equality_tests;

impl Point2 {
    /// Store the two coordinates in one shared allocation. This constructor
    /// uses infallible allocation. Use `Point2::try_from([x, y])` to handle
    /// a refused coordinate allocation.
    pub fn new(x: Real, y: Real) -> Self {
        Self(Arc::new(PredicatePoint::new(x, y)))
    }

    /// Keep exact coordinates together for a fallible construction.
    /// Refusing the point allocation releases both scalar handles.
    pub(crate) fn try_new(x: Real, y: Real) -> crate::CurveResult<Self> {
        crate::storage::share(PredicatePoint::new(x, y)).map(Self)
    }

    /// Refuse one Cartesian coordinate allocation after allowing `skip`
    /// matching requests. Match the shared predicate point payload.
    #[cfg(test)]
    pub(crate) fn refuse_storage<T>(skip: usize, query: impl FnOnce() -> T) -> T {
        crate::storage::interrupt_owner::<PredicatePoint, _>(skip, None, query)
    }

    /// Whether both handles retain the same live allocation.
    #[inline]
    pub(crate) fn shares_storage(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// Convert both values to Cartesian scalars and share them using the
    /// infallible allocation in [`Self::new`].
    pub fn from_values<X, Y>(x: X, y: Y) -> Self
    where
        X: Into<Real>,
        Y: Into<Real>,
    {
        Self::new(x.into(), y.into())
    }

    /// Borrow the exact shared pair for a predicate. Derived line filters
    /// can borrow these coordinates for the lifetime of the source point.
    pub(crate) fn predicate_point(&self) -> &PredicatePoint {
        &self.0
    }

    /// Returns the x coordinate.
    #[inline]
    pub fn x(&self) -> &Real {
        &self.0.x
    }

    /// Returns the y coordinate.
    #[inline]
    pub fn y(&self) -> &Real {
        &self.0.y
    }

    /// Address of the live coordinate allocation. Clones share this process-local key,
    /// and the allocator may reuse it after the final handle is dropped.
    pub(crate) fn identity(&self) -> u64 {
        Arc::as_ptr(&self.0) as usize as u64
    }

    /// Return the horizontal and vertical components of `self - other`.
    /// An integer translation by −1 can reuse or publish a small
    /// integer. Unpooled results or cold reuse-only misses can still
    /// allocate private storage.
    pub fn delta_from(&self, other: &Self) -> (Real, Real) {
        (
            coordinate_difference(self.x(), other.x(), TransientArithmetic::InternIntegers),
            coordinate_difference(self.y(), other.y(), TransientArithmetic::InternIntegers),
        )
    }

    /// Return the sum of squared coordinate differences. Exact-rational deltas
    /// use the rational product sum directly; other deltas retain their scalar expressions.
    pub fn distance_squared(&self, other: &Self) -> Real {
        let (dx, dy) = self.delta_from(other);
        if dx.exact_rational_ref().is_some() && dy.exact_rational_ref().is_some() {
            return Real::exact_rational_signed_product_sum_known_exact(
                [true; 2],
                [[&dx, &dx], [&dy, &dy]],
            );
        }
        Real::signed_product_sum([true; 2], [[&dx, &dx], [&dy, &dy]])
    }

    /// Oriented determinant of the two position vectors relative to the origin.
    pub(crate) fn cross_product(&self, other: &Self) -> Real {
        Real::diff_of_products(self.x(), other.y(), self.y(), other.x())
    }

    /// Evaluate `(1 − t) self + t other`. Parameters outside the unit interval extrapolate.
    /// Result storage uses the infallible allocation in [`Self::new`].
    pub fn lerp(&self, other: &Self, t: Real) -> Self {
        let one_minus_t = Real::one() - &t;
        self.lerp_with_weights(other, &one_minus_t, &t)
    }

    /// Interpolates with caller-provided affine weights that are shared by one
    /// de Casteljau level or triangle. The caller supplies complementary weights.
    pub(crate) fn lerp_with_weights(&self, other: &Self, one_minus_t: &Real, t: &Real) -> Self {
        let [x, y] = self.affine_coordinates(other, one_minus_t, t);
        Self::new(x, y)
    }

    /// Form the two weighted sums without allocating a point owner. Callers
    /// supply complementary weights and choose how to store the coordinates.
    pub(crate) fn affine_coordinates(
        &self,
        other: &Self,
        one_minus_t: &Real,
        t: &Real,
    ) -> [Real; 2] {
        Self::blend_coordinates([self.x(), self.y()], [other.x(), other.y()], one_minus_t, t)
    }

    /// Combine two coordinate pairs with complementary weights. Successive
    /// de Casteljau levels can share the scalar expressions without allocating
    /// a point owner for each intermediate pair.
    pub(crate) fn blend_coordinates(
        left: [&Real; 2],
        right: [&Real; 2],
        one_minus_t: &Real,
        t: &Real,
    ) -> [Real; 2] {
        [
            (left[0] * one_minus_t) + (right[0] * t),
            (left[1] * one_minus_t) + (right[1] * t),
        ]
    }

    /// Evaluate the two affine rows on this point, preserving exact scalar
    /// expressions. The caller checks map admissibility. A refused shared
    /// coordinate owner returns [`crate::CurveError::StorageUnavailable`].
    pub(crate) fn affine_image(
        &self,
        [m00, m01, m10, m11, tx, ty]: [&Real; 6],
    ) -> crate::CurveResult<Self> {
        Self::try_new(
            m00 * self.x() + m01 * self.y() + tx,
            m10 * self.x() + m11 * self.y() + ty,
        )
    }

    /// Add a Cartesian displacement and store the two exact sums using
    /// the infallible allocation in [`Self::new`].
    pub fn translated(&self, dx: Real, dy: Real) -> Self {
        Self::new(self.x() + dx, self.y() + dy)
    }

    /// Returns conservative structural facts for this point's coordinates.
    ///
    /// The facts expose exact-rational schedule eligibility and symbolic
    /// dependency families without exposing scalar internals. They are intended
    /// for object-level dispatch in the style described by exact-computation discipline.
    pub fn structural_facts(&self) -> crate::Point2Facts {
        crate::facts::point2_facts(self)
    }
}

/// Storage, ownership and arithmetic contracts for Cartesian point handles.
#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;

    /// Refuse the point itself before retrying with the same exact
    /// coordinates. The array order and irrational selection survive.
    #[test]
    fn coordinate_pair_storage_retry() {
        let row = [r!(-3 / 7), Real::from(2).sqrt().unwrap()];
        let make = || Point2::try_from(row.clone());
        assert_eq!(
            Point2::refuse_storage(0, make),
            Err(crate::CurveError::StorageUnavailable)
        );
        let point = make().unwrap();
        assert_eq!(point.x(), &row[0]);
        assert_eq!(point.y(), &row[1]);
        assert!(point.shares_storage(&point.clone()));
    }

    /// Cloning retains both coordinates and their allocation identity.
    #[test]
    fn clones_share_exact_coordinate_storage_and_identity() {
        let point = Point2::from_values(3_i8, -5_i8);
        let clone = point.clone();

        assert!(point.shares_storage(&clone));
        assert_eq!(point.identity(), clone.identity());
        assert_eq!(point.x(), clone.x());
        assert_eq!(point.y(), clone.y());
    }

    /// A shared point can move between threads and be borrowed concurrently.
    #[test]
    fn point_handle_remains_send_and_sync() {
        /// Compile only for a type satisfying both thread-safety bounds.
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<Point2>();
    }

    /// The handle fits in one word and its payload contains exactly two scalars.
    #[test]
    fn point_storage_preserves_one_word_handle_layout() {
        assert_eq!(size_of::<Point2>(), size_of::<usize>());
        assert_eq!(size_of::<PredicatePoint>(), 2 * size_of::<Real>());
    }

    /// A clone keeps its allocation alive after the original handle is dropped.
    #[test]
    fn cloned_point_outlives_its_original_owner() {
        let clone = {
            let original = Point2::from_values(7_i8, -9_i8);
            original.clone()
        };
        assert_eq!(clone, Point2::from_values(7_i8, -9_i8));
    }

    /// The displacement from (1, 1) to (−1, −63) needs the
    /// signed difference −2 and the extreme negative pool entry.
    /// Demand the exact values before comparing storage, then reverse
    /// the displacement and recover the endpoint by translation.
    #[test]
    fn negative_unit_shifts_share_signed_integer_slots() {
        let start = Point2::from_values(1, 1);
        let end = Point2::from_values(-1, -63);
        let (dx, dy) = end.delta_from(&start);
        for (value, expected) in [(&dx, -2), (&dy, -64)] {
            let pooled = hyperreal::Rational::new(expected);
            let actual = value.exact_rational_ref().unwrap();
            assert_eq!(actual, &pooled);
            assert_eq!(actual.storage_identity(), pooled.storage_identity());
        }
        assert_eq!(start.delta_from(&end), (-&dx, -&dy));
        assert_eq!(start.translated(dx, dy), end);
    }

    /// Compare the fused squared distance with the expanded rational and radical expressions.
    #[test]
    fn distance_squared_fuses_exact_deltas_and_preserves_symbolic_expression() {
        let exact_start = Point2::new(r!(-7 / 3), r!(5 / 2));
        let exact_end = Point2::new(r!(11 / 5), r!(-13 / 7));
        let (exact_dx, exact_dy) = exact_start.delta_from(&exact_end);
        assert_eq!(
            exact_start.distance_squared(&exact_end),
            &exact_dx * &exact_dx + &exact_dy * &exact_dy
        );

        let sqrt_two = Real::from(2).sqrt().unwrap();
        let symbolic_start = Point2::new(sqrt_two.clone(), Real::from(3));
        let symbolic_end = Point2::new(Real::from(1), -sqrt_two);
        let (symbolic_dx, symbolic_dy) = symbolic_start.delta_from(&symbolic_end);
        assert_eq!(
            symbolic_start.distance_squared(&symbolic_end),
            &symbolic_dx * &symbolic_dx + &symbolic_dy * &symbolic_dy
        );
    }

    /// Compare exact rational and radical determinants with the expanded products.
    #[test]
    fn cross_product_fuses_exact_coordinates_and_preserves_symbolic_expression() {
        let exact_left = Point2::from_values(-7, 5);
        let exact_right = Point2::from_values(11, -13);
        assert_eq!(
            exact_left.cross_product(&exact_right),
            exact_left.x() * exact_right.y() - exact_left.y() * exact_right.x()
        );

        let sqrt_two = Real::from(2).sqrt().unwrap();
        let symbolic_left = Point2::new(sqrt_two.clone(), Real::from(3));
        let symbolic_right = Point2::new(Real::from(5), -sqrt_two);
        assert_eq!(
            symbolic_left.cross_product(&symbolic_right),
            symbolic_left.x() * symbolic_right.y() - symbolic_left.y() * symbolic_right.x()
        );
    }
}
