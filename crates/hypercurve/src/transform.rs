//! Planar similarities preserve lines and circles and scale all distances by
//! one positive factor. Exact entries must already define a similarity. The
//! finite adapter accepts an explicit tolerance and projects the accepted
//! linear part before certifying the matrix used by geometric operations.

use hyperreal::{Real, RealSign};

use crate::region::LineArcRegion2;
use crate::{
    CircularArc2, Classification, Contour2, CurveContext, CurveError, CurveFamily2,
    CurveOperation2, CurveOutcome, CurveRegion2, CurveResult, CurveString2, ExactCurveError,
    ExactCurveResult, LineSeg2, Point2, Segment2,
};

/// Apply the first affine chart and then the second in row order
/// `[a,b,d,e,x,y]`. Translation enters only the constant column.
/// This identity also holds for singular matrices.
pub(crate) fn compose_affine(first: [Real; 6], [a2, b2, d2, e2, x2, y2]: [Real; 6]) -> [Real; 6] {
    let [a1, b1, d1, e1, x1, y1] = first;
    [
        &a2 * &a1 + &b2 * &d1,
        &a2 * &b1 + &b2 * &e1,
        &d2 * &a1 + &e2 * &d1,
        &d2 * &b1 + &e2 * &e1,
        &a2 * &x1 + &b2 * &y1 + x2,
        &d2 * &x1 + &e2 * &y1 + y2,
    ]
}

/// Invert an affine map in row order `[a, b, d, e, x, y]`, including its translation.
/// Return no inverse if division by the determinant fails.
pub(crate) fn inverse_affine([a, b, d, e, x, y]: [Real; 6]) -> Option<[Real; 6]> {
    let determinant = &a * &e - &b * &d;
    let inverse = |value: Real| (value / &determinant).ok();
    let (ia, ib, id, ie) = (inverse(e)?, inverse(-b)?, inverse(-d)?, inverse(a)?);
    let ix = -(&ia * &x + &ib * &y);
    let iy = -(&id * &x + &ie * &y);
    Some([ia, ib, id, ie, ix, iy])
}

/// A 2D affine transform whose linear part is a nonsingular similarity.
#[derive(Clone, Debug, PartialEq)]
pub struct Similarity2 {
    /// Coefficient of x in the output x coordinate.
    a: Real,
    /// Coefficient of y in the output x coordinate.
    b: Real,
    /// Coefficient of x in the output y coordinate.
    d: Real,
    /// Coefficient of y in the output y coordinate.
    e: Real,
    /// Translation added to the output x coordinate.
    xoff: Real,
    /// Translation added to the output y coordinate.
    yoff: Real,
    /// Common positive column length used to transport distances.
    scale: Real,
    /// Whether the certified determinant is negative.
    reverses_orientation: bool,
}

impl Similarity2 {
    /// Constructs a planar similarity from exact affine entries.
    ///
    /// The columns `(a, d)` and `(b, e)` must have equal squared lengths,
    /// zero dot product and nonzero determinant. Translation is unrestricted.
    /// All three signs use strict predicates even inside an approximate query.
    /// Any proved violation gives [`CurveError::InvalidSimilarityTransform`].
    /// With no contradiction, an undecided sign or interrupted work gives
    /// [`CurveError::UncertainSimilarityTransform`]. The determinant sign
    /// fixes orientation. Computing the positive scale can raise a scalar error.
    pub fn try_from_real_affine(
        a: Real,
        b: Real,
        d: Real,
        e: Real,
        xoff: Real,
        yoff: Real,
    ) -> CurveResult<Self> {
        let check_work = || match crate::policy::poll_work() {
            Classification::Decided(()) => Ok(()),
            Classification::Uncertain(reason) => {
                Err(CurveError::UncertainSimilarityTransform { reason })
            }
        };
        check_work()?;
        let first_len_squared = a.clone() * a.clone() + d.clone() * d.clone();
        let second_len_squared = b.clone() * b.clone() + e.clone() * e.clone();
        let policy = CurveContext::STRICT;
        let equal_scale =
            crate::classify::real_sign(&(&first_len_squared - &second_len_squared), &policy);
        let orthogonal =
            crate::classify::real_sign(&(a.clone() * b.clone() + d.clone() * e.clone()), &policy);
        let determinant = a.clone() * e.clone() - b.clone() * d.clone();
        let determinant_sign = crate::classify::real_sign(&determinant, &policy);

        check_work()?;
        use RealSign::{Negative, Positive, Zero};
        let reverses_orientation = match (equal_scale, orthogonal, determinant_sign) {
            (Some(Zero), Some(Zero), Some(sign @ (Negative | Positive))) => sign == Negative,
            (Some(Negative | Positive), _, _)
            | (_, Some(Negative | Positive), _)
            | (_, _, Some(Zero)) => return Err(CurveError::InvalidSimilarityTransform),
            _ => {
                return Err(CurveError::UncertainSimilarityTransform {
                    reason: crate::UncertaintyReason::RealSign,
                });
            }
        };

        let scale = first_len_squared.sqrt()?;
        check_work()?;
        Ok(Self {
            a,
            b,
            d,
            e,
            xoff,
            yoff,
            scale,
            reverses_orientation,
        })
    }

    /// Constructs a planar similarity from finite affine entries.
    ///
    /// The transform is:
    ///
    /// ```text
    /// x' = a*x + b*y + xoff
    /// y' = d*x + e*y + yoff
    /// ```
    ///
    /// Treat the finite entries and positive tolerance as exact binary
    /// rationals for admission. The absolute determinant must exceed the
    /// tolerance. The absolute column dot product and absolute difference
    /// in squared column lengths must each be at most the tolerance.
    /// Project onto the selected orientation component by taking binary64
    /// midpoints, then certify that matrix with the exact constructor.
    /// Work denial during that certification blocks publication even
    /// when the binary entries already form a similarity.
    pub fn try_from_f64_affine(
        a: f64,
        b: f64,
        d: f64,
        e: f64,
        xoff: f64,
        yoff: f64,
        tolerance: f64,
    ) -> CurveResult<Self> {
        if ![a, b, d, e, xoff, yoff, tolerance]
            .into_iter()
            .all(f64::is_finite)
            || tolerance <= 0.0
        {
            return Err(CurveError::InvalidSimilarityTransform);
        }

        // Matching signed columns prove orthogonality and equal lengths.
        // One correctly rounded square strictly above a representable limit
        // proves the exact sum of both squares exceeds that limit as well.
        let canonical = (a == e && b == -d) || (a == -e && b == d);
        let (a, b, d, e) = if canonical && (a * a > tolerance || d * d > tolerance) {
            (a, b, d, e)
        } else {
            use hyperreal::Rational;
            let [ax, bx, dx, ex, limit] = [a, b, d, e, tolerance]
                .map(|value| Rational::try_from(value).expect("validated finite entry"));
            let lower = -&limit;
            let within_tolerance = |value: &Rational| lower <= *value && *value <= limit;
            let determinant = Rational::signed_product_sum([true, false], [[&ax, &ex], [&bx, &dx]]);
            let squared_length_difference = Rational::signed_product_sum(
                [true, true, false, false],
                [[&ax, &ax], [&dx, &dx], [&bx, &bx], [&ex, &ex]],
            );
            let dot = Rational::signed_product_sum([true, true], [[&ax, &bx], [&dx, &ex]]);
            if within_tolerance(&determinant)
                || !within_tolerance(&squared_length_difference)
                || !within_tolerance(&dot)
            {
                return Err(CurveError::InvalidSimilarityTransform);
            }
            if determinant.is_positive() {
                let u = a.midpoint(e);
                let v = d.midpoint(-b);
                (u, -v, v, u)
            } else {
                let u = a.midpoint(-e);
                let v = b.midpoint(d);
                (u, v, v, -u)
            }
        };
        Self::try_from_real_affine(
            real_from_f64(a)?,
            real_from_f64(b)?,
            real_from_f64(d)?,
            real_from_f64(e)?,
            real_from_f64(xoff)?,
            real_from_f64(yoff)?,
        )
    }

    /// Returns true when the transform reverses orientation.
    pub const fn reverses_orientation(&self) -> bool {
        self.reverses_orientation
    }

    /// Returns the certified positive uniform scale of the linear part.
    ///
    /// The value is retained once when the transform is constructed so a
    /// batch transform of exact normal-offset carriers does not repeatedly
    /// build the same square root.
    pub const fn scale(&self) -> &Real {
        &self.scale
    }

    /// Applies the affine map to one homogeneous coordinate pair.
    pub(crate) fn transform_homogeneous_coordinates(
        &self,
        x: &Real,
        y: &Real,
        weight: &Real,
    ) -> (Real, Real) {
        (
            &self.a * x + &self.b * y + &self.xoff * weight,
            &self.d * x + &self.e * y + &self.yoff * weight,
        )
    }

    /// Applies only the similarity's linear part to one vector.
    pub(crate) fn transform_vector_coordinates(&self, x: &Real, y: &Real) -> (Real, Real) {
        (&self.a * x + &self.b * y, &self.d * x + &self.e * y)
    }

    /// Borrows the exact affine entries retained by this certified
    /// similarity. Exact carrier transforms use these entries without
    /// reconstructing or re-certifying the same matrix per endpoint.
    pub const fn affine_components(&self) -> (&Real, &Real, &Real, &Real, &Real, &Real) {
        (&self.a, &self.b, &self.d, &self.e, &self.xoff, &self.yoff)
    }

    /// Returns the exact similarity obtained by applying `self` and then
    /// `next`.
    ///
    /// Both operands already carry certified similarity invariants, so their
    /// affine composition needs no repeated orthogonality tests or square-root
    /// construction.  Collapsing retained transform chains before moving an
    /// algebraic coefficient frame also prevents expression growth from
    /// applying every affine layer independently.
    pub(crate) fn then(&self, next: &Self) -> Self {
        Self {
            a: &next.a * &self.a + &next.b * &self.d,
            b: &next.a * &self.b + &next.b * &self.e,
            d: &next.d * &self.a + &next.e * &self.d,
            e: &next.d * &self.b + &next.e * &self.e,
            xoff: &next.a * &self.xoff + &next.b * &self.yoff + &next.xoff,
            yoff: &next.d * &self.xoff + &next.e * &self.yoff + &next.yoff,
            scale: &self.scale * &next.scale,
            reverses_orientation: self.reverses_orientation ^ next.reverses_orientation,
        }
    }

    /// Inverts the certified nonsingular similarity. Its inverse linear part
    /// is the transpose divided by the squared scale; orientation is unchanged.
    pub(crate) fn inverse(&self) -> CurveResult<Self> {
        let reciprocal_squared = (Real::one() / (&self.a * &self.a + &self.d * &self.d))?;
        let a = &self.a * &reciprocal_squared;
        let b = &self.d * &reciprocal_squared;
        let d = &self.b * &reciprocal_squared;
        let e = &self.e * &reciprocal_squared;
        Ok(Self {
            xoff: -(&a * &self.xoff + &b * &self.yoff),
            yoff: -(&d * &self.xoff + &e * &self.yoff),
            a,
            b,
            d,
            e,
            scale: (Real::one() / &self.scale)?,
            reverses_orientation: self.reverses_orientation,
        })
    }

    /// Returns this similarity followed by an exact translation.
    ///
    /// Translation leaves the certified linear part, uniform scale, and
    /// orientation unchanged.  Retained algebraic points use this closure to
    /// absorb later tangent/normal displacements without nesting another
    /// transform carrier or re-certifying the same linear map.
    pub(crate) fn translated(&self, delta_x: &Real, delta_y: &Real) -> Self {
        Self {
            a: self.a.clone(),
            b: self.b.clone(),
            d: self.d.clone(),
            e: self.e.clone(),
            xoff: &self.xoff + delta_x,
            yoff: &self.yoff + delta_y,
            scale: self.scale.clone(),
            reverses_orientation: self.reverses_orientation,
        }
    }

    /// Evaluate the two Cartesian rows before choosing storage for their
    /// image. A rational point and rational row use one signed product
    /// sum. Symbolic rows preserve the original arithmetic. Bounds and
    /// line-parameter comparisons can use the results without a point owner.
    pub(crate) fn transform_point_coordinates(&self, x: &Real, y: &Real) -> [Real; 2] {
        let point_is_exact = x.exact_rational_ref().is_some() && y.exact_rational_ref().is_some();
        let one = Real::one();
        let transform_coordinate = |first: &Real, second: &Real, offset: &Real| {
            if point_is_exact
                && first.exact_rational_ref().is_some()
                && second.exact_rational_ref().is_some()
                && offset.exact_rational_ref().is_some()
            {
                return Real::exact_rational_signed_product_sum_known_exact(
                    [true; 3],
                    [[first, x], [second, y], [offset, &one]],
                );
            }
            (first * x) + (second * y) + offset.clone()
        };
        [
            transform_coordinate(&self.a, &self.b, &self.xoff),
            transform_coordinate(&self.d, &self.e, &self.yoff),
        ]
    }
}

impl Point2 {
    /// Apply both affine rows of a certified similarity to this point.
    /// Rational rows on rational input use a fused signed product sum.
    /// Other rows preserve the symbolic coordinates.
    ///
    /// A refused point owner returns [`CurveError::StorageUnavailable`].
    /// If the shared work scope stops, return [`CurveError::Blocked`]
    /// without publishing either coordinate.
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            Self::try_from(transform.transform_point_coordinates(self.x(), self.y()))
        })
    }
}

impl crate::CubicBezier2 {
    /// Transport the four ordered controls for a curve or its parallel
    /// source. Stop at the first failed point and discard the prefix.
    pub(crate) fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        Ok(Self::new(
            self.start().transform_similarity(transform)?,
            self.control1().transform_similarity(transform)?,
            self.control2().transform_similarity(transform)?,
            self.end().transform_similarity(transform)?,
        ))
    }
}

impl Segment2 {
    /// Applies a certified planar similarity transform while preserving segment type.
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        match self {
            Self::Line(line) => line.transform_similarity(transform).map(Self::Line),
            Self::Arc(arc) => arc.transform_similarity(transform).map(Self::Arc),
        }
    }
}

impl LineSeg2 {
    /// Map the segment and its retained support by the same similarity.
    /// Refusing any point or support owner returns [`CurveError::StorageUnavailable`].
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        self.map_points(|point| point.transform_similarity(transform))
    }
}

impl CircularArc2 {
    /// Applies a certified planar similarity transform.
    ///
    /// Similarities preserve circular arcs. Reflections reverse orientation, so
    /// the clockwise state and any signed bulge reverse together. Retained
    /// conic data follows the same transform. Refused storage for an
    /// endpoint, center or retained contact stops the entire image.
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        self.transform_between(
            transform,
            self.start().transform_similarity(transform)?,
            self.end().transform_similarity(transform)?,
        )
    }

    /// Transport the circular support and directed bulge with supplied transformed
    /// endpoints. A string can share its already transformed and verified joins.
    fn transform_between(
        &self,
        transform: &Similarity2,
        start: Point2,
        end: Point2,
    ) -> CurveResult<Self> {
        let reflected = transform.reverses_orientation();
        let clockwise = self.is_clockwise() ^ reflected;
        let bulge = self
            .bulge()
            .map(|value| if reflected { -value } else { value });
        if let Some(circle) = self.retained_circular_conic() {
            let circle = crate::storage::share(circle.transform_similarity(transform)?)?;
            let constructor = if self.endpoints_on_stored_circle_are_certified() {
                Self::new_with_certified_radius
            } else {
                Self::new_unchecked_with_radius
            };
            return Ok(constructor(
                start,
                end,
                circle.center.clone(),
                circle.radius_squared.clone(),
                clockwise,
                bulge,
            )?
            .with_retained_circular_conic(Some(circle)));
        }
        Self::try_from_center_with_bulge(
            start,
            end,
            self.center().transform_similarity(transform)?,
            clockwise,
            bulge,
        )
    }
}

impl CurveString2 {
    /// Verify the source junctions before sharing transformed endpoints.
    /// Empty, disconnected or undecidable strings retain their diagnostics.
    /// A refused endpoint, line support or segment buffer returns [`CurveError::StorageUnavailable`]
    /// before any transformed segment can be published.
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        let source_start = self.start().ok_or(CurveError::EmptyCurveString)?;
        crate::curve_string::validate_segment_connections(self.segments())?;
        let image = |point: &Point2| point.transform_similarity(transform);
        let transformed_start = image(source_start)?;
        let mut transformed_segment_start = transformed_start.clone();
        let mut segments =
            crate::storage::require_slots(crate::storage::workspace(self.segments().len()))?;
        for segment in self.segments() {
            let transformed_end = if segment.end() == source_start {
                transformed_start.clone()
            } else {
                image(segment.end())?
            };
            let transformed = match segment {
                Segment2::Line(line) => line
                    .map_points_between(transformed_segment_start, transformed_end.clone(), image)
                    .map(Segment2::Line)?,
                Segment2::Arc(arc) => arc
                    .transform_between(
                        transform,
                        transformed_segment_start,
                        transformed_end.clone(),
                    )
                    .map(Segment2::Arc)?,
            };
            transformed_segment_start = transformed_end;
            segments.push(transformed);
        }
        Self::try_new(segments)
    }
}

impl Contour2 {
    /// Transform the connected string and recheck closure with its original fill rule.
    /// A refused segment buffer returns [`CurveError::StorageUnavailable`].
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        let curve = self.curve_string().transform_similarity(transform)?;
        Self::try_new_with_fill_rule(curve.into_segments(), self.fill_rule())
    }
}

impl LineArcRegion2 {
    /// Preserve material and hole roles under a common similarity, even on reflection.
    /// A refused contour or segment buffer discards the entire image and
    /// returns [`CurveError::StorageUnavailable`].
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        let transform_contours = |contours: &[Contour2]| {
            crate::storage::require_slots(crate::storage::collect_exact(
                contours
                    .iter()
                    .map(|contour| contour.transform_similarity(transform)),
            )?)
        };
        let material = transform_contours(self.material_contours())?;
        let holes = transform_contours(self.hole_contours())?;
        Ok(Self::new(material, holes))
    }
}

impl CurveRegion2 {
    /// Applies a certified planar similarity to every retained exact carrier.
    ///
    /// This is the region-level counterpart to [`CurveString2::transform_similarity`].
    /// Native line/arc regions with no algebraic fragments transform their
    /// contours and re-enter region admission. Refused storage for the
    /// native view or its image blocks the operation. Other carriers use their
    /// retained affine definitions, preserving selected endpoints and roles.
    /// If the source boundary depends on approximate normalization, strict
    /// transformation can return a predicate blocker. An authorized approximate
    /// transform retains that dependency on the returned region, including when
    /// its native contours are empty. Later queries observe it after the source
    /// region has been dropped.
    pub fn transform_similarity(&self, transform: &Similarity2) -> crate::ExactCurveResult<Self> {
        self.transform_similarity_with_policy(transform, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::transform_similarity`] under an explicit predicate policy.
    pub(crate) fn transform_similarity_with_policy(
        &self,
        transform: &Similarity2,
        policy: &crate::CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            self.transform_similarity_raw(transform, attempt)
        })
    }

    /// Run one region transform attempt under the supplied policy, retaining
    /// its consumed topology evidence when rebuilding a native result.
    fn transform_similarity_raw(
        &self,
        transform: &Similarity2,
        policy: &crate::CurveContext,
    ) -> ExactCurveResult<Self> {
        let operation = CurveOperation2::Transformation;
        let invalid = |cause| ExactCurveError::invalid(operation, CurveFamily2::Line, cause);
        // Transport algebraic fragments directly to preserve their fields.
        // A geometric decline permits affine transport. A resource refusal stops here.
        if !self.has_algebraic_fragments()
            && let Some(native) = ExactCurveError::decided(
                operation,
                crate::policy::optional_predicate(
                    self.native_line_arc_region(policy).map_err(invalid)?,
                ),
            )?
        {
            let (material, holes) = native
                .transform_similarity(transform)
                .map_err(invalid)?
                .into_contours();
            return Self::try_from_native_contours_raw(material, holes, policy)
                .and_then(|region| {
                    region
                        .with_consumed_topology_policy(policy)
                        .map_err(|cause| {
                            ExactCurveError::invalid_unattributed(
                                CurveOperation2::Transformation,
                                cause,
                            )
                        })
                })
                .map_err(|error| error.with_operation(CurveOperation2::Transformation));
        }
        self.transform_affine_raw(
            &transform.a,
            &transform.b,
            &transform.d,
            &transform.e,
            &transform.xoff,
            &transform.yoff,
            policy,
        )
    }
}

/// Import a finite binary64 coefficient as its exact scalar value.
fn real_from_f64(value: f64) -> CurveResult<Real> {
    if !value.is_finite() {
        return Err(CurveError::InvalidSimilarityTransform);
    }
    Ok(Real::try_from(value)?)
}

#[cfg(test)]
mod tests {
    //! Check matrix admission, exact transport and the order of composition.
    use super::Similarity2;
    use crate::Point2;
    use hyperreal::Real;

    /// Adding one to a translation of 2⁶⁰ must retain the unit displacement.
    #[test]
    fn exact_similarity_preserves_translation_beyond_f64_resolution() {
        let base = Real::from(1_i64 << 60);
        let transform = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            base.clone(),
            Real::zero(),
        )
        .unwrap();

        let transformed = Point2::new(Real::one(), Real::zero())
            .transform_similarity(&transform)
            .unwrap();

        assert_eq!(transformed.x(), &(base + Real::one()));
    }

    /// Independent axis scales of two and one violate the column-length condition.
    #[test]
    fn exact_similarity_rejects_anisotropic_scale() {
        assert!(
            Similarity2::try_from_real_affine(
                Real::from(2_u8),
                Real::zero(),
                Real::zero(),
                Real::one(),
                Real::zero(),
                Real::zero(),
            )
            .is_err()
        );
    }

    /// The sine addition identity gives a mathematical zero outside
    /// the current strict sign proof. A shear by it is the identity.
    /// An independent contradiction must still disprove a similarity.
    #[test]
    fn similarity_separates_unknown_signs_from_contradictions() {
        use crate::{CurveError, PredicatePolicy, UncertaintyReason, evaluate_under};

        let z = crate::test_support::terminally_unresolved_zero();
        let r = Real::from;
        let build = |a, b, d, e| Similarity2::try_from_real_affine(a, b, d, e, r(0), r(0));
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let refusal = CurveError::UncertainSimilarityTransform {
                reason: UncertaintyReason::RealSign,
            };
            let result = evaluate_under(policy, || build(r(1), z.clone(), r(0), r(1)));
            assert_eq!(result.certified().unwrap(), Err(refusal.clone()));
            // Equal lengths and orthogonality alone cannot prove that
            // a common symbolic scale is nonzero.
            assert_eq!(build(z.clone(), r(0), r(0), z.clone()), Err(refusal));
            for invalid in [
                build(r(2), z.clone(), r(0), r(1)),
                build(r(1), r(1), z.clone(), r(1)),
                build(r(1), z.clone(), r(0), r(0)),
            ] {
                assert_eq!(invalid, Err(CurveError::InvalidSimilarityTransform));
            }
        }
    }

    /// Even a rational reflection cannot publish a map after work denial.
    /// A fresh attempt retains the correct determinant sign and scale.
    #[test]
    fn similarity_respects_work_denial_and_retries() {
        use crate::{CurveError, UncertaintyReason};
        let reflect = || {
            Similarity2::try_from_real_affine(
                0.into(),
                2.into(),
                2.into(),
                0.into(),
                3.into(),
                4.into(),
            )
        };
        let finite = || Similarity2::try_from_f64_affine(0., 2., 2., 0., 3., 4., 1e-9);
        crate::test_support::after_denial(|| {
            for result in [reflect(), finite()] {
                assert_eq!(
                    result,
                    Err(CurveError::UncertainSimilarityTransform {
                        reason: UncertaintyReason::BudgetExhausted,
                    })
                );
            }
        });
        let map = reflect().unwrap();
        assert_eq!(finite().unwrap(), map);
        assert!(map.reverses_orientation());
        assert_eq!(map.scale(), &Real::from(2));
        assert_eq!(
            Point2::from_values(1, 2)
                .transform_similarity(&map)
                .unwrap(),
            Point2::from_values(7, 6)
        );
    }

    /// Refusal while caching the affine image of retained lines is terminal.
    /// The next attempt may publish both boundary loops.
    #[test]
    fn similarity_retries_affine_line_cache() {
        use crate::{Contour2, CurveOperation2, ExactCurveError, UncertaintyReason};
        let region = crate::test_support::perforated_triangle();
        let map = Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            3.into(),
            4.into(),
        )
        .unwrap();
        let result = crate::storage::refuse_workspace_for::<Contour2, _>(2, || {
            region.transform_similarity(&map)
        });
        assert!(
            matches!(&result, Err(ExactCurveError::Blocked(b))
            if b.operation() == CurveOperation2::Transformation
                && b.reason() == UncertaintyReason::StorageUnavailable),
            "{:?}",
            result.as_ref().map(|r| r.len())
        );
        let image = region.transform_similarity(&map).unwrap();
        assert_eq!(image.len(), 2);
    }

    /// A refused segment, material or hole row must discard the whole image.
    /// A fresh reflection still transports the original material and hole.
    #[test]
    fn similarity_retries_after_native_storage_refusal() {
        use crate::{
            Classification, Contour2, CurveContext, CurveError, CurveOperation2, ExactCurveError,
            RegionPointLocation, Segment2, UncertaintyReason,
            storage::{interrupt_workspace_for, refuse_workspace_for},
        };
        let map = Similarity2::try_from_real_affine(
            0.into(),
            1.into(),
            1.into(),
            0.into(),
            3.into(),
            4.into(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let region = crate::test_support::perforated_triangle();
            let Classification::Decided(native) = region.native_line_arc_region(&policy).unwrap()
            else {
                panic!("the two triangles have a line-only view");
            };
            assert_eq!(native.material_contours().len(), 1);
            assert_eq!(native.hole_contours().len(), 1);
            let contour = &native.material_contours()[0];
            for skip in 0..3 {
                assert_eq!(
                    Point2::refuse_storage(skip, || contour.transform_similarity(&map)),
                    Err(CurveError::StorageUnavailable)
                );
            }
            assert_eq!(
                refuse_workspace_for::<Segment2, _>(3, || contour.transform_similarity(&map)),
                Err(CurveError::StorageUnavailable)
            );
            for skip in 0..=1 {
                assert_eq!(
                    interrupt_workspace_for::<Contour2, _>(1, skip, None, || native
                        .transform_similarity(&map)),
                    Err(CurveError::StorageUnavailable)
                );
                let failure = interrupt_workspace_for::<Contour2, _>(1, skip, None, || {
                    region.transform_similarity_with_policy(&map, &policy)
                })
                .unwrap_err();
                assert!(matches!(failure, ExactCurveError::Blocked(b)
                    if b.operation() == CurveOperation2::Transformation
                        && b.reason() == UncertaintyReason::StorageUnavailable));
            }
            let image = region
                .transform_similarity_with_policy(&map, &policy)
                .unwrap()
                .into_value();
            for (x, y, expected) in [
                (4, 9, RegionPointLocation::Inside),
                (4, 5, RegionPointLocation::Boundary),
                (3, 4, RegionPointLocation::Boundary),
            ] {
                assert_eq!(
                    image
                        .classify_point(&Point2::from_values(x, y).into())
                        .unwrap(),
                    expected
                );
            }
            let interior = (Real::from(3) / Real::from(2)).unwrap();
            let hole = Point2::new(&interior + Real::from(3), interior + Real::from(4));
            assert_eq!(
                image.classify_point(&hole.into()).unwrap(),
                RegionPointLocation::Outside
            );
        }
    }

    /// Compare rational and radical point images with the two defining affine rows.
    #[test]
    fn point_transform_fuses_exact_affine_sums_and_preserves_symbolic_expression() {
        let exact = Similarity2::try_from_real_affine(
            Real::from(3),
            Real::from(-4),
            Real::from(4),
            Real::from(3),
            Real::from(11),
            Real::from(-13),
        )
        .unwrap();
        let exact_point = Point2::from_values(5, -7);
        let transformed = exact_point.transform_similarity(&exact).unwrap();
        assert_eq!(
            transformed.x(),
            &(&exact.a * exact_point.x() + &exact.b * exact_point.y() + exact.xoff.clone())
        );
        assert_eq!(
            transformed.y(),
            &(&exact.d * exact_point.x() + &exact.e * exact_point.y() + exact.yoff.clone())
        );

        let symbolic_point =
            Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
        let transformed = symbolic_point.transform_similarity(&exact).unwrap();
        assert_eq!(
            transformed.x(),
            &(&exact.a * symbolic_point.x() + &exact.b * symbolic_point.y() + exact.xoff.clone())
        );
        assert_eq!(
            transformed.y(),
            &(&exact.d * symbolic_point.x() + &exact.e * symbolic_point.y() + exact.yoff.clone())
        );
    }

    /// Check exact similarity identities on the projected slightly perturbed matrix.
    #[test]
    fn finite_similarity_constructor_canonicalizes_the_accepted_linear_part() {
        let transform =
            Similarity2::try_from_f64_affine(1.0, 1.0e-12, 0.0, 1.0 + 5.0e-13, 7.0, -11.0, 1.0e-9)
                .unwrap();

        assert_eq!(transform.d, -transform.b.clone());
        assert_eq!(transform.e, transform.a);
        assert_eq!(
            transform.scale() * transform.scale(),
            &transform.a * &transform.a + &transform.d * &transform.d
        );
    }

    /// Overflowed binary64 squared lengths must still distinguish uniform scale
    /// from anisotropy and shear. Both signs of the largest finite scale have
    /// exact, representable projected coefficients.
    #[test]
    fn finite_similarity_checks_large_coefficients_before_projection() {
        let m = f64::MAX;
        let map = |a, b, d, e| Similarity2::try_from_f64_affine(a, b, d, e, 0.0, 0.0, 1.0e-9);
        let large = 1.0e200;
        let eps = f64::EPSILON;
        // (1 + eps)² − 1 exceeds 2 eps by eps², lost by binary64 multiplication.
        assert!(
            Similarity2::try_from_f64_affine(1.0 + eps, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0 * eps)
                .is_err()
        );
        assert!(matches!(
            map(large, 0.0, 0.0, 2.0 * large),
            Err(crate::CurveError::InvalidSimilarityTransform)
        ));
        assert!(matches!(
            map(large, large, large, large),
            Err(crate::CurveError::InvalidSimilarityTransform)
        ));
        for last in [m, -m] {
            let transform = map(m, 0.0, 0.0, last).unwrap();
            assert_eq!(transform.scale(), &Real::try_from(m).unwrap());
            assert_eq!(transform.reverses_orientation(), last.is_sign_negative());
            assert_eq!(
                Point2::from_values(0, 1)
                    .transform_similarity(&transform)
                    .unwrap(),
                Point2::new(Real::zero(), Real::try_from(last).unwrap())
            );
        }
    }

    /// Use integer arithmetic as an independent oracle for all two-by-two
    /// matrices with entries from −2 to 2. Include equality at each tolerance
    /// boundary and check the orientation of every admitted projection.
    #[test]
    fn finite_similarity_tolerances_match_integer_gram_conditions() {
        for a in -2_i32..=2 {
            for b in -2_i32..=2 {
                for d in -2_i32..=2 {
                    for e in -2_i32..=2 {
                        let det = a * e - b * d;
                        let length_difference = a * a + d * d - b * b - e * e;
                        let dot = a * b + d * e;
                        for limit in [1, 2, 3] {
                            let accepted = det.abs() > limit
                                && length_difference.abs() <= limit
                                && dot.abs() <= limit;
                            let projected = Similarity2::try_from_f64_affine(
                                a.into(),
                                b.into(),
                                d.into(),
                                e.into(),
                                0.0,
                                0.0,
                                limit.into(),
                            );
                            assert_eq!(
                                projected.map(|map| map.reverses_orientation()),
                                if accepted {
                                    Ok(det < 0)
                                } else {
                                    Err(crate::CurveError::InvalidSimilarityTransform)
                                },
                                "matrix [{a}, {b}; {d}, {e}] at tolerance {limit}"
                            );
                        }
                    }
                }
            }
        }
    }

    /// Compose a scaled rotation and a reflection and check point, scale and orientation.
    #[test]
    fn exact_similarity_composition_matches_sequential_application() {
        let first = Similarity2::try_from_real_affine(
            Real::zero(),
            Real::from(-2_i8),
            Real::from(2_i8),
            Real::zero(),
            Real::from(5_i8),
            Real::from(-7_i8),
        )
        .unwrap();
        let second = Similarity2::try_from_real_affine(
            Real::from(-3_i8),
            Real::zero(),
            Real::zero(),
            Real::from(3_i8),
            Real::from(11_i8),
            Real::from(-13_i8),
        )
        .unwrap();
        let combined = first.then(&second);
        let point = Point2::from_values(17, -19);

        assert_eq!(
            point.transform_similarity(&combined).unwrap(),
            point
                .transform_similarity(&first)
                .unwrap()
                .transform_similarity(&second)
                .unwrap()
        );
        assert_eq!(combined.scale(), &(&Real::from(2_i8) * Real::from(3_i8)));
        assert!(combined.reverses_orientation());
    }

    /// Swap and double the axes, then translate by (3,4). The positive
    /// quarter turn becomes clockwise and its squared radius becomes four.
    /// Both ends and either representation of the center need new storage.
    #[test]
    fn similarity_arc_storage_retry() {
        use crate::{CircularArc2, CurveError, rational_bezier::RationalQuadraticCircle2};
        let p = Point2::from_values;
        let reflect = Similarity2::try_from_real_affine(
            0.into(),
            2.into(),
            2.into(),
            0.into(),
            3.into(),
            4.into(),
        )
        .unwrap();
        let source = || CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
        let support = RationalQuadraticCircle2::without_contacts(p(0, 0), Real::one()).unwrap();
        for arc in [
            source(),
            source().with_retained_circular_conic(Some(support)),
        ] {
            let query = || arc.transform_similarity(&reflect);
            for skip in 0..3 {
                assert_eq!(
                    Point2::refuse_storage(skip, query),
                    Err(CurveError::StorageUnavailable)
                );
            }
            let image = query().unwrap();
            assert_eq!(image.start(), &p(3, 6));
            assert_eq!(image.end(), &p(5, 4));
            assert_eq!(image.center(), &p(3, 4));
            assert_eq!(image.radius_squared(), Real::from(4));
            assert!(image.is_clockwise());
            assert_eq!(
                image.retained_circular_conic().is_some(),
                arc.retained_circular_conic().is_some()
            );
        }
    }

    /// Under (x,y) ↦ (3−2y,4+2x), the same control must retain
    /// its image whether transformed alone or in either control net.
    /// Refusal at any position discards the earlier transformed points.
    #[test]
    fn similarity_control_storage_retry() {
        use crate::{CubicBezier2, CurveError, RationalQuadraticBezier2, UncertaintyReason};
        let p = Point2::from_values;
        let map = Similarity2::try_from_real_affine(
            0.into(),
            (-2).into(),
            2.into(),
            0.into(),
            3.into(),
            4.into(),
        )
        .unwrap();
        let point = p(1, 2);
        let image = || point.transform_similarity(&map);
        crate::test_support::after_denial(|| {
            assert_eq!(
                image(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            )
        });
        assert_eq!(
            Point2::refuse_storage(0, image),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(image().unwrap(), p(-1, 6));
        let cubic = CubicBezier2::new(p(0, 0), point.clone(), p(2, 2), p(4, 0));
        let net = || cubic.transform_similarity(&map);
        for skip in 0..4 {
            assert_eq!(
                Point2::refuse_storage(skip, net),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert_eq!(
            net().unwrap(),
            CubicBezier2::new(p(3, 4), p(-1, 6), p(-1, 8), p(3, 12))
        );
        let conic = |a, b, c| {
            RationalQuadraticBezier2::try_new(a, b, c, Real::one(), Real::from(2), Real::one())
                .unwrap()
        };
        let source = conic(p(0, 0), point, p(4, 0));
        let rational = || source.transform_similarity_with_retained_provenance(&map);
        for skip in 0..3 {
            assert_eq!(
                Point2::refuse_storage(skip, rational),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert_eq!(rational().unwrap(), conic(p(3, 4), p(-1, 6), p(3, 12)));
    }
}
