//! Exact curve points independent of their construction history.

use crate::classify::is_zero;
use crate::{
    Aabb2, Axis2, Classification, CurveContext, CurveOutcome, CurveResult, Point2,
    RationalBezierAlgebraicPointImage2, UncertaintyReason,
};
use hypersolve::AlgebraicRootRepresentation;

mod affine;
mod definition;
mod rational;
mod rational_image;
/// Affine scalar query bound to one retained planar point.
pub use affine::CurvePointAffineForm2;
/// Reconstructible source definition for a supported exact point.
pub use definition::CurvePointDefinition2;
/// Quotient of polynomial queries over the same point, with its original denominator guard.
pub use rational::CurvePointRationalForm2;
/// Retained planar map sharing one source across its coordinate queries.
pub(crate) use rational_image::RationalPointImage2;

/// An exact affine point with shared scalar or selected geometric evidence.
///
/// A point need not have independent `Real` coordinates. Predicates reuse its
/// retained supports, selected roots, and correlations directly.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvePoint2(
    /// Exact coordinates or retained evidence consumed by point predicates.
    pub(crate) CurvePointData2,
);

/// Lazy endpoint projection sharing its carrier definition. The carrier owns
/// no reverse reference, so cached points cannot create allocation cycles.
#[derive(Debug)]
pub(crate) struct CurveEndpoint2 {
    /// Directed boundary piece whose parameter chart selects the endpoint.
    pub(crate) fragment: std::sync::Arc<crate::BezierSplitFragment2>,
    /// Select the traversal start when true and the traversal end otherwise.
    pub(crate) start: bool,
    /// First endpoint successfully projected under the strict counterpart policy.
    resolved: std::sync::OnceLock<CurvePoint2>,
}

impl PartialEq for CurveEndpoint2 {
    /// Compare the selector and fragment definition independently of the projection cache.
    fn eq(&self, other: &Self) -> bool {
        self.start == other.start
            && (std::sync::Arc::ptr_eq(&self.fragment, &other.fragment)
                || self.fragment == other.fragment)
    }
}

impl CurveEndpoint2 {
    /// Reuse a strictly resolved point or attempt strict projection first. A more
    /// permissive caller can retry an unsuccessful projection under its own policy.
    pub(crate) fn resolve(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurvePoint2>>> {
        if let Some(point) = self.resolved.get() {
            return Ok(Classification::Decided(Some(point.clone())));
        }
        let strict = policy.strict_counterpart();
        let result = crate::bezier_region::curve_fragment_endpoint_point(
            &self.fragment,
            self.start,
            &strict,
        );
        if let Ok(Classification::Decided(Some(point))) = &result {
            let _ = self.resolved.set(point.clone());
            return result;
        }
        if *policy == strict {
            return result;
        }
        crate::bezier_region::curve_fragment_endpoint_point(&self.fragment, self.start, policy)
    }

    /// Refine the resolved endpoint enclosure. If projection supplies no point,
    /// use the containing fragment's conservative query bounds.
    pub(crate) fn bounds(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        if let Ok(Classification::Decided(Some(point))) = self.resolve(policy) {
            return crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                &point,
                refinement_steps,
                policy,
            );
        }
        crate::bezier_region::retained_fragment_query_bounds(&self.fragment, policy)
    }
}

impl CurvePoint2 {
    /// Share a fragment and select its traversal endpoint without projecting coordinates.
    pub(crate) fn from_endpoint(
        fragment: std::sync::Arc<crate::BezierSplitFragment2>,
        start: bool,
    ) -> Self {
        Self(CurvePointData2::Endpoint(std::sync::Arc::new(
            CurveEndpoint2 {
                fragment,
                start,
                resolved: std::sync::OnceLock::new(),
            },
        )))
    }

    /// Returns stored `Real` coordinates when they are available.
    ///
    /// This view does not reconstruct selected coordinate images. Absence of
    /// this view does not limit the exact meaning of the point.
    pub const fn coordinates(&self) -> Option<&Point2> {
        match &self.0 {
            CurvePointData2::Exact(point) => Some(point),
            _ => None,
        }
    }

    /// Check the construction evidence used even by identity and constant
    /// queries. Follow transforms and displacements to the original point,
    /// consuming each construction policy before checking a rational image's denominator.
    pub(crate) fn validate_image(&self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        let mut point = self;
        loop {
            match &point.0 {
                CurvePointData2::Similarity(image) => {
                    decided!(image.consume_policy(policy), Ok);
                    point = image.source();
                }
                CurvePointData2::AlgebraicChordPair(pair) => return Ok(pair.consume_policy(policy)),
                CurvePointData2::AlgebraicChordParallel(displaced) => {
                    decided!(displaced.consume_policy(policy), Ok);
                    point = displaced.source_endpoint();
                }
                CurvePointData2::RationalImage(image) => return image.validate(policy),
                _ => return Ok(Classification::Decided(())),
            }
        }
    }

    /// Compares the geometric positions while retaining all selected evidence.
    ///
    /// Structural `PartialEq` is a positive identity check. This query also
    /// compares points created by independent constructions and reports any
    /// predicate that the requested policy cannot certify.
    pub fn coincides_with(&self, other: &Self) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            self.coincides_with_with_policy(other, &crate::policy::principal_context())
                .into_value(),
        )
    }

    /// [`Self::coincides_with`] under an explicit predicate policy.
    pub(crate) fn coincides_with_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveOutcome<Classification<bool>> {
        crate::policy::resolve_certified_value(policy, |attempt| self.same_point(other, attempt))
    }

    /// Compares one coordinate using retained exact evidence.
    pub fn compare_coordinate(
        &self,
        other: &Self,
        axis: Axis2,
    ) -> crate::ExactCurveResult<std::cmp::Ordering> {
        self.compare_coordinate_with_policy(other, axis, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Classification,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::compare_coordinate`] under an explicit predicate policy.
    pub(crate) fn compare_coordinate_with_policy(
        &self,
        other: &Self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<std::cmp::Ordering>>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            crate::bezier_offset::algebraic_chord_point_coordinate_order(self, other, axis, attempt)
        })
    }

    /// Returns a conservative exact enclosure of this point.
    ///
    /// A selected point may produce a nonzero box. The box encloses the exact
    /// point and does not replace its retained scalar or geometric evidence.
    pub fn bounds(&self) -> crate::ExactCurveResult<Aabb2> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Evaluation,
            self.bounds_with_policy(&crate::policy::principal_context())
                .into_value(),
        )
    }

    /// [`Self::bounds`] under an explicit predicate policy.
    pub(crate) fn bounds_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveOutcome<Classification<Aabb2>> {
        crate::policy::resolve_certified_value(policy, |attempt| {
            crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(self, 0, attempt)
        })
    }
}

/// Wrap native point evidence in its matching carrier while preserving the construction.
macro_rules! point_from_evidence {
    ($($source:ty => $variant:ident),* $(,)?) => {
        $(impl From<$source> for CurvePoint2 {
            /// Move the retained evidence into its point carrier without evaluating it.
            fn from(point: $source) -> Self {
                Self(CurvePointData2::$variant(point))
            }
        })*
    };
}

point_from_evidence! {
    Point2 => Exact,
    RationalBezierAlgebraicPointImage2 => Algebraic,
    crate::BezierAlgebraicChordPairPoint2 => AlgebraicChordPair,
    crate::BezierAlgebraicCuspChordPoint2 => AlgebraicCuspChord,
    crate::BezierAlgebraicCuspChordDerivedPoint2 => AlgebraicCuspChordDerived,
    crate::BezierAlgebraicChordParallelPoint2 => AlgebraicChordParallel,
    crate::BezierAnalyticParallelPoint2 => AnalyticParallel,
    crate::BezierSimilarityPoint2 => Similarity,
}

/// Exact affine point evidence retained for a curve contact.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CurvePointData2 {
    /// The contact point is represented directly by [`Real`](crate::Real) coordinates.
    Exact(
        /// Authored scalar coordinates or coordinates constructed directly in the real scalar layer.
        Point2,
    ),
    /// A point on a selected polynomial fiber, a root over selected
    /// coefficients, or a pair of rational queries in a common field.
    Polynomial(
        /// Shares the defining relations and any rational map ancestry.
        std::sync::Arc<crate::polynomial_point::PolynomialPoint2>,
    ),
    /// A shared rational map of an exact point, retaining its original poles.
    RationalImage(
        /// Shared source, coordinate numerators and original denominator.
        std::sync::Arc<RationalPointImage2>,
    ),
    /// The contact point is retained as exact algebraic point evidence.
    ///
    /// A retained rational-expression status may defer coordinate images
    /// while preserving the exact source curve and parameter.
    Algebraic(
        /// Selected parameter and its retained coordinate images or rational expressions.
        RationalBezierAlgebraicPointImage2,
    ),
    /// A unique nonparallel intersection of two retained algebraic chords.
    ///
    /// The construction retains all four endpoints. Predicates may refine their
    /// enclosures or join their fields when the supporting lines require it.
    AlgebraicChordPair(
        /// Nonparallel supports and the retained crossing evidence.
        crate::BezierAlgebraicChordPairPoint2,
    ),
    /// A selected algebraic-circle contact with a certified axis-aligned
    /// retained chord.  Both selected fields and the square-root branch remain
    /// exact until a terminal predicate policy permits approximation.
    AlgebraicCuspChord(
        /// Shared selected-circle parameter and chord contact evidence.
        crate::BezierAlgebraicCuspChordPoint2,
    ),
    /// An exact affine derivative of a retained selected-circle/axis-chord
    /// contact, such as one endpoint of an axis-aligned parallel.
    AlgebraicCuspChordDerived(
        /// Retained construction based on the selected contact.
        crate::BezierAlgebraicCuspChordDerivedPoint2,
    ),
    /// One endpoint displaced along an exact unit normal or tangent of a
    /// retained algebraic chord whose normalized direction spans selected
    /// endpoint fields.
    AlgebraicChordParallel(
        /// Directed chord, displacement, translation and selected origin.
        crate::BezierAlgebraicChordParallelPoint2,
    ),
    /// One exact point on an analytic Bezier parallel at a retained source
    /// parameter. The normalized direction is evaluated only by predicates.
    AnalyticParallel(
        /// Source span, parameter and signed parallel construction.
        crate::BezierAnalyticParallelPoint2,
    ),
    /// One exact retained point transported by a certified planar similarity.
    ///
    /// The source evidence remains correlated and is evaluated lazily rather
    /// than flattened into independently reconstructed coordinates.
    Similarity(
        /// Exact similarity and its retained source point.
        crate::BezierSimilarityPoint2,
    ),
    /// A curve endpoint whose selected chart remains the point authority.
    Endpoint(
        /// Shared fragment, traversal selector and cached strict projection.
        std::sync::Arc<CurveEndpoint2>,
    ),
}

impl CurvePoint2 {
    /// Returns the retained point after removing structurally zero chord
    /// displacements, each of which is exactly its origin.
    pub(crate) fn zero_displacement_origin(&self) -> &Self {
        let mut point = self;
        while let Self(CurvePointData2::AlgebraicChordParallel(parallel)) = point
            && let Some(origin) = parallel.zero_displacement_origin()
        {
            point = origin;
        }
        point
    }

    /// [`Self::shares_storage`] after [`Self::zero_displacement_origin`]: a
    /// proof of exact equality from retained construction, never a
    /// coordinate comparison.
    pub(crate) fn shares_storage_through_zero_displacement(&self, other: &Self) -> bool {
        self.shares_storage(other)
            || self
                .zero_displacement_origin()
                .shares_storage(other.zero_displacement_origin())
    }

    /// Recognize shared point evidence. Similarity images can also compare
    /// their maps and recurse into the underlying source. A negative answer
    /// leaves geometric equality open.
    pub(crate) fn shares_storage(&self, other: &Self) -> bool {
        match (self, other) {
            (Self(CurvePointData2::Endpoint(first)), Self(CurvePointData2::Endpoint(second))) => {
                std::sync::Arc::ptr_eq(first, second)
                    || (first.start == second.start
                        && std::sync::Arc::ptr_eq(&first.fragment, &second.fragment))
            }
            (Self(CurvePointData2::Exact(first)), Self(CurvePointData2::Exact(second))) => {
                first.shares_storage(second)
            }
            (Self(CurvePointData2::Algebraic(first)), Self(CurvePointData2::Algebraic(second))) => {
                first.shares_storage(second)
            }
            (
                Self(CurvePointData2::Polynomial(first)),
                Self(CurvePointData2::Polynomial(second)),
            ) => std::sync::Arc::ptr_eq(first, second),
            (
                Self(CurvePointData2::RationalImage(first)),
                Self(CurvePointData2::RationalImage(second)),
            ) => std::sync::Arc::ptr_eq(first, second),
            (
                Self(CurvePointData2::AlgebraicChordPair(_)),
                Self(CurvePointData2::AlgebraicChordPair(_)),
            ) => false,
            (
                Self(CurvePointData2::AlgebraicCuspChord(first)),
                Self(CurvePointData2::AlgebraicCuspChord(second)),
            ) => first.shares_storage(second),
            (
                Self(CurvePointData2::AlgebraicCuspChordDerived(first)),
                Self(CurvePointData2::AlgebraicCuspChordDerived(second)),
            ) => first.shares_storage(second),
            (
                Self(CurvePointData2::AlgebraicChordParallel(first)),
                Self(CurvePointData2::AlgebraicChordParallel(second)),
            ) => first.shares_storage(second),
            (
                Self(CurvePointData2::AnalyticParallel(first)),
                Self(CurvePointData2::AnalyticParallel(second)),
            ) => first.shares_storage(second),
            (
                Self(CurvePointData2::Similarity(first)),
                Self(CurvePointData2::Similarity(second)),
            ) => first.shares_storage(second),
            _ => false,
        }
    }

    /// Returns the retained algebraic image, when present.
    pub(crate) const fn as_algebraic(&self) -> Option<&RationalBezierAlgebraicPointImage2> {
        match &self.0 {
            CurvePointData2::Algebraic(point) => Some(point),
            _ => None,
        }
    }

    /// Returns retained correlated cusp/chord point evidence, when present.
    pub(crate) const fn as_algebraic_cusp_chord(
        &self,
    ) -> Option<&crate::BezierAlgebraicCuspChordPoint2> {
        match &self.0 {
            CurvePointData2::AlgebraicCuspChord(point) => Some(point),
            _ => None,
        }
    }

    /// Compare both cardinal projections. Either strict inequality separates the
    /// points, both equalities identify them, and remaining cases decline.
    pub(crate) fn same_point_by_coordinate_evidence(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let orders = [Axis2::X, Axis2::Y].map(|axis| {
            crate::bezier_offset::algebraic_chord_point_coordinate_order(self, other, axis, policy)
        });
        if orders.iter().any(|order| {
            matches!(
                order,
                Ok(Classification::Decided(
                    std::cmp::Ordering::Less | std::cmp::Ordering::Greater
                ))
            )
        }) {
            Classification::Decided(false)
        } else if orders.iter().all(|order| {
            matches!(
                order,
                Ok(Classification::Decided(std::cmp::Ordering::Equal))
            )
        }) {
            Classification::Decided(true)
        } else {
            Classification::Uncertain(UncertaintyReason::Predicate)
        }
    }

    /// Compares two retained affine points without materializing an algebraic
    /// coordinate or sampling either isolating interval.
    ///
    /// Exact points use the canonical [`Point2`] predicate. Algebraic images
    /// first reuse shared parametric provenance and disjoint source bounds,
    /// then compare represented coordinate roots. Correlated chord contacts
    /// retain their defining supports and refine enclosures without composing
    /// endpoint fields. Any predicate that remains unproved stays explicit
    /// under `policy`.
    pub(crate) fn same_point(&self, other: &Self, policy: &CurveContext) -> Classification<bool> {
        for point in [self, other] {
            match point.validate_image(policy) {
                Ok(Classification::Decided(())) => {}
                Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
                Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
            }
        }
        // Separate projections of one retained contact can allocate distinct
        // point handles while sharing the same source and exact transform.
        // Consume that positive identity before reconstructing either field.
        if self.shares_storage_through_zero_displacement(other) || self == other {
            return Classification::Decided(true);
        }
        match (&self.0, &other.0) {
            (CurvePointData2::Endpoint(first), CurvePointData2::Endpoint(second)) => {
                return crate::bezier_region::curve_fragment_endpoints_equal(
                    &first.fragment,
                    first.start,
                    &second.fragment,
                    second.start,
                    policy,
                );
            }
            (CurvePointData2::Endpoint(endpoint), _) => {
                return match endpoint.resolve(policy) {
                    Ok(Classification::Decided(Some(point))) => point.same_point(other, policy),
                    Ok(Classification::Uncertain(reason)) => Classification::Uncertain(reason),
                    _ => Classification::Uncertain(UncertaintyReason::RealSign),
                };
            }
            (_, CurvePointData2::Endpoint(_)) => return other.same_point(self, policy),
            (CurvePointData2::AlgebraicCuspChordDerived(point), _)
                if let Some(source) = point.identity_source_point(policy) =>
            {
                return source.same_point(other, policy);
            }
            (_, CurvePointData2::AlgebraicCuspChordDerived(point))
                if let Some(source) = point.identity_source_point(policy) =>
            {
                return self.same_point(&source, policy);
            }
            _ => {}
        }
        let recursive_composite = |point: &Self| {
            matches!(
                point,
                Self(CurvePointData2::AlgebraicChordPair(_))
                    | Self(CurvePointData2::AlgebraicCuspChord(_))
                    | Self(CurvePointData2::AlgebraicCuspChordDerived(_))
                    | Self(CurvePointData2::AlgebraicChordParallel(_))
                    | Self(CurvePointData2::Similarity(_))
            )
        };
        if (recursive_composite(self) || recursive_composite(other))
            && !matches!(self, Self(CurvePointData2::AnalyticParallel(_)))
            && !matches!(other, Self(CurvePointData2::AnalyticParallel(_)))
            && let Ok(Classification::Decided(Some(equal))) =
                crate::bezier_offset::recursive_projective_point_evidence_equality(
                    self, other, policy,
                )
        {
            return Classification::Decided(equal);
        }
        match (self, other) {
            (Self(CurvePointData2::Polynomial(_)), _)
            | (_, Self(CurvePointData2::Polynomial(_)))
            | (Self(CurvePointData2::RationalImage(_)), _)
            | (_, Self(CurvePointData2::RationalImage(_))) => {
                // A retained chord intersection equals any point incident
                // with both of its nonparallel supports. Joint point images
                // can prove those incidences without separating coordinates;
                // their storage tag must not bypass the construction proof.
                let retained_pair = match (self, other) {
                    (Self(CurvePointData2::AlgebraicChordPair(point)), other)
                    | (other, Self(CurvePointData2::AlgebraicChordPair(point))) => {
                        Some((point, other))
                    }
                    _ => None,
                };
                if let Some((point, other)) = retained_pair {
                    match policy.strict_predicate_pass(|| point.same_point_evidence(other, policy))
                    {
                        decided @ Classification::Decided(_) => return decided,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted) => {
                            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                        }
                        Classification::Uncertain(_) => {}
                    }
                }
                self.same_point_by_coordinate_evidence(other, policy)
            }
            (Self(CurvePointData2::Endpoint(_)), _) | (_, Self(CurvePointData2::Endpoint(_))) => {
                unreachable!("endpoint projections handled above")
            }
            (Self(CurvePointData2::Exact(first)), Self(CurvePointData2::Exact(second))) => {
                match is_zero(&first.distance_squared(second), policy) {
                    Some(equal) => Classification::Decided(equal),
                    None => Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
            (Self(CurvePointData2::Algebraic(first)), Self(CurvePointData2::Algebraic(second))) => {
                if let Some(classification) =
                    first.same_injective_parametric_source_point(second, policy)
                {
                    return classification;
                }
                if let (
                    Some(Classification::Decided(first_bounds)),
                    Some(Classification::Decided(second_bounds)),
                ) = (
                    first.parametric_source_bounds(policy),
                    second.parametric_source_bounds(policy),
                ) && first_bounds.overlaps_with_policy(&second_bounds, policy)
                    == Classification::Decided(false)
                {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "contact-point-equality",
                        "source-bounds-disjoint",
                    );
                    return Classification::Decided(false);
                }
                if let Ok(Some(classification)) = first.same_retained_rational_point(second, policy)
                {
                    return classification;
                }
                let (Some(first), Some(second)) = (first.resolved(policy), second.resolved(policy))
                else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let (Some(first_x), Some(first_y), Some(second_x), Some(second_y)) = (
                    first.x().and_then(|image| image.representation()),
                    first.y().and_then(|image| image.representation()),
                    second.x().and_then(|image| image.representation()),
                    second.y().and_then(|image| image.representation()),
                ) else {
                    return if first == second {
                        Classification::Decided(true)
                    } else {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    };
                };
                match (
                    crate::bezier_arrangement::represented_roots_equal(first_x, second_x, policy),
                    crate::bezier_arrangement::represented_roots_equal(first_y, second_y, policy),
                ) {
                    (Some(false), _) | (_, Some(false)) => Classification::Decided(false),
                    (Some(true), Some(true)) => Classification::Decided(true),
                    _ => Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
            (Self(CurvePointData2::Exact(exact)), Self(CurvePointData2::Algebraic(algebraic)))
            | (Self(CurvePointData2::Algebraic(algebraic)), Self(CurvePointData2::Exact(exact))) => {
                if let (Ok(x), Ok(y)) = (
                    algebraic.coordinate_order_to_real(true, exact.x(), policy),
                    algebraic.coordinate_order_to_real(false, exact.y(), policy),
                ) {
                    match (x, y) {
                        (
                            Classification::Decided(std::cmp::Ordering::Equal),
                            Classification::Decided(std::cmp::Ordering::Equal),
                        ) => return Classification::Decided(true),
                        (
                            Classification::Decided(
                                std::cmp::Ordering::Less | std::cmp::Ordering::Greater,
                            ),
                            _,
                        )
                        | (
                            _,
                            Classification::Decided(
                                std::cmp::Ordering::Less | std::cmp::Ordering::Greater,
                            ),
                        ) => return Classification::Decided(false),
                        _ => {}
                    }
                }
                let Some(algebraic) = algebraic.resolved(policy) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let (Some(x), Some(y)) = (
                    algebraic.x().and_then(|image| image.representation()),
                    algebraic.y().and_then(|image| image.representation()),
                ) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let exact_x = AlgebraicRootRepresentation::from_exact_value(exact.x());
                let exact_y = AlgebraicRootRepresentation::from_exact_value(exact.y());
                match (
                    crate::bezier_arrangement::represented_roots_equal(x, &exact_x, policy),
                    crate::bezier_arrangement::represented_roots_equal(y, &exact_y, policy),
                ) {
                    (Some(false), _) | (_, Some(false)) => Classification::Decided(false),
                    (Some(true), Some(true)) => Classification::Decided(true),
                    _ => Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
            (
                Self(CurvePointData2::AlgebraicChordPair(first)),
                Self(CurvePointData2::AlgebraicChordPair(second)),
            ) => first.same_point(second, policy),
            (Self(CurvePointData2::AlgebraicChordPair(point)), other)
            | (other, Self(CurvePointData2::AlgebraicChordPair(point))) => {
                point.same_point_evidence(other, policy)
            }
            (
                Self(CurvePointData2::AlgebraicCuspChord(first)),
                Self(CurvePointData2::AlgebraicCuspChord(second)),
            ) => first.same_point_evidence(&Self::from(second.clone()), policy),
            (Self(CurvePointData2::AlgebraicCuspChord(point)), other)
            | (other, Self(CurvePointData2::AlgebraicCuspChord(point))) => {
                point.same_point_evidence(other, policy)
            }
            (
                Self(CurvePointData2::AlgebraicCuspChordDerived(first)),
                Self(CurvePointData2::AlgebraicCuspChordDerived(second)),
            ) => first.same_point(second, policy),
            (Self(CurvePointData2::AlgebraicCuspChordDerived(point)), other)
            | (other, Self(CurvePointData2::AlgebraicCuspChordDerived(point))) => {
                point.same_point_evidence(other, policy)
            }
            // A retained analytic parameter can replay its shared field
            // against a displaced chord point before the interval fallback.
            (Self(CurvePointData2::AnalyticParallel(point)), other)
            | (other, Self(CurvePointData2::AnalyticParallel(point))) => {
                point.same_point_evidence(other, policy)
            }
            (Self(CurvePointData2::AlgebraicChordParallel(point)), other)
            | (other, Self(CurvePointData2::AlgebraicChordParallel(point))) => {
                point.same_point_evidence(other, policy)
            }
            (Self(CurvePointData2::Similarity(point)), other)
            | (other, Self(CurvePointData2::Similarity(point))) => {
                point.same_point_evidence(other, policy)
            }
        }
    }
}
