//! Exact curve points independent of their construction history.

use crate::classify::is_zero;
use crate::{
    Aabb2, Axis2, Classification, CurveContext, CurveOutcome, CurveResult, Point2,
    RationalBezierAlgebraicPointImage2, UncertaintyReason,
};
use hypersolve::AlgebraicRootRepresentation;

mod affine;
mod definition;
mod endpoint;
/// Shared traversal endpoint and its strict projection cache.
pub(crate) use endpoint::CurveEndpoint2;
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

carrier_traits!(CurvePoint2 { 0: point });

impl CurvePoint2 {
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
        decided!(crate::policy::decided_after_work(()), Ok);
        let mut point = self;
        loop {
            match &point.0 {
                CurvePointData2::Similarity(image) => {
                    decided!(image.consume_policy(policy), Ok);
                    point = image.source();
                }
                CurvePointData2::Endpoint(endpoint) => {
                    return endpoint
                        .fragment()
                        .validate_endpoint(endpoint.is_start(), policy);
                }
                CurvePointData2::AlgebraicCuspChord(contact) => {
                    return Ok(contact.consume_policy(policy));
                }
                CurvePointData2::AlgebraicCuspChordDerived(image) => {
                    return Ok(image.consume_policy(policy));
                }
                CurvePointData2::AlgebraicChordPair(pair) => return Ok(pair.consume_policy(policy)),
                CurvePointData2::AnalyticParallel(point) => return Ok(point.consume_policy(policy)),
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
    /// predicate that the requested policy cannot certify. An exhausted
    /// shared work budget blocks even a comparison with the point itself.
    /// A new observation can retry the same evidence.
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

    /// Compare the requested axis using the retained selections and maps.
    /// A shared work refusal blocks the result even for identical handles.
    /// Failure to separate two enclosures alone does not prove a tie.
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
    /// A native polynomial fiber needs temporary storage proportional
    /// to its map count. Joint points enclose the two coordinate queries
    /// in their common field. Refusing a coordinate grid, map traversal
    /// buffer or a corner of a polynomial, rational image or retained
    /// chord enclosure blocks evaluation with
    /// [`crate::UncertaintyReason::StorageUnavailable`] and leaves the point reusable.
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
        triomphe::Arc<crate::polynomial_point::PolynomialPoint2>,
    ),
    /// A shared rational map of an exact point, retaining its original poles.
    RationalImage(
        /// Shared source, coordinate numerators and original denominator.
        triomphe::Arc<RationalPointImage2>,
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
    /// A selected circle contact retaining its chord, chart and branch.
    /// Even identity queries must account for the construction receipt.
    AlgebraicCuspChord(
        /// Shared selected-circle parameter and chord contact evidence.
        crate::BezierAlgebraicCuspChordPoint2,
    ),
    /// A radial, rotated or translated image of a retained circle contact.
    /// Its source selection remains a dependency of the image.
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
        CurveEndpoint2,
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
                first.shares_storage(second)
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
            ) => triomphe::Arc::ptr_eq(first, second),
            (
                Self(CurvePointData2::RationalImage(first)),
                Self(CurvePointData2::RationalImage(second)),
            ) => triomphe::Arc::ptr_eq(first, second),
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

    /// Carry a failed projection into a point predicate. A projection may
    /// report storage directly or carry a resource reason from a completed
    /// work scope. Both must stop the comparison before another projection.
    /// Other errors leave the predicate undecided.
    pub(crate) fn point_classification<T>(
        answer: CurveResult<Classification<T>>,
    ) -> Classification<T> {
        crate::policy::classification_after_work(answer.unwrap_or_else(|error| {
            Classification::Uncertain(match error {
                crate::CurveError::StorageUnavailable => UncertaintyReason::StorageUnavailable,
                crate::CurveError::UncertainFiniteCurveProjection { reason } => reason,
                _ => UncertaintyReason::Predicate,
            })
        }))
    }

    /// Compare represented x and y in that order, including y after a
    /// geometric decline or mismatch on x. A refusal stops immediately.
    /// Otherwise a single differing coordinate separates the points.
    fn same_represented_coordinates(
        first: [&AlgebraicRootRepresentation; 2],
        second: [&AlgebraicRootRepresentation; 2],
        policy: &CurveContext,
    ) -> Classification<bool> {
        use crate::bezier_arrangement::represented_roots_equal;
        let x = decided!(represented_roots_equal(first[0], second[0], policy));
        let y = decided!(represented_roots_equal(first[1], second[1], policy));
        match (x, y) {
            (Some(false), _) | (_, Some(false)) => Classification::Decided(false),
            (Some(true), Some(true)) => Classification::Decided(true),
            _ => Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }

    /// Compare both cardinal projections. Either strict inequality separates the
    /// points, both equalities identify them, and remaining cases decline.
    pub(crate) fn same_point_by_coordinate_evidence(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let mut equality = Classification::Decided(true);
        for axis in [Axis2::X, Axis2::Y] {
            let order = crate::bezier_offset::algebraic_chord_point_coordinate_order(
                self, other, axis, policy,
            );
            match Self::point_classification(order) {
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Classification::Uncertain(reason);
                }
                Classification::Decided(std::cmp::Ordering::Equal) => {}
                Classification::Decided(_) => equality = Classification::Decided(false),
                Classification::Uncertain(_) if equality != Classification::Decided(false) => {
                    equality = Classification::Uncertain(UncertaintyReason::Predicate);
                }
                Classification::Uncertain(_) => {}
            }
        }
        equality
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
            decided!(Self::point_classification(point.validate_image(policy)));
        }
        crate::policy::classification_after_work(self.same_validated_point(other, policy))
    }

    /// Compare admitted images in proof order. A geometric decline permits
    /// another chart, while a work or storage refusal stops the comparison.
    fn same_validated_point(&self, other: &Self, policy: &CurveContext) -> Classification<bool> {
        use crate::policy::{optional_predicate, optional_specialization};
        let identity = |point: &crate::BezierAlgebraicCuspChordDerivedPoint2| {
            Self::point_classification(
                point
                    .identity_source_point(policy)
                    .map(Classification::Decided),
            )
        };
        // Separate projections of one retained contact can allocate distinct
        // point handles while sharing the same source and exact transform.
        // Consume that positive identity before reconstructing either field.
        if self.shares_storage_through_zero_displacement(other) || self == other {
            return Classification::Decided(true);
        }
        match (&self.0, &other.0) {
            (CurvePointData2::Endpoint(first), CurvePointData2::Endpoint(second)) => {
                return crate::bezier_region::curve_fragment_endpoints_equal(
                    first.fragment(),
                    first.is_start(),
                    second.fragment(),
                    second.is_start(),
                    policy,
                );
            }
            (CurvePointData2::Endpoint(endpoint), _) => {
                return match endpoint.resolve(policy) {
                    Ok(Classification::Decided(Some(point))) => point.same_point(other, policy),
                    Ok(Classification::Uncertain(reason))
                    | Err(crate::CurveError::UncertainFiniteCurveProjection { reason }) => {
                        Classification::Uncertain(reason)
                    }
                    _ => Classification::Uncertain(UncertaintyReason::RealSign),
                };
            }
            (_, CurvePointData2::Endpoint(_)) => return other.same_point(self, policy),
            (CurvePointData2::AlgebraicCuspChordDerived(point), _)
                if let Some(source) = decided!(identity(point)) =>
            {
                return source.same_point(other, policy);
            }
            (_, CurvePointData2::AlgebraicCuspChordDerived(point))
                if let Some(source) = decided!(identity(point)) =>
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
            && let Some(equal) = decided!(optional_specialization(Self::point_classification(
                crate::bezier_offset::recursive_projective_point_evidence_equality(
                    self, other, policy
                ),
            )))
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
                if let Some((point, other)) = retained_pair
                    && let Some(equal) =
                        decided!(optional_predicate(policy.strict_predicate_pass(|| {
                            point.same_point_evidence(other, policy)
                        })))
                {
                    return Classification::Decided(equal);
                }
                self.same_point_by_coordinate_evidence(other, policy)
            }
            (Self(CurvePointData2::Endpoint(_)), _) | (_, Self(CurvePointData2::Endpoint(_))) => {
                unreachable!("endpoint projections handled above")
            }
            (Self(CurvePointData2::Exact(first)), Self(CurvePointData2::Exact(second))) => {
                match first
                    .immediate_equality(second)
                    .or_else(|| is_zero(&first.distance_squared(second), policy))
                {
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
                let bounds = |point: &RationalBezierAlgebraicPointImage2| {
                    point.parametric_source_bounds(policy).map_or_else(
                        || crate::policy::decided_after_work(None),
                        optional_predicate,
                    )
                };
                if let (Some(first_bounds), Some(second_bounds)) =
                    (decided!(bounds(first)), decided!(bounds(second)))
                    && decided!(optional_predicate(
                        first_bounds.overlaps_with_policy(&second_bounds, policy)
                    )) == Some(false)
                {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "contact-point-equality",
                        "source-bounds-disjoint",
                    );
                    return Classification::Decided(false);
                }
                if let Some(classification) =
                    decided!(optional_specialization(Self::point_classification(
                        first
                            .same_retained_rational_point(second, policy)
                            .map(Classification::Decided)
                    ),))
                {
                    return classification;
                }
                let (Some(first), Some(second)) = (
                    decided!(first.resolved(policy)),
                    decided!(second.resolved(policy)),
                ) else {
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
                Self::same_represented_coordinates([first_x, first_y], [second_x, second_y], policy)
            }
            (Self(CurvePointData2::Exact(exact)), Self(CurvePointData2::Algebraic(algebraic)))
            | (Self(CurvePointData2::Algebraic(algebraic)), Self(CurvePointData2::Exact(exact))) => {
                if let Some(equal) = decided!(optional_predicate(
                    crate::bezier_offset::exact_point_matches_axes(exact, |axis, value| {
                        algebraic.coordinate_order_to_real(axis == Axis2::X, value, policy)
                    }),
                )) {
                    return Classification::Decided(equal);
                }
                let Some(algebraic) = decided!(algebraic.resolved(policy)) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let (Some(x), Some(y)) = (
                    algebraic.x().and_then(|image| image.representation()),
                    algebraic.y().and_then(|image| image.representation()),
                ) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let exact_x = decided!(crate::storage::coefficient_storage(
                    AlgebraicRootRepresentation::from_exact_value(exact.x())
                ));
                let exact_y = decided!(crate::storage::coefficient_storage(
                    AlgebraicRootRepresentation::from_exact_value(exact.y())
                ));
                Self::same_represented_coordinates([x, y], [&exact_x, &exact_y], policy)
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

/// Direct and wrapped storage errors must both stop a point projection.
/// Other construction failures retain the ordinary predicate decline.
#[test]
fn root_order_projection_refusal() {
    for error in [
        crate::CurveError::StorageUnavailable,
        crate::CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::StorageUnavailable,
        },
    ] {
        assert_eq!(
            CurvePoint2::point_classification::<bool>(Err(error)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    assert_eq!(
        CurvePoint2::point_classification::<bool>(Err(crate::CurveError::InvalidBezierParameter)),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// Either axis can separate the points, but neither mismatch permits
/// swallowing a refusal from a comparison the point proof requested.
#[test]
fn root_order_axis_refusal() {
    use crate::Real;
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let half = crate::test_support::repeated_half_root();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for pair in [[&half, &one], [&one, &half]] {
            let run = || CurvePoint2::same_represented_coordinates(pair, [&zero, &zero], &policy);
            assert_eq!(
                crate::bezier_offset::refuse_comparison_row(run),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(run(), Classification::Decided(false));
        }
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let equal = trace::with_recording(|| {
                crate::bezier_arrangement::represented_roots_equal(&half, &zero, &policy)
            });
            assert_eq!(equal, Classification::Decided(Some(false)));
            let snapshot = trace::take_trace();
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                20
            );
            assert_eq!(
                snapshot.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                1
            );
            assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        }
    }
}
