//! Exact rational Bezier curves of arbitrary positive degree.

#[cfg(test)]
use crate::CurvePointData2;
use std::borrow::Cow;
use std::cmp::Ordering;
use std::sync::{Mutex, OnceLock};
use triomphe::Arc as Shared;

use hyperreal::Rational as HyperRational;
use hyperreal::{Real, RealSign, ZeroKnowledge};
use hypersolve::RealInterval;
use hypersolve::curve_resultant::{
    continue_resultant_after_degree_bound, resultant_bivariate_polynomial_system_complete,
};
use hypersolve::exact_factor::checked_binomial;
use hypersolve::quotient_ring::{
    QuotientRingRationalMapMatrices, determinant_local_bernstein_signs_from_enclosures,
    quotient_ring_rational_map_matrices,
};
use hypersolve::{
    AlgebraicPolynomialValueInterval, AlgebraicRootRationalImageStatus, AlgebraicRootRationalMap,
    resultant_univariate_polynomials,
};
use hypersolve::{
    AlgebraicRootRepresentation, BivariatePolynomial, CurveIntersectionResultantConfig,
    CurveIntersectionResultantReport, CurveIntersectionResultantStatus, CurveResultantParameter,
    RationalParametricCurve2, compose_univariate_polynomial_linear_fractional,
    resultant_rational_parametric_curve_intersection,
};

use crate::bezier_algebraic_image::quotient;
use crate::bezier_algebraic_image::{
    algebraic_coordinates_equal, parameter_representation,
    rational_derivative_images_from_power_basis, rational_point_image_from_power_basis,
};
use crate::bezier_parameter::{
    BezierParameterRefinement2, bernstein_to_power_coefficients, isolation_equation,
    signed_coefficients_at_parameter, square_free_projection,
};
use crate::bezier_split::CurveParameterDomain2;
use crate::bezier_topology::{
    exact_line_contact_relation_from_bernstein_distances,
    exact_quadratic_line_contact_relation_with_certified_crossing,
    polynomial_roots_in_unit_interval_with_endpoints,
};
use crate::classify::{
    classify_oriented_line, compare_reals, in_closed_unit_interval, is_zero, real_sign,
};
use crate::intersect::{circle_relation_from_supports, oriented_param_range_overlap};
use crate::policy::{PolicyClassificationCache, decided_after_work, resolve_cached_classification};
use crate::{
    Aabb2, Axis2, BezierLineContactKind, BezierLineContactRelation, BezierLineCrossingDirection,
    BezierLineImageFitRelation, BezierParameter2, BezierParameterPolynomial, BezierParameterRange2,
    BezierParameterRayDirection2, BezierSubcurve2, CircleCircleRelation, Classification,
    CurveContext, CurveDerivative2, CurveError, CurveFamily2, CurveIntersectionCandidates2,
    CurveOperation2, CurveOverlapOrientation2, CurveParameter2, CurveParameterRange2, CurvePoint2,
    CurveResult, ExactCurveError, ExactCurveResult, LineSeg2, LineSide, ParamRange, Point2,
    RationalBezierAlgebraicPointImage2, RationalBezierAlgebraicTangentImage2,
    RationalQuadraticBezier2, UncertaintyReason,
};
use crate::{BezierAlgebraicParameter2, BezierParameterInterval};

/// Exact planar rational Bezier curve with an arbitrary positive degree.
///
/// Homogeneous Bernstein controls retain finite and infinite intermediate
/// controls directly. Affine authoring controls are a cached optional view;
/// evaluation, splitting and degree elevation use the homogeneous geometry.
#[derive(Clone, Debug)]
pub struct RationalBezier2 {
    /// Shared control net, parameter lineage and lazily derived evidence.
    data: Shared<RationalBezierData>,
}

carrier_traits!(RationalBezier2 { data });

#[derive(Debug)]
/// One immutable homogeneous span. Clones share computed forms and
/// proofs, while restrictions can retain the root chart through lineage.
struct RationalBezierData {
    /// Weighted Bernstein coordinates in parameter order. Interior controls
    /// can have zero weight even when every curve point is finite.
    homogeneous_controls: Vec<HomogeneousControl2>,
    /// Finite control points when dehomogenization succeeds. A control
    /// at infinity can prevent this view without invalidating the span.
    affine_control_points: OnceLock<Vec<Point2>>,
    /// Finite affine values at parameters zero and one, in traversal order.
    endpoints: [Point2; 2],
    /// Supplied straight image, when the construction already certified it.
    exact_line_image: Option<LineSeg2>,
    /// Oriented parameter range and evidence inherited from the source curve.
    lineage: RationalBezierLineage,
    /// First successful conversion of both numerators and the common weight.
    homogeneous_power_basis: OnceLock<RationalParametricCurve2>,
    /// First completed Bernstein numerator of the horizontal derivative.
    /// A failed construction leaves this axis available for retry.
    x_derivative_numerator_bernstein: once_cell::sync::OnceCell<Vec<Real>>,
    /// First completed vertical derivative numerator, independent of the horizontal one.
    y_derivative_numerator_bernstein: once_cell::sync::OnceCell<Vec<Real>>,
    /// Horizontal monotonicity on the unit span, subject to policy compatibility.
    x_axis_monotonicity: PolicyClassificationCache<bool>,
    /// Vertical monotonicity on the unit span, subject to policy compatibility.
    y_axis_monotonicity: PolicyClassificationCache<bool>,
    /// Certified denominator sign on the unit interval only.
    unit_weight_sign: OnceLock<RealSign>,
    /// Successive degree elevations serialized across clones. Slot `k - 1`
    /// holds the completed degree `source + k` until the source is dropped.
    /// Failed attempts leave only the successfully computed prefix.
    degree_elevations: OnceLock<Mutex<Vec<RationalBezier2>>>,
}

impl RationalBezierData {
    /// Install the validated projective net, finite endpoints and source relation.
    /// Clones share the same initially empty projection, derivative and elevation caches.
    fn new(
        homogeneous_controls: Vec<HomogeneousControl2>,
        endpoints: [Point2; 2],
        lineage: RationalBezierLineage,
        exact_line_image: Option<LineSeg2>,
    ) -> Self {
        Self {
            homogeneous_controls,
            affine_control_points: OnceLock::new(),
            endpoints,
            exact_line_image,
            lineage,
            homogeneous_power_basis: OnceLock::new(),
            x_derivative_numerator_bernstein: Default::default(),
            y_derivative_numerator_bernstein: Default::default(),
            x_axis_monotonicity: PolicyClassificationCache::new(),
            y_axis_monotonicity: PolicyClassificationCache::new(),
            unit_weight_sign: OnceLock::new(),
            degree_elevations: OnceLock::new(),
        }
    }

    /// Publish a complete control net and its caches in one shared allocation.
    /// Refusal drops the net and releases this span's reference to the root.
    fn share(self) -> CurveResult<RationalBezier2> {
        Ok(RationalBezier2 {
            data: crate::storage::share(self)?,
        })
    }
}

/// Parameter correspondence of a rational span with its original homogeneous curve.
#[derive(Clone, Debug)]
struct RationalBezierLineage {
    /// Geometric proofs shared by restrictions, reversals and degree elevations.
    root: Shared<RationalBezierLineageRoot>,
    /// Root parameters corresponding to local zero and one.
    range: ParamRange,
}

/// Evidence about the root conic or injectivity of its original unit chart.
#[derive(Debug, Default)]
struct RationalBezierLineageRoot {
    /// Positive injectivity witness for the whole original unit interval.
    unit_image_is_injective: OnceLock<bool>,
    /// Six coefficients of an established implicit quadratic conic.
    implicit_quadratic_conic: OnceLock<Shared<[Real; 6]>>,
    /// Circular specialization with its exact center and radius evidence.
    circular_conic: OnceLock<Shared<crate::rational_bezier::RationalQuadraticCircle2>>,
    /// Three homogeneous controls used to recover parameters on the root conic.
    quadratic_conic_parameter_frame: OnceLock<Shared<[HomogeneousControl2; 3]>>,
}

/// One exact homogeneous Bernstein control `(X, Y, W)`.
///
/// A zero weight is valid: intermediate controls need not be finite affine
/// points. The zero vector is also a valid polynomial coefficient control.
#[derive(Clone, Debug, PartialEq)]
pub struct HomogeneousControl2 {
    /// Bernstein coefficient of the horizontal numerator.
    pub(crate) x: Real,
    /// Bernstein coefficient of the vertical numerator.
    pub(crate) y: Real,
    /// Matching denominator coefficient, which may be zero even on a pole-free span.
    pub(crate) weight: Real,
}

#[derive(Clone, Debug)]
/// Polynomial description of one coordinate in terms of the other.
/// Evaluate the dependent powers at `(axis_value - origin) / scale`.
struct PolynomialGraph2 {
    /// Independent coordinate used to recover the graph parameter.
    axis: Axis2,
    /// Independent coordinate corresponding to parameter zero.
    origin: Real,
    /// Signed change in the independent coordinate per parameter unit.
    scale: Real,
    /// Other coordinate in ascending powers of the normalized parameter.
    dependent: Vec<Real>,
}

impl RationalBezierLineage {
    /// Start an independent unit chart. Only descendants of this root
    /// may reuse its parameter frame and unit injectivity certificate.
    fn fresh() -> CurveResult<Self> {
        Ok(Self {
            root: crate::storage::share(RationalBezierLineageRoot::default())?,
            range: ParamRange::new(Real::zero(), Real::one()),
        })
    }

    /// Retain the shared proofs with a new oriented interval in the root chart.
    fn with_root_range(&self, start: Real, end: Real) -> Self {
        Self {
            root: Shared::clone(&self.root),
            range: ParamRange::new(start, end),
        }
    }

    /// Exchange the root endpoints without changing the source or its proofs.
    fn reversed(&self) -> Self {
        self.with_root_range(self.range.end().clone(), self.range.start().clone())
    }
}

/// Exact parameter evidence for point incidence on a general rational Bezier.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RationalBezierPointIncidence2 {
    /// Every parameter maps to the query point.
    EntireCurve,
    /// The complete ordered set of represented or isolated algebraic parameters.
    Parameters(
        /// Isolated visits in source order, including repeated visits to the same point.
        Vec<BezierParameter2>,
    ),
}

/// One exactly replayed parameter pair shared by two rational Bezier images.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalBezierIntersectionContact2 {
    /// Selected preimage on the first operand, exchanged with the second on operand swap.
    first_parameter: BezierParameter2,
    /// Selected preimage on the second operand at the same geometric point.
    second_parameter: BezierParameter2,
    /// Shared image of the replayed preimages, preserved when exchanging operands.
    point: CurvePoint2,
    /// True when simple-root or nonzero tangent-determinant evidence proves a crossing.
    certified_transverse: bool,
    /// Optional sign of the ordered tangent determinant, negated on operand swap.
    tangent_cross_sign: Option<RealSign>,
}

/// Certified positive-length image overlap between two rational Bezier curves.
///
/// The oriented parameter ranges bound the overlap closure. The endpoint
/// inclusion flags distinguish ordinary closed shared images from strict
/// branch selections that exclude one or both paired boundary points.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalBezierIntersectionOverlap2 {
    /// Closure bounds in traversal order on the first chart.
    first_range: BezierParameterRange2,
    /// Bounds paired start to start and end to end with the first chart. They may
    /// descend.
    second_range: BezierParameterRange2,
    /// Whether parameter values run in the same direction across this shared arc.
    orientation: CurveOverlapOrientation2,
    /// Membership of the paired start and paired end, respectively. Excluded limits still
    /// locate the closure.
    endpoint_inclusion: [bool; 2],
}

/// Transport cuts along a certified shared image. The caller supplies the paired ranges
/// and owns trim admission. Use a strict chart identity when available and keep both
/// carriers for general inversion.
#[derive(Clone, Debug)]
pub(crate) enum RationalBezierOverlapParameterCorrespondence2 {
    /// The two local unit parameters coincide.
    Identity,
    /// The target is one minus the source in either direction.
    UnitComplement,
    /// An endpoint-preserving fractional linear map, optionally composed with reversal,
    /// relates the full control nets.
    EndpointProjective {
        /// Positive ratio between successive aligned homogeneous scales. For aligned
        /// target s the source is t = ks/(1−s+ks).
        second_to_first_scale: Real,
        /// Complement the second chart to align it with the first.
        reversed: bool,
    },
    /// Normalize both overlap ranges, apply the projective map and restore the target
    /// coordinates.
    RangeProjective {
        /// Positive successive scale ratio on the two restricted, aligned control nets.
        second_to_first_scale: Real,
        /// Whether the second overlap range traverses its chart backwards.
        reversed: bool,
    },
    /// Recover the matching parameter by the source point and target chart when compact
    /// correspondence is unavailable.
    General {
        /// Carrier used as the source for forward transport.
        first: RationalBezier2,
        /// Carrier used as the source for inverse transport.
        second: RationalBezier2,
        /// Diagnostic retained from chart recognition if general inversion also fails.
        unresolved: Option<UncertaintyReason>,
    },
}

/// Relation of two same-degree Bernstein charts after aligning the requested endpoints.
enum RationalBezierEndpointParameterRelation2 {
    /// One common homogeneous scale suffices, so the aligned parameters agree.
    Affine,
    /// A positive geometric scale induces a fractional linear parameter change.
    Projective(
        /// The aligned weights differ by a geometric progression up to a common
        /// scale.
        Real,
    ),
}

impl RationalBezierIntersectionOverlap2 {
    /// Store already certified oriented bounds and endpoint membership. The caller
    /// establishes the shared image and pairing before constructing this record.
    pub(crate) fn from_certified_parameters(
        first_start: BezierParameter2,
        first_end: BezierParameter2,
        second_start: BezierParameter2,
        second_end: BezierParameter2,
        orientation: CurveOverlapOrientation2,
        endpoint_inclusion: [bool; 2],
    ) -> Self {
        Self {
            first_range: BezierParameterRange2::new_validated(first_start, first_end),
            second_range: BezierParameterRange2::new_validated(second_start, second_end),
            orientation,
            endpoint_inclusion,
        }
    }

    /// Returns the exact oriented closure bounds on the first curve.
    pub const fn first_range(&self) -> &BezierParameterRange2 {
        &self.first_range
    }

    /// Returns the exact oriented closure bounds on the second curve, arranged
    /// to match traversal of [`Self::first_range`].
    pub const fn second_range(&self) -> &BezierParameterRange2 {
        &self.second_range
    }

    /// Returns relative parameter orientation on the shared image.
    pub const fn orientation(&self) -> CurveOverlapOrientation2 {
        self.orientation
    }

    /// Returns whether the paired starts of both oriented ranges belong to the overlap.
    pub const fn includes_start(&self) -> bool {
        self.endpoint_inclusion[0]
    }

    /// Returns whether the paired ends of both oriented ranges belong to the overlap.
    pub const fn includes_end(&self) -> bool {
        self.endpoint_inclusion[1]
    }
}

impl RationalBezierOverlapParameterCorrespondence2 {
    /// Try both traversal directions under strict predicates. Equal degrees admit
    /// projective scaling. Different degrees require a common homogeneous net after
    /// elevation. Preserve both charts for general inversion on a decline.
    /// Propagate resource refusals before trying another orientation or
    /// retaining either carrier. Only geometric uncertainty belongs to the map.
    fn new(
        first: &RationalBezier2,
        second: &RationalBezier2,
        policy: &CurveContext,
    ) -> Classification<Self> {
        use RationalBezierEndpointParameterRelation2::{Affine, Projective};
        policy.strict_predicate_pass(|| {
            let mut unresolved = None;
            for reversed in [false, true] {
                let relation = if first.degree() == second.degree() {
                    first.endpoint_parameter_relation(second, reversed, policy)
                } else {
                    first
                        .same_projective_control_net_degree_aligned(second, reversed, policy)
                        .map(|equal| equal.then_some(Affine))
                };
                match relation {
                    Classification::Decided(Some(Affine)) => {
                        return Classification::Decided(if reversed {
                            Self::UnitComplement
                        } else {
                            Self::Identity
                        });
                    }
                    Classification::Decided(Some(Projective(second_to_first_scale))) => {
                        return Classification::Decided(Self::EndpointProjective {
                            second_to_first_scale,
                            reversed,
                        });
                    }
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Classification::Uncertain(reason);
                    }
                    Classification::Uncertain(reason) => unresolved = Some(reason),
                }
            }
            Classification::Decided(Self::General {
                first: first.clone(),
                second: second.clone(),
                unresolved,
            })
        })
    }

    /// Maps one parameter between two rational carriers that are known by the
    /// caller to represent the same local geometric point.
    ///
    /// This uses the global endpoint-projective fast paths when available and
    /// otherwise falls through to the exact conic/graph/injective-coordinate
    /// point-incidence authority. Unlike [`Self::for_overlap`], it does not
    /// require an already materialized overlap range and therefore also serves
    /// compact mapped cuts retained by another exact carrier.
    pub(crate) fn map_parameter_between_curves(
        source: &RationalBezier2,
        target: &RationalBezier2,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        crate::policy::classify_result_with_work(|| {
            match decided!(Self::new(source, target, policy), Ok) {
                Self::Identity => Ok(Classification::Decided(Some(parameter.clone()))),
                Self::UnitComplement => {
                    Ok(Classification::Decided(Some(parameter.unit_complement()?)))
                }
                Self::EndpointProjective {
                    second_to_first_scale,
                    reversed,
                } => endpoint_projective_parameter_image(
                    parameter,
                    &second_to_first_scale,
                    reversed,
                    true,
                    &CurveParameterRange2::unit(),
                    policy,
                ),
                Self::General {
                    first,
                    second,
                    unresolved,
                } => match first.image_overlap(&second, policy) {
                    Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
                        overlap,
                    )) => {
                        let correspondence =
                            decided!(Self::for_overlap(&first, &second, &overlap, policy), Ok);
                        correspondence.map_first_to_second(
                            parameter,
                            overlap.first_range(),
                            overlap.second_range(),
                            policy,
                        )
                    }
                    Classification::Decided(RationalBezierSharedComponentReplay::Contacts(_)) => {
                        Ok(Classification::Decided(None))
                    }
                    Classification::Decided(RationalBezierSharedComponentReplay::Unresolved) => {
                        Ok(Classification::Uncertain(
                            unresolved.unwrap_or(UncertaintyReason::Unsupported),
                        ))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                },
                Self::RangeProjective { .. } => {
                    unreachable!(
                        "a range-projective correspondence requires an authored overlap range"
                    )
                }
            }
        })
    }

    /// [`Self::map_parameter_between_curves`] for a region parameter. Chart
    /// correspondences map field values in their own field, promoting only
    /// when a chart cannot decide; a general shared-image correspondence is
    /// defined over global parameters and promotes first.
    pub(crate) fn map_region_parameter_between_curves(
        source: &RationalBezier2,
        target: &RationalBezier2,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        crate::policy::classify_result_with_work(|| {
            let promoted = |parameter: &CurveParameter2| -> CurveResult<_> {
                let parameter = decided!(parameter.promoted_bezier_parameter_complete(policy)?, Ok);
                Ok(
                    Self::map_parameter_between_curves(source, target, &parameter, policy)?
                        .map(|mapped| mapped.map(CurveParameter2::from)),
                )
            };
            if parameter.as_bezier_parameter().is_some() || !parameter.is_retained_scalar() {
                return promoted(parameter);
            }
            let correspondence = decided!(Self::new(source, target, policy), Ok);
            if matches!(correspondence, Self::General { .. }) {
                return promoted(parameter);
            }
            let Classification::Decided(unit) = BezierParameterRange2::try_new_with_policy(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
                &CurveContext::STRICT,
            )?
            else {
                return promoted(parameter);
            };
            // Endpoint reuse pairs starts and ends in traversal order. The
            // second chart of a reversed map starts at its unit endpoint.
            let target_range = match correspondence {
                Self::UnitComplement | Self::EndpointProjective { reversed: true, .. } => {
                    unit.reversed()
                }
                _ => unit.clone(),
            };
            correspondence.map_region_parameter(parameter, &unit, &target_range, true, policy)
        })
    }

    /// Prefer a full-chart identity. Otherwise use scalar overlap bounds to restrict both
    /// nets and try an aligned projective map. A missing scalar endpoint or unrecognized
    /// restriction leaves the general inverse available.
    /// A refused full-chart or restricted proof prevents publication.
    pub(crate) fn for_overlap(
        first: &RationalBezier2,
        second: &RationalBezier2,
        overlap: &RationalBezierIntersectionOverlap2,
        policy: &CurveContext,
    ) -> Classification<Self> {
        use crate::policy::{optional_coordinate_proof, optional_specialization};
        policy.strict_predicate_pass(|| {
            let fallback = decided!(Self::new(first, second, policy));
            if !matches!(fallback, Self::General { .. }) {
                return Classification::Decided(fallback);
            }
            let (Some(first_start), Some(first_end)) = (
                overlap.first_range().start().scalar(),
                overlap.first_range().end().scalar(),
            ) else {
                return Classification::Decided(fallback);
            };
            let reversed = overlap.orientation() == CurveOverlapOrientation2::Reversed;
            let (second_start, second_end) = if reversed {
                (
                    overlap.second_range().end().scalar(),
                    overlap.second_range().start().scalar(),
                )
            } else {
                (
                    overlap.second_range().start().scalar(),
                    overlap.second_range().end().scalar(),
                )
            };
            let (Some(second_start), Some(second_end)) = (second_start, second_end) else {
                return Classification::Decided(fallback);
            };
            let restrict = |curve: &RationalBezier2, start, end| {
                optional_coordinate_proof(curve.subcurve_between_affine_exact(start, end, policy))
            };
            let Some(first_subcurve) = decided!(restrict(first, first_start, first_end)) else {
                return Classification::Decided(fallback);
            };
            let Some(second_subcurve) = decided!(restrict(second, second_start, second_end)) else {
                return Classification::Decided(fallback);
            };
            let relation =
                first_subcurve.endpoint_parameter_relation(&second_subcurve, reversed, policy);
            let second_to_first_scale = match decided!(optional_specialization(relation)) {
                Some(RationalBezierEndpointParameterRelation2::Affine) => Real::one(),
                Some(RationalBezierEndpointParameterRelation2::Projective(scale)) => scale,
                None => return Classification::Decided(fallback),
            };
            Classification::Decided(Self::RangeProjective {
                second_to_first_scale,
                reversed,
            })
        })
    }

    /// Transport an admitted first-chart cut to the second chart. Compact fractional maps
    /// check the target range. Identity and complement rely on the caller's pairing.
    pub(crate) fn map_first_to_second(
        &self,
        parameter: &BezierParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        self.map_bezier_parameter(parameter, first_range, second_range, true, policy)
    }

    /// Invert the retained correspondence for an admitted second-chart cut. A missing
    /// preimage and a blocked decision remain distinct.
    pub(crate) fn map_second_to_first(
        &self,
        parameter: &BezierParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        self.map_bezier_parameter(parameter, first_range, second_range, false, policy)
    }

    /// Apply the chosen chart direction inside one work scope, including
    /// direct identity and complement answers. The paired ranges always
    /// arrive in original operand order.
    fn map_bezier_parameter(
        &self,
        parameter: &BezierParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        first_to_second: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        crate::policy::classify_result_with_work(|| {
            let target_range = if first_to_second {
                second_range
            } else {
                first_range
            };
            match self {
                Self::Identity => Ok(Classification::Decided(Some(parameter.clone()))),
                Self::UnitComplement => {
                    Ok(Classification::Decided(Some(parameter.unit_complement()?)))
                }
                Self::EndpointProjective {
                    second_to_first_scale,
                    reversed,
                } => endpoint_projective_parameter_image(
                    parameter,
                    second_to_first_scale,
                    *reversed,
                    first_to_second,
                    &CurveParameterRange2::from_bezier_range(target_range.clone()),
                    policy,
                ),
                Self::RangeProjective {
                    second_to_first_scale,
                    reversed,
                } => range_projective_parameter_image(
                    parameter,
                    first_range,
                    second_range,
                    second_to_first_scale,
                    *reversed,
                    first_to_second,
                    policy,
                ),
                Self::General {
                    first,
                    second,
                    unresolved,
                } => {
                    let (source, target) = if first_to_second {
                        (first, second)
                    } else {
                        (second, first)
                    };
                    overlap_parameter_on_curve(source, target, parameter, *unresolved, policy)
                }
            }
        })
    }

    /// Map a region cut to the second chart, retaining selected scalar evidence where the
    /// chart permits it.
    pub(crate) fn map_first_to_second_region_parameter(
        &self,
        parameter: &CurveParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        self.map_region_parameter(parameter, first_range, second_range, true, policy)
    }

    /// Recover the matching first-chart cut from a second-chart region parameter,
    /// including reversed overlaps.
    pub(crate) fn map_second_to_first_region_parameter(
        &self,
        parameter: &CurveParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        self.map_region_parameter(parameter, first_range, second_range, false, policy)
    }

    /// Clips one certified shared-image correspondence to two retained local
    /// parameter ranges without globalizing selected-fiber boundaries.
    pub(crate) fn clipped_ranges(
        &self,
        first_overlap: &BezierParameterRange2,
        second_overlap: &BezierParameterRange2,
        first_fragment: &CurveParameterRange2,
        second_fragment: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        let first_overlap_region = CurveParameterRange2::from_bezier_range(first_overlap.clone());
        let second_overlap_region = CurveParameterRange2::from_bezier_range(second_overlap.clone());
        crate::bezier_split::clip_corresponding_parameter_ranges(
            &first_overlap_region,
            &second_overlap_region,
            first_fragment,
            second_fragment,
            policy,
            |parameter| {
                self.map_first_to_second_region_parameter(
                    parameter,
                    first_overlap,
                    second_overlap,
                    policy,
                )
            },
            |parameter| {
                self.map_second_to_first_region_parameter(
                    parameter,
                    first_overlap,
                    second_overlap,
                    policy,
                )
            },
        )
    }

    /// Reuse paired closure endpoints before arithmetic. For retained scalars apply a
    /// compact chart in the current field and check the target range. Promote only when
    /// the direct chart cannot decide.
    fn map_region_parameter(
        &self,
        parameter: &CurveParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        first_to_second: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        crate::policy::classify_result_with_work(|| {
            // The overlap already certifies its paired boundaries. Reuse that
            // incidence before applying a chart map, including for ordinary
            // Bezier roots: rebuilding a zero image over independent exact
            // coefficient fields can lose the very equality retained here.
            let (source_range, target_range) = if first_to_second {
                (first_range, second_range)
            } else {
                (second_range, first_range)
            };
            for (source_endpoint, target_endpoint) in [
                (source_range.start(), target_range.start()),
                (source_range.end(), target_range.end()),
            ] {
                match parameter
                    .cmp_by_refinement(&CurveParameter2::from(source_endpoint.clone()), policy)?
                {
                    Classification::Decided(Ordering::Equal) => {
                        return Ok(Classification::Decided(Some(CurveParameter2::from(
                            target_endpoint.clone(),
                        ))));
                    }
                    // Endpoint reuse is an optimization. If this equality cannot
                    // be decided, the retained chart map may still certify the
                    // image without deciding it.
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Decided(_) | Classification::Uncertain(_) => {}
                }
            }

            if let Some(parameter) = parameter.as_bezier_parameter() {
                let mapped = if first_to_second {
                    self.map_first_to_second(parameter, first_range, second_range, policy)
                } else {
                    self.map_second_to_first(parameter, first_range, second_range, policy)
                }?;
                return Ok(mapped.map(|parameter| parameter.map(CurveParameter2::from)));
            }
            if !parameter.is_retained_scalar() {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }

            let mapped = match self {
                Self::Identity => Classification::Decided(parameter.clone()),
                Self::UnitComplement => Classification::Decided(
                    parameter
                        .unit_complement()?
                        .expect("a retained scalar has a unit-complement chart"),
                ),
                Self::EndpointProjective {
                    second_to_first_scale,
                    reversed,
                } => {
                    let (numerator, denominator) = endpoint_projective_parameter_coefficients(
                        second_to_first_scale,
                        *reversed,
                        first_to_second,
                    );
                    match parameter.projective_image_unbounded(&numerator, &denominator, policy)? {
                        Classification::Decided(parameter) => Classification::Decided(parameter),
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => {
                            return self.map_promoted_region_parameter(
                                parameter,
                                first_range,
                                second_range,
                                first_to_second,
                                policy,
                            );
                        }
                    }
                }
                Self::RangeProjective {
                    second_to_first_scale,
                    reversed,
                } => {
                    let Some((numerator, denominator)) = range_projective_parameter_coefficients(
                        first_range,
                        second_range,
                        second_to_first_scale,
                        *reversed,
                        first_to_second,
                    ) else {
                        return self.map_promoted_region_parameter(
                            parameter,
                            first_range,
                            second_range,
                            first_to_second,
                            policy,
                        );
                    };
                    match parameter.projective_image_unbounded(&numerator, &denominator, policy)? {
                        Classification::Decided(parameter) => Classification::Decided(parameter),
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => {
                            return self.map_promoted_region_parameter(
                                parameter,
                                first_range,
                                second_range,
                                first_to_second,
                                policy,
                            );
                        }
                    }
                }
                Self::General { .. } => {
                    return self.map_promoted_region_parameter(
                        parameter,
                        first_range,
                        second_range,
                        first_to_second,
                        policy,
                    );
                }
            };
            let mapped = decided!(mapped, Ok);
            let target_range = CurveParameterRange2::from_bezier_range(target_range.clone());
            Ok(CurveParameterDomain2::new(&target_range, None)
                .contains_finite_parameter(&mapped, policy)?
                .map(|inside| inside.then_some(mapped)))
        })
    }

    /// Obtain a global Bézier parameter for an indirect cut, apply the requested
    /// direction of the correspondence and return the resulting region parameter or the
    /// original blocker.
    fn map_promoted_region_parameter(
        &self,
        parameter: &CurveParameter2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        first_to_second: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        let parameter = decided!(parameter.promoted_bezier_parameter_complete(policy)?, Ok);
        let mapped = if first_to_second {
            self.map_first_to_second(&parameter, first_range, second_range, policy)
        } else {
            self.map_second_to_first(&parameter, first_range, second_range, policy)
        }?;
        Ok(mapped.map(|parameter| parameter.map(CurveParameter2::from)))
    }
}

impl RationalBezierIntersectionContact2 {
    /// Returns the exact parameter on the first curve.
    pub const fn first_parameter(&self) -> &BezierParameter2 {
        &self.first_parameter
    }

    /// Returns the exact parameter on the second curve.
    pub const fn second_parameter(&self) -> &BezierParameter2 {
        &self.second_parameter
    }

    /// Returns the common point retained by contact replay in either operand order.
    pub const fn point(&self) -> &CurvePoint2 {
        &self.point
    }

    /// Reports a proved transverse contact. A missing proof leaves this flag false.
    pub const fn is_certified_transverse(&self) -> bool {
        self.certified_transverse
    }

    /// Returns the certified sign of the first tangent crossed with the second.
    pub const fn tangent_cross_sign(&self) -> Option<RealSign> {
        self.tangent_cross_sign
    }
}

/// All visits of one rational chart to one supporting-circle point.
/// A geometric uncertainty can remain pending until a pair needs this
/// point. A resource refusal terminates batch preparation.
pub(crate) type CircularPointParameters = Classification<Shared<[BezierParameter2]>>;

/// Exact replay status for rational Bezier resultant candidates.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RationalBezierIntersectionContacts2 {
    /// Replay certified that the finite curve images do not meet.
    NoIntersection,
    /// Every resultant candidate pair was decided and these contacts remain.
    Contacts(
        /// The resolved isolated visits, with both parameters and point evidence.
        Shared<[RationalBezierIntersectionContact2]>,
    ),
    /// Exact shared-component replay certified a positive-length full or
    /// partial shared image and retained both oriented parameter ranges.
    Overlap(
        /// Oriented ranges with paired endpoint membership.
        RationalBezierIntersectionOverlap2,
    ),
    /// The complete set contains both isolated contacts and a positive-length
    /// shared image. This occurs, for example, when overlapping retained
    /// subranges of one non-injective carrier also meet across distinct
    /// branches of that carrier.
    ContactsAndOverlap {
        /// Isolated contacts outside the same-source overlap correspondence.
        contacts: Shared<[RationalBezierIntersectionContact2]>,
        /// Certified positive-length shared image.
        overlap: RationalBezierIntersectionOverlap2,
    },
    /// Some contacts were certified, but at least one candidate comparison
    /// remained unresolved under the exact algebraic comparison budget.
    Incomplete {
        /// Contacts already certified by exact replay.
        contacts: Shared<[RationalBezierIntersectionContact2]>,
        /// Complete unpaired resultant projections retained for later replay.
        candidates: CurveIntersectionCandidates2,
    },
    /// A resultant vanished identically and overlap replay is required.
    DegenerateResultant,
}

impl RationalBezierIntersectionContacts2 {
    /// Publish a completed isolated set. Empty input needs no owner.
    /// A refused shared allocation withholds every contact.
    fn complete(contacts: Vec<RationalBezierIntersectionContact2>) -> Classification<Self> {
        if contacts.is_empty() {
            decided_after_work(Self::NoIntersection)
        } else {
            crate::storage::share_slice(contacts).map(Self::Contacts)
        }
    }

    /// Move one confirmed pair directly into its shared result slice.
    fn single(contact: RationalBezierIntersectionContact2) -> Classification<Self> {
        crate::storage::share_slice([contact]).map(Self::Contacts)
    }

    /// Returns the completely replayed isolated contacts retained by this result.
    pub fn isolated_contacts(&self) -> &[RationalBezierIntersectionContact2] {
        match self {
            Self::Contacts(contacts)
            | Self::Incomplete { contacts, .. }
            | Self::ContactsAndOverlap { contacts, .. } => contacts,
            Self::NoIntersection | Self::Overlap(_) | Self::DegenerateResultant => &[],
        }
    }

    /// Only visits without a certified determinant sign need a later
    /// orientation pass. An empty list needs no tangent polynomial.
    fn needs_tangent_signs(&self) -> bool {
        self.isolated_contacts()
            .iter()
            .any(|contact| contact.tangent_cross_sign.is_none())
    }

    /// Returns the certified positive-length overlap, when present.
    pub const fn overlap(&self) -> Option<&RationalBezierIntersectionOverlap2> {
        match self {
            Self::Overlap(overlap) | Self::ContactsAndOverlap { overlap, .. } => Some(overlap),
            Self::NoIntersection
            | Self::Contacts(_)
            | Self::Incomplete { .. }
            | Self::DegenerateResultant => None,
        }
    }
}

/// Evidence recovered on a common algebraic component. The caller checks for additional
/// branches before treating endpoint pairs as exhaustive.
#[derive(Debug)]
enum RationalBezierSharedComponentReplay {
    /// A common span can transport cuts between the two parameter charts.
    Overlap(
        /// Paired ranges, relative orientation and endpoint inclusion.
        RationalBezierIntersectionOverlap2,
    ),
    /// No shared span was found on the two injective charts. The list
    /// can be empty even though the underlying algebraic component agrees.
    Contacts(
        /// Scalar parameter pairs for endpoint incidences in operand order.
        Vec<(Real, Real)>,
    ),
    /// The attempted correspondences could not describe the whole shared image.
    Unresolved,
}

/// Operands and evidence retained by rational-pair discovery. The enclosing curve
/// intersection caches the complete report after clipping it to the selected domains.
#[derive(Debug)]
pub(crate) struct RationalBezierIntersectionContext {
    /// The original pair or its exact degree-elevated equivalent.
    data: RationalBezierIntersectionContextData,
    /// Policy chosen for discovery and replay of this pair.
    policy: CurveContext,
    /// Qualification consumed while discovering contacts or constructing projections.
    preparation_certainty: crate::CurveCertainty,
}

/// Inputs needed to recover affine contacts and source parameter correspondences.
#[derive(Debug)]
struct RationalBezierIntersectionContextData {
    /// Curve parameterized on the first projection axis.
    first: RationalBezier2,
    /// Curve parameterized on the second projection axis.
    second: RationalBezier2,
    /// Retain precisely the result supplied by the selected discovery path.
    evidence: RationalBezierPairEvidence,
}

/// A native construction may already have paired the parameters. Elimination
/// alone leaves the two projections to be paired in the consuming operation.
#[derive(Debug)]
enum RationalBezierPairEvidence {
    /// The native construction's report, including any unresolved component.
    Contacts(
        /// Paired contacts, overlap evidence or the construction's partial result.
        RationalBezierIntersectionContacts2,
    ),
    /// Projections whose affine images still require comparison.
    Candidates {
        /// Both parameter lists or the disjoint/shared-component elimination outcome.
        projections: CurveIntersectionCandidates2<Shared<[BezierParameter2]>>,
        /// Reuse ordinary replay and its certainty even if a later pair in the batch fails.
        contacts: crate::curve_intersection::IntersectionEvidenceCell<
            RationalBezierIntersectionContacts2,
        >,
    },
}

impl RationalBezierIntersectionContext {
    /// Discover the rational pair without precomputed circular-support evidence.
    pub(crate) fn try_new(
        first: &RationalBezier2,
        second: &RationalBezier2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        Self::try_new_with_circle_relation(first, second, policy, None, None, None)
    }

    /// Reuse a supplied supporting-circle relation and point preimages during preparation.
    /// Record the certainty of the predicates consumed by this discovery.
    pub(crate) fn try_new_with_circle_relation(
        first: &RationalBezier2,
        second: &RationalBezier2,
        policy: &CurveContext,
        circle_relation: Option<&CircleCircleRelation>,
        first_circle_parameters: Option<&[CircularPointParameters]>,
        second_circle_parameters: Option<&[CircularPointParameters]>,
    ) -> ExactCurveResult<Self> {
        let family = CurveFamily2::RationalBezier;
        let op = CurveOperation2::Intersection;
        let prepared = crate::policy::resolve_certified_operation(policy, |policy| {
            let result = first
                .intersection_context_classified(
                    second,
                    policy,
                    circle_relation,
                    first_circle_parameters,
                    second_circle_parameters,
                )
                .map_err(|cause| ExactCurveError::invalid(op, family, cause))?;
            ExactCurveError::decided_for(
                op,
                family,
                crate::policy::classification_after_work(result),
            )
        })?;
        Ok(Self {
            data: prepared.value,
            policy: *policy,
            preparation_certainty: prepared.certainty,
        })
    }

    /// Consume the preparation receipt. Replay any unpaired candidates under the active
    /// work and predicate scope so a later attempt can recover from refused work.
    /// Borrow native and cached reports, including both projection lists
    /// on an incomplete replay. A restricted cold pass owns its temporary
    /// evidence and cannot install it for a less restricted reader.
    pub(crate) fn try_contacts(
        &self,
    ) -> ExactCurveResult<Cow<'_, RationalBezierIntersectionContacts2>> {
        let op = CurveOperation2::Intersection;
        let family = CurveFamily2::RationalBezier;
        if !self.policy.consume_certainty(self.preparation_certainty) {
            return Err(ExactCurveError::blocked(
                op,
                family,
                UncertaintyReason::Unsupported,
            ));
        }
        match &self.data.evidence {
            RationalBezierPairEvidence::Contacts(contacts) => ExactCurveError::decided_for(
                op,
                family,
                decided_after_work(Cow::Borrowed(contacts)),
            ),
            RationalBezierPairEvidence::Candidates {
                projections,
                contacts,
            } => crate::curve_intersection::intersection_evidence(
                contacts,
                &self.policy,
                || [family; 2],
                || {
                    let result = self
                        .data
                        .first
                        .replay_intersection_candidate_set(
                            &self.data.second,
                            projections,
                            &self.policy,
                        )
                        .map_err(|cause| ExactCurveError::invalid(op, family, cause))?;
                    ExactCurveError::decided_for(op, family, result)
                },
            ),
        }
    }

    /// Borrow the two curves in projection order for domain clipping.
    pub(crate) fn curves(&self) -> [&RationalBezier2; 2] {
        [&self.data.first, &self.data.second]
    }

    /// Recover the parameter map for a discovered common image using the original operands.
    pub(crate) fn overlap_parameter_correspondence(
        &self,
        overlap: &RationalBezierIntersectionOverlap2,
    ) -> Classification<RationalBezierOverlapParameterCorrespondence2> {
        RationalBezierOverlapParameterCorrespondence2::for_overlap(
            &self.data.first,
            &self.data.second,
            overlap,
            &self.policy,
        )
    }
}

#[derive(Clone, Debug)]
/// Evaluate one projected parameter on its source curve for Cartesian contact replay.
struct CandidatePointReplay {
    /// Original point construction used when this parameter pair is confirmed.
    evidence: CurvePoint2,
    /// Selected horizontal image used for equality or separation.
    x: AlgebraicRootRepresentation,
    /// Selected vertical image in the same Cartesian frame.
    y: AlgebraicRootRepresentation,
}

/// Projection of an intersection system onto one parameter axis.
/// Pairing and finite-image checks still belong to contact replay.
#[derive(Debug)]
pub(crate) enum ResultantParameterProjection {
    /// No root survives the requested parameter domain.
    Empty,
    /// Ordinary projection can include conjugates of the selected source.
    Parameters(
        /// Candidate roots on the retained axis before source replay.
        Vec<BezierParameter2>,
    ),
    /// Parameters isolated directly in the caller's selected algebraic fiber.
    /// Unlike an ordinary quotient norm, these need no conjugate-root replay.
    SelectedParameters(
        /// Roots isolated with the original coefficient selections in force.
        Vec<BezierParameter2>,
    ),
    /// The projection vanishes identically and cannot isolate a finite list.
    Degenerate,
}

/// Degree bound for the first elimination attempt. A degree refusal can continue with
/// the uncapped solver.
const MAX_RATIONAL_INTERSECTION_RESULTANT_DEGREE: usize = 128;
/// Requested binary precision for isolating projected roots. This target does not
/// bound total elimination work.
const RATIONAL_INTERSECTION_RESULTANT_PRECISION: i32 = -128;
/// Above this degree, evaluate an uncached point in Bernstein form to avoid retaining
/// a new power basis.
const MAX_RETAINED_EVALUATION_POWER_DEGREE: usize = 256;

/// Project onto the chosen parameter and retry a degree-bound refusal with the
/// continuation configuration. Preserve other solver outcomes.
fn resultant_rational_parametric_curve_intersection_complete(
    first: &RationalParametricCurve2,
    second: &RationalParametricCurve2,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionResultantReport {
    let report =
        resultant_rational_parametric_curve_intersection(first, second, retained_parameter, config);
    continue_resultant_after_degree_bound(report, config, |config| {
        resultant_rational_parametric_curve_intersection(first, second, retained_parameter, config)
    })
}

/// Remove the universal `s - t` factor from both homogeneous coordinate equalities.
/// Residual roots still require replay away from the diagonal.
fn rational_self_intersection_residual_system(
    basis: &RationalParametricCurve2,
) -> Classification<[BivariatePolynomial; 2]> {
    let diagonal = decided!(crate::storage::bivariate_rows(
        [&[Real::zero(), Real::one()][..], &[Real::from(-1_i8)]].into_iter()
    ));
    let x = decided!(bivariate_determinant(
        &basis.x_numerator,
        &basis.weight,
        &basis.x_numerator,
        &basis.weight,
    ));
    let y = decided!(bivariate_determinant(
        &basis.y_numerator,
        &basis.weight,
        &basis.y_numerator,
        &basis.weight,
    ));
    divide_parameter_diagonal(&x, &y, &diagonal)
}

/// Remove the same-parameter component from both coordinate equations.
/// A failed exact division leaves the residual system unsupported.
/// Work exhaustion or a refused coefficient row prevents either quotient from being used.
fn divide_parameter_diagonal(
    x: &BivariatePolynomial,
    y: &BivariatePolynomial,
    diagonal: &BivariatePolynomial,
) -> Classification<[BivariatePolynomial; 2]> {
    crate::policy::classify_with_work(|| {
        let Some(x) = decided!(crate::policy::optional_predicate(
            x.exact_quotient(diagonal)
        )) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        decided!(decided_after_work(()));
        let Some(y) = decided!(crate::policy::optional_predicate(
            y.exact_quotient(diagonal)
        )) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        Classification::Decided([x, y])
    })
}

/// Form `x₁(t)y₂(s) - y₁(t)x₂(s)` in ascending powers, treating absent coefficients as
/// zero. Propagate storage or work refusal before publishing the matrix.
fn bivariate_determinant(
    first_x: &[Real],
    first_y: &[Real],
    second_x: &[Real],
    second_y: &[Real],
) -> Classification<BivariatePolynomial> {
    decided!(decided_after_work(()));
    let first_coefficient_count = first_x.len().max(first_y.len());
    let second_coefficient_count = second_x.len().max(second_y.len());
    let mut coefficients = decided!(crate::storage::workspace(first_coefficient_count));
    for first_power in 0..first_coefficient_count {
        decided!(decided_after_work(()));
        let mut row = decided!(crate::storage::workspace(second_coefficient_count));
        let first_x = first_x.get(first_power).cloned().unwrap_or_else(Real::zero);
        let first_y = first_y.get(first_power).cloned().unwrap_or_else(Real::zero);
        for second_power in 0..second_coefficient_count {
            let second_x = second_x
                .get(second_power)
                .cloned()
                .unwrap_or_else(Real::zero);
            let second_y = second_y
                .get(second_power)
                .cloned()
                .unwrap_or_else(Real::zero);
            row.push(&first_x * second_y - &first_y * second_x);
        }
        coefficients.push(row);
    }
    decided_after_work(BivariatePolynomial::new(coefficients))
}

/// Divide both homogeneous equalities by the certified correspondence
/// `D(t)u − N(t)` between the two charts. Exact division is required.
/// Other visits to the same point can survive even inside the overlap.
fn rational_correspondence_residual_system(
    first: &RationalBezier2,
    second: &RationalBezier2,
    correspondence: &BivariatePolynomial,
) -> CurveResult<Classification<[BivariatePolynomial; 2]>> {
    let first_basis = first.homogeneous_power_basis()?;
    let second_basis = second.homogeneous_power_basis()?;
    let x = decided!(
        bivariate_determinant(
            &first_basis.x_numerator,
            &first_basis.weight,
            &second_basis.x_numerator,
            &second_basis.weight,
        ),
        Ok
    );
    let y = decided!(
        bivariate_determinant(
            &first_basis.y_numerator,
            &first_basis.weight,
            &second_basis.y_numerator,
            &second_basis.weight,
        ),
        Ok
    );
    Ok(divide_parameter_diagonal(&x, &y, correspondence))
}

/// Project residuals onto both unit charts. An empty projection excludes contacts even
/// when the other degenerates. Two finite projections still need pairing.
fn project_rational_residual_system(
    equations: &[BivariatePolynomial; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<CurveIntersectionCandidates2>> {
    let project = |parameter| {
        resultant_parameter_projection(
            resultant_bivariate_polynomial_system_complete(
                &equations[0],
                &equations[1],
                parameter,
                CurveIntersectionResultantConfig {
                    min_precision: RATIONAL_INTERSECTION_RESULTANT_PRECISION,
                    max_resultant_degree: MAX_RATIONAL_INTERSECTION_RESULTANT_DEGREE,
                },
            ),
            CurveParameterDomain2::new(&CurveParameterRange2::unit(), None),
            policy,
        )
    };
    let first = decided!(project(CurveResultantParameter::First)?, Ok);
    let second = decided!(project(CurveResultantParameter::Second)?, Ok);
    Ok(Classification::Decided(match (first, second) {
        (ResultantParameterProjection::Empty, _) | (_, ResultantParameterProjection::Empty) => {
            CurveIntersectionCandidates2::NoIntersection
        }
        (ResultantParameterProjection::Degenerate, _)
        | (_, ResultantParameterProjection::Degenerate) => {
            CurveIntersectionCandidates2::DegenerateResultant
        }
        (
            ResultantParameterProjection::Parameters(first_parameters)
            | ResultantParameterProjection::SelectedParameters(first_parameters),
            ResultantParameterProjection::Parameters(second_parameters)
            | ResultantParameterProjection::SelectedParameters(second_parameters),
        ) => CurveIntersectionCandidates2::Candidates {
            first_parameters,
            second_parameters,
        },
    }))
}

/// Exclude systems with a certified nonzero constant, remove certified rootless
/// factors and use exchange symmetry to share one axis projection.
fn project_symmetric_self_intersection_system(
    equations: &[BivariatePolynomial; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<ResultantParameterProjection>> {
    // A projective line's off-diagonal coordinate difference is a nonzero
    // constant. It excludes every contact, including
    // when the other coordinate equation vanishes identically. A degenerate
    // resultant for that pair must not erase this simpler exact proof.
    for equation in equations {
        if let [row] = equation.coefficients.as_slice()
            && let [constant] = row.as_slice()
            && is_zero(constant, &policy.strict_counterpart()) == Some(false)
        {
            return Ok(Classification::Decided(ResultantParameterProjection::Empty));
        }
    }
    // Degree elevation and projective parameter changes can leave common
    // homogeneous factors in both residual equations after the diagonal is
    // removed. Their rootless fibers do not describe self-contacts. Saturate
    // only with the shared algebraic domain certificate, preserving every
    // genuine component and the original parameter chart for replay.
    let primitive = decided!(
        hypersolve::saturate_rootless_bivariate_axis_factors(
            equations,
            [[&Real::zero(), &Real::one()]; 2],
        ),
        Ok
    );
    let equations = primitive.as_ref().unwrap_or(equations);
    let report = resultant_bivariate_polynomial_system_complete(
        &equations[0],
        &equations[1],
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig {
            min_precision: RATIONAL_INTERSECTION_RESULTANT_PRECISION,
            max_resultant_degree: MAX_RATIONAL_INTERSECTION_RESULTANT_DEGREE,
        },
    );
    // Both axes have the same unit domain. The symmetric residual system
    // shares one resultant and one set of exact parameter-root certificates.
    let polynomial = match resultant_parameter_polynomial(report, policy)? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => {
            return Ok(Classification::Decided(
                ResultantParameterProjection::Degenerate,
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(polynomial
        .isolate_unit_interval_roots_with_policy(policy)?
        .map(|parameters| {
            if parameters.is_empty() {
                ResultantParameterProjection::Empty
            } else {
                ResultantParameterProjection::Parameters(parameters)
            }
        }))
}

/// Evaluate both tangents on independent parameters of the same span for off-diagonal
/// self-contact replay.
fn rational_tangent_cross_polynomial(
    basis: &RationalParametricCurve2,
) -> Classification<BivariatePolynomial> {
    rational_pair_tangent_cross_polynomial(basis, basis)
}

/// Build the bivariate determinant of the two homogeneous tangent numerators. On finite
/// charts its sign is the orientation of the two derivatives since each denominator is
/// squared.
fn rational_pair_tangent_cross_polynomial(
    first: &RationalParametricCurve2,
    second: &RationalParametricCurve2,
) -> Classification<BivariatePolynomial> {
    decided!(decided_after_work(()));
    let first_tangent_x = decided!(rational_coordinate_tangent_numerator(
        &first.x_numerator,
        &first.weight
    ));
    let first_tangent_y = decided!(rational_coordinate_tangent_numerator(
        &first.y_numerator,
        &first.weight
    ));
    let second_tangent_x = decided!(rational_coordinate_tangent_numerator(
        &second.x_numerator,
        &second.weight
    ));
    let second_tangent_y = decided!(rational_coordinate_tangent_numerator(
        &second.y_numerator,
        &second.weight
    ));
    bivariate_determinant(
        &first_tangent_x,
        &first_tangent_y,
        &second_tangent_x,
        &second_tangent_y,
    )
}

/// Form `N′W − NW′` for the coordinate `N/W`. The sign determines
/// direction wherever the weight is nonzero. Propagate dimension failure.
fn rational_coordinate_tangent_numerator(
    numerator: &[Real],
    weight: &[Real],
) -> Classification<Vec<Real>> {
    let numerator_derivative = decided!(derivative_power_polynomial(numerator));
    let weight_derivative = decided!(derivative_power_polynomial(weight));
    quotient::bilinear(
        &numerator_derivative,
        numerator,
        &weight_derivative,
        weight,
        false,
    )
}

/// Differentiate ascending powers, returning a single zero for a constant
/// or empty input. Preserve reservation failure before scaling coefficients.
pub(crate) fn derivative_power_polynomial(coefficients: &[Real]) -> Classification<Vec<Real>> {
    let mut derivative = decided!(crate::storage::workspace(
        coefficients.len().saturating_sub(1).max(1)
    ));
    if coefficients.len() <= 1 {
        derivative.push(Real::zero());
    }
    for (power, coefficient) in coefficients.iter().enumerate().skip(1) {
        let Ok(power) = u64::try_from(power) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        derivative.push(Real::from(power) * coefficient);
    }
    decided_after_work(derivative)
}

/// Enrich previously ordered self-contact pairs with tangent orientation. The caller has
/// removed the diagonal and the swapped copy.
fn retain_unordered_rational_self_contacts(
    replayed: RationalBezierIntersectionContacts2,
    basis: &RationalParametricCurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
    if !replayed.needs_tangent_signs() {
        return Ok(decided_after_work(replayed));
    }
    let tangent_cross = decided!(rational_tangent_cross_polynomial(basis), Ok);
    retain_rational_contact_tangent_cross_signs(replayed, &tangent_cross, policy)
}

/// Attach missing tangent-cross signs to replayed isolated contacts. Preserve
/// any previously proved signs, including zero. An inconclusive box leaves the sign optional. A denied
/// refinement stops the classification before any partial list is returned.
fn retain_rational_contact_tangent_cross_signs(
    replayed: RationalBezierIntersectionContacts2,
    tangent_cross: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
    let retain = |contacts: &Shared<[RationalBezierIntersectionContact2]>|
     -> CurveResult<Classification<Shared<[RationalBezierIntersectionContact2]>>> {
        let mut retained = decided!(crate::storage::workspace(contacts.len()), Ok);
        for contact in contacts.iter() {
            if contact.tangent_cross_sign.is_some() {
                retained.push(contact.clone());
                continue;
            }
            let tangent_cross_sign = decided!(
                crate::bezier_offset::bivariate_parameter_pair_strict_sign_by_refinement(
                    tangent_cross,
                    &contact.first_parameter,
                    &contact.second_parameter,
                    policy,
                )?, Ok
            );
            let mut contact = contact.clone();
            contact.certified_transverse |= matches!(
                tangent_cross_sign,
                Some(RealSign::Positive | RealSign::Negative)
            );
            contact.tangent_cross_sign = tangent_cross_sign;
            retained.push(contact);
        }
        Ok(crate::storage::share_slice(retained))
    };
    let result = match replayed {
        RationalBezierIntersectionContacts2::Contacts(contacts) => match retain(&contacts)? {
            Classification::Decided(contacts) if contacts.is_empty() => {
                RationalBezierIntersectionContacts2::NoIntersection
            }
            Classification::Decided(contacts) => {
                RationalBezierIntersectionContacts2::Contacts(contacts)
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        },
        RationalBezierIntersectionContacts2::Incomplete {
            contacts,
            candidates,
        } => match retain(&contacts)? {
            Classification::Decided(contacts) => RationalBezierIntersectionContacts2::Incomplete {
                contacts,
                candidates,
            },
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        },
        RationalBezierIntersectionContacts2::ContactsAndOverlap { contacts, overlap } => {
            match retain(&contacts)? {
                Classification::Decided(contacts) => {
                    RationalBezierIntersectionContacts2::ContactsAndOverlap { contacts, overlap }
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        result => result,
    };
    Ok(Classification::Decided(result))
}

/// Append further isolated visits to resolved or partial contact lists, retaining
/// unpaired candidates and any existing mixed overlap. Pure overlap and degenerate-
/// resultant reports pass through unchanged.
/// Refusal of either the combined buffer or its owner blocks the entire append.
fn append_complete_rational_contacts(
    mut replayed: RationalBezierIntersectionContacts2,
    mut additional: Vec<RationalBezierIntersectionContact2>,
) -> Classification<RationalBezierIntersectionContacts2> {
    use RationalBezierIntersectionContacts2::*;
    if !additional.is_empty() {
        match &mut replayed {
            NoIntersection => return RationalBezierIntersectionContacts2::complete(additional),
            Contacts(contacts)
            | Incomplete { contacts, .. }
            | ContactsAndOverlap { contacts, .. } => {
                let appended = additional.len();
                decided!(crate::storage::reserve_for_append(
                    &mut additional,
                    contacts.len()
                ));
                additional.extend_from_slice(contacts);
                additional.rotate_left(appended);
                *contacts = decided!(crate::storage::share_slice(additional));
            }
            Overlap(_) | DegenerateResultant => {}
        }
    }
    decided_after_work(replayed)
}

/// Prove a property by either coordinate, trying the horizontal axis first.
/// A positive proof can resolve an ordinary uncertainty on the other axis.
/// A work or storage refusal ends the search even after a prior uncertainty.
pub(crate) fn prove_on_either_axis(
    mut proof: impl FnMut(Axis2) -> CurveResult<Classification<bool>>,
) -> CurveResult<Classification<bool>> {
    let mut uncertainty = None;
    for axis in [Axis2::X, Axis2::Y] {
        match crate::policy::classify_result_with_work(|| proof(axis))? {
            Classification::Decided(true) => return Ok(Classification::Decided(true)),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                uncertainty.get_or_insert(reason);
            }
        }
    }
    Ok(uncertainty.map_or(Classification::Decided(false), Classification::Uncertain))
}

impl PartialEq for RationalBezier2 {
    /// Compare shared storage or the full ordered homogeneous net. Equivalent
    /// images can differ under rescaling or parameter reversal.
    fn eq(&self, other: &Self) -> bool {
        Shared::ptr_eq(&self.data, &other.data)
            || self.homogeneous_controls() == other.homogeneous_controls()
    }
}

/// Copy a complete control or weight row in the supplied traversal order.
/// Reserve all slots before cloning the first entry.
fn copy_control_row<'a, T: Clone + 'a>(
    entries: impl IntoIterator<Item = &'a T, IntoIter: ExactSizeIterator>,
) -> CurveResult<Vec<T>> {
    let entries = entries.into_iter();
    let Classification::Decided(mut row) = crate::storage::workspace(entries.len()) else {
        return Err(CurveError::StorageUnavailable);
    };
    row.extend(entries.cloned());
    Ok(row)
}

/// Embed a weighted quadratic in the same unit chart without normalizing
/// its weights. Keep the original span available for reuse or retry.
impl TryFrom<&RationalQuadraticBezier2> for RationalBezier2 {
    /// Storage or work refusal, or failure to validate the affine net.
    type Error = CurveError;

    /// Copy the three controls and weights in Bernstein order, sharing any
    /// retained implicit equation and its circle witnesses. The new span
    /// starts a fresh lineage. A pole inside the chart remains a pole.
    ///
    /// # Errors
    ///
    /// Returns [`CurveError::StorageUnavailable`] if a row or shared owner
    /// cannot be reserved. Interrupted work returns
    /// [`CurveError::UncertainFiniteCurveProjection`]. Validation rejects
    /// a known zero weight. No partial chart is returned.
    ///
    /// ```
    /// use hypercurve::{Point2, RationalBezier2, RationalQuadraticBezier2, Real};
    /// # fn main() -> hypercurve::CurveResult<()> {
    /// let span = RationalQuadraticBezier2::try_unit_end_weights(
    ///     Point2::from_values(0, 0), Point2::from_values(1, 1),
    ///     Point2::from_values(2, 0), Real::from(2),
    /// )?;
    /// let general = RationalBezier2::try_from(&span)?;
    /// assert_eq!(general.start(), span.start());
    /// assert_eq!(general.homogeneous_controls()[1].weight(), &Real::from(2));
    /// # Ok(())
    /// # }
    /// ```
    fn try_from(curve: &RationalQuadraticBezier2) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let control_points = copy_control_row(curve.control_points())?;
            let weights = copy_control_row(curve.weights())?;
            let implicit_quadratic_conic = curve.retained_implicit_quadratic_conic().cloned();
            let circular_conic = curve.retained_circular_conic().cloned();
            match implicit_quadratic_conic {
                Some(implicit_quadratic_conic) => {
                    Self::try_new(control_points, weights).map(|curve| {
                        curve
                            .with_implicit_quadratic_conic(implicit_quadratic_conic, circular_conic)
                    })
                }
                None => Self::try_new(control_points, weights),
            }
        })
    }
}

mod circle_incidence;
mod intersections;
mod parameter_images;
use parameter_images::*;
pub(crate) use parameter_images::{
    RationalParameterImageMap2, exact_contact_point_evidence, rational_parameter_image_matches,
};

impl RationalBezier2 {
    /// Test whether both handles use the very same control and cache storage.
    pub(crate) fn shares_retained_data(&self, other: &Self) -> bool {
        Shared::ptr_eq(&self.data, &other.data)
    }

    /// Borrow the source conic equation if already established for this lineage.
    pub(crate) fn retained_implicit_quadratic_conic(&self) -> Option<&Shared<[Real; 6]>> {
        self.data.lineage.root.implicit_quadratic_conic.get()
    }

    /// Borrow the original circle certificate without trying to recognize a new one.
    pub(crate) fn retained_circular_conic(
        &self,
    ) -> Option<&Shared<crate::rational_bezier::RationalQuadraticCircle2>> {
        self.data.lineage.root.circular_conic.get()
    }

    /// Embed the quadratic’s Bernstein controls at unit weight, retaining
    /// any certified finite line and its directed parent support.
    pub(crate) fn try_from_quadratic(curve: &crate::QuadraticBezier2) -> CurveResult<Self> {
        let controls = copy_control_row(curve.control_points())?;
        let weights = copy_control_row([&Real::one(); 3])?;
        match curve.retained_exact_line_image() {
            Some(line) => Self::try_new_with_exact_line_image(controls, weights, line.clone()),
            None => Self::try_new(controls, weights),
        }
    }

    /// A missing rational specialization permits another geometric proof.
    /// Propagate resource refusal before searching for another witness.
    pub(crate) fn optional_from_subcurve(curve: &BezierSubcurve2) -> Classification<Option<Self>> {
        crate::policy::optional_coordinate_proof(
            Self::try_from_subcurve(curve).map(Classification::Decided),
        )
    }

    /// Preserve the parameter and degree of each native Bézier family in
    /// homogeneous coordinates. Polynomial controls acquire unit weights.
    pub(crate) fn try_from_subcurve(curve: &BezierSubcurve2) -> CurveResult<Self> {
        match curve {
            BezierSubcurve2::Quadratic(curve) => Self::try_from_quadratic(curve),
            BezierSubcurve2::Cubic(curve) => Self::try_new(
                copy_control_row(curve.control_points())?,
                copy_control_row([&Real::one(); 4])?,
            ),
            BezierSubcurve2::RationalQuadratic(curve) => Self::try_from(curve),
            BezierSubcurve2::Rational(curve) => Ok(curve.clone()),
        }
    }

    /// Retain at least two affine controls and one weight per control.
    /// Reject known zero weights. Mixed signs can produce interior poles,
    /// so evaluation still checks the denominator. Refusal of the shared
    /// lineage, homogeneous control buffer or shared span returns
    /// [`CurveError::StorageUnavailable`]. Scalar operations may allocate
    /// separately.
    pub fn try_new(control_points: Vec<Point2>, weights: Vec<Real>) -> CurveResult<Self> {
        Self::from_affine_controls(control_points, weights, None, None)
    }

    /// Validate the controls and weights in a fresh unit chart, taking the
    /// caller’s exact segment as evidence of the straight image.
    pub(crate) fn try_new_with_exact_line_image(
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        exact_line_image: LineSeg2,
    ) -> CurveResult<Self> {
        Self::from_affine_controls(control_points, weights, None, Some(exact_line_image))
    }

    /// Attaches a certified implicit support without rebuilding controls.
    pub(crate) fn with_implicit_quadratic_conic(
        self,
        implicit_quadratic_conic: Shared<[Real; 6]>,
        circular_conic: Option<Shared<crate::rational_bezier::RationalQuadraticCircle2>>,
    ) -> Self {
        let _ = self
            .data
            .lineage
            .root
            .implicit_quadratic_conic
            .set(implicit_quadratic_conic);
        if let Some(circle) = circular_conic {
            let _ = self.data.lineage.root.circular_conic.set(circle);
        }
        self
    }

    /// Require at least two controls, a matching weight per point, and no known zero
    /// weight. Store the affine net beside its homogeneous image. Interior poles
    /// depend on the denominator polynomial and are checked at use.
    /// Only a restriction supplies a lineage. Validate the inputs before
    /// reserving a new root for an independent chart.
    fn from_affine_controls(
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        lineage: Option<RationalBezierLineage>,
        exact_line_image: Option<LineSeg2>,
    ) -> CurveResult<Self> {
        if control_points.len() < 2 || control_points.len() != weights.len() {
            return Err(CurveError::InvalidRationalBezier);
        }
        if weights
            .iter()
            .any(|weight| weight.zero_status() == ZeroKnowledge::Zero)
        {
            return Err(CurveError::ZeroRationalBezierWeight);
        }
        let lineage = match lineage {
            Some(lineage) => lineage,
            None => RationalBezierLineage::fresh()?,
        };
        let endpoints = [
            control_points[0].clone(),
            control_points[control_points.len() - 1].clone(),
        ];
        let Classification::Decided(controls) =
            HomogeneousControl2::lift_affine_net(&control_points, &weights)
        else {
            return Err(CurveError::StorageUnavailable);
        };
        let curve =
            RationalBezierData::new(controls, endpoints, lineage, exact_line_image).share()?;
        let _ = curve.data.affine_control_points.set(control_points);
        Ok(curve)
    }

    /// Constructs a rational Bezier from exact homogeneous Bernstein controls.
    /// Only the two finite endpoints are projected; interior weights may be zero.
    /// Refusing the root or span allocation blocks construction without
    /// publishing a partial curve.
    pub fn from_homogeneous_controls(
        controls: Vec<HomogeneousControl2>,
    ) -> crate::ExactCurveResult<Self> {
        Self::from_homogeneous_controls_with_policy(controls, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Construction,
                    crate::CurveFamily2::RationalBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Construction,
                    crate::CurveFamily2::RationalBezier,
                    value,
                )
            })
    }

    /// [`Self::from_homogeneous_controls`] under an explicit predicate policy.
    pub(crate) fn from_homogeneous_controls_with_policy(
        controls: Vec<HomogeneousControl2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        from_homogeneous(
            controls,
            RationalBezierLineage::fresh()?,
            &policy.strict_counterpart(),
        )
    }

    /// Returns the polynomial degree of the homogeneous Bernstein curve.
    pub fn degree(&self) -> usize {
        self.homogeneous_controls().len() - 1
    }

    /// Borrow the authored controls or strictly project the homogeneous net.
    /// A proved zero weight gives `Ok(None)` even if the curve itself is
    /// finite. The homogeneous controls remain authoritative.
    ///
    /// An undecided division, work limit or refused allocation blocks
    /// classification with its original reason. Only complete views are
    /// cached, so failed projections can be retried on the same curve.
    /// With one strict weight sign the convex hull encloses the unit
    /// chart. A pole-free curve with mixed weights can leave that hull.
    pub fn affine_control_points(&self) -> ExactCurveResult<Option<&[Point2]>> {
        affine_control_view(
            crate::CurveFamily2::RationalBezier,
            self.project_affine_controls(),
        )
    }

    /// Project the full net under strict predicates before caching it. Keep
    /// a storage refusal distinct from an interior control at infinity so a
    /// native span consumer can decide whether specialization may be skipped.
    pub(crate) fn project_affine_controls(&self) -> Classification<&[Point2]> {
        project_control_net(
            self.homogeneous_controls(),
            &self.data.affine_control_points,
        )
    }

    /// Borrow the line whose normalized affine parameterization was preserved by construction.
    pub(crate) fn retained_exact_line_image(&self) -> Option<&LineSeg2> {
        self.data.exact_line_image.as_ref()
    }

    /// Reuse a retained line or recognize a unit-weight segment, including a quadratic
    /// with the exact midpoint control. Collinearity alone does not establish this parameter map.
    pub(crate) fn exact_linear_parameterization_line(&self) -> Option<LineSeg2> {
        if let Some(line) = self.retained_exact_line_image() {
            return Some(line.clone());
        }
        if self.weights().any(|weight| weight != &Real::one()) {
            return None;
        }
        let line = LineSeg2::try_new(self.start().clone(), self.end().clone()).ok()?;
        match self.degree() {
            1 => Some(line),
            2 => {
                let half =
                    (Real::one() / Real::from(2_i8)).expect("two is a nonzero exact denominator");
                // All weights are one, so the middle numerators are affine.
                let middle = &self.homogeneous_controls()[1];
                Point2::coordinates_match(
                    [middle.x(), middle.y()],
                    line.coordinates_at(half).each_ref(),
                )
                .then_some(line)
            }
            _ => None,
        }
    }

    /// Borrow the exact Bernstein weights in control order without allocating
    /// or projecting the controls. Interior zero and negative weights remain
    /// visible even on charts whose denominator never vanishes.
    pub fn weights(&self) -> impl DoubleEndedIterator<Item = &Real> + ExactSizeIterator + Clone {
        self.homogeneous_controls()
            .iter()
            .map(HomogeneousControl2::weight)
    }

    /// Returns the exact parameter range in the root curve's source domain.
    pub fn source_parameter_range(&self) -> &ParamRange {
        &self.data.lineage.range
    }

    /// Elevates this rational Bezier exactly to `target_degree`.
    ///
    /// Elevation is performed in homogeneous Bernstein coordinates. Repeated
    /// calls and clones reuse every intermediate elevated degree. The public
    /// parameterization and retained source lineage are unchanged. A lower degree
    /// is invalid. An unaddressable control net or cache table returns
    /// `StorageUnavailable` before intermediate degrees are computed. For
    /// addressable targets the retained control count grows quadratically
    /// in the target degree for a fixed source. A refused reservation or
    /// shared work denial blocks the request. Retry reuses completed
    /// degrees only, with no failed result retained. A complete quadratic
    /// also needs storage for its original homogeneous parameter frame.
    /// Refusal blocks elevation before any higher degree is cached.
    /// The shared scope
    /// is polled without charging a root refinement or promotion.
    pub fn elevated_to_degree(&self, target_degree: usize) -> ExactCurveResult<Self> {
        let source_degree = self.degree();
        if target_degree < source_degree {
            return Err(ExactCurveError::invalid(
                CurveOperation2::DegreeElevation,
                CurveFamily2::RationalBezier,
                CurveError::InvalidDegreeElevation,
            ));
        }
        let check_work = || {
            ExactCurveError::decided_for(
                CurveOperation2::DegreeElevation,
                CurveFamily2::RationalBezier,
                decided_after_work(()),
            )
        };
        check_work()?;
        if target_degree == source_degree {
            return Ok(self.clone());
        }
        let elevation_count = target_degree - source_degree;
        // A degree-d control net has d+1 entries. Compare d directly to
        // the maximum length so even usize::MAX needs no addition.
        if target_degree >= (isize::MAX as usize) / size_of::<HomogeneousControl2>()
            || std::alloc::Layout::array::<Self>(elevation_count).is_err()
        {
            return Err(ExactCurveError::blocked(
                CurveOperation2::DegreeElevation,
                CurveFamily2::RationalBezier,
                UncertaintyReason::StorageUnavailable,
            ));
        }
        if source_degree == 2 {
            self.retain_quadratic_conic_parameter_frame(&CurveContext::STRICT)
                .map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::DegreeElevation,
                        CurveFamily2::RationalBezier,
                        cause,
                    )
                })?;
        }
        let elevations = self
            .data
            .degree_elevations
            .get_or_init(|| Mutex::new(Vec::new()));
        let mut retained = elevations
            .lock()
            .expect("rational Bézier degree elevation cache mutex poisoned");
        // Selecting the preceding degree and publishing its successor form
        // one transaction. Concurrent clones must not append the same degree
        // twice and shift the meaning of every later cache index.
        check_work()?;
        while retained.len() < elevation_count {
            retained.try_reserve(1).map_err(|_| {
                ExactCurveError::blocked(
                    CurveOperation2::DegreeElevation,
                    CurveFamily2::RationalBezier,
                    UncertaintyReason::StorageUnavailable,
                )
            })?;
            let elevated = retained.last().unwrap_or(self).elevate_once_uncached()?;
            check_work()?;
            retained.push(elevated);
        }
        Ok(retained[elevation_count - 1].clone())
    }

    /// Elevate the homogeneous net by one degree and carry its endpoints, parameter
    /// lineage and any line witness into the successor owned by the elevation cache.
    fn elevate_once_uncached(&self) -> ExactCurveResult<Self> {
        let error = |cause| {
            ExactCurveError::invalid(
                CurveOperation2::DegreeElevation,
                CurveFamily2::RationalBezier,
                cause,
            )
        };
        let homogeneous =
            elevate_homogeneous_controls_once(self.homogeneous_controls()).map_err(error)?;
        RationalBezierData::new(
            homogeneous,
            self.data.endpoints.clone(),
            self.data.lineage.clone(),
            self.data.exact_line_image.clone(),
        )
        .share()
        .map_err(error)
    }

    /// Returns the exact start point.
    pub fn start(&self) -> &Point2 {
        &self.data.endpoints[0]
    }

    /// Returns the exact end point.
    pub fn end(&self) -> &Point2 {
        &self.data.endpoints[1]
    }

    /// Evaluate a finite point on the closed unit interval. The endpoints reuse
    /// their stored coordinates. Interior queries use the shared power basis
    /// where available. For high degrees, a first point query can evaluate
    /// the Bernstein net directly to avoid expanding the powers.
    ///
    /// An unresolved domain or projection returns the evaluation blocker,
    /// including a zero homogeneous denominator at the requested parameter.
    /// A refused coordinate allocation reports [`UncertaintyReason::StorageUnavailable`].
    pub fn point_at(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_with_policy(parameter, &crate::policy::principal_context())
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        match self.point_at_classified(parameter, policy) {
            Classification::Decided(point) => Ok(point),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                CurveFamily2::RationalBezier,
                reason,
            )),
        }
    }

    /// Evaluate a finite point after certifying membership in the closed unit
    /// interval. Preserve the projection classification for points inside it.
    pub(crate) fn point_at_classified(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<Point2> {
        if in_closed_unit_interval(parameter, policy) != Some(true) {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        }
        self.point_at_affine_classified(parameter, policy)
    }

    /// Evaluates any finite affine parameter without imposing the authored
    /// unit-domain restriction.
    ///
    /// Callers must separately prove that the parameter belongs to the
    /// intended pole-partitioned projective cell. Projection still rejects a
    /// zero or undecidable homogeneous weight, so this cannot turn a point at
    /// infinity into affine geometry.
    pub(crate) fn point_at_affine_classified(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<Point2> {
        if parameter.zero_status() == ZeroKnowledge::Zero {
            return Classification::Decided(self.start().clone());
        }
        if (Real::one() - parameter).zero_status() == ZeroKnowledge::Zero {
            return Classification::Decided(self.end().clone());
        }
        if self.degree() > MAX_RETAINED_EVALUATION_POWER_DEGREE
            && self.data.homogeneous_power_basis.get().is_none()
        {
            return match self.homogeneous_bernstein_value(parameter, policy) {
                Classification::Decided(point) => {
                    project_homogeneous(&point.weight, || [&point.x, &point.y], policy)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            };
        }
        let power_basis = decided!(self.classified_power_basis());
        project_homogeneous(
            &Real::eval_poly(&power_basis.weight, parameter),
            || {
                [
                    Real::eval_poly(&power_basis.x_numerator, parameter),
                    Real::eval_poly(&power_basis.y_numerator, parameter),
                ]
            },
            policy,
        )
    }

    /// Accumulate homogeneous controls by the consecutive Bernstein basis ratio.
    /// An unresolved division uses de Casteljau interpolation. Projection and its pole
    /// check belong to the caller.
    fn homogeneous_bernstein_value(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<HomogeneousControl2> {
        if is_zero(parameter, policy) == Some(true) {
            return Classification::Decided(self.homogeneous_controls()[0].clone());
        }
        let one_minus_parameter = Real::one() - parameter;
        if is_zero(&one_minus_parameter, policy) == Some(true) {
            return Classification::Decided(
                self.homogeneous_controls()
                    .last()
                    .expect("validated rational Bezier has controls")
                    .clone(),
            );
        }
        if is_zero(&one_minus_parameter, policy) != Some(false) {
            return self.homogeneous_de_casteljau_value(parameter);
        }
        let Ok(parameter_ratio) = parameter / &one_minus_parameter else {
            return self.homogeneous_de_casteljau_value(parameter);
        };
        let mut basis = real_nonnegative_integer_power(&one_minus_parameter, self.degree());
        let controls = self.homogeneous_controls();
        let mut value = controls[0].scaled(&basis);
        for (index, control) in controls.iter().enumerate().skip(1) {
            let Ok(numerator) = u64::try_from(self.degree() - index + 1) else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            let Ok(denominator) = u64::try_from(index) else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            basis = basis * &parameter_ratio * Real::from(numerator);
            let Ok(next_basis) = basis / Real::from(denominator) else {
                return self.homogeneous_de_casteljau_value(parameter);
            };
            basis = next_basis;
            value.add_scaled(control, &basis);
        }
        Classification::Decided(value)
    }

    /// Interpolate the projective net in a single work vector. The recurrence uses
    /// quadratically many interpolations and performs no affine division.
    fn homogeneous_de_casteljau_value(
        &self,
        parameter: &Real,
    ) -> Classification<HomogeneousControl2> {
        let mut level = self.homogeneous_controls().to_vec();
        let one_minus_parameter = Real::one() - parameter;
        for next_len in (1..level.len()).rev() {
            for index in 0..next_len {
                level[index] = level[index].lerp_with_complement(
                    &level[index + 1],
                    parameter,
                    &one_minus_parameter,
                );
            }
        }
        Classification::Decided(level.remove(0))
    }

    /// Evaluates the exact affine derivative with respect to the Bezier parameter.
    pub fn derivative_at(&self, parameter: &Real) -> crate::ExactCurveResult<CurveDerivative2> {
        self.derivative_at_with_policy(parameter, &crate::policy::principal_context())
    }

    /// [`Self::derivative_at`] under an explicit predicate policy.
    pub(crate) fn derivative_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveDerivative2> {
        match self.derivative_at_classified(parameter, policy) {
            Classification::Decided(derivative) => Ok(derivative),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                CurveFamily2::RationalBezier,
                reason,
            )),
        }
    }

    /// Require a parameter in the closed unit interval before evaluating the affine
    /// quotient derivative. An undecided domain comparison reports ordering uncertainty.
    pub(crate) fn derivative_at_classified(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<CurveDerivative2> {
        if in_closed_unit_interval(parameter, policy) != Some(true) {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        }
        self.derivative_at_affine_classified(parameter, policy)
    }

    /// Evaluates the support derivative at any finite affine parameter.
    /// Domain admission belongs to the caller; the quotient still certifies
    /// a nonzero homogeneous denominator at the requested parameter.
    pub(crate) fn derivative_at_affine_classified(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<CurveDerivative2> {
        let power_basis = decided!(self.classified_power_basis());
        let (x, dx) =
            evaluate_power_polynomial_value_and_derivative(&power_basis.x_numerator, parameter);
        let (y, dy) =
            evaluate_power_polynomial_value_and_derivative(&power_basis.y_numerator, parameter);
        let (weight, dweight) =
            evaluate_power_polynomial_value_and_derivative(&power_basis.weight, parameter);
        match is_zero(&weight, policy) {
            Some(false) => {}
            Some(true) => return Classification::Uncertain(UncertaintyReason::Boundary),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
        let denominator = &weight * &weight;
        let dx = match (&dx * &weight - &x * &dweight) / &denominator {
            Ok(value) => value,
            Err(error) => {
                return Classification::Uncertain(UncertaintyReason::from_real_division(error));
            }
        };
        let dy = match (&dy * &weight - &y * &dweight) / denominator {
            Ok(value) => value,
            Err(error) => {
                return Classification::Uncertain(UncertaintyReason::from_real_division(error));
            }
        };
        Classification::Decided(CurveDerivative2::new(dx, dy))
    }

    /// Evaluates exact affine derivatives through `max_order` on the closed unit interval.
    ///
    /// The returned vector stores orders `1..=max_order`. Homogeneous
    /// numerator and denominator derivatives are evaluated together from the
    /// retained power basis, then the quotient recurrence computes every
    /// affine order from the preceding values. A parameter outside the chart or
    /// an unresolved domain test yields an ordering blocker. A vanishing denominator
    /// yields a boundary blocker. Rational derivatives are not
    /// truncated at the Bezier degree: a nonconstant denominator can produce
    /// nonzero derivatives of arbitrarily high order.
    /// A refused power, quotient or output buffer blocks evaluation with
    /// [`UncertaintyReason::StorageUnavailable`]. No prefix is returned.
    pub fn derivatives_at(
        &self,
        parameter: &Real,
        max_order: usize,
    ) -> crate::ExactCurveResult<Vec<CurveDerivative2>> {
        self.derivatives_at_with_policy(parameter, max_order, &crate::policy::principal_context())
    }

    /// [`Self::derivatives_at`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        match self.derivatives_at_classified(parameter, max_order, policy) {
            Classification::Decided(derivatives) => Ok(derivatives),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                CurveFamily2::RationalBezier,
                reason,
            )),
        }
    }

    /// Return orders one through the requested maximum from the affine quotient jet.
    /// An undecided domain or denominator propagates to the entire derivative request.
    pub(crate) fn derivatives_at_classified(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> Classification<Vec<CurveDerivative2>> {
        let values = decided!(self.affine_derivative_values_at(parameter, max_order, policy));
        let orders = values.into_iter().skip(1);
        let mut derivatives = decided!(crate::storage::workspace(orders.len()));
        derivatives.extend(orders.map(|(dx, dy)| CurveDerivative2::new(dx, dy)));
        Classification::Decided(derivatives)
    }

    /// Evaluates the affine point at an isolated algebraic parameter.
    ///
    /// The clone-shared homogeneous power basis is transformed through the
    /// exact rational-image package, preserving represented algebraic
    /// coordinates and denominator validation instead of sampling the
    /// parameter interval. A proved pole returns a boundary blocker; an
    /// unresolved denominator preserves its predicate reason without creating
    /// an affine point image.
    /// Only fully transformed images computed outside edge preview are
    /// stored on the parameter. Preview may read an existing exact entry.
    pub(crate) fn point_at_algebraic_parameter(
        &self,
        parameter: &crate::BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(image) = parameter.cached_rational_bezier_point_image(self) {
            return Ok(crate::policy::decided_after_work(image));
        }
        let power_basis = self.homogeneous_power_basis()?;
        let image = rational_point_image_from_power_basis(
            parameter,
            decided!(crate::storage::copy(&power_basis.x_numerator), Ok),
            decided!(crate::storage::copy(&power_basis.y_numerator), Ok),
            decided!(crate::storage::copy(&power_basis.weight), Ok),
            policy,
        )?;
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Classification::Decided(image) = &image
            && !policy.is_edge_preview()
            && image.status() == crate::BezierAlgebraicImageStatus::Transformed
        {
            // Retained expressions own this parameter, so storing them here
            // would create a strong ownership cycle.
            decided!(
                parameter.retain_rational_bezier_point_image(self, image.clone()),
                Ok
            );
        }
        Ok(crate::policy::classification_after_work(image))
    }

    /// Evaluates exact affine derivative images through `max_order` at an
    /// isolated algebraic parameter.
    ///
    /// The returned vector stores orders `1..=max_order`. All orders are
    /// constructed in one quotient-recurrence pass, reusing each preceding
    /// numerator and denominator power rather than rebuilding lower-order
    /// derivatives. An order-`k` coordinate is represented as `A_k/D^(k+1)`.
    /// Only fully transformed images computed outside edge preview are
    /// stored on the parameter. Preview may read an existing exact entry.
    pub(crate) fn derivatives_at_algebraic_parameter(
        &self,
        parameter: &crate::BezierAlgebraicParameter2,
        max_order: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<RationalBezierAlgebraicTangentImage2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(images) = decided!(
            parameter.cached_rational_bezier_derivative_images(self, max_order),
            Ok
        ) {
            return Ok(crate::policy::decided_after_work(images));
        }
        let power_basis = self.homogeneous_power_basis()?;
        let images = rational_derivative_images_from_power_basis(
            parameter,
            decided!(crate::storage::copy(&power_basis.x_numerator), Ok),
            decided!(crate::storage::copy(&power_basis.y_numerator), Ok),
            decided!(crate::storage::copy(&power_basis.weight), Ok),
            policy,
            max_order,
        )?;
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Classification::Decided(images) = &images
            && !policy.is_edge_preview()
            && images
                .iter()
                .all(|image| image.status() == crate::BezierAlgebraicImageStatus::Transformed)
        {
            // Retained expressions own this parameter and must not form a cache cycle.
            let retained = decided!(crate::storage::copy(images), Ok);
            decided!(
                parameter.retain_rational_bezier_derivative_images(self, retained),
                Ok
            );
        }
        Ok(crate::policy::classification_after_work(images))
    }

    /// Returns a conservative exact bound, subdividing homogeneous controls when needed.
    /// A common nonzero weight sign admits the affine hull. For mixed weights,
    /// first exclude poles, then bound both halves of every unresolved net.
    /// Storage refusal for the stack, control rows, projections or box corners
    /// blocks the entire query. No partial union is returned.
    pub fn certified_bounds(&self) -> ExactCurveResult<Aabb2> {
        match self.certified_bounds_classified() {
            Classification::Decided(bounds) => Ok(bounds),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                CurveOperation2::Classification,
                CurveFamily2::RationalBezier,
                reason,
            )),
        }
    }

    /// Enclose the whole unit-domain image. Common-sign weights admit the affine
    /// control hull directly. For a proved pole-free mixed-weight net, bisect in
    /// homogeneous coordinates until each local net admits a hull and take their union.
    pub(crate) fn certified_bounds_classified(&self) -> Classification<Aabb2> {
        decided!(crate::policy::decided_after_work(()));
        if decided!(crate::policy::optional_predicate(
            self.control_weight_sign()
        ))
        .is_some()
            && let Some(points) = decided!(crate::policy::optional_predicate(
                self.project_affine_controls()
            ))
        {
            return Aabb2::from_points(points);
        }
        if let Classification::Uncertain(reason) =
            self.denominator_sign(&crate::CurveParameterRange2::unit())
        {
            return Classification::Uncertain(reason);
        }
        // A nonvanishing denominator on a compact interval has a common-sign
        // Bernstein net after sufficiently fine subdivision. This is a bounds
        // calculation only: the stored curve retains its original degree.
        let half = (Real::one() / Real::from(2_i8)).expect("two is nonzero");
        let initial = decided!(crate::storage::copy(self.homogeneous_controls()));
        let mut stack = decided!(crate::storage::singleton(initial));
        let mut bounds: Option<Aabb2> = None;
        while let Some(controls) = stack.pop() {
            decided!(crate::policy::decided_after_work(()));
            match homogeneous_controls_common_weight_sign(&controls) {
                Classification::Decided(Some(_)) => {}
                Classification::Decided(None) => {
                    decided!(crate::storage::reserve_for_append(&mut stack, 2));
                    let (left, right) =
                        decided!(split_homogeneous_controls(&controls, &half, None));
                    stack.push(right);
                    stack.push(left);
                    continue;
                }
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
            let mut points = decided!(crate::storage::workspace(controls.len()));
            for control in controls {
                match project_homogeneous(
                    &control.weight,
                    || [&control.x, &control.y],
                    &CurveContext::STRICT,
                ) {
                    Classification::Decided(point) => points.push(point),
                    Classification::Uncertain(reason) => return Classification::Uncertain(reason),
                }
            }
            let next = decided!(Aabb2::from_points(&points));
            bounds = Some(match bounds {
                None => next,
                Some(bounds) => decided!(bounds.union(&next)),
            });
        }
        crate::policy::decided_after_work(
            bounds.expect("a positive-degree finite curve has a bound"),
        )
    }

    /// Certifies whether one coordinate is monotone on the full parameter domain.
    ///
    /// The quotient derivative numerator `N'D - ND'` is formed directly in
    /// Bernstein form. A one-signed coefficient sequence proves monotonicity
    /// without constructing roots. Mixed-sign sequences use exact root
    /// isolation: an odd-multiplicity interior derivative root proves an
    /// extremum, while endpoint roots and even-multiplicity stationary points
    /// do not change monotonicity.
    pub fn axis_is_monotone(&self, axis: Axis2) -> crate::ExactCurveResult<bool> {
        self.axis_is_monotone_with_policy(axis, &crate::policy::principal_context())
    }

    /// [`Self::axis_is_monotone`] under an explicit predicate policy.
    pub(crate) fn axis_is_monotone_with_policy(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        match self.axis_monotonicity_classified(axis, policy) {
            Ok(Classification::Decided(monotone)) => Ok(monotone),
            Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
                CurveOperation2::Classification,
                CurveFamily2::RationalBezier,
                reason,
            )),
            Err(cause) => Err(ExactCurveError::invalid(
                CurveOperation2::Classification,
                CurveFamily2::RationalBezier,
                cause,
            )),
        }
    }

    /// Resolve monotonicity on the unit span for one axis, reusing compatible
    /// policy evidence and preserving uncertainty from the deciding attempt.
    pub(crate) fn axis_monotonicity_classified(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let cache = match axis {
            Axis2::X => &self.data.x_axis_monotonicity,
            Axis2::Y => &self.data.y_axis_monotonicity,
        };
        resolve_cached_classification(cache, policy, |attempt| {
            self.compute_axis_is_monotone(axis, attempt)
        })
        .map(|classification| classification.map(|monotone| *monotone))
    }

    /// Return cuts sufficient to make the chosen coordinate monotone on
    /// each remaining interval of the local unit chart. An already monotone
    /// or constant coordinate needs no cuts. Otherwise the list can include
    /// endpoint roots and stationary points without a direction change.
    /// Selected roots retain their isolators even without a scalar view.
    /// Denominator, ordering and isolation failures propagate.
    pub fn axis_monotone_parameters(&self, axis: Axis2) -> ExactCurveResult<Vec<BezierParameter2>> {
        let candidates = crate::policy::classify_result_with_work(|| {
            self.axis_extremum_parameters_classified(
                axis,
                &crate::CurveParameterRange2::unit(),
                &crate::policy::principal_context(),
            )
        })
        .map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Classification,
                CurveFamily2::RationalBezier,
                cause,
            )
        })?;
        ExactCurveError::decided_for(
            CurveOperation2::Classification,
            CurveFamily2::RationalBezier,
            candidates,
        )
    }

    /// Stationary candidates in the unit source chart, with a denominator
    /// proof on the active range. The caller must filter candidates to that
    /// range before evaluating them. Constant coordinates need no candidates.
    pub(crate) fn axis_extremum_parameters_classified(
        &self,
        axis: Axis2,
        range: &crate::CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        if range == &crate::CurveParameterRange2::unit() {
            // This cached certificate already proves the whole unit domain
            // finite. A repeated monotone query needs no second domain proof.
            match self.axis_monotonicity_classified(axis, policy)? {
                Classification::Decided(true) => return Ok(Classification::Decided(Vec::new())),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        match self.denominator_sign(range) {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let coefficients = decided!(self.axis_derivative_numerator_bernstein(axis), Ok);
        if coefficients
            .iter()
            .all(|coefficient| real_sign(coefficient, policy) == Some(RealSign::Zero))
        {
            return Ok(Classification::Decided(Vec::new()));
        }
        let polynomial = decided!(
            BezierParameterPolynomial::try_new_bernstein_basis_with_policy(
                decided!(crate::storage::copy(coefficients), Ok),
                policy,
            )?,
            Ok
        );
        polynomial.isolate_unit_interval_roots_with_policy(policy)
    }

    /// Require a denominator sign, then try the control polygon and derivative
    /// coefficient signs. For mixed signs with matching end behavior, check
    /// interior stationary roots for a change in direction.
    fn compute_axis_is_monotone(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        if let Classification::Uncertain(reason) =
            self.denominator_sign(&crate::CurveParameterRange2::unit())
        {
            return Ok(Classification::Uncertain(reason));
        }
        if decided!(
            self.control_polygon_certifies_axis_monotone(axis, policy),
            Ok
        ) {
            return Ok(Classification::Decided(true));
        }
        let coefficients = decided!(self.axis_derivative_numerator_bernstein(axis), Ok);
        let mut has_positive = false;
        let mut has_negative = false;
        let mut first_nonzero = None;
        let mut last_nonzero = None;
        for coefficient in coefficients {
            let Some(sign) = real_sign(coefficient, policy) else {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            };
            has_positive |= sign == RealSign::Positive;
            has_negative |= sign == RealSign::Negative;
            if sign != RealSign::Zero {
                first_nonzero.get_or_insert(sign);
                last_nonzero = Some(sign);
            }
        }
        if !has_positive || !has_negative {
            return Ok(Classification::Decided(true));
        }
        if first_nonzero != last_nonzero {
            return Ok(Classification::Decided(false));
        }
        let polynomial = decided!(
            BezierParameterPolynomial::try_new_bernstein_basis_with_policy(
                decided!(crate::storage::copy(coefficients), Ok),
                policy,
            )?,
            Ok
        );
        let roots = decided!(
            polynomial.isolate_unit_interval_roots_with_policy(policy)?,
            Ok
        );
        for root in roots {
            if root
                .scalar()
                .is_some_and(|root| root == &Real::zero() || root == &Real::one())
            {
                continue;
            }
            match polynomial.changes_sign_at_root_with_policy(&root, policy)? {
                Classification::Decided(true) => return Ok(Classification::Decided(false)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(true))
    }

    /// Classifies exact contacts with an infinite supporting line.
    ///
    /// The affine line predicate is represented by the homogeneous Bernstein
    /// numerator `w_i orient(line, P_i)`. Even if all affine controls lie
    /// on the line, the unit chart needs a nonvanishing denominator. A pole
    /// blocks the whole-span relation, and a resource refusal stops the
    /// control-hull and circle shortcuts. Every finite root remains a
    /// [`BezierParameter2`], including isolated irrational roots, and contact
    /// kind is certified from exact root-multiplicity parity.
    pub(crate) fn relation_to_line_with_contacts(
        &self,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        crate::policy::classify_with_work(|| self.line_contacts_on_unit_chart(line, policy))
    }

    /// Try finite control and retained-circle proofs before isolating the
    /// homogeneous line roots. An ordinary chart decline permits fallback.
    fn line_contacts_on_unit_chart(
        &self,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        let weight_sign = self.denominator_sign(&crate::CurveParameterRange2::unit());
        if let Classification::Uncertain(reason) = &weight_sign
            && reason.is_resource_failure()
        {
            return Classification::Uncertain(*reason);
        }
        let retained_regular_circle = if self.degree() == 2
            && let Some(circle) = self.retained_circular_conic()
            && (matches!(&weight_sign, Classification::Decided(_))
                || decided!(crate::policy::optional_predicate(
                    self.quadratic_denominator_is_certified_nonzero_on_unit(policy)
                )) == Some(true))
        {
            Some(circle)
        } else {
            None
        };
        let control_sides = if let Some(points) = decided!(crate::policy::optional_predicate(
            self.project_affine_controls()
        )) {
            let mut sides = decided!(crate::storage::workspace(points.len()));
            sides.extend(
                points
                    .iter()
                    .map(|point| classify_oriented_line(line.start(), line.end(), point, policy)),
            );
            Some(sides)
        } else {
            None
        };
        if matches!(self.control_weight_sign(), Classification::Decided(_))
            && let Some(control_sides) = &control_sides
        {
            for side in [LineSide::Left, LineSide::Right] {
                if control_sides.iter().all(
                    |candidate| matches!(candidate, Classification::Decided(value) if *value == side),
                ) {
                    return Classification::Decided(
                        BezierLineContactRelation::ControlHullDisjoint { side },
                    );
                }
            }
        }
        if control_sides.as_ref().is_some_and(|sides| {
            sides
                .iter()
                .all(|side| matches!(side, Classification::Decided(LineSide::On)))
        }) {
            return weight_sign.map(|_| BezierLineContactRelation::OnSupportingLine);
        }
        'retained_circle: {
            let Some(circle) = retained_regular_circle else {
                break 'retained_circle;
            };
            let (line_dx, line_dy) = line.delta();
            let (from_center_x, from_center_y) = line.start().delta_from(&circle.center);
            let quadratic = Real::dot2_refs([&line_dx, &line_dy], [&line_dx, &line_dy]);
            let half_linear =
                Real::dot2_refs([&from_center_x, &from_center_y], [&line_dx, &line_dy]);
            let one = Real::one();
            let constant = Real::signed_product_sum(
                [true, true, false],
                [
                    [&from_center_x, &from_center_x],
                    [&from_center_y, &from_center_y],
                    [&circle.radius_squared, &one],
                ],
            );
            let discriminant = Real::signed_product_sum(
                [true, false],
                [[&half_linear, &half_linear], [&quadratic, &constant]],
            );
            let (line_parameters, kind) = match real_sign(&discriminant, policy) {
                Some(RealSign::Negative) => {
                    return Classification::Decided(BezierLineContactRelation::NoContact);
                }
                Some(RealSign::Zero) => {
                    let Ok(parameter) = (-half_linear) / &quadratic else {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    };
                    ([Some(parameter), None], BezierLineContactKind::Tangent)
                }
                Some(RealSign::Positive) => {
                    let Ok(root) = discriminant.sqrt() else {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    };
                    let negative_half_linear = -half_linear;
                    let Ok(first) = (&negative_half_linear - &root) / &quadratic else {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    };
                    let Ok(second) = (negative_half_linear + root) / quadratic else {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    };
                    ([Some(first), Some(second)], BezierLineContactKind::Crossing)
                }
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            };
            let mut contacts = decided!(crate::storage::workspace(
                1 + usize::from(line_parameters[1].is_some())
            ));
            for line_parameter in line_parameters.into_iter().flatten() {
                let point = Point2::new(
                    line.start().x() + &line_dx * &line_parameter,
                    line.start().y() + &line_dy * &line_parameter,
                );
                let parameter = match quadratic_conic_point_parameter(&point, self, policy) {
                    Classification::Decided(Some(parameter)) => parameter,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Classification::Uncertain(reason);
                    }
                    Classification::Uncertain(_) => break 'retained_circle,
                };
                let crossing_direction = if kind == BezierLineContactKind::Crossing {
                    let Some(derivative) = decided!(crate::policy::optional_predicate(
                        self.derivative_at_classified(&parameter, policy)
                    )) else {
                        break 'retained_circle;
                    };
                    let signed_derivative = Real::signed_product_sum(
                        [true, false],
                        [[&line_dx, derivative.dy()], [&line_dy, derivative.dx()]],
                    );
                    match real_sign(&signed_derivative, policy) {
                        Some(RealSign::Positive) => {
                            Some(BezierLineCrossingDirection::NegativeToPositive)
                        }
                        Some(RealSign::Negative) => {
                            Some(BezierLineCrossingDirection::PositiveToNegative)
                        }
                        Some(RealSign::Zero) | None => {
                            break 'retained_circle;
                        }
                    }
                } else {
                    None
                };
                let Ok(contact) =
                    crate::BezierLineContact::with_crossing_direction_and_line_parameter(
                        BezierParameter2::Exact(parameter),
                        kind,
                        crossing_direction,
                        line_parameter,
                    )
                else {
                    return Classification::Uncertain(UncertaintyReason::Ordering);
                };
                contacts.push(contact);
            }
            if contacts.len() == 2 {
                match contacts[0]
                    .parameter()
                    .cmp_by_interval_with_policy(contacts[1].parameter(), policy)
                {
                    Ok(Classification::Decided(Ordering::Greater)) => contacts.swap(0, 1),
                    Ok(Classification::Decided(_)) => {}
                    Ok(Classification::Uncertain(reason)) if reason.is_resource_failure() => {
                        return Classification::Uncertain(reason);
                    }
                    Ok(Classification::Uncertain(_)) => break 'retained_circle,
                    Err(_) => return Classification::Uncertain(UncertaintyReason::Ordering),
                }
            }
            return Classification::Decided(if contacts.is_empty() {
                BezierLineContactRelation::NoContact
            } else {
                BezierLineContactRelation::Contacts { contacts }
            });
        }
        let weight_sign = decided!(weight_sign);
        let weighted_distances =
            decided!(self.homogeneous_line_distances(line, weight_sign, policy));

        exact_line_contact_relation_from_bernstein_distances(weighted_distances, policy)
    }

    /// Sign the oriented line direction crossed with this curve's derivative
    /// at contacts from `relation_to_line_with_contacts` on the same unit chart.
    /// Even roots have zero derivative. Odd roots of degree at most two
    /// are simple, but higher odd multiplicities can also have zero derivative.
    ///
    /// Write the oriented line equation as H/|W|. At H = 0 its derivative
    /// has the sign of H′. Build H′ only for higher-degree crossings and
    /// reuse it for this line. The derivative sign excludes preview and
    /// terminal approximations. Failed storage or sign proofs stop the query
    /// without discarding the separate crossing evidence used for winding.
    pub(crate) fn line_contact_tangent_signs<'a>(
        &'a self,
        line: &'a LineSeg2,
        policy: &'a CurveContext,
    ) -> impl FnMut(&crate::BezierLineContact) -> CurveResult<Classification<RealSign>> + 'a {
        let mut derivative = None;
        move |contact| {
            crate::policy::evaluate_carrier_fact(&policy.strict_counterpart(), |policy| {
                let direction = match (contact.kind(), contact.crossing_direction()) {
                    (BezierLineContactKind::Tangent, None) => {
                        return Ok(Classification::Decided(RealSign::Zero));
                    }
                    (BezierLineContactKind::Crossing, Some(direction)) => direction,
                    _ => return Ok(Classification::Uncertain(UncertaintyReason::Predicate)),
                };
                if self.degree() <= 2 {
                    return Ok(Classification::Decided(match direction {
                        BezierLineCrossingDirection::NegativeToPositive => RealSign::Positive,
                        BezierLineCrossingDirection::PositiveToNegative => RealSign::Negative,
                    }));
                }
                let coefficients = match &derivative {
                    Some(row) => row,
                    None => {
                        let weight =
                            decided!(self.denominator_sign(&CurveParameterRange2::unit()), Ok);
                        let distances =
                            decided!(self.homogeneous_line_distances(line, weight, policy), Ok);
                        let powers = bernstein_to_power_coefficients(distances)?;
                        derivative.insert(decided!(derivative_power_polynomial(&powers), Ok))
                    }
                };
                signed_coefficients_at_parameter(coefficients, contact.parameter(), policy)
            })
        }
    }

    /// Form Bernstein coefficients for the oriented line test in homogeneous
    /// coordinates. Normalize by the certified denominator sign so crossing
    /// directions agree with the affine chart. Preserve known line endpoints
    /// as zero coefficients even when their expressions differ. Refuse
    /// unavailable storage before evaluating any control.
    fn homogeneous_line_distances(
        &self,
        line: &LineSeg2,
        weight_sign: RealSign,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        let (dx, dy) = line.delta();
        let controls = self.homogeneous_controls();
        let mut distances = decided!(crate::storage::workspace(controls.len()));
        distances.extend(controls.iter().enumerate().map(|(index, control)| {
            let endpoint = if index == 0 {
                Some(self.start())
            } else if index == self.degree() {
                Some(self.end())
            } else {
                None
            };
            if endpoint.is_some_and(|point| {
                point == line.start()
                    || point == line.end()
                    || is_zero(&point.distance_squared(line.start()), policy) == Some(true)
                    || is_zero(&point.distance_squared(line.end()), policy) == Some(true)
            }) {
                return Real::zero();
            }
            let value = &dx * (&control.y - line.start().y() * &control.weight)
                - &dy * (&control.x - line.start().x() * &control.weight);
            if weight_sign == RealSign::Negative {
                -value
            } else {
                value
            }
        }));
        crate::policy::decided_after_work(distances)
    }

    /// Certifies a finite quadratic projective chart without requiring every
    /// Bernstein weight to have one sign.
    ///
    /// Equal-sign endpoint weights and an opposite-sign middle weight have no
    /// unit-interval denominator root exactly when `w0*w2-w1^2 > 0`.
    fn quadratic_denominator_is_certified_nonzero_on_unit(
        &self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if self.degree() != 2 {
            return Classification::Decided(false);
        }
        let controls = self.homogeneous_controls();
        match crate::rational_bezier::pole_free_quadratic_weight_signs(
            std::array::from_fn(|i| controls[i].weight()),
            policy,
        ) {
            Classification::Decided(signs) => Classification::Decided(signs.is_some()),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        }
    }

    /// Use a known parameter and crossing direction to factor a retained circular
    /// quadratic's line equation after proving the unit denominator sign.
    /// Other families use ordinary contact isolation without the extra witness.
    pub(crate) fn relation_to_line_with_certified_crossing(
        &self,
        line: &LineSeg2,
        parameter: &Real,
        crossing_direction: BezierLineCrossingDirection,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        if self.degree() != 2 || self.retained_circular_conic().is_none() {
            return self.relation_to_line_with_contacts(line, policy);
        }
        let weight_sign = decided!(self.denominator_sign(&crate::CurveParameterRange2::unit()));
        let weighted_distances =
            decided!(self.homogeneous_line_distances(line, weight_sign, policy));
        let Ok(distances) = <Vec<Real> as TryInto<[Real; 3]>>::try_into(weighted_distances) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        exact_quadratic_line_contact_relation_with_certified_crossing(
            distances,
            parameter,
            crossing_direction,
            policy,
        )
    }

    /// Isolates supporting-line contacts in the original finite chart. The
    /// denominator sign belongs to this range, and the root certificates keep
    /// the original polynomial and selected endpoint admission authority.
    pub(crate) fn relation_to_line_on_range(
        &self,
        line: &LineSeg2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        let weight_sign = match self.denominator_sign(range) {
            Classification::Decided(RealSign::Positive) => RealSign::Positive,
            Classification::Decided(RealSign::Negative) => RealSign::Negative,
            Classification::Decided(RealSign::Zero) => {
                return Classification::Uncertain(UncertaintyReason::Boundary);
            }
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        let distances = decided!(self.homogeneous_line_distances(line, weight_sign, policy));
        let polynomial =
            match BezierParameterPolynomial::try_new_bernstein_basis_with_policy(distances, policy)
            {
                Ok(Classification::Decided(polynomial)) => polynomial,
                Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
                Err(CurveError::InvalidBezierPolynomial) => {
                    return Classification::Decided(BezierLineContactRelation::OnSupportingLine);
                }
                Err(error) => return crate::policy::projection_failure(error),
            };
        crate::bezier_topology::exact_line_contact_relation_from_polynomial(
            polynomial, range, policy,
        )
    }

    /// Return every visit on the closed unit chart, or the entire chart
    /// for a constant image equal to the query point. An injective chart
    /// can supply a single inverse. Otherwise the common roots of
    /// `Nx - xW` and `Ny - yW` give the visits as represented values or
    /// validated singleton Sturm isolators. Preserve blockers as intersection
    /// failures on the rational Bézier.
    pub(crate) fn point_incidence(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> ExactCurveResult<RationalBezierPointIncidence2> {
        match self.point_incidence_on_range(point, &crate::CurveParameterRange2::unit(), policy) {
            Ok(Classification::Decided(incidence)) => Ok(incidence),
            Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                reason,
            )),
            Err(cause) => Err(ExactCurveError::invalid(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                cause,
            )),
        }
    }

    /// Require a finite denominator on the requested interval. Inside the unit chart try
    /// a retained circle and injective endpoints before solving both homogeneous point
    /// equations. Identically zero residuals admit every parameter. A refused
    /// result slot or exhausted work scope blocks publication of the visits.
    pub(crate) fn point_incidence_on_range(
        &self,
        point: &Point2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierPointIncidence2>> {
        crate::policy::classify_result_with_work(|| {
            let unit = CurveParameterRange2::unit();
            let domain = CurveParameterDomain2::new(range, None);
            let unit_covers_range = decided!(
                crate::policy::optional_predicate(
                    CurveParameterDomain2::new(&unit, None)
                        .contains_finite_range(range, &policy.strict_counterpart())?
                ),
                Ok
            ) == Some(true);
            match self.denominator_sign(range) {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            if unit_covers_range
                && let Some(incidence) = decided!(
                    self.retained_circle_incidence_on_unit_subrange(point, range, policy)?,
                    Ok
                )
            {
                return Ok(Classification::Decided(incidence));
            }
            if unit_covers_range && decided!(self.has_certified_injective_axis(policy), Ok) {
                for (parameter, endpoint) in
                    [(Real::zero(), self.start()), (Real::one(), self.end())]
                {
                    if is_zero(&endpoint.distance_squared(point), policy) == Some(true) {
                        let parameter = BezierParameter2::Exact(parameter);
                        let inside = decided!(
                            domain.contains_finite_parameter(&parameter.clone().into(), policy)?,
                            Ok
                        );
                        let visits = if inside {
                            decided!(crate::storage::singleton(parameter), Ok)
                        } else {
                            Vec::new()
                        };
                        return Ok(Classification::Decided(
                            RationalBezierPointIncidence2::Parameters(visits),
                        ));
                    }
                }
            }
            let x = decided!(self.point_axis_polynomial(point.x(), Axis2::X, policy)?, Ok);
            let y = decided!(self.point_axis_polynomial(point.y(), Axis2::Y, policy)?, Ok);
            let polynomial = match (x, y) {
                (None, None) => {
                    return Ok(Classification::Decided(
                        RationalBezierPointIncidence2::EntireCurve,
                    ));
                }
                (Some(polynomial), None) | (None, Some(polynomial)) => polynomial,
                (Some(first), Some(second)) => {
                    match first.greatest_common_divisor_with_policy(&second, policy)? {
                        Classification::Decided(Some(polynomial)) => polynomial,
                        Classification::Decided(None) => {
                            return Ok(Classification::Decided(
                                RationalBezierPointIncidence2::Parameters(Vec::new()),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            };
            Ok(domain
                .finite_roots(&polynomial, policy)?
                .map(RationalBezierPointIncidence2::Parameters))
        })
    }

    /// Test whether any parameter in the closed unit interval maps to `point`.
    /// Both endpoints count. Repeated visits and a constant chart at the
    /// query point each give `true`. A point on the same supporting circle
    /// can lie outside the selected arc.
    ///
    /// The denominator must stay nonzero throughout the interval. A pole,
    /// an undecided incidence or a refused visit allocation blocks the
    /// intersection query. A failed proof cannot establish absence.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        self.contains_point_with_policy(point, &crate::policy::principal_context())
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        self.point_incidence(point, policy)
            .map(|incidence| match incidence {
                RationalBezierPointIncidence2::EntireCurve => true,
                RationalBezierPointIncidence2::Parameters(parameters) => !parameters.is_empty(),
            })
    }

    /// Answer unit-chart membership for internal predicates. Preserve incidence
    /// uncertainty, mapping scalar errors to sign uncertainty and other invalid
    /// computations to unsupported.
    pub(crate) fn contains_point_classified(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        match self.point_incidence_on_range(point, &crate::CurveParameterRange2::unit(), policy) {
            Ok(classification) => classification.map(|incidence| match incidence {
                RationalBezierPointIncidence2::EntireCurve => true,
                RationalBezierPointIncidence2::Parameters(parameters) => !parameters.is_empty(),
            }),
            Err(CurveError::Real(_) | CurveError::Scalar(_)) => {
                Classification::Uncertain(UncertaintyReason::RealSign)
            }
            Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
        }
    }

    /// Split in homogeneous coordinates at a represented unit parameter.
    /// Both children inherit the oriented source chart. Unproved unit membership
    /// or a blocked endpoint projection withholds both children. The working
    /// triangle uses a shrinking row and checks for cancellation between levels.
    /// Storage refusal for either child withholds the pair and leaves
    /// the source available for another attempt.
    pub fn split_at_exact(&self, parameter: &Real) -> crate::ExactCurveResult<(Self, Self)> {
        self.split_at_exact_with_policy(parameter, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalBezier,
                    value,
                )
            })
    }

    /// [`Self::split_at_exact`] under an explicit predicate policy.
    pub(crate) fn split_at_exact_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Self, Self)>> {
        self.split_at_with_root_parameter(parameter, None, policy)
    }

    /// Split the homogeneous controls at the local parameter. When a caller has
    /// reparameterized a known root cut into an intermediate span, retain that
    /// root expression as the common endpoint of both children.
    fn split_at_with_root_parameter(
        &self,
        parameter: &Real,
        root_parameter: Option<Real>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Self, Self)>> {
        crate::policy::classify_result_with_work(|| {
            if in_closed_unit_interval(parameter, policy) != Some(true) {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            decided!(self.retain_root_image_injectivity(policy), Ok);
            if self.degree() == 2 {
                let _ = self.implicit_quadratic_conic(policy);
            }
            decided!(decided_after_work(()), Ok);
            let mut level = decided!(crate::storage::copy(self.homogeneous_controls()), Ok);
            let mut left = decided!(crate::storage::workspace(level.len()), Ok);
            let mut right = decided!(crate::storage::workspace(level.len()), Ok);
            let one_minus_parameter = Real::one() - parameter;
            let is_midpoint = compare_reals(parameter, &one_minus_parameter, policy)
                == Some(std::cmp::Ordering::Equal);
            left.push(level[0].clone());
            right.push(
                level
                    .last()
                    .expect("validated rational Bezier has controls")
                    .clone(),
            );
            for next_len in (1..level.len()).rev() {
                decided!(decided_after_work(()), Ok);
                for index in 0..next_len {
                    let interpolated = if is_midpoint {
                        level[index].midpoint(&level[index + 1], parameter)
                    } else {
                        level[index].lerp_with_complement(
                            &level[index + 1],
                            parameter,
                            &one_minus_parameter,
                        )
                    };
                    level[index] = interpolated;
                }
                left.push(level[0].clone());
                right.push(level[next_len - 1].clone());
            }
            right.reverse();
            let lineage = &self.data.lineage;
            let cut = root_parameter.unwrap_or_else(|| lineage.range.parameter_at_unit(parameter));
            let left_lineage = lineage.with_root_range(lineage.range.start().clone(), cut.clone());
            let right_lineage = lineage.with_root_range(cut, lineage.range.end().clone());
            let left = decided!(from_homogeneous(left, left_lineage, policy)?, Ok);
            let right = decided!(from_homogeneous(right, right_lineage, policy)?, Ok);
            Ok(Classification::Decided((left, right)))
        })
    }

    /// Restrict to a nondecreasing represented unit range. A repeated cut
    /// requires a finite point and returns a constant net of the same degree.
    /// A failed range check blocks ordering. Work and storage refusals
    /// prevent returning even a cached full-domain result.
    pub fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
    ) -> crate::ExactCurveResult<Self> {
        self.subcurve_between_exact_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalBezier,
                    value,
                )
            })
    }

    /// [`Self::subcurve_between_exact`] under an explicit predicate policy.
    pub(crate) fn subcurve_between_exact_with_policy(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        crate::policy::classify_result_with_work(|| {
            if in_closed_unit_interval(start, policy) != Some(true)
                || in_closed_unit_interval(end, policy) != Some(true)
            {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            match crate::classify::compare_reals(start, end, policy) {
                Some(std::cmp::Ordering::Greater) | None => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
                }
                Some(std::cmp::Ordering::Equal) => {
                    let point = decided!(self.point_at_classified(start, policy), Ok);
                    decided!(self.retain_root_image_injectivity(policy), Ok);
                    decided!(decided_after_work(()), Ok);
                    let len = self.homogeneous_controls().len();
                    let mut points = decided!(crate::storage::workspace(len), Ok);
                    let mut weights = decided!(crate::storage::workspace(len), Ok);
                    points.resize(len, point);
                    weights.resize(len, Real::one());
                    return Self::from_affine_controls(
                        points,
                        weights,
                        Some(self.data.lineage.with_root_range(
                            self.data.lineage.range.parameter_at_unit(start),
                            self.data.lineage.range.parameter_at_unit(end),
                        )),
                        None,
                    )
                    .map(Classification::Decided);
                }
                Some(std::cmp::Ordering::Less) => {}
            }
            if crate::classify::compare_reals(start, &Real::zero(), policy)
                == Some(std::cmp::Ordering::Equal)
                && crate::classify::compare_reals(end, &Real::one(), policy)
                    == Some(std::cmp::Ordering::Equal)
            {
                return Ok(Classification::Decided(self.clone()));
            }
            let (left, _) = decided!(self.split_at_exact_with_policy(end, policy)?, Ok);
            if crate::classify::compare_reals(start, &Real::zero(), policy)
                == Some(std::cmp::Ordering::Equal)
            {
                return Ok(Classification::Decided(left));
            }
            let local_start = (start / end)?;
            let root_start = self.data.lineage.range.parameter_at_unit(start);
            match left.split_at_with_root_parameter(&local_start, Some(root_start), policy)? {
                Classification::Decided((_, middle)) => Ok(Classification::Decided(middle)),
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            }
        })
    }

    /// Materializes the exact rational image over any ordered finite affine
    /// parameter range whose denominator has no zero.
    ///
    /// Exterior corner reconstruction uses this after the incident-ray solver
    /// has selected one pole-partitioned component. Reparameterization creates
    /// a fresh unit-domain lineage: an injectivity fact proved only on the
    /// authored source interval must not leak onto its projective extension.
    /// Zero or mixed-sign intermediate Bernstein weights are retained directly;
    /// reparameterization does not elevate the degree to force affine controls.
    pub(crate) fn subcurve_between_affine_exact(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        crate::policy::classify_result_with_work(|| {
            match compare_reals(start, end, policy) {
                Some(Ordering::Greater) => return Err(CurveError::InvalidBezierRange),
                Some(_) => {}
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            }

            let span = end - start;
            let transformed_weight = match compose_univariate_polynomial_linear_fractional(
                &self.homogeneous_power_basis()?.weight,
                &span,
                start,
                &Real::zero(),
                &Real::one(),
                policy.predicate_policy(),
            )? {
                Some(coefficients) => coefficients,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let transformed_weight = decided!(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    transformed_weight,
                    policy,
                )?,
                Ok
            );
            match transformed_weight.isolate_unit_interval_roots_with_policy(policy)? {
                Classification::Decided(roots) if roots.is_empty() => {}
                Classification::Decided(_) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }

            let start_at_one = match compare_reals(start, &Real::one(), policy) {
                Some(Ordering::Equal) => true,
                Some(_) => false,
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            };
            let controls = affine_homogeneous_subcurve_controls(
                self.homogeneous_controls(),
                start,
                end,
                start_at_one,
                policy,
            )?;
            let lineage = RationalBezierLineage::fresh()?;
            if let Some(implicit) = self.data.lineage.root.implicit_quadratic_conic.get() {
                let _ = lineage
                    .root
                    .implicit_quadratic_conic
                    .set(Shared::clone(implicit));
            }
            if let Some(circle) = self.data.lineage.root.circular_conic.get() {
                let _ = lineage.root.circular_conic.set(Shared::clone(circle));
            }
            let mut curve = decided!(from_homogeneous(controls, lineage, policy)?, Ok);
            if self.data.exact_line_image.is_some() {
                let line = LineSeg2::try_new(curve.start().clone(), curve.end().clone()).ok();
                Shared::get_mut(&mut curve.data)
                    .expect("newly materialized curve is unshared")
                    .exact_line_image = line;
            }
            Ok(Classification::Decided(curve))
        })
    }

    /// Evaluate the affine position and derivatives at the indicated end of the unit chart.
    pub(crate) fn endpoint_derivatives(
        &self,
        at_end: bool,
        max_order: usize,
        policy: &CurveContext,
    ) -> Classification<Vec<(Real, Real)>> {
        let parameter = if at_end { Real::one() } else { Real::zero() };
        self.affine_derivative_values_at_with_endpoint(&parameter, max_order, Some(at_end), policy)
    }

    /// Evaluate the affine position and derivatives through the requested order in the unit chart.
    fn affine_derivative_values_at(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> Classification<Vec<(Real, Real)>> {
        if in_closed_unit_interval(parameter, policy) != Some(true) {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        }
        self.support_derivative_values_at(parameter, max_order, policy)
    }

    /// Evaluate position and derivatives in the original affine parameter at a
    /// selected finite cut. The caller owns domain admission. A zero denominator
    /// blocks projection even when a common numerator factor vanishes there.
    pub(crate) fn support_derivative_values_at(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> Classification<Vec<(Real, Real)>> {
        self.affine_derivative_values_at_with_endpoint(parameter, max_order, None, policy)
    }

    /// Evaluate the homogeneous jets, check their common denominator and apply the
    /// quotient recurrence. Endpoint selection reuses the zero or one Horner specialization.
    fn affine_derivative_values_at_with_endpoint(
        &self,
        parameter: &Real,
        max_order: usize,
        endpoint: Option<bool>,
        policy: &CurveContext,
    ) -> Classification<Vec<(Real, Real)>> {
        let power_basis = decided!(self.classified_power_basis());
        let evaluate = |coefficients: &[Real]| match endpoint {
            Some(at_end) => {
                evaluate_power_polynomial_endpoint_derivatives(coefficients, at_end, max_order)
            }
            None => evaluate_power_polynomial_derivatives(coefficients, parameter, max_order),
        };
        let Some(numerator_x) = evaluate(&power_basis.x_numerator) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Some(numerator_y) = evaluate(&power_basis.y_numerator) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Some(denominator) = evaluate(&power_basis.weight) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        match is_zero(&denominator[0], policy) {
            Some(false) => {}
            Some(true) => return Classification::Uncertain(UncertaintyReason::Boundary),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }

        let Some(value_count) = max_order.checked_add(1) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let mut derivatives: Vec<(Real, Real)> = Vec::new();
        if derivatives.try_reserve_exact(value_count).is_err() {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        // Denominator derivatives above its degree are exactly
        // zero. Do not construct their binomial coefficients or products;
        // a rational curve with an affine denominator can still have
        // derivatives of arbitrarily high order. Only trim certified zeros.
        let denominator_degree = power_basis
            .weight
            .iter()
            .rposition(|coefficient| !coefficient.definitely_zero())
            .unwrap_or(0);
        for derivative_order in 0..=max_order {
            let mut x = numerator_x[derivative_order].clone();
            let mut y = numerator_y[derivative_order].clone();
            for denominator_order in 1..=derivative_order.min(denominator_degree) {
                let Some(coefficient) = exact_binomial(derivative_order, denominator_order) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let previous = &derivatives[derivative_order - denominator_order];
                x -= &coefficient * &denominator[denominator_order] * &previous.0;
                y -= &coefficient * &denominator[denominator_order] * &previous.1;
            }
            let x = match x / &denominator[0] {
                Ok(value) => value,
                Err(error) => {
                    return Classification::Uncertain(UncertaintyReason::from_real_division(error));
                }
            };
            let y = match y / &denominator[0] {
                Ok(value) => value,
                Err(error) => {
                    return Classification::Uncertain(UncertaintyReason::from_real_division(error));
                }
            };
            derivatives.push((x, y));
        }
        Classification::Decided(derivatives)
    }

    /// Map homogeneous controls and endpoints with the six affine entries.
    /// Preserve weights and any noncollapsed line image. Start a fresh
    /// unit chart without transferring circular or implicit conic evidence.
    /// Propagate failed line transport and storage refusal for an endpoint, support,
    /// control row, the lineage or the completed span.
    /// Use [`Self::transform_similarity`] to transport certified circle contacts.
    pub(crate) fn transformed_affine(&self, entries: [&Real; 6]) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let [a, b, d, e, xoff, yoff] = entries;
            let point = |point: &Point2| {
                Point2::try_new(
                    a * point.x() + b * point.y() + xoff,
                    d * point.x() + e * point.y() + yoff,
                )
            };
            let endpoints = [point(self.start())?, point(self.end())?];
            let exact_line_image = if let Some(line) = &self.data.exact_line_image {
                match line.map_points_between(endpoints[0].clone(), endpoints[1].clone(), point) {
                    Ok(mapped) => Some(mapped),
                    Err(CurveError::ZeroLengthLine) => None,
                    Err(cause) => return Err(cause),
                }
            } else {
                None
            };
            let mut controls = crate::storage::require_slots(crate::storage::workspace(
                self.homogeneous_controls().len(),
            ))?;
            controls.extend(self.homogeneous_controls().iter().map(|control| {
                HomogeneousControl2::new(
                    a * &control.x + b * &control.y + xoff * &control.weight,
                    d * &control.x + e * &control.y + yoff * &control.weight,
                    control.weight.clone(),
                )
            }));
            let data = RationalBezierData::new(
                controls,
                endpoints,
                RationalBezierLineage::fresh()?,
                exact_line_image,
            );
            if let Some(points) = self.data.affine_control_points.get() {
                let mapped = crate::storage::require_slots(crate::storage::collect_exact(
                    points.iter().map(point),
                )?)?;
                let _ = data.affine_control_points.set(mapped);
            }
            data.share()
        })
    }

    /// Apply a certified similarity directly to homogeneous controls. Transport
    /// the selected parameter range, available quadratic frame and any known
    /// injectivity through the invertible map. A retained circle supplies
    /// the transformed implicit equation, metric and tangent contact records.
    ///
    /// # Errors
    ///
    /// Returns [`CurveError::StorageUnavailable`] if the control rows, chart,
    /// or retained conic evidence cannot be stored. Propagates a work
    /// refusal or failure to transport a contact's source. The original
    /// chart stays available for retry and no incomplete image is returned.
    ///
    /// # Examples
    ///
    /// Reflect a quadratic across the line y = x without reversing its parameter.
    ///
    /// ```
    /// use hypercurve::{Point2, RationalBezier2, Real, Similarity2};
    /// # fn main() -> hypercurve::CurveResult<()> {
    /// let span = RationalBezier2::try_new(
    ///     vec![Point2::from_values(0, 0), Point2::from_values(1, 0), Point2::from_values(2, 1)],
    ///     vec![Real::one(); 3],
    /// )?;
    /// let [a, b, c, d, x, y] = [0, 1, 1, 0, 0, 0].map(Real::from);
    /// let map = Similarity2::try_from_real_affine(a, b, c, d, x, y)?;
    /// let image = span.transform_similarity(&map)?;
    /// assert_eq!(image.end(), &Point2::from_values(1, 2));
    /// # Ok(())
    /// # }
    /// ```
    pub fn transform_similarity(&self, transform: &crate::Similarity2) -> CurveResult<Self> {
        let (a, b, d, e, xoff, yoff) = transform.affine_components();
        let mut image = self.transformed_affine([a, b, d, e, xoff, yoff])?;
        // A fresh image owns a fresh lineage. Transport the source chart along
        // with its frame; keeping only one would misidentify restricted roots.
        let lineage = &mut Shared::get_mut(&mut image.data)
            .expect("new affine image has unique storage")
            .lineage;
        lineage.range = self.data.lineage.range.clone();
        if let Some(injective) = self.data.lineage.root.unit_image_is_injective.get() {
            // The certified map is invertible, so it preserves the root chart's
            // injectivity, including when the current curve is only a subrange.
            let _ = lineage.root.unit_image_is_injective.set(*injective);
        }
        if let Some(frame) = self.data.lineage.root.quadratic_conic_parameter_frame.get() {
            let _ = lineage
                .root
                .quadratic_conic_parameter_frame
                .set(crate::storage::share(std::array::from_fn(|index| {
                    let control = &frame[index];
                    let (x, y) = transform.transform_homogeneous_coordinates(
                        &control.x,
                        &control.y,
                        &control.weight,
                    );
                    HomogeneousControl2::new(x, y, control.weight.clone())
                }))?);
        }
        if let Some(circle) = self.retained_circular_conic() {
            let circle = crate::storage::share(circle.transform_similarity(transform)?)?;
            let _ = lineage
                .root
                .implicit_quadratic_conic
                .set(circle.implicit_coefficients()?);
            let _ = lineage.root.circular_conic.set(circle);
        }
        crate::policy::check_curve_work()?;
        Ok(image)
    }

    /// Return the span at `1 − t`, reversing its homogeneous controls and
    /// root interval while sharing the original source proofs. Reverse a
    /// cached affine row with the span. A cold span needs no projection.
    ///
    /// A refused row or span owner blocks reversal with
    /// [`UncertaintyReason::StorageUnavailable`]. A stopped work scope
    /// also blocks publication. The source remains available for retry.
    pub fn reversed(&self) -> ExactCurveResult<Self> {
        self.reversed_controls().map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Reversal,
                CurveFamily2::RationalBezier,
                cause,
            )
        })
    }

    /// Reverse the span for fragment and offset consumers that attach their
    /// own operation and family to a low-level construction failure.
    pub(crate) fn reversed_controls(&self) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let curve = RationalBezierData::new(
                copy_control_row(self.homogeneous_controls().iter().rev())?,
                [self.end().clone(), self.start().clone()],
                self.data.lineage.reversed(),
                self.data.exact_line_image.as_ref().map(LineSeg2::reversed),
            )
            .share()?;
            if let Some(points) = self.data.affine_control_points.get() {
                let _ = curve
                    .data
                    .affine_control_points
                    .set(copy_control_row(points.iter().rev())?);
            }
            Ok(curve)
        })
    }

    /// Returns the exact homogeneous Bernstein controls.
    pub fn homogeneous_controls(&self) -> &[HomogeneousControl2] {
        &self.data.homogeneous_controls
    }

    #[cfg(feature = "interval-ranges")]
    /// Borrow a previously converted homogeneous map without triggering conversion.
    pub(crate) fn cached_homogeneous_power_basis(&self) -> Option<&RationalParametricCurve2> {
        self.data.homogeneous_power_basis.get()
    }

    /// Preserve a refused coefficient workspace when an affine point,
    /// first derivative or higher jet has only a classification channel.
    fn classified_power_basis(&self) -> Classification<&RationalParametricCurve2> {
        match self.homogeneous_power_basis() {
            Ok(basis) => Classification::Decided(basis),
            Err(CurveError::UncertainFiniteCurveProjection { reason }) => {
                Classification::Uncertain(reason)
            }
            Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
        }
    }

    /// Convert both weighted coordinates and the weight to ascending powers.
    /// Reserve each input row and convert it before starting the next.
    /// Share only a complete map across clones. A refused row or conversion
    /// leaves the cache unset by this attempt and allows retry.
    pub(crate) fn homogeneous_power_basis(&self) -> CurveResult<&RationalParametricCurve2> {
        if let Some(power_basis) = self.data.homogeneous_power_basis.get() {
            return Ok(power_basis);
        }
        let basis = self.compute_homogeneous_power_basis()?;
        let _ = self.data.homogeneous_power_basis.set(basis);
        Ok(self
            .data
            .homogeneous_power_basis
            .get()
            .expect("homogeneous power basis was initialized"))
    }

    /// Convert the three Bernstein columns without reading or warming
    /// the native basis cache. Reserve each input before cloning it.
    /// A refused projection drops earlier rows and returns its reason.
    pub(crate) fn compute_homogeneous_power_basis(&self) -> CurveResult<RationalParametricCurve2> {
        let controls = self.homogeneous_controls();
        let convert = |coordinate: fn(&HomogeneousControl2) -> &Real| {
            let mut row =
                crate::policy::require_projection(crate::storage::workspace(controls.len()))?;
            row.extend(controls.iter().map(coordinate).cloned());
            bernstein_to_power_coefficients(row)
        };
        let x = convert(|p| &p.x)?;
        let y = convert(|p| &p.y)?;
        let weight = convert(|p| &p.weight)?;
        Ok(RationalParametricCurve2::new(x, y, weight))
    }

    /// Share only a complete numerator for the requested coordinate. Concurrent
    /// callers serialize construction per axis. A refused attempt leaves the
    /// slot empty, and denied callers may not consume a previously filled slot.
    fn axis_derivative_numerator_bernstein(&self, axis: Axis2) -> Classification<&[Real]> {
        decided!(decided_after_work(()));
        let cache = match axis {
            Axis2::X => &self.data.x_derivative_numerator_bernstein,
            Axis2::Y => &self.data.y_derivative_numerator_bernstein,
        };
        match cache.get_or_try_init(|| {
            match self.compute_axis_derivative_numerator_bernstein(axis) {
                Classification::Decided(row) => Ok(row),
                Classification::Uncertain(reason) => Err(reason),
            }
        }) {
            Ok(row) => decided_after_work(row.as_slice()),
            Err(reason) => Classification::Uncertain(reason),
        }
    }

    /// Form N′W − NW′ at degree `2n - 1` from the weighted coordinate N
    /// and denominator W. Reserve each row before filling it. Dimension and
    /// slot failures are storage refusals. Unavailable exact factors leave
    /// the construction unsupported.
    fn compute_axis_derivative_numerator_bernstein(
        &self,
        axis: Axis2,
    ) -> Classification<Vec<Real>> {
        use crate::storage::workspace;
        let degree = self.degree();
        let Some(derivative_degree) = degree.checked_sub(1) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let Some(count) = degree.checked_mul(2) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let product_degree = count - 1;
        let Ok(n) = u64::try_from(degree) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let degree_scale = Real::from(n);
        let controls = self.homogeneous_controls();
        let mut weighted_coordinates = decided!(workspace(controls.len()));
        weighted_coordinates.extend(
            controls
                .iter()
                .map(|point| match axis {
                    Axis2::X => &point.x,
                    Axis2::Y => &point.y,
                })
                .cloned(),
        );
        /// Multiply successive Bernstein differences by the degree, taking
        /// weights directly from the net and coordinates from the selected row.
        fn differences<T>(
            row: &[T],
            value: impl Fn(&T) -> &Real,
            scale: &Real,
        ) -> Classification<Vec<Real>> {
            let mut values = decided!(workspace(row.len() - 1));
            values.extend(
                row.windows(2)
                    .map(|pair| scale * (value(&pair[1]) - value(&pair[0]))),
            );
            decided_after_work(values)
        }
        let coordinate_derivative =
            decided!(differences(&weighted_coordinates, |x| x, &degree_scale));
        let weight_derivative = decided!(differences(
            controls,
            HomogeneousControl2::weight,
            &degree_scale
        ));
        let mut coefficients = decided!(workspace(count));
        for product_index in 0..=product_degree {
            let mut coefficient = Real::zero();
            let derivative_start = product_index.saturating_sub(degree);
            let derivative_end = derivative_degree.min(product_index);
            for (derivative_index, derivative_coordinate) in coordinate_derivative
                .iter()
                .enumerate()
                .take(derivative_end + 1)
                .skip(derivative_start)
            {
                let coordinate_index = product_index - derivative_index;
                let Some(scale) = exact_binomial_product(
                    derivative_degree,
                    derivative_index,
                    degree,
                    coordinate_index,
                ) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let product_difference = derivative_coordinate
                    * controls[coordinate_index].weight()
                    - &weighted_coordinates[coordinate_index]
                        * &weight_derivative[derivative_index];
                coefficient += scale * product_difference;
            }
            let Some(basis_scale) = exact_binomial(product_degree, product_index) else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            let Ok(value) = coefficient / basis_scale else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            coefficients.push(value);
        }
        decided_after_work(coefficients)
    }

    /// Clear the weight in one coordinate equation for point incidence.
    /// A certified identity imposes no restriction. Otherwise construction of
    /// the root polynomial can fail or leave its degree undecided.
    fn point_axis_polynomial(
        &self,
        target: &Real,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameterPolynomial>>> {
        let power_basis = self.homogeneous_power_basis()?;
        let coordinate = match axis {
            Axis2::X => &power_basis.x_numerator,
            Axis2::Y => &power_basis.y_numerator,
        };
        let coefficients = coordinate
            .iter()
            .zip(&power_basis.weight)
            .map(|(coordinate, weight)| coordinate - target * weight)
            .collect::<Vec<_>>();
        if coefficients
            .iter()
            .all(|control| is_zero(control, policy) == Some(true))
        {
            return Ok(Classification::Decided(None));
        }
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy)
            .map(|polynomial| polynomial.map(Some))
    }

    /// Check projected parameter pairs against the original curves, permitting both
    /// orders and equal parameter values for independent operands.
    fn replay_intersection_candidates(
        &self,
        other: &Self,
        first_parameters: &[BezierParameter2],
        second_parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        self.replay_intersection_candidates_with_pair_filter(
            other,
            first_parameters,
            second_parameters,
            false,
            None,
            None,
            policy,
        )
    }

    /// Use a graph inverse when applicable or replay candidate pairs in the requested
    /// order. Preserve unresolved candidates alongside proved contacts and propagate
    /// resource refusals. Simple algebraic roots schedule a strict tangent check.
    /// Only a nonzero determinant certifies a transverse visit here.
    fn replay_intersection_candidates_with_pair_filter(
        &self,
        other: &Self,
        first_parameters: &[BezierParameter2],
        second_parameters: &[BezierParameter2],
        unordered_self_pairs: bool,
        pair_equations: Option<&[BivariatePolynomial; 2]>,
        mut certified_pair_point_evidence: Option<
            &mut dyn FnMut(&BezierParameter2) -> CurveResult<Option<CurvePoint2>>,
        >,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        decided!(decided_after_work(()), Ok);
        if !unordered_self_pairs
            && let Some(contacts) = decided!(
                self.replay_candidates_through_polynomial_graph(other, first_parameters, policy)?,
                Ok
            )
        {
            return Ok(RationalBezierIntersectionContacts2::complete(contacts));
        }
        // Candidate image intervals are useful observations, but they are not
        // sufficient pair-inequality certificates. In particular, separately
        // evaluated resultant roots once produced disjoint enclosures for a
        // real rational/cubic contact. Replay every candidate pair through the
        // exact algebraic coordinate comparison instead.
        let replay_slots = |count| {
            let mut slots = decided!(crate::storage::workspace(count));
            slots.resize_with(count, || None::<Option<CandidatePointReplay>>);
            Classification::Decided(slots)
        };
        let mut first_replays = decided!(replay_slots(first_parameters.len()), Ok);
        let mut second_replays = decided!(replay_slots(second_parameters.len()), Ok);
        let simple_roots = |parameters: &[BezierParameter2]| {
            crate::storage::collect_exact(
                parameters
                    .iter()
                    .map(|parameter| candidate_parameter_is_simple_root(parameter, policy)),
            )
        };
        let first_simple_roots = decided!(simple_roots(first_parameters)?, Ok);
        let second_simple_roots = decided!(simple_roots(second_parameters)?, Ok);
        let mut pair_replay_cache =
            crate::bezier_offset::BivariateParameterPairReplayCache::default();
        let mut incomplete = false;
        let mut contacts = Vec::new();
        // A square-free carrier selects the right parameter, but even
        // a multiple contact can have a simple root on that carrier.
        // Build the tangent determinant once, only for matched candidates
        // that would otherwise be reported as transverse.
        let mut tangent_cross = None;
        let mut record =
            |i: usize, j: usize, point: CurvePoint2| -> CurveResult<Classification<()>> {
                let first = &first_parameters[i];
                let second = &second_parameters[j];
                let tangent_cross_sign = if first_simple_roots[i] && second_simple_roots[j] {
                    let cross = match &tangent_cross {
                        Some(cross) => cross,
                        None => tangent_cross.insert(decided!(
                            rational_pair_tangent_cross_polynomial(
                                self.homogeneous_power_basis()?,
                                other.homogeneous_power_basis()?,
                            ),
                            Ok
                        )),
                    };
                    let sign = policy.strict_predicate_pass(|| {
                        crate::bezier_offset::signed_bivariate_at_parameter_pair(
                            cross, first, second, policy,
                        )
                    })?;
                    decided!(crate::policy::optional_predicate(sign), Ok)
                } else {
                    None
                };
                Ok(crate::storage::push(
                    &mut contacts,
                    RationalBezierIntersectionContact2 {
                        first_parameter: first.clone(),
                        second_parameter: second.clone(),
                        point,
                        certified_transverse: matches!(
                            tangent_cross_sign,
                            Some(RealSign::Positive | RealSign::Negative)
                        ),
                        tangent_cross_sign,
                    },
                ))
            };
        for first_index in 0..first_parameters.len() {
            'second_parameter: for second_index in 0..second_parameters.len() {
                decided!(decided_after_work(()), Ok);
                if unordered_self_pairs {
                    match first_parameters[first_index]
                        .cmp_by_refinement_with_policy(&second_parameters[second_index], policy)?
                    {
                        Classification::Decided(Ordering::Less) => {}
                        Classification::Decided(Ordering::Equal | Ordering::Greater) => continue,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                let projected_pair = if let Some(equations) = pair_equations {
                    let replay = crate::bezier_offset::replay_projected_bivariate_parameter_pair(
                        equations,
                        &first_parameters[first_index],
                        &second_parameters[second_index],
                        policy,
                        CurveIntersectionResultantConfig {
                            min_precision: RATIONAL_INTERSECTION_RESULTANT_PRECISION,
                            max_resultant_degree: MAX_RATIONAL_INTERSECTION_RESULTANT_DEGREE,
                        },
                        &mut pair_replay_cache,
                    )?;
                    match replay {
                        Classification::Decided(false) => continue 'second_parameter,
                        Classification::Decided(true) => Some(true),
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => None,
                    }
                } else {
                    None
                };
                if projected_pair == Some(true) {
                    let point = match exact_contact_point_evidence(
                        self,
                        &first_parameters[first_index],
                        policy,
                    )? {
                        Classification::Decided(point) => Some(point),
                        Classification::Uncertain(UncertaintyReason::Boundary) => {
                            incomplete = true;
                            continue;
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => {
                            match certified_pair_point_evidence.as_deref_mut() {
                                Some(fallback) => fallback(&first_parameters[first_index])?,
                                None => None,
                            }
                        }
                    };
                    let Some(point) = point else {
                        incomplete = true;
                        continue;
                    };
                    decided!(record(first_index, second_index, point)?, Ok);
                    continue;
                }
                if first_replays[first_index].is_none() {
                    first_replays[first_index] =
                        Some(self.candidate_point_replay(&first_parameters[first_index], policy)?);
                }
                if second_replays[second_index].is_none() {
                    second_replays[second_index] = Some(
                        other.candidate_point_replay(&second_parameters[second_index], policy)?,
                    );
                }
                let (Some(first_replay), Some(second_replay)) = (
                    first_replays[first_index].as_ref().and_then(Option::as_ref),
                    second_replays[second_index]
                        .as_ref()
                        .and_then(Option::as_ref),
                ) else {
                    incomplete = true;
                    continue;
                };
                match decided!(
                    candidate_points_equal(first_replay, second_replay, policy),
                    Ok
                ) {
                    Some(true) => decided!(
                        record(first_index, second_index, first_replay.evidence.clone())?,
                        Ok
                    ),
                    Some(false) => {}
                    None => {
                        // Coordinate-image representations carry validated
                        // isolating intervals for the actual replayed image
                        // roots. Unlike the former independently evaluated
                        // parameter bounds, disjoint represented-root
                        // intervals are a sound certificate that this
                        // Cartesian candidate pair is not one contact.
                        if candidate_point_representations_disjoint(
                            first_replay,
                            second_replay,
                            policy,
                        ) {
                            continue;
                        }
                        match self.parameter_pair_same_point_by_incidence(
                            other,
                            &first_parameters[first_index],
                            &second_parameters[second_index],
                            policy,
                        )? {
                            Classification::Decided(true) => {
                                decided!(
                                    record(
                                        first_index,
                                        second_index,
                                        first_replay.evidence.clone()
                                    )?,
                                    Ok
                                );
                            }
                            Classification::Decided(false) => {}
                            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                                return Ok(Classification::Uncertain(reason));
                            }
                            Classification::Uncertain(_) => incomplete = true,
                        }
                    }
                }
            }
        }
        decided!(decided_after_work(()), Ok);
        if incomplete {
            return Ok(Classification::Decided(
                RationalBezierIntersectionContacts2::Incomplete {
                    contacts: decided!(crate::storage::share_slice(contacts), Ok),
                    candidates: CurveIntersectionCandidates2::Candidates {
                        first_parameters: decided!(crate::storage::copy(first_parameters), Ok),
                        second_parameters: decided!(crate::storage::copy(second_parameters), Ok),
                    },
                },
            ));
        }
        Ok(RationalBezierIntersectionContacts2::complete(contacts))
    }

    /// Recover the unique graph parameter from the independent affine coordinate of a
    /// finite image. Discard out-of-domain preimages and allow general replay if the
    /// shortcut is inconclusive.
    fn replay_candidates_through_polynomial_graph(
        &self,
        other: &Self,
        first_parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Vec<RationalBezierIntersectionContact2>>>> {
        if first_parameters.is_empty() {
            return Ok(Classification::Decided(None));
        }
        if decided!(
            crate::policy::optional_predicate(self.denominator_sign(&CurveParameterRange2::unit())),
            Ok
        )
        .is_none()
        {
            return Ok(Classification::Decided(None));
        }
        let mut graph = None;
        for axis in [Axis2::X, Axis2::Y] {
            graph = decided!(
                crate::policy::optional_coordinate_proof(other.polynomial_graph(axis, policy)),
                Ok
            )
            .flatten();
            if graph.is_some() {
                break;
            }
        }
        let Some(graph) = graph else {
            return Ok(Classification::Decided(None));
        };
        // The graph coordinate is affine and injective in `other`'s complex
        // parameter. Every finite resultant root of `self` therefore has at
        // most one matching parameter on `other`, obtained by this exact
        // rational image. A real mapped value in `[0, 1]` is the resultant's
        // finite contact; an out-of-range value is a certified non-contact.
        let basis = self.homogeneous_power_basis()?;
        let coordinate = match graph.axis {
            Axis2::X => &basis.x_numerator,
            Axis2::Y => &basis.y_numerator,
        };
        let numerator = subtract_power_polynomials(
            coordinate,
            &scale_power_polynomial(&basis.weight, &graph.origin),
        );
        let denominator = scale_power_polynomial(&basis.weight, &graph.scale);
        let mut contacts = decided!(crate::storage::workspace(first_parameters.len()), Ok);
        for first_parameter in first_parameters {
            let root = parameter_root_representation(first_parameter, policy)?;
            let candidate = match conic_parameter_candidate(
                &root.polynomial_coefficients,
                (&numerator, &denominator),
                policy,
            )? {
                Classification::Decided(candidate) => candidate,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => return Ok(Classification::Decided(None)),
            };
            let mapped = match real_coefficient_rational_image_parameter(
                first_parameter,
                &candidate,
                policy,
            )? {
                Classification::Decided(Some(mapped)) => mapped,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {
                    match rational_image_parameter(&root, &candidate, policy)? {
                        Classification::Decided(Some(mapped)) => mapped,
                        Classification::Decided(None) => continue,
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => return Ok(Classification::Decided(None)),
                    }
                }
            };
            let Some(point) = decided!(
                crate::policy::optional_predicate(exact_contact_point_evidence(
                    other, &mapped, policy
                )?),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            contacts.push(RationalBezierIntersectionContact2 {
                first_parameter: first_parameter.clone(),
                second_parameter: mapped,
                point,
                certified_transverse: false,
                tangent_cross_sign: None,
            });
        }
        Ok(decided_after_work(Some(contacts)))
    }

    /// Evaluate an exact parameter directly. For an algebraic parameter, refine up to
    /// 128 steps seeking both represented coordinates. Missing projections yield None.
    fn candidate_point_replay(
        &self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Option<CandidatePointReplay>> {
        match parameter {
            BezierParameter2::Exact(parameter) => {
                let point = match self.point_at_classified(parameter, policy) {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(_) => return Ok(None),
                };
                Ok(Some(CandidatePointReplay {
                    x: AlgebraicRootRepresentation::from_exact_value(point.x())?,
                    y: AlgebraicRootRepresentation::from_exact_value(point.y())?,
                    evidence: CurvePoint2::from(point),
                }))
            }
            BezierParameter2::Algebraic(parameter) => {
                let source = BezierParameter2::Algebraic(parameter.clone());
                let mut refinement = BezierParameterRefinement2::new(&source, policy);
                for refinement_steps in [16, 32, 64, 128] {
                    let refined =
                        crate::storage::require_slots(refinement.refine_to(refinement_steps)?)?;
                    let BezierParameter2::Algebraic(refined) = refined else {
                        return self.candidate_point_replay(refined, policy);
                    };
                    let Classification::Decided(image) =
                        self.point_at_algebraic_parameter(refined, policy)?
                    else {
                        continue;
                    };
                    let (Some(x), Some(y)) = (
                        image.x().and_then(|coordinate| coordinate.representation()),
                        image.y().and_then(|coordinate| coordinate.representation()),
                    ) else {
                        continue;
                    };
                    return Ok(Some(CandidatePointReplay {
                        x: x.clone(),
                        y: y.clone(),
                        evidence: CurvePoint2::from(image),
                    }));
                }
                Ok(None)
            }
        }
    }

    /// Evaluate an available scalar parameter, solve point incidence on the other unit
    /// span and compare its selected parameters with the target. Without a scalar
    /// parameter or a deciding incidence proof the pair can remain unresolved.
    fn parameter_pair_same_point_by_incidence(
        &self,
        other: &Self,
        first: &BezierParameter2,
        second: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let (point, curve, target) = match (first.scalar(), second.scalar()) {
            (Some(parameter), _) => {
                let point = decided!(self.point_at_classified(parameter, policy), Ok);
                (point, other, second)
            }
            (None, Some(parameter)) => {
                let point = decided!(other.point_at_classified(parameter, policy), Ok);
                (point, self, first)
            }
            (None, None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
        };
        match curve.point_incidence_on_range(
            &point,
            &crate::CurveParameterRange2::unit(),
            policy,
        )? {
            Classification::Decided(RationalBezierPointIncidence2::EntireCurve) => {
                Ok(Classification::Decided(true))
            }
            Classification::Decided(RationalBezierPointIncidence2::Parameters(parameters)) => {
                let mut uncertain = None;
                for parameter in parameters {
                    match parameter.same_value(target, policy)? {
                        Classification::Decided(true) => {
                            return Ok(Classification::Decided(true));
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => uncertain = Some(reason),
                    }
                }
                Ok(uncertain.map_or(Classification::Decided(false), Classification::Uncertain))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Certifies the denominator sign on the requested closed parameter range.
    /// Unit control-weight and cached proofs remain optional accelerators;
    /// exterior and selected bounds use the shared finite-domain authority.
    pub(crate) fn denominator_sign(
        &self,
        range: &crate::CurveParameterRange2,
    ) -> Classification<RealSign> {
        let classify = || -> CurveResult<Classification<RealSign>> {
            let strict = &CurveContext::STRICT;
            let unit = crate::CurveParameterRange2::unit();
            let is_unit = range.scalar_endpoints().is_some_and(|(start, end)| {
                (start == &Real::zero() && end == &Real::one())
                    || (start == &Real::one() && end == &Real::zero())
            });
            let inside_unit = is_unit
                || decided!(
                    crate::policy::optional_coordinate_proof(
                        crate::bezier_split::CurveParameterDomain2::new(&unit, None)
                            .contains_finite_range(range, strict)
                    ),
                    Ok
                ) == Some(true);
            if inside_unit {
                if let Some(sign) = self.data.unit_weight_sign.get() {
                    return Ok(Classification::Decided(*sign));
                }
                if let Some(sign) = decided!(
                    crate::policy::optional_predicate(self.control_weight_sign()),
                    Ok
                ) {
                    // The control hull proves the whole unit interval, even
                    // when this caller needs only one subrange.
                    let _ = self.data.unit_weight_sign.set(sign);
                    return Ok(Classification::Decided(sign));
                }
            }
            let weight = &self.homogeneous_power_basis()?.weight;
            match crate::bezier_offset::polynomial_is_nonzero_on_parameter_range(
                weight, range, strict,
            )? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            let sign = range.start().polynomial_sign(weight, strict)?;
            if let Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) = sign
            {
                // A proof on a proper subrange or a different chart cannot
                // replace the whole-unit certificate.
                if is_unit {
                    let _ = self.data.unit_weight_sign.set(sign);
                }
                Ok(Classification::Decided(sign))
            } else {
                Ok(match sign {
                    Classification::Decided(RealSign::Zero) => {
                        Classification::Uncertain(UncertaintyReason::Boundary)
                    }
                    result => result,
                })
            }
        };
        match crate::policy::classify_result_with_work(classify) {
            Ok(result) => result,
            Err(CurveError::UncertainFiniteCurveProjection { reason })
                if reason.is_resource_failure() =>
            {
                Classification::Uncertain(reason)
            }
            Err(CurveError::StorageUnavailable) => {
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            }
            Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
        }
    }

    /// Gives finite geometric queries a represented, pole-free discovery chart.
    /// The returned bounds schedule cells; the caller's exact range still owns
    /// admission. An excluded pole in a selected endpoint's outer isolator must
    /// not become a component boundary or a point at infinity.
    pub(crate) fn finite_discovery_envelope(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameterRange2>> {
        policy.strict_predicate_pass(|| {
            let ([start, end], [lower, upper]) = decided!(
                CurveParameterDomain2::new(range, None).finite_envelope(policy)?,
                Ok
            );
            // Discovery bounds schedule algebra; they need no incidence with
            // an authored endpoint. Keep irrational endpoint expressions out
            // of fiber subdivision and Sturm boundary coefficients. Any pole
            // admitted by this outward enclosure is clipped below against the
            // original exact endpoints. Unavailable enclosures retain the
            // existing exact path rather than restricting representability.
            let outward = |value: &Real, side: usize| {
                if value.exact_rational_ref().is_some() {
                    return value.clone();
                }
                value
                    .certified_dyadic_interval(-4)
                    .map_or_else(|| value.clone(), |bounds| Real::new(bounds[side].clone()))
            };
            let lower = outward(lower, 0);
            let upper = outward(upper, 1);
            let envelope = CurveParameterRange2::new_validated(
                CurveParameter2::from(lower.clone()),
                CurveParameter2::from(upper.clone()),
            );
            if matches!(
                decided!(
                    crate::policy::optional_predicate(self.denominator_sign(&envelope)),
                    Ok
                ),
                Some(RealSign::Positive | RealSign::Negative)
            ) {
                return Ok(Classification::Decided(envelope));
            }
            let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
                decided!(
                    crate::storage::copy(&self.homogeneous_power_basis()?.weight),
                    Ok
                ),
                policy,
            ) {
                Ok(Classification::Decided(polynomial)) => polynomial,
                Err(CurveError::InvalidBezierPolynomial) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Ok(Classification::Uncertain(reason)) => {
                    return Ok(Classification::Uncertain(reason));
                }
                Err(error) => return Err(error),
            };
            let poles = decided!(
                CurveParameterDomain2::new(&envelope, None).finite_roots(&polynomial, policy)?,
                Ok
            );
            let mut left_pole: Option<CurveParameter2> = None;
            let mut right_pole: Option<CurveParameter2> = None;
            for pole in poles {
                let pole = CurveParameter2::from(pole);
                match pole.cmp_by_refinement(start, policy)? {
                    Classification::Decided(std::cmp::Ordering::Less) => {
                        let replace = match &left_pole {
                            None => true,
                            Some(previous) => match pole.cmp_by_refinement(previous, policy)? {
                                Classification::Decided(order) => {
                                    order == std::cmp::Ordering::Greater
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            },
                        };
                        if replace {
                            left_pole = Some(pole);
                        }
                        continue;
                    }
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Decided(std::cmp::Ordering::Greater) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                match pole.cmp_by_refinement(end, policy)? {
                    Classification::Decided(std::cmp::Ordering::Greater) => {
                        let replace = match &right_pole {
                            None => true,
                            Some(previous) => match pole.cmp_by_refinement(previous, policy)? {
                                Classification::Decided(order) => order == std::cmp::Ordering::Less,
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            },
                        };
                        if replace {
                            right_pole = Some(pole);
                        }
                    }
                    Classification::Decided(_) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let lower = match left_pole {
                Some(pole) => decided!(pole.strict_scalar_between_ordered(start, policy)?, Ok),
                None => lower.clone(),
            };
            let upper = match right_pole {
                Some(pole) => decided!(end.strict_scalar_between_ordered(&pole, policy)?, Ok),
                None => upper.clone(),
            };
            Ok(Classification::Decided(
                CurveParameterRange2::new_validated(
                    CurveParameter2::from(lower),
                    CurveParameter2::from(upper),
                ),
            ))
        })
    }

    /// Certify that all Bernstein control weights are positive or all are negative.
    /// A zero or mixed sign declines the hull certificate with `Boundary`.
    pub(crate) fn control_weight_sign(&self) -> Classification<RealSign> {
        match homogeneous_controls_common_weight_sign(self.homogeneous_controls()) {
            Classification::Decided(Some(sign)) => Classification::Decided(sign),
            Classification::Decided(None) => Classification::Uncertain(UncertaintyReason::Boundary),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        }
    }

    /// Test whether one common homogeneous scale relates every aligned coordinate.
    /// Compare cross products against the first weights to avoid division. An undecided
    /// zero test yields no answer.
    fn same_projective_control_net(
        &self,
        other: &Self,
        reversed: bool,
        policy: &CurveContext,
    ) -> Option<bool> {
        if self.degree() != other.degree() {
            return Some(false);
        }
        let degree = self.degree();
        let left = self.homogeneous_controls();
        let right = other.homogeneous_controls();
        let left_weight = left[0].weight();
        let right_weight = right[if reversed { degree } else { 0 }].weight();
        for (index, first) in left.iter().enumerate() {
            let other_index = if reversed { degree - index } else { index };
            let second = &right[other_index];
            for (a, b) in [
                (&first.x, &second.x),
                (&first.y, &second.y),
                (&first.weight, &second.weight),
            ] {
                if !is_zero(&(a * right_weight - b * left_weight), policy)? {
                    return Some(false);
                }
            }
        }
        Some(true)
    }

    /// After optional reversal, test common scaling first, then require matching affine
    /// controls and a positive geometric weight ratio. This certifies a parameter
    /// relation without proving the authored domain pole-free.
    fn endpoint_parameter_relation(
        &self,
        other: &Self,
        reversed: bool,
        policy: &CurveContext,
    ) -> Classification<Option<RationalBezierEndpointParameterRelation2>> {
        crate::policy::classify_with_work(|| {
            if self.degree() != other.degree() {
                return Classification::Decided(None);
            }
            if self.same_projective_control_net(other, reversed, policy) == Some(true) {
                return Classification::Decided(Some(
                    RationalBezierEndpointParameterRelation2::Affine,
                ));
            }
            let (Some(first_controls), Some(second_controls)) = (
                decided!(crate::policy::optional_predicate(
                    self.project_affine_controls()
                )),
                decided!(crate::policy::optional_predicate(
                    other.project_affine_controls()
                )),
            ) else {
                return Classification::Decided(None);
            };
            let degree = self.degree();
            let left = self.homogeneous_controls();
            let right = other.homogeneous_controls();
            let left_weight = left[0].weight();
            let right_weight = right[if reversed { degree } else { 0 }].weight();
            for (index, control) in first_controls.iter().enumerate() {
                let other_index = if reversed { degree - index } else { index };
                match is_zero(
                    &control.distance_squared(&second_controls[other_index]),
                    policy,
                ) {
                    Some(true) => {}
                    Some(false) => return Classification::Decided(None),
                    None => return Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
            let mut affine_unresolved = false;
            let mut affine = true;
            for (index, weight) in self.weights().enumerate() {
                let other_index = if reversed { degree - index } else { index };
                let difference = weight * right_weight - right[other_index].weight() * left_weight;
                match is_zero(&difference, policy) {
                    Some(true) => {}
                    Some(false) => {
                        affine = false;
                        affine_unresolved = false;
                        break;
                    }
                    None => affine_unresolved = true,
                }
            }
            if affine && !affine_unresolved {
                return Classification::Decided(Some(
                    RationalBezierEndpointParameterRelation2::Affine,
                ));
            }
            // A positive endpoint-projective scale preserves the finite unit
            // domain even when Bernstein weights have mixed signs. The full
            // homogeneous weight identity below certifies the reparameterization;
            // a same-sign control hull is not part of that theorem.
            let other_first = if reversed { degree - 1 } else { 1 };
            let scale_numerator = right[other_first].weight() * left_weight;
            let scale_denominator = left[1].weight() * right_weight;
            let scale = match scale_numerator / scale_denominator {
                Ok(value) => value,
                Err(error) => {
                    return Classification::Uncertain(UncertaintyReason::from_real_division(error));
                }
            };
            match real_sign(&scale, policy) {
                Some(RealSign::Positive) => {}
                Some(_) if affine_unresolved => {
                    return Classification::Uncertain(UncertaintyReason::RealSign);
                }
                Some(_) => return Classification::Decided(None),
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
            let mut scale_power = Real::one();
            for (index, weight) in self.weights().enumerate() {
                let other_index = if reversed { degree - index } else { index };
                let difference = right[other_index].weight() * left_weight
                    - &scale_power * weight * right_weight;
                match is_zero(&difference, policy) {
                    Some(true) => {}
                    Some(false) if affine_unresolved => {
                        return Classification::Uncertain(UncertaintyReason::RealSign);
                    }
                    Some(false) => return Classification::Decided(None),
                    None => return Classification::Uncertain(UncertaintyReason::RealSign),
                }
                scale_power *= &scale;
            }
            Classification::Decided(Some(RationalBezierEndpointParameterRelation2::Projective(
                scale,
            )))
        })
    }

    /// Elevate the lower-degree net before comparing projective controls. Preserve a
    /// blocked elevation and distinguish a missing sign from a proved mismatch.
    pub(crate) fn same_projective_control_net_degree_aligned(
        &self,
        other: &Self,
        reversed: bool,
        policy: &CurveContext,
    ) -> Classification<bool> {
        crate::policy::classify_with_work(|| {
            let comparison = match self.degree().cmp(&other.degree()) {
                std::cmp::Ordering::Equal => {
                    self.same_projective_control_net(other, reversed, policy)
                }
                std::cmp::Ordering::Less => match self.elevated_to_degree(other.degree()) {
                    Ok(elevated) => elevated.same_projective_control_net(other, reversed, policy),
                    Err(ExactCurveError::Blocked(blocker)) => {
                        return Classification::Uncertain(blocker.reason());
                    }
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::Real(_) | CurveError::Scalar(_),
                        ..
                    }) => return Classification::Uncertain(UncertaintyReason::RealSign),
                    Err(ExactCurveError::Invalid { .. }) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                },
                std::cmp::Ordering::Greater => match other.elevated_to_degree(self.degree()) {
                    Ok(elevated) => self.same_projective_control_net(&elevated, reversed, policy),
                    Err(ExactCurveError::Blocked(blocker)) => {
                        return Classification::Uncertain(blocker.reason());
                    }
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::Real(_) | CurveError::Scalar(_),
                        ..
                    }) => return Classification::Uncertain(UncertaintyReason::RealSign),
                    Err(ExactCurveError::Invalid { .. }) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                },
            };
            comparison.map_or_else(
                || Classification::Uncertain(UncertaintyReason::RealSign),
                Classification::Decided,
            )
        })
    }

    /// Recover a shared-component correspondence from an injective lineage, a whole-net
    /// identity or partial overlap. A degenerate resultant alone cannot certify which
    /// branches meet.
    fn image_overlap(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<RationalBezierSharedComponentReplay> {
        crate::policy::classify_with_work(|| {
            match self.lineage_overlap(other, policy) {
                Classification::Decided(Some(overlap)) => {
                    return Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
                        overlap,
                    ));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
            if self.degree() == other.degree() {
                for reversed in [false, true] {
                    match self.endpoint_parameter_relation(other, reversed, policy) {
                        Classification::Decided(Some(_)) => {
                            return complete_rational_bezier_image_overlap(reversed);
                        }
                        Classification::Decided(None) => {}
                        Classification::Uncertain(reason) => {
                            return Classification::Uncertain(reason);
                        }
                    }
                }
            } else {
                for reversed in [false, true] {
                    match self.same_projective_control_net_degree_aligned(other, reversed, policy) {
                        Classification::Decided(true) => {
                            return complete_rational_bezier_image_overlap(reversed);
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => {
                            return Classification::Uncertain(reason);
                        }
                    }
                }
            }
            self.partial_image_overlap(other, policy)
        })
    }

    /// Use shared lineage only when both local charts have nonzero width inside a
    /// certified injective unit source. Otherwise defer to image replay.
    fn lineage_overlap(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<Option<RationalBezierIntersectionOverlap2>> {
        if !Shared::ptr_eq(&self.data.lineage.root, &other.data.lineage.root) {
            return Classification::Decided(None);
        }
        decided!(self.retain_root_image_injectivity(policy));
        decided!(other.retain_root_image_injectivity(policy));
        if !self.has_injective_root_chart(policy) || !other.has_injective_root_chart(policy) {
            return Classification::Decided(None);
        }

        self.retained_source_parameter_overlap(other, policy)
    }

    /// Intersect the two oriented root ranges and return paired local bounds. The caller
    /// must separately consider contacts at distinct parameters of a noninjective source.
    fn retained_source_parameter_overlap(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<Option<RationalBezierIntersectionOverlap2>> {
        if !Shared::ptr_eq(&self.data.lineage.root, &other.data.lineage.root) {
            return Classification::Decided(None);
        }
        oriented_param_range_overlap(&self.data.lineage.range, &other.data.lineage.range, policy)
            .map(|overlap| {
                overlap.map(|overlap| RationalBezierIntersectionOverlap2 {
                    first_range: BezierParameterRange2::from_exact(
                        overlap.first.start().clone(),
                        overlap.first.end().clone(),
                    ),
                    second_range: BezierParameterRange2::from_exact(
                        overlap.second.start().clone(),
                        overlap.second.end().clone(),
                    ),
                    orientation: if overlap.same_orientation {
                        CurveOverlapOrientation2::Same
                    } else {
                        CurveOverlapOrientation2::Reversed
                    },
                    endpoint_inclusion: [true, true],
                })
            })
    }

    /// Cache a positive strict injectivity proof on the lineage only for a span
    /// covering the entire original unit domain, in either direction.
    fn retain_root_image_injectivity(&self, policy: &CurveContext) -> Classification<()> {
        if self
            .data
            .lineage
            .root
            .unit_image_is_injective
            .get()
            .is_some()
        {
            return decided_after_work(());
        }
        let range = &self.data.lineage.range;
        let certified = policy.strict_predicate_pass(|| {
            let covers_root_domain = (compare_reals(range.start(), &Real::zero(), policy)
                == Some(Ordering::Equal)
                && compare_reals(range.end(), &Real::one(), policy) == Some(Ordering::Equal))
                || (compare_reals(range.start(), &Real::one(), policy) == Some(Ordering::Equal)
                    && compare_reals(range.end(), &Real::zero(), policy) == Some(Ordering::Equal));
            decided_after_work(
                covers_root_domain && decided!(self.has_certified_injective_axis(policy)),
            )
        });
        if decided!(certified) {
            let _ = self.data.lineage.root.unit_image_is_injective.set(true);
        }
        Classification::Decided(())
    }

    /// The root theorem covers its original unit domain. A restricted
    /// parameter chart must stay inside it and have nonzero affine scale.
    fn has_injective_root_chart(&self, policy: &CurveContext) -> bool {
        if self.data.lineage.root.unit_image_is_injective.get() != Some(&true) {
            return false;
        }
        let range = &self.data.lineage.range;
        policy.strict_predicate_pass(|| {
            matches!(
                compare_reals(range.start(), range.end(), policy),
                Some(Ordering::Less | Ordering::Greater)
            ) && in_closed_unit_interval(range.start(), policy) == Some(true)
                && in_closed_unit_interval(range.end(), policy) == Some(true)
        })
    }

    /// Try line or conic evidence and collect paired endpoint visits in both directions.
    /// Check polynomial graph containment or compare restricted control nets. Multiple
    /// competing intervals remain unresolved.
    fn partial_image_overlap(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<RationalBezierSharedComponentReplay> {
        let shared_quadratic_conic = decided!(self.shares_implicit_quadratic_conic(other, policy));
        if !shared_quadratic_conic {
            match self.certified_line_image_overlap(other, policy) {
                Classification::Decided(Some(overlap)) => {
                    return Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
                        overlap,
                    ));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }
        let mut contacts = Vec::with_capacity(4);
        for (first_parameter, point) in [
            (Real::zero(), self.start().clone()),
            (Real::one(), self.end().clone()),
        ] {
            if shared_quadratic_conic {
                match shared_conic_endpoint_parameter(self, &first_parameter, other, policy) {
                    Classification::Decided(Some(second_parameter)) => {
                        push_unique_parameter_overlap_contact(
                            &mut contacts,
                            BezierParameter2::Exact(first_parameter.clone()),
                            BezierParameter2::Exact(second_parameter),
                        );
                        continue;
                    }
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) => {
                        return Classification::Uncertain(reason);
                    }
                }
            }
            match other.point_incidence_on_range(
                &point,
                &crate::CurveParameterRange2::unit(),
                policy,
            ) {
                Err(CurveError::Real(_) | CurveError::Scalar(_)) => {
                    return Classification::Uncertain(UncertaintyReason::RealSign);
                }
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
                Ok(Classification::Decided(RationalBezierPointIncidence2::Parameters(
                    parameters,
                ))) => {
                    for second_parameter in parameters {
                        push_unique_parameter_overlap_contact(
                            &mut contacts,
                            BezierParameter2::Exact(first_parameter.clone()),
                            second_parameter,
                        );
                    }
                }
                Ok(Classification::Decided(RationalBezierPointIncidence2::EntireCurve)) => {
                    return Classification::Decided(
                        RationalBezierSharedComponentReplay::Unresolved,
                    );
                }
                Ok(Classification::Uncertain(reason)) => {
                    return Classification::Uncertain(reason);
                }
            }
        }
        for (second_parameter, point) in [
            (Real::zero(), other.start().clone()),
            (Real::one(), other.end().clone()),
        ] {
            if shared_quadratic_conic {
                match shared_conic_endpoint_parameter(other, &second_parameter, self, policy) {
                    Classification::Decided(Some(first_parameter)) => {
                        push_unique_parameter_overlap_contact(
                            &mut contacts,
                            BezierParameter2::Exact(first_parameter),
                            BezierParameter2::Exact(second_parameter.clone()),
                        );
                        continue;
                    }
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) => {
                        return Classification::Uncertain(reason);
                    }
                }
            }
            match self.point_incidence_on_range(
                &point,
                &crate::CurveParameterRange2::unit(),
                policy,
            ) {
                Err(CurveError::Real(_) | CurveError::Scalar(_)) => {
                    return Classification::Uncertain(UncertaintyReason::RealSign);
                }
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
                Ok(Classification::Decided(RationalBezierPointIncidence2::Parameters(
                    parameters,
                ))) => {
                    for first_parameter in parameters {
                        push_unique_parameter_overlap_contact(
                            &mut contacts,
                            first_parameter,
                            BezierParameter2::Exact(second_parameter.clone()),
                        );
                    }
                }
                Ok(Classification::Decided(RationalBezierPointIncidence2::EntireCurve)) => {
                    return Classification::Decided(
                        RationalBezierSharedComponentReplay::Unresolved,
                    );
                }
                Ok(Classification::Uncertain(reason)) => {
                    return Classification::Uncertain(reason);
                }
            }
        }

        if shared_quadratic_conic {
            match overlap_from_parameter_contacts(&contacts, policy) {
                Classification::Decided(Some(overlap)) => {
                    return Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
                        overlap,
                    ));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => {
                    return Classification::Uncertain(reason);
                }
            }
        }

        match self.certified_polynomial_graph_component(other, policy) {
            Ok(Classification::Decided(true)) => {
                match overlap_from_parameter_contacts(&contacts, policy) {
                    Classification::Decided(Some(overlap)) => {
                        return Classification::Decided(
                            RationalBezierSharedComponentReplay::Overlap(overlap),
                        );
                    }
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) => {
                        return Classification::Uncertain(reason);
                    }
                }
            }
            Ok(Classification::Decided(false)) => {}
            Ok(Classification::Uncertain(reason)) => {
                return Classification::Uncertain(reason);
            }
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        }

        let mut overlap = None;
        for first_index in 0..contacts.len() {
            for second_index in first_index + 1..contacts.len() {
                let candidate = decided!(self.overlap_between_contacts(
                    other,
                    &contacts[first_index],
                    &contacts[second_index],
                    policy,
                ));
                let Some(candidate) = candidate else {
                    continue;
                };
                if overlap.is_some() {
                    return Classification::Decided(
                        RationalBezierSharedComponentReplay::Unresolved,
                    );
                }
                overlap = Some(candidate);
            }
        }
        if let Some(overlap) = overlap {
            return Classification::Decided(RationalBezierSharedComponentReplay::Overlap(overlap));
        }
        if decided!(self.has_certified_injective_axis(policy))
            && decided!(other.has_certified_injective_axis(policy))
        {
            let represented = contacts
                .iter()
                .map(|(first, second)| Some((first.scalar()?.clone(), second.scalar()?.clone())))
                .collect::<Option<Vec<_>>>();
            represented.map_or_else(
                || Classification::Decided(RationalBezierSharedComponentReplay::Unresolved),
                |contacts| {
                    Classification::Decided(RationalBezierSharedComponentReplay::Contacts(contacts))
                },
            )
        } else {
            Classification::Decided(RationalBezierSharedComponentReplay::Unresolved)
        }
    }

    /// Require two exact line images with injective charts and a positive-length segment
    /// intersection. Recover both endpoints on each chart and orient the second range to
    /// match the first.
    fn certified_line_image_overlap(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<Option<RationalBezierIntersectionOverlap2>> {
        let (first_line, second_line) = match (
            self.fit_exact_line_image_with_policy(policy),
            other.fit_exact_line_image_with_policy(policy),
        ) {
            (
                Ok(Classification::Decided(BezierLineImageFitRelation::Fit(first))),
                Ok(Classification::Decided(BezierLineImageFitRelation::Fit(second))),
            ) => (first, second),
            (Ok(Classification::Uncertain(reason)), _)
            | (_, Ok(Classification::Uncertain(reason))) => {
                return Classification::Uncertain(reason);
            }
            (Err(CurveError::Real(_) | CurveError::Scalar(_)), _)
            | (_, Err(CurveError::Real(_) | CurveError::Scalar(_))) => {
                return Classification::Uncertain(UncertaintyReason::RealSign);
            }
            (Err(_), _) | (_, Err(_)) => {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            }
            _ => return Classification::Decided(None),
        };
        if !decided!(self.has_certified_injective_axis(policy))
            || !decided!(other.has_certified_injective_axis(policy))
        {
            return Classification::Decided(None);
        }
        let intersection = match first_line
            .line()
            .intersect_line_with_policy(second_line.line(), policy)
        {
            Ok(intersection) => intersection,
            Err(CurveError::Real(_) | CurveError::Scalar(_)) => {
                return Classification::Uncertain(UncertaintyReason::RealSign);
            }
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        };
        let crate::LineLineIntersection::Overlap { segment, .. } = intersection else {
            return match intersection {
                crate::LineLineIntersection::Uncertain { reason } => {
                    Classification::Uncertain(reason)
                }
                _ => Classification::Decided(None),
            };
        };
        let first_start = match unique_point_incidence_parameter(self, segment.start(), policy) {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Classification::Decided(None),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        let first_end = match unique_point_incidence_parameter(self, segment.end(), policy) {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Classification::Decided(None),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        let second_start = match unique_point_incidence_parameter(other, segment.start(), policy) {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Classification::Decided(None),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        let second_end = match unique_point_incidence_parameter(other, segment.end(), policy) {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Classification::Decided(None),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        let first_order = match first_start.cmp_by_interval_with_policy(&first_end, policy) {
            Ok(Classification::Decided(ordering)) => ordering,
            Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        };
        if first_order.is_eq() {
            return Classification::Decided(None);
        }
        let (first_start, first_end, second_start, second_end) = if first_order.is_lt() {
            (first_start, first_end, second_start, second_end)
        } else {
            (first_end, first_start, second_end, second_start)
        };
        let second_order = match second_start.cmp_by_interval_with_policy(&second_end, policy) {
            Ok(Classification::Decided(ordering)) => ordering,
            Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        };
        if second_order.is_eq() {
            return Classification::Decided(None);
        }
        Classification::Decided(Some(RationalBezierIntersectionOverlap2 {
            first_range: BezierParameterRange2::new_validated(first_start, first_end),
            second_range: BezierParameterRange2::new_validated(second_start, second_end),
            orientation: if second_order.is_lt() {
                CurveOverlapOrientation2::Same
            } else {
                CurveOverlapOrientation2::Reversed
            },
            endpoint_inclusion: [true, true],
        }))
    }

    /// Accept an injective root chart or a strictly monotone local axis.
    /// A negative answer lacks a certificate. A refusal stops the search
    /// before a second coordinate can supply a different answer.
    pub(crate) fn has_certified_injective_axis(
        &self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        decided!(decided_after_work(()));
        if self.has_injective_root_chart(policy) {
            return decided_after_work(true);
        }
        // Local axis facts belong to this curve. Only the complete-domain
        // check in retain_root_image_injectivity may certify the root.
        for axis in [Axis2::X, Axis2::Y] {
            if decided!(self.has_certified_injective_axis_on(axis, policy)) {
                return Classification::Decided(true);
            }
        }
        Classification::Decided(false)
    }

    /// Check the unit parameter and finite denominator before looking for
    /// a nonzero derivative component. Preserve a refused axis proof.
    pub(crate) fn derivative_is_certified_nonzero_at(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        crate::policy::classify_result_with_work(|| {
            if in_closed_unit_interval(parameter, policy) != Some(true) {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            match is_zero(
                &Real::eval_poly(&self.homogeneous_power_basis()?.weight, parameter),
                policy,
            ) {
                Some(false) => {}
                Some(true) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
            prove_on_either_axis(|axis| {
                self.axis_derivative_is_certified_nonzero_at(axis, parameter, policy)
            })
        })
    }

    /// Use one-signed Bernstein controls on the interior, or the matching
    /// endpoint coefficient at a boundary. Otherwise isolate the unit roots
    /// and test the parameter for equality with each candidate.
    fn axis_derivative_is_certified_nonzero_at(
        &self,
        axis: Axis2,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let coefficients = decided!(self.axis_derivative_numerator_bernstein(axis), Ok);
        let mut positive = false;
        let mut negative = false;
        let mut coefficients_decided = true;
        for coefficient in coefficients {
            match real_sign(coefficient, policy) {
                Some(RealSign::Positive) => positive = true,
                Some(RealSign::Negative) => negative = true,
                Some(RealSign::Zero) => {}
                None => coefficients_decided = false,
            }
        }
        if coefficients_decided && positive != negative {
            let at_start = compare_reals(parameter, &Real::zero(), policy);
            let at_end = compare_reals(parameter, &Real::one(), policy);
            if at_start == Some(Ordering::Equal) {
                return Ok(Classification::Decided(
                    real_sign(&coefficients[0], policy) != Some(RealSign::Zero),
                ));
            }
            if at_end == Some(Ordering::Equal) {
                return Ok(Classification::Decided(
                    real_sign(
                        coefficients
                            .last()
                            .expect("a rational derivative has Bernstein coefficients"),
                        policy,
                    ) != Some(RealSign::Zero),
                ));
            }
            if matches!(at_start, Some(Ordering::Greater)) && matches!(at_end, Some(Ordering::Less))
            {
                return Ok(Classification::Decided(true));
            }
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        }
        if coefficients_decided && !positive && !negative {
            return Ok(Classification::Decided(false));
        }
        let polynomial = decided!(
            BezierParameterPolynomial::try_new_bernstein_basis_with_policy(
                decided!(crate::storage::copy(coefficients), Ok),
                policy,
            )?,
            Ok
        );
        let roots = decided!(
            polynomial.isolate_unit_interval_roots_with_policy(policy)?,
            Ok
        );
        let parameter = BezierParameter2::Exact(parameter.clone());
        for root in roots {
            match parameter.same_value(&root, policy)? {
                Classification::Decided(true) => return Ok(Classification::Decided(false)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(true))
    }

    /// Require monotonicity and distinct endpoint coordinates on this axis.
    /// Retain geometric uncertainty for callers that require a decision.
    pub(crate) fn injective_axis_proof(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        if !decided!(self.axis_monotonicity_classified(axis, policy)?, Ok) {
            return Ok(Classification::Decided(false));
        }
        let (start, end) = match axis {
            Axis2::X => (self.start().x(), self.end().x()),
            Axis2::Y => (self.start().y(), self.end().y()),
        };
        Ok(match compare_reals(start, end, policy) {
            Some(order) => Classification::Decided(!order.is_eq()),
            None => Classification::Uncertain(UncertaintyReason::Ordering),
        })
    }

    /// Use the local axis as optional evidence. A geometrically unresolved
    /// coordinate allows another proof. A resource refusal must propagate.
    pub(crate) fn has_certified_injective_axis_on(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        decided!(decided_after_work(()));
        crate::policy::optional_coordinate_proof(self.injective_axis_proof(axis, policy))
            .map(|proof| proof == Some(true))
    }

    /// Certifies that the union of two arcs is injective, so a shared
    /// algebraic component meets them only along their parameter
    /// correspondence.
    ///
    /// Individually injective arcs do not suffice: both branches through a
    /// node of the shared component may lie on different arcs. Pieces of one
    /// injective root chart qualify directly. Otherwise both arcs must be
    /// strictly monotone on one common axis, which makes a connected union
    /// through a positive-length overlap injective. Without an overlap
    /// (`meet_at_most_once`), their closed axis intervals must also meet in
    /// at most one value.
    pub(crate) fn has_certified_injective_union(
        &self,
        other: &Self,
        meet_at_most_once: bool,
        policy: &CurveContext,
    ) -> Classification<bool> {
        decided!(decided_after_work(()));
        if Shared::ptr_eq(&self.data.lineage.root, &other.data.lineage.root)
            && self.has_injective_root_chart(policy)
            && other.has_injective_root_chart(policy)
        {
            return decided_after_work(true);
        }
        let coordinate = |point: &Point2, axis| match axis {
            Axis2::X => point.x().clone(),
            Axis2::Y => point.y().clone(),
        };
        let interval = |curve: &Self, axis| {
            let (start, end) = (
                coordinate(curve.start(), axis),
                coordinate(curve.end(), axis),
            );
            match compare_reals(&start, &end, policy)? {
                Ordering::Greater => Some((end, start)),
                _ => Some((start, end)),
            }
        };
        for axis in [Axis2::X, Axis2::Y] {
            if !(decided!(self.has_certified_injective_axis_on(axis, policy))
                && decided!(other.has_certified_injective_axis_on(axis, policy)))
            {
                continue;
            }
            if !meet_at_most_once {
                return decided_after_work(true);
            }
            let (Some((first_low, first_high)), Some((second_low, second_high))) =
                (interval(self, axis), interval(other, axis))
            else {
                continue;
            };
            if compare_reals(&first_high, &second_low, policy).is_some_and(Ordering::is_le)
                || compare_reals(&second_high, &first_low, policy).is_some_and(Ordering::is_le)
            {
                return decided_after_work(true);
            }
        }
        decided_after_work(false)
    }

    /// With a common weight sign and finite controls, check that successive
    /// nonconstant steps agree in direction. A constant coordinate is monotone.
    /// A failed comparison leaves the derivative test available.
    /// Resource refusal stops the proof before derivative fallback.
    fn control_polygon_certifies_axis_monotone(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if decided!(crate::policy::optional_predicate(
            self.control_weight_sign()
        ))
        .is_none()
        {
            return decided_after_work(false);
        }
        let Some(points) = decided!(crate::policy::optional_predicate(
            self.project_affine_controls()
        )) else {
            return decided_after_work(false);
        };
        let mut direction = None;
        for pair in points.windows(2) {
            let first = match axis {
                Axis2::X => pair[0].x(),
                Axis2::Y => pair[0].y(),
            };
            let second = match axis {
                Axis2::X => pair[1].x(),
                Axis2::Y => pair[1].y(),
            };
            let Some(ordering) = compare_reals(first, second, policy) else {
                return decided_after_work(false);
            };
            if ordering.is_eq() {
                continue;
            }
            if direction.is_some_and(|direction| direction != ordering) {
                return decided_after_work(false);
            }
            direction = Some(ordering);
        }
        decided_after_work(true)
    }

    /// Look for a polynomial graph in either coordinate of either operand. Prove the
    /// other span injective in that coordinate and test the graph identity on its entire
    /// unit chart.
    fn certified_polynomial_graph_component(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        for (base, candidate) in [(self, other), (other, self)] {
            for axis in [Axis2::X, Axis2::Y] {
                let graph = match base.polynomial_graph(axis, policy)? {
                    Classification::Decided(Some(graph)) => graph,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                if !decided!(candidate.has_certified_injective_axis_on(axis, policy), Ok) {
                    continue;
                }
                match graph.contains_curve(candidate, policy)? {
                    Classification::Decided(true) => {
                        return Ok(Classification::Decided(true));
                    }
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        Ok(Classification::Decided(false))
    }

    /// Recognize the same retained circle or proportional homogeneous conic coefficients.
    /// A missing quadratic representation declines this proof. A nonzero minor disproves
    /// proportionality.
    fn shares_implicit_quadratic_conic(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if let (Some(first), Some(second)) = (
            self.data.lineage.root.circular_conic.get(),
            other.data.lineage.root.circular_conic.get(),
        ) && (first == second
            || (is_zero(&first.center.distance_squared(&second.center), policy) == Some(true)
                && is_zero(&(&first.radius_squared - &second.radius_squared), policy)
                    == Some(true)))
        {
            return Classification::Decided(true);
        }
        let first = match self.implicit_quadratic_conic(policy) {
            Classification::Decided(Some(coefficients)) => coefficients,
            Classification::Decided(None) => return Classification::Decided(false),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        let second = match other.implicit_quadratic_conic(policy) {
            Classification::Decided(Some(coefficients)) => coefficients,
            Classification::Decided(None) => return Classification::Decided(false),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        if first == second {
            return Classification::Decided(true);
        }
        let mut uncertain = false;
        for first_index in 0..first.len() {
            for second_index in first_index + 1..first.len() {
                match is_zero(
                    &(&first[first_index] * &second[second_index]
                        - &first[second_index] * &second[first_index]),
                    policy,
                ) {
                    Some(true) => {}
                    Some(false) => return Classification::Decided(false),
                    None => uncertain = true,
                }
            }
        }
        if uncertain {
            Classification::Uncertain(UncertaintyReason::RealSign)
        } else {
            Classification::Decided(true)
        }
    }

    /// Reuse the root support or form the implicit equation from the three dual control
    /// lines. A zero frame determinant declines implicitization. Cache the six
    /// coefficients only after establishing nondegeneracy.
    fn implicit_quadratic_conic(
        &self,
        policy: &CurveContext,
    ) -> Classification<Option<&[Real; 6]>> {
        decided!(decided_after_work(()));
        if let Some(coefficients) = self.data.lineage.root.implicit_quadratic_conic.get() {
            return Classification::Decided(Some(coefficients));
        }
        if self.degree() != 2 {
            return Classification::Decided(None);
        }
        if let Err(error) = self.retain_quadratic_conic_parameter_frame(policy) {
            return crate::policy::projection_failure(error);
        }
        let (controls, _) = quadratic_conic_parameter_frame(self);
        let first = homogeneous_control_vector(&controls[0]);
        let middle = homogeneous_control_vector(&controls[1]);
        let last = homogeneous_control_vector(&controls[2]);
        let lambda_0 = cross3(&middle, &last);
        let lambda_1 = cross3(&last, &first);
        let lambda_2 = cross3(&first, &middle);
        let determinant = dot3(&first, &lambda_0);
        match is_zero(&determinant, policy) {
            Some(false) => {}
            Some(true) => return Classification::Decided(None),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
        let two = Real::from(2_i8);
        let four = Real::from(4_i8);
        let coefficients = [
            &lambda_1[0] * &lambda_1[0] - &four * &lambda_0[0] * &lambda_2[0],
            &two * &lambda_1[0] * &lambda_1[1]
                - &four * (&lambda_0[0] * &lambda_2[1] + &lambda_0[1] * &lambda_2[0]),
            &lambda_1[1] * &lambda_1[1] - &four * &lambda_0[1] * &lambda_2[1],
            &two * &lambda_1[0] * &lambda_1[2]
                - &four * (&lambda_0[0] * &lambda_2[2] + &lambda_0[2] * &lambda_2[0]),
            &two * &lambda_1[1] * &lambda_1[2]
                - &four * (&lambda_0[1] * &lambda_2[2] + &lambda_0[2] * &lambda_2[1]),
            &lambda_1[2] * &lambda_1[2] - &four * &lambda_0[2] * &lambda_2[2],
        ];
        decided!(decided_after_work(()));
        let coefficients = match crate::storage::share(coefficients) {
            Ok(value) => value,
            Err(error) => return crate::policy::projection_failure(error),
        };
        let _ = self
            .data
            .lineage
            .root
            .implicit_quadratic_conic
            .set(coefficients);
        Classification::Decided(Some(
            self.data
                .lineage
                .root
                .implicit_quadratic_conic
                .get()
                .expect("decided implicit conic was retained"),
        ))
    }

    /// Retain the quadratic control frame in original forward order only for a complete
    /// unit traversal. A restriction cannot supply the missing source endpoints.
    /// Allocation failure leaves the frame uninitialized for a later attempt.
    fn retain_quadratic_conic_parameter_frame(&self, policy: &CurveContext) -> CurveResult<()> {
        let root = &self.data.lineage.root;
        if self.degree() != 2 || root.quadratic_conic_parameter_frame.get().is_some() {
            return Ok(());
        }
        let range = self.source_parameter_range();
        let forward = compare_reals(range.start(), &Real::zero(), policy)
            == Some(std::cmp::Ordering::Equal)
            && compare_reals(range.end(), &Real::one(), policy) == Some(std::cmp::Ordering::Equal);
        let reversed = compare_reals(range.start(), &Real::one(), policy)
            == Some(std::cmp::Ordering::Equal)
            && compare_reals(range.end(), &Real::zero(), policy) == Some(std::cmp::Ordering::Equal);
        if !forward && !reversed {
            return Ok(());
        }
        let controls = self.homogeneous_controls();
        let frame = if forward {
            [
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
            ]
        } else {
            [
                controls[2].clone(),
                controls[1].clone(),
                controls[0].clone(),
            ]
        };
        let _ = root
            .quadratic_conic_parameter_frame
            .set(crate::storage::share(frame)?);
        Ok(())
    }

    /// Returns the exact quadratic Bernstein frame in homogeneous coordinates.
    /// Degree elevation and source ranges preserve this frame even when its
    /// middle control lies at infinity and has no Cartesian point payload.
    pub(crate) fn quadratic_homogeneous_controls(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<[[Real; 3]; 3]>>> {
        decided!(decided_after_work(()), Ok);
        let strict = policy.strict_counterpart();
        if self.degree() == 2 {
            self.retain_quadratic_conic_parameter_frame(&strict)?;
        }
        let range = self.source_parameter_range();
        let forward = range.start() == &Real::zero() && range.end() == &Real::one();
        let reversed = range.start() == &Real::one() && range.end() == &Real::zero();
        let retained_frame = self.data.lineage.root.quadratic_conic_parameter_frame.get();
        let retained_subcurve_frame;
        let structural_frame;
        let ordered = if let Some(frame) = retained_frame
            && forward
        {
            [&frame[0], &frame[1], &frame[2]]
        } else if let Some(frame) = retained_frame
            && reversed
        {
            [&frame[2], &frame[1], &frame[0]]
        } else if let Some(frame) = retained_frame {
            // The root frame and retained source range already certify this
            // subcurve, so evaluate its quadratic blossom instead of re-proving reduction.
            retained_subcurve_frame = [
                quadratic_homogeneous_blossom(frame, range.start(), range.start()),
                quadratic_homogeneous_blossom(frame, range.start(), range.end()),
                quadratic_homogeneous_blossom(frame, range.end(), range.end()),
            ];
            [
                &retained_subcurve_frame[0],
                &retained_subcurve_frame[1],
                &retained_subcurve_frame[2],
            ]
        } else {
            structural_frame =
                match exact_quadratic_homogeneous_reduction(self.homogeneous_controls(), &strict) {
                    Classification::Decided(Some(frame)) => frame,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            [
                &structural_frame[0],
                &structural_frame[1],
                &structural_frame[2],
            ]
        };
        Ok(Classification::Decided(Some(
            ordered.map(homogeneous_control_vector),
        )))
    }

    /// Materializes a quadratic representative only when all three controls
    /// are finite. A projective quadratic remains available through its
    /// homogeneous frame when this narrower representation does not exist.
    pub(crate) fn materialized_quadratic_representative(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalQuadraticBezier2>>> {
        let ordered = match self.quadratic_homogeneous_controls(policy)? {
            Classification::Decided(Some(controls)) => controls,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let mut controls = Vec::with_capacity(3);
        for [x, y, weight] in &ordered {
            if real_sign(weight, policy) == Some(RealSign::Zero) {
                return Ok(Classification::Decided(None));
            }
            let point = HomogeneousControl2 {
                x: x.clone(),
                y: y.clone(),
                weight: weight.clone(),
            };
            match project_homogeneous(&point.weight, || [&point.x, &point.y], policy) {
                Classification::Decided(point) => controls.push(point),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let representative = RationalQuadraticBezier2::try_new(
            controls[0].clone(),
            controls[1].clone(),
            controls[2].clone(),
            ordered[0][2].clone(),
            ordered[1][2].clone(),
            ordered[2][2].clone(),
        )?
        .with_retained_conic_provenance(
            self.data
                .lineage
                .root
                .implicit_quadratic_conic
                .get()
                .cloned(),
            self.data.lineage.root.circular_conic.get().cloned(),
        );
        Ok(Classification::Decided(Some(representative)))
    }

    /// Return the last certified inverse elevation, if any. An undecided
    /// next identity can leave the minimal degree unknown. A resource
    /// refusal stops the attempt even after several successful reductions.
    ///
    /// The local parameter and root-lineage map are unchanged.  This is a
    /// construction canonicalization and therefore internally uses the STRICT
    /// counterpart; an approximate terminal may not authorize reusable
    /// lower-degree provenance.
    pub(crate) fn retained_minimal_degree_representative(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        decided!(decided_after_work(()), Ok);
        let strict = policy.strict_counterpart();
        let reduced = match reduce_homogeneous_degree(self.homogeneous_controls(), &strict) {
            Classification::Decided(Some(reduced)) => reduced,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        // Inverse elevation certifies the complete homogeneous polynomial,
        // including its endpoint values and denominator. Interior controls
        // need no affine projection, and authored poles remain unchanged.
        let representative = RationalBezierData::new(
            reduced,
            self.data.endpoints.clone(),
            self.data.lineage.clone(),
            self.data.exact_line_image.clone(),
        )
        .share()?;
        Ok(Classification::Decided(Some(representative)))
    }

    /// Recognize one affine nonconstant axis and a polynomial dependent coordinate. Use a
    /// known linear parameterization directly or require a constant nonzero weight in the
    /// power basis.
    fn polynomial_graph(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<PolynomialGraph2>>> {
        if let Some(line) = self.exact_linear_parameterization_line() {
            let (axis_start, axis_end, dependent_start, dependent_end) = match axis {
                Axis2::X => (
                    line.start().x(),
                    line.end().x(),
                    line.start().y(),
                    line.end().y(),
                ),
                Axis2::Y => (
                    line.start().y(),
                    line.end().y(),
                    line.start().x(),
                    line.end().x(),
                ),
            };
            let scale = axis_end - axis_start;
            return Ok(match is_zero(&scale, policy) {
                Some(false) => Classification::Decided(Some(PolynomialGraph2 {
                    axis,
                    origin: axis_start.clone(),
                    scale,
                    dependent: vec![dependent_start.clone(), dependent_end - dependent_start],
                })),
                Some(true) => Classification::Decided(None),
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            });
        }
        let basis = self.homogeneous_power_basis()?;
        if basis.weight.is_empty() || is_zero(&basis.weight[0], policy) != Some(false) {
            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
        }
        for coefficient in basis.weight.iter().skip(1) {
            match is_zero(coefficient, policy) {
                Some(true) => {}
                Some(false) => return Ok(Classification::Decided(None)),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        let (axis_numerator, dependent_numerator) = match axis {
            Axis2::X => (&basis.x_numerator, &basis.y_numerator),
            Axis2::Y => (&basis.y_numerator, &basis.x_numerator),
        };
        let origin = (&axis_numerator[0] / &basis.weight[0])?;
        let scale = if axis_numerator.len() > 1 {
            (&axis_numerator[1] / &basis.weight[0])?
        } else {
            Real::zero()
        };
        match is_zero(&scale, policy) {
            Some(false) => {}
            Some(true) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        for coefficient in axis_numerator.iter().skip(2) {
            match is_zero(coefficient, policy) {
                Some(true) => {}
                Some(false) => return Ok(Classification::Decided(None)),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        let dependent = dependent_numerator
            .iter()
            .map(|coefficient| coefficient / &basis.weight[0])
            .collect::<Result<Vec<_>, _>>()?;
        let dependent = decided!(trim_power_polynomial(dependent, policy), Ok);
        Ok(Classification::Decided(Some(PolynomialGraph2 {
            axis,
            origin,
            scale,
            dependent,
        })))
    }

    /// Order two pairs of scalar visits, restrict each chart in increasing order and
    /// check projective agreement, aligning opposite traversal when needed. A missing
    /// scalar or coincident bound declines the interval.
    fn overlap_between_contacts(
        &self,
        other: &Self,
        first_contact: &(BezierParameter2, BezierParameter2),
        second_contact: &(BezierParameter2, BezierParameter2),
        policy: &CurveContext,
    ) -> Classification<Option<RationalBezierIntersectionOverlap2>> {
        let (
            Some(first_exact),
            Some(second_exact),
            Some(other_first_exact),
            Some(other_second_exact),
        ) = (
            first_contact.0.scalar(),
            second_contact.0.scalar(),
            first_contact.1.scalar(),
            second_contact.1.scalar(),
        )
        else {
            return Classification::Decided(None);
        };
        let Some(first_order) = compare_reals(first_exact, second_exact, policy) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let Some(second_order) = compare_reals(other_first_exact, other_second_exact, policy)
        else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        if first_order.is_eq() || second_order.is_eq() {
            return Classification::Decided(None);
        }
        let (first_start, first_end) = if first_order.is_lt() {
            (first_exact, second_exact)
        } else {
            (second_exact, first_exact)
        };
        let (second_start, second_end) = if second_order.is_lt() {
            (other_first_exact, other_second_exact)
        } else {
            (other_second_exact, other_first_exact)
        };
        let first_subcurve =
            match self.subcurve_between_exact_with_policy(first_start, first_end, policy) {
                Ok(Classification::Decided(curve)) => curve,
                Ok(Classification::Uncertain(reason)) => {
                    return Classification::Uncertain(reason);
                }
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
            };
        let second_subcurve =
            match other.subcurve_between_exact_with_policy(second_start, second_end, policy) {
                Ok(Classification::Decided(curve)) => curve,
                Ok(Classification::Uncertain(reason)) => {
                    return Classification::Uncertain(reason);
                }
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
            };
        let reversed = first_order != second_order;
        let shares_control_net = if first_subcurve.degree() == second_subcurve.degree() {
            first_subcurve
                .endpoint_parameter_relation(&second_subcurve, reversed, policy)
                .map(|relation| relation.is_some())
        } else {
            first_subcurve.same_projective_control_net_degree_aligned(
                &second_subcurve,
                reversed,
                policy,
            )
        };
        match shares_control_net {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Classification::Decided(None),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
        let orientation = if reversed {
            CurveOverlapOrientation2::Reversed
        } else {
            CurveOverlapOrientation2::Same
        };
        let second_range = if reversed {
            ParamRange::new(second_end.clone(), second_start.clone())
        } else {
            ParamRange::new(second_start.clone(), second_end.clone())
        };
        Classification::Decided(Some(RationalBezierIntersectionOverlap2 {
            first_range: BezierParameterRange2::from_exact(first_start.clone(), first_end.clone()),
            second_range: BezierParameterRange2::from_exact(
                second_range.start().clone(),
                second_range.end().clone(),
            ),
            orientation,
            endpoint_inclusion: [true, true],
        }))
    }
}

impl PolynomialGraph2 {
    /// Test the graph equation by clearing the certified nonzero denominator and
    /// comparing every power coefficient. This proves support membership only. The caller
    /// handles interval overlap.
    fn contains_curve(
        &self,
        curve: &RationalBezier2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        crate::policy::classify_result_with_work(|| {
            decided!(curve.denominator_sign(&CurveParameterRange2::unit()), Ok);
            let basis = curve.homogeneous_power_basis()?;
            let (axis_numerator, dependent_numerator) = match self.axis {
                Axis2::X => (&basis.x_numerator, &basis.y_numerator),
                Axis2::Y => (&basis.y_numerator, &basis.x_numerator),
            };
            let axis_offset = subtract_power_polynomials(
                axis_numerator,
                &scale_power_polynomial(&basis.weight, &self.origin),
            );
            let scaled_weight = scale_power_polynomial(&basis.weight, &self.scale);
            let (substituted, weight_power) = decided!(
                rational_map_preimage_polynomial(&self.dependent, &axis_offset, &scaled_weight),
                Ok
            );
            let left = decided!(quotient::product(dependent_numerator, &weight_power), Ok);
            let right = decided!(quotient::product(&basis.weight, &substituted), Ok);
            let coefficient_count = left.len().max(right.len());
            for index in 0..coefficient_count {
                let difference = left.get(index).cloned().unwrap_or_else(Real::zero)
                    - right.get(index).cloned().unwrap_or_else(Real::zero);
                match is_zero(&difference, policy) {
                    Some(true) => {}
                    Some(false) => return Ok(Classification::Decided(false)),
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                }
            }
            Ok(Classification::Decided(true))
        })
    }
}

/// Evaluate a quadratic endpoint in its retained or local homogeneous frame, then invert
/// in the target conic frame. Both quadratics must already share the conic support.
/// The target frame selects at most one finite local parameter.
fn shared_conic_endpoint_parameter(
    source: &RationalBezier2,
    source_parameter: &Real,
    target: &RationalBezier2,
    policy: &CurveContext,
) -> Classification<Option<Real>> {
    if source.degree() != 2 || target.degree() != 2 {
        return Classification::Decided(None);
    }

    let (source_controls, uses_source_parameters) = quadratic_conic_parameter_frame(source);
    let frame_parameter = if uses_source_parameters {
        source
            .data
            .lineage
            .range
            .parameter_at_unit(source_parameter)
    } else {
        source_parameter.clone()
    };
    let one_minus = Real::one() - &frame_parameter;
    let source_coefficients = [
        &one_minus * &one_minus,
        Real::from(2_i8) * &frame_parameter * &one_minus,
        &frame_parameter * &frame_parameter,
    ];
    let homogeneous_point = [
        &source_controls[0].x * &source_coefficients[0]
            + &source_controls[1].x * &source_coefficients[1]
            + &source_controls[2].x * &source_coefficients[2],
        &source_controls[0].y * &source_coefficients[0]
            + &source_controls[1].y * &source_coefficients[1]
            + &source_controls[2].y * &source_coefficients[2],
        &source_controls[0].weight * &source_coefficients[0]
            + &source_controls[1].weight * &source_coefficients[1]
            + &source_controls[2].weight * &source_coefficients[2],
    ];
    quadratic_conic_homogeneous_point_parameter(&homogeneous_point, target, policy)
}

/// Lift an affine point known to lie on the conic to weight one before inversion in the
/// selected frame.
fn quadratic_conic_point_parameter(
    point: &Point2,
    target: &RationalBezier2,
    policy: &CurveContext,
) -> Classification<Option<Real>> {
    quadratic_conic_homogeneous_point_parameter(
        &[point.x().clone(), point.y().clone(), Real::one()],
        target,
        policy,
    )
}

/// Recover the parameter from dual coordinates proportional to the quadratic Bernstein
/// basis. Try the second ratio at the last endpoint. Exclude the omitted projective point
/// and parameters outside the local unit chart.
fn quadratic_conic_homogeneous_point_parameter(
    homogeneous_point: &[Real; 3],
    target: &RationalBezier2,
    policy: &CurveContext,
) -> Classification<Option<Real>> {
    let (controls, uses_source_parameters) = quadratic_conic_parameter_frame(target);
    let first = homogeneous_control_vector(&controls[0]);
    let middle = homogeneous_control_vector(&controls[1]);
    let last = homogeneous_control_vector(&controls[2]);
    let coordinates = [
        dot3(homogeneous_point, &cross3(&middle, &last)),
        dot3(homogeneous_point, &cross3(&last, &first)),
        dot3(homogeneous_point, &cross3(&first, &middle)),
    ];

    // The caller has already certified the shared implicit conic. In the
    // selected frame these coordinates are proportional to
    // ((1-t)^2, 2t(1-t), t^2), which recovers that frame's parameter directly.
    let two = Real::from(2_i8);
    let first_denominator = &two * &coordinates[0] + &coordinates[1];
    let frame_parameter = match is_zero(&first_denominator, policy) {
        Some(false) => match &coordinates[1] / &first_denominator {
            Ok(parameter) => parameter,
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        },
        Some(true) => {
            let second_denominator = &coordinates[1] + &two * &coordinates[2];
            match is_zero(&second_denominator, policy) {
                Some(false) => match (&two * &coordinates[2]) / second_denominator {
                    Ok(parameter) => parameter,
                    Err(_) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                },
                // Both denominators vanish only at the omitted projective
                // parameter at infinity, not on this finite curve interval.
                Some(true) => return Classification::Decided(None),
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
        }
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    let parameter = if uses_source_parameters {
        let local_denominator =
            target.source_parameter_range().end() - target.source_parameter_range().start();
        match (&frame_parameter - target.source_parameter_range().start()) / local_denominator {
            Ok(parameter) => parameter,
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        }
    } else {
        // Without a retained root frame, these are the current curve's
        // controls. Their inverse is already local, including after reversal
        // or subdivision; applying the source-range conversion would repeat it.
        frame_parameter
    };
    match in_closed_unit_interval(&parameter, policy) {
        Some(true) => Classification::Decided(Some(parameter)),
        Some(false) => Classification::Decided(None),
        None => Classification::Uncertain(UncertaintyReason::Ordering),
    }
}

/// Returns the controls and whether their parameter belongs to the source
/// chart. Keep this identity with the selected frame: another thread may
/// publish a root frame while the current local-frame query is in progress.
fn quadratic_conic_parameter_frame(curve: &RationalBezier2) -> (&[HomogeneousControl2; 3], bool) {
    if let Some(frame) = curve
        .data
        .lineage
        .root
        .quadratic_conic_parameter_frame
        .get()
    {
        (frame.as_ref(), true)
    } else {
        (
            curve
                .homogeneous_controls()
                .try_into()
                .expect("quadratic curve has three homogeneous controls"),
            false,
        )
    }
}

/// Evaluate the symmetric bilinear blossom of the three homogeneous controls. Equal cuts
/// recover ordinary quadratic evaluation without projecting through the weight.
fn quadratic_homogeneous_blossom(
    frame: &[HomogeneousControl2; 3],
    first: &Real,
    second: &Real,
) -> HomogeneousControl2 {
    let one_minus_first = Real::one() - first;
    let one_minus_second = Real::one() - second;
    let first_scale = &one_minus_first * &one_minus_second;
    let middle_scale = &one_minus_first * second + first * &one_minus_second;
    let last_scale = first * second;
    let mut point = frame[0].scaled(&first_scale);
    point.add_scaled(&frame[1], &middle_scale);
    point.add_scaled(&frame[2], &last_scale);
    point
}

/// Coalesce only paired visits proved equal on both charts by strict comparisons. Keep
/// distinct or unresolved pairs for later replay.
fn push_unique_parameter_overlap_contact(
    contacts: &mut Vec<(BezierParameter2, BezierParameter2)>,
    first: BezierParameter2,
    second: BezierParameter2,
) {
    // Endpoints are replayed from both curve charts. Independently constructed
    // witnesses for the same parameter pair must remain one contact, or a
    // single shared interval can look like multiple overlapping components.
    if contacts.iter().any(|contact| {
        matches!(
            contact.0.same_value(&first, &CurveContext::STRICT),
            Ok(Classification::Decided(true))
        ) && matches!(
            contact.1.same_value(&second, &CurveContext::STRICT),
            Ok(Classification::Decided(true))
        )
    }) {
        return;
    }
    contacts.push((first, second));
}

/// For a certified common arc require exactly two endpoint pairs, each distinct on both
/// charts. Sort by the first chart and infer direction from the second.
fn overlap_from_parameter_contacts(
    contacts: &[(BezierParameter2, BezierParameter2)],
    policy: &CurveContext,
) -> Classification<Option<RationalBezierIntersectionOverlap2>> {
    let [first, second] = contacts else {
        return Classification::Decided(None);
    };
    let first_order = match first.0.cmp_by_interval_with_policy(&second.0, policy) {
        Ok(Classification::Decided(ordering)) => ordering,
        Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
        Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
    };
    if first_order.is_eq() {
        return Classification::Decided(None);
    }
    let (first_start, first_end, second_start, second_end) = if first_order.is_lt() {
        (&first.0, &second.0, &first.1, &second.1)
    } else {
        (&second.0, &first.0, &second.1, &first.1)
    };
    let second_order = match second_start.cmp_by_interval_with_policy(second_end, policy) {
        Ok(Classification::Decided(ordering)) => ordering,
        Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
        Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
    };
    if second_order.is_eq() {
        return Classification::Decided(None);
    }
    Classification::Decided(Some(RationalBezierIntersectionOverlap2 {
        first_range: BezierParameterRange2::new_validated(first_start.clone(), first_end.clone()),
        second_range: BezierParameterRange2::new_validated(
            second_start.clone(),
            second_end.clone(),
        ),
        orientation: if second_order.is_lt() {
            CurveOverlapOrientation2::Same
        } else {
            CurveOverlapOrientation2::Reversed
        },
        endpoint_inclusion: [true, true],
    }))
}

/// Read the two weighted numerators and weight as a projective control vector.
fn homogeneous_control_vector(control: &HomogeneousControl2) -> [Real; 3] {
    [control.x.clone(), control.y.clone(), control.weight.clone()]
}

/// Form the oriented three-dimensional cross product. Two projective controls give the
/// dual line through them.
fn cross3(first: &[Real; 3], second: &[Real; 3]) -> [Real; 3] {
    [
        &first[1] * &second[2] - &first[2] * &second[1],
        &first[2] * &second[0] - &first[0] * &second[2],
        &first[0] * &second[1] - &first[1] * &second[0],
    ]
}

/// Pair a homogeneous vector with a dual line to evaluate incidence or a frame
/// determinant.
fn dot3(first: &[Real; 3], second: &[Real; 3]) -> Real {
    &first[0] * &second[0] + &first[1] * &second[1] + &first[2] * &second[2]
}

/// Substitute (X,Y,W) into a homogeneous conic ordered as X², XY, Y², XW, YW, W². Each
/// product keeps its full degree slots. The caller checks the weight at selected roots.
fn substitute_implicit_conic(
    conic: &[Real; 6],
    curve: &RationalParametricCurve2,
) -> Classification<Vec<Real>> {
    let terms = [
        (&curve.x_numerator, &curve.x_numerator, &conic[0]),
        (&curve.x_numerator, &curve.y_numerator, &conic[1]),
        (&curve.y_numerator, &curve.y_numerator, &conic[2]),
        (&curve.x_numerator, &curve.weight, &conic[3]),
        (&curve.y_numerator, &curve.weight, &conic[4]),
        (&curve.weight, &curve.weight, &conic[5]),
    ];
    let mut substituted = vec![Real::zero()];
    for (left, right, scale) in terms {
        decided!(decided_after_work(()));
        let product = decided!(quotient::product(left, right));
        decided!(quotient::extend(&mut substituted, product.len()));
        add_scaled_power_polynomial(&mut substituted, &product, scale);
    }
    decided_after_work(substituted)
}

/// Evaluate a projective line on all three power polynomials, retaining every high-degree
/// slot.
fn homogeneous_linear_form(
    curve: &RationalParametricCurve2,
    coefficients: &[Real; 3],
) -> Vec<Real> {
    let mut form = vec![Real::zero()];
    for (coordinate, scale) in [
        (&curve.x_numerator, &coefficients[0]),
        (&curve.y_numerator, &coefficients[1]),
        (&curve.weight, &coefficients[2]),
    ] {
        add_scaled_power_polynomial(&mut form, coordinate, scale);
    }
    form
}

/// Add ascending power coefficients, extending the shorter operand by zeros.
fn add_power_polynomials(left: &[Real], right: &[Real]) -> Vec<Real> {
    let mut sum = left.to_vec();
    add_scaled_power_polynomial(&mut sum, right, &Real::one());
    sum
}

/// Use a direct scalar representation for a known value or retain the polynomial and
/// isolating interval of a selected root.
/// Work denial or a refused point or isolated equation stops the selection.
fn parameter_root_representation(
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<AlgebraicRootRepresentation> {
    match parameter {
        BezierParameter2::Exact(parameter) => {
            Ok(AlgebraicRootRepresentation::from_exact_value(parameter)?)
        }
        BezierParameter2::Algebraic(parameter) => parameter_representation(parameter, policy),
    }
}

/// Exchange operand roles across contacts, overlaps and unpaired candidates. Keep point
/// evidence and transversality, negate the ordered tangent sign and preserve paired
/// endpoint inclusion.
/// Reverse uniquely owned visits in place. A retained reader requires a
/// separate, fallibly allocated copy before either parameter can change.
fn reverse_rational_intersection_contacts(
    mut report: RationalBezierIntersectionContacts2,
) -> Classification<RationalBezierIntersectionContacts2> {
    use RationalBezierIntersectionContacts2::*;
    if let Contacts(contacts) | ContactsAndOverlap { contacts, .. } | Incomplete { contacts, .. } =
        &mut report
    {
        if !contacts.is_unique() {
            *contacts = decided!(crate::storage::share_slice(contacts.iter().cloned()));
        }
        for contact in Shared::get_mut(contacts).expect("exclusive contact slice") {
            std::mem::swap(&mut contact.first_parameter, &mut contact.second_parameter);
            contact.tangent_cross_sign = contact.tangent_cross_sign.map(negated_real_sign);
        }
    }
    match &mut report {
        Overlap(overlap) | ContactsAndOverlap { overlap, .. } => {
            std::mem::swap(&mut overlap.first_range, &mut overlap.second_range)
        }
        Incomplete {
            candidates:
                CurveIntersectionCandidates2::Candidates {
                    first_parameters,
                    second_parameters,
                },
            ..
        } => std::mem::swap(first_parameters, second_parameters),
        _ => {}
    }
    decided_after_work(report)
}

/// Negate a tangent determinant or dot product sign after reversing one
/// tangent, or a determinant sign after exchanging the two operands.
/// Preserve zero for tangency or orthogonality respectively.
pub(crate) const fn negated_real_sign(sign: RealSign) -> RealSign {
    match sign {
        RealSign::Positive => RealSign::Negative,
        RealSign::Negative => RealSign::Positive,
        RealSign::Zero => RealSign::Zero,
    }
}

/// Remove certified zero leading terms, retaining a zero constant for
/// the zero polynomial. An undecided leading sign stops the reduction.
fn trim_power_polynomial(
    mut coefficients: Vec<Real>,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    while coefficients.len() > 1 {
        match is_zero(coefficients.last().expect("nonempty polynomial"), policy) {
            Some(true) => {
                coefficients.pop();
            }
            Some(false) => break,
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }
    if coefficients.is_empty() {
        coefficients.push(Real::zero());
    }
    Classification::Decided(coefficients)
}

/// Multiply every coefficient by the same scalar, retaining the degree slots.
fn scale_power_polynomial(coefficients: &[Real], scale: &Real) -> Vec<Real> {
    coefficients
        .iter()
        .map(|coefficient| coefficient * scale)
        .collect()
}

/// Subtract ascending coefficients, padding the shorter input with zeros.
fn subtract_power_polynomials(left: &[Real], right: &[Real]) -> Vec<Real> {
    let coefficient_count = left.len().max(right.len());
    (0..coefficient_count)
        .map(|index| {
            left.get(index).cloned().unwrap_or_else(Real::zero)
                - right.get(index).cloned().unwrap_or_else(Real::zero)
        })
        .collect()
}

/// Accumulate a scaled polynomial in place, extending the target with
/// zero high powers when the source is longer.
fn add_scaled_power_polynomial(target: &mut Vec<Real>, source: &[Real], scale: &Real) {
    if target.len() < source.len() {
        target.resize_with(source.len(), Real::zero);
    }
    for (target, source) in target.iter_mut().zip(source) {
        *target = &*target + source * scale;
    }
}

/// Accumulate a signed convolution in ascending power order. The caller
/// supplies enough slots for every coefficient pair. Subtraction acts
/// on each term in turn to preserve the selected point proof order.
pub(crate) fn accumulate_power_product(
    product: &mut [Real],
    left: &[Real],
    right: &[Real],
    subtract: bool,
) {
    for (left_index, left) in left.iter().enumerate() {
        for (right_index, right) in right.iter().enumerate() {
            let slot = &mut product[left_index + right_index];
            let term = left * right;
            *slot = if subtract {
                &*slot - term
            } else {
                &*slot + term
            };
        }
    }
}

/// Build powers zero through the requested exponent, retaining each
/// coefficient row for substitution. Check the outer count and reserve
/// the unit row and each product separately. A refusal withholds the whole sequence.
fn power_polynomial_sequence(base: &[Real], max_power: usize) -> Classification<Vec<Vec<Real>>> {
    let Some(count) = max_power.checked_add(1) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    decided!(decided_after_work(()));
    let mut powers = decided!(crate::storage::workspace(count));
    powers.push(decided!(crate::storage::singleton(Real::one())));
    for power in 1..=max_power {
        decided!(decided_after_work(()));
        powers.push(decided!(quotient::product(&powers[power - 1], base)));
    }
    decided_after_work(powers)
}

/// Reuse a known chart endpoint or require singleton point incidence and attempt scalar
/// promotion. No visits give no parameter. Multiple or continuous visits block a unique
/// inverse.
fn unique_point_incidence_parameter(
    curve: &RationalBezier2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<Option<BezierParameter2>> {
    if point == curve.start() {
        return Classification::Decided(Some(BezierParameter2::Exact(Real::zero())));
    }
    if point == curve.end() {
        return Classification::Decided(Some(BezierParameter2::Exact(Real::one())));
    }
    match curve.point_incidence_on_range(point, &crate::CurveParameterRange2::unit(), policy) {
        Err(CurveError::Real(_) | CurveError::Scalar(_)) => {
            Classification::Uncertain(UncertaintyReason::RealSign)
        }
        Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
        Ok(Classification::Decided(RationalBezierPointIncidence2::Parameters(mut parameters))) => {
            if parameters.len() == 1 {
                let parameter = parameters.pop().expect("length checked above");
                match parameter.promote_represented_exact_point_with_policy(policy) {
                    Ok(Classification::Decided(parameter)) => {
                        Classification::Decided(Some(parameter))
                    }
                    Ok(Classification::Uncertain(reason)) => Classification::Uncertain(reason),
                    Err(CurveError::Real(_) | CurveError::Scalar(_)) => {
                        Classification::Uncertain(UncertaintyReason::RealSign)
                    }
                    Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
                }
            } else if parameters.is_empty() {
                Classification::Decided(None)
            } else {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
        }
        Ok(Classification::Decided(RationalBezierPointIncidence2::EntireCurve)) => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
        Ok(Classification::Uncertain(reason)) => Classification::Uncertain(reason),
    }
}

/// Compare x before y so a decided x mismatch excludes the pair immediately.
/// An undecided x leaves the caller free to try enclosures or source incidence.
/// A refusal on either axis stops replay before any geometric fallback.
fn candidate_points_equal(
    first: &CandidatePointReplay,
    second: &CandidatePointReplay,
    policy: &CurveContext,
) -> Classification<Option<bool>> {
    match decided!(algebraic_coordinates_equal(&first.x, &second.x, policy)) {
        Some(true) => {}
        other => return Classification::Decided(other),
    }
    algebraic_coordinates_equal(&first.y, &second.y, policy)
}

/// Exclude a Cartesian contact if either axis supplies disjoint replayed bounds.
fn candidate_point_representations_disjoint(
    first: &CandidatePointReplay,
    second: &CandidatePointReplay,
    policy: &CurveContext,
) -> bool {
    represented_root_intervals_disjoint(&first.x, &second.x, policy)
        || represented_root_intervals_disjoint(&first.y, &second.y, policy)
}

/// Check both local selections before using a strict gap between closed enclosures.
/// Touching bounds, failed replay and undecided comparisons supply no separation.
fn represented_root_intervals_disjoint(
    first: &AlgebraicRootRepresentation,
    second: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> bool {
    if !first.has_valid_local_evidence() || !second.has_valid_local_evidence() {
        return false;
    }
    compare_reals(&first.interval.upper, &second.interval.lower, policy)
        .is_some_and(|ordering| ordering.is_lt())
        || compare_reals(&second.interval.upper, &first.interval.lower, policy)
            .is_some_and(|ordering| ordering.is_lt())
}

/// Query root simplicity for an algebraic parameter. Exact scalar parameters and
/// unresolved multiplicities supply no simple-root evidence to this caller.
/// Simplicity describes only the parameter's defining polynomial. It
/// cannot establish that the original curve tangents are independent.
/// A resource refusal must stop replay before a contact can be published.
fn candidate_parameter_is_simple_root(
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<bool> {
    let BezierParameter2::Algebraic(algebraic) = parameter else {
        return Ok(false);
    };
    let classifications = algebraic
        .polynomial()
        .simple_root_classifications(std::slice::from_ref(parameter), policy)?;
    let simple = classifications
        .into_iter()
        .next()
        .expect("one classification per parameter");
    Ok(crate::policy::require_projection(crate::policy::optional_predicate(simple))? == Some(true))
}

/// Translate the elimination report into a root polynomial, with `None` for an
/// identically zero projection. Keep the original polynomial when strict square-free
/// reduction is algebraically inconclusive. Refusal of the working
/// coefficient copy or any reduction row blocks projection.
pub(crate) fn resultant_parameter_polynomial(
    evidence: CurveIntersectionResultantReport,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameterPolynomial>>> {
    decided!(decided_after_work(()), Ok);
    match evidence.status {
        CurveIntersectionResultantStatus::Constructed => {}
        CurveIntersectionResultantStatus::StorageUnavailable => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        CurveIntersectionResultantStatus::BudgetExhausted => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        CurveIntersectionResultantStatus::UndecidedCoefficient => {
            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
        }
        CurveIntersectionResultantStatus::DegreeBoundExceeded
        | CurveIntersectionResultantStatus::EmptyCoordinatePolynomial
        | CurveIntersectionResultantStatus::ResultantError
        | CurveIntersectionResultantStatus::InterpolationDivisionFailed
        | CurveIntersectionResultantStatus::InvalidHomogeneousWeight => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
    }
    if evidence
        .resultant_coefficients
        .iter()
        .all(|coefficient| is_zero(coefficient, policy) == Some(true))
    {
        return Ok(Classification::Decided(None));
    }
    if evidence
        .resultant_coefficients
        .iter()
        .all(|coefficient| is_zero(coefficient, policy) != Some(false))
    {
        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
    }
    // A resultant is only a projection carrier: its multiplicities do not
    // encode geometric multiplicities, which are established by bivariate
    // replay. Remove repeated factors exactly before root isolation so squared
    // eliminants do not inflate Sturm construction, especially after mapping
    // an unbounded incident ray to a compact chart. STRICT owns this algebraic
    // reduction under both public policies; retaining the original polynomial
    // remains exact when the GCD cannot be certified.
    let (coefficients, _) = decided!(isolation_equation(evidence.resultant_coefficients), Ok);
    crate::policy::classify_result_with_work(|| {
        Ok(
            BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy)?
                .map(Some),
        )
    })
}

/// Projects one resultant onto an exact finite range and an optional open
/// extension. The caller retains any exact pole or speed-zero barrier; the
/// polynomial and its root certificates share one authority in both domains.
/// A geometric decline of the rational shortcut permits ordinary isolation.
/// Work or storage denial blocks both routes, including an empty projection.
/// For a nonzero projection, consume qualified selected boundaries before
/// strict clipping. This preserves their receipt without authorizing a
/// new terminal decision during the endpoint comparisons.
pub(crate) fn resultant_parameter_projection(
    evidence: CurveIntersectionResultantReport,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<ResultantParameterProjection>> {
    let polynomial = match resultant_parameter_polynomial(evidence, policy)? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => {
            return Ok(Classification::Decided(
                ResultantParameterProjection::Degenerate,
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    crate::bezier_offset::with_admitted_fibers(domain.finite, None, policy, || {
        project_resultant_roots(&polynomial, domain, policy)
    })
}

/// Isolate a nonzero projection in its admitted chart. Restore its
/// supplied polynomial on irrational roots after square-free isolation
/// and keep finite ownership when the chart includes an incident ray.
fn project_resultant_roots(
    polynomial: &BezierParameterPolynomial,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<ResultantParameterProjection>> {
    // Only distinct roots matter to the projection. A rational resultant's
    // exact square-free part has exactly those roots and certifies each
    // Bernstein sign variation as one simple root, whereas the Sturm
    // sequence of a high-degree resultant grows prohibitively; a split root
    // or undecided sign still replays the complete isolator. A finite domain
    // inside the unit interval keeps the unit isolation's roots it contains.
    // Each root's interval isolates the same distinct root of the resultant.
    if let Some(square_free) = decided!(rational_square_free_polynomial(polynomial, policy), Ok) {
        let within_unit = domain.is_closed_unit()
            || match domain.finite_envelope(policy)? {
                Classification::Decided((_, [lower, upper])) => {
                    compare_reals(lower, &Real::zero(), policy).is_some_and(Ordering::is_ge)
                        && compare_reals(upper, &Real::one(), policy).is_some_and(Ordering::is_le)
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => false,
            };
        if within_unit {
            let roots = decided!(
                square_free.isolate_square_free_unit_interval_roots(policy)?,
                Ok
            );
            let mut parameters = decided!(crate::storage::workspace(roots.len()), Ok);
            for root in roots {
                if !domain.is_closed_unit() {
                    match domain.contains_finite_parameter(&root.clone().into(), policy)? {
                        Classification::Decided(true) => {}
                        Classification::Decided(false) => continue,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                // Preserve the projection polynomial supplied to this
                // isolator. It may already be square-free. Its root selects
                // a parameter, not the order of contact of the curves.
                parameters.push(match root {
                    BezierParameter2::Algebraic(root) => {
                        match square_free
                            .square_free_rational_root_in_interval(root.interval(), policy)?
                        {
                            Classification::Decided(Some(value)) => BezierParameter2::Exact(value),
                            Classification::Decided(None) => BezierParameter2::Algebraic(
                                BezierAlgebraicParameter2::from_certified_singleton(
                                    decided!(polynomial.copy_for_root(), Ok),
                                    root.interval().clone(),
                                )?,
                            ),
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    exact @ BezierParameter2::Exact(_) => exact,
                });
            }
            return extend_resultant_parameter_projection(polynomial, parameters, domain, policy);
        }
    }
    decided!(decided_after_work(()), Ok);
    let parameters = decided!(domain.finite_roots(polynomial, policy)?, Ok);
    extend_resultant_parameter_projection(polynomial, parameters, domain, policy)
}

/// Try the strict square-free shortcut for rational polynomials of
/// degree at least two. Only an algebraic decline permits a fallback.
/// A denied coefficient copy or interrupted reduction stops isolation.
fn rational_square_free_polynomial(
    polynomial: &BezierParameterPolynomial,
    policy: &CurveContext,
) -> Classification<Option<BezierParameterPolynomial>> {
    let coefficients = polynomial.coefficients();
    if coefficients.len() < 3
        || coefficients
            .iter()
            .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return decided_after_work(None);
    }
    let Some(square_free) = decided!(square_free_projection(decided!(crate::storage::copy(
        coefficients
    )))) else {
        return decided_after_work(None);
    };
    crate::policy::optional_coordinate_proof(
        BezierParameterPolynomial::try_new_power_basis_with_policy(square_free, policy),
    )
}

/// Extends an already certified finite projection while retaining its root
/// ownership. The finite span owns shared roots. A barrier excludes
/// itself and every point farther along the ray. Refused growth discards
/// the whole list so the finite prefix cannot appear complete.
fn extend_resultant_parameter_projection(
    polynomial: &BezierParameterPolynomial,
    mut parameters: Vec<BezierParameter2>,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<ResultantParameterProjection>> {
    if let Some(extension) = domain.extension {
        let exterior = decided!(
            polynomial.isolate_incident_ray_roots_with_policy(
                extension.anchor,
                extension.direction,
                policy,
            )?,
            Ok
        );
        for parameter in exterior {
            // The actual finite span owns shared roots, even beyond a ray's
            // barrier. Roots inside the original unit interval belong to this
            // ray when they are outside that finite span.
            match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                Classification::Decided(true) => continue,
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            if let Some(barrier) = extension.barrier {
                let ordering = decided!(
                    parameter.cmp_by_refinement_with_policy(barrier, policy)?,
                    Ok
                );
                let before_barrier = match extension.direction {
                    BezierParameterRayDirection2::Decreasing => ordering == Ordering::Greater,
                    BezierParameterRayDirection2::Increasing => ordering == Ordering::Less,
                };
                if !before_barrier {
                    continue;
                }
            }
            decided!(crate::storage::push(&mut parameters, parameter), Ok);
        }
    }
    Ok(decided_after_work(if parameters.is_empty() {
        ResultantParameterProjection::Empty
    } else {
        ResultantParameterProjection::Parameters(parameters)
    }))
}

#[cfg(test)]
#[path = "derivative_demand_tests.rs"]
mod derivative_demand_tests;

/// Evaluate orders zero through the requested order together by differentiated Horner
/// steps. Return None when the output dimensions or order factors cannot be represented.
fn evaluate_power_polynomial_derivatives(
    coefficients: &[Real],
    parameter: &Real,
    max_order: usize,
) -> Option<Vec<Real>> {
    let value_count = max_order.checked_add(1)?;
    let mut derivatives = Vec::new();
    derivatives.try_reserve_exact(value_count).ok()?;
    derivatives.resize(value_count, Real::zero());
    for (processed, coefficient) in coefficients.iter().rev().enumerate() {
        // This Horner prefix has degree at most processed; higher orders stay zero.
        for order in (1..=max_order.min(processed)).rev() {
            let scale = Real::from(u64::try_from(order).ok()?);
            derivatives[order] = &derivatives[order] * parameter + &scale * &derivatives[order - 1];
        }
        derivatives[0] = &derivatives[0] * parameter + coefficient;
    }
    Some(derivatives)
}

/// At zero, scale each power coefficient by its order factorial. At one, use the
/// differentiated Horner recurrence. Include zero tails if the result vector fits.
fn evaluate_power_polynomial_endpoint_derivatives(
    coefficients: &[Real],
    at_end: bool,
    max_order: usize,
) -> Option<Vec<Real>> {
    let value_count = max_order.checked_add(1)?;
    let mut derivatives = Vec::new();
    derivatives.try_reserve_exact(value_count).ok()?;
    derivatives.resize(value_count, Real::zero());
    if !at_end {
        // Endpoint tangents normally request only the first three orders.
        // Keep those factorials inline, including low-degree zero tails.
        if coefficients.len().min(value_count) <= 4 {
            for ((derivative, coefficient), factor) in derivatives
                .iter_mut()
                .zip(coefficients)
                .zip([1_u64, 1, 2, 6])
            {
                *derivative = if factor == 1 {
                    coefficient.clone()
                } else {
                    Real::from(factor) * coefficient
                };
            }
            return Some(derivatives);
        }
        // At zero, the k-th derivative is k! times coefficient k. The
        // remaining derivatives vanish without computing larger factorials.
        let mut factorial = Real::one();
        for (order, (derivative, coefficient)) in
            derivatives.iter_mut().zip(coefficients).enumerate()
        {
            if order > 1 {
                factorial *= Real::from(u64::try_from(order).ok()?);
            }
            *derivative = if order < 2 {
                coefficient.clone()
            } else {
                &factorial * coefficient
            };
        }
        return Some(derivatives);
    }

    for (processed, coefficient) in coefficients.iter().rev().enumerate() {
        // Preserve every requested output while skipping the still-zero tail.
        for order in (1..=max_order.min(processed)).rev() {
            let scale = Real::from(u64::try_from(order).ok()?);
            derivatives[order] = &derivatives[order] + &scale * &derivatives[order - 1];
        }
        derivatives[0] = &derivatives[0] + coefficient;
    }
    Some(derivatives)
}

/// Horner evaluation of the value and first derivative in one reverse
/// pass. Each derivative step uses the preceding partial value.
fn evaluate_power_polynomial_value_and_derivative(
    coefficients: &[Real],
    parameter: &Real,
) -> (Real, Real) {
    coefficients.iter().rev().fold(
        (Real::zero(), Real::zero()),
        |(value, derivative), coefficient| {
            (
                &value * parameter + coefficient,
                derivative * parameter + value,
            )
        },
    )
}

/// Return an exact Bernstein weight, promoting to scalar arithmetic when the
/// coefficient exceeds u64. An index outside the row has no weight here.
pub(crate) fn exact_binomial(n: usize, k: usize) -> Option<Real> {
    if let Some(value) = checked_binomial(n, k) {
        return Some(Real::from(value));
    }
    let k = k.min(n.checked_sub(k)?);
    let mut result = Real::one();
    for index in 0..k {
        result *= Real::from(u64::try_from(n.checked_sub(index)?).ok()?);
        result = (result / Real::from(u64::try_from(index.checked_add(1)?).ok()?)).ok()?;
    }
    Some(result)
}

/// Multiply two Bernstein weights in u64 when possible, keeping an exact scalar
/// product when either coefficient or the product exceeds that range.
fn exact_binomial_product(
    first_n: usize,
    first_k: usize,
    second_n: usize,
    second_k: usize,
) -> Option<Real> {
    if let (Some(first), Some(second)) = (
        checked_binomial(first_n, first_k),
        checked_binomial(second_n, second_k),
    ) && let Some(product) = first.checked_mul(second)
    {
        return Some(Real::from(product));
    }
    Some(exact_binomial(first_n, first_k)? * exact_binomial(second_n, second_k)?)
}

/// Obtain the three homogeneous controls needed for a quadratic frame by inverting
/// exact elevations without dividing by control weights.
fn exact_quadratic_homogeneous_reduction(
    source: &[HomogeneousControl2],
    policy: &CurveContext,
) -> Classification<Option<[HomogeneousControl2; 3]>> {
    let reduced = match exact_homogeneous_degree_reduction(source, 3, policy) {
        Classification::Decided(Some(reduced)) => reduced,
        Classification::Decided(None) => return Classification::Decided(None),
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    };
    let Ok(frame) =
        <Vec<HomogeneousControl2> as TryInto<[HomogeneousControl2; 3]>>::try_into(reduced)
    else {
        return Classification::Decided(None);
    };
    Classification::Decided(Some(frame))
}

/// Invert elevations down to the requested control count. Return no frame for counts
/// outside `2..=source.len()` or a failed identity, and propagate undecided steps.
fn exact_homogeneous_degree_reduction(
    source: &[HomogeneousControl2],
    target_control_count: usize,
    policy: &CurveContext,
) -> Classification<Option<Vec<HomogeneousControl2>>> {
    if target_control_count < 2 || source.len() < target_control_count {
        return Classification::Decided(None);
    }
    decided!(decided_after_work(()));
    let mut current = decided!(crate::storage::copy(source));
    while current.len() > target_control_count {
        current = match exact_homogeneous_degree_reduction_once(&current, policy) {
            Classification::Decided(Some(reduced)) => reduced,
            Classification::Decided(None) => return Classification::Decided(None),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
    }
    Classification::Decided(Some(current))
}

/// Return the last proved smaller frame down to degree one. An inconclusive further
/// identity can leave minimality open. Propagate work refusal even after a successful
/// step.
fn reduce_homogeneous_degree(
    source: &[HomogeneousControl2],
    policy: &CurveContext,
) -> Classification<Option<Vec<HomogeneousControl2>>> {
    decided!(decided_after_work(()));
    let mut current = decided!(crate::storage::copy(source));
    let mut reduced_any = false;
    while current.len() > 2 {
        match exact_homogeneous_degree_reduction_once(&current, policy) {
            Classification::Decided(Some(reduced)) => {
                current = reduced;
                reduced_any = true;
            }
            Classification::Decided(None) => break,
            // Every prior inverse step is already an exact identity.  Keep
            // that smaller representative even if minimality of the next
            // step cannot be proved.
            Classification::Uncertain(reason) if reduced_any && !reason.is_resource_failure() => {
                break;
            }
            Classification::Uncertain(reason) => {
                return Classification::Uncertain(reason);
            }
        }
    }
    Classification::Decided(reduced_any.then_some(current))
}

/// Solve the inverse Bernstein elevation recurrence in ascending order, then check the
/// remaining endpoint condition in all three homogeneous coordinates.
fn exact_homogeneous_degree_reduction_once(
    current: &[HomogeneousControl2],
    policy: &CurveContext,
) -> Classification<Option<Vec<HomogeneousControl2>>> {
    if current.len() <= 2 {
        return Classification::Decided(None);
    }
    let degree = current.len() - 1;
    let Ok(degree_u64) = u64::try_from(degree) else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    let degree_real = Real::from(degree_u64);
    let mut reduced = decided!(crate::storage::workspace(degree));
    reduced.push(current[0].clone());
    for index in 1..degree {
        decided!(decided_after_work(()));
        let Ok(index_u64) = u64::try_from(index) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let Ok(remaining_u64) = u64::try_from(degree - index) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let index_real = Real::from(index_u64);
        let remaining = Real::from(remaining_u64);
        let previous = &reduced[index - 1];
        let candidate = HomogeneousControl2 {
            x: match (&degree_real * &current[index].x - &index_real * &previous.x) / &remaining {
                Ok(value) => value,
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
            },
            y: match (&degree_real * &current[index].y - &index_real * &previous.y) / &remaining {
                Ok(value) => value,
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
            },
            weight: match (&degree_real * &current[index].weight - &index_real * &previous.weight)
                / &remaining
            {
                Ok(value) => value,
                Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
            },
        };
        reduced.push(candidate);
    }
    let expected_end = reduced
        .last()
        .expect("positive-degree inverse elevation has an endpoint");
    for residual in [
        &expected_end.x - &current[degree].x,
        &expected_end.y - &current[degree].y,
        &expected_end.weight - &current[degree].weight,
    ] {
        match is_zero(&residual, policy) {
            Some(true) => {}
            Some(false) => return Classification::Decided(None),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }
    decided_after_work(Some(reduced))
}

impl HomogeneousControl2 {
    /// Order and sign of the first displacement transverse to a reference vector at
    /// this finite endpoint. Supply all following Bernstein controls in traversal
    /// order. The denominator W₀W(t) is locally positive. The first nonzero
    /// transverse Bernstein coefficient therefore also gives the leading power.
    /// For a nonzero reference vector, all-zero coefficients prove containment
    /// in its line through the endpoint. A zero reference yields no transverse term.
    pub(crate) fn endpoint_displacement_order<'a>(
        &self,
        (rx, ry): (&Real, &Real),
        following: impl Iterator<Item = &'a Self>,
        policy: &CurveContext,
    ) -> Classification<Option<(usize, RealSign)>> {
        for (index, next) in following.enumerate() {
            let tx = self.weight() * next.x() - next.weight() * self.x();
            let ty = self.weight() * next.y() - next.weight() * self.y();
            let sign = decided!(crate::classify::classified_real_sign(
                &(rx * ty - ry * tx),
                policy
            ));
            if sign != RealSign::Zero {
                return Classification::Decided(Some((index + 1, sign)));
            }
        }
        Classification::Decided(None)
    }

    /// Retains one exact homogeneous coefficient control.
    pub const fn new(x: Real, y: Real, weight: Real) -> Self {
        Self { x, y, weight }
    }

    /// Lift equal-length arrays after the caller's weight checks. Reserve all
    /// triples before multiplying coordinates. Only storage can block this step.
    pub(crate) fn lift_affine_net(
        points: &[Point2],
        weights: &[Real],
    ) -> Classification<Vec<Self>> {
        debug_assert_eq!(points.len(), weights.len());
        let mut controls = decided!(crate::storage::workspace(points.len()));
        controls.extend(
            points
                .iter()
                .zip(weights)
                .map(|(p, w)| Self::from_affine(p, w.clone())),
        );
        Classification::Decided(controls)
    }

    /// Multiply both affine coordinates by the supplied weight. A zero weight
    /// therefore gives three zero coefficients.
    pub fn from_affine(point: &Point2, weight: Real) -> Self {
        Self {
            x: point.x() * &weight,
            y: point.y() * &weight,
            weight,
        }
    }

    /// Returns the homogeneous x coordinate.
    pub const fn x(&self) -> &Real {
        &self.x
    }

    /// Returns the homogeneous y coordinate.
    pub const fn y(&self) -> &Real {
        &self.y
    }

    /// Returns the homogeneous weight.
    pub const fn weight(&self) -> &Real {
        &self.weight
    }

    /// Multiply all three coefficients by one scalar for a weighted sum.
    pub(crate) fn scaled(&self, scale: &Real) -> Self {
        Self {
            x: &self.x * scale,
            y: &self.y * scale,
            weight: &self.weight * scale,
        }
    }

    /// Accumulate another control’s scaled contribution in all three polynomials.
    fn add_scaled(&mut self, other: &Self, scale: &Real) {
        self.x = &self.x + &other.x * scale;
        self.y = &self.y + &other.y * scale;
        self.weight = &self.weight + &other.weight * scale;
    }

    /// Average adjacent controls in a subdivision whose caller has decided that
    /// the parameter and its complement both equal the supplied half.
    fn midpoint(&self, other: &Self, half: &Real) -> Self {
        Self {
            x: Real::dot2_refs([&self.x, &other.x], [half, half]),
            y: Real::dot2_refs([&self.y, &other.y], [half, half]),
            weight: Real::dot2_refs([&self.weight, &other.weight], [half, half]),
        }
    }

    /// Evaluate the affine combination at the supplied parameter. Values outside
    /// the unit interval extrapolate in homogeneous coordinates.
    pub(crate) fn lerp(&self, other: &Self, parameter: &Real) -> Self {
        let one_minus = Real::one() - parameter;
        self.lerp_with_complement(other, parameter, &one_minus)
    }

    /// Evaluate a subdivision step with the caller’s shared parameter and complement.
    fn lerp_with_complement(
        &self,
        other: &Self,
        parameter: &Real,
        one_minus_parameter: &Real,
    ) -> Self {
        Self {
            x: Real::dot2_refs([&self.x, &other.x], [one_minus_parameter, parameter]),
            y: Real::dot2_refs([&self.y, &other.y], [one_minus_parameter, parameter]),
            weight: Real::dot2_refs(
                [&self.weight, &other.weight],
                [one_minus_parameter, parameter],
            ),
        }
    }
}

/// Split a nonempty Bernstein net by de Casteljau interpolation. Collect the
/// two outer edges of the triangle in increasing local parameter order. This
/// works in homogeneous space, including zero weights and extrapolated cuts.
/// Supply a shared complement only when it equals one minus the parameter,
/// as in midpoint subdivision where both factors are exactly one half.
/// Reserve all three rows before interpolation. Work denial discards both edges.
pub(crate) fn split_homogeneous_controls(
    source: &[HomogeneousControl2],
    parameter: &Real,
    complement: Option<&Real>,
) -> Classification<(Vec<HomogeneousControl2>, Vec<HomogeneousControl2>)> {
    let mut level = decided!(crate::storage::copy(source));
    let mut left = decided!(crate::storage::workspace(level.len()));
    let mut right = decided!(crate::storage::workspace(level.len()));
    left.push(level[0].clone());
    right.push(
        level
            .last()
            .expect("positive-degree homogeneous curve has controls")
            .clone(),
    );
    for next_len in (1..level.len()).rev() {
        decided!(crate::policy::decided_after_work(()));
        for index in 0..next_len {
            level[index] = match complement {
                Some(other) => {
                    level[index].lerp_with_complement(&level[index + 1], parameter, other)
                }
                None => level[index].lerp(&level[index + 1], parameter),
            };
        }
        left.push(level[0].clone());
        right.push(level[next_len - 1].clone());
    }
    right.reverse();
    crate::policy::decided_after_work((left, right))
}

/// Restrict a nonempty net to an ordered finite affine range already checked
/// for poles by the caller. A singleton repeats its evaluated control. For a
/// nondegenerate range, split twice, choosing the chart using the supplied
/// start-at-one decision to keep the parameter divisions defined.
fn affine_homogeneous_subcurve_controls(
    source: &[HomogeneousControl2],
    start: &Real,
    end: &Real,
    start_at_one: bool,
    policy: &CurveContext,
) -> CurveResult<Vec<HomogeneousControl2>> {
    let split = |net: &[HomogeneousControl2], t: &Real| {
        crate::policy::require_projection(split_homogeneous_controls(net, t, None))
    };
    if compare_reals(start, end, policy) == Some(Ordering::Equal) {
        let (mut left, _) = split(source, start)?;
        let point = left
            .last()
            .expect("a homogeneous evaluation has one terminal point")
            .clone();
        left.fill(point);
        return Ok(left);
    }
    if !start_at_one {
        let (_, right) = split(source, start)?;
        let local_end = ((end - start) / (Real::one() - start))?;
        let (range, _) = split(&right, &local_end)?;
        return Ok(range);
    }
    let (left, _) = split(source, end)?;
    let local_start = (start / end)?;
    let (_, range) = split(&left, &local_start)?;
    Ok(range)
}

/// Strictly classify control weights for the affine hull bound. Return the
/// shared nonzero sign, None for empty, zero or mixed weights, or uncertainty
/// at the first sign the predicate cannot decide.
fn homogeneous_controls_common_weight_sign(
    controls: &[HomogeneousControl2],
) -> Classification<Option<RealSign>> {
    let mut common = None;
    for control in controls {
        let Some(sign) = real_sign(&control.weight, &CurveContext::STRICT) else {
            return Classification::Uncertain(UncertaintyReason::RealSign);
        };
        match (common, sign) {
            (_, RealSign::Zero) => return Classification::Decided(None),
            (None, sign) => common = Some(sign),
            (Some(expected), sign) if sign == expected => {}
            (Some(_), _) => return Classification::Decided(None),
        }
    }
    Classification::Decided(common)
}

/// Raise a positive-degree Bernstein net by one degree with both endpoints
/// preserved. The interior blends use exact rational index ratios. Propagate
/// index conversion, reservation, work or arithmetic failure before
/// returning the elevated net. The input slice bounds the extra slot.
fn elevate_homogeneous_controls_once(
    source: &[HomogeneousControl2],
) -> CurveResult<Vec<HomogeneousControl2>> {
    let target_degree = source.len();
    let denominator =
        Real::from(u64::try_from(target_degree).map_err(|_| CurveError::InvalidDegreeElevation)?);
    let mut elevated =
        crate::policy::require_projection(crate::storage::workspace(source.len() + 1))?;
    elevated.push(source[0].clone());
    for index in 1..target_degree {
        crate::policy::require_projection(decided_after_work(()))?;
        let numerator =
            Real::from(u64::try_from(index).map_err(|_| CurveError::InvalidDegreeElevation)?);
        let alpha = (numerator / &denominator)?;
        elevated.push(source[index].lerp(&source[index - 1], &alpha));
    }
    elevated.push(
        source
            .last()
            .expect("positive-degree homogeneous curve has an end")
            .clone(),
    );
    Ok(elevated)
}

/// Raise an exact scalar by repeated squaring, returning one for exponent zero even
/// when the base vanishes.
fn real_nonnegative_integer_power(base: &Real, mut exponent: usize) -> Real {
    let mut result = Real::one();
    let mut factor = base.clone();
    while exponent != 0 {
        if !exponent.is_multiple_of(2) {
            result *= &factor;
        }
        exponent /= 2;
        if exponent != 0 {
            factor = &factor * &factor;
        }
    }
    result
}

/// A zero weight rules out a complete affine net. Every other undecided
/// projection retains the family and cause, including a denied work scope.
pub(crate) fn affine_control_view(
    family: crate::CurveFamily2,
    projection: Classification<&[Point2]>,
) -> ExactCurveResult<Option<&[Point2]>> {
    match crate::policy::classification_after_work(projection) {
        Classification::Uncertain(UncertaintyReason::Boundary) => Ok(None),
        result => {
            ExactCurveError::decided_for(CurveOperation2::Classification, family, result).map(Some)
        }
    }
}

/// Borrow the affine view of one immutable Bernstein or de Boor net.
/// Use strict projection even inside a provisional query. A pole, unresolved
/// division, denied work or refused storage leaves a cold cache retryable.
/// Concurrent readers can publish only complete views of the same controls.
pub(crate) fn project_control_net<'a>(
    controls: &[HomogeneousControl2],
    cache: &'a OnceLock<Vec<Point2>>,
) -> Classification<&'a [Point2]> {
    decided!(crate::policy::decided_after_work(()));
    if let Some(points) = cache.get() {
        return Classification::Decided(points);
    }
    let mut points = decided!(crate::storage::workspace(controls.len()));
    for control in controls {
        points.push(decided!(project_homogeneous(
            &control.weight,
            || [&control.x, &control.y],
            &CurveContext::STRICT,
        )));
    }
    let points = decided!(crate::policy::decided_after_work(points));
    Classification::Decided(cache.get_or_init(|| points))
}

/// Project only after the denominator is decided nonzero. Numerators may be
/// borrowed from retained controls or evaluated on demand without cloning them.
/// A refused point owner withholds both coordinates after division.
pub(crate) fn project_homogeneous<T: AsRef<Real>>(
    weight: &Real,
    numerators: impl FnOnce() -> [T; 2],
    policy: &CurveContext,
) -> Classification<Point2> {
    match is_zero(weight, policy) {
        Some(true) => return Classification::Uncertain(UncertaintyReason::Boundary),
        Some(false) => {}
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    }
    // Scalar division can have less nonzero evidence than the geometric
    // predicate above. A failed proof is not a proof of an affine pole.
    let [x, y] = numerators();
    let x = match x.as_ref() / weight {
        Ok(value) => value,
        Err(error) => {
            return Classification::Uncertain(UncertaintyReason::from_real_division(error));
        }
    };
    let y = match y.as_ref() / weight {
        Ok(value) => value,
        Err(error) => {
            return Classification::Uncertain(UncertaintyReason::from_real_division(error));
        }
    };
    Point2::try_new(x, y)
        .map(Classification::Decided)
        .unwrap_or_else(crate::policy::projection_failure)
}

/// Project only the endpoints of a positive-degree homogeneous net. Interior
/// controls may remain at infinity. A refused or unresolved projection withholds
/// the entire span, including the supplied source lineage.
fn from_homogeneous(
    controls: Vec<HomogeneousControl2>,
    lineage: RationalBezierLineage,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezier2>> {
    crate::policy::classify_result_with_work(|| {
        if controls.len() < 2 {
            return Err(CurveError::InvalidRationalBezier);
        }
        let endpoints = match [
            project_homogeneous(
                &controls[0].weight,
                || [&controls[0].x, &controls[0].y],
                policy,
            ),
            project_homogeneous(
                &controls[controls.len() - 1].weight,
                || {
                    [
                        &controls[controls.len() - 1].x,
                        &controls[controls.len() - 1].y,
                    ]
                },
                policy,
            ),
        ] {
            [Classification::Decided(start), Classification::Decided(end)] => [start, end],
            [Classification::Uncertain(reason), _] | [_, Classification::Uncertain(reason)] => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        Ok(Classification::Decided(
            RationalBezierData::new(controls, endpoints, lineage, None).share()?,
        ))
    })
}

#[cfg(test)]
mod circle_incidence_tests;

/// Check rational evaluation, parameter images, implicit conics, contact orientation and
/// denominator guards across different weight signs.
#[cfg(test)]
mod tests {
    /// Both homogeneous numerators equal t W(t), with W = 3 + 48(t − 1/2)².
    /// Neither weight hull alone nor a single control polygon proves monotonicity.
    fn mixed_weight_diagonal() -> RationalBezier2 {
        RationalBezier2::try_new(
            [0, -5, 6, 1].map(|n| Point2::from_values(n, n)).to_vec(),
            [15, -1, -1, 15].map(Real::from).to_vec(),
        )
        .unwrap()
    }

    /// The vertical cutter bisects the first edge and misses the diagonal.
    /// A refused power row for the diagonal's box must withhold even the
    /// already prepared crossing. Retry both operand orders on the same paths.
    #[test]
    fn path_bounds_storage_retry() {
        use crate::{CurvePath2, PredicatePolicy, evaluate_under, storage::with_refused_workspace};
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for swap in [false, true] {
                let diagonal = mixed_weight_diagonal();
                let edge = LineSeg2::try_new(pt!(-2, 0), pt!(0, 0)).unwrap();
                let cut = LineSeg2::try_new(pt!(-1, -1), pt!(-1, 1)).unwrap();
                let path = CurvePath2::try_new(vec![
                    edge.try_into().unwrap(),
                    diagonal.clone().try_into().unwrap(),
                ])
                .unwrap();
                let cutter = CurvePath2::try_new(vec![cut.try_into().unwrap()]).unwrap();
                let (a, b) = if swap {
                    (&cutter, &path)
                } else {
                    (&path, &cutter)
                };
                let report = || {
                    evaluate_under(policy, || a.intersect_path(b))
                        .certified()
                        .unwrap()
                };
                let split = || {
                    evaluate_under(policy, || a.intersection_topology(b))
                        .certified()
                        .unwrap()
                };
                let error = ExactCurveError::blocked(
                    CurveOperation2::NativeTopology,
                    CurveFamily2::RationalBezier,
                    UncertaintyReason::StorageUnavailable,
                );
                assert_eq!(
                    with_refused_workspace(4, 0, || path.curves()[1].bounds()).unwrap_err(),
                    error
                );
                assert_eq!(with_refused_workspace(4, 0, report).unwrap_err(), error);
                assert_eq!(with_refused_workspace(4, 0, split).unwrap_err(), error);
                assert!(diagonal.data.homogeneous_power_basis.get().is_none());
                let evidence = report().unwrap();
                assert_eq!(evidence.authored_curve_pair_count(), 2);
                assert_eq!(evidence.candidate_curve_pair_count(), 1);
                assert!(evidence.is_complete());
                let [visit] = evidence.contacts() else {
                    panic!("one crossing")
                };
                assert_eq!(
                    (visit.first_curve_index(), visit.second_curve_index()),
                    (0, 0)
                );
                for location in [visit.contact().first(), visit.contact().second()] {
                    assert_eq!(location.parameter().unwrap().scalar(), Some(&r!(1 / 2)));
                }
                let topology = split().unwrap();
                assert_eq!(topology.result().contacts(), evidence.contacts());
                let (pieces, other) = if swap {
                    (topology.second(), topology.first())
                } else {
                    (topology.first(), topology.second())
                };
                assert_eq!((pieces.len(), other.len()), (2, 1));
                for half in [&pieces[0], &other[0]] {
                    let [left, right] = half.curves() else {
                        panic!("two halves")
                    };
                    assert_eq!(left.end().coordinates(), Some(&pt!(-1, 0)));
                    assert_eq!(right.start().coordinates(), Some(&pt!(-1, 0)));
                }
                assert_eq!(pieces[1].curve_index(), 1);
                assert_eq!(pieces[1].curves(), &path.curves()[1..]);
            }
        }
    }

    /// A fresh y proof would succeed after a one-shot x refusal. Neither
    /// public query may use that fallback or report a missing certificate.
    #[test]
    fn public_axes_preserve_storage_refusal() {
        for fragment in [false, true] {
            let source = mixed_weight_diagonal();
            let curve = crate::Curve2::try_from(source.clone()).unwrap();
            let span = fragment.then(|| &curve.native_bezier_fragments().unwrap()[0]);
            let query = || match span {
                Some(span) => span.has_certified_injective_axis(),
                None => curve.has_certified_injective_image(),
            };
            let denied = crate::storage::with_refused_workspace(4, 0, query);
            assert!(
                matches!(denied,Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::StorageUnavailable && b.operation()==CurveOperation2::Classification && b.family()==Some(CurveFamily2::RationalBezier)),
                "lost public axis refusal {denied:?}"
            );
            assert!(source.data.homogeneous_power_basis.get().is_none());
            assert!(query().unwrap());
            assert!(query().unwrap());
        }
    }

    /// A failed proof must not install the root certificate or produce
    /// children. The original diagonal splits at the same point on retry.
    #[test]
    fn split_axes_preserve_storage_refusal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = mixed_weight_diagonal();
            let split = || {
                source
                    .split_at_exact_with_policy(&r!(1 / 2), &policy)
                    .unwrap()
            };
            let denied = crate::storage::with_refused_workspace(4, 0, split);
            assert!(
                matches!(
                    denied,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ),
                "lost split axis refusal"
            );
            assert_eq!(source.data.lineage.root.unit_image_is_injective.get(), None);
            let (a, b) = crate::test_support::decided(split());
            let middle = Point2::new(r!(1 / 2), r!(1 / 2));
            assert_eq!(a.end(), &middle);
            assert_eq!(b.start(), &middle);
            assert_eq!(
                source.data.lineage.root.unit_image_is_injective.get(),
                Some(&true)
            );
        }
    }

    /// A missing quotient on either coordinate must not classify a rational
    /// correspondence as unsupported. On retry remove exactly one diagonal
    /// from (t−s)² and t−s, preserving the remaining diagonal for replay.
    #[test]
    fn correspondence_division_storage() {
        use crate::bezier_offset::refuse_matching_row;
        let diagonal = BivariatePolynomial::new(vec![
            [0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
                .map(Real::from)
                .to_vec(),
            vec![Real::from(-1)],
        ]);
        let linear =
            BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![Real::from(-1)]]);
        let square = linear.product(&linear).unwrap();
        let unit = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let run = || divide_parameter_diagonal(&square, &linear, &diagonal);
        for skip in 0..2 {
            assert_eq!(
                refuse_matching_row::<Real, _>(13, skip, run),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            divide_parameter_diagonal(&unit, &linear, &diagonal),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(run(), Classification::Decided([linear, unit]));
    }

    /// No self-contact result may escape when the first axis refused storage.
    #[test]
    fn self_contact_axes_preserve_storage_refusal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = mixed_weight_diagonal();
            let contacts = || {
                source
                    .self_intersection_contacts_classified(&policy)
                    .unwrap()
            };
            let denied = crate::storage::with_refused_workspace(4, 0, contacts);
            assert!(
                matches!(
                    denied,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ),
                "lost self-contact axis refusal"
            );
            assert!(matches!(
                contacts(),
                Classification::Decided(RationalBezierIntersectionContacts2::NoIntersection)
            ));
        }
    }

    /// A zero-distance parallel must preserve a failed source-axis proof
    /// rather than retrying with a second coordinate or a rational image.
    #[test]
    fn parallel_axes_preserve_storage_refusal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = mixed_weight_diagonal();
            let support = crate::curve_support::CurveSupport2::Parallel(
                source.parallel_left(Real::zero()).unwrap(),
            );
            let query =
                || support.certified_injective_image(&CurveParameterRange2::unit(), &policy);
            assert_eq!(
                crate::storage::with_refused_workspace(4, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(query(), Classification::Decided(true));
        }
    }

    /// The two diagonal intervals meet only at (1,1). A positive-length
    /// overlap fails the endpoint-only condition even though both spans
    /// are individually injective. Neither answer may hide a work refusal.
    #[test]
    fn union_axes_preserve_storage_refusal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for start in [0, 1] {
                let first = mixed_weight_diagonal();
                let second = RationalBezier2::try_new(
                    [start, start + 1]
                        .map(|v| Point2::from_values(v, v))
                        .to_vec(),
                    vec![Real::one(); 2],
                )
                .unwrap();
                let query = || first.has_certified_injective_union(&second, true, &policy);
                assert_eq!(
                    crate::storage::with_refused_workspace(4, 0, query),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert_eq!(query(), Classification::Decided(start == 1));
                crate::test_support::after_denial(|| {
                    assert_eq!(
                        query(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                });
                assert_eq!(query(), Classification::Decided(start == 1));
            }
        }
    }

    /// Positive weights let the axis pass by control order. The nonzero
    /// offset still needs its own regularity proof. A translated straight
    /// diagonal is regular and increasing on the entire source interval.
    #[test]
    fn offset_axes_preserve_storage_refusal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = RationalBezier2::try_new(
                [0, 1, 2, 3].map(|v| Point2::from_values(v, v)).to_vec(),
                vec![Real::one(); 4],
            )
            .unwrap();
            let parallel = source.parallel_left(Real::one()).unwrap();
            let query = || {
                parallel.range_has_certified_injective_axis(&CurveParameterRange2::unit(), &policy)
            };
            assert_eq!(
                crate::storage::with_refused_workspace(4, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(query(), Classification::Decided(true));
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert_eq!(query(), Classification::Decided(true));
        }
    }

    /// Strict projection cannot conclude that a symbolic zero lies at
    /// infinity when its sign remains unresolved. A provisional outer
    /// policy must not turn it into a decided absence or cache a row.
    #[test]
    fn affine_view_preserves_undecided_weight() {
        let curve = RationalBezier2::from_homogeneous_controls(vec![
            HomogeneousControl2::new(r!(0), r!(0), r!(1)),
            HomogeneousControl2::new(
                r!(1),
                r!(2),
                crate::test_support::terminally_unresolved_zero(),
            ),
            HomogeneousControl2::new(r!(2), r!(0), r!(1)),
        ])
        .unwrap();
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let attempt = crate::evaluate_under(policy, || curve.affine_control_points());
            assert!(
                matches!(attempt.certified().unwrap(), Err(ExactCurveError::Blocked(b))
                if b.family() == Some(crate::CurveFamily2::RationalBezier)
                    && b.operation() == CurveOperation2::Classification
                    && b.reason() == UncertaintyReason::RealSign)
            );
            assert!(curve.data.affine_control_points.get().is_none());
        }
    }

    /// Projection errors stop optional hull proofs. Once the exact row is
    /// cached it remains shared, but a denied scope still cannot read it.
    #[test]
    fn affine_view_retries_before_monotonicity_fallback() {
        use crate::test_support::after_denial;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let curve = crate::test_support::homogeneous_parabola();
            let view = || curve.affine_control_points();
            let denied = || {
                after_denial(|| {
                    assert!(matches!(view(), Err(ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted));
                })
            };
            denied();
            let monotone = || {
                curve
                    .axis_monotonicity_classified(Axis2::X, &policy)
                    .unwrap()
            };
            let count = curve.homogeneous_controls().len();
            assert_eq!(
                crate::storage::refuse_workspace_for::<Point2, _>(count, monotone),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(curve.data.x_derivative_numerator_bernstein.get().is_none());
            assert!(curve.data.affine_control_points.get().is_none());
            assert_eq!(monotone(), Classification::Decided(true));
            let points = view().unwrap().unwrap();
            denied();
            assert!(std::ptr::eq(
                points,
                curve.clone().affine_control_points().unwrap().unwrap()
            ));
        }
    }

    /// A refused coordinate owner must leave the affine net unpublished.
    /// The homogeneous net (0,0,1), (2,4,2), (2,0,1) still gives
    /// (1,4/3) at its midpoint, before and after caching all three controls.
    #[test]
    fn projected_point_storage() {
        use crate::bezier_offset::refuse_matching_row as deny;
        use crate::test_support::{decided, point};
        let curve = RationalBezier2::from_homogeneous_controls(vec![
            HomogeneousControl2::new(r!(0), r!(0), r!(1)),
            HomogeneousControl2::new(r!(2), r!(4), r!(2)),
            HomogeneousControl2::new(r!(2), r!(0), r!(1)),
        ])
        .unwrap();
        let midpoint = || curve.point_at(&r!(1 / 2)).unwrap();
        let expected = Point2::new(r!(1), r!(4 / 3));
        for skip in 0..3 {
            assert_eq!(
                deny::<(usize, [Real; 2]), _>(1, skip, || curve.project_affine_controls()),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(curve.data.affine_control_points.get().is_none());
            assert_eq!(midpoint(), expected);
        }
        assert_eq!(
            decided(curve.project_affine_controls()),
            [point(0, 0), point(1, 2), point(2, 0)]
        );
        assert_eq!(midpoint(), expected);
    }

    /// For weights 1,2,3,4 the denominator is 1+3t. At zero the
    /// numerator derivatives are (6,18) and (30,-18). Each failed
    /// conversion must leave the shared power table cold for the retry.
    #[test]
    fn affine_projections_preserve_power_storage_refusal() {
        use crate::storage::with_refused_workspace;
        use crate::test_support::{decided, weighted_cubic};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let curve = weighted_cubic();
            let point = || curve.point_at_affine_classified(&r!(1 / 2), &policy);
            let derivative = || curve.derivative_at_affine_classified(&Real::zero(), &policy);
            let jet = || curve.support_derivative_values_at(&Real::zero(), 2, &policy);
            // Refuse both the input row and the power coefficients
            // in turn for x, y and the common denominator.
            for skip in 0..6 {
                for denied in [
                    with_refused_workspace(4, skip, point).map(|_| ()),
                    with_refused_workspace(4, skip, derivative).map(|_| ()),
                    with_refused_workspace(4, skip, jet).map(|_| ()),
                ] {
                    assert_eq!(
                        denied,
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
                assert!(curve.data.homogeneous_power_basis.get().is_none());
            }
            assert_eq!(decided(point()), Point2::new(r!(49 / 20), r!(9 / 4)));
            assert!(curve.data.homogeneous_power_basis.get().is_some());
            let d = decided(derivative());
            assert_eq!((d.dx(), d.dy()), (&r!(6), &r!(18)));
            assert_eq!(
                decided(jet()),
                vec![(r!(0), r!(0)), (r!(6), r!(18)), (r!(-6), r!(-126))]
            );
        }
    }

    /// An exhausted scope may neither create nor read an elevation as a
    /// success. Retry with the same source and check the midpoint and
    /// cached prefix, including an unchanged-degree request.
    #[test]
    fn degree_elevation_observes_refusal_on_cold_and_warm_queries() {
        use crate::test_support::{after_denial, weighted_cubic};
        let curve = weighted_cubic();
        let denied = |degree| {
            assert!(matches!(curve.elevated_to_degree(degree),
                Err(ExactCurveError::Blocked(b)) if b.operation() == CurveOperation2::DegreeElevation
                    && b.family() == Some(CurveFamily2::RationalBezier)
                    && b.reason() == UncertaintyReason::BudgetExhausted));
        };
        after_denial(|| denied(6));
        assert!(curve.data.degree_elevations.get().is_none());
        let elevated = curve.elevated_to_degree(6).unwrap();
        let cache = curve.data.degree_elevations.get().unwrap();
        assert_eq!(cache.lock().unwrap().len(), 3);
        after_denial(|| {
            denied(3);
            denied(5);
            denied(7);
        });
        assert_eq!(cache.lock().unwrap().len(), 3);
        assert_eq!(curve.elevated_to_degree(6).unwrap(), elevated);
        for degree in 3..=7 {
            let image = curve.elevated_to_degree(degree).unwrap();
            assert_eq!(image.degree(), degree);
            assert_eq!(
                image
                    .point_at_with_policy(&r!(1 / 2), &CurveContext::STRICT)
                    .unwrap(),
                Point2::new(r!(49 / 20), r!(9 / 4))
            );
        }
    }

    /// A cancelled elevation must leave the previous prefix usable
    /// without storing a cancellation result in the next degree slot.
    #[test]
    fn degree_elevation_cancellation_preserves_a_shared_prefix() {
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let curve = crate::test_support::weighted_cubic();
        let prefix = curve.elevated_to_degree(4).unwrap();
        let clone = curve.clone();
        let token = CancellationToken::new();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            assert!(
                matches!(clone.elevated_to_degree(8), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(
            curve
                .data
                .degree_elevations
                .get()
                .unwrap()
                .lock()
                .unwrap()
                .len(),
            1
        );
        assert_eq!(clone.elevated_to_degree(4).unwrap(), prefix);
        assert_eq!(clone.elevated_to_degree(8).unwrap().degree(), 8);
        assert_eq!(
            curve
                .data
                .degree_elevations
                .get()
                .unwrap()
                .lock()
                .unwrap()
                .len(),
            5
        );
    }

    /// An identity found after bounding-box rejection was declined
    /// still requires work admission before reporting degeneracy.
    #[test]
    fn chart_identity_after_bounds_preserves_work_refusal() {
        use crate::test_support::{after_denial, weighted_cubic};
        let source = weighted_cubic();
        let target = weighted_cubic();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || {
                source
                    .intersection_candidates_after_bounds_check(&target, &policy)
                    .unwrap()
            };
            after_denial(|| {
                assert!(matches!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ))
            });
            assert!(matches!(
                query(),
                Classification::Decided(CurveIntersectionCandidates2::DegenerateResultant)
            ));
        }
    }

    /// A denied comparison cannot authorize an identity, even when the
    /// operand is a clone or an exact degree elevation. Rebuild either
    /// orientation under a fresh policy without retaining the refusal.
    #[test]
    fn chart_recognition_requires_available_work() {
        use crate::test_support::{after_denial, weighted_cubic};
        let source = weighted_cubic();
        let elevated = source.elevated_to_degree(5).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let target = if reversed {
                    elevated.reversed().unwrap()
                } else {
                    elevated.clone()
                };
                let aligned = || {
                    source.same_projective_control_net_degree_aligned(&target, reversed, &policy)
                };
                let direct = || source.endpoint_parameter_relation(&source, false, &policy);
                after_denial(|| {
                    assert!(matches!(
                        direct(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    ));
                    assert_eq!(
                        aligned(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(aligned(), Classification::Decided(true));
                assert!(matches!(
                    direct(),
                    Classification::Decided(Some(RationalBezierEndpointParameterRelation2::Affine))
                ));
            }
        }
    }

    /// The shared segment x in `[1,3]` has x = 4t on the first chart and
    /// x = (3−s)/(1+s) on the reversed weighted chart. Check x = 2 in
    /// both directions after refusing construction of the restricted map.
    #[test]
    fn restricted_overlap_refuses_work_before_retaining_a_map() {
        use crate::test_support::{after_denial, decided, decided_ok};
        let first = RationalBezier2::try_new(vec![pt!(0, 0), pt!(4, 0)], vec![r!(1); 2]).unwrap();
        let second =
            RationalBezier2::try_new(vec![pt!(3, 0), pt!(1, 0)], vec![r!(1), r!(2)]).unwrap();
        let overlap = RationalBezierIntersectionOverlap2::from_certified_parameters(
            BezierParameter2::Exact(r!(1 / 4)),
            BezierParameter2::Exact(r!(3 / 4)),
            BezierParameter2::Exact(r!(1)),
            BezierParameter2::Exact(r!(0)),
            CurveOverlapOrientation2::Reversed,
            [true, true],
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let build = || OverlapMap::for_overlap(&first, &second, &overlap, &policy);
            after_denial(|| {
                assert!(matches!(
                    build(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ))
            });
            let map = decided(build());
            assert!(matches!(
                map,
                OverlapMap::RangeProjective { reversed: true, .. }
            ));
            let t = BezierParameter2::Exact(r!(1 / 2));
            let s = BezierParameter2::Exact(r!(1 / 3));
            let a = overlap.first_range();
            let b = overlap.second_range();
            assert_eq!(
                decided_ok(map.map_first_to_second(&t, a, b, &policy)),
                Some(s.clone())
            );
            assert_eq!(
                decided_ok(map.map_second_to_first(&s, a, b, &policy)),
                Some(t)
            );
        }
    }

    /// Degree alignment cannot publish a general inverse after refusal.
    /// Fresh construction must recover the complement and allow clone reuse.
    #[test]
    fn elevated_overlap_refuses_work_before_retaining_a_map() {
        use crate::test_support::{after_denial, decided, decided_ok, weighted_cubic};
        let first = weighted_cubic();
        let second = first.elevated_to_degree(4).unwrap().reversed().unwrap();
        let a = BezierParameterRange2::from_exact(r!(0), r!(1));
        let b = a.reversed();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let build = || {
                crate::curve_intersection::CurveOverlapCorrespondence2::for_rational_ranges(
                    &first,
                    &second,
                    &a,
                    &b,
                    CurveOverlapOrientation2::Reversed,
                    &policy,
                )
            };
            after_denial(|| {
                assert!(matches!(
                    build(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ))
            });
            let map = decided(build());
            for (forward, t, s) in [(true, r!(1 / 3), r!(2 / 3)), (false, r!(2 / 3), r!(1 / 3))] {
                let mapped = decided_ok(map.clone().map_parameter(
                    &CurveParameter2::from(t),
                    forward,
                    &policy,
                ))
                .unwrap();
                assert_eq!(mapped.scalar(), Some(&s));
            }
        }
    }

    /// Selected endpoints in the original unit chart must exchange places
    /// under reversal, including a non-affine change of parameter. Check the
    /// interior value and inverse using t = 2s/(1+s) before reversal.
    #[test]
    fn retained_unit_cuts_follow_reversed_correspondences() {
        use crate::bezier_offset::exact_selected_fiber_parameter_for_test;
        use crate::test_support::{decided_ok, sqrt_half_parameter};
        let controls = vec![pt!(0, 0), pt!(1, 1), pt!(2, 0)];
        let source = RationalBezier2::try_new(controls.clone(), vec![r!(1); 3]).unwrap();
        let projective = RationalBezier2::try_new(controls, vec![r!(1), r!(2), r!(4)]).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let base = sqrt_half_parameter();
            let selected = |value| {
                CurveParameter2::from_selected_fiber(exact_selected_fiber_parameter_for_test(
                    base.clone(),
                    value,
                    &policy,
                ))
            };
            for (target, interior) in [(source.clone(), r!(1 / 3)), (projective.clone(), r!(1 / 5))]
            {
                for reversed in [false, true] {
                    let target = if reversed {
                        target.reversed().unwrap()
                    } else {
                        target.clone()
                    };
                    for (t, s) in [
                        (r!(0), r!(0)),
                        (r!(1), r!(1)),
                        (r!(1 / 3), interior.clone()),
                    ] {
                        let expected = if reversed { r!(1) - s } else { s };
                        for (from, to, input, output) in [
                            (&source, &target, t.clone(), expected.clone()),
                            (&target, &source, expected, t),
                        ] {
                            let mapped =
                                decided_ok(OverlapMap::map_region_parameter_between_curves(
                                    from,
                                    to,
                                    &selected(input),
                                    &policy,
                                ))
                                .unwrap();
                            assert_eq!(
                                decided_ok(
                                    mapped
                                        .cmp_by_refinement(&CurveParameter2::from(output), &policy)
                                ),
                                Ordering::Equal
                            );
                        }
                    }
                }
            }
        }
    }

    /// Both direct and retained parameter maps must block a refused query,
    /// even when endpoint reuse or identity needs no root isolation.
    #[test]
    fn overlap_maps_preserve_work_refusal_and_retry() {
        use crate::test_support::{after_denial, weighted_cubic};
        let first = weighted_cubic();
        let second = first.reversed().unwrap();
        let unit = BezierParameterRange2::from_exact(r!(0), r!(1));
        let p = BezierParameter2::Exact(r!(0));
        let cut = CurveParameter2::from(p.clone());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let map = crate::test_support::decided(OverlapMap::new(&first, &second, &policy));
            let direct =
                || OverlapMap::map_parameter_between_curves(&first, &second, &p, &policy).unwrap();
            let forward = || {
                map.map_first_to_second(&p, &unit, &unit.reversed(), &policy)
                    .unwrap()
            };
            let inverse = || {
                map.map_second_to_first(&p, &unit, &unit.reversed(), &policy)
                    .unwrap()
            };
            let endpoint = || {
                map.map_first_to_second_region_parameter(&cut, &unit, &unit.reversed(), &policy)
                    .unwrap()
            };
            after_denial(|| {
                for result in [direct(), forward(), inverse()] {
                    assert_eq!(
                        result,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                }
                assert_eq!(
                    endpoint(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            for result in [direct(), forward(), inverse()] {
                assert_eq!(
                    result,
                    Classification::Decided(Some(BezierParameter2::Exact(r!(1))))
                );
            }
            assert_eq!(
                endpoint(),
                Classification::Decided(Some(CurveParameter2::from(r!(1))))
            );
        }
    }

    /// An unavailable inverse may be replaced by point incidence. A resource
    /// failure from the same attempt must survive that fallback.
    #[test]
    fn general_overlap_inverse_respects_resource_failures() {
        let curve = RationalBezier2::try_new(vec![pt!(0, 0), pt!(2, 2)], vec![r!(1); 2]).unwrap();
        let parameter = BezierParameter2::Exact(r!(1 / 3));
        let query = |reason| {
            overlap_parameter_on_curve(
                &curve,
                &curve,
                &parameter,
                Some(reason),
                &CurveContext::STRICT,
            )
            .unwrap()
        };
        for reason in [
            UncertaintyReason::BudgetExhausted,
            UncertaintyReason::StorageUnavailable,
        ] {
            assert_eq!(query(reason), Classification::Uncertain(reason));
        }
        assert_eq!(
            query(UncertaintyReason::Ordering),
            Classification::Decided(Some(parameter.clone()))
        );
    }

    /// The graph y = 1 contains the horizontal image only on a finite chart.
    /// The same controls have either a double denominator root or no pole.
    #[test]
    fn polynomial_graph_preserves_denominator_diagnostics() {
        let horizontal = |weight| {
            RationalBezier2::try_new(
                vec![pt!(0, 1), pt!(1, 1), pt!(2, 1)],
                vec![r!(1), weight, r!(1)],
            )
            .unwrap()
        };
        let finite = horizontal(r!(-1 / 2));
        let pole = horizontal(r!(-1));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let graph = crate::test_support::decided_ok(
                horizontal(r!(1)).polynomial_graph(Axis2::X, &policy),
            )
            .unwrap();
            assert_eq!(
                graph.contains_curve(&pole, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            );
            assert_eq!(
                graph.contains_curve(&finite, &policy).unwrap(),
                Classification::Decided(true)
            );
        }
    }

    /// A denied graph test cannot classify its denominator or decide an
    /// overlap by reusing the same chart. A fresh query recovers both facts.
    #[test]
    fn polynomial_graph_and_overlap_preserve_work_refusal() {
        let curve = RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(2, 2)], vec![r!(1); 3])
            .unwrap();
        let policy = &CurveContext::STRICT;
        let graph =
            crate::test_support::decided_ok(curve.polynomial_graph(Axis2::X, policy)).unwrap();
        crate::test_support::after_denial(|| {
            assert_eq!(
                graph.contains_curve(&curve, policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert!(matches!(
                curve.image_overlap(&curve, policy),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(
            graph.contains_curve(&curve, policy).unwrap(),
            Classification::Decided(true)
        );
        assert!(matches!(
            curve.image_overlap(&curve, policy),
            Classification::Decided(RationalBezierSharedComponentReplay::Overlap(_))
        ));
    }

    /// A stored algebraic support or parameter frame must not make a
    /// denied query succeed. A fresh request still recovers the conic.
    #[test]
    fn conic_cache_and_reduction_preserve_work_refusal() {
        let source =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(2, 2)], vec![r!(1); 3])
                .unwrap();
        let elevated = source.elevated_to_degree(5).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let conic = || source.implicit_quadratic_conic(&policy);
            let original = crate::test_support::decided(conic()).unwrap();
            let reduced = || {
                elevated
                    .retained_minimal_degree_representative(&policy)
                    .unwrap()
            };
            crate::test_support::after_denial(|| {
                let denied = UncertaintyReason::BudgetExhausted;
                assert_eq!(conic(), Classification::Uncertain(denied));
                assert_eq!(reduced(), Classification::Uncertain(denied));
            });
            assert_eq!(conic(), Classification::Decided(Some(original)));
            assert_eq!(reduced(), Classification::Decided(Some(source.clone())));
        }
    }

    /// No Cartesian pairs means no contacts only after a successful replay.
    /// A refusal also stops the polynomial graph shortcut before a retry.
    #[test]
    fn projected_pair_replay_preserves_work_refusal() {
        let a = RationalBezier2::try_new(vec![pt!(0, 0), pt!(2, 2)], vec![r!(1); 2]).unwrap();
        let b = RationalBezier2::try_new(vec![pt!(0, 2), pt!(2, 0)], vec![r!(1); 2]).unwrap();
        let pair = [BezierParameter2::Exact(r!(1 / 2))];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for cuts in [&[][..], &pair[..]] {
                let query = || {
                    a.replay_intersection_candidates(&b, cuts, cuts, &policy)
                        .unwrap()
                };
                crate::test_support::after_denial(|| {
                    assert_eq!(
                        query(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                let replayed = crate::test_support::decided(query());
                if cuts.is_empty() {
                    assert_eq!(
                        replayed,
                        RationalBezierIntersectionContacts2::NoIntersection
                    );
                } else {
                    let [contact] = replayed.isolated_contacts() else {
                        panic!("expected one crossing")
                    };
                    assert_eq!(contact.first_parameter(), &pair[0]);
                    assert_eq!(contact.second_parameter(), &pair[0]);
                }
            }
        }
    }

    /// Retain no lower-degree representative during denied work, even for an
    /// exactly elevated line. A fresh attempt preserves the original net.
    #[test]
    fn degree_reduction_preserves_work_refusal() {
        let source = RationalBezier2::try_new(vec![pt!(0, 1), pt!(3, 2)], vec![r!(1); 2]).unwrap();
        let elevated = source.elevated_to_degree(4).unwrap();
        let reduce = || {
            elevated
                .retained_minimal_degree_representative(&CurveContext::STRICT)
                .unwrap()
        };
        crate::test_support::after_denial(|| {
            assert_eq!(
                reduce(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(reduce(), Classification::Decided(Some(source)));
    }

    /// A constant needs two unit rows, a zero accumulator and a product.
    /// Interrupt each one-slot request separately and recover both outputs.
    #[test]
    fn preimage_constant_checks_all_four_rows() {
        use crate::storage::interrupt_workspace_for;
        use hypersolve::work_budget::with_cancellable_budget;
        let run = || rational_map_preimage_polynomial(&[r!(7)], &[r!(1)], &[r!(1)]);
        for skip in 0..4 {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(1, skip, None, run),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let token = crate::CancellationToken::new();
            let stopped = with_cancellable_budget(crate::WorkBudget::UNLIMITED, &token, || {
                assert_eq!(
                    interrupt_workspace_for::<Real, _>(1, skip, Some(token.clone()), run),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(
                stopped.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(
                crate::test_support::decided(run()),
                (vec![r!(7)], vec![r!(1)])
            );
        }
    }

    /// Even the constant map to one must respect a previous refusal.
    /// The same map remains usable outside that scope.
    #[test]
    fn parameter_image_scalar_checks_denial() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let one = [Real::one()];
            let source = BezierParameter2::Exact(Real::one());
            let mut map = RationalParameterImageMap2::new(&one, &one, &policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    map.image(&source).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(
                map.image(&source).unwrap(),
                Classification::Decided(Some(source))
            );
        }
    }

    /// Respect denial before classifying either equality or a map pole.
    #[test]
    fn parameter_image_match_checks_denial() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let one = [Real::one()];
            let source = BezierParameter2::Exact(Real::one());
            let zero = [Real::zero()];
            let run = |denominator: &[Real]| {
                rational_parameter_image_matches(&source, &source, &one, denominator, &policy)
                    .unwrap()
            };
            crate::test_support::after_denial(|| {
                for d in [&one, &zero] {
                    assert_eq!(
                        run(d),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                }
            });
            assert!(crate::test_support::decided(run(&one)));
            assert_eq!(
                run(&zero),
                Classification::Uncertain(UncertaintyReason::Boundary)
            );
        }
    }

    /// For N = 1+t, D = 1−t and P(u) = u²−2u+3, the cleared
    /// polynomial is 2−4t+6t². Keep the denominator even at its pole.
    /// A constant polynomial still requires the zeroth power.
    #[test]
    fn cleared_graph_equation_keeps_both_polynomials() {
        use crate::test_support::decided;
        let map = |coefficients: &[Real]| {
            rational_map_preimage_polynomial(coefficients, &[r!(1), r!(1)], &[r!(1), r!(-1)])
        };
        assert_eq!(
            decided(map(&[r!(3), r!(-2), r!(1)])),
            (vec![r!(2), r!(-4), r!(6)], vec![r!(1), r!(-2), r!(1)])
        );
        assert_eq!(decided(map(&[r!(5)])), (vec![r!(5)], vec![r!(1)]));
        assert_eq!(
            map(&[]),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        let parabola =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(2, 2)], vec![r!(1); 3])
                .unwrap();
        let graph = crate::test_support::decided_ok(
            parabola.polynomial_graph(Axis2::X, &CurveContext::STRICT),
        )
        .unwrap();
        for (height, belongs) in [(2, true), (3, false)] {
            let chart = RationalBezier2::try_new(
                vec![pt!(0, 0), pt!(1, 0), pt!(2, height)],
                vec![r!(1), r!(2), r!(4)],
            )
            .unwrap();
            assert_eq!(
                graph.contains_curve(&chart, &CurveContext::STRICT).unwrap(),
                Classification::Decided(belongs)
            );
        }
    }

    /// A sequence needs max_power + 1 rows. Distinguish count overflow
    /// from an unaddressable vector layout, then check the complete retry.
    #[test]
    fn power_rows_preserve_storage_refusal() {
        let powers = |degree| power_polynomial_sequence(&[r!(1), r!(2)], degree);
        for n in [usize::MAX, usize::MAX - 1] {
            assert_eq!(
                powers(n),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            crate::test_support::decided(powers(2)),
            vec![vec![r!(1)], vec![r!(1), r!(2)], vec![r!(1), r!(4), r!(4)],]
        );
    }

    /// C(t) = (1−t²,2t)/(1+t²) satisfies the unit circle exactly.
    /// The tangent numerator is (−4t,2−2t²). Against (1,2s)
    /// its ordered determinant is −2−8ts+2t².
    #[test]
    fn conic_and_tangent_products_preserve_work_refusal_and_orientation() {
        use crate::test_support::{after_denial, decided};
        let circle = RationalParametricCurve2::new(
            vec![r!(1), r!(0), r!(-1)],
            vec![r!(0), r!(2)],
            vec![r!(1), r!(0), r!(1)],
        );
        let parabola = RationalParametricCurve2::new(
            vec![r!(0), r!(1)],
            vec![r!(0), r!(0), r!(1)],
            vec![r!(1)],
        );
        let equation = [r!(1), r!(0), r!(1), r!(0), r!(0), r!(-1)];
        let residual = || substitute_implicit_conic(&equation, &circle);
        let determinant = || rational_pair_tangent_cross_polynomial(&circle, &parabola);
        after_denial(|| {
            let denied = UncertaintyReason::BudgetExhausted;
            assert_eq!(residual(), Classification::Uncertain(denied));
            assert!(matches!(
                determinant(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                power_polynomial_sequence(&[r!(1)], 0),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(decided(residual()), vec![r!(0); 5]);
        let grid = decided(determinant()).coefficients;
        assert!(grid.len() >= 3 && grid.iter().all(|row| row.len() >= 2));
        for (i, row) in grid.iter().enumerate() {
            for (j, coefficient) in row.iter().enumerate() {
                let expected = match (i, j) {
                    (0, 0) => r!(-2),
                    (1, 1) => r!(-8),
                    (2, 0) => r!(2),
                    _ => r!(0),
                };
                assert_eq!(coefficient, &expected);
            }
        }
    }

    /// The replayed point is the origin. Altering its stored x interval must
    /// neither identify it by witness nor discard the pair as separated.
    #[test]
    fn candidate_replay_rejects_stale_equality_and_separation() {
        let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
        let origin = CandidatePointReplay {
            evidence: Point2::from_values(0, 0).into(),
            x: zero.clone(),
            y: zero,
        };
        let mut stale = origin.clone();
        stale.x.interval.lower = Real::one();
        stale.x.interval.upper = Real::one();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (first, second) in [(&origin, &stale), (&stale, &origin)] {
                assert_eq!(
                    candidate_points_equal(first, second, &policy),
                    Classification::Decided(None)
                );
                assert!(!candidate_point_representations_disjoint(
                    first, second, &policy
                ));
            }
        }
    }

    /// Intersect translated conics at x = 3/2, retaining only finite contacts and
    /// excluding projective poles.
    #[test]
    fn implicit_conic_contacts_exclude_projective_poles() {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for middle_weight in [2, -1, -2] {
                for (dx, dy) in [(1, 0), (0, 1)] {
                    let curve = |dx, dy| {
                        RationalBezier2::try_new(
                            vec![
                                Point2::from_values(dx, dy),
                                Point2::from_values(1 + dx, 1 + dy),
                                Point2::from_values(2 + dx, dy),
                            ],
                            vec![Real::one(), Real::from(middle_weight), Real::one()],
                        )
                        .unwrap()
                    };
                    let first = curve(0, 0);
                    let second = curve(dx, dy);
                    let contacts = first.intersection_contacts(&second, &policy).unwrap();
                    assert!(matches!(
                        contacts,
                        RationalBezierIntersectionContacts2::Contacts(_)
                            | RationalBezierIntersectionContacts2::NoIntersection
                    ));
                    let expected_count = usize::from(dx == 1 && middle_weight != -1);
                    assert_eq!(contacts.isolated_contacts().len(), expected_count);
                    for contact in contacts.isolated_contacts() {
                        // The translated conics meet on x=3/2. Only one of
                        // y=(4 +/- sqrt(7))/3 belongs to each finite unit trace.
                        let radical = Real::from(7).sqrt().unwrap();
                        let height = if middle_weight == 2 {
                            Real::from(4) - radical
                        } else {
                            Real::from(4) + radical
                        };
                        let expected = CurvePoint2::from(Point2::new(
                            q(3, 2),
                            (height / Real::from(3)).unwrap(),
                        ));
                        assert!(matches!(
                            contact
                                .point()
                                .coincides_with_with_policy(&expected, &policy)
                                .value,
                            Classification::Decided(true)
                        ));
                        for (source, parameter) in [
                            (&first, contact.first_parameter()),
                            (&second, contact.second_parameter()),
                        ] {
                            let point = match parameter {
                                BezierParameter2::Exact(parameter) => CurvePoint2::from(
                                    source.point_at_with_policy(parameter, &policy).unwrap(),
                                ),
                                BezierParameter2::Algebraic(parameter) => {
                                    CurvePoint2::from(crate::tests::decided(
                                        source
                                            .point_at_algebraic_parameter(parameter, &policy)
                                            .unwrap(),
                                    ))
                                }
                            };
                            assert!(matches!(
                                contact
                                    .point()
                                    .coincides_with_with_policy(&point, &policy)
                                    .value,
                                Classification::Decided(true)
                            ));
                        }
                    }
                }
            }
        }
    }

    /// Distinguish the pole at 1/2 from finite quarter points in both exact and
    /// isolated parameter evidence.
    #[test]
    fn rational_contact_evidence_preserves_affine_domain_blockers() {
        use crate::tests::decided;
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        let curve = RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::from_values(1, 1),
                Point2::from_values(2, 0),
            ],
            vec![Real::one(), -Real::one(), Real::one()],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for value in [q(1, 4), q(1, 2), q(3, 4)] {
                let polynomial = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        vec![-value.clone(), Real::one()],
                        &policy,
                    )
                    .unwrap(),
                );
                let interval = decided(
                    BezierParameterInterval::try_new_with_policy(
                        Real::zero(),
                        Real::one(),
                        &policy,
                    )
                    .unwrap(),
                );
                let isolated = decided(
                    BezierAlgebraicParameter2::try_isolate_with_policy(
                        polynomial, interval, &policy,
                    )
                    .unwrap(),
                );
                for parameter in [
                    BezierParameter2::Exact(value.clone()),
                    BezierParameter2::Algebraic(isolated),
                ] {
                    let result = exact_contact_point_evidence(&curve, &parameter, &policy).unwrap();
                    if value == q(1, 2) {
                        assert!(matches!(
                            result,
                            Classification::Uncertain(UncertaintyReason::Boundary)
                        ));
                    } else {
                        let expected = Point2::new(
                            if value == q(1, 4) {
                                Real::from(-1)
                            } else {
                                Real::from(3)
                            },
                            q(-3, 2),
                        );
                        let point = decided(result);
                        assert!(matches!(
                            point
                                .coincides_with_with_policy(&CurvePoint2::from(expected), &policy)
                                .value,
                            Classification::Decided(true)
                        ));
                    }
                }
            }
        }
    }

    use super::RationalBezierOverlapParameterCorrespondence2 as OverlapMap;
    use super::*;

    /// The unit curves (t², t³) and (u², 1−u³) meet only at t = u = ∛(1/2).
    /// The positive root of 2t² − 1 is simple. Denying its classification
    /// after isolation must stop replay even if the answer was already cached.
    #[test]
    fn rational_contact_replay_preserves_multiplicity_refusal() {
        use crate::test_support::{after_denial, decided_ok};
        let polynomial = decided_ok(BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![Real::from(-1), Real::zero(), Real::from(2)],
            &CurveContext::STRICT,
        ));
        let roots =
            decided_ok(polynomial.isolate_unit_interval_roots_with_policy(&CurveContext::STRICT));
        assert!(matches!(roots.as_slice(), [BezierParameter2::Algebraic(_)]));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || candidate_parameter_is_simple_root(&roots[0], &policy);
            assert_eq!(query(), Ok(true));
            after_denial(|| {
                assert_eq!(
                    query(),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted,
                    })
                );
            });
            assert_eq!(query(), Ok(true));
        }
    }

    /// Swapping operand order changes the determinant sign and both
    /// parameters. Keep the original reader intact across refusals and
    /// retries, and preserve replay order when appending a second visit.
    #[test]
    fn rational_contact_replay_preserves_shared_visits() {
        use crate::{storage::with_refused_workspace, test_support::decided};
        let contact = RationalBezierIntersectionContact2 {
            first_parameter: BezierParameter2::Exact(r!(1 / 4)),
            second_parameter: BezierParameter2::Exact(r!(3 / 4)),
            point: CurvePoint2::from(pt!(1, 0)),
            certified_transverse: true,
            tangent_cross_sign: Some(RealSign::Positive),
        };
        let reversed = RationalBezierIntersectionContact2 {
            first_parameter: contact.second_parameter.clone(),
            second_parameter: contact.first_parameter.clone(),
            tangent_cross_sign: Some(RealSign::Negative),
            ..contact.clone()
        };
        let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        let single = || RationalBezierIntersectionContacts2::single(contact.clone());
        assert_eq!(with_refused_workspace(1, 0, single), refused);
        let report = decided(single());
        let swap = || reverse_rational_intersection_contacts(report.clone());
        assert_eq!(with_refused_workspace(1, 0, swap), refused);
        let swapped = decided(swap());
        assert_eq!(swapped.isolated_contacts(), std::slice::from_ref(&reversed));
        let address = swapped.isolated_contacts().as_ptr();
        let restored = decided(reverse_rational_intersection_contacts(swapped));
        assert_eq!(restored.isolated_contacts().as_ptr(), address);
        assert_eq!(restored, report);
        let append = || append_complete_rational_contacts(report.clone(), vec![reversed.clone()]);
        for slots in [1, 2] {
            assert_eq!(with_refused_workspace(slots, 0, append), refused);
            assert_eq!(
                decided(append()).isolated_contacts(),
                &[contact.clone(), reversed.clone()]
            );
            assert_eq!(report.isolated_contacts(), std::slice::from_ref(&contact));
        }
    }

    /// A refused algebraic replay must allow a fresh read of the same projections.
    #[test]
    fn rational_contact_replay_retries_after_work_refusal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let curve = |reverse_y: bool| {
                let y = i32::from(reverse_y);
                RationalBezier2::try_new(
                    vec![
                        Point2::from_values(0, y),
                        Point2::from_values(0, y),
                        Point2::new(r!(1 / 3), Real::from(y)),
                        Point2::from_values(1, 1 - y),
                    ],
                    vec![Real::one(); 4],
                )
                .unwrap()
            };
            let context =
                RationalBezierIntersectionContext::try_new(&curve(false), &curve(true), &policy)
                    .unwrap();
            let mut reported_denial = false;
            let attempt = crate::evaluate_with_budget(
                policy.predicate_policy(),
                crate::WorkBudget::ZERO,
                || {
                    reported_denial = matches!(context.try_contacts(), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted);
                },
            );
            assert!(attempt.result.is_err());
            let result = context.try_contacts().unwrap();
            let RationalBezierIntersectionContacts2::Contacts(contacts) = result.as_ref() else {
                panic!("the larger-budget retry must recover the unique contact")
            };
            assert!(reported_denial, "the first read must report exhausted work");
            assert_eq!(contacts.len(), 1);
            for parameter in [&contacts[0].first_parameter, &contacts[0].second_parameter] {
                assert_eq!(
                    signed_coefficients_at_parameter(
                        &[(-1).into(), Real::zero(), Real::zero(), 2.into()],
                        parameter,
                        &policy
                    )
                    .unwrap(),
                    Classification::Decided(RealSign::Zero)
                );
            }

            // If a later span pair refuses work, these established contacts still belong
            // to the prepared pair and can be reused by the enclosing query's retry.
            let warm = crate::evaluate_with_budget(
                policy.predicate_policy(),
                crate::WorkBudget::ZERO,
                || {
                    let report = context.try_contacts().unwrap();
                    let RationalBezierIntersectionContacts2::Contacts(warm) = report.as_ref()
                    else {
                        panic!("expected the completed pair report")
                    };
                    assert!(Shared::ptr_eq(warm, contacts));
                },
            );
            assert!(warm.result.is_ok());

            let prepared = crate::curve_intersection::CurveIntersectionContext::try_new(
                &curve(false).try_into().unwrap(),
                &curve(true).try_into().unwrap(),
                &policy,
            )
            .unwrap();
            let denied = crate::evaluate_with_budget(
                policy.predicate_policy(),
                crate::WorkBudget::ZERO,
                || {
                    assert!(
                        matches!(prepared.result(), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert!(denied.result.is_err());
            for _ in 0..2 {
                let report = prepared.result().unwrap();
                assert!(report.is_complete());
                assert_eq!(report.contacts().len(), 1);
                assert!(report.overlaps().is_empty());
            }
        }
    }

    use crate::bezier_parameter::BezierParameterRay2;

    /// Use the exact binary value of a finite floating-point input. Nonfinite fixture
    /// data fails conversion.
    fn exact_f64(value: f64) -> Real {
        Real::try_from(value).expect("finite binary rational")
    }

    /// Check extended parabola crossings and tangency against the original line
    /// orientation under both signs of the common weight.
    #[test]
    fn finite_line_roots_preserve_tangency_crossing_and_denominator_sign() {
        use crate::test_support::decided;
        let ratio = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for sign in [-1, 1] {
                let curve = RationalBezier2::try_new(
                    vec![
                        Point2::from_values(0, 4),
                        Point2::new(ratio(1, 2), 2.into()),
                        Point2::from_values(1, 1),
                    ],
                    vec![Real::from(sign); 3],
                )
                .unwrap();
                for (lower, upper) in [(ratio(3, 2), Real::from(3)), (Real::from(3), ratio(3, 2))] {
                    let range = CurveParameterRange2::new_validated(lower.into(), upper.into());
                    for (height, expected, kind, direction) in [
                        (
                            Real::zero(),
                            Real::from(2),
                            BezierLineContactKind::Tangent,
                            None,
                        ),
                        (
                            Real::one(),
                            Real::from(3),
                            BezierLineContactKind::Crossing,
                            Some(BezierLineCrossingDirection::NegativeToPositive),
                        ),
                    ] {
                        let line = LineSeg2::try_new(
                            Point2::new(Real::zero(), height.clone()),
                            Point2::new(Real::one(), height),
                        )
                        .unwrap();
                        let BezierLineContactRelation::Contacts { contacts } =
                            decided(curve.relation_to_line_on_range(&line, &range, &policy))
                        else {
                            panic!("one exterior contact must survive");
                        };
                        let [contact] = contacts.as_slice() else {
                            panic!("one contact");
                        };
                        assert_eq!(
                            decided(
                                contact
                                    .parameter()
                                    .cmp_by_refinement_with_policy(
                                        &BezierParameter2::Exact(expected),
                                        &policy
                                    )
                                    .unwrap()
                            ),
                            Ordering::Equal
                        );
                        assert_eq!(contact.kind(), kind);
                        assert_eq!(contact.crossing_direction(), direction);
                    }
                    let line = LineSeg2::try_new(
                        Point2::new(Real::zero(), ratio(1, 2)),
                        Point2::new(Real::one(), ratio(1, 2)),
                    )
                    .unwrap();
                    let BezierLineContactRelation::Contacts { contacts } =
                        decided(curve.relation_to_line_on_range(&line, &range, &policy))
                    else {
                        panic!("an algebraic exterior contact must survive");
                    };
                    let [contact] = contacts.as_slice() else {
                        panic!("one algebraic contact");
                    };
                    let BezierParameter2::Algebraic(parameter) = contact.parameter() else {
                        panic!("the original polynomial root stays algebraic");
                    };
                    assert_eq!(
                        signed_coefficients_at_parameter(
                            parameter.polynomial().coefficients(),
                            contact.parameter(),
                            &policy
                        )
                        .unwrap(),
                        Classification::Decided(RealSign::Zero)
                    );
                    let image = crate::tests::decided(
                        curve
                            .point_at_algebraic_parameter(parameter, &policy)
                            .unwrap(),
                    );
                    assert_eq!(
                        image
                            .coordinate_order_to_real(false, &ratio(1, 2), &policy)
                            .unwrap(),
                        Classification::Decided(Ordering::Equal)
                    );
                }
            }
        }
    }

    /// A clipped vector may have spare capacity. Denial of either
    /// fixed-length slice must discard both. Cancellation during the
    /// second allocation must also leave a fresh retry possible.
    #[test]
    fn resultant_projection_retries_fixed_storage() {
        let prepare = || {
            let mut roots = vec![BezierParameter2::Exact(r!(1 / 4)); 4];
            roots.truncate(1);
            CurveIntersectionCandidates2::Candidates {
                first_parameters: roots,
                second_parameters: vec![BezierParameter2::Exact(r!(3 / 4))],
            }
            .into_fixed_projections()
        };
        for skip in [0, 1] {
            assert!(matches!(
                crate::storage::with_refused_workspace(1, skip, prepare),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let token = crate::CancellationToken::new();
        let cancelled = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert!(matches!(
                    crate::storage::interrupt_workspace(1, 1, Some(token.clone()), prepare),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            hypersolve::work_budget::WorkKind::Cancellation
        );
        let Classification::Decided(CurveIntersectionCandidates2::Candidates {
            first_parameters,
            second_parameters,
        }) = prepare()
        else {
            panic!("both lists must survive a retry")
        };
        assert_eq!(&*first_parameters, &[BezierParameter2::Exact(r!(1 / 4))]);
        assert_eq!(&*second_parameters, &[BezierParameter2::Exact(r!(3 / 4))]);
    }

    /// Exercise both prepared report paths with a deliberately partial
    /// replay. No read may copy the two nonempty lists or lose the second
    /// possible visit while the consumer decides whether to use a fallback.
    #[test]
    fn rational_contact_replay_borrows_incomplete_projections() {
        use crate::CurveCertainty::Certified;
        use crate::test_support::weighted_cubic;
        let first = weighted_cubic();
        let second = first.reversed().unwrap();
        let report = RationalBezierIntersectionContacts2::Incomplete {
            contacts: crate::test_support::decided(crate::storage::share_slice([])),
            candidates: CurveIntersectionCandidates2::Candidates {
                first_parameters: vec![BezierParameter2::Exact(r!(1 / 4))],
                second_parameters: vec![
                    BezierParameter2::Exact(r!(1 / 2)),
                    BezierParameter2::Exact(r!(3 / 4)),
                ],
            },
        };
        let addresses = |report: &RationalBezierIntersectionContacts2| {
            let RationalBezierIntersectionContacts2::Incomplete {
                candidates:
                    CurveIntersectionCandidates2::Candidates {
                        first_parameters,
                        second_parameters,
                    },
                ..
            } = report
            else {
                panic!("incomplete evidence lost")
            };
            assert_eq!(first_parameters.len(), 1);
            assert_eq!(second_parameters.len(), 2);
            (first_parameters.as_ptr(), second_parameters.as_ptr())
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for evidence in [
                RationalBezierPairEvidence::Contacts(report.clone()),
                RationalBezierPairEvidence::Candidates {
                    projections: CurveIntersectionCandidates2::DegenerateResultant,
                    contacts: crate::CurveOutcome::new(Ok(report.clone()), Certified).into(),
                },
            ] {
                let context = RationalBezierIntersectionContext {
                    data: RationalBezierIntersectionContextData {
                        first: first.clone(),
                        second: second.clone(),
                        evidence,
                    },
                    policy,
                    preparation_certainty: Certified,
                };
                let a = context.try_contacts().unwrap();
                let b = context.try_contacts().unwrap();
                assert_eq!(a, b);
                assert_eq!(addresses(&a), addresses(&b));
            }
        }
    }

    /// (3t − 1)(1 + t²) has a single unit root. Two Bernstein
    /// splits separate it from the domain boundaries in [1/4, 1/2].
    /// Three more splits narrow the bracket below 1/18 for replay.
    #[test]
    fn resultant_projection_charges_rational_bisections() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};

        let polynomial =
            BezierParameterPolynomial::try_new_power_basis(vec![r!(-1), r!(3), r!(-1), r!(3)])
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || {
                project_resultant_roots(
                    &polynomial,
                    CurveParameterDomain2::new(&CurveParameterRange2::unit(), None),
                    &policy,
                )
            };
            for denied in [
                crate::storage::refuse_workspace_for::<num::BigInt, _>(4, query),
                crate::storage::refuse_workspace_for::<u32, _>(4, query),
            ] {
                assert!(matches!(
                    denied,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let run = |refinements| {
                with_budget(
                    WorkBudget {
                        refinements,
                        ..WorkBudget::UNLIMITED
                    },
                    query,
                )
            };
            for limit in [0, 4] {
                let denied = run(limit);
                assert_eq!(denied.usage.refinements, limit);
                assert!(
                    matches!(denied.result, Err(reason) if reason.kind() == WorkKind::RootRefinement)
                );
            }
            let retry = run(5);
            assert_eq!(retry.usage.refinements, 5);
            let Classification::Decided(ResultantParameterProjection::Parameters(roots)) =
                retry.result.unwrap().unwrap()
            else {
                panic!("the rational unit root must survive projection")
            };
            assert!(matches!(roots.as_slice(), [BezierParameter2::Exact(t)] if t == &r!(1/3)));
        }
    }

    /// The only unit root of 2t² − 1 is positive. Losing either coefficient
    /// buffer must stop the projection even when ordinary isolation could
    /// recover the same value without the optional square-free polynomial.
    #[test]
    fn resultant_projection_retries_coefficient_storage() {
        let report = CurveIntersectionResultantReport {
            status: CurveIntersectionResultantStatus::Constructed,
            retained_parameter: CurveResultantParameter::First,
            eliminated_parameter: CurveResultantParameter::Second,
            degree_bound: 2,
            resultant_coefficients: vec![r!(-1), r!(0), r!(2)],
            resultant_error: None,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let project = || {
                resultant_parameter_projection(
                    report.clone(),
                    CurveParameterDomain2::new(&CurveParameterRange2::unit(), None),
                    &policy,
                )
                .unwrap()
            };
            let polynomial = || resultant_parameter_polynomial(report.clone(), &policy).unwrap();
            assert!(matches!(
                crate::storage::with_refused_workspace(3, 0, polynomial),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            let equation = BezierParameterPolynomial::try_new_power_basis(
                report.resultant_coefficients.clone(),
            )
            .unwrap();
            for denied in [
                crate::bezier_offset::refuse_matching_row::<Real, _>(2, 0, polynomial).map(|_| ()),
                crate::bezier_offset::refuse_matching_row::<Real, _>(2, 0, || {
                    rational_square_free_polynomial(&equation, &policy)
                })
                .map(|_| ()),
            ] {
                assert_eq!(
                    denied,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
            assert_eq!(
                crate::test_support::decided(rational_square_free_polynomial(&equation, &policy))
                    .unwrap()
                    .coefficients(),
                equation.coefficients()
            );
            for skip in 0..2 {
                let denied = crate::storage::with_refused_workspace(3, skip, project);
                assert!(matches!(
                    denied,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
            }
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    project(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            let Classification::Decided(ResultantParameterProjection::Parameters(roots)) =
                project()
            else {
                panic!("retry must return ordinary roots")
            };
            let [root] = roots.as_slice() else {
                panic!("one positive root")
            };
            assert_eq!(
                root.cmp_by_refinement_with_policy(
                    &BezierParameter2::Exact(r!(1 / 2).sqrt().unwrap()),
                    &policy
                )
                .unwrap(),
                Classification::Decided(Ordering::Equal)
            );
        }
    }

    /// The only root of t − 2 lies beyond the closed unit span. Refusing
    /// the first exterior slot cannot turn this ray into an empty projection.
    #[test]
    fn resultant_projection_retries_incident_storage() {
        let polynomial =
            BezierParameterPolynomial::try_new_power_basis(vec![r!(-2), r!(1)]).unwrap();
        let unit = CurveParameterRange2::unit();
        let anchor = Real::one();
        let ray = BezierParameterRay2 {
            anchor: &anchor,
            direction: BezierParameterRayDirection2::Increasing,
            barrier: None,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let project = || {
                extend_resultant_parameter_projection(
                    &polynomial,
                    Vec::new(),
                    CurveParameterDomain2::new(&unit, Some(ray)),
                    &policy,
                )
                .unwrap()
            };
            // Three one-slot reservations isolate and map the root.
            // The fourth admits it to the initially empty projection.
            for skip in 0..4 {
                let denied = crate::storage::with_refused_workspace(1, skip, project);
                assert!(matches!(
                    denied,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
            }
            let Classification::Decided(ResultantParameterProjection::Parameters(roots)) =
                project()
            else {
                panic!("the retry must recover the incident root")
            };
            assert_eq!(roots, [BezierParameter2::Exact(r!(2))]);
        }
    }

    /// A qualified selected endpoint needs admission before strict
    /// clipping. For 32768 u^15 = (1/2)^(1/9), 1/4 < u < 1/2.
    /// The translated interval [u+3/4, u+5/4] contains the unique
    /// root 3/2 of 2t − 3, in either traversal. A restricted caller
    /// cannot borrow another observation's admission.
    #[test]
    fn resultant_projection_preserves_selected_boundary_qualification() {
        let policy = CurveContext::APPROXIMATE_512;
        let selected = crate::policy::resolve_certified_value(&policy, |attempt| {
            attempt.observe_approximate_512();
            crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                r!(1 / 2),
                32_768,
                attempt,
            )
        });
        assert_eq!(
            selected.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        let source = CurveParameter2::from_selected_fiber(selected.value);
        let [lo, hi] = [r!(3 / 4), r!(5 / 4)].map(|offset| {
            let moved = crate::policy::resolve_certified_value(&policy, |attempt| {
                source.affine_image_unbounded(&Real::one(), &offset, attempt)
            });
            assert_eq!(
                moved.certainty,
                crate::CurveCertainty::Approximate512Consumed
            );
            crate::test_support::decided_ok(moved.value)
        });
        let report = CurveIntersectionResultantReport {
            status: CurveIntersectionResultantStatus::Constructed,
            retained_parameter: CurveResultantParameter::First,
            eliminated_parameter: CurveResultantParameter::Second,
            degree_bound: 1,
            resultant_coefficients: vec![r!(-3), r!(2)],
            resultant_error: None,
        };
        for [start, end] in [[lo.clone(), hi.clone()], [hi, lo]] {
            let range = CurveParameterRange2::new_validated(start, end);
            let projection = crate::test_support::qualified_replay(|| {
                resultant_parameter_projection(
                    report.clone(),
                    CurveParameterDomain2::new(&range, None),
                    &policy,
                )
            });
            let ResultantParameterProjection::Parameters(roots) = projection else {
                panic!("a single root must survive clipping")
            };
            assert_eq!(roots, [BezierParameter2::Exact(r!(3 / 2))]);
        }
    }

    /// Exercise quartic projection on reversed, bounded and selected domains, keeping
    /// incident rays on the correct side of a barrier.
    #[test]
    fn resultant_domains_own_finite_and_incident_roots_in_the_original_chart() {
        let ratio = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        // (t-1/4)(t^2-1/2)(t-3/2), paired with u=0. Both unit
        // and exterior roots belong to the same original resultant carrier.
        let equation = BivariatePolynomial::new(
            [(-3, 16), (7, 8), (-1, 8), (-7, 4), (1, 1)]
                .into_iter()
                .map(|(n, d)| vec![ratio(n, d)])
                .collect(),
        );
        let other = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
        let report = resultant_bivariate_polynomial_system_complete(
            &equation,
            &other,
            CurveResultantParameter::First,
            CurveIntersectionResultantConfig {
                min_precision: RATIONAL_INTERSECTION_RESULTANT_PRECISION,
                max_resultant_degree: MAX_RATIONAL_INTERSECTION_RESULTANT_DEGREE,
            },
        );
        let quarter = ratio(1, 4);
        let root = ratio(1, 2).sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let project = |range: &CurveParameterRange2, ray| {
                let Classification::Decided(projected) = resultant_parameter_projection(
                    report.clone(),
                    CurveParameterDomain2::new(range, ray),
                    &policy,
                )
                .unwrap() else {
                    panic!("the exact finite-plus-ray projection must decide")
                };
                match projected {
                    ResultantParameterProjection::Empty => Vec::new(),
                    ResultantParameterProjection::Parameters(parameters) => parameters,
                    _ => panic!("the isolated resultant must retain ordinary root certificates"),
                }
            };
            let check = |parameters: Vec<BezierParameter2>, expected: &[Real]| {
                assert_eq!(parameters.len(), expected.len());
                for expected in expected {
                    assert!(parameters.iter().any(|parameter| {
                        parameter
                            .cmp_by_refinement_with_policy(
                                &BezierParameter2::Exact(expected.clone()),
                                &policy,
                            )
                            .unwrap()
                            == Classification::Decided(Ordering::Equal)
                    }));
                }
            };
            for (start, end, expected) in [
                (ratio(1, 8), ratio(3, 8), quarter.clone()),
                (ratio(5, 8), ratio(7, 8), root.clone()),
                (ratio(5, 4), ratio(7, 4), ratio(3, 2)),
                (-Real::one(), -ratio(1, 2), -&root),
                (
                    Real::from(2).sqrt().unwrap(),
                    Real::from(3).sqrt().unwrap(),
                    ratio(3, 2),
                ),
            ] {
                for [start, end] in [[start.clone(), end.clone()], [end, start]] {
                    check(
                        project(
                            &CurveParameterRange2::new_validated(start.into(), end.into()),
                            None,
                        ),
                        std::slice::from_ref(&expected),
                    );
                }
            }
            let narrow =
                CurveParameterRange2::new_validated(ratio(1, 8).into(), ratio(3, 8).into());
            let one_barrier = BezierParameter2::Exact(Real::one());
            let ray = BezierParameterRay2 {
                anchor: &quarter,
                direction: BezierParameterRayDirection2::Increasing,
                barrier: Some(&one_barrier),
            };
            // The unit root beyond the actual finite range belongs to the ray.
            check(
                project(&narrow, Some(ray)),
                &[quarter.clone(), root.clone()],
            );
            let root_barrier = BezierParameter2::Exact(root.clone());
            check(
                project(
                    &narrow,
                    Some(BezierParameterRay2 {
                        barrier: Some(&root_barrier),
                        ..ray
                    }),
                ),
                std::slice::from_ref(&quarter),
            );
            // A barrier limits ray ownership, never an authored finite root.
            let half_barrier = BezierParameter2::Exact(ratio(1, 2));
            check(
                project(
                    &CurveParameterRange2::unit(),
                    Some(BezierParameterRay2 {
                        barrier: Some(&half_barrier),
                        ..ray
                    }),
                ),
                &[quarter.clone(), root.clone()],
            );

            let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                ratio(1, 2),
                32_768,
                &policy,
            );
            assert!(matches!(
                selected.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
            let selected = CurveParameter2::from_selected_fiber(selected);
            let [lower, upper] = [ratio(3, 4), ratio(5, 4)].map(|offset| {
                let Classification::Decided(parameter) = selected
                    .affine_image_unbounded(&Real::one(), &offset, &policy)
                    .unwrap()
                else {
                    panic!("the selected boundary must translate in its native field")
                };
                parameter
            });
            for [lower, upper] in [[lower.clone(), upper.clone()], [upper, lower]] {
                check(
                    project(&CurveParameterRange2::new_validated(lower, upper), None),
                    &[ratio(3, 2)],
                );
            }
        }
    }

    /// Force a degree-two refusal on a cubic and require the rational and bivariate
    /// continuations to certify the selected root.
    #[test]
    fn bounded_curve_resultants_rejoin_the_uncapped_authority() {
        let half = r!(1 / 2);
        let first_equation = BivariatePolynomial::new(vec![
            vec![Real::zero(), Real::one()],
            vec![Real::zero()],
            vec![Real::zero()],
            vec![Real::from(-1_i8)],
        ]);
        let second_equation = BivariatePolynomial::new(vec![vec![-half.clone(), Real::one()]]);
        let bounded = CurveIntersectionResultantConfig {
            min_precision: RATIONAL_INTERSECTION_RESULTANT_PRECISION,
            max_resultant_degree: 2,
        };
        assert_eq!(
            hypersolve::resultant_bivariate_polynomial_system(
                &first_equation,
                &second_equation,
                CurveResultantParameter::First,
                bounded,
            )
            .status,
            CurveIntersectionResultantStatus::DegreeBoundExceeded,
        );

        let third = r!(1 / 3);
        let two_thirds = r!(2 / 3);
        let cubic = RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::new(third, Real::zero()),
                Point2::new(two_thirds, Real::zero()),
                Point2::from_values(1, 1),
            ],
            vec![Real::one(); 4],
        )
        .unwrap();
        let line = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), half.clone()),
                Point2::new(Real::one(), half.clone()),
            ],
            vec![Real::one(); 2],
        )
        .unwrap();
        assert_eq!(
            resultant_rational_parametric_curve_intersection(
                cubic.homogeneous_power_basis().unwrap(),
                line.homogeneous_power_basis().unwrap(),
                CurveResultantParameter::First,
                bounded,
            )
            .status,
            CurveIntersectionResultantStatus::DegreeBoundExceeded,
        );

        let defining = vec![-half, Real::zero(), Real::zero(), Real::one()];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let work = || {
                crate::policy::resolve_certified_value(&policy, |attempt| {
                    let polynomial = resultant_bivariate_polynomial_system_complete(
                        &first_equation,
                        &second_equation,
                        CurveResultantParameter::First,
                        bounded,
                    );
                    let rational = resultant_rational_parametric_curve_intersection_complete(
                        cubic.homogeneous_power_basis().unwrap(),
                        line.homogeneous_power_basis().unwrap(),
                        CurveResultantParameter::First,
                        bounded,
                    );
                    let projections = [polynomial, rational].map(|report| {
                        resultant_parameter_projection(
                            report,
                            CurveParameterDomain2::new(&CurveParameterRange2::unit(), None),
                            attempt,
                        )
                        .unwrap()
                    });
                    let mut parameters = Vec::with_capacity(2);
                    for projection in projections {
                        let Classification::Decided(ResultantParameterProjection::Parameters(
                            projected,
                        )) = projection
                        else {
                            return Classification::Uncertain(UncertaintyReason::Predicate);
                        };
                        let [parameter] = projected.as_slice() else {
                            return Classification::Uncertain(UncertaintyReason::Boundary);
                        };
                        if crate::bezier_parameter::signed_coefficients_at_parameter(
                            &defining, parameter, attempt,
                        )
                        .unwrap()
                            != Classification::Decided(RealSign::Zero)
                        {
                            return Classification::Uncertain(UncertaintyReason::Predicate);
                        }
                        parameters.push(parameter.clone());
                    }
                    Classification::Decided(parameters)
                })
            };
            #[cfg(feature = "dispatch-trace")]
            let outcome = hyperreal::dispatch_trace::with_recording(work);
            #[cfg(not(feature = "dispatch-trace"))]
            let outcome = work();
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace();
            assert!(
                matches!(outcome.value, Classification::Decided(parameters) if parameters.len() == 2)
            );
            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
            #[cfg(feature = "dispatch-trace")]
            assert!(
                trace.path_count(
                    "hypersolve",
                    "bivariate-resultant",
                    "unbounded-cold-continuation",
                ) >= 2,
                "both bounded projection forms must rejoin the same exact continuation: {trace:?}",
            );
        }
    }

    /// Use weights `1, −1/2, 1`. The denominator `1 − 3t + 3t²` has minimum `1/4` despite
    /// the negative middle weight.
    fn finite_mixed_weight_quadratic() -> RationalBezier2 {
        RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::from_values(1, 1),
                Point2::from_values(2, 0),
            ],
            vec![Real::one(), -r!(1 / 2), Real::one()],
        )
        .unwrap()
    }

    /// Transport mixed-weight overlaps in both orientations and reject a negative
    /// projective ratio that cannot preserve the unit chart.
    #[test]
    fn mixed_weight_projective_overlap_preserves_the_finite_parameter_domain() {
        // W(t)=1-3t+3t^2 >= 1/4. Scaling the middle and last weights by
        // 2 and 4 composes t=2u/(1+u), whose denominator is positive on [0,1].
        let first = finite_mixed_weight_quadratic();
        let unit = BezierParameterRange2::from_exact(Real::zero(), Real::one());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for common_scale in [Real::one(), Real::from(-2)] {
                let second = RationalBezier2::try_new(
                    first.affine_control_points().unwrap().unwrap().to_vec(),
                    [Real::one(), Real::from(-1), Real::from(4)]
                        .into_iter()
                        .map(|weight| weight * &common_scale)
                        .collect(),
                )
                .unwrap();
                for reversed in [false, true] {
                    let second = if reversed {
                        second.reversed().unwrap()
                    } else {
                        second.clone()
                    };
                    let Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
                        overlap,
                    )) = first.image_overlap(&second, &policy)
                    else {
                        panic!("mixed weights must retain the complete projective overlap");
                    };
                    assert_eq!(
                        overlap.orientation,
                        if reversed {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        }
                    );
                    let correspondence =
                        crate::test_support::decided(OverlapMap::new(&first, &second, &policy));
                    for t in [Real::zero(), r!(1 / 3), Real::one()] {
                        let parameter = BezierParameter2::Exact(t.clone());
                        let mut expected = (&t / (Real::from(2) - &t)).unwrap();
                        if reversed {
                            expected = Real::one() - expected;
                        }
                        let Classification::Decided(Some(mapped)) = correspondence
                            .map_first_to_second(&parameter, &unit, &unit, &policy)
                            .unwrap()
                        else {
                            panic!("the finite projective image must be exact");
                        };
                        assert_eq!(mapped.scalar(), Some(&expected));
                        assert_eq!(
                            first.point_at_classified(&t, &policy),
                            second.point_at_classified(&expected, &policy),
                        );
                        assert_eq!(
                            correspondence
                                .map_second_to_first(&mapped, &unit, &unit, &policy)
                                .unwrap(),
                            Classification::Decided(Some(parameter))
                        );
                    }
                }
            }
            let complementary = RationalBezier2::try_new(
                first.affine_control_points().unwrap().unwrap().to_vec(),
                vec![Real::one(), r!(1 / 2), Real::one()],
            )
            .unwrap();
            assert!(
                matches!(
                    first.endpoint_parameter_relation(&complementary, false, &policy),
                    Classification::Decided(None)
                ),
                "a negative projective scale does not preserve the finite unit image"
            );
        }
    }

    /// Check degree and endpoint preservation for eight cache readers.
    /// Threaded readers race on degree ten before lower degrees are queried.
    #[test]
    fn shared_degree_elevations_preserve_the_requested_degree() {
        let curve = finite_mixed_weight_quadratic();
        crate::test_support::shared_reads(8, |_| {
            let elevated = curve.elevated_to_degree(10).unwrap();
            assert_eq!(elevated.degree(), 10);
            assert_eq!(elevated.start(), curve.start());
            assert_eq!(elevated.end(), curve.end());
        });
        for degree in 2..=10 {
            assert_eq!(curve.elevated_to_degree(degree).unwrap().degree(), degree);
        }
    }

    /// Elevate a cubic with two zero interior weights and verify finite
    /// positions and tangents without requiring an affine control polygon.
    #[test]
    fn homogeneous_representation_preserves_exact_degree_elevation() {
        // W=1-3t+3t^2 is strictly positive on [0,1]. Its degree-three
        // Bernstein weights are [1,0,0,1]; the middle controls are infinite.
        let source = finite_mixed_weight_quadratic();
        let elevated = source.elevated_to_degree(3).unwrap();
        assert_eq!(elevated.degree(), 3);
        assert!(elevated.affine_control_points().unwrap().is_none());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let bounds = elevated.certified_bounds().unwrap();
            let line =
                LineSeg2::try_new(Point2::from_values(-2, -1), Point2::from_values(4, -1)).unwrap();
            let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) =
                elevated.relation_to_line_with_contacts(&line, &policy)
            else {
                panic!("homogeneous line incidence must retain the exact tangent");
            };
            assert_eq!(contacts.len(), 1);
            assert_eq!(contacts[0].kind(), BezierLineContactKind::Tangent);
            assert_eq!(
                contacts[0]
                    .parameter()
                    .cmp_by_interval_with_policy(&BezierParameter2::Exact(r!(1 / 2)), &policy)
                    .unwrap(),
                Classification::Decided(Ordering::Equal)
            );
            for numerator in 0..=4 {
                let parameter = (Real::from(numerator) / Real::from(4_i8)).unwrap();
                let expected = source.point_at_with_policy(&parameter, &policy).unwrap();
                let actual = elevated.point_at_with_policy(&parameter, &policy).unwrap();
                assert_eq!(
                    bounds.contains_point_with_policy(&actual, &policy),
                    Classification::Decided(true)
                );
                assert_eq!(
                    real_sign(&actual.distance_squared(&expected), &policy),
                    Some(RealSign::Zero)
                );
            }
        }
    }

    /// Split a mixed-weight conic at two thirds and compare both local charts
    /// with the corresponding original parameters.
    #[test]
    fn homogeneous_representation_preserves_exact_split() {
        let source = finite_mixed_weight_quadratic();
        let split = r!(2 / 3);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided((left, right)) =
                source.split_at_exact_with_policy(&split, &policy).unwrap()
            else {
                panic!("a finite split must retain its infinite intermediate control");
            };
            assert_eq!(left.degree(), 2);
            assert_eq!(right.degree(), 2);
            assert_eq!(left.end(), right.start());
            for numerator in 0..=4 {
                let parameter = (Real::from(numerator) / Real::from(4_i8)).unwrap();
                for (curve, original) in [
                    (&left, &parameter * &split),
                    (&right, &split + &parameter * (Real::one() - &split)),
                ] {
                    let expected = source.point_at_with_policy(&original, &policy).unwrap();
                    let actual = curve.point_at_with_policy(&parameter, &policy).unwrap();
                    assert_eq!(
                        real_sign(&actual.distance_squared(&expected), &policy),
                        Some(RealSign::Zero)
                    );
                }
            }
        }
    }

    /// Require direct linear parameter transport for the unit-weight degree-one
    /// representation.
    #[test]
    fn unit_weight_degree_one_curve_exposes_its_exact_line_parameterization() {
        let start = Point2::new(Real::from(-2_i8), Real::from(3_i8));
        let end = Point2::new(Real::from(5_i8), Real::from(-7_i8));
        let curve = RationalBezier2::try_new(
            vec![start.clone(), end.clone()],
            vec![Real::one(), Real::one()],
        )
        .unwrap();

        assert_eq!(
            curve.exact_linear_parameterization_line(),
            Some(LineSeg2::try_new(start, end).unwrap())
        );
    }

    /// Keep symbolic and closely spaced algebraic endpoints intact while using
    /// rational outer bounds for discovery.
    #[test]
    fn discovery_envelopes_keep_endpoint_expressions_out_of_fiber_bounds() {
        let curve = RationalBezier2::try_new(
            vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
            vec![Real::one(), Real::one()],
        )
        .unwrap();
        let alpha = r!(1 / 2).sqrt().unwrap();
        let tiny = Real::from(2_i8).powi_i64(-600).unwrap();
        for (lower, upper) in [
            (alpha.clone(), Real::pi()),
            (&alpha - &tiny, &alpha + &tiny),
        ] {
            assert!(lower.exact_rational_ref().is_none());
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for reversed in [false, true] {
                    let (start, end) = if reversed {
                        (upper.clone(), lower.clone())
                    } else {
                        (lower.clone(), upper.clone())
                    };
                    let range = CurveParameterRange2::new_validated(start.into(), end.into());
                    let Classification::Decided(envelope) =
                        curve.finite_discovery_envelope(&range, &policy).unwrap()
                    else {
                        panic!("a finite polynomial source has a discovery envelope");
                    };
                    let (left, right) = envelope.scalar_endpoints().unwrap();
                    assert!(left.exact_rational_ref().is_some());
                    assert!(right.exact_rational_ref().is_some());
                    assert!(matches!(
                        compare_reals(left, &lower, &CurveContext::STRICT),
                        Some(Ordering::Less | Ordering::Equal)
                    ));
                    assert!(matches!(
                        compare_reals(right, &upper, &CurveContext::STRICT),
                        Some(Ordering::Greater | Ordering::Equal)
                    ));
                    assert_eq!(
                        curve.denominator_sign(&envelope),
                        Classification::Decided(RealSign::Positive)
                    );
                    // The discovery chart does not replace the authored
                    // endpoints, including a gap much smaller than 2^-512.
                    assert!(
                        range
                            .start()
                            .scalar()
                            .unwrap()
                            .exact_rational_ref()
                            .is_none()
                    );
                    assert!(range.end().scalar().unwrap().exact_rational_ref().is_none());
                }
            }
        }
    }

    /// Clip an enclosing interval before the exterior pole at two and reject a
    /// requested range that crosses the pole.
    #[test]
    fn rational_discovery_envelopes_clip_newly_enclosed_poles() {
        // W(t)=2-t. Both endpoint weights are positive on the authored unit
        // chart, while the queried exterior span begins just beyond its pole.
        let curve = RationalBezier2::try_new(
            vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
            vec![Real::from(2_i8), Real::one()],
        )
        .unwrap();
        let delta = Real::from(2_i8).sqrt().unwrap() * Real::from(2_i8).powi_i64(-600).unwrap();
        let lower = Real::from(2_i8) + delta;
        let upper = Real::from(3_i8);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let (start, end) = if reversed {
                    (upper.clone(), lower.clone())
                } else {
                    (lower.clone(), upper.clone())
                };
                let range = CurveParameterRange2::new_validated(start.into(), end.into());
                let Classification::Decided(envelope) =
                    curve.finite_discovery_envelope(&range, &policy).unwrap()
                else {
                    panic!("an excluded pole cannot block the finite exterior span");
                };
                let (left, right) = envelope.scalar_endpoints().unwrap();
                assert!(left.exact_rational_ref().is_some());
                assert!(right.exact_rational_ref().is_some());
                assert_eq!(
                    compare_reals(left, &Real::from(2_i8), &CurveContext::STRICT),
                    Some(Ordering::Greater)
                );
                assert!(matches!(
                    compare_reals(left, &lower, &CurveContext::STRICT),
                    Some(Ordering::Less | Ordering::Equal)
                ));
                assert_eq!(
                    compare_reals(right, &upper, &CurveContext::STRICT),
                    Some(Ordering::Equal)
                );
                assert_eq!(
                    curve.denominator_sign(&envelope),
                    Classification::Decided(RealSign::Negative)
                );
            }
            let crossing =
                CurveParameterRange2::new_validated(Real::one().into(), Real::from(3_i8).into());
            assert!(matches!(
                curve.finite_discovery_envelope(&crossing, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            ));
        }
    }

    /// Check the exterior sign of both gauges of `2 - t` after warming the unit cache
    /// and reject a range meeting the pole.
    #[test]
    fn denominator_sign_tracks_the_requested_range_and_keeps_unit_cache_scope() {
        let range = |start, end| {
            crate::CurveParameterRange2::new_validated(
                Real::from(start).into(),
                Real::from(end).into(),
            )
        };
        for scale in [Real::one(), -Real::one()] {
            // W(t)=scale*(2-t): the same support has opposite signs on
            // [0,1] and [3,4], separated by its projective pole at t=2.
            let curve = RationalBezier2::try_new(
                vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
                vec![Real::from(2) * &scale, scale.clone()],
            )
            .unwrap();
            let unit_sign = if scale == Real::one() {
                RealSign::Positive
            } else {
                RealSign::Negative
            };
            let exterior_sign = if unit_sign == RealSign::Positive {
                RealSign::Negative
            } else {
                RealSign::Positive
            };
            for (start, end, expected) in [
                (0, 1, unit_sign),
                (3, 4, exterior_sign),
                (4, 3, exterior_sign),
                (0, 1, unit_sign),
                (-3, -2, unit_sign),
            ] {
                assert_eq!(
                    curve.denominator_sign(&range(start, end)),
                    Classification::Decided(expected)
                );
            }
            for (start, end) in [(1, 3), (1, 2), (2, 3)] {
                assert_eq!(
                    curve.denominator_sign(&range(start, end)),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
            }
        }
    }

    /// Retain a zero intermediate weight on a finite extension and verify the endpoint
    /// `(2, -2/3)`.
    #[test]
    fn affine_subcurve_retains_zero_intermediate_weight_without_a_pole() {
        let half = r!(1 / 2);
        let two_thirds = r!(2 / 3);
        let source = RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::from_values(1, 1),
                Point2::from_values(2, 0),
            ],
            vec![Real::one(), half, Real::one()],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(extended) = source
                .subcurve_between_affine_exact(&Real::zero(), &Real::from(2_i8), &policy)
                .unwrap()
            else {
                panic!("the pole-free affine extension must materialize");
            };
            assert_eq!(extended.degree(), 2);
            assert!(extended.affine_control_points().unwrap().is_none());
            assert_eq!(extended.start(), &Point2::from_values(0, 0));
            assert_eq!(
                extended.end(),
                &Point2::new(Real::from(2_i8), -two_thirds.clone())
            );
            assert_eq!(
                extended.denominator_sign(&crate::CurveParameterRange2::unit()),
                Classification::Decided(RealSign::Positive)
            );
        }
    }

    /// Reject a subcurve whose parameter interval crosses the pole at two even when
    /// the requested endpoints are finite.
    #[test]
    fn affine_subcurve_rejects_a_crossed_projective_pole() {
        let half = r!(1 / 2);
        let source = RationalBezier2::try_new(
            vec![Point2::from_values(0, 0), Point2::from_values(1, 0)],
            vec![Real::one(), half],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                source
                    .subcurve_between_affine_exact(&Real::zero(), &Real::from(3_i8), &policy,)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            );
        }
    }

    /// Recover the exact parabola point `(3, 9)` by extending the chart to parameter
    /// `3/2`.
    #[test]
    fn affine_subcurve_materializes_a_finite_rational_parabola_extension() {
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        let three_halves = r!(3 / 2);
        let source = RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::new(half.clone(), Real::zero()),
                Point2::from_values(1, 1),
            ],
            vec![Real::one(), half, quarter],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(extended) = source
                .subcurve_between_affine_exact(&Real::zero(), &three_halves, &policy)
                .unwrap()
            else {
                panic!("the pre-pole rational parabola interval must materialize");
            };
            assert_eq!(extended.end(), &Point2::from_values(3, 9));
        }
    }

    /// At the positive root of 2t² = 1, compare the retained map with
    /// its resolved point using exact equality.
    #[test]
    fn deferred_parametric_point_reuses_source_polynomials_for_exact_equality() {
        let policy = CurveContext::STRICT;
        let half = r!(1 / 2);
        let Classification::Decided(polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-half, Real::zero(), Real::one()],
                &policy,
            )
            .unwrap()
        else {
            panic!("quadratic parameter polynomial was not certified");
        };
        let Classification::Decided(interval) =
            BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                .unwrap()
        else {
            panic!("unit parameter interval was not certified");
        };
        let Classification::Decided(parameter) =
            BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                .unwrap()
        else {
            panic!("positive quadratic parameter was not isolated");
        };
        let curve = RationalBezier2::try_new(
            vec![
                Point2::new(Real::from(-1_i8), Real::zero()),
                Point2::new(Real::zero(), Real::one()),
                Point2::new(Real::one(), Real::from(2_i8)),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        let deferred = RationalBezierAlgebraicPointImage2::from_parametric_source(
            curve.clone(),
            parameter.clone(),
            &policy,
        )
        .unwrap();
        let resolved = crate::tests::decided(
            curve
                .point_at_algebraic_parameter(&parameter, &policy)
                .unwrap(),
        );

        assert_eq!(
            deferred
                .same_retained_rational_point(&resolved, &policy)
                .unwrap(),
            Some(Classification::Decided(true))
        );
    }

    /// Keep the selected root of 2t⁴¹ = 1 in the contact expression.
    #[test]
    fn exact_contact_evidence_reuses_a_retained_high_degree_image() {
        let policy = CurveContext::STRICT;
        let mut coefficients = vec![Real::zero(); 42];
        coefficients[0] = r!(-1 / 2);
        coefficients[41] = Real::one();
        let Classification::Decided(polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, &policy)
                .unwrap()
        else {
            panic!("degree-41 parameter polynomial was not certified");
        };
        let Classification::Decided(interval) =
            BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                .unwrap()
        else {
            panic!("degree-41 root interval was not certified");
        };
        let Classification::Decided(parameter) =
            BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                .unwrap()
        else {
            panic!("positive degree-41 parameter was not isolated");
        };
        let curve = RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::from_values(1, 2),
                Point2::from_values(3, -1),
            ],
            vec![Real::one(), Real::from(2_i8), Real::from(3_i8)],
        )
        .unwrap();
        let retained_image = crate::tests::decided(
            curve
                .point_at_algebraic_parameter(&parameter, &policy)
                .unwrap(),
        );
        assert_eq!(
            retained_image.status(),
            crate::BezierAlgebraicImageStatus::RetainedRationalExpression
        );
        assert_eq!(retained_image.retained_parameter(), Some(&parameter));

        let evidence = crate::tests::decided(
            exact_contact_point_evidence(
                &curve,
                &BezierParameter2::Algebraic(parameter.clone()),
                &policy,
            )
            .unwrap(),
        );
        let CurvePoint2(CurvePointData2::Algebraic(retained)) = evidence else {
            panic!("the high-degree contact must remain algebraic");
        };
        assert_eq!(
            retained.status(),
            crate::BezierAlgebraicImageStatus::RetainedRationalExpression
        );
        assert_eq!(retained.retained_parameter(), Some(&parameter));
        assert_eq!(retained, retained_image);
    }

    /// Recover the off-diagonal visits at `1/4` and `3/4` and their projectively
    /// transformed parameters with the correct tangent order.
    #[test]
    fn off_diagonal_self_contacts_share_one_rational_authority() {
        let controls = vec![
            Point2::new(Real::from(9_i8), Real::zero()),
            Point2::new(Real::from(-7_i8), Real::from(3_i8)),
            Point2::new(Real::from(-7_i8), Real::from(-10_i8)),
            Point2::new(Real::from(9_i8), Real::from(9_i8)),
        ];
        let fixtures = [
            (vec![Real::one(); 4], r!(1 / 4), r!(3 / 4)),
            (
                vec![
                    Real::one(),
                    Real::from(2_i8),
                    Real::from(4_i8),
                    Real::from(8_i8),
                ],
                r!(1 / 7),
                r!(3 / 5),
            ),
        ];

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (weights, expected_first, expected_second) in &fixtures {
                let curve = RationalBezier2::try_new(controls.clone(), weights.clone()).unwrap();
                let RationalBezierIntersectionContacts2::Contacts(contacts) =
                    curve.self_intersection_contacts(&policy).unwrap()
                else {
                    panic!("isolated rational loop contact was not completely replayed");
                };
                assert_eq!(contacts.len(), 1);
                let contact = &contacts[0];
                assert!(matches!(
                    contact
                        .first_parameter()
                        .same_value(&BezierParameter2::Exact(expected_first.clone()), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                ));
                assert!(matches!(
                    contact
                        .second_parameter()
                        .same_value(&BezierParameter2::Exact(expected_second.clone()), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                ));
                assert!(contact.is_certified_transverse());
                assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Negative));
            }

            let algebraic = RationalBezier2::try_new(
                vec![
                    Point2::new(Real::from(3_i8), Real::zero()),
                    Point2::new(Real::from(-5_i8), Real::one()),
                    Point2::new(Real::from(-5_i8), Real::from(-6_i8)),
                    Point2::new(Real::from(3_i8), Real::from(3_i8)),
                ],
                vec![Real::one(); 4],
            )
            .unwrap();
            let RationalBezierIntersectionContacts2::Contacts(contacts) =
                algebraic.self_intersection_contacts(&policy).unwrap()
            else {
                panic!("algebraic-parameter loop contact was not completely replayed");
            };
            assert_eq!(contacts.len(), 1);
            assert!(matches!(
                contacts[0].first_parameter(),
                BezierParameter2::Algebraic(_)
            ));
            assert!(matches!(
                contacts[0].second_parameter(),
                BezierParameter2::Algebraic(_)
            ));
            assert_eq!(contacts[0].tangent_cross_sign(), Some(RealSign::Negative));
        }
    }

    /// Ensure an injectivity proof on the first eighth leaves both visits to the
    /// source crossing available.
    #[test]
    fn injectivity_scope_preserves_the_original_self_contact_after_subrange_queries() {
        let ratio = |n: i8, d: i8| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reverse_branch in [false, true] {
                for query_native_span in [false, true] {
                    // This loop crosses (0, 0) at t=1/4 and t=3/4. Its
                    // initial eighth is strictly monotone in x.
                    let source = RationalBezier2::try_new(
                        [(9_i8, 0_i8), (-7, 3), (-7, -10), (9, 9)]
                            .into_iter()
                            .map(|(x, y)| Point2::new(Real::from(x), Real::from(y)))
                            .collect(),
                        vec![Real::one(); 4],
                    )
                    .unwrap();
                    let Classification::Decided(branch) = source
                        .subcurve_between_exact_with_policy(&Real::zero(), &ratio(1, 8), &policy)
                        .unwrap()
                    else {
                        panic!("exact branch restriction");
                    };
                    let branch = if reverse_branch {
                        branch.reversed().unwrap()
                    } else {
                        branch
                    };
                    if query_native_span {
                        let curve = crate::Curve2::try_from(branch.clone()).unwrap();
                        let spans = curve.native_bezier_fragments_with_policy(&policy).unwrap();
                        assert!(
                            spans.value[0]
                                .has_certified_injective_axis_with_policy(&policy)
                                .unwrap()
                        );
                    } else {
                        assert!(matches!(
                            branch.point_incidence(branch.start(), &policy).unwrap(),
                            RationalBezierPointIncidence2::Parameters(_)
                        ));
                    }
                    assert_eq!(branch.data.x_axis_monotonicity.certified(), Some(&true));
                    assert!(
                        source
                            .data
                            .lineage
                            .root
                            .unit_image_is_injective
                            .get()
                            .is_none()
                    );
                    let RationalBezierIntersectionContacts2::Contacts(contacts) =
                        source.self_intersection_contacts(&policy).unwrap()
                    else {
                        panic!("an injective subrange erased the original loop's self-contact");
                    };
                    assert_eq!(contacts.len(), 1);
                    assert_eq!(
                        contacts[0]
                            .first_parameter()
                            .same_value(&BezierParameter2::Exact(ratio(1, 4)), &policy)
                            .unwrap(),
                        Classification::Decided(true)
                    );
                    assert_eq!(
                        contacts[0]
                            .second_parameter()
                            .same_value(&BezierParameter2::Exact(ratio(3, 4)), &policy)
                            .unwrap(),
                        Classification::Decided(true)
                    );
                    assert!(contacts[0].is_certified_transverse());
                }
            }
        }
    }

    /// Keep the entire inverse fiber of a collapsed chart even after querying
    /// injectivity on a restriction.
    #[test]
    fn injectivity_scope_preserves_every_parameter_of_a_collapsed_chart() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = RationalBezier2::try_new(
                vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
                vec![Real::one(); 2],
            )
            .unwrap();
            let half = r!(1 / 2);
            let Classification::Decided(point) = source
                .subcurve_between_exact_with_policy(&half, &half, &policy)
                .unwrap()
            else {
                panic!("exact collapsed chart");
            };
            for point in [point.clone(), point.reversed().unwrap()] {
                assert!(
                    matches!(
                        point.point_incidence(point.start(), &policy).unwrap(),
                        RationalBezierPointIncidence2::EntireCurve
                    ),
                    "a constant chart has an entire parameter fiber"
                );
            }
        }
    }

    /// The x coordinate (2t − 1)² turns once at t = 1/2. Deny the
    /// weighted row, either difference row, the product or its isolation
    /// copy. Only the last case can retain a complete derivative.
    #[test]
    fn derivative_rows_retry_after_each_refusal() {
        for (len, skip) in [(3, 0), (2, 0), (2, 1), (4, 0), (4, 1)] {
            let curve = RationalBezier2::try_new(
                [1, -1, 1].map(|x| Point2::from_values(x, 0)).to_vec(),
                vec![Real::one(); 3],
            )
            .unwrap();
            let cuts = || curve.axis_monotone_parameters(Axis2::X);
            let denied = crate::storage::with_refused_workspace(len, skip, cuts);
            assert!(
                matches!(denied, Err(ExactCurveError::Blocked(b))
                if b.reason()==UncertaintyReason::StorageUnavailable
                    && b.operation()==CurveOperation2::Classification
                    && b.family()==Some(CurveFamily2::RationalBezier)),
                "{len}/{skip}: {denied:?}"
            );
            assert_eq!(
                curve.data.x_derivative_numerator_bernstein.get().is_some(),
                (len, skip) == (4, 1)
            );
            assert!(curve.data.y_derivative_numerator_bernstein.get().is_none());
            let half = crate::CurveParameter2::from((Real::one() / Real::from(2)).unwrap());
            for _ in 0..2 {
                let retry = cuts().unwrap();
                assert_eq!(retry.len(), 1);
                assert_eq!(
                    crate::CurveParameter2::from(retry[0].clone())
                        .compare(&half)
                        .unwrap(),
                    Ordering::Equal
                );
            }
        }
    }

    /// Warm the denominator conversion first. A missing x derivative
    /// workspace must stop both policies before the y proof can succeed.
    #[test]
    fn derivative_rows_block_before_a_second_component() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let curve = mixed_weight_diagonal();
            curve.homogeneous_power_basis().unwrap();
            let query = || {
                curve
                    .derivative_is_certified_nonzero_at(&Real::zero(), &policy)
                    .unwrap()
            };
            assert_eq!(
                crate::storage::with_refused_workspace(6, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(curve.data.x_derivative_numerator_bernstein.get().is_none());
            assert!(curve.data.y_derivative_numerator_bernstein.get().is_none());
            assert_eq!(query(), Classification::Decided(true));
            // The mixed signs in the Bernstein form of W² require isolation.
            // Both consumers must refuse a copy even when x is already cached.
            crate::test_support::after_denial(|| {
                assert_eq!(
                    curve.axis_derivative_numerator_bernstein(Axis2::X),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(
                crate::storage::with_refused_workspace(6, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let monotone = || {
                curve
                    .axis_monotonicity_classified(Axis2::X, &policy)
                    .unwrap()
            };
            assert_eq!(
                crate::storage::with_refused_workspace(6, 0, monotone),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(curve.data.y_derivative_numerator_bernstein.get().is_none());
            assert_eq!(monotone(), Classification::Decided(true));
            assert_eq!(query(), Classification::Decided(true));
        }
    }

    /// The first coordinate (2t − 1)² reverses at one half, while
    /// the second is constant. Degree elevation must preserve both facts.
    /// A denied query cannot publish a cached success or poison a retry.
    #[test]
    fn monotone_cuts_retain_the_stationary_parameter() {
        let base = RationalBezier2::try_new(
            [1, -1, 1]
                .map(|x| Point2::new(Real::from(x), Real::zero()))
                .to_vec(),
            vec![Real::one(); 3],
        )
        .unwrap();
        for curve in [base.clone(), base.elevated_to_degree(5).unwrap()] {
            let denied = || {
                crate::test_support::after_denial(|| {
                    assert!(matches!(
                        curve.axis_monotone_parameters(Axis2::X),
                        Err(ExactCurveError::Blocked(b))
                            if b.reason() == UncertaintyReason::BudgetExhausted
                                && b.family() == Some(CurveFamily2::RationalBezier)
                                && b.operation() == CurveOperation2::Classification
                    ));
                })
            };
            denied();
            let cuts = curve.axis_monotone_parameters(Axis2::X).unwrap();
            denied();
            assert_eq!(cuts.len(), 1);
            let half = (Real::one() / Real::from(2)).unwrap();
            let cut = crate::CurveParameter2::from(cuts[0].clone());
            assert_eq!(cut.compare(&half.into()).unwrap(), Ordering::Equal);
            assert!(curve.axis_monotone_parameters(Axis2::Y).unwrap().is_empty());
        }
    }

    /// The derivative of 2t⁴ − 4t vanishes at the unique real root of
    /// 2t³ − 1. Keep the cubic selection between 3/4 and 4/5.
    #[test]
    fn monotone_cuts_keep_an_unrepresented_cubic_turn() {
        let curve = RationalBezier2::try_new(
            [0, -1, -2, -3, -2]
                .map(|x| Point2::new(Real::from(x), Real::zero()))
                .to_vec(),
            vec![Real::one(); 5],
        )
        .unwrap();
        let cuts = curve.axis_monotone_parameters(Axis2::X).unwrap();
        let [BezierParameter2::Algebraic(root)] = cuts.as_slice() else {
            panic!("expected one isolated cubic root")
        };
        assert!(root.represented_exact_point().unwrap().is_none());
        let cut = crate::CurveParameter2::from(cuts[0].clone());
        let lower = (Real::from(3) / Real::from(4)).unwrap();
        let upper = (Real::from(4) / Real::from(5)).unwrap();
        assert_eq!(cut.compare(&lower.into()).unwrap(), Ordering::Greater);
        assert_eq!(cut.compare(&upper.into()).unwrap(), Ordering::Less);
    }

    /// Prevent an approximate monotonicity decision from certifying injectivity on a
    /// strict clone.
    #[test]
    fn injectivity_scope_retains_the_policy_of_axis_monotonicity() {
        for axis in [Axis2::X, Axis2::Y] {
            let sine = Real::e().sin();
            let cosine = Real::e().cos();
            let unresolved_zero = &sine * &sine + &cosine * &cosine - Real::one();
            // Preserve the original identity as a newly certified proof case.
            assert_eq!(
                unresolved_zero.exact_rational_normal_form(),
                Some(hyperreal::Rational::zero())
            );
            // A separate angle-addition identity retains the terminal-policy control.
            let unresolved_zero = crate::test_support::terminally_unresolved_zero();
            let curve = RationalBezier2::try_new(
                [Real::zero(), unresolved_zero, Real::one()]
                    .into_iter()
                    .map(|value| match axis {
                        Axis2::X => Point2::new(value, Real::zero()),
                        Axis2::Y => Point2::new(Real::zero(), value),
                    })
                    .collect(),
                vec![Real::one(); 3],
            )
            .unwrap();
            assert!(matches!(
                curve.axis_is_monotone_with_policy(axis, &CurveContext::STRICT),
                Err(ExactCurveError::Blocked(_))
            ));
            let approximate = crate::policy::resolve_certified_operation(
                &CurveContext::APPROXIMATE_512,
                |attempt| curve.axis_is_monotone_with_policy(axis, attempt),
            )
            .unwrap();
            assert!(approximate.value);
            assert_eq!(
                approximate.certainty,
                crate::CurveCertainty::Approximate512Consumed
            );
            let clone = curve.clone();
            assert!(
                matches!(
                    clone.axis_is_monotone_with_policy(axis, &CurveContext::STRICT),
                    Err(ExactCurveError::Blocked(_))
                ),
                "a cached terminal result cannot certify a strict query"
            );
            let repeated = crate::policy::resolve_certified_operation(
                &CurveContext::APPROXIMATE_512,
                |attempt| clone.axis_is_monotone_with_policy(axis, attempt),
            )
            .unwrap();
            assert!(repeated.value);
            assert_eq!(
                repeated.certainty,
                crate::CurveCertainty::Approximate512Consumed
            );
        }
    }

    /// Bernstein controls of (3s², 3s(s² − 1)) for s = 4t − 2.
    /// The visits at s = ±1 meet at (3, 0) with tangents (±6, 6).
    fn crossing_cubic_controls() -> Vec<Point2> {
        vec![pt!(12, -18), pt!(-4, 26), pt!(-4, -26), pt!(12, 18)]
    }

    /// Compare every ordered visit with its independently specified chart
    /// coordinates. Check both cold discovery and reuse of prepared evidence.
    fn assert_cubic_crossings(
        first: &RationalBezier2,
        second: &RationalBezier2,
        orientation: CurveOverlapOrientation2,
        expected: &[(Real, Real)],
        policy: &CurveContext,
    ) {
        use crate::test_support::{assert_same_point, decided_ok};
        let pair = RationalBezierIntersectionContext::try_new(first, second, policy).unwrap();
        let at = |parameter: &BezierParameter2, value: &Real| {
            decided_ok(parameter.same_value(&BezierParameter2::Exact(value.clone()), policy))
        };
        for result in [
            Cow::Owned(first.intersection_contacts(second, policy).unwrap()),
            pair.try_contacts().unwrap(),
            pair.try_contacts().unwrap(),
        ] {
            assert_eq!(result.overlap().unwrap().orientation(), orientation);
            assert_eq!(result.isolated_contacts().len(), expected.len());
            for (t, u) in expected {
                let contact = result
                    .isolated_contacts()
                    .iter()
                    .find(|contact| at(contact.first_parameter(), t))
                    .unwrap();
                assert!(at(contact.second_parameter(), u));
                assert!(contact.is_certified_transverse());
                assert_same_point(contact.point(), &pt!(3, 0).into(), policy);
            }
        }
    }

    /// Rebuild the middle three quarters with Bernstein scales 2^i.
    /// The retained local parameter u becomes u/(2 − u), so the opposite
    /// visits use 5/7 and 1/11. Reverse and swap the operands separately.
    #[test]
    fn independent_projective_subarc_keeps_crossings() {
        use CurveOverlapOrientation2::{Reversed, Same};
        let first =
            RationalBezier2::try_new(crossing_cubic_controls(), vec![Real::one(); 4]).unwrap();
        let second = RationalBezier2::try_new(
            vec![
                Point2::new(r!(27 / 4), -r!(45 / 8)),
                Point2::new(-r!(9 / 4), r!(93 / 8)),
                Point2::new(-r!(9 / 4), -r!(93 / 8)),
                Point2::new(r!(27 / 4), r!(45 / 8)),
            ],
            vec![r!(1), r!(2), r!(4), r!(8)],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let visits = [(r!(1 / 4), r!(5 / 7)), (r!(3 / 4), r!(1 / 11))];
            assert_cubic_crossings(&first, &second, Same, &visits, &policy);
            assert_cubic_crossings(
                &first,
                &second.reversed().unwrap(),
                Reversed,
                &visits.clone().map(|(t, u)| (t, Real::one() - u)),
                &policy,
            );
            assert_cubic_crossings(&second, &first, Same, &visits.map(|(t, u)| (u, t)), &policy);
        }
    }

    /// A complete overlap leaves both ordered crossings outside its
    /// correspondence. Complement and rescale the second chart separately
    /// and together to check each supported full-chart parameter map.
    #[test]
    fn complete_cubic_overlap_keeps_ordered_crossings() {
        use CurveOverlapOrientation2::{Reversed, Same};
        let first =
            RationalBezier2::try_new(crossing_cubic_controls(), vec![Real::one(); 4]).unwrap();
        let projective =
            RationalBezier2::try_new(crossing_cubic_controls(), vec![r!(1), r!(2), r!(4), r!(8)])
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (second, orientation, left, right) in [
                (&first, Same, r!(3 / 4), r!(1 / 4)),
                (&first.reversed().unwrap(), Reversed, r!(1 / 4), r!(3 / 4)),
                (&projective, Same, r!(3 / 5), r!(1 / 7)),
                (
                    &projective.reversed().unwrap(),
                    Reversed,
                    r!(2 / 5),
                    r!(6 / 7),
                ),
            ] {
                assert_cubic_crossings(
                    &first,
                    second,
                    orientation,
                    &[(r!(1 / 4), left), (r!(3 / 4), right)],
                    &policy,
                );
            }
        }
    }

    /// Restrict the crossing cubic to [1/2, 1] and scale consecutive
    /// weights by 1/3. The first-to-second parameter map (6t−3)/(4t−1)
    /// has a pole at t = 1/4 outside that interval. The original cubic
    /// remains finite there and crosses the other branch at u = 3/4.
    #[test]
    fn overlap_map_pole_does_not_exclude_a_finite_crossing() {
        let first =
            RationalBezier2::try_new(crossing_cubic_controls(), vec![Real::one(); 4]).unwrap();
        let second = RationalBezier2::try_new(
            vec![pt!(0, 0), pt!(0, -2), pt!(4, -4), pt!(12, 18)],
            vec![r!(27), r!(9), r!(3), r!(1)],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_cubic_crossings(
                &first,
                &second,
                CurveOverlapOrientation2::Same,
                &[(r!(1 / 4), r!(3 / 4))],
                &policy,
            );
        }
    }

    /// Replay distinct visits across retained ranges, distinguishing transverse pairs
    /// from shared ends and overlapping spans.
    #[test]
    fn retained_noninjective_subranges_replay_cross_branch_contacts() {
        let controls = vec![
            Point2::new(Real::from(9_i8), Real::zero()),
            Point2::new(Real::from(-7_i8), Real::from(3_i8)),
            Point2::new(Real::from(-7_i8), Real::from(-10_i8)),
            Point2::new(Real::from(9_i8), Real::from(9_i8)),
        ];
        let ratio = |numerator: i8, denominator: i8| {
            (Real::from(numerator) / Real::from(denominator)).unwrap()
        };

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for weights in [
                vec![Real::one(); 4],
                vec![
                    Real::one(),
                    Real::from(2_i8),
                    Real::from(4_i8),
                    Real::from(8_i8),
                ],
            ] {
                let curve = RationalBezier2::try_new(controls.clone(), weights).unwrap();
                let Classification::Decided((left, _)) = curve
                    .split_at_exact_with_policy(&ratio(49, 100), &policy)
                    .unwrap()
                else {
                    panic!("retained lower split was not decided");
                };
                let Classification::Decided((_, right)) = curve
                    .split_at_exact_with_policy(&ratio(51, 100), &policy)
                    .unwrap()
                else {
                    panic!("retained upper split was not decided");
                };
                let RationalBezierIntersectionContacts2::Contacts(contacts) =
                    left.intersection_contacts(&right, &policy).unwrap()
                else {
                    panic!("disjoint retained branches did not replay isolated contacts");
                };
                assert_eq!(contacts.len(), 1);
                assert!(contacts[0].is_certified_transverse());
            }

            let curve = RationalBezier2::try_new(controls.clone(), vec![Real::one(); 4]).unwrap();
            let Classification::Decided((left, right)) = curve
                .split_at_exact_with_policy(&ratio(1, 2), &policy)
                .unwrap()
            else {
                panic!("retained midpoint split was not decided");
            };
            let RationalBezierIntersectionContacts2::Contacts(contacts) =
                left.intersection_contacts(&right, &policy).unwrap()
            else {
                panic!("touching retained branches did not replay all point contacts");
            };
            assert_eq!(contacts.len(), 2, "crossing plus shared split endpoint");

            let Classification::Decided(middle) = curve
                .subcurve_between_exact_with_policy(&ratio(1, 10), &ratio(9, 10), &policy)
                .unwrap()
            else {
                panic!("retained middle subrange was not decided");
            };
            let RationalBezierIntersectionContacts2::ContactsAndOverlap { contacts, overlap } =
                curve.intersection_contacts(&middle, &policy).unwrap()
            else {
                panic!("overlapping retained branches lost their isolated contacts");
            };
            assert_eq!(contacts.len(), 2);
            assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Same);
        }
    }

    /// Distinguish a simple quadratic from a retraced image that cannot be described
    /// by isolated self-contacts.
    #[test]
    fn self_contact_authority_distinguishes_injective_and_retraced_quadratics() {
        let injective = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::one()),
                Point2::new(Real::from(2_i8), Real::zero()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        let retraced = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
                Point2::new(Real::zero(), Real::zero()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert!(matches!(
                injective.self_intersection_contacts(&policy).unwrap(),
                RationalBezierIntersectionContacts2::NoIntersection
            ));
            assert!(matches!(
                retraced.self_intersection_contacts(&policy).unwrap(),
                RationalBezierIntersectionContacts2::DegenerateResultant
            ));
        }
    }

    /// Recover the linear parameter of an elevated horizontal line and exercise the
    /// general path under a symbolic scale.
    #[test]
    fn exact_degree_elevated_line_recovers_linear_parameter_transport() {
        let third = r!(1 / 3);
        let half = r!(1 / 2);
        let elevated = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), half.clone()),
                Point2::new(third.clone(), half.clone()),
                Point2::new(&third + &third, half.clone()),
                Point2::new(Real::one(), half),
            ],
            vec![Real::one(); 4],
        )
        .unwrap();
        let policy = CurveContext::STRICT;
        let reduced = elevated
            .exact_linear_homogeneous_representative(&policy)
            .unwrap()
            .expect("exact inverse elevation recovers the linear carrier");

        assert_eq!(reduced.degree(), 1);
        assert_eq!(reduced.start(), elevated.start());
        assert_eq!(reduced.end(), elevated.end());

        let Classification::Decided(symbolic_weights) =
            RationalBezier2::from_homogeneous_controls_with_policy(
                elevated
                    .homogeneous_controls()
                    .iter()
                    .map(|control| control.scaled(&Real::pi()))
                    .collect(),
                &policy,
            )
            .unwrap()
        else {
            panic!("a positive projective gauge preserves finite endpoints");
        };
        assert!(
            symbolic_weights
                .exact_linear_homogeneous_representative(&policy)
                .unwrap()
                .is_none(),
            "nonrational Real carriers retain the certified general path"
        );
    }

    /// Recover the authored cubic controls and weights from degree twelve and compare
    /// evaluations including an interior point.
    #[test]
    fn exact_high_degree_rational_elevation_recovers_its_minimal_parameter_frame() {
        let source = RationalBezier2::try_new(
            vec![
                Point2::from_values(-2, 1),
                Point2::from_values(-1, -3),
                Point2::from_values(2, 4),
                Point2::from_values(5, -1),
            ],
            vec![
                Real::one(),
                Real::from(2_i8),
                Real::from(3_i8),
                Real::from(5_i8),
            ],
        )
        .unwrap();
        let elevated = source.elevated_to_degree(12).unwrap();
        let Classification::Decided(authored) =
            RationalBezier2::from_homogeneous_controls_with_policy(
                elevated.homogeneous_controls().to_vec(),
                &CurveContext::STRICT,
            )
            .unwrap()
        else {
            panic!("the elevated homogeneous curve has finite endpoints");
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(Some(reduced)) = authored
                .retained_minimal_degree_representative(&policy)
                .unwrap()
            else {
                panic!("the exact rational elevation must reduce under {policy:?}");
            };
            assert_eq!(reduced.degree(), 3);
            assert_eq!(
                reduced.homogeneous_controls(),
                source.homogeneous_controls()
            );
            assert!(reduced.weights().eq(source.weights()));
            for parameter in [Real::zero(), r!(1 / 3), Real::one()] {
                assert_eq!(
                    reduced
                        .point_at_with_policy(&parameter, &CurveContext::STRICT)
                        .unwrap(),
                    authored
                        .point_at_with_policy(&parameter, &CurveContext::STRICT)
                        .unwrap(),
                );
            }
        }
    }

    /// Preserve controls at infinity, zero homogeneous triples and the authored pole
    /// through inverse elevation, scaling and reversal.
    #[test]
    fn minimal_degree_reduction_preserves_infinite_controls_and_authored_poles() {
        let half = r!(1 / 2);
        let controls = [
            // A finite semicircle with an infinite middle control.
            vec![
                HomogeneousControl2::new(Real::one(), Real::zero(), Real::one()),
                HomogeneousControl2::new(Real::zero(), Real::one(), Real::zero()),
                HomogeneousControl2::new(-Real::one(), Real::zero(), Real::one()),
            ],
            // A zero coefficient also has no affine control point.
            vec![
                HomogeneousControl2::new(Real::zero(), Real::zero(), Real::one()),
                HomogeneousControl2::new(Real::zero(), Real::zero(), Real::zero()),
                HomogeneousControl2::new(Real::one(), Real::one(), Real::one()),
            ],
            // (X,Y,W)=(t(2t-1),2t-1,2t-1). Inverse elevation must
            // preserve the authored pole at 1/2, including its common factor.
            vec![
                HomogeneousControl2::new(Real::zero(), -Real::one(), -Real::one()),
                HomogeneousControl2::new(-half.clone(), Real::zero(), Real::zero()),
                HomogeneousControl2::new(Real::one(), Real::one(), Real::one()),
            ],
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (case, controls) in controls.iter().enumerate() {
                for gauge in [Real::one(), -Real::from(2_i8).sqrt().unwrap(), Real::pi()] {
                    let Classification::Decided(source) =
                        RationalBezier2::from_homogeneous_controls_with_policy(
                            controls
                                .iter()
                                .map(|control| control.scaled(&gauge))
                                .collect(),
                            &policy,
                        )
                        .unwrap()
                    else {
                        panic!("the projective source has finite endpoints")
                    };
                    if case == 2 {
                        assert!(source.point_at_with_policy(&half, &policy).is_err());
                    }
                    let elevated = source.elevated_to_degree(12).unwrap();
                    let Classification::Decided(authored) =
                        RationalBezier2::from_homogeneous_controls_with_policy(
                            elevated.homogeneous_controls().to_vec(),
                            &policy,
                        )
                        .unwrap()
                    else {
                        panic!("elevation preserves the finite endpoints")
                    };
                    for reversed in [false, true] {
                        let (candidate, expected) = if reversed {
                            (authored.reversed().unwrap(), source.reversed().unwrap())
                        } else {
                            (authored.clone(), source.clone())
                        };
                        let Classification::Decided(Some(reduced)) = candidate
                            .retained_minimal_degree_representative(&policy)
                            .unwrap()
                        else {
                            panic!(
                                "an exact homogeneous reduction must not require affine controls"
                            )
                        };
                        assert_eq!(reduced.degree(), 2);
                        assert_eq!(
                            reduced.homogeneous_controls(),
                            expected.homogeneous_controls()
                        );
                        assert!(reduced.affine_control_points().unwrap().is_none());
                        assert!(Shared::ptr_eq(
                            &reduced.data.lineage.root,
                            &candidate.data.lineage.root
                        ));
                        assert_eq!(
                            reduced.source_parameter_range(),
                            candidate.source_parameter_range()
                        );
                        for parameter in [Real::zero(), half.clone(), Real::one()] {
                            assert_eq!(
                                reduced.point_at_with_policy(&parameter, &policy),
                                expected.point_at_with_policy(&parameter, &policy),
                            );
                        }
                        assert!(matches!(
                            reduced
                                .retained_minimal_degree_representative(&policy)
                                .unwrap(),
                            Classification::Decided(None)
                        ));
                    }
                }
            }
        }
    }

    #[test]
    /// Scale successive weights by two and check forward, reversed and inverse cubic
    /// transport at t = 1/3.
    fn endpoint_projective_cubic_correspondence_maps_both_orientations() {
        let controls = vec![
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(Real::from(7_i8), Real::from(-5_i8)),
            Point2::new(Real::from(8_i8), Real::from(-4_i8)),
            Point2::new(Real::from(3_i8), Real::from(3_i8)),
        ];
        let first = RationalBezier2::try_new(controls.clone(), vec![Real::one(); 4]).unwrap();
        let same = RationalBezier2::try_new(
            controls.clone(),
            vec![
                Real::one(),
                Real::from(2_i8),
                Real::from(4_i8),
                Real::from(8_i8),
            ],
        )
        .unwrap();
        let reversed = RationalBezier2::try_new(
            controls.into_iter().rev().collect(),
            vec![
                Real::from(8_i8),
                Real::from(4_i8),
                Real::from(2_i8),
                Real::one(),
            ],
        )
        .unwrap();
        let unit = BezierParameterRange2::from_exact(Real::zero(), Real::one());
        let first_parameter = BezierParameter2::Exact(r!(1 / 3));
        let same_expected = r!(1 / 5);
        let reversed_expected = r!(4 / 5);

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (second, expected) in [(&same, &same_expected), (&reversed, &reversed_expected)] {
                assert!(matches!(
                    first.image_overlap(second, &policy),
                    Classification::Decided(RationalBezierSharedComponentReplay::Overlap(_))
                ));
                let correspondence =
                    crate::test_support::decided(OverlapMap::new(&first, second, &policy));
                let Classification::Decided(Some(mapped)) = correspondence
                    .map_first_to_second(&first_parameter, &unit, &unit, &policy)
                    .unwrap()
                else {
                    panic!("projective correspondence did not map the first parameter");
                };
                assert_eq!(mapped.scalar(), Some(expected));
                let Classification::Decided(Some(round_trip)) = correspondence
                    .map_second_to_first(&mapped, &unit, &unit, &policy)
                    .unwrap()
                else {
                    panic!("projective correspondence did not map the second parameter");
                };
                assert_eq!(round_trip, first_parameter);
            }
        }
    }

    #[test]
    /// Translate the two restricted parameter ranges together, checking paired endpoints
    /// and inverse images under both orientations.
    fn range_projective_correspondence_maps_and_inverts_oriented_ranges() {
        for shift in [Real::from(-2), Real::zero(), Real::from(2)] {
            let first_range =
                BezierParameterRange2::from_exact(&shift + r!(1 / 4), &shift + r!(3 / 4));
            let second_low = &shift + r!(1 / 5);
            let second_high = &shift + r!(4 / 5);
            let scale = Real::from(2_i8);

            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for (reversed, second_range) in [
                    (
                        false,
                        BezierParameterRange2::from_exact(second_low.clone(), second_high.clone()),
                    ),
                    (
                        true,
                        BezierParameterRange2::from_exact(second_high.clone(), second_low.clone()),
                    ),
                ] {
                    for (first, expected_second) in [
                        (first_range.start(), second_range.start()),
                        (first_range.end(), second_range.end()),
                    ] {
                        let Classification::Decided(Some(mapped)) =
                            range_projective_parameter_image(
                                first,
                                &first_range,
                                &second_range,
                                &scale,
                                reversed,
                                true,
                                &policy,
                            )
                            .unwrap()
                        else {
                            panic!("range projective map did not map an endpoint");
                        };
                        assert_eq!(mapped, expected_second.clone());
                        let Classification::Decided(Some(round_trip)) =
                            range_projective_parameter_image(
                                &mapped,
                                &first_range,
                                &second_range,
                                &scale,
                                reversed,
                                false,
                                &policy,
                            )
                            .unwrap()
                        else {
                            panic!("range projective inverse did not map an endpoint");
                        };
                        assert_eq!(round_trip, first.clone());
                    }
                }
            }
        }
    }

    /// Require the strict implicit route to decide the demo conic and cubic pair
    /// without leaving unresolved candidates.
    #[test]
    fn shared_demo_conic_cubic_contacts_are_complete() {
        let conic = RationalBezier2::try_new(
            vec![
                Point2::new(exact_f64(14.600491094738247), exact_f64(-20.78282692939043)),
                Point2::new(exact_f64(18.91), exact_f64(6.2)),
                Point2::new(exact_f64(20.150000000000002), exact_f64(6.820000000000001)),
            ],
            vec![Real::one(), exact_f64(0.36), Real::one()],
        )
        .unwrap();
        let cubic = RationalBezier2::try_new(
            vec![
                Point2::new(exact_f64(-24.8), exact_f64(-18.6)),
                Point2::new(exact_f64(-12.4), exact_f64(-20.77)),
                Point2::new(exact_f64(12.4), exact_f64(-20.77)),
                Point2::new(exact_f64(24.8), exact_f64(-18.6)),
            ],
            vec![Real::one(); 4],
        )
        .unwrap();
        let policy = CurveContext::STRICT;

        let contacts = conic
            .implicit_conic_intersection_contacts(&cubic, &policy)
            .unwrap();
        assert!(
            matches!(
                contacts,
                Some(Classification::Decided(
                    RationalBezierIntersectionContacts2::Contacts(_)
                        | RationalBezierIntersectionContacts2::NoIntersection
                ))
            ),
            "{contacts:#?}"
        );
    }

    /// Recover all three contacts of the demo cubics using their exact binary input
    /// values.
    #[test]
    fn shared_demo_cubic_pair_contacts_are_complete() {
        let first = RationalBezier2::try_new(
            vec![
                Point2::new(exact_f64(4.03), exact_f64(-4.03)),
                Point2::new(exact_f64(7.184295191466809), exact_f64(-46.13835323035717)),
                Point2::new(exact_f64(10.85), exact_f64(5.89)),
                Point2::new(exact_f64(14.600491094738247), exact_f64(-20.78282692939043)),
            ],
            vec![Real::one(); 4],
        )
        .unwrap();
        let second = RationalBezier2::try_new(
            vec![
                Point2::new(exact_f64(-24.8), exact_f64(-18.6)),
                Point2::new(exact_f64(-12.4), exact_f64(-20.77)),
                Point2::new(exact_f64(12.4), exact_f64(-20.77)),
                Point2::new(exact_f64(24.8), exact_f64(-18.6)),
            ],
            vec![Real::one(); 4],
        )
        .unwrap();
        let policy = CurveContext::STRICT;
        let contacts = first.intersection_contacts(&second, &policy).unwrap();
        let RationalBezierIntersectionContacts2::Contacts(contacts) = contacts else {
            panic!("shared cubic pair should produce complete contacts");
        };
        assert_eq!(contacts.len(), 3);
    }

    /// Require one transverse intersection at parameters `1/2` and `17/21` on the
    /// conic and quadratic line.
    #[test]
    fn implicit_conic_route_replays_quadratic_line_contact() {
        let conic = RationalBezier2::try_new(
            vec![
                Point2::new(11.into(), 7.into()),
                Point2::new(20.into(), 4.into()),
                Point2::new(29.into(), 7.into()),
            ],
            vec![Real::one(), r!(1 / 2), Real::one()],
        )
        .unwrap();
        let line = RationalBezier2::try_new(
            vec![
                Point2::new(20.into(), (-11).into()),
                Point2::new(20.into(), r!(-1 / 2)),
                Point2::new(20.into(), 10.into()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        let policy = CurveContext::STRICT;

        let contacts = conic.intersection_contacts(&line, &policy).unwrap();
        let RationalBezierIntersectionContacts2::Contacts(ref contacts) = contacts else {
            panic!("quadratic line should meet the rational conic: {contacts:#?}");
        };
        assert_eq!(contacts.len(), 1);
        assert!(contacts[0].is_certified_transverse());
        assert_eq!(contacts[0].first_parameter().scalar(), Some(&r!(1 / 2)));
        assert_eq!(contacts[0].second_parameter().scalar(), Some(&r!(17 / 21)));
    }

    /// Retain the single algebraic contact with the vertical line at x = 25 when
    /// reducing its quadratic image.
    #[test]
    fn exact_line_image_route_replays_algebraic_conic_contact() {
        let half = r!(1 / 2);
        let conic = RationalBezier2::try_new(
            vec![
                Point2::new(17.into(), 7.into()),
                Point2::new(Real::from(51_i8) * &half, 4.into()),
                Point2::new(34.into(), 7.into()),
            ],
            vec![Real::one(), half, Real::one()],
        )
        .unwrap();
        let line = RationalBezier2::try_new(
            vec![
                Point2::new(25.into(), (-11).into()),
                Point2::new(25.into(), r!(-1 / 2)),
                Point2::new(25.into(), 10.into()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        let policy = CurveContext::STRICT;

        let contacts = conic.intersection_contacts(&line, &policy).unwrap();
        let RationalBezierIntersectionContacts2::Contacts(ref contacts) = contacts else {
            panic!("algebraic line/conic contact was lost: {contacts:#?}");
        };
        assert_eq!(contacts.len(), 1);
    }

    /// Check that clones share the horizontal coefficients and leave the
    /// vertical cache untouched.
    #[test]
    fn clones_share_retained_axis_derivative_numerators() {
        let curve = RationalBezier2::try_new(
            vec![
                Point2::new(0.into(), 0.into()),
                Point2::new(1.into(), 2.into()),
                Point2::new(0.into(), 1.into()),
                Point2::new(1.into(), 0.into()),
            ],
            vec![1.into(); 4],
        )
        .unwrap();
        let clone = curve.clone();

        assert!(curve.data.x_derivative_numerator_bernstein.get().is_none());
        assert!(curve.data.x_axis_monotonicity.is_empty());
        assert!(matches!(
            clone.axis_is_monotone_with_policy(Axis2::X, &CurveContext::STRICT),
            Ok(true)
        ));
        assert!(curve.data.x_derivative_numerator_bernstein.get().is_some());
        assert!(clone.data.x_derivative_numerator_bernstein.get().is_some());
        assert_eq!(curve.data.x_axis_monotonicity.certified(), Some(&true));
        assert_eq!(clone.data.x_axis_monotonicity.certified(), Some(&true));
        assert!(curve.data.y_derivative_numerator_bernstein.get().is_none());
        assert!(curve.data.y_axis_monotonicity.is_empty());
    }

    /// Check exact factorial scaling beyond machine integers and the zero
    /// derivatives above the polynomial degree.
    #[test]
    fn endpoint_derivatives_preserve_large_factorials_and_zero_tails() {
        let short = vec![Real::from(7), Real::from(3)];
        let derivatives = evaluate_power_polynomial_endpoint_derivatives(&short, false, 128)
            .expect("zero derivatives do not require growing factorials");
        assert_eq!(&derivatives[..2], &short);
        assert!(derivatives[2..].iter().all(|value| value == &Real::zero()));

        let cubic = vec![Real::from(1), Real::from(2), Real::from(3), Real::from(4)];
        for max_order in 0..=8 {
            let derivatives =
                evaluate_power_polynomial_endpoint_derivatives(&cubic, false, max_order).unwrap();
            let expected = [1, 2, 6, 24]
                .into_iter()
                .chain(std::iter::repeat(0))
                .take(max_order + 1)
                .map(Real::from)
                .collect::<Vec<_>>();
            assert_eq!(derivatives, expected);
        }

        let mut monomial = vec![Real::zero(); 25];
        monomial[24] = Real::pi();
        for at_end in [false, true] {
            let derivatives = evaluate_power_polynomial_endpoint_derivatives(&monomial, at_end, 80)
                .expect("24! is an exact integer even though it exceeds u64");
            let mut falling_factorial = Real::one();
            for (order, derivative) in derivatives.iter().enumerate() {
                if (1..=24).contains(&order) {
                    falling_factorial *= Real::from((25 - order) as u64);
                }
                let expected = if order <= 24 && (at_end || order == 24) {
                    &falling_factorial * Real::pi()
                } else {
                    Real::zero()
                };
                assert_eq!(derivative, &expected, "endpoint {at_end}, order {order}");
            }
        }
        assert!(
            evaluate_power_polynomial_endpoint_derivatives(&short, false, usize::MAX).is_none()
        );
    }

    /// Compare the endpoint shortcut with simultaneous Horner derivatives.
    #[test]
    fn endpoint_derivative_specialization_matches_general_horner_recurrence() {
        let curve = RationalBezier2::try_new(
            vec![
                Point2::new(0.into(), 1.into()),
                Point2::new(2.into(), 4.into()),
                Point2::new(5.into(), (-1).into()),
                Point2::new(7.into(), 3.into()),
            ],
            vec![2.into(), 3.into(), 5.into(), 7.into()],
        )
        .unwrap();
        let policy = CurveContext::STRICT;

        for (at_end, parameter) in [(false, Real::zero()), (true, Real::one())] {
            assert_eq!(
                curve.endpoint_derivatives(at_end, 3, &policy),
                curve.affine_derivative_values_at(&parameter, 3, &policy)
            );
        }
    }

    /// Check that the primary dual-coordinate map is the identity at both endpoints
    /// and one third for unequal weights.
    #[test]
    fn conic_dual_coordinate_sum_maps_endpoints_without_a_pole() {
        let curve = RationalBezier2::try_new(
            vec![
                Point2::new(0.into(), 0.into()),
                Point2::new(1.into(), 2.into()),
                Point2::new(3.into(), 0.into()),
            ],
            vec![2.into(), 3.into(), 5.into()],
        )
        .unwrap();
        let policy = CurveContext::STRICT;
        let Classification::Decided(parameter_map) =
            conic_parameter_map(&curve, &curve, &policy).unwrap()
        else {
            panic!("nonsingular rational quadratic did not produce a parameter map");
        };
        let (numerator, denominator) = &parameter_map.primary;
        let third = r!(1 / 3);

        for parameter in [Real::zero(), third, Real::one()] {
            let image = (Real::eval_poly(numerator, &parameter)
                / Real::eval_poly(denominator, &parameter))
            .unwrap();
            assert_eq!(image, parameter);
        }
    }

    /// Map the positive root of `t² = 1/2` by identity while leaving the fallback
    /// image polynomial unconstructed.
    #[test]
    fn conic_parameter_primary_map_defers_fallback_image_polynomial() {
        let policy = CurveContext::STRICT;
        let half = r!(1 / 2);
        let Classification::Decided(polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-half, Real::zero(), Real::one()],
                &policy,
            )
            .unwrap()
        else {
            panic!("quadratic source polynomial was not certified");
        };
        let Classification::Decided(interval) =
            crate::BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                .unwrap()
        else {
            panic!("unit interval was not certified");
        };
        let Classification::Decided(parameter) =
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                polynomial.clone(),
                interval,
                &policy,
            )
            .unwrap()
        else {
            panic!("positive quadratic root was not isolated");
        };
        let Classification::Decided(candidate) = conic_parameter_candidate(
            polynomial.coefficients(),
            (&[Real::zero(), Real::one()], &[Real::one()]),
            &policy,
        )
        .unwrap() else {
            panic!("identity conic parameter map was not constructed");
        };

        assert!(candidate.cache.image_polynomial.get().is_none());
        assert!(matches!(
            conic_parameter_from_candidates(
                std::slice::from_ref(&candidate),
                &BezierParameter2::Algebraic(parameter),
                &policy,
            )
            .unwrap(),
            Classification::Decided(Some(_))
        ));
        assert!(
            candidate.cache.image_polynomial.get().is_none(),
            "the primary exact map must not construct its unused fallback polynomial"
        );
    }

    /// Shift the cubic source to the unit interval and its selected image into
    /// (0, 1/2). A pole of the reduced denominator at t=1/4 separates the
    /// endpoint images. The other conjugate would lie above one.
    #[test]
    fn conic_parameter_map_keeps_the_unit_branch_across_a_reduced_pole() {
        use crate::tests::decided;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![r!(6), r!(-17), r!(3), r!(1)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = decided(
                BezierParameterInterval::try_new_with_policy(r!(0), r!(1), &policy).unwrap(),
            );
            let source = BezierParameter2::Algebraic(decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
            ));
            // With x=t+1 the quotient is 3/2 + (x²−2x−2)/x³.
            let coefficients = (
                vec![r!(-3 / 2), r!(9 / 2), r!(11 / 2), r!(3 / 2)],
                vec![r!(1), r!(3), r!(3), r!(1)],
            );
            let root = parameter_root_representation(&source, &policy).unwrap();
            let candidate = decided(
                conic_parameter_candidate(
                    &root.polynomial_coefficients,
                    (&coefficients.0, &coefficients.1),
                    &policy,
                )
                .unwrap(),
            );
            for result in [
                rational_image_parameter(&root, &candidate, &policy),
                rational_parameter_image_unbounded(
                    &source,
                    &coefficients.0,
                    &coefficients.1,
                    &policy,
                ),
            ] {
                let image =
                    decided(result.unwrap()).expect("the shifted image lies in the unit interval");
                for (bound, expected) in [(r!(0), Ordering::Greater), (r!(1 / 2), Ordering::Less)] {
                    assert_eq!(
                        decided(
                            image
                                .cmp_by_refinement_with_policy(
                                    &BezierParameter2::Exact(bound),
                                    &policy,
                                )
                                .unwrap()
                        ),
                        expected
                    );
                }
            }
        }
    }

    /// At the positive root of t²−1/2, the quadratic map √2 t² lies
    /// inside the unit interval. Its nonlinear rational-storage backend
    /// must report the coefficient limitation on bounded and unbounded calls
    /// after a pre-exhausted attempt leaves the same candidate available for retry.
    #[test]
    fn nonlinear_parameter_image_preserves_unsupported_scalar_reason() {
        use crate::tests::decided;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![r!(-1 / 2), Real::zero(), Real::one()],
                    &policy,
                )
                .unwrap(),
            );
            let interval = decided(
                BezierParameterInterval::try_new_with_policy(r!(1 / 2), r!(3 / 4), &policy)
                    .unwrap(),
            );
            let source = BezierParameter2::Algebraic(decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
            ));
            let root = parameter_root_representation(&source, &policy).unwrap();
            let coefficients = (
                vec![Real::zero(), Real::zero(), Real::from(2).sqrt().unwrap()],
                vec![Real::one()],
            );
            let candidate = decided(
                conic_parameter_candidate(
                    &root.polynomial_coefficients,
                    (&coefficients.0, &coefficients.1),
                    &policy,
                )
                .unwrap(),
            );
            let images = || {
                [
                    rational_image_parameter(&root, &candidate, &policy),
                    rational_parameter_image_unbounded(
                        &source,
                        &coefficients.0,
                        &coefficients.1,
                        &policy,
                    ),
                ]
            };
            // Refusing the selected quadratic equation must preempt
            // the ordinary unsupported-scalar outcome on the unbounded map.
            let stopped = crate::storage::refuse_workspace_for::<Real, _>(3, || {
                rational_parameter_image_unbounded(
                    &source,
                    &coefficients.0,
                    &coefficients.1,
                    &policy,
                )
            });
            assert_eq!(
                stopped.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            // The operation-scoped map must propagate strict storage failure even
            // when a preview pass could return a different blocker on retry.
            let scoped = RationalParameterImageMap2::new(&coefficients.0, &coefficients.1, &policy);
            let refused = crate::storage::refuse_workspace_for::<Real, _>(3, || {
                scoped.image_unbounded(&source)
            });
            assert_eq!(
                refused.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                scoped.image_unbounded(&source).unwrap(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
            let denied = hypersolve::work_budget::with_budget(
                hypersolve::work_budget::WorkBudget::ZERO,
                || {
                    use hypersolve::work_budget::{WorkKind, consume};
                    assert!(consume(WorkKind::AlgebraicPromotion, 1).is_err());
                    for result in images() {
                        assert!(
                            matches!(
                                result,
                                Ok(Classification::Uncertain(
                                    UncertaintyReason::BudgetExhausted
                                ))
                            ),
                            "{result:?}"
                        );
                    }
                },
            );
            assert_eq!(
                denied.result.unwrap_err().kind(),
                hypersolve::work_budget::WorkKind::AlgebraicPromotion
            );
            for result in images() {
                assert!(
                    matches!(
                        result,
                        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                    ),
                    "{result:?}"
                );
            }
        }
    }

    /// Failure to isolate the image of the positive root of 2t²−1 must
    /// leave the complete root inventory available for a fresh attempt.
    /// Cancellation has the same boundary. A later refusal of the refinement
    /// list can retain the complete roots without publishing a selection.
    #[test]
    fn chart_storage_retries_on_the_same_candidate() {
        use crate::test_support::{decided_ok, sqrt_half_parameter};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let root = sqrt_half_parameter();
            let polynomial = root.polynomial().clone();
            let candidate = decided_ok(conic_parameter_candidate(
                polynomial.coefficients(),
                (&[Real::zero(), Real::one()], &[Real::one()]),
                &policy,
            ));
            assert!(candidate.cache.quotient_matrices.set(None).is_ok());
            assert!(candidate.cache.image_polynomial.set(polynomial).is_ok());
            let source = BezierParameter2::Algebraic(root);
            let run = || real_coefficient_rational_image_parameter(&source, &candidate, &policy);
            assert_eq!(
                crate::storage::refuse_workspace_for::<Real, _>(3, run).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(candidate.cache.image_parameters.get().is_none());
            let token = crate::CancellationToken::new();
            let cancelled = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        crate::storage::interrupt_workspace_for::<Real, _>(
                            3,
                            0,
                            Some(token.clone()),
                            run
                        )
                        .unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(
                cancelled.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert!(candidate.cache.image_parameters.get().is_none());
            assert_eq!(
                crate::storage::refuse_workspace_for::<BezierParameterRefinement2<'_>, _>(1, run)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(candidate.cache.image_parameters.get().unwrap().len(), 1);
            for _ in 0..2 {
                let image = decided_ok(run()).unwrap();
                assert!(decided_ok(image.same_value(&source, &policy)));
            }
        }
    }

    /// The chart 2t sends both roots of 2t²−1 outside the unit interval.
    /// The positive root of 8t²−1 maps inside it. A prepared chart must
    /// not transfer a certified empty inventory to that different equation.
    #[test]
    fn chart_storage_keeps_distinct_source_equations_separate() {
        use crate::test_support::{decided_ok, sqrt_half_parameter, strict_parameter};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let first = sqrt_half_parameter();
            let candidate = decided_ok(conic_parameter_candidate(
                first.polynomial().coefficients(),
                (&[Real::zero(), r!(2)], &[Real::one()]),
                &policy,
            ));
            assert!(candidate.cache.quotient_matrices.set(None).is_ok());
            let outside = BezierParameter2::Algebraic(first);
            let inside = BezierParameter2::Algebraic(strict_parameter(
                vec![r!(-1), r!(0), r!(8)],
                r!(1 / 4),
                r!(1 / 2),
            ));
            let image = |source| {
                decided_ok(real_coefficient_rational_image_parameter(
                    source, &candidate, &policy,
                ))
            };
            assert!(image(&outside).is_none());
            assert!(candidate.cache.image_parameters.get().unwrap().is_empty());
            let actual = image(&inside).expect("the new equation has a positive unit image");
            assert!(decided_ok(actual.same_value(&outside, &policy)));
            assert!(candidate.cache.image_parameters.get().unwrap().is_empty());
            assert!(image(&outside).is_none());
        }
    }

    /// Map separate isolators for one third and two thirds through a single cached
    /// quotient representation without conflating the roots. Refuse coefficient
    /// preparation and then cache growth. Cancellation during growth must also
    /// leave the cache empty and both isolators usable on retry.
    #[test]
    fn rational_parameter_image_map_reuses_quotient_authority_across_isolators() {
        let third = r!(1 / 3);
        let two_thirds = Real::from(2_i8) * &third;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(polynomial) =
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![&third * &two_thirds, -Real::one(), Real::one()],
                    &policy,
                )
                .unwrap()
            else {
                panic!("the two-root source polynomial must be certified");
            };
            let make_parameter = |lower: Real, upper: Real| {
                let Classification::Decided(interval) =
                    crate::BezierParameterInterval::try_new_with_policy(lower, upper, &policy)
                        .unwrap()
                else {
                    panic!("the source isolating interval must be certified");
                };
                let Classification::Decided(parameter) =
                    crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                        polynomial.clone(),
                        interval,
                        &policy,
                    )
                    .unwrap()
                else {
                    panic!("the source root must be isolated");
                };
                BezierParameter2::Algebraic(parameter)
            };
            let first = make_parameter(r!(1 / 4), r!(1 / 2));
            let second = make_parameter(r!(1 / 2), r!(3 / 4));
            let numerator = [Real::zero(), Real::one()];
            let denominator = [Real::one()];
            let mut map = RationalParameterImageMap2::new(&numerator, &denominator, &policy);

            for len in [2, 1, 3] {
                assert!(matches!(
                    crate::storage::refuse_workspace_for::<Real, _>(len, || map.image(&first)),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
                assert!(map.candidates.is_empty());
            }
            let refused =
                crate::storage::interrupt_growth::<ConicParameterCandidate2, _>(0, None, || {
                    map.image(&first)
                });
            assert!(matches!(
                refused,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(map.candidates.is_empty());

            let token = crate::CancellationToken::new();
            let cancelled = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = crate::storage::interrupt_growth::<ConicParameterCandidate2, _>(
                        0,
                        Some(token.clone()),
                        || map.image(&first),
                    );
                    assert!(matches!(
                        result,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ));
                },
            );
            assert_eq!(
                cancelled.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert!(map.candidates.is_empty());

            for source in [&first, &second] {
                let Classification::Decided(Some(image)) = map.image(source).unwrap() else {
                    panic!("the identity rational map must retain each exact root");
                };
                assert!(matches!(
                    image
                        .cmp_by_refinement_with_policy(source, &policy)
                        .unwrap(),
                    Classification::Decided(Ordering::Equal)
                ));
            }
            assert_eq!(map.candidates.len(), 1);
            let candidate = &map.candidates[0];
            assert!(
                candidate
                    .cache
                    .quotient_matrices
                    .get()
                    .is_some_and(Option::is_some)
            );
            assert!(candidate.cache.quotient_power.get().is_some());
        }
    }

    /// Refine the source interval away from the denominator zero of `(t - 1/2)/t`
    /// before building a fallback polynomial.
    #[test]
    fn conic_parameter_refines_primary_map_before_constructing_fallback() {
        let policy = CurveContext::STRICT;
        let half = r!(1 / 2);
        let Classification::Decided(polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-half.clone(), Real::zero(), Real::one()],
                &policy,
            )
            .unwrap()
        else {
            panic!("quadratic source polynomial was not certified");
        };
        let Classification::Decided(interval) =
            crate::BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                .unwrap()
        else {
            panic!("unit interval was not certified");
        };
        let Classification::Decided(parameter) =
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                polynomial.clone(),
                interval,
                &policy,
            )
            .unwrap()
        else {
            panic!("positive quadratic root was not isolated");
        };
        let Classification::Decided(candidate) = conic_parameter_candidate(
            polynomial.coefficients(),
            (&[-half, Real::one()], &[Real::zero(), Real::one()]),
            &policy,
        )
        .unwrap() else {
            panic!("rational conic parameter map was not constructed");
        };

        assert!(candidate.cache.image_polynomial.get().is_none());
        assert!(matches!(
            conic_parameter_from_candidates(
                std::slice::from_ref(&candidate),
                &BezierParameter2::Algebraic(parameter),
                &policy,
            )
            .unwrap(),
            Classification::Decided(Some(_))
        ));
        assert!(
            candidate.cache.image_polynomial.get().is_none(),
            "source refinement must certify the primary map before constructing its fallback"
        );
    }

    /// Share a learned scalar across algebraic parameter clones and reject disjoint
    /// image intervals for both symbolic and radical values.
    #[test]
    fn rational_image_selection_reuses_learned_exact_scalar_views() {
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        let margin = r!(1 / 16);
        for value in [half.clone().sqrt().unwrap(), Real::pi() * &quarter] {
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let Classification::Decided(polynomial) =
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        vec![-(&value * &value), Real::zero(), Real::one()],
                        &CurveContext::STRICT,
                    )
                    .unwrap()
                else {
                    panic!("the exact image polynomial must be certified");
                };
                let Classification::Decided(interval) =
                    BezierParameterInterval::try_new_with_policy(
                        half.clone(),
                        Real::one(),
                        &CurveContext::STRICT,
                    )
                    .unwrap()
                else {
                    panic!("the positive image root must be bracketed");
                };
                let Classification::Decided(root) =
                    BezierAlgebraicParameter2::try_isolate_with_policy(
                        polynomial,
                        interval,
                        &CurveContext::STRICT,
                    )
                    .unwrap()
                else {
                    panic!("the positive image root must be isolated");
                };
                let parameter = BezierParameter2::Algebraic(root);
                let retained = parameter.clone();
                assert!(parameter.scalar().is_none());
                let image_interval = RealInterval {
                    lower: &value - &margin,
                    upper: &value + &margin,
                };
                assert!(image_parameter_may_meet_map_interval(
                    &parameter,
                    &image_interval,
                    &policy
                ));
                let exact = BezierParameter2::Exact(value.clone());
                assert_eq!(
                    parameter.same_value(&exact, &CurveContext::STRICT).unwrap(),
                    Classification::Decided(true)
                );
                assert!(matches!(retained, BezierParameter2::Algebraic(_)));
                assert!(retained.scalar().is_some());
                let foreign = RealInterval {
                    lower: Real::zero(),
                    upper: quarter.clone(),
                };
                for parameter in [&exact, &retained] {
                    assert!(image_parameter_may_meet_map_interval(
                        parameter,
                        &image_interval,
                        &policy
                    ));
                    assert!(!image_parameter_may_meet_map_interval(
                        parameter, &foreign, &policy
                    ));
                }
            }
        }
    }

    /// Separate the deflated positive square root of one half from the selected
    /// rational half even when their isolators overlap.
    #[test]
    fn rational_image_selection_refines_competing_deflated_isolators() {
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // (t-1/2)(t^2-1/2) has two unit roots. The retained isolator of
            // the second factor may include 1/2, which it no longer defines.
            let Classification::Decided(polynomial) =
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![quarter.clone(), -half.clone(), -half.clone(), Real::one()],
                    &CurveContext::STRICT,
                )
                .unwrap()
            else {
                panic!("the image polynomial must be certified");
            };
            let Classification::Decided(interval) = BezierParameterInterval::try_new_with_policy(
                quarter.clone(),
                r!(5 / 8),
                &CurveContext::STRICT,
            )
            .unwrap() else {
                panic!("the rational source root must be bracketed");
            };
            let Classification::Decided(source) =
                BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial.clone(),
                    interval,
                    &CurveContext::STRICT,
                )
                .unwrap()
            else {
                panic!("the rational source root must be isolated");
            };
            let source = BezierParameter2::Algebraic(source);
            let Classification::Decided(factor) =
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![-half.clone(), Real::zero(), Real::one()],
                    &CurveContext::STRICT,
                )
                .unwrap()
            else {
                panic!("the deflated factor must be certified");
            };
            let Classification::Decided(interval) = BezierParameterInterval::try_new_with_policy(
                Real::zero(),
                Real::one(),
                &CurveContext::STRICT,
            )
            .unwrap() else {
                panic!("the positive competing root must be bracketed");
            };
            let Classification::Decided(other) =
                BezierAlgebraicParameter2::try_isolate_with_policy(
                    factor,
                    interval,
                    &CurveContext::STRICT,
                )
                .unwrap()
            else {
                panic!("the positive competing root must be isolated");
            };
            let Classification::Decided(candidate) = conic_parameter_candidate(
                polynomial.coefficients(),
                (&[Real::zero(), Real::one()], &[Real::one()]),
                &CurveContext::STRICT,
            )
            .unwrap() else {
                panic!("the identity image map must be certified");
            };
            assert!(candidate.cache.quotient_matrices.set(None).is_ok());
            assert!(candidate.cache.image_polynomial.set(polynomial).is_ok());
            assert!(
                candidate
                    .cache
                    .image_parameters
                    .set(vec![
                        BezierParameter2::Exact(half.clone()),
                        BezierParameter2::Algebraic(other),
                    ])
                    .is_ok()
            );
            let Classification::Decided(Some(image)) =
                real_coefficient_rational_image_parameter(&source, &candidate, &policy).unwrap()
            else {
                panic!("a competing deflated isolator must not prevent exact image selection");
            };
            assert_eq!(
                image
                    .same_value(
                        &BezierParameter2::Exact(half.clone()),
                        &CurveContext::STRICT
                    )
                    .unwrap(),
                Classification::Decided(true)
            );
        }
    }

    /// With the quotient shortcut disabled, admit images exactly at zero and one and
    /// exclude images at minus one and two.
    #[test]
    fn rational_image_selection_certifies_unit_endpoints_before_admission() {
        let half = r!(1 / 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(polynomial) =
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![-half.clone(), Real::zero(), Real::one()],
                    &CurveContext::STRICT,
                )
                .unwrap()
            else {
                panic!("the source polynomial must be certified");
            };
            let Classification::Decided(interval) = BezierParameterInterval::try_new_with_policy(
                half.clone(),
                Real::one(),
                &CurveContext::STRICT,
            )
            .unwrap() else {
                panic!("the source interval must be certified");
            };
            let Classification::Decided(source) =
                BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial.clone(),
                    interval,
                    &CurveContext::STRICT,
                )
                .unwrap()
            else {
                panic!("the positive source root must be isolated");
            };
            let source = BezierParameter2::Algebraic(source);
            for value in [-1, 0, 1, 2] {
                // At the selected root of t^2-1/2, the map is exactly value.
                let Classification::Decided(candidate) = conic_parameter_candidate(
                    polynomial.coefficients(),
                    (
                        &[Real::from(value) - &half, Real::zero(), Real::one()],
                        &[Real::one()],
                    ),
                    &CurveContext::STRICT,
                )
                .unwrap() else {
                    panic!("the exact map must be constructible");
                };
                assert!(candidate.cache.quotient_matrices.set(None).is_ok());
                let result =
                    real_coefficient_rational_image_parameter(&source, &candidate, &policy)
                        .unwrap();
                if (0..=1).contains(&value) {
                    let Classification::Decided(Some(parameter)) = result else {
                        panic!("an exact unit endpoint must be admitted");
                    };
                    assert_eq!(
                        parameter
                            .same_value(
                                &BezierParameter2::Exact(Real::from(value)),
                                &CurveContext::STRICT
                            )
                            .unwrap(),
                        Classification::Decided(true)
                    );
                } else {
                    assert_eq!(result, Classification::Decided(None));
                }
            }
        }
    }

    /// Separate conjugate images only `2⁻⁹⁶ / √5` apart after the first 64 refinements
    /// leave the candidates ambiguous.
    #[test]
    fn conic_rational_image_separation_refines_past_the_old_limit() {
        let strict = CurveContext::STRICT;
        let one = Real::one();
        let two = Real::from(2_i8);
        let fifth = (&one / Real::from(5_i8)).unwrap();
        let quarter = (&one / Real::from(4_i8)).unwrap();

        // The two roots of t^2-t+1/5 are symmetric about one half. The test
        // explicitly declines the quotient-ring cache below, exactly as its
        // degree budget does for a high-degree source, while keeping this
        // cold-continuation regression inexpensive.
        let source_coefficients = vec![fifth.clone(), -one.clone(), one.clone()];

        let Classification::Decided(source_polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                source_coefficients,
                &strict,
            )
            .unwrap()
        else {
            panic!("the exact source polynomial was not certified");
        };
        let Classification::Decided(source_interval) =
            BezierParameterInterval::try_new_with_policy(
                (&one / Real::from(4_i8)).unwrap(),
                (&one / Real::from(3_i8)).unwrap(),
                &strict,
            )
            .unwrap()
        else {
            panic!("the selected irrational source root was not bracketed");
        };
        let Classification::Decided(source) = BezierAlgebraicParameter2::try_isolate_with_policy(
            source_polynomial.clone(),
            source_interval,
            &strict,
        )
        .unwrap() else {
            panic!("the selected irrational source root was not isolated");
        };
        let source = BezierParameter2::Algebraic(source);

        let mut epsilon = one.clone();
        for _ in 0..96 {
            epsilon = (&epsilon / &two).unwrap();
        }
        // The symmetric real source roots have image separation
        // epsilon*sqrt(1/5), far below the former 64-refinement boundary.
        let numerator = vec![quarter, -one.clone() + epsilon.clone(), one.clone()];
        let Classification::Decided(candidate) = conic_parameter_candidate(
            source_polynomial.coefficients(),
            (&numerator, std::slice::from_ref(&one)),
            &strict,
        )
        .unwrap() else {
            panic!("the exact rational image candidate was not constructed");
        };
        assert!(
            candidate.cache.quotient_matrices.set(None).is_ok(),
            "the test candidate quotient cache was empty",
        );

        let image_polynomial = crate::test_support::decided(rational_map_image_polynomial(
            source_polynomial.coefficients(),
            &numerator,
            std::slice::from_ref(&one),
            &strict,
        ))
        .expect("the exact global image polynomial must exist");
        let Classification::Decided(image_parameters) = image_polynomial
            .isolate_unit_interval_roots_with_policy(&strict)
            .unwrap()
        else {
            panic!("the exact image roots were not isolated");
        };
        assert_eq!(image_parameters.len(), 2);

        let mut old_refinement = BezierParameterRefinement2::new(&source, &strict);
        let Classification::Decided(old_interval) =
            crate::test_support::decided_ok(old_refinement.refine_to(64))
                .known_interval_with_policy(&strict)
                .unwrap()
        else {
            panic!("the selected source did not retain an exact interval");
        };
        let old_interval = RealInterval {
            lower: old_interval.start().clone(),
            upper: old_interval.end().clone(),
        };
        let old_image_interval =
            evaluate_rational_map_interval(&numerator, std::slice::from_ref(&one), &old_interval)
                .expect("the regular rational image must have exact interval bounds");
        assert_ne!(
            image_parameters
                .iter()
                .filter(|parameter| image_parameter_may_meet_map_interval(
                    parameter,
                    &old_image_interval,
                    &strict,
                ))
                .count(),
            1,
            "the former 64-step schedule must not select between these roots",
        );
        candidate
            .cache
            .image_polynomial
            .set(image_polynomial)
            .expect("the test candidate image cache was empty");
        candidate
            .cache
            .image_parameters
            .set(image_parameters)
            .expect("the test candidate root cache was empty");

        let selected_source = ((&one - fifth.clone().sqrt().unwrap()) / &two).unwrap();
        let expected = Real::eval_poly(&numerator, &selected_source);
        let opposite_source = ((&one + fifth.sqrt().unwrap()) / &two).unwrap();
        let opposite = BezierParameter2::Exact(Real::eval_poly(&numerator, &opposite_source));
        let images = candidate.cache.image_parameters.get().unwrap();
        let mut warmed = 0;
        for image in images {
            match image.same_value(&opposite, &strict).unwrap() {
                Classification::Decided(true) => warmed += 1,
                Classification::Decided(false) => {}
                Classification::Uncertain(_) => {
                    panic!("the independent competing image must be decidable")
                }
            }
        }
        assert_eq!(
            warmed, 1,
            "warm the other conjugate before selecting this source image"
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let work = || {
                crate::policy::resolve_certified_value(&policy, |attempt| {
                    real_coefficient_rational_image_parameter(&source, &candidate, attempt).unwrap()
                })
            };
            #[cfg(feature = "dispatch-trace")]
            let outcome = hyperreal::dispatch_trace::with_recording(work);
            #[cfg(not(feature = "dispatch-trace"))]
            let outcome = work();
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace();
            let Classification::Decided(Some(parameter)) = outcome.value else {
                panic!("the complete exact image authority did not select its correlated root");
            };
            assert_eq!(
                parameter
                    .cmp_by_refinement_with_policy(
                        &BezierParameter2::Exact(expected.clone()),
                        &policy
                    )
                    .unwrap(),
                Classification::Decided(Ordering::Equal),
            );
            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
            #[cfg(feature = "dispatch-trace")]
            assert!(
                trace.path_count(
                    "hypercurve",
                    "conic-rational-image-separation",
                    "unbounded-cold-continuation",
                ) >= 1,
                "the exact image root must cross the former separation boundary: {trace:?}",
            );
        }
    }

    /// At the sample y=1 the relation t−y(1+t) becomes constant.
    /// For 2t^13−1/4096 the selected root 1/2 maps to 1/3.
    /// A scale change at even one node destroys that exact image.
    #[test]
    fn sampled_image_keeps_the_source_scale_through_degree_loss() {
        let mut source = vec![Real::zero(); 14];
        source[0] = r!(-1 / 4096);
        source[13] = Real::from(2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for exponent in [1, 2] {
                // Squaring permutes the thirteenth roots of unity. Thus
                // for k = 1,2 the new roots obey u^13 = ((1-u)/2^k)^13.
                let mut numerator = vec![Real::zero(); exponent + 1];
                numerator[exponent] = Real::one();
                let mut denominator = numerator.clone();
                denominator[0] = Real::one();
                let build =
                    || rational_map_image_polynomial(&source, &numerator, &denominator, &policy);
                for width in [14, exponent + 1] {
                    assert_eq!(
                        crate::storage::refuse_workspace_for::<Real, _>(width, build),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
                let image = crate::test_support::decided(build()).expect("finite image equation");
                let expected = if exponent == 1 { r!(1 / 3) } else { r!(1 / 5) };
                assert_eq!(
                    Real::eval_poly(image.coefficients(), &expected),
                    Real::zero()
                );
                assert_eq!(image.coefficients().len(), 14);
                // Fourteen distinct points determine this degree-13 row.
                let power =
                    |base: &Real, n: usize| (0..n).fold(Real::one(), |value, _| value * base);
                for index in -13..=0 {
                    let y = Real::from(index);
                    let product = power(&r!(1 / 4096), exponent) * power(&(Real::one() - &y), 13)
                        - power(&r!(2), exponent) * power(&y, 13);
                    assert_eq!(Real::eval_poly(image.coefficients(), &y), product);
                }
                let root =
                    crate::test_support::strict_parameter(source.clone(), r!(1 / 4), r!(3 / 4));
                let candidate = crate::test_support::decided_ok(conic_parameter_candidate(
                    root.polynomial().coefficients(),
                    (&numerator, &denominator),
                    &policy,
                ));
                let source_parameter = BezierParameter2::Algebraic(root);
                let run = || {
                    real_coefficient_rational_image_parameter(
                        &source_parameter,
                        &candidate,
                        &policy,
                    )
                };
                assert_eq!(
                    crate::storage::refuse_workspace_for::<Real, _>(14, run).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert!(candidate.cache.image_polynomial.get().is_none());
                let selected = crate::test_support::decided_ok(run()).expect("unique finite image");
                assert!(crate::test_support::decided_ok(
                    selected.same_value(&BezierParameter2::Exact(expected), &policy,)
                ));
            }
        }
    }

    /// A refused subset table must stop both the local and global norm.
    /// Retry with the same chart and select the positive root of 2t²−1.
    #[test]
    fn chart_storage_retries_the_quotient_norm() {
        use crate::test_support::{decided_ok, sqrt_half_parameter};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for local in [true, false] {
                let root = sqrt_half_parameter();
                let candidate = decided_ok(conic_parameter_candidate(
                    root.polynomial().coefficients(),
                    (&[Real::zero(), Real::one()], &[Real::one()]),
                    &policy,
                ));
                if !local {
                    assert!(candidate.cache.quotient_matrices.set(None).is_ok());
                }
                let source = BezierParameter2::Algebraic(root);
                let run =
                    || real_coefficient_rational_image_parameter(&source, &candidate, &policy);
                assert_eq!(
                    crate::storage::refuse_workspace_for::<Option<Vec<Real>>, _>(4, run).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                for slots in [1, 2, 3] {
                    assert_eq!(
                        crate::storage::refuse_workspace_for::<Real, _>(slots, run).unwrap(),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
                let token = crate::CancellationToken::new();
                let cancelled = hypersolve::work_budget::with_cancellable_budget(
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        assert_eq!(
                            crate::storage::interrupt_workspace_for::<Option<Vec<Real>>, _>(
                                4,
                                0,
                                Some(token.clone()),
                                run
                            )
                            .unwrap(),
                            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                        );
                    },
                );
                assert_eq!(
                    cancelled.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                assert!(candidate.cache.quotient_power.get().is_none());
                assert!(candidate.cache.image_polynomial.get().is_none());
                assert!(candidate.cache.image_parameters.get().is_none());
                let image = decided_ok(run()).unwrap();
                assert!(decided_ok(image.same_value(&source, &policy)));
            }
        }
    }

    /// Check every coefficient of the image equation for `t/(1+t)` subject to `t² =
    /// π`.
    #[test]
    fn quotient_ring_rational_image_retains_nonrational_source_coefficients() {
        let policy = CurveContext::STRICT;
        let pi = Real::pi();
        let coefficients =
            crate::test_support::decided(quotient_ring_rational_map_image_polynomial(
                &[-pi.clone(), Real::zero(), Real::one()],
                &[Real::zero(), Real::one()],
                &[Real::one(), Real::one()],
                &policy,
            ))
            .expect("the quotient-ring image polynomial must be constructed exactly");
        let expected = [-pi.clone(), Real::from(2_i8) * &pi, Real::one() - pi];

        assert_eq!(coefficients.len(), expected.len());
        for (coefficient, expected) in coefficients.iter().zip(expected) {
            assert_eq!(
                compare_reals(coefficient, &expected, &policy),
                Some(Ordering::Equal)
            );
        }
    }

    /// Verify that multiplying the source equation by π preserves the normalized
    /// quotient image coefficients.
    #[test]
    fn quotient_ring_rational_image_reuses_nonrational_source_scale() {
        let policy = CurveContext::STRICT;
        let pi = Real::pi();
        let numerator = [Real::zero(), Real::one()];
        let denominator = [Real::one(), Real::one()];
        let monic = crate::test_support::decided(quotient_ring_rational_map_image_polynomial(
            &[-pi.clone(), Real::zero(), Real::one()],
            &numerator,
            &denominator,
            &policy,
        ))
        .expect("the monic quotient-ring image must remain exact");
        let pi_squared = &pi * &pi;
        let scaled = crate::test_support::decided(quotient_ring_rational_map_image_polynomial(
            &[-pi_squared, Real::zero(), pi],
            &numerator,
            &denominator,
            &policy,
        ))
        .expect("a nonrational source scale must remain exact");

        assert_eq!(scaled.len(), monic.len());
        for (scaled, monic) in scaled.iter().zip(monic) {
            assert_eq!(
                compare_reals(scaled, &monic, &policy),
                Some(Ordering::Equal)
            );
        }
    }

    /// Evaluate the cubic quotient image at four integers and compare each value with
    /// the independently specialized resultant.
    #[test]
    fn quotient_ring_rational_image_matches_exact_resultant_samples() {
        let policy = CurveContext::STRICT;
        let source = [Real::from(-2_i8), Real::zero(), Real::zero(), Real::one()];
        let numerator = [Real::one(), Real::zero(), Real::one()];
        let denominator = [Real::from(2_i8), Real::one()];
        let coefficients = crate::test_support::decided(
            quotient_ring_rational_map_image_polynomial(&source, &numerator, &denominator, &policy),
        )
        .expect("the cubic quotient-ring image polynomial must be exact");

        for sample in 0..=3 {
            let value = Real::from(sample);
            let relation = subtract_power_polynomials(
                &numerator,
                &scale_power_polynomial(&denominator, &value),
            );
            let sampled = resultant_univariate_polynomials(
                &source,
                &relation,
                RATIONAL_INTERSECTION_RESULTANT_PRECISION,
            )
            .unwrap()
            .resultant;
            assert_eq!(
                compare_reals(&Real::eval_poly(&coefficients, &value), &sampled, &policy,),
                Some(Ordering::Equal)
            );
        }
    }

    /// Keep the source parameter image through conic contact construction
    /// and check the transformed coordinates after resolution.
    #[test]
    fn implicit_conic_contacts_retain_source_parameter_point_image_first() {
        let half = r!(1 / 2);
        let third = r!(1 / 3);
        let two_thirds = Real::from(2_i8) * &third;
        let conic = RationalBezier2::try_new(
            vec![
                Point2::new(0.into(), 0.into()),
                Point2::new(half.clone(), 0.into()),
                Point2::new(1.into(), 1.into()),
            ],
            vec![1.into(); 3],
        )
        .unwrap();
        let line = RationalBezier2::try_new(
            vec![
                Point2::new(0.into(), half.clone()),
                Point2::new(third, half.clone()),
                Point2::new(two_thirds, half.clone()),
                Point2::new(1.into(), half),
            ],
            vec![1.into(); 4],
        )
        .unwrap();

        let policy = CurveContext::STRICT;
        let Some(Classification::Decided(RationalBezierIntersectionContacts2::Contacts(contacts))) =
            conic
                .implicit_conic_intersection_contacts(&line, &policy)
                .unwrap()
        else {
            panic!("parabola and horizontal line did not produce their algebraic contact");
        };
        let [contact] = contacts.as_ref() else {
            panic!("parabola and horizontal line should have one finite contact");
        };
        let BezierParameter2::Algebraic(source_parameter) = contact.second_parameter() else {
            panic!("horizontal-line contact parameter should remain algebraic");
        };
        assert!(
            source_parameter
                .cached_rational_bezier_point_image(&line)
                .is_none()
        );
        let BezierParameter2::Algebraic(conic_parameter) = contact.first_parameter() else {
            panic!("parabola contact parameter should remain algebraic");
        };
        assert!(
            conic_parameter
                .cached_rational_bezier_point_image(&conic)
                .is_none()
        );
        let CurvePoint2(CurvePointData2::Algebraic(point_image)) = contact.point() else {
            panic!("implicit-conic contact did not retain algebraic point evidence");
        };
        assert_eq!(
            point_image.status(),
            crate::BezierAlgebraicImageStatus::RetainedRationalExpression
        );
        assert!(point_image.x().is_none());
        assert!(point_image.y().is_none());
        assert_eq!(point_image.retained_parameter(), Some(source_parameter));
        assert!(point_image.parameter().is_valid());
        let unresolved_clone = point_image.clone();
        let resolved = crate::test_support::decided(point_image.resolved(&policy))
            .expect("retained exact point source must resolve");
        assert_eq!(
            resolved.status(),
            crate::BezierAlgebraicImageStatus::Transformed
        );
        assert!(resolved.x().is_some());
        assert!(resolved.y().is_some());
        assert_eq!(point_image, &unresolved_clone);
    }

    /// Check shared circle support across projective parameterizations, then recover
    /// overlap after trimming both charts independently.
    #[test]
    fn implicit_conic_certificate_is_parameterization_independent_and_shared() {
        let weight = (Real::from(2_i8).sqrt().unwrap() / Real::from(2_i8)).unwrap();
        let controls = vec![
            Point2::new(1.into(), 0.into()),
            Point2::new(1.into(), 1.into()),
            Point2::new(0.into(), 1.into()),
        ];
        let first =
            RationalBezier2::try_new(controls.clone(), vec![1.into(), weight.clone(), 1.into()])
                .unwrap();
        let second = RationalBezier2::try_new(
            controls,
            vec![1.into(), Real::from(2_i8) * weight, 4.into()],
        )
        .unwrap();
        let policy = CurveContext::STRICT;

        let shared = first.shares_implicit_quadratic_conic(&second, &policy);
        assert!(
            matches!(shared, Classification::Decided(true)),
            "{shared:?}; first={:?}; second={:?}",
            first.data.lineage.root.implicit_quadratic_conic.get(),
            second.data.lineage.root.implicit_quadratic_conic.get()
        );
        assert!(
            first
                .data
                .lineage
                .root
                .implicit_quadratic_conic
                .get()
                .is_some()
        );
        assert!(
            second
                .data
                .lineage
                .root
                .implicit_quadratic_conic
                .get()
                .is_some()
        );
        assert!(matches!(
            first.point_at_classified(&Real::zero(), &policy),
            Classification::Decided(_)
        ));
        assert!(matches!(
            first.point_at_classified(&Real::one(), &policy),
            Classification::Decided(_)
        ));
        assert!(matches!(
            shared_conic_endpoint_parameter(&first, &Real::zero(), &second, &policy),
            Classification::Decided(Some(_))
        ));
        assert!(matches!(
            shared_conic_endpoint_parameter(&first, &Real::one(), &second, &policy),
            Classification::Decided(Some(_))
        ));
        assert!(matches!(
            overlap_from_parameter_contacts(
                &[
                    (
                        BezierParameter2::Exact(Real::zero()),
                        BezierParameter2::Exact(Real::zero())
                    ),
                    (
                        BezierParameter2::Exact(Real::one()),
                        BezierParameter2::Exact(Real::one())
                    )
                ],
                &policy
            ),
            Classification::Decided(Some(_))
        ));
        let replay = first.partial_image_overlap(&second, &policy);
        assert!(
            matches!(
                replay,
                Classification::Decided(RationalBezierSharedComponentReplay::Overlap(_))
            ),
            "{replay:?}"
        );

        let first_trimmed = match first
            .subcurve_between_exact_with_policy(&Real::zero(), &r!(3 / 4), &policy)
            .unwrap()
        {
            Classification::Decided(curve) => curve,
            Classification::Uncertain(reason) => panic!("first trim blocked: {reason:?}"),
        };
        let second_trimmed = match second
            .subcurve_between_exact_with_policy(&r!(1 / 4), &Real::one(), &policy)
            .unwrap()
        {
            Classification::Decided(curve) => curve,
            Classification::Uncertain(reason) => panic!("second trim blocked: {reason:?}"),
        };
        let shared = first_trimmed.shares_implicit_quadratic_conic(&second_trimmed, &policy);
        assert!(
            matches!(shared, Classification::Decided(true)),
            "{shared:?}"
        );
        let first_mappings = [Real::zero(), Real::one()].map(|parameter| {
            let parameters = shared_conic_endpoint_parameter(
                &first_trimmed,
                &parameter,
                &second_trimmed,
                &policy,
            );
            assert!(
                matches!(parameters, Classification::Decided(_)),
                "first endpoint mapping: {parameters:?}"
            );
            parameters
        });
        let second_mappings = [Real::zero(), Real::one()].map(|parameter| {
            let parameters = shared_conic_endpoint_parameter(
                &second_trimmed,
                &parameter,
                &first_trimmed,
                &policy,
            );
            assert!(
                matches!(parameters, Classification::Decided(_)),
                "second endpoint mapping: {parameters:?}"
            );
            parameters
        });
        let replay = first_trimmed.partial_image_overlap(&second_trimmed, &policy);
        assert!(
            matches!(
                replay,
                Classification::Decided(RationalBezierSharedComponentReplay::Overlap(_))
            ),
            "trimmed replay: {replay:?}; first mappings: {first_mappings:?}; second mappings: {second_mappings:?}"
        );
    }

    /// Evaluate the midpoint above the power threshold and split without cuts,
    /// requiring the retained power cache to remain empty.
    #[test]
    fn high_degree_point_evaluation_uses_exact_bounded_memory_bernstein_path() {
        let degree = MAX_RETAINED_EVALUATION_POWER_DEGREE + 1;
        let curve = RationalBezier2::try_new(
            (0..=degree)
                .map(|index| {
                    Point2::new(
                        Real::from(u64::try_from(index).unwrap()),
                        Real::from(u64::try_from(index % 7).unwrap()),
                    )
                })
                .collect(),
            vec![Real::one(); degree + 1],
        )
        .unwrap();
        let parameter = r!(1 / 2);
        let policy = CurveContext::STRICT;

        let point = curve.point_at_with_policy(&parameter, &policy).unwrap();
        let expected_x = (Real::from(u64::try_from(degree).unwrap()) / Real::from(2_u8)).unwrap();
        assert_eq!(
            compare_reals(point.x(), &expected_x, &policy),
            Some(std::cmp::Ordering::Equal)
        );
        // Keeping the entire curve must reuse its weight-sign proof instead
        // of expanding all homogeneous coordinates just to check endpoints.
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let split = curve.split_at_parameters(&[], &policy).unwrap();
            assert!(matches!(split, Classification::Decided(_)));
        }
        assert!(curve.data.homogeneous_power_basis.get().is_none());
    }

    /// Keep the positive unit-weight proof local when either quadratic representation
    /// is split up to the exterior double pole.
    #[test]
    fn split_boundary_checks_keep_unit_weight_proofs_within_the_unit_domain() {
        // The positive Bernstein weights prove finiteness on [0,1], but the
        // same denominator (t-2)^2 has an exact pole at the exterior cut.
        let curve = crate::RationalQuadraticBezier2::try_new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 1),
            Point2::from_values(2, 0),
            Real::from(4),
            Real::from(2),
            Real::one(),
        )
        .unwrap();
        for source in [
            crate::BezierSubcurve2::RationalQuadratic(curve.clone()),
            crate::BezierSubcurve2::Rational(RationalBezier2::try_from(&curve).unwrap()),
        ] {
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let result = source.split_at_parameters_refined(
                    &BezierParameterRange2::from_exact(Real::one(), Real::from(2)),
                    &[],
                    &policy,
                );
                assert!(matches!(
                    result,
                    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                ));
            }
        }
    }

    /// Distinguish the stationary initial point of `x = t²` from the regular midpoint
    /// using the same derivative coefficients.
    #[test]
    fn derivative_nonzero_certificate_respects_a_zero_endpoint_coefficient() {
        let curve = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        let policy = CurveContext::STRICT;
        assert_eq!(
            curve
                .derivative_is_certified_nonzero_at(&Real::zero(), &policy)
                .unwrap(),
            Classification::Decided(false)
        );
        assert_eq!(
            curve
                .derivative_is_certified_nonzero_at(&r!(1 / 2), &policy,)
                .unwrap(),
            Classification::Decided(true)
        );
    }

    /// Compare circle contacts and crossing signs with direct rational substitution
    /// across trims, reversals, translations, weight signs and cache states.
    #[test]
    fn retained_circle_line_contacts_match_rational_oracle() {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        // Independent substitution of C(t)=((1-t²)/(1+t²),2t/(1+t²))
        // into a*x+b*y=c gives (a-c)+2*b*t-(a+c)*t². These rational
        // roots and signs use cross((-b,a), C'(t)), including tangencies.
        let cases = [
            (1, 0, (3, 5), vec![(1, 2, 1)]),
            (0, 1, (3, 5), vec![(1, 3, -1)]),
            (1, 1, (7, 5), vec![(1, 3, -1), (1, 2, 1)]),
            (3, 4, (5, 1), vec![(1, 2, 0)]),
            (1, 0, (1, 1), vec![(0, 1, 0)]),
            (0, 1, (1, 1), vec![(1, 1, 0)]),
            (1, 1, (1, 1), vec![(0, 1, -1), (1, 1, 1)]),
            (1, 0, (5, 4), vec![]),
            (1, 0, (-3, 5), vec![]),
            (0, 1, (-3, 5), vec![]),
            (0, 1, (0, 1), vec![(0, 1, -1)]),
            (1, 0, (0, 1), vec![(1, 1, 1)]),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for translated in [false, true] {
                let center = if translated {
                    Point2::new(Real::pi(), Real::e())
                } else {
                    Point2::from_values(0, 0)
                };
                let arc = crate::CircularArc2::try_from_center(
                    center.translated(Real::one(), Real::zero()),
                    center.translated(Real::zero(), Real::one()),
                    center.clone(),
                    false,
                )
                .unwrap();
                let (implicit, circle) =
                    crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
                for common_weight in [1, -3] {
                    for ((sn, sd), (en, ed)) in
                        [((0, 1), (1, 1)), ((1, 4), (3, 4)), ((1, 3), (1, 2))]
                    {
                        for warm_source_frame in [false, true] {
                            let source = RationalBezier2::try_new(
                                vec![
                                    arc.start().clone(),
                                    center.translated(Real::one(), Real::one()),
                                    arc.end().clone(),
                                ],
                                vec![
                                    Real::from(common_weight),
                                    Real::from(common_weight),
                                    Real::from(2 * common_weight),
                                ],
                            )
                            .unwrap()
                            .with_implicit_quadratic_conic(implicit.clone(), Some(circle.clone()));
                            if warm_source_frame {
                                source
                                    .retain_quadratic_conic_parameter_frame(&CurveContext::STRICT)
                                    .unwrap();
                            }
                            let root_curve = source.clone();
                            let Classification::Decided(source) = source
                                .subcurve_between_exact_with_policy(&q(sn, sd), &q(en, ed), &policy)
                                .unwrap()
                            else {
                                panic!("the rational circle subrange must be finite");
                            };
                            assert_eq!(
                                source
                                    .data
                                    .lineage
                                    .root
                                    .quadratic_conic_parameter_frame
                                    .get()
                                    .is_some(),
                                warm_source_frame
                            );
                            for reversed_curve in [false, true] {
                                let curve = if reversed_curve {
                                    source.reversed().unwrap()
                                } else {
                                    source.clone()
                                };
                                for warm_target_frame in [false, true] {
                                    let target = RationalBezier2::try_new(
                                        root_curve
                                            .affine_control_points()
                                            .unwrap()
                                            .unwrap()
                                            .to_vec(),
                                        root_curve.weights().cloned().collect(),
                                    )
                                    .unwrap()
                                    .with_implicit_quadratic_conic(
                                        implicit.clone(),
                                        Some(circle.clone()),
                                    );
                                    if warm_target_frame {
                                        target
                                            .retain_quadratic_conic_parameter_frame(
                                                &CurveContext::STRICT,
                                            )
                                            .unwrap();
                                    }
                                    let expected = q(
                                        if reversed_curve {
                                            sn * ed + 3 * en * sd
                                        } else {
                                            3 * sn * ed + en * sd
                                        },
                                        4 * sd * ed,
                                    );
                                    let Classification::Decided(parameter_map) =
                                        conic_parameter_map(&curve, &target, &policy).unwrap()
                                    else {
                                        panic!("the nonsingular circle must admit a parameter map");
                                    };
                                    let (numerator, denominator) = &parameter_map.primary;
                                    let image = (Real::eval_poly(numerator, &expected)
                                        / Real::eval_poly(denominator, &expected))
                                    .unwrap();
                                    assert_eq!(
                                        BezierParameter2::Exact(image)
                                            .cmp_by_refinement_with_policy(
                                                &BezierParameter2::Exact(q(1, 4)),
                                                &policy,
                                            )
                                            .unwrap(),
                                        Classification::Decided(Ordering::Equal),
                                        "the inverse map must return the local parameter"
                                    );
                                    let Classification::Decided(Some(parameter)) =
                                        shared_conic_endpoint_parameter(
                                            &curve,
                                            &q(1, 4),
                                            &target,
                                            &policy,
                                        )
                                    else {
                                        panic!(
                                            "shared conic transport must preserve the source chart"
                                        );
                                    };
                                    assert_eq!(
                                        BezierParameter2::Exact(parameter)
                                            .cmp_by_refinement_with_policy(
                                                &BezierParameter2::Exact(expected),
                                                &policy
                                            )
                                            .unwrap(),
                                        Classification::Decided(Ordering::Equal)
                                    );
                                }
                                for reversed_line in [false, true] {
                                    for (a, b, (n, d), oracle) in &cases {
                                        let c = q(*n, *d);
                                        let start = if *a != 0 {
                                            center.translated(
                                                (c / Real::from(*a)).unwrap(),
                                                Real::zero(),
                                            )
                                        } else {
                                            center.translated(
                                                Real::zero(),
                                                (c / Real::from(*b)).unwrap(),
                                            )
                                        };
                                        let end = start.translated(Real::from(-*b), Real::from(*a));
                                        let line = LineSeg2::try_new(start, end).unwrap();
                                        let line =
                                            if reversed_line { line.reversed() } else { line };
                                        let relation =
                                            curve.relation_to_line_with_contacts(&line, &policy);
                                        let contacts = match relation {
                                            Classification::Decided(
                                                BezierLineContactRelation::Contacts { contacts },
                                            ) => contacts,
                                            Classification::Decided(
                                                BezierLineContactRelation::NoContact
                                                | BezierLineContactRelation::ControlHullDisjoint {
                                                    ..
                                                },
                                            ) => Vec::new(),
                                            other => panic!(
                                                "circle contact oracle must decide: {other:?}"
                                            ),
                                        };
                                        let mut expected = oracle
                                            .iter()
                                            .filter_map(|(n, d, sign)| {
                                                if *n * sd < sn * *d || *n * ed > en * *d {
                                                    return None;
                                                }
                                                // Apply the affine range map using only integer
                                                // fractions from the independent oracle.
                                                let t = q(
                                                    (*n * sd - sn * *d) * ed,
                                                    *d * (en * sd - sn * ed),
                                                );
                                                Some((
                                                    if reversed_curve {
                                                        Real::one() - t
                                                    } else {
                                                        t
                                                    },
                                                    if reversed_curve != reversed_line {
                                                        -*sign
                                                    } else {
                                                        *sign
                                                    },
                                                ))
                                            })
                                            .collect::<Vec<_>>();
                                        if reversed_curve {
                                            expected.reverse();
                                        }
                                        assert_eq!(
                                            contacts.len(),
                                            expected.len(),
                                            "line=({a},{b},{n}/{d}), range=({sn}/{sd},{en}/{ed}), warm_source_frame={warm_source_frame}"
                                        );
                                        for (contact, (parameter, sign)) in
                                            contacts.iter().zip(expected)
                                        {
                                            assert_eq!(
                                                contact
                                                    .parameter()
                                                    .cmp_by_refinement_with_policy(
                                                        &BezierParameter2::Exact(parameter.clone()),
                                                        &policy
                                                    )
                                                    .unwrap(),
                                                Classification::Decided(Ordering::Equal),
                                                "line=({a},{b},{n}/{d}), expected={parameter:?}, actual={:?}, policy={policy:?}, translated={translated}, common_weight={common_weight}, range=({sn}/{sd},{en}/{ed}), warm_source_frame={warm_source_frame}, reversed_curve={reversed_curve}, reversed_line={reversed_line}",
                                                contact.parameter()
                                            );
                                            assert_eq!(
                                                contact.kind(),
                                                if sign == 0 {
                                                    BezierLineContactKind::Tangent
                                                } else {
                                                    BezierLineContactKind::Crossing
                                                }
                                            );
                                            assert_eq!(
                                        contact.crossing_direction(),
                                        match sign {
                                            -1 => Some(
                                                BezierLineCrossingDirection::PositiveToNegative
                                            ),
                                            0 => None,
                                            1 => Some(
                                                BezierLineCrossingDirection::NegativeToPositive
                                            ),
                                            _ => unreachable!(),
                                        }
                                    );
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    /// A common negative homogeneous scale leaves the crossing at t = 1/2 and its
    /// positive-to-negative direction unchanged.
    fn negative_common_weights_preserve_geometric_line_crossing_direction() {
        let curve = RationalBezier2::try_new(
            vec![
                Point2::new(Real::from(-1_i8), Real::zero()),
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
            ],
            vec![Real::from(-1_i8); 3],
        )
        .unwrap();
        let line = LineSeg2::try_new(
            Point2::new(Real::zero(), Real::from(-1_i8)),
            Point2::new(Real::zero(), Real::one()),
        )
        .unwrap();
        let relation = curve.relation_to_line_with_contacts(&line, &CurveContext::STRICT);
        let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) = relation
        else {
            panic!("the negative-weight line crossing must be decided");
        };
        assert_eq!(contacts.len(), 1);
        let half = r!(1 / 2);
        assert_eq!(contacts[0].parameter().scalar(), Some(&half));
        assert_eq!(
            contacts[0].crossing_direction(),
            Some(BezierLineCrossingDirection::PositiveToNegative)
        );
    }

    #[test]
    /// A diagonal cuts the supporting circle twice. Only the first-quadrant visit belongs
    /// to the finite quarter-circle chart.
    fn retained_circle_line_contacts_fall_back_at_an_omitted_chart_point() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let arc = crate::CircularArc2::try_from_center(
                Point2::from_values(2, 0),
                Point2::from_values(0, 2),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap();
            let Classification::Decided(decomposition) =
                arc.rational_bezier_decomposition_raw(&policy).unwrap()
            else {
                panic!("an exact quarter circle must decompose");
            };
            let [span] = decomposition.spans() else {
                panic!("an exact quarter circle must have one rational span");
            };
            let curve = RationalBezier2::try_from(span.curve()).unwrap();
            let line =
                LineSeg2::try_new(Point2::from_values(-2, -2), Point2::from_values(2, 2)).unwrap();

            let relation = curve.relation_to_line_with_contacts(&line, &policy);
            let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) =
                relation
            else {
                panic!("the finite diagonal contact must be decided after chart fallback");
            };
            assert_eq!(
                contacts.len(),
                1,
                "the circle point omitted by the chart must not become a finite contact",
            );
        }
    }

    #[test]
    /// Compare varying-weight evaluation just above the retained power threshold with
    /// homogeneous de Casteljau and require the power cache to stay empty.
    fn high_degree_bernstein_evaluation_matches_de_casteljau_with_varying_weights() {
        let degree = MAX_RETAINED_EVALUATION_POWER_DEGREE + 1;
        let curve = RationalBezier2::try_new(
            (0..=degree)
                .map(|index| {
                    Point2::new(
                        Real::from(u64::try_from(index % 19).unwrap()),
                        Real::from(u64::try_from(index % 11).unwrap()),
                    )
                })
                .collect(),
            (0..=degree)
                .map(|index| Real::from(u64::try_from(index % 5 + 1).unwrap()))
                .collect(),
        )
        .unwrap();
        let parameter = r!(1 / 3);
        let policy = CurveContext::STRICT;

        let actual = curve.point_at_with_policy(&parameter, &policy).unwrap();
        let expected = match curve.homogeneous_de_casteljau_value(&parameter) {
            Classification::Decided(value) => {
                match project_homogeneous(&value.weight, || [&value.x, &value.y], &policy) {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(reason) => {
                        panic!("de Casteljau projection blocked: {reason:?}")
                    }
                }
            }
            Classification::Uncertain(reason) => {
                panic!("de Casteljau evaluation blocked: {reason:?}")
            }
        };
        assert_eq!(
            compare_reals(actual.x(), expected.x(), &policy),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(
            compare_reals(actual.y(), expected.y(), &policy),
            Some(std::cmp::Ordering::Equal)
        );
        assert!(curve.data.homogeneous_power_basis.get().is_none());
    }
}
