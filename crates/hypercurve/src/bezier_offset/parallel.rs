//! Exact analytic parallel carrier: construction, evaluation, singularity analysis, incidence and pair intersections.

use super::*;
use crate::bezier_parameter::deflate_at_root;
use crate::policy::{
    classification_after_work, decided_after_work, optional_predicate, optional_specialization,
};
use crate::storage::{self, require_slots};
use hypersolve::bivariate_arithmetic::polynomial_product_difference;
use hypersolve::exact_factor::polynomial_restrict_to_interval;

mod circular_incidence;
#[cfg(test)]
mod circular_incidence_tests;
mod pair_kernel;
mod point;
#[cfg(test)]
mod projection_tests;
mod pythagorean_hodograph;
mod rational_kernel;

impl BezierParallelDifferential2 {
    /// Differentiate an oriented regularized tangent field before copying
    /// its two coordinates. Any refused row discards the partial differential.
    fn from_field(field: &BezierAnalyticParallelTangentField2) -> CurveResult<Self> {
        Ok(Self {
            tangent_derivative_x: polynomial_derivative(&field.x)?,
            tangent_derivative_y: polynomial_derivative(&field.y)?,
            tangent_x: crate::storage::require_slots(crate::storage::copy(&field.x))?,
            tangent_y: crate::storage::require_slots(crate::storage::copy(&field.y))?,
        })
    }

    /// Form H × H′ in source order. For W ≠ 0 this has the sign of the
    /// source velocity crossed with its derivative. A refused product row
    /// supplies no evidence of a straight or nonnegative turn.
    fn turn_numerator(&self) -> CurveResult<Vec<Real>> {
        polynomial_product_difference(
            &self.tangent_x,
            &self.tangent_derivative_y,
            &self.tangent_y,
            &self.tangent_derivative_x,
        )
        .ok_or(CurveError::StorageUnavailable)
    }
}

/// Start- and end-anchored inverses, each a numerator and denominator
/// in ascending powers of the parallel's source parameter.
type CircleParameterCharts = [(Vec<Real>, Vec<Real>); 2];

/// A circle incidence may already own a represented exact point. Keep that
/// witness with its source parameter so consumers need not reconstruct it by
/// evaluating a normal expression and rediscover its known circle relation.
pub(crate) struct BezierParallelCircleIncidence2 {
    /// Parameter on the original source chart, restricted to the requested range.
    pub(crate) parameter: BezierParameter2,
    /// Sign of the change in squared radial distance along increasing parameter,
    /// when established. A certified tangent contact has zero crossing sign.
    pub(crate) radial_crossing_sign: Option<RealSign>,
    /// Exact contact point when the solving construction supplied its coordinates.
    pub(crate) point: Option<Point2>,
}

/// Restrict projected roots to the actual chart. Isolation can use a
/// wider rational envelope around an algebraic endpoint. A failed order
/// proof or reservation invalidates the entire list.
fn finite_distance_cuts(
    roots: impl ExactSizeIterator<Item = CurveParameter2>,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<CurveParameter2>>> {
    let mut cuts = decided!(crate::storage::workspace(roots.len()), Ok);
    for root in roots {
        if decided!(domain.contains_finite_parameter(&root, policy)?, Ok) {
            decided!(crate::storage::push(&mut cuts, root), Ok);
        }
    }
    Ok(decided_after_work(cuts))
}

/// The finite chart owns every shared parameter, including a closed
/// endpoint. Append only the remainder of a bridge or incident ray.
/// Distinct parameters at a self-intersection remain distinct contacts.
fn append_extension_cut(
    cuts: &mut Vec<CurveParameter2>,
    candidate: CurveParameter2,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    if !decided!(domain.contains_finite_parameter(&candidate, policy)?, Ok) {
        decided!(crate::storage::push(cuts, candidate), Ok);
    }
    Ok(decided_after_work(()))
}

impl BezierParallel2 {
    /// Replay an unshifted native parallel point at its retained parameter.
    /// The original rational weight must be nonzero. A stationary source
    /// needs a proved zero distance because it has no regular unit normal.
    pub(crate) fn checked_native_point(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<CurvePoint2> {
        let operation = crate::CurveOperation2::Evaluation;
        let family = crate::CurveFamily2::AnalyticParallel;
        crate::curve::curve_operation_with_work(operation, Some(family), || {
            let invalid = |cause| crate::ExactCurveError::invalid(operation, family, cause);
            if let Some(weight) = self.source_power_basis().map_err(invalid)?.weight {
                let sign = crate::ExactCurveError::decided_for(
                    operation,
                    family,
                    parameter.polynomial_sign(weight, policy).map_err(invalid)?,
                )?;
                if sign == RealSign::Zero {
                    return Err(invalid(CurveError::InvalidCurveParameter));
                }
            }
            let zero_distance = self.strict_distance_is_zero();
            if zero_distance != Classification::Decided(true)
                && !crate::ExactCurveError::decided_for(
                    operation,
                    family,
                    self.source_tangent_nonzero_at(parameter, policy)
                        .map_err(invalid)?,
                )?
            {
                // A stationary source has no normal. Only a decided nonzero
                // displacement makes this an invalid evaluation.
                if let Classification::Uncertain(reason) = zero_distance {
                    return Err(crate::ExactCurveError::blocked(operation, family, reason));
                }
                return Err(invalid(CurveError::InvalidCurveParameter));
            }
            BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                self.clone(),
                parameter,
                Real::zero(),
                policy,
            )
            .map(CurvePoint2::from)
            .ok_or_else(|| {
                crate::ExactCurveError::blocked(operation, family, UncertaintyReason::Unsupported)
            })
        })
    }

    /// Constructs an exact analytic parallel from its structural source and
    /// signed left-normal distance.
    ///
    /// [`Self::source`] and [`Self::distance`] provide the inverse structural
    /// view for exact serialization and diagnostics.
    /// This retains a definition without testing the denominator or tangent.
    /// Refusal of either the source record or signed offset returns
    /// [`CurveError::StorageUnavailable`] and publishes neither record.
    pub fn from_source(source: BezierParallelSource2, distance: Real) -> CurveResult<Self> {
        Self::from_shared_source(
            crate::storage::share(BezierParallelSourceData2 {
                source,
                polynomial_power_basis: OnceLock::new(),
                differential: OnceLock::new(),
                primitive_tangent: OnceLock::new(),
                unit_ph_speed: OnceLock::new(),
            })?,
            distance,
        )
    }

    /// Attach a signed left-normal distance to an existing source. Share all
    /// distance-independent data and start with no certified PH materialization for this
    /// offset. Refusal leaves the shared proof records untouched.
    fn from_shared_source(
        source: triomphe::Arc<BezierParallelSourceData2>,
        distance: Real,
    ) -> CurveResult<Self> {
        Ok(Self {
            data: crate::storage::share(BezierParallelData2 {
                source,
                distance,
                equation_key: once_cell::sync::OnceCell::new(),
                certified_ph_offset: OnceLock::new(),
            })?,
        })
    }

    /// Returns the same exact source kernel at another signed normal distance.
    ///
    /// Source power-basis, differential, primitive tangent and unit PH speed proofs are
    /// distance-independent and remain clone-shared. PH materialization keeps its
    /// own cache in the new one-word carrier.
    /// A refused signed offset returns [`CurveError::StorageUnavailable`].
    pub(crate) fn with_distance(&self, distance: Real) -> CurveResult<Self> {
        Self::from_shared_source(self.data.source.clone(), distance)
    }

    /// Returns the exact source representation retained by this parallel.
    pub fn source(&self) -> &BezierParallelSource2 {
        &self.data.source.source
    }

    /// Compare parameterized sources for replay of a selected parameter.
    /// A polynomial and its canonical unit-weight embedding share evidence.
    /// Geometrically equal images with other parameterizations need their
    /// own proof. A refused embedding leaves the comparison undecided.
    ///
    /// Tangent direction can transfer across offsets. Endpoint identity
    /// additionally requires the same signed distance.
    pub(crate) fn shares_parameterized_source_evidence(
        &self,
        other: &Self,
    ) -> Classification<bool> {
        use crate::policy::decided_after_work;
        if self.source() == other.source() {
            return decided_after_work(true);
        }
        let as_rational = |source: &BezierParallelSource2| match source {
            BezierParallelSource2::Quadratic(source) => RationalBezier2::optional_from_subcurve(
                &crate::BezierSubcurve2::Quadratic(source.clone()),
            ),
            BezierParallelSource2::Cubic(source) => RationalBezier2::optional_from_subcurve(
                &crate::BezierSubcurve2::Cubic(source.clone()),
            ),
            BezierParallelSource2::Rational(source) => {
                Classification::Decided(Some(source.clone()))
            }
        };
        let first = decided!(as_rational(self.source()));
        let second = decided!(as_rational(other.source()));
        decided_after_work(matches!((first, second), (Some(a), Some(b)) if a == b))
    }

    /// Returns the degree of the retained source span.
    pub fn source_degree(&self) -> usize {
        match self.source() {
            BezierParallelSource2::Quadratic(_) => 2,
            BezierParallelSource2::Cubic(_) => 3,
            BezierParallelSource2::Rational(source) => source.degree(),
        }
    }

    /// Certifies an injective coordinate on the requested finite range.
    ///
    /// A regular parallel derivative is the source derivative multiplied by
    /// one continuous scalar. Excluding source singularities and interior
    /// parallel cusps proves that scalar has one sign in the open range.
    /// The caller may ask about a larger range than a previously certified
    /// fragment, so regularity is proved here rather than inferred from the
    /// carrier's history. The native source coordinate certificate covers
    /// only the unit chart. Geometric uncertainty leaves full incidence
    /// available. A resource refusal ends the query before trying another axis.
    pub(crate) fn range_has_certified_injective_axis(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        for axis in [Axis2::X, Axis2::Y] {
            if decided!(self.range_has_certified_injective_axis_on(axis, range, policy)) {
                return Classification::Decided(true);
            }
        }
        Classification::Decided(false)
    }

    /// Require unit-chart containment and monotonicity of the chosen source
    /// coordinate. A nonzero distance also needs a regular source and no interior
    /// parallel cusps. Preserve refusal at every step, including cusp comparison.
    pub(crate) fn range_has_certified_injective_axis_on(
        &self,
        axis: Axis2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        use crate::policy::{decided_after_work, optional_coordinate_proof};
        policy.bounded_exact_predicate_pass(|| {
            decided!(decided_after_work(()));
            let strict = policy.strict_counterpart();
            if decided!(optional_coordinate_proof(
                CurveParameterDomain2::new(&CurveParameterRange2::unit(), None)
                    .contains_finite_range(range, &strict)
            )) != Some(true)
            {
                return Classification::Decided(false);
            }
            let Some(source) = decided!(optional_coordinate_proof(
                self.source()
                    .to_rational_bezier()
                    .map(Classification::Decided)
            )) else {
                return Classification::Decided(false);
            };
            if !decided!(source.has_certified_injective_axis_on(axis, &strict)) {
                return Classification::Decided(false);
            }
            if real_sign(self.distance(), &strict) == Some(RealSign::Zero) {
                return decided_after_work(true);
            }
            let Some(analysis) = decided!(optional_coordinate_proof(
                self.singularity_analysis_with_policy(range, &strict)
            )) else {
                return Classification::Decided(false);
            };
            if !analysis.source_is_regular() {
                return Classification::Decided(false);
            }
            for cusp in analysis.parallel_cusps() {
                // Endpoint cusps do not change monotonicity on the open interval.
                let parameter = CurveParameter2::from(cusp.clone());
                let at = |endpoint| {
                    optional_coordinate_proof(parameter.cmp_by_refinement(endpoint, &strict))
                };
                if decided!(at(range.start())) != Some(std::cmp::Ordering::Equal)
                    && decided!(at(range.end())) != Some(std::cmp::Ordering::Equal)
                {
                    return Classification::Decided(false);
                }
            }
            decided_after_work(true)
        })
    }

    /// Returns the orientation of this parallel's derivative relative to its
    /// retained source on one certified regular fragment.
    ///
    /// The two derivatives are collinear on a regular parallel.  The fragment
    /// invariant excludes every interior parallel cusp, so their nonzero dot
    /// product has one sign throughout the open range.  One exact rational
    /// interior parameter therefore certifies whether a subsequent signed
    /// left offset adds to or subtracts from the retained source distance.
    pub(crate) fn regular_fragment_derivative_scale_sign(
        &self,
        range: &BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let parameter = decided!(range.strict_interior_scalar(policy)?, Ok);
        self.parallel_derivative_scale_sign_at_exact(&parameter, policy)
    }

    /// Evaluates a nonzero tangent direction of the retained source.
    ///
    /// Rational sources use their homogeneous derivative numerator.  Its
    /// orientation agrees with the affine derivative because the omitted
    /// denominator is a positive square.
    /// A zero weight or stationary tangent gives boundary uncertainty.
    /// Denied work blocks the proof even with cached differential data.
    pub(crate) fn source_tangent_at(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Real, Real)>> {
        crate::policy::classify_result_with_work(|| {
            if let Some(source) = self.rational_source() {
                let weight = Real::eval_poly(&source.homogeneous_power_basis()?.weight, parameter);
                match real_sign(&weight, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => {}
                    Some(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                }
            }
            let differential = self.differential()?;
            let tangent = (
                Real::eval_poly(&differential.tangent_x, parameter),
                Real::eval_poly(&differential.tangent_y, parameter),
            );
            let speed_squared = &tangent.0 * &tangent.0 + &tangent.1 * &tangent.1;
            Ok(match real_sign(&speed_squared, policy) {
                Some(RealSign::Positive) => Classification::Decided(tangent),
                Some(RealSign::Zero) => Classification::Uncertain(UncertaintyReason::Boundary),
                Some(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "Bezier source tangent squared norm was certified negative".to_owned(),
                    ));
                }
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            })
        })
    }

    /// Orient the primitive hodograph on an already regular open cell by evaluating
    /// its common factor at a certified interior parameter. Reversing traversal leaves
    /// the increasing-source tangent direction unchanged.
    pub(super) fn source_oriented_regularized_tangent_field(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Arc<BezierAnalyticParallelTangentField2>>>> {
        let strict = policy.strict_counterpart();
        let interior = decided!(range.strict_interior_scalar(&strict)?, Ok);
        self.source_oriented_regularized_tangent_field_at_interior(&interior, &strict)
    }

    /// Select the source tangent field needed for incidence on this offset. A known
    /// zero distance uses coordinate equality directly. For other distances, a
    /// nonempty ray can use the finite cell's cancelled field only if their tangent
    /// orientations agree at its anchor and throughout the open extension.
    /// The caller supplies the ray's pole and stationarity barriers.
    pub(super) fn source_tangent_field_for_offset_incidence(
        &self,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Arc<BezierAnalyticParallelTangentField2>>>> {
        if self.distance().zero_status() == ZeroKnowledge::Zero {
            return Ok(Classification::Decided(None));
        }
        let field = decided!(
            self.source_oriented_regularized_tangent_field(domain.finite, policy)?,
            Ok
        );
        let (Some(frame), Some(ray)) = (field.as_deref(), domain.extension) else {
            return Ok(Classification::Decided(field));
        };
        match ray.is_empty(policy)? {
            Classification::Decided(true) => return Ok(Classification::Decided(field)),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let differential = self.differential()?;
        let dot = polynomial_add(
            &polynomial_multiply(&differential.tangent_x, &frame.x),
            &polynomial_multiply(&differential.tangent_y, &frame.y),
        );
        let strict = policy.strict_counterpart();
        match real_sign(&Real::eval_poly(&dot, ray.anchor), &strict) {
            Some(RealSign::Positive) => {}
            Some(_) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let polynomial = match polynomial_from_coefficients(dot, &strict)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                unreachable!("the dot product was positive at the anchor")
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        match (SelectedThirdAxisDomain2::IncidentRay {
            anchor: ray.anchor,
            direction: ray.direction,
            barrier: ray.barrier,
        })
        .isolate(&polynomial, &strict)?
        {
            Classification::Decided(roots) if roots.is_empty() => {
                Ok(Classification::Decided(field))
            }
            Classification::Decided(_) => {
                Ok(Classification::Uncertain(UncertaintyReason::Boundary))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Reuse an exact hodograph factorization across signed offsets of this source.
    /// A nonconstant common factor selects the forward or reversed primitive field at
    /// the interior sample. If monic GCD normalization is unavailable, try a certified
    /// constant tangent direction. A refused GCD or quotient row stops
    /// the attempt before publishing a primitive tangent or trying a fallback.
    pub(super) fn source_oriented_regularized_tangent_field_at_interior(
        &self,
        interior: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Arc<BezierAnalyticParallelTangentField2>>>> {
        let differential = self.differential()?;
        if self.data.source.primitive_tangent.get().is_none() {
            let Some(common_factor) = greatest_common_divisor_univariate_polynomials_exact(
                &differential.tangent_x,
                &differential.tangent_y,
            )?
            else {
                // Unavailable monic normalization does not prove absence of
                // a common factor. Keep the independent exact rank-one
                // fallback available and allow later queries to retry.
                return Ok(
                    match self.source_constant_tangent_field_at_interior(
                        differential,
                        interior,
                        policy,
                    )? {
                        Classification::Decided(Some(field)) => {
                            Classification::Decided(Some(field))
                        }
                        Classification::Decided(None) => {
                            Classification::Uncertain(UncertaintyReason::Unsupported)
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    },
                );
            };
            let primitive = if common_factor.len() <= 1 {
                None
            } else {
                let (Some(x), Some(y)) = (
                    divide_univariate_polynomial_exact(&differential.tangent_x, &common_factor)?,
                    divide_univariate_polynomial_exact(&differential.tangent_y, &common_factor)?,
                ) else {
                    return Err(CurveError::Topology(
                        "source hodograph gcd did not divide both coordinates".into(),
                    ));
                };
                Some(BezierParallelPrimitiveTangent2 {
                    factor: common_factor,
                    field: Arc::new(BezierAnalyticParallelTangentField2 { x, y }),
                    reversed_field: OnceLock::new(),
                })
            };
            // Hypersolve's GCD and division certify all coefficients under
            // STRICT. Retain only that successful factorization evidence.
            let _ = self.data.source.primitive_tangent.set(primitive);
        }
        let Some(primitive) = self
            .data
            .source
            .primitive_tangent
            .get()
            .expect("successful source hodograph factorization was retained")
        else {
            return Ok(Classification::Decided(None));
        };
        let strict = policy.strict_counterpart();
        let field = match real_sign(&Real::eval_poly(&primitive.factor, interior), &strict) {
            Some(RealSign::Positive) => &primitive.field,
            Some(RealSign::Negative) => primitive.reversed_field.get_or_init(|| {
                let negative_one = Real::from(-1_i8);
                Arc::new(BezierAnalyticParallelTangentField2 {
                    x: polynomial_scale(&primitive.field.x, &negative_one),
                    y: polynomial_scale(&primitive.field.y, &negative_one),
                })
            }),
            Some(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "regular source branch interior remained singular".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        Ok(Classification::Decided(Some(Arc::clone(field))))
    }

    /// Recovers a constant oriented tangent when monic hodograph GCD
    /// normalization alone is unsupported.
    ///
    /// A coefficient may have unresolved zero status even though the two
    /// tangent polynomials have exact rank one. One nonzero interior tangent
    /// supplies a scale-free direction; every polynomial coefficient must
    /// then replay with zero cross product under STRICT. This certifies a line
    /// image without assuming that the unresolved coefficient is nonzero and
    /// without using approximate construction evidence.
    pub(super) fn source_constant_tangent_field_at_interior(
        &self,
        differential: &BezierParallelDifferential2,
        interior: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Arc<BezierAnalyticParallelTangentField2>>>> {
        let strict = policy.strict_counterpart();
        let tangent_x = Real::eval_poly(&differential.tangent_x, interior);
        let tangent_y = Real::eval_poly(&differential.tangent_y, interior);
        let tangent_x_sign = real_sign(&tangent_x, &strict);
        let tangent_y_sign = real_sign(&tangent_y, &strict);
        let (direction_x, direction_y) = match (tangent_x_sign, tangent_y_sign) {
            (Some(sign @ (RealSign::Positive | RealSign::Negative)), _) => {
                let orientation = if sign == RealSign::Positive {
                    Real::one()
                } else {
                    Real::from(-1_i8)
                };
                let ratio = (tangent_y / &tangent_x)?;
                (orientation.clone(), orientation * ratio)
            }
            (_, Some(sign @ (RealSign::Positive | RealSign::Negative))) => {
                let orientation = if sign == RealSign::Positive {
                    Real::one()
                } else {
                    Real::from(-1_i8)
                };
                let ratio = (tangent_x / &tangent_y)?;
                (orientation.clone() * ratio, orientation)
            }
            (Some(RealSign::Zero), Some(RealSign::Zero)) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            _ => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let cross = polynomial_subtract(
            &polynomial_scale(&differential.tangent_x, &direction_y),
            &polynomial_scale(&differential.tangent_y, &direction_x),
        );
        for coefficient in cross {
            match real_sign(&coefficient, &strict) {
                Some(RealSign::Zero) => {}
                Some(RealSign::Positive | RealSign::Negative) => {
                    return Ok(Classification::Decided(None));
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "analytic-parallel-regularized-tangent",
            "constant-direction-rank",
        );
        Ok(Classification::Decided(Some(Arc::new(
            BezierAnalyticParallelTangentField2 {
                x: vec![direction_x],
                y: vec![direction_y],
            },
        ))))
    }

    /// Certifies whether two retained ranges of this parameterized source use
    /// the same one-sided unit-normal sheet.
    ///
    /// Across a source cusp, equal source parameters do not identify equal
    /// parallel points: cancelling the common hodograph factor yields
    /// opposite oriented frames on branches where that factor changes sign.
    /// Arrangement contact deduplication uses this compact certificate before
    /// treating shared carrier/parameter provenance as shared point evidence.
    pub(crate) fn regular_source_ranges_share_normal_sheet(
        &self,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let first = decided!(
            self.source_oriented_regularized_tangent_field(
                &CurveParameterRange2::from_bezier_range(first_range.clone()),
                policy,
            )?,
            Ok
        );
        let second = decided!(
            self.source_oriented_regularized_tangent_field(
                &CurveParameterRange2::from_bezier_range(second_range.clone()),
                policy,
            )?,
            Ok
        );
        Ok(match (first, second) {
            (None, None) => Classification::Decided(true),
            (Some(first), Some(second)) => Classification::Decided(first == second),
            (None, Some(_)) | (Some(_), None) => {
                Classification::Uncertain(UncertaintyReason::Boundary)
            }
        })
    }

    /// Constructs a point and an oriented unit-tangent support on one regular
    /// source branch, including its finite one-sided stationary endpoint.
    ///
    /// Cancelling the exact common hodograph factor and retaining its branch
    /// sign preserves the selected source normal. The parameter keeps its native,
    /// selected-fiber or recursive authority; no global root projection is needed.
    /// The source weight and primitive speed must be nonzero at the contact.
    ///
    /// The point uses this parallel's distance, while the tangent is anchored
    /// on `tangent_anchor` in the same source chart. Its direction is relative
    /// to the increasing source tangent, before any parallel derivative scale.
    pub(crate) fn regular_source_point_and_tangent_support(
        &self,
        tangent_anchor: &Self,
        parameter: &CurveParameter2,
        range: &CurveParameterRange2,
        tangent_direction: RealSign,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(CurvePoint2, BezierAlgebraicChord2)>> {
        debug_assert!(triomphe::Arc::ptr_eq(
            &self.data.source,
            &tangent_anchor.data.source
        ));
        if tangent_direction == RealSign::Zero {
            return Err(CurveError::Topology(
                "regular source tangent direction was zero".into(),
            ));
        }
        let strict = policy.strict_counterpart();
        if let Some(weight) = self.source_power_basis()?.weight {
            match parameter.polynomial_sign(weight, &strict)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let frame = decided!(
            self.source_oriented_regularized_tangent_field(range, &strict)?,
            Ok
        );
        let (x, y) = match &frame {
            Some(frame) => (&frame.x, &frame.y),
            None => {
                let differential = self.differential()?;
                (&differential.tangent_x, &differential.tangent_y)
            }
        };
        let speed_squared = polynomial_add(&polynomial_multiply(x, x), &polynomial_multiply(y, y));
        match parameter.polynomial_sign(&speed_squared, &strict)? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "regular source frame had negative squared speed".into(),
                ));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let retain = |parallel: &Self, tangent_distance| -> CurveResult<_> {
            let Some(point) =
                BezierAnalyticParallelPoint2::new_with_region_parameter_and_frame_tangent(
                    parallel.clone(),
                    parameter,
                    frame.clone(),
                    tangent_distance,
                    policy,
                )
            else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            Ok(match point.represented_point(policy)? {
                Classification::Decided(Some(point)) => {
                    Classification::Decided(CurvePoint2::from(point))
                }
                Classification::Decided(None) => Classification::Decided(CurvePoint2::from(point)),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            })
        };
        let point = decided!(retain(self, Real::zero())?, Ok);
        let anchor = if self.distance() == tangent_anchor.distance() {
            point.clone()
        } else {
            decided!(retain(tangent_anchor, Real::zero())?, Ok)
        };
        let support = match retain(
            tangent_anchor,
            match tangent_direction {
                RealSign::Positive => Real::one(),
                RealSign::Negative => -Real::one(),
                RealSign::Zero => unreachable!("zero tangent direction returned above"),
            },
        )? {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let tangent = decided!(
            BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                anchor, support, policy,
            )?,
            Ok
        );
        Ok(Classification::Decided((point, tangent)))
    }

    /// Tests the original source tangent at a retained parameter without
    /// materializing its coordinates or replacing its scalar authority.
    pub(crate) fn source_tangent_nonzero_at(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let speed = parallel_speed_squared_polynomial(self.differential()?)?;
        Ok(
            match parameter.polynomial_sign(&speed, &policy.strict_counterpart())? {
                Classification::Decided(RealSign::Positive) => Classification::Decided(true),
                Classification::Decided(RealSign::Zero) => Classification::Decided(false),
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "source tangent had negative squared speed".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Retains a point on one certified regular carrier range without
    /// projecting selected-fiber or recursive-projective endpoints into a
    /// global parameter polynomial.
    pub(crate) fn point_evidence_on_regular_range(
        &self,
        parameter: &CurveParameter2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurvePoint2>> {
        policy.strict_predicate_pass(|| {
            let strict = policy;
            let interior = decided!(range.strict_interior_scalar(strict)?, Ok);
            let frame = decided!(
                self.source_oriented_regularized_tangent_field_at_interior(&interior, strict)?,
                Ok
            );
            let Some(point) =
                BezierAnalyticParallelPoint2::new_with_region_parameter_and_frame_tangent(
                    self.clone(),
                    parameter,
                    frame,
                    Real::zero(),
                    policy,
                )
            else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            Ok(Classification::Decided(CurvePoint2::from(point)))
        })
    }

    /// Signs one represented vector crossed with, and dotted with, this
    /// parallel's increasing-parameter tangent at a retained parameter.
    ///
    /// The source tangent numerator supplies both linear forms; the exact
    /// parallel/source derivative-scale certificate then applies the common
    /// orientation factor. Each polynomial reuses the parameter's native,
    /// selected-fiber, or recursive authority without requiring a projected
    /// Bezier parameter. No normalized algebraic tangent is constructed.
    pub(crate) fn vector_tangent_cross_and_dot_signs(
        &self,
        parameter: &CurveParameter2,
        vector_x: &Real,
        vector_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(RealSign, RealSign)>> {
        self.vector_tangent_cross_and_dot_signs_with_tangent_field(
            parameter, vector_x, vector_y, None, None, policy,
        )
    }

    /// Signs a represented vector against this parallel's tangent on one
    /// certified regular source range.
    ///
    /// A retained source fragment can end at a stationary parameter.  Its
    /// authored hodograph then vanishes even though cancelling the exact
    /// common factor leaves a finite one-sided parallel tangent.  Reuse that
    /// source-oriented regularized field and replay the parallel/source derivative
    /// scale at the contact or its owned one-sided limit, for endpoint and algebraic
    /// contact predicates on the complete retained range.
    pub(crate) fn vector_tangent_cross_and_dot_signs_on_regular_range(
        &self,
        parameter: &CurveParameter2,
        vector_x: &Real,
        vector_y: &Real,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(RealSign, RealSign)>> {
        let strict = policy.strict_counterpart();
        let interior = decided!(range.strict_interior_scalar(&strict)?, Ok);
        let tangent_field = decided!(
            self.source_oriented_regularized_tangent_field_at_interior(&interior, &strict)?,
            Ok
        );
        let derivative_scale_sign = match self
            .parallel_derivative_scale_sign_on_regular_range(parameter, range, &strict)?
        {
            Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        self.vector_tangent_cross_and_dot_signs_with_tangent_field(
            parameter,
            vector_x,
            vector_y,
            tangent_field.as_deref(),
            Some(derivative_scale_sign),
            policy,
        )
    }

    /// Sign the vector cross and dot products against the selected hodograph and apply
    /// the parallel derivative orientation to both. A supplied nonzero scale sign avoids
    /// recomputation. A zero scale leaves the tangent undefined.
    pub(super) fn vector_tangent_cross_and_dot_signs_with_tangent_field(
        &self,
        parameter: &CurveParameter2,
        vector_x: &Real,
        vector_y: &Real,
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        derivative_scale_sign: Option<RealSign>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(RealSign, RealSign)>> {
        let differential = self.differential()?;
        let (tangent_x, tangent_y) = tangent_field
            .map(|field| (&field.x[..], &field.y[..]))
            .unwrap_or((&differential.tangent_x, &differential.tangent_y));
        let cross = polynomial_subtract(
            &polynomial_scale(tangent_y, vector_x),
            &polynomial_scale(tangent_x, vector_y),
        );
        let dot = polynomial_add(
            &polynomial_scale(tangent_x, vector_x),
            &polynomial_scale(tangent_y, vector_y),
        );
        let source_cross = decided!(parameter.polynomial_sign(&cross, policy)?, Ok);
        let source_dot = decided!(parameter.polynomial_sign(&dot, policy)?, Ok);
        let scale = match derivative_scale_sign {
            Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            None => match self.parallel_derivative_scale_sign(parameter, policy)? {
                Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
        };
        Ok(Classification::Decided((
            product_sign(source_cross, scale),
            product_sign(source_dot, scale),
        )))
    }

    /// Signs `cross_scale * (vector x T_source) + dot_scale *
    /// (vector dot T_source)` at one retained source parameter.
    ///
    /// Both products are linear forms in the same homogeneous source
    /// tangent, so combining their coefficients before evaluation is the
    /// smallest exact predicate. Unlike [`Self::vector_tangent_cross_and_dot_signs`],
    /// this intentionally does not apply the parallel derivative scale.
    pub(crate) fn vector_source_tangent_cross_dot_linear_combination_sign(
        &self,
        parameter: &CurveParameter2,
        vector_x: &Real,
        vector_y: &Real,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let differential = self.differential()?;
        let coefficient_x = dot_scale * vector_x - cross_scale * vector_y;
        let coefficient_y = cross_scale * vector_x + dot_scale * vector_y;
        parameter.polynomial_sign(
            &polynomial_add(
                &polynomial_scale(&differential.tangent_x, &coefficient_x),
                &polynomial_scale(&differential.tangent_y, &coefficient_y),
            ),
            policy,
        )
    }

    /// Returns the source-speed sign when two parallel queries retain the
    /// identical source and parameter evidence. In that structural case their
    /// source-tangent cross is exactly zero and their dot product is this
    /// nonnegative squared speed; no bivariate parameter-pair predicate is
    /// needed.
    pub(super) fn shared_source_parameter_speed_sign(
        &self,
        parameter: &BezierParameter2,
        other: &Self,
        other_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RealSign>>> {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "parallel-shared-source-parameter",
            match (
                self.source() == other.source(),
                self.source().is_reversal_of(other.source()),
                parameter == other_parameter,
            ) {
                (true, _, true) => "same-source-same-parameter",
                (true, _, false) => "same-source-distinct-representation",
                (false, true, _) => "reversed-source",
                (false, false, _) => "different-source",
            },
        );
        if self.source() != other.source() || parameter != other_parameter {
            return Ok(None);
        }
        let speed_squared = parallel_speed_squared_polynomial(self.differential()?)?;
        signed_coefficients_at_parameter(&speed_squared, parameter, policy).map(Some)
    }

    /// Signs the two retained source-tangent bilinear forms without
    /// constructing either algebraic vector.
    ///
    /// Offset traversal applies its derivative-scale and reversal factors at
    /// the caller. Keeping this primitive on source tangents lets two
    /// independently promoted selected-fiber endpoints reuse the general
    /// parameter-pair predicate authority.
    pub(crate) fn source_tangent_pair_cross_and_dot_signs(
        &self,
        parameter: &BezierParameter2,
        other: &Self,
        other_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(RealSign, RealSign)>> {
        if let Some(speed) =
            self.shared_source_parameter_speed_sign(parameter, other, other_parameter, policy)?
        {
            return Ok(match speed {
                Classification::Decided(RealSign::Positive) => {
                    Classification::Decided((RealSign::Zero, RealSign::Positive))
                }
                Classification::Decided(RealSign::Zero) => {
                    Classification::Decided((RealSign::Zero, RealSign::Zero))
                }
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "Bezier source tangent squared norm was certified negative".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        let first = self.differential()?;
        let second = other.differential()?;
        let cross = bivariate_subtract(
            &bivariate_outer_product(&first.tangent_x, &second.tangent_y)?,
            &bivariate_outer_product(&first.tangent_y, &second.tangent_x)?,
        );
        let dot = bivariate_add(
            &bivariate_outer_product(&first.tangent_x, &second.tangent_x)?,
            &bivariate_outer_product(&first.tangent_y, &second.tangent_y)?,
        );
        let cross = decided!(
            signed_bivariate_at_parameter_pair(&cross, parameter, other_parameter, policy)?,
            Ok
        );
        let dot = decided!(
            signed_bivariate_at_parameter_pair(&dot, parameter, other_parameter, policy)?,
            Ok
        );
        Ok(Classification::Decided((cross, dot)))
    }

    /// Signs one linear combination of the cross and dot products of two
    /// retained source tangents. Both normalized tangent products share the
    /// same positive denominator, so the homogeneous source numerators are a
    /// complete exact authority even when each parameter is algebraic.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn source_tangent_pair_cross_dot_linear_combination_sign(
        &self,
        parameter: &BezierParameter2,
        other: &Self,
        other_parameter: &BezierParameter2,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        if let Some(speed) =
            self.shared_source_parameter_speed_sign(parameter, other, other_parameter, policy)?
        {
            return Ok(match speed {
                Classification::Decided(RealSign::Positive) => real_sign(dot_scale, policy).map_or(
                    Classification::Uncertain(UncertaintyReason::RealSign),
                    Classification::Decided,
                ),
                Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "Bezier source tangent squared norm was certified negative".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        let first = self.differential()?;
        let second = other.differential()?;
        let cross = bivariate_subtract(
            &bivariate_outer_product(&first.tangent_x, &second.tangent_y)?,
            &bivariate_outer_product(&first.tangent_y, &second.tangent_x)?,
        );
        let dot = bivariate_add(
            &bivariate_outer_product(&first.tangent_x, &second.tangent_x)?,
            &bivariate_outer_product(&first.tangent_y, &second.tangent_y)?,
        );
        let expression = bivariate_add(
            &bivariate_scale(cross, cross_scale),
            &bivariate_scale(dot, dot_scale),
        );
        signed_bivariate_at_parameter_pair(&expression, parameter, other_parameter, policy)
    }

    /// Returns the same exact parallel image with traversal direction reversed.
    ///
    /// Reversal flips the source tangent and therefore its left normal. The
    /// signed distance is negated so this carrier still traces the original
    /// parallel image, now from end to start.
    /// Refused controls, proofs or parallel records return
    /// [`CurveError::StorageUnavailable`]. Scalar negation can still allocate.
    pub fn reversed(&self) -> CurveResult<Self> {
        Self::from_source(self.source().reversed()?, -self.distance().clone())
    }

    /// Applies a certified planar similarity without materializing a finite
    /// approximation of this analytic parallel.
    ///
    /// Uniform scale multiplies the signed normal distance.  Reflection also
    /// reverses the transformed source's left normal, so it negates that
    /// distance.  The parameter and traversal direction remain unchanged.
    /// Refusal of a transformed parallel record returns a storage error.
    pub fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        let mut distance = self.distance() * transform.scale();
        if transform.reverses_orientation() {
            distance = -distance;
        }
        Self::from_source(self.source().transform_similarity(transform)?, distance)
    }

    /// Splits this exact parallel at one represented interior parameter.
    ///
    /// The two returned carriers use local `[0, 1]` parameters and retain the
    /// same signed left distance. Endpoint splits are rejected as boundaries
    /// because they would create a zero-width span. A parameter proved outside
    /// the unit interval is invalid. An unresolved comparison blocks the split.
    /// If either child record is refused, storage blocks the entire split.
    pub fn split_at_exact(&self, parameter: &Real) -> crate::ExactCurveResult<(Self, Self)> {
        self.split_at_exact_with_policy(parameter, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::AnalyticParallel,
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
        match strict_interior_unit_parameter(parameter, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let (left, right) = decided!(self.source().split_at_exact(parameter, policy)?, Ok);
        Ok(Classification::Decided((
            Self::from_source(left, self.distance().clone())?,
            Self::from_source(right, self.distance().clone())?,
        )))
    }

    /// Restricts this exact parallel to an ordered, nonempty represented range.
    ///
    /// The returned carrier is reparameterized to `[0, 1]` and retains the
    /// source orientation and signed left distance. A proved exterior endpoint or
    /// reversed range is invalid. Equal endpoints block on the boundary, and an
    /// unresolved endpoint comparison blocks on ordering. Storage refusal
    /// while constructing the restricted parallel blocks publication.
    pub fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
    ) -> crate::ExactCurveResult<Self> {
        self.subcurve_between_exact_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::AnalyticParallel,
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
        for parameter in [start, end] {
            match in_closed_unit_interval(parameter, policy) {
                Some(true) => {}
                Some(false) => return Err(CurveError::InvalidCurveRange),
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            }
        }
        match compare_reals(start, end, policy) {
            Some(std::cmp::Ordering::Less) => {}
            Some(std::cmp::Ordering::Equal) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(std::cmp::Ordering::Greater) => return Err(CurveError::InvalidCurveRange),
            None => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
        }
        let source = decided!(
            self.source().subcurve_between_exact(start, end, policy)?,
            Ok
        );
        Self::from_source(source, self.distance().clone()).map(Classification::Decided)
    }

    /// Returns a conservative exact box for every defined point of this parallel.
    ///
    /// A unit normal changes either source coordinate by at most `|distance|`,
    /// so expanding a certified source box by that amount is exact broad-phase
    /// evidence without sampling the parallel or materializing a finite curve.
    /// A refused source hull or expanded corner blocks the enclosure.
    pub fn conservative_bounds(&self) -> CurveResult<Classification<Aabb2>> {
        Ok(crate::policy::classify_with_work(|| {
            let source = decided!(self.source().certified_bounds());
            source.expanded_by(&self.distance().abs())
        }))
    }

    /// Bounds this analytic parallel over one represented source-parameter
    /// interval for certified finite projection.
    ///
    /// Unlike the broad-phase whole-source envelope, interval evaluation of
    /// the normalized tangent converges as the parameter interval shrinks.
    /// This lets the explicit lossy adapter honor its chord-error budget
    /// without sampling topology or fitting a replacement curve.
    pub(crate) fn finite_projection_bounds_over_parameter_interval(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        // The retained fragment owns its finite domain, which may extend
        // beyond the authored unit chart. Power-basis interval evaluation
        // remains valid there and checks the denominator and normal enclosure.
        if !matches!(
            compare_reals(start, end, policy),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        }
        analytic_parallel_point_bounds_over_interval(
            self,
            &RealInterval {
                lower: start.clone(),
                upper: end.clone(),
            },
            &Real::zero(),
            &Real::zero(),
            &Real::zero(),
        )
    }

    /// Enclose the unshifted point of this parallel at a retained Bézier cut. Pass the
    /// refinement depth to the point bounds kernel and preserve its uncertainty.
    pub(crate) fn point_bounds_at_parameter(
        &self,
        parameter: &BezierParameter2,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        analytic_parallel_point_bounds_refined(
            self,
            parameter,
            &Real::zero(),
            &Real::zero(),
            &Real::zero(),
            refinement_steps,
            policy,
        )
    }

    /// Returns complete exact point incidence on the requested finite range.
    ///
    /// Roots remain in the original support chart, including exterior and
    /// selected endpoint ranges. A vanishing source weight anywhere on the finite
    /// range yields boundary uncertainty. Zero displacement needs no source normal.
    ///
    /// For a rational source `P=(X/W,Y/W)` with homogeneous tangent numerator
    /// `H`, a point `C` lies on one of the two unsigned parallels exactly when
    /// `(CW-(X,Y)) dot H = 0` and
    /// `|CW-(X,Y)|^2-d^2 W^2 = 0`. Their polynomial GCD supplies every real
    /// candidate. The sign of
    /// `(CW-(X,Y)) dot rotate90(H) * W * d` then removes the opposite normal
    /// branch without evaluating an approximate square root. Polynomial curves
    /// are the `W=1` specialization.
    pub(crate) fn point_incidence(
        &self,
        point: &Point2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        self.point_incidence_in_domain(point, CurveParameterDomain2::new(range, None), policy)
    }

    /// Search the finite range and any caller-supplied incident ray. For nonzero
    /// displacement, use the source hodograph to select the signed normal sheet.
    pub(super) fn point_incidence_in_domain(
        &self,
        point: &Point2,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        self.point_incidence_with_tangent_field(point, domain, None, policy)
    }

    /// Check the finite weight guard before solving for the source parameters.
    /// At zero displacement solve coordinate equality. Otherwise use the supplied
    /// oriented tangent field (or the original hodograph) to filter unsigned
    /// candidates by regularity and signed normal side.
    pub(super) fn point_incidence_with_tangent_field(
        &self,
        point: &Point2,
        domain: CurveParameterDomain2<'_>,
        frame: Option<&BezierAnalyticParallelTangentField2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        let distance_sign = match real_sign(self.distance(), policy) {
            Some(sign) => sign,
            None => {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            }
        };
        let source = self.source_power_basis()?;

        if let Some(weight) = source.weight {
            match polynomial_is_nonzero_on_parameter_range(weight, domain.finite, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }

        let weighted_target = |coordinate: &Real| match source.weight {
            Some(weight) => polynomial_scale(weight, coordinate),
            None => vec![coordinate.clone()],
        };
        let delta_x = polynomial_subtract(&weighted_target(point.x()), source.x_numerator);
        let delta_y = polynomial_subtract(&weighted_target(point.y()), source.y_numerator);
        if distance_sign == RealSign::Zero {
            return common_polynomial_roots(delta_x, delta_y, domain, policy);
        }

        let (tangent_x, tangent_y) = match frame {
            Some(frame) => (frame.x.as_slice(), frame.y.as_slice()),
            None => {
                let differential = self.differential()?;
                (
                    differential.tangent_x.as_slice(),
                    differential.tangent_y.as_slice(),
                )
            }
        };
        let speed_squared = polynomial_add(
            &polynomial_multiply(tangent_x, tangent_x),
            &polynomial_multiply(tangent_y, tangent_y),
        );
        let orthogonality = polynomial_add(
            &polynomial_multiply(&delta_x, tangent_x),
            &polynomial_multiply(&delta_y, tangent_y),
        );
        let weighted_distance = match source.weight {
            Some(weight) => polynomial_scale(weight, self.distance()),
            None => vec![self.distance().clone()],
        };
        let distance_relation = polynomial_subtract(
            &polynomial_add(
                &polynomial_multiply(&delta_x, &delta_x),
                &polynomial_multiply(&delta_y, &delta_y),
            ),
            &polynomial_multiply(&weighted_distance, &weighted_distance),
        );
        let incidence = decided!(
            common_polynomial_roots(orthogonality, distance_relation, domain, policy)?,
            Ok
        );

        if matches!(&incidence, BezierParallelIncidence2::Parameters(roots) if roots.is_empty()) {
            return Ok(Classification::Decided(incidence));
        }

        let orientation = polynomial_subtract(
            &polynomial_multiply(&delta_y, tangent_x),
            &polynomial_multiply(&delta_x, tangent_y),
        );
        let orientation = match source.weight {
            Some(weight) => polynomial_multiply(&orientation, weight),
            None => orientation,
        };
        let branch = match polynomial_from_coefficients(
            polynomial_scale(&orientation, self.distance()),
            policy,
        )? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };

        match incidence {
            BezierParallelIncidence2::EntireCurve => {
                // A complete matching domain needs a normal everywhere.
                // Isolated contacts below only need their own regular frame;
                // unrelated stationary source parameters cannot exclude them.
                match polynomial_is_nonzero_on_parameter_range(
                    &speed_squared,
                    domain.finite,
                    policy,
                )? {
                    Classification::Decided(true) => (),
                    Classification::Decided(false) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                match polynomial_roots_in_parameter_domain(&branch, domain, policy)? {
                    Classification::Decided(roots) if roots.is_empty() => {}
                    Classification::Decided(_) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                match domain
                    .finite
                    .start()
                    .polynomial_sign(branch.coefficients(), policy)?
                {
                    Classification::Decided(RealSign::Positive) => Ok(Classification::Decided(
                        BezierParallelIncidence2::EntireCurve,
                    )),
                    Classification::Decided(RealSign::Negative) => Ok(Classification::Decided(
                        BezierParallelIncidence2::Parameters(Vec::new()),
                    )),
                    Classification::Decided(RealSign::Zero) => {
                        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                }
            }
            BezierParallelIncidence2::Parameters(candidates) => {
                let mut retained = Vec::with_capacity(candidates.len());
                for candidate in candidates {
                    match signed_coefficients_at_parameter(&speed_squared, &candidate, policy)? {
                        Classification::Decided(RealSign::Positive) => (),
                        Classification::Decided(RealSign::Zero) => {
                            // A one-sided normal can survive a stationary
                            // source parameter. Its absence needs more proof.
                            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                        }
                        Classification::Decided(RealSign::Negative) => {
                            return Err(CurveError::Topology(
                                "a parallel source had negative squared speed".into(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                    match signed_coefficients_at_parameter(
                        branch.coefficients(),
                        &candidate,
                        policy,
                    )? {
                        Classification::Decided(RealSign::Positive) => retained.push(candidate),
                        Classification::Decided(RealSign::Negative) => {}
                        Classification::Decided(RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "parallel branch vanished at a regular nonzero-distance incidence"
                                    .to_owned(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Ok(Classification::Decided(
                    BezierParallelIncidence2::Parameters(retained),
                ))
            }
        }
    }

    /// Classifies whether `point` belongs to this parallel's finite range.
    pub fn contains_point(
        &self,
        point: &Point2,
        range: &CurveParameterRange2,
    ) -> crate::ExactCurveResult<bool> {
        self.contains_point_with_policy(point, range, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::AnalyticParallel,
                    value,
                )
            })
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        Ok(self
            .point_incidence(point, range, policy)?
            .map(|incidence| match incidence {
                BezierParallelIncidence2::EntireCurve => true,
                BezierParallelIncidence2::Parameters(parameters) => !parameters.is_empty(),
            }))
    }

    /// Classifies a retained algebraic point on the consumed finite parallel
    /// and, when supplied, its certified regular incident continuation.
    /// The point's selected field becomes the query axis of the
    /// existing exact parallel fiber system; the parallel itself remains an
    /// unevaluated normal-offset carrier.
    pub(crate) fn contains_point_evidence(
        &self,
        point: &CurvePoint2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        Ok(self
            .visit_point_incidence_evidence(point, range, incident, false, policy, &mut |_| {
                ControlFlow::Break(())
            })?
            .map(|flow| flow.is_break()))
    }

    /// Visits borrowed exact point-incidence evidence without rebuilding or
    /// copying retained root handles. A collecting caller clones its witnesses.
    /// `Some(parameter)` is a certified isolated contact; `None` denotes the
    /// entire queried domain. `Break` stops at the first requested witness.
    ///
    /// A continuing visitor may see a parameter again when independent proof
    /// routes overlap. Only `Decided(Continue(()))` proves a complete visit;
    /// uncertainty leaves certified witnesses but does not prove exhaustiveness.
    /// `regular_domain` selects the normal of an owned regular source cell,
    /// including its one-sided endpoint limits. A nonzero offset requires its
    /// extension to stay on the selected source-normal sheet. A known zero
    /// displacement uses the source coordinates within the supplied barriers.
    pub(crate) fn visit_point_incidence_evidence(
        &self,
        point: &CurvePoint2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        regular_domain: bool,
        policy: &CurveContext,
        visitor: &mut impl FnMut(Option<&CurveParameter2>) -> ControlFlow<()>,
    ) -> CurveResult<Classification<ControlFlow<()>>> {
        let expanded = match incident
            .map(|incident| incident.expanded_range(range, policy))
            .transpose()?
        {
            Some(Classification::Decided(range)) => Some(range),
            Some(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            None => None,
        };
        let domain = CurveParameterDomain2::new(
            expanded.as_ref().unwrap_or(range),
            incident.map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let frame = || {
            if regular_domain {
                self.source_tangent_field_for_offset_incidence(domain, policy)
            } else {
                Ok(Classification::Decided(None))
            }
        };
        let retained = |point: &CurvePoint2, visitor: &mut _| {
            let frame = decided!(frame()?, Ok);
            BezierParallelPointQuery2 {
                parallel: self,
                range,
                frame: frame.as_deref(),
            }
            .visit_point_parameters(point, incident, domain, policy, visitor)
        };
        let CurvePoint2(CurvePointData2::Algebraic(point)) = point else {
            return match point {
                CurvePoint2(CurvePointData2::Polynomial(_) | CurvePointData2::RationalImage(_)) => {
                    retained(point, visitor)
                }
                CurvePoint2(CurvePointData2::Endpoint(endpoint)) => {
                    match endpoint.resolve(policy)? {
                        Classification::Decided(Some(point)) => self
                            .visit_point_incidence_evidence(
                                &point,
                                range,
                                incident,
                                regular_domain,
                                policy,
                                visitor,
                            ),
                        Classification::Decided(None) => {
                            Ok(Classification::Uncertain(UncertaintyReason::RealSign))
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    }
                }
                CurvePoint2(CurvePointData2::Exact(point)) => {
                    let frame = decided!(frame()?, Ok);
                    self.point_incidence_with_tangent_field(point, domain, frame.as_deref(), policy)
                        .map(|result| {
                            result.map(|incidence| match incidence {
                                BezierParallelIncidence2::EntireCurve => visitor(None),
                                BezierParallelIncidence2::Parameters(parameters) => {
                                    for parameter in parameters {
                                        let parameter = CurveParameter2::from(parameter);
                                        if let stop @ ControlFlow::Break(()) =
                                            visitor(Some(&parameter))
                                        {
                                            return stop;
                                        }
                                    }
                                    ControlFlow::Continue(())
                                }
                            })
                        })
                }
                CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
                    return match point.predicate_point_evidence(policy)? {
                        Classification::Decided(Some(point)) => self
                            .visit_point_incidence_evidence(
                                &point,
                                range,
                                incident,
                                regular_domain,
                                policy,
                                visitor,
                            ),
                        // The optional Cartesian view is not the point's
                        // domain. Its source parameter and positive speed
                        // already share a retained field with exact replay.
                        Classification::Decided(None) => {
                            retained(&CurvePoint2::from(point.clone()), visitor)
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    };
                }
                CurvePoint2(CurvePointData2::Similarity(point)) => {
                    return match point.predicate_point_evidence(policy)? {
                        Classification::Decided(Some(point)) => self
                            .visit_point_incidence_evidence(
                                &point,
                                range,
                                incident,
                                regular_domain,
                                policy,
                                visitor,
                            ),
                        Classification::Decided(None) => {
                            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    };
                }
                CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => point
                    .visit_incidence_on_parallel(
                        self,
                        range,
                        incident,
                        regular_domain,
                        policy,
                        visitor,
                    ),
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => {
                    retained(point, visitor)
                }
                CurvePoint2(CurvePointData2::Algebraic(_)) => unreachable!(),
            };
        };
        let point = decided!(point.predicate_evaluator(policy)?, Ok);
        retained(&CurvePoint2::from(point.point_image().clone()), visitor)
    }

    /// Clear the squared source weight in the circle equation and construct its
    /// parameter polynomial. An identically zero equation has no isolated root list and
    /// returns boundary uncertainty. Callers must check poles.
    pub(super) fn source_circle_polynomial(
        &self,
        center: &Point2,
        radius_squared: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameterPolynomial>> {
        let source = self.source_power_basis()?;
        let weight = source
            .weight
            .map_or_else(|| vec![Real::one()], ToOwned::to_owned);
        let delta_x =
            polynomial_subtract(source.x_numerator, &polynomial_scale(&weight, center.x()));
        let delta_y =
            polynomial_subtract(source.y_numerator, &polynomial_scale(&weight, center.y()));
        let incidence = polynomial_subtract(
            &polynomial_add(
                &polynomial_multiply(&delta_x, &delta_x),
                &polynomial_multiply(&delta_y, &delta_y),
            ),
            &polynomial_scale(&polynomial_multiply(&weight, &weight), radius_squared),
        );
        match polynomial_from_coefficients(incidence, policy)? {
            Classification::Decided(Some(polynomial)) => Ok(Classification::Decided(polynomial)),
            Classification::Decided(None) => {
                Ok(Classification::Uncertain(UncertaintyReason::Boundary))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Solves source-curve circle incidence on the complete finite source
    /// domain without imposing analytic-parallel tangent regularity.
    pub(crate) fn source_circle_incidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        let source = self.source_power_basis()?;
        if let Some(weight) = source.weight {
            match polynomial_is_nonzero_on_parameter_range(weight, range, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let incidence = decided!(
            self.source_circle_polynomial(center, radius_squared, policy)?,
            Ok
        );
        CurveParameterDomain2::new(range, None).finite_roots(&incidence, policy)
    }

    /// Solves source-curve circle incidence on the finite component of one
    /// incident exterior parameter ray.
    ///
    /// The first rational weight zero is a projective pole barrier: roots at
    /// or beyond it do not belong to the endpoint's connected affine support.
    /// Polynomial sources have no barrier. This is the shared exterior-domain
    /// authority used by exact chamfer setback construction.
    pub(crate) fn source_circle_incidence_on_incident_ray(
        &self,
        center: &Point2,
        radius_squared: &Real,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        let incidence = decided!(
            self.source_circle_polynomial(center, radius_squared, policy)?,
            Ok
        );
        let candidates = decided!(
            incidence.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
            Ok
        );

        let source = self.source_power_basis()?;
        let weight = if let Some(weight) = source.weight {
            match polynomial_from_coefficients(weight.to_vec(), policy)? {
                Classification::Decided(Some(weight)) => Some(weight),
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        } else {
            None
        };
        let barrier = if let Some(weight) = weight.as_ref() {
            match weight.isolate_incident_ray_roots_with_policy(anchor, direction, policy)? {
                Classification::Decided(roots) => roots.into_iter().next(),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        } else {
            None
        };

        let mut retained = Vec::with_capacity(candidates.len());
        for candidate in candidates {
            if let Some(barrier) = barrier.as_ref() {
                let ordering = decided!(
                    candidate.cmp_by_refinement_with_policy(barrier, policy)?,
                    Ok
                );
                let before_barrier = match direction {
                    BezierParameterRayDirection2::Decreasing => {
                        ordering == std::cmp::Ordering::Greater
                    }
                    BezierParameterRayDirection2::Increasing => {
                        ordering == std::cmp::Ordering::Less
                    }
                };
                if !before_barrier {
                    continue;
                }
            }
            if let Some(weight) = weight.as_ref() {
                match signed_coefficients_at_parameter(weight.coefficients(), &candidate, policy)? {
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                    Classification::Decided(RealSign::Zero) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            retained.push(candidate);
        }
        Ok(Classification::Decided(retained))
    }

    /// Returns the first source pole or source-speed zero on one endpoint ray.
    /// A stationary anchor is already a speed barrier and owns an empty
    /// extension. Otherwise the open ray stops before its first barrier.
    pub(crate) fn incident_ray_regular_barrier(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        regular_incident_ray_barrier_from_polynomials(
            source.weight,
            &speed_squared,
            anchor,
            direction,
            policy,
        )
    }

    /// Builds one regular extension domain from a finite scalar endpoint.
    /// Ordinary algebraic roots and retained selected/recursive scalars keep
    /// their native regularity proofs. Any endpoint-to-anchor bridge remains
    /// part of the domain; no approximate value selects the incident chart.
    pub(crate) fn incident_domain_from_parameter(
        &self,
        endpoint: &CurveParameter2,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidentDomain2>> {
        let anchor = if let Some(BezierParameter2::Exact(value)) = endpoint.as_bezier_parameter() {
            BezierIncidentRayAnchor2 {
                adjacent_interval: None,
                represented_anchor: value.clone(),
            }
        } else {
            if endpoint.as_bezier_parameter().is_none() && !endpoint.is_retained_scalar() {
                return Err(CurveError::Topology(
                    "a parallel incident domain requires a finite scalar endpoint".into(),
                ));
            }
            let source = self.source_power_basis()?;
            let differential = self.differential()?;
            let speed_squared = parallel_speed_squared_polynomial(differential)?;
            let anchor = if let Some(BezierParameter2::Algebraic(endpoint)) =
                endpoint.as_bezier_parameter()
            {
                algebraic_incident_ray_regular_anchor_from_polynomials(
                    source.weight,
                    &speed_squared,
                    endpoint,
                    direction,
                )
            } else {
                retained_incident_ray_regular_anchor_from_polynomials(
                    source.weight,
                    &speed_squared,
                    endpoint,
                    direction,
                    policy,
                )
            };
            decided!(anchor?, Ok)
        };
        let barrier = decided!(
            self.incident_ray_regular_barrier(&anchor.represented_anchor, direction, policy,)?,
            Ok
        );
        Ok(Classification::Decided(BezierParallelIncidentDomain2 {
            endpoint: endpoint.clone(),
            bridge: anchor.adjacent_interval,
            anchor: anchor.represented_anchor,
            direction,
            barrier,
        }))
    }

    /// A parallel of an affine parameterization differs from its source only
    /// by a constant normal translation, so its parameter speed is constant.
    /// Return the exact `setback / speed` parameter displacement; general
    /// nonlinear carriers deliberately decline this fast path.
    pub(super) fn affine_fixed_distance_parameter_delta(
        &self,
        setback: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let source = self.source_power_basis()?;
        let structurally_affine = |coefficients: &[Real]| {
            coefficients
                .iter()
                .skip(2)
                .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
        };
        if !structurally_affine(source.x_numerator) || !structurally_affine(source.y_numerator) {
            return Ok(Classification::Decided(None));
        }
        let weight = match source.weight {
            None => Real::one(),
            Some(weight)
                if weight
                    .iter()
                    .skip(1)
                    .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero) =>
            {
                let Some(weight) = weight.first() else {
                    return Err(CurveError::Topology(
                        "an affine rational source had no weight coefficient".into(),
                    ));
                };
                match policy.strict_predicate_pass(|| real_sign(weight, policy)) {
                    Some(RealSign::Positive | RealSign::Negative) => weight.clone(),
                    Some(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    None => {
                        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                    }
                }
            }
            Some(_) => return Ok(Classification::Decided(None)),
        };
        let derivative = |coefficients: &[Real]| -> CurveResult<Real> {
            (coefficients.get(1).cloned().unwrap_or_else(Real::zero) / &weight).map_err(Into::into)
        };
        let derivative_x = derivative(source.x_numerator)?;
        let derivative_y = derivative(source.y_numerator)?;
        let speed_squared = &derivative_x * &derivative_x + &derivative_y * &derivative_y;
        match policy.strict_predicate_pass(|| real_sign(&speed_squared, policy)) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "an affine parallel source had negative squared speed".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let speed = speed_squared.sqrt()?;
        Ok(Classification::Decided(Some((setback / speed)?)))
    }

    /// Returns both fixed-distance parameters from one compact selected
    /// parameter when this analytic parallel has an affine source chart.
    #[cfg(test)]
    pub(crate) fn affine_fixed_distance_parameters_from_selected_parameter(
        &self,
        center: &BezierAlgebraicSelectedFiberParameter2,
        setback: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<[BezierAlgebraicSelectedFiberParameter2; 2]>>> {
        center.validate_policy(policy)?;
        Ok(
            match self.affine_fixed_distance_parameter_delta(setback, policy)? {
                Classification::Decided(Some(delta)) => Classification::Decided(Some([
                    center.translated(&(-delta.clone()))?,
                    center.translated(&delta)?,
                ])),
                Classification::Decided(None) => Classification::Decided(None),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Isolates one retained `H(alpha,v)=0` image on the finite source chart
    /// and, when requested, its complete regular incident cell.
    ///
    /// `None` means the selected relation is identically zero on at least one
    /// requested cell. Keeping that outcome distinct lets the caller descend
    /// to an unsquared lower equation instead of promoting the selected center.
    /// The finite chart owns shared roots. Bridge roots follow in ray
    /// order, then the open ray. Refused reduction or result storage
    /// blocks publication even after a nonempty prefix.
    pub(super) fn selected_fiber_image_parameters(
        &self,
        center: &BezierAlgebraicSelectedFiberParameter2,
        incidence: &BivariatePolynomial,
        global_schedule: Option<Vec<Real>>,
        range: &CurveParameterRange2,
        direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Vec<BezierAlgebraicSelectedFiberParameter2>>>> {
        policy.strict_predicate_pass(|| {
            let retained = &center.data.authority.data.retained_parameter;
            let candidates = if let Some(coefficients) = global_schedule {
                let (coefficients, square_free) = decided!(isolation_equation(coefficients), Ok);
                let polynomial = decided!(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients,
                        policy,
                    )?,
                    Ok
                );
                let schedule = if square_free && range == &CurveParameterRange2::unit() {
                    polynomial.isolate_square_free_unit_interval_roots(policy)?
                } else {
                    CurveParameterDomain2::new(range, None).finite_roots(&polynomial, policy)?
                };
                let schedule = decided!(schedule, Ok);
                let exact_authority = BezierAlgebraicSelectedFiberAuthority2::new(
                    decided!(crate::storage::copy_bivariate(incidence), Ok),
                    retained.clone(),
                    policy,
                )?;
                let retained_parameter = BezierParameter2::Algebraic(retained.clone());
                let mut selected = decided!(crate::storage::workspace(schedule.len()), Ok);
                for candidate in schedule {
                    match candidate {
                        BezierParameter2::Exact(candidate) => {
                            match signed_coefficients_at_parameter(
                                &decided!(
                                    coefficient_storage(bivariate_specialize_second(
                                        incidence, &candidate
                                    )),
                                    Ok
                                ),
                                &retained_parameter,
                                policy,
                            )? {
                                Classification::Decided(RealSign::Zero) => {
                                    decided!(
                                        crate::storage::push(
                                            &mut selected,
                                            exact_authority.parameter(IsolatedRootInterval {
                                                lower: candidate.clone(),
                                                upper: candidate.clone(),
                                                exact_root: Some(candidate),
                                                distinct_root_count: 1,
                                            },)?
                                        ),
                                        Ok
                                    );
                                }
                                Classification::Decided(
                                    RealSign::Negative | RealSign::Positive,
                                ) => {}
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        BezierParameter2::Algebraic(candidate) => {
                            match selected_fiber_parameters_in_interval(
                                incidence,
                                retained,
                                candidate.interval().start(),
                                candidate.interval().end(),
                                policy,
                            )? {
                                Classification::Decided(Some(mut local)) => {
                                    decided!(
                                        crate::storage::reserve_for_append(
                                            &mut selected,
                                            local.len()
                                        ),
                                        Ok
                                    );
                                    selected.append(&mut local);
                                }
                                Classification::Decided(None) => {
                                    return Ok(Classification::Decided(None));
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                    }
                }
                selected
            } else {
                match selected_fiber_parameters_in_range(incidence, retained, range, policy)? {
                    Classification::Decided(Some(candidates)) => candidates,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            };
            let mut finite = decided!(crate::storage::workspace(candidates.len()), Ok);
            for candidate in candidates {
                match CurveParameterDomain2::new(range, None).contains_finite_parameter(
                    &CurveParameter2::from_selected_fiber(candidate.clone()),
                    policy,
                )? {
                    Classification::Decided(true) => finite.push(candidate),
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let mut candidates = finite;
            if let Some(direction) = direction {
                let endpoint = CurveParameter2::from_selected_fiber(center.clone());
                let incident = decided!(
                    self.incident_domain_from_parameter(&endpoint, direction, policy)?,
                    Ok
                );
                if let Some(bridge) = incident.bridge() {
                    let adjacent = match selected_fiber_parameters_in_interval(
                        incidence,
                        retained,
                        bridge.start(),
                        bridge.end(),
                        policy,
                    )? {
                        Classification::Decided(Some(parameters)) => parameters,
                        Classification::Decided(None) => {
                            return Ok(Classification::Decided(None));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                    let bridge_start = candidates.len();
                    for parameter in adjacent {
                        let ordering = decided!(parameter.cmp_by_refinement(center, policy)?, Ok);
                        let beyond_endpoint = match direction {
                            BezierParameterRayDirection2::Decreasing => {
                                ordering == std::cmp::Ordering::Less
                            }
                            BezierParameterRayDirection2::Increasing => {
                                ordering == std::cmp::Ordering::Greater
                            }
                        };
                        if beyond_endpoint
                            && match CurveParameterDomain2::new(range, None)
                                .contains_finite_parameter(
                                    &CurveParameter2::from_selected_fiber(parameter.clone()),
                                    policy,
                                )? {
                                Classification::Decided(inside) => !inside,
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        {
                            decided!(crate::storage::push(&mut candidates, parameter), Ok);
                        }
                    }
                    if direction == BezierParameterRayDirection2::Decreasing {
                        candidates[bridge_start..].reverse();
                    }
                }
                let exterior = match selected_fiber_parameters_on_incident_ray(
                    incidence,
                    retained,
                    incident.anchor(),
                    incident.direction(),
                    incident.barrier(),
                    policy,
                )? {
                    Classification::Decided(Some(parameters)) => parameters,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                for parameter in exterior {
                    match CurveParameterDomain2::new(range, None).contains_finite_parameter(
                        &CurveParameter2::from_selected_fiber(parameter.clone()),
                        policy,
                    )? {
                        Classification::Decided(true) => {}
                        Classification::Decided(false) => {
                            decided!(crate::storage::push(&mut candidates, parameter), Ok)
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            }
            Ok(decided_after_work(Some(candidates)))
        })
    }

    /// Projects one lower fixed-distance equation through the compact center
    /// authority. A selected zero-image source factor is reported as an
    /// identically-zero equation; a foreign factor is saturated and ignored.
    pub(super) fn selected_fiber_fixed_distance_equation_projection(
        &self,
        center: &BezierAlgebraicSelectedFiberParameter2,
        equation: &BivariatePolynomial,
        range: &CurveParameterRange2,
        direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<SelectedParallelEquationProjection2>> {
        let image = match center.retained_polynomial_image_relation(equation, policy)? {
            Classification::Decided(Some(image)) => image,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let had_zero_source_factor = image.identically_zero_source_factor.is_some();
        if let Some(factor) = image.identically_zero_source_factor {
            match center.predicate_sign(&factor, policy)? {
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Decided(
                        SelectedParallelEquationProjection2::IdenticallyZero,
                    ));
                }
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if image.identically_zero_image_relation {
            return if had_zero_source_factor {
                Ok(Classification::Uncertain(UncertaintyReason::Predicate))
            } else {
                Ok(Classification::Decided(
                    SelectedParallelEquationProjection2::IdenticallyZero,
                ))
            };
        }
        let Some(incidence) = image.relation else {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        };
        Ok(
            match self.selected_fiber_image_parameters(
                center,
                &incidence,
                image.global_schedule,
                range,
                direction,
                policy,
            )? {
                Classification::Decided(Some(parameters)) => Classification::Decided(
                    SelectedParallelEquationProjection2::Candidates(parameters),
                ),
                Classification::Decided(None) => {
                    Classification::Decided(SelectedParallelEquationProjection2::IdenticallyZero)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Resolve a vanishing projection for a selected center. Try the authored equation
    /// with certified polynomial speeds before the two-normal elimination. Distinguish
    /// isolated candidates from a coincident circle component.
    pub(super) fn selected_fiber_parallel_normal_positive_dimensional_projection(
        &self,
        center: &BezierAlgebraicSelectedFiberParameter2,
        system: &BezierParallelFixedDistanceSystem2,
        range: &CurveParameterRange2,
        direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSelectedParallelNormalPositiveProjection2>> {
        let center_speed_squared = decided!(
            coefficient_storage(bivariate_specialize_second(
                &system.center_speed_squared,
                &Real::zero()
            )),
            Ok
        );
        let candidate_speed_squared = decided!(
            coefficient_storage(bivariate_specialize_first(
                &system.candidate_speed_squared,
                &Real::zero()
            )),
            Ok
        );
        if system.center_speed_squared
            == bivariate_outer_product(&center_speed_squared, &[Real::one()])?
            && system.candidate_speed_squared
                == bivariate_outer_product(&[Real::one()], &candidate_speed_squared)?
            && let (
                Classification::Decided(Some(center_speed)),
                Classification::Decided(Some(candidate_speed)),
            ) = (
                positive_polynomial_speed_at(
                    &center_speed_squared,
                    &CurveParameter2::from_selected_fiber(center.clone()),
                    policy,
                )?,
                positive_polynomial_speed_at(&candidate_speed_squared, range.start(), policy)?,
            )
        {
            let incidence = collapse_two_normal_polynomial_speeds(
                &system.circle,
                &center_speed,
                &candidate_speed,
            )?;
            match self.selected_fiber_fixed_distance_equation_projection(
                center, &incidence, range, direction, policy,
            )? {
                Classification::Decided(SelectedParallelEquationProjection2::Candidates(
                    parameters,
                )) => {
                    return Ok(Classification::Decided(
                        BezierSelectedParallelNormalPositiveProjection2::AuthoredPolynomialCandidates {
                            parameters,
                            incidence,
                        },
                    ));
                }
                Classification::Decided(SelectedParallelEquationProjection2::IdenticallyZero) => {
                    return Ok(Classification::Decided(
                        BezierSelectedParallelNormalPositiveProjection2::CoincidentCircleComponent,
                    ));
                }
                Classification::Uncertain(_) => {}
            }
        }
        let project = |equation: &BivariatePolynomial| {
            self.selected_fiber_fixed_distance_equation_projection(
                center, equation, range, direction, policy,
            )
        };
        let selected_expression_is_zero = |expression: &BezierAlgebraicCuspTwoTermExpression2| {
            selected_fiber_square_root_polynomial_is_identically_zero(
                expression,
                &system.center_speed_squared,
                center,
                policy,
            )
        };
        parallel_normal_positive_dimensional_projection(
            &system.circle,
            &system.squared_branch,
            &system.center_speed_squared,
            &system.candidate_speed_squared,
            range,
            &project,
            &selected_expression_is_zero,
            policy,
        )
    }

    /// Enumerates exact fixed-distance contacts on this support from a point
    /// in another support's parameter chart. Finite chart enumeration is
    /// independent of the chart that owns the corner. An incident extension
    /// ray is meaningful only when the center uses this same support chart.
    /// A ray may overlap the finite range. Shared parameters belong to
    /// the finite result once. Failed storage or cancellation discards
    /// the whole enumeration, including any certified prefix.
    pub(crate) fn fixed_distance_incidence(
        &self,
        center_parallel: &Self,
        center: &CurveParameter2,
        setback: &Real,
        isolation_range: &CurveParameterRange2,
        direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameter2>>> {
        if direction.is_some() && self != center_parallel {
            return Err(CurveError::Topology(
                "a fixed-distance extension needs an anchor in its support chart".into(),
            ));
        }
        decided!(decided_after_work(()), Ok);
        if let Some(parameter) = center.as_bezier_parameter() {
            self.fixed_distance_incidence_from_parameter_with_domain(
                center_parallel,
                parameter,
                &(setback * setback),
                isolation_range,
                direction,
                policy,
            )
        } else if let Some(parameter) = center.as_selected_fiber() {
            self.fixed_distance_incidence_from_selected_parameter(
                center_parallel,
                parameter,
                setback,
                isolation_range,
                direction,
                policy,
            )
        } else if center.as_recursive_projective().is_some() {
            self.fixed_distance_incidence_from_recursive_parameter(
                center_parallel,
                center,
                setback,
                isolation_range,
                direction,
                policy,
            )
        } else {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
    }

    /// Solves fixed-distance cuts from one compact selected-fiber center.
    ///
    /// Affine charts translate the local root directly. General charts retain
    /// the projected cut equation as `H(alpha, v)=0`, so every cut shares the
    /// center's already-selected base root and no global center scalar is
    /// constructed. A twice-squared two-normal equation is enumeration only:
    /// its candidates are correlated with the authored center and replayed on
    /// the unsquared radical sheet. When both positive speeds are polynomial,
    /// the authored equation is projected directly instead.
    pub(super) fn fixed_distance_incidence_from_selected_parameter(
        &self,
        center_parallel: &Self,
        center: &BezierAlgebraicSelectedFiberParameter2,
        setback: &Real,
        isolation_range: &CurveParameterRange2,
        direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameter2>>> {
        center.validate_policy(policy)?;
        match if self == center_parallel {
            self.affine_fixed_distance_parameter_delta(setback, policy)?
        } else {
            Classification::Decided(None)
        } {
            Classification::Decided(Some(delta)) => {
                let endpoint = CurveParameter2::from_selected_fiber(center.clone());
                let incident = if let Some(direction) = direction {
                    match self.incident_domain_from_parameter(&endpoint, direction, policy)? {
                        Classification::Decided(incident) => Some(incident),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                } else {
                    None
                };
                let mut retained = decided!(crate::storage::workspace(2), Ok);
                decided!(crate::policy::poll_work(), Ok);
                let translate = |offset: &Real| {
                    crate::policy::classify_resource_errors(
                        center.translated(offset).map(Classification::Decided),
                    )
                };
                for candidate in [
                    decided!(translate(&(-delta.clone()))?, Ok),
                    decided!(translate(&delta)?, Ok),
                ] {
                    let candidate = CurveParameter2::from_selected_fiber(candidate);
                    match CurveParameterDomain2::new(isolation_range, None)
                        .contains_finite_parameter(&candidate, policy)?
                    {
                        Classification::Decided(true) => {}
                        Classification::Decided(false) => {
                            let Some(incident) = incident.as_ref() else {
                                continue;
                            };
                            match incident.contains_extension_parameter(&candidate, policy)? {
                                Classification::Decided(true) => {}
                                Classification::Decided(false) => continue,
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                    retained.push(candidate);
                }
                return Ok(decided_after_work(retained));
            }
            Classification::Decided(None) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let radius_squared = setback * setback;
        let retained_parameter =
            BezierParameter2::Algebraic(center.data.authority.data.retained_parameter.clone());
        let retains_base_root = decided!(
            optional_predicate(policy.strict_predicate_pass(|| {
                center.cmp_bezier_parameter(&retained_parameter, policy)
            })?),
            Ok
        ) == Some(std::cmp::Ordering::Equal);
        if !retains_base_root
            && let Some(parameter) = decided!(
                optional_predicate(
                    policy.strict_predicate_pass(|| center.promoted_bezier_parameter(policy))?
                ),
                Ok
            )
        {
            // Prefer the bounded ordinary projection when this local scalar
            // has a compact global parameter. Fixed-distance incidence can
            // then reduce the two-normal equation in that low-degree field
            // instead of taking the norm of the much larger distance image.
            // The identity fiber `u = alpha` remains local because its
            // positive-dimensional and radical-sheet correlations are more
            // informative than an independently projected scalar. High-degree
            // fibers likewise decline this bounded promotion.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "selected-fiber-fixed-distance",
                "bounded-ordinary-center-promotion",
            );
            return self.fixed_distance_incidence_from_parameter_with_domain(
                center_parallel,
                &parameter,
                &radius_squared,
                isolation_range,
                direction,
                policy,
            );
        }
        let source_incidence;
        let projected_system;
        let (projected_incidence, radical_system) =
            if real_sign(self.distance(), &CurveContext::STRICT) == Some(RealSign::Zero)
                && real_sign(center_parallel.distance(), &CurveContext::STRICT)
                    == Some(RealSign::Zero)
            {
                source_incidence = decided!(
                    parallel_source_fixed_distance_incidence(
                        center_parallel,
                        self,
                        &radius_squared,
                        &CurveParameter2::from_selected_fiber(center.clone()),
                        isolation_range,
                        policy,
                    )?,
                    Ok
                );
                (&source_incidence, None)
            } else {
                projected_system = decided!(
                    parallel_fixed_distance_system(
                        center_parallel,
                        self,
                        &radius_squared,
                        isolation_range,
                        &CurveParameter2::from_selected_fiber(center.clone()),
                        policy,
                    )?,
                    Ok
                );
                (&projected_system.incidence, Some(&projected_system))
            };
        let selected_image =
            match center.retained_polynomial_image_relation(projected_incidence, policy)? {
                Classification::Decided(Some(image)) => image,
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        let had_zero_source_factor = selected_image.identically_zero_source_factor.is_some();
        let mut positive_dimensional =
            selected_image.identically_zero_image_relation && !had_zero_source_factor;
        if let Some(factor) = selected_image.identically_zero_source_factor {
            match center.predicate_sign(&factor, policy)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "selected-fiber-fixed-distance",
                        "saturated-foreign-zero-image-component",
                    );
                }
                Classification::Decided(RealSign::Zero) => {
                    positive_dimensional = true;
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if selected_image.identically_zero_image_relation && !positive_dimensional {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        let mut candidates = None;
        if !positive_dimensional {
            let Some(selected_incidence) = selected_image.relation else {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            };
            match self.selected_fiber_image_parameters(
                center,
                &selected_incidence,
                selected_image.global_schedule,
                isolation_range,
                direction,
                policy,
            )? {
                Classification::Decided(Some(parameters)) => {
                    candidates = Some(parameters);
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "selected-fiber-fixed-distance",
                        "retained-local-image",
                    );
                }
                Classification::Decided(None) => {
                    positive_dimensional = true;
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let projected_root_required = !positive_dimensional;
        let mut authored_positive_incidence = None;
        let candidates =
            if let Some(candidates) = candidates {
                candidates
            } else if let Some(system) = radical_system {
                match self.selected_fiber_parallel_normal_positive_dimensional_projection(
                center, system, isolation_range, direction, policy,
            )? {
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::Candidates(parameters),
                ) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "selected-fiber-fixed-distance",
                        "retained-positive-dimensional-lower-equation",
                    );
                    parameters
                }
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::AuthoredPolynomialCandidates {
                        parameters,
                        incidence,
                    },
                ) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "selected-fiber-fixed-distance",
                        "retained-positive-polynomial-speed-equation",
                    );
                    authored_positive_incidence = Some(incidence);
                    parameters
                }
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::CoincidentCircleComponent,
                ) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "selected-fiber-fixed-distance",
                        "coincident-fixed-distance-component",
                    );
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::Degenerate,
                ) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            } else {
                // The unsquared source-circle equation itself vanishes for every
                // candidate parameter on this component. The fixed-distance cut
                // is a continuum rather than a finite chamfer solution set.
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            };
        let authored_source_is_unique = center
            .data
            .authority
            .data
            .incidence
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or_default()
            <= 2;
        let mut retained_candidates = decided!(crate::storage::workspace(candidates.len()), Ok);
        for candidate in candidates {
            if projected_root_required {
                let projected_root = decided!(
                    algebraic_selected_fiber_pair_projected_root(
                        center,
                        &candidate,
                        projected_incidence,
                        policy,
                    )?,
                    Ok
                );
                if !projected_root {
                    continue;
                }
            }
            if !authored_source_is_unique && let Some(incidence) = &authored_positive_incidence {
                let authored_root = decided!(
                    algebraic_selected_fiber_pair_projected_root(
                        center, &candidate, incidence, policy,
                    )?,
                    Ok
                );
                if !authored_root {
                    continue;
                }
            }
            if authored_positive_incidence.is_none()
                && let Some(system) = radical_system
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "selected-fiber-fixed-distance",
                    "unsquared-two-normal-replay",
                );
                match algebraic_selected_fiber_pair_two_normal_sum_sign(
                    center,
                    &candidate,
                    &system.circle,
                    &system.center_speed_squared,
                    &system.candidate_speed_squared,
                    true,
                    policy,
                )? {
                    Classification::Decided(RealSign::Zero) => {}
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => continue,
                    Classification::Uncertain(reason) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "selected-fiber-fixed-distance",
                            "unsquared-two-normal-replay-undecided",
                        );
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            retained_candidates.push(CurveParameter2::from_selected_fiber(candidate));
        }
        Ok(decided_after_work(retained_candidates))
    }

    /// Builds the fixed-distance equation from one recursively retained
    /// center parameter without projecting that center to an ordinary scalar.
    /// The center-speed root is selected once under STRICT; candidate-speed
    /// squaring remains enumeration-only and is replayed for every root.
    /// Lifting weight and squared speed into the center field preserves
    /// storage and work failures even for unit polynomials at zero offset.
    pub(super) fn recursive_fixed_distance_system(
        &self,
        center_parallel: &Self,
        center: &BezierRecursiveProjectiveParameter2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRecursiveFixedDistanceSystem2>> {
        center.validate_policy(policy)?;
        // A zero-distance parallel is its rational source curve. Preserve the
        // unsquared Cartesian circle equation directly: neither endpoint
        // speed participates, stationary candidate parameters remain valid,
        // and the projected degree is far smaller than the generic two-normal
        // formulation.
        if real_sign(self.distance(), &CurveContext::STRICT) == Some(RealSign::Zero)
            && real_sign(center_parallel.distance(), &CurveContext::STRICT) == Some(RealSign::Zero)
        {
            let incidence = decided!(
                parallel_source_fixed_distance_incidence(
                    center_parallel,
                    self,
                    radius_squared,
                    &CurveParameter2::from_recursive_projective(center.clone()),
                    range,
                    policy,
                )?,
                Ok
            );
            let first_degree = bivariate_first_active_degree(&incidence);
            let Some(rational) = decided!(
                optional_recursive_image(
                    recursive_projective_bivariate_first_parameter_polynomial(
                        &incidence,
                        center,
                        first_degree,
                    )
                ),
                Ok
            ) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let Some(scalar) = center.projective_scalar() else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let field = scalar.numerator.field();
            let zero = decided!(Classification::from(field.constant(Real::zero())), Ok);
            let radical = decided!(crate::storage::singleton(zero), Ok);
            let (base, projection) = decided!(
                Classification::from(recursive_quadratic_polynomial_projection(&rational)),
                Ok
            );
            let field_base = field.retained_base();
            if !recursive_quadratic_bases_equivalent(&base, field_base) {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            let source = self.source_power_basis()?;
            let unit = [Real::one()];
            let source_weight = source.weight.unwrap_or(&unit);
            let source_weight = decided!(
                recursive_quadratic_real_polynomial(&field, source_weight.iter().cloned()),
                Ok
            );
            let speed_squared = decided!(recursive_quadratic_real_polynomial(&field, unit), Ok);
            return Ok(Classification::Decided(
                BezierRecursiveFixedDistanceSystem2 {
                    field,
                    base,
                    projection,
                    incidence: decided!(
                        Classification::from(BezierRecursiveQuadraticParallelExpression2::new(
                            rational,
                            radical,
                            decided!(crate::storage::share_slice(speed_squared), Ok),
                        )),
                        Ok
                    ),
                    source_weight,
                    unit_target_speed: true,
                },
            ));
        }
        let BezierParallelFixedDistanceSystem2 { circle, .. } = decided!(
            parallel_fixed_distance_system(
                center_parallel,
                self,
                radius_squared,
                range,
                &CurveParameter2::from_recursive_projective(center.clone()),
                policy,
            )?,
            Ok
        );
        let differential = center_parallel.differential()?;
        let tangent_degree = differential
            .tangent_x
            .len()
            .max(differential.tangent_y.len())
            .saturating_sub(1);
        let Some(speed_degree) = tangent_degree.checked_mul(2) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        let speed_squared = decided!(
            Classification::from(center.homogeneous_polynomial_value(&speed_squared, speed_degree)),
            Ok
        );
        match policy.strict_predicate_pass(|| speed_squared.sign(policy))? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "a recursive fixed-distance center had negative squared speed".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let parent = speed_squared.field();
        let field = decided!(Classification::from(parent.extension(speed_squared)), Ok);
        let center_speed = decided!(
            Classification::from(field.element(
                decided!(Classification::from(parent.constant(Real::zero())), Ok),
                decided!(Classification::from(parent.constant(Real::one())), Ok),
            )),
            Ok
        );

        // `product` and `center` multiply sqrt(S_center); `candidate` and
        // `rational` do not. Raise every first-axis evaluation to one common
        // projective degree before combining the authored equation.
        let speed_terms_degree = bivariate_first_active_degree(&circle.product)
            .max(bivariate_first_active_degree(&circle.center));
        let Some(speed_terms_degree) = speed_terms_degree.checked_add(tangent_degree) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let common_degree = speed_terms_degree
            .max(bivariate_first_active_degree(&circle.candidate))
            .max(bivariate_first_active_degree(&circle.rational));
        let Some(with_center_speed_degree) = common_degree.checked_sub(tangent_degree) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let substitute = |polynomial: &BivariatePolynomial, degree| {
            crate::storage::collect_proof(
                recursive_projective_bivariate_first_parameter_polynomial(
                    polynomial, center, degree,
                )?
                .into_iter()
                .map(|coefficient| field.lift(&coefficient)),
            )
        };
        let Some((product, center_term, candidate, rational)) = decided!(
            optional_recursive_image((|| {
                Ok((
                    substitute(&circle.product, with_center_speed_degree)?,
                    substitute(&circle.center, with_center_speed_degree)?,
                    substitute(&circle.candidate, common_degree)?,
                    substitute(&circle.rational, common_degree)?,
                ))
            })()),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let source = self.source_power_basis()?;
        let unit = [Real::one()];
        let source_weight = source.weight.unwrap_or(&unit);
        let candidate_speed_squared = parallel_speed_squared_polynomial(self.differential()?)?;
        let source_weight = decided!(
            recursive_quadratic_real_polynomial(&field, source_weight.iter().cloned()),
            Ok
        );
        let candidate_speed_squared = decided!(
            recursive_quadratic_real_polynomial(&field, candidate_speed_squared),
            Ok
        );
        let incidence = decided!(
            Classification::from((|| {
                let rational = recursive_quadratic_polynomial_combine(
                    &recursive_quadratic_polynomial_scale(&center_term, &center_speed)?,
                    &rational,
                    false,
                )?;
                let radical = recursive_quadratic_polynomial_combine(
                    &recursive_quadratic_polynomial_scale(&product, &center_speed)?,
                    &candidate,
                    false,
                )?;
                BezierRecursiveQuadraticParallelExpression2::new(
                    rational,
                    radical,
                    crate::storage::proof_slots(crate::storage::share_slice(
                        candidate_speed_squared,
                    ))?,
                )
            })()),
            Ok
        );
        let projected_coefficients = decided!(
            Classification::from(incidence.squared_magnitude_difference()),
            Ok
        );
        let (base, projection) = decided!(
            Classification::from(recursive_quadratic_polynomial_projection(
                projected_coefficients
            )),
            Ok
        );
        let field_base = field.retained_base();
        if !recursive_quadratic_bases_equivalent(&base, field_base) {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Ok(Classification::Decided(
            BezierRecursiveFixedDistanceSystem2 {
                field,
                base,
                projection,
                incidence,
                source_weight,
                unit_target_speed: false,
            },
        ))
    }

    /// Solves fixed-distance candidates from one recursive center over the
    /// finite source domain and, when requested, its single regular incident
    /// extension cell. The affine-line projection is filtered back through
    /// that exact domain so no root beyond a pole or speed barrier is admitted.
    pub(super) fn fixed_distance_incidence_from_recursive_parameter(
        &self,
        center_parallel: &Self,
        center: &CurveParameter2,
        setback: &Real,
        range: &CurveParameterRange2,
        direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameter2>>> {
        let Some(parameter) = center.as_recursive_projective() else {
            return Err(CurveError::Topology(
                "recursive fixed-distance incidence requires a recursive center".into(),
            ));
        };
        match if self == center_parallel {
            self.affine_fixed_distance_parameter_delta(setback, policy)?
        } else {
            Classification::Decided(None)
        } {
            Classification::Decided(Some(delta)) => {
                let first = decided!(parameter.translated(&(-delta.clone()), policy)?, Ok);
                let second = decided!(parameter.translated(&delta, policy)?, Ok);
                let incident = if let Some(direction) = direction {
                    match self.incident_domain_from_parameter(center, direction, policy)? {
                        Classification::Decided(incident) => Some(incident),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                } else {
                    None
                };
                let mut retained = decided!(crate::storage::workspace(2), Ok);
                for candidate in [first, second] {
                    let in_range = decided!(
                        CurveParameterDomain2::new(range, None).contains_finite_parameter(
                            &CurveParameter2::from_recursive_projective(candidate.clone()),
                            policy,
                        )?,
                        Ok
                    );
                    if !in_range {
                        let Some(incident) = incident.as_ref() else {
                            continue;
                        };
                        match incident.contains_extension_parameter(
                            &CurveParameter2::from_recursive_projective(candidate.clone()),
                            policy,
                        )? {
                            Classification::Decided(true) => {}
                            Classification::Decided(false) => continue,
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    retained.push(CurveParameter2::from_recursive_projective(candidate));
                }
                return Ok(decided_after_work(retained));
            }
            Classification::Decided(None) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let radius_squared = setback * setback;
        let system = decided!(
            self.recursive_fixed_distance_system(
                center_parallel,
                parameter,
                &radius_squared,
                range,
                policy,
            )?,
            Ok
        );
        let incident = if let Some(direction) = direction {
            match self.incident_domain_from_parameter(center, direction, policy)? {
                Classification::Decided(incident) => Some(incident),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        } else {
            None
        };
        let expanded_range = if let Some(incident) = incident.as_ref() {
            match incident.expanded_range(range, policy)? {
                Classification::Decided(expanded) => Some(expanded),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        } else {
            None
        };
        let domain = CurveParameterDomain2::new(
            expanded_range.as_ref().unwrap_or(range),
            incident
                .as_ref()
                .map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let projected = decided!(
            selected_axis_parameters_in_domain(domain, policy, |axis| {
                system.parameters(&system.projection, axis, policy)
            })?,
            Ok
        );
        let (candidates, transverse_certificate_applies) = match projected {
            BezierAlgebraicFiberProjection2::Parameters(candidates) => (candidates, true),
            BezierAlgebraicFiberProjection2::IdenticallyZero => {
                let strict = policy.strict_counterpart();
                let rational_zero = decided!(
                    recursive_quadratic_polynomial_is_identically_zero(
                        &system.incidence.rational,
                        &strict,
                    )?,
                    Ok
                );
                let radical_zero = decided!(
                    recursive_quadratic_polynomial_is_identically_zero(
                        &system.incidence.radical,
                        &strict,
                    )?,
                    Ok
                );
                if rational_zero && radical_zero {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                let mut residual = None;
                for coefficients in [&system.incidence.rational, &system.incidence.radical] {
                    let projection = decided!(
                        Classification::from(system.projected_polynomial(coefficients)),
                        Ok
                    );
                    match selected_axis_parameters_in_domain(domain, policy, |axis| {
                        system.parameters(&projection, axis, policy)
                    })? {
                        Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                            candidates,
                        )) => {
                            residual = Some(candidates);
                            break;
                        }
                        Classification::Decided(
                            BezierAlgebraicFiberProjection2::IdenticallyZero,
                        ) => {}
                        Classification::Decided(BezierAlgebraicFiberProjection2::Degenerate) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                let Some(candidates) = residual else {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                };
                (candidates, false)
            }
            BezierAlgebraicFiberProjection2::Degenerate => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        };
        let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
        for candidate in candidates {
            let in_range = decided!(
                CurveParameterDomain2::new(range, None)
                    .contains_finite_parameter(&candidate.clone().into(), policy)?,
                Ok
            );
            if !in_range {
                let Some(incident) = incident.as_ref() else {
                    continue;
                };
                match incident.contains_extension_parameter(
                    &CurveParameter2::from(candidate.clone()),
                    policy,
                )? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if transverse_certificate_applies
                && let Some(is_root) = system.expression_root_by_interval(&candidate)?
            {
                if is_root {
                    retained.push(CurveParameter2::from(candidate));
                }
                continue;
            }
            let evaluation = match system.candidate_evaluation(&candidate, policy)? {
                Classification::Decided(Some(evaluation)) => evaluation,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            match policy.strict_predicate_pass(|| system.expression_sign(&evaluation, policy))? {
                Classification::Decided(RealSign::Zero) => {
                    retained.push(CurveParameter2::from(candidate))
                }
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(decided_after_work(retained))
    }

    /// Solves analytic-parallel circle incidence on the regular affine cell
    /// incident to one authored endpoint.
    ///
    /// Candidate roots use the same squared two-normal relation and exact
    /// branch replay as [`Self::circle_incidence`]. The first source-weight or
    /// source-speed zero terminates the cell, so no returned root crosses a
    /// projective pole or a normal-field singularity. Roots remain ordered
    /// away from `anchor`.
    pub(crate) fn circle_incidence_on_incident_ray(
        &self,
        center: &Point2,
        radius_squared: &Real,
        incident: &BezierParallelIncidentDomain2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<(BezierParameter2, Option<RealSign>)>>> {
        let anchor = incident.anchor();
        let direction = incident.direction();
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let unit;
        let weight_coefficients = match source.weight {
            Some(weight) => weight,
            None => {
                unit = [Real::one()];
                &unit
            }
        };
        let speed_squared = parallel_speed_squared_polynomial(differential)?;

        let delta_x = polynomial_subtract(
            source.x_numerator,
            &polynomial_scale(weight_coefficients, center.x()),
        );
        let delta_y = polynomial_subtract(
            source.y_numerator,
            &polynomial_scale(weight_coefficients, center.y()),
        );
        let distance_square_delta = self.distance() * self.distance() - radius_squared;
        let radial = polynomial_add(
            &polynomial_add(
                &polynomial_multiply(&delta_x, &delta_x),
                &polynomial_multiply(&delta_y, &delta_y),
            ),
            &polynomial_scale(
                &polynomial_multiply(weight_coefficients, weight_coefficients),
                &distance_square_delta,
            ),
        );
        let normal_projection = polynomial_subtract(
            &polynomial_multiply(&delta_y, &differential.tangent_x),
            &polynomial_multiply(&delta_x, &differential.tangent_y),
        );
        let normal = polynomial_scale(
            &polynomial_multiply(weight_coefficients, &normal_projection),
            &(Real::from(2_u8) * self.distance()),
        );
        let squared = polynomial_subtract(
            &polynomial_multiply(&polynomial_multiply(&radial, &radial), &speed_squared),
            &polynomial_multiply(&normal, &normal),
        );
        let candidate_polynomial = match polynomial_from_coefficients(squared, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                // A coincident squared carrier has no isolated fillet center;
                // deciding its selected component requires overlap topology.
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let candidates = decided!(
            candidate_polynomial
                .isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
            Ok
        );
        let candidates = decided!(
            retain_parameters_before_incident_barrier(
                candidates,
                incident.barrier(),
                direction,
                policy,
            )?,
            Ok
        );
        let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
        for candidate in candidates {
            let radial_sign = decided!(
                signed_coefficients_at_parameter(&radial, &candidate, policy)?,
                Ok
            );
            let normal_sign = decided!(
                signed_coefficients_at_parameter(&normal, &candidate, policy)?,
                Ok
            );
            match (radial_sign, normal_sign) {
                (RealSign::Zero, RealSign::Zero)
                | (RealSign::Positive, RealSign::Negative)
                | (RealSign::Negative, RealSign::Positive) => {
                    retained.push((candidate, None));
                }
                (RealSign::Positive, RealSign::Positive)
                | (RealSign::Negative, RealSign::Negative) => {}
                (RealSign::Zero, RealSign::Positive | RealSign::Negative)
                | (RealSign::Positive | RealSign::Negative, RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "squared parallel-circle candidate lost its exact mate".into(),
                    ));
                }
            }
        }
        Ok(decided_after_work(retained))
    }

    /// Solves circle incidence while retaining the oriented radial crossing
    /// sign and reusing represented tangent contacts certified by exact
    /// offset-join construction.
    ///
    /// Tangency makes each supplied parameter a root of the squared eliminant
    /// with multiplicity at least two. Exact synthetic division removes those
    /// known factors before Sturm isolation, avoiding a request that the scalar
    /// layer rediscover nested-radical cancellation. Every remaining root is
    /// still isolated and branch-filtered by the complete generic engine.
    /// Refused crossing storage discards the entire contact sequence.
    pub(crate) fn circle_incidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        certified_tangent_parameters: &[(Real, u8)],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<(BezierParameter2, Option<RealSign>)>>> {
        let contacts = decided!(
            self.circle_incidence_with_point_evidence(
                center,
                radius_squared,
                range,
                certified_tangent_parameters,
                policy,
            )?,
            Ok
        );
        let mut crossings = decided!(crate::storage::workspace(contacts.len()), Ok);
        crossings.extend(
            contacts
                .into_iter()
                .map(|contact| (contact.parameter, contact.radial_crossing_sign)),
        );
        Ok(decided_after_work(crossings))
    }

    /// Find circle contacts on the selected parallel range, retaining exact points
    /// when the circular shortcut constructs them. Ordinary declines use the
    /// tangent-field solver. A zero supplied multiplicity leaves incidence unresolved.
    /// Both paths require storage for every contact before publication.
    pub(crate) fn circle_incidence_with_point_evidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        certified_tangent_parameters: &[(Real, u8)],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParallelCircleIncidence2>>> {
        if certified_tangent_parameters
            .iter()
            .any(|(_, multiplicity)| *multiplicity == 0)
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        if let Some(contacts) = decided!(
            crate::policy::optional_specialization(self.retained_circular_source_incidence(
                center,
                radius_squared,
                range,
                policy
            )?),
            Ok
        ) {
            return Ok(Classification::Decided(contacts));
        }
        let crossings = decided!(
            self.circle_incidence_with_tangent_field(
                center,
                radius_squared,
                range,
                certified_tangent_parameters,
                None,
                policy,
            )?,
            Ok
        );
        let mut contacts = decided!(crate::storage::workspace(crossings.len()), Ok);
        contacts.extend(
            crossings
                .into_iter()
                .map(
                    |(parameter, radial_crossing_sign)| BezierParallelCircleIncidence2 {
                        parameter,
                        radial_crossing_sign,
                        point: None,
                    },
                ),
        );
        Ok(decided_after_work(contacts))
    }

    /// Isolate finite circle contacts using the supplied tangent field or source
    /// hodograph. Check the weight and speed, select the signed normal sheet and retain
    /// available radial derivative signs. Preserve certified tangencies after deflation.
    /// Denied work or storage stops even an optional multiplicity or derivative test.
    pub(super) fn circle_incidence_with_tangent_field(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        certified_tangent_parameters: &[(Real, u8)],
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<(BezierParameter2, Option<RealSign>)>>> {
        decided!(decided_after_work(()), Ok);
        let source = self.source_power_basis()?;
        let regularized_differential = tangent_field
            .map(BezierParallelDifferential2::from_field)
            .transpose()?;
        let differential = match regularized_differential.as_ref() {
            Some(differential) => differential,
            None => self.differential()?,
        };
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        for coefficients in source
            .weight
            .into_iter()
            .chain(Some(speed_squared.as_slice()))
        {
            match polynomial_is_nonzero_on_parameter_range(coefficients, range, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let domain = CurveParameterDomain2::new(range, None);
        let weight = source
            .weight
            .map_or_else(|| vec![Real::one()], ToOwned::to_owned);
        let delta_x =
            polynomial_subtract(source.x_numerator, &polynomial_scale(&weight, center.x()));
        let delta_y =
            polynomial_subtract(source.y_numerator, &polynomial_scale(&weight, center.y()));
        let distance_square_delta = self.distance() * self.distance() - radius_squared;
        let radial = polynomial_add(
            &polynomial_add(
                &polynomial_multiply(&delta_x, &delta_x),
                &polynomial_multiply(&delta_y, &delta_y),
            ),
            &polynomial_scale(
                &polynomial_multiply(&weight, &weight),
                &distance_square_delta,
            ),
        );
        let normal_projection = polynomial_subtract(
            &polynomial_multiply(&delta_y, &differential.tangent_x),
            &polynomial_multiply(&delta_x, &differential.tangent_y),
        );
        let normal = polynomial_scale(
            &polynomial_multiply(&weight, &normal_projection),
            &(Real::from(2_u8) * self.distance()),
        );
        // A zero offset is the source itself. Its unsquared radial equation
        // already owns every circle contact and its oriented derivative;
        // squaring would double roots and discard transverse sign evidence.
        let zero_distance = self.distance().zero_status() == ZeroKnowledge::Zero;
        let radial_derivative = zero_distance
            .then(|| polynomial_derivative(&radial))
            .transpose()?;
        let mut eliminant = if zero_distance {
            radial.clone()
        } else {
            polynomial_subtract(
                &polynomial_multiply(&polynomial_multiply(&radial, &radial), &speed_squared),
                &polynomial_multiply(&normal, &normal),
            )
        };
        let mut certified_parameters: Vec<(&Real, u8)> = decided!(
            crate::storage::workspace(certified_tangent_parameters.len()),
            Ok
        );
        for (parameter, multiplicity) in certified_tangent_parameters {
            if *multiplicity == 0 {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            // Speed is nonzero on this domain, so a certified multiplicity
            // m in radial^2 * speed^2 gives ceil(m/2) in the radial equation.
            let multiplicity = if zero_distance {
                multiplicity.div_ceil(2)
            } else {
                *multiplicity
            };
            if let Some(index) = certified_parameters
                .iter()
                .position(|(retained, _)| *retained == parameter)
            {
                let previous_multiplicity = certified_parameters[index].1;
                if previous_multiplicity >= multiplicity {
                    continue;
                }
                for _ in previous_multiplicity..multiplicity {
                    eliminant = decided!(deflate_at_root(&eliminant, parameter), Ok);
                }
                certified_parameters[index].1 = multiplicity;
                continue;
            }
            for _ in 0..multiplicity {
                eliminant = decided!(deflate_at_root(&eliminant, parameter), Ok);
            }
            certified_parameters.push((parameter, multiplicity));
        }
        let candidate_polynomial = match polynomial_from_coefficients(eliminant, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let candidates = decided!(domain.finite_roots(&candidate_polynomial, policy)?, Ok);
        // The batch cannot report uncertainty per root if it could
        // not reserve the classification list. Preserve that refusal
        // on the same channel as an individual blocked proof.
        let simple_roots =
            match candidate_polynomial.simple_root_classifications(&candidates, policy) {
                Ok(roots) => roots,
                Err(CurveError::UncertainFiniteCurveProjection { reason })
                    if reason.is_resource_failure() =>
                {
                    return Ok(Classification::Uncertain(reason));
                }
                Err(error) => return Err(error),
            };
        let candidate_derivative = polynomial_derivative(candidate_polynomial.coefficients())?;
        let mut retained = decided!(
            crate::storage::workspace(candidates.len().saturating_add(certified_parameters.len())),
            Ok
        );
        for (candidate, simple_root) in candidates.into_iter().zip(simple_roots) {
            let simple_root = decided!(optional_predicate(simple_root), Ok);
            let radial_sign = decided!(
                signed_coefficients_at_parameter(&radial, &candidate, policy)?,
                Ok
            );
            let normal_sign = decided!(
                signed_coefficients_at_parameter(&normal, &candidate, policy)?,
                Ok
            );
            match (radial_sign, normal_sign) {
                (RealSign::Zero, RealSign::Zero)
                | (RealSign::Positive, RealSign::Negative)
                | (RealSign::Negative, RealSign::Positive) => {
                    let radial_crossing_sign = if let Some(derivative) = &radial_derivative {
                        // At incidence, d(|P-C|^2-R^2)/dt = radial'/weight^2.
                        // The denominator is positive even for a negative gauge.
                        decided!(
                            optional_predicate(signed_coefficients_at_parameter(
                                derivative, &candidate, policy
                            )?),
                            Ok
                        )
                    } else if simple_root == Some(true) && radial_sign != RealSign::Zero {
                        let derivative_sign = match signed_coefficients_at_parameter(
                            &candidate_derivative,
                            &candidate,
                            policy,
                        )? {
                            Classification::Decided(
                                sign @ (RealSign::Positive | RealSign::Negative),
                            ) => sign,
                            Classification::Decided(RealSign::Zero) => {
                                return Err(CurveError::Topology(
                                    "a certified simple circle-incidence root had zero derivative"
                                        .into(),
                                ));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        };
                        let mut squared_derivative_sign = derivative_sign;
                        for (deflated_parameter, multiplicity) in &certified_parameters {
                            if multiplicity % 2 == 0 {
                                continue;
                            }
                            match candidate.cmp_by_refinement_with_policy(
                                &BezierParameter2::Exact((*deflated_parameter).clone()),
                                policy,
                            )? {
                                Classification::Decided(std::cmp::Ordering::Less) => {
                                    squared_derivative_sign = match squared_derivative_sign {
                                        RealSign::Positive => RealSign::Negative,
                                        RealSign::Negative => RealSign::Positive,
                                        RealSign::Zero => unreachable!(
                                            "a simple quotient root has nonzero derivative"
                                        ),
                                    };
                                }
                                Classification::Decided(std::cmp::Ordering::Greater) => {}
                                Classification::Decided(std::cmp::Ordering::Equal) => {
                                    return Err(CurveError::Topology(
                                        "a residual circle-incidence root duplicated a deflated tangent"
                                            .into(),
                                    ));
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        Some(if squared_derivative_sign == radial_sign {
                            RealSign::Positive
                        } else {
                            RealSign::Negative
                        })
                    } else if simple_root == Some(false) && radial_sign != RealSign::Zero {
                        // The other speed sheet is nonzero when radial != 0.
                        // A repeated norm root therefore proves zero radial
                        // derivative on the selected sheet. Retain this as a
                        // tangent certificate only on a regular target branch;
                        // a zero offset derivative needs its one-sided frame.
                        let scale = policy.strict_predicate_pass(|| {
                            self.parallel_derivative_scale_sign(&candidate.clone().into(), policy)
                        })?;
                        match decided!(optional_predicate(scale), Ok) {
                            Some(RealSign::Positive | RealSign::Negative) => Some(RealSign::Zero),
                            Some(RealSign::Zero) | None => None,
                        }
                    } else {
                        None
                    };
                    retained.push((candidate, radial_crossing_sign));
                }
                (RealSign::Positive, RealSign::Positive)
                | (RealSign::Negative, RealSign::Negative) => {}
                (RealSign::Zero, RealSign::Positive | RealSign::Negative)
                | (RealSign::Positive | RealSign::Negative, RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "squared parallel-circle candidate lost its exact mate".into(),
                    ));
                }
            }
        }
        for (parameter, _) in certified_parameters {
            match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            let candidate = BezierParameter2::Exact(parameter.clone());
            let mut insert_at = retained.len();
            for (index, existing) in retained.iter_mut().enumerate() {
                let ordering = candidate.cmp_by_refinement_with_policy(&existing.0, policy)?;
                match ordering {
                    Classification::Decided(std::cmp::Ordering::Less) => {
                        insert_at = index;
                        break;
                    }
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        // A construction certificate is a lower bound on the
                        // contact order. If a residual factor remains at the
                        // same parameter, it is still the certified tangent,
                        // never a transverse root of the quotient.
                        *existing = (candidate.clone(), Some(RealSign::Zero));
                        insert_at = usize::MAX;
                        break;
                    }
                    Classification::Decided(std::cmp::Ordering::Greater) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if insert_at != usize::MAX {
                retained.insert(insert_at, (candidate, Some(RealSign::Zero)));
            }
        }
        Ok(decided_after_work(retained))
    }

    /// Replays an ordinary center parameter over a finite candidate range
    /// and, when requested, the regular ray incident to that same chart.
    pub(super) fn fixed_distance_incidence_from_parameter_with_domain(
        &self,
        center_parallel: &Self,
        center_parameter: &BezierParameter2,
        radius_squared: &Real,
        isolation_range: &CurveParameterRange2,
        incident_direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameter2>>> {
        let BezierParameter2::Algebraic(center_parameter) = center_parameter else {
            let center_parameter = center_parameter
                .scalar()
                .expect("represented fixed-distance center has an exact parameter");
            let center = decided!(
                center_parallel.point_at_with_policy(center_parameter, policy)?,
                Ok
            );
            let mut parameters = if real_sign(self.distance(), &CurveContext::STRICT)
                == Some(RealSign::Zero)
            {
                let roots = decided!(
                    self.source_circle_incidence(&center, radius_squared, isolation_range, policy)?,
                    Ok
                );
                let mut cuts = decided!(crate::storage::workspace(roots.len()), Ok);
                cuts.extend(roots.into_iter().map(CurveParameter2::from));
                cuts
            } else {
                let contacts = decided!(
                    self.circle_incidence_with_point_evidence(
                        &center,
                        radius_squared,
                        isolation_range,
                        &[],
                        policy
                    )?,
                    Ok
                );
                let mut cuts = decided!(crate::storage::workspace(contacts.len()), Ok);
                cuts.extend(
                    contacts
                        .into_iter()
                        .map(|contact| CurveParameter2::from(contact.parameter)),
                );
                cuts
            };
            if let Some(direction) = incident_direction {
                let endpoint = CurveParameter2::from(center_parameter.clone());
                let incident = decided!(
                    self.incident_domain_from_parameter(&endpoint, direction, policy)?,
                    Ok
                );
                let exterior = decided!(
                    self.circle_incidence_on_incident_ray(
                        &center,
                        radius_squared,
                        &incident,
                        policy,
                    )?,
                    Ok
                );
                let domain = CurveParameterDomain2::new(isolation_range, None);
                for (root, _) in exterior {
                    decided!(
                        append_extension_cut(&mut parameters, root.into(), domain, policy)?,
                        Ok
                    );
                }
            }
            return Ok(decided_after_work(parameters));
        };

        if real_sign(self.distance(), &CurveContext::STRICT) == Some(RealSign::Zero)
            && real_sign(center_parallel.distance(), &CurveContext::STRICT) == Some(RealSign::Zero)
        {
            let incidence = decided!(
                parallel_source_fixed_distance_incidence(
                    center_parallel,
                    self,
                    radius_squared,
                    &CurveParameter2::from(BezierParameter2::Algebraic(center_parameter.clone())),
                    isolation_range,
                    policy,
                )?,
                Ok
            );
            let incidence = decided!(
                reduce_algebraic_cusp_bivariate(incidence, center_parameter, policy)?,
                Ok
            );
            return self.fixed_distance_candidate_parameters(
                &incidence,
                center_parameter,
                isolation_range,
                incident_direction,
                policy,
            );
        }

        let BezierParallelFixedDistanceSystem2 {
            incidence,
            center_speed_squared,
            candidate_speed_squared,
            squared_branch,
            circle,
        } = decided!(
            parallel_fixed_distance_system(
                center_parallel,
                self,
                radius_squared,
                isolation_range,
                &CurveParameter2::from(BezierParameter2::Algebraic(center_parameter.clone())),
                policy,
            )?,
            Ok
        );
        // Polynomial source speeds make the authored distance relation
        // polynomial on each regular cell. Project that relation directly;
        // replaying a twice-squared equation would introduce avoidable
        // conjugates and repeated refinement of equivalent square roots.
        let center_scalar =
            CurveParameter2::from(BezierParameter2::Algebraic(center_parameter.clone()));
        let connected = incident_direction.is_none()
            || matches!(
                CurveParameterDomain2::new(isolation_range, None)
                    .contains_finite_parameter(&center_scalar, policy)?,
                Classification::Decided(true)
            );
        if connected
            && let (
                Classification::Decided(Some(center_speed)),
                Classification::Decided(Some(candidate_speed)),
            ) = (
                positive_polynomial_speed_at(
                    &decided!(
                        coefficient_storage(bivariate_specialize_second(
                            &center_speed_squared,
                            &Real::zero()
                        )),
                        Ok
                    ),
                    &center_scalar,
                    policy,
                )?,
                positive_polynomial_speed_at(
                    &decided!(
                        coefficient_storage(bivariate_specialize_first(
                            &candidate_speed_squared,
                            &Real::zero()
                        )),
                        Ok
                    ),
                    isolation_range.start(),
                    policy,
                )?,
            )
        {
            let incidence =
                collapse_two_normal_polynomial_speeds(&circle, &center_speed, &candidate_speed)?;
            let incidence = decided!(
                reduce_algebraic_cusp_bivariate(incidence, center_parameter, policy)?,
                Ok
            );
            return self.fixed_distance_candidate_parameters(
                &incidence,
                center_parameter,
                isolation_range,
                incident_direction,
                policy,
            );
        }
        let incidence = decided!(
            reduce_algebraic_cusp_bivariate(incidence, center_parameter, policy)?,
            Ok
        );
        let center_speed_squared = decided!(
            reduce_algebraic_cusp_bivariate(center_speed_squared, center_parameter, policy,)?,
            Ok
        );
        let reduce_expression = |expression| {
            reduce_algebraic_cusp_radical_expression(expression, center_parameter, policy)
        };
        let squared_branch = decided!(reduce_expression(squared_branch)?, Ok);
        let center_term = decided!(
            reduce_expression(BezierAlgebraicCuspTwoTermExpression2 {
                rational: circle.rational,
                radical: circle.center,
            })?,
            Ok
        );
        let candidate_term = decided!(
            reduce_expression(BezierAlgebraicCuspTwoTermExpression2 {
                rational: circle.candidate,
                radical: circle.product,
            })?,
            Ok
        );
        let circle = BezierParallelTwoNormalExpression2 {
            product: candidate_term.radical.clone(),
            center: center_term.radical.clone(),
            candidate: candidate_term.rational.clone(),
            rational: center_term.rational.clone(),
        };
        let candidates = decided!(
            self.fixed_distance_candidate_parameters(
                &incidence,
                center_parameter,
                isolation_range,
                incident_direction,
                policy,
            )?,
            Ok
        );

        let center_parameter = BezierParameter2::Algebraic(center_parameter.clone());
        let radical_sign = |expression: &BezierAlgebraicCuspTwoTermExpression2,
                            candidate: &CurveParameter2| {
            if let Some(candidate) = candidate.as_bezier_parameter() {
                algebraic_cusp_selected_square_root_sum_sign(
                    &incidence,
                    expression,
                    &center_speed_squared,
                    &center_parameter,
                    candidate,
                    policy,
                )
            } else if let Some(candidate) = candidate.as_selected_fiber() {
                candidate.square_root_sum_sign(expression, &center_speed_squared, policy)
            } else {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        };
        let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
        for candidate in candidates {
            if let Some(parameter) = candidate.as_selected_fiber() {
                let sign = parameter.two_normal_sum_sign(
                    &circle,
                    &center_speed_squared,
                    &candidate_speed_squared,
                    policy,
                )?;
                match sign {
                    Classification::Decided(RealSign::Zero) => retained.push(candidate),
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                continue;
            }
            match radical_sign(&squared_branch, &candidate)? {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let center_sign = decided!(radical_sign(&center_term, &candidate)?, Ok);
            let candidate_sign = decided!(radical_sign(&candidate_term, &candidate)?, Ok);
            match (center_sign, candidate_sign) {
                (RealSign::Zero, RealSign::Zero)
                | (RealSign::Positive, RealSign::Negative)
                | (RealSign::Negative, RealSign::Positive) => retained.push(candidate),
                (RealSign::Positive, RealSign::Positive)
                | (RealSign::Negative, RealSign::Negative) => {}
                (RealSign::Zero, RealSign::Positive | RealSign::Negative)
                | (RealSign::Positive | RealSign::Negative, RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "fixed-distance radical candidate lost its exact mate".into(),
                    ));
                }
            }
        }
        Ok(decided_after_work(retained))
    }

    /// Isolate fixed-distance candidates over a selected center. Use direct fiber
    /// isolation for large center degrees and a bounded reduced projection otherwise.
    /// Filter the finite range and append requested bridge and ray roots before the
    /// incident barrier.
    pub(super) fn fixed_distance_candidate_parameters(
        &self,
        incidence: &BivariatePolynomial,
        center_parameter: &BezierAlgebraicParameter2,
        isolation_range: &CurveParameterRange2,
        incident_direction: Option<BezierParameterRayDirection2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameter2>>> {
        let finite_range = isolation_range;
        let domain = CurveParameterDomain2::new(finite_range, None);
        let mut candidates =
            if center_parameter.polynomial().degree() > MAX_FIXED_DISTANCE_QUOTIENT_DEGREE {
                // A global norm multiplies the candidate degree by the selected
                // center field degree. Retain high-degree contacts directly in
                // Q(alpha), sharing the reduced incidence across every root.
                let (_, [isolation_lower, isolation_upper]) =
                    decided!(domain.finite_envelope(policy)?, Ok);
                let roots = match selected_fiber_parameters_in_interval(
                    incidence,
                    center_parameter,
                    isolation_lower,
                    isolation_upper,
                    policy,
                )? {
                    Classification::Decided(Some(roots)) => roots,
                    Classification::Decided(None) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                decided!(
                    finite_distance_cuts(
                        roots.into_iter().map(CurveParameter2::from_selected_fiber),
                        domain,
                        policy
                    )?,
                    Ok
                )
            } else {
                match algebraic_selected_reduced_fiber_parameters_with_resultant_limit(
                    incidence,
                    center_parameter,
                    MAX_FIXED_DISTANCE_RESULTANT_DEGREE,
                    MAX_FIXED_DISTANCE_QUOTIENT_DEGREE,
                    finite_range,
                    policy,
                )? {
                    Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                        candidates,
                    )) => decided!(
                        finite_distance_cuts(
                            candidates.into_iter().map(CurveParameter2::from),
                            domain,
                            policy
                        )?,
                        Ok
                    ),
                    Classification::Decided(
                        BezierAlgebraicFiberProjection2::IdenticallyZero
                        | BezierAlgebraicFiberProjection2::Degenerate,
                    ) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            };
        let Some(direction) = incident_direction else {
            return Ok(decided_after_work(candidates));
        };
        let center = BezierParameter2::Algebraic(center_parameter.clone());
        let incident = decided!(
            self.incident_domain_from_parameter(&center.clone().into(), direction, policy)?,
            Ok
        );
        if let Some(interval) = incident.bridge() {
            let adjacent = match selected_fiber_parameters_in_interval(
                incidence,
                center_parameter,
                interval.start(),
                interval.end(),
                policy,
            )? {
                Classification::Decided(Some(parameters)) => parameters,
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let bridge_start = candidates.len();
            for parameter in adjacent {
                let ordering = decided!(parameter.cmp_bezier_parameter(&center, policy)?, Ok);
                let beyond_endpoint = match direction {
                    BezierParameterRayDirection2::Decreasing => {
                        ordering == std::cmp::Ordering::Less
                    }
                    BezierParameterRayDirection2::Increasing => {
                        ordering == std::cmp::Ordering::Greater
                    }
                };
                if beyond_endpoint {
                    decided!(
                        append_extension_cut(
                            &mut candidates,
                            CurveParameter2::from_selected_fiber(parameter),
                            domain,
                            policy
                        )?,
                        Ok
                    );
                }
            }
            if direction == BezierParameterRayDirection2::Decreasing {
                candidates[bridge_start..].reverse();
            }
        }
        let exterior = match selected_fiber_parameters_on_incident_ray(
            incidence,
            center_parameter,
            incident.anchor(),
            incident.direction(),
            incident.barrier(),
            policy,
        )? {
            Classification::Decided(Some(parameters)) => parameters,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        for parameter in exterior {
            decided!(
                append_extension_cut(
                    &mut candidates,
                    CurveParameter2::from_selected_fiber(parameter),
                    domain,
                    policy
                )?,
                Ok
            );
        }
        Ok(decided_after_work(candidates))
    }

    /// Returns two inverse rational-quadratic parameter charts on a supporting
    /// circle as rational functions of this parallel's source parameter.
    ///
    /// A line through the conic start and a circle point gives the ordinary
    /// rational inverse `u=2A/(2A-B)`. Parallel coordinates contain
    /// `1/sqrt(S)`, but on circle incidence the selected equation
    /// `radial + normal/sqrt(S)=0` eliminates that radical. The resulting two
    /// power-basis polynomials let `rational_parameter_image` carry an isolated
    /// parallel root directly into the conic parameter tower. Start- and
    /// end-anchored charts cover one another's projective denominator pole.
    /// Radical elimination requires a nonzero divisor at every queried root.
    /// Otherwise a certified rational parallel can supply the coordinates
    /// directly, without cancelling an exceptional incidence fiber.
    /// No parameters or no certified chart gives `None`. Resource failures
    /// prevent both the exceptional-fiber fallback and chart publication.
    pub(super) fn circle_rational_quadratic_parameter_maps<'a>(
        &self,
        center: &Point2,
        radius_squared: &Real,
        conic: &RationalQuadraticBezier2,
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        parameters: impl IntoIterator<Item = &'a BezierParameter2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CircleParameterCharts>>> {
        decided!(decided_after_work(()), Ok);
        let mut parameters = parameters.into_iter().peekable();
        if parameters.peek().is_none() {
            return Ok(Classification::Decided(None));
        }
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let (tangent_x, tangent_y) = tangent_field
            .map(|field| (&field.x[..], &field.y[..]))
            .unwrap_or((&differential.tangent_x, &differential.tangent_y));
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let weighted = |coordinate: &Real| polynomial_scale(weight, coordinate);
        let delta_x = polynomial_subtract(source.x_numerator, &weighted(center.x()));
        let delta_y = polynomial_subtract(source.y_numerator, &weighted(center.y()));
        let distance_square_delta = self.distance() * self.distance() - radius_squared;
        let radial = polynomial_add(
            &polynomial_add(
                &polynomial_multiply(&delta_x, &delta_x),
                &polynomial_multiply(&delta_y, &delta_y),
            ),
            &polynomial_scale(&polynomial_multiply(weight, weight), &distance_square_delta),
        );
        let normal_projection = polynomial_subtract(
            &polynomial_multiply(&delta_y, tangent_x),
            &polynomial_multiply(&delta_x, tangent_y),
        );
        let normal = polynomial_scale(
            &polynomial_multiply(weight, &normal_projection),
            &(Real::from(2_u8) * self.distance()),
        );
        let strict = policy.strict_counterpart();
        let mut rational_parallel = None;
        for parameter in parameters {
            let divisor = signed_coefficients_at_parameter(&normal, parameter, &strict)?;
            if !matches!(
                decided!(optional_predicate(divisor), Ok),
                Some(RealSign::Positive | RealSign::Negative)
            ) {
                // At radial = normal = 0 the incidence equation cannot
                // eliminate the speed radical. A certified rational parallel
                // supplies the original coordinates instead; otherwise keep
                // the exceptional fiber for the general contact authority.
                if tangent_field.is_none()
                    && let Some(curve) = decided!(
                        optional_specialization(
                            self.exact_rational_parallel_component(&CurveContext::STRICT)?
                        ),
                        Ok
                    )
                {
                    rational_parallel = Some(curve);
                    break;
                }
                return Ok(Classification::Decided(None));
            }
        }
        let rational_parallel = rational_parallel
            .as_ref()
            .map(RationalBezier2::homogeneous_power_basis)
            .transpose()?;
        let lifted_line = |anchor: &Point2, point: &Point2| {
            let (line_x, line_y) = point.delta_from(anchor);
            if let Some(source) = rational_parallel {
                return polynomial_subtract(
                    &polynomial_scale(
                        &polynomial_subtract(
                            &source.x_numerator,
                            &polynomial_scale(&source.weight, anchor.x()),
                        ),
                        &line_y,
                    ),
                    &polynomial_scale(
                        &polynomial_subtract(
                            &source.y_numerator,
                            &polynomial_scale(&source.weight, anchor.y()),
                        ),
                        &line_x,
                    ),
                );
            }
            let source_from_start_x =
                polynomial_subtract(source.x_numerator, &weighted(anchor.x()));
            let source_from_start_y =
                polynomial_subtract(source.y_numerator, &weighted(anchor.y()));
            let source_line = polynomial_subtract(
                &polynomial_scale(&source_from_start_x, &line_y),
                &polynomial_scale(&source_from_start_y, &line_x),
            );
            let radical_line = polynomial_scale(
                &polynomial_add(
                    &polynomial_scale(tangent_y, &line_y),
                    &polynomial_scale(tangent_x, &line_x),
                ),
                &(-self.distance().clone()),
            );
            polynomial_subtract(
                &polynomial_multiply(&source_line, &normal),
                &polynomial_multiply(weight, &polynomial_multiply(&radical_line, &radial)),
            )
        };
        let chart =
            |anchor: &Point2, opposite: &Point2, opposite_weight: &Real, complement: bool| {
                let control_line = polynomial_scale(
                    &lifted_line(anchor, conic.control()),
                    conic.control_weight(),
                );
                let opposite_line =
                    polynomial_scale(&lifted_line(anchor, opposite), opposite_weight);
                let direct_numerator = polynomial_scale(&control_line, &Real::from(2_u8));
                let denominator = polynomial_subtract(&direct_numerator, &opposite_line);
                if complement {
                    (
                        polynomial_subtract(&denominator, &direct_numerator),
                        denominator,
                    )
                } else {
                    (direct_numerator, denominator)
                }
            };
        Ok(decided_after_work(Some([
            chart(conic.start(), conic.end(), conic.end_weight(), false),
            chart(conic.end(), conic.start(), conic.start_weight(), true),
        ])))
    }

    /// Uses a caller-certified nonzero direction and retained tangencies for
    /// the same supporting line.
    ///
    /// Scaling a line direction does not change incidence. Retained line and
    /// chord carriers already own an exact unit tangent, and reusing it avoids
    /// carrying a large endpoint-difference scale through the Sturm sequence.
    /// The finite range always owns root enumeration and regularity checks.
    /// Regularizing its source requires a certified regular interior; that
    /// orientation owns the normal sheet at stationary boundary contacts.
    pub(crate) fn supporting_line_incidence_with_direction(
        &self,
        line: &LineSeg2,
        direction: (&Real, &Real),
        rational_offset: Option<(&LineSeg2, &Real)>,
        certified_tangencies: &[Real],
        range: &CurveParameterRange2,
        regularize_source: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        let tangent_field = if regularize_source {
            decided!(
                self.source_oriented_regularized_tangent_field(range, policy)?,
                Ok
            )
        } else {
            None
        };
        self.supporting_line_incidence_with_certified_contacts(
            line,
            Some(direction),
            rational_offset,
            &[],
            certified_tangencies,
            false,
            None,
            tangent_field.as_deref(),
            Some(range),
            policy,
        )
    }

    /// Returns every selected-branch supporting-line contact in the regular
    /// affine cell incident to one authored endpoint.
    ///
    /// The same squared line/normal equation as the finite-domain authority is
    /// isolated on the open incident ray. The first source-weight zero or
    /// tangent-speed zero is an exact projective/regularity barrier; contacts
    /// at or beyond it belong to another analytic component and are excluded.
    /// Roots remain in order away from `anchor`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn supporting_line_incidence_on_incident_ray_with_direction(
        &self,
        line: &LineSeg2,
        direction_x: &Real,
        direction_y: &Real,
        incident: &BezierParallelIncidentDomain2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        let anchor = incident.anchor();
        let direction = incident.direction();
        if incident.barrier() == Some(&BezierParameter2::Exact(anchor.clone())) {
            return Ok(Classification::Decided(
                BezierParallelIncidence2::Parameters(Vec::new()),
            ));
        }
        match real_sign(self.distance(), policy) {
            Some(RealSign::Positive | RealSign::Negative) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }

        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let speed_squared = parallel_speed_squared_polynomial(differential)?;

        let weighted_start = |coordinate: &Real| match source.weight {
            Some(weight) => polynomial_scale(weight, coordinate),
            None => vec![coordinate.clone()],
        };
        let source_from_start_x =
            polynomial_subtract(source.x_numerator, &weighted_start(line.start().x()));
        let source_from_start_y =
            polynomial_subtract(source.y_numerator, &weighted_start(line.start().y()));
        let line_numerator = polynomial_subtract(
            &polynomial_scale(&source_from_start_y, direction_x),
            &polynomial_scale(&source_from_start_x, direction_y),
        );
        let normal_projection = polynomial_add(
            &polynomial_scale(&differential.tangent_x, direction_x),
            &polynomial_scale(&differential.tangent_y, direction_y),
        );
        let signed_normal_term = polynomial_scale(&normal_projection, self.distance());
        let signed_normal_term = match source.weight {
            Some(weight) => polynomial_multiply(&signed_normal_term, weight),
            None => signed_normal_term,
        };
        let line_polynomial = decided!(
            polynomial_from_coefficients(line_numerator.clone(), policy)?,
            Ok
        );
        let normal_polynomial = decided!(
            polynomial_from_coefficients(signed_normal_term.clone(), policy)?,
            Ok
        );
        let retain_before_barrier =
            |parameters: Vec<BezierParameter2>| -> CurveResult<Classification<Vec<_>>> {
                retain_parameters_before_incident_barrier(
                    parameters,
                    incident.barrier(),
                    direction,
                    policy,
                )
            };
        let (line_polynomial, normal_polynomial) = match (line_polynomial, normal_polynomial) {
            (None, None) => {
                return Ok(Classification::Decided(
                    BezierParallelIncidence2::EntireCurve,
                ));
            }
            (Some(polynomial), None) | (None, Some(polynomial)) => {
                let parameters = decided!(
                    polynomial.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
                    Ok
                );
                return Ok(
                    retain_before_barrier(parameters)?.map(BezierParallelIncidence2::Parameters)
                );
            }
            (Some(line), Some(normal)) => (line, normal),
        };

        let squared_relation = polynomial_subtract(
            &polynomial_multiply(
                &polynomial_multiply(&line_numerator, &line_numerator),
                &speed_squared,
            ),
            &polynomial_multiply(&signed_normal_term, &signed_normal_term),
        );
        let squared_polynomial =
            decided!(polynomial_from_coefficients(squared_relation, policy)?, Ok);
        let Some(squared_polynomial) = squared_polynomial else {
            let line_sign = decided!(
                polynomial_incident_anchor_sign(&line_polynomial, anchor, direction, policy,),
                Ok
            );
            let normal_sign = decided!(
                polynomial_incident_anchor_sign(&normal_polynomial, anchor, direction, policy,),
                Ok
            );
            if real_signs_are_opposite(line_sign, normal_sign) {
                return Ok(Classification::Decided(
                    BezierParallelIncidence2::EntireCurve,
                ));
            }
            let parameters = decided!(
                line_polynomial
                    .isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
                Ok
            );
            return Ok(retain_before_barrier(parameters)?.map(BezierParallelIncidence2::Parameters));
        };

        let parameters = decided!(
            squared_polynomial.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
            Ok
        );
        let parameters = decided!(retain_before_barrier(parameters)?, Ok);
        let branch_product = polynomial_multiply(&line_numerator, &signed_normal_term);
        let mut retained = Vec::with_capacity(parameters.len());
        for parameter in parameters {
            let branch_sign =
                match signed_coefficients_at_parameter(&branch_product, &parameter, policy)? {
                    Classification::Decided(sign) => sign,
                    Classification::Uncertain(_) => {
                        let line_sign = signed_coefficients_at_parameter(
                            line_polynomial.coefficients(),
                            &parameter,
                            policy,
                        )?;
                        let normal_sign = signed_coefficients_at_parameter(
                            normal_polynomial.coefficients(),
                            &parameter,
                            policy,
                        )?;
                        match (line_sign, normal_sign) {
                            (Classification::Decided(line), Classification::Decided(normal)) => {
                                product_sign(line, normal)
                            }
                            (Classification::Uncertain(reason), _)
                            | (_, Classification::Uncertain(reason)) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                };
            match branch_sign {
                RealSign::Negative => retained.push(parameter),
                RealSign::Positive => {}
                RealSign::Zero => {
                    let line_sign = decided!(
                        signed_coefficients_at_parameter(
                            line_polynomial.coefficients(),
                            &parameter,
                            policy,
                        )?,
                        Ok
                    );
                    let normal_sign = decided!(
                        signed_coefficients_at_parameter(
                            normal_polynomial.coefficients(),
                            &parameter,
                            policy,
                        )?,
                        Ok
                    );
                    match (line_sign, normal_sign) {
                        (RealSign::Zero, RealSign::Zero)
                        | (RealSign::Positive, RealSign::Negative)
                        | (RealSign::Negative, RealSign::Positive) => retained.push(parameter),
                        (RealSign::Positive, RealSign::Positive)
                        | (RealSign::Negative, RealSign::Negative) => {}
                        (RealSign::Zero, RealSign::Positive | RealSign::Negative)
                        | (RealSign::Positive | RealSign::Negative, RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "squared parallel-line candidate lost its exact mate".into(),
                            ));
                        }
                    }
                }
            }
        }
        Ok(Classification::Decided(
            BezierParallelIncidence2::Parameters(retained),
        ))
    }

    /// Returns the unsigned squared-incidence candidates for one supporting
    /// line. This is a finite-carrier rejection aid: callers may prove that
    /// every point from either normal branch lies outside their retained
    /// segment before paying for the selected-branch sign at an algebraic
    /// root. Candidates that survive finite clipping must still pass the
    /// ordinary selected-branch relation. A refused work charge blocks even a
    /// vanishing polynomial whose candidate set would be the entire range.
    pub(crate) fn supporting_line_squared_incidence(
        &self,
        line: &LineSeg2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let distance_sign = match real_sign(self.distance(), policy) {
            Some(sign) => sign,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let source = self.source_power_basis()?;
        let weighted_start = |coordinate: &Real| match source.weight {
            Some(weight) => polynomial_scale(weight, coordinate),
            None => vec![coordinate.clone()],
        };
        let source_from_start_x =
            polynomial_subtract(source.x_numerator, &weighted_start(line.start().x()));
        let source_from_start_y =
            polynomial_subtract(source.y_numerator, &weighted_start(line.start().y()));
        let (line_x, line_y) = line.delta();
        let line_numerator = polynomial_subtract(
            &polynomial_scale(&source_from_start_y, &line_x),
            &polynomial_scale(&source_from_start_x, &line_y),
        );
        // This polynomial only enumerates a superset. Poles and undefined
        // normals must not narrow its domain before exact branch replay.
        let coefficients = if distance_sign == RealSign::Zero {
            line_numerator
        } else {
            let differential = self.differential()?;
            let normal_projection = polynomial_add(
                &polynomial_scale(&differential.tangent_x, &line_x),
                &polynomial_scale(&differential.tangent_y, &line_y),
            );
            let signed_normal_term = polynomial_scale(&normal_projection, self.distance());
            let signed_normal_term = match source.weight {
                Some(weight) => polynomial_multiply(&signed_normal_term, weight),
                None => signed_normal_term,
            };
            polynomial_subtract(
                &polynomial_multiply(
                    &polynomial_multiply(&line_numerator, &line_numerator),
                    &parallel_speed_squared_polynomial(differential)?,
                ),
                &polynomial_multiply(&signed_normal_term, &signed_normal_term),
            )
        };
        let candidates = match polynomial_from_coefficients(coefficients, policy)? {
            Classification::Decided(Some(polynomial)) => CurveParameterDomain2::new(range, None)
                .finite_roots(&polynomial, policy)?
                .map(BezierParallelIncidence2::Parameters),
            Classification::Decided(None) => {
                Classification::Decided(BezierParallelIncidence2::EntireCurve)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        };
        Ok(classification_after_work(candidates))
    }

    /// Recovers exact point and segment-parameter evidence for one certified
    /// supporting-line incidence parameter.
    ///
    /// For homogeneous source point `(X/W,Y/W)`, tangent numerator `H`, line
    /// direction `V`, and source-line numerator `L`, incidence gives
    ///
    /// `L/W + d(V dot H)/sqrt(H dot H) = 0`.
    ///
    /// When `D=V dot H` is nonzero this eliminates the radical from the
    /// parallel point:
    ///
    /// `Q=((XD+H_yL)/(WD), (YD-H_xL)/(WD))`.
    ///
    /// When `D=0`, certified incidence also has `L=0`; regularity then makes
    /// the left unit normal equal to the represented unit line direction up
    /// to the exact sign of `cross(H,V)`.  Thus both mathematical branches
    /// remain rational images of the selected source parameter.  The returned
    /// line parameter is absent exactly when the contact lies outside the
    /// finite segment domain `[0,1]`.
    pub(crate) fn supporting_line_contact_evidence(
        &self,
        line: &LineSeg2,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(CurvePoint2, Option<BezierParameter2>)>> {
        self.supporting_line_contact_evidence_impl(line, parameter, false, policy)
    }

    /// Recovers supporting-line contact evidence with an unclipped finite
    /// affine parameter on `line`. This is valid only after an incident-cell
    /// authority has excluded projective and regularity barriers.
    pub(crate) fn supporting_line_contact_evidence_affine(
        &self,
        line: &LineSeg2,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(CurvePoint2, Option<BezierParameter2>)>> {
        self.supporting_line_contact_evidence_impl(line, parameter, true, policy)
    }

    /// Recover the point and its parameter on the supplied line. Clipping may
    /// remove the segment parameter while retaining the supporting-line point.
    /// A retained algebraic expression can carry an unresolved scalar image
    /// when its denominator was already certified. Resource refusal is terminal.
    pub(super) fn supporting_line_contact_evidence_impl(
        &self,
        line: &LineSeg2,
        parameter: &BezierParameter2,
        affine_line_parameter: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(CurvePoint2, Option<BezierParameter2>)>> {
        if let Some(parameter) = parameter.scalar() {
            let point = decided!(self.point_at_with_policy(parameter, policy)?, Ok);
            let (line_x, line_y) = line.delta();
            let (from_start_x, from_start_y) = point.delta_from(line.start());
            let denominator = &line_x * &line_x + &line_y * &line_y;
            let line_parameter = ((from_start_x * &line_x + from_start_y * &line_y) / denominator)?;
            let line_parameter = if affine_line_parameter {
                Some(BezierParameter2::Exact(line_parameter))
            } else {
                match in_closed_unit_interval(&line_parameter, policy) {
                    Some(true) => Some(BezierParameter2::Exact(line_parameter)),
                    Some(false) => None,
                    None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
                }
            };
            return Ok(classification_after_work(Classification::Decided((
                point.into(),
                line_parameter,
            ))));
        }

        let BezierParameter2::Algebraic(algebraic_parameter) = parameter else {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        };
        let source = self.source_power_basis()?;
        if let Classification::Uncertain(reason) =
            Self::certify_finite_source(&source, &CurveContext::STRICT)?
        {
            return Ok(Classification::Uncertain(reason));
        }
        let differential = self.differential()?;
        if let Classification::Uncertain(reason) =
            Self::certify_regular_differential(differential, &CurveContext::STRICT)?
        {
            return Ok(Classification::Uncertain(reason));
        }
        let weight = source
            .weight
            .map_or_else(|| vec![Real::one()], <[Real]>::to_vec);
        let weighted_start = |coordinate: &Real| polynomial_scale(&weight, coordinate);
        let source_from_start_x =
            polynomial_subtract(source.x_numerator, &weighted_start(line.start().x()));
        let source_from_start_y =
            polynomial_subtract(source.y_numerator, &weighted_start(line.start().y()));
        let (line_x, line_y) = line.delta();
        let line_numerator = polynomial_subtract(
            &polynomial_scale(&source_from_start_y, &line_x),
            &polynomial_scale(&source_from_start_x, &line_y),
        );
        let tangent_projection = polynomial_add(
            &polynomial_scale(&differential.tangent_x, &line_x),
            &polynomial_scale(&differential.tangent_y, &line_y),
        );
        let strict = &CurveContext::STRICT;
        let tangent_projection_sign = decided!(
            signed_coefficients_at_parameter(&tangent_projection, parameter, strict)?,
            Ok
        );

        let (x_numerator, y_numerator, denominator) = if tangent_projection_sign != RealSign::Zero {
            (
                polynomial_add(
                    &polynomial_multiply(source.x_numerator, &tangent_projection),
                    &polynomial_multiply(&differential.tangent_y, &line_numerator),
                ),
                polynomial_subtract(
                    &polynomial_multiply(source.y_numerator, &tangent_projection),
                    &polynomial_multiply(&differential.tangent_x, &line_numerator),
                ),
                polynomial_multiply(&weight, &tangent_projection),
            )
        } else {
            match signed_coefficients_at_parameter(&line_numerator, parameter, strict)? {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "parallel supporting-line incidence lost its exact zero-projection mate"
                            .to_owned(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let tangent_cross = polynomial_subtract(
                &polynomial_scale(&differential.tangent_x, &line_y),
                &polynomial_scale(&differential.tangent_y, &line_x),
            );
            let orientation =
                match signed_coefficients_at_parameter(&tangent_cross, parameter, strict)? {
                    Classification::Decided(RealSign::Positive) => Real::one(),
                    Classification::Decided(RealSign::Negative) => -Real::one(),
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "regular parallel tangent vanished at a supporting-line contact"
                                .to_owned(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            let line_length = (&line_x * &line_x + &line_y * &line_y).sqrt()?;
            let displacement = (self.distance() * orientation / line_length)?;
            (
                polynomial_add(
                    source.x_numerator,
                    &polynomial_scale(&weight, &(&line_x * &displacement)),
                ),
                polynomial_add(
                    source.y_numerator,
                    &polynomial_scale(&weight, &(&line_y * displacement)),
                ),
                weight,
            )
        };

        let from_start_x = polynomial_subtract(
            &x_numerator,
            &polynomial_scale(&denominator, line.start().x()),
        );
        let from_start_y = polynomial_subtract(
            &y_numerator,
            &polynomial_scale(&denominator, line.start().y()),
        );
        let line_parameter_numerator = polynomial_add(
            &polynomial_scale(&from_start_x, &line_x),
            &polynomial_scale(&from_start_y, &line_y),
        );
        let line_length_squared = &line_x * &line_x + &line_y * &line_y;
        let line_parameter_denominator = polynomial_scale(&denominator, &line_length_squared);
        let mut parameter_map = RationalParameterImageMap2::new(
            &line_parameter_numerator,
            &line_parameter_denominator,
            policy,
        );
        let line_parameter = match if affine_line_parameter {
            parameter_map.image_unbounded(parameter)
        } else {
            parameter_map.image(parameter)
        }? {
            Classification::Decided(parameter) => parameter,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };

        let image = rational_point_image_from_power_basis(
            algebraic_parameter,
            x_numerator.clone(),
            y_numerator.clone(),
            denominator.clone(),
            policy,
        )?;
        let image = match classification_after_work(image) {
            Classification::Decided(image) => image,
            Classification::Uncertain(UncertaintyReason::Boundary) => {
                return Err(CurveError::Topology(
                    "a certified supporting-line contact acquired a zero denominator".into(),
                ));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => {
                // The selected line parameter already certifies this affine denominator.
                RationalBezierAlgebraicPointImage2::from_retained_expression(
                    algebraic_parameter.clone(),
                    crate::bezier_algebraic_image::parameter_representation(
                        algebraic_parameter,
                        &policy.strict_counterpart(),
                    )?,
                    x_numerator,
                    y_numerator,
                    denominator,
                    "retained an exact analytic-parallel supporting-line contact",
                )?
            }
        };
        Ok(classification_after_work(Classification::Decided((
            CurvePoint2::from(image),
            line_parameter,
        ))))
    }

    /// Intersect the selected normal parallel with a supporting line on the retained
    /// range (the unit range by default). Remove supplied contact factors before
    /// isolation, reject roots on the conjugate sheet, then restore the known
    /// contacts in parameter order. A denied proof blocks publication of the
    /// parameter list and its optional contact kinds.
    pub(super) fn supporting_line_incidence_with_certified_contacts(
        &self,
        line: &LineSeg2,
        certified_direction: Option<(&Real, &Real)>,
        rational_offset: Option<(&LineSeg2, &Real)>,
        certified_crossings: &[Real],
        certified_tangencies: &[Real],
        deep_branch_refinement: bool,
        inferred_contact_kinds: Option<&mut Vec<Option<BezierLineContactKind>>>,
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        retained_range: Option<&CurveParameterRange2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelIncidence2>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let distance_sign = match real_sign(self.distance(), policy) {
            Some(sign) => sign,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let source = self.source_power_basis()?;
        let unit = CurveParameterRange2::unit();
        let range = retained_range.unwrap_or(&unit);
        let domain = CurveParameterDomain2::new(range, None);
        if let Some(weight) = source.weight {
            match polynomial_is_nonzero_on_parameter_range(weight, range, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let regularized_differential = tangent_field
            .map(BezierParallelDifferential2::from_field)
            .transpose()?;
        let differential = match regularized_differential.as_ref() {
            Some(differential) => differential,
            None => self.differential()?,
        };
        let weighted_start = |coordinate: &Real| match source.weight {
            Some(weight) => polynomial_scale(weight, coordinate),
            None => vec![coordinate.clone()],
        };
        let source_from_start_x =
            polynomial_subtract(source.x_numerator, &weighted_start(line.start().x()));
        let source_from_start_y =
            polynomial_subtract(source.y_numerator, &weighted_start(line.start().y()));
        let (line_x, line_y) = certified_direction.map_or_else(
            || line.delta(),
            |(line_x, line_y)| (line_x.clone(), line_y.clone()),
        );
        let line_numerator = polynomial_subtract(
            &polynomial_scale(&source_from_start_y, &line_x),
            &polynomial_scale(&source_from_start_x, &line_y),
        );
        let line_polynomial = decided!(
            polynomial_from_coefficients(line_numerator.clone(), policy)?,
            Ok
        );
        if distance_sign == RealSign::Zero {
            return match line_polynomial {
                Some(polynomial) => Ok(domain
                    .finite_roots(&polynomial, policy)?
                    .map(BezierParallelIncidence2::Parameters)),
                None => Ok(Classification::Decided(
                    BezierParallelIncidence2::EntireCurve,
                )),
            };
        }
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        match polynomial_is_nonzero_on_parameter_range(&speed_squared, range, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }

        let normal_projection = polynomial_add(
            &polynomial_scale(&differential.tangent_x, &line_x),
            &polynomial_scale(&differential.tangent_y, &line_y),
        );
        let signed_normal_term = polynomial_scale(&normal_projection, self.distance());
        let signed_normal_term = match source.weight {
            Some(weight) => polynomial_multiply(&signed_normal_term, weight),
            None => signed_normal_term,
        };
        let normal_polynomial = decided!(
            polynomial_from_coefficients(signed_normal_term.clone(), policy)?,
            Ok
        );
        let (line_polynomial, normal_polynomial) = match (line_polynomial, normal_polynomial) {
            (None, None) => {
                return Ok(Classification::Decided(
                    BezierParallelIncidence2::EntireCurve,
                ));
            }
            (Some(polynomial), None) | (None, Some(polynomial)) => {
                return Ok(domain
                    .finite_roots(&polynomial, policy)?
                    .map(BezierParallelIncidence2::Parameters));
            }
            (Some(line_polynomial), Some(normal_polynomial)) => {
                (line_polynomial, normal_polynomial)
            }
        };
        let branch_product = polynomial_multiply(&line_numerator, &signed_normal_term);
        let mut squared_relation = polynomial_subtract(
            &polynomial_multiply(
                &polynomial_multiply(&line_numerator, &line_numerator),
                &speed_squared,
            ),
            &polynomial_multiply(&signed_normal_term, &signed_normal_term),
        );
        // A line offset by a unit normal carries sqrt(|d|^2) in its start and
        // direction, so every root of the relation above would be retained
        // with lazy irrational coefficients. When the rational source line is
        // known, |d|^2 times that relation is R - X with rational R and
        // X = sd |d| X0; its rational norm R^2 - sd^2 |d|^2 X0^2 replaces it,
        // and each candidate keeps only the R - X factor.
        let rational_conjugate = rational_offset.and_then(|(source_line, signed_distance)| {
            let rational = |value: &Real| value.exact_rational_ref().is_some();
            let all_rational = |coefficients: &[Real]| coefficients.iter().all(rational);
            if !rational(signed_distance)
                || !rational(self.distance())
                || ![
                    source_line.start().x(),
                    source_line.start().y(),
                    source_line.end().x(),
                    source_line.end().y(),
                ]
                .into_iter()
                .all(rational)
                || !all_rational(source.x_numerator)
                || !all_rational(source.y_numerator)
                || !source.weight.is_none_or(all_rational)
                || !all_rational(&differential.tangent_x)
                || !all_rational(&differential.tangent_y)
                || !all_rational(&speed_squared)
            {
                return None;
            }
            let (delta_x, delta_y) = source_line.delta();
            let orientation = &delta_x * &line_x + &delta_y * &line_y;
            let (delta_x, delta_y) = match real_sign(&orientation, policy)? {
                RealSign::Positive => (delta_x, delta_y),
                RealSign::Negative => (-delta_x, -delta_y),
                RealSign::Zero => return None,
            };
            let weight = source
                .weight
                .map_or_else(|| vec![Real::one()], <[Real]>::to_vec);
            let weighted = |coordinate: &Real| polynomial_scale(&weight, coordinate);
            let from_x =
                polynomial_subtract(source.x_numerator, &weighted(source_line.start().x()));
            let from_y =
                polynomial_subtract(source.y_numerator, &weighted(source_line.start().y()));
            let cross = polynomial_subtract(
                &polynomial_scale(&from_y, &delta_x),
                &polynomial_scale(&from_x, &delta_y),
            );
            let normal = polynomial_multiply(
                &polynomial_scale(
                    &polynomial_add(
                        &polynomial_scale(&differential.tangent_x, &delta_x),
                        &polynomial_scale(&differential.tangent_y, &delta_y),
                    ),
                    self.distance(),
                ),
                &weight,
            );
            let norm_squared = &delta_x * &delta_x + &delta_y * &delta_y;
            let offset_squared = signed_distance * signed_distance * &norm_squared;
            let weighted_square = polynomial_multiply(&weight, &weight);
            let rational_part = polynomial_subtract(
                &polynomial_multiply(
                    &polynomial_add(
                        &polynomial_multiply(&cross, &cross),
                        &polynomial_scale(&weighted_square, &offset_squared),
                    ),
                    &speed_squared,
                ),
                &polynomial_multiply(&normal, &normal),
            );
            let radical_factor = polynomial_scale(
                &polynomial_multiply(&polynomial_multiply(&weight, &cross), &speed_squared),
                &Real::from(2_u8),
            );
            let norm = polynomial_subtract(
                &polynomial_multiply(&rational_part, &rational_part),
                &polynomial_scale(
                    &polynomial_multiply(&radical_factor, &radical_factor),
                    &offset_squared,
                ),
            );
            Some((
                norm,
                rational_part,
                radical_factor,
                real_sign(signed_distance, policy)?,
            ))
        });
        if let Some((norm, ..)) = &rational_conjugate {
            squared_relation = decided!(crate::storage::copy(norm), Ok);
        }
        for parameter in certified_crossings {
            squared_relation = decided!(deflate_at_root(&squared_relation, parameter), Ok);
        }
        for parameter in certified_tangencies {
            for _ in 0..2 {
                squared_relation = decided!(deflate_at_root(&squared_relation, parameter), Ok);
            }
        }
        let squared_polynomial = decided!(
            polynomial_from_coefficients(
                decided!(crate::storage::copy(&squared_relation), Ok),
                policy
            )?,
            Ok
        );
        let retained_range_is_strictly_disjoint = match retained_range {
            Some(range) => decided!(
                strict_polynomial_sign_on_curve_region_range(&squared_relation, range, policy)?,
                Ok
            )
            .is_some(),
            None => false,
        };
        let incidence = if retained_range_is_strictly_disjoint {
            BezierParallelIncidence2::Parameters(Vec::new())
        } else {
            match squared_polynomial.as_ref() {
                Some(polynomial) => match domain.finite_roots(polynomial, policy)? {
                    Classification::Decided(parameters) => {
                        BezierParallelIncidence2::Parameters(parameters)
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                },
                None => BezierParallelIncidence2::EntireCurve,
            }
        };

        match incidence {
            BezierParallelIncidence2::EntireCurve => {
                let mut sample = decided!(range.strict_interior_scalar(policy)?, Ok);
                let line_sign = loop {
                    match real_sign(&line_polynomial.evaluate(&sample), policy) {
                        Some(sign @ (RealSign::Positive | RealSign::Negative)) => break sign,
                        Some(RealSign::Zero) => {
                            let [lower, _] = decided!(range.ordered_endpoints(policy)?, Ok);
                            sample = decided!(
                                lower.strict_scalar_between_ordered(&sample.into(), policy)?,
                                Ok
                            );
                        }
                        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                    }
                };
                let normal_sign = match real_sign(&normal_polynomial.evaluate(&sample), policy) {
                    Some(sign) => sign,
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                };
                if real_signs_are_opposite(line_sign, normal_sign) {
                    return Ok(Classification::Decided(
                        BezierParallelIncidence2::EntireCurve,
                    ));
                }
                Ok(domain
                    .finite_roots(&line_polynomial, policy)?
                    .map(BezierParallelIncidence2::Parameters))
            }
            BezierParallelIncidence2::Parameters(candidates) => {
                let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
                let mut retained_kinds = decided!(crate::storage::workspace(candidates.len()), Ok);
                let inferred_kind = |candidate: &BezierParameter2| -> CurveResult<_> {
                    let Some(polynomial) = squared_polynomial.as_ref() else {
                        return Ok(Classification::Decided(None));
                    };
                    Ok(optional_specialization(
                        polynomial
                            .changes_sign_at_root_with_policy(candidate, policy)?
                            .map(|changes| (!changes).then_some(BezierLineContactKind::Tangent)),
                    ))
                };
                for (candidate_index, candidate) in candidates.iter().cloned().enumerate() {
                    let sign_at = |coefficients: &[Real]| {
                        policy.strict_predicate_pass(|| {
                            signed_coefficients_at_parameter(coefficients, &candidate, policy)
                        })
                    };
                    // Keep evaluating the factors in source order after an ordinary
                    // decline. A work or storage refusal ends the proof immediately.
                    let factor_signs = |a: &[Real], b: &[Real]| -> CurveResult<_> {
                        let optional_sign = |coefficients: &[Real]| {
                            sign_at(coefficients)
                                .map(|sign| optional_specialization(sign.map(Some)))
                        };
                        let first = decided!(optional_sign(a)?, Ok);
                        let second = decided!(optional_sign(b)?, Ok);
                        Ok(Classification::Decided(first.zip(second)))
                    };
                    // A root of the rational norm lies on the authored offset
                    // line exactly when R and X share their sign there, or
                    // both vanish; the conjugate line carries the others.
                    if let Some((_, rational_part, radical_factor, distance_sign)) =
                        &rational_conjugate
                    {
                        let Some((rational_sign, radical_sign)) =
                            decided!(factor_signs(rational_part, radical_factor)?, Ok)
                        else {
                            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                        };
                        if rational_sign != product_sign(*distance_sign, radical_sign) {
                            continue;
                        }
                    }
                    // The product polynomial is a compact fast path.  If its
                    // local-field GCD cannot certify the sign, consult the two
                    // retained branch factors below before permitting a
                    // terminal approximation.
                    let product = classification_after_work(sign_at(&branch_product)?);
                    let branch_sign = match product {
                        Classification::Decided(sign) => sign,
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(reason) => {
                            let separated_branch_sign = decided!(
                                factor_signs(
                                    line_polynomial.coefficients(),
                                    normal_polynomial.coefficients()
                                )?,
                                Ok
                            )
                            .map(|(line, normal)| product_sign(line, normal));
                            if let Some(sign) = separated_branch_sign {
                                sign
                            } else {
                                let odd_root = match squared_polynomial.as_ref() {
                                    Some(polynomial) => {
                                        let parity = policy.strict_predicate_pass(|| {
                                            polynomial.changes_sign_at_root_with_policy(
                                                &candidate, policy,
                                            )
                                        })?;
                                        decided!(optional_specialization(parity.map(Some)), Ok)
                                            .unwrap_or(false)
                                    }
                                    None => false,
                                };
                                if odd_root {
                                    let boundaries = match retained_range {
                                        Some(range) => {
                                            Some(decided!(range.ordered_endpoints(policy)?, Ok))
                                        }
                                        None => None,
                                    };
                                    let before = decided!(
                                        parallel_line_neighbor_sign(
                                            self,
                                            line,
                                            certified_direction,
                                            &candidates,
                                            candidate_index,
                                            false,
                                            tangent_field,
                                            boundaries,
                                            policy,
                                        )?,
                                        Ok
                                    );
                                    let after = decided!(
                                        parallel_line_neighbor_sign(
                                            self,
                                            line,
                                            certified_direction,
                                            &candidates,
                                            candidate_index,
                                            true,
                                            tangent_field,
                                            boundaries,
                                            policy,
                                        )?,
                                        Ok
                                    );
                                    if before != after {
                                        RealSign::Negative
                                    } else {
                                        RealSign::Positive
                                    }
                                } else if deep_branch_refinement
                                    && let Some(sign) = decided!(
                                        deep_exact_coefficients_sign_at_parameter(
                                            &branch_product,
                                            &candidate,
                                            policy,
                                        )?,
                                        Ok
                                    )
                                {
                                    sign
                                } else {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                    };
                    match branch_sign {
                        RealSign::Negative => {
                            retained_kinds.push(decided!(inferred_kind(&candidate)?, Ok));
                            retained.push(candidate);
                            continue;
                        }
                        RealSign::Positive => continue,
                        RealSign::Zero => {}
                    }
                    let line_sign = decided!(
                        signed_coefficients_at_parameter(
                            line_polynomial.coefficients(),
                            &candidate,
                            policy,
                        )?,
                        Ok
                    );
                    let normal_sign = decided!(
                        signed_coefficients_at_parameter(
                            normal_polynomial.coefficients(),
                            &candidate,
                            policy,
                        )?,
                        Ok
                    );
                    match (line_sign, normal_sign) {
                        (RealSign::Zero, RealSign::Zero) => {
                            retained_kinds.push(None);
                            retained.push(candidate);
                        }
                        (RealSign::Positive, RealSign::Negative)
                        | (RealSign::Negative, RealSign::Positive) => {
                            retained_kinds.push(decided!(inferred_kind(&candidate)?, Ok));
                            retained.push(candidate);
                        }
                        (RealSign::Positive, RealSign::Positive)
                        | (RealSign::Negative, RealSign::Negative) => {}
                        (RealSign::Zero, RealSign::Positive | RealSign::Negative)
                        | (RealSign::Positive | RealSign::Negative, RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "squared parallel-line candidate lost its exact mate".to_owned(),
                            ));
                        }
                    }
                }
                for (parameter, kind) in certified_crossings
                    .iter()
                    .map(|parameter| (parameter, BezierLineContactKind::Crossing))
                    .chain(
                        certified_tangencies
                            .iter()
                            .map(|parameter| (parameter, BezierLineContactKind::Tangent)),
                    )
                {
                    let candidate = BezierParameter2::Exact(parameter.clone());
                    // Deflation removed the certified factor before isolation.
                    // Reinsert it using the same oriented domain as the residual.
                    if retained_range.is_some()
                        && !decided!(
                            domain.contains_finite_parameter(&candidate.clone().into(), policy)?,
                            Ok
                        )
                    {
                        continue;
                    }
                    let mut insert_at = retained.len();
                    for (index, existing) in retained.iter_mut().enumerate() {
                        let ordering = candidate.cmp_by_refinement_with_policy(existing, policy)?;
                        match ordering {
                            Classification::Decided(std::cmp::Ordering::Less) => {
                                insert_at = index;
                                break;
                            }
                            Classification::Decided(std::cmp::Ordering::Equal) => {
                                // Preserve the exact construction witness and its
                                // crossing direction when a higher-order residual
                                // factor isolates the same parameter again.
                                *existing = candidate.clone();
                                retained_kinds[index] = Some(kind);
                                insert_at = usize::MAX;
                                break;
                            }
                            Classification::Decided(std::cmp::Ordering::Greater) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    if insert_at != usize::MAX {
                        decided!(crate::storage::reserve_for_append(&mut retained, 1), Ok);
                        decided!(
                            crate::storage::reserve_for_append(&mut retained_kinds, 1),
                            Ok
                        );
                        retained.insert(insert_at, candidate);
                        retained_kinds.insert(insert_at, Some(kind));
                    }
                }
                if hypersolve::work_budget::exhaustion().is_some() {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                if let Some(inferred_contact_kinds) = inferred_contact_kinds {
                    *inferred_contact_kinds = retained_kinds;
                }
                Ok(Classification::Decided(
                    BezierParallelIncidence2::Parameters(retained),
                ))
            }
        }
    }

    /// Uses a caller-certified direction plus one exact transverse contact
    /// and any exact tangencies on the same supporting line.  The certified
    /// crossing is divided from the squared incidence before isolation and
    /// restored with its known side transition, so an authored endpoint does
    /// not require a second radical branch or neighbor-sign proof.
    pub(crate) fn relation_to_supporting_line_with_direction_and_certified_contacts(
        &self,
        line: &LineSeg2,
        direction_x: &Real,
        direction_y: &Real,
        certified_crossing: Option<(&Real, BezierLineCrossingDirection)>,
        certified_tangencies: &[Real],
        deep_branch_refinement: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineContactRelation>> {
        self.relation_to_supporting_line_with_certified_contacts(
            line,
            Some((direction_x, direction_y)),
            certified_crossing,
            certified_tangencies,
            deep_branch_refinement,
            None,
            None,
            None,
            policy,
        )
    }

    /// Classify line contacts of a regular trim. An optional known
    /// crossing gives its direction in increasing source parameter,
    /// independently of traversal. No tangencies are supplied here.
    pub(crate) fn relation_to_supporting_line_on_regular_range(
        &self,
        line: &LineSeg2,
        range: &CurveParameterRange2,
        certified_crossing: Option<(&Real, BezierLineCrossingDirection)>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineContactRelation>> {
        self.relation_to_supporting_line_on_regular_range_with_certified_contacts(
            line,
            range,
            certified_crossing,
            &[],
            false,
            policy,
        )
    }

    /// Use the retained regular sheet to classify isolated line contacts,
    /// including certified simple and double factors. A stationary interior
    /// scale or unresolved tangent can block classification. An endpoint
    /// tangency uses only the side inside the trim.
    pub(crate) fn relation_to_supporting_line_on_regular_range_with_certified_contacts(
        &self,
        line: &LineSeg2,
        range: &CurveParameterRange2,
        certified_crossing: Option<(&Real, BezierLineCrossingDirection)>,
        certified_tangencies: &[Real],
        deep_branch_refinement: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineContactRelation>> {
        let strict = policy.strict_counterpart();
        let interior = decided!(range.strict_interior_scalar(&strict)?, Ok);
        let tangent_field = decided!(
            self.source_oriented_regularized_tangent_field_at_interior(&interior, &strict)?,
            Ok
        );
        let derivative_scale_sign = if tangent_field.is_some() {
            Some(
                match self.parallel_derivative_scale_sign_at_exact(&interior, &strict)? {
                    Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => {
                        sign
                    }
                    Classification::Decided(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                },
            )
        } else {
            None
        };
        self.relation_to_supporting_line_with_certified_contacts(
            line,
            None,
            certified_crossing,
            certified_tangencies,
            deep_branch_refinement,
            tangent_field.as_deref(),
            derivative_scale_sign,
            Some(range),
            policy,
        )
    }

    /// Classify the sorted line roots by certified direction, derivative
    /// signs or adjacent open intervals. Supplied contact factors must be
    /// genuine roots of the stated multiplicity. A transverse derivative
    /// contradicting a certified tangent is a topology error. Keep the
    /// derivative evidence separate from the side transition, since both
    /// a simple crossing and a cubic crossing change sides. Refused storage
    /// or exhausted work yields uncertainty without a partial contact list.
    pub(super) fn relation_to_supporting_line_with_certified_contacts(
        &self,
        line: &LineSeg2,
        certified_direction: Option<(&Real, &Real)>,
        certified_crossing: Option<(&Real, BezierLineCrossingDirection)>,
        certified_tangencies: &[Real],
        deep_branch_refinement: bool,
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        derivative_scale_sign: Option<RealSign>,
        retained_range: Option<&CurveParameterRange2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineContactRelation>> {
        let certified_parameters =
            certified_crossing.map_or(&[][..], |(parameter, _)| std::slice::from_ref(parameter));
        let mut inferred_contact_kinds = Vec::new();
        let parameters = match self.supporting_line_incidence_with_certified_contacts(
            line,
            certified_direction,
            None,
            certified_parameters,
            certified_tangencies,
            deep_branch_refinement,
            Some(&mut inferred_contact_kinds),
            tangent_field,
            retained_range,
            policy,
        )? {
            Classification::Decided(BezierParallelIncidence2::EntireCurve) => {
                return Ok(Classification::Decided(
                    BezierLineContactRelation::OnSupportingLine,
                ));
            }
            Classification::Decided(BezierParallelIncidence2::Parameters(parameters)) => parameters,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        if parameters.is_empty() {
            return Ok(Classification::Decided(
                BezierLineContactRelation::NoContact,
            ));
        }

        let (tangent_direction_x, tangent_direction_y) = certified_direction.map_or_else(
            || line.delta(),
            |(direction_x, direction_y)| (direction_x.clone(), direction_y.clone()),
        );
        let mut contacts = decided!(crate::storage::workspace(parameters.len()), Ok);
        let mut endpoint_scale_sign = None;
        for (index, parameter) in parameters.iter().enumerate() {
            if let Some((certified_parameter, direction)) = certified_crossing
                && parameter.scalar() == Some(certified_parameter)
            {
                contacts.push(BezierLineContact::with_crossing_direction(
                    parameter.clone(),
                    BezierLineContactKind::Crossing,
                    Some(direction),
                )?);
                continue;
            }
            let certified_tangent = parameter
                .scalar()
                .is_some_and(|parameter| certified_tangencies.contains(parameter));
            let inferred_tangent =
                inferred_contact_kinds.get(index) == Some(&Some(BezierLineContactKind::Tangent));
            // A regular first-order contact owns a smaller and stronger
            // classification than two neighboring radical evaluations.  In
            // particular, analytic continuation across a rational endpoint
            // can retain the correct squared-incidence root while selecting
            // the wrong radical-side germ outside the authored domain.  The
            // exact oriented-line derivative is `direction x tangent`, so a
            // nonzero sign proves both crossing kind and direction without
            // consulting that exterior germ.
            let mut tangent_signs = self.vector_tangent_cross_and_dot_signs_with_tangent_field(
                &parameter.clone().into(),
                &tangent_direction_x,
                &tangent_direction_y,
                tangent_field,
                derivative_scale_sign,
                policy,
            )?;
            // A cusp at a retained end makes the pointwise scale `1 - d k`
            // vanish. Without an interior cusp the range's interior sign is
            // the one-sided limit there, and the source tangent decides.
            if tangent_signs == Classification::Uncertain(UncertaintyReason::Boundary)
                && derivative_scale_sign.is_none()
                && let Some(range) = retained_range
            {
                let endpoint = CurveParameter2::from(parameter.clone());
                let mut at_end = false;
                for end in [range.start(), range.end()] {
                    match endpoint.same_value(end, policy)? {
                        Classification::Decided(equal) => at_end |= equal,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                if at_end {
                    let sign = match endpoint_scale_sign {
                        Some(sign) => sign,
                        None => {
                            let sign = decided!(
                                self.derivative_scale_sign_without_interior_cusps(range, policy)?,
                                Ok
                            );
                            endpoint_scale_sign = Some(sign);
                            sign
                        }
                    };
                    if let Some(sign) = sign {
                        tangent_signs = self
                            .vector_tangent_cross_and_dot_signs_with_tangent_field(
                                &parameter.clone().into(),
                                &tangent_direction_x,
                                &tangent_direction_y,
                                tangent_field,
                                Some(sign),
                                policy,
                            )?;
                    }
                }
            }
            let tangent_cross_sign = match tangent_signs {
                Classification::Decided((cross, dot)) => {
                    if cross != RealSign::Zero {
                        if certified_tangent || inferred_tangent {
                            return Err(CurveError::Topology(
                                "certified supporting-line tangency has a transverse tangent"
                                    .to_owned(),
                            ));
                        }
                        contacts.push(
                            BezierLineContact::with_crossing_direction(
                                parameter.clone(),
                                BezierLineContactKind::Crossing,
                                Some(match cross {
                                    RealSign::Positive => {
                                        BezierLineCrossingDirection::NegativeToPositive
                                    }
                                    RealSign::Negative => {
                                        BezierLineCrossingDirection::PositiveToNegative
                                    }
                                    RealSign::Zero => unreachable!("the contact is transverse"),
                                }),
                            )?
                            .with_tangent_cross_sign(Some(cross)),
                        );
                        continue;
                    }
                    if dot == RealSign::Zero {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Some(cross)
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => None,
            };
            // Roots are sorted by increasing source parameter. The only
            // incident side at a lower endpoint is after it, even if the
            // trim traverses it last. Preserve selected boundary evidence.
            let boundaries = match retained_range {
                Some(range) => Some(decided!(range.ordered_endpoints(policy)?, Ok)),
                None => None,
            };
            let retained_endpoint_interior_after = if tangent_cross_sign == Some(RealSign::Zero)
                && let Some([lower, upper]) = boundaries
            {
                let root = CurveParameter2::from(parameter.clone());
                let at_lower = decided!(root.same_value(lower, policy)?, Ok);
                let at_upper = decided!(root.same_value(upper, policy)?, Ok);
                (at_lower || at_upper).then_some(at_lower)
            } else {
                None
            };
            if let Some(after) = retained_endpoint_interior_after {
                let side = match parallel_line_neighbor_sign(
                    self,
                    line,
                    certified_direction,
                    &parameters,
                    index,
                    after,
                    tangent_field,
                    boundaries,
                    policy,
                )? {
                    Classification::Decided(RealSign::Positive) => crate::classify::LineSide::Left,
                    Classification::Decided(RealSign::Negative) => crate::classify::LineSide::Right,
                    Classification::Decided(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                contacts.push(
                    BezierLineContact::with_tangent_side(parameter.clone(), side)?
                        .with_tangent_cross_sign(tangent_cross_sign),
                );
                continue;
            }
            let before = decided!(
                parallel_line_neighbor_sign(
                    self,
                    line,
                    certified_direction,
                    &parameters,
                    index,
                    false,
                    tangent_field,
                    boundaries,
                    policy,
                )?,
                Ok
            );
            let after = decided!(
                parallel_line_neighbor_sign(
                    self,
                    line,
                    certified_direction,
                    &parameters,
                    index,
                    true,
                    tangent_field,
                    boundaries,
                    policy,
                )?,
                Ok
            );
            if before == after {
                let side = match before {
                    RealSign::Positive => crate::classify::LineSide::Left,
                    RealSign::Negative => crate::classify::LineSide::Right,
                    RealSign::Zero => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                };
                contacts.push(
                    BezierLineContact::with_tangent_side(parameter.clone(), side)?
                        .with_tangent_cross_sign(tangent_cross_sign),
                );
            } else {
                if certified_tangent || inferred_tangent {
                    return Err(CurveError::Topology(
                        "certified supporting-line tangency changed strict sides".to_owned(),
                    ));
                }
                let direction = if after == RealSign::Positive {
                    BezierLineCrossingDirection::NegativeToPositive
                } else {
                    BezierLineCrossingDirection::PositiveToNegative
                };
                contacts.push(
                    BezierLineContact::with_crossing_direction(
                        parameter.clone(),
                        BezierLineContactKind::Crossing,
                        Some(direction),
                    )?
                    .with_tangent_cross_sign(tangent_cross_sign),
                );
            }
        }
        Ok(decided_after_work(BezierLineContactRelation::Contacts {
            contacts,
        }))
    }

    /// Compare the projected parallel point with the line origin along its forward
    /// direction. Return the sign as an order without requiring the point to lie on the
    /// finite segment.
    pub(crate) fn supporting_line_parameter_order(
        &self,
        parameter: &BezierParameter2,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        Ok(signed_parallel_linear_projection_at_parameter(
            self, parameter, line, None, false, None, policy,
        )?
        .map(|sign| match sign {
            RealSign::Negative => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Positive => std::cmp::Ordering::Greater,
        }))
    }

    /// Orient a regularized tangent field at a strict interior sample before ordering
    /// the projected point along the line. Fall back to the source hodograph when no
    /// reduced field is available.
    pub(crate) fn supporting_line_parameter_order_on_regular_range(
        &self,
        parameter: &BezierParameter2,
        line: &LineSeg2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        let strict = policy.strict_counterpart();
        let interior = decided!(range.strict_interior_scalar(&strict)?, Ok);
        let tangent_field = decided!(
            self.source_oriented_regularized_tangent_field_at_interior(&interior, &strict)?,
            Ok
        );
        let Some(tangent_field) = tangent_field else {
            return self.supporting_line_parameter_order(parameter, line, policy);
        };
        Ok(signed_parallel_linear_projection_at_parameter(
            self,
            parameter,
            line,
            None,
            false,
            Some(&tangent_field),
            policy,
        )?
        .map(|sign| match sign {
            RealSign::Negative => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Positive => std::cmp::Ordering::Greater,
        }))
    }

    /// For two scalar parameters, require a decided nonzero derivative cross product to
    /// certify a transverse crossing. Unavailable coordinates or derivatives leave
    /// transversality unproved.
    pub(super) fn certified_transverse_parallel_contact(
        &self,
        other: &Self,
        first_parameter: &BezierParameter2,
        second_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> bool {
        let (Some(first_parameter), Some(second_parameter)) =
            (first_parameter.scalar(), second_parameter.scalar())
        else {
            return false;
        };
        let Ok(Classification::Decided(first_derivative)) =
            self.derivative_at_with_policy(first_parameter, policy)
        else {
            return false;
        };
        let Ok(Classification::Decided(second_derivative)) =
            other.derivative_at_with_policy(second_parameter, policy)
        else {
            return false;
        };
        !matches!(
            real_sign(
                &(first_derivative.dx() * second_derivative.dy()
                    - first_derivative.dy() * second_derivative.dx()),
                policy,
            ),
            Some(RealSign::Zero) | None
        )
    }

    /// Returns the parallel/source derivative orientation at this exact
    /// contact, reusing its scalar, selected-fiber, or projective authority.
    /// A fillet support can cross cusps between contacts on one source range.
    pub(crate) fn parallel_derivative_scale_sign(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        crate::policy::classify_result_with_work(|| {
            if self
                .data
                .source
                .source
                .has_exact_affine_line_parameterization()
            {
                return Ok(Classification::Decided(RealSign::Positive));
            }
            if let Some(parameter) = parameter
                .as_bezier_parameter()
                .and_then(BezierParameter2::scalar)
            {
                return self.parallel_derivative_scale_sign_at_exact(parameter, policy);
            }
            self.parallel_derivative_scale_sign_from_polynomials(parameter, policy)
        })
    }

    /// Replays orientation at the contact, using the owned one-sided limit
    /// only when the derivative vanishes at a retained range endpoint.
    ///
    /// A regular source frame can span cusps of its parallel. Its interior
    /// sample therefore cannot certify the parallel's orientation at every
    /// contact. At a stationary endpoint the first nonzero Taylor coefficient
    /// of each curvature predicate supplies the exact local sign; no new
    /// scalar image or root isolation is needed.
    pub(crate) fn parallel_derivative_scale_sign_on_regular_range(
        &self,
        parameter: &CurveParameter2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let scale = self.parallel_derivative_scale_sign(parameter, policy)?;
        if scale != Classification::Decided(RealSign::Zero) {
            return Ok(scale);
        }
        let strict = policy.strict_counterpart();
        let [lower, upper] = decided!(range.ordered_endpoints(&strict)?, Ok);
        let increasing = match parameter.cmp_by_refinement(lower, &strict)? {
            Classification::Decided(std::cmp::Ordering::Equal) => true,
            Classification::Decided(_) => match parameter.cmp_by_refinement(upper, &strict)? {
                Classification::Decided(std::cmp::Ordering::Equal) => false,
                Classification::Decided(_) => return Ok(scale),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            },
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        self.parallel_derivative_scale_sign_from_side(
            parameter,
            if increasing {
                BezierParameterRayDirection2::Increasing
            } else {
                BezierParameterRayDirection2::Decreasing
            },
            &strict,
        )
    }

    /// Uses the surviving contact side when an original offset has a cusp.
    /// The source normal must be defined at the contact; a pole or stationary
    /// source cannot acquire a tangent from an unrelated incident range.
    pub(crate) fn parallel_derivative_scale_sign_at_side(
        &self,
        parameter: &CurveParameter2,
        side: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let scale = self.parallel_derivative_scale_sign(parameter, policy)?;
        if scale != Classification::Decided(RealSign::Zero) {
            return Ok(scale);
        }
        let strict = policy.strict_counterpart();
        match self.source_tangent_nonzero_at(parameter, &strict)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        if let Some(weight) = self.source_power_basis()?.weight {
            match parameter.polynomial_sign(weight, &strict)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        self.parallel_derivative_scale_sign_from_side(parameter, side, &strict)
    }

    /// Use one-sided polynomial signs for the signed curvature term and, when needed,
    /// its squared comparison with cubed speed squared. The caller owns the incident
    /// side and source frame.
    pub(super) fn parallel_derivative_scale_sign_from_side(
        &self,
        parameter: &CurveParameter2,
        side: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let side_sign = |coefficients: &[Real]| {
            parameter_polynomial_side_sign(coefficients, parameter, side, policy)
        };
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let curvature =
            parallel_signed_curvature_polynomial(differential, source.weight, self.distance())?;
        parallel_derivative_scale_from_curvature_sign(side_sign(&curvature)?, || {
            let speed = parallel_speed_squared_polynomial(differential)?;
            side_sign(&parallel_cusp_residual(&curvature, &speed)?)
        })
    }

    /// On a connected pole-free, regular, cusp-free range, the continuous
    /// scalar multiplying the source tangent is nonzero and has one sign.
    /// Missing geometric evidence permits a local fallback. Work or storage
    /// refusal blocks the enclosing projection.
    /// A sufficient proof on an outward envelope avoids adjoining contact
    /// parameters merely to rediscover this common derivative orientation.
    pub(super) fn certified_derivative_scale_sign_on_range(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Option<RealSign>> {
        crate::policy::curve_result_with_work(|| {
            use crate::policy::{
                optional_coordinate_proof, optional_predicate, require_projection,
            };
            policy.bounded_exact_predicate_pass(|| {
                let domain = CurveParameterDomain2::new(range, None);
                let Some((_, [lower, upper])) =
                    require_projection(optional_coordinate_proof(domain.finite_envelope(policy)))?
                else {
                    return Ok(None);
                };
                let envelope =
                    CurveParameterRange2::new_validated(lower.clone().into(), upper.clone().into());
                let Some(analysis) = require_projection(optional_coordinate_proof(
                    self.singularity_analysis_with_policy(&envelope, policy),
                ))?
                else {
                    return Ok(None);
                };
                if !analysis.source_is_regular() || !analysis.parallel_is_cusp_free() {
                    return Ok(None);
                }
                let sample = ((lower + upper) / Real::from(2_i8))?;
                let Some(sign @ (RealSign::Positive | RealSign::Negative)) =
                    require_projection(optional_predicate(
                        self.parallel_derivative_scale_sign_at_exact(&sample, policy)?,
                    ))?
                else {
                    return Ok(None);
                };
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "parallel-derivative-orientation",
                    "certified-regular-range",
                );
                Ok(Some(sign))
            })
        })
    }

    /// Recognize a source whose parameter is already affine on a nondegenerate line. Its
    /// translated parallel retains the same derivative regardless of signed distance.
    pub(crate) fn has_exact_affine_line_parameterization(&self) -> bool {
        self.data
            .source
            .source
            .has_exact_affine_line_parameterization()
    }

    /// Certifies nonnegative tangent turning over the consumed finite range.
    /// Reversing traversal reverses the curvature sign.
    ///
    /// For the homogeneous tangent numerator `v`, both rational division and
    /// a regular parallel multiply `cross(v, v')` by a positive factor. A
    /// Bernstein hull therefore gives a cheap sufficient certificate without
    /// constructing unit normals or isolating curvature roots. Source
    /// regularity is essential: a cusp can reverse the tangent even when this
    /// polynomial never changes sign. An inconclusive hull is not a rejection
    /// of the curve; the caller must use its general arrangement path.
    /// Refusal during range selection or sign evaluation blocks the offset.
    pub(crate) fn certifies_nonnegative_turn(
        &self,
        range: &CurveParameterRange2,
        reversed: bool,
        policy: &CurveContext,
    ) -> CurveResult<bool> {
        use crate::policy::{optional_coordinate_proof, require_projection};

        crate::policy::check_curve_work()?;
        let certified = policy.bounded_exact_predicate_pass(|| -> CurveResult<bool> {
            let unit = CurveParameterRange2::unit();
            let native = require_projection(optional_coordinate_proof(
                CurveParameterDomain2::new(&unit, None).contains_finite_range(range, policy),
            ))? == Some(true);
            // Preserve the cheap whole-unit proof when it covers this range.
            // Otherwise an outward finite envelope is only a sufficient sign
            // certificate; it never replaces the retained endpoint authority.
            let envelope = if native { &unit } else { range };
            let Some((_, [lower, upper])) = require_projection(optional_coordinate_proof(
                CurveParameterDomain2::new(envelope, None).finite_envelope(policy),
            ))?
            else {
                return Ok(false);
            };
            let differential = self.differential()?;
            let curvature = polynomial_trim_structural_zeros(differential.turn_numerator()?);
            let curvature = if native {
                curvature
            } else {
                polynomial_restrict_to_interval(&curvature, lower, upper)?
            };
            let positive_turn = if reversed {
                RealSign::Negative
            } else {
                RealSign::Positive
            };
            for control in
                power_to_bernstein_coefficients(&curvature, curvature.len().saturating_sub(1))?
            {
                match real_sign(&control, policy) {
                    Some(RealSign::Zero) => {}
                    Some(sign) if sign == positive_turn => {}
                    _ => return Ok(false),
                }
            }
            for component in [&differential.tangent_x, &differential.tangent_y] {
                let restricted = (!native)
                    .then(|| polynomial_restrict_to_interval(component, lower, upper))
                    .transpose()?;
                if univariate_unit_interval_strict_bernstein_sign(
                    restricted.as_deref().unwrap_or(component),
                    policy,
                )?
                .is_some()
                {
                    return Ok(true);
                }
            }
            let speed_squared = parallel_speed_squared_polynomial(differential)?;
            let speed_squared = if native {
                speed_squared
            } else {
                polynomial_restrict_to_interval(&speed_squared, lower, upper)?
            };
            Ok(
                univariate_unit_interval_strict_bernstein_sign(&speed_squared, policy)?
                    == Some(RealSign::Positive),
            )
        })?;
        require_projection(Classification::Decided(certified))
    }

    /// Returns which strict side of its oriented tangent contains the local
    /// analytic-parallel branch.
    ///
    /// Away from a source singularity and a parallel cusp, the parallel
    /// derivative is a nonzero scalar multiple of the source tangent. Its
    /// signed curvature is therefore the source tangent cross its derivative,
    /// multiplied by a positive square. This predicate needs no unit normal or
    /// selected Cartesian point.
    pub(crate) fn tangent_side_at(
        &self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        match self.parallel_derivative_scale_sign(&parameter.clone().into(), policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let differential = self.differential()?;
        let signed_curvature = differential.turn_numerator()?;
        Ok(
            match signed_coefficients_at_parameter(&signed_curvature, parameter, policy)? {
                Classification::Decided(RealSign::Positive) => {
                    Classification::Decided(crate::classify::LineSide::Left)
                }
                Classification::Decided(RealSign::Negative) => {
                    Classification::Decided(crate::classify::LineSide::Right)
                }
                Classification::Decided(RealSign::Zero) => {
                    Classification::Decided(crate::classify::LineSide::On)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Replay the sign of the derivative multiplier at the retained parameter. A zero
    /// distance has formal identity scale. Otherwise a rational source requires a
    /// nonzero denominator, including where its homogeneous tangent numerator vanishes.
    pub(super) fn parallel_derivative_scale_sign_from_polynomials(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let distance_sign = real_sign(self.distance(), policy);
        if distance_sign == Some(RealSign::Zero) {
            return Ok(Classification::Decided(RealSign::Positive));
        }
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        let signed_curvature =
            parallel_signed_curvature_polynomial(differential, source.weight, self.distance())?;
        let speed = decided!(parameter.polynomial_sign(&speed_squared, policy)?, Ok);
        if speed == RealSign::Negative {
            return Err(CurveError::Topology(
                "parallel source speed squared was certified negative".into(),
            ));
        }
        if let Some(weight) = source.weight
            && decided!(parameter.polynomial_sign(weight, policy)?, Ok) == RealSign::Zero
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        if speed == RealSign::Zero {
            return Ok(stationary_parallel_scale(self.distance(), distance_sign));
        }
        parallel_derivative_scale_from_curvature_sign(
            parameter.polynomial_sign(&signed_curvature, policy)?,
            || {
                let squared_difference = parallel_cusp_residual(&signed_curvature, &speed_squared)?;
                parameter.polynomial_sign(&squared_difference, policy)
            },
        )
    }

    /// Bind an original contact curve to one axis of a parameter pair. The caller requests
    /// a positive or negative multiplier and may supply a side for a cusp contact.
    pub(crate) fn derivative_scale_constraint(
        &self,
        axis: CurveResultantParameter,
        expected: RealSign,
        side: Option<BezierParameterRayDirection2>,
    ) -> BezierParallelDerivativeConstraint2 {
        debug_assert_ne!(expected, RealSign::Zero);
        BezierParallelDerivativeConstraint2 {
            parallel: self.clone(),
            axis,
            expected,
            side,
            polynomials: OnceLock::new(),
        }
    }

    /// Embed the source denominator and orientation predicates on the selected pair axis.
    /// A structurally zero distance uses constant identity predicates without differentiation.
    /// A refused coefficient row or axis table withholds the entire constraint.
    pub(super) fn derivative_scale_polynomials(
        &self,
        axis: CurveResultantParameter,
        expected: RealSign,
        side: Option<BezierParameterRayDirection2>,
    ) -> CurveResult<BezierParallelDerivativePolynomials2> {
        debug_assert_ne!(expected, RealSign::Zero);
        // The identity offset has scale +1 even at a stationary source
        // parameter, matching the scalar derivative predicate.
        if self.distance().zero_status() == hyperreal::ZeroKnowledge::Zero {
            return Ok(BezierParallelDerivativePolynomials2 {
                offset_distance: self.distance().clone(),
                source_weight: None,
                speed_squared: require_slots(storage::first_variable(&[Real::one()]))?,
                signed_curvature: require_slots(storage::first_variable(&[Real::zero()]))?,
                cusp_norm: require_slots(storage::first_variable(&[-Real::one()]))?,
                expected,
                axis,
                side,
            });
        }
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let speed = parallel_speed_squared_polynomial(differential)?;
        let curvature =
            parallel_signed_curvature_polynomial(differential, source.weight, self.distance())?;
        let norm = parallel_cusp_residual(&curvature, &speed)?;
        let lift = |coefficients: Vec<Real>| match axis {
            CurveResultantParameter::First => require_slots(storage::first_variable(&coefficients)),
            CurveResultantParameter::Second => {
                require_slots(storage::singleton(coefficients)).map(BivariatePolynomial::new)
            }
        };
        Ok(BezierParallelDerivativePolynomials2 {
            offset_distance: self.distance().clone(),
            source_weight: source
                .weight
                .map(|weight| lift(require_slots(storage::copy(weight))?))
                .transpose()?,
            speed_squared: lift(speed)?,
            signed_curvature: lift(curvature)?,
            cusp_norm: lift(norm)?,
            axis,
            expected,
            side,
        })
    }

    /// Build rational point and normal data at a selected offset cusp. Require positive
    /// squared speed, negative signed curvature polynomial and zero squared residual.
    /// Stationarity, the wrong sign or a nonroot gives `None`. Negative squared speed is
    /// a topology error and unresolved signs propagate. Refusing a product
    /// or shared owner leaves no partial frame.
    #[cfg(test)]
    pub(super) fn algebraic_parallel_cusp_frame(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParallelAlgebraicCuspFrame2>>> {
        let retained_parameter = BezierParameter2::Algebraic(parameter.clone());
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        match signed_coefficients_at_parameter(&speed_squared, &retained_parameter, policy)? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "parallel cusp speed squared was certified negative".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let signed_curvature =
            parallel_signed_curvature_polynomial(differential, source.weight, self.distance())?;
        match signed_coefficients_at_parameter(&signed_curvature, &retained_parameter, policy)? {
            Classification::Decided(RealSign::Negative) => {}
            Classification::Decided(RealSign::Positive | RealSign::Zero) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let cusp_residual = parallel_cusp_residual(&signed_curvature, &speed_squared)?;
        match signed_coefficients_at_parameter(&cusp_residual, &retained_parameter, policy)? {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let multiply = |left: &[Real], right: &[Real]| {
            require_slots(crate::bezier_algebraic_image::quotient::product(
                left, right,
            ))
        };
        let mut normal_x_numerator = multiply(&differential.tangent_y, &speed_squared)?;
        let mut normal_y_numerator = crate::bezier_power::polynomial_scaled(
            multiply(&differential.tangent_x, &speed_squared)?,
            &Real::from(-1_i8),
        );
        let denominator = if let Some(weight) = source.weight {
            normal_x_numerator = multiply(&normal_x_numerator, weight)?;
            normal_y_numerator = multiply(&normal_y_numerator, weight)?;
            multiply(weight, &signed_curvature)?
        } else {
            require_slots(storage::copy(&signed_curvature))?
        };
        Ok(Classification::Decided(Some(
            BezierParallelAlgebraicCuspFrame2 {
                data: crate::storage::share(BezierParallelAlgebraicCuspFrameData2 {
                    parallel: Some(self.clone()),
                    cardinal_normal: None,
                    represented_unit_normal: None,
                    direct_center: None,
                    parameter: parameter.clone(),
                    source_x_numerator: multiply(source.x_numerator, &signed_curvature)?,
                    source_y_numerator: multiply(source.y_numerator, &signed_curvature)?,
                    normal_x_numerator,
                    normal_y_numerator,
                    denominator,
                })?,
            },
        )))
    }

    /// Constructs an exact point on any source parallel at one selected
    /// algebraic cusp of this parallel.
    ///
    /// With homogeneous tangent numerator `H`, `S=H dot H`, and selected
    /// signed curvature term `Q=d W^2(H'_x H_y-H'_y H_x)`, a regular cusp
    /// satisfies `Q<0` and `Q^2=S^3`. Therefore the source left normal is the
    /// rational expression `(H_y S/Q, -H_x S/Q)`: no nested square root or
    /// sampled cusp coordinate is needed. `image_distance` selects which
    /// parallel of the shared source is evaluated at that cusp parameter.
    ///
    /// `None` certifies that the supplied algebraic parameter is not a regular
    /// cusp on the selected signed-curvature branch. Predicate uncertainty is
    /// preserved separately in [`Classification`].
    #[cfg(test)]
    pub(crate) fn algebraic_parallel_cusp_point_image(
        &self,
        parameter: &BezierAlgebraicParameter2,
        image_distance: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalBezierAlgebraicPointImage2>>> {
        Ok(
            match self.algebraic_parallel_cusp_frame(parameter, policy)? {
                Classification::Decided(Some(frame)) => Classification::Decided(Some(
                    frame.point_image_at_parallel_distance(image_distance, policy)?,
                )),
                Classification::Decided(None) => Classification::Decided(None),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Place an oriented semicircle on the certified cusp frame with the given signed
    /// radial distance. Zero distance or an absent frame gives `None`. An undecided
    /// distance sign reports `RealSign`.
    #[cfg(test)]
    pub(crate) fn algebraic_cusp_semicircle(
        &self,
        parameter: &BezierAlgebraicParameter2,
        radial_distance: Real,
        clockwise: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircle2>>> {
        match real_sign(&radial_distance, policy) {
            Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
            Some(RealSign::Positive | RealSign::Negative) => {}
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        Ok(
            match self.algebraic_parallel_cusp_frame(parameter, policy)? {
                Classification::Decided(Some(frame)) => {
                    Classification::Decided(Some(BezierAlgebraicCuspSemicircle2::from_frame(
                        BezierSelectedCircleFrame2::Rational(frame),
                        radial_distance,
                        clockwise,
                    )?))
                }
                Classification::Decided(None) => Classification::Decided(None),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Evaluates the parallel/source derivative scale without constructing the
    /// normalized derivative or its square root.
    ///
    /// For homogeneous tangent numerator `H`, the scale can change sign only
    /// on the selected negative-curvature branch where
    /// `(d W^2 (H' x_rev H))^2 - |H|^6` changes sign.  This is the same exact
    /// polynomial certificate used for algebraic parameters, evaluated
    /// directly at a represented scalar with bounded temporary storage.
    pub(super) fn parallel_derivative_scale_sign_at_exact(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        crate::policy::classify_result_with_work(|| {
            let distance_sign = real_sign(self.distance(), policy);
            if distance_sign == Some(RealSign::Zero) {
                return Ok(Classification::Decided(RealSign::Positive));
            }
            let source = self.source_power_basis()?;
            let differential = self.differential()?;
            let tangent_x = Real::eval_poly(&differential.tangent_x, parameter);
            let tangent_y = Real::eval_poly(&differential.tangent_y, parameter);
            let tangent_derivative_x =
                Real::eval_poly(&differential.tangent_derivative_x, parameter);
            let tangent_derivative_y =
                Real::eval_poly(&differential.tangent_derivative_y, parameter);
            let speed_squared = &tangent_x * &tangent_x + &tangent_y * &tangent_y;
            let speed = match real_sign(&speed_squared, policy) {
                Some(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "parallel source speed squared was certified negative".into(),
                    ));
                }
                Some(sign) => sign,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let weight = source
                .weight
                .map(|weight| Real::eval_poly(weight, parameter));
            if let Some(weight) = &weight {
                match real_sign(weight, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => {}
                    Some(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                }
            }
            if speed == RealSign::Zero {
                return Ok(stationary_parallel_scale(self.distance(), distance_sign));
            }
            let curvature_cross =
                &tangent_derivative_x * &tangent_y - &tangent_derivative_y * &tangent_x;
            let mut signed_curvature = curvature_cross * self.distance();
            if let Some(weight) = weight {
                signed_curvature = signed_curvature * &weight * weight;
            }
            match real_sign(&signed_curvature, policy) {
                Some(RealSign::Positive | RealSign::Zero) => {
                    Ok(Classification::Decided(RealSign::Positive))
                }
                Some(RealSign::Negative) => {
                    let squared_difference = &signed_curvature * &signed_curvature
                        - &speed_squared * &speed_squared * &speed_squared;
                    Ok(match real_sign(&squared_difference, policy) {
                        Some(RealSign::Positive) => Classification::Decided(RealSign::Negative),
                        Some(RealSign::Negative) => Classification::Decided(RealSign::Positive),
                        Some(RealSign::Zero) => Classification::Decided(RealSign::Zero),
                        None => Classification::Uncertain(UncertaintyReason::RealSign),
                    })
                }
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        })
    }

    /// Transport a source cross or dot sign to the oriented parallel.
    /// A known zero product needs no derivative test. Otherwise prefer
    /// the supplied one-sided scale, falling back to the contact scale.
    /// A vanishing scale or undecided geometric sign leaves the tangent
    /// unavailable. A work or storage refusal blocks the whole contact.
    pub(super) fn apply_parallel_derivative_scale_to_tangent_sign(
        &self,
        source_sign: Classification<RealSign>,
        parameter: &BezierParameter2,
        scale_sign: Option<RealSign>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RealSign>>> {
        let source = match decided!(crate::policy::optional_predicate(source_sign), Ok) {
            Some(RealSign::Zero) => return Ok(Classification::Decided(Some(RealSign::Zero))),
            Some(sign) => sign,
            None => return Ok(Classification::Decided(None)),
        };
        let scale = match scale_sign {
            Some(sign) => Classification::Decided(sign),
            None => self.parallel_derivative_scale_sign(&parameter.clone().into(), policy)?,
        };
        Ok(crate::policy::optional_predicate(scale).map(|sign| {
            sign.filter(|&s| s != RealSign::Zero)
                .map(|s| product_sign(source, s))
        }))
    }

    /// Return the oriented derivative cross sign for a scalar parallel–rational pair
    /// only if both derivatives are decided and the cross is nonzero. A missing sign
    /// does not certify tangency.
    pub(super) fn certified_transverse_contact_sign(
        &self,
        other: &RationalBezier2,
        parallel_parameter: &BezierParameter2,
        other_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> Option<RealSign> {
        let (Some(parallel_parameter), Some(other_parameter)) =
            (parallel_parameter.scalar(), other_parameter.scalar())
        else {
            return None;
        };
        let Ok(Classification::Decided(parallel_derivative)) =
            self.derivative_at_with_policy(parallel_parameter, policy)
        else {
            return None;
        };
        let Classification::Decided(other_derivative) =
            other.derivative_at_affine_classified(other_parameter, policy)
        else {
            return None;
        };
        match real_sign(
            &(parallel_derivative.dx() * other_derivative.dy()
                - parallel_derivative.dy() * other_derivative.dx()),
            policy,
        ) {
            Some(sign @ (RealSign::Positive | RealSign::Negative)) => Some(sign),
            Some(RealSign::Zero) | None => None,
        }
    }

    /// Share polynomial coordinate coefficients across distances. Preserve an affine
    /// quadratic’s known degree instead of expanding its controls. A rational source
    /// requires the homogeneous accessor.
    pub(super) fn polynomial_power_basis(&self) -> CurveResult<&(Vec<Real>, Vec<Real>)> {
        if let Some(power_basis) = self.data.source.polynomial_power_basis.get() {
            return Ok(power_basis);
        }
        let power_basis = match self.source() {
            BezierParallelSource2::Quadratic(source) => {
                // Preserve the certified affine degree. Re-expanding shifted
                // Bernstein controls can hide zero coefficients and inflate
                // the field used to replay a selected source parameter.
                if let Some(line) = source.retained_exact_line_image() {
                    (
                        vec![line.start().x().clone(), line.end().x() - line.start().x()],
                        vec![line.start().y().clone(), line.end().y() - line.start().y()],
                    )
                } else {
                    polynomial_control_power_basis(&source.control_points())?
                }
            }
            BezierParallelSource2::Cubic(source) => {
                polynomial_control_power_basis(&source.control_points())?
            }
            BezierParallelSource2::Rational(_) => {
                return Err(CurveError::Topology(
                    "rational parallel requested a polynomial source basis".to_owned(),
                ));
            }
        };
        let _ = self.data.source.polynomial_power_basis.set(power_basis);
        Ok(self
            .data
            .source
            .polynomial_power_basis
            .get()
            .expect("parallel polynomial basis was initialized"))
    }

    /// Borrow source numerators and an optional denominator from the shared power basis.
    /// Polynomial sources use implicit weight one and rational sources retain their
    /// authored weight.
    pub(super) fn source_power_basis(&self) -> CurveResult<BezierParallelPowerBasisRef<'_>> {
        match self.source() {
            BezierParallelSource2::Quadratic(_) | BezierParallelSource2::Cubic(_) => {
                let (x_numerator, y_numerator) = self.polynomial_power_basis()?;
                Ok(BezierParallelPowerBasisRef {
                    x_numerator,
                    y_numerator,
                    weight: None,
                })
            }
            BezierParallelSource2::Rational(source) => {
                let source = source.homogeneous_power_basis()?;
                Ok(BezierParallelPowerBasisRef {
                    x_numerator: &source.x_numerator,
                    y_numerator: &source.y_numerator,
                    weight: Some(&source.weight),
                })
            }
        }
    }

    /// Certifies the orthonormal source frame at one selected point. A circle
    /// retains that local frame even when the source has singularities elsewhere.
    pub(super) fn certify_source_frame_at(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        if let Some(weight) = self.source_power_basis()?.weight {
            match policy.strict_predicate_pass(|| parameter.polynomial_sign(weight, policy))? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let speed_squared = parallel_speed_squared_polynomial(self.differential()?)?;
        Ok(
            match policy
                .strict_predicate_pass(|| parameter.polynomial_sign(&speed_squared, policy))?
            {
                Classification::Decided(RealSign::Positive) => Classification::Decided(()),
                Classification::Decided(RealSign::Zero) => {
                    Classification::Uncertain(UncertaintyReason::Boundary)
                }
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "source speed squared was certified negative".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// A finite regular neighborhood of a selected source point, including
    /// parameters outside the unit chart. Only the source frame is required;
    /// a cusp or collapse of this normal parallel does not remove that frame.
    #[cfg(feature = "svg")]
    pub(super) fn regular_source_envelope_at(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameterRange2>> {
        let strict = policy.strict_counterpart();
        decided!(self.certify_source_frame_at(parameter, &strict)?, Ok);
        let increasing = decided!(
            self.incident_domain_from_parameter(
                parameter,
                BezierParameterRayDirection2::Increasing,
                &strict,
            )?,
            Ok
        );
        if let Some(bridge) = increasing.bridge() {
            match compare_reals(bridge.start(), bridge.end(), &strict) {
                Some(std::cmp::Ordering::Less) => {
                    return Ok(Classification::Decided(
                        CurveParameterRange2::new_validated(
                            bridge.start().clone().into(),
                            bridge.end().clone().into(),
                        ),
                    ));
                }
                Some(std::cmp::Ordering::Equal) => {}
                Some(std::cmp::Ordering::Greater) => {
                    return Err(CurveError::InvalidBezierRange);
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            }
        }
        // An exact endpoint has no nonempty isolating bridge. The existing
        // ray owner proves the first barrier on either side; select interior
        // points of those rays rather than crossing an arbitrary +/-1 window.
        let decreasing = decided!(
            self.incident_domain_from_parameter(
                parameter,
                BezierParameterRayDirection2::Decreasing,
                &strict,
            )?,
            Ok
        );
        let lower = match decreasing.barrier() {
            Some(barrier) => decided!(
                barrier.strict_scalar_between(
                    &BezierParameter2::Exact(decreasing.anchor().clone()),
                    &strict,
                )?,
                Ok
            ),
            None => decreasing.anchor() - Real::one(),
        };
        let upper = match increasing.barrier() {
            Some(barrier) => decided!(
                BezierParameter2::Exact(increasing.anchor().clone())
                    .strict_scalar_between(barrier, &strict)?,
                Ok
            ),
            None => increasing.anchor() + Real::one(),
        };
        Ok(Classification::Decided(
            CurveParameterRange2::new_validated(lower.into(), upper.into()),
        ))
    }

    /// Certifies only the source and normal frame consumed by this query.
    /// Incident rays are open at their pole or speed barrier. A zero offset
    /// needs source finiteness but carries no unit-normal premise.
    pub(super) fn certify_source_frame_in_domain(
        &self,
        domain: SelectedThirdAxisDomain2<'_>,
        frame: Option<&BezierAnalyticParallelTangentField2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        policy.strict_predicate_pass(|| {
            let source = self.source_power_basis()?;
            if let Some(weight) = source.weight {
                match domain.polynomial_is_nonzero(weight, policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if self.distance().zero_status() != ZeroKnowledge::Zero {
                let differential = self.differential()?;
                let (x, y) = frame
                    .map(|frame| (&frame.x[..], &frame.y[..]))
                    .unwrap_or((&differential.tangent_x, &differential.tangent_y));
                let speed_squared =
                    polynomial_add(&polynomial_multiply(x, x), &polynomial_multiply(y, y));
                match domain.polynomial_is_nonzero(&speed_squared, policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            Ok(Classification::Decided(()))
        })
    }

    /// Require the source denominator to stay nonzero throughout the closed unit chart.
    /// Forward root isolation errors and uncertainty from the weight proof.
    pub(super) fn certify_finite_source(
        source: &BezierParallelPowerBasisRef<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        Self::certify_finite_weight(source.weight, policy)
    }

    /// Accept implicit unit weight under live work. For an explicit weight isolate roots
    /// on the closed unit interval. A zero polynomial or any root yields boundary
    /// uncertainty. A refused coefficient copy stops before normalization.
    pub(super) fn certify_finite_weight(
        weight: Option<&[Real]>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        crate::policy::classify_result_with_work(|| {
            let Some(weight) = weight else {
                return Ok(Classification::Decided(()));
            };
            let coefficients = decided!(crate::storage::copy(weight), Ok);
            let weight_polynomial = match polynomial_from_coefficients(coefficients, policy)? {
                Classification::Decided(Some(polynomial)) => polynomial,
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            Ok(
                match weight_polynomial.isolate_unit_interval_roots_with_policy(policy)? {
                    Classification::Decided(roots) if roots.is_empty() => {
                        Classification::Decided(())
                    }
                    Classification::Decided(_) => {
                        Classification::Uncertain(UncertaintyReason::Boundary)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            )
        })
    }

    /// Check the source tangent numerator for stationarity on the unit interval.
    /// Rational callers must independently establish a finite denominator.
    pub(super) fn certify_regular_differential(
        differential: &BezierParallelDifferential2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        Self::certify_regular_tangent_field(
            &differential.tangent_x,
            &differential.tangent_y,
            policy,
        )
    }

    /// Isolate zeros of the tangent’s squared norm on the closed unit chart and check
    /// positivity at zero. A stationary parameter or identically vanishing field
    /// prevents a regularity certificate.
    pub(super) fn certify_regular_tangent_field(
        tangent_x: &[Real],
        tangent_y: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let speed_squared = polynomial_add(
            &polynomial_multiply(tangent_x, tangent_x),
            &polynomial_multiply(tangent_y, tangent_y),
        );
        let speed_polynomial = match polynomial_from_coefficients(speed_squared, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        match speed_polynomial.isolate_unit_interval_roots_with_policy(policy)? {
            Classification::Decided(roots) if roots.is_empty() => {}
            Classification::Decided(_) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match real_sign(&speed_polynomial.evaluate(&Real::zero()), policy) {
            Some(RealSign::Positive) => Ok(Classification::Decided(())),
            Some(RealSign::Zero) => Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            Some(RealSign::Negative) => Err(CurveError::Topology(
                "Bezier tangent squared norm was certified negative".to_owned(),
            )),
            None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }

    /// Cache the source tangent polynomials and their derivatives for reuse at every
    /// distance. For a rational coordinate `X/W` store `X′W − XW′`, leaving division by
    /// `W²` and pole checks to consumers. A refused coefficient copy, derivative or
    /// numerator product stops before the differential enters the cache.
    pub(super) fn differential(&self) -> CurveResult<&BezierParallelDifferential2> {
        if let Some(differential) = self.data.source.differential.get() {
            return Ok(differential);
        }
        let (tangent_x, tangent_y) = match self.source() {
            BezierParallelSource2::Quadratic(_) | BezierParallelSource2::Cubic(_) => {
                let (source_x, source_y) = self.polynomial_power_basis()?;
                (
                    polynomial_derivative(source_x)?,
                    polynomial_derivative(source_y)?,
                )
            }
            BezierParallelSource2::Rational(source) => {
                let source = source.homogeneous_power_basis()?;
                let x_numerator = polynomial_trim_structural_zeros(crate::storage::require_slots(
                    crate::storage::copy(&source.x_numerator),
                )?);
                let y_numerator = polynomial_trim_structural_zeros(crate::storage::require_slots(
                    crate::storage::copy(&source.y_numerator),
                )?);
                let weight = polynomial_trim_structural_zeros(crate::storage::require_slots(
                    crate::storage::copy(&source.weight),
                )?);
                let x_derivative = polynomial_derivative(&x_numerator)?;
                let y_derivative = polynomial_derivative(&y_numerator)?;
                let weight_derivative = polynomial_derivative(&weight)?;
                let tangent = |derivative: &[Real], numerator: &[Real]| {
                    polynomial_product_difference(
                        derivative,
                        &weight,
                        numerator,
                        &weight_derivative,
                    )
                    .ok_or(CurveError::StorageUnavailable)
                };
                (
                    tangent(&x_derivative, &x_numerator)?,
                    tangent(&y_derivative, &y_numerator)?,
                )
            }
        };
        let differential = BezierParallelDifferential2 {
            tangent_derivative_x: polynomial_derivative(&tangent_x)?,
            tangent_derivative_y: polynomial_derivative(&tangent_y)?,
            tangent_x,
            tangent_y,
        };
        let _ = self.data.source.differential.set(differential);
        Ok(self
            .data
            .source
            .differential
            .get()
            .expect("parallel differential was initialized"))
    }

    /// Returns the signed distance measured along the source's left normal.
    pub fn distance(&self) -> &Real {
        &self.data.distance
    }

    /// Decide whether source evaluation exactly represents this parallel.
    /// An unresolved strict decision leaves the original signed distance in force.
    pub(crate) fn strict_distance_is_zero(&self) -> Classification<bool> {
        crate::policy::classify_with_work(|| {
            match crate::classify::is_zero(self.distance(), &CurveContext::STRICT) {
                Some(zero) => Classification::Decided(zero),
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            }
        })
    }

    /// Evaluates the retained source at any finite affine parameter.
    ///
    /// Corner construction uses this after an offset-incidence solve has
    /// certified the same parameter on an analytic parallel. Keeping the
    /// source evaluation on the shared carrier avoids allocating a temporary
    /// zero-distance parallel merely to recover the tangency contact.
    pub(crate) fn source_point_at(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<Point2> {
        crate::policy::classify_with_work(|| match self.source() {
            BezierParallelSource2::Quadratic(source) => source
                .point_at(parameter.clone())
                .map_or_else(crate::policy::projection_failure, Classification::Decided),
            BezierParallelSource2::Cubic(source) => source
                .point_at(parameter.clone())
                .map_or_else(crate::policy::projection_failure, Classification::Decided),
            BezierParallelSource2::Rational(source) => {
                source.point_at_affine_classified(parameter, policy)
            }
        })
    }

    /// Borrow the rational source when present so evaluation can enforce its explicit
    /// weight guard. Polynomial sources need no stored denominator.
    pub(super) fn rational_source(&self) -> Option<&RationalBezier2> {
        match self.source() {
            BezierParallelSource2::Rational(source) => Some(source),
            BezierParallelSource2::Quadratic(_) | BezierParallelSource2::Cubic(_) => None,
        }
    }

    /// Evaluates this analytic parallel at any finite affine parameter.
    ///
    /// Fragment and operation ranges own parameter admission. Evaluation
    /// certifies a finite source point and, for nonzero displacement, its
    /// defined normal at the requested parameter. An exhausted enclosing work
    /// scope blocks publication even when the coordinates are rational.
    pub fn point_at(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_with_policy(parameter, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::AnalyticParallel,
                    value,
                )
            })
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if real_sign(self.distance(), policy) == Some(RealSign::Zero) {
            return Ok(classification_after_work(
                self.source_point_at(parameter, policy),
            ));
        }
        let differential = self.differential()?;
        let [source_x, source_y] = if let Some(source) = self.rational_source() {
            let source = source.homogeneous_power_basis()?;
            let weight = Real::eval_poly(&source.weight, parameter);
            match real_sign(&weight, policy) {
                Some(RealSign::Positive | RealSign::Negative) => {}
                Some(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
            [
                (Real::eval_poly(&source.x_numerator, parameter) / &weight)?,
                (Real::eval_poly(&source.y_numerator, parameter) / weight)?,
            ]
        } else {
            let (source_x, source_y) = self.polynomial_power_basis()?;
            [
                Real::eval_poly(source_x, parameter),
                Real::eval_poly(source_y, parameter),
            ]
        };
        let tangent_x = Real::eval_poly(&differential.tangent_x, parameter);
        let tangent_y = Real::eval_poly(&differential.tangent_y, parameter);
        let speed_squared = &tangent_x * &tangent_x + &tangent_y * &tangent_y;
        match real_sign(&speed_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "Bezier derivative squared norm was certified negative".to_owned(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let speed = speed_squared.sqrt()?;
        let normal_x = ((Real::zero() - &tangent_y) / &speed)?;
        let normal_y = (tangent_x / &speed)?;
        let dx = self.distance() * normal_x;
        let dy = self.distance() * normal_y;
        Ok(classification_after_work(
            Point2::try_new(&source_x + dx, &source_y + dy)
                .map_or_else(crate::policy::projection_failure, Classification::Decided),
        ))
    }

    /// Evaluates the exact first derivative at any finite affine parameter.
    ///
    /// Fragment and operation ranges determine admissible parameters. A source
    /// pole is excluded. Zero distance returns the source derivative even at a
    /// stationary point. Nonzero distance requires a defined source normal.
    /// A cusp of the parallel on a regular source has an exact zero derivative.
    /// An inconclusive cusp identity leaves the exact scale expression intact.
    /// A refused proof allocation blocks evaluation.
    /// Denied work blocks evaluation even for a translated line.
    pub fn derivative_at(&self, parameter: &Real) -> crate::ExactCurveResult<CurveDerivative2> {
        self.derivative_at_with_policy(parameter, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::AnalyticParallel,
                    value,
                )
            })
    }

    /// [`Self::derivative_at`] under an explicit predicate policy.
    pub(crate) fn derivative_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveDerivative2>> {
        crate::policy::classify_result_with_work(|| {
            if real_sign(self.distance(), policy) == Some(RealSign::Zero) {
                return match self.source() {
                    BezierParallelSource2::Quadratic(_) | BezierParallelSource2::Cubic(_) => {
                        let differential = self.differential()?;
                        Ok(Classification::Decided(CurveDerivative2::new(
                            Real::eval_poly(&differential.tangent_x, parameter),
                            Real::eval_poly(&differential.tangent_y, parameter),
                        )))
                    }
                    BezierParallelSource2::Rational(source) => {
                        Ok(source.derivative_at_affine_classified(parameter, policy))
                    }
                };
            }
            let differential = self.differential()?;
            let weight = if let Some(source) = self.rational_source() {
                let source = source.homogeneous_power_basis()?;
                let weight = Real::eval_poly(&source.weight, parameter);
                match real_sign(&weight, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => {}
                    Some(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                }
                Some(weight)
            } else {
                None
            };
            let tangent_x = Real::eval_poly(&differential.tangent_x, parameter);
            let tangent_y = Real::eval_poly(&differential.tangent_y, parameter);
            let tangent_derivative_x =
                Real::eval_poly(&differential.tangent_derivative_x, parameter);
            let tangent_derivative_y =
                Real::eval_poly(&differential.tangent_derivative_y, parameter);
            let speed_squared = &tangent_x * &tangent_x + &tangent_y * &tangent_y;
            match real_sign(&speed_squared, policy) {
                Some(RealSign::Positive) => {}
                Some(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Some(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "Bezier derivative squared norm was certified negative".to_owned(),
                    ));
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
            let speed = speed_squared.clone().sqrt()?;
            let speed_cubed = &speed_squared * &speed;
            // For H=(X'W-XW', Y'W-YW'), S=H·H and C=H'_x H_y-H'_y H_x,
            // JH' S-JH(H·H')=H C. Both coordinates therefore share one scalar:
            // Q'=H*(1/W²+d C/S^(3/2)), with W=1 for a polynomial source.
            let curvature = &tangent_derivative_x * &tangent_y - &tangent_derivative_y * &tangent_x;
            let weight_squared = weight.map_or_else(Real::one, |weight| &weight * &weight);
            let source_scale = (Real::one() / &weight_squared)?;
            let normal_curvature = self.distance() * curvature;
            let mut scale = &source_scale + (&normal_curvature / speed_cubed)?;
            if scale.zero_status() != ZeroKnowledge::Zero && scale.exact_rational_ref().is_none() {
                let proof = policy.bounded_exact_predicate_pass(|| -> CurveResult<Option<Real>> {
                    let Some(sign @ (RealSign::Positive | RealSign::Negative)) =
                        real_sign(&normal_curvature, policy)
                    else {
                        return Ok(None);
                    };
                    // K²=S³ determines the magnitude without a nested square
                    // root. Its sign distinguishes a cusp from the opposite
                    // normal sheet, where the derivative is twice P'.
                    let signed_curvature = &normal_curvature * &weight_squared;
                    let squared_difference = &signed_curvature * &signed_curvature
                        - &speed_squared * &speed_squared * &speed_squared;
                    let selected_scale = if sign == RealSign::Negative {
                        Real::zero()
                    } else {
                        Real::from(2_i8) * &source_scale
                    };
                    match crate::classify::is_zero(&squared_difference, policy) {
                        Some(true) => return Ok(Some(selected_scale)),
                        Some(false) => return Ok(None),
                        None => {}
                    }
                    if matches!(self.source(), BezierParallelSource2::Quadratic(_)) {
                        let speed_squared = parallel_speed_squared_polynomial(differential)?;
                        let mut curvature = parallel_signed_curvature_polynomial(
                            differential,
                            None,
                            self.distance(),
                        )?;
                        if sign == RealSign::Positive {
                            curvature =
                                crate::bezier_power::polynomial_scaled(curvature, &-Real::one());
                        }
                        if exact_quadratic_parallel_cusp_candidates(
                            &speed_squared,
                            &curvature,
                            policy,
                        )?
                        .is_some_and(|candidates| candidates.iter().any(|cusp| cusp == parameter))
                        {
                            return Ok(Some(selected_scale));
                        }
                    }
                    Ok(None)
                });
                // An unavailable equality proof leaves the exact expression
                // intact. A denied proof cannot publish a derivative.
                let witness = proof
                    .map(Classification::Decided)
                    .unwrap_or_else(crate::policy::projection_failure);
                if let Some(certified_scale) = decided!(optional_specialization(witness), Ok) {
                    scale = certified_scale;
                }
            }
            Ok(Classification::Decided(CurveDerivative2::new(
                tangent_x * &scale,
                tangent_y * scale,
            )))
        })
    }

    /// Isolates source singularities and parallel cusps on a closed exact range.
    ///
    /// Poles outside the range do not restrict this query. Root evidence stays
    /// in the source chart, and selected endpoint authorities decide membership.
    ///
    /// On regular source spans a parallel cusp satisfies
    /// `d * (P'' x P') + |P'|^3 = 0`. The root scheduler isolates the polynomial
    /// obtained by squaring that equation, then rejects source singularities and
    /// the opposite-sign roots introduced by squaring.
    ///
    /// Zero distance retains source singularities without adding cusp events.
    /// A pole or a whole interval of stationary parallel points blocks this
    /// isolated-event query. A refused speed, curvature, cusp equation
    /// or root slot blocks the entire inventory, as does denied work.
    /// Retry on the same carrier with resources available.
    pub fn singularity_analysis(
        &self,
        range: &CurveParameterRange2,
    ) -> crate::ExactCurveResult<BezierParallelSingularityAnalysis2> {
        self.singularity_analysis_with_policy(range, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::AnalyticParallel,
                    value,
                )
            })
    }

    /// The strict sign of the derivative scale `1 - d k` throughout `range`
    /// when every parallel cusp and source singularity of the range lies at
    /// one of its ends, and `None` otherwise. The sign is then also the
    /// one-sided limit at each end, where a cusp makes the scale vanish.
    fn derivative_scale_sign_without_interior_cusps(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RealSign>>> {
        let analysis = decided!(self.singularity_analysis_with_policy(range, policy)?, Ok);
        for event in analysis
            .parallel_cusps()
            .iter()
            .chain(analysis.source_singularities())
        {
            let event = CurveParameter2::from(event.clone());
            let mut at_end = false;
            for end in [range.start(), range.end()] {
                match event.same_value(end, policy)? {
                    Classification::Decided(equal) => at_end |= equal,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if !at_end {
                return Ok(Classification::Decided(None));
            }
        }
        let interior = decided!(range.strict_interior_scalar(policy)?, Ok);
        Ok(
            match self.parallel_derivative_scale_sign_at_exact(&interior, policy)? {
                Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => {
                    Classification::Decided(Some(sign))
                }
                Classification::Decided(RealSign::Zero) => Classification::Decided(None),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// [`Self::singularity_analysis`] under an explicit predicate policy.
    /// Nested resource refusals reach partition and offset consumers as
    /// terminal uncertainty, even when a coefficient builder returns an error.
    pub(crate) fn singularity_analysis_with_policy(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelSingularityAnalysis2>> {
        crate::policy::classify_resource_errors(self.isolate_singularities(range, policy))
    }

    /// Exclude poles before isolating speed and cusp roots. Keep only
    /// negative-curvature candidates on the squared cusp equation.
    fn isolate_singularities(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParallelSingularityAnalysis2>> {
        decided!(decided_after_work(()), Ok);
        let domain = CurveParameterDomain2::new(range, None);
        let source = match self.rational_source() {
            Some(source) => Some(source.homogeneous_power_basis()?),
            None => None,
        };
        let differential = self.differential()?;
        let weight = if let Some(source) = source {
            let weight =
                polynomial_trim_structural_zeros(require_slots(storage::copy(&source.weight))?);
            let weight_polynomial =
                match polynomial_from_coefficients(require_slots(storage::copy(&weight))?, policy)?
                {
                    Classification::Decided(Some(polynomial)) => polynomial,
                    Classification::Decided(None) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            match domain.finite_roots(&weight_polynomial, policy)? {
                Classification::Decided(roots) if roots.is_empty() => {}
                Classification::Decided(_) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            Some(weight)
        } else {
            None
        };
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        let speed_polynomial = match polynomial_from_coefficients(
            require_slots(storage::copy(&speed_squared))?,
            policy,
        )? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let source_singularities = decided!(domain.finite_roots(&speed_polynomial, policy)?, Ok);
        if real_sign(self.distance(), policy) == Some(RealSign::Zero) {
            return Ok(decided_after_work(BezierParallelSingularityAnalysis2 {
                range: range.clone(),
                source_singularities,
                parallel_cusps: Vec::new(),
                source_speed_squared_degree: speed_polynomial.degree(),
                parallel_cusp_polynomial_degree: None,
            }));
        }

        let signed_curvature_term =
            parallel_signed_curvature_polynomial(differential, weight.as_deref(), self.distance())?;
        let squared_cusp_polynomial =
            parallel_cusp_residual(&signed_curvature_term, &speed_squared)?;
        let cusp_polynomial = match polynomial_from_coefficients(squared_cusp_polynomial, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                // K²=S³ identically does not choose a normal sheet. When S
                // is nonzero throughout this connected range, K cannot
                // vanish or change sign. K>0 at one retained endpoint then
                // excludes the unsquared cusp equation K+S^(3/2)=0 everywhere.
                if source_singularities.is_empty()
                    && decided!(
                        optional_predicate(
                            range
                                .start()
                                .polynomial_sign(&signed_curvature_term, policy)?
                        ),
                        Ok
                    ) == Some(RealSign::Positive)
                {
                    return Ok(Classification::Decided(
                        BezierParallelSingularityAnalysis2 {
                            range: range.clone(),
                            source_singularities,
                            parallel_cusps: Vec::new(),
                            source_speed_squared_degree: speed_polynomial.degree(),
                            parallel_cusp_polynomial_degree: None,
                        },
                    ));
                }
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        // Cusps stay selected roots of the cusp polynomial. Closed-form
        // radicals would defeat later exact sign and equality decisions at
        // cusp-split domain boundaries.
        let candidates = decided!(domain.finite_roots(&cusp_polynomial, policy)?, Ok);
        let mut parallel_cusps = Vec::new();
        for candidate in candidates {
            // On the squared cusp equation, a negative curvature term proves
            // both the intended unsquared sign and nonzero source speed. At
            // a source singularity the hodograph and curvature term vanish.
            // One sign certificate therefore excludes those roots too; no
            // comparison with a separately isolated source root is needed.
            let sign = decided!(
                signed_coefficients_at_parameter(&signed_curvature_term, &candidate, policy)?,
                Ok
            );
            if sign == RealSign::Negative {
                decided!(crate::storage::push(&mut parallel_cusps, candidate), Ok);
            }
        }
        Ok(decided_after_work(BezierParallelSingularityAnalysis2 {
            range: range.clone(),
            source_singularities,
            parallel_cusps,
            source_speed_squared_degree: speed_polynomial.degree(),
            parallel_cusp_polynomial_degree: Some(cusp_polynomial.degree()),
        }))
    }

    /// A constant parallel must satisfy the squared cusp equation identically.
    /// One nonzero coefficient therefore certifies a nonconstant image on
    /// every nonempty regular interval, even when its midpoint is a cusp or
    /// its two endpoints coincide. No root isolation or scalar sampling is needed.
    pub(crate) fn nonconstant_image_certificate(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let differential = self.differential()?;
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        let source = self.source_power_basis()?;
        let curvature =
            parallel_signed_curvature_polynomial(differential, source.weight, self.distance())?;
        let cusp = parallel_cusp_residual(&curvature, &speed_squared)?;
        Ok(
            match polynomial_coefficients_are_identically_zero(&cusp, policy) {
                Classification::Decided(false) => Classification::Decided(()),
                // The squared identity alone cannot select the normal's sheet.
                Classification::Decided(true) => {
                    Classification::Uncertain(UncertaintyReason::Boundary)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Builds a Levien-style endpoint-tangent cubic for later verification.
    ///
    /// Requires evaluable parallel points at both endpoints and the midpoint,
    /// and known nonzero derivatives at both endpoints. With independent
    /// endpoint tangents, two positive arm multipliers place the cubic midpoint
    /// on the exact parallel at `t = 1/2`. If the solve cannot establish both
    /// positive multipliers, the Hermite construction uses one third of each
    /// endpoint derivative as the corresponding control displacement.
    /// [`Self::verify_polynomial_candidate`] checks the full parameter interval.
    pub fn levien_cubic_candidate(&self) -> crate::ExactCurveResult<LevienCubicOffsetCandidate2> {
        self.levien_cubic_candidate_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Offset,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Offset,
                    crate::CurveFamily2::AnalyticParallel,
                    value,
                )
            })
    }

    /// [`Self::levien_cubic_candidate`] under an explicit predicate policy.
    pub(crate) fn levien_cubic_candidate_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<LevienCubicOffsetCandidate2>> {
        let zero = Real::zero();
        let one = Real::one();
        let half = (Real::one() / Real::from(2_i8))?;
        let start = decided!(self.point_at_with_policy(&zero, policy)?, Ok);
        let end = decided!(self.point_at_with_policy(&one, policy)?, Ok);
        let midpoint = decided!(self.point_at_with_policy(&half, policy)?, Ok);
        let start_derivative = decided!(self.derivative_at_with_policy(&zero, policy)?, Ok);
        let end_derivative = decided!(self.derivative_at_with_policy(&one, policy)?, Ok);
        if start_derivative.zero_status() != ZeroKnowledge::NonZero
            || end_derivative.zero_status() != ZeroKnowledge::NonZero
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }

        let tangent_cross = start_derivative.dx() * end_derivative.dy()
            - start_derivative.dy() * end_derivative.dx();
        let midpoint_base = start.lerp(&end, half);
        let midpoint_delta = midpoint.delta_from(&midpoint_base);
        let rhs_scale = (Real::from(8_i8) / Real::from(3_i8))?;
        let rhs_x = midpoint_delta.0 * &rhs_scale;
        let rhs_y = midpoint_delta.1 * rhs_scale;
        let solved_arms = match real_sign(&tangent_cross, policy) {
            Some(RealSign::Positive | RealSign::Negative) => {
                let start_arm = ((&rhs_x * end_derivative.dy() - &rhs_y * end_derivative.dx())
                    / &tangent_cross)?;
                let end_arm = ((start_derivative.dy() * &rhs_x - start_derivative.dx() * &rhs_y)
                    / &tangent_cross)?;
                match (real_sign(&start_arm, policy), real_sign(&end_arm, policy)) {
                    (Some(RealSign::Positive), Some(RealSign::Positive)) => {
                        Some((start_arm, end_arm))
                    }
                    _ => None,
                }
            }
            Some(RealSign::Zero) | None => None,
        };
        let (control1, control2, matched_midpoint) = if let Some((start_arm, end_arm)) = solved_arms
        {
            (
                start.translated(
                    start_derivative.dx() * &start_arm,
                    start_derivative.dy() * start_arm,
                ),
                end.translated(
                    Real::zero() - end_derivative.dx() * &end_arm,
                    Real::zero() - end_derivative.dy() * end_arm,
                ),
                true,
            )
        } else {
            let one_third = (Real::one() / Real::from(3_i8))?;
            (
                start.translated(
                    start_derivative.dx() * &one_third,
                    start_derivative.dy() * &one_third,
                ),
                end.translated(
                    Real::zero() - end_derivative.dx() * &one_third,
                    Real::zero() - end_derivative.dy() * one_third,
                ),
                false,
            )
        };
        Ok(Classification::Decided(LevienCubicOffsetCandidate2 {
            curve: CubicBezier2::new(start, control1, control2, end),
            matched_midpoint,
            distance: self.distance().clone(),
        }))
    }

    /// Conservatively verifies a polynomial Bezier candidate against this exact parallel.
    ///
    /// Each dyadic leaf bounds the midpoint error plus a Lipschitz remainder.
    /// Source and candidate derivative control hulls bound speed, while
    /// `|n'| <= |P''| / |P'|` bounds variation of the exact unit normal. No
    /// sampled normal ray or floating conversion participates in acceptance.
    /// At a certified zero distance a polynomial source is verified directly,
    /// including constant spans and stationary points. This verifier accepts
    /// quadratic and cubic polynomial sources and candidates.
    pub fn verify_polynomial_candidate(
        &self,
        candidate: BezierParallelApproximationCurve2,
        options: &BezierParallelVerificationOptions,
    ) -> crate::ExactCurveResult<CertifiedBezierParallelApproximation2> {
        self.verify_polynomial_candidate_with_policy(
            candidate,
            options,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::AnalyticParallel,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::AnalyticParallel,
                value,
            )
        })
    }

    /// [`Self::verify_polynomial_candidate`] under an explicit predicate policy.
    pub(crate) fn verify_polynomial_candidate_with_policy(
        &self,
        candidate: BezierParallelApproximationCurve2,
        options: &BezierParallelVerificationOptions,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CertifiedBezierParallelApproximation2>> {
        self.verify_polynomial_candidate_with_depth_diagnostic(candidate, options, policy)
            .map(|(result, _)| result)
    }

    /// Return the tube verification outcome and whether the verifier reached a cell that
    /// needed further subdivision at the depth limit. A failed admission has no such cell.
    pub(crate) fn verify_polynomial_candidate_with_depth_diagnostic(
        &self,
        candidate: BezierParallelApproximationCurve2,
        options: &BezierParallelVerificationOptions,
        policy: &CurveContext,
    ) -> CurveResult<(Classification<CertifiedBezierParallelApproximation2>, bool)> {
        let mut reached = false;
        let result =
            self.verify_polynomial_candidate_impl(candidate, options, policy, &mut reached)?;
        Ok((result, reached))
    }

    /// Admit the source and accumulate dyadic verification evidence. Publish the requested
    /// tube bound only after every cell succeeds. Record depth cutoffs for adaptive callers.
    fn verify_polynomial_candidate_impl(
        &self,
        candidate: BezierParallelApproximationCurve2,
        options: &BezierParallelVerificationOptions,
        policy: &CurveContext,
        depth_limit_reached: &mut bool,
    ) -> CurveResult<Classification<CertifiedBezierParallelApproximation2>> {
        let normal_distance = if !matches!(self.source(), BezierParallelSource2::Rational(_))
            && self.strict_distance_is_zero() == Classification::Decided(true)
        {
            None
        } else {
            let analysis = decided!(
                self.singularity_analysis_with_policy(&CurveParameterRange2::unit(), policy)?,
                Ok
            );
            if !analysis.source_is_regular() {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(self.distance())
        };
        let source = match self.source() {
            BezierParallelSource2::Quadratic(source) => {
                PolynomialBezierNode2::Quadratic(source.clone())
            }
            BezierParallelSource2::Cubic(source) => PolynomialBezierNode2::Cubic(source.clone()),
            BezierParallelSource2::Rational(_) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        };
        let candidate_node = PolynomialBezierNode2::from_candidate(&candidate);
        let mut trace = ParallelVerificationTrace::default();
        let result = verify_parallel_node(
            source,
            candidate_node,
            normal_distance,
            options,
            policy,
            0,
            &mut trace,
        )?;
        *depth_limit_reached = trace.depth_limit_reached;
        match result {
            Classification::Decided(()) => Ok(Classification::Decided(
                CertifiedBezierParallelApproximation2 {
                    curve: candidate,
                    error_bound: options.max_error.clone(),
                    leaf_count: trace.leaf_count,
                    maximum_depth: trace.maximum_depth,
                    distance: self.distance().clone(),
                },
            )),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }
}
