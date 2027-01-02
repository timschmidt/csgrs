//! Source tangents and traversal directions for analytic parallels.
//!
//! The homogeneous derivative numerator H has the same orientation as
//! the affine velocity wherever the source weight is nonzero. On a regular
//! cell, cancelling a common factor requires its sign to keep the selected
//! side of a stationary endpoint. A parallel can reverse direction again
//! at a cusp. Apply its derivative scale only in parallel tangent queries.
//!
//! Checked storage covers the coefficient rows, grids and retained fields
//! constructed here. Scalar expressions and solver work have separate costs.

use super::*;
use crate::bezier_algebraic_image::quotient::product;
use crate::bezier_power::{polynomial_difference, polynomial_sum, scaled_copy, squared_norm};
use crate::policy::{classification_after_work, decided_after_work, poll_work};
use crate::storage::{self, require_slots};
use triomphe::Arc;

#[cfg(test)]
mod tests;

/// Cross and dot of two vector polynomials in independent parameters.
/// Rows follow the first parameter and columns the second. Form both
/// products before any sign decision, keeping zero padding. A refused
/// table or coefficient row discards both forms.
fn tangent_products(
    [x, y]: [&[Real]; 2],
    [u, v]: [&[Real]; 2],
) -> CurveResult<(BivariatePolynomial, BivariatePolynomial)> {
    let cross = bivariate_outer_product(x, v)?.difference(&bivariate_outer_product(y, u)?)?;
    let dot = bivariate_outer_product(x, u)?.sum(&bivariate_outer_product(y, v)?)?;
    Ok((cross, dot))
}

/// Combine the determinant and inner product on the same parameter
/// grid. Scale in place and reserve the sum before publishing it. The
/// caller owns the selected parameters and any direction reversal.
pub(super) fn weighted_tangent_product(
    first: [&[Real]; 2],
    second: [&[Real]; 2],
    cross_scale: &Real,
    dot_scale: &Real,
) -> CurveResult<BivariatePolynomial> {
    let (cross, dot) = tangent_products(first, second)?;
    Ok(bivariate_scale(cross, cross_scale).sum(&bivariate_scale(dot, dot_scale))?)
}

impl BezierParallel2 {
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
    /// the direction for increasing source parameter unchanged.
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
    /// A refused product or sum stops the ray proof with a storage error.
    pub(super) fn source_tangent_field_for_offset_incidence(
        &self,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Arc<BezierAnalyticParallelTangentField2>>>> {
        decided!(poll_work(), Ok);
        if self.distance().zero_status() == ZeroKnowledge::Zero {
            return Ok(Classification::Decided(None));
        }
        let field = decided!(
            self.source_oriented_regularized_tangent_field(domain.finite, policy)?,
            Ok
        );
        let (Some(frame), Some(ray)) = (field.as_deref(), domain.extension) else {
            return Ok(decided_after_work(field));
        };
        match ray.is_empty(policy)? {
            Classification::Decided(true) => return Ok(decided_after_work(field)),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let differential = self.differential()?;
        let dot = polynomial_sum(
            &require_slots(product(&differential.tangent_x, &frame.x))?,
            &require_slots(product(&differential.tangent_y, &frame.y))?,
        )?;
        decided!(poll_work(), Ok);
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
            Classification::Decided(roots) if roots.is_empty() => Ok(decided_after_work(field)),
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
    /// An absent field means the certified GCD is constant. Denied work
    /// blocks even that cached answer. Reserve the primitive and reversed
    /// fields separately so a refused reversal can reuse the factorization.
    pub(super) fn source_oriented_regularized_tangent_field_at_interior(
        &self,
        interior: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Arc<BezierAnalyticParallelTangentField2>>>> {
        decided!(poll_work(), Ok);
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
                    field: storage::share(BezierAnalyticParallelTangentField2 { x, y })?,
                    reversed_field: OnceLock::new(),
                })
            };
            // Hypersolve's GCD and division certify all coefficients under
            // STRICT. Retain only that successful factorization evidence.
            decided!(poll_work(), Ok);
            let _ = self.data.source.primitive_tangent.set(primitive);
        }
        let Some(primitive) = self
            .data
            .source
            .primitive_tangent
            .get()
            .expect("successful source hodograph factorization was retained")
        else {
            return Ok(decided_after_work(None));
        };
        let strict = policy.strict_counterpart();
        let field = match real_sign(&Real::eval_poly(&primitive.factor, interior), &strict) {
            Some(RealSign::Positive) => &primitive.field,
            Some(RealSign::Negative) => {
                if let Some(field) = primitive.reversed_field.get() {
                    field
                } else {
                    let negative_one = Real::from(-1_i8);
                    let reversed = storage::share(BezierAnalyticParallelTangentField2 {
                        x: scaled_copy(&primitive.field.x, &negative_one)?,
                        y: scaled_copy(&primitive.field.y, &negative_one)?,
                    })?;
                    decided!(poll_work(), Ok);
                    primitive.reversed_field.get_or_init(|| reversed)
                }
            }
            Some(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "regular source branch interior remained singular".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        Ok(decided_after_work(Some(field.clone())))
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
    fn source_constant_tangent_field_at_interior(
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
        let cross = polynomial_difference(
            &scaled_copy(&differential.tangent_x, &direction_y)?,
            &scaled_copy(&differential.tangent_y, &direction_x)?,
        )?;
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
        let field = storage::share(BezierAnalyticParallelTangentField2 {
            x: require_slots(storage::singleton(direction_x))?,
            y: require_slots(storage::singleton(direction_y))?,
        })?;
        Ok(decided_after_work(Some(field)))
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
    /// A zero weight or speed leaves boundary uncertainty. Refusal of a
    /// squared-speed row stops construction before either point is retained.
    pub(crate) fn regular_source_point_and_tangent_support(
        &self,
        tangent_anchor: &Self,
        parameter: &CurveParameter2,
        range: &CurveParameterRange2,
        tangent_direction: RealSign,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(CurvePoint2, BezierAlgebraicChord2)>> {
        decided!(poll_work(), Ok);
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
        let speed_squared = squared_norm(x, y)?;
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
        Ok(decided_after_work((point, tangent)))
    }

    /// Tests the original source tangent at a retained parameter without
    /// materializing its coordinates or replacing its scalar authority.
    /// This tests the homogeneous numerator. The caller excludes weight
    /// zeros and chooses any one-sided extension separately.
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
            Ok(decided_after_work(CurvePoint2::from(point)))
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
    /// recomputation. A zero scale leaves the tangent undefined. Reserve
    /// both linear forms before signing the cross and then the dot. No
    /// partial pair is available on storage or work refusal.
    pub(super) fn vector_tangent_cross_and_dot_signs_with_tangent_field(
        &self,
        parameter: &CurveParameter2,
        vector_x: &Real,
        vector_y: &Real,
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        derivative_scale_sign: Option<RealSign>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(RealSign, RealSign)>> {
        decided!(poll_work(), Ok);
        let differential = self.differential()?;
        let (tangent_x, tangent_y) = tangent_field
            .map(|field| (&field.x[..], &field.y[..]))
            .unwrap_or((&differential.tangent_x, &differential.tangent_y));
        let cross = polynomial_difference(
            &scaled_copy(tangent_y, vector_x)?,
            &scaled_copy(tangent_x, vector_y)?,
        )?;
        let dot = polynomial_sum(
            &scaled_copy(tangent_x, vector_x)?,
            &scaled_copy(tangent_y, vector_y)?,
        )?;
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
        Ok(decided_after_work((
            product_sign(source_cross, scale),
            product_sign(source_dot, scale),
        )))
    }

    /// Sign `cross_scale * cross(vector, H) + dot_scale * dot(vector, H)`
    /// on the source tangent numerator H. Fold the weights into two
    /// coefficients before evaluating the single power row. The caller
    /// handles the parallel derivative scale and excludes source poles.
    /// A stationary numerator makes the expression zero. Refused row
    /// storage stops evaluation before the parameter is consumed.
    pub(crate) fn vector_source_tangent_cross_dot_linear_combination_sign(
        &self,
        parameter: &CurveParameter2,
        vector_x: &Real,
        vector_y: &Real,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(poll_work(), Ok);
        let differential = self.differential()?;
        let coefficient_x = dot_scale * vector_x - cross_scale * vector_y;
        let coefficient_y = cross_scale * vector_x + dot_scale * vector_y;
        parameter
            .polynomial_sign(
                &polynomial_sum(
                    &scaled_copy(&differential.tangent_x, &coefficient_x)?,
                    &scaled_copy(&differential.tangent_y, &coefficient_y)?,
                )?,
                policy,
            )
            .map(classification_after_work)
    }

    /// Returns the source-speed sign when two parallel queries retain the
    /// identical source and parameter evidence. In that structural case their
    /// source-tangent cross is exactly zero and their dot product is this
    /// nonnegative squared speed; no bivariate parameter-pair predicate is
    /// needed.
    fn shared_source_parameter_speed_sign(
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
        signed_coefficients_at_parameter(&speed_squared, parameter, policy)
            .map(classification_after_work)
            .map(Some)
    }

    /// Sign the first source tangent crossed with the second, then
    /// their dot product. Both use increasing source parameters. The
    /// caller owns denominator guards, derivative scales and traversal.
    /// Identical source and parameter evidence needs only a squared
    /// speed. A stationary numerator gives two zeros. A refused grid or
    /// undecided sign prevents publication of either result.
    pub(crate) fn source_tangent_pair_cross_and_dot_signs(
        &self,
        parameter: &BezierParameter2,
        other: &Self,
        other_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(RealSign, RealSign)>> {
        decided!(poll_work(), Ok);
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
        let (cross, dot) = tangent_products(
            [&first.tangent_x, &first.tangent_y],
            [&second.tangent_x, &second.tangent_y],
        )?;
        let cross = decided!(
            signed_bivariate_at_parameter_pair(&cross, parameter, other_parameter, policy)?,
            Ok
        );
        let dot = decided!(
            signed_bivariate_at_parameter_pair(&dot, parameter, other_parameter, policy)?,
            Ok
        );
        Ok(decided_after_work((cross, dot)))
    }

    /// Sign a weighted sum of the same two source products. A common
    /// positive speed denominator cancels for nonzero tangents. With
    /// identical source and parameter evidence only the dot weight can
    /// contribute. A stationary numerator gives zero before normalization.
    /// For distinct evidence sign the combined grid once, retaining cancellation
    /// between the two terms. Propagate a refused grid or sign predicate.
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
        decided!(poll_work(), Ok);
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
        let expression = weighted_tangent_product(
            [&first.tangent_x, &first.tangent_y],
            [&second.tangent_x, &second.tangent_y],
            cross_scale,
            dot_scale,
        )?;
        signed_bivariate_at_parameter_pair(&expression, parameter, other_parameter, policy)
            .map(classification_after_work)
    }
}
