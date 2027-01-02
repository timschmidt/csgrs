//! Transport chord endpoints without separating correlated coordinates.
//! A selected field uses ascending homogeneous coefficients. Each map
//! retains the original denominator even if the new numerator is zero.

use super::*;
use crate::bezier_algebraic_image::map_coefficients;

/// Form A + kB in power order with zero extension. Preserve all slots
/// and stop on either a scratch or a result allocation failure.
fn add_scaled(a: &[Real], b: &[Real], k: &Real) -> Classification<Vec<Real>> {
    crate::policy::classify_with_work(|| {
        coefficient_storage(hypersolve::bivariate_arithmetic::polynomial_add_scaled(
            a, b, k,
        ))
    })
}

impl BezierAlgebraicChord2 {
    /// Translates retained endpoint evidence by a represented exact vector.
    ///
    /// A one-field algebraic image remains a rational expression in the same
    /// selected root: `N + delta*D` over its original denominator. Correlated
    /// chord-pair intersections need a distinct translated-support carrier and
    /// therefore stay explicit instead of being flattened.
    pub(crate) fn translated(
        &self,
        delta_x: &Real,
        delta_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        decided!(self.consume_policy(policy), Ok);
        let start = decided!(
            Self::translated_endpoint(&self.data.start, delta_x, delta_y, policy)?,
            Ok
        );
        let end = decided!(
            Self::translated_endpoint(&self.data.end, delta_x, delta_y, policy)?,
            Ok
        );
        let source = if self.data.source.is_some() {
            match self
                .retained_support()
                .translated(delta_x, delta_y, policy)?
            {
                Classification::Decided(source) => Some(source),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        } else {
            None
        };
        Ok(crate::policy::decided_after_work(Self {
            data: storage::share(BezierAlgebraicChordData2 {
                start,
                end,
                parameter_axis: self.data.parameter_axis,
                certified_axis_aligned: self.data.certified_axis_aligned,
                certified_tangent: self.data.certified_tangent.clone(),
                certified_circle_transverse_endpoints: 0,
                parallel_tangent_contacts: None,
                source,
                reversed: self.data.reversed,
                policy: policy.retained_object_policy(),
            })?,
        }))
    }

    /// Translate a validated endpoint without rounding its selected coordinates.
    /// Keep algebraic numerators over the original denominator, transport joint
    /// and procedural sources, or retain a similarity for a deferred evaluation.
    /// A refused coordinate pair, coefficient row or unresolved selection
    /// stops transport. Circle contacts also require a fresh affine owner.
    /// Deferred points keep their own construction policies.
    pub(crate) fn translated_endpoint(
        endpoint: &CurvePoint2,
        delta_x: &Real,
        delta_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurvePoint2>> {
        crate::policy::classify_result_with_work(|| {
            decided!(endpoint.validate_image(policy)?, Ok);
            match endpoint {
                CurvePoint2(
                    CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                ) => {
                    let transform = Similarity2::try_from_real_affine(
                        Real::one(),
                        Real::zero(),
                        Real::zero(),
                        Real::one(),
                        delta_x.clone(),
                        delta_y.clone(),
                    )?;
                    Ok(Classification::Decided(CurvePoint2::from(
                        BezierSimilarityPoint2::new(endpoint.clone(), transform, policy)?,
                    )))
                }
                CurvePoint2(CurvePointData2::Exact(point)) => {
                    Ok(Classification::Decided(CurvePoint2::from(Point2::try_new(
                        point.x() + delta_x.clone(),
                        point.y() + delta_y.clone(),
                    )?)))
                }
                CurvePoint2(CurvePointData2::Algebraic(point)) => {
                    let parameter = decided!(algebraic_chord_image_parameter(point, policy)?, Ok);
                    let [x, y, denominator] =
                        decided!(algebraic_chord_owned_coordinate_polynomials(point)?, Ok);
                    let translated = RationalBezierAlgebraicPointImage2::from_retained_expression(
                        parameter.clone(),
                        parameter_representation(&parameter, policy)?,
                        decided!(add_scaled(&x, &denominator, delta_x), Ok),
                        decided!(add_scaled(&y, &denominator, delta_y), Ok),
                        denominator,
                        "retained an exact translated algebraic chord endpoint",
                    )?;
                    Ok(Classification::Decided(CurvePoint2::from(translated)))
                }
                CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => Ok(point
                    .translated(delta_x, delta_y, policy)?
                    .map(CurvePoint2::from)),
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) => Ok(
                    Classification::Decided(CurvePoint2::from(point.translated(delta_x, delta_y)?)),
                ),
                CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => Ok(
                    Classification::Decided(CurvePoint2::from(point.translated(delta_x, delta_y)?)),
                ),
                CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) => {
                    Ok(Classification::Decided(CurvePoint2::from(
                        point.translated(delta_x, delta_y, policy)?,
                    )))
                }
                CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
                    Ok(Classification::Decided(CurvePoint2::from(
                        point.translated(delta_x, delta_y, policy)?,
                    )))
                }
                CurvePoint2(CurvePointData2::Similarity(point)) => Ok(Classification::Decided(
                    CurvePoint2::from(point.translated(delta_x, delta_y, policy)?),
                )),
            }
        })
    }

    /// Map a validated point to origin + scale × (point − origin).
    /// Direct and single-root polynomial coordinates admit zero scale.
    /// Deferred constructions use a similarity, which rejects a singular map.
    /// A refused coordinate pair or coefficient row stops the entire map.
    pub(crate) fn scaled_about_point_endpoint(
        endpoint: &CurvePoint2,
        origin: &Point2,
        scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurvePoint2>> {
        crate::policy::classify_result_with_work(|| {
            decided!(endpoint.validate_image(policy)?, Ok);
            match endpoint {
                CurvePoint2(CurvePointData2::Exact(point)) => {
                    let radial = point.delta_from(origin);
                    Ok(Classification::Decided(CurvePoint2::from(Point2::try_new(
                        origin.x() + &radial.0 * scale,
                        origin.y() + &radial.1 * scale,
                    )?)))
                }
                CurvePoint2(CurvePointData2::Algebraic(point)) => {
                    let parameter = decided!(algebraic_chord_image_parameter(point, policy)?, Ok);
                    let [x, y, denominator] =
                        decided!(algebraic_chord_owned_coordinate_polynomials(point)?, Ok);
                    let complement = Real::one() - scale;
                    let scale_coordinate = |coordinate: &[Real], origin: &Real| {
                        let scaled = decided!(map_coefficients(coordinate, |v| v * scale));
                        add_scaled(&scaled, &denominator, &(origin * &complement))
                    };
                    Ok(Classification::Decided(CurvePoint2::from(
                        RationalBezierAlgebraicPointImage2::from_retained_expression(
                            parameter.clone(),
                            parameter_representation(&parameter, policy)?,
                            decided!(scale_coordinate(&x, origin.x()), Ok),
                            decided!(scale_coordinate(&y, origin.y()), Ok),
                            denominator,
                            "retained an exact radial image of an algebraic endpoint",
                        )?,
                    )))
                }
                endpoint @ (CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                | CurvePoint2(CurvePointData2::AnalyticParallel(_))
                | CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                )) => {
                    let complement = Real::one() - scale;
                    let transform = Similarity2::try_from_real_affine(
                        scale.clone(),
                        Real::zero(),
                        Real::zero(),
                        scale.clone(),
                        origin.x() * &complement,
                        origin.y() * complement,
                    )?;
                    Ok(Classification::Decided(CurvePoint2::from(
                        BezierSimilarityPoint2::new(endpoint.clone(), transform, policy)?,
                    )))
                }
            }
        })
    }

    /// Apply the affine map to the endpoint's defining data. A projected Bézier
    /// point can keep separate roots for a diagonal map, or keep both rational
    /// numerators over the same selected parameter and denominator. A chord-pair
    /// point transports its joint construction. Other retained families here need
    /// a similarity, with a cache also required for a chord-parallel point.
    /// An exhausted projection returns the resource failure before rebuilding the map.
    pub(in crate::bezier_offset) fn affine_transformed_endpoint<'a>(
        endpoint: &CurvePoint2,
        m00: &Real,
        m01: &Real,
        m10: &Real,
        m11: &Real,
        tx: &Real,
        ty: &Real,
        similarity: Option<&'a Similarity2>,
        similarity_cache: Option<&mut BezierAlgebraicCuspSemicircleSimilarityCache2<'a>>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurvePoint2>> {
        crate::policy::classify_result_with_work(|| {
            decided!(endpoint.validate_image(policy)?, Ok);
            match endpoint {
                CurvePoint2(CurvePointData2::Exact(point)) => Ok(Classification::Decided(
                    CurvePoint2::from(point.affine_image([m00, m01, m10, m11, tx, ty])?),
                )),
                CurvePoint2(CurvePointData2::Algebraic(point)) => {
                    // Try separate projections before rebuilding the joint rational map.
                    let structurally_zero =
                        |value: &Real| value.zero_status() == hyperreal::ZeroKnowledge::Zero;
                    if structurally_zero(m01)
                        && structurally_zero(m10)
                        && let Some(image) = decided!(point.axis_affine_image(m00, tx, m11, ty), Ok)
                    {
                        return Ok(Classification::Decided(CurvePoint2::from(image)));
                    }
                    if hypersolve::work_budget::exhaustion().is_some() {
                        return Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted,
                        ));
                    }
                    let parameter = decided!(algebraic_chord_image_parameter(point, policy)?, Ok);
                    let [x, y, denominator] =
                        decided!(algebraic_chord_owned_coordinate_polynomials(point)?, Ok);
                    let coordinate = |first: &Real, second: &Real, offset: &Real| {
                        let scaled = decided!(map_coefficients(&x, |v| v * first));
                        let linear = decided!(add_scaled(&scaled, &y, second));
                        add_scaled(&linear, &denominator, offset)
                    };
                    Ok(Classification::Decided(CurvePoint2::from(
                        RationalBezierAlgebraicPointImage2::from_retained_expression(
                            parameter.clone(),
                            parameter_representation(&parameter, policy)?,
                            decided!(coordinate(m00, m01, tx), Ok),
                            decided!(coordinate(m10, m11, ty), Ok),
                            denominator,
                            "retained an exact affine-transformed algebraic chord endpoint",
                        )?,
                    )))
                }
                CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => Ok(point
                    .transform_affine(
                        m00,
                        m01,
                        m10,
                        m11,
                        tx,
                        ty,
                        similarity,
                        similarity_cache,
                        policy,
                    )?
                    .map(CurvePoint2::from)),
                CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) => {
                    let (Some(similarity), Some(similarity_cache)) = (similarity, similarity_cache)
                    else {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    };
                    Ok(point
                        .transform_similarity_cached(similarity, policy, similarity_cache)?
                        .map(CurvePoint2::from))
                }
                endpoint @ (CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                | CurvePoint2(CurvePointData2::AnalyticParallel(_))
                | CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                )) => {
                    let Some(similarity) = similarity else {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    };
                    Ok(Classification::Decided(CurvePoint2::from(
                        BezierSimilarityPoint2::new(endpoint.clone(), similarity.clone(), policy)?,
                    )))
                }
            }
        })
    }
}
