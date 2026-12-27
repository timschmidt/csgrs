//! Two views of a selected circle center. Retained points keep the construction
//! for later predicates. Scalar witnesses let simpler incidence systems run
//! when both coordinates are available as exact `Real` values.

use super::*;
use crate::policy::{classify_result_with_work, optional_predicate, optional_specialization};

impl BezierAlgebraicCuspSemicircle2 {
    /// Recover the center with its defining field or source parameter.
    /// Reusing an existing point still consumes the frame's qualification.
    pub(crate) fn center_point_evidence(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurvePoint2>> {
        classify_result_with_work(|| {
            decided!(self.consume_frame_policy(policy)?, Ok);
            self.admitted_center(policy)
        })
    }

    /// Preserve the shared parameter of a rational, radial or parallel
    /// construction. Chord frames already own their center. The caller
    /// checks the frame's policy and the surrounding work scope.
    fn admitted_center(&self, policy: &CurveContext) -> CurveResult<Classification<CurvePoint2>> {
        use BezierSelectedCircleFrame2::*;
        Ok(Classification::Decided(match &self.data.frame {
            Rational(_) => CurvePoint2::from(self.center_point_image(policy)?),
            SelectedRadial(frame) => {
                CurvePoint2::from(BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
                    frame.center_parameter.clone(),
                    frame.center_parameter.retained_point_evidence().cloned(),
                    Real::one(),
                ))
            }
            ChordNormal(frame) => frame.center.clone(),
            ParallelNormal(frame) => {
                if let Some(query) = frame.center_parameter.as_polynomial_query()
                    && frame.center_support.distance().definitely_zero()
                {
                    // The rational source can evaluate directly in the joint
                    // field, even when the query has no scalar projection.
                    return crate::ExactCurveError::classify_result(query.rational_point(
                        &frame.center_support.source().to_rational_bezier()?,
                        policy,
                    ));
                }
                CurvePoint2::from(decided!(
                    frame.displaced_point(None, Real::zero(), policy)?,
                    Ok
                ))
            }
        }))
    }

    /// Return exact scalar coordinates when recoverable, including nonrational
    /// values. A decided `None` permits continued work in the selected field.
    /// Work or storage refusal and incompatible policies cannot authorize a
    /// fallback. This view leaves the original frame and selectors intact.
    pub(crate) fn exact_center(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Point2>>> {
        classify_result_with_work(|| {
            decided!(self.consume_frame_policy(policy)?, Ok);
            if let Some(frame) = self.data.frame.parallel_normal() {
                let projection =
                    decided!(optional_specialization(frame.query_projection(policy)?), Ok);
                let parameter = projection.as_ref().unwrap_or(&frame.center_parameter);
                return match parameter.as_bezier_parameter() {
                    Some(BezierParameter2::Exact(parameter)) => {
                        Ok(optional_predicate(policy.strict_predicate_pass(|| {
                            frame.center_support.point_at_with_policy(parameter, policy)
                        })?))
                    }
                    Some(BezierParameter2::Algebraic(parameter)) => {
                        let Some(curve) = decided!(
                            optional_specialization(policy.strict_predicate_pass(|| {
                                frame
                                    .center_support
                                    .exact_rational_parallel_component(policy)
                            })?),
                            Ok
                        ) else {
                            return Ok(Classification::Decided(None));
                        };
                        RationalBezierAlgebraicPointImage2::from_parametric_source(
                            curve,
                            parameter.clone(),
                            policy,
                        )?
                        .scalar_point_witness(&CurveContext::STRICT)
                    }
                    None => Ok(Classification::Decided(None)),
                };
            }
            if let Some(frame) = self.data.frame.selected_radial()
                && let BezierAlgebraicCuspSemicircleMappedParameterData2::Pair {
                    map,
                    contact,
                    first,
                } = frame.center_parameter.as_ref()
                && let Some([x, y]) = decided!(
                    optional_predicate(map.represented_selected_radial_derived_point(
                        contact,
                        *first,
                        &Real::one(),
                        &Real::zero(),
                        &Real::zero(),
                        &Real::zero(),
                        policy,
                    )?),
                    Ok
                )
                && let (Some(x), Some(y)) = (x.exact_point_witness(), y.exact_point_witness())
            {
                return Ok(Classification::Decided(Some(Point2::new(
                    x.clone(),
                    y.clone(),
                ))));
            }
            match decided!(self.admitted_center(policy)?, Ok) {
                CurvePoint2(CurvePointData2::Exact(center)) => {
                    Ok(Classification::Decided(Some(center)))
                }
                CurvePoint2(CurvePointData2::Algebraic(center)) => {
                    center.scalar_point_witness(&CurveContext::STRICT)
                }
                center => {
                    // The imported field may already have both witnesses.
                    // Do not reconstruct independent coordinate roots here.
                    let source = decided!(
                        optional_specialization(policy.bounded_exact_predicate_pass(|| {
                            recursive_projective_point_source(&center, policy)
                        })?),
                        Ok
                    );
                    use BezierRecursiveProjectivePointSource2::{Algebraic, Exact, Recursive};
                    match source {
                        Some(Recursive(point)) => Ok(Classification::Decided(
                            point.exact_point_with_retained_witnesses(),
                        )),
                        Some(Exact(point)) => Ok(Classification::Decided(Some(point))),
                        Some(Algebraic(point)) => point.scalar_point_witness(&CurveContext::STRICT),
                        None => Ok(Classification::Decided(None)),
                    }
                }
            }
        })
    }

    /// Certifies whether retained rational-circle metadata describes this
    /// complete supporting circle.  Coordinate comparisons stay in the cusp
    /// root's local field, so a structurally retained circle does not need to
    /// pass through the more expensive identically-zero resultant path.
    pub(in crate::bezier_offset) fn has_same_supporting_circle(
        &self,
        center: &Point2,
        radius_squared: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        classify_result_with_work(|| {
            let center_image = self.center_point_image(policy)?;
            let mut uncertainty = None;
            for (use_x, coordinate) in [(true, center.x()), (false, center.y())] {
                let order = center_image.coordinate_order_to_real(use_x, coordinate, policy)?;
                match order {
                    Classification::Decided(std::cmp::Ordering::Equal) => {}
                    Classification::Decided(
                        std::cmp::Ordering::Less | std::cmp::Ordering::Greater,
                    ) => {
                        return Ok(Classification::Decided(false));
                    }
                    Classification::Uncertain(reason) => {
                        if reason.is_resource_failure() {
                            return Ok(Classification::Uncertain(reason));
                        }
                        uncertainty.get_or_insert(reason);
                    }
                }
            }
            let radius_difference =
                self.radial_distance() * self.radial_distance() - radius_squared;
            let radius_sign = real_sign(&radius_difference, policy);
            match radius_sign {
                Some(RealSign::Zero) => {}
                Some(RealSign::Positive | RealSign::Negative) => {
                    return Ok(Classification::Decided(false));
                }
                None => {
                    uncertainty.get_or_insert(UncertaintyReason::RealSign);
                }
            }
            Ok(uncertainty.map_or(Classification::Decided(true), Classification::Uncertain))
        })
    }

    /// Certifies retained circular-conic metadata against an arbitrary-depth
    /// selected-radial frame. Try scalar coordinates before comparing the
    /// homogeneous numerators in the recursive field.
    /// This is a structural fast path only: a non-match or an unproved
    /// equality rejoins the complete recursive incidence projection.
    pub(in crate::bezier_offset) fn recursive_selected_radial_has_same_supporting_circle(
        &self,
        center: &Point2,
        radius_squared: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        classify_result_with_work(|| {
            if let Some(retained_center) = decided!(self.exact_center(policy)?, Ok) {
                for (actual, expected) in [
                    (retained_center.x(), center.x()),
                    (retained_center.y(), center.y()),
                ] {
                    match compare_reals(actual, expected, &CurveContext::STRICT) {
                        Some(std::cmp::Ordering::Equal) => {}
                        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater) => {
                            return Ok(Classification::Decided(false));
                        }
                        None => {
                            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                        }
                    }
                }
            } else {
                let frame = match self.recursive_circle_frame_authority(policy)? {
                    Classification::Decided(Some(frame)) => frame,
                    Classification::Decided(None) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                for (coordinate, expected) in
                    [(&frame.center.x, center.x()), (&frame.center.y, center.y())]
                {
                    let difference = coordinate
                        .subtract(&frame.center.denominator.scale(expected).ok_or_else(|| {
                            CurveError::Topology(
                                "a recursive supporting-circle center exceeded its field budget"
                                    .into(),
                            )
                        })?)
                        .ok_or_else(|| {
                            CurveError::Topology(
                                "a recursive supporting-circle center crossed retained fields"
                                    .into(),
                            )
                        })?;
                    if difference.is_structurally_zero() {
                        continue;
                    }
                    match policy.strict_predicate_pass(|| difference.sign(policy))? {
                        Classification::Decided(RealSign::Zero) => {}
                        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                            return Ok(Classification::Decided(false));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            }
            let retained_radius_squared = self.radial_distance() * self.radial_distance();
            Ok(
                match compare_reals(
                    &retained_radius_squared,
                    radius_squared,
                    &CurveContext::STRICT,
                ) {
                    Some(std::cmp::Ordering::Equal) => Classification::Decided(true),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater) => {
                        Classification::Decided(false)
                    }
                    None => Classification::Uncertain(UncertaintyReason::RealSign),
                },
            )
        })
    }
}

impl BezierSelectedParallelNormalFrameData2 {
    /// Reuse ordinary parameters directly. For a polynomial query, try a
    /// singleton certificate and then replay the guarded quotient in its
    /// original point field. A non-singleton enclosure alone says nothing
    /// about whether that source admits a simpler exact representation.
    fn query_projection(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        let Some(query) = self.center_parameter.as_polynomial_query() else {
            return Ok(Classification::Decided(None));
        };
        if let Some(parameter) = decided!(
            optional_predicate(query.promoted_bezier_parameter_complete(policy)?),
            Ok
        ) {
            return Ok(Classification::Decided(Some(parameter.into())));
        }
        let recipe = decided!(query.checked_query(), Ok);
        Ok(point_rational_form_parameter(
            &recipe.source,
            &recipe.numerator,
            &recipe.denominator,
            &policy.strict_counterpart(),
        )?
        .map(Some))
    }

    /// Evaluate a normal offset and a signed tangent displacement at the
    /// stored source selection. `None` uses the center's own signed offset.
    /// The analytic carrier accepts Bézier, fiber and projective parameters.
    /// A polynomial query can supply a certified projection for evaluation
    /// while the frame retains the full query for replay. A wider enclosure
    /// cannot substitute for an exact parameter.
    pub(super) fn displaced_point(
        &self,
        normal_distance: Option<Real>,
        tangent_distance: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAnalyticParallelPoint2>> {
        classify_result_with_work(|| {
            decided!(policy.consume_retained_policy(self.policy), Ok);
            let projection = decided!(self.query_projection(policy)?, Ok);
            let parameter = projection.as_ref().unwrap_or(&self.center_parameter);
            let parallel = match normal_distance {
                None => self.center_support.clone(),
                Some(distance) => self.center_support.with_distance(distance),
            };
            Ok(
                match BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                    parallel,
                    parameter,
                    tangent_distance,
                    policy,
                ) {
                    Some(point) => Classification::Decided(point),
                    None => Classification::Uncertain(UncertaintyReason::Unsupported),
                },
            )
        })
    }
}
