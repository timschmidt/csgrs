//! Two exact views of a selected circle. Scalar witnesses support independent
//! coordinate queries. The recursive view keeps the center and radial anchor
//! correlated in one projective field. Both views retain the source selection
//! and distinguish a missing specialization from denied work.

use super::*;
use crate::policy::{classify_result_with_work, optional_predicate, optional_specialization};
use crate::storage::{copy, proof_slots, singleton};

/// Combine both evaluated radial components in axis order. A work refusal
/// takes precedence over storage failure, and either outranks an unsupported
/// representation or an unresolved predicate on the other axis.
fn represented_unit_radial(
    [x, y]: [Classification<AlgebraicRootRepresentation>; 2],
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    x.zip(y).map(|(x, y)| [x, y])
}

impl BezierAlgebraicCuspSemicircle2 {
    /// Materializes an arbitrary retained chord-normal frame without adjoining
    /// its endpoint and center fields eagerly to the circle carrier.
    ///
    /// The positive speed root is selected under STRICT.  Both unit-normal
    /// components divide by that same represented root, preserving the
    /// authored left-normal sheet independently of the enclosing operation's
    /// terminal equality policy.
    fn represented_chord_normal_frame(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRepresentedSelectedRadialCircleFrame2>> {
        let Some(frame) = self.data.frame.chord_normal() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a represented chord-normal frame crossed predicate policies".into(),
            ));
        }
        let center = match represented_point_evidence_coordinates(&frame.center, policy)? {
            Classification::Decided(center) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-normal-frame",
                    "center-represented",
                );
                center
            }
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-normal-frame",
                    match reason {
                        UncertaintyReason::StorageUnavailable => "center-storage-unavailable",
                        UncertaintyReason::BudgetExhausted => "center-budget-exhausted",
                        UncertaintyReason::Unsupported => "center-unsupported",
                        UncertaintyReason::Predicate => "center-predicate",
                        UncertaintyReason::Ordering => "center-ordering",
                        UncertaintyReason::RealSign => "center-real-sign",
                        UncertaintyReason::Boundary => "center-boundary",
                    },
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
        let unit_radial = match represented_chord_unit_direction(
            &frame.anchor,
            BezierAlgebraicChordUnitDisplacement2::LeftNormal,
            policy,
        )? {
            Classification::Decided(unit_radial) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-normal-frame",
                    "normal-represented",
                );
                unit_radial
            }
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-normal-frame",
                    match reason {
                        UncertaintyReason::StorageUnavailable => "normal-storage-unavailable",
                        UncertaintyReason::BudgetExhausted => "normal-budget-exhausted",
                        UncertaintyReason::Unsupported => "normal-unsupported",
                        UncertaintyReason::Predicate => "normal-predicate",
                        UncertaintyReason::Ordering => "normal-ordering",
                        UncertaintyReason::RealSign => "normal-real-sign",
                        UncertaintyReason::Boundary => "normal-boundary",
                    },
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
        let compact = |coordinate| {
            hypersolve::compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
        };
        Ok(Classification::Decided(
            BezierRepresentedSelectedRadialCircleFrame2 {
                center: center.map(compact),
                unit_radial: unit_radial.map(compact),
                signed_radius: self.radial_distance().clone(),
            },
        ))
    }

    /// Use a retained pair contact to represent the center and radial.
    /// A similarity transforms the unscaled vector before normalization.
    /// Only an unsupported pair source falls back to the recursive chart.
    pub(in crate::bezier_offset) fn represented_selected_radial_frame(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRepresentedSelectedRadialCircleFrame2>> {
        let BezierSelectedRadialCircleFrameSource2 {
            frame,
            pair_map,
            pair_contact,
            support_first,
            similarity,
        } = match self.selected_radial_frame_source(policy)? {
            Classification::Decided(source) => source,
            Classification::Uncertain(UncertaintyReason::Unsupported) => {
                return self.represented_recursive_selected_radial_frame(policy);
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let mut center = decided!(
            pair_map.represented_selected_radial_contact_point(pair_contact, policy)?,
            Ok
        );
        // Keep the unscaled retained radial through a similarity. Scaling its
        // coordinates first would form two scaled projective eliminants and
        // then a second tensor image, discarding the cheap shared-frame form.
        // Normalize in the final transformed image instead.
        let unit_radial_scale = if similarity.is_some() {
            Real::one()
        } else {
            (Real::one() / &frame.normal_denominator)?
        };
        let mut unit_radial = decided!(
            pair_map.represented_selected_radial_vector(
                pair_contact,
                support_first,
                &unit_radial_scale,
                &Real::zero(),
                policy,
            )?,
            Ok
        );
        let signed_radius = self.radial_distance().clone();
        center = center.map(|coordinate| {
            hypersolve::compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
        });
        unit_radial = unit_radial.map(|coordinate| {
            hypersolve::compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
        });
        let Some(similarity) = similarity else {
            return Ok(Classification::Decided(
                BezierRepresentedSelectedRadialCircleFrame2 {
                    center,
                    unit_radial,
                    signed_radius,
                },
            ));
        };
        let center = decided!(represented_similarity_point(&center, &similarity), Ok);
        let inverse_normal_denominator = (Real::one() / &frame.normal_denominator)?;
        let unit_radial = decided!(
            represented_similarity_vector(&unit_radial, &similarity, &inverse_normal_denominator,),
            Ok
        );
        Ok(Classification::Decided(
            BezierRepresentedSelectedRadialCircleFrame2 {
                center,
                unit_radial,
                signed_radius,
            },
        ))
    }

    /// Materializes a selected-radial frame whose center parameter is not a
    /// direct circle-pair root.
    ///
    /// The mapped parameter already certifies one point `P` on its support
    /// circle.  If `C` is that support's represented center, the authored
    /// frame is exactly `(P-C)/normal_denominator`.  Keeping the contact and
    /// support coordinates as independently selected algebraic numbers until
    /// this cold affine composition avoids imposing a primitive-element
    /// requirement on every recursively authored circle.
    fn represented_recursive_selected_radial_frame(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRepresentedSelectedRadialCircleFrame2>> {
        let frame = self.data.frame.selected_radial().ok_or_else(|| {
            CurveError::Topology(
                "a non-radial selected circle entered recursive frame representation".into(),
            )
        })?;
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a recursive selected-radial frame crossed predicate policies".into(),
            ));
        }
        let support = frame.center_parameter.semicircle_carrier();
        let center_parameter =
            BezierAlgebraicCuspSemicircleParameter2::Mapped(frame.center_parameter.clone());
        let center = match center_parameter.coincident_point_evidence(support, policy)? {
            Classification::Decided(Some(center)) => center,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let center = decided!(represented_point_evidence_coordinates(&center, policy)?, Ok);
        let support_center = match support.represented_circle_frame(policy)? {
            Classification::Decided(frame) => frame.center,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let inverse_normal_denominator = (Real::one() / &frame.normal_denominator)?;
        let unit_radial = [
            represented_affine_coordinate(
                &[
                    (&center[0], &inverse_normal_denominator),
                    (&support_center[0], &(-inverse_normal_denominator.clone())),
                ],
                &Real::zero(),
            ),
            represented_affine_coordinate(
                &[
                    (&center[1], &inverse_normal_denominator),
                    (&support_center[1], &(-inverse_normal_denominator.clone())),
                ],
                &Real::zero(),
            ),
        ];
        let unit_radial = decided!(represented_unit_radial(unit_radial), Ok);
        let compact = |coordinate| {
            hypersolve::compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
        };
        Ok(Classification::Decided(
            BezierRepresentedSelectedRadialCircleFrame2 {
                center: center.map(compact),
                unit_radial: unit_radial.map(compact),
                signed_radius: self.radial_distance().clone(),
            },
        ))
    }

    /// Materialize the center, unit radial at parameter zero and signed
    /// radius. Try the native radial or chord map, then constant or compact
    /// rational data. Other admissible frames use the start minus the center
    /// divided by the signed radius. Preserve unresolved coordinate proofs.
    pub(in crate::bezier_offset) fn represented_circle_frame(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRepresentedSelectedRadialCircleFrame2>> {
        classify_result_with_work(|| {
            decided!(self.consume_frame_policy(policy)?, Ok);
            if self.uses_selected_radial_frame() {
                return self.represented_selected_radial_frame(policy);
            }
            if self.uses_selected_chord_normal_frame() {
                return self.represented_chord_normal_frame(policy);
            }
            if let Some(frame) = self.data.frame.rational() {
                let (center_x, center_y) = self
                    .data
                    .frame
                    .point_numerators_at_parallel_distance(&self.center_parallel_distance())?;
                if let ([center_x], [center_y], [unit_x], [unit_y], [denominator]) = (
                    center_x.as_slice(),
                    center_y.as_slice(),
                    frame.data.normal_x_numerator.as_slice(),
                    frame.data.normal_y_numerator.as_slice(),
                    frame.data.denominator.as_slice(),
                ) {
                    let center_x = (center_x / denominator)?;
                    let center_y = (center_y / denominator)?;
                    let unit_x = (unit_x / denominator)?;
                    let unit_y = (unit_y / denominator)?;
                    return Ok(Classification::Decided(
                        BezierRepresentedSelectedRadialCircleFrame2 {
                            center: [
                                AlgebraicRootRepresentation::from_exact_value(&center_x)?,
                                AlgebraicRootRepresentation::from_exact_value(&center_y)?,
                            ],
                            unit_radial: [
                                AlgebraicRootRepresentation::from_exact_value(&unit_x)?,
                                AlgebraicRootRepresentation::from_exact_value(&unit_y)?,
                            ],
                            signed_radius: self.radial_distance().clone(),
                        },
                    ));
                }
                let representation = parameter_representation(self.cusp_parameter(), policy)?;
                if let Some(parameter) =
                    hypersolve::compact_algebraic_root_low_degree_witness(&representation)
                        .and_then(|root| root.exact_point_witness().cloned())
                {
                    let denominator = Real::eval_poly(&frame.data.denominator, &parameter);
                    match real_sign(&denominator, &CurveContext::STRICT) {
                        Some(RealSign::Positive | RealSign::Negative) => {}
                        Some(RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "a compact selected-circle frame had zero homogeneous weight"
                                    .into(),
                            ));
                        }
                        None => {
                            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                        }
                    }
                    let represented = |coefficients: &[Real]| {
                        Real::eval_poly(coefficients, &parameter) / &denominator
                    };
                    let center_x = represented(&center_x)?;
                    let center_y = represented(&center_y)?;
                    let unit_x = represented(&frame.data.normal_x_numerator)?;
                    let unit_y = represented(&frame.data.normal_y_numerator)?;
                    match real_sign(
                        &(Real::dot2_refs([&unit_x, &unit_y], [&unit_x, &unit_y]) - Real::one()),
                        &CurveContext::STRICT,
                    ) {
                        Some(RealSign::Zero) => {}
                        Some(RealSign::Positive | RealSign::Negative) => {
                            return Err(CurveError::Topology(
                                "a compact selected-circle frame lost its unit radial".into(),
                            ));
                        }
                        None => {
                            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                        }
                    }
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "selected-circle-represented-frame",
                        "compact-low-degree-cusp",
                    );
                    return Ok(Classification::Decided(
                        BezierRepresentedSelectedRadialCircleFrame2 {
                            center: [
                                AlgebraicRootRepresentation::from_exact_value(&center_x)?,
                                AlgebraicRootRepresentation::from_exact_value(&center_y)?,
                            ],
                            unit_radial: [
                                AlgebraicRootRepresentation::from_exact_value(&unit_x)?,
                                AlgebraicRootRepresentation::from_exact_value(&unit_y)?,
                            ],
                            signed_radius: self.radial_distance().clone(),
                        },
                    ));
                }
            }
            let center = decided!(self.center_point_evidence(policy)?, Ok);
            let start = decided!(self.point_evidence_at(&Real::zero(), policy)?, Ok);
            let center = decided!(represented_point_evidence_coordinates(&center, policy)?, Ok);
            let start = decided!(represented_point_evidence_coordinates(&start, policy)?, Ok);
            let compact = |coordinate| {
                hypersolve::compact_algebraic_root_low_degree_witness(&coordinate)
                    .unwrap_or(coordinate)
            };
            let center = center.map(compact);
            let start = start.map(compact);
            let radial = [
                decided!(
                    represented_affine_coordinate(
                        &[(&start[0], &Real::one()), (&center[0], &Real::from(-1_i8))],
                        &Real::zero(),
                    ),
                    Ok
                ),
                decided!(
                    represented_affine_coordinate(
                        &[(&start[1], &Real::one()), (&center[1], &Real::from(-1_i8))],
                        &Real::zero(),
                    ),
                    Ok
                ),
            ];
            let inverse_radius = (Real::one() / self.radial_distance())?;
            let unit_radial = radial.map(|radial| {
                represented_affine_coordinate(&[(&radial, &inverse_radius)], &Real::zero())
            });
            let unit_radial = decided!(represented_unit_radial(unit_radial), Ok);
            Ok(Classification::Decided(
                BezierRepresentedSelectedRadialCircleFrame2 {
                    center,
                    unit_radial,
                    signed_radius: self.radial_distance().clone(),
                },
            ))
        })
    }

    /// Reports whether the rational selected-circle frame has a compact
    /// represented form without eliminating a procedural point expression.
    ///
    /// The general circle/parallel system already owns exact incidence in the
    /// frame's selected parameter field.  Representation is only a fast path;
    /// attempting it for an analytic-parallel center can instead construct a
    /// high-degree tensor norm before falling back to that smaller authority.
    pub(in crate::bezier_offset) fn rational_circle_frame_is_compactly_representable(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<bool> {
        let Some(frame) = self.data.frame.rational() else {
            return Ok(false);
        };
        let (center_x, center_y) = self
            .data
            .frame
            .point_numerators_at_parallel_distance(&self.center_parallel_distance())?;
        if center_x.len() == 1
            && center_y.len() == 1
            && frame.data.normal_x_numerator.len() == 1
            && frame.data.normal_y_numerator.len() == 1
            && frame.data.denominator.len() == 1
        {
            return Ok(true);
        }
        let representation = parameter_representation(self.cusp_parameter(), policy)?;
        Ok(
            hypersolve::compact_algebraic_root_low_degree_witness(&representation)
                .and_then(|root| root.exact_point_witness().cloned())
                .is_some(),
        )
    }

    /// Supply scalar center and radial witnesses for rational component
    /// partitioning. `None` permits recursive replay when a witness is missing.
    /// Work and storage refusals must stop either route.
    pub(in crate::bezier_offset) fn exact_point_component_frame(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRepresentedSelectedRadialCircleFrame2>>> {
        classify_result_with_work(|| {
            decided!(self.consume_frame_policy(policy)?, Ok);
            let Some(center) = decided!(self.exact_center(policy)?, Ok) else {
                return Ok(Classification::Decided(None));
            };
            let Some(frame) = decided!(
                optional_predicate(self.represented_circle_frame(policy)?),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let [Some(unit_x), Some(unit_y)] = frame
                .unit_radial
                .each_ref()
                .map(AlgebraicRootRepresentation::exact_point_witness)
            else {
                return Ok(Classification::Decided(None));
            };
            Ok(Classification::Decided(Some(
                BezierRepresentedSelectedRadialCircleFrame2 {
                    center: [
                        AlgebraicRootRepresentation::from_exact_value(center.x())?,
                        AlgebraicRootRepresentation::from_exact_value(center.y())?,
                    ],
                    unit_radial: [
                        AlgebraicRootRepresentation::from_exact_value(unit_x)?,
                        AlgebraicRootRepresentation::from_exact_value(unit_y)?,
                    ],
                    signed_radius: frame.signed_radius,
                },
            )))
        })
    }

    /// Admit the construction receipt even when a constant or already
    /// selected frame needs no new predicates. A strict pass inside a
    /// compatible provisional context can still decline a qualified frame.
    pub(super) fn consume_frame_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let Some(retained) = self.data.frame.evidence_policy() else {
            return Ok(Classification::Decided(()));
        };
        policy.validate_retained_policy(retained)?;
        Ok(policy.consume_retained_policy(retained))
    }

    /// Recover a common projective field for the center and a second point
    /// fixing its radial. For selected radial input try the pair, then the
    /// retained parameter and finally its point evidence. Only `None` permits
    /// another representation. An uncertain sign or refused work stops replay.
    pub(in crate::bezier_offset) fn recursive_circle_frame_authority(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        classify_result_with_work(|| {
            decided!(self.consume_frame_policy(policy)?, Ok);
            match &self.data.frame {
                BezierSelectedCircleFrame2::Rational(_) => {
                    return self.recursive_rational_circle_frame_authority(policy);
                }
                BezierSelectedCircleFrame2::ParallelNormal(_) => {
                    return self.recursive_parallel_normal_frame_authority(policy);
                }
                BezierSelectedCircleFrame2::ChordNormal(_) => {
                    return self.recursive_chord_normal_frame_authority(policy);
                }
                BezierSelectedCircleFrame2::SelectedRadial(_) => {}
            }
            match self.recursive_selected_pair_frame_authority(policy)? {
                Classification::Decided(Some(authority)) => {
                    Ok(Classification::Decided(Some(authority)))
                }
                Classification::Decided(None) => {
                    match self.recursive_selected_radial_frame_authority(policy)? {
                        Classification::Decided(Some(authority)) => {
                            Ok(Classification::Decided(Some(authority)))
                        }
                        Classification::Decided(None) => {
                            self.recursive_selected_radial_evidence_frame_authority(policy)
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    }
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            }
        })
    }

    /// Imports the original parameter and positive source-speed radical,
    /// keeping the center and unit normal in one field. Reconstructing their
    /// Cartesian coordinates separately loses this correlation and can turn
    /// a tangent contact into a large independent-root elimination.
    /// An empty derivative row represents the zero component of a
    /// horizontal or vertical tangent. A refused tensor or base radical
    /// row blocks the import with a storage failure.
    fn recursive_parallel_normal_frame_authority(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        let Some(frame) = self.data.frame.parallel_normal() else {
            return Ok(Classification::Decided(None));
        };
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a recursive parallel-normal circle frame crossed predicate policies".into(),
            ));
        }
        if let Classification::Uncertain(reason) = frame
            .center_support
            .certify_source_frame_at(&frame.center_parameter, &CurveContext::STRICT)?
        {
            return Ok(Classification::Uncertain(reason));
        }
        let center_parameter = decided!(
            promote_curve_region_bezier_parameter(&frame.center_parameter, policy)?,
            Ok
        );
        let source = frame.center_support.source_power_basis()?;
        let differential = frame.center_support.differential()?;
        let dense =
            |coefficients: &[Real]| DenseTensorPolynomial::from_axis_polynomial(1, 0, coefficients);
        let root = bezier_parameter_root_representation(&center_parameter)?;
        let roots = decided!(singleton(root), Ok);
        // Certification above proves positive speed, so the speed row
        // is nonempty and its axis is valid.
        let Some(speed) = dense(&parallel_speed_squared_polynomial(differential)?) else {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        };
        let Some(field) = decided!(
            RecursiveQuadraticField::base(roots, speed, decided!(recursive_unit_tensor(1), Ok)),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let RecursiveQuadraticField::Base(base) = &field else {
            unreachable!("a parallel-normal frame begins in its source field")
        };
        let speed = decided!(recursive_quadratic_base_generator(base, true), Ok);
        let Some((center, support_center)) = decided!(
            optional_recursive_image((|| {
                let value = |coefficients: &[Real]| {
                    if coefficients.is_empty() {
                        return field.constant(Real::zero());
                    }
                    recursive_quadratic_rational_value(
                        base,
                        dense(coefficients).ok_or(UncertaintyReason::StorageUnavailable)?,
                    )
                };
                let weight = value(source.weight.unwrap_or(&[Real::one()]))?;
                let denominator = weight.multiply(&speed)?;
                let normal_x = value(&differential.tangent_y)?
                    .multiply(&weight)?
                    .scale(&Real::from(-1_i8))?;
                let normal_y = value(&differential.tangent_x)?.multiply(&weight)?;
                let distance = frame.center_support.distance();
                // P=(X/W,Y/W), N=(-Ty,Tx)/sqrt(S), C=P+dN. Over the
                // common denominator W*sqrt(S), C-N supplies the unit radial
                // anchor even when d is zero or negative.
                let center_x = value(source.x_numerator)?
                    .multiply(&speed)?
                    .add(&normal_x.scale(distance)?)?;
                let center_y = value(source.y_numerator)?
                    .multiply(&speed)?
                    .add(&normal_y.scale(distance)?)?;
                let support_center = BezierRecursiveQuadraticProjectivePoint2 {
                    x: center_x.subtract(&normal_x)?,
                    y: center_y.subtract(&normal_y)?,
                    denominator: denominator.clone(),
                };
                let center = BezierRecursiveQuadraticProjectivePoint2 {
                    x: center_x,
                    y: center_y,
                    denominator,
                };
                Ok((center, support_center))
            })()),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let center = decided!(positive_recursive_projective_point(center)?, Ok);
        let support_center = decided!(positive_recursive_projective_point(support_center)?, Ok);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-circle-frame-authority",
            "parallel-normal-import",
        );
        Ok(Classification::Decided(Some(BezierRecursiveCircleFrame2 {
            field,
            center,
            support_center,
            normal_denominator: Real::one(),
        })))
    }

    /// Reuses the chord's normalized displacement authority for C-N. The
    /// center and direction keep their selected fields and positive speed;
    /// no Cartesian projection or second normalization kernel is needed.
    fn recursive_chord_normal_frame_authority(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        let Some(frame) = self.data.frame.chord_normal() else {
            return Ok(Classification::Decided(None));
        };
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a recursive chord-normal circle frame crossed predicate policies".into(),
            ));
        }
        let support_center = frame.anchor.normal_displaced_point_evidence(
            frame.center.clone(),
            -Real::one(),
            policy,
        )?;
        let result = BezierRecursiveCircleFrame2::from_point_evidence(
            &frame.center,
            &support_center,
            Real::one(),
            policy,
        )?;
        #[cfg(feature = "dispatch-trace")]
        if matches!(&result, Classification::Decided(Some(_))) {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-frame-authority",
                "chord-normal-import",
            );
        }
        Ok(result)
    }

    /// Recovers a selected-radial frame from its retained center and parent
    /// center point evidences.  This is the similarity-covariant fallback for
    /// a transformed recursive center whose original chord-map specialization
    /// no longer appears directly at the outer parameter node.
    fn recursive_selected_radial_evidence_frame_authority(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        let Some(frame) = self.data.frame.selected_radial() else {
            return Ok(Classification::Decided(None));
        };
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a recursive selected-radial evidence frame crossed predicate policies".into(),
            ));
        }
        let support = frame.center_parameter.semicircle_carrier();
        let center_parameter =
            BezierAlgebraicCuspSemicircleParameter2::Mapped(frame.center_parameter.clone());
        let center = match center_parameter.coincident_point_evidence(support, policy)? {
            Classification::Decided(Some(center)) => center,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let support_center = decided!(support.center_point_evidence(policy)?, Ok);
        BezierRecursiveCircleFrame2::from_point_evidence(
            &center,
            &support_center,
            frame.normal_denominator.clone(),
            policy,
        )
    }

    /// Import the weight, center and normal numerators in that order through
    /// a common field embedding. Form the auxiliary point `C-N` before
    /// certifying both projective denominators positive. A missing embedding
    /// can decline, but an undecided denominator sign blocks the result.
    /// Refusing any coordinate row stops before the next field import.
    fn recursive_rational_circle_frame_authority_with_values(
        &self,
        field: RecursiveQuadraticField,
        mut value: impl FnMut(Vec<Real>) -> Result<RecursiveQuadraticValue, UncertaintyReason>,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        let Some(frame) = self.data.frame.rational() else {
            return Ok(Classification::Decided(None));
        };
        let center_distance = frame.center_parallel_distance();
        let (center_x, center_y) = frame.point_numerators_at_parallel_distance(&center_distance)?;
        let Some((denominator, center_x, center_y, normal_x, normal_y)) = decided!(
            optional_recursive_image((|| {
                Ok((
                    value(proof_slots(copy(&frame.data.denominator))?)?,
                    value(center_x)?,
                    value(center_y)?,
                    value(proof_slots(copy(&frame.data.normal_x_numerator))?)?,
                    value(proof_slots(copy(&frame.data.normal_y_numerator))?)?,
                ))
            })()),
            Ok
        ) else {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-frame-authority-blocker",
                "rational-value",
            );
            return Ok(Classification::Decided(None));
        };
        let Some(support_center) = decided!(
            optional_recursive_image(center_x.subtract(&normal_x).and_then(|x| {
                center_y
                    .subtract(&normal_y)
                    .map(|y| BezierRecursiveQuadraticProjectivePoint2 {
                        x,
                        y,
                        denominator: denominator.clone(),
                    })
            })),
            Ok
        ) else {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-frame-authority-blocker",
                "rational-support",
            );
            return Ok(Classification::Decided(None));
        };
        let center = BezierRecursiveQuadraticProjectivePoint2 {
            x: center_x,
            y: center_y,
            denominator,
        };
        let center = match positive_recursive_projective_point(center)? {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-circle-frame-authority-blocker",
                    "rational-center-sign",
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
        let support_center = match positive_recursive_projective_point(support_center)? {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-circle-frame-authority-blocker",
                    "rational-support-sign",
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-circle-frame-authority",
            "rational-import",
        );
        Ok(Classification::Decided(Some(BezierRecursiveCircleFrame2 {
            field,
            center,
            support_center,
            normal_denominator: Real::one(),
        })))
    }

    /// Imports a one-field rational selected-circle frame into the recursive
    /// projective authority used by a deeper companion. The rational frame
    /// already stores its center and unit normal over one selected parameter;
    /// `C-N` is therefore a compact synthetic support point with normal
    /// denominator one. This avoids adding a separate rational/recursive
    /// circle-pair engine; the represented pair remains the fast path whenever
    /// it decides.
    fn recursive_rational_circle_frame_authority(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        let Some(frame) = self.data.frame.rational() else {
            return Ok(Classification::Decided(None));
        };
        let source = parameter_representation(&frame.data.parameter, policy)?;
        let sources = decided!(singleton(source), Ok);
        let Some(field) = decided!(recursive_rational_base(sources), Ok) else {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-frame-authority-blocker",
                "rational-base",
            );
            return Ok(Classification::Decided(None));
        };
        let RecursiveQuadraticField::Base(base) = &field else {
            unreachable!("a rational recursive circle frame begins in its dense base")
        };
        let base = base.clone();
        self.recursive_rational_circle_frame_authority_with_values(field, move |coefficients| {
            let coefficients = if coefficients.is_empty() {
                proof_slots(singleton(Real::zero()))?
            } else {
                coefficients
            };
            let dimension = coefficients.len();
            recursive_quadratic_rational_value(
                &base,
                DenseTensorPolynomial::try_new(proof_slots(singleton(dimension))?, coefficients)
                    .ok_or(UncertaintyReason::StorageUnavailable)?,
            )
        })
    }

    /// Embeds a rational circle frame directly in an existing recursive
    /// field when its selected parameter is constant or affine-related to one
    /// of that field's source axes. This preserves the known correlation and
    /// avoids projecting five coordinates through a foreign-field resultant.
    /// Try axes in source order. A missing relation allows the next axis.
    /// A refused proof stops before lifting any coordinate. Form
    /// each affine pullback in descending Horner order. A refused
    /// intermediate row blocks the entire frame.
    pub(in crate::bezier_offset) fn recursive_rational_circle_frame_authority_in_field(
        &self,
        field: &RecursiveQuadraticField,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveCircleFrame2>>> {
        classify_result_with_work(|| {
            let Some(frame) = self.data.frame.rational() else {
                return Ok(Classification::Decided(None));
            };
            let source = parameter_representation(&frame.data.parameter, policy)?;
            let (base, _) = field.base_and_extension_path();
            let exact = source.exact_point_witness().cloned();
            let mut relation = None;
            if exact.is_none() {
                for (axis, candidate) in base.sources().iter().enumerate() {
                    if let Some(proof) = decided!(
                        optional_specialization(represented_affine_relation(candidate, &source)),
                        Ok
                    ) {
                        relation = Some((axis, proof.scale, proof.offset));
                        break;
                    }
                }
            }
            if exact.is_none() && relation.is_none() {
                return Ok(Classification::Decided(None));
            }
            let target = field.clone();
            let target_value = target.clone();
            let result = self.recursive_rational_circle_frame_authority_with_values(
                target,
                move |coefficients| {
                    if let Some(parameter) = exact.as_ref() {
                        return target_value.constant(Real::eval_poly(&coefficients, parameter));
                    }
                    let (axis, scale, offset) =
                        relation.as_ref().ok_or(UncertaintyReason::Unsupported)?;
                    let linear = [offset.clone(), scale.clone()];
                    let mut composed = proof_slots(singleton(Real::zero()))?;
                    for coefficient in coefficients.iter().rev() {
                        composed = proof_slots(crate::bezier_algebraic_image::quotient::product(
                            &composed, &linear,
                        ))?;
                        composed[0] += coefficient;
                    }
                    let polynomial = DenseTensorPolynomial::from_axis_polynomial(
                        base.sources().len(),
                        *axis,
                        &polynomial_trim_structural_zeros(composed),
                    )
                    .ok_or(UncertaintyReason::StorageUnavailable)?;
                    let value = recursive_quadratic_rational_value(&base, polynomial)?;
                    target_value.lift(&value)
                },
            )?;
            if matches!(result, Classification::Decided(Some(_))) {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-circle-pair-frame-join",
                    "rational-to-companion-field",
                );
            }
            Ok(result)
        })
    }
}

/// A failed first coordinate must preserve a stronger refusal on the
/// second axis. Successful normalization must retain the axis order.
#[test]
fn represented_radial_components_preserve_refusal() {
    use Classification::{Decided, Uncertain};
    use UncertaintyReason::{BudgetExhausted, Predicate, StorageUnavailable, Unsupported};

    for (weaker, stronger) in [
        (Predicate, StorageUnavailable),
        (Unsupported, BudgetExhausted),
        (StorageUnavailable, BudgetExhausted),
    ] {
        for [x, y] in [[weaker, stronger], [stronger, weaker]] {
            assert_eq!(
                represented_unit_radial([Uncertain(x), Uncertain(y)]),
                Uncertain(stronger)
            );
        }
    }
    let exact = |value| AlgebraicRootRepresentation::from_exact_value(value).unwrap();
    let radial = [exact(&Real::zero()), exact(&Real::one())];
    assert_eq!(
        represented_unit_radial([Decided(radial[0].clone()), Uncertain(StorageUnavailable)]),
        Uncertain(StorageUnavailable)
    );
    assert_eq!(
        represented_unit_radial(radial.clone().map(Decided)),
        Decided(radial)
    );
}
