//! Exact gradient reports for retained SDF expressions.
//!
//! Gradients are advisory differential facts, not topology evidence. This
//! module only returns a vector when the retained expression has a certified
//! symbolic route at the query point. Branching constructs such as CSG min/max
//! are rejected at ties, and piecewise primitives are rejected at unresolved
//! branches. Differential data may guide adapters and solvers, but topology
//! still replays through predicates.

mod piecewise;

use core::cmp::Ordering;

use hyperlattice::Vector3;
use hyperlimit::{Escalation, Point3, PredicateOutcome, RefinementNeed};
use hyperreal::{Problem, Real};

use crate::expr::{SdfCoordinate, SdfExpr};
use crate::policy::ConstructionEvidence;
use crate::policy::{
    compare_reals_for_construction as compare_reals, compare_reals_for_final_decision,
    in_valid_domain,
};
use crate::primitive::{
    SdfPrimitive, half_width_domain, plane_value, radius_squared_domain, torus_domain,
};
use crate::status::{
    SdfEvidenceStatus, SdfGradientStatus, SdfNormalStatus, merge_certainty,
    merge_outcome_provenance, merge_stage,
};

/// Point-gradient report for a retained expression.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfGradientReport {
    /// Query point.
    pub point: Point3,
    /// Exact symbolic gradient when certified at the query point.
    pub gradient: Option<Vector3>,
    /// Structural availability and provenance for the gradient.
    pub gradient_status: SdfGradientStatus,
    /// Exact/certified evidence status.
    pub evidence: SdfEvidenceStatus,
}

impl SdfGradientReport {
    /// Returns whether a certified exact gradient vector is present.
    pub const fn is_certified(&self) -> bool {
        self.gradient.is_some() && self.evidence.is_certified()
    }

    /// Validate that gradient presence agrees with evidence status.
    pub const fn is_self_consistent(&self) -> bool {
        match self.evidence {
            SdfEvidenceStatus::Certified { certainty, .. } => {
                self.gradient.is_some() && !matches!(certainty, hyperlimit::Certainty::Approximate)
            }
            SdfEvidenceStatus::Approximate { .. } => self.gradient.is_some(),
            SdfEvidenceStatus::Unknown { .. } => self.gradient.is_none(),
        }
    }
}

/// Point-normal report derived from a certified exact gradient.
///
/// The normal is intentionally unnormalized. Normalizing would require a
/// square root and possible division by an undecidable zero; for topology and
/// solver replay, the exact nonzero direction is the useful certificate. This
/// keeps the differential package aligned with the exactness model: a missing
/// or zero normal is an explicit report state,
/// not a tolerance fallback.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfNormalReport {
    /// Query point.
    pub point: Point3,
    /// Exact unnormalized normal direction when certified nonzero.
    pub normal: Option<Vector3>,
    /// Validity of the reported normal direction.
    pub normal_status: SdfNormalStatus,
    /// Gradient availability and provenance for the source expression.
    pub gradient_status: SdfGradientStatus,
    /// Exact/certified evidence status for the normal validity decision.
    pub evidence: SdfEvidenceStatus,
}

impl SdfNormalReport {
    /// Returns whether a certified exact nonzero normal direction is present.
    pub const fn is_certified_direction(&self) -> bool {
        self.normal.is_some() && self.normal_status.has_direction() && self.evidence.is_certified()
    }

    /// Validate that normal presence agrees with status and evidence.
    pub const fn is_self_consistent(&self) -> bool {
        match self.normal_status {
            SdfNormalStatus::ExactDirection => {
                self.normal.is_some() && self.evidence.is_certified()
            }
            SdfNormalStatus::ZeroGradient => self.normal.is_none() && self.evidence.is_certified(),
            SdfNormalStatus::Unknown => self.normal.is_none(),
        }
    }
}

/// Classify the squared gradient norm and retain the gradient direction only
/// when both the source gradient and a positive norm are certified.
pub(crate) fn normal_from_gradient_report(report: SdfGradientReport) -> SdfNormalReport {
    let Some(gradient) = report.gradient.clone() else {
        return SdfNormalReport {
            point: report.point,
            normal: None,
            normal_status: SdfNormalStatus::Unknown,
            gradient_status: report.gradient_status,
            evidence: report.evidence,
        };
    };
    let (gradient_certainty, gradient_stage) = match report.evidence {
        SdfEvidenceStatus::Certified { certainty, stage } => (certainty, stage),
        SdfEvidenceStatus::Approximate { stage } => {
            return SdfNormalReport {
                point: report.point,
                normal: None,
                normal_status: SdfNormalStatus::Unknown,
                gradient_status: report.gradient_status,
                evidence: SdfEvidenceStatus::Approximate { stage },
            };
        }
        SdfEvidenceStatus::Unknown { needed, stage } => {
            return SdfNormalReport {
                point: report.point,
                normal: None,
                normal_status: SdfNormalStatus::Unknown,
                gradient_status: report.gradient_status,
                evidence: SdfEvidenceStatus::Unknown { needed, stage },
            };
        }
    };
    let norm_squared = vector_norm_squared(&gradient);
    match compare_reals_for_final_decision(&norm_squared, &Real::zero()) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            certainty,
            stage,
        } => {
            let certainty = merge_certainty(gradient_certainty, certainty);
            let stage = merge_stage(gradient_stage, stage);
            if certainty == hyperlimit::Certainty::Approximate {
                SdfNormalReport {
                    point: report.point,
                    normal: None,
                    normal_status: SdfNormalStatus::Unknown,
                    gradient_status: report.gradient_status,
                    evidence: SdfEvidenceStatus::Approximate { stage },
                }
            } else {
                SdfNormalReport {
                    point: report.point,
                    normal: Some(gradient),
                    normal_status: SdfNormalStatus::ExactDirection,
                    gradient_status: report.gradient_status,
                    evidence: SdfEvidenceStatus::Certified { certainty, stage },
                }
            }
        }
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty,
            stage,
        } => {
            let certainty = merge_certainty(gradient_certainty, certainty);
            let stage = merge_stage(gradient_stage, stage);
            if certainty == hyperlimit::Certainty::Approximate {
                SdfNormalReport {
                    point: report.point,
                    normal: None,
                    normal_status: SdfNormalStatus::Unknown,
                    gradient_status: report.gradient_status,
                    evidence: SdfEvidenceStatus::Approximate { stage },
                }
            } else {
                SdfNormalReport {
                    point: report.point,
                    normal: None,
                    normal_status: SdfNormalStatus::ZeroGradient,
                    gradient_status: report.gradient_status,
                    evidence: SdfEvidenceStatus::Certified { certainty, stage },
                }
            }
        }
        PredicateOutcome::Decided { .. } => SdfNormalReport {
            point: report.point,
            normal: None,
            normal_status: SdfNormalStatus::Unknown,
            gradient_status: report.gradient_status,
            evidence: SdfEvidenceStatus::Unknown {
                needed: RefinementNeed::ExactArithmetic,
                stage: Escalation::Undecided,
            },
        },
        PredicateOutcome::Unknown { needed, stage } => SdfNormalReport {
            point: report.point,
            normal: None,
            normal_status: SdfNormalStatus::Unknown,
            gradient_status: report.gradient_status,
            evidence: SdfEvidenceStatus::Unknown { needed, stage },
        },
    }
}

/// Apply the available symbolic differentiation rules at the exact query point.
pub(crate) fn gradient_expr_point(expr: &SdfExpr, point: &Point3) -> PredicateOutcome<Vector3> {
    let mut evidence = ConstructionEvidence::new();
    let outcome = match expr {
        SdfExpr::Constant(_) => decided(zero_vector()),
        SdfExpr::Coordinate(axis) => decided(axis_gradient(*axis)),
        SdfExpr::Linear { coefficients, .. } => decided(coefficients.clone()),
        SdfExpr::Primitive(primitive) => gradient_primitive_point(primitive, point),
        SdfExpr::Union(left, right) => {
            gradient_minmax_point(&mut evidence, left, right, point, true)
        }
        SdfExpr::Intersection(left, right) => {
            gradient_minmax_point(&mut evidence, left, right, point, false)
        }
        SdfExpr::Add(left, right) => combine_gradient_pair(
            gradient_expr_point(left, point),
            gradient_expr_point(right, point),
            add_vectors,
        ),
        SdfExpr::Sub(left, right) => combine_gradient_pair(
            gradient_expr_point(left, point),
            gradient_expr_point(right, point),
            sub_vectors,
        ),
        SdfExpr::Mul(left, right) => gradient_mul_point(&mut evidence, left, right, point),
        SdfExpr::Abs(inner) => gradient_abs_point(&mut evidence, inner, point),
        SdfExpr::Sqrt(inner) => gradient_chain_point(&mut evidence, inner, point, |u| {
            (Real::from(2) * u.sqrt()?).inverse()
        }),
        SdfExpr::Sin(inner) => gradient_chain_point(&mut evidence, inner, point, |u| Ok(u.cos())),
        SdfExpr::Cos(inner) => gradient_chain_point(&mut evidence, inner, point, |u| Ok(-u.sin())),
        SdfExpr::Tan(inner) => gradient_chain_point(&mut evidence, inner, point, |u| {
            let tangent = u.tan()?;
            Ok(Real::one() + &tangent * &tangent)
        }),
        SdfExpr::Complement(inner) => map_gradient(gradient_expr_point(inner, point), neg_vector),
        SdfExpr::Offset { child, .. } => gradient_expr_point(child, point),
        SdfExpr::Transform { child, transform } => {
            let gradient = gradient_expr_point(child, &transform.inverse_point(point));
            match transform {
                crate::transform::SdfTransform::Translation { .. } => gradient,
                crate::transform::SdfTransform::Affine { inverse, .. } => {
                    map_gradient(gradient, |g| {
                        Vector3(core::array::from_fn(|j| {
                            Real::dot3_refs(
                                [&inverse.0[0][j], &inverse.0[1][j], &inverse.0[2][j]],
                                g.0.each_ref(),
                            )
                        }))
                    })
                }
            }
        }
    };
    evidence.qualify(outcome)
}

/// Differentiate an admitted native field. For a slab, a strict residual sign
/// selects the oriented plane normal on either smooth side.
fn gradient_primitive_point(primitive: &SdfPrimitive, point: &Point3) -> PredicateOutcome<Vector3> {
    match primitive {
        SdfPrimitive::Plane { plane } => decided(Vector3([
            plane.normal.x.clone(),
            plane.normal.y.clone(),
            plane.normal.z.clone(),
        ])),
        SdfPrimitive::Sphere {
            center,
            radius_squared,
        } => in_valid_domain(radius_squared_domain(radius_squared), || {
            let two = Real::from(2_i32);
            decided(Vector3([
                &two * &(&point.x - &center.x),
                &two * &(&point.y - &center.y),
                &two * &(&point.z - &center.z),
            ]))
        }),
        SdfPrimitive::Torus {
            axis,
            center,
            major_radius_squared,
            minor_radius_squared,
        } => in_valid_domain(
            torus_domain(major_radius_squared, minor_radius_squared),
            || {
                let delta = point - center;
                let q = delta.norm_squared() + major_radius_squared - minor_radius_squared;
                // Differentiate q² − 4R²ρ². Only the transverse components
                // receive a contribution from the squared radial distance ρ².
                let axial = Real::from(4) * &q;
                let radial = &axial - Real::from(8) * major_radius_squared;
                let scales = match axis {
                    SdfCoordinate::X => [&axial, &radial, &radial],
                    SdfCoordinate::Y => [&radial, &axial, &radial],
                    SdfCoordinate::Z => [&radial, &radial, &axial],
                };
                decided(Vector3(core::array::from_fn(|i| scales[i] * &delta.0[i])))
            },
        ),
        SdfPrimitive::Aabb { min, max } => {
            piecewise::certify(|evidence| piecewise::box_gradient(evidence, min, max, None, point))
        }
        SdfPrimitive::RoundedAabb {
            min,
            max,
            radius_squared,
        } => piecewise::certify(|evidence| {
            piecewise::box_gradient(evidence, min, max, Some(radius_squared), point)
        }),
        SdfPrimitive::Cylinder {
            axis,
            center,
            radius_squared,
            half_height,
        } => piecewise::certify(|evidence| {
            piecewise::cylinder_gradient(
                evidence,
                *axis,
                center,
                radius_squared,
                half_height,
                point,
            )
        }),
        SdfPrimitive::Capsule {
            axis,
            center,
            radius_squared,
            half_length,
        } => in_valid_domain(
            crate::primitive::capsule_domain(radius_squared, half_length),
            || {
                decided(piecewise::capsule_gradient(
                    *axis,
                    center,
                    half_length,
                    point,
                ))
            },
        ),
        SdfPrimitive::Slab { plane, half_width } => {
            in_valid_domain(half_width_domain(half_width), || {
                let value = plane_value(plane, point);
                match compare_reals(&value, &Real::zero()) {
                    PredicateOutcome::Decided {
                        value: Ordering::Less,
                        certainty,
                        stage,
                    } => PredicateOutcome::decided(
                        Vector3([-&plane.normal.x, -&plane.normal.y, -&plane.normal.z]),
                        certainty,
                        stage,
                    ),
                    PredicateOutcome::Decided {
                        value: Ordering::Greater,
                        certainty,
                        stage,
                    } => PredicateOutcome::decided(
                        Vector3([
                            plane.normal.x.clone(),
                            plane.normal.y.clone(),
                            plane.normal.z.clone(),
                        ]),
                        certainty,
                        stage,
                    ),
                    PredicateOutcome::Decided { .. } => unsupported(),
                    PredicateOutcome::Unknown { needed, stage } => {
                        PredicateOutcome::unknown(needed, stage)
                    }
                }
            })
        }
    }
}

/// Differentiate the strictly selected branch of a field minimum or maximum.
/// A tie or unresolved comparison yields no gradient.
fn gradient_minmax_point(
    evidence: &mut ConstructionEvidence,
    left: &SdfExpr,
    right: &SdfExpr,
    point: &Point3,
    choose_min: bool,
) -> PredicateOutcome<Vector3> {
    let left_value = match evidence.evaluate_expr(left, point) {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    let right_value = match evidence.evaluate_expr(right, point) {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    match compare_reals(&left_value, &right_value) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            certainty,
            stage,
        } => {
            let gradient = if choose_min {
                gradient_expr_point(left, point)
            } else {
                gradient_expr_point(right, point)
            };
            merge_outcome_provenance(gradient, certainty, stage)
        }
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            certainty,
            stage,
        } => {
            let gradient = if choose_min {
                gradient_expr_point(right, point)
            } else {
                gradient_expr_point(left, point)
            };
            merge_outcome_provenance(gradient, certainty, stage)
        }
        PredicateOutcome::Decided { .. } => unsupported(),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Use the product rule with evaluated child scalars and both symbolic gradients.
fn gradient_mul_point(
    evidence: &mut ConstructionEvidence,
    left: &SdfExpr,
    right: &SdfExpr,
    point: &Point3,
) -> PredicateOutcome<Vector3> {
    let left_value = match evidence.evaluate_expr(left, point) {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    let right_value = match evidence.evaluate_expr(right, point) {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    combine_gradient_pair(
        map_gradient(gradient_expr_point(left, point), |gradient| {
            scale_vector(gradient, &right_value)
        }),
        map_gradient(gradient_expr_point(right, point), |gradient| {
            scale_vector(gradient, &left_value)
        }),
        add_vectors,
    )
}

/// Evaluate the retained argument before constructing the outer slope.
/// The tangent rule inherits the scalar tangent's pole check. The square-root
/// rule requires a positive radicand and a constructible reciprocal. A zero
/// slope still requires a child derivative for this chain-rule witness.
fn gradient_chain_point(
    evidence: &mut ConstructionEvidence,
    inner: &SdfExpr,
    point: &Point3,
    slope: impl FnOnce(Real) -> Result<Real, Problem>,
) -> PredicateOutcome<Vector3> {
    let argument = match evidence.evaluate_expr(inner, point) {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    match slope(argument) {
        Ok(scale) => map_gradient(gradient_expr_point(inner, point), |g| {
            scale_vector(g, &scale)
        }),
        Err(error) => crate::SdfEvaluationError::scalar_unknown_outcome(&error),
    }
}

/// Select the signed child derivative away from the zero level.
fn gradient_abs_point(
    evidence: &mut ConstructionEvidence,
    inner: &SdfExpr,
    point: &Point3,
) -> PredicateOutcome<Vector3> {
    let value = match evidence.evaluate_expr(inner, point) {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    match compare_reals(&value, &Real::zero()) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            certainty,
            stage,
        } => merge_outcome_provenance(
            map_gradient(gradient_expr_point(inner, point), neg_vector),
            certainty,
            stage,
        ),
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            certainty,
            stage,
        } => merge_outcome_provenance(gradient_expr_point(inner, point), certainty, stage),
        PredicateOutcome::Decided { .. } => unsupported(),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Combine two gradient vectors and propagate the weakest certainty and furthest stage.
fn combine_gradient_pair<F>(
    left: PredicateOutcome<Vector3>,
    right: PredicateOutcome<Vector3>,
    combine: F,
) -> PredicateOutcome<Vector3>
where
    F: FnOnce(Vector3, Vector3) -> Vector3,
{
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: a,
                certainty,
                stage,
            },
            PredicateOutcome::Decided {
                value: b,
                certainty: right_certainty,
                stage: right_stage,
            },
        ) => PredicateOutcome::decided(
            combine(a, b),
            merge_certainty(certainty, right_certainty),
            merge_stage(stage, right_stage),
        ),
        (PredicateOutcome::Unknown { needed, stage }, _)
        | (_, PredicateOutcome::Unknown { needed, stage }) => {
            PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Transform a decided gradient vector and transport its evidence.
fn map_gradient<F>(outcome: PredicateOutcome<Vector3>, map: F) -> PredicateOutcome<Vector3>
where
    F: FnOnce(Vector3) -> Vector3,
{
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(map(value), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Return the unit basis covector for one coordinate field.
fn axis_gradient(axis: SdfCoordinate) -> Vector3 {
    match axis {
        SdfCoordinate::X => Vector3([Real::one(), Real::zero(), Real::zero()]),
        SdfCoordinate::Y => Vector3([Real::zero(), Real::one(), Real::zero()]),
        SdfCoordinate::Z => Vector3([Real::zero(), Real::zero(), Real::one()]),
    }
}

/// Construct the derivative of a constant field.
fn zero_vector() -> Vector3 {
    Vector3([Real::zero(), Real::zero(), Real::zero()])
}

/// Add partial derivatives componentwise for a sum or product rule.
fn add_vectors(left: Vector3, right: Vector3) -> Vector3 {
    Vector3([
        &left.0[0] + &right.0[0],
        &left.0[1] + &right.0[1],
        &left.0[2] + &right.0[2],
    ])
}

/// Subtract partial derivatives componentwise for a difference.
fn sub_vectors(left: Vector3, right: Vector3) -> Vector3 {
    Vector3([
        &left.0[0] - &right.0[0],
        &left.0[1] - &right.0[1],
        &left.0[2] - &right.0[2],
    ])
}

/// Reverse the gradient direction for a negated field.
fn neg_vector(vector: Vector3) -> Vector3 {
    Vector3([-&vector.0[0], -&vector.0[1], -&vector.0[2]])
}

/// Multiply each component by the retained scalar factor.
fn scale_vector(vector: Vector3, scale: &Real) -> Vector3 {
    Vector3([
        &vector.0[0] * scale,
        &vector.0[1] * scale,
        &vector.0[2] * scale,
    ])
}

/// Compute the squared Euclidean length used to test whether a normal direction exists.
fn vector_norm_squared(vector: &Vector3) -> Real {
    let x2 = &vector.0[0] * &vector.0[0];
    let y2 = &vector.0[1] * &vector.0[1];
    let z2 = &vector.0[2] * &vector.0[2];
    &(&x2 + &y2) + &z2
}

/// Publish an exact gradient constructed directly from a supported field formula.
fn decided(value: Vector3) -> PredicateOutcome<Vector3> {
    PredicateOutcome::decided(value, hyperlimit::Certainty::Exact, Escalation::Exact)
}

/// Report that the requested derivative has no supported exact construction here.
fn unsupported() -> PredicateOutcome<Vector3> {
    PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
}
