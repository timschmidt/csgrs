//! Local Lipschitz-bound reports for retained SDF expressions.
//!
//! These bounds are conservative exact `Real` values over a closed AABB query.
//! They are scheduling and solver facts, not topology decisions. The formulas
//! follow classical Lipschitz arithmetic rules over interval enclosures: sums
//! add bounds, products use `|f| L_g + |g| L_f`, and min/max CSG composition
//! takes the larger active-family bound. Affine composition includes a certified
//! Euclidean expansion bound for the retained inverse linear part; a bound is
//! conservative and need not be the smallest possible Lipschitz constant.
//! Unsupported expressions return
//! explicit unknown evidence, separating certified facts from missing optimizations.

use core::cmp::Ordering;

use hyperlattice::{Matrix4, Vector3};
use hyperlimit::{Certainty, Escalation, Point3, PredicateOutcome, RefinementNeed};
use hyperreal::{Real, ZeroOneMinusOneStatus};

use crate::expr::SdfExpr;
use crate::interval::{IntervalUse, SdfInterval, interval_expr_cell};
use crate::policy::{compare_reals_for_construction as compare_reals, in_valid_domain};
use crate::primitive::{
    SdfPrimitive, farthest_squared_distance3_to_aabb, half_width_domain, radius_squared_domain,
};
use crate::status::{
    SdfEvidenceStatus, SdfLipschitzStatus, merge_certainty, merge_outcome_provenance, merge_stage,
};

/// Conservative local Lipschitz-bound report over a closed AABB/cell.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfLipschitzReport {
    /// First opposite corner as supplied by the caller.
    pub min: Point3,
    /// Second opposite corner as supplied by the caller.
    pub max: Point3,
    /// Certified conservative Lipschitz bound when available.
    pub bound: Option<Real>,
    /// Structural availability class for Lipschitz evidence.
    pub lipschitz_status: SdfLipschitzStatus,
    /// Exact/certified evidence status for the bound.
    pub evidence: SdfEvidenceStatus,
}

impl SdfLipschitzReport {
    /// Returns whether a certified bound is present.
    pub const fn is_certified(&self) -> bool {
        self.bound.is_some() && self.evidence.is_certified()
    }

    /// Validate that bound presence agrees with evidence status.
    pub const fn is_self_consistent(&self) -> bool {
        match self.evidence {
            SdfEvidenceStatus::Certified { certainty, .. } => {
                self.bound.is_some() && !matches!(certainty, Certainty::Approximate)
            }
            SdfEvidenceStatus::Approximate { .. } => self.bound.is_some(),
            SdfEvidenceStatus::Unknown { .. } => self.bound.is_none(),
        }
    }
}

/// Bound the field variation per unit Euclidean distance across the whole closed cell.
pub(crate) fn lipschitz_expr_cell(
    expr: &SdfExpr,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<Real> {
    match expr {
        SdfExpr::Constant(_) => decided(Real::zero()),
        SdfExpr::Coordinate(_) => decided(Real::one()),
        SdfExpr::Linear { coefficients, .. } => vector_norm(&[
            coefficients.0[0].clone(),
            coefficients.0[1].clone(),
            coefficients.0[2].clone(),
        ]),
        SdfExpr::Primitive(primitive) => lipschitz_primitive_cell(primitive, min, max),
        SdfExpr::Union(left, right) | SdfExpr::Intersection(left, right) => combine_lipschitz_pair(
            lipschitz_expr_cell(left, min, max),
            lipschitz_expr_cell(right, min, max),
            max_real,
        ),
        SdfExpr::Add(left, right) | SdfExpr::Sub(left, right) => combine_lipschitz_pair(
            lipschitz_expr_cell(left, min, max),
            lipschitz_expr_cell(right, min, max),
            |a, b| decided(&a + &b),
        ),
        SdfExpr::Mul(left, right) => lipschitz_mul_cell(left, right, min, max),
        SdfExpr::Abs(inner) | SdfExpr::Complement(inner) | SdfExpr::Offset { child: inner, .. } => {
            lipschitz_expr_cell(inner, min, max)
        }
        SdfExpr::Sqrt(inner) => lipschitz_sqrt_cell(inner, min, max),
        SdfExpr::Sin(inner) | SdfExpr::Cos(inner) => lipschitz_expr_cell(inner, min, max),
        SdfExpr::Tan(_) => unsupported(),
        SdfExpr::Transform { child, transform } => {
            let child_bound =
                transform.query_inverse_cell(min, max, |a, b| lipschitz_expr_cell(child, a, b));
            match transform {
                crate::SdfTransform::Translation { .. } => child_bound,
                crate::SdfTransform::Affine { inverse, .. } => match &child_bound {
                    PredicateOutcome::Unknown { .. } => child_bound,
                    PredicateOutcome::Decided { value, .. }
                        if value.zero_one_or_minus_one() == ZeroOneMinusOneStatus::Zero =>
                    {
                        child_bound
                    }
                    PredicateOutcome::Decided { .. } => combine_lipschitz_pair(
                        child_bound,
                        affine_expansion_bound(inverse),
                        |bound, expansion| decided(bound * expansion),
                    ),
                },
            }
        }
    }
}

/// Bound the Euclidean expansion of the inverse linear map by the square
/// root of the largest absolute row sum of its Gram matrix. If row ordering
/// is undecided, the square root of the trace gives a Frobenius bound.
fn affine_expansion_bound(inverse: &Matrix4) -> PredicateOutcome<Real> {
    let columns: [Vector3; 3] = core::array::from_fn(|column| {
        Vector3(core::array::from_fn(|row| inverse.0[row][column].clone()))
    });
    // Retain symmetry instead of recomputing the three mirrored Gram entries.
    let diagonal = columns.each_ref().map(Vector3::norm_squared);
    let xy = columns[0].dot(&columns[1]).abs();
    let xz = columns[0].dot(&columns[2]).abs();
    let yz = columns[1].dot(&columns[2]).abs();
    let rows = [
        &(&diagonal[0] + &xy) + &xz,
        &(&diagonal[1] + &xy) + &yz,
        &(&diagonal[2] + &xz) + &yz,
    ];
    let [first, second, third] = rows;
    let maximum = combine_lipschitz_pair(max_real(first, second), decided(third), max_real);
    let (squared, certainty, stage) = match maximum {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => (value, certainty, stage),
        PredicateOutcome::Unknown { .. } => {
            // An undecided row ordering is not a failed field certificate.
            // The Frobenius bound is independent of that ordering:
            // ||B v||² <= trace(B^T B) ||v||² by row-wise Cauchy-Schwarz.
            (
                &(&diagonal[0] + &diagonal[1]) + &diagonal[2],
                Certainty::Exact,
                Escalation::Exact,
            )
        }
    };
    match squared.sqrt() {
        Ok(value) => PredicateOutcome::decided(value, certainty, stage),
        Err(_) => unsupported(),
    }
}

/// Apply primitive gradient-norm bounds on their admitted domains. A sphere
/// uses twice the distance to its farthest cell corner.
fn lipschitz_primitive_cell(
    primitive: &SdfPrimitive,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<Real> {
    match primitive {
        SdfPrimitive::Plane { plane } => vector_norm(&[
            plane.normal.x.clone(),
            plane.normal.y.clone(),
            plane.normal.z.clone(),
        ]),
        SdfPrimitive::Sphere {
            center,
            radius_squared,
        } => match radius_squared_domain(radius_squared) {
            PredicateOutcome::Decided {
                value: true,
                certainty,
                stage,
            } => match farthest_squared_distance3_to_aabb(center, min, max) {
                PredicateOutcome::Decided {
                    value,
                    certainty: farthest_certainty,
                    stage: farthest_stage,
                } => match value.sqrt() {
                    Ok(distance) => PredicateOutcome::decided(
                        Real::from(2_i32) * &distance,
                        merge_certainty(certainty, farthest_certainty),
                        merge_stage(stage, farthest_stage),
                    ),
                    Err(_) => unsupported(),
                },
                PredicateOutcome::Unknown { needed, stage } => {
                    PredicateOutcome::unknown(needed, stage)
                }
            },
            PredicateOutcome::Decided { .. } => unsupported(),
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        SdfPrimitive::Aabb { .. } => decided(Real::one()),
        SdfPrimitive::RoundedAabb { .. } => unsupported(),
        SdfPrimitive::Slab { plane, half_width } => {
            in_valid_domain(half_width_domain(half_width), || {
                vector_norm(&[
                    plane.normal.x.clone(),
                    plane.normal.y.clone(),
                    plane.normal.z.clone(),
                ])
            })
        }
        SdfPrimitive::Cylinder { .. }
        | SdfPrimitive::Capsule { .. }
        | SdfPrimitive::Torus { .. } => unsupported(),
    }
}

/// Combine child bounds and absolute range maxima in the product rule. Each
/// interval, magnitude choice and child bound contributes its evidence.
fn lipschitz_mul_cell(
    left: &SdfExpr,
    right: &SdfExpr,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<Real> {
    let (left_l, mut certainty, mut stage) = match lipschitz_expr_cell(left, min, max) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => (value, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let right_l = match lipschitz_expr_cell(right, min, max) {
        PredicateOutcome::Decided {
            value,
            certainty: right_certainty,
            stage: right_stage,
        } => {
            certainty = merge_certainty(certainty, right_certainty);
            stage = merge_stage(stage, right_stage);
            value
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let left_interval = match interval_expr_cell(left, min, max, IntervalUse::Bound) {
        PredicateOutcome::Decided {
            value,
            certainty: interval_certainty,
            stage: interval_stage,
        } => {
            certainty = merge_certainty(certainty, interval_certainty);
            stage = merge_stage(stage, interval_stage);
            value
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let right_interval = match interval_expr_cell(right, min, max, IntervalUse::Bound) {
        PredicateOutcome::Decided {
            value,
            certainty: interval_certainty,
            stage: interval_stage,
        } => {
            certainty = merge_certainty(certainty, interval_certainty);
            stage = merge_stage(stage, interval_stage);
            value
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let left_abs = match interval_abs_upper(&left_interval) {
        PredicateOutcome::Decided {
            value,
            certainty: abs_certainty,
            stage: abs_stage,
        } => {
            certainty = merge_certainty(certainty, abs_certainty);
            stage = merge_stage(stage, abs_stage);
            value
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let right_abs = match interval_abs_upper(&right_interval) {
        PredicateOutcome::Decided {
            value,
            certainty: abs_certainty,
            stage: abs_stage,
        } => {
            certainty = merge_certainty(certainty, abs_certainty);
            stage = merge_stage(stage, abs_stage);
            value
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    PredicateOutcome::decided(
        &(&left_abs * &right_l) + &(&right_abs * &left_l),
        certainty,
        stage,
    )
}

/// Divide the child bound by twice the square root of its strictly positive
/// lower bound. A cell reaching zero has no bound via this rule.
fn lipschitz_sqrt_cell(inner: &SdfExpr, min: &Point3, max: &Point3) -> PredicateOutcome<Real> {
    let (child_l, mut certainty, mut stage) = match lipschitz_expr_cell(inner, min, max) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => (value, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let interval = match interval_expr_cell(inner, min, max, IntervalUse::Bound) {
        PredicateOutcome::Decided {
            value,
            certainty: interval_certainty,
            stage: interval_stage,
        } => {
            certainty = merge_certainty(certainty, interval_certainty);
            stage = merge_stage(stage, interval_stage);
            value
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    match compare_reals(&interval.lower, &Real::zero()) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            certainty: comparison_certainty,
            stage: comparison_stage,
        } => {
            certainty = merge_certainty(certainty, comparison_certainty);
            stage = merge_stage(stage, comparison_stage);
            let Ok(root) = interval.lower.sqrt() else {
                return unsupported();
            };
            let denominator = Real::from(2_i32) * &root;
            match (&child_l / &denominator).ok() {
                Some(bound) => PredicateOutcome::decided(bound, certainty, stage),
                None => unsupported(),
            }
        }
        PredicateOutcome::Decided { .. } => unsupported(),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Construct a Euclidean norm from three components, propagating a failed square root.
fn vector_norm(components: &[Real; 3]) -> PredicateOutcome<Real> {
    let x2 = &components[0] * &components[0];
    let y2 = &components[1] * &components[1];
    let z2 = &components[2] * &components[2];
    match (&(&x2 + &y2) + &z2).sqrt() {
        Ok(value) => decided(value),
        Err(_) => unsupported(),
    }
}

/// Bound absolute value by selecting the larger of the upper endpoint and negated lower endpoint.
fn interval_abs_upper(interval: &SdfInterval) -> PredicateOutcome<Real> {
    let neg_lower = -&interval.lower;
    max_real(neg_lower, interval.upper.clone())
}

/// Combine two completed bounds with the evidence from both inputs and the combiner.
fn combine_lipschitz_pair<F>(
    left: PredicateOutcome<Real>,
    right: PredicateOutcome<Real>,
    combine: F,
) -> PredicateOutcome<Real>
where
    F: FnOnce(Real, Real) -> PredicateOutcome<Real>,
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
        ) => merge_outcome_provenance(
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

/// Choose the larger retained bound by strict comparison, carrying its receipt.
fn max_real(left: Real, right: Real) -> PredicateOutcome<Real> {
    match compare_reals(&left, &right) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            certainty,
            stage,
        } => PredicateOutcome::decided(right, certainty, stage),
        PredicateOutcome::Decided {
            certainty, stage, ..
        } => PredicateOutcome::decided(left, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Publish an exact local bound computed directly by the field formula.
fn decided(value: Real) -> PredicateOutcome<Real> {
    PredicateOutcome::decided(value, Certainty::Exact, Escalation::Exact)
}

/// Return an unresolved bound for a missing rule or failed scalar construction.
fn unsupported() -> PredicateOutcome<Real> {
    PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
}
