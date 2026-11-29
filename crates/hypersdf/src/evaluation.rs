//! Fallible construction of retained scalar values. Branch decisions are strict.

use core::{cmp::Ordering, fmt};
use hyperlimit::{Escalation, Point3, PredicateOutcome, RefinementNeed};
use hyperreal::{Problem, Real};

use crate::{SdfCoordinate, SdfExpr, policy::compare_reals_for_construction};

/// Why a retained scalar value could not be constructed.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum SdfEvaluationError {
    /// A primitive parameter was proved outside its supported domain.
    InvalidDomain {
        /// Primitive dimension or operation whose domain was violated.
        operation: &'static str,
    },
    /// A domain check or branch choice lacks a strict proof.
    Undecided {
        /// Construction that required the unresolved predicate.
        operation: &'static str,
        /// Additional capability requested by that predicate.
        needed: RefinementNeed,
        /// Stage at which the predicate stopped.
        stage: Escalation,
    },
    /// Scalar arithmetic failed, retaining its native cause.
    Scalar {
        /// Field operation invoking fallible real arithmetic.
        operation: &'static str,
        /// Original scalar failure from Hyperreal.
        source: Problem,
    },
}

impl SdfEvaluationError {
    /// Project a scalar construction failure into a predicate report. The
    /// richer scalar and invalid-domain diagnostics remain available through
    /// `Sdf::evaluate_point`. A stopped branch retains its refinement request.
    pub(crate) fn unknown_outcome<T>(&self) -> PredicateOutcome<T> {
        match self {
            Self::Undecided { needed, stage, .. } => PredicateOutcome::unknown(*needed, *stage),
            Self::Scalar { .. } | Self::InvalidDomain { .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
        }
    }
}

impl fmt::Display for SdfEvaluationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDomain { operation } => write!(f, "invalid domain for {operation}"),
            Self::Undecided {
                operation,
                needed,
                stage,
            } => {
                write!(f, "{operation} is undecided: {needed:?} at {stage:?}")
            }
            Self::Scalar { operation, source } => write!(f, "{operation}: {source}"),
        }
    }
}

impl std::error::Error for SdfEvaluationError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Extract a value for scalar construction, attaching the operation name to a stopped predicate.
pub(crate) fn decide<T>(
    outcome: PredicateOutcome<T>,
    operation: &'static str,
) -> Result<T, SdfEvaluationError> {
    match outcome {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(SdfEvaluationError::Undecided {
            operation,
            needed,
            stage,
        }),
    }
}

/// Require a true dimension predicate and distinguish rejection from missing refinement.
pub(crate) fn require_domain(
    outcome: PredicateOutcome<bool>,
    operation: &'static str,
) -> Result<(), SdfEvaluationError> {
    if decide(outcome, operation)? {
        Ok(())
    } else {
        Err(SdfEvaluationError::InvalidDomain { operation })
    }
}

/// Choose the smaller scalar under strict policy, keeping the left operand at equality.
pub(crate) fn choose_min(left: Real, right: Real) -> Result<Real, SdfEvaluationError> {
    match decide(compare_reals_for_construction(&left, &right), "SDF minimum")? {
        Ordering::Greater => Ok(right),
        _ => Ok(left),
    }
}

/// Choose the larger scalar under strict policy, keeping the left operand at equality.
pub(crate) fn choose_max(left: Real, right: Real) -> Result<Real, SdfEvaluationError> {
    match decide(compare_reals_for_construction(&left, &right), "SDF maximum")? {
        Ordering::Less => Ok(right),
        _ => Ok(left),
    }
}

/// Evaluate the retained scalar recursively. Strict choices and failed scalar operations
/// preserve their causes in the resulting evaluation error.
pub(crate) fn evaluate_expr(expr: &SdfExpr, point: &Point3) -> Result<Real, SdfEvaluationError> {
    match expr {
        SdfExpr::Constant(value) => Ok(value.clone()),
        SdfExpr::Coordinate(axis) => Ok(match axis {
            SdfCoordinate::X => point.x.clone(),
            SdfCoordinate::Y => point.y.clone(),
            SdfCoordinate::Z => point.z.clone(),
        }),
        SdfExpr::Linear {
            coefficients,
            offset,
        } => {
            let x = &coefficients.0[0] * &point.x;
            let y = &coefficients.0[1] * &point.y;
            let z = &coefficients.0[2] * &point.z;
            Ok(&(&(&x + &y) + &z) + offset)
        }
        SdfExpr::Primitive(primitive) => primitive.try_scalar_value(point),
        SdfExpr::Union(left, right) => {
            choose_min(evaluate_expr(left, point)?, evaluate_expr(right, point)?)
        }
        SdfExpr::Intersection(left, right) => {
            choose_max(evaluate_expr(left, point)?, evaluate_expr(right, point)?)
        }
        SdfExpr::Add(left, right) => {
            Ok(&evaluate_expr(left, point)? + &evaluate_expr(right, point)?)
        }
        SdfExpr::Sub(left, right) => {
            Ok(&evaluate_expr(left, point)? - &evaluate_expr(right, point)?)
        }
        SdfExpr::Mul(left, right) => {
            Ok(&evaluate_expr(left, point)? * &evaluate_expr(right, point)?)
        }
        SdfExpr::Abs(inner) => {
            let value = evaluate_expr(inner, point)?;
            match decide(
                compare_reals_for_construction(&value, &Real::zero()),
                "SDF absolute value",
            )? {
                Ordering::Less => Ok(-&value),
                _ => Ok(value),
            }
        }
        SdfExpr::Sqrt(inner) => {
            evaluate_expr(inner, point)?
                .sqrt()
                .map_err(|source| SdfEvaluationError::Scalar {
                    operation: "SDF square root",
                    source,
                })
        }
        SdfExpr::Sin(inner) => Ok(evaluate_expr(inner, point)?.sin()),
        SdfExpr::Cos(inner) => Ok(evaluate_expr(inner, point)?.cos()),
        SdfExpr::Tan(inner) => {
            evaluate_expr(inner, point)?
                .tan()
                .map_err(|source| SdfEvaluationError::Scalar {
                    operation: "SDF tangent",
                    source,
                })
        }
        SdfExpr::Complement(inner) => evaluate_expr(inner, point).map(|value| -&value),
        SdfExpr::Offset { child, amount } => {
            evaluate_expr(child, point).map(|value| &value - amount)
        }
        SdfExpr::Transform { child, transform } => {
            evaluate_expr(child, &transform.inverse_point(point))
        }
    }
}
