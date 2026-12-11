//! Fallible construction of retained scalar values. Branch decisions are strict.

use core::{cmp::Ordering, fmt};
use hyperlimit::{Escalation, Point3, PredicateOutcome, RefinementNeed};
use hyperreal::{Problem, Real};

use crate::{
    SdfCoordinate, SdfExpr,
    policy::{ConstructionEvidence, compare_reals_for_construction},
};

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
    /// Translate a native scalar failure for a report that only carries a
    /// predicate outcome. An unresolved zero or exhausted scalar search
    /// requests refinement. Other native failures have no usable value.
    pub(crate) fn scalar_unknown_outcome<T>(source: &Problem) -> PredicateOutcome<T> {
        let needed = match source {
            Problem::UnknownZero | Problem::Exhausted => RefinementNeed::RealRefinement,
            _ => RefinementNeed::Unsupported,
        };
        PredicateOutcome::unknown(needed, Escalation::Undecided)
    }

    /// Project a scalar construction failure into a predicate report. The
    /// richer scalar and invalid-domain diagnostics remain available through
    /// `Sdf::evaluate_point`. A stopped branch retains its refinement request.
    pub(crate) fn unknown_outcome<T>(&self) -> PredicateOutcome<T> {
        match self {
            Self::Undecided { needed, stage, .. } => PredicateOutcome::unknown(*needed, *stage),
            Self::Scalar { source, .. } => Self::scalar_unknown_outcome(source),
            Self::InvalidDomain { .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
        }
    }
}

impl fmt::Display for SdfEvaluationError {
    /// Name the operation and include its scalar cause or unresolved predicate stage when available.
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
    /// Expose the original Hyperreal error for fallible scalar arithmetic.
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
    ConstructionEvidence::new().scalar_decision(outcome, operation)
}

impl ConstructionEvidence {
    /// Retain a successful scalar prerequisite or identify the operation whose
    /// construction stopped at an undecided predicate.
    pub(crate) fn scalar_decision<T>(
        &mut self,
        outcome: PredicateOutcome<T>,
        operation: &'static str,
    ) -> Result<T, SdfEvaluationError> {
        self.consume(outcome)
            .map_err(|(needed, stage)| SdfEvaluationError::Undecided {
                operation,
                needed,
                stage,
            })
    }

    /// Keep a valid parameter decision and distinguish a proved invalid dimension
    /// from an unresolved domain.
    pub(crate) fn scalar_domain(
        &mut self,
        outcome: PredicateOutcome<bool>,
        operation: &'static str,
    ) -> Result<(), SdfEvaluationError> {
        if self.scalar_decision(outcome, operation)? {
            Ok(())
        } else {
            Err(SdfEvaluationError::InvalidDomain { operation })
        }
    }

    /// Evaluate the retained scalar recursively. Strict choices and failed scalar operations
    /// preserve their causes in the resulting evaluation error.
    pub(crate) fn evaluate_expr(
        &mut self,
        expr: &SdfExpr,
        point: &Point3,
    ) -> Result<Real, SdfEvaluationError> {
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
            SdfExpr::Primitive(primitive) => primitive.evaluate_scalar(point, self),
            SdfExpr::Union(left, right) => {
                let left = self.evaluate_expr(left, point)?;
                let right = self.evaluate_expr(right, point)?;
                self.min_real(left, right).map_err(|(needed, stage)| {
                    SdfEvaluationError::Undecided {
                        operation: "SDF minimum",
                        needed,
                        stage,
                    }
                })
            }
            SdfExpr::Intersection(left, right) => {
                let left = self.evaluate_expr(left, point)?;
                let right = self.evaluate_expr(right, point)?;
                self.max_real(left, right).map_err(|(needed, stage)| {
                    SdfEvaluationError::Undecided {
                        operation: "SDF maximum",
                        needed,
                        stage,
                    }
                })
            }
            SdfExpr::Add(left, right) => {
                Ok(&self.evaluate_expr(left, point)? + &self.evaluate_expr(right, point)?)
            }
            SdfExpr::Sub(left, right) => {
                Ok(&self.evaluate_expr(left, point)? - &self.evaluate_expr(right, point)?)
            }
            SdfExpr::Mul(left, right) => {
                Ok(&self.evaluate_expr(left, point)? * &self.evaluate_expr(right, point)?)
            }
            SdfExpr::Abs(inner) => {
                let value = self.evaluate_expr(inner, point)?;
                match self.scalar_decision(
                    compare_reals_for_construction(&value, &Real::zero()),
                    "SDF absolute value",
                )? {
                    Ordering::Less => Ok(-&value),
                    _ => Ok(value),
                }
            }
            SdfExpr::Sqrt(inner) => self.evaluate_expr(inner, point)?.sqrt().map_err(|source| {
                SdfEvaluationError::Scalar {
                    operation: "SDF square root",
                    source,
                }
            }),
            SdfExpr::Sin(inner) => Ok(self.evaluate_expr(inner, point)?.sin()),
            SdfExpr::Cos(inner) => Ok(self.evaluate_expr(inner, point)?.cos()),
            SdfExpr::Tan(inner) => self.evaluate_expr(inner, point)?.tan().map_err(|source| {
                SdfEvaluationError::Scalar {
                    operation: "SDF tangent",
                    source,
                }
            }),
            SdfExpr::Complement(inner) => self.evaluate_expr(inner, point).map(|value| -&value),
            SdfExpr::Offset { child, amount } => self
                .evaluate_expr(child, point)
                .map(|value| &value - amount),
            SdfExpr::Transform { child, transform } => {
                self.evaluate_expr(child, &transform.inverse_point(point))
            }
        }
    }
}
