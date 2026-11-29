//! Certified interval reports for retained SDF expressions.
//!
//! Bounds use exact `Real` endpoints. Composed expressions can enclose a
//! wider interval when their operands depend on the same coordinates.
//! Sphere and torus intervals bound their sign-equivalent polynomial fields.
//! A square root requires a nonnegative child interval throughout the cell.
//! Comparisons that select interval endpoints use the strict construction policy.

use core::cmp::Ordering;

use hyperlimit::{Certainty, Escalation, Point3, PredicateOutcome, RefinementNeed};
use hyperreal::Real;

use crate::expr::{SdfCoordinate, SdfExpr};
use crate::policy::{ConstructionEvidence, ConstructionResult};
use crate::status::{SdfEvidenceStatus, SdfMetricStatus};

mod primitive;

/// Certified scalar interval over a query domain.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfInterval {
    /// Inclusive lower bound.
    pub lower: Real,
    /// Inclusive upper bound.
    pub upper: Real,
    /// Metric meaning of the bounded scalar.
    pub metric_status: SdfMetricStatus,
}

/// Report returned by interval evaluation over a closed AABB.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfIntervalReport {
    /// First query corner as supplied by the caller.
    pub min: Point3,
    /// Opposite query corner as supplied by the caller.
    pub max: Point3,
    /// Certified interval, or `None` when unsupported or undecided.
    pub interval: Option<SdfInterval>,
    /// Weakest certainty and furthest stage used to construct a completed enclosure,
    /// or the failed prerequisite for an unresolved query.
    pub evidence: SdfEvidenceStatus,
}

impl SdfIntervalReport {
    /// Returns whether the report contains a certified interval.
    pub const fn is_certified(&self) -> bool {
        self.interval.is_some() && self.evidence.is_certified()
    }
}

/// Select the enclosure needed by the consumer of each primitive.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum IntervalUse {
    /// Keep attained torus extrema for the caller's interval report.
    Report,
    /// A certified enclosure suffices for classification or a derivative bound.
    Bound,
}

/// Enclose the retained expression over the closed cell, carrying the consumer's
/// range requirements through arithmetic nodes and transformed query boxes.
pub(crate) fn interval_expr_cell(
    expr: &SdfExpr,
    min: &Point3,
    max: &Point3,
    usage: IntervalUse,
) -> PredicateOutcome<SdfInterval> {
    let mut evidence = ConstructionEvidence::new();
    let range = evidence.expression_range(expr, min, max, usage);
    evidence.finish(range)
}

/// An unsupported enclosure operation has no valid range to publish.
fn unsupported() -> (RefinementNeed, Escalation) {
    (RefinementNeed::Unsupported, Escalation::Undecided)
}

impl ConstructionEvidence {
    /// Evaluate both operands in authored order. Binary operators use both child
    /// enclosures and retain the comparisons used to construct the parent range.
    fn expression_range(
        &mut self,
        expr: &SdfExpr,
        min: &Point3,
        max: &Point3,
        usage: IntervalUse,
    ) -> ConstructionResult<SdfInterval> {
        match expr {
            SdfExpr::Constant(value) => self.consume(PredicateOutcome::decided(
                SdfInterval {
                    lower: value.clone(),
                    upper: value.clone(),
                    metric_status: SdfMetricStatus::SignEquivalent,
                },
                Certainty::Exact,
                Escalation::Exact,
            )),
            SdfExpr::Coordinate(axis) => {
                let (a, b) = match axis {
                    SdfCoordinate::X => (&min.x, &max.x),
                    SdfCoordinate::Y => (&min.y, &max.y),
                    SdfCoordinate::Z => (&min.z, &max.z),
                };
                let (lo, hi) = self.ordered_endpoints(a, b)?;
                Ok(SdfInterval {
                    lower: lo.clone(),
                    upper: hi.clone(),
                    metric_status: SdfMetricStatus::SignEquivalent,
                })
            }
            SdfExpr::Linear {
                coefficients,
                offset,
            } => self.linear_interval(
                [&coefficients.0[0], &coefficients.0[1], &coefficients.0[2]],
                offset,
                min,
                max,
            ),
            SdfExpr::Primitive(primitive) => self.primitive_range(primitive, min, max, usage),
            SdfExpr::Union(left, right) => {
                let (left, right) = self.operand_ranges(left, right, min, max, usage)?;
                self.interval_min(left, right)
            }
            SdfExpr::Intersection(left, right) => {
                let (left, right) = self.operand_ranges(left, right, min, max, usage)?;
                self.interval_max(left, right)
            }
            SdfExpr::Add(left, right) => {
                let (left, right) = self.operand_ranges(left, right, min, max, usage)?;
                Ok(interval_add(left, right))
            }
            SdfExpr::Sub(left, right) => {
                let (left, right) = self.operand_ranges(left, right, min, max, usage)?;
                Ok(interval_sub(left, right))
            }
            SdfExpr::Mul(left, right) => {
                let (left, right) = self.operand_ranges(left, right, min, max, usage)?;
                self.interval_mul(left, right)
            }
            SdfExpr::Abs(inner) => {
                let child = self.expression_range(inner, min, max, usage)?;
                self.abs_interval(child)
            }
            SdfExpr::Sqrt(inner) => {
                let child = self.expression_range(inner, min, max, usage)?;
                self.sqrt_interval(child)
            }
            SdfExpr::Complement(inner) => {
                let child = self.expression_range(inner, min, max, usage)?;
                Ok(SdfInterval {
                    lower: -&child.upper,
                    upper: -&child.lower,
                    metric_status: child.metric_status.complemented(),
                })
            }
            SdfExpr::Offset { child, amount } => {
                let range = self.expression_range(child, min, max, usage)?;
                Ok(SdfInterval {
                    lower: &range.lower - amount,
                    upper: &range.upper - amount,
                    metric_status: range.metric_status,
                })
            }
            SdfExpr::Transform { child, transform } => {
                let (lo, hi) = transform.inverse_cell(min, max, self)?;
                self.expression_range(child, &lo, &hi, usage)
            }
            SdfExpr::Sin(_) | SdfExpr::Cos(_) | SdfExpr::Tan(_) => Err(unsupported()),
        }
    }

    /// Visit both child expressions before selecting the first required failure,
    /// preserving the predicate execution order of a binary field query.
    fn operand_ranges(
        &mut self,
        left: &SdfExpr,
        right: &SdfExpr,
        min: &Point3,
        max: &Point3,
        usage: IntervalUse,
    ) -> ConstructionResult<(SdfInterval, SdfInterval)> {
        let a = self.expression_range(left, min, max, usage);
        let b = self.expression_range(right, min, max, usage);
        Ok((a?, b?))
    }

    /// Bound an affine residual by exact extrema of its independent axis contributions.
    fn linear_interval(
        &mut self,
        coefficients: [&Real; 3],
        offset: &Real,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let (lower, upper) = self.affine_interval(coefficients, offset, min, max)?;
        Ok(SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        })
    }

    /// Bound pointwise minimum using the two lower bounds and the two upper bounds separately.
    fn interval_min(
        &mut self,
        left: SdfInterval,
        right: SdfInterval,
    ) -> ConstructionResult<SdfInterval> {
        Ok(SdfInterval {
            lower: self.min_real(left.lower, right.lower)?,
            upper: self.min_real(left.upper, right.upper)?,
            metric_status: left.metric_status.csg_pair(right.metric_status),
        })
    }

    /// Bound pointwise maximum using the two lower bounds and the two upper bounds separately.
    fn interval_max(
        &mut self,
        left: SdfInterval,
        right: SdfInterval,
    ) -> ConstructionResult<SdfInterval> {
        Ok(SdfInterval {
            lower: self.max_real(left.lower, right.lower)?,
            upper: self.max_real(left.upper, right.upper)?,
            metric_status: left.metric_status.csg_pair(right.metric_status),
        })
    }

    /// Select extrema from all four endpoint products by strict comparisons.
    fn interval_mul(
        &mut self,
        left: SdfInterval,
        right: SdfInterval,
    ) -> ConstructionResult<SdfInterval> {
        let products = [
            &left.lower * &right.lower,
            &left.lower * &right.upper,
            &left.upper * &right.lower,
            &left.upper * &right.upper,
        ];
        let mut lower = products[0].clone();
        let mut upper = products[0].clone();
        for product in products.iter().skip(1) {
            lower = self.min_real(lower, product.clone())?;
            upper = self.max_real(upper, product.clone())?;
        }
        Ok(SdfInterval {
            lower,
            upper,
            metric_status: left.metric_status.csg_pair(right.metric_status),
        })
    }

    /// Enclose both inputs with the least lower endpoint and greatest upper endpoint.
    fn interval_hull(
        &mut self,
        left: SdfInterval,
        right: SdfInterval,
    ) -> ConstructionResult<SdfInterval> {
        Ok(SdfInterval {
            lower: self.min_real(left.lower, right.lower)?,
            upper: self.max_real(left.upper, right.upper)?,
            metric_status: left.metric_status.csg_pair(right.metric_status),
        })
    }

    /// Bound absolute value on the relevant half-lines. A range crossing zero contributes zero
    /// to the scalar enclosure.
    fn abs_interval(&mut self, interval: SdfInterval) -> ConstructionResult<SdfInterval> {
        let zero = Real::zero();
        if self.compare(&interval.lower, &zero)? != Ordering::Less {
            return Ok(interval);
        }
        if self.compare(&interval.upper, &zero)? != Ordering::Greater {
            return Ok(SdfInterval {
                lower: -&interval.upper,
                upper: -&interval.lower,
                metric_status: interval.metric_status,
            });
        }
        Ok(SdfInterval {
            lower: zero,
            upper: self.max_real(-&interval.lower, interval.upper)?,
            metric_status: interval.metric_status,
        })
    }

    /// Require a nonnegative lower endpoint before taking both square roots. A negative lower
    /// bound or failed scalar root produces an unsupported interval outcome.
    fn sqrt_interval(&mut self, interval: SdfInterval) -> ConstructionResult<SdfInterval> {
        if self.compare(&interval.lower, &Real::zero())? == Ordering::Less {
            return Err(unsupported());
        }
        Ok(SdfInterval {
            lower: interval.lower.sqrt().map_err(|_| unsupported())?,
            upper: interval.upper.sqrt().map_err(|_| unsupported())?,
            metric_status: interval.metric_status,
        })
    }
}

/// Add corresponding endpoints to cover all sums, including dependent operands.
fn interval_add(left: SdfInterval, right: SdfInterval) -> SdfInterval {
    SdfInterval {
        lower: &left.lower + &right.lower,
        upper: &left.upper + &right.upper,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    }
}

/// Subtract opposite endpoints to cover all differences.
fn interval_sub(left: SdfInterval, right: SdfInterval) -> SdfInterval {
    SdfInterval {
        lower: &left.lower - &right.upper,
        upper: &left.upper - &right.lower,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    }
}
