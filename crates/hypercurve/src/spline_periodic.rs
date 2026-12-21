//! Exact periodic spline construction and parameter normalization.

use crate::{
    CurveContext, CurveError, CurveFamily2, CurveOperation2, CurveParameterSide2, ExactCurveError,
    ExactCurveResult, Point2, Real, UncertaintyReason,
};

/// Exact periodicity evidence retained by a spline carrier.
#[derive(Clone, Debug, PartialEq)]
pub enum SplinePeriodicity2 {
    /// The spline is evaluated only over its finite active knot domain.
    NonPeriodic,
    /// The spline repeats after one exact positive parameter period.
    Periodic {
        /// Exact positive period.
        period: Real,
    },
}

/// Expanded spline inputs for the ordinary active-domain constructor.
pub(crate) struct PeriodicSplineExpansion2 {
    /// One period of controls followed by the first `degree` controls for cyclic blending.
    pub(crate) control_points: Vec<Point2>,
    /// Period breaks with `degree` translated knots on each exterior side.
    pub(crate) knots: Vec<Real>,
    /// Positive parameter difference between the last and first input breaks.
    pub(crate) period: Real,
}

impl SplinePeriodicity2 {
    /// Returns whether this spline carries certified periodic semantics.
    pub const fn is_periodic(&self) -> bool {
        matches!(self, Self::Periodic { .. })
    }

    /// Returns the exact period when this spline is periodic.
    pub const fn period(&self) -> Option<&Real> {
        match self {
            Self::NonPeriodic => None,
            Self::Periodic { period } => Some(period),
        }
    }

    /// Reject an open chart before consulting the parameter. Keep polling the
    /// original value across reduction and evaluation since the reduced
    /// expression need not retain its signal.
    pub(crate) fn evaluate_wrapped<T>(
        &self,
        parameter: &Real,
        domain: (&Real, &Real),
        side: CurveParameterSide2,
        family: CurveFamily2,
        policy: &CurveContext,
        evaluate: impl FnOnce(&Real) -> ExactCurveResult<T>,
    ) -> ExactCurveResult<T> {
        let Some(period) = self.period() else {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                family,
                CurveError::CurveIsNotPeriodic,
            ));
        };
        with_parameter_signal(parameter, family, || {
            let wrapped = wrap_periodic_parameter(
                parameter, domain.0, domain.1, period, side, family, policy,
            )?;
            evaluate(&wrapped)
        })
    }
}

/// Poll a non-rational spline parameter before work and before returning
/// either a value or a diagnostic. Seam and span comparisons can lose the
/// scalar cause, and a terminal predicate must not publish an interrupted
/// decision. Hold the request through return. Rational storage requires
/// no refinement of the parameter.
#[inline]
pub(crate) fn with_parameter_signal<T>(
    parameter: &Real,
    family: CurveFamily2,
    evaluate: impl FnOnce() -> ExactCurveResult<T>,
) -> ExactCurveResult<T> {
    let Some(signal) = parameter
        .abort_signal()
        .filter(|_| parameter.exact_rational_ref().is_none())
    else {
        return evaluate();
    };
    let check = || {
        if signal.load(std::sync::atomic::Ordering::Relaxed) {
            Err(ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                family,
                CurveError::Scalar(hyperreal::Problem::Cancelled),
            ))
        } else {
            Ok(())
        }
    };
    check()?;
    let result = evaluate();
    check()?;
    result
}

/// Validate a positive degree below the unique control count and one more break than controls.
/// Allow repeated breaks, require a positive total period, and extend both sides cyclically.
pub(crate) fn expand_periodic_spline(
    degree: usize,
    mut control_points: Vec<Point2>,
    period_knots: Vec<Real>,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<PeriodicSplineExpansion2> {
    let unique_control_count = control_points.len();
    let valid_layout = degree >= 1
        && unique_control_count > degree
        && period_knots.len() == unique_control_count + 1;
    if !valid_layout {
        return Err(periodic_error(family, CurveError::InvalidPeriodicSpline));
    }

    for pair in period_knots.windows(2) {
        match crate::classify::compare_reals(&pair[0], &pair[1], policy) {
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal) => {}
            Some(std::cmp::Ordering::Greater) => {
                return Err(periodic_error(family, CurveError::InvalidPeriodicSpline));
            }
            None => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Construction,
                    family,
                    UncertaintyReason::Ordering,
                ));
            }
        }
    }

    let period = period_knots
        .last()
        .expect("validated periodic knot sequence is nonempty")
        - &period_knots[0];
    match crate::classify::compare_reals(&Real::zero(), &period, policy) {
        Some(std::cmp::Ordering::Less) => {}
        Some(_) => {
            return Err(periodic_error(family, CurveError::InvalidPeriodicSpline));
        }
        None => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Construction,
                family,
                UncertaintyReason::Ordering,
            ));
        }
    }

    control_points.extend_from_within(..degree);
    let mut knots = Vec::with_capacity(period_knots.len() + 2 * degree);
    knots.extend(
        period_knots[unique_control_count - degree..unique_control_count]
            .iter()
            .map(|knot| knot - &period),
    );
    knots.extend(period_knots.iter().cloned());
    knots.extend(
        period_knots
            .iter()
            .skip(1)
            .take(degree)
            .map(|knot| knot + &period),
    );

    Ok(PeriodicSplineExpansion2 {
        control_points,
        knots,
        period,
    })
}

/// Reduce displacement from the active start modulo the period. At a seam, return the end
/// for a left-sided query and the start otherwise. The caller supplies the validated positive period.
/// Preserve scalar cancellation as an evaluation error under both policies.
/// An interrupted approximation cannot establish the adjacent-integer pair.
fn wrap_periodic_parameter(
    parameter: &Real,
    domain_start: &Real,
    domain_end: &Real,
    period: &Real,
    side: CurveParameterSide2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Real> {
    let displacement = parameter - domain_start;
    let remainder = match displacement.rem_euclid_certified(period) {
        Ok(remainder) => remainder,
        Err(problem @ hyperreal::Problem::Cancelled) => {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                family,
                CurveError::Scalar(problem),
            ));
        }
        Err(_) if policy.permits_approximate_512() => {
            terminal_periodic_remainder(&displacement, period, family, policy)?
        }
        Err(_) => return Err(periodic_evaluation_blocker(family)),
    };
    match crate::classify::compare_reals(&remainder, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) if side == CurveParameterSide2::Left => {
            Ok(domain_end.clone())
        }
        Some(std::cmp::Ordering::Equal) => Ok(domain_start.clone()),
        Some(_) => Ok(domain_start + remainder),
        None => Err(ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            family,
            UncertaintyReason::Ordering,
        )),
    }
}

/// Choose between two adjacent integer quotients under the terminal policy. Subtract the
/// selected multiple from the original symbolic displacement to preserve the remainder.
#[cold]
fn terminal_periodic_remainder(
    displacement: &Real,
    period: &Real,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Real> {
    let quotient = (displacement / period).map_err(|_| periodic_evaluation_blocker(family))?;
    let nearest = Real::integer(quotient.near_integer());
    // `nearest` differs from floor(quotient) by at most one.  The policy is
    // therefore consumed only to choose between those two exact integers; the
    // returned remainder retains the authored symbolic displacement and period.
    let floor = match crate::classify::compare_reals(&quotient, &nearest, policy) {
        Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater) => nearest,
        Some(std::cmp::Ordering::Less) => nearest - Real::one(),
        None => return Err(periodic_evaluation_blocker(family)),
    };
    Ok(displacement - &(floor * period))
}

/// Report an undecided quotient or seam ordering in the calling spline family.
fn periodic_evaluation_blocker(family: CurveFamily2) -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Evaluation,
        family,
        UncertaintyReason::Ordering,
    )
}

/// Preserve the periodic layout cause under the constructing spline family.
fn periodic_error(family: CurveFamily2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Construction, family, cause)
}

/// Exercise symbolic displacement reduction near the two neighboring quotient choices.
#[cfg(test)]
mod tests {
    use super::*;

    /// Both signed half-period displacements of the symbolic unit must wrap to positive one half.
    #[test]
    fn adjacent_integer_remainder_resolves_opaque_half_boundaries() {
        let angle = Real::e();
        let sine = angle.clone().sin();
        let cosine = angle.cos();
        let opaque_one = sine.clone() * sine + cosine.clone() * cosine;
        let half = r!(1 / 2);

        for displacement in [&opaque_one - &half, &half - &opaque_one] {
            let remainder = terminal_periodic_remainder(
                &displacement,
                &Real::one(),
                CurveFamily2::PolynomialBSpline,
                &CurveContext::APPROXIMATE_512,
            )
            .unwrap();
            assert_eq!(
                crate::classify::compare_reals(&remainder, &half, &CurveContext::APPROXIMATE_512,),
                Some(std::cmp::Ordering::Equal),
            );
        }
    }

    /// A stop during evaluation overrides both a proposed value and
    /// an ordering failure, even when the candidate has already been computed.
    #[test]
    fn spline_stop_before_publication() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };
        let mut parameter = Real::one().sin();
        let stop = Arc::new(AtomicBool::new(false));
        parameter.abort(stop.clone());
        let family = CurveFamily2::Nurbs;
        for result in [Ok(()), Err(periodic_evaluation_blocker(family))] {
            let stopped = with_parameter_signal(&parameter, family, || {
                stop.store(true, Ordering::Relaxed);
                result.clone()
            });
            assert_eq!(
                stopped,
                Err(ExactCurveError::Invalid {
                    operation: CurveOperation2::Evaluation,
                    family: Some(family),
                    cause: CurveError::Scalar(hyperreal::Problem::Cancelled),
                })
            );
            stop.store(false, Ordering::Relaxed);
            assert_eq!(
                with_parameter_signal(&parameter, family, || result.clone()),
                result
            );
        }
    }

    /// An interrupted quotient cannot authorize a terminal integer choice.
    /// Retry the same interior parameter after clearing its signal.
    #[test]
    fn cancelled_periodic_reduction_preserves_the_scalar_cause() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };

        let period = SplinePeriodicity2::Periodic {
            period: Real::one(),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut parameter = Real::one().sin();
            let stop = Arc::new(AtomicBool::new(true));
            parameter.abort(stop.clone());
            let family = CurveFamily2::PolynomialBSpline;
            let wrap = || {
                wrap_periodic_parameter(
                    &parameter,
                    &Real::zero(),
                    &Real::one(),
                    period.period().unwrap(),
                    CurveParameterSide2::Automatic,
                    family,
                    &policy,
                )
            };
            let error = wrap().unwrap_err();
            assert_eq!(
                error,
                ExactCurveError::Invalid {
                    operation: CurveOperation2::Evaluation,
                    family: Some(family),
                    cause: CurveError::Scalar(hyperreal::Problem::Cancelled),
                }
            );
            assert_eq!(
                error.to_string(),
                "scalar calculation cancelled during exact Evaluation for PolynomialBSpline"
            );
            stop.store(false, Ordering::Relaxed);
            assert_eq!(wrap(), Ok(parameter.clone()));
        }
    }
}
