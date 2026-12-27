//! One dispatch over Hypercurve's selected scalar parameter authorities.
//!
//! Curve parameters may also be guarded rational queries of a correlated
//! point. Each representation keeps the equations or source data needed
//! to evaluate, compare and refine the selected value in its own field.

use core::cmp::Ordering;

use hyperreal::{Real, RealSign};
use hypersolve::represented_root::scalar_in_open_interval;

use crate::bezier_offset::{
    BezierAlgebraicSelectedFiberParameter2, BezierRecursiveProjectiveParameter2,
};
use crate::classify::compare_reals;
use crate::{BezierParameter2, Classification, CurveContext, CurveError, CurveResult};

/// The scalar part of a curve parameter. The variant selects the algorithm for
/// polynomial signs, comparison, chart changes and enclosure refinement.
#[derive(Clone, Debug)]
pub(crate) enum SelectedScalar2 {
    /// A scalar represented directly or by an isolator of a univariate polynomial.
    Bezier(
        /// Native parameter, including its selected root when algebraic.
        BezierParameter2,
    ),
    /// A guarded rational function of the coordinates of a selected point.
    Polynomial(
        /// Shared query recipe and enclosure in the correlated point field.
        crate::selected_query_scalar::SelectedQueryScalar2,
    ),
    /// A parameter selected over an already selected coefficient root.
    SelectedFiber(
        /// Fiber polynomial and selection of the parameter over that base.
        BezierAlgebraicSelectedFiberParameter2,
    ),
    /// A projective value, polynomial root or monotone image over a recursive field.
    RecursiveProjective(
        /// Retained construction and bounds of the selected parameter.
        BezierRecursiveProjectiveParameter2,
    ),
}

impl PartialEq for SelectedScalar2 {
    /// Compare same-variant representations using their own equality rules.
    /// Use the ordering predicate for values carried by different variants.
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Bezier(first), Self::Bezier(second)) => first == second,
            (Self::Polynomial(first), Self::Polynomial(second)) => first == second,
            (Self::SelectedFiber(first), Self::SelectedFiber(second)) => first == second,
            (Self::RecursiveProjective(first), Self::RecursiveProjective(second)) => {
                first == second
            }
            _ => false,
        }
    }
}

impl SelectedScalar2 {
    /// Borrow a native Bézier value or its already represented root.
    /// Other variants retain their own authorities even at exact singletons.
    pub(crate) fn scalar(&self) -> Option<&Real> {
        match self {
            Self::Bezier(parameter) => parameter.scalar(),
            Self::Polynomial(_) | Self::SelectedFiber(_) | Self::RecursiveProjective(_) => None,
        }
    }

    /// Replays ascending power coefficients in this value's exact field.
    /// On a selected fiber the polynomial depends only on the second
    /// variable. Refusal of its single row or table withholds the sign.
    pub(crate) fn polynomial_sign(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        match self {
            Self::Bezier(parameter) => crate::bezier_parameter::signed_coefficients_at_parameter(
                coefficients,
                parameter,
                policy,
            ),
            Self::SelectedFiber(parameter) => {
                let predicate = decided!(
                    crate::policy::classify_with_work(|| {
                        crate::storage::bivariate_rows(std::iter::once(coefficients))
                    }),
                    Ok
                );
                parameter.predicate_sign(&predicate, policy)
            }
            Self::RecursiveProjective(parameter) => parameter.polynomial_sign(coefficients, policy),
            Self::Polynomial(parameter) => parameter.polynomial_sign(coefficients, policy),
        }
    }

    /// Compare values under the supplied policy, including across variants.
    /// A rational query controls a mixed comparison. Otherwise the deeper
    /// field handles the simpler operand. Reversing an answer changes
    /// only a decided ordering and preserves the original blocker.
    pub(crate) fn cmp_by_refinement(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        match (self, other) {
            (Self::Polynomial(first), second) => first.compare(second, policy),
            (first, Self::Polynomial(second)) => {
                Ok(second.compare(first, policy)?.map(Ordering::reverse))
            }
            (Self::Bezier(first), Self::Bezier(second)) => {
                first.cmp_by_refinement_with_policy(second, policy)
            }
            (Self::SelectedFiber(first), Self::SelectedFiber(second)) => {
                first.cmp_by_refinement(second, policy)
            }
            (Self::RecursiveProjective(first), Self::RecursiveProjective(second)) => {
                first.cmp_by_refinement(second, policy)
            }
            (Self::SelectedFiber(first), Self::Bezier(second)) => {
                first.cmp_bezier_parameter(second, policy)
            }
            (Self::Bezier(first), Self::SelectedFiber(second)) => Ok(second
                .cmp_bezier_parameter(first, policy)?
                .map(Ordering::reverse)),
            (Self::RecursiveProjective(first), Self::Bezier(second)) => {
                first.cmp_bezier_parameter(second, policy)
            }
            (Self::Bezier(first), Self::RecursiveProjective(second)) => Ok(second
                .cmp_bezier_parameter(first, policy)?
                .map(Ordering::reverse)),
            (Self::SelectedFiber(first), Self::RecursiveProjective(second)) => Ok(second
                .cmp_selected_fiber_parameter(first, policy)?
                .map(Ordering::reverse)),
            (Self::RecursiveProjective(first), Self::SelectedFiber(second)) => {
                first.cmp_selected_fiber_parameter(second, policy)
            }
        }
    }

    /// Transport the selected parameter to the reversed unit chart at `1 − t`.
    /// Native and fiber equations require coefficient storage. Recursive
    /// charts can also exhaust work. A rational query shares its recipe
    /// and toggles its complement flag.
    pub(crate) fn unit_complement(&self) -> CurveResult<Self> {
        Ok(match self {
            Self::Bezier(parameter) => Self::Bezier(parameter.unit_complement()?),
            Self::Polynomial(parameter) => Self::Polynomial(parameter.unit_complement()),
            Self::SelectedFiber(parameter) => Self::SelectedFiber(parameter.unit_complement()?),
            Self::RecursiveProjective(parameter) => {
                Self::RecursiveProjective(parameter.unit_complement()?)
            }
        })
    }

    /// Returns the exact finite isolating bounds of this scalar. These are
    /// outward certificates, not representative values.
    pub(crate) fn isolating_bounds(&self) -> (&Real, &Real) {
        match self {
            Self::Bezier(BezierParameter2::Exact(parameter)) => (parameter, parameter),
            Self::Bezier(BezierParameter2::Algebraic(parameter)) => {
                (parameter.interval().start(), parameter.interval().end())
            }
            Self::SelectedFiber(parameter) => parameter.isolating_bounds(),
            Self::Polynomial(parameter) => parameter.isolating_bounds(),
            Self::RecursiveProjective(parameter) => parameter.isolating_bounds(),
        }
    }

    /// Attempt the requested subdivisions in the selected scalar's own field.
    /// A denied subdivision propagates even when the native refiner returns
    /// the previous valid enclosure.
    pub(crate) fn refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Polynomial(parameter) => Ok(parameter
                .refined(refinement_steps, policy)?
                .map(Self::Polynomial)),
            Self::Bezier(parameter) => {
                let refined = parameter
                    .clone()
                    .refined_isolating_interval(refinement_steps, policy);
                Ok(crate::policy::classification_after_work(
                    Classification::Decided(Self::Bezier(refined)),
                ))
            }
            Self::SelectedFiber(parameter) => Ok(parameter
                .refined(refinement_steps, policy)?
                .map(Self::SelectedFiber)),
            Self::RecursiveProjective(parameter) => Ok(parameter
                .refined(refinement_steps, policy)?
                .map(Self::RecursiveProjective)),
        }
    }

    /// Applies a finite affine chart without projecting a retained scalar
    /// into a degree-multiplied global polynomial. Root charts require a
    /// certified nonzero scale. A guarded rational point query can also
    /// represent a constant image while retaining its original denominator.
    pub(crate) fn affine_image_unbounded(
        &self,
        scale: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Polynomial(parameter) => Ok(parameter
                .affine_image_unbounded(scale, offset, policy)?
                .map(Self::Polynomial)),
            Self::Bezier(parameter) => Ok(parameter
                .affine_image_unbounded(scale, offset, policy)?
                .map(Self::Bezier)),
            Self::SelectedFiber(parameter) => Ok(parameter
                .affine_image_unbounded(scale, offset, policy)?
                .map(Self::SelectedFiber)),
            Self::RecursiveProjective(parameter) => Ok(parameter
                .affine_image_unbounded(scale, offset, policy)?
                .map(Self::RecursiveProjective)),
        }
    }

    /// Applies one finite projective chart while preserving the native
    /// authority, including ordinary algebraic singleton parameters.
    pub(crate) fn projective_image_unbounded(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Polynomial(parameter) => Ok(parameter
                .projective_image_unbounded(numerator, denominator, policy)?
                .map(Self::Polynomial)),
            Self::Bezier(parameter) => Ok(parameter
                .projective_image_unbounded(numerator, denominator, policy)?
                .map(Self::Bezier)),
            Self::SelectedFiber(parameter) => Ok(parameter
                .projective_image_unbounded(numerator, denominator, policy)?
                .map(Self::SelectedFiber)),
            Self::RecursiveProjective(parameter) => Ok(parameter
                .projective_image_unbounded(numerator, denominator, policy)?
                .map(Self::RecursiveProjective)),
        }
    }

    /// Promotes this scalar only for a consumer that requires an ordinary
    /// Bézier parameter. A rational query needs coincident bounds here.
    /// Non-singleton query bounds yield `Unsupported`, while fiber and
    /// recursive projections can require further isolation and work.
    pub(crate) fn promoted_bezier_parameter_complete(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        match self {
            Self::Bezier(parameter) => Ok(Classification::Decided(parameter.clone())),
            Self::Polynomial(parameter) => parameter.promoted_bezier_parameter_complete(policy),
            Self::SelectedFiber(parameter) => parameter.promoted_bezier_parameter_complete(policy),
            Self::RecursiveProjective(parameter) => {
                parameter.promoted_bezier_parameter_complete(policy)
            }
        }
    }

    /// Constructs an exact scalar strictly between two scalars already known
    /// to be ordered `self < other`. Mixed representations refine their
    /// native enclosures until a strict gap supplies a separating value.
    /// Refinement may be undecided or reach a resource limit.
    pub(crate) fn strict_scalar_between_ordered(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        match (self, other) {
            (Self::Bezier(first), Self::Bezier(second)) => {
                first.strict_scalar_between_ordered(second, policy)
            }
            (Self::SelectedFiber(first), Self::SelectedFiber(second)) => {
                first.strict_scalar_between_ordered(second, policy)
            }
            _ => {
                // A scalar gap needs separated enclosures, not a common
                // coefficient field or a global polynomial for either cut.
                // Keep each endpoint under its native refinement authority.
                let mut refinement_steps = 0_usize;
                loop {
                    let first = decided!(self.refined(refinement_steps, policy)?, Ok);
                    let second = decided!(other.refined(refinement_steps, policy)?, Ok);
                    let (_, first_upper) = first.isolating_bounds();
                    let (second_lower, _) = second.isolating_bounds();
                    if compare_reals(first_upper, second_lower, &CurveContext::STRICT)
                        == Some(Ordering::Less)
                    {
                        return Ok(Classification::Decided(scalar_in_open_interval(
                            first_upper,
                            second_lower,
                        )));
                    }
                    refinement_steps = refinement_steps
                        .checked_mul(2)
                        .and_then(|steps| steps.checked_add(1))
                        .ok_or_else(|| {
                            CurveError::Topology("finite scalar separation overflow".into())
                        })?;
                }
            }
        }
    }
}
